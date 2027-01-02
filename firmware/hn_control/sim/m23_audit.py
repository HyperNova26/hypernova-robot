# SPDX-License-Identifier: Apache-2.0
"""Verify the feedback loop, including the physical consequences of a valid STOP."""
import numpy as np

from check_hyper_joint_limits import violations
from hn_policy.catalog import load_actor
from hn_policy.session import Permit, Refused, Session, SLOTS
from m18_joint_ranges import profile
from m23_loop import END_TICK, FAULT_TICK, STOP_TICK, TestPolicy
from m23_wire_audit import audit
from m23_world import BOARD_LOAD, PERIOD, START, STEP, World, require

CONTROLLED = ("nominal", "payload", "delay")
STOPS = {"cut": 1, "stall": 3, "late": 8, "loss": 7, "disconnect": 7, "crc": 12, "raw4999": 1}


def replay(root, meta, rows, trace):
    """Rebuild the entire motion from deliveries. No saved target drives a joint."""
    case = meta["case"]
    raw = case == "raw4999"
    world = World(root, BOARD_LOAD if case == "payload" else 0., lidar=raw)
    require(world.config == meta["load"], "different mass, inertia or friction")
    actor = load_actor(root, root / "actor-4999.npz") if raw else None
    require(meta["actor"] == (actor.provenance if raw else None), "policy binding")
    policy = TestPolicy(actor)
    now = START // 1000 - 2
    session = Session(1, clock=lambda: now)
    session.install(policy, 1, stopped=True, assessed_ms=now)
    expected = {}
    count = 0
    report = None
    targets = []
    for row in rows:
        op, us = row["op"], row["us"]
        if op == "report":
            report = row
        if op == "begin" or (raw and op == "cut"):
            issued = START + count * PERIOD
            now = issued // 1000
            world.advance(issued)
            if count == 0:
                state, observed, speed = {}, now, 0.
            else:
                require(report["valid"] and report["applied"] == count, "missing previous measurement")
                state = world.sensors(actor, report) if raw else {"dq": report["dq"]}
                speed = .5 if raw else .15 if 100 <= count < STOP_TICK else 0.
                observed = report["sample_ms"]
            grant = Permit(1, 1, count + 1, now, now + 40, 1, (speed, 0., 0.))
            try:
                proposal = session.infer(grant, observed_ms=observed, state=state)
            except Refused as exc:
                require(op == "cut" and str(exc) == "TARGET_LIMIT" and
                        policy.last_raw.tolist() == meta["halt"]["rejected_raw_rad"] and
                        world.memory.scan_count == meta["scans"] > 0, "unreproduced raw failure")
                continue
            delay = 12000 if count == FAULT_TICK and case == "delay" else 0
            require(op == "begin" and us == issued + delay and
                    row["args"] == [count + 1, issued, issued + 40000, *proposal.position],
                    "policy, observation or grant changed")
            require(meta["grants"][count] == dict(seq=count + 1, command=speed, issued_ms=now,
                    observed_ms=observed, sampled_ms=now, expires_ms=now+40, position=list(proposal.position)),
                    "incorrect policy evidence")
            count += 1
        if op in ("send", "brake") and row["tx"]:
            world.advance(us + 43)
            for key, tx in row["tx"].items():
                slot = int(key)
                failed = slot == 11 and us >= START + FAULT_TICK * PERIOD
                if failed and case == "disconnect":
                    continue
                rx = world.exchange(slot, tx)
                if failed and case == "loss" and op == "send":
                    continue
                if failed and case == "crc" and op == "send":
                    damaged = bytearray.fromhex(rx)
                    damaged[8] ^= 1
                    rx = damaged.hex()
                latency = 200 if case == "delay" else 100
                if failed and case == "late" and op == "send":
                    latency = 250
                require(slot not in expected, "overlapping response")
                expected[slot] = (us + latency, rx)
            targets.append((us + 43, world.drives.target.copy()))
        if op == "reply":
            slot, rx = row["args"]
            require(expected.pop(slot, None) == (us, rx), "response differs from measured physics")
    require(not expected and count == len(meta["grants"]), "missing request or reply")
    world.advance(meta["end_us"])
    rebuilt = world.trace()
    require(trace.keys() == rebuilt.keys(), "incomplete trace")
    for key in rebuilt:
        require(trace[key].dtype == rebuilt[key].dtype and np.array_equal(trace[key], rebuilt[key]),
                f"physics replay mismatch: {key}")
    return targets


def observations(trace, event):
    """Project velocity and align the independent 800 Hz observer to the request."""
    t = trace["us"]
    require(np.issubdtype(t.dtype, np.integer) and t.ndim == 1 and len(t)
            and np.all(t[1:] > t[:-1]), "invalid observation clock")
    for name, width in (("pose", 7), ("body_v", 6), ("q", 12), ("dq", 12)):
        values = trace[name]
        require(values.shape == (len(t), width) and np.isfinite(values).all(), "invalid observation vector")
    require(np.all(np.abs(np.linalg.norm(trace["pose"][:, 3:], axis=1)-1.) < 1e-5)
            and np.isin(trace["feet"], np.arange(16)).all(), "invalid attitude or contact mask")
    mask = t % STEP == 0
    us = t[mask]
    require(np.array_equal(us, np.arange(START + STEP, us[-1] + 1, STEP)), "observation gap")
    pose, v, dq = (trace[name][mask] for name in ("pose", "body_v", "dq"))
    begin = int(np.searchsorted(us, event))
    require(us[begin] == event, "stop trigger not on observation grid")
    # World translational velocity -> free body's horizontal axes as in M15.
    w, x, y, z = pose[:, 3:7].T
    vx = (1-2*y*y-2*z*z)*v[:, 0] + 2*(x*y+w*z)*v[:, 1] + 2*(x*z-w*y)*v[:, 2]
    vy = 2*(x*y-w*z)*v[:, 0] + (1-2*x*x-2*z*z)*v[:, 1] + 2*(y*z+w*x)*v[:, 2]
    speed = np.hypot(vx, vy)
    return mask, us, begin, pose, v, dq, speed


def outside_limits(trace):
    limits = profile()
    return np.array([len(q) != 12 or not np.isfinite(q).all() or
                     bool(violations(limits, dict(zip(SLOTS, q)), "command")) for q in trace["q"]])


def metrics(trace, event, targets):
    """Evaluate 800 Hz samples. Tracking uses the actual GO target for each interval."""
    t = trace["us"]
    mask, us, begin, pose, v, dq, speed = observations(trace, event)
    xy = pose[:, :2]
    x, y = pose[:, 4:6].T
    quiet = (speed < .02) & (np.abs(v[:, 5]) < .05) & (np.abs(dq).max(axis=1) <= .02)
    # Count only the final uninterrupted dwell, never a brief earlier pause.
    moving = np.flatnonzero(~quiet[begin:])
    first = begin + (int(moving[-1]) + 1 if moving.size else 0)
    confirmed = first + 400
    stop_s = (us[confirmed] - event) / 1e6 if confirmed < us.size else None
    time, position = zip(*targets)
    idx = np.searchsorted(time, t, side="left") - 1
    active = mask & (trace["mode"] == 1).all(axis=1)
    qref = np.asarray(position)[idx[active]]
    require(np.isfinite(qref).all() and active.any(), "no tracking observations")
    err = trace["q"][active] - qref
    errors = np.sqrt(np.mean(err**2, axis=0))
    outside = outside_limits(trace)
    collision = trace["internal"] | trace["trunk_contact"]
    contact = np.flatnonzero(trace["trunk_contact"])
    entry = int(np.searchsorted(us, min(START + 2_000_000, event)))
    excursion = np.linalg.norm(xy[begin:] - xy[begin], axis=1)
    # A stationary horizontal projection alone can hide a fall or a tipping body.
    # The final stance of this flat-ground fixture requires all four feet.
    stance = ((trace["feet"][mask] == 0xf) & (np.abs(v[:, 2]) < .02)
              & (np.abs(v[:, 3:5]).max(axis=1) < .05))
    return dict(physics_steps=len(t), observations=len(us), active_samples=int(active.sum()),
                forward_m=float(xy[-1, 0] - xy[entry, 0]), lateral_m=float(xy[-1, 1] - xy[entry, 1]),
                speed_at_request_mps=float(speed[begin]), max_speed_mps=float(speed.max()),
                quiet_s=stop_s, max_excursion_m=float(excursion.max()),
                residual_path_m=float(np.linalg.norm(np.diff(xy[begin:], axis=0), axis=1).sum()),
                final_offset_m=float(excursion[-1]), min_body_z_m=float(pose[:, 2].min()),
                peak_tilt_deg=float(np.rad2deg(np.arccos(np.clip(1-2*(x*x+y*y), -1, 1))).max()),
                max_joint_speed_rad_s=float(np.abs(trace["dq"]).max()),
                max_torque_nm=float(np.abs(trace["tau"]).max()),
                tracking_rms_rad=float(np.sqrt(np.mean(err**2))), rms_by_slot_rad=errors.tolist(),
                peak_tracking_rad=float(np.abs(err).max()), self_contact=bool(trace["internal"].any()),
                trunk_contact=bool(contact.size), outside_command_steps=int(outside.sum()),
                first_ground_s=float((np.r_[START, t[:-1]][contact[0]] - event) / 1e6) if contact.size else None,
                supported_stop=bool(stop_s is not None and not outside.any() and not collision.any()
                                    and stance[-401:].all()))


def verify(root, meta, rows, trace):
    case, halt = meta["case"], meta["halt"]
    require(meta["simulation_only"] and not meta["hardware_approved"] and not meta["policy_approved"],
            "not SIM evidence")
    wire = audit(rows, meta["board"], case)
    targets = replay(root, meta, rows, trace)
    event = meta["stop_request_us"]
    require(event == START + PERIOD * (STOP_TICK if case in CONTROLLED else
            len(meta["grants"]) if case == "raw4999" else FAULT_TICK), "wrong event time")
    require(meta["end_us"] == event + 5_000_000 and rows[-1]["us"] == meta["end_us"],
            "truncated observation")
    data = metrics(trace, event, targets)
    require(data["max_torque_nm"] <= 23.7 and data["max_joint_speed_rad_s"] < 30., "drive envelope")
    if case in CONTROLLED:
        require(not halt and wire["completed"] == END_TICK and not rows[-1]["stop"] and
                data["forward_m"] > 0 and data["supported_stop"], "controlled motion failed")
        outcome = "SUPPORTED_HOLD"
    else:
        first = next(row for row in rows if row["stop"])
        require(first["stop"] == STOPS[case] and halt["us"] == first["us"] and
                halt["reason"] == ("TARGET_LIMIT" if case == "raw4999" else case) and
                all(halt[key] == rows[-1][key] for key in
                    ("stop", "detail", "confirmed", "accepted", "failed_slot", "sent", "answered", "brake_answered")) and
                rows[-1]["brake_answered"] == (2047 if case == "disconnect" else 4095) and
                not rows[-1]["tx"] and not (trace["mode"][-1] == 1).any(), "incorrect fault handling")
        require(wire["completed"] == (len(meta["grants"]) if case == "raw4999" else FAULT_TICK),
                "incomplete exchange counted")
        outcome = "OUTPUT_BLOCKED" if data["supported_stop"] else "OUTPUT_BLOCKED_UNSUPPORTED"
    return dict(outcome=outcome, metrics=data, wire=wire, halt=halt)
