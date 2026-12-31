# SPDX-License-Identifier: Apache-2.0
"""M13 campus SIM matrix. Preset physical and measurement disturbances only."""
from dataclasses import asdict, dataclass
import gc

import numpy as np

from sensor_trial import GyroNoise


@dataclass(frozen=True)
class Conditions:
    friction: float = .85
    payload_kg: float = 0.
    sigma_rad_s: float = 0.
    seed: int = 13
    delay_ms: int = 0


CASES = {
    "baseline": Conditions(),
    "friction": Conditions(friction=.55),
    "payload": Conditions(payload_kg=1.),
    "gyro13": Conditions(sigma_rad_s=.03),
    "gyro37": Conditions(sigma_rad_s=.03, seed=37),
    "delay20": Conditions(delay_ms=20),
    "delay120": Conditions(delay_ms=120),
    "combined13": Conditions(.55, 1., .03, 13, 20),
    "combined37": Conditions(.55, 1., .03, 37, 20),
}
LIBRARY = "library"


def conditions(name):
    # The optional long-route probe uses the first combined profile unchanged.
    return CASES["combined13" if name == LIBRARY else name]


class Robustness:
    def __init__(self, name):
        self.name = name
        self.config = c = conditions(name)
        self.gyro = GyroNoise(c.sigma_rad_s, c.seed)
        self.injection = None
        self.contacts = 0
        self.start_collections = None

    def prepare_recording(self, stack):
        if self.name == LIBRARY:
            # This single-process SIM retains the entire bounded 1,200 s
            # recording. Avoid scanning all old samples while the lease is
            # live. Keep young collections and all original clocks active.
            thresholds = gc.get_threshold()
            stack.callback(gc.set_threshold, *thresholds)
            gc.collect()
            self.start_collections = [s["collections"] for s in gc.get_stats()]
            gc.set_threshold(*thresholds[:2], 60_000)

    def configure(self, model, body):
        from terrain_trial import configure
        self.plant = configure(model, body, self.config.friction, self.config.payload_kg)

    def check_contact(self, gait):
        from terrain_trial import check_contacts
        self.contacts += check_contacts(gait.model, gait.data, self.config.friction, gait.feet)

    def step(self, k, world, obs, sample):
        sample.update(gyro_noise=self.gyro.last, gyro_input=self.gyro_input, foot_contacts=self.contacts)
        if self.config.delay_ms:
            nav = world.nav
            sample.update(delivered=nav.sampled_count, lease_retired=nav.sampled_retired,
                          lease_generation=world.lease_generation)
            station = world.driver.patrol.map.station
            if (self.injection is None and np.linalg.norm(world.gait.pos[:2] - station) > .65
                    and obs.speed > .2 and world.policy_input[0] > .2):
                nav.delivery.start()
                self.injection = k

    def evidence(self, world):
        result = dict(name=self.name, conditions=asdict(self.config), plant=self.plant,
                      contacts=self.contacts, delay_after_step=self.injection)
        if self.config.delay_ms:
            result.update(start_ns=world.nav.delivery.started, twists=world.nav.sampled_twists,
                          dispatch_ms=2, decisions=world.nav.decisions[:world.nav.sampled_count])
        if self.start_collections is not None:
            result["collections"] = [s["collections"] - base for s, base in
                                     zip(gc.get_stats(), self.start_collections)]
        return result


def require(valid, reason):
    if not valid:
        raise ValueError(reason)


def verify_trial(result, trace):
    """Recompute the injected conditions from the saved plant and 50 Hz samples."""
    evidence = result["robustness"]
    c = conditions(evidence["name"])
    expected = "library" if evidence["name"] == LIBRARY else "patrol"
    require(result["case"] == expected and result["tracking"] == "margin"
            and evidence["conditions"] == asdict(c), "wrong M13 conditions")
    p = evidence["plant"]
    before, after = p["before"], p["after"]
    require(before["sliding_friction"] == .85 and after["sliding_friction"] == p["friction"] == c.friction
            and p["payload_kg"] == c.payload_kg and p["hardware_approved"] is False, "wrong contact model")
    for key in ("total_mass_kg", "body_mass_kg"):
        require(before[key] > 0 and abs(after[key] - before[key] - c.payload_kg) < 1e-9, "wrong load")
    require(p["payload_box_principal_m"] == [.08, .12, .20], "wrong payload shape")
    d2 = np.square(p["payload_box_principal_m"])
    inertia = np.array(before["body_inertia_kg_m2"]) + (d2.sum() - d2) * c.payload_kg / 12
    require(inertia.shape == (3,) and (inertia > 0).all() and len(after["body_inertia_kg_m2"]) == 3
            and np.allclose(inertia, after["body_inertia_kg_m2"], atol=1e-12, rtol=0), "wrong payload inertia")
    n = result["step_count"]
    contacts = trace["foot_contacts"]
    require(contacts.shape == (n,) and contacts.dtype.kind == "i"
            and evidence["contacts"] == contacts[-1] > contacts[0] >= 0
            and (np.diff(contacts) >= 0).all(), "missing effective foot contact checks")
    noise, observed = trace["gyro_noise"], trace["gyro_input"]
    require(noise.shape == observed.shape == trace["omega"].shape == (n, 3)
            and np.array_equal(observed[1:], trace["omega"][:-1]+noise[1:]), "gyro feedback mismatch")
    checks = dict(gyro=GyroNoise(c.sigma_rad_s, c.seed).verify(noise, result["applied_v01_checked"]-n))
    received = None
    if "turn" in result:
        from turn_trial import verify_turn
        checks["turn"] = verify_turn(result, trace)
        received = trace["turn_request"]
    else:
        require(not any(k in trace for k in ("turn_request", "turn_tick", "foot_mask")), "missing turn profile")
    if c.delay_ms:
        checks["delivery"] = verify_delivery(evidence, trace, c.delay_ms, prompt="timing" in result,
                                             received=received)
    else:
        require(evidence["delay_after_step"] is None and "decisions" not in evidence
                and "delivered" not in trace, "unexpected delivery injection")
    return checks


def verify_delivery(evidence, trace, delay, *, prompt=False, received=None):
    start, k = evidence["start_ns"], evidence["delay_after_step"]
    decisions = evidence["decisions"]
    counts = trace["delivered"]
    cmd, lease = trace["policy_input"], trace["lease_ms"]
    require(counts.shape == (len(cmd),) and counts.dtype.kind == "i" and lease.shape == cmd.shape
            and trace["lease_retired"].shape == trace["lease_generation"].shape == counts.shape
            and trace["lease_retired"].dtype.kind == "b" and np.isfinite(lease).all()
            and (np.diff(lease[:, 0]) > 0).all(), "invalid delivery clock or counters")
    require(type(k) is int and 0 <= k < len(cmd) - 1 and start > 0 and cmd[k, 0] > .2
            and np.array_equal(cmd, trace["command"]), "no moving delay injection")
    require(counts[0] == counts[k] == 0 and (np.diff(counts) >= 0).all() and counts[-1] == len(decisions)
            and evidence["twists"] > 0 and len(decisions) > 0, "incomplete delay trace")
    # Dispatch and the command snapshot share a lock. The next snapshot
    # therefore bounds the completion of the original receiver callback.
    times = np.array([row["delivery_ns"] for row in decisions]) / 1e6
    require(lease[k, 0] <= start/1e6 <= lease[k+1, 0] and
            np.array_equal(counts, np.searchsorted(times, lease[:, 0], side="right")),
            "packet count disagrees with sample times")
    previous, last_time, last_rx = 0, start, start
    expired = restored = None
    for index, row in enumerate(decisions, 1):
        rx, due, actual = (row[s] for s in ("received_ns", "due_ns", "delivery_ns"))
        extra = 0 if delay == 120 and rx - start >= 10**9 else delay
        require(last_rx <= rx and rx + extra * 10**6 == due <= actual and actual >= last_time
                and row["seq"] > previous, "invalid delayed packet order or timestamp")
        previous, last_time, last_rx = row["seq"], actual, rx
        if prompt and not extra:
            # M14 cancels as soon as the receiver retires the moving
            # generation. The restored link must now carry STOP decisions.
            require(not row["active"] and not any(row["velocity"]) and row["retired"]
                    and row["generation"] == trace["lease_generation"][k]
                    and start + 10**9 <= rx and 0 <= rx/1e6-row["issued_ms"] < 80,
                    "motion or stale STOP after transport recovery")
            # A new STOP can still wait behind the delayed backlog. Use
            # the first fresh STOP already observed at the receiver.
            if restored is None and lease[np.searchsorted(counts, index), 0] - row["issued_ms"] < 80:
                restored = row
        if not (row["active"] and any(row["velocity"])):
            continue
        issued, expiry = row["issued_ms"], row["expires_ms"]
        require(0 < issued <= rx/1e6 and issued < expiry <= issued+80, "invalid original grant")
        if extra == 120 and rx/1e6 < expiry <= actual/1e6 and row["retired"] and expired is None:
            expired = row
        if (not extra and row["retired"] and restored is None
                and lease[np.searchsorted(counts, index), 0] < expiry):
            restored = row
    # M16 attenuates a granted turn only after the receiver. Match DDS against
    # the original grant and separately require the exact applied command above.
    received = cmd if received is None else received
    used = np.flatnonzero(received.any(axis=1) & (counts > 0))
    check = dict(delivered=len(decisions), used_ticks=len(used))
    for i in used:
        decision = decisions[counts[i]-1]
        now, issued, expiry = lease[i]
        require(decision["active"] and not decision["retired"] and decision["generation"] == trace["lease_generation"][i]
                and (issued, expiry) == (decision["issued_ms"], decision["expires_ms"])
                and decision["delivery_ns"]/1e6 <= now < expiry <= issued+80
                and np.array_equal(np.asarray(decision["velocity"], np.float32), received[i]), "unmatched delayed velocity")
    if delay == 20:
        require(len(used) > 20, "no sustained delayed motion")
        ages = lease[used, 0] - lease[used, 1]
        check.update(min_age_ms=float(ages.min()), max_age_ms=float(ages.max()))
    else:
        require(expired and restored and expired["generation"] == restored["generation"]
                and expired["seq"] < restored["seq"], "missing expired and restored decisions")
        # Injection starts after the simulation tick. The DDS thread can
        # already have admitted one newer grant before the FIFO was enabled.
        # At k+1 that last original grant is visible under the receiver lock.
        _, issued, deadline = lease[k+1]
        require(0 < issued <= start/1e6 < deadline <= issued+80 and
                (lease[k+1:, 1:] == [issued, deadline]).all(), "grant extended during outage")
        past = np.flatnonzero(lease[:, 0] >= deadline)
        require(len(past) > 25 and past[0] > k and trace["lease_retired"][past].all()
                and not cmd[past].any() and not len(used), "motion after original grant expired")
        stop = np.flatnonzero(trace["stopped"] & trace["joint_dwell"] & (lease[:, 0] >= deadline))
        require(len(stop) and (trace["lease_generation"][k:] == expired["generation"]).all(),
                "no measured stop or generation changed")
        origin = trace["xyz"][past[0]-1, :2]
        check.update(first_zero_after_expiry=int(past[0]), stop_step=int(stop[0]),
                     drift_m=float(np.linalg.norm(trace["xyz"][past, :2]-origin, axis=1).max()),
                     expired_seq=expired["seq"], recovered_seq=restored["seq"])
    return check
