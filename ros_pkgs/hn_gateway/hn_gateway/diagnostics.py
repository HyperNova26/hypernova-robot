# SPDX-License-Identifier: Apache-2.0
"""Read-only SIM evidence. No grants, transport callbacks, or physical devices.

The virtual MCU has detail that IF-12 does not carry. In particular a brake
acknowledgement is neither a measured stance nor a restart authorization.
"""
LEGS = ("FL", "FR", "RL", "RR")
JOINTS = ("hip", "thigh", "calf")
ALL = 0xfff
EVENT = "BOARD_DIAGNOSTIC"


def _check(ok):
    if not ok:
        raise ValueError("INVALID_BOARD_DIAGNOSTIC")


def _uint(value, maximum):
    _check(type(value) is int and 0 <= value <= maximum)
    return value


def _axes(mask):
    return [f"{LEGS[i // 3]}_{JOINTS[i % 3]}" for i in range(12) if mask & (1 << i)]


def _diagnosis(row):
    """Extract only the fields proven by this SIM diagnostic source."""
    stop = _uint(row["stop"], 255)
    slot = _uint(row["failed_slot"], 255)
    detail = _uint(row["detail"], 255)
    answered = _uint(row["brake_answered"], ALL)
    if stop == 1:
        # The policy was vetoed before IF-12 begin. The last confirmed
        # group stays current, and no motor slot caused this host cut.
        _check(row.get("reason") == "POLICY_REFUSED" and slot == 255 and detail == 0
               and row["sent"] == row["answered"] == answered == ALL)
        return dict(fault="POLICY_REFUSED", axes=[], silent_legs=[], brake_axes=12)
    if stop in (2, 3, 14):
        # A subsequent local failure does not change the last host sequence.
        # Physical support comes only from the separate SIM observer.
        motion = _uint(row["motion_state"], 3)
        faults = _uint(row["fault_axes"], ALL)
        sent = _uint(row["brake_sent"], ALL)
        failed = _uint(row["brake_failed"], ALL)
        cancelled = _uint(row.get("brake_cancelled", 0), ALL)
        completed = _uint(row["completed"], 2**32-1)
        fault = {2: "INTERLOCK", 3: "LINK_FAULT", 14: "POLICY_REFUSED"}[stop]
        active = row["local_active"]
        _check(row["reason"] in (fault, "POLICY_REFUSED") and slot == 255 and not detail
               and row["sent"] == row["answered"] == ALL and row["restart_allowed"] is False
               and row["support_confirmed"] is False and active is (motion in (1, 2))
               and type(row["catch_requested"]) is bool and type(row["inhibited"]) is bool
               and not answered & failed and not cancelled & (answered | failed)
               and sent == (answered | failed | cancelled) and not failed & ~faults)
        if active:
            _check(stop == 14 and not faults and not sent and not row["inhibited"]
                   and not row["catch_requested"] and row["fresh_axes"] == ALL)
        elif stop == 2:
            _check(motion == 3 and row["inhibited"] and not (sent or faults or completed))
        elif motion == 0:
            # Expiry before a local posture leaves the motion estimate unknown,
            # even after a complete brake sweep on the still-powered buses.
            _check(stop == 3 and not row["inhibited"] and not row["catch_requested"]
                   and not (faults or completed) and answered == ALL)
        else:
            _check(motion == 3 and (row["inhibited"] or (not cancelled and sent == ALL))
                   and (row["catch_requested"] or (stop != 14 and not failed)))
        info = dict(fault=fault, axes=[], silent_legs=[], brake_axes=answered.bit_count(),
                    local_support_rounds=completed,
                    joint_motion=("UNKNOWN", "STABILIZING", "QUIET", "INHIBITED")[motion],
                    local_fault_axes=_axes(faults), catch_requested=row["catch_requested"])
        if failed:
            info["brake_failed_axes"] = _axes(failed)
        if cancelled:
            info["brake_cancelled_axes"] = _axes(cancelled)
        return info
    if (stop, detail) == (12, 7) or (stop == 13 and row.get("local_active") is False):
        # A model-invalid sample and a refused CAN takeover can both leave
        # the board braking. Neither proves a motor error or a supported body.
        _check(row.get("catch_requested") is True and row.get("motion_state") == 3
               and row.get("local_active") is False and row.get("restart_allowed") is False
               and row.get("support_confirmed") is False and type(row.get("inhibited")) is bool)
        sent = _uint(row["brake_sent"], ALL)
        failed = _uint(row["brake_failed"], ALL)
        cancelled = _uint(row.get("brake_cancelled", 0), ALL)
        faults = _uint(row["fault_axes"], ALL)
        completed = _uint(row["completed"], 2**32-1)
        _check(not answered & failed and not cancelled & (answered | failed)
               and sent == (answered | failed | cancelled) and not failed & ~faults
               and (row["inhibited"] or (not cancelled and sent == ALL)))
        if stop == 12:
            _check(slot < 12 and not completed and faults & (1 << slot)
                   and row["sent"] & (1 << slot) and not row["answered"] & (1 << slot))
            axis = 1 << slot
        else:
            _check(slot == 255 and not detail)
            axis = 0
        return dict(fault="MOTOR_RANGE" if axis else "CAN_BUS_OFF", axes=_axes(axis),
                    silent_legs=[], brake_axes=answered.bit_count(), catch_requested=True,
                    joint_motion="INHIBITED", local_support_rounds=completed,
                    local_fault_axes=_axes(faults & ~axis), brake_failed_axes=_axes(failed),
                    brake_cancelled_axes=_axes(cancelled))
    if stop == 13:
        _check(slot == 255 and not detail and not answered and not row["brake_sent"]
               and not row["brake_failed"] and row["local_active"] is True)
        return dict(fault="CAN_BUS_OFF", axes=[], silent_legs=[], brake_axes=0,
                    local_support_rounds=_uint(row["completed"], 2**32-1))
    _check(slot < 12)
    bit = 1 << slot
    if (stop, detail) == (12, 4):
        # The CRC trial's emergency() returns the offending reply slot
        # and verified brake mask, but no hn_partial or cable diagnosis.
        _check(answered == ALL)
        return dict(fault="MOTOR_CRC", axes=_axes(bit), silent_legs=[], brake_axes=12)
    _check((stop, detail) in ((7, 0), (12, 8)) and row["complete"] is True)
    affected = _uint(row["affected"], ALL)
    errors = _uint(row["motor_errors"], ALL)
    timeout = _uint(row["brake_timeout"], ALL)
    silent = _uint(row["silent_legs"], 15)
    legs = sum(1 << i for i in range(4) if (timeout >> (3*i)) & 7 == 7)
    _check(affected & bit and affected == (errors | timeout) and not (errors & timeout)
           and errors == (bit if stop == 12 else 0) and silent == legs
           and row["brake_sent"] == ALL and row["brake_failed"] == affected
           and row["brake_valid"] == answered == (ALL ^ affected))
    return dict(fault="MOTOR_ERROR" if errors else "BRAKE_TIMEOUT", axes=_axes(affected),
                silent_legs=[name for i, name in enumerate(LEGS) if silent & (1 << i)],
                brake_axes=answered.bit_count(), motor_errors=_axes(errors), brake_timeout=_axes(timeout))


class FaultHistory:
    """One run, one boot and one terminal incident. Reconciliation is archival."""

    def __init__(self, run_id, board, feedback):
        _check(type(run_id) is str and run_id and board in ("PCBA", "R7", "L3_SIM") and feedback["valid"] is True)
        confirmed = _uint(feedback["confirmed"], 2**32-1)
        _check(confirmed > 0 and confirmed == feedback["applied"] == feedback["accepted"])
        self.confirmed = confirmed
        self.base = dict(run_id=run_id, board=board, simulation_only=True,
                         last_valid_ms=_uint(feedback["sample_ms"], 2**32-1),
                         restart_allowed=False, hardware_support="UNKNOWN")
        self.current = None

    def _record(self, run_id, board, us, **fields):
        _check(run_id == self.base["run_id"] and board == self.base["board"])
        _check(_uint(us, 2**63-1) >= self.base["last_valid_ms"] * 1000)
        if self.current:
            _check(us > self.current["observed_us"])
        self.current = dict(self.base, observed_us=us, **fields)
        return self.current

    def lost(self, run_id, board, us):
        # Never expose MCU-local state during a link outage, even if the
        # simulator already knows the outcome of its local stop trajectory.
        _check(self.current is None)
        return self._record(run_id, board, us, source="CAN_LOST", axes=None, silent_legs=None,
                            accepted=None, confirmed=None, brake_axes=None, support="UNKNOWN")

    def observe(self, run_id, board, us, row, observer):
        # Bus-off may also occur between rounds with no newer accepted goal.
        boundary_loss = (row["stop"] == 13 and row.get("local_active") is False
                         and row.get("sent") == row.get("answered") == ALL
                         and row["accepted"] == self.confirmed)
        _check(_uint(row["confirmed"], 2**32-1) == self.confirmed
               and _uint(row["accepted"], 2**32-1) == self.confirmed +
               (row["stop"] not in (1, 2, 3, 14) and not boundary_loss))
        _check(observer["source"] == "SIM_OBSERVER" and observer["restart_allowed"] is False
               and observer["state"] in ("PENDING", "SUPPORTED", "UNSAFE", "TIMEOUT", "INVALID"))
        info = _diagnosis(row)
        _check(observer["brake_axes"] == info["brake_axes"] and observer["accepted"] == row["accepted"]
               and observer["confirmed"] == self.confirmed and type(observer["passive_model"]) is bool)
        if self.current and self.current["source"] == "CAN_LOST":
            _check(row["stop"] == 13)
            source = "RECONCILED_LOG"
        else:
            _check(row["stop"] != 13)
            source = "SIM_BOARD"
            if self.current:
                previous = self.current["support"]
                # Local holding may fail even after a full successful SIM
                # observation window. Preserve deterioration without rearming.
                degraded = (row["stop"] == 14 and "catch_requested" in self.current and
                            ((previous == "SUPPORTED" and observer["state"] == "TIMEOUT") or
                             (previous in ("SUPPORTED", "TIMEOUT") and observer["state"] in ("UNSAFE", "INVALID")) or
                             (previous == observer["state"] and not self.current["catch_requested"]
                              and info["catch_requested"])))
                if "catch_requested" in self.current:
                    _check("catch_requested" in info and (not self.current["catch_requested"] or info["catch_requested"])
                           and self.current["local_support_rounds"] <= info["local_support_rounds"])
                    if self.current["joint_motion"] == "INHIBITED":
                        _check(all(self.current.get(k) == info.get(k) for k in (
                            "joint_motion", "local_support_rounds", "brake_axes",
                            "brake_failed_axes", "brake_cancelled_axes", "local_fault_axes")))
                _check((previous == "PENDING" or degraded) and self.current["fault"] == info["fault"]
                       and self.current["axes"] == info["axes"]
                       and self.current["passive_model"] == observer["passive_model"])
        return self._record(run_id, board, us, source=source, accepted=row["accepted"], confirmed=self.confirmed,
                            support=observer["state"], support_source="SIM_OBSERVER",
                            passive_model=observer["passive_model"], **info)


def publish_fault(patrol, drive, history):
    """Persist a status transition even with no browser polling the console."""
    run_id = patrol.state["run_id"]
    if not drive.halt or not run_id:
        return history
    observer = drive.stop_observation()
    board = drive.status()["board"]
    if history is None:
        history = FaultHistory(run_id, board, drive.report)
    elif (history.current["support"] == observer["state"] and
          history.current.get("catch_requested") == drive.halt.get("catch_requested")):
        return history
    detail = history.observe(run_id, board, drive.now, drive.halt, observer)
    with patrol.transaction():
        _check(patrol.state["run_id"] == run_id)
        patrol.event(EVENT, **detail)
    return history
