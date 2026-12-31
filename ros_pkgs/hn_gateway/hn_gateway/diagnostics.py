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
        _check(type(run_id) is str and run_id and board in ("PCBA", "R7") and feedback["valid"] is True)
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
        _check(_uint(row["confirmed"], 2**32-1) == self.confirmed
               and _uint(row["accepted"], 2**32-1) == self.confirmed + (row["stop"] != 1))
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
                _check(self.current["support"] == "PENDING" and self.current["fault"] == info["fault"]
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
    elif history.current["support"] == observer["state"]:
        return history
    detail = history.observe(run_id, board, drive.now, drive.halt, observer)
    with patrol.transaction():
        _check(patrol.state["run_id"] == run_id)
        patrol.event(EVENT, **detail)
    return history
