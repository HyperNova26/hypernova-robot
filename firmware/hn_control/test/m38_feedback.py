# SPDX-License-Identifier: Apache-2.0
"""Bind the virtual R7 to the IF-12 decoder and check the SIM bridge's echoes."""
from hn_runtime.feedback import DeviceFeedback, FeedbackSession, decode_feedback as decode_frames


R7 = FeedbackSession(board=0x82, config=0x52370001, host_boot=123, mcu_boot=456, generation=1)
_CLEAR = dict(faults=0, rejection=0, stop=0, sent=0xfff, answered=0xfff, failed_slot=255,
              brake_sent=0, brake_answered=0, brake_failed=0, detail=0)


def decode_feedback(report: dict, seq: int, now: int) -> DeviceFeedback:
    """Only the validated wire payload supplies the observed physical values."""
    try:
        frames = report["if12"]
        if len(frames) != 5:
            raise ValueError("incomplete IF-12 report")
        state = decode_frames(tuple(bytes.fromhex(frame) for frame in frames), seq, now, session=R7)
        expected = dict(_CLEAR, accepted=state.applied, confirmed=state.applied,
                        applied=state.applied, sample_ms=state.sample_ms)
        if (report["ok"] is not True or report["valid"] is not True or
                any(type(report[k]) is not int or report[k] != v for k, v in expected.items())):
            raise ValueError("incomplete R7 report")
        for key in ("q", "dq", "tau"):
            values = report[key]
            if (len(values) != 12 or any(type(v) not in (int, float) or v != actual
                                         for v, actual in zip(values, getattr(state, key), strict=True))):
                raise ValueError("R7 axis mismatch")
        return state
    except (KeyError, TypeError, IndexError, OverflowError) as exc:
        raise ValueError("malformed R7 feedback") from exc
