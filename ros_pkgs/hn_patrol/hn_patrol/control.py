# SPDX-License-Identifier: Apache-2.0
"""Process-local body velocities for MOCK and guarded SIM. No I/O or ROS imports."""
import math
from numbers import Real


STATE_VALID_MS = 120
CONTROL_MS = 20
MIN_MOTION_MS = 23


def state_window(source_ms, now_ns):
    """Only veto. Reserve one 50 Hz interval on all three original SIM clocks."""
    return (type(now_ns) is int and isinstance(source_ms, (tuple, list)) and len(source_ms) == 3
            and all(type(stamp) is int and stamp > 0 and
                    0 <= now_ns - stamp * 1_000_000 < (STATE_VALID_MS - CONTROL_MS) * 1_000_000
                    for stamp in source_ms))


def stationary_and_released(source_ms, now_ms, command, *, goal, canceling, active, stop_confirmed):
    """Read-only stop evidence. Inactive decisions may retain the last owner's mode."""
    return (goal is None and canceling is False and active is False and stop_confirmed is True
            and isinstance(command, (tuple, list)) and len(command) == 3
            and all(isinstance(v, Real) and not isinstance(v, bool) and v == 0 for v in command)
            and type(now_ms) is int and isinstance(source_ms, (tuple, list)) and len(source_ms) == 3
            and all(type(t) is int and t > 0 and 0 <= now_ms - t < STATE_VALID_MS for t in source_ms))


def motion_budget(now_ns, source_ms, *, lease_ms, operator_ms, motion_ms, manual_ms=None):
    """Return the original ceiling and remaining whole ms. A zero budget vetoes motion."""
    limit = min(lease_ms, operator_ms, motion_ms)
    if manual_ms is not None:
        limit = min(limit, manual_ms)
    ttl = min(40, limit - (now_ns + 999_999) // 1_000_000)
    return limit, ttl if ttl >= MIN_MOTION_MS and state_window(source_ms, now_ns) else 0


def stop():
    """Zero body velocity. Revoking ownership remains the guard's job."""
    return 0., 0., 0.


def move(vx=0., vy=0., wz=0.):
    """Build a candidate in m/s, m/s, rad/s. Never send or authorize it."""
    if (not all(isinstance(v, Real) and not isinstance(v, bool) and -1.5 <= v <= 1.5
                for v in (vx, vy, wz)) or math.hypot(vx, vy) > 1.):
        raise ValueError("invalid body velocity")
    return float(vx), float(vy), float(wz)


def forward(speed=.45):
    """Positive body x only. Speed is in metres per second."""
    command = move(speed)
    if command[0] < 0:
        raise ValueError("negative forward speed")
    return command


def policy_input(lease, twist, received_ms, now_ms, *, closed):
    """Consume either AUTO or TELEOP under the receiver lock, before float32 conversion.

    Twist alone cannot supply velocity. The original M5 guard decision must
    still permit this exact sample. The two modes have identical output paths.
    """
    if closed or not lease.permits(twist, received_ms, now_ms):
        return stop()
    vx, vy, wz = lease.velocity
    return forward(vx) if vx > 0 and not vy and not wz else move(vx, vy, wz)


# Same single-axis commands as the MOCK keypad. No diagonal or mixed-axis motion.
_KEYS = {"W": "ARROWUP", "S": "ARROWDOWN", "A": "ARROWLEFT", "D": "ARROWRIGHT"}
_SPEED = {"ARROWUP": .45, "ARROWDOWN": .35, "ARROWLEFT": .30, "ARROWRIGHT": .30,
          "Z": .60, "X": .60}


def keyboard(keys, *, deadman, speed=None):
    """Map the currently held keys to (pressed, candidate). Empty/conflicting inputs release.

    A caller must sample the *current* key set. A release is a deadman
    withdrawal, never an active zero command. The caller supplies the original
    input timestamp to its authority, separately from this pure conversion.
    """
    if deadman is not True:
        return False, stop()
    if isinstance(keys, str):
        keys = (keys,)
    if not isinstance(keys, (list, tuple, set, frozenset)) or len(keys) != 1:
        return False, stop()
    key = next(iter(keys))
    if not isinstance(key, str):
        return False, stop()
    key = key.upper().removeprefix("KEY")
    key = _KEYS.get(key, key)
    if key not in _SPEED:
        return False, stop()
    value = _SPEED[key] if speed is None else speed
    if not isinstance(value, Real) or isinstance(value, bool) or not 0 < value <= _SPEED[key]:
        return False, stop()
    if key == "ARROWUP":
        return True, forward(value)
    if key == "ARROWDOWN":
        return True, move(-value)
    if key in ("ARROWLEFT", "ARROWRIGHT"):
        return True, move(vy=value if key == "ARROWLEFT" else -value)
    return True, move(wz=value if key == "Z" else -value)
