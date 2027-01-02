# SPDX-License-Identifier: Apache-2.0
"""SIM-only GO-M8010-6 peers. Only a valid wire command may change a target.

The outer loop supplies joint-side measurements in IF-12 leg-major order. A
passive brake persists until another valid command. Loss of FOC without a
brake instead yields zero drive after the synthetic per-axis watchdog. Neither
behavior is a claim about a physical drive, brake or emergency power cut.
"""
import binascii
import math
import struct

import numpy as np


TURN = 6.28318  # pinned SDK scale
PEAK, SPEED = 23.7, 30.0  # M18 v0.1, same torque-speed envelope as 44c6847
UNKNOWN, BRAKE, FOC = -1, 0, 1
_REVERSE = bytes(int(f"{x:08b}"[::-1], 2) for x in range(256))


def _crc(body):
    # GO CRC-16/KERMIT. Reverse bits around the standard library's CCITT core.
    crc = binascii.crc_hqx(body.translate(_REVERSE), 0)
    return bytes((_REVERSE[crc >> 8], _REVERSE[crc & 255]))


def _calibration(slot):
    if isinstance(slot, bool) or not isinstance(slot, (int, np.integer)) or not 0 <= slot < 12:
        raise ValueError("unknown GO slot")
    leg, motor_id = divmod(int(slot), 3)
    sign = 1 if leg in (0, 2) else -1
    return motor_id, sign * 6.33, sign * (motor_id + 1) / 1000.


def _counts(x):
    return int(math.copysign(math.floor(abs(x) + .5), x))


def _vector(values):
    data = np.asarray(values)
    if data.shape != (12,) or data.dtype.kind not in "fiu" or not np.isfinite(data).all():
        raise ValueError("expected twelve finite joint measurements")
    return data.astype(np.float64, copy=False)


class Motors:
    def __init__(self, watchdog_us=40000, brake_kd=1.5):
        if (type(watchdog_us) is not int or not 40000 <= watchdog_us < 1 << 63
                or type(brake_kd) not in (float, int) or not math.isfinite(brake_kd) or brake_kd < 0):
            raise ValueError("invalid simulated actuator settings")
        self.watchdog_us, self.brake_kd = watchdog_us, brake_kd
        self._now = 0
        self._mode = np.full(12, UNKNOWN, dtype=np.int8)
        self._until = np.zeros(12, dtype=np.int64)
        self._q, self._dq, self._ff, self._kp, self._kd = np.zeros((5, 12))

    def _advance(self, now_us):
        if (isinstance(now_us, bool) or not isinstance(now_us, (int, np.integer))
                or not self._now <= int(now_us) <= (1 << 63) - 1 - self.watchdog_us):
            self._mode[self._mode == FOC] = UNKNOWN
            raise ValueError("invalid motor clock")
        self._now = int(now_us)
        self._mode[(self._mode == FOC) & (self._until <= self._now)] = UNKNOWN

    def modes(self, now_us):
        self._advance(now_us)
        return self._mode.copy()

    @property
    def target(self):
        """Last decoded position per live FOC axis. Brakes have no angle target."""
        return np.where(self._mode == FOC, self._q, np.nan)

    def accept(self, slot, tx, now_us):
        self._advance(now_us)
        motor_id, r, zero = _calibration(slot)
        if (not isinstance(tx, bytes) or len(tx) != 17 or tx[:2] != b"\xfe\xee"
                or tx[2] & 15 != motor_id or tx[2] >> 4 not in (BRAKE, FOC)
                or _crc(tx[:15]) != tx[15:]):
            raise ValueError("invalid GO command")
        mode = tx[2] >> 4
        if mode == BRAKE:
            if any(tx[3:15]):
                raise ValueError("brake payload must be zero")
        else:
            tau, dq, q, kp, kd = struct.unpack_from("<hhiHH", tx, 3)
            self._q[slot] = (q * TURN / 32768 - zero) / r
            self._dq[slot] = dq * TURN / 256 / r
            self._ff[slot] = tau / 256 * r
            self._kp[slot] = kp / 1280 * r * r
            self._kd[slot] = kd / 1280 * r * r
            self._until[slot] = self._now + self.watchdog_us
        self._mode[slot] = mode

    def torques(self, q, dq, now_us):
        """Compute the drive at this physics step, in joint-side N m."""
        self._advance(now_us)
        q, dq = _vector(q), _vector(dq)
        with np.errstate(over="raise", invalid="raise"):
            drive = self._ff + self._kp * (self._q - q) + self._kd * (self._dq - dq)
            tau = np.where(self._mode == FOC, drive,
                           np.where(self._mode == BRAKE, -self.brake_kd * dq, 0.))
            v = np.clip(dq / SPEED, -1., 1.)
            return np.clip(tau, PEAK * np.maximum(-1. - v, -1.), PEAK * np.minimum(1. - v, 1.))

    def feedback(self, slot, q, dq, effort, now_us, error=0):
        """Encode measured joint values, never the target. Temperature is synthetic."""
        self._advance(now_us)
        motor_id, r, zero = _calibration(slot)
        mode = int(self._mode[slot])
        if mode == UNKNOWN or type(error) is not int or not 0 <= error <= 7:
            raise ValueError("no live GO request or invalid fault")
        if any(isinstance(x, bool) or not isinstance(x, (int, float, np.integer, np.floating))
               or not -32.768 <= x <= 32.767 for x in (q, dq, effort)):
            raise ValueError("measurement outside IF-12 range")
        p = _counts((zero + r * float(q)) * 32768 / TURN)
        v = _counts(r * float(dq) * 256 / TURN)
        t = _counts(float(effort) / r * 256)
        # Rounding a valid endpoint to a GO tick can push the inverse out of
        # the IF-12 int16 range. Never wrap or silently clip a measurement.
        inverse = ((p * TURN / 32768 - zero) / r, v * TURN / 256 / r, t * r / 256)
        if any(not -32768 <= _counts(x * 1000) <= 32767 for x in inverse):
            raise ValueError("quantized GO feedback outside IF-12 range")
        body = struct.pack("<BBBhhibH", 0xfd, 0xee, motor_id | mode << 4,
                           t, v, p, 30 + motor_id, error)
        if error:
            self._mode[slot] = UNKNOWN
        return body + _crc(body)
