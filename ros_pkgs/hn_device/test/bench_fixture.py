# SPDX-License-Identifier: Apache-2.0
"""In-memory M4 test inputs, encoded independently of the C IF-12 codec.

SIM_MCU is entirely synthetic. For MUJOCO only q and dq come from the M2
trace. Effort, temperature, IMU and status remain synthetic in both cases.
This module creates messages only. It never initializes ROS or opens a bus.
"""
import binascii
import math
from pathlib import Path
from struct import pack
import time


LEGS = ("FL", "FR", "RL", "RR")
AXES = ("hip", "thigh", "calf")
BOARDS = {"PCBA": (0x81, 0x50434201), "R7": (0x82, 0x52370001)}


def steady_ms():
    return time.monotonic_ns() // 1_000_000


def trace_samples(path, leg):
    """Yield (q, dq) triples in hip/thigh/calf order, in rad and rad/s."""
    if leg not in LEGS:
        raise ValueError("unknown leg")
    names = {f"{side}_{axis}_joint" for side in LEGS for axis in AXES}
    selected = tuple(f"{leg}_{axis}_joint" for axis in AXES)
    count = 0
    with Path(path).open(encoding="utf-8") as stream:
        for line in stream:
            fields = line.split()
            if len(fields) != 97 or int(fields[0]) != count or count >= 200:
                raise ValueError(f"invalid M2 row at step {count}")
            measured = {}
            for i in range(1, 97, 8):
                name = fields[i]
                q, dq = float(fields[i + 6]), float(fields[i + 7])
                if name not in names or name in measured or not (math.isfinite(q) and math.isfinite(dq)):
                    raise ValueError(f"invalid M2 joint {name} at step {count}")
                measured[name] = (q, dq)
            count += 1
            yield tuple(zip(*(measured[name] for name in selected)))
    if count != 200:
        raise ValueError(f"expected 200 M2 samples, received {count}")


def _scaled(x, scale=1000):
    """Round half away from zero as in the C++ IF-12 adapter."""
    value = x * scale
    if not -32768 <= value <= 32767:
        raise ValueError("value outside IF-12 int16 range")
    return math.floor(value + 0.5) if value >= 0 else math.ceil(value - 0.5)


class Fixture:
    def __init__(self, run_id, board="R7", leg="FL", source="SIM_MCU"):
        if board not in BOARDS or leg not in LEGS or source not in ("SIM_MCU", "MUJOCO"):
            raise ValueError("unknown simulation fixture")
        self.host_boot, self.mcu_boot, self.generation = run_id, 1, 1
        self.board, self.config = BOARDS[board]
        self.leg, self.source = leg, source

    def _frame(self, kind, can_id, seq, body, *, part=0, captured_ms=None,
               generation=None, mcu_boot=None):
        from hn_sim_interfaces.msg import BenchFrame, Frame

        header = pack("<4B5I2B", 1, kind, self.board, 1, self.config, self.host_boot,
                      self.mcu_boot if mcu_boot is None else mcu_boot,
                      self.generation if generation is None else generation, seq, part, 0)
        data = header + body.ljust(36, b"\0")
        crc = binascii.crc_hqx(pack("<H", can_id) + data, 0xFFFF)
        frame = Frame(id=can_id, len=64, data=list(data + pack("<H", crc)))
        return BenchFrame(captured_ms=steady_ms() if captured_ms is None else captured_ms,
                          firmware="sim-if12-v1", leg=self.leg, source=self.source, frame=frame)

    def feedback(self, seq, mcu_ms, q=(0.1, 0.8, -1.5), dq=(0., 0., 0.), *,
                 effort=(0., 0., 0.), temperature=(25., 25., 25.), fault=(0, 0, 0),
                 valid=7, **meta):
        """SI joint-side feedback, with synthetic effort in N·m and temperature in °C."""
        if any(len(values) != 3 for values in (q, dq, effort, temperature, fault)):
            raise ValueError("expected three axes")
        part = LEGS.index(self.leg)
        body = pack("<I", mcu_ms)
        for angle, speed, torque, temp, error in zip(q, dq, effort, temperature, fault):
            body += pack("<4hH", _scaled(angle), _scaled(speed), _scaled(torque), _scaled(temp, 10), error)
        return self._frame(0x21, 0x130 + part, seq, body + pack("<B", valid), part=part, **meta)

    def status(self, seq, mcu_ms, *, valid=63, flags=0, bus_mv=0, battery_permille=750,
               fault_bits=0, rejection=0, accepted=0, applied=0, **meta):
        body = pack("<3I4HIB", mcu_ms, accepted, applied, valid, flags, bus_mv, battery_permille,
                    fault_bits, rejection)
        return self._frame(0x20, 0x110, seq, body, **meta)

    def imu(self, seq, mcu_ms, *, accel=(0., 0., 9.81), gyro=(0., 0., 0.), valid=1, **meta):
        if len(accel) != 3 or len(gyro) != 3:
            raise ValueError("expected three acceleration and three angular velocity values")
        body = pack("<I6hB", mcu_ms, *(_scaled(a, 100) for a in accel), *(_scaled(w) for w in gyro), valid)
        return self._frame(0x22, 0x140, seq, body, **meta)

    def host_heartbeat(self, seq, **meta):
        """Wrong-direction input for rejection tests only."""
        return self._frame(0x12, 0x100, seq, b"", **meta)
