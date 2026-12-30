# SPDX-License-Identifier: Apache-2.0
"""Fractional SOC, not percentage points. All coefficients are simulation fixtures."""
from dataclasses import dataclass
from math import isfinite

RESERVE = 0.10


def fraction(value):
    return type(value) in (int, float) and isfinite(value) and 0 <= value <= 1


def decision(soc, remaining, direct, from_station, available=True):
    if not fraction(soc) or not all(type(x) in (float, int) and isfinite(x) and x >= 0
                                    for x in (remaining, direct, from_station)):
        return "ENERGY_UNKNOWN"
    if soc + 1e-12 >= remaining + RESERVE:
        return "CONTINUE"
    if from_station + RESERVE > 1 + 1e-12:
        return "TOO_LONG"
    if not available or (direct > 0 and soc + 1e-12 < direct + RESERVE):
        return "INTERVENTION"
    return "CHARGE"


@dataclass(frozen=True)
class Energy:
    per_m: float = 0.002
    per_inspection: float = 0.002
    version: str = "sim-distance-v1"

    def __post_init__(self):
        if not (0 < self.per_m <= 1 and 0 <= self.per_inspection <= 1):
            raise ValueError("invalid simulated consumption")

    def cost(self, distance, inspections=0):
        return distance * self.per_m + inspections * self.per_inspection
