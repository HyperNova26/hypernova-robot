# SPDX-License-Identifier: Apache-2.0
"""Closed set of simulation configurations. No hardware or arbitrary module paths."""
from dataclasses import dataclass
import json

BRIDGES = {"R7": "loop_bridge", "L3_SIM": "loop_bridge_l3"}
POLICIES = ("CampusTrot", "OmniTrot", "HYPER4999")


@dataclass(frozen=True)
class Profile:
    board: str = "R7"
    policy: str = "CampusTrot"

    def __post_init__(self):
        if self.board not in BRIDGES or self.policy not in POLICIES:
            raise ValueError("UNKNOWN_PATROL_SIM_PROFILE")

    @property
    def bridge(self):
        return BRIDGES[self.board]

    @classmethod
    def read(cls, root):
        manifest = json.loads((root/"m32-inputs.json").read_text())
        if manifest.get("profile") != "M36":
            raise ValueError("EXPECTED_PATROL_SIM_PROFILE")
        return cls(manifest["board"], manifest["policy"])
