# SPDX-License-Identifier: Apache-2.0
"""Batched HYPER simulation limits for PyTorch, independent of Isaac Lab.

Create once with the exact joint order of the input tensors. Keep the policy's
raw action as last_action. Only send the returned target to the simulated PD.

    limits = HyperJointLimits(joint_names, device=raw_action.device, dtype=raw_action.dtype)
    target = limits.target_from_action(raw_action)
    joint, front = limits.soft_loss(actual_q)
    reward = reward - w_joint * joint - w_front * front

Use positive weights chosen by the trainer. No tensor passed in is modified.
"""
from __future__ import annotations

import json
import math
from pathlib import Path
from typing import Sequence

import torch


DEFAULT_PROFILE = Path(__file__).with_name("joint_limits_v0.1.json")


class HyperJointLimits:
    """Apply a simulation profile to tensors of shape (..., 12), in radians."""

    def __init__(self, joint_names: Sequence[str], profile_path: str | Path = DEFAULT_PROFILE,
                 *, device=None, dtype=torch.float32):
        profile = json.loads(Path(profile_path).read_text(encoding="utf-8"))
        if (profile["schema_version"] != 1 or profile["units"]["position"] != "rad"
                or profile["scope"]["hardware_approved"] is not False):
            raise ValueError("expected a simulation-only HYPER profile in radians")
        self.joint_names = tuple(joint_names)
        joints = profile["joints"]
        expected = {f"{leg}_{kind}_joint" for leg in ("FL", "FR", "RL", "RR")
                    for kind in ("hip", "thigh", "calf")}
        if len(self.joint_names) != 12 or set(self.joint_names) != expected or set(joints) != expected:
            raise ValueError("provide all 12 exact HYPER joint names once")
        if not dtype.is_floating_point:
            raise TypeError("expected floating point dtype")

        rule = profile["coupled_front_thigh"]
        self._slope = rule["slope"]
        self._cap = rule["command_intercept_rad"]
        self._soft_cap = rule["soft_intercept_rad"]
        self._scale = profile["reference_control"]["action_scale_rad"]
        if (sorted(rule["legs"]) != ["FL", "FR"] or self._slope < 0 or self._scale <= 0
                or not all(map(math.isfinite, (self._slope, self._cap, self._soft_cap, self._scale)))):
            raise ValueError("invalid front coupling or action scale")
        rows = []
        for name in self.joint_names:
            joint = joints[name]
            lo, hi = joint["command_rad"]
            sl, sh = joint["soft_rad"]
            nominal = joint["nominal_rad"]
            if not (math.isfinite(lo) and math.isfinite(hi) and lo <= sl <= nominal <= sh <= hi
                    and sl < sh):
                raise ValueError(f"invalid bounds for {name}")
            rows.append((lo, hi, sl, sh, nominal))
        for leg, sign in (("FL", 1), ("FR", -1)):
            hip = joints[f"{leg}_hip_joint"]["command_rad"]
            max_outward = max(0, sign * hip[0], sign * hip[1])
            if self._cap - self._slope * max_outward < joints[f"{leg}_thigh_joint"]["command_rad"][0]:
                raise ValueError(f"infeasible coupled bound for {leg}")

        self._lo, self._hi, self._sl, self._sh, self._nominal = torch.tensor(
            rows, device=device, dtype=dtype).unbind(-1)
        self._sign = self._lo.new_tensor([1, -1])

        def indices(kind):
            return torch.tensor([self.joint_names.index(f"{leg}_{kind}_joint") for leg in ("FL", "FR")],
                                device=device, dtype=torch.long)

        self._hips, self._thighs = indices("hip"), indices("thigh")

    def _check_layout(self, q: torch.Tensor) -> None:
        if q.ndim == 0 or q.shape[-1] != 12:
            raise ValueError("expected shape (..., 12)")
        if q.dtype != self._lo.dtype or q.device != self._lo.device:
            raise TypeError("match the limits' floating point dtype and device")

    def _front(self, q: torch.Tensor) -> tuple[torch.Tensor, torch.Tensor]:
        outward = (q.index_select(-1, self._hips) * self._sign).relu()
        return q.index_select(-1, self._thighs), self._slope * outward

    def project(self, q_target: torch.Tensor) -> torch.Tensor:
        """Clip independent targets first, then lower only the front thighs."""
        self._check_layout(q_target)
        if not torch.isfinite(q_target).all():
            raise ValueError("nonfinite joint target")
        clipped = q_target.clamp(self._lo, self._hi)
        thighs, offset = self._front(clipped)
        return clipped.index_copy(-1, self._thighs, torch.minimum(thighs, self._cap - offset))

    def target_from_action(self, raw_action: torch.Tensor) -> torch.Tensor:
        """Map raw actions to targets without altering the last_action observation."""
        self._check_layout(raw_action)
        return self.project(self._nominal + self._scale * raw_action)

    def soft_loss(self, actual_q: torch.Tensor) -> tuple[torch.Tensor, torch.Tensor]:
        """Return positive per-pose sums (joint excess, coupled excess) in radians."""
        self._check_layout(actual_q)
        if not torch.isfinite(actual_q).all():
            raise ValueError("nonfinite joint position")
        joint = ((self._sl - actual_q).relu() + (actual_q - self._sh).relu()).sum(-1)
        thighs, offset = self._front(actual_q)
        front = (thighs + offset - self._soft_cap).relu().sum(-1)
        return joint, front
