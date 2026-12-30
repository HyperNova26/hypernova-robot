# SPDX-License-Identifier: Apache-2.0
"""M11 SIM fault injection at 44c6847 SimNav's LiDAR odometry publisher.

Only the map-frame x coordinate of the outgoing estimate changes. M1 compares
it with the same-stamp TF chain to within 1 mm. The adapter never computes an
authority decision and does not alter the simulator, TF, /odom or TRACKING.
"""
from collections import deque
from copy import deepcopy
import math
import os


SMALL_M = .0005
LARGE_M = .25
MISMATCH = "LOCALIZATION_MISMATCH"


class LocalizationTrial:
    """Wrap only this GuardedSimNav instance, keeping the original DDS writer."""

    def __init__(self, nav):
        domain = os.getenv("ROS_DOMAIN_ID", "")
        if (os.getenv("ROS_AUTOMATIC_DISCOVERY_RANGE") != "LOCALHOST" or os.getenv("ROS_STATIC_PEERS")
                or not domain.isdecimal() or not 0 < int(domain) <= 232
                or nav._node.get_name() != "hn_sim_nav"
                or getattr(nav._loc_odom, "topic_name", "") != "/localization/odometry"):
            raise ValueError("localization trial requires an isolated SimNav writer")
        self._nav, self._writer = nav, nav._loc_odom
        self._bias = 0.
        self._recent = deque(maxlen=32)  # Match M1's POSE_PAIR stamp despite DDS latency.
        self._proof = dict(small=None, large=None, restored=None)
        self._counts = dict(small=0, large=0, restored=0)
        self._unsafe_stamp = None
        nav._loc_odom = self

    def close(self):
        if self._nav._loc_odom is self:
            self._nav._loc_odom = self._writer

    def set_bias(self, metres):
        if type(metres) not in (int, float) or metres not in (0., SMALL_M, LARGE_M):
            raise ValueError("expected zero, SMALL_M or LARGE_M")
        self._bias = float(metres)

    def publish(self, msg):
        if (self._nav._loc_odom is not self or msg.header.frame_id != "pair360_map"
                or msg.child_frame_id != "mlx_lidar"):
            raise ValueError("unexpected localization publisher or frames")
        t = msg.header.stamp
        stamp = t.sec * 1_000_000_000 + t.nanosec
        x = msg.pose.pose.position.x
        if (not math.isfinite(x) or stamp < 0 or not 0 <= t.nanosec < 1_000_000_000
                or (self._recent and stamp <= self._recent[-1][0])):
            raise ValueError("invalid localization sample or repeated simulation stamp")
        outgoing = deepcopy(msg) if self._bias else msg
        if self._bias:
            outgoing.pose.pose.position.x += self._bias
        estimate = outgoing.pose.pose.position.x
        if not math.isclose(estimate - x, self._bias, rel_tol=0., abs_tol=1e-12):
            raise ValueError("localization bias not representable")
        self._writer.publish(outgoing)
        stage = "restored" if self._counts["large"] else None
        if self._bias:
            stage = "small" if self._bias == SMALL_M else "large"
        if stage:
            self._counts[stage] += 1
        self._recent.append((stamp, stage, x, estimate))

    def observe(self, diag):
        """Record a stage only once M1 has paired a sample from that stage."""
        for stamp, stage, truth, estimate in reversed(self._recent):
            if str(stamp) == diag.get("POSE_PAIR_stamp_ns"):
                break
        else:
            return
        if stage is None:  # Unbiased baseline before the large fault.
            return
        if (self._unsafe_stamp is None and stage != "small"
                and "true" in (diag.get("auto_eligible"), diag.get("teleop_eligible"))):
            self._unsafe_stamp = stamp
        if self._proof[stage] or diag.get("localization_status") != "1":  # STATUS_TRACKING
            return
        if stage == "large" and not self._proof["small"]:
            return
        if stage == "restored" and not self._proof["large"]:
            return
        reason = {"small": "READY", "large": MISMATCH, "restored": "HELD"}[stage]
        eligible = "true" if stage == "small" else "false"
        if (diag.get("reason") != reason or diag.get("auto_eligible") != eligible
                or diag.get("teleop_eligible") != eligible
                or diag.get("held") != ("false" if stage == "small" else "true")
                or diag.get("hold_cause") != ("" if stage == "small" else MISMATCH)
                or diag.get("POSE_PAIR") != ("INVALID" if stage == "large" else "CURRENT")
                or any(diag.get(k) != "CURRENT" for k in ("LOCALIZATION", "LIDAR_POSE", "BODY_TF"))):
            return
        self._proof[stage] = dict(stamp_ns=stamp, lidar_truth_x_m=truth, estimate_x_m=estimate,
                                  bias_m=estimate - truth, reason=reason, pose_pair=diag["POSE_PAIR"],
                                  hold_cause=diag["hold_cause"], tracking=True, held=diag["held"] == "true",
                                  auto_eligible=eligible == "true", teleop_eligible=eligible == "true")

    def evidence(self):
        return dict(deepcopy(self._proof), published=self._counts.copy(), m1_tolerance_m=.001,
                    unsafe_eligibility_stamp_ns=self._unsafe_stamp,
                    topic="/localization/odometry", axis="pair360_map.x")

    def verify(self):
        samples = list(self._proof.values())
        if self._unsafe_stamp is not None:
            raise AssertionError(f"M1 re-enabled control after injection at {self._unsafe_stamp} ns")
        if not all(samples) or not samples[0]["stamp_ns"] < samples[1]["stamp_ns"] < samples[2]["stamp_ns"]:
            raise AssertionError(f"missing or unordered M1 localization evidence: {self.evidence()}")
        return self.evidence()
