# SPDX-License-Identifier: Apache-2.0
"""Synthetic M10 streams. No simulator, ROS graph or physical device."""
import json
import math

import pytest

from gait_audit import GaitAudit, PROFILE


JOINTS = json.loads(PROFILE.read_bytes())["joints"]
NAMES = tuple(reversed(JOINTS))
ZERO = [0.] * 12


def pose(**changes):
    return [changes.get(name, JOINTS[name]["nominal_rad"]) for name in NAMES]


@pytest.mark.parametrize("names", [None, NAMES[:-1], NAMES + ("extra",), NAMES[:-1] + (NAMES[0],),
                                    NAMES[:-1] + ("FL_hip",)])
def test_exact_joint_names(names):
    with pytest.raises(ValueError):
        GaitAudit(names)


def test_named_targets_count_ticks_and_constraints_separately():
    audit = GaitAudit(iter(NAMES))
    assert not audit.target(pose(FL_hip_joint=.3, FL_thigh_joint=.905, FR_hip_joint=.15))
    for _ in range(16):
        audit.feedback(pose(), ZERO)
    raw = pose(FR_hip_joint=-.3, FR_thigh_joint=.906, RL_calf_joint=-2.101)
    before = raw.copy()
    assert set(audit.target(raw)) == {"FR_coupled", "RL_calf_joint"}
    assert raw == before
    for _ in range(16):
        audit.feedback(pose(), ZERO)
    result = audit.summary()
    assert result["complete"] and not result["hardware_approved"] and not result["enforced"]
    assert result["samples"] == 2 and result["raw_outside_steps"] == 1
    assert result["by_constraint"] == {"FR_coupled": 1, "RL_calf_joint": 1}
    assert result["first_outside"]["step"] == 1 and result["first_outside"]["time_s"] == .02
    assert result["first_outside"]["target_rad"]["FR_hip_joint"] == -.3
    assert result["feedback"]["command"]["outside_steps"] == 0
    json.dumps(result, allow_nan=False)


def test_rounding_can_create_or_hide_a_coupling_violation():
    audit = GaitAudit(NAMES)
    assert audit.target(pose(FL_hip_joint=.2006, FL_thigh_joint=1.06855)) == ["FL_coupled"]
    for _ in range(16):
        audit.feedback(pose(), ZERO)
    assert audit.target(pose(FR_hip_joint=-.2001, FR_thigh_joint=1.0701)) == ["FR_coupled"]
    result = audit.summary()
    assert result["raw_outside_steps"] == result["outside_after_mrad_rounding"] == 1
    assert result["outside_either_steps"] == 2
    assert result["first_rounded_outside"]["time_s"] == 0.
    assert result["first_rounded_outside"]["target_rad"]["FL_hip_joint"] == .201
    assert result["rounded_by_constraint"] == {"FL_coupled": 1}
    assert result["first_outside"]["constraints"] == ["FR_coupled"]


def test_half_mrad_ties_round_away_from_zero():
    audit = GaitAudit(NAMES)
    audit.target(pose(FL_hip_joint=.3005, FR_hip_joint=-.3005))
    rounded = audit.summary()["first_rounded_outside"]["target_rad"]
    assert rounded["FL_hip_joint"] == .301 and rounded["FR_hip_joint"] == -.301


@pytest.mark.parametrize("leg,hip", [("FL", .2006), ("FR", -.2006)])
def test_applied_checks_rounded_coupling_and_preserves_proposal(leg, hip):
    audit = GaitAudit(NAMES)
    raw = pose(**{leg + "_hip_joint": hip, leg + "_thigh_joint": 1.06855})
    original = raw.copy()
    with pytest.raises(ValueError, match="unsafe applied"):
        audit.applied(raw)
    bounded = audit.applied(raw, comparison=True)
    assert raw == original and audit.applied(bounded) == bounded
    assert bounded[NAMES.index(leg + "_thigh_joint")] == 1.068


def test_comparison_rejects_nonfinite_before_projection():
    with pytest.raises(ValueError, match="finite"):
        GaitAudit(NAMES).applied(pose(FL_hip_joint=math.inf), comparison=True)


def test_feedback_separates_soft_command_model_and_speed_limits():
    audit = GaitAudit(NAMES)
    audit.target(pose())
    # 1.385 rad is between the soft and command coupling caps.
    audit.feedback(pose(FR_hip_joint=-.2, FR_thigh_joint=1.055), [30.] * 12)
    audit.feedback(pose(RL_hip_joint=1.1), [-30.01] + ZERO[1:])
    result = audit.summary()
    assert result["outside_either_steps"] == 0 and not result["complete"]
    fb = result["feedback"]
    assert fb["soft"]["first_outside"]["constraints"] == ["FR_coupled"]
    assert fb["soft"]["first_outside"]["time_s"] == 1 / 800
    assert fb["command"]["by_constraint"] == fb["upstream_model"]["by_constraint"] == {"RL_hip_joint": 1}
    assert fb["velocity"]["by_constraint"] == {NAMES[0]: 1}
    assert fb["velocity"]["first_outside"]["time_s"] == 2 / 800


def test_all_twelve_axes_must_be_quiet_for_400_intervals():
    audit = GaitAudit(NAMES)
    for step in range(401):
        if step % 16 == 0:
            audit.target(pose())
        assert not audit.joints_still
        audit.feedback(pose(), [-.02] * 12)
    assert audit.joints_still
    audit.feedback(pose(), ZERO[:-1] + [.02001])
    assert not audit.joints_still
    fb = audit.summary()["feedback"]
    assert fb["quiet_s"] == 0 and fb["longest_quiet_s"] == .5
    assert fb["first_still_s"] == 401 / 800


@pytest.mark.parametrize("bad", [None, ZERO[:-1], ZERO + [0.], [math.nan], [math.inf],
                                  ZERO[:-1] + [-math.inf], [False] * 12, ["0"] * 12])
def test_invalid_observations_and_targets_fail(bad):
    audit = GaitAudit(NAMES)
    for fn, args in [(audit.target, (bad,)), (audit.feedback, (bad, ZERO)), (audit.feedback, (pose(), bad))]:
        with pytest.raises(ValueError):
            fn(*args)
    assert not audit.joints_still and not audit.summary()["complete"]


def test_missing_substep_cannot_be_hidden_by_extra_samples_on_the_next_tick():
    audit = GaitAudit(NAMES)
    assert not audit.summary()["complete"]
    for n in (15, 17):
        audit.target(pose())
        for _ in range(n):
            audit.feedback(pose(), ZERO)
    assert not audit.summary()["complete"]
