# SPDX-License-Identifier: Apache-2.0
"""Offline checks for the association between a solver event and its pre-step pose."""
import pytest

from contact_probe import reconcile


@pytest.mark.parametrize("defect", ["omission", "timing", "geom", "distance", "inactive", "passed", None])
def test_diagnosis_cannot_replace_or_relabel_failed_solver_evidence(defect):
    row = dict(physics_step=342859, geoms=[312, 336], active=True)
    report = dict(replay_match=True, self_contact_steps=1, warmup_steps=179, recorded_passed=False,
                  contact_examples=[dict(row, separation_m=-.000001)])
    row["geometry"] = dict(convex_distance_m=-.000001)
    if defect == "omission":
        report["self_contact_steps"] += 1
    elif defect == "timing":
        row["physics_step"] += 1
    elif defect == "geom":
        row["geoms"] = [312, 323]
    elif defect == "distance":
        row["geometry"]["convex_distance_m"] *= -1
    elif defect == "inactive":
        row["active"] = False
    elif defect == "passed":
        report["recorded_passed"] = True
    if defect:
        with pytest.raises(ValueError):
            reconcile(report, [row])
    else:
        diagnosis = reconcile(report, [row])
        assert row["mission_time_s"] == 424.99375
        assert (row["mission_tick"], row["substep"]) == (21249, 11)
        assert not diagnosis["hardware_approved"] and not diagnosis["policy_approved"]
        assert not diagnosis["replay"]["recorded_passed"]
