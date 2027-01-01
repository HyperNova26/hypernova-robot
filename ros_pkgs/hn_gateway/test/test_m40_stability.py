# SPDX-License-Identifier: Apache-2.0
"""Negative tests for the independent repeated patrol audit."""
import pytest

from m40_stability import arrivals, verify


def stop():
    tracking = dict(step=10, intent=dict(phase="NAV"), goal_name="HOME", generation=7,
                    dispatched=[[1., 0.], [0., 0.]], truth=[.12, 0., 0.])
    settling = dict(step=11, intent=dict(phase="VERIFY"), truth=[.11, 0., 0.], estimated=[.10, 0., 0.],
                    applied=[0., 0., 0.], stopped=False,
                    physics=dict(fault="", stopped=False, feedback_axes=12))
    final = dict(settling, step=12, stopped=True, physics=dict(settling["physics"], stopped=True))
    return tracking, settling, final


def test_stop_only_counts_on_joint_and_world_confirmation():
    record, = arrivals(stop())
    assert record["name"] == "HOME" and record["held_step"] == 12
    assert record["max_drift_m"] == pytest.approx(.01)


@pytest.mark.parametrize("field,value", [
    ("stopped", False), ("estimated", [.201, 0, 0]), ("truth", [.201, 0, 0]),
    ("truth", [.03, 0, 0]), ("applied", [.01, 0., 0.]),
])
def test_unconfirmed_or_out_of_bounds_visit(field, value):
    rows = stop()
    rows[-1][field] = value
    with pytest.raises(ValueError):
        arrivals(rows)


@pytest.mark.parametrize("field,value", [("stopped", False), ("feedback_axes", 11), ("fault", "INTERLOCK")])
def test_body_evidence_is_mandatory(field, value):
    rows = stop()
    rows[-1]["physics"][field] = value
    with pytest.raises(ValueError):
        arrivals(rows)


def test_transient_settling_excursion_survives_final_recovery():
    rows = stop()
    rows[1]["truth"][1] += .09
    with pytest.raises(ValueError, match="settling"):
        arrivals(rows)


def test_different_builds_cannot_form_a_series(tmp_path):
    for i in (1, 2, 3):
        folder = tmp_path/f"patrol-{i}"
        folder.mkdir()
        (folder/"bundle.json").write_text(str(i))
    with pytest.raises(ValueError, match="build changed"):
        verify(tmp_path)


@pytest.mark.parametrize("reuse", ["guard", "job"])
def test_repeated_records_do_not_count_as_independent_sessions(tmp_path, monkeypatch, reuse):
    import m40_stability

    def replay(folder):
        i = int(folder.name[-1])
        return dict(guard=1 if reuse == "guard" else i, runs=[str(i), "same" if reuse == "job" else f"b{i}"])

    monkeypatch.setattr(m40_stability, "patrol", replay)
    for i in (1, 2, 3):
        folder = tmp_path/f"patrol-{i}"
        folder.mkdir()
        (folder/"bundle.json").write_text("{}")
    with pytest.raises(ValueError, match="reused run identity"):
        verify(tmp_path)
