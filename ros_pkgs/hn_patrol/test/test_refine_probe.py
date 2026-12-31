# SPDX-License-Identifier: Apache-2.0
"""M17 static contact evidence. The pinned asset check is explicitly opt-in."""
import json
import os
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

import refine_probe as probe


def evidence():
    event = dict(physics_step=17, active=True, geoms=[10, 20], separation_m=-.00001)
    row = dict(physics_step=17, active=True, geoms=[10, 20], leg="FR", mission_tick=0,
               mission_time_s=1/800, substep=1, qpos=[0., 0., .3, 1.] + [0.]*15,
               geometry=dict(geoms=[10, 20], convex_distance_m=-.00001))
    replay = dict(replay_match=True, recorded_passed=False, self_contact_steps=1,
                  warmup_steps=1, physics_steps=32, contact_examples=[event])
    return dict(contacts=[row], replay=replay, hardware_approved=False, policy_approved=False)


@pytest.mark.parametrize("bad", ["omitted", "wrong_step", "inactive", "pose", "nan", "quat",
                                 "wrong_geom", "time", "bogus_approval"])
def test_pre_step_evidence_is_bound_to_the_recording(bad):
    report = evidence()
    row, event = next(probe._records(report))
    if bad == "omitted":
        report["contacts"].clear()
    elif bad == "wrong_step":
        event["physics_step"] += 1
    elif bad == "inactive":
        event["active"] = False
    elif bad == "pose":
        row["qpos"].pop()
    elif bad == "nan":
        row["qpos"][8] = np.nan
    elif bad == "quat":
        row["qpos"][3] = .99
    elif bad == "wrong_geom":
        row["geometry"]["geoms"][0] += 1
    elif bad == "time":
        row["substep"] = 2
    else:
        report["hardware_approved"] = True
    with pytest.raises(ValueError):
        list(probe._records(report))


def test_minimum_includes_unmodified_parts_and_filters_only_world_contacts(monkeypatch):
    groups = dict(thigh=[2, 3], calf=[4], foot=[5], parent_child_hip=[6])
    monkeypatch.setattr(probe, "_parts", lambda model, leg: ([0, 1], groups))
    m = SimpleNamespace(geom=lambda i: SimpleNamespace(name=f"geom{i}"),
                        geom_bodyid=np.array([1, 1, 2, 2, 3, 4, 5, 0]))
    state = SimpleNamespace(contact=[
        SimpleNamespace(geom=np.array([5, 7]), dist=-.001, efc_address=0),
        SimpleNamespace(geom=np.array([1, 3]), dist=-.002, efc_address=1)])
    mj = SimpleNamespace(mj_geomDistance=lambda m, d, a, b, *args: -.002 if (a, b) == (1, 3) else .1)
    measured = probe._measure(mj, m, state, "FR")
    assert measured["trunk_distances"]["thigh"] == dict(
        distance_m=-.002, pair=["geom1", "geom3"], pairs=4)
    assert measured["self_contacts"] == [dict(pair=["geom1", "geom3"], active=True, distance_m=-.002)]


def test_filtered_parent_child_overlap_does_not_hide_other_geometry():
    gaps = {k: dict(distance_m=.004) for k in ("thigh", "calf", "foot", "parent_child_hip")}
    gaps["parent_child_hip"]["distance_m"] = -.0017
    measured = dict(self_contacts=[], trunk_distances=gaps)
    assert probe._passes("FR", False, False, measured)
    assert not probe._passes("FR", False, True, measured)
    for key in ("thigh", "calf", "foot"):
        gaps[key]["distance_m"] = 0.
        assert not probe._passes("FR", False, False, measured)
        gaps[key]["distance_m"] = .004
    measured["self_contacts"].append(dict(active=False))
    assert not probe._passes("FR", False, False, measured)


def test_positive_control_requires_active_matching_slab_contact_and_source_crossing():
    pair = ["hn_FR_thigh_thigh_c03_slab3", "hn_base_trunk_c05_slab4"]
    event = dict(pair=pair, distance_m=-.001, active=True)
    measured = dict(self_contacts=[event], trunk_distances=dict(thigh=dict(distance_m=-.001)))
    assert probe._passes("FR", True, True, measured)
    assert not probe._passes("FL", True, True, measured)
    assert not probe._passes("FR", True, False, measured)
    event["active"] = False
    assert not probe._passes("FR", True, True, measured)
    event["active"] = True
    event["distance_m"] = 0.
    assert not probe._passes("FR", True, True, measured)


@pytest.mark.skipif(not os.getenv("HN_REFINE_PROBE_ROOT"), reason="requires pinned SIM assets and M13/M16 logs")
def test_recorded_front_legs_and_static_positive_controls():
    artifacts = Path(__file__).resolve().parents[3] / "artifacts"
    paths = [artifacts/"m14-contact-timing-6c283d9"/"contacts.json"]
    paths.extend(artifacts/"m16-turn-d0357c5"/"probes"/f"contacts-{i}.json" for i in (1, 2))
    result = probe.compare(Path(os.environ["HN_REFINE_PROBE_ROOT"]),
                           Path(os.getenv("HN_DATA_DIR", "~/hypernova-data")).expanduser(), paths)
    assert result["passed"] and result["samples"] == 13
    assert set(result["positive_controls"]) == {"FR", "FL"}
    assert not result["dynamic_replay"] and not result["hardware_approved"] and not result["policy_approved"]
    for source in result["sources"]:
        for sample in source["samples"]:
            gap = sample["refined"]["trunk_distances"]["thigh"]
            assert gap["pairs"] == 180 and 0 < gap["distance_m"] < sample["source_gap_m"]
            assert not sample["refined"]["self_contacts"]
    json.dumps(result, allow_nan=False)
