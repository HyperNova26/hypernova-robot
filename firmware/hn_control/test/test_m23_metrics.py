# SPDX-License-Identifier: Apache-2.0
"""Regression cases for physical stop evidence, independent of message success."""
import numpy as np
import pytest

from hn_policy.session import NOMINAL
from m23_audit import metrics
from m23_world import START, STEP


def evaluate(n, modify=None):
    q = np.tile(NOMINAL, (n, 1))
    pose = np.zeros((n, 7))
    pose[:, 2:4] = [.31, 1.]
    trace = dict(us=START + STEP * np.arange(1, n + 1), q=q, dq=np.zeros_like(q),
                 tau=np.zeros_like(q), mode=np.ones_like(q), feet=np.full(n, 15),
                 pose=pose, body_v=np.zeros((n, 6)), internal=np.zeros(n, bool),
                 trunk_contact=np.zeros(n, bool))
    if modify:
        modify(trace)
    return metrics(trace, START + STEP, [(START, np.array(NOMINAL))])


def test_half_second_is_401_samples_and_later_motion_resets_it():
    assert evaluate(400)["quiet_s"] is None
    assert evaluate(401)["quiet_s"] == .5
    assert evaluate(401)["supported_stop"]
    assert evaluate(802, lambda a: a["dq"].__setitem__((410, 11), .021))["quiet_s"] is None


@pytest.mark.parametrize("key,index,value", [
    ("body_v", (0, 0), .02), ("body_v", (0, 5), -.05), ("dq", (0, 5), -.02001),
])
def test_joint_and_body_criteria_are_simultaneous(key, index, value):
    def change(trace):
        trace[key][index] = value
    assert not evaluate(401, change)["supported_stop"]


@pytest.mark.parametrize("key,index,value", [
    ("feet", -1, 0), ("feet", 0, 7), ("internal", 1, True), ("trunk_contact", 1, True),
    ("body_v", (0, 2), .02), ("body_v", (0, 3), -.05), ("body_v", (0, 4), .05),
    ("q", (1, 11), -.89),
])
def test_quiet_is_insufficient_when_support_or_limits_failed(key, index, value):
    def change(trace):
        trace[key][index] = value
    result = evaluate(401, change)
    assert result["quiet_s"] == .5 and not result["supported_stop"]


def test_displacement_and_path_remain_distinct():
    def reverse(trace):
        trace["pose"][1, 0] = .05
    result = evaluate(401, reverse)
    assert result["residual_path_m"] == .1
    assert result["max_excursion_m"] == .05
    assert result["final_offset_m"] == 0.


def test_no_silent_gap_in_the_dwell():
    def skip(trace):
        trace["us"][50] += 1
    with pytest.raises(ValueError, match="observation gap"):
        evaluate(401, skip)


@pytest.mark.parametrize("key,index", [("q", (300, 11)), ("dq", (0, 0)), ("body_v", (21, 2)), ("pose", (3, 0))])
def test_corrupt_sample_invalidates_offline_evidence(key, index):
    with pytest.raises(ValueError, match="invalid observation vector"):
        evaluate(900, lambda a: a[key].__setitem__(index, np.nan))
