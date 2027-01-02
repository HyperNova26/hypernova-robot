# SPDX-License-Identifier: Apache-2.0
import json
import os

import pytest

from hn_sim.fixtures.axes import _build, run_scenarios


@pytest.fixture(scope="module")
def cases():
    return run_scenarios()


def test_results_are_serializable_and_closed(cases):
    assert json.loads(json.dumps(cases, allow_nan=False)) == cases
    source = "generated" if "HN_M6_INTERFACES_PREFIX" in os.environ else "fixture"
    for name, outcome in cases.items():
        assert outcome["passed"] and outcome["command_type"] == source, name
        assert outcome["qualified"] == (outcome["injection"] == "nominal")
        assert all(not t["output_active"] and not t["pending"] for t in outcome["trials"])


@pytest.mark.parametrize("board,buses", [
    ("pcba", ["USART2", "USART3", "UART4", "UART5"]),
    ("r7", ["UART4", "USART1", "USART3", "UART5"]),
])
@pytest.mark.parametrize("stage,width", [("single_axis", 1), ("single_leg", 3), ("fixed_body", 12)])
def test_all_named_slots_both_directions_and_measured_stop(cases, board, buses, stage, width):
    result = cases[f"{stage}_{board}"]
    assert result["qualified"] and len(result["trials"]) == 24 // width
    covered = set()
    for trial in result["trials"]:
        assert trial["accepted"] == trial["applied"] == 1
        assert trial["frames"] == (23 if width == 12 else 11)
        assert trial["stop_confirmed_after_cut_ms"] == 60
        post = trial["post_cut_ms_and_peak_rad_s"]
        assert post[0][0] == 20 and post[0][1] > .020 and post[1:] == [[40, 0.], [60, 0.]]
        assert len(trial["axes"]) == width
        for i, sample in enumerate(trial["axes"], start=trial["first_slot"]):
            leg, motor = divmod(i, 3)
            name = ("FL", "FR", "RL", "RR")[leg] + "_" + ("hip", "thigh", "calf")[motor] + "_joint"
            direction = 1 if leg % 2 == 0 else -1
            neutral = (direction * .1, .8 if leg < 2 else 1., -1.5)[motor]
            assert (sample["name"], sample["bus"], sample["motor_id"]) == (name, buses[leg], motor)
            assert sample["direction"] == direction and sample["gear_ratio"] == 6.33
            assert sample["zero_mrad"] == direction * (motor + 1)
            assert sample["fault"] == 0
            assert (sample["target_rad"] - neutral) * trial["sign"] == pytest.approx(.004 + i * .001)
            v = sample["measured_rad_s"]
            assert v == sample["target_rad_s"] and .0 < v * trial["sign"] <= .1
            assert abs(sample["measured_rad"] - neutral - .020 * v) <= .000500001
            covered.add((sample["bus"], motor, trial["sign"]))
    assert len(covered) == 24


@pytest.mark.parametrize("board", ["pcba", "r7"])
def test_denial_and_lost_evidence(cases, board):
    for stage in ("single_axis", "single_leg", "fixed_body"):
        base = f"{stage}_{board}_"
        for suffix in ("old_generation", "limit"):
            assert cases[base + suffix]["trials"][0]["applied"] == 0
        expired = cases[base + "disconnect"]["trials"][0]
        assert expired["applied"] == 1 and expired["expiry_after_apply_ms"] == 35
        assert expired["stop_confirmed_after_cut_ms"] is None
        lost = cases[base + "stop_missing"]["trials"][0]
        assert lost["applied"] == 1 and lost["reason"] == "MISSING_FEEDBACK"
        assert lost["stop_confirmed_after_cut_ms"] is None
    for stage in ("single_axis", "single_leg"):
        coast = cases[f"{stage}_{board}_coast"]["trials"][0]
        assert coast["reason"] == "STILL_MOVING" and coast["stop_confirmed_after_cut_ms"] is None
        assert all(v > .020 for _, v in coast["post_cut_ms_and_peak_rad_s"])
        assert not cases[f"{stage}_{board}_outside_mask"]["trials"][0]["applied"]
    for stage in ("single_leg", "fixed_body"):
        denied = cases[f"{stage}_{board}_prerequisite"]
        assert denied["trials"] == [] and denied["reason"] == "PREREQUISITE"
        assert cases[f"{stage}_{board}_axis_fault"]["trials"][0]["axes"][0]["fault"] == 32
    for change in ("wrong_bus", "wrong_sign", "wrong_zero", "wrong_ratio", "wrong_board", "duplicate_name"):
        assert cases[f"fixed_body_{board}_{change}"]["trials"][0]["accepted"] == 0
    reverse = cases[f"single_axis_{board}_reverse"]["trials"][0]["axes"][0]
    assert reverse["target_rad_s"] * reverse["measured_rad_s"] < 0
    assert cases[f"fixed_body_{board}_mixed"]["reason"] == "MIXED_SAMPLE"


def test_explicit_generated_headers_do_not_fall_back(monkeypatch, tmp_path):
    monkeypatch.setenv("HN_M6_INTERFACES_PREFIX", str(tmp_path))
    with pytest.raises(FileNotFoundError, match="HN_M6_INTERFACES_PREFIX"):
        _build(tmp_path)
