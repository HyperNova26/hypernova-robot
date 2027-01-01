# SPDX-License-Identifier: Apache-2.0
"""M36 SIM admission, alignment and one-use receiver sampling."""
from contextlib import closing

import pytest

from hn_gateway.patrol_gateway import PatrolGateway
from hn_patrol.corridor import CorridorPatrol, DrawnPatrol, drawn_aligned
from hn_patrol.route import CampusMap
from hn_patrol.sim_mission import drawn_patrol
from hn_patrol.velocity_lease import sample_once


class Reader:
    def __init__(self, *decisions):
        self.decisions = iter(decisions)
        self.calls = 0

    def command_with_generation(self):
        self.calls += 1
        seq, now, expires, vx = next(self.decisions)
        self.sampled_decision = dict(seq=seq)
        return (vx, 0, 0), now, 100, expires, 7


@pytest.mark.parametrize("seq,velocity", [(43, .25), (43, 0), (42, 0)])
def test_same_grant_is_vetoed_without_reading_a_future_pair(seq, velocity):
    reader = Reader((42, 120, 180, .5), (seq, 121, 180, velocity))
    sample, fault = sample_once(reader, 42)
    assert sample == ((.5, 0, 0), 120, 100, 180, 7)
    assert reader.calls == 1 and fault == "MOTION_INPUT_GAP"


@pytest.mark.parametrize("consumed,expires", [(None, 180), (42, 143), (42, 180), (41, 180)])
def test_no_fabricated_grant_or_lease_extension(consumed, expires):
    reader = Reader((42, 120, expires, .5), (42, 128, expires, .5))
    sample, fault = sample_once(reader, consumed)
    assert sample == ((.5, 0, 0), 120, 100, expires, 7)
    assert reader.calls == 1 and reader.sampled_decision["seq"] == 42
    assert bool(fault) == (consumed == 42)


def test_new_route_is_checked_before_persistence():
    campus = CampusMap.synthetic()
    spec = dict(name="trial", points=[dict(name="A", x=.75, y=.1, original=[[.4, .15]]),
                                     dict(name="B", x=1.5, y=0.)])
    with closing(drawn_patrol(":memory:", campus)) as patrol:
        saved = patrol.command("1", "save", **spec)
        patrol.command("approve", "approve", **saved)
        with pytest.raises(ValueError, match="STATION_REQUIRED"):
            patrol.command("2", "save", **spec, home=[.2, 0.], route_id=saved["route_id"])
        spec["points"][1]["name"] = "A"
        with pytest.raises(ValueError, match="DUPLICATE_WAYPOINT"):
            patrol.command("3", "save", **spec)
        assert patrol._route(saved["route_id"])["token"] == saved["token"]
        assert len(patrol.rows("SELECT id FROM routes")) == 1


def test_drawn_route_gateway_rejects_unconfigured_mission():
    with closing(CorridorPatrol(":memory:", CampusMap.synthetic())) as patrol:
        with pytest.raises(ValueError, match="WRONG_ENVIRONMENT"):
            PatrolGateway(patrol, None)
    with pytest.raises(ValueError, match="INVALID_ROUTE_POLICY"):
        DrawnPatrol(":memory:", CampusMap.synthetic(), plan_detour=None)


def test_rejoin_requires_alignment_and_clear_approach():
    campus = CampusMap.synthetic()
    path = [[0., 0.], [1., .1], [2., 0.]]
    review = dict(path=path, original=path, obstacles=[])
    assert drawn_aligned(campus, review, [0., 0., 0.])
    assert not drawn_aligned(campus, review, [0., 0., 1.])
    assert not drawn_aligned(campus, dict(review, obstacles=[[1., .5, .2]]), [0., 0., 0.])


@pytest.mark.parametrize("now", [105, 119])
def test_fresh_and_late_pairs_go_through_the_same_final_gate(now):
    reader = Reader((42, now, 180, .5), (43, 121, 200, 0))
    sample, fault = sample_once(reader, 41)
    assert sample[0][0] == .5 and not fault and reader.calls == 1


@pytest.mark.parametrize("change", [None, dict(accepted=24), dict(confirmed=22), dict(stop=12),
                                    dict(reason="MOTOR_CRC"), dict(failed_slot=0), dict(brake_answered=4094)])
def test_pre_admission_veto_reports_last_group_and_no_faulty_motor(change):
    from hn_gateway.diagnostics import FaultHistory
    good = dict(valid=True, applied=23, accepted=23, confirmed=23, sample_ms=7100)
    history = FaultHistory("one", "R7", good)
    cut = dict(reason="POLICY_REFUSED", stop=1, failed_slot=255, confirmed=23, accepted=23, detail=0,
               sent=4095, answered=4095, brake_answered=4095)
    observer = dict(source="SIM_OBSERVER", restart_allowed=False, state="PENDING", confirmed=23,
                    accepted=23, brake_axes=12, passive_model=False)
    if change:
        with pytest.raises(ValueError):
            history.observe("one", "R7", 7_130_000, dict(cut, **change), observer)
        return
    assert history.observe("one", "R7", 7_130_000, cut, observer)["support"] == "PENDING"
    fault = history.observe("one", "R7", 7_140_000, cut, dict(observer, state="UNSAFE"))
    assert fault["fault"] == "POLICY_REFUSED" and fault["axes"] == [] and not fault["restart_allowed"]
    assert fault["support"] == "UNSAFE" and fault["accepted"] == fault["confirmed"] == 23


class SplitReader(Reader):
    def __init__(self, *decisions, **first):
        super().__init__(*decisions)
        self.first = dict(mode=1, retired=False, velocity=[-.32, 0., -.49], twist=[-.33, 0., -.5]) | first

    def command_with_generation(self):
        sample = super().command_with_generation()
        if self.calls == 1:
            self.sampled_decision.update(self.first)
        return sample


@pytest.mark.parametrize("fields,gap", [
    (dict(retired=True), False), (dict(velocity=None), False), (dict(twist=[0., 0., 0.]), False),
    (dict(mode=2), True), (dict(twist=[.32, 0., 0.]), True),
    (dict(mode=2, twist=[-.32, 0., -.49], received_ms=99, issued_ms=100), True),
])
def test_stop_and_split_pair_are_distinguished_without_waiting(fields, gap):
    reader = SplitReader((42, 121, 180, 0.), **fields)
    sample, fault = sample_once(reader, 41)
    assert sample[0] == (0., 0, 0) and reader.calls == 1 and bool(fault) == gap


def test_incomplete_auto_pair_cannot_borrow_time_from_a_later_deadline():
    reader = SplitReader((42, 120, 143, 0.), (43, 122, 200, -.33))
    sample, fault = sample_once(reader, 41)
    assert sample == ((0., 0, 0), 120, 100, 143, 7) and reader.calls == 1
    assert fault == "MOTION_INPUT_GAP"
