# SPDX-License-Identifier: Apache-2.0
"""M36 SIM admission, alignment and one-use receiver sampling."""
from contextlib import closing

import pytest

from hn_gateway.patrol_gateway import PatrolGateway
from hn_patrol.corridor import CorridorPatrol, DrawnPatrol, drawn_aligned
from hn_patrol.route import CampusMap
from hn_patrol.sim_mission import drawn_patrol
from hn_patrol.velocity_lease import sample_after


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
def test_late_pair_or_stop_is_resampled_without_modification(seq, velocity):
    reader = Reader((42, 120, 180, .5), (seq, 121, 180, velocity))
    assert sample_after(reader, 42) == ((velocity, 0, 0), 121, 100, 180, 7)
    assert reader.sampled_decision["seq"] == seq


@pytest.mark.parametrize("consumed,expires,count", [(None, 180, 1), (42, 143, 1), (42, 180, 2), (41, 180, 2)])
def test_no_fabricated_grant_or_lease_extension(consumed, expires, count):
    reader = Reader((42, 120, expires, .5), (42, 128, expires, .5))
    assert sample_after(reader, consumed) == ((.5, 0, 0), 120 if count == 1 else 128, 100, expires, 7)
    assert reader.calls == count and reader.sampled_decision["seq"] == 42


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


def test_fresh_pair_is_immediate_but_late_cycle_reads_stop_before_inference():
    assert sample_after(Reader((42, 105, 180, .5)), 41)[0][0] == .5
    reader = Reader((42, 119, 180, .5), (43, 121, 200, 0))
    assert sample_after(reader, 41)[0][0] == 0
    assert reader.calls == 2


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


@pytest.mark.parametrize("vx", [-.33, 0.])
def test_delayed_auto_pair_uses_only_the_new_complete_read_or_stop(vx):
    reader = SplitReader((42, 121, 180, 0.), (43, 122, 200, vx))
    assert sample_after(reader, 41) == ((vx, 0, 0), 122, 100, 200, 7)
    assert reader.calls == 2 and reader.sampled_decision["seq"] == 43


@pytest.mark.parametrize("fields", [dict(retired=True), dict(mode=2), dict(velocity=None),
                                    dict(twist=[0., 0., 0.]), dict(twist=[.32, 0., 0.])])
def test_zero_withdrawal_manual_or_reversal_never_waits_for_a_pair(fields):
    reader = SplitReader((42, 121, 180, 0.), **fields)
    assert sample_after(reader, 41)[0] == (0., 0, 0) and reader.calls == 1


def test_incomplete_auto_pair_cannot_borrow_time_from_a_later_deadline():
    reader = SplitReader((42, 120, 143, 0.))
    assert sample_after(reader, 41)[0] == (0., 0, 0) and reader.calls == 1
