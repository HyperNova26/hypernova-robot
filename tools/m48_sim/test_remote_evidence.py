# SPDX-License-Identifier: Apache-2.0
"""Remote evidence must prove withdrawal, physical support and a distinct reconnect."""
import pytest

from m48_sim.remote_evidence import check_ticks, link


def record():
    rows = []
    for i in range(1, 6):
        intent = dict(run="a", connected=i in (1, 4), phase="NAV" if i == 1 else "HELD",
                      queue="ARMED" if i == 1 else "HELD", goal=None, canceling=False)
        physics = dict(board="R7", feedback_axes=12, simulation_only=True, fault="", terminal=i > 1,
                       stopped=i >= 3, state="SUPPORTED" if i >= 3 else "WALKING")
        rows.append(dict(step=i, intent=intent, physics=physics, manual=0, applied=[int(i == 1), 0, 0],
                         authorized=[int(i == 1), 0, 0], guard_stopped=i >= 3, stopped=i >= 3))
    return rows, dict(trigger_step=1, stopped_step=3, final_step=4, fault="auto")


@pytest.mark.parametrize("damage", [
    lambda r: r[0].update(applied=[0, 0, 0]),
    lambda r: r[1].update(authorized=[.1, 0, 0]),
    lambda r: r[1].update(position_confirmed=True),
    lambda r: r[2]["physics"].update(stopped=False),
    lambda r: r[2]["physics"].update(feedback_axes=11),
    lambda r: r[3]["intent"].update(connected=False),
    lambda r: r[3]["intent"].update(run="b"),
    lambda r: r[4].update(manual=1),
    lambda r: r.pop(2),
])
def test_no_credit_for_incomplete_stop(damage):
    rows, metrics = record()
    assert check_ticks(rows, metrics, "a")["post_loss_motion"] == 0
    damage(rows)
    with pytest.raises(ValueError):
        check_ticks(rows, metrics, "a")


@pytest.mark.parametrize("change", [dict(mode="MOCK"), dict(runs=["b"]), dict(tx_bytes=True),
                                    dict(transport="HTTP"), dict(passed=1), dict(fault="auto")])
def test_distinct_sessions(change):
    data = dict(mode="SIM", transport="WSS", runs=["a"], case="recover", passed=True,
                store_id="a"*32, tx_bytes=12, rx_bytes=100, max_rpc_ms=10, elapsed_s=1.,
                calls=dict(state=1, heartbeat=1, command=1, report=1, claim=1, release=1))
    link(data, "recover", ["a"])
    with pytest.raises(ValueError):
        link(dict(data, **change), "recover", ["a"])


def test_l3_interruptions_require_one_matching_board():
    rows, metrics = record()
    for row in rows:
        row["physics"]["board"] = "L3_SIM"
    assert check_ticks(rows, metrics, "a", board="L3_SIM")["post_loss_motion"] == 0
    with pytest.raises(ValueError):
        check_ticks(rows, metrics, "a")
    rows[3]["physics"]["board"] = "R7"
    with pytest.raises(ValueError):
        check_ticks(rows, metrics, "a", board="L3_SIM")
