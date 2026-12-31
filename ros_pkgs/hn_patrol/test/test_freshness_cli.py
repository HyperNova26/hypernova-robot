# SPDX-License-Identifier: Apache-2.0
"""M19 paired CLI with the M18 isolated shell stubs. Never launch ROS or a build."""
import json

import pytest

from fastdds_trial import MODES, RMW
from test_fastdds_cli import invoke as fastdds
import test_settle_cli as settle


@pytest.fixture
def fresh(fastdds, monkeypatch):
    # Retain M18's dirty inherited environment and strict checks after setup.
    stubs = settle.STUBS.replace("--gait-fastdds", "--gait-fresh")
    monkeypatch.setattr(settle, "STUBS", stubs.replace("fastdds_audit.py)", "freshness_audit.py)"))
    return fastdds


@pytest.mark.parametrize("args", [
    [""], ["baseline"], ["patrol"], ["combined37"], ["latest"], ["2"], ["gap", ""],
    ["gap", "01"], ["delay120", "0"], ["delay20", "5"], ["library", "-1"],
    ["gap", "sync"], ["combined13", "2", "extra"],
])
def test_invalid_arguments_fail_before_build(fresh, tmp_path, args):
    result = fresh(*args)
    assert result.returncode == 2 and "Usage:" in result.stderr
    assert not (tmp_path / "builds").exists()


def test_gap_does_not_change_m18_allowed_conditions(fastdds, tmp_path):
    result = fastdds("gap")
    assert result.returncode == 2 and "Usage:" in result.stderr
    assert not (tmp_path / "builds").exists()


@pytest.mark.parametrize("domain", [0, -1, 93])
def test_domain_reservation_covers_both_modes(fresh, tmp_path, domain):
    result = fresh("gap", "4", domain=domain)
    assert result.returncode == 2 and not (tmp_path / "builds").exists()
    if domain > 0:
        assert "Reserve 8 consecutive local M19" in result.stderr


@pytest.mark.parametrize("args,name,pairs", [
    ([], "combined13", 2), (["delay20"], "delay20", 2), (["delay120", "1"], "delay120", 1),
    (["library", "3"], "library", 3), (["combined13", "1"], "combined13", 1),
    (["gap"], "gap", 2), (["gap", "4"], "gap", 4), (["edge", "2"], "edge", 2),
])
def test_freshness_runs_and_audits_in_balanced_order(fresh, tmp_path, args, name, pairs):
    result = fresh(*args, domain=92)
    assert result.returncode == 0, result.stderr
    work, = tmp_path.glob("hn-m19.*")
    assert (tmp_path / "builds").read_text().splitlines() == [str(work)]
    assert "sim_scenes/pair360_map_v3/checksums.json" in (tmp_path / "archive").read_text().splitlines()
    records = []
    for pair in range(1, pairs+1):
        for mode in (("sync", "async") if pair % 2 else ("async", "sync")):
            out = work / f"{name}-{mode}-{pair}"
            assert (out / "log").read_text().splitlines() == [
                RMW, MODES[mode], "0", "1", str(92+len(records)), "LOCALHOST", "unset",
                str(out / "ros-log"), str(out / "ros-home"), "--root", str(work), "--work", str(out),
                "--data", str(tmp_path / "hypernova-data"), "--case", "library" if name == "library" else "patrol",
                "--tracking", "margin", "--disturbance", {"gap": "combined13", "edge": "delay120"}.get(name, name),
                "--timing", "--settle-wait", "5", "--turn", "--refine", "--fastdds", mode,
                "--freshness", name if name in ("gap", "edge") else "latest", "PASS stub"]
            records.append(str(out))
    assert (work / "audit-args").read_text().splitlines() == ["--name", name, *records]
    assert json.loads((work / "freshness.json").read_text()) == {"stub": True}


@pytest.mark.parametrize("failure", [dict(fail_domain=91), dict(audit_status=1)])
def test_all_attempts_remain_available_on_failure(fresh, tmp_path, failure):
    assert fresh("gap", **failure).returncode == 1
    work, = tmp_path.glob("hn-m19.*")
    records = [work / f"gap-{suffix}" for suffix in ("sync-1", "async-1", "async-2", "sync-2")]
    assert all((record / "log").is_file() for record in records)
    assert (work / "audit-args").read_text().splitlines() == ["--name", "gap", *map(str, records)]
    assert (work / "freshness.json").is_file()
