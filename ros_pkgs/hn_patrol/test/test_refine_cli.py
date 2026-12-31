# SPDX-License-Identifier: Apache-2.0
"""M17 shell integration with the M15 offline stubs. No build or ROS runtime."""
from functools import partial
import json

import pytest

import test_settle_cli as settle


@pytest.fixture
def refine(tmp_path, monkeypatch):
    stubs = 'set -- "$1" --gait-refine "${@:3}"\n' + settle.STUBS.replace("settle_audit.py)", "refine_audit.py)")
    monkeypatch.setattr(settle, "STUBS", stubs)
    return partial(settle.invoke, tmp_path)


@pytest.mark.parametrize("args", [
    ["patrol"], ["combined37"], [""], ["library", ""], ["library", "01"], ["delay20", "0"],
    ["delay120", "10"], ["combined13", "-1"], ["library", "5", "2"],
])
def test_reject_invalid_refine_arguments_before_build(refine, tmp_path, args):
    run = refine(*args)
    assert run.returncode == 2 and "Usage:" in run.stderr
    assert not (tmp_path / "builds").exists()


def test_refine_reserves_all_domains_before_build(refine, tmp_path):
    run = refine("combined13", "5", domain=96)
    assert run.returncode == 2 and "Reserve 5 consecutive" in run.stderr
    assert not (tmp_path / "builds").exists()


@pytest.mark.parametrize("args,name,count", [
    ([], "library", 2), (["combined13"], "combined13", 2),
    (["delay120", "1"], "delay120", 1), (["delay20", "9"], "delay20", 9),
])
def test_refine_layers_on_guarded_turn_and_audits_all_runs(refine, tmp_path, args, name, count):
    run = refine(*args)
    assert run.returncode == 0, run.stderr
    work, = tmp_path.glob("hn-m17.*")
    assert (tmp_path / "builds").read_text().splitlines() == [str(work)]
    assert "sim_scenes/pair360_map_v3/checksums.json" in (tmp_path / "archive").read_text().splitlines()
    records = [work / f"{name}-{i+1}" for i in range(count)]
    route = "library" if name == "library" else "patrol"
    for i, record in enumerate(records):
        assert (record / "log").read_text().splitlines() == [
            str(91+i), "LOCALHOST", "unset", str(record / "ros-log"), str(record / "ros-home"),
            "--root", str(work), "--work", str(record), "--data", str(tmp_path / "hypernova-data"),
            "--case", route, "--tracking", "margin", "--disturbance", name,
            "--timing", "--settle-wait", "5", "--turn", "--refine", "PASS stub"]
    assert (work / "audit-args").read_text().splitlines() == ["--name", name, *map(str, records)]
    assert json.loads((work / "refine.json").read_text()) == {"stub": True}


@pytest.mark.parametrize("failure", [dict(fail_domain=91), dict(audit_status=1)])
def test_refine_preserves_failed_attempts_and_returns_failure(refine, tmp_path, failure):
    assert refine(**failure).returncode == 1
    work, = tmp_path.glob("hn-m17.*")
    attempts = [work / "library-1", work / "library-2"]
    assert all((path / "log").is_file() for path in attempts)
    assert (work / "audit-args").read_text().splitlines() == ["--name", "library", *map(str, attempts)]
    assert (work / "refine.json").is_file()
