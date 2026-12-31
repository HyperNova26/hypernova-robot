# SPDX-License-Identifier: Apache-2.0
"""M16 command assembly using the isolated M15 shell stubs, without ROS."""
from functools import partial
import json

import pytest

import test_settle_cli as settle


@pytest.fixture
def turn(tmp_path, monkeypatch):
    # The shared harness passes the script and --gait-settle as its first two
    # arguments. Replace just that switch and the expected auditor in the stubs.
    stubs = 'set -- "$1" --gait-turn "${@:3}"\n' + settle.STUBS.replace("settle_audit.py)", "turn_audit.py)")
    monkeypatch.setattr(settle, "STUBS", stubs)
    return partial(settle.invoke, tmp_path)


@pytest.mark.parametrize("args", [
    ["baseline"], ["combined37"], [""], ["library", ""], ["library", "02"],
    ["delay20", "0"], ["delay120", "10"], ["library", "-1"], ["combined13", "5", "2"],
])
def test_invalid_turn_arguments_never_build(turn, tmp_path, args):
    result = turn(*args)
    assert result.returncode == 2 and "Usage:" in result.stderr
    assert not (tmp_path / "builds").exists()


def test_turn_domains_must_fit(turn, tmp_path):
    result = turn("library", "5", domain=96)
    assert result.returncode == 2 and "Reserve 5 consecutive" in result.stderr
    assert not (tmp_path / "builds").exists()


@pytest.mark.parametrize("args,name,count", [
    ([], "library", 2), (["combined13"], "combined13", 2),
    (["delay20", "1"], "delay20", 1), (["delay120", "9"], "delay120", 9),
])
def test_turn_always_uses_timing_and_five_tick_wait(turn, tmp_path, args, name, count):
    result = turn(*args)
    assert result.returncode == 0, result.stderr
    work, = tmp_path.glob("hn-m16.*")
    assert (tmp_path / "builds").read_text().splitlines() == [str(work)]
    assert "sim_scenes/pair360_map_v3/checksums.json" in (tmp_path / "archive").read_text().splitlines()
    records = [work / f"{name}-{i+1}" for i in range(count)]
    route = "library" if name == "library" else "patrol"
    for i, record in enumerate(records):
        assert (record / "log").read_text().splitlines() == [
            str(91+i), "LOCALHOST", "unset", str(record / "ros-log"), str(record / "ros-home"),
            "--root", str(work), "--work", str(record), "--data", str(tmp_path / "hypernova-data"),
            "--case", route, "--tracking", "margin", "--disturbance", name,
            "--timing", "--settle-wait", "5", "--turn", "PASS stub"]
    assert (work / "audit-args").read_text().splitlines() == ["--name", name, *map(str, records)]
    assert json.loads((work / "turn.json").read_text()) == {"stub": True}


@pytest.mark.parametrize("failure", [dict(fail_domain=91), dict(audit_status=1)])
def test_turn_keeps_failed_attempts_in_audit(turn, tmp_path, failure):
    assert turn(**failure).returncode == 1
    work, = tmp_path.glob("hn-m16.*")
    attempts = [work / "library-1", work / "library-2"]
    assert all((path / "log").is_file() for path in attempts)
    assert (work / "audit-args").read_text().splitlines() == ["--name", "library", *map(str, attempts)]
    assert (work / "turn.json").is_file()
