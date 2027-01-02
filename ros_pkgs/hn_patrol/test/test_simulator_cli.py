# SPDX-License-Identifier: Apache-2.0
"""Exercise gait, Fast DDS and queue batch options through isolated shell stubs."""
from functools import partial
import json

import pytest

from fastdds_trial import MODES, OVERRIDES, RMW
import test_settle_cli as settle


def _gait_command(tmp_path, monkeypatch, mode):
    # The shell harness passes --gait-settle in $2. Replace the mode and its auditor together.
    stubs = 'set -- "$1" --gait-' + mode + ' "${@:3}"\n'
    stubs += settle.STUBS.replace("settle_audit.py)", f"{mode}_audit.py)")
    monkeypatch.setattr(settle, "STUBS", stubs)
    return partial(settle.invoke, tmp_path)


def _assert_rejected(result, tmp_path):
    assert result.returncode == 2 and "Usage:" in result.stderr
    assert not (tmp_path / "builds").exists()


def _single_build(result, tmp_path, pattern):
    assert result.returncode == 0, result.stderr
    work, = tmp_path.glob(pattern)
    assert (tmp_path / "builds").read_text().splitlines() == [str(work)]
    assert "sim_scenes/pair360_map_v3/checksums.json" in (tmp_path / "archive").read_text().splitlines()
    return work


def _assert_retained(work, name, attempts, report):
    assert all((path / "log").is_file() for path in attempts)
    assert (work / "audit-args").read_text().splitlines() == ["--name", name, *map(str, attempts)]
    assert (work / report).is_file()


@pytest.fixture
def turn(tmp_path, monkeypatch):
    return _gait_command(tmp_path, monkeypatch, "turn")


@pytest.mark.parametrize("args", [
    ["baseline"], ["combined37"], [""], ["library", ""], ["library", "02"],
    ["delay20", "0"], ["delay120", "10"], ["library", "-1"], ["combined13", "5", "2"],
])
def test_invalid_turn_arguments_never_build(turn, tmp_path, args):
    _assert_rejected(turn(*args), tmp_path)


def test_turn_domains_must_fit(turn, tmp_path):
    result = turn("library", "5", domain=96)
    assert result.returncode == 2 and "Reserve 5 consecutive" in result.stderr
    assert not (tmp_path / "builds").exists()


@pytest.mark.parametrize("args,name,count", [
    ([], "library", 2), (["combined13"], "combined13", 2),
    (["delay20", "1"], "delay20", 1), (["delay120", "9"], "delay120", 9),
])
def test_turn_always_uses_timing_and_five_tick_wait(turn, tmp_path, args, name, count):
    work = _single_build(turn(*args), tmp_path, "hn-m16.*")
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
    _assert_retained(work, "library", attempts, "turn.json")


@pytest.fixture
def refine(tmp_path, monkeypatch):
    return _gait_command(tmp_path, monkeypatch, "refine")


@pytest.mark.parametrize("args", [
    ["patrol"], ["combined37"], [""], ["library", ""], ["library", "01"], ["delay20", "0"],
    ["delay120", "10"], ["combined13", "-1"], ["library", "5", "2"],
])
def test_reject_invalid_refine_arguments_before_build(refine, tmp_path, args):
    _assert_rejected(refine(*args), tmp_path)


def test_refine_reserves_all_domains_before_build(refine, tmp_path):
    run = refine("combined13", "5", domain=96)
    assert run.returncode == 2 and "Reserve 5 consecutive" in run.stderr
    assert not (tmp_path / "builds").exists()


@pytest.mark.parametrize("args,name,count", [
    ([], "library", 2), (["combined13"], "combined13", 2),
    (["delay120", "1"], "delay120", 1), (["delay20", "9"], "delay20", 9),
])
def test_refine_layers_on_guarded_turn_and_audits_all_runs(refine, tmp_path, args, name, count):
    work = _single_build(refine(*args), tmp_path, "hn-m17.*")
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
    _assert_retained(work, "library", attempts, "refine.json")


@pytest.fixture
def fastdds(tmp_path, monkeypatch):
    stubs = 'set -- "$1" --gait-fastdds "${@:3}"\n' + settle.STUBS
    # Model inherited overrides including a setup script restoring them after the build.
    dirty = " ".join(f"{key}=unexpected" for key in OVERRIDES)
    stubs = stubs.replace("source() { :; }", f"source() {{ export {dirty}; }}")
    stubs = stubs.replace("settle_audit.py)", "fastdds_audit.py)")
    stubs = stubs.replace("campus_gait.py)", """campus_gait.py)
            for key in %s; do
                if [[ -v $key ]]; then echo "unexpected $key"; return 92; fi
            done
            printf '%%s\\n' "$RMW_IMPLEMENTATION" "$RMW_FASTRTPS_PUBLICATION_MODE" \\
                "$RMW_FASTRTPS_USE_QOS_FROM_XML" "$SKIP_DEFAULT_XML"
            """ % " ".join(OVERRIDES))
    monkeypatch.setattr(settle, "STUBS", stubs)
    return partial(settle.invoke, tmp_path)


@pytest.mark.parametrize("args", [
    ["baseline"], ["combined37"], [""], ["2"], ["library", ""], ["library", "01"], ["delay120", "0"],
    ["delay20", "5"], ["combined13", "-1"], ["delay20", "sync"], ["library", "1", "2"],
])
def test_invalid_arguments_do_not_build(fastdds, tmp_path, args):
    _assert_rejected(fastdds(*args), tmp_path)


@pytest.mark.parametrize("domain", [0, -1, 95])
def test_reserve_two_positive_domains_per_pair(fastdds, tmp_path, domain):
    result = fastdds("library", "3", domain=domain)
    assert result.returncode == 2 and not (tmp_path / "builds").exists()
    if domain > 0:
        assert "Reserve 6 consecutive local M18" in result.stderr


@pytest.mark.parametrize("args,name,pairs", [
    ([], "delay20", 2), (["combined13"], "combined13", 2),
    (["delay120", "1"], "delay120", 1), (["library", "4"], "library", 4),
])
def test_fastdds_alternates_pairs_in_one_isolated_build(fastdds, tmp_path, args, name, pairs):
    work = _single_build(fastdds(*args, domain=92), tmp_path, "hn-m18.*")
    records = []
    for pair in range(1, pairs+1):
        for mode in (("sync", "async") if pair % 2 else ("async", "sync")):
            out = work / f"{name}-{mode}-{pair}"
            assert (out / "log").read_text().splitlines() == [
                RMW, MODES[mode], "0", "1", str(92+len(records)), "LOCALHOST", "unset",
                str(out / "ros-log"), str(out / "ros-home"), "--root", str(work), "--work", str(out),
                "--data", str(tmp_path / "hypernova-data"), "--case", "library" if name == "library" else "patrol",
                "--tracking", "margin", "--disturbance", name, "--timing", "--settle-wait", "5",
                "--turn", "--refine", "--fastdds", mode, "PASS stub"]
            records.append(str(out))
    assert (work / "audit-args").read_text().splitlines() == ["--name", name, *records]
    assert json.loads((work / "fastdds.json").read_text()) == {"stub": True}


@pytest.mark.parametrize("failure", [dict(fail_domain=91), dict(audit_status=1)])
def test_fastdds_keeps_each_attempt_on_failure(fastdds, tmp_path, failure):
    assert fastdds(**failure).returncode == 1
    work, = tmp_path.glob("hn-m18.*")
    runs = [work / f"delay20-{suffix}" for suffix in ("sync-1", "async-1", "async-2", "sync-2")]
    _assert_retained(work, "delay20", runs, "fastdds.json")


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
    _assert_rejected(fresh(*args), tmp_path)


def test_gap_does_not_change_m18_allowed_conditions(fastdds, tmp_path):
    _assert_rejected(fastdds("gap"), tmp_path)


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
    work = _single_build(fresh(*args, domain=92), tmp_path, "hn-m19.*")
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
    _assert_retained(work, "gap", records, "freshness.json")


@pytest.fixture
def queue_cli(fastdds, monkeypatch):
    # Keep M18's inherited overrides and also start with async publication.
    stubs = settle.STUBS.replace("--gait-fastdds", "--gait-queue")
    stubs = stubs.replace("fastdds_audit.py)", 'queue_audit.py) echo called >> "$PWD/audit-count"')
    stubs = stubs.replace("source() { export ", "source() { export RMW_FASTRTPS_PUBLICATION_MODE=ASYNCHRONOUS ")
    monkeypatch.setattr(settle, "STUBS", stubs)
    return fastdds


@pytest.mark.parametrize("args", [
    [""], ["2"], ["combined13"], ["gap"], ["complete", ""], ["stall", "01"], ["stall", "-1"],
    ["complete", "0"], ["complete", "5"], ["stall", "async"], ["complete", "1", "stall"],
])
def test_invalid_queue_arguments_do_not_build(queue_cli, tmp_path, args):
    _assert_rejected(queue_cli(*args), tmp_path)


@pytest.mark.parametrize("domain", [0, -1, 97])
def test_queue_reserves_a_local_domain_per_run(queue_cli, tmp_path, domain):
    result = queue_cli("complete", "4", domain=domain)
    assert result.returncode == 2 and not (tmp_path / "builds").exists()


@pytest.mark.parametrize("args,attempts", [
    ([], ["complete-1", "stall-1"]),
    (["complete"], ["complete-1"]),
    (["stall"], ["stall-1"]),
    (["complete", "2"], ["complete-1", "complete-2"]),
    (["stall", "4"], ["stall-1", "stall-2", "stall-3", "stall-4"]),
])
def test_queue_runs_on_sync_fastdds_and_audits_all_attempts_once(queue_cli, tmp_path, args, attempts):
    work = _single_build(queue_cli(*args, domain=96), tmp_path, "hn-m20.*")
    for i, name in enumerate(attempts):
        out = work / name
        assert (out / "log").read_text().splitlines() == [
            RMW, MODES["sync"], "0", "1", str(96+i), "LOCALHOST", "unset",
            str(out / "ros-log"), str(out / "ros-home"), "--root", str(work), "--work", str(out),
            "--data", str(tmp_path / "hypernova-data"), "--case", "patrol", "--tracking", "margin",
            "--disturbance", "combined13", "--timing", "--settle-wait", "5", "--turn", "--refine",
            "--fastdds", "sync", "--freshness", "latest", "--queue-case", name.split("-")[0], "PASS stub"]
    assert (work / "audit-count").read_text().splitlines() == ["called"]
    assert (work / "audit-args").read_text().splitlines() == [str(work / name) for name in attempts]
    assert json.loads((work / "queue.json").read_text()) == {"stub": True}


@pytest.mark.parametrize("failure", [dict(fail_domain=91), dict(fail_domain=92), dict(audit_status=1)])
def test_failed_attempts_stay_in_the_queue_batch(queue_cli, tmp_path, failure):
    assert queue_cli(**failure).returncode == 1
    work, = tmp_path.glob("hn-m20.*")
    records = [work / "complete-1", work / "stall-1"]
    assert all((record / "log").is_file() for record in records)
    assert (work / "audit-count").read_text().splitlines() == ["called"]
    assert (work / "audit-args").read_text().splitlines() == list(map(str, records))
    assert (work / "queue.json").is_file()
