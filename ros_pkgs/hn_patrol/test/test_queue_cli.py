# SPDX-License-Identifier: Apache-2.0
"""M20 queue batch scheduling with private shell stubs. No build or ROS."""
import json

import pytest

from fastdds_trial import MODES, RMW
from test_fastdds_cli import invoke as fastdds
import test_settle_cli as settle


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
    result = queue_cli(*args)
    assert result.returncode == 2 and "Usage:" in result.stderr
    assert not (tmp_path / "builds").exists()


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
    result = queue_cli(*args, domain=96)
    assert result.returncode == 0, result.stderr
    work, = tmp_path.glob("hn-m20.*")
    assert (tmp_path / "builds").read_text().splitlines() == [str(work)]
    assert "sim_scenes/pair360_map_v3/checksums.json" in (tmp_path / "archive").read_text().splitlines()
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
