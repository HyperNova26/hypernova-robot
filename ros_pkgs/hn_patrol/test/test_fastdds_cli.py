# SPDX-License-Identifier: Apache-2.0
"""Check M18 scheduling, environment and record retention without building or using DDS."""
from functools import partial
import json

import pytest

from fastdds_trial import MODES, OVERRIDES, RMW
import test_settle_cli as settle


@pytest.fixture
def invoke(tmp_path, monkeypatch):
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
def test_invalid_arguments_do_not_build(invoke, tmp_path, args):
    result = invoke(*args)
    assert result.returncode == 2 and "Usage:" in result.stderr
    assert not (tmp_path / "builds").exists()


@pytest.mark.parametrize("domain", [0, -1, 95])
def test_reserve_two_positive_domains_per_pair(invoke, tmp_path, domain):
    result = invoke("library", "3", domain=domain)
    assert result.returncode == 2 and not (tmp_path / "builds").exists()
    if domain > 0:
        assert "Reserve 6 consecutive local M18" in result.stderr


@pytest.mark.parametrize("args,name,pairs", [
    ([], "delay20", 2), (["combined13"], "combined13", 2),
    (["delay120", "1"], "delay120", 1), (["library", "4"], "library", 4),
])
def test_fastdds_alternates_pairs_in_one_isolated_build(invoke, tmp_path, args, name, pairs):
    result = invoke(*args, domain=92)
    assert result.returncode == 0, result.stderr
    work, = tmp_path.glob("hn-m18.*")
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
                "--tracking", "margin", "--disturbance", name, "--timing", "--settle-wait", "5",
                "--turn", "--refine", "--fastdds", mode, "PASS stub"]
            records.append(str(out))
    assert (work / "audit-args").read_text().splitlines() == ["--name", name, *records]
    assert json.loads((work / "fastdds.json").read_text()) == {"stub": True}


@pytest.mark.parametrize("failure", [dict(fail_domain=91), dict(audit_status=1)])
def test_fastdds_keeps_each_attempt_on_failure(invoke, tmp_path, failure):
    assert invoke(**failure).returncode == 1
    work, = tmp_path.glob("hn-m18.*")
    runs = [work / f"delay20-{suffix}" for suffix in ("sync-1", "async-1", "async-2", "sync-2")]
    assert all((record / "log").is_file() for record in runs)
    assert (work / "audit-args").read_text().splitlines() == ["--name", "delay20", *map(str, runs)]
    assert (work / "fastdds.json").is_file()
