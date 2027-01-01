# SPDX-License-Identifier: Apache-2.0
"""Exercise verify_sim.sh argument handling without building or starting ROS."""
import json
from pathlib import Path
import shutil
import subprocess

import pytest


SCRIPT = Path(__file__).with_name("verify_sim.sh").resolve()
# Only the filesystem utilities in the private PATH are executable. The real
# script still creates the batch and run directories and redirects each log.
STUBS = r"""
git() {
    case "$3" in
        rev-parse) echo "$TMPDIR/repo" ;;
        archive) printf '%s\n' "${@:4}" > "$TMPDIR/archive" ;;
        *) return 90 ;;
    esac
}
tar() { :; }
source() { :; }
colcon() { echo "$PWD" >> "$TMPDIR/builds"; }
python3() {
    case "${2##*/}" in
        -m|export_actor.py) return 0 ;;
        campus_gait.py)
            printf '%s\n' "$ROS_DOMAIN_ID" "$ROS_AUTOMATIC_DISCOVERY_RANGE" "${ROS_STATIC_PEERS-unset}" \
                "$ROS_LOG_DIR" "$ROS_HOME" "${@:3}"
            if [[ $ROS_DOMAIN_ID == "$FAIL_DOMAIN" ]]; then return 1; fi
            echo 'PASS stub' ;;
        settle_audit.py)
            printf '%s\n' "${@:3}" > "$PWD/audit-args"
            echo '{"stub":true}'
            return "$AUDIT_STATUS" ;;
        *) return 91 ;;
    esac
}
builtin source "$@"
"""


def invoke(tmp_path, *args, domain=91, fail_domain=0, audit_status=0, setup=""):
    tools = tmp_path / "bin"
    tools.mkdir()
    (tmp_path / "repo").symlink_to(SCRIPT.parents[3], target_is_directory=True)
    for tool in ("dirname", "mktemp", "mkdir", "grep", "tail", "realpath"):
        (tools / tool).symlink_to(shutil.which(tool))
    env = dict(PATH=str(tools), HOME=str(tmp_path), TMPDIR=str(tmp_path),
               ROS_DOMAIN_ID=str(domain), ROS_STATIC_PEERS="must_be_unset",
               FAIL_DOMAIN=str(fail_domain), AUDIT_STATUS=str(audit_status))
    return subprocess.run(["/bin/bash", "-c", setup + STUBS, "stub", str(SCRIPT), "--gait-settle", *args],
                          env=env, text=True, capture_output=True, timeout=5)


@pytest.mark.parametrize("args", [
    ["baseline"], ["patrol"], [""], ["library", ""], ["library", "05"], ["library", "6"],
    ["delay20", "5", "0"], ["delay120", "25", "10"], ["library", "10", "-1"],
    ["library", "5", ""], ["combined13", "25", "2", "extra"],
])
def test_invalid_settle_args_do_not_build(tmp_path, args):
    run = invoke(tmp_path, *args)
    assert run.returncode == 2 and "Usage:" in run.stderr
    assert not (tmp_path / "builds").exists()


def test_settle_rejects_domain_overflow_before_build(tmp_path):
    run = invoke(tmp_path, "library", "5", "5", domain=96)
    assert run.returncode == 2 and "Reserve 5 consecutive" in run.stderr
    assert not (tmp_path / "builds").exists()


@pytest.mark.parametrize("args,name,wait,count", [
    ([], "library", 5, 2), (["delay20"], "delay20", 5, 2),
    (["combined13", "10"], "combined13", 10, 2),
    (["library", "25", "1"], "library", 25, 1),
    (["delay120", "5", "9"], "delay120", 5, 9),
])
def test_settle_invocations_use_distinct_domains_and_all_recordings(tmp_path, args, name, wait, count):
    run = invoke(tmp_path, *args)
    assert run.returncode == 0, run.stderr
    work, = tmp_path.glob("hn-m15.*")
    assert (tmp_path / "builds").read_text().splitlines() == [str(work)]
    assert "sim_scenes/pair360_map_v3/checksums.json" in (tmp_path / "archive").read_text().splitlines()
    outputs = [work / f"{name}-{i+1}" for i in range(count)]
    route = "library" if name == "library" else "patrol"
    for i, path in enumerate(outputs):
        assert (path / "log").read_text().splitlines() == [
            str(91+i), "LOCALHOST", "unset", str(path / "ros-log"), str(path / "ros-home"),
            "--root", str(work), "--work", str(path), "--data", str(tmp_path / "hypernova-data"),
            "--case", route, "--tracking", "margin", "--disturbance", name,
            "--timing", "--settle-wait", str(wait), "PASS stub"]
    assert (work / "audit-args").read_text().splitlines() == [
        "--name", name, "--wait-ticks", str(wait), *map(str, outputs)]
    assert json.loads((work / "settle.json").read_text()) == {"stub": True}


@pytest.mark.parametrize("failure", [dict(fail_domain=91), dict(audit_status=1)])
def test_failed_run_or_audit_fails_batch_but_retains_all_attempts(tmp_path, failure):
    run = invoke(tmp_path, **failure)
    assert run.returncode == 1
    work, = tmp_path.glob("hn-m15.*")
    outputs = [work / "library-1", work / "library-2"]
    assert all((path / "log").is_file() for path in outputs)
    assert (work / "audit-args").read_text().splitlines()[-2:] == list(map(str, outputs))
    assert (work / "settle.json").is_file()


def test_relative_paths_survive_isolated_build(tmp_path):
    # The runner changes cwd before it exports the actor and starts the trial.
    # Resolving the final Python symlink would silently leave the selected venv.
    root = tmp_path / "caller"
    root.mkdir()
    (root / "nav prefix").mkdir()
    actor = root / "actor"
    actor.write_text('#!/bin/bash\nprintf "%s\\n" "$0" "$AMENT_PREFIX_PATH" "$TMPDIR" > actor-paths\n')
    actor.chmod(0o700)
    (root / "venv").symlink_to(actor)
    env = """
cd "$TMPDIR/caller"
export TMPDIR=.. HN_DATA_DIR="data root" HN_NAV2_PREFIX="nav prefix" HN_ACTOR_PYTHON=./venv
"""
    run = invoke(tmp_path, "library", "5", "1", setup=env)
    assert run.returncode == 0, run.stderr
    work, = tmp_path.glob("hn-m15.*")
    python, nav, tmp = (work / "actor-paths").read_text().splitlines()
    assert Path(python) == root / "venv"
    assert nav == str(root / "nav prefix") and tmp == str(tmp_path)
    trial = (work / "library-1" / "log").read_text().splitlines()
    assert trial[trial.index("--data") + 1] == str(root / "data root")
