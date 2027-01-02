# SPDX-License-Identifier: Apache-2.0
"""Recompute three trusted local SIM trials without writing to the recordings."""
import gzip
from contextlib import ExitStack, closing
import json
import os
from pathlib import Path
import sqlite3
import subprocess
import sys
from zipfile import ZipFile


ROOT = Path(__file__).resolve().parents[3]
if __name__ == "__main__":
    sys.path.insert(0, str(ROOT/"tools"))
    from hn_sim.replay.manifest import sha
    from hn_sim.replay.records import equal, loads, read
else:
    from .manifest import sha
    from .records import equal, loads, read

CASES = ("recover", "mismatch", "patrol")
FILES = ("audit.json", "restart.json", "source.json", "bundle.json", "patrol.db", "patrol.db.joints.sqlite3",
         "ticks.jsonl", "bus.jsonl.gz", "physics.npz")
MAP = ("SOURCE_COMMIT", "map.yaml", "map.png", "keepout_mask.yaml", "keepout_mask.png",
       "sim_nogo.yaml", "sim_nogo.pgm")


def build_dir(patrol: Path) -> Path:
    builds = list(patrol.glob("hn-m22.????????"))
    if patrol.is_symlink() or len(builds) != 1 or not builds[0].is_dir() or builds[0].is_symlink():
        raise ValueError("expected a single local patrol MCU build")
    return builds[0]


def _snapshot(folder, case):
    if folder.is_symlink() or (folder/"campus_v3").is_symlink():
        raise ValueError(f"{case} linked recording")
    files = (*FILES, "m36.json" if case == "patrol" else "m42.json", *("campus_v3/"+n for n in MAP))
    return {name: sha(folder/name) for name in files}


def _match(path, expected):
    # bool and int compare equal in Python. Match serialized JSON types as well.
    saved = read(path)
    if not equal(saved, expected):
        raise ValueError(f"replay differs from {path}")
    return saved


def _validate_raw(folder, case):
    # Legacy auditors use the default JSON parser. Reject ambiguous raw values
    # before they can be silently collapsed by those readers.
    for name, opener in (("ticks.jsonl", open), ("bus.jsonl.gz", gzip.open)):
        with opener(folder/name, "rb") as stream:
            for line in stream:
                if not isinstance(loads(line), dict):
                    raise ValueError(f"{case} malformed {name}")
    with ZipFile(folder/"physics.npz") as archive:
        keys = archive.namelist()
        if len(keys) != len(set(keys)):
            raise ValueError(f"{case} duplicate physics array")
    trial = read(folder/("m36.json" if case == "patrol" else "m42.json"))
    if trial["case"] != case:
        raise ValueError(f"{case} wrong trial")


def _patrol_cycles(folder, board):
    """Reconstruct GO targets and confirmed IF-12 observations independently of the joint log."""
    from hn_patrol.blackbox import AXIS_COUNT, STEP_MS
    from motor_peer import Motors
    from if12_feedback import SESSIONS, decode_feedback

    peer, sent = Motors(), set()
    slots = set(range(AXIS_COUNT))
    with (folder/"ticks.jsonl").open("rb") as ticks, gzip.open(folder/"bus.jsonl.gz") as bus:
        for line in bus:
            packet = loads(line)
            if packet["op"] == "send":
                for key, raw in packet["tx"].items():
                    slot = int(key)
                    peer.accept(slot, bytes.fromhex(raw), packet["us"]+43)
                    sent.add(slot)
            if packet["op"] != "report" or not packet["valid"]:
                continue
            tick = loads(ticks.readline())
            seq = tick["physics"]["seq"]
            if sent != slots or packet["confirmed"] != seq:
                raise ValueError("incomplete patrol bus cycle")
            sent.clear()
            # Even idle cycles consume a tick and advance the simulated motor peer.
            if tick["intent"] and tick["intent"]["run"]:
                now_us = (packet["sample_ms"] + STEP_MS) * 1000
                state = decode_feedback(packet, seq+1, now_us, session=SESSIONS[board])
                yield tick, peer.target, state
        if ticks.readline() or sent:
            raise ValueError("unmatched patrol bus cycle")


def _check_joint_sample(sample, tick, targets, state, names):
    intent = tick["intent"]
    if (not sample or sample["run_id"] != intent["run"] or sample["seq"] != state.applied
            or sample["step"] != tick["step"] or sample["attempt"] != intent["attempt"]
            or sample["phase"] != intent["phase"] or not sample["command_valid"]
            or not sample["feedback_valid"]):
        raise ValueError("patrol joint cycle mismatch")
    for i, (axis, name) in enumerate(zip(sample["axes"], names, strict=True)):
        if (axis["joint"] != name or axis["target_rad"] != targets[i]
                or (axis["position_rad"], axis["velocity_rad_s"], axis["torque_nm"])
                != (state.q[i], state.dq[i], state.tau[i])):
            raise ValueError("patrol joint value mismatch")


def verify_joints(folder, board, run_ids):
    """Compare both patrol jobs, streaming each mission in a single read transaction."""
    from hn_patrol.blackbox import history
    from hn_policy.limits import SLOTS

    counts = dict.fromkeys(run_ids, 0)
    with ExitStack() as stack:
        db = stack.enter_context(closing(sqlite3.connect((folder/"patrol.db").as_uri()+"?mode=ro", uri=True)))
        records = {run: stack.enter_context(history(db, run)) for run in counts}
        cycles = stack.enter_context(closing(_patrol_cycles(folder, board)))
        for tick, targets, state in cycles:
            run = tick["intent"]["run"]
            if run not in records:
                raise ValueError("patrol joint cycle mismatch")
            _, frames = records[run]
            _check_joint_sample(next(frames, None), tick, targets, state, SLOTS)
            counts[run] += 1
        for run, count in counts.items():
            log, frames = records[run]
            if (not count or log["board"] != board or not log["sealed"] or log["dropped"]
                    or log["frames"] != count or log["confirmed_frames"] != count or next(frames, None)):
                raise ValueError("incomplete patrol joint history")
    return dict(frames_by_run=counts, matched_axes=sum(counts.values())*len(SLOTS))


def _verify(patrol, data):
    # This subprocess has its own Python module cache and shared-library paths.
    sys.path[:0] = [str(ROOT/name) for name in (
        "ros_pkgs/hn_patrol/sim", "ros_pkgs/hn_gateway/sim", "ros_pkgs/hn_patrol",
        "ros_pkgs/hn_gateway", "firmware/hn_control/sim", "firmware/hn_control/test",
        "ros_pkgs/hn_device/test", "ros_pkgs/hn_motion_guard/sim", "tools", "runtime", "policies")]
    import gait_assets
    import sim_bundle

    build = build_dir(patrol)
    from patrol_profile import Profile
    profile = Profile.read(patrol)
    binary = build/"sanitized"/profile.bridge
    bundle = sim_bundle.bundle(patrol, build, m36=True)
    _match(patrol/"m32-build.json", bundle)
    _match(patrol/"m32-inputs.json", sim_bundle.inputs(patrol, m36=True, profile=profile))
    gait_assets.validate_assets(patrol, data)
    sys.path.append(str(patrol/"policies/route_walk"))
    from audits import restart_audit
    from audits import patrol_audit
    from audits import recovery_audit

    results, guards, runs = {}, set(), set()
    for case in CASES:
        folder = patrol/case
        evidence = _snapshot(folder, case)
        _match(folder/"bundle.json", bundle)
        _validate_raw(folder, case)
        source = read(folder/"source.json")
        guard = source["guard_run_id"]
        if type(guard) is not int or guard <= 0 or guard in guards:
            raise ValueError(f"{case} invalid or repeated guard session")
        guards.add(guard)
        if sha(binary) != bundle["bridges"]["sanitized"]:
            raise ValueError(f"{case} changed MCU binary")
        if case == "patrol":
            audit = patrol_audit.verify(folder, patrol, data, binary)
            restart = restart_audit.recover(folder, m36=True)
        else:
            audit = recovery_audit.verify(folder, patrol, data, binary, case)
            restart = restart_audit.recover(folder, m42=True)
        ids = restart["run_ids"]
        if (not all(isinstance(i, str) and i for i in ids) or runs.intersection(ids)
                or len(ids) != len(set(ids)) or len(ids) != (2 if case == "patrol" else 1)
                or audit["policy"]["guard_run_id"] != guard or restart["database_sha256"] != evidence["patrol.db"]):
            raise ValueError(f"{case} invalid or repeated run")
        runs.update(ids)
        results[case] = dict(audit=_match(folder/"audit.json", audit),
                             restart=_match(folder/"restart.json", restart), evidence=evidence)
        if case == "patrol":
            results[case]["joints"] = verify_joints(folder, profile.board, ids)
    for case, result in results.items():
        if _snapshot(patrol/case, case) != result["evidence"]:
            raise ValueError(f"{case} evidence changed during replay")
    current = sim_bundle.bundle(patrol, build, m36=True)
    if not equal(bundle, current):
        raise ValueError("patrol build changed during replay")
    _match(patrol/"m32-build.json", current)
    return results


def replay(patrol: Path, data: Path) -> dict:
    """Re-run the instrumented bridge only in a locally produced SIM workspace."""
    build = build_dir(patrol)
    libs, = build.glob("hn-link.????????/install/hn_interfaces/lib")
    env = dict(os.environ, LD_LIBRARY_PATH=f"{libs.absolute()}:/opt/ros/jazzy/lib",
               ASAN_OPTIONS="detect_leaks=0:halt_on_error=1", UBSAN_OPTIONS="halt_on_error=1",
               MUJOCO_GL="disable", PYTHONDONTWRITEBYTECODE="1", OPENBLAS_NUM_THREADS="1", OMP_NUM_THREADS="1")
    process = subprocess.run([sys.executable, "-B", __file__, patrol.absolute(), data.absolute()],
                             env=env, stdout=subprocess.PIPE)
    if process.returncode:
        raise ValueError("patrol raw replay failed")
    return loads(process.stdout)


if __name__ == "__main__":
    print(json.dumps(_verify(Path(sys.argv[1]), Path(sys.argv[2])), allow_nan=False))
