# SPDX-License-Identifier: Apache-2.0
"""Join one local SIM build, independent physical replay and operator trials."""
from collections import Counter
from pathlib import Path
import sys

from hn_sim.acceptance.evaluate import check_sources, localization, ops_gate, sim_only
from hn_sim.acceptance.safety import check_physical_evidence, require, summarize
from hn_sim.replay import hardware
from hn_sim.scenarios import evidence as restart_evidence, remote_evidence
from hn_sim.replay.features import features
from hn_sim.replay.records import equal, read
from hn_sim.replay.replay import CASES, replay

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "ros_pkgs/hn_patrol/sim"))
from gait_assets import SOURCE
from sim_bundle import DDS, sha


def read_sim(path):
    data = read(path)
    sim_only(data)
    return data


def verify_runs(case, audit, restart):
    """Require a closed 12-axis recording and two restarts without a restored grant."""
    sim_only(audit)
    sim_only(restart)
    runs = audit["run_ids"] if case == "patrol" else [audit["run_id"]]
    require(case in CASES and audit["case"] == restart["case"] == case and restart["run_ids"] == runs
            and all(isinstance(i, str) and i.strip() for i in runs)
            and len(set(runs)) == len(runs) == (2 if case == "patrol" else 1), f"{case} execution IDs")
    require(len(restart["restarts"]) == 2 and all(
        type(r["active_goals"]) is int and r["active_goals"] == 0 and r["drive_enabled"] is False
        and r["stale_denied"] is True and r["reason"] == "RESTART"
        for r in restart["restarts"]), f"{case} restart granted motion")
    require(audit["policy_approved"] is False and type(audit["robots"]) is int and
            audit["robots"] == 1 and audit["board"] == "R7", f"{case} patrol boundary")
    check_physical_evidence(case, audit)
    wire, obs, steps = audit["wire"], audit["observer"], audit["steps"]
    require(all(type(wire.get(k)) is int for k in ("go_active", "go_replies", "completed", "crc_errors"))
            and obs.get("ok") is True and obs.get("accepted") == obs.get("confirmed") == steps
            and obs.get("sent") == obs.get("answered") == 0xfff
            and all(obs.get(k) is False for k in ("old", "early", "repeat", "rebound"))
            and audit["metrics"]["supported_stop"] is True, f"{case} unconfirmed physical stop")
    if case == "patrol":
        require(audit["outcome"] == "SUCCEEDED" and audit["fault"] == ""
                and 0 < audit["manual_steps"] < steps and 0 < audit["charged_steps"] < steps,
                "missing handover or charge")
    else:
        require(type(audit["nonzero_while_held"]) is int and audit["nonzero_while_held"] == 0
                and 0 < audit["lost_step"] < audit["stopped_step"] <= steps, "invalid position hold")
        approvals = [audit[k] for k in ("installed_step", "position_confirmed_step",
                                        "m1_released_step", "resumed_step")]
        if case == "recover":
            install, confirm, release, resume = approvals
            require(audit["outcome"] == "SUCCEEDED" and all(type(n) is int for n in approvals)
                    and audit["stopped_step"] <= install < confirm <= release <= resume <= steps,
                    "missing recovery order")
        else:
            require(audit["outcome"] == "HELD" and audit["rejected_scans"] > 0
                    and approvals == [None] * 4, "accepted bad position")
    return dict(outcome=audit["outcome"], steps=steps, replies=wire["go_replies"],
                run_ids=runs, restarts=len(restart["restarts"]))


def boundaries(root, patrol):
    guard = read_sim(patrol / "m38-guard.json")
    hazards = dict.fromkeys(("version", "estop", "held", "one_mode", "clock", "old", "future"), "HEALTH_UNSAFE")
    require(guard["outcomes"] == dict(hazards, frozen="HEALTH_STALE") and guard["if07_preserved"] is True
            and guard["diagnostic_grants"] == guard["nonzero"] == 0
            and min(guard["decisions"], guard["velocity_samples"]) > 0, "guard probe")
    ops, loc = read_sim(root/"ops.json"), read_sim(root/"localization.json")
    for report, module in ((ops, "operators"), (loc, "localization")):
        require(f"tools/hn_sim/{module}/verify.py" in report["sources"], "missing trial source")
        check_sources(report)
    ops_gate(ops)
    return dict(guard=guard, operator_checks=len(ops["checks"]), localization=localization(loc))


def evaluate(firmware, patrol, observer, *, data, l3=False):
    """Called only for newly built local artifacts. Archived files use manifest.verify."""
    root = patrol.parent
    require(firmware.parent == observer.parent == root, "different SIM workspaces")
    safety = summarize(firmware)
    shared = hardware.verify(firmware, patrol, observer)
    controls = boundaries(root, patrol)
    controls["restart"] = restart_evidence.verify(root)
    stops = read_sim(firmware/"stops/summary.json")
    build = read(patrol/"m32-build.json")
    require(build["dds"] == DDS and build["board"] == "R7" and build["policy"] == "CampusTrot"
            and build["reference"] == stops["assets"]["source_commit"] == SOURCE
            and build["actor_sha256"] == stops["assets"]["actor_sha256"], "different builds or inputs")
    cases, audits = {}, {}
    raw = replay(patrol, data)
    require(set(raw) == set(CASES), "incomplete patrol replay")
    for case in CASES:
        source = read(patrol/case/"source.json")
        require(source["board"] == build["board"] and all(equal(source[k], stops[k])
                for k in ("assets", "mujoco", "numpy")), f"{case} physical inputs")
        audit = audits[case] = raw[case]["audit"]
        trial = verify_runs(case, audit, raw[case]["restart"])
        cases[case] = dict(trial, guard_run_id=source["guard_run_id"], evidence=raw[case]["evidence"])
    matrix = features(audits, safety, shared["receiver"])
    remote = controls["remote"] = remote_evidence.verify(patrol, cases)
    web = (root/"web.log").read_text().splitlines()
    for key, checked, limit in (
        ("F01", "연결과 12축 응답이 유지돼도 LiDAR 표본이 만료되면 조작을 차단하는 UI를 확인했다.",
         "가상 화면 입력을 사용했다. 실물 센서 단선은 확인하지 않았다."),
        ("F19", "조기 귀환 보고서·미방문 사유·사건 이동·현재 경보와 인쇄용 본문을 대조했다.",
         "원본 형식의 시험 데이터를 사용했다. 브라우저의 PDF 파일 출력과 실물 자료는 미검증이다."),
    ):
        require(any(line.startswith("ok ") and (" - "+key+" ") in line and " # SKIP" not in line
                    for line in web), "missing handoff UI test "+key)
        matrix[key].update(verdict="PARTIAL", evidence=dict(source="web.log", checked=checked), limitations=limit)
    link = remote["interruptions"]
    matrix["F09"]["evidence"]["delayed_key"] = link["manual"]
    matrix["F09"]["limitations"] = "나머지 다섯 방향은 이 R7 통합 순찰에서 시험하지 않았다."
    matrix["F10"]["evidence"]["supervisor_revocation"] = link["manual"]
    matrix["F14"]["evidence"]["event_clip"] = remote["nominal"]["patrol"]["clip"]
    matrix["F16"]["evidence"]["position_disconnect"] = link["position"]
    matrix["F17"]["evidence"]["relay_restart"] = link["auto"]
    matrix["F17"]["limitations"] = "로컬 중계기 중단과 재접속을 시험했다. 실제 이동통신망 지연과 손실은 미검증이다."
    for key in ("F10", "F17"):
        matrix[key]["evidence"]["localhost_mock"] = dict(source="ops.json", checks=controls["operator_checks"])
    for key, trial in (("F07", "charge"), ("F12", "charge"), ("F16", "crash"), ("F17", "wss"),
                       ("F20", "device")):
        matrix[key]["evidence"]["independent_restart"] = controls["restart"][trial]
    matrix["F12"]["evidence"]["attended_campus_mock"] = controls["restart"]["campus"]
    matrix["F16"]["evidence"]["grid_search"] = dict(source="localization.json", **controls["localization"])
    if l3:
        from hn_sim.replay.l3 import verify
        shared["l3"] = verify(root/"l3", patrol/"recover/bus.jsonl.gz", cases["recover"]["steps"])
        matrix["F20"]["evidence"]["l3"] = shared["l3"]
    require(set(matrix) == {f"F{i:02}" for i in range(1, 21)} and matrix["F15"]["verdict"] == safety["f15"]
            and matrix["F16"]["verdict"] == controls["localization"]["f16"], "inconsistent coverage")
    return dict(reference=SOURCE, firmware=firmware.name, patrol=patrol.name, cases=cases, boundaries=controls,
                safety=safety, features=matrix, feature_counts=dict(Counter(f["verdict"] for f in matrix.values())),
                raw_replay_verified=True, acceptance="HELD", f16=matrix["F16"]["verdict"],
                real_trials=0, restart_allowed=False, physical_stop_approved=False, **shared)
