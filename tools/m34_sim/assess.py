#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""M34 cumulative SIM evidence. Successful reconstruction is not a motion grant."""
import argparse
from collections import Counter
import hashlib
import json
from pathlib import Path
import re

from m34_trace import CASES, read, require, sha, verify_case

ROOT = Path(__file__).resolve().parents[2]
INTERFACE = "44c6847207db06d232d8eee19bccab473123f815"
MAP = "c5cefdfcfa8df4245399c3574048bf19390d26da19bd939b8aa7b5324f125799"
HISTORY = {
    "m27": "269c07343e695ff05b9ff7b4448fa4e3c8861f7c90503ad2ab92f5b82263e63e",
    "m31": "e5ed3d78f78b354c10c027e37799f0f8aaefd4e46a4d979df0b29d76ad204b71",
    "m33": "67b5a445e7f6b0d99c932a82cbbb24b9a51570026948bda39261affea7ff7ca0",
}
OPERATOR_CHECKS = {
    "reject_invalid_rosters", "plaintext_denied", "client_certificate_required",
    "unlisted_ca_signed_certificate_denied", "tls13_verified_service", "origin_downgrade_denied",
    "read_and_revoke_roles_cannot_drive", "authenticated_identity",
    "exclusive_lease_and_certificate_binding", "revoke_requires_current_grant_and_supervisor",
    "revoke_stops_patrol", "revoked_operator_cannot_reclaim", "replacement_stays_held",
    "old_grant_and_ticket_denied", "fresh_approval_required", "no_heartbeat_no_motion",
    "expired_view_is_read_only", "old_token_retired", "delayed_retry_cannot_resume", "restart_locked",
    "updated_roster_excludes_old_client", "restart_old_input_denied", "released_session_denied",
    "history_preserved",
}
CLOSED = {
    "F02": "M33 pilot 511개 관측과 M34 화면의 평면 방향·수신 경과·왕복 지연, 속도·배터리 단위 시험",
    "F03": "M33 browser 및 2D·3D 방위별 충전소 투영",
    "F05": "M33 corridor와 offline 원경로·국소 변경·재승인",
    "F08": "M33 corridor 평면 Nav2 통로 우회와 필수점 도착",
    "F09": "M33 pilot·freeze·disconnect와 six-key 모의 카메라 및 6방향 보행",
    "F14": "M33 handoff 영상 사건 재전송·중복 방지",
    "F19": "M33 handoff 재생 중 경보와 조기 귀환 화면·PDF",
}


def sim_only(record):
    require(record["simulation_only"] is True and record["hardware_approved"] is False, "not SIM evidence")
    for key in ("policy_approved", "physical_stop_approved", "restart_allowed", "drive_enabled"):
        require(record.get(key, False) is False, "unexpected authorization")


def history(review, m33):
    prior = review/"m27/acceptance.json"
    require(sha(prior) == HISTORY["m27"] and sha(m33/"summary.json") == HISTORY["m33"], "historical verdict changed")
    original, last = read(prior), read(m33/"summary.json")
    sim_only(original)
    sim_only(last)
    paths = {"browser": "browser/browser.json", "handoff": "handoff/handoff.json",
             "six_key": "evidence/six-key/audit.json", "offline": "evidence/routes/corridor.json"}
    for key, path in paths.items():
        require(last[key] == read(m33/path), "missing M33 "+key)
    for case, audit in last["scenarios"].items():
        require(audit == read(m33/"evidence"/case/"audit.json"), "changed M33 "+case)
    log = (review/"display.log").read_text().splitlines()
    require(last["offline"]["map_version"] == MAP and "M34 verified pilot polls 511" in log
            and "# fail 0" in log and "# pass 8" in log, "pilot display regression missing")
    return original


def bench_gate(bench, bus_hash, completed):
    sim_only(bench)
    recorded = bench["recorded"]
    require(bench["passed"] and bench["output_symbols_absent"] and bench["replay_matched"]
            and bench["arm_compile"] and bench["interface"] == INTERFACE
            and bench["tx_frames"] == recorded["tx_frames"] == 0 and recorded["replay_matched"]
            and recorded["source_sha256"] == bus_hash and recorded["board"] == "R7"
            and recorded["reports"] == completed > 0 and recorded["if12_frames"] == 5*completed
            and recorded["go_replies"] == recorded["matched_axes"] == completed*12, "unverified receive-only path")
    require(bench["rejected_configs"] == 34 and bench["captures"] == 94 and len(bench["cases"]) == 8
            and {(c["board"], c["leg"]) for c in bench["cases"]} ==
            {(b, l) for b in ("PCBA", "R7") for l in ("FL", "FR", "RL", "RR")}
            and all(all(c[k] is True for k in ("expiry", "mcu_reboot", "restart", "bus_off", "dma"))
                    for c in bench["cases"]), "incomplete board bindings")


def check_sources(result):
    sim_only(result)
    paths = result["sources"]
    require(paths and all((ROOT/path).resolve().is_relative_to(ROOT) and sha(ROOT/path) == value
                          for path, value in paths.items()), "source version changed")


def ops_gate(ops):
    sim_only(ops)
    checks, tls = ops["checks"], ops["tls"]
    require(ops["passed"] and ops["mode"] == "MOCK" and ops["robot_count"] == 1
            and ops["external_access"] is False and tls["mutual"] is True and tls["version"] == "TLSv1.3"
            and tls["listener"] == "127.0.0.1" and checks.keys() == OPERATOR_CHECKS and all(v is True for v in checks.values()),
            "operator boundary failed")


def gates(out, audits, runs):
    bench, ops = read(out/"bench/bench.json"), read(out/"ops.json")
    diag, loc = read(out/"diagnostics/diagnostics.json"), read(out/"localization.json")
    check_sources(ops)
    ops_gate(ops)
    check_sources(loc)
    require(loc["checks_passed"] and loc["map_version"] == MAP and loc["acceptance_granted"] is False
            and loc["motion_authorized"] is False and len(loc["cases"]) == 10
            and all(c["decision"] == "HOLD" and c["motion_authorized"] is False for c in loc["cases"]),
            "unauthorized global recovery")
    bench_gate(bench, runs[0]["source_sha256"]["bus.jsonl.gz"], audits["complete"]["wire"]["completed"])
    require(bench["profile_sha256"] == sha(ROOT/"ros_pkgs/hn_device/test/m34_bench/profiles.json")
            and bench["arm_object_sha256"] == sha(out/"bench/arm/passive.o")
            and bench["captures_sha256"] == sha(out/"bench/captures.sha256"), "wrong BENCH profile or build")
    captures = (out/"bench/captures.sha256").read_text().splitlines()
    expected = sorted(f"{sha(path)}  captures/{path.name}" for path in (out/"bench/captures").iterdir())
    require(len(expected) == bench["captures"]*2 and sorted(captures) == expected, "missing or altered BENCH capture")
    sim_only(diag)
    crc = diag["crc"]
    require(diag["diagnostic_check_passed"] and diag["m31_cases"] == len(diag["runs"]) == 112
            and diag["real_trials"] == 0 and diag["unsafe_cases"] == 40 and diag["can_outages"] == 32
            and diag["m31_summary_sha256"] == HISTORY["m31"] and crc["live_history_verified"]
            and len(crc["live"]["rejected_mutations"]) == 7 and crc["run_id"] == runs[-1]["run"]["id"]
            and len(crc["hashes"]) == 6 and crc["hashes"].items() <= runs[-1]["source_sha256"].items()
            and [e["support"] for e in crc["events"]] == ["PENDING", "UNSAFE"]
            and all(e["run_id"] == crc["run_id"] and e["axes"] == ["RR_calf"] and e["brake_axes"] == 12
                    and e["hardware_support"] == "UNKNOWN" and e["restart_allowed"] is False
                    for e in crc["events"]), "unverified fault history")
    return dict(bench=bench["recorded"], rejected_configs=bench["rejected_configs"], operator_checks=len(ops["checks"]),
                m31_cases=diag["m31_cases"], unsafe=diag["unsafe_cases"], crc=crc, global_holds=len(loc["cases"]))


def matrix(original):
    from copy import deepcopy
    features = deepcopy(original["features"])
    failures = original["evidence"]["m6"]["blockers"]
    require(set(features) == {f"F{i:02d}" for i in range(1, 21)} and features["F15"]["SIM"]["status"] == "FAIL"
            and features["F15"]["SIM"]["failure"] and all(f["REAL"] == "NOT_RUN" for f in features.values())
            and set(failures) == {"JOINT_LIMIT_VIOLATION", "STABLE_STOP_UNCONFIRMED", "NO_PHYSICAL_EVIDENCE"},
            "missing safety or policy blocker")
    for key, evidence in CLOSED.items():
        row = features[key]["SIM"]
        require(row["status"] == "PARTIAL" and not row["failure"], "unexpected baseline")
        row.update(status="PASS", gap="")
        row["evidence"].append(evidence)
    features["F15"]["SIM"]["evidence"].append("M31 부분 고장 40건 및 M34 CRC 몸통 접지")
    recovery = features["F16"]["SIM"]
    recovery["evidence"].append("M33 국소 재정합·통로 변경, M34 전역 후보 탐색 10건 운행 보류")
    recovery["gap"] = "독립 방위·위치 기준 확보와 전역 복구 후 운영자 승인 경로 미검증"
    counts = {mode: dict(Counter(f[mode] if mode == "REAL" else f[mode]["status"] for f in features.values()))
              for mode in ("MOCK", "SIM", "REAL")}
    require(counts["SIM"] == {"PASS": 18, "PARTIAL": 1, "FAIL": 1}, "changed feature verdict")
    return dict(features=features, counts=counts, policy_blockers=failures, verdict="FAILED")


def write_json(path, obj):
    path.write_text(json.dumps(obj, ensure_ascii=False, indent=2, allow_nan=False)+"\n")


def publish(out, summary, runs):
    folder = out/"runs"
    folder.mkdir(exist_ok=True)
    lines = ["# M34 · 시뮬레이션 인수 결과", "",
             "**실물 구동 보류** · 한 대, Fast DDS 동기 발행, 가상 R7과 시험용 SteeringTrot.",
             "F15에서 제동 응답 12축을 확인했지만 몸통이 지면에 닿았다. 4999 정책도 미승인이다.",
             "F16에서 3 m 스캔의 전역 위치 후보가 모호해 자동 출발을 허용하지 않았다.", "",
             "## 실행별 인계", "",
             "실행 ID를 열면 요청 ID, 목표, 첫·마지막 12축 피드백, 미점검 사유와 원본 해시를 볼 수 있다.",
             "CRC 오류가 난 마지막 명령은 피드백 확인 수에서 제외했다. 지지 판정은 시나리오 종료 시점 기준이다.", "",
             "| 시나리오 | 실행 ID | 결과 | 사유 | 확인한 이동 주기 | 기체 지지 |", "| --- | --- | --- | --- | ---: | --- |"]
    for handoff in runs:
        run, case = handoff["run"], handoff["case"]
        rid = run["id"]
        audit = summary["scenarios"][case]
        handoff.update(simulation_only=True, hardware_approved=False, policy_approved=False, restart_allowed=False,
                       scenario_stop=audit["observer"]["state"], build=summary["build"])
        path = folder/(rid+".json")
        write_json(path, handoff)
        summary["handoffs"][rid] = {"case": case, "sha256": sha(path)}
        lines.append(f'| {case} | [{rid}](runs/{rid}.json) | {run["status"]} | {run["reason"] or "정상 귀환"} '
                     f'| {handoff["motion"]["confirmed_steps"]} | {handoff["scenario_stop"]} |')
    result = summary["boundaries"]
    lines.extend(["", "## 수신과 권한", "",
                  f'- 수신 전용 재생에서 GO 응답 {result["bench"]["go_replies"]:,}건, 송신 0건, 오구성 34건 거부.',
                  "- 로컬 MOCK 상호 TLS 인증·권한 시험 24건. 여섯 SIM 저장소를 각각 두 번 복구한 뒤 이전 허가로 출발한 건수 0건.",
                  "- [진단 이력](diagnostics/diagnostics.html)에서 M31 부분 고장 112건 중 지지 실패 40건과 이번 CRC를 대조했다.",
                  "", "## 누적 인수표", "",
                  "M27 기록 재검사, M31·M33 기록과 M34 시험을 종합했다. SIM 통과는 각 행의 시험 조건에 한정한다.",
                  "관제 자세는 평면 방향, 통로 우회는 평면 Nav2, 카메라는 모의 영상으로 시험했다. REAL 20개는 전부 미실시다.", "",
                  "| 기능 | MOCK | SIM | REAL에서 확인할 것 |", "| --- | --- | --- | --- |"])
    for key, f in summary["features"].items():
        lines.append(f'| {key} {f["name"]} | {f["MOCK"]["status"]} | {f["SIM"]["status"]} | {f["real_check"]} |')
    lines += ["", "[세부 판정 및 기록 해시](acceptance.json)", "",
              "지도 출처는 PAIR360 (Kim et al., IEEE RA-L 2024, ODbL 1.0)과 팀 촬영본(2026-11-15)이다.", ""]
    (out/"REPORT.md").write_text("\n".join(lines))
    write_json(out/"acceptance.json", summary)


def main(args):
    review = args.review
    baseline = history(review, args.m33)
    audits, runs = {}, []
    for case in CASES:
        audits[case], rows = verify_case(args.work, args.data, args.bridge, case)
        runs.extend(rows)
        print("M34 replay", case, audits[case]["fault"] or "SUCCEEDED", audits[case]["observer"]["state"])
    ids = {r["run"]["id"] for r in runs}
    require(len(ids) == 7 and all(re.fullmatch("[0-9a-f]{32}", uid) for uid in ids), "duplicate or invalid run ID")
    code = hashlib.sha256(b"".join(p.read_bytes() for p in sorted((ROOT/"ros_pkgs/hn_patrol/hn_patrol").glob("*.py"))))
    for r in runs:
        proof = r["run"]["provenance"]
        require(proof["code_sha256"] == code.hexdigest() and proof["map_version"] == MAP
                and proof["firmware"] == "hn_control-R7-SIM" and proof["joint_feedback"] == "IF12_GO_SIM_12",
                "provenance mismatch")
    bundle = read(args.work/"m32-build.json")
    build = {k: bundle[k] for k in ("reference", "policy", "board", "bridges", "dds", "generated_limits")}
    build["manifest_sha256"] = sha(args.work/"m32-build.json")
    files = ("bench/bench.json", "diagnostics/diagnostics.json", "diagnostics/diagnostics.html", "ops.json",
             "localization.json", "display.log")
    result = dict(schema=1, simulation_only=True, hardware_approved=False, policy_approved=False, real_trials=0,
                  physical_stop_approved=False, robots_per_trial=1, restart_allowed=False, history_sha256=HISTORY,
                  build=build, scenarios=audits, handoffs={}, boundaries=gates(review, audits, runs),
                  review_sha256={path: sha(review/path) for path in files}, **matrix(baseline))
    publish(review, result, runs)
    print("M34 verified", result["counts"], "acceptance", result["verdict"], "REAL NOT_RUN")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("work", "data", "bridge", "m33", "review"):
        parser.add_argument("--"+name, type=Path, required=True)
    main(parser.parse_args())
