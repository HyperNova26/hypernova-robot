#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Relate observed MOCK/SIM results to the F01–F20 contract, without authorizing hardware."""
import argparse
from collections import Counter
import json
from pathlib import Path
import re

if __package__:
    from .evidence import CASES, ROOT, check, gather
else:
    from evidence import CASES, ROOT, check, gather


# A passing simulation is not a substitute for any of these observations.
REAL_CHECKS = {
    "F01": "Jetson·MCU·센서 기동 순서와 준비 신호 유실",
    "F02": "실측 자세·속도·잔량과 관제 수치 및 지연 비교",
    "F03": "캠퍼스 기준점·충전소의 실측 위치와 지도 정합",
    "F04": "현장 경유점과 카메라 점검 방향 대조",
    "F05": "변경된 통행 금지 구역에서 출발 차단과 재승인",
    "F06": "기체 전원 복구 후 승인 판본과 과거 결과 보존",
    "F07": "기체 시계 보정·재접속 시 중복 출발 방지",
    "F08": "실제 경사·마찰·적재에서 통로와 정지 거리 확인",
    "F09": "카메라·무선 지연과 키 해제 후 실제 정지",
    "F10": "운영자 교대와 수동 인계 중 단일 명령원 확인",
    "F11": "취소·귀환 때 MCU 응답과 몸체 정지 대조",
    "F12": "팩 교체·충전 분리·잔량 재확인과 재승인",
    "F13": "실제 카메라의 조도·노출·촬영 시각과 오판율",
    "F14": "무선 복구 후 실영상 사건 전송과 확인 기록",
    "F15": "독립 비상 차단·접촉기 상태·모터 전압과 기체 지지",
    "F16": "실제 가림·위치 상실 후 재위치 추정과 재승인",
    "F17": "무선·CAN FD·RS-485 단절과 재접속 시 명령 만료",
    "F18": "기체·보드·펌웨어 식별과 12축 관측 및 시계 대조",
    "F19": "현장 영상·미방문 사유·재생 중 경보와 인계서 비교",
    "F20": "장치 연결 상태에서 전원 격리와 BENCH 송신 부재 확인",
}


# Each cell names the required evidence and any part of the criterion left open.
# Refer to actual pytest node IDs in the output, including the parameter variants.
def matrix(evidence):
    cases = {name: [i["id"] for i in runs] for name, runs in evidence["runs"].items()}
    expected = {p + "/" + c for p, cases_ in CASES.items() for c in cases_}
    check(set(evidence["trials"]) == expected and set(cases) == expected | {"mock/complete", "mock/stall"},
          "incomplete profile coverage")
    tests = evidence["tests"]

    def test(name, n=1):
        matches = [t for t in tests if t.split("::")[-1].split("[")[0] == "test_"+name]
        check(len(matches) == n and len(set(matches)) == n, f"missing or duplicate evidence: {name}")
        return matches

    def cell(*items, gap="", failure=""):
        sources = []
        for item in items:
            if isinstance(item, list):
                sources.extend(item)
            else:
                check(item in cases or item in ("m6", "m22", "bench", "crc"), "unknown evidence")
                sources.append(item)
        status = "FAIL" if failure else "NOT_RUN" if not sources else "PARTIAL" if gap else "PASS"
        return dict(status=status, evidence=sources, gap=gap, failure=failure)

    browser = evidence["browser"]
    ui = ["browser"] if browser else []
    pdf = browser and browser["pdf"]["text_verified"]
    sim_ui = ["browser_sim"] if evidence["browser_sim"] else []
    sim_pdf = sim_ui and evidence["browser_sim"]["pdf"]["text_verified"]
    sim_history = test("f06_sim_scheduled_revision_history")
    faults = test("fault_clear_reconnect_never_implies_motion", 6)
    cancel = test("f11_terminal_request_waits_for_stop_and_rejects_late_arrival", 3)
    alerts = test("f14_mock_offline_replay")
    handover = test("f19_mock_early_return_report")
    frozen = test("f18_frozen_revision_and_missing_evidence", 2)
    check({n.split("[")[-1] for n in frozen} == {"MOCK]", "SIM]"}, "missing F18 environment")
    guard = test("read_only_sim_guard")
    recovery = test("f16_sim_recovery", 4)
    arrival = test("f13_sim_arrival_guard", 4)
    inspection = test("f13_sim_repeated_panel")
    session = test("f17_reconnect_restores_events_and_receipts_without_restoring_motion")
    revision = test("f04_route_round_trip")
    buttons = test("f09_measured_motion_and_release", 4)
    stale = test("f09_fresh_session_does_not_extend_an_old_command_or_view")
    ownership = test("f10_single_owner_and_manual_detour_require_a_valid_rejoin")
    previous = test("pause_or_failed_resume_does_not_clear_a_crossing")
    protection = test("f20_mock_record_and_control_stay_in_their_own_environment")
    stop = []
    if not evidence["crc"]["supported"]:
        stop.append("CRC 오류 후 12축 제동 응답에도 몸통 접지")
    if any(not r["stop_confirmed"] for r in evidence["m6"]["policy_4999"].values()):
        stop.append("4999 정책의 안정 정지 미확인")
    if "JOINT_LIMIT_VIOLATION" in evidence["m6"]["blockers"]:
        stop.append("4999 원본 목표가 팀 관절 한계 초과")

    results = {
        "F01": (cell(test("f01_connected_tab_cannot_arm_with_stale_observations")),
                cell(guard, test("unconfirmed_or_stale_input_cannot_start"), "m26/scan")),
        "F02": (cell(test("f02_rotation_is_not_forward_motion", 2), gap="센서 장착 위치 효과는 SIM에서 확인"),
                cell(test("f02_sim_body_twist_during_rotation"), "m26/patrol", gap="자세와 통신 지연의 화면 수치 대조")),
        "F03": (cell(test("f03_v3_mask_revision_blocks_departure"), ui, gap="독립 3D 좌표 대조"),
                cell(test("missing_layers_never_fall_back_to_2d", 4), test("changed_bytes_rejected_even_with_matching_source", 5),
                     "m24/complete", "m26/patrol", gap="3D 표시의 충전소 투영 오차")),
        "F04": (cell(revision), cell(sim_history)),
        "F05": (cell(test("f05_local_repair_and_approval"), test("f05_required_visit_missing"),
                     test("f05_approval_change_while_moving"), test("f03_v3_mask_revision_blocks_departure")),
                cell(test("f05_sim_invalid_approval_and_reuse"), sim_history, gap="국소 수정 전후 비교는 MOCK에서 확인")),
        "F06": (cell(test("f06_revision_history")), cell(sim_history)),
        "F07": (cell(test("f07_mixed_queue_across_midnight"), "mock/complete"),
                cell(sim_history, test("restart_after_virtual_day", 2), "m24/complete")),
        "F08": (cell(handover, "mock/complete", faults, gap="동적 장애물 우회"),
                cell(arrival, recovery, "m24/complete", "m25/crossing", "m26/patrol", gap="정지·재개 외 동적 우회")),
        "F09": (cell(buttons, stale, session, gap="영상은 가상 화면 상태로 대체"),
                cell("m24/handoff", test("no_manual_acquisition_if_not_ready", 10),
                     test("invalid_input_revokes_manual_authority", 6), gap="실시간 카메라 영상 지연과 전 방향 물리 보행")),
        "F10": (cell(ownership, "mock/complete"),
                cell("m24/handoff", "m25/crossing", previous, test("queued_press_cannot_bridge_key_up_or_owner_replacement"))),
        "F11": (cell(cancel, ownership, handover), cell("m24/handoff", "m24/complete",
                test("cancel_pending_job_preserves_current_follow_path"), recovery, sim_ui,
                gap="" if sim_ui else "Nav2 조기 귀환의 전체 경로")),
        "F12": (cell("mock/complete", "mock/stall", test("f12_mock_precharge"), test("f12_mock_dock_failure")),
                cell("m24/complete", "m24/stall", "m6", test("f12_sim_reserve_and_approach_failure"))),
        "F13": (cell(revision, handover, gap="판정 불가와 재촬영은 SIM에서 확인"),
                cell(inspection, arrival, "m25/patrol", "m25/frame", "m26/patrol")),
        "F14": (cell(alerts, handover, ui, gap="" if ui else "이상 알림 화면"), cell("m25/patrol", "m25/frame", inspection,
                gap="통신 복구 후 영상 사건 재전송")),
        "F15": (cell(faults, alerts, gap="관절·전원 계층은 SIM에서 확인"),
                cell(guard, "m6", "m22", "m26/crossing", "m26/scan", "m26/crc", "crc", failure=" / ".join(stop))),
        "F16": (cell(faults, ownership, gap="재계획 및 전역 재위치 추정"),
                cell(recovery, "m25/crossing", "m25/localization", "m26/scan", gap="재계획 및 전역 재위치 추정")),
        "F17": (cell(session, alerts, "mock/complete"), cell("m24/handoff", previous,
                test("internal_ticket_shares_state_capacity_and_command_invalidation"),
                test("expired_key_cannot_be_refreshed_by_polling_or_heartbeat"))),
        "F18": (cell(handover, [n for n in frozen if "[MOCK]" in n], test("f18_legacy_route_must_match_recorded_selection")),
                cell([n for n in frozen if "[SIM]" in n], "m24/complete", "m26/patrol", "m26/crc", "crc")),
        "F19": (cell(handover, ui, gap="" if pdf else "브라우저 재생과 PDF 본문"),
                cell(sim_ui, gap="재생 중 실시간 경보는 MOCK에서 확인" if sim_pdf else "SIM 조기 귀환 후 PDF·재생 중 경보 대조")),
        "F20": (cell(protection, "mock/complete", "mock/stall"),
                cell("bench", "m24/complete", "m24/handoff", "m24/stall",
                     test("mock_and_standalone_world_cannot_drive_live_sim"))),
    }
    contract = (ROOT/"docs/architecture/patrol-acceptance.md").read_text()
    names = re.findall(r"^\| (F\d\d) \| ([^|]+?) \|", contract, re.M)
    check([k for k, _ in names] == list(results) == list(REAL_CHECKS) == [f"F{i:02d}" for i in range(1, 21)],
          "contract drift")
    return {key: dict(name=name, MOCK=results[key][0], SIM=results[key][1], REAL="NOT_RUN",
                      real_check=REAL_CHECKS[key]) for key, name in names}


LABELS = dict(PASS="통과", PARTIAL="부분", FAIL="실패", NOT_RUN="미검증")


def report(evidence):
    grid = matrix(evidence)
    counts = {mode: dict(Counter(row[mode]["status"] for row in grid.values())) for mode in ("MOCK", "SIM")}
    verdict = "FAILED" if any(c.get("FAIL") for c in counts.values()) else (
        "PASSED" if all(c.get("PASS") == 20 for c in counts.values()) else "INCOMPLETE")
    counts["REAL"] = dict(NOT_RUN=len(grid))
    return dict(schema=1, simulation_only=True, hardware_approved=False, policy_approved=False,
                physical_stop_approved=False, robots_per_trial=1,
                verdict=verdict, counts=counts, features=grid, evidence=evidence)


def markdown(result):
    e = result["evidence"]
    lines = ["<!-- SPDX-License-Identifier: CC-BY-4.0 -->", "", "# M27 · 기능별 인수 결과", "",
             f"**{result['verdict']}** · HYPER v1 한 대 · REAL 전 항목 미실시 · 실물 구동 미승인", "",
             "통과는 해당 환경의 시험 조건에 한정한다. 부분은 일부 조건만 확인한 경우다. 기체 지지 실패는 별도로 집계한다.", "",
             "| ID | 기능 | MOCK | SIM | 실패·미확인 범위 |", "| --- | --- | --- | --- | --- |"]
    for key, row in result["features"].items():
        a, b = row["MOCK"], row["SIM"]
        details = [f"{k} {c['failure'] or c['gap']}" for k, c in (("MOCK", a), ("SIM", b)) if c["gap"] or c["failure"]]
        lines.append(f"| {key} | {row['name']} | {LABELS[a['status']]} | {LABELS[b['status']]} | {' · '.join(details) or '—'} |")
    c = e["crc"]
    lines += ["", "## 모터 오류 당시 순서", "", f"실행 `{c['run']}` · 모의 MCU 주기 {c['step']} 시작 기준", "",
              f"- 마지막 구동 송신 {c['last_drive_us']} µs, 오류 감지 {c['detected_us']} µs, 첫 제동 {c['first_brake_us']} µs",
              f"- 전 축 제동 응답 {c['all_brake_replies_us']} µs, 임무 보류 {c['held_step']}번째 주기",
              f"- 명령 수락 순번 {c['accepted']}, 마지막 온전한 12축 응답 순번 {c['confirmed']}",
              f"- 몸통 접지 {c['body_contact_us']/1e6:.5f}초 후, 재출발 금지", "",
              "## 시험 기록", "", "| 시나리오 | 50 Hz 주기 | 임무 결과 | 물리 지지 |", "| --- | ---: | --- | --- |"]
    for case, trial in e["trials"].items():
        outcomes = " → ".join(r["status"] for r in e["runs"][case])
        lines.append(f"| {case} | {trial['steps']} | {outcomes} | {trial.get('observer', {}).get('state', '미측정')} |")
    lines += ["", "실행 ID, pytest 사례와 조건별 근거는 [JSON](./acceptance.json)에 있다.", "",
              "## 실물에서 남은 확인 항목", "", "전 항목 미실시이며 실물 가동 승인은 보류한다.", "",
              "| ID | 실물에서 확인할 내용 |", "| --- | --- |"]
    lines.extend(f"| {key} | {row['real_check']} |" for key, row in result["features"].items())
    lines += ["",
              "지도 출처는 PAIR360 (Kim et al., IEEE RA-L 2024, ODbL 1.0)과 팀 촬영본(2026-11-15)이다.", ""]
    return "\n".join(lines)


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("folder", type=Path)
    cli.add_argument("--work", type=Path, required=True)
    cli.add_argument("--data", type=Path, default=Path.home()/"hypernova-data")
    cli.add_argument("--bridge", type=Path, required=True)
    cli.add_argument("--output", type=Path, required=True)
    args = cli.parse_args()
    if not __debug__:
        cli.error("enable assertions")
    args.output.mkdir(parents=True, exist_ok=False)
    result = report(gather(args.folder, args.work, args.data, args.bridge))
    (args.output/"acceptance.json").write_text(json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False)+"\n")
    (args.output/"REPORT.md").write_text(markdown(result))
    print("M27 evidence verified", result["counts"])
    print("M27 acceptance", result["verdict"], "REAL NOT_RUN")
