# SPDX-License-Identifier: Apache-2.0
"""Scope of the current raw SIM replay against patrol-acceptance.md, F01–F20."""
from math import isfinite


def _partial(name, source, checked, limitations, **values):
    return dict(name=name, verdict="PARTIAL", evidence=dict(source=source, checked=checked, **values),
                limitations=limitations)


def _untested(name, why):
    return dict(name=name, verdict="NOT_TESTED", evidence={}, limitations=why)


def features(audits, safety, receiver):
    """Describe already replayed inputs. A subset never earns a full feature pass.

    The run IDs link the patrol audit to the requests, routes and visits that
    patrol_reports.validate checked against the simulated map and closed database.
    No historical verdict or unverified test count contributes to this table.
    """
    if set(audits) != {"patrol", "recover", "mismatch"}:
        raise ValueError("expected all three current patrol audits")
    p, r, m = (audits[k] for k in ("patrol", "recover", "mismatch"))
    for case, a in audits.items():
        if (a["case"] != case or a["outcome"] != ("HELD" if case == "mismatch" else "SUCCEEDED")
                or a["simulation_only"] is not True or a["hardware_approved"] is not False
                or a["policy_approved"] is not False):
            raise ValueError("unexpected SIM audit for " + case)
    if (safety["simulation_only"] is not True or safety["hardware_approved"] is not False
            or safety["policy_approved"] is not False or safety["restart_allowed"] is not False
            or safety["f15"] != "FAIL" or not 0 <= safety["stop_unsafe"] <= safety["stop_trials"]
            or safety["fault_unsafe"] < 0 or safety["stop_unsafe"] + safety["fault_unsafe"] <= 0):
        raise ValueError("inconsistent F15 safety evidence")
    if (receiver["bindings"] != 8 or type(receiver["tx_frames"]) is not int or receiver["tx_frames"] != 0
            or not 0 < receiver["replayed_axes"] == r["wire"]["go_replies"]):
        raise ValueError("unverified observation-only evidence")
    motion, = p["motions"]
    if (motion["key"] != "W" or not 0 < motion["moving_steps"] == p["manual_steps"]
            or not 0 < p["detected_step"] < motion["stopped_step"] < p["resumed_step"] < p["stop_step"]
            or p["charged_steps"] <= 0 or not .1 <= p["final_soc"] <= 1
            or not isfinite(p["min_gap_m"]) or p["min_gap_m"] < .1):
        raise ValueError("missing patrol, handoff or charging evidence")
    if (not 0 < r["position_confirmed_step"] < r["resumed_step"] or m["rejected_scans"] <= 0
            or m["resumed_step"] is not None or r["nonzero_while_held"] or m["nonzero_while_held"]):
        raise ValueError("inconsistent F16 recovery evidence")
    runs = [*p["run_ids"], r["run_id"], m["run_id"]]
    if len(runs) != 4 or len(set(runs)) != 4 or not all(runs):
        raise ValueError("missing or reused run ID")

    def patrol_report(name, checked, limitations):
        return _partial(name, "patrol/m36.json", checked, limitations, run_ids=list(p["run_ids"]))

    patrol = "patrol/audit.json"
    return {
        "F01": _untested("기체 연결", "관제 연결만 유지하고 센서를 끊어 준비 불가 사유를 확인하는 시험을 하지 않았다."),
        "F02": _partial("실시간 관제", patrol, "관제의 위치·명령과 수신 시각을 제어 기록과 대조했다.",
                        "제자리 회전 시 속도 표시와 자세·통신 상태의 화면 표현은 평가하지 않았다.",
                        polls=p["web"]["polls"], max_sample_age_ms=p["web"]["max_sample_age_ms"]),
        "F03": _partial("지도 관리", "patrol/campus_v3", "v3 지도·금지 마스크·지형 제한층을 고정 원본과 대조했다.",
                        "마스크 누락·격자 변경 주입과 2D·3D 충전소 위치 비교는 수행하지 않았다.",
                        run_ids=list(p["run_ids"])),
        "F04": patrol_report("경로 작성", "저장한 경로의 원본 선, 방문 순서, 필수점과 귀환점을 실행 기록과 비교했다.",
                              "사용자가 별도로 지정한 점검 방향을 저장하고 복원하는 시험은 없었다."),
        "F05": _partial("경로 승인", patrol, "W2 접근 중 장애물을 감지하고 이전 우회 승인으로 재개하지 못하게 했다.",
                        "지도 판본 변경 및 필수점 누락 시 기동 거부는 재시험하지 않았다.",
                        detected_step=p["detected_step"], resumed_step=p["resumed_step"]),
        "F06": patrol_report("임무 관리", "두 임무를 저장하고 각 실행 당시의 경로 판본을 기록과 대조했다.",
                              "수정·삭제·재사용 뒤의 판본 보존은 확인하지 않았다."),
        "F07": patrol_report("큐와 예약", "두 예약의 시작 시각과 실행 순서를 대조하고 중복 실행이 없음을 확인했다.",
                              "반복 예약, 대기열 순서 변경과 취소를 조합하지 않았다."),
        "F08": _partial("자동 순찰", patrol, "승인한 통로 내부의 궤적과 장애물 간격, 최종 귀환 오차를 대조했다.",
                        "필수점 실패 시 정지와 최초 장거리 연속 경로는 확인하지 않았다.",
                        moving_steps=p["moving_steps"], min_gap_m=p["min_gap_m"], endpoint_m=p["endpoint_m"]),
        "F09": _partial("원격 조종", patrol, "합성 영상의 유효 시간 안에 전진하고 키 해제 뒤 정지를 확인했다.",
                        "R7 통합 순찰에서 나머지 다섯 방향과 영상·입력 만료 및 단절은 재현하지 않았다.",
                        key=motion["key"], manual_steps=p["manual_steps"],
                        min_view_remaining_ms=p["min_view_remaining_ms"]),
        "F10": _partial("제어권", patrol, "Nav2 취소 후 수동 개입, 정지, 새 우회 승인과 자동 재개 순서를 대조했다.",
                        "R7 통합 순찰에서 두 관제 세션과 Nav2의 동시 경합은 확인하지 않았다.",
                        stopped_step=motion["stopped_step"], resumed_step=p["resumed_step"]),
        "F11": _partial("임무 제어", patrol, "임무의 보류와 재개, 귀환과 모의 기체의 안정 정지를 구분했다.",
                        "임무 취소와 지연된 목표 응답을 동시에 주입하지 않았다.",
                        resumed_step=p["resumed_step"], stop_step=p["stop_step"], stop_state=p["observer"]["state"]),
        "F12": _partial("배터리·충전", patrol, "두 번째 임무 전 모의 충전과 귀환 시 잔량을 확인했다.",
                        "R7 통합 순찰에서는 충전소 접근 실패, 충전 정체와 수동 충전 인계를 확인하지 않았다.",
                        charged_steps=p["charged_steps"], final_soc=p["final_soc"]),
        "F13": patrol_report("점검", "가상 패널의 정상·이상 판정과 점검 증거를 방문 기록에 대조했다.",
                              "판정 불가, 미방문과 같은 대상 재방문 시 이전 판정 차단은 확인하지 않았다."),
        "F14": patrol_report("이상 알림", "이상 사건과 확인 요청, 확인자와 메모를 저장된 이력과 대조했다.",
                              "단절 중 사건의 재전송과 확인 후 차단 유지는 시험하지 않았다."),
        "F15": dict(name="안전", verdict=safety["f15"],
                    evidence=dict(source="safety", stop_trials=safety["stop_trials"],
                                  stop_unsafe=safety["stop_unsafe"], fault_unsafe=safety["fault_unsafe"]),
                    limitations="고장 시 모의 기체 지지에 실패했다. 물리 비상정지와 실물 하중 지지는 미검증이다."),
        "F16": _partial("예외 대응", ["recover/audit.json", "mismatch/audit.json"],
                        "위치 확인과 재개를 분리하고 불일치 때 계속 정지했다.",
                        "R7 순찰 중 가상 기준점 없이 전역 위치를 복구하고 재승인 뒤 귀환하는 시험은 미실시다.",
                        confirmed_step=r["position_confirmed_step"], resumed_step=r["resumed_step"],
                        rejected_scans=m["rejected_scans"], mismatch_outcome=m["outcome"],
                        nonzero_while_held=r["nonzero_while_held"] + m["nonzero_while_held"]),
        "F17": patrol_report("통신", "수동 개입 후 이전 조종 세대의 입력과 오래된 우회 승인을 거절했다.",
                              "R7 통합 순찰에서 데이터망 단절·재접속 중 속도 만료와 상태·사건 복원을 함께 시험하지 않았다."),
        "F18": _partial("운용 기록", [f"{case}/audit.json" for case in sorted(audits)],
                        "실행 ID별 명령·궤적·12축 응답·정지 상태와 종료 판정을 원시 기록으로 재검증했다.",
                        "자료 누락 시 관제 화면의 표시까지 확인하지 않았다.",
                        run_ids=runs, go_replies=sum(a["wire"]["go_replies"] for a in audits.values())),
        "F19": _untested("인계·보고서", "조기 귀환의 미점검 사유를 사건 재생·PDF와 대조하고 현재 경보를 확인하지 않았다."),
        "F20": _partial("실행 환경", "receiver", "PCBA·R7 수신 전용 구성에서 위치 복구 기록을 재생하고 송신을 확인했다.",
                        "MOCK·SIM·REAL 간 동일 임무 비교와 실물 장치 격리는 수행하지 않았다.",
                        bindings=receiver["bindings"], tx_frames=receiver["tx_frames"],
                        replayed_axes=receiver["replayed_axes"]),
    }
