// SPDX-License-Identifier: Apache-2.0
import * as map from "/map.js";

// Optional bootstrap for an authenticated remote session. The local console
// keeps its HTTP API and never falls back to it after a remote disconnect.
const transport = window.hnTransport;
const $ = (id) => document.getElementById(id),
  all = (s) => [...document.querySelectorAll(s)];
const text = (id, value) => {
  $(id).textContent = value;
};
const esc = (value) =>
  String(value ?? "").replace(
    /[&<>"']/g,
    (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;", "'": "&#39;" })[c],
  );
const html = (id, value) => {
  if ($(id)._html !== value) {
    $(id).innerHTML = value;
    $(id)._html = value;
  }
};
const kst = (sec) => new Date((sec + 32400) * 1000).toISOString().slice(0, 19);
const fmt = (sec) => (sec ? kst(sec).slice(5).replace("T", " ") : "—");
const percent = (v) => (Number.isFinite(v) ? (v * 100).toFixed(1) + "%" : "미확인");
const days = "월화수목금토일".split("");
const labels = {
  BOARD_DIAGNOSTIC: "가상 보드 진단",
  CAMERA_EXPIRED: "모의 영상 만료 · 새 영상과 조종 준비가 필요합니다.",
  DETOUR_REVIEW: "우회 경로 승인 대기",
  REJOIN_ALIGNMENT: "승인 통로에 가까이 붙여 기체 방향을 맞춘 뒤 재개하세요.",
  REJOIN_REVIEW: "재합류 경로 승인 대기",
  RELOCALIZED_REVIEW: "위치 복구 후 경로 승인 대기",
  DETOUR_APPROVAL_REQUIRED: "현재 경로를 비교하고 재승인하세요.",
  RETURN_APPROVAL_REQUIRED: "현재 위치에서 충전소까지의 귀환 경로를 확인하고 승인하세요.",
  RETURN_REVIEWED: "조기 귀환 경로 검토",
  DETOUR_CHANGED: "경로가 변경됐습니다. 다시 확인하세요.",
  WAIT_FOR_CLEARANCE: "장애물 해소와 정지를 기다리는 중입니다.",
  IDLE: "대기",
  NONE: "제어권 없음",
  READY: "준비 완료",
  ACTIVE: "이동 허가",
  ACQUIRING: "제어권 요청 중",
  FOLLOWING: "추종 중",
  CANCELING: "취소 처리 중",
  CANCEL_UNCONFIRMED: "취소 결과 미확인",
  STATE_STALE: "기체 상태 만료",
  TRACKING: "지도 정합",
  ODOMETRY: "오도메트리",
  LOST: "위치 상실",
  LOCALIZATION_LOST: "위치 추정 실패",
  POSITION_UNCONFIRMED: "같은 위치와 방위를 연속 관측하는 중입니다.",
  POSITION_CHANGED: "위치 후보가 바뀌었습니다. 새 관측을 확인하세요.",
  POSITION_DISAGREEMENT: "연속 관측한 위치 또는 방위가 어긋납니다.",
  ANCHOR_COUNT: "3m 안에 식별된 기준점이 부족합니다.",
  ANCHOR_RESIDUAL: "기준점 측정값이 서로 일치하지 않습니다.",
  ANCHOR_GEOMETRY: "기준점 배치로는 방위를 확인할 수 없습니다.",
  ANCHOR_POSITION: "추정 위치가 통행 가능 영역을 벗어납니다.",
  SCAN_MAP_CONFLICT: "LiDAR 관측이 지도와 다릅니다.",
  SCAN_INSUFFICIENT: "지도와 대조할 반사점이 부족합니다.",
  REGISTRATION_FAILED: "위치를 지도에 맞출 수 없습니다.",
  GUARD_HELD: "안전 감시기가 보류를 유지합니다.",
  GUARD_UNAVAILABLE: "안전 감시기와 연결할 수 없습니다.",
  LOCALIZATION_ACQUIRING: "첫 지도 정합 대기",
  LOCALIZATION_STALE: "위치 추정 만료",
  LOCALIZATION_MISMATCH: "위치 추정 불일치",
  SIM_RESTART_REQUIRED: "새 SIM 실행 필요",
  SIM_FIXED_ROUTE: "이 시험에서는 지정된 경로만 사용할 수 있습니다.",
  STATION_REQUIRED: "충전소를 귀환점으로 지정하세요.",
  DUPLICATE_WAYPOINT: "방문 지점마다 다른 이름을 입력하세요.",
  SIM_SINGLE_TRIAL: "이번 시험에는 임무 한 건만 등록할 수 있습니다.",
  MOTOR_CRC: "가상 모터 응답 CRC 오류",
  MOTOR_RANGE: "가상 관절 측정 범위 이탈",
  SUPPORT_INVALID: "지지 자세 관측 누락",
  PHYSICAL_LIMIT: "기체 접촉 또는 관절 범위 이탈",
  UNSUPPORTED_MOTION: "지원하지 않는 보행 명령",
  OBSTACLE_BLOCKED: "장애물로 통로 차단",
  WAIT_FOR_CLEARANCE: "통로 안전 확인 대기",
  SCAN_STALE: "LiDAR 관측 만료",
  SCAN_MISSING: "LiDAR 관측 누락",
  SCAN_INVALID: "LiDAR 관측 오류",
  SCAN_REPLAY: "이전 LiDAR 관측 재수신",
  LIT: "경고등 켜짐",
  DARK: "경고등 꺼짐",
  MISSING: "영상 누락",
  AMBIGUOUS: "밝기 판정 불가",
  NAV2_UNAVAILABLE: "Nav2 연결 대기",
  NAV2_NOT_READY: "Nav2 준비 대기",
  NAV2_CANCELING: "목표 취소 처리 중",
  NAV2_COSTMAP_WAITING: "비용지도 수신 대기",
  NAV2_COSTMAP_REQUIRED: "전체 비용지도 필요",
  NAV2_COSTMAP_INVALID: "비용지도 형식 오류",
  NAV2_COSTMAP_GEOMETRY: "비용지도 좌표계 또는 격자 불일치",
  NAV2_COSTMAP_DATA: "비용지도 셀 값 오류",
  NAV2_COSTMAP_STAMP: "비용지도 시각 오류",
  NAV2_COSTMAP_REPLAY: "이전 비용지도 재수신",
  NAV2_COSTMAP_STALE: "비용지도 관측 만료",
  NAV2_COSTMAP_WRITER: "비용지도 발행자 확인 실패",
  NAV2_CLOCK_INVALID: "주행 시계 오류",
  NAV2_MAP_CHANGED: "캠퍼스 지도 판본 변경",
  NAV2_STATIC_MAP_MISMATCH: "정적 지도 불일치",
  NAV2_KEEPOUT_MISMATCH: "기본 금지층 불일치",
  NAV2_SIM_NOGO_MISMATCH: "모의 지형 금지층 불일치",
  NAV2_STATION_BLOCKED: "비용지도에서 충전소 진입 차단",
  NAV2_POSITION_BLOCKED: "비용지도에서 이동 위치 차단",
  SIM_NOGO_REQUIRED: "모의 지형 금지층 필요",
  NAV2: "Nav2",
  UNSAFE_POSITION: "통행 제한 구역",
  BATTERY_RESERVE: "잔량 예비분 보호",
  SIM_CONTROL_UNAVAILABLE: "이 실행에서 잠긴 모의 제어입니다.",
  MANUAL_NOT_HELD: "자동 실행을 보류하고 인계가 끝날 때까지 기다리세요.",
  TELEOP_PENDING: "새 조종권 확인 중",
  TELEOP_READY: "수동 조종 가능",
  TELEOP_ACTIVE: "수동 이동 중",
  DEADMAN_RELEASED: "입력 해제 · 다시 준비하세요.",
  TELEOP_EXPIRED: "수동 입력 만료 · 다시 준비하세요.",
  TELEOP_GENERATION: "이전 조종권 만료 · 다시 준비하세요.",
  TELEOP_REJECTED: "수동 입력이 거부됐습니다.",
  TELEOP_KEYS: "조종 방향과 입력이 일치하지 않습니다.",
  WAIT_NAV: "경로 명령 대기",
  WAIT_PERMIT: "임무 허가 대기",
  WAIT_APP: "웹 응답 대기",
  APP_EXPIRED: "웹 응답 만료",
  PERMIT_EXPIRED: "임무 허가 만료",
  NAV_EXPIRED: "경로 명령 만료",
  AUTO: "자동 순찰",
  PAUSED: "일시정지",
  TELEOP: "수동 조종",
  HELD: "보류",
  ARMED: "자동 실행 중",
  DISARMED: "자동 실행 꺼짐",
  PREPARE: "출발 준비",
  RUNNING: "실행 중",
  SUCCEEDED: "완료",
  FAILED: "실패",
  PENDING: "대기",
  CANCELED: "취소",
  CHARGING: "충전 중",
  DOCK: "안착 확인",
  UNDOCK: "충전기 분리",
  NAV: "이동 중",
  RETURN: "귀환",
  STOP: "운용 정지",
  STOPPING: "정지 확인 중",
  BRAKE: "정지 대기",
  INSPECT: "점검 중",
  HOME: "귀환점",
  DISCONNECTED: "조종 앱 단절",
  RESTART: "재시작 후 확인 필요",
  SCHEDULED: "예약 시각 대기",
  NEEDS_CHARGE: "충전 우선",
  WAIT_FOR_SAFE_STOP: "안정 정지 후 다시 시도하세요.",
  CHARGE_STALLED: "충전 정체",
  RESUME_REQUIRED: "직접 재개 필요",
  ENERGY_UNKNOWN: "배터리 미확인",
  NOT_SEPARATED: "충전기 분리 미확인",
  NOT_HELD: "임무를 먼저 보류하세요.",
  NO_JOB: "진행 중인 임무가 없습니다.",
  QUEUE_VERSION: "대기열이 변경되었습니다. 최신 순서를 확인하세요.",
  QUEUE_VERSION_REQUIRED: "대기열 판본을 확인한 뒤 다시 요청하세요.",
  RUN_ID_REQUIRED: "대상 실행을 확인한 뒤 다시 요청하세요.",
  APPROVAL_REQUIRED: "경로 승인 필요",
  MAP_CHANGED: "지도 판본 변경",
  ACTIVE_REVISION: "진행 중인 임무의 경로입니다.",
  RUN_CHANGED: "실행이 변경되었습니다.",
  INTERVENTION: "현장 개입 필요",
  NO_APPROVED_ACCESS: "승인된 접근로 없음",
  EARLY_RETURN: "조기 귀환",
  INCIDENT: "이상 사건",
  VISIT: "방문",
  INSPECTION: "점검",
  NORMAL: "정상",
  ABNORMAL: "이상",
  UNKNOWN: "미확인",
  OBSTACLE: "장애물",
  STALE: "관측 만료",
  TILT: "기울어짐",
  COLLAPSE: "전도",
  ALERT: "경보",
  CHARGE_INSERTED: "충전 작업 추가",
  CHARGE_TARGET_REACHED: "충전 목표량 도달",
  CHARGE_END_REQUESTED: "충전 종료 요청",
  CHARGE_ENDED: "충전 종료 확인",
  CHARGE_RELEASED_HELD: "충전기 분리 확인 · 임무 보류 유지",
  CHARGE_RETRY: "운영자 승인 후 충전 재시도",
  CHARGE_RESTARTED: "종료 확인 후 충전 재감지",
  SEPARATED: "충전기 분리 완료",
  FINISHED: "실행 종료",
  REQUEST: "요청",
  SELECTED: "임무 선택",
  GOAL: "목표 지정",
  QUEUED: "대기열 등록",
  REACTIVATED: "재활성",
  REVOKE: "이동 철회",
  STOP_REQUESTED: "정지 요청",
  CHARGER: "충전소",
  MISSED: "미실행",
  UNSAFE: "안전 보류",
  ARRIVED: "도착 확인",
  VERIFY: "도착·정지 확인 중",
  WAIT_CLEAR: "장애물 해소 대기",
  ERROR: "오류",
  ESTOP: "비상정지",
  MOCK_ESTOP_LATCHED: "가상 비상정지 작동",
  MOCK_ESTOP_RESET: "가상 비상정지 해제",
  ESTOP_RESET_BLOCKED: "다른 모의 이상을 해소하고 안정 정지를 확인한 뒤 비상정지를 해제하세요.",
  OFF_ROUTE: "승인 통로 이탈",
  UNDOCK_FAILURE: "분리 실패",
  STATION_UNAVAILABLE: "충전소 접근 불가",
  BMS: "배터리 단절",
  DOCK_FAILURE: "안착 실패",
  DOCK_TIMEOUT: "안착 시간 초과",
  TOO_LONG: "완충 후에도 잔량 부족",
  NO_PROGRESS: "주행 정체",
  PACK_CHANGED: "배터리 교체 확인 필요",
  STOP_UNCONFIRMED: "정지 미확인",
  ARRIVAL_MISMATCH: "도착 위치 또는 방향 불일치",
  INSPECTION_UNKNOWN: "점검 미확인",
  INSPECTION_EVIDENCE: "점검 증거 불일치",
  UNCONFIRMED: "미확인",
  UNVISITED: "미방문",
  RETURN_SUBSTITUTED: "계획 귀환 구간 대체",
  INSPECTION_REJECTED: "점검 결과 미채택",
  INSPECTION_TIMEOUT: "점검 기한 만료",
  CAPTURE_TIME: "촬영 시각 오류",
  STORAGE: "저장 실패",
  NAV_FAILED: "경로 추종 실패",
  "cannot rejoin approved corridor": "승인 통로로 재합류할 수 없습니다.",
};
const label = (v) => labels[v] ?? v ?? "—";
const pendingAlert = (e) => !e.ack_by && (["INCIDENT", "ALERT", "ANOMALY"].includes(e.kind)
  || (e.kind === "UNKNOWN" && e.detail?.inspection?.source === "SIM_PANEL"));
const item = (title, sub, actions = "", cls = "") =>
  `<div class="item ${cls}"><b>${esc(title)}</b><small>${esc(sub)}</small>${actions ? `<div class="rows">${actions}</div>` : ""}</div>`;
const btn = (op, id, caption, view = false) =>
  `<button data-op="${op}" data-id="${esc(id)}" ${view ? "" : "data-control"}>${esc(caption)}</button>`;
const empty = (value) => `<p class="empty">${esc(value)}</p>`;
let token = "",
  state,
  grid,
  tab = "jobs",
  selected,
  lastRun,
  draft,
  homePick = false,
  replay,
  playing;
let pollId = 0,
  lastPoll = 0,
  heartbeat = 0,
  inputSeq = 0,
  activeKey = null,
  ready = false,
  toastTimer,
  awaiting = 0;
// The live tail is only the last 100 events. Keep a separate, contiguous
// cursor for recovery. A delayed page cannot undo a committed acknowledgement.
function eventFeed() {
  const rows = new Map();
  let stream, version, cursor = 0, loading = null, missing = false;
  function merge(events) {
    for (const e of events) if (e.ack_by || !rows.get(e.id)?.ack_by) rows.set(e.id, e);
  }
  function read(snapshot, load) {
    if (stream !== snapshot.event_stream) {
      stream = snapshot.event_stream;
      rows.clear();
      cursor = 0;
      loading = null;
      if (replay) unplay();
    }
    if (version !== snapshot.ack_version) {
      version = snapshot.ack_version;
      cursor = 0;
      loading = null;
    }
    const tail = snapshot.events;
    merge(tail);
    missing = !!tail.length && tail[0].id > cursor + 1;
    if (missing) {
      if (!loading) {
        const request = load(cursor);
        loading = request;
        request.then((page) => {
          if (loading !== request) return;
          merge(page);
          if (page.length) cursor = page.at(-1).id;
        }).catch(() => {}).finally(() => {
          if (loading === request) loading = null; // Retry on the next poll.
        });
      }
    } else if (tail.length) cursor = tail.at(-1).id;
    return [...rows.values()].sort((a, b) => a.id - b.id);
  }
  return { read, merge, recovering: () => missing };
}
const feed = eventFeed();
let frameTicket = null,
  sessionId = 0,
  heartbeatBusy = false,
  lastGood = 0;
const inSim = () => grid?.mode === "SIM";
const systemSim = () => inSim() && state?.nav2?.system_sim === true;
const drawnRoutes = () => systemSim() && state.nav2.drawn_routes === true;
const physicsEnded = () => !!(state?.nav2?.physics?.terminal || state?.nav2?.physics?.fault);
const simManual = () => inSim() && state?.teleop?.enabled === true;
const supportsManual = () => grid?.mode === "MOCK" || simManual();
const forwardOnly = () => simManual() && (systemSim() ? state.teleop.forward_only !== false : state.teleop.forward_only === true);
const allowedButton = (b) => !forwardOnly() || b.dataset.alias === "KeyW";
let preparing = false, manualGeneration = 0, manualEpoch = 0, sending = false;
const inCampus = () => inSim() && grid.synthetic === false && grid.sim_nogo === true;
const current = () => state?.session.mine && token && lastGood && performance.now() - lastGood < 900;
function reviewProposal() {
  const { recovery, detour, run_id } = state;
  if (!recovery) return detour;
  return recovery.stage === "REVIEW" && run_id && recovery.run_id === run_id && detour?.run_id === run_id && detour.token
    ? detour : null;
}
function returnProposal() {
  const { return_review: path, recovery, run_id } = state;
  return !recovery && run_id && path?.run_id === run_id && path.kind === "EARLY_RETURN" && path.token
    ? path : null;
}
function returnReady() {
  const s = state, n = s.nav2;
  return current() && s.session.ticket && s.phase === "HELD" && s.queue_state === "HELD" &&
    !s.return_alignment_required && !s.teleop?.generation && !physicsEnded() &&
    n?.ready && n.connected && n.stopped && (!systemSim() || measuredStop(n)) &&
    (!inCampus() || n.campus?.ready) && s.robot.soc >= returnProposal()?.required_soc;
}
function candidatePose(pose) {
  if (!Array.isArray(pose) || pose.length !== 3 || !pose.every(Number.isFinite)) return "";
  return `X ${pose[0].toFixed(2)} m · Y ${pose[1].toFixed(2)} m · 방위 ${(pose[2]*180/Math.PI).toFixed(1)}°`;
}
function canConfirmPosition() {
  const r = state?.recovery;
  // The guard must still be holding. Motion feedback is independent of permission to move.
  return inSim() && r?.stage === "CONFIRM" && current() && frameTicket && frameTicket === state.session.ticket &&
    state.phase === "HELD" && state.queue_state === "HELD" && state.run_id && state.run_id === r.run_id &&
    state.nav2.motion_stopped === true && !state.nav2.active && !physicsEnded() && !state.robot.estop_latched &&
    typeof r.token === "string" && r.token && candidatePose(r.pose) && !awaiting;
}
function renderRecovery(r) {
  $("recovery").hidden = !r;
  $("confirm-position").hidden = r?.stage !== "CONFIRM";
  if (!r) return;
  const names = { SEARCHING: "위치 상실 · 독립 관측 대기", CONFIRM: "위치와 방위 확인 대기",
    INTERVENTION: "남은 경로 이용 불가 · 운영자 개입 필요",
    GUARD: "위치 확인 완료 · 정지 상태 점검 중", REVIEW: "위치 복구 · 경로 재승인 대기" };
  text("recovery-stage", names[r.stage] ?? "위치 복구 보류");
  text("recovery-pose", candidatePose(r.pose) || "위치와 방위 미확인");
  text("recovery-evidence", [`관측 ${r.samples}회 · 일치 ${r.matches}개`, r.reason && label(r.reason)].filter(Boolean).join(" · "));
}
function configureMode(meta) {
  if (!["MOCK", "SIM"].includes(meta.mode)) throw Error("실행 환경을 확인할 수 없습니다.");
  grid = meta;
  const sim = inSim();
  document.body.dataset.mode = meta.mode;
  document.body.dataset.campus = String(inCampus());
  document.title = `HYPER · ${meta.mode} 순찰 관제`;
  text("mode", sim ? "SIM · ROS 2 / Nav2" : "MOCK · 가상 기체");
  text("manual-tab", sim ? "주행 상태" : "조종");
  text("stop-label", sim ? "실측 정지" : "정지 확인");
  text("range", sim ? "3 m 참고 범위" : "3 m 감지권");
  $("manual-tools").hidden = sim;
  $("nav-status").hidden = $("nav-details").hidden = !sim;
  $("campus-check").hidden = $("campus-details").hidden = $("campus-legend").hidden = !inCampus();
  if (inCampus()) {
    text("actual", "주행");
    text("tilt", "기울임");
    $("tilt").title = "평면 지도 기울이기";
    text("campus-credit", map.credit);
  }
  if (sim) {
    text("scenario", "고장 주입 잠김");
    $("scenario").title = "웹 고장 주입은 MOCK에서만 지원합니다.";
  }
}
function toast(message) {
  text("toast", label(message));
  $("toast").hidden = false;
  clearTimeout(toastTimer);
  toastTimer = setTimeout(() => ($("toast").hidden = true), 3500);
}
function ask(title, content, ok = "확인") {
  const dialog = $("modal");
  text("modal-title", title);
  $("modal-body").innerHTML = content;
  dialog.querySelector('[value="ok"]').textContent = ok;
  dialog.returnValue = "cancel";
  dialog.showModal();
  return new Promise((resolve) => {
    dialog.onclose = () => resolve(dialog.returnValue === "ok");
  });
}
async function api(path, data) {
  if (transport) return transport.request(path, data, token);
  const resp = await fetch("/api/" + path, {
    method: data ? "POST" : "GET",
    cache: "no-store",
    signal: AbortSignal.timeout(4500),
    headers: { "X-HN-Session": token, ...(data ? { "Content-Type": "application/json" } : {}) },
    body: data ? JSON.stringify(data) : undefined,
  });
  const json = await resp.json();
  if (!resp.ok) {
    const e = Error(json.error);
    e.status = resp.status;
    throw e;
  }
  return json;
}
async function refresh() {
  const id = ++pollId,
    start = performance.now(),
    gen = sessionId;
  const result = await api("state");
  if (id < lastPoll || gen !== sessionId) return;
  if (result.mode !== grid.mode || result.map_version !== grid.version || (inSim() && !result.nav2))
    throw Error("실행 환경 또는 지도 판본이 다릅니다. 새로고침하세요.");
  lastPoll = id;
  lastGood = performance.now();
  state = result;
  if (!state.session.mine && token) {
    token = "";
    sessionId++;
    resetManual();
    toast("조종권이 만료되었습니다. 다시 요청하세요.");
  }
  state.events = feed.read(state, (cursor) => api("events?after=" + cursor));
  frameTicket = state.session.ticket;
  // A lost release response must not leave an idle grant owned by this tab.
  // Retry only while the server still reports a grant the UI has abandoned.
  if (state.session.mine && state.teleop?.generation && !preparing && !ready && !manualGeneration)
    manual(null, false, state.teleop.generation).catch(() => {});
  text("latency", Math.round(lastGood - start) + " ms");
  text("link", transport ? "클라우드 연결" : inSim() ? "웹 연결" : "로컬 연결");
  $("link").classList.remove("bad");
  render();
}
function disconnected(message) {
  if (transport && !transport.signal.aborted) return transport.close();
  frameTicket = null;
  lastGood = 0;
  text("link", inSim() ? "웹 연결 끊김" : "연결 끊김");
  $("link").classList.add("bad");
  text("warning", message?.startsWith("실행 환경") ? message :
    "통신 중단 · 마지막 관측입니다. 현재 움직임과 정지는 미확인입니다.");
  $("warning").hidden = false;
  $("recovery").hidden = true;
  if (inSim()) renderNav(null);
  $("observation").hidden = true;
  if (simManual()) {
    $("view").hidden = true;
    text("manual-badge", "연결 끊김");
    $("manual-badge").classList.remove("good");
    text("manual-state", "관측이 복구될 때까지 조종할 수 없습니다.");
  }
  for (const id of ["control", "still", "speed", "heading", "battery", "dock", "latency"])
    text(id, "미확인");
  $("session").disabled = !token;
  resetManual(true);
  lockControls(false);
  draw();
}
async function poll() {
  try {
    await refresh();
  } catch (e) {
    disconnected(e.message);
  }
  if (!transport?.signal.aborted)
    setTimeout(poll, tab === "manual" && supportsManual() ? 60 : inSim() ? 150 : 240);
}
setInterval(async () => {
  if (lastGood && performance.now() - lastGood >= 900) disconnected();
  if (!token || !frameTicket || heartbeatBusy || document.hidden) return;
  heartbeatBusy = true;
  try {
    await api("heartbeat", { seq: ++heartbeat, ticket: frameTicket });
  } catch (e) {
    if (e.status === 403) resetManual();
  } finally {
    heartbeatBusy = false;
  }
}, 500);
$("session").onclick = async () => {
  if (transport && transport.role !== "operator") return;
  if (token) {
    resetManual(true);
    if (!(await ask("조종권 반납", "<p>진행 중인 자동 임무와 수동 입력이 보류됩니다.</p>", "반납"))) return;
    await api("release", {});
    token = "";
    resetManual();
  } else {
    if (!transport &&
      !(await ask(
        "조종권 요청",
        '<label>인계 기록에 남길 이름<input maxlength="32" id="operator" autocomplete="off" value="운영자"></label><p class="help">이 탭의 모의 운용만 허용합니다. 앱 응답이 1.5초간 없으면 조종권이 만료됩니다.</p>',
        "요청",
      ))
    )
      return;
    token = (await api("claim", { operator: transport?.username ?? $("operator").value })).token;
    heartbeat = inputSeq = 0;
  }
  frameTicket = null;
  sessionId++;
  await refresh();
};
async function command(action, params = {}, op = "command") {
  if (op === "inject" && grid?.mode !== "MOCK") throw Error("고장 주입은 MOCK에서만 지원합니다.");
  if (!current() && !(action === "stop" && token)) throw Error("먼저 조종권을 요청하세요.");
  if (awaiting && action !== "stop") throw Error("이전 요청을 처리 중입니다.");
  if (state.recovery && ["arm", "resume", "return"].includes(action) &&
      !(action === "resume" && params.detour_token && params.detour_token === reviewProposal()?.token))
    throw Error(label("DETOUR_APPROVAL_REQUIRED"));
  const data = { request_id: crypto.randomUUID(), action, params, ticket: frameTicket };
  const targetsRun = ["resume", "pause", "return", "arm", "cancel"].includes(action);
  if (targetsRun || ["enqueue", "reorder", "schedule", "unschedule", "delete"].includes(action) ||
      (action === "save" && "route_id" in params))
    params.expected_queue_version ??= state.queue_version;
  if (targetsRun && !("run_id" in params)) params.run_id = state.run_id;
  if (["pause", "stop", "return", "cancel", "resume", "arm"].includes(action) || op === "inject")
    resetManual();
  awaiting++;
  $("add-job").disabled = true;
  try {
    let result;
    try {
      result = await api(op, data);
    } catch (e) {
      if (transport || (e.status && e.status !== 503) || !current()) throw e;
      result = await api(op, data); // An uncertain response always reuses the original ID.
    }
    if (action === "ack") {
      const stream = state.event_stream;
      const page = await api("events?after=" + (params.event_id - 1));
      if (state.event_stream !== stream) return;
      feed.merge(page);
      if (replay && replay.run.id === page[0]?.run_id) await openRun(replay.run.id, page[0].at);
    }
    await refresh();
    toast("요청이 반영되었습니다.");
    return result;
  } finally {
    awaiting--;
    updateJobButton(current());
  }
}
$("stop").onclick = () => command("stop");
$("confirm-position").onclick = async () => {
  if (!canConfirmPosition()) return;
  const { run_id, queue_version, recovery: { token, pose } } = state, owner = sessionId;
  if (!(await ask("독립 관측 위치 확인", `<p>${candidatePose(pose)}</p>
    <p>위치와 방위를 확인하세요. 이동하려면 별도로 경로를 재승인해야 합니다.</p>`, "위치만 확인"))) return;
  await refresh();
  if (!canConfirmPosition() || owner !== sessionId || state.run_id !== run_id ||
      state.queue_version !== queue_version || state.recovery.token !== token)
    throw Error("위치 후보 또는 조종권이 변경됐습니다. 다시 확인하세요.");
  return command("confirm_position", { run_id, expected_queue_version: queue_version, token });
};
for (const b of all("[data-command]"))
  b.onclick = async () => {
    const action = b.dataset.command,
      run_id = state.run_id,
      expected_queue_version = state.queue_version;
    if (
      action === "cancel" &&
      !(await ask(
        "현재 임무 취소",
        "<p>안정 정지 후 임무를 종료하고 뒤의 예약도 보류합니다.</p>",
        "임무 취소",
      ))
    )
      return;
    if (action === "return" && state.review_required) {
      const proposal = returnProposal(), owner = sessionId;
      if (!proposal || !returnReady()) throw Error(label("RETURN_APPROVAL_REQUIRED"));
      const { token, remaining_m, required_soc, sequence } = proposal;
      if (!(await ask("충전소 귀환 경로 승인", `<p>보라색 경로 ${remaining_m.toFixed(2)} m · 필요 잔량 ${percent(required_soc)} (예비 10%p 포함)</p>
        <p>남은 순찰을 종료합니다. 방문하지 않은 지점은 미점검으로 남습니다.</p>
        <p>검토 번호 ${sequence} · ${esc(token.slice(0, 10))}</p>`, "승인하고 귀환"))) return;
      await refresh();
      if (returnProposal()?.token !== token || !returnReady() || owner !== sessionId ||
          state.run_id !== run_id || state.queue_version !== expected_queue_version)
        throw Error(label("DETOUR_CHANGED"));
      return command(action, { run_id, expected_queue_version, return_token: token });
    }
    const proposal = action === "resume" && reviewProposal();
    if (proposal) {
      const { token, name, remaining_m, sequence } = proposal, owner = sessionId, recovering = !!state.recovery;
      if (!(await ask("경로 확인 후 재개", `<p>${esc(name)} · 남은 거리 ${remaining_m.toFixed(2)} m</p>
        <p>지도에 표시된 기존 동선과 제안 경로를 확인하세요. 필수점 순서는 유지됩니다.</p>
        <p>검토 번호 ${sequence} · ${esc(token.slice(0, 10))}</p>`, "승인하고 재개"))) return;
      if (recovering) await refresh();
      if (reviewProposal()?.token !== token || state.run_id !== run_id || owner !== sessionId ||
          state.queue_version !== expected_queue_version || !!state.recovery !== recovering ||
          (recovering && (!state.nav2.ready || state.alignment_required))) throw Error(label("DETOUR_CHANGED"));
      return command(action, { run_id, expected_queue_version, detour_token: token });
    }
    await command(action, { run_id, expected_queue_version });
  };
$("scenario").onclick = async () => {
  if (grid?.mode !== "MOCK") return;
  const cases = [
    ["low_battery", "잔량 부족"],
    ["incident", "다음 점검 이상"],
    ["tilt", "기울어짐"],
    ["collapse", "전도"],
    ["stale", "관측 만료"],
    ["obstacle", "경로 막힘"],
    ["undock_failure", "분리 실패"],
    ["estop", "가상 비상정지"],
    ["bms", "배터리 단절"],
    ["station_unavailable", "충전소 접근 불가"],
    ["dock_failure", "안착 실패"],
    ["charge_stalled", "충전 정체"],
    ["clear", "일반 모의 이상 해소 (비상정지 유지)"],
    ...(state.robot.estop_latched ? [["reset_estop", "가상 비상정지 해제 · 자동 재개 없음"]] : []),
  ];
  if (
    await ask(
      "MOCK 모의 시험",
      '<p>실제 센서와 무관한 시험 입력입니다. 이상을 해소해도 자동으로 재개되지 않습니다.</p><select id="fault">' +
        cases.map(([k, v]) => `<option value="${k}">${v}</option>`).join("") +
        "</select>",
      "모의 입력 적용",
    )
  )
    await command($("fault").value, {}, "inject");
};
function updateJobButton(enabled) {
  const p = state?.nav2?.physics;
  const blocked = physicsEnded() || (p && !systemSim() && (state.run_id || state.queue.length));
  $("add-job").disabled = !enabled || !!awaiting || !$("route").value || !!blocked;
}
function lockControls(enabled) {
  for (const b of all("[data-control]")) b.disabled = !enabled;
  $("stop").disabled = !token; // Allow the last known owner to request a stop even with a late view.
  $("scenario").disabled = !enabled || grid?.mode !== "MOCK";
  $("confirm-position").disabled = !enabled || !canConfirmPosition();
  $("enable").disabled = !enabled || !!state?.recovery || !supportsManual() || preparing || physicsEnded() ||
    (simManual() && (!state.teleop.ready || ready || !!state.teleop.generation));
  updateJobButton(enabled);
  const p = state?.nav2?.physics;
  if (p) {
    for (const b of all('#new, #save, [data-op="edit"], [data-op="delete"], [data-op="approve"]'))
      b.disabled = !enabled || !drawnRoutes() || physicsEnded();
    const singleRun = !systemSim();
    $("when").disabled = singleRun || physicsEnded();
    if (singleRun || physicsEnded()) {
      for (const b of all('[data-command="return"]')) b.disabled = true;
    }
    if (physicsEnded()) {
      for (const b of all('[data-command="arm"], [data-command="resume"]')) b.disabled = true;
    }
  }
  for (const b of all("[data-v]"))
    b.disabled = !enabled || !!state?.recovery || !ready || !supportsManual() || physicsEnded() || !allowedButton(b);
}
function show(name) {
  if (tab === "manual" && name !== tab) resetManual(true);
  if (name !== "history") unplay();
  tab = name;
  map.setPerspective(name === "manual" && simManual());
  for (const b of all("nav button")) {
    const active = b.dataset.tab === name;
    b.setAttribute("aria-pressed", active);
    $(b.dataset.tab).hidden = !active;
  }
  document.querySelector(".scroller").scrollTop = 0;
  render();
  map.layout(name === "manual" && !inSim() ? "track" : "fit");
}
for (const b of all("[data-tab],[data-open]")) b.onclick = () => show(b.dataset.tab || b.dataset.open);
function draw() {
  if (!state || !grid) return;
  const active = state.queue.find((q) => q.kind === "PATROL" && q.run_id && q.run_id === state.run_id);
  const routeId = tab === "routes" ? selected : (active?.route_id ?? selected);
  let segments = state.routes.find((r) => r.id === routeId)?.segments || [];
  if (tab !== "routes" && state.goal?.kind === "RETURN") segments = [state.goal];
  const editing = tab === "routes" && !!draft;
  if (editing) {
    let previous = state.station;
    const home = drawnRoutes() ? draft.home : { x: draft.home[0], y: draft.home[1] };
    segments = [...draft.points, { ...home, name: "HOME" }].map((p) => {
      const path = drawnRoutes() ? [previous, ...p.original, [p.x, p.y]] : p.original || [previous, [p.x, p.y]];
      previous = [p.x, p.y];
      return { ...p, path };
    });
  }
  const replaying = !!replay && tab === "history" && replay.run.provenance.map_version === grid.version;
  $("edit-tip").hidden = !editing;
  text("home", drawnRoutes() ? (homePick ? "경유점 선택 취소" : "경유점 추가") : "귀환점 선택");
  text("edit-tip", homePick ? (drawnRoutes() ? "지도에서 경유점 한 곳을 선택하세요." : "지도에서 귀환점을 선택하세요.")
    : "지도에서 방문 지점을 차례로 선택하세요.");
  map.update(state, {
    editing,
    replay: replaying,
    stale: !lastGood,
    segments: replaying ? replay.segments : segments,
    review: !replaying && !editing ? reviewProposal() : null,
    retreat: !replaying && !editing ? returnProposal() : null,
    exclusions: replaying || editing ? [] : state.exclusions || [],
    track: replaying ? replay.samples.slice(0, Number($("scrub").value) + 1) : state.trajectory,
  });
}
const measured = (n, unit) => (Number.isFinite(n) ? n.toFixed(2) + " " + unit : "미확인");
const navEvents = {
  acquire: "제어권 요청",
  FollowPath: "경로 전송",
  revoke: "취소 요청",
  canceled: "취소 완료",
  "cancel unconfirmed": "취소 결과 미확인",
  succeeded: "추종 완료",
  aborted: "추종 중단",
  rejected: "목표 거절",
  "late terminal ignored": "늦은 응답 무시",
  "feedback stale": "피드백 만료",
  "accept timeout": "접수 기한 만료",
  "authority lost": "제어권 상실",
};
function navIdentity(e) {
  const [goal, run, attempt] = e.identity;
  const code = e.follow_path_error;
  const advice = {
    101: "제어기 설정을 확인하세요.",
    102: "위치와 좌표 변환을 확인하세요.",
    103: "경로를 수정하고 다시 승인하세요.",
    104: "주행 제어 대기 시간이 지났습니다. 통로와 기체 상태를 확인하세요.",
    105: "진행 부족 · 통로와 기체 방향을 확인하세요.",
    106: "주행 명령 생성 실패 · 장애물과 경로를 확인하세요.",
    107: "제어기 응답이 늦습니다. 기체 상태를 확인하세요.",
  };
  const detail = Number.isInteger(code) && code > 0
    ? `Nav2 ${code} · ${advice[code] ?? "주행 기록을 확인하세요."} · ` : "";
  return `${detail}${measured(e.sim_time_s, "s")} · 제어 세대 ${e.generation} · 시도 ${attempt} · 실행 ${run.slice(0, 8)} · 목표 ${goal.slice(0, 8)}`;
}
const reason = (value) => !value ? "—" : label(value) === value ? value : `${label(value)} · ${value}`;
const count = (n, unit) => Number.isSafeInteger(n) && n >= 0 ? `${n.toLocaleString("ko-KR")}${unit}` : "미확인";
function campusVerdict(c) {
  if (c?.ready) return "두 금지층 일치";
  return c?.reason && c.reason !== "READY" ? reason(c.reason) : "검증 미확인";
}
function renderCampus(n) {
  const c = n?.campus;
  const verdict = !n ? "웹 연결 끊김" : !n.connected ? "Nav2 연결 대기" : campusVerdict(c);
  const passed = n?.connected && c?.ready;
  text("campus-check", (passed ? "두 금지층 일치" : c?.reason === "NAV2_POSITION_BLOCKED"
    ? "이동 위치 차단" : "금지층 미확인") + " ↗");
  $("campus-check").classList.toggle("good", !!passed);
  $("campus-check").title = verdict + " · 주행 상태 보기";
  $("campus-note").hidden = !c?.latched;
  if (c?.latched)
    text("campus-note", "검증이 중단되었습니다. 셀 수와 해시는 마지막 검증값입니다. SIM을 다시 시작해 지도를 재검증하세요.");
  text("campus-reason", n && !n.connected && c?.reason && c.reason !== "READY"
    ? `${verdict} · ${campusVerdict(c)}` : verdict);
  text("campus-age", count(c?.age_ms, " ms"));
  text("campus-keepout", count(c?.keepout_cells, "셀"));
  text("campus-nogo", count(c?.sim_nogo_cells, "셀"));
  text("campus-road", count(c?.sim_nogo_road_cells, "셀"));
  for (const [id, value] of [["campus-source", c?.source_commit], ["campus-hash", c?.costmap_sha256]]) {
    text(id, value ? value.slice(0, 12) : "미확인");
    $(id).title = value || "";
  }
}
const supportedStance = (p) => p?.feedback_axes === 12 && !p.fault && p.stopped === true &&
  ["STANDING", "SUPPORTED"].includes(p.state);
const measuredStop = (n) => n.motion_stopped === true && supportedStance(n.physics);
function diagnosticText(d) {
  if (!d?.simulation_only || d.restart_allowed !== false || d.hardware_support !== "UNKNOWN")
    return "진단 무효 · 실물 지지 미확인 · 재출발 금지";
  const stamp = "마지막 정상 IF-12 " + (Number.isSafeInteger(d.last_valid_ms) ? d.last_valid_ms + " ms" : "미확인");
  const lock = "실물 지지 미확인 · 재출발 금지";
  if (d.source === "CAN_LOST")
    return [d.board, "CAN 단절", stamp, "축·제동·지지 미확인", lock].join(" · ");
  const source = d.source === "RECONCILED_LOG" ? "복구 후 보드 기록 대조" : "가상 보드";
  const fault = { POLICY_REFUSED: "보행 명령 거부", MOTOR_CRC: "응답 CRC 오류", BRAKE_TIMEOUT: "제동 응답 시간 초과",
    MOTOR_ERROR: "모터 오류", MOTOR_RANGE: "관절 측정 범위 이탈", CAN_BUS_OFF: "CAN 단절",
    INTERLOCK: "출력 차단", LINK_FAULT: "제어 링크 오류" }[d.fault];
  const support = { PENDING: "지지 관측 중", SUPPORTED: "모의 지지 확인", UNSAFE: "모의 지지 실패",
    TIMEOUT: "관측 시간 초과", INVALID: "관측 무효" }[d.support];
  const local = { STABILIZING: "자세 안정화 중", QUIET: "관절 속도 기준 충족", INHIBITED: "자세 제어 중단" }[d.joint_motion];
  const brakes = d.fault === "CAN_BUS_OFF" && !d.catch_requested ? "제동 미요청 · 로컬 지지 " + d.local_support_rounds + "주기" :
    local && !d.brake_axes ? "제동 미요청" : "제동 응답 " + d.brake_axes + "/12축";
  return [source + " " + d.board, stamp, fault || "고장 미확인", d.axes?.join(" · "),
    d.silent_legs?.length && "다리 전체 무응답 " + d.silent_legs.join(", "), local,
    d.local_fault_axes?.length && "추가 오류 " + d.local_fault_axes.join(", "), brakes,
    d.catch_requested && "보조 지지 요청 · 체결 미확인",
    support || "지지 미확인", "발·몸통 접촉은 SIM 전용", lock].filter(Boolean).join(" · ");
}
function renderPhysics(p, observation, diagnostic) {
  $("physics-diagnostic").hidden = !diagnostic || p?.simulation_only !== true;
  text("physics-diagnostic", diagnostic ? diagnosticText(diagnostic) : "");
  $("physics").hidden = p?.simulation_only !== true;
  if ($("physics").hidden) return;
  const lost = diagnostic?.source === "CAN_LOST";
  const complete = !lost && p.feedback_axes === 12;
  const fault = p.fault || p.state === "FAULT" || !complete;
  const supported = supportedStance(p);
  text("physics-model", systemSim() ? "MuJoCo · SIM · 조향 보행 시험" : "MuJoCo · SIM");
  const observed = !lost && fault && observation?.source === "SIM_OBSERVER" &&
    observation.restart_allowed === false && p.terminal && p.stopped === false;
  const assessment = observed && ({
    PENDING: "지지 관측 중", SUPPORTED: "모의 지지 확인", UNSAFE: "지지 실패",
    INVALID: "관측 무효", TIMEOUT: "지지 확인 시간 초과"
  })[observation.state];
  text("physics-state", assessment ? assessment + " · 재출발 금지" : fault ? "지지 미확인" : supported ? "정지 · 지지 확인" :
    p.state === "WALKING" ? "보행 중" : "정지 · 지지 확인 대기");
  $("physics-state").className = fault ? "bad" : supported ? "good" : "";
  text("physics-speed", measured(p.speed_mps, "m/s"));
  text("physics-height", measured(p.height_m, "m"));
  text("physics-joint", measured(p.max_joint_speed, "rad/s"));
  text("physics-axes", lost ? "CAN 단절 · 미확인" : `${p.board} · ${count(p.feedback_axes, "")}/12축`);
  text("physics-seq", lost ? "미확인" : observed ? `수락 ${observation.accepted} · 12축 확인 ${observation.confirmed}` : count(p.seq, ""));
  $("physics-brake").hidden = !observed || (!!diagnostic?.joint_motion && !observation.brake_axes);
  text("physics-brake", observed ?
    `제동 응답 ${observation.brake_axes}/12 · 가상 관절 지지 장치 ${observation.passive_model ? "적용" : "없음"}` : "");
}
function renderNav(s) {
  const n = s?.nav2;
  if (inCampus()) renderCampus(n);
  renderPhysics(n?.physics, n?.stop_observation, n?.diagnostics);
  if (n && inCampus()) text("campus-model", systemSim()
    ? "SIM 전용 조향 보행 정책과 IF-12·GO 12축 모의 펌웨어를 사용합니다. 지도는 센서 추정 위치를 표시합니다."
    : n.physics?.simulation_only === true
      ? "MuJoCo에서 3D 기체와 펌웨어를 모의합니다. 지도에는 센서로 추정한 위치를 표시합니다."
      : "기체는 평면에서 이동하며 3D 보행과 실기 영상은 재현하지 않습니다.");
  const sensor = n?.sensors;
  $("sensor-summary").hidden = $("sensor-details").hidden = !sensor;
  if (sensor) {
    const recorded = replay && tab === "history" && replay.run.provenance.map_version === grid.version;
    text("sensor-summary", (recorded ? "기록 위치 · 현재 센서 " : "실시간 · ") + label(sensor.mode));
    $("sensor-summary").classList.toggle("bad", !sensor.ready || sensor.latched);
    text("actual", "추정 궤적");
    text("range", "3 m 감지 범위");
    text("sensor-mode", label(sensor.mode));
    text("sensor-matches", count(sensor.matches, "개"));
    text("sensor-age", count(sensor.scan_age_ms, " ms"));
    text("sensor-nearest", sensor.reason?.startsWith("SCAN_") ? "미확인" :
      sensor.nearest_m == null && sensor.ready ? "감지 없음" : measured(sensor.nearest_m, "m"));
    text("sensor-scale", percent(sensor.speed_scale));
    text("sensor-reason", [sensor.reason ? reason(sensor.reason) : sensor.ready ? "정상" : "미확인",
      sensor.latched && (n.physics?.terminal ? label("SIM_RESTART_REQUIRED") :
        sensor.ready ? "직접 재개 필요" : "보류 유지")].filter(Boolean).join(" · "));
  }
  if (!n) {
    for (const el of all("#nav-status b, #nav-details dd")) {
      el.textContent = "미확인";
      el.className = "";
      el.title = "";
    }
    text("nav-summary", "웹 연결이 끊기기 전까지의 이력입니다.");
    return;
  }
  const status = (id, value, color = "") => {
    text(id, value);
    $(id).title = value;
    $(id).className = color;
  };
  status("nav-link", n.connected ? "연결됨" : "연결 끊김", n.connected ? "good" : "bad");
  status("nav-ready", n.ready ? "준비 완료" : "준비 안 됨", n.ready ? "good" : "bad");
  status("nav-phase", label(n.phase), n.phase.startsWith("CANCEL") ? "bad" : "");
  status("nav-goal", n.goal ? label(n.goal) : "없음");
  status("nav-active", s.robot.sensor_fresh ? (n.active ? "허가 중" : "허가 없음") : "미확인",
    n.active && s.robot.sensor_fresh ? "good" : "");
  status("nav-generation", n.generation ? String(n.generation) : "미할당");
  status("nav-counts", `${n.actions}건 / ${n.canceled}건`);
  status("nav-clock", measured(n.clock_s, "s"));
  text("nav-reason", reason(n.reason));
  text("motion-reason", reason(n.motion_reason));
  text("nav-current", n.goal ? `${label(n.goal)} · ${label(n.phase)}` : label(n.phase));
  text("nav-speed", $("speed").textContent);
  text("nav-turn", s.robot.sensor_fresh ? measured(s.robot.angular_speed, "rad/s") : "미확인");
  text("nav-command", s.robot.sensor_fresh
    ? s.robot.command.map((value) => value.toFixed(2)).join(" / ") : "미확인");
  text("nav-stop", $("still").textContent);
  text("nav-time", measured(n.clock_s, "s"));
  const observation = s.observation;
  $("observation").hidden = !observation;
  if (observation) text("observation",
    `M1 관측 ${(observation.sim_ns / 1e9).toFixed(2)} s · 수신 후 ${observation.age_ms} ms`);
  text("nav-summary", `FollowPath 전송 ${n.actions}건 · 취소 완료 ${n.canceled}건`);
  if (tab !== "manual") return;
  html(
    "nav-events",
    n.events.slice().reverse().map((e) =>
      item(`${navEvents[e.event] ?? e.event} · ${label(e.name)}`, navIdentity(e))
    ).join("") || empty("아직 전송한 목표가 없습니다."),
  );
}
function render() {
  if (!state) return;
  const s = state,
    r = s.robot;
  const active = s.queue.find((q) => q.kind === "PATROL" && q.run_id && q.run_id === s.run_id);
  const available = s.routes.filter((q) => q.approved && (!q.map_version || q.map_version === s.map_version));
  const first = selected === undefined;
  if (!s.routes.some((q) => q.id === selected)) selected = available[0]?.id ?? s.routes[0]?.id ?? null;
  text("time", `${fmt(s.now)} KST` + (inSim() ? "" : ` · ${s.session.speed}×`));
  text("session", s.session.mine ? "조종권 반납" : s.session.owner ? "다른 탭 조종 중" : "조종권 요청");
  const readOnly = transport && transport.role !== "operator";
  $("session").disabled = readOnly || (!!s.session.owner && !s.session.mine);
  transport?.controlState(s.session);
  text(
    "owner",
    s.session.owner
      ? `${s.session.mine ? "조종권 보유" : "관찰 전용"} · ${s.session.owner} · ${s.mode}`
      : readOnly ? "현재 조종권을 보유한 운영자가 없습니다." : "관찰 전용 · 조종권을 요청하면 조작할 수 있습니다.",
  );
  const stopped = systemSim() ? measuredStop(s.nav2) : inSim() ? s.nav2.stopped : r.stopped;
  if (inSim()) {
    text("stop-label", systemSim() ? "SIM 정지 측정" : "실측 정지");
    text("nav-stop-label", $("stop-label").textContent);
  }
  text("control", label(r.control));
  text("still", !r.sensor_fresh && !systemSim() ? "미확인" : stopped ? "안정 정지" : "정지 미확인");
  text("speed", r.sensor_fresh ? measured(r.speed, "m/s") : "미확인");
  text("heading", r.sensor_fresh && Number.isFinite(r.yaw) ? Math.round((r.yaw * 180) / Math.PI) + "°" : "미확인");
  text("battery", percent(r.soc));
  text("dock", r.charging ? "충전 중" : r.docked ? "안착" : r.docked === false ? "분리" : "미확인");
  const alert = s.events.findLast(pendingAlert);
  const msg = [
    alert && [
      replay ? "기록 재생 중 · 현재 경보" : "현재 경보",
      "#" + alert.id, alert.detail?.name,
      alert.kind === "UNKNOWN" ? "점검 판정 보류" : "미확인 이상 사건",
      fmt(alert.at) + " KST", "기록에서 확인하세요.",
    ].filter(Boolean).join(" · "),
    feed.recovering() && "누락된 사건 이력을 다시 받는 중입니다.",
    s.recovery && "위치 복구 중 · 자동 주행, 수동 조종과 귀환은 경로 재승인 전까지 잠깁니다.",
    inSim() && s.nav2.physics?.fault && "기체 SIM · " + label(s.nav2.physics.fault),
    inSim() && !s.nav2.connected && "ROS 2 · Nav2 연결 대기",
    inCampus() && !s.nav2.campus?.ready && (s.nav2.campus?.reason && s.nav2.campus.reason !== "READY"
      ? label(s.nav2.campus.reason) : "캠퍼스 금지층 미확인"),
    inSim() && !s.nav2.ready && s.nav2.reason !== "READY" && s.nav2.reason && label(s.nav2.reason),
    inSim() && s.nav2.blocked_reason && s.nav2.blocked_reason !== s.nav2.campus?.reason &&
      "SIM 이동 차단 · " + label(s.nav2.blocked_reason),
    inSim() && s.nav2.phase === "CANCELING" && "이전 목표의 취소 응답을 기다리는 중입니다.",
    inSim() && s.nav2.phase === "CANCEL_UNCONFIRMED" && "Nav2의 종료 응답이 없어 재개할 수 없습니다.",
    s.injection && "모의 시험",
    s.injection && label(s.injection.toUpperCase()),
    r.fault && label(r.fault),
    !inSim() && s.reason === "ESTOP" && !r.estop_latched
      ? "가상 비상정지 해제 · 운용 보류 중"
      : simManual() && s.teleop.generation ? "자동 순찰 보류 · 수동 조종권 사용 중" :
        s.reason && s.reason !== "SCHEDULED" && label(s.reason),
  ].filter(Boolean);
  const warning = [...new Set(msg)].join(" · ");
  if ($("warning").textContent !== warning) text("warning", warning);
  $("warning").hidden = !msg.length;
  renderRecovery(s.recovery);
  const proposal = reviewProposal();
  $("review").hidden = !proposal;
  if (proposal) {
    const kind = { DETOUR: "우회", REJOIN: "재합류", RELOCALIZED: "재위치 추정" }[proposal.kind];
    text("review-title", `${kind} · ${proposal.name}까지`);
    text("review-distance", s.alignment_required ? label("REJOIN_ALIGNMENT") : `필수점 순서 유지 · 귀환 포함 ${proposal.remaining_m.toFixed(2)} m`);
  }
  text("resume", proposal ? "경로 재승인" : "재개");
  const retreat = returnProposal();
  $("return-review").hidden = !retreat;
  if (retreat) text("return-distance", s.return_alignment_required ? label("REJOIN_ALIGNMENT") :
    `${retreat.remaining_m.toFixed(2)} m · 필요 잔량 ${percent(retreat.required_soc)} (예비 10%p 포함)`);
  text("return-button", retreat ? "귀환 경로 승인" : "조기 귀환");
  text("title", active?.name || "순찰 대기");
  text("queue-state", label(s.queue_state));
  text(
    "goal",
    [label(s.phase), s.goal && label(s.goal.name), s.reason && label(s.reason)].filter(Boolean).join(" · "),
  );
  text("distance", s.run_id ? Number(s.remaining_m || 0).toFixed(1) + " m" : "—");
  text("eta", s.run_id ? Math.ceil(s.eta_s || 0) + "초" : "—");
  text("required", percent(s.required_soc));
  text(
    "energy",
    s.required_soc == null
      ? "출발 전 귀환 소모량과 예비 잔량 10%p를 확인합니다."
      : (r.charging ? "가상 충전 중 · " : r.soc < s.required_soc ? "충전 우선 · " : "") +
          "필요 잔량에 예비 10%p 포함",
  );
  html(
    "route",
    available.map((q) => `<option value="${q.id}">${esc(q.name)} · v${q.revision}</option>`).join("") ||
      '<option value="">먼저 경로를 승인하세요.</option>',
  );
  if (tab === "jobs" && available.some((q) => q.id === selected)) $("route").value = selected;
  else if (tab === "jobs" && $("route").value) selected = Number($("route").value);
  renderJobs();
  renderRoutes();
  renderHistory();
  if (inSim()) renderNav(lastGood ? s : null);
  draw();
  const displayedRun = s.goal?.kind === "RETURN" ? s.goal.id : s.run_id;
  if (first || (tab === "jobs" && lastRun !== displayedRun)) map.layout();
  lastRun = displayedRun;
  renderManual(s, r);
  lockControls(current());
  for (const b of all("[data-command]")) {
    const a = b.dataset.command;
    const blocked = inSim() && (
      !s.nav2.connected || !s.nav2.ready || (inCampus() && !s.nav2.campus?.ready) || s.nav2.phase === "CANCELING" ||
      (["arm", "resume"].includes(a) && (!s.nav2.stopped || !stopped))
    );
    if (
      (blocked && ["arm", "resume", "return"].includes(a)) ||
      (s.recovery && (a === "arm" || a === "return" || (a === "resume" && !proposal))) ||
      (s.phase === "STOPPING" && ["pause", "resume", "return", "cancel"].includes(a)) ||
      (a === "arm" && (s.run_id || s.queue_state === "ARMED")) ||
      (a === "resume" && (!s.run_id || s.queue_state !== "HELD" || s.alignment_required ||
        (s.review_required && !proposal))) ||
      (a === "return" && s.review_required && !returnReady()) ||
      (["return", "cancel"].includes(a) && !s.run_id)
    )
      b.disabled = true;
  }
  if (!lastGood) disconnected();
}

function renderJobs() {
  const open = state.queue.filter((q) => ["PENDING", "RUNNING", "HELD"].includes(q.status));
  text("count", open.length);
  html(
    "queue",
    open
      .map((q) => {
        const pending = q.status === "PENDING";
        const controls =
          (pending ? btn("up", q.id, "↑ 위로") + btn("down", q.id, "↓ 아래로") : "") +
          (pending || state.phase !== "STOPPING" ? btn("cancel", q.id, "취소") : "");
        return item(
          q.name,
          [
            label(q.status),
            q.reason && label(q.reason),
            pending && (q.scheduled_at > state.now ? fmt(q.scheduled_at) + " 이후" : "즉시 가능"),
          ]
            .filter(Boolean)
            .join(" · "),
          controls,
        );
      })
      .join("") || empty("등록한 임무가 없습니다."),
  );
  html(
    "schedules",
    state.schedules
      .filter((s) => s.active !== 0)
      .map((s) => {
        const weekdays = Array.isArray(s.weekdays) ? s.weekdays : JSON.parse(s.weekdays);
        return item(
          state.routes.find((q) => q.id === s.route_id)?.name || "정기 예약",
          weekdays.map((i) => days[i]).join(" ") + " · 다음 " + fmt(s.scheduled_at),
          btn("unschedule", s.id, "정기 예약 해제"),
        );
      })
      .join(""),
  );
}
$("route").onchange = () => {
  selected = Number($("route").value);
  draw();
  map.layout();
};
html("weekdays", days.map((d, i) => `<label>${d}<input type="checkbox" value="${i}"></label>`).join(""));
$("when").onchange = () => {
  $("schedule-time").hidden = $("when").value === "now";
  $("weekdays").hidden = $("when").value !== "weekly";
  $("date").value = kst(state.now + 120).slice(0, 16);
};
$("add-job").onclick = async () => {
  const kind = $("when").value,
    p = { route_id: Number($("route").value) };
  if (kind !== "now") {
    p.scheduled_at = Date.parse($("date").value + ":00+09:00") / 1000;
    if (!Number.isFinite(p.scheduled_at) || p.scheduled_at <= state.now)
      throw Error("미래의 한국 시각을 선택하세요.");
  }
  if (["weekly", "daily"].includes(kind)) {
    p.weekdays =
      kind === "daily" ? days.map((_, i) => i) : all("#weekdays input:checked").map((c) => Number(c.value));
    if (!p.weekdays.length) throw Error("반복할 요일을 선택하세요.");
    await command("schedule", p);
  } else await command("enqueue", p);
};
function renderRoutes() {
  const fixed = systemSim() && !drawnRoutes();
  if (fixed) draft = null;
  $("fixed-routes").hidden = !fixed;
  text("open-routes", fixed ? "경로 보기 ↗" : "경로 관리 ↗");
  $("library").hidden = !!draft;
  $("editor").hidden = !draft;
  $("new").hidden = fixed || !!draft;
  if (draft) return;
  html(
    "library",
    state.routes
      .map((q) => {
        const adjusted = q.segments.filter((s) => s.corrected).map((s) => label(s.name));
        const desc = q.segments.map((s) => label(s.name) + (s.inspect ? " (점검)" : "")).join(" → ");
        const view = btn("show", q.id, "지도 보기", true) +
          (fixed ? "" : btn("edit", q.id, "수정") + btn("delete", q.id, "삭제"));
        return item(
          `${q.name} · v${q.revision} · ${q.approved ? "승인" : "검토 대기"}`,
          desc + (adjusted.length ? " · 통행 제한으로 보정한 구간 " + adjusted.join(", ") : " · 원안 유지"),
          view + (!fixed && !q.approved ? btn("approve", q.id, "경로 승인") : ""),
          q.id === selected ? "selected" : "",
        );
      })
      .join("") || empty(fixed ? "등록된 시험 경로가 없습니다." : "새 경로를 만들어 지도에 지점을 추가하세요."),
  );
}
function edit(route) {
  const [x, y] = grid.station;
  draft = { points: [], home: drawnRoutes() ? { x, y, original: [] } : [...grid.station] };
  homePick = false;
  if (route) {
    draft.route_id = route.id;
    draft.points = route.segments
      .slice(0, -1)
      .map(({ x, y, yaw, name, inspect, required, radius, original }) => ({
        x,
        y,
        yaw,
        name,
        inspect,
        required,
        radius,
        original: drawnRoutes() ? original.slice(1, -1) : original,
      }));
    const home = route.segments.at(-1);
    if (drawnRoutes()) draft.home.original = home.original.slice(1, -1);
    else draft.home = [home.x, home.y];
  }
  $("route-name").value = route?.name || "새 순찰";
  showPoints();
  render();
}
function showPoints() {
  $("points").innerHTML = draft.points
    .map(
      (p, i) => `<div class="point" data-index="${i}">
    <small>${i + 1} · (${p.x.toFixed(2)}, ${p.y.toFixed(2)}) m</small>
    <div class="rows"><input data-field="name" aria-label="지점 이름" type="text" value="${esc(p.name)}" maxlength="32">
    <input data-field="yaw" aria-label="도착 방향" type="number" min="-360" max="360" placeholder="방향°" value="${p.yaw == null ? "" : Math.round((180 * p.yaw) / Math.PI)}">
    <label><input data-field="required" type="checkbox" ${p.required ? "checked" : ""}>필수</label>
    <label><input data-field="inspect" type="checkbox" ${p.inspect ? "checked" : ""}>점검</label></div></div>`,
    )
    .join("");
  text("home-label", drawnRoutes()
    ? `충전소 귀환 · 경유점 ${draft.home.original.length}개. 방문 지점을 더하면 이 경유점들을 먼저 지납니다.`
    : `귀환점 · ${draft.home.map((n) => n.toFixed(2)).join(", ")} m`);
  draw();
}
$("points").oninput = (e) => {
  const p = draft.points[e.target.closest(".point").dataset.index],
    field = e.target.dataset.field;
  p[field] =
    field === "name"
      ? e.target.value
      : field === "yaw"
        ? e.target.value === ""
          ? null
          : (Number(e.target.value) * Math.PI) / 180
        : e.target.checked;
  if (field === "inspect" && p.inspect) {
    p.required = true;
    showPoints();
  }
  if (field === "required" && !p.required) {
    p.inspect = false;
    showPoints();
  }
  draw();
};
function pick([x, y]) {
  if (!draft || tab !== "routes") return;
  if (homePick) {
    if (drawnRoutes()) draft.home.original.push([x, y]);
    else draft.home = [x, y];
    homePick = false;
  } else {
    const point = { x, y, name: "W" + (draft.points.length + 1), required: true, inspect: true };
    // Unassigned bends lead home until the operator adds another visit.
    if (drawnRoutes()) point.original = draft.home.original.splice(0);
    draft.points.push(point);
  }
  showPoints();
}
$("new").onclick = () => edit();
$("home").onclick = () => {
  homePick = !homePick;
  draw();
};
$("undo").onclick = () => {
  if (drawnRoutes()) {
    if (draft.home.original.length) draft.home.original.pop();
    else draft.home.original = draft.points.pop()?.original ?? [];
  } else draft.points.pop();
  homePick = false;
  showPoints();
};
$("discard").onclick = () => {
  draft = null;
  homePick = false;
  render();
};
$("save").onclick = async () => {
  const result = await command("save", { ...draft, name: $("route-name").value });
  draft = null;
  selected = result.route_id;
  render();
  map.layout();
  toast("새 판본을 저장했습니다. 보정 동선을 확인하고 승인하세요.");
};
function evidenceLabel(value) {
  if (/^sim:\/\/panel\/[0-9a-f]{64}$/.test(value)) return "모의 경고등 점검";
  const match = /^sim:\/\/synthetic\/[0-9a-f]{32}\/([0-9a-f]{32})$/.exec(value);
  return match ? `모의 점검 · 목표 ${match[1].slice(0, 8)}` : value;
}
function brief(event) {
  const d = event.detail || {};
  if (event.kind === "BOARD_DIAGNOSTIC")
    return event.run_id === d.run_id ? diagnosticText(d) : "실행 불일치 · 진단 무효";
  if (event.kind === "NAV2" && d.identity)
    return [navEvents[d.event] ?? d.event, label(d.name), navIdentity(d)].join(" · ");
  return [
    d.reason && label(d.reason),
    d.inspection && label(d.inspection.reason),
    d.name,
    typeof d.result === "string" && label(d.result),
    d.goal?.name,
    d.action && ({ pause: "일시정지", resume: "재개", return: "조기 귀환", stop: "운용 정지", cancel: "취소" }[d.action] || d.action),
    d.severity === "WARNING" && "주의",
    d.source && "출처 " + d.source,
    d.captured_at && "촬영 " + fmt(d.captured_at),
    evidenceLabel(d.evidence),
    d.xy && d.xy.map((v) => v.toFixed(2)).join(", ") + " m",
  ]
    .filter(Boolean)
    .join(" · ");
}
const systemRun = (p) => p?.mode === "SIM" &&
  ["M32-MuJoCo-Campus-v3", "M33-MuJoCo-Campus-v3", "M36-MuJoCo-Campus-v3", "M42-MuJoCo-Campus-v3"].includes(p.control);
const physicsRun = (p) => p?.mode === "SIM" && (String(p.control).startsWith("M26-") ||
  (systemRun(p) && p.joint_feedback === "IF12_GO_SIM_12"));
function isCampusRun(run) {
  // The state listing carries SQLite JSON text. The report API decodes it.
  try {
    const p = typeof run.provenance === "string" ? JSON.parse(run.provenance) : run.provenance;
    return systemRun(p) || physicsRun(p) ||
      ["M9-Web-Campus-v3", "M24-Web-Campus-v3", "M25-Sensor-Campus-v3", "M33-Corridor-Campus-v3"].includes(p?.control);
  } catch {
    return false;
  }
}
function renderHistory() {
  const events = state.events.slice().sort((a, b) => b.id - a.id);
  const incidents = events.filter(pendingAlert);
  text("notice", incidents.length || "");
  if (tab !== "history") return;
  html(
    "runs",
    state.runs
      .map((r) =>
        item(
          r.name + " · " + label(r.status),
          fmt(r.started_at) + " · " + r.id.slice(0, 8) +
            (isCampusRun(r) ? " · 캠퍼스 v3" : ""),
          btn("report", r.id, "결과와 재생", true),
        ),
      )
      .join("") || empty("아직 실행 기록이 없습니다."),
  );
  html(
    "events",
    events
      .map((e) =>
        item(
          "#" + e.id + " · " + label(e.kind) + " · " + fmt(e.at),
          brief(e) + (e.ack_by ? ` · ${e.ack_by} 확인 · ${e.note || ""}` : ""),
          (e.run_id ? btn("jump", e.id, "시점 보기", true) : "") +
            (!e.ack_by ? btn("ack", e.id, "확인 메모") : ""),
        ),
      )
      .join("") || empty("수신한 사건이 없습니다."),
  );
}
function campusReport(provenance) {
  // A report describes its saved evidence, independently of the live Nav2 connection.
  const c = provenance.campus;
  const physics = physicsRun(provenance);
  return `<h2>캠퍼스 v3 · 실행 시작 시 비용지도 검증</h2>
    <p>${systemRun(provenance) ? (physics
      ? "MuJoCo 3D 기체와 IF-12·GO 12축 모의 펌웨어를 연결했습니다. ROS 2 · Nav2 순찰에는 SIM 전용 조향 보행 정책을 사용했습니다."
      : "통합 SIM의 12축 모의 관절 응답을 기록에서 확인할 수 없습니다.")
      : physics ? "MuJoCo 3D 기체와 모의 펌웨어를 연결해 ROS 2 · Nav2 순찰을 실행했습니다." +
      (provenance.control.endsWith("+M27.1-Catch") ? " 가상 관절 지지 장치를 추가한 시험입니다." : "")
      : "ROS 2 · Nav2 평면 이동과 모의 점검을 기록했습니다. 3D 보행은 포함하지 않습니다."}</p>
    ${physics || provenance.control === "M25-Sensor-Campus-v3" ? "<p>주행 궤적과 거리는 센서 추정값으로 계산했습니다.</p>" : ""}
    <p>${esc(campusVerdict(c))} · 관측 경과 ${count(c?.age_ms, " ms")}</p>
    <p>기본 금지층(keepout)　${count(c?.keepout_cells, "셀")}</p>
    <p>모의 지형 금지층(sim_nogo)　${count(c?.sim_nogo_cells, "셀")} · 추가 차단 도로 ${count(c?.sim_nogo_road_cells, "셀")}</p>
    <small>지도 원본 커밋　${esc(c?.source_commit || "미확인")}<br>
      비용지도 SHA-256　${esc(c?.costmap_sha256 || "미확인")}<br>${esc(map.credit)}</small>
    ${provenance.map_version === grid.version
      ? "<p>파란 점선은 계획, 청록색 실선은 주행 궤적입니다. 회청색은 기본 금지, 자주색은 추가 지형 금지입니다.</p>"
      : ""}`;
}
function panelImage(p) {
  if (p.reason === "MISSING") return "";
  if (p.format !== "mono8" || p.width !== 16 || p.height !== 16 ||
      typeof p.pixels_b64 !== "string" || !/^[A-Za-z0-9+/]{342}==$/.test(p.pixels_b64)) return "";
  // Never use a recorded URI or markup as an image. Only render raw mono8 pixels.
  const pixels = atob(p.pixels_b64), canvas = document.createElement("canvas");
  canvas.width = canvas.height = 16;
  const ctx = canvas.getContext("2d"), image = ctx.createImageData(16, 16);
  for (let i = 0; i < pixels.length; i++) {
    image.data.fill(pixels.charCodeAt(i), i * 4, i * 4 + 3);
    image.data[i * 4 + 3] = 255;
  }
  ctx.putImageData(image, 0, 0);
  return `<img alt="모의 경고등 점검 영상" src="${canvas.toDataURL()}">`;
}
function panelEvidence(data) {
  const cards = [];
  for (const e of data.events) {
    const p = e.detail?.inspection;
    if (p?.source !== "SIM_PANEL" || p.target_id !== "panel" || p.run_id !== data.run.id ||
        typeof p.goal_id !== "string" || !Array.isArray(p.pose) || p.pose.length !== 3 || !p.pose.every(Number.isFinite) ||
        e.run_id !== p.run_id || e.kind !== p.result || !data.visits.some((v) =>
          v.run_id === p.run_id && v.goal_id === p.goal_id && v.attempt === p.attempt && v.idx === p.waypoint_index &&
          v.name === p.waypoint && v.evidence === e.detail.evidence && v.result === p.result)) continue;
    const image = panelImage(p);
    const pose = p.pose.slice(0, 2).map((n) => n.toFixed(2)).join(", ") + " m";
    cards.push(`<figure class="panel-proof">${image}<figcaption>
      <b>${esc(p.waypoint)} · ${esc(label(p.result))} · ${esc(label(p.reason))}</b>
      <small>시도 ${esc(p.attempt)} · 목표 ${esc(p.goal_id.slice(0, 8))} · ${esc(pose)}</small>
      <small>${image ? "촬영 " + esc(fmt(p.captured_at)) + " KST · 16×16" : "영상 없음"}</small>
      ${image ? `<small>SHA-256　${esc(p.sha256)}</small>` : ""}
      </figcaption></figure>`);
  }
  return cards.length ? "<h2>모의 경고등 점검 증거</h2>" + cards.join("") : "";
}
function jointTable(frame, step) {
  if (!frame || frame.axes?.length !== 12) return `<p>주기 ${step} · 12축 기록 없음</p>`;
  const value = n => Number.isFinite(n) ? n.toFixed(3) : "—";
  return `<p>주기 ${step} · SIM ${(frame.sim_ms/1000).toFixed(2)}초 · ${esc(label(frame.phase))}
    · ${frame.command_valid ? "12축 목표" : "목표 일부 또는 전체 없음"}
    · ${frame.feedback_valid ? "응답 확인" : "응답 미확인"} ${esc(label(frame.fault || ""))}</p>
    <div class="joint-table"><table><thead><tr><th>관절</th><th>목표<br>rad</th><th>위치<br>rad</th>
    <th>속도<br>rad/s</th><th>토크<br>N·m</th></tr></thead><tbody>${frame.axes.map(a =>
      `<tr><th scope="row">${esc(a.joint)}</th><td>${value(a.target_rad)}</td>` +
      [a.position_rad, a.velocity_rad_s, a.torque_nm].map(n => `<td>${value(frame.feedback_valid ? n : null)}</td>`).join("") +
      "</tr>").join("")}</tbody></table></div>`;
}
function jointReport(data, interactive) {
  const log = data.blackbox;
  if (!log || log.run_id !== data.run.id || log.latest?.run_id !== data.run.id)
    return physicsRun(data.run.provenance) ? "<p>12축 주기별 기록 없음</p>" : "";
  const { first_step: start, last_step: end } = log;
  const selected = data.jointSelection || { step: end, frame: log.latest };
  return `<h2>12축 기록 · ${esc(log.board)} SIM</h2>
    <p>주기 ${start}~${end} · 50 Hz · 응답 확인 ${log.confirmed_frames}/${log.frames} · 기록 누락 ${log.dropped}
    · ${log.sealed ? "기록 종료" : "저장 완료 미확인"}</p>
    ${interactive ? `<div class="rows"><label>주기 <input id="joint-step" type="number" min="${start}" max="${end}"
      value="${selected.step}" step="1"></label>${btn("joints", data.run.id, "12축 조회", true)}</div>` : ""}
    <div${interactive ? ' id="joint-frame"' : ""}>${jointTable(selected.frame, selected.step)}</div>`;
}
async function openJointFrame(id) {
  const source = replay, log = source?.blackbox, stream = state.event_stream;
  if (!log || id !== source.run.id || id !== log.run_id) return;
  const step = $("joint-step").valueAsNumber;
  if (!Number.isSafeInteger(step) || step < log.first_step || step > log.last_step)
    throw Error(`${log.first_step}~${log.last_step} 사이의 주기를 입력하세요.`);
  const result = await api("report/" + encodeURIComponent(id) + "/joints/" + step);
  if (tab !== "history" || source !== replay || state.event_stream !== stream || $("joint-step").valueAsNumber !== step)
    return;
  const frame = result.frame;
  if (result.run?.id !== id || result.step !== step || (frame !== null && (frame?.run_id !== id || frame.step !== step)))
    throw Error("요청한 임무 또는 주기와 다른 기록입니다.");
  source.jointSelection = { step, frame };
  html("joint-frame", jointTable(frame, step));
}
function reportText(data, interactive = false) {
  const r = data.run;
  const campus = isCampusRun(r);
  const missingRoute = data.missed == null;
  const revision = missingRoute ? "판본 미확인" : "v" + data.revision;
  const lines = (values) => values.map((v) => `<p>${esc(v)}</p>`).join("") || "<p>기록 없음</p>";
  const visited = data.visits.map(
    (v) => [v.name, label(v.result), fmt(v.at), evidenceLabel(v.evidence) ||
      (v.result === "ARRIVED" ? "" : "증거 없음")].filter(Boolean).join(" · "),
  );
  return `<h2>${esc(r.name)} · ${esc(label(r.status))}</h2>
    <p>${esc(fmt(r.started_at))} ~ ${esc(fmt(r.ended_at))} KST</p>
    <p>종료·보류 사유　${esc(label(r.reason || "—"))}</p>
    <p>잔량　${percent(r.initial_soc)} → ${percent(r.final_soc)}</p>
    <p>주행 거리　${Number(data.distance_m || 0).toFixed(2)} m · 경로 ${esc(revision)} · ${esc(r.provenance.mode)}</p>
    ${campus ? campusReport(r.provenance) : r.provenance.mode === "SIM" ? "<p>ROS 2 · Nav2 자동 순찰 · 모의 점검</p>" : ""}
    <p>${physicsRun(r.provenance) ? "모의 관절 응답을 사용했습니다. 실기 영상은 없습니다." : "관절 피드백 · 실기 영상　자료 없음"}</p>
    ${jointReport(data, interactive)}
    <h2>지점별 점검</h2>${lines(visited)}
    ${panelEvidence(data)}
    <h2>미점검 지점</h2>${lines(missingRoute ? ["실행 당시 경로를 확인할 수 없습니다."] : data.missed.length ? data.missed : ["없음"])}
    <h2>충전 이력</h2>${lines((data.charges || []).map((c) => [c.kind === "PRE" ? "사전 충전" : "중도 충전", "시작 " + fmt(c.started_at), c.ended_at ? "종료 " + fmt(c.ended_at) : "종료 미확인", percent(c.initial_soc) + " → " + percent(c.final_soc), c.separated_at ? "분리 " + fmt(c.separated_at) : "분리 미확인"].join(" · ")))}
    ${data.unfinished?.length ? '<h2>미완료 사유</h2><div class="unfinished">' +
      lines(data.unfinished.map((p) => [p.name, label(p.status), label(p.reason), p.event_id && "#" + p.event_id]
        .filter(Boolean).join(" · "))) + "</div>" : ""}
    <h2 class="event-start">운용 사건</h2>${lines(data.events.map((e) => ["#" + e.id, fmt(e.at), label(e.kind), brief(e), e.ack_by, e.note].filter(Boolean).join(" · ")))}
    <h2>실행 정보</h2>
    <small>실행 ID　${esc(r.id)}<br>기체　${esc(r.provenance.robot)} · ${esc(r.provenance.mode)} · ${esc(r.provenance.control)}
    ${systemRun(r.provenance) ? "<br>관절 응답　" + esc(r.provenance.joint_feedback || "미확인") : ""}
    <br>배터리　${esc(r.provenance.pack)} · ${esc(r.provenance.energy)}
    <br>순찰 코드　${esc(r.provenance.code_sha256?.slice(0, 12) || "미확인")}
    <br>지도 판본　${esc(r.provenance.map_version)}
    <br>${esc(r.provenance.map_version !== grid.version ? "현재 지도와 판본이 달라 지도 재생을 제외했습니다." :
      campus ? "" : $("attribution").textContent)}</small>`;
}
async function openRun(id, at) {
  const stream = state.event_stream;
  const data = await api("report/" + encodeURIComponent(id));
  if (tab !== "history" || state.event_stream !== stream) return;
  if (data.run.provenance.mode !== grid.mode) throw Error("실행 환경이 다른 기록입니다.");
  unplay();
  replay = data;
  const timeline = data.samples?.length ? data.samples : data.trajectory;
  const idx = at ? timeline.findIndex((p) => p.at >= at) : -1;
  $("scrub").max = Math.max(0, data.trajectory.length - 1);
  $("scrub").value = idx < 0 ? $("scrub").max : idx;
  $("playback").hidden = data.run.provenance.map_version !== grid.version;
  html(
    "report",
    '<hr><small id="sample"></small><div class="rows">' +
      btn("pdf", id, "인쇄 · PDF 저장", true) +
      btn("close", id, "닫기", true) +
      "</div>" +
      reportText(data, true),
  );
  $("report").scrollIntoView({ block: "nearest" });
  scrub();
  map.layout();
}
function scrub() {
  const sample = replay.samples?.[Number($("scrub").value)];
  if (sample)
    text(
      "sample",
      fmt(sample.at) +
        " · " +
        label(sample.control) +
        " · 몸체 " +
        sample.speed.toFixed(2) +
        " m/s · 명령 [" +
        sample.command.map((x) => x.toFixed(2)).join(", ") +
        "]",
    );
  text(
    "index",
    `${Math.min(replay.trajectory.length, Number($("scrub").value) + 1)}/${replay.trajectory.length}`,
  );
  draw();
}
function unplay() {
  clearInterval(playing);
  playing = null;
  replay = null;
  text("play", "재생");
  $("playback").hidden = true;
  html("report", "");
}
$("scrub").oninput = scrub;
$("play").onclick = () => {
  if (playing) {
    clearInterval(playing);
    playing = null;
    text("play", "재생");
    return;
  }
  const s = $("scrub");
  if (s.value === s.max) s.value = 0;
  text("play", "멈춤");
  playing = setInterval(() => {
    s.value = Number(s.value) + 1;
    scrub();
    if (s.value === s.max) $("play").click();
  }, 80);
};
$("live").onclick = () => {
  unplay();
  draw();
  map.layout();
};
async function printReport() {
  if (!replay) return;
  if (playing) $("play").click();
  const s = $("scrub"),
    pos = s.value;
  s.value = s.max;
  draw();
  map.layout();
  const img = new Image();
  img.src = $("map").toDataURL("image/png");
  $("print").innerHTML = `<h1>HYPER　순찰 인계서 · ${esc(replay.run.provenance.mode)}</h1>` + reportText(replay);
  if (replay.run.provenance.map_version === grid.version) $("print").firstElementChild.after(img);
  s.value = pos;
  draw();
  await img.decode();
  window.print();
}
document.querySelector("aside").addEventListener("click", async (e) => {
  const b = e.target.closest("[data-op]");
  if (!b) return;
  const op = b.dataset.op,
    id = Number(b.dataset.id),
    expected_queue_version = state.queue_version,
    route = state.routes.find((r) => r.id === id);
  if (["up", "down"].includes(op)) {
    const ids = state.queue.filter((q) => q.status === "PENDING").map((q) => q.id);
    const i = ids.indexOf(id),
      j = i + (op === "up" ? -1 : 1);
    if (j >= 0 && j < ids.length) {
      [ids[i], ids[j]] = [ids[j], ids[i]];
      await command("reorder", { ids });
    }
  } else if (op === "cancel") await command("cancel", { item_id: id });
  else if (op === "unschedule") await command(op, { schedule_id: id });
  else if (["show", "edit", "approve", "delete"].includes(op)) {
    selected = id;
    render();
    map.layout();
    if (op === "edit") edit(route);
    if (
      op === "delete" &&
      (await ask("경로 삭제", "<p>이 판본의 미시작 예약과 대기 항목도 취소됩니다.</p>", "삭제"))
    )
      await command(op, { route_id: id, expected_queue_version });
    if (
      op === "approve" &&
      (await ask(
        "경로와 귀환 구간 승인",
        `<p>${esc(route.name)} · v${route.revision}</p><p>${esc(route.segments.map((s) => label(s.name)).join(" → "))}</p>
       <p>통행 제한으로 보정한 구간 ${route.segments.filter((s) => s.corrected).length}개 · 지도 ${esc(grid.version.slice(0, 8))}</p>`,
        "이 판본 승인",
      ))
    )
      await command(op, { route_id: id, token: route.token });
  } else if (op === "report") await openRun(b.dataset.id);
  else if (op === "joints") await openJointFrame(b.dataset.id);
  else if (op === "jump") {
    const e = state.events.find((v) => v.id === id);
    await openRun(e.run_id, e.at);
  } else if (op === "close") $("live").click();
  else if (op === "pdf") await printReport();
  else if (
    op === "ack" &&
    (await ask(
      "사건 확인",
      '<p>확인 후에도 운행 보류는 유지됩니다.</p><label>대응 메모<textarea id="note" maxlength="1000"></textarea></label>',
      "확인 기록",
    ))
  )
    await command(op, { event_id: id, note: $("note").value });
});

function renderManual(s, r) {
  const sim = simManual(), m = s.teleop;
  if (s.recovery && (ready || preparing || manualGeneration)) resetManual(true);
  if (!sim && document.body.dataset.teleop === "true") {
    resetManual();
    map.setPerspective(false);
  }
  document.body.dataset.teleop = String(sim);
  $("manual-tools").hidden = !supportsManual();
  $("manual-badge").hidden = !sim;
  $("sim-restriction").hidden = sim;
  $("perspective").hidden = !sim || !["manual", "jobs"].includes(tab);
  text("manual-tab", sim ? "3D 조종" : inSim() ? "주행 상태" : "조종");
  if (sim) {
    if (ready && (physicsEnded() || !m.ready || !m.fresh || m.generation !== manualGeneration || !r.sensor_fresh))
      resetManual(true);
    const canPress = ready && m.fresh;
    text("manual-guide", forwardOnly()
      ? "자동 실행을 보류하고 정지를 확인하세요. 이 SIM에서는 W 키나 전진 버튼을 누르는 동안만 전진합니다. 놓으면 조종권이 해제됩니다."
      : "자동 실행을 보류하고 정지를 확인하세요. 키를 놓으면 조종권이 해제됩니다.");
    text("manual-badge", m.active ? "이동 중" : canPress ? "입력 대기" : preparing ? "준비 중" : "입력 잠김");
    $("manual-badge").classList.toggle("good", canPress);
    const frame = s.camera;
    text("camera", frame ? (frame.fresh
      ? `모의 전방 영상 · ${(frame.sim_ms/1000).toFixed(2)} s · 촬영 후 ${frame.age_ms} ms`
      : label("CAMERA_EXPIRED")) : "지도 기반 모의 시점 · 기체와 장애물 높이는 예시입니다.");
    $("view").hidden = !r.sensor_fresh || !lastGood || (frame && !frame.fresh);
    const prompt = forwardOnly() ? "W 키나 전진 버튼을 누르세요." : "버튼 또는 방향키를 누르세요.";
    text("manual-state", s.recovery ? "위치 복구 중에는 수동 조종이 잠깁니다." :
      !current() ? "조종권을 요청하세요." : preparing ? label("TELEOP_PENDING") :
      canPress ? `제어 세대 ${m.generation} · ${m.active ? "키를 놓으면 정지합니다." : prompt}` :
      m.ready ? "조종 준비를 눌러 새 입력을 허용하세요." : label(m.reason));
  } else {
    if (ready && (!r.camera_fresh || !r.safe || s.queue_state === "ARMED")) resetManual(true);
    text("camera", `지도 기반 가상 전방 · ${r.camera_fresh ? "갱신 중" : "만료"} · 실제 영상 없음`);
    text("manual-state", ready ? "버튼 또는 화살표 키를 누르세요." : "조종 준비를 눌러 새 입력을 허용하세요.");
  }
}

async function manual(button, prepare = false, generation = manualGeneration) {
  if (state?.recovery && (button || prepare)) throw Error(label("LOCALIZATION_LOST"));
  if (!supportsManual()) throw Error(label("SIM_CONTROL_UNAVAILABLE"));
  if (button && !allowedButton(button)) throw Error(label("UNSUPPORTED_MOTION"));
  const v = button?.dataset.v.split(",").map(Number);
  const exposure = state.camera && (button || prepare) ? Number($("view").dataset.step) : null;
  if (state.camera && (button || prepare) && ($("view").hidden || !state.camera.fresh ||
      exposure !== state.camera.step)) throw Error(label("CAMERA_EXPIRED"));
  return api("teleop", {
    seq: ++inputSeq,
    ticket: frameTicket,
    ...(simManual() ? { prepare, generation } : {}),
    ...(exposure ? { frame_step: exposure } : {}),
    keys: button && forwardOnly() ? "KeyW" : button?.dataset.key,
    pressed: !!v,
    vx: v?.[0] ?? 0,
    vy: v?.[1] ?? 0,
    wz: v?.[2] ?? 0,
  });
}
function resetManual(notify = false) {
  const wasActive = ready || activeKey || preparing || manualGeneration;
  ++manualEpoch;
  activeKey?.classList.remove("held");
  activeKey = null;
  ready = preparing = false;
  for (const b of all("[data-v]")) b.disabled = true;
  if (notify && wasActive && token) manual(null).catch(() => {});
  manualGeneration = 0;
}
$("enable").onclick = async () => {
  if (!supportsManual() || state?.recovery || preparing || !current()) return;
  if (!simManual() && (!state.robot.camera_fresh || !state.robot.safe || !state.robot.stopped ||
      state.queue_state === "ARMED")) throw Error("자동 실행을 보류하고 가상 화면과 안정 정지를 확인하세요.");
  const epoch = ++manualEpoch;
  const valid = () => epoch === manualEpoch && tab === "manual" && current() && !document.hidden;
  preparing = true;
  lockControls(true);
  try {
    await refresh();
    if (!valid()) return;
    const sim = simManual();
    if (sim && !state.teleop.ready) throw Error(label(state.teleop.reason));
    const response = await manual(null, sim);
    if (!valid()) return;
    if (sim) {
      if (!Number.isSafeInteger(response.generation) || response.generation <= 0) throw Error(label("TELEOP_GENERATION"));
      manualGeneration = response.generation;
      // Acquisition retires all previous frame tickets. Send a new APP
      // heartbeat before accepting any key, then wait for guard confirmation.
      frameTicket = null;
      await refresh();
      if (!valid()) return;
      await api("heartbeat", { seq: ++heartbeat, ticket: frameTicket });
      const until = performance.now() + 650;
      while (valid() && performance.now() < until) {
        await refresh();
        if (!valid()) return;
        if (state.teleop?.generation !== manualGeneration) throw Error(label(state.teleop?.reason));
        if (state.teleop.fresh) break;
        await new Promise((resolve) => setTimeout(resolve, 30));
      }
      if (!state.teleop?.fresh || state.teleop.generation !== manualGeneration) throw Error(label("TELEOP_EXPIRED"));
    }
    if (valid()) ready = true;
  } catch (e) {
    if (epoch === manualEpoch) toast(e.message);
  } finally {
    if (epoch === manualEpoch) {
      if (!ready) resetManual(true);
      preparing = false;
      render();
    }
  }
};
function press(b) {
  if (!b || b.disabled || !allowedButton(b) || !ready || tab !== "manual" || !current() || document.hidden) return;
  if (activeKey && activeKey !== b) {
    resetManual(true);
    toast("한 번에 한 방향만 입력하세요. 키를 놓고 조종 준비를 다시 누르세요.");
    return;
  }
  if (activeKey) return;
  activeKey = b;
  b.classList.add("held");
  sendMove();
}
function release(b) {
  if (!activeKey || (b && b !== activeKey)) return;
  if (simManual()) return resetManual(true);
  activeKey.classList.remove("held");
  activeKey = null;
  manual(null).catch(() => resetManual());
}
async function sendMove() {
  const button = activeKey;
  if (!button || sending) return;
  if (!current() || document.hidden || !ready) return resetManual(true);
  const epoch = manualEpoch;
  sending = true;
  try {
    if (systemSim()) {
      // Never reuse a ticket from the slower display poll. A release, new
      // generation or tab switch while awaiting a frame cancels this press.
      await refresh();
      if (epoch !== manualEpoch || activeKey !== button || !ready || !current() ||
          document.hidden || tab !== "manual" || !systemSim() || !state.teleop.fresh ||
          state.teleop.generation !== manualGeneration) return;
    }
    await manual(button);
  } catch (e) {
    if (epoch === manualEpoch && activeKey === button) {
      resetManual(true);
      toast(e.message);
    }
  } finally {
    sending = false;
    if (systemSim() && epoch === manualEpoch && activeKey === button)
      setTimeout(() => { if (epoch === manualEpoch) sendMove(); }, 5);
  }
}
setInterval(() => { if (!systemSim()) sendMove(); }, 50);
for (const b of all("[data-v]")) {
  b.onpointerdown = (e) => {
    if (e.button === 0) {
      b.setPointerCapture(e.pointerId);
      press(b);
    }
  };
  for (const ev of ["pointerup", "pointercancel", "lostpointercapture"])
    b.addEventListener(ev, () => release(b));
}
function key(e) {
  if (!supportsManual() || tab !== "manual") return;
  if (forwardOnly() && e.code !== "KeyW") return;
  const b = all("[data-key]").find((el) => el.dataset.key === e.code || el.dataset.alias === e.code);
  if (!b) return;
  if (e.type === "keyup") return release(b);
  if ($("modal").open || e.target.matches("input,select,textarea") || e.ctrlKey || e.altKey || e.metaKey) return;
  e.preventDefault();
  if (!e.repeat) press(b);
}
window.addEventListener("keydown", key);
window.addEventListener("keyup", key);
window.addEventListener("blur", () => resetManual(true));
document.addEventListener("visibilitychange", () => {
  if (document.hidden) resetManual(true);
});
transport?.signal.addEventListener("abort", () => {
  token = "";
  sessionId++;
  disconnected();
});
window.addEventListener("pagehide", () => {
  if (transport) return transport.close();
  if (token)
    fetch("/api/release", {
      method: "POST",
      headers: { "Content-Type": "application/json", "X-HN-Session": token },
      body: "{}",
      keepalive: true,
    }).catch(() => {});
  token = "";
  sessionId++;
  resetManual();
});
window.addEventListener("unhandledrejection", (e) => {
  toast(e.reason.message || String(e.reason));
});
lockControls(false);
map
  .setup(pick, transport?.map)
  .then((meta) => {
    configureMode(meta);
    poll();
  })
  .catch((e) => {
    if (transport) return transport.close("지도를 불러올 수 없습니다.");
    text("warning", "지도를 불러올 수 없습니다. " + e.message);
    $("warning").hidden = false;
  });
