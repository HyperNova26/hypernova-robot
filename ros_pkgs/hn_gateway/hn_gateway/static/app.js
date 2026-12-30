// SPDX-License-Identifier: Apache-2.0
import * as map from "/map.js";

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
  IDLE: "대기",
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
  INSPECTION_REJECTED: "점검 결과 미채택",
  INSPECTION_TIMEOUT: "점검 기한 만료",
  CAPTURE_TIME: "촬영 시각 오류",
  STORAGE: "저장 실패",
  NAV_FAILED: "경로 추종 실패",
  "cannot rejoin approved corridor": "승인 통로로 재합류할 수 없습니다.",
};
const label = (v) => labels[v] ?? v ?? "—";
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
const allEvents = new Map();
let eventCursor = 0;
let frameTicket = null,
  sessionId = 0,
  heartbeatBusy = false,
  lastGood = 0;
const current = () => state?.session.mine && token && performance.now() - lastGood < 900;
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
  lastPoll = id;
  lastGood = performance.now();
  state = result;
  if (state.mode !== "MOCK") throw Error("실행 환경 오류");
  if (!state.session.mine && token) {
    token = "";
    sessionId++;
    resetManual();
    toast("조종권이 만료되었습니다. 다시 요청하세요.");
  }
  const incoming = state.events;
  for (const event of incoming) allEvents.set(event.id, event);
  if (incoming.length && incoming[0].id > eventCursor + 1) {
    // Recover pages missed during a disconnect without delaying heartbeat and control.
    api("events?after=" + eventCursor)
      .then((events) => {
        for (const event of events) if (!allEvents.has(event.id)) allEvents.set(event.id, event);
        if (events.length) eventCursor = Math.max(eventCursor, events.at(-1).id);
      })
      .catch(() => {});
  } else if (incoming.length) eventCursor = incoming.at(-1).id;
  state.events = [...allEvents.values()].sort((a, b) => a.id - b.id);
  frameTicket = state.session.ticket;
  text("latency", Math.round(lastGood - start) + " ms");
  text("link", "로컬 연결");
  $("link").classList.remove("bad");
  render();
}
async function poll() {
  try {
    await refresh();
  } catch (e) {
    text("link", "연결 끊김");
    $("link").classList.add("bad");
    text("warning", "통신 중단 · 마지막 관측입니다. 현재 움직임과 정지는 미확인입니다.");
    $("warning").hidden = false;
    resetManual();
    lockControls(false);
  }
  setTimeout(poll, tab === "manual" ? 65 : 240);
}
setInterval(async () => {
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
  if (token) {
    if (!(await ask("조종권 반납", "<p>진행 중인 자동 임무와 수동 입력이 보류됩니다.</p>", "반납"))) return;
    await api("release", {});
    token = "";
    resetManual();
  } else {
    if (
      !(await ask(
        "조종권 요청",
        '<label>인계 기록에 남길 이름<input maxlength="32" id="operator" autocomplete="off" value="운영자"></label><p class="help">이 탭의 모의 운용만 허용합니다. 앱 응답이 1.5초간 없으면 조종권이 만료됩니다.</p>',
        "요청",
      ))
    )
      return;
    token = (await api("claim", { operator: $("operator").value })).token;
    heartbeat = inputSeq = 0;
  }
  frameTicket = null;
  sessionId++;
  await refresh();
};
async function command(action, params = {}, op = "command") {
  if (!current() && !(action === "stop" && token)) throw Error("먼저 조종권을 요청하세요.");
  if (awaiting && action !== "stop") throw Error("이전 요청을 처리 중입니다.");
  const data = { request_id: crypto.randomUUID(), action, params, ticket: frameTicket };
  const targetsRun = ["resume", "pause", "return", "arm", "cancel"].includes(action);
  if (targetsRun || ["enqueue", "reorder", "schedule", "unschedule", "delete"].includes(action) ||
      (action === "save" && "route_id" in params))
    params.expected_queue_version ??= state.queue_version;
  if (targetsRun && !("run_id" in params)) params.run_id = state.run_id;
  if (["pause", "stop", "return", "cancel", "resume", "arm"].includes(action) || op === "inject")
    resetManual();
  awaiting++;
  try {
    let result;
    try {
      result = await api(op, data);
    } catch (e) {
      if ((e.status && e.status !== 503) || !current()) throw e;
      result = await api(op, data); // An uncertain response always reuses the original ID.
    }
    if (action === "ack") {
      const page = await api("events?after=" + (params.event_id - 1));
      for (const event of page) allEvents.set(event.id, event);
      if (replay?.run.id === page[0]?.run_id) await openRun(replay.run.id, page[0].at);
    }
    await refresh();
    toast("요청이 반영되었습니다.");
    return result;
  } finally {
    awaiting--;
  }
}
$("stop").onclick = () => command("stop");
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
    await command(action, { run_id, expected_queue_version });
  };
$("scenario").onclick = async () => {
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
function lockControls(enabled) {
  for (const b of all("[data-control]")) b.disabled = !enabled;
  $("stop").disabled = !token; // Allow the last known owner to request a stop even with a late view.
  $("scenario").disabled = !enabled;
  $("add-job").disabled = !enabled || !$("route").value;
  for (const b of all("[data-v]")) b.disabled = !enabled || !ready;
}
function show(name) {
  if (tab === "manual" && name !== tab) resetManual(true);
  if (name !== "history") unplay();
  tab = name;
  for (const b of all("nav button")) {
    const active = b.dataset.tab === name;
    b.setAttribute("aria-pressed", active);
    $(b.dataset.tab).hidden = !active;
  }
  document.querySelector(".scroller").scrollTop = 0;
  render();
  map.layout(name === "manual" ? "track" : "fit");
}
for (const b of all("[data-tab],[data-open]")) b.onclick = () => show(b.dataset.tab || b.dataset.open);
function draw() {
  if (!state || !grid) return;
  const active = state.queue.find((q) => q.kind === "PATROL" && q.run_id && q.run_id === state.run_id);
  const routeId = tab === "routes" ? selected : (active?.route_id ?? selected);
  let segments = state.routes.find((r) => r.id === routeId)?.segments || [];
  const editing = tab === "routes" && !!draft;
  if (editing) {
    let previous = state.station;
    segments = [...draft.points, { x: draft.home[0], y: draft.home[1], name: "HOME" }].map((p) => {
      const path = p.original || [previous, [p.x, p.y]];
      previous = [p.x, p.y];
      return { ...p, path };
    });
  }
  const replaying = !!replay && tab === "history" && replay.run.provenance.map_version === grid.version;
  $("edit-tip").hidden = !editing;
  text("edit-tip", homePick ? "지도에서 귀환점을 선택하세요." : "지도에서 방문 지점을 차례로 선택하세요.");
  map.update(state, {
    editing,
    replay: replaying,
    segments: replaying ? replay.segments : segments,
    track: replaying ? replay.samples.slice(0, Number($("scrub").value) + 1) : state.trajectory,
  });
}
function render() {
  if (!state) return;
  const s = state,
    r = s.robot;
  const active = s.queue.find((q) => q.kind === "PATROL" && q.run_id && q.run_id === s.run_id);
  const available = s.routes.filter((q) => q.approved && (!q.map_version || q.map_version === s.map_version));
  const first = selected === undefined;
  if (!s.routes.some((q) => q.id === selected)) selected = available[0]?.id ?? s.routes[0]?.id ?? null;
  text("time", `${fmt(s.now)} KST · ${s.session.speed}×`);
  text("session", s.session.mine ? "조종권 반납" : s.session.owner ? "다른 탭 조종 중" : "조종권 요청");
  $("session").disabled = !!s.session.owner && !s.session.mine;
  text(
    "owner",
    s.session.owner
      ? `${s.session.mine ? "조종 중" : "관찰 전용"} · ${s.session.owner} · 로컬 모의 환경`
      : "관찰 전용 · 조종권을 요청하면 조작할 수 있습니다.",
  );
  text("control", label(r.control));
  text("still", !r.sensor_fresh ? "미확인" : r.stopped ? "안정 정지" : "정지 미확인");
  text("speed", r.sensor_fresh ? Number(r.speed).toFixed(2) + " m/s" : "미확인");
  text("heading", r.sensor_fresh ? Math.round((r.yaw * 180) / Math.PI) + "°" : "미확인");
  text("battery", percent(r.soc));
  text("dock", r.charging ? "충전 중" : r.docked ? "안착" : r.docked === false ? "분리" : "미확인");
  const alert = s.events.find((e) => !e.ack_by && ["INCIDENT", "ALERT", "ANOMALY"].includes(e.kind));
  const msg = [
    s.injection && "모의 시험 · " + label(s.injection.toUpperCase()),
    r.fault && label(r.fault),
    s.reason === "ESTOP" && !r.estop_latched
      ? "가상 비상정지 해제 · 운용 보류 중"
      : s.reason && s.reason !== "SCHEDULED" && label(s.reason),
    alert && "미확인 이상 사건 · 기록에서 확인하세요.",
  ].filter(Boolean);
  text("warning", [...new Set(msg)].join(" · "));
  $("warning").hidden = !msg.length;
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
  draw();
  if (first || (tab === "jobs" && lastRun !== s.run_id)) map.layout();
  lastRun = s.run_id;
  if (ready && (!r.camera_fresh || !r.safe || s.queue_state === "ARMED")) resetManual(true);
  text("camera", `지도 기반 가상 전방 · ${r.camera_fresh ? "갱신 중" : "만료"} · 실제 영상 없음`);
  text("manual-state", ready ? "버튼 또는 화살표 키를 누르세요." : "조종 준비를 눌러 새 입력을 허용하세요.");
  lockControls(current());
  for (const b of all("[data-command]")) {
    const a = b.dataset.command;
    if (
      (a === "arm" && (s.run_id || s.queue_state === "ARMED")) ||
      (a === "resume" && (!s.run_id || s.queue_state !== "HELD")) ||
      (["return", "cancel"].includes(a) && !s.run_id)
    )
      b.disabled = true;
  }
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
          btn("cancel", q.id, "취소");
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
  $("library").hidden = !!draft;
  $("editor").hidden = !draft;
  $("new").hidden = !!draft;
  if (draft) return;
  html(
    "library",
    state.routes
      .map((q) => {
        const adjusted = q.segments.filter((s) => s.corrected).map((s) => label(s.name));
        const desc = q.segments.map((s) => label(s.name) + (s.inspect ? " (점검)" : "")).join(" → ");
        const view =
          btn("show", q.id, "지도 보기", true) + btn("edit", q.id, "수정") + btn("delete", q.id, "삭제");
        return item(
          `${q.name} · v${q.revision} · ${q.approved ? "승인" : "검토 대기"}`,
          desc + (adjusted.length ? " · 통행 제한으로 보정한 구간 " + adjusted.join(", ") : " · 원안 유지"),
          view + (!q.approved ? btn("approve", q.id, "경로 승인") : ""),
          q.id === selected ? "selected" : "",
        );
      })
      .join("") || empty("새 경로를 만들어 지도에 지점을 추가하세요."),
  );
}
function edit(route) {
  draft = { points: [], home: [...grid.station] };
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
        original,
      }));
    const home = route.segments.at(-1);
    draft.home = [home.x, home.y];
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
  text("home-label", `귀환점 · ${draft.home.map((n) => n.toFixed(2)).join(", ")} m`);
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
    draft.home = [x, y];
    homePick = false;
  } else draft.points.push({ x, y, name: "W" + (draft.points.length + 1), required: true, inspect: true });
  showPoints();
}
$("new").onclick = () => edit();
$("home").onclick = () => {
  homePick = !homePick;
  draw();
};
$("undo").onclick = () => {
  draft.points.pop();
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
function brief(event) {
  const d = event.detail || {};
  return [
    d.reason && label(d.reason),
    d.name,
    typeof d.result === "string" && label(d.result),
    d.goal?.name,
    d.action && ({ pause: "일시정지", resume: "재개", return: "조기 귀환", stop: "운용 정지", cancel: "취소" }[d.action] || d.action),
    d.severity === "WARNING" && "주의",
    d.captured_at && "촬영 " + fmt(d.captured_at),
    d.evidence,
    d.xy && d.xy.map((v) => v.toFixed(2)).join(", ") + " m",
  ]
    .filter(Boolean)
    .join(" · ");
}
function renderHistory() {
  const events = state.events.slice().sort((a, b) => b.id - a.id);
  const incidents = events.filter((e) => ["INCIDENT", "ALERT", "ANOMALY"].includes(e.kind) && !e.ack_by);
  text("notice", incidents.length || "");
  if (tab !== "history") return;
  html(
    "runs",
    state.runs
      .map((r) =>
        item(
          r.name + " · " + label(r.status),
          fmt(r.started_at) + " · " + r.id.slice(0, 8),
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
          label(e.kind) + " · " + fmt(e.at),
          brief(e) + (e.ack_by ? ` · ${e.ack_by} 확인 · ${e.note || ""}` : ""),
          (e.run_id ? btn("jump", e.id, "시점 보기", true) : "") +
            (!e.ack_by ? btn("ack", e.id, "확인 메모") : ""),
        ),
      )
      .join("") || empty("수신한 사건이 없습니다."),
  );
}
function reportText(data) {
  const r = data.run;
  const lines = (values) => values.map((v) => `<p>${esc(v)}</p>`).join("") || "<p>기록 없음</p>";
  const visited = data.visits.map(
    (v) => `${v.name} · ${label(v.result)} · ${fmt(v.at)} · ${v.evidence || "증거 없음"}`,
  );
  return `<h2>${esc(r.name)} · ${esc(label(r.status))}</h2>
    <p>${esc(fmt(r.started_at))} ~ ${esc(fmt(r.ended_at))} KST</p>
    <p>종료·보류 사유　${esc(label(r.reason || "—"))}</p>
    <p>잔량　${percent(r.initial_soc)} → ${percent(r.final_soc)}</p>
    <p>주행 거리　${Number(data.distance_m || 0).toFixed(2)} m · 경로 v${esc(data.revision)} · MOCK</p>
    <p>관절 피드백 · 실기 영상　자료 없음</p>
    <h2>지점별 점검</h2>${lines(visited)}
    <h2>미점검 지점</h2>${lines(data.missed.length ? data.missed : ["없음"])}
    <h2>충전 이력</h2>${lines((data.charges || []).map((c) => [c.kind === "PRE" ? "사전 충전" : "중도 충전", "시작 " + fmt(c.started_at), c.ended_at ? "종료 " + fmt(c.ended_at) : "종료 미확인", percent(c.initial_soc) + " → " + percent(c.final_soc), c.separated_at ? "분리 " + fmt(c.separated_at) : "분리 미확인"].join(" · ")))}
    <h2 class="event-start">운용 사건</h2>${lines(data.events.map((e) => [fmt(e.at), label(e.kind), brief(e), e.ack_by, e.note].filter(Boolean).join(" · ")))}
    <h2>실행 정보</h2>
    <small>실행 ID　${esc(r.id)}<br>기체　${esc(r.provenance.robot)} · ${esc(r.provenance.mode)} · ${esc(r.provenance.control)}
    <br>배터리　${esc(r.provenance.pack)} · ${esc(r.provenance.energy)}
    <br>순찰 코드　${esc(r.provenance.code_sha256?.slice(0, 12) || "미확인")}
    <br>지도 판본　${esc(r.provenance.map_version)}
    <br>${esc(r.provenance.map_version === grid.version ? $("attribution").textContent : "현재 지도와 판본이 달라 지도 재생을 제외했습니다.")}</small>`;
}
async function openRun(id, at) {
  const data = await api("report/" + encodeURIComponent(id));
  if (tab !== "history") return;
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
      reportText(data),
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
  $("print").innerHTML = "<h1>HYPER　순찰 인계서 · MOCK</h1>" + reportText(replay);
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

async function manual(v) {
  return api("teleop", {
    seq: ++inputSeq,
    ticket: frameTicket,
    pressed: !!v,
    vx: v?.[0] ?? 0,
    vy: v?.[1] ?? 0,
    wz: v?.[2] ?? 0,
  });
}
function resetManual(notify = false) {
  const wasActive = ready || activeKey;
  activeKey?.classList.remove("held");
  activeKey = null;
  ready = false;
  for (const b of all("[data-v]")) b.disabled = true;
  if (notify && wasActive && token) manual(null).catch(() => {});
}
$("enable").onclick = async () => {
  if (!state.robot.camera_fresh || !state.robot.safe || !state.robot.stopped || state.queue_state === "ARMED")
    throw Error("자동 실행을 보류하고 가상 화면과 안정 정지를 확인하세요.");
  await refresh();
  await manual(null);
  ready = true;
  render();
};
function press(b) {
  if (activeKey || !b || !ready || tab !== "manual" || !current() || document.hidden) return;
  activeKey = b;
  b.classList.add("held");
  sendMove();
}
function release(b) {
  if (!activeKey || (b && b !== activeKey)) return;
  activeKey.classList.remove("held");
  activeKey = null;
  manual(null).catch(() => resetManual());
}
async function sendMove() {
  const button = activeKey;
  if (!button) return;
  try {
    await manual(button.dataset.v.split(",").map(Number));
  } catch (e) {
    if (activeKey === button) {
      resetManual(true);
      toast(e.message);
    }
  }
}
setInterval(sendMove, 50);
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
  if (tab !== "manual" || $("modal").open || e.target.matches("input,select,textarea")) return;
  const b = all("[data-key]").find((el) => el.dataset.key === e.code);
  if (!b) return;
  e.preventDefault();
  if (e.repeat) return;
  if (e.type === "keydown") press(b);
  else release(b);
}
window.addEventListener("keydown", key);
window.addEventListener("keyup", key);
window.addEventListener("blur", () => resetManual(true));
document.addEventListener("visibilitychange", () => {
  if (document.hidden) resetManual(true);
});
window.addEventListener("pagehide", () => {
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
  .setup(pick)
  .then((meta) => {
    grid = meta;
    poll();
  })
  .catch((e) => {
    text("warning", "지도를 불러올 수 없습니다. " + e.message);
    $("warning").hidden = false;
  });
