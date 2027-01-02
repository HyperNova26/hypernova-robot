// SPDX-License-Identifier: Apache-2.0
// One connection per login. No persisted credentials or command replay.
const $ = (id) => document.getElementById(id);
const roles = { operator: "운영자", observer: "관찰자", supervisor: "감독자" };
const mark = `<svg viewBox="0 0 40 36" width="34" height="31" aria-hidden="true">
  <path fill="#5b8cff" d="M0 32 15 4h8l-6 11h8l-5 7h-7L8 32Z"/>
  <path fill="#9ebdff" d="M32 4h8L25 32h-8z"/></svg>HYPERNOVA`;
document.title = "HYPERNOVA · 원격 관제";
document.querySelector(".brand").innerHTML = mark;
$("session").insertAdjacentHTML("beforebegin", `
  <span id="cloud-identity"></span>
  <button id="open-clips" hidden>사건 영상</button>
  <button id="disconnect-cloud">로그아웃</button>
  <button id="revoke-control" class="danger" disabled hidden>조종권 회수</button>`);
document.body.insertAdjacentHTML("beforeend", `
  <form id="cloud-login" autocomplete="off">
    <div class="brand">${mark}</div>
    <div class="login-content">
      <span>HYPER v1 &nbsp; / &nbsp; 시뮬레이션</span>
      <h1>캠퍼스 순찰 관제</h1>
      <p id="cloud-status" role="status">개인 계정으로 로그인하세요. 기체 연결이 끊겨도 서버에 저장된 사건 영상을 볼 수 있습니다.</p>
      <fieldset id="credentials">
        <label for="username">계정</label>
        <input id="username" required maxlength="32" autocomplete="off" spellcheck="false" autocapitalize="none">
        <label for="password">비밀번호</label>
        <input id="password" type="password" autocomplete="off" required maxlength="512">
      </fieldset>
      <button id="connect-cloud">로그인</button>
    </div>
  </form>
  <dialog id="revoke-dialog" aria-labelledby="revoke-title">
    <h2 id="revoke-title">조종권 회수</h2>
    <p id="revoke-prompt"></p>
    <p>진행 중인 순찰과 수동 입력이 보류됩니다. 기체의 정지 상태를 별도로 확인하세요.</p>
    <div class="rows">
      <button id="cancel-revoke">취소</button>
      <button id="confirm-revoke" class="danger">회수하기</button>
    </div>
  </dialog>
  <section id="clip-archive" hidden aria-labelledby="clip-heading">
    <div class="clip-heading">
      <h1 id="clip-heading">사건 영상</h1>
      <button id="refresh-clips">목록 새로고침</button>
      <button id="close-clips">관제 화면으로</button>
    </div>
    <p id="archive-offline" hidden>기체 연결 끊김 · 현재 움직임과 정지는 미확인입니다. 실시간 관제는 다시 로그인하세요.</p>
    <div class="clip-library">
      <div class="clip-index">
        <div id="clip-status" role="status"></div>
        <div id="clip-list"></div>
      </div>
      <div class="clip-preview">
        <p id="clip-prompt">목록에서 사건을 선택하면 저장된 모의 영상을 볼 수 있습니다.</p>
        <div id="clip-details" hidden>
          <h2 id="clip-name"></h2>
          <small id="clip-at"></small>
          <video id="clip-video" controls playsinline aria-label="저장된 모의 사건 영상"></video>
          <div id="clip-error" role="alert"></div>
          <div id="clip-coverage"></div>
          <button id="clip-jump" disabled>발생 시점으로</button>
        </div>
      </div>
    </div>
  </section>`);
$("username").focus();

const date = new Intl.DateTimeFormat("ko-KR", {
  timeZone: "Asia/Seoul", dateStyle: "medium", timeStyle: "medium", hour12: false,
});
const kind = { INCIDENT: "이상 감지", ALERT: "경보", ANOMALY: "이상 징후", UNKNOWN: "판정 보류", HELD: "운용 보류",
  MOCK_ESTOP_LATCHED: "모의 비상정지", STOP_REQUESTED: "정지 요청" };
const clipName = (clip) => `${clip.source} #${clip.event_id} · ${kind[clip.kind] ?? clip.kind}`;
const clipDate = (clip) => date.format(new Date(clip.at * 1000)) + " KST";

// Video never shares the heartbeat socket. Retire both pending work and decoded
// data on logout, clip changes and when returning to the live console.
function archive(online, mediaToken, signal, close) {
  const video = $("clip-video");
  let pending, objectURL;
  function clear() {
    pending?.abort();
    video.onloadedmetadata = video.onerror = null;
    video.pause();
    video.removeAttribute("src");
    video.load();
    if (objectURL) URL.revokeObjectURL(objectURL);
    objectURL = null;
    $("clip-jump").disabled = true;
    $("clip-error").textContent = "";
    $("clip-details").hidden = true;
    $("clip-prompt").hidden = false;
  }
  async function get(path, target, display) {
    clear();
    const task = new AbortController();
    pending = task;
    try {
      const response = await fetch("/v1/clips" + path, {
        signal: AbortSignal.any([task.signal, AbortSignal.timeout(30000)]), cache: "no-store", redirect: "error",
        headers: { Authorization: "Bearer " + mediaToken },
      });
      if (response.status === 401 || response.status === 403)
        return close("영상 접근 권한이 만료되었습니다. 다시 로그인하세요.");
      if (!response.ok) throw Error();
      const result = path ? await response.blob() : await response.json();
      if (!task.signal.aborted) display(result);
    } catch {
      if (!task.signal.aborted) target.textContent = "영상을 불러오지 못했습니다. 목록을 새로고침하세요.";
    }
  }
  function select(clip, button) {
    for (const item of $("clip-list").children) item.setAttribute("aria-pressed", item === button);
    get("/" + encodeURIComponent(clip.id), $("clip-error"), (blob) => {
      objectURL = URL.createObjectURL(blob);
      video.src = objectURL;
      $("clip-error").textContent = "";
      video.onloadedmetadata = () => {
        $("clip-jump").disabled = false;
        $("clip-jump").onclick = () => { video.currentTime = clip.before_ms / 1000; };
      };
      video.onerror = () => { $("clip-error").textContent = "영상 파일을 재생할 수 없습니다."; };
    });
    $("clip-prompt").hidden = true;
    $("clip-details").hidden = false;
    $("clip-error").textContent = "모의 영상 수신 중…";
    $("clip-name").textContent = clipName(clip);
    $("clip-at").textContent = clipDate(clip) + (clip.run_id ? " · 임무 " + clip.run_id : "");
    $("clip-coverage").classList.toggle("incomplete", !clip.complete);
    const coverage = (ms) => ms > 0 ? (ms / 1000).toFixed(1) + "초" : "영상 없음";
    $("clip-coverage").textContent = `발생 전 ${coverage(clip.before_ms)} · 발생 후 ${coverage(clip.after_ms)}` +
      (clip.complete ? "" : " · 일부 구간 누락");
  }
  function refresh() {
    $("clip-list").replaceChildren();
    $("clip-status").textContent = "목록을 불러오는 중…";
    get("", $("clip-status"), ({ clips }) => {
      $("clip-status").textContent = clips.length ? `저장된 영상 ${clips.length}건 · 최신순` : "저장된 사건 영상이 없습니다.";
      for (const clip of clips) {
        const button = document.createElement("button");
        button.dataset.clip = clip.id;
        button.setAttribute("aria-pressed", "false");
        button.textContent = clipName(clip) + (clip.complete ? "" : " · 일부 누락");
        const time = document.createElement("small");
        time.textContent = clipDate(clip);
        button.append(time);
        button.onclick = () => select(clip, button);
        $("clip-list").append(button);
      }
    });
  }
  function show(open) {
    // Leave manual mode first so a held key cannot drive behind the player.
    if (open && online) document.querySelector('[data-tab="history"]').click();
    document.querySelector("main").hidden = !online || open;
    $("clip-archive").hidden = !open;
    $("open-clips").hidden = open;
    if (open) refresh();
    else clear();
  }
  $("open-clips").onclick = () => show(true);
  $("close-clips").onclick = () => show(false);
  $("refresh-clips").onclick = refresh;
  $("close-clips").hidden = !online;
  $("archive-offline").hidden = online;
  signal.addEventListener("abort", () => {
    clear();
    mediaToken = "";
    $("clip-list").replaceChildren();
  });
  if (!online) show(true);
}

function supervisor(request) {
  const dialog = $("revoke-dialog");
  const button = $("revoke-control");
  button.hidden = false;
  let current, selected;
  button.onclick = () => {
    if (!current?.grant) return;
    selected = { grant: current.grant };
    $("revoke-prompt").textContent = `${current.owner} 님의 조종권을 회수할까요?`;
    $("confirm-revoke").disabled = false;
    dialog.showModal();
  };
  $("cancel-revoke").onclick = () => dialog.close();
  $("confirm-revoke").onclick = async () => {
    const attempt = selected;
    if (!dialog.open || !attempt || current?.grant !== attempt.grant) return dialog.close();
    $("confirm-revoke").disabled = true;
    try {
      await request("revoke", attempt);
      if (selected === attempt) dialog.close();
    } catch (error) {
      if (selected === attempt && dialog.open) $("revoke-prompt").textContent = error.message;
    }
  };
  return (session) => {
    current = session;
    button.disabled = !current.grant;
    if (dialog.open && current.grant !== selected.grant) dialog.close();
  };
}

$("cloud-login").onsubmit = (event) => {
  event.preventDefault();
  const submit = $("connect-cloud");
  const status = $("cloud-status");
  if (submit.disabled) return;
  if ($("credentials").hidden) return location.reload();
  $("credentials").disabled = submit.disabled = true;
  status.textContent = "계정 확인 중…";
  const socket = new WebSocket("wss://" + location.host + "/v1/operator");
  const session = new AbortController();
  const pending = new Map();
  let ready = false, nextId = 0;
  const timeout = setTimeout(() => close("연결 시간이 초과됐습니다."), 6000);

  function close(reason = "통신이 끊겼습니다. 현재 움직임과 정지는 미확인입니다.") {
    if (session.signal.aborted) return;
    clearTimeout(timeout);
    session.abort();
    socket.close();
    for (const { timer, reject } of pending.values()) {
      clearTimeout(timer);
      reject(Error(reason));
    }
    pending.clear();
    $("password").value = "";
    $("credentials").disabled = ready;
    submit.disabled = false;
    status.textContent = reason;
    if (ready) {
      $("username").value = "";
      document.querySelector("dialog[open]")?.close();
      document.body.classList.remove("cloud-online");
      $("credentials").hidden = true;
      submit.textContent = "로그인 화면으로";
      submit.focus();
    } else $("password").focus();
  }
  async function report(run, token) {
    const invalid = () => Error("순찰 기록의 순서나 실행 ID가 올바르지 않습니다.");
    let part = await request("report", run, token);
    if (part?.report_part) {
      const { snapshot, size } = part;
      if (typeof snapshot !== "string" || !Number.isSafeInteger(size) || size <= 0 || size > 32 * 1024 ** 2)
        throw invalid();
      const raw = new Uint8Array(size);
      let offset = 0;
      while (true) {
        if (part?.run_id !== run || part.snapshot !== snapshot || part.offset !== offset || part.size !== size)
          throw invalid();
        const bytes = atob(part.report_part);
        if (!bytes.length || bytes.length > 32 * 1024 || offset + bytes.length > size) throw invalid();
        for (let i = 0; i < bytes.length; i++) raw[offset++] = bytes.charCodeAt(i);
        if (offset === size) break;
        part = await request("report_part", { snapshot, run_id: run, offset }, token);
      }
      part = JSON.parse(new TextDecoder("utf-8", { fatal: true }).decode(raw));
    }
    const target = /^([a-zA-Z0-9_-]{1,128})(?:\/joints\/([1-9][0-9]{0,14}))?$/.exec(run);
    if (!target || part?.run?.id !== target[1]) throw invalid();
    if (target[2] && (part.step !== Number(target[2]) ||
        (part.frame !== null && (part.frame?.step !== part.step || part.frame.run_id !== target[1])))) throw invalid();
    return part;
  }

  function request(path, body = null, token = "") {
    let op = path;
    if (path.startsWith("events?after=")) {
      op = "events";
      body = Number(path.slice("events?after=".length));
    } else if (path.startsWith("report/")) {
      return report(decodeURIComponent(path.slice("report/".length)), token);
    }
    return new Promise((resolve, reject) => {
      if (session.signal.aborted || socket.readyState !== WebSocket.OPEN)
        return reject(Error("연결이 종료되었습니다."));
      const id = ++nextId;
      const reading = op === "report" || op === "report_part";
      const timer = setTimeout(() => {
        if (!reading) return close();
        // Leave the request ID reserved until its late reply is consumed.
        // A history timeout cannot revoke the unrelated driving session.
        reject(Error("기록 조회가 지연됐습니다. 다시 시도하세요."));
      }, reading || op === "map" ? 6000 : 1500);
      pending.set(id, { resolve, reject, timer });
      socket.send(JSON.stringify({ type: "rpc", id, op, token, body }));
    });
  }

  socket.onopen = () => {
    if (session.signal.aborted) return socket.close();
    socket.send(JSON.stringify({ type: "login", username: $("username").value.trim(), password: $("password").value }));
    $("password").value = "";
  };
  window.addEventListener("pagehide", () => close(), { signal: session.signal });
  socket.onclose = ({ code, reason }) => {
    if (code === 4003) return close(reason === "Control revoked"
      ? "감독자가 조종권을 회수했습니다. 기체 정지 여부는 미확인입니다."
      : "계정 또는 권한이 변경되었습니다. 다시 로그인하세요.");
    close();
  };
  socket.onmessage = async ({ data }) => {
    if (session.signal.aborted) return;
    try {
      const message = JSON.parse(data);
      if (message.type === "error") return close(message.error);
      if (!ready) {
        const { type, mode, username, role, online, media_token } = message;
        if (type !== "ready" || !["MOCK", "SIM"].includes(mode) || !Object.hasOwn(roles, role) ||
            typeof online !== "boolean" || !username || !media_token) return close("로그인 정보를 확인할 수 없습니다.");
        clearTimeout(timeout);
        ready = true;
        $("cloud-identity").textContent = `${username} · ${roles[role]}`;
        $("cloud-identity").title = $("cloud-identity").textContent;
        $("session").hidden = $("stop").hidden = $("manual-tab").hidden =
          $("scenario").hidden = !online || role !== "operator";
        $("disconnect-cloud").onclick = () => close("로그아웃했습니다. 다시 로그인하세요.");
        archive(online, media_token, session.signal, close);
        if (!online) {
          $("mode").textContent = mode + " · 보관 영상";
          $("link").textContent = "기체 미연결";
          $("link").classList.add("bad");
          document.querySelector(".strip").hidden = true;
          document.body.classList.add("cloud-online");
          return;
        }
        status.textContent = "가상 기체의 지도를 불러오는 중…";
        const map = await request("map");
        if (map.grid.mode !== mode || !map.png) return close("모의 지도를 확인할 수 없습니다.");
        const controlState = role === "supervisor" ? supervisor(request) : () => {};
        window.hnTransport = Object.freeze({ username, role, controlState, request, map, signal: session.signal, close });
        $("open-clips").hidden = false;
        document.body.classList.add("cloud-online");
        await import("/app.js");
        return;
      }
      if (message.type !== "reply" || !pending.has(message.id)) return close();
      const { resolve, reject, timer } = pending.get(message.id);
      clearTimeout(timer);
      pending.delete(message.id);
      if ("error" in message) reject(Object.assign(Error(message.error), { status: message.status }));
      else if ("result" in message) resolve(message.result);
      else {
        reject(Error("응답 형식 오류"));
        close();
      }
    } catch {
      close("관제 응답을 확인할 수 없습니다. 기체 상태는 미확인입니다.");
    }
  };
};
