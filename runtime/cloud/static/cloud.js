// SPDX-License-Identifier: Apache-2.0
// One connection per login. No persisted credentials or command replay.
const mark = `<svg viewBox="0 0 40 36" width="34" height="31" aria-hidden="true">
  <path fill="#5b8cff" d="M0 32 15 4h8l-6 11h8l-5 7h-7L8 32Z"/>
  <path fill="#9ebdff" d="M32 4h8L25 32h-8z"/></svg>HYPERNOVA`;
document.title = "HYPERNOVA · 원격 관제";
document.querySelector(".brand").innerHTML = mark;
const logout = document.createElement("button");
logout.id = "disconnect-cloud";
logout.textContent = "로그아웃";
document.getElementById("session").before(logout);
const login = document.createElement("form");
login.id = "cloud-login";
login.autocomplete = "off";
login.innerHTML = `
  <div class="brand">${mark}</div>
  <div class="login-content">
    <span>HYPER v1 &nbsp; / &nbsp; MOCK</span>
    <h1>캠퍼스 순찰 관제</h1>
    <p id="cloud-status" role="status">가상 기체 한 대에 연결합니다. 로그인 후 조종권을 요청하세요.</p>
    <label for="operator-key">운영자 키</label>
    <input id="operator-key" type="password" autocomplete="off" required maxlength="512" spellcheck="false">
    <button id="connect-cloud">관제 연결</button>
  </div>`;
document.body.append(login);
const input = document.getElementById("operator-key");
const submit = document.getElementById("connect-cloud");
const status = document.getElementById("cloud-status");
input.focus();

login.onsubmit = (event) => {
  event.preventDefault();
  if (submit.disabled) return;
  if (input.hidden) return location.reload();
  input.disabled = submit.disabled = true;
  status.textContent = "운영자 인증 중…";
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
    input.value = "";
    input.disabled = ready; // A hidden, required field must not block the reload button.
    submit.disabled = false;
    status.textContent = reason;
    if (ready) {
      document.querySelector("dialog[open]")?.close();
      document.body.classList.remove("cloud-online");
      login.querySelector("label").hidden = input.hidden = true;
      submit.textContent = "로그인 화면으로";
      submit.focus();
    } else input.focus();
  }

  function request(path, body = null, token = "") {
    let op = path;
    if (path.startsWith("events?after=")) {
      op = "events";
      body = Number(path.slice("events?after=".length));
    } else if (path.startsWith("report/")) {
      op = "report";
      body = decodeURIComponent(path.slice("report/".length));
    }
    return new Promise((resolve, reject) => {
      if (session.signal.aborted || socket.readyState !== WebSocket.OPEN)
        return reject(Error("연결이 종료되었습니다."));
      const id = ++nextId;
      const timer = setTimeout(() => close(), op === "map" ? 6000 : 1500);
      pending.set(id, { resolve, reject, timer });
      socket.send(JSON.stringify({ type: "rpc", id, op, token, body }));
    });
  }

  socket.onopen = () => {
    if (session.signal.aborted) return socket.close();
    socket.send(JSON.stringify({ type: "login", key: input.value.trim() }));
    input.value = "";
  };
  socket.onclose = () => close();
  socket.onmessage = async ({ data }) => {
    if (session.signal.aborted) return;
    try {
      const message = JSON.parse(data);
      if (message.type === "error") return close(message.error);
      if (!ready) {
        if (message.type !== "ready" || message.mode !== "MOCK") return close("가상 기체를 확인할 수 없습니다.");
        clearTimeout(timeout);
        ready = true;
        status.textContent = "가상 기체의 지도를 불러오는 중…";
        const map = await request("map");
        if (map.grid.mode !== "MOCK" || !map.png) return close("모의 지도를 확인할 수 없습니다.");
        window.hnTransport = Object.freeze({ request, map, signal: session.signal, close });
        logout.onclick = () => close("로그아웃했습니다. 다시 로그인한 뒤 조종권을 요청하세요.");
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
