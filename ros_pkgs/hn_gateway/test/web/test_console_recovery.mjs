// SPDX-License-Identifier: Apache-2.0
// Run operator recovery and report handoff against an isolated console.
import assert from "node:assert/strict";
import test from "node:test";
import vm from "node:vm";
import { consoleElements, loadConsole } from "./console_fixture.mjs";

async function recoveryConsole() {
  const requests = [], dialogs = [];
  const element = () => ({ addEventListener() {}, classList: { add() {}, remove() {}, toggle() {} } });
  const { nodes, buttons } = consoleElements(element);
  const get = id => nodes.get(id);
  const select = name => buttons.filter(b => name.slice(6, -1) in b.dataset);
  const handler = name => buttons.find(b => b.dataset.command === name);
  const status = {
    mode: "SIM", session: { mine: true, ticket: "view-1" }, queue: [], phase: "HELD", queue_state: "HELD",
    run_id: "r1", queue_version: 14, events: [], routes: [], schedules: [], robot: { command: [0,0,0] },
    nav2: { ready: false, connected: true, motion_stopped: true, stopped: false,
      active: false, phase: "IDLE", campus: { ready: true } },
    teleop: { enabled: true, ready: true },
    recovery: { stage: "CONFIRM", reason: "", token: "fix-A", run_id: "r1", pose: [-48.4,119.6,Math.PI/2],
      matches: 11, samples: 3 },
    detour: { run_id: "r1", kind: "RELOCALIZED", name: "W2", sequence: 2, token: "path-A", remaining_m: 4 },
  };
  const ctx = vm.createContext({
    AbortSignal, window: element(), performance: { now: () => 100 }, crypto: { randomUUID: () => "request-id" },
    document: { ...element(), body: { dataset: {} }, getElementById: get, querySelectorAll: select, querySelector: element },
    map: { setup: () => new Promise(() => {}), update(_, overlay) { ctx.overlay = overlay; }, layout() {} },
    setTimeout() {}, clearTimeout() {}, setInterval() {},
    confirm: async (...args) => { dialogs.push(args); return true; },
    fetch: async (url, options) => {
      if (url === "/api/state") return { ok: true, json: () => structuredClone(status) };
      assert.equal(url, "/api/command");
      requests.push(JSON.parse(options.body));
      return { ok: true, json: () => ({}) };
    },
  });
  const run = loadConsole(ctx);
  await run('grid = { mode:"SIM", synthetic:false, sim_nogo:true }; token = "owner"; ask = confirm; refresh()');
  return { get, handler, run, status, dialogs, requests, confirm: get("confirm-position") };
}

test("position confirmation uses the latest ticket while the guard is held and cannot start motion", async () => {
  const { get, handler, run, status, dialogs, requests, confirm } = await recoveryConsole();
  assert.match(get("recovery-pose").textContent, /-48.40 m .*119.60 m .*90.0°/);
  assert.match(get("recovery-evidence").textContent, /관측 3회 .*일치 11개/);
  assert.ok(!confirm.hidden && !confirm.disabled && get("review").hidden && !run("overlay.review"));
  assert.ok(get("enable").disabled && handler("resume").disabled && handler("return").disabled);
  status.session.ticket = "view-2";
  status.recovery.stage = "CONFIRM";
  await confirm.onclick();
  assert.equal(dialogs.length, 1);
  assert.deepEqual(requests, [{ action: "confirm_position", request_id: "request-id", ticket: "view-2",
    params: { token: "fix-A", run_id: "r1", expected_queue_version: 14 } }]);
});

test("search and guard phases block previous reviews and manual control; normal controls return after recovery", async () => {
  const { get, handler, run, status, requests, confirm } = await recoveryConsole();
  status.nav2.ready = status.nav2.stopped = true;
  for (const stage of ["SEARCHING", "GUARD"]) {
    status.recovery.stage = stage;
    await run("refresh()");
    assert.ok(get("review").hidden && confirm.hidden && get("enable").disabled);
    for (const op of ["arm", "resume", "return"]) assert.ok(handler(op).disabled);
    await assert.rejects(run("manual(null,true)"));
    await assert.rejects(run('command("resume",{detour_token:"path-A"})'));
  }
  status.recovery = null;
  await run("refresh()");
  assert.ok(get("recovery").hidden && !handler("return").disabled && !get("enable").disabled);
  assert.equal(requests.length, 0);
});

test("a changed candidate, ownership, run, stop or queue invalidates an open confirmation", async () => {
  for (const change of [
    s => { s.recovery.token = "fix-B"; }, s => { s.recovery.stage = "GUARD"; },
    s => { s.run_id = "r2"; }, s => { s.queue_version++; }, s => { s.nav2.motion_stopped = false; },
    s => { s.session.mine = false; }, s => { s.session.ticket = null; }, s => { s.recovery.pose = null; },
  ]) {
    const { status, requests, confirm } = await recoveryConsole();
    change(status);
    await assert.rejects(confirm.onclick(), /다시 확인/);
    assert.equal(requests.length, 0);
  }
  const ui = await recoveryConsole();
  ui.run("ask = async () => { sessionId++; return true; }");
  await assert.rejects(ui.confirm.onclick(), /다시 확인/);
  assert.equal(ui.requests.length, 0);
});

test("only a separate current route review may resume", async () => {
  const { status, get, run, dialogs, requests, handler } = await recoveryConsole();
  status.recovery.stage = "REVIEW";
  status.nav2.ready = status.nav2.stopped = true;
  await run("refresh()");
  assert.ok(!get("review").hidden && !handler("resume").disabled && handler("return").disabled);
  assert.equal(requests.length, 0);
  status.detour.token = "path-B";
  await assert.rejects(handler("resume").onclick(), /변경/);
  assert.equal(requests.length, 0);
  await handler("resume").onclick();
  assert.equal(dialogs.length, 2);
  assert.equal(requests.length, 1);
  assert.equal(requests[0].action, "resume");
  assert.deepEqual(requests[0].params, { run_id: "r1", expected_queue_version: 14, detour_token: "path-B" });
});

async function reviewHome() {
  const ui = await recoveryConsole(), s = ui.status;
  s.recovery = s.detour = null;
  s.review_required = true;
  s.nav2.ready = s.nav2.stopped = true;
  s.robot.soc = .625;
  s.return_review = { run_id: "r1", kind: "EARLY_RETURN", token: "return-A", sequence: 3,
    remaining_m: 6, required_soc: .112, path: [[6, 0], [0, 0]] };
  await ui.run("refresh()");
  return ui;
}

test("only a separate confirmed retreat can leave W1 with insufficient patrol reserve", async () => {
  const { handler, get, run, dialogs, requests, status } = await reviewHome();
  assert.ok(handler("resume").disabled && !handler("return").disabled);
  assert.match(get("return-distance").textContent, /6.00 m .*11.2% .*10%p/);
  assert.equal(run("overlay.retreat.token"), "return-A");
  assert.equal(requests.length, 0);
  status.return_review.token = "return-B";
  await assert.rejects(handler("return").onclick(), /변경/);
  assert.equal(requests.length, 0);
  await handler("return").onclick();
  assert.match(dialogs[1][1], /미점검/);
  assert.equal(requests.length, 1);
  assert.equal(requests[0].action, "return");
  assert.deepEqual(requests[0].params, { run_id: "r1", expected_queue_version: 14, return_token: "return-B" });
});

test("lost standstill, alignment, reserve, session or localization invalidates open retreat approval", async () => {
  for (const change of [
    s => { s.return_alignment_required = true; }, s => { s.teleop.generation = 1; },
    s => { s.robot.soc = .11; }, s => { s.session.mine = false; }, s => { s.nav2.stopped = false; },
    s => { s.recovery = {stage: "GUARD"}; }, s => { s.return_review = null; },
  ]) {
    const { handler, status, requests } = await reviewHome();
    change(status);
    await assert.rejects(handler("return").onclick(), /변경/);
    assert.ok(handler("return").disabled);
    assert.equal(requests.length, 0);
  }
});

async function historyConsole(report) {
  const reads = [], printed = [];
  const element = () => ({
    addEventListener(type, fn) { this[type] = fn; },
    classList: { add() {}, remove() {}, toggle() {} },
    scrollIntoView() {}, click() { return this.onclick(); },
  });
  const { nodes, buttons } = consoleElements(element);
  nodes.set("sample", element()); // Inserted dynamically by openRun.
  for (const id of ["joint-step", "joint-frame"]) nodes.set(id, element());
  const get = id => nodes.get(id), aside = element();
  const select = query => buttons.filter(b => query.split(", ").some(part => {
    const match = part.match(/^\[data-(\w+)(?:="([^"]*)")?\]$/);
    return match && match[1] in b.dataset && (!match[2] || b.dataset[match[1]] === match[2]);
  }));
  const action = command => buttons.find(b => b.dataset.command === command);
  const status = {
    mode: "SIM", map_version: "campus-v3", now: 1800000020, event_stream: "campus", ack_version: 0,
    session: { mine: true, ticket: "fresh", owner: "operator" }, phase: "IDLE", queue_state: "DISARMED",
    queue: [], routes: [], schedules: [], runs: report ? [report.run] : [], events: report?.events ?? [],
    robot: { sensor_fresh: true, command: [0,0,0], speed: 0, yaw: Math.PI/2, soc: .62, safe: true },
    nav2: { system_sim: true, drawn_routes: true, phase: "IDLE", ready: true, connected: true,
      motion_stopped: true, stopped: true, active: false, reason: "READY", campus: { ready: true },
      sensors: { mode: "TRACKING", ready: true, scan_age_ms: 30 },
      physics: { simulation_only: true, stopped: true, board: "R7", feedback_axes: 12, state: "SUPPORTED" } },
    teleop: { enabled: true, ready: true },
  };
  let overlay, timer, image;
  get("map").toDataURL = mime => {
    assert.equal(mime, "image/png");
    return "data:image/png,track-" + overlay.track.length;
  };
  get("print").firstElementChild = { after: img => { image = img; } };
  const ctx = vm.createContext({
    AbortSignal, performance: { now: () => 100 },
    document: { ...element(), body: { dataset: {} }, getElementById: get, querySelectorAll: select,
      querySelector: name => name === "aside" ? aside : element() },
    Image: class { async decode() { this.decoded = true; } },
    window: { ...element(), print() { printed.push({ html: get("print").innerHTML, image }); } },
    map: { setup: () => new Promise(() => {}), layout() {}, update(_, value) { overlay = value; } },
    setTimeout() {}, clearTimeout() {}, setInterval(fn) { timer = fn; return 1; }, clearInterval() { timer = null; },
    fetch: async (path, { method }) => {
      assert.equal(method, "GET");
      reads.push(path);
      if (path.includes("/joints/")) {
        const step = Number(path.split("/").at(-1));
        const frame = step === 41 ? { ...report.blackbox.latest, step, feedback_valid: false } : null;
        return { ok: true, json: () => ({ run: { id: report.run.id }, step, frame }) };
      }
      if (path !== "/api/state") assert.equal(path, "/api/report/" + report.run.id);
      return { ok: true, json: () => structuredClone(path === "/api/state" ? status : report) };
    },
  });
  const run = loadConsole(ctx);
  await run('grid = { mode:"SIM", version:"campus-v3", synthetic:false, sim_nogo:true }; token="owner"; refresh()');
  return { status, get, action, run, reads, printed, overlay: () => overlay, advance: () => timer(),
    click: (op, id) => aside.click({ target: { closest: () => ({ dataset: { op, id } }) } }) };
}

test("F01 a live Nav2 link and 12-axis feedback cannot mask a stale scan or enable departure", async () => {
  const { get, status, action, run } = await historyConsole();
  assert.equal(action("arm").disabled, false);
  assert.equal(get("heading").textContent, "90°");
  Object.assign(status.nav2, { ready: false, reason: "SCAN_STALE" });
  Object.assign(status.nav2.sensors, { ready: false, reason: "SCAN_STALE", scan_age_ms: 1500, nearest_m: .4 });
  Object.assign(status.robot, { sensor_fresh: false, speed: .6, command: [.6, 0, 0] });
  Object.assign(status.teleop, { ready: false, reason: "SCAN_STALE" });
  await run("refresh()");
  assert.equal(get("link").textContent, "웹 연결");
  assert.equal(get("nav-link").textContent, "연결됨");
  assert.equal(get("nav-ready").textContent, "준비 안 됨");
  assert.match(get("nav-reason").textContent, /LiDAR 관측 만료.*SCAN_STALE/);
  assert.match(get("warning").textContent, /LiDAR 관측 만료/);
  assert.equal(get("warning").hidden, false);
  assert.equal(get("physics-axes").textContent, "R7 · 12/12축");
  assert.match(get("sensor-age").textContent, /1,?500 ms/);
  for (const id of ["speed", "heading", "nav-command", "nav-active", "sensor-nearest"])
    assert.equal(get(id).textContent, "미확인", id);
  assert.ok(action("arm").disabled && get("enable").disabled);
  assert.equal(get("stop").disabled, false);
});

function earlyReturn() {
  const samples = [0, 1, 2, 3].map(i => ({ at: 1800000000 + i, x: i, y: 0, control: "AUTO",
    speed: i === 1 ? .45 : 0, command: [i === 1 ? .45 : 0, 0, 0] }));
  const run = { id: "prior-run", name: "도서관 <동문>", status: "CANCELED", reason: "EARLY_RETURN",
    started_at: samples[0].at, ended_at: samples[3].at, initial_soc: .8, final_soc: .7,
    provenance: { mode: "SIM", robot: "HYPER", map_version: "campus-v3",
      control: "M36-MuJoCo-Campus-v3", joint_feedback: "IF12_GO_SIM_12" } };
  return { run, samples, trajectory: samples.map(s => [s.x, s.y]), revision: 3,
    segments: ["W1","W2","HOME"].map(name => ({ name, required: true })),
    visits: [{ idx: 0, name: "W1", at: samples[0].at, result: "NORMAL" }], missed: ["W2","HOME"],
    unfinished: [{ idx: 1, name: "W2", status: "UNVISITED", reason: run.reason },
                 { idx: 2, name: "HOME", status: "RETURN_SUBSTITUTED", reason: run.reason }],
    events: [{ id: 1, run_id: run.id, at: samples[0].at + .8, kind: "REQUEST", detail: { action: "return" } }] };
}

test("history loads one cycle on demand and prints selected evidence without filling gaps", async () => {
  const data = earlyReturn(), id = data.run.id;
  const axes = Array.from({ length: 12 }, (_, i) => ({ joint: "hip_" + i,
    target_rad: .123, position_rad: .456, velocity_rad_s: -.55, torque_nm: 1.345 }));
  data.blackbox = { run_id: id, board: "L3_SIM", sealed: true, first_step: 41, last_step: 43,
    frames: 2, confirmed_frames: 1, dropped: 1, latest: { run_id: id, step: 43, sim_ms: 860,
      feedback_valid: true, command_valid: true, phase: "NAV", axes } };
  const ui = await historyConsole(data);
  ui.run('tab = "history"; render()');
  await ui.click("report", id);
  assert.match(ui.get("report").innerHTML, /응답 확인 1\/2 · 기록 누락 1/);
  assert.match(ui.get("report").innerHTML, /hip_11.*0\.123.*0\.456/);
  ui.get("joint-step").valueAsNumber = 41;
  await ui.click("joints", id);
  assert.equal(ui.reads.at(-1), "/api/report/prior-run/joints/41");
  assert.match(ui.get("joint-frame").innerHTML, /응답 미확인/);
  assert.doesNotMatch(ui.get("joint-frame").innerHTML, /0\.456/);
  await ui.click("pdf", id);
  assert.match(ui.printed[0].html, /주기 41 · SIM/);
  assert.doesNotMatch(ui.printed[0].html, /id="joint-step"/);
  ui.get("joint-step").valueAsNumber = 42;
  await ui.click("joints", id);
  assert.match(ui.get("joint-frame").innerHTML, /주기 42 · 12축 기록 없음/);
});

test("F19 event jump, live alarm and print preview preserve the same early-return evidence", async () => {
  const source = earlyReturn();
  const ui = await historyConsole(source);
  const { get, status, run, printed } = ui;
  run('tab = "history"; render()');
  assert.match(get("events").innerHTML, /data-op="jump" data-id="1"/);
  await ui.click("jump", "1");
  assert.equal(ui.reads.at(-1), "/api/report/prior-run");
  assert.equal(get("scrub").value, 1);
  assert.equal(get("index").textContent, "2/4");
  assert.match(get("sample").textContent, /0\.45 m\/s.*0\.45, 0\.00, 0\.00/);
  const body = get("report").innerHTML.slice(get("report").innerHTML.indexOf("<h2>"));
  assert.match(body, /도서관 &lt;동문&gt;/);
  assert.match(body, /<h2>미점검 지점<\/h2><p>W2<\/p><p>HOME<\/p>/);
  assert.match(body, /W2 · 미방문 · 조기 귀환/);
  assert.match(body, /HOME · 계획 귀환 구간 대체 · 조기 귀환/);
  get("play").click();
  ui.advance();
  status.events = [...status.events, { id: 2, at: status.now, kind: "ALERT", run_id: "live-run",
    detail: { name: "전정대 입구" } }];
  await run("refresh()");
  assert.equal(get("warning").hidden, false);
  assert.match(get("warning").textContent, /기록 재생 중 · 현재 경보.*#2.*전정대 입구/);
  assert.ok(ui.overlay().replay && ui.overlay().track.length === 3);
  await ui.click("pdf", source.run.id);
  assert.equal(printed.length, 1);
  assert.equal(printed[0].html.slice(printed[0].html.indexOf("<h2>")), body);
  assert.doesNotMatch(printed[0].html, /전정대 입구/);
  assert.equal(printed[0].image.src, "data:image/png,track-4");
  assert.equal(printed[0].image.decoded, true);
  assert.equal(get("scrub").value, 2);
  assert.equal(ui.overlay().track.length, 3);
  assert.match(get("warning").textContent, /현재 경보.*#2/);
});
