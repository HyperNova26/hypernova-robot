// SPDX-License-Identifier: Apache-2.0
// Execute the shipped console. Only the DOM, API, clock and map surface are doubles.
import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import test from "node:test";
import vm from "node:vm";

const asset = name => readFileSync(new URL("../hn_gateway/static/" + name, import.meta.url), "utf8");

async function consoleUI(report) {
  const nodes = new Map(), buttons = [], reads = [], printed = [];
  const element = () => ({
    addEventListener(type, fn) { this[type] = fn; },
    classList: { add() {}, remove() {}, toggle() {} },
    scrollIntoView() {}, click() { return this.onclick(); },
  });
  for (const [tag] of asset("index.html").matchAll(/<[^>]+>/g)) {
    const el = element(), id = tag.match(/\bid="([^"]+)"/)?.[1];
    if (id) nodes.set(id, el);
    if (!tag.startsWith("<button")) continue;
    el.dataset = Object.fromEntries([...tag.matchAll(/data-(\w+)(?:="([^"]*)")?/g)].map(([, k,v]) => [k, v || ""]));
    buttons.push(el);
  }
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
  const run = code => vm.runInContext(code, ctx);
  run(asset("app.js").replace('import * as map from "/map.js";', ""));
  await run('grid = { mode:"SIM", version:"campus-v3", synthetic:false, sim_nogo:true }; token="owner"; refresh()');
  return { status, get, action, run, reads, printed, overlay: () => overlay, advance: () => timer(),
    click: (op, id) => aside.click({ target: { closest: () => ({ dataset: { op, id } }) } }) };
}

test("F01 a live Nav2 link and 12-axis feedback cannot mask a stale scan or enable departure", async () => {
  const { get, status, action, run } = await consoleUI();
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
  const ui = await consoleUI(data);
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
  const ui = await consoleUI(source);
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
