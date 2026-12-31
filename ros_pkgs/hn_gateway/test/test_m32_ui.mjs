// SPDX-License-Identifier: Apache-2.0
// Run with node test/test_m32_ui.mjs. No server, browser or ROS graph.
import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import test from "node:test";
import vm from "node:vm";

const asset = (name) => readFileSync(new URL("../hn_gateway/static/" + name, import.meta.url), "utf8");

function consoleUI(system = true) {
  // Use the actual button attributes and the app's handlers. Stub out only
  // the DOM operations they need, the map renderer, timers and HTTP boundary.
  const requests = [], nodes = new Map(), buttons = [];
  const element = () => ({ addEventListener() {}, setPointerCapture() {},
    classList: { add() {}, remove() {}, toggle() {} } });
  for (const [tag] of asset("index.html").matchAll(/<[^>]+>/g)) {
    const el = element();
    const id = tag.match(/\bid="([^"]+)"/)?.[1];
    if (id) nodes.set(id, el);
    if (!tag.startsWith("<button")) continue;
    el.dataset = Object.fromEntries([...tag.matchAll(/data-(\w+)(?:="([^"]*)")?/g)].map(([, k, v]) => [k, v || ""]));
    buttons.push(el);
  }
  const byId = (id) => {
    assert.ok(nodes.has(id), "unknown element " + id);
    return nodes.get(id);
  };
  const select = (selector) => selector.split(/,\s*/).flatMap((part) => {
    if (part.startsWith("#")) return [byId(part.slice(1))];
    const match = part.match(/^\[data-(\w+)(?:="([^"]+)")?\]$/);
    return match ? buttons.filter(({ dataset: d }) => match[1] in d &&
      (!match[2] || d[match[1]] === match[2])) : [];
  });
  const fixture = {
    mode: "SIM", session: { mine: true, ticket: "new-frame" }, queue: [{ status: "PENDING" }], queue_state: "HELD", run_id: "run",
    routes: [{ id: 1, approved: true, segments: [] }], schedules: [], events: [],
    robot: { sensor_fresh: true, command: [0, 0, 0] },
    nav2: { system_sim: system, motion_stopped: true, stopped: true, ready: true, connected: true,
      phase: "IDLE", events: [], campus: { ready: true },
      physics: { simulation_only: true, feedback_axes: 12, stopped: true, state: "SUPPORTED" } },
    teleop: { enabled: true, forward_only: system, generation: 3, fresh: true, ready: true },
  };
  const ctx = vm.createContext({
    fixture, AbortSignal, setInterval() {}, setTimeout() {}, window: element(), performance: { now: () => 100 },
    document: { ...element(), getElementById: byId, querySelectorAll: select, querySelector: element,
      body: { dataset: {} } },
    map: { setup: () => new Promise(() => {}), update() {}, layout() {}, setPerspective() {} },
    fetch: async (url, options) => {
      if (url === "/api/state") return { ok: true, json: () => fixture };
      assert.equal(url, "/api/teleop");
      requests.push(JSON.parse(options.body));
      return { ok: true, json: () => ({}) };
    },
  });
  const run = (code) => vm.runInContext(code, ctx);
  run(asset("app.js").replace('import * as map from "/map.js";', ""));
  byId("route").value = "1";
  run(`grid = { mode: "SIM", synthetic: false, sim_nogo: true };
       state = fixture; tab = "manual"; token = "owner"; lastGood = 100;
       manualGeneration = 3; ready = true; render();`);
  return { byId, run, select, fixture, requests };
}

test("M32 fixed route library, multi-job scheduling and measured stop", () => {
  const { run, byId, fixture, select } = consoleUI();
  assert.equal(byId("add-job").disabled, false);
  assert.equal(byId("when").disabled, false);
  assert.equal(byId("new").hidden, true);
  assert.doesNotMatch(byId("library").innerHTML, /data-op="(edit|delete|approve)"/);
  assert.match(byId("campus-model").textContent, /SIM 전용 조향/);
  assert.equal(byId("still").textContent, "안정 정지");
  fixture.nav2.motion_stopped = false;
  run("render()");
  assert.equal(byId("still").textContent, "정지 미확인");
  fixture.nav2.motion_stopped = true;
  Object.assign(fixture.nav2.physics, { terminal: true, feedback_axes: 0 });
  run("render(); updateJobButton(true)");
  assert.equal(byId("add-job").disabled, true);
  assert.equal(byId("still").textContent, "정지 미확인");
  assert.ok(select("[data-key]").every((b) => b.disabled));
});

test("M32 accepts only W and releases the grant on keyup", async () => {
  const { run, select, requests } = consoleUI();
  assert.deepEqual(select("[data-key]").filter((b) => !b.disabled).map((b) => b.dataset.alias), ["KeyW"]);
  const key = (code, type) => run(`key({code:"${code}", type:"${type}", target:{matches:()=>false}, preventDefault(){}})`);
  for (const code of ["ArrowUp", "ArrowLeft", "KeyA", "KeyS", "KeyD", "KeyX", "KeyZ"]) key(code, "keydown");
  assert.equal(requests.length, 0);
  key("KeyW", "keydown");
  await new Promise(setImmediate);
  assert.equal(requests[0].ticket, "new-frame");
  assert.equal(requests[0].keys, "KeyW");
  assert.equal(requests[0].vx, .45);
  key("KeyW", "keyup");
  assert.equal(requests[1].pressed, false);
  assert.equal(requests[1].generation, 3);
  key("KeyW", "keydown");
  assert.equal(requests.length, 2);
});

test("M32 pointer input uses the same forward-only grant", async () => {
  const { select, requests } = consoleUI();
  for (const b of select("[data-key]")) b.onpointerdown({ button: 0, pointerId: 1 });
  await new Promise(setImmediate);
  assert.equal(requests.length, 1);
  assert.equal(requests[0].keys, "KeyW");
  assert.equal(requests[0].generation, 3);
});

test("stored reports use their own SIM and feedback provenance", () => {
  const { run } = consoleUI(false);
  run('const proof = { mode: "SIM", control: "M32-MuJoCo-Campus-v3", joint_feedback: "IF12_GO_SIM_12" }');
  assert.ok(run("isCampusRun({ provenance: JSON.stringify(proof) })"));
  assert.match(run("campusReport(proof)"), /IF-12·GO 12축/);
  const report = run("reportText({run:{provenance:proof}, visits:[], events:[]})");
  assert.match(report, /IF12_GO_SIM_12/);
  assert.doesNotMatch(report, /평면 이동|관절 피드백 · 실기 영상　자료 없음/);
  assert.ok(!run('physicsRun({...proof, joint_feedback:""})'));
  assert.ok(!run('physicsRun({...proof, mode:"MOCK"})'));
  assert.match(run('campusReport({...proof, control:"M26-MuJoCo-Campus-v3+M27.1-Catch"})'), /가상 관절 지지/);
  assert.match(run('campusReport({...proof, control:"M25-Sensor-Campus-v3"})'), /평면 이동/);
});

test("M26 keeps the one-job lock and M24 retains lateral manual input", () => {
  const { byId, fixture, run, requests } = consoleUI(false);
  assert.equal(byId("add-job").disabled, true);
  assert.equal(byId("when").disabled, true);
  delete fixture.nav2.physics;
  run('render(); press(all("[data-key]").find(b => b.dataset.alias === "KeyA"))');
  assert.equal(requests[0].keys, "ArrowLeft");
  assert.equal(requests[0].vy, .3);
});

test("M32 release while a frame is pending cannot produce a delayed press", async () => {
  const { run, requests } = consoleUI();
  run('const b = all("[data-key]").find(el => el.dataset.alias === "KeyW"); press(b); release(b)');
  await new Promise(setImmediate);
  assert.ok(requests.length >= 1);
  assert.ok(requests.every(request => request.pressed === false));
});

test("M34 measured body data, M1 age and HTTP latency remain distinct", async () => {
  const { fixture, run, byId } = consoleUI();
  Object.assign(fixture.robot, { yaw: Math.PI / 2, soc: .55, speed: .123, angular_speed: -.64 });
  fixture.observation = { sim_ns: 11220000000, age_ms: 19 };
  await run("performance.now = (() => { let n = 0; return () => n++ === 0 ? 100 : 137; })(); refresh()");
  assert.equal(byId("heading").textContent, "90°");
  assert.equal(byId("speed").textContent, "0.12 m/s");
  assert.equal(byId("nav-turn").textContent, "-0.64 rad/s");
  assert.equal(byId("battery").textContent, "55.0%");
  assert.equal(byId("latency").textContent, "37 ms");
  assert.equal(byId("observation").textContent, "M1 관측 11.22 s · 수신 후 19 ms");
  fixture.robot.sensor_fresh = false;
  run("render()");
  for (const id of ["heading", "speed", "nav-turn"]) assert.equal(byId(id).textContent, "미확인");
});

if (process.env.HN_M34_PILOT) test("M34 recorded M1 heading, age and round trip in the console", async () => {
  const { fixture, run, byId } = consoleUI();
  const { polls, passed, mode, case: scenario } = JSON.parse(readFileSync(process.env.HN_M34_PILOT, "utf8"));
  assert.ok(passed && mode === "SIM" && scenario === "pilot" && polls.length);
  for (const p of polls) {
    fixture.robot.yaw = p.pose[2];
    fixture.observation = p.observation;
    const ms = (p.end - p.start) / 1e6;
    assert.ok(ms > 0 && p.observation.frame === "pair360_map");
    await run(`performance.now = (() => { let n = 0; return () => n++ === 0 ? 0 : ${ms}; })(); refresh()`);
    const o = p.observation;
    assert.equal(byId("observation").textContent,
      `M1 관측 ${(o.sim_ns / 1e9).toFixed(2)} s · 수신 후 ${o.snapshot_ms - o.received_ms} ms`);
    assert.equal(byId("latency").textContent, Math.round(ms) + " ms");
    assert.equal(byId("heading").textContent, Math.round(p.pose[2] * 180 / Math.PI) + "°");
  }
  console.log("M34 verified pilot polls", polls.length);
});
