// SPDX-License-Identifier: Apache-2.0
// Execute the shipped event handlers against inert DOM, map and loopback API substitutes.
import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import test from "node:test";
import vm from "node:vm";

const asset = name => readFileSync(new URL("../hn_gateway/static/" + name, import.meta.url), "utf8");

async function consoleUI() {
  const nodes = new Map(), buttons = [], requests = [], dialogs = [];
  const element = () => ({ addEventListener() {}, classList: { add() {}, remove() {}, toggle() {} } });
  for (const [tag] of asset("index.html").matchAll(/<[^>]+>/g)) {
    const el = element(), id = tag.match(/\bid="([^"]+)"/)?.[1];
    if (id) nodes.set(id, el);
    if (!tag.startsWith("<button")) continue;
    el.dataset = Object.fromEntries([...tag.matchAll(/data-(\w+)(?:="([^"]*)")?/g)].map(([, k,v]) => [k, v || ""]));
    buttons.push(el);
  }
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
  const run = code => vm.runInContext(code, ctx);
  run(asset("app.js").replace('import * as map from "/map.js";', ""));
  await run('grid = { mode:"SIM", synthetic:false, sim_nogo:true }; token = "owner"; ask = confirm; refresh()');
  return { get, handler, run, status, dialogs, requests, confirm: get("confirm-position") };
}

test("position confirmation uses the latest ticket while the guard is held and cannot start motion", async () => {
  const { get, handler, run, status, dialogs, requests, confirm } = await consoleUI();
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
  const { get, handler, run, status, requests, confirm } = await consoleUI();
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
    const { status, requests, confirm } = await consoleUI();
    change(status);
    await assert.rejects(confirm.onclick(), /다시 확인/);
    assert.equal(requests.length, 0);
  }
  const ui = await consoleUI();
  ui.run("ask = async () => { sessionId++; return true; }");
  await assert.rejects(ui.confirm.onclick(), /다시 확인/);
  assert.equal(ui.requests.length, 0);
});

test("only a separate current route review may resume", async () => {
  const { status, get, run, dialogs, requests, handler } = await consoleUI();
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
  const ui = await consoleUI(), s = ui.status;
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
