// SPDX-License-Identifier: Apache-2.0
// Exercise the route editor with the real handlers and an inert map and transport.
import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import test from "node:test";
import vm from "node:vm";

const asset = name => readFileSync(new URL("../hn_gateway/static/" + name, import.meta.url), "utf8");

function editor(flag) {
  const element = () => ({ addEventListener() {}, classList: { toggle() {} } });
  const nodes = new Map([...asset("index.html").matchAll(/\bid="([^"]+)"/g)].map(([, id]) => [id, element()]));
  const get = id => nodes.get(id);
  const select = s => s.startsWith("#new,") || s === "[data-control]" ? [get("new"), get("save")] : [];
  const ctx = vm.createContext({
    document: { ...element(), getElementById: get, querySelector: element, querySelectorAll: select, body: { dataset: {} } },
    window: element(), setInterval() {}, setTimeout() {}, clearTimeout() {}, performance: { now: () => 50 },
    map: { setup: () => new Promise(() => {}), update: (_, overlay) => { ctx.overlay = overlay; }, layout() {} },
    flag,
  });
  const run = code => vm.runInContext(code, ctx);
  run(asset("app.js").replace('import * as map from "/map.js";', ""));
  run(`grid = { mode: "SIM", station: [1, 2], synthetic: false, sim_nogo: true };
    state = { station: grid.station, queue: [], schedules: [], events: [], robot: {sensor_fresh:true, command:[0,0,0]},
      session: { mine:true }, teleop: { enabled:true, forward_only:false },
      nav2: { system_sim:true, drawn_routes:flag, motion_stopped:true, phase:"IDLE", events:[],
        physics:{ simulation_only:true, stopped:true, feedback_axes:12, state:"SUPPORTED" } },
      routes:[{id:7, name:"순찰", revision:1, segments:[], approved:false}] };
    token = "owner"; lastGood = 50; tab = "routes"; render();`);
  return { run, get, value: expr => JSON.parse(run("JSON.stringify(" + expr + ")")) };
}

test("only explicit drawn-route capability unlocks the 12-axis route library", () => {
  for (const flag of [undefined, false, "true", 1]) {
    const { get } = editor(flag);
    assert.ok(get("new").hidden && get("new").disabled);
    assert.doesNotMatch(get("library").innerHTML, /data-op="(edit|approve|delete)"/);
  }
  const { get, run } = editor(true);
  assert.ok(!get("new").hidden && !get("new").disabled && !get("save").disabled);
  for (const action of ["approve", "edit", "delete"])
    assert.ok(get("library").innerHTML.includes('data-op="' + action + '"'));
  assert.equal(get("still").textContent, "안정 정지");
  assert.equal(get("when").disabled, false);
  run("state.session.mine = false; render()");
  assert.ok(get("save").disabled && get("new").disabled);
  run("state.session.mine = true; state.nav2.physics.terminal = true; render()");
  assert.ok(get("save").disabled && get("new").disabled);
});

test("bends are not inspections, undo restores them and the return always ends at the dock", async () => {
  const { get, run, value } = editor(true);
  get("new").onclick();
  run('pick([2,2]); $("home").onclick(); pick([3,2.4]); pick([4,2]); $("undo").onclick()');
  assert.deepEqual(value("draft.home.original"), [[3,2.4]]);
  run('pick([4,2]); $("home").onclick(); pick([3,1.8])');
  assert.deepEqual(value("overlay.segments.map(s=>s.path)"),
    [[[1,2],[2,2]], [[2,2],[3,2.4],[4,2]], [[4,2],[3,1.8],[1,2]]]);
  run('let saved; command = async (op, args) => { saved = args; return {route_id: 9}; }');
  await get("save").onclick();
  assert.deepEqual(value("saved.points.map(p=>[p.name,p.inspect,p.required])"), [["W1",true,true],["W2",true,true]]);
  assert.deepEqual(value("saved.home"), { x:1, y:2, original:[[3,1.8]] });
  run(`edit({id:9,name:"test",segments:[
    {x:4,y:2,original:[[1,2],[3,2.4],[4,2]]},
    {x:1,y:2,original:[[4,2],[3,1.8],[1,2]]}
  ]})`);
  assert.deepEqual(value("draft.points[0].original"), [[3,2.4]]);
  assert.deepEqual(value("draft.home.original"), [[3,1.8]]);
});

test("M36 keeps camera, detour review and recorded firmware evidence", () => {
  const { get, run } = editor(true);
  run(`state.detour = {kind:"DETOUR",name:"W2",remaining_m:3};
       state.camera = {fresh:true,sim_ms:100,age_ms:30}; render();
       const proof = {mode:"SIM",control:"M36-MuJoCo-Campus-v3",joint_feedback:"IF12_GO_SIM_12"};`);
  assert.equal(get("resume").textContent, "경로 재승인");
  assert.match(get("camera").textContent, /모의 전방 영상/);
  assert.ok(run("physicsRun(proof) && isCampusRun({provenance:proof})"));
  assert.ok(!run('physicsRun({...proof, joint_feedback:""})'));
});
