// SPDX-License-Identifier: Apache-2.0
// Project coordinates, exclusions and drawn routes through the shipped 2D and 3D views.
import assert from "node:assert/strict";
import test from "node:test";
import vm from "node:vm";
import { asset, consoleElements, loadConsole } from "./console_fixture.mjs";

const close = (x,y) => assert.ok(Math.abs(x-y) < 1e-6, `${x} != ${y}`);
function display(file) {
  const log = [], noop = () => {};
  const context = new Proxy({
    createLinearGradient: () => ({addColorStop: noop}),
  }, { get(t,k) { return t[k] ?? ((...a) => log.push([k,...a])); } });
  const el = {width:0, height:0, clientWidth:1000, clientHeight:700,
    getContext: () => context, addEventListener: noop, classList: {toggle:noop}};
  const ctx = vm.createContext({document:{getElementById:()=>el,createElement:()=>el},
    Image:class {}, devicePixelRatio:1, scene:{}, console});
  const run = code => vm.runInContext(code,ctx);
  run(asset(file).replace(/^import .*$/mg,"").replaceAll("export function ","function ")
    .replaceAll("export async function ","async function ").replaceAll("export const ","const "));
  return {run,log};
}
const home = [-48.46,119.61];
for (const yaw of [0,Math.PI/2,Math.PI,-Math.PI/2]) {
  test(`2D nose, station, metric ellipse and coordinate round trip at ${yaw}`, () => {
    const {run,log}=display("map.js");
    run(`grid={station:[${home}]}; W=1000;H=700;midY=350;zoom=42;pitch=.58;campus=true;
      center=[-49,120];world={robot:{speed:0}};
      pin(...grid.station,"충전소",true,[]);robot(...grid.station,${yaw},true)`);
    const station = log.find(l=>l[0]==="arc").slice(1,3);
    const centre = log.find(l=>l[0]==="translate").slice(1);
    assert.deepEqual(station,centre);
    const back = run(`pixel(${station})`);
    close(back[0],home[0]);close(back[1],home[1]);
    const ring = log.find(l=>l[0]==="ellipse");
    close(ring[3],126);close(ring[4],126*.58);
    const theta = log.find(l=>l[0]==="rotate")[1];
    const point = run(`screen([grid.station[0]+Math.cos(${yaw}),grid.station[1]+Math.sin(${yaw})])`);
    const a = Math.atan2(point[1]-station[1],point[0]-station[0]);
    close(Math.sin(theta-a),0);close(Math.cos(theta-a),1);
    assert.ok(log.some(l=>l[0]==="moveTo" && l[1]===30 && l[2]===0));
  });
  test(`3D uses same world station and positive forward axis at ${yaw}`, () => {
    const {run,log}=display("scene.js");
    run(`sample={moving:false,robot:{vx:0,vy:0,wz:0}};
      const mock={img:{height:1},grid:{origin:[0,0],resolution:.1,station:[${home}]},segments:[]};
      const robot={x:${home[0]}-Math.cos(${yaw}),y:${home[1]}-Math.sin(${yaw}),yaw:${yaw}};
      render(mock,robot)`);
    // A surveyed point 1 m ahead projects above the robot centre.
    const f=693, a=Math.atan2(4.5,7.25);
    const project=(x,y,z=.012)=> {
      const d=(y+5.6)*Math.cos(a)+(4.5-z)*Math.sin(a);
      return [500+f*x/d,253.4+f*((4.5-z)*Math.cos(a)-(y+5.6)*Math.sin(a))/d];
    };
    const path = log.filter(l=>l[0]==="lineTo");
    for(const p of [project(.34,1),project(0,3),project(-3,0),project(3,0),project(0,-3),project(0,1.60,0)]) {
      assert.ok(path.some(l=>Math.hypot(l[1]-p[0],l[2]-p[1])<1e-6),String(p));
      assert.ok(p[0]>0 && p[1]>0 && p[0]<1000 && p[1]<700);
    }
    assert.ok(project(0,1)[1]<project(0,0)[1]);
    assert.ok(log.some(l=>l[0]==="fillText" && l[1]==="충전소"));
    assert.ok(log.some(l=>l[0]==="fillText" && l[1]==="3 m"));
  });
}

test("3D ground uses the live detour and exclusion disk in map metres, clearing both on the next update", () => {
  const calls = [];
  const ground = new Proxy({}, {
    get(target, key) {
      if (key === "getImageData") return () => ({ data: [] });
      return (...args) => calls.push([key, ...args, target.strokeStyle]);
    },
  });
  const element = () => ({ getContext: () => ground });
  const ctx = vm.createContext({
    document: { createElement: element, getElementById: element },
    requestAnimationFrame: () => 1,
  });
  const source = asset("scene.js");
  vm.runInContext(source.replaceAll("export function", "function"), ctx);
  const paint = overlay => {
    ctx.overlay = { segments: [], track: [], ...overlay };
    calls.length = 0;
    vm.runInContext(`update({width:10,height:10}, {origin:[-83,63],resolution:.1},
      {robot:{x:-48,y:119,yaw:0,sensor_fresh:true}}, overlay);
      if (sample) paintGround(sample, sample.robot);`, ctx);
  };
  paint({review:{original:[[-47,120],[-46,120]],path:[[-47,120],[-46,121]]},exclusions:[[-46,120,.35]]});
  assert.deepEqual(calls.find(c => c[0] === "arc").slice(1,4), [-46,120,.35]);
  assert.deepEqual(calls.filter(c => c[0] === "stroke" && c.at(-1) !== "#ffffffbc").slice(-3).map(c => c.at(-1)),
    ["#315bc3","#b64d0c","#962626"]);
  for (const overlay of [{}, { stale:true, exclusions:[[-46,120,.35]] }]) {
    paint(overlay);
    assert.ok(!calls.some(c => c[0] === "arc" || c.at(-1) === "#b64d0c"));
  }
});

function editor(flag) {
  const element = () => ({ addEventListener() {}, classList: { toggle() {} } });
  const { nodes } = consoleElements(element);
  const get = id => nodes.get(id);
  const select = s => s.startsWith("#new,") || s === "[data-control]" ? [get("new"), get("save")] : [];
  const ctx = vm.createContext({
    document: { ...element(), getElementById: get, querySelector: element, querySelectorAll: select, body: { dataset: {} } },
    window: element(), setInterval() {}, setTimeout() {}, clearTimeout() {}, performance: { now: () => 50 },
    map: { setup: () => new Promise(() => {}), update: (_, overlay) => { ctx.overlay = overlay; }, layout() {} },
    flag,
  });
  const run = loadConsole(ctx);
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
