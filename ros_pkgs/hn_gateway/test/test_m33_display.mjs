// SPDX-License-Identifier: Apache-2.0
// Capture the actual map and perspective canvas commands, with no browser or sensor I/O.
import { strict as assert } from "node:assert";
import { readFileSync } from "node:fs";
import test from "node:test";
import vm from "node:vm";

const asset = name => readFileSync(new URL("../hn_gateway/static/" + name, import.meta.url), "utf8");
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
