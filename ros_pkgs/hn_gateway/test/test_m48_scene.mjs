// SPDX-License-Identifier: Apache-2.0
import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import test from "node:test";
import vm from "node:vm";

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
  const source = readFileSync(new URL("../hn_gateway/static/scene.js", import.meta.url), "utf8");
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
