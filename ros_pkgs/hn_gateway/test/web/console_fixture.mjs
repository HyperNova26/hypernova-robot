// SPDX-License-Identifier: Apache-2.0
// Each test supplies its own DOM stubs and VM context for the shipped console.
import { readFileSync } from "node:fs";
import vm from "node:vm";

export const asset = name => readFileSync(new URL("../../hn_gateway/static/" + name, import.meta.url), "utf8");

export function consoleElements(element) {
  const nodes = new Map(), buttons = [];
  for (const [tag] of asset("index.html").matchAll(/<[^>]+>/g)) {
    const el = element(), id = tag.match(/\bid="([^"]+)"/)?.[1];
    if (id) nodes.set(id, el);
    if (!tag.startsWith("<button")) continue;
    el.dataset = Object.fromEntries([...tag.matchAll(/data-(\w+)(?:="([^"]*)")?/g)].map(([, k, v]) => [k, v || ""]));
    buttons.push(el);
  }
  return { nodes, buttons };
}

export function loadConsole(ctx) {
  const run = code => vm.runInContext(code, ctx);
  // Tests supply the map surface in the isolated context.
  run(asset("app.js").replace('import * as map from "/map.js";', ""));
  return run;
}
