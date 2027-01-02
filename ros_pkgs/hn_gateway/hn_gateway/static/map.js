// SPDX-License-Identifier: Apache-2.0
import * as scene from "/scene.js";

// Map coordinates are metres. Bearings are positive counter-clockwise in pair360_map.
const $ = (id) => document.getElementById(id);
const plot = $("map"),
  ctx = plot.getContext("2d"),
  img = new Image();
const pointsOf = (segments) => segments.flatMap((s) => s.path || [[s.x, s.y]]);
const xy = (p) => (Array.isArray(p) ? p : [p.x, p.y]);
export const credit = "PAIR360 · Kim et al., IEEE RA-L 2024 · ODbL 1.0 · 팀 촬영본 2026-11-15";
let grid,
  campus,
  perspective = false,
  midY,
  minZoom = 1,
  world,
  center,
  zoom,
  W,
  H,
  mode = "fit",
  pitch = 1,
  drag,
  onPick;
let visibility = { segments: [], track: [], editing: false };

export async function setup(pick, atlas) {
  onPick = pick;
  grid = atlas ? atlas.grid : await (await fetch("/api/map")).json();
  campus = grid.mode === "SIM" && grid.synthetic === false && grid.sim_nogo === true;
  img.src = atlas ? "data:image/png;base64," + atlas.png : "/map.png";
  await img.decode();
  if (img.width !== grid.width || img.height !== grid.height) throw Error("지도 격자가 일치하지 않습니다.");
  $("mapname").textContent = grid.synthetic ? "합성 시험 지도" : campus ? "캠퍼스 v3 · 평면 지도" : "전정대 · PAIR360 v3";
  $("version").textContent = `${grid.frame} / ${grid.version.slice(0, 8)}`;
  $("attribution").textContent = grid.synthetic
    ? `${grid.mode} · 합성 지도`
    : credit;
  $("perspective").onclick = () => setPerspective(!perspective);
  for (const id of ["fit", "track", "full"]) $(id).onclick = () => {
    setPerspective(false);
    layout(id);
  };
  $("tilt").onclick = () => {
    setPerspective(false);
    pitch = pitch === 1 ? 0.58 : 1;
    $("tilt").setAttribute("aria-pressed", pitch !== 1);
    if (campus) layout(mode);
    else draw();
  };
  $("plus").onclick = () => scaleBy(1.4);
  $("minus").onclick = () => scaleBy(1 / 1.4);
  new ResizeObserver(() => {
    W = plot.clientWidth;
    H = plot.clientHeight;
    midY = H / 2;
    const ratio = Math.min(2, devicePixelRatio);
    plot.width = W * ratio;
    plot.height = H * ratio;
    ctx.setTransform(ratio, 0, 0, ratio, 0, 0);
    layout(mode);
  }).observe(plot);
  return grid;
}

export function setPerspective(enabled) {
  perspective = enabled;
  $("mapbox").classList.toggle("perspective", enabled);
  if (campus) $("mapname").textContent = enabled ? "캠퍼스 v3 · 3D 모의 시점" : "캠퍼스 v3 · 평면 지도";
  $("perspective").setAttribute("aria-pressed", enabled);
  if (!enabled) scene.hide();
  draw();
}

export function layout(next = "fit") {
  if (!grid || !W) return;
  mode = next;
  for (const id of ["fit", "track", "full"]) $(id).setAttribute("aria-pressed", mode === id);
  const [x, y] = grid.origin,
    w = grid.width * grid.resolution,
    h = grid.height * grid.resolution;
  let viewW = W, viewH = H;
  if (mode !== "free") {
    midY = H / 2;
    if (campus) {
      // Keep the full route, footprint and track clear of the controls and replay bar.
      const head = document.querySelector(".map-head");
      const top = head.offsetTop + head.offsetHeight + 6;
      const lower = !$("playback").hidden ? $("playback") :
        !$("edit-tip").hidden ? $("edit-tip") : document.querySelector(".legend");
      const bottom = lower.offsetTop - 6;
      viewH = Math.max(60, bottom - top);
      viewW = Math.max(60, W - 52);
      midY = (top + bottom) / 2;
      minZoom = Math.min(1, viewW / w, viewH / (h * pitch)) * 0.8;
    }
  }
  if (mode === "full") {
    center = [x + w / 2, y + h / 2];
    zoom = campus ? 0.96 * Math.min(viewW / w, viewH / (h * pitch)) : 0.87 * Math.min(W / w, H / h);
  } else if (mode === "fit") {
    const pts = [grid.station, ...pointsOf(visibility.segments), ...visibility.track.map(xy)];
    if (campus && !visibility.replay && world?.robot.sensor_fresh) pts.push(xy(world.robot));
    let [minX, minY] = grid.station, maxX = minX, maxY = minY;
    for (const [px, py] of pts) {
      minX = Math.min(minX, px);
      maxX = Math.max(maxX, px);
      minY = Math.min(minY, py);
      maxY = Math.max(maxY, py);
    }
    center = [(minX + maxX) / 2, (minY + maxY) / 2];
    zoom = campus ? Math.min(viewW / (maxX - minX + 10), viewH / ((maxY - minY + 12) * pitch)) * 0.9 :
      Math.min(W / (maxX - minX + 10), H / (maxY - minY + 12)) * 0.85;
  } else if (mode === "track") {
    zoom = campus ? Math.min(viewW, viewH / pitch) / 11 : Math.min(W, H) / 13;
  }
  draw();
}

function screen([x, y]) {
  return [W / 2 + (x - center[0]) * zoom, midY - (y - center[1]) * zoom * pitch];
}
function pixel(x, y) {
  return [center[0] + (x - W / 2) / zoom, center[1] - (y - midY) / zoom / pitch];
}
function scaleBy(factor, u = W / 2, v = midY) {
  if (!world) return;
  const old = pixel(u, v);
  zoom = Math.max(minZoom, Math.min(180, zoom * factor));
  const cur = pixel(u, v);
  center = center.map((val, i) => val + old[i] - cur[i]);
  layout("free");
}
plot.onwheel = (e) => {
  e.preventDefault();
  scaleBy(Math.exp(-e.deltaY * 0.0015), e.offsetX, e.offsetY);
};
plot.onpointerdown = (e) => {
  if (!world || e.button !== 0) return;
  plot.setPointerCapture(e.pointerId);
  drag = { x: e.offsetX, y: e.offsetY, center: [...center], moved: false };
};
plot.onpointermove = (e) => {
  if (!drag) return;
  const dx = e.offsetX - drag.x,
    dy = e.offsetY - drag.y;
  if (Math.hypot(dx, dy) > 4) drag.moved = true;
  if (!drag.moved) return;
  center = [drag.center[0] - dx / zoom, drag.center[1] + dy / zoom / pitch];
  layout("free");
};
plot.onpointerup = (e) => {
  if (drag && !drag.moved && visibility.editing) onPick(pixel(e.offsetX, e.offsetY));
  drag = null;
};
plot.onpointercancel = () => {
  drag = null;
};

function routeLine(points, color, width, dashes = []) {
  if (!points?.length) return;
  ctx.beginPath();
  ctx.lineJoin = "round";
  ctx.lineCap = "round";
  for (const p of points) ctx.lineTo(...screen(xy(p)));
  ctx.setLineDash(dashes);
  ctx.strokeStyle = color;
  ctx.lineWidth = width;
  ctx.stroke();
  ctx.setLineDash([]);
}
function pin(x, y, name, home, labels) {
  const [u, v] = screen([x, y]);
  const color = home ? "#1a494a" : "#294fbd";
  ctx.fillStyle = color;
  ctx.strokeStyle = "white";
  ctx.lineWidth = 2;
  ctx.beginPath();
  ctx.arc(u, v, 5, 0, 2 * Math.PI);
  ctx.fill();
  ctx.stroke();
  ctx.font = "600 12px sans-serif";
  ctx.textAlign = "center";
  ctx.textBaseline = "middle";
  const text = name.slice(0, 12),
    w = ctx.measureText(text).width + 16;
  let offset = home ? 33 : -32;
  if (campus) {
    // Adjacent inspection points can project onto the same pixel at campus scale.
    const overlaps = () => labels.some(([a, b, width]) =>
      Math.abs(a - u) < (w + width) / 2 + 3 && Math.abs(b - v - offset) < 27);
    if (overlaps()) offset = 32;
    if (overlaps()) return;
    labels.push([u, v + offset, w]);
  }
  ctx.beginPath();
  ctx.roundRect(u - w / 2, v + offset - 12, w, 24, 7);
  ctx.fill();
  ctx.fillStyle = "#fff";
  ctx.fillText(text, u, v + offset);
}
function robot(x, y, yaw, live) {
  const [u, v] = screen([x, y]);
  ctx.save();
  ctx.translate(u, v);
  ctx.fillStyle = "#00aa8612";
  ctx.strokeStyle = "#058c7f99";
  ctx.lineWidth = 1.6;
  ctx.beginPath();
  ctx.ellipse(0, 0, zoom * 3, zoom * 3 * pitch, 0, 0, Math.PI * 2);
  ctx.fill();
  ctx.stroke();
  ctx.rotate(-Math.atan2(pitch * Math.sin(yaw), Math.cos(yaw)));
  if (campus) {
    const scale = Math.min(1, Math.max(0.45, (zoom * 3 * pitch) / 21));
    ctx.scale(scale, scale);
  }
  ctx.fillStyle = live ? "#0a6859" : "#885628";
  ctx.beginPath();
  ctx.moveTo(30, 0);
  ctx.lineTo(18, 6);
  ctx.lineTo(18, -6);
  ctx.closePath();
  ctx.fill();
  ctx.beginPath();
  ctx.roundRect(-15, -9, 30, 18, 6);
  ctx.fill();
  ctx.strokeStyle = "#fff";
  ctx.lineWidth = 2;
  ctx.stroke();
  ctx.fillStyle = "#fff";
  ctx.fillRect(6, -5, 3, 10);
  ctx.fillStyle = "#163b43";
  for (const i of [-1, 1])
    for (const j of [-1, 1]) {
      const phase = live && world.robot.speed > 0.02 ? Math.sin(world.now * 14) * i * j * 2 : 0;
      ctx.fillRect(i * 9 - 4 + phase, j * 12 - 2, 8, 4);
    }
  ctx.restore();
}
// Draw the received optical sample synchronously. Only a rendered frame can
// supply the exposure number for a subsequent manual input.
const sensor = document.createElement("canvas");
function exposure(frame) {
  const target = $("view");
  delete target.dataset.step;
  const ctx = target.getContext("2d");
  ctx.clearRect(0, 0, target.width, target.height);
  if (!frame.fresh || frame.width !== 160 || frame.height !== 78 || !Number.isSafeInteger(frame.step)) return;
  const rgb = atob(frame.rgb);
  if (rgb.length !== 3 * frame.width * frame.height) return;
  sensor.width = frame.width;
  sensor.height = frame.height;
  const source = sensor.getContext("2d"), pixels = source.createImageData(frame.width, frame.height);
  for (let i = 0, j = 0; i < rgb.length; i += 3, j += 4) {
    pixels.data[j] = rgb.charCodeAt(i);
    pixels.data[j+1] = rgb.charCodeAt(i+1);
    pixels.data[j+2] = rgb.charCodeAt(i+2);
    pixels.data[j+3] = 255;
  }
  source.putImageData(pixels, 0, 0);
  ctx.drawImage(sensor, 0, 0, target.width, target.height);
  target.dataset.step = String(frame.step);
}
function view(r) {
  if (world.camera) return exposure(world.camera);
  const canvas = $("view"),
    c = canvas.getContext("2d");
  c.fillStyle = "#cad7d8";
  c.fillRect(0, 0, 640, 312);
  c.save();
  c.translate(320, 250);
  c.rotate(r.yaw - Math.PI / 2);
  const [x0, y0] = grid.origin,
    px = grid.resolution * 55;
  c.drawImage(img, (x0 - r.x) * 55, (r.y - y0) * 55 - grid.height * px, grid.width * px, grid.height * px);
  c.restore();
  c.fillStyle = "#05a48a22";
  c.strokeStyle = "#008a7666";
  c.lineWidth = 2;
  c.beginPath();
  c.moveTo(320, 250);
  c.arc(320, 250, 165, -2.28, -0.86);
  c.closePath();
  c.fill();
  c.stroke();
  c.fillStyle = "#0b6256";
  c.font = "bold 24px sans-serif";
  c.fillText("▲", 310, 260);
  c.fillText("3 m", 302, 75);
}

export function update(state, overlay) {
  world = state;
  visibility = overlay;
  plot.classList.toggle("edit", overlay.editing);
  draw();
}
function draw() {
  if (!grid || !W || !world || !img.naturalWidth) return;
  const { segments, track, replay, stale } = visibility,
    r = world.robot;
  const pos = replay ? (track.length ? xy(track.at(-1)) : null) : [r.x, r.y];
  const valid = pos?.every(Number.isFinite) && (replay || (!stale && r.sensor_fresh));
  if (valid && mode === "track") center = pos;
  if (perspective) scene.update(img, grid, world, visibility);
  if (!$("manual").hidden && valid && (grid.mode === "MOCK" || world.teleop?.enabled === true)) view(r);
  const [x0, y0] = grid.origin;
  const size = zoom * grid.resolution;
  ctx.clearRect(0, 0, W, H);
  ctx.imageSmoothingEnabled = size < 1;
  ctx.drawImage(
    img,
    ...screen([x0, y0 + grid.height * grid.resolution]),
    grid.width * size,
    grid.height * size * pitch,
  );
  const step = Math.max(1, 10 ** Math.ceil(Math.log10(45 / zoom)));
  ctx.strokeStyle = "#46697513";
  ctx.lineWidth = 1;
  ctx.beginPath();
  const dx = zoom * step;
  for (let x = (((W / 2 - center[0] * zoom) % dx) + dx) % dx; x < W; x += dx) {
    ctx.moveTo(x, 0);
    ctx.lineTo(x, H);
  }
  const dy = zoom * step * pitch;
  for (let y = (((midY + center[1] * zoom * pitch) % dy) + dy) % dy; y < H; y += dy) {
    ctx.moveTo(0, y);
    ctx.lineTo(W, y);
  }
  ctx.stroke();
  for (const seg of segments) {
    if (seg.corrected) routeLine(seg.original, "#b36b21", 2.5, [4, 5]);
    routeLine(seg.path, "#ffffffde", 6);
    routeLine(seg.path, "#3c60cd", 3.5, [9, 6]);
  }
  routeLine(track, "#008371", 4);
  if (visibility.review) {
    routeLine(visibility.review.original, "#315bc3", 3, [7, 5]);
    routeLine(visibility.review.path, "#b64d0c", 4);
  }
  if (visibility.retreat) routeLine(visibility.retreat.path, "#7842bd", 4, [11, 4]);
  for (const [x, y, radius] of visibility.exclusions || []) {
    const [a, b] = screen([x, y]);
    ctx.beginPath();
    ctx.ellipse(a, b, zoom * radius, zoom * radius * pitch, 0, 0, 2 * Math.PI);
    ctx.fillStyle = "#be3b3b";
    ctx.fill();
  }
  const labels = [];
  pin(...grid.station, "충전소", true, labels);
  for (const seg of segments)
    if (Math.hypot(seg.x - grid.station[0], seg.y - grid.station[1]) > 0.05)
      pin(seg.x, seg.y, seg.name || "지점", false, labels);
  if (valid) {
    const last = track.at(-1),
      prev = track.at(-2);
    const heading = replay
      ? (last?.yaw ?? (prev ? Math.atan2(pos[1] - xy(prev)[1], pos[0] - xy(prev)[0]) : 0))
      : r.yaw;
    if (Number.isFinite(heading)) robot(...pos, heading, !replay);
    $("coords").textContent = `${pos[0].toFixed(2)}, ${pos[1].toFixed(2)} m`;
  } else {
    $("coords").textContent = replay ? "기록 위치 없음" : "현재 위치 미확인";
  }
}
