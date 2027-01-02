// SPDX-License-Identifier: Apache-2.0
// Local perspective display for planar SIM. No pose or command is sent from this renderer.
const canvas = document.getElementById("scene"),
  ctx = canvas.getContext("2d"),
  tile = document.createElement("canvas"),
  ground = tile.getContext("2d");
const density = 42, extent = 18, ahead = 21;
tile.width = extent * 2 * density;
tile.height = (ahead + 7) * density;
let sample, frame = 0, pose, stamp = 0, stride = 0;
const clamp = (v, a, b) => Math.min(b, Math.max(a, v));
const xy = (p) => (Array.isArray(p) ? p : [p.x, p.y]);

function paintGround({ img, grid, segments, track, review, retreat, exclusions }, { x, y, yaw }) {
  const px = grid.resolution * density;
  ground.fillStyle = "#d4dcdf";
  ground.fillRect(0, 0, tile.width, tile.height);
  ground.save();
  ground.translate(extent * density, ahead * density);
  ground.rotate(yaw - Math.PI / 2);
  ground.imageSmoothingEnabled = false;
  ground.drawImage(img, (grid.origin[0] - x) * density,
    (y - grid.origin[1]) * density - img.height * px, img.width * px, img.height * px);
  ground.scale(density, -density);
  ground.translate(-x, -y);
  ground.strokeStyle = "#23657924";
  ground.lineWidth = .024;
  ground.beginPath();
  for (let i = -30; i <= 30; i++) {
    ground.moveTo(Math.floor(x) + i, y - 30);
    ground.lineTo(Math.floor(x) + i, y + 30);
    ground.moveTo(x - 30, Math.floor(y) + i);
    ground.lineTo(x + 30, Math.floor(y) + i);
  }
  ground.stroke();
  ground.lineCap = ground.lineJoin = "round";
  function route(points, color, dash) {
    if (!points?.length) return;
    ground.beginPath();
    for (const p of points) ground.lineTo(...xy(p));
    ground.setLineDash([]);
    ground.strokeStyle = "#ffffffbc";
    ground.lineWidth = .14;
    ground.stroke();
    ground.setLineDash(dash);
    ground.strokeStyle = color;
    ground.lineWidth = .077;
    ground.stroke();
  }
  for (const s of segments) route(s.path, "#4368cc", [.24, .13]);
  route(track?.slice(-500), "#078574", []);
  if (review) {
    route(review.original, "#315bc3", [.24, .13]);
    route(review.path, "#b64d0c", []);
  }
  if (retreat) route(retreat.path, "#7842bd", [.35, .13]);
  // Apply the same world transform as the map, including its metre scale.
  ground.setLineDash([]);
  for (const [cx, cy, radius] of exclusions || []) {
    ground.beginPath();
    ground.arc(cx, cy, radius, 0, Math.PI * 2);
    ground.fillStyle = "#be3b3ba6";
    ground.fill();
    ground.lineWidth = .06;
    ground.strokeStyle = "#962626";
    ground.stroke();
  }
  ground.restore();
}

// The optical axis looks ahead from behind the body. One scanline samples
// one ground distance, giving the same pinhole projection as the 3D geometry.
function render(scene, r) {
  const ratio = Math.min(devicePixelRatio, 1.5);
  const w = Math.round(canvas.clientWidth * ratio), h = Math.round(canvas.clientHeight * ratio);
  if (!w || !h) return;
  if (canvas.width !== w || canvas.height !== h) {
    canvas.width = w;
    canvas.height = h;
  }
  const f = Math.min(.84 * w, .99 * h), cx = w * .5, cy = h * .362;
  const height = 4.5, back = 5.6, pitch = Math.atan2(height, back + 1.65);
  const sin = Math.sin(pitch), cos = Math.cos(pitch);
  const project = (x, y, z = 0) => {
    const depth = (y + back) * cos + (height - z) * sin;
    return [cx + f * x / depth, cy + f * ((height - z) * cos - (y + back) * sin) / depth];
  };
  const local = ([x, y]) => [
    (x - r.x) * Math.sin(r.yaw) - (y - r.y) * Math.cos(r.yaw),
    (x - r.x) * Math.cos(r.yaw) + (y - r.y) * Math.sin(r.yaw),
  ];
  function line(points, color, thickness, fill) {
    ctx.beginPath();
    for (const p of points) ctx.lineTo(...project(...p));
    if (fill) {
      ctx.closePath();
      ctx.fillStyle = fill;
      ctx.fill();
    }
    if (thickness) {
      ctx.strokeStyle = color;
      ctx.lineWidth = thickness * ratio;
      ctx.stroke();
    }
  }
  ctx.lineJoin = ctx.lineCap = "round";
  const sky = ctx.createLinearGradient(0, 0, 0, .36 * h);
  sky.addColorStop(0, "#b4ced6");
  sky.addColorStop(1, "#e1e9ec");
  ctx.fillStyle = sky;
  ctx.fillRect(0, 0, w, h);
  paintGround(scene, r);
  for (let v = 0; v < h; v++) {
    const slope = (v - cy) / f, depth = height / (slope * cos + sin);
    const y = depth * (cos - slope * sin) - back;
    if (depth <= 0 || y >= ahead || y <= -7) continue;
    const width = 2 * extent * f / depth;
    ctx.drawImage(tile, 0, (ahead - y) * density, tile.width, 1, cx - width / 2, v, width, 1);
  }

  // Extrude only occupied cells from the campus grid. Keepout and unknown
  // regions stay flat and retain their source colours. Heights are illustrative.
  if (scene.cells) {
    const { grid, cells } = scene;
    const u = Math.floor((r.x - grid.origin[0]) / grid.resolution);
    const v = grid.height - 1 - Math.floor((r.y - grid.origin[1]) / grid.resolution);
    const extentPx = Math.ceil(13 / grid.resolution);
    const blocks = [];
    for (let j = Math.max(v - extentPx, 0); j <= Math.min(v + extentPx, grid.height - 1); j++) {
      for (let i = Math.max(u - extentPx, 0); i <= Math.min(u + extentPx, grid.width - 1); i++) {
        if (cells[(j * grid.width + i) * 4] !== 83) continue;
        const a = grid.origin[0] + i * grid.resolution;
        const b = grid.origin[1] + (grid.height - 1 - j) * grid.resolution;
        const [x, y] = local([a, b]);
        if (y < -3 || y > 13 || Math.abs(x) > 10) continue;
        blocks.push([y, a, b]);
      }
    }
    for (const [, a, b] of blocks.sort((l, r) => r[0] - l[0])) {
      const d = grid.resolution;
      const face = [[a,b],[a+d,b],[a+d,b+d],[a,b+d]].map(local);
      const top = face.map(([x,y]) => [x, y, .42]);
      for (let i = 0; i < 4; i++) {
        const j = (i + 1) % 4;
        line([face[i], face[j], top[j], top[i]], null, 0, i % 2 ? "#546979" : "#66808b");
      }
      line(top, null, 0, "#8aa1ad");
    }
  }
  const haze = ctx.createLinearGradient(0, 0, 0, .36 * h);
  haze.addColorStop(0, "#dfebeffa");
  haze.addColorStop(1, "#dfebef00");
  ctx.fillStyle = haze;
  ctx.fillRect(0, 0, w, h);
  const circle = (radius, x = 0, y = 0) => Array.from({ length: 97 }, (_, i) =>
    [x + radius * Math.cos(i * Math.PI / 48), y + radius * Math.sin(i * Math.PI / 48), .012]);
  line(circle(3), "#007d76", 1.9, "#42cbb115");
  ctx.setLineDash([3 * ratio, 6 * ratio]);
  line(circle(1.5), "#02766f73", 1);
  ctx.setLineDash([]);
  for (let i = 0; i < 24; i++) {
    const x = Math.sin(i * Math.PI / 12), y = Math.cos(i * Math.PI / 12);
    const p = i % 6 ? 2.93 : 2.83;
    line([[p*x, p*y], [3*x, 3*y]], "#00776b", 1.5);
  }
  line([[-.19, 1.39], [0, 1.60], [.19, 1.39]], "#fff", 6);
  line([[-.19, 1.39], [0, 1.60], [.19, 1.39]], "#00776b", 3);
  const [sx, sy] = local(scene.grid.station);
  if (sy > -3 && sy < 13) {
    line(circle(.34, sx, sy), "#976825", 2, "#f8dd96a0");
    const [u, v] = project(sx, sy, .012);
    const offset = (sx > 0 ? 1 : -1) * ratio;
    ctx.beginPath();
    ctx.moveTo(u, v);
    ctx.lineTo(u + offset * 82, v + 25*ratio);
    ctx.strokeStyle = "#855524";
    ctx.lineWidth = 1.5*ratio;
    ctx.stroke();
    ctx.beginPath();
    ctx.roundRect(u + offset*106 - 29*ratio, v + 13*ratio, 58*ratio, 24*ratio, 6*ratio);
    ctx.fillStyle = "#765022";
    ctx.fill();
    ctx.fillStyle = "white";
    ctx.textAlign = "center";
    ctx.font = `bold ${12*ratio}px system-ui`;
    ctx.fillText("충전소", u + offset*106, v + 29*ratio);
  }
  const [tx, ty] = project(0, 3, .04);
  ctx.beginPath();
  ctx.roundRect(tx - 22 * ratio, ty - 13 * ratio, 44 * ratio, 23 * ratio, 6 * ratio);
  ctx.fillStyle = "#00655d";
  ctx.fill();
  ctx.fillStyle = "white";
  ctx.font = `bold ${13 * ratio}px system-ui`;
  ctx.textAlign = "center";
  ctx.fillText("3 m", tx, ty + 3 * ratio);
  drawRobot(line, project, f / 7.2 / ratio);
}

// Enlarged schematic with opposing diagonal leg pairs. The measured body
// pose comes from SIM. The joints, scale and step cycle are illustrative.
function drawRobot(line, project, px) {
  const [x, y] = project(0, 0);
  const radius = project(.54, 0)[0] - x;
  ctx.beginPath();
  ctx.ellipse(x, y, radius, radius * .74, 0, 0, Math.PI * 2);
  ctx.fillStyle = "#163e4833";
  ctx.fill();
  const body = (width, length, low, high, base, side, roof) => {
    const a = width / 2, b = length / 2;
    const face = [[-a,-b,low], [a,-b,low], [a,b,low], [-a,b,low]];
    const top = face.map(([x, y]) => [x, y, high]);
    for (const i of [1, 3, 0]) {
      const j = (i + 1) % 4;
      line([face[i], face[j], top[j], top[i]], "#183045", .75, i === 0 ? base : side);
    }
    line(top, "#183045", 1, roof);
  };
  for (const front of [1, -1]) {
    for (const side of [-1, 1]) {
      const phase = stride + (front * side > 0 ? 0 : Math.PI);
      const { vx, vy, wz } = sample.robot;
      const sideStep = Math.abs(vy) > .01;
      const turning = !sideStep && !vx && Math.abs(wz) > .01;
      const travel = sample.moving ? .10 * Math.sin(phase) : 0;
      const swing = sideStep ? 0 : turning ? side*Math.sign(wz)*travel : travel;
      const lateral = sideStep ? -Math.sign(vy)*travel : turning ? -front*Math.sign(wz)*travel : 0;
      const lift = sample.moving ? .07 * Math.max(0, Math.cos(phase)) : 0;
      const hip = [side*.26, front*.25, .48], knee = [side*.33, front*.25 - .18 + swing/2, .24 + lift];
      const foot = [side*.36 + lateral, front*.25 + swing, .035 + lift];
      line([hip, knee], "#102939", px * .115);
      line([hip, knee], "#566c79", px * .068);
      line([knee, foot], "#102939", px * .073);
      line([foot, foot], "#132838", px * .112);
      line([hip, hip], "#213948", px * .16);
      line([hip, hip], "#9baeb6", px * .083);
    }
  }
  body(.43, .78, .36, .60, "#224450", "#475d6a", "#fbfcfc");
  line([[-.15,-.397,.492],[.15,-.397,.492]], "#ff715c", px * .035);
  line([[-.18,.32,.61],[.18,.32,.61]], "#00aa91", px * .055);
  body(.21, .21, .60, .72, "#0d2634", "#284252", "#59788b");
  line([[-.08,-.11,.655],[.08,-.11,.655]], "#55e2ca", px * .02);
}

function animate(now) {
  frame = 0;
  if (!sample || canvas.hidden || document.hidden) return;
  const delta = clamp(now - stamp, 0, 100);
  stamp = now;
  const focus = sample.robot;
  if (!pose || Math.hypot(focus.x - pose.x, focus.y - pose.y) > 1) {
    pose = { x: focus.x, y: focus.y, yaw: focus.yaw };
  }
  const factor = 1 - Math.exp(-delta / 54);
  const turn = Math.atan2(Math.sin(focus.yaw - pose.yaw), Math.cos(focus.yaw - pose.yaw));
  pose.x += (focus.x - pose.x) * factor;
  pose.y += (focus.y - pose.y) * factor;
  pose.yaw += turn * factor;
  if (sample.moving) stride += delta * .014 * (focus.vx < 0 ? -1 : 1);
  render(sample, pose);
  const changing = Math.abs(turn) > .002 || Math.hypot(focus.x - pose.x, focus.y - pose.y) > .002;
  if (changing || sample.moving) frame = requestAnimationFrame(animate);
}

let pixels;
export function update(img, grid, world, overlay) {
  if (!pixels) {
    const raster = document.createElement("canvas");
    raster.width = grid.width;
    raster.height = grid.height;
    const reader = raster.getContext("2d");
    reader.drawImage(img, 0, 0);
    pixels = reader.getImageData(0, 0, grid.width, grid.height).data;
  }
  const r = world.robot;
  const valid = !overlay.stale && r.sensor_fresh && [r.x, r.y, r.yaw].every(Number.isFinite);
  canvas.hidden = false;
  document.getElementById("scene-offline").hidden = valid;
  if (!valid) {
    stride = 0;
    sample = pose = null;
    return;
  }
  sample = { img, grid, cells: pixels, robot: r, track: overlay.track, segments: overlay.segments,
    review: overlay.review, retreat: overlay.retreat, exclusions: overlay.exclusions,
    moving: r.speed > .02 || Math.abs(r.angular_speed) > .05 };
  if (!frame) frame = requestAnimationFrame(animate);
}
export function hide() {
  canvas.hidden = true;
  document.getElementById("scene-offline").hidden = true;
  sample = pose = null;
}
