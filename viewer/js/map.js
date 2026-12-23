"use strict";
/* ---- Map -------------------------------------------------------------- */

function readTheme() {
  const css = getComputedStyle(document.documentElement);
  theme = {};
  for (const name of ["--bg", "--raise", "--line", "--line-strong", "--text", "--muted", "--accent", "--normal",
    "--crash", "--fault", "--goal", "--trail", "--s1", "--s2", "--s3", "--s4"]) {
    theme[name] = css.getPropertyValue(name).trim();
  }
  // All drones look alike unless the "Colour each drone" layer is on.
  const each = layerOn("eachColor");
  for (const { run: r } of layers) {
    r.colors = r.ids.map(id => theme[each ? "--s" + (Math.abs(id) % 4 + 1) : "--normal"]);
  }
}

// Drone i of the layer in use, when nothing is wrong with it.
// Colour by role when the "teams" layer is on: defender = accent, intruder = crash, traffic = muted.
const roleColor = i => {
  const role = run.roles && run.roles[i];
  return role === "defender" ? theme["--accent"] : role === "intruder" ? theme["--crash"]
    : role === "traffic" ? theme["--muted"] : null;
};
const droneColor = i => (layerOn("teams") && roleColor(i))
  || (L.dashed && !layerOn("eachColor") ? theme["--s2"] : run.colors[i]);
const trailColor = i => (layerOn("teams") && roleColor(i))
  || (layerOn("eachColor") ? run.colors[i] : theme["--trail"]);

function applyTheme() {
  const dark = prefs.theme === "dark" || (prefs.theme === "auto" && systemDark.matches);
  document.documentElement.dataset.theme = dark ? "dark" : "light";
  $("themeBtn").textContent = "Theme: " + prefs.theme[0].toUpperCase() + prefs.theme.slice(1);
  readTheme();
  for (const map of maps) map.dirty = true;
  chartKey = undefined;
  faultKey = undefined;
  drawMarkers();
  requestRender();
}

function resize() {
  if (screenName !== "replay") return;     // hidden: the observer calls again
  const dpr = window.devicePixelRatio || 1;
  if (maps.length > 1) {
    // Put the two maps next to or above each other, whichever draws them larger.
    const box = $("maps"), world = layers[0].run.scenario.world;
    const row = Math.min(box.clientWidth / 2 / world.width, box.clientHeight / world.height);
    const column = Math.min(box.clientWidth / world.width, box.clientHeight / 2 / world.height);
    box.style.flexDirection = row >= column ? "row" : "column";
  }
  for (const map of maps) {
    const w = map.canvas.clientWidth, h = map.canvas.clientHeight;
    const pw = Math.max(1, Math.round(w * dpr)), ph = Math.max(1, Math.round(h * dpr));
    map.canvas.width = pw;
    map.canvas.height = ph;
    const world = {
      width: Math.max(...map.layers.map(l => l.run.scenario.world.width)),
      height: Math.max(...map.layers.map(l => l.run.scenario.world.height))
    };
    // "Fit": the whole world inside the padding, which holds the axis labels.
    const left = 44, right = 16, top = 34, bottom = 28;
    const scale = Math.max(1e-6, Math.min((w - left - right) / world.width, (h - top - bottom) / world.height));
    map.fit = { w, h, dpr, scale, world, midX: left + (w - left - right) / 2, midY: top + (h - top - bottom) / 2 };
    for (const l of map.layers) l.view = currentView(map);
    map.dirty = true;
  }
  drawMarkers();
  faultKey = undefined;
  requestRender();
}

// World metres -> canvas px with world point (cx, cy) at the middle of the map,
// plus "margin" px on every side (for the cached paths).
function makeView(fit, scale, cx, cy, margin) {
  const x0 = fit.midX + margin - cx * scale, y0 = fit.midY + margin + cy * scale;
  return {
    w: fit.w + 2 * margin, h: fit.h + 2 * margin, dpr: fit.dpr, scale, world: fit.world,
    x: value => x0 + value * scale,
    y: value => y0 - value * scale
  };
}

const cameraMoved = () => camera.zoom !== 1 || camera.dx !== 0 || camera.dy !== 0;

function currentView(map, margin) {
  const f = map.fit;
  return makeView(f, f.scale * camera.zoom, f.world.width / 2 + camera.dx, f.world.height / 2 + camera.dy, margin || 0);
}

// Zoom by "factor", keeping the world point under (mx, my) where it is.
function zoomAt(map, mx, my, factor) {
  const f = map.fit, before = currentView(map);
  const wx = (mx - before.x(0)) / before.scale, wy = (before.y(0) - my) / before.scale;
  camera.zoom = Math.max(0.2, Math.min(Math.max(40, 300 / f.scale), camera.zoom * factor));
  const scale = f.scale * camera.zoom;
  camera.dx = wx - (mx - f.midX) / scale - f.world.width / 2;
  camera.dy = wy + (my - f.midY) / scale - f.world.height / 2;
  cameraTouched();
}

let settleTimer = 0;

// While the user moves the camera, the cached paths are only shifted and
// stretched. They are redrawn sharp once it rests.
function cameraTouched() {
  camera.touched = performance.now();
  clearTimeout(settleTimer);
  settleTimer = setTimeout(requestRender, 180);
  requestRender();
}

function fitCamera() {
  Object.assign(camera, { zoom: 1, dx: 0, dy: 0, touched: -1e9 });
  if (window.AwView3D) AwView3D.reset();
  setFollow(false);
  for (const map of maps) map.dirty = true;
  requestRender();
}

function setFollow(on) {
  follow = on;
  $("followBtn").setAttribute("aria-pressed", on);
  requestRender();
}

// Centres the selected drone, in the first run that shows it now.
function followDrone() {
  if (!follow || selectedId === null || !maps.length || !maps[0].fit) return;
  for (const l of layers) {
    const i = l.run.ids.indexOf(selectedId);
    if (i < 0) continue;
    const slot = l.frame * l.run.ids.length + i;
    if (l.run.status[slot] === ABSENT) continue;
    const world = maps[0].fit.world;
    camera.dx = l.run.data[slot * FIELDS] - world.width / 2;
    camera.dy = l.run.data[slot * FIELDS + 1] - world.height / 2;
    return;
  }
}

function gridStep(scale) {
  const target = 55 / scale;   // at least about 55 px between lines
  const base = Math.pow(10, Math.floor(Math.log10(target)));
  return [1, 2, 5, 10].map(m => m * base).find(s => s >= target) || 10 * base;
}

// Bounding box of every drone's path per CHUNK frames: [minx, miny, maxx, maxy].
// A chunk includes the first frame of the next one, so no segment falls between.
function chunkBoxes(r) {
  if (r.boxes) return r.boxes;
  const n = r.ids.length, chunks = Math.floor((r.count - 1) / CHUNK) + 1;
  const boxes = new Float32Array(chunks * n * 4);
  for (let c = 0; c < chunks; c++) {
    const last = Math.min(r.count - 1, (c + 1) * CHUNK);
    for (let i = 0; i < n; i++) {
      let x1 = Infinity, y1 = Infinity, x2 = -Infinity, y2 = -Infinity;
      for (let f = c * CHUNK; f <= last; f++) {
        const slot = f * n + i;
        if (r.status[slot] === ABSENT) continue;
        const x = r.data[slot * FIELDS], y = r.data[slot * FIELDS + 1];
        if (x < x1) x1 = x;
        if (x > x2) x2 = x;
        if (y < y1) y1 = y;
        if (y > y2) y2 = y;
      }
      boxes.set([x1, y1, x2, y2], (c * n + i) * 4);
    }
  }
  return r.boxes = boxes;
}

// Adds one drone's path over frames [from, to] to the current canvas path.
// Parts outside the view and points closer than 0.7 px to the last are skipped.
function tracePath(ctx, i, from, to) {
  const n = run.ids.length, d = run.data, boxes = chunkBoxes(run);
  const s = view.scale, x0 = view.x(0), y0 = view.y(0);
  const minX = (-4 - x0) / s, maxX = (view.w + 4 - x0) / s;
  const minY = (y0 - view.h - 4) / s, maxY = (y0 + 4) / s;
  let pen = false, lx = 0, ly = 0;
  for (let f = from; f <= to; f++) {
    if (f === from || f % CHUNK === 0) {
      const c = Math.floor(f / CHUNK), b = (c * n + i) * 4;
      if (boxes[b] > maxX || boxes[b + 2] < minX || boxes[b + 1] > maxY || boxes[b + 3] < minY) {
        f = (c + 1) * CHUNK - 1;
        pen = false;
        continue;
      }
    }
    const slot = f * n + i;
    if (run.status[slot] === ABSENT) { pen = false; continue; }
    const x = x0 + d[slot * FIELDS] * s, y = y0 - d[slot * FIELDS + 1] * s;
    if (!pen) {
      ctx.moveTo(x, y);
      pen = true;
    } else if (f === to || (f + 1) % CHUNK === 0 || Math.abs(x - lx) + Math.abs(y - ly) >= 0.7) {
      ctx.lineTo(x, y);
    } else {
      continue;
    }
    lx = x;
    ly = y;
  }
}

// Everything under the paths: ground colour, grid, zones and obstacles. Drawn
// every frame, so the axis labels stay at the map edge when zoomed in.
function drawBackground(ctx, map) {
  ctx.fillStyle = theme["--bg"];
  ctx.fillRect(0, 0, view.w, view.h);
  const world = view.world;
  const left = view.x(0), right = view.x(world.width), top = view.y(world.height), bottom = view.y(0);

  const step = gridStep(view.scale);
  const digits = Math.max(0, -Math.floor(Math.log10(step)));
  // The grid lines that are inside both the world and the canvas.
  const lines = (size, low, high) => {
    const out = [];
    const last = Math.min(size, high) + 1e-9;
    for (let k = Math.max(0, Math.ceil(low / step - 1e-9)); k * step <= last; k++) out.push(k * step);
    return out;
  };
  ctx.lineWidth = 1;
  ctx.font = FONT;
  ctx.strokeStyle = theme["--line"];
  ctx.fillStyle = theme["--muted"];
  ctx.beginPath();
  ctx.textAlign = "center";
  ctx.textBaseline = "top";
  const labelY = Math.min(bottom + 6, view.h - 16);
  lines(world.width, -left / view.scale, (view.w - left) / view.scale).forEach(v => {
    const x = view.x(v);
    ctx.moveTo(x, top);
    ctx.lineTo(x, bottom);
    if (x > 40) ctx.fillText(v.toFixed(digits) + (v ? "" : " m"), x, labelY);    // not over the y labels
  });
  ctx.textAlign = "right";
  ctx.textBaseline = "middle";
  const labelX = Math.max(left - 6, 30);
  for (const v of lines(world.height, (bottom - view.h) / view.scale, bottom / view.scale)) {
    const y = view.y(v);
    ctx.moveTo(left, y);
    ctx.lineTo(right, y);
    if (y < view.h - 18) ctx.fillText(v.toFixed(digits), labelX, y);
  }
  ctx.stroke();
  ctx.strokeStyle = theme["--line-strong"];
  ctx.strokeRect(left, top, right - left, bottom - top);

  if (layerOn("wind")) drawWindZones(ctx);

  if (layerOn("obstacles")) {
    ctx.fillStyle = theme["--raise"];
    ctx.strokeStyle = theme["--line-strong"];
    ctx.lineWidth = 1;
    for (const points of run.obstacles) {
      tracePolygon(ctx, points);
      ctx.fill();
      ctx.stroke();
    }
  }

  // An imported world seen from above: every column with anything solid in it.
  if (layerOn("world") && run.footprint) {
    ctx.fillStyle = theme["--raise"];
    ctx.strokeStyle = theme["--line-strong"];
    ctx.lineWidth = 1;
    for (const [x, y, w, h] of run.footprint) {
      const px = view.x(x), py = view.y(y + h), pw = w * view.scale, ph = h * view.scale;
      if (px > view.w || py > view.h || px + pw < 0 || py + ph < 0) continue;
      ctx.fillRect(px, py, pw + 0.5, ph + 0.5);
    }
  }

  // After the imported-world footprint, so a protected zone over solid terrain
  // (e.g. a barn) is not painted over and stays visible on the 2D map.
  if (layerOn("zones")) drawProtectedZones(ctx);

  if (layerOn("jamming")) drawJamZones(ctx);
  if (layerOn("coverage")) drawCoverage(ctx);
  if (layerOn("ground")) drawGround(ctx);

  // A second run on this map: show where its obstacles differ.
  if (!layerOn("obstacles")) return;
  for (const layer of map.layers.slice(1)) {
    ctx.strokeStyle = theme["--s2"];
    ctx.lineWidth = 1.5;
    ctx.setLineDash([4, 4]);
    const base = new Set(map.layers[0].run.obstacles.map(p => JSON.stringify(p)));
    for (const points of layer.run.obstacles) {
      if (base.has(JSON.stringify(points))) continue;
      tracePolygon(ctx, points);
      ctx.stroke();
    }
    ctx.setLineDash([]);
  }
}

// Redraws the cached paths for the camera as it is now.
function buildCache(map) {
  const margin = cameraMoved() || follow ? PAN_MARGIN : 0;
  const cached = currentView(map, margin), here = currentView(map);
  const width = Math.max(1, Math.round(cached.w * cached.dpr)), height = Math.max(1, Math.round(cached.h * cached.dpr));
  for (const c of [map.paths, ...map.layers.map(l => l.trailLayer)]) {
    c.width = width;
    c.height = height;
  }
  map.cache = { view: cached, here, margin };

  // Faint full path of every drone.
  const ctx = map.paths.getContext("2d");
  ctx.setTransform(cached.dpr, 0, 0, cached.dpr, 0, 0);
  ctx.globalAlpha = layerOn("eachColor") ? 0.22 : 0.4;
  ctx.lineWidth = 1.5;
  ctx.lineJoin = "round";
  for (const layer of map.layers) {
    use(layer);
    view = cached;
    ctx.setLineDash(L.dashed ? [6, 5] : []);
    for (let i = 0; i < run.ids.length; i++) {
      ctx.strokeStyle = trailColor(i);
      ctx.beginPath();
      tracePath(ctx, i, 0, run.count - 1);
      ctx.stroke();
    }
    resetTrails(layer);
  }
}

// Where the cached canvases go for the view v: {x, y, w, h} in device px.
function cachePlace(map, v) {
  const { view: c, here, margin } = map.cache;
  const k = v.scale / here.scale, same = Math.abs(k - 1) < 1e-9;
  let x = (v.x(0) - here.x(0) * k - margin * k) * v.dpr;
  let y = (v.y(0) - here.y(0) * k - margin * k) * v.dpr;
  if (same) { x = Math.round(x); y = Math.round(y); }
  return { x, y, w: map.paths.width * k, h: map.paths.height * k, same };
}

function tracePolygon(ctx, points) {
  ctx.beginPath();
  for (const [x, y] of points) ctx.lineTo(view.x(x), view.y(y));
  ctx.closePath();
}

// Arrow of a fixed length centred on (x, y), pointing along the world vector.
function drawArrow(ctx, x, y, vx, vy, length) {
  const a = Math.atan2(-vy, vx), dx = Math.cos(a) * length / 2, dy = Math.sin(a) * length / 2;
  ctx.beginPath();
  ctx.moveTo(x - dx, y - dy);
  ctx.lineTo(x + dx, y + dy);
  for (const side of [-0.5, 0.5]) {
    ctx.moveTo(x + dx, y + dy);
    ctx.lineTo(x + dx - 8 * Math.cos(a + side), y + dy - 8 * Math.sin(a + side));
  }
  ctx.stroke();
}

const speedText = v => Math.hypot(v[0], v[1]).toFixed(1) + " m/s";

function drawWindZones(ctx) {
  ctx.textAlign = "center";
  ctx.textBaseline = "top";
  for (const { points, zone } of run.windZones) {
    tracePolygon(ctx, points);
    ctx.fillStyle = ctx.strokeStyle = theme["--accent"];
    ctx.globalAlpha = 0.07;
    ctx.fill();
    ctx.globalAlpha = 0.45;
    ctx.lineWidth = 1;
    ctx.stroke();
    ctx.globalAlpha = 0.65;
    const x = view.x(points.reduce((sum, p) => sum + p[0], 0) / points.length);
    const y = view.y(points.reduce((sum, p) => sum + p[1], 0) / points.length);
    ctx.lineWidth = 2;
    if (zone.wind[0] || zone.wind[1]) drawArrow(ctx, x, y, zone.wind[0], zone.wind[1], 30);
    ctx.globalAlpha = 1;
    ctx.fillStyle = theme["--muted"];
    ctx.fillText("Wind " + speedText(zone.wind), x, y + 19);
  }
}

// Protected zones (P4a): a soft green fill, labelled at the centre.
function drawProtectedZones(ctx) {
  ctx.textAlign = "center";
  ctx.textBaseline = "top";
  for (const { points, zone } of run.protectedZones) {
    tracePolygon(ctx, points);
    ctx.fillStyle = ctx.strokeStyle = theme["--goal"];
    ctx.globalAlpha = 0.08;
    ctx.fill();
    ctx.globalAlpha = 0.6;
    ctx.lineWidth = 1.5;
    ctx.stroke();
    ctx.globalAlpha = 1;
    const x = view.x(points.reduce((s, p) => s + p[0], 0) / points.length);
    const y = view.y(points.reduce((s, p) => s + p[1], 0) / points.length);
    ctx.fillStyle = theme["--muted"];
    ctx.fillText("Zone " + zone.id, x, y + 6);
  }
}

// Ground sensors (P4b): each post, its range ring, and a field-of-view wedge.
function drawSensors(ctx) {
  ctx.save();
  ctx.textAlign = "center";
  ctx.textBaseline = "bottom";
  for (const s of run.sensors) {
    const px = view.x(s.x), py = view.y(s.y);
    const r = (s.range > 0 ? s.range : 50) * view.scale;
    const bearing = Number.isFinite(s.bearing) ? s.bearing : 0;
    const azHalf = s.fov && Number.isFinite(s.fov.az) ? s.fov.az : Math.PI;
    ctx.strokeStyle = ctx.fillStyle = theme["--accent"];
    ctx.beginPath();
    if (azHalf >= Math.PI - 1e-3) {
      ctx.arc(px, py, r, 0, 2 * Math.PI);
    } else {
      // Screen y points down, so a world angle t draws at screen angle -t.
      ctx.moveTo(px, py);
      ctx.arc(px, py, r, -(bearing + azHalf), -(bearing - azHalf));
      ctx.closePath();
    }
    ctx.globalAlpha = 0.09;
    ctx.fill();
    ctx.globalAlpha = 0.5;
    ctx.lineWidth = 1;
    ctx.stroke();
    ctx.globalAlpha = 1;
    ctx.fillRect(px - 3, py - 3, 6, 6);
    ctx.fillStyle = theme["--muted"];
    ctx.fillText(String(s.id != null ? s.id : (s.type || "sensor")), px, py - 6);
  }
  ctx.restore();
}

// Detections at the current frame (P4b): a ray from the sensor to the reported
// point. Real detections in the accent colour, false alarms faint.
function drawDetections(ctx) {
  const list = (run.detections && run.detections[frame]) || [];
  const byId = new Map(run.sensors.map(s => [s.id, s]));
  ctx.save();
  ctx.lineWidth = 1;
  for (const d of list) {
    const s = byId.get(d.sensor);
    if (!s || !Number.isFinite(d.bearing) || !Number.isFinite(d.range)) continue;
    const px = view.x(s.x + d.range * Math.cos(d.bearing));
    const py = view.y(s.y + d.range * Math.sin(d.bearing));
    ctx.strokeStyle = ctx.fillStyle = d.false ? theme["--muted"] : theme["--accent"];
    ctx.globalAlpha = d.false ? 0.4 : 0.85;
    ctx.beginPath();
    ctx.moveTo(view.x(s.x), view.y(s.y));
    ctx.lineTo(px, py);
    ctx.stroke();
    ctx.beginPath();
    ctx.arc(px, py, 2.5, 0, 2 * Math.PI);
    ctx.fill();
  }
  ctx.restore();
}

// Confirmed tracks at the current frame (P4c): a diamond with the track id,
// highlighted when a responder is engaging it.
function drawTracks(ctx) {
  const list = (run.tracks && run.tracks[frame]) || [];
  ctx.save();
  ctx.textAlign = "left";
  ctx.textBaseline = "middle";
  ctx.lineWidth = 1.5;
  for (const t of list) {
    if (!Number.isFinite(t.x) || !Number.isFinite(t.y)) continue;
    const px = view.x(t.x), py = view.y(t.y);
    ctx.strokeStyle = ctx.fillStyle = t.engaged ? theme["--crash"] : theme["--text"];
    ctx.globalAlpha = 0.9;
    ctx.beginPath();
    ctx.moveTo(px, py - 5);
    ctx.lineTo(px + 5, py);
    ctx.lineTo(px, py + 5);
    ctx.lineTo(px - 5, py);
    ctx.closePath();
    ctx.stroke();
    ctx.globalAlpha = 1;
    ctx.fillText("T" + t.id, px + 7, py);
  }
  ctx.restore();
}

// Hatched, labelled at the top left corner.
function drawJamZones(ctx) {
  ctx.textAlign = "left";
  ctx.textBaseline = "top";
  for (const { points, zone } of run.jamZones) {
    const xs = points.map(p => view.x(p[0])), ys = points.map(p => view.y(p[1]));
    const left = Math.min(...xs), top = Math.min(...ys);
    const width = Math.max(...xs) - left, height = Math.max(...ys) - top;
    ctx.save();
    tracePolygon(ctx, points);
    ctx.clip();
    ctx.strokeStyle = theme["--crash"];
    ctx.globalAlpha = 0.25;
    ctx.lineWidth = 1;
    ctx.beginPath();
    // Lines x + y = const, only over the part on the canvas (zoomed zones are huge).
    const x1 = Math.max(left, 0), x2 = Math.min(left + width, view.w);
    const y1 = Math.max(top, 0), y2 = Math.min(top + height, view.h);
    const base = left + top;
    for (let c = base + 9 * Math.ceil((x1 + y1 - base) / 9); x1 < x2 && y1 < y2 && c < x2 + y2; c += 9) {
      ctx.moveTo(c - y1, y1);
      ctx.lineTo(c - y2, y2);
    }
    ctx.stroke();
    ctx.restore();
    tracePolygon(ctx, points);
    ctx.strokeStyle = ctx.fillStyle = theme["--crash"];
    ctx.lineWidth = 1;
    ctx.globalAlpha = 0.6;
    ctx.stroke();
    ctx.globalAlpha = 1;
    ctx.fillText("Jamming" + (Number.isFinite(zone.loss) ? " " + Math.round(zone.loss * 100) + "% loss" : ""), left + 4, top + 3);
  }
}

function drawCoverage(ctx) {
  const a = run.coverage;
  if (!a) return;
  const x = view.x(a.x), y = view.y(a.y + a.h), w = a.w * view.scale, h = a.h * view.scale;
  ctx.strokeStyle = ctx.fillStyle = theme["--muted"];
  ctx.lineWidth = 1.5;
  ctx.setLineDash([10, 5]);
  ctx.strokeRect(x, y, w, h);
  ctx.setLineDash([]);
  ctx.textAlign = "right";
  ctx.textBaseline = "bottom";
  ctx.fillText("Coverage area", x + w - 4, y + h - 3);
}

// Range circle (clipped to the world) and an antenna at the station.
function drawGround(ctx) {
  const g = run.ground;
  if (!g) return;
  const x = view.x(g.x), y = view.y(g.y), world = view.world;
  ctx.save();
  ctx.beginPath();
  ctx.rect(view.x(0), view.y(world.height), world.width * view.scale, world.height * view.scale);
  ctx.clip();
  circle(ctx, x, y, g.range * view.scale);
  ctx.strokeStyle = ctx.fillStyle = theme["--accent"];
  ctx.globalAlpha = 0.05;
  ctx.fill();
  ctx.globalAlpha = 0.8;
  ctx.lineWidth = 1.5;
  ctx.setLineDash([6, 5]);
  ctx.stroke();
  ctx.restore();
  ctx.strokeStyle = theme["--accent"];
  ctx.lineWidth = 2;
  ctx.beginPath();
  ctx.moveTo(x - 6, y + 8);
  ctx.lineTo(x, y - 6);
  ctx.lineTo(x + 6, y + 8);
  ctx.closePath();
  ctx.stroke();
  for (const r of [5, 9]) {
    for (const mid of [0, Math.PI]) {
      ctx.beginPath();
      ctx.arc(x, y - 6, r, mid - 0.8, mid + 0.8);
      ctx.stroke();
    }
  }
}

// Steady wind in the top right corner of the map.
function drawWindArrow(ctx) {
  if (!run.wind) return;
  const x = view.w - 48, y = 72;          // under the Fit and Follow buttons
  ctx.fillStyle = theme["--bg"];
  ctx.globalAlpha = 0.85;
  ctx.fillRect(x - 40, y - 32, 80, 68);
  ctx.globalAlpha = 1;
  ctx.strokeStyle = theme["--accent"];
  ctx.lineWidth = 2;
  drawArrow(ctx, x, y - 6, run.wind[0], run.wind[1], 36);
  ctx.fillStyle = theme["--text"];
  ctx.textAlign = "center";
  ctx.textBaseline = "top";
  ctx.fillText("Wind " + speedText(run.wind), x, y + 19);
}

// Beam k of "count": [angle from the heading, elevation]. Row by row, then the
// beam down and the one up. 2D runs have one flat row.
function beamDirection(spec, k, count) {
  const extra = (spec.down ? 1 : 0) + (spec.up ? 1 : 0);
  const across = Math.max(1, Math.round((count - extra) / spec.rows.length));
  const flat = across * spec.rows.length;
  if (k >= flat) return [0, spec.down && k === flat ? -Math.PI / 2 : Math.PI / 2];
  return [-spec.fov / 2 + (k % across + 0.5) * spec.fov / across, spec.rows[Math.floor(k / across)]];
}

// The range beams of the selected drone now, if they are to be shown. As with
// observations, the reading for the current state is in the next frame.
function selectedBeams() {
  if (!layerOn("ranges") || selected < 0) return [];
  const slot = frame * run.ids.length + selected;
  if (run.status[slot] !== 0) return [];
  const row = run.ranges && run.ranges[Math.min(frame + 1, run.count - 1)];
  let beams = row && row[selected];
  if (!beams && run.bb) {      // not in the frames: the black box may have them
    const step = sawStep(run, selectedId, run.t[frame]);
    beams = step && step.ranges;
  }
  if (!beams) return [];
  const spec = run.rangeSpec[selected], heading = run.data[slot * FIELDS + 4];
  return Array.from(beams, (distance, k) => {
    const dead = Number.isNaN(distance), length = dead ? spec.max : distance;
    const [turn, elevation] = beamDirection(spec, k, beams.length);
    // hit: something was in the way.
    return { angle: heading + turn, elevation, length, dead, hit: !dead && length < spec.max - 1e-3 };
  });
}

// From above: each beam's length along the ground.
function drawRanges(ctx) {
  const beams = selectedBeams();
  if (!beams.length) return;
  const o = (frame * run.ids.length + selected) * FIELDS, x = run.data[o], y = run.data[o + 1];
  ctx.strokeStyle = ctx.fillStyle = theme["--accent"];
  ctx.lineWidth = 1;
  for (const { angle, elevation, length, dead, hit } of beams) {
    const along = Math.cos(elevation);
    const ex = view.x(x + Math.cos(angle) * along * length), ey = view.y(y + Math.sin(angle) * along * length);
    ctx.globalAlpha = dead ? 0.35 : 0.7;
    ctx.setLineDash(dead ? [2, 5] : []);
    ctx.beginPath();
    ctx.moveTo(view.x(x), view.y(y));
    ctx.lineTo(ex, ey);
    ctx.stroke();
    if (hit && along > 0.01) {      // not straight down or up
      circle(ctx, ex, ey, 2.5);
      ctx.fill();
    }
  }
  ctx.setLineDash([]);
  ctx.globalAlpha = 1;
}

function drawBattery(ctx, level, x, y, r) {
  if (!Number.isFinite(level)) return;
  const w = Math.max(14, r * 2), left = x - w / 2, top = y + r + 3;
  ctx.fillStyle = theme["--bg"];
  ctx.fillRect(left - 1, top - 1, w + 2, 5);
  ctx.strokeStyle = theme["--line-strong"];
  ctx.lineWidth = 1;
  ctx.strokeRect(left - 1, top - 1, w + 2, 5);
  ctx.fillStyle = theme[level > 0.5 ? "--muted" : level > 0.2 ? "--fault" : "--crash"];
  ctx.fillRect(left, top, w * Math.max(0, Math.min(1, level)), 3);
}

function resetTrails(layer) {
  layer.trailFrame = -1;
  layer.trailSaves = [];       // copies of the trail layer, so going back is cheap
}

// Draws only the new part when time moves forward. Going back starts from the
// nearest saved copy at or before the frame.
function updateTrails() {
  const ctx = L.trailLayer.getContext("2d");
  const gap = Math.max(100, Math.ceil(run.count / 10));
  if (frame < L.trailFrame || L.trailFrame < 0) {
    ctx.setTransform(1, 0, 0, 1, 0, 0);
    ctx.clearRect(0, 0, L.trailLayer.width, L.trailLayer.height);
    L.trailFrame = -1;
    for (let k = Math.floor(frame / gap); k > 0; k--) {
      if (!L.trailSaves[k]) continue;
      ctx.drawImage(L.trailSaves[k], 0, 0);
      L.trailFrame = k * gap;
      break;
    }
  }
  while (L.trailFrame < frame) {
    const k = Math.floor(Math.max(0, L.trailFrame) / gap) + 1;
    const to = Math.min(frame, k * gap);
    drawTrails(ctx, to);
    if (to === k * gap && !L.trailSaves[k]) {
      const copy = document.createElement("canvas");
      copy.width = L.trailLayer.width;
      copy.height = L.trailLayer.height;
      copy.getContext("2d").drawImage(L.trailLayer, 0, 0);
      L.trailSaves[k] = copy;
    }
  }
}

// Distance flown up to each frame, to keep dashes steady while drawing in parts.
function flown(r) {
  if (r.cum) return r.cum;
  const n = r.ids.length, cum = new Float32Array(r.count * n);
  for (let f = 1; f < r.count; f++) {
    for (let i = 0; i < n; i++) {
      const s = f * n + i, p = s - n;
      const step = r.status[s] === ABSENT || r.status[p] === ABSENT ? 0 :
        Math.hypot(r.data[s * FIELDS] - r.data[p * FIELDS], r.data[s * FIELDS + 1] - r.data[p * FIELDS + 1]);
      cum[s] = cum[p] + step;
    }
  }
  return r.cum = cum;
}

// Extends the trails from L.trailFrame to frame "to".
function drawTrails(ctx, to) {
  ctx.setTransform(view.dpr, 0, 0, view.dpr, 0, 0);
  const from = Math.max(0, L.trailFrame), n = run.ids.length;
  const showObs = run.obs && layerOn("obs") && !L.dashed;
  const showTrails = layerOn("trails");
  ctx.lineWidth = 2;
  ctx.lineJoin = "round";
  ctx.lineCap = L.dashed ? "butt" : "round";
  ctx.setLineDash(L.dashed ? [6, 5] : []);
  for (let i = 0; i < n; i++) {
    if (showTrails) {
      ctx.strokeStyle = trailColor(i);
      if (L.dashed) ctx.lineDashOffset = flown(run)[from * n + i] * view.scale;
      ctx.beginPath();
      tracePath(ctx, i, from, to);
      ctx.stroke();
    }
    if (!showObs) continue;
    ctx.fillStyle = droneColor(i);
    ctx.globalAlpha = 0.55;
    for (let f = L.trailFrame + 1; f <= to; f++) {
      const o = (f * n + i) * 2;
      if (!Number.isNaN(run.obs[o])) ctx.fillRect(view.x(run.obs[o]) - 1, view.y(run.obs[o + 1]) - 1, 2, 2);
    }
    ctx.globalAlpha = 1;
  }
  L.trailFrame = to;
}

function circle(ctx, x, y, r) {
  ctx.beginPath();
  ctx.arc(x, y, r, 0, 2 * Math.PI);
}

// The selected drone's path, over the others. Drawn each frame, so selecting
// does not rebuild the cached paths.
function drawSelectedTrail(ctx) {
  if (selected < 0 || !layerOn("trails")) return;
  ctx.strokeStyle = theme["--text"];
  ctx.lineJoin = "round";
  ctx.lineCap = L.dashed ? "butt" : "round";
  ctx.setLineDash(L.dashed ? [6, 5] : []);
  for (const [to, alpha, width] of [[run.count - 1, 0.25, 1.5], [frame, 1, 2]]) {
    ctx.globalAlpha = alpha;
    ctx.lineWidth = width;
    ctx.beginPath();
    tracePath(ctx, selected, 0, to);
    ctx.stroke();
  }
  ctx.setLineDash([]);
  ctx.lineCap = "butt";
}

function waypointColor(w, reached) {
  const i = run.ids.indexOf(w.drone);
  return reached ? theme["--goal"] : i >= 0 && i === selected ? theme["--text"]
    : i >= 0 && layerOn("eachColor") ? run.colors[i] : theme["--muted"];
}

function drawWaypoints(ctx) {
  const now = run.t[frame] + 1e-9;
  ctx.textAlign = "center";
  ctx.textBaseline = "middle";
  for (const w of run.waypoints) {
    const reached = w.reachedAt <= now;
    const color = waypointColor(w, reached);
    const x = view.x(w.x), y = view.y(w.y), r = Math.max(4, w.radius * view.scale);
    circle(ctx, x, y, r);
    ctx.fillStyle = color;
    ctx.globalAlpha = reached ? 0.2 : 0.05;
    ctx.fill();
    ctx.globalAlpha = 1;
    ctx.strokeStyle = color;
    ctx.lineWidth = reached ? 2.5 : 1.5;
    ctx.setLineDash(reached ? [] : [5, 4]);
    ctx.stroke();
    ctx.setLineDash([]);
    if (reached) {
      // Check mark above the circle.
      ctx.strokeStyle = theme["--goal"];
      ctx.lineWidth = 2.5;
      ctx.beginPath();
      ctx.moveTo(x - 5, y - r - 8);
      ctx.lineTo(x - 1, y - r - 4);
      ctx.lineTo(x + 6, y - r - 12);
      ctx.stroke();
    }
    if (r >= 8) {
      ctx.fillStyle = theme["--text"];
      ctx.fillText(String(w.order + 1), x, y);
    }
  }
}

// Where each colliding drone was, in time order.
function collisionPoints(r) {
  const n = r.ids.length, points = [];
  for (const e of r.events) {
    if (e.type !== "collision") continue;
    const i = r.ids.indexOf(e.drone);
    if (i < 0) continue;
    const slot = indexAtOrAfter(r.t, e.t) * n + i;
    if (r.status[slot] === ABSENT) continue;
    points.push({ t: e.t, x: r.data[slot * FIELDS], y: r.data[slot * FIELDS + 1], z: r.z ? r.z[slot] : 0 });
  }
  return points;
}

// One X per collision that has happened by now, all in one path.
function drawCollisions(ctx) {
  const now = run.t[frame] + 1e-9, c = 4;
  ctx.strokeStyle = theme["--crash"];
  ctx.lineWidth = 2;
  ctx.setLineDash(L.dashed ? [2, 2] : []);
  ctx.beginPath();
  for (const p of run.hits) {
    if (p.t > now) break;
    const x = view.x(p.x), y = view.y(p.y);
    ctx.moveTo(x - c, y - c);
    ctx.lineTo(x + c, y + c);
    ctx.moveTo(x - c, y + c);
    ctx.lineTo(x + c, y - c);
  }
  ctx.stroke();
  ctx.setLineDash([]);
}

// Places drone labels so they stay readable: a label goes to one of the four
// corners of its drone where it covers no other label and no other drone, and is
// left out if there is none. Zooming in makes room. A forced one is always drawn.
function makeLabeller(ctx) {
  const CELL = 40, HIGH = 12, GAP = 8, taken = new Map();
  const cells = ([left, top, right, bottom], visit) => {
    for (let x = Math.floor(left / CELL); x <= Math.floor(right / CELL); x++) {
      for (let y = Math.floor(top / CELL); y <= Math.floor(bottom / CELL); y++) {
        if (visit(x + "," + y)) return true;
      }
    }
    return false;
  };
  const free = box => !cells(box, key => (taken.get(key) || []).some(other =>
    box[0] < other[2] && box[2] > other[0] && box[1] < other[3] && box[3] > other[1]));
  const take = box => cells(box, key => { (taken.get(key) || taken.set(key, []).get(key)).push(box); });
  return {
    // A drone's mark: labels of other drones stay off it.
    mark(x, y, r) { take([x - r, y - r, x + r, y + r]); },
    draw(text, x, y, r, color, halo, forced) {
      const wide = ctx.measureText(text).width;
      const spots = [[1, -1], [-1, -1], [1, 1], [-1, 1]].map(([h, v]) => {
        const left = h > 0 ? x + r + 4 : x - r - 4 - wide;
        const top = v < 0 ? y - r - 1 - HIGH : y + r + 1;
        return [left, top, left + wide, top + HIGH];
      });
      const box = spots.find(free) || (forced && spots[0]);
      if (!box) return;
      // Kept with a gap, so neighbouring numbers do not read as one.
      take([box[0] - GAP, box[1], box[2] + GAP, box[3]]);
      ctx.textAlign = "left";
      ctx.textBaseline = "bottom";
      ctx.lineJoin = "round";
      ctx.lineWidth = 3;
      ctx.strokeStyle = halo;
      ctx.strokeText(text, box[0], box[3]);
      ctx.fillStyle = color;
      ctx.fillText(text, box[0], box[3]);
    }
  };
}

// Drawn after all drones, so no mark covers a label. The selected one goes first.
function drawDroneIds(ctx, order) {
  const showIds = layerOn("ids"), marks = [];
  for (const layer of order) {
    use(layer);
    const n = run.ids.length;
    for (let i = 0; i < n; i++) {
      const slot = frame * n + i;
      if (run.status[slot] === ABSENT) continue;
      marks.push({ text: String(run.ids[i]), x: view.x(run.data[slot * FIELDS]),
        y: view.y(run.data[slot * FIELDS + 1]), r: Math.max(5, run.radius[i] * view.scale),
        first: i === selected, wanted: i === selected || (showIds && !L.dashed) });
    }
  }
  const labels = makeLabeller(ctx);
  for (const m of marks) labels.mark(m.x, m.y, m.r);
  marks.sort((a, b) => b.first - a.first);
  for (const m of marks) {
    if (m.wanted) labels.draw(m.text, m.x, m.y, m.r, theme["--text"], theme["--bg"], m.first);
  }
}

// Shape and colour per state: a dot, a square when landed, a cross when crashed
// or lost, and an outer ring while a fault is active. Run B of an overlay is dashed.
// A top-down quadcopter silhouette as one fillable path: octagon body, four X
// arms with motor hubs and two-blade props. Scaled to ~s px, turned to heading.
function droneIcon(ctx, x, y, s, heading) {
  ctx.save();
  ctx.translate(x, y);
  ctx.rotate(-heading);
  ctx.beginPath();
  for (let k = 0; k < 8; k++) {                 // body octagon
    const a = (k + 0.5) / 8 * 2 * Math.PI, rr = 0.4 * s;
    const px = Math.cos(a) * rr, py = Math.sin(a) * rr;
    k ? ctx.lineTo(px, py) : ctx.moveTo(px, py);
  }
  ctx.closePath();
  for (const a of [Math.PI / 4, 3 * Math.PI / 4, 5 * Math.PI / 4, 7 * Math.PI / 4]) {
    const hx = Math.cos(a) * 0.84 * s, hy = Math.sin(a) * 0.84 * s;
    const w = 0.09 * s, nx = Math.cos(a + Math.PI / 2) * w, ny = Math.sin(a + Math.PI / 2) * w;
    const sx = Math.cos(a) * 0.22 * s, sy = Math.sin(a) * 0.22 * s;
    ctx.moveTo(sx + nx, sy + ny);               // arm as a thin quad
    ctx.lineTo(hx + nx, hy + ny);
    ctx.lineTo(hx - nx, hy - ny);
    ctx.lineTo(sx - nx, sy - ny);
    ctx.closePath();
    ctx.moveTo(hx + 0.16 * s, hy);              // motor hub
    ctx.arc(hx, hy, 0.16 * s, 0, 2 * Math.PI);
    ctx.ellipse(hx, hy, 0.42 * s, 0.12 * s, a - 0.55, 0, 2 * Math.PI);   // two-blade prop
    ctx.ellipse(hx, hy, 0.42 * s, 0.12 * s, a + 0.55, 0, 2 * Math.PI);
  }
  ctx.fill();
  ctx.restore();
}

function drawDrones(ctx) {
  const n = run.ids.length, showObs = run.obs && layerOn("obs");
  const now = run.t[frame] + 1e-9;
  const faulted = new Set(run.faults.filter(f => faultActive(f, now)).map(f => f.i));
  for (let k = 0; k < n; k++) {
    const i = (selected + 1 + k) % n;      // selected drone last, on top
    const slot = frame * n + i, st = run.status[slot];
    if (st === ABSENT) continue;
    const o = slot * FIELDS, d = run.data, state = droneState(run, i, frame);
    const x = view.x(d[o]), y = view.y(d[o + 1]), heading = d[o + 4];
    const r = Math.max(5, run.radius[i] * view.scale);
    const line = run.turn[i] ? Math.max(r * 4, 26) : Math.max(r * 2, 13);
    const lost = state.shape === "cross", fault = !lost && faulted.has(i);
    const color = lost ? theme["--crash"] : fault ? theme["--fault"] : st > 2 ? theme["--muted"] : droneColor(i);

    ctx.fillStyle = ctx.strokeStyle = color;
    ctx.lineWidth = 2;
    ctx.setLineDash(L.dashed ? [3, 2] : []);
    if (lost) {
      ctx.lineWidth = 2.5;
      drawCross(ctx, x, y, Math.max(4, r * 0.8));
    } else if (st === 2) {
      const half = r * 0.85;
      if (L.dashed) ctx.strokeRect(x - half, y - half, 2 * half, 2 * half);
      else ctx.fillRect(x - half, y - half, 2 * half, 2 * half);
    } else {
      if (st === 0 && !L.dashed) droneIcon(ctx, x, y, Math.max(7, r * 1.25), heading);
      else { circle(ctx, x, y, L.dashed ? r + 1 : r); if (L.dashed) ctx.stroke(); else ctx.fill(); }
      if (st === 0) {
        if (!L.dashed) ctx.strokeStyle = theme["--text"];
        ctx.beginPath();
        ctx.moveTo(x, y);
        ctx.lineTo(x + Math.cos(heading) * line, y - Math.sin(heading) * line);
        ctx.stroke();
        ctx.strokeStyle = color;
      }
    }
    if (fault) {
      circle(ctx, x, y, r + 3);
      ctx.strokeStyle = theme["--fault"];
      ctx.lineWidth = 1.5;
      ctx.stroke();
    }
    ctx.setLineDash([]);

    if (run.showBattery && st !== 1 && !L.dashed) drawBattery(ctx, run.battery[slot], x, y, r);

    if (showObs) {
      const p = observedNow(i);
      if (p) {
        circle(ctx, view.x(p[0]), view.y(p[1]), 3);
        ctx.strokeStyle = droneColor(i);
        ctx.lineWidth = 1.5;
        ctx.stroke();
      }
    }
    if (i === selected && n > 1) {
      circle(ctx, x, y, r + 7);
      ctx.strokeStyle = theme["--text"];
      ctx.lineWidth = 1.5;
      ctx.stroke();
    }
  }
}

// Neighbour sensor range (of all drones, faint, when none is selected) and
// radio range (of the selected one), from the scenario's drone type.
function drawSensorRanges(ctx) {
  const sensor = layerOn("neighbourRange"), radio = layerOn("radioRange");
  if (!sensor && !radio) return;
  const n = run.ids.length;
  const at = i => {
    const slot = frame * n + i;
    return run.status[slot] === 0 ? [view.x(run.data[slot * FIELDS]), view.y(run.data[slot * FIELDS + 1])] : null;
  };
  ctx.lineWidth = 1;
  if (sensor && selectedId === null) {
    ctx.strokeStyle = theme["--accent"];
    ctx.setLineDash([2, 4]);
    ctx.globalAlpha = n > 100 ? 0.15 : 0.35;
    ctx.beginPath();
    for (let i = 0; i < n; i++) {
      const p = run.neighbourRange[i] && at(i);
      if (!p) continue;
      const r = run.neighbourRange[i] * view.scale;
      ctx.moveTo(p[0] + r, p[1]);
      ctx.arc(p[0], p[1], r, 0, 2 * Math.PI);
    }
    ctx.stroke();
    ctx.setLineDash([]);
  }
  const p = selected >= 0 ? at(selected) : null;
  if (p) {
    const rings = [[sensor && run.neighbourRange[selected], [2, 4], "Sensor "],
      [radio && run.radioRange[selected], [9, 5], "Radio "]];
    ctx.strokeStyle = ctx.fillStyle = theme["--accent"];
    ctx.textAlign = "center";
    ctx.textBaseline = "bottom";
    for (const [range, dash, name] of rings) {
      if (!range) continue;
      ctx.globalAlpha = 0.9;
      ctx.lineWidth = 1.5;
      ctx.setLineDash(dash);
      circle(ctx, p[0], p[1], range * view.scale);
      ctx.stroke();
      ctx.setLineDash([]);
      ctx.fillText(name + range + " m", p[0], p[1] - range * view.scale - 2);
    }
  }
  ctx.globalAlpha = 1;
}

function renderMap(map) {
  const here = currentView(map);
  for (const layer of map.layers) layer.view = here;
  let place = map.dirty ? null : cachePlace(map, here);
  if (place) {
    const covered = place.x <= 0.5 && place.y <= 0.5 && place.x + place.w >= map.canvas.width - 0.5 &&
      place.y + place.h >= map.canvas.height - 0.5;
    if ((!place.same || !covered) && performance.now() - camera.touched >= 150) place = null;
  }
  if (!place) {
    buildCache(map);
    map.dirty = false;
    place = cachePlace(map, here);
  }
  const ctx = map.canvas.getContext("2d");
  use(map.layers[0]);
  ctx.setTransform(view.dpr, 0, 0, view.dpr, 0, 0);
  drawBackground(ctx, map);
  const blit = image => {
    ctx.setTransform(1, 0, 0, 1, 0, 0);
    ctx.drawImage(image, place.x, place.y, place.w, place.h);
  };
  if (layerOn("trails")) blit(map.paths);
  // The dashed run goes underneath, so the first one stays readable.
  const order = [...map.layers].reverse();
  for (const layer of order) {
    use(layer);
    view = map.cache.view;
    updateTrails();
    blit(layer.trailLayer);
  }
  use(map.layers[0]);
  ctx.setTransform(view.dpr, 0, 0, view.dpr, 0, 0);
  ctx.font = FONT;
  for (const layer of order) {
    use(layer);
    drawSelectedTrail(ctx);
  }
  use(map.layers[0]);
  ctx.globalAlpha = 1;
  if (layerOn("waypoints")) drawWaypoints(ctx);
  for (const layer of order) {
    use(layer);
    if (layerOn("baseline")) drawBaseline(ctx);
  }
  for (const layer of order) {
    use(layer);
    ctx.globalAlpha = 1;
    if (layerOn("collisions")) drawCollisions(ctx);
    drawRanges(ctx);
    drawSensorRanges(ctx);
    if (layerOn("sensors")) drawSensors(ctx);
    if (layerOn("detections")) drawDetections(ctx);
    drawDrones(ctx);
    drawSawTrue(ctx);
    if (layerOn("tracks")) drawTracks(ctx);
  }
  drawDroneIds(ctx, order);
  use(map.layers[0]);
  if (layerOn("wind")) drawWindArrow(ctx);
}

// What a 3D view draws now (view3d.js). Colours and states are decided here, so
// both views agree.
function scene3d(map) {
  const show = Object.fromEntries(LAYERS.map(([key]) => [key, layerOn(key)]));
  const parts = map.layers.map(layer => {
    use(layer);
    const n = run.ids.length, now = run.t[frame] + 1e-9;
    const faulted = new Set(run.faults.filter(f => faultActive(f, now)).map(f => f.i));
    const drones = run.ids.map((id, i) => {
      const slot = frame * n + i, st = run.status[slot];
      if (st === ABSENT) return null;
      const shape = droneState(run, i, frame).shape;
      const lost = shape === "cross", fault = !lost && faulted.has(i);
      const color = lost ? theme["--crash"] : fault ? theme["--fault"] : st > 2 ? theme["--muted"] : droneColor(i);
      let observed = null;
      const p = show.obs ? observedNow(i) : null;
      if (p) {
        const z = run.obsZ[slot + n];
        observed = [p[0], p[1], Number.isNaN(z) ? run.z[slot] : z];
      }
      return { shape, fault, color, own: droneColor(i), observed };
    });
    return {
      run, frame, selected, drones, time: now, dashed: L.dashed, beams: selectedBeams(),
      trailColors: run.ids.map((id, i) => trailColor(i)),
      waypoints: run.waypoints.map(w => ({ ...w, reached: w.reachedAt <= now,
        color: waypointColor(w, w.reachedAt <= now) }))
    };
  });
  use(map.layers[0]);
  return { theme, show, selectedId, follow, font: FONT, labeller: makeLabeller, layers: parts };
}

function render() {
  renderQueued = false;
  if (!layers.length || screenName !== "replay") return;
  if (maps.some(m => m.dirty)) readTheme();
  const now = timeline[pos];
  for (const l of layers) l.frame = indexAtOrBefore(l.run.t, now);
  updateFleet();
  followDrone();
  for (const map of maps) {
    if (!map.fit) continue;
    if (!map.view3d) {
      renderMap(map);
      continue;
    }
    map.view3d.render(scene3d(map));
    map.dirty = false;
  }
  if (faultKey !== selectedId) drawFaults();

  $("slider").value = pos;
  $("slider").style.setProperty("--played", timeline.length > 1 ? pos / (timeline.length - 1) : 0);
  $("timeLabel").textContent = now.toFixed(2) + " s / " + timeline[timeline.length - 1].toFixed(2) + " s";
  $("frameLabel").textContent = layers.map((l, k) => labelled(k, "frame " + (l.frame + 1) + " of " + l.run.count +
    (now > l.run.t[l.run.count - 1] + 1e-6 ? " (ended)" : ""))).join("   ");
  if (tabName === "drone") {
    updateDronePanel();
    updateBlackboxPanel();
    updateNotes();
    updateDroneEvents();
  }
  updateEventList();
  updateCharts();
  use(layers[0]);
}

function requestRender() {
  if (renderQueued) return;
  renderQueued = true;
  requestAnimationFrame(render);
}

// The drone under (mx, my) on this map, or null.
function droneAt(map, mx, my) {
  let best = null, bestDist = Infinity;
  for (const layer of map.layers) {
    use(layer);
    run.ids.forEach((id, i) => {
      const slot = frame * run.ids.length + i;
      if (run.status[slot] === ABSENT) return;
      const dist = Math.hypot(view.x(run.data[slot * FIELDS]) - mx, view.y(run.data[slot * FIELDS + 1]) - my);
      if (dist < bestDist && dist <= Math.max(12, run.radius[i] * view.scale + 4)) {
        best = id;
        bestDist = dist;
      }
    });
  }
  return best;
}

// Wheel zooms, dragging pans, a click selects (empty map: deselects).
for (const canvas of [$("map"), $("mapB")]) {
  let drag = null;
  const mapHere = () => maps.find(m => m.canvas === canvas && m.fit);
  const point = ev => {
    const box = canvas.getBoundingClientRect();
    return [ev.clientX - box.left, ev.clientY - box.top];
  };
  canvas.addEventListener("wheel", ev => {
    const map = mapHere();
    if (!map) return;
    ev.preventDefault();
    const unit = ev.deltaMode === 1 ? 33 : ev.deltaMode === 2 ? 400 : 1;
    zoomAt(map, ...point(ev), Math.exp(-ev.deltaY * unit * 0.0015));
  }, { passive: false });
  canvas.addEventListener("pointerdown", ev => {
    if (ev.button !== 0 || !mapHere()) return;
    drag = { x: ev.clientX, y: ev.clientY, moved: false };
    canvas.setPointerCapture(ev.pointerId);
  });
  canvas.addEventListener("pointermove", ev => {
    const map = mapHere();
    if (!drag || !map) return;
    const dx = ev.clientX - drag.x, dy = ev.clientY - drag.y;
    if (!drag.moved && Math.hypot(dx, dy) <= 4) return;
    if (!drag.moved) {
      drag.moved = true;
      canvas.classList.add("panning");
      setFollow(false);
    }
    const scale = currentView(map).scale;
    camera.dx -= dx / scale;
    camera.dy += dy / scale;
    drag.x = ev.clientX;
    drag.y = ev.clientY;
    cameraTouched();
  });
  const end = () => {
    drag = null;
    canvas.classList.remove("panning");
  };
  canvas.addEventListener("pointerup", ev => {
    const map = mapHere();
    if (drag && !drag.moved && map) selectDrone(droneAt(map, ...point(ev)));
    end();
  });
  canvas.addEventListener("pointercancel", end);
  canvas.addEventListener("dblclick", fitCamera);
}
$("fitBtn").onclick = () => { $("fitBtn").blur(); fitCamera(); };
$("followBtn").onclick = () => { $("followBtn").blur(); setFollow(!follow); };

