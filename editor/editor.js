"use strict";
/* AEROWEAVE world editor (docs/p2-spec.md, P2a).
   Draws a world top-down and writes an ordinary scenario .json: prism obstacles
   (z0/z1), zones, drones, waypoints, a ground station, a coverage box. No engine
   change. Zero dependencies; runs from disk. The page state is plain JSON, so undo is
   a stack of snapshots. Maze brush cells are written as merged rectangles marked
   "_maze": true (a comment key), so a file can be loaded back and edited as cells. */
(function () {

const PREFS_KEY = "aeroweave-editor-prefs";
const THEMES = ["auto", "light", "dark"];
// Keys the engine refuses unless "model": 3.
const M3_TYPE_KEYS = ["mass", "thrust_ratio", "max_tilt", "max_climb", "max_descent",
  "crash_speed", "motor_tau_up", "motor_tau_down", "tilt_tau", "baro_noise", "baro_drift",
  "range_rows", "range_down", "range_up"];
const M3_SENSOR_KEYS = ["position_noise_z", "position_drift_z"];
const HANDLED = new Set(["format", "name", "model", "world", "control_hz", "time_limit",
  "drone_types", "drones", "mission", "obstacles", "wind", "radio_zones", "ground", "end",
  "pass", "_editor"]);
// Drone type fields in the side panel: [path, label, what the engine uses when blank].
const TYPE_FIELDS = [
  ["radius", "radius (m)", ""], ["max_speed", "max speed (m/s)", ""],
  ["max_accel", "max accel (m/s²)", ""], ["response_time", "response time (s)", ""],
  ["drag", "drag", ""], ["sensors.position_noise", "GPS noise (m)", ""],
  ["sensors.velocity_noise", "velocity noise", ""], ["sensors.heading_noise", "heading noise", ""],
  ["sensors.neighbour_range", "neighbour range (m)", ""],
  ["thrust_ratio", "thrust ÷ weight (3D)", "2"], ["max_tilt", "max tilt (rad, 3D)", "0.6"],
  ["max_climb", "max climb (m/s, 3D)", "3"], ["max_descent", "max descent (m/s, 3D)", "2"],
  ["crash_speed", "crash speed (m/s, 3D)", "2"], ["baro_noise", "baro noise (m, 3D)", "0.1"],
  ["mass", "mass (kg, 3D)", "1"],
];
const TOOLS = [
  ["Select", [["select", "Select / move", "V", "Click to select, drag to move. Delete removes."]]],
  ["Draw", [
    ["wall", "Wall", "W", "Drag a wall segment (Shift: keep it straight). Thickness is set at the right."],
    ["rect", "Rectangle", "R", "Drag a box."],
    ["polygon", "Polygon", "P", "Click the corners; double-click or Enter closes, Esc cancels."],
    ["maze", "Maze brush", "M", "Click or drag to switch grid cells on and off."],
    ["erase", "Erase", "E", "Click something to remove it."]]],
  ["Place", [
    ["drone", "Drone", "D", "Click to put a drone (drag to set its heading)."],
    ["waypoint", "Waypoint", "T", "Click to add the next waypoint of the current drone."],
    ["wind", "Wind zone", "N", "Drag a box of different wind."],
    ["radio", "Radio / jam zone", "J", "Drag a box where messages are lost (jamming = high loss)."],
    ["ground", "Ground station", "G", "Click to put the ground station."],
    ["coverage", "Coverage box", "C", "Drag the area to be covered."]]],
];

const $ = id => document.getElementById(id);
const clone = v => JSON.parse(JSON.stringify(v));
const rd = v => { const r = Math.round(v * 1e4) / 1e4; return r === 0 ? 0 : r; };
const isNum = v => typeof v === "number" && isFinite(v);

function el(tag, props, ...kids) {
  const e = document.createElement(tag);
  for (const k in props || {}) {
    const v = props[k];
    if (k === "class") e.className = v;
    else if (k.startsWith("on")) e.addEventListener(k.slice(2), v);
    else if (v !== undefined && v !== false) e.setAttribute(k, v === true ? "" : v);
  }
  for (const c of kids.flat()) if (c != null) e.append(c.nodeType ? c : document.createTextNode(c));
  return e;
}

// --- the document ----------------------------------------------------------------

function defaultType() {
  return { commands: "velocity", radius: 0.3, max_speed: 6, max_accel: 4, response_time: 0.2,
    drag: 0.1, sensors: { position_noise: 0.3, velocity_noise: 0.1, heading_noise: 0.02,
    neighbour_range: 8 }, baro_noise: 0.1 };
}

function newState() {
  return {
    name: "my-world", model: 3, world: { width: 60, height: 40, ceiling: 20 },
    control_hz: 50, time_limit: 60, types: { quad: defaultType() },
    obstacles: [],                         // rect / polygon, z0/z1 only when not full height
    maze: { cell: 2, cells: {} },          // "i,j" -> {z0?, z1?}
    drones: [], waypoints: [],
    wind: { steady: undefined, zones: [], rest: {} },
    radios: [], ground: null, coverage: null,
    end: { on_mission_done: true }, pass: { all_waypoints: true, max_collisions: 0 },
    extra: {}, missionExtra: {}, grid: 1,
  };
}

let S = newState();
let undoStack = [], redoStack = [];

const ui = {
  tool: "select", sel: null, drag: null, draft: null, hover: null, space: false,
  type: "quad", drone: 0, snap: true, alt: 3, thick: 1,
  band: { full: true, z0: 0, z1: 5 },
  theme: "auto", fileName: "",
};

// --- shapes ----------------------------------------------------------------------

const polyArea = pts => pts.reduce((a, p, i) => {
  const q = pts[(i + 1) % pts.length]; return a + p[0] * q[1] - q[0] * p[1];
}, 0) / 2;

function contains(sh, p) {
  if (sh.type === "polygon") {
    const pts = sh.points; let inside = false;
    for (let i = 0, j = pts.length - 1; i < pts.length; j = i++) {
      const [xi, yi] = pts[i], [xj, yj] = pts[j];
      if ((yi > p[1]) !== (yj > p[1]) && p[0] < (xj - xi) * (p[1] - yi) / (yj - yi) + xi) inside = !inside;
    }
    return inside;
  }
  return p[0] >= sh.x && p[0] <= sh.x + sh.w && p[1] >= sh.y && p[1] <= sh.y + sh.h;
}

function distTo(sh, p) {
  if (sh.type !== "polygon") {
    const dx = Math.max(sh.x - p[0], 0, p[0] - sh.x - sh.w);
    const dy = Math.max(sh.y - p[1], 0, p[1] - sh.y - sh.h);
    return Math.hypot(dx, dy);
  }
  if (contains(sh, p)) return 0;
  let best = Infinity; const pts = sh.points;
  for (let i = 0; i < pts.length; i++) {
    const a = pts[i], b = pts[(i + 1) % pts.length];
    const vx = b[0] - a[0], vy = b[1] - a[1], L2 = vx * vx + vy * vy;
    const t = L2 ? Math.max(0, Math.min(1, ((p[0] - a[0]) * vx + (p[1] - a[1]) * vy) / L2)) : 0;
    best = Math.min(best, Math.hypot(p[0] - a[0] - t * vx, p[1] - a[1] - t * vy));
  }
  return best;
}

function translateShape(sh, dx, dy) {
  if (sh.type === "polygon") sh.points = sh.points.map(p => [rd(p[0] + dx), rd(p[1] + dy)]);
  else { sh.x = rd(sh.x + dx); sh.y = rd(sh.y + dy); }
}

function wallShape(a, b, t) {
  const dx = b[0] - a[0], dy = b[1] - a[1], L = Math.hypot(dx, dy);
  if (L < 1e-9) return null;
  if (dy === 0) return { type: "rect", x: rd(Math.min(a[0], b[0]) - t / 2), y: rd(a[1] - t / 2), w: rd(L + t), h: rd(t) };
  if (dx === 0) return { type: "rect", x: rd(a[0] - t / 2), y: rd(Math.min(a[1], b[1]) - t / 2), w: rd(t), h: rd(L + t) };
  const ux = dx / L, uy = dy / L, nx = -uy * t / 2, ny = ux * t / 2;
  const ax = a[0] - ux * t / 2, ay = a[1] - uy * t / 2, bx = b[0] + ux * t / 2, by = b[1] + uy * t / 2;
  return { type: "polygon", points: [[ax - nx, ay - ny], [bx - nx, by - ny], [bx + nx, by + ny],
    [ax + nx, ay + ny]].map(p => [rd(p[0]), rd(p[1])]) };
}

function rectShape(a, b) {
  const x = Math.min(a[0], b[0]), y = Math.min(a[1], b[1]);
  const w = Math.abs(a[0] - b[0]), h = Math.abs(a[1] - b[1]);
  return w > 0 && h > 0 ? { type: "rect", x: rd(x), y: rd(y), w: rd(w), h: rd(h) } : null;
}

// Height band: z0 / z1 are missing for "full height" (0 up to the ceiling).
const isFull = sh => !sh.z0 && sh.z1 === undefined;
function setBand(sh, band) {
  delete sh.z0; delete sh.z1;
  if (band.full) return sh;
  if (band.z0) sh.z0 = band.z0;
  sh.z1 = band.z1;
  return sh;
}
const bandText = sh => isFull(sh) ? "full height" : `z ${sh.z0 || 0}–${sh.z1 === undefined ? "ceiling" : sh.z1}`;

// --- maze cells -------------------------------------------------------------------

const cellKey = (i, j) => `${i},${j}`;
const cellRect = (i, j) => ({ type: "rect", x: i * S.maze.cell, y: j * S.maze.cell, w: S.maze.cell, h: S.maze.cell });
const cellOf = p => [Math.floor(p[0] / S.maze.cell), Math.floor(p[1] / S.maze.cell)];
function cellInside(i, j) {
  return i >= 0 && j >= 0 && i * S.maze.cell < S.world.width && j * S.maze.cell < S.world.height;
}

// The cells as the fewest rectangles we find: runs along x, joined down y.
function mergeCells(withBands) {
  const c = S.maze.cell, groups = new Map();
  for (const key of Object.keys(S.maze.cells)) {
    const [i, j] = key.split(",").map(Number), b = S.maze.cells[key];
    const z0 = withBands ? b.z0 : undefined, z1 = withBands ? b.z1 : undefined;
    const gk = `${z0 || 0}|${z1 === undefined ? "" : z1}`;
    if (!groups.has(gk)) groups.set(gk, { z0, z1, rows: new Map() });
    const rows = groups.get(gk).rows;
    if (!rows.has(j)) rows.set(j, []);
    rows.get(j).push(i);
  }
  const out = [];
  for (const g of [...groups.values()].sort((a, b) => (a.z0 || 0) - (b.z0 || 0) ||
      (a.z1 === undefined ? 1e9 : a.z1) - (b.z1 === undefined ? 1e9 : b.z1))) {
    let open = new Map();                  // "i0,i1" -> {i0, i1, j0, j1}
    for (const j of [...g.rows.keys()].sort((a, b) => a - b)) {
      const cols = g.rows.get(j).sort((a, b) => a - b), runs = [];
      for (const i of cols) {
        const last = runs[runs.length - 1];
        if (last && last[1] === i - 1) last[1] = i; else runs.push([i, i]);
      }
      const next = new Map();
      for (const [i0, i1] of runs) {
        const key = `${i0},${i1}`, prev = open.get(key);
        if (prev && prev.j1 === j - 1) { prev.j1 = j; next.set(key, prev); open.delete(key); }
        else next.set(key, { i0, i1, j0: j, j1: j });
      }
      for (const done of open.values()) out.push(cellsToRect(done, g, c));
      open = next;
    }
    for (const done of open.values()) out.push(cellsToRect(done, g, c));
  }
  return out;
}
function cellsToRect(r, g, c) {
  const o = { type: "rect", x: rd(r.i0 * c), y: rd(r.j0 * c), w: rd((r.i1 - r.i0 + 1) * c),
    h: rd((r.j1 - r.j0 + 1) * c) };
  if (g.z0) o.z0 = g.z0;
  if (g.z1 !== undefined) o.z1 = g.z1;
  o._maze = true;
  return o;
}

// --- scenario <-> document ---------------------------------------------------------

function pathGet(o, path) { return path.split(".").reduce((a, k) => (a == null ? a : a[k]), o); }
function pathSet(o, path, v) {
  const keys = path.split("."), last = keys.pop();
  let cur = o;
  for (const k of keys) {
    if (v === undefined && !cur[k]) return;
    cur = cur[k] = cur[k] || {};
  }
  if (v === undefined) {
    delete cur[last];
    if (keys.length && !Object.keys(cur).length) delete o[keys[0]];
  } else cur[last] = v;
}

// z0 before z1, the comment key last.
function tidyShape(o) {
  const { z0, z1, _maze, ...rest } = o;
  if (z0 !== undefined) rest.z0 = z0;
  if (z1 !== undefined) rest.z1 = z1;
  if (_maze !== undefined) rest._maze = _maze;
  return rest;
}

function toScenario(doc) {
  const m3 = doc.model === 3;
  const stripZ = o => { if (!m3) { delete o.z; delete o.z0; delete o.z1; } return o; };
  const shapeOut = sh => tidyShape(stripZ(clone(sh)));
  const sc = { format: 1, name: doc.name, model: doc.model };
  for (const k of Object.keys(doc.extra)) {
    if (!m3 && k === "start_altitude") continue;
    sc[k] = clone(doc.extra[k]);
  }
  sc.world = { width: doc.world.width, height: doc.world.height };
  if (m3) sc.world.ceiling = doc.world.ceiling;
  sc.control_hz = doc.control_hz;
  sc.time_limit = doc.time_limit;
  const obstacles = doc.obstacles.map(shapeOut).concat(mergeCells(m3));
  if (obstacles.length) sc.obstacles = obstacles.map(o => tidyShape(stripZ(o)));
  sc.drone_types = {};
  for (const [name, t] of Object.entries(doc.types)) {
    const o = clone(t);
    if (!m3) {
      for (const k of M3_TYPE_KEYS) delete o[k];
      if (o.sensors) for (const k of M3_SENSOR_KEYS) delete o.sensors[k];
    }
    sc.drone_types[name] = o;
  }
  sc.drones = doc.drones.map(d => {
    const o = { id: d.id, type: d.type, x: d.x, y: d.y };
    if (m3 && d.z !== undefined) o.z = d.z;
    o.heading = d.heading;
    return o;
  });
  const wps = doc.waypoints.map((w, i) => ({ w, i })).sort((a, b) => a.w.drone - b.w.drone || a.i - b.i);
  const mission = {};
  const waypoints = wps.map(({ w }) => {
    const o = { drone: w.drone, x: w.x, y: w.y };
    if (m3 && w.z !== undefined) o.z = w.z;
    o.radius = w.radius;
    return o;
  });
  if (waypoints.length || doc.coverage || Object.keys(doc.missionExtra).length) mission.waypoints = waypoints;
  if (doc.coverage) mission.coverage = clone(doc.coverage);
  Object.assign(mission, clone(doc.missionExtra));
  if (Object.keys(mission).length) sc.mission = mission;
  const wind = clone(doc.wind.rest);
  if (doc.wind.steady) wind.steady = m3 ? doc.wind.steady : doc.wind.steady.slice(0, 2);
  if (doc.wind.zones.length) wind.zones = doc.wind.zones.map(z => {
    const o = { shape: shapeOut(z.shape), wind: m3 ? z.wind : z.wind.slice(0, 2) };
    return o;
  });
  if (Object.keys(wind).length) sc.wind = wind;
  if (doc.radios.length) sc.radio_zones = doc.radios.map(z => ({ shape: shapeOut(z.shape), loss: z.loss }));
  if (doc.ground) sc.ground = stripZ(clone(doc.ground));
  sc.end = clone(doc.end);
  sc.pass = clone(doc.pass);
  sc._editor = { grid: doc.grid, maze_cell: doc.maze.cell };
  return JSON.parse(JSON.stringify(sc));
}

function fromScenario(sc) {
  if (!sc || typeof sc !== "object" || Array.isArray(sc)) throw new Error("this is not a scenario (no JSON object)");
  const doc = newState();
  const ed = sc._editor || {};
  doc.name = typeof sc.name === "string" ? sc.name : "world";
  doc.model = sc.model === undefined ? 2 : sc.model;
  if (![1, 2, 3].includes(doc.model)) throw new Error("model must be 1, 2 or 3");
  const w = sc.world || {};
  if (!isNum(w.width) || !isNum(w.height)) throw new Error("world.width and world.height are needed");
  doc.world = { width: w.width, height: w.height, ceiling: isNum(w.ceiling) ? w.ceiling : 50 };
  if (isNum(sc.control_hz)) doc.control_hz = sc.control_hz;
  if (isNum(sc.time_limit)) doc.time_limit = sc.time_limit;
  if (isNum(ed.grid) && ed.grid > 0) doc.grid = ed.grid;
  if (isNum(ed.maze_cell) && ed.maze_cell > 0) doc.maze.cell = ed.maze_cell;
  if (sc.drone_types && typeof sc.drone_types === "object") {
    doc.types = {};
    for (const [k, v] of Object.entries(sc.drone_types)) {
      if (v && typeof v === "object" && !Array.isArray(v)) doc.types[k] = clone(v);
    }
  }
  if (!Object.keys(doc.types).length) doc.types = { quad: defaultType() };
  const bandIn = o => {
    if (!isNum(o.z0) || o.z0 === 0) delete o.z0;
    return o;
  };
  for (const o of sc.obstacles || []) {
    if (!o || typeof o !== "object") continue;
    if (o._maze && o.type === "rect") {
      const c = doc.maze.cell;
      const i0 = Math.round(o.x / c), j0 = Math.round(o.y / c);
      const ni = Math.max(1, Math.round(o.w / c)), nj = Math.max(1, Math.round(o.h / c));
      const band = {};
      if (o.z0) band.z0 = o.z0;
      if (o.z1 !== undefined) band.z1 = o.z1;
      for (let i = i0; i < i0 + ni; i++) for (let j = j0; j < j0 + nj; j++) doc.maze.cells[cellKey(i, j)] = { ...band };
    } else doc.obstacles.push(bandIn(clone(o)));
  }
  for (const d of sc.drones || []) {
    doc.drones.push({ id: d.id, type: d.type, x: d.x, y: d.y, z: isNum(d.z) ? d.z : undefined,
      heading: isNum(d.heading) ? d.heading : 0 });
  }
  const mission = sc.mission || {};
  for (const wp of mission.waypoints || []) {
    doc.waypoints.push({ drone: wp.drone, x: wp.x, y: wp.y, z: isNum(wp.z) ? wp.z : undefined,
      radius: isNum(wp.radius) ? wp.radius : 1 });
  }
  if (mission.coverage) doc.coverage = clone(mission.coverage);
  for (const [k, v] of Object.entries(mission)) if (k !== "waypoints" && k !== "coverage") doc.missionExtra[k] = clone(v);
  const wind = clone(sc.wind || {});
  doc.wind.zones = (wind.zones || []).map(z => {
    const shape = bandIn(clone(z.shape));
    if (isNum(z.z0) && z.z0) shape.z0 = z.z0;
    if (isNum(z.z1)) shape.z1 = z.z1;
    const v = z.wind || [0, 0];
    return { shape, wind: [v[0], v[1], v[2] || 0] };
  });
  delete wind.zones;
  if (Array.isArray(wind.steady)) doc.wind.steady = [wind.steady[0], wind.steady[1], wind.steady[2] || 0];
  delete wind.steady;
  doc.wind.rest = wind;
  doc.radios = (sc.radio_zones || []).map(z => {
    const shape = bandIn(clone(z.shape));
    if (isNum(z.z0) && z.z0) shape.z0 = z.z0;
    if (isNum(z.z1)) shape.z1 = z.z1;
    return { shape, loss: isNum(z.loss) ? z.loss : 0 };
  });
  if (sc.ground) doc.ground = clone(sc.ground);
  if (sc.end) doc.end = clone(sc.end);
  if (sc.pass) doc.pass = clone(sc.pass);
  for (const [k, v] of Object.entries(sc)) if (!HANDLED.has(k) && k !== "format") doc.extra[k] = clone(v);
  return doc;
}

// Compact JSON like the hand-written scenario files: short things on one line.
function inline(v) {
  if (Array.isArray(v)) return "[" + v.map(inline).join(", ") + "]";
  if (v && typeof v === "object") {
    const ks = Object.keys(v);
    return ks.length ? "{" + ks.map(k => JSON.stringify(k) + ": " + inline(v[k])).join(", ") + "}" : "{}";
  }
  return JSON.stringify(v);
}
function fmt(v, ind, force) {
  if (!force) { const s = inline(v); if (s.length + ind.length <= 100) return s; }
  const pad = ind + "  ";
  if (Array.isArray(v)) return "[\n" + v.map(x => pad + fmt(x, pad)).join(",\n") + "\n" + ind + "]";
  return "{\n" + Object.keys(v).map(k => pad + JSON.stringify(k) + ": " + fmt(v[k], pad)).join(",\n") + "\n" + ind + "}";
}
const exportText = () => fmt(toScenario(S), "", true) + "\n";

// --- undo ----------------------------------------------------------------------------

function pushUndo(before) {
  undoStack.push(before !== undefined ? before : JSON.stringify(S));
  if (undoStack.length > 200) undoStack.shift();
  redoStack = [];
}
function mutate(fn) {
  const before = JSON.stringify(S);
  if (fn() === false) return false;
  pushUndo(before);
  changed();
  return true;
}
function replaceState(doc, keepSel) {
  S = doc;
  if (!S.types[ui.type]) ui.type = Object.keys(S.types)[0];
  if (!S.drones.some(d => d.id === ui.drone)) ui.drone = S.drones.length ? S.drones[0].id : 0;
  if (!keepSel || !getItem(ui.sel)) ui.sel = null;
  ui.draft = null; ui.drag = null;
}
function undo() {
  if (!undoStack.length) return;
  redoStack.push(JSON.stringify(S));
  replaceState(JSON.parse(undoStack.pop()), true);
  rebuildAll();
}
function redo() {
  if (!redoStack.length) return;
  undoStack.push(JSON.stringify(S));
  replaceState(JSON.parse(redoStack.pop()), true);
  rebuildAll();
}

// --- items -------------------------------------------------------------------------

function listOf(kind) {
  return { obstacle: S.obstacles, drone: S.drones, wp: S.waypoints, wind: S.wind.zones, radio: S.radios }[kind];
}
function getItem(s) {
  if (!s) return undefined;
  if (s.kind === "ground") return S.ground || undefined;
  if (s.kind === "coverage") return S.coverage || undefined;
  return listOf(s.kind)[s.index];
}
function setItem(s, v) {
  if (s.kind === "ground") S.ground = v;
  else if (s.kind === "coverage") S.coverage = v;
  else listOf(s.kind)[s.index] = v;
}
function shapeOfItem(kind, item) {
  if (kind === "obstacle") return item;
  if (kind === "wind" || kind === "radio") return item.shape;
  if (kind === "coverage") return item.area;
  return null;
}
function translateItem(s, dx, dy) {
  const it = getItem(s);
  if (["drone", "wp", "ground"].includes(s.kind)) { it.x = rd(it.x + dx); it.y = rd(it.y + dy); }
  else translateShape(shapeOfItem(s.kind, it), dx, dy);
}
function removeItem(s) {
  if (s.kind === "ground") S.ground = null;
  else if (s.kind === "coverage") S.coverage = null;
  else if (s.kind === "drone") {
    const id = S.drones[s.index].id;
    S.waypoints = S.waypoints.filter(w => w.drone !== id);
    S.drones.splice(s.index, 1);
    if (ui.drone === id) ui.drone = S.drones.length ? S.drones[0].id : 0;
  } else listOf(s.kind).splice(s.index, 1);
}

// --- view / canvas -------------------------------------------------------------------

const cv = $("cv"), ctx = cv.getContext("2d");
const view = { s: 10, ox: 40, oy: 400 };
let dpr = 1, colors = {}, queued = false;
const toWorld = (px, py) => [(px - view.ox) / view.s, (view.oy - py) / view.s];
const toScreen = (x, y) => [view.ox + x * view.s, view.oy - y * view.s];
const snapV = v => (ui.snap ? rd(Math.round(v / S.grid) * S.grid) : Math.round(v * 100) / 100);
const snapP = p => [snapV(p[0]), snapV(p[1])];
function evPos(e) { const r = cv.getBoundingClientRect(); return [e.clientX - r.left, e.clientY - r.top]; }

function fit() {
  const W = cv.clientWidth, H = cv.clientHeight;
  if (!W || !H) return;
  view.s = Math.max(1, Math.min((W - 60) / S.world.width, (H - 60) / S.world.height));
  view.ox = (W - S.world.width * view.s) / 2;
  view.oy = (H + S.world.height * view.s) / 2;
  render();
}
function resize() {
  dpr = window.devicePixelRatio || 1;
  cv.width = Math.max(1, Math.round(cv.clientWidth * dpr));
  cv.height = Math.max(1, Math.round(cv.clientHeight * dpr));
  render();
}
function render() {
  if (queued) return;
  queued = true;
  requestAnimationFrame(() => { queued = false; draw(); });
}

function readColors() {
  const cs = getComputedStyle(document.documentElement), g = n => cs.getPropertyValue(n).trim();
  colors = { bg: g("--bg"), raise: g("--raise"), line: g("--line"), strong: g("--line-strong"),
    text: g("--text"), muted: g("--muted"), accent: g("--accent"), crash: g("--crash"),
    fault: g("--fault"), goal: g("--goal"), s: [g("--s1"), g("--s2"), g("--s3"), g("--s4")] };
}
const droneColor = id => colors.s[Math.abs(id) % 4];

function pathShape(sh) {
  ctx.beginPath();
  if (sh.type === "polygon") {
    sh.points.forEach(([x, y], i) => { const [a, b] = toScreen(x, y); if (i) ctx.lineTo(a, b); else ctx.moveTo(a, b); });
    ctx.closePath();
  } else {
    const [a, b] = toScreen(sh.x, sh.y + sh.h);
    ctx.rect(a, b, sh.w * view.s, sh.h * view.s);
  }
}
function label(text, x, y, color, align) {
  ctx.fillStyle = color || colors.text; ctx.textAlign = align || "left"; ctx.textBaseline = "middle";
  ctx.fillText(text, x, y);
}
function firstPoint(sh) { return sh.type === "polygon" ? sh.points[0] : [sh.x, sh.y + sh.h]; }

function draw() {
  const W = cv.clientWidth, H = cv.clientHeight;
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  ctx.font = '11px "Segoe UI", system-ui, sans-serif';
  ctx.fillStyle = colors.raise; ctx.fillRect(0, 0, W, H);
  const [wx0, wy0] = toScreen(0, S.world.height), [wx1, wy1] = toScreen(S.world.width, 0);
  ctx.fillStyle = colors.bg; ctx.fillRect(wx0, wy0, wx1 - wx0, wy1 - wy0);

  // grid
  let step = S.grid; while (step * view.s < 9) step *= 2;
  ctx.lineWidth = 1; ctx.strokeStyle = colors.line; ctx.beginPath();
  for (let x = 0; x <= S.world.width + 1e-9; x += step) { const [a] = toScreen(x, 0); ctx.moveTo(Math.round(a) + .5, wy0); ctx.lineTo(Math.round(a) + .5, wy1); }
  for (let y = 0; y <= S.world.height + 1e-9; y += step) { const [, b] = toScreen(0, y); ctx.moveTo(wx0, Math.round(b) + .5); ctx.lineTo(wx1, Math.round(b) + .5); }
  ctx.stroke();
  if (ui.tool === "maze") {
    ctx.strokeStyle = colors.strong; ctx.globalAlpha = .5; ctx.beginPath();
    for (let x = 0; x <= S.world.width + 1e-9; x += S.maze.cell) { const [a] = toScreen(x, 0); ctx.moveTo(Math.round(a) + .5, wy0); ctx.lineTo(Math.round(a) + .5, wy1); }
    for (let y = 0; y <= S.world.height + 1e-9; y += S.maze.cell) { const [, b] = toScreen(0, y); ctx.moveTo(wx0, Math.round(b) + .5); ctx.lineTo(wx1, Math.round(b) + .5); }
    ctx.stroke(); ctx.globalAlpha = 1;
  }
  // axis numbers
  let ls = 1; for (const n of [1, 2, 5, 10, 20, 50, 100, 200]) { ls = n; if (n * view.s >= 50) break; }
  for (let x = 0; x <= S.world.width + 1e-9; x += ls) label(String(rd(x)), toScreen(x, 0)[0], wy1 + 10, colors.muted, "center");
  for (let y = 0; y <= S.world.height + 1e-9; y += ls) label(String(rd(y)), wx0 - 6, toScreen(0, y)[1], colors.muted, "right");
  ctx.strokeStyle = colors.strong; ctx.lineWidth = 2; ctx.strokeRect(wx0, wy0, wx1 - wx0, wy1 - wy0);

  // maze cells and obstacles
  for (const key of Object.keys(S.maze.cells)) {
    const [i, j] = key.split(",").map(Number), sh = cellRect(i, j), full = isFull(S.maze.cells[key]);
    pathShape(sh); ctx.globalAlpha = full ? .85 : .4; ctx.fillStyle = colors.strong; ctx.fill(); ctx.globalAlpha = 1;
  }
  S.obstacles.forEach(o => {
    const full = isFull(o);
    pathShape(o); ctx.globalAlpha = full ? .85 : .4; ctx.fillStyle = colors.strong; ctx.fill(); ctx.globalAlpha = 1;
    ctx.strokeStyle = colors.strong; ctx.lineWidth = 1.5; ctx.setLineDash(full ? [] : [4, 3]); ctx.stroke(); ctx.setLineDash([]);
    if (!full && view.s > 6) { const [x, y] = firstPoint(o); const [a, b] = toScreen(x, y); label(bandText(o), a + 3, b - 8, colors.text); }
  });

  // zones and coverage
  S.wind.zones.forEach(z => zoneDraw(z.shape, colors.s[1], "wind " + z.wind.slice(0, 2).join(",") + (isFull(z.shape) ? "" : " · " + bandText(z.shape)), z.wind));
  S.radios.forEach(z => zoneDraw(z.shape, colors.fault, "loss " + z.loss + (isFull(z.shape) ? "" : " · " + bandText(z.shape))));
  if (S.coverage) zoneDraw(S.coverage.area, colors.s[3], "coverage");

  // ground station
  if (S.ground) {
    const [a, b] = toScreen(S.ground.x, S.ground.y);
    ctx.fillStyle = colors.accent; ctx.beginPath(); ctx.moveTo(a, b - 8); ctx.lineTo(a + 7, b + 5); ctx.lineTo(a - 7, b + 5); ctx.closePath(); ctx.fill();
    ctx.strokeStyle = colors.accent; ctx.setLineDash([2, 4]); ctx.lineWidth = 1;
    ctx.beginPath(); ctx.arc(a, b, S.ground.range * view.s, 0, Math.PI * 2); ctx.globalAlpha = .5; ctx.stroke(); ctx.globalAlpha = 1; ctx.setLineDash([]);
    label("ground", a + 10, b, colors.accent);
  }

  // drones, waypoints
  for (const d of S.drones) {
    const col = droneColor(d.id), [sx, sy] = toScreen(d.x, d.y);
    let [px, py] = [sx, sy];
    ctx.strokeStyle = col; ctx.lineWidth = 1.2; ctx.setLineDash([5, 4]);
    S.waypoints.filter(w => w.drone === d.id).forEach(w => {
      const [a, b] = toScreen(w.x, w.y);
      ctx.beginPath(); ctx.moveTo(px, py); ctx.lineTo(a, b); ctx.stroke(); [px, py] = [a, b];
    });
    ctx.setLineDash([]);
  }
  const counts = {};
  S.waypoints.forEach((w, i) => {
    const n = counts[w.drone] = (counts[w.drone] || 0) + 1, col = droneColor(w.drone), [a, b] = toScreen(w.x, w.y);
    ctx.strokeStyle = col; ctx.lineWidth = 1; ctx.setLineDash([2, 3]);
    ctx.beginPath(); ctx.arc(a, b, Math.max(4, w.radius * view.s), 0, Math.PI * 2); ctx.stroke(); ctx.setLineDash([]);
    ctx.fillStyle = colors.bg; ctx.fillRect(a - 5, b - 5, 10, 10);
    ctx.lineWidth = 2; ctx.strokeRect(a - 5, b - 5, 10, 10);
    label(`${w.drone}.${n}`, a + 8, b - 8, col);
  });
  for (const d of S.drones) {
    const col = droneColor(d.id), [sx, sy] = toScreen(d.x, d.y), r = Math.max(6, (S.types[d.type] ? S.types[d.type].radius || 0.3 : 0.3) * view.s);
    ctx.fillStyle = col; ctx.globalAlpha = .9; ctx.beginPath(); ctx.arc(sx, sy, r, 0, Math.PI * 2); ctx.fill(); ctx.globalAlpha = 1;
    ctx.strokeStyle = colors.bg; ctx.lineWidth = 2; ctx.beginPath(); ctx.moveTo(sx, sy);
    ctx.lineTo(sx + Math.cos(d.heading) * (r + 5), sy - Math.sin(d.heading) * (r + 5)); ctx.stroke();
    label(String(d.id), sx, sy - r - 7, col, "center");
    if (d.id === ui.drone) { ctx.strokeStyle = colors.accent; ctx.lineWidth = 1.5; ctx.beginPath(); ctx.arc(sx, sy, r + 4, 0, Math.PI * 2); ctx.stroke(); }
  }

  // drafts
  const dr = ui.drag, snapHover = ui.hover ? snapP(ui.hover) : null;
  ctx.strokeStyle = colors.accent; ctx.lineWidth = 2; ctx.setLineDash([6, 3]);
  if (dr && dr.mode === "shape" && dr.b) {
    const sh = dr.tool === "wall" ? wallShape(dr.a, dr.b, ui.thick) : rectShape(dr.a, dr.b);
    if (sh) { pathShape(sh); ctx.stroke(); }
  }
  if (ui.draft && ui.draft.length) {
    ctx.beginPath();
    ui.draft.concat(snapHover ? [snapHover] : []).forEach(([x, y], i) => { const [a, b] = toScreen(x, y); if (i) ctx.lineTo(a, b); else ctx.moveTo(a, b); });
    ctx.stroke();
    ui.draft.forEach(([x, y]) => { const [a, b] = toScreen(x, y); ctx.fillStyle = colors.accent; ctx.fillRect(a - 3, b - 3, 6, 6); });
  }
  ctx.setLineDash([]);

  // selection
  const it = getItem(ui.sel);
  if (it) {
    ctx.strokeStyle = colors.crash; ctx.lineWidth = 2.5;
    const sh = shapeOfItem(ui.sel.kind, it);
    if (sh) { pathShape(sh); ctx.stroke(); }
    else { const [a, b] = toScreen(it.x, it.y); ctx.beginPath(); ctx.arc(a, b, 12, 0, Math.PI * 2); ctx.stroke(); }
  }
  if (snapHover && ["wall", "rect", "polygon", "drone", "waypoint", "ground", "wind", "radio", "coverage"].includes(ui.tool)) {
    const [a, b] = toScreen(snapHover[0], snapHover[1]);
    ctx.strokeStyle = colors.accent; ctx.lineWidth = 1; ctx.beginPath(); ctx.moveTo(a - 5, b); ctx.lineTo(a + 5, b); ctx.moveTo(a, b - 5); ctx.lineTo(a, b + 5); ctx.stroke();
  }
}

function zoneDraw(sh, color, text, wind) {
  pathShape(sh); ctx.globalAlpha = .13; ctx.fillStyle = color; ctx.fill(); ctx.globalAlpha = 1;
  ctx.strokeStyle = color; ctx.lineWidth = 1.5; ctx.setLineDash([6, 4]); ctx.stroke(); ctx.setLineDash([]);
  const [x, y] = firstPoint(sh), [a, b] = toScreen(x, y);
  label(text, a + 4, b - 8 + (sh.type === "polygon" ? 0 : 0), color);
  if (wind && sh.type !== "polygon") {
    const [cx, cy] = toScreen(sh.x + sh.w / 2, sh.y + sh.h / 2), L = Math.hypot(wind[0], wind[1]);
    if (L > 0) {
      const ex = cx + wind[0] / L * 18, ey = cy - wind[1] / L * 18;
      ctx.beginPath(); ctx.moveTo(cx, cy); ctx.lineTo(ex, ey); ctx.stroke();
      const ang = Math.atan2(ey - cy, ex - cx);
      ctx.beginPath(); ctx.moveTo(ex, ey); ctx.lineTo(ex - 6 * Math.cos(ang - .5), ey - 6 * Math.sin(ang - .5));
      ctx.lineTo(ex - 6 * Math.cos(ang + .5), ey - 6 * Math.sin(ang + .5)); ctx.closePath(); ctx.fillStyle = color; ctx.fill();
    }
  }
}

// --- picking -------------------------------------------------------------------------

function hit(p) {
  const tol = 7 / view.s;
  for (let i = S.drones.length - 1; i >= 0; i--) if (Math.hypot(S.drones[i].x - p[0], S.drones[i].y - p[1]) <= Math.max(tol, 0.3)) return { kind: "drone", index: i };
  for (let i = S.waypoints.length - 1; i >= 0; i--) if (Math.hypot(S.waypoints[i].x - p[0], S.waypoints[i].y - p[1]) <= tol) return { kind: "wp", index: i };
  if (S.ground && Math.hypot(S.ground.x - p[0], S.ground.y - p[1]) <= tol * 1.3) return { kind: "ground" };
  for (let i = S.obstacles.length - 1; i >= 0; i--) if (distTo(S.obstacles[i], p) <= tol * .5) return { kind: "obstacle", index: i };
  for (let i = S.wind.zones.length - 1; i >= 0; i--) if (contains(S.wind.zones[i].shape, p)) return { kind: "wind", index: i };
  for (let i = S.radios.length - 1; i >= 0; i--) if (contains(S.radios[i].shape, p)) return { kind: "radio", index: i };
  if (S.coverage && contains(S.coverage.area, p)) return { kind: "coverage" };
  return null;
}

// --- pointer ---------------------------------------------------------------------------

function nextDroneId() { return S.drones.reduce((m, d) => Math.max(m, d.id), -1) + 1; }

function paintCell(drag, p) {
  const [i, j] = cellOf(p);
  if (!cellInside(i, j)) return;
  const key = cellKey(i, j), has = key in S.maze.cells;
  if (drag.value && !has) { S.maze.cells[key] = setBand({}, ui.band); drag.changed = true; }
  else if (!drag.value && has) { delete S.maze.cells[key]; drag.changed = true; }
}

function finishPolygon() {
  const pts = ui.draft;
  ui.draft = null;
  if (!pts || pts.length < 3) { render(); return; }
  mutate(() => {
    const points = polyArea(pts) < 0 ? pts.slice().reverse() : pts.slice();
    S.obstacles.push(setBand({ type: "polygon", points: points.map(p => [p[0], p[1]]) }, ui.band));
    ui.sel = { kind: "obstacle", index: S.obstacles.length - 1 };
  });
  renderSel();
}

cv.addEventListener("contextmenu", e => e.preventDefault());
cv.addEventListener("pointerdown", e => {
  cv.focus && cv.focus();
  const sp = evPos(e);
  try { cv.setPointerCapture(e.pointerId); } catch (err) { /* a synthetic pointer */ }
  if (e.button === 1 || e.button === 2 || ui.space) {
    ui.drag = { mode: "pan", sx: sp[0], sy: sp[1], ox: view.ox, oy: view.oy };
    return;
  }
  if (e.button !== 0) return;
  const w = toWorld(sp[0], sp[1]), p = snapP(w), tool = ui.tool;
  const before = JSON.stringify(S);
  if (tool === "select") {
    const h = hit(w);
    ui.sel = h;
    if (h && h.kind === "drone") ui.drone = S.drones[h.index].id;
    if (h) ui.drag = { mode: "move", start: p, orig: clone(getItem(h)), sel: h, before, moved: false };
    renderSel(); render();
  } else if (["wall", "rect", "wind", "radio", "coverage"].includes(tool)) {
    ui.drag = { mode: "shape", tool, a: p, b: p, shift: e.shiftKey };
  } else if (tool === "polygon") {
    if (ui.draft && e.detail >= 2) { ui.draft.pop(); finishPolygon(); return; }
    if (ui.draft && ui.draft.length >= 3 && Math.hypot(sp[0] - toScreen(ui.draft[0][0], ui.draft[0][1])[0], sp[1] - toScreen(ui.draft[0][0], ui.draft[0][1])[1]) < 9) { finishPolygon(); return; }
    ui.draft = (ui.draft || []).concat([p]);
    render();
  } else if (tool === "maze") {
    const [i, j] = cellOf(w);
    ui.drag = { mode: "maze", value: !((cellKey(i, j)) in S.maze.cells), before, changed: false };
    paintCell(ui.drag, w);
    renderCounts(); render();
  } else if (tool === "erase") {
    const [i, j] = cellOf(w), key = cellKey(i, j), h = hit(w);
    if (h) { mutate(() => { removeItem(h); if (ui.sel) ui.sel = null; }); renderSel(); }
    else if (key in S.maze.cells) { ui.drag = { mode: "maze", value: false, before, changed: false }; paintCell(ui.drag, w); renderCounts(); render(); }
  } else if (tool === "drone") {
    let id;
    mutate(() => {
      id = nextDroneId();
      S.drones.push({ id, type: ui.type, x: p[0], y: p[1], z: ui.alt, heading: 0 });
      ui.drone = id; ui.sel = { kind: "drone", index: S.drones.length - 1 };
    });
    ui.drag = { mode: "heading", index: S.drones.length - 1, base: p, before: null };
    renderSel(); renderSide();
  } else if (tool === "waypoint") {
    if (!S.drones.length) { note("Put a drone first: waypoints belong to a drone.", true); return; }
    mutate(() => {
      S.waypoints.push({ drone: ui.drone, x: p[0], y: p[1], z: ui.alt, radius: 1.5 });
      ui.sel = { kind: "wp", index: S.waypoints.length - 1 };
    });
    renderSel();
  } else if (tool === "ground") {
    mutate(() => {
      S.ground = S.ground ? { ...S.ground, x: p[0], y: p[1] } : { x: p[0], y: p[1], z: 0, range: 40, loss: 0, delay: 0 };
      ui.sel = { kind: "ground" };
    });
    renderSel();
  }
});

cv.addEventListener("pointermove", e => {
  const sp = evPos(e), w = toWorld(sp[0], sp[1]), p = snapP(w), dr = ui.drag;
  ui.hover = w;
  $("coords").textContent = `x ${p[0].toFixed(2)}  y ${p[1].toFixed(2)}`;
  if (dr && dr.mode === "pan") { view.ox = dr.ox + sp[0] - dr.sx; view.oy = dr.oy + sp[1] - dr.sy; }
  else if (dr && dr.mode === "shape") {
    let b = p;
    if (dr.tool === "wall" && e.shiftKey) b = Math.abs(p[0] - dr.a[0]) >= Math.abs(p[1] - dr.a[1]) ? [p[0], dr.a[1]] : [dr.a[0], p[1]];
    dr.b = b;
  } else if (dr && dr.mode === "move") {
    const dx = p[0] - dr.start[0], dy = p[1] - dr.start[1];
    if (dx || dy || dr.moved) {
      if (!dr.moved) { dr.moved = true; pushUndo(dr.before); }
      setItem(dr.sel, clone(dr.orig)); translateItem(dr.sel, dx, dy);
      renderSelValues(); renderCounts();
    }
  } else if (dr && dr.mode === "maze") { paintCell(dr, w); renderCounts(); }
  else if (dr && dr.mode === "heading") {
    const d = S.drones[dr.index];
    if (d && Math.hypot(w[0] - d.x, w[1] - d.y) > 0.5) { d.heading = rd(Math.atan2(w[1] - d.y, w[0] - d.x)); renderSelValues(); }
  }
  render();
});

function endDrag() {
  const dr = ui.drag;
  ui.drag = null;
  if (!dr) return;
  if (dr.mode === "shape" && dr.b) {
    const sh = dr.tool === "wall" ? wallShape(dr.a, dr.b, ui.thick) : rectShape(dr.a, dr.b);
    if (sh) {
      mutate(() => {
        setBand(sh, ui.band);
        if (dr.tool === "wall" || dr.tool === "rect") { S.obstacles.push(sh); ui.sel = { kind: "obstacle", index: S.obstacles.length - 1 }; }
        else if (dr.tool === "wind") { S.wind.zones.push({ shape: sh, wind: [3, 0, 0] }); ui.sel = { kind: "wind", index: S.wind.zones.length - 1 }; }
        else if (dr.tool === "radio") { S.radios.push({ shape: sh, loss: 0.8 }); ui.sel = { kind: "radio", index: S.radios.length - 1 }; }
        else { const a = { x: sh.x, y: sh.y, w: sh.w, h: sh.h }; S.coverage = { area: a, cell: 2, sense_radius: 5 }; ui.sel = { kind: "coverage" }; }
      });
      renderSel();
    }
  } else if (dr.mode === "maze" && dr.changed) { pushUndo(dr.before); changed(); }
  else if (dr.mode === "move" && dr.moved) changed();
  else if (dr.mode === "heading") { changed(); renderSel(); }
  render();
}
cv.addEventListener("pointerup", endDrag);
cv.addEventListener("pointercancel", endDrag);
cv.addEventListener("pointerleave", () => { ui.hover = null; render(); });
cv.addEventListener("wheel", e => {
  e.preventDefault();
  const sp = evPos(e), w = toWorld(sp[0], sp[1]);
  view.s = Math.max(1, Math.min(300, view.s * Math.pow(1.0015, -e.deltaY)));
  view.ox = sp[0] - w[0] * view.s; view.oy = sp[1] + w[1] * view.s;
  render();
}, { passive: false });

document.addEventListener("keydown", e => {
  const tag = e.target && e.target.tagName;
  if (tag === "INPUT" || tag === "SELECT" || tag === "TEXTAREA") return;
  if (e.key === " ") { ui.space = true; e.preventDefault(); return; }
  if (e.ctrlKey || e.metaKey) {
    if (e.key === "z" || e.key === "Z") { e.preventDefault(); e.shiftKey ? redo() : undo(); }
    else if (e.key === "y" || e.key === "Y") { e.preventDefault(); redo(); }
    return;
  }
  if (e.key === "Escape") { ui.draft = null; ui.drag = null; ui.sel = null; renderSel(); render(); return; }
  if (e.key === "Enter" && ui.draft) { finishPolygon(); return; }
  if ((e.key === "Delete" || e.key === "Backspace") && ui.sel) { deleteSel(); return; }
  if (e.key === "f" || e.key === "F") { fit(); return; }
  for (const [, tools] of TOOLS) for (const [id, , key] of tools) if (e.key.toUpperCase() === key) setTool(id);
});
document.addEventListener("keyup", e => { if (e.key === " ") ui.space = false; });

function deleteSel() {
  if (!ui.sel) return;
  mutate(() => { removeItem(ui.sel); ui.sel = null; });
  renderSel(); renderSide();
}

// --- the side panel -------------------------------------------------------------------

function num(label, get, set, o) {
  o = o || {};
  const inp = el("input", { type: "number", step: o.step || "any", placeholder: o.ph || "" });
  const show = () => { const v = get(); inp.value = v === undefined ? "" : v; };
  show();
  inp.addEventListener("change", () => {
    const t = inp.value.trim();
    if (t === "") { if (o.opt) mutate(() => set(undefined)); else show(); return; }
    const v = Number(t);
    if (!isFinite(v) || (o.min !== undefined && v < o.min) || (o.gt !== undefined && v <= o.gt) || (o.max !== undefined && v > o.max)) { show(); return; }
    if (mutate(() => set(v)) === false) show();
  });
  inp.dataset.sync = "1"; inp._show = show;
  return el("label", { class: "fld" }, el("span", null, label), inp);
}
function txt(label, get, set) {
  const inp = el("input", { type: "text" });
  inp.value = get();
  inp.addEventListener("change", () => { if (mutate(() => set(inp.value.trim())) === false) inp.value = get(); else inp.value = get(); });
  return el("label", { class: "fld" }, el("span", null, label), inp);
}
function pick(label, options, get, set) {
  const s = el("select", null, options.map(([v, t]) => el("option", { value: v }, t)));
  s.value = String(get());
  s.addEventListener("change", () => mutate(() => set(s.value)));
  return el("label", { class: "fld" }, el("span", null, label), s);
}
function chk(label, get, set) {
  const c = el("input", { type: "checkbox" });
  c.checked = !!get();
  c.addEventListener("change", () => set(c.checked));
  return el("label", { class: "chk" }, c, label);
}

function bandFields(target, after) {
  const full = isFull(target);
  const cb = chk("full height (0 up to the ceiling)", () => isFull(target), on => {
    mutate(() => setBand(target, on ? { full: true } : { full: false, z0: 0, z1: Math.min(5, S.world.ceiling) }));
    after();
  });
  const z0 = num("z0 (m)", () => target.z0 || 0, v => { if (v >= (target.z1 === undefined ? S.world.ceiling : target.z1)) return false; if (v) target.z0 = v; else delete target.z0; }, { min: 0 });
  const z1 = num("z1 (m)", () => (target.z1 === undefined ? S.world.ceiling : target.z1), v => { if (v <= (target.z0 || 0)) return false; target.z1 = v; }, { min: 0 });
  if (full) for (const f of [z0, z1]) f.querySelector("input").disabled = true;
  return [cb, el("div", { class: "grid2", style: "margin-top:4px" }, z0, z1)];
}

function renderSel() {
  const box = $("secSel"), s = ui.sel, it = getItem(s);
  box.textContent = "";
  box.append(el("h2", null, "Selection"));
  if (!it) { box.append(el("p", { class: "hint" }, "Nothing selected. Pick the Select tool and click something.")); return; }
  const kinds = { obstacle: "Obstacle", drone: "Drone", wp: "Waypoint", wind: "Wind zone", radio: "Radio / jam zone", ground: "Ground station", coverage: "Coverage box" };
  const rect = sh => [num("x", () => sh.x, v => { sh.x = v; }), num("y", () => sh.y, v => { sh.y = v; }),
    num("width", () => sh.w, v => { sh.w = v; }, { gt: 0 }), num("height", () => sh.h, v => { sh.h = v; }, { gt: 0 })];
  const xy = o => [num("x", () => o.x, v => { o.x = v; }), num("y", () => o.y, v => { o.y = v; })];
  const grid = (...f) => el("div", { class: "grid2" }, f.flat());
  box.append(el("p", { style: "margin:0 0 6px;font-weight:600" }, `${kinds[s.kind]}${s.index !== undefined ? " " + s.index : ""}${it.type ? " · " + it.type : ""}`));
  if (s.kind === "obstacle") {
    box.append(it.type === "rect" ? grid(rect(it)) : el("p", { class: "hint" }, `${it.points.length} corners. Drag to move.`));
    box.append(...bandFields(it, renderSel));
  } else if (s.kind === "drone") {
    box.append(grid(
      num("id", () => it.id, v => {
        if (!Number.isInteger(v) || v < 0 || S.drones.some(d => d !== it && d.id === v)) return false;
        S.waypoints.forEach(w => { if (w.drone === it.id) w.drone = v; });
        if (ui.drone === it.id) ui.drone = v;
        it.id = v;
      }),
      pick("type", Object.keys(S.types).map(k => [k, k]), () => it.type, v => { it.type = v; }),
      xy(it), num("z (m)", () => it.z, v => { it.z = v; }, { min: 0, opt: true }),
      num("heading (rad)", () => it.heading, v => { it.heading = rd(v); })));
  } else if (s.kind === "wp") {
    box.append(grid(
      pick("drone", S.drones.map(d => [d.id, "drone " + d.id]), () => it.drone, v => { it.drone = Number(v); }),
      num("radius (m)", () => it.radius, v => { it.radius = v; }, { gt: 0 }),
      xy(it), num("z (m)", () => it.z, v => { it.z = v; }, { min: 0, opt: true, ph: "any height" })));
    box.append(el("div", { class: "row" },
      el("button", { onclick: () => moveWp(-1) }, "Earlier"), el("button", { onclick: () => moveWp(1) }, "Later"),
      el("span", { class: "hint" }, "a drone visits its waypoints in order")));
  } else if (s.kind === "wind") {
    box.append(grid(rect(it.shape), num("wind x (m/s)", () => it.wind[0], v => { it.wind[0] = v; }),
      num("wind y (m/s)", () => it.wind[1], v => { it.wind[1] = v; }), num("wind z (m/s)", () => it.wind[2], v => { it.wind[2] = v; })));
    box.append(...bandFields(it.shape, renderSel));
  } else if (s.kind === "radio") {
    box.append(grid(rect(it.shape), num("loss (0..1)", () => it.loss, v => { it.loss = v; }, { min: 0, max: 1 })));
    box.append(...bandFields(it.shape, renderSel));
  } else if (s.kind === "ground") {
    box.append(grid(xy(it), num("z (m)", () => it.z, v => { it.z = v; }, { min: 0, opt: true }),
      num("range (m)", () => it.range, v => { it.range = v; }, { min: 0 }),
      num("loss (0..1)", () => it.loss, v => { it.loss = v; }, { min: 0, max: 1, opt: true }),
      num("delay (s)", () => it.delay, v => { it.delay = v; }, { min: 0, opt: true })));
  } else if (s.kind === "coverage") {
    box.append(grid(rect(it.area), num("cell (m)", () => it.cell, v => { it.cell = v; }, { gt: 0, opt: true }),
      num("sense radius (m)", () => it.sense_radius, v => { it.sense_radius = v; }, { gt: 0, opt: true })));
  }
  box.append(el("div", { class: "row" }, el("button", { onclick: deleteSel }, "Delete")));
}
function renderSelValues() {
  for (const inp of $("secSel").querySelectorAll("input[data-sync]")) inp._show();
}
function moveWp(dir) {
  const s = ui.sel, w = getItem(s);
  let j = s.index + dir;
  while (j >= 0 && j < S.waypoints.length && S.waypoints[j].drone !== w.drone) j += dir;
  if (j < 0 || j >= S.waypoints.length) return;
  mutate(() => { [S.waypoints[s.index], S.waypoints[j]] = [S.waypoints[j], S.waypoints[s.index]]; ui.sel = { kind: "wp", index: j }; });
  renderSel();
}

function sanitizeName(t) { return t.toLowerCase().replace(/[^a-z0-9-]+/g, "-").replace(/^-+|-+$/g, "") || "world"; }

function renderWorld() {
  const box = $("secWorld");
  box.textContent = "";
  box.append(el("h2", null, "World"));
  const steady = i => num(["x", "y", "z"][i] + " wind", () => (S.wind.steady ? S.wind.steady[i] : undefined), v => {
    const a = S.wind.steady ? S.wind.steady.slice() : [0, 0, 0];
    a[i] = v === undefined ? 0 : v;
    S.wind.steady = a.some(x => x) ? a : undefined;
  }, { opt: true, ph: "0" });
  box.append(
    txt("name (a-z, 0-9, -)", () => S.name, v => { S.name = sanitizeName(v); }),
    el("div", { class: "grid2", style: "margin-top:4px" },
      num("width (m)", () => S.world.width, v => { S.world.width = v; setTimeout(fit, 0); }, { gt: 0 }),
      num("height (m)", () => S.world.height, v => { S.world.height = v; setTimeout(fit, 0); }, { gt: 0 }),
      num("ceiling (m)", () => S.world.ceiling, v => { S.world.ceiling = v; }, { gt: 0 }),
      pick("model", [[1, "1"], [2, "2"], [3, "3 (3D)"]], () => S.model, v => { S.model = Number(v); }),
      num("time limit (s)", () => S.time_limit, v => { S.time_limit = v; }, { gt: 0 }),
      num("control rate (Hz)", () => S.control_hz, v => { if (200 % v !== 0) return false; S.control_hz = v; }, { gt: 0 })),
    el("p", { class: "hint" }, "Model 3 keeps heights (z, z0, z1, ceiling). Model 1 or 2: they are left out of the file."),
    el("p", { class: "hint", style: "margin-top:8px" }, "Steady wind (m/s, blank = none)"),
    el("div", { class: "grid2" }, steady(0), steady(1), steady(2)));
}

// A setting of the editor, not part of the file: no undo step.
function setting(label, get, set, o) {
  const inp = el("input", { type: "number", step: "any" });
  inp.value = get();
  inp.addEventListener("change", () => {
    const v = Number(inp.value);
    if (inp.value.trim() === "" || !isFinite(v) || (o.min !== undefined && v < o.min) || (o.gt !== undefined && v <= o.gt) || set(v) === false) { inp.value = get(); return; }
    render();
  });
  return el("label", { class: "fld" }, el("span", null, label), inp);
}

function renderBand() {
  const box = $("secBand");
  box.textContent = "";
  box.append(el("h2", null, "New things"));
  const full = chk("full height", () => ui.band.full, on => { ui.band.full = on; renderBand(); });
  const z0 = setting("z0 (m)", () => ui.band.z0, v => { if (v >= ui.band.z1) return false; ui.band.z0 = v; }, { min: 0 });
  const z1 = setting("z1 (m)", () => ui.band.z1, v => { if (v <= ui.band.z0) return false; ui.band.z1 = v; }, { min: 0 });
  for (const f of [z0, z1]) f.querySelector("input").disabled = ui.band.full;
  const gridSteps = [0.25, 0.5, 1, 2, 5];
  if (!gridSteps.includes(S.grid)) gridSteps.push(S.grid);
  const gridSel = el("select", null, gridSteps.map(g => el("option", { value: g }, g + " m")));
  gridSel.value = String(S.grid);
  gridSel.addEventListener("change", () => { S.grid = Number(gridSel.value); render(); });
  const mazeCell = setting("maze cell (m)", () => S.maze.cell, v => { S.maze.cell = v; }, { gt: 0 });
  if (Object.keys(S.maze.cells).length) {
    mazeCell.querySelector("input").disabled = true;
    mazeCell.title = "Clear the maze to change the cell size";
  }
  box.append(full, el("div", { class: "grid2", style: "margin-top:4px" }, z0, z1,
    setting("drone / waypoint height (m)", () => ui.alt, v => { ui.alt = v; }, { min: 0 }),
    setting("wall thickness (m)", () => ui.thick, v => { ui.thick = v; }, { gt: 0 }),
    mazeCell, el("label", { class: "fld" }, el("span", null, "grid step"), gridSel)),
    chk("snap to grid", () => ui.snap, on => { ui.snap = on; }),
    el("div", { class: "row" },
      el("button", { onclick: mazeBorder, title: "Switch on every cell along the edge of the world" }, "Maze border"),
      el("button", { onclick: mazeClear }, "Clear maze")));
}
function mazeBorder() {
  mutate(() => {
    const nx = Math.ceil(S.world.width / S.maze.cell), ny = Math.ceil(S.world.height / S.maze.cell);
    for (let i = 0; i < nx; i++) for (let j = 0; j < ny; j++) {
      if (i === 0 || j === 0 || i === nx - 1 || j === ny - 1) S.maze.cells[cellKey(i, j)] = setBand({}, ui.band);
    }
  });
  renderBand();
}
function mazeClear() {
  if (!Object.keys(S.maze.cells).length) return;
  mutate(() => { S.maze.cells = {}; });
  renderBand();
}

function renderTypes() {
  const box = $("secTypes"), name = ui.type, t = S.types[name];
  box.textContent = "";
  box.append(el("h2", null, "Drone types"));
  const names = Object.keys(S.types);
  const sel = el("select", null, names.map(n => el("option", { value: n }, n)));
  sel.value = name;
  sel.addEventListener("change", () => { ui.type = sel.value; renderTypes(); });
  box.append(el("div", { class: "row", style: "margin-top:0" }, sel,
    el("button", { onclick: addType, title: "A copy of this type" }, "Add"),
    el("button", { onclick: delType, disabled: names.length < 2 }, "Delete")));
  box.append(txt("name", () => ui.type, v => {
    if (!v || v === ui.type || S.types[v]) return false;
    const out = {};
    for (const k of Object.keys(S.types)) out[k === ui.type ? v : k] = S.types[k];
    S.types = out; S.drones.forEach(d => { if (d.type === ui.type) d.type = v; }); ui.type = v;
  }));
  box.append(pick("commands", [["velocity", "velocity"], ["turn", "turn"]], () => t.commands || "velocity", v => { t.commands = v; }));
  const f = el("div", { class: "grid2", style: "margin-top:4px" });
  for (const [path, lab, ph] of TYPE_FIELDS) {
    f.append(num(lab, () => pathGet(t, path), v => pathSet(t, path, v), { opt: true, min: 0, ph }));
  }
  box.append(f, el("p", { class: "hint" }, "Blank = the engine's default. New drones get the type chosen here."));
}
function addType() {
  mutate(() => {
    let n = 2; while (S.types["type" + n]) n++;
    S.types["type" + n] = clone(S.types[ui.type]); ui.type = "type" + n;
  });
  renderTypes();
}
function delType() {
  if (Object.keys(S.types).length < 2) return;
  if (S.drones.some(d => d.type === ui.type)) { note(`Drones use the type "${ui.type}": change them first.`, true); return; }
  mutate(() => { delete S.types[ui.type]; ui.type = Object.keys(S.types)[0]; });
  renderTypes();
}

// What looks wrong, and whether each drone can get to its waypoints (a 0.5 m grid
// search around the walls that are in the way at the waypoint's height).
function problems() {
  const out = [];
  if (!S.drones.length) out.push(["bad", "Needs at least one drone."]);
  const obstacles = S.obstacles.concat(mergeCells(true));
  const ceiling = S.world.ceiling, m3 = S.model === 3;
  const blocks = (o, z) => !m3 || (z >= (o.z0 || 0) && z <= (o.z1 === undefined ? ceiling : o.z1));
  for (const d of S.drones) {
    const t = S.types[d.type], z = d.z === undefined ? 5 : d.z;
    if (!t) out.push(["bad", `Drone ${d.id} has no type "${d.type}".`]);
    if (d.x < 0 || d.y < 0 || d.x > S.world.width || d.y > S.world.height) out.push(["warn", `Drone ${d.id} starts outside the world.`]);
    else if (obstacles.some(o => blocks(o, z) && contains(o, [d.x, d.y]))) out.push(["warn", `Drone ${d.id} starts inside an obstacle.`]);
  }
  for (const w of S.waypoints) {
    if (!S.drones.some(d => d.id === w.drone)) out.push(["bad", `A waypoint belongs to drone ${w.drone}, which does not exist.`]);
    const z = w.z === undefined ? 5 : w.z;
    if (obstacles.some(o => blocks(o, z) && contains(o, [w.x, w.y]))) out.push(["warn", `A waypoint of drone ${w.drone} is inside an obstacle.`]);
  }
  for (const d of S.drones) {
    if (!S.waypoints.some(w => w.drone === d.id) && !S.coverage) out.push(["warn", `Drone ${d.id} has no waypoint.`]);
  }
  return out.concat(pathProblems(obstacles, blocks));
}
function pathProblems(obstacles, blocks) {
  const res = 0.5, nx = Math.ceil(S.world.width / res), ny = Math.ceil(S.world.height / res), out = [];
  if (nx * ny > 160000 || !S.waypoints.length) return out;
  const gridFor = new Map();
  const blockedGrid = (z, clear) => {
    const key = z + "|" + clear;
    if (gridFor.has(key)) return gridFor.get(key);
    const g = new Uint8Array(nx * ny), live = obstacles.filter(o => blocks(o, z));
    for (let j = 0; j < ny; j++) for (let i = 0; i < nx; i++) {
      const p = [(i + 0.5) * res, (j + 0.5) * res];
      if (live.some(o => distTo(o, p) < clear)) g[j * nx + i] = 1;
    }
    gridFor.set(key, g);
    return g;
  };
  for (const d of S.drones) {
    const wps = S.waypoints.filter(w => w.drone === d.id);
    let from = [d.x, d.y];
    const clear = ((S.types[d.type] || {}).radius || 0.3) + 0.05;
    for (let k = 0; k < wps.length; k++) {
      const w = wps[k], g = blockedGrid(w.z === undefined ? 5 : w.z, clear);
      const cell = p => [Math.min(nx - 1, Math.max(0, Math.floor(p[0] / res))), Math.min(ny - 1, Math.max(0, Math.floor(p[1] / res)))];
      const [si, sj] = cell(from), [ti, tj] = cell([w.x, w.y]);
      // a start or goal that touches a wall is not a verdict here: the box above says so
      const seen = new Uint8Array(nx * ny), queue = [sj * nx + si];
      seen[queue[0]] = 1;
      for (let h = 0; h < queue.length; h++) {
        const c = queue[h], ci = c % nx, cj = (c - ci) / nx;
        for (const [di, dj] of [[1, 0], [-1, 0], [0, 1], [0, -1]]) {
          const ni = ci + di, nj = cj + dj;
          if (ni < 0 || nj < 0 || ni >= nx || nj >= ny) continue;
          const n = nj * nx + ni;
          if (seen[n] || (g[n] && !(ni === ti && nj === tj))) continue;
          seen[n] = 1; queue.push(n);
        }
      }
      if (!seen[tj * nx + ti]) { out.push(["warn", `No clear route for drone ${d.id} to waypoint ${k + 1}.`]); break; }
      from = [w.x, w.y];
    }
  }
  return out;
}
let checkTimer = null;
function renderCheck() {
  clearTimeout(checkTimer);
  checkTimer = setTimeout(() => {
    const box = $("secCheck"), list = problems();
    box.textContent = "";
    box.append(el("h2", null, "Check"));
    if (!list.length) box.append(el("div", { class: "ok" }, "✓ Looks ready to export."));
    for (const [kind, text] of list) box.append(el("div", { class: kind }, (kind === "bad" ? "✕ " : "▲ ") + text));
  }, 120);
}

function renderCounts() {
  const n = Object.keys(S.maze.cells).length;
  $("counts").textContent = `${S.obstacles.length + n ? S.obstacles.length + " obstacles" : "no obstacles"}${n ? " + " + n + " maze cells" : ""} · ${S.drones.length} drones · ${S.waypoints.length} waypoints`;
}

function renderSide() {
  renderWorld(); renderBand(); renderTypes(); renderSel(); renderCheck(); renderCounts();
  syncDroneSelect();
}

function renderTools() {
  const nav = $("tools");
  nav.textContent = "";
  for (const [group, tools] of TOOLS) {
    nav.append(el("h2", null, group));
    for (const [id, name, key] of tools) {
      nav.append(el("button", { id: "tool-" + id, "data-tool": id, "aria-pressed": id === ui.tool ? "true" : "false", onclick: () => setTool(id), title: `${name} (${key})` }, el("span", null, name), el("kbd", null, key)));
    }
    if (group === "Place") {
      const s = el("select", { id: "droneSel", title: "The drone new waypoints belong to" });
      nav.append(el("h2", null, "Waypoints for"), s);
      s.addEventListener("change", () => { ui.drone = Number(s.value); render(); });
    }
  }
}
function syncDroneSelect() {
  const s = $("droneSel");
  if (!s) return;
  s.textContent = "";
  S.drones.forEach(d => s.append(el("option", { value: d.id }, "drone " + d.id)));
  s.value = String(ui.drone);
  s.disabled = !S.drones.length;
}
function setTool(id) {
  ui.tool = id; ui.draft = null;
  for (const b of document.querySelectorAll("#tools button")) b.setAttribute("aria-pressed", String(b.dataset.tool === id));
  for (const [, tools] of TOOLS) for (const t of tools) if (t[0] === id) $("hint").textContent = t[3];
  cv.style.cursor = id === "select" ? "default" : "crosshair";
  render();
}

// --- banners, files ----------------------------------------------------------------------

function showBox(id, text) {
  const box = $(id);
  box.hidden = !text;
  box.querySelector("span").textContent = text || "";
}
function note(text, isError) {
  if (isError) showBox("errorBox", text); else showBox("noteBox", text);
}
for (const id of ["errorBox", "noteBox"]) $(id).querySelector("button").addEventListener("click", () => showBox(id, ""));

function changed() {
  syncDroneSelect(); renderCheck(); renderCounts(); render();
  $("bUndo").disabled = !undoStack.length; $("bRedo").disabled = !redoStack.length;
}
function rebuildAll() {
  renderSide(); changed(); fit();
  $("fileName").textContent = ui.fileName;
}

function importText(text, fileName) {
  let doc;
  try { doc = fromScenario(JSON.parse(text)); }
  catch (e) { note(`Could not open ${fileName || "the file"}: ${e.message}`, true); return false; }
  pushUndo();
  replaceState(doc, false);
  ui.fileName = fileName || "";
  showBox("errorBox", "");
  note(`Opened ${fileName || "scenario"}: ${S.obstacles.length + Object.keys(S.maze.cells).length} obstacle cells/shapes, ${S.drones.length} drones.`);
  rebuildAll();
  return true;
}
function download() {
  const text = exportText();
  const a = el("a", { href: URL.createObjectURL(new Blob([text], { type: "application/json" })), download: S.name + ".json" });
  document.body.append(a); a.click(); a.remove();
  note(`Exported ${S.name}.json. Check it with: python -c "from aeroweave.scenario import load_scenario; load_scenario('${S.name}.json')"`);
}
$("bNew").addEventListener("click", () => {
  if ((S.obstacles.length || S.drones.length || Object.keys(S.maze.cells).length) && !confirm("Start a new world? (Undo can bring the old one back.)")) return;
  pushUndo(); replaceState(newState(), false); ui.fileName = ""; rebuildAll();
});
$("bImport").addEventListener("click", () => $("fileIn").click());
$("fileIn").addEventListener("change", async e => {
  const f = e.target.files[0];
  if (f) importText(await f.text(), f.name);
  e.target.value = "";
});
$("bExport").addEventListener("click", download);
$("bUndo").addEventListener("click", undo);
$("bRedo").addEventListener("click", redo);
$("bFit").addEventListener("click", fit);
document.addEventListener("dragover", e => { e.preventDefault(); document.body.classList.add("dragging"); });
document.addEventListener("dragleave", e => { if (!e.relatedTarget) document.body.classList.remove("dragging"); });
document.addEventListener("drop", async e => {
  e.preventDefault(); document.body.classList.remove("dragging");
  const f = e.dataTransfer && e.dataTransfer.files[0];
  if (f) importText(await f.text(), f.name);
});

// --- theme ------------------------------------------------------------------------------------

const systemDark = window.matchMedia("(prefers-color-scheme: dark)");
function applyTheme() {
  const dark = ui.theme === "dark" || (ui.theme === "auto" && systemDark.matches);
  document.documentElement.dataset.theme = dark ? "dark" : "light";
  $("bTheme").textContent = "Theme: " + ui.theme;
  readColors(); render();
}
try {
  const saved = JSON.parse(localStorage.getItem(PREFS_KEY)) || {};
  if (THEMES.includes(saved.theme)) ui.theme = saved.theme;
} catch (e) { /* no storage */ }
$("bTheme").addEventListener("click", () => {
  ui.theme = THEMES[(THEMES.indexOf(ui.theme) + 1) % THEMES.length];
  try { localStorage.setItem(PREFS_KEY, JSON.stringify({ theme: ui.theme })); } catch (e) { /* not kept */ }
  applyTheme();
});
systemDark.addEventListener("change", () => { if (ui.theme === "auto") applyTheme(); });

// --- start ----------------------------------------------------------------------------------------

new ResizeObserver(() => { resize(); }).observe(cv);
renderTools(); renderSide(); syncDroneSelect(); applyTheme(); setTool("select");
$("bUndo").disabled = true; $("bRedo").disabled = true;
window.addEventListener("load", () => { resize(); fit(); });

window.AwEditor = {
  state: () => S, exportText, exportScenario: () => toScenario(S), importText, problems,
  addType, undo, redo, setTool, fit,
  toScreen: (x, y) => toScreen(x, y),
};

// --- test hook (?test=1): what tests/test_editor.py reads --------------------------------------------

const params = new URLSearchParams(location.search);
if (params.has("test")) {
  const errors = [];
  window.addEventListener("error", e => errors.push(String(e.message)));
  window.addEventListener("unhandledrejection", e => errors.push(String(e.reason)));
  const origError = console.error;
  console.error = (...a) => { errors.push(a.join(" ")); origError.apply(console, a); };
  const report = { errors, loaded: "editor" };
  const finish = () => {
    document.body.append(el("pre", { id: "aw-test", hidden: true }, JSON.stringify(report)));
  };
  const fire = (type, x, y, extra) => {
    const r = cv.getBoundingClientRect(), [sx, sy] = toScreen(x, y);
    cv.dispatchEvent(new PointerEvent(type, Object.assign({ clientX: r.left + sx, clientY: r.top + sy,
      button: 0, pointerId: 7, bubbles: true }, extra || {})));
  };
  const click = (x, y, extra) => { fire("pointerdown", x, y, extra); fire("pointerup", x, y, extra); };
  const drag = (a, b, extra) => { fire("pointerdown", a[0], a[1], extra); fire("pointermove", (a[0] + b[0]) / 2, (a[1] + b[1]) / 2, extra); fire("pointermove", b[0], b[1], extra); fire("pointerup", b[0], b[1], extra); };
  const setField = (container, labelText, value) => {
    const f = [...$(container).querySelectorAll("label.fld")].find(l => l.firstChild.textContent === labelText);
    const inp = f.querySelector("input,select");
    inp.value = value; inp.dispatchEvent(new Event("change"));
  };
  const roundTrip = text => {
    const again = (importText(text, "again.json"), exportText());
    return again === text;
  };
  const run = async () => {
    const open = params.get("open");
    if (open) {
      report.files = {};
      for (const path of open.split(",")) {
        const entry = report.files[path] = {};
        try {
          const text = await (await fetch("../" + path)).text();
          entry.imported = importText(text, path.split("/").pop());
          entry.exported = exportText();
          entry.stable = roundTrip(entry.exported);
          entry.problems = problems().map(p => p.join(": "));
        } catch (e) { entry.error = String(e); }
      }
      return;
    }
    // Draw a world with the mouse, through the same handlers a person uses.
    S.world = { width: 40, height: 30, ceiling: 20 };
    rebuildAll();
    report.view = { w: cv.clientWidth, h: cv.clientHeight };
    setTool("wall"); drag([5, 5], [5, 25]); drag([8, 8], [14, 14]); drag([20, 5], [30, 5], { shiftKey: true });
    setTool("rect"); drag([32, 3], [38, 8]);
    setTool("polygon"); click(16, 20); click(22, 20); click(22, 26); click(16, 26);
    document.dispatchEvent(new KeyboardEvent("keydown", { key: "Enter", bubbles: true }));
    setTool("maze"); drag([24, 12], [30, 12]); click(24, 14); click(24, 14);   // the last click switches that cell off
    setTool("select"); click(35, 5);                                           // picks the rectangle
    report.picked = !!ui.sel && ui.sel.kind === "obstacle";
    document.querySelector("#secSel input[type=checkbox]").click();            // no longer full height
    setField("secSel", "z0 (m)", "1"); setField("secSel", "z1 (m)", "4");
    AwEditor.addType(); setField("secTypes", "max speed (m/s)", "9"); setField("secTypes", "name", "fast");
    ui.type = "quad"; setTool("drone"); drag([3, 3], [10, 3]);
    ui.type = "fast"; click(3, 28);
    ui.drone = 0; setTool("waypoint"); click(36, 25); click(36, 15);
    ui.drone = 1; click(30, 28);
    setTool("wind"); drag([10, 15], [15, 22]);
    setTool("radio"); drag([24, 20], [34, 28]);
    setTool("ground"); click(2, 15);
    setTool("coverage"); drag([6, 4], [18, 12]);
    report.exported = exportText();
    report.stable = roundTrip(report.exported);
    report.problems = problems().map(p => p.join(": "));
    // The same world as a model 2 file: no height keys.
    S.model = 2;
    report.model2 = exportText();
    S.model = 3;
    // undo walks back to the empty world
    let guard = 0;
    while (undoStack.length && guard++ < 500) undo();
    report.afterUndo = { obstacles: S.obstacles.length, drones: S.drones.length, cells: Object.keys(S.maze.cells).length };
    report.afterUndoExport = exportText();
  };
  window.addEventListener("load", () => {
    setTimeout(async () => {
      try { await run(); } catch (e) { errors.push("test script: " + (e.stack || e)); }
      finish();
    }, 300);
  });
}

})();
