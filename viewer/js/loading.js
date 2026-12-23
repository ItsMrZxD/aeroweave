"use strict";
/* ---- Loading ---------------------------------------------------------- */

function showBanner(id, text) {
  const box = $(id);
  box.firstElementChild.textContent = text;
  box.hidden = !text;
}

// entries: [{name, path, get}] from the folder picker or a drop. get() gives
// the File, so nothing is read before it is needed.
async function loadEntries(entries, asSecond) {
  const token = ++loadToken;
  showBanner("errorBox", "");
  try {
    const found = await classify(entries);
    const report = found.experiment || found.search;
    if (report) {
      if (asSecond) {
        throw new Error("that is " + (found.search ? "a search" : "an experiment") +
          " folder; pick a run folder to compare with.");
      }
      const loaded = await (found.search ? readSearch : readExperiment)(report, token);
      if (token === loadToken) (found.search ? installSearch : installExperiment)(loaded);
      return;
    }
    const folders = found.runs;
    if (folders.length > (asSecond ? 1 : 2)) {
      throw new Error("found " + folders.length + " run folders. Open one, or two to compare.");
    }
    const loaded = [];
    for (const f of folders) {
      loaded.push(await readRun(f, token));
      if (token !== loadToken) return;
    }
    const first = asSecond && layers.length ? layers[0].run : null;
    install(first ? [first, loaded[0]] : loaded);
    if (!first) closeExperiment();
  } catch (e) {
    if (token !== loadToken) return;
    showBanner("errorBox", "Could not open: " + e.message);
    $("folderName").textContent = screenName !== "replay" ? exp.name : runNames() || "Nothing loaded";
  }
}

const folderOf = path => path.slice(0, Math.max(0, path.lastIndexOf("/")));
const isInside = (folder, root) => root === "" || folder === root || folder.startsWith(root + "/");

// Folder path -> {file name -> entry} for everything that looks like a run.
function runFolders(entries) {
  const folders = new Map(), boxes = [];
  for (const entry of entries) {
    if (inBlackbox(entry.name, entry.path)) { boxes.push(entry); continue; }
    if (!RUN_FILES.includes(entry.name)) continue;
    const folder = folderOf(entry.path);
    if (!folders.has(folder)) folders.set(folder, { folder, files: {}, blackbox: new Map() });
    folders.get(folder).files[entry.name] = entry;
  }
  for (const entry of boxes) {
    const run = folders.get(folderOf(folderOf(entry.path)));
    if (run) run.blackbox.set(entry.name, entry);
  }
  return [...folders.values()];
}

// A file of the black-box recorder: <run>/blackbox/<file>.
const inBlackbox = (name, path) => BLACKBOX_FILE.test(name) && /(^|\/)blackbox$/.test(folderOf(path));

async function classify(entries) {
  const rootsOf = file => entries.filter(e => e.name === file).map(e => folderOf(e.path));
  let reports = [
    ...rootsOf("summary.json").map(root => ({ kind: "experiment", root, names: EXP_FILES })),
    ...rootsOf("curves.json").map(root => ({ kind: "search", root, names: SEARCH_FILES }))
  ];
  const sensitive = await sensitivityRoot(entries, reports);
  if (sensitive) reports = [sensitive];
  let runs = runFolders(entries);
  const outside = runs.filter(r => !reports.some(x => isInside(r.folder, x.root)));
  if (reports.length && !outside.length) {
    if (reports.length > 1) {
      throw new Error("found " + reports.length + " experiment or search folders. Open just one of them.");
    }
    const { kind, root, names, baseline } = reports[0], files = {};
    // A sensitivity folder has only summary.json (and report.md) of its own: the
    // rest, and the runs it names, are the baseline preset's.
    const folder = baseline ? (root ? root + "/" : "") + baseline : root;
    for (const at of new Set([folder, root])) {
      for (const e of entries) {
        if (folderOf(e.path) === at && names.includes(e.name)) files[e.name] = e;
      }
    }
    return { [kind]: { folder, files, runs } };
  }
  runs = outside;
  if (!runs.length) {
    throw new Error("no run, experiment or search files found. A run folder holds meta.json and frames.jsonl, " +
      "an experiment folder holds summary.json, a search folder holds curves.json.");
  }
  return { runs };
}

// The top of a sensitivity experiment (a summary.json with "sensitivity" and an
// experiment folder per preset inside it), if that is what the reports are.
async function sensitivityRoot(entries, reports) {
  if (reports.length < 2) return null;
  const top = reports.reduce((a, b) => b.root.length < a.root.length ? b : a);
  if (top.kind !== "experiment" || !reports.every(r => isInside(r.root, top.root))) return null;
  const entry = entries.find(e => e.name === "summary.json" && folderOf(e.path) === top.root);
  try {
    const found = JSON.parse(await (await entry.get()).text()).sensitivity;
    return found ? { ...top, baseline: String(found.baseline) } : null;
  } catch (e) {
    return null;
  }
}

async function readRun({ folder, files, blackbox }, token) {
  const missing = ["meta.json", "frames.jsonl"].filter(n => !files[n]);
  if (missing.length) throw new Error((folder ? folder + ": " : "") + "missing " + missing.join(" and ") + ".");
  const read = async name => (await files[name].get()).text();
  const warnings = [];
  $("folderName").textContent = "Loading " + (folder || "run") + " ...";

  let meta;
  try {
    meta = JSON.parse(await read("meta.json"));
  } catch (e) {
    throw new Error("meta.json is broken: " + e.message);
  }
  const scenario = checkMeta(meta);
  if (meta.format !== 1) warnings.push("meta.json has format " + meta.format + ", this viewer knows format 1.");

  const ids = scenario.drones.map(d => d.id).sort((a, b) => a - b);
  const frames = await readFrames(await files["frames.jsonl"].get(), ids, warnings, token, meta.dims === 3);

  let events = [];
  if (files["events.jsonl"]) {
    let bad = 0;
    for (const line of (await read("events.jsonl")).split("\n")) {
      if (!line.trim()) continue;
      try {
        const e = JSON.parse(line);
        if (!Number.isFinite(e.t) || typeof e.type !== "string") throw new Error("bad event");
        events.push(e);
      } catch (e) { bad++; }
    }
    if (bad) warnings.push("events.jsonl: skipped " + bad + " broken line(s).");
    events.sort((a, b) => a.t - b.t);
  } else {
    warnings.push("No events.jsonl: no event markers, reached waypoints are not shown.");
  }

  let metrics = null;
  if (files["metrics.json"]) {
    try {
      metrics = JSON.parse(await read("metrics.json"));
    } catch (e) {
      warnings.push("metrics.json is broken: " + e.message);
    }
  }

  let failures = null;
  if (files["explanations.json"]) {
    try {
      const x = JSON.parse(await read("explanations.json"));
      if (!x || !Array.isArray(x.failures)) throw new Error("no failures list");
      failures = x.failures.filter(f => f && Number.isFinite(f.t));
      if (Array.isArray(x.warnings)) warnings.push(...x.warnings.map(w => "explanations.json: " + w));
    } catch (e) {
      warnings.push("explanations.json is broken: " + e.message);
    }
  }
  const bb = await readBlackboxIndex(blackbox, warnings);

  // A scenario with a world.file: the world file's meshes and voxels (docs/guide.md).
  let worldFile = null, voxels = null, footprint = null;
  if (files["world.json"]) {
    try {
      worldFile = JSON.parse(await read("world.json"));
      voxels = window.AwView3D ? AwView3D.decodeVoxels(worldFile) : null;
      footprint = voxels ? AwView3D.voxelFootprint(voxels) : null;
    } catch (e) {
      worldFile = null;
      warnings.push("world.json is broken: " + e.message);
    }
  } else if (scenario.world && scenario.world.file) {
    warnings.push("This run uses the world file " + scenario.world.file + " but has no world.json: its walls are not drawn.");
  }

  // Detections (P4b) and tracks (P4c), indexed by frame for the draw loop. Each is
  // null when the run has no such file, so the layer chip only shows for defense runs.
  const readLines = async fname => {
    const out = [];
    if (!files[fname]) return null;
    for (const line of (await read(fname)).split("\n")) {
      if (line.trim()) { try { out.push(JSON.parse(line)); } catch (e) { /* skip */ } }
    }
    return out;
  };
  const byFrame = (lines, pick) => {
    if (!lines) return null;
    const out = Array.from({ length: frames.count }, () => []);
    if (!frames.count) return out;
    let fi = 0;
    for (const line of lines) {
      if (!Number.isFinite(line.t)) continue;
      while (fi + 1 < frames.count &&
             Math.abs(frames.t[fi + 1] - line.t) <= Math.abs(frames.t[fi] - line.t)) fi++;
      for (const item of pick(line)) out[fi].push(item);
    }
    return out;
  };
  const detections = byFrame(await readLines("detections.jsonl"), d => [d]);
  const tracks = byFrame(await readLines("tracks.jsonl"),
                         line => Array.isArray(line.tracks) ? line.tracks : []);

  // The margin of a checked requirement over time (P5c), negative while violated.
  const margins = await readLines("robustness.jsonl");
  const robustness = margins && margins.some(m => Number.isFinite(m.t) && Number.isFinite(m.rho))
    ? margins.filter(m => Number.isFinite(m.t)) : null;

  // Injected spans and the A/B difference (P5e). Both files are optional.
  const readOptional = async (fname, ok) => {
    if (!files[fname]) return null;
    try {
      const x = JSON.parse(await read(fname));
      if (!x || x.format !== 1 || !ok(x)) throw new Error("unknown format");
      return x;
    } catch (e) {
      warnings.push(fname + " is broken: " + e.message);
      return null;
    }
  };
  const timed = x => Number.isFinite(x.start) && Number.isFinite(x.end);
  const spanFile = await readOptional("fault_spans.json", x => Array.isArray(x.spans));
  const faultSpans = spanFile && spanFile.spans.filter(x => x && timed(x));
  const diff = await readOptional("diff.json", x => Array.isArray(x.spans) && !!x.paths);

  const name = folder || String(scenario.name || "run");
  const run = buildRun(name, meta, scenario, ids, frames, events, metrics, warnings);
  return Object.assign(run, { failures, bb, worldFile, voxels, footprint, detections, tracks, robustness, faultSpans, diff });
}

function checkMeta(meta) {
  const fail = what => { throw new Error("meta.json is broken: " + what + "."); };
  const s = meta && meta.scenario;
  if (!s) fail("no scenario");
  if (!s.world || !(s.world.width > 0) || !(s.world.height > 0)) fail("scenario.world needs a width and height above 0");
  if (!Array.isArray(s.drones) || !s.drones.length || !s.drones.every(d => d && Number.isInteger(d.id))) {
    fail("scenario.drones must be a list of drones with ids");
  }
  return s;
}

// Reads the file in chunks, once, into flat typed arrays. "tall": a 3D run. Its
// rows are cut down to the 2D ones, and the heights are kept next to them.
async function readFrames(file, ids, warnings, token, tall) {
  const n = ids.length;
  const index = new Map(ids.map((id, i) => [id, i]));
  let cap = 1024, count = 0, lineNo = 0, hasObs = false;
  let t = new Float64Array(cap);
  let data = new Float32Array(cap * n * FIELDS);
  let status = new Uint8Array(cap * n).fill(ABSENT);
  let obs = new Float32Array(cap * n * 2).fill(NaN);
  let obsMotion = new Float32Array(cap * n * 3).fill(NaN);     // observed vx, vy, heading
  let battery = new Float32Array(cap * n).fill(NaN);
  let hasBattery = false;
  let z = tall ? new Float32Array(cap * n) : null;
  let obsZ = tall ? new Float32Array(cap * n).fill(NaN) : null;
  const ranges = [];           // per frame: by drone index a Float32Array, NaN = dead beam
  const notes = [];            // per frame: {drone id: {key: value}}, only with record_notes

  function grow() {
    cap *= 2;
    const t2 = new Float64Array(cap); t2.set(t); t = t2;
    const d2 = new Float32Array(cap * n * FIELDS); d2.set(data); data = d2;
    const s2 = new Uint8Array(cap * n).fill(ABSENT); s2.set(status); status = s2;
    const o2 = new Float32Array(cap * n * 2).fill(NaN); o2.set(obs); obs = o2;
    const b2 = new Float32Array(cap * n).fill(NaN); b2.set(battery); battery = b2;
    const m2 = new Float32Array(cap * n * 3).fill(NaN); m2.set(obsMotion); obsMotion = m2;
    if (!tall) return;
    const z2 = new Float32Array(cap * n); z2.set(z); z = z2;
    const oz2 = new Float32Array(cap * n).fill(NaN); oz2.set(obsZ); obsZ = oz2;
  }

  function addLine(line, isTail) {
    lineNo++;
    if (!line.trim()) return;
    let f;
    try {
      f = JSON.parse(line);
    } catch (e) {
      // A run that was killed can leave half a last line.
      if (isTail && count > 0) {
        warnings.push("frames.jsonl: last line is cut off and was ignored.");
        return;
      }
      throw new Error("frames.jsonl line " + lineNo + " is broken: " + e.message);
    }
    const bad = what => { throw new Error("frames.jsonl line " + lineNo + " is broken: " + what + "."); };
    if (!f || !Number.isFinite(f.t) || !Array.isArray(f.truth)) bad("needs t and truth");
    if (count && f.t < t[count - 1]) bad("time goes backwards");
    if (count === cap) grow();
    t[count] = f.t;
    for (let row of f.truth) {
      const least = tall ? 10 : 7;
      if (!Array.isArray(row) || row.length < least) bad("a truth row needs " + least + " values");
      const i = index.get(row[0]);
      if (i === undefined) bad("drone id " + row[0] + " is not in the scenario");
      const slot = count * n + i;
      status[slot] = row[1];
      if (tall) {        // [id, status, x, y, z, vx, vy, vz, heading, tilt, battery]
        if (!Number.isFinite(row[4])) bad("truth values must be numbers");
        z[slot] = row[4];
        row = [row[0], row[1], row[2], row[3], row[5], row[6], row[8], row[10]];
      }
      for (let k = 0; k < FIELDS; k++) {
        if (!Number.isFinite(row[k + 2])) bad("truth values must be numbers");
        data[slot * FIELDS + k] = row[k + 2];
      }
      if (Number.isFinite(row[7])) { battery[slot] = row[7]; hasBattery = true; }
    }
    if (Array.isArray(f.ranges)) {
      for (const row of f.ranges) {
        const i = Array.isArray(row) ? index.get(row[0]) : undefined;
        if (i === undefined) continue;
        if (!ranges[count]) ranges[count] = [];
        ranges[count][i] = Float32Array.from(row.slice(1), v => Number.isFinite(v) && v >= 0 ? v : NaN);
      }
    }
    if (f.notes && typeof f.notes === "object") notes[count] = f.notes;
    if (Array.isArray(f.obs)) {
      for (let row of f.obs) {
        const i = Array.isArray(row) ? index.get(row[0]) : undefined;
        if (i === undefined) continue;
        if (tall) {      // [id, flags, x, y, z, vx, vy, vz, heading, altitude]
          if (row[1] & OBS_POSITION && Number.isFinite(row[4])) obsZ[count * n + i] = row[4];
          row = [row[0], row[1], row[2], row[3], row[5], row[6], row[8]];
        }
        const m = (count * n + i) * 3;
        if (row[1] & OBS_VELOCITY && Number.isFinite(row[4]) && Number.isFinite(row[5])) {
          obsMotion[m] = row[4];
          obsMotion[m + 1] = row[5];
        }
        if (row[1] & OBS_HEADING && Number.isFinite(row[6])) obsMotion[m + 2] = row[6];
        if (!(row[1] & OBS_POSITION)) continue;
        obs[(count * n + i) * 2] = row[2];
        obs[(count * n + i) * 2 + 1] = row[3];
        hasObs = true;
      }
    }
    count++;
  }

  const reader = file.stream().pipeThrough(new TextDecoderStream()).getReader();
  let rest = "";
  for (;;) {
    const { value, done } = await reader.read();
    if (done || token !== loadToken) break;
    const lines = (rest + value).split("\n");
    rest = lines.pop();
    for (const line of lines) addLine(line, false);
    $("folderName").textContent = "Loading frames: " + count + " ...";
  }
  if (rest) addLine(rest, true);
  if (!count) throw new Error("frames.jsonl has no frames.");
  return {
    count, t: t.subarray(0, count), data, status, obs: hasObs ? obs : null, obsMotion,
    battery: hasBattery ? battery.subarray(0, count * n) : null, ranges: ranges.length ? ranges : null,
    notes: notes.length ? notes : null,
    z: tall ? z.subarray(0, count * n) : null, obsZ: tall ? obsZ.subarray(0, count * n) : null
  };
}

function buildRun(name, meta, scenario, ids, frames, events, metrics, warnings) {
  const types = scenario.drone_types || {};
  const byId = new Map(scenario.drones.map(d => [d.id, d]));
  const typeNames = ids.map(id => String(byId.get(id).type || "drone"));
  const droneTypes = ids.map(id => types[byId.get(id).type] || {});
  const radius = droneTypes.map(type => type.radius > 0 ? type.radius : 0.3);
  const turn = droneTypes.map(type => type.commands === "turn");
  const obstacles = readObstacles(scenario.obstacles, warnings);

  const waypoints = [];
  const perDrone = new Map();
  for (const w of (scenario.mission && scenario.mission.waypoints) || []) {
    const order = perDrone.get(w.drone) || 0;
    perDrone.set(w.drone, order + 1);
    waypoints.push({ drone: w.drone, x: w.x, y: w.y, z: w.z, radius: w.radius > 0 ? w.radius : 1, order,
      reachedAt: Infinity });
  }
  for (const e of events) {
    if (e.type !== "goal_reached") continue;
    const w = waypoints.find(p => p.drone === e.drone && p.order === Math.round(e.value));
    if (w) w.reachedAt = Math.min(w.reachedAt, e.t);
  }

  const rangeSpec = droneTypes.map(type => {
    const s = type.sensors || {}, r = s.range || {};
    // 3D range finders: rows at other elevations, and a beam down and up.
    const key = name => [type, s, r].map(o => o[name]).find(v => v !== undefined);
    const rows = key("range_rows");
    return { fov: r.fov > 0 ? r.fov : 6.2832, max: r.max_range > 0 ? r.max_range : 20,
      rows: Array.isArray(rows) && rows.length ? rows : [0], down: !!key("range_down"), up: !!key("range_up") };
  });
  const neighbourRange = droneTypes.map(type => {
    const r = type.sensors && type.sensors.neighbour_range;
    return r > 0 ? r : 0;
  });
  const radioRange = droneTypes.map(type => {
    const r = type.radio && type.radio.range;
    return r > 0 ? r : 0;
  });
  const hasRangeFinder = droneTypes.some(type => type.sensors && type.sensors.range);
  const lost = new Map();      // drone id -> its first drone_lost event
  for (const e of events) {
    if (e.type === "drone_lost" && !lost.has(e.drone)) lost.set(e.drone, e);
  }
  // A battery that never drains is recorded as full all the time: no bar for it.
  const showBattery = !!frames.battery && (droneTypes.some(type => type.battery) ||
    frames.battery.some(v => v < 0.999));

  const dims = meta.dims === 3 ? 3 : 2;
  return Object.assign({ name, meta, scenario, dims, ids, radius, turn, obstacles, waypoints, events, metrics, warnings,
    rangeSpec, neighbourRange, radioRange, hasRangeFinder, typeNames, lost, showBattery,
    faults: readFaults(events, ids, frames.t[frames.count - 1]) },
    readConditions(scenario, warnings), frames);
}

// Wind, jamming zones, ground station and coverage area from the scenario.
function readConditions(scenario, warnings) {
  const isVector = v => Array.isArray(v) && Number.isFinite(v[0]) && Number.isFinite(v[1]);
  const zones = (list, label) => {
    const out = [];
    for (const zone of Array.isArray(list) ? list : []) {
      const points = zone && zone.shape ? readObstacles([zone.shape], [])[0] : undefined;
      if (points) out.push({ points, zone });
    }
    if (Array.isArray(list) && out.length < list.length) {
      warnings.push(label + ": skipped " + (list.length - out.length) + " zone(s) the viewer cannot read.");
    }
    return out;
  };
  const w = scenario.wind || {}, g = scenario.ground;
  const area = scenario.mission && scenario.mission.coverage && scenario.mission.coverage.area;
  // Protected zones (docs/guide.md): box -> rect, disc -> a polygon ring.
  const ceiling = scenario.world && Number.isFinite(scenario.world.ceiling) ? scenario.world.ceiling : Infinity;
  const ring = z => Array.from({ length: 48 }, (_, k) =>
    [z.x + z.r * Math.cos(k / 48 * 2 * Math.PI), z.y + z.r * Math.sin(k / 48 * 2 * Math.PI)]);
  const protectedZones = (Array.isArray(scenario.zones) ? scenario.zones : []).map(z => {
    const points = z.shape === "disc" && Number.isFinite(z.r) && z.r > 0 ? ring(z)
      : z.shape === "box" ? readObstacles([{ type: "rect", x: z.x, y: z.y, w: z.w, h: z.h }], [])[0]
      : undefined;
    return points ? { points, zone: { id: z.id, z0: Number.isFinite(z.z0) ? z.z0 : 0,
      z1: Number.isFinite(z.z1) ? z.z1 : ceiling } } : null;
  }).filter(Boolean);
  const ordered = (Array.isArray(scenario.drones) ? [...scenario.drones] : []).sort((a, b) => a.id - b.id);
  const roles = ordered.map(d => d && d.team || null);
  return {
    wind: isVector(w.steady) && (w.steady[0] || w.steady[1]) ? w.steady : null,
    windZones: zones(w.zones, "scenario.wind.zones").filter(z => isVector(z.zone.wind)),
    jamZones: zones(scenario.radio_zones, "scenario.radio_zones"),
    protectedZones, roles, hasTeams: roles.some(Boolean),
    sensors: (Array.isArray(scenario.sensors) ? scenario.sensors : []).filter(
      s => s && Number.isFinite(s.x) && Number.isFinite(s.y)),
    ground: g ? { x: Number(g.x) || 0, y: Number(g.y) || 0, range: g.range > 0 ? g.range : 150 } : null,
    coverage: area && [area.x, area.y, area.w, area.h].every(Number.isFinite) ? area : null
  };
}

const faultName = e => String(e.fault || FAULT_NAMES[e.value] || "code " + e.value);
const spaced = name => name.replace(/_/g, " ");

// Metrics that need more than their key: a unit, or words. The rest stay close to
// the key, which is what rules and result files use.
const METRIC_UNITS = {
  sim_time: "s", time_to_finish: "s", min_separation: "m", path_length_mean: "m", path_length_total: "m",
  path_smoothness: "rad/m", mean_speed: "m/s", aoi_mean: "s", coverage_time_90: "s",
  max_altitude: "m", mean_altitude: "m", wall_time_s: "s"
};
const METRIC_NAMES = { aoi_mean: "age of information", coverage_time_90: "time to 90% coverage", wall_time_s: "wall time" };
const metricName = key => METRIC_NAMES[key] || spaced(key);
const metricTitle = key => metricName(key) + (METRIC_UNITS[key] ? " (" + METRIC_UNITS[key] + ")" : "");

// One {i, drone, name, start, end} per fault on a drone. Without a fault_end
// it lasts until the drone is lost or the run ends.
function readFaults(events, ids, endTime) {
  const faults = [], open = new Map();
  for (const e of events) {
    const i = ids.indexOf(e.drone);
    if (i < 0) continue;
    const key = i + " " + faultName(e);
    if (e.type === "fault") {
      if (open.has(key)) continue;       // started again while active
      const f = { i, drone: e.drone, name: faultName(e), start: e.t, end: endTime, ongoing: true };
      open.set(key, f);
      faults.push(f);
    } else if (e.type === "fault_end") {
      const f = open.get(key);
      if (!f) continue;
      if (f.ongoing) { f.end = e.t; f.ongoing = false; }
      open.delete(key);
    } else if (e.type === "drone_lost") {
      for (const f of open.values()) {
        if (f.i === i && f.ongoing) { f.end = e.t; f.ongoing = false; }
      }
    }
  }
  return faults;
}

// Returns every obstacle as a list of [x, y] corners.
function readObstacles(list, warnings) {
  if (list === undefined || list === null) return [];
  const all = Array.isArray(list) ? list : [list];
  const shapes = [];
  for (const o of all) {
    if (o && o.type === "rect" && [o.x, o.y, o.w, o.h].every(Number.isFinite) && o.w > 0 && o.h > 0) {
      shapes.push([[o.x, o.y], [o.x + o.w, o.y], [o.x + o.w, o.y + o.h], [o.x, o.y + o.h]]);
    } else if (o && o.type === "polygon" && Array.isArray(o.points) && o.points.length >= 3 &&
      o.points.every(p => Array.isArray(p) && Number.isFinite(p[0]) && Number.isFinite(p[1]))) {
      shapes.push(o.points);
    }
  }
  if (shapes.length < all.length) {
    warnings.push("scenario.obstacles: skipped " + (all.length - shapes.length) + " obstacle(s) the viewer cannot read.");
  }
  return shapes;
}

const runNames = () => layers.map(l => l.run.label || l.run.name).join("  vs  ");
const labelled = (k, text) => layers.length > 1 ? TAGS[k] + ": " + text : text;

function makeLayer(loaded) {
  loaded.hits = collisionPoints(loaded);
  return { run: loaded, frame: 0, view: null, trailLayer: document.createElement("canvas"),
    trailFrame: -1, trailSaves: [], dashed: false };
}

// Both runs' frame times, so one slider drives both.
function mergeTimes(lists) {
  if (lists.length === 1) return lists[0];
  const all = lists.flatMap(t => Array.from(t)).sort((a, b) => a - b);
  return all.filter((t, i) => !i || t - all[i - 1] > 1e-6);
}

function install(runs) {
  setPlaying(false);
  layers = runs.map(makeLayer);
  const compare = layers.length > 1;
  document.body.classList.toggle("compare", compare);
  timeline = mergeTimes(runs.map(r => r.t));
  pos = 0;
  playTime = timeline[0];
  selectedId = runs[0].ids[0];
  openFailure = null;
  currentRow = -2;
  faultKey = undefined;
  Object.assign(camera, { zoom: 1, dx: 0, dy: 0 });
  setFollow(false);
  use(layers[0]);

  $("dropHint").hidden = true;
  const warnings = layers.flatMap((l, k) => l.run.warnings.map(w => labelled(k, w)));
  if (compare) {
    const [a, b] = runs.map(r => r.scenario);
    if (a.name !== b.name || a.world.width !== b.world.width || a.world.height !== b.world.height) {
      warnings.push("The two runs use different scenarios (" + a.name + " / " + b.name + ").");
    }
  }
  showBanner("warnBox", warnings.join("\n"));
  showBanner("reproBox", reproText());
  const ids = [...new Set(runs.flatMap(r => r.ids))].sort((a, b) => a - b);
  fillLayers(ids.length <= 20);     // many id labels clutter the map
  $("droneSelect").replaceChildren(new Option("No drone selected", ""), ...ids.map(id => new Option("Drone " + id, id)));
  $("droneSelect").value = selectedId;
  $("slider").max = timeline.length - 1;
  $("slider").value = 0;
  for (const id of ["slider", "playBtn", "backBtn", "fwdBtn", "droneSelect", "fleetFilter"]) $(id).disabled = false;
  $("mapTools").hidden = false;

  fillRunInfo();
  fillMetrics();
  fillEventList();
  fillFailures();
  fillNoteKeys();
  fillFleet();
  fillDroneEvents();
  setTab("run");
  layoutFaults();
  resetCharts();
  showScreen("replay");
  setMaps();
}

// meta.reproducible is false after a run timeout or with the compute budget in
// "skip" mode. Older runs do not have the key.
function reproText() {
  return layers.map((l, k) => {
    if (l.run.meta.reproducible !== false) return "";
    const late = (l.run.metrics || {}).end_reason === "timeout";
    return labelled(k, "Not reproducible: " + (late ? "this run hit its wall-clock timeout"
      : "which commands counted depended on this PC's speed") + ", so running it again may give another result.");
  }).filter(Boolean).join("\n");
}

// Which layers go on which canvas.
function setMaps() {
  const overlay = layers.length > 1 && $("modeSelect").value === "overlay";
  layers.forEach((l, k) => { l.dashed = overlay && k > 0; });
  const groups = overlay ? [layers] : layers.map(l => [l]);
  const wraps = [...$("maps").querySelectorAll(".mapWrap")];
  wraps[1].hidden = groups.length < 2;
  maps = groups.map((group, k) => ({
    canvas: wraps[k].querySelector("canvas"), paths: document.createElement("canvas"),
    layers: group, dirty: true, fit: null, cache: null,
    k, wrap: wraps[k], tall: group.every(l => l.run.dims === 3), view3d: null
  }));
  wraps.forEach((wrap, k) => {
    const label = wrap.querySelector(".mapLabel"), group = groups[k];
    label.hidden = layers.length < 2 || !group;
    if (label.hidden) return;
    label.replaceChildren(...group.flatMap(l => {
      const tag = layers.indexOf(l);
      return [make("span", "tag" + TAGS[tag], TAGS[tag] + (l.dashed ? " (dashed) " : " ")),
        document.createTextNode((l.run.label || l.run.name) + "   ")];
    }));
  });
  maps.forEach(applyViewMode);
  resize();
}

