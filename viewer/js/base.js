"use strict";

const RUN_FILES = ["meta.json", "frames.jsonl", "events.jsonl", "metrics.json", "explanations.json", "world.json", "detections.jsonl", "tracks.jsonl",
  "robustness.jsonl", "fault_spans.json", "diff.json"];
const BLACKBOX_FILE = /^(index\.json|d\d+_t[\d.]+\.jsonl)$/;
// Priority order of docs/design.md: breaks ties between equally common causes.
const CAUSES = ["controller_error", "drone_failure", "battery_empty", "missed_neighbour", "gps_error",
  "gps_noisy", "neighbour_error", "messages_lost", "stale_ground_info", "command_not_followed", "budget_overrun",
  "fault_active", "wind", "saw_it_coming", "static_obstacle", "unexplained"];
const EXP_FILES = ["summary.json", "experiment.json", "results.jsonl", "thoroughness.json"];
const SEARCH_FILES = ["curves.json", "search.json", "evaluations.jsonl", "confirm.jsonl", "report.md"];
const METHODS = [["ga", "GA"], ["random", "Random"]];
const METHOD_MARKS = { ga: "c-s1", random: "c-s2 square", invalid: "c-muted hollow" };
const STATUS_NAMES = ["active", "crashed", "landed"];
const ABSENT = 255;          // status of a drone missing from a frame
const OBS_POSITION = 1;
const FIELDS = 5;            // x, y, vx, vy, heading
const MAX_EVENT_ROWS = 2000;
const FAULT_NAMES = ["", "gps_dropout", "gps_noise", "compass_drift", "range_dead_beam", "radio_loss",
  "radio_delay", "ground_link_loss", "motor_weak", "drone_failure", "battery_drain", "gps_jump",
  "range_burst", "baro_drift", "rotor_failure", "rotor_damage"];   // index = AW_FAULT_*
const LOST_NAMES = { 1: "crash", 2: "battery", 3: "failure" };
const LANE = 6;              // fault lane height in px
const MAX_LANES_HEIGHT = 60;
const THUMB = 14;            // slider thumb width in px, must match the CSS
// Event type -> [filter chip, colour token, mark shape].
const EVENT_STYLES = {
  goal_reached: ["goal", "goal", ""], collision: ["collision", "crash", "cross"], end: ["end", "accent", "square"],
  controller_error: ["error", "crash", "square"], fault: ["fault", "fault", "ring"],
  fault_end: ["fault", "fault", "hollow"], drone_lost: ["fault", "crash", "cross"]
};
const eventStyle = type => {
  const [kind, color, shape] = EVENT_STYLES[type] || ["other", "muted", "hollow"];
  return { kind, color, mark: "mk c-" + color + " " + shape };
};
// The filter chips of the events list: [kind, label, mark].
const EVENT_KINDS = [["goal", "Goal reached", "c-goal"], ["collision", "Collision", "c-crash cross"],
  ["fault", "Fault / drone lost", "c-fault ring"], ["end", "End", "c-accent square"],
  ["error", "Controller error", "c-crash square"], ["other", "Other", "c-muted hollow"]];
const FONT = '12px "Segoe UI Variable Text", "Segoe UI", system-ui, sans-serif';
const BOLD = "600 " + FONT;
const THEMES = ["auto", "light", "dark"];
const OBS_VELOCITY = 2;
const OBS_HEADING = 4;
const FLEET_ROW = 22;        // px, must match the CSS
const PAN_MARGIN = 200;      // px of paths drawn beyond the map edges once the camera has moved
const CHUNK = 64;            // frames per bounding box, to skip path parts outside the map
const PREFS_KEY = "aeroweave.viewer";
// Map layers: [key, label, on by default (null = decided per run), does this run have it]
const LAYERS = [
  ["trails", "Trails", true, () => true],
  ["waypoints", "Waypoints / goals", true, r => r.waypoints.length > 0],
  ["ids", "Drone ids", null, () => true],
  ["eachColor", "Colour each drone", false, () => true],
  ["obs", "Observed positions", false, r => !!r.obs],
  ["collisions", "Collision marks", true, r => r.hits.length > 0],
  ["ranges", "Range beams", true, r => !!(r.ranges || (r.bb && r.hasRangeFinder))],
  ["neighbourRange", "Neighbour sensor range", false, r => r.neighbourRange.some(Boolean)],
  ["radioRange", "Radio range", false, r => r.radioRange.some(Boolean)],
  ["saw", "Saw vs true", true, r => !!r.bb],
  ["obstacles", "Obstacles", true, r => r.obstacles.length > 0],
  ["seeThrough", "See-through obstacles (3D)", false, r => r.dims === 3 && r.obstacles.length > 0],
  ["world", "Imported world", true, r => !!r.worldFile],
  ["worldSee", "See-through imported world (3D)", false, r => r.dims === 3 && !!r.worldFile],
  ["worldVoxels", "Collision voxels (3D)", false, r => r.dims === 3 && !!r.worldFile && !!r.worldFile.visual && !!r.voxels],
  ["wind", "Wind", true, r => !!r.wind || r.windZones.length > 0],
  ["jamming", "Jamming zones", true, r => r.jamZones.length > 0],
  ["zones", "Protected zones", true, r => r.protectedZones.length > 0],
  ["teams", "Teams (colour by role)", true, r => r.hasTeams],
  ["sensors", "Sensor coverage", true, r => r.sensors.length > 0],
  ["detections", "Detections", true, r => !!r.detections],
  ["tracks", "Tracks", true, r => !!r.tracks],
  ["ground", "Ground station", true, r => !!r.ground],
  ["baseline", "Baseline path (A/B)", true, r => !!r.diff],
  ["coverage", "Coverage area", true, r => !!r.coverage],
  ["charts", "Charts", true, () => true]
];

const $ = id => document.getElementById(id);
const make = (tag, cls, text) => {
  const el = document.createElement(tag);
  if (cls) el.className = cls;
  if (text !== undefined) el.textContent = text;
  return el;
};
const TAGS = ["A", "B"];
const capital = s => s.charAt(0).toUpperCase() + s.slice(1);
const NBSP = String.fromCharCode(160);   // an empty header cell
const WALL_METRICS = ["controller_ms_mean", "controller_ms_max", "wall_time_s", "realtime_factor"];

// One layer is one run on screen. A map shows one layer, or two in overlay mode.
let layers = [];             // [{run, frame, view, trailLayer, trailFrame, trailSaves, dashed}]
let maps = [];               // [{canvas, paths, layers, dirty, fit, cache}]
// The layer being drawn, set by use():
let L = null, run = null, view = null, frame = 0, selected = -1;

let timeline = [];           // sim times of the slider; both runs share it
let pos = 0;                 // index into timeline
let playing = false;
let playTime = 0;            // sim time while playing
let lastTick = null;
let selectedId = null;       // drone id, the same in both runs; null = none
let theme = {};
let renderQueued = false;
let loadToken = 0;
let eventItems = [];         // [{e, k}] events of all layers in time order
let eventShown = [];         // the ones that pass the filters of the list
const hiddenKinds = new Set();
const systemDark = window.matchMedia("(prefers-color-scheme: dark)");
let eventRows = [];
let currentRow = -2;
let faultKey;                // drone the fault lanes were drawn for; undefined = redraw
let allFaults = [];
let lanes = new Map();
let screenName = "replay";   // or "experiment"
let exp = null;              // the open experiment
let pendingCompare = false;  // the next folder picked becomes run B
let tabName = "run";         // inspector tab
// Shared by both maps: zoom over "fit", and metres off the world centre.
const camera = { zoom: 1, dx: 0, dy: 0, touched: -1e9 };
let follow = false;
const wants3d = [false, false];      // per map: show the 3D view, if its run has one
const views3d = [null, null];        // per map: the AwView3D view, made when first shown

// Panels shown and layer switches, kept between visits.
const prefs = { left: true, events: true, theme: "auto", layers: {} };
try {
  const saved = JSON.parse(localStorage.getItem(PREFS_KEY)) || {};
  if (typeof saved.left === "boolean") prefs.left = saved.left;
  if (typeof saved.events === "boolean") prefs.events = saved.events;
  if (THEMES.includes(saved.theme)) prefs.theme = saved.theme;
  Object.assign(prefs.layers, saved.layers);
} catch (e) { /* no storage: defaults */ }
function savePrefs() {
  try {
    localStorage.setItem(PREFS_KEY, JSON.stringify(prefs));
  } catch (e) { /* not kept */ }
}
const layerBoxes = {};       // layer key -> checkbox
const layerOn = key => layerBoxes[key].checked;

function use(layer) {
  L = layer;
  run = layer.run;
  view = layer.view;
  frame = layer.frame;
  selected = run.ids.indexOf(selectedId);
}

