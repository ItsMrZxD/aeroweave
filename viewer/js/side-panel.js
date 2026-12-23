"use strict";
/* ---- Side panel ------------------------------------------------------- */

// rows: [[cell, cell, ...]], a cell is a value or {text, cls}. Reuses the
// elements so per-frame updates are cheap.
function setTable(table, rows, headed) {
  table.classList.toggle("headed", !!headed);
  while (table.rows.length > rows.length) table.deleteRow(-1);
  rows.forEach((cells, r) => {
    const tr = table.rows[r] || table.insertRow();
    while (tr.cells.length > cells.length) tr.deleteCell(-1);
    cells.forEach((cell, c) => {
      const td = tr.cells[c] || tr.insertCell();
      const o = cell !== null && typeof cell === "object" ? cell : { text: cell };
      const text = o.text === undefined || o.text === null || o.text === "" ? "-" : String(o.text);
      if (td.textContent !== text) td.textContent = text;
      if (td.className !== (o.cls || "")) td.className = o.cls || "";
    });
  });
}

// Turns one list of [label, value] per run into table rows [label, A, B].
function sideBySide(lists) {
  const labels = [...new Set(lists.flatMap(list => list.map(row => row[0])))];
  const lookup = lists.map(list => new Map(list));
  return labels.map(label => [label, ...lookup.map(m => m.get(label))]);
}

function setColumns(table, lists) {
  const rows = sideBySide(lists);
  if (lists.length > 1) rows.unshift([NBSP, { text: "A", cls: "tagA" }, { text: "B", cls: "tagB" }]);
  setTable(table, rows, lists.length > 1);
}

const num = (v, digits) => Number.isFinite(v) ? v.toFixed(digits) : "-";

function fillRunInfo() {
  const cheats = layers.map((l, k) => l.run.meta.cheat ? TAGS[k] : null).filter(Boolean);
  $("cheatBox").hidden = !cheats.length;
  $("cheatBox").textContent = "Cheat mode" + (layers.length > 1 ? " (" + cheats.join(", ") + ")" : "") +
    ": sensors had no noise";
  setColumns($("runInfo"), layers.map(({ run: r }) => {
    const m = r.meta, engine = m.engine || {};
    return [
      ["Scenario", r.scenario.name],
      ["Controller", m.controller],
      ["Seed", m.seed],
      ["Cheat", m.cheat ? "yes" : "no"],
      ["Engine", [[engine.name, engine.version].filter(Boolean).join(" ") +
        (engine.api_version ? " (API " + engine.api_version + ")" : ""),
        "model " + (m.model ?? 1)].filter(Boolean).join(", ")],    // older runs: model 1
      ["Drones", r.ids.length],
      ["Started", typeof m.start_time === "string" ? m.start_time.slice(0, 19).replace("T", " ") : null]
    ];
  }));
}

const VERDICT_CLASSES = { pass: "pass mk", fail: "fail mk cross", error: "error mk square", partial: "partial mk square" };
const verdictClass = v => VERDICT_CLASSES[v] || "mk hollow";

function fillMetrics() {
  const badge = $("verdict"), compare = layers.length > 1;
  $("metricsTitle").textContent = compare ? "Metrics: difference" : "Metrics";
  const notes = layers.map((l, k) => {
    const m = l.run.metrics;
    if (!m) return labelled(k, "No metrics available (the run may not have finished).");
    return Array.isArray(m.failed_rules) && m.failed_rules.length ? labelled(k, m.failed_rules.join("; ")) : "";
  });
  $("metricsNote").textContent = notes.filter(Boolean).join("  ");
  if (compare) {
    badge.hidden = true;
    setTable($("metrics"), diffRows(layers[0].run.metrics || {}, layers[1].run.metrics || {}), true);
    return;
  }
  const m = layers[0].run.metrics;
  badge.hidden = !m;
  if (!m) {
    setTable($("metrics"), []);
    return;
  }
  badge.textContent = capital(String(m.verdict || "unknown"));
  badge.className = "badge " + verdictClass(m.verdict);
  const rows = [
    ["Sim time", num(m.sim_time, 2) + " s"],
    ["Waypoints reached", (m.waypoints_reached ?? "-") + " / " + (m.waypoints_total ?? "-")],
    ["Collisions", m.collisions],
    ["Realtime factor", num(m.realtime_factor, 0) + "x"],
    ["End reason", spaced(String(m.end_reason ?? "-"))],
    ["Controller ms (mean / max)", num(m.controller_ms_mean, 3) + " / " + num(m.controller_ms_max, 3)]
  ];
  // M5 metrics, only in runs that have them.
  for (const key of ["min_separation", "task_completion", "time_to_finish", "path_length_mean",
    "path_smoothness", "mean_speed", "battery_used", "aoi_mean", "budget_overruns"]) {
    if (key in m) rows.push([metricName(key),
      fmt(m[key]) + (METRIC_UNITS[key] && Number.isFinite(m[key]) ? " " + METRIC_UNITS[key] : "") + (overlapAllowed(layers[0].run, key) && Number.isFinite(m[key]) ? " (collisions ignored)" : "")]);
  }
  // Reclassify tag-caused "battery empty" failures as intercepts, so this row
  // agrees with the per-failure panel. Non-defense runs are unchanged.
  const run0 = layers[0].run;
  let causes;
  if (run0 && Array.isArray(run0.failures) && run0.failures.length) {
    const tally = {};
    for (const f of run0.failures) {
      const key = interceptNote(run0, f.drone) ? "intercepted" : (f.primary || "unknown");
      tally[key] = (tally[key] || 0) + 1;
    }
    causes = Object.entries(tally);
  } else {
    causes = Object.entries(m.failure_causes || {});
  }
  if (causes.length) rows.push(["First flagged factors", causes.map(([c, n]) => spaced(c) + " \u00d7 " + n).join(", ")]);
  setTable($("metrics"), rows);
}

function fmt(v) {
  if (v === null || v === undefined) return "-";
  if (typeof v === "boolean") return v ? "yes" : "no";
  if (typeof v !== "number") return String(v);
  if (!Number.isFinite(v)) return "-";
  if (Number.isInteger(v)) return String(v);
  const a = Math.abs(v);
  return a >= 100 ? v.toFixed(1) : a >= 1 ? v.toFixed(2) : a >= 0.001 ? v.toFixed(3) : v.toExponential(1);
}

// With collisions ignored drones may overlap, so a separation can be negative.
// Say so, or it reads like a fault.
const overlapAllowed = (r, key) => key === "min_separation" && r.scenario.collisions === "ignore";

function diffRows(a, b) {
  const scalar = v => v === null || ["number", "boolean", "string"].includes(typeof v);
  const keys = [...new Set([...Object.keys(a), ...Object.keys(b)])]
    .filter(k => k !== "format" && scalar(a[k] ?? null) && scalar(b[k] ?? null));
  // Verdict first, wall-clock values (different on every PC) last.
  const rank = k => k === "verdict" ? 0 : WALL_METRICS.includes(k) ? 2 : 1;
  keys.sort((x, y) => rank(x) - rank(y));
  const rows = [[NBSP, { text: "A", cls: "tagA" }, { text: "B", cls: "tagB" }, "B \u2212 A"]];
  for (const k of keys) {
    const x = a[k] ?? null, y = b[k] ?? null, wall = WALL_METRICS.includes(k);
    const numbers = typeof x === "number" && typeof y === "number";
    const differs = x !== y;
    const delta = numbers ? (differs ? (y > x ? "+" : "") + fmt(y - x) : "0") : differs ? "differs" : "=";
    const cls = wall ? "wall" : differs ? "diff" : "";
    const value = v => ({ text: fmt(v), cls: k === "verdict" ? verdictClass(v) : wall ? "wall" : "" });
    // In the label, so the number columns stay narrow.
    const ignored = TAGS.filter((tag, n) => layers[n] && overlapAllowed(layers[n].run, k));
    const note = ignored.length ? " (collisions ignored" + (ignored.length > 1 ? "" : " in " + ignored[0]) + ")" : "";
    rows.push([metricTitle(k) + note, value(x), value(y), { text: delta, cls }]);
  }
  return rows;
}

function droneRows() {
  if (selected < 0) return [["State", "not in this run"]];
  const slot = frame * run.ids.length + selected, state = droneState(run, selected, frame);
  const id = run.ids[selected];
  const rows = [
    ["Id", id],
    ["Type", run.typeNames[selected]],
    ["Controller", run.meta.controller],
    ["State", { text: state.name + (state.reason ? " (" + state.reason + ")" : ""),
      cls: stateLook(state, activeFaults(run, selected, run.t[frame] + 1e-9).length > 0).mark }]
  ];
  if (run.status[slot] === ABSENT) return rows;
  const x = run.data[slot * FIELDS], y = run.data[slot * FIELDS + 1];
  const mine = run.waypoints.filter(w => w.drone === id);
  const now = run.t[frame] + 1e-9;
  const goal = mine.filter(w => w.reachedAt > now).sort((a, b) => a.order - b.order)[0];
  rows.push(["Waypoints", mine.filter(w => w.reachedAt <= now).length + " / " + mine.length]);
  rows.push(["Goal", goal ? "#" + (goal.order + 1) + " at " + num(goal.x, 2) + ", " + num(goal.y, 2) + " m"
    : mine.length ? "all reached" : "none"]);
  rows.push(["Distance to goal", goal ? num(Math.hypot(goal.x - x, goal.y - y), 2) + " m" : "-"]);
  if (run.battery) rows.push(["Battery", num(run.battery[slot] * 100, 0) + "%"]);
  const faults = activeFaults(run, selected, now).map(f => spaced(f.name)).join(", ");
  rows.push(["Active faults", { text: faults || "none", cls: faults ? "mk c-fault ring" : "" }]);
  return rows;
}

const degrees = a => Math.atan2(Math.sin(a), Math.cos(a)) * 180 / Math.PI;

// True state next to what the drone observed, with the error.
function senseRows() {
  const n = run.ids.length, slot = frame * n + selected;
  if (selected < 0 || run.status[slot] === ABSENT) return [];
  const d = run.data, o = slot * FIELDS;
  const x = d[o], y = d[o + 1], vx = d[o + 2], vy = d[o + 3], heading = d[o + 4];
  const velocity = (a, b) => num(a, 2) + ", " + num(b, 2) + " (" + num(Math.hypot(a, b), 2) + " m/s)";
  const next = frame + 1;
  const when = next < run.count ? obsTime(run, next, selected) : null;
  // Field k of the truth at the moment of the observation, see obsTime.
  const before = (frame * n + selected) * FIELDS, after = (next * n + selected) * FIELDS;
  const truth = k => d[before + k] * (1 - when.a) + d[after + k] * when.a;
  const seen = k => when ? run.obsMotion[(next * n + selected) * 3 + k] : NaN;
  const p = observedNow(selected), error = obsError(run, next, selected);
  const hasVelocity = Number.isFinite(seen(0)), hasHeading = Number.isFinite(seen(2));
  let headingError = NaN;
  if (hasHeading) {
    const turned = Math.atan2(Math.sin(d[after + 4] - d[before + 4]), Math.cos(d[after + 4] - d[before + 4]));
    headingError = Math.abs(degrees(seen(2) - d[before + 4] - when.a * turned));
  }
  return [
    ["Position", num(x, 2) + ", " + num(y, 2) + " m"],
    ["Observed", p ? num(p[0], 2) + ", " + num(p[1], 2) + " m" : "-"],
    ["Position error", error ? num(error.e, 2) + " m" : "-"],
    ["Velocity", velocity(vx, vy)],
    ["Observed", hasVelocity ? velocity(seen(0), seen(1)) : "-"],
    ["Velocity error", hasVelocity ? num(Math.hypot(seen(0) - truth(2), seen(1) - truth(3)), 2) + " m/s" : "-"],
    ["Heading", num(degrees(heading), 1) + " deg"],
    ["Observed", hasHeading ? num(degrees(seen(2)), 1) + " deg" : "-"],
    ["Heading error", hasHeading ? num(headingError, 1) + " deg" : "-"]
  ];
}

function updateDronePanel() {
  setColumns($("droneInfo"), layers.map(l => { use(l); return droneRows(); }));
  // "Observed" appears three times, so these rows are matched by place, not label.
  const lists = layers.map(l => { use(l); return senseRows(); });
  const labels = (lists.find(list => list.length) || []).map(row => row[0]);
  const rows = labels.map((label, k) => [label, ...lists.map(list => list[k] && list[k][1])]);
  if (lists.length > 1 && rows.length) rows.unshift([NBSP, { text: "A", cls: "tagA" }, { text: "B", cls: "tagB" }]);
  setTable($("droneSense"), rows, lists.length > 1);
}

// A frame stores what the controller saw before that step, so the
// observation of the current state is in the next frame.
function observedNow(i) {
  if (!run.obs || frame + 1 >= run.count) return null;
  const o = ((frame + 1) * run.ids.length + i) * 2;
  return Number.isNaN(run.obs[o]) ? null : [run.obs[o], run.obs[o + 1]];
}

// When the observation in frame k was made: one control step before t[k]. If
// not every step was recorded, that is between frames k-1 (a = 0) and k (a = 1).
function obsTime(r, k, i) {
  if (k < 1 || k >= r.count) return null;
  const n = r.ids.length, before = (k - 1) * n + i, after = k * n + i;
  if (r.status[before] === ABSENT) return null;
  const gap = r.t[k] - r.t[k - 1], hz = r.scenario.control_hz;
  const a = hz > 0 && gap > 0 && r.status[after] !== ABSENT ? Math.max(0, 1 - 1 / hz / gap) : 0;
  return { t: r.t[k - 1] + a * gap, a };
}

// Observed minus true position, with the truth interpolated to that moment.
function obsError(r, k, i) {
  const when = r.obs && obsTime(r, k, i);
  if (!when) return null;
  const n = r.ids.length, o = (k * n + i) * 2, before = (k - 1) * n + i, after = k * n + i, a = when.a;
  if (Number.isNaN(r.obs[o])) return null;
  const at = c => r.data[before * FIELDS + c] * (1 - a) + r.data[after * FIELDS + c] * a;
  return { t: when.t, e: Math.hypot(r.obs[o] - at(0), r.obs[o + 1] - at(1)) };
}

