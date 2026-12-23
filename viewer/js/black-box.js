"use strict";
/* ---- Black box -------------------------------------------------------- */

// Files and entries: docs/design.md. Files are read only
// when their drone is selected.
async function readBlackboxIndex(files, warnings) {
  if (!files || !files.size) return null;
  let index = [];
  if (files.has("index.json")) {
    try {
      const x = JSON.parse(await (await files.get("index.json").get()).text());
      const list = Array.isArray(x) ? x : x.files || x.entries || [];
      index = list.filter(e => e && typeof e.file === "string");
    } catch (e) {
      warnings.push("blackbox/index.json is broken: " + e.message);
    }
  } else {
    warnings.push("No blackbox/index.json: black-box files are not shown.");
  }
  const byDrone = new Map();
  let missing = 0;
  for (const e of index) {
    const name = e.file.slice(e.file.replace(/\\/g, "/").lastIndexOf("/") + 1);
    if (!files.has(name)) { missing++; continue; }
    if (!byDrone.has(e.drone)) byDrone.set(e.drone, new Map());
    const mine = byDrone.get(e.drone);
    if (!mine.has(name)) mine.set(name, []);
    mine.get(name).push(e);          // merged triggers share a file
  }
  if (missing) warnings.push("blackbox: " + missing + " file(s) listed in index.json are missing.");
  return byDrone.size ? { files, byDrone, loaded: new Map(), chosen: new Map() } : null;
}

// The loaded black-box files of one drone, oldest first: [{name, steps}].
// null while they are being read (or if the drone has none).
function blackboxOf(r, id) {
  const bb = r.bb;
  if (!bb || !bb.byDrone.has(id)) return null;
  if (bb.loaded.has(id)) return bb.loaded.get(id);
  bb.loaded.set(id, null);
  const names = [...bb.byDrone.get(id).keys()];
  Promise.all(names.map(async name => {
    const steps = [];
    let bad = 0;
    try {
      for (const line of (await (await bb.files.get(name).get()).text()).split("\n")) {
        if (!line.trim()) continue;
        try {
          const step = normalStep(JSON.parse(line));
          if (step) steps.push(step); else bad++;
        } catch (e) { bad++; }
      }
    } catch (e) {
      showBanner("warnBox", "blackbox/" + name + " could not be read: " + e.message);
    }
    if (bad) showBanner("warnBox", "blackbox/" + name + ": skipped " + bad + " line(s) the viewer cannot read.");
    steps.sort((a, b) => a.t - b.t);
    return { name, steps };
  })).then(list => {
    bb.loaded.set(id, list.filter(f => f.steps.length).sort((a, b) => a.steps[0].t - b.steps[0].t));
    for (const l of layers) l.series = new Map();      // note charts may use the black box
    chartKey = undefined;
    noteKeysFor = null;
    requestRender();
  });
  return null;
}

// One black-box line (python/aeroweave/blackbox.py) as
// {t, self, seen, neighbours, ranges, nearby, outcomes, faults, notes}.
function normalStep(e) {
  if (!e || !Number.isFinite(e.t) || !e.truth) return null;
  const obs = e.obs;               // null: the drone made no observation
  // A drone that never had a position reading reports 0, 0.
  const seen = obs && ((obs.fresh || []).includes("position") || obs.x || obs.y);
  return {
    t: e.t,
    self: e.truth,
    seen: seen ? { x: obs.x, y: obs.y } : null,
    neighbours: obs ? (obs.neighbours || []).map(([id, dx, dy]) => ({ id, dx, dy })) : null,
    ranges: obs && obs.ranges && obs.ranges.length
      ? Float32Array.from(obs.ranges, v => v >= 0 ? v : NaN) : null,
    nearby: (e.others || []).map(([id, x, y]) => ({ id, x, y })),     // all still flying
    outcomes: (e.radio || []).map(([, , link, , from, to, outcome]) => ({ link, from, to, outcome })),
    faults: e.faults || [],
    notes: e.notes || {}
  };
}

// The file that covers time t (the one picked in the failure list wins).
function sawFile(r, id, t) {
  const list = blackboxOf(r, id);
  if (!list) return null;
  const slack = r.scenario.control_hz > 0 ? 1.5 / r.scenario.control_hz : 0.05;
  const covering = list.filter(f => t >= f.steps[0].t - 1e-6 && t <= f.steps[f.steps.length - 1].t + slack);
  return covering.find(f => f.name === r.bb.chosen.get(id)) || covering[0] || null;
}

// The last recorded control step at or before t, inside a black-box window.
function sawStep(r, id, t) {
  const file = sawFile(r, id, t);
  if (!file) return null;
  const steps = file.steps;
  let lo = 0, hi = steps.length - 1;
  while (lo < hi) {
    const mid = (lo + hi + 1) >> 1;
    if (steps[mid].t <= t + 1e-6) lo = mid; else hi = mid - 1;
  }
  return steps[lo];
}

// Other drones this one should have seen (true positions) but did not.
function missedIn(r, i, step) {
  const range = r.neighbourRange[i];
  if (!range || !step.self || step.neighbours === null) return [];
  const seen = new Set(step.neighbours.map(n => n.id));
  return step.nearby.filter(o => !seen.has(o.id) &&
    Math.hypot(o.x - step.self.x, o.y - step.self.y) <= range);
}

function updateBlackboxPanel() {
  const withBox = layers.filter(l => l.run.bb);
  $("bbSection").hidden = !withBox.length;
  if (!withBox.length) return;
  const lines = layers.map((l, k) => {
    const r = l.run, i = r.ids.indexOf(selectedId);
    if (selectedId === null) return "";
    if (!r.bb) return labelled(k, "No black box in this run.");
    if (!r.bb.byDrone.has(selectedId)) return labelled(k, "No black box for drone " + selectedId + ".");
    const t = r.t[l.frame], list = blackboxOf(r, selectedId);
    if (!list) return labelled(k, "Reading the black box…");
    const file = sawFile(r, selectedId, t), step = file && sawStep(r, selectedId, t);
    if (!step) {
      return labelled(k, "Outside the black-box windows: " + (list.map(f => f.steps[0].t.toFixed(2) + " – " +
        f.steps[f.steps.length - 1].t.toFixed(2) + " s").join(", ") || "none readable") + ".");
    }
    const missed = i < 0 ? [] : missedIn(r, i, step);
    const parts = [file.name, "step t = " + step.t.toFixed(2) + " s"];
    if (step.neighbours) parts.push(step.neighbours.length + " neighbour(s) seen");
    if (missed.length) parts.push("Missed drone " + missed.map(o => o.id).join(", "));
    if (step.faults.length) parts.push("faults: " + step.faults.map(spaced).join(", "));
    return labelled(k, parts.join(" · "));
  });
  $("bbStatus").textContent = lines.join("\n");
  $("bbStatus").style.whiteSpace = "pre-line";
}

const OUTCOME_COLORS = { delivered: "--goal", lost: "--crash", out_of_range: "--muted",
  receiver_gone: "--fault", sender_gone: "--fault" };
const MESSAGE_SECONDS = 0.5;     // how long a message icon stays up

// Delivered: a filled envelope. Lost: a cross. Out of range: an outline.
// Sender or receiver gone: a dashed outline.
function drawEnvelope(ctx, x, y, outcome) {
  const color = theme[OUTCOME_COLORS[outcome] || "--muted"], filled = outcome === "delivered";
  ctx.lineWidth = filled ? 1 : 1.5;
  ctx.strokeStyle = color;
  if (outcome === "lost") {
    drawCross(ctx, x + 5.5, y + 4, 4);
    return;
  }
  if (filled) {
    ctx.fillStyle = color;
    ctx.fillRect(x, y, 11, 8);
    ctx.strokeStyle = theme["--bg"];
  } else {
    ctx.setLineDash(outcome.endsWith("_gone") ? [2, 1] : []);
    ctx.strokeRect(x + 0.5, y + 0.5, 10, 7);
  }
  ctx.beginPath();
  ctx.moveTo(x + 0.5, y + 0.5);
  ctx.lineTo(x + 5.5, y + 4.5);
  ctx.lineTo(x + 10.5, y + 0.5);
  ctx.stroke();
  ctx.setLineDash([]);
}

function drawCross(ctx, x, y, c) {
  ctx.beginPath();
  ctx.moveTo(x - c, y - c);
  ctx.lineTo(x + c, y + c);
  ctx.moveTo(x - c, y + c);
  ctx.lineTo(x + c, y - c);
  ctx.stroke();
}

// Messages for the selected drone in the last half second, drawn on the sender.
function drawMessages(ctx, step) {
  const file = sawFile(run, selectedId, run.t[frame]);
  const icons = new Map();           // where -> Set of outcomes
  for (const s of file.steps) {
    if (s.t > step.t + 1e-6) break;
    if (s.t < step.t - MESSAGE_SECONDS) continue;
    for (const m of s.outcomes) {
      let at;
      if (m.link === "downlink" && m.from === selectedId) at = -1;          // drawn at the ground station
      else if (m.to === selectedId && m.from !== selectedId) at = m.from;
      else continue;
      if (!icons.has(at)) icons.set(at, new Set());
      icons.get(at).add(m.outcome);
    }
  }
  for (const [id, outcomes] of icons) {
    let p = null;
    if (id < 0) p = run.ground && [run.ground.x, run.ground.y];
    else {
      const near = step.nearby.find(o => o.id === id), j = run.ids.indexOf(id);
      if (near) p = [near.x, near.y];
      else if (j >= 0) {
        const slot = frame * run.ids.length + j;
        if (run.status[slot] !== ABSENT) p = [run.data[slot * FIELDS], run.data[slot * FIELDS + 1]];
      }
    }
    if (!p) continue;
    [...outcomes].forEach((outcome, k) => drawEnvelope(ctx, view.x(p[0]) - 16 - k * 13, view.y(p[1]) - 18, outcome));
  }
}

function hollow(ctx, x, y, r, color) {
  circle(ctx, x, y, r);
  ctx.strokeStyle = color;
  ctx.lineWidth = 2;
  ctx.stroke();
}

function link(ctx, x1, y1, x2, y2, color) {
  ctx.strokeStyle = color;
  ctx.lineWidth = 1;
  ctx.beginPath();
  ctx.moveTo(x1, y1);
  ctx.lineTo(x2, y2);
  ctx.stroke();
}

// What the selected drone saw, over what was true.
function drawSawTrue(ctx) {
  if (!run.bb || !layerOn("saw") || selected < 0 || L.dashed) return;
  const step = sawStep(run, selectedId, run.t[frame]);
  if (!step || !step.self) return;
  const own = step.self, X = view.x, Y = view.y;
  const sx = X(own.x), sy = Y(own.y);
  ctx.globalAlpha = 1;
  ctx.setLineDash([]);

  const range = run.neighbourRange[selected];
  if (range) {
    ctx.setLineDash([2, 4]);
    ctx.globalAlpha = 0.7;
    hollow(ctx, sx, sy, range * view.scale, theme["--accent"]);
    ctx.globalAlpha = 1;
    ctx.setLineDash([]);
  }

  const truth = new Map(step.nearby.map(o => [o.id, o]));
  const missed = new Set(missedIn(run, selected, step).map(o => o.id));
  for (const o of step.nearby) {
    const j = run.ids.indexOf(o.id), x = X(o.x), y = Y(o.y);
    const r = Math.max(4, (j >= 0 ? run.radius[j] : 0.3) * view.scale * 0.7);
    circle(ctx, x, y, r);
    ctx.fillStyle = theme[missed.has(o.id) ? "--crash" : "--muted"];
    ctx.fill();
    if (!missed.has(o.id)) continue;
    link(ctx, sx, sy, x, y, theme["--crash"]);
    hollow(ctx, x, y, r + 5, theme["--crash"]);
    // Many labels on top of each other cannot be read: then only the drone it hit.
    const hit = openFailure && openFailure.f.drone === selectedId && openFailure.f.other === o.id;
    if (missed.size > 4 && !hit) continue;
    ctx.fillStyle = theme["--crash"];
    ctx.textAlign = "center";
    ctx.textBaseline = "top";
    ctx.font = BOLD;
    ctx.fillText("Missed " + o.id, x, y + r + 8);
    ctx.font = FONT;
  }

  for (const n of step.neighbours || []) {
    // Reported relative to the drone's own true position.
    const x = X(own.x + n.dx), y = Y(own.y + n.dy), real = truth.get(n.id);
    if (real) link(ctx, X(real.x), Y(real.y), x, y, theme["--muted"]);
    hollow(ctx, x, y, 6, theme["--normal"]);
  }

  if (step.seen) {                       // own position as observed
    const x = X(step.seen.x), y = Y(step.seen.y);
    link(ctx, sx, sy, x, y, theme["--muted"]);
    ctx.strokeStyle = theme["--normal"];
    ctx.lineWidth = 2;
    ctx.strokeRect(x - 5, y - 5, 10, 10);
  }
  circle(ctx, sx, sy, 2.5);
  ctx.fillStyle = theme["--text"];
  ctx.fill();
  drawMessages(ctx, step);
}

