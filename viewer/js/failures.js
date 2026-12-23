"use strict";
/* ---- Failures --------------------------------------------------------- */

let failItems = [];          // [{f, k, row}]
let openFailure = null;

function causeBadge(name, extra) {
  const shape = name === "saw_it_coming" ? "square" : name === "unexplained" || name === "no_event" ? "hollow" : "";
  return make("span", "cause mk " + shape + " " + name, capital(spaced(String(name || "unknown"))) + (extra || ""));
}

// A drone set down by a defense tag is grounded by draining its battery, so its
// failure explanation reads "battery empty". If a "tag" event names the drone,
// say what really happened instead (docs/guide.md, intercept modes).
function interceptNote(run, drone) {
  for (const e of run.events || []) {
    if (e.type !== "tag") continue;
    if (e.drone === drone)
      return "Intercepted — tagged by defender " + e.other + " at " + e.t.toFixed(2)
        + " s. It was set down on purpose, not a battery failure.";
    if (e.other === drone)
      return "Spent intercepting intruder " + e.drone + " at " + e.t.toFixed(2)
        + " s (a kamikaze intercept), not a battery failure.";
  }
  return null;
}

// "caused_by: a, b" -> "Intervention effect: a, b"
function verdictBadge(verdict) {
  const v = String(verdict);
  const kind = v.startsWith("caused_by") ? "caused"
    : ["algorithm", "combination", "fragile", "inconclusive"].includes(v) ? v : "";
  const shape = { algorithm: "cross", combination: "square", fragile: "hollow", inconclusive: "hollow dashed" }[kind] || "";
  const el = make("span", "verdict mk " + shape + " " + kind, v === "fragile" ? "Fragile: mostly bad luck"
    : capital(spaced(v.replace(/^caused_by:?/, "intervention effect:"))));
  el.title = {
    caused: "Switching off only this made the failure clearly less likely in replays. An effect in the simulator, not a proven cause",
    algorithm: "Not even switching off every source of trouble at once was effective",
    combination: "Only switching off every source of trouble at once was effective",
    fragile: "With tiny noise added, the unchanged replay often did not fail: no effect is named",
    inconclusive: "No test was effective, and the interval of the all perfect effect includes 0"
  }[kind] || "";
  return el;
}

// "5 to 37%", or "" where the output has no interval.
const intervalText = (low, high) =>
  Number.isFinite(low) && Number.isFinite(high) ? percent(low) + " to " + percent(high) + "%" : "";

// The counterfactual replays of one failure: docs/design.md.
function proofBlock(cf) {
  const box = make("div", "proof");
  const at = Number.isFinite(cf.checkpoint_t) ? " from " + cf.checkpoint_t.toFixed(2) + " s" : "";
  box.append(make("b", "", "Counterfactual replays" + at));
  if (cf.verdict) box.append(" ", verdictBadge(cf.verdict));
  if (cf.baseline_reproduced === false) {
    box.append(make("div", "warning mk square", "The replay without changes did not reproduce this failure, so no tests were run."));
    return box;
  }
  const replicated = Number.isFinite(cf.p_base);
  const table = make("table", "kv");
  if (replicated) {
    box.append(make("div", "", "Unchanged, with tiny noise: failed in " + percent(cf.p_base) + "% of replays (p_base)"));
    table.className = "kv headed";
    table.append(tableRow(["Test", "p_fail", "Effect"]));
  }
  for (const test of cf.tests || []) {
    if (!test) continue;
    if (replicated) {
      table.append(effectRow(test, (cf.proven || []).includes(test.name)));
      continue;
    }
    const other = test.new_failure;
    const tr = tableRow([spaced(String(test.name)),
      test.prevented ? { node: "\u2713 prevented" + (other ? ", new failure" : ""), cls: other ? "new" : "yes" }
        : { node: other ? "new failure" : "\u2717 not prevented", cls: other ? "new" : "no" }]);
    if (other && other !== true) tr.title = "New failure: " + (typeof other === "string" ? other : JSON.stringify(other));
    table.append(tr);
  }
  box.append((cf.tests || []).length ? table : make("p", "note", "No tests were run."));
  if (replicated && (cf.tests || []).length) {
    const first = cf.tests[0] || {}, replicas = first.replicas, ranged = Number.isFinite(first.ci_low);
    box.append(make("p", "note", "Effect = p_base \u2212 p_fail" + (ranged ? ", with its 95% interval" : "") +
      " \u00b7 \u2713 = effective" + (ranged ? " (at least 50% and the interval above 0)" : "") +
      (replicas ? " \u00b7 " + replicas + " replays each" : "") + " \u00b7 hover a row for the exact replay"));
  }
  const horizons = (cf.horizons || []).filter(h => h && Number.isFinite(h.lookback));
  if (horizons.length) box.append(...horizonTable(horizons, cf.tests || []));
  return box;
}

// One test of the replicated shape: failure share with this switched off, and the drop.
function effectRow(test, effective) {
  const effect = make("span", "effect");
  effect.append(shareBar(test.effect), make("b", "", percent(test.effect) + "%"));
  const cell = make("div"), range = intervalText(test.ci_low, test.ci_high);
  cell.append(effect);
  if (range) cell.append(make("span", "interval", range));
  const tr = tableRow([(effective ? "\u2713 " : "") + spaced(String(test.name)),
    Number.isFinite(test.p_fail) ? percent(test.p_fail) + "%" : "-", { node: cell, cls: effective ? "yes" : "" }]);
  tr.title = "Exact replay (reference only): " + (test.prevented ? "prevented" : "not prevented") +
    (test.new_failure ? ", new failure" : "") +
    (Number.isFinite(test.p_exact) ? "\nExact McNemar p = " + pText(test.p_exact) : "");
  return tr;
}

// Effects by how long before the failure the replays start.
function horizonTable(horizons, tests) {
  const names = tests.map(t => t.name).filter(n => horizons.some(h => (h.tests || []).some(t => t.name === n)));
  const table = make("table", "kv headed");
  const head = tableRow(["Test", ...horizons.map(h => h.lookback + " s")]);
  horizons.forEach((h, k) => {
    if (Number.isFinite(h.checkpoint_t)) head.children[k + 1].title = "Replayed from " + h.checkpoint_t.toFixed(2) + " s";
  });
  const share = v => Number.isFinite(v) ? percent(v) + "%" : "-";
  table.append(head, tableRow(["Baseline (p_base)", ...horizons.map(h => share(h.p_base))]),
    ...names.map(n => tableRow([spaced(String(n)),
      ...horizons.map(h => share(((h.tests || []).find(t => t.name === n) || {}).effect))])));
  const notes = [make("p", "note", "Effect when the replay starts this long before the failure. - = not run there " +
    "(only the main horizon runs every test; the others run all perfect and the two single tests with the largest " +
    "main effect, so those two lean high).")];
  if (horizons.some(h => h.p_base === null)) {
    notes.push(make("p", "note", "No p_base: the unchanged replay from there did not reproduce the failure."));
  }
  return [make("h2", "", "Effect by horizon"), table, ...notes];
}

function fillFailures() {
  openFailure = null;
  const known = layers.some(l => l.run.failures);
  $("failSection").hidden = !known;
  failItems = layers.flatMap((l, k) => (l.run.failures || []).map(f => ({ f, k })));
  failItems.sort((a, b) => a.f.t - b.f.t || a.f.drone - b.f.drone);
  $("failTitle").textContent = "Failures (" + failItems.length + ")";
  const shown = failItems.slice(0, MAX_EVENT_ROWS);
  const parts = shown.map(item => {
    const { f, k } = item;
    const row = make("button", "fail-item");
    row.type = "button";
    const head = make("span");
    if (layers.length > 1) head.append(make("b", "tag" + TAGS[k], TAGS[k] + " "));
    const note = interceptNote(layers[k].run, f.drone);
    head.append(causeBadge(note ? "intercepted" : f.primary), make("time", "", f.t.toFixed(2) + " s · drone " + f.drone));
    const cf = f.counterfactual;
    if (cf && cf.verdict) head.append(" ", verdictBadge(cf.verdict));
    row.append(head, make("div", "", note || f.summary || spaced(String(f.event || ""))));
    row.onclick = () => showFailure(item);
    item.row = row;
    return row;
  });
  if (!failItems.length) parts.push(make("p", "note", "No failures in this run."));
  else if (failItems.length > shown.length) parts.push(make("p", "note", "List shows the first " + shown.length + "."));
  $("failList").replaceChildren(...parts);
  $("failList").scrollTop = 0;
  fillFailureHint(known);
}

// The Failure tab while no failure is picked: says why it is empty.
function fillFailureHint(known) {
  const parts = [make("h2", "", "Failure"), make("p", "note", failItems.length
    ? "No failure selected. Pick one in the Failures list on the Run tab."
    : known ? "No failures in this run." : "This run has no failure explanations.")];
  if (failItems.length) {
    const first = make("button", "", "Show the first failure");
    first.type = "button";
    first.onclick = () => showFailure(failItems[0]);
    parts.push(first);
  }
  $("failDetail").replaceChildren(...parts);
}

// The Failure tab: explanation, verdict, proof block and factors of one failure.
function fillFailureDetail(item) {
  const { f, k } = item, head = make("div"), cf = f.counterfactual;
  const note = interceptNote(layers[k].run, f.drone);
  if (layers.length > 1) head.append(make("b", "tag" + TAGS[k], TAGS[k] + " "));
  head.append(make("span", "note", note ? "Outcome: " : "First flagged factor: "),
    causeBadge(note ? "intercepted" : f.primary),
    " " + f.t.toFixed(2) + " s \u00b7 drone " + f.drone + " ");
  if (cf && cf.verdict) head.append(verdictBadge(cf.verdict));
  const list = make("ul", "factors");
  for (const factor of f.factors || []) {
    if (!factor || !factor.present) continue;
    const li = make("li");
    li.append(make("b", "", spaced(String(factor.name))), factor.detail ? ": " + factor.detail : "");
    list.append(li);
  }
  if (!list.children.length) list.append(make("li", "", "No factor found."));
  const jump = make("button", "", "Jump to this failure");
  jump.type = "button";
  jump.onclick = () => showFailure(item);
  $("failDetail").replaceChildren(make("h2", "", "Failure"), head,
    make("p", "summary", note || f.summary || spaced(String(f.event || ""))), jump, ...(cf ? [proofBlock(cf)] : []),
    make("h2", "", "Factors present"), list,
    make("p", "note", "Factors show what was going on just before the failure: a correlation, not a cause."));
}

// Jump to the failure, select the drone and open its black-box file.
function showFailure(item) {
  const { f, k } = item, r = layers[k].run;
  for (const other of failItems) {
    if (other.row) other.row.classList.toggle("current", other === item);
  }
  openFailure = item;
  if (tabName === "run") item.row.scrollIntoView({ block: "nearest" });
  fillFailureDetail(item);
  $("tab-failure").scrollTop = 0;
  const mine = r.bb && r.bb.byDrone.get(f.drone);
  if (mine) {
    let best = null, gap = Infinity;
    for (const [name, entries] of mine) {
      for (const e of entries) {
        // A file takes in the triggers of the second after its first one.
        const inside = f.t >= e.t - 1e-6 && f.t < e.t + 1;
        const d = inside ? f.t - e.t : 1 + Math.abs(e.t - f.t);
        if (d < gap) { gap = d; best = name; }
      }
    }
    r.bb.chosen.set(f.drone, best);
    layerBoxes.saw.checked = true;
  }
  jumpToEvent({ t: f.t, drone: f.drone });
  setTab("failure");
}

/* ---- Controller notes ------------------------------------------------- */

const noteCharts = new Map();    // note key -> chart view
let noteKeysFor = null;          // what the note table was built for
let noteRows = [];               // [{key, cells}]

// Per run: which keys each drone has in the frames.
function fillNoteKeys() {
  noteKeysFor = null;
  for (const { run: r } of layers) {
    if (r.noteKeys) continue;
    r.noteKeys = new Map();
    for (const frameNotes of r.notes || []) {
      if (!frameNotes) continue;
      for (const [id, values] of Object.entries(frameNotes)) {
        let keys = r.noteKeys.get(Number(id));
        if (!keys) r.noteKeys.set(Number(id), keys = new Map());
        for (const [key, v] of Object.entries(values || {})) {
          keys.set(key, keys.get(key) || isScalar(v));
        }
      }
    }
  }
}

const isScalar = v => typeof v === "number" || typeof v === "boolean";

// key -> chartable, for the selected drone, from the frames or the black box.
function noteKeys(r, id) {
  if (r.notes) return r.noteKeys.get(id) || new Map();
  const keys = new Map();
  for (const file of blackboxOf(r, id) || []) {
    for (const step of file.steps) {
      for (const [key, v] of Object.entries(step.notes)) keys.set(key, keys.get(key) || isScalar(v));
    }
  }
  return keys;
}

// A frame holds the notes of the step before it, like the observations.
function notesNow(l, id) {
  const r = l.run;
  if (r.notes) {
    const row = r.notes[Math.min(l.frame + 1, r.count - 1)];
    return (row && row[id]) || {};
  }
  const step = sawStep(r, id, r.t[l.frame]);
  return step ? step.notes : {};
}

function noteText(v) {
  if (Array.isArray(v)) return "[" + v.map(noteText).join(", ") + "]";
  return fmt(v);
}

function updateNotes() {
  const has = layers.some(l => l.run.notes || l.run.bb);
  const lists = layers.map(l => has ? noteKeys(l.run, selectedId) : new Map());
  const keys = new Map();
  for (const list of lists) for (const [key, scalar] of list) keys.set(key, keys.get(key) || scalar);
  $("noteSection").hidden = !has;
  if (!has) return;
  const recorded = layers.some(l => l.run.notes);
  $("noteTitle").textContent = "Controller notes" + (recorded ? "" : " (black box)");
  const table = $("noteList").querySelector("table"), hint = $("noteList").querySelector("p");
  const signature = selectedId + "|" + layers.length + "|" + [...keys].join(";");
  if (noteKeysFor !== signature) {
    noteKeysFor = signature;
    table.replaceChildren();
    table.classList.toggle("headed", layers.length > 1);
    if (layers.length > 1 && keys.size) {
      const tr = table.insertRow();
      tr.insertCell().textContent = NBSP;
      TAGS.forEach(tag => {
        const td = tr.insertCell();
        td.textContent = tag;
        td.className = "tag" + tag;
      });
    }
    noteRows = [...keys].map(([key, scalar]) => {
      const tr = table.insertRow(), name = tr.insertCell();
      if (scalar) {
        const label = make("label"), box = make("input");
        box.type = "checkbox";
        box.checked = noteCharts.has(key);
        box.title = "Chart this note";
        box.onchange = () => { box.blur(); toggleNoteChart(key, box.checked); };
        label.append(box, spaced(key));
        name.append(label);
      } else name.textContent = spaced(key);
      return { key, cells: layers.map(() => tr.insertCell()) };
    });
  }
  const now = layers.map(l => notesNow(l, selectedId));
  for (const row of noteRows) {
    row.cells.forEach((cell, k) => {
      const text = now[k] && row.key in now[k] ? noteText(now[k][row.key]) : "-";
      if (cell.textContent !== text) cell.textContent = text;
    });
  }
  hint.textContent = keys.size ? "" : recorded || layers.some(l => l.run.bb && blackboxOf(l.run, selectedId))
    ? "No notes for this drone."
    : "This run did not record notes in its frames; only drones with a black box have them.";
}

function noteSeries(r, id, key) {
  const x = [], y = [];
  const value = v => isScalar(v) ? Number(v) : NaN;
  if (r.notes) {
    for (let k = 1; k < r.count; k++) {
      const row = r.notes[k], mine = row && row[id];
      x.push(r.t[k - 1]);
      y.push(mine ? value(mine[key]) : NaN);
    }
  } else {
    const gap = r.scenario.control_hz > 0 ? 2.5 / r.scenario.control_hz : 0.1;
    let last = -Infinity;
    for (const file of blackboxOf(r, id) || []) {
      for (const step of file.steps) {
        if (step.t <= last + 1e-9) continue;            // windows can overlap
        if (x.length && step.t - last > gap) { x.push(last + 1e-6); y.push(NaN); }
        x.push(step.t);
        y.push(value(step.notes[key]));
        last = step.t;
      }
    }
  }
  return y.some(v => !Number.isNaN(v)) ? { x, y, gaps: true } : null;
}

function toggleNoteChart(key, on) {
  if (on && !noteCharts.has(key)) {
    noteCharts.set(key, makeChart({ title: "note: " + key, unit: "", digits: 3,
      get: (r, i) => noteSeries(r, r.ids[i], key) }));
    layerBoxes.charts.checked = true;
    $("charts").hidden = false;
  } else if (!on && noteCharts.has(key)) {
    const chart = noteCharts.get(key);
    noteCharts.delete(key);
    chart.canvas.remove();
    chartViews.splice(chartViews.indexOf(chart), 1);
  }
  chartKey = undefined;
  requestRender();
}

