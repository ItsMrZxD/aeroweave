"use strict";
/* ---- Events ----------------------------------------------------------- */

const eventColor = type => theme["--" + eventStyle(type).color];

function eventText(e) {
  let text = e.type.replace(/_/g, " ");
  if (e.drone >= 0) text += " - drone " + e.drone;
  if (e.type === "goal_reached") text += " (waypoint " + (Math.round(e.value) + 1) + ")";
  if (e.type === "collision") {
    // M1 runs have no "what".
    text += e.other >= 0 ? " with drone " + e.other : " with " + (e.what || "edge/obstacle");
  }
  if (e.type === "end") text += " (" + ({ 1: "time limit", 2: "mission done", 3: "no drones" }[e.value] || e.value) + ")";
  if (e.type === "fault" || e.type === "fault_end") {
    text = (e.type === "fault" ? "fault: " : "fault over: ") + spaced(faultName(e)) +
      (e.drone >= 0 ? " - drone " + e.drone : "");
  }
  if (e.type === "drone_lost") {
    const reason = e.reason || LOST_NAMES[e.value];
    if (reason) text += " (" + reason + ")";
  }
  if (e.message) text += ": " + e.message;
  return text;
}

// First index with times[i] at or after t, so the frame already shows what happened.
function indexAtOrAfter(times, t) {
  let lo = 0, hi = times.length - 1;
  while (lo < hi) {
    const mid = (lo + hi) >> 1;
    if (times[mid] >= t - 1e-9) hi = mid; else lo = mid + 1;
  }
  return lo;
}

// Last index with times[i] at or before t.
function indexAtOrBefore(times, t) {
  let lo = 0, hi = times.length - 1;
  while (lo < hi) {
    const mid = (lo + hi + 1) >> 1;
    if (times[mid] <= t + 1e-9) lo = mid; else hi = mid - 1;
  }
  return lo;
}

function jumpToEvent(e) {
  setPlaying(false);
  if (e.drone >= 0 && layers.some(l => l.run.ids.includes(e.drone))) selectDrone(e.drone);
  setPos(indexAtOrAfter(timeline, e.t));
}

function eventRow({ e, k }) {
  const row = make("button", "ev");
  row.type = "button";
  row.append(make("i", eventStyle(e.type).mark), make("time", "", e.t.toFixed(2) + " s"));
  if (layers.length > 1) row.append(make("b", "tag" + TAGS[k], TAGS[k]));
  row.append(make("span", "", eventText(e)));
  if (e.traceback) row.title = e.traceback;
  row.onclick = () => jumpToEvent(e);
  return row;
}

function fillEventList() {
  eventItems = layers.flatMap((l, k) => l.run.events.map(e => ({ e, k })));
  eventItems.sort((a, b) => a.e.t - b.e.t);
  fillEventRows();
}

// The list under the type chips and the "selected drone only" switch.
function fillEventRows() {
  const mine = $("mineToggle").checked;
  eventShown = eventItems.filter(({ e }) => !hiddenKinds.has(eventStyle(e.type).kind) &&
    (!mine || (selectedId !== null && e.drone === selectedId)));
  eventRows = eventShown.slice(0, MAX_EVENT_ROWS).map(eventRow);
  currentRow = -2;
  $("eventList").replaceChildren(...eventRows);
  $("eventList").scrollTop = 0;
  $("eventTitle").textContent = "Events (" +
    (eventShown.length < eventItems.length ? eventShown.length + " of " : "") + eventItems.length + ")";
  let note = "";
  if (!eventItems.length) note = "No events.";
  else if (mine && selectedId === null) note = "Select a drone to see its events.";
  else if (!eventShown.length) note = "No event passes the filters.";
  else if (eventShown.length > MAX_EVENT_ROWS) {
    note = "List shows the first " + MAX_EVENT_ROWS + ". The timeline shows all.";
  }
  if (note) $("eventList").append(make("p", "note", note));
  requestRender();
}

for (const [kind, label, mark] of EVENT_KINDS) {
  const chip = make("button");
  chip.type = "button";
  chip.setAttribute("aria-pressed", "true");
  chip.append(make("i", "mk " + mark), label);
  chip.onclick = () => {
    if (!hiddenKinds.delete(kind)) hiddenKinds.add(kind);
    chip.setAttribute("aria-pressed", !hiddenKinds.has(kind));
    fillEventRows();
  };
  $("legend").append(chip);
}
$("mineToggle").onchange = ev => { ev.target.blur(); fillEventRows(); };

let droneEventRows = [];     // [{t, row}] in the Drone tab

function fillDroneEvents() {
  const items = selectedId === null ? [] : eventItems.filter(({ e }) => e.drone === selectedId);
  droneEventRows = items.slice(0, MAX_EVENT_ROWS).map(item => ({ t: item.e.t, row: eventRow(item) }));
  $("droneEventTitle").textContent = "Events of this drone (" + items.length + ")";
  $("droneEvents").replaceChildren(...droneEventRows.map(x => x.row));
  if (!items.length) $("droneEvents").append(make("p", "note", "No events for this drone."));
}

function updateDroneEvents() {
  const now = timeline[pos] + 1e-9;
  for (const { t, row } of droneEventRows) row.classList.toggle("future", t > now);
}

function updateEventList() {
  if (!prefs.events) return;
  const now = timeline[pos] + 1e-9;
  let lo = 0, hi = eventRows.length;
  while (lo < hi) {
    const mid = (lo + hi) >> 1;
    if (eventShown[mid].e.t <= now) lo = mid + 1; else hi = mid;
  }
  const row = lo - 1;
  if (row === currentRow) return;
  // Only the rows between the old and the new position change.
  const all = currentRow === -2;
  const from = all ? 0 : Math.max(0, Math.min(row, currentRow));
  const to = all ? eventRows.length - 1 : Math.min(eventRows.length - 1, Math.max(row, currentRow));
  for (let i = from; i <= to; i++) {
    eventRows[i].classList.toggle("current", i === row);
    eventRows[i].classList.toggle("future", i > row);
  }
  if (row >= 0) {
    // Scroll only the list, never the page.
    const list = $("eventList");
    const el = eventRows[row], a = el.getBoundingClientRect(), b = list.getBoundingClientRect();
    if (a.top < b.top) list.scrollTop -= b.top - a.top;
    else if (a.bottom > b.bottom) list.scrollTop += a.bottom - b.bottom;
  }
  currentRow = row;
}

function markerX(t, width) {
  const frac = timeline.length > 1 ? indexAtOrAfter(timeline, t) / (timeline.length - 1) : 0;
  return THUMB / 2 + frac * (width - THUMB);
}

// With two runs, A's markers are in the top half and B's in the bottom half.
function drawMarkers() {
  const canvas = $("markers"), dpr = window.devicePixelRatio || 1;
  const w = canvas.clientWidth, h = canvas.clientHeight;
  canvas.width = Math.max(1, Math.round(w * dpr));
  canvas.height = Math.max(1, Math.round(h * dpr));
  const ctx = canvas.getContext("2d");
  ctx.scale(dpr, dpr);
  drawRobustness();
  drawOverlayLanes();
  if (!layers.length) return;
  // Rare event types are drawn last so they stay visible.
  const rank = { collision: 1, fault: 2, fault_end: 2, drone_lost: 2, end: 3, controller_error: 4 };
  const ordered = [...eventItems].sort((a, b) => (rank[a.e.type] || 0) - (rank[b.e.type] || 0));
  const part = (h - 4) / layers.length;
  for (const { e, k } of ordered) {
    ctx.fillStyle = eventColor(e.type);
    ctx.fillRect(markerX(e.t, w) - 2, 2 + k * part, 4, part - (layers.length > 1 ? 1 : 0));
  }
}

// The robustness margin over the timeline: a zero line, red where it is below.
// Above and below zero have their own scales, so that a shallow dip still shows.
function drawRobustness() {
  const canvas = $("robustness");
  const runs = layers.map(l => l.run).filter(r => r.robustness);
  if (!runs.length) return;
  const dpr = window.devicePixelRatio || 1, w = canvas.clientWidth, h = canvas.clientHeight;
  canvas.width = Math.max(1, Math.round(w * dpr));
  canvas.height = Math.max(1, Math.round(h * dpr));
  const ctx = canvas.getContext("2d");
  ctx.scale(dpr, dpr);
  const values = runs.flatMap(r => r.robustness.map(m => m.rho).filter(Number.isFinite));
  const low = Math.min(0, ...values);
  // Far from the limit is not of interest: cut the top off.
  const high = Math.min(Math.max(1, ...values), Math.max(1, -4 * low));
  const zero = low < 0 ? Math.round(h * 0.6) : h - 2;
  const y = v => v >= 0 ? zero - Math.min(v, high) / high * (zero - 2) : zero + v / low * (h - 2 - zero);
  ctx.strokeStyle = theme["--line-strong"];
  ctx.lineWidth = 1;
  ctx.beginPath();
  ctx.moveTo(0, zero);
  ctx.lineTo(w, zero);
  ctx.stroke();
  runs.forEach((r, k) => {
    const points = r.robustness.filter(m => Number.isFinite(m.rho))
      .map(m => [markerX(m.t, w), m.rho]);
    ctx.fillStyle = theme["--crash"];
    for (let j = 1; j < points.length; j++) {
      const [[x0, v0], [x1, v1]] = [points[j - 1], points[j]];
      if (v0 >= 0 && v1 >= 0) continue;
      ctx.beginPath();
      ctx.moveTo(x0, zero);
      ctx.lineTo(x0, y(Math.min(v0, 0)));
      ctx.lineTo(x1, y(Math.min(v1, 0)));
      ctx.lineTo(x1, zero);
      ctx.fill();
    }
    ctx.strokeStyle = theme[k ? "--s2" : "--text"];
    ctx.setLineDash(k ? [5, 3] : []);
    ctx.lineWidth = 1.5;
    ctx.beginPath();
    points.forEach(([x, v], j) => j ? ctx.lineTo(x, y(v)) : ctx.moveTo(x, y(v)));
    ctx.stroke();
    ctx.setLineDash([]);
  });
  ctx.font = FONT;
  ctx.fillStyle = theme["--muted"];
  ctx.textBaseline = "bottom";
  ctx.fillText("robustness " + (runs[0].robustness[0].spec || "") +
    ", lowest " + Math.min(...values).toFixed(2), THUMB / 2, h);
}

function eventsNear(clientX) {
  if (!layers.length) return [];
  const box = $("markers").getBoundingClientRect(), x = clientX - box.left;
  return eventItems
    .map(item => ({ item, d: Math.abs(markerX(item.e.t, box.width) - x) }))
    .filter(h => h.d <= 4)
    .sort((a, b) => a.d - b.d)
    .map(h => h.item);
}

function showTip(target, clientX, lines) {
  const tip = $("tooltip");
  target.style.cursor = lines.length ? "pointer" : "default";
  tip.hidden = !lines.length;
  if (!lines.length) return;
  const shown = lines.slice(0, 8);
  if (lines.length > 8) shown.push("+" + (lines.length - 8) + " more");
  tip.textContent = shown.join("\n");
  tip.style.left = Math.max(4, Math.min(clientX + 8, window.innerWidth - tip.offsetWidth - 4)) + "px";
  tip.style.top = (target.getBoundingClientRect().top - tip.offsetHeight - 4) + "px";
}

$("markers").addEventListener("mousemove", ev => {
  showTip(ev.target, ev.clientX, eventsNear(ev.clientX).map(({ e, k }) =>
    labelled(k, e.t.toFixed(2) + " s  " + eventText(e).slice(0, 90))));
});
$("markers").addEventListener("mouseleave", () => { $("tooltip").hidden = true; });
$("markers").addEventListener("click", ev => {
  const hits = eventsNear(ev.clientX);
  if (hits.length) jumpToEvent(hits[0].e);
});

/* ---- Fault lanes ------------------------------------------------------ */

// One lane per run and drone that has a fault: run A's first.
function layoutFaults() {
  allFaults = layers.flatMap((l, k) => l.run.faults.map(f => ({ ...f, k, key: k * 100000 + f.i })));
  const keys = [...new Set(allFaults.map(f => f.key))].sort((a, b) => a - b);
  lanes = new Map(keys.map((key, n) => [key, n]));
  const canvas = $("faultLanes");
  canvas.hidden = !keys.length;
  $("robustness").hidden = !layers.some(l => l.run.robustness);
  canvas.style.height = Math.min(MAX_LANES_HEIGHT, keys.length * LANE) + "px";
  layoutOverlay();
}

/* ---- Injected spans and A/B difference -------------------------------- */

const SPAN_LANE = 12;        // height of one labelled row in px
let overlayRows = [];        // [{label, k, diff, spans: [{start, end}]}]

// One row per injected fault or disturbance, and one per run for where only it
// was beyond the limit while its baseline was not.
function layoutOverlay() {
  overlayRows = [];
  layers.forEach((l, k) => {
    const rows = new Map();
    for (const x of l.run.faultSpans || []) {
      const label = String(x.name).replace(/_/g, " ") + (x.drone === null ? "" : ", drone " + x.drone);
      if (!rows.has(label)) rows.set(label, { label, k, diff: false, spans: [] });
      rows.get(label).spans.push(x);
    }
    overlayRows.push(...rows.values());
    const diff = l.run.diff;
    if (diff && diff.spans.length) {
      overlayRows.push({ label: "only " + diff.candidate + " violates " + (diff.spec || ""),
                         k, diff: true, spans: diff.spans });
    }
  });
  const canvas = $("overlayLanes");
  canvas.hidden = !overlayRows.length;
  canvas.style.height = overlayRows.length * SPAN_LANE + "px";
}

function drawOverlayLanes() {
  if (!overlayRows.length) return;
  const canvas = $("overlayLanes"), dpr = window.devicePixelRatio || 1;
  const w = canvas.clientWidth, h = canvas.clientHeight;
  canvas.width = Math.max(1, Math.round(w * dpr));
  canvas.height = Math.max(1, Math.round(h * dpr));
  const ctx = canvas.getContext("2d");
  ctx.scale(dpr, dpr);
  ctx.font = "10px system-ui, sans-serif";
  ctx.textBaseline = "middle";
  overlayRows.forEach((row, n) => {
    const y = n * SPAN_LANE;
    ctx.fillStyle = theme[row.diff ? "--crash" : "--fault"];
    ctx.globalAlpha = 0.3;
    for (const x of row.spans) {
      const x1 = markerX(x.start, w);
      ctx.fillRect(x1, y + 1, Math.max(3, markerX(x.end, w) - x1), SPAN_LANE - 2);
    }
    ctx.globalAlpha = 1;
    ctx.fillStyle = theme["--text"];
    ctx.fillText(labelled(row.k, row.label), THUMB / 2 + 2, y + SPAN_LANE / 2);
  });
}

function overlayNear(ev) {
  const box = ev.target.getBoundingClientRect(), x = ev.clientX - box.left;
  const row = overlayRows[Math.floor((ev.clientY - box.top) / SPAN_LANE)];
  if (!row) return [];
  return row.spans
    .filter(s => x >= markerX(s.start, box.width) - 3 && x <= markerX(s.end, box.width) + 3)
    .map(s => ({ row, span: s }));
}

$("overlayLanes").addEventListener("mousemove", ev => {
  showTip(ev.target, ev.clientX, overlayNear(ev).map(({ row, span }) =>
    labelled(row.k, row.label + "  " + span.start.toFixed(2) + " - " + span.end.toFixed(2) + " s")));
});
$("overlayLanes").addEventListener("mouseleave", () => { $("tooltip").hidden = true; });
$("overlayLanes").addEventListener("click", ev => {
  const hit = overlayNear(ev).pop();
  if (hit) jumpToEvent({ t: hit.span.start });
});

// Where the baseline version flew in the same case: dashed, under the drones.
function drawBaseline(ctx) {
  if (!run.diff) return;
  ctx.save();
  ctx.strokeStyle = theme["--s2"];
  ctx.lineWidth = 1.5;
  ctx.globalAlpha = 0.8;
  ctx.setLineDash([3, 4]);
  for (const points of Object.values(run.diff.paths)) {
    ctx.beginPath();
    points.forEach(([, x, y], j) => j ? ctx.lineTo(view.x(x), view.y(y)) : ctx.moveTo(view.x(x), view.y(y)));
    ctx.stroke();
  }
  ctx.restore();
}

function drawFaults() {
  faultKey = selectedId;
  if (!lanes.size) return;
  const canvas = $("faultLanes"), dpr = window.devicePixelRatio || 1;
  const w = canvas.clientWidth, h = canvas.clientHeight;
  canvas.width = Math.max(1, Math.round(w * dpr));
  canvas.height = Math.max(1, Math.round(h * dpr));
  const ctx = canvas.getContext("2d");
  ctx.scale(dpr, dpr);
  const lane = h / lanes.size;
  layers.forEach((l, k) => {
    const n = lanes.get(k * 100000 + l.run.ids.indexOf(selectedId));
    if (n === undefined) return;
    ctx.fillStyle = theme["--accent"];
    ctx.globalAlpha = 0.18;
    ctx.fillRect(0, n * lane, w, lane);
  });
  ctx.globalAlpha = 0.55;      // overlapping faults show darker
  for (const f of allFaults) {
    ctx.fillStyle = theme[f.k ? "--s2" : "--fault"];
    const x1 = markerX(f.start, w), x2 = markerX(f.end, w);
    ctx.fillRect(x1, lanes.get(f.key) * lane + lane * 0.1, Math.max(3, x2 - x1), Math.max(1, lane * 0.8));
  }
  ctx.globalAlpha = 1;
}

function faultsNear(ev) {
  if (!lanes.size) return [];
  const box = ev.target.getBoundingClientRect(), x = ev.clientX - box.left;
  const lane = Math.floor((ev.clientY - box.top) / (box.height / lanes.size));
  return allFaults.filter(f => {
    if (lanes.get(f.key) !== lane) return false;
    const x1 = markerX(f.start, box.width), x2 = markerX(f.end, box.width);
    return x >= x1 - 3 && x <= Math.max(x1 + 3, x2) + 1;
  });
}

$("faultLanes").addEventListener("mousemove", ev => {
  showTip(ev.target, ev.clientX, faultsNear(ev).map(f => labelled(f.k, "Drone " + f.drone + ": " +
    spaced(f.name) + "  " + f.start.toFixed(2) + " - " + f.end.toFixed(2) + " s")));
});
$("faultLanes").addEventListener("mouseleave", () => { $("tooltip").hidden = true; });
$("faultLanes").addEventListener("click", ev => {
  const f = faultsNear(ev).pop();        // the latest one under the pointer
  if (f) jumpToEvent({ t: f.start, drone: f.drone });
});

