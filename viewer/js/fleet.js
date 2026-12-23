"use strict";
/* ---- Fleet list ------------------------------------------------------- */

let fleet = [];              // [{id, type, at: drone index per layer (-1 = not in it), problem}]
let fleetItems = [];         // what the list shows: fleet entries and {group} headers
const fleetPool = [];        // row elements, only as many as are visible
let fleetHeight = 0;

function fillFleet() {
  const ids = [...new Set(layers.flatMap(l => l.run.ids))].sort((a, b) => a - b);
  const indexes = layers.map(l => new Map(l.run.ids.map((id, i) => [id, i])));
  const problems = new Set();
  for (const { run: r } of layers) {
    for (const id of r.lost.keys()) problems.add(id);
    for (const f of r.faults) problems.add(f.drone);
    for (const f of r.failures || []) problems.add(f.drone);
    const last = (r.count - 1) * r.ids.length;
    r.ids.forEach((id, i) => { if (r.status[last + i] === 1) problems.add(id); });
  }
  fleet = ids.map(id => {
    const at = indexes.map(m => m.has(id) ? m.get(id) : -1);
    const k = at.findIndex(i => i >= 0);
    return { id, at, type: layers[k].run.typeNames[at[k]], problem: problems.has(id) };
  });
  for (const row of fleetPool) row.dataset.key = "";
  $("fleetFilter").value = "";
  $("fleetList").scrollTop = 0;
  filterFleet();
}

function filterFleet() {
  const query = $("fleetFilter").value.trim().toLowerCase(), only = $("problemToggle").checked;
  const shown = fleet.filter(d => (!only || d.problem) &&
    (!query || String(d.id).includes(query) || d.type.toLowerCase().includes(query)));
  $("fleetTitle").textContent = "Fleet (" + (shown.length < fleet.length ? shown.length + " of " : "") + fleet.length + ")";
  const types = [...new Set(fleet.map(d => d.type))].sort();
  fleetItems = types.length < 2 ? shown : types.flatMap(type => {
    const mine = shown.filter(d => d.type === type);
    return mine.length ? [{ group: type + " (" + mine.length + ")" }, ...mine] : [];
  });
  if (fleet.length && !fleetItems.length) fleetItems = [{ group: "No drone matches" }];
  $("fleetRows").style.height = fleetItems.length * FLEET_ROW + "px";
  updateFleet();
}

function scrollFleetTo(id) {
  const k = fleetItems.findIndex(d => d.id === id);
  if (k < 0 || !fleetHeight) return;
  const list = $("fleetList"), top = k * FLEET_ROW;
  if (top < list.scrollTop) list.scrollTop = top;
  else if (top + FLEET_ROW > list.scrollTop + fleetHeight) list.scrollTop = top + FLEET_ROW - fleetHeight;
}

// State of drone i of a run at frame k: {name, color, shape, reason}.
function droneState(r, i, k) {
  const st = r.status[k * r.ids.length + i];
  const is = (name, color, shape, reason) => ({ name, color, shape, reason });
  if (st === ABSENT) return is("not in this frame", "c-line-strong", "hollow");
  const e = st ? r.lost.get(r.ids[i]) : null;
  const reason = e && e.t <= r.t[k] + 1e-9 ? e.reason || LOST_NAMES[e.value] : null;
  if (st === 1) return is("crashed", "c-crash", "cross", reason);
  if (reason && reason !== "crash") return is("lost", "c-crash", "cross", reason);
  if (st === 2) return is("landed", "c-normal", "square", reason);
  return st === 0 ? is("active", "c-normal", "") : is("status " + st, "c-muted", "");
}

const faultActive = (f, now) => f.start <= now && (f.ongoing || f.end > now);
const activeFaults = (r, i, now) => r.faults.filter(f => f.i === i && faultActive(f, now));

// How a state looks: an active fault shows on a drone that is still there.
function stateLook(s, faulted) {
  const lost = s.color === "c-crash", gone = s.color === "c-line-strong";
  if (faulted && !lost && !gone) {
    return { mark: "mk c-fault ring " + s.shape, color: "c-fault", word: "fault" };
  }
  return { mark: "mk " + s.color + " " + s.shape, color: lost ? s.color : "c-muted",
    word: gone ? "absent" : s.name === "active" ? "" : s.name };
}

// Only the visible rows exist, and only changed ones are rewritten.
function updateFleet() {
  if (!prefs.left || !layers.length) return;
  const first = Math.max(0, Math.floor($("fleetList").scrollTop / FLEET_ROW) - 1);
  const count = Math.max(0, Math.min(fleetItems.length - first, Math.ceil(fleetHeight / FLEET_ROW) + 3));
  while (fleetPool.length < count) {
    const row = make("button", "fleetRow");
    row.type = "button";
    fleetPool.push(row);
    $("fleetRows").append(row);
  }
  const frames = layers.map(l => indexAtOrBefore(l.run.t, timeline[pos]));
  fleetPool.forEach((row, n) => {
    const item = n < count ? fleetItems[first + n] : null;
    row.hidden = !item;
    if (!item) return;
    const top = (first + n) * FLEET_ROW + "px";
    if (row.style.top !== top) row.style.top = top;
    if (item.group !== undefined) {
      const key = "group " + item.group;
      if (row.dataset.key === key) return;
      row.dataset.key = key;
      delete row.dataset.id;
      row.className = "fleetRow group";
      row.title = "";
      row.textContent = item.group;
      return;
    }
    let battery = NaN;
    const faults = [], states = [], looks = [];
    layers.forEach((l, k) => {
      const r = l.run, i = item.at[k];
      if (i < 0) {
        states.push({ name: "not in this run", color: "c-line-strong", shape: "hollow" });
        looks.push(stateLook(states[states.length - 1], false));
        return;
      }
      states.push(droneState(r, i, frames[k]));
      if (r.showBattery && Number.isNaN(battery)) battery = r.battery[frames[k] * r.ids.length + i];
      const mine = activeFaults(r, i, r.t[frames[k]] + 1e-9);
      for (const f of mine) faults.push(labelled(k, spaced(f.name)));
      looks.push(stateLook(states[states.length - 1], mine.length > 0));
    });
    const level = Number.isFinite(battery) ? Math.round(clamp01(battery) * 100) : -1;
    const key = [item.id, item.type, item.id === selectedId, states.map(s => s.name + s.reason), level, faults].join("|");
    if (row.dataset.key === key) return;
    row.dataset.key = key;
    row.dataset.id = item.id;
    row.className = "fleetRow" + (item.id === selectedId ? " current" : "");
    const dots = make("span", "dots");
    for (const look of looks) dots.append(make("i", look.mark));
    const parts = [dots, make("b", "", String(item.id)), make("span", "type", item.type)];
    // Two runs in the same state share one word. Else "A / B", in the order of the marks.
    if (looks.every(look => look.word === looks[0].word)) {
      if (looks[0].word) parts.push(make("span", "state " + looks[0].color, looks[0].word));
    } else {
      const both = make("span", "state c-muted");
      looks.forEach((look, k) => both.append(k ? " / " : "", make("span", look.color, look.word || "ok")));
      parts.push(both);
    }
    if (level >= 0) {
      const bar = make("span", "batt"), fill = make("i");
      fill.style.width = level + "%";
      fill.style.background = "var(" + (level > 50 ? "--muted" : level > 20 ? "--fault" : "--crash") + ")";
      bar.append(fill);
      parts.push(bar);
    }
    row.replaceChildren(...parts);
    row.title = "Drone " + item.id + ": " + states.map((s, k) => labelled(k, s.name +
      (s.reason ? " (" + s.reason + ")" : ""))).join(", ") + (level >= 0 ? "\nbattery " + level + "%" : "") +
      (faults.length ? "\nfault: " + faults.join(", ") : "");
  });
}

$("fleetList").addEventListener("scroll", updateFleet);
$("fleetRows").addEventListener("click", ev => {
  const row = ev.target.closest(".fleetRow");
  if (row && row.dataset.id !== undefined) selectDrone(Number(row.dataset.id));
});
$("fleetFilter").oninput = () => { $("fleetList").scrollTop = 0; filterFleet(); };
$("problemToggle").onchange = ev => { ev.target.blur(); $("fleetList").scrollTop = 0; filterFleet(); };
new ResizeObserver(() => { fleetHeight = $("fleetList").clientHeight; updateFleet(); }).observe($("fleetList"));

