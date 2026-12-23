"use strict";
/* ---- Top or 3D ---------------------------------------------------------- */

const canDo3d = () => !!window.AwView3D && AwView3D.available();

function view3dFor(k, wrap) {
  if (!views3d[k]) {
    views3d[k] = AwView3D.create(wrap.querySelector(".map3d"), wrap.querySelector(".over3d"), {
      onPick: selectDrone, onPan: () => setFollow(false), onReset: fitCamera, onChange: requestRender
    });
  }
  return views3d[k];
}

// Shows the 2D canvas of a map or its 3D view, and the switch if there is a choice.
function applyViewMode(map) {
  let able = map.tall && canDo3d();
  map.view3d = able && wants3d[map.k] ? view3dFor(map.k, map.wrap) : null;
  if (wants3d[map.k] && !map.view3d) able = false;          // no context for this canvas
  const on = !!map.view3d, box = map.wrap.querySelector(".viewSwitch");
  box.hidden = !map.tall;
  const [top, three] = box.querySelectorAll("button");
  top.setAttribute("aria-pressed", !on);
  three.setAttribute("aria-pressed", on);
  three.disabled = !able;
  box.querySelector("span").hidden = able;
  for (const canvas of map.wrap.querySelectorAll(".map3d, .over3d")) canvas.hidden = !on;
  // Hidden but still laid out: its size is what "fit" is worked out from.
  map.canvas.style.visibility = on ? "hidden" : "";
  map.dirty = true;
  const all = maps.every(m => !m.wrap.querySelector(".map3d").hidden);
  $("fitBtn").textContent = all ? "Reset view" : "Fit";
  $("fitBtn").title = (all ? "Turn the camera back" : "Show the whole world") + " (F or double-click)";
}

[...$("maps").querySelectorAll(".viewSwitch")].forEach((box, k) => {
  for (const button of box.querySelectorAll("button")) {
    button.onclick = () => {
      button.blur();
      wants3d[k] = button.dataset.view === "3d";
      if (maps[k]) applyViewMode(maps[k]);
      requestRender();
    };
  }
});

function showScreen(name) {
  screenName = name;
  const replay = name === "replay", loaded = layers.length > 0;
  $("replayView").hidden = !replay;
  document.querySelector("footer").hidden = !replay;
  $("expView").hidden = replay;
  $("folderName").textContent = replay ? runNames() || "Nothing loaded" : exp.name;
  $("backExpBtn").hidden = !replay || !exp;
  if (exp) $("backExpBtn").textContent = "\u2190 " + (exp.kind === "search" ? "Search" : "Experiment");
  $("compareBtn").hidden = !replay || layers.length !== 1;
  $("modeSelect").hidden = $("closeCmpBtn").hidden = !replay || layers.length < 2;
  $("leftBtn").hidden = $("eventsBtn").hidden = !replay;
  $("tooltip").hidden = true;
  if (!replay) {
    setPlaying(false);
    showBanner("warnBox", "");
  }
  showBanner("reproBox", replay && loaded ? reproText() : "");
}

/* ---- Panels, tabs, selection ------------------------------------------ */

function applyPanels() {
  $("leftPanel").hidden = !prefs.left;
  $("eventPanel").hidden = !prefs.events;
  $("leftBtn").setAttribute("aria-pressed", prefs.left);
  $("eventsBtn").setAttribute("aria-pressed", prefs.events);
}

function setTab(name) {
  if (name === "drone" && selectedId === null) name = "run";
  tabName = name;
  for (const button of $("tabs").children) {
    const tab = button.dataset.tab;
    button.setAttribute("aria-selected", tab === name);
    button.disabled = tab === "drone" && selectedId === null;
    $("tab-" + tab).hidden = tab !== name;
  }
  requestRender();
}

// id null = nothing selected. The inspector follows the selection.
function selectDrone(id) {
  const changed = id !== selectedId;
  selectedId = id;
  $("droneSelect").value = id === null ? "" : id;
  if (changed) {
    fillDroneEvents();
    if ($("mineToggle").checked) fillEventRows();
    scrollFleetTo(id);
  }
  setTab(id !== null ? "drone" : tabName);
}

/* ---- Layers ----------------------------------------------------------- */

for (const [key, label] of LAYERS) {
  const row = make("label"), box = make("input");
  box.type = "checkbox";
  box.id = "layer-" + key;
  box.onchange = () => {
    box.blur();
    prefs.layers[key] = box.checked;
    savePrefs();
    if (key === "trails" || key === "obs") layers.forEach(resetTrails);
    if (key === "charts") resetCharts();
    if (key === "eachColor") for (const map of maps) map.dirty = true;
    requestRender();
  };
  row.append(box, label);
  row.hidden = true;
  layerBoxes[key] = box;
  $("layerList").append(row);
}

// Shows the switches these runs have data for, with the kept or default choice.
function fillLayers(fewDrones) {
  for (const [key, , on, has] of LAYERS) {
    const box = layerBoxes[key];
    box.checked = typeof prefs.layers[key] === "boolean" ? prefs.layers[key] : on === null ? fewDrones : on;
    box.parentElement.hidden = !layers.some(l => has(l.run));
  }
}

