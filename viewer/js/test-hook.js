"use strict";
/* ---- Test hook (?test=1) ---------------------------------------------- */

// What is on screen, after trying the main views once so their errors show.
function testReport() {
  const checks = {}, shown = id => !$(id).hidden;
  let loaded = null;
  try {
    if (shown("errorBox")) window.awTest.errors.push("banner: " + $("errorBox").firstElementChild.textContent);
    if (screenName !== "replay") {
      loaded = exp.kind;
      checks.view = shown("expView");
      checks.sections = $("expView").querySelectorAll("section").length;
      if (exp.kind === "search") {
        checks.plots = $("expView").querySelectorAll(".plot svg").length;
        checks.cases = exp.cases.length;
      } else {
        checks.groups = exp.groupRows.size;
        if (exp.summary.groups.length) showJobs(exp.summary.groups[0]);
        checks.jobs = exp.jobsBox.querySelectorAll("tbody tr").length;
        checks.replays = [...exp.jobsBox.querySelectorAll("tbody button")]
          .filter(b => b.textContent === "Replay").length;
        const panel = $("sensitivity");
        if (panel) {
          checks.sensitivity = {
            line: panel.querySelector(".verdictLine").textContent,
            columns: [...panel.querySelectorAll("th")].slice(2, -1).map(th => th.textContent),
            rows: panel.querySelectorAll("tbody tr").length
          };
        }
      }
    } else if (layers.length) {
      loaded = "run";
      render();
      const canvas = $("map");
      checks.map = canvas.width > 0 && canvas.height > 0 &&
        canvas.getContext("2d").getImageData(0, 0, canvas.width, canvas.height).data.some(v => v !== 0);
      checks.timeline = !$("slider").disabled && Number($("slider").max) === timeline.length - 1 &&
        $("markers").width > 0;
      checks.tabs = $("tabs").children.length === 3 && shown("tab-run");
      checks.events = eventItems.length;
      checks.eventRows = $("eventList").querySelectorAll(":scope > :not(.note)").length;
      checks.runs = layers.length;
      checks.frames = layers.map(l => l.run.count);
      checks.drones = run.ids.length;
      checks.models = $("runInfo").textContent.match(/model \d+/g) || [];
      checks.faults = [...new Set(layers.flatMap(l => l.run.events).filter(e => e.type === "fault").map(faultName))].sort();
      checks.failures = failItems.length;
      if (layers.some(l => l.run.dims === 3)) checks.view3d = test3d();
      else if (document.querySelector(".viewSwitch:not([hidden])")) {
        window.awTest.errors.push("a 2D run shows the Top / 3D switch");
      }
      selectDrone(selectedId);
      render();
      checks.droneTab = shown("tab-drone") && $("droneInfo").rows.length > 0;
      // Only for a run with a robustness timeline (P5c).
      if (run.robustness) {
        const margins = run.robustness.map(m => m.rho).filter(Number.isFinite);
        checks.robustness = { samples: run.robustness.length, min: Math.min(...margins),
          drawn: !$("robustness").hidden && $("robustness").width > 1 };
      }
      // Only for a run with injected spans or an A/B difference (P5e).
      if (run.faultSpans || run.diff) {
        checks.overlay = { rows: overlayRows.map(r => r.label),
          drawn: !$("overlayLanes").hidden && $("overlayLanes").width > 1,
          baseline: layerOn("baseline") && !!run.diff };
      }
      // Defense runs only, so non-defense fixtures' checks are unchanged (P4f).
      if (run.sensors.length) checks.layers = LAYERS.filter(([, , , has]) => has(run)).map(([k]) => k);
      if (failItems.length) {
        showFailure(failItems[0]);
        setTab("failure");
        render();
        checks.failureTab = shown("tab-failure") && $("failDetail").children.length > 0;
      }
    }
  } catch (e) {
    window.awTest.errors.push("test report: " + e.message);
  }
  window.awTest.write(loaded, checks);
}

// 3D runs: switches every map to 3D, tries it, and goes back to Top.
function test3d() {
  const boxes = maps.map(m => m.wrap.querySelector(".viewSwitch")).filter(box => !box.hidden);
  const button = (box, name) => box.querySelector("[data-view='" + name + "']");
  const out = {
    maps: maps.length,
    switches: boxes.length,
    enabled: boxes.filter(box => !button(box, "3d").disabled).length,
    note: boxes.some(box => !box.querySelector("span").hidden)
  };
  const painted = canvas => canvas.getContext("2d").getImageData(0, 0, canvas.width, canvas.height).data.some(v => v !== 0);
  boxes.forEach(box => button(box, "3d").click());
  setPos(timeline.length - 1);
  render();
  out.views = maps.filter(m => m.view3d).map(m => {
    const stats = m.view3d.stats();
    stats.labels = painted(m.wrap.querySelector(".over3d"));
    stats.flatHidden = m.canvas.style.visibility === "hidden";
    return stats;
  });
  out.fitButton = $("fitBtn").textContent;
  const first = maps.find(m => m.view3d);
  if (first) {
    // Every layer on, see-through obstacles too, in both themes.
    const kept = Object.values(layerBoxes).map(box => [box, box.checked]);
    for (const [box] of kept) box.checked = true;
    const themeBefore = prefs.theme;
    out.themes = ["light", "dark"].map(name => {
      prefs.theme = name;
      applyTheme();
      render();
      const stats = first.view3d.stats();
      return [stats.painted, stats.glError];
    });
    prefs.theme = themeBefore;
    for (const [box, was] of kept) box.checked = was;
    applyTheme();
    // A click on a drone selects it, a click on nothing deselects.
    selectDrone(null);
    render();
    const canvas = first.wrap.querySelector(".map3d");
    const click = (x, y) => {
      const at = canvas.getBoundingClientRect();
      const init = { bubbles: true, button: 0, pointerId: 1, clientX: at.left + x, clientY: at.top + y };
      canvas.dispatchEvent(new PointerEvent("pointerdown", init));
      canvas.dispatchEvent(new PointerEvent("pointerup", init));
    };
    const id = first.layers[0].run.ids[1], spot = first.view3d.screenOf(id);
    if (spot) click(...spot);
    out.picked = selectedId === id;
    click(1, canvas.clientHeight - 1);
    out.cleared = selectedId === null;
    selectDrone(id);
    render();
  }
  boxes.forEach(box => button(box, "top").click());
  render();
  out.top = maps.every(m => !m.view3d && m.canvas.style.visibility === "" &&
    m.wrap.querySelector(".map3d").hidden && painted(m.canvas));
  out.topFitButton = $("fitBtn").textContent;
  return out;
}

