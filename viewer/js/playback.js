"use strict";
/* ---- Playback --------------------------------------------------------- */

function setPos(i) {
  if (!layers.length) return;
  pos = Math.max(0, Math.min(timeline.length - 1, i));
  playTime = timeline[pos];
  requestRender();
}

function setPlaying(on) {
  const next = on && timeline.length > 1;
  $("playBtn").textContent = next ? "Pause" : "Play";
  if (next === playing) return;
  playing = next;
  if (!playing) return;
  if (pos >= timeline.length - 1) setPos(0);
  playTime = timeline[pos];
  lastTick = null;
  requestAnimationFrame(tick);
}

function tick(now) {
  if (!playing) { lastTick = null; return; }
  if (lastTick !== null) {
    // Cap the gap so a hidden tab does not jump far ahead.
    const real = Math.min(0.25, Math.max(0, (now - lastTick) / 1000));
    playTime += real * Number($("speed").value);
    const next = indexAtOrBefore(timeline, playTime);
    if (next !== pos) {
      pos = next;
      render();
    }
    if (pos >= timeline.length - 1) {
      setPlaying(false);
      return;
    }
  }
  lastTick = now;
  requestAnimationFrame(tick);
}

$("playBtn").onclick = () => setPlaying(!playing);
$("backBtn").onclick = () => { setPlaying(false); setPos(pos - 1); };
$("fwdBtn").onclick = () => { setPlaying(false); setPos(pos + 1); };
$("slider").oninput = ev => setPos(Number(ev.target.value));
$("speed").onchange = ev => ev.target.blur();
$("droneSelect").onchange = ev => {
  ev.target.blur();
  selectDrone(ev.target.value === "" ? null : Number(ev.target.value));
};
for (const button of $("tabs").children) button.onclick = () => { button.blur(); setTab(button.dataset.tab); };
$("leftBtn").onclick = () => { $("leftBtn").blur(); prefs.left = !prefs.left; savePrefs(); applyPanels(); requestRender(); };
$("eventsBtn").onclick = () => {
  $("eventsBtn").blur();
  prefs.events = !prefs.events;
  savePrefs();
  applyPanels();
  currentRow = -2;
  requestRender();
};
$("themeBtn").onclick = () => {
  $("themeBtn").blur();
  prefs.theme = THEMES[(THEMES.indexOf(prefs.theme) + 1) % THEMES.length];
  savePrefs();
  applyTheme();
};
$("modeSelect").onchange = ev => { ev.target.blur(); setMaps(); };
$("closeCmpBtn").onclick = () => install([layers[0].run]);
$("backExpBtn").onclick = () => showScreen(exp.kind);

document.addEventListener("keydown", ev => {
  if (screenName !== "replay" || !layers.length || ev.ctrlKey || ev.altKey || ev.metaKey ||
    ev.target.tagName === "SELECT" || ev.target.type === "search") return;
  const actions = {
    " ": () => { if (!ev.repeat) setPlaying(!playing); },
    ArrowLeft: () => { setPlaying(false); setPos(pos - 1); },
    ArrowRight: () => { setPlaying(false); setPos(pos + 1); },
    Home: () => { setPlaying(false); setPos(0); },
    End: () => { setPlaying(false); setPos(timeline.length - 1); },
    f: fitCamera,
    F: fitCamera,
    Escape: () => selectDrone(null)
  };
  if (!actions[ev.key]) return;
  ev.preventDefault();
  actions[ev.key]();
});

