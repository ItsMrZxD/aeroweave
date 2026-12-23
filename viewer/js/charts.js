"use strict";
/* ---- Charts ----------------------------------------------------------- */

// Each get(run, droneIndex) returns {x, y} (NaN = gap) or null if the run has no such data.
const CHARTS = [
  { title: "Speed", unit: "m/s", digits: 2, get: (r, i) => perFrame(r, i, s =>
    Math.hypot(r.data[s * FIELDS + 2], r.data[s * FIELDS + 3])) },
  { title: "Battery", unit: "%", digits: 0, max: 100, get: (r, i) =>
    r.showBattery ? perFrame(r, i, s => r.battery[s] * 100) : null },
  { title: "Distance to next waypoint", unit: "m", digits: 1, get: waypointDistance },
  { title: "Position error", unit: "m", digits: 2, get: errorSeries }
];

function perFrame(r, i, value) {
  const n = r.ids.length, y = new Float32Array(r.count);
  for (let f = 0; f < r.count; f++) {
    const s = f * n + i;
    y[f] = r.status[s] === ABSENT ? NaN : value(s, f);
  }
  return { x: r.t, y };
}

function waypointDistance(r, i) {
  const mine = r.waypoints.filter(w => w.drone === r.ids[i]).sort((a, b) => a.order - b.order);
  if (!mine.length) return null;
  let next = 0;
  return perFrame(r, i, (s, f) => {
    while (next < mine.length && mine[next].reachedAt <= r.t[f] + 1e-9) next++;
    if (next === mine.length) return NaN;        // all reached
    return Math.hypot(r.data[s * FIELDS] - mine[next].x, r.data[s * FIELDS + 1] - mine[next].y);
  });
}

function errorSeries(r, i) {
  if (!r.obs) return null;
  const x = new Float64Array(r.count - 1), y = new Float32Array(r.count - 1);
  for (let k = 1; k < r.count; k++) {
    const error = obsError(r, k, i);
    x[k - 1] = error ? error.t : r.t[k - 1];
    y[k - 1] = error ? error.e : NaN;
  }
  return { x, y };
}

let chartViews = [];         // [{spec, canvas, base, series, px, py}]
let chartKey;                // drone the chart bases were drawn for; undefined = redraw

for (const spec of CHARTS) makeChart(spec);

function makeChart(spec) {
  const canvas = make("canvas");
  canvas.hidden = true;
  canvas.setAttribute("aria-label", spec.title + " of the selected drone over time");
  $("charts").append(canvas);
  const chart = { spec, canvas, base: document.createElement("canvas"), series: [] };
  chartViews.push(chart);
  let dragging = false;
  const seek = ev => {
    const box = canvas.getBoundingClientRect();
    const t = chart.time(ev.clientX - box.left);
    setPlaying(false);
    setPos(indexAtOrBefore(timeline, t));
  };
  canvas.addEventListener("pointerdown", ev => {
    dragging = true;
    canvas.setPointerCapture(ev.pointerId);
    seek(ev);
  });
  canvas.addEventListener("pointermove", ev => { if (dragging) seek(ev); });
  canvas.addEventListener("pointerup", () => { dragging = false; });
  canvas.addEventListener("pointercancel", () => { dragging = false; });
  return chart;
}

function resetCharts() {
  chartKey = undefined;
  for (const l of layers) l.series = new Map();
  $("charts").hidden = !layers.length || !layerOn("charts");
}

function niceCeil(v) {
  if (!(v > 0)) return 1;
  const base = Math.pow(10, Math.floor(Math.log10(v)));
  return [1, 2, 2.5, 5, 10].map(m => m * base).find(s => s >= v - 1e-9);
}

const seriesColor = k => k ? "--s2" : layers.length > 1 ? "--s1" : "--normal";

function drawChartBases() {
  chartKey = selectedId;
  for (const chart of chartViews) {
    chart.series = layers.map(l => {
      const i = l.run.ids.indexOf(selectedId);
      if (i < 0) return null;
      const key = chart.spec.title + i;
      if (!l.series.has(key)) l.series.set(key, chart.spec.get(l.run, i));
      return l.series.get(key);
    });
    // With no drone selected the strip stays, empty, so the map does not jump.
    if (selectedId !== null) chart.canvas.hidden = !chart.series.some(Boolean);
  }
  // Sizes are read only after every chart is shown or hidden.
  const dpr = window.devicePixelRatio || 1;
  const left = 40, right = 12, top = 24, bottom = 20;
  for (const chart of chartViews) {
    if (chart.canvas.hidden) continue;
    const w = chart.canvas.clientWidth, h = chart.canvas.clientHeight;
    for (const c of [chart.canvas, chart.base]) {
      c.width = Math.max(1, Math.round(w * dpr));
      c.height = Math.max(1, Math.round(h * dpr));
    }
    let high = 0, low = 0;
    for (const s of chart.series) {
      if (s) for (const v of s.y) {
        if (v > high) high = v;
        if (v < low) low = v;
      }
    }
    // Only notes can be negative.
    const min = low < 0 ? -niceCeil(-low) : 0;
    const max = chart.spec.max || (low < 0 && !(high > 0) ? 0 : niceCeil(high));
    const t0 = timeline[0], span = Math.max(1e-9, timeline[timeline.length - 1] - t0);
    const px = t => left + (t - t0) / span * (w - left - right);
    const py = v => h - bottom - (v - min) / (max - min) * (h - top - bottom);
    Object.assign(chart, { w, h, dpr, px, py, top, bottom,
      time: x => t0 + Math.max(0, Math.min(1, (x - left) / (w - left - right))) * span });

    const ctx = chart.base.getContext("2d");
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.font = FONT;
    ctx.strokeStyle = theme["--line"];
    ctx.fillStyle = theme["--muted"];
    ctx.lineWidth = 1;
    ctx.textAlign = "right";
    ctx.textBaseline = "middle";
    ctx.beginPath();
    for (const v of [min, (min + max) / 2, max]) {
      ctx.moveTo(left, py(v));
      ctx.lineTo(w - right, py(v));
      ctx.fillText(String(+v.toPrecision(3)), left - 4, py(v));
    }
    ctx.stroke();
    ctx.textBaseline = "bottom";
    ctx.fillText((t0 + span).toFixed(1) + " s", w - right, h - 2);
    ctx.textAlign = "left";
    ctx.fillText(t0.toFixed(0) + " s", left, h - 2);
    ctx.lineWidth = 1.5;
    ctx.lineJoin = "round";
    chart.series.forEach((s, k) => {
      if (!s) return;
      ctx.strokeStyle = theme[seriesColor(k)];
      ctx.setLineDash(k ? [5, 3] : []);
      ctx.beginPath();
      let pen = false;
      for (let j = 0; j < s.y.length; j++) {
        if (Number.isNaN(s.y[j])) { pen = false; continue; }
        if (pen) ctx.lineTo(px(s.x[j]), py(s.y[j]));
        else ctx.moveTo(px(s.x[j]), py(s.y[j]));
        pen = true;
      }
      ctx.stroke();
    });
    ctx.setLineDash([]);
  }
}

function updateCharts() {
  if ($("charts").hidden) return;
  if (chartKey !== selectedId) drawChartBases();
  const now = timeline[pos];
  for (const chart of chartViews) {
    if (chart.canvas.hidden || !chart.px) continue;
    const ctx = chart.canvas.getContext("2d"), { spec, w, h, dpr, px, py } = chart;
    ctx.setTransform(1, 0, 0, 1, 0, 0);
    ctx.clearRect(0, 0, chart.canvas.width, chart.canvas.height);
    ctx.drawImage(chart.base, 0, 0);
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    const x = px(now);
    ctx.strokeStyle = theme["--accent"];
    ctx.lineWidth = 1;
    ctx.beginPath();
    ctx.moveTo(x, chart.top);
    ctx.lineTo(x, h - chart.bottom);
    ctx.stroke();
    ctx.textBaseline = "top";
    ctx.textAlign = "right";
    let edge = w - 12;
    // Current values, right to left so A ends up first.
    for (let k = chart.series.length - 1; k >= 0; k--) {
      const s = chart.series[k];
      if (!s || !s.y.length) continue;
      const j = indexAtOrBefore(s.x, now);
      const v = now > s.x[s.x.length - 1] + 0.5 || (s.gaps && Math.abs(now - s.x[j]) > 0.5) ? NaN : s.y[j];
      const color = theme[seriesColor(k)];
      ctx.font = BOLD;
      ctx.fillStyle = color;
      if (!Number.isNaN(v)) {
        circle(ctx, x, py(v), 3);
        ctx.fill();
      }
      const text = (layers.length > 1 ? TAGS[k] + " " : "") + num(v, spec.digits);
      ctx.fillText(text, edge, 4);
      edge -= ctx.measureText(text).width + 8;
    }
    ctx.textAlign = "left";
    ctx.fillStyle = theme["--text"];
    ctx.font = BOLD;
    ctx.fillText(spec.title + (spec.unit ? " (" + spec.unit + ")" : ""), 6, 4, Math.max(40, edge - 8));
  }
}

new ResizeObserver(() => { chartKey = undefined; requestRender(); }).observe($("charts"));

