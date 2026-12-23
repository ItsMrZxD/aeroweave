"use strict";
/* ---- Failure search --------------------------------------------------- */

// Layout of a search folder: docs/design.md.
async function readSearch({ folder, files, runs }, token) {
  $("folderName").textContent = "Loading search ...";
  const warnings = [];
  const read = async name => (await files[name].get()).text();
  let curves;
  try {
    curves = JSON.parse(await read("curves.json"));
  } catch (e) {
    throw new Error("curves.json is broken: " + e.message);
  }
  if (!curves || !METHODS.some(([m]) => curves[m])) throw new Error("curves.json has no ga or random curve.");
  let definition = {};
  if (files["search.json"]) {
    try {
      definition = JSON.parse(await read("search.json")) || {};
    } catch (e) {
      warnings.push("search.json is broken: " + e.message);
    }
  }
  const lines = async name => {
    const out = [];
    if (!files[name]) {
      warnings.push("No " + name + " in this folder.");
      return out;
    }
    let bad = 0;
    for (const line of (await read(name)).split("\n")) {
      if (!line.trim()) continue;
      try {
        const o = JSON.parse(line);
        if (!o || typeof o !== "object") throw new Error("not an object");
        out.push(o);
      } catch (e) { bad++; }
    }
    if (bad) warnings.push(name + ": skipped " + bad + " broken line(s).");
    return out;
  };
  const evaluations = await lines("evaluations.jsonl");
  const cases = await lines("confirm.jsonl");
  const name = String(definition.name || curves.name || folder || "search");
  // The verdict, scoped to what was searched, is only in the report.
  let verdict = [];
  if (files["report.md"]) {
    const found = (await read("report.md")).replace(/\r/g, "").split("\n## Verdict\n")[1];
    if (found) verdict = found.split("\n## ")[0].split("\n").filter(line => line.trim());
  }
  return { kind: "search", name, folder, runs, definition, curves, evaluations, cases, verdict, warnings };
}

function svg(tag, attrs, ...children) {
  const el = document.createElementNS("http://www.w3.org/2000/svg", tag);
  for (const [k, v] of Object.entries(attrs)) el.setAttribute(k, v);
  el.append(...children);
  return el;
}

// An empty chart with axes. Returns the svg and the value -> pixel functions.
function plotFrame(label, xName, yName, x1, y1) {
  const W = 480, H = 280, left = 42, right = 18, top = 22, bottom = 34;
  const px = v => left + v / x1 * (W - left - right);
  const py = v => H - bottom - v / y1 * (H - top - bottom);
  const root = svg("svg", { viewBox: "0 0 " + W + " " + H, role: "img", "aria-label": label });
  const say = (x, y, anchor, t) => root.append(svg("text", { x, y, "text-anchor": anchor }, String(t)));
  for (let k = 0; k <= 4; k++) {
    const x = x1 * k / 4, y = y1 * k / 4;
    root.append(svg("path", { class: "gridline", d: "M" + left + " " + py(y) + "H" + (W - right) }));
    say(left - 5, py(y) + 4, "end", +y.toPrecision(3));
    say(px(x), H - bottom + 14, "middle", +x.toPrecision(3));
  }
  say((left + W - right) / 2, H - 4, "middle", xName);
  say(4, 11, "start", yName);
  return { root, px, py };
}

function plotBox(title, chart, keys) {
  const box = make("div", "plot"), key = make("div", "key");
  for (const [cls, label] of keys) {
    const item = make("span");
    item.append(make("i", "mk " + METHOD_MARKS[cls]), label);
    key.append(item);
  }
  box.append(make("b", "", title), chart, key);
  return box;
}

const highest = list => list.reduce((m, v) => v > m ? v : m, 0);

function curvePlot(curves) {
  const lines = METHODS.map(([m, label]) => {
    const c = curves[m] || {}, y = c.distinct || [];
    const x = c.evaluations || y.map((_, k) => k + 1);
    return { m, label, points: y.map((v, k) => [x[k], v]).filter(p => p.every(Number.isFinite)) };
  });
  const x1 = Math.max(1, highest(lines.flatMap(l => l.points.map(p => p[0]))));
  // Four equal steps, with less empty room than niceCeil of the whole range.
  const y1 = 4 * niceCeil(highest(lines.flatMap(l => l.points.map(p => p[1]))) / 4);
  const { root, px, py } = plotFrame("Distinct failures found against evaluations", "Evaluations",
    "Distinct failures", x1, y1);
  for (const line of lines) {
    if (!line.points.length) continue;
    // A step line: the count holds until the next failure is found.
    let last = 0;
    const path = [[0, 0]];
    for (const [x, y] of line.points) {
      path.push([x, last], [x, y]);
      last = y;
    }
    root.append(svg("polyline", { class: line.m, points: path.map(([x, y]) => px(x) + "," + py(y)).join(" ") },
      svg("title", {}, line.label + ": " + last + " distinct failure(s)")));
  }
  return plotBox("Distinct failures: GA vs random", root, lines.map(l =>
    [l.m, l.label + (l.points.length ? " (" + l.points[l.points.length - 1][1] + ")" : " (no data)")]));
}

// A knob value: number, bool, choice, rect or fault.
function knobText(v) {
  if (typeof v === "number") return fmt(v);
  if (v === null || typeof v !== "object") return String(v);
  if ("enabled" in v) {
    if (!v.enabled) return "off";
    return spaced(String(v.fault)) + " at " + fmt(v.at) + " s for " + fmt(v.duration) + " s, strength " +
      fmt(v.strength) + ", drone " + [].concat(v.drone).join(", ");
  }
  if ("w" in v && "h" in v) return fmt(v.w) + " \u00d7 " + fmt(v.h) + " at " + fmt(v.x) + ", " + fmt(v.y);
  return JSON.stringify(v);
}

function noveltyPlot(evaluations) {
  const points = evaluations.filter(e => Number.isFinite(e.badness));
  const novelty = e => Number.isFinite(e.novelty) ? e.novelty : 0;
  const x1 = niceCeil(highest(points.map(e => e.badness))), y1 = niceCeil(highest(points.map(novelty)));
  const { root, px, py } = plotFrame("Badness against novelty of every evaluation", "Badness (higher = worse)",
    "Novelty", x1, y1);
  // Invalid ones first, so they do not cover the others.
  const ordered = [...points].sort((a, b) => !!b.invalid - !!a.invalid);
  for (const e of ordered) {
    const method = e.method === "random" ? "random" : "ga";
    const cls = e.invalid ? "invalid" : method, cx = px(e.badness), cy = py(novelty(e));
    // GA is round and random is square, so the colour is not the only difference.
    const dot = method === "ga" ? svg("circle", { class: cls, cx, cy, r: 3 })
      : svg("rect", { class: cls, x: cx - 3, y: cy - 3, width: 6, height: 6 });
    dot.append(svg("title", {}, [
      (method === "ga" ? "GA" : "Random") + ", generation " + e.generation + ", #" + e.index,
      "badness " + fmt(e.badness) + ", novelty " + fmt(e.novelty),
      e.invalid ? "invalid: " + e.invalid : e.primary ? "failed: " + spaced(String(e.primary)) : "no failure",
      ...Object.entries(e.knobs || {}).map(([k, v]) => k + ": " + knobText(v))
    ].join("\n")));
    root.append(dot);
  }
  const invalid = points.filter(e => e.invalid).length;
  return plotBox("Evaluations: badness vs novelty (" + points.length + ")", root,
    [["ga", "GA"], ["random", "Random"], ["invalid", "Invalid (" + invalid + ")"]]);
}

function casesTable(all) {
  const cases = exp.cases.filter(c => all || c.confirmed);
  if (!cases.length) {
    return make("p", "note", exp.cases.length ? "No case was confirmed (" + exp.cases.length + " were re-run)."
      : "No cases listed in confirm.jsonl.");
  }
  const knobs = [...new Set(cases.flatMap(c => Object.keys(c.knobs || {})))];
  const equal = exp.definition.confirm === "equal", decided = cases.some(c => c.decision);
  const rows = cases.map(c => {
    let open = c.run ? "folder missing" : "not recorded";
    if (findRun(c)) {
      open = make("button", "", "Replay");
      open.type = "button";
      open.onclick = () => openRuns([{ run: c.run, label: exp.name + " \u00b7 case " + c.case }]);
    }
    const rate = make("span", "", percent(c.failure_rate) + "%");
    rate.append(make("small", "", percent(c.ci_low) + "\u2013" + percent(c.ci_high) + "%  (" +
      c.failures + "/" + c.n + ")"));
    const cause = causeBadge(c.primary);
    cause.title = Object.entries(c.causes || {}).map(([n, k]) => spaced(n) + " " + k).join("\n");
    const members = c.members || {};
    return tableRow([c.case, ...(all ? [badge(c.confirmed ? "yes" : "no", c.confirmed ? "pass" : "")] : []),
      { node: rate, title: "Failure rate on fresh seeds, with 95% interval" },
      ...(decided ? [text(spaced(String(c.decision || "-")))] : []), { node: cause, cls: "text" }, open,
      text(c.method === "random" ? "Random" : "GA"), { node: (members.ga || 0) + " / " + (members.random || 0) },
      fmt(c.badness), ...knobs.map(k => text(c.knobs && k in c.knobs ? knobText(c.knobs[k]) : "-"))]);
  });
  return dataTable(["Case", ...(all ? ["Confirmed"] : []), "Failure rate", ...(decided ? [text("Decision")] : []),
    text("First flagged factor"), "Replay", text(equal ? "Drawn from" : "Worst found by"), "Hits GA / random",
    "Badness", ...knobs.map(k => text(spaced(k)))], rows);
}

// 95% Wilson score interval of k successes in n, as stats.py computes it.
function wilson(k, n) {
  const z = 1.96, p = k / n, scale = 1 + z * z / n;
  const middle = (p + z * z / (2 * n)) / scale;
  const half = z * Math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / scale;
  return [k === 0 ? 0 : Math.max(0, middle - half), k === n ? 1 : Math.min(1, middle + half)];
}

// With "confirm": "equal" each method's cases are a random draw of its distinct
// failures, so the shares that were confirmed can be compared.
function methodRates() {
  const title = "Confirmed failure rate per method";
  if (exp.definition.confirm !== "equal") {
    return block(title, make("p", "note", "Not compared: this search confirmed the worst failures of both methods " +
      "together, which is not a random sample of either."));
  }
  const rates = METHODS.map(([m, label]) => {
    const own = exp.cases.filter(c => c.method === m), won = own.filter(c => c.confirmed).length;
    const distinct = ((exp.curves[m] || {}).distinct || []).slice(-1)[0];
    return { label, distinct, n: own.length, won, ci: own.length ? wilson(won, own.length) : null };
  });
  const rows = rates.map(r => tableRow([text(r.label), r.distinct, r.n, r.won,
    r.ci ? percent(r.won / r.n) + "%" : "-", r.ci ? intervalText(r.ci[0], r.ci[1]) : "-"]));
  const [ga, random] = rates;
  const note = !ga.ci || !random.ci ? "The methods cannot be compared: one of them has no case."
    : ga.ci[0] <= random.ci[1] && random.ci[0] <= ga.ci[1] ? "The intervals overlap: no clear difference between GA and random."
      : "The intervals do not overlap: " + (ga.won / ga.n > random.won / random.n ? "GA" : "random") +
        " has the higher confirmed rate.";
  return block(title, make("p", "note", "The share of each method's randomly drawn distinct failures that was confirmed."),
    dataTable([text("Method"), "Distinct failures", "Drawn", "Confirmed", "Confirmed rate", "95% interval"], rows),
    make("p", "note", note));
}

function installSearch(loaded) {
  exp = loaded;
  const d = exp.definition, c = d.controller || {};
  const confirmed = exp.cases.filter(x => x.confirmed).length;
  const facts = [
    d.scenario, c.class,
    d.budget ? "budget " + d.budget + " per method" : null,
    Array.isArray(d.screen_seeds) ? d.screen_seeds.length + " screen seeds" : null,
    confirmed + " of " + exp.cases.length + " cases confirmed",
    d.git_commit ? "commit " + String(d.git_commit).slice(0, 8) : null,
    d.workers ? d.workers + " workers" : null,
    Number.isFinite(d.run_time_s) ? "run time " + Math.round(d.run_time_s) + " s" : null
  ];
  const plots = make("div", "plots"), table = make("div");
  plots.append(curvePlot(exp.curves), noveltyPlot(exp.evaluations));
  const fill = all => table.replaceChildren(casesTable(all));
  $("expView").replaceChildren(make("h3", "", exp.name),
    make("p", "note", facts.filter(Boolean).join("  \u00b7  ")),
    ...exp.warnings.map(w => make("div", "warning mk square", w)),
    ...(exp.verdict.length ? [block("Verdict", ...exp.verdict.map(line => make("p", "verdictLine", line)))] : []),
    methodRates(),
    block("Search progress (hover a point for its knob values)", plots),
    block("Confirmed cases", checkbox("Show unconfirmed cases too", false, fill), table));
  fill(false);
  showScreen("search");
  $("expView").scrollTop = 0;
}

