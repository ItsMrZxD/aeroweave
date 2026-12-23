"use strict";
/* ---- Experiments ------------------------------------------------------ */

// Layout of an experiment folder: docs/design.md.
const KEY_METRICS = ["task_completion", "time_to_finish", "collisions", "min_separation", "path_length_mean",
  "path_smoothness", "mean_speed", "battery_used", "aoi_mean", "budget_overruns"];

const groupKey = g => JSON.stringify([g.scenario, g.variant, g.controller]);
const ruleText = r => spaced(String(r.metric)) + " " + r.stat + " " + r.op + " " + r.value;

async function readExperiment({ folder, files, runs }, token) {
  $("folderName").textContent = "Loading experiment ...";
  const warnings = [];
  const read = async name => (await files[name].get()).text();
  const json = async (name, required) => {
    if (!files[name]) {
      if (required) throw new Error("missing " + name + ".");
      warnings.push("No " + name + " in this folder.");
      return null;
    }
    try {
      return JSON.parse(await read(name));
    } catch (e) {
      if (required) throw new Error(name + " is broken: " + e.message);
      warnings.push(name + " is broken: " + e.message);
      return null;
    }
  };
  const summary = await json("summary.json", true);
  if (!summary || !Array.isArray(summary.groups)) throw new Error("summary.json has no groups list.");
  const definition = await json("experiment.json") || {};
  const thoroughness = await json("thoroughness.json");

  const results = [];
  if (files["results.jsonl"]) {
    let bad = 0;
    for (const line of (await read("results.jsonl")).split("\n")) {
      if (!line.trim()) continue;
      try {
        const r = JSON.parse(line);
        if (!r || typeof r !== "object") throw new Error("not a result");
        results.push(r);
      } catch (e) { bad++; }
    }
    if (bad) warnings.push("results.jsonl: skipped " + bad + " broken line(s).");
  } else {
    warnings.push("No results.jsonl: single runs cannot be listed.");
  }
  const name = String(definition.name || summary.name || folder || "experiment");
  return { kind: "experiment", name, folder, runs, summary, definition, thoroughness, results, warnings, picks: [], open: null };
}

function closeExperiment() {
  exp = null;
  $("backExpBtn").hidden = true;
  $("expView").replaceChildren();
}

// cells: strings, numbers, elements or {node, cls, title}
function tableRow(cells, tag) {
  const tr = make("tr");
  for (const cell of cells) {
    const o = cell !== null && typeof cell === "object" && !(cell instanceof Node) ? cell : { node: cell };
    const td = make(tag || "td", o.cls);
    if (o.node instanceof Node) td.append(o.node);
    else td.textContent = o.node === null || o.node === undefined || o.node === "" ? "-" : o.node;
    if (o.title) td.title = o.title;
    tr.append(td);
  }
  return tr;
}

function dataTable(head, rows) {
  const table = make("table", "data");
  table.createTHead().append(tableRow(head, "th"));
  table.createTBody().append(...rows);
  const wrap = make("div", "scroll");
  wrap.append(table);
  return wrap;
}

function block(title, ...children) {
  const section = make("section");
  section.append(make("h2", "", title), ...children);
  return section;
}

function checkbox(text, checked, onchange) {
  const label = make("label", "note"), box = make("input");
  box.type = "checkbox";
  box.checked = checked;
  box.onchange = () => onchange(box.checked);
  label.append(box, " " + text);
  return label;
}

const text = v => ({ node: v, cls: "text" });
const badge = (label, kind) => make("span", "badge " + verdictClass(kind), capital(String(label)));
const percent = v => Number.isFinite(v) ? Math.round(v * 100) : "?";

// "mean ± half width" for a numeric metric, "rate [low-high]" for a yes/no one.
function statCell(s) {
  if (!s || s.n === 0) return "-";
  if ("rate" in s) {
    return { node: percent(s.rate) + "%", title: "95% interval " + percent(s.ci_low) + " to " + percent(s.ci_high) + "%, n = " + s.n };
  }
  if (!Number.isFinite(s.mean)) return "-";
  const half = Number.isFinite(s.ci_low) && Number.isFinite(s.ci_high) ? (s.ci_high - s.ci_low) / 2 : null;
  return {
    node: fmt(s.mean) + (half === null ? "" : " ± " + fmt(half)),
    title: "min " + fmt(s.min) + ", max " + fmt(s.max) + ", std " + fmt(s.std) + ", n = " + s.n +
      (Number.isFinite(s.boot_ci_low)
        ? "\nbootstrap 95% interval (used by rules): " + fmt(s.boot_ci_low) + " to " + fmt(s.boot_ci_high) : "")
  };
}

function passBadge(group) {
  const s = (group.metrics || {}).success;
  if (!s || !Number.isFinite(s.rate)) return "-";
  const box = make("span");
  box.append(badge(percent(s.rate) + "%", s.rate > 0.999 ? "pass" : s.rate < 0.001 ? "fail" : "partial"),
    make("small", "", percent(s.ci_low) + "–" + percent(s.ci_high)));
  box.title = "Pass rate with 95% interval, n = " + s.n;
  return box;
}

// What a rule compared: an end of the interval, or the value itself.
const pText = v => Number.isFinite(v) ? v < 0.001 ? "<0.001" : v.toFixed(3) : "-";

const judgedOn = r => !r.bound || r.bound === "point" ? "value " + fmt(r.value) : r.bound + " bound " + fmt(r.compared);

function rulesBadge(group) {
  const rules = group.rules || [];
  if (!rules.length) return "-";
  const ok = rules.filter(r => r.pass).length;
  const el = badge(ok + " / " + rules.length, ok === rules.length ? "pass" : "fail");
  el.title = rules.map(r => (r.pass ? "pass  " : "fail  ") + ruleText(r.rule || {}) + "  (" + judgedOn(r) + ")").join("\n");
  return el;
}

function experimentWarnings() {
  const d = exp.definition, out = [];
  if (d.cheat) out.push("Cheat mode: sensors had no noise.");
  if (d.budget_mode === "skip" && d.compute_budget_ms !== null && d.compute_budget_ms !== undefined) {
    out.push("Compute budget in skip mode (" + d.compute_budget_ms + " ms): results depend on this PC's speed.");
  }
  const late = exp.results.filter(r => String(r.error || "").startsWith("timeout after")).length;
  if (late) out.push(late + " run(s) hit the run timeout: which runs do depends on this PC's speed.");
  const errors = exp.summary.groups.reduce((sum, g) => sum + (g.errors || 0), 0);
  if (errors) out.push(errors + " run(s) ended in an error.");
  return out.concat(exp.warnings);
}

function installExperiment(loaded) {
  exp = loaded;
  const d = exp.definition, engine = d.engine || {};
  const facts = [
    exp.results.length ? exp.results.length + " runs" : null,
    exp.summary.groups.length + " groups",
    Array.isArray(d.seeds) ? d.seeds.length + " seeds per group" : null,
    d.preset ? "preset " + d.preset : null,
    d.record ? "recorded: " + d.record : null,
    d.purpose === "confirmatory" ? "confirmatory (primary: " + (d.primary || []).join(", ") + ")" : d.purpose,
    d.git_commit ? "commit " + String(d.git_commit).slice(0, 8) : null,
    engine.name ? "engine " + [engine.name, engine.version].filter(Boolean).join(" ") : null,
    d.workers ? d.workers + " workers" : null,
    typeof d.start_time === "string" ? d.start_time.slice(0, 19).replace("T", " ") : null
  ];
  const parts = [make("h3", "", exp.name), make("p", "note", facts.filter(Boolean).join("  ·  "))];
  parts.push(...experimentWarnings().map(w => make("div", "warning mk square", w)));
  if (exp.summary.sensitivity) parts.push(sensitivityBlock(exp.summary.sensitivity));

  exp.summaryBox = make("div");
  exp.jobsBox = make("section");
  exp.jobsBox.hidden = true;
  exp.cause = null;
  parts.push(block("Summary: mean ± 95% interval (click a group to list its runs)",
    checkbox("All metrics", false, fillSummary), exp.summaryBox), exp.jobsBox);
  parts.push(rulesBlock(), pairedBlock(), thoroughnessBlock());

  exp.tray = make("div");
  exp.tray.id = "tray";
  parts.push(exp.tray);
  $("expView").replaceChildren(...parts.filter(Boolean));
  fillSummary(false);
  fillTray();
  showScreen("experiment");
  $("expView").scrollTop = 0;
}

/* Sensitivity: the same experiment under several noise presets. The keys are
   experiment.py's sensitivity_summary, the wording report.py's. */

const whereText = e => [e.scenario, e.variant, "controller" in e ? e.controller : e.a + " - " + e.b].join(" / ");
const plainRule = r => r.stat + "(" + r.metric + ") " + r.op + " " + r.value;
const directionText = v => v || "no clear difference";

function changeText(c) {
  if (c.kind === "rule") {
    const said = c.value === true ? "passes" : c.value === false ? "fails" : "is missing";
    return "rule " + plainRule(c.rule || {}) + " " + said + " on " + whereText(c);
  }
  return c.metric + " on " + whereText(c) + ": " + directionText(c.value) + ", was " + directionText(c.baseline);
}

function conclusionText(s) {
  if (s.survives) return "Conclusion holds under all presets";
  const parts = [];
  for (const name of s.presets || []) {
    const own = (s.changes || []).filter(c => c.preset === name);
    if (!own.length) continue;
    let said = own.slice(0, 3).map(changeText).join("; ");
    if (own.length > 3) said += "; and " + (own.length - 3) + " more";
    parts.push(name + " (" + said + ")");
  }
  return "Conclusion changes under: " + parts.join(", ");
}

// One row per rule and per comparison, one column per preset.
function sensitivityBlock(s) {
  const presets = s.presets || [], perPreset = s.per_preset || {};
  const rules = new Map(), counted = new Map(), others = new Map();
  const put = (rows, where, what, key, preset, value, node) => {
    if (!rows.has(key)) rows.set(key, { where, what, cells: {} });
    rows.get(key).cells[preset] = { value, node };
  };
  for (const preset of presets) {
    const part = perPreset[preset] || {};
    for (const r of part.rules || []) {
      const said = r.pass ? "pass" : "fail";
      put(rules, whereText(r), "rule " + ruleText(r.rule || {}), JSON.stringify([whereText(r), r.rule]),
        preset, r.pass, badge(said, said));
    }
    for (const c of part.comparisons || []) {
      let said = directionText(c.direction);
      if (!Number.isFinite(c.mean)) said = "no data";
      else if (c.direction) said += " (" + fmt(c.mean) + ")";
      put(c.counted ? counted : others, whereText(c), spaced(String(c.metric)),
        JSON.stringify([whereText(c), c.metric]), preset, c.direction ?? null, said);
    }
  }
  const rows = [];
  for (const group of [rules, counted, others]) {
    for (const { where, what, cells } of group.values()) {
      const all = presets.map(p => cells[p] || { value: null, node: "-" });
      const values = new Set(all.map(c => c.value));
      const before = (cells[s.baseline] || {}).value ?? null;
      let result = "same", cls = "";
      if (group === others) {
        if (values.size === 1 && values.has(null)) continue;     // says nothing
        result = "exploratory, not counted";
        cls = "wall";
      } else if (values.size > 1) {
        const newly = group === counted && before === null;
        result = newly ? "newly clear, not counted" : "changes";
        cls = newly ? "" : "sig";
      }
      const tr = tableRow([text(where), text(what), ...all.map(c => text(c.node)), text(result)]);
      tr.className = cls;
      rows.push(tr);
    }
  }
  const line = make("p", "verdictLine", conclusionText(s));
  const note = make("p", "note", "Changes against the baseline preset (" + s.baseline + "): " +
    (s.changes || []).length + ". Newly clear, not counted: " + (s.newly_clear || []).length +
    ". Compared: each rule's pass or fail, and the direction of each paired comparison on " +
    (s.metrics || []).map(m => spaced(String(m))).join(", ") +
    ". The sections below show the " + s.baseline + " preset.");
  const errors = presets.filter(p => p !== s.baseline && (perPreset[p] || {}).errors > 0)
    .map(p => make("div", "warning mk square", p + ": " + perPreset[p].errors + " run(s) ended in an error."));
  const out = block("Does the conclusion survive?", line, note, ...errors,
    rows.length ? dataTable([text("Where"), text("Rule or metric"), ...presets.map(p => text(p)), text("Result")], rows)
      : make("p", "note", "There are no rules and no comparisons, so there is little to hold."));
  out.id = "sensitivity";
  return out;
}

function numericMetrics(all) {
  const names = new Set();
  for (const g of exp.summary.groups) {
    for (const [name, s] of Object.entries(g.metrics || {})) {
      if (s && !("rate" in s) && s.n !== 0) names.add(name);
    }
  }
  const key = KEY_METRICS.filter(n => names.has(n));
  return all ? [...key, ...[...names].filter(n => !key.includes(n))] : key;
}

function fillSummary(all) {
  const groups = exp.summary.groups, names = numericMetrics(all);
  const bools = all ? [...new Set(groups.flatMap(g => Object.entries(g.metrics || {})
    .filter(([name, s]) => name !== "success" && s && "rate" in s).map(([name]) => name)))] : [];
  const why = groups.some(g => g.why);
  exp.groupRows = new Map();
  const rows = groups.map(g => {
    const open = make("button", "", String(g.controller));
    open.type = "button";
    const tr = tableRow([text(g.scenario), text(g.variant), text(open),
      { node: g.n + (g.errors ? " (" + g.errors + " err)" : "") },
      passBadge(g), rulesBadge(g), ...(why ? [whyCell(g)] : []),
      ...[...bools, ...names].map(name => statCell((g.metrics || {})[name]))]);
    tr.className = "group";
    tr.onclick = () => showJobs(g);
    exp.groupRows.set(groupKey(g), tr);
    return tr;
  });
  exp.summaryBox.replaceChildren(dataTable([text("Scenario"), text("Variant"), text("Controller"), "Runs",
    "Pass rate", "Rules", ...(why ? [text("Why")] : []), ...[...bools, ...names].map(metricTitle)], rows));
  markOpenGroup();
}

function markOpenGroup() {
  for (const [key, tr] of exp.groupRows) tr.classList.toggle("open", !!exp.open && key === groupKey(exp.open));
}

const jobLabel = r => [r.controller, r.variant, "seed " + r.seed].join(" · ");

function findRun(result) {
  if (!result.run) return null;
  const path = String(result.run).replace(/\\/g, "/").replace(/\/+$/, "");
  const full = exp.folder ? exp.folder + "/" + path : path;
  const name = path.slice(path.lastIndexOf("/") + 1);
  return exp.runs.find(r => r.folder === full) ||
    exp.runs.find(r => r.folder === name || r.folder.endsWith("/" + name)) || null;
}

function showJobs(group) {
  if (exp.open !== group) exp.cause = null;
  exp.open = group;
  markOpenGroup();
  fillJobs();
  exp.jobsBox.scrollIntoView({ block: "nearest" });
}

function fillJobs() {
  const group = exp.open;
  if (!group) return;
  const key = groupKey(group);
  const all = exp.results.filter(r => groupKey(r) === key);
  const jobs = exp.cause ? all.filter(r => hasPrimary(r, exp.cause)) : all;
  const names = ["task_completion", "time_to_finish", "collisions", "drones_lost", "min_separation",
    "path_length_mean", "mean_speed"].filter(n => all.some(r => r.metrics && Number.isFinite(r.metrics[n])));
  const rows = jobs.map(r => {
    const recorded = findRun(r);
    let open = "not recorded", pick = "-";
    if (recorded) {
      open = make("button", "", "Replay");
      open.type = "button";
      open.onclick = () => openRuns([r]);
      const at = exp.picks.indexOf(r);
      pick = make("button", at < 0 ? "" : "picked", at < 0 ? "Pick" : TAGS[at]);
      pick.type = "button";
      pick.title = "Pick two runs to compare, from any group";
      pick.onclick = () => togglePick(r);
    } else if (r.run) {
      open = "folder missing";
    }
    return tableRow([r.seed, badge(r.verdict || "unknown", r.verdict),
      ...names.map(n => fmt((r.metrics || {})[n])), open, pick,
      { node: r.error || ((r.metrics || {}).failed_rules || []).join("; "), cls: "text wrap" }]);
  });
  exp.jobsBox.hidden = false;
  const title = [group.scenario, group.variant, group.controller].join(" / ");
  const parts = whyPanel(group, title);
  parts.push(make("h2", "", "Runs: " + title + (exp.cause
    ? " with first flagged factor " + spaced(exp.cause) + " (" + jobs.length + " of " + all.length + ")"
    : " (" + jobs.length + ")")));
  if (exp.cause) {
    const showAll = make("button", "", "Show all runs");
    showAll.type = "button";
    showAll.onclick = () => { exp.cause = null; fillJobs(); };
    parts.push(showAll);
  }
  parts.push(jobs.length ? dataTable(["Seed", "Verdict", ...names.map(metricTitle), "Replay", "Compare", text("Problem")], rows)
    : make("p", "note", exp.cause ? "results.jsonl lists no run of this group with that cause."
      : "No runs listed for this group in results.jsonl."));
  exp.jobsBox.replaceChildren(...parts);
}

// Two picks at most; a third one replaces the older.
function togglePick(result) {
  const at = exp.picks.indexOf(result);
  if (at >= 0) exp.picks.splice(at, 1);
  else {
    exp.picks.push(result);
    if (exp.picks.length > 2) exp.picks.shift();
  }
  fillJobs();
  fillTray();
}

function fillTray() {
  const picks = exp.picks;
  exp.tray.hidden = !picks.length;
  if (!picks.length) return;
  const items = picks.map((r, k) => {
    const el = make("span");
    el.append(make("span", "tag" + TAGS[k], TAGS[k] + "  "), r.scenario + " · " + jobLabel(r));
    return el;
  });
  const go = make("button", "", picks.length < 2 ? "Pick one more run" : "Compare");
  go.type = "button";
  go.disabled = picks.length < 2;
  go.onclick = () => openRuns([...exp.picks]);
  const clear = make("button", "", "Clear");
  clear.type = "button";
  clear.onclick = () => {
    exp.picks.length = 0;
    fillJobs();
    fillTray();
  };
  exp.tray.replaceChildren(...items, go, clear);
}

// Reads the picked run folders now, not when the experiment was opened.
async function openRuns(results) {
  const token = ++loadToken, from = exp;
  showBanner("errorBox", "");
  try {
    const loaded = [];
    for (const r of results) {
      const run = await readRun(findRun(r), token);
      if (token !== loadToken || exp !== from) return;
      run.label = r.label || jobLabel(r) + (results.some(o => o.scenario !== r.scenario) ? " · " + r.scenario : "");
      loaded.push(run);
    }
    install(loaded);
  } catch (e) {
    if (token !== loadToken) return;
    showBanner("errorBox", "Could not open run: " + e.message);
    $("folderName").textContent = from.name;
  }
}

// "why" of a group: docs/design.md. Causes, most common first.
function topCauses(why) {
  const rank = name => { const k = CAUSES.indexOf(name); return k < 0 ? CAUSES.length : k; };
  return Object.entries((why && why.primary) || {})
    .filter(([, s]) => s && s.count > 0)
    .sort((a, b) => b[1].count - a[1].count || rank(a[0]) - rank(b[0]));
}

function whyCell(group) {
  const why = group.why;
  if (!why) return "-";
  const causes = topCauses(why);
  if (!causes.length) return { node: "no failures", cls: "text" };
  const [name, s] = causes[0], box = make("span");
  box.append(causeBadge(name), make("small", "", percent(s.share) + "%"));
  box.title = "First flagged factor:\n" + causes.map(([n, c]) => spaced(n) + "  " + percent(c.share) + "% (" + c.count + ")").join("\n") +
    "\nof " + why.failures + " failure(s)";
  return { node: box, cls: "text" };
}

const clamp01 = v => Math.max(0, Math.min(1, v));

// A share bar with an optional 95% interval whisker.
function shareBar(share, low, high) {
  const bar = make("span", "bar"), fill = make("i");
  fill.style.width = clamp01(share || 0) * 100 + "%";
  bar.append(fill);
  if (Number.isFinite(low) && Number.isFinite(high)) {
    const whisker = make("u");
    whisker.style.left = clamp01(low) * 100 + "%";
    whisker.style.width = (clamp01(high) - clamp01(low)) * 100 + "%";
    bar.append(whisker);
  }
  return bar;
}

function whyRow(tag, name, share, low, high, count) {
  const row = make(tag, "whyrow"), value = make("span", "", percent(share) + "%");
  const extra = [count === undefined ? null : "(" + count + ")",
    Number.isFinite(low) && Number.isFinite(high) ? percent(low) + (low < 0 ? " to " : "–") + percent(high) + "%" : null];
  value.append(make("small", "", " " + extra.filter(Boolean).join("  ")));
  row.append(name, shareBar(share, low, high), value);
  return row;
}

const hasPrimary = (result, cause) =>
  ((result.failure_causes || (result.metrics || {}).failure_causes || {})[cause] || 0) > 0;

// factor_rates: {factor: {failures, failures_ci, normal, normal_ci, stands_out}}.
// A plain number (older experiments) is the share of failures alone.
function fillFactors(box, factorRates, replayed) {
  const share = v => Number.isFinite(v) ? v : undefined;
  const rates = Object.entries(factorRates).map(([name, v]) => {
    const o = typeof v === "number" ? { failures: v } : v || {};
    return { name, failures: share(o.failures), failuresCi: o.failures_ci || [], normal: share(o.normal),
      normalCi: o.normal_ci || [], out: !!o.stands_out };
  }).filter(f => f.failures > 0 || f.normal > 0 || f.out)
    .sort((a, b) => b.out - a.out || (b.failures || 0) - (a.failures || 0));
  const compared = rates.some(f => f.normal !== undefined);
  box.append(make("p", "note", compared ? "Factors: share of failures vs share of normal flight where present"
    : "Factors: share of failures where present (no normal-flight data)"));
  for (const f of rates) {
    const item = make("div", "factor" + (f.out ? " out" : "")), name = make("span", "", spaced(f.name));
    if (f.out) name.append(" ", make("b", "standout mk square", "stands out"));
    item.append(name);
    const bars = [["In failures", f.failures, f.failuresCi, ""]];
    if (compared) bars.push(["In normal flight", f.normal, f.normalCi, " normal"]);
    for (const [label, value, ci, cls] of bars) {
      const row = whyRow("div", make("small", "", label), value, ci[0], ci[1]);
      row.className += cls;
      item.append(row);
    }
    box.append(item);
  }
  if (!rates.length) box.append(make("p", "note", "No factor was present."));
  box.append(make("p", "note", "Factors show what was going on, not proof of cause; " +
    (replayed ? "see Intervention effects (replay) for what changes." : "compare variants to see cause.")));
}

// why.proven: {p_base: {mean, ..}, tests_run: {test: n}, tests: {test: {effect: {mean, ci_low, ci_high, n},
// significant, proven: {count, share, ci_low, ci_high}}}, verdicts: {verdict: n}, not_reproduced, not_replayed}.
// Older output has prevented: {test: {count, share, ci_low, ci_high}} instead of tests.
function provenPanel(proven) {
  const box = make("div");
  const replicated = !!proven.tests;
  box.append(make("h2", "", "Intervention effects (replay)"), make("p", "note", replicated
    ? "Mean effect of each test: how much switching that off lowers the chance of the failure in replays, with 95% interval"
    : "Share of replayed failures that each test alone prevented, with 95% interval"));
  const base = proven.p_base;
  if (base && Number.isFinite(base.mean)) {
    box.append(make("p", "note", "Unchanged, with tiny noise: failures happen again in " + percent(base.mean) +
      "% of replays on average (p_base)"));
  }
  const last = name => name === "all_perfect" ? 1 : 0;
  const value = s => (replicated ? (s.effect || {}).mean : s.share) || 0;
  const tests = Object.entries((replicated ? proven.tests : proven.prevented) || {}).filter(([, s]) => s)
    .sort((a, b) => last(a[0]) - last(b[0]) || value(b[1]) - value(a[1]));
  for (const [name, s] of tests) {
    const label = make("span", "", capital(spaced(name)));
    if (last(name)) label.append(make("small", "", " (upper bound)"));
    if (!replicated) {
      const run = (proven.tests_run || {})[name];
      box.append(whyRow("div", label, s.share, s.ci_low, s.ci_high, run ? s.count + "/" + run : s.count));
      continue;
    }
    const e = s.effect || {}, won = s.proven || {};
    if (s.significant || e.ci_low > 0) label.append(" ", make("b", "standout mk square", "significant"));
    const row = whyRow("div", label, e.mean, e.ci_low === null ? undefined : e.ci_low,
      e.ci_high === null ? undefined : e.ci_high, "n " + e.n);
    row.className += " wide";
    if (Number.isFinite(won.share)) {
      row.title = "Effective in " + won.count + " failure(s), " + percent(won.share) + "% (95% interval " +
        percent(won.ci_low) + " to " + percent(won.ci_high) + "%)";
      row.lastChild.append(make("small", "", "  effective " + won.count));
    }
    box.append(row);
  }
  if (!tests.length) box.append(make("p", "note", "No replay results."));
  const verdicts = Object.entries(proven.verdicts || {}).sort((x, y) => y[1] - x[1]);
  if (verdicts.length) box.append(make("p", "note", "Verdicts (number of failures):"));
  for (const [name, count] of verdicts) {
    const line = make("div");
    line.append(make("b", "", count + " × "), verdictBadge(name));
    box.append(line);
  }
  const skipped = [[proven.not_reproduced, "not reproduced by the unchanged replay"],
    [proven.not_replayed, "not replayed"]].filter(([n]) => n > 0).map(([n, why]) => n + " " + why);
  if (skipped.length) box.append(make("div", "warning mk square", "Failures without tests: " + skipped.join(", ") + "."));
  return box;
}

function whyPanel(group, title) {
  const why = group.why;
  if (!why) return [];
  const heading = make("h2", "", "Why runs failed: " + title + " (" + (why.failures || 0) + " failures)");
  const causes = topCauses(why);
  if (!causes.length) return [heading, make("p", "note", "No failures in this group.")];
  const primary = make("div"), factors = make("div");
  primary.append(make("p", "note", "First flagged factor: share of failures, with 95% interval (click to list its runs)"));
  for (const [name, s] of causes) {
    const row = whyRow("button", causeBadge(name), s.share, s.ci_low, s.ci_high, s.count);
    row.type = "button";
    row.dataset.cause = name;
    row.classList.toggle("picked", exp.cause === name);
    row.onclick = () => {
      exp.cause = exp.cause === name ? null : name;
      fillJobs();
    };
    primary.append(row);
  }
  fillFactors(factors, why.factor_rates || {}, why.proven);
  const grid = make("div", "whygrid");
  grid.append(primary);
  if (why.proven) grid.append(provenPanel(why.proven));
  grid.append(factors);
  return [heading, grid];
}

function rulesBlock() {
  const all = exp.summary.groups.flatMap(g => (g.rules || []).map(r => ({ g, r })));
  // Older experiments compared the value itself and have no corrected p.
  const bounded = all.some(({ r }) => r.bound);
  const rows = all.map(({ g, r }) => {
    const result = make("span");
    result.append(badge(r.pass ? "pass" : "fail", r.pass ? "pass" : "fail"));
    if (r.cannot_pass) {
      result.append(make("small", "", "cannot pass with " + g.n + " seeds; " +
        (r.seeds_needed === null ? "no number is enough" : "needs \u2265 " + r.seeds_needed)));
    }
    return tableRow([text(g.scenario), text(g.variant), text(g.controller), text(ruleText(r.rule || {})), fmt(r.value),
      ...(bounded ? [judgedOn(r), pText(r.p_holm)] : []), result]);
  });
  const parts = [rows.length ? dataTable([text("Scenario"), text("Variant"), text("Controller"), text("Rule"),
    "Value", ...(bounded ? ["Judged on", "Holm p"] : []), "Result"], rows)
    : make("p", "note", "This experiment has no rules.")];
  if (bounded) {
    parts.push(make("p", "note", "A rule on a mean or a rate is judged on its 95% interval (\u2265 and > on the lower " +
      "bound, \u2264 and < on the upper one) unless it says \"bound\": \"point\"."));
  }
  return block("Rules", ...parts);
}

function pairedBlock() {
  const pairs = exp.summary.paired || [];
  // Newer experiments correct for the number of comparisons.
  const corrected = pairs.some(p => Object.values(p.metrics || {}).some(s => s && "p_holm" in s));
  const box = make("div");
  const fill = onlySignificant => {
    const rows = [];
    for (const p of pairs) {
      const entries = Object.entries(p.metrics || {}).filter(([, s]) => s && Number.isFinite(s.mean));
      const rank = name => WALL_METRICS.includes(name) ? 2 : name && KEY_METRICS.includes(name) ? 0 : 1;
      entries.sort((a, b) => rank(a[0]) - rank(b[0]));
      for (const [name, s] of entries) {
        const wall = WALL_METRICS.includes(name), adjusted = s.p_holm ?? s.q_bh;
        const sig = !wall && (corrected ? Number.isFinite(adjusted) && adjusted <= 0.05 : !!s.significant);
        if (onlySignificant && !sig) continue;
        const weak = Number.isFinite(s.r) && s.r < 0.3;
        const tr = tableRow([text(p.scenario), text(p.variant), text(p.a + " \u2212 " + p.b), text(metricTitle(name)),
          (s.mean > 0 ? "+" : "") + fmt(s.mean),
          Number.isFinite(s.ci_low) ? fmt(s.ci_low) + " to " + fmt(s.ci_high) : "-", s.n,
          ...(corrected ? [pText(s.p_holm), pText(s.q_bh),
            { node: fmt(s.r) + (weak ? " weak" : ""), title: weak ? "Pairing weak: trajectories diverge" : "" }] : []),
          sig ? "yes" : wall ? "wall clock" : "no"]);
        tr.className = sig ? "sig" : wall ? "wall" : "";
        rows.push(tr);
      }
    }
    box.replaceChildren(rows.length ? dataTable([text("Scenario"), text("Variant"), text("A \u2212 B"), text("Metric"),
      "Mean difference", "95% interval", "Seeds", ...(corrected ? ["Holm p", "BH q", "Seed r"] : []),
      "Significant"], rows)
      : make("p", "note", pairs.length ? "No significant differences." : "Only one controller: nothing to pair."));
  };
  fill(false);
  return block("Paired comparisons (same seeds; highlighted = " +
    (corrected ? "corrected value, Holm p or else BH q, at most 0.05)" : "the interval excludes 0)"),
    checkbox("Significant only", false, fill), box);
}

function thoroughnessBlock() {
  const t = exp.thoroughness;
  if (!t) return null;
  const grid = make("div", "cover");
  const chips = (list, cls) => {
    const el = make("div");
    for (const name of list) el.append(make("span", "chip mk" + cls, spaced(String(name))));
    if (!list.length) el.append(make("span", "note", "none"));
    return el;
  };
  const line = (label, covered, missing) => grid.append(make("b", "", label), chips(covered || [], ""), chips(missing || [], " no hollow"));
  grid.append(make("span"), make("h2", "", "Covered"), make("h2", "", "Not covered"));
  const tags = t.tags || {};
  const kinds = new Set([...Object.keys(tags.covered || {}), ...Object.keys(tags.not_covered || {})]);
  for (const kind of kinds) line("Tag: " + kind, (tags.covered || {})[kind], (tags.not_covered || {})[kind]);
  line("Conditions", (t.conditions || {}).covered, (t.conditions || {}).not_covered);
  line("Faults", (t.faults || {}).covered, (t.faults || {}).not_covered);
  if (t.causes) line("First flagged factors", t.causes.covered, t.causes.not_covered);
  const extra = [];
  if ((t.faults || {}).seen && t.faults.seen.length) extra.push("Fault events seen: " + t.faults.seen.map(spaced).join(", "));
  if (t.untagged_scenarios && t.untagged_scenarios.length) extra.push("Scenarios without tags: " + t.untagged_scenarios.join(", "));
  return block("Thoroughness", grid, ...extra.map(line => make("p", "note", line)));
}

