"""report.md: an experiment's results for a person to read."""

from .metrics import WALL_CLOCK_METRICS

# (metric, column title, decimals) of the summary table. A column no group has a
# value for is left out.
_COLUMNS = (
    ("task_completion", "task done", 2),
    ("collisions", "collisions", 2),
    ("drones_lost", "drones lost", 2),
    ("min_separation", "min gap (m)", 2),
    ("time_to_finish", "finish (s)", 1),
    ("path_length_mean", "path (m)", 1),
    ("path_smoothness", "turn (rad/m)", 3),
    ("mean_speed", "speed (m/s)", 2),
    ("battery_used", "battery used", 3),
    ("aoi_mean", "info age (s)", 3),
    ("budget_overruns", "over budget", 1),
)
# Always listed in the paired comparisons, like the primary metrics; others only
# if their interval excludes 0.
_PAIRED = ("task_completion", "collisions", "drones_lost", "min_separation",
           "time_to_finish", "path_length_mean")
ALPHA = 0.05             # for "significant after correction"
WEAK_PAIRING = 0.3       # a seed-wise correlation below this gets a note


def _table(header, rows):
    lines = ["| " + " | ".join(header) + " |",
             "|" + "---|" * len(header)]
    lines += ["| " + " | ".join(str(cell) for cell in row) + " |" for row in rows]
    return lines


def _number(value, decimals=3):
    if value is None:
        return "-"
    text = f"{value:.{decimals}f}"
    return text[1:] if text.startswith("-") and not float(text) else text


def _mean(summary, decimals):
    """mean ± half-width of the interval, and n if some runs had no value."""
    if summary is None or summary["mean"] is None:
        return "-"
    text = _number(summary["mean"], decimals)
    if summary["ci_low"] is not None:
        text += f" ± {_number((summary['ci_high'] - summary['ci_low']) / 2, decimals)}"
    return text


def _p(value):
    if value is None:
        return "-"
    return "<0.001" if value < 0.001 else f"{value:.3f}"


def _rate(summary):
    if summary is None or summary["rate"] is None:
        return "-"
    return (f"{100 * summary['rate']:.0f}% "
            f"[{100 * summary['ci_low']:.0f}, {100 * summary['ci_high']:.0f}]")


def warnings(experiment, results):
    found = []
    if experiment["cheat"]:
        found.append("Cheat mode is on: the sensors are noise-free.")
    budget = experiment["compute_budget_ms"]
    if budget is not None and experiment["budget_mode"] == "skip":
        found.append(f'Compute budget {budget} ms in "skip" mode: which commands are '
                     "thrown away depends on how fast this PC is, so the results do "
                     "not repeat exactly.")
    reasons = {}
    for line in results:
        for warning in line.get("warnings", ()):
            reasons.setdefault(warning, []).append(line)
    for warning, lines in list(reasons.items())[:10]:
        first = lines[0]
        found.append(f"{len(lines)} runs: {' '.join(warning.split())[:300]} (first: "
                     f"{first['scenario']}, {first['variant']}, {first['controller']}, "
                     f"seed {first['seed']})")
    broken = [line for line in results if line["verdict"] == "error"]
    late = sum(str(line["error"]).startswith("timeout after") for line in broken)
    if late:
        found.append(f"{late} runs hit the run timeout. Which runs do depends on how "
                     "fast this PC is, so the results may not repeat exactly.")
    if broken:
        found.append(f"{len(broken)} of {len(results)} runs ended in an error.")
        messages = {}
        for line in broken:
            key = " ".join(str(line["error"]).split())
            messages.setdefault(key, []).append(line)
        for message, lines in list(messages.items())[:10]:
            first = lines[0]
            found.append(f"{len(lines)}x `{message[:300]}` (first: {first['scenario']}, "
                         f"{first['variant']}, {first['controller']}, "
                         f"seed {first['seed']})")
        if len(messages) > 10:
            found.append(f"... and {len(messages) - 10} other error messages.")
    return found


def _primary_warnings(experiment, groups):
    """What a confirmatory experiment's primary metrics cannot do."""
    names = experiment.get("primary") or []
    kinds = {}
    for g in groups:
        for key, summary in g["metrics"].items():
            kinds[key] = "rate" if "rate" in summary else "mean"
    found = []
    missing = [name for name in names if name not in kinds]
    if missing:
        found.append(f"Primary metrics no run has (a typo?): {', '.join(missing)}.")
    rates = [name for name in names if kinds.get(name) == "rate"]
    if rates:
        found.append(f"Primary metrics that are rates ({', '.join(rates)}) are not "
                     "compared between controllers; only their rules are tested.")
    return found


def _summary_table(groups):
    columns = [c for c in _COLUMNS
               if any(g["metrics"].get(c[0], {}).get("mean") is not None for g in groups)
               and (c[0] != "budget_overruns"
                    or any(g["metrics"][c[0]]["max"] for g in groups if c[0] in g["metrics"]))]
    header = ["scenario", "variant", "controller", "n", "errors", "success"]
    header += [title for _key, title, _decimals in columns]
    rows = []
    for g in groups:
        row = [g["scenario"], g["variant"], g["controller"], g["n"], g["errors"],
               _rate(g["metrics"].get("success"))]
        for key, _title, decimals in columns:
            summary = g["metrics"].get(key)
            cell = _mean(summary, decimals)
            if summary and summary.get("boot_ci_low") is not None:
                cell += (f" (boot {_number(summary['boot_ci_low'], decimals)} to "
                         f"{_number(summary['boot_ci_high'], decimals)})")
            if summary and 0 < summary["n"] < g["n"]:
                cell += f" (n={summary['n']})"
            row.append(cell)
        rows.append(row)
    return _table(header, rows)


def _pass_table(groups, results):
    rows = []
    for g in groups:
        key = g["scenario"], g["variant"], g["controller"]
        verdicts = [line["verdict"] for line in results
                    if (line["scenario"], line["variant"], line["controller"]) == key]
        rows.append([*key, verdicts.count("pass"), verdicts.count("fail"),
                     verdicts.count("error"), _rate(g["metrics"].get("success"))])
    return _table(["scenario", "variant", "controller", "pass", "fail", "error",
                   "pass rate [95% CI]"], rows)


def _rules_section(rules, groups, confirmatory):
    if not rules:
        return ["No rules."]
    rows, short = [], 0
    for g in groups:
        for result in g["rules"]:
            rule = result["rule"]
            verdict = "pass" if result["pass"] else "**FAIL**"
            if confirmatory and result.get("exploratory"):
                verdict += " (exploratory)"
            if result.get("cannot_pass"):
                short += 1
                needed = result["seeds_needed"]
                verdict += (f": cannot pass with {g['n']} seeds; " + (
                    "no number of seeds is enough" if needed is None
                    else f"needs ≥ {needed}"))
            bound = result.get("bound", "point")
            judged = "value" if bound == "point" else f"{bound} bound"
            rows.append([g["scenario"], g["variant"], g["controller"],
                         f"{rule['stat']}({rule['metric']}) {rule['op']} {rule['value']}",
                         _number(result["value"]),
                         f"{judged} {_number(result.get('compared', result['value']))}",
                         _p(result.get("p")), _p(result.get("p_holm")), verdict])
    failed = sum(not r["pass"] for g in groups for r in g["rules"])
    corrected = sum(r.get("p_holm") is not None for g in groups for r in g["rules"])
    said = [f"{len(rows) - failed} of {len(rows)} passed."]
    if short:
        said[0] += (f" {short} cannot pass with this many seeds, even if no run goes "
                    "wrong.")
    which = "rules on primary metrics" if confirmatory else "rules"
    said += ["", "A rule on a mean or a rate is judged on its 95% interval: >= and > on "
             "the lower bound, <= and < on the upper bound (the bootstrap interval for "
             "skewed metrics). \"bound\": \"point\" in a rule compares the value "
             "itself. p: one-sided test that the rule holds (rates: exact binomial; "
             f"means: t-test). p (Holm): corrected over the {corrected} tested {which}. "
             "Pass/fail uses the uncorrected interval; a pass also survives the "
             "correction if p (Holm) is at most 0.025."]
    return [*said, "",
            *_table(["scenario", "variant", "controller", "rule", "value", "judged on",
                     "p", "p (Holm)", "result"], rows)]


def _paired_table(rows, corrections):
    """rows: [(pair, metric, entry)]. corrections: [(key, column title)], the
    first of which decides "significant"."""
    made = []
    for pair, key, d in rows:
        interval = ("-" if d["ci_low"] is None
                    else f"[{_number(d['ci_low'])}, {_number(d['ci_high'])}]")
        r = d.get("r")
        pairing = _number(r, 2)
        if r is not None and r < WEAK_PAIRING:
            pairing += " (pairing weak; trajectories diverge)"
        decides = d.get(corrections[0][0])
        made.append([pair["scenario"], pair["variant"], f"{pair['a']} - {pair['b']}",
                     key, _number(d["mean"]), interval, d["n"], _p(d.get("p")),
                     *(_p(d.get(c)) for c, _title in corrections),
                     _p(d.get("p_wilcoxon")), pairing,
                     "-" if decides is None else
                     "**yes**" if decides <= ALPHA else "no"])
    if not made:
        return ["Nothing to list."]
    return _table(["scenario", "variant", "a - b", "metric", "mean difference", "95% CI",
                   "n", "p", *(title for _c, title in corrections), "Wilcoxon p",
                   "r (seeds)", "significant after correction"], made)


def _paired_section(paired, confirmatory):
    if not paired:
        return ["Needs at least two controllers."]
    every = [(pair, key, d) for pair in paired for key, d in pair["metrics"].items()
             if key not in WALL_CLOCK_METRICS]
    rows = [(pair, key, d) for pair, key, d in every
            if d["mean"] is not None
            and (d["significant"] or key in _PAIRED
                 or confirmatory and not d.get("exploratory", True))]
    holm_n = sum(d.get("p_holm") is not None for _pair, _key, d in every)
    bh_n = sum(d.get("q_bh") is not None for _pair, _key, d in every)
    lines = ["Mean difference over the seeds both controllers have, with its 95% "
             "t-interval (not corrected). p: paired t-test. Wilcoxon p: signed-rank "
             "test (exact up to 25 non-zero differences), not corrected. r: seed-wise "
             "correlation of the two controllers' values; below "
             f"{WEAK_PAIRING}, sharing the seed paired them poorly. Significant after "
             f"correction: the corrected value is at most {ALPHA}. Listed: the main "
             "metrics, and any other whose interval excludes 0 (all are in "
             "summary.json); the corrections count every comparison, listed or not."]
    if not confirmatory:
        return [*lines, "",
                f"Exploratory. Correction: Holm over {holm_n} comparisons (decides "
                f"\"significant\"); Benjamini-Hochberg q over {bh_n}.", "",
                *_paired_table(rows, [("p_holm", "p (Holm)"), ("q_bh", "q (BH)")])]
    primary = [row for row in rows if not row[2]["exploratory"]]
    others = [row for row in rows if row[2]["exploratory"]]
    return [*lines, "", "### Primary metrics (confirmatory)", "",
            f"Correction: Holm over {holm_n} comparisons.", "",
            *_paired_table(primary, [("p_holm", "p (Holm)")]),
            "", "### Other metrics (exploratory)", "",
            f"Correction: Benjamini-Hochberg over {bh_n} comparisons. A finding here "
            "is a lead to confirm in a new experiment.", "",
            *_paired_table(others, [("q_bh", "q (BH)")])]


def _share(share, interval):
    if share is None:
        return "-"
    return _rate({"rate": share, "ci_low": interval[0], "ci_high": interval[1]})


def _why_section(groups, results):
    lines = ["A failure is a collision, a lost drone or a controller error. Its first "
             "flagged factor is the first factor present, in priority order, shortly "
             "before it: a correlation, not a cause "
             "(explanations.json of a run says more). Normal flight (same moments): "
             "for each failure, up to 3 windows of other drones that had none, "
             "ending at the same time; a random window of the run where there was no "
             "such drone. Shares with their 95% Wilson interval, which treats the "
             "cases as independent. Factors are not exclusive; one stands out if its "
             "interval in failures lies above the one in normal flight. wind and "
             "degraded_sensors are context, never the first flagged factor."]
    without = []
    for g in groups:
        why = g["why"]
        key = g["scenario"], g["variant"], g["controller"]
        if not why["failures"]:
            without.append(" / ".join(key))
            continue
        own = [line for line in results
               if (line["scenario"], line["variant"], line["controller"]) == key]
        runs = sum(bool(line.get("failures")) for line in own)
        random_ones = sum(not w.get("matched", True) for line in own
                          for w in line.get("normal_windows", ()))
        rows = [[cause, d["count"], _rate({"rate": d["share"], **d})]
                for cause, d in why["primary"].items()]
        rates = sorted(why["factor_rates"].items(),
                       key=lambda item: -item[1]["failures"])
        factors = [[name, _share(d["failures"], d["failures_ci"]),
                    _share(d["normal"], d["normal_ci"]),
                    "**yes**" if d["stands_out"] else "no"]
                   for name, d in rates if d["failures"] or d["normal"]]
        lines += ["", f"### {' / '.join(key)}", "",
                  f"{why['failures']} failures in {runs} of {g['n']} runs; "
                  f"{why['normal_windows']} windows of normal flight "
                  f"({random_ones} not matched in time).", "",
                  *_table(["First flagged factor", "failures", "share [95% CI]"], rows),
                  "",
                  *_table(["factor", "in failures",
                           "in normal flight (same moments)", "stands out"],
                          factors), "",
                  "Factors show what was going on, not proof of cause; compare "
                  "variants to see cause."]
    if without:
        lines += ["", f"No failures: {'; '.join(without)}."]
    return lines


def _effect(summary):
    """mean [95% CI] of a test's effect."""
    if summary["ci_low"] is None:
        return _number(summary["mean"], 2)
    return (f"{_number(summary['mean'], 2)} [{_number(summary['ci_low'], 2)}, "
            f"{_number(summary['ci_high'], 2)}]")


def _verdict(name):
    """A replay verdict as the report shows it."""
    return name.replace("caused_by:", "intervention effect:", 1)


def _effects_section(groups):
    lines = ["Each failure (the first few of every run) was flown again from a "
             "checkpoint shortly before it: first exactly, which has to fail the same "
             "way, then several times per condition with tiny jitter on what the "
             "controller observes, the same jitter in every condition. A condition "
             "is the baseline (nothing changed) or a test (one source of trouble "
             "switched off, all random draws kept; all_perfect: every test at once). "
             "p_base and p_test: the share of replicas in which the drone failed "
             "within 1 s of the original time. Effect = p_base - p_test, here as the "
             "mean over the failures with its 95% t-interval; significant: the "
             "interval lies above 0. Effective in: the failures where the effect is "
             "at least 0.5 and the lower end of that failure's own 95% interval "
             "(Newcombe, paired replicas) is above 0. Verdicts: fragile = p_base "
             "below 0.5 (tiny changes avoid it: mostly bad luck); intervention effect "
             "= single tests effective; algorithm = not even all_perfect is; "
             "combination = only all_perfect is; inconclusive = no test qualifies and "
             "the interval of all_perfect includes 0. An effect says what changes in "
             "the simulator when a source of trouble is removed. The intervals treat "
             "the failures as independent (the two drones of one collision are not)."]
    without = []
    for g in groups:
        found = g["why"]["proven"]
        key = " / ".join((g["scenario"], g["variant"], g["controller"]))
        total = found["failures"] + found["not_reproduced"] + found["not_replayed"]
        if not total:
            without.append(key)
            continue
        said = f"{found['failures']} of {total} failures replayed"
        if found["not_replayed"]:
            said += f", {found['not_replayed']} past the limit per run"
        if found["not_reproduced"]:
            said += (f", **{found['not_reproduced']} not reproduced** (a bug, or a "
                     "controller that keeps state outside itself)")
        lines += ["", f"### {key}", "", said + "."]
        if not found["failures"]:
            continue
        base = found["p_base"]
        lines[-1] += (f" p_base: mean {_number(base['mean'], 2)}, from "
                      f"{_number(base['min'], 2)} to {_number(base['max'], 2)}.")
        rows = [[name, _effect(d["effect"]),
                 f"{d['proven']['count']} of {found['tests_run'][name]}",
                 "**yes**" if d["significant"] else "no"]
                for name, d in found["tests"].items()]
        verdicts = [[_verdict(name), count] for name, count in found["verdicts"].items()]
        lines += ["", *_table(["test", "mean effect [95% CI]", "effective in",
                               "significant (CI low > 0)"], rows),
                  "", *_table(["verdict", "failures"], verdicts)]
    if without:
        lines += ["", f"No failures: {'; '.join(without)}."]
    return lines


def _thoroughness_section(covered):
    def listed(values):
        return ", ".join(values) if values else "none"

    rows = [[f"tag: {key}", listed(values),
             listed(covered["tags"]["not_covered"][key])]
            for key, values in covered["tags"]["covered"].items()]
    rows += [[title, listed(covered[key]["covered"]), listed(covered[key]["not_covered"])]
             for key, title in (("conditions", "conditions"), ("faults", "fault kinds"),
                                ("causes", "failure causes"))]
    if "replay_tests" in covered:
        rows.append(["replay tests", listed(covered["replay_tests"]["covered"]),
                     listed(covered["replay_tests"]["not_covered"])])
    lines = _table(["", "covered", "not covered"], rows)
    if covered["untagged_scenarios"]:
        lines += ["", "Scenarios without tags: "
                      f"{listed(covered['untagged_scenarios'])}."]
    return lines


def _tier_sections(tiers, groups):
    """The summary, one tier at a time."""
    lines = ["The benchmark's tiers are summed up apart. The first table of a tier "
             "takes the runs of all its scenarios together (its intervals treat them "
             "as alike, which scenarios are not); the second lists them one by one."]
    for tier, found in tiers.items():
        rows = [[g["variant"], g["controller"], g["n"], g["errors"],
                 _rate(g["metrics"]["success"]),
                 *(_mean(g["metrics"][key], 2)
                   for key in ("task_completion", "collisions", "drones_lost")),
                 f"{g['rules_passed']} of {g['rules']}" if g["rules"] else "-"]
                for g in found["groups"]]
        own = [g for g in groups if g["scenario"] in found["scenarios"]]
        lines += ["", f"### Tier: {tier}", "",
                  f"Scenarios: {', '.join(found['scenarios'])}.", "",
                  *_table(["variant", "controller", "n", "errors", "success",
                           "task done", "collisions", "drones lost", "rules passed"],
                          rows),
                  "", *_summary_table(own)]
    return lines


def _where(entry):
    """Which group, or which pair of controllers, a conclusion is about."""
    who = (entry["controller"] if "controller" in entry
           else f"{entry['a']} - {entry['b']}")
    return " / ".join((entry["scenario"], entry["variant"], who))


def _rule_text(rule):
    return f"{rule['stat']}({rule['metric']}) {rule['op']} {rule['value']}"


def _direction(value):
    return value or "no clear difference"


def _change(change):
    if change["kind"] == "rule":
        said = {True: "passes", False: "fails", None: "is missing"}[change["value"]]
        return f"rule {_rule_text(change['rule'])} {said} on {_where(change)}"
    return (f"{change['metric']} on {_where(change)}: "
            f"{_direction(change['value'])}, was {_direction(change['baseline'])}")


def conclusion_line(sensitivity, shown=3):
    """One line: does the conclusion hold? shown: changes named per preset."""
    if sensitivity["survives"]:
        return "Conclusion holds under all presets"
    parts = []
    for name in sensitivity["presets"]:
        own = [c for c in sensitivity["changes"] if c["preset"] == name]
        if not own:
            continue
        said = "; ".join(_change(c) for c in own[:shown])
        if len(own) > shown:
            said += f"; and {len(own) - shown} more"
        parts.append(f"{name} ({said})")
    return f"Conclusion changes under: {', '.join(parts)}"


def _survival_section(sensitivity):
    presets, per_preset = sensitivity["presets"], sensitivity["per_preset"]
    baseline = sensitivity["baseline"]
    # (where, what) -> {preset: (the conclusion, the cell)}, in three groups
    rules, counted, others = {}, {}, {}
    for name in presets:
        for r in per_preset[name]["rules"]:
            row = rules.setdefault((_where(r), f"rule {_rule_text(r['rule'])}"), {})
            row[name] = (r["pass"], "pass" if r["pass"] else "**FAIL**")
        for c in per_preset[name]["comparisons"]:
            rows = counted if c["counted"] else others
            said = _direction(c["direction"])
            if c["mean"] is None:
                said = "no data"
            elif c["direction"]:
                said += f" ({_number(c['mean'])})"
            row = rows.setdefault((_where(c), c["metric"]), {})
            row[name] = (c["direction"], said)
    table = []
    for rows in (rules, counted, others):
        for (where, what), row in rows.items():
            cells = [row.get(name, (None, "-")) for name in presets]
            values = {value for value, _said in cells}
            before = row.get(baseline, (None, "-"))[0]
            if rows is others:
                if values == {None}:      # says nothing: left out
                    continue
                result = "exploratory, not counted"
            elif len(values) == 1:
                result = "same"
            elif rows is counted and before is None:
                result = "newly clear, not counted"
            else:
                result = "**changes**"
            table.append([where, what, *(said for _value, said in cells), result])
    changed, newly = len(sensitivity["changes"]), len(sensitivity["newly_clear"])
    lines = [f"**{conclusion_line(sensitivity)}**", "",
             f"Changes against the baseline preset ({baseline}): {changed}. Newly "
             f"clear, not counted: {newly}. The conclusion is each rule's pass or "
             "fail, and the direction of each paired comparison on the conclusion "
             f"metrics ({', '.join(sensitivity['metrics'])}): a - b higher or lower if "
             "its 95% interval (not corrected for the number of comparisons) excludes "
             "0; success and other rates count as 0 or 1 for every seed. It changes if "
             "a rule flips, or a direction the baseline has turns into the opposite or "
             "into no clear difference. A comparison that is unclear in the baseline "
             "and clear under another preset is newly clear. Other metrics are "
             "exploratory; those unclear under every preset are left out. Metrics that "
             "depend on how fast the PC is are not compared.", ""]
    if not table:
        return [*lines, "There are no rules and no comparisons, so there is little "
                "to hold."]
    return [*lines, *_table(["where", "rule or metric", *presets, "result"], table)]


def sensitivity_text(experiment, sensitivity, found):
    """The top report.md of a sensitivity experiment. experiment: the content of
    one preset's experiment.json. found: {preset: its warnings()}."""
    presets = sensitivity["presets"]
    seeds = experiment["seeds"]
    lines = [
        f"# Sensitivity: {experiment['name']}", "",
        f"- Presets: {', '.join(presets)} (python/aeroweave/presets.py says what "
        "each changes)",
        f"- Started {experiment['start_time']}, {experiment['workers']} workers",
        f"- Engine {experiment['engine']['name']} {experiment['engine']['version']}, "
        f"Python {experiment['python']}, commit {experiment['git_commit'] or 'unknown'}",
        f"- The same {len(seeds)} seeds under every preset: "
        f"{', '.join(map(str, seeds))}",
        *_benchmark_lines(experiment),
    ]
    warned = [f"{name}: {warning}" for name in presets
              for warning in found.get(name, ())]
    if warned:
        lines += ["", "## Warnings", ""] + [f"- {warning}" for warning in warned]
    reports = [[name, part["runs"], part["errors"],
                f"{sum(r['pass'] for r in part['rules'])} of {len(part['rules'])}",
                f"[{name}/report.md]({name}/report.md)"]
               for name, part in sensitivity["per_preset"].items()]
    lines += ["", "## Does the conclusion survive?", "",
              *_survival_section(sensitivity),
              "", "## Reports per preset", "",
              *_table(["preset", "runs", "errors", "rules passed", "report"], reports)]
    return "\n".join(lines) + "\n"


def _benchmark_lines(experiment):
    if not experiment["benchmark"]:
        return []
    lines = [f"- Benchmark: {experiment['benchmark']}"]
    if experiment.get("benchmark_model"):
        lines.append(f"- Engine model {experiment['benchmark_model']}: the benchmark's, "
                     "for the scenarios that set none")
    return lines


def text(experiment, results, summary, covered):
    """The whole report. experiment: the content of experiment.json."""
    seeds = experiment["seeds"]
    confirmatory = experiment.get("purpose") == "confirmatory"
    purpose = (f"confirmatory (primary metrics: {', '.join(experiment['primary'])})"
               if confirmatory else
               "exploratory (findings are leads, not yet confirmed)")
    lines = [
        f"# Experiment: {experiment['name']}", "",
        f"- Purpose: {purpose}",
        f"- Started {experiment['start_time']}, {experiment['workers']} workers",
        f"- Engine {experiment['engine']['name']} {experiment['engine']['version']}, "
        f"Python {experiment['python']}, commit {experiment['git_commit'] or 'unknown'}",
        f"- {len(experiment['scenarios'])} scenarios x {len(experiment['variants'])} "
        f"variants x {len(experiment['controllers'])} controllers x {len(seeds)} seeds "
        f"= {len(results)} runs",
        f"- Seeds: {', '.join(map(str, seeds))}",
    ]
    lines += _benchmark_lines(experiment)
    if experiment.get("preset"):
        lines.append(f"- Preset: {experiment['preset']} (one of a sensitivity run)")
    groups = summary["groups"]
    found = warnings(experiment, results) + _primary_warnings(experiment, groups)
    if found:
        lines += ["", "## Warnings", ""] + [f"- {warning}" for warning in found]
    lines += ["", "## Summary", "",
              "Mean ± half-width of the 95% confidence interval (Student's t); success: "
              "rate [95% Wilson interval]. \"boot a to b\": for skewed metrics, the 95% "
              "percentile bootstrap interval of the mean (2000 resamples), which rules "
              "use. \"-\": no value.", "",
              *(_tier_sections(summary["tiers"], groups) if summary.get("tiers")
                else _summary_table(groups)),
              "", "## Pass rates", "", *_pass_table(groups, results),
              "", "## Why runs failed", "", *_why_section(groups, results)]
    if experiment.get("counterfactual"):
        lines += ["", "## Intervention effects (replay)", "", *_effects_section(groups)]
    lines += ["", "## Rules", "",
              *_rules_section(experiment["rules"], groups, confirmatory),
              "", "## Paired comparisons", "",
              *_paired_section(summary["paired"], confirmatory),
              "", "## Thoroughness", "", *_thoroughness_section(covered)]
    for tier, own in covered.get("tiers", {}).items():
        lines += ["", f"### Tier: {tier}", "", *_thoroughness_section(own)]
    return "\n".join(lines) + "\n"
