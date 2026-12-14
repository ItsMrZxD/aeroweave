"""Statistical regression gating between two controller versions (docs/p5-spec.md, P5d).

Version A (the baseline) and version B (the candidate) fly a declared scenario
profile: strata (a scenario and a fault schedule), each with its own list of
seeds. Both get the same (scenario, seed, fault schedule), so the engine draws the
same noise for both (common random numbers), and every spec is judged on each pair.

    report = regress("profiles/regression-round.json", Courier, Candidate,
                     "specs/regression.json")
    report.verdict          # "regression", "no-regression" or "inconclusive"
    report.differential     # the cases where B fails a spec and A passes it

The verdict
    regression      a harm test fired: B fails more (exact McNemar on the pairs that
                    differ) or keeps significantly less than A's robustness minus the
                    margin (t-test), for one spec, pooled or in one stratum; Holm (or
                    Benjamini-Hochberg) over all of those.
    no-regression   every spec passed both non-inferiority tests on the pooled cases:
                    the added failure rate is below rate_margin (Newcombe), and the
                    loss of robustness below the spec's margin. All must pass, so no
                    correction is needed. A difference that is merely not significant
                    is never enough.
    inconclusive    neither, at the largest sample; or held-out seeds did not confirm.

The robustness margin of a spec is slack_fraction of the slack A has: the median of
A's positive robustness on calibration seeds that are used for nothing else.

Sequential stopping: the cases are looked at when each stratum has looks[0],
looks[1] ... of them, and look k may only spend alpha * (looks[k] - looks[k-1]) /
looks[-1]. By the union bound the chance of a false alarm over all looks is at
most alpha. A verdict is then tried again on held-out seeds.

Determinism (determinism.py): both versions are qualified on the first case of
every stratum, and a spec whose pass or fail differs between reruns makes it D2
too. Pairing is licensed for D0 and D1 only. For D2, B flies its own seeds and
the unpaired tests are used (Fisher, unpaired Newcombe, Welch); there are then no
pairs, so no differential set.

What a verdict does not say: it holds for this profile, these specs and these
versions. A spec with no slack (a count, or one A already fails often) gets margin
0, and then its robustness may not drop at all. "no-regression" speaks of the pooled mix, not of each stratum, nor of
anything the profile does not draw. The t-tests are approximate (differences are
often skewed), and qualification samples one case per stratum only.
"""

import hashlib
import json
import math
import statistics
import tempfile
from dataclasses import asdict, dataclass, field
from pathlib import Path

from .defense_metrics import compare
from .determinism import qualify_runs
from .falsify import _runner, score_run
from .faultsched import FaultSchedule
from .oracle import Trace, load_specs
from .scenario import ScenarioError, load_scenario, scenario_hash
from .stats import (benjamini_hochberg, fisher_greater, holm, mcnemar_exact, mean_summary,
                    newcombe_paired, t_tail, t_test, wilson)
from .worldfile import resolve_scenario

PROFILE_FORMAT = 1
VERDICTS = ("regression", "no-regression", "inconclusive")
LOOKS = (10, 20, 40)                # cases per stratum
CALIBRATION_SEEDS = 20              # per stratum, A only, for the margins
QUALIFY_REPEATS = 3
UNPAIRED_OFFSET = 1_000_000         # B's seeds when pairing is not licensed
_CORRECTIONS = {"holm": holm, "bh": benjamini_hochberg}
_ROOT = Path(__file__).resolve().parents[2]


# --- the profile ----------------------------------------------------------------

def _file(path, folder):
    """A path in a profile: as given, beside the profile, or in the repository."""
    for base in (Path(), folder, _ROOT):
        if base is not None and (base / path).is_file():
            return base / path
    raise ScenarioError(f"profile: no file {str(path)!r}")


class Profile:
    """A declared, hashable distribution of cases.

        {"format": 1, "name": "...",
         "scenarios": {"round": "scenarios/x.json" or a scenario},
         "faults":    {"none": null, "dropout": a FaultSchedule dict},
         "strata":    [{"name": "...", "scenario": "round", "faults": "none"}],
         "seed": 1000}

    "faults" and "strata" may be left out: without strata every scenario is flown
    with every fault schedule. Every stratum gets the same number of seeds, so the
    pooled cases weigh the strata alike. "seed" is the first seed used.
    """

    def __init__(self, scenarios, faults=None, strata=None, *, seed=0, name="",
                 folder=None):
        if type(seed) is not int or seed < 0:
            raise ScenarioError(f"profile: seed must be a whole number >= 0, got {seed!r}")
        if not isinstance(scenarios, dict) or not scenarios:
            raise ScenarioError('profile: "scenarios" must name at least one scenario')
        loaded = {k: resolve_scenario(load_scenario(
            v if isinstance(v, dict) else _file(v, folder)))
            for k, v in scenarios.items()}
        schedules = {k: (v if v is None or isinstance(v, FaultSchedule)
                         else FaultSchedule.from_dict(v))
                     for k, v in (faults or {"none": None}).items()}
        if strata is None:
            strata = [{"name": f"{s}/{f}", "scenario": s, "faults": f}
                      for s in loaded for f in schedules]
        self.strata = {}
        for item in strata:
            if set(item) != {"name", "scenario", "faults"}:
                raise ScenarioError('profile: a stratum is {"name", "scenario", "faults"}')
            if item["scenario"] not in loaded or item["faults"] not in schedules:
                raise ScenarioError(f"profile: stratum {item['name']!r} names a scenario "
                                    "or fault schedule that is not there")
            if item["name"] in self.strata:
                raise ScenarioError(f"profile: two strata are called {item['name']!r}")
            self.strata[item["name"]] = (loaded[item["scenario"]],
                                         schedules[item["faults"]])
        if not self.strata:
            raise ScenarioError("profile: no strata")
        self.seed = seed
        self.name = str(name)

    @classmethod
    def from_dict(cls, data, folder=None):
        if not isinstance(data, dict) or data.get("format") != PROFILE_FORMAT:
            raise ScenarioError(f'a profile is an object with "format": {PROFILE_FORMAT}')
        unknown = set(data) - {"format", "name", "note", "scenarios", "faults", "strata",
                               "seed"}
        if unknown:
            raise ScenarioError(f"profile: {sorted(unknown)[0]!r} is not a known key")
        return cls(data.get("scenarios"), data.get("faults"), data.get("strata"),
                   seed=data.get("seed", 0), name=data.get("name", ""), folder=folder)

    @classmethod
    def load(cls, path):
        path = Path(path)
        return cls.from_dict(json.loads(path.read_text(encoding="utf-8-sig")), path.parent)

    def scenario(self, stratum, seed):
        """The scenario of one case, the fault schedule applied for its seed."""
        base, schedule = self.strata[stratum]
        return schedule.apply(base, seed) if schedule else dict(base)

    @property
    def hash(self):
        """sha256 over the strata (scenario and schedule hashes) and the first seed;
        names of the profile and of its files are not part of it."""
        content = {"format": PROFILE_FORMAT, "seed": self.seed,
                   "strata": {name: [scenario_hash(s), f.hash if f else None]
                              for name, (s, f) in self.strata.items()}}
        return hashlib.sha256(json.dumps(content, sort_keys=True,
                                         separators=(",", ":")).encode("utf-8")).hexdigest()


# --- one case -------------------------------------------------------------------

@dataclass(frozen=True)
class Outcome:
    """One version, one case, one spec."""

    failed: bool                    # the spec was violated, or the controller raised
    robustness: float | None        # None after an error
    error: bool = False


def outcomes_of(run_result, specs):
    """{spec id: Outcome} of a recorded run, judged as falsify.score_run() does."""
    if run_result.verdict == "error":
        return {s.id: Outcome(True, None, True) for s in specs}
    trace = Trace.from_run(run_result.path)
    scores = {s.id: score_run(run_result, s, trace=trace) for s in specs}
    return {i: Outcome(score.violates, score.robustness) for i, score in scores.items()}


# --- the tests ------------------------------------------------------------------

def _welch_p(a, b, shift, side):
    """p that mean(b) - mean(a) is above (side 1) or below (-1) shift, or None."""
    if len(a) < 2 or len(b) < 2:
        return None
    va, vb = statistics.variance(a) / len(a), statistics.variance(b) / len(b)
    away = statistics.fmean(b) - statistics.fmean(a) - shift
    if not va + vb:
        return 1.0 if not away else (0.0 if side * away > 0 else 1.0)
    df = (va + vb) ** 2 / (va ** 2 / (len(a) - 1) + vb ** 2 / (len(b) - 1))
    return t_tail(side * away / math.sqrt(va + vb), df)


def _rate_upper(a, b, paired, z):
    """The upper bound of (failure rate of B) - (that of A), from 0/1 lists."""
    if paired:
        pairs = list(zip(a, b))
        return newcombe_paired(pairs.count((1, 1)), pairs.count((0, 1)),
                               pairs.count((1, 0)), pairs.count((0, 0)), z=z)[1]
    p_a, p_b = sum(a) / len(a), sum(b) / len(b)
    a_low = wilson(sum(a), len(a), z)[0]
    b_high = wilson(sum(b), len(b), z)[1]
    return min(1.0, p_b - p_a + math.hypot(b_high - p_b, p_a - a_low))


def _column(rows, spec, margin):
    """(failures as 0/1, robustness) of one spec. A controller error counts as far
    below the requirement as the margin is wide, at least 1."""
    worst = -max(margin, 1.0)
    return ([int(r[spec].failed) for r in rows],
            [worst if r[spec].error else r[spec].robustness for r in rows])


def judge(a, b, margins, *, alpha, rate_margin=0.05, paired=True, correction="holm",
          by_stratum=True):
    """All tests of one look.

    a, b:    {(stratum, seed): {spec id: Outcome}}; paired needs the same keys
    margins: {spec id: how much robustness B may lose}
    alpha:   what this look may spend

    Returns {"harm": [...], "rest": [...], "regression": bool, "non_inferior": bool}:
    a harm row per spec, group ("all" or a stratum) and test ("rate", "slack")
    with p and p_adjusted; a "rest" row per spec with the non-inferiority results.
    """
    if paired and a.keys() != b.keys():
        raise ValueError("paired testing needs the same cases for A and B")
    if not a or not b:
        raise ValueError("no cases")
    strata = sorted({s for s, _ in a})
    groups = ["all"] + (strata if by_stratum and len(strata) > 1 else [])
    z = statistics.NormalDist().inv_cdf(1 - alpha)
    harm, rest = [], []
    for spec, margin in margins.items():
        for group in groups:
            rows_a = [a[k] for k in sorted(a) if group in ("all", k[0])]
            rows_b = [b[k] for k in sorted(b) if group in ("all", k[0])]
            fail_a, rho_a = _column(rows_a, spec, margin)
            fail_b, rho_b = _column(rows_b, spec, margin)
            row = {"spec": spec, "group": group, "n_a": len(fail_a), "n_b": len(fail_b),
                   "fail_a": sum(fail_a), "fail_b": sum(fail_b)}
            if paired:
                only_a = sum(x and not y for x, y in zip(fail_a, fail_b))
                only_b = sum(y and not x for x, y in zip(fail_a, fail_b))
                row.update(only_a=only_a, only_b=only_b)
                p_rate = mcnemar_exact(only_a, only_b) if only_b > only_a else 1.0
                change = [y - x for x, y in zip(rho_a, rho_b)]
                shift = statistics.fmean(change)
                p_slack = t_test(mean_summary(change), value=-margin, side=-1)
            else:
                more = sum(fail_b) / len(fail_b) > sum(fail_a) / len(fail_a)
                p_rate = (min(1.0, 2 * fisher_greater(sum(fail_b), len(fail_b),
                                                      sum(fail_a), len(fail_a)))
                          if more else 1.0)
                shift = statistics.fmean(rho_b) - statistics.fmean(rho_a)
                p_slack = _welch_p(rho_a, rho_b, -margin, -1)
            harm.append({**row, "test": "rate", "p": p_rate,
                         "effect": row["fail_b"] / row["n_b"] - row["fail_a"] / row["n_a"]})
            # Only a loss beyond the margin is harm.
            harm.append({**row, "test": "slack", "effect": shift,
                         "p": p_slack if shift < -margin else 1.0})
            if group != "all":
                continue
            upper = _rate_upper(fail_a, fail_b, paired, z)
            if paired and len(change) > 1 and min(change) >= 0:
                p_kept = 0.0                    # no pair lost anything
            elif paired:
                p_kept = t_test(mean_summary(change), value=-margin, side=1)
            else:
                p_kept = _welch_p(rho_a, rho_b, -margin, 1)
            rest.append({"spec": spec, "margin": margin, "rate_upper": upper,
                         "rate_ok": upper < rate_margin, "slack_change": shift,
                         "slack_p": p_kept,
                         "slack_ok": p_kept is not None and p_kept <= alpha})
    for row, value in zip(harm, _CORRECTIONS[correction]([r["p"] for r in harm])):
        row["p_adjusted"] = value
    return {"harm": harm, "rest": rest,
            "regression": any(r["p_adjusted"] is not None and r["p_adjusted"] <= alpha
                              for r in harm),
            "non_inferior": all(r["rate_ok"] and r["slack_ok"] for r in rest)}


def calibrate(base, specs, slack_fraction=0.25):
    """{spec id: robustness margin}: slack_fraction of the median positive
    robustness in base ({case: {spec id: Outcome}}), which is version A on seeds
    that are not used for the test itself."""
    return {s.id: slack_fraction * statistics.median(
        0.0 if o[s.id].error else max(o[s.id].robustness, 0.0) for o in base.values())
        for s in specs}


def _fired(result, alpha):
    return [(r["spec"], r["group"], r["test"]) for r in result["harm"]
            if r["p_adjusted"] is not None and r["p_adjusted"] <= alpha]


# --- the gate -------------------------------------------------------------------

@dataclass(frozen=True)
class Decision:
    verdict: str                    # one of VERDICTS
    paired: bool
    looks: list                     # judge() of each look, with "n" and "alpha"
    held_out: dict | None           # judge() on the held-out seeds, if tried
    n: int                          # cases per stratum at the last look
    a: dict = field(repr=False)     # every outcome that was used, A and B
    b: dict = field(repr=False)
    reason: str = ""


def check_looks(looks):
    looks = tuple(looks)
    if not looks or any(type(n) is not int or n < 2 for n in looks) \
            or any(x >= y for x, y in zip(looks, looks[1:])):
        raise ValueError(f"looks must be whole numbers >= 2 that rise, got {looks!r}")
    return looks


def gate(fetch_a, fetch_b, strata, margins, *, looks=LOOKS, held_out=None, alpha=0.05,
         rate_margin=0.05, paired=True, correction="holm", by_stratum=True, first_seed=0):
    """The sequential test with held-out confirmation, without any flying.

    fetch_a(cases) / fetch_b(cases) -> {case: {spec id: Outcome}} for the
    (stratum, seed) cases; each case is asked for once. held_out: cases per
    stratum to confirm with (None: looks[-1], 0: no confirmation).
    """
    looks = check_looks(looks)
    if not 0 < alpha < 1:
        raise ValueError(f"alpha must be between 0 and 1, got {alpha!r}")
    if not 0 <= rate_margin < 1:
        raise ValueError(f"rate_margin must be from 0 to 1, got {rate_margin!r}")
    if correction not in _CORRECTIONS:
        raise ValueError(f'correction must be "holm" or "bh", got {correction!r}')
    held_out = looks[-1] if held_out is None else held_out
    offset = 0 if paired else UNPAIRED_OFFSET
    options = {"rate_margin": rate_margin, "paired": paired, "correction": correction,
               "by_stratum": by_stratum}

    def cases(start, stop, shift=0):
        return [(s, first_seed + shift + i) for s in strata for i in range(start, stop)]

    a, b, seen, done = {}, {}, [], 0
    verdict = "inconclusive"
    reason = "neither harm nor non-inferiority was shown with the largest sample"
    for n in looks:
        a.update(fetch_a(cases(done, n)))
        b.update(fetch_b(cases(done, n, offset)))
        spend = alpha * (n - done) / looks[-1]
        done = n
        result = judge(a, b, margins, alpha=spend, **options)
        seen.append({"n": n, "alpha": spend, **result})
        if result["regression"]:
            verdict, reason = "regression", f"a harm test fired at {n} per stratum"
            break
        if result["non_inferior"]:
            verdict = "no-regression"
            reason = f"every spec was non-inferior at {n} per stratum"
            break

    confirmation = None
    if held_out and verdict != "inconclusive":
        extra_a = fetch_a(cases(looks[-1], looks[-1] + held_out))
        extra_b = fetch_b(cases(looks[-1], looks[-1] + held_out, offset))
        confirmation = judge(extra_a, extra_b, margins, alpha=alpha, **options)
        a.update(extra_a)
        b.update(extra_b)
        if verdict == "regression":
            # Only what fired is asked again, corrected for that many tests.
            flagged = set(_fired(seen[-1], seen[-1]["alpha"]))
            again = [r for r in confirmation["harm"]
                     if (r["spec"], r["group"], r["test"]) in flagged]
            adjusted = _CORRECTIONS[correction]([r["p"] for r in again])
            confirmed = any(p is not None and p <= alpha for p in adjusted)
        else:
            confirmed = confirmation["non_inferior"] and not confirmation["regression"]
        if confirmed:
            reason += ", and held-out seeds confirm it"
        else:
            reason = f"{verdict} at {done} per stratum, not confirmed on held-out seeds"
            verdict = "inconclusive"
    return Decision(verdict, paired, seen, confirmation, done, a, b, reason)


# --- the whole chain ------------------------------------------------------------

@dataclass(frozen=True)
class DiffCase:
    """B fails the spec and A passes it, on the same case. For a minimal repro:
    minimise(case.scenario, spec, B, case.seed, reference=A)."""

    spec: str
    stratum: str
    seed: int
    robustness_a: float
    robustness_b: float | None          # None: B raised an error
    scenario: dict = field(repr=False)  # the fault schedule already applied


@dataclass(frozen=True)
class Report:
    verdict: str
    reason: str
    paired: bool
    determinism: dict                   # {"a": level, "b": level}
    margins: dict                       # {spec id: robustness margin}
    n: int                              # cases per stratum at the last look
    looks: list
    held_out: dict | None
    differential: tuple                 # DiffCases, B's worst first; () if unpaired
    flights: int                        # runs judged, calibration included
    settings: dict
    profile_sha256: str
    specs_sha256: str
    metrics: dict | None = None         # defense_metrics.compare() of metrics=

    def to_dict(self):
        """For an evidence bundle; the differential cases without their scenarios
        (profile.scenario(stratum, seed) gives them again)."""
        out = {k: getattr(self, k) for k in (
            "verdict", "reason", "paired", "determinism", "margins", "n", "looks",
            "held_out", "flights", "settings", "profile_sha256", "specs_sha256",
            "metrics")}
        out["differential"] = [{k: v for k, v in asdict(c).items() if k != "scenario"}
                               for c in self.differential]
        return out


def _level(profile, run_once, specs, seed, engine):
    """The worst determinism level over the first case of every stratum."""
    worst = "D0"
    for stratum in profile.strata:
        scenario = profile.scenario(stratum, seed)
        judged = []
        with tempfile.TemporaryDirectory() as folder:
            def once(s, **options):
                result = run_once(scenario, s, **options)
                result = getattr(result, "run", result)
                judged.append({i: o.failed
                               for i, o in outcomes_of(result, specs).items()})
                return result

            level = qualify_runs(once, repeats=QUALIFY_REPEATS, seed=seed,
                                 runs_dir=folder, engine=engine).level
        if any(j != judged[0] for j in judged):
            level = "D2"
        worst = max(worst, level)
    return worst


def _flyer(profile, run_once, specs, metrics, bundles):
    """fetch(cases) for gate(): fly and judge each case."""
    def fetch(cases):
        out = {}
        for case in cases:
            stratum, seed = case
            with tempfile.TemporaryDirectory() as folder:
                result = run_once(profile.scenario(stratum, seed), seed,
                                  runs_dir=folder, name="case")
                result = getattr(result, "run", result)         # a TeamResult
                out[case] = outcomes_of(result, specs)
                if metrics and result.verdict != "error":
                    bundles[case] = metrics(result.path)
        return out
    return fetch


def regress(profile, a, b, specs, *, looks=LOOKS, held_out=None, alpha=0.05,
            rate_margin=0.05, slack_fraction=0.25, margins=None,
            calibration=CALIBRATION_SEEDS, correction="holm", paired=None,
            by_stratum=True, engine=None, run_once_a=None, run_once_b=None,
            metrics=None, progress=None):
    """Is version B a regression against version A on this profile?

    profile: a Profile, its dict, or a profile file
    a, b:    controllers as for runner.run(). run_once_a / run_once_b: instead, a
             callable(scenario, seed, **run options) (for a TeamRunner)
    specs:   anything load_specs() takes
    margins: {spec id: robustness margin} to declare instead of the calibrated one
    paired:  None: decided by the determinism level. False forces unpaired tests;
             True raises for a D2 system
    metrics: callable(run folder) -> dict, e.g. defense_metrics; compared pairwise
             beside the verdict (they do not decide it)
    Returns a Report. The same arguments give the same report for D0 versions.
    """
    if isinstance(profile, (str, Path)):
        profile = Profile.load(profile)
    elif isinstance(profile, dict):
        profile = Profile.from_dict(profile)
    specs = load_specs(specs)
    if not specs:
        raise ValueError("no specs")
    looks = check_looks(looks)
    margins = dict(margins or {})
    unknown = set(margins) - {s.id for s in specs}
    if unknown:
        raise ValueError(f"margins: there is no spec {sorted(unknown)[0]!r}")
    if not 0 <= slack_fraction < math.inf:
        raise ValueError(f"slack_fraction must be a number >= 0, got {slack_fraction!r}")
    if len(margins) < len(specs) and (type(calibration) is not int or calibration < 1):
        raise ValueError(f"calibration must be a whole number >= 1, got {calibration!r}")
    run_a = run_once_a or _runner(a, engine)
    run_b = run_once_b or _runner(b, engine)
    say = progress or (lambda text: None)

    levels = {"a": _level(profile, run_a, specs, profile.seed, engine),
              "b": _level(profile, run_b, specs, profile.seed, engine)}
    licensed = "D2" not in levels.values()
    if paired and not licensed:
        raise ValueError(f"paired testing is not licensed for a D2 system ({levels})")
    paired = licensed if paired is None else paired
    say(f"determinism: A {levels['a']}, B {levels['b']}; "
        f"{'paired' if paired else 'unpaired'} tests")

    bundles_a, bundles_b = {}, {}
    fetch_a = _flyer(profile, run_a, specs, metrics, bundles_a)
    fetch_b = _flyer(profile, run_b, specs, metrics, bundles_b)

    flown = 0
    if len(margins) < len(specs):
        base = fetch_a([(s, profile.seed + i) for s in profile.strata
                        for i in range(calibration)])
        flown += len(base)
        margins = {**calibrate(base, specs, slack_fraction), **margins}
        bundles_a.clear()
    say("margins: " + ", ".join(f"{k} {v:.3g}" for k, v in margins.items()))

    decision = gate(fetch_a, fetch_b, list(profile.strata), margins, looks=looks,
                    held_out=held_out, alpha=alpha, rate_margin=rate_margin,
                    paired=paired, correction=correction, by_stratum=by_stratum,
                    first_seed=profile.seed + (calibration if flown else 0))
    say(f"{decision.verdict}: {decision.reason}")

    differential = []
    if paired:
        for case in sorted(decision.a):
            for spec in specs:
                x, y = decision.a[case][spec.id], decision.b[case][spec.id]
                if y.failed and not x.failed:
                    differential.append(DiffCase(spec.id, *case, x.robustness,
                                                 y.robustness, profile.scenario(*case)))
        differential.sort(key=lambda c: (c.spec, -math.inf if c.robustness_b is None
                                         else c.robustness_b, c.stratum, c.seed))

    compared = None
    if metrics and paired and bundles_a and bundles_b:
        first = next(iter(bundles_a.values()))
        names = [k for k, v in first.items() if not isinstance(v, (bool, str))]
        compared = compare(bundles_a, bundles_b, metrics=names)

    return Report(
        decision.verdict, decision.reason, paired, levels, margins, decision.n,
        decision.looks, decision.held_out, tuple(differential),
        flown + len(decision.a) + len(decision.b),
        {"looks": list(looks), "held_out": looks[-1] if held_out is None else held_out,
         "alpha": alpha, "rate_margin": rate_margin, "slack_fraction": slack_fraction,
         "calibration": calibration, "correction": correction, "by_stratum": by_stratum},
        profile.hash,
        hashlib.sha256(json.dumps([s.to_dict() for s in specs], sort_keys=True,
                                  separators=(",", ":")).encode("utf-8")).hexdigest(),
        compared)
