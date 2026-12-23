"""Falsification search and minimal counter-example (docs/guide.md).

The search is v1's (search.py): a search file with an "objective" is judged by a
P5a spec instead of the run's pass rules, so the genetic search and plain random
search both look for the lowest STL robustness.

    "objective": {"specs": "specs/no-fly.json", "spec": "no-fly", "scale": 1.0}

What this module adds is the shrinking: minimise() takes a violating (scenario,
controller, seed) and removes drones, fault terms, disturbances, obstacles ...
with delta-debugging (ddmin) for as long as the spec is still violated. Every
candidate is flown, so nothing is assumed about what an element does: in
particular removing a chance_per_s fault may move the other random faults, and
such a candidate is only kept if it still violates. Before shrinking, random
fault terms are frozen into the faults that the violating run really had.

    small = minimise("scenarios/x.json", spec, Buggy, seed=3, reference=Fixed,
                     out="runs/minimal")

reference: a controller that should satisfy the spec. With it a candidate counts
only if the reference still passes it, so that shrinking cannot drift to a
scenario that no controller could pass.

falsify_search() does the whole chain: search, shrink the worst confirmed case, confirm
it on fresh seeds and on the 3D engine.

The result is 1-minimal for the elements listed in _LEVELS, on one seed. It is
not the smallest possible scenario, and nothing is shown about other values.
"""

import copy
import json
import math
import random
import tempfile
from dataclasses import dataclass, field
from pathlib import Path

from .determinism import _read_rerun, classify, qualify_runs
from .engine import EngineError
from .controller import FleetController
from .models import is_3d
from .oracle import Spec, Trace, check_spec, load_specs
from .runner import run
from .scenario import load_scenario, scenario_hash, validate_scenario
from .stats import wilson
from .worldfile import resolve_scenario

HELD_OUT_SEEDS = range(3000, 3020)      # confirm the minimal scenario
ESCALATION_SEEDS = range(4000, 4020)    # ... and again on model 3
D2_REPEATS = 7                          # flights per candidate for a stochastic system
QUALIFY_REPEATS = 3
_CLAMP = 1e9                            # robustness can be infinite; JSON cannot

# .search and .experiment are imported inside the functions: both are also run as
# scripts, which the package must not have imported already.


# --- one judged run -------------------------------------------------------------

@dataclass(frozen=True)
class Score:
    """One run against one spec."""

    verdict: str                    # "pass", "fail" (spec violated) or "error"
    robustness: float               # clamped to +-1e9
    violation_time: float | None
    result: object = None           # oracle.SpecResult, None after an error
    trace: object = None

    @property
    def violates(self):
        return self.verdict == "fail"


def score_run(run_result, spec, *, trace=None):
    """The Score of a recorded RunResult. A spec that cannot be judged on it
    raises ValueError. A verdict the run was too short to settle is a pass.
    trace: the run's Trace, if it has been read already."""
    if run_result.verdict == "error":
        return Score("error", 0.0, None)
    trace = trace or Trace.from_run(run_result.path)
    result = check_spec(spec, trace)
    rho = min(max(result.robustness, -_CLAMP), _CLAMP)
    violates = result.complete and rho < 0
    return Score("fail" if violates else "pass", rho,
                 result.violation_time if violates else None, result, trace)


def badness_of(score, scale):
    """0 (far from violating) to 2, falling as robustness rises; above 1 means
    violated. A controller error counts as 2."""
    if score.verdict == "error":
        return 2.0
    rho = score.robustness if score.violates else max(score.robustness, 0.0)
    return 1.0 - rho / (abs(rho) + scale)


def check_objective(objective, folder):
    """A search's "objective", read and checked: {specs, spec, scale, stl}."""
    from .search import SearchError, _find, _plain_json, _shown
    if not isinstance(objective, dict) or set(objective) - {"specs", "spec", "scale"}:
        raise SearchError('"objective" must be {specs, spec, scale (optional)}')
    path = _find(objective.get("specs"), folder)
    try:
        specs = {s.id: s for s in load_specs(_plain_json(path))}
    except (OSError, ValueError, TypeError) as e:
        raise SearchError(f"{path}: {e}") from None
    name = objective.get("spec")
    if name not in specs:
        raise SearchError(f"objective: {path.name} has no spec {name!r}")
    scale = objective.get("scale", 1.0)
    if type(scale) not in (int, float) or not 0 < scale < math.inf:
        raise SearchError("objective: scale must be a number > 0")
    return {"specs": _shown(path), "spec": name, "scale": scale,
            "stl": specs[name].to_dict()}


def _describe(scenario, score, spec_id):
    """The search's descriptor of a violating run: where and when, and which
    faults were on (they separate one kind of failure from another)."""
    trace = score.trace
    t = score.violation_time if score.violation_time is not None else trace.times[-1]
    on = set()
    for e in trace.events:
        if e["t"] > t + 1e-6:
            break
        if e["type"] == "fault":
            on.add((e["drone"], e.get("fault")))
        elif e["type"] == "fault_end":
            on.discard((e["drone"], e.get("fault")))
    sample = trace.drones[min(range(len(trace.times)),
                              key=lambda k: abs(trace.times[k] - t))]
    drone = min((i for i, _ in on if i in sample), default=min(sample))
    world = scenario["world"]

    def share(value, whole):
        return min(max(value / whole, 0.0), 1.0)

    primary = spec_id + "".join(f"+{name}" for name in sorted({n for _, n in on}))
    return {"x": share(sample[drone].pos[0], world["width"]),
            "y": share(sample[drone].pos[1], world["height"]),
            "t": share(t, scenario["time_limit"]), "primary": primary}


def search_run(job, seed, engine, record=None):
    """One seed of one search candidate, judged by the objective. record:
    (runs folder, name) to keep the run. Used by search.py's workers."""
    from .experiment import _make_controller
    from .search import SearchError
    objective = job["objective"]
    spec = load_specs([objective["stl"]])[0]

    def fly(folder, name):
        random.seed(seed)      # for a controller that uses the global generator
        result = run(job["content"], _make_controller(job), seed, engine=engine,
                     runs_dir=folder, name=name)
        try:
            score = score_run(result, spec)
        except ValueError as e:
            raise SearchError(f"objective {spec.id}: {e}") from None
        if score.verdict == "error":
            seen = {"x": 0.5, "y": 0.5, "t": 0.0, "primary": "controller_error"}
        else:
            seen = (_describe(job["content"], score, spec.id)
                    if score.violates else None)
        bad = badness_of(score, objective["scale"])
        return {"seed": seed, "verdict": score.verdict,
                "primary": seen["primary"] if seen else None, "badness": bad,
                "terms": None, "descriptor": seen, "robustness": score.robustness,
                "run": result.path.name if record else None}

    if record:
        return fly(*record)
    with tempfile.TemporaryDirectory() as folder:
        return fly(folder, "screen")


# --- what can be removed ----------------------------------------------------------

def _items(scenario, level):
    """The removable elements of one level, as keys."""
    wind = scenario.get("wind", {})
    if level == "drones":
        return [d["id"] for d in scenario.get("drones", [])]
    if level == "waypoints":
        return list(range(len(scenario.get("mission", {}).get("waypoints", []))))
    if level == "wind":
        return [k for k in ("steady", "gust_strength")
                if wind.get(k) not in (None, 0, [0, 0], [0.0, 0.0], [0, 0, 0])]
    if level == "wind_zones":
        return list(range(len(wind.get("zones", []))))
    if level == "noise":
        return [(kind, key)
                for kind, spec in sorted(scenario.get("drone_types", {}).items())
                for key, value in sorted(spec.get("sensors", {}).items())
                if ("noise" in key or "miss" in key or "drift" in key)
                and isinstance(value, (int, float)) and value > 0]
    return list(range(len(scenario.get(level, []))))


_LEVELS = ("drones", "faults", "obstacles", "radio_zones", "wind_zones", "wind",
           "noise", "zones", "sensors", "waypoints")


def _without(scenario, level, gone):
    """A copy of the scenario with these elements of one level removed, and with
    whatever only made sense with them."""
    s = copy.deepcopy(scenario)
    gone = set(gone)
    if level == "drones":
        s["drones"] = [d for d in s["drones"] if d["id"] not in gone]
        if "faults" in s:
            s["faults"] = [f for f in s["faults"] if f["drone"] not in gone]
        if "waypoints" in s.get("mission", {}):
            s["mission"]["waypoints"] = [w for w in s["mission"]["waypoints"]
                                         if w["drone"] not in gone]
        if "attackers" in s:
            s["attackers"] = {k: v for k, v in s["attackers"].items()
                              if k == "intruder" or int(k) not in gone}
        used = {d["type"] for d in s["drones"]}
        s["drone_types"] = {k: v for k, v in s["drone_types"].items() if k in used}
    elif level == "waypoints":
        s["mission"]["waypoints"] = [w for k, w in enumerate(s["mission"]["waypoints"])
                                     if k not in gone]
    elif level == "wind":
        for key in gone:
            del s["wind"][key]
        if "gust_strength" in gone:
            s["wind"].pop("gust_time", None)
    elif level == "wind_zones":
        s["wind"]["zones"] = [z for k, z in enumerate(s["wind"]["zones"]) if k not in gone]
    elif level == "noise":
        for kind, key in gone:
            del s["drone_types"][kind]["sensors"][key]
    else:
        s[level] = [x for k, x in enumerate(s[level]) if k not in gone]
    if level in s and not s[level] and level not in ("drones", "drone_types"):
        del s[level]
    for level_key in ("wind_zones", "wind"):
        if level == level_key and "wind" in s:
            if not s["wind"].get("zones", True):
                del s["wind"]["zones"]
            if not s["wind"]:
                del s["wind"]
    return s


def size_of(scenario):
    """{level: how many elements}, only those present."""
    return {level: len(_items(scenario, level)) for level in _LEVELS
            if _items(scenario, level)}


def ddmin(items, holds):
    """Zeller's delta debugging: a sub-list of items for which holds() is still
    True and from which no single item can be taken. holds(items) must be True."""
    items = list(items)
    if items and holds([]):
        return []
    n = 2
    while len(items) >= 2:
        size = len(items)
        chunks = [items[size * k // n: size * (k + 1) // n] for k in range(n)]
        for chunk in chunks:
            if holds(chunk):
                items, n = chunk, 2
                break
        else:
            for k in range(n):
                rest = [x for j, chunk in enumerate(chunks) if j != k for x in chunk]
                if n > 2 and holds(rest):
                    items, n = rest, max(n - 1, 2)
                    break
            else:
                if n >= size:
                    break
                n = min(size, 2 * n)
    return items


def freeze_faults(scenario, events):
    """The scenario with every random fault term (chance_per_s, drone "any")
    replaced by the faults the run with these events had, and every "all" term
    split per drone, so that each can be removed alone. Two random terms of the
    same fault cannot be told apart in the events and are left as they are."""
    terms = scenario.get("faults", [])
    ids = [d["id"] for d in scenario.get("drones", [])]
    random_term = [("chance_per_s" in t or t["drone"] == "any") for t in terms]
    names = [t["fault"] for t, r in zip(terms, random_term) if r]
    seen = [e for e in events if e["type"] == "fault"]
    out = []
    for term, is_random in zip(terms, random_term):
        if not is_random:
            drones = ids if term["drone"] == "all" else [term["drone"]]
            out += [{**term, "drone": i} for i in drones]
        elif names.count(term["fault"]) > 1:
            out.append(term)
        else:
            fixed = [(t["drone"], t["at"]) for t, r in zip(terms, random_term)
                     if not r and t["fault"] == term["fault"]]
            for e in seen:
                if e.get("fault") != term["fault"] or any(
                        d in (e["drone"], "all") and abs(at - e["t"]) < 0.05
                        for d, at in fixed):
                    continue
                new = {k: v for k, v in term.items() if k != "chance_per_s"}
                out.append({**new, "drone": e["drone"], "at": round(e["t"], 6)})
    s = copy.deepcopy(scenario)
    if out:
        s["faults"] = out
    else:
        s.pop("faults", None)
    return s


# --- the oracle ------------------------------------------------------------------

def _runner(controller, engine):
    """run_once(scenario, seed, **options) for a controller class, factory or
    FleetController instance (copied for every flight)."""
    def run_once(scenario, seed, **options):
        fresh = (copy.deepcopy(controller) if isinstance(controller, FleetController)
                 else controller)
        random.seed(seed)
        return run(scenario, fresh, seed, engine=engine, **options)
    return run_once


class _Oracle:
    """Does this scenario still violate the spec (and does the reference pass)?"""

    def __init__(self, spec, run_once, reference, seed, repeats):
        self.spec, self.run_once, self.reference = spec, run_once, reference
        self.seed, self.repeats = seed, repeats
        self.tests = 0                  # candidates flown
        self._known = {}

    def score(self, run_once, scenario, folder):
        result = run_once(scenario, self.seed, runs_dir=folder, name="candidate")
        return score_run(getattr(result, "run", result), self.spec)

    def __call__(self, scenario):
        key = scenario_hash(scenario)
        if key not in self._known:
            self._known[key] = self._judge(scenario)
        return self._known[key]

    def _judge(self, scenario):
        if not scenario.get("drones"):
            return False
        try:
            validate_scenario(scenario)
            with tempfile.TemporaryDirectory() as folder:
                self.tests += 1
                hits = 0
                for k in range(self.repeats):
                    hits += self.score(self.run_once, scenario,
                                       Path(folder) / str(k)).violates
                if 2 * hits <= self.repeats:
                    return False
                if self.reference:
                    ref = self.score(self.reference, scenario, Path(folder) / "ref")
                    return ref.verdict == "pass"
                return True
        except (EngineError, ValueError):      # the candidate cannot be flown or judged
            return False


# --- minimise ---------------------------------------------------------------------

@dataclass
class Minimised:
    scenario: dict
    seed: int
    spec: Spec
    robustness: float
    violation_time: float | None
    before: dict                    # size_of() the scenario given
    after: dict                     # size_of() the minimal one
    time_limit: tuple               # (before, after), s
    tests: int                      # candidates flown
    level: str                      # determinism of the system: "D0", "D1", "D2"
    byte_identical: bool            # the reproducer, flown twice, wrote the same bytes
    path: Path = None               # the reproducer run folder
    notes: list = field(default_factory=list)

    @property
    def elements(self):
        return sum(self.before.values()), sum(self.after.values())

    @property
    def reduction(self):
        """The share of the elements that was removed."""
        before, after = self.elements
        return 1.0 - after / before if before else 0.0

    def to_dict(self):
        return {"seed": self.seed, "spec": self.spec.to_dict(),
                "robustness": self.robustness, "violation_time": self.violation_time,
                "elements_before": self.before, "elements_after": self.after,
                "reduction": self.reduction, "time_limit": list(self.time_limit),
                "candidates_flown": self.tests, "determinism": self.level,
                "byte_identical": self.byte_identical,
                "scenario_sha256": scenario_hash(self.scenario), "notes": self.notes}


def minimise(scenario, spec, controller, seed=0, *, reference=None, engine=None,
             repeats=None, out=None, run_once=None, reference_run=None, progress=None):
    """Shrink a violating scenario and write the reproducer run folder.

    scenario:  path or dict that violates the spec with this controller and seed
    controller, reference: as for runner.run(). run_once/reference_run: instead,
               a callable(scenario, seed, **run options) (for a TeamRunner)
    repeats:   flights per candidate, a majority must violate. None: 1 if the
               system qualifies D0 or D1, else D2_REPEATS
    out:       folder for reproducer/ (None: a new one under runs/falsify/)
    """
    spec = load_specs([spec])[0]
    scenario = resolve_scenario(load_scenario(scenario))
    run_once = run_once or _runner(controller, engine)
    if reference_run is None and reference is not None:
        reference_run = _runner(reference, engine)
    say = progress or (lambda text: None)

    level = qualify_runs(lambda s, **o: run_once(scenario, s, **o),
                         repeats=QUALIFY_REPEATS, seed=seed, engine=engine).level
    if repeats is None:
        repeats = D2_REPEATS if level == "D2" else 1
    oracle = _Oracle(spec, run_once, reference_run, seed, repeats)
    if not oracle(scenario):
        raise ValueError(f"the scenario does not violate {spec.id} with seed {seed}"
                         + (" (or the reference violates it too)" if reference_run else ""))
    before = size_of(scenario)
    notes = []

    with tempfile.TemporaryDirectory() as folder:
        result = run_once(scenario, seed, runs_dir=folder, name="first")
        events = score_run(getattr(result, "run", result), spec).trace.events
    current = scenario
    frozen = freeze_faults(current, events)
    if frozen != current:
        if oracle(frozen):
            current = frozen
            say(f"froze random faults: {len(frozen.get('faults', []))} fault terms")
        else:
            notes.append("freezing the random faults lost the violation; "
                         "they are kept as random terms")

    changed = True
    while changed:
        changed = False
        for name in _LEVELS:
            items = _items(current, name)
            if not items:
                continue
            kept = ddmin(items, lambda keep: oracle(
                _without(current, name, [x for x in items if x not in keep])))
            if len(kept) < len(items):
                current = _without(current, name, [x for x in items if x not in kept])
                changed = True
                say(f"{name}: {len(items)} -> {len(kept)}")

    # Cut the time: only for "always", where a violation seen stays seen. Ending
    # any other formula early can break it by itself.
    limits = [current.get("time_limit"), current.get("time_limit")]
    if spec.formula.op == "always" and limits[0] is not None:
        with tempfile.TemporaryDirectory() as folder:
            result = run_once(current, seed, runs_dir=folder, name="cut")
            t = score_run(getattr(result, "run", result), spec).violation_time
        if t is not None:
            short = math.ceil(t + spec.formula.horizon + 0.5)
            if short < limits[0] and oracle({**current, "time_limit": short}):
                current = {**current, "time_limit": short}
                limits[1] = short
                say(f"time limit: {limits[0]} -> {short} s")

    if out is None:
        out = Path(__file__).resolve().parents[2] / "runs" / "falsify" / spec.id
    path, score, identical = _write_reproducer(current, spec, run_once, seed, out)
    if not score.violates:
        raise ValueError("the reproducer does not violate the spec on its last flight")
    small = Minimised(current, seed, spec, score.robustness, score.violation_time,
                      before, size_of(current), tuple(limits), oracle.tests, level,
                      identical, path, notes)
    (path / "falsify.json").write_text(json.dumps(small.to_dict(), indent=1) + "\n",
                                       encoding="utf-8", newline="\n")
    return small


def _free(folder, name):
    path, number = Path(folder) / name, 1
    while path.exists():
        number += 1
        path = Path(folder) / f"{name}_{number}"
    return path.name


def _write_reproducer(scenario, spec, run_once, seed, out):
    """Record the minimal run, fly it again from its own scenario.json and compare
    the bytes; add robustness.jsonl for the viewer."""
    out = Path(out)
    out.mkdir(parents=True, exist_ok=True)
    result = run_once(scenario, seed, runs_dir=out, name=_free(out, "reproducer"))
    result = getattr(result, "run", result)
    score = score_run(result, spec)
    with tempfile.TemporaryDirectory() as folder:
        saved = load_scenario(result.path / "scenario.json")
        again = run_once(saved, seed, runs_dir=folder, name="again")
        again = getattr(again, "run", again)
        identical = classify([_read_rerun(result), _read_rerun(again)])[0] == "D0"
    write_robustness(result.path, score.result)
    return result.path, score, identical


def write_robustness(folder, result):
    """robustness.jsonl: the spec's margin over time, drawn by the viewer."""
    lines = [json.dumps({"t": t, "rho": v if math.isfinite(v) else None,
                         "spec": result.id}, separators=(",", ":"))
             for t, v in zip(result.times, result.margin)]
    Path(folder, "robustness.jsonl").write_text("\n".join(lines) + "\n",
                                                encoding="utf-8", newline="\n")


# --- confirming, and the 3D engine -----------------------------------------------

def violation_rate(scenario, spec, controller, seeds, *, engine=None):
    """{n, violations, rate, ci_low, ci_high, min_robustness} over fresh seeds."""
    spec = load_specs([spec])[0]
    run_once = _runner(controller, engine)
    scores = []
    with tempfile.TemporaryDirectory() as folder:
        for seed in seeds:
            result = run_once(scenario, seed, runs_dir=folder, name=f"s{seed}")
            scores.append(score_run(result, spec))
    hits = sum(s.violates for s in scores)
    low, high = wilson(hits, len(scores))
    return {"n": len(scores), "violations": hits,
            "rate": hits / len(scores) if scores else 0.0, "ci_low": low,
            "ci_high": high, "errors": sum(s.verdict == "error" for s in scores),
            "min_robustness": min((s.robustness for s in scores), default=None),
            "seeds": [min(seeds), max(seeds)]}


def to_3d(scenario, ceiling=30.0, altitude=10.0):
    """The same scenario on model 3: the same plan view, flown at one height."""
    s = copy.deepcopy(scenario)
    s["model"] = 3
    s["world"].setdefault("ceiling", ceiling)
    s.setdefault("start_altitude", altitude)
    validate_scenario(s)
    return s


# --- the whole chain ---------------------------------------------------------------

def falsify_search(search, out=None, *, workers=None, budget=None, engine=None, reference=None,
            escalate=True, progress=None, say=None):
    """Search, shrink the worst confirmed violation, confirm it on held-out seeds
    and on model 3.

    search: a search file or dict with an "objective" (see search.py). reference:
    a controller that should pass. progress: as for run_search(). say: called with
    a line of text for each shrinking step. Returns {folder, summary, case, seed,
    minimal (Minimised or None), held_out, model3}; also written to
    <folder>/falsify.json.
    """
    from .experiment import _make_controller
    from .search import (SearchError, _find, build_scenario, load_definition,
                         run_search)
    definition = load_definition(search, budget)
    if "objective" not in definition:
        raise SearchError('falsify_search() needs a search with an "objective"')
    folder, summary = run_search(search, workers, budget, out, progress, engine)
    out = {"folder": folder, "summary": summary, "case": None, "seed": None,
           "minimal": None, "held_out": None, "model3": None}
    cases = [c for c in summary["cases"] if c["confirmed"]]
    if cases:
        case = min(cases, key=lambda c: (-c["failure_rate"], c["min_robustness"]))
        seeds = [s["seed"] for s in case["seeds"] if s["verdict"] == "fail"]
        scenario = build_scenario(definition["base"], definition["knobs"], case["knobs"])
        controller = definition["controller"]
        job = {"file": str(_find(controller["file"], folder)),
               "class": controller["class"], "args": controller["args"]}

        def run_once(sc, seed, **options):
            random.seed(seed)
            return run(sc, _make_controller(job), seed, engine=engine, **options)

        spec = load_specs([definition["objective"]["stl"]])[0]
        small = minimise(scenario, spec, None, seeds[0], reference=reference,
                         engine=engine, out=folder / "minimal", run_once=run_once,
                         progress=say)
        made = _make_controller(job)
        out.update(case=case["case"], seed=seeds[0], minimal=small,
                   held_out=violation_rate(small.scenario, spec, made,
                                           HELD_OUT_SEEDS, engine=engine))
        if escalate and not is_3d(small.scenario):     # 3D already: nothing to add
            try:
                out["model3"] = violation_rate(to_3d(small.scenario), spec, made,
                                               ESCALATION_SEEDS, engine=engine)
            except (EngineError, ValueError) as e:
                out["model3"] = {"error": str(e)}
    (folder / "falsify.json").write_text(json.dumps(
        {"case": out["case"], "seed": out["seed"],
         "minimal": out["minimal"].to_dict() if out["minimal"] else None,
         "reproducer": out["minimal"].path.relative_to(folder).as_posix()
         if out["minimal"] else None,
         "held_out": out["held_out"], "model3": out["model3"]}, indent=1) + "\n",
        encoding="utf-8", newline="\n")
    return out
