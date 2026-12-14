"""Determinism qualification (docs/p5-spec.md, P5b).

qualify() runs one (scenario, controller, fault schedule, seed) several times and
classifies the system under test:

    D0  every rerun wrote the same bytes (frames, events and the other traces)
    D1  the traces differ, but verdict and metrics are the same
    D2  the verdict or a metric differs: stochastic

Paired testing is only licensed for D0 and D1 (Qualification.paired_testing).

What this can and cannot show: D0 means no difference was seen in these reruns, in
this process, with this toolchain. It is not a proof. A difference that only shows
on another machine or in another process (for example the order of a set of text,
which Python draws anew per process), or a clock too coarse to tick between two
reruns, is not seen. So a result carries its number of reruns and a toolchain
fingerprint, and holds for those only.
"""

import copy
import hashlib
import json
import platform
import sys
import tempfile
from dataclasses import asdict, dataclass
from pathlib import Path

from .cengine import CEngine
from .controller import FleetController
from .runner import RANDOM_WARNING, run

LEVELS = ("D0", "D1", "D2")
TRACE_FILES = ("frames.jsonl", "events.jsonl", "detections.jsonl", "tracks.jsonl")
# Metrics that are read from the PC's clock, so differ between any two runs.
CLOCK_METRICS = ("controller_ms_mean", "controller_ms_max", "wall_time_s",
                 "realtime_factor", "budget_overruns")


@dataclass(frozen=True)
class Rerun:
    """What one rerun produced, reduced to what is compared."""

    traces: dict        # {file name: its bytes}
    verdict: str
    metrics: dict       # without CLOCK_METRICS
    error: str | None = None
    used_global_random: bool = False

    @property
    def trace_sha256(self):
        digest = hashlib.sha256()
        for name, data in sorted(self.traces.items()):
            digest.update(f"{name}\0{len(data)}\0".encode("utf-8"))
            digest.update(data)
        return digest.hexdigest()

    @property
    def outcome(self):
        """Verdict, error and metrics as canonical text."""
        return json.dumps([self.verdict, self.error, self.metrics], sort_keys=True,
                          separators=(",", ":"))


@dataclass(frozen=True)
class Qualification:
    level: str                      # "D0", "D1" or "D2"
    repeats: int
    seed: int
    trace_hashes: tuple             # one per rerun
    scenario_sha256: str | None     # of the scenario as it ran
    schedule_sha256: str | None
    fingerprint: dict               # toolchain_fingerprint()
    first_divergence: str | None    # where the first differing rerun parts from rerun 0
    differing_metrics: tuple        # names, for D2
    flags: tuple                    # "stochastic", "trace_differs", "global_random"

    @property
    def paired_testing(self):
        """May P5d compare versions on paired seeds with this system?"""
        return self.level != "D2"

    def to_dict(self):
        """For an evidence bundle."""
        return {**asdict(self), "paired_testing": self.paired_testing}


def toolchain_fingerprint(engine=None):
    """What a D0 claim depends on. No user names or paths."""
    engine = engine or CEngine()
    library = getattr(getattr(engine, "_lib", None), "_name", None)
    return {
        "engine": engine.name,
        "engine_version": engine.version(),
        "api_version": engine.api_version(),
        "build_info": engine.build_info(),
        "engine_binary_sha256": (hashlib.sha256(Path(library).read_bytes()).hexdigest()
                                 if library else None),
        "python": platform.python_version(),
        "python_implementation": platform.python_implementation(),
        "python_compiler": platform.python_compiler(),
        "system": platform.system(),
        "release": platform.release(),
        "machine": platform.machine(),
        "processor": platform.processor(),
        "byteorder": sys.byteorder,
    }


def _divergence(first, other):
    """"file line N (t=...)" of the first difference between two reruns' traces."""
    for name in TRACE_FILES:                   # frames first
        a, b = first.get(name), other.get(name)
        if a == b:
            continue
        if a is None or b is None:
            return f"{name} is missing in one rerun"
        lines_a, lines_b = a.splitlines(), b.splitlines()
        for number, (x, y) in enumerate(zip(lines_a, lines_b), 1):
            if x != y:
                try:
                    return f"{name} line {number} (t={json.loads(x)['t']:.3f})"
                except (ValueError, KeyError, TypeError):
                    return f"{name} line {number}"
        return f"{name} has {len(lines_a)} lines in one rerun and {len(lines_b)} in another"
    return None


def classify(reruns):
    """(level, first_divergence, differing_metrics) of two or more Reruns."""
    if len(reruns) < 2:
        raise ValueError("classify needs at least 2 reruns")
    first = reruns[0]
    divergence = next((_divergence(first.traces, r.traces) for r in reruns[1:]
                       if r.traces != first.traces), None)
    if any(r.outcome != first.outcome for r in reruns[1:]):
        names = set()
        for r in reruns[1:]:
            for key in {*first.metrics, *r.metrics}:
                if first.metrics.get(key) != r.metrics.get(key):
                    names.add(key)
            if r.verdict != first.verdict:
                names.add("verdict")
            if r.error != first.error:
                names.add("error")
        return "D2", divergence, tuple(sorted(names))
    return ("D1" if divergence else "D0"), divergence, ()


def _read_rerun(result):
    path = result.path
    traces = {name: (path / name).read_bytes() for name in TRACE_FILES
              if (path / name).is_file()}
    metrics = json.loads(json.dumps(result.metrics))
    for key in CLOCK_METRICS:
        metrics.pop(key, None)
    return Rerun(traces, result.verdict, metrics, result.error,
                 RANDOM_WARNING in result.warnings)


def qualify_runs(run_once, *, repeats=5, seed=0, schedule=None, runs_dir=None,
                 engine=None):
    """qualify() for anything that runs itself, e.g. a TeamRunner.

    run_once(seed, **options) must pass the options on to runner.run() (or
    TeamRunner.run()) and return its result. It must build fresh controllers and
    hooks on every call, and apply the schedule itself; schedule here is only
    recorded. engine: the engine run_once uses, for the fingerprint (None: CEngine).
    """
    if type(repeats) is not int or repeats < 2:
        raise ValueError(f"repeats must be a whole number >= 2, got {repeats!r}")
    with tempfile.TemporaryDirectory() as scratch:
        folder = Path(runs_dir or scratch)
        reruns = []
        scenario_sha256 = None
        for k in range(repeats):
            result = run_once(seed, runs_dir=folder, name=f"rerun-{k}", record=True,
                              record_every=1)
            result = getattr(result, "run", result)        # a TeamResult
            reruns.append(_read_rerun(result))
            if k == 0:
                meta = json.loads((result.path / "meta.json").read_text(encoding="utf-8"))
                scenario_sha256 = meta.get("scenario_sha256")
    level, divergence, differing = classify(reruns)
    flags = []
    if level == "D2":
        flags.append("stochastic")
    elif level == "D1":
        flags.append("trace_differs")
    if any(r.used_global_random for r in reruns):
        flags.append("global_random")
    return Qualification(level, repeats, seed, tuple(r.trace_sha256 for r in reruns),
                         scenario_sha256, schedule.hash if schedule else None,
                         toolchain_fingerprint(engine), divergence, differing, tuple(flags))


def qualify(scenario, controller, schedule=None, seed=0, *, repeats=5, runs_dir=None,
            **options):
    """Rerun (scenario, controller, fault schedule, seed) and classify it.

    controller: as for runner.run(). A FleetController instance is copied before
        every rerun, so each starts from the state it was given in.
    schedule:   a FaultSchedule, or None
    runs_dir:   keep the run folders there; else they are thrown away
    options:    passed to runner.run(), except record, record_every, name, and
        compute_budget_ms (its events hold clock readings)
    """
    taken = [k for k in ("record", "record_every", "name", "compute_budget_ms",
                         "timeout_s") if k in options]
    if taken:
        raise ValueError(f"qualify() does not take {taken[0]}")
    if schedule is not None:
        scenario = schedule.apply(scenario, seed)

    def run_once(seed, **fixed):
        fresh = (copy.deepcopy(controller) if isinstance(controller, FleetController)
                 else controller)
        hooks = copy.deepcopy(options.get("hooks", ()))
        return run(scenario, fresh, seed, **{**options, **fixed, "hooks": hooks})

    return qualify_runs(run_once, repeats=repeats, seed=seed, schedule=schedule,
                        runs_dir=runs_dir, engine=options.get("engine"))
