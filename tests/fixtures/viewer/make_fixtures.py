"""Rebuilds the viewer test fixtures (tests/test_viewer.py) next to this file:

    run/, run_b/  a few seconds of three drones, two seeds of one scenario
    old_run/      run/ cut down to what an old run folder had
    experiment/   two controllers, two seeds
    search/       a very small failure search
    sensitivity/  the same experiment under two noise presets
    falsify/      a minimal no-fly violation with its robustness timeline (P5c)
    assurance/    the same case with injected fault spans and an A/B difference (P5e)

Needs the C++ engine (pwsh -NoProfile -File build.ps1). Run:
    python tests/fixtures/viewer/make_fixtures.py [runs old_run experiment ...]
"""

import json
import pathlib
import shutil
import sys

HERE = pathlib.Path(__file__).resolve().parent
ROOT = HERE.parents[2]
sys.path.insert(0, str(ROOT / "python"))
sys.path.insert(0, str(ROOT / "examples"))

from aeroweave import CEngine, run
from aeroweave.experiment import run_experiment
from aeroweave.search import run_search
from go_to_waypoint import GoToWaypoint

SCENARIO = HERE / "scenario.json"
NAIVE = {"name": "naive", "file": "examples/go_to_waypoint.py", "class": "GoToWaypoint"}
ORCA = {"name": "orca", "file": "examples/orca.py", "class": "Orca"}
# Keys of meta.json that old run folders did not have.
NEW_META = ("model", "reproducible", "scenario_sha256", "start_time")


def fresh(name):
    folder = HERE / name
    if folder.exists():
        shutil.rmtree(folder)
    return folder


def make_runs():
    for name, seed in (("run", 1), ("run_b", 2)):
        fresh(name)
        run(SCENARIO, GoToWaypoint, seed, engine=CEngine(), runs_dir=HERE, name=name,
            record_every=5, record_obs=True, record_ranges=True, blackbox_max_files=1,
            blackbox_seconds=1.0)


def make_old_run():
    new, old = HERE / "run", fresh("old_run")
    old.mkdir()
    meta = json.loads((new / "meta.json").read_text(encoding="utf-8"))
    for key in NEW_META:
        meta.pop(key, None)
    meta["scenario"].pop("model", None)
    meta["engine"] = {"name": meta["engine"]["name"]}
    write(old / "meta.json", json.dumps(meta, separators=(",", ":")) + "\n")
    frames = []
    for line in (new / "frames.jsonl").read_text(encoding="utf-8").splitlines():
        frame = json.loads(line)
        frames.append({key: frame[key] for key in ("t", "truth")})
    write(old / "frames.jsonl", jsonl(frames))
    events = [json.loads(line) for line in
              (new / "events.jsonl").read_text(encoding="utf-8").splitlines()]
    for event in events:
        event.pop("fault", None)          # the viewer then names it by its number
    write(old / "events.jsonl", jsonl(events))


def write(path, text):
    path.write_text(text, encoding="utf-8", newline="\n")


def jsonl(lines):
    return "".join(json.dumps(line, separators=(",", ":")) + "\n" for line in lines)


def make_experiment():
    run_experiment({
        "format": 1, "name": "viewer-fixture", "scenarios": [str(SCENARIO)],
        "controllers": [NAIVE, ORCA], "seeds": [1, 2], "record": "failures",
        "rules": [{"metric": "success", "stat": "rate", "op": ">=", "value": 0.95}],
    }, workers=1, out=fresh("experiment"))


def make_search():
    run_search({
        "format": 1, "name": "viewer-fixture", "scenario": str(SCENARIO),
        "controller": {"file": NAIVE["file"], "class": NAIVE["class"]},
        "knobs": [{"name": "wind_x", "type": "float", "path": "/wind/steady/0",
                   "min": 0, "max": 6}],
        "budget": 4, "population": 2, "screen_seeds": [101], "confirm": "equal",
        "confirm_seeds": 4, "confirm_top": 2,
    }, workers=1, out=fresh("search"))


def make_sensitivity():
    """Two presets of two controllers on two seeds, with a rule that the second
    preset changes: its limit is put between what the two presets give."""
    def go(limit):
        return run_experiment({
            "format": 1, "name": "viewer-sensitivity",
            "scenarios": [str(HERE / "sensitivity.json")],
            "controllers": [NAIVE, ORCA], "seeds": [1, 2], "record": "failures",
            "sensitivity": ["default", "harsh"],
            "rules": [{"metric": "path_length_mean", "stat": "mean", "op": "<=",
                       "value": limit, "bound": "point"}],
        }, workers=1, out=fresh("sensitivity"))[1]["sensitivity"]

    found = go(0)
    low, high = (found["per_preset"][name]["rules"][0]["value"]
                 for name in found["presets"])
    if go(round((low + high) / 2, 4))["survives"]:
        raise SystemExit("sensitivity fixture: the presets no longer differ in the rule")


DEFENSE = {
    "format": 1, "name": "viewer-defense", "model": 3,
    "world": {"width": 50, "height": 40, "ceiling": 20},
    "control_hz": 50, "time_limit": 6,
    "teams": {"defender": {}, "intruder": {}, "traffic": {}},
    "zones": [{"id": "site", "shape": "disc", "x": 40, "y": 20, "r": 5, "z0": 0, "z1": 12}],
    "capture_radius": 2.0,
    "sensors": [{"id": "radar", "type": "radar", "x": 40, "y": 20, "z": 8, "range": 70,
                 "angle_noise": 0.01, "range_noise": 0.3, "miss_prob": 0.05}],
    "drone_types": {
        "interceptor": {"commands": "velocity", "radius": 0.3, "max_speed": 12,
                        "max_accel": 8, "response_time": 0.15, "drag": 0.1,
                        "sensors": {"position_noise": 0.2, "velocity_noise": 0.1,
                                    "heading_noise": 0.02, "neighbour_range": 40},
                        "baro_noise": 0.1, "battery": {"hover_drain": 0.002}},
        "quad": {"commands": "velocity", "radius": 0.3, "max_speed": 6, "max_accel": 4,
                 "response_time": 0.2, "drag": 0.1,
                 "sensors": {"position_noise": 0.2, "velocity_noise": 0.1,
                             "heading_noise": 0.02},
                 "baro_noise": 0.1, "battery": {"hover_drain": 0.005}}},
    "drones": [{"id": 0, "type": "interceptor", "team": "defender", "x": 25, "y": 20, "z": 6.0},
               {"id": 1, "type": "quad", "team": "intruder", "x": 3, "y": 20, "z": 6.0}],
    "collisions": "ignore",
}


def make_defense():
    """A short defense run (P4f): sensor coverage, detections, tracks and a tag, for
    the viewer's defense layers."""
    from aeroweave import StraightApproach, TeamDefender, TeamRunner
    fresh("defense")
    defender = TeamDefender()
    TeamRunner({"defender": defender.factory,
                "intruder": lambda: StraightApproach(speed=5.0)}).run(
        DEFENSE, seed=1, hooks=[defender], engine=CEngine(), runs_dir=HERE,
        name="defense", record_every=1)


def courier_case():
    """One courier flying past the no-fly zone through a GPS dropout."""
    scenario = json.loads((ROOT / "scenarios" / "assurance" / "no-fly-round.json")
                          .read_text(encoding="utf-8"))
    scenario.update(control_hz=10, time_limit=11, obstacles=[], wind={},
                    drones=[d for d in scenario["drones"] if d["id"] == 1],
                    mission={"waypoints": [w for w in scenario["mission"]["waypoints"]
                                           if w["drone"] == 1]},
                    faults=[{"fault": "gps_dropout", "drone": 1, "at": 6.0,
                             "duration": 4.8}])
    return scenario


def make_falsify():
    """A small version of P5c's reproducer: one blind courier in the no-fly zone."""
    from aeroweave import Trace, check_spec, load_specs
    from aeroweave.falsify import write_robustness
    from couriers import BlindCourier
    scenario = courier_case()
    fresh("falsify")
    done = run(scenario, BlindCourier, 1, engine=CEngine(), runs_dir=HERE,
               name="falsify")
    spec = load_specs(ROOT / "specs" / "no-fly.json")[0]
    write_robustness(done.path, check_spec(spec, Trace.from_run(done.path)))


def make_assurance():
    """P5e's viewer files: the blind courier, its injected spans, and the difference
    from the courier that stops without GPS."""
    from aeroweave import load_specs, write_diff, write_fault_spans
    from couriers import BlindCourier, Courier
    scenario = courier_case()
    fresh("assurance")
    baseline = run(scenario, Courier, 1, engine=CEngine(), runs_dir=HERE,
                   name="assurance_baseline", record_every=5)
    done = run(scenario, BlindCourier, 1, engine=CEngine(), runs_dir=HERE,
               name="assurance", record_every=5)
    write_fault_spans(done.path)
    write_diff(baseline.path, done.path, load_specs(ROOT / "specs" / "no-fly.json")[0])
    shutil.rmtree(baseline.path)


PARTS = {"assurance": make_assurance, "falsify": make_falsify, "runs": make_runs, "old_run": make_old_run, "experiment": make_experiment,
         "search": make_search, "sensitivity": make_sensitivity, "defense": make_defense}


def main(names):
    """names: which of PARTS to rebuild, none = all."""
    for name in names or PARTS:
        PARTS[name]()
    # Nothing in a committed fixture may name this PC's folders.
    private = (str(ROOT), ROOT.as_posix(), str(pathlib.Path.home()),
               pathlib.Path.home().as_posix())
    total = 0
    for path in sorted(HERE.rglob("*")):
        if path.is_dir() or path.suffix == ".py" or "__pycache__" in path.parts:
            continue
        text = path.read_text(encoding="utf-8")
        for folder in private:
            for form in (folder, folder.replace("\\", "\\\\")):
                if form in text:
                    raise SystemExit(f"{path}: holds the local path {folder}")
        total += path.stat().st_size
    print(f"fixtures rebuilt, {total / 1024:.0f} KB")


if __name__ == "__main__":
    main(sys.argv[1:])
