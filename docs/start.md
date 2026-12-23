# Getting started

From nothing to a flying drone, your own controller and a crash you can read. All commands run from the
repository root, in PowerShell. Everything here is simulated.

## 1. Install

You need g++ on `PATH`, Python 3.10 or newer (no extra packages) and PowerShell 7 (`pwsh`).

```powershell
pwsh -NoProfile -File build.ps1
```

This makes `build/aeroweave_core.dll` on Windows and `build/libaeroweave_core.so` on Linux.

Your own scripts need to find the Python package. Either run `pip install -e .` once, or set this in the
window you work in:

```powershell
$env:PYTHONPATH = "python"
```

On Linux in bash: `export PYTHONPATH=python`.

## 2. First flight

```powershell
python examples/go_to_waypoint.py
```

One drone flies to a few waypoints. The script prints the verdict and a run folder inside `runs/`.

To watch it:

1. Open `viewer/index.html` in Edge or Chrome. No server is needed.
2. Press **Open folder** and pick the run folder.
3. Press **Play**, or the space bar.

## 3. First swarm

```powershell
python examples/compare_crossing.py
```

Two groups of drones fly across each other's paths, first straight at their goals, then with a
collision-avoiding controller (ORCA), over five seeds. A table shows the collisions and drones lost for
each.

## 4. Your own controller

Save this as `my_controller.py` in the repository root.

```python
# my_controller.py
import math

from aeroweave import Command, DroneController, OBS_POSITION, run


class GoToWaypoint(DroneController):
    def reset(self, drone_id, info):
        self.waypoints = list(info["waypoints"])
        self.max_speed = info["drone_type"].get("max_speed", 10.0)
        self.next = 0

    def step(self, obs):
        if not obs.flags & OBS_POSITION:      # no GPS this step
            return Command.hold()
        while self.next < len(self.waypoints):
            x, y, radius = self.waypoints[self.next]
            if math.hypot(x - obs.x, y - obs.y) > radius:
                break
            self.next += 1
        else:
            return Command.hold()             # all waypoints done
        vx, vy = x - obs.x, y - obs.y
        speed = math.hypot(vx, vy)
        if speed > self.max_speed:
            vx, vy = vx / speed * self.max_speed, vy / speed * self.max_speed
        return Command.velocity(vx, vy)


result = run("scenarios/one-drone-waypoint.json", GoToWaypoint, seed=0)
print(result.verdict, "->", result.path)
```

```powershell
python my_controller.py
```

What the parts mean:

- `reset()` runs once. `info` holds the waypoints and the drone's limits.
- `step()` runs every control step, 50 times a second here. `obs` holds noisy readings and a `flags` field
  that says which are fresh.
- The command is a velocity. `Command.hold()` stops.
- `run()` takes a scenario file from `scenarios/`, your class and a seed. The same three give the same run.

Change `max_speed`, the seed or the scenario and run it again. The [user guide](guide.md#2-writing-a-controller)
has every reading and command.

## 5. First experiment

One run can be luck. An experiment flies many seeds and reports intervals.

```powershell
python run_experiment.py experiments/bench-1-smoke.json
```

This compares two controllers on the benchmark scenarios with 5 seeds each. The report goes to
`runs/experiments/`. The [guide](guide.md#6-experiments) shows how to write your own definition, and how to
get paired comparisons and rules that pass or fail.

## 6. Reading a crash

A run folder of a failed flight holds:

| File | What it says |
|---|---|
| `metrics.json` | Collisions, drones lost, smallest gap between drones |
| `explanations.json` | For each failure, what was going on just before it |
| `blackbox/` | Detailed data around the failure |

Open the folder in the viewer to watch it. The factors in `explanations.json` are things that were present,
which does not prove they caused the crash. To find out more, the engine can fly each failure again with one
source of trouble switched off. Save this as `crash.py` in the repository root:

```python
# crash.py
import sys

sys.path.insert(0, "examples")    # for the controller of the first flight

from aeroweave import run
from go_to_waypoint import GoToWaypoint

result = run("scenarios/swarm-crossing.json", GoToWaypoint, seed=1, counterfactual=True)
print("drones lost:", result.metrics["drones_lost"])
print("first factor:", result.metrics["failure_causes"])
print("what made a difference:", result.metrics["proven_causes"])
```

```powershell
python crash.py
```

This takes several minutes and prints nothing until the end: it flies five failures again, many times each.

It loses 20 drones. The factor is `saw_it_coming`, and for the five failures it flies again the answer is
`inconclusive`: even with perfect sensing they crash, so noise is not why. Flying straight at the goal is.
An experiment does the same for many flights with `"counterfactual": true`. See
[intervention effects](guide.md#intervention-effects-replays).

## 7. Where to go next

- [User guide](guide.md): scenarios, faults, 3D models, failure search.
- [The lab](https://itsmrzxd.github.io/aeroweave/): open it in a browser, break a drone and ask why it crashed.
- [How it was checked](how-it-was-checked.md) before you rely on a result.
