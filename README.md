<p align="center">
  <img src="docs/assets/aeroweave-logo.png" alt="AEROWEAVE" width="560">
</p>

<p align="center"><b>A virtual laboratory for testing autonomous drone and swarm algorithms.</b></p>

<p align="center">
  <a href="LICENSE"><img src="https://img.shields.io/badge/License-GPLv3-blue.svg" alt="License: GPL v3"></a>
  <img src="https://img.shields.io/badge/python-3.10%2B-blue.svg" alt="Python 3.10+">
  <img src="https://img.shields.io/badge/dependencies-none-brightgreen.svg" alt="No dependencies">
  <img src="https://img.shields.io/badge/platform-Windows%20%7C%20Linux-lightgrey.svg" alt="Windows | Linux">
  <a href="../../actions/workflows/ci.yml"><img src="https://github.com/ItsMrZxD/aeroweave-public/actions/workflows/ci.yml/badge.svg" alt="CI"></a>
</p>

You write a drone controller in Python. A fast C++ engine flies one drone or a whole
swarm through a 2D or 3D world with noisy sensors, radio, wind, obstacles and faults.
AEROWEAVE records every run, measures it, compares controllers over many seeds, explains
why a flight failed, searches for the situations that break it, and turns a whole test
campaign into reproducible, hash-chained evidence. No hardware required.

---

## Contents

- [What it is (and is not)](#what-it-is-and-is-not)
- [Why AEROWEAVE](#why-aeroweave)
- [Install](#install)
- [Quick start](#quick-start)
- [Your first controller](#your-first-controller)
- [Core concepts](#core-concepts)
- [What you can do](#what-you-can-do)
- [Example gallery](#example-gallery)
- [Project layout](#project-layout)
- [Tests and CI](#tests-and-ci)
- [Documentation](#documentation)
- [License](#license)

---

## What it is (and is not)

**It is** multi-agent algorithm stress testing: many drones in a flat world (or, with the
3D model, one with height) under noisy sensors, radio, wind, obstacles and faults — built
so that the *same seed gives a byte-identical run* every time, which is what makes
measuring, comparing and replaying trustworthy.

**It is not** flight-dynamics validation. The 3D model is a point mass with a thrust
vector, not a rotor model, and there is no sim-to-real evidence yet — results describe the
simulator, not real drones. The assurance layer produces evidence, **not certification**:
see [what was found and where it stops](docs/p5-findings.md).

> **Safety:** controllers are ordinary Python and run with your own rights and no sandbox.
> Only run controllers you trust.

## Why AEROWEAVE

A normal drone simulator flies a drone. AEROWEAVE is built to *test the decision code*:

- **Reproducible.** Same scenario + controller + seed → the exact same run, with pinned
  hashes guarding it across versions. A result is something you can replay and diff.
- **Measured, not eyeballed.** Runs scenarios × controllers × seeds and reports metrics
  with 95% confidence intervals and paired A/B comparisons — "is A better than B, and is
  that real or noise?"
- **Failure-centric.** Replays a failure with each cause switched off to measure how much
  it mattered (counterfactuals), explains what happened before a crash, and *searches* for
  scenarios that break your controller.
- **Zero dependencies.** Plain C++17, the Python standard library, and a single-file HTML
  viewer. Nothing to install but a compiler and Python.
- **Scales.** 10 to 1000 drones — see [speed notes](docs/scale.md).

## Install

You need:

- **Windows** or **Linux** (Windows matches the pinned run hashes)
- **g++** on `PATH` (tested with g++ 16.2, WinLibs 64-bit; `-std=c++17`)
- **Python 3.10+** — no extra packages
- **PowerShell 7** (`pwsh`), used as the build runner on both platforms

Build the engine from the repository root:

```powershell
pwsh -NoProfile -File build.ps1
```

On Linux this runs under `pwsh` too and produces `build/libaeroweave_core.so`; on Windows,
`build/aeroweave_core.dll`. Optionally install the package so `import aeroweave` works
anywhere (pip may fetch setuptools):

```powershell
pip install -e .
```

## Quick start

Fly the first demo — one drone, a few waypoints:

```powershell
python examples/go_to_waypoint.py
```

It prints a run folder inside `runs/`. To watch it:

1. Open `viewer/index.html` in Edge or Chrome (no server needed).
2. Press **Open folder** and pick that run folder.
3. Press **Play** (or Space). The **Theme** button switches Auto / Light / Dark.

Now try a swarm — naive vs. collision-avoiding controllers crossing paths:

```powershell
python examples/compare_crossing.py
```

## Your first controller

A controller is a Python class with two methods: `reset()` once at the start, and `step()`
every control step, returning a `Command`. Here is a complete one that flies straight at
each waypoint in turn:

```python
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
        # advance past waypoints we've already reached
        while self.next < len(self.waypoints):
            x, y, radius = self.waypoints[self.next]
            if math.hypot(x - obs.x, y - obs.y) > radius:
                break
            self.next += 1
        else:
            return Command.hold()             # all waypoints done
        # steer toward the next one, capped at the drone's top speed
        vx, vy = x - obs.x, y - obs.y
        speed = math.hypot(vx, vy)
        if speed > self.max_speed:
            vx, vy = vx / speed * self.max_speed, vy / speed * self.max_speed
        return Command.velocity(vx, vy)


result = run("one-drone-waypoint.json", GoToWaypoint, seed=0)
print(result.verdict, "->", result.path)      # "pass" -> runs/<folder>
```

The observation (`obs`) carries noisy readings — position, velocity, heading, battery,
neighbours, range finders — and a `flags` field saying which are fresh this step.
`run(...)` returns a `RunResult` with `.verdict` (`pass` / `fail` / `error`), `.metrics`,
and `.path` to the recorded folder. Full controller API, scenario files and the complete
observation and command reference are in the **[user guide](docs/guide.md)**.

## Core concepts

| Term | Meaning |
|---|---|
| **Scenario** | A JSON file describing a world: map, obstacles, drones, mission, conditions, faults, and when to stop. |
| **Controller** | Your algorithm, in Python — one per drone or one for the whole fleet. Gets noisy observations, returns commands. |
| **Run** | One scenario + one controller + one seed, start to finish, recorded to `runs/`. The same three inputs always reproduce it. |
| **Experiment** | Many runs — scenarios × controllers × seeds — with a results table, confidence intervals and paired comparisons. |
| **Model** | The physics in use. Model 2 (default) is 2D with wind and battery; model 1 is the older 2D engine; **model 3** is 3D. |

## What you can do

**Fly and replay.** Any scenario, any controller; watch it in the browser viewer, or export
a run to MCAP for Foxglove (`python -m aeroweave.mcap <run folder>`).

**Compare controllers rigorously.**

```powershell
python run_experiment.py experiments/<name>.json   # results in runs/experiments/
```

**Understand a failure.** The black-box recorder flags what was happening before a crash,
and counterfactual replay re-flies the failure with each source of trouble switched off to
measure its effect (`"counterfactual": true` in an experiment).

**Search for failures.** A genetic / random search hunts for scenarios that break a
controller and saves the ones it finds to `scenarios/found/`:

```powershell
python run_search.py searches/<name>.json --save      # output in runs/searches/
```

**Fly in 3D.** Put `"model": 3` in a scenario: altitude, a thrust-and-tilt multicopter,
obstacles with height, a barometer and up/down range finders. The viewer gains a **Top / 3D**
switch. Ready scenes are in `scenarios/3d/` — try `python examples/crossing_3d.py` and
`python examples/climb_over.py`.

**Turn a campaign into evidence.** The assurance layer states requirements in temporal
logic (STL/MTL) with robustness margins, runs declarative fault schedules, shrinks failures
to minimal counter-examples, gates version-to-version regressions with paired statistics,
and emits a hash-chained report that states exactly what each number is valid for — and what
it does not cover. See the [assurance layer](docs/guide.md#13-assurance-layer).

## Example gallery

Every file under `examples/` is a runnable controller. A few to start with:

| Run this | Shows |
|---|---|
| `go_to_waypoint.py` | The simplest controller — fly to waypoints. |
| `compare_crossing.py` | Naive vs. collision-avoiding (ORCA) controllers, side by side. |
| `flocking.py` / `formation.py` | Swarm flocking and formation keeping. |
| `orca.py` / `rrt.py` | Reciprocal collision avoidance; RRT path planning. |
| `area_coverage.py` / `consensus.py` | Cooperative coverage and agreement. |
| `stress_test.py` | ORCA under every fault (wind, GPS drift, jamming, dropouts). |
| `crossing_3d.py` / `climb_over.py` | 3D flight (model 3). |
| `assurance_proof.py` | Build an evidence bundle and verify it end to end. |

The guide has [the full list and what each one avoids](docs/guide.md#9-example-controllers).

## Project layout

| Folder or file | What is in it |
|---|---|
| `core/` | C++ engine, its C API (`core/include/aeroweave.h`) and C++ tests |
| `python/aeroweave/` | Python package: runner, metrics, experiments, explanations, search, assurance |
| `examples/` | Ready-to-run controllers |
| `scenarios/` | Worlds to fly in — `benchmark/` is a frozen set, `found/` holds failing cases a search saved |
| `experiments/`, `searches/` | Ready experiment and search definitions |
| `specs/`, `profiles/`, `assurance/` | Requirements, the cases they are measured on, and the frozen assurance set |
| `editor/`, `worlds/`, `tools/` | World builder, sample worlds, and import/codegen tools |
| `viewer/` | Single-file browser replay viewer |
| `run_experiment.py`, `run_search.py` | Entry points for experiments and searches |
| `.github/workflows/` | CI: Windows and Linux builds, tests, coverage |
| `docs/` | The [user guide](docs/guide.md), [design notes](docs/design.md), [scale notes](docs/scale.md) and [release notes](docs/release-notes.md) |
| `runs/`, `build/` | Created by you: results and the built engine |

## Tests and CI

```powershell
pwsh -NoProfile -File build.ps1 -Test      # C++ engine tests
python -m unittest discover -s tests -v    # Python tests (needs the engine built)
```

Over 1000 Python tests plus a C++ suite with 500k+ assertions. Viewer tests run too if
Chrome is installed. `AW_FAST=1` skips the slowest tests. GitHub Actions builds and tests on
Windows and Linux. More in [tests and CI](docs/guide.md#11-tests-and-ci).

## Documentation

- **[User guide](docs/guide.md)** — controllers, scenarios, timing and reproducibility,
  metrics, faults, experiments, failure search, the viewer, and the assurance layer.
- **[Design notes](docs/design.md)** — how each part works.
- **[Scale notes](docs/scale.md)** — speed from 10 to 1000 drones.
- **[Phase-0 findings](docs/p5-findings.md)** — what the assurance layer does and does not show.
- **[Release notes](docs/release-notes.md)**.

## License

GNU General Public License v3.0 or later (`SPDX-License-Identifier: GPL-3.0-or-later`) — see
[LICENSE](LICENSE).
