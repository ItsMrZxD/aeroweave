<p align="center">
  <img src="docs/assets/aeroweave-logo.png" alt="AEROWEAVE" width="560">
</p>

<p align="center"><b>A virtual laboratory for testing autonomous drone and swarm algorithms.</b></p>

<p align="center">
  <a href="media/aeroweave-launch.mp4">▶ Watch the launch video</a>
</p>

<p align="center">
  <a href="LICENSE"><img src="https://img.shields.io/badge/License-GPLv3-blue.svg" alt="License: GPL v3"></a>
  <img src="https://img.shields.io/badge/python-3.10%2B-blue.svg" alt="Python 3.10+">
  <img src="https://img.shields.io/badge/deps-no%20third--party-brightgreen.svg" alt="No third-party dependencies">
  <img src="https://img.shields.io/badge/platform-Windows%20%7C%20Linux-lightgrey.svg" alt="Windows | Linux">
  <a href="https://github.com/ItsMrZxD/aeroweave/actions/workflows/ci.yml"><img src="https://github.com/ItsMrZxD/aeroweave/actions/workflows/ci.yml/badge.svg" alt="CI"></a>
</p>

You write a drone controller in Python. A fast C++ engine flies one drone or a whole
swarm through a 2D or full 3D world with noisy sensors, radio, wind, obstacles and faults —
the *same seed reproducing the same run byte for byte*. No hardware required.

Around that engine are three toolkits:

- **A simulation lab** — record, measure and replay runs, compare controllers over many
  seeds with real statistics, explain why a flight failed, and search for the situations
  that break it.
- **A counter-drone defense lab** — place a protected zone, send scripted or
  bring-your-own intruders at it, and let detection → tracking → interception defenders
  stop them, scored by how much leaked through.
- **An autonomy assurance layer** — state requirements in temporal logic, inject fault
  schedules, shrink failures to minimal counter-examples, gate version-to-version
  regressions with paired statistics, and turn a whole campaign into reproducible,
  hash-chained evidence.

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

**It is** multi-agent algorithm stress testing: one drone or a whole swarm, in a flat 2D
world or a full 3D one (height, altitude, obstacles with height), under noisy sensors,
radio, wind, obstacles and faults — built so that a run is *byte-for-byte reproducible*,
which is what makes measuring, comparing and replaying trustworthy. That reproducibility
holds for a given commit, engine binary and platform: runs match across Windows machines
and compilers, while Linux is internally consistent but differs from Windows — the exact
boundary is in the [Phase-0 findings](docs/p5-findings.md).

**It is not** flight-dynamics validation. The 3D model is a point mass with a thrust
vector, not a rotor model, and there is no sim-to-real evidence yet — results describe the
simulator, not real drones. The assurance layer produces evidence, **not certification**:
see [what was found and where it stops](docs/p5-findings.md).

> **Safety:** controllers are ordinary Python and run with your own rights and no sandbox.
> Only run controllers you trust.

## Why AEROWEAVE

Most drone simulators focus on flight dynamics — how the airframe behaves. AEROWEAVE
focuses on the *decision code*: reproducible controller testing, statistical evaluation and
systematic failure analysis.

- **Reproducible.** Same scenario + controller + seed → the exact same run, with pinned
  hashes guarding it across versions (within one platform — see the boundary above). A
  result is something you can replay and diff.
- **Measured, not eyeballed.** Runs scenarios × controllers × seeds and reports metrics
  with 95% confidence intervals and paired A/B comparisons — "is A better than B, and is
  that real or noise?"
- **Failure-centric.** Replays a failure with each cause switched off to measure how much
  it mattered (counterfactuals), explains what happened before a crash, and *searches* for
  scenarios that break your controller.
- **No third-party dependencies.** Plain C++17, the Python *standard library* only, and a
  single-file HTML viewer — no pip packages at runtime. All you install to build it is a
  compiler and Python.
- **Scales.** 10 to 1000 drones — see [speed notes](docs/scale.md).

## Install

You need:

- **Windows** or **Linux** (the pinned run hashes are the Windows ones — see the
  [reproducibility boundary](docs/p5-findings.md))
- **g++** on `PATH` (tested with g++ 16.2, WinLibs 64-bit; `-std=c++17`)
- **Python 3.10+** — no extra packages
- **PowerShell 7** (`pwsh`) — the build runner. It is free and cross-platform
  ([install](https://learn.microsoft.com/powershell/scripting/install/installing-powershell));
  on Linux it only drives the build, it is not needed to run the simulator afterwards.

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
obstacles with height, a barometer and up/down range finders — swarms included. The viewer
gains a **Top / 3D** switch. Ready scenes are in `scenarios/3d/` — try
`python examples/crossing_3d.py` (20 drones crossing in 3D) and
`python examples/climb_over.py`.

**Build or import a 3D world.** Draw one in the browser world builder (open
`editor/index.html`), or convert a model you already have — STL, OBJ, glTF/GLB, a PNG floor
plan, or DXF — into a voxel world the engine can fly through:

```powershell
python tools/import_world.py building.obj -o worlds/building.json --cell 0.5
```

Sample worlds live in `worlds/`; `python examples/import_proof.py` flies two imported ones.

**Train your own AI pilot.** A Gymnasium-style environment (`aeroweave.env`) wraps any
scenario, and a dependency-free trainer learns a controller by cross-entropy search:

```powershell
python examples/train_pilot.py --out worlds/pilot.json   # train
python examples/fly_pilot.py  worlds/pilot.json           # fly the trained policy
```

**Run a counter-drone defense lab.** Protect a zone against intruders: place defenders and
let the built-in brain detect (radar / camera / acoustic posts), track (Kalman), decide and
intercept — in **capture** mode (tag the intruder, keep flying) or **kamikaze** mode (both
go down, one-for-one). Intruders can be the scripted ones that ship, or your own controller
(see below). Metrics score leakage, time-to-tag and tracking quality, and a blind-spot
search hunts for the gap that lets an intruder through.

```powershell
python examples/defend.py            # defenders vs. a scripted intruder
python examples/defense_bench.py     # the frozen defense benchmark, with 95% CIs
```

More in the [defense lab guide](docs/guide.md#15-defense-lab).

**Bring your own everything.** A controller is just a Python class — drop in your own for a
drone, the whole fleet, or an intruder. A trained policy file loads the same way
(`tools/load_policy.py`). To run your own attacker against the defense lab, add an
`"attackers"` block to the scenario; code-backed attackers import Python, so they only run
when you explicitly pass `attackers="allow"`.

**Turn a campaign into evidence.** The assurance layer is the part that makes a test result
something you can hand to someone else and have them re-check:

- **Requirements as logic.** Write what *must* hold — "never breach the zone", "reach the
  goal within 40 s" — as Signal/Metric Temporal Logic. Each run gets a **robustness
  margin**: not just pass/fail, but *how close* it came to failing.
- **Fault schedules.** Declare exactly when wind gusts, GPS drops out or the radio jams,
  so a failure is reproducible on demand.
- **Minimal counter-examples.** When a run fails, a schema-aware shrinker (ddmin) strips it
  to the smallest scenario that still fails — the core of the bug, nothing extra.
- **Regression gates.** Compare two versions over paired common-random-number seeds with an
  exact McNemar test and a non-inferiority margin: "did this change make it *reliably* worse,
  or is that just noise?"
- **Hash-chained evidence.** The whole campaign — inputs, claims, verdicts — is written to a
  tamper-evident bundle with a byte-identical Markdown/HTML report. Every claim states its
  validity domain and its defeaters; a one-millimetre edit breaks the chain. An offline
  stdlib checker re-verifies it with no network and no AEROWEAVE install.

It makes **no certification claims** — it produces reproducible evidence with explicit
limits. Build and verify a bundle end to end:

```powershell
python examples/assurance_proof.py
```

```text
1 campaign
    gate: <verdict> (<n> flights)
    head 7f3c…a19e                 # the pinned hash this bundle must reproduce
    runs/assurance/bundle
    claim counterexample: the smallest scenario where only the weaker version fails
2 report      report.md / report.html are byte-identical on a rebuild
3 again       the campaign re-runs to the same head hash
4 tamper      a one-frame edit breaks the chain      (detected)
5 offline     re-verified with the stdlib checker — no network, no install

PROOF HOLDS
```

More in the [assurance layer guide](docs/guide.md#13-assurance-layer).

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
| `import_proof.py` | Fly through two worlds imported from 3D model files. |
| `train_pilot.py` / `fly_pilot.py` | Train a controller, then fly the trained policy. |
| `defend.py` / `defense_bench.py` | Counter-drone defense, and its frozen benchmark. |
| `defense_blindspot.py` | Search for the gap an intruder slips through, and close it. |
| `byo_attacker.py` | Run the defense against your own intruder controller. |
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
