# AEROWEAVE

AEROWEAVE is a virtual laboratory for autonomous systems. You write a drone controller in Python. A C++ engine flies one drone or a whole swarm in a 2D world (or, with model 3, a 3D one) with noisy sensors, radio, wind, obstacles and faults.

It records every run, measures it, and compares controllers over many seeds. It flags what was going on before each failure, replays failures with sources of trouble switched off to measure their effect, and searches for situations that break a controller. No hardware needed.

It can also turn a test campaign into evidence: requirements in temporal logic, fault schedules, minimal counter-examples, version-to-version regression tests, and a hash-chained report that states what each number is valid for ([assurance layer](docs/guide.md#13-assurance-layer)).

## What AEROWEAVE is and is not

**It is** multi-agent algorithm stress testing: many drones in a flat world (or, on model 3, one with height) with noisy sensors, radio, wind, obstacles and faults.

**It is not** flight-dynamics validation (model 3 is a point mass with a thrust vector, not a rotor model), and there is no sim-to-real evidence yet. Results describe the simulator, not real drones. The assurance layer is no certification: [what was found and where it stops](docs/p5-findings.md).

**Only run controllers you trust:** they are ordinary Python, run with your rights and no sandbox.

## Quick start

You need:

- Windows (Linux also builds, see below)
- g++ on PATH (tested with g++ 16.2, WinLibs 64-bit)
- Python 3.10 or newer (no extra packages)
- PowerShell 7 (`pwsh`)

In the repository root, build the engine:

```powershell
pwsh -NoProfile -File build.ps1
```

On Linux, `build.ps1` runs under `pwsh` too and makes `build/libaeroweave_core.so`. CI builds both. Only Windows is promised to match the pinned run hashes.

Optional: install the package so `import aeroweave` works everywhere. pip may download its build tool (setuptools).

```powershell
pip install -e .
```

Fly the first demo (one drone, a few waypoints):

```powershell
python examples/go_to_waypoint.py
```

It prints a run folder inside `runs/`. To watch it:

1. Double-click `viewer/index.html` (Edge or Chrome, no server needed).
2. Press **Open folder** and pick that run folder.
3. Press **Play** or the Space key. The **Theme** button switches between Auto, Light and Dark.

Now try a swarm:

```powershell
python examples/compare_crossing.py
```

The engine has two **models**. Model 2 is the default (wind and battery physics, draws that stay paired between controllers). Scenarios with `"model": 1` run the older engine unchanged: see [model versions](docs/guide.md#model-versions).

**3D (model 3).** Put `"model": 3` in a scenario and the drones fly in 3D: altitude, a thrust-and-tilt multicopter, obstacles with height, a barometer and a range finder that looks up and down. The viewer shows such runs in a **Top / 3D** switch. Models 1 and 2 are unchanged. Ready scenarios are in `scenarios/3d/`; try `python examples/crossing_3d.py` and `python examples/climb_over.py`. Everything is in [model 3 in the guide](docs/guide.md#model-3-flying-in-3d).

Then read the **[user guide](docs/guide.md)**: writing a controller, scenario files, timing and reproducibility, metrics, faults, experiments, failure search and the viewer.

## What's where

| Folder or file | What is in it |
|---|---|
| `core/` | C++ engine, its C API (`core/include/aeroweave.h`) and C++ tests |
| `python/aeroweave/` | Python package: runner, experiments, explanations, search |
| `examples/` | Ready controllers. [Which one avoids what](docs/guide.md#9-example-controllers) |
| `scenarios/` | Worlds to fly in. `benchmark/` is a frozen set, `found/` holds failing cases a search saved |
| `experiments/`, `searches/` | Ready experiment and search files |
| `specs/`, `profiles/`, `assurance/` | Requirements, the cases they are measured on, and the frozen assurance set |
| `run_experiment.py`, `run_search.py` | Start experiments and searches |
| `viewer/` | Replay viewer, one HTML file. `python -m aeroweave.mcap <run folder>` also exports a run for Foxglove ([how](docs/guide.md#export-to-mcap-foxglove)) |
| `.github/workflows/` | CI: Windows and Linux builds, tests, coverage |
| `docs/` | [`guide.md`](docs/guide.md), [speed at 10 to 1000 drones](docs/scale.md), design notes, [release notes](docs/release-notes.md) and the specs |
| `runs/`, `build/` | Made by you: results and the built engine |

## Tests

```powershell
pwsh -NoProfile -File build.ps1 -Test
```

```powershell
python -m unittest discover -s tests -v
```

The first runs the C++ tests. The second runs the Python tests (viewer tests too, if Chrome is installed) and needs the engine built. `AW_FAST=1` skips the slowest tests. More on [tests and CI](docs/guide.md#11-tests-and-ci).

## License

GNU General Public License v3.0 or later (`SPDX-License-Identifier: GPL-3.0-or-later`) — see [LICENSE](LICENSE).
