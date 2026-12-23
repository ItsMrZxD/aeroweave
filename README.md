<p align="center">
  <img src="docs/assets/aeroweave-logo.png" alt="AEROWEAVE" width="560">
</p>

<p align="center"><b>A virtual laboratory for testing autonomous drone and swarm algorithms.</b></p>

<p align="center">
  <a href="https://itsmrzxd.github.io/aeroweave/">Try it in your browser</a> &nbsp;|&nbsp;
  <a href="https://itsmrzxd.github.io/aeroweave/video.html">Watch the launch video</a> &nbsp;|&nbsp;
  <a href="docs/guide.md">Read the user guide</a>
</p>

<p align="center">
  <a href="LICENSE"><img src="https://img.shields.io/badge/License-GPLv3-blue.svg" alt="License: GPL v3"></a>
  <img src="https://img.shields.io/badge/python-3.10%2B-blue.svg" alt="Python 3.10+">
  <img src="https://img.shields.io/badge/deps-no%20third--party-brightgreen.svg" alt="No third-party dependencies">
  <img src="https://img.shields.io/badge/platform-Windows%20%7C%20Linux-lightgrey.svg" alt="Windows | Linux">
  <a href="https://github.com/ItsMrZxD/aeroweave/actions/workflows/ci.yml"><img src="https://github.com/ItsMrZxD/aeroweave/actions/workflows/ci.yml/badge.svg" alt="CI"></a>
</p>

![Ten simulated drones fly through one point and crash](media/lab.gif)

Drone software has to work when the GPS drops out, the wind picks up and twenty other drones want the same
airspace. Finding out with real drones is slow and expensive. AEROWEAVE does it in simulation: you write the
controller in Python, a C++ engine flies one drone or a thousand, and every failure can be flown again exactly
as it happened.

The project has three main parts:

- **Drone simulator.** Fly a drone or a swarm in 2D or 3D with noisy sensors, radio, wind, obstacles and
  faults. Compare controllers over many runs, find out why a flight failed, and search for situations that
  break your code.
- **Defense lab.** Protect a zone against intruder drones. Simulated radar, cameras and microphones detect
  them, a tracker follows them, and defenders intercept. The score is how many got through.
- **Autonomy assurance layer.** Write down what your drone must always do, test it under planned faults, and
  get evidence that someone else can check. It also tells you if a new version is worse than the last one.

## Try it now

[Open the lab](https://itsmrzxd.github.io/aeroweave/). It runs the real engine inside a web page, so there is
nothing to install. Cut a motor, turn off the GPS, then ask why the drone crashed.

You can also [open this crash](https://itsmrzxd.github.io/aeroweave/#v1.WyJjcm9zc2luZyIsMTAsMSwic3RyYWlnaHQiLFszLDQwLDAuOF0sW10sW10sMCw2MDAsImMyNGJmNTFiZTlkNyJd).
Your browser flies all ten drones again from the start and checks that the flight has the same fingerprint.

## Results

| Question | Result in simulation | Read more |
|---|---|---|
| Can a flight be repeated exactly? | On the newest drone model, 20 of 20 test flights match in Chrome and Firefox on Windows and Linux | [How it was checked](docs/how-it-was-checked.md) |
| Can simple rules prevent crashes between drones that don't know each other? | Three rules cut crashes from 1,591 to 390 of 6,400 drones | [The rulebook](docs/rulebook.md) |
| Can a safety layer keep a bad controller from crashing? | 0 touches in 6,600 flights that tried to cause one, with a mathematical proof behind the method | [The shield](docs/shield.md) |

Each result has limits, and they matter:

- **Repeating a flight:** the older models 1 to 3 give the same run only on the same system. Windows and Linux
  differ. Phones, Safari and ARM processors were not tried.
- **The rulebook:** the gain depends on traffic. It was 53 % fewer crashes in the loosest traffic and 78 % in the
  tightest, in two test places. See it on [the rulebook page](https://itsmrzxd.github.io/aeroweave/rulebook.html).
- **The shield:** the proof covers models 2 and 3, one kind of drone, light wind, a good position reading and no
  faults. It does not carry over to the newest model, and nobody outside the project has reviewed it.

## How it is built

- **Engine:** about 9,000 lines of C++17 behind a plain C interface. The same code is compiled for Windows, Linux
  and the browser (WebAssembly).
- **Python side:** about 17,000 lines for running, measuring and explaining flights. It uses only the standard
  library.
- **Drone models:** four, from a simple 2D point to a rigid body on spinning rotors with a battery, contact,
  downwash and turbulence. The newest one was compared with recorded flights of two real drones.
- **Statistics:** results come with 95 % confidence intervals, and two controllers are compared on the same seeds.
- **Tests:** over 1,000 Python tests and about 850,000 checks in C++, on Windows and Linux. Every push runs all but
  the slowest, and once a week everything runs. Over 100 stored fingerprints show if an old flight changes by a
  single bit.
- **Failures are written down too.** [How it was checked](docs/how-it-was-checked.md) lists what missed its
  target and where the physics is wrong.

## What it does not show

AEROWEAVE tests decisions, in simulation. No real drone has been flown with it, and nothing here is a
certification. The newest model predicts turning forces badly at high speed, and its downwash is too strong at a
distance.

Controllers are ordinary Python and run with your own rights, with no sandbox. Only run controllers you trust.

## Install

You need Windows or Linux, **g++** on `PATH` (tested with 16.2, `-std=c++17`), **Python 3.10+** with no extra
packages, and **PowerShell 7** (`pwsh`), which runs the build on both systems.

```powershell
pwsh -NoProfile -File build.ps1
python examples/go_to_waypoint.py
```

The second line flies one drone and prints a folder inside `runs/`. To watch the flight, open
`viewer/index.html` in Chrome or Edge, press **Open folder** and pick that folder.

Then try twenty drones that cross paths, first without and then with collision avoidance:

```powershell
python examples/compare_crossing.py
```

[Getting started](docs/start.md) goes on from here, step by step.

## Your first controller

A controller is a class with `reset()` and `step()`. `step()` gets what the drone senses and returns a command.
This one flies straight at each waypoint. Save it in the repository root:

```python
import math
import sys

sys.path.insert(0, "python")
from aeroweave import Command, DroneController, OBS_POSITION, run


class GoToWaypoint(DroneController):
    def reset(self, drone_id, info):
        self.waypoints = list(info["waypoints"])
        self.max_speed = info["drone_type"].get("max_speed", 10.0)

    def step(self, obs):
        if not obs.flags & OBS_POSITION:      # no GPS this step
            return Command.hold()
        while self.waypoints:
            x, y, radius = self.waypoints[0]
            distance = math.hypot(x - obs.x, y - obs.y)
            if distance > radius:
                speed = min(self.max_speed, distance)
                return Command.velocity((x - obs.x) / distance * speed, (y - obs.y) / distance * speed)
            self.waypoints.pop(0)             # reached, take the next one
        return Command.hold()


result = run("scenarios/one-drone-waypoint.json", GoToWaypoint, seed=0)
print(result.verdict, result.path)
```

## What you can do with it

| Goal | Start here |
|---|---|
| Fly a swarm | `python examples/flocking.py`, `python examples/formation.py` |
| Fly in 3D | `python examples/crossing_3d.py` |
| Test a controller under every fault | `python examples/stress_test.py` |
| Compare two controllers over many seeds | `python run_experiment.py experiments/crossing-naive-vs-orca.json` |
| Search for situations that break one | `python run_search.py searches/orca-crossing.json` |
| Build a world, or import a 3D model | `editor/index.html`, `python examples/import_proof.py` |
| Train your own AI pilot | `python examples/train_pilot.py --out runs/pilot.json`, then `python examples/fly_pilot.py runs/pilot.json` |
| Defend a zone | `python examples/defend.py` |
| Find the gap in a defense and close it | `python examples/defense_blindspot.py` |
| Send your own intruder | `python examples/byo_attacker.py` |
| Collect evidence and check it again | `python examples/assurance_proof.py` |

The failure search, the defense gap and the evidence demo can take 10 minutes or more. The sample comparison
has strict rules, so expect most of them to say FAIL: it shows how the report works.

The guide lists [every example and its limits](docs/guide.md#9-example-controllers).

## Project layout

| Folder | What is in it |
|---|---|
| `core/` | C++ engine, its C interface and its tests |
| `python/aeroweave/` | Python package: runs, metrics, experiments, explanations, search, defense, assurance |
| `lab/` | The browser lab |
| `examples/`, `scenarios/` | Ready controllers and worlds to fly them in |
| `experiments/`, `searches/` | Ready experiments and failure searches |
| `specs/`, `profiles/`, `assurance/` | Requirements and the cases they are tested on |
| `editor/`, `worlds/`, `tools/` | World builder, sample worlds and import tools |
| `viewer/` | Replay viewer in one HTML file |
| `v3/` | The work behind the rulebook, the shield and the newest drone model |

## Run the checks

```powershell
pwsh -NoProfile -File build.ps1 -Test
python -m unittest discover -s tests
```

The second command takes long. Setting `AW_FAST=1` leaves out the slowest tests.

## Documentation

- [Getting started](docs/start.md) and the [user guide](docs/guide.md)
- [Defense lab](docs/guide.md#15-defense-lab) and [assurance layer](docs/guide.md#13-assurance-layer)
- [The rulebook](docs/rulebook.md) and [the shield](docs/shield.md)
- [How it was checked](docs/how-it-was-checked.md), [design notes](docs/design.md) and [speed notes](docs/scale.md)
- [The newest drone model](docs/model4.md) and the [release notes](docs/release-notes.md)

## License

GNU General Public License v3.0 or later (`SPDX-License-Identifier: GPL-3.0-or-later`), see
[LICENSE](LICENSE).
