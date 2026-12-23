<p align="center">
  <img src="docs/assets/aeroweave-logo.png" alt="AEROWEAVE" width="560">
</p>

<p align="center">
  <a href="LICENSE"><img src="https://img.shields.io/badge/License-GPLv3-blue.svg" alt="License: GPL v3"></a>
  <img src="https://img.shields.io/badge/python-3.10%2B-blue.svg" alt="Python 3.10+">
  <img src="https://img.shields.io/badge/deps-no%20third--party-brightgreen.svg" alt="No third-party dependencies">
  <img src="https://img.shields.io/badge/platform-Windows%20%7C%20Linux-lightgrey.svg" alt="Windows | Linux">
  <a href="https://github.com/ItsMrZxD/aeroweave/actions/workflows/ci.yml"><img src="https://github.com/ItsMrZxD/aeroweave/actions/workflows/ci.yml/badge.svg" alt="CI"></a>
</p>

# AEROWEAVE

AEROWEAVE is a drone and swarm simulator for testing control code: you write a controller in Python,
a C++ engine flies it, and the same seed gives the same flight.

![Ten simulated drones fly through one point and crash](media/lab.gif)

**[Open the lab](https://itsmrzxd.github.io/aeroweave/)** in your browser. It starts flying, and there is nothing to install.
The same page is in this repository as `lab/dist/lab.html`.

[Launch video](media/aeroweave-launch.mp4)

## Three claims

All three are about the simulator. No real drone was flown.

### The same simulated flight in every browser and system we tried, to the last bit

On engine model 4, the 20 test flights of the lab give the same fingerprint in Chrome, Edge and Firefox
and on the engine built for Windows. In Chrome and Firefox on Windows and Linux machines, 20 of 20 match too.

Limit: this is model 4, on ordinary PC processors. Models 1 to 3 use the system's maths library, and their
runs differ between Windows and Linux. Safari, phones and ARM processors were not tried.

Check: open [the lab](https://itsmrzxd.github.io/aeroweave/), then add this to the end of its address. The page flies the flight again
and says whether the fingerprint is the same.

```text
#v1.WyJjcm9zc2luZyIsMTAsMSwic3RyYWlnaHQiLFszLDQwLDAuOF0sW10sW10sMCw2MDAsImMyNGJmNTFiZTlkNyJd
```

Or compare all 20 flights on your own engine (see [Install](#install); needs Node):

```powershell
pwsh -NoProfile -File build.ps1
node lab/test/core_from_page.js
node --test lab/test/test_core.js
node lab/test/cases.js
python lab/test/native_check.py
```

### Three rules cut crashes between simulated strangers by half to three quarters

In one exam, flown once, 6,400 simulated drones an arm flew through two places the rules had never seen.
With no rules 1,591 crashed. With the three rules 390 crashed, 75 % fewer (95 % interval 74 to 77).

Limit: it depends on how crowded it is. The same places, flown again later, gave 53 % fewer in the loosest traffic
and 78 % in the tightest. Two places only, and every drone has to sense its neighbours within 25 m.

Check: open [the rulebook page](https://itsmrzxd.github.io/aeroweave/rulebook.html), or fly part of the exam again:

```powershell
python v3/phase3/again.py
```

### A shield that kept simulated drones from crashing, with a proof behind it

A layer under any controller that sends velocities. For engine models 2 and 3 there is a proof that the method
keeps a drone off walls and other shielded drones. The program that flies it is tested: 0 touches in 6,600
hostile flights.

Limit: one kind of drone, a position reading within 0.70 m (the engine's default sensors are worse, and it refuses
them), wind of at most 2 m/s (model 2) or 1 m/s and level (model 3), no faults, one shared book of reserved space.
Nobody outside this project has reviewed the proof. It does not carry over to model 4. Safe is not the same as
arriving: drones that fly straight across a circle block each other.

Check: two programs check the proof's numbers in exact fractions. The one for model 2 is 249 lines.

```powershell
python v3/phase4/checker.py
python v3/phase4/checker3.py
```

[How the shield works, and how to use it](docs/shield.md).

## What it is not

It is a simulator. There is no evidence from real flights of your drone, and nothing here is a
certification. Its forces were compared with recorded flights of two real drones; what that showed, good
and bad, is in [how it was checked](docs/how-it-was-checked.md).

Controllers are ordinary Python and run with your own rights, with no sandbox. Only run controllers you trust.

## Install

You need Windows or Linux, **g++** on `PATH` (tested with 16.2, `-std=c++17`), **Python 3.10+** with no extra
packages, and **PowerShell 7** (`pwsh`), which runs the build. Node is only needed for the lab's test.

```powershell
pwsh -NoProfile -File build.ps1
```

## Your first controller

A controller is a class with `reset()` and `step()`. `step()` gets what one drone senses and returns a
command. Save this in the repository root as `east.py`:

```python
# east.py
import sys

sys.path.insert(0, "python")
from aeroweave import Command, DroneController, run


class East(DroneController):
    def step(self, obs):
        return Command.velocity(3.0, 0.0)


result = run("scenarios/one-drone-waypoint.json", East)
print(result.verdict, result.path)
```

The first line below says `fail`, because `East` never looks for its waypoint. The demo in the second one does:

```powershell
python east.py
python examples/go_to_waypoint.py
```

[Getting started](docs/start.md) goes on from here: a first swarm, your own controller, an experiment and
reading a crash.

## More

- [User guide](docs/guide.md): controllers, scenarios, models, faults, experiments, failure search, viewer
- [Design notes](docs/design.md) and [speed notes](docs/scale.md)
- [How it was checked](docs/how-it-was-checked.md), with what failed
- [The shield](docs/shield.md) and [the rulebook](docs/rulebook.md)
- [Counter-drone defense lab](docs/guide.md#15-defense-lab): protect a zone against simulated intruders
- [Assurance layer](docs/guide.md#13-assurance-layer): requirements, fault schedules and evidence you can fly again
- [Release notes](docs/release-notes.md)

## License

GNU General Public License v3.0 or later (`SPDX-License-Identifier: GPL-3.0-or-later`), see
[LICENSE](LICENSE).
