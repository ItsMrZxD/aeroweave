# AEROWEAVE user guide

This guide is for someone who has never seen the project. New here? Start with [getting started](start.md), which installs and flies a first drone.

All commands and samples run from the repository root. The Python samples need `import aeroweave` to work. Either run `pip install -e .` once, or set the path in your PowerShell window:

```powershell
$env:PYTHONPATH = "python"
```

Contents: [What it is and is not](#what-aeroweave-is-and-is-not) · [1 Concepts](#1-concepts) · [2 Controllers](#2-writing-a-controller) · [3 Scenarios](#3-scenario-files) · [4 Running](#4-running) · [5 Faults and hooks](#5-faults-and-hooks) · [6 Experiments](#6-experiments) · [7 Failure search](#7-failure-search) · [8 Viewer](#8-viewer) · [9 Examples](#9-example-controllers) · [10 Troubleshooting](#10-troubleshooting) · [11 Tests and CI](#11-tests-and-ci) · [12 Training](#12-training-environment-p3a) · [13 Assurance](#13-assurance-layer) · [14 Phase-0 findings](#14-phase-0-findings) · [15 Defense lab](#15-defense-lab)

## What AEROWEAVE is and is not

**It is** a tool for stress testing multi-agent algorithms in a simulated world, flat (models 1 and 2) or with height (models 3 and 4): many drones, noisy sensors, radio, wind, obstacles and faults, repeated over seeds, with statistics.

**It is not** a flight-dynamics simulator, and nothing here validates one. Models 1 and 2 have no height at all. Model 3 adds height and a tilt-and-thrust flight model (a point mass, see [model 3](#model-3-flying-in-3d)), but still no rotors, no attitude loop beyond a first-order lag and no aerodynamics beyond drag. [Model 4](#model-4-rotors-weight-and-air) has rotors, weight, spin, contact and downwash, and its forces were compared with recorded flights of two real drones; what that showed, good and bad, is listed there. All of them are for testing swarm and defence algorithms, not for tuning a flight controller, and no whole mission has been compared with real drones.

So read every result as "in this simulator, engine version X". An intervention effect, a confirmed failure or a passed rule says how the simulated system behaves. It does not say how a real fleet will.

## 1. Concepts

| Word | Meaning |
|---|---|
| World | A rectangle with walls, obstacles, wind and radio conditions. Flat on models 1 and 2, with height on 3 and 4 |
| Drone | A disk that flies in the world. On model 4 it is a body on spinning rotors |
| Drone type | A named set of size, limits, sensors, battery and radio. Drones share types |
| Scenario | A JSON file: world, drone types, drones, mission, faults |
| Controller | Your Python class. It reads observations and returns commands |
| Run | One scenario + one controller + one seed. It makes a run folder and metrics |
| Seed | A whole number. Same scenario, controller and seed give the same run again (see the [reproducibility contract](#reproducibility-contract)) |
| Experiment | Many runs: scenarios x variants x controllers x seeds, with statistics |
| Search | Looks for scenario settings that make one controller fail |

**Units.** Metres, seconds, radians. Speeds in m/s. Battery from 0 to 1.

**Coordinates.** The origin is the bottom-left corner of the world. `x` points right, `y` points up. On models 3 and 4 `z` is height above the ground (`z = 0`) and points up too; models 1 and 2 have no `z`.

**Heading.** 0 points along +x. Angles grow counter-clockwise, so `pi/2` points along +y.

- A **velocity drone** (default) is told a velocity. Its heading follows the direction it moves. Below 0.05 m/s the heading stays as it was.
- A **turn drone** (`"commands": "turn"`) flies like a plane. It is told a speed and a turn rate.

**Two clocks.** The engine moves the physics at 200 Hz. Your controller is called at `control_hz` (default 50 Hz). `200 / control_hz` must be a whole number. A command holds until the next one (details: [timing contract](#timing-contract)).

**Truth and observations.** The engine knows the exact state (truth). Your controller only gets noisy sensor readings. Truth goes to the recording, the metrics and the hooks.

**Cheat mode** (`cheat=True`, `--cheat`) removes sensor noise, GPS and compass drift, velocity bias, range-finder errors and neighbour misses (so the `gps_noise` and `compass_drift` faults do nothing). It keeps the other faults, a low GPS rate, radio loss and wind.

## 2. Writing a controller

There are two kinds.

| | `DroneController` | `FleetController` |
|---|---|---|
| How many | One object per drone | One object for all drones |
| You pass to `run()` | The class (or a function that makes one) | An object you made |
| Start | `reset(drone_id, info)` | `reset(info)` |
| Each step | `step(obs)` returns a `Command` | `step(fleet_obs)` gets `{drone_id: Obs}`, returns `{drone_id: Command}` |
| Notes | `self.note(key, value)` | `self.note(drone_id, key, value)` |

`reset` is called once before the first step. `step` is required.

Your file may import any Python library. AEROWEAVE itself needs only the standard library.

**Only run controllers you trust.** A controller, a hook, or a controller named in an experiment or search file is ordinary Python. It runs with your rights, with no sandbox.

A fleet controller may leave drones out of its answer. They keep their last command. A new drone's first command is "velocity (0, 0)" (a turn drone starts straight ahead at `min_speed`).

### Drones that are out of play

A drone is out of play once it has crashed, landed (empty battery) or failed.

- **`DroneController`:** `step` is no longer called for it, so it commands and sends nothing. Instead `on_lost(cause, t)` is called once, after the step in which it went out. `cause` is `"crash"`, `"battery"` or `"failure"`, `t` the time in s. The method is optional. Notes made in it go with the next step, if there is one. The frames have no `cmd` row for such a drone.
- **`FleetController`:** `step` still gets every drone's `Obs`. A lost one has `obs.flags == 0` and the engine ignores what you command to it. Over a ground link the newest *received* `Obs` is shown, so that mark arrives late or never.

If your code raises an error, the run stops. The verdict is `"error"` and `result.error` holds the message.

### `info` in `reset`

Per drone (`DroneController`):

| Key | What it is |
|---|---|
| `scenario` | The whole scenario dict, exactly as written. It holds the world size, obstacles, wind, all start positions and the faults |
| `seed` | The run's seed |
| `control_dt` | Seconds between two steps |
| `drone_id` | This drone's id |
| `rng` | A `random.Random` of this drone's own, seeded from the run's seed and the drone id |
| `drone_type` | This drone's type dict, **as written in the scenario**. Defaults are not filled in, so use `.get(key, default)` |
| `waypoints` | List of `(x, y, radius)` for this drone, in order |

A `FleetController` gets `scenario`, `seed`, `control_dt`, `drones` and its own `rng` (seeded from the run's seed). `drones` is `{drone_id: per-drone dict}`.

You get copies. Changing them changes nothing in the run.

### Random numbers: use `info["rng"]`

Keep it in `reset` (`self.rng = info["rng"]`) and draw from it. The same run then draws the same numbers.

Do not use the global `random` module. If a controller step changes its state, the run gets this warning in `result.warnings` and `explanations.json`: *"controller used the global random module; replays and seeds are not reliable; use info['rng']"*. The check covers Python's `random` during `step` only. Unseeded numbers from anywhere else (NumPy, `secrets`, the clock) are not detected.

### State for replays (optional)

Counterfactual replays (section 4) need to rewind your controller. By default it is deep-copied, so everything in it must be deep-copyable. If it cannot be (an open file, a lock, a loaded model), define **both** methods:

| Method | Contract |
|---|---|
| `get_state()` | Return a deep-copyable value holding everything that changes after `reset()` and that your commands depend on, including `rng.getstate()` if you draw from an rng |
| `set_state(state)` | Put this same object back exactly as it was. It is called possibly many times, with its own copy of the state |

The controller is then not deep-copied. After `set_state()`, the same observations must give the same commands. Hooks are always deep-copied.

### `Obs`: what a drone senses

| Field | Unit | Meaning |
|---|---|---|
| `drone_id` | | Who this is |
| `flags` | bits | Which readings are new: `OBS_POSITION`, `OBS_VELOCITY`, `OBS_HEADING`, `OBS_BATTERY` |
| `fresh` | set | The same as text: `"position"`, `"velocity"`, `"heading"`, `"battery"` |
| `x`, `y` | m | Position, in world axes |
| `vx`, `vy` | m/s | Velocity over the ground, in world axes |
| `heading` | rad | Heading, 0 = +x. With noise it can fall slightly outside `-pi..pi`, so wrap angle differences yourself |
| `battery` | 0..1 | Exact |
| `neighbours` | tuple | `Neighbour` items, sorted by `other_id` |
| `messages` | tuple | Radio messages that arrived since the last step |
| `ranges` | tuple of m | Range-finder distances by beam. Empty if the type has no range finder |
| `age` | s | Above 0 only for a fleet controller over a ground link |

**Model 3 adds** (all 0.0 on models 1 and 2, so old code is unaffected):

| Field | Unit | Meaning |
|---|---|---|
| `z` | m | GPS height. New together with `x`, `y` (`OBS_POSITION`) |
| `vz` | m/s | Vertical velocity. New together with `vx`, `vy` (`OBS_VELOCITY`) |
| `altitude` | m | Barometer height. Fresh at every control step when `OBS_ALTITUDE` is set (`obs.has_altitude`, `"altitude"` in `obs.fresh`) |

The barometer is steadier than the GPS height but wanders slowly (`baro_drift`). Take height from `altitude` when you can: see [holding height](#holding-height-and-old-controllers).

A reading that is not new holds its last value (0 if there never was one). **`obs.flags & OBS_POSITION` tells you whether `x` and `y` are new.** It is off during a GPS dropout, between readings of a slow GPS, and for a drone that is out of play. With a slow GPS that is most steps, so do not stop the drone just because it is off.

### Neighbours

Needs `sensors.neighbour_range` above 0. A neighbour is any other flying drone whose centre is within that range. Obstacles do not block this sensor.

| Field | Unit | Meaning |
|---|---|---|
| `other_id` | | The other drone |
| `dx`, `dy` | m | Its position **minus** yours, in **world axes** (not rotated with your heading) |
| `dvx`, `dvy` | m/s | Its velocity minus yours, in world axes |
| `heading` | rad | Its own heading (absolute) |

So its position is about `(obs.x + n.dx, obs.y + n.dy)`. A neighbour can be missing for a step (`neighbour_miss`).

On models 3 and 4 a neighbour also has `dz` (its height minus yours, m) and `dvz` (m/s), both 0.0 on models 1 and 2. `neighbour_range` is then a **3D** distance, so a drone in another height layer can still be inside it: filter on `abs(n.dz)` yourself if you want layers.

### Range beams

Needs `sensors.range` in the drone type. Beam `i` of `beams` points at this angle **relative to the drone's heading**, counter-clockwise:

```text
angle(i) = -fov/2 + (i + 0.5) * fov / beams
direction in the world = heading + angle(i)
```

- Defaults: 16 beams, `fov` 6.2832 (all round), `max_range` 20 m.
- Beam 0 is the rightmost one. With all round view it points almost backwards. With an even number of beams none points exactly ahead.
- The engine uses the true heading. You only have the noisy `obs.heading`.
- A distance is measured from the drone's centre to the first obstacle, world edge or other flying drone.
- `max_range` means nothing was hit.
- `None` means a **dead beam** (the `range_dead_beam` fault). Skip it.
- Readings are noisy. They can also be plainly wrong if `p_short`, `p_max` or `p_rand` are set.
- **Model 3:** the fan above is *row 0*, at elevation 0. `range_rows` (list of elevations, rad) adds rows, each with the same horizontal beams tilted up or down by its elevation, and `range_down` / `range_up` add one beam straight down or up. `obs.ranges` is ordered row by row in the order given, beams within a row as above, then the down beam, then the up beam. Beams also hit the ground, the ceiling and the sides, tops and undersides of obstacles. `world.range_beams` gives each beam's `elevation` (`Range.elevation`, 0.0 on models 1 and 2).

### Radio

Needs `radio.range` above 0 in the sender's drone type. Sending without a radio ends the run with an error.

- Send: put `messages=[(to_id, data), ...]` in a command. `to_id` -1 means everyone in range.
- `data` is anything JSON can hold, at most 256 bytes as JSON. Tuples arrive as lists.
- Receive: `obs.messages` holds `Message(msg_id, from_id, data)`. Each message appears once. The earliest is the next step.
- The sender's range counts. Messages can be lost or late. Obstacles do not block radio.

### Commands

| Call | For | Meaning |
|---|---|---|
| `Command.velocity(vx, vy, vz=0.0, messages=None)` | velocity drones | Fly at this velocity, world axes. `vz` (m/s, up is positive) is for the 3D models (3 and 4): models 1 and 2 ignore it |
| `Command.turn(speed, rate, climb=0.0, messages=None)` | turn drones | Speed in m/s, turn rate in rad/s, positive = counter-clockwise. `climb` (m/s) is model 3 only (model 4 has no turn drones) |
| `Command.hold(messages=None)` | velocity drones only | The same as velocity (0, 0) |

**Limits.** A velocity is cut to `max_speed`. The drone then changes speed at most at `max_accel`, and takes about `response_time` to follow. A turn drone's speed is kept between `min_speed` and `max_speed`, its turn rate within `max_turn_rate`. The wrong kind of command, or a number that is not finite, ends the run with an error. `Command.hold()` on a turn drone is the wrong kind.

### Notes

`self.note("name", value)` saves something about this step. The value is `None`, a bool, text, a finite number, or a list of up to 16 numbers. At most 32 keys per drone per step. Notes go to the black box. With `record_notes=True` they also go to the recorded frames.

### Waypoints

The engine counts a waypoint when the drone's **true** centre is within its radius. Your controller must track its own progress. With noisy GPS, switch to the next one a bit inside the radius, as below.

### A complete example

Save as `my_controller.py` in the repository root.

```python
import math

from aeroweave import Command, DroneController, run


class MyController(DroneController):
    """Fly to the waypoints. Push away from near drones and near things."""

    def __init__(self, gain=1.0):
        self.gain = gain

    def reset(self, drone_id, info):
        self.waypoints = list(info["waypoints"])
        kind = info["drone_type"]
        self.max_speed = kind.get("max_speed", 10.0)
        self.finder = kind.get("sensors", {}).get("range")
        self.has_radio = kind.get("radio", {}).get("range", 0) > 0
        self.next = 0

    def step(self, obs):
        # With no new GPS reading, obs.x and obs.y hold the last one.
        while self.next < len(self.waypoints):
            x, y, radius = self.waypoints[self.next]
            if math.hypot(x - obs.x, y - obs.y) > 0.8 * radius:
                break
            self.next += 1
        else:
            return Command.hold()                      # all done

        vx, vy = self.gain * (x - obs.x), self.gain * (y - obs.y)
        speed = math.hypot(vx, vy)
        if speed > self.max_speed:
            vx, vy = vx * self.max_speed / speed, vy * self.max_speed / speed

        for n in obs.neighbours:                       # dx, dy are world axes
            d = max(math.hypot(n.dx, n.dy), 0.1)
            if d < 3.0:
                vx -= 2.0 * (3.0 - d) * n.dx / d
                vy -= 2.0 * (3.0 - d) * n.dy / d

        if obs.ranges:
            fov = self.finder.get("fov", 6.2832)
            beams = len(obs.ranges)
            for i, distance in enumerate(obs.ranges):
                if distance is None or distance >= 2.0:     # dead beam, or far
                    continue
                angle = -fov / 2 + (i + 0.5) * fov / beams  # relative to heading
                world = obs.heading + angle
                vx -= (2.0 - distance) * math.cos(world)
                vy -= (2.0 - distance) * math.sin(world)

        self.note("messages_heard", len(obs.messages))
        messages = None
        if self.has_radio:
            messages = [(-1, [round(obs.x, 1), round(obs.y, 1)])]
        return Command.velocity(vx, vy, messages=messages)


if __name__ == "__main__":
    result = run("scenarios/swarm-crossing.json", MyController, seed=1)
    print(result.verdict, result.metrics["collisions"], result.path)
```

```powershell
python my_controller.py
```

This shows the interface. It is not a good avoidance method. Simple pushes like these still crash in crowds, and they can get stuck behind obstacles.

### A fleet controller

Save as `my_fleet.py`.

```python
import math

from aeroweave import OBS_POSITION, Command, FleetController, run


class Dispatcher(FleetController):
    def reset(self, info):
        self.goals = {i: list(d["waypoints"]) for i, d in info["drones"].items()}

    def step(self, fleet_obs):
        commands = {}
        for drone_id, obs in fleet_obs.items():
            if not obs.flags & OBS_POSITION or not self.goals[drone_id]:
                continue                       # left out: keeps its last command
            x, y, radius = self.goals[drone_id][0]
            if math.hypot(x - obs.x, y - obs.y) <= 0.8 * radius:
                self.goals[drone_id].pop(0)
                commands[drone_id] = Command.hold()
                continue
            self.note(drone_id, "goal", [x, y])
            commands[drone_id] = Command.velocity(x - obs.x, y - obs.y)
        return commands


if __name__ == "__main__":
    result = run("scenarios/ground-fleet.json", Dispatcher(), seed=1)
    print(result.verdict, result.metrics.get("ground_link"))
```

If the scenario has `"ground"`, a fleet controller talks over that radio link (C++ engine only):

- Its commands can be lost or late. A drone that gets nothing keeps its last command.
- `fleet_obs` holds the newest observation that **arrived** from each drone, with `obs.age` in seconds. A lost drone's last report stays, and ages.
- Drones never heard from are left out.
- These observations carry **no neighbours, ranges or messages**.

A `DroneController` always runs on board and never uses this link.

## 3. Scenario files

How each part works inside: [`design.md`](design.md). The keys for teams, zones and detection sensors are in [section 15](#15-defense-lab).

### Strict keys

`run()` and `load_scenario()` check every key at every level, for files and dicts. An unknown key raises `ScenarioError` (a `ValueError`) with its path and often a suggestion:

```text
scenario: drone_types.quad.max_sped is not a known key (did you mean "max_speed"?)
```

- **Comment keys** are allowed in every object, with any content: `note`, `description`, `tags`, `found_by`, and every key that starts with `_`. The names under `drone_types` are your own.
- Cheap value checks too: numbers where numbers belong, sizes, rates and times not negative, known fault names, shape types, `commands` and `collisions` values, and the `name` rule (`a-z`, `0-9` and `-`, not empty).
- Whether something required is missing, or a value makes sense, is checked by the engine.
- `aeroweave.validate_scenario(dict)` runs the check alone.

### Smallest scenario

Save as `small.json`.

```json
{
  "format": 1,
  "name": "small",
  "world": {"width": 40, "height": 30},
  "time_limit": 30,
  "drone_types": {"quad": {}},
  "drones": [{"id": 0, "type": "quad", "x": 5, "y": 5}],
  "mission": {"waypoints": [{"drone": 0, "x": 30, "y": 20}]}
}
```

`format`, `name`, `world`, `time_limit`, `drone_types` and `drones` are required. An empty drone type is a velocity drone **with noisy position, velocity and heading**, no neighbour sensor, no range finder, no radio and no battery drain.

### A full scenario

Save as `my_scenario.json`.

```json
{
  "format": 1,
  "name": "my-scenario",
  "tags": {"mission": "path", "planning": "online", "world": "dynamic"},
  "world": {"width": 60, "height": 40},
  "control_hz": 50,
  "time_limit": 40,
  "drone_types": {
    "quad": {
      "commands": "velocity",
      "radius": 0.3,
      "max_speed": 4,
      "max_accel": 8,
      "response_time": 0.2,
      "drag": 0.1,
      "sensors": {
        "position_noise": 0.3,
        "velocity_noise": 0.1,
        "heading_noise": 0.02,
        "position_rate": 25,
        "position_drift": 0.3,
        "position_drift_time": 60,
        "velocity_bias": 0.02,
        "heading_drift": 0.001,
        "neighbour_range": 8,
        "neighbour_noise": 0.2,
        "neighbour_miss": 0.05,
        "range": {"beams": 16, "fov": 6.2832, "max_range": 10, "noise": 0.05,
                  "p_short": 0.01, "p_max": 0.01, "p_rand": 0.005}
      },
      "battery": {"hover_drain": 0.002, "speed_drain": 0.0002},
      "radio": {"range": 30, "loss": 0.05, "delay": 0.04}
    },
    "wing": {
      "commands": "turn",
      "radius": 0.5,
      "min_speed": 2,
      "max_speed": 5,
      "max_turn_rate": 1.0
    }
  },
  "drones": [
    {"id": 0, "type": "quad", "x": 5, "y": 10, "heading": 0},
    {"id": 1, "type": "quad", "x": 5, "y": 30, "heading": 0},
    {"id": 2, "type": "quad", "x": 55, "y": 20, "heading": 3.1416}
  ],
  "mission": {
    "waypoints": [
      {"drone": 0, "x": 55, "y": 10, "radius": 1.5},
      {"drone": 1, "x": 55, "y": 30, "radius": 1.5},
      {"drone": 2, "x": 5, "y": 20, "radius": 1.5}
    ],
    "coverage": {"area": {"x": 0, "y": 0, "w": 60, "h": 40}, "cell": 2, "sense_radius": 5}
  },
  "obstacles": [
    {"type": "rect", "x": 28, "y": 16, "w": 4, "h": 8},
    {"type": "polygon", "points": [[40, 34], [46, 34], [43, 38]]}
  ],
  "collisions": "crash",
  "wind": {
    "steady": [2, -1],
    "gust_strength": 0.5,
    "gust_time": 4,
    "zones": [
      {"shape": {"type": "rect", "x": 20, "y": 0, "w": 10, "h": 40}, "wind": [0, 2]}
    ]
  },
  "radio_zones": [
    {"shape": {"type": "rect", "x": 35, "y": 0, "w": 10, "h": 15}, "loss": 0.8}
  ],
  "ground": {"x": 0, "y": 0, "range": 80, "loss": 0.05, "delay": 0.1},
  "faults": [
    {"at": 4, "drone": 0, "fault": "gps_dropout", "duration": 2},
    {"at": 6, "drone": "any", "fault": "motor_weak", "strength": 0.6, "duration": 5},
    {"at": 3, "drone": 1, "fault": "range_dead_beam", "beam": 8},
    {"chance_per_s": 0.02, "drone": "all", "fault": "radio_loss", "duration": 1}
  ],
  "end": {"on_mission_done": true},
  "pass": {"all_waypoints": true, "max_collisions": 0}
}
```

### Top level

| Key | Default | Meaning |
|---|---|---|
| `format` | required | Must be `1` |
| `model` | 2 | Engine model, `1`, `2`, `3` (3D) or `4` (3D with rotors). [What changes](#model-versions) |
| `name` | required | Only `a-z`, `0-9` and `-`, not empty |
| `world.width`, `world.height` | required | Size in m |
| `world.ceiling` | 50 | m, models 3 and 4. Flying above it is an edge collision |
| `start_altitude` | 5 | m, models 3 and 4. Height of a drone that has no `z` |
| `time_limit` | required | The run ends at this time (s) |
| `control_hz` | 50 | Controller rate. `200 / control_hz` must be a whole number |
| `drone_types` | required | Name → drone type |
| `drones` | required | At least one. `id` (whole number, unique), `type`, `x`, `y`, `heading` (0) |
| `mission.waypoints` | none | `drone`, `x`, `y`, `radius` (1.0). Each drone visits its own in file order |
| `mission.coverage` | none | `area` (`x`, `y`, `w`, `h`), `cell` (m), `sense_radius` (5). Measured by Python |
| `obstacles` | `[]` | Shapes (below) |
| `collisions` | `"crash"` | `"ignore"` turns off drone and obstacle crashes. Walls stay |
| `wind` | none | See below |
| `radio_zones` | `[]` | `shape` and `loss` (0..1), both required. Extra loss if sender or receiver is inside |
| `ground` | none | Ground station: `x`, `y`, `range` required; `loss` (0), `delay` (0 s) |
| `faults` | `[]` | Section 5 |
| `end.on_mission_done` | true | End when every drone with waypoints has reached all of them |
| `pass` | | `all_waypoints` (true), `max_collisions` (0) |
| `tags` | none | `mission`: path, distribution, coverage, formation. `planning`: online, offline. `world`: static, dynamic. Only used in experiment reports (a comment key to the checker) |

A run also ends when no drone is flying.

On models 3 and 4, `drones` and `mission.waypoints` also take an optional `z`, and obstacles, zones and the ground station take height keys. All of them are listed in [model 3](#model-3-flying-in-3d).

**Shapes** are used for obstacles, wind zones and radio zones:

- `{"type": "rect", "x": .., "y": .., "w": .., "h": ..}` where `x`, `y` is the lower-left corner.
- `{"type": "polygon", "points": [[x, y], ...]}` with at least 3 points.

**World edges are walls.** A drone that touches one is stopped there and stays alive. It still counts as a collision. Touching an obstacle or another drone is a crash: the drone stops for good. In a drone-drone crash both crash. With `"crash"`, drones may not start inside an obstacle or overlapping.

### Drone type

| Key | Default | Meaning |
|---|---|---|
| `commands` | `"velocity"` | or `"turn"` |
| `radius` | 0.3 | m |
| `max_speed` | 10 | m/s |
| `max_accel` | 5 | m/s² |
| `response_time` | 0.2 | s |
| `drag` | 0.1 | 1/s (velocity drones) |
| `min_speed` | 0 | m/s (turn drones) |
| `max_turn_rate` | 1.0 | rad/s (turn drones) |
| `max_bank` | 0 | rad, 0 = off (turn drones). Also limits the turn rate to `9.81 * tan(max_bank) / max(speed, 0.1)`: a coordinated turn, so faster means wider. Must be below 1.5707 |
| `battery.hover_drain` | 0 | Battery lost per second |
| `battery.speed_drain` | 0 | Battery lost per second per (m/s)². Model 1: ground speed. Model 2: speed through the air (`v - wind`), so wind costs battery even in a hover |
| `radio.range` | 0 | m, 0 = no radio |
| `radio.loss` | 0 | Chance 0..1 per receiver |
| `radio.delay` | 0 | s |

An empty battery lands the drone where it is. It is then out of play.

### Sensors (`sensors` in a drone type)

| Key | Default | Meaning |
|---|---|---|
| `position_noise` | 0.5 | m, standard deviation per axis |
| `velocity_noise` | 0.1 | m/s, per axis |
| `heading_noise` | 0.02 | rad |
| `position_rate` | `control_hz` | Position readings per second |
| `position_drift` | 0 | m, slow GPS error |
| `position_drift_time` | 60 | s, how slowly that error changes |
| `velocity_bias` | 0 | m/s, a fixed error per axis, drawn once per run |
| `heading_drift` | 0 | rad/√s, compass error that wanders |
| `neighbour_range` | 0 | m, 0 = no neighbour sensor |
| `neighbour_noise` | 0.3 | m, per axis on `dx`, `dy` |
| `neighbour_miss` | 0 | Chance 0..1 a neighbour is not reported |
| `range` | none | Range finder: `beams` (16), `fov` (6.2832), `max_range` (20), `noise` (0.05), `p_short`, `p_max`, `p_rand` (all 0) |

`p_short`: a random shorter reading. `p_max`: reads `max_range`. `p_rand`: any value. Their sum is at most 1.

### Model versions

`"model"` picks the physics and random-draw rules. **Model 2 is the default.** Model 1 is the engine as it was before 0.2.0 and gives the same bytes as then. Pin it in a scenario with `"model": 1`, or in an experiment with a variant patch `{"model": 1}`.

| | Model 1 | Model 2 |
|---|---|---|
| Wind on velocity drones | Felt through `drag` only: a drone is off by about 2% of the wind | The inner loop cancels drag through the air and the airspeed is capped at `max_speed`. [Details](#wind) |
| Battery drain | From ground speed | From airspeed (velocity drones) or speed through the air (turn drones). Hovering in wind costs battery |
| Neighbour, radio, ground link, random-fault and `"any"` draws | One stream per drone: they depend on what happened before | Keyed: a hash of who, whom and which step. [Paired by seed](#common-random-numbers-what-the-same-seed-pairs) |

Stays on model 1: every file in `scenarios/found/` and the benchmark set bench-1 (it has `"model": 1`; the runner applies a benchmark-level `model` to every scenario that has none of its own). `meta.json` (`"model"`, missing = 1) and the viewer's Run tab say which model a run used. A snapshot belongs to one model: restoring it into a world of the other is an error. The toy engine is model 1 only and refuses `"model": 2` when a scenario sets it.

Do not compare results across models. A model-1 result is not wrong, it describes a simpler simulator. The new options (`max_bank`, `gps_jump`, `range_burst`) work in both models and are off by default.

**Model 3** (API 9, engine 0.3.0) is opt-in: `"model": 3`. The default stays 2, and models 1 and 2 give the same bytes as before. It adds height, a 3D flight model, obstacles with height and 3D sensors: [next section](#model-3-flying-in-3d). Like the other models it is part of the snapshot, and the toy engine refuses it.

### Model 3: flying in 3D

Put `"model": 3` in a scenario. Drones then have a height `z` (up, ground at `z = 0`), a thrust vector with a tilt limit, and sensors for height. The 2D parts of everything (commands, observations, scenarios, runs) keep working: see [holding height and old controllers](#holding-height-and-old-controllers).

**What the flight model is.** A point mass pushed by a thrust vector. It is the cheap end of the trade-off between realism and speed: good for swarm and defence algorithms, not for tuning a flight controller. There are no rotors.

Each physics tick:

1. The velocity command `(vx, vy, vz)` becomes a wanted acceleration, the same way model 2 does it. Horizontal airspeed is capped at `max_speed`. `vz` is clamped to `[-max_descent, max_climb]`.
2. The thrust that gives it, per unit mass, is the wanted acceleration plus gravity (9.81 m/s²). The thrust is tilted at most `max_tilt` from vertical, and its size is at most `thrust_ratio` × weight. When it must give way, the **horizontal part shrinks first**: altitude comes before speed. Thrust never points down (the drone can only cut thrust, not push itself down).
3. Motors and attitude are not instant. The size of the thrust follows its wanted value as a first-order lag (`motor_tau_up` when rising, `motor_tau_down` when falling), and its direction follows with `tilt_tau`. With all three at 0 there is no lag.
4. Acceleration is the applied thrust minus gravity, plus drag through the air (velocity minus wind). Semi-implicit Euler, 200 Hz, as on the other models.
5. Heading follows the ground velocity as on model 2.
6. Battery drain is the model-2 hover drain × `(|thrust| / weight)^1.5`: a hover costs what it costs on model 2, climbing and fighting wind cost more.

**The drone's shape** is a vertical cylinder, radius `radius` and half-height `radius`. Two drones touch when their horizontal distance is below the sum of their radii **and** their heights differ by less than that sum. A drone touches an obstacle when the 2D footprints overlap and the height ranges overlap.

**Ground and tops.** The ground is `z = 0`. Reaching it (or the top of an obstacle, from above) going down faster than `crash_speed` is a crash: a collision event with value 3 (`"what": "ground"` in `events.jsonl`, `HIT_GROUND` in Python), then the drone is lost as a crash. Slower, the drone rests there: it stays active, cannot sink, and stays put until its thrust rises above hover. Resting on obstacle tops needs `"collisions": "crash"`. A drone hit by a `drone_failure` fault that still touches down slower than `crash_speed` is lost as `"failure"` instead. The ceiling is an edge: flying above it is a collision with value 0.

**New scenario keys** (model 3 only; on other models the engine refuses them). Heights and the extra vector component are optional; leaving them out gives today's 2D behaviour.

| Where | Key | Default | Meaning |
|---|---|---|---|
| top level | `start_altitude` | 5 | m. A drone with no `z` starts at this height, already flying |
| `world` | `ceiling` | 50 | m. The top of the world |
| `drones[]` | `z` | `start_altitude` | m. Start height. `0` puts the drone on the ground |
| `mission.waypoints[]` | `z` | none | m. With `z`, a waypoint is reached on 3D distance; without it, on horizontal distance only (as in 2D) |
| obstacles, `wind.zones[].shape`, `radio_zones[].shape` | `z0`, `z1` | 0, `world.ceiling` | m. The shape pulled up from `z0` to `z1`. With neither key the obstacle is as tall as the world, which is exactly the 2D behaviour. `z0 > 0` gives something to fly under |
| `wind.zones[]`, `radio_zones[]` | `z0`, `z1` | all heights | Also allowed next to `shape`, instead of inside it |
| `wind.steady`, `wind.zones[].wind` | 3rd element | 0 | `[wx, wy]` or `[wx, wy, wz]`. Gusts stay horizontal |
| `ground` | `z` | 0 | m. Height of the ground station. Link range is a 3D distance |

Radio range is a 3D distance too, and so is the range of the neighbour sensor. The jamming and radio zones are volumes between `z0` and `z1`.

**Model-3 drone type keys:**

| Key | Default | Meaning |
|---|---|---|
| `mass` | 1.0 | kg. Must be above 0 |
| `thrust_ratio` | 2.0 | Most thrust ÷ weight. Below 1 the drone cannot hover |
| `max_tilt` | 0.6 | rad, from vertical. Below 1.5707 |
| `max_climb` | 3 | m/s, the largest `vz` |
| `max_descent` | 2 | m/s, the largest downward `vz` |
| `crash_speed` | 2 | m/s. Hitting the ground or a top faster than this is a crash |
| `motor_tau_up` | 0.03 | s, thrust lag when it rises |
| `motor_tau_down` | 0.06 | s, thrust lag when it falls |
| `tilt_tau` | 0.1 | s, lag of the thrust direction |
| `baro_noise` | 0.1 | m, standard deviation of the barometer |
| `baro_drift` | 0.01 | m/√s, the barometer error's random walk |
| `range_rows` | `[0]` | Elevation of each range-finder row, rad (1 to 100 values, each within ±1.5708). Needs `sensors.range` |
| `range_down`, `range_up` | false | One extra beam straight down / up. Need `sensors.range` |
| `imu` | false | Report acceleration and turn rates (see [the IMU](#the-imu-model-3)) |
| `imu_accel_noise`, `imu_gyro_noise` | 0 | Standard deviation per axis of the IMU readings (m/s², rad/s). Need `imu` |

`max_speed` is the horizontal airspeed limit, as on model 2. In `sensors`, model 3 also has `position_noise_z` and `position_drift_z` (m; GPS height noise and slow drift), which default to **1.5 ×** `position_noise` and `position_drift`. `position_rate` and GPS dropout cover height too. Turn drones keep their 2D rules; their `max_climb` and `max_descent` limit the climb rate.

**Faults and overrides.** `motor_weak` multiplies `thrust_ratio` by the strength, so below 1.0 a drone cannot hold altitude. `drone_failure` cuts thrust to 0: the drone falls with drag and crashes on the ground (or an obstacle top). The new fault `baro_drift` makes the barometer error grow by `strength` m/s (default 0.5). A world can switch trouble off with the override `"perfect_altitude"` (`World.override`): no barometer noise or drift, and no GPS height error.

#### The IMU (model 3)

A drone type with `"imu": true` gets six more numbers in its `Obs`: `ax, ay, az` (m/s²) and `roll_rate, pitch_rate, yaw_rate` (rad/s), with `obs.has_imu` True (without an IMU they are 0.0 and `has_imu` is False; nothing else changes, and a world with no IMU type is byte-identical to before: `aw_imu3` in the C API, API version 11).

- **Acceleration** is the change of the *true* velocity over the last control step divided by the step time: the kinematic acceleration, **no gravity** (a hovering drone reads 0, not 9.81). Frame: the heading frame, x forward along the drone's heading, y left, z up.
- **Turn rates** follow the right-hand rule in that frame and are the change over the last control step divided by the step time: `yaw_rate` is the change of the heading (positive = turning left), `roll_rate` and `pitch_rate` are the change of the lean of the thrust vector (roll positive = leaning right, pitch positive = leaning forward). Model 3 has no full attitude, so roll and pitch come from the thrust vector; a turn-command drone has none, so those two read 0.
- All six read 0 at step 0 (no time has passed). `imu_accel_noise` / `imu_gyro_noise` add keyed Gaussian noise (none in cheat mode); the noise never feeds into the next reading or any other sensor, and the flight is the same with or without an IMU. Models 1 and 2 refuse the keys.
- `AeroEnv` appends the six numbers to the observation (group `"imu"`, last) when the drone type has an IMU; see [section 12](#12-training-environment-p3a).

**Seeds.** Draws are keyed as on model 2, and the new height draws have their own streams, so adding model-3 sensors does not shift the draws of the existing ones.

#### Holding height and old controllers

The 2D API is unchanged. A controller written for models 1 and 2 runs on model 3 as it is:

- It sees `x`, `y`, `vx`, `vy` as before. The new fields (`z`, `vz`, `altitude`, `dz`, `dvz`) are there too, and ignored by old code.
- `Command.velocity(vx, vy)` means `vz = 0`; `Command.turn(speed, rate)` means `climb = 0`; `Command.hold()` is velocity `(0, 0, 0)`.

**`vz = 0` holds the climb rate, not the height.** The drone stops climbing, but any height it already has drifts (a vertical gust, drag, a sudden turn that costs thrust). An old controller therefore keeps roughly its height, not exactly. For true height-hold, close the loop on the barometer, as `examples/crossing_3d.py` does:

```python
from aeroweave import Command

class HoldHeight:                       # hovers at one height; use your own vx, vy
    height = 10.0                       # m, the height to keep
    def step(self, obs):
        measured = obs.altitude if obs.has_altitude else obs.z
        vz = max(-2.0, min(3.0, 1.5 * (self.height - measured)))
        return Command.velocity(0.0, 0.0, vz)
```

A drone with no `z` in its start position starts at `start_altitude` already flying. A drone started at `z = 0` starts on the ground and lifts off when you command a positive `vz`.

**Models 1 and 2 and the 3D calls.** The engine has `*3` functions (`aw_step3`, `aw_truth3`, `aw_observations3`, ...) next to the old ones, with their own structs (`aw_command3`, `aw_state3`, `aw_obs3`, `aw_neighbour3`, `aw_range3`; see `core/include/aeroweave.h`). The old structs did not change, so the pinned hashes did not. The `*3` functions work on every model: on 1 and 2 they report `z = vz = tilt = thrust = altitude = 0` and ignore the vertical command. Python uses the `*3` calls on model 3 and the old ones on 1 and 2, and hides the difference: you use `State.z`, `Obs.z` and so on. `State` also has `tilt` (rad from vertical) and `thrust` (`|thrust| / (thrust_ratio × weight)`, 0..1).

**Ready scenarios** (`scenarios/3d/`; model 3, except the last):

| File | What is in it |
|---|---|
| `crossing-3d.json` | The v1 crossing, 20 drones, in 4 altitude layers 3 m apart (ceiling 20 m) |
| `wall-hop.json` | One drone, a low wall (`z1` = 4 m) between start and goal, ceiling 20 m |
| `tower-field.json` | Tall towers, a floating slab (`z0` = 6, `z1` = 8) to fly under, and a low block to fly over |
| `rotor-lab.json` | Model 4: two palm-size drones, a racing quad and a camera drone, each with its own weight, motors and battery |

Examples: [`examples/crossing_3d.py`](#9-example-controllers) (naive vs ORCA, flat world vs 4 layers) and `examples/climb_over.py` (go round a wall vs climb over it). `build.ps1 -Bench` and [`scale.md`](scale.md) have the model-3 speed.

### Model 4: rotors, weight and air

Put `"model": 4` in a scenario (API 12, engine 0.4.0; the full specification is docs/model4.md). A drone is then a rigid body on 4, 6 or 8 spinning rotors with a built-in flight controller. Every controller that flies model 3 with velocity commands flies model 4 unchanged. Turn drones are refused. Try `scenarios/3d/rotor-lab.json`: four real drones with their own numbers.

What is new compared with model 3:

- Mass, inertia and motor strength matter. Top speed follows from thrust, tilt and drag.
- **Downwash:** a drone pushes down whoever flies below it. **Ground effect:** more lift close to the ground or a roof.
- **Wind** grows with height, and turbulence is one field shared by all drones: two drones side by side feel nearly the same gust.
- **Contact:** a drone bounces, slides, tips over and lies still. Only a hit faster than `crash_speed` is a crash. A lost drone falls as a wreck; it no longer touches other drones.
- **A battery with a voltage** that drops under load and as it empties, and takes top rotor speed with it.
- **A dead or chipped rotor** makes it spin, as a real quadcopter does.
- Its maths functions are its own, so a run gives the same bytes on Windows, Linux and in WebAssembly.

`z` is the height of the drone's centre, so a landed drone shows its `skid_height`, not 0.

**Drone type keys** (besides `mass`, `max_speed`, `max_accel`, `max_tilt`, `max_climb`, `max_descent`, `crash_speed`, `response_time`, `motor_tau_up`, `motor_tau_down` and `radius`, which mean what they do on model 3; `radius` defaults to the arm plus the rotor radius). The defaults are a camera quad of about 1 kg.

| Key | Default | Meaning |
|---|---|---|
| `rotors` | 4, arm 0.17, radius 0.1016 | `count` (4, 6, 8), `arm` (m, centre to hub, or `[x, y]` for 4 rotors), `radius` (m) |
| `inertia` | [0.007, 0.007, 0.012] | kg m² about nose, side and up |
| `thrust_coeff`, `torque_coeff` | 5.3e-6, 7.0e-8 | Thrust (N) and torque (N m) per (rad/s)² |
| `rotor_inertia` | 3.0e-5 | kg m² |
| `max_rotor_speed`, `min_rotor_speed` | 1100, 100 | rad/s |
| `zero_thrust_pitch` | 0.022 | m per rad: thrust lost when climbing |
| `rotor_drag`, `translational_lift` | 6.0e-5, 0.002 | In-plane drag and extra lift in forward flight |
| `drag_area` | [0.01, 0.01, 0.03] | Drag coefficient times area, m², per body axis |
| `skid_height` | 0.08 | m from the rotor plane down to the feet |
| `yaw` | "travel" | Faces where it flies, or "hold" |
| `k_rate`, `k_att`, `kv` | from the motors | Controller gains |
| `battery` | none | `capacity_wh` (needed), `cells` 4, `resistance` 0 (ohm), `idle_power` 0 (W), `efficiency` 1. Without it the drone never tires |

Model 3's `drag`, `thrust_ratio`, `tilt_tau`, `hover_drain` and `speed_drain` are refused.

**Scenario keys:** `substeps` (4, from 1 to 20 per 1/200 s), `air_density` (1.225), `wind.roughness` (0.1 m; 0 = the same wind at every height; `steady` is the wind at 10 m), `wind.gust_length` (20 m), `wind.waves` (an explicit list instead of random turbulence).

**Direct commands** for controllers that want more than a velocity: `Command.attitude(roll, pitch, yaw_rate, thrust)`, `Command.rates(p, q, r, thrust)` and `Command.motors(m0, m1, m2, m3)` (4 rotors only). Thrust and levels go from 0 to 1. Positive pitch is nose down, so the drone flies forward.

**Faults** only model 4 has: `rotor_failure` and `rotor_damage` (`strength` 0 to 1 is what is left, default 0.5). The rotor number goes in `beam`; rotor 0 is the first one counter-clockwise from the nose. `World.truth4()` gives attitude, body rates, rotor speeds, voltage, power and the downwash a drone feels. The override `no_downwash` asks "what if" about it.

**The flight controller sees the true state**, on every model. Sensor noise reaches your controller only. It cancels disturbances quickly, and noise would make that harder on a real drone.

#### How model 4 was checked

- Free fall, hover, spinning without outside forces and halved time steps against textbook values.
- A second version, written in plain Python from the specification alone, flies 16 test flights (faults, landings, crashes and turbulence among them) and ends within 0.001 mm of the engine.
- Recorded flights of a racing quad (NeuroBEM, their own 13 test segments, not used for fitting): force error 0.613 N against 0.805 N for model 3's law, both fitted on the other flights. With published numbers instead of fitted ones it only ties model 3 (0.804 N). The racing drone in `rotor-lab.json` flies with the published numbers, so 0.804 N is the one that applies to it. The authors of the data report, on the same segments, 1.49 N for a simple rotor law, 0.98 N for their blade model, 0.61 N for a polynomial fit and 0.34 N with a neural network.
- Recorded flights of a 45 g drone (the nano-drone benchmark, 3 test flights): force error 0.0092 N against 0.0096 N for model 3's law, close to a tie. Half a second ahead, the place is 0.11 m off with either law when the recorded turning is used, and 0.71 m off when model 4's own torques turn the drone. Staying put as a guess is 0.68 m off.

#### Where model 4 is known to be wrong

- **Turning forces at speed.** On the recorded flights its torque is almost 4 times worse than predicting none: a turning force that grows with speed is missing.
- **Downwash is too strong.** 62 cm below a small drone, the lower one keeps 70 % of its lift here; measured, 95 to 98 %. Meetings one above the other are harsher than in reality.
- The Phantom preset can't hold 12.8 m/s into an 8 m/s wind: its tilt limit is too small. It stays about 30 % short of the speed it was told.
- Many preset numbers are guesses, above all inertia, drag area and gains. The palm-size and racing drones have the most measured ones.
- Left out: airflow round buildings, bending blades, stall, sinking into one's own downwash, vibration, fixed wings.

### World files and importing a world (models 3 and 4)

A scenario can fly in a world that lives in its own file instead of inline obstacles:

```json
"world": { "file": "worlds/hollow-building.json", "ceiling": 13 }
```

The file is looked up as given (absolute, or from the working folder), then from the repository root. `width`, `height` and `ceiling` you write in the scenario's `world` win; what you leave out comes from the file's `size`. The file's `collision.prisms` come first in the obstacle list, then the scenario's own `obstacles`. Inline `world: {width, height}` + `obstacles` works as always and runs are byte-identical to before.

A world file (`worlds/<name>.json`, `"format": 1`):

| Key | Content |
|---|---|
| `size` | `{width, height, ceiling}` (width and height required) |
| `collision.prisms` | Obstacles in the scenario's own shapes (rect / polygon, `z0`, `z1`) |
| `collision.voxels` | `{origin: [x, y, z], cell, nx, ny, nz, bits}`: an occupancy grid, solid cells collide and block range beams. `bits` is base64, bit n = `(ix*ny + iy)*nz + iz`, least significant bit first, 1 = solid (`engine.pack_voxels`). Voxels need `"model": 3` or `4` |
| `visual.meshes` | `[{name, vertices: [x,y,z,...], indices: [a,b,c,...]}]`: triangles for the viewer only, in world metres, z up. The engine never reads it |
| any `_key`, `note`, `tags` | Comments |

`worldfile.resolve_scenario()` applies the file; `CEngine.create()` does that and attaches the voxels, so every path that creates a world (runs, experiments, searches, replays) works. A resolved scenario carries `world._resolved` and `world._sha256` (the file's hash), so the scenario hash in `meta.json` also covers the world. The run folder gets a `world.json` copy for the viewer.

**Importing** (`tools/import_world.py`, standard library only):

```powershell
python tools/import_world.py building.obj -o worlds/building.json --cell 0.5 --scenario scenarios/3d/building.json --start 3 11 --goal 37 8
python tools/import_world.py plan.png -o worlds/plan.json --pixel-size 0.25 --wall-height 3
```

| Input | Notes |
|---|---|
| STL (binary, ASCII), OBJ | Triangle surface. OBJ and glTF are taken as Y-up unless you say `--up z` |
| glTF / GLB | Triangle lists, node transforms, embedded/external/data-URI buffers. Not read (later): Draco and other required extensions, sparse accessors, quantised positions |
| PNG floor plan | Pixels darker than `--threshold` are wall, `--pixel-size` m each, pulled up to `--wall-height`. Only PNG (BMP/JPEG: later) |
| ASCII DXF | `LINE`, `LWPOLYLINE`, `POLYLINE` become walls `--wall-thickness` wide; `--unit 0.001` for millimetres. Arcs, circles, blocks, binary DXF: later |
| IFC | Only if IfcOpenShell is installed (then untested here); otherwise a message says so. Export OBJ/glTF from your CAD tool instead |

Placing: `--rotate`, `--scale` or `--fit --size W H [C]`, `--ground min|zero|<height>`, `--margin`. A mesh is voxelized at `--cell` metres (a cell is solid where a triangle passes through it; a surface on a cell boundary belongs to the upper cell). `--fill` also makes enclosed space solid (a closed solid, not a hollow room). The tool prints the grid size and memory, and refuses a grid over `--max-cells` (default 40 million) before building it.

`--scenario` writes a flyable scenario: drones start at one end of the largest open area (or at `--start`), waypoints follow a route planned on a top-down map with `--clearance` metres round every wall, at `--altitude`. Give both `--start X Y` and `--goal X Y` to choose the route (they snap to the nearest open place). Tiny proof inputs: `worlds/src/make_samples.py`; proof flight: `python examples/import_proof.py`.

### Wind

`"steady": [wx, wy]` is the velocity of the air in m/s. It is the direction the wind blows **towards**, not where it comes from. `[3, 0]` pushes towards +x.

- `zones` add their `wind` to the steady wind inside their shape.
- `gust_strength` (0) is the standard deviation of random gusts per axis. `gust_time` (4 s) says how slowly they change. Each drone has its own gusts.
- A **turn drone** gets the whole wind: ground velocity = its own velocity + wind.
- A **velocity drone** on model 2 holds its commanded ground velocity against the wind. The command is a ground-velocity setpoint. The inner loop works out the acceleration that reaches it and cancels the drag through the air (`air = v - wind`), limited by `max_accel` (thrust). Then the airspeed is capped at `max_speed`. So:
  - light wind is rejected almost fully;
  - wind with `|wind| × drag > max_accel`, or more wind than `max_speed`, pushes the drone off course (a wind of 1.5 × `max_speed` carries a hovering drone downwind);
  - a hover in wind has an airspeed, so it drains the battery.
- On **model 1** a velocity drone feels wind through `drag` only. Flying at a steady speed with the defaults, it is off by about `drag × response_time × wind`, so 2% of the wind. Wind also eats into `max_accel`.

## 4. Running

```python
from aeroweave import run
from my_controller import MyController

result = run("my_scenario.json", MyController, seed=1,
             record_obs=True, record_ranges=True, record_notes=True)
print(result.verdict, result.metrics["failed_rules"])
for drone_id, drone in result.drones.items():
    print(drone_id, drone.state, drone.lost_cause, drone.hit,
          f"{drone.waypoints_done}/{drone.waypoints_total}")
for failure in result.failures:
    print(failure["primary"], "-", failure["summary"])
print(result.path)
```

### `run(scenario, controller, seed=0, ...)`

`scenario` is a file path or a dict. All arguments below are given by name.

| Argument | Default | Meaning |
|---|---|---|
| `engine` | C++ engine | `ToyEngine()` is a simple Python one (section 10) |
| `cheat` | False | No sensor noise |
| `runs_dir` | `"runs"` | Where run folders go, relative to the current folder |
| `name` | date and names | Run folder name |
| `record` | True | False writes nothing. `result.path` is `None` |
| `record_obs` | False | Add observed position, velocity and heading to the frames |
| `record_ranges` | False | Add range readings to the frames |
| `record_notes` | False | Add controller notes to the frames |
| `record_every` | 1 | Write every Nth frame (first and last always). Metrics still use every step |
| `hooks` | `()` | Section 5 |
| `compute_budget_ms` | None | Time limit for one controller step (all drones together) |
| `budget_mode` | `"log"` | `"log"` counts overruns. `"skip"` also drops that step's commands |
| `blackbox_seconds` | 5.0 | History kept per drone |
| `explain_window` | 3.0 | How far back a failure explanation looks (s) |
| `blackbox_max_files` | 10 | Black-box files per run |
| `counterfactual` | False | Replay failures to measure [intervention effects](#intervention-effects-replays). Controllers need [`get_state`/`set_state`](#state-for-replays-optional) or must be deep-copyable; hooks must be deep-copyable |
| `checkpoint_every`, `checkpoint_keep` | 1.0, 10 | Time between checkpoints (s), and how many are kept for the main replays (more are kept if a horizon needs them) |
| `cf_lookback` | 3.0 | The main replay starts at least this long before its failure (s) |
| `cf_max_failures` | 5 | Only the first this many failures are replayed |
| `cf_replicas` | 30 | Jittered replays per failure and condition |
| `cf_horizons` | `(1.0, 3.0, 6.0)` | Lookbacks the effects are also measured from. `()` for none |
| `timeout_s` | None | Wall-clock limit of the flight (below) |

In frames, the observations, ranges and notes in line N+1 belong to the state in line N.

**`timeout_s`** limits the flight loop only: controller and hook resets and steps. Making the controller, hook `metrics()`, explanations and replays are not limited. A flight over the limit ends with verdict `"error"`, `result.error` `"timeout after N s"`, `end_reason` `"timeout"` and `"reproducible": false`. It works on the main thread only. It cannot break out of a C call (a long `time.sleep`, native code): the run ends when that call returns.

### Timing contract

One control step, with `control_hz` = 50 (4 physics ticks of 5 ms):

1. The observations describe the state at the start of the step, N. Their noise was drawn when they were sensed.
2. Hooks `before_step`, then your controller. Simulated time stands still: thinking costs nothing (only `compute_budget_ms` with `"skip"` makes it matter).
3. The engine takes the commands and messages. Faults due now start. Who is in radio range, and which copies are lost, is decided from true positions at this moment.
4. The engine runs the physics ticks. Each command is held for all of them (until a later command replaces it). Walls, collisions and waypoints are checked every tick. A message arrives on the first tick at or after its delivery time, so the earliest it can be read is the next step.
5. The engine senses the new state. Frame N+1 records the new true state, the commands used, and the observations, ranges and notes **read at N**.
6. Hooks `after_step`, then `on_lost` for drones that just went out.

`min_separation` is the engine's closest approach over every physics tick. With an engine that does not measure it (the toy engine) it only looks at true states once per control step, so a closer pass between two steps is not seen; the other metrics always look once per step. Collisions are caught on every tick. Over a ground link, commands and observations are also lost or delayed.

### Reproducibility contract

- **Same engine binary, same platform**, same scenario, controller, arguments and seed: the same run, byte for byte in `frames.jsonl`. Not repeatable: the wall-clock metrics (`controller_ms_mean`, `controller_ms_max`, `wall_time_s`, `realtime_factor`), the start time, and anything decided by the clock.
- **Across platforms, compilers or engine builds: not promised for models 1 to 3** (model 4 is checked to be the same on Windows, Linux and in WebAssembly, see [model 4](#model-4-rotors-weight-and-air)). CI builds on Windows, where the pinned hashes are recorded and must match, and on Linux, where a mismatch is only reported ([Tests and CI](#11-tests-and-ci)).
- **Model 1** reproduces engine 0.1 runs byte for byte. `meta.json` records the `model`.
- **The engine version** changes when a model is added or changes (0.4.0: model 4 was added, models 1 to 3 give the same bytes as in 0.3.0). `meta.json` records `engine` (`version`, `api_version`, `build_info`), the git commit and the Python version. Compare results only within one version.
- **`meta.json` `"reproducible"`** is `false` when `budget_mode` is `"skip"` or the run timeout fired. `true` does not certify your controller: it must use [`info["rng"]`](#random-numbers-use-inforng) and keep no unseeded randomness or clock reads in its decisions.
- `scenario.json` is the scenario the run used, and `scenario_sha256` in `meta.json` its hash (canonical JSON: sorted keys, no spaces).

### `RunResult`

| Field | Meaning |
|---|---|
| `path` | Run folder, or `None` |
| `metrics` | Dict, below |
| `verdict` | `"pass"`, `"fail"` or `"error"` |
| `error` | The controller's error text, or `None` |
| `drones` | `{drone_id: DroneOutcome}` |
| `failures` | One explanation dict per failure: `t`, `drone`, `event`, `other`, `primary`, `factors`, `summary` |
| `normal_windows` | The same factors checked in normal flight, for comparison |
| `warnings` | Things that could not be done |

`DroneOutcome`:

| Field | Meaning |
|---|---|
| `state` | `"active"`, `"landed"` (empty battery), `"crashed"` (hit something) or `"lost"` (failed in the air) |
| `lost_at` | Time in s, or `None` |
| `lost_cause` | `"crash"`, `"battery"`, `"failure"` or `None` |
| `hit` | `"drone <id>"`, `"obstacle"`, `"edge"` or `None`. A drone that only touched an edge is still `"active"` |
| `waypoints_done`, `waypoints_total` | Counted by the engine from true positions |

**Verdict.** `"error"` if the controller raised. Otherwise `"fail"` if a `pass` rule is broken, else `"pass"`. With the default rules, one touch of a wall fails the run.

### Run folder

`runs/<date>_<scenario>_<controller>_s<seed>/`

| File | Content |
|---|---|
| `meta.json` | `scenario`, `scenario_sha256`, `reproducible`, `model`, seed, controller, cheat, engine, git commit, Python version, start time, `record_every`. Runs of models 3 and 4 also have `"dims": 3` (models 1 and 2 leave the key out) |
| `scenario.json` | The scenario the run used (with a `world.file` applied, see [world files](#world-files-and-importing-a-world-models-3-and-4)) |
| `world.json` | Only if the scenario has a `world.file`: a copy of the world file, for the viewer |
| `frames.jsonl` | One line per step: `t`, `truth` rows `[id, status, x, y, vx, vy, heading]` (+ battery if any type has one), `cmd` rows `[id, kind, a, b]`, optional `obs`, `ranges` (-1 = dead beam), `notes`. Status: 0 active, 1 crashed, 2 landed. Kind: 0 none, 1 velocity, 2 turn. [`dims: 3` rows](#frames-of-a-3d-run) differ |
| `events.jsonl` | `collision`, `drone_lost`, `goal_reached`, `fault`, `fault_end`, `end`, `budget_overrun`, `controller_error` |
| `metrics.json` | The metrics |
| `drones.json` | `result.drones` as JSON |
| `explanations.json` | Failures and their factors |
| `blackbox/` | Present if something failed: detailed data around it |

#### Frames of a 3D run

A run on model 3 or 4 has `"dims": 3` in `meta.json`. Its frame rows carry height, so they are wider. Models 1 and 2 still write exactly the rows above, byte for byte, and old run folders still open.

| Row | `dims` missing (models 1, 2) | `dims: 3` |
|---|---|---|
| `truth` | `[id, status, x, y, vx, vy, heading(, battery)]` | `[id, status, x, y, z, vx, vy, vz, heading, tilt(, battery)]` |
| `obs` | `[id, flags, x, y, vx, vy, heading]` | `[id, flags, x, y, z, vx, vy, vz, heading, altitude]` |

`tilt` is the angle of the thrust from vertical (rad). Battery is the 11th value of a truth row when it is recorded, as it is the 8th on 2D rows. On model 3 `cmd` rows stay `[id, kind, a, b]`: the vertical command `c` is not recorded. On model 4 they are `[id, kind, a, b, c, d]` (black box: `[kind, a, b, c, d]`), and every frame also has `body` rows `[id, qw, qx, qy, qz, wx, wy, wz, W0 .. W7]`: attitude (body to world), body rates (rad/s) and rotor speeds (rad/s, 0 for a rotor the drone does not have). `ranges` rows stay `[id, d0, d1, ...]` in the beam order given [above](#range-beams); the beams' elevations come from the scenario (`range_rows`, `range_down`, `range_up`). `scenario.json` carries obstacles' `z0` and `z1` as written. The MCAP export writes `z` into the drone positions of a 3D run.

### Metrics

| Metric | Unit | Meaning | `None` when |
|---|---|---|---|
| `verdict`, `success` | | Text, and true if `"pass"` | |
| `failed_rules` | | List of broken rules | |
| `end_reason` | | `time_limit`, `mission_done`, `no_drones`, `controller_error`, `timeout` | |
| `sim_time`, `steps` | s, count | Length of the run | |
| `waypoints_reached`, `waypoints_total` | count | | |
| `waypoint_times` | s | When each was reached | |
| `task_completion` | 0..1 | Coverage share for a coverage mission, else waypoints reached / total | No waypoints and no coverage |
| `time_to_finish` | s | `sim_time` of a finished mission | The run did not end with `mission_done` |
| `collisions` | count | Collision events. A two-drone crash counts 2. Wall touches count | |
| `drones_lost` | count | | |
| `drones_lost_by` | dict | `crash`, `battery`, `failure` | |
| `min_separation` | m | Smallest gap between two drones (centres minus radii; a 3D distance on models 3 and 4). Below 0 = they overlapped | Two drones were never compared: **always with one drone** |
| `path_length_total`, `path_length_mean` | m | Distance flown (3D distance on models 3 and 4) | |
| `path_smoothness` | rad/m | Turning per metre, at 0.5 m/s or faster. Lower is smoother | No drone flew 1 m at that speed |
| `mean_speed` | m/s | Over flying drones and steps | No step had a flying drone |
| `battery_min` | 0..1 | Lowest battery seen (1.0 without batteries) | |
| `battery_used` | batteries | Sum over drones of 1 − final battery | No drone type has a battery |
| `messages_sent` | count | Messages in commands | |
| `messages_delivered` | count | Arrivals. A broadcast can arrive many times | |
| `messages_lost` | count | Sent messages that reached nobody (including ones still under way) | |
| `aoi_mean` | s | Age of information: how old the newest radio news is | No message arrived |
| `radio` | dict | Outcomes and loss causes | Missing without messages (and on the toy engine) |
| `ground_link` | dict | `uplink_sent`, `uplink_delivery_rate`, `downlink_sent`, `downlink_delivery_rate`, `mean_obs_age` | Missing without a ground link. Rates and age can be `None` |
| `coverage` | 0..1 | Share of the area visited | Missing without `mission.coverage` |
| `coverage_time_90` | s | First time 90% was covered | Never reached (missing without coverage) |
| `faults` | dict | Fault starts by name | |
| `ground_crashes` | count | **Models 3 and 4 only.** Collision events with value 3 (ground or an obstacle top). They also count in `collisions` | Missing on models 1 and 2 |
| `max_altitude`, `mean_altitude` | m | **Models 3 and 4 only.** Highest `z`, and mean `z`, over active drones, once per control step, the start included | Missing on models 1 and 2; `None` if no drone was active |
| `failure_causes` | dict | First flagged factor → count | |
| `proven_causes` | dict | Replay results: failures per effective test, or per other verdict (key name kept from older versions) | Missing without `counterfactual`, or if replays were switched off |
| `budget_overruns` | count | | |
| `hooks` | dict | Hook results | Missing without hooks |
| `controller_ms_mean`, `controller_ms_max` | ms | Controller time per step | |
| `wall_time_s`, `realtime_factor` | s, x | Real time taken, and speed compared to real time | |
| `format` | | File format number | |

### Failure explanations

For each failure, AEROWEAVE checks which factors were present just before it. The **first flagged factor** (JSON key `primary`) is the first present one in this order:

| Cause | Meaning |
|---|---|
| `controller_error` | Your code raised |
| `drone_failure` | A `drone_failure` fault |
| `battery_empty` | Battery ran out |
| `missed_neighbour` | A dangerous drone was in sensor range but not reported |
| `gps_error` | Position wrong on average, or no fresh position for over 1 s |
| `gps_noisy` | Position scattered far more than normal |
| `neighbour_error` | A neighbour reported in the wrong place |
| `messages_lost` | Messages to it did not arrive |
| `stale_ground_info` | The ground station's data was over 1 s old |
| `command_not_followed` | It could not fly what was asked |
| `budget_overrun` | Controller too slow |
| `fault_active` | Some fault was on |
| `saw_it_coming` | It saw the other drone and still hit it |
| `static_obstacle` | It flew into an obstacle or the world edge, and none of the above applies. The details say whether it has a range finder, whether a beam saw the object, and whether the object is in the scenario (so `info` had it) |
| `unexplained` | None of these |

`wind` and `degraded_sensors` are listed as context and are never the first flagged factor. A factor shows what was going on: it is a correlation, not a cause (each explanation says `"correlational": true`). The order of the list is a choice, not a finding. To see what changes a failure, use [replays](#intervention-effects-replays).

### Intervention effects (replays)

With `counterfactual=True`, each failure (the first `cf_max_failures`) is flown again in memory from a checkpoint at least `cf_lookback` before it.

1. **Exact replay.** It must fail the same way. If not, no tests run (`baseline_reproduced: false`).
2. **Replicas.** Each condition is flown `cf_replicas` times with tiny jitter on what the controller observes. Replica n gets the same jitter in every condition, so they are paired. The baseline changes nothing. A **test** switches one source of trouble off, keeping all random draws: `perfect_neighbours`, `perfect_gps`, `perfect_velocity_heading`, `perfect_range`, `perfect_radio`, `perfect_ground_link`, `no_faults`, `no_wind`, `no_downwash` (model 4) (those that apply), and `all_perfect`, all of them at once.
3. **Effect.** `p_base` and `p_fail` are the shares of replicas in which the drone failed within 1 s of the original time. `effect` = `p_base - p_fail`, with its 95% Newcombe interval for paired proportions (`ci_low`, `ci_high`) and the exact McNemar test (`p_exact`).
4. **Effective:** `ci_low > 0` **and** `effect >= 0.5`. The names are in `proven` (the key name is kept).

| `verdict` (first that fits) | Meaning |
|---|---|
| `fragile` | `p_base` below 0.5: tiny changes avoid the failure, mostly bad luck |
| `caused_by: <tests>` | Shown as **intervention effect**: those single tests are effective |
| `combination` | Only `all_perfect` is effective |
| `inconclusive` | No test is effective and the interval of `all_perfect` includes 0 |
| `algorithm` | `all_perfect` has an interval that does not include 0, but is not effective |

An intervention effect says: in this simulator, removing that source of trouble made this failure clearly less likely. It is not proof of a cause, and several tests can be effective at once.

**Horizons.** `horizons` holds, per lookback in `cf_horizons`: `lookback`, `checkpoint_t`, `p_base`, `tests_run` and `tests` (`name`, `effect`). It shows how effects change with how early the source is switched off. The newest checkpoint at or before the lookback is used (else the oldest). Only the horizon equal to `cf_lookback` runs every test. The others run `all_perfect` and the 2 single tests with the largest effect there, so those two lean high, and a test that matters only at another horizon is not seen. `p_base` is `null` if the exact replay from there does not reproduce the failure.

**Round-trip check.** Before the first replay, a restored controller must give the same commands again for 5 steps. If not (or it cannot be copied), replays are off and a warning says why. Replays are most of the cost of a run. Not on the toy engine.

### Large fleets: radio outcome detail

By default the engine records one radio outcome per receiver, out-of-range ones included, which grows with the square of the fleet size. If you drive a world yourself, you can record less. The flight is the same at every level.

| `world.set_outcome_detail(level)` | Recorded |
|---|---|
| `"all"` (default) | Everything |
| `"no_out_of_range"` | Drone-to-drone out-of-range outcomes are only counted: `world.out_of_range_counts()`, one cumulative number per drone. Ground-link outcomes are all listed |
| `"off"` | No outcomes and no counts |

`metrics.LinkOutcomes(level)` gives the same delivery rates at `"no_out_of_range"` if you hand it the counts with `set_unlisted()`; at `"off"` its radio metrics are `None`. `run()` has no argument for this, so a normal run records everything. The level is part of a snapshot. Timings: [`scale.md`](scale.md).

## 5. Faults and hooks

### Faults in a scenario

For a fault at a known time, put it in the scenario. You need no code.

```json
{"at": 12.0, "drone": 0, "fault": "gps_dropout", "duration": 5.0}
```

| Key | Meaning |
|---|---|
| `fault` | Name from the table below |
| `drone` | A drone id, `"all"`, or `"any"` (one random flying drone) |
| `at` | Start time in s. Use this **or** `chance_per_s` |
| `chance_per_s` | Random starts, per target drone. `"any"` then means `"all"` |
| `duration` | s. Without it, until the end |
| `strength` | See below |
| `beam` | Beam number, for `range_dead_beam` and `range_burst` |

| Fault | Effect | `strength` (default) |
|---|---|---|
| `gps_dropout` | No new position readings | not used |
| `gps_noise` | `position_noise` times strength | 3 |
| `compass_drift` | Heading error grows by strength rad/s. The error stays afterwards | 0.05 (may be negative) |
| `range_dead_beam` | One beam reads `None` | not used |
| `radio_loss` | Extra loss, 0..1, for messages sent or received (ground link too) | 1 |
| `radio_delay` | Extra delay in s (ground link too) | 1 |
| `ground_link_loss` | Ground link to this drone is down | not used |
| `motor_weak` | Max speed and acceleration times strength, 0..1 | 0.5 |
| `drone_failure` | The drone is lost for good | not used |
| `battery_drain` | Drain times strength. Needs a battery | 5 |
| `gps_jump` | The position reading is off by `strength` m, in a direction drawn once when the fault starts. The valid flag **stays set**, so the controller cannot tell (multipath) | 3 |
| `range_burst` | Beams `beam-1`, `beam` and `beam+1` (wrapping) read `strength` × the true distance, all at once: a ghost obstacle | 0.3 (0..1) |
| `baro_drift` | **Model 3 only.** The barometer error grows by `strength` m/s | 0.5 |

`gps_jump` and `range_burst` work in models 1 and 2 as well as 3 (`baro_drift` needs model 3). On model 3, `motor_weak` scales the thrust ratio (a drone below 1.0 cannot hold altitude) and `drone_failure` makes the drone fall and crash, see [model 3](#model-3-flying-in-3d). In cheat mode `range_burst` still applies (a dead beam wins over it) and `gps_jump` does not (like `gps_noise`).

The same fault twice on one drone does not add up. The one that ends last counts. Faults on drones that are out of play are skipped.

### One fault from Python: `InjectAt`

`InjectAt(t, kind, drone_id, duration=0.0, strength=None, beam=0)` starts a fault once, at the first step at or after `t`.

```python
from aeroweave import InjectAt, run
from my_controller import MyController

result = run("scenarios/swarm-crossing.json", MyController, seed=1,
             hooks=[InjectAt(5.0, "gps_dropout", 0, duration=2.0)])
print(result.metrics["faults"])
```

### Writing a hook

A hook is any object with some of these methods:

| Method | Called |
|---|---|
| `reset(info)` | Once before the first step. `info` as for a fleet controller, without `rng` |
| `before_step(t, view)` | Before each step. `view.time()`, `view.truth()`, `view.inject(...)` |
| `after_step(t, truth, events)` | After each step, with true states and new events. May return a dict |
| `metrics()` | Once at the end. Returns a dict |

Returned values go to `result.metrics["hooks"][name]`. The name is the hook's `name` attribute, else its class name. A later value of a key replaces an earlier one.

**The trap:** `view.inject(...)` injects **now, every call**. If you call it in every step while `t` is between 5 and 7 with `duration=2.0`, the fault restarts each time and ends near 9 s, not 7 s. Inject once and remember that you did, or use `InjectAt`.

This hook fails a drone when it passes the middle of the world, once:

```python
from aeroweave import DRONE_ACTIVE, run
from my_controller import MyController


class FailAtMiddle:
    def reset(self, info):
        self.middle = info["scenario"]["world"]["width"] / 2
        self.failed_at = None

    def before_step(self, t, view):
        if self.failed_at is not None:
            return                                   # only once
        for s in view.truth():
            if s.drone_id == 0 and s.status == DRONE_ACTIVE and s.x > self.middle:
                view.inject("drone_failure", 0)
                self.failed_at = t

    def metrics(self):
        return {"failed_at": self.failed_at}


result = run("scenarios/swarm-crossing.json", MyController, seed=1,
             hooks=[FailAtMiddle()])
print(result.metrics["hooks"]["FailAtMiddle"], result.drones[0])
```

Hooks work with `run()` only. Experiment and search files cannot name them, so use scenario `faults` there.

## 6. Experiments

An experiment runs every scenario x variant x controller x seed, in parallel. Every controller gets the same seeds (common random numbers, [what that pairs](#common-random-numbers-what-the-same-seed-pairs)).

Save as `my_experiment.json` (it uses `my_controller.py` and `my_scenario.json` from above):

```json
{
  "format": 1,
  "name": "my-experiment",
  "scenarios": ["my_scenario.json", "scenarios/swarm-crossing.json"],
  "variants": [
    {"name": "base"},
    {"name": "windy", "patch": {"wind": {"steady": [4, 0]}}}
  ],
  "controllers": [
    {"name": "mine", "file": "my_controller.py", "class": "MyController", "args": {"gain": 0.8}},
    {"name": "orca", "file": "examples/orca.py", "class": "Orca"}
  ],
  "seeds": {"start": 1, "count": 5},
  "record": "failures",
  "record_every": 5,
  "counterfactual": false,
  "rules": [
    {"metric": "success", "stat": "rate", "op": ">=", "value": 0.95},
    {"metric": "min_separation", "stat": "min", "op": ">=", "value": 0.0}
  ]
}
```

```powershell
python run_experiment.py my_experiment.json
```

After `pip install -e .` these do the same:

```powershell
python -m aeroweave.experiment my_experiment.json
```

```powershell
aeroweave-experiment my_experiment.json
```

Options: `--workers N` (default: CPUs − 1), `--record none|failures|all`, `--out DIR` (must be empty or new).

Exit code: 0 = done, 1 = a rule failed or a run had an error, 2 = could not run. This sample is meant to try the tool, so expect failed rules and exit code 1: with 5 seeds its success rule cannot pass at all (it needs at least 73).

### Definition keys

Unknown keys are refused.

| Key | Default | Meaning |
|---|---|---|
| `format` | required | `1` |
| `name` | required | Letters, digits, spaces, `.`, `_`, `-` |
| `scenarios` | required | List of files, or `{"benchmark": "scenarios/benchmark/bench-1.json"}`. Scenario `name`s must differ |
| `variants` | `[{"name": "base"}]` | `name` and `patch` |
| `controllers` | required | `name`, `file`, `class`, `args` (keyword arguments for the class) |
| `seeds` | required (a benchmark has its own) | `[1, 2, 3]` or `{"start": 1, "count": 30}` |
| `cheat` | false | |
| `record` | `"failures"` | `"none"`, `"failures"` (runs that did not pass, plus the first seed of each group), `"all"` |
| `record_every` | 1 | Save every Nth frame |
| `blackbox_files` | 2 | Black-box files per recorded run |
| `compute_budget_ms` | null | |
| `budget_mode` | `"log"` | or `"skip"` |
| `counterfactual` | false | Replay failures. Much slower |
| `cf_replicas`, `cf_horizons` | `run()`'s: 30, `[1.0, 3.0, 6.0]` | Passed to `run()` when given. `cf_horizons` here is a non-empty list of different numbers |
| `run_timeout_s` | 600 | `timeout_s` of every run, `null` = none. A timed-out run is an error and the experiment goes on. The report warns that it may not repeat |
| `purpose` | `"exploratory"` | or `"confirmatory"`. In the report header |
| `primary` | | List of metric names. Required for `"confirmatory"`, not allowed otherwise |
| `sensitivity` | false | `true` (all four presets) or a list of preset names. [Sensitivity mode](#sensitivity-mode) |
| `rules` | `[]` | `metric`, `stat`, `op`, `value`, optional `bound`, `note` |

- **Paths** are looked up from the repository root, then from the definition's folder.
- A **patch** is a JSON merge patch on the scenario: objects merge key by key, `null` removes a key, **lists are replaced whole**. The variant `"base"` cannot have a patch.
- **Rules** are checked per group (scenario, variant, controller). `stat`: `mean`, `min`, `max`, `rate`, `ci_low`, `ci_high`. `op`: `>=`, `<=`, `>`, `<`, `==`, `!=`. A rule on a metric with no values fails (for example `min_separation` with one drone).

### Benchmark tiers

`scenarios/benchmark/bench-1.json` is a frozen set: scenario hashes are pinned and it has `"model": 1`. Its files are split into `"tiers"`: **open-air** (b01 to b05, b09 to b11) and **obstacles** (b06-corridor, b07-slalom, b08-maze-range). A benchmark with tiers must put every file in exactly one. The report summary, `summary.json` (`tiers`) and `thoroughness.json` (`tiers`) give results per tier. The top-level groups and thoroughness are unchanged. Read the tiers apart: a controller with no obstacle avoidance would otherwise look average while failing every obstacle scenario.

### Sensitivity mode

The sensor and radio settings in a scenario are hand-picked. `"sensitivity"` checks whether a conclusion hangs on them. The experiment runs once per **preset**, on the **same seeds**. A preset is applied after the variant patch (`aeroweave.presets.apply_preset(scenario, name)`).

| Preset | Change |
|---|---|
| `default` | Nothing |
| `mild` | The keys below × 0.5 |
| `harsh` | The keys below × 2. A probability goes up to 0.95 at most (one already above stays) |
| `correlated` | `default` plus random faults on every drone: `gps_jump` (`chance_per_s` 0.01, 2 s, 3 m) and, for drones with a range finder, `range_burst` (0.01 in all, 1 s, strength 0.3, beam drawn at random from the fault's key) |

Keys scaled by `mild` and `harsh` (`*` = a probability):

- `drone_types.<type>.sensors`: `position_noise`, `velocity_noise`, `heading_noise`, `neighbour_noise`, `neighbour_miss`*, `position_drift`, `velocity_bias`, `heading_drift`
- `drone_types.<type>.sensors.range`: `noise`, `p_short`*, `p_max`*, `p_rand`*
- `drone_types.<type>.radio.loss`*, `ground.loss`*
- `wind.gust_strength`

A key you left out whose engine default is not 0 (`position_noise` 0.5, `velocity_noise` 0.1, `heading_noise` 0.02, `neighbour_noise` 0.3 with a neighbour sensor, range `noise` 0.05 with a range finder) is scaled from that default and written in. Not scaled: ranges, delays, rates, `position_drift_time`, `radio_zones[].loss`, wind zones, steady wind and the strengths of your own faults. The `correlated` faults are added to yours. On model 1 that also moves your own random faults, because model 1 draws them in sequence.

Output: `runs/experiments/<name>/<preset>/` holds one normal experiment per preset. The top folder has `summary.json` (the `default` preset's summary plus a `"sensitivity"` block with `presets`, `per_preset`, `survives`, `changes`, `newly_clear`, `metrics`) and `report.md`.

The **conclusion** is each rule's pass or fail, plus the direction of each paired comparison on the conclusion metrics (`primary` if you list it, else the rules' metrics and `success`) when its interval excludes 0. It **survives** when it is the same under every preset. The report has a "Does the conclusion survive?" table (rows rules and comparisons, columns presets) and one line: "Conclusion holds under all presets", or "Conclusion changes under: harsh (rule X fails), ...". A comparison that goes from unclear to clear is listed (`newly_clear`) but not counted as a change. Other metrics are shown as exploratory. `success` has no paired test, so its comparison is a paired t-interval on 0 and 1 per seed. The exit code counts rule failures and errors of all presets. A changed conclusion alone does not set it.

### Rules judge interval bounds

A rule on a `mean` or a `rate` with `>=` or `>` compares the **lower** end of the 95% interval; with `<=` or `<` the **upper** end. So "success rate >= 0.95" means "we can show it is at least 0.95", not "we saw 0.95". For a mean of a skewed metric the bootstrap interval is used. With one value there is no interval and the rule fails.

`"bound": "point"` compares the value itself, as older versions did (`"bound": "interval"` is the default). `==`, `!=` and the stats `min`, `max`, `ci_low`, `ci_high` always compare the value itself. Old experiment files load, but their verdicts may differ.

**Seed planner.** A rate rule that would fail even if no run went wrong is marked "cannot pass with N seeds; needs ≥ M". To plan ahead:

```python
from aeroweave.stats import seeds_needed

print(seeds_needed(0.95))                       # 73: no failure allowed
print(seeds_needed(0.90, assumed_rate=0.97))    # if 97% of runs succeed
```

`seeds_needed(target_lower, assumed_rate=1.0, conf=0.95)` is the fewest seeds whose Wilson lower bound reaches the target, or `None` if no number does.

### Statistics in the report

| What | How |
|---|---|
| Means | Student's t interval. `time_to_finish`, `min_separation`, `path_length_total`, `path_length_mean`, and any metric with sample skewness > 1, also get a percentile bootstrap interval (2000 resamples, same result every time). `ci_method` says which one rules use |
| Rates | Wilson interval |
| Paired differences | Same seeds. Mean difference with its t interval, paired t-test `p`, Wilcoxon signed-rank `p_wilcoxon` (not corrected; exact up to 25 non-zero differences), `r` the seed-wise correlation. Rates get no paired test |
| Many comparisons | Exploratory: Holm (`p_holm`) and Benjamini-Hochberg (`q_bh`) over all paired comparisons; "significant" goes by Holm. Confirmatory: Holm over the `primary` metrics only, Benjamini-Hochberg over the rest, which are marked exploratory |
| Rules | Each gets a one-sided `p` and `p_holm`. Pass/fail still uses the uncorrected interval; a pass also survives the correction if `p_holm` is at most 0.025 |

Wall-clock metrics are in no correction. A metric with the same value in every run gets an interval of zero width, which says nothing about rare other values.

### Common random numbers: what the same seed pairs

Every drone has its own random stream for each kind of noise. On model 2 the draws that used to depend on the flight are keyed instead: each is a hash of the seed and of what it is for, so it does not depend on what happened before.

- **Paired** (same drone, same control step, same draws, whatever the controller does): position, velocity and heading noise, the slow GPS and compass errors, velocity bias, gusts, range-finder draws, and the draws that start random faults. The reading still depends on where the drone is. **Model 2 also pairs** these keyed draws:

| Draw | Key |
|---|---|
| Neighbour miss and noise | observer id, other id, step |
| Radio loss | sender id, receiver id, step, which of the sender's messages in that step |
| Ground link loss | drone id, up or down, step |
| Random-fault chance (`chance_per_s`) | fault entry, drone id, step |
| `"any"` pick | fault entry, step. Picks among all drones in id order, then takes the next active one |
| Direction of a `gps_jump` | fault entry (or injection), drone id, start step |

  Keys use drone **ids**, so adding a drone shifts nothing for the others. Two controllers on the same seed see the same noise for the same pair at the same step.
- **Not paired on model 1:** neighbour misses and noise (one set of draws per drone in range), radio loss (one draw per message and receiver in range), the ground link, and which drone an `"any"` fault picks. Model 1 keeps this because it must stay byte-identical.
- **Never paired:** who is in range, and which messages exist. That is the controller's doing.

So even on model 2 two controllers soon fly different paths and meet partly different luck. The report shows `r` per comparison; below 0.3 it says "pairing weak; trajectories diverge".

### From Python

The guard is required on Windows, because worker processes import your file again.

```python
from aeroweave.experiment import run_experiment

if __name__ == "__main__":
    folder, summary = run_experiment("my_experiment.json", workers=2)
    for group in summary["groups"]:
        print(group["scenario"], group["variant"], group["controller"],
              group["metrics"]["success"]["rate"])
    print(folder / "report.md")
```

### Output

`runs/experiments/<date>_<name>/`

| File | Content |
|---|---|
| `report.md` | Read this first: warnings, summary, pass rates, why runs failed, intervention effects, rules, paired comparisons, thoroughness |
| `summary.json` | `purpose`, `primary`; per group: mean (or rate) with 95% interval for each metric, rule results, `why`; paired comparisons between controllers |
| `results.jsonl` | One line per run: verdict, error, run folder, metrics, failures |
| `thoroughness.json` | Conditions, faults and causes covered and not covered |
| `experiment.json` | The definition with all seeds, versions (also `benchmark_model`, `tiers`, `sensitivity`, `preset`) |
| `runs/` | Recorded run folders |

"Why runs failed" counts the **first flagged factor** of each failure: correlations. With `counterfactual`, the report adds "[Intervention effects](#intervention-effects-replays) (replay)": per test the mean effect over the failures with its 95% t-interval, and in how many it was effective.

## 7. Failure search

A search changes one scenario with **knobs** to find where one controller fails. It runs a genetic search and a random search with the same budget, then re-runs some of the failures found on fresh seeds.

Save as `my_search.json`:

```json
{
  "format": 1,
  "name": "my-search",
  "scenario": "scenarios/swarm-crossing.json",
  "controller": {"file": "examples/orca.py", "class": "Orca", "args": {}},
  "knobs": [
    {"name": "wind_speed", "type": "float", "path": "/wind/steady/0", "min": 0, "max": 8},
    {"name": "miss", "type": "float", "path": "/drone_types/quad/sensors/neighbour_miss", "min": 0, "max": 0.6},
    {"name": "fault1", "type": "fault", "faults": ["gps_dropout", "motor_weak"],
     "at": [0, 15], "duration": [0.5, 5], "strength": [0.2, 1.0], "drone": "any"}
  ],
  "budget": 24,
  "population": 8,
  "screen_seeds": [101, 102],
  "screen": "resample",
  "confirm": "equal",
  "confirm_seeds": 8,
  "confirm_top": 4
}
```

```powershell
python run_search.py my_search.json
```

Also `python -m aeroweave.search` and `aeroweave-search` after installing. Options: `--workers N`, `--budget N`, `--out DIR`, `--save` (copy confirmed scenarios to `scenarios/found/`). Exit code: 0 = done, 2 = could not run.

| Key | Default | Meaning |
|---|---|---|
| `format`, `name`, `scenario`, `controller`, `knobs` | required | `format` is 1. One scenario, one controller |
| `note` | | Your own text |
| `budget` | 480 | Candidates **per method** |
| `population` | 24 | Size of a generation |
| `screen_seeds` | `[101, 102]` | Seeds to test each candidate on |
| `screen` | `"fixed"` | `"resample"` picks new seeds each generation (only their count is used, at least 2). Recommended |
| `confirm` | `"top"` | Which cases are re-run: `"top"` the worst of both methods, `"equal"` a random draw from each (recommended, used by the shipped searches) |
| `confirm_mode` | `"fixed"` | or `"rare"` (below) |
| `rare_rate` | 0.05 | For `"rare"`: the failure rate of interest, between 0 and 1 |
| `confirm_seeds` | 20 | Fresh seeds per case (`"rare"`: per batch) |
| `confirm_top` | 10 | Cases to confirm. With `"equal"`, half (rounded down) per method, at least 2 |
| `search_seed` | 1 | Same seed, same search |
| `safety_gap` | 1.0 | m. A smaller gap between drones counts as worse |

Knob types. Each knob has a `name` and exactly the keys shown:

| `type` | Keys | Sets |
|---|---|---|
| `float`, `int` | `path`, `min`, `max` | A number at `path` |
| `choice` | `path`, `choices` | One item of the list |
| `bool` | `path` | true or false |
| `fault` | `faults`, `at`, `duration`, `strength` (each `[low, high]`), `drone` (`"any"`, `"all"` or a list of ids) | Adds a fault, or none |
| `rect` | `x`, `y`, `w`, `h` (each `[low, high]`) | Adds an obstacle |

`path` is a JSON pointer into the scenario. Missing objects are created. A fault's `strength` range must suit every fault in its list (`motor_weak` and `radio_loss` allow 0..1).

### Confirmation

A **distinct failure** is a group of failing candidates with close genes and the same first flagged factor.

| Setting | Which cases, and when one is confirmed |
|---|---|
| `"confirm": "top"` | The `confirm_top` worst distinct failures of both methods together |
| `"confirm": "equal"` | Up to `confirm_top // 2` distinct failures per method, drawn at random (seeded), each re-run as its first candidate. The report compares the **confirmed failure rate per method** (confirmed / drawn, with Wilson intervals) and says "no clear difference" if they overlap |
| `"confirm_mode": "fixed"` | `confirm_seeds` seeds; confirmed if the low end of the failure-rate interval is at least 0.25. Failures much rarer than that are not confirmed |
| `"confirm_mode": "rare"` | `confirm_seeds` at a time, up to 100 (more only if `confirm_seeds` is larger). Dropped (`below_rate`) once the upper end is below `rare_rate`; else `confirmed` with 3 or more failures; `undecided` if neither at the end. "Confirmed" here means repeatable, not frequent |

With `"equal"` or `"rare"` a search also:

- starts both methods from one Latin hypercube sample (the same first generation);
- gives the four parts of badness on their own, each 0 to 1: `fail` (the run did not pass), `incomplete` (share of the task not done), `lost` (share of drones lost), `gap` (how far the smallest separation fell short of `safety_gap`). Badness is their sum;
- lists the worst distinct failures in a secondary table, and checks whether that ranking holds under weights (2,1,1,1) and (1,1,1,2) instead of (1,1,1,1). A rank correlation below 0.7 is reported as "The ranking depends on the weights";
- ends in a **scoped verdict** at the top of the report. Nothing confirmed reads: "No repeatable failure found within: <knobs and ranges>, budget N per method, confirmation <rule>. A failure with rate ≥ p would be found with chance ≥ X." That chance is for the confirmation step alone: the search must first reach the failure, screen it as one and pick it for confirmation. Nothing is said about values outside the ranges. A search never shows that a controller cannot be broken.

Without them (`"top"` and `"fixed"`) the output is as in older versions.

A scenario saved with `--save` gets `"model"` set to the model the failure was found on. Every shipped `scenarios/found/*.json` says `"model": 1`.

Output in `runs/searches/<date>_<name>/`: `report.md`, `search.json`, `evaluations.jsonl`, `archive.json`, `curves.json`, `confirm.jsonl`, `found/`, `runs/`. A failure is a run that does not pass, so first check that your controller passes the base scenario. If it does not, nearly every candidate "fails" and the search tells you nothing.

## 8. Viewer

Double-click `viewer/index.html` (Edge or Chrome). It needs no server.

**Open.** Press **Open folder** and pick a run folder, an experiment folder or a search folder inside `runs/`. You can also drag a folder or its files onto the page. If the browser will not read a dropped folder, use the button.

**Compare two runs.** Open one, then press **Compare with…** and pick another (or drop two run folders). Choose "Side by side" or "Overlay". **Close compare** goes back.

**Panels in a run:**

| Where | What |
|---|---|
| Left | Fleet list (filter, "Problems only") and **Layers** switches. Button "Fleet & layers" hides it |
| Middle | Map, **Fit** and **Follow**, charts below |
| Right | Tabs **Run** (info, metrics, failures), **Drone** (true and observed values, notes), **Failure** (explanation and factors) |
| Bottom | Timeline, play controls, speed, event list. Button "Events" hides the list |

**Layers** (a switch shows only if the run has the data): trails, waypoints, drone ids, colour each drone, observed positions, collision marks, range beams, neighbour sensor range, radio range, saw vs true, obstacles, imported world, collision voxels, wind, jamming zones, ground station, coverage area, charts.

Some data must be recorded: observed positions need `record_obs=True`; range beams for the whole run need `record_ranges=True`; notes for the whole run need `record_notes=True`. Around failures the black box shows them anyway.

**Mouse:** wheel zooms, drag pans, double-click fits, click selects a drone.

**3D runs.** A run whose `meta.json` has `"dims": 3` gets a **Top / 3D** switch on the map (both maps in compare mode). **Top** is the usual 2D view, drawn from x and y. **3D** is a WebGL2 view, written for the viewer with no library, so it works from disk like the rest:

- **Camera:** drag turns, wheel zooms, right-drag or Shift-drag pans, double-click or **Reset view** goes back to the start view. Two maps turn and zoom together.
- **World:** a grid on the ground with the world edges, and the ceiling as a faint outline.
- **Obstacles:** solid, shaded prisms from `z0` to `z1`. The layer switch **See-through obstacles (3D)** makes them transparent.
- **Imported world** (a run with `world.json`): the visual mesh, lit, with its sharp edges; or, with no visual mesh, the occupied voxel cells. **See-through imported world (3D)** makes it transparent so you can see the drones inside; **Collision voxels (3D)** shows the cells the engine collides with over the mesh. In the Top view the occupied columns are drawn as a footprint. Wind, radio and jamming zones are faint see-through volumes, on the same layer switches as in 2D.
- **Drones:** a small quadcopter model coloured as in 2D, each with a thin vertical line down to the ground to show its height. Crashed drones get the 2D crash colour and marker. Trails are 3D lines of the same length as in 2D.
- Clicking a drone selects it. Timeline, play controls, events, charts, the Drone and Failure tabs and both themes work the same. Drones are drawn instanced in one call, so 1000 drones stay smooth.

If the browser has no WebGL2 the **3D** button is disabled with a short note, and Top works as before. Runs without `dims` look exactly as before.

**Keys:** Space play/pause, Left/Right one frame, Home/End first/last, F fit, Esc deselect.

**Theme:** the button cycles Auto, Light, Dark.

**Run tab:** shows the engine and `model N` (missing means model 1).

**Failure tab:** the first flagged factor, all factors present, and with replays the verdict, each test's intervention effect with its interval, and a small table of effects by horizon. A banner appears for a run with `"reproducible": false`.

**Experiment folder:** summary table, why runs failed, intervention effects, rules (with the bound judged and the Holm p), paired comparisons (highlighted by the corrected value), thoroughness. Click a group to list its runs and open recorded ones. **Search folder:** the verdict from `report.md`, the confirmed failure rate per method (`"confirm": "equal"`), curves, a scatter of candidates, confirmed cases and their runs. Folders from older versions open too, without the newer columns. A sensitivity folder opens as one experiment, with a "Does the conclusion survive?" section. One preset subfolder opens on its own as a normal experiment.

**Open by link.** Over http only. In the repository root:

```powershell
python -m http.server 8765 --bind 127.0.0.1
```

Then open `http://127.0.0.1:8765/viewer/?open=runs/<folder>`. Add `&compare=runs/<other folder>` to compare. Add `&test=1` and the page writes a `<pre id="aw-test">` with JSON `{errors, loaded, checks}`: the viewer tests use it.

### Export to MCAP (Foxglove)

A run folder can be written as an [MCAP](https://mcap.dev) file for Foxglove:

```powershell
python -m aeroweave.mcap runs/<folder> -o my.mcap
```

After `pip install -e .` the command `aeroweave-mcap` does the same. From Python: `aeroweave.mcap.export(run_dir, out=None)`. The default output is `<run folder>/run.mcap` (replaced if it exists). It needs `frames.jsonl` only, and older run folders export what they have (no obstacles or waypoints without a scenario). The writer follows the MCAP spec with the standard library only: chunked, uncompressed, with CRCs and a summary section. Messages are JSON with Foxglove's JSON schemas. Times are simulation time in nanoseconds, so Foxglove shows dates near 1970.

| Topic | Schema | Content |
|---|---|---|
| `/scene` | `foxglove.SceneUpdate` | Every frame: a sphere per drone coloured by state, obstacles, waypoints. Frame id `world` |
| `/drones` | `foxglove.PosesInFrame` | Every drone's pose |
| `/events` | `foxglove.Log` | Crashes, faults, waypoints, lost drones |
| `/aeroweave/frame` | `aeroweave.Frame` | The raw frame line. Only `t` is declared, the rest shows in Raw Messages |

In Foxglove: open the file, add a 3D panel (turn on `/scene`, display frame `world`), a Log panel on `/events`, and a Plot or Raw Messages panel on `/aeroweave/frame`. A 20-drone, 1000-frame run grows from 3 MB to about 22 MB, because obstacles and waypoints repeat in every scene message so they survive seeking. The file has not been opened in Foxglove yet. The tests read it back with their own reader.

**Rerun cannot read it.** Rerun's docs say its MCAP import supports Foxglove messages only when they are Protobuf encoded. These files are JSON.

## 9. Example controllers

"Avoids obstacles" means obstacles in the scenario. **No example avoids both obstacles and drones reliably.** `OrcaPlanned`, then `OrcaRobust` and `Orca`, come closest, on a known map and with the limits below. Pick by what your scenario has.

| File: class | What it does | Uses | Avoids obstacles | Avoids drones | Use it |
|---|---|---|---|---|---|
| `go_to_waypoint.py`: `GoToWaypoint` | Straight to each waypoint | position | **No** | **No** | Simplest baseline, open space |
| `orca.py`: `Orca` | ORCA velocity choice, with obstacle lines (`Orca(obstacles=False)` turns them off) | position, velocity, neighbours, `info["scenario"]["obstacles"]` | **Yes**, from the file (known map needed). Not with certainty | Yes | Crossing swarms, also around obstacles you know |
| `orca_robust.py`: `OrcaRobust` | ORCA that remembers missed neighbours, estimates position in dropouts, smooths GPS. Its own position estimate is used for obstacles too | position, velocity, neighbours, `info["scenario"]["obstacles"]` | **Yes**, same limits as `Orca` | Yes, also with bad sensors | Same, with faults |
| `orca_planned.py`: `OrcaPlanned` | OrcaRobust plus a path round the known obstacles (visibility graph, replanned when the next corner is hidden) and a push away from walls. Identical to OrcaRobust with no obstacles | position, velocity, neighbours, `info["scenario"]` obstacles | **Yes**, plans round them | Yes, as `OrcaRobust` | Crossing swarms among obstacles you know |
| `flocking.py`: `Flocking` | Separation, alignment, cohesion, goal | position, neighbours | **No** | Soft push only | Groups moving together |
| `formation.py`: `JustHKrishnaprasad` | Turn drones line up and space out | heading, position, neighbours | **No** | Spacing push only | Turn drones (needed) |
| `formation.py`: `LeaderFollower` | Lowest id leads, others hold their offset | position, velocity, radio | **No** | **No** | Velocity drones with radio (needed) |
| `consensus.py`: `HeadingConsensus` | Agree on one heading | heading, radio | **No** | **No** (its scenario ignores collisions) | Turn drones with radio (needed) |
| `area_coverage.py`: `LloydCoverage` | Spread out over an area | position, neighbours | **No** | Partly: cells push drones apart | Needs `mission.coverage` |
| `wall_follow.py`: `WallFollow` | Goes to waypoints, follows walls in the way | position, heading, range finder | **Yes**, sensed | Only as things its beams see | Unknown obstacles (range finder needed, C++ engine) |
| `rrt.py`: `Rrt` | Plans a path at the start from the scenario's obstacles | position, `info["scenario"]` | **Yes**, planned from the file | **No** | Known static maps |
| `fleet_ground.py`: `GroundAssigner(careful=False)` | One ground controller flies all; `careful` stays in link range | observed position over the link | **No** | **No** | Fleet controller sample |
| `stress_test.py`: `RadioOrca` | ORCA that learns others from radio reports | position, velocity, radio | **No** | Yes | Avoidance without a neighbour sensor |
| `speed.py`: `Idle` | Does nothing | nothing | No | No | Speed measuring |

None of these avoid anything with certainty. Check the metrics.

**How ORCA handles obstacles.** The lines follow RVO2 (`TIME_HORIZON_OBST` 2 s). Rectangles become four corners and polygons are made counter-clockwise, convex or not. Each obstacle is widened by the drone radius plus 0.5 m. Obstacle lines come first and are never relaxed. Limits:

- **It needs a known map.** It reads the obstacles from `info["scenario"]`, as RVO2 does. It does not use the range finder.
- **Position noise still lets a drone creep into a wall.** RVO2's obstacle lines never push away from a wall: touching means "no closer", and standing still is allowed. Each noisy estimate that looks farther allows a step closer and none pushes back. An estimate that lands inside an obstacle gives no lines for that step. With exact positions the same drone stops and survives.
- World edges are not obstacles here. A wall touch does not crash a drone (section 3), so no edge lines are added.
- With no obstacles in the scenario the commands are byte-identical to the older version.

Drones lost to obstacles in `b06-corridor`, seeds 1 to 5, position noise 0.5: `Orca` 4, 4, 3, 3, 2 with obstacle lines against 7, 6, 5, 7, 9 without. `OrcaRobust` 0, 2, 1, 0, 0 against 9, 9, 8, 8, 10. With exact positions both reach 0 in every seed.

Why `OrcaPlanned` exists: the `robust-orca-crossing` search (one searched box, wind up to 2 m/s) confirmed 6 of 10 failure cases for `OrcaRobust`, mostly drones flying into a box across their path or stalling behind it. The same search against `OrcaPlanned` (`planned-orca-crossing`) found no repeatable failure.

**3D examples (model 3).** Two scripts, not controller classes to reuse; both use the C++ engine only:

| File | What it does |
|---|---|
| `crossing_3d.py` | The swarm crossing, flat world (all drones at one height) against 4 altitude layers 3 m apart, naive and ORCA, seeds 1 to 5. Prints crashes per controller and world. Both controllers hold their height from the barometer, and ORCA only sees neighbours within `abs(dz) < 1.5` m (its own layer). Option `--seeds 1 2 3`. Scenario `scenarios/3d/crossing-3d.json` |
| `climb_over.py` | One drone and a low wall on `scenarios/3d/wall-hop.json`: `GoToWaypoint` straight (flies into the wall), round it at fixed height, and `ClimbOver` (climb to the wall top + 2 m, cross, descend, land at the goal). Prints arrival time, energy used and ground crashes. Option `--seeds` |

```powershell
python examples/crossing_3d.py
```

```powershell
python examples/climb_over.py
```

Run one:

```powershell
python examples/go_to_waypoint.py
```

```powershell
python examples/wall_follow.py
```

```powershell
python examples/compare_crossing.py
```

All take `--cheat` and `--engine toy` (`wall_follow.py`, `stress_test.py` and turn-drone demos need the C++ engine), and most take `--seed N`. `go_to_waypoint.py`, `orca.py`, `orca_robust.py`, `flocking.py`, `area_coverage.py`, `wall_follow.py`, `fleet_ground.py`, `compare_crossing.py`, `stress_test.py` and `rrt.py` take an optional scenario file. `formation.py` takes `both`, `jk` or `leader`. `consensus.py` takes `--loss`, `--range`, `--delay`. `rrt.py` takes `--seeds N` (a count). `compare_crossing.py` and `stress_test.py` take `--seeds 1 2 3`. `compare_crossing.py` compares `GoToWaypoint` with `Orca`; `stress_test.py` shows ORCA under each hard condition. `common.py` is shared helper code. Exit code 1 from an example usually means the run did not pass.

To use an example class in your own script, put `examples` on the path, or name its file in an experiment:

```python
import sys

sys.path.insert(0, "examples")
from aeroweave import run
from rrt import Rrt

print(run("scenarios/rrt-forest.json", Rrt, seed=1).verdict)
```

## 10. Troubleshooting

| Problem | Fix |
|---|---|
| `engine DLL not found: ... (run build.ps1 first)` | Run `pwsh -NoProfile -File build.ps1`. The engine goes to `build/`: `aeroweave_core.dll` on Windows, `libaeroweave_core.so` elsewhere |
| Restoring a snapshot fails | It was made on the other model. Use the same `"model"` |
| `engine API version X, Python expects Y` | The DLL is old. Run `build.ps1` again |
| `g++` is not found by the build | Install g++ and put it on PATH. Open a new window |
| `No module named 'aeroweave'` | `pip install -e .` in the repository root, or `$env:PYTHONPATH = "python"`. `run_experiment.py`, `run_search.py` and the examples need neither |
| `No module named 'my_controller'` | Run the script from the folder that holds that file |
| Every run of an experiment is an error, with `RuntimeError` tracebacks about "bootstrapping" | Put `if __name__ == "__main__":` around the code that calls `run_experiment` or `run_search` |
| Verdict `error` | Read `result.error`, or the `controller_error` line in `events.jsonl` (it has the traceback) |
| `turn command sent to a velocity drone` (or the reverse) | Use the command that fits the drone type. No `hold()` for turn drones |
| `sender N has no radio` | Give the drone type `radio.range`, or send no messages |
| `scenario: ... is not a known key` | Fix the spelling, or make it a comment key (`note`, or a name starting with `_`) |
| Warning `controller used the global random module` | Draw from `info["rng"]` |
| Warning `counterfactuals off: ...` | Make the controller deep-copyable, or give it `get_state` and `set_state` that hold everything that changes |
| `timeout after N s` | Raise `run_timeout_s` (experiments) or `timeout_s`, or make the controller faster |
| `drones: drone N starts inside obstacles[0]` | Move the start |
| `unknown keys in the definition` | Fix the experiment file |
| `output folder is not empty` | Choose a new `--out` |
| `?open=` shows an error | Serve over http (section 8). From a double-clicked file, use "Open folder" |

**Toy engine** (`--engine toy`, `ToyEngine()`): a second engine in plain Python. It has velocity drones, walls, rectangle obstacles, crashes, waypoints, exact neighbours and radio with range only. No noise, so the seed changes nothing. It is model 1 only. It refuses turn drones and polygon obstacles. It **ignores** wind, battery, extra sensor settings, range finder, jamming, ground link and scenario faults. It cannot inject faults or replay failures. It still needs no DLL.

## 11. Tests and CI

| What | Command |
|---|---|
| Build (Windows, or Linux under `pwsh`) | `pwsh -NoProfile -File build.ps1` |
| C++ tests | `pwsh -NoProfile -File build.ps1 -Test` |
| Python tests | `python -m unittest discover -s tests -v` |
| Viewer tests only | `python -m unittest tests.test_viewer` |
| Rebuild the viewer fixtures | `python tests/fixtures/viewer/make_fixtures.py` |
| C++ coverage | `pwsh -NoProfile -File build.ps1 -Coverage` (alone or with `-Test`), then `-CoverageReport` for `build/coverage/index.html` and `summary.md` |

- **Linux.** `build.ps1` also runs under `pwsh` on Linux. It builds `build/libaeroweave_core.so` and `build/core_tests` with the same flags (including `-ffp-contract=off`), no static linking and no manifest.
- **Pinned hashes.** They show that a change did not alter the engine. They are recorded on Windows. With `AW_HASH_REPORT=1` a mismatch prints `HASH-MISMATCH <name> expected <a> got <b>` instead of failing. The model 1 hashes are the old ones, unchanged. Model 2 has its own. Same-platform repeatability is promised, cross-platform parity is only reported.
- **`AW_FAST=1`** skips the slowest Python tests (marked `@slow`, listed in `tests/slow_tests.py`). CI sets it.
- **Viewer tests** run headless Chrome on `viewer/index.html?test=1` over a local `http.server`. They cover a run, an old-format run, an experiment, a sensitivity experiment, a search and a compare link, from `tests/fixtures/viewer/`. They fail on any page error or missing element, and skip when Chrome is not found.
- **GitHub Actions** (`.github/workflows/ci.yml`) runs on push to `main` and by hand. The Windows job builds and runs the C++, Python and viewer tests with the pinned hashes enforced. The Ubuntu job does the same with `AW_HASH_REPORT=1` and measures coverage: Python with `coverage` (installed in CI only), C++ with `--coverage` and `gcov`. Hash mismatches and coverage totals go into the job summary, and the HTML is uploaded as an artifact. Coverage leaves out the tests `AW_FAST` skips.

## 12. Training environment (P3a)

`AeroEnv` (`python/aeroweave/env.py`) wraps one drone of a **3D** (model 3 or 4) scenario in the
Gymnasium shape, in plain Python (no gymnasium, numpy or torch needed). Proof:
`python examples/env_proof.py`.

```python
from aeroweave import AeroEnv, PolicyController, run
env = AeroEnv("scenarios/3d/wall-hop.json", seed=1)      # drone=0, action="velocity"
obs, info = env.reset()                                  # reset(seed) repeats exactly
obs, reward, terminated, truncated, info = env.step((2.0, 0.0, 0.0))
run(scenario, lambda: PolicyController(policy))          # the same policy, normal pipeline
```

- **Observation** (flat tuple of floats, fixed length): own `x y z vx vy vz heading
  altitude tilt` (9; tilt is always 0.0, the engine has no attitude reading), goal `ux uy uz dist`
  (4), one distance per range beam (dead beam = max_range), then the nearest
  `k_neighbours` (default 3) as `dx dy dz dvx dvy dvz`, zero-padded, then, only if the
  drone type has `"imu": true`, `ax ay az roll_rate pitch_rate yaw_rate` (6, heading
  frame, see [the IMU](#the-imu-model-3)). `observe=` picks groups from `"own", "goal",
  "ranges", "neighbours", "imu"`; left out it means every group the drone has, so
  without an IMU the vector is exactly the one without that group.
- **Action:** `Box` `(vx, vy, vz)` clamped to the drone type's `max_speed` / `max_climb` /
  `max_descent`; `action="discrete"` gives `Discrete(7)` (hold, ±x, ±y, up, down).
- **Reward:** `reward(info) -> float`, default `default_reward` (progress + waypoint
  bonus - crash penalty - time cost; constants beside it).
- **Episodes:** `terminated` on crash, loss or all waypoints reached; `truncated` at the
  time limit. Other drones of the scenario hold still. `reset()` with no seed goes
  seed, seed+1, ...
- `render_mode="run"` + `env.render()` writes a run folder the viewer replays.
- With gymnasium installed, `AeroWeave-v0` is registered (`gymnasium.make(
  "AeroWeave-v0", scenario=...)`) and `gymnasium_env(...)` gives a real `gymnasium.Env`.

### Vectorised env (P3b)

`AeroVecEnv(scenario, n, seed=0, **AeroEnv arguments)` (`python/aeroweave/vecenv.py`)
steps `n` independent episodes together; `VecEnv([env, ...])` does the same for envs you
made yourself. Everything is lists, one entry per env.

```python
from aeroweave import AeroVecEnv
with AeroVecEnv("scenarios/3d/wall-hop.json", 8, seed=1) as venv:
    obs, infos = venv.reset()
    obs, rewards, terminated, truncated, infos = venv.step(actions)   # one action per env
```

- Env i starts from seed `seed + i * 1_000_003` (`vecenv.SEED_STRIDE`) and goes on seed+1,
  ... for its next episodes, so envs never repeat each other. Env i is, step for step, the
  same as a single `AeroEnv(scenario, seed=seed + i * SEED_STRIDE)` given the same actions.
- **Auto-reset:** an env whose episode ends is reset at once. Its returned observation is
  the new episode's first; `info["final_observation"]` is the old one's last,
  `info["reset_info"]` the new episode's reset info, and the rest of `info` is that of the
  step that ended the old episode.
- Sequential and deterministic by default. `processes=k` puts the envs in `k` worker
  processes (stdlib `multiprocessing`, spawn), with identical results; it needs the usual
  `if __name__ == "__main__":` guard in the script and picklable arguments (no `engine=`).

### Training a pilot (P3c)

A pilot is a small feed-forward policy that learns to fly a course by trial and error. The trainer uses a cross-entropy method (CEM): it samples many weight vectors, flies them side by side, keeps the best few, and moves the search distribution toward them. The training loop is pure Python standard library — lists, `math`, and `random` only, no numpy, torch, or gymnasium.

#### Train

Run from the repository root:

```powershell
python examples/train_pilot.py
python examples/train_pilot.py --generations 10 --pop 24 --out /tmp/p.json
```

`train_pilot.py` accepts:

- `scenario` positional argument, default `scenarios/3d/pilot-course.json`
- `--generations` default `40`
- `--pop` default `64`
- `--hidden` default `0` (a linear map; use e.g. `--hidden 16` for one tanh hidden layer)
- `--elite-frac` default `0.2`
- `--init-std` default `0.3`
- `--seed` default `0`
- `--out` default `models/pilot-course.json`
- `--name` default `pilot-course`

Each generation prints one line:

```text
gen N  mean ...  elite ...  best ...  mean-policy ...  reached X/64  crashed Y  ...s
```

- `mean`: average episode return of the candidate population
- `elite`: average return of the best fraction kept for the next generation
- `best`: best single candidate return in that generation
- `mean-policy`: return of the current mean weights, evaluated once per generation
- `reached`: number of candidates that reached at least one waypoint
- `crashed`: number of candidates with at least one collision

The trained policy JSON is saved to `models/` by default (`models/pilot-course.json`); `--out` changes the path.

#### Fly a trained pilot

To fly the default trained model:

```powershell
python examples/fly_pilot.py
python examples/fly_pilot.py models/other.json --scenario scenarios/3d/pilot-course.json
```

`fly_pilot.py` accepts a positional `policy` path, defaulting to `models/pilot-course.json`, plus `--scenario` to override the scenario the policy was trained on. The script loads the saved JSON and runs it through the normal `run()` pipeline. It prints which pilot is loaded, calls `common.show(result)` for the run summary, and records a run folder under `runs/`. The exit code is `0` only when `result.verdict == "pass"` (all waypoints reached, no collision).

#### Load a policy in your own code

Use `tools/load_policy.py` to load a policy and fly it:

```python
import sys
sys.path.insert(0, "tools")

from load_policy import as_controller, load_policy
from aeroweave import run

policy = load_policy("models/pilot-course.json")
result = run("scenarios/3d/pilot-course.json", as_controller(policy), seed=0)
print(result.verdict)
```

The loaded `policy` object is callable and can also be used directly:

```python
action = policy(obs_vector)
```

#### The policy file

A saved policy such as `models/pilot-course.json` has these top-level keys:

- `format`: file format version, currently `1`
- `kind`: identifies the file as `"aeroweave-policy"`
- `name`: display name of the policy
- `scenario`: relative path to the scenario the policy was trained on
- `env`: environment settings needed to rebuild the controller: `observe`, `k_neighbours`, and `action`
- `input_scale`: per-observation scaling factors applied before the network layers
- `layers`: one or more layers, each with a `weights` matrix and `bias` vector; the default model is a single linear layer
- `output_scale`: scaling factors applied after the final tanh to turn network outputs into the commanded action
- `training`: training metadata and history, including seed, population, generations, per-generation returns, and total training seconds

## 13. Assurance layer

The layer answers "what was tested, under which conditions, and what came out" with evidence you can fly again. It is plain Python over the engine. It is **not** a certification and says nothing about real drones.

Run the frozen set (a few minutes):

```powershell
python examples/assurance_bench.py
```

The samples below use the couriers of `examples/couriers.py`, so put that folder on the path too (`$env:PYTHONPATH = "python;examples"`).

### Requirements as temporal logic (STL)

A spec file (`specs/*.json`) names requirements. Each gets a pass or fail and a **robustness**: how far the run was from breaking it (negative: how far beyond).

```json
{"format": 1, "specs": [
  {"id": "no-fly", "requirement": "REQ-NFZ-1",
   "stl": {"op": "always",
           "arg": {"op": ">=", "signal": {"name": "zone_clearance", "zones": "no-fly"},
                   "value": 0.0}}}
]}
```

```python
from aeroweave import Trace, check_specs, load_specs, run
from couriers import BlindCourier

result = run("scenarios/assurance/no-fly-round.json", BlindCourier, seed=0)
for r in check_specs(load_specs("specs/no-fly.json"), Trace.from_run(result.path)):
    print(r.id, r.passed, r.robustness, r.violation_time)
```

- **Operators:** `< <= > >=`, `not`, `and`, `or`, `implies`, `always`, `eventually`, `until`. The timed ones take `"interval": [a, b]` in seconds.
- **Signals:** `separation`, `zone_clearance`, `geofence_margin`, `altitude_margin` (3D), `speed`, `turn_rate`, `battery`, `fault_active`, `recovery_time`, `waypoints_reached`, and with a tracker `track_error`, `track_gap`, `id_switches`.
- Time is the recorded samples: with `record_every` above 1, what happens between them is not seen.

### Fault schedules and determinism

A `FaultSchedule` is a seeded, hashable set of faults, wind and jamming. A time may be a window, drawn per run seed. A **profile** (`profiles/*.json`) names scenarios, schedules, strata and the first seed: the distribution a claim is about.

```python
from aeroweave import FaultSchedule, fault, qualify
from couriers import Courier

schedule = FaultSchedule(faults=[fault("gps_dropout", "all", at=[2.0, 12.0], duration=3.0)])
q = qualify("scenarios/assurance/no-fly-round.json", Courier, schedule, seed=0)
print(q.level, q.paired_testing)
```

**D0**: every rerun wrote the same bytes. **D1**: other bytes, same result. **D2**: stochastic, so no paired testing. `python examples/determinism_proof.py` shows each.

### Falsification and minimal counter-examples

A search file with an `"objective"` looks for the lowest robustness; `--minimise` then shrinks the worst confirmed violation until every element left is needed:

```powershell
python run_search.py searches/falsify-no-fly.json --minimise
```

The reproducer is 1-minimal for one seed, not the smallest possible. A search that finds nothing is not proof that nothing is there.

### Regression gating

`regress(profile, A, B, specs)` asks whether version B is worse than A. Both fly the same seeds (paired), with exact McNemar tests, non-inferiority margins, a Holm correction and held-out seeds. The verdict is `regression`, `no-regression` (every spec within its margin) or `inconclusive`.

```python
from aeroweave import regress
from couriers import BlindCourier, Courier

report = regress("profiles/regression-round.json", Courier, BlindCourier,
                 "specs/regression.json")
print(report.verdict, report.reason)
```

Read [finding (b)](#14-phase-0-findings) before relying on it: it is weak on failures that A never has.

### Evidence bundles and reports

A bundle is a folder with a hash chain over the recorded runs, comparisons, reproducers and a **claim ledger**. Every claim states its interval, the model and profile it holds for, what it does not cover and what could defeat it; wording such as "certified" is refused. `report.md` and `report.html` are made from the bundle and come out byte for byte the same.

```powershell
python examples/assurance_proof.py
```

It prints the bundle folder and its head hash. To check a bundle later (standard library only):

```powershell
python python/aeroweave/evidence.py <bundle folder> --head <head hash>
```

The chain is not a signature: keep the head hash somewhere else.

In the viewer, an opened run shows its robustness strip, the fault spans and, for a compared case, where only version B broke the spec, when the run folder has those files.

### The frozen set: `assurance-bench-1`

`assurance/assurance-bench-1.json` fixes three campaigns, their seeds and the hash of every input: the courier gate, the defense pipeline and the saved P3 pilot. Each is built, rebuilt (same head hash), tampered with and checked offline. PASS means the pipeline works as described, not that a controller is good. Run the whole set with `python examples/assurance_bench.py` (a few minutes); the defense campaign can also be run on its own with `python examples/assurance_defense.py`. The first lines of `examples/couriers.py` and `tools/load_policy.py` name working notes that are not part of this repository; the files are frozen by hash, so the lines stay.

## 14. Phase-0 findings

Full numbers and limits: [`p5-findings.md`](p5-findings.md).

- **(a) Determinism.** Same binary and PC: native controllers are byte-identical (D0). A second Windows PC with another g++ (15.2 against 16.2) matched the pinned hashes. **Windows and Linux do not match** (63 pinned hashes differ). The cause was found later: the system's maths library. Model 4 has its own and [gives the same runs on both](#model-4-rotors-weight-and-air). Other processor architectures were not tried.
- **(b) Paired testing.** It beats the stronger simple baseline by only **+3.3 points** of detection over five held-out mutants, with fewer flights (359 against 480), and calls an unchanged version "no regression" in 100 % of campaigns against 6 %. **It is much worse on a failure the old version never had** (30 % against 100 %), and a 1 % effect is missed by both.
- The 14 s on-time deadline was set from version A's own finishing times (about the 70th percentile), before the held-out mutants were flown.

An [external autopilot bridge](p5-external-sut-spec.md) (PX4, ArduPilot) is specified, not built.

## 15. Defense lab

Test software that protects an area from drones: ground sensors detect them, a tracker follows them, and defender drones fly out to meet them. Everything is abstract. An intruder "gets through" when it is inside a protected zone, and is "tagged" when a defender comes within the capture radius. Nothing else is modelled, and nothing here was checked against real sensors or vehicles.

```powershell
python examples/defend.py
```

It flies the built-in defender through three scenarios and prints who got through, who was tagged and the run folders. In the viewer such a run shows the zones, teams, sensor coverage, detections and tracks as layers.

### From Python

```python
from aeroweave import Passerby, StraightApproach, TeamDefender, TeamRunner
from aeroweave.defense_metrics import defense_metrics

defender = TeamDefender()
result = TeamRunner({"defender": defender.factory, "intruder": StraightApproach,
                     "traffic": Passerby}).run(
    "scenarios/defense/single.json", seed=0, hooks=[defender])
print(result.got_through, result.tagged)              # ids; {intruder: defender}
print(defense_metrics(result.run.path)["leak_rate"])
```

`TeamRunner` takes one controller class or factory per role (`defender`, `intruder`, `traffic`, or `neutral` for a drone without a team). A drone id as the key comes before its role. `result.run` is the usual [`RunResult`](#runresult), and `run()` passes every other argument on.

**Your own defender** is an ordinary [`DroneController`](#2-writing-a-controller) per drone. `TeamDefender` is the baseline to beat: sensors, tracker, a simple threat rule and one responder per target. It decides from tracks, never from the truth. Its sensors and responders share one brain with a perfect link, so it says nothing about losing that link.

**Test intruders** are fixed scripts: `StraightApproach`, `CurvedApproach`, `ScriptedPath`, and `Passerby` for harmless traffic. They never learn or react. To fly your own controller instead, give its class as `"intruder"`, or name it in the scenario's `"attackers"` block. A block entry with `"code"` imports Python, so it needs `run(..., attackers="allow")`. Try `python examples/byo_attacker.py`.

### Scenario keys

`scenarios/defense/single.json` is a small complete example. Only `TeamRunner` reads these keys:

| Key | What |
|---|---|
| `drones[].team` | `defender`, `intruder` or `traffic`. An intruder's drone type needs a `battery` with `hover_drain` above 0 (model 4: `capacity_wh`): a tag sets the drone down by emptying it |
| `zones` | Protected areas: `id`, `shape` (`disc`: centre `x`, `y` and `r`; `box`: corner `x`, `y` and size `w`, `h`), and on models 3 and 4 `z0`, `z1` |
| `capture_radius` | m. How close a defender must come to tag. If left out, the one in the defender's drone type counts |
| `intercept` | `capture` (default): the defender flies on after a tag. `kamikaze`: it is set down too |
| `sensors` | Ground posts, see below |
| `defense` | Settings of the built-in defender: `classify`, `assign` and `tracker` |
| `attackers` | `{"intruder" or a drone id: {"code": "module.Class", "args": {}}}` or `{"policy": "file.json"}` |

A sensor needs `id`, `type` (`radar`, `camera` or `acoustic`), `x`, `y` and `range`. Optional: `z`, `bearing`, `elevation`, `fov` (`az` and `el`, half-angles), `angle_noise`, `range_noise`, `miss_prob`, `false_alarm_rate` (mean per step) and `occlusion` (needs a clear line of sight). Angles are in radians. With `"detection": "cfar"` the chance of a detection and its error follow from the distance.

### Scoring

`defense_metrics(run folder)` gives one run's numbers. Read them together: a defender that tags one intruder fast and misses nine has a good `time_to_tag`.

| Metric | Meaning |
|---|---|
| `leak_rate`, `tagged_rate` | Share of the intruders that got through, and that were tagged |
| `time_to_first_detection`, `time_to_tag` | s, means. `time_to_tag` counts only tagged intruders |
| `false_engaged` | Drones it went after that were not intruders |
| `mota`, `mota_intruder`, `misses`, `ghosts`, `id_switches` | Tracking quality. MOTA is 1 for perfect tracks |
| `responders_used`, `responders_per_tag`, `friendly_collisions` | What it cost |

### Benchmark and blind spots

| Command | What it does |
|---|---|
| `python examples/defense_bench.py` | The built-in defender on the frozen set `defense-bench-1` (6 scenarios), with 95% intervals. Exit code 1 if a metric is outside its frozen bounds. About a minute |
| `python examples/defense_blindspot.py` | Searches for a sensor setup where the defender leaks, adds a second sensor, and checks the fix on seeds the search never saw. About 6 minutes |
| `python examples/defend_the_barn.py` | 10 defenders against 12 intruders over an imported 3D farm. `--mode kamikaze` uses up a defender per tag |
| `python examples/freeze_defense_reference.py` | Writes the bounds of the benchmark again. Only after a change of behaviour you wanted |
