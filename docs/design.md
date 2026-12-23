# AEROWEAVE design

Detailed design: how the parts work.

## 1. Words we use

| Word | Meaning |
|---|---|
| **Engine** | The thing that simulates the world. Ours is the C++ core; others can plug in later |
| **World** | One running simulation: map, drones, wind, time |
| **Scenario** | A file describing a world: map, obstacles, drones, mission, conditions, faults, when to stop |
| **Controller** | The user's algorithm, in Python. Gets observations, returns commands |
| **Run** | One scenario + one controller + one seed, from start to end, recorded to disk |
| **Experiment** | Many runs: scenarios × controllers × seeds, with a results table |
| **Tick** | One physics time step. **Control step** = one round of observe → decide → act |

## 2. Engine interface

Two layers:
- **Python `Engine` class** (`python/aeroweave/engine.py`). The runner only ever uses this. Any engine wrapped in this class works: ours, a toy Python engine, MuJoCo later.
- **C API** below: how *our* C++ engine exposes itself. A thin Python wrapper (`ctypes`, standard library) turns it into an `Engine`.

```c
int        aw_api_version(void);
aw_world*  aw_create(const char* scenario_json, uint64_t seed, int cheat);
void       aw_destroy(aw_world* w);
int        aw_step(aw_world* w, const aw_command* cmds, int n);   // one control step
int        aw_observations(aw_world* w, aw_obs* out, int max);    // per drone, noisy
int        aw_truth(aw_world* w, aw_state* out, int max);         // exact state
int        aw_events(aw_world* w, aw_event* out, int max);        // since last call
double     aw_time(aw_world* w);
int        aw_done(aw_world* w);                                  // end condition hit?
int        aw_snapshot(aw_world* w, void* buf, int size);         // save full state
int        aw_restore(aw_world* w, const void* buf, int size);    // go back to it
const char* aw_last_error(aw_world* w);
```

Inside the engine, the **Scenario** (fixed, loaded once) is kept apart from the **WorldState** (everything that changes). This is MuJoCo's model/data split. It makes reset, snapshot/restore and "find failures" searches cheap.

Rules:
- **Plain C structs, whole fleet per call.** One call per control step, not one per drone. Keeps Python overhead low with big fleets.
- **The engine never calls Python.** No callbacks. Simple, repeatable, and easy to wrap other engines.
- **Errors are return codes** plus `aw_last_error`. The engine never crashes the Python process on bad input.
- `aw_truth` is for the recorder and metrics. Controllers only see it in cheat mode.
- The API has a version number. Python refuses an engine with the wrong version.
- **3D sits next to 2D, never inside it (API 9).** The pinned C++ hashes are taken over the raw `aw_state`, `aw_obs`, ... structs, so those did not change. Model 3 got new structs with the extra fields (`aw_command3`, `aw_state3`, `aw_obs3`, `aw_neighbour3`, `aw_range3`, `aw_ground_obs3`) and new functions (`aw_step3`, `aw_step_ground3`, `aw_truth3`, `aw_observations3`, `aw_neighbours3`, `aw_ranges3`, `aw_ground_observations3`). The `*3` functions work on every model (z, vz, tilt, thrust and altitude read 0 on models 1 and 2). The old functions work on model 3 and report the x/y part; an old velocity or turn command means "hold altitude" (`vz = 0`). `python/aeroweave/cengine.py` calls the `*3` functions on model 3 and the old ones on models 1 and 2, so Python output for models 1 and 2 is the same bytes as before.

## 3. The simulation loop

The Python runner owns the loop. The engine waits each step (decision: step-by-step, as fast as possible).

```
world = engine.create(scenario, seed, cheat)
while not world.done():
    obs  = world.observations()
    cmds = controllers.step(obs)        # per-drone controllers or one fleet controller
    world.step(cmds)
    recorder.write(world.time(), world.truth(), obs, cmds, world.events())
recorder.finish(metrics)
```

- Physics runs at a fixed **200 Hz**. Control runs at a rate set in the scenario (default **50 Hz**, so 4 ticks per control step).
- Same scenario + same seed + same controller = exactly the same run, every time (rules: §14).
- **Event queue:** things due at a set time (delayed radio messages, scheduled faults, sensor updates slower than the control rate) sit in a time-ordered queue inside the engine and are handled at the right tick.
- **Experiment hooks** (from ARGoS): optional Python code called each step, apart from the controller. It can inject events or measure extra things without touching controller code.

## 4. Physics, version 1 (2D)

Each drone is a disk: position, velocity, heading, radius, mass, battery.

- **Two command types.** Velocity (multicopter style): followed with **limited acceleration** and **limited top speed**, like a real flight controller would. Speed + turn rate (fixed-wing style, needed by formation laws like Justh-Krishnaprasad): drone keeps its speed within limits and turns at the asked rate, capped by a max turn rate. The drone type in the scenario says which commands it accepts.
- Forces: drag, wind (steady + gusts).
- **Model versions.** The scenario key `model` (1 to 4, default 2; model 3 is §4a, model 4 is §4b) picks the physics and draw rules. Model 1 is the first engine and must stay byte-identical (pinned hashes, proved by tests that force `"model": 1`). Found scenarios and bench-1 stay on model 1. The model is part of the snapshot.
- **Wind and battery, model 2.** The command is still a ground-velocity setpoint. The inner loop is `t = clamp(cmd, max_speed*motor)`, `air = v - wind`, `a = clamp((t - v)/response_time + air*drag, max_accel*motor)`, `v += (a - air*drag)*dt`, then the airspeed `v - wind` is capped at `max_speed`. Light wind is rejected, wind beyond the thrust authority or beyond `max_speed` pushes the drone off course. Battery drains from `|v - wind|^2` (velocity drones) or the speed through the air (turn drones), so a hover in wind costs battery. Model 1 only felt wind through drag.
- **Turn drones** may have `max_bank`: the turn rate is also capped at `9.81 * tan(max_bank) / max(speed, 0.1)`, a coordinated turn.
- **Collisions:** drone-drone (disks), drone-obstacle (rectangles and polygons), world edges. A collision creates an event. By default the drone is marked crashed and stops.
- **Battery:** drains with a hover baseline + more at higher speed. Empty battery = drone lands (removed from play), with an event.
- **Integration:** semi-implicit Euler (stable and cheap at a fixed step).
- **Collision checks:** a uniform grid finds nearby pairs first (broad phase), then exact disk/shape tests (narrow phase). The same grid answers "who is near me" for neighbour sensing and radio range.
- **Data layout:** drone data stored as arrays of fields (all x's together, all y's together), which is fast for big fleets.
- Own small vector math (2D, plus a tiny 3D vector for model 3), no libraries.

Upgrade path, one step at a time: 2.5D (altitude added, done as model 3, §4a) → full 3D body → motor thrust commands (decision: velocity first, thrust later).

## 4a. Physics, model 3 (3D)

Opt-in with `"model": 3`; models 1 and 2 are untouched. Code: `core/src/world3.cpp`, the rest in `world.cpp`.

**Drone model.** A point mass with a thrust vector, a tilt limit and first-order lags. No rotors, no body attitude: this is the cheap end of the trade-off Flightmare and Aerial Gym describe ([Flightmare](https://arxiv.org/abs/2009.00563), 2020, and [Aerial Gym Simulator](https://arxiv.org/abs/2503.01471), 2025). It is enough for swarm and defence algorithms, not for flight-controller tuning. `z` is up, the ground is `z = 0`, gravity 9.81.

Each physics tick, for a multicopter (`fly_multicopter`):

1. **Wanted acceleration.** The velocity setpoint `(vx, vy, vz)` becomes an acceleration with model 2's rule: `(target - v) / response_time + air * drag`, clamped to `max_accel`. Horizontal airspeed is capped at `max_speed`; `vz` is clamped to `[-max_descent, max_climb]`. The vertical axis has its own drag term through the air (velocity minus wind, wind may have a `wz`).
2. **Thrust vector** per unit mass `f = a + g·ẑ`. The tilt (angle between `f` and vertical) is capped at `max_tilt` by shrinking the horizontal part; the size `|f|` is capped at `thrust_ratio · g · motor` by shrinking the horizontal part first, then the vertical one. So altitude outranks speed. `f_z` is never negative: a drone can only cut thrust, not push itself down.
3. **Lag.** The size of the thrust follows its wanted value as a first-order lag (`motor_tau_up` when rising, `motor_tau_down` when falling) and its direction follows with `tilt_tau`. Applied thrust is the lagged one; with all three at 0 it is the wanted one. This is why a plain `vz = 0` holds the climb rate and does not pin the height: a turn or a gust takes thrust away for a moment and the height wanders. True height-hold needs a loop on the barometer (the controllers' job).
4. **Motion** is `f - g·ẑ` minus drag, semi-implicit Euler like the 2D models. Horizontal airspeed is capped again after the step.
5. **Battery** drain is model 2's hover drain × `(|f| / g)^1.5`: hover costs what it costs on model 2, climbing and fighting wind cost more.

A turn drone keeps its 2D flight (`fly_turn3`) and gets a climb rate through the air, lagged by `response_time` and limited by `max_accel` and the climb limits.

**Faults.** `drone_failure` sets thrust to 0 (`cut_motors`); the drone then falls (`fall`: gravity and drag only) and crashes on the ground or a top. `motor_weak` scales `thrust_ratio`, so below 1.0 the drone cannot hold altitude.

**Ground, ceiling and tops (`touch_surfaces`).** Reaching `z = 0`, or coming down onto an obstacle's `z1` inside its footprint (with collisions on), going faster than `crash_speed` is a crash: `AW_EV_COLLISION` with value 3 (ground), then the drone is lost. Slower is a rest: `z` is set to the surface (plus the drone's radius, for a top), `vz` cannot be negative, and while the thrust is below hover the drone has no horizontal motion either. The ceiling is an edge (collision value 0).

**Obstacles and zones are prisms.** Every 2D shape (rect, polygon) is pulled up from `z0` to `z1` (defaults 0 and the ceiling; with neither key an obstacle is as tall as the world, which is the 2D behaviour exactly). Wind, radio and jamming zones take the same `z0`/`z1`. The broad phase stays the 2D grid on x, y, and the height check comes after it.

**Drone shape.** A vertical cylinder, radius `radius` and half-height `radius`, so every test stays exact and cheap:
- drone vs obstacle: today's 2D overlap test, and the height ranges overlap;
- drone vs drone: horizontal distance < r1 + r2 and |dz| < r1 + r2.

**3D sensors.**
- *GPS* gets a z reading with its own noise and drift (`position_noise_z`, `position_drift_z`, default 1.5× the horizontal ones). Rate and dropout are shared.
- *Velocity* gets vz, with the same noise and bias rule.
- *Barometer* (`altitude`, flag `AW_OBS_ALTITUDE`): the truth plus noise (`baro_noise`) and a random-walk drift (`baro_drift`), fresh every control step. The fault `baro_drift` grows the error; the override `perfect_altitude` removes noise, drift and the GPS z error.
- *Range finder* is a multi-row lidar (as Gazebo's lidar): the horizontal fan is row 0, extra rows (`range_rows`) are the same beams tilted by an elevation, and `range_down` / `range_up` add one beam straight down or up. Beams hit the ground, the ceiling, and obstacle sides, tops and undersides (an exact ray against the pulled-up shape). Beam order: row by row, then down, then up.
- *Neighbours, radio and the ground link* use 3D distance. The neighbour reading adds `dz`, `dvz`; the ground station has an optional `z`.
- *Random draws* are keyed as on model 2 (§5). The new draws have their own stream keys, so they never shift an existing one.

**Pinned.** Model 3 flights have their own pinned hashes (`kModel3` in `core/tests/test_unchanged.cpp`, over the `*3` structs), Windows only, next to the model 1 and model 2 ones. The goal for flat flights is that a scenario at one altitude behaves as on model 2.

## 4b. Physics, model 4 (rotors)

Spec: `docs/model4.md`. Opt-in with `"model": 4`; models 1 to 3 are untouched. Code: `core/src/world4.cpp`
(body, rotors, controller, air, battery) and `core/src/contact4.cpp`.

- A rigid body on 4, 6 or 8 rotors. Each physics tick is split into substeps (default 4). The built-in flight
  controller runs in every substep and sees the true state; sensors feed the user's controller only.
- World angular momentum is what is integrated, so a body that spins without outside torque keeps it exactly.
- Every function that is not `+ - * /` or a square root comes from `core/src/pmath.h`. That is what makes runs the same on
  other systems. Shared code (random numbers, sensors, radio) takes its functions from a small `Maths` object that picks the
  system's library for models 1 to 3 and `pmath.h` for model 4.
- Bodies touch the ground and tops at points (feet and rotor tips), and walls and each other as balls.

## 5. Sensors and radio

Decision: controllers get **sensor readings only**. Cheat mode adds the exact truth, and runs made in cheat mode are marked so they're never compared with fair runs.

| Sensor | Gives | Can go wrong |
|---|---|---|
| Position (GPS-like) | x, y | jitter **plus slowly drifting error** (Gauss-Markov, from Beard & McLain), slower update rate, dropout |
| Velocity | vx, vy | noise, bias |
| Compass | heading | noise, drift |
| Range finder | distances along N rays (like a simple lidar) | realistic beam model (Probabilistic Robotics): noisy hit, short reading, max-range miss, random junk; dead beams |
| Neighbours | relative position, velocity and heading of nearby drones (needed by ORCA, flocking, formation laws) | range limit, noise, missed detections |
| Battery | % left | none, at first |
| Radio | messages from other drones | range limit, lost packets, delay |

- Each sensor has: noise level, update rate, delay. Set per drone type in the scenario.
- **Model 3 adds** a z to the position reading (own noise and drift), a vz to the velocity reading, a barometer (`altitude`), range-finder rows at other elevations plus a down and an up beam, and 3D distances for neighbours, radio and the ground link. Details in §4a.
- Every drone and sensor gets its **own random stream** from the seed. Adding a drone doesn't change the noise other drones see.
- **Keyed draws (model 2).** Draws that depended on the trajectory (neighbour miss and noise, radio delivery, ground link loss, random-fault chance, the `"any"` pick) are a hash of a key instead: `keyed(seed, stream, a, b, tick, k)`, a chain of `splitmix64`. Keys use drone ids and the step, so two controllers on one seed get the same luck for the same pair at the same step, and common random numbers stay paired. The table of streams is a comment in `core/src/rng.h`. Position, velocity, heading, gust, drift and range draws stay per-drone streams, because they are drawn every tick whatever the trajectory is.
- **Radio:** a drone can send small messages. Others within range receive them, maybe late, maybe not at all. A fleet controller talks to drones through a ground-station link with the same model. This is how per-drone controllers cooperate.

## 6. Hard conditions and failures

Set in the scenario, either at a fixed time or randomly with a chance per second.

| Kind | Examples |
|---|---|
| Weather | steady wind, gusts, wind zones |
| Sensor faults | more noise, GPS dropout, GPS jump (offset with the valid flag still set: multipath), compass drift, dead range beam, range burst (three beams read a fraction of the true distance: a ghost obstacle) |
| Radio faults | link loss, more packet loss, more delay, jamming zone |
| Drone faults | weak motor (lower speed/acceleration), sudden failure, fast battery drain |

```json
{ "at": 12.0, "drone": 3, "fault": "gps_dropout", "duration": 5.0 }
{ "chance_per_s": 0.01, "drone": "any", "fault": "motor_weak", "strength": 0.5 }
```

Every injected fault is an event in the recording, so the viewer can show "this is when it started going wrong".

## 7. Scenario files

JSON (no extra libraries). Python can also build a scenario in code and hand it over as a dict.

Contains: name, format version, world size, obstacles, drone types (limits, sensors), drones (type, start), mission (waypoints, areas to search, formation...), conditions, faults, control rate, end conditions (time limit, mission done, all drones down).

Every scenario also states **pass/fail rules** (e.g. "all waypoints reached, zero collisions, within 120 s"), so a run gives a clear verdict and not only numbers.

- Rules can use **numbers and probabilities**, not only yes/no: "never closer than 2 m", "reaches the goal in ≥ 95% of seeds" (checked across an experiment).
- Rules are **checked live** during the run (runtime monitors). A hard violation (e.g. crash) can end the run early and is logged as an event at the exact moment.
- Scenarios are **tagged**: mission type (path, distribution, coverage), offline/online planning, static/dynamic world. Lets results be grouped the way the research literature groups them.

## 8. Controller API (Python)

Decision: both styles, user picks per experiment.

```python
class DroneController:           # one copy per drone
    def reset(self, drone_id, info): ...
    def step(self, obs):          # obs: own sensors + received radio messages
        return Command.velocity(vx, vy, messages=[...])   # or Command.turn(speed, turn_rate)

class FleetController:           # one for the whole fleet
    def reset(self, info): ...
    def step(self, fleet_obs):    # dict: drone_id -> obs
        return {drone_id: Command(...), ...}
```

- The runner times each `step` call. Slow algorithms show up in the metrics.
- If a controller throws an error, the run stops cleanly and the error is recorded.

## 9. Recording format

```
runs/2026-11-28_1530_search-wind_greedy_s7/
  meta.json      scenario, seed, controller name, engine + API version, git commit, cheat flag
  frames.jsonl   one line per control step: time, true state, commands (observations optional)
  events.jsonl   collisions, faults, goals reached, drones lost, controller errors
  metrics.json   results of the run
```

**3D runs (model 3).** `meta.json` gets `"dims": 3`; models 1 and 2 leave the key out, so their files stay byte-identical. Rows are wider: truth `[id, status, x, y, z, vx, vy, vz, heading, tilt(, battery)]`, obs `[id, flags, x, y, z, vx, vy, vz, heading, altitude]`. `cmd` rows are unchanged. Anything that reads frames (the viewer, `mcap.py`) checks `dims` first.

JSON lines first (easy to read and debug). Binary later only if runs get too big. Every file carries a **format version**, so old runs still open after the format changes.

## 10. Metrics and experiments

Per run: pass/fail, mission success, time to finish, collisions, closest approach between drones, path length, energy used, drones lost, area covered (for search missions), radio messages, controller time per step.

An experiment runs scenarios × controllers × seeds, in parallel processes, then writes a table per controller with averages and **95% confidence intervals**. "Algorithm A beats B" needs many seeds, not one lucky run.

**Standard benchmark set:** AEROWEAVE ships a fixed set of benchmark scenarios (with fixed seed lists), so results from different algorithms, or different people, can be compared directly. Two surveys (Rahman, Sarkar and Lutui, *A Survey on Multi-UAV Path Planning*, and Li, Li, Zhang and Meng, *A Comprehensive Review of Path-Planning Algorithms for Multi-UAV Swarms*, both Drones 2025) say the field lacks exactly this.

**Test thoroughness report:** each experiment lists which conditions, fault types and mission tags it actually covered, and which it didn't.

**Compute budget (optional):** a limit on controller time per step, to mimic a weak onboard computer. Going over is logged, or counts as a missed step.

**Sensitivity mode:** an experiment can run once per preset (`default`, `mild` = sensor and radio settings x 0.5, `harsh` = x 2, `correlated` = random `gps_jump` and `range_burst` faults) on the same seeds, and report whether its rules and paired comparisons give the same answer under all of them. Presets are plain functions on the scenario dict (`presets.py`), so the engine knows nothing about them. The benchmark set is split into tiers (open-air, obstacles) so a controller without obstacle avoidance does not hide behind the open-air average.

**Same seeds for everyone** (common random numbers, from Law): every controller in an experiment gets the same seed list, so they face the same wind, noise and faults. Differences then come from the algorithms, not luck.

## 11. Viewer

One file, `viewer/index.html`, no build step, no server needed. Open a run folder with the browser's folder picker.

- 2D canvas: map, obstacles, drones, trails, wind arrows, optional sensor rays and radio links.
- Timeline slider, play/pause, speed, event markers on the timeline (click to jump).
- Click a drone: its sensors, commands, battery over time. "What it saw" vs "what was true".
- Charts: simple line charts drawn on canvas.
- Compare: two runs side by side or overlaid, plus the experiment results table.
- Test hook: with `?test=1` the page collects errors and writes a JSON `<pre id="aw-test">`. Headless Chrome reads it in `tests/test_viewer.py`.
- MCAP export (`python/aeroweave/mcap.py`): a run folder becomes an MCAP file for Foxglove. Standard library only (`zlib.crc32`), chunked without compression, with message indexes and a summary section. Channels `/scene`, `/drones`, `/events` use Foxglove's JSON schemas; `/aeroweave/frame` holds the raw frame line. Rerun cannot read it: its MCAP import takes Foxglove messages only as Protobuf.

**3D view (P1, `viewer/view3d.js`).** A run with `"dims": 3` gets a Top / 3D switch on each map. Top is the 2D canvas above. 3D is plain WebGL2 with no library, in its own classic script (`<script src>`, not a module), so the page still opens from disk. Design:
- The page is `index.html`, `viewer.css` and the plain scripts in `viewer/js/`, loaded in order (split 2026-12-22, only moved: `base`, then one file per part of the page, `start` last).
- The scripts in `js/` decide what to draw (colours, states, which layers are on, the scene of obstacles and zones); `view3d.js` only draws it and moves the camera. Each map owns two stacked canvases: a WebGL one for the world and a 2D one on top for what has a fixed size on screen (labels, state rings, crosses), so those stay sharp and cheap.
- One orbit camera is shared by all views, so two compared runs turn and zoom together. Drag turns, wheel zooms, right-drag or Shift-drag pans; double-click or Reset view returns to a start view fitted to the world box (footprint, content height).
- Drones are spheres drawn **instanced in one draw call** (position, radius, colour, and a flag for the half-open look of the second run in an overlay compare, per instance), with a minimum on-screen size, plus a thin line down to the ground. 1000 drones stay at a smooth frame rate.
- Obstacles are prisms (footprint from `z0` to `z1`) with directional shading; the see-through switch draws them as faint faces. Zones are faint volumes. Trails are line vertices with a cap (`TRAIL_LIMIT`), longer runs get coarser trails. Picking projects the drones to the screen: the front-most drone under the click, else the nearest within a few pixels.
- It fits into the shared parts: timeline, charts, panels, selection, themes and compare mode all stay on the 2D side of the page. Without WebGL2 the 3D button is disabled with a note, and a run without `dims` never shows the switch.

Replay screen layout: left = fleet list (only visible rows exist, so 1000 drones stay fast) and layer switches; centre = map with zoom, pan, fit and follow, charts below; right = inspector with Run, Drone and Failure tabs; bottom = fault lanes, timeline, controls and the filterable events list. Panel and layer choices are kept in `localStorage`. The map draws background and drones every frame; paths and trails are cached on canvases that are only shifted while the camera moves, then redrawn. When served over http, `?open=<folder>[&compare=<run>]` loads folders through the server's directory listing (`python -m http.server`).

## 12. Testing

- **Repeatability test:** same inputs run twice must give identical files (hash compare).
- **C++ tests:** small built-in test runner (no libraries) for physics: speed and acceleration limits, collisions, battery.
- **Python tests:** `unittest` (standard library) for the runner, recorder, scenario loader.
- **Golden runs:** a few saved runs. If a change alters them, the test says so, and we check whether the change was intended. Frame and truth hashes are pinned in C++ and Python, for model 1 (the old values, unchanged) and model 2. Model 3 has its own pinned C++ hashes over the `*3` structs (Windows only).
- **CI** (GitHub Actions): Windows builds and tests with the pinned hashes enforced. Linux builds the `.so` and sets `AW_HASH_REPORT=1`, so a hash mismatch is printed as `HASH-MISMATCH` and listed in the job summary instead of failing: byte-identical runs are promised for one platform only (§14). Linux also measures coverage (`build.ps1 -Coverage`, `coverage` for Python). `AW_FAST=1` skips the slowest tests.
- **Viewer tests:** headless Chrome loads small fixture folders (`tests/fixtures/viewer/`) and the page must report no errors and all expected elements.

## 13. Targets

- M1: one drone, faster than real time by far.
- M3: 100 drones at 50 Hz control, at least 20× real time on this PC (with a simple fleet controller).
- Engine step for 100 drones: well under 1 ms.

## 14. Repeatability rules

So the same seed always gives the same run:
- Fixed timestep. No wall-clock time inside the engine.
- The world step is single-threaded. Speed comes from running many worlds in parallel processes.
- Random numbers only from our own seeded generator (one stream per drone and per sensor), never `rand()` or the clock.
- Never loop over unordered containers where order changes results. Drones are always processed in id order.
- **Tie-break rule:** events that fall on the same tick are always handled in the same order: time, then event-type priority, then drone id. The goal is strong determinism: every step identical, not only the end result (Wiśniewski, Grobelna and Karatkevich, *Determinism in Cyber-Physical Systems Specified by Interpreted Petri Nets*).
- No `-ffast-math` or other flags that let the compiler reorder float math (`-ffp-contract=off` too, also on Linux).
- Models 1 to 3: byte-identical runs hold for one binary on one platform. Windows is the reference; Linux parity is reported by CI, not promised, because they use the system's maths library.
- Model 4 uses its own maths functions (`core/src/pmath.h`). Its runs are checked to be the same on Windows, on Linux and in browsers.
- Every run records engine version, API version, git commit and compiler, so a result can be traced back.

## 15. Risks

| Risk | Plan |
|---|---|
| Python too slow with many per-drone controllers | Whole-fleet calls (section 2); measure early in M3; move hot parts to C++ if needed |
| Too much scope | Each milestone ends with something working; "Later" list stays later |
| 2D physics too simple for real use | Interface hides the engine, so a better model or another engine can replace it |
| Interface fits only our engine | Write a tiny second "toy" engine in pure Python behind the same `Engine` class in M3, to prove it's really swappable |

## 16. Find failures (M7)

Idea from AmbieGen (Humeniuk, Khomh and Antoniol, 2023): let AEROWEAVE hunt for the situations that break an algorithm.

- **What gets searched:** a list of numbers that changes a base scenario: wind strength and direction, fault types and times, obstacle positions and sizes, radio loss. Each setting has a min and max set by the user.
- **Two goals at once:** the run should go **badly** (fail the pass/fail rules, or score low) and be **new** (different from failures already found). Without the second goal the search finds the same failure over and over.
- **Search:** our own small genetic search (no libraries). Always also run plain random search with the same budget, as the baseline to beat.
- **Cheap first, then real:** screen candidates with short or low-detail runs, then re-run the worst ones in full with several seeds to confirm they really fail.
- **Output:** the worst confirmed cases are saved as new scenario files and show up in the viewer, so a failure can be replayed and studied (M6).
- Uses snapshot/restore (§2) and the parallel batch runner (§10).
