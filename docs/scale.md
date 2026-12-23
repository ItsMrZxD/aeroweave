# How fast AEROWEAVE is at 10, 100 and 1000 drones

Measured 2026-11-29 on an AMD Ryzen 5 5600 (6 cores, one used), 32 GB RAM,
Windows 11, g++ 16.2.0 `-O2 -ffp-contract=off`, Python 3.14.3. Medians of 3 runs.
The PC was in normal use, so expect about 10% either way.

## Engine alone (µs per control step)

`pwsh -NoProfile -File build.ps1 -Bench`. Every drone broadcasts every control
step (50 Hz), radio range 20 m, one drone per 100 m², neighbour sensor on. Time is
`aw_send` + `aw_step` + `aw_radio_outcomes`, no Python.

Both engine models (scenario key `"model"`; 2 is the default), measured together
on engine 0.2.0, medians of 3 runs. The bench has no wind and no faults.

| model | drones | `all` (default) | `no_out_of_range` | `off` | records per step: `all` / `no_out_of_range` / `off` |
|---:|---:|---:|---:|---:|---|
| 1 | 10 | 10.4 | 9.8 | 9.7 | 90 / 50 / 0 |
| 1 | 100 | 194 | 144 | 143 | 9,900 / 893 / 0 |
| 1 | 1000 | 10,747 | 1,819 | 1,766 | 998,962 / 10,716 / 0 |
| 2 | 10 | 10.6 | 10.5 | 10.3 | 90 / 50 / 0 |
| 2 | 100 | 203 | 156 | 154 | 9,900 / 893 / 0 |
| 2 | 1000 | 10,711 | 1,952 | 1,911 | 998,962 / 10,716 / 0 |

Model 2 costs about 7-8% more at 1000 drones once outcome records are not the main
cost (nothing measurable at `all`): its keyed random draws hash a key for every
draw. With wind, range finders, faults, jamming and a ground station (100 drones,
`all`) it is 419 µs on model 1 and 436 µs on model 2 (+4%).

At 1000 drones, listing the out-of-range receivers costs about 80% of the engine's
time: about 5.5 ms to write the records and 3.3 ms to read them out, before Python
turns them into objects. `no_out_of_range` and `off` differ by less than the noise.

Levels are set with `world.set_outcome_detail(...)`; the flight is identical at
all three. `run()` has no argument for it, so a normal run records everything.

### Model 3 (3D)

Engine 0.3.0, measured 2026-11-30 on the same PC, all three models in the same
runs, medians of 3. Same bench: on model 3 the drones fly level at 5 m, in a
50 m high world, with the same obstacles (full height). Models 1 and 2 came out
within 12% of the table above, so compare rows within this table.

| drones | outcome detail | model 2 | model 3 | ratio | target |
|---:|---|---:|---:|---:|---:|
| 10 | `all` | 10.7 | 16.6 | 1.55 | - |
| 10 | `no_out_of_range` | 10.6 | 16.4 | 1.55 | - |
| 10 | `off` | 10.4 | 16.2 | 1.56 | - |
| 100 | `all` | 201 | 265 | 1.32 | 1.5 |
| 100 | `no_out_of_range` | 159 | 219 | 1.38 | 1.5 |
| 100 | `off` | 155 | 218 | 1.41 | 1.5 |
| 1000 | `all` | 9,660 | 10,323 | 1.07 | 2 |
| 1000 | `no_out_of_range` | 1,949 | 2,623 | 1.35 | 2 |
| 1000 | `off` | 1,926 | 2,589 | 1.34 | 2 |
| 100, with wind, 16 beams, faults and ground station | `all` | 458 | 626 | 1.37 | 1.5 |

Both targets are met. The extra time is the third axis, the thrust model and its
lag in every physics tick, and the height sensors' keyed draws. In the last row
`motor_weak` has strength 0.8 on model 3 (0.5 on models 1 and 2): at 0.5 a 3D
drone has no thrust to spare, and in this bench some end up on the ground.

### Model 4 (rotors)

Engine 0.4.0, 100 drones in still air, paired with model 3 in the same run: a step costs
**2.85 times** as much as on model 3 (5 to 95 %: 2.81 to 2.93). With turbulence it is 3.2 times. The
extra time is four substeps a tick, each with its rotors, attitude control and contact.

## Whole runs (wall seconds per simulated second)

`run()` with a Python controller, C++ engine, 50 Hz, neighbour sensor on (range
8 m), drones 5 m apart all flying the same way, so none crashes. These controllers
send no radio messages, so the outcome detail level makes no difference here.
Below 1 is faster than real time.

| controller | drones | recording (default) | `record=False` |
|---|---:|---:|---:|
| go_to_waypoint | 10 | 0.021 | 0.016 |
| go_to_waypoint | 100 | 0.155 | 0.137 |
| go_to_waypoint | 1000 | 2.77 | 2.48 |
| orca | 10 | 0.026 | 0.022 |
| orca | 100 | 0.218 | 0.199 |
| orca | 1000 | 3.50 | 3.18 |

The controller itself is a small part at 1000 drones: about 1.5 ms per step for
go_to_waypoint (0.07 s per simulated second) and 16 ms for orca (0.8 s). Most of
the rest is the Python work around each step.

### Model 1 and model 2

Engine 0.2.0, medians of 3 runs, no collisions. Scene: neighbour sensor range 8 m,
drones 5 m apart, each with one waypoint 150 m ahead; 20, 10 and 3 simulated
seconds for 10, 100 and 1000 drones. This is not the script behind the table
above, so compare rows within this table only.

| controller | drones | model 1, recording | model 2, recording | model 1, `record=False` | model 2, `record=False` |
|---|---:|---:|---:|---:|---:|
| go_to_waypoint | 10 | 0.025 | 0.025 | 0.023 | 0.022 |
| go_to_waypoint | 100 | 0.137 | 0.135 | 0.113 | 0.116 |
| go_to_waypoint | 1000 | 0.955 | 0.954 | 0.726 | 0.735 |
| orca | 10 | 0.030 | 0.031 | 0.027 | 0.027 |
| orca | 100 | 0.206 | 0.203 | 0.180 | 0.182 |
| orca | 1000 | 1.84 | 1.72 | 1.59 | 1.56 |

In whole runs the two models cannot be told apart.

