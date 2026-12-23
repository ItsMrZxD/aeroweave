# External system-under-test bridge: PX4 and ArduPilot

Status: **experimental, post-release. Specified here, not built.** Nothing in AEROWEAVE
talks to PX4 or ArduPilot today, and no claim in the assurance layer is about either.

## What it would be

An adapter that lets an external autopilot, running in software on the same PC, be the
controller of a drone in an AEROWEAVE scenario, so that the assurance layer (specs,
fault schedules, falsification, regression gating, evidence bundles) can be applied to
it. It is Python on the controller side of the engine interface: no change to `core/`,
no C API bump.

| Adapter | Link | Autopilot to simulator | Simulator to autopilot |
|---|---|---|---|
| PX4 | MAVLink, simulator API over TCP | `HIL_ACTUATOR_CONTROLS` | `HIL_SENSOR`, `HIL_GPS`, `HIL_STATE_QUATERNION` |
| ArduPilot | SITL "JSON" interface over UDP | binary servo (PWM) packet with a frame counter | JSON state: timestamp, IMU, position, attitude, velocity |

Message names and ports must be checked against the autopilot version that is pinned
when this is built.

Software-in-the-loop only. No radio link to a vehicle, no hardware, no flight.

## The open problem: motor commands

This was written before engine model 4. Model 4 has rotors and takes motor levels
(`Command.motors`, 4 rotors), so a third way is open now: let the autopilot drive it. That is
not tried, and its torques are its weakest part (see the guide). What follows holds for models 1 to 3.

Both autopilots command motors. Models 1 to 3 take velocity or turn commands for a point
mass (model 3 adds a thrust vector, not rotors). Two ways around it, neither free:

1. **Outer loop only.** The autopilot is used for what it decides (offboard velocity
   setpoints) and the engine does the flying. Simple, but its inner control loops and
   estimator are then not under test, and the results must say so.
2. **A motor-level plant in the adapter.** Rotor forces computed in Python, feeding the
   autopilot's sensors. The engine then no longer flies that drone, so engine results
   and bridge results are not comparable, and the plant needs its own validation.

Which one is chosen decides what a claim from the bridge means. It must be decided, and
written into every claim's `does_not_cover`, before any code.

## Go / no-go: lockstep reproducibility

This is the only criterion for shipping the bridge. It is pass or fail.

**Lockstep.** The simulator and the autopilot advance together: the simulator sends the
state for step N and does not go on until the answer for step N has arrived. Neither
side reads the wall clock to decide anything. A missing answer ends the run as an error;
it is never replaced by the previous command.

**Reproducibility.** For one autopilot build, parameter file, engine binary, scenario,
fault schedule and seed, at least 5 runs, each with a **freshly started autopilot
process**, give byte-identical `frames.jsonl`, `events.jsonl` and recorded command
stream. That is D0 by `qualify_runs()` (guide section 13). It must hold:

- on an idle PC and on a fully loaded one,
- for a nominal scenario and for one with each fault type in the profile,
- on two separate days.

**Go:** every case is D0. **No-go:** anything else, including D1 and D2. A bridge that
is only nearly reproducible would give evidence bundles that cannot be flown again, so it
is not shipped, and the finding is written down instead.

D0 is a statement about one PC and one toolchain (see `docs/p5-findings.md`). The bridge
claims nothing more.

## Order of work, when it is taken up

1. Spike: one autopilot (ArduPilot JSON is the smaller surface), one drone, no faults.
2. Run the gate. Stop here if it fails.
3. Fault schedules mapped to the sensor messages; run the gate again.
4. Adapter identity in the bundle: autopilot version, build hash, parameter file hash.
5. Only then a second autopilot.
