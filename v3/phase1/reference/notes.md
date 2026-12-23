# Model 4 reference: state on 2026-12-21

A second implementation of engine model 4 in plain Python (standard library), written only from
docs/model4.md (sections 1 to 8, amendments 1 to 30). Whoever wrote it did not read
core/ or tests/: its value is that it is independent.

## What is here

| File | What it is |
|---|---|
| reference.py | the model: `World`, and `fly(scenario, commands, seconds)` for 50 Hz trajectories |
| test_reference.py | 83 unit tests |
| checks.py | pass marks 3 to 10, the contact rules (rows 16 and 20), and that no comparison flight is chaotic (rows 11) |
| flights.json | 16 comparison flights for pass mark 11 |
| run_engine.py | flies flights.json on the C++ engine through python/aeroweave |
| compare.py | engine against reference, per flight: position, attitude, rates; exit 1 above 1 mm |
| compare_forces.py | the engine's force function against this one (mark 13) |
| trial_disturbance.py | the trial behind amendment 13, kept to repeat it; not needed otherwise |

Run from the repository root:

    python -m unittest discover -s v3/phase1/reference
    python v3/phase1/reference/checks.py              (about 90 s with --findings)
    python v3/phase1/reference/checks.py --choices    (what each open reading moves)
    python v3/phase1/reference/run_engine.py
    python v3/phase1/reference/compare.py build/v3/reference/engine.json

`INTEGRAL_CONTROLLER` (the controller of amendment 6) is no longer needed: the engine agrees with
amendment 13 (amendment 23). The switch and trial_disturbance.py can be deleted.

Not modelled: solid cells (voxels), polygon obstacles, random faults (`chance_per_s`,
`"drone": "any"`).

## Pass marks (reference only, `checks.py`, 2026-12-21)

1 of 76 judged rows misses.

| Mark | Row | Number | Limit |
|---|---|---|---|
| 7 | Phantom, 8 m/s wind, 80 % of top speed into it | never settles, 25.5 % short (needs more than max_tilt) | settled in 5 s |

Mark 3: off 0.000 %. Mark 4: rotor speed within 0.0005 %, drift 0.022 mm. Mark 5: momentum
1.5e-12, energy 0.0033 %. Mark 6: 1.23, 1.07, 3.60, 4.17 cm (CF2, brushless, racer, Phantom; limit
5). Mark 7: 95 of 96. Mark 8: 15.59 g (4.5 to 18). Mark 9: 4.13, 5.83, 1.63, 1.71 turns/s, all
come down. Mark 10: spread 1.8 %, correlation 0.040.

Contact: 120 random drops all lie still (the last after 1.62 s) and none ends above its starting
energy. "Rise within one substep" (up to 1.12 mJ, at most 0.44 mm of height) is shown for
information only since amendment 20, which checks the start value instead.

## Against the engine

2026-12-22, engine part C: all 16 flights agree within 0.0005 mm over 10 s, after amendment 30 settled two
readings (torque estimate, mixer). The nine old flights are bit for bit what they were before amendments 24 to 29.

The seven new flights (the numbers in brackets are from a start moved by 1e-9 m, which shows little; `checks.py` now changes
the mass by 1e-9: at most 0.012 mm, in rotor-failure):

| Flight | What happens |
|---|---|
| slide-touchdown (1.0e-9 m) | touches at 2.8 s tilted 14 degrees, sliding 2.8 m/s, down at 2.7 m/s; comes to rest |
| roof-landing (1.0e-9 m) | lands on a 3 m rect, rests, takes off and moves on |
| wall-bump (1.0e-9 m) | hits a wall twice below crash speed, flies back |
| drone-bump (1.3e-8 m) | two Phantoms touch off-centre and fly apart |
| wall-crash (1.0e-9 m) | hits a wall at 1.67 s; the wreck falls and lies on its back |
| weak-damaged (1.0e-9 m) | rotor_damage 0.7 (1 to 7 s), motor_weak 0.8 (from 2 s) |
| tired-battery (1.0e-9 m) | 2 Wh, 0.06 ohm racer, velocity and motor commands; down to 12.65 V and 50 % |

No flight reaches a world edge or the ceiling, starts on the ground, has a failed drone or an empty
battery, or has two contacts in one tick.

## Open readings (look here if a flight disagrees)

`checks.py --choices`, largest difference in mm:

| Reading (chosen first) | Moves |
|---|---|
| expected rotor terms: `-s Jr dW/dt - w x h`, or exact momentum change (settled by amendment 21) | rotor-failure 565, others under 1 |
| bounce of a wall or drone hit judged by the touching points, or by the centres | wall-crash 245 |
| a bump holds the force estimate of the tick that has just moved, or not | wall-bump 6298, drone-bump 721 |
| ground effect over obstacle tops, or only over the ground | roof-landing 45 |
| wake thrust without the wake, or as last felt | nothing |

Other choices, each marked in the code:

1. Start: rotors at hover speed, estimates zero, wanted yaw = heading, command velocity 0. Feet are
   lifted by the same "not more than 1 cm below" rule, so a drone placed with `z` = a roof's height
   is not put on that roof.
2. One tick: faults, wind at each centre, wakes, battery, force estimate, velocity loop and yaw; per
   substep attitude, rates, mixer, motors, forces, velocity, position, rotation, ground and tops,
   rest rule, torque estimate; then obstacles, edges, drones, ceiling.
3. Rotation: turn half a step with the rate from the new L, take the rate there, turn the whole step
   with it.
4. Controller: rates `= 2 k_att sign(q_w) q_vec`; yaw weight scales the yaw error angle; rate limits
   per axis; the 2 rad/s limit slews the wanted yaw; in RATES and MOTORS the wanted yaw follows the
   heading; roll and pitch are cut together to max_tilt. Motor level: `min + level (top - min)`, top
   with voltage and motor_weak.
5. Mixer: yaw reduced only as far as needed; then the collective moves; then roll and pitch scale.
6. Air: the height profile applies to all of `steady`, not to zones or turbulence; no wake at
   s <= 0, smooth step from 40 D to 50 D. Ground effect takes the highest top not more than 1 cm
   above the rotor hub.
7. Contact with ground and tops: friction after the normal impulse with k along the sliding,
   "moving into it" judged at the current velocity, rest uses that substep's thrust.
8. A failed drone is in play until it touches: it feels and makes wakes and touches drones. First
   touch is the first substep with a point below its surface, or the first bump.
9. Bumps: all crashes are judged first, then impulses one by one (per drone obstacles in list order,
   edges, then drone pairs by id), with normals and depths taken before anything is moved. Friction
   after the normal impulse, with k along the sliding.
10. Centre inside an obstacle: the bottom face counts only if `z0` > 0; other obstacles do not make
    a face "not free".
11. Ceiling: a centre above it is put back, climb speed to 0, one event; not a bump, so the
    estimates are not held.
12. World edges: the ball within `radius` of the wall; a fast hit is a crash with collisions on.
13. An empty `battery` block counts as none. A `charge` key in it (not in the spec) sets the start.
14. "Longest arm" for the default radius is the hub distance.

## Known weaknesses of the model itself

- Downwash too strong (amendment 11): the lower Crazyflie keeps 42 % of its thrust at 13 cm and
  70 % at 62 cm (measured 65 % and 95 to 98 %).
- The force estimate reaches `max_accel m` for a moment under another Phantom 1 m above.
- With one blade gone and the motor turning (rotor_damage 0) the racer stays up, spinning.
- "No lasting wobble" in mark 7 is read here as tilt rates under 0.2 rad/s in the last 4 s.
