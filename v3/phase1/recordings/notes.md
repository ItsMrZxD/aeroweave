# Pass mark 13: model 4 against recorded flights

## Rules, written down before any fitting

**The split.** NeuroBEM tuning folder only.
- A flight is the timestamp in the file name. Segments of one flight stay together.
- Flights that have a segment in the authors' test set (`testset.txt`) are left out
  completely, although their other segments lie in the tuning folder: amendment 4
  says tuning may use only the other flights.
- The remaining flights, sorted by name and numbered from 0: number % 3 == 2 is
  validation, the others are fit.
- Nano-drone: a file is a flight. Run 4 of each manoeuvre validates, runs 1 to 3 fit.
  `data/test` (melon) is only for `--final`.

**What is fitted.** Model 4: kT, p, kd, kh and the three drag areas (seven numbers,
none below zero; mass, geometry, kM and Jr stay as published). Model 3's law: thrust
coefficient and drag, on the same samples. Thrust only: the coefficient.

**What is frozen for the final run.** Validation shows how well a fit carries over to
other flights. The frozen numbers are then refitted on fit and validation flights
together, the same for every model. The judged pair is model 4 fitted against model 3
fitted. No number is changed after `--final`.

**The error** is amendment 4's, on every sample as recorded (no time shifts).

Everything below was added after the fitting.

## How to run

From the repository root. Python only, 5 processes. `-I` because the data is downloaded.

    python -I v3/phase1/recordings/compare_neurobem.py --conventions   # 45 s
    python -I v3/phase1/recordings/fit.py                              # writes fitted.json, 2.5 min
    python -I v3/phase1/recordings/fit.py --hold-p                     # check only, see "p" below
    python -I v3/phase1/recordings/compare_neurobem.py                 # tuning tables, 2 min
    python -I v3/phase1/recordings/compare_nano.py                     # 4 min
    python -I v3/phase1/recordings/compare_neurobem.py --rehearse      # final code path on validation
    python -I v3/phase1/recordings/test_recordings.py                  # made-up data only

**The one final run (pass mark 13), done 2026-12-21, cannot be repeated:**

    python -I v3/phase1/recordings/compare_neurobem.py --final

It checks that the exam folder holds exactly the 13 listed segments, writes `final.lock`,
prints the table beside the authors' numbers and stores `final_neurobem.txt` and `.json`
here. A second run is refused. It needs only `fitted.json` and the data. If the forces in
`reference.py` have changed since the fit, it refuses before the lock: run `fit.py` again.
The nano test flights are a separate one-time run (not part of mark 13, about 3 min):
`python -I v3/phase1/recordings/compare_nano.py --final`.

The exam folder and `nano/data/test` were opened by the final runs only, after the numbers
were committed (`62d7a4c`).

## Results of the final runs

NeuroBEM, the authors' 13 test segments, 215,829 samples:

| model | Fxy N | Fz N | F N |
|---|---|---|---|
| model 3 law, preset | 1.054 | 1.486 | 1.215 |
| **model 3 law, fitted** | 0.506 | 1.198 | **0.805** |
| model 4, preset (published numbers) | 0.729 | 0.935 | 0.804 |
| **model 4, fitted** | 0.396 | 0.901 | **0.613** |

**Mark 13 passes: 23.9 % lower than model 3**, and lower on each of the 13 segments. Model 4
with published numbers only equals the fitted model 3. The authors' own results on the same
segments: rotors only 1.486, blade element model 0.982, polynomial fit 0.606, with a neural
network 0.335. Their "predict zero" is 7.964 and ours 8.105, so their data was prepared a little
differently: read those as neighbours, not as a race. **Torque is bad**: 0.088 Nm against 0.024
for predicting none.

Nano-drone, 3 test flights (not judged): force 0.0092 N for model 4 fitted, 0.0096 for model 3
fitted; position after 0.5 s 0.106 m for both with the recorded turning, 0.71 m when model 4's
own torques turn the drone.

## Conventions, from the data (every 4th tuning file, 467,554 samples)

| question | finding | evidence (RMS residual, right reading against next best) |
|---|---|---|
| velocity | body axes | d(pos)/dt: 0.015 m/s as R v, 7.9 as world axes |
| quaternion | x y z w, body to world | dq/dt: 0.078 against 1.07 |
| body rates | body axes | same test |
| `acc` | specific force, gravity included | 1.22 m/s^2 against 9.8; 9.78 at hover |
| `dmot` | central difference of `mot` | residual 0 |
| motors | file order back right, front right, back left, front left | signs of roll and pitch torque against W_i^2; roll/pitch lever ratio 1.5 = 0.116/0.078, so the preset's arm orientation is right |
| spin | front left and back right clockwise | sign of yaw torque; **mirrored against model 4's rotor 0**, the scripts flip the rotors' torques about z (forces are not affected) |
| time | not shifted | roll and pitch torque line up with the motors within 5 ms; vertical force leads them by about 25 ms (correlation 0.879 against 0.847 at 0) |

Nano (`compare_nano.py` header): columns are t, position, quaternion, velocity, rates,
**motors 14 to 17**, specific force. Velocity is world axes, quaternion x y z w, spins mirrored in the same way.

## Split as it came out

55 flights (139 segments) fit, 27 flights (77 segments) validate, 10 flights (18 segments)
left out because they also have a test segment. Nano: 9 files fit, 3 validate.

## Validation flights (numbers fitted on the fit flights), 512,267 samples

| model | Fxy N | Fz N | F N | Mxy Nm | Mz Nm | M Nm |
|---|---|---|---|---|---|---|
| predict zero | 1.060 | 12.665 | 7.363 | 0.026 | 0.0075 | 0.022 |
| thrust only, published kT | 1.060 | 1.303 | 1.147 | | | |
| thrust only, kT fitted | 1.060 | 1.281 | 1.138 | | | |
| model 3 law, preset | 0.811 | 1.173 | 0.947 | | | |
| **model 3 law, fitted** | 0.435 | 0.909 | **0.634** | | | |
| model 4, preset | 0.621 | 0.851 | 0.706 | 0.096 | 0.0208 | 0.079 |
| **model 4, fitted** | 0.337 | 0.727 | **0.502** | 0.090 | 0.0206 | 0.074 |

Model 4 fitted is lower than model 3 fitted on 27 of 27 validation flights (21 % overall).
Model 4 as published (0.706) is **not** lower than fitted model 3 (0.634).
Units check: the authors' "predict zero" is 7.964 N on their test set, ours 7.36 to 7.87 on
tuning flights.

## Fitted against published (frozen: fit and validation flights together)

| number | racing published | racing fitted | nano published | nano fitted |
|---|---|---|---|---|
| kT, N/(rad/s)^2 | 1.563e-6 | 1.518e-6 | 3.72e-8 | 3.712e-8 |
| zero-thrust pitch p, m/rad | 0.024 | none (1e6) | 0.01 | 0.0174 |
| rotor drag kd | 5.7e-5 | 4.32e-5 | 1.2e-6 | 2.59e-6 |
| forward lift kh | 0.0025 | 0.0032 | 0.0006 | 0.0004 |
| drag area x y z, m^2 | 0.008 0.010 0.020 | 0.0003 0 0.078 | 0.0015 0.0015 0.005 | 0.0018 0.0003 0.0036 |
| model 3: kT, drag 1/s | 1.563e-6, 0.1 | 1.567e-6, 0.393 | 3.72e-8, 0.1 | 3.726e-8, 0.42 |

**p, the thing to decide about.** On the racing drone the fit removes the axial inflow term
(p infinite, at the bound) and gives the job to a vertical drag area four times the guess.
The two are hard to tell apart. With p held at 0.024 the validation error is 0.542 N (still
below model 3's 0.634) and Cz comes out at 0.0148. The frozen numbers follow the rule
written above (p free). They are for mark 13 and **should not go into the preset as they
are**: p sets how strongly downwash acts on the rotors, and infinite p means not at all.

## Where the error sits (model 4 fitted, validation)

- Speed: F 0.21 N below 2 m/s, 0.64 at 5 to 8, 0.99 at 12 to 16 (model 3: 0.26, 0.73, 1.59).
- Acceleration: 0.25 N near hover (7 to 12 m/s^2), 0.87 to 0.98 above 25, 1.04 below 7.
- Axis: vertical is twice the level error (0.73 against 0.34 N).
- Direction of flight, mean of measured minus model: vertical +0.7 to +1.4 N above 8 m/s
  forwards or backwards, -0.4 to -0.6 N above 6 m/s sideways. One isotropic lift term
  cannot give both.
- Time: taking the motor speeds later does not help model 4 (0.502 at 0, 0.508 at 10 ms).
- **Torque is bad.** Both model 4 rows have M at 3 to 4 times "predict zero" (the authors' quadratic model
  is the same, 0.087 against 0.029). A pitching moment that grows with forward speed (to
  0.25 Nm) and a rolling moment with sideways speed (to 0.18 Nm) are missing. Their signs
  fit the rear rotors losing thrust in the front rotors' wake, or blade flapping; these
  recordings cannot separate the two. The controller holds a motor difference against them,
  so sample by sample the model's torque is 8 to 12 times too steep (correlation 0.4), while
  quick changes correlate at 0.9.

## Nano-drone (supplementary)

Validation forces: model 4 fitted 0.0105 N, model 3 fitted 0.0105 N. **A tie**: below 3 m/s
there is nothing for the extra terms to do. Model 4 as published: 0.0122.

500 ms prediction, 13,749 start times:

| model | position m | velocity m/s | attitude rad |
|---|---|---|---|
| stay as you are | 0.430 | 0.966 | 0.254 |
| model 3 law fitted, rates held | 0.107 | 0.553 | 0.307 |
| model 4 fitted, rates held | 0.107 | 0.548 | 0.307 |
| model 4 fitted, with its torques | 0.563 | 3.35 | 1.79 |

With rates held the two tie. Driven by our torques the prediction is far worse: the model's
roll and pitch torques are several times what the recorded rates show, a steady roll offset
(-1.4e-4 Nm, not modelled) alone turns a 45 g drone by most of a radian in 0.5 s, and the
inertia is a simulator's value.

## Missing and unsure

- The comparison uses `reference.py`, not the engine's `aw_rotor_model`. They should agree
  (mark 11), but that was not checked here.
- Air density is taken as 1.225; a fitted kT absorbs any difference.
- No ground effect (no world; the amendment's inputs are speed, rates, motor speeds).
- Recorded "force" is mass times a filtered acceleration, with the mass fixed at 0.772 kg.
