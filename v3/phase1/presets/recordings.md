# Recorded flights: what is available for pass mark 13

Looked up 2026-12-21. No dataset was downloaded. Sizes come from HTTP HEAD requests (NeuroBEM) and Git LFS pointer files (nano-drone).

## NeuroBEM (racing preset)

**Licence or terms: none stated** on the project page, in either copy of the readme, or in the download folder's listing. There is no LICENSE file beside the data (the address returns 404). The project page only carries a copyright line of the Robotics and Perception Group, University of Zurich. The paper's arXiv licence covers the paper, not the data. `code.tar.xz` may contain a licence file; it was not opened. Without a stated licence, do not commit or redistribute any of the data; ask the authors if it matters.

- Project page: https://rpg.ifi.uzh.ch/NeuroBEM.html
- Readme: https://rpg.ifi.uzh.ch/neuro_bem/Readme.html
- Download folder: https://download.ifi.uzh.ch/rpg/NeuroBEM/
- Paper: https://arxiv.org/abs/2106.08015

| file (under the download folder) | bytes | contents |
|---|---|---|
| processed_data.zip | 657,316,788 | the main dataset, CSV |
| predictions.tar.xz | 235,443,588 | processed data plus the authors' predictions |
| raw_data.zip | 455,214,377 | rosbags and Betaflight logs |
| code.tar.xz | 301,902,496 | code and an example dataset |
| pdf.zip | 691,204,461 | plots |
| Flights.txt, Readme.md, testset.txt | a few kB | flight list, readme, the 13 test segments |

**Columns** of the processed CSV (with header), 400 Hz, body frame front-left-up, world z up:
`t`; angular acceleration x y z (rad/s^2); body rates x y z (rad/s); quaternion x y z w; acceleration x y z (body, m/s^2); velocity x y z (body, m/s); position x y z (m); motor speeds 1 to 4 (rad/s); their derivatives; battery voltage (V).
Motor 1 is back right, 2 front right, 3 back left, 4 front left. In model 4's order (from the nose, counter-clockwise) that is 4, 3, 1, 2. The readme does not give spin directions; settle them from the sign of yaw torque.
The prediction files have no header and 12 extra columns: predicted force (3), predicted torque (3), residual force (3), residual torque (3).

**Stated airframe:** 0.772 kg, inertia diagonal 0.0025, 0.0021, 0.0043 (the paper says 752 g).

**Measured or derived**
- Measured: position and attitude by Vicon (400 Hz); gyroscope, accelerometer and motor speeds by the flight controller (1 kHz); battery voltage.
- Derived: velocity and angular acceleration from fitted splines; acceleration and body rates fused from both sources.
- There is no force or torque sensor. "Measured" force is m a, torque is J w_dot + w x J w.

**Authors' filtering:** cubic splines through the asynchronous samples, clock offset and skew (about 2.4 %) fitted on the gyroscope; motor speeds through a fourth-order Butterworth low-pass whose cutoff follows the 33 ms motor time constant. The paper gives no cutoff for the other signals.

**Flights:** 96 flights, 1 h 15 min, 1.8 million points, split 70/20/10. Over 18 m/s and up to 46.8 m/s^2. Indoors, no wind.

**Their error:** root mean square of force and torque per sample on unseen flights. The combined number is over three axes (F = sqrt((2 Fxy^2 + Fz^2)/3) reproduces their table).

| model | Fxy N | Fz N | Mxy Nm | Mz Nm | F N | M Nm |
|---|---|---|---|---|---|---|
| predict zero | 1.549 | 13.618 | 0.036 | 0.006 | 7.964 | 0.029 |
| quadratic rotors ("Fit") | 1.536 | 1.381 | 0.104 | 0.033 | 1.486 | 0.087 |
| blade element momentum | 0.803 | 1.265 | 0.090 | 0.017 | 0.982 | 0.074 |
| polynomial fit | 0.453 | 0.832 | 0.027 | 0.008 | 0.606 | 0.022 |
| BEM + network | 0.204 | 0.504 | 0.014 | 0.004 | 0.335 | 0.012 |

They also report closed-loop position RMSE (their Table III): the quadratic model goes from 0.06 m on a slow lemniscate to 0.86 m on the fastest ellipse.

**To compare ours**
1. Per sample, call `aw_rotor_model` with body velocity (still air, so it is the airspeed), body rates and the four motor speeds.
2. Compare force with m a, and torque with J w_dot + w x J w. Include the motor speed derivatives in the yaw torque (rotor inertia).
3. First check on a hover sample whether "acc z" is near 9.81 (specific force) or near 0 (gravity removed). The readme does not say.
4. Use the segments in `testset.txt` only for the published number; tune on the others.
5. Compute RMSE as above.

## Nano-drone benchmark, arXiv 2512.14450 (Brushless variant)

**Licence or terms: none stated.** GitHub reports no licence, there is no LICENSE file on the main branch, the readme names none, and the paper calls data and code open source without naming a licence. The arXiv licence covers the paper only. The readme says the paper is now in Control Engineering Practice 172 (2026); that version was not checked.

- Repository: https://github.com/idsia-robotics/nanodrone-sysid-benchmark
- Files (Git LFS): `https://media.githubusercontent.com/media/idsia-robotics/nanodrone-sysid-benchmark/main/data/train/<name>.csv` and `.../data/test/<name>.csv`
- Paper: https://arxiv.org/abs/2512.14450
- The `dev` branch also has raw and processed versions and a simulator.

| files | count | bytes |
|---|---|---|
| data/train: square, random, chirp, runs 1 to 4 (`<name>_20251017_run<k>.csv`) | 12 | 21,803,692 |
| data/test: melon, runs 1 to 3 | 3 | 7,629,718 |
| total | 15 | 29,433,410 |

**Columns**, 100 Hz: `t`; `x y z` (m, world); `qx qy qz qw`; `vx vy vz` (m/s, world); `wx wy wz` (rad/s, body); `m1_rads` to `m4_rads`; `ax_body ay_body az_body` (specific force, m/s^2).
Motors, from the authors' torque formulas: m1 front right, m2 back right, m3 back left, m4 front left. In model 4's order that is m4, m3, m2, m1.

**Measured or derived**
- Motor speeds from the speed controllers (back-EMF).
- x, y and attitude from motion capture; z from motion capture and a laser altimeter.
- vx, vy from optical flow (not motion capture).
- Body rates from the gyroscope, specific force from the accelerometer.
- No force or torque sensor.

**Authors' processing:** time alignment by cross-correlation, resampling to 100 Hz, motor speeds shifted to line up with vertical acceleration, then zero-phase fourth-order Butterworth low-pass: position 10 Hz, velocities and rates 18 Hz, acceleration 25 Hz, motor speeds 20 Hz, attitude 12 Hz (filtered as rotation vectors).

**Samples:** 55,999 training and 19,497 test. Speeds to 3.06 m/s, 12.5 m/s^2, 62.7 deg of tilt. Yaw held fixed.

**Their error:** they do not score forces. They start from the true state, run 50 steps (0.5 s) on the recorded motor speeds, and average the length of the error vector over all start times, per horizon. Attitude error is the rotation angle.

| model, horizon | position m | velocity m/s | attitude rad | rates rad/s |
|---|---|---|---|---|
| stay as you are, h=1 / 10 / 50 | 0.0143 / 0.143 / 0.680 | 0.033 / 0.318 / 1.475 | 0.0071 / 0.069 / 0.304 | 0.080 / 0.360 / 0.884 |
| physics, h=1 / 10 / 50 | 0.0013 / 0.0126 / 0.127 | 0.008 / 0.057 / 0.578 | 0.0011 / 0.021 / 0.254 | 0.080 / 0.360 / 0.884 |
| physics + network, h=50 | 0.112 | 0.556 | 0.231 | 0.598 |

The "physics" baseline does not predict body rates: in the repository code the angular acceleration is multiplied by zero, so its rate error equals doing nothing. It uses kF 3.72e-8, no drag, no motor lag, and caps thrust at twice the weight. Its yaw coefficient and Jz disagree with the paper (see `sources.md`).

**To compare ours**
1. Forces: `ax_body..` times 0.045 kg is comparable with the force from `aw_rotor_model` (airspeed = R^T v).
2. Torque: J w_dot + w x J w, with w_dot by differences of the filtered rates; J is not measured for this airframe, so treat torque errors with care.
3. Their metric: integrate the rigid body from the true state for 50 steps on the recorded motor speeds and compare with the table. Use melon as the unseen set.

## A catch in pass mark 13

"Error lower than model 3's" cannot be a force and torque comparison: model 3 has no motor inputs, rotors or body torques. It can only be compared at trajectory level, for example by giving both models the recorded path as velocity commands and comparing positions. That rule should be written down before the comparison is run.
