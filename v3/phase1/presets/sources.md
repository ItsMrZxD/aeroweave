# Drone presets for engine model 4: sources

Values are in `presets.json`; this file is the readable view. `check_presets.py` recomputes the checks.
Kinds: "measured" (someone measured it, or the maker states it), "computed from" (arithmetic on such numbers), "guess".
Numbers marked as read from a figure were taken from the vector drawing in the PDF, so they are as good as the plotted points.

There are three presets plus one variant: the Crazyflie 2.1 Brushless, which is only there because the nano-drone recordings were flown with it.

## Why these airframes

- Palm size: brushed Crazyflie 2.x. It has the measured inertia, thrust and drag, and pass mark 8 is about it. The Brushless is better documented for thrust and motor lag, but its inertia is a simulator value.
- Racing: the NeuroBEM and Agilicious quad. Same lab, same frame, and the recordings are of it.
- Camera: DJI Phantom 3 Advanced. NASA measured its hover thrust, rotor power and drag in a wind tunnel, DJI publishes its limits and battery, and it is a square X that model 4 can represent. The 3DR Iris+ was also tested there but has unequal arms and no published limits. The F450 and S500 are self-built kits with no single definition.
- The one gap: nobody seems to have published a measured inertia for the Phantom.

## Unit conversions

- rpm to rad/s: w = rpm * pi / 30.
- Thrust in grams to newtons: F = g_force * 9.81 / 1000. Pounds-force: F = lb * 4.44822.
- Coefficient per rpm^2 to per (rad/s)^2: divide by (pi/30)^2 = 0.010966. Example: 3.16e-10 / 0.010966 = 2.88e-8.
- Torque/thrust ratio to kM: kM = ratio * kT.
- Motor lag from a discrete filter y = b/(1 - a z^-1) at sample time dt: tau = -dt / ln(a).
- Forster's drag F = K v sum(|w|) is our rotor_drag kd = |K| per rotor, airframe included.
- Forster's vertical coefficient to zero-thrust pitch: thrust changes by -(kT/p) sum(W) u_z, so p = kT / |Kz|.
- Published linear drag kz of a whole drone to p: p = 4 kT w_hover / kz.
- Mass-normalised drag d (1/s) to newtons per (m/s): multiply by the mass.
- Geometric pitch P (m per turn) to m per radian: P / (2 pi). This is only the geometry; the Phantom fit found the effective p about 1.8 times larger.
- A whole-drone lift coefficient kh (N per (m/s)^2) to translational_lift per rotor: divide by 4.
- Wind tunnel drag area from D/q in ft^2: CdA = value * 0.092903 m^2.

## Bitcraze Crazyflie 2.x, brushed (`palm_crazyflie2`)

| key | value | unit | kind | source, place | conversion and notes |
|---|---|---|---|---|---|
| mass | 0.027 | kg | measured | forster2015; gym; shi2020, Foerster App. A (28.0 g); gym urdf 0.027; datasheet 2.1+ takeoff 29 g | Published: 27, 28, 29 g and 34 g (Shi, with upgraded motors). 27 g taken to match pass mark 8. |
| inertia | 1.657e-05, 1.666e-05, 2.926e-05 | kg m^2 | measured | forster2015, eq. 2.18 p. 19, pendulum, at 28 g | diagonal of the matrix in 1e-6 kg m^2. Others for CF2: 1.4/1.4/2.17e-5 (gym), 2.4/2.4/3.23e-5 (Crazyflow, used by busetto2025). List in eschmann2024 Table II. |
| rotor_count | 4 | - | measured | bc_21p |  |
| arm | 0.046 | m | computed from motor-to-motor size | bc_21p; kiran2025, 92 mm motor to motor; Kiran 32.5 mm per axis | 32.5 mm * sqrt(2) = 45.96 mm. |
| radius | 0.0231 | m | measured | gym, prop_radius |  |
| thrust_coeff | 2.17e-08 | N/(rad/s)^2 | computed from measured thrust and rpm | bc_pwm, table rows 24.4 g/15924 rpm and 28.6 g/17174 rpm, interpolated to 27 g | 27 g: 16698 rpm = 1748.6 rad/s; 0.0662 N / 1748.6^2 = 2.166e-8. Sources disagree: 2.88e-8 (gym, 3.16e-10 N/rpm^2); about 1.9e-8 from Foerster's separate thrust and speed fits (eq. 3.3, 3.4); 1.64e-8 from Kiran's 320 Hz hover. Bitcraze taken: thrust and rpm logged in one run. |
| torque_coeff | 1.29e-10 | N m/(rad/s)^2 | computed from measured torque/thrust ratio | forster2015, eq. 3.5 p. 29: torque = 0.005964552 f + 1.56e-5 | 0.005964552 m * 2.17e-8 = 1.29e-10. gym uses 7.24e-10 (7.94e-12 N m/rpm^2), which would need more shaft power than the measured electrical power. Rejected. |
| rotor_inertia | 5e-08 | kg m^2 | guess |  | graefe2026 uses 0.5e-7 for the brushless rotor (hand fitted). |
| max_rotor_speed | 2880 | rad/s | computed from measured | bc_pwm, 23882 rpm at 93.75 % PWM and 3.30 V | 23882 rpm = 2501 rad/s; * 3.8/3.30 = 2880 (value at 3.8 V per cell, as the model wants it). Foerster's linear fit gives 3052 rad/s at full PWM; Bitcraze step test about 25000 rpm (2618) on a full battery. |
| min_rotor_speed | 0 | rad/s | guess |  | brushed motors, no idle speed assumed. |
| motor_tau_up | 0.065 | s | computed from measured | forster2015; eschmann2024, Foerster eq. 3.16: H2(z) = 7.23e-8/(1 - 0.96954 z^-1) at 500 Hz | tau = -0.002 / ln(0.9695404) = 0.0647 s. H1 gives 0.078 s; eschmann2024 finds 0.072 s. Latency was not removed by Foerster. |
| motor_tau_down | 0.065 | s | guess | bc_rpm3, Bitcraze: falling slope similar to rising between 15000 and 20000 rpm |  |
| zero_thrust_pitch | 0.021 | m/rad | computed from measured | forster2015, eq. 4.8 p. 48: Kaero z = -10.311e-7 kg/rad | p = kT / \|Kz\| = 2.17e-8 / 10.311e-7 = 0.0210. Weak: one linear fit over oblique wind angles; his richer fit gives -3.16e-7 (p = 0.069). Geometric pitch would give about 0.005. This value sets how strong downwash is. |
| rotor_drag | 7e-07 | N/(rad/s)/(m/s) | computed from measured, airframe share removed with a guessed CdA | forster2015, eq. 4.8 p. 48: Kaero x,y = -9.1785e-7 kg/rad | F = K v sum(w), so kd per rotor = K (includes airframe). Body share at 2.5 m/s with CdA 0.001: 0.00383 N / (4*1735*2.5) = 2.2e-7; 9.18e-7 - 2.2e-7 = 7.0e-7. Use 9.18e-7 if drag_area x,y are set to 0. |
| translational_lift | 0.0004 | N/(m/s)^2 | guess | russell2016, scaled from the Phantom fit by rotor disc area | 0.0128 * (0.0231/0.1194)^2 = 4.8e-4, rounded down. |
| drag_area | 0.001, 0.001, 0.0035 | m^2 | guess |  | x,y about the side view of board, battery, motors; z from the plan view. |
| skid_height | 0.012 | m | guess |  |  |
| battery.capacity_wh | 0.925 | Wh | computed from | bc_21p, 250 mAh, 1 cell | 0.25 Ah * 3.7 V = 0.925 Wh. |
| battery.cells | 1 | - | measured | bc_21p |  |
| battery.resistance | 0.17 | ohm | computed from measured (bench supply and leads, stands in for the cell) | bc_pwm, 4.01 V at 0.24 A, 3.30 V at 4.44 A | (4.01-3.30)/(4.44-0.24) = 0.17. |
| battery.idle_power | 0.96 | W | computed from measured | bc_pwm, 0 % row: 0.24 A at 4.01 V | 0.24*4.01 = 0.96. |
| battery.efficiency | 0.43 | - | computed from measured | bc_pwm, 27 g thrust: about 2.0 A at 3.69 V = 7.4 W | 4 kM w^3 = 2.75 W; 2.75/(7.4-0.96) = 0.43. |
| max_speed | 3 | m/s | guess |  |  |
| max_accel | 5 | m/s^2 | guess |  |  |
| max_tilt | 0.5 | rad | guess |  |  |
| max_climb | 1.5 | m/s | guess |  |  |
| max_descent | 1 | m/s | guess |  |  |
| response_time | 0.3 | s | guess |  |  |
| crash_speed | 3 | m/s | guess |  | no published damage speed. |

## Crazyflie 2.1 Brushless as flown in the nano-drone benchmark (`palm_crazyflie21_brushless`)

| key | value | unit | kind | source, place | conversion and notes |
|---|---|---|---|---|---|
| mass | 0.045 | kg | measured | busetto2025, sec. 4.1, with Flow deck and AI deck | Datasheet takeoff weight 34 g (no decks); graefe2026 40 g, 44 g with guards. 45 g taken because this preset is for the recordings. |
| inertia | 2.3951e-05, 2.3951e-05, 3.2347e-05 | kg m^2 | guess (simulator values, not measured on this airframe) | busetto2025, sec. 4.1, taken from the Crazyflow simulator | Repository code uses Jz = 3.2347e-6. graefe2026 hand fit: 1.8/2.4/3.0e-5 (40 g), 3.3/3.6/5.9e-5 (44 g with guards). |
| rotor_count | 4 | - | measured | bc_bl |  |
| arm | 0.05 | m | measured | bc_bl; busetto2025, 100 mm diagonal; L = 35.35 mm | 35.35*sqrt(2) = 50 mm. |
| radius | 0.0275 | m | measured | bc_bl, 55 mm propellers |  |
| thrust_coeff | 3.72e-08 | N/(rad/s)^2 | measured (fit to flight data) | bench_code, notebook cell 9: m a_z against sum of squared speeds | graefe2026 bench polynomial gives 3.44e-8 at full speed and about 4.3e-8 at hover. |
| torque_coeff | 1.38e-10 | N m/(rad/s)^2 | computed from measured bench polynomial | graefe2026, eq. 10 at 1722 rad/s | x = w/2900; torque = 1e-4(-3.4x^3+8.7x^2+2.9x) N m = 4.08e-4; /1722^2 = 1.38e-10. Benchmark notebook fits 7.73e-11 from yaw acceleration (scales with the assumed Jz); code uses 7.74e-12; the two also differ in sign. |
| rotor_inertia | 5e-08 | kg m^2 | guess (hand fitted by the authors) | graefe2026, Table II |  |
| max_rotor_speed | 2900 | rad/s | measured | graefe2026; bc_bl, K = 2900 rad/s; datasheet 30 g per motor | graefe polynomial at 2900 rad/s: 0.289 N = 29.5 g. |
| min_rotor_speed | 200 | rad/s | guess |  |  |
| motor_tau_up | 0.05 | s | measured | graefe2026, Table II |  |
| motor_tau_down | 0.05 | s | measured | graefe2026, Table II, one value for both |  |
| zero_thrust_pitch | 0.01 | m/rad | guess | bc_bl, 35 mm geometric pitch | 0.035/(2 pi) = 0.0056, times about 1.8 (ratio found in the Phantom fit). |
| rotor_drag | 1.2e-06 | N/(rad/s)/(m/s) | guess | forster2015, brushed value scaled by radius cubed | 7.0e-7*(0.0275/0.0231)^3 = 1.18e-6. |
| translational_lift | 0.0006 | N/(m/s)^2 | guess | russell2016, Phantom fit scaled by disc area | 0.0128*(0.0275/0.1194)^2 = 6.8e-4. |
| drag_area | 0.0015, 0.0015, 0.005 | m^2 | guess |  |  |
| skid_height | 0.02 | m | guess |  |  |
| battery.capacity_wh | 1.295 | Wh | computed from | bc_bl; busetto2025, 350 mAh, 1 cell, 3.7 V | 0.35*3.7 = 1.295. |
| battery.cells | 1 | - | measured | busetto2025 |  |
| battery.resistance | 0.08 | ohm | guess |  |  |
| battery.idle_power | 1 | W | guess |  |  |
| battery.efficiency | 0.33 | - | computed from datasheet flight time, with guessed idle power and 85 % usable | bc_bl, 10 min at 34 g | 1.295 Wh*0.85*60/10 = 6.6 W; mech 4 kM w^3 at 34 g = 1.85 W; 1.85/(6.6-1) = 0.33. |
| max_speed | 3 | m/s | guess | busetto2025, recorded flights reach 3.06 m/s |  |
| max_accel | 8 | m/s^2 | guess | busetto2025, recorded up to 12.5 m/s^2 |  |
| max_tilt | 1.1 | rad | guess | busetto2025, recorded up to 62.7 deg = 1.09 rad |  |
| max_climb | 2 | m/s | guess |  |  |
| max_descent | 1.5 | m/s | guess |  |  |
| response_time | 0.25 | s | guess |  |  |
| crash_speed | 3 | m/s | guess |  |  |

## NeuroBEM / Agilicious class, 0.77 kg, 5.1 inch propellers (`racing_5in`)

| key | value | unit | kind | source, place | conversion and notes |
|---|---|---|---|---|---|
| mass | 0.772 | kg | measured | nb_readme, Predictions Data section | Paper says 752 g (bauersfeld2021 sec. IV-B); kaufmann2022 0.768; sun2022 0.75. 0.772 taken because the dataset's residuals use it. |
| inertia | 0.0025, 0.0021, 0.0043 | kg m^2 | measured | nb_readme; kaufmann2022; sun2022, same in all three |  |
| rotor_count | 4 | - | measured | bauersfeld2021 |  |
| arm | 0.14 | m | measured | sun2022, Table II: l = 0.14 m, angle 56 deg | lever arms 0.14*sin56 = 0.116 and 0.14*cos56 = 0.078 m. The real frame is not a square X; model 4 can only do a square one (lever 0.099 both ways). |
| radius | 0.0648 | m | measured | foehn2022, Table 2: 5.1 in three-blade propeller | 5.1*0.0254/2. |
| thrust_coeff | 1.563e-06 | N/(rad/s)^2 | measured | kaufmann2022, Table II (cl) | sun2022 1.51e-6. |
| torque_coeff | 1.909e-08 | N m/(rad/s)^2 | measured | kaufmann2022, Table II (cd) | sun2022 2.37e-8 (24 % higher). The kaufmann pair is taken so kT and kM come from one table. |
| rotor_inertia | 9e-06 | kg m^2 | guess |  | 5 g prop as a rod of radius 65 mm (7e-6) plus motor bell (2e-6). |
| max_rotor_speed | 2300 | rad/s | computed from measured static thrust | bauersfeld2021, about 33 N total | sqrt(33/4/1.563e-6) = 2297. foehn2022 quotes 4 x 9.5 N, which gives 2465 rad/s. |
| min_rotor_speed | 200 | rad/s | guess |  |  |
| motor_tau_up | 0.033 | s | measured | bauersfeld2021, sec. IV-D, step response | foehn2022 39.1 ms. |
| motor_tau_down | 0.033 | s | measured | bauersfeld2021, one value for both |  |
| zero_thrust_pitch | 0.024 | m/rad | computed from published linear z drag | sun2022; kaufmann2022, kz = 0.42 and 0.15 kg/s, mean 0.285 | p = 4 kT w_hover / kz = 4*1.563e-6*1097/0.285 = 0.024. The two give 0.016 and 0.045. Geometric 4.8 in pitch gives 0.019. |
| rotor_drag | 5.7e-05 | N/(rad/s)/(m/s) | computed from published linear drag, airframe share removed with a guessed CdA | sun2022; kaufmann2022; faessler2018, 0.26-0.30 N s/m in x,y | (0.28*5 - 0.5*1.225*0.01*25) / (4*1097*5) = 5.7e-5. faessler2018 (610 g, another frame): 0.425 and 0.256 1/s = 0.26 and 0.16 N s/m. |
| translational_lift | 0.0025 | N/(m/s)^2 | computed from measured | sun2022, kh = 0.01 kg/m for the whole drone | 0.01/4 per rotor. faessler2018 kh = 0.009 1/m (mass normalised) = 0.0055 N/(m/s)^2 total on 610 g. |
| drag_area | 0.008, 0.01, 0.02 | m^2 | guess |  |  |
| skid_height | 0.03 | m | guess |  |  |
| battery.capacity_wh | 26.6 | Wh | computed from | foehn2022, 1800 mAh, 4 cells | 1.8*14.8 = 26.6. |
| battery.cells | 4 | - | measured | foehn2022 |  |
| battery.resistance | 0.02 | ohm | guess |  |  |
| battery.idle_power | 15 | W | guess |  | Jetson TX2 and flight electronics. |
| battery.efficiency | 0.7 | - | computed from maker figures | foehn2022, 9.5 N at about 400 W per motor | w = sqrt(9.5/1.563e-6) = 2465; kM w^3 = 286 W; 286/400 = 0.72. Measured near full power; hover is likely lower. |
| max_speed | 20 | m/s | measured (flown) | bauersfeld2021, test flights up to 19.8 m/s |  |
| max_accel | 30 | m/s^2 | guess | bauersfeld2021, recorded up to 46.8 |  |
| max_tilt | 1.2 | rad | guess |  |  |
| max_climb | 10 | m/s | guess |  |  |
| max_descent | 5 | m/s | guess |  |  |
| response_time | 0.15 | s | guess |  |  |
| crash_speed | 5 | m/s | guess |  |  |

## DJI Phantom 3 Advanced (`camera_phantom3`)

| key | value | unit | kind | source, place | conversion and notes |
|---|---|---|---|---|---|
| mass | 1.28 | kg | measured | dji, takeoff weight with battery and propellers | russell2016 Table 1: 2.8 lb = 1.27 kg. |
| inertia | 0.0095, 0.0095, 0.017 | kg m^2 | guess |  | no measurement found; four 65 g motor+prop at 0.125 m offsets give 0.0041/0.0041/0.0081, the body, battery and camera add the rest. |
| rotor_count | 4 | - | measured | russell2016, Table 1 |  |
| arm | 0.177 | m | computed from measured | russell2016, Table 1: 9.8 x 9.9 in between rotor centres | sqrt((9.8*0.0254/2)^2+(9.9*0.0254/2)^2) = 0.177. DJI: 350 mm diagonal = 0.175. |
| radius | 0.1194 | m | measured | russell2016, Table 1: 9.4 in rotor | 9.4*0.0254/2. |
| thrust_coeff | 1.096e-05 | N/(rad/s)^2 | measured | russell2016, Fig. 37 p. 13, full vehicle hover thrust, read from the figure's vector data | 5000 rpm: 2.697 lb = 12.00 N; /4/523.6^2 = 1.094e-5; 5300 rpm: 1.098e-5. Net of airframe download. Isolated rotor is about 8 % higher (Fig. 39). |
| torque_coeff | 1.91e-07 | N m/(rad/s)^2 | measured | russell2016, Fig. 40 p. 14 mechanical power, checked with Fig. 42 figure of merit | 5000 rpm: 27.8 W / 523.6^3 = 1.94e-7; 5300 rpm: 1.86e-7. |
| rotor_inertia | 5e-05 | kg m^2 | guess |  | 10 g prop as a rod of radius 119 mm (4.8e-5) plus bell. |
| max_rotor_speed | 870 | rad/s | guess |  | about 8300 rpm; russell2016 measured up to 7500 rpm (785 rad/s) on a bench supply. |
| min_rotor_speed | 130 | rad/s | guess |  |  |
| motor_tau_up | 0.05 | s | guess |  |  |
| motor_tau_down | 0.07 | s | guess |  |  |
| zero_thrust_pitch | 0.036 | m/rad | computed from measured (least-squares fit) | russell2016, Fig. 19 and 20 p. 9: lift and drag at 6.1 m/s, 7 pitch angles, 5 rotor speeds | fit of kT/p, kh, kd to 70 values, RMS 0.25 N; ranges 0.036 to 0.049 with the pitch range and Cz used. Geometric 5.0 in pitch gives 0.020; the fit includes the change of induced flow. |
| rotor_drag | 0.000125 | N/(rad/s)/(m/s) | computed from measured (same fit) | russell2016, Fig. 20 | airframe drag (CdA x = 0.0197) removed before the fit. |
| translational_lift | 0.0128 | N/(m/s)^2 | computed from measured (same fit) | russell2016, Fig. 19 | Measured only at 6.1 m/s. A pure v^2 law gives 13 N at 16 m/s, about the drone's weight. |
| drag_area | 0.0197, 0.0197, 0.025 | m^2 | x measured; y guess (= x); z computed from measured by extrapolation | russell2016, Fig. 30 p. 11, bare airframe, q = 1.9 lb/ft^2 | x: 0.212 ft^2 = 0.0197 m^2. z: D/q at -40,+40 deg = 0.21, 0.26 ft^2; Cz = (0.235 - 0.212 cos^2 40)/sin^2 40 = 0.268 ft^2. |
| skid_height | 0.12 | m | guess |  |  |
| battery.capacity_wh | 68 | Wh | measured | dji |  |
| battery.cells | 4 | - | measured | dji, 4S, 15.2 V |  |
| battery.resistance | 0.05 | ohm | guess |  |  |
| battery.idle_power | 10 | W | guess |  | flight electronics, gimbal, camera, radio. |
| battery.efficiency | 0.73 | - | measured (on the 3DR Iris+ motor and ESC, not DJI's) | russell2016, Fig. 40, 41 p. 14, at 5000-5300 rpm |  |
| max_speed | 16 | m/s | measured (maker) | dji, ATTI mode, no wind |  |
| max_accel | 5 | m/s^2 | guess |  |  |
| max_tilt | 0.611 | rad | measured (maker) | dji, 35 deg | 35*pi/180. |
| max_climb | 5 | m/s | measured (maker) | dji |  |
| max_descent | 3 | m/s | measured (maker) | dji |  |
| response_time | 0.5 | s | guess |  |  |
| crash_speed | 3 | m/s | guess |  |  |

## Consistency checks

Output of `python check_presets.py`:

```
== palm_crazyflie2: Bitcraze Crazyflie 2.x, brushed
hover speed        1747 rad/s (16681 rpm), 61 % of max rotor speed
  published        1749 rad/s (bc_pwm), 2011 rad/s (kiran2025), 1515 rad/s (gym)
thrust to weight   2.72 at max_rotor_speed, 1.96 with full-battery sag
  published        2.2 (forster2015), 1.78 (shi2020), 2.25 (gym)
hover power        7.4 W
  published        7.4 W (bc_pwm)
flight time        7.5 min to empty, 6.4 min at 85 %
  published        7 min (bc_21p)
terminal fall      11.1 m/s (motors off, level)
at max_speed 3      tilt 0.07 rad (limit 0.50), rotor 1707 rad/s (limit 2880)
default gains      k_rate 6.2, k_att 2.05, kv 0.82 1/s (motors, not response_time, set kv)

== palm_crazyflie21_brushless: Crazyflie 2.1 Brushless as flown in the nano-drone benchmark
hover speed        1722 rad/s (16448 rpm), 59 % of max rotor speed
  published        1722 rad/s (bench_code)
thrust to weight   2.83 at max_rotor_speed, 2.35 with full-battery sag
  published        2.67 (bc_bl), 2 (bench_code)
hover power        9.5 W
  published        none found
flight time        8.1 min to empty, 6.9 min at 85 %
  published        10 min (bc_bl)
terminal fall      12.0 m/s (motors off, level)
at max_speed 3      tilt 0.07 rad (limit 1.10), rotor 1693 rad/s (limit 2900)
default gains      k_rate 8.0, k_att 2.67, kv 1.07 1/s (motors, not response_time, set kv)

== racing_5in: NeuroBEM / Agilicious class, 0.77 kg, 5.1 inch propellers
hover speed        1101 rad/s (10510 rpm), 48 % of max rotor speed
  published        none found
thrust to weight   4.37 at max_rotor_speed, 4.29 with full-battery sag
  published        4.5 (bauersfeld2021)
hover power        160.4 W
  published        none found
flight time        9.9 min to empty, 8.5 min at 85 %
  published        none found
terminal fall      24.9 m/s (motors off, level)
at max_speed 20     tilt 0.84 rad (limit 1.20), rotor 1405 rad/s (limit 2300)
default gains      k_rate 12.1, k_att 4.04, kv 1.62 1/s (motors, not response_time, set kv)

== camera_phantom3: DJI Phantom 3 Advanced
hover speed        535 rad/s (5111 rpm), 62 % of max rotor speed
  published        534 rad/s (russell2016)
thrust to weight   2.64 at max_rotor_speed, 2.46 with full-battery sag
  published        2.19 (russell2016)
hover power        170.4 W
  published        151 W (dji)
flight time        23.9 min to empty, 20.3 min at 85 %
  published        23 min (dji)
terminal fall      28.6 m/s (motors off, level)
at max_speed 16     tilt 0.43 rad (limit 0.61), rotor 337 rad/s (limit 870)
default gains      k_rate 8.0, k_att 2.67, kv 1.07 1/s (motors, not response_time, set kv)

== downwash, pass mark 8 (published: about 9 g, Shi et al. 2020)
wake speed 8.0 m/s on the axis, 2.0 m/s at the rotor hubs
rotor thrust lost   1.5 g
body drag if it sees the axis speed   14.1 g
rotor thrust lost with p = 0.005 (geometric guess)   6.3 g

== Phantom against the wind tunnel at 6.1 m/s, 35 points
RMS error lift 0.45 N, drag 0.18 N (drone weighs 12.56 N)

== values marked as guesses
palm_crazyflie2 (13 of 29): rotor_inertia, min_rotor_speed, motor_tau_down, translational_lift, drag_area, skid_height, max_speed, max_accel, max_tilt, max_climb, max_descent, response_time, crash_speed
palm_crazyflie21_brushless (17 of 29): inertia, rotor_inertia, min_rotor_speed, zero_thrust_pitch, rotor_drag, translational_lift, drag_area, skid_height, battery.resistance, battery.idle_power, max_speed, max_accel, max_tilt, max_climb, max_descent, response_time, crash_speed
racing_5in (12 of 29): rotor_inertia, min_rotor_speed, drag_area, skid_height, battery.resistance, battery.idle_power, max_accel, max_tilt, max_climb, max_descent, response_time, crash_speed
camera_phantom3 (12 of 29): inertia, rotor_inertia, max_rotor_speed, min_rotor_speed, motor_tau_up, motor_tau_down, skid_height, battery.resistance, battery.idle_power, max_accel, response_time, crash_speed
```

## Where the model and the published numbers do not match

1. **Pass mark 8 (downwash).** With the measured p = 0.021 the lower Crazyflie loses about 1.5 g of rotor thrust at 30 cm, against about 9 g published: outside the factor of 2. The rotors sit 4.6 cm off the wake axis, outside the 3.3 cm half-speed radius. If body drag sees the axis speed it adds 14 g; with a geometric p of 0.005 the rotors alone lose 6 g. The result is decided by p (weakly measured), by the guessed drag_area z and by where the body samples the wake.
2. **Pass mark 8 (which drone).** The 9 g sentence in Shi et al. is about two Crazyflie quadrotors in general; their own drone weighs 34 g with stronger motors, not 27 g. Kiran et al. measured the lower drone keeping 65 % of hover thrust at 13 cm and 95 to 98 % at about 62 cm.
3. **Crazyflie kT.** Published values run from 1.6e-8 to 2.9e-8 (hover 1515 to 2011 rad/s). The hover speed check for the chosen value uses the same Bitcraze table, so it is not independent.
4. **Crazyflie kM.** The widely copied 7.24e-10 is 5.6 times Forster's value and gives more shaft power than the electrical power measured. Do not use it.
5. **Crazyflie thrust to weight.** 2.72 at max_rotor_speed (which is at 3.8 V), 1.96 with a full battery sagging. Published 1.8 to 2.25.
6. **Brushless flight time.** 8.1 min to empty at 45 g against 10 min at 34 g. The efficiency was derived from the 10 min figure, so this is not an independent check.
7. **Racing drone.** No published hover speed, hover power or flight time was found. Thrust to weight 4.37 against 4.5 (which used 752 g).
8. **Phantom hover power.** 170 W against 151 W derived from DJI's flight time (13 % high). The rotor was measured on another maker's motor and ESC, and idle power is a guess. Flight time 20 to 24 min against 23.
9. **Phantom at speed.** At 16 m/s the model needs 0.43 rad of tilt; DJI quotes 16 m/s with a 35 deg (0.61 rad) limit, so the model has too little drag there or the real controller is limited otherwise. Worse, the quadratic translational lift carries most of the weight at that speed (rotor speed 337 against 535 rad/s in hover). The coefficient was measured only at 6 m/s. A lower kh or a saturating law is worth considering.
10. **Phantom wind tunnel.** The check uses one kT for all speeds, so lift RMS is 0.45 N; the fit, which used the measured hover thrust at each rpm, had 0.25 N.
11. **Controller gains.** With the spec's rules, kv is set by motor lag for all four (0.8 to 1.6 1/s), not by response_time. The Crazyflie gets k_att = 2 1/s, slow compared with the real firmware. Watch this in pass mark 7.
12. **Unequal arms.** The racing frame has lever arms of 0.116 and 0.078 m; model 4 gives 0.099 both ways.

## Disagreements between sources

| quantity | values | taken |
|---|---|---|
| Crazyflie mass | 27 g (simulators), 28 g (Forster), 29 g (2.1+ datasheet), 34 g (Shi) | 27 g |
| Crazyflie kT | 1.64e-8 (Kiran hover), 1.9e-8 (Forster), 2.17e-8 (Bitcraze), 2.88e-8 (gym) | 2.17e-8 |
| Crazyflie kM | 1.29e-10 (Forster ratio), 7.24e-10 (gym) | 1.29e-10 |
| Crazyflie inertia z | 2.17e-5, 2.93e-5, 3.23e-5 | 2.93e-5 |
| Crazyflie motor lag | 0.065, 0.072, 0.078 s | 0.065 |
| Brushless Jz | 3.2347e-5 (paper and notebook), 3.2347e-6 (repository model code) | 3.2347e-5 |
| Brushless kM | 1.38e-10 (bench), 7.73e-11 (notebook fit), 7.74e-12 (code), signs differ between the last two | 1.38e-10 |
| Brushless mass | 34 g (datasheet), 40 g (Graefe), 45 g (benchmark) | 45 g |
| Racing mass | 752 g (paper), 772 g (dataset readme), 768 g (Kaufmann), 750 g (Sun) | 772 g |
| Racing kM | 1.909e-8 (Kaufmann), 2.37e-8 (Sun) | 1.909e-8 |
| Racing motor lag | 33 ms (NeuroBEM), 39 ms (Agilicious) | 33 ms |
| Racing z drag | 0.15 kg/s (Kaufmann), 0.42 kg/s (Sun) | mean, as p |
| Phantom Cz | 0.025 (extrapolated from the tunnel), probably larger from plan area | 0.025 |

## Sources

- `forster2015`: System Identification of the Crazyflie 2.0 Nano Quadrocopter. J. Foerster, 2015. https://www.research-collection.ethz.ch/handle/20.500.11850/214143
- `bc_pwm`: PWM to Thrust (Bitcraze measurement table, Crazyflie 2.x). Bitcraze. https://www.bitcraze.io/documentation/repository/crazyflie-firmware/master/functional-areas/pwm-to-thrust/
- `bc_rpm3`: Measuring propeller RPM: Part 3. T. (Bitcraze), 2015. https://www.bitcraze.io/2015/02/measuring-propeller-rpm-part-3/
- `bc_21p`: Datasheet Crazyflie 2.1+ Rev 1. Bitcraze, 2024. https://www.bitcraze.io/documentation/hardware/crazyflie_2_1_plus/crazyflie_2_1_plus-datasheet.pdf
- `bc_bl`: Datasheet Crazyflie 2.1 brushless Rev 3. Bitcraze, 2025. https://www.bitcraze.io/documentation/hardware/crazyflie_2_1_brushless/crazyflie_2_1_brushless-datasheet.pdf
- `gym`: gym-pybullet-drones, assets/cf2x.urdf. UTIAS DSL. https://github.com/utiasDSL/gym-pybullet-drones
- `eschmann2024`: Data-Driven System Identification of Quadrotors Subject to Motor Delays. J. Eschmann, D. Albani, G. Loianno, 2024. https://arxiv.org/abs/2404.07837
- `shi2020`: Neural-Swarm: Decentralized Close-Proximity Multirotor Control Using Learned Interactions. G. Shi, W. Hoenig, Y. Yue, S.-J. Chung, 2020. https://arxiv.org/abs/2003.02992
- `kiran2025`: Crazyflie downwash force/moment and PIV study. Kiran et al, 2025. https://arxiv.org/abs/2507.09463
- `busetto2025`: Nonlinear System Identification Nano-drone Benchmark. R. Busetto, E. Cereda, M. Forgione, G. Maroni, D. Piga, D. Palossi, 2025. https://arxiv.org/abs/2512.14450
- `bench_code`: nanodrone-sysid-benchmark repository (models/models.py, train/thurst_drag_coeff_identification.ipynb). IDSIA, 2026. https://github.com/idsia-robotics/nanodrone-sysid-benchmark
- `graefe2026`: How to Model Your Crazyflie Brushless. A. Graefe, C. Scherer, W. Hoenig, S. Trimpe, 2026. https://arxiv.org/abs/2603.05944
- `bauersfeld2021`: NeuroBEM: Hybrid Aerodynamic Quadrotor Model. L. Bauersfeld, E. Kaufmann, P. Foehn, S. Sun, D. Scaramuzza, 2021. https://arxiv.org/abs/2106.08015
- `nb_readme`: NeuroBEM dataset Readme. UZH RPG, 2022. https://download.ifi.uzh.ch/rpg/NeuroBEM/Readme.md
- `kaufmann2022`: A Benchmark Comparison of Learned Control Policies for Agile Quadrotor Flight (Table II). E. Kaufmann, L. Bauersfeld, D. Scaramuzza, 2022. https://arxiv.org/abs/2202.10796
- `sun2022`: A Comparative Study of Nonlinear MPC and Differential-Flatness-Based Control for Quadrotor Agile Flight (Table II). S. Sun, A. Romero, P. Foehn, E. Kaufmann, D. Scaramuzza, 2022. https://arxiv.org/abs/2109.01365
- `foehn2022`: Agilicious: Open-source and open-hardware agile quadrotor for vision-based flight. P. Foehn et al, 2022. https://arxiv.org/abs/2307.06100
- `faessler2018`: Differential Flatness of Quadrotor Dynamics Subject to Rotor Drag. M. Faessler, A. Franchi, D. Scaramuzza, 2018. https://arxiv.org/abs/1712.02402
- `russell2016`: Wind Tunnel and Hover Performance Test Results for Multicopter UAS Vehicles (AHS 72nd Forum). C. Russell, J. Jung, G. Willink, B. Glasner, 2016. https://rotorcraft.arc.nasa.gov/Publications/files/72-2016-374.pdf
- `dji`: Phantom 3 Advanced specifications. DJI. https://www.dji.com/global/support/product/phantom-3-adv
