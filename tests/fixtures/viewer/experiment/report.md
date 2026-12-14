# Experiment: viewer-fixture

- Purpose: exploratory (findings are leads, not yet confirmed)
- Started 2026-11-29T23:26:05-06:00, 1 workers
- Engine aeroweave-core 0.2.0, Python 3.14.3, commit 54ba08dd0d68f45e90f908522502ff44cd631668
- 1 scenarios x 1 variants x 2 controllers x 2 seeds = 4 runs
- Seeds: 1, 2

## Summary

Mean ± half-width of the 95% confidence interval (Student's t); success: rate [95% Wilson interval]. "boot a to b": for skewed metrics, the 95% percentile bootstrap interval of the mean (2000 resamples), which rules use. "-": no value.

| scenario | variant | controller | n | errors | success | task done | collisions | drones lost | min gap (m) | path (m) | turn (rad/m) | speed (m/s) |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| viewer-fixture | base | naive | 2 | 0 | 0% [0, 66] | 0.67 ± 0.00 | 1.00 ± 0.00 | 1.00 ± 0.00 | 10.29 ± 0.77 (boot 10.23 to 10.35) | 6.4 ± 1.1 (boot 6.4 to 6.5) | 0.049 ± 0.135 | 2.70 ± 0.48 |
| viewer-fixture | base | orca | 2 | 0 | 0% [0, 66] | 0.67 ± 0.00 | 0.00 ± 0.00 | 0.00 ± 0.00 | 8.92 ± 2.96 (boot 8.69 to 9.16) | 6.3 ± 0.9 (boot 6.2 to 6.4) | 0.376 ± 0.524 | 2.10 ± 0.30 |

## Pass rates

| scenario | variant | controller | pass | fail | error | pass rate [95% CI] |
|---|---|---|---|---|---|---|
| viewer-fixture | base | naive | 0 | 2 | 0 | 0% [0, 66] |
| viewer-fixture | base | orca | 0 | 2 | 0 | 0% [0, 66] |

## Why runs failed

A failure is a collision, a lost drone or a controller error. Its first flagged factor is the first factor present, in priority order, shortly before it: a correlation, not a cause (explanations.json of a run says more). Normal flight (same moments): for each failure, up to 3 windows of other drones that had none, ending at the same time; a random window of the run where there was no such drone. Shares with their 95% Wilson interval, which treats the cases as independent. Factors are not exclusive; one stands out if its interval in failures lies above the one in normal flight. wind and degraded_sensors are context, never the first flagged factor.

### viewer-fixture / base / naive

2 failures in 2 of 2 runs; 4 windows of normal flight (0 not matched in time).

| First flagged factor | failures | share [95% CI] |
|---|---|---|
| command_not_followed | 2 | 100% [34, 100] |

| factor | in failures | in normal flight (same moments) | stands out |
|---|---|---|---|
| command_not_followed | 100% [34, 100] | 100% [51, 100] | no |
| static_obstacle | 100% [34, 100] | 0% [0, 49] | no |
| fault_active | 0% [0, 66] | 100% [51, 100] | no |
| gps_error | 0% [0, 66] | 50% [15, 85] | no |
| gps_noisy | 0% [0, 66] | 50% [15, 85] | no |

Factors show what was going on, not proof of cause; compare variants to see cause.

No failures: viewer-fixture / base / orca.

## Rules

0 of 2 passed. 2 cannot pass with this many seeds, even if no run goes wrong.

A rule on a mean or a rate is judged on its 95% interval: >= and > on the lower bound, <= and < on the upper bound (the bootstrap interval for skewed metrics). "bound": "point" in a rule compares the value itself. p: one-sided test that the rule holds (rates: exact binomial; means: t-test). p (Holm): corrected over the 2 tested rules. Pass/fail uses the uncorrected interval; a pass also survives the correction if p (Holm) is at most 0.025.

| scenario | variant | controller | rule | value | judged on | p | p (Holm) | result |
|---|---|---|---|---|---|---|---|---|
| viewer-fixture | base | naive | rate(success) >= 0.95 | 0.000 | lower bound 0.000 | 1.000 | 1.000 | **FAIL**: cannot pass with 2 seeds; needs ≥ 73 |
| viewer-fixture | base | orca | rate(success) >= 0.95 | 0.000 | lower bound 0.000 | 1.000 | 1.000 | **FAIL**: cannot pass with 2 seeds; needs ≥ 73 |

## Paired comparisons

Mean difference over the seeds both controllers have, with its 95% t-interval (not corrected). p: paired t-test. Wilcoxon p: signed-rank test (exact up to 25 non-zero differences), not corrected. r: seed-wise correlation of the two controllers' values; below 0.3, sharing the seed paired them poorly. Significant after correction: the corrected value is at most 0.05. Listed: the main metrics, and any other whose interval excludes 0 (all are in summary.json); the corrections count every comparison, listed or not.

Exploratory. Correction: Holm over 17 comparisons (decides "significant"); Benjamini-Hochberg q over 17.

| scenario | variant | a - b | metric | mean difference | 95% CI | n | p | p (Holm) | q (BH) | Wilcoxon p | r (seeds) | significant after correction |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| viewer-fixture | base | naive - orca | collisions | 1.000 | [1.000, 1.000] | 2 | <0.001 | <0.001 | <0.001 | 0.500 | - | **yes** |
| viewer-fixture | base | naive - orca | drones_lost | 1.000 | [1.000, 1.000] | 2 | <0.001 | <0.001 | <0.001 | 0.500 | - | **yes** |
| viewer-fixture | base | naive - orca | min_separation | 1.366 | [-0.826, 3.557] | 2 | 0.080 | 1.000 | 0.194 | 0.500 | - | no |
| viewer-fixture | base | naive - orca | task_completion | 0.000 | [0.000, 0.000] | 2 | 1.000 | 1.000 | 1.000 | 1.000 | - | no |
| viewer-fixture | base | naive - orca | path_length_mean | 0.142 | [-0.085, 0.370] | 2 | 0.080 | 1.000 | 0.194 | 0.500 | - | no |
| viewer-fixture | base | naive - orca | mean_speed | 0.601 | [0.427, 0.775] | 2 | 0.015 | 0.218 | 0.082 | 0.500 | - | no |

## Thoroughness

|  | covered | not covered |
|---|---|---|
| tag: mission | none | path, distribution, coverage, formation |
| tag: planning | none | online, offline |
| tag: world | none | static, dynamic |
| conditions | obstacles, wind, range_finder, neighbour_sensor, radio | gusts, wind_zones, jamming, ground_link, battery, turn_drones, gps_drift, neighbour_miss, velocity_bias, heading_drift, slow_position, range_errors |
| fault kinds | gps_jump, range_burst | gps_dropout, gps_noise, compass_drift, range_dead_beam, radio_loss, radio_delay, ground_link_loss, motor_weak, drone_failure, battery_drain |
| failure causes | command_not_followed | controller_error, drone_failure, battery_empty, missed_neighbour, gps_error, gps_noisy, neighbour_error, messages_lost, stale_ground_info, budget_overrun, fault_active, saw_it_coming, static_obstacle, unexplained |

Scenarios without tags: viewer-fixture.
