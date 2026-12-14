# Experiment: viewer-sensitivity

- Purpose: exploratory (findings are leads, not yet confirmed)
- Started 2026-11-29T23:44:49-06:00, 1 workers
- Engine aeroweave-core 0.2.0, Python 3.14.3, commit 54ba08dd0d68f45e90f908522502ff44cd631668
- 1 scenarios x 1 variants x 2 controllers x 2 seeds = 4 runs
- Seeds: 1, 2
- Preset: default (one of a sensitivity run)

## Summary

Mean ± half-width of the 95% confidence interval (Student's t); success: rate [95% Wilson interval]. "boot a to b": for skewed metrics, the 95% percentile bootstrap interval of the mean (2000 resamples), which rules use. "-": no value.

| scenario | variant | controller | n | errors | success | task done | collisions | drones lost | min gap (m) | path (m) | turn (rad/m) | speed (m/s) |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| viewer-sensitivity | base | naive | 2 | 0 | 0% [0, 66] | 0.00 ± 0.00 | 0.00 ± 0.00 | 0.00 ± 0.00 | 8.82 ± 0.14 (boot 8.81 to 8.83) | 1.8 ± 0.0 (boot 1.8 to 1.8) | 0.277 ± 0.056 | 1.82 ± 0.00 |
| viewer-sensitivity | base | orca | 2 | 0 | 0% [0, 66] | 0.00 ± 0.00 | 0.00 ± 0.00 | 0.00 ± 0.00 | 8.82 ± 0.14 (boot 8.81 to 8.83) | 1.8 ± 0.0 (boot 1.8 to 1.8) | 0.277 ± 0.056 | 1.82 ± 0.00 |

## Pass rates

| scenario | variant | controller | pass | fail | error | pass rate [95% CI] |
|---|---|---|---|---|---|---|
| viewer-sensitivity | base | naive | 0 | 2 | 0 | 0% [0, 66] |
| viewer-sensitivity | base | orca | 0 | 2 | 0 | 0% [0, 66] |

## Why runs failed

A failure is a collision, a lost drone or a controller error. Its first flagged factor is the first factor present, in priority order, shortly before it: a correlation, not a cause (explanations.json of a run says more). Normal flight (same moments): for each failure, up to 3 windows of other drones that had none, ending at the same time; a random window of the run where there was no such drone. Shares with their 95% Wilson interval, which treats the cases as independent. Factors are not exclusive; one stands out if its interval in failures lies above the one in normal flight. wind and degraded_sensors are context, never the first flagged factor.

No failures: viewer-sensitivity / base / naive; viewer-sensitivity / base / orca.

## Rules

0 of 2 passed.

A rule on a mean or a rate is judged on its 95% interval: >= and > on the lower bound, <= and < on the upper bound (the bootstrap interval for skewed metrics). "bound": "point" in a rule compares the value itself. p: one-sided test that the rule holds (rates: exact binomial; means: t-test). p (Holm): corrected over the 0 tested rules. Pass/fail uses the uncorrected interval; a pass also survives the correction if p (Holm) is at most 0.025.

| scenario | variant | controller | rule | value | judged on | p | p (Holm) | result |
|---|---|---|---|---|---|---|---|---|
| viewer-sensitivity | base | naive | mean(path_length_mean) <= 1.5379 | 1.794 | value 1.794 | - | - | **FAIL** |
| viewer-sensitivity | base | orca | mean(path_length_mean) <= 1.5379 | 1.794 | value 1.794 | - | - | **FAIL** |

## Paired comparisons

Mean difference over the seeds both controllers have, with its 95% t-interval (not corrected). p: paired t-test. Wilcoxon p: signed-rank test (exact up to 25 non-zero differences), not corrected. r: seed-wise correlation of the two controllers' values; below 0.3, sharing the seed paired them poorly. Significant after correction: the corrected value is at most 0.05. Listed: the main metrics, and any other whose interval excludes 0 (all are in summary.json); the corrections count every comparison, listed or not.

Exploratory. Correction: Holm over 17 comparisons (decides "significant"); Benjamini-Hochberg q over 17.

| scenario | variant | a - b | metric | mean difference | 95% CI | n | p | p (Holm) | q (BH) | Wilcoxon p | r (seeds) | significant after correction |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| viewer-sensitivity | base | naive - orca | collisions | 0.000 | [0.000, 0.000] | 2 | 1.000 | 1.000 | 1.000 | 1.000 | - | no |
| viewer-sensitivity | base | naive - orca | drones_lost | 0.000 | [0.000, 0.000] | 2 | 1.000 | 1.000 | 1.000 | 1.000 | - | no |
| viewer-sensitivity | base | naive - orca | min_separation | 0.000 | [0.000, 0.000] | 2 | 1.000 | 1.000 | 1.000 | 1.000 | - | no |
| viewer-sensitivity | base | naive - orca | task_completion | 0.000 | [0.000, 0.000] | 2 | 1.000 | 1.000 | 1.000 | 1.000 | - | no |
| viewer-sensitivity | base | naive - orca | path_length_mean | 0.000 | [0.000, 0.000] | 2 | 1.000 | 1.000 | 1.000 | 1.000 | - | no |

## Thoroughness

|  | covered | not covered |
|---|---|---|
| tag: mission | none | path, distribution, coverage, formation |
| tag: planning | none | online, offline |
| tag: world | none | static, dynamic |
| conditions | none | obstacles, wind, gusts, wind_zones, jamming, ground_link, range_finder, battery, turn_drones, neighbour_sensor, radio, gps_drift, neighbour_miss, velocity_bias, heading_drift, slow_position, range_errors |
| fault kinds | none | gps_dropout, gps_noise, compass_drift, range_dead_beam, radio_loss, radio_delay, ground_link_loss, motor_weak, drone_failure, battery_drain, gps_jump, range_burst |
| failure causes | none | controller_error, drone_failure, battery_empty, missed_neighbour, gps_error, gps_noisy, neighbour_error, messages_lost, stale_ground_info, command_not_followed, budget_overrun, fault_active, saw_it_coming, static_obstacle, unexplained |

Scenarios without tags: viewer-sensitivity.
