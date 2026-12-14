# Sensitivity: viewer-sensitivity

- Presets: default, harsh (python/aeroweave/presets.py says what each changes)
- Started 2026-11-29T23:44:49-06:00, 1 workers
- Engine aeroweave-core 0.2.0, Python 3.14.3, commit 54ba08dd0d68f45e90f908522502ff44cd631668
- The same 2 seeds under every preset: 1, 2

## Does the conclusion survive?

**Conclusion changes under: harsh (rule mean(path_length_mean) <= 1.5379 passes on viewer-sensitivity / base / naive)**

Changes against the baseline preset (default): 1. Newly clear, not counted: 0. The conclusion is each rule's pass or fail, and the direction of each paired comparison on the conclusion metrics (path_length_mean, success): a - b higher or lower if its 95% interval (not corrected for the number of comparisons) excludes 0; success and other rates count as 0 or 1 for every seed. It changes if a rule flips, or a direction the baseline has turns into the opposite or into no clear difference. A comparison that is unclear in the baseline and clear under another preset is newly clear. Other metrics are exploratory; those unclear under every preset are left out. Metrics that depend on how fast the PC is are not compared.

| where | rule or metric | default | harsh | result |
|---|---|---|---|---|
| viewer-sensitivity / base / naive | rule mean(path_length_mean) <= 1.5379 | **FAIL** | pass | **changes** |
| viewer-sensitivity / base / orca | rule mean(path_length_mean) <= 1.5379 | **FAIL** | **FAIL** | same |
| viewer-sensitivity / base / naive - orca | path_length_mean | no clear difference | no clear difference | same |
| viewer-sensitivity / base / naive - orca | success | no clear difference | no clear difference | same |

## Reports per preset

| preset | runs | errors | rules passed | report |
|---|---|---|---|---|
| default | 4 | 0 | 0 of 2 | [default/report.md](default/report.md) |
| harsh | 4 | 0 | 1 of 2 | [harsh/report.md](harsh/report.md) |
