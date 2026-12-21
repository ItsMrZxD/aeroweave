# AEROWEAVE release notes

## Polish update (2026-12-21)

No new features. The engine and all recorded runs are unchanged, byte for byte.

**Fixed**
- Failure replays on 3D runs lost how far above or below each neighbour was: during a
  replay every other drone looked level with the observer. Intervention effects and
  verdicts of 3D runs whose controller uses neighbour heights can change; run those again.
- Seven examples ignored `--help` and just ran, and two of them rewrote a file of the
  repository. They now answer it, refuse bad numbers with a message, and work from any
  folder. `defend_the_barn.py` writes its scenario only with `--save`.
- `defense_bench.py --seeds 1` crashed, because one value has no interval.
- Viewer: in a small window the charts pushed the map away and ran into the event list.
  On a narrow screen the map and the play controls now come first.
- Viewer: opening a run by link could fail with "Failed to fetch" on a busy PC. It asks
  again now. The same cause made the viewer tests fail now and then.

**Better**
- Failure replays and defense runs take less time.
- Viewer: units on metrics, and words instead of keys such as "aoi mean".
- User guide: a section on the [defense lab](guide.md#15-defense-lab), and no more links
  to files that are not there.

## First release (milestones M0-M7 and P1-P5)

A virtual laboratory for autonomous aerial systems. No dependencies: a C++ engine,
Python on top, a replay viewer in one HTML file.

**Simulation**
- Fleets from 1 to 1000 drones, 2D (engine models 1 and 2) or 3D (model 3), with noisy
  sensors, radio, wind, obstacles, voxel worlds, battery and injected faults.
- Same engine binary, platform, scenario and seed: the same run.
- World editor, and import of worlds from STL, OBJ, glTF, PNG and DXF.

**Analysis**
- Experiments with confidence intervals and paired comparisons, frozen benchmarks.
- Failure explanations, counterfactual replay, failure search (genetic and random).
- Replay viewer (2D and 3D), MCAP export for Foxglove.

**Bring your own AI**
- Gymnasium-style environment, vectorised environment, IMU, a pure-Python trainer and
  policy files.

**Defense lab**
- Teams and protected zones, detection sensors, tracking, a built-in defender, metrics, a
  frozen benchmark and a blind-spot search. You can plug in your own intruder controller.
  It is a simulation study of detect, track, decide and respond; nothing is validated
  against real sensors or vehicles.

**Assurance layer**
- STL requirements with robustness, fault schedules and determinism classes, falsification
  with minimal counter-examples, regression gating, evidence bundles with a claim ledger
  and an offline checker, and the frozen smoke test `assurance-bench-1`.

## Known limits

- No sim-to-real evidence. Model 3 is a point mass with a thrust vector, not a rotor
  model. Nothing here is a certification or a statement about any standard.
- Byte-identical runs are not promised across platforms; Linux differs from Windows.
- Paired regression testing is weak on failures the old version never had. See
  [p5-findings.md](p5-findings.md).
- Controllers and policies are ordinary Python, run with your rights and no sandbox.

## Later, not in this release

- [External autopilot bridge](p5-external-sut-spec.md) (PX4, ArduPilot): specified only.
- Real flight logs, a second engine, real drones.

## License

GNU General Public License v3.0 or later (`SPDX-License-Identifier: GPL-3.0-or-later`);
full text in [LICENSE](../LICENSE). The repository is private and is not published; the
GPL's distribution terms bind only if and when it is ever conveyed to others.
