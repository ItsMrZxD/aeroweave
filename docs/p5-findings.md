# P5 Phase-0 kill-gate findings

Measured 2026-12-13 on one Windows 11 PC (g++ 16.2, Python 3.14.3) and, for the
cross-platform part, from the GitHub Actions run of commit `50df8f5` (before the P5
commits). They describe this simulator on these toolchains and nothing else.

## (a) Where determinism holds

**Same PC, same binary: it holds for native controllers.** `examples/determinism_proof.py`
(5 reruns each) classifies:

| Controller | Class | Paired testing |
|---|---|---|
| `GoToWaypoint`, with a fault schedule | D0 (same bytes) | yes |
| one that writes clock readings into its notes | D1 (other bytes, same result) | yes |
| one that steers by the clock | D2 (stochastic) | no |
| one that uses the global `random` module | D2 | no |

In `assurance-bench-1` the courier pair and the saved pilot are D0.

**Across compilers and PCs on Windows: the pinned runs matched.** The frame hashes are
pinned on the PC above (g++ 16.2, UCRT). The Windows CI job (another machine, g++ 15.2,
MinGW-Builds) asserts the same hashes and passed (906 tests).

**Windows to Linux: it does not hold.** The Linux CI job (g++ 15.2) reports differences
in 63 of the pinned hashes (58 from the C++ tests, 5 from the Python tests). The cause
was found later: the system's maths library. Engine model 4 has its own maths functions and
gives the same runs on both systems; models 1 to 3 still differ.

**Limits of what was tested**

- D0/D1/D2 are judged by `qualify()` in one process on one toolchain. It never compares
  two machines; the cross-platform result above comes from the pinned hashes.
- Only the pinned scenarios were compared across machines. Whether the STL verdicts of a
  campaign agree between Windows and Linux was not measured.
- No other processor architecture (ARM, for one) was tried.
- D0 means "no difference seen in these reruns", not a proof.

**Consequence.** A head hash is expected again only for the same commit, engine binary,
Python and PC. A bundle checks offline anywhere; flying it again elsewhere may not give
the same bytes.

## (b) Does paired testing beat the simple baselines?

**Yes, modestly, and only where version A itself fails some of the time.** It does not
where A never fails.

`examples/regression_proof.py`, 200 campaigns, 200 pooled cases per stratum, level 5 %.
The baseline is one look, unpaired, at the largest number of flights the gate may use.

False alarms, A against an equivalent version:

| Test | False alarms of 200 | Called "no regression" |
|---|---|---|
| gate, paired (against a rebuild) | 0 | 100 % |
| gate, unpaired (A itself) | 0 | 0 % |
| baseline, pooled | 1 | 6 % |
| baseline, by stratum | 3 | 6 % |

Detection:

| Mutant | Adds failures | Gate | Baseline, pooled | Baseline, by stratum |
|---|---|---|---|---|
| speed -3 % | 6.2 % | 88 % | 38 % | 84 % |
| speed -6 % | 7.7 % | 100 % | 92 % | 100 % |
| pause, 2 steps | 1.0 % | 2 % | 2 % | 4 % |
| pause, 6 steps | 5.2 % | 96 % | 41 % | 80 % |
| linger after GPS returns | 7.7 % | 100 % | 94 % | 100 % |
| blind flight (not held out) | 8.0 % | **30 %** | 100 % | 100 % |

Flights per campaign: gate 359 on average, baseline 480. Over the five held-out mutants,
gate minus the stronger baseline: **+3.3 points** (95 % interval +1.5 to +5.1).

**The negative results**

- **The gate is much worse on the blind-flight bug: 30 % against 100 %.** It breaks a
  requirement that A never breaks, so pairing has no shared noise to cancel, and the gate
  keeps part of its flights for held-out confirmation, looks several times and corrects
  for many tests.
- **A 1 % effect (2-step pause) is found by neither**: 2 to 4 %.
- **The advantage over a stratified baseline is small** (+3.3 points). The large gaps are
  against the pooled baseline.
- **The demo was revised once.** With a slack on-time deadline (16.5 s) and a first set of
  mutants, the gate did not beat the baseline (-13.5 points, as recorded by the P5d
  build; not re-run here).

**Where it clearly pays off** is showing that nothing got worse: the paired gate called
"no regression" in every rebuild campaign, the baselines in 6 %.

### How the on-time deadline was chosen

The 14 s deadline in `specs/regression.json` was set from **version A's own finishing
times**, at about their 70th percentile (in the pool of this run A misses it in 0 %,
64 % and 39 % of the calm, dropout and gust cases: 34 % overall). No candidate's data was
used, and the held-out mutants were written down before they were flown, so it is a
pre-registration. It is also a choice that favours pairing: a requirement that A never
misses would not show the effect above.

## What this means for using the gate

- Use it to show non-inferiority, and to find small shifts in a requirement the baseline
  version already fails now and then.
- For "something that never happened now happens", also run falsification (guide
  section 13) or a plain large rate measurement. Do not rely on the gate alone.
