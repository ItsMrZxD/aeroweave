# How it was checked

For a reader who doubts. It says what was compared with what, where the simulator is wrong, and what failed.
Pass marks were written down before the code. Those of model 4 are in [its specification](model4.md), with a
numbered list of every later change to the text. No limit was moved, but one choice that decides a mark was
made after seeing estimates (amendment 3), and the list says so. This repository cannot prove the order: its
history starts with the finished work. Everything here is about a simulator. None of it is a certification.

## The physics

Model 4 is a drone as a rigid body on spinning rotors, with a battery, contact, downwash and turbulence. It was
checked in five ways.

- **Against textbook values.** Free fall, hover, spinning without outside forces and halved time steps.
- **Against a second version.** A plain Python version was written from [the specification](model4.md) alone,
  without a look at the engine's code. On 16 test flights it ends within 0.001 mm of the engine. Both come from
  this project, so a mistake in the specification itself would be in both.
- **Against recorded flights of a racing quad** (NeuroBEM, their own 13 test segments, not used for fitting):
  force error 0.613 N, against 0.805 N for the law of model 3, both fitted on other flights. The racing drone
  in `scenarios/3d/rotor-lab.json` has the published numbers instead, and with those it is 0.804 N.
- **Against recorded flights of a 45 g drone** (3 test flights): 0.0092 N against 0.0096 N, close to a tie. Half
  a second ahead the place is 0.11 m off when the recorded turning is used, and 0.71 m off when the model's own
  torques turn the drone. Guessing that it stays put is 0.68 m off, so there the model is of no use.
- **Against itself on other machines.** The same bytes on Windows, Linux and in browsers.

The recordings carry no licence, so they are not part of this repository. The numbers above come from them, and
the code that computed them is in `v3/phase1/recordings/`.

12 of 13 pass marks of model 4 were met. The miss is in the list below.

## Where the physics is wrong

- **Turning forces at speed.** On the recorded flights the predicted torque is almost 4 times worse than
  predicting none. A turning force that grows with speed is missing.
- **Downwash is too strong.** 62 cm below a small drone, the lower one keeps 70 % of its lift here; measured, 95
  to 98 %.
- **Numbers that are guesses.** Many numbers of the ready drones are guesses, above all inertia, drag area and
  gains.
- **Left out:** airflow round buildings, bending blades, stall, sinking into one's own downwash, vibration, fixed
  wings.

No whole mission has been compared with real drones.

## The same run everywhere

Model 4 uses its own sine, cosine and so on. Models 1 to 3 use the system's library, and their runs differ
between Windows and Linux. In the browser, 20 test flights have the same fingerprint in Chrome, Edge and
Firefox, and in Chrome and Firefox on GitHub's Windows and Linux machines. The fingerprint covers the true state
of every drone after every step, not the sensor readings. The engine built for the PC gets the commands that were
recorded in the page and must reach the same states; it does not run the page's pilots. All of this was on
ordinary 64-bit PC processors. Safari, phones and ARM processors were not tried.

`lab/test/links.json` holds the 20 links. This takes the engine out of the page, checks the links with it in
Node, and flies the same commands on your PC's engine:

```powershell
pwsh -NoProfile -File build.ps1
node lab/test/core_from_page.js
node --test lab/test/test_core.js
node lab/test/cases.js
python lab/test/native_check.py
```

## The rulebook

The rules were searched by flying them: 347 single rules, then rulebooks built up and cut down again. The result
was frozen in a commit. Then an exam was flown once, in two places and with two pilots the search had never
used (one of them known from earlier tests of a single rule): 1,591 of 6,400 drones failed with no rules and 390
with the rulebook. A random search with the same effort reached 542. The gain depends on how crowded it is: 53 %
fewer failures in the loosest traffic tried, 75 % at the exam's level, 78 % in the tightest.

What the exam cannot say: it is two places, simulated, with full sensing of neighbours within 25 m. Most of the
remaining failures are one pilot that flies into walls. [The rulebook](rulebook.md) has the rest.

## The shield

The proof has two parts. A program checks the numbers in exact fractions, without using any other code of this
project: 249 lines for model 2, 541 for model 3. The argument between the numbers is written out for a reader to check,
and nobody outside this project has reviewed it yet. It leans on these assumptions: a position reading within 0.70 m, wind at most 2 m/s (model 2) or 1 m/s and level (model
3), full motors, one shared book, and the drone of the certificate. The engine's default sensors have noise
with no bound and are not covered.

Then the engine was compared with the lemmas (5,120,000 and 9,425,975 ticks, no disagreement), hostile
controllers tried to make shielded drones crash (no touch), and shields damaged on purpose were flown to see
that the flights catch them. [The shield](shield.md) has the tables.

## What failed

Each of these is a miss or a mistake found on the way, with its number.

1. **The same run on Linux.** With the system's maths library, 29 of 29 test flights on Linux differed from
   Windows. The engine's model 4 got its own maths functions.
2. **The maths was too slow at first.** The first own `exp` was 4.4 times slower than the one on Linux, over the
   limit. It was rewritten.
3. **The engine in a browser** failed 1 of 508,074 C++ checks: the build record wanted a known C library name.
4. **Steering, 1 miss in 80 cases.** One ready drone, told to fly 12.8 m/s into an 8 m/s wind, never gets
   there. Its tilt limit is too small. The test expects this miss.
5. **Torque against real flights** is almost 4 times worse than predicting none.
6. **Published numbers only tie the old model.** With the numbers from the literature, model 4 has a force error
   of 0.804 N, against 0.805 N for the fitted model 3. It wins only with fitted numbers.
7. **Downwash** is too strong at a distance, as above. It was disclosed and left as it is.
8. **A time limit stopped fair code.** The browser lab's 50 ms limit for a visitor's controller also counted
   the wait for a busy page: 90 to 150 ms on a machine without a graphics card. The clock now starts when the
   code starts.
9. **A rival judged too harshly.** In the exam, 1,512 of the 1,779 corridor failures of "everyone keeps right"
   are drones that turned into a wall. That pass mark is weak evidence.
10. **The first rule for holding still did not close** in the model 3 proof. A new rule was needed, found before
    any code.
11. **Two holes in the first shield** were found by thinking, not by any test flight: a drone could claim room
    another was still in, and one could start moving before the next had reserved its start.
12. **A damaged shield was not caught.** One that never corrects its estimate flew 10 minutes without a touch.
13. **The shield does not carry over to model 4.** With its watchman off, 519 of 1,060 hostile flights touched.

## Run the checks

```powershell
pwsh -NoProfile -File build.ps1 -Test
python -m unittest discover -s tests
```

The second command runs over 1000 tests and takes long. Setting `AW_FAST=1` leaves out the slowest.
