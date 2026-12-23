# The rulebook

The question: what is a small set of rules that lets drones from different makers share a city's air? A rule
may only use what a drone senses, and never who made the other one. All of it is simulated, on engine model 4.
The rulebook is **tested, not proven**.

## The three rules

In order. "Always" rules shape the plan; of the others, the first that applies is followed.

1. When two drones will be closest within 4 seconds, less than 4 m apart level and 2.5 m in height, the lower
   one descends at 2 m/s.
2. Always fly in the height band of your direction (4 bands: east lowest, then north, west, south).
3. In the same situation as rule 1, the faster one climbs at 2 m/s, if it is not the lower one.

A drone needs room for this: at least 2 m above or below. Without it, one told to descend climbs instead, and one
told to climb descends. With no room either way it slows down to 40 % of its speed.

Height bands and "up or down when it gets close" are how airliners do it. The search was not told that, which
speaks for the method. It is no new idea.

## How they were found

A rule is *when, who, does what*: closest within 2 or 4 s (any meeting, head-on, from the side, overtaking),
someone below or above, many neighbours, or always; the one on the right or left, lower or higher, slower or
faster, or both; slows, stops, climbs, descends, turns, keeps right, or keeps to a height band. That gives 347
single rules.

1. Each single rule was flown.
2. A rulebook was built up rule by rule, adding the one that lowered failures most, up to 5.
3. Each rule was taken out again in turn. A rule whose removal changed little was dropped.
4. The rulebook was frozen in a commit, and only then was the exam flown, once.

The same number of flights was spent on random rulebooks of up to 5 rules, and their winner frozen too.

The search used open crossings, a low ceiling and city streets, with three kinds of pilot (flies straight,
ORCA, stops for others). The exam used a roundabout round a tower and a corridor with side entries, which the
search never saw, with two more pilots it never saw. One of them, the one that pushes itself away from others,
was known from earlier tests of a single rule; the other was new.

## The exam

400 flights, 6,400 drones an arm, 16 drones a flight. In every flight 2 ignore all rules and 2 have a sensor
fault. A drone fails if it crashes or has not arrived in time.

| Arm | Failed | Roundabout | Corridor | Trip time |
|---|---:|---:|---:|---:|
| No rules | 1,591 | 213 | 1,378 | 100 % |
| **The rulebook** | **390** | 25 | 365 | 98 % |
| Best random rulebook, same effort | 542 | 39 | 503 | 100 % |
| Only "the higher one climbs" | 636 | 63 | 573 | 99 % |
| Everyone keeps right | 1,911 | 132 | 1,779 | 110 % |
| ORCA in every drone (a yardstick, not a rule) | 439 | 7 | 432 | 101 % |

The pass marks were written down before the search, and all seven were met: at least 40 % fewer failures than
no rules, fewer than keep right and than the best random rulebook, trips at most 15 % longer, fewer failures
for pilots never seen (820 to 372), no rule whose removal helps, and better in each of the two places.

How crowded the air is was set before the search: tight enough that about a quarter of the drones fail without
rules in the places of the search. The exam got the middle of those settings, level 3 of 0 to 5. After the exam,
because a reader asked, its places and seeds were flown again at every level. Nothing was chosen with this:

| Level | Starts within | No rules | The rulebook | Fewer (95 % interval) |
|---|---|---:|---:|---:|
| 0, loosest | 5 m of the line, 2.5 m of one height | 781 | 368 | 53 % (49 to 57) |
| 1 | 4 m, 1.5 m | 1,020 | 376 | 63 % (60 to 66) |
| 2 | 3 m, 1 m | 1,280 | 396 | 69 % (66 to 72) |
| **3, the exam** | 2 m, 0.75 m | 1,591 | 390 | 75 % (74 to 77) |
| 4 | 1.5 m, 0.5 m | 1,834 | 412 | 78 % (76 to 79) |
| 5, tightest | 1 m, 0.3 m | 2,078 | 452 | 78 % (76 to 80) |

So the rules help at every level, and less in thin traffic. `python v3/phase3/crowding.py` flies this again.

What each rule is worth, at the exam's level:

| Without | Drones that fail |
|---|---:|
| rule 1 | 449 |
| rule 2 | 520 |
| rule 3 | 415 |
| (all three) | 390 |

With 4 of 16 ignoring the rules 453 fail, with 8 of 16 707.

## What the exam cannot say

- Of the 390 that still fail, 364 are one pilot that pushes itself away from others and into a wall. No rule
  here is about walls. Between drones the rules nearly solve it as long as most keep to them: 1,157 drones hit
  another one without rules, 24 with them. With 4 of 16 ignoring the rules it is 110, with 8 of 16 it is 382.
- "Keep right" is judged too harshly. 1,512 of its 1,779 corridor failures are drones that turned into a wall,
  and most of these pilots do not see walls. In the roundabout, which has room, it does beat no rules.
- Rule 3 is the smallest gain. All of it is in the corridor. It would be the first to drop.
- ORCA in every drone does better than the rulebook in the roundabout and worse in the corridor.
- "Smallest" means that no single rule can go. Not every pair or other rulebook was tried.
- Every drone senses its neighbours within 25 m, and there is room above and below. The model's downwash is
  too strong at a distance, and the drones' numbers are guesses by one common rule.
- Two places. Others may need other rules.

## See it and fly it again

[The page](https://itsmrzxd.github.io/aeroweave/rulebook.html) shows a flight of the exam with and without each rule. Part of the exam
can be flown again and compared flight by flight:

```powershell
pwsh -NoProfile -File build.ps1
python v3/phase3/again.py
```

The code is in `v3/phase3/`, with the results it is compared with in `v3/phase3/results/`.
