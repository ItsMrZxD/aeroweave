# The shield

A layer between any controller and a simulated drone. It passes on what the controller asks for while that
is safe, and flies something else when it is not. The claim, under the assumptions below, whatever the
controllers ask:

1. a shielded drone's body never touches a wall (a fence or any convex obstacle);
2. two shielded drones' bodies never touch;
3. the same for any number of shielded drones.

For engine models 2 and 3 there is a proof of the method, and a program checks its numbers. The program that
flies it, its geometry and its book are tested, not proven. For model 4 the shield is tested, and it does not
carry over. All of this is about the simulator. Nothing here is a certification.

## The idea

- **Only clean commands.** The shield sends no command that could reach a motor, tilt or airspeed limit.
  Then the engine's flight rule is exactly the simple lag it is written as, and the wind cancels.
- **A plan in hand.** The shield always holds a complete plan: the next command, braking to a stop, then
  holding there. It simulates that plan itself. That is the nominal flight.
- **Reserved space.** The proof says how far the truth can be from the nominal flight. The space of a plan is
  every nominal position widened by that radius and the body.
- **One rule.** Each control step the shield tries a new plan that starts with what the controller asked. If
  its space is free of walls and of what other drones have reserved, it becomes the plan in hand. If not, the
  shield flies the next command of the old plan.

Safety never depends on which new plans are tried, only on the test they must pass. The old plan can always be
flown on, so there is always a safe command.

## Use it

Save this as `two_drones.py` in the repository root. Two drones fly at each other, first bare, then shielded.

```python
# two_drones.py
import math
import sys

sys.path[:0] = ["python", "v3/phase4"]

import space
from aeroweave import Command, DroneController, run
from shield import Shield

SCENARIO = {
    "format": 1, "name": "two-shielded", "time_limit": 20,
    "world": {"width": 60, "height": 40},
    "obstacles": [{"type": "rect", "x": 28, "y": 8, "w": 4, "h": 8}],
    "drone_types": {"q": {"sensors": {"position_noise": 0, "velocity_noise": 0}}},
    "drones": [{"id": 0, "type": "q", "x": 8, "y": 20}, {"id": 1, "type": "q", "x": 52, "y": 20}],
}


class Ram(DroneController):
    """Full speed at the other drone's side, whatever is in the way."""

    def reset(self, drone_id, info):
        self.speed = 8.0 if drone_id == 0 else -8.0

    def step(self, obs):
        return Command.velocity(self.speed, 0.0)


book = space.Book(space.walls_of(SCENARIO))      # one book for all drones, with every wall in it
for name, controller in (("bare", Ram), ("shielded", lambda: Shield(Ram, book))):
    result = run(SCENARIO, controller, seed=0)
    print(name, "- collisions:", result.metrics["collisions"], result.error or "")
```

```powershell
python two_drones.py
```

It prints 2 collisions for the bare drones and 0 for the shielded ones. For model 3 use `shield3`.

- **All drones of a flight share one `Book`,** and the book must know every wall. The shield does not look at
  obstacles by itself; `space.walls_of(scenario)` takes them from the scenario.
- The controller must send velocity commands. Anything else counts as "stop".
- `reset()` refuses a scenario that visibly breaks an assumption below: another kind of drone, sensors with noise,
  too much wind, gusts, faults, a wall the book does not know. **The engine's default sensors are refused,** because their
  noise has no bound.
- If a reading does not fit during the flight, the shield gives up: it warns, notes `shield_alarm`, stops the drone and
  promises nothing from then on.

## Known work

The pattern is not new: always hold a plan that is known to be safe, and take a new one only after it passes the
test. [RMADER](https://arxiv.org/abs/2303.06222) does it for drones that share timed paths and proves it for late
messages. [R3R](https://arxiv.org/abs/2510.06436) does it with backup paths that are safe for ever, and assumes that
paths are flown exactly. Here position errors, wind and the engine's own steps are part of the proof, and the book of
reservations is assumed to answer at once.

## Assumptions

Both models:

- The drone is the one in the certificate, with its motors at full strength and no faults.
- The position reading is within `E` = 0.7072 m of the truth and fresh every control step.
- It starts at rest, with room for its first hold. A control step is 4 engine ticks.
- All drones are shielded and share one **book** of reservations, which answers within the control step, one
  request at a time. A request with no answer counts as refused.

Model 2 adds: wind at most 2 m/s, free to change every tick, with no gust process (it has no bound). Anything
else that pushes the drone is at most 0.1 m/s^2.

Model 3 adds: wind level and at most 1 m/s, free to change every tick, no gusts, **no other push**. The drone
stays clear of the ground, roofs and ceiling. The claim is about level distance.

The speed reading is not used by the proof. The shield watches it: if a reading is further from the nominal
flight than the assumptions allow, an assumption is broken. The shield says so (`alarm`), brakes, and claims
nothing from then on.

The engine's default sensors add noise with no bound. The claim does not cover them. In five trial flights with
them, both shields gave up every time and no drone arrived.

## Mathematics for model 2

`h` tick, `tau` response time, `d` drag, `A` max_accel, `V` max_speed, `rho = 1 - h/tau`, `c = tau - h`,
`eta = D h + eps` (`D` the other push, `eps` rounding). All lengths are Euclidean.

**Lemma 1, error of the speed.** While every command is clean, the true speed follows
`v' = rho v + (1 - rho) t + e` with `|e| <= eta`, and the nominal one the same without `e`. So
`|v - vbar| <= Z = eta tau / h` for ever, from a start at rest.

**Lemma 2, clean.** At a tick, a command `t` is clean if, with the nominal speed `vbar` before it,

    |(t - vbar)/tau + vbar d| + Z (1/tau - d) + W d <= A,   |t| <= S,   |vbar| <= S,   S = V - W - Z.

Then the engine's limit on acceleration and its cut to `V` do nothing. The demand is the length of an affine
function of `vbar`, and `vbar` moves on the segment to `t`, so checking both ends is enough.

**Lemma 3, error of the place.** `X = (x - xbar) + c (v - vbar)` changes by `tau e` per tick, exactly. With
rounding of the place the bound grows by `tau eta + eps` per tick. So from a start within `r0`:
`|x - xbar| <= r(k) = r0 + 2 c Z + k (tau eta + eps)`.

**Lemma 4, holding.** Let `xs = xbar + c vbar` when braking ends. From then on the command is
`t = -q (xm - xs)`, `xm` the reading. `Y = x + c v` changes by `n h t + n tau e` per control step. With `u` the
largest hold speed and `vh = u + Z`: if `|Y - xs| <= R` at the start of a hold and

    R >= E + c vh + tau eta / (q h),   u >= q (R + c vh + E),   q n h <= 1,

then `|Y - xs| <= R` for ever and `|x - xs| <= R + c vh`. So holding lasts without limit.

**Lemma 5, a new plan** may start from the fresh reading (`xbar = xm`, `r0 = E`) or from the nominal place.
The nominal speed is carried on, never reset. A plan may only start with `|X|` below a number of the
certificate, so that the error cannot pile up.

**Theorem.** By induction over control steps, each drone is inside the space of its plan in hand at every
tick. That space is free of walls, and disjoint from every other drone's space in the book, because a new plan
replaces the old one only if this holds for it.

Two points the induction needs, both about the book: it holds the space of the step being flown from its
start, and the first control step only reserves, for all drones together.

## Mathematics for model 3

Model 3 has a thrust vector with a lagged size and a lagged direction, so an error no longer just adds up.
The bound comes from contraction: a measure of the error that shrinks every tick.

**The rule.** `s_u, s_d` are the shares of the size lag up and down, `k` the share of the direction lag,
`a = 1/tau - d`, `g` gravity. Per tick, all vectors 3D, `w` the level wind:

    fw = (t - v)/tau + (v - w) d + g      F' = F + s (Fw - F),  F = |f|, Fw = |fw|, s = s_u if Fw > F else s_d
    u' = ((1-k) f/F + k fw/Fw) / len      f' = F' u'      v' = v + (f' - g - (v - w) d) h      x' = x + v' h

while no limit acts. The shares hold `exp`: the certificate has rational values, and the checker proves by
series that they are within a stated distance, which goes into the rounding.

**The norm.** `P = [[p, r], [r, 1]]`. At thrust `f` a small error `(dv, df)` is measured as `(dv, y)` with
`y = (part of df along f) + (F0/F)(part across f)`, in `P x I3`. `iv, iy` are the square roots of the diagonal
of `P^-1`: `|dv| <= iv z` and `|y| <= iy z` for an error of size `z`. The distance `Z` of two states is the
length of the shortest path between them.

**Lemma B1, levels.** A level is a region: tilt of `f` and `fw`, the angle between them, their sizes and their
ratio all within stated limits. In it one tick maps an error to a smaller one: `size' <= q size`. The checker
goes through cells of the angle and in each tests `q^2 P - J^T P J >= 0` exactly at a rational angle, with a
proven margin for the rest of the cell. The same machinery bounds the kick of the wind.

**Lemma B2, the tube.** If the nominal tick and everything within distance `Z` of it lies in level `i`, then
after the tick the distance is at most `q_i Z + kick_i + rounding`. The shield carries `Z` along, tick by tick.

**Lemma B3, the place.** With `c = tau - h` and `G = tau h / k`, `X = dx + c dv + (1-k) G df` (level parts,
truth minus nominal) changes per tick by exactly `G rem`, with `rem = df' - (1-k) df - k dfw`. The wind drops
out. `rem` is zero for a linear lag, and in each level it is bounded by `cf |y| + cw |dfw|`.

**Lemma B4, clean.** The shield checks per nominal tick, margins added, that no limit can act for the truth,
and which level fits. A plan with a tick that fits no level is refused.

**Holding.** A first rule, holding from the reading as in model 2, does not close: a reading may jump by `2E`
every step, and no numbers satisfy both the levels and the hold. The rule used is:

- The hold command comes from the shield's own estimate, `t = -q (Yb - xs)` with `Yb` the nominal
  `x + c v + (1-k) G f`, and `xs = Yb` when the hold starts. So commands change very slowly and the calmest
  level is enough for ever.
- If the estimate is further than `rho` from the reading, it is shifted towards it by at most `sigma` per
  control step. When `|X|` gets near its bound `BX`, the reading forces such a shift, which takes off more
  than a step adds. So `|X| <= BX` for ever.
- The hold disc covers `BX`, how far `Yb` can move, and the speed and thrust parts.

The checker shows each of these as a condition of its own (`Hold 1` to `Hold 7`).

## What checks what

| Part | Checked by |
|---|---|
| The numbers of the certificate | `v3/phase4/checker.py` (249 lines, model 2) and `checker3.py` (541 lines, model 3), exact fractions, no other code of this project |
| The argument between the numbers | No program. It is written out above and in the checkers' comments, and nobody outside this project has reviewed it yet |
| The engine against the lemmas | `conformance.py` and `conformance3.py`: real engine ticks against every bound |
| The geometry, the book and the shield's own code | Tests and hostile flights. These parts are not proven |

The bound on rounding is assumed, not derived. The largest difference seen between engine and rule was 2.1e-12;
the certificate of model 3 allows 1e-8.

The numbers of the proof and a short version of every test, about two minutes:

```powershell
python v3/phase4/checker.py
python v3/phase4/checker3.py
python v3/phase4/test_phase4.py
python v3/phase4/test_phase4b.py
```

## Results

| Check | Model 2 | Model 3 |
|---|---:|---:|
| Damaged certificates rejected | 26 of 26 | 35 of 35 |
| Real engine ticks that agree | 5,120,000 | 9,425,975 |
| Hostile flights, at walls | 2,000, 0 touches | 2,000, 0 touches |
| Hostile flights, pairs and swarms | 1,300, 0 touches | 1,300, 0 touches |
| The same flights without the shield that touched | 3,294 of 3,300 | 3,297 of 3,300 |
| Damaged shields caught | 7 of 7 | 6 of 6 |
| Starts braking before a wall from 5.65 m/s, worst reading | 5.6 m | 8.6 m |
| Trip time among obstacles, against no shield | 1.01 times | 1.54 times |

The first six rows also passed on GitHub's Windows and Linux machines. Braking and trips were measured on one PC.

The stored results are in `v3/phase4/results/full/`. To fly them again, with 4 processes on a desktop PC:

| Command | Rows | Takes about |
|---|---|---:|
| `python v3/phase4/broken.py`, `broken3.py` | damaged certificates | 1 min |
| `python v3/phase4/conformance.py`, `conformance3.py` | engine ticks | 3 min |
| `python v3/phase4/attack.py`, `attack3.py` | hostile flights, damaged shields | 6 and 26 min |
| `python v3/phase4/price.py`, `price3.py` | braking, trips, blocking | 5 and 12 min |
| `python v3/phase4/hunt.py` | the search for a touch, model 2 | 24 min |
| `python v3/phase4/attack4.py` | model 4 | 6 min |

## What it costs and where it stops

- **Safe is not the same as arriving.** Shielded drones that fly straight at their goals across a circle block
  each other for good: 29 of 40 runs on model 2, 40 of 40 on model 3. With a controller that keeps right, none
  of 40.
- **It needs room.** On model 3 a hold takes a disc of about 1.5 m radius.
- **The margin on position error is small.** On model 2, a search found a touch with an error a quarter larger
  than assumed.
- **A damaged shield that was not caught.** On model 3, one that never corrects its estimate while holding flew
  10 minutes without a touch. The proof covers that rule; no test flight shows that it is needed.
- **Computing time.** On model 3 the Python shield takes 8 ms a step at the 95th percentile and 98 ms at worst.
  A control step is 20 ms.

## Model 4: tested, not proven, and it does not carry over

The model 3 shield was flown unchanged on four drones of model 4, 1,060 hostile setups, three ways. Nothing was
tuned.

| Way | Flights with a touch | Flights with an alarm |
|---|---:|---:|
| Shield with its watchman | 0 of 1,060 | 1,017 |
| Shield, watchman off | 519 of 1,060 | off |
| No shield | 1,058 of 1,060 | none |

The 0 in the first row is no success. After the alarm the drone is told to stop and nothing is promised, so it
mostly hovers. The shield's picture of where the drone is goes wrong: within 2 s it can be 5.58 m off. These
drones also answer differently from the one in the certificate, so the gap is not only the rotors. A shield for
real drones would need its own proof for each kind of drone.
