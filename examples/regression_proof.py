"""Proof of statistical regression gating (docs/p5-spec.md, P5d).

    python examples/regression_proof.py [--campaigns N] [--pool N] [--workers N]

Version A is Courier (examples/couriers.py). The candidates are a neutral rebuild
of it, which should pass, and versions with a regression put in on purpose.
The profile is profiles/regression-round.json (calm, a GPS dropout, gusts) and
the requirements are specs/regression.json.

  1 real       regress() flies A against the rebuild and against BlindCourier;
               a case of the differential set is shrunk to a minimal repro
  2 repeat     the same seeds give the same report
  3 pool       every version is flown on a pool of cases, once
  4 A/A        many campaigns drawn from the pool: how often is A, or its rebuild,
               called a regression?
  5 mutants    the gate against the simple baseline: both versions on their own
               random cases, one look, the same largest number of flights

Where pairing helps, and where it does not. It helps with a requirement that A
itself fails now and then (on-time): the shared noise cancels and only what B
changed is left. With a requirement A never breaks (no-fly against BlindCourier)
there is nothing to cancel, and the gate, which keeps half of its flights for
held-out confirmation, finds LESS than the fixed-N test. Both are printed.

The held-out mutants (HELD_OUT) were written down before any of them was flown,
and no setting of the gate (its defaults) or of the baseline was chosen with
them. The demo itself was revised once: with a slack on-time deadline (16.5 s,
which A rarely missed) and a first set of mutants, the gate did not beat the
baseline. The deadline is now set from A alone. Campaigns draw from a finite
pool, with replacement, so the rates are those of the pool.
"""

import argparse
import math
import os
import random
import sys
import tempfile
from concurrent.futures import ProcessPoolExecutor

import common  # also puts python/ on the import path

from aeroweave import (Command, Profile, Trace, calibrate, check_specs, gate,
                       load_specs, minimise, outcomes_of, regress, run)
from aeroweave.regression import LOOKS
from aeroweave.stats import paired_rate, wilson
from couriers import BlindCourier, Courier

PROFILE = common.ROOT / "profiles" / "regression-round.json"
SPECS = common.ROOT / "specs" / "regression.json"
ALPHA = 0.05
POOL_SEED = 40000


class Rebuilt(Courier):
    """The neutral rebuild: the same law, written another way."""

    def step(self, obs):
        if "position" not in obs.fresh:
            return self.blind()
        while self.next < len(self.waypoints):
            x, y, radius = self.waypoints[self.next]
            if math.hypot(x - obs.x, y - obs.y) > radius:
                break
            self.next += 1
        else:
            self.last = Command.hold()
            return self.last
        vx, vy = (x - obs.x) / 0.5, (y - obs.y) / 0.5
        speed = math.sqrt(vx * vx + vy * vy)
        if speed > self.max_speed:
            vx, vy = vx / speed * self.max_speed, vy / speed * self.max_speed
        self.last = Command.velocity(vx, vy)
        return self.last


class Slower(Courier):
    """A lower top speed."""

    factor = 0.97

    def reset(self, drone_id, info):
        super().reset(drone_id, info)
        self.max_speed *= self.factor


class MuchSlower(Slower):
    factor = 0.94


class Hesitant(Courier):
    """Stops for a few control steps at each waypoint it reaches."""

    steps = 2
    wait = 0

    def step(self, obs):
        before = self.next
        command = super().step(obs)
        if self.next > before:
            self.wait = self.steps
        if self.wait:
            self.wait -= 1
            return Command.hold()
        return command


class VeryHesitant(Hesitant):
    steps = 6


class Linger(Courier):
    """After GPS comes back it waits 0.4 s before it goes on."""

    wait = 0

    def step(self, obs):
        if "position" not in obs.fresh:
            self.wait = 10
        elif self.wait:
            self.wait -= 1
            return Command.hold()
        return super().step(obs)


HELD_OUT = {"speed-3%": Slower, "speed-6%": MuchSlower, "pause-2": Hesitant,
            "pause-6": VeryHesitant, "linger": Linger}
MUTANTS = {**HELD_OUT, "blind": BlindCourier}      # BlindCourier: known from before
VERSIONS = {"A": Courier, "rebuild": Rebuilt, **MUTANTS}


def fly(job):
    """(version, stratum, seed) -> {spec id: Outcome}; runs in a worker."""
    version, stratum, seed = job
    profile = Profile.load(PROFILE)
    with tempfile.TemporaryDirectory() as folder:
        random.seed(seed)
        result = run(profile.scenario(stratum, seed), VERSIONS[version], seed,
                     runs_dir=folder, name="case")
        return outcomes_of(result, load_specs(SPECS))


def build_pool(strata, size, calibration, workers):
    jobs = [(v, s, POOL_SEED + i) for v in VERSIONS for s in strata for i in range(size)]
    jobs += [("A", s, POOL_SEED - 1 - i) for s in strata for i in range(calibration)]
    with ProcessPoolExecutor(workers) as pool:
        flown = dict(zip(jobs, pool.map(fly, jobs, chunksize=8)))
    table = {v: {s: [flown[v, s, POOL_SEED + i] for i in range(size)] for s in strata}
             for v in VERSIONS}
    base = {(s, i): flown["A", s, POOL_SEED - 1 - i]
            for s in strata for i in range(calibration)}
    return table, base


def drawn(table, version, campaign):
    """A gate() fetcher: each case is a random draw from the version's pool. The
    same (stratum, seed) is the same draw for every version: paired."""
    def fetch(cases):
        out = {}
        for stratum, seed in cases:
            rows = table[version][stratum]
            index = random.Random(f"{campaign}/{stratum}/{seed}").randrange(len(rows))
            out[stratum, seed] = rows[index]
        return out
    return fetch


def main(argv=None):
    parser = argparse.ArgumentParser(description="Gate versions against each other.")
    parser.add_argument("--campaigns", type=int, default=200)
    parser.add_argument("--pool", type=int, default=200, help="cases per stratum")
    parser.add_argument("--workers", type=int, default=max(1, (os.cpu_count() or 2) - 2))
    args = parser.parse_args(argv)
    ok = True

    def check(name, passed):
        nonlocal ok
        ok = ok and bool(passed)
        print(f"  {'ok  ' if passed else 'FAIL'} {name}")

    def work():
        specs = load_specs(SPECS)
        profile = Profile.load(PROFILE)
        strata = list(profile.strata)

        print("1 real runs")
        print(f"    profile {profile.hash[:12]}, strata {', '.join(strata)}")
        reports = {}
        for name in ("rebuild", "blind"):
            report = reports[name] = regress(profile, Courier, VERSIONS[name], specs)
            print(f"    A vs {name:8} {report.verdict}: {report.reason} "
                  f"({report.flights} flights, A {report.determinism['a']}, "
                  f"B {report.determinism['b']})")
        check("the neutral rebuild is no regression",
              reports["rebuild"].verdict == "no-regression"
              and not reports["rebuild"].differential)
        bad = reports["blind"]
        check("BlindCourier is a regression", bad.verdict == "regression")
        cases = [c for c in bad.differential if c.spec == "no-fly"]
        check(f"differential set: {len(bad.differential)} (case, spec) where only B "
              f"fails", cases)
        if cases:
            worst = cases[0]
            spec = next(s for s in specs if s.id == worst.spec)
            with tempfile.TemporaryDirectory() as folder:
                small = minimise(worst.scenario, spec, BlindCourier, worst.seed,
                                 reference=Courier, out=folder)
                again = check_specs([spec], Trace.from_run(small.path))[0]
            before, after = small.elements
            check(f"worst case ({worst.stratum}, seed {worst.seed}) shrinks {before} -> "
                  f"{after} elements and still violates ({again.robustness:+.2f})",
                  after < before and not again.passed)

        print("\n2 repeat")
        twice = regress(profile, Courier, BlindCourier, specs)
        check("the same seeds give the same report", twice.to_dict() == bad.to_dict())

        print(f"\n3 pool: {args.pool} cases per stratum for each of "
              f"{len(VERSIONS)} versions")
        table, base = build_pool(strata, args.pool, 20, args.workers)
        margins = calibrate(base, specs)
        print("    margins: " + ", ".join(f"{k} {v:.2f}" for k, v in margins.items()))
        for version in VERSIONS:
            rates = [", ".join(
                f"{s} {sum(o[spec.id].failed for o in table[version][s]) / args.pool:.0%}"
                for s in strata) for spec in specs]
            print(f"    {version:8} fails " + "; ".join(
                f"{spec.id}: {r}" for spec, r in zip(specs, rates)))

        most = 2 * LOOKS[-1]        # per stratum: the last look and the held-out seeds

        def gated(version, campaign, **options):
            return gate(drawn(table, "A", campaign), drawn(table, version, campaign),
                        strata, margins, alpha=ALPHA, **options)

        def baseline(version, campaign, by_stratum):
            return gate(drawn(table, "A", campaign), drawn(table, version, campaign),
                        strata, margins, alpha=ALPHA, paired=False, looks=(most,),
                        held_out=0, by_stratum=by_stratum)

        print(f"\n4 A/A: {args.campaigns} campaigns, level {ALPHA:.0%}")
        ways = {"gate, rebuild, paired": lambda k: gated("rebuild", k),
                "gate, A itself, unpaired": lambda k: gated("A", k, paired=False),
                "baseline, pooled": lambda k: baseline("A", k, False),
                "baseline, by stratum": lambda k: baseline("A", k, True)}
        for title, way in ways.items():
            verdicts = [way(k).verdict for k in range(args.campaigns)]
            alarms = verdicts.count("regression")
            low, high = wilson(alarms, args.campaigns)
            print(f"    {title:26} {alarms} false alarms (95% {low:.1%} to {high:.1%}), "
                  f"{verdicts.count('no-regression') / args.campaigns:.0%} "
                  "within the non-inferiority margin")
            check(f"{title}: false-alarm rate not above the level", low <= ALPHA)

        print(f"\n5 mutants: detection over {args.campaigns} campaigns")
        found = {"gate": {}, "pooled": {}, "by stratum": {}}
        flights = []
        for name in MUTANTS:
            for k in range(args.campaigns):
                decision = gated(name, k)
                flights.append(len(decision.a) + len(decision.b))
                found["gate"][name, k] = int(decision.verdict == "regression")
                for label, by_stratum in (("pooled", False), ("by stratum", True)):
                    found[label][name, k] = int(
                        baseline(name, k, by_stratum).verdict == "regression")
        def share(seen, name):
            return sum(v for (m, _), v in seen.items() if m == name) / args.campaigns

        print("    mutant     adds failures   gate   baseline pooled   by stratum")
        real = []
        for name in MUTANTS:
            # What the whole pool says, whatever any test finds.
            added = max(
                sum(y[spec.id].failed - x[spec.id].failed
                    for s in strata for x, y in zip(table["A"][s], table[name][s]))
                for spec in specs) / (args.pool * len(strata))
            if added > 0 and name in HELD_OUT:
                real.append(name)
            print(f"    {name:10} {added:12.1%} {share(found['gate'], name):7.0%} "
                  f"{share(found['pooled'], name):12.0%} "
                  f"{share(found['by stratum'], name):14.0%}"
                  + ("" if name in HELD_OUT else "   (not held out)"))
        print(f"    flights per campaign: gate {sum(flights) / len(flights):.0f} on "
              f"average, baseline {2 * most * len(strata)}")

        def held(seen):
            return {(m, k): v for (m, k), v in seen.items() if m in real}

        strongest = max(("pooled", "by stratum"),
                        key=lambda label: sum(held(found[label]).values()))
        difference = paired_rate(held(found["gate"]), held(found[strongest]))
        print(f"    over the {len(real)} held-out mutants that add failures, gate "
              f"minus the stronger baseline ({strongest}): {difference['mean']:+.1%}, "
              f"95% interval {difference['ci_low']:+.1%} to "
              f"{difference['ci_high']:+.1%}")
        check("the gate detects more, by an interval that excludes zero",
              real and difference["ci_low"] > 0)

        print("\nPROOF HOLDS" if ok else "\nPROOF FAILED")
        return 0 if ok else 1

    return common.main(work)


if __name__ == "__main__":      # also: the pool's workers import this file again
    sys.exit(main())
