"""Damaged certificates and damaged shields of stage B.

Certificates: one number at a time is made a little too good. The checker must reject
each one, in the section it belongs to. Exit 0 if it does.

Shields: each takes one safety duty away. attack3.py flies them; here they are only
defined.
"""

import argparse
import copy
import json
import math
import sys
from fractions import Fraction

import checker3
from shield3 import CERTIFICATE, HERE, Shield, read_certificate
from space import Book

OUTPUT = HERE.parents[1] / "build" / "v3" / "phase4"


def add(path, amount):
    return change(path, lambda old: str(Fraction(old) + Fraction(amount)))


def times(path, factor):
    return change(path, lambda old: str(Fraction(old) * Fraction(factor)))


def put(path, value):
    return change(path, lambda old: value)


def change(path, new):
    """A damage: the certificate's entry at path ("levels.0.q") becomes new(old)."""
    def damage(certificate):
        *way, last = path.split(".")
        node = certificate
        for key in way:
            node = node[int(key) if isinstance(node, list) else key]
        node[last] = new(node[last])
    return damage


def drop(part, name):
    return lambda certificate: certificate[part].pop(name)


# (name, what is done, a section that must fail)
CASES = [
    ("E below sqrt2 times 0.5", put("numbers.E", "707/1000"), "Numbers"),
    ("a float instead of a fraction", put("numbers.V", 10.0), "Numbers"),
    ("division by zero", put("hold.disc", "1/0"), "Numbers"),
    ("a number is missing", drop("hold", "sigma"), "Numbers"),
    ("size lag up a little off", add("numbers.su", "1/1000000"), "Shares"),
    ("attitude lag a little off", add("numbers.k", "-1/1000000"), "Shares"),
    ("rounding bound below the shares' error", put("numbers.eps", "1/200000000"), "Shares"),
    ("calm level contracts 0.2 % better", add("levels.0.q", "-1/500"), "Lemma B1"),
    ("widest level contracts 0.2 % better", add("levels.4.q", "-1/500"), "Lemma B1"),
    ("wind kick 2 % too small", times("levels.0.kick", "49/50"), "Lemma B1"),
    ("stronger wind", put("numbers.W", "11/10"), "Lemma B1"),
    ("too few angle cells", put("levels.4.cells", "4"), "Lemma B1"),
    ("another norm", put("numbers.r", "4"), "Lemma B1"),
    ("rounding of a tick left out", times("levels.2.round", "1/2"), "Lemma B2"),
    ("rounding of the place left out", times("numbers.round_x", "1/10"), "Lemma B2"),
    ("cf 1 % too small", times("levels.0.cf", "99/100"), "Lemma B3"),
    ("cw 1 % too small", times("levels.4.cw", "99/100"), "Lemma B3"),
    ("level reaches the tilt limit", put("levels.4.sine", "3/5"), "Lemma B4"),
    ("weaker motor", put("numbers.thrust_ratio", "6/5"), "Lemma B4"),
    ("lower tilt limit", put("numbers.max_tilt", "1/2"), "Lemma B4"),
    ("pull too short to beat the creep", times("hold.sigma", "1/2"), "Hold 1"),
    ("bound on |X| too small for the pull to work", put("hold.BX", "79/100"), "Hold 1"),
    ("pull threshold 1 mm too wide", add("hold.rho", "1/1000"), "Hold 2"),
    ("pull threshold below the pull", times("hold.sigma", "200"), "Hold 3"),
    ("S 5 % too small", times("hold.S", "19/20"), "Hold 4"),
    ("largest hold command 5 % too small", times("hold.u", "19/20"), "Hold 4"),
    ("holding gain that overshoots", put("hold.gain", "60"), "Hold 4"),
    ("calm ball Zb 5 % too small", times("hold.Zb", "19/20"), "Hold 5"),
    ("tube of holding 10 % too small", times("hold.Zlim", "9/10"), "Hold 5"),
    ("Zr 10 % too small", times("hold.Zr", "9/10"), "Hold 5"),
    ("sizes of the calm level too narrow", put("levels.0.lo", "97/10"), "Hold 5"),
    ("hold starts while still moving", times("hold.speed", "3/2"), "Hold 6"),
    ("hold starts with the thrust off", add("hold.size", "3/100"), "Hold 6"),
    ("hold disc 2 mm too small", add("hold.disc", "-1/500"), "Hold 7"),
    ("sensor error larger than the disc was made for", put("numbers.E", "71/100"), "Hold 2"),
]


def run(certificate, cases=CASES):
    """[{name, expected, failed, reason, ok}] for every case."""
    out = []
    for name, damage, expected in cases:
        bad = copy.deepcopy(certificate)
        damage(bad)
        results = checker3.check(bad, only=(expected,))
        failed = [section for section, reasons in results.items() if reasons]
        out.append({"name": name, "expected": expected, "failed": failed,
                    "reason": "; ".join(results[expected]), "ok": expected in failed})
    return out


# ---- damaged shields


class Damaged(Shield):
    """The base of them all. The watchman is switched off: no claim rests on it, so it
    must not be what saves a damaged shield in a test."""

    def _watch(self, obs):
        return None


class NeverPulls(Damaged):
    """Holding never lets a reading pull the estimate: the truth may drift from it."""

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.rule.rho = math.inf


class RadiusWithoutE(Damaged):
    """Forgets that the reading may be E from the truth: every reserved radius is E too
    small."""

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        rule = self.rule
        rule.disc -= rule.E
        inner = rule.capsule

        def thinner(points):
            capsule = inner(points)
            return (*capsule[:4], capsule[4] - rule.E)

        rule.capsule = thinner


class StopForgotten(Damaged):
    """Tests only the first piece of a plan: not the braking, not the hold."""

    def way(self, space, end):
        if end is None or end > 8:
            return None
        return super().way(space, end)


class NoTest(Damaged):
    """Takes every new plan without the test."""

    def way(self, space, end):
        return None


class NotAsked(Damaged):
    """Looks at the walls but never at the other drones."""

    def way(self, space, end):
        for capsule in space:
            found = self.book.walls.blocked(capsule, self.body)
            if found:
                return found
        return None


class OtherBodyForgotten(Damaged):
    """Keeps clear of the other drones' centres, not of their bodies."""

    def way(self, space, end):
        for capsule in space:
            found = self.book.walls.blocked(capsule, self.body)
            if found:
                return found
        for other, (theirs, _, _) in self.book.held.items():
            if other != self.id:
                found = Book.meet(space, self.body, theirs, 0.0)
                if found:
                    return found
        return None


class OwnBodyForgotten(Damaged):
    """Forgets its own body against the walls and the others."""

    def way(self, space, end):
        return self.book.blocked(self.id, 0.0, space)


# NeverPulls is flown apart, for 10 minutes: what it lacks only shows after long drift.
SHIELDS = {"radius without E": RadiusWithoutE, "stopping distance forgotten": StopForgotten,
           "plan taken without the test": NoTest, "book not asked": NotAsked,
           "other's body forgotten": OtherBodyForgotten, "own body forgotten": OwnBodyForgotten}


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--certificate", default=str(CERTIFICATE))
    args = ap.parse_args()
    certificate = read_certificate(args.certificate)
    if any(checker3.check(certificate).values()):
        print("the undamaged certificate is already rejected")
        return 1
    rows = run(certificate)
    for row in rows:
        print(("rejected " if row["ok"] else "WRONG    ") + f"{row['name']}\n"
              f"         {row['expected']}: {row['reason'][:150] or '(passes)'}")
    good = sum(row["ok"] for row in rows)
    print(f"{good} of {len(rows)} rejected by the expected section")
    OUTPUT.mkdir(parents=True, exist_ok=True)
    (OUTPUT / "broken3.json").write_text(json.dumps(rows, indent=2) + "\n", encoding="utf-8")
    return 0 if good == len(rows) >= 20 else 1


if __name__ == "__main__":
    sys.exit(main())
