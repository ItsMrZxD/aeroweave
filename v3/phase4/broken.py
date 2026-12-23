"""Damaged certificates and damaged shields.

Certificates: every number that carries a lemma is made a little too good. The checker
must reject each one, in the section it belongs to. Exit 0 if it does.

Shields: each takes one safety duty away. attack.py flies them; here they are only
defined.
"""

import argparse
import copy
import json
import math
import sys
from fractions import Fraction

import checker
from shield import CERTIFICATE, HERE, Shield, read_certificate
from space import Book

OUTPUT = HERE.parents[1] / "build" / "v3" / "phase4"


def add(name, amount):
    def damage(numbers):
        numbers[name] = str(Fraction(numbers[name]) + Fraction(amount))
    return damage


def times(name, factor):
    def damage(numbers):
        numbers[name] = str(Fraction(numbers[name]) * Fraction(factor))
    return damage


def put(name, value):
    def damage(numbers):
        numbers[name] = value
    return damage


# (name, what is done, a section that must fail)
CASES = [
    ("speed error bound Z a hair too small", times("Z", "999/1000"), "Lemma 1"),
    ("another push larger than Z was made for", times("D", "3/2"), "Lemma 1"),
    ("tick longer than the response time", put("h", "1/4"), "Lemma 1"),
    ("speed limit 10 mm/s too high", add("S", "1/100"), "Lemma 2"),
    ("braking 10 mm/s^2 harder than the motor has", add("b", "1/100"), "Lemma 2"),
    ("weaker motor", put("A", "49/10"), "Lemma 2"),
    ("stronger wind", put("W", "21/10"), "Lemma 2"),
    ("lag below c Z", times("lag", "99/100"), "Lemma 3"),
    ("radius grows 1 % too slowly", times("grow", "99/100"), "Lemma 3"),
    ("hold radius R 1 mm too small", add("R", "-1/1000"), "Lemma 4"),
    ("largest hold command 1 % too small", times("u", "99/100"), "Lemma 4"),
    ("hold disc 1 mm too small", add("disc", "-1/1000"), "Lemma 4"),
    ("holding gain that overshoots", put("q", "60"), "Lemma 4"),
    ("sensor error larger than the hold was made for", put("E", "72/100"), "Lemma 4"),
    ("plans may start too far off", add("X0", "1/20"), "Lemma 5"),
    ("plans may not start from a fresh reading", put("X0", "7/10"), "Lemma 5"),
    ("plans of far more ticks than the hold allows", put("N", "1500"), "Lemma 5"),
    ("shield's own error larger than the room left", put("slack", "1/100"), "Lemma 5"),
    ("plans too short to stop in", put("N", "300"), "Braking"),
    ("gentle braking that takes longer than N", put("b", "2"), "Braking"),
    ("E below sqrt2 times 0.5", put("E", "707/1000"), "Numbers"),
    ("Ev below sqrt2 times 0.1", put("Ev", "141/1000"), "Numbers"),
    ("malformed number", put("u", "0.33x"), "Numbers"),
    ("a float instead of a fraction", put("b", 4.797), "Numbers"),
    ("division by zero", put("h", "1/0"), "Numbers"),
    ("a number is missing", lambda numbers: numbers.pop("disc"), "Numbers"),
]


def run(certificate):
    """[{name, expected, failed, reason, ok}] for every case."""
    out = []
    for name, damage, expected in CASES:
        bad = copy.deepcopy(certificate)
        damage(bad["numbers"])
        results = checker.check(bad)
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


class NoHold(Damaged):
    """After braking it asks for zero for ever instead of holding."""

    def fly_on(self, xm, ym):
        plan = self.plan
        if plan.holding:
            return 0.0, 0.0
        return super().fly_on(xm, ym)


class RadiusWithoutE(Damaged):
    """Forgets that the reading may be E from the truth: the reserved radius and the
    hold disc are E too small."""

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        rule = self.rule
        rule.disc -= rule.E
        inner = rule.plan_space

        def thinner(x, y, vx, vy, bx, tx, ty):
            space, ticks, r_end = inner(x, y, vx, vy, bx, tx, ty)
            return ([(*c[:4], c[4] - rule.E) for c in space[:2]] + space[2:], ticks,
                    r_end - rule.E)

        rule.plan_space = thinner


class MotorNotKept(Damaged):
    """Cuts commands to the speed limit only, not to what the motor can do."""

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        rule = self.rule

        def only_speed(tx, ty, vx, vy):
            long = math.hypot(tx, ty)
            return (tx, ty) if long <= rule.S else (tx / long * rule.S, ty / long * rule.S)

        rule.clean = only_speed


class NoTest(Damaged):
    """Takes every new plan without the test."""

    def safe(self, bx, ticks, space):
        return None


class NotAsked(Damaged):
    """Looks at the walls but never at the other drones."""

    def safe(self, bx, ticks, space):
        for capsule in space:
            found = self.book.walls.blocked(capsule, self.body)
            if found:
                return found
        return None


class OtherBodyForgotten(Damaged):
    """Keeps clear of the other drones' centres, not of their bodies."""

    def safe(self, bx, ticks, space):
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

    def safe(self, bx, ticks, space):
        return self.book.blocked(self.id, 0.0, space)


SHIELDS = {"no hold": NoHold, "radius without E": RadiusWithoutE,
           "motor limit not kept": MotorNotKept, "plan taken without the test": NoTest,
           "book not asked": NotAsked, "other's body forgotten": OtherBodyForgotten,
           "own body forgotten": OwnBodyForgotten}


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--certificate", default=str(CERTIFICATE))
    args = ap.parse_args()
    certificate = read_certificate(args.certificate)
    if any(checker.check(certificate).values()):
        print("the undamaged certificate is already rejected")
        return 1
    rows = run(certificate)
    for row in rows:
        print(("rejected " if row["ok"] else "WRONG    ") + f"{row['name']}\n"
              f"         {row['expected']}: {row['reason'] or '(passes)'}")
    good = sum(row["ok"] for row in rows)
    print(f"{good} of {len(rows)} rejected by the expected section")
    OUTPUT.mkdir(parents=True, exist_ok=True)
    (OUTPUT / "broken.json").write_text(json.dumps(rows, indent=2) + "\n",
                                        encoding="utf-8")
    return 0 if good == len(rows) >= 20 else 1


if __name__ == "__main__":
    sys.exit(main())
