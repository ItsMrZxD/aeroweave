"""Damages the certificate in several ways. The checker must reject every one, and
for the right lemma. Exit 0 if it does.
"""

import argparse
import copy
import json
import sys
from fractions import Fraction
from pathlib import Path

import checker

HERE = Path(__file__).resolve().parent
OUTPUT = HERE.parents[2] / "build" / "v3" / "proof"


def times(factor, *names):
    def damage(numbers):
        for name in names:
            numbers[name] = str(Fraction(numbers[name]) * Fraction(factor))
    return damage


def put(name, value):
    def damage(numbers):
        numbers[name] = value
    return damage


# (name, what is done, a section that must fail)
CASES = [
    ("reserve cut by 10 %", times("9/10", "alpha", "beta"), "Lemma 3"),
    ("wind above what the box allows", put("W", "3"), "Lemma 1"),
    ("sensor speed error doubled", times("2", "Ev"), "Lemma 2"),
    ("stronger braking than the motor has", put("b", "3"), "Lemma 2"),
    ("bigger speed box", put("B", "6"), "Lemma 1"),
    ("slower response time than the reserve was made for", put("tau", "1/4"), "Lemma 3"),
    ("faster response: the speed error then asks too much", put("tau", "1/10"), "Lemma 2"),
    ("narrower fence", put("min_width", "15"), "Shield step"),
    ("eps too large", put("eps", "1/1000"), "Lemma 3"),
    ("negative beta", put("beta", "-1/10"), "Lemma 3"),
    ("wrong tick count (8 ticks per control step)", put("n", "8"), "Lemma 3"),
    ("square root of 2 too small", put("sqrt2", "7/5"), "Lemma 1"),
    ("malformed number", put("alpha", "0.28x"), "Numbers"),
    ("a float instead of a fraction", put("b", 2.328), "Numbers"),
    ("division by zero", put("h", "1/0"), "Numbers"),
]


def run(certificate):
    """[{name, expected, failed, reason, ok}] for every case."""
    out = []
    for name, damage, expected in CASES:
        broken = copy.deepcopy(certificate)
        damage(broken["numbers"])
        results = checker.check(broken)
        failed = [section for section, reasons in results.items() if reasons]
        out.append({"name": name, "expected": expected, "failed": failed,
                    "reason": "; ".join(results[expected]), "ok": expected in failed})
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--certificate", default=str(HERE / "certificate.json"))
    args = ap.parse_args()
    certificate = json.loads(Path(args.certificate).read_text(encoding="utf-8"))
    if any(checker.check(certificate).values()):
        print("the undamaged certificate is already rejected")
        return 1
    rows = run(certificate)
    for row in rows:
        print(("rejected " if row["ok"] else "WRONG    ") + f"{row['name']}\n"
              f"         {row['expected']}: {row['reason'] or '(passes)'}")
    good = sum(row["ok"] for row in rows)
    print(f"{good} of {len(rows)} rejected for the expected lemma")
    OUTPUT.mkdir(parents=True, exist_ok=True)
    (OUTPUT / "broken.json").write_text(json.dumps(rows, indent=2) + "\n",
                                        encoding="utf-8")
    return 0 if good == len(rows) else 1


if __name__ == "__main__":
    sys.exit(main())
