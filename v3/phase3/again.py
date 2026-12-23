"""Flies part of the rulebook's exam again and compares it, flight by flight, with the
result file.

    python v3/phase3/again.py                 the first 10 seeds of each exam place
    python v3/phase3/again.py --seeds 200     the whole exam (long)

Each seed is flown twice, with no rules and with the frozen rulebook. It exits 0 only if
every flight has as many failed drones as in results/exam.json.
"""

import argparse
import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import rules  # noqa: E402
import search  # noqa: E402
import traffic  # noqa: E402


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--seeds", type=int, default=10, help="seeds per place (default 10)")
    args = ap.parse_args()
    exam = json.loads((HERE / "results" / "exam.json").read_text(encoding="utf-8"))
    levels = search.levels()
    seeds = [(p, s) for p in traffic.LOCKED for s in traffic.EXAM_SEEDS[p]]
    books = {"none": (), "rulebook": rules.book_of(exam["rulebook"])}
    failed = dict.fromkeys(books, 0)
    drones = different = 0
    for place in traffic.LOCKED:
        for seed in list(traffic.EXAM_SEEDS[place])[:args.seeds]:
            k = seeds.index((place, seed))
            for name, book in books.items():
                flight = traffic.fly(place, seed, levels[place], book, final=True)
                lost = sum(f != "a" for f in flight["fate"])
                failed[name] += lost
                different += lost != exam["arms"][name]["failed_by_seed"][k]
            drones += traffic.DRONES
        print(f"  {place}: done", flush=True)
    print(f"no rules: {failed['none']} of {drones} drones failed, "
          f"with the rulebook: {failed['rulebook']}")
    print("every flight agrees with the exam" if not different else
          f"{different} flights differ from the exam")
    return 1 if different else 0


if __name__ == "__main__":
    sys.exit(main())
