"""How much of the rulebook's gain depends on how crowded the air is.

    python v3/phase3/crowding.py                 every level, all exam seeds (about an hour of computing)
    python v3/phase3/crowding.py --seeds 20      a quick look

Flown AFTER the exam, on its places and seeds, because a reader asked: the exam itself was
flown at one level (3), which the calibration had picked. Nothing was chosen or changed with
these flights. Writes results/crowding.json. Level 3 must repeat the exam, or it says so.
Every flight is kept in build/v3/phase3/crowding.jsonl, so a stopped run carries on.
"""

import argparse
import json
import multiprocessing
import os
import random
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import rules  # noqa: E402
import traffic  # noqa: E402

EXAM = json.loads((HERE / "results" / "exam.json").read_text(encoding="utf-8"))
BOOKS = {"none": (), "rulebook": rules.book_of(EXAM["rulebook"])}
STORE = rules.ROOT / "build" / "v3" / "phase3" / "crowding.jsonl"
WHAT = ("start beside the line, m", "start above or below, m", "nearest start, m", "farthest start, m")


def one(job):
    level, place, seed, arm = job
    fate = traffic.fly(place, seed, level, BOOKS[arm], final=True)["fate"]
    return job, sum(f != "a" for f in fate), fate.count("c")


def kept():
    """What earlier runs flew; a line cut off by a crash is skipped."""
    failed, crashed = {}, {}
    for line in STORE.read_text(encoding="utf-8", errors="replace").splitlines() if STORE.exists() else ():
        try:
            level, place, seed, arm, lost, crashes = json.loads(line)
        except ValueError:
            continue
        failed[level, place, seed, arm], crashed[level, place, seed, arm] = lost, crashes
    return failed, crashed


def interval(none, book, rounds=2000):
    """95 % interval of the share taken away, drawing whole flights, paired by seed."""
    rng, n, shares = random.Random(1), len(none), []
    for _ in range(rounds):
        pick = [rng.randrange(n) for _ in range(n)]
        without = sum(none[k] for k in pick)
        shares.append(1.0 - sum(book[k] for k in pick) / without if without else 0.0)
    shares.sort()
    return shares[int(0.025 * rounds)], shares[int(0.975 * rounds)]


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--seeds", type=int, default=200, help="seeds per place (default 200, all)")
    ap.add_argument("--jobs", type=int, default=2)
    args = ap.parse_args()
    levels = range(len(traffic.LADDER))
    seeds = [(p, s) for p in traffic.LOCKED for s in list(traffic.EXAM_SEEDS[p])[:args.seeds]]
    jobs = [(k, p, s, arm) for k in levels for p, s in seeds for arm in BOOKS]
    failed, crashed = kept()
    left = [job for job in jobs if job not in failed]
    print(f"{len(left)} of {len(jobs)} flights to go", flush=True)
    if left:
        STORE.parent.mkdir(parents=True, exist_ok=True)
        with multiprocessing.Pool(args.jobs) as pool, STORE.open("a", encoding="utf-8") as store:
            store.write("\n")               # a line cut off by a crash must not swallow the next
            for n, (job, lost, crashes) in enumerate(pool.imap_unordered(one, left, chunksize=4), 1):
                failed[job], crashed[job] = lost, crashes
                store.write(json.dumps([*job, lost, crashes]) + "\n")
                if n % 40 == 0:
                    store.flush()
                    os.fsync(store.fileno())
                if n % 400 == 0:
                    print(f"  {n} of {len(left)}", flush=True)
    out = {"about": "flown after the exam, on its places and seeds; nothing was chosen with it",
           "exam_level": 3, "seeds_per_place": args.seeds, "drones": len(seeds) * traffic.DRONES,
           "levels": []}
    print(f"{'level':>5} {'no rules':>9} {'rulebook':>9} {'fewer':>7}   95 % interval")
    for k in levels:
        none, book = ([failed[k, p, s, arm] for p, s in seeds] for arm in BOOKS)
        low, high = interval(none, book)
        share = 1.0 - sum(book) / sum(none)
        out["levels"].append({
            "level": k, "starts": dict(zip(WHAT, traffic.LADDER[k])),
            "failed": {"none": sum(none), "rulebook": sum(book)},
            "crashed": {arm: sum(crashed[k, p, s, arm] for p, s in seeds) for arm in BOOKS},
            "fewer": share, "interval": [low, high]})
        print(f"{k:>5} {sum(none):>9} {sum(book):>9} {share:>7.1%}   {low:.1%} to {high:.1%}")
    exam = [(p, s) for p in traffic.LOCKED for s in traffic.EXAM_SEEDS[p]]
    different = sum(failed[3, p, s, arm] != EXAM["arms"][arm]["failed_by_seed"][exam.index((p, s))]
                    for p, s in seeds for arm in BOOKS)
    out["different_from_exam"] = different
    print("level 3 repeats the exam" if not different else f"{different} FLIGHTS DIFFER from the exam")
    if args.seeds == 200:
        path = HERE / "results" / "crowding.json"
        path.write_text(json.dumps(out, indent=1) + "\n", encoding="utf-8", newline="\n")
        print("wrote", path)
    return 1 if different else 0


if __name__ == "__main__":
    sys.exit(main())
