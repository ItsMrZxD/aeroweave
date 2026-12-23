"""The four stages of Test 3 (docs/how-it-was-checked.md): calibrate, screen, confirm,
exam.

    python v3/phase0/rules/campaign.py calibrate
    python v3/phase0/rules/campaign.py screen
    python v3/phase0/rules/campaign.py confirm
    python v3/phase0/rules/campaign.py exam --final

Results go to build/v3/rules/. A practice run (--seeds or --rules) must go to
another folder with --out and may only use seeds from 90001 up.
"""

import argparse
import json
import multiprocessing
import sys
import time
from datetime import datetime
from pathlib import Path

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

import stats
from flight import fly
from rule import BOTH_TURN_RIGHT, Rule, all_rules, sentence
from world import LADDER, SEEDS, make_world

DEFAULT_OUT = HERE.parents[2] / "build" / "v3" / "rules"
PRACTICE_FROM = 90001
TARGET = (0.15, 0.35)   # share of drones lost with no rule
AIM = 0.25
LONGEST = 1.15          # a winner's median trip time over no rule's
FINALISTS = 12
NEEDED_REDUCTION = 0.25
LOCK = "exam.lock"


class Refused(Exception):
    """The campaign will not do this. The text says why."""


# ---- flying ----------------------------------------------------------------

def _one(task):
    key, seed, rule, tightness, stage, final = task
    world = make_world(seed, tightness, stage, final)
    return key, fly(world, rule, stage, final)


def _duration(seconds):
    seconds = int(round(seconds))
    return f"{seconds // 60} min {seconds % 60:02d} s" if seconds >= 60 else f"{seconds} s"


def fly_all(label, tasks, jobs):
    """{key: flight} for every task, with a progress line."""
    results = {}
    start = last = time.perf_counter()
    pool = multiprocessing.Pool(jobs) if jobs > 1 else None
    try:
        done = (pool.imap_unordered(_one, tasks) if pool else map(_one, tasks))
        for key, flight in done:
            results[key] = flight
            now = time.perf_counter()
            if now - last >= 10.0 or len(results) == len(tasks):
                last = now
                rate = len(results) / (now - start)
                print(f"{label}: {len(results)}/{len(tasks)} flights, {rate:.1f}/s, "
                      f"{_duration((len(tasks) - len(results)) / rate)} left", flush=True)
    finally:
        if pool:
            pool.terminate()
            pool.join()
    spent = time.perf_counter() - start
    print(f"{label}: {len(tasks)} flights in {_duration(spent)} with {jobs} jobs, "
          f"{spent * min(jobs, len(tasks)) / len(tasks):.2f} s per flight")
    return results


def fly_arms(label, arms, seeds, tightness, stage, jobs, final=False):
    """{arm name: [flight by seed]}. arms: {name: Rule or None}."""
    # Seed first, then arm: the progress estimate then sees every arm early.
    tasks = [((name, seed), seed, rule, tuple(tightness), stage, final)
             for seed in seeds for name, rule in arms.items()]
    flights = fly_all(label, tasks, jobs)
    return {name: [flights[name, seed] for seed in seeds] for name in arms}


# ---- summing up ------------------------------------------------------------

def lost_by_seed(flights, kind=None):
    return [sum(d["lost"] for d in f["drones"] if kind is None or d["kind"] == kind)
            for f in flights]


def times_by_seed(flights):
    return [[d["time"] for d in f["drones"]] for f in flights]


def summary(flights):
    drones = [d for f in flights for d in f["drones"]]
    arrived = sum(d["arrived"] for d in drones)
    return {
        "drones": len(drones),
        "lost": sum(d["lost"] for d in drones),
        "lost_hit_drone": sum(d["hit"] == "drone" for d in drones),
        "lost_hit_ground": sum(d["hit"] == "ground" for d in drones),
        "edge_touches": sum(d["edge"] for d in drones),
        "arrived": arrived,
        "arrived_share": arrived / len(drones),
        "lost_by_seed": lost_by_seed(flights),
    }


def arm_entry(rule, flights, base_flights):
    name = rule.id if rule else "none"
    return {"id": name, "rule": list(rule) if rule else None, "sentence": sentence(rule),
            **summary(flights),
            "trip": stats.trip_times(times_by_seed(base_flights), times_by_seed(flights))}


def eligible(entry):
    ratio = entry["trip"]["ratio"]
    return ratio is not None and ratio <= LONGEST


def ranking(entries):
    """Best first: fewest lost, then most arrived, then shortest trips."""
    return sorted(entries, key=lambda e: (e["lost"], -e["arrived"],
                                          e["trip"]["ratio"] or float("inf")))


def exam_verdict(base_flights, winner_flights, turn_flights):
    """The four pass marks of the spec, and the winner against "both turn right"."""
    lost = stats.compare_counts(lost_by_seed(base_flights), lost_by_seed(winner_flights))
    pusher = stats.compare_counts(lost_by_seed(base_flights, "pusher"),
                                  lost_by_seed(winner_flights, "pusher"))
    base, winner = summary(base_flights), summary(winner_flights)
    trip = stats.trip_times(times_by_seed(base_flights), times_by_seed(winner_flights))
    marks = {
        "a_fewer_lost": {
            "pass": bool(lost["reduction"] is not None
                         and lost["reduction"] >= NEEDED_REDUCTION
                         and lost["fewer_per_seed_interval"][0] > 0),
            **lost},
        "b_fewer_pusher_lost": {
            "pass": bool(pusher["fewer_per_seed_interval"][0] > 0), **pusher},
        "c_arrivals_not_lower": {
            "pass": winner["arrived_share"] >= base["arrived_share"],
            "base_share": base["arrived_share"], "arm_share": winner["arrived_share"]},
        "d_trips_not_much_longer": {
            "pass": trip["ratio"] is not None and trip["ratio"] <= LONGEST, **trip},
    }
    turn = summary(turn_flights)
    against_turn = {
        # "base" is both turn right here, "arm" the winner.
        "lost": stats.compare_counts(lost_by_seed(turn_flights), lost_by_seed(winner_flights)),
        "pusher_lost": stats.compare_counts(lost_by_seed(turn_flights, "pusher"),
                                            lost_by_seed(winner_flights, "pusher")),
        "arrived_share": {"both_turn_right": turn["arrived_share"],
                          "winner": winner["arrived_share"]},
        "trip": stats.trip_times(times_by_seed(turn_flights), times_by_seed(winner_flights)),
    }
    return {"passed": all(m["pass"] for m in marks.values()), "marks": marks,
            "against_both_turn_right": against_turn}


# ---- files -----------------------------------------------------------------

def save(path, data):
    path.parent.mkdir(parents=True, exist_ok=True)
    temp = path.with_suffix(".tmp")
    temp.write_text(json.dumps(data, indent=1), encoding="utf-8", newline="\n")
    temp.replace(path)
    print(f"wrote {path}")


def load(path, stage):
    if not path.exists():
        raise Refused(f"{path} does not exist: run {stage} first")
    return json.loads(path.read_text(encoding="utf-8"))


def calibration(args):
    path = args.out / "calibration.json"
    if not path.exists() and args.practice:
        path = DEFAULT_OUT / "calibration.json"
    data = load(path, "calibrate")
    if not data["in_target"]:
        if not args.practice:
            raise Refused("calibration did not reach the target of the spec")
        print("warning: this calibration is outside the target (practice run)")
    return data["tightness"]


def header(args, stage, seeds, tightness):
    return {"stage": stage, "practice": args.practice, "seeds": list(seeds),
            "tightness": list(tightness),
            "when": datetime.now().astimezone().isoformat(timespec="seconds")}


# ---- stages ----------------------------------------------------------------

def calibrate(args):
    """No rule only: pick the level of the ladder whose loss is closest to AIM."""
    seeds = args.seeds or SEEDS["calibrate"]
    tried = []
    for level, tightness in enumerate(LADDER):
        flights = fly_arms(f"calibrate level {level}", {"none": None}, seeds, tightness,
                           "calibrate", args.jobs)["none"]
        total = summary(flights)
        share = total["lost"] / total["drones"]
        tried.append({"level": level, "tightness": list(tightness), "lost_share": share,
                      "lost": total["lost"], "drones": total["drones"],
                      "arrived_share": total["arrived_share"],
                      "lost_by_kind": {
                          kind: sum(lost_by_seed(flights, kind))
                          / sum(d["kind"] == kind for f in flights for d in f["drones"])
                          for kind in ("straight", "orca", "stopper")}})
        print(f"level {level} {tightness}: {share:.1%} lost, "
              f"{total['arrived_share']:.1%} arrived")
    inside = [t for t in tried if TARGET[0] <= t["lost_share"] <= TARGET[1]]
    chosen = min(inside or tried, key=lambda t: abs(t["lost_share"] - AIM))
    data = header(args, "calibrate", seeds, chosen["tightness"])
    data.update(level=chosen["level"], lost_share=chosen["lost_share"],
                in_target=bool(inside), tried=tried)
    save(args.out / "calibration.json", data)
    print(f"chosen: level {chosen['level']}, {chosen['lost_share']:.1%} lost"
          + ("" if inside else ". OUTSIDE the target of 15 to 35 %"))


def screen(args):
    tightness = calibration(args)
    seeds = args.seeds or SEEDS["screen"]
    rules = args.rules or all_rules()
    arms = {"none": None, **{r.id: r for r in rules}}
    flights = fly_arms("screen", arms, seeds, tightness, "screen", args.jobs)
    data = header(args, "screen", seeds, tightness)
    data["arms"] = [arm_entry(rule, flights[name], flights["none"])
                    for name, rule in arms.items()]
    save(args.out / "screen.json", data)
    for entry in ranking([e for e in data["arms"][1:] if eligible(e)])[:FINALISTS]:
        print(f"{entry['lost']:4d} lost  {entry['trip']['ratio']:.2f} trip  {entry['id']}")
    print(f"{data['arms'][0]['lost']:4d} lost        no rule")


def confirm(args):
    tightness = calibration(args)
    screened = load(args.out / "screen.json", "screen")
    if not args.practice:
        if screened["practice"] or len(screened["arms"]) != len(all_rules()) + 1:
            raise Refused("screen.json is not the full screen")
        if screened["tightness"] != list(tightness):
            raise Refused("screen.json was flown with another calibration")
    finalists = ranking([e for e in screened["arms"] if e["rule"] and eligible(e)])
    finalists = [Rule(*e["rule"]) for e in finalists[:FINALISTS]]
    if not finalists:
        raise Refused("no rule of the screen keeps its trips within 15 %")
    seeds = args.seeds or SEEDS["confirm"]
    arms = {"none": None, **{r.id: r for r in finalists}}
    flights = fly_arms("confirm", arms, seeds, tightness, "confirm", args.jobs)
    data = header(args, "confirm", seeds, tightness)
    data["arms"] = []
    for name, rule in arms.items():
        entry = arm_entry(rule, flights[name], flights["none"])
        if rule:
            entry["against_none"] = stats.compare_counts(lost_by_seed(flights["none"]),
                                                         lost_by_seed(flights[name]))
        data["arms"].append(entry)
    good = ranking([e for e in data["arms"][1:] if eligible(e)])
    data["winner"] = good[0] if good else None
    save(args.out / "confirm.json", data)
    if not good:
        print("no winner: every finalist makes trips more than 15 % longer")
        return
    print(f"winner: {good[0]['id']}, {good[0]['lost']} lost "
          f"(no rule {data['arms'][0]['lost']})\n{good[0]['sentence']}")


def exam(args):
    if not args.final:
        raise Refused("the exam is flown once: say --final")
    tightness = calibration(args)
    confirmed = load(args.out / "confirm.json", "confirm")
    if not args.practice:
        if confirmed["practice"] or confirmed["tightness"] != list(tightness):
            raise Refused("confirm.json is not the real confirmation of this calibration")
    if not confirmed["winner"]:
        raise Refused("confirm found no winner, so there is nothing to examine")
    winner = Rule(*confirmed["winner"]["rule"])
    seeds = args.seeds or SEEDS["exam"]
    lock = args.out / LOCK
    try:
        # Made before flying: a run that is stopped half way also counts.
        with open(lock, "x", encoding="utf-8") as f:
            f.write(f"exam started {datetime.now().astimezone().isoformat()}\n"
                    f"winner {winner.id}\n")
    except FileExistsError:
        raise Refused(f"the exam has been flown already ({lock} exists)") from None
    arms = {"none": None, "winner": winner, "both_turn_right": BOTH_TURN_RIGHT}
    flights = fly_arms("exam", arms, seeds, tightness, "exam", args.jobs,
                       final=not args.practice)
    verdict = exam_verdict(flights["none"], flights["winner"], flights["both_turn_right"])
    data = header(args, "exam", seeds, tightness)
    data.update(winner={"id": winner.id, "sentence": sentence(winner)},
                arms={name: {**summary(f), "flights": f} for name, f in flights.items()},
                **verdict)
    save(args.out / "exam.json", data)
    report(data)


def report(data):
    marks = data["marks"]

    def reduction(c):
        if c["reduction"] is None:
            return "base lost none"
        low, high = c["reduction_interval"]
        fewer_low, fewer_high = c["fewer_per_seed_interval"]
        return (f"{c['base']} -> {c['arm']}, {c['reduction']:.1%} fewer "
                f"[{low:.1%}, {high:.1%}], {c['fewer_per_seed']:.3f} per seed "
                f"[{fewer_low:.3f}, {fewer_high:.3f}]")

    def word(mark):
        return "PASS" if mark["pass"] else "FAIL"

    print(f"\nwinner: {data['winner']['id']}\n{data['winner']['sentence']}")
    a, b = marks["a_fewer_lost"], marks["b_fewer_pusher_lost"]
    c, d = marks["c_arrivals_not_lower"], marks["d_trips_not_much_longer"]
    print(f"(a) {word(a)}  drones lost, at least 25 % fewer: {reduction(a)}")
    print(f"(b) {word(b)}  pusher drones lost: {reduction(b)}")
    print(f"(c) {word(c)}  share arriving: {c['base_share']:.1%} -> {c['arm_share']:.1%}")
    ratio = "nobody arrived in both" if d["ratio"] is None else f"{d['ratio']:.3f} times"
    print(f"(d) {word(d)}  median trip of drones arriving in both: {ratio}")
    print(f"test 3: {'PASSED' if data['passed'] else 'FAILED'}")
    turn = data["against_both_turn_right"]
    share = turn["arrived_share"]
    print('against "both turn right":')
    print(f"  drones lost: {reduction(turn['lost'])}")
    print(f"  pusher drones lost: {reduction(turn['pusher_lost'])}")
    print(f"  share arriving: {share['both_turn_right']:.1%} -> {share['winner']:.1%}")
    if turn["trip"]["ratio"] is not None:
        print(f"  median trip: {turn['trip']['ratio']:.3f} times")


# ---- command line ----------------------------------------------------------

def parse_seeds(text):
    """"90001-90004" or "90001,90005"."""
    seeds = []
    for part in text.split(","):
        first, dash, last = part.partition("-")
        seeds += range(int(first), int(last) + 1) if dash else [int(first)]
    return seeds


def parse_rules(text):
    known = {r.id: r for r in all_rules()}
    try:
        return [known[name.strip()] for name in text.split(",")]
    except KeyError as e:
        raise argparse.ArgumentTypeError(f"no such rule {e}") from None


def main(argv=None):
    parser = argparse.ArgumentParser(
        description="Test 3: find a traffic rule that also protects drones it never saw.",
        epilog="Order: calibrate, screen, confirm, exam --final. Practice runs need "
               "--out and seeds from 90001 up.")
    parser.add_argument("stage", choices=("calibrate", "screen", "confirm", "exam"))
    parser.add_argument("--jobs", type=int, default=5, help="processes (default 5)")
    parser.add_argument("--seeds", type=parse_seeds,
                        help="practice seeds, e.g. 90001-90004 or 90001,90002")
    parser.add_argument("--rules", type=parse_rules,
                        help="screen only these rules, e.g. 4s-any-both-stop,...")
    parser.add_argument("--out", type=Path, help="output folder (default build/v3/rules)")
    parser.add_argument("--final", action="store_true",
                        help="needed for the exam, which is flown once")
    args = parser.parse_args(argv)
    args.out = (args.out or DEFAULT_OUT).resolve()
    args.practice = args.out != DEFAULT_OUT.resolve()
    try:
        if not args.practice and (args.seeds or args.rules):
            raise Refused("--seeds and --rules are for practice: give another --out folder")
        if args.practice and not args.seeds:
            raise Refused("another --out folder is for practice: give --seeds from 90001 up")
        if args.seeds and min(args.seeds) < PRACTICE_FROM:
            raise Refused(f"practice seeds start at {PRACTICE_FROM}")
        if args.jobs < 1:
            raise Refused("--jobs must be at least 1")
        {"calibrate": calibrate, "screen": screen, "confirm": confirm,
         "exam": exam}[args.stage](args)
    except Refused as e:
        print(f"refused: {e}", file=sys.stderr)
        return 2
    return 0


if __name__ == "__main__":
    sys.exit(main())
