"""The search, its random rival and the exam of docs/rulebook.md.

    python v3/phase3/search.py calibrate
    python v3/phase3/search.py build        screen, build, delete
    python v3/phase3/search.py random       random rulebooks, the same number of flights
    python v3/phase3/search.py freeze       writes v3/phase3/frozen.json (commit it)
    python v3/phase3/search.py exam --final once

Every flight is kept in build/v3/phase3/flights.jsonl, so a stopped command carries on
where it was. Results of calibration, searches and exam go to v3/phase3/results/.
"""

import argparse
import json
import math
import multiprocessing
import random
import sys
import time
from datetime import datetime
from pathlib import Path

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

import rules  # noqa: E402
import stats  # noqa: E402  (Phase 0's, on the path since rules)
import traffic  # noqa: E402
from traffic import DISCOVERY, DRONES, EXAM_SEEDS, LADDER, LOCKED, LOCKED_MINDS  # noqa: E402

RESULTS = HERE / "results"
STORE = rules.ROOT / "build" / "v3" / "phase3" / "flights.jsonl"
TARGET, AIM = (0.15, 0.35), 0.25
LONGEST = 1.15          # median trip against no rules
BUDGET = 12000          # flights of one search at most
MOST_RULES = 5
SCREEN, BUILD, DELETE = 4, 8, 60        # seeds per place
FROM_SCREEN, FOR_THE_REST = 30, 10      # candidates in a build round
STOP_BELOW = 0.05       # a rule must take away this share of what is left
NEEDED = 0.03           # and its removal must cost this share of the no-rules number
# First seed of each stage; rounds move on by 100, passes of deletion by 1000.
FIRST = {"calibrate": 1, "screen": 1001, "build": 2001, "delete": 5001, "random": 20001}


class Refused(Exception):
    pass


# ---- flying, never twice --------------------------------------------------

def _start_worker():
    if sys.platform == "win32":
        import ctypes
        kernel = ctypes.windll.kernel32
        kernel.SetPriorityClass(ctypes.c_void_p(-1), 0x4000)    # below normal


def _one(task):
    key, place, seed, level, book, options = task
    return key, traffic.fly(place, seed, level, rules.book_of(book), **options)


class Flights:
    def __init__(self, jobs, store=STORE):
        self.jobs, self.store, self.done = jobs, Path(store), {}
        self.store.parent.mkdir(parents=True, exist_ok=True)
        if self.store.exists():
            for line in self.store.read_text(encoding="utf-8").splitlines():
                try:
                    key, flight = json.loads(line)
                    self.done[key] = flight
                except ValueError:
                    continue            # half a last line of a stopped run
        self.pool = None

    def close(self):
        if self.pool:
            self.pool.terminate()
            self.pool.join()

    def fly(self, label, wanted):
        """wanted: [(book id, place, seed, level, options)]. Returns the flights in order."""
        keys, missing = [], []
        for book, place, seed, level, options in wanted:
            extra = "".join(f"|{k}={options[k]}" for k in sorted(options) if k != "final")
            key = f"{place}|{seed}|{level}|{book}{extra}"
            keys.append(key)
            if key not in self.done:
                missing.append((key, place, seed, level, book, options))
        if missing:
            print(f"{label}: {len(missing)} flights to go of {len(wanted)}, about "
                  f"{0.75 * len(missing) / self.jobs / 60:.1f} min", flush=True)
            start = time.time()
            if self.jobs > 1 and self.pool is None:
                self.pool = multiprocessing.Pool(self.jobs, _start_worker)
            flown = (self.pool.imap_unordered(_one, missing, 4) if self.jobs > 1
                     else map(_one, missing))
            with open(self.store, "a", encoding="utf-8", newline="\n") as out:
                for key, flight in flown:
                    self.done[key] = flight
                    out.write(json.dumps([key, flight], separators=(",", ":")) + "\n")
            print(f"{label}: {time.time() - start:.0f} s", flush=True)
        return [self.done[key] for key in keys]


# ---- counting -------------------------------------------------------------

def failed(flight, who=None):
    """Drones that crashed or were still under way. who: a set of ids, None = all."""
    return sum(f != "a" and (who is None or i in who) for i, f in enumerate(flight["fate"]))


def trip_ratio(base, arm):
    return stats.trip_times([f["times"] for f in base], [f["times"] for f in arm])["ratio"]


def score(base, arm):
    n = len(arm) * DRONES
    ratio = trip_ratio(base, arm)
    return {"failed": sum(map(failed, arm)), "drones": n, "trip": ratio,
            "allowed": ratio is not None and ratio <= LONGEST}


def levels():
    path = RESULTS / "calibration.json"
    if not path.exists():
        raise Refused("run calibrate first")
    return json.loads(path.read_text(encoding="utf-8"))["levels"]


def compare(flights, label, books, seeds, level, places=DISCOVERY):
    """{book id: [flights]} for "none" and every book, same seeds in every place."""
    ids = list(dict.fromkeys(["none", *books]))
    where = [(p, s) for p in places for s in seeds]
    flown = flights.fly(label, [(b, p, s, level[p], {}) for p, s in where for b in ids])
    return {b: flown[k::len(ids)] for k, b in enumerate(ids)}


def save(path, data):
    path.parent.mkdir(parents=True, exist_ok=True)
    data = {"when": datetime.now().astimezone().isoformat(timespec="seconds"), **data}
    path.write_text(json.dumps(data, indent=1) + "\n", encoding="utf-8", newline="\n")
    print("wrote", path)


# ---- calibrate ------------------------------------------------------------

def calibrate(flights):
    seeds, tried, chosen = range(FIRST["calibrate"], FIRST["calibrate"] + 40), {}, {}
    for place in DISCOVERY:
        flown = flights.fly(f"calibrate {place}", [("none", place, s, k, {})
                                                   for k in range(len(LADDER)) for s in seeds])
        n = len(seeds)
        tried[place] = [sum(map(failed, flown[k * n:(k + 1) * n])) / (n * DRONES)
                        for k in range(len(LADDER))]
        chosen[place] = min(range(len(LADDER)), key=lambda k: abs(tried[place][k] - AIM))
        share = tried[place][chosen[place]]
        print(f"{place}: level {chosen[place]}, {share:.1%} fail without rules"
              + ("" if TARGET[0] <= share <= TARGET[1] else "  OUTSIDE 15 to 35 %"))
    # Locked places can't be tried beforehand: they get the middle one of the three.
    middle = sorted(chosen.values())[1]
    save(RESULTS / "calibration.json", {"levels": {**chosen, **{p: middle for p in LOCKED}},
                                        "failing_by_level": tried})


# ---- the search -----------------------------------------------------------

def ranked(scores):
    """Allowed ones, fewest failures first; ties by shorter trips, then by name."""
    return sorted((b for b in scores if b != "none" and scores[b]["allowed"]),
                  key=lambda b: (scores[b]["failed"], scores[b]["trip"], b))


def _without(book, k):
    return rules.book_id(rules.book_of(book)[:k] + rules.book_of(book)[k + 1:])


def build(flights, single=None):
    level, spent, log = levels(), 0, {}
    single = single or [r.id for r in rules.all_rules()]

    seeds = range(FIRST["screen"], FIRST["screen"] + SCREEN)
    arms = compare(flights, "screen", single, seeds, level)
    spent += sum(map(len, arms.values()))
    scores = {b: score(arms["none"], f) for b, f in arms.items()}
    order = ranked(scores)
    by_place = {}
    for k, place in enumerate(DISCOVERY):
        part = slice(k * SCREEN, (k + 1) * SCREEN)
        by_place[place] = sorted(order, key=lambda b: (sum(map(failed, arms[b][part])),
                                                       scores[b]["failed"], b))
    log["screen"] = scores
    print("screen: none", scores["none"]["failed"], "best",
          [(b, scores[b]["failed"]) for b in order[:5]])

    book, log["build"] = "none", []
    for turn in range(MOST_RULES):
        # The 10 that best fix what is left: the best of the screen in the place where the
        # rulebook so far fails most.
        worst = log["build"][-1]["worst_place"] if log["build"] else None
        pool = order[:FROM_SCREEN]
        pool += [b for b in by_place.get(worst, order) if b not in pool][:FOR_THE_REST]
        have = [] if book == "none" else book.split("+")
        tries = ["+".join([*have, b]) for b in pool if b not in have]
        seeds = range(FIRST["build"] + 100 * turn, FIRST["build"] + 100 * turn + BUILD)
        cost = (len(tries) + 2) * BUILD * len(DISCOVERY)
        if spent + cost + (turn + 2) * DELETE * len(DISCOVERY) > BUDGET:
            print("build: no flights left for another round")
            break
        arms = compare(flights, f"build {turn + 1}", [book, *tries], seeds, level)
        spent += sum(map(len, arms.values()))
        scores = {b: score(arms["none"], f) for b, f in arms.items()}
        best = next((b for b in ranked({b: scores[b] for b in tries})), None)
        left = scores[book]["failed"]
        good = best is not None and left > 0 and scores[best]["failed"] <= left * (1 - STOP_BELOW)
        now = best if good else book
        fails = {p: sum(map(failed, arms[now][k * BUILD:(k + 1) * BUILD]))
                 for k, p in enumerate(DISCOVERY)}
        log["build"].append({"before": book, "scores": scores, "taken": best if good else None,
                             "worst_place": max(fails, key=fails.get)})
        print(f"build {turn + 1}: {left} left with {book}; best {best} "
              f"{scores[best]['failed'] if best else '-'}{'' if good else ', not enough: stop'}")
        if not good:
            break
        book = best

    log["delete"] = []
    turn = 0
    while book != "none" and "+" in book:
        size = book.count("+") + 1
        if spent + (size + 2) * DELETE * len(DISCOVERY) > BUDGET:
            print("delete: no flights left for another pass")
            break
        seeds = range(FIRST["delete"] + 1000 * turn, FIRST["delete"] + 1000 * turn + DELETE)
        less = [_without(book, k) for k in range(size)]
        arms = compare(flights, f"delete {turn + 1}", [book, *less], seeds, level)
        spent += sum(map(len, arms.values()))
        scores = {b: score(arms["none"], f) for b, f in arms.items()}
        costs = {b: scores[b]["failed"] - scores[book]["failed"] for b in less}
        weakest = min(less, key=lambda b: (costs[b], b))
        gone = costs[weakest] < NEEDED * scores["none"]["failed"] and scores[weakest]["allowed"]
        log["delete"].append({"book": book, "scores": scores, "taken_out": weakest if gone else None})
        print(f"delete {turn + 1}: none {scores['none']['failed']}, {book} "
              f"{scores[book]['failed']}, without each {[scores[b]['failed'] for b in less]}"
              + (f" -> {weakest}" if gone else ": all needed"))
        if not gone:
            break
        book, turn = weakest, turn + 1
    save(RESULTS / "build.json", {"book": book, "flights": spent, "levels": level, **log})
    print("rulebook:", book)
    for r in rules.book_of(book):
        print("  ", rules.sentence(r))


def random_books(count):
    rng = random.Random("aeroweave-rulebook/random-rival")
    single, books = [r.id for r in rules.all_rules()], []
    while len(books) < count:
        book = "+".join(rng.sample(single, rng.randint(1, MOST_RULES)))
        if book not in books:
            books.append(book)
    return books


def rival(flights):
    """Random rulebooks, the field halved each round, every round about as many flights."""
    path = RESULTS / "build.json"
    if not path.exists():
        raise Refused("run build first: the rival gets as many flights as it used")
    budget, level = json.loads(path.read_text(encoding="utf-8"))["flights"], levels()
    places = len(DISCOVERY)
    count = 2
    while (count + 9) * places * math.ceil(math.log2(count + 8)) <= budget:
        count += 8
    field, log, spent, first = random_books(count), [], 0, FIRST["random"]
    rounds = math.ceil(math.log2(count))
    for turn in range(rounds):
        per_round = (budget - spent) / (rounds - turn)
        n = max(1, int(per_round / (places * (len(field) + 1))))
        seeds, first = range(first, first + n), first + n
        arms = compare(flights, f"random {turn + 1} of {rounds}, {len(field)} rulebooks", field,
                       seeds, level)
        spent += sum(map(len, arms.values()))
        scores = {b: score(arms["none"], f) for b, f in arms.items()}
        order = ranked(scores) or sorted(field, key=lambda b: (scores[b]["failed"], b))
        log.append({"seeds": [seeds[0], seeds[-1]], "none": scores["none"],
                    "scores": {b: scores[b] for b in order[:20]}})
        field = order[:max(1, math.ceil(len(field) / 2))]
        if len(field) == 1:
            break
    save(RESULTS / "random.json", {"book": field[0], "flights": spent, "tried": count,
                                   "rounds": log})
    print("random winner:", field[0], f"({spent} flights, the search used {budget})")


# ---- freeze and exam ------------------------------------------------------

FROZEN, LOCK = HERE / "frozen.json", HERE / "exam.lock"


def freeze(flights):
    if FROZEN.exists():
        raise Refused("frozen.json exists: the rulebook is frozen already")
    if not (RESULTS / "random.json").exists():
        raise Refused("run build and random first")
    ours, theirs = (json.loads((RESULTS / f"{n}.json").read_text(encoding="utf-8"))["book"]
                    for n in ("build", "random"))
    save(FROZEN, {"rulebook": ours, "random": theirs, "levels": levels(),
                  "sentences": [rules.sentence(r) for r in rules.book_of(ours)]})


def exam_arms(ours, theirs):
    """{name: (book id, options)}, everything the exam flies."""
    arms = {"none": ("none", {}), "rulebook": (ours, {}), "random": (theirs, {}),
            "keep right": (rules.book_id(rules.KEEP_RIGHT), {}),
            "phase 0 rule": (rules.book_id(rules.PHASE0), {}),
            "orca for all": ("none", {"all_orca": True})}
    if "+" in ours:
        for k, r in enumerate(ours.split("+")):
            arms[f"without {r}"] = (_without(ours, k), {})
    for share in (4, 8):
        arms[f"none, {share} of {DRONES} ignoring"] = ("none", {"ignoring": share})
        arms[f"rulebook, {share} of {DRONES} ignoring"] = (ours, {"ignoring": share})
    return arms


def judge(flown, ours):
    """The pass marks (docs/rulebook.md), from {arm: [flights]}, the first half of each list being
    the first locked place."""
    def lost(arm, part=slice(None), who=None):
        return [failed(f, who(f) if who else None) for f in flown[arm][part]]

    def strangers(f):
        return {i for i, m in enumerate(f["minds"]) if m in (x[0] for x in LOCKED_MINDS)}

    half = len(flown["none"]) // 2
    sure = lambda c: c["fewer_per_seed_interval"][0] > 0  # noqa: E731
    versus = {a: stats.compare_counts(lost(a), lost("rulebook"))
              for a in ("none", "keep right", "random", "phase 0 rule", "orca for all")}
    trip = trip_ratio(flown["none"], flown["rulebook"])
    outside = stats.compare_counts(lost("none", who=strangers), lost("rulebook", who=strangers))
    taken_out = {a: stats.compare_counts(lost("rulebook"), lost(a))
                 for a in flown if a.startswith("without ")}
    places = {p: stats.compare_counts(lost("none", part), lost("rulebook", part))
              for p, part in zip(LOCKED, (slice(0, half), slice(half, None)))}
    base = versus["none"]
    marks = {
        "a": bool(base["reduction"] is not None and base["reduction"] >= 0.40 and sure(base)),
        "b": sure(versus["keep right"]),
        "c": sure(versus["random"]),
        "d": trip is not None and trip <= LONGEST,
        "e": sure(outside),
        "f": ours != "none" and not any(sure(c) for c in taken_out.values()),
        "g": all(c["arm"] < c["base"] for c in places.values()),
    }
    return {"marks": marks, "passed": all(marks.values()), "rulebook_against": versus,
            "trip": trip, "locked_minds": outside, "places": places,
            "taking_out": taken_out}


def exam(flights, final):
    if not final:
        raise Refused("the exam is flown once: say --final")
    if not FROZEN.exists():
        raise Refused("freeze the rulebook first, and commit frozen.json")
    if (RESULTS / "exam.json").exists():
        raise Refused("the exam has been flown (results/exam.json)")
    frozen = json.loads(FROZEN.read_text(encoding="utf-8"))
    ours = frozen["rulebook"]
    if LOCK.exists():
        if LOCK.read_text(encoding="utf-8").splitlines()[1] != ours:
            raise Refused("exam.lock belongs to another rulebook")
        print("carrying on a stopped exam of the same rulebook")
    else:
        LOCK.write_text(f"{datetime.now().astimezone().isoformat()}\n{ours}\n",
                        encoding="utf-8", newline="\n")
    arms = exam_arms(ours, frozen["random"])
    where = [(p, s) for p in LOCKED for s in EXAM_SEEDS[p]]
    names = list(arms)
    flown = flights.fly("exam", [(arms[a][0], p, s, frozen["levels"][p],
                                  {**arms[a][1], "final": True}) for p, s in where for a in names])
    by_arm = {a: flown[k::len(names)] for k, a in enumerate(names)}
    verdict = judge(by_arm, ours)
    table = {}
    for a, fs in by_arm.items():
        base = by_arm["none"] if "ignoring" not in a else by_arm["none," + a.split(",", 1)[1]]
        groups = [g for f in fs for i, g in enumerate(f["fate"]) if i in f["ignore"]]
        table[a] = {"book": arms[a][0], "drones": len(fs) * DRONES,
                    "failed": sum(map(failed, fs)),
                    "crashed": sum(f["fate"].count("c") for f in fs),
                    "failed_by_place": {p: sum(map(failed, fs[k * len(fs) // 2:(k + 1) * len(fs) // 2]))
                                        for k, p in enumerate(LOCKED)},
                    "failed_ignoring": sum(g != "a" for g in groups), "ignoring": len(groups),
                    "trip": trip_ratio(base, fs),
                    "failed_by_seed": [failed(f) for f in fs]}
    save(RESULTS / "exam.json", {"rulebook": ours, "sentences": frozen["sentences"],
                                 "random_book": frozen["random"], **verdict, "arms": table})
    show(json.loads((RESULTS / "exam.json").read_text(encoding="utf-8")))


def show(data):
    for name, a in data["arms"].items():
        trip = "-" if a["trip"] is None else f"{a['trip']:.3f}"
        print(f"{name:42s} failed {a['failed']:5d} of {a['drones']}  crashed {a['crashed']:5d}  "
              f"trip {trip}")
    for mark, good in data["marks"].items():
        print(f"mark {mark}: {'PASS' if good else 'MISS'}")


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("stage", choices=("calibrate", "build", "random", "freeze", "exam"))
    parser.add_argument("--jobs", type=int, default=9)
    parser.add_argument("--final", action="store_true")
    args = parser.parse_args(argv)
    flights = Flights(args.jobs)
    try:
        if args.stage == "exam":
            exam(flights, args.final)
        else:
            {"calibrate": calibrate, "build": build, "random": rival,
             "freeze": freeze}[args.stage](flights)
    except (Refused, traffic.LockedAway) as e:
        print("refused:", e, file=sys.stderr)
        return 2
    finally:
        flights.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
