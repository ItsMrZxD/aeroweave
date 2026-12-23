"""Makes results/summary.json, the numbers of the rulebook page's "What is proven", from
the full-size results in v3/phase4/results/full/.

    python v3/phase4/summary.py --second-machine 2 3

A model is "proven" only if every pass mark set for it beforehand holds here (docs/shield.md):
model 2 a to k, model 3 a, b, c, d, e, k and the braking distance. Mark a is computed now
(the checker and the damaged certificates, about a minute). Mark k, the same on GitHub's
machines, is in none of these files: --second-machine names the models that passed there.
A missing file makes its marks fail.
"""

import argparse
import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import attack3  # noqa: E402  (its sizes; also sets sys.path for the rest)
import broken  # noqa: E402
import broken3  # noqa: E402
import checker  # noqa: E402
import checker3  # noqa: E402

FULL = HERE / "results" / "full"
OUT = HERE / "results" / "summary.json"
TICKS = 5_000_000
STAGES = {2: ("attack", "conformance", "price", "certificate2.json", checker, broken),
          3: ("attack3", "conformance3", "price3", "certificate3.json", checker3, broken3)}


def read(folder, name):
    path = folder / f"{name}.json"
    return json.loads(path.read_text(encoding="utf-8")) if path.exists() else None


def shared(folder, name):
    """A campaign that may have been shared out: name.json and name-*.json, added up."""
    claims, damaged = {}, []
    for path in sorted(folder.glob(f"{name}.json")) + sorted(folder.glob(f"{name}-*.json")):
        data = json.loads(path.read_text(encoding="utf-8"))
        damaged += data.get("damaged", [])
        for claim, row in data["claims"].items():
            total = claims.setdefault(claim, dict.fromkeys(
                ("flights", "touched", "bare_touched", "alarms"), 0))
            for key in total:
                total[key] += row[key]
    return claims, damaged


def checker_mark(certificate_file, check, cases):
    certificate = json.loads((HERE / certificate_file).read_text(encoding="utf-8"))
    accepted = not any(check.check(certificate).values())
    rows = cases.run(certificate)
    return accepted and len(rows) >= 20 and all(r["ok"] for r in rows)


def flown(claims, names, share):
    return all(n in claims and claims[n]["flights"] >= attack3.MARKS[n]
               and claims[n]["touched"] == 0 and claims[n]["alarms"] == 0
               and claims[n]["bare_touched"] >= share * claims[n]["flights"] for n in names)


def blocked(prices):
    """[runs that ended with drones blocked for good, runs] going straight and keeping
    right, over every price file there is."""
    out = {"straight": [0, 0], "keeping right": [0, 0]}
    for price in prices:
        for name, row in price["crossings"].items():
            total = out[name.split(", ")[1]]
            total[0] += row["runs_blocked"]
            total[1] += row["runs"]
    return out


def limits(certificate_file, check):
    p = check.load(json.loads((HERE / certificate_file).read_text(encoding="utf-8")))
    p = p[0] if isinstance(p, tuple) else p
    out = {"wind_m_s": float(p["W"]), "position_m": float(p["E"])}
    if "D" in p:
        out["push_m_s2"] = float(p["D"])
    return out


def stage(model, folder, second):
    attack, conformance, price, certificate_file, check, cases = STAGES[model]
    claims, damaged = shared(folder, attack)
    ticks = read(folder, conformance)
    cost = read(folder, price)
    stats = ticks["stats"] if ticks else {}
    count = stats.get("drone_ticks", stats.get("tube_ticks", 0) + stats.get("hold_ticks", 0))
    marks = {
        "a": checker_mark(certificate_file, check, cases),
        "b": bool(ticks and ticks["passed"] and count >= TICKS),
        "c": flown(claims, ("flights",), 0.9),
        "d": flown(claims, ("pairs", "swarms"), 0.8),
        "e": len(damaged) >= 6 and all(r["caught"] and not r["real_touched"] for r in damaged),
        "k": model in second,
    }
    braking = None
    if cost:
        rows = cost["braking"].values()
        braking = max(r.get("new", r).get("first_braking") for r in rows)
    if model == 2:
        for letter, name in zip("fghi", ("f braking within 6 m", "g 7.5 m/s every way",
                                         "h 5 m corridor", "i trips within 1.3")):
            marks[letter] = bool(cost and cost["marks"][name])
        hunt = read(folder, "hunt")
        marks["j"] = bool(hunt and hunt["passed"] and hunt["inside"]["flights"] >= 5000
                          and hunt["inside"]["touches"] == 0)
    else:
        marks["braking"] = bool(cost and cost["marks"]["l braking"])
    total = {key: sum(row[key] for row in claims.values())
             for key in ("flights", "touched", "bare_touched", "alarms")}
    return {"proven": all(marks.values()), "marks": dict(sorted(marks.items())),
            "limits": limits(certificate_file, check), "engine_ticks": count,
            "hostile": total, "first_braking_m": braking}, cost


def model4(folder):
    data = read(folder, "attack4")
    if not data or not data.get("overall"):
        return None
    ways = {way: {key: row[key] for key in ("flights", "touched", "alarm_flights")}
            for way, row in data["overall"].items()}
    ways["watchman"]["median_first_alarm_s"] = (
        data["overall"]["watchman"]["first_alarm_s"]["median"])
    bodies = {k: v for k, v in data["nominal"].items() if k != "model 3"}
    return {"ways": ways, "bodies": len(bodies),
            "nominal_place_worst_m": max(v["place_worst_m"] for v in bodies.values())}


def make(folder, second):
    out, prices = {}, []
    for model in STAGES:
        out[f"model{model}"], cost = stage(model, folder, second)
        prices += [cost] if cost else []
    out["blocked"] = blocked(prices)
    out["model4"] = model4(folder)
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--from", dest="folder", default=str(FULL), help="the results")
    ap.add_argument("--second-machine", type=int, nargs="*", default=[], choices=(2, 3),
                    help="models whose checker, b, c and d also passed on GitHub")
    ap.add_argument("--out", default=str(OUT))
    args = ap.parse_args()
    summary = make(Path(args.folder), set(args.second_machine))
    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(summary, indent=1) + "\n", encoding="utf-8", newline="\n")
    for model in STAGES:
        row = summary[f"model{model}"]
        missed = [m for m, good in row["marks"].items() if not good]
        print(f"model {model}: " + ("proven" if row["proven"]
                                    else "not proven, marks not met: " + " ".join(missed)))
    print(f"model 4: " + ("tested" if summary["model4"] else "no results"))
    print(out)
    return 0


if __name__ == "__main__":
    sys.exit(main())
