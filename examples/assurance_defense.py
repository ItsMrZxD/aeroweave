"""Worked example: the P4 defense pipeline as an assurance campaign (P5e).

    python examples/assurance_defense.py [--out DIR] [--seeds N]

Reframes the whole sense -> track -> decide -> respond loop that v2 already built
as a reliability measurement. The built-in defender (examples/defend.py) is flown
over many seeds and scored against two STL specs (specs/defense.json):

  zone-hold           no intruder breaches the protected site
  no-friendly-contact a responder never closes on a harmless traffic drone

Each becomes a claim with a 95% interval and a validity boundary that says, in so
many words, that this is a measurement of the simulated loop and not an engagement
or safety claim. Everything -- the claims, two recorded runs, the viewer overlays --
goes into one hash-pinned evidence bundle, which is then:

  1 campaign   built, every claim carrying its validity boundary
  2 report     made again from the bundle: the same bytes
  3 again      the whole campaign a second time: the same head hash
  4 tamper     one recorded frame edited -> the chain breaks
  5 offline    checked by evidence.py alone, standard library only

A "tag" is only closeness; nothing here is validated against real vehicles.
"""

import argparse
import json
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

import common  # also puts python/ on the import path

from aeroweave import (EvidenceBuilder, ScriptedPath, StraightApproach, TeamDefender,
                       TeamRunner, claim_from_rate, domain_of, load_bundle, load_specs,
                       load_scenario, score_run, verify_bundle, write_fault_spans,
                       write_report)
from aeroweave.stats import wilson

EVIDENCE = common.ROOT / "python" / "aeroweave" / "evidence.py"
SPECS = common.ROOT / "specs" / "defense.json"
SINGLE = "scenarios/defense/single.json"
AMONG = "scenarios/defense/among-traffic.json"


def intruder():
    return StraightApproach(speed=5.0)


def traffic():
    return ScriptedPath(points=[(10, 50, 10.0)], speed=5.0)


def fly(scenario, controllers, seed, runs_dir, name):
    """One defense flight with the built-in defender -> its TeamResult."""
    defender = TeamDefender()
    return TeamRunner({"defender": defender.factory, **controllers}).run(
        scenario, seed=seed, hooks=[defender], runs_dir=runs_dir, name=name)


def rate(scenario, controllers, spec, seeds, scratch):
    """Fly every seed, score against spec, and shape falsify.violation_rate()'s dict."""
    scores = []
    for seed in seeds:
        result = fly(scenario, controllers, seed, scratch, f"s{seed}")
        scores.append(score_run(result.run, spec))
    hits = sum(s.violates for s in scores)
    low, high = wilson(hits, len(scores))
    return {"n": len(scores), "violations": hits,
            "rate": hits / len(scores) if scores else 0.0, "ci_low": low,
            "ci_high": high, "errors": sum(s.verdict == "error" for s in scores),
            "min_robustness": min((s.robustness for s in scores), default=None)}


DOES_NOT_COVER = (
    "an engagement, interception or safety claim: a tag is only closeness in the "
    "simulation, and the loop is measured for reliability, not sanctioned for use",
    "real radars, cameras, acoustic posts or their clutter, and real intruder tactics",
)


def campaign(out, scratch, seeds):
    """Fly the pipeline, score it, and write the bundle into out; returns the head."""
    specs = load_specs(SPECS)
    zone_hold = next(s for s in specs if s.id == "zone-hold")
    no_contact = next(s for s in specs if s.id == "no-friendly-contact")
    single = load_scenario(SINGLE)
    among = load_scenario(AMONG)

    single_ctl = {"intruder": intruder}
    among_ctl = {"intruder": intruder, "traffic": traffic}
    zh_single = rate(single, single_ctl, zone_hold, seeds, scratch / "zh-single")
    zh_among = rate(among, among_ctl, zone_hold, seeds, scratch / "zh-among")
    nc_among = rate(among, among_ctl, no_contact, seeds, scratch / "nc-among")

    first = seeds[0]
    a = fly(single, single_ctl, first, scratch, "single")
    b = fly(among, among_ctl, first, scratch, "among")
    write_fault_spans(a.run.path)
    write_fault_spans(b.run.path)

    seed_text = f"{seeds[0]} to {seeds[-1]}"
    dom_single = domain_of([single], profile="defense-single", seeds=seed_text,
                           does_not_cover=DOES_NOT_COVER)
    dom_among = domain_of([among], profile="defense-among-traffic", seeds=seed_text,
                          does_not_cover=DOES_NOT_COVER)

    builder = EvidenceBuilder("defense-pipeline")
    builder.add_sut("defender", TeamDefender)
    builder.add_specs(specs)
    builder.add_seeds("campaign", seeds)
    builder.add_run("single", a.run.path)
    builder.add_run("among-traffic", b.run.path)
    builder.add_claim(claim_from_rate("zone-hold-single", zone_hold, zh_single,
                                      dom_single, subject="the built-in defender"))
    builder.add_claim(claim_from_rate("zone-hold-among-traffic", zone_hold, zh_among,
                                      dom_among, subject="the built-in defender"))
    builder.add_claim(claim_from_rate("no-friendly-contact", no_contact, nc_among,
                                      dom_among, subject="the built-in defender"))
    return builder.write(out), (zh_single, zh_among, nc_among)


def nudge_frame(path):
    """Move one drone by 1 mm in one recorded frame; returns the line number."""
    lines = path.read_bytes().split(b"\n")
    k = len(lines) // 2
    frame = json.loads(lines[k])
    frame["truth"][0][2] += 0.001
    lines[k] = json.dumps(frame, separators=(",", ":")).encode("utf-8")
    path.write_bytes(b"\n".join(lines))
    return k + 1


def main(argv=None):
    parser = argparse.ArgumentParser(description="Assurance campaign on the defender.")
    parser.add_argument("--out", help="folder to fill (default: a new one in "
                                      "runs/assurance/)")
    parser.add_argument("--seeds", type=int, default=20, help="flights per claim")
    args = parser.parse_args(argv)
    seeds = range(9000, 9000 + args.seeds)
    ok = True

    def check(name, passed):
        nonlocal ok
        ok = ok and bool(passed)
        print(f"  {'ok  ' if passed else 'FAIL'} {name}")

    def work():
        if args.out:
            out = Path(args.out)
        else:
            base = common.ROOT / "runs" / "assurance"
            base.mkdir(parents=True, exist_ok=True)
            out = Path(tempfile.mkdtemp(prefix="defense-", dir=base))
        bundle = out / "bundle"
        with tempfile.TemporaryDirectory() as folder:
            scratch = Path(folder)

            print("1 campaign")
            head, (zh_single, zh_among, nc_among) = campaign(bundle, scratch / "first",
                                                             seeds)
            data = load_bundle(bundle, head)
            print(f"    defender flown {len(seeds)} seeds per claim; "
                  f"{len(data['files'])} files in the chain")
            print(f"    head {head}")
            print(f"    {bundle}")
            print(f"    zone-hold single: {zh_single['violations']}/{zh_single['n']} "
                  f"breaches, among traffic: {zh_among['violations']}/{zh_among['n']}")
            print(f"    no-friendly-contact: {nc_among['violations']}/{nc_among['n']} "
                  f"too close to traffic")
            for claim in data["claims"]:
                print(f"    claim {claim['id']}: {claim['statement']}")
            check(f"all {len(data['claims'])} claims state model, profile, what they do "
                  "not cover and their defeaters",
                  data["claims"] and all(
                      c["domain"]["model"] and c["domain"]["profile"]
                      and c["domain"]["does_not_cover"] and c["defeaters"]
                      for c in data["claims"]))
            check("no claim uses certification or compliance language",
                  all("certif" not in json.dumps(c).lower()
                      and "complian" not in json.dumps(c).lower()
                      for c in data["claims"]))
            found = verify_bundle(bundle, head)
            check(f"the bundle passes under its head ({found.problem or 'no break'})",
                  found.ok)

            print("\n2 report")
            before = {n: (bundle / n).read_bytes() for n in ("report.md", "report.html")}
            for name in before:
                (bundle / name).unlink()
            write_report(bundle)
            check("report.md and report.html come out byte for byte",
                  all((bundle / n).read_bytes() == b for n, b in before.items()))

            print("\n3 again")
            second, _ = campaign(scratch / "bundle2", scratch / "second", seeds)
            check("the whole campaign flown again gives the same head", second == head)

            print("\n4 tamper")
            edited = Path(shutil.copytree(bundle, scratch / "edited"))
            line = nudge_frame(edited / "runs" / "single" / "frames.jsonl")
            found = verify_bundle(edited, head)
            print(f"    {found.problem}")
            check(f"1 mm in one frame breaks the chain, at line {line}",
                  not found.ok and "frames.jsonl" in found.problem
                  and f"line {line} " in found.problem)

            print("\n5 offline")
            alone = scratch / "alone"
            alone.mkdir()
            shutil.copy(EVIDENCE, alone / "evidence.py")

            def offline(target):
                done = subprocess.run(
                    [sys.executable, "-I", "-S", str(alone / "evidence.py"),
                     str(target), "--head", head], cwd=alone, capture_output=True,
                    text=True, timeout=120)
                print(f"    {(done.stdout or done.stderr).strip()[:110]}")
                return done.returncode

            check("evidence.py alone, standard library only, passes the bundle",
                  offline(bundle) == 0)
            check("and fails the edited one", offline(edited) == 1)

        print("\nPROOF HOLDS" if ok else "\nPROOF FAILED")
        return 0 if ok else 1

    return common.main(work)


if __name__ == "__main__":
    sys.exit(main())
