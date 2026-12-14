"""Proof of the evidence ledger and assurance report (docs/p5-spec.md, P5e).

    python examples/assurance_proof.py [--out DIR]

One campaign with the couriers of examples/couriers.py: the gate compares
Courier (A) with BlindCourier (B), a case where only B fails is shrunk to a
minimal reproducer, and everything goes into one evidence bundle.

  1 campaign   the bundle and its claims, each with its validity boundary
  2 report     made again from the bundle: the same bytes
  3 again      the whole campaign a second time: the same head hash
  4 tamper     one recorded frame, one claim, or the report edited
  5 offline    checked by evidence.py alone, without the package
"""

import argparse
import json
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

import common  # also puts python/ on the import path

from aeroweave import (EvidenceBuilder, Profile, claim_from_minimised, claim_from_rate,
                       claims_from_regression, domain_of, load_bundle, load_specs,
                       minimise, regress, run, verify_bundle, violation_rate,
                       write_diff, write_fault_spans, write_report)
from couriers import BlindCourier, Courier

PROFILE = common.ROOT / "profiles" / "regression-round.json"
SPECS = common.ROOT / "specs" / "regression.json"
EVIDENCE = common.ROOT / "python" / "aeroweave" / "evidence.py"
SEEDS = range(8000, 8020)           # for the rate on the minimal scenario


def campaign(out, scratch):
    """Fly everything and write the bundle into out; returns (head, report)."""
    profile = Profile.load(PROFILE)
    specs = load_specs(SPECS)
    report = regress(profile, Courier, BlindCourier, specs)
    worst = next(c for c in report.differential if c.spec == "no-fly")
    spec = next(s for s in specs if s.id == worst.spec)
    small = minimise(worst.scenario, spec, BlindCourier, worst.seed, reference=Courier,
                     out=scratch / "minimal")
    rate = violation_rate(small.scenario, spec, BlindCourier, SEEDS)
    a = run(worst.scenario, Courier, worst.seed, runs_dir=scratch, name="a")
    b = run(worst.scenario, BlindCourier, worst.seed, runs_dir=scratch, name="b")
    write_fault_spans(b.path)
    write_diff(a.path, b.path, spec)

    builder = EvidenceBuilder("courier-gate")
    builder.add_sut("A", Courier)
    builder.add_sut("B", BlindCourier)
    builder.add_specs(specs)
    builder.add_profile(profile)
    builder.add_seeds("minimal-scenario-rate", SEEDS)
    builder.add_run("case-A", a.path)
    builder.add_run("case-B", b.path)
    builder.add_regression("A-vs-B", report)
    builder.add_repro("no-fly", small)
    for claim in claims_from_regression(report, specs, profile):
        builder.add_claim(claim)
    builder.add_claim(claim_from_rate(
        "rate-on-minimal-scenario", spec, rate,
        domain_of([small.scenario], profile="the minimal scenario",
                  seeds=f"{SEEDS[0]} to {SEEDS[-1]}"), subject="BlindCourier"))
    builder.add_claim(claim_from_minimised("counterexample", small,
                                           subject="BlindCourier"))
    return builder.write(out), report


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
    parser = argparse.ArgumentParser(description="Build and check an evidence bundle.")
    parser.add_argument("--out", help="folder to fill (default: a new one in "
                                      "runs/assurance/)")
    args = parser.parse_args(argv)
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
            out = Path(tempfile.mkdtemp(prefix="proof-", dir=base))
        bundle = out / "bundle"
        with tempfile.TemporaryDirectory() as folder:
            scratch = Path(folder)

            print("1 campaign")
            head, report = campaign(bundle, scratch / "first")
            data = load_bundle(bundle, head)
            print(f"    gate: {report.verdict} ({report.flights} flights); "
                  f"{len(data['files'])} files in the chain")
            print(f"    head {head}")
            print(f"    {bundle}")
            for claim in data["claims"]:
                print(f"    claim {claim['id']}: {claim['statement']}")
            check(f"all {len(data['claims'])} claims state model, profile, what they do "
                  "not cover and their defeaters",
                  data["claims"] and all(
                      c["domain"]["model"] and c["domain"]["profile"]
                      and c["domain"]["does_not_cover"] and c["defeaters"]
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
            second, _ = campaign(scratch / "bundle2", scratch / "second")
            check("the whole campaign flown again gives the same head", second == head)

            print("\n4 tamper")

            def copy(name):
                return Path(shutil.copytree(bundle, scratch / name))

            edited = copy("edited-frame")
            line = nudge_frame(edited / "runs" / "case-B" / "frames.jsonl")
            found = verify_bundle(edited, head)
            print(f"    {found.problem}")
            check(f"1 mm in one frame breaks the chain, at line {line}",
                  not found.ok and "frames.jsonl" in found.problem
                  and f"line {line} " in found.problem)
            for title, name, old, new in (
                    ("a claim's value", "claims.json", '"level": 0.95', '"level": 0.99'),
                    ("the report", "report.md", "does not say", "does say"),
                    ("the manifest", "manifest.json", '"seed": ', '"seed": 1')):
                changed = copy(f"edited-{name}")
                text = (changed / name).read_text(encoding="utf-8")
                (changed / name).write_text(text.replace(old, new, 1), encoding="utf-8",
                                            newline="\n")
                found = verify_bundle(changed, head)
                print(f"    {found.problem}")
                check(f"editing {title} is found", old in text and not found.ok)

            print("\n5 offline")
            alone = scratch / "alone"
            alone.mkdir()
            shutil.copy(EVIDENCE, alone / "evidence.py")

            def offline(target):
                # -I -S: no user or site packages; the package is not on the path.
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
