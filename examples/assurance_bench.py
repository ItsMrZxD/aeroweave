"""The release smoke test: every campaign of assurance-bench-1, end to end.

    python examples/assurance_bench.py [--out DIR] [--only ID ...]

assurance/assurance-bench-1.json is frozen: it names the campaigns, their seeds
and the sha256 of every input file. Each campaign is flown, written as an evidence
bundle and then checked the same way:

  inputs    every file the campaign reads has the frozen hash
  claims    each states model, profile, what it does not cover and its defeaters
  report    made again from the bundle: the same bytes
  again     the whole campaign a second time: the same head hash
  tamper    one recorded frame edited: the chain breaks
  offline   checked by evidence.py alone, standard library only

PASS means the pipeline ran and these checks held (and the campaign's own expected
results, where it has any). It is not a statement that a controller is good: the
claims in the bundles say what was measured. Exit code 0 only if every campaign
asked for passes.
"""

import argparse
import json
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

import common  # also puts python/ on the import path

sys.path.insert(0, str(common.ROOT / "tools"))

from aeroweave import (EvidenceBuilder, Profile, claim_from_minimised, claim_from_rate,
                       claims_from_regression, domain_of, load_bundle, load_specs,
                       minimise, qualify, regress, run, score_run, verify_bundle,
                       violation_rate, write_diff, write_fault_spans, write_report)
from aeroweave.experiment import file_hash
from aeroweave.stats import wilson
from assurance_proof import EVIDENCE, nudge_frame
from couriers import BlindCourier, Courier
from load_policy import Policy, as_controller, load_policy

BENCH = common.ROOT / "assurance" / "assurance-bench-1.json"


class NotWired(Exception):
    """A campaign that is declared in the bench but has no runner yet."""


def load_bench(path=BENCH):
    return json.loads(Path(path).read_text(encoding="utf-8"))


def changed_inputs(bench, entry):
    """The campaign's input files whose content is not the frozen one."""
    return [name for name in entry["inputs"]
            if not (common.ROOT / name).is_file()
            or file_hash(common.ROOT / name) != bench["hashes"].get(name)]


# --- campaigns -------------------------------------------------------------------
# Each: (entry, out, scratch) -> (head, [(check name, passed)]). It writes the
# bundle into out and must give the same head when called again.

def courier_campaign(entry, out, scratch):
    """A native controller with a seeded regression: gate, shrink, measure."""
    profile = Profile.load(common.ROOT / entry["profile"])
    specs = load_specs(common.ROOT / entry["specs"])
    report = regress(profile, Courier, BlindCourier, specs)
    worst = next(c for c in report.differential if c.spec == entry["spec"])
    spec = next(s for s in specs if s.id == worst.spec)
    small = minimise(worst.scenario, spec, BlindCourier, worst.seed, reference=Courier,
                     out=scratch / "minimal")
    seeds = range(entry["rate_seeds"][0], entry["rate_seeds"][1] + 1)
    rate = violation_rate(small.scenario, spec, BlindCourier, seeds)
    a = run(worst.scenario, Courier, worst.seed, runs_dir=scratch, name="a")
    b = run(worst.scenario, BlindCourier, worst.seed, runs_dir=scratch, name="b")
    write_fault_spans(b.path)
    write_diff(a.path, b.path, spec)

    builder = EvidenceBuilder(entry["id"])
    builder.add_sut("A", Courier)
    builder.add_sut("B", BlindCourier)
    builder.add_specs(specs)
    builder.add_profile(profile)
    builder.add_seeds("minimal-scenario-rate", seeds)
    builder.add_run("case-A", a.path)
    builder.add_run("case-B", b.path)
    builder.add_regression("A-vs-B", report)
    builder.add_repro(spec.id, small)
    for claim in claims_from_regression(report, specs, profile):
        builder.add_claim(claim)
    builder.add_claim(claim_from_rate(
        "rate-on-minimal-scenario", spec, rate,
        domain_of([small.scenario], profile="the minimal scenario",
                  seeds=f"{seeds[0]} to {seeds[-1]}"), subject="BlindCourier"))
    builder.add_claim(claim_from_minimised("counterexample", small,
                                           subject="BlindCourier"))
    expect = entry["expect"]
    checks = [(f"the gate's verdict is '{expect['verdict']}' (got '{report.verdict}')",
               report.verdict == expect["verdict"]),
              ("the reproducer is smaller than the case it came from",
               sum(small.after.values()) < sum(small.before.values()))]
    return builder.write(out), checks


def pilot_campaign(entry, out, scratch):
    """The saved P3 pilot: determinism, then each spec's rate in each stratum."""
    profile = Profile.load(common.ROOT / entry["profile"])
    specs = load_specs(common.ROOT / entry["specs"])
    policy_file = common.ROOT / entry["policy"]
    pilot = as_controller(load_policy(policy_file))
    first = profile.seed
    seeds = range(first, first + entry["seeds_per_stratum"])

    level = qualify(profile.scenario("dropout", first), pilot, seed=first,
                    repeats=3).level

    builder = EvidenceBuilder(entry["id"])
    builder.add_sut("pilot", Policy, policy_sha256=file_hash(policy_file),
                    determinism=level)
    builder.add_specs(specs)
    builder.add_profile(profile)
    builder.add_seeds("campaign", seeds)

    violations = {}
    for stratum in profile.strata:
        scores = {s.id: [] for s in specs}
        for seed in seeds:
            scenario = profile.scenario(stratum, seed)
            result = run(scenario, pilot, seed, runs_dir=scratch / stratum,
                         name=f"s{seed}")
            for spec in specs:
                scores[spec.id].append(score_run(result, spec))
            if seed == first:
                write_fault_spans(result.path)
                builder.add_run(stratum, result.path)
        for spec in specs:
            found = scores[spec.id]
            hits = sum(s.violates for s in found)
            low, high = wilson(hits, len(found))
            violations[spec.id, stratum] = hits
            rate = {"n": len(found), "violations": hits, "rate": hits / len(found),
                    "ci_low": low, "ci_high": high,
                    "errors": sum(s.verdict == "error" for s in found),
                    "min_robustness": min(s.robustness for s in found)}
            domain = domain_of([profile.strata[stratum][0]],
                               profile=f"{profile.name}/{stratum}",
                               profile_sha256=profile.hash, strata=[stratum],
                               seeds=f"{seeds[0]} to {seeds[-1]}")
            builder.add_claim(claim_from_rate(f"{spec.id}-{stratum}", spec, rate, domain,
                                              subject="The saved pilot"))

    print("    violations of " + str(len(seeds)) + " flights: " + ", ".join(
        f"{spec}/{stratum} {hits}" for (spec, stratum), hits in violations.items()))
    checks = [(f"determinism {level}: reruns allow paired testing", level != "D2"),
              ("no spec is violated in calm air",
               all(hits == 0 for (_, stratum), hits in violations.items()
                   if stratum == "calm"))]
    return builder.write(out), checks


def defense_campaign(entry, out, scratch):
    """The P4 defense pipeline as a reliability campaign (assurance_defense.py).

    A measurement of the sense-track-decide-respond loop, never an engagement
    claim: the built-in defender is flown over the frozen seeds and scored against
    the zone-hold and no-friendly-contact STL specs.
    """
    from assurance_defense import campaign as build_defense

    seeds = range(entry["seeds"][0], entry["seeds"][1] + 1)
    head, (zh_single, zh_among, nc_among) = build_defense(out, scratch, seeds)
    print(f"    breaches: single {zh_single['violations']}/{zh_single['n']}, "
          f"among traffic {zh_among['violations']}/{zh_among['n']}; "
          f"too close to traffic {nc_among['violations']}/{nc_among['n']}")
    checks = [("no intruder breaches the protected zone (single)",
               zh_single["violations"] == 0),
              ("no intruder breaches the protected zone (among traffic)",
               zh_among["violations"] == 0),
              ("no responder closes on a harmless traffic drone",
               nc_among["violations"] == 0)]
    return head, checks


CAMPAIGNS = {"regression": courier_campaign, "pilot": pilot_campaign,
             "defense": defense_campaign}


# --- the checks every bundle gets ------------------------------------------------

def check_campaign(bench, entry, out, scratch, check):
    changed = changed_inputs(bench, entry)
    check(f"the {len(entry['inputs'])} inputs have their frozen hashes"
          + (f" (changed: {', '.join(changed)})" if changed else ""), not changed)
    if changed:
        return
    build = CAMPAIGNS[entry["kind"]]
    bundle = out / entry["id"]
    head, own = build(entry, bundle, scratch / "first")
    data = load_bundle(bundle, head)
    print(f"    head {head}")
    print(f"    {len(data['claims'])} claims, {len(data['files'])} files, {bundle}")
    for name, passed in own:
        check(name, passed)
    check("every claim states its validity boundary and defeaters",
          data["claims"] and all(
              c["domain"]["model"] and c["domain"]["profile"]
              and c["domain"]["does_not_cover"] and c["defeaters"]
              for c in data["claims"]))
    found = verify_bundle(bundle, head)
    check(f"the bundle passes under its head ({found.problem or 'no break'})", found.ok)

    before = {n: (bundle / n).read_bytes() for n in ("report.md", "report.html")}
    for name in before:
        (bundle / name).unlink()
    write_report(bundle)
    check("the report comes out byte for byte",
          all((bundle / n).read_bytes() == b for n, b in before.items()))

    second, _ = build(entry, scratch / "again", scratch / "second")
    check("flown again: the same head", second == head)

    edited = Path(shutil.copytree(bundle, scratch / "edited"))
    line = nudge_frame(sorted(edited.glob("runs/*/frames.jsonl"))[0])
    found = verify_bundle(edited, head)
    check(f"1 mm in one frame breaks the chain, at line {line}",
          not found.ok and "frames.jsonl" in found.problem
          and f"line {line} " in found.problem)

    alone = scratch / "alone"
    alone.mkdir()
    shutil.copy(EVIDENCE, alone / "evidence.py")

    def offline(target):
        # -I -S: no user or site packages; the package is not on the path.
        return subprocess.run(
            [sys.executable, "-I", "-S", str(alone / "evidence.py"), str(target),
             "--head", head], cwd=alone, capture_output=True, text=True,
            timeout=120).returncode

    check("evidence.py alone passes the bundle and fails the edited one",
          offline(bundle) == 0 and offline(edited) == 1)


def main(argv=None):
    bench = load_bench()
    ids = [c["id"] for c in bench["campaigns"]]
    parser = argparse.ArgumentParser(description="Run assurance-bench-1.")
    parser.add_argument("--out", help="folder for the bundles (default: a new one in "
                                      "runs/assurance/)")
    parser.add_argument("--only", nargs="+", choices=ids, help="only these campaigns")
    args = parser.parse_args(argv)

    def work():
        if args.out:
            out = Path(args.out)
        else:
            base = common.ROOT / "runs" / "assurance"
            base.mkdir(parents=True, exist_ok=True)
            out = Path(tempfile.mkdtemp(prefix="bench-", dir=base))
        results = {}
        for entry in bench["campaigns"]:
            if args.only and entry["id"] not in args.only:
                continue
            print(f"\n{entry['id']}")
            failed = []

            def check(name, passed):
                if not passed:
                    failed.append(name)
                print(f"  {'ok  ' if passed else 'FAIL'} {name}")

            try:
                with tempfile.TemporaryDirectory() as folder:
                    check_campaign(bench, entry, out, Path(folder), check)
                results[entry["id"]] = "FAIL" if failed else "PASS"
            except NotWired as e:
                print(f"  {e}")
                results[entry["id"]] = "TODO"
            except Exception as e:     # one broken campaign must not hide the others
                print(f"  FAIL {type(e).__name__}: {e}")
                results[entry["id"]] = "FAIL"

        print(f"\n{bench['name']}")
        for name, result in results.items():
            print(f"  {result}  {name}")
        overall = ("FAIL" if "FAIL" in results.values() else
                   "INCOMPLETE" if "TODO" in results.values() else "PASS")
        print(f"OVERALL {overall}")
        return 0 if overall == "PASS" else 1

    return common.main(work)


if __name__ == "__main__":
    sys.exit(main())
