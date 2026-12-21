"""Freeze acceptance bounds for defense-bench-1 (review 2, docs/review-2-response.md C8).

    python examples/freeze_defense_reference.py [--seeds N]

The scenario hashes guard the benchmark against *change*; they say nothing about a
behaviour getting *worse* within an unchanged scene. This runs the built-in defender
over the frozen set and writes scenarios/benchmark/defense-bench-1-reference.json:
per scene, acceptance bounds on the headline metrics -- leak_rate (max), tagged_rate
and mota_intruder (min) -- at the observed mean plus a margin. examples/defense_bench.py
then flags any run that drifts outside them. Re-run to re-freeze after an *intended*
behaviour change.
"""

import argparse
import json
import sys
import tempfile

import common  # also puts python/ on the import path

from aeroweave.defense_metrics import aggregate
from defense_bench import BENCH, FOLDER, REFERENCE, score_scene

MARGIN = 0.25


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("--seeds", type=int, default=5, metavar="N",
                   help="how many of the benchmark's seeds to fly (default 5)")
    nseeds = p.parse_args(argv).seeds
    if nseeds < 1:
        p.error("--seeds must be at least 1")
    manifest = json.loads(BENCH.read_text(encoding="utf-8"))
    seeds = manifest["seeds"][:nseeds]

    scenes = {}
    with tempfile.TemporaryDirectory() as runs:
        for entry in manifest["scenarios"]:
            summaries = aggregate(score_scene(FOLDER / entry["file"], seeds, runs))
            bounds = {}
            leak = summaries["leak_rate"]["mean"]
            if leak is not None:
                bounds["leak_rate"] = {"max": round(min(1.0, leak + MARGIN), 3)}
            for metric in ("tagged_rate", "mota_intruder"):
                mean = summaries[metric]["mean"]
                if mean is not None:
                    bounds[metric] = {"min": round(max(0.0, mean - MARGIN), 3)}
            scenes[entry["file"]] = bounds

    with open(REFERENCE, "w", encoding="utf-8", newline="\n") as f:
        json.dump({"note": "acceptance bounds for defense-bench-1 (review 2 C8); "
                           "re-run examples/freeze_defense_reference.py to refreeze",
                   "margin": MARGIN, "seeds": nseeds, "scenes": scenes}, f, indent=2)
        f.write("\n")
    print(f"wrote {REFERENCE.relative_to(common.ROOT)} for {len(scenes)} scenes (seeds={nseeds}, margin={MARGIN})")
    return 0


if __name__ == "__main__":
    sys.exit(common.main(main))
