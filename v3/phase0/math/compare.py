"""Test 1 of Phase 0 (docs/how-it-was-checked.md): compare result files of run.py.

The first file is the reference. Exit 1 if the portable part of any other file
differs from it. The standard part (the control) is reported, not judged.
"""
import argparse
import json
import sys
from pathlib import Path


def differences(a, b):
    """Names of the functions, and of the flights with their kinds, that differ.
    Something present on one side only differs."""
    functions = sorted(name for name in set(a["functions"]) | set(b["functions"])
                       if a["functions"].get(name) != b["functions"].get(name))
    flights = {}
    for name in sorted(set(a["flights"]) | set(b["flights"])):
        first, second = a["flights"].get(name, {}), b["flights"].get(name, {})
        kinds = [k for k in sorted(set(first) | set(second)) if first.get(k) != second.get(k)]
        if kinds:
            flights[name] = kinds
    return functions, flights


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("files", nargs="+", metavar="result.json",
                        help="two or more files written by run.py")
    args = parser.parse_args()
    if len(args.files) < 2:
        parser.error("give two or more files")
    results = [json.loads(Path(f).read_text(encoding="utf-8")) for f in args.files]

    base = results[0]
    for r in results:
        print("%-16s %-18s %s" % (r["label"], r["machine"], r["compiler"]))
    total = len(base["portable"]["flights"])
    print("\n%-16s %-9s %18s %18s" % ("against " + base["label"], "engine",
                                      "functions differ", "flights differ"))
    details = []
    failed = False
    for other in results[1:]:
        for part in ("portable", "standard"):
            functions, flights = differences(base[part], other[part])
            print("%-16s %-9s %13d of %d %13d of %d" % (
                other["label"], part, len(functions), len(base[part]["functions"]),
                len(flights), total))
            if part == "portable" and (functions or flights):
                failed = True
            if functions:
                details.append("%s, %s functions: %s" % (other["label"], part,
                                                         ", ".join(functions)))
            details += ["%s, %s %s: %s" % (other["label"], part, name, ", ".join(kinds))
                        for name, kinds in flights.items()]
    if details:
        print("\n" + "\n".join(details))
    print("\nportable parts " + ("DIFFER" if failed else "are equal"))
    sys.exit(1 if failed else 0)


if __name__ == "__main__":
    main()
