"""The table of pm::exp: for j = 0..127, 2^(j/128) rounded to a double (the head),
then what the rounding left out as a share of the head (the tail), so that
2^(j/128) = head (1 + tail). Computed with decimal at 80 digits.

Without arguments, prints the C++ lines that belong between the two "exp table"
markers in core/src/pmath.h. With --check, compares the table in that file with a fresh
computation and exits 1 if it differs.
"""
import argparse
import re
import sys
from decimal import Decimal, getcontext
from pathlib import Path

getcontext().prec = 80
SIZE = 128
BEGIN, END = "// exp table begin", "// exp table end"


def table():
    ln2 = Decimal(2).ln()
    values = []
    for j in range(SIZE):
        true = (ln2 * j / SIZE).exp()
        head = float(true)  # the nearest double
        values += [head, float((true - Decimal(head)) / Decimal(head))]
    return values


def as_hex(x):
    """A C++ hex float without the trailing zeros Python writes."""
    if x == 0.0:
        return "0x0p+0"
    return re.sub(r"\.?0+p", "p", x.hex())


def lines(values):
    words = [as_hex(v) + "," for v in values]
    result, line = [], "       "
    for word in words:
        if len(line) + 1 + len(word) > 96:
            result.append(line)
            line = "       "
        line += " " + word
    return result + [line]


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--check", metavar="pmath.h", help="compare the table in this file")
    args = parser.parse_args()
    values = table()
    if args.check is None:
        print("\n".join(lines(values)))
        return

    text = Path(args.check).read_text(encoding="utf-8")
    if BEGIN not in text or END not in text:
        sys.exit("%s has no table between '%s' and '%s'" % (args.check, BEGIN, END))
    block = text.split(BEGIN, 1)[1].split(END, 1)[0]
    found = [float.fromhex(w) for w in re.findall(r"-?0x[0-9a-fA-F.]+p[+-]?\d+", block)]
    if len(found) != len(values):
        sys.exit("%s: %d numbers in the table, expected %d" % (args.check, len(found),
                                                               len(values)))
    wrong = [i for i, (a, b) in enumerate(zip(found, values)) if a.hex() != b.hex()]
    if wrong:
        sys.exit("%s: %d numbers differ, first at entry %d" % (args.check, len(wrong), wrong[0]))
    print("%s: all %d numbers match" % (args.check, len(values)))


if __name__ == "__main__":
    main()
