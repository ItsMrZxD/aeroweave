"""Model 4 gives the same bits everywhere only if nothing it can reach calls the
system's maths library (docs/model4.md section 1). The engine keeps that
in one place: core/src/maths.h picks std:: or pm:: per world. No other file may
name a function whose last bit differs between libraries."""

import pathlib
import re
import unittest

SRC = pathlib.Path(__file__).resolve().parents[1] / "core" / "src"
# pmath.h is the portable maths itself; maths.h is the one place that chooses.
ALLOWED = ("pmath.h", "maths.h")
# A call that is neither pm::'s nor a method of a Maths object: "std::sin(",
# "::sin(" or a bare "sin(".
CALL = re.compile(
    r"(?<![\w.>:])(?:std::|::)?"
    r"(?:(?:sin|cos|tan|sincos|asin|acos|atan|atan2|sinh|cosh|tanh|asinh|acosh|atanh"
    r"|exp|exp2|expm1|log|log2|log10|log1p|pow|hypot|cbrt|erf|erfc|tgamma|lgamma|fma"
    r")[fl]?)\s*\(")
COMMENTS_AND_STRINGS = re.compile(
    r'//[^\n]*|/\*.*?\*/|R"\((?:.*?)\)"|"(?:\\.|[^"\\\n])*"|\'(?:\\.|[^\'\\\n])*\'', re.S)


def library_calls(text):
    code = COMMENTS_AND_STRINGS.sub(" ", text)
    return [found.group(0) for found in CALL.finditer(code)]


class TestPortableMaths(unittest.TestCase):
    def test_only_maths_h_calls_the_library(self):
        files = sorted(SRC.glob("*.cpp")) + sorted(SRC.glob("*.h"))
        self.assertGreater(len(files), 10)
        for path in files:
            if path.name in ALLOWED:
                continue
            with self.subTest(path.name):
                self.assertEqual(library_calls(path.read_text(encoding="utf-8")), [])

    def test_the_check_finds_them(self):
        for bad in ("x = std::sin(a);", "y = ::atan2 (b, c);", "z = hypot(d, e);",
                    "f(std::exp(-k));", "double s = sinf(t);"):
            with self.subTest(bad):
                self.assertEqual(len(library_calls(bad)), 1)
        for fine in ("pm::sin(a)", "math_.sin(a)", "m.atan2(y, x)", "std::sqrt(x)",
                     "// std::sin(a)", "std::remainder(a, b)", "my_log(x)", "asinx(1)"):
            with self.subTest(fine):
                self.assertEqual(library_calls(fine), [])


if __name__ == "__main__":
    unittest.main()
