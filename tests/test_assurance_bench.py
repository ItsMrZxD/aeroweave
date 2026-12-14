"""assurance-bench-1 is frozen (docs/p5-spec.md, P5f). The campaigns themselves are
the release smoke test (examples/assurance_bench.py, a few minutes), not run here."""

import pathlib
import sys
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[1]
for folder in ("python", "examples", "tools"):
    sys.path.insert(0, str(ROOT / folder))

import assurance_bench
from aeroweave.experiment import file_hash

# sha256 of assurance-bench-1.json itself. If this fails, undo the change (or make
# assurance-bench-2); do not update the number.
BENCH_1 = "26157edfbd9cbf8d282b614d8684c5d43b41670101a0532333fc6921cfe29a24"


class TestAssuranceBench(unittest.TestCase):
    def test_frozen(self):
        self.assertEqual(file_hash(assurance_bench.BENCH), BENCH_1)
        bench = assurance_bench.load_bench()
        self.assertEqual(bench["name"], "assurance-bench-1")
        self.assertEqual([c["kind"] for c in bench["campaigns"]],
                         ["regression", "defense", "pilot"])
        names = [n for c in bench["campaigns"] for n in c["inputs"]]
        self.assertEqual(sorted(bench["hashes"]), sorted(set(names)))
        for name in names:
            self.assertEqual(file_hash(ROOT / name), bench["hashes"][name], name)

    def test_a_changed_input_is_named(self):
        bench = assurance_bench.load_bench()
        entry = bench["campaigns"][0]
        self.assertEqual(assurance_bench.changed_inputs(bench, entry), [])
        bench["hashes"][entry["inputs"][0]] = "0" * 64
        self.assertEqual(assurance_bench.changed_inputs(bench, entry),
                         entry["inputs"][:1])


if __name__ == "__main__":
    unittest.main()
