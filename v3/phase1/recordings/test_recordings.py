"""Tests of the recording scripts on made-up files. No recording is opened, and the
exam and test folders are swapped for temporary ones before anything looks at them.

    python test_recordings.py
"""

import contextlib
import io
import random
import sys
import tempfile
import unittest
from pathlib import Path
from unittest import mock

sys.path.insert(0, str(Path(__file__).resolve().parent))  # for python -I

import common as C  # noqa: E402
import compare_nano as A  # noqa: E402
import compare_neurobem as N  # noqa: E402

ref = C.ref


def neurobem_row(t=0.0, speeds=(1100.0,) * 4, v=(0.0, 0.0, 0.0), w=(0.0, 0.0, 0.0),
                 acc=(0.0, 0.0, 9.81)):
    """A row in the file's layout; speeds in the file's order BR, FR, BL, FL."""
    row = [0.0] * 29
    row[0], row[10] = t, 1.0
    row[4:7], row[11:14], row[14:17], row[20:24] = w, acc, v, speeds
    return row


def nano_row(t=0.0, speeds=(1722.0,) * 4):
    """Level and at rest; speeds in the file's order FR, BR, BL, FL."""
    row = [0.0] * 21
    row[0], row[3], row[7], row[20] = t, 1.0, 1.0, C.G
    row[14:18] = speeds
    return row


def write_csv(path, rows):
    path.parent.mkdir(parents=True, exist_ok=True)
    lines = [",".join("c%d" % i for i in range(len(rows[0])))]
    lines += [",".join(repr(float(x)) for x in row) for row in rows]
    path.write_text("\n".join(lines) + "\n", encoding="ascii")


def quiet(function, *args, **kwargs):
    with contextlib.redirect_stdout(io.StringIO()):
        return function(*args, **kwargs)


class Reserved(unittest.TestCase):
    def test_exam_and_test_folders_are_refused_without_final(self):
        for path in (C.EXAM / "anything.csv", C.NANO_TEST / "melon.csv",
                     Path("elsewhere") / "exam" / "a.csv"):
            self.assertTrue(C.is_reserved(path), path)
            # refused before the file is even looked for
            with self.assertRaises(PermissionError):
                C.read_rows(path)
        self.assertFalse(C.is_reserved(C.NEUROBEM / "merged_2000-01-01-00-00-00_seg_1.csv"))
        self.assertFalse(C.is_reserved(C.NANO_TRAIN / "square_run1.csv"))

    def test_a_copied_exam_segment_is_refused_by_name(self):
        with tempfile.TemporaryDirectory() as d:
            listing = Path(d) / "testset.txt"
            listing.write_text("2000-01-01-00-00-00_seg_2\n")
            with mock.patch.object(C, "TESTSET", listing):
                self.assertTrue(C.is_reserved(Path(d) / "merged_2000-01-01-00-00-00_seg_2.csv"))
                self.assertFalse(C.is_reserved(Path(d) / "merged_2000-01-01-00-00-00_seg_1.csv"))

    @unittest.skipUnless(C.NEUROBEM.is_dir() and C.TESTSET.is_file(), "no recordings here")
    def test_split_keeps_flights_apart(self):
        split = C.neurobem_split()
        flights = {k: {C.flight_of(f) for f in v} for k, v in split.items()}
        self.assertFalse(flights["fit"] & flights["validation"])
        exam = {C.flight_of(n) for n in C.test_segment_names()}
        self.assertFalse((flights["fit"] | flights["validation"]) & exam)
        for f in split["fit"] + split["validation"]:
            self.assertFalse(C.is_reserved(f))


class Fitting(unittest.TestCase):
    def test_seven_numbers_give_the_reference_force(self):
        t = C.preset_type("racing_5in")
        law = C.Law4(t)
        theta = [2e-6, 5e-5, 1e-6, 3e-5, 0.004, 0.02, 0.05]
        made = law.type_with(t, theta)
        rng = random.Random(1)
        cut = 0
        for i in range(300):
            v = [rng.uniform(-20, 20) for _ in range(3)]
            if i % 3 == 0:
                v[2] = 40.0  # fast enough through the discs to cut slow rotors off
            w = [rng.uniform(-8, 8) for _ in range(3)]
            speeds = [rng.uniform(200, 2300) for _ in range(4)]
            x, y, z, n = law.rows(v, w, speeds, theta)
            cut += n
            force = ref.rotor_model(made, v, w, speeds)[0]
            for row, columns, want in zip((x, y, z), (law.X, law.Y, law.Z), force):
                got = sum(theta[c] * value for c, value in zip(columns, row))
                self.assertAlmostEqual(got, want, delta=1e-9 * (1.0 + abs(want)))
        self.assertGreater(cut, 0)

    def test_least_squares_recovers_and_stays_above_zero(self):
        rng = random.Random(2)
        for truth, want in (((3e-6, 0.4), (3e-6, 0.4)), ((3e-6, -0.4), None)):
            normal = C.Normal(2)
            for _ in range(200):
                x = (rng.uniform(1e6, 2e6), rng.uniform(-5, 5))
                normal.row((0, 1), x, truth[0] * x[0] + truth[1] * x[1])
            found = normal.solve()
            if want:
                self.assertAlmostEqual(found[0], want[0], delta=1e-12)
                self.assertAlmostEqual(found[1], want[1], delta=1e-6)
            else:
                self.assertEqual(found[1], 0.0)

    def test_errors_are_the_authors_columns(self):
        e = C.Errors()
        e.add(1.549, 1.549, 13.618)
        t = e.table()
        self.assertAlmostEqual(t["xy"], 1.549)
        self.assertAlmostEqual(t["all"], 7.964, delta=0.001)  # their "predict zero" row


class Signs(unittest.TestCase):
    """Which motor is where, told by the direction each torque must take."""

    def check(self, torque_of, motors, fast, signs):
        speeds = [motors[1]] * 4
        for i in fast:
            speeds[i] = motors[0]
        torque = torque_of(speeds)
        for axis, sign in signs.items():
            self.assertGreater(torque[axis] * sign, 0.0, (fast, axis))

    def test_neurobem_motors(self):  # file order BR, FR, BL, FL
        fitted = N.load_fitted()["neurobem"]["frozen"]
        law = C.Law4(fitted["model4_published"])

        def torque(speeds):
            return N.predict(fitted, law, neurobem_row(speeds=speeds))["model4_published"][1]

        self.check(torque, (1300, 1000), (2, 3), {0: 1})    # left pair: roll right side down
        self.check(torque, (1300, 1000), (1, 3), {1: -1})   # front pair: nose up
        self.check(torque, (1300, 1000), (0, 3), {2: 1})    # the two clockwise ones

    def test_nano_motors(self):  # file order FR, BR, BL, FL
        fitted = N.load_fitted()["nano"]["frozen"]
        law = C.Law4(fitted["model4_published"])

        def torque(speeds):
            row = A.as_neurobem(nano_row(speeds=speeds))
            return N.predict(fitted, law, row)["model4_published"][1]

        self.check(torque, (2000, 1500), (2, 3), {0: 1})
        self.check(torque, (2000, 1500), (0, 3), {1: -1})
        self.check(torque, (2000, 1500), (1, 3), {2: 1})


class FinalRun(unittest.TestCase):
    """The very commands the lead will type, on made-up exam files."""

    def main(self, module, here, **paths):
        patches = [mock.patch.object(C, "HERE", here),
                   mock.patch.object(sys, "argv", ["x", "--final"])]
        patches += [mock.patch.object(C, k, v) for k, v in paths.items()]
        for p in patches:
            p.start()
        try:
            return quiet(module.main)
        finally:
            for p in reversed(patches):
                p.stop()

    def test_neurobem_once_only(self):
        with tempfile.TemporaryDirectory() as d:
            d = Path(d)
            name = "2000-01-01-00-00-00_seg_2"
            (d / "testset.txt").write_text(name + "\n")
            write_csv(d / "exam" / ("merged_%s.csv" % name),
                      [neurobem_row(t=i * 0.0025) for i in range(50)])
            here = d / "here"
            here.mkdir()
            paths = dict(EXAM=d / "exam", TESTSET=d / "testset.txt")
            self.main(N, here, **paths)
            self.assertTrue((here / "final.lock").exists())
            self.assertIn("pass mark 13", (here / "final_neurobem.txt").read_text())
            self.assertIn("blade element", (here / "final_neurobem.txt").read_text())
            with self.assertRaisesRegex(SystemExit, "Refused"):
                self.main(N, here, **paths)

    def test_wrong_exam_folder_does_not_use_up_the_run(self):
        with tempfile.TemporaryDirectory() as d:
            d = Path(d)
            (d / "testset.txt").write_text("2000-01-01-00-00-00_seg_2\n")
            (d / "exam").mkdir()
            here = d / "here"
            here.mkdir()
            with self.assertRaisesRegex(SystemExit, "nothing run"):
                self.main(N, here, EXAM=d / "exam", TESTSET=d / "testset.txt")
            self.assertFalse((here / "final.lock").exists())

    def test_a_run_that_dies_still_counts(self):
        with tempfile.TemporaryDirectory() as d:
            lock = Path(d) / "final.lock"
            models = N.load_fitted()["neurobem"]["frozen"]
            with self.assertRaises(FileNotFoundError):
                N.final_run([Path(d) / "missing.csv"], models, d, lock=lock)
            with self.assertRaisesRegex(SystemExit, "Refused"):
                N.final_run([Path(d) / "missing.csv"], models, d, lock=lock)

    def test_nano_prediction_and_once_only(self):
        with tempfile.TemporaryDirectory() as d:
            d = Path(d)
            fitted = N.load_fitted()["nano"]["frozen"]
            t = fitted["model4_published"]
            hover = ref.hover_speed(t)
            files = []
            for i in range(3):
                files.append(d / "nano" / "test" / ("m%d.csv" % i))
                write_csv(files[-1], [nano_row(t=k * 0.01, speeds=(hover,) * 4)
                                      for k in range(53)])
            here = d / "here"
            here.mkdir()
            with mock.patch.object(C, "WORKERS", 1):
                self.main(A, here, NANO_TEST=d / "nano" / "test")
                with self.assertRaisesRegex(SystemExit, "Refused"):
                    self.main(A, here, NANO_TEST=d / "nano" / "test")
            # a hovering drone given its hover speed stays put, under its own preset
            _, horizons, starts = A.run(files[:1], fitted, final=True,
                                        runs=(("model 4 preset", "model4_published",
                                               "model4_published"),))
            self.assertEqual(starts, 3)
            for error in horizons["model 4 preset"][50]:
                self.assertLess(error, 1e-6)


if __name__ == "__main__":
    unittest.main()
