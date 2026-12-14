"""Evidence bundle, claim ledger and report (docs/p5-spec.md, P5e)."""

import json
import pathlib
import shutil
import subprocess
import sys
import tempfile
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "python"))
sys.path.insert(0, str(ROOT / "examples"))

from aeroweave import (Claim, EvidenceBuilder, EvidenceError, Profile,
                       claim_from_minimised, claim_from_rate, claims_from_regression,
                       domain_of, load_bundle, load_specs, minimise, regress,
                       render_html, run, verify_bundle, violation_rate, write_diff,
                       write_fault_spans, write_report)
from couriers import BlindCourier, Courier

SCENARIO = ROOT / "scenarios" / "assurance" / "no-fly-round.json"
EVIDENCE = ROOT / "python" / "aeroweave" / "evidence.py"
SPECS = load_specs(ROOT / "specs" / "no-fly.json")
SPEC = SPECS[0]
# The dropout that sends drone 1 of BlindCourier into the zone (test_falsify.py).
DROPOUT = {"format": 1, "faults": [
    {"fault": "gps_dropout", "drone": 1, "at": 6.0, "duration": 4.8}]}


def profile():
    return Profile.from_dict({"format": 1, "name": "small",
                              "scenarios": {"round": str(SCENARIO)},
                              "faults": {"dropout": DROPOUT}, "seed": 100})


def read(path):
    return pathlib.Path(path).read_text(encoding="utf-8")


class BundleTests(unittest.TestCase):
    """One small campaign, made once."""

    @classmethod
    def setUpClass(cls):
        folder = tempfile.TemporaryDirectory()
        cls.addClassCleanup(folder.cleanup)
        cls.folder = pathlib.Path(folder.name)
        cls.profile = profile()
        cls.report = regress(cls.profile, Courier, BlindCourier, SPECS, looks=(2, 4),
                             calibration=2)
        case = cls.profile.scenario("round/dropout", 1)
        cls.a = run(case, Courier, 1, runs_dir=cls.folder, name="a")
        cls.b = run(case, BlindCourier, 1, runs_dir=cls.folder, name="b")
        cls.spans = write_fault_spans(cls.b.path)
        cls.diff = write_diff(cls.a.path, cls.b.path, SPEC)
        cls.small = minimise(case, SPEC, BlindCourier, 1, reference=Courier,
                             out=cls.folder / "minimal")
        cls.rate = violation_rate(cls.small.scenario, SPEC, BlindCourier, range(5))
        cls.bundle = cls.folder / "bundle"
        cls.head = cls.build(cls.bundle)

    @classmethod
    def build(cls, out, name="test"):
        builder = EvidenceBuilder(name)
        builder.add_sut("B", BlindCourier)
        builder.add_specs(SPECS)
        builder.add_profile(cls.profile)
        builder.add_run("case-B", cls.b.path)
        builder.add_regression("A-vs-B", cls.report)
        builder.add_repro("no-fly", cls.small)
        for claim in claims_from_regression(cls.report, SPECS, cls.profile):
            builder.add_claim(claim)
        builder.add_claim(claim_from_rate(
            "rate", SPEC, cls.rate,
            domain_of([cls.small.scenario], profile="minimal", seeds="0 to 4")))
        builder.add_claim(claim_from_minimised("exists", cls.small))
        return builder.write(out)

    def copy(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        return pathlib.Path(shutil.copytree(self.bundle, pathlib.Path(folder.name) / "b"))

    def broken(self, bundle, *words, head=None):
        found = verify_bundle(bundle, head)
        self.assertFalse(found.ok)
        for word in words:
            self.assertIn(word, found.problem)
        return found.problem

    def test_passes(self):
        found = verify_bundle(self.bundle, self.head)
        self.assertTrue(found.ok, found.problem)
        self.assertEqual(found.head, self.head)
        data = load_bundle(self.bundle)
        self.assertEqual(found.files, len(data["files"]))
        self.assertEqual(data["campaign"]["sut"]["B"]["name"], "BlindCourier")
        self.assertIn("couriers.py", data["campaign"]["sut"]["B"]["sources"])
        self.assertEqual(data["campaign"]["profiles"]["small"]["sha256"],
                         self.profile.hash)
        self.assertEqual(data["provenance"]["api_version"], 11)
        self.assertIn("evidence.py", data["provenance"]["analysis_code"]["files"])

    def test_same_campaign_same_head(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.assertEqual(self.build(pathlib.Path(folder.name) / "again"), self.head)

    def test_one_changed_byte_names_the_line(self):
        bundle = self.copy()
        path = bundle / "runs" / "case-B" / "frames.jsonl"
        data = bytearray(path.read_bytes())
        lines = bytes(data).split(b"\n")
        at = sum(len(x) + 1 for x in lines[:6]) + lines[6].index(b"[[") + 2
        data[at] ^= 1
        path.write_bytes(bytes(data))
        self.broken(bundle, "runs/case-B/frames.jsonl", "line 7 was changed")

    def test_removed_and_added_lines_and_files(self):
        bundle = self.copy()
        events = bundle / "runs" / "case-B" / "events.jsonl"
        kept = events.read_bytes().splitlines(keepends=True)
        events.write_bytes(b"".join(kept[:-1]))
        self.broken(bundle, "events.jsonl", f"{len(kept)} were recorded")
        events.write_bytes(b"".join(kept) + b"{}\n")
        self.broken(bundle, "events.jsonl")
        events.unlink()
        self.broken(bundle, "events.jsonl is missing")
        events.write_bytes(b"".join(kept))
        (bundle / "extra.txt").write_text("x", encoding="utf-8")
        self.broken(bundle, "extra.txt is not in the manifest")

    def test_manifest_edits(self):
        bundle = self.copy()
        path = bundle / "manifest.json"
        manifest = json.loads(read(path))

        def saved(change):
            changed = json.loads(json.dumps(manifest))
            change(changed)
            path.write_text(json.dumps(changed), encoding="utf-8")

        saved(lambda m: m["entries"][1]["content"].update(name="other"))
        self.broken(bundle, "the chain breaks at entry 1")
        saved(lambda m: m["entries"].pop())
        self.broken(bundle, "head")
        saved(lambda m: m["entries"].pop(3))
        self.broken(bundle, "entry 3")
        path.write_text("not json", encoding="utf-8")
        self.broken(bundle, "manifest.json cannot be read")

    def test_a_rebuilt_bundle_fails_the_pinned_head(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        other = pathlib.Path(folder.name) / "other"
        self.assertNotEqual(self.build(other, name="other"), self.head)
        self.assertTrue(verify_bundle(other).ok)      # consistent in itself
        self.broken(other, "pinned", head=self.head)

    def test_report_comes_out_again(self):
        bundle = self.copy()
        before = [(bundle / n).read_bytes() for n in ("report.md", "report.html")]
        (bundle / "report.md").unlink()
        (bundle / "report.html").write_text("edited", encoding="utf-8")
        self.broken(bundle, "report.html is not what the bundle renders")
        write_report(bundle)
        self.assertEqual([(bundle / n).read_bytes()
                          for n in ("report.md", "report.html")], before)

    def test_report_content(self):
        text = read(self.bundle / "report.md")
        for part in (self.head, "Does not cover:", "Defeaters:", "REQ-NFZ-1",
                     "Differential failures", "Minimal reproducers",
                     "no statement about any standard"):
            self.assertIn(part, text)

    def test_report_escapes_html(self):
        data = load_bundle(self.bundle)
        data["campaign"]["name"] = "<script>x</script>"
        page = render_html(data)
        self.assertNotIn("<script>", page)
        self.assertIn("&lt;script&gt;", page)

    def test_no_local_paths_or_clock_readings(self):
        private = [str(ROOT), ROOT.as_posix(), str(pathlib.Path.home()),
                   pathlib.Path.home().as_posix()]
        private += [p.replace("\\", "\\\\") for p in private]
        for path in self.bundle.rglob("*"):
            if path.is_file():
                text = read(path)
                for part in [*private, "wall_time_s", "start_time"]:
                    if path.name != "frames.jsonl":
                        self.assertNotIn(part, text, path.name)

    def test_checked_with_the_standard_library_alone(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        alone = pathlib.Path(folder.name)
        shutil.copy(EVIDENCE, alone / "evidence.py")

        def check(script, *args):
            return subprocess.run([sys.executable, "-I", "-S", str(script), *args],
                                  capture_output=True, text=True, timeout=120, cwd=alone)

        done = check(alone / "evidence.py", str(self.bundle), "--head", self.head)
        self.assertEqual((done.returncode, done.stderr), (0, ""), done.stdout)
        self.assertTrue(done.stdout.startswith("PASS"), done.stdout)
        # In its own folder, beside the package's types.py.
        done = subprocess.run([sys.executable, str(EVIDENCE), str(self.bundle)],
                              capture_output=True, text=True, timeout=120, cwd=alone)
        self.assertEqual((done.returncode, done.stderr), (0, ""), done.stdout)
        done = check(alone / "evidence.py", str(self.bundle), "--head", "0" * 64)
        self.assertEqual(done.returncode, 1)
        self.assertEqual(check(alone / "evidence.py").returncode, 2)

    def test_claims_of_a_regression(self):
        claim = claims_from_regression(self.report, SPECS, self.profile)[0]
        self.assertEqual(claim.requirement, "REQ-NFZ-1")
        self.assertEqual(claim.domain["profile_sha256"], self.profile.hash)
        self.assertEqual(claim.domain["model"], [2])
        low, high = claim.interval
        self.assertLessEqual(low, claim.value)
        self.assertLessEqual(claim.value, high)
        self.assertGreater(claim.value, 0)          # B is the worse one
        self.assertTrue(claim.domain["does_not_cover"] and claim.defeaters)
        with self.assertRaisesRegex(EvidenceError, "other specs"):
            claims_from_regression(self.report, load_specs(
                ROOT / "specs" / "regression.json"), self.profile)

    def test_viewer_files(self):
        self.assertIn({"name": "gps_dropout", "drone": 1, "start": 6.0, "end": 10.8},
                      [{**s, "start": round(s["start"], 1), "end": round(s["end"], 1)}
                       for s in self.spans])
        self.assertTrue(self.diff)
        self.assertGreater(self.diff[0]["start"], 6.0)
        written = json.loads(read(self.b.path / "diff.json"))
        self.assertEqual((written["baseline"], written["candidate"], written["spec"]),
                         ("Courier", "BlindCourier", "no-fly"))
        self.assertEqual(sorted(written["paths"]), ["0", "1", "2", "3"])
        other = run(SCENARIO, Courier, 2, runs_dir=self.folder, name="other")
        with self.assertRaisesRegex(EvidenceError, "same case"):
            write_diff(other.path, self.b.path)

    def test_builder_refuses(self):
        with self.assertRaisesRegex(EvidenceError, "at least one claim"):
            EvidenceBuilder("x").write(self.folder / "none")
        with self.assertRaisesRegex(EvidenceError, "label"):
            EvidenceBuilder("x").add_run("../out", self.b.path)
        with self.assertRaisesRegex(EvidenceError, "not empty"):
            self.build(self.bundle)


class ClaimTests(unittest.TestCase):
    def claim(self, **changes):
        fields = dict(
            id="c", requirement="R-1", spec="s", spec_sha256="0" * 64,
            statement="It failed in 1 of 10 flights.", estimator="share", value=0.1,
            interval=(0.0, 0.4), level=0.95, counts={},
            domain=domain_of([{"model": 2}], profile="p", seeds=[1]),
            defeaters=({"id": "d", "text": "t", "status": "open"},))
        return Claim(**{**fields, **changes})

    def test_complete(self):
        self.assertEqual(self.claim().domain["model"], [2])

    def test_validity_domain_and_defeaters_are_required(self):
        for domain in (None, {}, {"model": [2], "profile": "p", "does_not_cover": []}):
            with self.assertRaises(EvidenceError):
                self.claim(domain=domain)
        for defeaters in ((), ({"id": "d", "text": "t", "status": "gone"},)):
            with self.assertRaises(EvidenceError):
                self.claim(defeaters=defeaters)

    def test_no_claim_beyond_a_measurement(self):
        for statement in ("The system is certified.", "It complies with the rule.",
                          "Separation is guaranteed."):
            with self.assertRaisesRegex(EvidenceError, "more than a measurement"):
                self.claim(statement=statement)


if __name__ == "__main__":
    unittest.main()
