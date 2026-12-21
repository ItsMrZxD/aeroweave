"""Every script that can be started answers --help: at once, without flying anything
or writing a file. (Seven examples used to ignore it, and two of those rewrote a file
of the repository.)"""

import pathlib
import subprocess
import sys
import tempfile
import unittest
from concurrent.futures import ThreadPoolExecutor

ROOT = pathlib.Path(__file__).resolve().parents[1]
SCRIPTS = sorted(
    path for folder in (ROOT, ROOT / "examples", ROOT / "tools")
    for path in folder.glob("*.py")
    if 'if __name__ == "__main__":' in path.read_text(encoding="utf-8"))


def answer(script, folder, *arguments):
    """Run it in a folder that is not the repository."""
    return subprocess.run([sys.executable, str(script), *arguments], cwd=folder,
                          capture_output=True, text=True, encoding="utf-8",
                          errors="replace", timeout=120)


class TestExamplesCli(unittest.TestCase):
    def test_help(self):
        self.assertGreater(len(SCRIPTS), 30)
        with tempfile.TemporaryDirectory() as folder:
            with ThreadPoolExecutor(4) as pool:
                found = list(pool.map(lambda s: answer(s, folder, "--help"), SCRIPTS))
            self.assertEqual(list(pathlib.Path(folder).iterdir()), [])
        for script, done in zip(SCRIPTS, found):
            with self.subTest(script=script.name):
                self.assertEqual(done.returncode, 0, done.stderr[-500:])
                self.assertTrue(done.stdout.startswith("usage: "), done.stdout[:200])

    def test_bad_number(self):
        with tempfile.TemporaryDirectory() as folder:
            for name, option in (("defend.py", "--seed"), ("byo_attacker.py", "--seed"),
                                 ("defense_bench.py", "--seeds"),
                                 ("defend_the_barn.py", "--attackers")):
                with self.subTest(script=name):
                    done = answer(ROOT / "examples" / name, folder, option, "x")
                    self.assertEqual(done.returncode, 2)
                    self.assertNotIn("Traceback", done.stderr)
                    self.assertIn("invalid int value", done.stderr)


if __name__ == "__main__":
    unittest.main()
