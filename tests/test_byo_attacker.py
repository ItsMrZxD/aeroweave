"""Bring your own intruder controller (docs/byo-attacker-spec.md)."""

import json
import os
import pathlib
import sys
import tempfile
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "python"))

from aeroweave import (Command, DroneController, PolicyController, ScenarioError,
                       StraightApproach, TeamDefender, TeamRunner, attacker_factories,
                       load_scenario, run, scenario_hash, validate_scenario)
from aeroweave.defense_metrics import defense_metrics
from aeroweave import teams
from aeroweave.teams import _for_defender

SINGLE = str(ROOT / "scenarios" / "defense" / "single.json")
PILOT = str(ROOT / "scenarios" / "3d" / "pilot-course.json")
FILES = ("frames.jsonl", "events.jsonl", "detections.jsonl")


class Hover(DroneController):
    """A test double: it stays where it is and remembers what it was given."""

    def __init__(self, **args):
        self.args = args

    def step(self, obs):
        return Command.velocity(0.0, 0.0)


class Other(Hover):
    pass


def make_hover(**args):
    return Hover(made_by="function", **args)


class NotAController:
    pass


INSTANCE = Hover()


def named(name):
    """This module's `name`, as a "code" string (however the tests were started)."""
    return {"code": f"{__name__}.{name}"}


def single(attackers):
    scenario = load_scenario(SINGLE)
    scenario["attackers"] = attackers
    return scenario


class TestSchema(unittest.TestCase):

    def good(self, block):
        validate_scenario(single(block))

    def bad(self, block, message):
        scenario = load_scenario(SINGLE)
        scenario["attackers"] = block
        with self.assertRaisesRegex(ScenarioError, message):
            validate_scenario(scenario)

    def test_good_blocks(self):
        self.good({})
        self.good({"intruder": {"code": "a.B"}})
        self.good({"intruder": {"code": "a.B", "args": {"x": 1}},
                   "1": {"policy": "p.json"}})
        self.good({1: {"policy": "p.json"}, "note": "why",
                   "intruder": {"code": "a.B", "_why": 1}})

    def test_bad_shapes(self):
        self.bad([], "attackers must be an object")
        self.bad({"intruder": "a.B"}, "attackers.intruder must be an object")
        self.bad({"intruder": {"code": "a.B", "policy": "p.json"}}, "exactly one")
        self.bad({"intruder": {}}, "exactly one")
        self.bad({"intruder": {"args": {}}}, "exactly one")
        self.bad({"intruder": {"code": ""}}, "code must be text that is not empty")
        self.bad({"intruder": {"policy": ""}}, "policy must be text that is not empty")
        self.bad({"intruder": {"code": 3}}, "code must be text")
        self.bad({"intruder": {"code": "a.B", "args": [1]}}, "args must be an object")
        self.bad({"intruder": {"policy": "p.json", "args": {}}}, "does not go with")
        self.bad({"intruder": {"code": "a.B", "arg": {}}}, "not a known key")

    def test_bad_keys(self):
        for key in ("", "defender", "-1", "1.5", "01", -1, 1.5, True):
            with self.subTest(key=key):
                self.bad({key: {"code": "a.B"}}, "not a known key")
        self.bad({1: {"code": "a.B"}, "1": {"code": "a.B"}}, "already named")

    def test_validation_imports_nothing(self):
        self.good({"intruder": {"code": "no_such_module_byo.Thing"}})
        self.assertNotIn("no_such_module_byo", sys.modules)

    def test_number_keys_of_a_dict_can_be_hashed(self):
        scenario = load_scenario(single({1: {"code": "a.B"}, "intruder": {"code": "a.B"}}))
        self.assertEqual(sorted(scenario["attackers"]), ["1", "intruder"])
        scenario_hash(scenario)


class TestResolver(unittest.TestCase):

    def setUp(self):
        self._dir = tempfile.TemporaryDirectory()
        self.tmp = pathlib.Path(self._dir.name)
        self.addCleanup(self._dir.cleanup)

    def module(self, name, folder=None):
        """A module on disk that defines a controller class, Made."""
        path = (folder or self.tmp) / f"{name}.py"
        path.write_text("from aeroweave import DroneController\n"
                        "class Made(DroneController):\n"
                        "    def step(self, obs):\n"
                        "        return None\n", encoding="utf-8")
        self.addCleanup(sys.modules.pop, name, None)
        return path

    def test_no_block(self):
        self.assertEqual(attacker_factories(load_scenario(SINGLE)), {})

    def test_code_needs_opt_in(self):
        scenario = single({"intruder": named("Hover")})
        with self.assertRaisesRegex(ScenarioError, "allow_code=True"):
            attacker_factories(scenario)
        with self.assertRaisesRegex(ScenarioError, "allow_code=True"):
            attacker_factories(scenario, allow_code="yes")      # only True will do
        made = attacker_factories(scenario, allow_code=True)
        self.assertEqual(list(made), ["intruder"])
        self.assertIsInstance(made["intruder"](), Hover)
        self.assertIsNot(made["intruder"](), made["intruder"]())

    def test_args_reach_the_factory(self):
        args = {"speed": 3.5, "points": [1, 2]}
        for name, extra in (("Hover", {}), ("make_hover", {"made_by": "function"})):
            with self.subTest(name):
                made = attacker_factories(
                    single({"1": {**named(name), "args": args}}), allow_code=True)
                first = made[1]()
                self.assertEqual(first.args, {**args, **extra})
                first.args["points"].append(3)          # each drone gets its own copy
                self.assertEqual(made[1]().args["points"], [1, 2])

    def test_code_that_will_not_do(self):
        for code, message in ((named("NotAController")["code"], "neither"),
                              (named("INSTANCE")["code"], "neither"),
                              (named("missing")["code"], "cannot import"),
                              ("no_such_module_byo.Thing", "cannot import"),
                              ("Hover", "not a dotted"),
                              ("..secret.Thing", "not a dotted"),
                              ("../secret.Thing", "not a dotted"),
                              ("C:\\secret.Thing", "not a dotted")):
            with self.subTest(code):
                with self.assertRaisesRegex(ScenarioError, message):
                    attacker_factories(single({"intruder": {"code": code}}),
                                       allow_code=True)

    def test_code_root(self):
        self.module("byo_from_root")
        before = list(sys.path)
        made = attacker_factories(single({"intruder": {"code": "byo_from_root.Made"}}),
                                  allow_code=True, code_root=self.tmp)
        self.assertEqual(type(made["intruder"]()).__name__, "Made")
        self.assertEqual(sys.path, before)

    def test_code_root_does_not_take_a_module_from_elsewhere(self):
        (self.tmp / "json.py").write_text("Made = None\n", encoding="utf-8")
        with self.assertRaisesRegex(ScenarioError, "another module"):
            attacker_factories(single({"intruder": {"code": "json.JSONDecoder"}}),
                               allow_code=True, code_root=self.tmp)

    def test_drone_must_be_an_intruder(self):
        for key in ("0", "9"):
            with self.subTest(key):
                with self.assertRaisesRegex(ScenarioError, "no intruder drone"):
                    attacker_factories(single({key: named("Hover")}), allow_code=True)

    def test_policy(self):
        scenario = load_scenario(PILOT)
        scenario["drones"][0]["team"] = "intruder"
        scenario["attackers"] = {"intruder": {"policy": "models/pilot-course.json"}}
        factory = attacker_factories(scenario, policy_root=ROOT)["intruder"]
        self.assertIsInstance(factory(), PolicyController)
        self.assertEqual(run(scenario, factory, record=False).verdict, "pass")

    def test_policy_stays_inside_its_root(self):
        root = self.tmp / "root"
        root.mkdir()
        outside = self.tmp / "outside.json"
        outside.write_text("{}", encoding="utf-8")
        paths = ["../outside.json", "a/../../outside.json", str(outside)]
        if os.name == "nt":          # a UNC path is absolute (and escapes root) only on Windows
            paths.append("\\\\no-such-host\\share\\p.json")
        for path in paths:
            with self.subTest(path):
                with self.assertRaisesRegex(ScenarioError, "leaves the folder"):
                    attacker_factories(single({"intruder": {"policy": path}}),
                                       policy_root=root)

    def test_policy_that_will_not_load(self):
        (self.tmp / "bad.json").write_text('{"kind": "other"}', encoding="utf-8")
        for path in ("bad.json", "missing.json"):
            with self.subTest(path):
                with self.assertRaisesRegex(ScenarioError, "cannot load"):
                    attacker_factories(single({"intruder": {"policy": path}}),
                                       policy_root=self.tmp)

    def test_a_scenario_path(self):
        path = self.tmp / "scenario.json"
        path.write_text(json.dumps(single({"intruder": named("Hover")})),
                        encoding="utf-8")
        self.assertIn("intruder", attacker_factories(path, allow_code=True))


class TestTeamRunner(unittest.TestCase):

    def setUp(self):
        self._dir = tempfile.TemporaryDirectory()
        self.tmp = pathlib.Path(self._dir.name)
        self.addCleanup(self._dir.cleanup)

    def used(self, controllers, block, **options):
        """The class that flew the intruder."""
        flew = []

        class Probe:
            name = "probe"

            def before_step(self, t, world_view):
                if not flew:
                    driver = drivers[0]
                    flew.append(type(driver.controllers[1]).__name__)

        drivers = []
        original = teams._TeamDriver

        class Spy(original):
            def __init__(self, *args):
                super().__init__(*args)
                drivers.append(self)

        teams._TeamDriver = Spy
        try:
            scenario = single(block)
            scenario["time_limit"] = 0.1
            TeamRunner({"defender": StraightApproach, **controllers}).run(
                scenario, hooks=[Probe()], record=False, **options)
        finally:
            teams._TeamDriver = original
        return flew[0]

    def test_precedence(self):
        both = {"intruder": named("Hover"), "1": named("Other")}
        allow = {"attackers": "allow"}
        self.assertEqual(self.used({}, {"intruder": named("Hover")}, **allow), "Hover")
        self.assertEqual(self.used({}, both, **allow), "Other")     # id before role
        # The caller's controller beats the block's entry of the same key ...
        self.assertEqual(self.used({"intruder": StraightApproach},
                                   {"intruder": named("Hover")}, **allow),
                         "StraightApproach")
        self.assertEqual(self.used({1: StraightApproach}, both, **allow),
                         "StraightApproach")
        # ... and, as everywhere, a drone id beats a role, wherever it comes from.
        self.assertEqual(self.used({"intruder": StraightApproach},
                                   {"1": named("Other")}, **allow), "Other")

    def test_replaced_entries_need_no_opt_in(self):
        self.assertEqual(self.used({"intruder": StraightApproach},
                                   {"intruder": named("Hover")}), "StraightApproach")

    def test_default_does_not_import_code(self):
        (self.tmp / "byo_never.py").write_text("raise SystemExit('imported')\n",
                                               encoding="utf-8")
        sys.path.insert(0, str(self.tmp))
        self.addCleanup(sys.path.remove, str(self.tmp))
        scenario = single({"intruder": {"code": "byo_never.Thing"}})
        runner = TeamRunner({"defender": StraightApproach})
        with self.assertRaisesRegex(ScenarioError, 'attackers="allow"'):
            runner.run(scenario, record=False)
        with self.assertRaisesRegex(ValueError, "no controller for drone 1"):
            runner.run(scenario, record=False, attackers=False)
        self.assertNotIn("byo_never", sys.modules)

    def test_bad_option(self):
        for value in (True, "yes", None, 0):
            with self.subTest(value=value):
                with self.assertRaisesRegex(ValueError, "policy-only"):
                    TeamRunner({}).run(SINGLE, attackers=value)

    def test_defender_is_not_told(self):
        info = {"scenario": single({"intruder": named("Hover")})}
        told = _for_defender(info, {0: "defender", 1: "intruder"})["scenario"]
        self.assertNotIn("attackers", told)
        self.assertIn("attackers", info["scenario"])

    def test_end_to_end_is_scored_and_byte_identical(self):
        scenario = single({"intruder": {"code": "aeroweave.intruders.StraightApproach",
                                        "args": {"speed": 5.0}}})

        def once(scenario, controllers, folder, **options):
            defender = TeamDefender()
            r = TeamRunner({"defender": defender.factory, **controllers}).run(
                scenario, seed=3, hooks=[defender], runs_dir=folder, **options)
            return ({name: (r.run.path / name).read_bytes() for name in FILES},
                    defense_metrics(r.run.path))

        first, scores = once(scenario, {}, self.tmp / "a", attackers="allow")
        again, _ = once(scenario, {}, self.tmp / "b", attackers="allow")
        self.assertEqual(first, again)
        self.assertEqual(scores["intruders"], 1)
        self.assertEqual(scores["tagged_rate"], 1.0)
        self.assertEqual(scores["leak_rate"], 0.0)
        # The block flies exactly as the same class given in Python does.
        python, _ = once(SINGLE, {"intruder": lambda: StraightApproach(speed=5.0)},
                         self.tmp / "c")
        self.assertEqual(first, python)

    def test_end_to_end_policy(self):
        scenario = load_scenario(PILOT)
        scenario["drones"][0]["team"] = "intruder"
        scenario["drone_types"]["quad"]["battery"] = {"hover_drain": 0.005}
        scenario["zones"] = [{"id": "z", "shape": "disc", "x": 45, "y": 20, "r": 4}]
        scenario["attackers"] = {"intruder": {"policy": "models/pilot-course.json"}}
        path = self.tmp / "s.json"
        path.write_text(json.dumps(scenario), encoding="utf-8")
        here = os.getcwd()
        os.chdir(ROOT)                  # policy paths start in the working folder
        try:
            results = [TeamRunner({}).run(str(path), seed=1, runs_dir=self.tmp / name)
                       for name in "ab"]
        finally:
            os.chdir(here)
        self.assertEqual(results[0].got_through, (0,))
        self.assertEqual((results[0].run.path / "frames.jsonl").read_bytes(),
                         (results[1].run.path / "frames.jsonl").read_bytes())


if __name__ == "__main__":
    unittest.main()
