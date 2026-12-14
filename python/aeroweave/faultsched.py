"""Fault and disturbance schedules (docs/p5-spec.md, P5b).

A FaultSchedule is a declarative, seeded, hashable form of v1's fault machinery.
It adds no engine behaviour: apply() writes it into an ordinary scenario as
"faults" (docs/m4-spec.md), "wind" and "radio_zones", and the engine does the rest.

    schedule = FaultSchedule(
        faults=[fault("gps_dropout", 0, at=[2.0, 6.0], duration=1.5),
                jam_window(at=8.0, duration=3.0, loss=0.9)],
        wind={"steady": [2.0, -1.0], "gust_strength": 1.0}, seed=7)
    result = run(schedule.apply("scenarios/one-drone-waypoint.json", seed=3),
                 MyController, seed=3)

"at" may be a window [earliest, latest]. The time is then drawn from the
schedule's own generator, keyed by the schedule seed, the run seed and the term
itself, so the same pair of seeds always gives the same faults, and removing one
term does not move the others. Pass apply() the seed that the run gets.

Two schedules with the same hash are applied in the same way; the name is not
part of the hash.
"""

import copy
import hashlib
import json
import random
from pathlib import Path

from .scenario import ScenarioError, load_scenario, validate_scenario

SCHEDULE_FORMAT = 1
APPLIED_KEY = "_fault_schedule"     # a comment key: it names what was applied
_FAULT_NUMBERS = ("duration", "strength", "chance_per_s")
_KEYS = ("format", "name", "seed", "faults", "wind", "radio_zones")


def fault(name, drone="all", *, at=None, chance_per_s=None, duration=None,
          strength=None, beam=None):
    """One fault term: the keys of a scenario "faults" entry. at: a time in s or a
    window [earliest, latest]."""
    term = {"fault": name, "drone": drone, "at": at, "chance_per_s": chance_per_s,
            "duration": duration, "strength": strength, "beam": beam}
    return {key: value for key, value in term.items() if value is not None}


def jam_window(at, duration=None, loss=1.0, drone="all"):
    """Radio jamming for a while: a "radio_loss" fault, which the engine also
    applies to the ground-station link. For jamming by place use radio_zones."""
    return fault("radio_loss", drone, at=at, duration=duration, strength=loss)


def _canonical(value):
    return json.dumps(value, sort_keys=True, separators=(",", ":"), allow_nan=False)


def _is_number(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool)


def _floats(value):
    """Every number as a float, so that 2 and 2.0 hash alike."""
    if isinstance(value, dict):
        return {key: _floats(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [_floats(item) for item in value]
    return float(value) if _is_number(value) else value


def _term(term, index):
    """A checked copy of a fault term, numbers normalised."""
    if not isinstance(term, dict):
        raise ScenarioError(f"faults[{index}] must be an object")
    term = copy.deepcopy(term)
    if ("at" in term) == ("chance_per_s" in term):
        raise ScenarioError(f'faults[{index}] needs either "at" or "chance_per_s"')
    if "fault" not in term or "drone" not in term:
        raise ScenarioError(f'faults[{index}] needs "fault" and "drone"')
    at = term.get("at")
    checked = dict(term)
    if isinstance(at, (list, tuple)):
        if not (len(at) == 2 and all(map(_is_number, at)) and 0 <= at[0] <= at[1]):
            raise ScenarioError(f"faults[{index}].at must be a time or "
                                f"[earliest, latest], got {at!r}")
        term["at"] = _floats(at)
        checked["at"] = at[0]
    validate_scenario({"faults": [checked]})
    if "at" in term and not isinstance(at, (list, tuple)):
        term["at"] = float(at)
    for key in _FAULT_NUMBERS:
        if key in term:
            term[key] = float(term[key])
    for key in ("drone", "beam"):           # ids stay whole numbers
        value = term.get(key)
        if isinstance(value, float) and value.is_integer():
            term[key] = int(value)
    return term


class FaultSchedule:
    """Immutable. Equal schedules (same hash) compare and hash as equal."""

    def __init__(self, faults=(), *, wind=None, radio_zones=(), seed=0, name=""):
        if type(seed) is not int:
            raise ScenarioError(f"a schedule's seed must be a whole number, got {seed!r}")
        terms = [_term(t, k) for k, t in enumerate(faults)]
        zones = _floats(list(radio_zones))
        wind = None if wind is None else _floats(wind)
        validate_scenario({"radio_zones": zones,
                           **({} if wind is None else {"wind": wind})})
        self.name = str(name)
        self.seed = seed
        # Kept as text, so nothing a caller holds can change the schedule.
        self._content = _canonical({"format": SCHEDULE_FORMAT, "seed": seed,
                                    "faults": terms, "wind": wind, "radio_zones": zones})

    # --- what is in it -----------------------------------------------------------

    def _get(self, key):
        return json.loads(self._content)[key]

    @property
    def faults(self):
        return self._get("faults")

    @property
    def wind(self):
        return self._get("wind")

    @property
    def radio_zones(self):
        return self._get("radio_zones")

    @property
    def hash(self):
        """sha256 of the content as canonical JSON."""
        return hashlib.sha256(self._content.encode("utf-8")).hexdigest()

    def __eq__(self, other):
        if not isinstance(other, FaultSchedule):
            return NotImplemented
        return self._content == other._content

    def __hash__(self):
        return hash(self._content)

    def __repr__(self):
        return (f"FaultSchedule({self.name!r}, {len(self.faults)} faults, "
                f"seed={self.seed}, {self.hash[:12]})")

    # --- applying it -------------------------------------------------------------

    def resolve(self, seed=0):
        """The scenario "faults" entries for one run seed, windows drawn."""
        seen = {}
        entries = []
        for term in self.faults:
            if isinstance(term.get("at"), list):
                key = _canonical(term)
                seen[key] = seen.get(key, 0) + 1        # twins draw apart
                rng = random.Random(
                    f"aeroweave/faultsched/{self.seed}/{seed}/{seen[key]}/{key}")
                term["at"] = rng.uniform(*term["at"])
            entries.append(term)
        return entries

    def apply(self, scenario, seed=0):
        """A new scenario (dict) with this schedule in it; the one given (a path or
        a dict) is not changed. Faults and radio zones are added after the
        scenario's own; the schedule's wind keys replace the scenario's."""
        result = load_scenario(scenario)
        if APPLIED_KEY in result:
            raise ScenarioError("the scenario already has a fault schedule applied")
        entries = self.resolve(seed)
        if entries:
            result["faults"] = [*result.get("faults", []), *entries]
        if self.radio_zones:
            result["radio_zones"] = [*result.get("radio_zones", []), *self.radio_zones]
        if self.wind is not None:
            result["wind"] = {**result.get("wind", {}), **self.wind}
        result[APPLIED_KEY] = {"sha256": self.hash, "seed": seed}
        validate_scenario(result)
        return result

    # --- JSON --------------------------------------------------------------------

    def to_dict(self):
        data = json.loads(self._content)
        if data["wind"] is None:
            del data["wind"]
        if self.name:
            data["name"] = self.name
        return data

    @classmethod
    def from_dict(cls, data):
        if not isinstance(data, dict):
            raise ScenarioError("a fault schedule must be an object")
        unknown = [k for k in data if k not in _KEYS]
        if unknown:
            raise ScenarioError(f"fault schedule: {unknown[0]!r} is not a known key "
                                f"(known keys: {', '.join(_KEYS)})")
        if data.get("format", SCHEDULE_FORMAT) != SCHEDULE_FORMAT:
            raise ScenarioError(f"fault schedule format {data['format']!r} is not known")
        return cls(data.get("faults", ()), wind=data.get("wind"),
                   radio_zones=data.get("radio_zones", ()), seed=data.get("seed", 0),
                   name=data.get("name", ""))

    def save(self, path):
        Path(path).write_text(json.dumps(self.to_dict(), indent=2) + "\n",
                              encoding="utf-8", newline="\n")

    @classmethod
    def load(cls, path):
        return cls.from_dict(json.loads(Path(path).read_text(encoding="utf-8-sig")))
