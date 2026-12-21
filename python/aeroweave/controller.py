"""Base classes for the user's algorithms (docs/design.md section 8).

info dicts passed to reset():
    per drone: scenario, seed (the run's), control_dt, drone_id,
               drone_type (dict), waypoints (list of (x, y, radius)), rng
    fleet:     scenario, seed, control_dt, drones (drone id -> per-drone dict), rng

rng is a random.Random of the controller's own, seeded from the run's seed and the
drone id (a fleet's own rng: from the seed alone), so the same run draws the same
numbers. Use it, not the global random module: the runner warns if that is used
during a step, because replays and seeds are then not reliable.

State protocol (optional): a controller that defines both get_state() and
set_state(state) is checkpointed through them for counterfactual replays, instead
of being deep-copied (counterfactual.py).

    get_state()      returns any deep-copyable value that holds everything the
                     controller changes after reset() and that its commands depend
                     on, including rng.getstate() if it draws from an rng
    set_state(state) puts the controller back exactly as it was at that
                     get_state(). It is called on the same object, possibly many
                     times, and gets its own copy of the state

After set_state(), the same observations must give the same commands again.
"""

import math
from abc import ABC, abstractmethod

MAX_NOTES = 32              # keys per drone per step
MAX_NOTE_NUMBERS = 16       # length of a list value


def _number(value):
    if type(value) is float and math.isfinite(value):     # nearly always
        return value
    if isinstance(value, int) and not isinstance(value, bool):
        return int(value)
    if isinstance(value, float) and math.isfinite(value):
        return float(value)
    raise ValueError(f"not a finite number: {value!r}")


def _add_note(notes, key, value):
    """Check one note and put a plain copy of it into notes."""
    if not isinstance(key, str):
        raise ValueError(f"a note key must be text, got {key!r}")
    if key not in notes and len(notes) >= MAX_NOTES:
        raise ValueError(f"more than {MAX_NOTES} notes for one drone in one step")
    if value is None or isinstance(value, (bool, str)):
        notes[key] = value
    elif isinstance(value, (list, tuple)):
        if len(value) > MAX_NOTE_NUMBERS:
            raise ValueError(f"note {key!r}: {len(value)} numbers, "
                             f"limit {MAX_NOTE_NUMBERS}")
        notes[key] = [_number(v) for v in value]
    else:
        notes[key] = _number(value)


class DroneController(ABC):
    """One copy per drone.

    step() is only called while the drone is flying. Once it has crashed, landed
    (empty battery) or failed, on_lost() is called once and step() no more.

    Optional: get_state() and set_state(state), both or neither. get_state() must
    return a deep-copyable value holding all that the commands depend on and that
    changes after reset() (rng.getstate() too, if used); set_state() puts this
    same object back to it. See the module docstring.
    """

    _aw_notes = None

    def note(self, key, value):
        """Remember something about this step, for the recording and the black box.

        value: None, a bool, text, a finite number, or a list of up to 16 numbers.
        At most 32 keys per step.
        """
        if self._aw_notes is None:
            self._aw_notes = {}
        _add_note(self._aw_notes, key, value)

    def _take_notes(self):
        """This step's notes (or None), forgetting them."""
        notes, self._aw_notes = self._aw_notes, None
        return notes

    def reset(self, drone_id, info):
        """Called once before the first step."""

    @abstractmethod
    def step(self, obs):
        """Take this drone's Obs, return a Command."""

    def on_lost(self, cause, t):
        """Called once, after the step in which this drone went out of play.

        cause: "crash", "battery" or "failure". t: when it happened, s. Notes made
        here go with the next step of the run, if there is one.
        """

    def get_state(self):
        """Optional, with set_state(): all that changes, as a deep-copyable value."""
        raise NotImplementedError

    def set_state(self, state):
        """Optional, with get_state(): go back to a state that get_state() gave."""
        raise NotImplementedError


class FleetController(ABC):
    """One for the whole fleet.

    step() gets every drone's Obs, also of drones that have crashed, landed or
    failed: those are marked by Obs.flags == 0 and the engine ignores what is
    commanded to them. (Over a ground link an Obs is the newest one received, so
    the mark arrives late or never.)

    Optional: get_state() and set_state(state), both or neither. get_state() must
    return a deep-copyable value holding all that the commands depend on and that
    changes after reset() (rng.getstate() too, if used); set_state() puts this
    same object back to it. See the module docstring.
    """

    _aw_notes = None

    def note(self, drone_id, key, value):
        """Like DroneController.note, about one drone."""
        if type(drone_id) is not int:
            raise ValueError(f"a note's drone id must be a whole number, got {drone_id!r}")
        if self._aw_notes is None:
            self._aw_notes = {}
        notes = self._aw_notes.get(drone_id, {})
        _add_note(notes, key, value)
        self._aw_notes[drone_id] = notes

    def _take_notes(self):
        """This step's notes by drone id (or None), forgetting them."""
        notes, self._aw_notes = self._aw_notes, None
        return notes

    def reset(self, info):
        """Called once before the first step."""

    @abstractmethod
    def step(self, fleet_obs):
        """Take {drone_id: Obs}, return {drone_id: Command}.

        Drones left out keep their last command.
        """

    def get_state(self):
        """Optional, with set_state(): all that changes, as a deep-copyable value."""
        raise NotImplementedError

    def set_state(self, state):
        """Optional, with get_state(): go back to a state that get_state() gave."""
        raise NotImplementedError
