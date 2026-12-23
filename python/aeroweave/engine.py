"""Engine interface (docs/design.md section 2).

The runner only ever talks to these two classes. Any simulator wrapped in them
works: our C++ core (see cengine.py), a toy Python engine, MuJoCo later.
"""

from abc import ABC, abstractmethod


class EngineError(RuntimeError):
    """Raised when an engine refuses a call. Carries the engine's error code."""

    def __init__(self, message, code=None):
        super().__init__(message)
        self.code = code


class World(ABC):
    """One running simulation. Use as a context manager so it is always freed."""

    @abstractmethod
    def step(self, commands):
        """Apply commands ({drone_id: Command}) and advance one control step."""

    @abstractmethod
    def observations(self):
        """Noisy sensor readings, a list of Obs, one per drone."""

    @abstractmethod
    def truth(self):
        """Exact state, a list of State, one per drone. For recorder, metrics, cheat mode."""

    @abstractmethod
    def events(self):
        """List of Event since the last call."""

    @abstractmethod
    def time(self):
        """Simulation time in seconds."""

    @abstractmethod
    def done(self):
        """True once an end condition is hit."""

    @abstractmethod
    def close(self):
        """Free the world. Safe to call twice."""

    # Optional abilities. An engine without them keeps these defaults.

    #: True if step_ground() and ground_observations() model a ground-station link.
    has_ground_link = False

    def ranges(self):
        """{drone_id: (distance, ...)} from the last control step, None = dead beam."""
        return {}

    def truth4(self):
        """Model 4's attitude, rates and rotor speeds: a list of State4."""
        raise EngineError("this engine has no model 4")

    def rotor_model(self, drone_id, airspeed, rates, rotor_speeds):
        """Model 4 only: (force, torque) on a drone for a given airspeed (body axes,
        m/s), body rates (rad/s) and rotor speeds (rad/s). The world is not changed."""
        raise EngineError("this engine has no model 4")

    def track_separation(self, on=True):
        """Measure min_separation() from now on, or stop. Off in a new world (it
        costs time); flights are the same either way."""
        raise EngineError("this engine does not measure it")

    def min_separation(self):
        """Per drone, in truth() order: the smallest gap (m) to another drone over
        the physics ticks of the last step, None if there was no other. An error
        unless track_separation() is on."""
        raise EngineError("this engine does not measure it")

    def inject(self, kind, drone_id, duration=0.0, strength=None, beam=0):
        """Start a fault (code or name) at the start of the next step.

        duration <= 0: until the end of the run. strength None: the fault's default.
        """
        raise EngineError("this engine has no faults")

    def step_ground(self, commands):
        """Like step, but the commands travel over the ground-station link."""
        raise EngineError("this engine has no ground link")

    def ground_observations(self):
        """What the ground station has: a list of GroundObs, one per drone."""
        raise EngineError("this engine has no ground link")

    def send(self, messages):
        """Queue radio envelopes [(msg_id, from_id, to_id)]; they leave on the next step."""
        raise EngineError("this engine has no radio")

    def received(self):
        """Envelopes delivered since the last call; to_id is the drone that got it."""
        return []

    #: True if radio_outcomes() reports what became of every message.
    has_radio_outcomes = False

    def radio_outcomes(self):
        """RadioOutcomes finalised since the last call, in the order finalised."""
        return []

    def set_outcome_detail(self, level):
        """Record less in radio_outcomes(): "all", "no_out_of_range" or "off"."""
        raise EngineError("this engine cannot change outcome detail")

    def out_of_range_counts(self):
        """Per drone, in truth() order: radio messages counted as out of range
        instead of listed in radio_outcomes(). Cumulative; [] if never counted."""
        return []

    #: True if override() works, as well as snapshot() and restore().
    has_overrides = False

    def override(self, kind, drone_id=-1, on=True):
        """Switch an override (name or code, see OVERRIDE_CODES) on or off for one
        drone, or every drone (-1), from the next step."""
        raise EngineError("this engine has no overrides")

    def set_voxels(self, origin, cell, shape, bits):
        """Model 3 only: give the world a voxel occupancy grid (see pack_voxels),
        before the first step. origin (x, y, z) and cell are in metres; shape is
        (nx, ny, nz). Cell (i, j, k) covers origin + (i, j, k) * cell and one cell
        more. The world then collides with and ranges against the solid cells as
        well as its obstacles."""
        raise EngineError("this engine has no voxels")

    def snapshot(self):
        """The whole changing state, as bytes."""
        raise EngineError("this engine cannot snapshot")

    def restore(self, data):
        """Go back to a snapshot() of a world made from the same scenario."""
        raise EngineError("this engine cannot restore")

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()
        return False


class Engine(ABC):
    """A simulator that can create worlds."""

    name = "engine"

    @abstractmethod
    def version(self):
        """Engine version string, recorded in every run."""

    def api_version(self):
        """Engine API version, or None if it has none."""
        return None

    def build_info(self):
        """How the engine was built, or None."""
        return None

    @abstractmethod
    def create(self, scenario, seed=0, cheat=False):
        """New World. scenario is JSON text or a dict."""


def pack_voxels(shape, solid):
    """The packed bits of a voxel grid for World.set_voxels: `solid` is an
    iterable of the (ix, iy, iz) cells that are solid. Bit n = (ix * ny + iy) * nz +
    iz is bit n % 8 of byte n // 8, least significant bit first."""
    nx, ny, nz = shape
    bits = bytearray((nx * ny * nz + 7) // 8)
    for ix, iy, iz in solid:
        if not (0 <= ix < nx and 0 <= iy < ny and 0 <= iz < nz):
            raise EngineError(f"voxel {(ix, iy, iz)} is outside the grid {shape}")
        n = (ix * ny + iy) * nz + iz
        bits[n >> 3] |= 1 << (n & 7)
    return bytes(bits)
