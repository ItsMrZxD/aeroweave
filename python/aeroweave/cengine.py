"""Our C++ engine (build/aeroweave_core.dll, on Linux
build/libaeroweave_core.so) wrapped as an Engine, via ctypes.

Constants, struct layouts and signatures come from _capi.py, generated from
core/include/aeroweave.h. If you change the header, bump AW_API_VERSION there
and run tools/gen_capi.py.
"""

import ctypes
import json
import math
import struct
import sys
from collections import Counter
from functools import partial
from itertools import chain, repeat
from operator import add, itemgetter
from pathlib import Path

from . import _capi
from .worldfile import resolve_scenario, voxel_grid
from .engine import Engine, EngineError, World
from .types import (CMD_TURN, CMD_TURN3, CMD_VELOCITY, CMD_VELOCITY3, FAULT_CODES,
                    FAULT_NAMES, FAULT_STRENGTHS, OVERRIDE_CODES, OVERRIDE_NAMES,
                    Envelope, Event, GroundObs, Neighbour, Obs, Range, RadioOutcome,
                    State, State4)

API_VERSION = _capi.API_VERSION

AW_OK = _capi.AW_OK
AW_ERR_INVALID_ARG = _capi.AW_ERR_INVALID_ARG
AW_ERR_NOT_IMPLEMENTED = _capi.AW_ERR_NOT_IMPLEMENTED
AW_ERR_BUFFER_TOO_SMALL = _capi.AW_ERR_BUFFER_TOO_SMALL

DEFAULT_DLL = Path(__file__).resolve().parents[2] / "build" / (
    "aeroweave_core.dll" if sys.platform == "win32" else "libaeroweave_core.so")

_Command = _capi.aw_command
_Obs = _capi.aw_obs
_State = _capi.aw_state
_Event = _capi.aw_event
_Neighbour = _capi.aw_neighbour
_RadioMsg = _capi.aw_radio_msg
_Range = _capi.aw_range
_Fault = _capi.aw_fault
_GroundObs = _capi.aw_ground_obs
_RadioOutcome = _capi.aw_radio_outcome
# The 3D ones, used for model 3 and 4 worlds.
_Command3 = _capi.aw_command3
_Obs3 = _capi.aw_obs3
_State3 = _capi.aw_state3
_Neighbour3 = _capi.aw_neighbour3
_Range3 = _capi.aw_range3
_GroundObs3 = _capi.aw_ground_obs3
_Imu3 = _capi.aw_imu_reading3
_State4 = _capi.aw_state4

# CWorld.set_outcome_detail
OUTCOME_DETAIL = {
    "all": _capi.AW_OUTCOMES_ALL,
    "no_out_of_range": _capi.AW_OUTCOMES_NO_OUT_OF_RANGE,
    "off": _capi.AW_OUTCOMES_OFF,
}


def _codes(struct_type, skip=0):
    """struct-module codes for a ctypes struct, without its first `skip` fields."""
    codes, end = [], 0
    for name, kind in struct_type._fields_:
        field = getattr(struct_type, name)
        codes.append("x" * (field.offset - end))
        end = field.offset + field.size
        if skip > 0:
            codes.append(f"{field.size}x")
            skip -= 1
        elif issubclass(kind, ctypes.Structure):
            codes.append(_codes(kind))
        else:
            # By size: ctypes calls int32 "l" on Windows, struct wants "i".
            codes.append("d" if kind is ctypes.c_double else {4: "i", 8: "Q"}[field.size])
    codes.append("x" * (ctypes.sizeof(struct_type) - end))
    return "".join(codes)


# The same layouts for the struct module, which unpacks a whole array much
# faster than reading ctypes fields one by one.
_LAYOUTS = {kind: struct.Struct("<" + _codes(kind)) for kind in
            (_Obs, _State, _Event, _Neighbour, _RadioMsg, _Range, _GroundObs,
             _RadioOutcome, _Obs3, _State3, _Neighbour3, _Range3, _GroundObs3, _Imu3,
             _State4)}

# One _Neighbour in two parts: the observer id, and the fields of a Neighbour.
_OBSERVER = struct.Struct(f"<i{ctypes.sizeof(_Neighbour) - 4}x")
_SEEN = struct.Struct("<" + _codes(_Neighbour, skip=1))
# The same for _Neighbour3.
_OBSERVER3 = struct.Struct(f"<i{ctypes.sizeof(_Neighbour3) - 4}x")
_SEEN3 = struct.Struct("<" + _codes(_Neighbour3, skip=1))
# From the fields of _Neighbour3 (without the observer) to those of Neighbour.
_AS_NEIGHBOUR = itemgetter(0, 1, 2, 4, 5, 7, 3, 6)
# The command kinds as aw_step3 knows them.
_KINDS3 = {CMD_VELOCITY: CMD_VELOCITY3, CMD_TURN: CMD_TURN3}


def _obs3(row, neighbours=(), ranges=(), age=0.0, imu=None):
    """An Obs from the fields of an aw_obs3. imu: the row of its aw_imu_reading3
    (without the drone id), if its drone type has an IMU."""
    drone_id, flags, x, y, z, vx, vy, vz, heading, battery, altitude = row
    if imu is None or not imu[0] & _capi.AW_IMU_PRESENT:
        return Obs(drone_id, flags, x, y, vx, vy, heading, battery, neighbours, (), ranges,
                   age, z, vz, altitude)
    return Obs(drone_id, flags, x, y, vx, vy, heading, battery, neighbours, (), ranges,
               age, z, vz, altitude, *imu[1:], has_imu=True,
               specific_force=bool(imu[0] & _capi.AW_IMU_SPECIFIC_FORCE))


def _state3(row):
    """A State from the fields of an aw_state3."""
    drone_id, status, x, y, z, vx, vy, vz, heading, tilt, thrust, radius, battery = row
    return State(drone_id, status, x, y, vx, vy, heading, radius, battery, z, vz, tilt,
                 thrust)


def _bind(lib, signatures):
    for name, (res, args) in signatures.items():
        fn = getattr(lib, name)
        fn.restype = res
        fn.argtypes = args


def _load(path):
    path = Path(path)
    if not path.exists():
        raise EngineError(f"engine DLL not found: {path} (run build.ps1 first)")
    lib = ctypes.CDLL(str(path))
    # The version first: an older DLL lacks some of the functions bound below.
    _bind(lib, {"aw_api_version": (ctypes.c_int, [])})
    got = lib.aw_api_version()
    if got != API_VERSION:
        raise EngineError(
            f"engine API version {got}, Python expects {API_VERSION}; rebuild or update")
    _bind(lib, _capi.SIGNATURES)
    return lib


class CEngine(Engine):
    """AEROWEAVE C++ core."""

    name = "aeroweave-core"

    def __init__(self, dll_path=DEFAULT_DLL):
        self._lib = _load(dll_path)

    def version(self):
        return self._lib.aw_engine_version().decode()

    def build_info(self):
        return self._lib.aw_build_info().decode()

    def api_version(self):
        return self._lib.aw_api_version()

    def create(self, scenario, seed=0, cheat=False):
        grid = None
        if isinstance(scenario, str) and '"file"' in scenario:
            scenario = json.loads(scenario)
        if isinstance(scenario, dict):
            # A scenario that points at a world file (worldfile.py).
            scenario = resolve_scenario(scenario)
            grid = voxel_grid(scenario)
            scenario = json.dumps(scenario)
        handle = self._lib.aw_create(scenario.encode(), seed, 1 if cheat else 0)
        if not handle:
            raise EngineError(self._lib.aw_last_error(None).decode())
        world = CWorld(self._lib, handle, cheat, _has_imu(scenario))
        if grid is not None:
            try:
                world.set_voxels(*grid)
            except BaseException:
                world.close()
                raise
        return world


def _has_imu(scenario):
    """True if a scenario (text, as handed to aw_create) has a drone type with an IMU."""
    if '"imu"' not in scenario:
        return False
    types = json.loads(scenario).get("drone_types", {})
    return any(isinstance(kind, dict) and kind.get("imu") is True
               for kind in types.values())


class CWorld(World):
    """One world inside the C++ core."""

    MAX_DRONES = 4096
    MAX_EVENTS = 4096
    MAX_MESSAGES = 4096
    MAX_OUTCOMES = 16384

    has_ground_link = True
    has_radio_outcomes = True
    has_overrides = True

    def __init__(self, lib, handle, cheat, imu=False):
        self._lib = lib
        self._h = handle
        self.cheat = cheat
        self._imu = imu      # some drone type has "imu": true (3D)
        self._buffers = {}
        self._three_d = lib.aw_model_version(handle) in (3, 4)

    def _handle(self):
        if not self._h:
            raise EngineError("world is closed")
        return self._h

    def _check(self, rc):
        if rc < 0:
            raise EngineError(self._lib.aw_last_error(self._h).decode(), rc)
        return rc

    def step(self, commands):
        self._command(self._lib.aw_step3 if self._three_d else self._lib.aw_step,
                      commands)

    def step_ground(self, commands):
        self._command(self._lib.aw_step_ground3 if self._three_d
                      else self._lib.aw_step_ground, commands)

    def _command(self, fn, commands):
        h = self._handle()
        commands = dict(commands)
        if self._three_d:
            arr = (_Command3 * max(len(commands), 1))()
            for i, (drone_id, c) in enumerate(commands.items()):
                arr[i] = _Command3(drone_id, _KINDS3.get(c.kind, c.kind), c.a, c.b,
                                   getattr(c, "c", 0.0), getattr(c, "d", 0.0))
        else:
            arr = (_Command * max(len(commands), 1))()
            for i, (drone_id, c) in enumerate(commands.items()):
                arr[i] = _Command(drone_id, c.kind, c.a, c.b)
        self._check(fn(h, arr, len(commands)))

    def inject(self, kind, drone_id, duration=0.0, strength=None, beam=0):
        h = self._handle()
        code = FAULT_CODES.get(kind) if isinstance(kind, str) else kind
        if code not in FAULT_NAMES:
            raise EngineError(f"unknown fault {kind!r}", AW_ERR_INVALID_ARG)
        if strength is None:
            strength = FAULT_STRENGTHS.get(code, 0.0)
        fault = _Fault(code, drone_id, beam, 0, duration, strength)
        self._check(self._lib.aw_inject(h, ctypes.byref(fault)))

    def override(self, kind, drone_id=-1, on=True):
        h = self._handle()
        code = OVERRIDE_CODES.get(kind) if isinstance(kind, str) else kind
        if code not in OVERRIDE_NAMES:
            raise EngineError(f"unknown override {kind!r}", AW_ERR_INVALID_ARG)
        self._check(self._lib.aw_override(h, code, drone_id, 1 if on else 0))

    def _buffer(self, kind, size):
        """An array of at least this many structs, kept for the next call."""
        buf = self._buffers.get(kind)
        if buf is None or len(buf) < size:
            buf = self._buffers[kind] = (kind * size)()
        return buf

    def _rows(self, buf, n):
        """The first n structs of a buffer, as tuples of their fields."""
        layout = _LAYOUTS[buf._type_]
        return layout.iter_unpack(ctypes.string_at(buf, n * layout.size))

    def _read(self, fn, struct_type, cap):
        h = self._handle()
        buf = self._buffer(struct_type, cap)
        return self._rows(buf, self._check(fn(h, buf, len(buf))))

    def _drain(self, fn, struct_type, cap):
        """For reads that remove what they return: read until it runs dry."""
        h = self._handle()
        buf = self._buffer(struct_type, cap)
        rows = []
        while True:
            n = self._check(fn(h, buf, len(buf)))
            rows += self._rows(buf, n)
            if n < len(buf):
                return rows

    def _peek(self, fn, struct_type, cap):
        """(buffer, count) for reads that leave the data in the engine."""
        h = self._handle()
        buf = self._buffer(struct_type, cap)
        while True:
            n = fn(h, buf, len(buf))
            # Reading does not remove anything, so a full buffer means: try bigger.
            if n != AW_ERR_BUFFER_TOO_SMALL and n < len(buf):
                return buf, self._check(n)
            buf = self._buffer(struct_type, 2 * len(buf))

    def neighbours(self):
        """{observer_id: [Neighbour, ...]} from the last control step."""
        if self._three_d:
            fn, kind = self._lib.aw_neighbours3, _Neighbour3
            observer_of, fields = _OBSERVER3, _SEEN3
        else:
            fn, kind = self._lib.aw_neighbours, _Neighbour
            observer_of, fields = _OBSERVER, _SEEN
        buf, n = self._peek(fn, kind, 1024)
        # Rows come sorted by observer, so each observer's are one slice. There
        # are many rows, so everything per row is left to C code.
        data = ctypes.string_at(buf, n * fields.size)
        rows = fields.iter_unpack(data)
        if self._three_d:
            rows = map(_AS_NEIGHBOUR, rows)
        else:
            rows = map(add, rows, repeat((0.0, 0.0)))       # dz, dvz
        seen = list(map(partial(tuple.__new__, Neighbour), rows))
        counts = Counter(chain.from_iterable(observer_of.iter_unpack(data)))
        found, start = {}, 0
        for observer, count in counts.items():
            found[observer] = seen[start:start + count]
            start += count
        return found

    def ranges(self):
        """{drone_id: (distance by beam, None = dead beam)}. On model 3 the
        beams go row by row, then down, then up (see range_beams)."""
        found = {}
        # Rows come sorted by drone, then beam. -1 marks a dead beam.
        if self._three_d:
            buf, n = self._peek(self._lib.aw_ranges3, _Range3, 1024)
            for drone_id, _beam, _angle, _elevation, distance in self._rows(buf, n):
                found.setdefault(drone_id, []).append(
                    None if distance < 0 else distance)
        else:
            buf, n = self._peek(self._lib.aw_ranges, _Range, 1024)
            for drone_id, _beam, _angle, distance in self._rows(buf, n):
                found.setdefault(drone_id, []).append(
                    None if distance < 0 else distance)
        return {drone_id: tuple(beams) for drone_id, beams in found.items()}

    def range_beams(self):
        """{drone_id: (Range, ...)}: the same readings as ranges(), each with its
        angle and elevation."""
        buf, n = self._peek(self._lib.aw_ranges3, _Range3, 1024)
        found = {}
        for drone_id, beam, angle, elevation, distance in self._rows(buf, n):
            found.setdefault(drone_id, []).append(
                Range(beam, angle, None if distance < 0 else distance, elevation))
        return {drone_id: tuple(beams) for drone_id, beams in found.items()}

    def observations(self):
        """One Obs per drone, with neighbours and ranges. The runner adds messages."""
        if self._three_d:
            rows = self._read(self._lib.aw_observations3, _Obs3, self.MAX_DRONES)
        else:
            rows = self._read(self._lib.aw_observations, _Obs, self.MAX_DRONES)
        near = self.neighbours()
        ranges = self.ranges()
        if self._three_d:
            imu = {}
            if self._imu:   # one more call, only for scenarios with an IMU
                imu = {row[0]: row[1:] for row in
                       self._read(self._lib.aw_imu3, _Imu3, self.MAX_DRONES)}
            return [_obs3(row, tuple(near.get(row[0], ())), ranges.get(row[0], ()),
                          imu=imu.get(row[0]))
                    for row in rows]
        return [Obs(*row, tuple(near.get(row[0], ())), (), ranges.get(row[0], ()))
                for row in rows]

    def ground_observations(self):
        if self._three_d:
            return [GroundObs(_obs3(row[:-1], age=row[-1]), row[-1]) for row in
                    self._read(self._lib.aw_ground_observations3, _GroundObs3,
                               self.MAX_DRONES)]
        return [GroundObs(Obs(*row[:-1], age=row[-1]), row[-1]) for row in
                self._read(self._lib.aw_ground_observations, _GroundObs,
                           self.MAX_DRONES)]

    def truth(self):
        if self._three_d:
            return [_state3(row) for row in
                    self._read(self._lib.aw_truth3, _State3, self.MAX_DRONES)]
        return [State(*row) for row in
                self._read(self._lib.aw_truth, _State, self.MAX_DRONES)]

    def truth4(self):
        return [State4(row[0], row[1], row[2:6], row[6:9], row[9:17], *row[17:])
                for row in self._read(self._lib.aw_truth4, _State4, self.MAX_DRONES)]

    def rotor_model(self, drone_id, airspeed, rates, rotor_speeds):
        h = self._handle()
        three = ctypes.c_double * 3
        speeds = (ctypes.c_double * 8)(*rotor_speeds)
        force, torque = three(), three()
        self._check(self._lib.aw_rotor_model(h, drone_id, three(*airspeed), three(*rates),
                                             speeds, force, torque))
        return tuple(force), tuple(torque)

    def track_separation(self, on=True):
        self._check(self._lib.aw_track_separation(self._handle(), 1 if on else 0))

    def min_separation(self):
        h = self._handle()
        buf = self._buffer(ctypes.c_double, self.MAX_DRONES)
        n = self._check(self._lib.aw_min_separation(h, buf, len(buf)))
        return [None if math.isinf(gap) else gap for gap in buf[:n]]

    def events(self):
        return [Event(time, kind, drone, other, value)
                for time, kind, drone, other, _pad, value in
                self._drain(self._lib.aw_events, _Event, self.MAX_EVENTS)]

    def send(self, messages):
        h = self._handle()
        messages = list(messages)
        if not messages:
            return
        arr = (_RadioMsg * len(messages))()
        for i, (msg_id, from_id, to_id) in enumerate(messages):
            arr[i] = _RadioMsg(msg_id, from_id, to_id, 0)
        self._check(self._lib.aw_send(h, arr, len(messages)))

    def received(self):
        return [Envelope(msg_id, from_id, to_id)
                for msg_id, from_id, to_id, _pad in
                self._drain(self._lib.aw_received, _RadioMsg, self.MAX_MESSAGES)]

    def radio_outcomes(self):
        # Many rows with radio on, so everything per row is left to C code.
        h = self._handle()
        buf = self._buffer(_RadioOutcome, self.MAX_OUTCOMES)
        make = partial(tuple.__new__, RadioOutcome)
        found = []
        while True:
            n = self._check(self._lib.aw_radio_outcomes(h, buf, len(buf)))
            found += map(make, self._rows(buf, n))
            if n < len(buf):
                return found

    def set_outcome_detail(self, level):
        """How much of radio_outcomes() is recorded, for messages resolved from
        now on: "all" (default), "no_out_of_range" (drone-to-drone out-of-range
        ones are only counted, see out_of_range_counts) or "off". The flight is
        the same at every level. Part of the snapshot."""
        h = self._handle()
        code = OUTCOME_DETAIL.get(level) if isinstance(level, str) else None
        if code is None:
            raise EngineError(f"unknown outcome detail {level!r}", AW_ERR_INVALID_ARG)
        self._check(self._lib.aw_set_outcome_detail(h, code))

    def out_of_range_counts(self):
        """One number per drone, in truth() order: its radio messages (one per
        receiver) counted as out of range instead of listed. Cumulative."""
        h = self._handle()
        buf = self._buffer(ctypes.c_int64, self.MAX_DRONES)
        return buf[:self._check(self._lib.aw_out_of_range_counts(h, buf, len(buf)))]

    def set_voxels(self, origin, cell, shape, bits):
        """Models 3 and 4 (see World.set_voxels): the grid has to be attached before
        the first step, and is not part of the snapshot."""
        h = self._handle()
        ox, oy, oz = origin
        nx, ny, nz = shape
        bits = bytes(bits)
        self._check(self._lib.aw_set_voxels(h, ox, oy, oz, cell, nx, ny, nz, bits, len(bits)))

    def snapshot(self):
        h = self._handle()
        size = self._check(self._lib.aw_snapshot(h, None, 0))
        buf = ctypes.create_string_buffer(size)
        self._check(self._lib.aw_snapshot(h, buf, size))
        return buf.raw

    def restore(self, data):
        data = bytes(data)
        self._check(self._lib.aw_restore(self._handle(), data, len(data)))

    def model_version(self):
        """The engine model this world flies by (scenario key "model"): 1 to 4."""
        return self._check(self._lib.aw_model_version(self._handle()))

    def time(self):
        return self._lib.aw_time(self._handle())

    def done(self):
        return bool(self._check(self._lib.aw_done(self._handle())))

    def close(self):
        if self._h:
            self._lib.aw_destroy(self._h)
            self._h = None

    def __del__(self):
        self.close()
