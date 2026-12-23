"""Writes one run to disk (docs/design.md section 9).

frames.jsonl holds nothing wall-clock: the same run gives the same bytes.
"""

import json
from datetime import datetime
from pathlib import Path

from .types import (EV_COLLISION, EV_DRONE_LOST, EV_FAULT, EV_FAULT_END, FAULT_NAMES,
                    HIT_DRONE, HIT_EDGE, HIT_GROUND, HIT_OBSTACLE, LOST_NAMES)

FORMAT_VERSION = 1
_HIT_NAMES = {HIT_EDGE: "edge", HIT_OBSTACLE: "obstacle", HIT_DRONE: "drone",
              HIT_GROUND: "ground"}       # ground: 3D models only


def _dumps(value):
    return json.dumps(value, separators=(",", ":"))


def _open(path):
    return open(path, "w", encoding="utf-8", newline="\n")


def default_run_name(scenario_name, controller_name, seed, now=None):
    now = now or datetime.now()
    return f"{now:%Y-%m-%d_%H%M%S}_{scenario_name}_{controller_name.lower()}_s{seed}"


def make_run_folder(runs_dir, name):
    """Create runs_dir/name, or name_2, name_3... if it exists."""
    runs_dir = Path(runs_dir)
    runs_dir.mkdir(parents=True, exist_ok=True)
    path = runs_dir / name
    number = 1
    while True:
        try:
            path.mkdir()
            return path
        except FileExistsError:
            number += 1
            path = runs_dir / f"{name}_{number}"


class NullRecorder:
    """Records nothing (run(..., record=False))."""

    path = None

    def write_meta(self, meta):
        pass

    def write_scenario(self, scenario):
        pass

    def write_world(self, world):
        pass

    def write_frame(self, time, truth, commands, obs=None, ranges=None, notes=None,
                    body=None):
        pass

    def write_blackbox(self, filename, entries):
        pass

    def write_blackbox_index(self, index):
        pass

    def write_explanations(self, explanations):
        pass

    def write_event(self, event):
        pass

    def write_budget_overrun(self, time, milliseconds):
        pass

    def write_controller_error(self, time, drone_id, message, traceback_text):
        pass

    def write_metrics(self, metrics):
        pass

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        return False


class Recorder:
    """The files of one run. Use as a context manager.

    battery: add each drone's battery as an 8th value of its truth row (the
    runner asks for it when a drone type in the scenario has a battery).
    dims: 3 for a 3D run, models 3 and 4 (docs/design.md). Its rows then
    carry the height and the climb rate too, and the battery comes as the 11th
    value:

        truth  [id, status, x, y, z, vx, vy, vz, heading, tilt(, battery)]
        obs    [id, flags, x, y, z, vx, vy, vz, heading, altitude]

    Rows of models 1 and 2 (dims 2) are exactly as they always were.

    A model 4 run adds what only it has, and only when write_frame() gets `body`
    (World.truth4()):

        cmd    [id, kind, a, b, c, d]     all four numbers of the command
        body   [id, qw, qx, qy, qz, wx, wy, wz, W0 .. W7]     attitude (body to
               world), body rates (rad/s), rotor speeds (rad/s, 0 = no rotor)

    Models 1 to 3 have cmd rows of [id, kind, a, b] and no "body" key.
    """

    def __init__(self, runs_dir, name, battery=False, dims=2):
        self.battery = battery
        self.dims = dims
        self.path = make_run_folder(runs_dir, name)
        self._frames = _open(self.path / "frames.jsonl")
        self._events = _open(self.path / "events.jsonl")

    def write_meta(self, meta):
        self._write_json("meta.json", {"format": FORMAT_VERSION, **meta})

    def write_scenario(self, scenario):
        """The resolved scenario: what the run was given, after any patches."""
        self._write_json("scenario.json", scenario)

    def write_world(self, world):
        """The world file the scenario points at (visual meshes, voxels), for the
        viewer: world.json. Only written for a scenario with a world.file."""
        self._write_json("world.json", world)

    def write_frame(self, time, truth, commands, obs=None, ranges=None, notes=None,
                    body=None):
        """truth: States. commands: {drone_id: Command}. obs: Obs list or None.
        ranges: {drone_id: (distance or None for a dead beam, ...)} or None.
        notes: {drone_id: {key: value}} or None. body: State4s of a model 4 world,
        else None.
        """
        if self.dims == 3:
            rows = [[s.drone_id, s.status, s.x, s.y, s.z, s.vx, s.vy, s.vz, s.heading,
                     s.tilt] for s in truth]
        else:
            rows = [[s.drone_id, s.status, s.x, s.y, s.vx, s.vy, s.heading]
                    for s in truth]
        if self.battery:
            for row, s in zip(rows, truth):
                row.append(s.battery)
        if body is None:
            cmd = [[i, c.kind, float(c.a), float(c.b)]
                   for i, c in sorted(commands.items())]
        else:
            cmd = [[i, c.kind, float(c.a), float(c.b), float(c.c), float(c.d)]
                   for i, c in sorted(commands.items())]
        frame = {"t": time, "truth": rows, "cmd": cmd}
        if body is not None:
            frame["body"] = [[b.drone_id, *b.q, *b.rates, *b.rotor_speeds] for b in body]
        if obs is not None:
            if self.dims == 3:
                frame["obs"] = [[o.drone_id, o.flags, o.x, o.y, o.z, o.vx, o.vy, o.vz,
                                 o.heading, o.altitude] for o in obs]
            else:
                frame["obs"] = [[o.drone_id, o.flags, o.x, o.y, o.vx, o.vy, o.heading]
                                for o in obs]
        if ranges is not None:
            # -1 marks a dead beam, as in the engine.
            frame["ranges"] = [[i, *(-1 if d is None else d for d in beams)]
                               for i, beams in sorted(ranges.items())]
        if notes is not None:
            frame["notes"] = dict(sorted(notes.items()))
        self._frames.write(_dumps(frame) + "\n")

    def write_event(self, event):
        line = {
            "t": event.time, "type": event.name, "drone": event.drone_id,
            "other": event.other_id, "value": event.value,
        }
        if event.type == EV_COLLISION:
            line["what"] = _HIT_NAMES.get(int(event.value), "unknown")
        elif event.type in (EV_FAULT, EV_FAULT_END):
            line["fault"] = FAULT_NAMES.get(int(event.value), "unknown")
        elif event.type == EV_DRONE_LOST:
            line["reason"] = LOST_NAMES.get(int(event.value), "unknown")
        self._write_event_line(line)

    def write_budget_overrun(self, time, milliseconds):
        """The controller step taken at this time was over its compute budget."""
        self._write_event_line({
            "t": time, "type": "budget_overrun", "drone": -1, "other": -1,
            "value": milliseconds,
        })

    def write_controller_error(self, time, drone_id, message, traceback_text):
        self._write_event_line({
            "t": time, "type": "controller_error", "drone": drone_id,
            "other": -1, "value": 0, "message": message, "traceback": traceback_text,
        })

    def write_metrics(self, metrics):
        self._write_json("metrics.json", metrics)

    def write_blackbox(self, filename, entries):
        """One drone's black box (blackbox.py), one JSON line per entry."""
        (self.path / "blackbox").mkdir(exist_ok=True)
        with _open(self.path / "blackbox" / filename) as f:
            f.writelines(_dumps(entry) + "\n" for entry in entries)

    def write_blackbox_index(self, index):
        self._write_json("blackbox/index.json", index)

    def write_explanations(self, explanations):
        self._write_json("explanations.json", explanations)

    def close(self):
        self._frames.close()
        self._events.close()

    def _write_event_line(self, line):
        self._events.write(_dumps(line) + "\n")

    def _write_json(self, filename, value):
        with _open(self.path / filename) as f:
            f.write(_dumps(value) + "\n")

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()
        return False
