"""Export a recorded run folder to MCAP (https://mcap.dev/spec), to open in Foxglove.

    python -m aeroweave.mcap <run folder> [-o file]      (console: aeroweave-mcap)

The file is chunked and indexed, uncompressed, with a summary section and CRCs.
Messages are JSON, described by JSON Schemas. Log and publish time are the
simulation time in nanoseconds. Topics:

    /scene            foxglove.SceneUpdate   drones, obstacles, waypoints (3D panel)
    /drones           foxglove.PosesInFrame  every drone's pose, in id order
    /events           foxglove.Log           events.jsonl
    /aeroweave/frame  aeroweave.Frame        the frames.jsonl line, as recorded

Only frames.jsonl is needed. Whatever else an old run folder lacks is left out.
"""

import argparse
import heapq
import json
import math
import os
import struct
import sys
import zlib
from pathlib import Path

_VERSION = "0.1.0"                  # the version in pyproject.toml
CHUNK_SIZE = 1 << 20                # a chunk is closed once it holds this much
FRAME_ID = "world"

_MAGIC = b"\x89MCAP0\r\n"
_HEADER, _FOOTER, _SCHEMA, _CHANNEL, _MESSAGE = 0x01, 0x02, 0x03, 0x04, 0x05
_CHUNK, _MESSAGE_INDEX, _CHUNK_INDEX = 0x06, 0x07, 0x08
_STATISTICS, _SUMMARY_OFFSET, _DATA_END = 0x0B, 0x0E, 0x0F


# --- Schemas -------------------------------------------------------------------
# Foxglove's JSON schemas (github.com/foxglove/foxglove-sdk, schemas/jsonschema),
# without descriptions and with only the fields used. The primitive lists the
# exporter always leaves empty stay as bare object arrays: readers expect them.
# Foxglove's parser needs a "type" on every property and array item, and rejects
# arrays of arrays.

def _obj(**properties):
    return {"type": "object", "properties": properties, "required": list(properties)}


def _array(items):
    return {"type": "array", "items": items}


def _enum(*names):
    return {"type": "integer",
            "oneOf": [{"title": name, "const": i} for i, name in enumerate(names)]}


_NUMBER = {"type": "number"}
_STRING = {"type": "string"}
_TIME = {"type": "object", "title": "time", "properties": {
    "sec": {"type": "integer", "minimum": 0},
    "nsec": {"type": "integer", "minimum": 0, "maximum": 999999999}}}
_VECTOR = _obj(x=_NUMBER, y=_NUMBER, z=_NUMBER)
_POSE = _obj(position=_VECTOR,
             orientation=_obj(x=_NUMBER, y=_NUMBER, z=_NUMBER, w=_NUMBER))
_COLOR = _obj(r=_NUMBER, g=_NUMBER, b=_NUMBER, a=_NUMBER)
_SOLID = _obj(pose=_POSE, size=_VECTOR, color=_COLOR)       # cube and sphere
_CYLINDER = _obj(pose=_POSE, size=_VECTOR, bottom_scale=_NUMBER, top_scale=_NUMBER,
                 color=_COLOR)
_LINE = _obj(type=_enum("LINE_STRIP", "LINE_LOOP", "LINE_LIST"), pose=_POSE,
             thickness=_NUMBER, scale_invariant={"type": "boolean"},
             points=_array(_VECTOR), color=_COLOR, colors=_array(_COLOR),
             indices=_array({"type": "integer", "minimum": 0}))
_UNUSED = _array({"type": "object"})
_ENTITY = _obj(
    timestamp=_TIME, frame_id=_STRING, id=_STRING,
    lifetime={**_TIME, "title": "duration"}, frame_locked={"type": "boolean"},
    metadata=_array(_obj(key=_STRING, value=_STRING)),
    arrows=_UNUSED, cubes=_array(_SOLID), spheres=_array(_SOLID),
    cylinders=_array(_CYLINDER), lines=_array(_LINE), triangles=_UNUSED,
    texts=_UNUSED, models=_UNUSED)
_DELETION = _obj(timestamp=_TIME, type=_enum("MATCHING_ID", "ALL"), id=_STRING)

SCHEMAS = {
    "foxglove.SceneUpdate": _obj(deletions=_array(_DELETION), entities=_array(_ENTITY)),
    "foxglove.PosesInFrame": _obj(timestamp=_TIME, frame_id=_STRING,
                                  poses=_array(_POSE)),
    "foxglove.Log": _obj(
        timestamp=_TIME,
        level=_enum("UNKNOWN", "DEBUG", "INFO", "WARNING", "ERROR", "FATAL"),
        message=_STRING, name=_STRING, file=_STRING,
        line={"type": "integer", "minimum": 0}),
    # Permissive: truth, cmd, obs and ranges are lists of lists, so they are not
    # declared (see above). They are in the messages all the same.
    "aeroweave.Frame": {"type": "object", "properties": {"t": _NUMBER},
                        "additionalProperties": True},
}
for _name, _schema in SCHEMAS.items():
    _schema["title"] = _name

# Channel and schema ids are the position here, from 1.
TOPICS = (("/scene", "foxglove.SceneUpdate"), ("/drones", "foxglove.PosesInFrame"),
          ("/events", "foxglove.Log"), ("/aeroweave/frame", "aeroweave.Frame"))
_SCENE, _DRONES, _EVENTS, _FRAME = 1, 2, 3, 4


# --- Writing MCAP ----------------------------------------------------------------

def _string(text):
    data = text.encode("utf-8")
    return struct.pack("<I", len(data)) + data


def _record(opcode, content):
    return struct.pack("<BQ", opcode, len(content)) + content


class _McapWriter:
    """Writes one MCAP file to a binary stream: start(), add()..., finish()."""

    def __init__(self, stream):
        self.stream = stream
        self.offset = 0
        self.crc = 0                    # of everything written so far
        self.chunk = bytearray()
        self.index = {}                 # channel id -> [(log time, offset in chunk)]
        self.chunk_indexes = []         # ChunkIndex records, for the summary
        self.counts = {}                # channel id -> messages
        self.start_time = self.end_time = None

    def _write(self, data):
        self.stream.write(data)
        self.offset += len(data)
        self.crc = zlib.crc32(data, self.crc)

    def start(self):
        self._write(_MAGIC)
        # profile "": none of the registered profiles
        self._write(_record(_HEADER, _string("") + _string(f"aeroweave {_VERSION}")))
        self.schema_records = []
        self.channel_records = []
        for number, (topic, name) in enumerate(TOPICS, 1):
            data = json.dumps(SCHEMAS[name], separators=(",", ":")).encode("utf-8")
            self.schema_records.append(_record(
                _SCHEMA, struct.pack("<H", number) + _string(name)
                + _string("jsonschema") + struct.pack("<I", len(data)) + data))
            self.channel_records.append(_record(
                _CHANNEL, struct.pack("<HH", number, number) + _string(topic)
                + _string("json") + struct.pack("<I", 0)))      # no metadata
        for record in self.schema_records + self.channel_records:
            self._write(record)

    def add(self, channel, time_ns, data):
        sequence = self.counts.get(channel, 0)
        self.counts[channel] = sequence + 1
        self.index.setdefault(channel, []).append((time_ns, len(self.chunk)))
        self.chunk += _record(
            _MESSAGE,
            struct.pack("<HIQQ", channel, sequence & 0xFFFFFFFF, time_ns, time_ns) + data)
        if len(self.chunk) >= CHUNK_SIZE:
            self._close_chunk()

    def _close_chunk(self):
        if not self.chunk:
            return
        times = [t for entries in self.index.values() for t, _ in entries]
        first, last = min(times), max(times)
        records = bytes(self.chunk)
        chunk_offset = self.offset
        self._write(_record(
            _CHUNK, struct.pack("<QQQI", first, last, len(records), zlib.crc32(records))
            + _string("") + struct.pack("<Q", len(records)) + records))
        chunk_length = self.offset - chunk_offset
        index_offsets = bytearray()
        for channel, entries in sorted(self.index.items()):
            index_offsets += struct.pack("<HQ", channel, self.offset)
            packed = b"".join(struct.pack("<QQ", *entry) for entry in entries)
            self._write(_record(
                _MESSAGE_INDEX, struct.pack("<HI", channel, len(packed)) + packed))
        index_length = self.offset - chunk_offset - chunk_length
        self.chunk_indexes.append(_record(
            _CHUNK_INDEX,
            struct.pack("<QQQQI", first, last, chunk_offset, chunk_length,
                        len(index_offsets)) + index_offsets
            + struct.pack("<Q", index_length) + _string("")
            + struct.pack("<QQ", len(records), len(records))))
        self.start_time = first if self.start_time is None else min(first, self.start_time)
        self.end_time = last if self.end_time is None else max(last, self.end_time)
        self.chunk.clear()
        self.index.clear()

    def finish(self):
        self._close_chunk()
        self._write(_record(_DATA_END, struct.pack("<I", self.crc)))

        counts = b"".join(struct.pack("<HQ", *item) for item in sorted(self.counts.items()))
        statistics = _record(
            _STATISTICS,
            struct.pack("<QHIIIIQQI", sum(self.counts.values()), len(self.schema_records),
                        len(self.channel_records), 0, 0, len(self.chunk_indexes),
                        self.start_time or 0, self.end_time or 0, len(counts)) + counts)
        summary_start = self.offset
        self.crc = 0                    # now the summary CRC
        offsets = []
        for opcode, records in ((_SCHEMA, self.schema_records),
                                (_CHANNEL, self.channel_records),
                                (_STATISTICS, [statistics]),
                                (_CHUNK_INDEX, self.chunk_indexes)):
            if records:
                start = self.offset
                self._write(b"".join(records))
                offsets.append(_record(_SUMMARY_OFFSET, struct.pack(
                    "<BQQ", opcode, start, self.offset - start)))
        offsets_start = self.offset
        self._write(b"".join(offsets))
        # The CRC covers the footer too, up to the CRC field itself.
        self._write(struct.pack("<BQQQ", _FOOTER, 20, summary_start, offsets_start))
        self._write(struct.pack("<I", self.crc))
        self._write(_MAGIC)


# --- Run folder to messages ------------------------------------------------------
# Colours from the viewer's dark theme: Foxglove's 3D panel is dark by default.

def _rgba(hex_colour, alpha=1.0):
    r, g, b = (round(int(hex_colour[i:i + 2], 16) / 255, 3) for i in (0, 2, 4))
    return {"r": r, "g": g, "b": b, "a": alpha}


_STATES = {0: ("active", _rgba("78CDD0")), 1: ("crashed", _rgba("F48067")),
           2: ("landed", _rgba("F3A257"))}
_UNKNOWN_STATE = ("unknown", _rgba("8C9A9F"))
_OBSTACLE_COLOUR = _rgba("5D7178")
_WAYPOINT_COLOUR = _rgba("96D1AA", 0.3)
_DEFAULT_RADIUS = 0.3
_END_REASONS = {1: "time_limit", 2: "mission_done", 3: "no_drones"}


def _num(value, default=0.0):
    """value if it is a finite number, else default: JSON has no NaN."""
    if type(value) in (int, float) and math.isfinite(value):
        return value
    return default


def _dumps(value):
    return json.dumps(value, separators=(",", ":"), allow_nan=False).encode("utf-8")


def _stamp(time_ns):
    sec, nsec = divmod(time_ns, 1_000_000_000)
    return {"sec": sec, "nsec": nsec}


def _nanoseconds(seconds):
    return max(0, round(_num(seconds) * 1e9))


def _vector(x, y, z=0.0):
    return {"x": x, "y": y, "z": z}


def _pose(x, y, heading=0.0, z=0.0):
    return {"position": _vector(x, y, z),
            "orientation": {"x": 0.0, "y": 0.0, "z": math.sin(heading / 2),
                            "w": math.cos(heading / 2)}}


def _entity(name, metadata=(), **primitives):
    entity = {"timestamp": None, "frame_id": FRAME_ID, "id": name,
              "lifetime": {"sec": 0, "nsec": 0},    # until replaced
              "frame_locked": False,
              "metadata": [{"key": k, "value": v} for k, v in metadata]}
    for kind in ("arrows", "cubes", "spheres", "cylinders", "lines", "triangles",
                 "texts", "models"):
        entity[kind] = primitives.get(kind, [])
    return entity


def _static_entities(scenario):
    """Obstacles and waypoints. They go into every scene message, so that they are
    still there after a jump in time."""
    cubes, lines, discs = [], [], []
    for shape in scenario.get("obstacles") or []:
        if shape.get("type") == "rect":
            w, h = _num(shape.get("w")), _num(shape.get("h"))
            x, y = _num(shape.get("x")) + w / 2, _num(shape.get("y")) + h / 2
            cubes.append({"pose": _pose(x, y), "size": _vector(w, h, 1.0),
                          "color": _OBSTACLE_COLOUR})
        elif shape.get("type") == "polygon" and shape.get("points"):
            points = [_vector(_num(x), _num(y), 0.0) for x, y in shape["points"]]
            lines.append({"type": 0, "pose": _pose(0.0, 0.0), "thickness": 0.2,
                          "scale_invariant": False, "points": points + points[:1],
                          "color": _OBSTACLE_COLOUR, "colors": [], "indices": []})
    for point in (scenario.get("mission") or {}).get("waypoints") or []:
        across = 2 * _num(point.get("radius"), 1.0)
        # A flat disc just under the drones.
        discs.append({"pose": _pose(_num(point.get("x")), _num(point.get("y")), z=-0.05),
                      "size": _vector(across, across, 0.05), "bottom_scale": 1.0,
                      "top_scale": 1.0, "color": _WAYPOINT_COLOUR})
    entities = []
    if cubes or lines:
        entities.append(_entity("obstacles", cubes=cubes, lines=lines))
    if discs:
        entities.append(_entity("waypoints", cylinders=discs))
    return entities


def _radii(scenario):
    """{drone id: radius}"""
    kinds = scenario.get("drone_types") or {}
    return {d.get("id"): _num((kinds.get(d.get("type")) or {}).get("radius"),
                              _DEFAULT_RADIUS)
            for d in scenario.get("drones") or []}


def _frame_messages(line, frame, time_ns, static, radii, dims=2):
    stamp = _stamp(time_ns)
    entities, poses = [], []
    for row in sorted(frame.get("truth") or [], key=lambda r: r[0]):
        drone, status = row[0], row[1]
        if dims == 3:       # [id, status, x, y, z, vx, vy, vz, heading, tilt, ...]
            pose = _pose(_num(row[2]), _num(row[3]),
                         _num(row[8]) if len(row) > 8 else 0.0, _num(row[4]))
        else:
            pose = _pose(_num(row[2]), _num(row[3]),
                         _num(row[6]) if len(row) > 6 else 0.0)
        poses.append(pose)
        state, colour = _STATES.get(status, _UNKNOWN_STATE)
        across = 2 * radii.get(drone, _DEFAULT_RADIUS)
        entities.append(_entity(
            f"drone-{drone}", (("drone", str(drone)), ("state", state)),
            spheres=[{"pose": pose, "size": _vector(across, across, across),
                      "color": colour}]))
    entities += static
    for entity in entities:
        entity["timestamp"] = stamp
    yield _SCENE, time_ns, _dumps({"deletions": [], "entities": entities})
    yield _DRONES, time_ns, _dumps(
        {"timestamp": stamp, "frame_id": FRAME_ID, "poses": poses})
    yield _FRAME, time_ns, line


def _log_message(event, time_ns):
    kind = str(event.get("type", "unknown"))
    drone = event.get("drone", -1)
    who = f"drone {drone}" if type(drone) is int and drone >= 0 else "world"
    level = 2                                       # INFO
    if kind == "collision":
        what = event.get("what", "something")
        if what == "drone":
            what = f"drone {event.get('other')}"
        elif what == "edge":
            what = "the world edge"
        elif what == "obstacle":
            what = "an obstacle"
        elif what == "ground":
            what = "the ground"
        level, text = 4, f"{who} collided with {what}"
    elif kind == "drone_lost":
        level, text = 4, f"{who} lost ({event.get('reason', 'unknown')})"
    elif kind == "fault":
        level, text = 3, f"{who}: fault {event.get('fault', 'unknown')} started"
    elif kind == "fault_end":
        text = f"{who}: fault {event.get('fault', 'unknown')} ended"
    elif kind == "goal_reached":
        text = f"{who} reached a waypoint"
    elif kind == "end":
        reason = _END_REASONS.get(event.get("value"), "unknown")
        text = f"run ended ({reason})"
    elif kind == "controller_error":
        level = 4
        text = f"{who}: controller error: {event.get('message', '')}"
    elif kind == "budget_overrun":
        level = 3
        text = (f"controller step over its compute budget "
                f"({_num(event.get('value')):.1f} ms)")
    else:
        text = f"{who}: {kind}"
    return _EVENTS, time_ns, _dumps(
        {"timestamp": _stamp(time_ns), "level": level, "message": text, "name": who,
         "file": "", "line": 0})


def _json_lines(path):
    """(line as bytes, parsed value, had NaN or Infinity) for each line of a .jsonl
    file. A broken last line (a run that was cut off) is dropped."""
    broken = None
    with open(path, "rb") as f:
        for number, line in enumerate(f, 1):
            line = line.strip()
            if not line:
                continue
            if broken:
                raise ValueError(f"{path}, line {broken}: not a JSON object")
            odd = []
            try:
                # NaN, Infinity and -Infinity become null.
                value = json.loads(line, parse_constant=odd.append)
            except ValueError:
                value = None
            if not isinstance(value, dict):
                broken = number
                continue
            yield line, value, bool(odd)


def _read_scenario(folder):
    for name, key in (("meta.json", "scenario"), ("scenario.json", None)):
        try:
            value = json.loads((folder / name).read_text(encoding="utf-8"))
        except (OSError, ValueError):
            continue
        if key:
            value = value.get(key) if isinstance(value, dict) else None
        if isinstance(value, dict):
            return value
    return {}


def _read_dims(folder):
    """3 for a model 3 run (meta.json says "dims": 3), else 2."""
    try:
        meta = json.loads((folder / "meta.json").read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return 2
    return 3 if isinstance(meta, dict) and meta.get("dims") == 3 else 2


def _messages(folder):
    """(channel id, time in ns, data) of every message, in time order."""
    scenario = _read_scenario(folder)
    static, radii = _static_entities(scenario), _radii(scenario)
    dims = _read_dims(folder)

    def frames():
        for line, frame, odd in _json_lines(folder / "frames.jsonl"):
            if "t" not in frame:
                raise ValueError(f"{folder / 'frames.jsonl'}: a frame has no \"t\"")
            if odd:
                line = _dumps(frame)
            yield from _frame_messages(line, frame, _nanoseconds(frame["t"]), static,
                                       radii, dims)

    events = []
    if (folder / "events.jsonl").is_file():
        events = [_log_message(event, _nanoseconds(event.get("t")))
                  for _, event, _ in _json_lines(folder / "events.jsonl")]
        events.sort(key=lambda message: message[1])
    return heapq.merge(frames(), events, key=lambda message: message[1])


def export(run_dir, out=None):
    """Write the run in run_dir as an MCAP file and return its path.

    run_dir: a run folder (it needs frames.jsonl)
    out:     the file to write, default <run_dir>/run.mcap. It is replaced if it
             exists, and left as it was if the export fails
    """
    folder = Path(run_dir)
    if not (folder / "frames.jsonl").is_file():
        raise FileNotFoundError(f"{folder} is not a run folder: no frames.jsonl")
    out = folder / "run.mcap" if out is None else Path(out)
    partial = out.with_name(out.name + ".part")
    try:
        with open(partial, "wb") as stream:
            writer = _McapWriter(stream)
            writer.start()
            for message in _messages(folder):
                writer.add(*message)
            writer.finish()
        os.replace(partial, out)
    finally:
        partial.unlink(missing_ok=True)
    return out


def main(argv=None):
    parser = argparse.ArgumentParser(
        prog="aeroweave-mcap",
        description="Export a recorded run to MCAP, to open in Foxglove.")
    parser.add_argument("run", help="run folder (the one with frames.jsonl)")
    parser.add_argument("-o", "--out", help="output file (default: <run>/run.mcap)")
    args = parser.parse_args(argv)
    try:
        path = export(args.run, args.out)
    except (OSError, ValueError) as e:
        print(f"aeroweave-mcap: {e}", file=sys.stderr)
        return 1
    print(f"{path} ({path.stat().st_size / 1e6:.1f} MB)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
