"""MCAP export (aeroweave/mcap.py). Needs no DLL: toy engine and fixtures."""

import contextlib
import io
import json
import math
import pathlib
import re
import shutil
import struct
import sys
import tempfile
import unittest
import zlib
from unittest import mock

ROOT = pathlib.Path(__file__).resolve().parents[1]
for folder in ("python", "examples"):
    sys.path.insert(0, str(ROOT / folder))

from aeroweave import ToyEngine, mcap, run
from go_to_waypoint import GoToWaypoint

try:                                    # the reference library, if it is installed
    from mcap.reader import make_reader
except ImportError:
    make_reader = None

FIXTURES = ROOT / "tests" / "fixtures" / "mcap"
MAGIC = b"\x89MCAP0\r\n"


# --- A small MCAP reader, written from the spec --------------------------------

class Fields:
    def __init__(self, data):
        self.data, self.at = data, 0

    def take(self, n):
        assert self.at + n <= len(self.data), "record too short"
        part = self.data[self.at:self.at + n]
        self.at += n
        return part

    def number(self, code):
        return struct.unpack("<" + code, self.take(struct.calcsize("<" + code)))[0]

    def u16(self):
        return self.number("H")

    def u32(self):
        return self.number("I")

    def u64(self):
        return self.number("Q")

    def blob(self, prefix="I"):
        return self.take(self.number(prefix))

    def string(self):
        return self.blob().decode("utf-8")

    def pairs(self, a, b):
        inner = Fields(self.blob())
        out = []
        while inner.at < len(inner.data):
            out.append((inner.number(a), inner.number(b)))
        return out

    def end(self):
        assert self.at == len(self.data), "unread bytes in a record"


def records(data, start, end):
    """(opcode, offset, total length, content) of the records in data[start:end]."""
    at = start
    while at < end:
        opcode, length = struct.unpack_from("<BQ", data, at)
        assert at + 9 + length <= end, "record runs past its section"
        yield opcode, at, 9 + length, data[at + 9:at + 9 + length]
        at += 9 + length


def schema_record(content):
    f = Fields(content)
    value = (f.u16(), f.string(), f.string(), f.blob())
    f.end()
    return value


def channel_record(content):
    f = Fields(content)
    value = (f.u16(), f.u16(), f.string(), f.string(), f.blob())
    f.end()
    return value


def read_chunk(content):
    f = Fields(content)
    start, end, size, crc = f.u64(), f.u64(), f.u64(), f.u32()
    compression = f.string()
    body = f.blob("Q")
    f.end()
    assert compression == "" and len(body) == size
    assert zlib.crc32(body) == crc, "chunk CRC"
    messages = {}                   # offset in chunk -> message
    for opcode, offset, _, message in records(body, 0, len(body)):
        assert opcode == 0x05
        channel, sequence, log_time, publish = struct.unpack_from("<HIQQ", message)
        assert publish == log_time
        messages[offset] = (channel, sequence, log_time, message[22:])
    return start, end, size, messages


def read_mcap(path):
    """Parse a whole file and check everything in it against everything else."""
    data = pathlib.Path(path).read_bytes()
    assert data[:8] == MAGIC and data[-8:] == MAGIC, "magic"
    footer_at = len(data) - 8 - 29
    opcode, length, summary_start, offsets_start, summary_crc = struct.unpack_from(
        "<BQQQI", data, footer_at)
    assert (opcode, length) == (0x02, 20), "footer"
    assert zlib.crc32(data[summary_start:footer_at + 25]) == summary_crc, "summary CRC"

    top = list(records(data, 8, footer_at))
    assert top[0][0] == 0x01, "the header comes first"
    f = Fields(top[0][3])
    profile, library = f.string(), f.string()
    f.end()

    end_at = next(offset for op, offset, _, _ in top if op == 0x0F)
    data_crc = struct.unpack("<I", next(c for op, _, _, c in top if op == 0x0F))[0]
    assert zlib.crc32(data[:end_at]) == data_crc, "data section CRC"
    assert summary_start == end_at + 13, "the summary follows DataEnd"

    schemas, channels, messages, chunks = {}, {}, [], []
    for op, offset, total, content in records(data, 8, end_at):
        if op == 0x03:
            schemas[schema_record(content)[0]] = content
        elif op == 0x04:
            number, schema = channel_record(content)[:2]
            assert schema in schemas, "schema before channel"
            channels[number] = content
        elif op == 0x06:
            start, end, size, found = read_chunk(content)
            times = [m[2] for m in found.values()]
            assert (start, end) == (min(times), max(times)), "chunk times"
            assert all(m[0] in channels for m in found.values())
            chunks.append({"offset": offset, "length": total, "start": start,
                           "end": end, "size": size, "found": found, "indexes": {},
                           "index_length": 0})
            messages += [found[k] for k in sorted(found)]
        elif op == 0x07:
            chunk = chunks[-1]
            assert offset == chunk["offset"] + chunk["length"] + chunk["index_length"]
            f = Fields(content)
            number = f.u16()
            entries = f.pairs("Q", "Q")
            f.end()
            assert entries == [(m[2], at) for at, m in sorted(chunk["found"].items())
                               if m[0] == number], "message index"
            chunk["indexes"][number] = offset
            chunk["index_length"] += total
        else:
            assert op == 0x01, f"unexpected record {op:#x} in the data section"
    for chunk in chunks:
        assert set(chunk["indexes"]) == {m[0] for m in chunk["found"].values()}

    summary = list(records(data, summary_start, offsets_start))
    for number, content in schemas.items():
        assert (0x03, content) in [(r[0], r[3]) for r in summary]
    for number, content in channels.items():
        assert (0x04, content) in [(r[0], r[3]) for r in summary]
    assert sum(r[0] == 0x03 for r in summary) == len(schemas)
    assert sum(r[0] == 0x04 for r in summary) == len(channels)

    indexed = []
    for content in (r[3] for r in summary if r[0] == 0x08):
        f = Fields(content)
        start, end, offset, total = f.u64(), f.u64(), f.u64(), f.u64()
        indexes = dict(f.pairs("H", "Q"))
        index_length, compression, packed, size = f.u64(), f.string(), f.u64(), f.u64()
        f.end()
        assert compression == "" and packed == size
        indexed.append((start, end, offset, total, indexes, index_length, size))
    assert indexed == [(c["start"], c["end"], c["offset"], c["length"], c["indexes"],
                        c["index_length"], c["size"]) for c in chunks], "chunk index"

    statistics = [r[3] for r in summary if r[0] == 0x0B]
    assert len(statistics) == 1
    f = Fields(statistics[0])
    counted = (f.u64(), f.u16(), f.u32(), f.u32(), f.u32(), f.u32(), f.u64(), f.u64())
    per_channel = dict(f.pairs("H", "Q"))
    f.end()
    times = [m[2] for m in messages]
    assert counted == (len(messages), len(schemas), len(channels), 0, 0, len(chunks),
                       min(times, default=0), max(times, default=0)), "statistics"
    for number in channels:
        mine = [m[1] for m in messages if m[0] == number]
        assert mine == list(range(len(mine))), "sequence numbers"
        assert per_channel.get(number, 0) == len(mine)

    # Summary offsets: one per group, together covering the summary exactly.
    groups = []
    for op, offset, total, content in summary:
        if groups and groups[-1][0] == op:
            groups[-1][2] += total
        else:
            groups.append([op, offset, total])
    assert len({g[0] for g in groups}) == len(groups), "summary records are grouped"
    found = []
    for op, _, _, content in records(data, offsets_start, footer_at):
        assert op == 0x0E
        found.append(list(struct.unpack("<BQQ", content)))
    assert found == groups, "summary offsets"

    topics = {n: channel_record(c)[2] for n, c in channels.items()}
    return {
        "profile": profile, "library": library, "chunks": len(chunks),
        "schemas": {s[1]: (s[2], json.loads(s[3]))
                    for s in map(schema_record, schemas.values())},
        "channels": {c[2]: (schema_record(schemas[c[1]])[1], c[3])
                     for c in map(channel_record, channels.values())},
        "messages": [(topics[m[0]], m[2], m[3]) for m in messages],
    }


def on(file, topic):
    """(time in ns, parsed JSON) of the messages on a topic."""
    def refuse(word):
        raise AssertionError(f"{word} is not JSON")

    return [(t, json.loads(data, parse_constant=refuse))
            for name, t, data in file["messages"] if name == topic]


def check_value(value, schema, path):
    """value against the parts of JSON Schema the exporter uses."""
    if "oneOf" in schema:
        assert value in [one["const"] for one in schema["oneOf"]], path
        return
    kinds = {"object": dict, "array": list, "string": str, "boolean": bool,
             "integer": int, "number": (int, float)}
    kind = schema["type"]
    assert isinstance(value, kinds[kind]), f"{path}: {value!r} is not {kind}"
    assert kind == "boolean" or not isinstance(value, bool), path
    for key in schema.get("required", []):
        assert key in value, f"{path}.{key} is missing"
    if "properties" in schema:
        if schema.get("additionalProperties") is not True:
            extra = set(value) - set(schema["properties"])
            assert not extra, f"{path}: {extra} not in the schema"
        for key, item in schema["properties"].items():
            if key in value:
                check_value(value[key], item, f"{path}.{key}")
    if kind == "array":
        for n, item in enumerate(value):
            check_value(item, schema["items"], f"{path}[{n}]")
    assert value >= schema.get("minimum", value) if kind == "integer" else True, path


class Base(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.temp = pathlib.Path(temp.name)

    def fixture(self, name):
        return pathlib.Path(shutil.copytree(FIXTURES / name, self.temp / name))


class TestToyRun(Base):
    def make_run(self):
        scenario = {
            "format": 1, "name": "mcap-toy", "world": {"width": 40, "height": 30},
            "control_hz": 20, "time_limit": 6,
            "drone_types": {"quad": {"commands": "velocity", "radius": 0.3,
                                     "max_speed": 5, "max_accel": 8}},
            "drones": [{"id": 0, "type": "quad", "x": 3, "y": 5},
                       {"id": 1, "type": "quad", "x": 3, "y": 20}],
            "obstacles": [{"type": "rect", "x": 30, "y": 10, "w": 3, "h": 5}],
            "mission": {"waypoints": [{"drone": 0, "x": 15, "y": 5},
                                      {"drone": 1, "x": 15, "y": 20}]},
            "end": {"on_mission_done": True},
        }
        return run(scenario, GoToWaypoint, seed=3, engine=ToyEngine(),
                   runs_dir=self.temp / "runs").path

    def test_export(self):
        folder = self.make_run()
        out = mcap.export(folder)
        self.assertEqual(out, folder / "run.mcap")
        file = read_mcap(out)
        self.assertEqual(file["profile"], "")
        self.assertEqual(file["library"], f"aeroweave {mcap._VERSION}")
        self.assertEqual(file["channels"], {
            topic: (schema, "json") for topic, schema in mcap.TOPICS})
        self.assertEqual({e for e, _ in file["schemas"].values()}, {"jsonschema"})

        lines = (folder / "frames.jsonl").read_bytes().splitlines()
        events = (folder / "events.jsonl").read_bytes().splitlines()
        raw = [data for name, _, data in file["messages"] if name == "/aeroweave/frame"]
        self.assertEqual(raw, lines)
        self.assertEqual(len(on(file, "/scene")), len(lines))
        self.assertEqual(len(on(file, "/drones")), len(lines))
        self.assertEqual(len(on(file, "/events")), len(events))
        self.assertGreater(len(events), 0)

        times = [t for _, t, _ in file["messages"]]
        self.assertEqual(times, sorted(times))
        for (t, frame), line in zip(on(file, "/aeroweave/frame"), lines):
            self.assertEqual(t, round(json.loads(line)["t"] * 1e9))

        for topic, name in mcap.TOPICS:
            for _, message in on(file, topic):
                check_value(message, file["schemas"][name][1], topic)

        t, scene = on(file, "/scene")[-1]
        entities = {e["id"]: e for e in scene["entities"]}
        self.assertEqual(set(entities),
                         {"drone-0", "drone-1", "obstacles", "waypoints"})
        self.assertEqual({e["frame_id"] for e in entities.values()}, {"world"})
        stamp = entities["drone-0"]["timestamp"]
        self.assertEqual(stamp["sec"] * 10**9 + stamp["nsec"], t)
        cube, = entities["obstacles"]["cubes"]
        self.assertEqual(cube["pose"]["position"], {"x": 31.5, "y": 12.5, "z": 0.0})
        self.assertEqual(cube["size"], {"x": 3, "y": 5, "z": 1.0})
        self.assertEqual(len(entities["waypoints"]["cylinders"]), 2)
        truth = json.loads(lines[-1])["truth"]
        position = entities["drone-1"]["spheres"][0]["pose"]["position"]
        self.assertEqual((position["x"], position["y"]), (truth[1][2], truth[1][3]))

    def test_same_run_same_bytes(self):
        folder = self.make_run()
        first = mcap.export(folder, self.temp / "a.mcap").read_bytes()
        second = mcap.export(str(folder), str(self.temp / "b.mcap")).read_bytes()
        self.assertEqual(first, second)

    def test_many_chunks(self):
        folder = self.make_run()
        one = read_mcap(mcap.export(folder, self.temp / "one.mcap"))
        with mock.patch.object(mcap, "CHUNK_SIZE", 4000):
            many = read_mcap(mcap.export(folder, self.temp / "many.mcap"))
        self.assertEqual(one["chunks"], 1)
        self.assertGreater(many["chunks"], 10)
        self.assertEqual(many["messages"], one["messages"])

    @unittest.skipIf(make_reader is None, "the mcap package is not installed")
    def test_reference_reader(self):
        folder = self.make_run()
        with mock.patch.object(mcap, "CHUNK_SIZE", 4000):
            out = mcap.export(folder)
        mine = read_mcap(out)["messages"]
        with open(out, "rb") as f:
            reader = make_reader(f, validate_crcs=True)
            summary = reader.get_summary()
            self.assertEqual(summary.statistics.message_count, len(mine))
            theirs = [(c.topic, m.log_time, m.data)
                      for _, c, m in reader.iter_messages(log_time_order=False)]
        self.assertEqual(theirs, mine)


class TestFixtures(Base):
    def test_every_event_and_shape(self):
        folder = self.fixture("all_events")
        file = read_mcap(mcap.export(folder))
        times = [t for _, t, _ in file["messages"]]
        self.assertEqual(times, sorted(times))
        for topic, name in mcap.TOPICS:
            for _, message in on(file, topic):
                check_value(message, file["schemas"][name][1], topic)

        log = on(file, "/events")
        self.assertEqual([(t, m["level"], m["name"], m["message"]) for t, m in log], [
            (100_000_000, 3, "drone 2", "drone 2: fault battery_drain started"),
            (300_000_000, 4, "drone 1", "drone 1 collided with an obstacle"),
            (300_000_000, 4, "drone 1", "drone 1 lost (crash)"),
            (400_000_000, 4, "drone 2", "drone 2 lost (battery)"),
            (500_000_000, 2, "drone 2", "drone 2: fault battery_drain ended"),
            (600_000_000, 3, "world",
             "controller step over its compute budget (12.5 ms)"),
            (700_000_000, 2, "drone 0", "drone 0 reached a waypoint"),
            (800_000_000, 4, "drone 0", "drone 0: controller error: ValueError: boom"),
            (1_250_000_000, 2, "world", "run ended (time_limit)"),
        ])
        self.assertEqual(log[-1][1]["timestamp"], {"sec": 1, "nsec": 250_000_000})

        _, scene = on(file, "/scene")[1]
        entities = {e["id"]: e for e in scene["entities"]}
        spheres = [entities[f"drone-{i}"]["spheres"][0] for i in range(3)]
        self.assertEqual([s["size"]["x"] for s in spheres], [1.0, 0.4, 0.4])
        self.assertEqual(len({json.dumps(s["color"]) for s in spheres}), 3)
        self.assertEqual(
            [entities[f"drone-{i}"]["metadata"][1]["value"] for i in range(3)],
            ["active", "crashed", "landed"])
        self.assertEqual(len(entities["obstacles"]["cubes"]), 1)
        outline, = entities["obstacles"]["lines"]
        self.assertEqual(len(outline["points"]), 4)
        self.assertEqual(outline["points"][0], outline["points"][-1])
        self.assertEqual([d["size"]["x"] for d in entities["waypoints"]["cylinders"]],
                         [3.0, 2.0])

        _, poses = on(file, "/drones")[1]
        self.assertEqual([p["position"]["y"] for p in poses["poses"]], [2.0, 6.0, 10.0])
        turned = poses["poses"][2]["orientation"]       # heading pi
        self.assertAlmostEqual(turned["z"], 1.0)
        self.assertAlmostEqual(turned["w"], math.cos(math.pi / 2))

        # NaN is not JSON: it becomes null. The other lines are passed on as they are.
        raw = [data for name, _, data in file["messages"] if name == "/aeroweave/frame"]
        lines = (folder / "frames.jsonl").read_bytes().splitlines()
        self.assertEqual((raw[0], raw[2]), (lines[0], lines[2]))
        self.assertEqual(on(file, "/aeroweave/frame")[1][1]["cmd"], [[0, 1, None, 0.0]])

    def test_old_run(self):
        # No scenario, no events.jsonl, no cmd, and the last line is cut off.
        file = read_mcap(mcap.export(self.fixture("old_run")))
        self.assertEqual(len(on(file, "/scene")), 3)
        self.assertEqual(len(on(file, "/drones")), 3)
        self.assertEqual(len(on(file, "/events")), 0)
        _, scene = on(file, "/scene")[0]
        self.assertEqual([e["id"] for e in scene["entities"]], ["drone-0", "drone-1"])
        self.assertEqual(scene["entities"][0]["spheres"][0]["size"]["x"], 0.6)

    def test_frames_alone(self):
        folder = self.fixture("old_run")
        (folder / "meta.json").unlink()
        self.assertEqual(len(read_mcap(mcap.export(folder))["messages"]), 9)

    def test_no_frames(self):
        folder = self.fixture("old_run")
        (folder / "frames.jsonl").write_bytes(b"")
        file = read_mcap(mcap.export(folder))
        self.assertEqual((file["chunks"], file["messages"]), (0, []))

    def test_broken_line_leaves_no_file(self):
        folder = self.fixture("old_run")
        with open(folder / "frames.jsonl", "ab") as f:
            f.write(b'\n{"t":0.08,"truth":[]}\n')
        (folder / "run.mcap").write_bytes(b"older export")
        with self.assertRaisesRegex(ValueError, "line 4"):
            mcap.export(folder)
        self.assertEqual((folder / "run.mcap").read_bytes(), b"older export")
        self.assertEqual(list(folder.glob("*.part")), [])

    def test_not_a_run_folder(self):
        with self.assertRaises(FileNotFoundError):
            mcap.export(self.temp)


class TestCommandLine(Base):
    def call(self, *argv):
        out, err = io.StringIO(), io.StringIO()
        with contextlib.redirect_stdout(out), contextlib.redirect_stderr(err):
            code = mcap.main([str(a) for a in argv])
        return code, out.getvalue(), err.getvalue()

    def test_main(self):
        folder = self.fixture("old_run")
        out = self.temp / "chosen.mcap"
        code, printed, _ = self.call(folder, "-o", out)
        self.assertEqual(code, 0)
        self.assertIn("chosen.mcap", printed)
        read_mcap(out)
        self.assertFalse((folder / "run.mcap").exists())

    def test_error(self):
        code, _, printed = self.call(self.temp / "nothing")
        self.assertEqual(code, 1)
        self.assertIn("not a run folder", printed)

    def test_pyproject(self):
        text = (ROOT / "pyproject.toml").read_text(encoding="utf-8")
        self.assertIn('aeroweave-mcap = "aeroweave.mcap:main"', text)
        version = re.search(r'^version = "(.+)"$', text, re.M).group(1)
        self.assertEqual(mcap._VERSION, version)


class TestSchemas(unittest.TestCase):
    def test_foxglove_parser_accepts_them(self):
        """The rules of Foxglove's JSON Schema parser (parseJsonSchema.ts): an object
        at the root, a type on every property and item, no arrays of arrays."""
        def walk(schema, path):
            if "oneOf" in schema:
                for one in schema["oneOf"]:
                    self.assertIsInstance(one["const"], int, path)
                return
            self.assertIn(schema.get("type"),
                          ("object", "array", "string", "number", "integer", "boolean"),
                          path)
            for key, item in schema.get("properties", {}).items():
                walk(item, f"{path}.{key}")
            if schema["type"] == "array":
                items = schema["items"]
                self.assertNotIn("oneOf", items, path)
                self.assertNotEqual(items.get("type"), "array", path)
                walk(items, path + "[]")

        for name, schema in mcap.SCHEMAS.items():
            self.assertEqual(schema["type"], "object", name)
            walk(schema, name)


if __name__ == "__main__":
    unittest.main()
