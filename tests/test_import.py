"""World import pipeline (docs/p2-spec.md, P2c): readers, voxelizer, world files, and
a scenario that points at a world file, flown on the engine."""

import base64
import copy
import json
import math
import pathlib
import struct
import sys
import tempfile
import unittest
import zlib

ROOT = pathlib.Path(__file__).resolve().parents[1]
for folder in ("python", "tools", "examples"):
    sys.path.insert(0, str(ROOT / folder))

from aeroweave import (CEngine, Command, DroneController, ScenarioError, load_scenario,
                       run, validate_scenario)
from aeroweave.engine import pack_voxels
from aeroweave.types import DRONE_CRASHED, EV_COLLISION, HIT_OBSTACLE
from aeroweave.worldfile import check_world, resolve_scenario, voxel_grid
from worldimport import ImportFailure, build_world, make_scenario, read_model, write_world
from worldimport import readers, voxelize
from worldimport.build import place, prism_triangles

SAMPLES = ROOT / "worlds" / "src"


def box_triangles(x0, y0, z0, x1, y1, z1):
    """Twelve triangles of a box (outward facing), as the readers return them."""
    p = lambda x, y, z: (x, y, z)  # noqa: E731
    v = [p(x, y, z) for z in (z0, z1) for y in (y0, y1) for x in (x0, x1)]
    f = [(0, 2, 3), (0, 3, 1), (4, 5, 7), (4, 7, 6), (0, 1, 5), (0, 5, 4),
         (2, 6, 7), (2, 7, 3), (0, 4, 6), (0, 6, 2), (1, 3, 7), (1, 7, 5)]
    return [(v[a], v[b], v[c]) for a, b, c in f]


class Temp(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.tmp = pathlib.Path(temp.name)


class TestReaders(Temp):
    def test_stl_binary_and_ascii(self):
        tris = box_triangles(0, 0, 0, 2, 3, 4)
        data = bytearray(80) + struct.pack("<I", len(tris))
        for a, b, c in tris:
            data += struct.pack("<12fH", 0, 0, 0, *a, *b, *c, 0)
        (self.tmp / "b.stl").write_bytes(bytes(data))
        text = "solid t\n" + "".join(
            f"facet normal 0 0 0\nouter loop\n" + "".join(
                f"vertex {x} {y} {z}\n" for x, y, z in t) + "endloop\nendfacet\n"
            for t in tris) + "endsolid t\n"
        (self.tmp / "a.stl").write_text(text)
        for name in ("b.stl", "a.stl"):
            model = read_model(self.tmp / name)
            self.assertEqual(len(model.triangles), 12, name)
            self.assertEqual(model.up, "z")
            self.assertEqual(sorted(model.triangles), sorted(tris), name)

    def test_stl_garbage_is_refused(self):
        (self.tmp / "x.stl").write_bytes(b"not an stl at all" * 20)
        with self.assertRaises(ImportFailure):
            read_model(self.tmp / "x.stl")

    def test_obj_quads_negative_indices_and_slashes(self):
        (self.tmp / "q.obj").write_text(
            "# a quad and a triangle\nv 0 0 0\nv 1 0 0\nv 1 1 0\nv 0 1 0\n"
            "vt 0 0\nvn 0 0 1\nf 1/1/1 2/1/1 3/1/1 4/1/1\nf -4 -3 -2\n")
        model = read_model(self.tmp / "q.obj")
        self.assertEqual(len(model.triangles), 3)             # quad -> 2, then 1
        self.assertEqual(model.up, "y")
        (self.tmp / "bad.obj").write_text("v 0 0 0\nf 1 2 3\n")
        with self.assertRaises(ImportFailure):
            read_model(self.tmp / "bad.obj")

    def glb(self, with_node=True):
        positions = struct.pack("<9f", 0, 0, 0, 1, 0, 0, 0, 1, 0)
        indices = struct.pack("<3H", 0, 1, 2) + b"\x00\x00"
        document = {
            "asset": {"version": "2.0"}, "scene": 0, "scenes": [{"nodes": [0]}],
            "nodes": [{"mesh": 0, "translation": [10, 0, 0]} if with_node else {"mesh": 0}],
            "meshes": [{"primitives": [{"attributes": {"POSITION": 0}, "indices": 1}]}],
            "buffers": [{"byteLength": len(positions) + len(indices)}],
            "bufferViews": [{"buffer": 0, "byteOffset": 0, "byteLength": 36},
                            {"buffer": 0, "byteOffset": 36, "byteLength": 6}],
            "accessors": [{"bufferView": 0, "componentType": 5126, "count": 3,
                           "type": "VEC3"},
                          {"bufferView": 1, "componentType": 5123, "count": 3,
                           "type": "SCALAR"}]}
        js = json.dumps(document).encode()
        js += b" " * (-len(js) % 4)
        binary = positions + indices
        total = 12 + 8 + len(js) + 8 + len(binary)
        return (b"glTF" + struct.pack("<II", 2, total) + struct.pack("<I4s", len(js), b"JSON")
                + js + struct.pack("<I4s", len(binary), b"BIN\x00") + binary)

    def test_glb_triangle_with_node_translation(self):
        (self.tmp / "t.glb").write_bytes(self.glb())
        model = read_model(self.tmp / "t.glb")
        self.assertEqual(model.up, "y")
        self.assertEqual(model.triangles, [((10.0, 0.0, 0.0), (11.0, 0.0, 0.0),
                                            (10.0, 1.0, 0.0))])

    def test_gltf_with_data_uri_and_extension_refusal(self):
        glb = self.glb(with_node=False)
        js_len = struct.unpack_from("<I", glb, 12)[0]
        document = json.loads(glb[20:20 + js_len])
        binary = glb[20 + js_len + 8:]
        document["buffers"][0]["uri"] = ("data:application/octet-stream;base64,"
                                         + base64.b64encode(binary).decode())
        (self.tmp / "t.gltf").write_text(json.dumps(document))
        self.assertEqual(len(read_model(self.tmp / "t.gltf").triangles), 1)
        document["extensionsRequired"] = ["KHR_draco_mesh_compression"]
        (self.tmp / "d.gltf").write_text(json.dumps(document))
        with self.assertRaises(ImportFailure):
            read_model(self.tmp / "d.gltf")

    def test_png_round_trip_and_filters(self):
        rows = [bytes((x * 37 + y * 11) % 256 for x in range(9)) for y in range(5)]
        readers.write_png(self.tmp / "g.png", rows)
        width, height, back = readers.read_png(self.tmp / "g.png")
        self.assertEqual((width, height), (9, 5))
        self.assertEqual([bytes(r) for r in back], rows)

    def test_png_every_filter_type(self):
        # An RGB image whose rows use filters 0-4, built by hand.
        width, height, bpp = 6, 5, 3
        pixels = [[(7 * x + 3 * y, 40 + x * y, 255 - 20 * x) for x in range(width)]
                  for y in range(height)]
        flat = [bytes(v & 255 for px in row for v in px) for row in pixels]
        raw = b""
        previous = bytes(width * bpp)
        for y, line in enumerate(flat):
            kind = y % 5
            out = bytearray()
            for i, value in enumerate(line):
                a = line[i - bpp] if i >= bpp else 0
                b = previous[i]
                c = previous[i - bpp] if i >= bpp else 0
                p = a + b - c
                pa, pb, pc = abs(p - a), abs(p - b), abs(p - c)
                predict = (0, a, b, (a + b) >> 1,
                           a if pa <= pb and pa <= pc else b if pb <= pc else c)[kind]
                out.append((value - predict) & 255)
            raw += bytes([kind]) + bytes(out)
            previous = line

        def chunk(kind, body):
            return (struct.pack(">I", len(body)) + kind + body
                    + struct.pack(">I", zlib.crc32(kind + body) & 0xFFFFFFFF))
        (self.tmp / "c.png").write_bytes(
            b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", width, height, 8,
                                                              2, 0, 0, 0))
            + chunk(b"IDAT", zlib.compress(raw)) + chunk(b"IEND", b""))
        _, _, got = readers.read_png(self.tmp / "c.png")
        for y in range(height):
            for x in range(width):
                r, g, b = pixels[y][x]
                self.assertEqual(got[y][x], ((r & 255) * 299 + (g & 255) * 587
                                             + (b & 255) * 114) // 1000)

    def test_floor_plan_walls_are_merged_and_flipped(self):
        # 6 x 4 px: a wall along the top row and a column down the right side.
        rows = [bytes([0] * 6), bytes([255] * 5 + [0]), bytes([255] * 5 + [0]),
                bytes([255] * 5 + [0])]
        prisms = readers.image_to_prisms(rows, 0.5, 3.0)
        boxes = sorted((min(p[0] for p in poly), min(p[1] for p in poly),
                        max(p[0] for p in poly), max(p[1] for p in poly), z1)
                       for poly, z0, z1 in prisms)
        # the top row is the highest y: y 1.5..2.0, x 0..3; the column x 2.5..3, y 0..1.5
        self.assertEqual(boxes, [(0.0, 1.5, 3.0, 2.0, 3.0), (2.5, 0.0, 3.0, 1.5, 3.0)])

    def test_dxf_line_lwpolyline_polyline(self):
        def pairs(*items):
            return "\n".join(f"{code}\n{value}" for code, value in items) + "\n"
        text = pairs((0, "SECTION"), (2, "ENTITIES"),
                     (0, "LINE"), (8, "0"), (10, 0), (20, 0), (30, 0), (11, 10), (21, 0),
                     (31, 0),
                     (0, "LWPOLYLINE"), (90, 4), (70, 1), (10, 0), (20, 0), (10, 4), (20, 0),
                     (10, 4), (20, 3), (10, 0), (20, 3),
                     (0, "POLYLINE"), (70, 0), (0, "VERTEX"), (10, 0), (20, 5),
                     (0, "VERTEX"), (10, 2), (20, 5), (0, "SEQEND"),
                     (0, "CIRCLE"), (10, 1), (20, 1), (40, 2),
                     (0, "ENDSEC"), (0, "EOF"))
        (self.tmp / "p.dxf").write_text(text)
        model = read_model(self.tmp / "p.dxf", wall_height=2.5, wall_thickness=0.2)
        self.assertEqual(len(model.prisms), 1 + 4 + 1)       # line, closed box, polyline
        self.assertTrue(any("CIRCLE" in n for n in model.notes))
        self.assertTrue(all(z1 == 2.5 for _, _, z1 in model.prisms))
        longest = max(model.prisms, key=lambda p: max(x for x, _ in p[0]))
        xs = [x for x, _ in longest[0]]
        self.assertAlmostEqual(max(xs) - min(xs), 10.2)     # the line plus half a wall each end

    def test_ifc_without_ifcopenshell_says_so(self):
        try:
            import ifcopenshell  # noqa: F401
            self.skipTest("IfcOpenShell is installed")
        except ImportError:
            pass
        (self.tmp / "b.ifc").write_text("ISO-10303-21;")
        with self.assertRaises(ImportFailure) as caught:
            read_model(self.tmp / "b.ifc")
        self.assertIn("IfcOpenShell", str(caught.exception))
        self.assertIn("not installed", str(caught.exception))

    def test_unknown_type(self):
        with self.assertRaises(ImportFailure):
            read_model(self.tmp / "x.xyz")


class TestVoxelizer(unittest.TestCase):
    def grid(self, lo, hi, cell=1.0):
        return voxelize.grid_for(lo, hi, cell)

    def solid(self, grid):
        nx, ny, nz = grid.shape
        return {(i, j, k) for i in range(nx) for j in range(ny) for k in range(nz)
                if grid.solid[(i * ny + j) * nz + k]}

    def test_a_single_triangle_marks_the_cells_it_crosses(self):
        grid = self.grid((0, 0, 0), (4, 4, 4))
        voxelize.add_triangles(grid, [((0.2, 0.2, 0.5), (3.8, 0.2, 0.5), (0.2, 3.8, 0.5))])
        cells = self.solid(grid)
        self.assertTrue(all(k == 0 for _, _, k in cells))
        self.assertIn((0, 0, 0), cells)
        self.assertIn((3, 0, 0), cells)
        self.assertIn((0, 3, 0), cells)
        self.assertNotIn((3, 3, 0), cells)                  # beyond the hypotenuse

    def test_surface_on_a_cell_boundary_belongs_to_the_upper_cell_only(self):
        grid = self.grid((0, 0, 0), (4, 4, 4))
        voxelize.add_triangles(grid, [((0, 0, 2), (4, 0, 2), (0, 4, 2)),
                                      ((4, 0, 2), (4, 4, 2), (0, 4, 2))])
        self.assertEqual({k for _, _, k in self.solid(grid)}, {2})

    def test_box_mesh_is_a_hollow_shell_and_fill_makes_it_solid(self):
        grid = self.grid((0, 0, 0), (8, 8, 8))
        voxelize.add_triangles(grid, box_triangles(1, 1, 1, 7, 7, 7))
        shell = grid.count()
        self.assertNotIn((4, 4, 4), self.solid(grid))
        self.assertIn((1, 4, 4), self.solid(grid))
        filled = voxelize.fill_enclosed(grid)
        self.assertGreater(filled, 0)
        self.assertIn((4, 4, 4), self.solid(grid))
        self.assertEqual(grid.count(), shell + filled)

    def test_an_open_box_does_not_fill(self):
        grid = self.grid((0, 0, 0), (8, 8, 8))
        tris = [t for t in box_triangles(1, 1, 1, 7, 7, 7)
                if not all(p[2] == 7 for p in t)]            # no lid
        voxelize.add_triangles(grid, tris)
        self.assertEqual(voxelize.fill_enclosed(grid), 0)

    def test_prisms_fill_exactly_the_covered_cells(self):
        grid = self.grid((0, 0, 0), (6, 6, 6))
        voxelize.add_prisms(grid, [([(1, 1), (3, 1), (3, 2), (1, 2)], 0.0, 3.0)])
        self.assertEqual(self.solid(grid), {(i, 1, k) for i in (1, 2) for k in range(3)})

    def test_a_thin_wall_still_takes_a_cell(self):
        grid = self.grid((0, 0, 0), (6, 6, 6))
        voxelize.add_prisms(grid, [([(1, 2.4), (4, 2.4), (4, 2.6), (1, 2.6)], 0.0, 2.0)])
        self.assertEqual(len(self.solid(grid)), 3 * 2)

    def test_bits_pack_like_the_engine(self):
        grid = self.grid((0, 0, 0), (5, 3, 4))
        voxelize.add_triangles(grid, box_triangles(0.5, 0.5, 0.5, 4.5, 2.5, 3.5))
        voxelize.add_prisms(grid, [([(0.1, 0.1), (1.9, 0.1), (1.9, 0.9), (0.1, 0.9)], 0, 2)])
        self.assertEqual(grid.pack(), pack_voxels(grid.shape, self.solid(grid)))

    def test_a_huge_grid_fails_before_it_is_built(self):
        with self.assertRaises(ImportFailure) as caught:
            voxelize.grid_for((0, 0, 0), (1000, 1000, 100), 0.1, max_cells=1_000_000)
        self.assertIn("cells", str(caught.exception))
        self.assertIn("--max-cells", str(caught.exception))


class TestPlacing(unittest.TestCase):
    def test_y_up_is_turned_to_z_and_the_ground_to_zero(self):
        model = readers.Model(triangles=[((0, 5, 0), (1, 5, 0), (0, 6, 0)),
                                         ((0, 5, 0), (0, 7, 0), (0, 5, -2))], up="y")
        tris, _, size, _ = place(model, margin=2.0)
        z = [p[2] for t in tris for p in t]
        self.assertAlmostEqual(min(z), 0.0)
        ys = [p[1] for t in tris for p in t]
        self.assertAlmostEqual(min(ys), 2.0)                # margin
        self.assertGreaterEqual(size[2], 12)

    def test_fit_and_too_big(self):
        model = readers.Model(triangles=box_triangles(0, 0, 0, 100, 50, 10))
        tris, _, size, notes = place(model, fit=True, size=(30, 20, 10), margin=2.0)
        xs = [p[0] for t in tris for p in t]
        self.assertLessEqual(max(xs), 28.0 + 1e-6)
        self.assertEqual(size, (30.0, 20.0, 10.0))
        self.assertTrue(notes)
        with self.assertRaises(ImportFailure):
            place(model, size=(30, 20, 10))

    def test_prism_visual_is_closed(self):
        tris = prism_triangles([(0, 0), (2, 0), (2, 1), (0, 1)], 0, 3)
        self.assertEqual(len(tris), 2 + 2 + 8)


class TestWorldFile(Temp):
    def build(self, **kw):
        model = readers.Model(triangles=box_triangles(0, 0, 0, 6, 2, 3))
        return build_world(model, "test-room", cell=0.5, margin=4.0, **kw)

    def test_build_validates_and_round_trips(self):
        world, report, grid = self.build()
        check_world(world)
        write_world(self.tmp / "w.json", world)
        again = json.loads((self.tmp / "w.json").read_text())
        self.assertEqual(again, world)
        nx, ny, nz = report["grid"]
        self.assertEqual(nx * ny * nz, report["cells"])
        self.assertEqual(world["collision"]["voxels"]["nx"], nx)
        self.assertEqual(base64.b64decode(world["collision"]["voxels"]["bits"]), grid.pack())
        self.assertGreater(report["solid"], 0)
        self.assertEqual(len(world["visual"]["meshes"][0]["indices"]) // 3, 12)

    def test_no_visual(self):
        world, _, _ = self.build(visual=False)
        self.assertNotIn("visual", world)
        check_world(world)

    def test_a_broken_world_is_refused(self):
        world, _, _ = self.build()
        for mutate, word in (
                (lambda w: w["collision"]["voxels"].__setitem__("bits", "AAAA"), "bytes"),
                (lambda w: w["collision"]["voxels"].__setitem__("bits", "!!"), "base64"),
                (lambda w: w.__setitem__("size", {"width": 0, "height": 5}), "size"),
                (lambda w: w.__setitem__("sizee", {}), "sizee"),
                (lambda w: w["visual"]["meshes"][0]["indices"].__setitem__(0, 9999), "index"),
                (lambda w: w.__setitem__("format", 2), "format")):
            bad = copy.deepcopy(world)
            mutate(bad)
            with self.assertRaises(ScenarioError, msg=word) as caught:
                check_world(bad)
            self.assertIn(word, str(caught.exception))

    def scenario(self, world_path, **changes):
        sc = {"format": 1, "name": "world-file-test", "model": 3, "time_limit": 30,
              "world": {"file": str(world_path), "ceiling": 12},
              "drone_types": {"quad": {
                  "radius": 0.3, "max_speed": 5, "max_accel": 4, "response_time": 0.2,
                  "baro_noise": 0, "baro_drift": 0,
                  "sensors": {"position_noise": 0, "velocity_noise": 0,
                              "heading_noise": 0}}},
              "drones": [{"id": 0, "type": "quad", "x": 1.5, "y": 5, "z": 1.5}]}
        sc.update(changes)
        return sc

    def test_scenario_resolves_size_prisms_and_hash(self):
        world, _, _ = self.build()
        world["collision"]["prisms"] = [{"type": "rect", "x": 1, "y": 1, "w": 1, "h": 1,
                                         "z0": 0, "z1": 2}]
        write_world(self.tmp / "w.json", world)
        sc = self.scenario(self.tmp / "w.json",
                           obstacles=[{"type": "rect", "x": 20, "y": 1, "w": 1, "h": 1}])
        validate_scenario(sc)
        out = resolve_scenario(sc)
        self.assertIsNot(out, sc)
        self.assertNotIn("width", sc["world"])               # the input is not changed
        self.assertEqual(out["world"]["width"], world["size"]["width"])
        self.assertEqual(out["world"]["ceiling"], 12)         # the scenario's own wins
        self.assertEqual([o["x"] for o in out["obstacles"]], [1, 20])   # file's first
        self.assertEqual(len(out["world"]["_sha256"]), 64)
        self.assertIs(resolve_scenario(out), out)             # applying twice changes nothing
        validate_scenario(out)
        self.assertIsNotNone(voxel_grid(out))

    def test_inline_world_is_untouched(self):
        sc = self.scenario("unused")
        sc["world"] = {"width": 30, "height": 20}
        self.assertIs(resolve_scenario(sc), sc)
        self.assertIsNone(voxel_grid(sc))

    def test_world_file_errors(self):
        with self.assertRaises(ScenarioError):
            resolve_scenario(self.scenario(self.tmp / "missing.json"))
        world, _, _ = self.build()
        write_world(self.tmp / "w.json", world)
        with self.assertRaises(ScenarioError) as caught:      # voxels need model 3
            resolve_scenario(self.scenario(self.tmp / "w.json", model=2))
        self.assertIn("model", str(caught.exception))

    def test_flying_into_an_imported_wall_crashes_and_the_run_records_the_world(self):
        world, _, _ = self.build()          # a box 6 x 2 x 3 m at (4, 4)
        write_world(self.tmp / "w.json", world)

        class East(DroneController):
            def step(self, obs):
                return Command.velocity(3, 0, 0)
        sc = self.scenario(self.tmp / "w.json", drones=[
            {"id": 0, "type": "quad", "x": 1.5, "y": 5, "z": 1.5}])
        result = run(sc, East, 0, engine=CEngine(), runs_dir=self.tmp / "runs")
        self.assertEqual(result.metrics["collisions"], 1)
        run_folder = result.path
        self.assertTrue((run_folder / "world.json").exists())
        meta = json.loads((run_folder / "meta.json").read_text(encoding="utf-8"))
        self.assertTrue(meta["scenario"]["world"]["_resolved"])
        self.assertEqual(json.loads((run_folder / "world.json").read_text()), world)
        # The same drone above the wall (z 4 m > the box's 3 m) flies over it.
        high = self.scenario(self.tmp / "w.json", time_limit=3.5, drones=[
            {"id": 0, "type": "quad", "x": 1.5, "y": 5, "z": 5.0}])
        over = run(high, East, 0, engine=CEngine(), runs_dir=self.tmp / "runs")
        self.assertEqual(over.metrics["collisions"], 0)

    def test_engine_reports_a_wall_hit_as_an_obstacle(self):
        world, _, _ = self.build()
        write_world(self.tmp / "w.json", world)
        with CEngine().create(self.scenario(self.tmp / "w.json")) as w:
            for _ in range(600):
                w.step({0: Command.velocity(3, 0, 0)})
                if w.done():
                    break
            self.assertEqual(w.truth()[0].status, DRONE_CRASHED)
            hits = [e for e in w.events() if e.type == EV_COLLISION]
            self.assertEqual([e.value for e in hits], [HIT_OBSTACLE])


class TestSamples(unittest.TestCase):
    """The committed proof inputs, worlds and scenarios agree with each other."""

    def test_shipped_worlds_validate(self):
        files = sorted((ROOT / "worlds").glob("*.json"))
        self.assertGreaterEqual(len(files), 2)
        for f in files:
            with self.subTest(f.name):
                check_world(json.loads(f.read_text(encoding="utf-8")), f.name)

    def test_shipped_world_scenarios_validate_and_resolve(self):
        for name in ("hollow-building", "floorplan"):
            with self.subTest(name):
                sc = load_scenario(ROOT / "scenarios" / "3d" / f"{name}.json")
                out = resolve_scenario(sc)
                self.assertTrue(out["world"]["_resolved"])
                self.assertIsNotNone(voxel_grid(out))

    def test_world_files_are_what_the_importer_makes_of_the_samples(self):
        for source, name, options in (
                ("hollow-building.obj", "hollow-building", {}),
                ("floorplan.png", "floorplan", {"pixel_size": 0.25})):
            with self.subTest(name):
                model = read_model(SAMPLES / source, **options)
                world, _, _ = build_world(model, name, 0.5, source=source)
                shipped = json.loads((ROOT / "worlds" / f"{name}.json")
                                     .read_text(encoding="utf-8"))
                self.assertEqual(world, shipped)

    def test_a_flight_through_each_imported_world(self):
        from crossing_3d import NaiveHold
        with tempfile.TemporaryDirectory() as runs:
            for name in ("hollow-building", "floorplan"):
                with self.subTest(name):
                    sc = load_scenario(ROOT / "scenarios" / "3d" / f"{name}.json")
                    result = run(sc, NaiveHold, 0, engine=CEngine(), runs_dir=runs,
                                 record=False)
                    self.assertEqual(result.verdict, "pass", result.metrics["failed_rules"])
                    self.assertEqual(result.metrics["collisions"], 0)
                    self.assertEqual(result.metrics["waypoints_reached"],
                                     result.metrics["waypoints_total"])

    def test_straight_through_the_walls_crashes(self):
        from crossing_3d import NaiveHold
        with tempfile.TemporaryDirectory() as runs:
            for name in ("hollow-building", "floorplan"):
                with self.subTest(name):
                    sc = load_scenario(ROOT / "scenarios" / "3d" / f"{name}.json")
                    sc["mission"]["waypoints"] = sc["mission"]["waypoints"][-1:]
                    result = run(sc, NaiveHold, 0, engine=CEngine(), runs_dir=runs,
                                 record=False)
                    self.assertEqual(result.metrics["collisions"], 1)

    def test_make_scenario_routes_through_the_doors(self):
        model = read_model(SAMPLES / "hollow-building.obj")
        world, _, grid = build_world(model, "hollow-building", 0.5)
        sc = make_scenario(world, grid, "x", "worlds/hollow-building.json",
                           start=(3, 11), goal=(37, 8))
        validate_scenario(sc)
        points = [(d["x"], d["y"]) for d in sc["drones"]] + [
            (w["x"], w["y"]) for w in sc["mission"]["waypoints"]]
        self.assertLess(points[0][0], 5)
        self.assertGreater(points[-1][0], 35)
        with self.assertRaises(ImportFailure):
            make_scenario(world, grid, "x", "w.json", start=(3, 11))   # a goal is missing
        with self.assertRaises(ImportFailure):
            make_scenario(world, grid, "Bad Name", "w.json")


if __name__ == "__main__":
    unittest.main()
