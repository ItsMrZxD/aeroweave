"""Readers for the world importer (docs/p2-spec.md, P2c). Python standard library only.

Each reader returns a `Model`: `triangles` (the surface of a mesh, each a tuple of
three (x, y, z) points) and/or `prisms` (convex footprints pulled up, each
(polygon [(x, y), ...], z0, z1), which the voxelizer fills solid). `up` says which axis
points up in the file's own frame ("z" or "y"); the placement step turns it to z.

Supported:  STL (binary + ASCII), OBJ, glTF / GLB (triangles, node transforms; no
Draco, no sparse accessors), PNG floor plans (walls from dark pixels), DXF (ASCII;
LINE, LWPOLYLINE, POLYLINE walls), IFC only when IfcOpenShell is importable.
Later: BMP/JPEG floor plans (PNG only for now), binary DXF, DXF arcs and blocks,
glTF cameras/animations/morph targets, IFC without IfcOpenShell.
"""

import json
import math
import re
import struct
import zlib
from dataclasses import dataclass, field
from pathlib import Path


class ImportFailure(Exception):
    """The input cannot be read, or is too big or empty to use. The message is for
    the user."""


@dataclass
class Model:
    triangles: list = field(default_factory=list)
    prisms: list = field(default_factory=list)
    up: str = "z"
    notes: list = field(default_factory=list)


# --- STL -------------------------------------------------------------------------

def read_stl(path):
    data = Path(path).read_bytes()
    triangles = []
    count = struct.unpack_from("<I", data, 80)[0] if len(data) >= 84 else -1
    if count >= 0 and len(data) == 84 + 50 * count:                  # binary
        for k in range(count):
            f = struct.unpack_from("<12fH", data, 84 + 50 * k)
            triangles.append(((f[3], f[4], f[5]), (f[6], f[7], f[8]), (f[9], f[10], f[11])))
        return Model(triangles)
    text = data.decode("ascii", errors="replace")
    if not text.lstrip().lower().startswith("solid"):
        raise ImportFailure(f"{path}: not an STL file (not ASCII 'solid', and the "
                            "size does not fit a binary STL)")
    points = [(float(a), float(b), float(c)) for a, b, c in re.findall(
        r"vertex\s+(\S+)\s+(\S+)\s+(\S+)", text, re.I)]
    if len(points) % 3:
        raise ImportFailure(f"{path}: ASCII STL with a facet that is not a triangle")
    for k in range(0, len(points), 3):
        triangles.append((points[k], points[k + 1], points[k + 2]))
    return Model(triangles)


# --- OBJ -------------------------------------------------------------------------

def read_obj(path):
    vertices, triangles = [], []
    for number, line in enumerate(Path(path).read_text(encoding="utf-8",
                                                       errors="replace").splitlines(), 1):
        parts = line.split()
        if not parts:
            continue
        if parts[0] == "v" and len(parts) >= 4:
            vertices.append((float(parts[1]), float(parts[2]), float(parts[3])))
        elif parts[0] == "f" and len(parts) >= 4:
            ring = []
            for item in parts[1:]:
                index = int(item.split("/")[0])
                index = index - 1 if index > 0 else len(vertices) + index
                if not 0 <= index < len(vertices):
                    raise ImportFailure(f"{path}:{number}: face uses a vertex that "
                                        "does not exist")
                ring.append(vertices[index])
            for k in range(1, len(ring) - 1):                  # a fan for n-gons
                triangles.append((ring[0], ring[k], ring[k + 1]))
    return Model(triangles, up="y")           # OBJ files are mostly Y-up; --up overrides


# --- glTF / GLB ------------------------------------------------------------------

_COMPONENT = {5120: ("b", 1), 5121: ("B", 1), 5122: ("h", 2), 5123: ("H", 2),
              5125: ("I", 4), 5126: ("f", 4)}
_WIDTH = {"SCALAR": 1, "VEC2": 2, "VEC3": 3, "VEC4": 4}


def _matmul(a, b):                                   # 4x4, column-major lists
    return [sum(a[k * 4 + r] * b[c * 4 + k] for k in range(4))
            for c in range(4) for r in range(4)]


def _node_matrix(node):
    if "matrix" in node:
        return list(node["matrix"])
    x, y, z, w = node.get("rotation", (0, 0, 0, 1))
    sx, sy, sz = node.get("scale", (1, 1, 1))
    tx, ty, tz = node.get("translation", (0, 0, 0))
    return [(1 - 2 * (y * y + z * z)) * sx, (2 * (x * y + z * w)) * sx,
            (2 * (x * z - y * w)) * sx, 0,
            (2 * (x * y - z * w)) * sy, (1 - 2 * (x * x + z * z)) * sy,
            (2 * (y * z + x * w)) * sy, 0,
            (2 * (x * z + y * w)) * sz, (2 * (y * z - x * w)) * sz,
            (1 - 2 * (x * x + y * y)) * sz, 0, tx, ty, tz, 1]


def read_gltf(path):
    path = Path(path)
    data = path.read_bytes()
    chunks = []
    if data[:4] == b"glTF":                                        # GLB
        _, version, length = struct.unpack_from("<4sII", data, 0)
        if version != 2:
            raise ImportFailure(f"{path}: GLB version {version} (only 2 is read)")
        offset = 12
        while offset + 8 <= min(length, len(data)):
            size, kind = struct.unpack_from("<I4s", data, offset)
            chunks.append((kind, data[offset + 8: offset + 8 + size]))
            offset += 8 + size
        if not chunks or chunks[0][0] != b"JSON":
            raise ImportFailure(f"{path}: GLB without a JSON chunk")
        document = json.loads(chunks[0][1].decode("utf-8"))
        glb_binary = next((c for k, c in chunks[1:] if k.startswith(b"BIN")), None)
    else:
        document = json.loads(data.decode("utf-8-sig"))
        glb_binary = None
    for name in document.get("extensionsRequired", ()):
        raise ImportFailure(f"{path}: needs the glTF extension {name}, which is not "
                            "read (later)")

    buffers = []
    for k, entry in enumerate(document.get("buffers", ())):
        uri = entry.get("uri")
        if uri is None:
            if glb_binary is None:
                raise ImportFailure(f"{path}: buffer {k} has no data")
            buffers.append(glb_binary)
        elif uri.startswith("data:"):
            import base64
            buffers.append(base64.b64decode(uri.split(",", 1)[1]))
        else:
            from urllib.parse import unquote
            buffers.append((path.parent / unquote(uri)).read_bytes())

    def read_accessor(index):
        accessor = document["accessors"][index]
        if "sparse" in accessor:
            raise ImportFailure(f"{path}: sparse accessors are not read (later)")
        code, size = _COMPONENT[accessor["componentType"]]
        width = _WIDTH[accessor["type"]]
        view = document["bufferViews"][accessor["bufferView"]]
        stride = view.get("byteStride") or size * width
        base = view.get("byteOffset", 0) + accessor.get("byteOffset", 0)
        raw = buffers[view["buffer"]]
        fmt = "<" + code * width
        return [struct.unpack_from(fmt, raw, base + i * stride)
                for i in range(accessor["count"])], accessor

    triangles = []
    skipped = set()

    def add_mesh(mesh, matrix):
        for primitive in mesh.get("primitives", ()):
            mode = primitive.get("mode", 4)
            if mode != 4:
                skipped.add(mode)
                continue
            if "POSITION" not in primitive["attributes"]:
                continue
            if "extensions" in primitive:
                raise ImportFailure(f"{path}: a primitive uses extensions (Draco and "
                                    "the like are not read, later)")
            positions, accessor = read_accessor(primitive["attributes"]["POSITION"])
            if accessor["componentType"] != 5126:
                raise ImportFailure(f"{path}: positions that are not float32 "
                                    "(quantized) are not read (later)")
            m = matrix
            world = [(m[0] * x + m[4] * y + m[8] * z + m[12],
                      m[1] * x + m[5] * y + m[9] * z + m[13],
                      m[2] * x + m[6] * y + m[10] * z + m[14]) for x, y, z in positions]
            if "indices" in primitive:
                flat = [i[0] for i in read_accessor(primitive["indices"])[0]]
            else:
                flat = list(range(len(world)))
            for k in range(0, len(flat) - 2, 3):
                triangles.append((world[flat[k]], world[flat[k + 1]], world[flat[k + 2]]))

    nodes = document.get("nodes", [])
    identity = [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1]

    def walk(index, parent, depth=0):
        if depth > 64:
            raise ImportFailure(f"{path}: node tree too deep")
        node = nodes[index]
        matrix = _matmul(parent, _node_matrix(node))
        if "mesh" in node:
            add_mesh(document["meshes"][node["mesh"]], matrix)
        for child in node.get("children", ()):
            walk(child, matrix, depth + 1)

    if nodes:
        scene = document.get("scenes", [{"nodes": range(len(nodes))}])[
            document.get("scene", 0)]
        for root in scene.get("nodes", ()):
            walk(root, identity)
    else:
        for mesh in document.get("meshes", ()):
            add_mesh(mesh, identity)
    model = Model(triangles, up="y")                          # glTF is Y-up by definition
    if skipped:
        model.notes.append(f"skipped primitives with draw mode(s) {sorted(skipped)} "
                           "(only triangle lists are read)")
    return model


# --- PNG floor plans -------------------------------------------------------------

_SAMPLES = {0: 1, 2: 3, 3: 1, 4: 2, 6: 4}


def read_png(path):
    """(width, height, rows) with rows[y][x] = 0..255 brightness (top row first;
    transparent pixels count as white). 8/16-bit grey, RGB, palette, grey+alpha and
    RGBA, and 1/2/4-bit grey and palette; not interlaced."""
    data = Path(path).read_bytes()
    if data[:8] != b"\x89PNG\r\n\x1a\n":
        raise ImportFailure(f"{path}: not a PNG file")
    offset, header, palette, transparency, idat = 8, None, None, None, []
    while offset + 8 <= len(data):
        size, kind = struct.unpack_from(">I4s", data, offset)
        body = data[offset + 8: offset + 8 + size]
        offset += 12 + size
        if kind == b"IHDR":
            header = struct.unpack(">IIBBBBB", body)
        elif kind == b"PLTE":
            palette = [tuple(body[i:i + 3]) for i in range(0, len(body) - 2, 3)]
        elif kind == b"tRNS":
            transparency = body
        elif kind == b"IDAT":
            idat.append(body)
        elif kind == b"IEND":
            break
    if header is None or not idat:
        raise ImportFailure(f"{path}: damaged PNG")
    width, height, depth, color, _, _, interlace = header
    if interlace:
        raise ImportFailure(f"{path}: interlaced PNG is not read (save it without "
                            "interlacing)")
    if color not in _SAMPLES or depth not in (1, 2, 4, 8, 16) or (
            depth < 8 and color not in (0, 3)) or (depth == 16 and color == 3):
        raise ImportFailure(f"{path}: PNG colour type {color} at {depth} bits is not read")
    if color == 3 and palette is None:
        raise ImportFailure(f"{path}: palette PNG without a palette")
    if width * height > 40_000_000:
        raise ImportFailure(f"{path}: {width}x{height} pixels is too big for a floor plan")
    samples = _SAMPLES[color]
    bits = samples * depth
    stride = (width * bits + 7) // 8
    pixel = max(1, bits // 8)                    # bytes per pixel for the filters
    raw = zlib.decompress(b"".join(idat))
    if len(raw) < (stride + 1) * height:
        raise ImportFailure(f"{path}: PNG data is too short")
    previous = bytearray(stride)
    rows = []
    for y in range(height):
        start = y * (stride + 1)
        kind = raw[start]
        line = bytearray(raw[start + 1: start + 1 + stride])
        if kind == 1:
            for i in range(pixel, stride):
                line[i] = (line[i] + line[i - pixel]) & 255
        elif kind == 2:
            for i in range(stride):
                line[i] = (line[i] + previous[i]) & 255
        elif kind == 3:
            for i in range(stride):
                left = line[i - pixel] if i >= pixel else 0
                line[i] = (line[i] + ((left + previous[i]) >> 1)) & 255
        elif kind == 4:
            for i in range(stride):
                a = line[i - pixel] if i >= pixel else 0
                b = previous[i]
                c = previous[i - pixel] if i >= pixel else 0
                p = a + b - c
                pa, pb, pc = abs(p - a), abs(p - b), abs(p - c)
                line[i] = (line[i] + (a if pa <= pb and pa <= pc else
                                      b if pb <= pc else c)) & 255
        elif kind != 0:
            raise ImportFailure(f"{path}: PNG filter {kind}")
        previous = line
        rows.append(_to_brightness(line, width, depth, color, palette, transparency))
    return width, height, rows


def _to_brightness(line, width, depth, color, palette, transparency):
    out = bytearray(width)
    if depth < 8:                                               # grey or palette
        mask = (1 << depth) - 1
        for x in range(width):
            value = (line[(x * depth) >> 3] >> (8 - depth - ((x * depth) & 7))) & mask
            out[x] = _pixel_brightness(value, depth, color, palette, transparency)
        return out
    step = (depth // 8) * _SAMPLES[color]
    high = depth // 8                              # 16 bit: use the high byte
    for x in range(width):
        p = x * step
        if color == 0:
            out[x] = line[p]
        elif color == 3:
            out[x] = _pixel_brightness(line[p], 8, 3, palette, transparency)
        elif color == 2:
            out[x] = (line[p] * 299 + line[p + high] * 587 + line[p + 2 * high] * 114) // 1000
        elif color == 4:
            out[x] = line[p] if line[p + high] >= 128 else 255
        else:
            grey = (line[p] * 299 + line[p + high] * 587 + line[p + 2 * high] * 114) // 1000
            out[x] = grey if line[p + 3 * high] >= 128 else 255
    return out


def _pixel_brightness(value, depth, color, palette, transparency):
    if color == 0:
        return value * 255 // ((1 << depth) - 1)
    r, g, b = palette[value] if value < len(palette) else (255, 255, 255)
    if transparency is not None and value < len(transparency) and transparency[value] < 128:
        return 255
    return (r * 299 + g * 587 + b * 114) // 1000


def write_png(path, rows):
    """Write 8-bit greyscale rows (lists/bytes of 0..255, top row first) as a PNG."""
    height, width = len(rows), len(rows[0])
    raw = b"".join(b"\x00" + bytes(row) for row in rows)

    def chunk(kind, body):
        return (struct.pack(">I", len(body)) + kind + body
                + struct.pack(">I", zlib.crc32(kind + body) & 0xFFFFFFFF))
    Path(path).write_bytes(b"\x89PNG\r\n\x1a\n" + chunk(
        b"IHDR", struct.pack(">IIBBBBB", width, height, 8, 0, 0, 0, 0))
        + chunk(b"IDAT", zlib.compress(raw, 9)) + chunk(b"IEND", b""))


def image_to_prisms(rows, pixel_size, height, threshold=128):
    """Wall prisms from a floor-plan picture: pixels darker than `threshold` are
    wall, each pixel pixel_size metres wide, pulled up to `height`. Image row 0 is
    the top: it becomes the largest y. Runs of wall pixels are merged into as few
    rectangles as it takes."""
    rows_n = len(rows)
    open_runs = {}                       # (x0, x1) -> row where the rectangle began
    rectangles = []

    def close(key, until):
        rectangles.append((key[0], open_runs.pop(key), key[1], until))

    for y, row in enumerate(rows):
        runs, x = set(), 0
        while x < len(row):
            if row[x] < threshold:
                start = x
                while x < len(row) and row[x] < threshold:
                    x += 1
                runs.add((start, x))
            else:
                x += 1
        for key in [k for k in open_runs if k not in runs]:
            close(key, y)
        for key in runs:
            open_runs.setdefault(key, y)
    for key in list(open_runs):
        close(key, rows_n)
    prisms = []
    for x0, y0, x1, y1 in rectangles:
        # image rows y0..y1 -> world y (rows_n - y1)..(rows_n - y0)
        a, b = x0 * pixel_size, x1 * pixel_size
        c, d = (rows_n - y1) * pixel_size, (rows_n - y0) * pixel_size
        prisms.append(([(a, c), (b, c), (b, d), (a, d)], 0.0, float(height)))
    return prisms


def read_image(path, pixel_size=0.25, height=3.0, threshold=128):
    """A floor-plan picture (PNG) as wall prisms. Other picture formats: later."""
    if Path(path).suffix.lower() != ".png":
        raise ImportFailure(f"{path}: only PNG floor plans are read (BMP/JPEG: later)")
    width, rows_n, rows = read_png(path)
    model = Model(prisms=image_to_prisms(rows, pixel_size, height, threshold))
    if not model.prisms:
        raise ImportFailure(f"{path}: no pixel is darker than {threshold}, so there "
                            "are no walls")
    model.notes.append(f"floor plan {width}x{rows_n} px at {pixel_size} m/px = "
                       f"{width * pixel_size:g} x {rows_n * pixel_size:g} m")
    return model


# --- DXF -------------------------------------------------------------------------

def _dxf_pairs(path):
    text = Path(path).read_text(encoding="utf-8", errors="replace").splitlines()
    if len(text) < 2 or not text[0].strip().lstrip("-").isdigit():
        raise ImportFailure(f"{path}: not an ASCII DXF file (binary DXF: later)")
    for k in range(0, len(text) - 1, 2):
        try:
            yield int(text[k].strip()), text[k + 1].strip()
        except ValueError:
            raise ImportFailure(f"{path}: line {k + 1}: bad DXF group code") from None


def read_dxf(path, unit=1.0, thickness=0.3, height=3.0):
    """Walls from the LINE, LWPOLYLINE and POLYLINE entities of an ASCII DXF: each
    segment becomes a wall `thickness` wide and `height` high; coordinates times
    `unit` (0.001 for millimetres). Arcs, circles, blocks and 3D entities: later."""
    entities, section, current = [], None, None        # [(type, [(code, value), ...])]
    for code, value in _dxf_pairs(path):
        if code == 0:
            if current is not None:
                entities.append(current)
            current = None
            if value == "SECTION":
                section = "?"
            elif value == "ENDSEC":
                section = None
            elif section == "ENTITIES":
                current = (value, [])
        elif code == 2 and section == "?":
            section = value
        elif current is not None:
            current[1].append((code, value))

    def number(value):
        try:
            return float(value)
        except ValueError:
            return 0.0

    paths = []                                       # ([(x, y), ...], closed)
    skipped = set()
    poly = None                                      # an open POLYLINE: [points, closed]
    for kind, groups in entities:
        if poly is not None and kind == "VERTEX":
            x = next((number(v) for c, v in groups if c == 10), 0.0)
            y = next((number(v) for c, v in groups if c == 20), 0.0)
            poly[0].append((x, y))
            continue
        if poly is not None:                         # SEQEND or anything else ends it
            if len(poly[0]) >= 2:
                paths.append((poly[0], poly[1]))
            poly = None
        if kind == "LINE":
            first = {}
            for c, v in groups:
                first.setdefault(c, number(v))
            if {10, 20, 11, 21} <= first.keys():
                paths.append(([(first[10], first[20]), (first[11], first[21])], False))
        elif kind == "LWPOLYLINE":
            points, closed = [], False
            for c, v in groups:
                if c == 10:
                    points.append([number(v), 0.0])
                elif c == 20 and points:
                    points[-1][1] = number(v)
                elif c == 70:
                    closed = bool(int(number(v)) & 1)
            if len(points) >= 2:
                paths.append(([tuple(p) for p in points], closed))
        elif kind == "POLYLINE":
            flags = next((int(number(v)) for c, v in groups if c == 70), 0)
            poly = [[], bool(flags & 1)]
        elif kind not in ("SEQEND", "VERTEX"):
            skipped.add(kind)
    if poly is not None and len(poly[0]) >= 2:
        paths.append((poly[0], poly[1]))
    half = thickness / 2.0
    prisms = []
    for points, is_closed in paths:
        points = [(x * unit, y * unit) for x, y in points]
        pairs = list(zip(points, points[1:]))
        if is_closed and len(points) > 2:
            pairs.append((points[-1], points[0]))
        for (ax, ay), (bx, by) in pairs:
            length = math.hypot(bx - ax, by - ay)
            if length < 1e-9:
                continue
            nx, ny = -(by - ay) / length * half, (bx - ax) / length * half
            ex, ey = (bx - ax) / length * half, (by - ay) / length * half
            prisms.append(([(ax - ex + nx, ay - ey + ny), (bx + ex + nx, by + ey + ny),
                            (bx + ex - nx, by + ey - ny), (ax - ex - nx, ay - ey - ny)],
                           0.0, float(height)))
    if not prisms:
        raise ImportFailure(f"{path}: no LINE / LWPOLYLINE / POLYLINE walls found")
    model = Model(prisms=prisms)
    if skipped:
        model.notes.append(f"skipped DXF entities: {', '.join(sorted(skipped))} (later)")
    return model


# --- IFC (optional) --------------------------------------------------------------

def read_ifc(path):
    try:
        import ifcopenshell
        import ifcopenshell.geom
    except ImportError:
        raise ImportFailure("IFC needs IfcOpenShell (not installed). It is not "
                            "bundled on purpose (AEROWEAVE has no dependencies): export "
                            "the building as OBJ, STL or glTF from your CAD tool, or "
                            "install IfcOpenShell yourself.") from None
    # Untested here (IfcOpenShell is not installed on the development machine).
    settings = ifcopenshell.geom.settings()
    settings.set(settings.USE_WORLD_COORDS, True)
    model = Model(up="z")
    for product in ifcopenshell.open(str(path)).by_type("IfcProduct"):
        if not getattr(product, "Representation", None):
            continue
        try:
            geometry = ifcopenshell.geom.create_shape(settings, product).geometry
        except Exception:                                  # a product with no shape
            continue
        v, f = geometry.verts, geometry.faces
        for k in range(0, len(f) - 2, 3):
            model.triangles.append(tuple(
                (v[3 * f[k + j]], v[3 * f[k + j] + 1], v[3 * f[k + j] + 2])
                for j in range(3)))
    return model


# --- by file name ----------------------------------------------------------------

READERS = {".stl": "stl", ".obj": "obj", ".gltf": "gltf", ".glb": "gltf", ".png": "image",
           ".dxf": "dxf", ".ifc": "ifc"}


def read_model(path, kind=None, pixel_size=0.25, wall_height=3.0, threshold=128,
               unit=1.0, wall_thickness=0.3):
    """Read any supported file into a Model. kind: a READERS value, else by suffix."""
    kind = kind or READERS.get(Path(path).suffix.lower())
    if kind is None:
        raise ImportFailure(f"{path}: unknown file type; supported: "
                            f"{', '.join(sorted(READERS))}")
    if kind == "stl":
        return read_stl(path)
    if kind == "obj":
        return read_obj(path)
    if kind == "gltf":
        return read_gltf(path)
    if kind == "image":
        return read_image(path, pixel_size, wall_height, threshold)
    if kind == "dxf":
        return read_dxf(path, unit, wall_thickness, wall_height)
    if kind == "ifc":
        return read_ifc(path)
    raise ImportFailure(f"unknown reader {kind!r}")
