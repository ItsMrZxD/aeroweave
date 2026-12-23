"""World files (docs/guide.md): `worlds/<name>.json`, a world a scenario can point at.

    "world": {"file": "worlds/maze.json", "ceiling": 20}

A world file holds the world's size, `collision` geometry (prisms, as inline obstacles
are, and/or a voxel occupancy grid) and `visual` meshes for the viewer. The engine
never reads `visual`.

resolve_scenario() turns such a scenario into one the engine understands: the size
fills in what the scenario's own world leaves out, the file's prisms come before the
scenario's own obstacles, and `_resolved` / `_sha256` (comment keys) are added to the
world. voxel_grid() gives the voxel grid for World.set_voxels(); CEngine.create() does
both. A scenario with no `world.file` is returned as it is, so the inline path is
byte-identical to before.

Voxel bits: bit n = (ix * ny + iy) * nz + iz, least significant bit first, 1 = solid
(engine.pack_voxels), base64 in the file.
"""

import base64
import copy
import hashlib
import json
from pathlib import Path

from .engine import EngineError
from .models import is_3d
from .scenario import ScenarioError, validate_world_file

FORMAT = 1
MAX_CELLS = 1 << 31         # a grid bigger than this is refused (256 MiB of bits)
_REPO = Path(__file__).resolve().parents[2]
_cache = {}


def find_world_file(name):
    """The path of a world file: as given if it exists (absolute, or from the
    working folder), else from the repository root. Raises ScenarioError."""
    path = Path(name)
    if path.is_absolute() or path.exists():
        found = path
    else:
        found = _REPO / path
    if not found.is_file():
        raise ScenarioError(f"world.file {str(name)!r}: no such world file "
                            f"(looked in the working folder and {_REPO})")
    return found


def load_world_file(name):
    """(world dict, sha256 of the file) for a world file; checked, and cached while
    the file does not change. Do not modify the dict."""
    path = find_world_file(name)
    stat = path.stat()
    key = (str(path.resolve()), stat.st_mtime_ns, stat.st_size)
    if key not in _cache:
        raw = path.read_bytes()
        try:
            world = json.loads(raw.decode("utf-8-sig"))
        except ValueError as error:
            raise ScenarioError(f"world file {str(name)!r} is not JSON: {error}") from None
        check_world(world, str(name))
        if len(_cache) > 8:
            _cache.clear()
        _cache[key] = (world, hashlib.sha256(raw).hexdigest())
    return _cache[key]


def check_world(world, label="world file"):
    """Raise ScenarioError if a world file's content is wrong (keys, sizes, bits)."""
    def fail(what):
        raise ScenarioError(f"{label}: {what}")
    validate_world_file(world)
    if world.get("format", FORMAT) != FORMAT:
        fail(f"format {world['format']!r} is not supported (this reads {FORMAT})")
    size = world.get("size")
    if not isinstance(size, dict) or not size.get("width") or not size.get("height"):
        fail('"size" with a width and a height above 0 is required')
    for k, mesh in enumerate(world.get("visual", {}).get("meshes", ())):
        if "vertices" not in mesh and "file" not in mesh:
            fail(f"visual.meshes[{k}] needs vertices and indices (or a file, which "
                 "the viewer does not read yet)")
        vertices, indices = mesh.get("vertices", []), mesh.get("indices", [])
        if len(vertices) % 3 or len(indices) % 3:
            fail(f"visual.meshes[{k}]: vertices and indices come in threes")
        if indices and (min(indices) < 0 or max(indices) >= len(vertices) // 3
                        or any(type(i) is not int for i in indices)):
            fail(f"visual.meshes[{k}]: an index is not a vertex")
    grid = world.get("collision", {}).get("voxels")
    if grid is not None:
        cells = grid["nx"] * grid["ny"] * grid["nz"]
        if grid["cell"] <= 0:
            fail("collision.voxels.cell must be above 0")
        if cells > MAX_CELLS:
            fail(f"collision.voxels is {cells} cells, over the limit of {MAX_CELLS}")
        try:
            raw = base64.b64decode(grid["bits"], validate=True)
        except ValueError:
            fail("collision.voxels.bits is not base64")
        if len(raw) != (cells + 7) // 8:
            fail(f"collision.voxels.bits is {len(raw)} bytes, "
                 f"{(cells + 7) // 8} needed for {cells} cells")


def resolve_scenario(scenario):
    """The scenario with its world file (if it has one) applied; see the module
    text. The same scenario again if there is no `world.file` or it is applied
    already; otherwise a new dict. Raises ScenarioError."""
    world = scenario.get("world") if isinstance(scenario, dict) else None
    if not isinstance(world, dict) or "file" not in world or world.get("_resolved"):
        return scenario
    data, digest = load_world_file(world["file"])
    out = copy.deepcopy(scenario)
    own = out["world"]
    size = data["size"]
    for key in ("width", "height", "ceiling"):
        if key not in own and key in size:
            own[key] = size[key]
    collision = data.get("collision", {})
    if collision.get("voxels") is not None and not is_3d(out):
        raise ScenarioError('world.file has voxels, which only "model": 3 or 4 flies')
    out["obstacles"] = (copy.deepcopy(collision.get("prisms", []))
                        + list(out.get("obstacles", [])))
    own["_resolved"] = True
    own["_sha256"] = digest
    return out


def voxel_grid(scenario):
    """(origin, cell, shape, bits) for World.set_voxels() from the scenario's world
    file, or None if it has no file or the file has no voxels."""
    world = scenario.get("world") if isinstance(scenario, dict) else None
    if not isinstance(world, dict) or "file" not in world:
        return None
    grid = load_world_file(world["file"])[0].get("collision", {}).get("voxels")
    if grid is None:
        return None
    return (tuple(grid["origin"]), grid["cell"], (grid["nx"], grid["ny"], grid["nz"]),
            base64.b64decode(grid["bits"]))


def world_for_viewer(scenario):
    """The world file's content for the run folder's world.json (the viewer reads
    `visual` and `collision.voxels` from it), or None without a world file."""
    world = scenario.get("world") if isinstance(scenario, dict) else None
    if not isinstance(world, dict) or "file" not in world:
        return None
    return load_world_file(world["file"])[0]


def encode_bits(raw):
    """Base64 text of packed voxel bits (engine.pack_voxels)."""
    return base64.b64encode(raw).decode("ascii")


__all__ = ["FORMAT", "EngineError", "find_world_file", "load_world_file", "check_world",
           "resolve_scenario", "voxel_grid", "world_for_viewer", "encode_bits"]
