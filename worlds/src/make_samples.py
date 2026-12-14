"""Makes the two small synthetic inputs of the P2c import proof (invented here, no
real place; standard library only):

    worlds/src/hollow-building.obj   a hollow building from boxes (Y-up, like most OBJ)
    worlds/src/floorplan.png         a hand-drawn floor plan, 160 x 100 px

    python worlds/src/make_samples.py

Then:
    python tools/import_world.py worlds/src/hollow-building.obj -o worlds/hollow-building.json --scenario scenarios/3d/hollow-building.json
    python tools/import_world.py worlds/src/floorplan.png -o worlds/floorplan.json --pixel-size 0.25 --scenario scenarios/3d/floorplan.json
"""

import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1] / "tools"))

from worldimport.readers import write_png  # noqa: E402


def box(x0, y0, z0, x1, y1, z1):
    """Twelve outward-facing triangles of a box (z up): (vertices, faces)."""
    v = [(x, y, z) for z in (z0, z1) for y in (y0, y1) for x in (x0, x1)]
    #   4 5      z1 layer: 4=(x0,y0) 5=(x1,y0) 6=(x0,y1) 7=(x1,y1)
    #   6 7
    f = [(0, 2, 3), (0, 3, 1), (4, 5, 7), (4, 7, 6),      # bottom, top
         (0, 1, 5), (0, 5, 4), (2, 6, 7), (2, 7, 3),      # y0 side, y1 side
         (0, 4, 6), (0, 6, 2), (1, 3, 7), (1, 7, 5)]      # x0 side, x1 side
    return v, f


def building():
    """A 24 x 16 m building, walls 4 m high and 0.5 m thick, a roof, three doorways
    (west, middle, east: each 3 m wide, open to the top of the wall) and a pillar and
    a crate outside. All in metres, z up; written Y-up."""
    t, h, w, d = 0.5, 4.0, 24.0, 16.0
    boxes = [
        (0, 0, 0, w, d, 0.2),                       # floor slab
        (0, 0, 0.2, w, t, h),                       # south wall
        (0, d - t, 0.2, w, d, h),                   # north wall
        (0, t, 0.2, t, 6.5, h), (0, 9.5, 0.2, t, d - t, h),                # west, door y 6.5..9.5
        (w - t, t, 0.2, w, 3.5, h), (w - t, 6.5, 0.2, w, d - t, h),        # east, door y 3.5..6.5
        (11.75, t, 0.2, 12.25, 5.0, h), (11.75, 8.0, 0.2, 12.25, d - t, h),  # middle, door y 5..8
        (0, 0, h, w, d, h + 0.3),                   # roof
        (-5.0, 3.0, 0.2, -4.0, 4.0, 3.0),           # a pillar outside the west door
        (w + 3.0, 10.0, 0.2, w + 5.0, 12.0, 1.5),   # a crate outside the east door
    ]
    return boxes


def write_obj(path, boxes):
    vertices, faces = [], []
    for b in boxes:
        v, f = box(*b)
        base = len(vertices)
        vertices += v
        faces += [tuple(i + base + 1 for i in tri) for tri in f]
    lines = ["# hollow building, made by worlds/src/make_samples.py (invented)", "o building"]
    for x, y, z in vertices:                         # file is Y-up: (x, z, -y)
        lines.append(f"v {x:g} {z:g} {-y:g}")
    for a, b, c in faces:
        lines.append(f"f {a} {b} {c}")
    Path(path).write_text("\n".join(lines) + "\n", encoding="ascii")


def floorplan():
    """160 x 100 px, white floor with black walls 2 px thick: an outer wall, a
    vertical wall with a doorway, a horizontal wall with a doorway on the right."""
    width, height = 160, 100
    rows = [bytearray(b"\xff" * width) for _ in range(height)]

    def fill(x0, y0, x1, y1):                        # pixel rectangle, y0..y1 exclusive
        for y in range(y0, y1):
            for x in range(x0, x1):
                rows[y][x] = 0

    fill(0, 0, width, 2)                             # top
    fill(0, height - 2, width, height)               # bottom
    fill(0, 0, 2, 40)                                # left, doorway at rows 40..60
    fill(0, 60, 2, height)
    fill(width - 2, 0, width, 30)                    # right, doorway at rows 30..50
    fill(width - 2, 50, width, height)
    fill(70, 2, 72, 20)                              # divider, doorway at rows 20..44
    fill(70, 44, 72, height - 2)
    fill(72, 62, 130, 64)                            # right-hand room split, doorway x 130..150
    fill(150, 62, width - 2, 64)
    fill(100, 20, 108, 28)                           # a pillar in the right room
    return rows


if __name__ == "__main__":
    write_obj(HERE / "hollow-building.obj", building())
    write_png(HERE / "floorplan.png", floorplan())
    print("wrote hollow-building.obj and floorplan.png in", HERE)
