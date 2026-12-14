"""Import a 3D model or a floor plan as a world file (docs/p2-spec.md, P2c).

    python tools/import_world.py building.obj -o worlds/building.json --cell 0.5
    python tools/import_world.py plan.png -o worlds/plan.json --pixel-size 0.25 \
        --wall-height 3 --scenario scenarios/3d/plan.json

Reads STL, OBJ, glTF/GLB, PNG floor plans, ASCII DXF, and IFC if IfcOpenShell is
installed. Voxelizes at --cell metres, keeps the surface as the visual mesh for the
viewer, and writes the world file; --scenario also writes a scenario that flies it.
Prints the grid size and memory, and refuses (loudly) a grid over --max-cells.
Standard library only.
"""

import argparse
import re
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(ROOT / "python"))

from worldimport import (ImportFailure, build_world, make_scenario, read_model,  # noqa: E402
                         report_text, write_world)
from worldimport.build import DRONE_TYPE  # noqa: E402,F401
from worldimport.voxelize import DEFAULT_MAX_CELLS  # noqa: E402


def parser():
    p = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    p.add_argument("input", help="the model or floor plan to import")
    p.add_argument("-o", "--output", required=True, help="world file to write")
    p.add_argument("--format", choices=["stl", "obj", "gltf", "image", "dxf", "ifc"],
                   help="file type, if the suffix does not say")
    p.add_argument("--name", help="world name (default: from the output file)")
    p.add_argument("--cell", type=float, default=0.5, help="voxel size, m (0.5)")
    p.add_argument("--up", choices=["y", "z"], help="the file's up axis (OBJ and glTF "
                   "default to y, others z)")
    p.add_argument("--rotate", type=float, default=0.0, help="degrees about z")
    p.add_argument("--scale", type=float, default=1.0, help="file units to metres")
    p.add_argument("--fit", action="store_true", help="scale to fit --size")
    p.add_argument("--size", type=float, nargs="+", metavar="N",
                   help="world width height [ceiling], m (default: what the model needs)")
    p.add_argument("--margin", type=float, default=3.0,
                   help="room round the model, m (3)")
    p.add_argument("--ground", default="min", help="min (lowest point is z=0), zero, "
                   "or the model height that becomes z=0")
    p.add_argument("--fill", action="store_true", help="make enclosed space solid")
    p.add_argument("--no-visual", action="store_true", help="leave out the visual mesh")
    p.add_argument("--max-cells", type=int, default=DEFAULT_MAX_CELLS,
                   help=f"refuse a bigger grid ({DEFAULT_MAX_CELLS:,})")
    p.add_argument("--pixel-size", type=float, default=0.25,
                   help="floor plan: metres per pixel (0.25)")
    p.add_argument("--wall-height", type=float, default=3.0,
                   help="floor plan and DXF: wall height, m (3)")
    p.add_argument("--threshold", type=int, default=128,
                   help="floor plan: pixels darker than this are wall (128)")
    p.add_argument("--unit", type=float, default=1.0,
                   help="DXF: drawing units to metres (0.001 for mm)")
    p.add_argument("--wall-thickness", type=float, default=0.3,
                   help="DXF: wall thickness, m (0.3)")
    p.add_argument("--scenario", help="also write a scenario that flies the world")
    p.add_argument("--altitude", type=float, default=1.5, help="scenario: flight height")
    p.add_argument("--clearance", type=float, default=0.9,
                   help="scenario: room kept round walls, m (0.9)")
    p.add_argument("--drones", type=int, default=1, help="scenario: number of drones")
    p.add_argument("--start", type=float, nargs=2, metavar=("X", "Y"),
                   help="scenario: where the drones start (default: one end of the "
                   "open area)")
    p.add_argument("--goal", type=float, nargs=2, metavar=("X", "Y"),
                   help="scenario: where they fly to (default: the far end)")
    return p


def relative(path):
    """How a scenario names the world file: from the repo root if inside it."""
    path = Path(path).resolve()
    try:
        return path.relative_to(ROOT).as_posix()
    except ValueError:
        return path.as_posix()


def main(argv=None):
    args = parser().parse_args(argv)
    out = Path(args.output)
    name = args.name or re.sub(r"[^a-z0-9-]+", "-", out.stem.lower()).strip("-") or "world"
    try:
        model = read_model(args.input, args.format, args.pixel_size, args.wall_height,
                           args.threshold, args.unit, args.wall_thickness)
        world, report, grid = build_world(
            model, name, args.cell, args.up, args.rotate, args.scale, args.fit,
            args.size, args.margin, args.ground, args.fill, not args.no_visual,
            args.max_cells, Path(args.input).name)
        size = write_world(out, world)
        print(f"wrote {out}")
        print(report_text(report, size))
        if args.scenario:
            scenario_name = re.sub(r"[^a-z0-9-]+", "-",
                                   Path(args.scenario).stem.lower()).strip("-")
            scenario = make_scenario(world, grid, scenario_name, relative(out),
                                     args.altitude, args.clearance, args.drones,
                                     start=args.start, goal=args.goal)
            import json
            Path(args.scenario).parent.mkdir(parents=True, exist_ok=True)
            Path(args.scenario).write_text(json.dumps(scenario, indent=1) + "\n",
                                           encoding="utf-8")
            from aeroweave import validate_scenario
            validate_scenario(scenario)
            print(f"wrote {args.scenario}: {len(scenario['drones'])} drone(s), "
                  f"{len(scenario['mission']['waypoints'])} waypoints")
        return 0
    except ImportFailure as error:
        print(f"import failed: {error}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
