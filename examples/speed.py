"""How much faster than real time a recorded run goes, with a do-nothing controller.

    python examples/speed.py [--engine toy] [--seconds 20] [--profile]
"""

import cProfile
import pstats
import sys
import tempfile

import common  # also puts python/ on the import path

from aeroweave import Command, DroneController, load_scenario, run


class Idle(DroneController):
    def step(self, obs):
        return Command.hold()


def hundred(scenario, count=100, spacing=6.0):
    """A copy of flock-20 with `count` drones on a grid (neighbours and radio on)."""
    side = int(count ** 0.5 + 0.999)
    kind = scenario["drones"][0]["type"]
    big = dict(scenario, name=f"flock-{count}")
    big["world"] = {"width": side * spacing + 20, "height": side * spacing + 20}
    big["drones"] = [{"id": i, "type": kind, "x": 10 + spacing * (i % side),
                      "y": 10 + spacing * (i // side)} for i in range(count)]
    big["mission"] = {"waypoints": []}
    return big


def measure(scenario, engine, seconds, runs_dir, record_every=1):
    scenario = dict(scenario, time_limit=seconds)
    return run(scenario, Idle, 1, engine=engine, runs_dir=runs_dir,
               record_every=record_every).metrics


def main(argv=None):
    parser = common.parser("Measure run() speed.")
    parser.add_argument("--seconds", type=float, default=20.0, help="simulated time")
    parser.add_argument("--profile", action="store_true",
                        help="show where the time goes with 100 drones")
    args = parser.parse_args(argv)

    def work():
        engine = common.make_engine(args.engine)
        flock = load_scenario(common.ROOT / "scenarios" / "flock-20.json")
        sizes = [("flock-20", flock), ("flock-100", hundred(flock))]
        with tempfile.TemporaryDirectory() as folder:
            for every in (1, 10):
                for label, scenario in sizes:
                    m = measure(scenario, engine, args.seconds, folder, every)
                    print(f"{label:<10} record_every={every:<3}"
                          f"{m['realtime_factor']:>7.1f}x real time   "
                          f"{1000 * m['wall_time_s'] / m['steps']:.2f} ms per step")
            if args.profile:
                profile = cProfile.Profile()
                profile.runcall(measure, sizes[1][1], engine, args.seconds, folder)
                stats = pstats.Stats(profile, stream=sys.stdout)
                stats.sort_stats("tottime").print_stats(15)
        return 0

    return common.main(work)


if __name__ == "__main__":
    sys.exit(main())
