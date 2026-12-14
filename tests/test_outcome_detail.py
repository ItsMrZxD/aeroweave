"""Radio outcome detail levels (docs/review-fix-1-spec.md A.2): the engine
wrapper and the delivery metrics."""

import pathlib
import sys
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "python"))

from aeroweave import CEngine, Command, EngineError, ToyEngine
from aeroweave.metrics import LinkOutcomes
from aeroweave.types import LINK_DOWNLINK, LINK_RADIO, LINK_UPLINK, OUT_OUT_OF_RANGE

# 8 drones in a row, 12 m apart: the radio reaches one neighbour on each side,
# the ground station the first few.
SCENARIO = {
    "format": 1, "name": "detail", "world": {"width": 100, "height": 20},
    "time_limit": 1000,
    "ground": {"x": 0, "y": 0, "range": 40, "loss": 0.2},
    "drone_types": {"q": {"radius": 0.3,
                          "radio": {"range": 15, "loss": 0.3, "delay": 0.05}}},
    "drones": [{"id": i, "type": "q", "x": 5 + 12 * i, "y": 10} for i in range(8)],
}
LINKS = (LINK_RADIO, LINK_UPLINK, LINK_DOWNLINK)


class TestOutcomeDetail(unittest.TestCase):
    def setUp(self):
        self.engine = CEngine()

    def fly(self, level, steps=100):
        """(metrics counter, all outcome rows, truth frames, counts)."""
        with self.engine.create(SCENARIO, seed=4) as world:
            world.set_outcome_detail(level)
            tally = LinkOutcomes(level)
            rows, frames, msg_id = [], [], 0
            for _ in range(steps):
                messages = []
                for i in range(8):
                    msg_id += 1
                    # Broadcasts, and from drone 0 one to the far end.
                    messages.append((msg_id, i, -1))
                messages.append((msg_id + 1, 0, 7))
                msg_id += 1
                world.send(messages)
                world.step_ground({i: Command.velocity(0.1, 0.0) for i in range(8)})
                new = world.radio_outcomes()
                tally.add(new)
                rows += new
                frames.append(world.truth())
                world.received()
            counts = world.out_of_range_counts()
            tally.set_unlisted(counts)
            tally.set_unlisted(counts)   # cumulative: twice changes nothing
        return tally, rows, frames, counts

    def test_levels(self):
        every, all_rows, frames, zeros = self.fly("all")
        fewer, rows, same_frames, counts = self.fly("no_out_of_range")
        off, no_rows, off_frames, off_counts = self.fly("off")

        self.assertEqual(frames, same_frames)
        self.assertEqual(frames, off_frames)
        far = [o for o in all_rows
               if o.link == LINK_RADIO and o.outcome == OUT_OUT_OF_RANGE]
        self.assertGreater(len(far), 0)
        self.assertEqual(rows, [o for o in all_rows if o not in set(far)])
        self.assertEqual(counts, [sum(o.from_id == i for o in far) for i in range(8)])
        self.assertEqual(zeros, [0] * 8)
        self.assertEqual(off_counts, [0] * 8)
        self.assertEqual(no_rows, [])

        self.assertEqual(fewer.radio(), every.radio())
        for link in LINKS:
            self.assertIsNotNone(every.delivery_rate(link))
            self.assertEqual(fewer.delivery_rate(link), every.delivery_rate(link))
            self.assertIsNone(off.delivery_rate(link))
        self.assertIsNone(off.radio())

    def test_only_out_of_range(self):
        tally = LinkOutcomes("no_out_of_range")
        tally.set_unlisted([2, 3])
        self.assertEqual(tally.delivery_rate(LINK_RADIO), 0.0)
        self.assertIsNone(tally.delivery_rate(LINK_UPLINK))
        self.assertEqual(tally.radio()["sent"], 5)
        self.assertEqual(tally.radio()["out_of_range"], 5)

    def test_snapshot_keeps_the_level(self):
        with self.engine.create(SCENARIO) as world:
            world.set_outcome_detail("no_out_of_range")
            world.send([(1, 0, -1)])
            world.step({})
            saved, counts = world.snapshot(), world.out_of_range_counts()
            self.assertEqual(counts, [6, 0, 0, 0, 0, 0, 0, 0])
            world.set_outcome_detail("all")
            world.restore(saved)
            world.radio_outcomes()
            world.send([(2, 0, -1)])
            world.step({})
            self.assertEqual(world.out_of_range_counts()[0], 12)

    def test_refused(self):
        with self.engine.create(SCENARIO) as world:
            for bad in ("some", None, 1):
                with self.assertRaises(EngineError):
                    world.set_outcome_detail(bad)
        with self.assertRaises(EngineError):
            world.set_outcome_detail("all")      # closed
        with ToyEngine().create({**SCENARIO, "ground": None} if False else
                                {k: v for k, v in SCENARIO.items() if k != "ground"}) as toy:
            with self.assertRaises(EngineError):
                toy.set_outcome_detail("off")
            self.assertEqual(toy.out_of_range_counts(), [])


if __name__ == "__main__":
    unittest.main()
