"""The model 3 IMU (docs/p3-spec.md, P3b): acceleration and turn rates measured in
the engine, opt-in per drone type ("imu": true). Proof: with no noise the readings
match a finite difference of the true velocity and the heading / tilt change over a
step; a drone type without an IMU, and models 1 and 2, are untouched."""

import copy
import hashlib
import math
import pathlib
import struct
import sys
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "python"))

from aeroweave import CEngine, Command, ScenarioError, validate_scenario


def scenario(imu=True, model=3, **type_changes):
    quad = {"sensors": {"position_noise": 0.3, "velocity_noise": 0.05,
                        "heading_noise": 0.01}, "baro_noise": 0.1}
    if imu is not None:
        quad["imu"] = imu
    quad.update(type_changes)
    return {
        "format": 1, "name": "imu-test", "model": model, "control_hz": 50,
        "world": {"width": 400, "height": 400, "ceiling": 80}, "time_limit": 60,
        "drone_types": {"quad": quad},
        "drones": [{"id": 0, "type": "quad", "x": 20, "y": 20, "z": 10}],
    }


# A known manoeuvre: fly east, speed up, turn north (a left turn of 90 degrees),
# climb, stop. (steps, vx, vy, vz)
MANOEUVRE = [(100, 4.0, 0.0, 0.0), (100, 8.0, 0.0, 0.0), (150, 0.0, 6.0, 1.5),
             (100, 0.0, 6.0, -1.0), (100, 0.0, 0.0, 0.0)]


def fly(world, plan=MANOEUVRE):
    """Steps through the plan; the world's truth and observation after each step."""
    rows = [(world.truth()[0], world.observations()[0])]
    for steps, vx, vy, vz in plan:
        for _ in range(steps):
            world.step({0: Command.velocity(vx, vy, vz)})
            rows.append((world.truth()[0], world.observations()[0]))
    return rows


class TestIMU(unittest.TestCase):
    dt = 1.0 / 50

    def setUp(self):
        self.engine = CEngine()

    def world(self, **kwargs):
        sc = scenario(**kwargs)
        validate_scenario(sc)
        return self.engine.create(sc, seed=5)

    def test_step_zero_reads_zero_and_flags_the_imu(self):
        w = self.world()
        obs = w.observations()[0]
        w.close()
        self.assertTrue(obs.has_imu)
        self.assertEqual((obs.ax, obs.ay, obs.az, obs.roll_rate, obs.pitch_rate,
                          obs.yaw_rate), (0.0,) * 6)

    def test_acceleration_is_the_finite_difference_of_the_true_velocity(self):
        w = self.world(sensors={"position_noise": 0.3, "velocity_noise": 0.05,
                                "heading_noise": 0.01})
        rows = fly(w)
        w.close()
        worst, biggest = 0.0, 0.0
        for (before, _), (after, obs) in zip(rows, rows[1:]):
            wx = (after.vx - before.vx) / self.dt
            wy = (after.vy - before.vy) / self.dt
            wz = (after.vz - before.vz) / self.dt
            c, s = math.cos(after.heading), math.sin(after.heading)
            expect = (wx * c + wy * s, -wx * s + wy * c, wz)
            got = (obs.ax, obs.ay, obs.az)
            worst = max(worst, *(abs(g - e) for g, e in zip(got, expect)))
            biggest = max(biggest, *map(abs, got))
        print(f"IMU acceleration vs finite difference: worst error {worst:.2e} "
              f"m/s^2 over {len(rows) - 1} steps (largest reading {biggest:.2f})")
        self.assertGreater(biggest, 0.5)          # the manoeuvre really accelerates
        self.assertLess(worst, 1e-9)

    def test_yaw_rate_integrates_to_the_heading_change(self):
        w = self.world()
        rows = fly(w)
        w.close()
        heading0 = rows[0][0].heading
        total, worst, fastest = 0.0, 0.0, 0.0
        for (before, _), (after, obs) in zip(rows, rows[1:]):
            change = math.remainder(after.heading - before.heading, 2 * math.pi)
            worst = max(worst, abs(obs.yaw_rate - change / self.dt))
            fastest = max(fastest, abs(obs.yaw_rate))
            total += obs.yaw_rate * self.dt
        end = rows[-1][0].heading
        print(f"IMU yaw rate: worst per-step error {worst:.2e} rad/s, summed turn "
              f"{total:.6f} rad vs heading change {end - heading0:.6f} rad")
        # Heading follows the velocity, so after the turn north it reads 90 degrees (it
        # may flip when the drone overshoots while stopping; the sums above still hold).
        self.assertAlmostEqual(math.degrees(rows[350][0].heading - heading0), 90.0,
                               delta=1.0)
        self.assertGreater(fastest, 0.1)
        self.assertLess(worst, 1e-9)
        self.assertAlmostEqual(total, end - heading0, places=9)

    def test_pitch_rate_integrates_to_the_tilt_while_flying_straight(self):
        # East only: the thrust leans forward or back, never sideways, so the
        # integral of pitch_rate is the (signed) tilt the truth reports.
        w = self.world()
        rows = fly(w, MANOEUVRE[:2])
        w.close()
        pitch, worst, steepest = 0.0, 0.0, 0.0
        for (_, _), (after, obs) in zip(rows, rows[1:]):
            pitch += obs.pitch_rate * self.dt
            worst = max(worst, abs(abs(pitch) - after.tilt), abs(obs.roll_rate))
            steepest = max(steepest, after.tilt)
        print(f"IMU pitch rate: |sum(rate*dt)| vs truth tilt, worst gap {worst:.2e} rad "
              f"(steepest lean {steepest:.3f} rad)")
        self.assertGreater(steepest, 0.05)
        self.assertLess(worst, 1e-9)

    def test_roll_appears_when_the_thrust_leans_sideways(self):
        # North-bound after the turn, then a push to the east: a lean to the right.
        w = self.world()
        fly(w, [(100, 0.0, 6.0, 0.0)])
        top = 0.0
        for _ in range(60):
            w.step({0: Command.velocity(6.0, 6.0, 0.0)})
            top = max(top, abs(w.observations()[0].roll_rate))
        w.close()
        self.assertGreater(top, 0.01)

    def test_noise_is_keyed_repeatable_and_off_in_cheat_mode(self):
        noisy = scenario(imu_accel_noise=0.5, imu_gyro_noise=0.05)
        validate_scenario(noisy)
        readings = []
        for _ in range(2):
            w = self.engine.create(noisy, seed=5)
            readings.append([(o.ax, o.ay, o.az, o.roll_rate, o.pitch_rate, o.yaw_rate)
                             for _, o in fly(w, MANOEUVRE[:1])])
            w.close()
        self.assertEqual(readings[0], readings[1])
        w = self.engine.create(scenario(), seed=5)
        plain = [(o.ax, o.ay, o.az, o.roll_rate, o.pitch_rate, o.yaw_rate)
                 for _, o in fly(w, MANOEUVRE[:1])]
        w.close()
        self.assertNotEqual(readings[0], plain)
        # The noise does not move the flight or the other sensors.
        flights = []
        for sc in (noisy, scenario(imu=None)):
            w = self.engine.create(sc, seed=5)
            flights.append(self.digest(fly(w, MANOEUVRE[:2])))
            w.close()
        self.assertEqual(flights[0], flights[1])
        # Cheat mode reads the exact values even with noise configured.
        w = self.engine.create(noisy, seed=5, cheat=True)
        cheat = [(o.ax, o.ay, o.az, o.roll_rate, o.pitch_rate, o.yaw_rate)
                 for _, o in fly(w, MANOEUVRE[:1])]
        w.close()
        w = self.engine.create(scenario(), seed=5, cheat=True)
        exact = [(o.ax, o.ay, o.az, o.roll_rate, o.pitch_rate, o.yaw_rate)
                 for _, o in fly(w, MANOEUVRE[:1])]
        w.close()
        self.assertEqual(cheat, exact)

    @staticmethod
    def digest(rows):
        """Everything but the IMU fields, as bytes: truth and the other readings."""
        h = hashlib.sha256()
        for truth, obs in rows:
            h.update(struct.pack("<13d", truth.x, truth.y, truth.z, truth.vx, truth.vy,
                                 truth.vz, truth.heading, truth.tilt, truth.thrust,
                                 obs.x, obs.y, obs.z, obs.altitude))
            h.update(struct.pack("<5d", obs.vx, obs.vy, obs.vz, obs.heading, obs.battery))
        return h.hexdigest()

    def test_a_drone_type_without_imu_is_unchanged(self):
        runs = {}
        for name, sc in (("absent", scenario(imu=None)), ("false", scenario(imu=False)),
                         ("on", scenario(imu=True))):
            w = self.engine.create(sc, seed=5)
            rows = fly(w)
            w.close()
            runs[name] = (self.digest(rows), rows[-1][1])
        # Same flight and readings whether the key is absent, false or true.
        self.assertEqual(runs["absent"][0], runs["false"][0])
        self.assertEqual(runs["absent"][0], runs["on"][0])
        for name in ("absent", "false"):
            obs = runs[name][1]
            self.assertFalse(obs.has_imu)
            self.assertEqual((obs.ax, obs.ay, obs.az, obs.roll_rate, obs.pitch_rate,
                              obs.yaw_rate), (0.0,) * 6)

    def test_a_turn_drone_has_no_lean(self):
        w = self.world(commands="turn", max_speed=15, min_speed=5, max_turn_rate=1.0)
        top_yaw = 0.0
        for _ in range(100):
            w.step({0: Command.turn(8.0, 0.5, 0.0)})
            obs = w.observations()[0]
            top_yaw = max(top_yaw, abs(obs.yaw_rate))
            self.assertEqual((obs.roll_rate, obs.pitch_rate), (0.0, 0.0))
        w.close()
        self.assertGreater(top_yaw, 0.1)

    def test_snapshot_restore_keeps_the_imu_going(self):
        w = self.world()
        fly(w, MANOEUVRE[:2])
        blob = w.snapshot()
        first = [(o.ax, o.ay, o.az, o.pitch_rate, o.yaw_rate)
                 for _, o in fly(w, MANOEUVRE[2:3])]
        w.restore(blob)
        second = [(o.ax, o.ay, o.az, o.pitch_rate, o.yaw_rate)
                  for _, o in fly(w, MANOEUVRE[2:3])]
        w.close()
        self.assertEqual(first[1:], second[1:])

    def test_snapshot_without_imu_has_the_same_size_as_before(self):
        # The IMU state is only saved when a drone type asks for it.
        sizes = []
        for sc in (scenario(imu=None), scenario(imu=False), scenario(imu=True)):
            w = self.engine.create(sc, seed=1)
            sizes.append(len(w.snapshot()))
            w.close()
        self.assertEqual(sizes[0], sizes[1])
        self.assertEqual(sizes[2], sizes[0] + 12 * 8)

    def test_models_one_and_two_refuse_the_keys(self):
        for model in (1, 2):
            for key, value in (("imu", True), ("imu_accel_noise", 0.1)):
                sc = scenario(imu=None, model=model)
                sc["drone_types"]["quad"][key] = value
                with self.assertRaises(Exception, msg=f"model {model}, {key}"):
                    self.engine.create(sc, seed=1)

    def test_noise_needs_the_imu(self):
        with self.assertRaises(Exception):
            self.engine.create(scenario(imu=False, imu_gyro_noise=0.1), seed=1)

    def test_python_validation_knows_the_keys(self):
        validate_scenario(scenario(imu=True, imu_accel_noise=0.2, imu_gyro_noise=0.02))
        with self.assertRaises(ScenarioError):
            validate_scenario(scenario(imu="yes"))
        with self.assertRaises(ScenarioError):
            validate_scenario(scenario(imu=True, imu_gyro_noise=-1))


if __name__ == "__main__":
    unittest.main()
