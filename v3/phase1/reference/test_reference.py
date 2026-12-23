"""Unit tests of the reference model: each formula of the spec on its own, plus a
few short flights. The pass marks are in checks.py.

    python -m unittest discover -s v3/phase1/reference
"""

import json
import math
import random
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

import checks
import compare
import reference as ref

T = ref.drone_type()
HOVER = ref.hover_speed(T)


def close(test, a, b, places=9):
    for x, y in zip(a, b):
        test.assertAlmostEqual(x, y, places=places)


def one(spec=None, z=10.0, **extra):
    return checks.one_drone(spec or {}, z=z, **extra)


class Geometry(unittest.TestCase):
    def test_rotation_and_its_inverse(self):
        q = ref.q_unit((0.7, 0.2, -0.4, 0.5))
        v = (1.0, 2.0, 3.0)
        close(self, ref.to_body(q, ref.to_world(q, v)), v)
        self.assertAlmostEqual(ref.norm(ref.to_world(q, v)), ref.norm(v))

    def test_quaternion_from_axes(self):
        q = ref.q_unit((0.1, -0.8, 0.3, 0.5))
        axes = [ref.to_world(q, e) for e in ((1, 0, 0), (0, 1, 0), (0, 0, 1))]
        got = ref.q_from_axes(*axes)
        sign = 1.0 if ref.dot(got[1:], q[1:]) > 0 else -1.0
        close(self, [sign * x for x in got], q)

    def test_rotor_layout(self):
        hubs = ref.rotor_positions(T)
        a = T["rotors"]["arm"] / math.sqrt(2.0)
        close(self, hubs[0], (a, a, 0.0))       # front left
        close(self, hubs[2], (-a, -a, 0.0))     # rear right
        self.assertEqual(sum(ref.spin_directions(T)), 0)

    def test_arm_as_two_lever_arms(self):
        square = ref.drone_type({"rotors": {"arm": [0.12, 0.08]}})
        self.assertEqual(ref.rotor_positions(square)[1], (-0.12, 0.08, 0.0))
        self.assertAlmostEqual(ref.arm_length(square), math.hypot(0.12, 0.08))


class Rotors(unittest.TestCase):
    v0 = ref.hover_downwash(T)

    def test_thrust_vanishes_at_the_pitch_speed(self):
        u = (0.0, 0.0, T["zero_thrust_pitch"] * HOVER)
        self.assertAlmostEqual(ref.rotor_thrust(T, HOVER, u, self.v0, HOVER), 0.0)

    def test_thrust_is_never_negative(self):
        self.assertEqual(ref.rotor_thrust(T, HOVER, (0, 0, 100.0), self.v0, HOVER), 0.0)

    def test_forward_lift_levels_off(self):
        limit = T["translational_lift"] * (2.0 * self.v0) ** 2
        at = ref.forward_lift(T, HOVER, (2.0 * self.v0, 0, 0), self.v0, HOVER)
        self.assertAlmostEqual(at, limit / 2.0)
        self.assertLess(ref.forward_lift(T, HOVER, (1000.0, 0, 0), self.v0, HOVER), limit)

    def test_forward_lift_goes_with_the_rotor_speed(self):
        u = (10.0, 0.0, 0.0)
        full = ref.forward_lift(T, HOVER, u, self.v0, HOVER)
        self.assertAlmostEqual(ref.forward_lift(T, 1.5 * HOVER, u, self.v0, HOVER), 1.5 * full)
        self.assertEqual(ref.rotor_thrust(T, 0.0, u, self.v0, HOVER), 0.0)  # stopped

    def test_coefficients_scale_with_the_air(self):
        thin = ref.in_air(T, 0.5 * ref.RHO)
        for key in ("thrust_coeff", "torque_coeff", "rotor_drag", "translational_lift"):
            self.assertAlmostEqual(thin[key], 0.5 * T[key])
        self.assertAlmostEqual(ref.hover_speed(thin), math.sqrt(2.0) * HOVER)

    def test_body_radius_default(self):
        self.assertAlmostEqual(T["radius"], T["rotors"]["arm"] + T["rotors"]["radius"])
        wide = ref.drone_type({"rotors": {"arm": [0.078, 0.116], "radius": 0.0648}})
        self.assertAlmostEqual(wide["radius"], math.hypot(0.078, 0.116) + 0.0648)

    def test_hover_has_no_net_torque_and_carries_the_weight(self):
        force, torque, _ = ref.rotor_model(T, (0, 0, 0), (0, 0, 0), [HOVER] * 4)
        close(self, force, (0.0, 0.0, T["mass"] * ref.G0))
        close(self, torque, (0.0, 0.0, 0.0))

    def test_yaw_reaction_is_against_the_spin(self):
        speeds = [HOVER + 50 if s > 0 else HOVER for s in ref.spin_directions(T)]
        _, torque, _ = ref.rotor_model(T, (0, 0, 0), (0, 0, 0), speeds)
        self.assertLess(torque[2], 0.0)  # counter-clockwise rotors faster

    def test_motor_is_exact_over_any_step(self):
        whole = ref.motor_step(100.0, 500.0, 0.03, 0.05, 0.02)
        halves = ref.motor_step(ref.motor_step(100.0, 500.0, 0.03, 0.05, 0.01),
                                500.0, 0.03, 0.05, 0.01)
        self.assertAlmostEqual(whole, halves)
        self.assertAlmostEqual(whole, 500.0 - 400.0 * math.exp(-0.02 / 0.03))


class Rotation(unittest.TestCase):
    def test_momentum_is_kept_without_torque(self):
        inertia = (0.008, 0.012, 0.02)
        q, w = (1.0, 0.0, 0.0, 0.0), (2.0, 15.0, 1.0)
        start = ref.angular_momentum(q, inertia, w)
        for _ in range(2000):
            q, w = ref.rotate_step(q, w, (0, 0, 0), inertia, 1.0 / 800)
        close(self, ref.angular_momentum(q, inertia, w), start, places=12)

    def test_constant_torque_about_a_principal_axis(self):
        q, w = (1.0, 0.0, 0.0, 0.0), (0.0, 0.0, 0.0)
        for _ in range(800):
            q, w = ref.rotate_step(q, w, (0.0, 0.0, 0.028), (0.008, 0.008, 0.014), 1.0 / 800)
        self.assertAlmostEqual(w[2], 2.0, places=9)
        self.assertAlmostEqual(ref.yaw_of(q), 1.0, places=2)


class Controller(unittest.TestCase):
    def test_mixer_gives_what_was_asked(self):
        b = ref.allocation_inverse(T)
        thrusts = ref.mix(b, 9.81, (0.05, -0.04, 0.01), 0.0, [8.0] * 4)
        ratio = T["torque_coeff"] / T["thrust_coeff"]
        hubs, spins = ref.rotor_positions(T), ref.spin_directions(T)
        self.assertAlmostEqual(sum(thrusts), 9.81)
        self.assertAlmostEqual(sum(h[1] * t for h, t in zip(hubs, thrusts)), 0.05)
        self.assertAlmostEqual(sum(-h[0] * t for h, t in zip(hubs, thrusts)), -0.04)
        self.assertAlmostEqual(sum(-s * ratio * t for s, t in zip(spins, thrusts)), 0.01)

    def test_mixer_gives_up_yaw_first(self):
        b = ref.allocation_inverse(T)
        thrusts = ref.mix(b, 9.81, (0.05, 0.0, 1.0), 0.0, [4.0] * 4)
        hubs = ref.rotor_positions(T)
        self.assertAlmostEqual(sum(thrusts), 9.81)
        self.assertAlmostEqual(sum(h[1] * t for h, t in zip(hubs, thrusts)), 0.05)
        self.assertTrue(all(-1e-12 <= t <= 4.0 + 1e-12 for t in thrusts))

    def test_no_error_no_rates(self):
        q = ref.attitude_from(ref.unit((0.3, -0.2, 0.9)), 1.0)
        axis = ref.to_world(q, (0, 0, 1))
        close(self, ref.attitude_rates(q, axis, 1.0, 5.0), (0.0, 0.0, 0.0))

    def test_positive_pitch_flies_forward_and_positive_roll_right(self):
        for command, index, sign in (((0.0, 0.2), 0, 1.0), ((0.2, 0.0), 1, -1.0)):
            w = one(ground_contact=False)
            w.command(0, "attitude", command[0], command[1], 0.0, 0.34)
            w.run(1.0)
            self.assertGreater(sign * w.drones[0].vel[index], 0.5)

    def test_refused_commands(self):
        w = one()
        self.assertRaises(ValueError, w.command, 0, "turn", 1.0, 0.0)
        self.assertRaises(ValueError, one, {"commands": "turn"})
        six = one({"rotors": {"count": 6}})
        self.assertRaises(ValueError, six.command, 0, "motors")


class Cancelling(unittest.TestCase):
    """Amendment 6: the air's force is fed forward."""

    def test_gain_rule(self):
        k = ref.gains(T)
        self.assertAlmostEqual(k["kv"], min(1.0 / T["response_time"], k["k_att"] / 1.5))
        self.assertAlmostEqual(k["ki"], k["kv"] ** 2 / 40.0)  # integral controller only

    def test_wanted_force_opposes_the_air(self):
        k = ref.gains(T)
        force, integral = ref.velocity_loop(T, k, (0, 0, 0), (0, 0, 0), (0, 0, 0),
                                            (-1.0, 0.5, 0.2), 40.0)
        close(self, force, (1.0, -0.5, T["mass"] * ref.G0 - 0.2))
        close(self, integral, (0.0, 0.0, 0.0))

    def test_max_accel_does_not_cap_the_cancelling(self):
        k = ref.gains(T)
        push = -(T["max_accel"] + 1.0) * T["mass"]  # drag beyond max_accel
        force, _ = ref.velocity_loop(T, k, (0, 0, 0), (0, 0, 0), (0, 0, 0),
                                     (push, 0.0, 0.0), 40.0)
        self.assertAlmostEqual(force[0], -push)

    def test_holds_a_speed_in_wind_without_the_integral(self):
        w = one(ground_contact=False, wind={"steady": [6.0, 0.0], "roughness": 0.0})
        w.command(0, "velocity3", 0.0, 4.0, 0.0)
        w.run(10.0)
        d = w.drones[0]
        close(self, d.vel, (0.0, 4.0, 0.0), places=1)


class Estimates(unittest.TestCase):
    """Amendment 13: what the drone's own numbers did not predict is cancelled."""

    def test_torque_filter_takes_one_exact_step(self):
        inertia = (0.01, 0.01, 0.02)
        got = ref.torque_disturbance((0, 0, 0), inertia, (0, 0, 0), (0.01, 0, 0),
                                     (0.0, 0, 0), 0.05, 0.00125, (9.0, 9.0, 9.0))
        self.assertAlmostEqual(got[0], (1.0 - math.exp(-0.025)) * 0.01 * 0.01 / 0.00125)

    def test_clamps(self):
        got = ref.torque_disturbance((0, 0, 0), (1, 1, 1), (0, 0, 0), (100.0, -100.0, 0),
                                     (0, 0, 0), 0.001, 0.001, (0.5, 0.25, 1.0))
        close(self, got, (0.5, -0.25, 0.0))
        force = ref.force_disturbance((0, 0, 0), 2.0, (0, 0, 0), (1.0, 0, 0), ref.G0,
                                      (0, 0, 0), 0.001, 0.005, 3.0)
        self.assertAlmostEqual(ref.norm(force), 3.0)

    def test_zero_in_flight_as_planned(self):
        w = one(ground_contact=False, wind={"steady": [5.0, 2.0], "gust_strength": 1.0})
        d = w.drones[0]
        for kind, args in (("velocity3", (8.0, -3.0, 2.0)), ("rates", (8.0, 0.0, 1.0, 0.5)),
                           ("velocity3", (-8.0, 0.0, 0.0))):
            w.command(0, kind, *args)
            w.run(0.7)
            self.assertLess(ref.norm(d.d_force), 1e-9)
            # only the error of the time step is left, far below what a fault gives
            self.assertLess(ref.norm(d.d_torque), 1e-4)

    def test_finds_a_weak_rotor(self):
        w = one(z=50.0, ground_contact=False)
        d = w.drones[0]
        w.run(1.0)
        w.fault(0, "rotor_damage", rotor=0, strength=0.8)
        w.run(8.0)
        lost = 0.2 * T["thrust_coeff"] * d.speeds[0] ** 2
        hub = ref.rotor_positions(T)[0]
        self.assertAlmostEqual(d.d_torque[0], -hub[1] * lost, places=4)
        self.assertAlmostEqual(d.d_torque[1], hub[0] * lost, places=4)
        self.assertLess(ref.norm(d.vel), 0.02)

    def test_held_on_the_ground(self):
        # A drone set down hops a few mm in its own ground effect, then rests.
        w = one(z=T["skid_height"])
        d = w.drones[0]
        w.command(0, "velocity3", 0.0, 0.0, -1.0)
        w.run(1.0)
        self.assertTrue(ref.touching(d.type, d.pos, d.q))
        before = (d.d_force, d.d_torque)
        w.command(0, "velocity3", 0.0, 0.0, -2.0)  # thrust drops, the ground takes it
        w.run(1.0)
        self.assertEqual((d.d_force, d.d_torque), before)

    def test_the_integral_controller_is_behind_one_switch(self):
        ref.INTEGRAL_CONTROLLER = True
        try:
            w = one(z=50.0, ground_contact=False)
            d = w.drones[0]
            w.run(1.0)
            w.fault(0, "rotor_damage", rotor=0, strength=0.9)
            w.run(2.0)
            self.assertEqual((d.d_force, d.d_torque), (ref.ZERO, ref.ZERO))
            self.assertNotEqual(d.integral, ref.ZERO)
        finally:
            ref.INTEGRAL_CONTROLLER = False


class Limits(unittest.TestCase):
    def test_commands_are_cut_to_the_header_ranges(self):
        w = one()
        w.command(0, "attitude", 3.0, 4.0, 9.0, 2.0)
        roll, pitch, yaw_rate, thrust = w.drones[0].cmd
        self.assertAlmostEqual(math.hypot(roll, pitch), T["max_tilt"])
        self.assertEqual((yaw_rate, thrust), (3.0, 1.0))
        w.command(0, "rates", 99.0, -99.0, 99.0, -1.0)
        self.assertEqual(w.drones[0].cmd, (10.0, -10.0, 3.0, 0.0))

    def test_scheduled_rotor_failure(self):
        scenario = {"model": 4, "drone_types": {"d": {}},
                    "drones": [{"id": 0, "type": "d", "x": 0.0, "y": 0.0, "z": 50.0}],
                    "faults": [{"fault": "rotor_failure", "drone": 0, "at": 0.5, "beam": 2}]}
        w = ref.World(scenario)
        w.run(1.0)
        self.assertEqual(w.drones[0].stopped, [False, False, True, False])


class Momentum(unittest.TestCase):
    """Amendment 14: the rotors are part of the total angular momentum."""

    def test_speeding_a_rotor_up_turns_the_body_the_other_way(self):
        inertia = (0.008, 0.008, 0.014)
        q, w = ref.rotate_step((1.0, 0.0, 0.0, 0.0), (0.0, 0.0, 0.0), (0, 0, 0), inertia,
                               0.00125, rotor_before=0.0, rotor_after=1.4e-4)
        close(self, w, (0.0, 0.0, -0.01))

    def test_total_is_kept_with_turning_rotors(self):
        w = one(air_density=0.0, gravity=0.0, ground_contact=False)
        d = w.drones[0]
        d.w, d.speeds = (3.0, -2.0, 1.0), [800.0, 300.0, 500.0, 200.0]

        def total():
            return ref.angular_momentum(d.q, d.type["inertia"], d.w,
                                        ref.rotor_momentum(d.type, d.speeds))

        start = total()
        w.command(0, "motors", 0.9, 0.2, 0.3, 0.8)
        w.run(2.0)
        close(self, total(), start, places=12)


class Contact(unittest.TestCase):
    """Amendment 16."""

    def test_points_feet_then_tips(self):
        points = ref.contact_points(T)
        hubs = ref.rotor_positions(T)
        close(self, points[0], (hubs[0][0], hubs[0][1], -T["skid_height"]))
        reach = T["rotors"]["arm"] + T["rotors"]["radius"]
        self.assertAlmostEqual(math.hypot(*points[4][:2]), reach)
        self.assertEqual((points[4][2], len(points)), (0.0, 8))

    def test_one_level_landing_step(self):
        level = (1.0, 0.0, 0.0, 0.0)
        low = T["skid_height"] - 0.002
        pos, v, w, approach, _ = ref.ground_contact(T, (0.0, 0.0, low), level,
                                                 (0.5, 0.0, -1.0), (0.0, 0.0, 0.0))
        self.assertAlmostEqual(approach, 1.0)
        self.assertAlmostEqual(pos[2], T["skid_height"])  # lifted out
        self.assertGreater(v[2], 0.0)                     # bounces
        self.assertLess(v[0], 0.5)                        # friction

    def test_rest_needs_little_thrust(self):
        level, weight = (1.0, 0.0, 0.0, 0.0), T["mass"] * ref.G0
        here = (0.0, 0.0, T["skid_height"])
        self.assertTrue(ref.at_rest(T, here, level, (0.04, 0, 0), (0, 0, 0.04), 0.9 * weight, weight))
        self.assertFalse(ref.at_rest(T, here, level, (0, 0, 0), (0, 0, 0), weight, weight))
        self.assertFalse(ref.at_rest(T, (0, 0, 1.0), level, (0, 0, 0), (0, 0, 0), 0.0, weight))

    def test_tilted_drop_never_ends_above_its_start(self):
        result = checks.drop("camera_phantom3", 0.2, tilt=math.radians(30), seconds=4.0)
        self.assertLessEqual(result["above"], 0.0)
        self.assertAlmostEqual(result["upright"], 1.0, places=6)
        self.assertEqual((result["moving"], result["turning"]), (0.0, 0.0))


class BatteryCharge(unittest.TestCase):
    def test_cells_lose_the_heat_too(self):
        battery = {"capacity_wh": 10.0, "cells": 4, "resistance": 0.2,
                   "idle_power": 5.0, "efficiency": 0.7}
        w = one({"battery": battery})
        d = w.drones[0]
        w.step_tick()
        drawn = (1.0 - d.charge) * 3600.0 * 10.0 / ref.DT
        self.assertAlmostEqual(drawn, 16.8 * d.power / d.voltage, places=6)
        self.assertGreater(drawn, d.power)


class Air(unittest.TestCase):
    def test_wind_profile(self):
        self.assertAlmostEqual(ref.shear(10.0, 0.1), 1.0)
        self.assertEqual(ref.shear(0.0, 0.1), 0.0)
        self.assertEqual(ref.shear(2.0, 0.0), 1.0)

    def test_energy_share(self):
        self.assertAlmostEqual(ref.energy_below(1e6), 1.0, places=5)
        for share in (0.01, 0.5, 0.99):
            self.assertAlmostEqual(ref.energy_below(ref.wave_number(share, 1.0)), share)

    def test_waves_give_every_axis_the_same_share(self):
        waves = ref.make_waves(5, 1.5)
        for i in range(3):
            for j in range(3):
                total = sum(w["e"][i] * w["e"][j] for w in waves)
                self.assertAlmostEqual(total, 16.0 if i == j else 0.0, places=9)
        for w in waves:
            self.assertAlmostEqual(ref.dot(w["k"], w["e"]), 0.0, places=9)

    def test_turbulence_does_not_compress_the_air(self):
        waves = ref.make_waves(3, 1.5)
        rng, h = random.Random(1), 1e-5
        for _ in range(20):
            p = [rng.uniform(-50, 50) for _ in range(3)]
            total = 0.0
            for i in range(3):
                up, down = list(p), list(p)
                up[i] += h
                down[i] -= h
                total += (ref.turbulence(waves, up, 1.0, (5, 0, 0))[i]
                          - ref.turbulence(waves, down, 1.0, (5, 0, 0))[i]) / (2 * h)
            self.assertLess(abs(total), 1e-5)

    def test_waves_can_be_given(self):
        waves = {"waves": [{"k": [1.0, 0, 0], "e": [0, 1.0, 0], "phase": 0.0, "omega": 0.0}]}
        wind = ref.Wind({"gust_strength": 2.0, "waves": waves}, seed=1)
        close(self, wind.at((0, 0, 0), 0.0), (0.0, 2.0 * math.sqrt(6.0), 0.0))

    def test_wake_fades_to_nothing(self):
        self.assertEqual(ref.wake_speed(-0.1, 0.0, 8.0, 0.1), 0.0)
        self.assertEqual(ref.wake_speed(0.3, 0.0, 8.0, 0.1), 8.0)
        self.assertEqual(ref.wake_speed(5.0, 0.0, 8.0, 0.1), 0.0)

    def test_ground_effect(self):
        self.assertAlmostEqual(ref.ground_effect(0.12, 0.0), 1.0 / (1.0 - 0.25))
        self.assertAlmostEqual(ref.ground_effect(0.12, 100.0), 1.0, places=6)


class BatteryAndGround(unittest.TestCase):
    def test_voltage(self):
        self.assertAlmostEqual(ref.open_voltage_per_cell(1.0), 4.2)
        self.assertAlmostEqual(ref.open_voltage_per_cell(0.6), 3.85)
        self.assertAlmostEqual(ref.open_voltage_per_cell(0.0), 3.0)
        v = ref.loaded_voltage(16.0, 0.05, 200.0)
        self.assertAlmostEqual(v, 16.0 - 0.05 * 200.0 / v)

    def test_dropped_drone_comes_to_rest_upright(self):
        w = one(z=0.5)
        d = w.drones[0]
        w.fault(0, "drone_failure")
        w.run(4.0)
        self.assertAlmostEqual(d.pos[2], T["skid_height"], places=2)
        self.assertLess(ref.norm(d.vel), 0.02)
        self.assertLess(ref.norm(d.w), 0.05)
        self.assertGreater(ref.to_world(d.q, (0, 0, 1))[2], 0.999)
        self.assertTrue(d.crashed)  # 0.43 m of free fall is faster than 2 m/s


class Flights(unittest.TestCase):
    def test_fly_output(self):
        scenario = {"model": 4, "drone_types": {"d": {}},
                    "drones": [{"id": 2, "type": "d", "x": 1.0, "y": 2.0, "z": 3.0}]}
        out = ref.fly(scenario, [{"t": 0.5, "drone": 2, "kind": "velocity3", "c": 1.0}], 1.0)
        rows = out["drones"]["2"]
        self.assertEqual(len(out["t"]), 51)
        self.assertEqual(len(rows["pos"]), 51)
        close(self, rows["pos"][25], (1.0, 2.0, 3.0), places=3)  # ground effect at 3 m
        self.assertGreater(rows["pos"][-1][2], 3.05)
        json.dumps(out)

    def test_same_input_same_flight(self):
        def go():
            w = one(wind={"steady": [3.0, 0.0], "gust_strength": 1.0}, seed=7)
            w.command(0, "velocity3", 2.0, 1.0, 0.5)
            w.run(1.0)
            return w.drones[0].pos
        self.assertEqual(go(), go())


LEVEL, OVER = (1.0, 0.0, 0.0, 0.0), (0.0, 1.0, 0.0, 0.0)  # upright, on its back
WALL = {"type": "rect", "x": 12.0, "y": 0.0, "w": 1.0, "h": 20.0, "z1": 20.0}
ROOF = {"type": "rect", "x": 8.0, "y": 8.0, "w": 4.0, "h": 4.0, "z1": 3.0}


def site(drones=((10.0, 10.0, 5.0),), spec=None, **extra):
    """A 20 x 20 m world with default drones at the given places."""
    scenario = {"model": 4, "world": {"width": 20, "height": 20, "ceiling": 30},
                "drone_types": {"d": spec or {}},
                "drones": [{"id": i, "type": "d", "x": x, "y": y, "z": z}
                           for i, (x, y, z) in enumerate(drones)]}
    scenario.update(extra)
    return ref.World(scenario)


def what(world, kind="collision"):
    return [e for e in world.events if e["what"] == kind]


class Lying(unittest.TestCase):
    """Amendment 20."""

    def test_rest_on_the_back_on_the_tips(self):
        weight = T["mass"] * ref.G0
        here = (0.0, 0.0, 0.0)  # the rotor plane on the ground, feet up
        self.assertTrue(ref.at_rest(T, here, OVER, (0, 0, 0), (0.4, 0, 0), 0.0, weight))
        self.assertFalse(ref.at_rest(T, here, OVER, (0, 0, 0), (0.6, 0, 0), 0.0, weight))

    def test_centre_between_the_points_it_lies_on(self):
        self.assertTrue(ref.centre_between([(1, 1), (1, -1), (-1, 0)]))
        self.assertTrue(ref.centre_between([(1, 1), (1, -1), (-1, -1), (-1, 1)]))
        self.assertFalse(ref.centre_between([(1, 1), (1, -1), (2, 0)]))     # beside them
        self.assertFalse(ref.centre_between([(1, 0), (-1, 0)]))             # on a line

    def test_bounce_is_decided_by_the_centre(self):
        # one rolling point, in the rotor plane so that friction cannot lift it
        flat = dict(T, skid_height=0.0)
        only = [-9.0] * 2 + [0.0] + [-9.0] * 5
        foot = ref.contact_points(flat)[2]  # on the side that comes down
        for centre, bounce in ((-0.1, 0.0), (-0.25, 0.3)):
            _, v, w, approach, _ = ref.ground_contact(flat, (0.0, 0.0, -0.0005), LEVEL,
                                                      (0, 0, centre), (8.0, 0, 0), only)
            self.assertGreater(approach, 0.2)  # the point itself is fast either way
            self.assertAlmostEqual(ref.add(v, ref.cross(w, foot))[2], bounce * approach)


class Tops(unittest.TestCase):
    """Amendment 24."""

    def test_surface_under_a_point(self):
        w = site(obstacles=[ROOF])
        self.assertEqual(w.surface_under((10, 10, 3.0), 2.995), 3.0)
        self.assertEqual(w.surface_under((10, 10, 3.0), 2.98), 0.0)  # came from under it
        self.assertEqual(w.surface_under((13, 10, 3.0), 4.0), 0.0)
        ghost = site(obstacles=[ROOF], collisions="ignore")
        self.assertEqual(ghost.surface_under((10, 10, 3.0), 4.0), 0.0)

    def test_starts_standing(self):
        w = site(((2.0, 2.0, 0.0), (10.0, 10.0, 3.065)), obstacles=[ROOF])
        self.assertAlmostEqual(w.drones[0].pos[2], T["skid_height"])
        self.assertAlmostEqual(w.drones[1].pos[2], 3.0 + T["skid_height"])  # feet 5 mm in

    def test_ground_effect_over_a_top(self):
        roof = site(((10.0, 10.0, 3.3),), obstacles=[ROOF])
        ground = site(((2.0, 2.0, 0.3),))
        close(self, roof.ground_factors(roof.drones[0]), ground.ground_factors(ground.drones[0]))
        self.assertGreater(roof.ground_factors(roof.drones[0])[0], 1.005)

    def test_failed_drone_is_lost_at_its_first_touch(self):
        for height, cause, hits in ((0.08, "failure", 0), (3.0, "crash", 1)):
            w = site(((2.0, 2.0, height),))
            w.fault(0, "drone_failure")
            self.assertIsNone(w.drones[0].out)
            w.run(3.0)
            self.assertEqual([e["cause"] for e in what(w, "lost")], [cause])
            self.assertEqual(len(what(w)), hits)

    def test_soft_touchdown_gives_no_event(self):
        w = site(((10.0, 10.0, 3.2),), obstacles=[ROOF])
        w.command(0, "velocity3", 0.0, 0.0, -0.3)
        w.run(3.0)
        d = w.drones[0]
        self.assertEqual((w.events, d.out), ([], None))
        self.assertAlmostEqual(d.pos[2], 3.0 + T["skid_height"], places=3)


class Bumps(unittest.TestCase):
    """Amendment 25."""

    def test_box_contact(self):
        box = (0.0, 2.0, 0.0, 2.0, 0.0, 3.0)
        normal, depth = ref.box_contact(box, (-0.2, 1.0, 1.0), 0.3)
        close(self, normal + (depth,), (-1.0, 0.0, 0.0, 0.1))
        self.assertIsNone(ref.box_contact(box, (-0.4, 1.0, 1.0), 0.3))
        # centre inside: the nearest face, the top included, not the one on the ground
        self.assertEqual(ref.box_contact(box, (1.0, 1.0, 2.9), 0.3)[0], (0.0, 0.0, 1.0))
        self.assertEqual(ref.box_contact(box, (0.5, 1.0, 0.1), 0.3)[0], (-1.0, 0.0, 0.0))

    def test_slow_wall_bounces_fast_wall_crashes(self):
        for speed, crashed in ((1.0, False), (4.0, True)):
            w = site(((11.65, 10.0, 5.0),), obstacles=[WALL])
            d = w.drones[0]
            d.vel = (speed, 0.0, 0.0)
            w.run(1.0)
            self.assertEqual(d.crashed, crashed)
            self.assertLessEqual(d.pos[0], 12.0 - d.type["radius"] + 1e-3)
            self.assertEqual(what(w)[0]["with"], ("obstacle", 0))

    def test_impulse_at_the_rim_spins_an_off_centre_hit(self):
        w = site(((10.0, 10.0, 5.0),))
        d = w.drones[0]
        d.vel = (1.0, 0.6, 0.0)  # slides along the wall at -x: friction at the rim
        ref.bump(d, None, (-1.0, 0.0, 0.0))
        self.assertAlmostEqual(d.vel[0], -0.3)
        self.assertLess(d.vel[1], 0.6)
        self.assertGreater(abs(d.w[2]), 0.1)

    def test_two_drones_keep_their_momentum_and_share_the_push(self):
        w = site(((9.8, 10.0, 5.0), (10.2, 10.1, 5.0)))
        a, b = w.drones
        a.vel, b.vel = (1.0, 0.0, 0.0), (-0.5, 0.0, 0.0)
        before = ref.add(a.vel, b.vel)
        middle = ref.add(a.pos, b.pos)
        w.body_contacts()
        close(self, ref.add(a.vel, b.vel), before)          # equal masses
        close(self, ref.add(a.pos, b.pos), middle)
        self.assertAlmostEqual(math.dist(a.pos, b.pos), 2.0 * a.type["radius"])
        self.assertEqual((len(what(w)), a.touched, b.touched), (2, True, True))

    def test_obstacles_ignored_edges_still_bounce(self):
        w = site(((0.5, 10.0, 5.0),), obstacles=[WALL], collisions="ignore")
        d = w.drones[0]
        d.vel = (-5.0, 0.0, 0.0)
        w.run(0.2)
        self.assertFalse(d.crashed)
        self.assertGreaterEqual(d.pos[0], d.type["radius"] - 1e-9)

    def test_a_top_below_the_centre_is_left_to_the_feet(self):
        w = site(((10.0, 10.0, 3.0),), obstacles=[dict(ROOF, z1=2.995)])
        w.body_contacts()
        self.assertEqual(w.events, [])

    def test_ceiling_stops_the_climb_and_never_crashes(self):
        w = site(((10.0, 10.0, 29.5),))
        d = w.drones[0]
        d.vel = (0.0, 0.0, 9.0)
        w.run(0.2)
        self.assertLessEqual(d.pos[2], 30.0)
        self.assertEqual((d.crashed, d.touched), (False, False))

    def test_one_event_per_contact(self):
        w = site()
        for tick, events in ((0, 1), (1, 1), (21, 1), (42, 2)):
            w.tick = tick
            w.collided(w.drones[0], ("edge", 0), False)
            self.assertEqual(len(w.events), events)


class Wrecks(unittest.TestCase):
    """Amendment 26."""

    def test_comes_to_rest_and_stays(self):
        w = site(((10.0, 10.0, 2.0),), wind={"steady": [6.0, 0.0]})
        w.fault(0, "drone_failure")
        w.run(6.0)
        d = w.drones[0]
        self.assertTrue(d.still)
        self.assertEqual((d.vel, d.w, d.speeds), (ref.ZERO, ref.ZERO, [0.0] * 4))
        where = d.pos
        w.run(1.0)
        self.assertEqual(d.pos, where)

    def test_does_not_touch_drones_or_make_wake(self):
        w = site(((10.0, 10.0, 5.3), (10.0, 10.0, 5.0)))
        w.lose(w.drones[0], "crash")
        del w.events[:]
        w.update_wakes()
        self.assertEqual(w.drones[1].wake, [ref.ZERO] * 4)
        w.drones[1].pos = w.drones[0].pos
        w.body_contacts()
        self.assertEqual(w.events, [])

    def test_empty_battery_falls(self):
        spec = {"battery": {"capacity_wh": 0.005}}
        w = site(((10.0, 10.0, 8.0),), spec=spec)
        w.run(5.0)
        d = w.drones[0]
        self.assertEqual((d.out, d.still, d.crashed), ("battery", True, False))
        self.assertEqual(what(w), [])  # a wreck gives no events, however hard it lands


class PackAndMotors(unittest.TestCase):
    """Amendments 27 to 29."""

    def test_battery_defaults(self):
        d = one({"battery": {"capacity_wh": 10.0}}).drones[0]
        self.assertAlmostEqual(d.voltage, 3.8 * 4)
        w = one({"battery": {"capacity_wh": 10.0}})
        w.step_tick()
        self.assertAlmostEqual(w.drones[0].voltage, 4 * 4.2)  # no resistance
        self.assertRaises(ValueError, one, {"battery": {"cells": 4}})

    def test_without_a_block(self):
        w = one()
        w.step_tick()
        d = w.drones[0]
        self.assertEqual((d.voltage, d.charge), (3.8, 1.0))
        self.assertGreater(d.power, 0.0)

    def test_pack_that_cannot_give_the_power(self):
        self.assertAlmostEqual(ref.loaded_voltage(16.0, 1.0, 500.0), 8.0)

    def test_motor_levels_go_from_min_to_the_present_top(self):
        w = one()
        d = w.drones[0]
        w.command(0, "motors", 0.0, 0.5, 1.0, 1.0)
        w.fault(0, "motor_weak", strength=0.64)
        low, top = T["min_rotor_speed"], 0.8 * T["max_rotor_speed"]
        close(self, w.motor_commands(d), (low, 0.5 * (low + top), top, top))
        self.assertAlmostEqual(d.nominal_thrust(),
                               4 * T["thrust_coeff"] * T["max_rotor_speed"] ** 2)

    def test_rotor_damage_default_and_end(self):
        fault = {"fault": "rotor_damage", "drone": "all", "at": 0.1, "beam": 1, "duration": 0.2}
        w = site(faults=[fault])
        w.run(0.2)
        self.assertEqual(w.drones[0].health, [1.0, 0.5, 1.0, 1.0])
        w.run(0.2)
        self.assertEqual(w.drones[0].health, [1.0] * 4)

    def test_a_missing_rotor_is_an_error(self):
        fault = {"fault": "rotor_failure", "drone": "all", "at": 1.0, "beam": 4}
        self.assertRaises(ValueError, site, faults=[fault])

    def test_stopped_rotor_runs_down(self):
        w = one(ground_contact=False)
        d = w.drones[0]
        w.fault(0, "rotor_failure", rotor=2)
        w.step_tick()
        self.assertAlmostEqual(d.speeds[2], HOVER * math.exp(-ref.DT / T["motor_tau_down"]))


class NewFlights(unittest.TestCase):
    """The flights of part C do what their names say."""

    @staticmethod
    def fly(name):
        flights = json.loads((Path(__file__).parent / "flights.json").read_text(encoding="utf-8"))
        flight = next(f for f in flights["flights"] if f["name"] == name)
        world = ref.World(flight["scenario"])
        heights = []
        due = {}
        for c in flight["commands"]:
            due.setdefault(math.ceil(c["t"] * 50 - 1e-9) * 4, []).append(c)
        for tick in range(round(flight["seconds"] * 200)):
            for c in due.get(tick, []):
                world.command(c["drone"], c["kind"], c["a"], c["b"], c["c"], c["d"])
            world.step_tick()
            heights.append(world.drones[0].pos[2])
        return world, heights

    def test_slide_touchdown_ends_at_rest(self):
        w, _ = self.fly("slide-touchdown")
        d = w.drones[0]
        self.assertEqual((w.events, d.vel, d.w), ([], ref.ZERO, ref.ZERO))

    def test_roof_landing_and_leaving(self):
        w, heights = self.fly("roof-landing")
        self.assertAlmostEqual(min(heights), 3.0 + w.drones[0].type["skid_height"], places=3)
        self.assertEqual(w.events, [])
        self.assertGreater(heights[-1], 4.0)

    def test_bumps_fly_on(self):
        for name in ("wall-bump", "drone-bump"):
            w, _ = self.fly(name)
            self.assertTrue(what(w), name)
            self.assertEqual([d.out for d in w.drones], [None] * len(w.drones))

    def test_wall_crash_leaves_a_still_wreck(self):
        w, _ = self.fly("wall-crash")
        self.assertEqual((w.drones[0].out, w.drones[0].still), ("crash", True))

    def test_faults_and_battery_flights_stay_up(self):
        for name in ("weak-damaged", "tired-battery"):
            w, heights = self.fly(name)
            self.assertIsNone(w.drones[0].out)
            self.assertGreater(min(heights), 15.0)
        self.assertLess(w.drones[0].voltage, 15.0)  # the small pack sags


class Comparison(unittest.TestCase):
    """compare.py, used on the engine's trajectories."""

    def test_finds_the_largest_difference_and_when(self):
        scenario = {"model": 4, "drone_types": {"d": {}},
                    "drones": [{"id": 0, "type": "d", "x": 0.0, "y": 0.0, "z": 10.0}]}
        mine = ref.fly(scenario, [], 0.2)
        theirs = json.loads(json.dumps(mine))
        worst, first = compare.differences(mine, theirs)
        self.assertEqual((worst["pos"][0], first), (0.0, None))
        theirs["drones"]["0"]["pos"][5][1] += 0.002
        theirs["drones"]["0"]["quat"][7] = [-x for x in theirs["drones"]["0"]["quat"][7]]
        worst, first = compare.differences(mine, theirs)
        self.assertAlmostEqual(worst["pos"][0], 0.002)
        self.assertEqual(first, (mine["t"][5], "0"))
        self.assertAlmostEqual(worst["attitude"][0], 0.0)  # q and -q are the same attitude

    def test_every_flight_is_well_formed(self):
        path = Path(__file__).resolve().parent / "flights.json"
        flights = json.loads(path.read_text(encoding="utf-8"))["flights"]
        self.assertEqual(len(flights), 16)
        for f in flights:
            self.assertRegex(f["scenario"]["name"], "^[a-z0-9-]+$")  # the engine's rule
            ref.World(f["scenario"])


if __name__ == "__main__":
    unittest.main()
