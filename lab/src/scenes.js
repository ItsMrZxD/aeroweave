// The scenes: each makes a scenario for the engine and says where every drone goes.
// Only exact maths here (build.py checks), so a scene is the same on every machine.
"use strict";
(Lab => {
  const WATCHER = 999;    // a drone nobody sees, far away: a run ends when no drone is left,
                          // and a last wreck should still reach the ground
  const SIZE = 300, MID = 150;
  const HZ = 50, SECONDS = 60;

  // Real drones: numbers and their sources are in docs/guide.md, model 4, and
  // scenarios/3d/rotor-lab.json.
  const SENSORS = { position_noise: 0.05, velocity_noise: 0.05, heading_noise: 0.01,
    neighbour_range: 25, neighbour_noise: 0.05 };
  const TYPES = {
    camera: { mass: 1.28, inertia: [0.0095, 0.0095, 0.017],
      rotors: { count: 4, arm: 0.177, radius: 0.1194 }, thrust_coeff: 1.096e-05,
      torque_coeff: 1.91e-07, rotor_inertia: 5e-05, max_rotor_speed: 870, min_rotor_speed: 130,
      motor_tau_up: 0.05, motor_tau_down: 0.07, zero_thrust_pitch: 0.036, rotor_drag: 0.000125,
      translational_lift: 0.017, drag_area: [0.0197, 0.0197, 0.025], skid_height: 0.12,
      battery: { capacity_wh: 68, cells: 4, resistance: 0.05, idle_power: 10, efficiency: 0.73 },
      max_speed: 16, max_accel: 5, max_tilt: 0.611, max_climb: 5, max_descent: 3,
      response_time: 0.5, crash_speed: 3 },
    palm: { mass: 0.045, inertia: [2.3951e-05, 2.3951e-05, 3.2347e-05],
      rotors: { count: 4, arm: 0.05, radius: 0.0275 }, thrust_coeff: 3.72e-08,
      torque_coeff: 1.38e-10, rotor_inertia: 5e-08, max_rotor_speed: 2900, min_rotor_speed: 200,
      motor_tau_up: 0.05, motor_tau_down: 0.05, zero_thrust_pitch: 0.01, rotor_drag: 1.2e-06,
      translational_lift: 0.0006, drag_area: [0.0015, 0.0015, 0.005], skid_height: 0.02,
      battery: { capacity_wh: 1.295, cells: 1, resistance: 0.08, idle_power: 1, efficiency: 0.33 },
      max_speed: 3, max_accel: 8, max_tilt: 1.1, max_climb: 2, max_descent: 1.5,
      response_time: 0.25, crash_speed: 3 } };

  const box = (x, y, w, h, z1) => ({ type: "rect", x: MID + x, y: MID + y, w, h, z0: 0, z1 });
  const at = (x, y, z) => [MID + x, MID + y, z];

  // Each returns { obstacles, drones: [{ type, from, goals, loop, speed, land }] }, places
  // measured from the middle. n is the number of drones asked for.
  const SCENES = {
    alone: { title: "Alone", drones: [1, 1, 1], pilot: "straight", radius: 24,
      look: "One camera drone flies round a tower. Break something and see how long it lasts.",
      make: () => ({ obstacles: [box(-4, -4, 8, 8, 14)],
        drones: [{ type: "camera", from: at(10, -10, 8), speed: 6, loop: true,
          goals: [at(10, 10, 8), at(-10, 10, 10), at(-10, -10, 8), at(10, -10, 6)] }] }) },

    crossing: { title: "Crossing", drones: [4, 10, 30], pilot: "clear", radius: 42,
      look: "Everyone flies through the same middle. How many can it take?",
      make: (n, m) => ({ obstacles: [], drones: Array.from({ length: n }, (_, i) => {
        const a = 6.283185307179586 * i / n, out = 26 + 1.7 * (i * 5 % 7);
        const x = out * m.cos(a), y = out * m.sin(a), z = 10 + 0.4 * (i * 3 % 7);
        return { type: "camera", from: at(x, y, z), goals: [at(-x, -y, z), at(x, y, z)], loop: true,
          speed: 6 + 0.5 * (i % 3) };
      }) }) },

    above: { title: "Close above", drones: [2, 2, 2], pilot: "straight", radius: 12,
      look: "A camera drone passes 1 m above a palm-size one. Its air pushes the small one down.",
      make: () => ({ obstacles: [], drones: [
        { type: "palm", from: at(0, 0, 1.4), goals: [at(0, 0, 1.4)], speed: 2 },
        { type: "camera", from: at(-14, 0, 2.4), goals: [at(0, 0, 2.4), at(14, 0, 2.4), at(0, 0, 2.4), at(-14, 0, 2.4)],
          loop: true, speed: 4 }] }) },

    corner: { title: "City corner", drones: [2, 6, 16], pilot: "clear", radius: 42,
      look: "Streets between blocks. The drones only notice each other within 10 m.",
      range: 10,
      make: n => ({ obstacles: [box(-46, -46, 40, 40, 18), box(6, -46, 40, 40, 24),
        box(-46, 6, 40, 40, 24), box(6, 6, 40, 40, 14)],
        drones: Array.from({ length: n }, (_, i) => {
          const k = i % 4, out = 20 + 7 * Math.floor(i / 4), z = 8 + 0.5 * (i % 3);
          const [x, y] = [[-1, 0], [0, -1], [1, 0], [0, 1]][k];
          const side = k % 2 ? [x * out + 1, y * out] : [x * out, y * out + 1];
          return { type: "camera", from: at(side[0], side[1], z), loop: true, speed: 6,
            goals: [at(k % 2 ? 1 : -x * 38, k % 2 ? -y * 38 : 1, z),
              at(k % 2 ? 1 : x * 38, k % 2 ? y * 38 : 1, z)] };
        }) }) },

    roof: { title: "Rooftop landing", drones: [1, 1, 1], pilot: "straight", radius: 20, gust: 1.5,
      look: "A landing on a small roof in gusty wind. Then it takes off and tries again.",
      make: () => ({ obstacles: [box(-2, -2, 4, 4, 8), box(6, -9, 8, 18, 13)],
        drones: [{ type: "camera", from: at(-16, -8, 13), speed: 4, loop: true,
          goals: [[...at(0, 0, 11), "land"], at(-14, 6, 13)] }] }) },
  };

  // config: { scene, drones, seed, wind: { speed, from, gust } }. m: the engine's maths.
  function makeScene(config, m) {
    const scene = SCENES[config.scene], made = scene.make(config.drones, m);
    const { speed, from, gust } = config.wind, a = 0.017453292519943295 * from;
    const sensors = { ...SENSORS, neighbour_range: scene.range || SENSORS.neighbour_range };
    const types = {};
    for (const d of made.drones) types[d.type] = { ...TYPES[d.type], sensors };
    types.watcher = { ...TYPES.camera, battery: undefined };
    delete types.watcher.battery;
    const drones = made.drones.map((d, i) => ({ id: i, type: d.type, x: d.from[0], y: d.from[1],
      z: d.from[2], heading: m.atan2(d.goals[0][1] - d.from[1], d.goals[0][0] - d.from[0]) }));
    drones.push({ id: WATCHER, type: "watcher", x: 8, y: 8, z: 1 });
    return { scenario: { format: 1, name: "lab-" + config.scene, model: 4,
      world: { width: SIZE, height: SIZE, ceiling: 60 }, control_hz: HZ, time_limit: SECONDS,
      collisions: "crash", obstacles: made.obstacles, drone_types: types, drones,
      // The wind is given by where it comes from, 0 = from +x.
      wind: { steady: [-speed * m.cos(a), -speed * m.sin(a)], gust_strength: gust, gust_time: 4 } },
    pilots: made.drones.map((d, i) => ({ id: i, goals: d.goals, loop: !!d.loop, speed: d.speed })) };
  }

  Object.assign(Lab, { SCENES, WATCHER, HZ, SECONDS, MID, makeScene });
})(globalThis.Lab);
