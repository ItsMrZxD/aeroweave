// One run: the same config gives the same bits on every machine.
//
// config: { scene, drones, seed, pilot, wind: { speed, from, gust },
//           breaks: [{ step, what, drone, strength, beam }],   drone -1 = all of them
//           without: [{ step, cause }] }
"use strict";
(Lab => {
  const { AW } = Lab;
  const KEEP = 50;        // steps between two snapshots

  // What a visitor can break. strength and beam as the engine takes them.
  const BREAKS = {
    motor: { title: "Motor out", said: "a dead motor", kind: AW.AW_FAULT_ROTOR_FAILURE },
    blade: { title: "Chipped propeller", said: "a chipped propeller",
      kind: AW.AW_FAULT_ROTOR_DAMAGE, strength: 0.55 },
    weak: { title: "Weak motors", said: "weak motors", kind: AW.AW_FAULT_MOTOR_WEAK, strength: 0.35 },
    jump: { title: "GPS jumps 10 m", said: "the GPS jump", kind: AW.AW_FAULT_GPS_JUMP, strength: 10 },
    noise: { title: "GPS gets noisy", said: "the noisy GPS", kind: AW.AW_FAULT_GPS_NOISE, strength: 100 },
    gone: { title: "GPS gone", said: "the lost GPS", kind: AW.AW_FAULT_GPS_DROPOUT },
    battery: { title: "Battery runs dry", said: "the dying battery",
      kind: AW.AW_FAULT_BATTERY_DRAIN, strength: 200 },
    off: { title: "All motors off", said: "all motors off", kind: AW.AW_FAULT_DRONE_FAILURE },
  };

  // What can be taken away to see what it did.
  const CAUSES = {
    breaks: { title: "Everything you broke", kinds: [AW.AW_OVR_NO_FAULTS] },
    wind: { title: "Wind", kinds: [AW.AW_OVR_NO_WIND] },
    downwash: { title: "Air from other drones", kinds: [AW.AW_OVR_NO_DOWNWASH] },
    sensors: { title: "Sensor errors", kinds: [AW.AW_OVR_PERFECT_POSITION, AW.AW_OVR_PERFECT_VELOCITY,
      AW.AW_OVR_PERFECT_HEADING, AW.AW_OVR_PERFECT_NEIGHBOURS, AW.AW_OVR_PERFECT_ALTITUDE] },
  };

  class Run {
    constructor(engine, config) {
      this.config = JSON.parse(JSON.stringify({ breaks: [], without: [], ...config }));
      const { scenario, pilots } = Lab.makeScene(this.config, engine.maths);
      this.engine = engine;
      this.scenario = scenario;
      this.info = pilots;
      this.count = pilots.length;       // drones a visitor sees; ids 0 to count - 1
      this.world = engine.create(scenario, this.config.seed);
      const kind = Lab.PILOTS[this.config.pilot];
      this.pilots = kind ? pilots.map(p => new kind.make(p, engine.maths)) : null;
      this.hash = new Lab.Sha256();
      this.step = 0;
      this.frames = [];                 // per step: what the picture needs, count x 9 numbers
      this.digests = [""];              // the fingerprint after every step
      this.commands = [];               // per step, for the flight file
      this.events = [];
      this.snapshots = [];
      this.record();
      this.keep();
    }

    destroy() { this.world.destroy(); }

    get over() { return this.world.done; }

    // Sensor readings of the drones that still fly, as the pilots get them.
    observe() {
      const near = new Map();
      for (const n of this.world.neighbours3()) {
        if (!near.has(n.observer_id)) near.set(n.observer_id, []);
        near.get(n.observer_id).push({ id: n.other_id, dx: n.dx, dy: n.dy, dz: n.dz,
          dvx: n.dvx, dvy: n.dvy, dvz: n.dvz });
      }
      const out = [];
      for (const o of this.world.observations3()) {
        if (o.drone_id >= this.count || this.status(o.drone_id) !== 0) continue;
        out.push({ id: o.drone_id, time: this.step / Lab.HZ, x: o.x, y: o.y, z: o.z, vx: o.vx,
          vy: o.vy, vz: o.vz, heading: o.heading, battery: o.battery, altitude: o.altitude,
          gps: (o.flags & AW.AW_OBS_POSITION) !== 0, neighbours: near.get(o.drone_id) || [] });
      }
      return out;
    }

    status(id) { return this.frames[this.step][id * 9 + 7]; }

    // One control step with the built-in pilots.
    next() {
      this.start();
      this.advance(this.observe().map(o => ({ id: o.id, ...this.pilots[o.id].step(o) })));
    }

    // Breaks and take-aways due now. Before observe().
    start() {
      for (const w of this.config.without) {
        if (w.step === this.step) for (const k of CAUSES[w.cause].kinds) this.world.override(k);
      }
      for (const b of this.config.breaks) if (b.step === this.step) this.inject(b);
    }

    inject(b) {
      const { kind, strength = 0 } = BREAKS[b.what];
      for (let i = 0; i < this.count; i++) {
        if (b.drone === -1 || b.drone === i) this.world.inject(kind, i, strength, 0);
      }
    }

    // commands: [{ id, a, b, c }], a velocity each (m/s; c is up).
    advance(commands) {
      const list = commands.map(c => ({ drone_id: c.id, kind: AW.AW_CMD_VELOCITY3, a: c.a, b: c.b, c: c.c }));
      this.world.step3(list);
      this.commands[this.step] = commands.map(c => [c.id, c.a, c.b, c.c]);
      this.step++;
      this.record();
      for (const e of this.world.events()) {
        if (e.drone_id < this.count) {
          this.events.push({ step: this.step, type: e.type, drone: e.drone_id, other: e.other_id,
            value: e.value });
        }
      }
      this.hash.update(this.world.truth3Bytes()).update(this.world.truth4Bytes());
      this.digests[this.step] = this.hash.hex().slice(0, 12);
      if (this.step % KEEP === 0) this.keep();
    }

    record() {
      const place = this.world.truth3(), body = this.world.truth4();
      const f = new Float32Array(this.count * 9);
      for (let i = 0; i < this.count; i++) {
        const p = place[i], b = body[i];
        f.set([p.x, p.y, p.z, b.qw, b.qx, b.qy, b.qz, p.status, p.battery], i * 9);
      }
      this.frames[this.step] = f;
    }

    keep() {
      if (!this.pilots) return;
      this.snapshots[this.step / KEEP] = { bytes: this.world.snapshot(), hash: this.hash.clone(),
        pilots: this.pilots.map(p => p.save()), events: this.events.length };
    }

    // Back (or forward) to a step, by the nearest snapshot. What came later is forgotten.
    seek(step) {
      if (step < this.step) {
        const k = Math.floor(step / KEEP), s = this.snapshots[k];
        this.world.restore(s.bytes);
        this.world.events();
        this.hash = s.hash.clone();
        this.pilots.forEach((p, i) => p.load(s.pilots[i]));
        this.step = k * KEEP;
        this.events.length = s.events;
        this.snapshots.length = k + 1;
        for (const list of [this.frames, this.digests]) list.length = this.step + 1;
        this.commands.length = this.step;
      }
      while (this.step < step && !this.over) this.next();
      return this;
    }

    // Break something now. What was broken later than now is dropped: that future is gone.
    break(what, drone) {
      this.config.breaks = this.config.breaks.filter(b => b.step < this.step || b.step === this.step);
      this.config.breaks.push({ step: this.step, what, drone });
    }

    // The first time each drone was lost: { step, drone, cause, hit, other }.
    losses() {
      const out = [];
      for (const e of this.events) {
        if (e.type !== AW.AW_EV_DRONE_LOST || out.some(l => l.drone === e.drone)) continue;
        const hit = this.events.filter(c => c.type === AW.AW_EV_COLLISION && c.drone === e.drone
          && c.step === e.step).pop();
        out.push({ step: e.step, drone: e.drone, reason: e.value, hit: hit ? hit.value : null,
          other: hit && hit.other >= 0 ? hit.other : null });
      }
      return out;
    }

    // Everything the PC's own engine needs to fly it again (lab/test/native_check.py).
    flightFile() {
      return { format: 1, scenario: this.scenario, seed: this.config.seed, count: this.count,
        commands: this.commands,
        faults: this.config.breaks.filter(b => b.step < this.step).map(b => ({ step: b.step,
          drone: b.drone, kind: BREAKS[b.what].kind, strength: BREAKS[b.what].strength || 0 })),
        overrides: this.config.without.filter(w => w.step < this.step).flatMap(
          w => CAUSES[w.cause].kinds.map(kind => ({ step: w.step, kind }))),
        steps: this.step, fingerprint: this.digests[this.step] };
    }
  }

  Object.assign(Lab, { Run, BREAKS, CAUSES });
})(globalThis.Lab);
