// The built-in pilots. They see what the sensors report, never the truth. Only exact
// maths (build.py checks) and the engine's own functions, so they do the same everywhere.
"use strict";
(Lab => {
  const clamp = (x, low, high) => Math.min(high, Math.max(low, x));

  // Flies to its goals one after the other and heeds nobody.
  class Straight {
    constructor(info, maths) {
      this.info = info;
      this.maths = maths;
      this.state = { goal: 0, wait: 0 };
    }

    step(obs) {
      const { goals, loop, speed } = this.info, s = this.state;
      let [gx, gy, gz, land] = goals[s.goal];
      let dx = gx - obs.x, dy = gy - obs.y, dz = gz - obs.altitude;
      let far = this.maths.hypot(dx, dy);
      if (land) {
        if (s.wait > 0 || far < 0.4) s.wait++;
        if (s.wait > 0) {     // down onto the roof, a rest there, and on
          const pull = clamp(far, 0, 1) / (far || 1);
          if (s.wait < 400) return { a: dx * pull, b: dy * pull, c: -0.8 };
          s.wait = 0;
          s.goal = (s.goal + 1) % goals.length;
        }
      } else if (far < 1.5 && Math.abs(dz) < 1.5 && goals.length > 1) {
        s.goal = s.goal + 1 < goals.length ? s.goal + 1 : loop ? 0 : s.goal;
      }
      [gx, gy, gz] = goals[s.goal];
      dx = gx - obs.x;
      dy = gy - obs.y;
      dz = gz - obs.altitude;
      far = this.maths.hypot(dx, dy);
      const v = Math.min(speed, 0.8 * far) / (far || 1);
      return { a: v * dx, b: v * dy, c: clamp(1.2 * dz, -2, 2) };
    }

    save() { return { ...this.state }; }
    load(state) { this.state = { ...state }; }
  }

  // The rule the rulebook work found: when two will be closest within 2 s, less than 4 m
  // apart level and 2.5 m in height, the higher one climbs.
  class Clear extends Straight {
    step(obs) {
      const go = super.step(obs);
      for (const n of obs.neighbours) {
        const closing = n.dx * n.dvx + n.dy * n.dvy + n.dz * n.dvz;
        const speed2 = n.dvx * n.dvx + n.dvy * n.dvy + n.dvz * n.dvz;
        if (closing > 0 || speed2 < 1e-9) continue;
        const t = -closing / speed2;
        if (t > 2 || this.maths.hypot(n.dx + n.dvx * t, n.dy + n.dvy * t) >= 4
          || Math.abs(n.dz + n.dvz * t) >= 2.5) continue;
        if (n.dz < 0) return { ...go, c: 2 };
      }
      return go;
    }
  }

  // Pushed away by whoever is near, as if by a spring.
  class Push extends Straight {
    step(obs) {
      const go = super.step(obs);
      for (const n of obs.neighbours) {
        const d = Math.max(0.1, Math.sqrt(n.dx * n.dx + n.dy * n.dy + n.dz * n.dz));
        if (d >= 8) continue;
        const push = 7 * (1 - d / 8) / d;
        go.a -= push * n.dx;
        go.b -= push * n.dy;
        go.c -= 0.5 * push * n.dz;
      }
      const v = this.maths.hypot(go.a, go.b), most = this.info.speed;
      if (v > most) {
        go.a *= most / v;
        go.b *= most / v;
      }
      go.c = clamp(go.c, -2, 2);
      return go;
    }
  }

  Lab.PILOTS = {
    straight: { title: "Ignores the others", make: Straight },
    clear: { title: "The higher one climbs", make: Clear },
    push: { title: "Pushes away", make: Push },
  };
})(globalThis.Lab);
