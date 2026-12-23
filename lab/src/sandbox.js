// The visitor's own controller. It runs in a Worker inside an iframe that has no origin,
// no network and no way to the page: only numbers go in and come out.
"use strict";
(Lab => {
  const READY_MS = 4000, STEP_MS = 50;
  // STEP_MS is an average over the last second of flight, so one long break of a busy PC
  // doesn't stop good code.
  const SECOND = Lab.HZ;
  const FAST = 30;          // m/s, the most a command may ask

  const EXAMPLE = `// Called 50 times a second for each drone.
// d: x, y, altitude, vx, vy, vz, time, id, neighbours (dx, dy, dz, dvx, dvy, dvz)
// goal: [x, y, z]. memory: an object of your own, one per drone.
// Return the velocity you want: [vx, vy, vz] in m/s.
function control(d, goal, memory) {
  const dx = goal[0] - d.x, dy = goal[1] - d.y;
  const far = Math.hypot(dx, dy) || 1;
  const speed = Math.min(6, 0.8 * far);
  let up = goal[2] - d.altitude;
  for (const n of d.neighbours) {
    if (Math.hypot(n.dx, n.dy) < 8 && n.dz < 0) up = 2;  // the higher one climbs
  }
  return [speed * dx / far, speed * dy / far, up];
}
`;

  // Runs in the Worker, before the visitor's code. BYTES: the engine's maths as wasm.
  const HARNESS = `"use strict";
const __send = self.postMessage.bind(self), __stringify = JSON.stringify;
const __w = new WebAssembly.Instance(new WebAssembly.Module(BYTES), {}).exports;
if (__w._initialize) __w._initialize();
{ const M = Math, keep = ["PI", "E", "abs", "min", "max", "floor", "ceil", "round", "trunc", "sign", "sqrt", "imul"];
  const out = {};
  for (const k of keep) out[k] = M[k];
  out.sin = __w.lab_sin; out.cos = __w.lab_cos; out.exp = __w.lab_exp; out.log = __w.lab_log;
  out.atan2 = __w.lab_atan2; out.tan = x => out.sin(x) / out.cos(x); out.atan = x => out.atan2(x, 1);
  out.asin = x => out.atan2(x, M.sqrt(1 - x * x)); out.acos = x => out.atan2(M.sqrt(1 - x * x), x);
  out.hypot = (x = 0, y = 0, z) => z === undefined ? __w.lab_hypot(x, y) : __w.lab_hypot(__w.lab_hypot(x, y), z);
  out.pow = (x, y) => { if (y === M.floor(y) && M.abs(y) <= 64) { let r = 1; for (let k = 0; k < M.abs(y); k++) r *= x;
    return y < 0 ? 1 / r : r; } return out.exp(y * out.log(x)); };
  let s = SEED >>> 0 || 1;
  out.random = () => { s ^= s << 13; s >>>= 0; s ^= s >>> 17; s ^= s << 5; s >>>= 0; return s / 4294967296; };
  self.Math = Object.freeze(out);
  for (const k of ["Date", "performance", "Intl", "fetch", "XMLHttpRequest", "WebSocket", "EventSource",
    "importScripts", "indexedDB", "caches", "Worker", "SharedWorker", "BroadcastChannel", "navigator",
    "crypto", "setTimeout", "setInterval", "queueMicrotask", "WebTransport", "postMessage"]) {
    try { Object.defineProperty(self, k, { value: undefined, writable: false, configurable: false }); } catch (e) {}
  } }
const __state = new Map();
self.onmessage = e => {
  const { id, drones, goals } = e.data;
  __send({ id, began: true });
  try {
    const out = [];
    for (const d of drones) {
      let s = __state.get(d.id);
      if (!s) __state.set(d.id, s = { goal: 0, memory: {} });
      const all = goals[d.id], g = all[s.goal];
      if (all.length > 1 && Math.hypot(g[0] - d.x, g[1] - d.y) < 1.5 && Math.abs(g[2] - d.altitude) < 1.5) {
        s.goal = (s.goal + 1) % all.length;
      }
      const v = control(d, all[s.goal].slice(0, 3), s.memory);
      if (!Array.isArray(v) || v.length !== 3 || !v.every(x => typeof x === "number" && x - x === 0)) {
        throw new Error("control() must return three numbers, it gave " + String(__stringify(v)).slice(0, 80));
      }
      out.push(d.id, v[0], v[1], v[2]);
    }
    __send({ id, out });
  } catch (error) { __send({ id, error: String(error && error.message || error).slice(0, 300) }); }
};
`;

  // The page inside the iframe: makes the Worker and hands on one answer per question.
  const FRAME = `<!doctype html><meta http-equiv="Content-Security-Policy" content="default-src 'none'; script-src 'unsafe-inline' 'wasm-unsafe-eval' blob:; worker-src blob:"><script>
let worker = null, waiting = -1;
const say = m => parent.postMessage(m, "*");
addEventListener("message", e => {
  if (e.source !== parent) return;
  const m = e.data;
  if (m.code !== undefined) {
    try {
      worker = new Worker(URL.createObjectURL(new Blob([m.code], { type: "text/javascript" })));
    } catch (error) { say({ id: 0, error: "This browser can't run it safely: " + error.message }); return; }
    worker.onerror = e => { e.preventDefault(); say({ id: waiting < 0 ? 0 : waiting, error: String(e.message || "it does not load").slice(0, 300) + (e.lineno ? " (line " + Math.max(1, e.lineno - m.above) + ")" : "") }); };
    worker.onmessage = e => {
      const a = e.data;
      if (!a || a.id !== waiting) return;
      if (a.began === true) { say({ id: a.id, began: true }); return; }
      waiting = -1;
      if (typeof a.error === "string") say({ id: a.id, error: a.error.slice(0, 300) });
      else if (Array.isArray(a.out) && a.out.length <= 160) say({ id: a.id, out: a.out.map(Number) });
    };
  } else if (worker) { waiting = m.id; worker.postMessage(m); }
});
say("here");
<\/script>`;

  class Sandbox {
    // code: the visitor's text. info: [{ id, goals }]. Resolves when it is loaded.
    static async start(code, info, seed) {
      if (code.length > Lab.MOST_CODE) throw new Error("The controller is too long.");
      if (/\*\*/.test(code)) throw new Error("Please write Math.pow(a, b) instead of a ** b: it differs between browsers.");
      const box = new Sandbox();
      box.goals = info.map(i => i.goals.map(g => g.slice(0, 3)));
      box.next = 1;
      box.times = [];         // ms each of the last steps took, at most a second of flight
      box.frame = document.createElement("iframe");
      box.frame.setAttribute("sandbox", "allow-scripts");
      box.frame.title = "Your controller runs here";
      box.frame.hidden = true;
      box.frame.srcdoc = FRAME;
      box.hear = e => { if (e.source === box.frame.contentWindow && box.answer) box.answer(e.data); };
      addEventListener("message", box.hear);
      try {
        const here = box.wait(m => m === "here", READY_MS, "The sandbox does not start in this browser.");
        document.body.append(box.frame);
        await here;
        const bytes = Array.from(atob(Lab.mathsWasm), c => c.charCodeAt(0));
        const above = HARNESS.replace("BYTES", "new Uint8Array([" + bytes + "])").replace("SEED", String(seed));
        box.frame.contentWindow.postMessage({ code: above + code, above: above.split("\n").length - 1 }, "*");
        await box.ask([], READY_MS);
      } catch (e) {
        box.stop();
        throw e;
      }
      return box;
    }

    // id: the question. Its time starts when the Worker says it began: on a slow PC without a
    // graphics card the question alone can be 90 ms on its way. Only the first word counts,
    // and code that never says it pays for the whole wait.
    wait(fits, ms, late, id) {
      return new Promise((resolve, reject) => {
        // Counted in ticks of 10 ms, so that time the page itself is busy drawing is not
        // held against the visitor's code.
        let ticks = 0, began = id === undefined;
        const timer = setInterval(() => {
          if (++ticks * 10 <= (began ? ms : READY_MS)) return;
          clearInterval(timer);
          this.answer = null;
          reject(new Error(late));
        }, 10);
        this.answer = m => {
          if (m && m.began === true) {
            if (!began && m.id === id) { began = true; ticks = 0; }
            return;
          }
          if (!fits(m)) return;
          clearInterval(timer);
          this.took = ticks * 10;
          this.answer = null;
          resolve(m);
        };
      });
    }

    // ms: a limit of its own, for loading. Without it: what is left of the last second.
    async ask(drones, ms) {
      const id = this.next++;
      const left = ms ?? STEP_MS * SECOND - this.times.reduce((a, b) => a + b, 0);
      const reply = this.wait(m => m && (m.id === id || (m.id === 0 && m.error)), left,
        `Stopped: too slow. A step may take ${STEP_MS} ms, on average over a second of flight.`, id);
      this.frame.contentWindow.postMessage({ id, drones, goals: this.goals }, "*");
      const m = await reply;
      if (ms === undefined && this.times.push(this.took) >= SECOND) this.times.shift();
      if (m.error) throw new Error(m.error);
      return m.out;
    }

    // Commands for one step. Anything odd is refused here again: the answer is a stranger's.
    async step(drones) {
      const out = await this.ask(drones), commands = [];
      if (!Array.isArray(out) || out.length !== drones.length * 4) throw new Error("It gave a wrong answer.");
      drones.forEach((d, k) => {
        const v = out.slice(4 * k + 1, 4 * k + 4);
        if (out[4 * k] !== d.id || !v.every(Number.isFinite)) throw new Error("It gave a wrong answer.");
        const [a, b, c] = v.map(x => Math.min(FAST, Math.max(-FAST, x)));
        commands.push({ id: d.id, a, b, c });
      });
      return commands;
    }

    stop() {
      removeEventListener("message", this.hear);
      this.frame.remove();
      this.answer = null;
    }
  }

  Object.assign(Lab, { Sandbox, EXAMPLE });
})(globalThis.Lab);
