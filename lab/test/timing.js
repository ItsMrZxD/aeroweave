// Where the time of a step with own code goes: node lab/test/timing.js [chrome edge firefox]
// Flies the example in a copy of the page that notes the time at every hop and never stops
// slow code. The page itself (lab/dist/lab.html) is not changed.
"use strict";
const fs = require("fs"), os = require("os"), path = require("path"), { pathToFileURL } = require("url");
const { Browser, PAGE, found, pause } = require("./browser.js");
const COPY = path.resolve(__dirname, "..", "..", "build", "lab", "timing.html");
const SECONDS = 8, NOW = "(performance.timeOrigin + performance.now())";

function copy() {
  let text = fs.readFileSync(path.resolve(__dirname, "..", "dist", "lab.html"), "utf-8");
  const change = (from, to) => {
    if (text.split(from).length !== 2) throw new Error("not exactly once in the page: " + from);
    text = text.replace(from, () => to);
  };
  change("STEP_MS = 50;", "STEP_MS = 1e6;");
  // page: asks
  change("this.frame.contentWindow.postMessage({ id, drones, goals: this.goals }, \"*\");",
    `const asked = ${NOW}; this.frame.contentWindow.postMessage({ id, drones, goals: this.goals }, "*");`);
  change("const m = await reply;",
    `const m = await reply; if (m.t && ms === undefined) (globalThis.TIMES ||= []).push([asked, ...m.t, ${NOW}, this.took]);`);
  // frame: hands on, both ways
  change("waiting = m.id; worker.postMessage(m);", `waiting = m.id; there = ${NOW}; worker.postMessage(m);`);
  change("let worker = null,", "let there = 0, worker = null,");
  change("say({ id: a.id, out: a.out.map(Number) })", `say({ id: a.id, out: a.out.map(Number), t: [there, ...a.t, ${NOW}] })`);
  // worker: starts and ends
  change("const __send = self", "const __now = (p => () => p.timeOrigin + p.now())(performance);\nconst __send = self");
  change("const { id, drones, goals } = e.data;", "const { id, drones, goals } = e.data, __t = __now();");
  change("__send({ id, out });", "__send({ id, out, t: [__t, __now()] });");
  fs.mkdirSync(path.dirname(COPY), { recursive: true });
  fs.writeFileSync(COPY, text);
  return pathToFileURL(COPY).href;
}

const middle = (list, part = 0.5) => [...list].sort((a, b) => a - b)[Math.min(list.length - 1, Math.floor(list.length * part))] ?? NaN;
const two = list => `${middle(list).toFixed(1)} / ${middle(list, 0.95).toFixed(1)}`;

async function measure(name, page, what, { draw = true, code = null } = {}) {
  const b = await Browser.open(name);
  try {
    await b.lab("", page);
    await b.eval(`void (() => {
      const V = Lab.View.prototype, draw = V.draw;
      globalThis.DRAWS = []; globalThis.PICTURES = [];
      V.draw = function (...a) { const t = performance.now(); if (${draw}) draw.apply(this, a); DRAWS.push(performance.now() - t); };
      let last = 0; const f = t => { if (last) PICTURES.push(t - last); last = t; requestAnimationFrame(f); }; requestAnimationFrame(f);
    })()`);
    await b.eval(`void (document.getElementById('own').open = true, document.getElementById('code').value = ${code ? JSON.stringify(code) : "Lab.EXAMPLE"})`);
    await b.press("#runCode");
    await b.until("globalThis.TIMES && TIMES.length > 0", 60000);
    await b.eval("void (TIMES.length = 0, DRAWS.length = 0, PICTURES.length = 0)");
    await pause(SECONDS * 1000);
    const { times, draws, pictures, says } = await b.eval(
      "({ times: TIMES, draws: DRAWS, pictures: PICTURES, says: document.getElementById('codeSays').textContent })");
    const gap = (i, j) => two(times.map(t => t[j] - t[i]));
    // What the page's own limit counts: the sum over any 50 steps in a row, 2500 at most.
    let most = 0;
    for (let i = 0; i < times.length; i++) most = Math.max(most, times.slice(Math.max(0, i - 49), i + 1).reduce((a, t) => a + t[6], 0));
    console.log(`${name}, ${what}: ${times.length} steps in ${SECONDS} s; middle / slowest 5 %, ms`);
    console.log(`  whole step ${gap(0, 5)} = page to frame ${gap(0, 1)}, to worker ${gap(1, 2)}, the code ${gap(2, 3)}, to frame ${gap(3, 4)}, to page ${gap(4, 5)}`);
    console.log(`  counted by the limit ${two(times.map(t => t[6]))}, most in 50 steps ${most} of 2500; drawing call ${two(draws)}, between pictures ${two(pictures)}; page says "${says}"`);
  } finally { await b.close(); }
}

(async () => {
  console.log(`${os.cpus().length} x ${os.cpus()[0].model}`);
  const page = copy(), names = process.argv.slice(2).length ? process.argv.slice(2) : ["chrome"];
  for (const name of names) {
    if (!found(name)) { console.log(name + " is not on this machine"); continue; }
    await measure(name, page, "example, as it is");
    await measure(name, page, "example, nothing drawn", { draw: false });
    await measure(name, page, "code that does nothing", { code: "function control() { return [0, 0, 0]; }" });
  }
})().catch(e => { console.error(e); process.exit(1); });
