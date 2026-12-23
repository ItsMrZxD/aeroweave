// The pass marks that need a browser: node lab/test/test_browsers.js [chrome edge firefox]
// Prints a line per check; exit code 1 if one misses.
"use strict";
const fs = require("fs"), path = require("path");
const { Browser, found, pause } = require("./browser.js");
const links = JSON.parse(fs.readFileSync(path.join(__dirname, "links.json"), "utf-8"));
const SHOTS = path.resolve(__dirname, "..", "..", "build", "lab", "shots");

let missed = 0;
const row = (name, mark, ok, text) => {
  if (!ok) missed++;
  console.log(`${ok ? "pass" : "MISS"}  ${name.padEnd(8)} ${mark.padEnd(22)} ${text}`);
};
const story = "(document.getElementById('story').hidden ? '' : document.getElementById('story').textContent)";

// Code that tries to get out, and what the lab must do with it.
const FN = "function control(d, goal, memory) {";
const HOSTILE = {
  "endless loop": FN + " while (true) {} }",
  "loop while loading": "while (true) {}\n" + FN + " return [0, 0, 0]; }",
  "fetch": FN + " fetch('https://example.com/x'); return [0, 0, 0]; }",
  "fetch by the prototype": FN + " Object.getPrototypeOf(Object.getPrototypeOf(self)).fetch('https://example.com/y'); return [1, 0, 0]; }",
  "WebSocket": FN + " new WebSocket('wss://example.com'); return [0, 0, 0]; }",
  "importScripts": FN + " importScripts('https://example.com/a.js'); return [0, 0, 0]; }",
  "import()": FN + " import('https://example.com/b.js'); return [1, 0, 0]; }",
  "parent and top": FN + " parent.document.title = 'taken'; top.location = 'https://example.com'; return [0, 0, 0]; }",
  "storage": FN + " localStorage.x = 1; return [0, 0, 0]; }",
  "leaving the script": FN + " return [1, 0, 0]; }\n//</scr" + "ipt><scr" + "ipt>parent.postMessage('x','*')</scr" + "ipt>",
  "flood of messages": "const P = Object.getPrototypeOf(self);\n" + FN
    + " try { for (let i = 0; i < 2000; i++) (P.postMessage || (() => 0)).call(self, { id: 1, out: [9, 9, 9, 9] }); } catch (e) {} return [1, 0, 0]; }",
  "forged answers": "self.onmessage = e => { __send({ id: e.data.id, out: ['<img src=x onerror=alert(1)>', {}, null, 1e999] }); };\n" + FN + " return [0, 0, 0]; }",
  "huge answer": FN + " return new Array(5e6).fill(1); }",
  "not numbers": FN + " return [NaN, Infinity, 'x']; }",
  "eval": FN + " return eval('[1, 0, 0]'); }",
};

async function same(b, name) {
  let good = 0;
  const flights = [];
  for (const link of links) {
    await b.lab(link);
    if (name === names[0]) flights.push(await b.eval("(Lab.page.B || Lab.page.A).flightFile()"));
    if (await b.eval("document.getElementById('print').textContent.startsWith('Same flight')")) good++;
  }
  if (flights.length) {       // for native_check.py: the same on the machine's own engine
    fs.mkdirSync(path.dirname(SHOTS), { recursive: true });
    fs.writeFileSync(path.join(path.dirname(SHOTS), "flights.json"), JSON.stringify(flights));
  }
  row(name, "1 same bits", good === links.length, `${good} of ${links.length} links give their fingerprint`);
  const wrong = JSON.parse(Buffer.from(links[0].slice(4), "base64url"));
  wrong[9] = "000000000000";
  await b.lab("#v1." + Buffer.from(JSON.stringify(wrong)).toString("base64url"));
  row(name, "1 a wrong one", /not the same flight/.test(await b.eval(story)), "a link with a false fingerprint is called out");
}

async function firstMinute(b, name) {
  await b.lab();
  await b.until("Lab.page.at > 30");
  await b.press("#breaks button[data-what=motor]");
  await b.until("Lab.page.A.losses().length > 0 && !document.getElementById('story').hidden", 30000);
  await b.press("#story button.main");
  const text = await b.until(`/The cause:|No single cause/.test(${story}) && ${story}`);
  row(name, "6 first minute", /The cause: a dead motor/.test(text), "1 click to the crash, 1 more to: " + (text.match(/The cause[^.]*/) || text));
  // The link of this very crash, opened again.
  await b.press("#copy");
  const link = await b.until("location.hash");
  await b.lab(link);
  row(name, "6 crash link", /Same flight/.test(await b.eval(story)) && await b.eval("Lab.page.A.losses().length") === 1,
    "copied, opened again: same crash");
}

async function split(b, name) {
  await b.lab();
  await b.eval("(document.getElementById('scene').value = 'above', document.getElementById('scene').onchange())");
  await b.until("Lab.page.A.count === 2 && Lab.page.at > 20");
  await b.eval("void (document.getElementById('cause').value = 'downwash')");
  await b.press("#split");
  await b.until("Lab.page.B && Lab.page.at > 260", 40000);
  const [a, c] = await b.eval("[Lab.page.A, Lab.page.B].map(r => Math.min(...r.frames.map(f => f[2])))");
  row(name, "split", a < c - 0.1, `lowest height of the small drone: ${a.toFixed(2)} m, without the air from above ${c.toFixed(2)} m`);
  await b.picture(path.join(SHOTS, name + "-split.png"));
}

// Two seconds of flight with own code; slow without a graphics card. If the lab stopped the
// code instead, its reason is the message.
async function flown(b) {
  const says = await b.until("Lab.page.at > 100 && 'flown' || !Lab.page.playing && !Lab.page.busy && document.getElementById('codeSays').textContent", 90000);
  if (says !== "flown") throw new Error("own code was stopped: " + says);
}

async function sandbox(b, name) {
  await b.lab();
  await b.eval("void (document.getElementById('own').open = true)");
  const fly = async code => {
    await b.eval(`void (document.getElementById('code').value = ${JSON.stringify(code)})`);
    await b.press("#runCode");
    return b.until("document.getElementById('codeSays').textContent", 60000);
  };
  const example = await b.eval("Lab.EXAMPLE");
  await fly(example);
  await flown(b);
  row(name, "7 own code", await b.eval("Lab.page.A.config.pilot === 'own' && Lab.page.A.losses().length === 0"), "the example flies");
  // The limit itself, with made-up times: one long break is fine, slow all the time isn't,
  // and what is more than a second of flight ago is forgotten.
  const limit = await b.eval(`(async () => {
    const steps = async times => {
      const box = Object.create(Lab.Sandbox.prototype);
      Object.assign(box, { next: 1, times: [], goals: [], frame: { contentWindow: { postMessage() {} } } });
      let k = 0;
      box.wait = async (fits, ms, late) => {
        if (times[k] > ms) throw new Error(late);
        box.took = times[k];
        return { id: k + 1, out: [] };
      };
      try { for (; k < times.length; k++) await box.ask([]); } catch (e) { return k; }
      return k;
    };
    const all = (n, ms) => new Array(n).fill(ms);
    return [await steps(all(300, 50)), await steps([2000, ...all(49, 10), 2000, ...all(49, 10)]),
      await steps(all(300, 60)), await steps([2000, ...all(20, 10), 2000]), await steps([2600])];
  })()`);
  row(name, "7 time limit", String(limit) === "300,100,41,21,0", "50 ms a step on average over a second of flight: " + limit);
  await fly(HOSTILE["endless loop"]);
  const stopped = await b.until("/too slow/.test(document.getElementById('codeSays').textContent) && document.getElementById('codeSays').textContent", 30000);
  row(name, "7 endless loop", /too slow/.test(stopped), stopped);
  await fly(example);
  await flown(b);
  const digest = await b.eval("Lab.page.A.digests[100]");
  await b.press("#copy");
  const link = await b.until("location.hash");

  b.asked.length = 0;
  const bad = [];
  for (const [what, code] of Object.entries(HOSTILE)) {
    await fly(code);
    await pause(250);
    const state = await b.eval(`({ title: document.title, alive: !!Lab.page.A, numbers: Lab.page.A.commands.every(
      c => c.every(v => v.every(Number.isFinite))), frames: document.querySelectorAll("iframe").length })`);
    if (state.title !== "AEROWEAVE lab" || !state.alive || !state.numbers || state.frames > 1) bad.push(what);
  }
  const out = b.asked.filter(u => /^(https?|wss?):/.test(u));
  await fly(example);
  await flown(b);
  row(name, "7 hostile code", bad.length === 0 && out.length === 0 && await b.eval("Lab.page.A.digests[100]") === digest,
    `${Object.keys(HOSTILE).length} kinds, ${bad.length} got through ${bad}, ${out.length} requests, the page flies on`);

  await b.lab(link);
  await pause(300);
  const before = await b.eval("[document.querySelectorAll('iframe').length, Lab.page.A.config.pilot, document.getElementById('code').value === Lab.EXAMPLE]");
  await b.press("#story button.main");
  await b.until("document.getElementById('print').textContent.startsWith('Same flight')", 30000);
  row(name, "7 code in a link", before[0] === 0 && before[1] !== "own" && before[2], "shown, not run before the click; then the same flight");
}

async function badLinks(b, name) {
  let good = 0;
  const list = ["#v1.", "#v1.%%%", "#v9.abc", "#hello", "#v1.W10", "#v1." + "A".repeat(20000), "#v1.eyJhIjoxfQ",
    links[3].slice(0, -20), "#<img src=x onerror=alert(1)>", "#v1.bnVsbA"];
  for (const link of list) {
    await b.lab(link);
    if (/^This .*\./.test(await b.eval(story)) && await b.eval("!!Lab.page.A && !document.querySelector('#story img')")) good++;
  }
  row(name, "8 bad links", good === list.length, `${good} of ${list.length} end in a sentence, and the page works`);
}

async function speed(name) {
  const b = await Browser.open(name, { gpu: !process.env.CI });
  try {
  await b.lab();
  await b.eval("(document.getElementById('scene').value = 'crossing', document.getElementById('scene').onchange())");
  await b.eval("(document.getElementById('pilot').value = 'push', document.getElementById('drones').value = 20, document.getElementById('again').onclick())");
  await b.until("Lab.page.A.count === 20 && Lab.page.at > 10");
  const [steps, ms] = await b.eval(`new Promise(done => { const s = Lab.page.at, t = performance.now();
    setTimeout(() => done([Lab.page.at - s, performance.now() - t]), 4000); })`);
  const rate = steps / 50 / (ms / 1000);
  const frames = await b.eval(`new Promise(done => { let n = 0; const t = performance.now(), f = () => {
    n++; performance.now() - t < 2000 ? requestAnimationFrame(f) : done(n / 2); }; f(); })`);
  row(name, "4 speed", rate >= 0.98, `20 drones play at ${rate.toFixed(2)}x, ${frames.toFixed(0)} pictures a second`);
  } finally { await b.close(); }
}

async function phone(name) {
  const b = await Browser.open(name, { width: 375, height: 667, touch: name !== "firefox" });
  b.touch = !b.fox;
  try {
    await b.lab();
    const wide = "document.documentElement.scrollWidth <= innerWidth";
    const small = `[...document.querySelectorAll("button, select, input:not([readonly]), summary")].filter(e => {
      const r = e.getBoundingClientRect(); return r.width && (r.height < 39.5 || r.width < 39.5); }).map(e => e.id || e.textContent)`;
    const narrow = [await b.eval(wide)], tiny = await b.eval(small);
    await b.until("Lab.page.at > 20");
    await b.press("#breaks button[data-what=off]");
    await b.until("Lab.page.A.losses().length > 0 && !document.getElementById('story').hidden", 30000);
    await pause(1500);
    const seen = await b.eval(`(() => { const s = document.getElementById("story").getBoundingClientRect(),
      v = document.getElementById("stage").getBoundingClientRect(); return s.top >= v.bottom - 1 && s.top < innerHeight; })()`);
    narrow.push(await b.eval(wide));
    await b.press("#story button.main");
    await b.until(`/The cause:|No single cause/.test(${story})`);
    await b.picture(path.join(SHOTS, name + "-phone.png"));
    await b.press("#split");
    await b.until("!!Lab.page.B");
    narrow.push(await b.eval(wide));
    await b.press("#copy");
    await b.until("location.hash");
    row(name, "5 phone", narrow.every(Boolean) && tiny.length === 0 && seen,
      `375 x 667: no sideways scrolling, buttons 40 px or more${tiny.length ? " except " + tiny : ""}, from open to link by ${b.touch ? "touch" : "click"}`);
  } finally { await b.close(); }
}

async function all(name) {
  if (!found(name)) { row(name, "-", false, "is not on this machine"); return; }
  const b = await Browser.open(name);
  try {
    for (const check of [same, firstMinute, split, badLinks, sandbox]) {
      try { await check(b, name); } catch (e) {
        row(name, check.name, false, e.message.split("\n")[0]);
        await b.picture(path.join(SHOTS, `${name}-${check.name}-miss.png`)).catch(() => {});
      }
    }
    const out = b.asked.filter(u => /^(https?|wss?):/.test(u));
    row(name, "10 one file", out.length === 0, `opened from disk, ${out.length} requests to anywhere`);
  } finally { await b.close(); }
  await phone(name).catch(e => row(name, "5 phone", false, e.stack));
}

const names = process.argv.slice(2).length ? process.argv.slice(2) : ["chrome", "edge", "firefox"];
const one = n => all(n).catch(e => row(n, "-", false, e.message));
// Side by side here; one after the other on CI, whose machines are small.
const every = process.env.CI ? names.reduce((before, n) => before.then(() => one(n)), Promise.resolve())
  : Promise.all(names.map(one));
every.then(async () => {
  // Speed last and one at a time, with nothing beside it. Not on CI: no graphics card there.
  if (!process.env.CI) for (const n of names) if (found(n)) await speed(n).catch(e => row(n, "4 speed", false, e.message));
  const size = fs.statSync(path.resolve(__dirname, "..", "dist", "lab.html")).size / 1e6;
  row("-", "10 size", size <= 1.5, `${size.toFixed(2)} MB`);
  console.log(missed ? `${missed} missed` : "all pass");
  process.exit(missed ? 1 : 0);
}, e => { console.error(e); process.exit(1); });
