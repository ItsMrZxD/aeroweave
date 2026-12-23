// Tests without a browser: node --test lab/test/test_core.js (after lab/build.py).
"use strict";
const { test, before } = require("node:test"), assert = require("node:assert"), fs = require("fs");
const crypto = require("crypto");
const { Lab, CASES, STEPS, fly, LINKS } = require("./cases.js");
let engine;
before(async () => { engine = await Lab.loadEngine(); });

// The same small random numbers every time.
function dice(seed) {
  let x = seed;
  return n => { x = Math.imul(x, 1103515245) + 12345 >>> 0; return (x >>> 8) % n; };
}

test("sha-256 is sha-256", () => {
  const roll = dice(1);
  for (let k = 0; k < 200; k++) {
    const parts = Array.from({ length: 1 + roll(4) }, () => Buffer.from(
      Array.from({ length: roll(150) }, () => roll(256))));
    const ours = new Lab.Sha256(), real = crypto.createHash("sha256");
    for (const p of parts) { ours.update(p); real.update(p); }
    assert.equal(ours.hex(), real.digest("hex"));
  }
});

test("mark 1: the 20 links give their fingerprints here", () => {
  const links = JSON.parse(fs.readFileSync(LINKS, "utf-8"));
  assert.equal(links.length, 20);
  links.forEach((link, k) => {
    const { config, mark, digest } = Lab.decodeLink(link);
    assert.deepEqual(config, CASES[k]);
    const run = fly(engine, config, mark);
    assert.equal(run.digests[mark], digest, "link " + (k + 1));
    run.destroy();
  });
});

test("mark 3: 200 jumps in time end in the same bytes", () => {
  const roll = dice(7);
  let jumps = 0;
  for (const config of [CASES[0], CASES[9], CASES[11], CASES[15], CASES[18]]) {
    const straight = new Lab.Run(engine, config), bytes = [];
    const state = r => Buffer.concat([r.world.truth3Bytes(), r.world.truth4Bytes(),
      r.world.snapshot()]).toString("base64") + JSON.stringify(r.pilots.map(p => p.save())) + JSON.stringify(r.events);
    bytes.push(state(straight));
    while (straight.step < STEPS && !straight.over) { straight.next(); bytes.push(state(straight)); }
    const jumping = new Lab.Run(engine, config), last = straight.step;
    for (let k = 0; k < 40; k++, jumps++) {
      const to = roll(last + 1);
      jumping.seek(to);
      assert.equal(jumping.step, to);
      assert.ok(state(jumping) === bytes[to], `step ${to}`);
      assert.equal(jumping.digests[to], straight.digests[to]);
    }
    straight.destroy();
    jumping.destroy();
  }
  assert.equal(jumps, 200);
});

test("mark 4, engine part: 20 drones with pilots fly 10 times faster than real time", () => {
  const config = { ...CASES[9], drones: 20 }, start = process.hrtime.bigint();
  const run = fly(engine, config, 1500), took = Number(process.hrtime.bigint() - start) / 1e9;
  console.log(`  20 drones: ${(run.step / 50 / took).toFixed(0)} times real time`);
  assert.ok(run.step / 50 / took >= 10);
  run.destroy();
});

test("mark 8: 1,000 damaged links get a sentence", () => {
  const roll = dice(3), good = JSON.parse(fs.readFileSync(LINKS, "utf-8"));
  const wrap = data => "#v1." + Buffer.from(JSON.stringify(data)).toString("base64url");
  const data = link => JSON.parse(Buffer.from(link.slice(4), "base64url"));
  const odd = [null, -1, 1e99, 0.5, "x", [], {}, "__proto__", "constructor", true, [[]], 61, "<img src=x>"];
  let refused = 0, same = 0;
  for (let k = 0; k < 1000; k++) {
    let link = good[roll(good.length)];
    if (k % 2) {        // letters changed, lost or added
      for (let n = 0; n <= roll(3); n++) {
        const at = roll(link.length);
        link = link.slice(0, at) + ["", "A", "_", "%", "é"][roll(5)] + link.slice(at + roll(3));
      }
    } else {            // well-formed, but with something odd inside
      const d = data(link);
      const spot = roll(d.length);
      if (Array.isArray(d[spot]) && d[spot].length && roll(2)) {
        const inner = roll(d[spot].length);
        if (Array.isArray(d[spot][inner])) d[spot][inner][roll(d[spot][inner].length)] = odd[roll(odd.length)];
        else d[spot][inner] = odd[roll(odd.length)];
      } else d[spot] = odd[roll(odd.length)];
      link = wrap(d);
    }
    try {
      const { config } = Lab.decodeLink(link);
      new Lab.Run(engine, config).destroy();        // what gets through must be a run
      same++;
    } catch (e) {
      assert.ok(e instanceof Lab.LinkError, `${e.stack}\n${link}`);
      assert.match(e.message, /^This .*\.$/);
      refused++;
    }
  }
  assert.ok(refused > 600, `${refused} refused, ${same} still a fair run`);
  assert.throws(() => Lab.decodeLink("#v1." + "A".repeat(9000)), Lab.LinkError);
  assert.throws(() => Lab.decodeLink("#v2.abc"), /another version/);
});

test("mark 9: the cause of 10 crashes known beforehand", () => {
  const calm = { speed: 0, from: 0, gust: 0 }, wind = { speed: 2, from: 10, gust: 0.5 };
  const one = (what, w, seed) => ({ scene: "alone", drones: 1, seed, pilot: "straight", wind: w,
    breaks: [{ step: 150, what, drone: 0 }], without: [] });
  const known = [[one("motor", calm, 1), "break0"], [one("off", calm, 2), "break0"],
    [one("motor", wind, 3), "break0"], [one("battery", wind, 4), "break0"], [one("jump", calm, 1), "break0"],
    [one("gone", wind, 5), "break0"],
    [{ scene: "crossing", drones: 4, seed: 1, pilot: "straight", wind: calm, breaks: [], without: [] }, "pilot"],
    [{ scene: "crossing", drones: 4, seed: 2, pilot: "straight", wind, breaks: [], without: [] }, "pilot"],
    [{ ...one("motor", wind, 6), breaks: [{ step: 60, what: "blade", drone: 0 },
      { step: 150, what: "motor", drone: 0 }] }, "break1"],
    [{ scene: "crossing", drones: 10, seed: 2, pilot: "clear", wind: calm, without: [],
      breaks: [{ step: 100, what: "off", drone: 3 }] }, "break0"]];
  known.forEach(([config, right], k) => {
    const run = fly(engine, config, 3000), loss = run.losses()[0];
    assert.ok(loss, `case ${k + 1} crashes`);
    const named = Lab.why(engine, run, loss).filter(c => c.prevents).map(c => c.key);
    assert.deepEqual(named, [right], `case ${k + 1}`);
    run.destroy();
  });
});

test("a broken scene shows the engine's own words", () => {
  assert.throws(() => engine.create({ format: 1 }), /name|world|drone/);
});
