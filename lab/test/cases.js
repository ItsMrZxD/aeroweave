// The 20 runs of pass mark 1: every scene, every kind of break, and splits. links.json
// holds their links with fingerprints: node lab/test/cases.js --write after a wanted change.
"use strict";
const fs = require("fs"), path = require("path");
const ROOT = path.resolve(__dirname, "..", ".."), OUT = path.join(ROOT, "build", "lab");
const Lab = require(path.join(OUT, "core.js"));

const calm = { speed: 0, from: 0, gust: 0 }, breeze = { speed: 3, from: 40, gust: 0.8 };
const make = (scene, drones, seed, pilot, wind, breaks = [], without = []) => ({ scene, drones, seed,
  pilot, wind, breaks: breaks.map(([step, what, drone]) => ({ step, what, drone })),
  without: without.map(([step, cause]) => ({ step, cause })) });

const CASES = [
  ...Object.keys(Lab.BREAKS).map((b, k) => make("alone", 1, 10 + k, "straight", breeze, [[100 + 7 * k, b, 0]])),
  make("alone", 1, 3, "push", { speed: 14, from: 200, gust: 3 }),
  make("crossing", 10, 1, "straight", breeze), make("crossing", 30, 2, "clear", calm),
  make("crossing", 20, 5, "push", breeze, [[50, "gone", -1], [120, "blade", 4]]),
  make("above", 2, 6, "straight", calm), make("above", 2, 7, "straight", breeze, [[90, "weak", 0]]),
  make("corner", 6, 8, "clear", breeze), make("corner", 16, 9, "push", breeze, [[200, "off", 3]]),
  make("roof", 1, 4, "straight", { speed: 4, from: 90, gust: 1.5 }),
  make("alone", 1, 10, "straight", breeze, [[100, "motor", 0]], [[120, "breaks"]]),
  make("above", 2, 6, "straight", breeze, [], [[60, "downwash"], [200, "wind"]]),
  make("crossing", 10, 1, "straight", breeze, [], [[150, "sensors"]]),
];
const STEPS = 600;      // each is flown this far

function fly(engine, config, steps = STEPS) {
  const run = new Lab.Run(engine, config);
  while (run.step < steps && !run.over) run.next();
  return run;
}

module.exports = { Lab, CASES, STEPS, fly, OUT, LINKS: path.join(__dirname, "links.json") };

if (require.main === module) {
  Lab.loadEngine().then(engine => {
    const files = [], links = CASES.map(config => {
      const run = fly(engine, config);
      files.push(run.flightFile());
      const link = Lab.encodeLink(config, 0, run.step, run.digests[run.step]);
      run.destroy();
      return link;
    });
    fs.writeFileSync(path.join(OUT, "flights.json"), JSON.stringify(files));
    if (process.argv.includes("--write")) {
      fs.writeFileSync(module.exports.LINKS, JSON.stringify(links, null, 1) + "\n");
      console.log("wrote", links.length, "links");
    }
  });
}
