// Why did it crash? Fly it again with one thing taken away at a time. It names only
// what it tested, and only if taking that away really prevents the crash.
"use strict";
(Lab => {
  const AFTER = 100;                  // steps it must stay up past the moment of the crash
  const BEFORE = [250, 200, 150];     // steps before the crash at which a cause is taken away

  const crashed = (engine, config, loss) => {
    const run = new Lab.Run(engine, config);
    try {
      while (run.step < loss.step + AFTER && !run.over) {
        run.next();
        if (run.status(loss.drone) !== 0) return true;
      }
      return false;
    } finally {
      run.destroy();
    }
  };

  // [{ key, name, prevents }] for one loss of a run with a built-in pilot.
  function why(engine, run, loss) {
    const config = run.config, out = [];
    const test = (key, name, configs) => out.push({ key, name,
      prevents: configs.every(c => !crashed(engine, c, loss)) });
    const less = extra => ({ ...config, ...extra });

    config.breaks.forEach((b, k) => {
      if (b.step >= loss.step) return;
      const whose = run.count === 1 ? "" : b.drone < 0 ? " on every drone" : " on drone " + (b.drone + 1);
      test("break" + k, Lab.BREAKS[b.what].said + whose,
        [less({ breaks: config.breaks.filter((_, i) => i !== k) })]);
    });
    const before = config.breaks.filter(b => b.step < loss.step);
    if (before.length > 1 && !out.some(c => c.prevents)) {
      test("breaks", "everything you broke, taken together", [less({ breaks: [] })]);
    }
    const taken = cause => BEFORE.map(early => less({
      without: [...config.without, { step: Math.max(0, loss.step - early), cause }] }));
    if (config.wind.speed > 0 || config.wind.gust > 0) test("wind", "the wind", taken("wind"));
    if (run.count > 1) test("downwash", "the air blown down by another drone", taken("downwash"));
    // Taking the sensor errors away would take a broken GPS away too: then only that is tested.
    if (!config.breaks.some(b => ["jump", "noise", "gone"].includes(b.what) && b.step < loss.step)) {
      test("sensors", "ordinary sensor errors", taken("sensors"));
    }
    if (loss.other !== null && config.pilot !== "clear") {
      test("pilot", "a pilot that heeds no rule", [less({ pilot: "clear" })]);
    }
    return out;
  }

  Lab.why = why;
})(globalThis.Lab);
