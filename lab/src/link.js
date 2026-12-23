// A run as a link and back. Links come from strangers: every value is checked, and
// anything odd is refused with a sentence.
"use strict";
(Lab => {
  const LONGEST = 8000, MOST_BREAKS = 40, MOST_CODE = 5000;
  const LAST = Lab.HZ * Lab.SECONDS;

  class LinkError extends Error {}

  const has = (o, k) => typeof k === "string" && Object.prototype.hasOwnProperty.call(o, k);
  const need = (ok, what) => { if (!ok) throw new LinkError("This link is damaged: " + what + "."); };
  const whole = (v, low, high, what) => {
    need(Number.isInteger(v) && v >= low && v <= high, what);
    return v;
  };
  const real = (v, low, high, what) => {
    need(typeof v === "number" && v >= low && v <= high, what);
    return v;
  };

  const toText = bytes => {
    let s = "";
    for (const b of bytes) s += String.fromCharCode(b);
    return btoa(s).replace(/\+/g, "-").replace(/\//g, "_").replace(/=+$/, "");
  };

  // open: the step to show first. mark: the step whose fingerprint goes along.
  function encode(config, open, mark, digest, code = null) {
    const data = [config.scene, config.drones, config.seed, code === null ? config.pilot : { code },
      [config.wind.speed, config.wind.from, config.wind.gust],
      config.breaks.map(b => [b.step, b.what, b.drone]),
      config.without.map(w => [w.step, w.cause]), open, mark, digest];
    const link = "#v1." + toText(new TextEncoder().encode(JSON.stringify(data)));
    if (link.length > LONGEST) throw new LinkError("This run is too long for a link.");
    return link;
  }

  // { config, open, mark, digest, code }. code: text of a stranger's controller, or null.
  function decode(link) {
    need(typeof link === "string" && link.length <= LONGEST, "it is too long");
    if (!link.startsWith("#v1.")) {
      throw new LinkError(/^#v\d+\./.test(link)
        ? "This link was made with another version of the lab." : "This is not a link of the lab.");
    }
    let data;
    try {
      const raw = atob(link.slice(4).replace(/-/g, "+").replace(/_/g, "/"));
      data = JSON.parse(new TextDecoder("utf-8", { fatal: true })
        .decode(Uint8Array.from(raw, c => c.charCodeAt(0))));
    } catch (e) {
      need(false, "it can't be read");
    }
    need(Array.isArray(data) && data.length === 10, "parts are missing");
    const [scene, drones, seed, pilot, wind, breaks, without, open, mark, digest] = data;
    need(has(Lab.SCENES, scene), "unknown scene");
    const [fewest, , most] = Lab.SCENES[scene].drones;
    let code = null;
    if (pilot !== null && typeof pilot === "object" && !Array.isArray(pilot)) {
      need(typeof pilot.code === "string" && pilot.code.length <= MOST_CODE, "bad controller");
      code = pilot.code;
    } else {
      need(has(Lab.PILOTS, pilot), "unknown pilot");
    }
    need(Array.isArray(wind) && wind.length === 3, "bad wind");
    need(Array.isArray(breaks) && breaks.length <= MOST_BREAKS, "bad list of faults");
    need(Array.isArray(without) && without.length <= 8, "bad list of causes");
    whole(drones, fewest, most, "bad number of drones");
    const config = { scene, drones, seed: whole(seed, 0, 4294967295, "bad seed"),
      pilot: code === null ? pilot : "own",
      wind: { speed: real(wind[0], 0, 15, "bad wind"), from: real(wind[1], 0, 360, "bad wind"),
        gust: real(wind[2], 0, 5, "bad wind") },
      breaks: breaks.map(b => {
        need(Array.isArray(b) && b.length === 3 && has(Lab.BREAKS, b[1]), "unknown fault");
        return { step: whole(b[0], 0, LAST, "bad time"), what: b[1],
          drone: whole(b[2], -1, drones - 1, "bad drone") };
      }),
      without: without.map(w => {
        need(Array.isArray(w) && w.length === 2 && has(Lab.CAUSES, w[1]), "unknown cause");
        return { step: whole(w[0], 0, LAST, "bad time"), cause: w[1] };
      }) };
    need(digest === "" || (typeof digest === "string" && /^[0-9a-f]{12}$/.test(digest)), "bad fingerprint");
    return { config, open: whole(open, 0, LAST, "bad time"), mark: whole(mark, 0, LAST, "bad time"),
      digest, code };
  }

  Object.assign(Lab, { encodeLink: encode, decodeLink: decode, LinkError, MOST_CODE });
})(globalThis.Lab);
