// The page: buttons, time, two pictures. Everything that decides a flight is in the
// files before this one; here is only when to fly and what to show.
"use strict";
(async Lab => {
  const $ = id => document.getElementById(id);
  const el = (tag, text, props = {}) => Object.assign(document.createElement(tag), { textContent: text }, props);
  const LAST = Lab.HZ * Lab.SECONDS, SIM_MS = 12;
  const EV = Lab.AW;

  let engine, A = null, B = null, at = 0, playing = true, picked = 0, spin = 0, before = 0;
  let box = null, code = null, busy = false, told = "", token = 0, answer = null, stopAt = LAST;

  const seconds = step => (step / Lab.HZ).toFixed(1) + " s";
  const droneName = i => A.count === 1 ? "The drone" : "Drone " + (i + 1);

  /* ---- Flying ---- */

  function drop(run) { if (run) run.destroy(); }

  async function startBox(run) {
    if (box) box.stop();
    box = null;
    if (code !== null) box = await Lab.Sandbox.start(code, run.info, run.config.seed);
  }

  // One step of a run, with the pilot it has.
  async function step(run) {
    if (run.pilots) { run.next(); return; }
    run.start();
    run.advance(await box.step(run.observe()));
  }

  async function flyTo(run, to) {
    while (run.step < to && !run.over) await step(run);
  }

  // A new run in A, flown to `to`. Own code can't be split, so B goes.
  async function fresh(config, to = 0) {
    const mine = ++token;
    busy = true;
    try {
      const run = new Lab.Run(engine, config);
      drop(A); drop(B);
      A = run;
      B = null;
      await startBox(run);
      await flyTo(run, to);
    } finally {
      if (mine === token) busy = false;
    }
    answer = null;
    told = "";
    stopAt = LAST;
    at = Math.min(to, A.step);
    layout();
  }

  // Everything from the present moment on is to be flown anew.
  async function cutHere() {
    const now = Math.floor(at);
    if (B) { drop(B); B = null; }
    if (now < A.step) {
      if (A.pilots) A.seek(now);
      else await fresh({ ...A.config, breaks: A.config.breaks.filter(b => b.step < now) }, now);
    }
    answer = null;
    stopAt = LAST;
    layout();
  }

  function fail(error) {
    playing = false;
    busy = false;
    if (code !== null) {
      $("codeSays").textContent = error.message;
      $("own").open = true;
      say(["Your code stopped: " + error.message]);
    } else say([error.message]);
    refresh();
  }

  /* ---- What it says ---- */

  function say(lines, buttons = []) {
    const story = $("story");
    story.replaceChildren(...lines.map(t => el("p", t)));
    if (buttons.length) {
      const row = el("div", "", { className: "row" });
      buttons.forEach(([text, go, main]) => row.append(
        el("button", text, { type: "button", onclick: go, className: main ? "main" : "" })));
      story.append(row);
    }
    story.hidden = lines.length === 0;
  }

  function lossText(run, loss) {
    const who = droneName(loss.drone), when = " at " + seconds(loss.step) + ".";
    if (loss.reason === EV.AW_LOST_BATTERY) return who + " ran out of battery" + when;
    if (loss.other !== null) {
      return who + " hit " + (loss.other < run.count ? "drone " + (loss.other + 1) : "another drone") + when;
    }
    const what = { 0: "the edge of the world", 1: "a building", 3: "the ground" }[loss.hit];
    return who + (what ? " crashed into " + what : " came down") + when;
  }

  const firstLoss = () => A.losses().find(l => l.step <= at + 1) || null;

  function tell() {
    const loss = firstLoss(), key = loss ? `${loss.step}/${loss.drone}/${A.losses().length}/${!!answer}/${!!B}` : "";
    if (key === told) return;
    told = key;
    if (!loss) { say([]); return; }
    const more = A.losses().filter(l => l.step <= at + 1).length - 1;
    const lines = [lossText(A, loss) + (more > 0 ? ` ${more} more lost.` : "")], buttons = [];
    if (answer) {
      lines.push(...answer);
    } else if (A.pilots) buttons.push(["Why?", () => ask(loss), true]);
    buttons.push(["Back 3 s", () => { at = Math.max(0, loss.step - 150); playing = false; told = ""; refresh(); }]);
    say(lines, buttons);
    // On a phone the picture stays at the top: bring the text out from under it.
    if (innerWidth <= 860) {
      const under = $("stage").getBoundingClientRect().bottom, top = $("story").getBoundingClientRect().top;
      if (top < under || top > innerHeight - 80) scrollBy(0, top - under - 8);
    }
  }

  const list = names => names.length < 2 ? names.join("") : names.slice(0, -1).join(", ") + " and " + names.at(-1);

  function ask(loss) {
    say([lossText(A, loss), "Flying it again without each cause..."]);
    playing = false;
    setTimeout(() => {
      const tried = Lab.why(engine, A, loss);
      const yes = tried.filter(t => t.prevents).map(t => t.name), no = tried.filter(t => !t.prevents).map(t => t.name);
      answer = yes.length
        ? [`The cause: ${yes.join("; or ")}. Without it ${droneName(loss.drone).toLowerCase()} flies on.`]
        : ["No single cause. Taking one thing away at a time did not prevent it."];
      if (no.length) answer.push(`Taking away ${list(no)} did not help.`);
      told = "";
      refresh();
    }, 30);
  }

  /* ---- The picture and the clock ---- */

  const views = [new Lab.View($("viewA"), pick), new Lab.View($("viewB"), pick)];
  views.forEach(v => { v.redraw = () => draw(); });

  function pick(id) {
    picked = id;
    $("who").value = String(id);
    draw();
  }

  function draw() {
    if (!A) return;
    const s = Math.min(Math.floor(at), A.step);
    views[0].draw(A, s, spin, A.count > 1 ? picked : -1);
    if (B) views[1].draw(B, Math.min(Math.floor(at), B.step), spin, picked);
  }

  function refresh() {
    $("play").textContent = playing ? "Pause" : "Play";
    $("slider").value = Math.floor(at);
    $("clock").textContent = seconds(at);
    const s = Math.min(Math.floor(at), A.step);
    $("print").textContent = s ? `Fingerprint at ${seconds(s)}: ${A.digests[s]}` : "";
    const marks = [];
    for (const b of A.config.breaks) marks.push([b.step, ""]);
    for (const l of A.losses()) marks.push([l.step, "lost"]);
    const key = marks.join();
    if ($("marks").dataset.key !== key) {
      $("marks").dataset.key = key;
      $("marks").replaceChildren(...marks.map(([step, kind]) => {
        const i = el("i", "", { className: kind });
        i.style.left = `calc(8px + (100% - 16px) * ${step / LAST})`;
        return i;
      }));
    }
    tell();
    draw();
  }

  function layout() {
    $("second").hidden = $("nameA").hidden = !B;
    if (B) $("nameB").textContent = "Without: " + Lab.CAUSES[B.config.without.at(-1).cause].title.toLowerCase();
    refresh();
  }

  // Flies ahead of what is shown, but never longer than SIM_MS a picture.
  async function ahead(target) {
    const until = performance.now() + SIM_MS;
    for (const run of B ? [A, B] : [A]) {
      while (run.step < target && !run.over) {
        await step(run);
        if (performance.now() > until) break;
      }
    }
  }

  async function tick(now) {
    const dt = Math.min(0.1, (now - before) / 1000);
    before = now;
    if (playing && !busy && A) {
      busy = true;
      const mine = token;
      try {
        const want = Math.min(LAST, at + dt * Lab.HZ * Number($("speed").value));
        await ahead(Math.ceil(want));
        if (mine === token) {
          const reach = Math.min(...(B ? [A, B] : [A]).map(r => r.over ? LAST : r.step));
          at = Math.min(want, reach);
          spin += dt;
          const loss = A.losses()[0];
          if (loss && stopAt === LAST && !B && at < loss.step + 60) stopAt = Math.min(LAST, loss.step + 60);
          if (at >= stopAt || at >= LAST || (A.over && (!B || B.over))) {
            playing = false;
            stopAt = LAST + 1;
          }
          refresh();
        }
      } catch (error) {
        if (mine === token) fail(error);
      }
      if (mine === token) busy = false;
    }
    requestAnimationFrame(tick);
  }

  /* ---- Settings ---- */

  function settings() {
    const scene = $("scene").value;
    return { scene, drones: Number($("drones").value), pilot: code === null ? $("pilot").value : "own",
      seed: Math.min(4294967295, Math.max(0, Math.floor(Number($("seed").value) || 0))),
      wind: { speed: Number($("wind").value), from: Number($("from").value), gust: Number($("gust").value) },
      breaks: [], without: [] };
  }

  function outputs() {
    $("dronesOut").textContent = $("drones").value;
    $("windOut").textContent = $("wind").value + " m/s";
    $("fromOut").textContent = $("from").value + "\u00b0";
    $("gustOut").textContent = $("gust").value + " m/s";
  }

  function show(config) {
    const scene = Lab.SCENES[config.scene], [fewest, , most] = scene.drones;
    $("scene").value = config.scene;
    Object.assign($("drones"), { min: fewest, max: most });
    $("drones").value = config.drones;
    $("dronesRow").hidden = fewest === most;
    if (config.pilot !== "own") $("pilot").value = config.pilot;
    $("wind").value = config.wind.speed;
    $("from").value = config.wind.from;
    $("gust").value = config.wind.gust;
    $("seed").value = config.seed;
    $("look").textContent = scene.look;
    const names = Array.from({ length: config.drones }, (_, i) => new Option("Drone " + (i + 1), i));
    $("who").replaceChildren(...names, new Option("All of them", -1));
    picked = 0;
    $("whoRow").hidden = config.drones === 1;
    $("cause").replaceChildren(...Object.entries(Lab.CAUSES).filter(([k]) => k !== "downwash" || config.drones > 1)
      .map(([k, c]) => new Option(c.title, k)));
    $("cause").value = "wind";
    outputs();
  }

  async function chooseScene(name) {
    const scene = Lab.SCENES[name];
    code = null;
    const config = { scene: name, drones: scene.drones[1], seed: 1, pilot: scene.pilot,
      wind: { speed: 2, from: 30, gust: scene.gust || 0.5 }, breaks: [], without: [] };
    show(config);
    Object.assign(Lab.camera, { yaw: -1.9, pitch: 0.42, zoom: 1 });
    await fresh(config);
    playing = true;
    refresh();
  }

  /* ---- Links ---- */

  function link() {
    const run = B || A, loss = run.losses()[0] || A.losses()[0];
    const mark = loss && loss.step <= run.step ? loss.step : run.step;
    const open = loss ? Math.max(0, loss.step - 100) : 0;
    return Lab.encodeLink({ ...run.config, breaks: run.config.breaks.filter(b => b.step < run.step) },
      B ? Math.min(open, B.config.without.at(-1).step) : open, mark, run.digests[mark], code);
  }

  async function open(hash) {
    const got = Lab.decodeLink(hash);
    show(got.config);
    playing = false;
    code = null;
    if (got.code !== null) {        // a stranger's code: shown, never run by itself
      $("own").open = true;
      $("code").value = got.code;
      await fresh({ ...got.config, pilot: "straight", breaks: [], without: [] });
      say(["This link brings its own code. Read it below under \"Fly it with your own code\". It runs only if you press the button, shut off from this page and the network."],
        [["Run this code", () => runCode(got).catch(fail), true]]);
      told = "";
      refresh();
      return;
    }
    await arrive(got);
  }

  async function arrive({ config, open: from, mark, digest }) {
    const last = config.without.at(-1);
    await fresh({ ...config, without: last ? config.without.slice(0, -1) : [] }, mark);
    if (last && A.pilots) {
      B = new Lab.Run(engine, config);
      await flyTo(B, mark);
    }
    const run = B || A, same = run.digests[mark] === digest;
    at = Math.min(from, run.step);
    playing = false;
    layout();
    $("print").textContent = same ? `Same flight: fingerprint ${digest} at ${seconds(mark)}.`
      : `Different flight. The link says ${digest || "nothing"}, this is ${run.digests[mark] || "shorter"}. It may come from another version of the lab.`;
    if (!same) say(["This is not the same flight as in the link. It may come from another version of the lab."]);
    else say([`Same flight as in the link, checked at ${seconds(mark)}.`], [["Play", () => { playing = true; told = ""; refresh(); }, true]]);
    told = firstLoss() ? told : "";
  }

  async function runCode(got = null) {
    $("codeSays").textContent = "";
    code = $("code").value;
    if (got && got.code === code) { await arrive(got); return; }
    await fresh(settings());
    playing = true;
    say([]);
    $("codeSays").textContent = "Flying with your code.";
    refresh();
  }

  /* ---- Start ---- */

  function wire() {
    const safely = go => async (...args) => { try { await go(...args); } catch (error) { fail(error); } };
    for (const [k, s] of Object.entries(Lab.SCENES)) $("scene").append(new Option(s.title, k));
    for (const [k, p] of Object.entries(Lab.PILOTS)) $("pilot").append(new Option(p.title, k));
    for (const [k, b] of Object.entries(Lab.BREAKS)) {
      $("breaks").append(el("button", b.title, { type: "button", onclick: safely(async () => {
        if (at >= LAST - 1) return;
        await cutHere();
        A.break(k, A.count === 1 ? 0 : Number($("who").value));
        $("cause").value = "breaks";
        playing = true;
        refresh();
      }) }));
      $("breaks").lastChild.dataset.what = k;
    }
    $("scene").onchange = safely(() => chooseScene($("scene").value));
    $("who").onchange = () => { picked = Number($("who").value); draw(); };
    $("play").onclick = safely(async () => {
      if (!playing && at >= Math.min(LAST, A.over ? A.step : LAST)) at = 0;
      playing = !playing;
      refresh();
    });
    $("slider").oninput = safely(async () => {
      playing = false;
      const to = Number($("slider").value);
      if (!busy) {
        busy = true;
        try { for (const r of B ? [A, B] : [A]) await flyTo(r, to); } finally { busy = false; }
      }
      at = Math.min(to, A.step);
      refresh();
    });
    $("split").onclick = safely(async () => {
      if (!A.pilots) { say(["A split needs one of the lab's own pilots."]); return; }
      const now = Math.min(Math.floor(at), A.step);
      drop(B);
      B = new Lab.Run(engine, { ...A.config, without: [...A.config.without, { step: now, cause: $("cause").value }] });
      B.seek(now);
      at = now;
      playing = true;
      told = "";
      layout();
    });
    $("copy").onclick = safely(async () => {
      const text = location.href.split("#")[0] + link(), field = $("linkText");
      history.replaceState(null, "", "#" + text.split("#")[1]);
      field.hidden = false;
      field.value = text;
      field.select();
      let copied = false;
      try { await navigator.clipboard.writeText(text); copied = true; } catch (e) { copied = document.execCommand("copy"); }
      $("copy").textContent = copied ? "Copied" : "Copy it from below";
      setTimeout(() => { $("copy").textContent = "Copy the link"; }, 2000);
    });
    $("save").onclick = () => {
      const file = new Blob([JSON.stringify((B || A).flightFile())], { type: "application/json" });
      const a = el("a", "", { href: URL.createObjectURL(file), download: `lab-${A.config.scene}.json` });
      a.click();
      setTimeout(() => URL.revokeObjectURL(a.href), 1000);
    };
    for (const id of ["drones", "wind", "from", "gust"]) $(id).oninput = outputs;
    $("again").onclick = safely(async () => {
      code = null;
      const config = settings();
      show(config);
      await fresh(config);
      playing = true;
      refresh();
    });
    $("code").value = Lab.EXAMPLE;
    $("runCode").onclick = safely(() => runCode());
    addEventListener("hashchange", safely(() => location.hash.length > 1 && open(location.hash)));
    addEventListener("resize", draw);
    // On a phone the picture stays on top: whatever is jumped to must come out below it.
    new ResizeObserver(() => {
      document.documentElement.style.scrollPaddingTop = innerWidth <= 860 ? $("stage").offsetHeight + 8 + "px" : "";
    }).observe($("stage"));
    matchMedia("(prefers-color-scheme: dark)").addEventListener("change", draw);
    addEventListener("keydown", e => {
      if (e.key === " " && e.target === document.body) { e.preventDefault(); $("play").click(); }
    });
  }

  try {
    engine = await Lab.loadEngine();
    wire();
    if (location.hash.length > 1) {
      try { await open(location.hash); } catch (error) {
        await chooseScene("alone");
        playing = false;
        say([error instanceof Lab.LinkError ? error.message : "This link does not work: " + error.message]);
        told = "";
      }
    } else await chooseScene("alone");
    requestAnimationFrame(t => { before = t; tick(t); });
    // For the tests in lab/test: look, don't touch.
    Lab.page = { get A() { return A; }, get B() { return B; }, get at() { return at; }, get playing() { return playing; },
      get busy() { return busy; }, engine, views };
  } catch (error) {
    document.body.prepend(el("p", "The lab can't start here: " + error.message, { id: "broken" }));
  }
})(globalThis.Lab);
