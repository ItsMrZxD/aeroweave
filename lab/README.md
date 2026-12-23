# The browser lab

One page with the real C++ engine (model 4) inside: pick a scene, break a drone, ask why it
crashed, and pass the exact crash on as a link. No server and no account. `dist/lab.html` is the whole
thing: double-click it, or put that one file on any web server.

## Build

    python lab/build.py            engine and page (needs Emscripten in C:/emsdk, or EMSDK_DIR)
    python lab/build.py --page     page only, with the engine built before

The build stops if a file that decides a flight uses maths that differs between machines.

## Files

| File | What |
|---|---|
| `src/engine.js`, `src/extra.cpp` | the engine's C API for JavaScript, and its own sin, cos and so on |
| `src/scenes.js`, `src/pilots.js` | what flies where, and the built-in pilots |
| `src/run.js` | one run: steps, snapshots, breaks, fingerprint, flight file |
| `src/why.js` | flies a crash again with one cause taken away at a time |
| `src/link.js` | a run to a link and back; links are checked as untrusted |
| `src/sandbox.js` | the visitor's own controller, in a Worker without network or access to the page |
| `src/view.js`, `src/ui.js`, `src/page.html`, `src/lab.css` | the picture and the page |
| `../viewer/drone-mesh.js` | the drone model, the same one the replay viewer draws |

## Test

    node lab/test/core_from_page.js                 takes the engine out of the page (or build it, see above)
    node lab/test/cases.js                          flies the 20 test runs, writes their flight files
    python lab/test/native_check.py                 the same 20 on this PC's own engine
    node --test lab/test/test_core.js               runs, links, rewinding, causes (Node only)
    node lab/test/test_browsers.js [chrome edge firefox]     the page itself, headless

`test/links.json` holds the 20 links with their fingerprints. If the engine or a scene changes on
purpose, they change too: `node lab/test/cases.js --write`. Old links then say "different flight".

A flight file saved from the page can be checked too: `python lab/test/native_check.py file.json`.

## Good to know

- **Fingerprint:** SHA-256 over the raw state of every drone after every step, first 12 digits.
- A link carries the scene, seed, pilot, wind, breaks and split, after the `#`, so no server sees it.
- Code that comes with a link is shown first and runs only after a click.
- A hidden drone (id 999) stands far away in every scene, so that the last wreck still falls.
- Changing the wind starts the flight again: it is part of the scenario.

How the flights were compared: [how it was checked](../docs/how-it-was-checked.md).
