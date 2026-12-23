// Writes build/lab/core.js from the built page, so that cases.js runs without building the
// engine for the browser (which needs Emscripten). The page holds the engine and the run
// code, and after them the parts that draw, which Node does not need.
//
//     node lab/test/core_from_page.js
"use strict";
const fs = require("fs"), path = require("path");
const ROOT = path.resolve(__dirname, "..", "..");
const read = (...p) => fs.readFileSync(path.join(ROOT, ...p), "utf-8").replace(/\r\n/g, "\n");

const page = read("lab", "dist", "lab.html");
const view = read("lab", "src", "view.js").split("\n").slice(0, 3).join("\n");
const from = page.indexOf("<script>") + "<script>".length, to = page.indexOf(view, from);
if (from < "<script>".length || to < 0) throw new Error("lab.html was not built from these sources");
const out = path.join(ROOT, "build", "lab");
fs.mkdirSync(out, { recursive: true });
fs.writeFileSync(path.join(out, "core.js"),
  page.slice(from, to).replace(/<\\\/script/g, "</script") + "\nmodule.exports = globalThis.Lab;\n");
console.log("build/lab/core.js written from lab/dist/lab.html");
