"use strict";
/* ---- Opening files ---------------------------------------------------- */

const entryOf = (name, path, get) => ({ name, path, get });
const wanted = (name, path) => RUN_FILES.includes(name) || EXP_FILES.includes(name) ||
  SEARCH_FILES.includes(name) || inBlackbox(name, path);

function pickFolder(second) {
  pendingCompare = second;
  $("folderInput").click();
}
$("openBtn").onclick = () => pickFolder(false);
$("compareBtn").onclick = () => pickFolder(true);
$("folderInput").onchange = ev => {
  const entries = [...ev.target.files].map(file =>
    entryOf(file.name, file.webkitRelativePath || file.name, async () => file));
  ev.target.value = "";        // so the same folder can be opened again
  if (entries.length) loadEntries(entries, pendingCompare);
};

// Walks a dropped File System Access handle (folder or file).
async function walkHandle(handle, path, out, depth) {
  out.seen++;
  if (handle.kind === "file") {
    if (wanted(handle.name, path)) out.push(entryOf(handle.name, path, () => handle.getFile()));
  } else if (depth < 4) {      // experiment/runs/<run>/blackbox/<file>
    for await (const child of handle.values()) {
      await walkHandle(child, path + "/" + child.name, out, depth + 1);
    }
  }
}

// Same with the older entry API.
async function walkEntry(entry, path, out, depth) {
  out.seen++;
  if (entry.isFile) {
    if (!wanted(entry.name, path)) return;
    out.push(entryOf(entry.name, path, () => new Promise((ok, fail) => entry.file(ok, fail))));
  } else if (depth < 4) {
    const reader = entry.createReader();
    for (;;) {                 // readEntries returns the folder in batches
      const batch = await new Promise((ok, fail) => reader.readEntries(ok, fail));
      if (!batch.length) break;
      for (const child of batch) await walkEntry(child, path + "/" + child.name, out, depth + 1);
    }
  }
}

// Chromium can refuse, or never answer, when a page opened from file://
// reads a dropped folder. Giving up after a quiet spell turns that into a message.
function unlessStalled(promise, out, ms) {
  return new Promise((ok, fail) => {
    let seen = -1;
    const timer = setInterval(() => {
      if (out.seen === seen) { clearInterval(timer); fail(new Error("timed out")); }
      seen = out.seen;
    }, ms);
    promise.then(v => { clearInterval(timer); ok(v); }, e => { clearInterval(timer); fail(e); });
  });
}

async function readFolder(handle, entry) {
  const ways = [
    async out => {
      const h = await handle;
      if (!h) throw new Error("no folder handle");
      await walkHandle(h, h.name, out, 0);
    },
    out => walkEntry(entry, entry.name, out, 0)
  ];
  for (const way of ways) {
    const out = [];
    out.seen = 0;
    try {
      await unlessStalled(way(out), out, 3000);
      return out;
    } catch (e) { /* try the next way */ }
  }
  throw new Error("This browser does not let a local page read a dropped folder. " +
    "Use \"Open folder\", or open the folder and drag the files inside it onto the page.");
}

async function filesFromDrop(transfer) {
  // Everything must be taken from the event before the first await.
  const items = [...transfer.items].filter(i => i.kind === "file").map(item => {
    const entry = item.webkitGetAsEntry();
    const folder = !!entry && entry.isDirectory;
    const handle = folder && item.getAsFileSystemHandle ? item.getAsFileSystemHandle().catch(() => null) : null;
    return { entry, folder, handle, file: folder ? null : item.getAsFile() };
  });
  const out = [], names = new Map();
  for (const { entry, folder, handle, file } of items) {
    if (folder) {
      let found = await readFolder(handle, entry);
      // Two dropped folders can have the same name; keep them apart.
      const again = names.get(entry.name) || 0;
      names.set(entry.name, again + 1);
      if (again) found = found.map(e => ({ ...e, path: "(" + (again + 1) + ") " + e.path }));
      for (const e of found) out.push(e);
    } else if (file) {
      out.push(entryOf(file.name, file.name, async () => file));
    }
  }
  return out;
}

window.addEventListener("dragover", ev => {
  ev.preventDefault();
  document.body.classList.add("dragging");
});
window.addEventListener("dragleave", ev => {
  if (!ev.relatedTarget) document.body.classList.remove("dragging");
});
window.addEventListener("drop", async ev => {
  ev.preventDefault();
  document.body.classList.remove("dragging");
  try {
    showBanner("errorBox", "");
    const entries = await filesFromDrop(ev.dataTransfer);
    await loadEntries(entries, false);
  } catch (e) {
    showBanner("errorBox", "Could not read the drop. " + e.message);
  }
});

for (const id of ["errorBox", "warnBox", "reproBox"]) {
  $(id).querySelector("button").onclick = () => { $(id).hidden = true; };
}

/* ---- Opening by link -------------------------------------------------- */

// The files of a folder on the web server, found through its directory listings
// (as "python -m http.server" makes them). Same entries as the folder picker.
async function listServer(path) {
  const parts = path.replace(/\\/g, "/").split("/").filter(part => part && part !== ".");
  if (parts.includes("..")) throw new Error(path + ": \"..\" is not allowed.");
  // "python -m http.server" refuses connections when several come at once: ask again.
  const ask = async (url, left) => {
    try {
      return await fetch(url, { cache: "no-store" });
    } catch (e) {
      if (!left) throw new Error("no answer from the server at " + location.host + ".");
      await new Promise(done => setTimeout(done, 150));
      return ask(url, left - 1);
    }
  };
  const get = async (url, shown) => {
    const response = await ask(url, 5);
    if (!response.ok) throw new Error(shown + ": the server answered " + response.status + ".");
    return response;
  };
  const walk = async (url, shown, depth) => {
    const page = new DOMParser().parseFromString(await (await get(url, shown)).text(), "text/html");
    const found = await Promise.all([...page.querySelectorAll("a[href]")].map(async link => {
      const href = link.getAttribute("href");
      if (/^[?#/.]|:/.test(href)) return [];          // not a file or folder in here
      const folder = href.endsWith("/");
      const name = decodeURIComponent(folder ? href.slice(0, -1) : href);
      const child = new URL(href, url).href, inside = shown + "/" + name;
      if (folder) return depth < 4 ? walk(child, inside, depth + 1) : [];
      return wanted(name, inside) ? [entryOf(name, inside, async () => (await get(child, inside)).blob())] : [];
    }));
    return found.flat();
  };
  const url = location.origin + "/" + parts.map(part => encodeURIComponent(part) + "/").join("");
  return walk(url, parts.length ? parts[parts.length - 1] : "root", 0);
}

// index.html?open=<folder under the server root>[&compare=<second run folder>]
async function openFromLink() {
  const query = new URLSearchParams(location.search);
  const first = query.get("open"), second = query.get("compare");
  if (!first) return;
  try {
    if (!/^https?:$/.test(location.protocol)) {
      throw new Error("?open= works only when the page is served over http. Use \"Open folder\".");
    }
    $("folderName").textContent = "Loading " + first + " ...";
    await loadEntries(await listServer(first), false);
    if (!second || !$("errorBox").hidden) return;
    if (screenName !== "replay") throw new Error("only a run folder can be compared.");
    await loadEntries(await listServer(second), true);
  } catch (e) {
    showBanner("errorBox", "Could not open the link: " + e.message);
    $("folderName").textContent = runNames() || "Nothing loaded";
  }
}

