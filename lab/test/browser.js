// Drives a headless browser with a profile of its own: Chrome and Edge over the DevTools
// protocol, Firefox over WebDriver BiDi. Node only, nothing to install.
"use strict";
const { spawn } = require("child_process");
const fs = require("fs"), os = require("os"), path = require("path"), { pathToFileURL } = require("url");

const PLACES = {
  chrome: ["C:/Program Files/Google/Chrome/Application/chrome.exe", "/usr/bin/google-chrome", "/usr/bin/chromium"],
  edge: ["C:/Program Files (x86)/Microsoft/Edge/Application/msedge.exe", "/usr/bin/microsoft-edge"],
  firefox: ["C:/Program Files/Mozilla Firefox/firefox.exe", "/usr/bin/firefox"],
};
const PAGE = pathToFileURL(path.resolve(__dirname, "..", "dist", "lab.html")).href;
const found = name => PLACES[name].find(p => fs.existsSync(p));
const pause = ms => new Promise(r => setTimeout(r, ms));

class Browser {
  static async open(name, { width = 1280, height = 800, touch = false, dark = false, gpu = false } = {}) {
    const b = new Browser();
    b.name = name;
    b.fox = name === "firefox";
    b.profile = fs.mkdtempSync(path.join(os.tmpdir(), "aw-lab-"));
    if (b.fox) {
      fs.writeFileSync(path.join(b.profile, "user.js"), [
        'user_pref("browser.shell.checkDefaultBrowser", false);', 'user_pref("app.update.enabled", false);',
        'user_pref("datareporting.policy.dataSubmissionEnabled", false);',
        'user_pref("webgl.force-enabled", true);',
        `user_pref("ui.systemUsesDarkTheme", ${dark ? 1 : 0});`,
        `user_pref("layout.css.prefers-color-scheme.content-override", ${dark ? 0 : 1});`].join("\n"));
    }
    const args = b.fox ? ["--headless", "--no-remote", "--profile", b.profile, "--remote-debugging-port=0",
      `--width=${width}`, `--height=${height}`, "about:blank"]
      : ["--headless=new", "--remote-debugging-port=0", "--user-data-dir=" + b.profile, "--no-first-run",
        "--no-default-browser-check", "--disable-extensions",
        ...(gpu ? [] : ["--use-angle=swiftshader", "--enable-unsafe-swiftshader"]), `--window-size=${width},${height}`,
        ...(process.env.CI ? ["--no-sandbox"] : []), "about:blank"];
    b.process = spawn(found(name), args, { stdio: ["ignore", "ignore", "pipe"] });
    // Firefox and Chrome say where they listen; Edge only writes it into its profile.
    let text = "", url = null;
    b.process.stderr.on("data", d => { text += d; });
    const port = path.join(b.profile, "DevToolsActivePort");
    for (const end = Date.now() + 40000; !url; await pause(100)) {
      url = text.match(/listening on (ws:\/\/\S+)/)?.[1];
      if (!url && !b.fox && fs.existsSync(port)) {
        const [number, where] = fs.readFileSync(port, "utf-8").split("\n");
        if (where) url = `ws://127.0.0.1:${number}${where}`;
      }
      if (!url && Date.now() > end) {
        b.process.kill();
        throw new Error(name + " does not start: " + text.slice(-400));
      }
    }
    b.socket = new WebSocket(b.fox ? url.replace(/\/?$/, "/session") : url);
    await new Promise((r, no) => { b.socket.onopen = r; b.socket.onerror = () => no(new Error("no socket")); });
    b.waiting = new Map();
    b.next = 1;
    b.said = [];        // console errors and exceptions
    b.asked = [];       // addresses it asked for
    b.socket.onmessage = e => b.hear(JSON.parse(e.data));
    if (b.fox) {
      await b.send("session.new", { capabilities: {} });
      for (let k = 0; !b.context; k++) {      // on a busy PC the first tab can come late
        b.context = (await b.send("browsingContext.getTree", {})).contexts[0]?.context;
        if (!b.context && k >= 100) throw new Error("Firefox has no tab after 10 s");
        if (!b.context) await new Promise(r => setTimeout(r, 100));
      }
      await b.send("session.subscribe", { events: ["log.entryAdded", "network.beforeRequestSent"] });
      await b.send("browsingContext.setViewport", { context: b.context, viewport: { width, height } });
    } else {
      const { targetInfos } = await b.send("Target.getTargets");
      const page = targetInfos.find(t => t.type === "page");
      b.session = (await b.send("Target.attachToTarget", { targetId: page.targetId, flatten: true })).sessionId;
      for (const d of ["Page", "Runtime", "Network", "Log"]) await b.send(d + ".enable");
      await b.send("Emulation.setDeviceMetricsOverride", { width, height, deviceScaleFactor: 1, mobile: touch });
      if (touch) await b.send("Emulation.setTouchEmulationEnabled", { enabled: true, maxTouchPoints: 5 });
      await b.send("Emulation.setEmulatedMedia", { features: [{ name: "prefers-color-scheme", value: dark ? "dark" : "light" }] });
    }
    return b;
  }

  hear(m) {
    if (m.id && this.waiting.has(m.id)) {
      const { resolve, reject } = this.waiting.get(m.id);
      this.waiting.delete(m.id);
      if (m.error) reject(new Error(typeof m.error === "string" ? m.error + ": " + m.message : m.error.message));
      else resolve(m.result);
      return;
    }
    const p = m.params || {};
    if (m.method === "Runtime.exceptionThrown") this.said.push(p.exceptionDetails.exception?.description || p.exceptionDetails.text);
    if (m.method === "Log.entryAdded" && p.entry.level === "error") this.said.push(p.entry.text);
    if (m.method === "log.entryAdded" && p.level === "error") this.said.push(p.text);
    if (m.method === "Network.requestWillBeSent") this.asked.push(p.request.url);
    if (m.method === "network.beforeRequestSent") this.asked.push(p.request.url);
  }

  send(method, params = {}) {
    const id = this.next++;
    return new Promise((resolve, reject) => {
      this.waiting.set(id, { resolve, reject: e => { e.message += ` (${method})`; reject(e); } });
      this.socket.send(JSON.stringify({ id, method, params, ...(this.session ? { sessionId: this.session } : {}) }));
    });
  }

  async go(url) {
    if (this.fox) await this.send("browsingContext.navigate", { context: this.context, url, wait: "complete" });
    else {
      await this.send("Page.navigate", { url });
      await pause(150);
    }
  }

  // The lab with a link ("" or "#v1..."), ready.
  async lab(hash = "", page = PAGE) {
    await this.go("about:blank");
    await this.go(page + hash);
    await this.until("globalThis.Lab && Lab.page && !Lab.page.busy || !!document.getElementById('broken')", 30000);
  }

  // The value of an expression (promises are awaited), as JSON.
  async eval(text) {
    const wrapped = `(async () => JSON.stringify(await (${text})))()`;
    if (this.fox) {
      const r = await this.send("script.evaluate", { expression: wrapped, awaitPromise: true, target: { context: this.context } });
      if (r.type === "exception") throw new Error(r.exceptionDetails.text);
      return r.result.value === undefined ? undefined : JSON.parse(r.result.value);
    }
    const r = await this.send("Runtime.evaluate", { expression: wrapped, awaitPromise: true, returnByValue: true });
    if (r.exceptionDetails) throw new Error(r.exceptionDetails.exception?.description || r.exceptionDetails.text);
    return r.result.value === undefined ? undefined : JSON.parse(r.result.value);
  }

  async until(text, ms = 15000) {
    const end = Date.now() + ms;
    for (;;) {
      let v;
      try { v = await this.eval(text); } catch (e) { if (Date.now() > end) throw e; }
      if (v) return v;
      if (Date.now() > end) throw new Error(`${this.name}: still not true after ${ms} ms: ${text}`);
      await pause(50);
    }
  }

  // A real click or tap in the middle of an element, scrolled to first.
  async press(selector) {
    const at = await this.eval(`(() => { const e = document.querySelector(${JSON.stringify(selector)});
      e.scrollIntoView({ block: "center" }); const r = e.getBoundingClientRect();
      const x = r.x + r.width / 2, y = r.y + r.height / 2, top = document.elementFromPoint(x, y);
      return { x, y, hit: e === top || e.contains(top) }; })()`);
    if (!at.hit) throw new Error(selector + " is covered or off the screen");
    if (this.fox) {
      await this.send("input.performActions", { context: this.context, actions: [{ type: "pointer", id: "m", actions: [
        { type: "pointerMove", x: Math.round(at.x), y: Math.round(at.y) }, { type: "pointerDown", button: 0 }, { type: "pointerUp", button: 0 }] }] });
    } else if (this.touch) {
      await this.send("Input.dispatchTouchEvent", { type: "touchStart", touchPoints: [at] });
      await this.send("Input.dispatchTouchEvent", { type: "touchEnd", touchPoints: [] });
    } else {
      for (const type of ["mousePressed", "mouseReleased"]) {
        await this.send("Input.dispatchMouseEvent", { type, x: at.x, y: at.y, button: "left", clickCount: 1 });
      }
    }
  }

  async picture(file) {
    const { data } = this.fox ? await this.send("browsingContext.captureScreenshot", { context: this.context })
      : await this.send("Page.captureScreenshot", { format: "png" });
    fs.mkdirSync(path.dirname(file), { recursive: true });
    fs.writeFileSync(file, Buffer.from(data, "base64"));
  }

  async close() {
    try { await Promise.race([this.send(this.fox ? "browser.close" : "Browser.close"), pause(3000)]); } catch (e) { /* gone */ }
    await Promise.race([new Promise(r => this.process.exitCode === null ? this.process.once("exit", r) : r()), pause(4000)]);
    if (this.process.exitCode === null) this.process.kill();
    await pause(300);
    try { fs.rmSync(this.profile, { recursive: true, force: true, maxRetries: 5, retryDelay: 300 }); } catch (e) { /* the system clears it */ }
  }
}

module.exports = { Browser, PAGE, found, pause };
