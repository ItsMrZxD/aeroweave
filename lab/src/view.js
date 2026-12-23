// The picture: plain WebGL2, z up. Drones are drawn with their tilt and spinning rotors
// (viewer/view3d.js has no tilt yet). Without WebGL2: a map from above.
"use strict";
(Lab => {
  const FOV = 0.8, TRAIL = 100;         // rad; steps of trail behind each drone
  const VERTEX = `#version 300 es
    layout(location=0) in vec3 p; layout(location=1) in vec3 n; layout(location=2) in vec4 c;
    uniform mat4 vp; out vec3 vn; out vec4 vc;
    void main() { vn = n; vc = c; gl_Position = vp * vec4(p, 1.0); }`;
  const FRAGMENT = `#version 300 es
    precision mediump float; in vec3 vn; in vec4 vc; out vec4 o;
    void main() { float l = dot(vn, vn) < 0.1 ? 1.0
      : 0.68 + 0.32 * max(dot(normalize(vn), normalize(vec3(-0.4, -0.6, 0.8))), 0.0);
      o = vec4(vc.rgb * l, vc.a); }`;

  const rgb = (name, a = 1) => {
    const v = getComputedStyle(document.documentElement).getPropertyValue(name).trim();
    const n = parseInt(v.slice(1), 16);
    return [(n >> 16 & 255) / 255, (n >> 8 & 255) / 255, (n & 255) / 255, a];
  };

  // Triangles or lines: position, normal, colour, ten numbers a corner.
  class Soup {
    constructor() { this.data = new Float32Array(65536); this.n = 0; }
    clear() { this.n = 0; }
    corner(x, y, z, nx, ny, nz, c) {
      if (this.n + 10 > this.data.length) {
        const more = new Float32Array(this.data.length * 2);
        more.set(this.data);
        this.data = more;
      }
      const d = this.data, k = this.n;
      d[k] = x; d[k + 1] = y; d[k + 2] = z; d[k + 3] = nx; d[k + 4] = ny; d[k + 5] = nz;
      d[k + 6] = c[0]; d[k + 7] = c[1]; d[k + 8] = c[2]; d[k + 9] = c[3];
      this.n = k + 10;
    }
    line(a, b, c) {
      this.corner(a[0], a[1], a[2], 0, 0, 0, c);
      this.corner(b[0], b[1], b[2], 0, 0, 0, c);
    }
    quad(a, b, c, d, n, colour) {
      for (const p of [a, b, c, a, c, d]) this.corner(p[0], p[1], p[2], n[0], n[1], n[2], colour);
    }
    box(x0, y0, z0, x1, y1, z1, c) {
      this.quad([x0, y0, z1], [x1, y0, z1], [x1, y1, z1], [x0, y1, z1], [0, 0, 1], c);
      this.quad([x0, y0, z0], [x1, y0, z0], [x1, y0, z1], [x0, y0, z1], [0, -1, 0], c);
      this.quad([x1, y0, z0], [x1, y1, z0], [x1, y1, z1], [x1, y0, z1], [1, 0, 0], c);
      this.quad([x1, y1, z0], [x0, y1, z0], [x0, y1, z1], [x1, y1, z1], [0, 1, 0], c);
      this.quad([x0, y1, z0], [x0, y0, z0], [x0, y0, z1], [x0, y1, z1], [-1, 0, 0], c);
    }
  }

  // Shared by both pictures of a split.
  const camera = { yaw: -1.9, pitch: 0.42, zoom: 1, pan: [0, 0], follow: -1 };

  class View {
    // onPick(id): a drone was clicked.
    constructor(canvas, onPick) {
      this.canvas = canvas;
      this.onPick = onPick;
      this.spots = [];
      this.gl = canvas.getContext("webgl2", { antialias: true });
      if (this.gl) this.setUp(); else this.pen = canvas.getContext("2d");
      canvas.addEventListener("webglcontextlost", e => e.preventDefault());
      canvas.addEventListener("webglcontextrestored", () => this.setUp());
      this.listen();
    }

    get flat() { return !this.gl; }

    setUp() {
      const gl = this.gl, program = gl.createProgram();
      for (const [type, text] of [[gl.VERTEX_SHADER, VERTEX], [gl.FRAGMENT_SHADER, FRAGMENT]]) {
        const s = gl.createShader(type);
        gl.shaderSource(s, text);
        gl.compileShader(s);
        gl.attachShader(program, s);
      }
      gl.linkProgram(program);
      this.program = program;
      this.vp = gl.getUniformLocation(program, "vp");
      this.buffer = gl.createBuffer();
      this.vao = gl.createVertexArray();
      gl.bindVertexArray(this.vao);
      gl.bindBuffer(gl.ARRAY_BUFFER, this.buffer);
      [[3, 0], [3, 12], [4, 24]].forEach(([size, at], k) => {
        gl.enableVertexAttribArray(k);
        gl.vertexAttribPointer(k, size, gl.FLOAT, false, 40, at);
      });
      this.solid = new Soup();      // ground and buildings
      this.bodies = new Soup();     // drones
      this.lines = new Soup();
    }

    listen() {
      const c = this.canvas, down = new Map();
      let moved = 0, apart = 0;
      const spread = () => {
        const [a, b] = [...down.values()];
        return Math.hypot(a.x - b.x, a.y - b.y);
      };
      c.addEventListener("pointerdown", e => {
        c.setPointerCapture(e.pointerId);
        down.set(e.pointerId, { x: e.clientX, y: e.clientY });
        if (down.size === 1) moved = 0;
        if (down.size === 2) apart = spread();
      });
      c.addEventListener("pointermove", e => {
        const was = down.get(e.pointerId);
        if (!was) return;
        const dx = e.clientX - was.x, dy = e.clientY - was.y;
        down.set(e.pointerId, { x: e.clientX, y: e.clientY });
        moved += Math.abs(dx) + Math.abs(dy);
        if (down.size === 2) {
          const now = spread();
          this.zoom(now / (apart || now));
          apart = now;
        } else {
          camera.yaw -= dx * 0.008;
          camera.pitch = Math.min(1.5, Math.max(0.05, camera.pitch + dy * 0.006));
        }
        this.changed();
      });
      const up = e => {
        if (down.delete(e.pointerId) && down.size === 0 && moved < 8 && e.type === "pointerup") {
          const box = c.getBoundingClientRect(), x = e.clientX - box.left, y = e.clientY - box.top;
          const near = this.spots.map(s => [Math.hypot(s.x - x, s.y - y), s.id])
            .sort((a, b) => a[0] - b[0])[0];
          if (near && near[0] < 30) this.onPick(near[1]);
        }
      };
      c.addEventListener("pointerup", up);
      c.addEventListener("pointercancel", up);
      c.addEventListener("wheel", e => {
        e.preventDefault();
        this.zoom(Math.exp(-e.deltaY * 0.0012));
      }, { passive: false });
    }

    zoom(by) {
      camera.zoom = Math.min(8, Math.max(0.4, camera.zoom * by));
      this.changed();
    }

    changed() { if (this.redraw) this.redraw(); }

    // run, step to show, spin: seconds for the rotors, picked: drone id or -1
    draw(run, step, spin, picked) {
      const w = this.canvas.clientWidth, h = this.canvas.clientHeight;
      const dpr = Math.min(2, window.devicePixelRatio || 1);
      if (!w || !h) return;
      const W = Math.round(w * dpr), H = Math.round(h * dpr);
      if (this.canvas.width !== W || this.canvas.height !== H) {
        this.canvas.width = W;
        this.canvas.height = H;
      }
      const radius = Lab.SCENES[run.config.scene].radius * (this.canvas.clientWidth < 500 ? 1.1 : 1), M = Lab.MID, f = run.frames[step];
      this.spots = [];
      if (this.flat) return this.drawFlat(run, step, picked, w, h, dpr, radius);

      const gl = this.gl, solid = this.solid, lines = this.lines;
      solid.clear();
      this.bodies.clear();
      lines.clear();
      const ground = rgb("--ground"), grid = rgb("--grid"), block = rgb("--block");
      const reach = radius * 2.2;
      solid.quad([M - reach, M - reach, -0.02], [M + reach, M - reach, -0.02],
        [M + reach, M + reach, -0.02], [M - reach, M + reach, -0.02], [0, 0, 0], ground);
      for (let k = -Math.floor(reach / 5); k <= reach / 5; k++) {
        lines.line([M + 5 * k, M - reach, 0], [M + 5 * k, M + reach, 0], grid);
        lines.line([M - reach, M + 5 * k, 0], [M + reach, M + 5 * k, 0], grid);
      }
      for (const o of run.scenario.obstacles) solid.box(o.x, o.y, 0, o.x + o.w, o.y + o.h, o.z1, block);

      const c = camera, cp = Math.cos(c.pitch), back = [cp * Math.cos(c.yaw), cp * Math.sin(c.yaw), Math.sin(c.pitch)];
      const right = [-Math.sin(c.yaw), Math.cos(c.yaw), 0];
      const up = [-right[1] * back[2], right[0] * back[2], right[1] * back[0] - right[0] * back[1]];
      // It looks at the middle; with one drone, at a point between the middle and the drone.
      const lone = run.count === 1 ? 0.6 : 0, low = radius * 0.22;
      const at = [M + lone * (f[0] - M), M + lone * (f[1] - M), low + lone * (f[2] - low)];
      const far = radius * (w < h ? 1.6 * h / w : 1.75) / c.zoom;
      const eye = at.map((v, k) => v + back[k] * far);
      const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
      const s = 1 / Math.tan(FOV / 2), near = far * 0.02, end = far + reach * 4;
      const rows = [right, up, back].map(v => [...v, -dot(v, eye)]), vp = new Float32Array(16);
      for (let k = 0; k < 4; k++) {
        vp[k * 4] = rows[0][k] * s * h / w;
        vp[k * 4 + 1] = rows[1][k] * s;
        vp[k * 4 + 2] = rows[2][k] * (end + near) / (near - end) + (k === 3 ? 2 * end * near / (near - end) : 0);
        vp[k * 4 + 3] = -rows[2][k];
      }
      const pixel = 2 * Math.tan(FOV / 2) / h;

      for (let i = 0; i < run.count; i++) {
        const k = i * 9, p = [f[k], f[k + 1], f[k + 2]], gone = f[k + 7] !== 0;
        const colour = rgb(gone ? "--lost" : i === picked ? "--picked" : "--drone");
        const depth = dot([eye[0] - p[0], eye[1] - p[1], eye[2] - p[2]], back);
        const size = Math.max(run.scenario.drone_types[run.scenario.drones[i].type].rotors.arm * 1.7,
          (w < 500 ? 12 : 17) * pixel * depth);     // never too small to see
        this.drone(p, f.subarray(k + 3, k + 7), size, colour, gone ? 0 : spin * 23 + i);
        lines.line(p, [p[0], p[1], 0], [...colour.slice(0, 3), 0.35]);
        for (let t = Math.max(1, step - TRAIL); t <= step; t++) {
          const a = run.frames[t - 1], b = run.frames[t], fade = 0.7 * (1 - (step - t) / TRAIL);
          lines.line([a[k], a[k + 1], a[k + 2]], [b[k], b[k + 1], b[k + 2]], [...colour.slice(0, 3), fade]);
        }
        const x = dot(right, p) - dot(right, eye), y = dot(up, p) - dot(up, eye);
        this.spots.push({ id: i, x: w / 2 + x / depth / pixel, y: h / 2 - y / depth / pixel });
      }

      gl.viewport(0, 0, W, H);
      gl.clearColor(...rgb("--sky"));
      gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
      gl.enable(gl.DEPTH_TEST);
      gl.enable(gl.BLEND);
      gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);
      gl.useProgram(this.program);
      gl.uniformMatrix4fv(this.vp, false, vp);
      gl.bindVertexArray(this.vao);
      gl.bindBuffer(gl.ARRAY_BUFFER, this.buffer);
      const put = (soup, mode) => {
        gl.bufferData(gl.ARRAY_BUFFER, soup.data.subarray(0, soup.n), gl.STREAM_DRAW);
        gl.drawArrays(mode, 0, soup.n / 10);
      };
      put(solid, gl.TRIANGLES);
      put(lines, gl.LINES);
      // Behind a building a drone shimmers through, so that none gets lost.
      gl.depthFunc(gl.GREATER);
      gl.depthMask(false);
      gl.blendFunc(gl.CONSTANT_ALPHA, gl.ONE_MINUS_CONSTANT_ALPHA);
      gl.blendColor(0, 0, 0, 0.3);
      put(this.bodies, gl.TRIANGLES);
      gl.depthFunc(gl.LESS);
      gl.depthMask(true);
      gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);
      put(this.bodies, gl.TRIANGLES);
    }

    drone(p, q, size, colour, turn) {
      const [w, x, y, z] = q;
      const X = [1 - 2 * (y * y + z * z), 2 * (x * y + w * z), 2 * (x * z - w * y)];
      const Y = [2 * (x * y - w * z), 1 - 2 * (x * x + z * z), 2 * (y * z + w * x)];
      const Z = [2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y)];
      const to = (a, b, c) => [0, 1, 2].map(k => p[k] + size * (a * X[k] + b * Y[k] + c * Z[k]));
      const s = this.bodies;
      s.quad(to(0.3, 0.16, 0.1), to(-0.3, 0.16, 0.1), to(-0.3, -0.16, 0.1), to(0.3, -0.16, 0.1), Z, colour);
      s.quad(to(0.3, 0.16, -0.1), to(-0.3, 0.16, -0.1), to(-0.3, -0.16, -0.1), to(0.3, -0.16, -0.1),
        Z.map(v => -v), colour);
      for (const g of [1, -1]) {
        s.quad(to(0.3, 0.16 * g, 0.1), to(-0.3, 0.16 * g, 0.1), to(-0.3, 0.16 * g, -0.1), to(0.3, 0.16 * g, -0.1),
          Y.map(v => v * g), colour);
        s.quad(to(0.3 * g, 0.16, 0.1), to(0.3 * g, -0.16, 0.1), to(0.3 * g, -0.16, -0.1), to(0.3 * g, 0.16, -0.1),
          X.map(v => v * g), colour);
      }
      const nose = rgb("--nose");
      s.quad(to(0.42, 0.05, 0.05), to(0.3, 0.12, 0.05), to(0.3, -0.12, 0.05), to(0.42, -0.05, 0.05), Z, nose);
      for (let r = 0; r < 4; r++) {
        const a = Math.PI / 4 + r * Math.PI / 2, cx = 0.62 * Math.cos(a), cy = 0.62 * Math.sin(a);
        const side = 0.035;
        s.quad(to(side * Math.sin(a), -side * Math.cos(a), 0.04), to(cx + side * Math.sin(a), cy - side * Math.cos(a), 0.04),
          to(cx - side * Math.sin(a), cy + side * Math.cos(a), 0.04), to(-side * Math.sin(a), side * Math.cos(a), 0.04),
          Z, colour);
        for (let k = 0; k < 12; k++) {
          const a0 = k * Math.PI / 6, a1 = a0 + Math.PI / 6, disc = [...colour.slice(0, 3), 0.3];
          for (const [u, v] of [[0, 0], [Math.cos(a0), Math.sin(a0)], [Math.cos(a1), Math.sin(a1)]]) {
            s.corner(...to(cx + 0.36 * u, cy + 0.36 * v, 0.12), 0, 0, 0, disc);
          }
        }
        const b = turn * (r % 2 ? -1 : 1), bx = 0.36 * Math.cos(b), by = 0.36 * Math.sin(b);
        s.quad(to(cx + bx - by * 0.1, cy + by + bx * 0.1, 0.13), to(cx + bx + by * 0.1, cy + by - bx * 0.1, 0.13),
          to(cx - bx + by * 0.1, cy - by - bx * 0.1, 0.13), to(cx - bx - by * 0.1, cy - by + bx * 0.1, 0.13), Z, nose);
      }
    }

    drawFlat(run, step, picked, w, h, dpr, radius) {
      const g = this.pen, scale = Math.min(w, h) / (2.4 * radius) * camera.zoom, M = Lab.MID;
      const css = name => getComputedStyle(document.documentElement).getPropertyValue(name);
      g.setTransform(dpr, 0, 0, dpr, 0, 0);
      g.fillStyle = css("--ground");
      g.fillRect(0, 0, w, h);
      const X = x => w / 2 + (x - M) * scale, Y = y => h / 2 - (y - M) * scale;
      g.fillStyle = css("--block");
      for (const o of run.scenario.obstacles) g.fillRect(X(o.x), Y(o.y + o.h), o.w * scale, o.h * scale);
      const f = run.frames[step];
      g.font = "12px system-ui";
      for (let i = 0; i < run.count; i++) {
        const k = i * 9, x = X(f[k]), y = Y(f[k + 1]);
        g.fillStyle = g.strokeStyle = css(f[k + 7] !== 0 ? "--lost" : i === picked ? "--picked" : "--drone");
        g.beginPath();
        for (let t = Math.max(0, step - TRAIL); t <= step; t++) g.lineTo(X(run.frames[t][k]), Y(run.frames[t][k + 1]));
        g.stroke();
        g.beginPath();
        g.arc(x, y, 6, 0, 7);
        g.fill();
        g.fillText(f[k + 2].toFixed(0) + " m", x + 9, y + 4);
        this.spots.push({ id: i, x, y });
      }
    }
  }

  Object.assign(Lab, { View, camera });
})(globalThis.Lab);
