// The 3D view of the replay map, for runs recorded in 3D (docs/p1-3d-spec.md,
// part C). Plain WebGL2, no library, and a classic script, so index.html still
// works when opened from disk. z is up and the ground is z = 0.
//
// Each view owns two canvases: a WebGL one for the world, and a 2D one on top for
// what has a fixed size on screen (labels, state rings, crosses). index.html says
// what to draw (scene3d there); this file only draws it and moves the camera.
"use strict";

window.AwView3D = (() => {
  const FOV = 45 * Math.PI / 180;
  const MARK_PX = 4;                 // a drone is never drawn smaller than this radius
  const TRAIL_LIMIT = 2000000;       // vertices; longer runs get coarser trails
  const FLOATS = 8;                  // per vertex of a line or see-through face: xyz rgba dist
  const INSTANCE = 8;                // per drone: xyz radius rgb dashed
  const LIGHT = [-0.35, -0.55, 0.76];

  /* ---- Camera: one for all views, so two runs turn and zoom together ----- */

  const HOME = { yaw: -Math.PI / 2, pitch: 0.62, zoom: 1, target: null };
  const camera = { ...HOME };
  const reset = () => { Object.assign(camera, HOME); };

  // Unit vectors from the angles: back (target to eye), right and up on screen.
  function basis(yaw, pitch) {
    const c = Math.cos(pitch), back = [c * Math.cos(yaw), c * Math.sin(yaw), Math.sin(pitch)];
    const right = [-Math.sin(yaw), Math.cos(yaw), 0];
    const up = [-right[1] * back[2], right[0] * back[2], right[1] * back[0] - right[0] * back[1]];
    return { back, right, up };
  }

  const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];

  // Column-major view-projection matrix.
  function viewProjection(eye, b, aspect, near, far) {
    const f = 1 / Math.tan(FOV / 2);
    const rows = [b.right, b.up, b.back].map(v => [v[0], v[1], v[2], -dot(v, eye)]);
    const m = new Float32Array(16);
    const a = (far + near) / (near - far), c = 2 * far * near / (near - far);
    for (let col = 0; col < 4; col++) {
      m[col * 4] = f / aspect * rows[0][col];
      m[col * 4 + 1] = f * rows[1][col];
      m[col * 4 + 2] = a * rows[2][col] + (col === 3 ? c : 0);
      m[col * 4 + 3] = -rows[2][col];
    }
    return m;
  }

  // The distance at which the box (world footprint, content height) just fits,
  // seen from the home direction.
  function fitDistance(world, aspect) {
    const b = basis(HOME.yaw, HOME.pitch), t = world.centre;
    const ty = Math.tan(FOV / 2) * 0.86, tx = ty * aspect;
    let far = 1;
    for (let k = 0; k < 8; k++) {
      const p = [(k & 1 ? world.width : 0) - t[0], (k & 2 ? world.height : 0) - t[1], (k & 4 ? world.top : 0) - t[2]];
      const toward = dot(p, b.back);
      far = Math.max(far, toward + Math.abs(dot(p, b.right)) / tx, toward + Math.abs(dot(p, b.up)) / ty);
    }
    return far;
  }

  /* ---- Shapes ------------------------------------------------------------ */

  const finite = v => Number.isFinite(v);

  // The corners of a scenario shape, or null.
  function footprint(o) {
    if (o && o.type === "rect" && [o.x, o.y, o.w, o.h].every(finite) && o.w > 0 && o.h > 0) {
      return [[o.x, o.y], [o.x + o.w, o.y], [o.x + o.w, o.y + o.h], [o.x, o.y + o.h]];
    }
    if (o && o.type === "polygon" && Array.isArray(o.points) && o.points.length >= 3 &&
      o.points.every(p => Array.isArray(p) && finite(p[0]) && finite(p[1]))) return o.points;
    return null;
  }

  // z0 / z1 of the first of these objects that has them, else ground to ceiling.
  function heights(ceiling, ...sources) {
    const pick = (key, other) => {
      const found = sources.find(s => s && finite(s[key]));
      return found ? found[key] : other;
    };
    return { z0: pick("z0", 0), z1: pick("z1", ceiling) };
  }

  const signedArea = points => points.reduce((sum, p, i) => {
    const q = points[(i + 1) % points.length];
    return sum + p[0] * q[1] - q[0] * p[1];
  }, 0) / 2;

  // Ear clipping, for any simple polygon given counter-clockwise: [[a, b, c], ...].
  function triangulate(points) {
    const left = points.map((p, i) => i), out = [];
    const cross = (a, b, c) => (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);
    while (left.length > 3) {
      let cut = -1;
      for (let k = 0; k < left.length && cut < 0; k++) {
        const i = left[(k + left.length - 1) % left.length], j = left[k], m = left[(k + 1) % left.length];
        const a = points[i], b = points[j], c = points[m], turn = cross(a, b, c);
        if (turn < -1e-12) continue;
        if (turn <= 1e-12) { cut = k; break; }       // straight: drop the corner
        const blocked = left.some(n => n !== i && n !== j && n !== m && cross(a, b, points[n]) >= 0 &&
          cross(b, c, points[n]) >= 0 && cross(c, a, points[n]) >= 0);
        if (!blocked) { out.push([i, j, m]); cut = k; }
      }
      if (cut < 0) break;                            // not a simple polygon: leave the rest
      left.splice(cut, 1);
    }
    if (left.length === 3) out.push([left[0], left[1], left[2]]);
    return out;
  }

  // Calls face(corner, normal) three times per triangle of the shape pulled up
  // from z0 to z1.
  function prism(points, z0, z1, face) {
    const ring = signedArea(points) < 0 ? [...points].reverse() : points;
    for (const triangle of triangulate(ring)) {
      for (const i of triangle) face([ring[i][0], ring[i][1], z1], [0, 0, 1]);
      for (const i of [...triangle].reverse()) face([ring[i][0], ring[i][1], z0], [0, 0, -1]);
    }
    ring.forEach((a, i) => {
      const b = ring[(i + 1) % ring.length], length = Math.hypot(b[0] - a[0], b[1] - a[1]) || 1;
      const n = [(b[1] - a[1]) / length, (a[0] - b[0]) / length, 0];
      const quad = [[a[0], a[1], z0], [b[0], b[1], z0], [b[0], b[1], z1], [a[0], a[1], z1]];
      for (const k of [0, 1, 2, 0, 2, 3]) face(quad[k], n);
    });
  }

  // "#rrggbb" -> [r, g, b] of 0..1.
  const parsed = new Map();
  function rgb(hex) {
    let c = parsed.get(hex);
    if (!c) {
      const v = parseInt(String(hex).slice(1), 16) || 0;
      parsed.set(hex, c = [(v >> 16 & 255) / 255, (v >> 8 & 255) / 255, (v & 255) / 255]);
    }
    return c;
  }
  const mix = (a, b, t) => a.map((v, k) => v + (b[k] - v) * t);

  // A growing list of vertices for lines or see-through faces.
  function soup() {
    let data = new Float32Array(256 * FLOATS), count = 0;
    const s = {
      clear() { count = 0; },
      get count() { return count; },
      get data() { return data.subarray(0, count * FLOATS); },
      add(x, y, z, c, alpha, dist) {
        if ((count + 1) * FLOATS > data.length) {
          const more = new Float32Array(data.length * 2);
          more.set(data);
          data = more;
        }
        const o = count++ * FLOATS;
        data[o] = x; data[o + 1] = y; data[o + 2] = z;
        data[o + 3] = c[0]; data[o + 4] = c[1]; data[o + 5] = c[2];
        data[o + 6] = alpha; data[o + 7] = dist || 0;
      },
      line(a, b, c, alpha) {
        const length = Math.hypot(b[0] - a[0], b[1] - a[1], b[2] - a[2]);
        s.add(a[0], a[1], a[2], c, alpha, 0);
        s.add(b[0], b[1], b[2], c, alpha, length);
      },
      // A line cut into dashes of "dash" metres.
      dashed(a, b, c, alpha, dash) {
        const length = Math.hypot(b[0] - a[0], b[1] - a[1], b[2] - a[2]);
        const at = t => [0, 1, 2].map(k => a[k] + (b[k] - a[k]) * t);
        for (let d = 0; d < length; d += dash * 2) s.line(at(d / length), at(Math.min(1, (d + dash) / length)), c, alpha);
      },
      // A circle of radius r around p, in the plane of the axes u and v (0, 1, 2).
      ring(p, r, c, alpha, u, v, parts, gaps, keep) {
        const at = k => {
          const q = [p[0], p[1], p[2]], a = k / parts * 2 * Math.PI;
          q[u] += r * Math.cos(a);
          q[v] += r * Math.sin(a);
          return q;
        };
        for (let k = 0; k < parts; k += gaps ? 2 : 1) {
          const a = at(k), b = at(k + 1);
          if (!keep || (keep(a) && keep(b))) s.line(a, b, c, alpha);
        }
      }
    };
    return s;
  }

  function unitSphere() {
    const out = [], rows = 8, around = 12;
    const at = (i, j) => {
      const a = i / rows * Math.PI, b = j / around * 2 * Math.PI;
      return [Math.sin(a) * Math.cos(b), Math.sin(a) * Math.sin(b), Math.cos(a)];
    };
    for (let i = 0; i < rows; i++) {
      for (let j = 0; j < around; j++) {
        for (const [di, dj] of [[0, 0], [1, 0], [1, 1], [0, 0], [1, 1], [0, 1]]) {
          const p = at(i + di, j + dj);
          out.push(...p, ...p);
        }
      }
    }
    return new Float32Array(out);
  }

  // A flying drone: the bundled drone model (drone-mesh.js), or the sphere if it
  // is missing. [x,y,z,nx,ny,nz] per vertex, already Z up and radius 1.
  function unitDrone() {
    return (typeof window !== "undefined" && window.AW_DRONE_MESH) || unitSphere();
  }

  // A landed drone: the square of the top view.
  function unitCube() {
    const out = [], h = 0.8;
    prism([[-h, -h], [h, -h], [h, h], [-h, h]], -h, h, (p, n) => out.push(...p, ...n));
    return new Float32Array(out);
  }

  /* ---- Trails ------------------------------------------------------------ */

  // The paths of these drones as line segments in time order, so "flown up to
  // frame f" is simply the first ends[f] vertices.
  function trail(r, drones, colorOf) {
    const n = r.ids.length, world = r.scenario.world;
    let step = Math.hypot(world.width, world.height) / 1500;
    for (;; step *= 2) {
      const out = soup(), ends = new Int32Array(r.count);
      const last = new Float64Array(n * 4), open = new Uint8Array(n);
      for (let f = 0; f < r.count && out.count <= TRAIL_LIMIT; f++) {
        for (const i of drones) {
          const slot = f * n + i;
          if (r.status[slot] === 255) { open[i] = 0; continue; }
          const x = r.data[slot * 5], y = r.data[slot * 5 + 1], z = r.z[slot], o = i * 4;
          if (!open[i]) {
            open[i] = 1;
            last.set([x, y, z, last[o + 3]], o);
            continue;
          }
          const moved = Math.hypot(x - last[o], y - last[o + 1], z - last[o + 2]);
          // The last point before a gap or the end is always kept.
          const final = f === r.count - 1 || r.status[slot + n] === 255;
          if (moved < step && !(final && moved > 0)) continue;
          const c = colorOf(i);
          out.add(last[o], last[o + 1], last[o + 2], c, 1, last[o + 3]);
          out.add(x, y, z, c, 1, last[o + 3] + moved);
          last.set([x, y, z, last[o + 3] + moved], o);
        }
        ends[f] = out.count;
      }
      if (out.count <= TRAIL_LIMIT) return { out, ends };
    }
  }

  /* ---- Imported worlds (world.json: docs/p2-spec.md, P2c) ---------------- */

  // The occupancy grid of a world file as {nx, ny, nz, cell, origin, solid} with
  // solid[(ix * ny + iy) * nz + iz] = 1 (the file's packed bits, least significant
  // bit first), or null if the world has none or it is broken.
  function decodeVoxels(world) {
    const g = world && world.collision && world.collision.voxels;
    if (!g || !(g.cell > 0) || !(g.nx > 0 && g.ny > 0 && g.nz > 0) || !Array.isArray(g.origin)) return null;
    let raw;
    try { raw = atob(g.bits); } catch (e) { return null; }
    const cells = g.nx * g.ny * g.nz;
    if (raw.length < Math.ceil(cells / 8)) return null;
    const solid = new Uint8Array(cells);
    for (let n = 0; n < cells; n++) solid[n] = (raw.charCodeAt(n >> 3) >> (n & 7)) & 1;
    return { nx: g.nx, ny: g.ny, nz: g.nz, cell: g.cell, origin: g.origin, solid };
  }

  // The triangles of a world's visual meshes as [x, y, z, nx, ny, nz] per vertex
  // (flat shaded), appended to `out`. Returns the triangle count.
  function meshFaces(world, out) {
    let count = 0;
    const meshes = (world && world.visual && world.visual.meshes) || [];
    for (const m of meshes) {
      const v = m.vertices, ix = m.indices;
      if (!Array.isArray(v) || !Array.isArray(ix)) continue;
      for (let k = 0; k + 2 < ix.length; k += 3) {
        const a = ix[k] * 3, b = ix[k + 1] * 3, c = ix[k + 2] * 3;
        if (!(c + 2 < v.length) || !(a + 2 < v.length) || !(b + 2 < v.length) || a < 0 || b < 0 || c < 0) continue;
        const e = [v[b] - v[a], v[b + 1] - v[a + 1], v[b + 2] - v[a + 2]];
        const f = [v[c] - v[a], v[c + 1] - v[a + 1], v[c + 2] - v[a + 2]];
        let n = [e[1] * f[2] - e[2] * f[1], e[2] * f[0] - e[0] * f[2], e[0] * f[1] - e[1] * f[0]];
        const length = Math.hypot(...n);
        if (!length) continue;
        n = n.map(x => x / length);
        for (const o of [a, b, c]) out.push(v[o], v[o + 1], v[o + 2], ...n);
        count++;
      }
    }
    return count;
  }

  // The sharp edges and open borders of a world's visual meshes as [x0, y0, z0,
  // x1, y1, z1] per line: where two triangles meet at an angle, or one stands alone.
  function meshEdges(world) {
    const out = [];
    for (const m of (world && world.visual && world.visual.meshes) || []) {
      const v = m.vertices, ix = m.indices;
      if (!Array.isArray(v) || !Array.isArray(ix)) continue;
      const seen = new Map();
      for (let k = 0; k + 2 < ix.length; k += 3) {
        const t = [ix[k], ix[k + 1], ix[k + 2]];
        if (t.some(i => !(i >= 0 && i * 3 + 2 < v.length))) continue;
        const e = [v[t[1] * 3] - v[t[0] * 3], v[t[1] * 3 + 1] - v[t[0] * 3 + 1], v[t[1] * 3 + 2] - v[t[0] * 3 + 2]];
        const f = [v[t[2] * 3] - v[t[0] * 3], v[t[2] * 3 + 1] - v[t[0] * 3 + 1], v[t[2] * 3 + 2] - v[t[0] * 3 + 2]];
        let n = [e[1] * f[2] - e[2] * f[1], e[2] * f[0] - e[0] * f[2], e[0] * f[1] - e[1] * f[0]];
        const length = Math.hypot(...n);
        if (!length) continue;
        n = n.map(x => x / length);
        for (let j = 0; j < 3; j++) {
          const a = t[j], b = t[(j + 1) % 3], key = a < b ? a + "_" + b : b + "_" + a;
          const found = seen.get(key);
          if (found) found.normals.push(n); else seen.set(key, { a, b, normals: [n] });
        }
      }
      for (const { a, b, normals } of seen.values()) {
        if (normals.length > 1 && normals.every(n => n[0] * normals[0][0] + n[1] * normals[0][1] + n[2] * normals[0][2] > 0.97)) continue;
        out.push(v[a * 3], v[a * 3 + 1], v[a * 3 + 2], v[b * 3], v[b * 3 + 1], v[b * 3 + 2]);
      }
    }
    return out;
  }

  const FACES = [[1, 0, 0], [-1, 0, 0], [0, 1, 0], [0, -1, 0], [0, 0, 1], [0, 0, -1]];

  // The faces of occupied cells that touch an empty cell or the grid's edge, as
  // [x, y, z, nx, ny, nz] per vertex. Returns the face count.
  function voxelFaces(grid, out) {
    const { nx, ny, nz, cell, origin, solid } = grid;
    const at = (i, j, k) => i >= 0 && j >= 0 && k >= 0 && i < nx && j < ny && k < nz && solid[(i * ny + j) * nz + k];
    let faces = 0;
    for (let i = 0; i < nx; i++) {
      for (let j = 0; j < ny; j++) {
        for (let k = 0; k < nz; k++) {
          if (!solid[(i * ny + j) * nz + k]) continue;
          for (const n of FACES) {
            if (at(i + n[0], j + n[1], k + n[2])) continue;
            // Corners of the face on the +n side of the cell, in a ring.
            const base = [i + (n[0] > 0 ? 1 : 0), j + (n[1] > 0 ? 1 : 0), k + (n[2] > 0 ? 1 : 0)];
            const u = n[0] ? [0, 1, 0] : [1, 0, 0], w = n[2] ? [0, 1, 0] : [0, 0, 1];
            const corner = (a, b) => [0, 1, 2].map(q => origin[q] + (base[q] + u[q] * a + w[q] * b) * cell);
            const ring = [corner(0, 0), corner(1, 0), corner(1, 1), corner(0, 1)];
            for (const q of [0, 1, 2, 0, 2, 3]) out.push(...ring[q], ...n);
            faces++;
          }
        }
      }
    }
    return faces;
  }

  // Wall-to-ground view of the cells of a voxel grid for the 2D view: [x, y, w, h]
  // rectangles (metres) of the columns with anything solid in them, runs merged.
  function voxelFootprint(grid) {
    const { nx, ny, nz, cell, origin, solid } = grid, out = [];
    for (let i = 0; i < nx; i++) {
      let start = -1;
      for (let j = 0; j <= ny; j++) {
        let any = false;
        if (j < ny) for (let k = 0; k < nz && !any; k++) any = solid[(i * ny + j) * nz + k] === 1;
        if (any && start < 0) start = j;
        if (!any && start >= 0) {
          out.push([origin[0] + i * cell, origin[1] + start * cell, cell, (j - start) * cell]);
          start = -1;
        }
      }
    }
    return out;
  }

  /* ---- Shaders ----------------------------------------------------------- */

  const head = "#version 300 es\nprecision highp float;\n";

  // Lines and see-through faces, coloured per vertex.
  const FLAT = [head + `
    layout(location = 0) in vec3 aPos;
    layout(location = 1) in vec4 aColor;
    layout(location = 2) in float aDist;
    uniform mat4 uVP;
    out vec4 vColor;
    out float vDist;
    void main() { vColor = aColor; vDist = aDist; gl_Position = uVP * vec4(aPos, 1.0); }`,
  head + `
    in vec4 vColor;
    in float vDist;
    uniform float uAlpha, uDash;
    out vec4 color;
    void main() {
      if (uDash > 0.0 && mod(vDist, uDash) > uDash * 0.55) discard;
      color = vec4(vColor.rgb, vColor.a * uAlpha);
    }`];

  // Solid obstacles, lit from one side.
  const SOLID = [head + `
    layout(location = 0) in vec3 aPos;
    layout(location = 1) in vec3 aNormal;
    uniform mat4 uVP;
    out vec3 vNormal;
    void main() { vNormal = aNormal; gl_Position = uVP * vec4(aPos, 1.0); }`,
  head + `
    in vec3 vNormal;
    uniform vec3 uColor, uLight;
    out vec4 color;
    void main() { color = vec4(uColor * (0.6 + 0.4 * max(dot(vNormal, uLight), 0.0)), 1.0); }`];

  // One mesh drawn once per drone. A dashed one (run B on top of A) is half open.
  const MARKS = [head + `
    layout(location = 0) in vec3 aPos;
    layout(location = 1) in vec3 aNormal;
    layout(location = 2) in vec4 iPlace;
    layout(location = 3) in vec4 iLook;
    uniform mat4 uVP;
    uniform float uPixel;
    out vec3 vNormal;
    out vec4 vLook;
    void main() {
      float w = (uVP * vec4(iPlace.xyz, 1.0)).w;
      float r = max(iPlace.w, w * uPixel);
      vNormal = aNormal;
      vLook = iLook;
      gl_Position = uVP * vec4(iPlace.xyz + aPos * r, 1.0);
    }`,
  head + `
    in vec3 vNormal;
    in vec4 vLook;
    uniform vec3 uLight;
    out vec4 color;
    void main() {
      if (vLook.a > 0.5 && mod(floor(gl_FragCoord.x / 2.0) + floor(gl_FragCoord.y / 2.0), 2.0) < 1.0) discard;
      color = vec4(vLook.rgb * (0.65 + 0.35 * max(dot(vNormal, uLight), 0.0)), 1.0);
    }`];

  function compile(gl, [vertex, fragment], uniforms) {
    const program = gl.createProgram();
    for (const [type, source] of [[gl.VERTEX_SHADER, vertex], [gl.FRAGMENT_SHADER, fragment]]) {
      const shader = gl.createShader(type);
      gl.shaderSource(shader, source);
      gl.compileShader(shader);
      if (!gl.getShaderParameter(shader, gl.COMPILE_STATUS)) throw new Error(gl.getShaderInfoLog(shader));
      gl.attachShader(program, shader);
    }
    gl.linkProgram(program);
    if (!gl.getProgramParameter(program, gl.LINK_STATUS)) throw new Error(gl.getProgramInfoLog(program));
    const at = {};
    for (const name of uniforms) at[name] = gl.getUniformLocation(program, name);
    return { program, at };
  }

  /* ---- One view ---------------------------------------------------------- */

  let support = null;
  function available() {
    if (support === null) {
      try {
        const gl = document.createElement("canvas").getContext("webgl2");
        support = !!gl;
        const lose = gl && gl.getExtension("WEBGL_lose_context");
        if (lose) lose.loseContext();
      } catch (e) {
        support = false;
      }
    }
    return support;
  }

  const runNumbers = new WeakMap();
  let numbered = 0;
  const runNumber = r => {
    if (!runNumbers.has(r)) runNumbers.set(r, ++numbered);
    return runNumbers.get(r);
  };

  // hooks: onPick(id or null), onPan(), onReset(), onChange(). Returns null if
  // this canvas cannot have WebGL2.
  function create(canvas, overlay, hooks) {
    const gl = canvas.getContext("webgl2", { alpha: false, antialias: true });
    if (!gl) return null;
    const pen = overlay.getContext("2d");
    let programs, marks, dynamic, cache = null, lost = false;
    let shown = null;            // the last picture: size, camera and drones on screen

    // A vertex array. layout: [[location, size, stride, offset, divisor, buffer]].
    function vertexArray(layout) {
      const vao = gl.createVertexArray();
      gl.bindVertexArray(vao);
      for (const [location, size, stride, offset, divisor, buffer] of layout) {
        gl.bindBuffer(gl.ARRAY_BUFFER, buffer);
        gl.enableVertexAttribArray(location);
        gl.vertexAttribPointer(location, size, gl.FLOAT, false, stride * 4, offset * 4);
        gl.vertexAttribDivisor(location, divisor);
      }
      gl.bindVertexArray(null);
      return vao;
    }
    function bufferOf(data, usage) {
      const buffer = gl.createBuffer();
      gl.bindBuffer(gl.ARRAY_BUFFER, buffer);
      if (data) gl.bufferData(gl.ARRAY_BUFFER, data, usage || gl.STATIC_DRAW);
      return buffer;
    }
    function flatMesh(data, usage) {
      const buffer = bufferOf(data, usage);
      const vao = vertexArray([[0, 3, FLOATS, 0, 0, buffer], [1, 4, FLOATS, 3, 0, buffer], [2, 1, FLOATS, 7, 0, buffer]]);
      return { vao, buffer, count: data ? data.length / FLOATS : 0 };
    }
    function solidMesh(data) {
      const buffer = bufferOf(new Float32Array(data));
      return { vao: vertexArray([[0, 3, 6, 0, 0, buffer], [1, 3, 6, 3, 0, buffer]]), buffer, count: data.length / 6 };
    }
    function markMesh(shape) {
      const mesh = bufferOf(shape), buffer = bufferOf(null);
      return { buffer, vertices: shape.length / 6, vao: vertexArray([[0, 3, 6, 0, 0, mesh], [1, 3, 6, 3, 0, mesh],
        [2, 4, INSTANCE, 0, 1, buffer], [3, 4, INSTANCE, 4, 1, buffer]]) };
    }
    function drop(mesh) {
      if (!mesh) return;
      gl.deleteVertexArray(mesh.vao);
      gl.deleteBuffer(mesh.buffer);
    }

    function init() {
      programs = {
        flat: compile(gl, FLAT, ["uVP", "uAlpha", "uDash"]),
        solid: compile(gl, SOLID, ["uVP", "uColor", "uLight"]),
        marks: compile(gl, MARKS, ["uVP", "uPixel", "uLight"])
      };
      marks = { sphere: markMesh(unitDrone()), cube: markMesh(unitCube()) };
      dynamic = flatMesh(null);
      cache = null;
    }
    init();
    canvas.addEventListener("webglcontextlost", ev => { ev.preventDefault(); lost = true; });
    canvas.addEventListener("webglcontextrestored", () => { lost = false; init(); hooks.onChange(); });

    /* ---- What does not change while a run plays ---- */

    function buildStatic(scene) {
      const base = scene.layers[0].run, world = base.scenario.world, theme = scene.theme;
      const ceiling = world.ceiling > 0 ? world.ceiling : 50;
      const W = world.width, H = world.height;
      const color = name => rgb(theme[name]);
      const grid = soup(), edges = soup(), wind = soup(), windFaces = soup(), jam = soup(), jamFaces = soup(), pzone = soup(), pzoneFaces = soup(), sensors = soup();
      const station = soup(), coverage = soup(), see = soup(), other = soup(), solid = [], labels = [];

      const target = 6, step0 = Math.max(W, H) / target;
      const power = Math.pow(10, Math.floor(Math.log10(step0)));
      const step = [1, 2, 5, 10].map(m => m * power).find(s => s >= step0 - 1e-9);
      const digits = Math.max(0, -Math.floor(Math.log10(step)));
      for (const [size, axis] of [[W, 0], [H, 1]]) {
        for (let k = 0; k * step <= size + 1e-9; k++) {
          const v = k * step, a = [0, 0, 0], b = [0, 0, 0];
          a[axis] = b[axis] = v;
          b[1 - axis] = axis ? W : H;
          grid.line(a, b, color("--line-strong"), 0.4);
          if (axis && !k) continue;             // one "0" is enough
          const at = axis ? [-0.04 * W, v, 0] : [v, -0.05 * H, 0];
          labels.push({ at, text: v.toFixed(digits) + (v ? "" : " m"), color: "--muted" });
        }
      }
      const corners = [[0, 0], [W, 0], [W, H], [0, H]];
      corners.forEach(([x, y], i) => {
        const [u, v] = corners[(i + 1) % 4];
        grid.line([x, y, 0], [u, v, 0], color("--line-strong"), 1);
        grid.line([x, y, ceiling], [u, v, ceiling], color("--line-strong"), 0.45);
        grid.line([x, y, 0], [x, y, ceiling], color("--line-strong"), 0.25);
      });
      labels.push({ at: [0, H, ceiling], text: "Ceiling " + ceiling + " m", color: "--muted" });

      const outline = (out, points, z0, z1, c, alpha, dash) => points.forEach((a, i) => {
        const b = points[(i + 1) % points.length];
        for (const [p, q] of [[[a[0], a[1], z0], [b[0], b[1], z0]], [[a[0], a[1], z1], [b[0], b[1], z1]],
          [[a[0], a[1], z0], [a[0], a[1], z1]]]) {
          if (dash) out.dashed(p, q, c, alpha, dash); else out.line(p, q, c, alpha);
        }
      });

      // Highest thing worth framing: drones, waypoints and obstacles with a top.
      let top = 0;
      for (const { run: r } of scene.layers) {
        for (let k = 0; k < r.z.length; k++) if (r.z[k] > top) top = r.z[k];
        for (const w of r.waypoints) if (w.z > top) top = w.z;
      }

      const shapes = r => [].concat(r.scenario.obstacles || []).map(o => {
        const points = footprint(o);
        return points && { points, ...heights(ceiling, o) };
      }).filter(Boolean);
      const first = shapes(base);
      const fill = mix(color("--raise"), color("--line-strong"), 0.45);
      const edge = mix(color("--line-strong"), color("--text"), 0.3);
      for (const { points, z0, z1 } of first) {
        if (z1 < ceiling) top = Math.max(top, z1);
        prism(points, z0, z1, (p, n) => {
          solid.push(...p, ...n);
          const shade = 0.6 + 0.4 * Math.max(dot(n, LIGHT), 0);
          see.add(p[0], p[1], p[2], fill.map(v => v * shade), 1);
        });
        outline(edges, points, z0, z1, edge, 1);
      }
      // A second run on this map: show where its obstacles differ.
      const same = new Set(first.map(o => JSON.stringify(o)));
      for (const layer of scene.layers.slice(1)) {
        for (const o of shapes(layer.run)) {
          if (!same.has(JSON.stringify(o))) outline(other, o.points, o.z0, o.z1, color("--s2"), 1, step / 8);
        }
      }

      // An imported world: its visual meshes, or, with none, its occupied cells; the
      // collision cells too, to look at.
      let worldSolid = [];
      const worldSee = soup(), voxelSee = soup(), worldEdges = soup();
      let worldTriangles = 0, voxelFacesCount = 0;
      const worldFill = mix(color("--raise"), color("--line-strong"), 0.3);
      const worldGlass = mix(worldFill, color("--text"), 0.35);
      if (base.worldFile) {
        const voxels = decodeVoxels(base.worldFile), triangles = [];
        const meshed = meshFaces(base.worldFile, triangles);
        const faces = [];
        if (voxels) voxelFacesCount = voxelFaces(voxels, faces);
        const surface = meshed ? triangles : faces;
        worldTriangles = meshed || voxelFacesCount * 2;
        worldSolid = surface;
        for (let k = 0; k < surface.length; k += 6) {
          const shade = 0.6 + 0.4 * Math.max(surface[k + 3] * LIGHT[0] + surface[k + 4] * LIGHT[1] + surface[k + 5] * LIGHT[2], 0);
          worldSee.add(surface[k], surface[k + 1], surface[k + 2], worldGlass.map(v => v * shade), 1);
        }
        if (meshed && voxels) {
          const c = color("--s2");
          for (let k = 0; k < faces.length; k += 6) voxelSee.add(faces[k], faces[k + 1], faces[k + 2], c, 1);
        }
        const lines = meshEdges(base.worldFile), edgeColor = mix(color("--line-strong"), color("--text"), 0.3);
        for (let k = 0; k < lines.length; k += 6) worldEdges.line(lines.slice(k, k + 3), lines.slice(k + 3, k + 6), edgeColor, 1);
        for (let k = 2; k < surface.length; k += 6) if (surface[k] < ceiling) top = Math.max(top, surface[k]);
      }

      const zones = (list, out, faces, c, dash, text) => {
        for (const { points, zone } of list) {
          const { z0, z1 } = heights(ceiling, zone, zone.shape);
          prism(points, z0, z1, p => faces.add(p[0], p[1], p[2], c, 1));
          outline(out, points, z0, z1, c, 0.65, dash);
          const centre = [0, 1].map(k => points.reduce((sum, p) => sum + p[k], 0) / points.length);
          labels.push({ at: [centre[0], centre[1], z1], text: text(zone), color: "--muted", layer: out });
          if (!zone.wind) continue;
          const v = [zone.wind[0], zone.wind[1], zone.wind[2] || 0], speed = Math.hypot(...v);
          if (!speed) continue;
          const unit = v.map(a => a / speed), length = step / 2;
          const mid = [centre[0], centre[1], (z0 + z1) / 2];
          const end = k => mid.map((a, j) => a + unit[j] * length * k);
          const tip = end(0.5);
          out.line(end(-0.5), tip, c, 1);
          const flat = Math.hypot(unit[0], unit[1]);
          const side = flat > 1e-6 ? [-unit[1] / flat, unit[0] / flat, 0] : [1, 0, 0];
          for (const s of [-1, 1]) out.line(tip, tip.map((a, j) => a - (unit[j] - s * 0.5 * side[j]) * length * 0.3), c, 1);
        }
      };
      zones(base.windZones, wind, windFaces, color("--accent"), 0,
        z => "Wind " + Math.hypot(z.wind[0], z.wind[1], z.wind[2] || 0).toFixed(1) + " m/s");
      zones(base.jamZones, jam, jamFaces, color("--crash"), step / 10,
        z => "Jamming" + (finite(z.loss) ? " " + Math.round(z.loss * 100) + "% loss" : ""));
      zones(base.protectedZones || [], pzone, pzoneFaces, color("--goal"), 0, z => "Zone " + z.id);

      const inside = p => p[0] >= 0 && p[0] <= W && p[1] >= 0 && p[1] <= H;
      let antenna = null;
      if (base.ground) {
        const g = base.ground, spec = base.scenario.ground || {};
        antenna = [g.x, g.y, finite(spec.z) ? spec.z : 0];
        station.line([g.x, g.y, 0], antenna, color("--accent"), 1);
        station.ring([g.x, g.y, 0], g.range, color("--accent"), 0.8, 0, 1, 180, true, inside);
      }
      if (base.coverage) {
        const a = base.coverage;
        const c = [[a.x, a.y, 0], [a.x + a.w, a.y, 0], [a.x + a.w, a.y + a.h, 0], [a.x, a.y + a.h, 0]];
        c.forEach((p, i) => coverage.dashed(p, c[(i + 1) % 4], color("--muted"), 1, step / 6));
      }

      // Ground sensors (P4b): a post, its range ring, and a field-of-view wedge.
      for (const s of (base.sensors || [])) {
        const z = finite(s.z) ? s.z : 0, r = s.range > 0 ? s.range : 50;
        const c = color("--accent");
        sensors.line([s.x, s.y, 0], [s.x, s.y, z], c, 1);
        const azHalf = s.fov && finite(s.fov.az) ? s.fov.az : Math.PI;
        if (azHalf >= Math.PI - 1e-3) {
          sensors.ring([s.x, s.y, z], r, c, 0.5, 0, 1, 120, true, inside);
        } else {
          const b = finite(s.bearing) ? s.bearing : 0, N = 32;
          let prev = null;
          for (let i = 0; i <= N; i++) {
            const a = b - azHalf + 2 * azHalf * i / N;
            const p = [s.x + r * Math.cos(a), s.y + r * Math.sin(a), z];
            if (prev) sensors.line(prev, p, c, 0.8); else sensors.line([s.x, s.y, z], p, c, 0.8);
            prev = p;
          }
          sensors.line(prev, [s.x, s.y, z], c, 0.8);
        }
        labels.push({ at: [s.x, s.y, z + 1], text: String(s.id != null ? s.id : (s.type || "sensor")),
          color: "--muted", layer: sensors });
      }

      const mesh = s => flatMesh(s.data);
      const box = Math.min(ceiling, Math.max(top, 3));
      return {
        world: { width: W, height: H, top: box, centre: [W / 2, H / 2, box / 4] },
        step, labels, antenna, wind, jam, pzone, prisms: first.length, worldTriangles, voxelFaces: voxelFacesCount,
        worldFill,
        zoneCount: base.windZones.length + base.jamZones.length,
        fill,
        meshes: {
          grid: mesh(grid), edges: mesh(edges), other: mesh(other), see: mesh(see), wind: mesh(wind),
          windFaces: mesh(windFaces), jam: mesh(jam), jamFaces: mesh(jamFaces),
          pzone: mesh(pzone), pzoneFaces: mesh(pzoneFaces), sensors: mesh(sensors), station: mesh(station),
          coverage: mesh(coverage), solid: solidMesh(solid), world: solidMesh(worldSolid),
          worldSee: mesh(worldSee), voxels: mesh(voxelSee), worldEdges: mesh(worldEdges)
        },
        trails: scene.layers.map(layer => {
          const t = trail(layer.run, layer.run.ids.map((id, i) => i), i => rgb(layer.trailColors[i]));
          return { mesh: mesh(t.out), ends: t.ends };
        }),
        selected: []             // per layer: the selected drone's path
      };
    }

    function dropStatic() {
      if (!cache) return;
      for (const mesh of Object.values(cache.built.meshes)) drop(mesh);
      for (const t of [...cache.built.trails, ...cache.built.selected]) if (t) drop(t.mesh);
      cache = null;
    }

    function staticFor(scene) {
      const key = JSON.stringify([scene.theme, scene.layers.map(l => [runNumber(l.run), l.dashed,
        l.trailColors[0], l.trailColors[1]])]);
      if (cache && cache.key === key) return cache.built;
      dropStatic();
      cache = { key, built: buildStatic(scene) };
      return cache.built;
    }

    function selectedTrail(built, scene, k) {
      const layer = scene.layers[k];
      let t = built.selected[k];
      if (t && t.index === layer.selected) return t;
      if (t) drop(t.mesh);
      const c = rgb(scene.theme["--text"]);
      const path = trail(layer.run, [layer.selected], () => c);
      return built.selected[k] = { index: layer.selected, mesh: flatMesh(path.out.data), ends: path.ends };
    }

    /* ---- One picture ---- */

    function render(scene) {
      if (lost) return;
      const w = canvas.clientWidth, h = canvas.clientHeight, dpr = window.devicePixelRatio || 1;
      if (!w || !h) return;
      for (const c of [canvas, overlay]) {
        const pw = Math.round(w * dpr), ph = Math.round(h * dpr);
        if (c.width !== pw || c.height !== ph) { c.width = pw; c.height = ph; }
      }
      const built = staticFor(scene), theme = scene.theme, show = scene.show;
      const color = name => rgb(theme[name]);

      if (scene.follow && scene.selectedId !== null) {
        for (const { run: r, frame, selected } of scene.layers) {
          const slot = frame * r.ids.length + selected;
          if (selected < 0 || r.status[slot] === 255) continue;
          camera.target = [r.data[slot * 5], r.data[slot * 5 + 1], r.z[slot]];
          break;
        }
      }
      const world = built.world;
      const target = camera.target || world.centre;
      const distance = fitDistance(world, w / h) / camera.zoom;
      const b = basis(camera.yaw, camera.pitch);
      const eye = target.map((v, k) => v + b.back[k] * distance);
      const reach = Math.hypot(world.width, world.height, world.top);
      const near = Math.max(0.05, distance * 0.01);
      const vp = viewProjection(eye, b, w / h, near, distance + reach * 6 + 100);
      const pixel = 2 * Math.tan(FOV / 2) / h;      // metres per px at depth 1

      // World point -> [x, y on screen in px, depth], or null if behind the camera.
      const project = p => {
        const d = vp[3] * p[0] + vp[7] * p[1] + vp[11] * p[2] + vp[15];
        if (d < near) return null;
        const x = (vp[0] * p[0] + vp[4] * p[1] + vp[8] * p[2] + vp[12]) / d;
        const y = (vp[1] * p[0] + vp[5] * p[1] + vp[9] * p[2] + vp[13]) / d;
        return [(x + 1) / 2 * w, (1 - y) / 2 * h, d];
      };
      shown = { w, h, distance, b, project, drones: [] };

      /* Drones, and the lines that move with them. */
      const spheres = [], cubes = [], lines = soup(), over = [];
      let crosses = 0;
      for (let k = scene.layers.length - 1; k >= 0; k--) {
        const layer = scene.layers[k], r = layer.run, n = r.ids.length;
        const placeOf = i => {
          const slot = layer.frame * n + i;
          return [r.data[slot * 5], r.data[slot * 5 + 1], r.z[slot]];
        };
        layer.drones.forEach((drone, i) => {
          if (!drone) return;
          const slot = layer.frame * n + i, p = placeOf(i), c = rgb(drone.color);
          const at = project(p);
          const px = at ? Math.max(MARK_PX, r.radius[i] / (pixel * at[2])) : MARK_PX;
          const size = at ? px * pixel * at[2] : r.radius[i];
          const selected = i === layer.selected, crossed = drone.shape === "cross";
          if (crossed) crosses++;
          else (drone.shape === "square" ? cubes : spheres).push(p[0], p[1], p[2], r.radius[i], c[0], c[1], c[2],
            layer.dashed ? 1 : 0);
          // The line down to the ground shows the height.
          if (p[2] > 0) {
            lines.line(p, [p[0], p[1], 0], c, selected ? 0.9 : 0.5);
            lines.line([p[0] - size, p[1], 0], [p[0] + size, p[1], 0], c, 0.7);
            lines.line([p[0], p[1] - size, 0], [p[0], p[1] + size, 0], c, 0.7);
          }
          if (r.status[slot] === 0 && !crossed) {
            const heading = r.data[slot * 5 + 4];
            const reachOut = size * (r.turn[i] ? 4 : 2.4);
            lines.line(p, [p[0] + Math.cos(heading) * reachOut, p[1] + Math.sin(heading) * reachOut, p[2]],
              layer.dashed ? c : color("--text"), 1);
          }
          if (at) {
            shown.drones.push({ id: r.ids[i], x: at[0], y: at[1], r: px, depth: at[2] });
            over.push({ drone, at, px, selected, layer, i, slot });
          }
          if (drone.observed) drone.seen = project(drone.observed);
        });

        // Sensor and radio ranges.
        const accent = color("--accent");
        if (show.neighbourRange && scene.selectedId === null) {
          for (let i = 0; i < n; i++) {
            if (!r.neighbourRange[i] || r.status[layer.frame * n + i] !== 0) continue;
            lines.ring(placeOf(i), r.neighbourRange[i], accent, n > 100 ? 0.15 : 0.35, 0, 1, 48, true);
          }
        }
        const s = layer.selected;
        if (s >= 0 && r.status[layer.frame * n + s] === 0) {
          const p = placeOf(s);
          for (const [range, parts, name] of [[show.neighbourRange && r.neighbourRange[s], 96, "Sensor "],
            [show.radioRange && r.radioRange[s], 48, "Radio "]]) {
            if (!range) continue;
            for (const [u, v] of [[0, 1], [0, 2], [1, 2]]) lines.ring(p, range, accent, u || v > 1 ? 0.4 : 0.9, u, v, parts, true);
            const label = project([p[0], p[1], p[2] + range]);
            if (label) over.push({ text: name + range + " m", at: label, color: theme["--accent"] });
          }
          for (const beam of layer.beams) {
            const flat = Math.cos(beam.elevation) * beam.length;
            const end = [p[0] + Math.cos(beam.angle) * flat, p[1] + Math.sin(beam.angle) * flat,
              p[2] + Math.sin(beam.elevation) * beam.length];
            if (beam.dead) lines.dashed(p, end, accent, 0.35, built.step / 20);
            else lines.line(p, end, accent, 0.7);
            const hit = beam.hit && project(end);
            if (hit) over.push({ dot: hit, color: theme["--accent"] });
          }
        }
      }

      if (show.waypoints) {
        for (const goal of scene.layers[0].waypoints) {
          const c = rgb(goal.color), z = finite(goal.z) ? goal.z : 0, p = [goal.x, goal.y, z];
          lines.ring(p, goal.radius, c, 1, 0, 1, 40, !goal.reached);
          // With a height: a ball to reach. Without: any height will do.
          if (finite(goal.z)) {
            for (const u of [0, 1]) lines.ring(p, goal.radius, c, 0.5, u, 2, 40, !goal.reached);
            lines.dashed(p, [goal.x, goal.y, 0], c, 0.6, built.step / 20);
          } else {
            lines.dashed(p, [goal.x, goal.y, Math.min(world.top, 3)], c, 0.6, built.step / 20);
          }
          const at = project(p);
          if (at) over.push({ goal, at, px: goal.radius / (pixel * at[2]) });
        }
      }

      /* WebGL, solid things first. */
      gl.viewport(0, 0, canvas.width, canvas.height);
      const bg = color("--bg");
      gl.clearColor(bg[0], bg[1], bg[2], 1);
      gl.depthMask(true);
      gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
      gl.enable(gl.DEPTH_TEST);
      gl.depthFunc(gl.LEQUAL);
      gl.enable(gl.BLEND);
      gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);
      const meshes = built.meshes;

      if (show.obstacles && !show.seeThrough && meshes.solid.count) {
        const { program, at } = programs.solid;
        gl.useProgram(program);
        gl.uniformMatrix4fv(at.uVP, false, vp);
        gl.uniform3fv(at.uColor, built.fill);
        gl.uniform3fv(at.uLight, LIGHT);
        gl.enable(gl.POLYGON_OFFSET_FILL);
        gl.polygonOffset(1, 1);                      // so the edges stay on top
        gl.bindVertexArray(meshes.solid.vao);
        gl.drawArrays(gl.TRIANGLES, 0, meshes.solid.count);
        gl.disable(gl.POLYGON_OFFSET_FILL);
      }

      if (show.world && !show.worldSee && meshes.world.count) {
        const { program, at } = programs.solid;
        gl.useProgram(program);
        gl.uniformMatrix4fv(at.uVP, false, vp);
        gl.uniform3fv(at.uColor, built.worldFill);
        gl.uniform3fv(at.uLight, LIGHT);
        gl.enable(gl.POLYGON_OFFSET_FILL);
        gl.polygonOffset(1, 1);
        gl.bindVertexArray(meshes.world.vao);
        gl.drawArrays(gl.TRIANGLES, 0, meshes.world.count);
        gl.disable(gl.POLYGON_OFFSET_FILL);
      }

      {
        const { program, at } = programs.marks;
        gl.useProgram(program);
        gl.uniformMatrix4fv(at.uVP, false, vp);
        gl.uniform1f(at.uPixel, MARK_PX * pixel);
        gl.uniform3fv(at.uLight, LIGHT);
        for (const [mesh, list] of [[marks.sphere, spheres], [marks.cube, cubes]]) {
          if (!list.length) continue;
          gl.bindBuffer(gl.ARRAY_BUFFER, mesh.buffer);
          gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(list), gl.STREAM_DRAW);
          gl.bindVertexArray(mesh.vao);
          gl.drawArraysInstanced(gl.TRIANGLES, 0, mesh.vertices, list.length / INSTANCE);
        }
      }

      const flat = programs.flat;
      gl.useProgram(flat.program);
      gl.uniformMatrix4fv(flat.at.uVP, false, vp);
      const draw = (mesh, mode, count, alpha, dash) => {
        if (!count) return;
        gl.uniform1f(flat.at.uAlpha, alpha === undefined ? 1 : alpha);
        gl.uniform1f(flat.at.uDash, dash || 0);
        gl.bindVertexArray(mesh.vao);
        gl.drawArrays(mode, 0, count);
      };
      const wires = mesh => draw(mesh, gl.LINES, mesh.count);
      wires(meshes.grid);
      if (show.obstacles) { wires(meshes.edges); wires(meshes.other); }
      if (show.world) wires(meshes.worldEdges);
      if (show.wind) wires(meshes.wind);
      if (show.jamming) wires(meshes.jam);
      if (show.zones) wires(meshes.pzone);
      if (show.sensors) wires(meshes.sensors);
      if (show.ground) wires(meshes.station);
      if (show.coverage) wires(meshes.coverage);

      gl.bindBuffer(gl.ARRAY_BUFFER, dynamic.buffer);
      gl.bufferData(gl.ARRAY_BUFFER, lines.data, gl.STREAM_DRAW);
      draw(dynamic, gl.LINES, lines.count);

      let trailVertices = 0;
      if (show.trails) {
        scene.layers.forEach((layer, k) => {
          const t = built.trails[k], dash = layer.dashed ? built.step / 5 : 0;
          const count = t.ends[layer.frame];
          trailVertices += count;
          draw(t.mesh, gl.LINES, t.mesh.count, show.eachColor ? 0.25 : 0.35, dash);
          draw(t.mesh, gl.LINES, count, 1, dash);
        });
        scene.layers.forEach((layer, k) => {
          if (layer.selected < 0) return;
          const t = selectedTrail(built, scene, k), dash = layer.dashed ? built.step / 5 : 0;
          gl.disable(gl.DEPTH_TEST);                 // never lost behind the others
          draw(t.mesh, gl.LINES, t.mesh.count, 0.25, dash);
          gl.enable(gl.DEPTH_TEST);
          draw(t.mesh, gl.LINES, t.ends[layer.frame], 1, dash);
        });
      }

      /* See-through volumes last, without hiding each other. */
      gl.depthMask(false);
      if (show.obstacles && show.seeThrough) draw(meshes.see, gl.TRIANGLES, meshes.see.count, 0.16);
      if (show.world && show.worldSee) draw(meshes.worldSee, gl.TRIANGLES, meshes.worldSee.count, 0.22);
      if (show.worldVoxels) draw(meshes.voxels, gl.TRIANGLES, meshes.voxels.count, 0.22);
      if (show.wind) draw(meshes.windFaces, gl.TRIANGLES, meshes.windFaces.count, 0.06);
      if (show.jamming) draw(meshes.jamFaces, gl.TRIANGLES, meshes.jamFaces.count, 0.06);
      if (show.zones) draw(meshes.pzoneFaces, gl.TRIANGLES, meshes.pzoneFaces.count, 0.1);
      gl.depthMask(true);
      gl.bindVertexArray(null);

      drawOverlay(scene, built, over, dpr);
      shown.stats = {
        spheres: spheres.length / INSTANCE, cubes: cubes.length / INSTANCE, crosses,
        prisms: built.prisms, zones: built.zoneCount, trailVertices,
        worldTriangles: built.worldTriangles, voxelFaces: built.voxelFaces
      };
    }

    /* ---- The 2D canvas on top ---- */

    function drawOverlay(scene, built, over, dpr) {
      const theme = scene.theme, show = scene.show, { w, project, b } = shown;
      pen.setTransform(dpr, 0, 0, dpr, 0, 0);
      pen.clearRect(0, 0, w, shown.h);
      pen.font = scene.font;
      const text = (s, x, y, color, align, base) => {
        pen.fillStyle = color;
        pen.textAlign = align || "center";
        pen.textBaseline = base || "middle";
        pen.fillText(s, x, y);
      };
      const ring = (x, y, r, color, width) => {
        pen.beginPath();
        pen.arc(x, y, r, 0, 2 * Math.PI);
        pen.strokeStyle = color;
        pen.lineWidth = width;
        pen.stroke();
      };
      const cross = (x, y, c) => {
        pen.moveTo(x - c, y - c);
        pen.lineTo(x + c, y + c);
        pen.moveTo(x - c, y + c);
        pen.lineTo(x + c, y - c);
      };

      for (const label of built.labels) {
        if ((label.layer === built.wind && !show.wind) || (label.layer === built.jam && !show.jamming) || (label.layer === built.pzone && !show.zones)) continue;
        const at = project(label.at);
        if (at) text(label.text, at[0], at[1] - (label.layer ? 8 : 0), theme[label.color]);
      }
      if (show.ground && built.antenna) {
        const at = project(built.antenna);
        if (at) {
          const [x, y] = at;
          pen.strokeStyle = theme["--accent"];
          pen.lineWidth = 2;
          pen.beginPath();
          pen.moveTo(x - 6, y + 8);
          pen.lineTo(x, y - 6);
          pen.lineTo(x + 6, y + 8);
          pen.closePath();
          pen.stroke();
          for (const r of [5, 9]) {
            for (const mid of [0, Math.PI]) {
              pen.beginPath();
              pen.arc(x, y - 6, r, mid - 0.8, mid + 0.8);
              pen.stroke();
            }
          }
        }
      }

      if (show.collisions) {
        pen.strokeStyle = theme["--crash"];
        pen.lineWidth = 2;
        pen.beginPath();
        for (const layer of scene.layers) {
          for (const hit of layer.run.hits) {
            if (hit.t > layer.time) break;
            const at = project([hit.x, hit.y, hit.z]);
            if (at) cross(at[0], at[1], 4);
          }
        }
        pen.stroke();
      }

      for (const item of over) {
        if (item.dot) {
          pen.fillStyle = item.color;
          pen.beginPath();
          pen.arc(item.dot[0], item.dot[1], 2.5, 0, 2 * Math.PI);
          pen.fill();
        } else if (item.text) {
          text(item.text, item.at[0], item.at[1] - 8, item.color);
        } else if (item.goal) {
          const [x, y] = item.at;
          if (item.px >= 8) text(String(item.goal.order + 1), x, y, theme["--text"]);
          if (!item.goal.reached) continue;
          const top = y - Math.max(4, item.px) - 4;
          pen.strokeStyle = theme["--goal"];
          pen.lineWidth = 2.5;
          pen.beginPath();
          pen.moveTo(x - 5, top - 4);
          pen.lineTo(x - 1, top);
          pen.lineTo(x + 6, top - 8);
          pen.stroke();
        }
      }

      // Drones last: their marks are never covered by labels of other things.
      for (const { drone, at, px, selected, layer, i, slot } of over.filter(item => item.drone)) {
        const [x, y] = at, r = layer.run;
        pen.setLineDash(layer.dashed ? [3, 2] : []);
        if (drone.shape === "cross") {
          pen.strokeStyle = drone.color;
          pen.lineWidth = 2.5;
          pen.beginPath();
          cross(x, y, Math.max(4, px * 0.8));
          pen.stroke();
        }
        if (drone.fault) ring(x, y, px + 3, theme["--fault"], 1.5);
        pen.setLineDash([]);
        if (r.showBattery && r.status[slot] !== 1 && !layer.dashed && Number.isFinite(r.battery[slot])) {
          const level = Math.max(0, Math.min(1, r.battery[slot])), wide = Math.max(14, px * 2);
          pen.fillStyle = theme["--bg"];
          pen.fillRect(x - wide / 2 - 1, y + px + 2, wide + 2, 5);
          pen.strokeStyle = theme["--line-strong"];
          pen.lineWidth = 1;
          pen.strokeRect(x - wide / 2 - 1, y + px + 2, wide + 2, 5);
          pen.fillStyle = theme[level > 0.5 ? "--muted" : level > 0.2 ? "--fault" : "--crash"];
          pen.fillRect(x - wide / 2, y + px + 3, wide * level, 3);
        }
        if (drone.seen) ring(drone.seen[0], drone.seen[1], 3, drone.own, 1.5);
        if (selected && r.ids.length > 1) ring(x, y, px + 7, theme["--text"], 1.5);
      }

      // Labels after all marks, the selected drone first, so they stay readable.
      const labels = scene.labeller(pen), drones = over.filter(item => item.drone);
      for (const { at, px } of drones) labels.mark(at[0], at[1], px);
      drones.sort((a, b) => b.selected - a.selected);
      for (const { at, px, selected, layer, i, slot } of drones) {
        if (!selected && !(show.ids && !layer.dashed)) continue;
        const r = layer.run;
        labels.draw(selected ? r.ids[i] + "  \u00b7  " + r.z[slot].toFixed(1) + " m" : String(r.ids[i]),
          at[0], at[1], px, theme["--text"], theme["--bg"], selected);
      }

      // Steady wind in the top right corner, turned with the camera.
      const blow = scene.layers[0].run.scenario.wind;
      const v = scene.layers[0].run.wind;
      if (show.wind && v) {
        const world = [v[0], v[1], (blow.steady && blow.steady[2]) || 0];
        const sx = dot(world, b.right), sy = -dot(world, b.up), length = Math.hypot(sx, sy);
        const x = w - 48, y = 72;
        pen.globalAlpha = 0.85;
        pen.fillStyle = theme["--bg"];
        pen.fillRect(x - 40, y - 32, 80, 68);
        pen.globalAlpha = 1;
        if (length > 1e-6) {
          const dx = sx / length * 18, dy = sy / length * 18, a = Math.atan2(dy, dx);
          pen.strokeStyle = theme["--accent"];
          pen.lineWidth = 2;
          pen.beginPath();
          pen.moveTo(x - dx, y - 6 - dy);
          pen.lineTo(x + dx, y - 6 + dy);
          for (const side of [-0.5, 0.5]) {
            pen.moveTo(x + dx, y - 6 + dy);
            pen.lineTo(x + dx - 8 * Math.cos(a + side), y - 6 + dy - 8 * Math.sin(a + side));
          }
          pen.stroke();
        }
        text("Wind " + Math.hypot(...world).toFixed(1) + " m/s", x, y + 19, theme["--text"], "center", "top");
      }
    }

    /* ---- Mouse: drag turns, wheel zooms, right or shift drag pans ---- */

    // The drone under (x, y): the nearest to the eye of those it is on, else the
    // closest within reach.
    function pick(x, y) {
      if (!shown) return null;
      let best = null, bestRank = Infinity;
      for (const d of shown.drones) {
        const gap = Math.hypot(d.x - x, d.y - y);
        if (gap > Math.max(12, d.r + 4)) continue;
        const rank = gap <= d.r + 1 ? d.depth - 1e9 : gap;
        if (rank < bestRank) { best = d.id; bestRank = rank; }
      }
      return best;
    }

    let drag = null;
    const point = ev => {
      const box = canvas.getBoundingClientRect();
      return [ev.clientX - box.left, ev.clientY - box.top];
    };
    canvas.addEventListener("contextmenu", ev => ev.preventDefault());
    canvas.addEventListener("wheel", ev => {
      ev.preventDefault();
      const unit = ev.deltaMode === 1 ? 33 : ev.deltaMode === 2 ? 400 : 1;
      camera.zoom = Math.max(0.2, Math.min(100, camera.zoom * Math.exp(-ev.deltaY * unit * 0.0015)));
      hooks.onChange();
    }, { passive: false });
    canvas.addEventListener("pointerdown", ev => {
      if (ev.button > 2 || !shown) return;
      ev.preventDefault();
      drag = { x: ev.clientX, y: ev.clientY, button: ev.button, pan: ev.button !== 0 || ev.shiftKey, moved: false };
      try { canvas.setPointerCapture(ev.pointerId); } catch (e) { /* a made-up event */ }
    });
    canvas.addEventListener("pointermove", ev => {
      if (!drag || !shown) return;
      const dx = ev.clientX - drag.x, dy = ev.clientY - drag.y;
      if (!drag.moved && Math.hypot(dx, dy) <= 4) return;
      if (!drag.moved) {
        drag.moved = true;
        canvas.classList.add("panning");
        if (drag.pan) hooks.onPan();
      }
      if (drag.pan) {
        const scale = 2 * shown.distance * Math.tan(FOV / 2) / shown.h;
        const { right, up } = basis(camera.yaw, camera.pitch);
        const from = camera.target || cache.built.world.centre;
        camera.target = from.map((v, k) => v - right[k] * dx * scale + up[k] * dy * scale);
      } else {
        camera.yaw -= dx * 0.008;
        camera.pitch = Math.max(0.03, Math.min(1.55, camera.pitch + dy * 0.006));
      }
      drag.x = ev.clientX;
      drag.y = ev.clientY;
      hooks.onChange();
    });
    const end = () => {
      drag = null;
      canvas.classList.remove("panning");
    };
    canvas.addEventListener("pointerup", ev => {
      if (drag && !drag.moved && drag.button === 0) hooks.onPick(pick(...point(ev)));
      end();
    });
    canvas.addEventListener("pointercancel", end);
    canvas.addEventListener("dblclick", () => hooks.onReset());

    return {
      render, pick,
      // For tests: what the last picture held, and whether it really reached the
      // canvas. Call right after render().
      stats() {
        const pixels = new Uint8Array(canvas.width * canvas.height * 4);
        gl.readPixels(0, 0, canvas.width, canvas.height, gl.RGBA, gl.UNSIGNED_BYTE, pixels);
        let painted = 0;
        for (let k = 4; k < pixels.length; k += 4) {
          if (pixels[k] !== pixels[0] || pixels[k + 1] !== pixels[1] || pixels[k + 2] !== pixels[2]) painted++;
        }
        return { ...(shown && shown.stats), painted: painted > 100, glError: gl.getError() };
      },
      // Where drone "id" was drawn: [x, y] in px of the canvas, or null.
      screenOf(id) {
        const d = shown && shown.drones.find(d => d.id === id);
        return d ? [d.x, d.y] : null;
      }
    };
  }

  return { available, create, reset, camera, decodeVoxels, voxelFootprint };
})();
