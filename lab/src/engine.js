// A small wrapper around the engine's C API (core/include/aeroweave.h), grown out of
// v3/phase0/web/engine.js. Field and constant names are the C ones; build.py puts their
// offsets, as the compiler has them, into Lab.layout.
"use strict";
(Lab => {
  const { AW, LAYOUT } = Lab.layout;

  class EngineError extends Error {
    constructor(message, code) {
      super(message);
      this.name = "EngineError";
      this.code = code;  // an AW_ERR_* value, or undefined when aw_create failed
    }
  }

  async function loadEngine() {
      const engine = new Engine(await createAeroweave());
      if (engine.apiVersion !== AW.AW_API_VERSION) {
        throw new EngineError(`engine API ${engine.apiVersion}, layout ${AW.AW_API_VERSION}`);
      }
      return engine;
    }

  // Memory can grow, which replaces the buffer: make views fresh, never keep one.
  function dataView(module) {
    return new DataView(module.HEAPU8.buffer);
  }

  function readStruct(view, at, name) {
    const out = {};
    for (const [field, f] of Object.entries(LAYOUT[name].fields)) {
      if (f.kind === "i32") out[field] = view.getInt32(at + f.offset, true);
      else if (f.kind === "f64") out[field] = view.getFloat64(at + f.offset, true);
      else out[field] = readStruct(view, at + f.offset, f.kind);
    }
    return out;
  }

  // Fields an object leaves out are 0.
  function writeStruct(view, at, name, value) {
    for (const [field, f] of Object.entries(LAYOUT[name].fields)) {
      const v = value[field] ?? 0;
      if (f.kind === "i32") view.setInt32(at + f.offset, v, true);
      else if (f.kind === "f64") view.setFloat64(at + f.offset, v, true);
      else writeStruct(view, at + f.offset, f.kind, v || {});
    }
  }

  // The array of command structs as the engine reads it.
  function packCommands(commands, name = "aw_command3") {
    const size = LAYOUT[name].size;
    const bytes = new Uint8Array(size * commands.length);
    const view = new DataView(bytes.buffer);
    commands.forEach((c, i) => writeStruct(view, i * size, name, c));
    return bytes;
  }

  class Engine {
    constructor(module) {
      this.module = module;
      // The engine's own maths: the same bits on every machine, unlike Math.sin and friends.
      this.maths = Object.freeze({
        sin: x => module._lab_sin(x), cos: x => module._lab_cos(x),
        atan2: (y, x) => module._lab_atan2(y, x), hypot: (x, y) => module._lab_hypot(x, y),
        exp: x => module._lab_exp(x), log: x => module._lab_log(x), sqrt: Math.sqrt });
    }

    get apiVersion() { return this.module._aw_api_version(); }
    get version() { return this.module.UTF8ToString(this.module._aw_engine_version()); }
    get buildInfo() { return this.module.UTF8ToString(this.module._aw_build_info()); }

    alloc(size) {
      const ptr = this.module._malloc(size || 1);
      if (!ptr) throw new EngineError("out of memory", AW.AW_ERR_INTERNAL);
      return ptr;
    }

    free(ptr) { this.module._free(ptr); }

    // Copies bytes into engine memory. The caller frees it.
    upload(bytes) {
      const ptr = this.alloc(bytes.length);
      this.module.HEAPU8.set(bytes, ptr);
      return ptr;
    }

    // scenario: an object or JSON text. seed: a whole number (a BigInt for the
    // full 64 bits). Throws with the engine's own message.
    create(scenario, seed = 1, { cheat = false } = {}) {
      const m = this.module;
      const text = typeof scenario === "string" ? scenario : JSON.stringify(scenario);
      if (typeof seed === "number" && !Number.isSafeInteger(seed)) {
        throw new EngineError("seed must be a whole number or a BigInt", AW.AW_ERR_INVALID_ARG);
      }
      const big = BigInt(seed);
      if (big < 0n || big >= 1n << 64n) {
        throw new EngineError("seed must fit in 64 bits, unsigned", AW.AW_ERR_INVALID_ARG);
      }
      const size = m.lengthBytesUTF8(text) + 1;
      const ptr = this.alloc(size);
      try {
        m.stringToUTF8(text, ptr, size);
        const world = m._aw_create(ptr, big, cheat ? 1 : 0);
        if (!world) throw new EngineError(m.UTF8ToString(m._aw_last_error(0)));
        return new World(this, world);
      } finally {
        this.free(ptr);
      }
    }
  }

  class World {
    constructor(engine, handle) {
      this.engine = engine;
      this.handle = handle;
      this.scratch = 0;
      this.scratchSize = 0;
      // The number of drones: aw_truth says so when it has room for them.
      let room = 64;
      for (;;) {
        const n = engine.module._aw_truth(handle, this.buffer(room * LAYOUT.aw_state.size), room);
        if (n >= 0) { this.drones = n; break; }
        if (n !== AW.AW_ERR_BUFFER_TOO_SMALL) this.check(n);
        room *= 4;
      }
    }

    destroy() {
      if (!this.handle) return;
      this.engine.module._aw_destroy(this.handle);
      if (this.scratch) this.engine.free(this.scratch);
      this.handle = 0;
      this.scratch = 0;
    }

    // One buffer per world, reused for everything that goes in or out.
    buffer(size) {
      if (size > this.scratchSize) {
        if (this.scratch) this.engine.free(this.scratch);
        this.scratch = this.engine.alloc(size);
        this.scratchSize = size;
      }
      return this.scratch;
    }

    check(code) {
      if (!this.handle) throw new EngineError("the world is destroyed", AW.AW_ERR_INVALID_ARG);
      if (code >= 0) return code;
      const m = this.engine.module;
      throw new EngineError(m.UTF8ToString(m._aw_last_error(this.handle)), code);
    }

    get time() { return this.engine.module._aw_time(this.handle); }
    get done() { return this.check(this.engine.module._aw_done(this.handle)) === 1; }
    get model() { return this.check(this.engine.module._aw_model_version(this.handle)); }

    send_(fn, name, items) {
      const m = this.engine.module;
      const size = LAYOUT[name].size;
      const ptr = this.buffer(size * items.length);
      const view = dataView(m);
      items.forEach((c, i) => writeStruct(view, ptr + i * size, name, c));
      this.check(m[fn](this.handle, ptr, items.length));
    }

    // commands: [{drone_id, kind, a, b, c}]
    step3(commands = []) { this.send_("_aw_step3", "aw_command3", commands); }

    // Calls fn until the list fits. Returns [pointer, count].
    fill_(fn, name, room) {
      const m = this.engine.module;
      const size = LAYOUT[name].size;
      for (;;) {
        const ptr = this.buffer(room * size);
        const n = m[fn](this.handle, ptr, room);
        if (n === AW.AW_ERR_BUFFER_TOO_SMALL) { room *= 2; continue; }
        return [ptr, this.check(n)];
      }
    }

    list_(fn, name, room = this.drones || 1) {
      const [ptr, n] = this.fill_(fn, name, room);
      const view = dataView(this.engine.module);
      const size = LAYOUT[name].size;
      return Array.from({ length: n }, (_, i) => readStruct(view, ptr + i * size, name));
    }

    // The same structs as raw bytes, for comparing and hashing.
    bytes_(fn, name, room = this.drones || 1) {
      const [ptr, n] = this.fill_(fn, name, room);
      return this.engine.module.HEAPU8.slice(ptr, ptr + n * LAYOUT[name].size);
    }


    truth3() { return this.list_("_aw_truth3", "aw_state3"); }
    observations3() { return this.list_("_aw_observations3", "aw_obs3"); }
    neighbours3() { return this.list_("_aw_neighbours3", "aw_neighbour3", 4 * this.drones); }

    truth4() { return this.list_("_aw_truth4", "aw_state4"); }
    truth4Bytes() { return this.bytes_("_aw_truth4", "aw_state4"); }
    truth3Bytes() { return this.bytes_("_aw_truth3", "aw_state3"); }

    // The events since the last call.
    events() {
      const m = this.engine.module;
      const size = LAYOUT.aw_event.size;
      const out = [];
      for (;;) {
        const ptr = this.buffer(64 * size);
        const n = this.check(m._aw_events(this.handle, ptr, 64));
        const view = dataView(m);
        for (let i = 0; i < n; ++i) out.push(readStruct(view, ptr + i * size, "aw_event"));
        if (n < 64) return out;
      }
    }

    snapshot() {
      const m = this.engine.module;
      const size = this.check(m._aw_snapshot(this.handle, 0, 0));
      const ptr = this.buffer(size);
      this.check(m._aw_snapshot(this.handle, ptr, size));
      return m.HEAPU8.slice(ptr, ptr + size);
    }

    restore(bytes) {
      const ptr = this.buffer(bytes.length);
      this.engine.module.HEAPU8.set(bytes, ptr);
      this.check(this.engine.module._aw_restore(this.handle, ptr, bytes.length));
    }

    // A fault now: kind one of AW.AW_FAULT_*, to the end of the run.
    inject(kind, drone, strength = 0, beam = 0) {
      const ptr = this.buffer(LAYOUT.aw_fault.size);
      writeStruct(dataView(this.engine.module), ptr, "aw_fault",
        { kind, drone_id: drone, beam, strength, duration: 0 });
      this.check(this.engine.module._aw_inject(this.handle, ptr));
    }

    // kind one of AW.AW_OVR_*, drone -1 for every drone.
    override(kind, drone = -1, on = true) {
      this.check(this.engine.module._aw_override(this.handle, kind, drone, on ? 1 : 0));
    }
  }

  Object.assign(Lab, { AW, EngineError, loadEngine, packCommands });
})(globalThis.Lab);
