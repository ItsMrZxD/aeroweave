// SHA-256, fed bit by bit. crypto.subtle is missing on file:// in some browsers.
"use strict";
(Lab => {
  const K = new Uint32Array([
    0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1, 0x923f82a4, 0xab1c5ed5,
    0xd807aa98, 0x12835b01, 0x243185be, 0x550c7dc3, 0x72be5d74, 0x80deb1fe, 0x9bdc06a7, 0xc19bf174,
    0xe49b69c1, 0xefbe4786, 0x0fc19dc6, 0x240ca1cc, 0x2de92c6f, 0x4a7484aa, 0x5cb0a9dc, 0x76f988da,
    0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7, 0xc6e00bf3, 0xd5a79147, 0x06ca6351, 0x14292967,
    0x27b70a85, 0x2e1b2138, 0x4d2c6dfc, 0x53380d13, 0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85,
    0xa2bfe8a1, 0xa81a664b, 0xc24b8b70, 0xc76c51a3, 0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070,
    0x19a4c116, 0x1e376c08, 0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a, 0x5b9cca4f, 0x682e6ff3,
    0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208, 0x90befffa, 0xa4506ceb, 0xbef9a3f7, 0xc67178f2]);
  const W = new Uint32Array(64);

  class Sha256 {
    constructor() {
      this.h = new Uint32Array([0x6a09e667, 0xbb67ae85, 0x3c6ef372, 0xa54ff53a,
        0x510e527f, 0x9b05688c, 0x1f83d9ab, 0x5be0cd19]);
      this.rest = new Uint8Array(64);
      this.filled = 0;
      this.length = 0;    // bytes so far
    }

    clone() {
      const c = new Sha256();
      c.h.set(this.h);
      c.rest.set(this.rest);
      c.filled = this.filled;
      c.length = this.length;
      return c;
    }

    block(b, at) {
      for (let i = 0; i < 16; i++, at += 4) {
        W[i] = b[at] << 24 | b[at + 1] << 16 | b[at + 2] << 8 | b[at + 3];
      }
      for (let i = 16; i < 64; i++) {
        const x = W[i - 15], y = W[i - 2];
        W[i] = (x >>> 7 ^ x << 25 ^ x >>> 18 ^ x << 14 ^ x >>> 3) + W[i - 7]
          + (y >>> 17 ^ y << 15 ^ y >>> 19 ^ y << 13 ^ y >>> 10) + W[i - 16];
      }
      let [p, q, r, s, t, u, v, w] = this.h;
      for (let i = 0; i < 64; i++) {
        const one = w + (t >>> 6 ^ t << 26 ^ t >>> 11 ^ t << 21 ^ t >>> 25 ^ t << 7)
          + (t & u ^ ~t & v) + K[i] + W[i] | 0;
        const two = (p >>> 2 ^ p << 30 ^ p >>> 13 ^ p << 19 ^ p >>> 22 ^ p << 10)
          + (p & q ^ p & r ^ q & r) | 0;
        w = v; v = u; u = t; t = s + one | 0; s = r; r = q; q = p; p = one + two | 0;
      }
      const h = this.h;
      h[0] += p; h[1] += q; h[2] += r; h[3] += s; h[4] += t; h[5] += u; h[6] += v; h[7] += w;
    }

    update(bytes) {
      let at = 0;
      this.length += bytes.length;
      if (this.filled) {
        const take = Math.min(64 - this.filled, bytes.length);
        this.rest.set(bytes.subarray(0, take), this.filled);
        this.filled += take;
        at = take;
        if (this.filled < 64) return this;
        this.block(this.rest, 0);
        this.filled = 0;
      }
      for (; at + 64 <= bytes.length; at += 64) this.block(bytes, at);
      if (at < bytes.length) {
        this.rest.set(bytes.subarray(at), 0);
        this.filled = bytes.length - at;
      }
      return this;
    }

    // The digest so far, as hex. Can go on being fed afterwards.
    hex() {
      const end = this.clone(), bits = this.length * 8;
      const tail = new Uint8Array((this.filled < 56 ? 64 : 128) - this.filled);
      tail[0] = 0x80;
      new DataView(tail.buffer).setUint32(tail.length - 8, Math.floor(bits / 4294967296));
      new DataView(tail.buffer).setUint32(tail.length - 4, bits >>> 0);
      end.update(tail);
      return Array.from(end.h, x => x.toString(16).padStart(8, "0")).join("");
    }
  }

  Lab.Sha256 = Sha256;
})(globalThis.Lab);
