// Minimal standard QR Code generator (Byte mode, ECC-L, Versions 1-5, Mask 0)
const VERSIONS = [
  null,
  { size: 21, data: 19, ecc: 7, align: [] },
  { size: 25, data: 34, ecc: 10, align: [6, 18] },
  { size: 29, data: 55, ecc: 15, align: [6, 22] },
  { size: 33, data: 80, ecc: 20, align: [6, 26] },
  { size: 37, data: 108, ecc: 26, align: [6, 30] },
];

const EXP = new Uint8Array(512);
const LOG = new Uint8Array(256);
for (let i = 0, x = 1; i < 255; i++) {
  EXP[i] = EXP[i + 255] = x;
  LOG[x] = i;
  x = x & 0x80 ? ((x << 1) ^ 0x11d) & 0xff : x << 1;
}

function rsPoly(deg) {
  let p = [1];
  for (let i = 0; i < deg; i++) {
    const next = new Array(p.length + 1).fill(0);
    for (let j = 0; j < p.length; j++) {
      next[j] ^= p[j];
      next[j + 1] ^= p[j] ? EXP[(LOG[p[j]] + i) % 255] : 0;
    }
    p = next;
  }
  return p;
}

function rsEncode(data, eccLen) {
  const gen = rsPoly(eccLen);
  const rem = new Uint8Array(eccLen);
  for (const b of data) {
    const factor = b ^ rem[0];
    rem.copyWithin(0, 1);
    rem[eccLen - 1] = 0;
    if (factor) {
      for (let i = 0; i < eccLen; i++) rem[i] ^= EXP[(LOG[gen[i + 1]] + LOG[factor]) % 255];
    }
  }
  return rem;
}

function encodeBits(bytes, ver) {
  const cap = VERSIONS[ver].data * 8;
  const bits = [];
  const push = (val, len) => {
    for (let i = len - 1; i >= 0; i--) bits.push((val >> i) & 1);
  };
  push(0b0100, 4); // Byte mode
  push(bytes.length, 8);
  for (const b of bytes) push(b, 8);
  if (bits.length + 4 <= cap) push(0, 4);
  while (bits.length % 8) bits.push(0);
  const out = [];
  for (let i = 0; i < bits.length; i += 8) {
    let b = 0;
    for (let j = 0; j < 8; j++) b = (b << 1) | bits[i + j];
    out.push(b);
  }
  for (let i = 0; out.length < VERSIONS[ver].data; i++) out.push(i % 2 ? 0x11 : 0xec);
  return out;
}

function buildMatrix(text) {
  const bytes = new TextEncoder().encode(text);
  const ver = VERSIONS.findIndex(v => v && bytes.length + 2 <= v.data);
  if (ver < 1) return null;
  const { size, ecc, align } = VERSIONS[ver];
  const data = encodeBits(bytes, ver);
  const codewords = [...data, ...rsEncode(data, ecc)];

  const grid = Array.from({ length: size }, () => new Int8Array(size).fill(-1));
  const reserved = Array.from({ length: size }, () => new Uint8Array(size));
  const set = (r, c, v) => {
    if (r >= 0 && r < size && c >= 0 && c < size) {
      grid[r][c] = v ? 1 : 0;
      reserved[r][c] = 1;
    }
  };
  const finder = (r0, c0) => {
    for (let r = -1; r <= 7; r++) {
      for (let c = -1; c <= 7; c++) {
        const inside = r >= 0 && r <= 6 && c >= 0 && c <= 6;
        const on = inside && (r === 0 || r === 6 || c === 0 || c === 6 || (r >= 2 && r <= 4 && c >= 2 && c <= 4));
        set(r0 + r, c0 + c, on);
      }
    }
  };
  finder(0, 0);
  finder(0, size - 7);
  finder(size - 7, 0);

  for (const r0 of align) {
    for (const c0 of align) {
      if (reserved[r0][c0]) continue;
      for (let r = -2; r <= 2; r++) {
        for (let c = -2; c <= 2; c++) {
          set(r0 + r, c0 + c, Math.max(Math.abs(r), Math.abs(c)) !== 1);
        }
      }
    }
  }
  for (let i = 8; i < size - 8; i++) {
    set(6, i, i % 2 === 0);
    set(i, 6, i % 2 === 0);
  }
  set(size - 8, 8, 1);

  // Reserve format info (ECC-L + Mask 0 => 0x77c4)
  const fmt = 0x77c4;
  for (let i = 0; i < 15; i++) {
    const bit = (fmt >> i) & 1;
    if (i < 6) set(8, i, bit);
    else if (i < 8) set(8, i + 1, bit);
    else set(size - 15 + i, 8, bit);

    if (i < 8) set(8, size - 1 - i, bit);
    else if (i < 9) set(7, 8, bit);
    else set(14 - i, 8, bit);
  }

  let bitIdx = 0;
  let up = true;
  for (let col = size - 1; col > 0; col -= 2) {
    if (col === 6) col--;
    for (let i = 0; i < size; i++) {
      const r = up ? size - 1 - i : i;
      for (const c of [col, col - 1]) {
        if (reserved[r][c]) continue;
        const byteIdx = bitIdx >> 3;
        const bit = byteIdx < codewords.length ? (codewords[byteIdx] >> (7 - (bitIdx & 7))) & 1 : 0;
        bitIdx++;
        grid[r][c] = bit ^ (((r + c) % 2 === 0) ? 1 : 0);
      }
    }
    up = !up;
  }
  return grid;
}

export function qrSvg(text, px = 148) {
  const grid = buildMatrix(text);
  if (!grid) return '';
  const n = grid.length;
  const q = 2;
  const total = n + q * 2;
  let path = '';
  for (let r = 0; r < n; r++) {
    for (let c = 0; c < n; c++) {
      if (grid[r][c] === 1) path += `M${c + q},${r + q}h1v1h-1z`;
    }
  }
  return `<svg xmlns="http://www.w3.org/2000/svg" width="${px}" height="${px}" viewBox="0 0 ${total} ${total}" shape-rendering="crispEdges"><rect width="${total}" height="${total}" fill="#fff"/><path d="${path}" fill="#0f172a"/></svg>`;
}
