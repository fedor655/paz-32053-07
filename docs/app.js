/* Просмотрщик модели ПАЗ-32053-07. Без внешних библиотек: свой рендер на WebGL2, данные — data/*.js (готовит pack.py).
   Работает и с диска (file://), и как набор статических файлов. Разделы: распаковка · данные · рендер · камера · состояние · подписи · интерфейс · запуск. */
(() => {
'use strict';
const $ = (s, r = document) => r.querySelector(s), $$ = (s, r = document) => [...r.querySelectorAll(s)];
const clamp = (x, a, b) => x < a ? a : x > b ? b : x, lerp = (a, b, t) => a + (b - a) * t, RAD = Math.PI / 180;
const num = (n) => Math.round(n).toLocaleString('ru-RU'), many = (n, a, b, c) => { const d = n % 10, h = n % 100; return d === 1 && h !== 11 ? a : d >= 2 && d <= 4 && (h < 10 || h > 20) ? b : c; };
const el = (tag, at, ...kids) => { const e = document.createElement(tag); for (const k in at || {}) { const v = at[k]; if (v == null || v === false) continue; if (k === 'on') for (const n in v) e.addEventListener(n, v[n]); else if (k in e && k !== 'list' && typeof v !== 'string') e[k] = v; else e.setAttribute(k === 'cls' ? 'class' : k, v === true ? '' : v); } e.append(...kids.flat().filter((x) => x != null && x !== false)); return e; };
const store = { get(k) { try { return localStorage.getItem('bus-' + k); } catch (e) { return null; } }, set(k, v) { try { localStorage.setItem('bus-' + k, v); } catch (e) { /* хранилище недоступно */ } } };
const CALM = matchMedia('(prefers-reduced-motion:reduce)').matches, TOUCH = matchMedia('(pointer:coarse)').matches;
const FMT = 5, halton = (i, b) => { let f = 1, r = 0; while (i > 0) { f /= b; r += f * (i % b); i = i / b | 0; } return r; };

// ═════════════ распаковка ═════════════
/* base64 → байты → deflate (DecompressionStream; для старых браузеров — свой распаковщик) */
async function unpack(b64) {
  let u; if (Uint8Array.fromBase64) u = Uint8Array.fromBase64(b64); else { const s = atob(b64), n = s.length; u = new Uint8Array(n); for (let i = 0; i < n; i++) u[i] = s.charCodeAt(i); }
  if (typeof DecompressionStream === 'function') return new Uint8Array(await new Response(new Blob([u]).stream().pipeThrough(new DecompressionStream('deflate'))).arrayBuffer());
  let p = 2, bb = 0, bn = 0, o = 0, out = new Uint8Array(u.length * 4);
  const bits = (k) => { while (bn < k) { bb |= u[p++] << bn; bn += 8; } const v = bb & ((1 << k) - 1); bb >>>= k; bn -= k; return v; }, room = (k) => { if (o + k > out.length) { const q = new Uint8Array(Math.max(out.length * 2, o + k)); q.set(out); out = q; } };
  const huff = (L) => { const c = new Uint16Array(16), f = new Uint16Array(16), s = new Uint16Array(L.length); for (const l of L) if (l) c[l]++; for (let i = 1; i < 16; i++) f[i] = f[i - 1] + c[i - 1]; L.forEach((l, i) => { if (l) s[f[l]++] = i; }); return [c, s]; };
  const sym = ([c, s]) => { let code = 0, first = 0, ix = 0; for (let l = 1; l < 16; l++) { code |= bits(1); if (code - c[l] < first) return s[ix + code - first]; ix += c[l]; first = (first + c[l]) << 1; code <<= 1; } throw new Error('поток повреждён'); };
  const LB = [3, 4, 5, 6, 7, 8, 9, 10, 11, 13, 15, 17, 19, 23, 27, 31, 35, 43, 51, 59, 67, 83, 99, 115, 131, 163, 195, 227, 258], LE = [0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 2, 2, 2, 2, 3, 3, 3, 3, 4, 4, 4, 4, 5, 5, 5, 5, 0], DB = [], DE = []; for (let i = 0, d = 1; i < 30; i++) { DE[i] = i < 2 ? 0 : (i >> 1) - 1; DB[i] = d; d += 1 << DE[i]; }
  for (let last = 0; !last;) {
    last = bits(1); const type = bits(2);
    if (type === 0) { bb = bn = 0; const n = u[p] | u[p + 1] << 8; p += 4; room(n); out.set(u.subarray(p, p + n), o); p += n; o += n; continue; }
    let lit, dst; if (type === 1) { lit = huff(Array.from({ length: 288 }, (_, i) => i < 144 ? 8 : i < 256 ? 9 : i < 280 ? 7 : 8)); dst = huff(new Array(30).fill(5)); }
    else { const nl = bits(5) + 257, nd = bits(5) + 1, nc = bits(4) + 4, cl = new Array(19).fill(0); for (let i = 0; i < nc; i++) cl[[16, 17, 18, 0, 8, 7, 9, 6, 10, 5, 11, 4, 12, 3, 13, 2, 14, 1, 15][i]] = bits(3); const h = huff(cl), L = []; while (L.length < nl + nd) { const s = sym(h); if (s < 16) L.push(s); else { const v = s === 16 ? L[L.length - 1] : 0; let n = s === 16 ? 3 + bits(2) : s === 17 ? 3 + bits(3) : 11 + bits(7); while (n--) L.push(v); } } lit = huff(L.slice(0, nl)); dst = huff(L.slice(nl)); }
    for (;;) { let s = sym(lit); if (s === 256) break; if (s < 256) { room(1); out[o++] = s; continue; } s -= 257; let n = LB[s] + bits(LE[s]); const q = sym(dst), d = DB[q] + bits(DE[q]); room(n); while (n--) { out[o] = out[o - d]; o++; } }
  }
  return out.subarray(0, o);
}
/*DECODE*/
/* Распаковка куска сеток (см. pack.py): обход треугольников по смежности → вершины, нормали с изломом 33°, расщепление вершин, страницы по 65 535 вершин.
   Функция самодостаточна: выполняется и в фоновом потоке, и в основном. */
function decodeChunk(u8) {
  const NM = ['H', 'K', 'S', 'Q', 'Rl', 'Rh', 'Pl', 'Ph', 'Ll', 'Lh', 'X'], dv = new DataView(u8.buffer, u8.byteOffset, u8.byteLength), nm = dv.getUint32(8, true), st = {};
  let off = 12 + NM.length * 4;
  NM.forEach((k, i) => { const n = dv.getUint32(12 + i * 4, true); st[k] = u8.subarray(off, off + n); off += n + (-n & 3); });
  const H = new DataView(st.H.buffer, st.H.byteOffset, st.H.byteLength), { K, S, Q, Rl, Rh, Pl, Ph, Ll, Lh } = st, X = new Uint32Array(st.X.slice().buffer);
  let ki = 0, si = 0, qi = 0, ri = 0, pi = 0, li = 0, xi = 0, maxV = 0, maxT = 0, sumT = 0, sumI = 0;
  for (let m = 0; m < nm; m++) { const o = m * 36, v = H.getUint32(o, true), t = H.getUint32(o + 4, true); maxV = Math.max(maxV, v); maxT = Math.max(maxT, t); sumT += t; sumI += t + H.getUint32(o + 8, true) + H.getUint32(o + 12, true) + H.getUint32(o + 16, true); }
  const P = new Int32Array(maxV * 3), T = new Uint32Array(maxT * 3), G = new Uint32Array(maxV), fn = new Float32Array(maxT * 3), cw = new Float32Array(maxT * 3), cs = new Uint32Array(maxV + 2), cl = new Uint32Array(maxT * 3), ci = new Uint32Array(maxT * 3), sv = new Uint32Array(maxV + 1);
  let cap = Math.ceil(sumT * 1.25) + 256, V = new Uint16Array(cap * 6), VI = new Int16Array(V.buffer), I = new Uint32Array(sumI * 3), nv = 0, ni = 0;   // V: x,y,z,0,нормаль(2×int16)
  const tab = new Float64Array(nm * 13), pages = [], C33 = Math.cos(33 * Math.PI / 180), gx = [], gy = [], gz = [], gw = [], gs = [];
  let pv = 0, pi0 = 0;                                   // начало текущей страницы: вершины и индексы
  const ref = (n) => { let r = Rl[ri] | Rh[ri] << 8; ri++; if (r === 65535) r = X[xi++]; return n - 1 - r; };
  const nid = (p) => { let d = Ll[li] | Lh[li] << 8; li++; if (d === 65535) d = X[xi++]; return p + ((d >>> 1) ^ -(d & 1)); };
  const acos = (x) => { const n = x < 0; if (n) x = -x; if (x > 1) x = 1; const r = Math.sqrt(1 - x) * (1.5707288 + x * (-.2121144 + x * (.074261 - .0187293 * x))); return n ? Math.PI - r : r; };
  /* порядок треугольников под кэш вершин видеокарты (веером вокруг недавних вершин, алгоритм Tipsify): вершинный шейдер запускается вдвое реже. f…e — индексы в I, lo — первая вершина сетки, n — их число */
  const N3 = maxT * 3 + 2, TL = new Int32Array(N3), TO = new Int32Array(N3), TP = new Int32Array(N3), TM = new Int32Array(N3), TA = new Int32Array(N3), TS = new Int32Array(N3), TB = new Uint32Array(N3), TD = new Uint8Array(maxT + 1);
  const tip = (f, e, lo, n) => {
    if (e - f < 24 || n > N3 - 2) return; TL.fill(0, 0, n + 1); TM.fill(0, 0, n); TD.fill(0, 0, (e - f) / 3); for (let i = f; i < e; i++) TL[I[i] - lo]++;
    let s = 0, clock = 25, cur = 0, o = 0, fan = 0, top = 0; for (let v = 0; v < n; v++) { TP[v] = TO[v] = s; s += TL[v]; } TO[n] = s; for (let i = f; i < e; i++) TA[TP[I[i] - lo]++] = (i - f) / 3 | 0;
    while (cur >= 0) {
      const from = top; for (let q = TO[cur]; q < TO[cur + 1]; q++) { const t = TA[q]; if (TD[t]) continue; TD[t] = 1; for (let k = 0; k < 3; k++) { const v = I[f + t * 3 + k] - lo; TB[o++] = v + lo; TS[top++] = v; TL[v]--; if (clock - TM[v] > 24) TM[v] = clock++; } }
      let best = -1, m = -1; for (let q = from; q < top; q++) { const v = TS[q]; if (TL[v] > 0) { const a = clock - TM[v], p = a + 2 * TL[v] <= 24 ? a : 0; if (p > m) { m = p; best = v; } } }
      while (best < 0 && top) { const v = TS[--top]; if (TL[v] > 0) best = v; } while (best < 0 && fan < n) { if (TL[fan] > 0) best = fan; else fan++; } cur = best;
    }
    I.set(TB.subarray(0, o), f);
  };
  const page = () => { if (nv > pv) { const big = nv - pv > 65535; pages.push({ v: V.slice(pv * 6, nv * 6), i: big ? I.slice(pi0, ni) : new Uint16Array(I.subarray(pi0, ni)), n: nv - pv }); } pv = nv; pi0 = ni; };
  /* первые n треугольников T: нормали граней fn, веса углов cw и углы, сгруппированные по вершинам: cl[cs[v] … cs[v+1]] */
  const faces = (n, nV) => {
    cs.fill(0, 0, nV + 2);
    for (let t = 0; t < n; t++) {
      const j = t * 3, a = T[j] * 3, b = T[j + 1] * 3, d = T[j + 2] * 3, ux = P[b] - P[a], uy = P[b + 1] - P[a + 1], uz = P[b + 2] - P[a + 2], wx = P[d] - P[b], wy = P[d + 1] - P[b + 1], wz = P[d + 2] - P[b + 2], qx = P[a] - P[d], qy = P[a + 1] - P[d + 1], qz = P[a + 2] - P[d + 2];
      let x = uy * wz - uz * wy, y = uz * wx - ux * wz, z = ux * wy - uy * wx; const l = Math.sqrt(x * x + y * y + z * z), lu = Math.sqrt(ux * ux + uy * uy + uz * uz), lw = Math.sqrt(wx * wx + wy * wy + wz * wz), lq = Math.sqrt(qx * qx + qy * qy + qz * qz), h = l / (Math.max(lu, lw, lq) || 1);
      if (h < .75) { fn[j] = fn[j + 1] = fn[j + 2] = 0; cw[j] = cw[j + 1] = cw[j + 2] = l > 0 ? 0 : -1; }          // тоньше шага сетки: нормаль недостоверна; −1 — вырожден, не рисуется
      else { fn[j] = x / l; fn[j + 1] = y / l; fn[j + 2] = z / l; cw[j] = acos(-(ux * qx + uy * qy + uz * qz) / (lu * lq)); cw[j + 1] = acos(-(wx * ux + wy * uy + wz * uz) / (lw * lu)); cw[j + 2] = acos(-(qx * wx + qy * wy + qz * wz) / (lq * lw)); const r = l * Math.min(1, h * h / 400); cw[j] *= r; cw[j + 1] *= r; cw[j + 2] *= r; }   // вес — угол × площадь: большая грань не темнеет у скруглений и отверстий; у тонких (до 20 шагов) вес падает: их нормаль неточна
      cs[T[j] + 2]++; cs[T[j + 1] + 2]++; cs[T[j + 2] + 2]++;
    }
    for (let v = 2; v <= nV + 1; v++) cs[v] += cs[v - 1];
    for (let j = 0, e = n * 3; j < e; j++) cl[cs[T[j] + 1]++] = j;                // углы, сгруппированные по вершинам: cl[cs[v] … cs[v+1]]
  };
  const room = (n) => { if (nv + n > cap) { cap = Math.max(Math.ceil(cap * 1.5), nv + n + 256); const W = new Uint16Array(cap * 6); W.set(V.subarray(0, nv * 6)); V = W; VI = new Int16Array(V.buffer); } };
  /* углы одной вершины cl[s0…s1] → группы почти сонаправленных граней gx…gw, ci[угол] — номер группы (1e9 — вырожденный) */
  const group = (s0, s1) => {
    let g = 0;
    for (let i = s0; i < s1; i++) {
      const j = cl[i], f = j - j % 3, w = cw[j]; if (w <= 0) { ci[j] = 1e9; continue; }
      const x = fn[f], y = fn[f + 1], z = fn[f + 2]; let k = 0; for (; k < g; k++) if (x * gx[k] + y * gy[k] + z * gz[k] > .99999) break;
      if (k === g) { gx[g] = x; gy[g] = y; gz[g] = z; gw[g++] = w; } else gw[k] += w; ci[j] = k;
    }
    return g;
  };
  /* сглаженная нормаль группы k: соседние группы, пока излом меньше 33°; sx, sy, sz — вектор, eu, ew — октаэдр 2×int16 */
  let sx = 0, sy = 0, sz = 1, eu = 0, ew = 0;
  const smooth = (k, g) => {
    let x = 0, y = 0, z = 0; const ax = gx[k], ay = gy[k], az = gz[k];
    for (let h = 0; h < g; h++) if (h === k || ax * gx[h] + ay * gy[h] + az * gz[h] > C33) { const w = gw[h]; x += gx[h] * w; y += gy[h] * w; z += gz[h] * w; }
    const q = Math.sqrt(x * x + y * y + z * z) || 1; sx = x / q; sy = y / q; sz = z / q;
    const l = 32767 / (Math.abs(x) + Math.abs(y) + Math.abs(z) || 1); let u = x * l, w = y * l; if (z < 0) { const t = (32767 - Math.abs(w)) * (u < 0 ? -1 : 1); w = (32767 - Math.abs(u)) * (w < 0 ? -1 : 1); u = t; }
    eu = Math.round(u); ew = Math.round(w);
  };
  const add = (v) => { const q = nv * 6, j = v * 3; V[q] = P[j]; V[q + 1] = P[j + 1]; V[q + 2] = P[j + 2]; V[q + 3] = 0; VI[q + 4] = eu; VI[q + 5] = ew; nv++; };
  /* из вершин a…b — ближайшая по нормали к (sx, sy, sz), если косинус угла больше bd; иначе −1 */
  const near = (a, b, bd) => { let best = -1; for (let h = a; h < b; h++) { let nx = VI[h * 6 + 4] / 32767, ny = VI[h * 6 + 5] / 32767; const nz = 1 - Math.abs(nx) - Math.abs(ny); if (nz < 0) { const t0 = (1 - Math.abs(ny)) * (nx < 0 ? -1 : 1); ny = (1 - Math.abs(nx)) * (ny < 0 ? -1 : 1); nx = t0; } const d = (nx * sx + ny * sy + nz * sz) / Math.sqrt(nx * nx + ny * ny + nz * nz); if (d > bd) { bd = d; best = h; } } return best; };
  for (let m = 0; m < nm; m++) {
    const o = m * 36, nV = H.getUint32(o, true), nt = H.getUint32(o + 4, true), nl = [H.getUint32(o + 8, true), H.getUint32(o + 12, true), H.getUint32(o + 16, true)], step = H.getFloat32(o + 32, true);
    // — уровень 0: треугольники и позиции —
    let p = 0, c = 0, lx = 0, ly = 0, lz = 0;
    const put = (x, y, z) => { const j = c * 3; let r = Pl[pi] | Ph[pi] << 8; P[j] = lx = (x + ((r >>> 1) ^ -(r & 1))) & 65535; r = Pl[pi + 1] | Ph[pi + 1] << 8; P[j + 1] = ly = (y + ((r >>> 1) ^ -(r & 1))) & 65535; r = Pl[pi + 2] | Ph[pi + 2] << 8; P[j + 2] = lz = (z + ((r >>> 1) ^ -(r & 1))) & 65535; pi += 3; return c++; };
    for (let t = 0; t < nt; t++) {
      const k = K[ki++], s = k >> 1 & 3, j = t * 3; let d = k >> 3; if (d === 31) d = X[xi++]; p += d;
      if (s === 3) { const f = Q[qi++]; for (let e = 0; e < 3; e++) T[j + e] = f >> e & 1 ? put(lx, ly, lz) : ref(c); continue; }
      const q = p * 3, a = s === 0 ? T[q + 2] : s === 1 ? T[q] : T[q + 1], b = s === 0 ? T[q + 1] : s === 1 ? T[q + 2] : T[q]; let v;
      if (k & 1) { const w = S[si++], A = a * 3, B = b * 3; if (w === 0) { const D = (s === 0 ? T[q] : s === 1 ? T[q + 1] : T[q + 2]) * 3; v = put(P[A] + P[B] - P[D], P[A + 1] + P[B + 1] - P[D + 1], P[A + 2] + P[B + 2] - P[D + 2]); } else { const E = w === 1 ? A : B; v = put(P[E], P[E + 1], P[E + 2]); } }
      else v = ref(c);
      T[j] = a; T[j + 1] = b; T[j + 2] = v;
    }
    faces(nt, nV);
    // — расщепление вершин —
    room(nt * 3);
    const v0 = nv;
    for (let v = 0; v < nV; v++) {
      const s0 = cs[v], s1 = cs[v + 1]; let g = group(s0, s1); sv[v] = nv;
      if (!g) { gx[0] = 0; gy[0] = 0; gz[0] = 1; gw[0] = 1; g = 1; }
      for (let k = 0; k < g; k++) { smooth(k, g); let e = sv[v]; for (; e < nv; e++) if (Math.abs(VI[e * 6 + 4] - eu) + Math.abs(VI[e * 6 + 5] - ew) < 24) break; if (e === nv) add(v); gs[k] = e; }
      for (let i = s0; i < s1; i++) { const j = cl[i]; ci[j] = ci[j] === 1e9 ? sv[v] : gs[ci[j]]; }
    }
    sv[nV] = nv;
    if (nv - pv > 65535 && v0 > pv) {                    // сетка не помещается в текущую страницу — закрыть страницу до неё
      const keep = nv; nv = v0; page(); nv = keep;
    }
    const r = m * 13; tab[r] = pages.length; tab[r + 1] = ni - pi0;
    for (let t = 0; t < nt; t++) { const j = t * 3; if (cw[j] < 0) continue; I[ni++] = ci[j] - pv; I[ni++] = ci[j + 1] - pv; I[ni++] = ci[j + 2] - pv; }
    tip(pi0 + tab[r + 1], ni, v0 - pv, nv - v0); tab[r + 2] = ni - pi0 - tab[r + 1];
    // — упрощённые уровни: треугольники на тех же вершинах —
    for (let L = 0; L < 3; L++) {
      const n1 = nl[L]; tab[r + 3 + L * 2] = ni - pi0; let g = 0, last = 0; p = 0;
      for (let t = 0; t < n1; t++) {
        const k = K[ki++], s = k >> 1 & 3, j = t * 3; let d = k >> 3; if (d === 31) d = X[xi++]; p += d; let a, b, e;
        if (s === 3) { const f = Q[qi++]; const rd = (i) => { if (f >> i & 1) { last = nid(last); G[g++] = last; return last; } return G[ref(g)]; }; a = rd(0); b = rd(1); e = rd(2); }
        else { const q = p * 3; a = s === 0 ? T[q + 2] : s === 1 ? T[q] : T[q + 1]; b = s === 0 ? T[q + 1] : s === 1 ? T[q + 2] : T[q]; if (k & 1) { e = last = nid(a); G[g++] = e; } else e = G[ref(g)]; }
        T[j] = a; T[j + 1] = b; T[j + 2] = e;
      }
      // нормали — по сетке самого уровня: у вершины на кромке выштамповки или отверстия полная сетка даёт наклонную нормаль, и на большой упрощённой грани от неё расплывалось тёмное пятно
      faces(n1, nV); room(n1 * 3); const lim = L > 1 ? -2 : step * 65535 < 60 ? .9 : L ? .966 : .978;      // новая вершина — при отличии от 12° (мелочь — от 26°); на дальнем уровне новых нет
      for (let v = 0; v < nV; v++) {
        const s0 = cs[v], s1 = cs[v + 1]; if (s0 === s1) continue; const g = group(s0, s1), a0 = nv;
        for (let k = 0; k < g; k++) { smooth(k, g); let e = near(sv[v], sv[v + 1], lim); if (e < 0) e = near(a0, nv, lim); if (e < 0) { e = nv; add(v); } gs[k] = e; }
        for (let i = s0; i < s1; i++) { const j = cl[i]; ci[j] = ci[j] === 1e9 ? sv[v] : gs[ci[j]]; }
      }
      for (let j = 0, e = n1 * 3; j < e; j++) I[ni++] = ci[j] - pv;
      tip(pi0 + tab[r + 3 + L * 2], ni, v0 - pv, nv - v0); tab[r + 4 + L * 2] = ni - pi0 - tab[r + 3 + L * 2];
    }
    tab[r + 9] = H.getFloat32(o + 20, true); tab[r + 10] = H.getFloat32(o + 24, true); tab[r + 11] = H.getFloat32(o + 28, true); tab[r + 12] = step;
  }
  page();
  return { tab, pages };                                 // tab: страница, [начало, число индексов]×4 уровня (полный и три упрощённых, 0 — уровня нет), x0,y0,z0, шаг
}
/*END*/

// ═════════════ загрузка файлов данных ═════════════
const FRESH = { get on() { try { return sessionStorage.getItem('bus-fresh') === '1'; } catch (e) { return false; } }, set(v) { try { v ? sessionStorage.setItem('bus-fresh', '1') : sessionStorage.removeItem('bus-fresh'); return true; } catch (e) { return false; } } };          // читать meta.js мимо кэша: после обновления модели на сервере
const DATA = window.BUS_INLINE || {}; window.BUS_DATA = (n, s) => { DATA[n] = s; };
function file(name, size) {
  const get = (q) => new Promise((ok, no) => { const t = document.createElement('script'); t.src = `data/${name}.js${q}`; t.onload = () => { t.remove(); DATA[name] ? ok() : no(new Error(`файл data/${name}.js повреждён`)); }; t.onerror = () => { t.remove(); no(new Error(`не загрузился файл data/${name}.js`)); }; document.head.append(t); });
  const take = () => { const s = DATA[name]; delete DATA[name]; return s; }, pause = (ms) => new Promise((r) => setTimeout(r, ms));
  const load = async () => {
    for (let n = 0; ; n++) try { await get(n || name === 'meta' && FRESH.on ? `?r=${Date.now()}` : ''); break; } catch (e) { if (n === 3) throw new Error(`Не загрузился файл data/${name}.js. Проверьте соединение и попробуйте ещё раз.`); await pause(400 * 3 ** n); }          // связь моргнула — повторить через 0,4, 1,2 и 3,6 с
    const wrong = () => size && Math.abs(DATA[name].length + name.length + 17 - size) > 4;
    if (wrong()) { delete DATA[name]; await get('?r=' + Date.now()); if (wrong()) throw Object.assign(new Error('Модель на сервере обновилась. Обновите страницу.'), { stale: true }); }          // из кэша пришёл старый кусок — перечитать; не помогло — значит, устарел сам meta.js
    return take();
  };
  return DATA[name] ? Promise.resolve(take()) : load();
}
/* фоновые потоки: base64 → deflate → сетки; если потоки запрещены — по очереди в основном потоке */
function makePool() {
  const src = `${unpack}\n${decodeChunk}\nonmessage=async(e)=>{const{n,b}=e.data;try{const r=decodeChunk(await unpack(b));postMessage({n,r},[r.tab.buffer,...r.pages.flatMap(p=>[p.v.buffer,p.i.buffer])])}catch(x){postMessage({n,e:String(x&&x.message||x)})}}`;
  const size = clamp((navigator.hardwareConcurrency || 4) - 2, 1, TOUCH ? 2 : 4), wait = new Map(), ws = []; let turn = 0, dead = false;
  const here = async (b) => { await new Promise((r) => setTimeout(r)); return decodeChunk(await unpack(b)); };
  const fail = () => { if (dead) return; dead = true; for (const [n, j] of wait) here(j.b).then(j.ok, j.no); wait.clear(); ws.forEach((w) => w.terminate()); };
  try { const url = URL.createObjectURL(new Blob([src], { type: 'text/javascript' })); for (let i = 0; i < size; i++) { const w = new Worker(url); w.onmessage = ({ data: { n, r, e } }) => { const j = wait.get(n); if (!j) return; wait.delete(n); e ? j.no(new Error(e)) : j.ok(r); }; w.onerror = (e) => { e.preventDefault && e.preventDefault(); fail(); }; ws.push(w); } } catch (e) { dead = true; }
  return { run(n, b) { if (dead) return here(b); return new Promise((ok, no) => { wait.set(n, { b, ok, no }); ws[turn++ % ws.length].postMessage({ n, b }); }); }, end() { ws.forEach((w) => w.terminate()); dead = true; } };
}

// ═════════════ данные каталога и сцены ═════════════
/* Три ступени: строка каталога → поставленная деталь (сборка, номер a) → часть (номер i). Рисуется, выбирается и отсекается часть; у простой детали часть одна. Части одной сборки и сборки одной строки идут подряд */
let META, ROWS, NR, NA, NI, NP, NM;                               // мета-данные, число строк, поставленных деталей, частей, видов частей, сеток
let aRow, aKit, aFrom, aE, aFig, aOpen, kPart, kNum, cPart, cName, cMat, cEx;      // детали: строка, вид, первая часть, вынос по рисунку, рисунок, насколько разобрана; виды деталей: первая часть и число частей; состав: часть, имя, матрица, вынос
let iRow, iAsm, iPart, iFig, iTxt, iKey, M0, SX, C0, MI, cx, cy, cz, cr;      // части: строка, деталь, вид, рисунок, имя, ключ «такая же часть», матрицы 3×4 (собрано), вынос из сборки, центры (собрано), текущие матрицы, охватывающие сферы
let pBox, pRad, pE1, pE2, pE3, pMass;                             // виды частей: коробка, радиус, погрешности упрощённых уровней, масса
let rFrom, rCnt, rN, rUid, rKey;                                   // строки: первая часть, число частей, число деталей
 const FIG = new Map(), uidRow = new Map(), keyRows = new Map();
function parseMeta(u) {
  const dv = new DataView(u.buffer, u.byteOffset, u.byteLength), jl = dv.getUint32(0, true), base = 4 + jl; META = JSON.parse(new TextDecoder().decode(u.subarray(4, base)));
  if (META.v !== FMT) throw new Error(`данные упакованы версией ${META.v}, нужна ${FMT}: запустите pack.py ещё раз`);
  const T = { u2: Uint16Array, u4: Uint32Array, f4: Float32Array }, sec = (k) => { const [t, o, n] = META.sec[k], C = T[t], a = u.byteOffset + base + o; return new C(u.buffer.slice(a, a + n * C.BYTES_PER_ELEMENT)); };
  aRow = sec('row'); aKit = sec('part'); aE = sec('e'); kNum = sec('kn'); kPart = sec('kp'); cPart = sec('cp'); cName = sec('cn'); cMat = sec('ct'); cEx = sec('ce'); const aM = sec('m'); ROWS = META.rows; NR = ROWS.fig.length; NA = aRow.length; NP = META.parts.length; NM = META.meshes;
  aFrom = new Int32Array(NA + 1); for (let a = 0; a < NA; a++) aFrom[a + 1] = aFrom[a] + kNum[aKit[a]]; NI = aFrom[NA]; aOpen = new Float32Array(NA); iRow = new Uint16Array(NI); iAsm = new Int32Array(NI); iPart = new Uint16Array(NI); iTxt = new Uint16Array(NI); iKey = new Int32Array(NI); M0 = new Float32Array(NI * 12); SX = new Float32Array(NI * 3); C0 = new Float32Array(NI * 3);
  for (let a = 0; a < NA; a++) {
    const k = aKit[a], n = kNum[k], m = a * 12; for (let j = 0, i = aFrom[a]; j < n; j++, i++) {
      iRow[i] = aRow[a]; iAsm[i] = a; if (n === 1) { iPart[i] = kPart[k]; M0.set(aM.subarray(m, m + 12), i * 12); continue; }
      const c = kPart[k] + j, t = c * 12, q = i * 12, p = iPart[i] = cPart[c], x = iTxt[i] = cName[c]; iKey[i] = x + (META.names[x][1] ? (p + 1) * 16384 : 0);
      for (let r = 0; r < 12; r += 4) { const u = aM[m + r], v = aM[m + r + 1], w = aM[m + r + 2]; for (let e = 0; e < 4; e++) M0[q + r + e] = u * cMat[t + e] + v * cMat[t + 4 + e] + w * cMat[t + 8 + e] + (e === 3 ? aM[m + r + 3] : 0); SX[i * 3 + r / 4] = u * cEx[c * 3] + v * cEx[c * 3 + 1] + w * cEx[c * 3 + 2]; }
    }
  }
  iFig = new Uint16Array(NI); MI = new Float32Array(Math.ceil(NI / 512) * 512 * 12 || 6144); MI.set(M0); cx = new Float32Array(NI); cy = new Float32Array(NI); cz = new Float32Array(NI); cr = new Float32Array(NI);
  pBox = new Float32Array(NP * 6); pRad = new Float32Array(NP); pE1 = new Float32Array(NP); pE2 = new Float32Array(NP); pE3 = new Float32Array(NP); pMass = new Float32Array(NP);
  META.parts.forEach(([b0, b1, x0, y0, z0, x1, y1, z1, w], p) => {
    pBox.set([x0, y0, z0, x1, y1, z1], p * 6); const r = pRad[p] = Math.hypot(x1 - x0, y1 - y0, z1 - z0) / 2; pMass[p] = w; let e1 = 0, e2 = 0, e3 = 0;
    if (b1.length) e1 = e2 = e3 = r * .045; else for (let i = 0; i < b0.length; i += 2) { const [a, b, c] = META.err[b0[i]]; e1 = Math.max(e1, a); e2 = Math.max(e2, b || a); e3 = Math.max(e3, c || b || a); } pE1[p] = e1; pE2[p] = e2; pE3[p] = e3;
  });
  rFrom = new Int32Array(NR); rCnt = new Int32Array(NR); rN = new Int32Array(NR); for (let i = 0; i < NI; i++) { const r = iRow[i]; if (!rCnt[r]++) rFrom[r] = i; iFig[i] = ROWS.fig[r]; } for (let a = 0; a < NA; a++) rN[aRow[a]]++;
  META.figs.forEach(([n, t, shell]) => FIG.set(n, { n, t, shell, rows: [], act: 0, built: 0, skip: 0, miss: 0, inst: 0, qty: 0, to: 0, ex: 0, off: [0, 0, 0], on: 1, thin: 0 }));
  rUid = []; rKey = []; const cut = (s) => s.toLowerCase().replace(/\s+/g, ' ').trim();
  for (let r = 0; r < NR; r++) {
    const f = FIG.get(ROWS.fig[r]), u = rUid[r] = `${String(ROWS.fig[r]).padStart(2, '0')}.${String(ROWS.row[r]).padStart(3, '0')}`; uidRow.set(u, r); f.rows.push(r); f.inst += rCnt[r]; f.qty += rN[r];
    if (ROWS.q[r]) { f.act++; rCnt[r] ? f.built++ : META.skips[r] ? f.skip++ : f.miss++; }
    const k = rKey[r] = cut(ROWS.name[r]) + '|' + cut(ROWS.code[r]); if (rCnt[r]) keyRows.has(k) ? keyRows.get(k).push(r) : keyRows.set(k, [r]);
  }
  aFig = Array.from({ length: NA }, (_, a) => FIG.get(ROWS.fig[aRow[a]])); place(true);
}
/* ползунок «детали» идёт от 0 до 2: первая половина — разнос по чертежу каталога, вторая — разнос частей внутри сборок (детали при этом ещё немного расходятся, чтобы частям хватило места) */
const exA = (v) => v <= 1 ? v : 1 + (v - 1) * .5, exB = (v) => Math.max(0, v - 1);
/* пересчитать положения частей: разнос по рисункам, раздвижка узлов, разборка сборок */
function place(first) {
  if (first) {
    for (let i = 0; i < NI; i++) { const a = i * 12, e = i * 3, p = iPart[i], b = p * 6, x = (pBox[b] + pBox[b + 3]) / 2, y = (pBox[b + 1] + pBox[b + 4]) / 2, z = (pBox[b + 2] + pBox[b + 5]) / 2; C0[e] = cx[i] = M0[a] * x + M0[a + 1] * y + M0[a + 2] * z + M0[a + 3]; C0[e + 1] = cy[i] = M0[a + 4] * x + M0[a + 5] * y + M0[a + 6] * z + M0[a + 7]; C0[e + 2] = cz[i] = M0[a + 8] * x + M0[a + 9] * y + M0[a + 10] * z + M0[a + 11]; cr[i] = pRad[p] * Math.max(Math.hypot(M0[a], M0[a + 4], M0[a + 8]), Math.hypot(M0[a + 1], M0[a + 5], M0[a + 9]), Math.hypot(M0[a + 2], M0[a + 6], M0[a + 10])); }
    const B = bounds(() => true); BUS.c = B ? B.c : [0, 0, 1000]; BUS.r = B ? B.r : 4000; for (const f of FIG.values()) { const b = f.inst && bounds((i) => iFig[i] === f.n); f.box = b; f.off = b ? [(b.c[0] - BUS.c[0]) * .9, (b.c[1] - BUS.c[1]) * 1.5, (b.c[2] - BUS.c[2]) * 1.6] : [0, 0, 0]; }
  }
  for (let a = 0, s = S.sep; a < NA; a++) {
    const f = aFig[a], k = exA(f.ex), q = Math.max(exB(f.ex), aOpen[a]), e = a * 3, dx = aE[e] * k + f.off[0] * s, dy = aE[e + 1] * k + f.off[1] * s, dz = aE[e + 2] * k + f.off[2] * s;
    for (let i = aFrom[a], n = aFrom[a + 1]; i < n; i++) { const b = i * 12, c = i * 3, x = dx + SX[c] * q, y = dy + SX[c + 1] * q, z = dz + SX[c + 2] * q; MI[b + 3] = M0[b + 3] + x; MI[b + 7] = M0[b + 7] + y; MI[b + 11] = M0[b + 11] + z; cx[i] = C0[c] + x; cy[i] = C0[c + 1] + y; cz[i] = C0[c + 2] + z; }
  }
}
const BUS = { c: [0, 0, 1000], r: 4000 };
const parts = (a) => aFrom[a + 1] - aFrom[a], named = (i) => META.names[iTxt[i]][0], kitBox = (a) => META.kb[aKit[a]] || META.parts[iPart[aFrom[a]]].slice(2);          // число частей детали, имя части, габарит и масса всей детали
/* список частей сборки: одинаковые — одной строкой [{key, t — имя, i — первая часть, n — сколько}] */
function listOf(a) { const M = new Map(); for (let i = aFrom[a]; i < aFrom[a + 1]; i++) { const k = iKey[i], g = M.get(k); g ? g.n++ : M.set(k, { key: k, t: named(i), auto: META.names[iTxt[i]][1], i, n: 1 }); } return [...M.values()]; }
/* вершины коробок экземпляров, прошедших отбор: fn(x,y,z) */
function corners(use, fn, only = -1) { for (let i = only < 0 ? 0 : only, end = only < 0 ? NI : only + 1; i < end; i++) if (use(i)) { const a = i * 12, b = iPart[i] * 6; for (let k = 0; k < 8; k++) { const x = pBox[b + (k & 1 ? 3 : 0)], y = pBox[b + (k & 2 ? 4 : 1)], z = pBox[b + (k & 4 ? 5 : 2)]; fn(MI[a] * x + MI[a + 1] * y + MI[a + 2] * z + MI[a + 3], MI[a + 4] * x + MI[a + 5] * y + MI[a + 6] * z + MI[a + 7], MI[a + 8] * x + MI[a + 9] * y + MI[a + 10] * z + MI[a + 11]); } } }
function bounds(use) { const lo = [1e9, 1e9, 1e9], hi = [-1e9, -1e9, -1e9]; corners(use, (x, y, z) => { if (x < lo[0]) lo[0] = x; if (y < lo[1]) lo[1] = y; if (z < lo[2]) lo[2] = z; if (x > hi[0]) hi[0] = x; if (y > hi[1]) hi[1] = y; if (z > hi[2]) hi[2] = z; }); return lo[0] > hi[0] ? null : { lo, hi, c: [0, 1, 2].map((k) => (lo[k] + hi[k]) / 2), r: Math.hypot(hi[0] - lo[0], hi[1] - lo[1], hi[2] - lo[2]) / 2 }; }

// ═════════════ рендер ═════════════
/* небо: откуда светит рассеянный свет. По полусфере с косинусным весом, спереди слева чуть сильнее; на каждое направление — карта глубины, вместе они дают мягкие тени */
const SKY = { n: TOUCH ? 10 : 16, size: TOUCH ? 768 : 1024 }; SKY.seq = [...new Set(Array.from({ length: SKY.n * 4 }, (_, i) => halton(i + 1, 2) * SKY.n | 0))]; SKY.dir = Array.from({ length: SKY.n }, (_, i) => { const z = Math.sqrt(1 - (i + .5) / SKY.n * .97), r = Math.sqrt(1 - z * z), a = i * 2.39996 + .9, d = [r * Math.cos(a), r * Math.sin(a), z]; return [...d, 1 + .6 * (d[0] * .62 + d[1] * .62 + d[2] * .48)]; });
const GV = (d) => `#version 300 es
${d.MD ? '#extension GL_ANGLE_multi_draw : require' : ''}
precision highp float; precision highp int; precision highp sampler2D; precision highp usampler2D;
layout(location=0) in vec3 aP; layout(location=1) in vec2 aN;
uniform mat4 uVP; uniform sampler2D tI,tM; uniform usampler2D tD,tV; uniform int uB; uniform vec2 uK;
flat out uint vI; flat out vec4 vC; flat out vec3 vR; out vec3 vN,vW;
void main(){
  int d=uB${d.MD ? '+gl_DrawID' : ''}; uvec4 D=texelFetch(tD,ivec2(d&1023,d>>10),0);                       // запись вызова: начало списка экземпляров, сетка, цвет, свойства
  int v=int(D.x)+gl_InstanceID; uint id=texelFetch(tV,ivec2(v&1023,v>>10),0).r; ivec2 q=ivec2(int(id&511u)*3,int(id>>9));
  vec4 a=texelFetch(tI,q,0),b=texelFetch(tI,q+ivec2(1,0),0),c=texelFetch(tI,q+ivec2(2,0),0),g=texelFetch(tM,ivec2(D.y&1023u,D.y>>10),0);
  vec4 p=vec4(g.xyz+aP*g.w,1.); vW=vec3(dot(a,p),dot(b,p),dot(c,p)); vec3 n=vec3(aN,1.-abs(aN.x)-abs(aN.y)); if(n.z<0.) n.xy=(1.-abs(n.yx))*vec2(n.x<0.?-1.:1.,n.y<0.?-1.:1.);
  vN=vec3(dot(a.xyz,n),dot(b.xyz,n),dot(c.xyz,n)); gl_Position=uVP*vec4(vW,1.); vI=id+1u; vC=vec4(uvec4(D.z,D.z>>8,D.z>>16,D.z>>24)&255u)/255.;
  float px=g.w*65535.*uK.x/mix(gl_Position.w,1.,uK.y); vR=vec3(float(D.w&255u)/255.,clamp(px/26.,.12,1.),dot(cross(a.xyz,b.xyz),c.xyz)<0.?-1.:1.);
}`;
const GF = (d) => `#version 300 es
precision highp float; precision highp int;
flat in uint vI; flat in vec4 vC; flat in vec3 vR; in vec3 vN,vW; uniform vec4 uCut; uniform vec3 uEye,uFwd; uniform float uO${d.NR ? ',uNr' : ''}${d.K === 'mask' ? ',uMk' : ''};
${d.K === 'pick' ? 'layout(location=0) out highp uvec4 o;' : d.K === 'mask' || d.K === 'glass' ? 'layout(location=0) out vec4 o;' : d.K === 'depth' ? '' : 'layout(location=0) out vec4 o0; layout(location=1) out vec4 o1; layout(location=2) out highp uint o2;'}
void main(){
  ${d.CUT ? 'if(dot(uCut.xyz,vW)>uCut.w) discard;' : ''}${d.NR ? ' if(dot(vW-uEye,uFwd)<uNr) discard;' : ''}
  ${d.K === 'pick' ? 'o=uvec4(vI,floatBitsToUint(vW));' : d.K === 'mask' ? 'o=vec4(uMk);' : d.K === 'depth' ? '' : `
  vec3 n=normalize(vN); bool back=gl_FrontFacing==(vR.z<0.); float cap=0.; if(back) n=-n;`}
  ${d.K === 'g' ? `${d.CUT ? 'if(back){ n=uCut.xyz; cap=1.; }' : ''}
  vec3 e=n/(abs(n.x)+abs(n.y)+abs(n.z)); if(e.z<0.) e.xy=(1.-abs(e.yx))*vec2(e.x<0.?-1.:1.,e.y<0.?-1.:1.);
  o0=vec4(vC.rgb,(floor(vC.a*3.+.5)*64.+floor(vR.y*63.))/255.); o1=vec4(e.xy*.5+.5,vR.x,cap); o2=vI;` : ''}
  ${d.K === 'glass' ? `vec3 w=mix(normalize(uEye-vW),-uFwd,uO); float c=abs(dot(n,w)),f=pow(1.-c,4.); vec3 r=reflect(-w,n); float s=smoothstep(.55,.95,r.z*.6+.35)*.5+pow(max(0.,dot(r,normalize(vec3(.35,.5,.8)))),60.);
  o=vec4(vC.rgb*(.62+.3*n.z*n.z)+s*.55,clamp(vC.a+f*.55+s*.3,0.,.96));` : ''}
}`;
const QV = `#version 300 es
void main(){ vec2 p=vec2(gl_VertexID==1?3.:-1.,gl_VertexID==2?3.:-1.); gl_Position=vec4(p,0,1); }`;
const QH = (d) => `#version 300 es
${d.CUT ? '#define CUT' : ''}
precision highp float; precision highp int; precision highp sampler2D; precision highp usampler2D;
float wt(float a){ return floor(mod(a*255.+.5,64.))/63.; }
uniform sampler2D t0,t1,tZ; uniform usampler2D t2; uniform ivec2 uS; uniform vec2 uP,uN,uJ; uniform float uO; uniform mat3 uC; uniform vec4 uCv;
vec3 ray(ivec2 q){ return vec3(((vec2(q)+.5)/vec2(uS)*2.-1.-uJ)*uP,-1.); }
#ifdef CUT
#define CAP(q) if(texelFetch(t1,q,0).a>.5){ vec3 r=ray(q); z=uO>.5?(dot(uCv.xy,r.xy)-uCv.w)/uCv.z:uCv.w/dot(uCv.xyz,r); }
#else
#define CAP(q)
#endif
float Z(ivec2 q){ float d=texelFetch(tZ,q,0).r,z=uO>.5?mix(uN.x,uN.y,d):uN.x*uN.y/(uN.y-d*(uN.y-uN.x)); CAP(q) return z; }
vec3 P(ivec2 q){ float z=Z(q); vec3 r=ray(q); return uO>.5?vec3(r.xy,-z):r*z; }
vec3 nrm(ivec2 q){ vec2 e=texelFetch(t1,q,0).xy*2.-1.; vec3 n=vec3(e,1.-abs(e.x)-abs(e.y)); if(n.z<0.) n.xy=(1.-abs(n.yx))*vec2(n.x<0.?-1.:1.,n.y<0.?-1.:1.); return normalize(n); }
/* контур: рисуется на дальнем из двух пикселей, поэтому линия всегда в один пиксель; вес — по видимому размеру детали, чтобы мелочь не чернела */
float edges(ivec2 p,uint id,float z,vec3 n,int w){
  float e=0.,me=id>0u?wt(texelFetch(t0,p,0).a):1.,s=(uO>.5?1.:z)*uP.y*2./float(uS.y)*float(w);
  for(int i=0;i<4;i++){ ivec2 k=ivec2(i==0?1:i==1?-1:0,i==2?1:i==3?-1:0)*w,u=clamp(p+k,ivec2(0),uS-1); uint j=texelFetch(t2,u,0).r; if(id==0u&&j==0u) continue; float y=j>0u?Z(u):1e9;
    if(j!=id){ if(id==0u||y<z-s*.5||(abs(y-z)<=s*.5&&id<j)) e=max(e,wt(texelFetch(t0,u,0).a)); }
    else { if(i==0||i==2) e=max(e,smoothstep(.86,.45,dot(n,nrm(u)))*.62*me); float o=Z(clamp(p-k,ivec2(0),uS-1)); if(2.*z-y-o>s*7.) e=max(e,.85*me); } }
  return e; }`;
const CF = (d) => QH(d) + `
precision highp sampler2DArrayShadow;
uniform usampler2D tS; uniform vec3 uEye,uBg0,uBg1,uL,uLo,uA; uniform float uE,uGr,uAo,uX; uniform int uF,uM,uW; uniform vec4 uCut; out vec4 o;
uniform sampler2DArrayShadow tK; uniform vec4 uSM[${SKY.n * 3}],uSD[${SKY.n}]; uniform vec4 uSk; uniform vec2 uGd;   // uSk: сила теней, отступ по нормали (мм), размытие (доля карты), освещённость в полной тени; uGd: высота дороги, сила тени на ней
/* какая доля неба видна из точки w на поверхности с нормалью n */
float sky(vec3 w,vec3 n,vec2 j,float b){ float s=0.,t=1e-4; vec4 q=vec4(w,1.); for(int i=0;i<${SKY.n};i++){ float c=max(0.,dot(n,uSD[i].xyz)+b)*uSD[i].w; j=mat2(-.7374,-.6755,.6755,-.7374)*j; s+=c*texture(tK,vec4(dot(uSM[i*3],q)+j.x,dot(uSM[i*3+1],q)+j.y,float(i),min(dot(uSM[i*3+2],q),1.))); t+=c; } return s/t; }
float ign(vec2 p){ return fract(52.9829189*fract(dot(p,vec2(.06711056,.00583715)))); }
vec3 env(vec3 v,vec3 w,float r){                                                     // условная студия: светлый верх, тёмный низ, две мягкие лампы, привязанные к зрителю
  vec3 c=mix(vec3(.17,.165,.16),vec3(.80,.84,.88),smoothstep(-.35-r*.6,.6+r*.4,w.z)); c+=vec3(1.05)*smoothstep(.90-r*.55,1.02-r*.2,dot(v,vec3(-.42,.66,.62)))*(1.-r*.75); return c+vec3(.35,.38,.42)*smoothstep(.86-r*.5,1.,dot(v,vec3(.86,.05,.50)))*(1.-r*.7); }
void main(){
  ivec2 p=ivec2(gl_FragCoord.xy); uint id=texelFetch(t2,p,0).r; vec3 r=ray(p); vec3 dw=uC*(uO>.5?vec3(0,0,-1):r); vec3 og=uEye+(uO>.5?uC*vec3(r.xy,0):vec3(0)); float tg=(uGd.x-og.z)/dw.z; vec2 g=(og+dw*tg).xy/1000.; vec2 fw=max(fwidth(g),1e-5);
  float h0=fract(ign(vec2(p))+float(uF)*.618034)*6.2832; vec2 sj=vec2(cos(h0),sin(h0))*uSk.z*sqrt(fract(ign(vec2(p.yx)+31.7)+float(uF)*.754878));      // сдвиг выборки тени: у соседних пикселей разный, за кадры накопления обходит круг равномерно
  if(id==0u){
    vec3 c=mix(uBg0,uBg1,gl_FragCoord.y/float(uS.y)); if(uGr>0.&&tg>0.){ vec2 q=abs(fract(g-.5)-.5)/fw; float l=max(1.-q.x,1.-q.y)*step(max(fw.x,fw.y),.35); float R=length(g-vec2(-2.2,0)); c=mix(c,uLo,clamp(l,0.,1.)*uGr*smoothstep(9.,3.,R)*min(1.,abs(dw.z)*5.)); }
    if(uSk.x*uGd.y>0.&&tg>0.&&dw.z<0.) c*=1.-(1.-sky(vec3(g*1000.,uGd.x),vec3(0,0,1),sj*6.,0.))*uGd.y;
    if(uE>0.) c=mix(c,uLo,edges(p,0u,1e9,vec3(0),uW)*uE); o=vec4(c,1); return; }
  vec4 a=texelFetch(t0,p,0),b=texelFetch(t1,p,0); vec3 n=nrm(p),nv=n*uC; vec3 q=P(p); float z=-q.z,me=floor((a.a*255.+.5)/64.)/3.; vec3 base=pow(a.rgb,vec3(2.2)); base=mix(base,base+.012,1.-me); vec3 v=uO>.5?vec3(0,0,1):normalize(-q);
  if(dot(nv,v)<0.) nv=normalize(nv-v*dot(nv,v)*1.02);
  // затенение щелей
  float ao=1.; if(uAo>0.){ float pxl=(uO>.5?1.:z)*uP.y*2./float(uS.y),h=ign(vec2(p)+float(uF)*5.588238),t=h*6.2832,s=0.,W=uAo*pxl; for(int i=0;i<uM;i++){ float k=(float(i)+fract(h*7.+float(uF)*.618))/float(uM); t+=2.39996; ivec2 u=p+ivec2(vec2(cos(t),sin(t))*(k*k*uAo+1.6)); if(any(lessThan(u,ivec2(0)))||any(greaterThanEqual(u,uS))) continue; vec3 y=P(u)-q; float L=length(y)+1e-4; s+=max(0.,dot(y,nv)/L-.12)*(1.-smoothstep(W*.35,W*1.3,L)); } ao=1.-min(.82,2.5*s/float(uM)); }
  float sk=uSk.x>0.?mix(1.,sky(uEye+uC*q+n*uSk.y,n,sj,.22),uSk.x):1.;
  float rough=b.z; vec3 amb=mix(vec3(.25,.24,.23),vec3(.44,.465,.49),.5+.5*n.z); float k1=max(0.,dot(nv,vec3(-.35,.65,.675))),k2=max(0.,dot(nv,vec3(.80,.12,.587)));
  vec3 li=amb*ao*mix(uSk.w,1.12,sk)+vec3(1.,.985,.96)*.60*k1*mix(1.,ao,.45)*mix(.2+uSk.w,1.04,sk)+vec3(.86,.93,1.)*.16*k2*ao; vec3 rv=reflect(-v,nv); vec3 en=env(rv,uC*rv,rough); float fr=pow(1.-max(0.,dot(nv,v)),5.);
  vec3 c=base*li*(1.-me*.72)+mix(vec3(.04),base,me)*en*mix(.55,1.,me)*mix(1.,ao,.8)*mix(.5,1.04,sk)+(1.-rough)*fr*en*.22*(1.-me)*ao;
  if(b.a>.5){ float s=fract((gl_FragCoord.x+(id%2u==0u?1.:-1.)*gl_FragCoord.y)/(9.*uX)); c=mix(base*.75+.09,vec3(.95,.40,.16),.30); c*=.86+.14*smoothstep(.10,.22,abs(s-.5)); }   // разрез: заливка со штриховкой, у соседних деталей в разные стороны
  uint st=texelFetch(tS,ivec2(int((id-1u)&1023u),int((id-1u)>>10)),0).r; vec3 A=pow(uA,vec3(2.2)); float lum=dot(c,vec3(.3,.59,.11));
  /* 1 — выбрано, 2 — под курсором, 4 — рядом с выбранным, 8 — разобранная сборка: только контур, чтобы были видны материалы частей */
  if((st&1u)>0u) c=mix(c,A*(.35+lum*1.5),.80); else if((st&2u)>0u) c=mix(c,A*(.4+lum*1.4),.42); else if((st&4u)>0u) c=mix(c,A*(.4+lum*1.3),.28);
  c=mix(c,c*1.75+.004,exp(-11.*dot(c,vec3(.3,.59,.11))));                                                       // приподнять тени: чёрные резина и крашеная сталь должны читаться
  c=mix(c,.72+.28*(1.-exp(-(c-.72)/.28)),step(.72,c)); c=pow(max(c,0.),vec3(1./2.2)); if(uE>0.) c=mix(c,uL,edges(p,id,z,n,uW)*uE); o=vec4(c,1);
}`;
/* прозрачные детали (кузов в «рентгене»): только ближайший слой — лёгкая заливка по скользящему взгляду и контуры; линии за непрозрачным слабее */
const LF = (d) => QH(d) + `
uniform sampler2D tZ0; uniform vec4 uG; uniform vec2 uE; out vec4 o;
void main(){ ivec2 p=ivec2(gl_FragCoord.xy); uint id=texelFetch(t2,p,0).r; float z=id>0u?Z(p):1e9,f=0.,d0=texelFetch(tZ0,p,0).r,m=1e9; vec3 n=id>0u?nrm(p):vec3(0); float e=uE.y>0.?edges(p,id,z,n,int(uE.x))*uE.y:0.;
  if(id>0u){ m=texelFetch(tZ,p,0).r; vec3 v=uO>.5?vec3(0,0,1):normalize(-P(p)); if(m<=d0) f=uG.a*(.16+.84*pow(1.-abs(dot(n*uC,v)),2.)); } else for(int i=0;i<4;i++) m=min(m,texelFetch(tZ,clamp(p+ivec2(i==0?1:i==1?-1:0,i==2?1:i==3?-1:0),ivec2(0),uS-1),0).r);
  e*=m>d0+1e-6?.16:1.; float a=e+f*(1.-e); if(a<.01) discard; o=vec4(uG.rgb*mix(1.,.75,e/a),a); }`;
/* выделение: контур и лёгкая заливка поверх всего, чтобы деталь была видна и внутри машины */
const OF = `#version 300 es
precision highp float; precision highp int; precision highp usampler2D; uniform sampler2D tK; uniform usampler2D t2,tS; uniform ivec2 uS; uniform vec3 uA; uniform float uW; out vec4 o;
void main(){ ivec2 p=ivec2(gl_FragCoord.xy); vec2 k=texelFetch(tK,p,0).rg,c=step(.25,k),m=vec2(0); for(int i=0;i<8;i++){ float a=float(i)*.7854; m=max(m,texelFetch(tK,clamp(p+ivec2(round(vec2(cos(a),sin(a))*uW)),ivec2(0),uS-1),0).rg); } m=step(.25,m);
  uint id=texelFetch(t2,p,0).r; uint st=id>0u?texelFetch(tS,ivec2(int((id-1u)&1023u),int((id-1u)>>10)),0).r:0u; float e=max((m.r-c.r),(m.g-c.g)*.8),f=max(step(.75,k.r)*((st&9u)>0u?0.:.30),c.g*((st&3u)>0u?0.:.16)); float a=max(clamp(e,0.,1.)*.95,f); if(a<.01) discard; o=vec4(uA,a); }`;
const BF = `#version 300 es
precision highp float; uniform sampler2D tC; uniform vec2 uR; uniform float uD; out vec4 o;
void main(){ vec3 c=texture(tC,gl_FragCoord.xy*uR).rgb; float n=fract(52.9829189*fract(dot(gl_FragCoord.xy,vec2(.06711056,.00583715)))); o=vec4(c+(n-.5)*uD,1); }`;
const RF = (d) => QH(d) + `
uniform vec2 uQ; out highp uvec4 o; void main(){ ivec2 p=ivec2(gl_FragCoord.xy*uQ); uint id=texelFetch(t2,p,0).r; o=uvec4(id,floatBitsToUint(id>0u?Z(p):0.),0u,0u); }`;

function makeGL(canvas) {
  const gl = canvas.getContext('webgl2', { antialias: false, alpha: false, depth: false, stencil: false, powerPreference: 'high-performance' }); if (!gl) return null;
  const MD = new URLSearchParams(location.search).has('nomd') ? null : gl.getExtension('WEBGL_multi_draw'), HF = gl.getExtension('EXT_color_buffer_float') || gl.getExtension('EXT_color_buffer_half_float'), T2 = gl.TEXTURE_2D, FB = gl.FRAMEBUFFER;
  const progs = {}, shader = (t, s) => { const h = gl.createShader(t); gl.shaderSource(h, s); gl.compileShader(h); return h; };
  const prog = (key, vs, fs) => {
    if (progs[key]) return progs[key]; const p = gl.createProgram(), a = shader(gl.VERTEX_SHADER, vs), b = shader(gl.FRAGMENT_SHADER, fs); gl.attachShader(p, a); gl.attachShader(p, b); gl.linkProgram(p);
    if (!gl.getProgramParameter(p, gl.LINK_STATUS)) throw new Error(`шейдер ${key}: ${gl.getShaderInfoLog(a) || ''}${gl.getShaderInfoLog(b) || ''}${gl.getProgramInfoLog(p) || ''}`);
    const u = {}; for (let i = 0, n = gl.getProgramParameter(p, gl.ACTIVE_UNIFORMS); i < n; i++) { const q = gl.getActiveUniform(p, i); u[q.name] = gl.getUniformLocation(p, q.name); } return progs[key] = { p, u };
  };
  const geo = (K, NR) => { const k = K + (cut ? 'c' : '') + (NR ? 'n' : ''), P = progs[k] || prog(k, GV({ MD }), GF({ K, CUT: cut, NR })); P.solid = K === 'g' || K === 'depth'; return P; }, quad = (K, src) => progs[K] || prog(K, QV, typeof src === 'function' ? src({ CUT: cut }) : src);
  let cut = null;
  const param = (f) => { gl.texParameteri(T2, gl.TEXTURE_MIN_FILTER, f); gl.texParameteri(T2, gl.TEXTURE_MAG_FILTER, f); gl.texParameteri(T2, gl.TEXTURE_WRAP_S, gl.CLAMP_TO_EDGE); gl.texParameteri(T2, gl.TEXTURE_WRAP_T, gl.CLAMP_TO_EDGE); };
  /* таблица данных в текстуре: ширина W текселей, растёт по строкам */
  const table = (ifmt, fmt, type, comp, W) => { const t = gl.createTexture(); let H = 0; return { t, size: (n) => Math.max(1, Math.ceil(n / W)) * W * comp, up(a, n) { const h = Math.max(1, Math.ceil(n / W)); gl.activeTexture(gl.TEXTURE0); gl.bindTexture(T2, t); gl.pixelStorei(gl.UNPACK_ALIGNMENT, 1); if (h > H) { H = Math.ceil(h * 1.25); gl.texImage2D(T2, 0, ifmt, W, H, 0, fmt, type, null); param(gl.NEAREST); } gl.texSubImage2D(T2, 0, 0, 0, W, h, fmt, type, a); } }; };
  const tI = table(gl.RGBA32F, gl.RGBA, gl.FLOAT, 4, 1536), tM = table(gl.RGBA32F, gl.RGBA, gl.FLOAT, 4, 1024), tS = table(gl.R8UI, gl.RED_INTEGER, gl.UNSIGNED_BYTE, 1, 1024);
  const vao0 = gl.createVertexArray();

  // — сетки: страницы вершин и таблицы вызовов —
  const pages = []; let mTab, mAt, boxes, dFrom, dPage, dOff, dCnt, dMesh, dCol, dMr, dTr, nKey = 0, matC, matR, matT;
  const addPage = (v, i) => { const vao = gl.createVertexArray(), vb = gl.createBuffer(), ib = gl.createBuffer(); gl.bindVertexArray(vao); gl.bindBuffer(gl.ARRAY_BUFFER, vb); gl.bufferData(gl.ARRAY_BUFFER, v, gl.STATIC_DRAW); gl.enableVertexAttribArray(0); gl.vertexAttribPointer(0, 3, gl.UNSIGNED_SHORT, false, 12, 0); gl.enableVertexAttribArray(1); gl.vertexAttribPointer(1, 2, gl.SHORT, true, 12, 8); gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, ib); gl.bufferData(gl.ELEMENT_ARRAY_BUFFER, i, gl.STATIC_DRAW); gl.bindVertexArray(null); pages.push({ vao, type: i.BYTES_PER_ELEMENT === 4 ? gl.UNSIGNED_INT : gl.UNSIGNED_SHORT, bpe: i.BYTES_PER_ELEMENT }); stat.gpu += v.byteLength + i.byteLength; return pages.length - 1; };
  const stat = { gpu: 0, tris: 0, draws: 0, inst: 0, ms: 0 };
  function init() {                                      // коробки деталей — самый дальний уровень и замена, пока сетка не загружена
    mTab = new Float32Array(tM.size(NM + NP)); mAt = new Float64Array(NM * 9).fill(-1); boxes = new Int32Array(NP * 2); nKey = NP * 5; const per = 2600, Q = [[0, 1, 2], [1, 2, 0], [2, 0, 1]];
    for (let s = 0; s < NP; s += per) {
      const n = Math.min(per, NP - s), v = new Uint16Array(n * 24 * 6), vi = new Int16Array(v.buffer), ix = new Uint16Array(n * 36); let a = 0, b = 0;
      for (let p = s; p < s + n; p++) { const B = pBox.subarray(p * 6, p * 6 + 6), st = Math.max(B[3] - B[0], B[4] - B[1], B[5] - B[2], 1e-3) / 65535; mTab.set([B[0], B[1], B[2], st], (NM + p) * 4); boxes[p * 2 + 1] = b; for (const [u, w, k] of Q) for (const sg of [0, 1]) { const o = a; for (let c = 0; c < 4; c++) { const q = [0, 0, 0]; q[u] = c === 1 || c === 2 ? 1 : 0; q[w] = c > 1 ? 1 : 0; q[k] = sg; for (let e = 0; e < 3; e++) v[a * 6 + e] = Math.round(q[e] * (B[e + 3] - B[e]) / st); const m = [0, 0, 0]; m[k] = sg ? 1 : -1; if (k === 2 && !sg) { vi[a * 6 + 4] = 32767; vi[a * 6 + 5] = 32767; } else { vi[a * 6 + 4] = m[0] * 32767; vi[a * 6 + 5] = m[1] * 32767; } a++; } for (const e of sg ? [0, 1, 2, 0, 2, 3] : [0, 2, 1, 0, 3, 2]) ix[b++] = o + e; } }
      const g = addPage(v, ix); for (let p = s; p < s + n; p++) boxes[p * 2] = g;
    }
    matC = new Uint32Array(META.mats.length); matR = new Uint32Array(META.mats.length); matT = new Uint8Array(META.mats.length);
    META.mats.forEach(([, , r, g, b, me, ro, al], i) => { matT[i] = al < .95 ? 1 : 0; matC[i] = (r | g << 8 | b << 16 | Math.round((matT[i] ? al : me) * 255) << 24) >>> 0; matR[i] = Math.round(ro * 255); }); calls();
  }
  /* принять распакованный кусок; from — номер первой сетки */
  function chunk(from, { tab, pages: P }) { const g = P.map((p) => addPage(p.v, p.i)); for (let m = 0, n = tab.length / 13; m < n; m++) { const r = m * 13, k = from + m; mAt[k * 9] = g[tab[r]]; for (let i = 1; i < 9; i++) mAt[k * 9 + i] = tab[r + i]; mTab.set([tab[r + 9], tab[r + 10], tab[r + 11], tab[r + 12]], k * 4); } }
  /* списки вызовов для каждой пары «деталь, уровень»: 0 — полная, 1, 2, 3 — упрощённые (нет — предыдущий), 4 — коробка */
  function calls() {
    tM.up(mTab, NM + NP); const F = new Int32Array(nKey + 1), A = []; 
    META.parts.forEach(([b0, b1], p) => {
      const ready = (B) => { for (let i = 0; i < B.length; i += 2) if (mAt[B[i] * 9] < 0) return false; return B.length > 0; }, full = ready(b0), low = ready(b1), big = pRad[p] > 220;
      for (let L = 0; L < 5; L++) {
        F[p * 5 + L] = A.length / 7; const useLow = low && (L > 0 || !full); if (L === 4 || !full && !low) { if (L < 4 && big) continue; const t = b0[1]; A.push(boxes[p * 2], boxes[p * 2 + 1], 36, NM + p, matC[t], matR[t], matT[t]); continue; }
        const B = useLow ? b1 : b0; for (let i = 0; i < B.length; i += 2) { const m = B[i] * 9, t = B[i + 1]; let l = useLow ? 0 : L; while (l > 0 && !(mAt[m + 2 + l * 2] > 0)) l--; if (mAt[m + 2 + l * 2] > 0) A.push(mAt[m], mAt[m + 1 + l * 2], mAt[m + 2 + l * 2], B[i], matC[t], matR[t], matT[t]); }
      }
    }); F[nKey] = A.length / 7; dFrom = F; const n = A.length / 7, pick = (C, k) => { const r = new C(n); for (let i = 0; i < n; i++) r[i] = A[i * 7 + k]; return r; };
    dPage = pick(Int32Array, 0); dOff = pick(Int32Array, 1); dCnt = pick(Int32Array, 2); dMesh = pick(Uint32Array, 3); dCol = pick(Uint32Array, 4); dMr = pick(Uint32Array, 5); dTr = pick(Uint8Array, 6); for (let i = 0; i < n; i++) dOff[i] *= pages[dPage[i]].bpe;
  }

  // — отбор видимого и группировка в вызовы —
  const list = () => ({ tV: table(gl.R32UI, gl.RED_INTEGER, gl.UNSIGNED_INT, 1, 1024), tD: table(gl.RGBA32UI, gl.RGBA_INTEGER, gl.UNSIGNED_INT, 4, 1024), vis: null, rec: null, cnt: null, off: null, ic: null, cap: 0, bat: [], n: 0, tris: 0, inst: 0 });
  let keyN, keyAt, used, kOf, iOf, tmp = new Int32Array(0);
  function cull(L, V, cls, o) {
    if (!keyN || keyN.length < nKey * 2) { keyN = new Int32Array(nKey * 2); keyAt = new Int32Array(nKey * 2); used = new Int32Array(nKey * 2); kOf = new Int32Array(NI); iOf = new Int32Array(NI); } if (!L.vis) L.vis = new Uint32Array(L.tV.size(NI));
    const P = V.planes, np = P.length, [ex, ey, ez] = V.eye, [fx, fy, fz] = V.fwd, K = V.k, ortho = V.ortho, thr = o.thr, thrM = o.thrM || 0, thr3 = o.thr3 || thr, min = o.min, bx = o.box; let n = 0, nu = 0;
    for (let i = 0; i < NI; i++) {
      const c = cls[i]; if (!c || o.solid && c !== 1) continue; const x = cx[i], y = cy[i], z = cz[i], r = cr[i]; let out = false; for (let k = 0; k < np; k += 4) if (P[k] * x + P[k + 1] * y + P[k + 2] * z + P[k + 3] < -r) { out = true; break; } if (out) continue;
      const ppm = ortho ? K : K / Math.max((x - ex) * fx + (y - ey) * fy + (z - ez) * fz, 1), px = 2 * r * ppm; if (px < min) continue; const p = iPart[i], s = r / (pRad[p] || 1), l = px < bx ? 4 : pE3[p] * s * ppm < thr3 ? 3 : pE2[p] * s * ppm < thrM ? 2 : pE1[p] * s * ppm < thr ? 1 : 0, k = (c - 1) * nKey + p * 5 + l;
      if (keyN[k]++ === 0) used[nu++] = k; kOf[n] = k; iOf[n++] = i;
    }
    let a = 0, nd = 0; for (let u = 0; u < nu; u++) { const k = used[u], q = k % nKey; keyAt[k] = a; a += keyN[k]; nd += dFrom[q + 1] - dFrom[q]; } for (let j = 0; j < n; j++) L.vis[keyAt[kOf[j]]++] = iOf[j];
    if (nd > L.cap) { L.cap = Math.ceil(nd * 1.3) + 64; L.rec = new Uint32Array(L.tD.size(L.cap)); L.cnt = new Int32Array(L.cap); L.off = new Int32Array(L.cap); L.ic = new Int32Array(L.cap); }
    const np3 = pages.length * 3; if (tmp.length < np3 + 1) tmp = new Int32Array(np3 + 64); tmp.fill(0); const cell = (k, d) => (k >= nKey ? 2 : dTr[d]) * pages.length + dPage[d];
    for (let u = 0; u < nu; u++) { const k = used[u], q = k % nKey; for (let d = dFrom[q]; d < dFrom[q + 1]; d++) tmp[cell(k, d) + 1]++; } for (let i = 1; i <= np3; i++) tmp[i] += tmp[i - 1];
    L.bat = []; for (let i = 0; i < np3; i++) if (tmp[i + 1] > tmp[i]) L.bat.push({ pass: i / pages.length | 0, page: i % pages.length, at: tmp[i], n: tmp[i + 1] - tmp[i] });
    let tris = 0; for (let u = 0; u < nu; u++) { const k = used[u], q = k % nKey, m = keyN[k], b = keyAt[k] - m; for (let d = dFrom[q]; d < dFrom[q + 1]; d++) { const j = tmp[cell(k, d)]++, e = j * 4; L.rec[e] = b; L.rec[e + 1] = dMesh[d]; L.rec[e + 2] = dCol[d]; L.rec[e + 3] = dMr[d]; L.cnt[j] = dCnt[d]; L.off[j] = dOff[d]; L.ic[j] = m; tris += dCnt[d] / 3 * m; } keyN[k] = 0; }
    L.n = nd; L.inst = n; L.tris = tris; if (n) L.tV.up(L.vis, n); if (nd) L.tD.up(L.rec, nd);
  }
  const main = list(), aux = list(), sel = list(), hov = list();
  const bind = (P, k, unit, t) => { if (P.u[k] === undefined) return; gl.activeTexture(gl.TEXTURE0 + unit); gl.bindTexture(T2, t); gl.uniform1i(P.u[k], unit); };
  function pass(L, ps, P, V) {
    if (!L.bat.some((b) => ps.includes(b.pass))) return; gl.useProgram(P.p); bind(P, 'tI', 0, tI.t); bind(P, 'tM', 1, tM.t); bind(P, 'tD', 2, L.tD.t); bind(P, 'tV', 3, L.tV.t); const u = P.u; gl.uniformMatrix4fv(u.uVP, false, V.vp); if (u.uK) gl.uniform2f(u.uK, V.k, V.ortho ? 1 : 0); if (u.uCut) gl.uniform4fv(u.uCut, cut); if (u.uEye) gl.uniform3fv(u.uEye, V.eye); if (u.uFwd) gl.uniform3fv(u.uFwd, V.fwd); if (u.uO) gl.uniform1f(u.uO, V.ortho ? 1 : 0); if (u.uNr) gl.uniform1f(u.uNr, V.nr);
    const hide = P.solid && !cut && !ps.includes(1); if (hide) gl.enable(gl.CULL_FACE);          // тела замкнуты: задние грани видны только на срезе и сквозь стекло
    for (const b of L.bat) if (ps.includes(b.pass)) { const g = pages[b.page]; gl.bindVertexArray(g.vao); if (MD) { gl.uniform1i(u.uB, b.at); MD.multiDrawElementsInstancedWEBGL(gl.TRIANGLES, L.cnt, b.at, g.type, L.off, b.at, L.ic, b.at, b.n); } else for (let j = b.at; j < b.at + b.n; j++) { gl.uniform1i(u.uB, j); gl.drawElementsInstanced(gl.TRIANGLES, L.cnt[j], g.type, L.off[j], L.ic[j]); } }
    gl.bindVertexArray(vao0); if (hide) gl.disable(gl.CULL_FACE);
  }

  // — мягкие тени: карты глубины с разных сторон неба. Зависят только от сцены, поэтому при вращении камеры не пересчитываются —
  const A2 = gl.TEXTURE_2D_ARRAY, sky = list(), sk = { t: gl.createTexture(), f: gl.createFramebuffer(), M: new Float32Array(SKY.n * 12), D: new Float32Array(SKY.dir.flat()), V: null, left: 0, at: 0, on: false, step: 0 };
  gl.activeTexture(gl.TEXTURE6); gl.bindTexture(A2, sk.t); gl.texStorage3D(A2, 1, gl.DEPTH_COMPONENT16, SKY.size, SKY.size, SKY.n); for (const [k, v] of [[gl.TEXTURE_MIN_FILTER, gl.LINEAR], [gl.TEXTURE_MAG_FILTER, gl.LINEAR], [gl.TEXTURE_WRAP_S, gl.CLAMP_TO_EDGE], [gl.TEXTURE_WRAP_T, gl.CLAMP_TO_EDGE], [gl.TEXTURE_COMPARE_MODE, gl.COMPARE_REF_TO_TEXTURE], [gl.TEXTURE_COMPARE_FUNC, gl.LEQUAL]]) gl.texParameteri(A2, k, v);
  /* сцена изменилась: lo, hi — габарит непрозрачных деталей. Собирает список предметов и помечает все карты устаревшими; all — старые карты больше не годятся совсем (сменился состав деталей) */
  function skyNew(lo, hi, cls, all) {
    if (!lo) { sk.on = false; sk.left = 0; return; } sk.lo = lo; sk.hi = hi; const e = [0, 1, 2].map((k) => hi[k] - lo[k]).sort((a, b) => b - a), k = SKY.size / Math.hypot(e[0], e[2]);   // точек карты на миллиметр
    cull(sky, { planes: [], eye: zero, fwd: zero, k, ortho: true }, cls, { thr: 1.8, thrM: 1e9, thr3: 3.4, min: 2.4, box: 6, solid: true }); sk.left = SKY.n; sk.next = 1 / k; if (all) for (let i = 3; i < sk.D.length; i += 4) sk.D[i] = 0;
  }
  /* карта i: вид на сцену с направления L (вес L[3]) */
  function skyMap(i, L, P) {
    const { lo, hi } = sk, R0 = cross([0, 1, 0], L), l = Math.hypot(...R0); for (let e = 0; e < 3; e++) R0[e] /= l; const row = (a, m, s) => { let c = 0, h = 0; for (let e = 0; e < 3; e++) { c += a[e] * (lo[e] + hi[e]) / 2; h += Math.abs(a[e]) * (hi[e] - lo[e]) / 2; } h = h * m + 3; return [a[0] * s / h, a[1] * s / h, a[2] * s / h, -c * s / h]; }, V = [row(R0, 1.03, 1), row(cross(L, R0), 1.03, 1), row(L, 1.01, -1)];
    gl.framebufferTextureLayer(FB, gl.DEPTH_ATTACHMENT, sk.t, 0, i); gl.clearBufferfv(gl.DEPTH, 0, one); pass(sky, [0], P, { vp: new Float32Array([0, 1, 2, 3].flatMap((c) => [V[0][c], V[1][c], V[2][c], c === 3 ? 1 : 0])), k: 1, ortho: true, eye: zero, fwd: zero });
    V.forEach((r, a) => { for (let c = 0; c < 4; c++) sk.M[i * 12 + a * 4 + c] = r[c] * .5 + (c === 3 ? .5 : 0); }); sk.D.set(L, i * 4);
  }
  /* обновить не больше n карт; true — ещё не все свежие. fine = [кадр накопления, карт за кадр] — вместо этого чуть повернуть направления, чтобы в неподвижном кадре тени стали гладкими */
  function skyStep(n, fine) {
    if (fine ? !sk.on : !sk.left) return false; gl.bindFramebuffer(FB, sk.f); gl.viewport(0, 0, SKY.size, SKY.size); gl.depthMask(true); gl.enable(gl.DEPTH_TEST); gl.disable(gl.BLEND); gl.enable(gl.POLYGON_OFFSET_FILL); gl.polygonOffset(1.2, 3); const P = geo('depth');
    if (fine) for (let j = 0; j < n; j++) { const q = fine * n + j, i = q % SKY.n, [x, y, z, w] = SKY.dir[i], a = halton(q, 2) * 6.2832, r = Math.sqrt(halton(q, 3)) * .36, X = [x + r * Math.cos(a), y + r * Math.sin(a), Math.max(.14, z + r * Math.sin(a * 2 + 1) * .5)], l = Math.hypot(...X); skyMap(i, [X[0] / l, X[1] / l, X[2] / l, w], P); }
    else for (; n > 0 && sk.left; n--, sk.left--) { const i = SKY.seq[sk.at]; skyMap(i, SKY.dir[i], P); sk.at = (sk.at + 1) % SKY.n; }
    gl.disable(gl.POLYGON_OFFSET_FILL); gl.disable(gl.DEPTH_TEST); sk.step = sk.next; sk.on = true; return sk.left > 0;
  }
  /* сколько миллисекунд видеокарта рисует одну карту — по этому решается, успевают ли тени за разносом. Ждёт видеокарту, поэтому вызывается один раз, после загрузки */
  function skyTime() { if (!sk.on) return 1; const px = new Uint8Array(4), sync = () => { gl.bindFramebuffer(FB, null); gl.readPixels(0, 0, 1, 1, gl.RGBA, gl.UNSIGNED_BYTE, px); }; sync(); const t = performance.now(); skyStep(3, 1); sync(); return (performance.now() - t) / 3; }

  // — буферы кадра —
  let W = 0, H = 0, R = null, R2 = null; const tex = (i, f, t, fl) => { const x = gl.createTexture(); gl.activeTexture(gl.TEXTURE0); gl.bindTexture(T2, x); gl.texImage2D(T2, 0, i, W, H, 0, f, t, null); param(fl || gl.NEAREST); return x; };
  const fbo = (c, z) => { const f = gl.createFramebuffer(); gl.bindFramebuffer(FB, f); c.forEach((t, i) => gl.framebufferTexture2D(FB, gl.COLOR_ATTACHMENT0 + i, T2, t, 0)); if (z) gl.framebufferTexture2D(FB, gl.DEPTH_ATTACHMENT, T2, z, 0); gl.drawBuffers(c.map((_, i) => gl.COLOR_ATTACHMENT0 + i)); return f; };
  const gbuf = () => { const o = { t0: tex(gl.RGBA8, gl.RGBA, gl.UNSIGNED_BYTE), t1: tex(gl.RGB10_A2, gl.RGBA, gl.UNSIGNED_INT_2_10_10_10_REV), t2: tex(gl.R32UI, gl.RED_INTEGER, gl.UNSIGNED_INT), tZ: tex(gl.DEPTH_COMPONENT24, gl.DEPTH_COMPONENT, gl.UNSIGNED_INT) }; o.f = fbo([o.t0, o.t1, o.t2], o.tZ); return o; };
  const free = (o) => { if (o) for (const k in o) o[k] instanceof WebGLTexture ? gl.deleteTexture(o[k]) : o[k] instanceof WebGLFramebuffer && gl.deleteFramebuffer(o[k]); };
  function size(w, h) { if (w === W && h === H) return; W = canvas.width = w; H = canvas.height = h; free(R); free(R2); R2 = null; R = gbuf(); R.c = tex(gl.RGBA8, gl.RGBA, gl.UNSIGNED_BYTE, gl.LINEAR); R.fc = fbo([R.c]); R.ft = fbo([R.c], R.tZ); R.k = tex(gl.RG8, gl.RG, gl.UNSIGNED_BYTE); R.fk = fbo([R.k]); R.a = HF ? tex(gl.RGBA16F, gl.RGBA, gl.HALF_FLOAT, gl.LINEAR) : tex(gl.RGBA8, gl.RGBA, gl.UNSIGNED_BYTE, gl.LINEAR); R.fa = fbo([R.a]); }
  const zero = new Float32Array(4), zeroU = new Uint32Array(4), one = new Float32Array([1]), full = () => { gl.bindVertexArray(vao0); gl.drawArrays(gl.TRIANGLES, 0, 3); };
  const clearG = (o, w, h) => { gl.bindFramebuffer(FB, o.f); gl.viewport(0, 0, w, h); gl.depthMask(true); gl.enable(gl.DEPTH_TEST); gl.disable(gl.BLEND); gl.clearBufferfv(gl.COLOR, 0, zero); gl.clearBufferfv(gl.COLOR, 1, zero); gl.clearBufferuiv(gl.COLOR, 2, zeroU); gl.clearBufferfv(gl.DEPTH, 0, one); };
  const common = (P, o, V, w, h) => { gl.useProgram(P.p); bind(P, 't0', 0, o.t0); bind(P, 't1', 1, o.t1); bind(P, 't2', 2, o.t2); bind(P, 'tZ', 3, o.tZ); bind(P, 'tS', 4, tS.t); const u = P.u; gl.uniform2i(u.uS, w, h); if (u.uP) gl.uniform2f(u.uP, V.tx, V.ty); if (u.uN) gl.uniform2f(u.uN, V.near, V.far); if (u.uJ) gl.uniform2f(u.uJ, V.jx, V.jy); if (u.uO) gl.uniform1f(u.uO, V.ortho ? 1 : 0); if (u.uC) gl.uniformMatrix3fv(u.uC, false, V.basis); if (u.uCv && cut) { const [R0, U0, B0] = [V.R, V.U, V.B], d = (a) => a[0] * cut[0] + a[1] * cut[1] + a[2] * cut[2]; gl.uniform4f(u.uCv, d(R0), d(U0), d(B0), cut[3] - d(V.eye)); } };
  let theme = {}, state = null, stateN = 0;
  /* кадр. V — камера (см. view), k — масштаб разрешения, n — номер кадра накопления (0 — начать заново), o — параметры */
  function frame(V, k, n, o) {
    const w = Math.max(16, Math.round(W * k)), h = Math.max(16, Math.round(H * k)), px = o.dpr * k; clearG(R, w, h); pass(main, [0], geo('g'), V);
    const ghosts = main.bat.some((b) => b.pass === 2); if (ghosts) { if (!R2) R2 = gbuf(); clearG(R2, w, h); V.nr = o.near; pass(main, [2], geo('g', o.near > 0), V); } /* near: прозрачное ближе этого расстояния не рисуется — оно загораживало бы деталь, к которой подлетели */ gl.disable(gl.DEPTH_TEST);
    const mark = sel.n || hov.n; if (mark) { gl.bindFramebuffer(FB, R.fk); gl.clearBufferfv(gl.COLOR, 0, zero); const P = geo('mask'), val = (v) => { gl.useProgram(P.p); gl.uniform1f(P.u.uMk, v); }; gl.colorMask(true, false, false, false); val(1); pass(sel, [0, 2], P, V); if (o.raw) val(.5); pass(sel, [1], P, V); val(1); /* .5 — стекло разобранной сборки: контур без заливки, чтобы был виден материал */ gl.colorMask(false, true, false, false); pass(hov, [0, 1, 2], P, V); gl.colorMask(true, true, true, true); }
    gl.bindFramebuffer(FB, R.fc); let P = quad('comp' + (cut ? 'c' : ''), CF); common(P, R, V, w, h); const u = P.u; gl.uniform3fv(u.uEye, V.eye); gl.uniform3fv(u.uBg0, theme.bg0); gl.uniform3fv(u.uBg1, theme.bg1); gl.uniform3fv(u.uL, theme.line); gl.uniform3fv(u.uLo, theme.outer); gl.uniform3fv(u.uA, theme.acc); gl.uniform1f(u.uE, o.edge ? theme.edge : 0); gl.uniform1f(u.uGr, o.grid ? theme.grid : 0); gl.uniform1f(u.uAo, o.ao * px); gl.uniform1f(u.uX, px); gl.uniform1i(u.uF, n); gl.uniform1i(u.uM, o.aoN); gl.uniform1i(u.uW, Math.max(1, Math.round(px * .62)));
    gl.activeTexture(gl.TEXTURE6); gl.bindTexture(A2, sk.t); gl.uniform1i(u.tK, 6); gl.uniform4fv(u['uSM[0]'], sk.M); gl.uniform4fv(u['uSD[0]'], sk.D); gl.uniform4f(u.uSk, sk.on && o.shade ? 1 : 0, sk.step * 1.9, 1.7 / SKY.size, .42 + .4 * clamp(-V.B[2] * 1.6, 0, 1) /* взгляд снизу: подсветить днище */); gl.uniform2f(u.uGd, o.gz, o.ground ? theme.road : 0); full();
    gl.enable(gl.BLEND); gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA); gl.bindFramebuffer(FB, R.ft); gl.enable(gl.DEPTH_TEST); gl.depthMask(false); pass(main, [1], geo('glass'), V); gl.disable(gl.DEPTH_TEST); gl.bindFramebuffer(FB, R.fc);
    if (ghosts) { P = quad('ghost' + (cut ? 'c' : ''), LF); common(P, R2, V, w, h); bind(P, 'tZ0', 5, R.tZ); gl.uniform4fv(P.u.uG, theme.ghost); gl.uniform2f(P.u.uE, Math.max(1, Math.round(px * .7)), o.edge ? theme.gline : 0); full(); }
    if (mark) { P = quad('over', OF); common(P, R, V, w, h); bind(P, 'tK', 5, R.k); gl.uniform3fv(P.u.uA, theme.acc); gl.uniform1f(P.u.uW, Math.max(1, 1.6 * px)); full(); }
    let src = R.c; if (o.acc && k === 1) { gl.bindFramebuffer(FB, R.fa); gl.blendColor(0, 0, 0, 1 / (n + 1)); if (n) gl.blendFunc(gl.CONSTANT_ALPHA, gl.ONE_MINUS_CONSTANT_ALPHA); else gl.disable(gl.BLEND); P = quad('blit', BF); gl.useProgram(P.p); bind(P, 'tC', 0, R.c); gl.uniform2f(P.u.uR, 1 / W, 1 / H); gl.uniform1f(P.u.uD, 0); full(); src = R.a; }
    gl.disable(gl.BLEND); gl.bindFramebuffer(FB, null); gl.viewport(0, 0, W, H); P = quad('blit', BF); gl.useProgram(P.p); bind(P, 'tC', 0, src); gl.uniform2f(P.u.uR, w / W / W, h / H / H); gl.uniform1f(P.u.uD, 1 / 255); full();
  }
  // — что под курсором: кадр 1×1 с номером экземпляра и точкой —
  let pk = null; const buf = new Uint32Array(4), bf = new Float32Array(buf.buffer);
  function pick(V, cls) { if (!pk) { const t = gl.createTexture(); gl.activeTexture(gl.TEXTURE0); gl.bindTexture(T2, t); gl.texImage2D(T2, 0, gl.RGBA32UI, 1, 1, 0, gl.RGBA_INTEGER, gl.UNSIGNED_INT, null); param(gl.NEAREST); const z = gl.createRenderbuffer(); gl.bindRenderbuffer(gl.RENDERBUFFER, z); gl.renderbufferStorage(gl.RENDERBUFFER, gl.DEPTH_COMPONENT24, 1, 1); pk = fbo([t]); gl.framebufferRenderbuffer(FB, gl.DEPTH_ATTACHMENT, gl.RENDERBUFFER, z); }
    cull(aux, V, cls, { thr: .8, min: .5, box: 3 }); gl.bindFramebuffer(FB, pk); gl.viewport(0, 0, 1, 1); gl.depthMask(true); gl.enable(gl.DEPTH_TEST); gl.disable(gl.BLEND); gl.clearBufferuiv(gl.COLOR, 0, zeroU); gl.clearBufferfv(gl.DEPTH, 0, one); pass(aux, [0, 1], geo('pick'), V); gl.disable(gl.DEPTH_TEST); gl.readPixels(0, 0, 1, 1, gl.RGBA_INTEGER, gl.UNSIGNED_INT, buf); return buf[0] ? { i: buf[0] - 1, p: [bf[1], bf[2], bf[3]] } : null; }
  // — уменьшенная карта номеров и глубин для подписей —
  let mp = null; function map(V, w, ps = [0, 1]) { const h = Math.max(1, Math.round(w * H / W)); if (!mp || mp.w !== w || mp.h !== h) { if (mp) { gl.deleteTexture(mp.t); gl.deleteFramebuffer(mp.f); } const t = gl.createTexture(); gl.activeTexture(gl.TEXTURE0); gl.bindTexture(T2, t); gl.texImage2D(T2, 0, gl.RGBA32UI, w, h, 0, gl.RGBA_INTEGER, gl.UNSIGNED_INT, null); param(gl.NEAREST); mp = { w, h, t, f: fbo([t]), a: new Uint32Array(w * h * 4) }; mp.z = new Float32Array(mp.a.buffer); }
    clearG(R, W, H); pass(main, ps, geo('g'), V); gl.disable(gl.DEPTH_TEST); gl.bindFramebuffer(FB, mp.f); gl.viewport(0, 0, w, h); gl.disable(gl.BLEND); const P = quad('map' + (cut ? 'c' : ''), (d) => RF(d)); common(P, R, V, W, H); gl.uniform2f(P.u.uQ, W / w, H / h); full(); gl.readPixels(0, 0, w, h, gl.RGBA_INTEGER, gl.UNSIGNED_INT, mp.a); return mp; }
  return { gl, stat, init, chunk, calls, cull, size, frame, pick, map, skyNew, skyStep, skyTime, sky, main, sel, hov, pages, multi: !!MD, setCut(c) { cut = c; }, setTheme(t) { theme = t; }, instances() { tI.up(MI, NI * 3); }, states(a) { tS.up(a, NI); }, stateSize: () => tS.size(NI), get w() { return W; }, get h() { return H; } };
}

// ═════════════ камера ═════════════
const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]], dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2], add = (a, b, k = 1) => [a[0] + b[0] * k, a[1] + b[1] * k, a[2] + b[2] * k];
const CAM = { t: [-2200, 0, 1300], az: 38, el: 20, d: 16000, fov: 26, ortho: false }, SC = { c: [0, 0, 1000], r: 5000, fit: 16000 };
const DIRS = [['Общий', 38, 16], ['Справа ¾', -38, 16], ['Сзади ¾', 142, 18], ['Спереди', 0, 0], ['Сзади', 180, 0], ['Сверху', 90, 90], ['Слева', 90, 0], ['Справа', -90, 0], ['Снизу', 90, -90]];
/* вид сверху и снизу: на широком экране автобус лежит передом влево, как на виде слева, на высоком (телефон) — передом вверх */
const tall = (e, az) => Math.abs(e) === 90 && STAGE.h > STAGE.w * 1.15 ? (e > 0 ? 180 : 0) : az;
const axes = (az = CAM.az, e = CAM.el) => { const a = az * RAD, q = e * RAD, B = [Math.cos(q) * Math.cos(a), Math.cos(q) * Math.sin(a), Math.sin(q)], R = [-Math.sin(a), Math.cos(a), 0]; return { R, B, U: cross(B, R) }; };
/* параметры кадра: матрица, плоскости отсечения, масштаб. jx, jy — сдвиг в долях пикселя; pick — [x,y] пикселя для кадра 1×1 */
function view(w, h, jx = 0, jy = 0, pick = null) {
  const { R, U, B } = axes(), ty = Math.tan(CAM.fov * RAD / 2) * (CAM.ortho ? CAM.d : 1), tx = ty * w / h, F = [-B[0], -B[1], -B[2]], back = CAM.ortho ? CAM.d + SC.r * 2 + 100 : CAM.d, eye = add(CAM.t, B, back), zc = dot(add(SC.c, eye, -1), F);
  const near = CAM.ortho ? Math.max(zc - SC.r * 1.02, 1) : Math.max(zc - SC.r * 1.02, CAM.d * .02, .5), far = Math.max(zc + SC.r * 1.02, near * 1.01 + 1), nx = jx * 2 / w, ny = jy * 2 / h, m = new Float32Array(16);
  const rows = [R, U, B].map((v) => [...v, -dot(v, eye)]), P = CAM.ortho ? [[1 / tx, 0, 0, nx], [0, 1 / ty, 0, ny], [0, 0, -2 / (far - near), -(far + near) / (far - near)], [0, 0, 0, 1]] : [[1 / tx, 0, -nx, 0], [0, 1 / ty, -ny, 0], [0, 0, -(far + near) / (far - near), -2 * far * near / (far - near)], [0, 0, -1, 0]];
  const M = P.map((p) => [0, 1, 2, 3].map((c) => p[0] * rows[0][c] + p[1] * rows[1][c] + p[2] * rows[2][c] + (c === 3 ? p[3] : 0))); let x0 = -1, x1 = 1, y0 = -1, y1 = 1;
  if (pick) { const cx_ = (pick[0] + .5) / w * 2 - 1, cy_ = 1 - (pick[1] + .5) / h * 2; for (let c = 0; c < 4; c++) { M[0][c] = (M[0][c] - cx_ * M[3][c]) * w; M[1][c] = (M[1][c] - cy_ * M[3][c]) * h; } x0 = cx_ - 1 / w; x1 = cx_ + 1 / w; y0 = cy_ - 1 / h; y1 = cy_ + 1 / h; }
  for (let r = 0; r < 4; r++) for (let c = 0; c < 4; c++) m[c * 4 + r] = M[r][c]; const pl = [];
  const plane = (n, off) => { const l = Math.hypot(...n); pl.push(n[0] / l, n[1] / l, n[2] / l, (off - dot(n, eye)) / l); };
  if (CAM.ortho) { const N = (v) => [-v[0], -v[1], -v[2]]; plane(R, -x0 * tx); plane(N(R), x1 * tx); plane(U, -y0 * ty); plane(N(U), y1 * ty); } else { plane(add(R, F, -x0 * tx), 0); plane(add([-R[0], -R[1], -R[2]], F, x1 * tx), 0); plane(add(U, F, -y0 * ty), 0); plane(add([-U[0], -U[1], -U[2]], F, y1 * ty), 0); } plane(F, -near);
  return { vp: m, eye: new Float32Array(eye), fwd: new Float32Array(F), R, U, B, tx, ty, near, far, jx: nx, jy: ny, ortho: CAM.ortho, k: h / 2 / ty, planes: pl, basis: new Float32Array([...R, ...U, ...B]), w, h };
}
const toScreen = (V, p) => { const m = V.vp, w = m[3] * p[0] + m[7] * p[1] + m[11] * p[2] + m[15]; return [((m[0] * p[0] + m[4] * p[1] + m[8] * p[2] + m[12]) / w + 1) / 2 * V.w, (1 - (m[1] * p[0] + m[5] * p[1] + m[9] * p[2] + m[13]) / w) / 2 * V.h, w]; };
/* точка на луче пикселя (x, y) на глубине z от глаза */
const unproject = (V, x, y, z) => { const a = (x / V.w * 2 - 1) * V.tx * (V.ortho ? 1 : z), b = (1 - y / V.h * 2) * V.ty * (V.ortho ? 1 : z); return add(add(add(V.eye, V.R, a), V.U, b), V.B, -z); };
/* камера, вписывающая отобранные экземпляры, при взгляде с азимутом az и высотой e. Мелкие детали берутся шаром, крупные — углами коробки */
function fitCam(use, az, e, pad = 1.06) {
  const g = tweens.has('cam') ? T.goal : CAM; if (az === undefined) az = g.az; if (e === undefined) e = g.el;                                        // камера ещё летит — считать от того направления, куда она прилетит
  const { R, U, B } = axes(az, e), P = [], lo = [1e9, 1e9, 1e9], hi = [-1e9, -1e9, -1e9];
  const put = (x, y, z, r) => { const q = [x * R[0] + y * R[1] + z * R[2], x * U[0] + y * U[1] + z * U[2], x * B[0] + y * B[1] + z * B[2]]; for (let k = 0; k < 3; k++) { if (q[k] - r < lo[k]) lo[k] = q[k] - r; if (q[k] + r > hi[k]) hi[k] = q[k] + r; } P.push(q[0], q[1], q[2], r); };
  for (let i = 0; i < NI; i++) if (use(i)) { if (cr[i] < 200) put(cx[i], cy[i], cz[i], cr[i] * .8); else corners((k) => k === i, (x, y, z) => put(x, y, z, 0), i); } if (!P.length) return null;
  const top = S.iso && STAGE.w < 700 ? Math.min($('#note').offsetHeight + 12, STAGE.h * .25) : 0, ty0 = Math.tan(CAM.fov * RAD / 2), ty = ty0 / pad * (1 - top / STAGE.h), tx = ty0 / pad * STAGE.w / Math.max(1, STAGE.h), c = lo.map((v, k) => (v + hi[k]) / 2); let sx = c[0], sy = c[1], d = 1;   // top — место под заголовком рисунка на телефоне
  for (let it = 0; ; it++) { let x0 = 1e9, x1 = -1e9, y0 = 1e9, y1 = -1e9; d = 1;
    for (let i = 0; i < P.length; i += 4) { const z = CAM.ortho ? 0 : P[i + 2] - c[2], r = P[i + 3]; d = Math.max(d, (Math.abs(P[i] - sx) + r) / tx + z, (Math.abs(P[i + 1] - sy) + r) / ty + z); } if (it === 5) break;
    for (let i = 0; i < P.length; i += 4) { const q = d - (CAM.ortho ? 0 : P[i + 2] - c[2]), r = P[i + 3], x = P[i] - sx, y = P[i + 1] - sy; if ((x - r) / q < x0) x0 = (x - r) / q; if ((x + r) / q > x1) x1 = (x + r) / q; if ((y - r) / q < y0) y0 = (y - r) / q; if ((y + r) / q > y1) y1 = (y + r) / q; } sx += (x0 + x1) / 2 * d; sy += (y0 + y1) / 2 * d; }
  d = Math.max(d, Math.hypot(hi[0] - lo[0], hi[1] - lo[1], hi[2] - lo[2]) * .2, 12); sy += top / STAGE.h * ty0 * d; const t = [0, 1, 2].map((k) => R[k] * sx + U[k] * sy + B[k] * c[2]); return { t, az, el: e, d };
}

// ═════════════ состояние и кадры ═════════════
const S = { mode: 'solid', cur: 0, iso: null, row: -1, asm: -1, key: -1, sel: -1, same: null, hovI: -1, hovR: -1, hovL: null, labels: 1, ctx: false, grid: true, edge: true, shade: true, sep: 0, cut: null, hid: new Set(), thin: new Set(), hidP: new Set(), thinP: new Set(), open: new Set(), focus: 0, ready: false };
// выбрано: row — строка; asm — одна из её деталей (−1 — все); key — часть сборки по имени (−1 — вся сборка); sel — часть, по которой щёлкнули. hid, thin — скрытые и прозрачные строки, hidP, thinP — то же для частей; open — разобранные сборки
// focus: выбранную деталь закрывали другие — прозрачно всё, кроме её рисунка (1), кроме неё самой (2), кроме выбранной части (3)
const inSel = (i) => S.sel >= 0 ? i === S.sel : iRow[i] === S.row && (S.asm < 0 || iAsm[i] === S.asm) && (S.key < 0 || iKey[i] === S.key), selIdx = () => { const L = []; if (S.row >= 0) for (let i = rFrom[S.row], e = i + rCnt[S.row]; i < e; i++) if (inSel(i)) L.push(i); return L; };
const keepSel = () => { const q = [S.row, S.asm, S.key, S.sel]; return () => { [S.row, S.asm, S.key, S.sel] = q; }; };
const STAGE = { w: 100, h: 100, dpr: 1 }; let G, cv, ov, ox; let cls, clsSel, clsHov, stBits;
const D = { cam: true, lists: true, marks: true, over: true, sky: true, n: 0, moving: 0, k: 1, q: 1, idle: 0, raf: 0, last: 0, slow: 16, best: 16, held: 0, gpu: 9, old: true, stir: -1e9 }, tweens = new Map();          // gpu — миллисекунд на карту теней; old — карты устарели
const ACC = TOUCH ? 10 : 24;
const wake = () => { if (!D.raf) D.raf = requestAnimationFrame(tick); };
const dirty = (what = 'cam') => { D[what] = true; if (what === 'cam' || what === 'lists') LAB.need = true; if (what !== 'over') D.n = 0; wake(); };
const stirred = () => { D.moving = performance.now(); };
/* плавное изменение: name — чтобы новое движение отменяло прежнее */
function tween(name, ms, fn, done) { if (CALM || ms <= 0) { tweens.delete(name); fn(1); done && done(); return; } tweens.set(name, { t0: performance.now(), ms, fn, done }); wake(); }
const ease = (t) => t < .5 ? 4 * t * t * t : 1 - Math.pow(-2 * t + 2, 3) / 2;
function goCam(c, ms = 520) {
  if (!c) return; T.goal = { az: c.az, el: c.el }; const a = { ...CAM, t: [...CAM.t] }; let da = ((c.az - a.az) % 360 + 540) % 360 - 180; if (Math.abs(c.el) > 89 || Math.abs(a.el) > 89 && Math.abs(da) > 179) da = c.az - a.az;
  tween('cam', ms, (t) => { const e = ease(t); CAM.az = a.az + da * e; CAM.el = lerp(a.el, c.el, e); CAM.d = Math.exp(lerp(Math.log(a.d), Math.log(c.d), e)); for (let k = 0; k < 3; k++) CAM.t[k] = lerp(a.t[k], c.t[k], e); if (t >= 1) CAM.az = ((CAM.az % 360) + 540) % 360 - 180; stirred(); dirty(); }, () => { if (T.refit) { T.refit = false; if (T.auto) goCam(fitCam(shown(), undefined, undefined, padOf()), 240); } });
}
/* классы экземпляров: 0 — скрыт, 1 — обычный, 2 — прозрачный */
function visibility() {
  const I = S.iso, own = S.focus && S.row >= 0 ? ROWS.fig[S.row] : 0, around = I && (S.ctx || I.ctx), hull = around && [...FIG.values()].some((f) => f.shell && f.inst && f.on && f.n !== I.f);           // вокруг — прозрачный кузов; пока его нет, прозрачно всё остальное
  for (let i = 0; i < NI; i++) {
    const f = iFig[i], r = iRow[i], F = FIG.get(f); let c = 0;
    if (I ? (I.f ? f === I.f : I.pcs ? I.pcs.has(i) : I.rows.has(r)) : F.on) c = S.thin.has(r) || S.thinP.has(i) || !I && (F.thin || S.mode === 'xray' && F.shell && S.cur !== f) ? 2 : 1; else if (around && F.on && (F.shell || !hull)) c = 2;
    if (c === 1 && own && (S.focus === 1 ? f !== own : S.focus === 2 ? r !== S.row || S.asm >= 0 && iAsm[i] !== S.asm : !inSel(i))) c = 2; cls[i] = S.hid.has(r) || S.hidP.has(i) ? 0 : c;
  }
  D.sky = true; scope(); marks();
}
/* габариты того, что на экране: lo, hi — всё видимое, slo, shi — только непрозрачное (оно отбрасывает тени) */
function scope() {
  const lo = [1e9, 1e9, 1e9], hi = [-1e9, -1e9, -1e9], sl = [...lo], sh = [...hi];
  for (let i = 0; i < NI; i++) { const c = cls[i]; if (!c) continue; const a = i * 12, b = iPart[i] * 6, hx = (pBox[b + 3] - pBox[b]) / 2, hy = (pBox[b + 4] - pBox[b + 1]) / 2, hz = (pBox[b + 5] - pBox[b + 2]) / 2;
    for (let k = 0; k < 3; k++) { const r = a + k * 4, m = k === 0 ? cx[i] : k === 1 ? cy[i] : cz[i], e = Math.abs(MI[r]) * hx + Math.abs(MI[r + 1]) * hy + Math.abs(MI[r + 2]) * hz, p = m - e, q = m + e; if (p < lo[k]) lo[k] = p; if (q > hi[k]) hi[k] = q; if (c === 1) { if (p < sl[k]) sl[k] = p; if (q > sh[k]) sh[k] = q; } } }
  if (lo[0] < hi[0]) { SC.lo = lo; SC.hi = hi; SC.c = lo.map((v, k) => (v + hi[k]) / 2); SC.r = Math.hypot(...lo.map((v, k) => hi[k] - v)) / 2 + 5; } SC.slo = sl[0] < sh[0] ? sl : null; SC.shi = sh; dirty('lists');
}
function marks() {
  D.raw = false; clsSel.fill(0); clsHov.fill(0); stBits.fill(0); const row = (r, a, v, b) => { for (let i = rFrom[r], e = i + rCnt[r]; i < e; i++) { a[i] = v; stBits[i] |= b; } };
  if (S.same) for (const r of S.same) row(r, clsSel, 1, 1); else if (S.row >= 0) { const one = S.asm >= 0 || S.key >= 0; for (let i = rFrom[S.row], e = i + rCnt[S.row]; i < e; i++) if (inSel(i)) { const raw = S.key < 0 && (S.open.has(iAsm[i]) || aFig[iAsm[i]].to > 1) && parts(iAsm[i]) > 1; clsSel[i] = 1; stBits[i] |= raw ? 8 : 1; if (raw) D.raw = true; } else if (one) stBits[i] |= 4; }
  if (S.iso && S.iso.place) { const f = FIG.get(S.iso.f); if (f.box && f.box.r < 1300) for (const r of f.rows) row(r, stBits, 2, 2); }          // узел на своём месте в машине — подкрасить, чтобы сразу нашёлся
  if (S.hovR >= 0) row(S.hovR, clsHov, 1, 2); else if (S.hovL) for (const i of S.hovL) { clsHov[i] = 1; stBits[i] |= 2; } else if (S.hovI >= 0) { clsHov[S.hovI] = 1; stBits[S.hovI] |= 2; }
  if (S.iso) for (let i = 0; i < NI; i++) if (!cls[i]) clsSel[i] = clsHov[i] = 0; dirty('marks');
}
/* применить отложенный разнос прямо сейчас */
function settle() { if (D.place) { D.place = false; place(); G.instances(); scope(); } }
let FRAMEV = null;
function tick(now) {
  D.raf = 0; if (!G || !S.ready) return; for (const [n, t] of [...tweens]) { const q = Math.min(1, (now - t.t0) / t.ms); if (q >= 1) tweens.delete(n); t.fn(Math.max(0, q)); if (q >= 1 && t.done) t.done(); }
  settle(); if (D.marks) G.states(stBits);
  const move = now - D.moving < 140 || tweens.size > 0;
  // качество в движении подстраивается под скорость видеокарты: сначала грубее детали (время кадра почти целиком уходит на треугольники), потом ниже разрешение
  const dt = now - D.last; D.last = now; if (move && dt < 400) { D.slow = lerp(D.slow, dt, .15); D.best = Math.min(D.best * 1.002, clamp(dt, 4, 21)); if (D.slow > Math.max(19, D.best * 1.17)) { if (D.q < 3) D.q *= 1.05; else D.k = Math.max(.5, D.k * .95); D.held = now; } else if (now - D.held > 700) { if (D.k < 1) D.k = Math.min(1, D.k * 1.01); else D.q = Math.max(1, D.q * .995); } }
  const k = move && D.k < .95 ? D.k : 1, w = G.w, h = G.h; if (D.kWas !== k) { D.kWas = k; D.n = 0; }
  // тени: при смене состава деталей — сразу все карты, при разносе и срезе — понемногу, чтобы движение оставалось плавным
  // слабая видеокарта за разносом не успевает — на это время тени убираются и возвращаются, когда всё остановилось
  const quick = D.gpu < 5; if (D.lists) { D.old = true; if (move) D.stir = now; } const live = S.shade && (quick || !move || now - D.stir > 200); if (!live) D.sky = true;
  if (live && D.old) { D.old = false; G.skyNew(SC.slo, SC.shi, cls, D.sky); if (D.sky) { D.sky = false; G.skyStep(quick ? SKY.n : 3); } }
  const wait = live && G.skyStep((move || !T.loaded ? 1 : 2) * (quick ? 2 : 1)); if (wait) D.n = 0; else if (live && !move && D.n > 0 && D.n < ACC) G.skyStep(quick ? 2 : 1, D.n);
  if (D.cam || D.lists || D.marks || D.mv !== move) { const V = view(w, h), q = (move ? 1.7 * D.q : 1) / k, o = { thr: .75 * q, thrM: move && !quick ? .8 * q : 0, thr3: (move ? .65 : .45) * q, min: 1.1 * q, box: 5 * q }; G.cull(G.main, V, cls, o); const o2 = { ...o, min: 0, box: 1.5 }; G.cull(G.sel, V, clsSel, o2); G.cull(G.hov, V, clsHov, o2); D.n = 0; D.cam = D.lists = D.marks = false; D.mv = move; D.over = true; }
  if (D.n < ACC && (!move || D.n < 1)) { const j = D.n ? [halton(D.n, 2) - .5, halton(D.n, 3) - .5] : [0, 0]; FRAMEV = view(w, h, ...j); const road = !S.iso || S.iso.place, fc = S.focus && T.fc, near = fc ? dot(add(fc.c, FRAMEV.eye, -1), FRAMEV.fwd) - fc.r * 1.3 : 0; G.frame(FRAMEV, k, D.n, { dpr: STAGE.dpr, edge: S.edge, grid: S.grid && road, ground: road, near, gz: SC.lo ? Math.min(0, SC.lo[2]) : 0, shade: live, ao: 40, aoN: move ? 7 : 11, acc: !move, raw: D.raw }); D.n++; if (D.n === 1) { cube(); } }
  if (D.over) { D.over = false; overlay(view(w, h)); }
  if (move) { D.idle = now; wake(); } else { if (LAB.need && D.n > 1) { LAB.need = false; labels(); overlay(view(w, h)); } if (D.n < ACC || wait) wake(); }
}
const visible = (i) => cls[i] === 1, anyVisible = (i) => cls[i] > 0, shown = () => S.iso && !S.iso.place && !S.same || !S.iso && S.mode !== 'xray' ? visible : anyVisible;      // что вписывать в экран
const padOf = () => !S.iso ? 1.06 : S.iso.f && !S.iso.place ? 1.14 : S.iso.rows && !S.same ? 1.5 : 1.06;
const fit = (use, az, e, ms) => { settle(); const c = fitCam(use || shown(), az, e, use ? 1.06 : padOf()); if (c && !use) { SC.fit = c.d; T.auto = true; } goCam(c, ms); };
/* пока человек сам не приблизил и не сдвинул модель, при разносе она остаётся вписанной в экран */
const follow = () => { if (!T.auto) return; settle(); const c = fitCam(shown(), undefined, undefined, padOf()); if (c) { tweens.delete('cam'); CAM.az = c.az; CAM.el = c.el; CAM.t = c.t; CAM.d = SC.fit = c.d; } };
function resize() {
  const r = $('#stage').getBoundingClientRect(); let q = Math.min(window.devicePixelRatio || 1, 2); const w = Math.max(40, r.width), h = Math.max(40, r.height); if (w * h * q * q > 5e6) q = Math.sqrt(5e6 / w / h); STAGE.w = w; STAGE.h = h; STAGE.dpr = q;
  G.size(Math.round(w * q), Math.round(h * q)); ov.width = Math.round(w * q); ov.height = Math.round(h * q); LAB.need = true; dirty(); cubeFaces(); if (S.ready && T.auto) { if (tweens.has('cam')) T.refit = true; else follow(); }      // размер окна или шторки изменился — модель остаётся вписанной
}

// ═════════════ подписи позиций, масштабная линейка ═════════════
const LAB = { need: false, L: [], dots: [] }, fontOf = () => STAGE.w < 520 ? 10.5 : TOUCH ? 12 : 11;
function css(v) { return getComputedStyle(document.documentElement).getPropertyValue(v).trim(); }
/* расставить номера позиций: якорь — видимый пиксель детали, ближайший к центру её видимой части; место — только свободное поле вокруг модели.
   S.labels: 1 — основные (самые заметные детали, модель номерами не закрывается), 2 — все, 0 — без номеров */
function labels() {
  const prev = new Map(LAB.L.map((l) => [l.t, l])); LAB.L = []; const f = S.iso && !S.iso.place && S.iso.f; if (!f || !S.labels) return; const V = view(G.w, G.h), m = G.map(V, Math.min(560, Math.round(STAGE.w))), { w, h, a, z } = m, n = w * h, best = new Map(), cn = new Int32Array(NI), sx = new Float64Array(NI), sy = new Float64Array(NI);
  for (let p = 0, y = 0; y < h; y++) for (let x = 0; x < w; x++, p += 4) { const i = a[p] - 1; if (i >= 0) { cn[i]++; sx[i] += x; sy[i] += y; } }
  for (let i = 0; i < NI; i++) if (cn[i] && iFig[i] === f) { const t = ROWS.pos[iRow[i]]; if (!t || /^[-–—]$/.test(t)) continue; const b = best.get(t); if (b === undefined || cn[i] > cn[b]) best.set(t, i); }
  const at = new Map([...best.values()].map((i) => [i, { d: 1e9 }])), I = new Int32Array((w + 1) * (h + 1));
  for (let y = 0, p = 0; y < h; y++) { let s = 0; for (let x = 0; x < w; x++, p += 4) { const i = a[p] - 1; if (i >= 0) { s++; const q = at.get(i); if (q) { const d = (x - sx[i] / cn[i]) ** 2 + (y - sy[i] / cn[i]) ** 2; if (d < q.d) { q.d = d; q.x = x; q.y = y; q.z = z[p + 1]; } } } I[(y + 1) * (w + 1) + x + 1] = I[y * (w + 1) + x + 1] + s; } }
  const occ = (x0, y0, x1, y1) => { x0 = clamp(x0 | 0, 0, w); x1 = clamp(x1 | 0, 0, w); y0 = clamp(y0 | 0, 0, h); y1 = clamp(y1 | 0, 0, h); return (I[y1 * (w + 1) + x1] - I[y0 * (w + 1) + x1] - I[y1 * (w + 1) + x0] + I[y0 * (w + 1) + x0]) / Math.max(1, (x1 - x0) * (y1 - y0)); };
  const K = w / STAGE.w, c0 = [STAGE.w / 2, STAGE.h / 2], put = [], fs = fontOf(), sr = $('#stage').getBoundingClientRect(), keep = [['#note', 5], ['#cube', 14], ['#nav', 4]].map(([q, m]) => [$(q).getBoundingClientRect(), m]).filter(([r]) => r.width).map(([r, m]) => [r.left - sr.left - m, r.top - sr.top - m, r.right - sr.left + m, r.bottom - sr.top + m]); keep.push([0, STAGE.h - 40, 170, STAGE.h]); ox.font = `600 ${fs}px ${css('--f')}`;
  const cur = S.row >= 0 ? ROWS.pos[S.row] : '', full = S.labels === 2, cap = full ? Math.max(24, STAGE.w * STAGE.h / 5000) : clamp(Math.round(STAGE.w * STAGE.h / 42000), 8, 18), RR = full ? [18, 28, 40, 56, 80, 112, 150, 200] : [18, 28, 40, 56, 76, 100, 130, 165, 205, 250, 300, 360];      // остальные номера появятся при приближении или по кнопке «Все номера»
  for (const [t, i] of [...best].sort((p, q) => (q[0] === cur) - (p[0] === cur) || cn[q[1]] - cn[p[1]]).slice(0, cap)) {
    const q = at.get(i), X = (q.x + .5) / K, Y = STAGE.h - (q.y + .5) / K, bw = Math.max(15, ox.measureText(t).width + 6), bh = fs + 4, o0 = Math.atan2(Y - c0[1], X - c0[0]), pv = prev.get(t); let bb = null;
    for (const r of RR) for (let e = 0; e < 16; e++) { const an = e * Math.PI / 8 + .19, x = X + r * 1.15 * Math.cos(an), y = Y + r * Math.sin(an), B = [x - bw / 2, y - bh / 2, x + bw / 2, y + bh / 2]; if (B[0] < 4 || B[1] < 4 || B[2] > STAGE.w - 4 || B[3] > STAGE.h - 4 || keep.some((k) => B[0] < k[2] && B[2] > k[0] && B[1] < k[3] && B[3] > k[1])) continue; const oc = occ((B[0] - 3) * K, h - (B[3] + 3) * K, (B[2] + 3) * K, h - (B[1] - 3) * K); if (!full && oc > .03 && t !== cur) continue; let s = r / (full ? 90 : 170) + (1 - Math.cos(an - o0)) * .45 + oc * 7; if (pv) s += Math.min(1.2, Math.hypot(x - X - pv.dx, y - Y - pv.dy) / 90); for (const c of put) if (B[0] < c[2] + 3 && B[2] > c[0] - 3 && B[1] < c[3] + 3 && B[3] > c[1] - 3) s += 9; if (!bb || s < bb.s) bb = { s, x, y, B }; }
    if (!bb || bb.s > 8.5) continue; put.push(bb.B); LAB.L.push({ t, r: iRow[i], p: unproject(V, (q.x + .5) / w * V.w, (1 - (q.y + .5) / h) * V.h, q.z), dx: bb.x - X, dy: bb.y - Y, w: bw, h: bh });
  }
}
function overlay(V) {
  const q = STAGE.dpr, c = ox; c.setTransform(q, 0, 0, q, 0, 0); c.clearRect(0, 0, STAGE.w, STAGE.h); const ink = css('--ink'), pan = css('--panel'), acc = css('--acc'), line = css('--ink2'), fs = fontOf(); c.font = `600 ${fs}px ${css('--f')}`; c.textAlign = 'center'; c.textBaseline = 'middle'; const hot = S.hovR >= 0 ? S.hovR : S.hovI >= 0 ? iRow[S.hovI] : -1;
  if (S.labels && S.iso && S.iso.f && !S.iso.place) {
    const is = (l) => ROWS.pos[l.r] === (S.row >= 0 && ROWS.fig[S.row] === S.iso.f ? ROWS.pos[S.row] : 0) || hot >= 0 && ROWS.fig[hot] === S.iso.f && ROWS.pos[l.r] === ROWS.pos[hot];
    // пока модель вращают, номера гаснут и не мешают смотреть; остаётся только выбранный
    const Q = LAB.L.filter((l) => !D.mv || is(l)).map((l) => { const s = toScreen(V, l.p); l.x = s[0] / q; l.y = s[1] / q; return l; }).filter((l) => l.x > -20 && l.y > -20 && l.x < STAGE.w + 20 && l.y < STAGE.h + 20);
    for (const on of [false, true]) { c.strokeStyle = c.fillStyle = on ? acc : line; c.lineWidth = on ? 1.2 : .8; for (const l of Q) if (is(l) === on) { c.globalAlpha = on ? 1 : .5; c.beginPath(); c.moveTo(l.x, l.y); c.lineTo(l.x + l.dx, l.y + l.dy); c.stroke(); c.globalAlpha = on ? 1 : .8; c.beginPath(); c.arc(l.x, l.y, on ? 2.6 : 1.5, 0, 7); c.fill(); } } c.globalAlpha = 1;
    for (const l of Q) { const on = is(l), x = l.x + l.dx, y = l.y + l.dy; l.bx = x; l.by = y; c.beginPath(); c.roundRect ? c.roundRect(x - l.w / 2, y - l.h / 2, l.w, l.h, 3) : c.rect(x - l.w / 2, y - l.h / 2, l.w, l.h); c.fillStyle = on ? acc : pan; c.globalAlpha = on ? 1 : .82; c.fill(); c.globalAlpha = 1; c.fillStyle = on ? '#fff' : ink; c.fillText(l.t, x, y + .5); }
  }
  // выбранное, которое издалека не разглядеть, — обвести кружком
  LAB.dots = []; c.strokeStyle = acc; c.lineWidth = 1.6; for (let i = 0; i < NI && LAB.dots.length < 500; i++) if (cls[i] && (clsSel[i] || clsHov[i])) {
    let p = [cx[i], cy[i], cz[i]], r = cr[i]; const a = iAsm[i]; if (clsSel[i] && S.key < 0 && S.sel < 0 && parts(a) > 1) { i = aFrom[a + 1] - 1; const lo = [1e9, 1e9, 1e9], hi = [-1e9, -1e9, -1e9]; for (let j = aFrom[a]; j <= i; j++) [cx[j], cy[j], cz[j]].forEach((v, k) => { lo[k] = Math.min(lo[k], v - cr[j]); hi[k] = Math.max(hi[k], v + cr[j]); }); p = lo.map((v, k) => (v + hi[k]) / 2); r = Math.hypot(hi[0] - lo[0], hi[1] - lo[1], hi[2] - lo[2]) / 3; }          // у сборки — один кружок на все части
    const s = toScreen(V, p), x = s[0] / q, y = s[1] / q; if (s[2] <= 0 || r * V.k / (V.ortho ? 1 : s[2]) / q > 4.5) continue; if (clsSel[i]) LAB.dots.push([i, x, y]); c.beginPath(); c.arc(x, y, 8, 0, 7); c.stroke(); }
  const mm = CAM.ortho ? 1 / V.k * q : CAM.d / V.k * q, want = Math.min(150, STAGE.w * .28) * mm, e = 10 ** Math.floor(Math.log10(want)), L = [5, 2, 1].map((x) => x * e).find((x) => x <= want) || e, px = L / mm, y0 = STAGE.h - 14; c.strokeStyle = c.fillStyle = line; c.lineWidth = 1.5; c.beginPath(); c.moveTo(14, y0 - 5); c.lineTo(14, y0); c.lineTo(14 + px, y0); c.lineTo(14 + px, y0 - 5); c.stroke(); c.textAlign = 'left'; c.font = `12px ${css('--f')}`; c.fillText(L >= 1000 ? `${L / 1000} м` : `${L} мм`.replace('.', ','), 19, y0 - 10);
}
/* кубик ракурсов повторяет поворот камеры */
let cubeEl; const CUBE = [];
/* грани кубика; верх и низ подписаны так, чтобы читались в своём ракурсе */
function cubeFaces() { const h = $('#cube').offsetWidth / 2, up = STAGE.h > STAGE.w * 1.15; for (const [b, n, u] of CUBE) { const v = n[2] ? (up ? [1, 0, 0] : [0, -n[2], 0]) : u, r = cross(v, n); b.style.transform = `matrix3d(${[...r, 0, ...v.map((x) => -x), 0, ...n, 0, ...n.map((x) => x * h), 1].join()})`; } }
function cube() { const { R, U, B } = axes(); cubeEl.style.transform = `matrix3d(${[0, 1, 2].map((k) => [R[k], -U[k], B[k], 0].map((x) => +x.toFixed(5)).join()).join()},0,0,0,1)`; }

// ═════════════ интерфейс ═════════════
const SVG = { eye: '<svg viewBox="0 0 20 20"><path class="o" d="M1.8 10S5 4.5 10 4.5 18.2 10 18.2 10 15 15.5 10 15.5 1.8 10 1.8 10z"/><circle class="o" cx="10" cy="10" r="2.4"/><path class="x" d="M4 16 16 4"/></svg>', chev: '<svg viewBox="0 0 14 14"><path d="M5 3l4 4-4 4"/></svg>', close: '<svg viewBox="0 0 20 20"><path d="M4 4l12 12M16 4 4 16"/></svg>', zoom: '<svg viewBox="0 0 20 20"><circle cx="8.5" cy="8.5" r="5.5"/><path d="M12.7 12.7 17 17M6.2 8.5h4.6M8.5 6.2v4.6"/></svg>', solo: '<svg viewBox="0 0 20 20"><circle cx="10" cy="10" r="7.6" stroke-dasharray="2.6 2.17"/><rect x="6.7" y="6.7" width="6.6" height="6.6" rx="1.2" class="fill"/></svg>', hide: '<svg viewBox="0 0 20 20"><path d="M1.8 10S5 4.5 10 4.5 18.2 10 18.2 10 15 15.5 10 15.5 1.8 10 1.8 10z"/><path d="M4 16 16 4"/></svg>', show: '<svg viewBox="0 0 20 20"><path d="M1.8 10S5 4.5 10 4.5 18.2 10 18.2 10 15 15.5 10 15.5 1.8 10 1.8 10z"/><circle cx="10" cy="10" r="2.4"/></svg>', thin: '<svg viewBox="0 0 20 20"><rect x="3" y="3" width="10" height="10" rx="1.6"/><path d="M13 7h4v10H7v-4" stroke-dasharray="2.4 2"/></svg>', same: '<svg viewBox="0 0 20 20"><circle cx="6" cy="6" r="2.8"/><circle cx="14" cy="6" r="2.8"/><circle cx="6" cy="14" r="2.8"/><circle cx="14" cy="14" r="2.8"/></svg>', place: '<svg viewBox="0 0 20 20"><path d="M2 14V7q0-2 2-2h12q2 0 2 2v7M2 14h2M8 14h4M16 14h2"/><circle cx="6" cy="14" r="2"/><circle cx="14" cy="14" r="2"/></svg>', prev: '<svg viewBox="0 0 20 20"><path d="M12 4l-6 6 6 6"/></svg>', next: '<svg viewBox="0 0 20 20"><path d="M8 4l6 6-6 6"/></svg>' };
const ico = (k) => { const t = document.createElement('template'); t.innerHTML = SVG[k]; return t.content.firstChild; };
const btn = (cls, text, click, at) => el('button', { type: 'button', cls, on: { click }, ...at }, text);
/* кнопка-значок с подписью; on — нажата ли (undefined — обычная кнопка) */
const tool = (k, text, click, on, title, n) => el('button', { type: 'button', cls: 'tl', title, 'aria-pressed': on === undefined ? null : String(!!on), on: { click } }, el('span', { cls: 'i' }, ico(k), n ? el('b', { cls: 'num' }, num(n)) : null), el('span', {}, text));
const pct = (v) => `${Math.round(v * 100)} %`, setR = (e, v) => { e.value = v; e.style.setProperty('--v', `${(v - e.min) / (e.max - e.min) * 100}%`); }, unit = (n) => `${num(n)} шт.`;
const figT = (n) => `Рис. ${n}. ${FIG.get(n).t}`, kg = (w) => w >= 1 ? `${w.toLocaleString('ru-RU', { maximumSignificantDigits: 3 })} кг` : w >= .001 ? `${(w * 1000).toLocaleString('ru-RU', { maximumSignificantDigits: 3 })} г` : 'меньше 1 г';
const mqD = matchMedia('(max-width:1180px)'), mqS = matchMedia('(max-width:960px) and (min-height:501px),(max-width:520px)'), DRAWER = () => mqD.matches, SHEET = () => mqS.matches;                 // когда дерево и карточка сворачиваются (те же условия в style.css)
const T = { filter: 'all', figN: 0, tr: new Map(), hv: [], say: 0, clk: 0, long: false, cardR: -1, exW: 'sep', exG: 0, sep: 0, auto: true, sheet: 0 };          // exW — чем управляет «Разнести»: узлы (sep) или детали (exG)

// — строки каталога: сколько построено —
const total = (L) => L.reduce((a, f) => { a.act += f.act; a.built += f.built; a.skip += f.skip; a.miss += f.miss; return a; }, { act: 0, built: 0, skip: 0, miss: 0 });
/* округление не должно обещать лишнего: 100 % — только когда готово всё */
const share = (a, b) => !b ? '—' : a >= b ? '100 %' : a && a / b < .1 ? `${Math.max(.1, Math.floor(a / b * 1000) / 10).toLocaleString('ru-RU')} %` : `${Math.min(99, Math.floor(a / b * 100))} %`;
function meter(t, cls = '') { const m = el('i', { cls: 'meter ' + cls }); for (const [k, c] of [['built', ''], ['skip', 's']]) if (t[k]) { const i = el('i', { cls: c }); i.style.width = `${t[k] / t.act * 100}%`; m.append(i); } return m; }

// — дерево систем и рисунков —
const TREE = { groups: [], items: new Map() };
function buildTree() {
  const box = $('#tree'), all = btn('lk', 'Показать все', () => { for (const f of FIG.values()) { f.on = 1; f.thin = 0; } unhide(); }); box.append(el('div', { cls: 'treeh' }, el('span', {}, `${FIG.size} ${many(FIG.size, 'рисунок', 'рисунка', 'рисунков')}`), all));
  META.groups.forEach(([name, L]) => {
    const g = { name, figs: L.map((n) => FIG.get(n)) }, id = 'g' + TREE.groups.length, ul = el('ul', { id }), flip = () => { const o = g.el.classList.toggle('open'); g.b.setAttribute('aria-expanded', o); };
    g.eye = el('button', { type: 'button', cls: 'eye', 'aria-label': `Видимость: ${name}`, title: 'Показать или скрыть систему', on: { click: () => { const on = g.figs.some((f) => f.on) ? 0 : 1; g.figs.forEach((f) => { f.on = on; }); treeState(); visibility(); figure(); } } }, ico('eye'));
    g.b = el('button', { type: 'button', 'aria-expanded': 'false', 'aria-controls': id, 'aria-label': `Раскрыть: ${name}`, on: { click: flip } }, ico('chev')); g.el = el('div', { cls: 'gr' }, el('div', { cls: 'gh' }, g.b, btn('t', name, flip, { tabIndex: -1, title: name }), el('span', { cls: 'c num' }, String(L.length)), g.eye), ul);
    for (const f of g.figs) { const a = el('button', { type: 'button', cls: 'a', on: { click: () => { openFig(f.n); if (DRAWER()) treeOpen(false); } } }, el('b', {}, String(f.n)), el('span', {}, f.t)); if (f.miss) { const m = meter(f); m.title = `Не построено: ${f.miss}`; a.append(m); }
      const eye = el('button', { type: 'button', cls: 'eye', 'aria-label': `Видимость: рисунок ${f.n}`, title: 'Показать или скрыть рисунок', on: { click: () => { f.on = f.on ? 0 : 1; treeState(); visibility(); figure(); } } }, ico('eye'));
      const it = { eye, a, rows: null, ul: el('ul', { id: `r${f.n}` }) }; it.b = el('button', { type: 'button', cls: 'ch', 'aria-expanded': 'false', 'aria-controls': `r${f.n}`, 'aria-label': `Строки рисунка ${f.n}`, title: 'Показать строки каталога', on: { click: () => { const o = it.li.classList.toggle('open'); it.b.setAttribute('aria-expanded', o); if (o && !it.rows) treeRows(f, it); } } }, ico('chev'));
      it.head = el('div', { cls: 'fh' }, it.b, a, eye); it.li = el('li', { cls: 'fr' }, it.head, it.ul); f.g = g; TREE.items.set(f.n, it); ul.append(it.li); }
    TREE.groups.push(g); box.append(g.el);
  });
  treeState();
}
/* строки каталога под рисунком: создаются при первом раскрытии */
function treeRows(f, it) {
  it.rows = new Map(); for (const r of f.rows) { if (!ROWS.q[r]) continue; const n = rCnt[r], a = el('button', { type: 'button', cls: 'a', title: ROWS.code[r], on: { click: () => { select(r, -1, { fly: !S.iso || S.iso.f !== f.n }); if (DRAWER()) treeOpen(false); }, pointerenter: (e) => { if (e.pointerType === 'mouse' && n) hoverRow(r); }, pointerleave: () => hoverRow(-1) } }, el('b', {}, ROWS.pos[r]), el('span', {}, ROWS.name[r]));
    const eye = n ? el('button', { type: 'button', cls: 'eye', 'aria-label': `Видимость: ${ROWS.name[r]}`, title: 'Показать или скрыть деталь', on: { click: () => { const back = keepSel(); S.key = -1; flip(S.hid, r); back(); panel(); } } }, ico('eye')) : null, li = el('li', { cls: n ? '' : 'none' }, a, eye); it.rows.set(r, { li, eye, a }); it.ul.append(li); }
  treeState();
}
function treeState() {
  for (const [n, { head, eye, a, rows }] of TREE.items) {
    const f = FIG.get(n); head.classList.toggle('off', !f.on); head.classList.toggle('thin', !!f.thin); eye.setAttribute('aria-pressed', !!f.on); head.classList.toggle('on', S.cur === n); S.cur === n ? a.setAttribute('aria-current', 'true') : a.removeAttribute('aria-current');
    if (rows) for (const [r, q] of rows) { q.li.classList.toggle('on', S.row === r); q.li.classList.toggle('off', S.hid.has(r)); q.li.classList.toggle('thin', S.thin.has(r)); if (q.eye) q.eye.setAttribute('aria-pressed', !S.hid.has(r)); }
  }
  for (const g of TREE.groups) { const k = g.figs.filter((f) => f.on).length; g.el.classList.toggle('off', !k); g.eye.setAttribute('aria-pressed', k === g.figs.length ? 'true' : k ? 'mixed' : 'false'); }
}
function treeOpen(o) { $('#app').classList.toggle('notree', !o); $('#bTree').setAttribute('aria-expanded', o); }
function treeShow(n) { const f = FIG.get(n); if (!f || !f.g) return; if (!f.g.el.classList.contains('open')) { f.g.el.classList.add('open'); f.g.b.setAttribute('aria-expanded', 'true'); } const it = TREE.items.get(n), q = it.rows && it.li.classList.contains('open') && it.rows.get(S.row); near($('#tree'), q ? q.li : it.head); }
/* прокрутить контейнер, только если элемент не виден */
function near(box, e, top = 0) { const b = box.getBoundingClientRect(), r = e.getBoundingClientRect(); if (!r.height) return; if (r.top < b.top + top || r.bottom > b.bottom) box.scrollTop += r.top - b.top - Math.max(top, (b.height - r.height) / 2.4); }

// — изменение вида: разнос, изоляция, выбор —
/* перейти к новым значениям разноса; камера вписывает отобранное в КОНЕЧНОМ положении */
function relayout(to, sep, use, o = {}) {
  const F = [...FIG.values()], a = F.map((f) => f.ex), b = F.map((f) => to(f)), s = S.sep, chg = s !== sep || a.some((v, i) => v !== b[i]); let c = null; settle();
  if (use) { if (chg) { F.forEach((f, i) => { f.ex = b[i]; }); S.sep = sep; place(); } c = fitCam(use, o.az, o.el, o.pad); if (chg) { F.forEach((f, i) => { f.ex = a[i]; }); S.sep = s; place(); } } F.forEach((f, i) => { f.to = b[i]; }); syncEx(); const ms = o.ms === undefined ? 650 : o.ms;
  if (chg) tween('ex', ms, (t) => { const e = ease(t); F.forEach((f, i) => { f.ex = a[i] === b[i] ? b[i] : lerp(a[i], b[i], e); }); S.sep = lerp(s, sep, e); D.place = true; stirred(); dirty('lists'); }); T.auto = !!c; if (c) { SC.fit = c.d; goCam(c, ms); } return c;
}
const exOf = (f) => S.iso && S.iso.place ? 0 : S.iso && S.iso.f === f.n ? (f.own === undefined ? Math.max(1, T.exG) : f.own) : T.exG;
/* iso: {f: рисунок, place: показать на месте в собранной машине} | {rows: Set строк, text, from: рисунок, из которого пришли} | null — вся машина; ctx — прозрачный кузов вокруг */
function isolate(iso, o = {}) {
  if (iso && (S.mode === 'xray' || iso.place) && iso.ctx === undefined) iso.ctx = true; const was = S.iso; S.iso = iso; S.focus = 0; const back = !iso && was && T.back; if (iso && !was) { const g = tweens.has('cam') ? T.goal : CAM; T.back = { az: g.az, el: g.el }; } if (iso && iso.f) S.cur = iso.f; if (!iso) S.same = null; visibility(); note();
  relayout(exOf, iso && iso.place ? 0 : T.sep, o.fit === false || !iso && !was ? null : shown(), { pad: padOf(), az: back ? back.az : undefined, el: back ? back.el : undefined });
  $('#app').classList.toggle('isof', !!(iso && iso.f)); $('#oCtx').checked = !!(S.ctx || iso && iso.ctx); modes(); cutSync(); hash();
}
const whole = () => { const back = keepSel(); isolate(null); back(); marks(); panel(); }, unhide = () => { S.hid.clear(); S.thin.clear(); S.hidP.clear(); S.thinP.clear(); treeState(); visibility(); note(); panel(); };
/* показать только этот рисунок (place — собранным, на месте в машине), сохранив выбранную деталь */
function openIn(n, place) { const back = keepSel(); S.same = null; isolate({ f: n, place }); back(); treeState(); treeShow(n); marks(); panel(); }
/* сборка разложена на части, и речь об одной её детали или о части */
const some = () => S.key >= 0 || S.asm >= 0 && parts(S.asm) > 1, title = () => S.key >= 0 ? partName() : ROWS.name[S.row], partName = () => { const i = S.sel >= 0 ? S.sel : selIdx()[0]; return named(i); };
const alone = () => { const I = S.iso; if (!I || !I.rows || S.same || S.row < 0 || !I.rows.has(S.row)) return false; if (S.key < 0) return true; const L = selIdx(); return !!I.pcs && I.pcs.size === L.length && L.every((i) => I.pcs.has(i)); };
/* выбранное отдельно от всего: строка целиком, одна сборка или одна часть; повторное нажатие — обратно */
function solo(r) { const I = S.iso, on = alone(), from = I && I.f || I && I.from || 0, back = keepSel(); S.same = null; if (on) isolate(from ? { f: from } : null); else isolate({ rows: new Set([r]), pcs: some() ? new Set(selIdx()) : null, text: S.key >= 0 ? `${partName()} — ${ROWS.name[r]}` : ROWS.name[r], from }); back(); marks(); panel(); }
const flip = (set, r) => { if (S.key >= 0 && r === S.row) { const L = selIdx(), P = set === S.hid ? S.hidP : S.thinP, off = L.every((i) => P.has(i)); for (const i of L) off ? P.delete(i) : P.add(i); } else set.has(r) ? set.delete(r) : set.add(r); treeState(); visibility(); note(); panel(); };
function openFig(n, o = {}) { if (!FIG.has(n)) return; clearSel(); S.cur = n; T.filter = 'all'; isolate({ f: n }, o); treeState(); treeShow(n); panel(); top_(); hash(); }
const top_ = () => { for (const q of ['#sideB', '#fig', '#card']) $(q).scrollTop = 0; };
const clearSel = () => { S.row = S.asm = S.key = S.sel = -1; S.same = null; S.hovI = S.hovR = -1; S.hovL = null; }, unfocus = () => { if (!S.focus) return false; S.focus = 0; visibility(); return true; };
/* выбрать строку r: i — конкретная часть (−1 — вся строка), o.asm — одна деталь строки целиком, o.key — часть по имени из списка в карточке; o.fly — подлететь */
function select(r, i = -1, o = {}) {
  clearSel(); S.row = r; if (i >= 0) { S.asm = iAsm[i]; S.sel = i; if (parts(S.asm) > 1) S.key = iKey[i]; } else if (r >= 0) { if (o.asm >= 0) { S.asm = o.asm; if (parts(o.asm) === 1) S.sel = aFrom[o.asm]; } if (o.key >= 0) S.key = o.key; }
  const f = r >= 0 ? ROWS.fig[r] : 0, I = S.iso; if (f && f !== S.cur) { S.cur = f; T.filter = 'all'; } if (S.focus && !o.fly) { if (S.focus > 1 && S.key < 0) S.focus = 2; visibility(); }
  if (f && I && (I.f ? I.f !== f : I.pcs ? !selIdx().some((k) => I.pcs.has(k)) : !I.rows.has(r))) { const back = keepSel(); isolate(I.f ? { f } : I.from === f ? { f } : null, { fit: !o.fly }); back(); } marks(); treeState(); if (f && !o.quiet) treeShow(f); panel(); if (!o.quiet) { $('#card').scrollTop = 0; if (SHEET()) $('#sideB').scrollTop = 0; } hash(); note();
  if (o.fly && r >= 0 && rCnt[r]) flyTo((k) => inSel(k) && cls[k]); if (r >= 0 && SHEET() && T.sheet < 190) sheet(innerHeight * .36);
}
/* щелчок по модели: часть; ещё раз по ней же — вся сборка */
function click(i) { const now = performance.now(), again = S.sel === i && S.key >= 0 && now - T.clk > 350; T.clk = now; again ? select(iRow[i], -1, { asm: iAsm[i] }) : select(iRow[i], i); }
/* разобрать или собрать обратно сборки L: части расходятся по своим выносам, остальное стоит на месте */
function takeApart(L, on) {
  if (!on && L.some((a) => exB(aFig[a].to) > 0)) { T.exG = Math.min(1, T.exG); for (const f of FIG.values()) if (f.own > 1) f.own = 1; relayout(exOf, T.sep, null); }          // разобрано ползунком — вернуть его на середину
  const to = on ? 1 : 0, was = L.map((a) => aOpen[a]), set = (t) => { L.forEach((a, k) => { aOpen[a] = lerp(was[k], to, t); }); D.place = true; }; for (const a of L) on ? S.open.add(a) : S.open.delete(a);
  if (on) { set(1); const Q = new Set(L); settle(); const f0 = S.focus; flyTo((i) => Q.has(iAsm[i]) && cls[i], 1.35, .8); T.apF = !f0 && S.focus > 0; set(0); } else if (T.apF) { T.apF = false; if (S.focus) { S.focus = 0; visibility(); } } marks(); tween('sub', 700, (t) => { set(ease(t)); stirred(); dirty('lists'); }); note(); card();
}
/* закрыта ли выбранная деталь другими, если смотреть из положения c: сравнить её видимую площадь с площадью без остальных деталей */
function covered(c, min = .25) {
  const was = { ...CAM }; Object.assign(CAM, { t: c.t, az: c.az, el: c.el, d: c.d }); const V = view(G.w, G.h), area = (list, ps = [0]) => { G.cull(G.main, V, list, { thr: 1.5, min: .5, box: 3 }); const m = G.map(V, 260, ps); let k = 0; for (let p = 0; p < m.a.length; p += 4) { const i = m.a[p] - 1; if (i >= 0 && clsSel[i]) k++; } return k; }, glass = area(clsSel) ? [0] : [0, 1], b = area(clsSel, glass), a = area(cls, glass); Object.assign(CAM, was); dirty('lists'); return a < b * min;
}
/* подлететь к деталям; если их не видно за другими — сделать лишнее прозрачным. Разнос к этому моменту должен быть в конечном положении */
function flyTo(use, pad = 2.4, min) {
  const ex = tweens.get('ex'); if (ex) { tweens.delete('ex'); ex.fn(1); } settle(); const c = fitCam(use, undefined, undefined, pad); if (!c) return; c.d = Math.max(c.d, some() ? 90 : Math.min(SC.fit * .06, 700)); T.auto = false;
  if (S.row >= 0 && !S.same) { const set = (n) => { if (S.focus !== n) { S.focus = n; visibility(); } }; const top = S.key >= 0 ? 3 : 2; let n = 0; for (; n <= top; n++) { set(n); if (!covered(c, min)) break; } set(Math.min(n, top)); T.fc = bounds(use); note(); } goCam(c, 600);
}
/* все такие же детали во всей машине: они сплошные, кузов вокруг прозрачный */
function sameAs(r) { if (S.same) { const from = S.iso && S.iso.from; S.same = null; isolate(from ? { f: from } : null); marks(); panel(); return; } const L = keyRows.get(rKey[r]) || [], n = L.reduce((a, q) => a + rN[q], 0), F = new Set(L.map((q) => ROWS.fig[q])), from = S.iso && (S.iso.f || S.iso.from) || 0; clearSel(); S.row = r; S.same = L; isolate({ rows: new Set(L), ctx: true, from, text: `${ROWS.name[r]}: ${unit(n)} в ${F.size} ${F.size % 10 === 1 && F.size % 100 !== 11 ? 'рисунке' : 'рисунках'}` }); marks(); panel(); }
function modes() { const m = S.iso ? 'only' : S.mode; $$('#mode button').forEach((b) => b.setAttribute('aria-pressed', b.dataset.m === m)); }
function setMode(m) {
  if (m === 'only') { if (S.iso) return; if (S.row >= 0 && rCnt[S.row]) solo(S.row); else if (S.cur) openIn(S.cur); else say('Сначала выберите деталь или рисунок'); return; }
  const near = S.focus; S.mode = m; S.focus = 0; if (S.iso) whole(); else { visibility(); modes(); note(); if (near) fit(); }
}
/* строка над моделью: что сейчас показано и как вернуться */
function note() {
  if (!S.ready) return; const n = $('#note'), [t, b] = n.children, L = [], h = S.hid.size, p = S.thin.size, hp = S.hidP.size, tp = S.thinP.size, I = S.iso; clearTimeout(T.say); let text = I ? (I.f ? figT(I.f) : I.text) : '';
  if (h || p || hp || tp) { const s = [h ? `скрыто: ${h}` : '', hp ? `скрыто частей: ${hp}` : '', p ? `прозрачных: ${p}` : '', tp ? `прозрачных частей: ${tp}` : ''].filter(Boolean).join(', '); text = text ? `${text} · ${s}` : s[0].toUpperCase() + s.slice(1); L.push(btn('', 'Вернуть', unhide)); }
  const O = [...S.open].filter((a) => { for (let i = aFrom[a]; i < aFrom[a + 1]; i++) if (cls[i]) return true; return false; });
  if (O.length) { const n = O.length, s = `${n === 1 ? 'разобрана' : 'разобрано'} ${n} ${many(n, 'сборка', 'сборки', 'сборок')}`; text = text ? `${text} · ${s}` : s[0].toUpperCase() + s.slice(1); L.push(btn('', 'Собрать', () => takeApart(O, false), { title: 'Собрать разобранное обратно' })); }
  if (S.focus) { text = text ? `${text} · остальное прозрачно` : 'Остальное прозрачно'; L.push(btn('', 'Показать всё', () => { unfocus(); note(); fit(); })); }
  if (I && I.rows && I.from) L.push(btn('', `Рис. ${I.from}`, () => openIn(I.from), { title: figT(I.from) })); if (I) L.push(btn('', 'Вся машина', whole, { id: 'bAll' }));
  n.hidden = !text; t.textContent = text; b.replaceChildren(...L); LAB.need = true; wake();
}
function say(text) { const n = $('#note'), [t, b] = n.children; n.hidden = false; t.textContent = text; b.replaceChildren(); clearTimeout(T.say); T.say = setTimeout(note, 2600); }

// — правая панель —
function panel() { card(); figure(); over(); }
const link = (r) => btn('lk', `${rUid[r]} ${ROWS.name[r]}`, () => select(r, -1, { fly: true }));
const nice = (d) => d.sort((a, b) => b - a).map((v) => v < 10 ? v.toLocaleString('ru-RU', { maximumFractionDigits: 1 }) : num(v)).join(' × ') + ' мм', dims = (P) => nice([P[3] - P[0], P[4] - P[1], P[5] - P[2]]);
const swatch = (m) => { const s = el('i', { cls: 'sw' }); s.style.background = `rgb(${m[2]},${m[3]},${m[4]})`; return s; };
/* список частей сборки a: имя, сколько таких, щелчок выбирает */
function partList(a, r) {
  const G = listOf(a), n = parts(a), on = S.open.has(a) || exB(aFig[a].to) > .5, all = S.asm < 0 ? Array.from({ length: rN[r] }, (_, k) => iAsm[rFrom[r]] + k).filter((x) => parts(x) > 1) : [a], ul = el('ul', { cls: 'pl' }), lim = T.long || G.length <= 9 ? G.length : 7, cur = G.findIndex((g) => g.key === S.key);
  G.forEach((g, k) => { if (k >= lim && k !== cur) return; const P = META.parts[iPart[g.i]], m = META.mats[P[0][1]], cutAt = g.t.lastIndexOf(' › '), L = () => { const o = []; for (let i = rFrom[r], e = i + rCnt[r]; i < e; i++) if (iKey[i] === g.key && (S.asm < 0 || iAsm[i] === a)) o.push(i); return o; }, sel = g.key === S.key;
    ul.append(el('li', {}, el('button', { type: 'button', cls: sel ? 'on' : '', 'aria-pressed': String(sel), title: sel ? 'Щёлкните ещё раз — выбрать всю сборку' : 'Выбрать эту часть', on: { click: () => sel ? select(r, -1, { asm: S.asm, quiet: 1 }) : select(r, -1, { asm: S.asm, key: g.key, quiet: 1 }), pointerenter: (e) => { if (e.pointerType === 'mouse') { S.hovL = L(); marks(); D.over = true; wake(); } }, pointerleave: () => { S.hovL = null; marks(); D.over = true; wake(); } } }, swatch(m), el('span', { cls: 't' }, cutAt > 0 ? el('small', {}, g.t.slice(0, cutAt + 3)) : null, cutAt > 0 ? g.t.slice(cutAt + 3) : g.t, g.auto ? el('small', { cls: 'd' }, dims(P.slice(2))) : null), el('span', { cls: 'num' }, g.n > 1 ? `×${g.n}` : '')))); });
  return el('div', { cls: 'asm' }, el('div', { cls: 'ah' }, el('span', {}, `Сборка из ${n} ${many(n, 'части', 'частей', 'частей')}`), btn('btn', on ? 'Собрать' : 'Разобрать', () => { if (!on && S.asm < 0 && all.length) { select(r, -1, { asm: all[0], quiet: 1 }); takeApart([all[0]], true); } else { if (!on && S.key >= 0) select(r, -1, { asm: a, quiet: 1 }); takeApart(S.asm < 0 ? all : [a], !on); } }, { id: 'bApart', 'aria-pressed': String(on), title: on ? 'Вернуть части на место' : 'Раздвинуть части этой сборки, остальное оставить на месте' })), ul, lim < G.length ? btn('lk', `Показать все: ${G.length}`, () => { T.long = true; card(); }) : null);
}
function card() {
  const c = $('#card'), r = S.row; c.hidden = r < 0; if (r < 0) return; const f = FIG.get(ROWS.fig[r]), n = rN[r], q = ROWS.q[r], sk = META.skips[r], a = n ? S.asm >= 0 ? S.asm : iAsm[rFrom[r]] : -1, multi = a >= 0 && parts(a) > 1, part = S.key >= 0, pcs = part ? selIdx() : null, dl = el('dl'), put = (k, ...v) => dl.append(el('dt', {}, k), el('dd', {}, ...v)); if (T.cardR !== r) { T.cardR = r; T.long = false; }
  put('Рисунок', btn('lk', `${f.n}. ${f.t}`, () => openIn(f.n))); put('Позиция', ROWS.pos[r] || '—'); if (part) { const m = listOf(iAsm[pcs[0]]).find((g) => g.key === S.key).n, w = new Set(); for (let i = rFrom[r], e = i + rCnt[r]; i < e; i++) if (iKey[i] === S.key) w.add(iAsm[i]); put('Количество', `${unit(m)} в сборке` + (w.size > 1 ? `, сборок ${w.size}` : '')); } else put('Количество', q ? unit(q) + (n && n !== q ? `, в модели ${n}` : '') : 'на 32053-07 не ставится');
  if (a >= 0) {
    const mt = new Map(), from = part ? pcs[0] : aFrom[a], own = part ? pcs : Array.from({ length: parts(a) }, (_, k) => from + k), every = part ? pcs : Array.from({ length: rCnt[r] }, (_, k) => rFrom[r] + k); for (const i of own) { const P = META.parts[iPart[i]][0]; for (let k = 0; k < P.length; k += 2) { const m = META.mats[P[k + 1]]; if (!mt.has(m[1])) mt.set(m[1], m); } } const L = [...mt.values()], B = part ? META.parts[iPart[from]].slice(2) : kitBox(a), all = part ? pcs.length : n;
    put('Материал', ...L.slice(0, 5).map((m) => el('div', {}, swatch(m), m[1])), L.length > 5 ? `и ещё ${L.length - 5}` : null);
    const sum = every.reduce((s, i) => s + pMass[iPart[i]], 0), kinds = part ? [...new Set(pcs.map((i) => dims(META.parts[iPart[i]].slice(2))))] : [dims(B)], even = Math.abs(sum - B[6] * all) <= sum * .02;
    put('Масса', all > 1 ? (even ? `${kg(B[6])}, всего ${kg(sum)}` : `всего ${kg(sum)}`) : kg(B[6])); put('Размеры', ...kinds.slice(0, 4).map((t) => el('div', {}, t)), kinds.length > 4 ? `и ещё ${kinds.length - 4}` : null);
  }
  put('Каталог', `стр. ${ROWS.page[r]}, строка ${rUid[r]}`); const K = keyRows.get(rKey[r]) || [], nk = K.reduce((s, x) => s + rN[x], 0), say_ = [];
  if (sk && !n) say_.push(el('div', { cls: 'say' }, META.why[sk[0]] + '.', sk[2] ? ` ${sk[2]}` : '', sk[1].length ? el('div', {}, ...sk[1].slice(0, 12).flatMap((x) => [link(x), el('br')])) : null)); else if (!n && q) say_.push(el('div', { cls: 'say' }, 'Эта строка каталога ещё не построена.')); if (ROWS.note[r]) say_.push(el('div', { cls: 'say' }, ROWS.note[r]));
  const acts = el('div', { cls: 'tools' }), hid = part ? pcs.every((i) => S.hidP.has(i)) : S.hid.has(r), thin = part ? pcs.every((i) => S.thinP.has(i)) : S.thin.has(r), one = alone(), what = part ? 'часть' : 'деталь';
  if (n) { acts.append(tool('zoom', 'Ближе', () => flyTo((k) => inSel(k) && cls[k])), tool('solo', 'Отдельно', () => solo(r), one, one ? 'Вернуть остальное' : `Показать только эту ${what}`), tool(hid ? 'show' : 'hide', hid ? 'Вернуть' : 'Скрыть', () => flip(S.hid, r), undefined, 'Скрыть или вернуть (H)'), tool('thin', 'Прозрачно', () => flip(S.thin, r), thin, `Сделать ${what} прозрачной`)); if (nk > 1 && !part) acts.append(tool('same', 'Такие же', () => sameAs(r), S.same, `Показать все такие же детали в машине: ${unit(nk)}`, nk)); }
  const other = K.filter((x) => x !== r), solo_ = S.iso && S.iso.f === f.n && !S.iso.place, head = part ? [el('h2', {}, partName()), el('p', { cls: 'code' }, 'в составе: ', el('b', {}, ROWS.name[r]), ` · ${ROWS.code[r]}`), btn('btn up', 'Вся сборка', () => select(r, -1, { asm: S.asm, quiet: 1 }), { id: 'bUp', title: 'Выбрать всю сборку (Esc)' })] : [el('h2', {}, ROWS.name[r]), el('p', { cls: 'code' }, ROWS.code[r])];
  c.replaceChildren(...head, el('button', { type: 'button', cls: 'ib', 'aria-label': 'Снять выделение', title: 'Снять выделение (Esc)', on: { click: () => unselect() } }, ico('close')), ...(n ? [acts] : []), ...(multi ? [partList(a, r)] : []), ...(solo_ ? [] : [btn('btn pri', `Открыть рисунок ${f.n} в разнесённом виде`, () => openIn(f.n))]), dl, ...say_,
    ...(other.length ? [el('div', { cls: 'used' }, el('span', {}, 'Ещё стоит:'), ...other.slice(0, 14).map((x) => btn('lk', `рис. ${ROWS.fig[x]}, поз. ${ROWS.pos[x]}`, () => select(x, -1, { fly: true }), { title: FIG.get(ROWS.fig[x]).t })), other.length > 14 ? `и ещё ${other.length - 14}` : null)] : []));
}
function unselect() { S.key = -1; const was = S.same; clearSel(); if (was && S.iso && S.iso.rows) isolate(null); if (unfocus()) { note(); fit(); } treeState(); marks(); panel(); hash(); }
/* где рисунок стоит в машине: боковой силуэт и коробка рисунка */
function locSvg(f) {
  const NS = 'http://www.w3.org/2000/svg', s = document.createElementNS(NS, 'svg'), add_ = (t, a) => { const e = document.createElementNS(NS, t); for (const k in a) e.setAttribute(k, a[k]); s.append(e); }; s.setAttribute('viewBox', '-1330 -2940 7120 2970'); s.setAttribute('role', 'img'); s.setAttribute('aria-label', 'Место рисунка в машине');
  add_('path', { d: 'M-1230-400L-1262-1000-1236-1520-1130-2560Q-1080-2830-820-2855H5420Q5650-2845 5672-2600L5726-1400V-420H4170A585 585 0 0 0 3030-420H570A585 585 0 0 0-570-420Z' }); add_('path', { class: 'w', d: 'M-1230-1560H-860V-2480H-1140M-700-1560H5480Q5570-1560 5570-1650V-2390Q5570-2480 5480-2480H-700Z' }); for (const x of [0, 3600]) add_('circle', { cx: x, cy: -450, r: 430 });
  const b = f.box; if (b) { const w = Math.max(b.hi[0] - b.lo[0], 160), h = Math.max(b.hi[2] - b.lo[2], 160), x = -(b.hi[0] + b.lo[0]) / 2, y = -(b.hi[2] + b.lo[2]) / 2; add_('rect', { class: 'm', x: x - w / 2, y: y - h / 2, width: w, height: h, rx: 40, 'fill-opacity': w * h > 6e6 ? .35 : 1 }); } return el('button', { type: 'button', id: 'loc', title: 'Показать на месте в машине', on: { click: () => f.inst && openIn(f.n, true) } }, s);
}
const FILTERS = [['all', 'Все', () => true], ['built', 'Построены', (r) => rCnt[r] > 0], ['skip', 'Без своей детали', (r) => !rCnt[r] && ROWS.q[r] && META.skips[r]], ['miss', 'Не построены', (r) => !rCnt[r] && ROWS.q[r] && !META.skips[r]]];
function figure() {
  const box = $('#fig'), n = S.cur, f = FIG.get(n); box.hidden = !f; if (!f) { T.figN = 0; return; }
  if (T.figN !== n || T.figF !== T.filter) {
    T.figN = n; T.figF = T.filter; T.tr.clear(); const list = [...FIG.keys()], go = (d) => openFig(list[(list.indexOf(n) + d + list.length) % list.length]), sl = el('input', { type: 'range', min: '0', max: '200', cls: 'two', 'aria-label': 'Разнести этот рисунок: сначала детали, потом части сборок', on: { input: (e) => { tweens.delete('ex'); f.own = f.to = f.ex = e.target.value / 100; D.place = true; stirred(); dirty('lists'); syncEx(); } }, id: 'exF' });
    const flt = el('div', { cls: 'flt', role: 'group', 'aria-label': 'Какие строки показать' }), rows = f.rows.filter((FILTERS.find((x) => x[0] === T.filter) || FILTERS[0])[2]); for (const [k, t, fn] of FILTERS) { const m = f.rows.filter(fn).length; if (m && (k === 'all' || m < f.rows.length)) flt.append(btn('', `${t} ${m}`, () => { T.filter = k; figure(); }, { 'aria-pressed': String(T.filter === k) })); }
    const tb = el('tbody'); for (const r of rows) {
      const c = rN[r], np = c ? Math.max(...Array.from({ length: Math.min(c, 40) }, (_, k) => parts(iAsm[rFrom[r]] + k))) : 0, q = ROWS.q[r], sk = META.skips[r], st = !q ? 'na' : c ? '' : sk ? 'sk' : 'no', why = !q ? 'только для ПАЗ-4234' : c ? (c !== q ? `в модели ${c}` : '') : sk ? { ASM: 'сборка', ALT: 'вариант исполнения', DUP: 'построена в другой строке', KIT: 'расходник или комплект', NA: 'не ставится' }[sk[0]] : 'не построена', of = np > 1 ? `сборка, частей: ${np}` : '', to = !c && sk && sk[1].length === 1 ? sk[1][0] : -1;
      const tr = el('tr', { cls: st, tabIndex: 0, on: { click: (e) => { if (e.target.closest('.lk')) return; select(r, -1, {}); }, dblclick: () => rCnt[r] && flyTo((k) => iRow[k] === r && cls[k]), keydown: (e) => { if (e.key === 'Enter' || e.key === ' ') { e.preventDefault(); select(r); } }, pointerenter: (e) => { if (e.pointerType === 'mouse') hoverRow(r); }, pointerleave: () => hoverRow(-1) } },
        el('td', { cls: 'p' }, ROWS.pos[r]), el('td', { cls: 'c' }, ROWS.code[r]), el('td', { cls: 't' }, ROWS.name[r], why || of ? el('small', {}, [why, of].filter(Boolean).join(' · '), to >= 0 ? [': ', btn('lk', rUid[to], () => select(to, -1, { fly: true }), { title: ROWS.name[to] })] : null) : null), el('td', { cls: 'n' }, q ? String(q) : '—')); T.tr.set(r, tr); tb.append(tr);
    }
    const notes = META.notes[n]; box.replaceChildren(el('header', {}, el('div', {}, el('div', { cls: 'n' }, `Рисунок ${n} · ${f.g ? f.g.name : ''}`), el('h2', {}, f.t), f.inst ? el('div', { cls: 'cnt' }, `${num(f.act)} ${many(f.act, 'строка', 'строки', 'строк')}, ${num(f.qty)} ${many(f.qty, 'деталь', 'детали', 'деталей')}` + (f.inst > f.qty ? `, ${num(f.inst)} ${many(f.inst, 'часть', 'части', 'частей')}` : '')) : null, el('div', { cls: 'pn' }, el('button', { type: 'button', cls: 'ib', 'aria-label': 'Предыдущий рисунок', title: 'Предыдущий рисунок ([)', on: { click: () => go(-1) } }, ico('prev')), el('button', { type: 'button', cls: 'ib', 'aria-label': 'Следующий рисунок', title: 'Следующий рисунок (])', on: { click: () => go(1) } }, ico('next')))), locSvg(f)),
      el('div', { cls: 'tools', id: 'figA' }), el('div', { cls: 'rng' }, el('label', { for: 'exF' }, 'Разнести детали рисунка'), el('output'), sl), flt, el('table', {}, el('thead', {}, el('tr', {}, el('th', {}, 'Поз.'), el('th', {}, 'Обозначение'), el('th', {}, 'Наименование'), el('th', { cls: 'n' }, 'Кол.'))), tb), ...(notes ? [el('div', { cls: 'say' }, ...notes.map((t) => el('p', {}, t)))] : [])); T.sl = sl; syncEx();
  }
  const in_ = S.iso && S.iso.f === n, A = $('#figA'); A.hidden = !f.inst; A.replaceChildren(tool('solo', 'Отдельно', () => in_ && !S.iso.place ? whole() : openIn(n), in_ && !S.iso.place, 'Только этот рисунок, детали разнесены'), tool('place', 'В машине', () => in_ && S.iso.place ? whole() : openIn(n, true), in_ && S.iso.place, 'Где этот узел стоит в машине'),
    ...(S.iso ? [] : [tool(f.on ? 'hide' : 'show', f.on ? 'Скрыть' : 'Вернуть', () => { f.on = f.on ? 0 : 1; treeState(); visibility(); figure(); }), tool('thin', 'Прозрачно', () => { f.thin = f.thin ? 0 : 1; f.on = 1; treeState(); visibility(); figure(); }, f.thin, 'Сделать рисунок прозрачным')]));
  for (const [r, tr] of T.tr) { const on = r === S.row; tr.classList.toggle('hid', S.hid.has(r)); tr.classList.toggle('thin', S.thin.has(r)); if (tr.classList.toggle('on', on)) { tr.setAttribute('aria-current', 'true'); if (!SHEET()) requestAnimationFrame(() => near(box, tr, 34)); } else tr.removeAttribute('aria-current'); }
}
function hoverRow(r) { if (S.hovR === r) return; S.hovR = r; S.hovI = -1; marks(); D.over = true; wake(); }
function over() {
  const o = $('#over'), hide = !!S.cur || S.row >= 0; o.hidden = hide; if (hide || o.childElementCount) return; const all = total([...FIG.values()]), leg = (c, t, n) => el('div', {}, el('i', { cls: c }), el('span', {}, t), el('span', { cls: 'num' }, num(n)));
  let mass = 0; for (let i = 0; i < NI; i++) mass += pMass[iPart[i]]; const sys = el('div', { cls: 'sysl' }); for (const g of TREE.groups) { const t = total(g.figs); sys.append(el('button', { type: 'button', title: `${g.name}: построено ${t.built}, без своей детали ${t.skip}, не построено ${t.miss}`, on: { click: () => { if (DRAWER()) treeOpen(true); TREE.groups.forEach((x) => { const op = x === g; x.el.classList.toggle('open', op); x.b.setAttribute('aria-expanded', op); }); near($('#tree'), g.el); } } }, el('span', {}, g.name), meter(t), el('span', { cls: 'num' }, `${num(t.built)} из ${num(t.act)}`))); }
  const src = $('#src');          // ссылка на репозиторий есть только на опубликованном сайте (её вставляет сборка docs/), на телефоне сама она скрыта
  o.append(el('h2', {}, 'Строки каталога'), el('p', { cls: 'big num' }, share(all.built + all.skip, all.act)), el('p', { cls: 'but' }, 'Это полнота, а не точность: формы и размеры местами приняты на глаз, ошибки почти наверняка есть.'), ...(src ? [el('p', {}, el('a', { cls: 'src', href: src.href, target: '_blank', rel: 'noopener' }, 'Исходники и список ошибок на GitHub'))] : []),
    meter(all, 'xl'), el('p', {}, `Из ${num(all.act)} строк каталога для ПАЗ-32053-07 отдельными деталями построены ${num(all.built)}, а ${num(all.skip)} закрыты без своей детали: это сборки, варианты, повторы и комплекты.${all.miss ? ` Не построены ${num(all.miss)}.` : ''}`), el('div', { cls: 'leg' }, leg('', 'Построены отдельными деталями', all.built), leg('s', 'Закрыты без своей детали', all.skip), leg('m', 'Не построены', all.miss)), el('h3', {}, 'Построено по системам'), sys,
    el('div', { cls: 'tri' }, ...[[all.built, many(all.built, 'строка', 'строки', 'строк')], [NA, many(NA, 'деталь', 'детали', 'деталей')], [NI, many(NI, 'часть', 'части', 'частей')]].map(([v, t]) => el('div', {}, el('b', { cls: 'num' }, num(v)), t))), el('p', { cls: 'facts' }, `Сборки раскладываются на части; разных частей ${num(NP)}. В модели ${num(META.tris)} ${many(META.tris, 'треугольник', 'треугольника', 'треугольников')}. Масса построенного ${num(mass)} кг. Собрано ${META.date}.`), ...(TOUCH ? [el('h3', {}, 'Управление'), el('div', { cls: 'keys' }, ...[['Один палец', 'вращать'], ['Два пальца', 'сдвигать и приближать'], ['Касание', 'выбрать деталь или часть'], ['Ещё касание', 'выбрать всю сборку'], ['Двойное касание', 'вписать деталь']].flatMap(([a, b]) => [el('b', {}, a), el('span', {}, b)]))] : [el('h3', {}, 'Управление'), el('div', { cls: 'keys' }, ...[['Левая кнопка', 'вращать'], ['Правая или Shift', 'сдвигать'], ['Колесо', 'приблизить к курсору'], ['Щелчок', 'выбрать часть'], ['Ещё щелчок', 'выбрать всю сборку'], ['Двойной щелчок', 'вписать деталь'], ['F, 0…8', 'вписать, ракурсы'], ['X, V, C, N, H', 'рентген, выбранное, срез, номера, скрыть'], ['[ и ]', 'предыдущий и следующий рисунок'], ['Esc', 'снять выделение, вернуться']].flatMap(([a, b]) => [el('b', {}, a), el('span', {}, b)]))]));
}

// — поиск —
let IX = null, IP = null; const LAT = { a: 'а', b: 'в', c: 'с', e: 'е', h: 'н', k: 'к', m: 'м', o: 'о', p: 'р', t: 'т', x: 'х', y: 'у', 'ё': 'е' }, norm = (s) => s.toLowerCase().replace(/[abcehkmoptxyё]/g, (c) => LAT[c]), tight = (s) => norm(s).replace(/[\s\-–.,/()'"«»*]/g, '');
function search(q) {
  if (!IX) IX = rUid.map((u, r) => [norm(ROWS.name[r]), tight(ROWS.code[r]), u, norm(ROWS.name[r] + ' ' + ROWS.code[r])]);
  if (!IP) { IP = []; const seen = new Set(); for (let i = 0; i < NI; i++) if (iTxt[i] && !META.names[iTxt[i]][1]) { const k = iRow[i] * 65536 + iTxt[i]; if (!seen.has(k)) { seen.add(k); IP.push([iRow[i], iKey[i], iAsm[i], named(i), norm(named(i)), norm(named(i) + ' ' + ROWS.name[iRow[i]])]); } } }          // части сборок с настоящими именами
  const t = norm(q).trim(); if (!t) return null; const w = t.split(/\s+/), qt = tight(q), out = [];
  // «24 поз 5», «рис. 24, поз. 5», «24/5» — рисунок и позиция; «поз 5» или «5» — позиция на открытом рисунке
  const pm = /^(?:рис\.?\s*)?(\d{1,2})(?:\s*[.,;:/]\s*|\s+|(?=п))(?:поз\.?\s*)?(\d{1,2}[а-я]?)$/.exec(t), p1 = pm ? null : /^(?:поз\.?\s*)?(\d{1,3}[а-я]?)$/.exec(t), at = pm ? +pm[1] : p1 && S.cur, pos = pm ? pm[2] : p1 && p1[1]; const fg = /^\d{1,2}$/.test(t) ? FIG.get(+t) : null;
  const F = [...FIG.values()].filter((f) => f === fg || t.length > 2 && w.every((x) => norm(f.t).includes(x))).slice(0, 6); for (let r = 0; r < NR; r++) { const [n, c, u, a] = IX[r]; let s = 0; if (at && ROWS.fig[r] === at && norm(ROWS.pos[r]) === pos) s = 95; else if (u === t || u.replace('.', '') === t) s = 100; else if (qt.length > 2 && c === qt) s = 90; else if (qt.length > 2 && c.startsWith(qt)) s = 70; else if (n.startsWith(t)) s = 60; else if (w.every((x) => a.includes(x) || x.length > 2 && c.includes(tight(x)))) s = 40; else if (qt.length > 2 && c.includes(qt)) s = 30; else if (t.length > 2 && u.startsWith(t)) s = 20; if (s) out.push([s + (rCnt[r] ? 3 : 0) + (ROWS.q[r] ? 1 : 0), r]); }
  out.sort((a, b) => b[0] - a[0] || a[1] - b[1]); const P = []; if (t.length > 2) for (const [r, key, a, name, n, all] of IP) { const s = n.startsWith(t) || n.includes(' › ' + t) ? 3 : w.every((x) => n.includes(x)) ? 2 : w.some((x) => n.includes(x)) && w.every((x) => all.includes(x)) ? 1 : 0; if (s) P.push([s, r, key, name, a]); } P.sort((a, b) => b[0] - a[0] || a[1] - b[1]);
  return { F, R: out.map((x) => x[1]), P: P.map(([, r, key, name, a]) => ({ r, key, name, a })), w };
}
function mark(text, w) { const n = norm(text), at = []; for (const x of w) { if (x.length < 2) continue; for (let i = n.indexOf(x); i >= 0; i = n.indexOf(x, i + x.length)) at.push([i, i + x.length]); } at.sort((a, b) => a[0] - b[0]); const out = []; let p = 0; for (const [a, b] of at) { if (a < p) continue; out.push(text.slice(p, a), el('mark', {}, text.slice(a, b))); p = b; } out.push(text.slice(p)); return out; }
function hits() {
  const box = $('#hits'), v = $('#q').value, S_ = search(v); T.hit = -1; if (!S_) {                       // пустая строка — подсказать, что можно ввести
    const F = FIG.get(S.cur), ex = ['болт м10', F && F.inst ? `${F.n} поз 5` : '24 поз 5', '3205-07', 'стекло']; box.replaceChildren(el('p', {}, 'Ищите по наименованию, обозначению, рисунку с позицией или номеру строки. Например:'), ...ex.map((x) => btn('hit', x, () => { $('#q').value = x; $('#q').focus(); hits(); }))); box.hidden = document.activeElement !== $('#q'); return; } const { F, R, P, w } = S_, few = P.length ? 30 : 80, pick = (fn) => () => { box.hidden = true; $('#q').blur(); fn(); };
  box.replaceChildren(...F.map((f) => btn('hit', [el('span', {}, ...mark(f.t, w)), el('span', { cls: 'r' }, `рис. ${f.n}`)], pick(() => openFig(f.n)))), ...R.slice(0, few).map((r) => btn('hit', [el('span', {}, ...mark(ROWS.name[r], w)), el('span', { cls: 'r' }, `рис. ${ROWS.fig[r]}, поз. ${ROWS.pos[r]}`), el('small', {}, ...mark(ROWS.code[r], w)), el('small', { cls: 'r' }, rN[r] ? unit(rN[r]) : !ROWS.q[r] ? 'ПАЗ-4234' : META.skips[r] ? 'без своей детали' : 'не построена')], pick(() => select(r, -1, { fly: true })))),
    ...(R.length > few ? [el('p', {}, `Показаны первые ${few} из ${num(R.length)}. Уточните запрос.`)] : []), ...(P.length ? [el('p', { cls: 'hh' }, 'Части сборок'), ...P.slice(0, 40).map((x) => btn('hit', [el('span', {}, ...mark(x.name, w)), el('span', { cls: 'r' }, `рис. ${ROWS.fig[x.r]}, поз. ${ROWS.pos[x.r]}`), el('small', {}, 'в составе: ', ...mark(ROWS.name[x.r], w))], pick(() => select(x.r, -1, { asm: x.a, key: x.key, fly: true })))), P.length > 40 ? el('p', {}, `Показаны первые 40 частей из ${num(P.length)}.`) : null].filter(Boolean) : []),
    ...(F.length + R.length + P.length ? [] : [el('p', {}, 'Ничего не найдено. Можно искать по обозначению (32053-3104), наименованию (болт м10), рисунку и позиции (24 поз 5) или номеру строки (19.005).')])); box.hidden = false; box.scrollTop = 0;
}

// — разнос, срез, вид —
/* нижний ползунок управляет тем, что на экране: открытым рисунком (его деталями) или всей машиной (узлами либо деталями — по выбору) */
const exT = (v) => v <= 1 ? pct(v) : `части ${pct(v - 1)}`;
function syncEx() {
  const e = $('#ex'), w = $('#exW'), one = S.iso && S.iso.f, what = one ? 'ex' : T.exW, cur = one ? FIG.get(S.iso.f).to || 0 : what === 'sep' ? T.sep : T.exG; e.max = what === 'sep' ? 100 : 200; e.classList.toggle('two', what !== 'sep'); w.options[1].textContent = what === 'ex' && cur > 1 ? 'части' : 'детали'; w.value = what; w.disabled = !!one; setR(e, Math.round(cur * 100)); $('#exO').textContent = pct(cur > 1 ? cur - 1 : cur); const f = FIG.get(S.cur); if (f && T.sl) { const v = Math.round((f.to || 0) * 100); setR(T.sl, v); T.sl.previousElementSibling.textContent = exT(f.to || 0); }
  const to = S.row >= 0 ? FIG.get(ROWS.fig[S.row]).to || 0 : 0, k = (to > 1 ? 1 : 0) + (to > 1.5 ? 1 : 0); if (T.apS !== k) { T.apS = k; if (S.ready && S.row >= 0) { marks(); card(); } } }          // ползунок сам разобрал или собрал выбранную сборку — обновить кнопку и заливку
const AX = ['x', 'y', 'z'], cutRange = () => { const a = S.cut.a; return SC.lo ? [SC.lo[a], SC.hi[a]] : [0, 1]; };
function cutSync() { const c = S.cut; $('#bCut').classList.toggle('act', !!c); $$('#cutAx button').forEach((b) => b.setAttribute('aria-pressed', !!c && +b.dataset.a === c.a)); for (const id of ['cutP', 'cutF', 'cutX']) $('#' + id).disabled = !c; if (!c) { $('#cutO').textContent = ''; G.setCut(null); dirty('lists'); return; } const [a, b] = cutRange(); c.p = clamp(c.p, a, b); setR($('#cutP'), Math.round((c.p - a) / (b - a || 1) * 1000)); $('#cutO').textContent = `${(c.p / 1000).toLocaleString('ru-RU', { minimumFractionDigits: 2, maximumFractionDigits: 2 })} м`; const n = [0, 0, 0, c.s * c.p]; n[c.a] = c.s; G.setCut(new Float32Array(n)); dirty('lists'); }
function setCut(a) { if (a === null) S.cut = null; else { const B = axes().B; S.cut = { a, p: 0, s: B[a] >= 0 ? 1 : -1 }; const [lo, hi] = cutRange(); S.cut.p = a === 1 && lo < -100 && hi > 100 ? 0 : (lo + hi) / 2; } cutSync(); }                          // вдоль — по оси симметрии машины
function pop(id) { for (const [b, p] of [['#bCut', '#pCut'], ['#bView', '#pView']]) { const o = p === id && $(p).hidden; $(p).hidden = !o; $(b).setAttribute('aria-expanded', o); } }
function look(k, ms) { const [, az, e] = DIRS[k]; fit(null, tall(e, az), e, ms); }
function sheet(h) { T.sheet = clamp(h, 24, innerHeight * .78); document.documentElement.style.setProperty('--sheet', `${Math.round(T.sheet)}px`); }

// — тема —
const hex = (s) => { const m = s.match(/[0-9a-f]{2}/gi); return m ? m.slice(0, 3).map((x) => parseInt(x, 16) / 255) : [.5, .5, .5]; }, isDark = () => { const t = document.documentElement.dataset.theme; return t ? t === 'dark' : matchMedia('(prefers-color-scheme:dark)').matches; };
function paint() { const d = isDark(); G.setTheme(d ? { bg0: hex('14161a'), bg1: hex('23272c'), line: [.015, .02, .025], outer: hex('8d979f'), acc: hex('ff6d24'), edge: .8, grid: .34, road: .75, ghost: [.62, .7, .78, .5], gline: .5 } : { bg0: hex('d9dde0'), bg1: hex('f0f2f3'), line: hex('14181c'), outer: hex('14181c'), acc: hex('ee4d00'), edge: .78, grid: .22, road: .62, ghost: [.30, .36, .42, .42], gline: .5 }); dirty(); D.over = true; }

// — адрес: #f19 или #19-005 —
let hashOff = false; function hash() { const h = S.row >= 0 ? '#' + rUid[S.row].replace('.', '-') : S.cur ? '#f' + S.cur : ''; if (hashOff || location.hash === h) return; try { history.replaceState(null, '', h || location.pathname + location.search); } catch (e) { /* вложенная страница: адрес не меняется */ } }
function route() { const m = /^#(?:f(\d+)|(\d+)-(\d+))$/.exec(location.hash); if (!m) return false; if (m[1]) { openFig(+m[1]); return true; } const r = uidRow.get(`${m[2].padStart(2, '0')}.${m[3].padStart(3, '0')}`); if (r === undefined) return false; select(r, -1, { fly: true }); return true; }

// — мышь, касание, клавиатура —
const wrap180 = (a) => ((a % 360) + 540) % 360 - 180;
function orbit(da, de, p) { const A = axes(), v = add(p, add(CAM.t, A.B, CAM.d), -1), a = dot(v, A.R), b = dot(v, A.U), c = dot(v, A.B); CAM.az = wrap180(CAM.az + da); CAM.el = clamp(CAM.el + de, -90, 90); const N = axes(); CAM.t = add(add(add(add(p, N.R, -a), N.U, -b), N.B, -c), N.B, -CAM.d); stirred(); dirty(); }
function zoomTo(p, f) { T.auto = false; const d = clamp(CAM.d * f, 8, SC.r * 14 + 500); f = d / CAM.d; CAM.d = d; CAM.t = add(p, add(CAM.t, p, -1), f); stirred(); dirty(); }
const pickAt = (x, y) => { settle(); const q = STAGE.dpr, X = clamp(Math.floor(x * q), 0, G.w - 1), Y = clamp(Math.floor(y * q), 0, G.h - 1); return G.pick(view(G.w, G.h, 0, 0, [X, Y]), cls); };
const depthOf = (p) => { const A = axes(); return dot(add(add(CAM.t, A.B, CAM.d), p, -1), A.B); }, planeAt = (x, y) => unproject(view(STAGE.w, STAGE.h), x, y, CAM.ortho ? CAM.d + SC.r * 2 + 100 : CAM.d);
function input() {
  const P = new Map(); let act = null, hv = null, hvT = 0, wh = null; const tip = $('#tip');
  const onLabel = (x, y) => S.labels && S.iso && S.iso.f && !S.iso.place ? LAB.L.find((l) => l.bx !== undefined && Math.abs(l.bx - x) < l.w / 2 + 3 && Math.abs(l.by - y) < l.h / 2 + 3) : null;
  const two = () => { const [a, b] = [...P.values()]; return { x: (a[0] + b[0]) / 2, y: (a[1] + b[1]) / 2, d: Math.max(20, Math.hypot(a[0] - b[0], a[1] - b[1])) }; };
  const hover = () => { hvT = 0; if (!hv || P.size || !S.ready) return; const [x, y] = hv, l = onLabel(x, y), h = l ? null : pickAt(x, y), r = l ? l.r : h ? iRow[h.i] : -1; cv.classList.toggle('pick', r >= 0); if (S.hovI !== (h ? h.i : -1) || S.hovR !== (l ? r : -1)) { S.hovI = h ? h.i : -1; S.hovR = l ? r : -1; S.hovL = null; marks(); D.over = true; wake(); for (const t of T.hv) t.classList.remove('hv'); const t = T.tr.get(r); T.hv = t ? [t] : []; if (t) t.classList.add('hv'); }
    if (r < 0) { tip.hidden = true; return; } const sub = h && parts(iAsm[h.i]) > 1, at = `${ROWS.code[r]} · рис.\u00a0${ROWS.fig[r]}, поз.\u00a0${ROWS.pos[r]}`; tip.classList.toggle('sub', !!sub); tip.replaceChildren(...(sub ? [el('b', {}, named(h.i)), el('small', {}, `в составе: ${ROWS.name[r]} · ${at}`)] : [ROWS.name[r], el('small', {}, at)])); tip.hidden = false; const w = tip.offsetWidth, hh = tip.offsetHeight; tip.style.left = `${x + 16 + w > STAGE.w ? Math.max(4, x - w - 10) : x + 16}px`; tip.style.top = `${y + 18 + hh > STAGE.h ? y - hh - 10 : y + 18}px`; };
  const unhover = () => { hv = null; tip.hidden = true; if (S.hovI >= 0 || S.hovR >= 0) { S.hovI = S.hovR = -1; marks(); D.over = true; wake(); } };
  cv.addEventListener('blur', () => cv.classList.remove('ptr')); cv.addEventListener('pointerdown', (e) => { cv.classList.add('ptr'); cv.focus({ preventScroll: true }); try { cv.setPointerCapture(e.pointerId); } catch (x) { /* указатель уже отпущен */ } P.set(e.pointerId, [e.offsetX, e.offsetY]); tweens.delete('cam'); pop(''); unhover(); if (document.activeElement === $('#q')) $('#q').blur(); if (!S.ready) return; const x = e.offsetX, y = e.offsetY, h = pickAt(x, y);
    if (P.size === 1) { act = { kind: e.button === 2 || e.button === 1 || e.shiftKey || e.ctrlKey ? 'pan' : 'rot', x0: x, y0: y, x, y, t: performance.now(), hit: h, moved: false, p: h && CAM.d < SC.fit * .72 ? h.p : null, z: h ? Math.max(depthOf(h.p), 1) : CAM.d, b: e.button }; } else if (P.size === 2) { const t = two(), c = pickAt(t.x, t.y); act = { kind: 'pinch', ...t, moved: true, p: c ? c.p : planeAt(t.x, t.y), z: c ? Math.max(depthOf(c.p), 1) : CAM.d }; } });
  cv.addEventListener('pointermove', (e) => { const x = e.offsetX, y = e.offsetY; if (!P.has(e.pointerId)) { if (e.pointerType === 'mouse') { hv = [x, y]; if (!hvT) hvT = setTimeout(hover, 30); } return; } P.set(e.pointerId, [x, y]); if (!act || !S.ready) return; const mm = (z) => (CAM.ortho ? CAM.d : z) * Math.tan(CAM.fov * RAD / 2) * 2 / STAGE.h;
    if (act.kind === 'pinch') { if (P.size < 2) return; const t = two(), A = axes(), m = mm(act.z); CAM.t = add(add(CAM.t, A.R, -(t.x - act.x) * m), A.U, (t.y - act.y) * m); const f = act.d / t.d, c = planeAt(t.x, t.y); zoomTo(act.p ? act.p : c, f); act.z *= f; Object.assign(act, t); return; }
    if (!act.moved && Math.hypot(x - act.x0, y - act.y0) < (e.pointerType === 'mouse' ? 4 : 10)) return; if (!act.moved) { act.moved = true; act.x = x; act.y = y; cv.classList.add('drag'); return; } const dx = x - act.x, dy = y - act.y; act.x = x; act.y = y;
    if (act.kind === 'pan') { T.auto = false; const A = axes(), m = mm(act.z); CAM.t = add(add(CAM.t, A.R, -dx * m), A.U, dy * m); stirred(); dirty(); } else { const s = 280 / Math.max(320, Math.min(STAGE.w, STAGE.h)); orbit(-dx * s, dy * s, act.p || CAM.t); } });
  const up = (e) => { if (!P.delete(e.pointerId)) return; cv.classList.remove('drag'); if (e.type === 'pointerup' && act && act.kind !== 'pinch' && !act.moved && act.b === 0 && S.ready) { const l = onLabel(act.x0, act.y0), dot = (!S.iso || !S.iso.f || S.iso.place) && LAB.dots.find((d) => Math.hypot(d[1] - act.x0, d[2] - act.y0) < (e.pointerType === 'mouse' ? 9 : 16)); if (l) select(l.r); else if (dot) S.key < 0 && parts(iAsm[dot[0]]) > 1 ? select(iRow[dot[0]], -1, { asm: iAsm[dot[0]], fly: true }) : select(iRow[dot[0]], dot[0], { fly: true }); else if (act.hit) click(act.hit.i); else if (S.row >= 0) unselect(); } if (P.size === 1) { const [q] = P.values(); act = { kind: 'rot', x0: q[0], y0: q[1], x: q[0], y: q[1], t: 0, moved: true, hit: null, p: null, z: CAM.d, b: -1 }; } else act = null; };
  cv.addEventListener('pointerup', up); cv.addEventListener('pointercancel', up); cv.addEventListener('pointerleave', (e) => { if (!P.has(e.pointerId)) unhover(); }); cv.addEventListener('contextmenu', (e) => e.preventDefault());
  cv.addEventListener('dblclick', (e) => { const h = pickAt(e.offsetX, e.offsetY); if (h) { if (parts(iAsm[h.i]) > 1 && S.sel !== h.i) select(iRow[h.i], h.i); flyTo((k) => k === h.i); } else fit(); });
  cv.addEventListener('wheel', (e) => { e.preventDefault(); if (!S.ready) return; tweens.delete('cam'); const x = e.offsetX, y = e.offsetY, now = performance.now(); if (!wh || now - wh.t > 500 || Math.hypot(x - wh.x, y - wh.y) > 6) { const h = pickAt(x, y); wh = { x, y, p: h ? h.p : planeAt(x, y) }; } wh.t = now; zoomTo(wh.p, Math.exp(clamp(e.deltaY * (e.deltaMode === 1 ? 33 : e.deltaMode === 2 ? 400 : 1), -300, 300) * (e.ctrlKey ? .009 : .0016))); }, { passive: false });
  addEventListener('keydown', (e) => { if (e.target.matches && e.target.matches('input:not([type=range]):not([type=checkbox])') && e.key !== 'Escape') return; if (e.ctrlKey || e.metaKey || e.altKey || !S.ready) return; const k = e.key.toLowerCase(), code = e.code, list = [...FIG.keys()], step = (d) => openFig(list[S.cur ? (list.indexOf(S.cur) + d + list.length) % list.length : 0]); let ok = true;
    if (k === 'escape') { if (!$('#pCut').hidden || !$('#pView').hidden) pop(''); else if (S.key >= 0) select(S.row, -1, { asm: S.asm, quiet: 1 }); else if (S.row >= 0) unselect(); else if (S.iso) S.iso.from ? openIn(S.iso.from) : whole(); else if (S.cur) { S.cur = 0; treeState(); panel(); hash(); } } else if (code === 'KeyF') fit(); else if (/^[0-8]$/.test(k)) look(+k); else if (code === 'KeyX') setMode(S.mode === 'xray' && !S.iso ? 'solid' : 'xray'); else if (code === 'KeyV') S.iso ? whole() : setMode('only'); else if (code === 'KeyH') { if (S.row >= 0 && rCnt[S.row]) flip(S.hid, S.row); } else if (code === 'KeyC') { setCut(S.cut ? null : 1); } else if (code === 'KeyN') $('#bNum').click(); else if (code === 'BracketLeft') step(-1); else if (code === 'BracketRight') step(1); else if (k === '/') $('#q').focus();
    else if (k === '+' || k === '=') zoomTo(CAM.t, .8); else if (k === '-') zoomTo(CAM.t, 1.25); else if (document.activeElement === cv && k.startsWith('arrow')) orbit(k === 'arrowleft' ? 8 : k === 'arrowright' ? -8 : 0, k === 'arrowup' ? 6 : k === 'arrowdown' ? -6 : 0, CAM.t); else ok = false; if (ok) e.preventDefault(); });
}
function controls() {
  $('#bTree').onclick = () => treeOpen($('#app').classList.contains('notree')); $('#bSide').onclick = () => { const o = $('#app').classList.toggle('noside'); $('#bSide').setAttribute('aria-expanded', !o); }; $('#bFull').onclick = () => { $('#app').classList.remove('noside'); $('#bSide').setAttribute('aria-expanded', 'true'); clearSel(); S.cur = 0; if (S.iso) isolate(null); else { unfocus(); note(); fit(); } marks(); treeState(); panel(); hash(); top_(); if (SHEET()) sheet(innerHeight * .62); }; $('#bTheme').onclick = () => { const t = isDark() ? 'light' : 'dark'; document.documentElement.dataset.theme = t; store.set('theme', t); };
  new MutationObserver(paint).observe(document.documentElement, { attributes: true, attributeFilter: ['data-theme'] }); matchMedia('(prefers-color-scheme:dark)').addEventListener('change', paint);
  $$('#mode button').forEach((b) => { b.onclick = () => setMode(b.dataset.m); }); $('#exW').onchange = (e) => { T.exW = e.target.value; syncEx(); };
  $('#ex').oninput = (e) => {
    const v = e.target.value / 100, was = tweens.get('ex'); if (was) { tweens.delete('ex'); was.fn(1); }
    if (S.iso && S.iso.f) { const f = FIG.get(S.iso.f); f.own = f.to = f.ex = v; if (S.iso.place) { S.iso.place = false; figure(); } } else if (T.exW === 'sep') T.sep = S.sep = v; else { T.exG = v; for (const f of FIG.values()) { f.to = f.ex = v; f.own = undefined; } } D.place = true; stirred(); dirty('lists'); syncEx(); follow();
  };
  const numB = () => { const b = $('#bNum'); b.setAttribute('aria-pressed', S.labels > 0); b.lastElementChild.textContent = ['Без номеров', 'Номера', 'Все номера'][S.labels]; }; numB(); $('#bNum').onclick = () => { S.labels = [1, 2, 0][S.labels]; numB(); store.set('labels', S.labels); LAB.need = true; dirty('over'); if (S.labels && !(S.iso && S.iso.f)) say('Номера позиций видны, когда открыт один рисунок'); }; $('#bCut').onclick = () => { pop('#pCut'); if (!$('#pCut').hidden && !S.cut) setCut(1); }; $('#bView').onclick = () => pop('#pView');
  $$('#cutAx button').forEach((b) => { b.onclick = () => setCut(+b.dataset.a); }); $('#cutP').oninput = (e) => { if (!S.cut) return; const [a, b] = cutRange(); S.cut.p = lerp(a, b, e.target.value / 1000); stirred(); cutSync(); }; $('#cutF').onclick = () => { if (S.cut) { S.cut.s *= -1; cutSync(); } }; $('#cutX').onclick = () => { setCut(null); pop(''); };
  $('#dirs').append(...DIRS.map(([t], k) => btn('', t, () => look(k), { title: `Клавиша ${k}` }))); $$('#proj button').forEach((b) => { b.onclick = () => { CAM.ortho = b.dataset.p === '1'; $$('#proj button').forEach((x) => x.setAttribute('aria-pressed', x === b)); dirty(); }; });   $('#oShade').onchange = (e) => { S.shade = e.target.checked; D.sky = true; dirty('lists'); }; $('#oCtx').onchange = (e) => { S.ctx = e.target.checked; if (S.iso) S.iso.ctx = S.ctx; visibility(); }; $('#oGrid').onchange = (e) => { S.grid = e.target.checked; dirty(); }; $('#oEdge').onchange = (e) => { S.edge = e.target.checked; dirty(); }; $('#bIso').onclick = () => look(0); $('#bFit').onclick = () => fit(); { const n = store.get('labels'); if (n !== null && /^[012]$/.test(n)) { S.labels = +n; numB(); } }
  // кубик ракурсов
  cubeEl = $('#cubeB'); for (const [t, n, az, e] of [['Перед', [1, 0, 0], 0, 0], ['Зад', [-1, 0, 0], 180, 0], ['Лево', [0, 1, 0], 90, 0], ['Право', [0, -1, 0], -90, 0], ['Верх', [0, 0, 1], 90, 90], ['Низ', [0, 0, -1], 90, -90]]) { const b = btn('', t, () => fit(null, tall(e, az), e), { tabIndex: -1, title: `Ракурс: ${t.toLowerCase()}` }); CUBE.push([b, n, [0, 0, 1]]); cubeEl.append(b); }
  // поиск
  const q = $('#q'), box = $('#hits'), mv = (d) => { const L = $$('.hit', box); if (!L.length) return; if (T.hit >= 0 && L[T.hit]) L[T.hit].classList.remove('on'); T.hit = (T.hit + d + L.length) % L.length; L[T.hit].classList.add('on'); near(box, L[T.hit]); }; let tm = 0; q.oninput = () => { clearTimeout(tm); tm = setTimeout(hits, 60); }; q.onfocus = hits; q.onclick = () => { if (box.hidden) hits(); }; const ph = matchMedia('(min-width:900px)'), hint = () => { q.placeholder = ph.matches ? 'Обозначение, наименование, рисунок и позиция' : 'Поиск детали'; }; hint(); ph.addEventListener('change', hint);
  q.onkeydown = (e) => { if (e.key === 'ArrowDown' || e.key === 'ArrowUp') { e.preventDefault(); mv(e.key === 'ArrowDown' ? 1 : T.hit < 0 ? 0 : -1); } else if (e.key === 'Enter') { e.preventDefault(); clearTimeout(tm); if (box.hidden || T.hit < 0) { const h = T.hit; hits(); T.hit = h; } const L = $$('.hit', box); if (L.length) L[Math.max(0, T.hit)].click(); } else if (e.key === 'Escape') { e.stopPropagation(); if (box.hidden) q.blur(); else box.hidden = true; } }; document.addEventListener('pointerdown', (e) => { if (!e.target.closest('#find')) box.hidden = true; if (!e.target.closest('#bar')) pop(''); if (DRAWER() && !e.target.closest('#tree,#bTree,#over')) treeOpen(false); });
  // шторка на узком экране
  const g = $('#grab'), step = (h) => sheet(h < innerHeight * .3 ? innerHeight * .42 : h < innerHeight * .55 ? innerHeight * .74 : 24); let dg = null; g.addEventListener('pointerdown', (e) => { g.setPointerCapture(e.pointerId); dg = { y: e.clientY, h: $('#side').offsetHeight, m: false }; $('#side').classList.add('drag'); }); g.addEventListener('pointermove', (e) => { if (!dg) return; const d = dg.y - e.clientY; if (Math.abs(d) > 5) dg.m = true; if (dg.m) sheet(dg.h + d); }); const end = () => { if (!dg) return; $('#side').classList.remove('drag'); if (!dg.m) step(dg.h); dg = null; }; g.addEventListener('pointerup', end); g.addEventListener('pointercancel', end); g.addEventListener('keydown', (e) => { if (e.key === 'Enter' || e.key === ' ') { e.preventDefault(); step($('#side').offsetHeight); } });
  if (DRAWER()) treeOpen(false); if (SHEET()) sheet(innerHeight * .24); mqD.addEventListener('change', (e) => treeOpen(!e.matches)); mqS.addEventListener('change', (e) => { if (e.matches) sheet(T.sheet || innerHeight * .24); }); addEventListener('hashchange', () => { hashOff = true; route(); hashOff = false; }); let rt = 0; new ResizeObserver(() => { clearTimeout(rt); rt = setTimeout(resize, STAGE.w < 101 ? 0 : 70); }).observe($('#stage')); addEventListener('resize', () => { clearTimeout(rt); rt = setTimeout(resize, 90); });
}

// ═════════════ запуск ═════════════
function fail(e) { console.error(e); const l = $('#load'); l.classList.add('err'); l.hidden = false; l.style.opacity = 1; $('#loadT').textContent = e && e.message || String(e); $('#again').hidden = false; }
async function start() {
  const text = $('#loadT'), bar = $('#loadB'); $('#again').onclick = () => location.reload(); cv = $('#gl'); ov = $('#ov'); ox = ov.getContext('2d');
  try {
    G = makeGL(cv); if (!G) throw new Error('Браузер не умеет WebGL 2 или аппаратное ускорение выключено. Откройте страницу в свежем Chrome, Edge, Firefox или Safari.');
    cv.addEventListener('webglcontextlost', (e) => { e.preventDefault(); S.ready = false; fail(new Error('Видеокарта прервала работу страницы. Обновите её, чтобы продолжить.')); });
    parseMeta(await unpack(await file('meta'))); if (!NI) throw new Error('В данных нет ни одной детали. Проверьте папку, из которой собран просмотр.'); cls = new Uint8Array(NI); clsSel = new Uint8Array(NI); clsHov = new Uint8Array(NI); stBits = new Uint8Array(G.stateSize());
    G.init(); buildTree(); controls(); input(); paint(); const all = total([...FIG.values()]); $('#fullT').replaceChildren(el('span', { cls: 'w' }, 'Построено ', el('b', {}, num(all.built)), ` из ${num(all.act)}`), el('span', { cls: 'nw' }, el('b', {}, num(all.built)), ` из ${num(all.act)}`)); $('#bFull').append(meter(all)); $('#bFull').setAttribute('aria-label', `Строки каталога: построено ${num(all.built)} из ${num(all.act)}. Это полнота, а не точность`);
    const r = $('#stage').getBoundingClientRect(); STAGE.w = r.width; STAGE.h = r.height; G.instances(); visibility(); Object.assign(CAM, fitCam(visible, 38, 16) || {}); SC.fit = CAM.d; S.ready = true; resize(); panel(); modes(); note(); cutSync(); syncEx(); hashOff = true; if (!route()) hash(); hashOff = false; if (location.hash && tweens.size) { for (const [n, t] of [...tweens]) { tweens.delete(n); t.fn(1); } }
    const pool = makePool(); let from = 0, done = 0; const sum = META.chunks.reduce((a, c) => a + c[2], 0), jobs = META.chunks.map(([name, n, bytes]) => { const j = { name, from, bytes }; from += n; return j; }); text.textContent = 'Загрузка деталей…'; let late = 0, bad = false; const redo = () => { late = 0; G.calls(); dirty('lists'); };
    const run = async () => { for (let j; !bad && (j = jobs.shift());) { const b = await file(j.name, j.bytes).catch((e) => { bad = true; throw e; }); if (bad) return; G.chunk(j.from, await pool.run(j.name, b)); if (bad) return; done += j.bytes; bar.style.width = `${done / sum * 100}%`; text.textContent = `Загрузка деталей: ${Math.round(done / sum * 100)} %`; if (!late) late = setTimeout(redo, 60); } }; await Promise.all([run(), run(), run()]); pool.end(); clearTimeout(late); redo(); requestAnimationFrame(() => { D.gpu = G.skyTime(); dirty('lists'); });
    const l = $('#load'); l.style.opacity = 0; setTimeout(() => { l.hidden = true; }, 450); T.loaded = performance.now(); document.documentElement.dataset.ready = '1'; FRESH.set(false);
  } catch (e) { if (e && e.stale && !FRESH.on && FRESH.set(true)) location.reload(); else { FRESH.set(false); fail(e); } }
}
/* для консоли и test_web.py: BUS.openFig(19), BUS.select(BUS.uidRow.get('19.005'), -1, {fly:true}) */
window.BUS = { S, CAM, SC, D, T, FIG, STAGE, LAB, get G() { return G; }, get rows() { return ROWS; }, get meta() { return META; }, uidRow, count: (r) => rCnt[r], qty: (r) => rN[r], first: (r) => rFrom[r], inst: (i) => ({ row: iRow[i], part: iPart[i], cls: cls[i], c: [cx[i], cy[i], cz[i]], r: cr[i], e: iAsm[i] === undefined ? [] : [...aE.slice(iAsm[i] * 3, iAsm[i] * 3 + 3)], x: [...SX.slice(i * 3, i * 3 + 3)], sel: clsSel[i], asm: iAsm[i], key: iKey[i], name: iAsm[i] === undefined ? '' : named(i) }), get n() { return [NA, NI]; }, parts: listOf, range: (a) => [aFrom[a], aFrom[a + 1]], takeApart, click, openFig, openIn, select, isolate, whole, solo, sameAs, setMode, setCut, fit, look, pickAt, dirty, settle, view, toScreen, search };
start();
})();
