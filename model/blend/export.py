"""export.py — подготовка данных для Blender и GLB. Запускать НАШИМ Python (в Python Blender нет manifold3d):
  PY export.py [--in DIR] [--cache DIR] [--figs 1-19,35] [--force]   out/figNN.pkl + data/rows.json + core.MATS → пакеты кэша figNN.npz и mats.json (пересобираются только изменившиеся рисунки; рис. 0 — габаритный макет — только если назван в --figs)
  PY export.py --glb F.glb [--figs 19] [--split sys|fig] [--lod low|auto] [--glb-mode inst|nodes|plain] [--ex 0] [--parts 0] [--anim СЕК] [--hide …] [--only …]      GLB сразу из пакетов, без запуска Blender (см. glb.py)
  PY export.py --cut job.json                                       срез плоскостями (вызывается из build_blend.py): точный boolean с закрытыми торцами
Сборка из нескольких физических вещей раскладывается на части (B/subparts.py: имена из core.asm или запасное деление по кускам): экземпляр пакета — одна часть.
Одинаковые сетки внутри рисунка объединяются по хэшу, а «запечённые» копии (та же сетка, сдвинутая/повёрнутая жёстко) — по совпадению после наложения; между рисунками — по тому же хэшу при сборке сцены."""
import sys, os, json, time, math, pickle, hashlib, argparse
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); BUS = os.path.dirname(HERE)
for q in (BUS, HERE):
    if q not in sys.path: sys.path.insert(0, q)
import subparts
from geo import Pack, Sel, write_pack, soft_normals, oct_pack, parse_figs, default_figs, VERSION
def default_cache(src):
    """папка пакетов по умолчанию: для bus/out — bus/blend/cache, для прочих входных папок — рядом с ними"""
    src = os.path.abspath(src); return os.path.join(HERE, 'cache') if os.path.normcase(src) == os.path.normcase(os.path.join(BUS, 'out')) else os.path.join(os.path.dirname(src), 'cache_' + os.path.basename(src))
def pkl_figs(src): return sorted(int(f[3:-4]) for f in os.listdir(src) if f.startswith('fig') and f.endswith('.pkl') and f[3:-4].isdigit())
_h = lambda *a: hashlib.blake2b(b''.join(a), digest_size=12).hexdigest()
def _part(bodies, normals=True):
    """список тел (V,F,материал) → (V,F,N,S), материалы по слотам, [(слот,вершин,треугольников)]"""
    mats, Vs, Fs, Ns, Ss, B = [], [], [], [], [], []; o = 0
    for V, F, m in bodies:
        V = np.asarray(V, np.float32); F = np.asarray(F, np.int64); F = F[(F[:, 0] != F[:, 1]) & (F[:, 1] != F[:, 2]) & (F[:, 0] != F[:, 2])]
        if m not in mats: mats.append(m)
        k = mats.index(m); Vs.append(V); Fs.append(F + o); Ns.append(oct_pack(soft_normals(V, F))) if normals else None; Ss.append(np.full(len(F), k, np.uint8)); B.append((k, len(V), len(F))); o += len(V)
    return (np.vstack(Vs), np.vstack(Fs).astype(np.int32), np.vstack(Ns) if normals else None, np.concatenate(Ss)), mats, B
def _rigid(A, B):
    """жёсткое преобразование M: B≈M·A или None"""
    ca, cb = A.mean(0), B.mean(0); X, Y = A - ca, B - cb; U, _, Vt = np.linalg.svd(X.T @ Y); R = Vt.T @ np.diag([1, 1, np.sign(np.linalg.det(Vt.T @ U.T))]) @ U.T
    if np.abs(X @ R.T - Y).max() > 2e-3 + 1e-6 * max(np.abs(A).max(), np.abs(B).max()): return None
    M = np.eye(4); M[:3, :3] = R; M[:3, 3] = cb - R @ ca; return M
def pack_fig(src, fig, out, rows, titles, quiet=False):
    """один рисунок .pkl → пакет .npz"""
    t0 = time.time(); f = os.path.join(src, f'fig{fig:02d}.pkl'); st = os.stat(f)
    with open(f, 'rb') as h: D = pickle.load(h)
    used = sorted({i for _, i, _, _ in D['inst']}); bh = {}; topo = {}; where = {}; meshes = []; lows = []; parts = []; same = cong = 0; shapes = subparts.Shapes(); sid = []; names = {'': 0}
    for i in used:
        p = D['parts'][i]; Q = subparts.split(p); kd = str((p.get('info') or {}).get('kind', ''))
        if Q:                                                      # сборка: каждая часть — своя сетка (одинаковые — одна), имя и вынос
            L = []
            for q in Q:
                j, M = shapes.add(q['bodies'])
                if j == len(sid): m, mats, B = _part(q['bodies']); sid.append(len(meshes)); meshes.append(m); lows.append(None); parts.append(dict(hash=_h(*[np.asarray(a).tobytes() for b in q['bodies'] for a in b[:2]], '|'.join(b[2] for b in q['bodies']).encode()), mats=mats, bodies=B, kind=kd, h=0))
                L.append((sid[j], M, names.setdefault(q['name'], len(names)), np.asarray(q['ex'], float)))
            where[i] = L; continue
        h = _h(*[np.asarray(a).tobytes() for b in p['bodies'] for a in b[:2]], '|'.join(b[2] for b in p['bodies']).encode())
        if h in bh: where[i] = [(*bh[h], 0, None)]; same += 1; continue
        k = (tuple(b[2] for b in p['bodies']), tuple(len(b[0]) for b in p['bodies']), _h(*[np.asarray(b[1]).tobytes() for b in p['bodies']])); A = np.vstack([b[0] for b in p['bodies']]).astype(np.float64); hit = None
        for j, A0 in topo.setdefault(k, [])[:12]:
            M = _rigid(A0, A)
            if M is not None: hit = (j, M); break
        if hit: bh[h] = hit; where[i] = [(*hit, 0, None)]; cong += 1; continue
        m, mats, B = _part(p['bodies']); n = len(meshes); meshes.append(m); low = None
        if p.get('low'):
            l, lm, _ = _part(p['low'])
            if set(lm) <= set(mats) and len(l[1]) < len(m[1]): low = (l[0], l[1], l[2], np.array([mats.index(q) for q in lm], np.uint8)[l[3]])
        lows.append(low); topo[k].append((n, A)); bh[h] = (n, None); where[i] = [(n, None, 0, None)]; inf = p.get('info') or {}; parts.append(dict(hash=h, mats=mats, bodies=B, kind=str(inf.get('kind', '')), h=inf.get('h', 0)))
    uids = list(dict.fromkeys(u for u, *_ in D['inst'])); ui = {u: k for k, u in enumerate(uids)}; T = []; E = []; P = []; U = []; A = []; X = []; W = []; AT = []; AU = []; shear = 0
    for u, i, M0, e in D['inst']:
      AT.append(np.asarray(M0, np.float64)); AU.append(ui[u])
      for n, R, w, x in where[i]:
        M = AT[-1]; M = M if R is None else M @ R; G = M[:3, :3].T @ M[:3, :3]; s2 = np.trace(G) / 3
        if np.abs(G - np.eye(3) * s2).max() > 1e-3 * s2:       # неравномерный масштаб/сдвиг: запечь в сетку
            V, F, N, S = meshes[n]; Q = V @ M[:3, :3].T; F = F if np.linalg.det(M[:3, :3]) > 0 else F[:, ::-1]; meshes.append((Q.astype(np.float32), F.astype(np.int32), oct_pack(soft_normals(Q, F)), S)); lows.append(None)
            parts.append({**parts[n], 'hash': _h(Q.tobytes(), F.tobytes(), '|'.join(parts[n]['mats']).encode())}); n = len(meshes) - 1; M = M.copy(); M[:3, :3] = np.eye(3); shear += 1
        T.append(M); E.append(np.asarray(e, float)); P.append(n); U.append(ui[u]); A.append(len(AT) - 1); W.append(w); X.append(np.zeros(3) if x is None else AT[-1][:3, :3] @ x)
    keep = sorted(set(P)); new = {n: k for k, n in enumerate(keep)}; P = [new[n] for n in P]; meshes, lows, parts = ([L[n] for n in keep] for L in (meshes, lows, parts))      # сетки, оставшиеся без экземпляров, не нужны
    R = {u: dict(code=rows[u]['code'], name=rows[u]['name'], pos=str(rows[u]['pos']), qty=rows[u]['q']) if u in rows else dict(code='', name=u, pos='', qty=0) for u in uids}
    meta = dict(ver=VERSION, fig=fig, title=D.get('title') or titles.get(str(fig), ''), uids=uids, rows=R, parts=parts, names=list(names), src=[st.st_mtime_ns, st.st_size]); write_pack(out, meshes, lows, T, E, P, U, meta, A, X, W, AT, AU)
    if not quiet: print(f'  рис.{fig:02d}: деталей {len(AT)}, с частями {len(T)}, сеток {len(meshes)} (в pkl {len(D["parts"])}; совпали {same}, наложились {cong}{f", запечён масштаб {shear}" if shear else ""}), треуг. {sum(len(m[1]) for m in meshes)}, {time.time()-t0:.1f} с', flush=True)
    return len(T), len(meshes)
def export(src, cache, figs=None, force=False, quiet=False):
    """обновить кэш пакетов; возвращает список рисунков"""
    from core import MATS
    os.makedirs(cache, exist_ok=True); have = pkl_figs(src); figs = [f for f in (default_figs(have) if figs is None else figs) if f in have]; t0 = time.time(); db = None; done = 0
    with open(os.path.join(cache, 'mats.json'), 'w', encoding='utf-8') as h: json.dump(MATS, h, ensure_ascii=False)
    for f in figs:
        st = os.stat(os.path.join(src, f'fig{f:02d}.pkl')); o = os.path.join(cache, f'fig{f:02d}.npz')
        if not force and os.path.exists(o):
            try: m = json.loads(np.load(o)['meta'].tobytes().decode('utf-8'))
            except Exception: m = {}
            if m.get('ver') == VERSION and m.get('src') == [st.st_mtime_ns, st.st_size]: continue
        if db is None: import registry; d = registry.db(); db = {r['uid']: r for r in d['rows']}, d['figs']
        pack_fig(src, f, o, *db, quiet=quiet); done += 1
    if not quiet: print(f'пакеты: рисунков {len(figs)}, обновлено {done}, {time.time()-t0:.1f} с → {cache}', flush=True)
    return figs
# ───────────── срез ─────────────
def cap_mat(m, D, mode):
    """материал торца среза: real — свежий рез того же металла (под краской сталь/чугун/алюминий), red/white — окраска учебного разреза, same — без изменений"""
    if mode == 'same': return m
    if mode in ('red', 'white'): return 'cut_' + mode
    if m.startswith('cut_'): return m
    if m in ('rubber', 'tyre', 'hose'): return 'cut_rubber'
    d = D[m][6]
    if d < 1.45 or 1.75 < d < 2.6 or m in ('mirror', 'reflector', 'ceramic', 'friction', 'paronite', 'gasket', 'label', 'label_red', 'dial', 'dial_mark') or m.startswith(('wire_', 'pvc')): return m
    return 'cut_iron' if 7.1 < d < 7.6 else 'cut_alu' if d < 4 else 'cut_brass' if 8 < d < 9 else 'cut_steel'
def cut(job):
    """job: cache, inst{рис:[номера экземпляров]}, planes[{n,d}] — удаляется область, где n·p>d для ВСЕХ плоскостей сразу; whole — выборка целых деталей; only — резать только эту выборку; cap; out"""
    import manifold3d as m3
    from manifold3d import Manifold, Mesh
    from core import MATS, frame
    t0 = time.time(); pl = [(np.asarray(p['n'], float) / np.linalg.norm(p['n']), float(p['d']) / np.linalg.norm(p['n'])) for p in job['planes']]; whole = Sel(job.get('whole') or []); only = Sel(job['only']) if job.get('only') else None; mode = job.get('cap', 'real'); meshes = []; parts = []; T = []; E = []; P = []; U = []; drop = []; src = []; uids = []; rows = {}; seen = {}; X_ = []; W_ = []; names = {'': 0}; gone = bad = 0
    for f, idx in job['inst'].items():
        k = Pack(os.path.join(job['cache'], f'fig{int(f):02d}.npz')); bb = k.bounds(); C = np.array([[x, y, z] for x in (0, 1) for y in (0, 1) for z in (0, 1)])
        for i in idx:
            M = k.T[i]; n = int(k.P[i]); b = bb[n]; Q = (b[0] + (b[1] - b[0]) * C) @ M[:3, :3].T + M[:3, 3]; s = np.array([Q @ a - d for a, d in pl]); uid = k.meta['uids'][k.U[i]]; r = k.meta['rows'][uid]; pt = k.meta['parts'][n]
            w = (k.fig, uid, r['pos'], pt['kind'], pt['mats'])
            if (s.max(1) <= 1e-6).any() or whole(*w) or (only and not only(*w)): continue
            drop.append([k.fig, int(i)])
            if (s > -1e-6).all(): gone += 1; continue
            R = M[:3, :3]; loc = [(R.T @ a, d - a @ M[:3, 3]) for a, d in pl]; key = (f, n, tuple(np.round(np.r_[[np.r_[a, d] for a, d in loc]].ravel(), 4)))   # локальные плоскости (R может нести масштаб — тогда a не единичная)
            if key not in seen:
                V, F, N, S = k.mesh(n); L = float(np.abs(V).max()) * 4 + 10; ov = of = 0; bodies = []
                for slot, nv, nf in pt['bodies']:
                    A = Manifold(Mesh(V[ov:ov + nv], (F[of:of + nf] - ov).astype(np.uint32))); ov += nv; of += nf; mt = pt['mats'][slot]
                    if A.status() != m3.Error.NoError: bad += 1; continue
                    W = None; up = .05 * max(0.0, 1 - math.log10(max(A.volume(), 1.0)) / 8)      # торец мелкого тела чуть выступает над торцом крупного: у пересекающихся тел торцы не мерцают
                    for a, d in loc: q = np.linalg.norm(a); h = Manifold.cube((L * 4, L * 4, L * 4)).translate((-2 * L, -2 * L, 0)).transform(frame(a / q * ((d + up) / q), a / q)[:3, :4]); W = h if W is None else W ^ h
                    W = W.as_original(); wid = W.original_id(); g = (A - W).to_mesh(); v = np.asarray(g.vert_properties)[:, :3].astype(np.float32); t = np.asarray(g.tri_verts).astype(np.int64); ri = np.asarray(g.run_index) // 3; ro = np.asarray(g.run_original_id)
                    if not len(t): continue
                    cp = np.zeros(len(t), bool)
                    for q in range(len(ro)): cp[ri[q]:ri[q + 1]] = ro[q] == wid
                    bodies.append((v, t, mt, cp))
                if bodies:
                    mats = []; X = []; o = 0; B = []
                    for v, t, mt, cp in bodies:
                        cm = cap_mat(mt, MATS, mode); nn = soft_normals(v, t); sl = []
                        for m in (mt, cm):
                            if m not in mats: mats.append(m)
                            sl.append(mats.index(m))
                        X.append((v, t + o, oct_pack(nn), np.where(cp, sl[1], sl[0]).astype(np.uint8))); o += len(v)
                    q = tuple(np.concatenate(z) for z in zip(*X)); seen[key] = len(meshes); meshes.append((q[0], q[1].astype(np.int32), q[2], q[3])); parts.append(dict(hash=_h(q[0].tobytes(), q[1].tobytes(), q[3].tobytes(), '|'.join(mats).encode()), mats=mats, bodies=[], kind=pt['kind'], h=0))
                else: seen[key] = -1
            if seen[key] < 0: gone += 1; continue
            if uid not in rows: rows[uid] = r; uids.append(uid)
            T.append(M); E.append(k.E[i]); X_.append(k.X[i]); W_.append(names.setdefault(k.names[k.W[i]], len(names))); P.append(seen[key]); U.append(uids.index(uid)); src.append([k.fig, int(i)])
        k.free()
    write_pack(job['out'], meshes, [None] * len(meshes), T, E, P, U, dict(ver=VERSION, fig=-1, title='Срез', uids=uids, rows=rows, parts=parts, drop=drop, src=src, names=list(names)), None, X_, W_)
    print(f'срез: разрезано {len(T)} экземпляров ({len(meshes)} сеток, треуг. {sum(len(m[1]) for m in meshes)}), удалено целиком {gone}{f", битых тел {bad}" if bad else ""}, {time.time()-t0:.1f} с', flush=True)
def main():
    a = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter); a.add_argument('--in', dest='src', default=os.path.join(BUS, 'out')); a.add_argument('--cache', default=''); a.add_argument('--figs', default=None); a.add_argument('--force', action='store_true'); a.add_argument('--quiet', action='store_true')
    a.add_argument('--cut', default=''); a.add_argument('--glb', default=''); a.add_argument('--lod', default='full', choices=['full', 'low', 'auto']); a.add_argument('--glb-mode', default='inst', choices=['inst', 'nodes', 'plain']); a.add_argument('--split', default='', choices=['', 'sys', 'fig']); a.add_argument('--ex', type=float, default=0); a.add_argument('--parts', type=float, default=0); a.add_argument('--anim', type=float, default=0); a.add_argument('--hide', default=''); a.add_argument('--only', default=''); x = a.parse_args()
    if x.cut: return cut(json.load(open(x.cut, encoding='utf-8')))
    c = x.cache or default_cache(x.src); figs = export(x.src, c, parse_figs(x.figs), x.force, x.quiet)
    if x.glb:
        from glb import write_all
        write_all(x.glb, c, figs, x.split, mode=x.glb_mode, lod=x.lod, ex=x.ex, parts=x.parts, anim=x.anim, hide=x.hide, only=x.only)
if __name__ == '__main__':
    for q in (sys.stdout, sys.stderr):
        if hasattr(q, 'reconfigure'): q.reconfigure(encoding='utf-8', errors='replace')      # вывод в файл на Windows
    main()
