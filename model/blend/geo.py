"""geo.py — общая числовая часть конвейера Blender. Только numpy: работает и в нашем PY, и внутри Python Blender.
 soft_normals(V,F)            нормали углов: сглаживание по углу 33° с весом «площадь плоского участка × угол» (плоскости остаются плоскими, фаски — чёткими)
 refine(V,F,N,S,tol)          уточнение сетки для макросъёмки: гранёные окружности снова становятся круглыми (криволинейные PN-треугольники, без щелей)
 oct_pack / oct_unpack        нормаль ↔ 2×int16
 Pack / write_pack            пакет рисунка .npz (формат ниже)
 parse_figs('1-8,12')         список номеров рисунков;  default_figs(есть) — что брать без --figs (рис. 0 — габаритный макет — только по явному запросу)
 use_low(lod,kind)            брать ли упрощённую сетку;  Sel(['19','19.005','19.p6','kind:bolt'])  выборка экземпляров
 view_axes('iso')             оси экрана R,U,V для названного направления (как в view.py)
Формат пакета .npz:  V float32[nv,3] мм · F int32[nt,3] (индексы внутри сетки) · N int16[3nt,2] нормали углов · S uint8[nt] слот материала · ov,of int64 — границы сеток;
 LV,LF,LN,LS,lv,lf — то же для упрощённых сеток (пустой отрезок — нет упрощённой);  T float64[ni,4,4] · E float64[ni,3] вынос · P int32[ni] № сетки · U int32[ni] № строки;
 составные части (subparts.py): экземпляр — одна часть; A int32[ni] № поставленной детали (сборки), X float64[ni,3] вынос части из сборки (оси машины, мм), W int32[ni] № имени в meta.names (0 — деталь целиком), AT float64[na,4,4] и AU int32[na] — матрицы и строки поставленных деталей;
 meta — JSON: fig,title,uids[…],rows{uid:{code,name,pos,qty}},parts[{hash,mats[…],kind,h}],drop[…]"""
import json, re, math, os
import numpy as np
VERSION = 10                      # менять при изменении формата или расчёта нормалей: пакеты пересоберутся
# ───────────── системы автобуса → коллекции ─────────────
SYSTEMS = [('Двигатель', '1-8,11,12,14,18'), ('Питание и выпуск', '9,10,13,15,16'), ('Охлаждение', '17,19,20'), ('Сцепление и КПП', '21-26'), ('Трансмиссия', '27-29'),
           ('Подвеска, оси, колёса', '30-35'), ('Рулевое управление', '36-40'), ('Тормоза и пневматика', '41-50'), ('Электрооборудование', '51-58'), ('Кузов', '59-80,86-89'), ('Сиденья и отопление', '81-85')]
def parse_figs(s):
    """'1-8,12' | 12 | [1,2,'5-7'] → отсортированный список номеров"""
    if s is None: return None
    if isinstance(s, (int, np.integer)): return [int(s)]
    out = set()
    for t in (s if isinstance(s, (list, tuple)) else str(s).split(',')):
        t = str(t).strip()
        if not t: continue
        a, _, b = t.partition('-'); out |= set(range(int(a), int(b or a) + 1))
    return sorted(out)
MOCKUP = 'Габаритный макет'       # рис. 0 (blockout.py): контекст компоновки, в готовую модель не входит
FAST = {'bolt', 'nut', 'washer', 'screw', 'stud', 'rivet', 'cotter', 'clevis', 'pin', 'ball', 'circlip', 'key', 'grease'}      # крепёж: для lod='auto'
def default_figs(have): return [f for f in have if f] or list(have)
def use_low(lod, kind): return lod == 'low' or (lod == 'auto' and kind in FAST)
def system_of(fig):
    if fig == 0: return MOCKUP
    for n, f in SYSTEMS:
        if fig in parse_figs(f): return n
    return 'Прочее'
class Sel:
    """выборка экземпляров: '19' или '17-20' — рисунки, '19.005' — строка, '19.005-19.012' (или '19.5-12') — строки подряд, '19.p6' — позиция на рисунке, 'kind:bolt' — вид крепежа (bolt, nut, washer…), 'mat:glass' — есть такой материал,
    'sys:Двигатель' — система"""
    def __init__(s, spec):
        s.figs, s.uids, s.pos, s.kinds, s.mats = set(), set(), set(), set(), set(); L = [spec] if isinstance(spec, (str, int)) else list(spec or [])
        for t in [q.strip() for x in L for q in str(x).split(',')]:
            if not t: continue
            if t.startswith('kind:'): s.kinds.add(t[5:])
            elif t.startswith('mat:'): s.mats.add(t[4:])
            elif t.startswith('sys:'):
                g = [f for n, f in SYSTEMS if n.lower().startswith(t[4:].lower())]
                if not g: raise ValueError(f'нет системы «{t[4:]}»; есть: ' + ', '.join(n for n, _ in SYSTEMS))
                s.figs |= set(parse_figs(g[0]))
            elif re.fullmatch(r'\d+\.p\S+', t): a, b = t.split('.p', 1); s.pos.add((int(a), b))
            elif re.fullmatch(r'\d+\.\d+', t): a, b = t.split('.'); s.uids.add(f'{int(a):02d}.{int(b):03d}')
            elif re.fullmatch(r'\d+\.\d+-(\d+\.)?\d+', t):
                a, b = t.split('-'); f, a = a.split('.'); g, _, b = b.rpartition('.')
                if int(g or f) != int(f): raise ValueError(f'выборка «{t}»: диапазон строк должен быть внутри одного рисунка')
                s.uids |= {f'{int(f):02d}.{k:03d}' for k in range(int(a), int(b) + 1)}
            elif re.fullmatch(r'\d+(-\d+)?', t): s.figs |= set(parse_figs(t))
            else: raise ValueError(f'выборка «{t}» непонятна; можно: 19, 17-20, 19.005, 19.005-19.012, 19.p6, kind:bolt, mat:glass, sys:Двигатель')
    def __call__(s, fig, uid, pos='', kind='', mats=()): return fig in s.figs or uid in s.uids or (fig, str(pos)) in s.pos or kind in s.kinds or bool(s.mats and s.mats & set(mats))
DIRS = {'front': (0, 0), 'rear': (180, 0), 'left': (90, 0), 'right': (-90, 0), 'top': (180, 89.99), 'bottom': (180, -89.99), 'iso': (35, 26), 'iso2': (145, 26), 'iso3': (-35, 26), 'iso4': (-145, 26), 'under': (35, -26)}
def view_axes(d):
    """название направления, 'az,el' или (az,el) в градусах → R (вправо), U (вверх), V (к зрителю) в осях машины"""
    if isinstance(d, str): d = DIRS[d] if d in DIRS else tuple(float(t) for t in d.split(','))
    a, e = math.radians(d[0]), math.radians(d[1]); V = np.array([math.cos(e) * math.cos(a), math.cos(e) * math.sin(a), math.sin(e)]); R = np.cross([0, 0, 1.0], V); R /= np.linalg.norm(R)
    return R, np.cross(V, R), V
# ───────────── разборка в движении: две ступени ─────────────
def stages(sec):
    """ключи анимации [(время с, доля выноса по каталогу, доля выноса частей)]: собрано → разнесено по чертежу → сборки разложены на части (детали при этом расходятся до 1,5 — как в просмотре)"""
    return [(0, 0, 0), (.08 * sec, 0, 0), (.45 * sec, 1, 0), (.53 * sec, 1, 0), (.92 * sec, 1.5, 1), (sec, 1.5, 1)]
# ───────────── упаковка нормалей ─────────────
def oct_pack(n):
    n = np.asarray(n, np.float64); s = np.abs(n).sum(1, keepdims=True); p = n[:, :2] / np.maximum(s, 1e-12)
    p = np.where(n[:, 2:3] < 0, (1 - np.abs(p[:, ::-1])) * np.where(p >= 0, 1.0, -1.0), p); return np.round(np.clip(p, -1, 1) * 32767).astype(np.int16)
def oct_unpack(q):
    p = np.asarray(q).astype(np.float32) / 32767; z = 1 - np.abs(p[:, 0]) - np.abs(p[:, 1]); t = np.maximum(-z, 0)
    n = np.stack([p[:, 0] - np.where(p[:, 0] >= 0, t, -t), p[:, 1] - np.where(p[:, 1] >= 0, t, -t), z], 1); return n / np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-12)
# ───────────── нормали ─────────────
def _components(n, a, b):
    """метки связных компонент графа из n вершин с рёбрами a–b (без scipy: протяжка минимума со сжатием путей)"""
    L = np.arange(n)
    if not len(a): return L
    while True:
        m = np.minimum(L[a], L[b]); K = L.copy(); np.minimum.at(K, L[a], m); np.minimum.at(K, L[b], m); K = K[K]; K = K[K]
        if (K == L).all(): return L
        L = K
def soft_normals(V, F, deg=33.0, flat=26.0):
    """нормали углов [3M,3] сетки V,F. Грани одной вершины сглаживаются, если угол между ними < deg; если одна из граней принадлежит плоскости в 8+ раз большей площади — порог flat
    (фаска 30° у большой плоскости остаётся чёткой, а скругление — гладким).
    Вес грани выбирается в каждой вершине: рядом большая плоскость — площадь плоского участка × угол (плоскость не «заваливается»); участки соизмеримы — угол; ещё и рёбра соизмеримы — формула Макса sinα/(|a||b|), точная для шаров и торов."""
    V = np.asarray(V, np.float64); F = np.asarray(F, np.int64); M = len(F)
    if not M: return np.zeros((0, 3), np.float32)
    P = V[F]; c = np.cross(P[:, 1] - P[:, 0], P[:, 2] - P[:, 0]); l = np.linalg.norm(c, axis=1); fn = c / np.maximum(l, 1e-30)[:, None]; ar = l / 2; good = ar > 1e-9
    # плоские участки: соседние по ребру треугольники с одинаковой нормалью
    i = F.ravel(); j = np.roll(F, -1, 1).ravel(); k = np.minimum(i, j) * len(V) + np.maximum(i, j); o = np.argsort(k, kind='stable'); q = np.flatnonzero(k[o][1:] == k[o][:-1]); fa, fb = o[q] // 3, o[q + 1] // 3
    m = (fn[fa] * fn[fb]).sum(1) > 0.99998; lab = _components(M, fa[m], fb[m]); A = np.bincount(lab, ar, M)[lab]
    e = np.stack([P[:, 1] - P[:, 0], P[:, 2] - P[:, 1], P[:, 0] - P[:, 2]], 1); le = np.maximum(np.linalg.norm(e, axis=2), 1e-12); e /= le[..., None]; lp = np.roll(le, 1, 1); w = np.arccos(np.clip(-(e * np.roll(e, 1, 1)).sum(2), -1, 1)); wm = (np.sin(w) / (le * lp)).ravel(); l0, l1 = np.minimum(le, lp).ravel(), np.maximum(le, lp).ravel(); w = w.ravel()
    # пары углов при общей вершине
    f = np.repeat(np.arange(M), 3); o = np.argsort(i, kind='stable'); vs = i[o]; st = np.r_[0, np.flatnonzero(np.diff(vs)) + 1]; cn = np.diff(np.r_[st, len(vs)]); g = np.repeat(np.arange(len(st)), cn); c_ = cn[g]
    a = np.repeat(np.arange(len(vs)), c_); b = st[g][a] + np.arange(len(a)) - np.repeat(np.cumsum(c_) - c_, c_); fa, fb = f[o][a], f[o][b]; Aa, Ab = A[fa], A[fb]
    big = np.maximum(Aa, Ab) > 8 * np.minimum(Aa, Ab); d = (fn[fa] * fn[fb]).sum(1); lim = np.where(big, math.cos(math.radians(min(flat, deg))), math.cos(math.radians(deg))); m = (d > lim) | ~good[fa]; a = a[m]; b = b[m]; fb = fb[m]
    q = o[b]; s = np.flatnonzero(np.r_[True, a[1:] != a[:-1]]) if len(a) else np.zeros(0, int); red = lambda f_, x: f_.reduceat(x, s); g_ = a[s]; at = np.zeros(len(vs), bool); an = at.copy()      # g_ — углы, у которых есть хоть одна пара (сам угол — всегда)
    even = red(np.maximum, A[fb]) < 4 * red(np.minimum, A[fb]); fine = even & (red(np.maximum, l1[q]) < 6 * red(np.minimum, l0[q])); at[g_] = even; an[g_] = fine
    ww = np.where(good[fb], np.where(an[a], wm[q], np.where(at[a], w[q], w[q] * A[fb])), 0.0); N = np.stack([np.bincount(a, ww * fn[fb, t], len(vs)) for t in range(3)], 1); ln = np.linalg.norm(N, axis=1); bad = ln < 1e-20; N[bad] = fn[f[o][bad]]; ln = np.linalg.norm(N, axis=1); N[ln < 1e-12] = (0, 0, 1)
    N /= np.maximum(np.linalg.norm(N, axis=1, keepdims=True), 1e-12); R = np.empty_like(N); R[o] = N; return R.astype(np.float32)
# ───────────── уточнение сетки ─────────────
def refine(V, F, N, S=None, tol=0.02, levels=4, limit=400000, ang=None, lmin=0.0, cap=0.8):
    """разбить рёбра, лежащие на кривых поверхностях, пока стрела прогиба > tol (мм) или (если задан ang) нормали концов расходятся больше ang° на ребре длиннее lmin — для зеркальных материалов;
    новые точки садятся на гладкую поверхность, заданную нормалями углов.
    Точка на ребре зависит только от самого ребра (на изломе — от касательной к линии излома), поэтому щелей не бывает. → V,F,N,S"""
    V = np.asarray(V, np.float64); F = np.asarray(F, np.int64); N = np.asarray(N, np.float64).reshape(-1, 3, 3); S = np.zeros(len(F), np.uint8) if S is None else np.asarray(S)
    un = lambda x: x / np.maximum(np.linalg.norm(x, axis=-1, keepdims=True), 1e-20)
    for _ in range(levels):
        if len(F) > limit: break
        nt = len(F); a = F; b = np.roll(F, -1, 1); lo = np.minimum(a, b).ravel(); hi = np.maximum(a, b).ravel(); fl = (a > b).ravel(); _, first, ei = np.unique(lo * len(V) + hi, return_index=True, return_inverse=True); ei = ei.ravel(); ne = len(first)
        n0 = N.reshape(-1, 3); n1 = np.roll(N, -1, 1).reshape(-1, 3); nl = np.where(fl[:, None], n1, n0); nh = np.where(fl[:, None], n0, n1)       # нормали стороны на концах lo и hi
        order = np.argsort(ei, kind='stable'); cnt = np.bincount(ei, minlength=ne); st = np.cumsum(cnt) - cnt; s0 = order[st]; s1 = order[st + np.minimum(cnt - 1, 1)]
        P0, P1 = V[lo[s0]], V[hi[s0]]; e = P1 - P0
        def tang(x, y):
            t = np.cross(x, y); l = np.linalg.norm(t, axis=1); m = un(x + y); T = e - (e * m).sum(1)[:, None] * m; c = l > 0.14; u = t[c] / l[c][:, None]; T[c] = (e[c] * u).sum(1)[:, None] * u; k = (x * y).sum(1) < -0.98; T[k] = e[k]; return T
        D = (tang(nl[s0], nl[s1]) - tang(nh[s0], nh[s1])) / 8; dl = np.linalg.norm(D, axis=1); le = np.linalg.norm(e, axis=1); cut = dl > tol
        if ang: ca = math.cos(math.radians(ang)); cut |= (np.minimum((nl[s0] * nh[s0]).sum(1), (nl[s1] * nh[s1]).sum(1)) < ca) & (le > lmin)
        cut &= dl < 0.24 * le
        D *= np.minimum(1, cap / np.maximum(dl, 1e-9))[:, None]      # не дальше cap мм: у длинных почти плоских треугольников кривизна по нормалям ложная — рвались стыки кузова
        if not cut.any(): break
        vid = np.full(ne, -1); vid[cut] = len(V) + np.arange(cut.sum()); V = np.vstack([V, (P0[cut] + P1[cut]) / 2 + D[cut]]); mv = vid[ei].reshape(nt, 3)
        ed = (V[b] - V[a]).reshape(-1, 3); sm = n0 + n1; v = 2 * (ed * sm).sum(1) / np.maximum((ed * ed).sum(1), 1e-20); mn = un(sm + un(sm - v[:, None] * ed)).reshape(nt, 3, 3)      # нормаль в середине стороны (квадратичная PN)
        k = (mv >= 0).sum(1); oF = [F[k == 0]]; oN = [N[k == 0]]; oS = [S[k == 0]]
        def emit(ix, *tri):
            for t in tri: oF.append(np.stack([p for p, _ in t], 1)); oN.append(np.stack([q for _, q in t], 1)); oS.append(S[ix])
        ix = np.flatnonzero(k == 3)
        if len(ix):
            c = [(F[ix, t], N[ix, t]) for t in range(3)]; m = [(mv[ix, t], mn[ix, t]) for t in range(3)]; emit(ix, (c[0], m[0], m[2]), (m[0], c[1], m[1]), (m[2], m[1], c[2]), (m[0], m[1], m[2]))
        ix = np.flatnonzero(k == 1)
        if len(ix):
            r = np.argmax(mv[ix] >= 0, 1); c = [(F[ix, (r + t) % 3], N[ix, (r + t) % 3]) for t in range(3)]; m = (mv[ix, r], mn[ix, r]); emit(ix, (c[0], m, c[2]), (m, c[1], c[2]))
        ix = np.flatnonzero(k == 2)
        if len(ix):
            r = (np.argmin(mv[ix] >= 0, 1) + 1) % 3; c = [(F[ix, (r + t) % 3], N[ix, (r + t) % 3]) for t in range(3)]; m0 = (mv[ix, r], mn[ix, r]); r1 = (r + 1) % 3; m1 = (mv[ix, r1], mn[ix, r1]); emit(ix, (m0, c[1], m1))
            d0 = np.linalg.norm(V[c[0][0]] - V[m1[0]], axis=1) <= np.linalg.norm(V[m0[0]] - V[c[2][0]], axis=1); g = lambda x, q: (x[0][q], x[1][q])
            emit(ix[d0], (g(c[0], d0), g(m0, d0), g(m1, d0)), (g(c[0], d0), g(m1, d0), g(c[2], d0))); q = ~d0; emit(ix[q], (g(c[0], q), g(m0, q), g(c[2], q)), (g(m0, q), g(m1, q), g(c[2], q)))
        F = np.vstack(oF); N = np.vstack(oN); S = np.concatenate(oS)
    return V.astype(np.float32), F.astype(np.int32), N.reshape(-1, 3).astype(np.float32), S
# ───────────── пакет рисунка ─────────────
def write_pack(path, meshes, lows, T, E, P, U, meta, A=None, X=None, W=None, AT=(), AU=()):
    """meshes/lows: списки (V,F,N int16,S) (в lows допускается None); без A, X, W — детали целиком"""
    n = len(P); A = np.full(n, -1) if A is None else A; X = np.zeros((n, 3)) if X is None else X; W = np.zeros(n) if W is None else W; meta.setdefault('names', [''])
    def cat(L):
        L = [m if m is not None else (np.zeros((0, 3), 'f4'), np.zeros((0, 3), 'i4'), np.zeros((0, 2), 'i2'), np.zeros(0, 'u1')) for m in L]; ov = np.cumsum([0] + [len(m[0]) for m in L]); of = np.cumsum([0] + [len(m[1]) for m in L])
        z = [np.concatenate([m[i] for m in L]) if L else np.zeros((0, k), t) if k else np.zeros(0, t) for i, (k, t) in enumerate(((3, 'f4'), (3, 'i4'), (2, 'i2'), (0, 'u1')))]; return (*z, ov, of)
    V, F, N, S, ov, of = cat(meshes); LV, LF, LN, LS, lv, lf = cat(lows); path = os.path.abspath(path); tmp = f'{path}.{os.getpid()}.tmp.npz'; os.makedirs(os.path.dirname(path), exist_ok=True)
    np.savez(tmp, V=V.astype('f4'), F=F.astype('i4'), N=N, S=S, ov=ov, of=of, LV=LV.astype('f4'), LF=LF.astype('i4'), LN=LN, LS=LS, lv=lv, lf=lf, T=np.asarray(T, 'f8').reshape(-1, 4, 4), E=np.asarray(E, 'f8').reshape(-1, 3), P=np.asarray(P, 'i4'), U=np.asarray(U, 'i4'), A=np.asarray(A, 'i4'), X=np.asarray(X, 'f8').reshape(-1, 3), W=np.asarray(W, 'i4'), AT=np.asarray(AT, 'f8').reshape(-1, 4, 4), AU=np.asarray(AU, 'i4'),
             meta=np.frombuffer(json.dumps(meta, ensure_ascii=False).encode('utf-8'), np.uint8)); os.replace(tmp, path)
class Pack:
    """прочитанный пакет: .meta .T .E .P .U .A .X .W .AT .AU, .mesh(i,low) → (V мм, F, N float, S)"""
    def __init__(s, path):
        z = np.load(path); s.path = path; s.meta = json.loads(z['meta'].tobytes().decode('utf-8')); s.fig = s.meta['fig']; s.T, s.E, s.P, s.U = z['T'], z['E'], z['P'], z['U']; s.A, s.X, s.W, s.AT, s.AU = z['A'], z['X'], z['W'], z['AT'], z['AU']; s.names = s.meta['names']; s.ov, s.of, s.lv, s.lf = z['ov'], z['of'], z['lv'], z['lf']; s._z = z; s._a = {}
    def _g(s, k):
        if k not in s._a: s._a[k] = s._z[k]
        return s._a[k]
    def has_low(s, i): return s.lf[i + 1] > s.lf[i]
    def tris(s, i, low=False): return int(s.lf[i + 1] - s.lf[i]) if low and s.has_low(i) else int(s.of[i + 1] - s.of[i])
    def mesh(s, i, low=False):
        p, v, f = ('L', s.lv, s.lf) if low and s.has_low(i) else ('', s.ov, s.of); a, b, c, d = v[i], v[i + 1], f[i], f[i + 1]
        return s._g(p + 'V')[a:b], s._g(p + 'F')[c:d], oct_unpack(s._g(p + 'N')[3 * c:3 * d]), s._g(p + 'S')[c:d]
    def bounds(s):
        """габариты сеток [nm,2,3] в мм"""
        V = s._g('V'); return np.array([(V[a:b].min(0), V[a:b].max(0)) for a, b in zip(s.ov[:-1], s.ov[1:])]).reshape(-1, 2, 3)
    def title(s, k):
        """подпись экземпляра k: часть — «uid поз. P — имя части», деталь целиком — «uid поз.P наименование»"""
        u = s.meta['uids'][s.U[k]]; r = s.meta['rows'][u]; n = s.names[s.W[k]]; p = r['pos'] or '–'; return f'{u} поз. {p} — {n}' if n else f"{u} поз.{p} {r['name']}"
    def groups(s):
        """сборки: {№ поставленной детали: [номера её частей]} — только из двух и более частей"""
        G = {}
        for k, a in enumerate(s.A.tolist()):
            if a >= 0 and s.W[k]: G.setdefault(a, []).append(k)
        return {a: L for a, L in G.items() if len(L) > 1}
    def free(s): s._a = {}; s._z.close()
