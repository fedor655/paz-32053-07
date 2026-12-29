"""build_blend.py — сборка сцены автобуса в Blender 4.0, .blend, рендер ракурсов, GLB.
  "C:/Program Files/Blender Foundation/Blender 4.0/blender.exe" -b --factory-startup -P build_blend.py -- [опции]
 Источник:  --in DIR (папка figNN.pkl, по умолчанию bus/out)  --cache DIR  --figs 1-19,35  --lod full|low|auto  --normals custom|auto  --no-export (не обновлять пакеты)  --open F.blend (взять готовую сцену вместо сборки)
 Результат: --save F.blend (сжатый)  --shots F.json [--only имя,имя] [--outdir DIR] [--engine CYCLES|EEVEE] [--samples N] [--scale 50] [--draft] [--skip] [--time СЕК]  --glb F.glb [--glb-mode inst|nodes|plain] [--split sys|fig]  --anim СЕК (разборка в движении: ключи в .blend и .glb)  --report F.json
Порядок: export.py (наш PY) обновляет пакеты .npz → сцена: на каждую уникальную сетку один mesh, экземпляры — объекты; коллекции система → «NN Рисунок»; свойства объекта uid, code, name, pos, qty, fig, kind, ex (вынос, мм).
Сборка из частей: каждая часть — объект «uid поз. P — имя части» (ещё свойства part и sub — вынос из сборки, мм), вложенный в пустышку «uid поз.P наименование» (коллекция «NN Сборки»); положение части при этом записано в осях машины.
Единицы: в сцене метры (0.001), в JSON ракурсов — мм и градусы в осях машины (X вперёд, Y влево, Z вверх). Формат ракурсов — docs/blend.md и словарь SHOT ниже."""
import bpy, sys, os, json, time, math, argparse, subprocess, ctypes, tempfile
import numpy as np
from mathutils import Matrix, Vector
HERE = os.path.dirname(os.path.abspath(__file__)); BUS = os.path.dirname(HERE); sys.path.insert(0, HERE)
from geo import Pack, Sel, SYSTEMS, MOCKUP, DIRS, parse_figs, default_figs, use_low, system_of, view_axes, refine, stages
import looks
cycles = lambda q: q['engine'].upper().startswith('CYCLES')
for q in (sys.stdout, sys.stderr):
    try: q.reconfigure(encoding='utf-8', errors='replace')
    except Exception: pass
PY = os.environ.get('BUS_PY') or os.path.join(os.path.dirname(BUS), 'venv', 'Scripts', 'python.exe'); T0 = time.time()
SHOT = dict(name='кадр', figs=None, only=None, hide=None, ghost=None, ghost_alpha=.22, explode=0.0, parts=0.0, dir='iso', fit=None, margin=1.07, lens=70.0, ortho=False, cam=None, target=None, up=(0, 0, 1), roll=0.0, fstop=0.0, focus=None, clip=None, res=(1600, 900), scale=100,
            cut=None, studio='soft', floor='auto', light=None, lamps=None, engine='CYCLES', samples=160, noise=.02, denoise='OPTIX', exposure=0.0, look='AgX - High Contrast', bevel=0.0, smooth=.5, bounces=8, labels=None, ids=False)
SHINE = dict(mirror=5, glass=6, lens=6, paint=8, metal=8, cut=10)      # до какого угла между нормалями дробить рёбра (зеркальное — мельче), градусы
class PMC(ctypes.Structure): _fields_ = [('cb', ctypes.c_uint32), ('pf', ctypes.c_uint32)] + [(k, ctypes.c_size_t) for k in ('peak', 'ws', 'a', 'b', 'c', 'd', 'commit', 'pcommit')]
def mem():
    """(сейчас, пик) рабочего набора процесса, МБ"""
    try: p = PMC(); p.cb = ctypes.sizeof(PMC); k = ctypes.windll.kernel32; k.GetCurrentProcess.restype = ctypes.c_void_p; k.K32GetProcessMemoryInfo(ctypes.c_void_p(k.GetCurrentProcess()), ctypes.byref(p), p.cb); return p.ws >> 20, p.peak >> 20
    except Exception: return 0, 0
def say(*a): print(f'[{time.time()-T0:6.1f} с {mem()[0]:5d} МБ]', *a, flush=True)
def cut63(s, room=0):
    """имя Blender: не длиннее 63 байт UTF-8, без разрыва символа"""
    b = s.encode('utf-8'); n = 63 - room; return s if len(b) <= n else b[:n - 3].decode('utf-8', 'ignore').rstrip() + '…'
def quats(R):
    """[n,3,3] поворот·масштаб (возможно с отражением) → кватернионы wxyz, масштаб [n]"""
    d = np.linalg.det(R); s = np.cbrt(np.abs(d)) * np.where(d < 0, -1.0, 1.0); m = R / s[:, None, None]; t = m[:, 0, 0] + m[:, 1, 1] + m[:, 2, 2]
    q = np.sqrt(np.maximum(0, np.stack([1 + t, 1 + 2 * m[:, 0, 0] - t, 1 + 2 * m[:, 1, 1] - t, 1 + 2 * m[:, 2, 2] - t], 1))) / 2; k = q.argmax(1); o = np.empty_like(q); g = lambda a, b: m[:, a, b]
    C = np.stack([np.stack([q[:, 0] ** 2 * 4, g(2, 1) - g(1, 2), g(0, 2) - g(2, 0), g(1, 0) - g(0, 1)], 1), np.stack([g(2, 1) - g(1, 2), q[:, 1] ** 2 * 4, g(0, 1) + g(1, 0), g(0, 2) + g(2, 0)], 1), np.stack([g(0, 2) - g(2, 0), g(0, 1) + g(1, 0), q[:, 2] ** 2 * 4, g(1, 2) + g(2, 1)], 1), np.stack([g(1, 0) - g(0, 1), g(0, 2) + g(2, 0), g(1, 2) + g(2, 1), q[:, 3] ** 2 * 4], 1)], 1)
    o = C[np.arange(len(k)), k]; return o / np.linalg.norm(o, axis=1, keepdims=True), s
def make_mesh(name, V, F, N, S, mats, normals='custom', unit=.001):
    """сетка Blender из массивов; N — нормали углов [3nt,3] (custom) или None (auto smooth 33°)"""
    me = bpy.data.meshes.new(name); nt = len(F); me.vertices.add(len(V)); me.vertices.foreach_set('co', (np.asarray(V, np.float32) * np.float32(unit)).ravel()); me.loops.add(nt * 3); me.loops.foreach_set('vertex_index', np.asarray(F, np.int32).ravel())
    me.polygons.add(nt); me.polygons.foreach_set('loop_start', np.arange(0, nt * 3, 3, dtype=np.int32))
    for m in mats: me.materials.append(m)
    if len(mats) > 1: me.polygons.foreach_set('material_index', np.asarray(S, np.int32))
    me.polygons.foreach_set('use_smooth', np.ones(nt, bool)); me.update(calc_edges=True); me.use_auto_smooth = True
    if normals == 'custom' and N is not None: me.auto_smooth_angle = math.pi; me.normals_split_custom_set(np.asarray(N, np.float32))
    else: me.auto_smooth_angle = math.radians(33)
    return me
def mesh_arrays(me):
    """обратно: (V,F,N,S) из сетки Blender, единицы сцены"""
    V = np.empty(len(me.vertices) * 3, np.float32); me.vertices.foreach_get('co', V); F = np.empty(len(me.loops), np.int32); me.loops.foreach_get('vertex_index', F); me.calc_normals_split(); N = np.empty(len(me.loops) * 3, np.float32); me.loops.foreach_get('normal', N); me.free_normals_split(); S = np.empty(len(me.polygons), np.int32); me.polygons.foreach_get('material_index', S)
    return V.reshape(-1, 3), F.reshape(-1, 3), N.reshape(-1, 3), S
def child(parent, name, **props):
    c = next((k for k in parent.children if k.get('key') == name), None)
    if c is None:
        c = bpy.data.collections.new(cut63(name)); c['key'] = name; parent.children.link(c)
        for k, v in props.items(): c[k] = v
    return c
class Bus:
    """собранный автобус: параллельные массивы по экземплярам (ob, fig, uid, pos, kind, mats, L0 — положение мм, E — вынос мм, X — вынос части из сборки мм, part — имя части, BB — габарит сетки в осях объекта)"""
    def __init__(s, cache='', normals='custom', lod='full'):
        s.cache, s.normals, s.lod = cache, normals, lod; s.ob, s.uid, s.pos, s.kind, s.mats = [], [], [], [], []; s.fig = np.zeros(0, int); s.idx = np.zeros(0, int); s.L0 = np.zeros((0, 3)); s.E = np.zeros((0, 3)); s.X = np.zeros((0, 3)); s.part = []; s.up = {}; s.q = np.zeros(0); s.R = np.zeros((0, 3, 3)); s.BB = np.zeros((0, 2, 3)); s.by = {}; s.cols = {}; s.nmesh = s.ntri = s.itri = 0; s.k = np.zeros(0)
        t = json.load(open(os.path.join(cache, 'mats.json'), encoding='utf-8')) if cache and os.path.exists(os.path.join(cache, 'mats.json')) else json.loads(bpy.context.scene.get('bus_mats', '{}')); s.M = looks.Materials(t); bpy.context.scene['bus_mats'] = json.dumps(t)
        for m in bpy.data.meshes:
            if m.get('hash'): s.by[m['hash']] = m
    def low(s, p, i): return bool(p.has_low(i) and use_low(s.lod, p.meta['parts'][i]['kind']))
    def shown(s):
        """маска «видно по умолчанию»: всё, кроме габаритного макета (рис. 0), если в сцене есть что-то ещё"""
        m = s.fig != 0; return m if m.any() else ~m
    def add_pack(s, p, root=None):
        """добавить пакет: сетки (с дедупликацией по хэшу) и объекты; возвращает номера новых экземпляров"""
        me = p.meta; parts = me['parts']; bb = p.bounds(); datas = []; s._n = None
        for i, q in enumerate(parts):
            lo = s.low(p, i); h = q['hash'] + ('L' if lo else '')
            if h not in s.by:
                V, F, N, S = p.mesh(i, lo); u = next((me['uids'][k] for k, n in zip(p.U, p.P) if n == i), ''); m = make_mesh(cut63(f"{u} {me['rows'].get(u, {}).get('name', '')}" + (' (упр.)' if lo else ''), 5), V, F, N, S, [s.M.get(x) for x in q['mats']], s.normals); m['hash'] = h; s.by[h] = m; s.nmesh += 1; s.ntri += len(F)
            datas.append(s.by[h])
        p.free(); sc = bpy.context.scene.collection; col = root or child(child(sc, system_of(me['fig'])), f"{me['fig']:02d} {me['title']}", fig=me['fig'], title=me['title']); s.cols.setdefault(me['fig'], col); n0 = len(s.ob); cnt = {}; new = bpy.data.objects.new; link = col.objects.link; base = {}; hold = {}; many = p.groups() if me['fig'] >= 0 else {}
        if many:                                             # пустышки сборок — в своей коллекции, чтобы не мешать быстрым операциям над деталями
            ce = bpy.data.collections.new(cut63(f"{me['fig']:02d} Сборки")); col.children.link(ce); ce['key'] = 'Сборки'; ne = {}
            for a, L in many.items():
                u = me['uids'][p.AU[a]]; r = me['rows'][u]; c = ne[u] = ne.get(u, 0) + 1; b = cut63(f"{u} поз.{r['pos'] or '–'} {r['name']}", 5); h = new(b if c == 1 else f'{b}.{c:03d}', None); M = p.AT[a].copy(); M[:3, 3] *= .001; h.empty_display_size = .03; h.empty_display_type = 'PLAIN_AXES'; h.matrix_world = Matrix(M.tolist()); h['row'] = u; h['code'] = r['code']; h['name'] = r['name']; h['parts'] = len(L); h['ex'] = p.E[L[0]].tolist(); ce.objects.link(h); hold[a] = (h, Matrix(M.tolist()).inverted())
        for k, (P, U) in enumerate(zip(p.P.tolist(), p.U.tolist())):
            u = me['uids'][U]; r = me['rows'][u]; w = int(p.W[k]); b = (u, w); c = cnt[b] = cnt.get(b, 0) + 1
            if b not in base: base[b] = cut63(p.title(k), 5)
            f = me['src'][k][0] if me['fig'] < 0 else me['fig']; o = new(base[b] if c == 1 else f'{base[b]}.{c:03d}', datas[P]); o['uid'] = u; o['code'] = r['code']; o['name'] = r['name']; o['pos'] = r['pos']; o['qty'] = r['qty']; o['fig'] = f; o['kind'] = parts[P]['kind']; o['ex'] = p.E[k].tolist(); s.part.append(p.names[w])
            if w: o['part'] = p.names[w]; o['sub'] = p.X[k].tolist()
            h = hold.get(int(p.A[k]))
            if h: o.parent = h[0]; o.matrix_parent_inverse = h[1]; s.up[len(s.ob)] = h[0]      # с обратной матрицей пустышки положение части остаётся в осях машины
            o.rotation_mode = 'QUATERNION'; link(o); s.ob.append(o); s.uid.append(u); s.pos.append(r['pos']); s.kind.append(parts[P]['kind']); s.mats.append(tuple(parts[P]['mats']))
        n = len(p.P); s.itri += sum(p.tris(i, s.low(p, i)) for i in p.P.tolist()); T = p.T; q, sc_ = quats(T[:, :3, :3]) if n else (np.zeros((0, 4)), np.zeros(0)); L = T[:, :3, 3] * .001
        if len(col.objects) == n:
            for k, a in (('location', L), ('rotation_quaternion', q), ('scale', np.repeat(sc_[:, None], 3, 1))): col.objects.foreach_set(k, a.astype(np.float32).ravel())
        else:
            for o, a, b, c in zip(s.ob[n0:], L, q, sc_): o.location = a; o.rotation_quaternion = b; o.scale = (c, c, c)
        s.fig = np.r_[s.fig, np.array([o['fig'] for o in s.ob[n0:]], int)]; s.idx = np.r_[s.idx, np.arange(n)]; s.L0 = np.vstack([s.L0, T[:, :3, 3]]); s.k = np.r_[s.k, np.zeros(n)]; s.q = np.r_[s.q, np.zeros(n)]; s.X = np.vstack([s.X, p.X]); s.E = np.vstack([s.E, p.E]); s.R = np.vstack([s.R, T[:, :3, :3]]); s.BB = np.vstack([s.BB, bb[p.P]]) if n else s.BB; return np.arange(n0, n0 + n)
    def adopt(s):
        """подхватить уже собранную сцену (после --open)"""
        sc = bpy.context.scene; cs = {}; O = []
        def walk(c):
            if 'fig' in c: s.cols[c['fig']] = c; O.extend(o for o in c.objects if 'uid' in o)
            for k in c.children: walk(k)
        walk(sc.collection); num = {}; idx = []; s.ob = O; s.up = {i: o.parent for i, o in enumerate(O) if o.parent}; s.still(); s.ob = []
        for o in O:
            u = o['uid']; m = o.data; s.ob.append(o); s.uid.append(u); s.pos.append(o['pos']); s.kind.append(o['kind']); s.part.append(o.get('part', '')); s.mats.append(tuple(x.get('bus_key', '') for x in m.materials))
            if m.name not in cs: B = np.array(o.bound_box) * 1000; cs[m.name] = (B.min(0), B.max(0))
        s.fig = np.array([o['fig'] for o in O], int); [(idx.append(num.get(f, 0)), num.__setitem__(f, idx[-1] + 1)) for f in s.fig.tolist()]; s.idx = np.array(idx, int); s.E = np.array([list(o['ex']) for o in O]).reshape(-1, 3); W = np.array([o.matrix_basis for o in O]).reshape(-1, 4, 4); s.R = W[:, :3, :3]; s.X = np.array([list(o.get('sub', (0, 0, 0))) for o in O]).reshape(-1, 3); s.k = np.full(len(O), float(sc.get('explode', 0))); s.q = np.full(len(O), float(sc.get('explode_parts', 0))); s.L0 = W[:, :3, 3] * 1000 - s.E * s.k[:, None] - s.X * s.q[:, None]; s.BB = np.array([cs[o.data.name] for o in O]).reshape(-1, 2, 3); s.nmesh = len(cs); s.ntri = sum(len(bpy.data.meshes[n].polygons) for n in cs); s.itri = sum(len(o.data.polygons) for o in O)
    # — управление видимостью и разносом —
    def pick(s, spec, fine=False):
        """маска экземпляров по выборке (см. geo.Sel); fine — только по строкам, позициям, видам и материалам, без целых рисунков"""
        f = Sel(spec); f.figs = set() if fine else f.figs; r = range(len(s.ob)); return np.array([f(int(s.fig[i]), s.uid[i], s.pos[i], s.kind[i], s.mats[i]) for i in r], bool)
    def at(s, ix):
        """положение экземпляров с учётом разноса, мм"""
        return s.L0[ix] + s.E[ix] * s.k[ix, None] + s.X[ix] * s.q[ix, None]
    def explode(s, k, q=0.0):
        """раздвинуть экземпляры: положение = L0 + k·вынос по каталогу + q·вынос части из сборки; k, q — число или массив по экземплярам"""
        k, q = (np.broadcast_to(np.asarray(t, float), len(s.ob)).copy() for t in (k, q))
        if (s.k == k).all() and (s.q == q).all(): return
        s.k, s.q = k, q; P = s.at(slice(None)) * .001
        for c in {c.name: c for c in s.cols.values()}.values():
            ix = s.order(c)
            if not len(ix): continue
            if ix.min() >= 0: c.objects.foreach_set('location', P[ix].astype(np.float32).ravel()); c.objects[0].location = P[ix[0]]
            else:
                for o, i in zip(c.objects, ix):
                    if i >= 0: o.location = P[i]
        bpy.context.scene['explode'] = float(k[0]) if len(k) else 0.0; bpy.context.scene['explode_parts'] = float(q[0]) if len(q) else 0.0
    def still(s):
        """убрать ключи разборки: для кадров положения задаёт explode"""
        if not bpy.data.actions.get('Разборка'): return
        bpy.context.scene.frame_set(1); [o.animation_data_clear() for o in [*s.ob, *set(s.up.values())]]; bpy.data.batch_remove([a for a in bpy.data.actions if a.name.startswith('Разборка')])
    def animate(s, sec, fps=30):
        """ключи разборки: детали и пустышки сборок расходятся по каталогу, затем части — внутри сборок (см. geo.stages)"""
        sc = bpy.context.scene; sc.render.fps = fps; K = stages(sec); t = np.array([k[0] for k in K]) * fps + 1; a, b = np.array([k[1] for k in K]), np.array([k[2] for k in K]); sc.frame_start = 1; sc.frame_end = int(math.ceil(t[-1])); done = set(); n = 0; m = len(K)
        def key(o, L):
            c = bpy.data.actions.new('Разборка'); o.animation_data_create().action = c
            for j in range(3): f = c.fcurves.new('location', index=j, action_group='Разборка'); f.keyframe_points.add(m); P = f.keyframe_points; P.foreach_set('co', np.stack([t, L[:, j]], 1).astype(np.float32).ravel()); P.foreach_set('interpolation', np.full(m, 12)); P.foreach_set('easing', np.full(m, 3)); f.update()      # синус, плавно с обеих сторон
        for i, o in enumerate(s.ob):
            h = s.up.get(i); e = s.E[i] if h is None else np.zeros(3)
            if h is not None and h.name not in done: done.add(h.name); (key(h, np.array(h.location) + np.outer(a, s.E[i]) * .001), n := n + 1) if s.E[i].any() else None
            if e.any() or s.X[i].any(): key(o, (s.L0[i] + np.outer(a, e) + np.outer(b, s.X[i])) * .001); n += 1
        return n
    def order(s, c):
        """номера экземпляров в порядке объектов коллекции c (−1 — чужой объект)"""
        n = len(s.ob)
        if getattr(s, '_n', None) != n: s._at = {o.name: i for i, o in enumerate(s.ob)}; s._ord = {}; s._n = n
        if c.name not in s._ord or len(s._ord[c.name]) != len(c.objects): s._ord[c.name] = np.array([s._at.get(o.name, -1) for o in c.objects], int)
        return s._ord[c.name]
    def flag(s, prop, a, other=0):
        """записать свойство (да/нет или целое) всем экземплярам разом (поштучно — в 100 раз медленнее); other — значение для посторонних объектов коллекций"""
        for c in {c.name: c for c in s.cols.values()}.values():
            ix = s.order(c)
            if len(ix): c.objects.foreach_set(prop, np.where(ix < 0, a.dtype.type(other), a[ix])); o = c.objects[0]; setattr(o, prop, getattr(o, prop))
    def visible(s, m):
        """показать на рендере экземпляры маски m, остальные скрыть"""
        s.flag('hide_render', ~m, True)
    def viewport(s, on):
        """выключить коллекции систем во вьюпорте на время рендера: сцена не вычисляется дважды (−0,5 ГБ на полном автобусе)"""
        for c in bpy.context.scene.collection.children:
            if c.name not in ('Студия', 'Камеры'): c.hide_viewport = not on
    def corners(s, m):
        """углы габаритных ящиков экземпляров маски m, мм"""
        ix = np.flatnonzero(m); C = np.array([[x, y, z] for x in (0, 1) for y in (0, 1) for z in (0, 1)]); B = s.BB[ix]; Q = B[:, None, 0] + (B[:, None, 1] - B[:, None, 0]) * C[None]; return (np.einsum('nij,nkj->nki', s.R[ix], Q) + s.at(ix)[:, None]).reshape(-1, 3)
    def lowest(s, m):
        """точная нижняя отметка экземпляров маски m, мм: вершины проверяются только у тех, чей габаритный ящик ниже уже найденного минимума"""
        ix = np.flatnonzero(m); z = s.corners(m)[:, 2].reshape(-1, 8).min(1); best = 1e18; vs = {}
        for j in np.argsort(z):
            if z[j] >= best: break
            i = ix[j]; me = s.ob[i].data
            if me.name not in vs: v = np.empty(len(me.vertices) * 3, np.float32); me.vertices.foreach_get('co', v); vs[me.name] = v.reshape(-1, 3) * 1000
            best = min(best, float((vs[me.name] @ s.R[i][2]).min() + s.at(i)[2]))
        return best
    def truncate(s, n):
        """убрать временные экземпляры (срез), добавленные последними"""
        s._n = None
        bpy.data.batch_remove(s.ob[n:])      # поштучно — секунды: каждое удаление перестраивает связи всей сцены
        del s.ob[n:], s.uid[n:], s.pos[n:], s.kind[n:], s.mats[n:], s.part[n:]; s.fig, s.idx, s.L0, s.k, s.q, s.E, s.X, s.R, s.BB = (a[:n] for a in (s.fig, s.idx, s.L0, s.k, s.q, s.E, s.X, s.R, s.BB))
# ───────────── ракурс ─────────────
def autofit(P, R, U, V, tx, ty, margin, ortho=False):
    """камера по облаку точек P (мм): центр кадра и дальность, чтобы всё влезло; → положение камеры, ширина кадра (орто)"""
    c = (P.min(0) + P.max(0)) / 2; Q = (P - c) @ np.stack([R, U, V], 1); x, y, z = Q.T
    if ortho: w = max(np.ptp(x), np.ptp(y) * tx / ty) * margin; o = c + R * (x.max() + x.min()) / 2 + U * (y.max() + y.min()) / 2; return o + V * (z.max() + max(w, np.ptp(z)) + 100), w
    tx, ty = tx / margin, ty / margin; a, b = (x + z * tx).max(), (-x + z * tx).max(); e, f = (y + z * ty).max(), (-y + z * ty).max(); d = max((a + b) / 2 / tx, (e + f) / 2 / ty); return c + R * (a - b) / 2 + U * (e - f) / 2 + V * d, 0
def look_at(pos, V, up, roll=0):
    """матрица камеры: смотрит против V (V — к зрителю)"""
    V = np.asarray(V, float) / np.linalg.norm(V); up = np.asarray(up, float); R = np.cross(up, V); R = R if np.linalg.norm(R) > 1e-6 else np.cross((1, 0, 0), V); R /= np.linalg.norm(R); U = np.cross(V, R); a = math.radians(roll); R, U = R * math.cos(a) + U * math.sin(a), U * math.cos(a) - R * math.sin(a); M = np.eye(4); M[:3, 0], M[:3, 1], M[:3, 2], M[:3, 3] = R, U, V, np.asarray(pos) * .001; return Matrix(M.tolist())
class Stage:
    """сцена с автобусом и студией: shoot(ракурс) — поставить кадр и (по желанию) отрендерить"""
    def __init__(s, bus, over=None): s.bus = bus; s.over = over or {}; s.studio = looks.Studio(); s.gpu = None; s.times = {}
    def camera(s, name):
        n = cut63('Кам ' + name); o = bpy.data.objects.get(n)
        if o is None: o = bpy.data.objects.new(n, bpy.data.cameras.new(n)); c = child(bpy.context.scene.collection, 'Камеры'); c.objects.link(o)
        return o
    def setup(s, d):
        """подготовить кадр: видимость, разнос, срез, камера, свет → (параметры, список откатов). При ошибке сцена возвращается как была"""
        undo = []
        try: return s._setup(d, undo), undo
        except BaseException:
            for f in reversed(undo): f()
            raise
    def _setup(s, d, undo):
        q = {**SHOT, **d, **s.over}; b = s.bus; n0 = len(b.ob)
        bad = [k for k in d if k not in SHOT]
        if bad: raise SystemExit(f"ракурс «{q['name']}»: неизвестные ключи {bad}; допустимы {list(SHOT)}")
        lb = q['labels']; LK = ('az', 'key', 'fill', 'rim', 'top', 'head', 'env')
        for w, x, ok in (('studio', q['studio'], list(looks.STYLES)), ('dir', q['dir'] if isinstance(q['dir'], str) and ',' not in q['dir'] else 'iso', list(DIRS)), ('labels', lb if isinstance(lb, str) else 'pos', ['pos', 'uid', 'name', 'fig']), *(('light', k, LK) for k in q['light'] or {})):
            if x not in ok: raise SystemExit(f"{w}: нет «{x}»; есть: {', '.join(ok)}")
        vis = (b.shown() if q['only'] is None else np.ones(n0, bool)) if q['figs'] is None else b.pick(q['figs'])
        if q['only'] is not None: vis &= b.pick(q['only'])
        if q['hide'] is not None: vis &= ~b.pick(q['hide'])
        gh = np.zeros(n0, bool)
        if q['ghost'] is not None: gh = b.pick(q['ghost']) & ~(vis if q['figs'] is not None or q['only'] is not None else gh) | b.pick(q['ghost'], True) & ~b.pick(q['only'], True); vis = vis | gh      # строка в ghost сильнее рисунка в figs, строка в only — сильнее всего
        if not vis.any(): raise SystemExit(f"ракурс «{q['name']}»: ничего не видно")
        head = None
        if q['cut']:
            t = time.time(); inst = {}; c = q['cut']; c = dict(plane=c) if isinstance(c, str) else dict(planes=c) if isinstance(c, (list, tuple)) else c; bad = [k for k in c if k not in ('plane', 'planes', 'whole', 'only', 'cap')]; keys = set(b.by); cnt = b.nmesh, b.ntri, b.itri
            if bad: raise SystemExit(f"ракурс «{q['name']}»: в cut неизвестные ключи {bad}; допустимы plane, planes, whole, only, cap")
            for i in np.flatnonzero(vis & ~gh): inst.setdefault(int(b.fig[i]), []).append(int(b.idx[i]))
            lost = [f for f in inst if not os.path.exists(os.path.join(b.cache, f'fig{f:02d}.npz'))]
            if lost: raise SystemExit(f'срез: нет пакетов рисунков {lost} в {b.cache} — запустите export.py')
            pl = [parse_plane(p) for p in (c.get('planes') or [c.get('plane')])]; tmp = os.path.join(b.cache, f'_cut_{os.getpid()}')
            with open(tmp + '.json', 'w', encoding='utf-8') as h: json.dump(dict(cache=b.cache, inst=inst, planes=pl, whole=c.get('whole'), only=c.get('only'), cap=c.get('cap', 'real'), out=tmp + '.npz'), h)
            try: run_py('--cut', tmp + '.json')
            finally: os.remove(tmp + '.json')
            head = sum((np.array(p['n']) / np.linalg.norm(p['n']) for p in pl), np.zeros(3)); p = Pack(tmp + '.npz'); dr = {(f, i) for f, i in p.meta['drop']}; vis &= np.array([(f, i) not in dr for f, i in zip(b.fig.tolist(), b.idx.tolist())], bool); col = child(bpy.context.scene.collection, 'Срез'); new = b.add_pack(p, root=col); vis = np.r_[vis, np.ones(len(new), bool)]; gh = np.r_[gh, np.zeros(len(new), bool)]; os.remove(tmp + '.npz')
            def back():
                b.truncate(n0); b.cols.pop(-1, None); bpy.data.collections.remove(col); b.nmesh, b.ntri, b.itri = cnt
                for h in [h for h in b.by if h not in keys]: del b.by[h]
                purge()
            undo.append(back); s.times['срез'] = time.time() - t
        def share(v):
            K = np.zeros(len(b.ob))
            for w, k in (v if isinstance(v, dict) else {None: v}).items(): K[~gh if w is None else b.pick(w)] = float(k)
            return K
        # разнос: число — всем обычным деталям, {выборка: число} — только названным; «призраки» остаются на месте
        b.explode(share(q['explode']), share(q['parts']))
        b.visible(vis & ~gh)
        solid = vis & ~gh if (vis & ~gh).any() else vis; fit = solid if q['fit'] is None else (vis & b.pick(q['fit'])); fit = fit if fit.any() else solid; P = b.corners(fit); A = b.corners(solid); W, H = (int(round(x * q['scale'] / 100)) for x in q['res']); tx = 18.0 / q['lens']; ty = tx * H / W; w = 0
        if q['cam'] is not None:
            pos = np.array(q['cam'], float); tg = np.array(q['target'] if q['target'] is not None else (P.min(0) + P.max(0)) / 2, float); V = (pos - tg) / np.linalg.norm(pos - tg); w = q['ortho'] if q['ortho'] and q['ortho'] is not True else 0
            if q['ortho'] is True: w = 2 * tx * np.linalg.norm(pos - tg)
        else:
            R, U, V = view_axes(tuple(q['dir']) if isinstance(q['dir'], (list, tuple)) else q['dir']); pos, w = autofit(P, R, U, V, tx, ty, q['margin'], bool(q['ortho'])); w = q['ortho'] if q['ortho'] and q['ortho'] is not True else w
            if q['target'] is not None: c = np.array(q['target'], float); pos = c + V * ((pos - c) @ V)
        cam = s.camera(q['name']); C = cam.data; cam.matrix_world = look_at(pos, V, q['up'], q['roll']); C.sensor_fit = 'HORIZONTAL'; C.sensor_width = 36; C.lens = q['lens']; C.type = 'ORTHO' if q['ortho'] else 'PERSP'; dep = ((pos - A) @ V)
        if q['ortho']: C.ortho_scale = w * .001
        C.clip_start, C.clip_end = (x * .001 for x in q['clip']) if q['clip'] else (max(1e-4, dep.min() * .0005 if dep.min() > 0 else 1e-3), max(dep.max(), 1) * .001 * 60); C.dof.use_dof = q['fstop'] > 0; f = q['focus']
        if q['fstop'] > 0: C.dof.aperture_fstop = q['fstop']; c = (P.min(0) + P.max(0)) / 2; F = c if f is None else np.array(f, float) if isinstance(f, (list, tuple)) and not isinstance(f[0], str) else c + V * f if isinstance(f, (int, float)) else (lambda Z: (Z.min(0) + Z.max(0)) / 2)(b.corners(vis & b.pick(f))); C.dof.focus_distance = float((pos - F) @ V) * .001
        if head is not None: h = head / max(np.linalg.norm(head), 1e-9); up = np.array(cam.matrix_world)[:3, 1]; rt = np.array(cam.matrix_world)[:3, 0]; head = (V + (.9 * h if h @ V > -.3 else 0) + .45 * up - .30 * rt).tolist()      # свет в проём: между камерой и нормалью среза
        px = (0.0, w * .001 / W) if q['ortho'] else (2 * tx / W, 0.0); b.M.tune(*px, q['bevel'] if cycles(q) else 0); c = (A.min(0) + A.max(0)) / 2; rad = np.linalg.norm(A.max(0) - A.min(0)) / 2; el = math.degrees(math.asin(max(-1, min(1, V[2])))); fl = None if q['floor'] is False or el < -2 else b.lowest(vis) - rad * 1e-4 if q['floor'] in ('auto', True, None) else float(q['floor'])
        s.film = s.studio.fit(c * .001, max(rad, 1) * .001, None if fl is None else fl * .001, math.degrees(math.atan2(V[1], V[0])), q['studio'], q['light'], el, head); s.studio.lamps(q['lamps']); bpy.context.scene.camera = cam; q.update(W=W, H=H, pos=pos, V=V, px=px, vis=vis, gh=gh)
        i = np.flatnonzero(solid); d = np.linalg.norm(b.BB[i, 1] - b.BB[i, 0], axis=1); q['glass'] = any(d[j] > rad * .15 and any(looks.kind(m) in ('glass', 'lens') for m in b.mats[i[j]]) for j in range(len(i))); return q
    def smooth(s, q, budget=4e6):
        """уточнить сетки видимых деталей, чтобы граница кривых поверхностей отличалась от гладкой не более чем на smooth пикселя (у «призраков» — вдвое грубее). Детали вне кадра не трогаются; budget — предел добавки, треугольников"""
        b = s.bus; t = time.time(); near = {}; ix = np.flatnonzero(q['vis']); L = b.at(ix); sc = np.cbrt(np.abs(np.linalg.det(b.R[ix]))); r = np.linalg.norm(b.BB[ix, 1] - b.BB[ix, 0], axis=1) / 2 * sc; c = np.einsum('nij,nj->ni', b.R[ix], b.BB[ix].mean(1)) + L
        M = np.array(bpy.context.scene.camera.matrix_world); d = c - q['pos']; x, y, z = d @ M[:3, 0], d @ M[:3, 1], -(d @ M[:3, 2]); tx = q['px'][0] * q['W'] / 2; hw = q['px'][1] * q['W'] * 500; k = q['H'] / q['W']; f = np.maximum(z, 0) * tx + hw; inside = (np.abs(x) < f + r * 1.5) & (np.abs(y) < f * k + r * 1.5) & (z > -r)
        D = np.maximum(np.linalg.norm(d, axis=1) - r, r * .02 + 1) * .001; u = np.where(inside, (D * q['px'][0] + q['px'][1]) / sc, 1e9) * np.where(q['gh'][ix], 2.0, 1.0)
        for i, p in zip(ix.tolist(), u.tolist()): m = b.ob[i].data; e = near.setdefault(m.name, [m, 1e9, [], i]); e[1] = min(e[1], p); e[2].append(b.ob[i])
        made = []; n = 0
        for m, p, O, i in sorted(near.values(), key=lambda e: e[1]):
            tol = max(p * (q['smooth'] or .5), 2e-7)
            if np.ptp(b.BB[i], axis=0).max() * 2e-5 < tol or n > budget: continue            # деталь в десяток пикселей — уточнять нечего
            sh = min((SHINE.get(x.get('bus_kind'), 14) if x else 14) for x in m.materials) if len(m.materials) else 14; V, F, N, S = mesh_arrays(m); a = refine(V, F, N, S, tol, levels=4, limit=300000, ang=sh, lmin=p * 5, cap=8e-4)
            if len(a[1]) == len(F): continue
            r_ = make_mesh(m.name + '~', *a, list(m.materials), unit=1.0); made.append((m, r_, O)); n += len(a[1]) - len(F)
            for o in O: o.data = r_
        s.times['уточнение'] = time.time() - t; say(f'  уточнено сеток {len(made)}: +{n} треуг., {time.time()-t:.1f} с') if made else None
        def undo():
            for m, r_, O in made:
                for o in O: o.data = m
            bpy.data.batch_remove([r_ for _, r_, _ in made])
        return undo
    def render(s): bpy.ops.render.render(write_still=True)
    def device(s):
        """включить OptiX, иначе CUDA, иначе процессор"""
        if s.gpu is None:
            pr = bpy.context.preferences.addons['cycles'].preferences; s.gpu = 'CPU'
            for ty in ('OPTIX', 'CUDA'):
                try:
                    pr.compute_device_type = ty; pr.get_devices(); L = [d for d in pr.devices if d.type == ty]
                    if L:
                        for d in pr.devices: d.use = d.type == ty
                        s.gpu = ty; break
                except Exception: pass
        return s.gpu
    def ghost(s, q, out):
        """«призраки» — отдельный проход поверх готового кадра: до трёх слоёв поверхностей, полупрозрачная заливка, к контуру плотнее, изломы и края обведены. Обычные детали их закрывают, а поверх обычных деталей призрак вдвое слабее; ни теней, ни отражений призраки не дают"""
        t = time.time(); b = s.bus; sc = bpy.context.scene; r = sc.render; f = r.image_settings; c = sc.cycles; vl = bpy.context.view_layer; fl = s.studio.floor; h = fl.hide_render; e = out[:-4] + '.gh.exr'; b.visible(q['vis']); b.flag('pass_index', q['gh'].astype(np.int32)); fl.hide_render = True; vl.material_override = looks.xray()
        r.engine = 'CYCLES'; c.device = 'CPU' if s.device() == 'CPU' else 'GPU'; c.samples = 24; c.use_adaptive_sampling = False; c.use_denoising = False; c.max_bounces = 0; c.transparent_max_bounces = 10; r.film_transparent = True; f.file_format = 'OPEN_EXR'; f.color_mode = 'RGBA'; f.color_depth = '16'; r.filepath = e
        try: s.render()
        finally: vl.material_override = None; b.flag('pass_index', np.zeros(len(b.ob), np.int32)); fl.hide_render = h; f.file_format = 'PNG'; f.color_depth = '8'
        G = pixels(e); os.remove(e); A = np.ones(G.shape[:2], np.float32); k = float(q['ghost_alpha']) / .22
        for i, w in enumerate((1.0, .55, .32)): a = G[..., i]; gy, gx = np.gradient(a); A *= 1 - w * np.clip((a + np.clip(np.hypot(gx, gy) * 2.4 - .05, 0, .55)) * k, 0, .95)
        A = (1 - A) * (1 - .5 * G[..., 3]); P = pixels(out); col = np.array(looks.STYLES[q['studio']].get('ghost', (52, 80, 116)), np.float32) / 255; o = P[..., 3] + A - P[..., 3] * A; P[..., :3] = (P[..., :3] * (P[..., 3] * (1 - A))[..., None] + col * A[..., None]) / np.maximum(o, 1e-6)[..., None]; P[..., 3] = o; save_png(out, P, s.film['alpha'] and not s.film['white']); s.times['призраки'] = time.time() - t
    def idmap(s, q, out):
        """карта экземпляров кадра (Workbench, цвет объекта = номер) → NAME.ids.png + NAME.json; при labels — выноски NAME_lab.png"""
        b = s.bus; sc = bpy.context.scene; r = sc.render; v = sc.view_settings; ob = [o for o, m in zip(b.ob, (q['vis'] & ~q['gh']).tolist()) if m]; hid = [o for o, m in zip(b.ob, (q['vis'] & q['gh']).tolist()) if m] + [s.studio.floor]; old = [tuple(o.color) for o in ob]; h0 = [o.hide_render for o in hid]; keep = (r.engine, r.film_transparent, v.view_transform, v.look, v.exposure, r.dither_intensity, r.filter_size); t = out[:-4]
        for k, o in enumerate(ob, 1): o.color = ((k & 255) / 255, (k >> 8 & 255) / 255, (k >> 16) / 255, 1)
        for o in hid: o.hide_render = True
        r.engine = 'BLENDER_WORKBENCH'; sh = sc.display.shading; sh.light = 'FLAT'; sh.color_type = 'OBJECT'; sh.show_cavity = sh.show_shadows = sh.show_object_outline = sh.show_specular_highlight = False; sc.display.render_aa = 'OFF'; r.film_transparent = True; v.view_transform = 'Raw'; v.look = 'None'; v.exposure = 0; r.dither_intensity = 0; r.filter_size = 0; f = r.image_settings; f.file_format = 'OPEN_EXR'; f.color_mode = 'RGBA'; f.color_depth = '32'; r.filepath = t + '.ids.exr'; dof = sc.camera.data.dof.use_dof; sc.camera.data.dof.use_dof = False; r.resolution_percentage = 200 if q['W'] * q['H'] < 3.2e6 else 100      # двойная карта — гладкие контуры
        bpy.ops.render.render(write_still=True); sc.camera.data.dof.use_dof = dof; r.resolution_percentage = 100; a = pixels(t + '.ids.exr')[::-1]; os.remove(t + '.ids.exr'); c = np.round(a[..., :3] * 255).astype(np.uint32); ids = np.where(a[..., 3] > .5, c[..., 0] | c[..., 1] << 8 | c[..., 2] << 16, 0); np.save(t + '.ids.npy', ids.astype(np.uint32))
        for o, c in zip(ob, old): o.color = c
        for o, h in zip(hid, h0): o.hide_render = h
        r.engine, r.film_transparent, v.view_transform, v.look, v.exposure, r.dither_intensity, r.filter_size = keep; f.file_format = 'PNG'; f.color_depth = '8'; M = np.array(sc.camera.matrix_world); by = q['labels'] if isinstance(q['labels'], str) else 'pos'
        json.dump(dict(image=os.path.basename(out), W=q['W'], H=q['H'], by=by, camera=dict(pos=(M[:3, 3] * 1000).round(3).tolist(), right=M[:3, 0].tolist(), up=M[:3, 1].tolist(), back=M[:3, 2].tolist(), lens=q['lens'], sensor=36, ortho_mm=q['px'][1] * q['W'] * 1000), items=[dict(uid=o['uid'], pos=o['pos'], name=o['name'], fig=o['fig'], **({'part': o['part']} if 'part' in o else {})) for o in ob]), open(t + '.json', 'w', encoding='utf-8'), ensure_ascii=False); run_py(t + '.json', '--by', by, *([] if q['labels'] else ['--no-draw']), script='callouts.py')
    def shoot(s, d, outdir, render=True, draft=False):
        t0 = time.time(); q, undo = s.setup(d); t1 = time.time()
        try: out = s._shoot(q, undo, outdir, render, draft)
        finally:
            t2 = time.time()
            for f in reversed(undo): f()
            s.times['откат'] = time.time() - t2
        if render: say(f"кадр «{q['name']}» {q['W']}×{q['H']} {'CYCLES/' + s.gpu if cycles(q) else 'EEVEE'}: видно {int(q['vis'].sum())} экз.; подготовка {t1-t0:.1f} с, рендер {t2-t1:.1f} с; ОЗУ пик {mem()[1]} МБ → {out}")
        s.times[q['name']] = round(t2 - t0, 1); return out
    def _shoot(s, q, undo, outdir, render, draft):
        if render and q['smooth']: undo.append(s.smooth(q))
        s.bus.M.mode(not cycles(q)); sc = bpy.context.scene; r = sc.render; r.resolution_x, r.resolution_y, r.resolution_percentage = q['W'], q['H'], 100; r.film_transparent = s.film['alpha']; r.image_settings.file_format = 'PNG'; r.image_settings.color_mode = 'RGBA' if s.film['alpha'] else 'RGB'; r.image_settings.compression = 40; v = sc.view_settings; v.view_transform = 'AgX'; v.exposure = q['exposure'] + s.film['exp']
        try: v.look = q['look']
        except Exception: v.look = 'None'
        if cycles(q):
            r.engine = 'CYCLES'; c = sc.cycles; g = s.device(); c.device = 'CPU' if g == 'CPU' else 'GPU'; c.samples = 32 if draft else q['samples']; c.use_adaptive_sampling = True; c.adaptive_threshold = .08 if draft else q['noise']; c.adaptive_min_samples = min(48, c.samples // 2); c.use_denoising = bool(q['denoise']); c.denoiser = 'OPTIX' if q['denoise'] == 'OPTIX' and g == 'OPTIX' else 'OPENIMAGEDENOISE'; c.denoising_input_passes = 'RGB' if q['glass'] else 'RGB_ALBEDO_NORMAL'      # на стекле вспомогательные проходы шумят, и шумодав сохраняет этот шум
            c.max_bounces = q['bounces'] + 4; c.diffuse_bounces = 3; c.glossy_bounces = 5; c.transmission_bounces = q['bounces'] + 4; c.transparent_max_bounces = 24; c.caustics_reflective = True; c.caustics_refractive = False; c.blur_glossy = 1.0; c.sample_clamp_indirect = 6; c.use_light_tree = False; c.texture_limit_render = 'OFF'; c.film_transparent_glass = s.film['alpha'] and not s.film['white']; c.film_transparent_roughness = .03; r.use_persistent_data = False; c.use_auto_tile = q['W'] * q['H'] > 6e6
        else:
            r.engine = 'BLENDER_EEVEE'; e = sc.eevee; e.taa_render_samples = 16 if draft else min(64, q['samples']); [setattr(e, k, v) for k, v in dict(use_gtao=True, gtao_distance=float(np.ptp(s.bus.corners(q['vis']), axis=0).max()) * .0001 + .002, use_ssr=True, use_ssr_refraction=True, use_soft_shadows=True, shadow_cascade_size='2048', shadow_cubemap_size='2048', shadow_cube_size='2048').items() if hasattr(e, k)]
        out = os.path.join(outdir, q['name'] + '.png'); r.filepath = out
        if render:
            try: s.render()
            except RuntimeError as e:        # чаще всего — не хватило видеопамяти
                if not cycles(q) or sc.cycles.device == 'CPU': raise
                say(f'  рендер на видеокарте не удался ({str(e).strip()[:160]}) — повтор на процессоре'); sc.cycles.device = 'CPU'; sc.cycles.denoiser = 'OPENIMAGEDENOISE'; s.render()
            if s.film['white']: over_white(out)
            if q['gh'].any(): s.ghost(q, out)
            if q['labels'] or q['ids']: s.idmap(q, out)
        return out
def parse_plane(p):
    """'y>0' — убрать всё, где y>0 (мм, оси машины); 'x<-1200'; или {'n':[nx,ny,nz],'d':мм} — убрать n·p>d"""
    if isinstance(p, dict): return dict(n=list(map(float, p['n'])), d=float(p['d']))
    if not isinstance(p, str): raise SystemExit(f'срез: нужна плоскость вида y>0, а не {p!r}')
    i = next((k for k, c in enumerate(p) if c in '<>'), -1)
    if i < 1: raise SystemExit(f'плоскость «{p}»: ожидается вид y>0 или x<-1200')
    n = [0.0, 0.0, 0.0]; s = 1.0 if p[i] == '>' else -1.0; a = p[:i].strip().lower()
    if a not in ('x', 'y', 'z'): raise SystemExit(f'плоскость «{p}»: ось должна быть x, y или z')
    n['xyz'.index(a)] = s; return dict(n=n, d=s * float(p[i + 1:].lstrip('=')))
def pixels(f):
    """файл картинки → [h,w,4] float32 как записано (строки снизу вверх)"""
    im = bpy.data.images.load(f); im.colorspace_settings.name = 'Non-Color'; im.alpha_mode = 'STRAIGHT'; w, h = im.size; a = np.empty(w * h * 4, np.float32); im.pixels.foreach_get(a); bpy.data.images.remove(im); return a.reshape(h, w, 4)
def save_png(f, a, alpha=False):
    o = bpy.data.images.new('png', a.shape[1], a.shape[0], alpha=alpha); o.colorspace_settings.name = 'Non-Color'; o.alpha_mode = 'STRAIGHT'; o.pixels.foreach_set(np.ascontiguousarray(a, np.float32).ravel()); o.filepath_raw = f; o.file_format = 'PNG'; o.save(); bpy.data.images.remove(o)
def over_white(f):
    """прозрачный PNG (тень на «ловце») → на чисто белый фон"""
    a = pixels(f); a[..., :3] = a[..., :3] * a[..., 3:] + (1 - a[..., 3:]); a[..., 3] = 1; save_png(f, a)
def purge(): bpy.data.batch_remove([m for m in bpy.data.meshes if m.users == 0])
def run_py(*a, script='export.py'):
    """запустить export.py (или другой скрипт этой папки) нашим Python"""
    env = {k: v for k, v in os.environ.items() if not k.upper().startswith('PYTHON')}; r = subprocess.run([PY, '-X', 'utf8', os.path.join(HERE, script), *map(str, a)], env=env, capture_output=True, text=True, encoding='utf-8', errors='replace')
    if r.stdout.strip(): print(r.stdout.rstrip(), flush=True)
    if r.returncode: raise SystemExit(f'{script}: ошибка\n{r.stderr[-3000:]}')
def clear():
    bpy.data.batch_remove([x for c in (bpy.data.objects, bpy.data.meshes, bpy.data.materials, bpy.data.lights, bpy.data.cameras, bpy.data.collections, bpy.data.worlds) for x in c])
def expand(L, have):
    """шаблон {'each':'1-89','name':'fig{:02d}_ex',…} → по кадру на каждый готовый рисунок"""
    o = []
    for q in L:
        if 'each' not in q: o.append(q); continue
        q = dict(q); F = parse_figs(q.pop('each')); n = q.get('name', 'fig{:02d}'); n = n if '{' in n else n + '_{:02d}'; o += [{**q, 'figs': str(f), 'name': n.format(f)} for f in F if f in have]
    return o
def main():
    argv = sys.argv[sys.argv.index('--') + 1:] if '--' in sys.argv else []; a = argparse.ArgumentParser(prog='build_blend.py', description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    a.add_argument('--in', dest='src', default=os.path.join(BUS, 'out')); a.add_argument('--cache', default=''); a.add_argument('--figs'); a.add_argument('--lod', default='full', choices=['full', 'low', 'auto']); a.add_argument('--normals', default='custom', choices=['custom', 'auto']); a.add_argument('--no-export', action='store_true'); a.add_argument('--open', default=''); a.add_argument('--save', default='')
    a.add_argument('--shots', default=''); a.add_argument('--only', default=''); a.add_argument('--outdir', default=os.path.join(BUS, 'prev')); a.add_argument('--engine'); a.add_argument('--samples', type=int); a.add_argument('--scale', type=float); a.add_argument('--draft', action='store_true'); a.add_argument('--skip', action='store_true'); a.add_argument('--time', type=float, default=0); a.add_argument('--glb', default=''); a.add_argument('--glb-mode', default='inst', choices=['inst', 'nodes', 'plain']); a.add_argument('--split', default='', choices=['', 'sys', 'fig']); a.add_argument('--anim', type=float, default=0); a.add_argument('--report', default=''); x = a.parse_args(argv)
    dc = os.path.join(HERE, 'cache') if os.path.normcase(os.path.abspath(x.src)) == os.path.normcase(os.path.join(BUS, 'out')) else os.path.join(os.path.dirname(os.path.abspath(x.src)), 'cache_' + os.path.basename(os.path.abspath(x.src))); cache = x.cache or dc; rep = {}; fail = []; figs = parse_figs(x.figs)
    sh = json.load(open(x.shots, encoding='utf-8')) if x.shots else {}; shots = [{**sh.get('defaults', {}), **q} for q in sh.get('shots', [])]; only = [q for q in x.only.split(',') if q]
    mock = figs is None and any(0 in Sel(q.get(k)).figs for q in shots for k in ('figs', 'only', 'ghost', 'fit') if q.get(k) is not None)      # габаритный макет нужен какому-то кадру
    if not x.no_export and not (x.open and not x.glb): run_py('--in', x.src, '--cache', cache, *(['--figs', x.figs] if x.figs else ['--figs', '0-99'] if mock else []))
    t = time.time(); have = sorted(int(f[3:-4]) for f in os.listdir(cache) if f.startswith('fig') and f.endswith('.npz') and f[3:-4].isdigit()) if os.path.isdir(cache) else []; shots = [q for q in expand(shots, have) if not only or q.get('name') in only]
    if x.shots and not shots: raise SystemExit('нет подходящих ракурсов (проверьте --only и готовность рисунков в each)')
    if figs and set(figs) - set(have): say('нет данных для рисунков:', ', '.join(map(str, sorted(set(figs) - set(have)))))
    if x.open or x.save or shots or not x.glb:
        if x.open: bpy.ops.wm.open_mainfile(filepath=os.path.abspath(x.open)); bus = Bus(cache, x.normals, x.lod); bus.adopt(); say(f'открыта {x.open}: объектов {len(bus.ob)}, сеток {bus.nmesh}')
        else:
            clear(); sc = bpy.context.scene; sc.name = 'ПАЗ-32053-07'; sc.unit_settings.length_unit = 'MILLIMETERS'; sc.unit_settings.system = 'METRIC'; bus = Bus(cache, x.normals, x.lod); todo = [f for f in have if f in figs] if figs is not None else have if mock else default_figs(have)
            if figs is None and not x.no_export: live = {int(f[3:-4]) for f in os.listdir(x.src) if f.startswith('fig') and f.endswith('.pkl')}; todo = [f for f in todo if f in live]
            if not todo: raise SystemExit(f'нет пакетов в {cache}')
            order = [n for n, _ in SYSTEMS]; todo.sort(key=lambda f: (order.index(system_of(f)) if system_of(f) in order else 99, f))
            for f in todo: bus.add_pack(Pack(os.path.join(cache, f'fig{f:02d}.npz')))
            say(f'собрано: рисунков {len(todo)}, объектов {len(bus.ob)}, уникальных сеток {bus.nmesh}, треуг. {bus.ntri} (с повторами {bus.itri}), материалов {len(bus.M.mats)}, {time.time()-t:.1f} с')
        rep.update(objects=len(bus.ob), meshes=bus.nmesh, tris=bus.ntri, itris=bus.itri, build=round(time.time() - t, 1), build_mb=mem()[1]); over = {k: v for k, v in dict(engine=x.engine, samples=x.samples, scale=x.scale).items() if v is not None}; st = Stage(bus, over); bus.viewport(False)
        def shoot(q, **k):      # неудачный кадр не прерывает серию
            try: st.shoot(q, os.path.abspath(x.outdir), **k)
            except (SystemExit, ValueError, KeyError, RuntimeError) as e: fail.append(q.get('name', '?')); say(f"ПРОПУЩЕН кадр «{q.get('name', '?')}»: {e}")
        def fresh(q):           # PNG новее пакетов своих рисунков
            f = os.path.join(x.outdir, q.get('name', SHOT['name']) + '.png'); F = (Sel(q['figs']).figs if q.get('figs') else set()) & set(have) or set(have); return os.path.exists(f) and os.path.getmtime(f) > max(os.path.getmtime(os.path.join(cache, f'fig{n:02d}.npz')) for n in F)
        if x.save:
            t = time.time()
            for q in shots: shoot(q, render=False)
            bus.explode(0.0); bus.visible(bus.shown()); f = os.path.abspath(x.save)
            if x.anim: say(f'разборка в движении: {x.anim:g} с, движется объектов {bus.animate(x.anim)}')
            os.makedirs(os.path.dirname(f), exist_ok=True)
            if not shots: [st.shoot(dict(name=n, dir=d), x.outdir, render=False) for n, d in (('слева', 'left'), ('спереди', 'front'), ('сзади', 'rear'), ('сверху', 'top'), ('общий вид', 'iso'))]
            for w in bpy.context.window_manager.windows:
                for ar in w.screen.areas:
                    if ar.type == 'VIEW_3D': v = ar.spaces[0]; v.clip_end = 100; v.clip_start = .001; v.shading.color_type = 'MATERIAL'
            bus.viewport(True); [setattr(c, 'hide_viewport', True) for c in bpy.context.scene.collection.children if c.get('key') == MOCKUP and (bus.fig != 0).any()]; bpy.ops.wm.save_as_mainfile(filepath=f, compress=True); bus.viewport(False); bus.still(); say(f'сохранено {f}: {os.path.getsize(f)/1e6:.1f} МБ, {time.time()-t:.1f} с'); rep.update(save=round(time.time() - t, 1), blend_mb=round(os.path.getsize(f) / 1e6, 1))
        if shots: os.makedirs(x.outdir, exist_ok=True)
        for i, q in enumerate(shots):
            if x.skip and fresh(q): continue
            if x.time and time.time() - T0 > x.time: say(f'остановлено по --time {x.time:g} с: сделано {i} из {len(shots)}; повторите команду с --skip'); break
            shoot(q, draft=x.draft)
        rep['times'] = {k: round(v, 1) for k, v in st.times.items()}
    if x.glb:
        from glb import write_all
        t = time.time(); rep['glb'] = write_all(x.glb, cache, figs or default_figs(have), x.split, mode=x.glb_mode, lod=x.lod, anim=x.anim); say(f'GLB {x.glb}: файлов {len(rep["glb"])}, {time.time()-t:.1f} с')
    rep['peak_mb'] = mem()[1]
    if x.report: os.makedirs(os.path.dirname(os.path.abspath(x.report)), exist_ok=True); json.dump(rep, open(x.report, 'w', encoding='utf-8'), ensure_ascii=False, indent=1)
    say('готово; пик ОЗУ', mem()[1], 'МБ')
    if fail: raise SystemExit('не получились кадры: ' + ', '.join(dict.fromkeys(fail)))
if __name__ == '__main__':
    try: main()
    except SystemExit as e: print('ОСТАНОВЛЕНО:', e, flush=True) if e.code not in (None, 0) else None; sys.stdout.flush(); os._exit(1 if e.code not in (None, 0) else 0)
    except ValueError as e:
        if 'выборка' in str(e) or 'нет системы' in str(e): print('ОСТАНОВЛЕНО:', e, flush=True); os._exit(1)
        import traceback; traceback.print_exc(); sys.stdout.flush(); os._exit(1)
    except Exception: import traceback; traceback.print_exc(); sys.stdout.flush(); os._exit(1)
