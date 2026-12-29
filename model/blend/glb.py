"""glb.py — запись GLB (glTF 2.0) прямо из пакетов .npz, только numpy: PY export.py --glb … или blender … build_blend.py -- --glb …
 write_glb(файл, кэш, рисунки, mode='inst'|'nodes'|'plain', lod='full'|'low'|'auto', ex=0, parts=0, anim=0, hide='', only='')      write_all(…, split='sys'|'fig') — целиком и отдельными файлами по системам или рисункам
Оси glTF: Y вверх, метры (корневой узел поворачивает и масштабирует из осей машины в мм). Дерево: ПАЗ → система → «NN Рисунок» → детали; сетки общие, без повторов.
 mode='inst'  — одинаковые детали одной строки каталога одним узлом с EXT_mesh_gpu_instancing (атрибуты TRANSLATION, ROTATION, SCALE и _EX — вектор выноса, мм); зеркальные экземпляры — отдельными узлами
 mode='nodes' — отдельный узел на каждый экземпляр (сетка всё равно общая)
 mode='plain' — как nodes, но без единого расширения: координаты и нормали float32, файл примерно вдвое больше — для программ, не знающих KHR_mesh_quantization
Сборка — узел-пустышка «uid наименование», внутри узлы частей «uid поз. P — имя части»: в nodes и plain — своя пустышка у каждой поставленной сборки, в inst — одна на строку каталога (одинаковые части вместе).
 parts — доля разноса частей внутри сборок; anim — секунд разборки в две ступени (каталог, затем части): анимация «Разборка», режим inst при этом заменяется на nodes
extras узлов: uid, code, name, pos, qty, fig, ex (вынос, мм), у частей ещё part (имя) и sub (вынос из сборки, мм). Геометрия квантована (KHR_mesh_quantization): координаты int16 (погрешность ≤ габарит/65000), нормали int16 (при > 3 млн вершин — int8).
lod: low — упрощённые сетки, где есть; auto — упрощённые только для крепежа."""
import json, os, struct, time
import numpy as np
from geo import Pack, Sel, SYSTEMS, system_of, use_low, oct_unpack, stages
SLUG = dict(zip([n for n, _ in SYSTEMS], ('engine', 'fuel_exhaust', 'cooling', 'clutch_gearbox', 'driveline', 'suspension_axles', 'steering', 'brakes_air', 'electrics', 'body', 'seats_heating')))
lin1 = lambda c: c / 12.92 if c <= .04045 else ((c + .055) / 1.055) ** 2.4
def gl_material(k, R):
    """материал core.MATS → glTF"""
    c = [round(lin1(v / 255), 4) for v in R[:3]]; a = R[5]; m = dict(name=k, pbrMetallicRoughness=dict(baseColorFactor=[*c, a], metallicFactor=R[3], roughnessFactor=R[4]))
    if a < .95: m['alphaMode'] = 'BLEND'
    if k.startswith('paint_') and R[3] < .5: m['extensions'] = {'KHR_materials_clearcoat': dict(clearcoatFactor=1.0 if R[4] < .3 else .5, clearcoatRoughnessFactor=.04 if R[4] < .3 else .15)}
    if k in ('fabric', 'fabric2', 'carpet', 'felt'): m['extensions'] = {'KHR_materials_sheen': dict(sheenColorFactor=[round(min(1, v * .8 + .1), 3) for v in c], sheenRoughnessFactor=.6)}
    return m
def index_mesh(V, F, N16):
    """сетка с нормалями углов → вершины без повторов (координата+нормаль), индексы [nt,3]"""
    k = F.ravel().astype(np.int64) << 32 | (N16[:, 0].astype(np.int64) + 32768) << 16 | (N16[:, 1].astype(np.int64) + 32768); _, f, i = np.unique(k, return_index=True, return_inverse=True); return V[F.ravel()[f]], N16[f], i.reshape(-1, 3)
def trs(M):
    """4×4 → перенос, кватернион xyzw, масштаб (одинаковый по осям; отрицательный — зеркало)"""
    A = M[:3, :3]; d = np.linalg.det(A); s = abs(d) ** (1 / 3) * (-1 if d < 0 else 1); m = A / s; t = m.trace(); q = np.empty(4)
    if t > 0: r = np.sqrt(1 + t) * 2; q[:] = (m[2, 1] - m[1, 2]) / r, (m[0, 2] - m[2, 0]) / r, (m[1, 0] - m[0, 1]) / r, r / 4
    else: i = int(np.argmax(np.diag(m))); j, k = (i + 1) % 3, (i + 2) % 3; r = np.sqrt(max(1e-12, 1 + m[i, i] - m[j, j] - m[k, k])) * 2; q[i] = r / 4; q[j] = (m[j, i] + m[i, j]) / r; q[k] = (m[k, i] + m[i, k]) / r; q[3] = (m[k, j] - m[j, k]) / r
    return M[:3, 3], q / np.linalg.norm(q), s
class Bin:
    """общие буферы по видам данных: положение, нормаль, индексы 16/32, вещественные"""
    def __init__(s): s.v = {}; s.acc = []
    def put(s, view, a, ctype, typ, count, stride=0, target=None, **kw):
        L = s.v.setdefault(view, dict(d=[], n=0, stride=stride, target=target)); b = a.tobytes(); off = L['n']; L['d'].append(b); L['n'] += len(b); p = -len(b) % 4
        if p: L['d'].append(b'\0' * p); L['n'] += p
        s.acc.append(dict(bufferView=view, byteOffset=off, componentType=ctype, type=typ, count=int(count), **kw)); return len(s.acc) - 1
def write_glb(path, cache, figs, mode='inst', lod='full', ex=0.0, parts=0.0, anim=0.0, hide='', only='', quiet=False):
    t0 = time.time(); mode = 'nodes' if anim and mode == 'inst' else mode; tr = []; D = json.load(open(os.path.join(cache, 'mats.json'), encoding='utf-8')); hd = Sel(hide) if hide else None; on = Sel(only) if only else None; B = Bin(); mats = {}; meshes = []; key = {}; J = dict(asset=dict(version='2.0', generator='bus/blend/glb.py'), scene=0); nodes = [dict(name='ПАЗ-32053-07', rotation=[-.7071067811865476, 0, 0, .7071067811865476], scale=[.001] * 3, children=[])]; J['scenes'] = [dict(name='ПАЗ-32053-07', nodes=[0])]; sysn = {}; ninst = tri = 0; plain = mode == 'plain'; req = set() if plain else {'KHR_mesh_quantization'}; use = set(req)
    packs = [f for f in figs if os.path.exists(os.path.join(cache, f'fig{f:02d}.npz'))]; nv = 0
    for f in packs: z = np.load(os.path.join(cache, f'fig{f:02d}.npz')); nv += int(z['ov'][-1])
    n8 = nv > 3e6
    def mesh_of(p, i):
        q = p.meta['parts'][i]; lo = p.has_low(i) and use_low(lod, q['kind']); h = q['hash'] + ('L' if lo else '')
        if h in key: return key[h]
        a, v, o = ('L', p.lv, p.lf) if lo else ('', p.ov, p.of); V = p._g(a + 'V')[v[i]:v[i + 1]]; F = p._g(a + 'F')[o[i]:o[i + 1]]; N = p._g(a + 'N')[3 * o[i]:3 * o[i + 1]]; S = p._g(a + 'S')[o[i]:o[i + 1]]; lo_, hi = V.min(0), V.max(0); c = (lo_ + hi) / 2; s = float(max((hi - lo_).max() / 2, 1e-4)) / 32767; prim = []
        if plain: c, s = np.zeros(3), 1.0
        for k in range(len(q['mats'])):
            m = S == k
            if not m.any(): continue
            P, n, ix = index_mesh(V, F[m], N[np.repeat(m, 3)]); nn = oct_unpack(n); mk = q['mats'][k]; big = len(P) > 65535
            if mk not in mats: mats[mk] = len(mats)
            if plain: Q = P.astype(np.float32); pa = B.put(0, Q, 5126, 'VEC3', len(P), 12, 34962, min=Q.min(0).tolist(), max=Q.max(0).tolist()); na = B.put(1, nn.astype(np.float32), 5126, 'VEC3', len(P), 12, 34962)
            else:
                Q = np.zeros((len(P), 4), np.int16); Q[:, :3] = np.round((P - c) / s); W = np.zeros((len(P), 4), np.int8 if n8 else np.int16); W[:, :3] = np.round(nn * (127 if n8 else 32767))
                pa = B.put(0, Q, 5122, 'VEC3', len(P), 8, 34962, min=Q[:, :3].min(0).tolist(), max=Q[:, :3].max(0).tolist()); na = B.put(1, W, 5120 if n8 else 5122, 'VEC3', len(P), 4 if n8 else 8, 34962, normalized=True)
            ia = B.put(3 if big else 2, ix.astype(np.uint32 if big else np.uint16), 5125 if big else 5123, 'SCALAR', ix.size, 0, 34963); prim.append(dict(attributes=dict(POSITION=pa, NORMAL=na), indices=ia, material=mats[mk]))
        u = next((p.meta['uids'][u] for u, j in zip(p.U, p.P) if j == i), ''); meshes.append(dict(name=f"{u} {p.meta['rows'].get(u, {}).get('name', '')}".strip(), primitives=prim)); key[h] = (len(meshes) - 1, c, s, len(F)); return key[h]
    r6 = lambda a, k=6: [round(float(v), k) for v in a]
    for f in packs:
        p = Pack(os.path.join(cache, f'fig{f:02d}.npz')); me = p.meta; grp = {}
        for i, (P, U) in enumerate(zip(p.P.tolist(), p.U.tolist())):
            u = me['uids'][U]; r = me['rows'][u]; q = me['parts'][P]; a = (f, u, r['pos'], q['kind'], q['mats'])
            if (hd and hd(*a)) or (on and not on(*a)): continue
            grp.setdefault((U, P, int(p.W[i])), []).append(i)
        if not grp: continue
        fn = dict(name=f"{f:02d} {me['title']}", extras=dict(fig=f), children=[]); nodes.append(fn); fi = len(nodes) - 1; sy = system_of(f)
        if sy not in sysn: nodes.append(dict(name=sy, children=[])); sysn[sy] = len(nodes) - 1
        nodes[sysn[sy]]['children'].append(fi)
        box = {}
        def holder(U, i, L):
            """узел, в который вложить: сам рисунок или пустышка сборки; → (список детей, начало координат, номер узла пустышки)"""
            if not p.W[i]: return fn['children'], np.zeros(3), None
            a = int(p.A[i]); key_ = ('ряд', U) if mode == 'inst' else a
            if key_ not in box:
                u = me['uids'][U]; r = me['rows'][u]; o = np.zeros(3) if mode == 'inst' else p.AT[a][:3, 3] + p.E[i] * ex; x = dict(name=f"{u} {r['name']}", extras=dict(uid_asm=u, code=r['code'], pos=r['pos'], fig=f), children=[])
                if o.any(): x['translation'] = r6(o, 4)
                nodes.append(x); fn['children'].append(len(nodes) - 1); box[key_] = (x['children'], o, len(nodes) - 1)
                if anim and p.E[i].any(): tr.append((len(nodes) - 1, o, p.E[i], np.zeros(3)))
            return box[key_]
        for (U, P, W), L in grp.items():
            mi, c, s, nt = mesh_of(p, P); u = me['uids'][U]; r = me['rows'][u]; X = dict(uid=u, code=r['code'], name=r['name'], pos=r['pos'], qty=r['qty'], fig=f, **({'part': p.names[W]} if W else {})); nm = p.title(L[0]) if W else f"{u} {r['name']}"; ninst += len(L); tri += nt * len(L); A = []
            for i in L: M = p.T[i].copy(); M[:3, 3] += p.E[i] * ex + p.X[i] * parts; t, q, sg = trs(M); A.append((t + M[:3, :3] @ c, q, sg * s, p.E[i], sg < 0, i))      # деквантование — в матрице экземпляра
            single = [a for a in A if a[4] or mode != 'inst' or len(A) == 1]; many = [a for a in A if not (a[4] or mode != 'inst' or len(A) == 1)]
            if len(many) == 1: single += many; many = []
            for t, q, sc, e, _, i in single:
                kids, o, h = holder(U, i, L); nodes.append(dict(name=nm, mesh=mi, translation=r6(t - o, 4), rotation=r6(q, 7), scale=[float(f'{sc:.9g}')] * 3, extras={**X, 'ex': r6(e, 2), **({'sub': r6(p.X[i], 2)} if W else {})})); kids.append(len(nodes) - 1); e1 = np.zeros(3) if h is not None else e
                if anim and (e1.any() or p.X[i].any()): tr.append((len(nodes) - 1, t - o, e1, p.X[i]))
            if many:
                g = lambda k, d: np.array([a[k] for a in many], np.float32).reshape(-1, d); n = len(many); use.add('EXT_mesh_gpu_instancing'); req.add('EXT_mesh_gpu_instancing'); at = dict(TRANSLATION=B.put(4, g(0, 3), 5126, 'VEC3', n), ROTATION=B.put(4, g(1, 4), 5126, 'VEC4', n), SCALE=B.put(4, np.repeat(g(2, 1), 3, 1), 5126, 'VEC3', n), _EX=B.put(4, g(3, 3), 5126, 'VEC3', n))
                if W: at['_SUB'] = B.put(4, np.array([p.X[a[5]] for a in many], np.float32), 5126, 'VEC3', n)
                kids = holder(U, many[0][5], L)[0]; nodes.append(dict(name=nm, mesh=mi, extensions=dict(EXT_mesh_gpu_instancing=dict(attributes=at)), extras=X)); kids.append(len(nodes) - 1)      # сначала пустышка, потом сама часть
        p.free()
    if not ninst: raise SystemExit('GLB: нечего записывать')
    if anim and tr:                                          # кубический сплайн с нулевыми касательными — плавный ход между ключами
        K = stages(anim); z = np.zeros(3); ti = B.put(5, np.array([k[0] for k in K], np.float32), 5126, 'SCALAR', len(K), min=[0.0], max=[float(anim)]); sm = []; ch = []
        for i, t, e, x in tr: V = np.array([v for _, a, b in K for v in (z, t + e * (a - ex) + x * (b - parts), z)], np.float32); ch.append(dict(sampler=len(sm), target=dict(node=i, path='translation'))); sm.append(dict(input=ti, output=B.put(5, V, 5126, 'VEC3', len(V)), interpolation='CUBICSPLINE'))
        J['animations'] = [dict(name='Разборка', samplers=sm, channels=ch)]
    nodes[0]['children'] = [sysn[n] for n, _ in SYSTEMS if n in sysn] + [sysn[n] for n in sysn if n not in dict(SYSTEMS)]; order = sorted(B.v); off = 0; views = []; vi = {}
    for v in order: L = B.v[v]; vi[v] = len(views); views.append({k: x for k, x in dict(buffer=0, byteOffset=off, byteLength=L['n'], byteStride=L['stride'], target=L['target']).items() if x or k in ('buffer', 'byteOffset')}); off += L['n']
    for a in B.acc: a['bufferView'] = vi[a['bufferView']]
    ml = [gl_material(k, D.get(k, (150, 150, 150, 0, .6, 1, 1))) for k in mats]; [m.pop('extensions', 0) for m in ml if plain]; [use.update(m.get('extensions', {})) for m in ml]; J.update(nodes=nodes, meshes=meshes, materials=ml, accessors=B.acc, bufferViews=views, buffers=[dict(byteLength=off)], **({'extensionsUsed': sorted(use)} if use else {}), **({'extensionsRequired': sorted(req)} if req else {}))
    js = json.dumps(J, ensure_ascii=False, separators=(',', ':')).encode('utf-8'); js += b' ' * (-len(js) % 4); tot = 12 + 8 + len(js) + 8 + off
    if tot >= 2 ** 32: raise SystemExit(f'GLB: {tot/1e9:.1f} ГБ — больше предела 4 ГБ, разделите рисунки')
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    with open(path + '.tmp', 'wb') as h:
        h.write(struct.pack('<4sIII4s', b'glTF', 2, tot, len(js), b'JSON')); h.write(js); h.write(struct.pack('<I4s', off, b'BIN\0'))
        for v in order:
            for b in B.v[v]['d']: h.write(b)
    os.replace(path + '.tmp', path); R = dict(mb=round(tot / 1e6, 1), instances=ninst, moving=len(tr), nodes=len(nodes), meshes=len(meshes), tris=int(sum(k[3] for k in key.values())), itris=int(tri), mode=mode)
    if not quiet: print(f"GLB: {R['mb']} МБ, экземпляров {ninst}, узлов {len(nodes)}, сеток {len(meshes)}, треуг. {R['tris']} (с повторами {tri}), материалов {len(ml)}, режим {mode}, {time.time()-t0:.1f} с → {path}", flush=True)
    return R
def write_all(path, cache, figs, split='', quiet=False, **kw):
    """F.glb целиком, а при split='sys' ещё и F_<система>.glb на каждую систему (имена — SLUG), при split='fig' — F_figNN.glb на каждый рисунок. → {файл: сводка}"""
    R = {path: write_glb(path, cache, figs, quiet=quiet, **kw)}; base = path[:-4] if path.lower().endswith('.glb') else path; G = {}
    if split not in ('', 'sys', 'fig'): raise SystemExit(f'GLB: split — sys или fig, а не {split}')
    for f in figs if split else (): G.setdefault(SLUG.get(system_of(f), 'other') if split == 'sys' else f'fig{f:02d}', []).append(f)
    for k, L in G.items():
        try: R[f'{base}_{k}.glb'] = write_glb(f'{base}_{k}.glb', cache, L, quiet=quiet, **kw)
        except SystemExit as e:
            if 'нечего' not in str(e): raise      # hide/only убрали всю систему
    return R
def read_glb(path):
    """для проверки: (JSON, двоичный блок)"""
    b = open(path, 'rb').read(); g, v, n, l, t = struct.unpack_from('<4sIII4s', b); assert g == b'glTF' and v == 2 and n == len(b) and t == b'JSON'; J = json.loads(b[20:20 + l]); m, t2 = struct.unpack_from('<I4s', b, 20 + l); assert t2 == b'BIN\0'; return J, b[28 + l:28 + l + m]
def accessor(J, B, i):
    """массив по номеру accessor"""
    a = J['accessors'][i]; v = J['bufferViews'][a['bufferView']]; dt = {5120: np.int8, 5121: np.uint8, 5122: np.int16, 5123: np.uint16, 5125: np.uint32, 5126: np.float32}[a['componentType']]; k = {'SCALAR': 1, 'VEC2': 2, 'VEC3': 3, 'VEC4': 4}[a['type']]; st = v.get('byteStride') or k * np.dtype(dt).itemsize; o = v.get('byteOffset', 0) + a.get('byteOffset', 0); assert o + st * (a['count'] - 1) + k * np.dtype(dt).itemsize <= v.get('byteOffset', 0) + v['byteLength'], 'выход за bufferView'
    return np.ndarray((a['count'], k), dt, B, o, (st, np.dtype(dt).itemsize)).copy()
