"""test_blend.py — проверка конвейера Blender (blend/*).   PY test_blend.py [--quick] [--pics] [--palette] [--styles] [--real]      (каждый ключ отдельно — до минуты; без ключей — --quick, --pics и --palette)
 1) наш Python: замкнутость и объём тел, пакеты (дедупликация, положения, нормали), уточнение сеток, срез, выборки, GLB   2) внутри Blender: сцена, коллекции, имена, свойства, материалы, разнос, повторные срезы, .blend и его повторное открытие, обратный импорт GLB
 3) картинки prev/kit_blend_N.png: --pics 1 россыпь крепежа, 2 материалы кузова, 3 разнос, срез, «призрак», сечение; --palette 4 все материалы core.MATS; --styles 5 стили студии; --real 6 настоящие данные out/ (рис.30 и макет).  Всё временное — в tmp/blend/test; в out/ и figs/ ничего не пишется"""
import sys, os, json, time, subprocess, pickle
BUS = os.path.dirname(os.path.abspath(__file__)); BL = os.path.join(BUS, 'blend'); sys.path[:0] = [BUS, BL]; T = os.path.join(BUS, 'tmp', 'blend', 'test').replace('\\', '/'); FIGS = [1, 2, 18, 35, 41]
for q in (sys.stdout, sys.stderr): q.reconfigure(encoding='utf-8', errors='replace')
import numpy as np
bad = []; T0 = time.time()
def ok(c, s):
    print(f"  {'да ' if c else 'НЕТ'} {s}", flush=True)
    if not c: bad.append(s)
def world(p, k): V = p.mesh(int(p.P[k]))[0].astype(float); return V @ p.T[k][:3, :3].T + p.T[k][:3, 3]
def whole(p, d):
    """[(вершины детали d['inst'][a] по частям пакета, как в рисунке)] — по каждой оси отсортированы: порядок вершин у частей свой"""
    G = {}; [G.setdefault(a, []).append(k) for k, a in enumerate(p.A.tolist())]
    for a, (_, i, X, _) in enumerate(d['inst']): yield [np.sort(V, 0) for V in (np.vstack([world(p, k) for k in G[a]]), np.vstack([b[0] for b in d['parts'][i]['bodies']]).astype(float) @ X[:3, :3].T + X[:3, 3])]
def boxes(L): return np.array([np.r_[V.min(0), V.max(0)] for V in L])
def match(A, B): D = np.abs(A[:, None] - B[None]).max(2); j = D.argmin(1); return len(A) == len(B) and len(set(j)) == len(j), D.min(1).max()      # взаимно однозначно и наибольшее расхождение
# ═════════════ внутри Blender ═════════════
def inner():
    import bpy, build_blend as bb; from geo import Pack; from mathutils import Matrix
    c = T + '/cache_out'; P = {f: Pack(f'{c}/fig{f:02d}.npz') for f in FIGS}; R = {r['uid']: r for r in json.load(open(BUS + '/data/rows.json', encoding='utf-8'))['rows']}; D = bpy.data; cnt = lambda: (sum(o.type == 'MESH' for o in D.objects), len(D.meshes), len(bus.ob))
    bb.clear(); t = time.time(); bus = bb.Bus(c); [bus.add_pack(Pack(f'{c}/fig{f:02d}.npz')) for f in FIGS]; n = sum(len(p.P) for p in P.values()); H = {q['hash'] for p in P.values() for q in p.meta['parts']}
    up = {o.parent for o in bus.ob if o.parent}; hd = sum(len(p.groups()) for p in P.values()); ok(len(up) == hd and all(o.type == 'EMPTY' for o in up), f'пустышек столько же, сколько сборок: {hd}'); q = [o for o in bus.ob if 'part' in o]; ok(all(o.name.startswith(f"{o['uid']} поз. {o['pos'] or '–'} — {o['part']}"[:20]) and o.parent for o in q) and any(o['part'] == 'Шарик' for o in q), f'имена частей: «{q[0].name}» внутри «{q[0].parent.name}»')
    ok(sum(o.type == 'MESH' for o in D.objects) == n == len(bus.ob), f'объектов столько же, сколько экземпляров: {len(bus.ob)}; сборка {time.time()-t:.1f} с'); ok(len(D.meshes) == len(H), f'одна сетка на каждый хэш: {len(D.meshes)} (в пакетах сеток {sum(len(p.meta["parts"]) for p in P.values())})')
    a, b = [next(o for o in bus.ob if o['fig'] == f and o['uid'].endswith(u)) for f, u in ((35, P[35].meta['uids'][0][3:]), (41, P[41].meta['uids'][0][3:]))]; ok(a.data == b.data, f'сетка общая для рисунков 35 и 41: «{a.data.name}», пользователей {a.data.users}')
    ok(all(o.name.startswith(o['uid'] + ' поз.') and len(o.name.encode()) <= 63 for o in bus.ob), f'имена «uid поз.N наименование»: «{bus.ob[0].name}»'); ok(all((o['code'], o['name'], o['pos'], o['qty'], o['fig']) == (R[o['uid']]['code'], R[o['uid']]['name'], str(R[o['uid']]['pos']), R[o['uid']]['q'], R[o['uid']]['fig']) for o in bus.ob), 'свойства uid, code, name, pos, qty, fig совпадают с rows.json')
    tr = {f'{k["key"]} / {q["key"]}' for k in bpy.context.scene.collection.children for q in k.children}; ok(all(f"{bb.system_of(f)} / {f:02d} {P[f].meta['title']}" in tr for f in FIGS), 'коллекции: ' + '; '.join(sorted(tr)))
    W = boxes([world(p, k) for p in P.values() for k in range(len(p.P))]) / 1000; G = []
    for o in bus.ob: v = np.empty(len(o.data.vertices) * 3, np.float32); o.data.vertices.foreach_get('co', v); M = np.array(o.matrix_basis); G.append(v.reshape(-1, 3) @ M[:3, :3].T + M[:3, 3])
    e = np.abs(boxes(G) - W).max(); ok(e < 5e-6, f'положения в метрах совпадают с исходными, наибольшее расхождение {e*1e6:.1f} мкм'); ok(sum(np.linalg.det(np.array(o.matrix_basis)[:3, :3]) < 0 for o in bus.ob) == 1, 'зеркальный экземпляр остался зеркальным')
    ok(all(any(q.type == 'BSDF_PRINCIPLED' for q in m.node_tree.nodes) for m in bus.M.mats.values()), f'материалов {len(bus.M.mats)}, у всех Principled BSDF'); ok(all(m.use_auto_smooth and m.has_custom_normals for m in D.meshes), 'у всех сеток auto smooth и пользовательские нормали'); no = [k for k in bus.M.tab if k not in bb.looks.RECIPES]; ok(not no, f'рецепт есть у каждого из {len(bus.M.tab)} материалов core.MATS' + (f': нет у {no}' if no else ''))
    st = bb.Stage(bus); st.shoot(dict(name='проба'), T, render=False); c0 = cnt(); L = lambda: np.array([o.location for o in bus.ob]); l0 = L()
    for i, q in enumerate([dict(cut='y>0', figs='18'), dict(cut='y>0', figs='18', explode=1.0), dict(cut=dict(planes=['y<0', 'z>600'], whole='kind:bolt', cap='red'), figs='18'), dict(only='18.004-18.006', ghost='18', fstop=8, focus='18.005'), dict(explode=2.0, cam=(900, -900, 1400), target=(300, 0, 600), roll=5, clip=(100, 5000)), dict(figs='1', dir='top', ortho=True, floor=False)]): st.shoot(dict(name=f'проба{i}', **q), T, render=False); [q_.name for q_ in bus.by.values()]
    bus.explode(0.0); bus.explode(1.0, .5); d = np.abs(L() - l0 - (bus.E + bus.X * .5) * .001).max(); bus.explode(0.0); ok(d < 1e-6 and np.abs(bus.X).max() > 1, f'explode + parts: детали и части уходят на свои выносы, расхождение {d*1e6:.2f} мкм'); ok(cnt() == c0 and np.abs(L() - l0).max() < 1e-6, f'после срезов, разноса и «призраков» сцена вернулась в исходное состояние: {c0}')
    q, u = st.setup(dict(name='выборочно', figs='18', ghost='35', explode={'18.006-18.008': 1.0})); a = bus.pick('18.006-18.008'); d = np.abs(L() - l0).max(1); ok((d[a] > .1).all() and d[~a].max() < 1e-6, 'explode={выборка: 1}: сдвинулись только названные строки, «призраки» на месте'); [x() for x in reversed(u)]; bus.explode(0.0)
    G = lambda **k: (lambda r: ([x() for x in reversed(r[1])], (int(r[0]['gh'].sum()), int((r[0]['vis'] & ~r[0]['gh']).sum())))[1])(st.setup(dict(name='г', **k))); m = len(P[18].P); g = [G(figs='18', ghost='18.001'), G(figs='18', ghost='1-89'), G(only='18.004', ghost='18.001-18.009'), G(figs='18', ghost='kind:bolt')]
    ok(g[0] == (1, m - 1) and g[1] == (n - m, m) and g[2] == (m - 1, 1) and g[3][1] == m - 6, f'правило призраков (призраков, обычных): строка сильнее рисунка {g}')
    try: st.setup(dict(name='плохой', figs='18', cut='y>0', fit='sys:Крылья')); er = ''
    except ValueError as e: er = str(e)
    ok('нет системы' in er and cnt() == c0, 'ошибка в ракурсе после среза: понятное сообщение, сцена восстановлена')
    s0 = dict(figs='18', only='18.004-18.006', res=(240, 160), samples=8, floor=False); a, b = [bb.pixels(st.shoot(dict(name=f'призрак{i}', **s0, **k), T))[..., :3] for i, k in enumerate((dict(fit='18'), dict(fit='18', ghost='18.001-18.003')))]; d = np.abs(a - b).max(2) > .02
    ok(.03 < d.mean() < .7 and not any(o.pass_index for o in bus.ob) and not os.path.exists(T + '/призрак1.gh.exr') and bpy.context.view_layer.material_override is None, f'«призраки»: проход наложен на {d.mean():.0%} кадра, временное убрано')
    s = [bb.Bus(c, lod=k) for k in ('full', 'auto', 'low')]; itr = []
    for b in s: bb.clear(); b.M = bb.looks.Materials(b.M.tab); b.by.clear(); [b.add_pack(Pack(f'{c}/fig{f:02d}.npz')) for f in FIGS]; itr.append(b.itri)
    ok(itr[0] > itr[1] >= itr[2], f'lod full/auto/low: треугольников с повторами {itr}'); bb.clear()
    # сохранение и повторное открытие (настоящим запуском main)
    f = T + '/t.blend'; sys.argv = ['b', '--', '--in', T + '/out', '--figs', '1,2,18,35,41', '--save', f]; bb.main(); ok(open(f, 'rb').read(4) == b'\x28\xb5\x2f\xfd', f'.blend сжат: {os.path.getsize(f)/1e6:.2f} МБ')
    bpy.ops.wm.open_mainfile(filepath=f); b2 = bb.Bus(c); b2.adopt(); o = np.lexsort((b2.idx, b2.fig)); U = [p.meta['uids'][u] for f in FIGS for p in [P[f]] for u in p.U]; ok(len(b2.ob) == n and [b2.uid[i] for i in o] == U, f'открыт заново: {len(b2.ob)} экземпляров, порядок совпадает с пакетами'); TT = np.vstack([p.T for p in P.values()]); ok(np.abs(b2.L0[o] - TT[:, :3, 3]).max() < 2e-3 and np.abs(b2.R[o] - TT[:, :3, :3]).max() < 1e-5 and np.abs(b2.E[o] - np.vstack([p.E for p in P.values()])).max() < 1e-9, 'положения, повороты и вектора выноса сохранились')
    s2 = bb.Stage(b2); s2.shoot(dict(name='срез после открытия', figs='18', cut='y>0'), T, render=False); ok(len(b2.ob) == n, 'срез в открытой заново сцене')
    # разборка в движении: собрано → по каталогу → на части
    m = b2.animate(4.0); sc = bpy.context.scene; o = [b2.at(slice(None)) * .001 + (b2.E * a + b2.X * b) * .001 for a, b in ((0, 0), (1, 0), (1.5, 1))]; r = []
    for t, w in zip((1, 1 + .5 * 120, 121), o): sc.frame_set(int(t)); bpy.context.view_layer.update(); r.append(np.abs(np.array([np.array(x.matrix_world)[:3, 3] for x in b2.ob]) - w).max())
    sc.frame_set(1); ok(max(r) < 1e-5 and sc.frame_end == 121 and m > 0, f'анимация разборки: движется {m} объектов, расхождение на трёх ступенях {max(r)*1e6:.1f} мкм'); b2.still(); ok(not bpy.data.actions, "ключи разборки убраны"); b2.k[:] = 1; b2.explode(0.0)
    # отказ видеокарты → процессор
    real = s2.render; calls = []
    def flaky():
        calls.append(bpy.context.scene.cycles.device)
        if len(calls) == 1: raise RuntimeError('System is out of GPU memory (проверка)')
        real()
    s2.render = flaky; g = s2.device(); p = s2.shoot(dict(name='отказ', figs='18', res=(96, 64), samples=4), T); ok(os.path.getsize(p) > 1500 and (g == 'CPU' or calls == ['GPU', 'CPU']), f'нехватка видеопамяти: повтор на процессоре {calls}'); s2.render = real
    # обратный импорт GLB
    for g in ('inst', 'nodes', 'plain'):
        bb.clear(); bpy.ops.import_scene.gltf(filepath=f'{T}/t_{g}.glb'); X = []
        for it in bpy.context.evaluated_depsgraph_get().object_instances:
            if it.object.type == 'MESH': me = it.object.data; v = np.empty(len(me.vertices) * 3, np.float32); me.vertices.foreach_get('co', v); M = np.array(it.matrix_world); X.append(v.reshape(-1, 3) @ M[:3, :3].T + M[:3, 3])
        one, e = match(boxes(X), W); ok(one and e < 2e-5, f'GLB ({g}) импортирован обратно: деталей {len(X)}, расхождение {e*1e6:.1f} мкм')
    bb.clear(); bpy.ops.import_scene.gltf(filepath=f'{T}/t_anim.glb'); sc = bpy.context.scene; K = sorted({k.co[0] for a in bpy.data.actions for c in a.fcurves for k in c.keyframe_points}); X = {}
    for t in (K[0], K[-1]): sc.frame_set(int(t), subframe=t % 1); bpy.context.view_layer.update(); X[t] = []; [X[t].append((np.array([x.co for x in o.data.vertices]) @ np.array(o.matrix_world)[:3, :3].T + np.array(o.matrix_world)[:3, 3])) for o in bpy.data.objects if o.type == 'MESH']
    E1 = boxes([world(p, k) + p.E[k] * 1.5 + p.X[k] for p in P.values() for k in range(len(p.P))]) / 1000; (a, e), (b_, e1) = match(boxes(X[K[0]]), W), match(boxes(X[K[-1]]), E1); ok(a and b_ and max(e, e1) < 2e-5, f'GLB с разборкой: в начале собрано ({e*1e6:.1f} мкм), в конце разложено на части ({e1*1e6:.1f} мкм), движений {len(bpy.data.actions)}')
    json.dump(bad, open(T + '/inner.json', 'w', encoding='utf-8'), ensure_ascii=False)
# ═════════════ нашим Python ═════════════
def outer():
    import demo, export; from geo import Pack, Sel, soft_normals, oct_pack, oct_unpack, refine; from glb import write_glb, write_all, read_glb, accessor; from manifold3d import Manifold, Mesh, Error; from core import cyl, box, ball, MATS
    man = lambda V, F: Manifold(Mesh(np.asarray(V, np.float32), np.asarray(F, np.uint32))); sig = lambda V, F: float(np.einsum('ij,ij->i', V[F[:, 0]].astype(float), np.cross(V[F[:, 1]].astype(float), V[F[:, 2]].astype(float))).sum() / 6)
    t = time.time(); demo.build(T, '12345'); print(f'сцены: {time.time()-t:.1f} с'); D = {f: pickle.load(open(f'{T}/out/fig{f:02d}.pkl', 'rb')) for f in FIGS + [24]}; B = [b for d in D.values() for p in d['parts'] for b in p['bodies'] + (p['low'] or [])]; M = [man(b[0], b[1]) for b in B]; ok(all(m.status() == Error.NoError and m.volume() > 0 for m in M), f'тела замкнуты, объём > 0: {len(M)} тел, {sum(len(b[1]) for b in B)} треуг.')
    c = T + '/cache_out'; t = time.time(); export.export(T + '/out', c, force=True, quiet=True); t1 = time.time() - t; mt = lambda: [os.stat(f'{c}/fig{f:02d}.npz').st_mtime_ns for f in FIGS]; a = mt(); t = time.time(); export.export(T + '/out', c, quiet=True); ok(a == mt(), f'пакеты: {t1:.1f} с, повторный запуск без пересборки {time.time()-t:.2f} с'); P = {f: Pack(f'{c}/fig{f:02d}.npz') for f in FIGS + [24]}
    e = max(np.abs(a - b).max() for f in FIGS for a, b in whole(P[f], D[f])); q = P[18]; g = q.groups(); u = {q.names[q.W[k]] for L in g.values() for k in L}; ok({'Кольцо наружное', 'Кольцо внутреннее', 'Шарик', 'Обойма шариков'} <= u and len({int(q.P[k]) for L in g.values() for k in L if q.names[q.W[k]] == 'Шарик'}) == 1, f'рис.18: сборок {len(g)}, частей {sum(map(len, g.values()))}, шарики — одна сетка; имена {sorted(u)}'); ok(all(any(np.linalg.norm(q.X[k]) > 1 for k in L) for L in g.values()) and not np.any(q.X[q.W == 0]), 'у частей сборок есть вынос, у деталей целиком — нет'); ok(e < 5e-3, f'геометрия в пакетах = исходной, наибольшее расхождение {e:.4f} мм'); ok(len(P[35].meta['parts']) == 3 and P[35].P[0] == P[35].P[2] == P[35].P[3], f"рис.35: сдвинутая копия и зеркало — та же сетка, растянутая — отдельная ({len(P[35].meta['parts'])} сетки на {len(P[35].P)} экземпляров)"); ok(P[35].meta['parts'][P[35].P[0]]['hash'] == P[41].meta['parts'][P[41].P[0]]['hash'], 'одинаковые сетки рис.35 и 41 имеют один хэш')
    # нормали
    r = np.random.default_rng(1).normal(size=(20000, 3)); r /= np.linalg.norm(r, axis=1)[:, None]; ok(np.degrees(np.arccos(np.clip((oct_unpack(oct_pack(r)) * r).sum(1), -1, 1))).max() < .06, 'упаковка нормалей без потерь'); mv = lambda s: (np.asarray(s.to_mesh().vert_properties)[:, :3], np.asarray(s.to_mesh().tri_verts))
    V, F = mv(box(40, 30, 20)); N = soft_normals(V, F); g = np.cross(V[F[:, 1]] - V[F[:, 0]], V[F[:, 2]] - V[F[:, 0]]); g /= np.linalg.norm(g, axis=1)[:, None]; ok((np.repeat(g, 3, 0) * N).sum(1).min() > .99999, 'ящик: рёбра острые'); V, F = mv(cyl(40, 30)); N = soft_normals(V, F); X = V[F.ravel()]; s = np.abs(N[:, 2]) < .5; rd = X[s, :2] / np.linalg.norm(X[s, :2], axis=1)[:, None]; ok((rd * N[s, :2]).sum(1).min() > .9999 and np.abs(N[~s, 2]).min() > .9999, 'цилиндр: стенка гладкая, торцы плоские')
    w = 1.0
    for p in P.values():
        for i in range(len(p.meta['parts'])): V, F, N, S = p.mesh(i); g = np.cross(V[F[:, 1]] - V[F[:, 0]], V[F[:, 2]] - V[F[:, 0]]); l = np.linalg.norm(g, axis=1); q = l > 1e-3; w = min(w, ((g[q] / l[q, None])[:, None] * N.reshape(-1, 3, 3)[q]).sum(2).min())
    ok(w > .83, f'нормали углов отклонены от граней не более чем на {np.degrees(np.arccos(w)):.0f}°')
    # уточнение
    t = time.time(); k = 0; tr = 0; vr = []; z = 0
    for p in (P[1], P[2], P[18]):
        for i in range(len(p.meta['parts'])):
            V, F, N, S = p.mesh(i); o = f_ = 0; A = refine(V, F, N, S, .02, ang=6, lmin=.2); m = man(A[0], A[1]); z += not (m.status() == Error.NoError and m.volume() > 0); vr.append(m.volume() / sig(V, F)); tr += len(A[1]); k += 1      # шарик из 128 треугольников на 9 % меньше настоящего — после уточнения объём возвращается
    ok(not z and .97 < min(vr) and max(vr) < 1.10, f'уточнение: {k} сеток остались замкнутыми, {tr} треуг., объём ×{min(vr):.3f}…{max(vr):.3f}, {time.time()-t:.1f} с'); V, F = mv(ball(40, n=24)); A = refine(V, F, soft_normals(V, F), None, .01); d = lambda V, F: 20 - np.linalg.norm(V[F].mean(1), axis=1).min(); ok(d(A[0], A[1]) < d(V, F) / 8, f'шар из {len(F)} треуг.: отклонение от сферы {d(V, F):.3f} → {d(A[0], A[1]):.3f} мм')
    # срез
    n = len(P[18].P); J = dict(cache=c, inst={'18': list(range(n))}, out=T + '/cut.npz', cap='real'); full = sum(sig(*P[18].mesh(int(i))[:2]) for i in P[18].P); H = []; z = tr = 0
    for pl in ([dict(n=[0, 1, 0], d=0)], [dict(n=[0, -1, 0], d=0)], [dict(n=[0, -1, 0], d=0), dict(n=[0, 0, 1], d=600)]):
        export.cut({**J, 'planes': pl}); q = Pack(T + '/cut.npz'); dr = {i for _, i in q.meta['drop']}; v = [sig(*q.mesh(int(i))[:2]) for i in q.P]; z += sum(man(*q.mesh(i)[:2]).status() != Error.NoError for i in range(len(q.meta['parts']))) + sum(x <= 0 for x in v); tr += sum(len(q.mesh(i)[1]) for i in range(len(q.meta['parts']))); H.append(sum(v) + sum(sig(*P[18].mesh(int(P[18].P[i]))[:2]) for i in range(n) if i not in dr)); X = q.meta['parts'][0]['mats']; q.free()
    ok(not z, f'срез: все разрезанные сетки замкнуты, объём > 0, {tr} треуг.; торец чугуна — {X[1]}'); ok(abs((H[0] + H[1]) / full - 1) < .01, f'две половины вместе = целое: {(H[0]+H[1])/full:.4f}'); ok(full * .6 < H[2] < full * .85, f'вырез четверти оставил {H[2]/full:.0%} объёма')
    export.cut({**J, 'planes': [dict(n=[0, 1, 0], d=0)], 'only': '18.001'}); q = Pack(T + '/cut.npz'); ok({q.meta['uids'][u] for u in q.U} == {'18.001'} and {P[18].meta['uids'][P[18].U[i]] for _, i in q.meta['drop']} == {'18.001'}, 'cut.only: разрезана только названная строка'); q.free()
    # выноски: 60 случайных точек — подписи не перекрываются, внутри кадра, чужих точек не закрывают
    from callouts import place; g = np.random.default_rng(3); X = g.uniform((250, 200), (1350, 800), (60, 2)); hw = np.full(60, 16.0); t = time.time(); C = place(X, hw, 11.0, np.zeros((1001, 1601)), 1600, 1000); d = np.abs(C[:, None] - C[None]); d[np.arange(60), np.arange(60)] = 99; ov = int(((d[..., 0] < 32) & (d[..., 1] < 22)).sum() // 2); hid = int(((np.abs(X[:, None] - C[None])[..., 0] < 16) & (np.abs(X[:, None] - C[None])[..., 1] < 11)).sum())
    ok(ov == 0 and hid == 0 and (C > 0).all() and (C < (1600, 1000)).all(), f'выноски: 60 подписей, наложений {ov}, закрытых точек {hid}, {time.time()-t:.1f} с')
    # выборки
    s = Sel('19,2-4,18.5-7,35.p6,kind:bolt,mat:glass,sys:Рулев'); ok(s.figs == {19, 2, 3, 4, 36, 37, 38, 39, 40} and s.uids == {'18.005', '18.006', '18.007'} and s(35, '35.001', '6') and s(1, '1', kind='bolt') and s(1, '1', mats=['glass']) and not s(1, '01.001'), 'выборки деталей')
    # GLB
    W = boxes([world(P[f], k) for f in FIGS for k in range(len(P[f].P))]) / 1000; W = np.c_[W[:, 0], W[:, 2], -W[:, 4], W[:, 3], W[:, 5], -W[:, 1]]      # оси glTF: Y вверх
    for mode in ('inst', 'nodes', 'plain'):
        r = write_glb(f'{T}/t_{mode}.glb', c, FIGS, mode=mode, quiet=True); J, bb = read_glb(f'{T}/t_{mode}.glb'); L = []; ex = 0; qrot = lambda q: np.array([[1 - 2 * (q[1] ** 2 + q[2] ** 2), 2 * (q[0] * q[1] - q[2] * q[3]), 2 * (q[0] * q[2] + q[1] * q[3])], [2 * (q[0] * q[1] + q[2] * q[3]), 1 - 2 * (q[0] ** 2 + q[2] ** 2), 2 * (q[1] * q[2] - q[0] * q[3])], [2 * (q[0] * q[2] - q[1] * q[3]), 2 * (q[1] * q[2] + q[0] * q[3]), 1 - 2 * (q[0] ** 2 + q[1] ** 2)]])
        def mat(t=(0, 0, 0), q=(0, 0, 0, 1), s=(1, 1, 1)): M = np.eye(4); M[:3, :3] = qrot(np.asarray(q, float)) * np.asarray(s, float); M[:3, 3] = t; return M
        def walk(i, M):
            nonlocal ex
            x = J['nodes'][i]; M = M @ mat(x.get('translation', (0, 0, 0)), x.get('rotation', (0, 0, 0, 1)), x.get('scale', (1, 1, 1)))
            if 'mesh' in x:
                V = np.vstack([accessor(J, bb, p['attributes']['POSITION'])[:, :3] for p in J['meshes'][x['mesh']]['primitives']]).astype(float); at = x.get('extensions', {}).get('EXT_mesh_gpu_instancing', {}).get('attributes'); I = [mat(*z) for z in zip(*(accessor(J, bb, at[k]) for k in ('TRANSLATION', 'ROTATION', 'SCALE')))] if at else [np.eye(4)]; ex += len(I) * ('uid' in x['extras'])
                for K in I: Q = M @ K; L.append(V @ Q[:3, :3].T + Q[:3, 3])
            for j in x.get('children', ()): walk(j, M)
        walk(0, np.eye(4)); one, e = match(boxes(L), W); al = all(v['byteOffset'] % 4 == 0 and v.get('byteStride', 4) % 4 == 0 for v in J['bufferViews']) and all(accessor(J, bb, p['indices']).max() < J['accessors'][p['attributes']['POSITION']]['count'] for m in J['meshes'] for p in m['primitives'])
        ext = J.get('extensionsUsed', []); ok(not ext if mode == 'plain' else 'KHR_mesh_quantization' in ext and ('EXT_mesh_gpu_instancing' in ext) == (mode == 'inst'), f'GLB {mode}: расширения {ext or "нет"}')
        ok(one and e < 1e-5 and al and ex == len(W), f"GLB {mode}: {r['mb']} МБ, экземпляров {r['instances']}, узлов {r['nodes']}, сеток {r['meshes']}; положения совпадают до {e*1e6:.1f} мкм")
    r = write_glb(f'{T}/t_anim.glb', c, FIGS, anim=4, quiet=True); J, bb = read_glb(f'{T}/t_anim.glb'); mv = [k['target']['node'] for k in J['animations'][0]['channels']]; hs = [x for x in J['nodes'] if 'uid_asm' in x.get('extras', {})]; ok(r['mode'] == 'nodes' and len(set(mv)) == len(mv) == r['moving'] and len(hs) == sum(len(P[f].groups()) for f in FIGS) and all(J['nodes'][j]['extras'].get('part') for x in hs for j in x['children']), f"GLB с разборкой: {r['mb']} МБ, движется {len(mv)} узлов, пустышек сборок {len(hs)}")
    r = write_all(f'{T}/s.glb', c, FIGS, 'sys', quiet=True); n = [q['instances'] for q in r.values()]; ok(sorted(os.path.basename(k) for k in r) == ['s.glb', 's_brakes_air.glb', 's_engine.glb', 's_suspension_axles.glb'] and n[0] == sum(n[1:]), f'GLB по системам: {[os.path.basename(k) for k in r]}, экземпляров {n}'); [os.remove(k) for k in r]
    f = BUS + '/out/fig30.pkl'      # настоящий рисунок, если готов
    if os.path.exists(f):
        db = __import__('registry').db(); n = export.pack_fig(BUS + '/out', 30, T + '/r30.npz', {r['uid']: r for r in db['rows']}, db['figs'], quiet=True); q = Pack(T + '/r30.npz'); d = pickle.load(open(f, 'rb')); e = max(np.abs(a - b).max() for a, b in whole(q, d))
        ok(len(q.AT) == len(d['inst']) and e < 5e-3, f"настоящий рис.30 «{q.meta['title']}»: деталей {len(q.AT)}, с частями {n[0]}, сеток {n[1]}, расхождение {e:.4f} мм"); q.free()
    print(f'— внутри Blender ({time.time()-T0:.0f} с от начала) —', flush=True); run(['-P', os.path.abspath(__file__)], lambda l: l.startswith(('  да', '  НЕТ', 'Traceback', '  File', 'ОСТАНОВЛЕНО')) or 'Error' in l); f = T + '/inner.json'; r = json.load(open(f, encoding='utf-8')) if os.path.exists(f) else ['проверка внутри Blender не дошла до конца']; bad.extend(r)
def run(args, show):
    import demo
    r = subprocess.Popen([demo.BL, '-b', '--factory-startup', *args], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, encoding='utf-8', errors='replace')
    for l in r.stdout:
        if show(l): print(l.rstrip(), flush=True)
    return r.wait()
# ═════════════ картинки ═════════════
def real():
    """настоящий рис.30 (передняя подвеска) и рис.0 (габаритный макет) из bus/out → prev/kit_blend_6.png"""
    from PIL import Image, ImageDraw; from callouts import font; r = T + '/real'; os.makedirs(r, exist_ok=True); L = [('r_ex_lab', 'рис.30: разнос с номерами позиций'), ('r_place', 'рис.30 разнесён на своём месте, вокруг «призрак»'), ('r_cut', 'разрез рис.30 плоскостью y>510'), ('r_open', 'кузов срезан, остальное цело')]
    json.dump(dict(defaults=dict(res=[1200, 800], samples=96), shots=[dict(name='r_ex', figs='30', explode=1.0, labels='pos', studio='white', dir=[-35, 26]), dict(name='r_place', figs='30', ghost='0.001-0.002,0.008-0.009,0.023-0.026', explode={'30': .7}, dir=[-40, 18], fit='30', margin=1.15),
        dict(name='r_cut', figs='30', dir=[60, 22], cut='y>510'), dict(name='r_open', figs='0,30', dir=[55, 16], cut=dict(plane='y>0', only='0.001-0.003,0.006'))]), open(T + '/real.json', 'w', encoding='utf-8'), ensure_ascii=False)
    c = run(['-P', BL + '/build_blend.py', '--', '--figs', '0,30', '--shots', T + '/real.json', '--outdir', r], lambda l: 'кадр «' in l or 'Error' in l or 'ОСТАНОВЛЕНО' in l or 'Traceback' in l); ok(c == 0, 'рендер настоящих данных')
    if c: return
    S = Image.new('RGB', (2400, 1600)); d = ImageDraw.Draw(S)
    for i, (n, s) in enumerate(L): x, y = i % 2 * 1200, i // 2 * 800; S.paste(Image.open(f'{r}/{n}.png').convert('RGB'), (x, y)); d.text((x + 14, y + 10), s, fill=(24, 26, 30), font=font(30), stroke_width=3, stroke_fill=(255, 255, 255))
    S.save(BUS + '/prev/kit_blend_6.png'); print('  →', BUS + '/prev/kit_blend_6.png')
def pics(what='main'):
    """what: main — картинки 1–3, palette — 4, styles — 5"""
    styles = what == 'styles'
    import demo; from PIL import Image, ImageDraw; from callouts import font; from core import MATS
    if not os.path.exists(T + '/out/fig24.pkl'): demo.build(T, '12345')
    J = json.load(open(BL + '/demo_shots.json', encoding='utf-8')); r = T + '/r'; prev = BUS + '/prev'; os.makedirs(r, exist_ok=True); st = ('soft', 'light', 'white', 'dark', 'blue', 'none'); J['shots'] = [q for q in J['shots'] if (q['name'] == 'palette') == (what == 'palette')]
    if styles: J['shots'] = [dict(name='st_' + s, figs='2', dir=[-32, 24], lens=75, studio=s, res=[1000, 667], samples=96) for s in st] + [dict(name='st_eevee', figs='2', dir=[-32, 24], lens=75, engine='EEVEE', res=[1000, 667]), dict(name='st_draft', figs='2', dir=[-32, 24], lens=75, res=[1000, 667], samples=16, noise=.1)]
    json.dump(J, open(T + '/shots.json', 'w', encoding='utf-8'), ensure_ascii=False); c = run(['-P', BL + '/build_blend.py', '--', '--in', T + '/out', '--shots', T + '/shots.json', '--outdir', r], lambda l: 'кадр «' in l or 'Error' in l or 'ОСТАНОВЛЕНО' in l or 'Traceback' in l); ok(c == 0, 'рендер кадров')
    if c: return
    cap = lambda d, x, y, s, f, a='la': d.text((x, y), s, fill=(24, 26, 30), font=f, anchor=a, stroke_width=3, stroke_fill=(255, 255, 255)); O = lambda n: Image.open(f'{r}/{n}.png').convert('RGBA')
    def sheet(L, nx, w, h, f):
        S = Image.new('RGB', (nx * w, -(-len(L) // nx) * h), 'white'); d = ImageDraw.Draw(S); ft = font(int(h / 26))
        for i, (n, s) in enumerate(L): im = O(n); b = Image.new('RGBA', im.size, (255, 255, 255, 255)); b.alpha_composite(im); x, y = i % nx * w, i // nx * h; S.paste(b.convert('RGB').resize((w, h), Image.LANCZOS), (x, y)); cap(d, x + 14, y + 10, s, ft)
        S.save(f); print('  →', f)
    if styles: return sheet([('st_' + s, f'studio="{s}"') for s in st] + [('st_eevee', 'engine="EEVEE"'), ('st_draft', 'черновик: 16 проходов')], 2, 1000, 667, prev + '/kit_blend_5.png')
    if what == 'palette':
        im = O('palette').convert('RGB'); d = ImageDraw.Draw(im); I = json.load(open(r + '/palette.json', encoding='utf-8'))['items']; K = list(MATS); ft = font(int(im.width / 118)); ok(len(I) == len(K), f'палитра: {len(I)} материалов')
        for x, k in zip(I, K): b = x['box']; cap(d, (b[0] + b[2]) / 2, b[3] + im.width / 400, k, ft, 'ma')
        im.save(prev + '/kit_blend_4.png'); return print('  →', prev + '/kit_blend_4.png')
    for i in (1, 2): O(f'kit_blend_{i}').convert('RGB').save(f'{prev}/kit_blend_{i}.png'); print(f'  → {prev}/kit_blend_{i}.png')
    sheet([('hub_labels_lab', 'разнос и выноски: explode=1, labels="uid", studio="white"'), ('hub_cut', 'вырез четверти: planes y<0, z>600, крепёж целиком'), ('hub_ghost', '«призрак»: ghost=[18.001-18.003]'), ('hub_ortho', 'сечение: ortho, y>0, cap="red"')], 2, 1200, 800, prev + '/kit_blend_3.png')
if __name__ == '__main__':
    try: import bpy; IN = True
    except ImportError: IN = False
    if IN:
        try: inner()
        except BaseException: import traceback; traceback.print_exc(); sys.stdout.flush(); os._exit(1)
        os._exit(0)
    os.makedirs(T, exist_ok=True); os.makedirs(BUS + '/prev', exist_ok=True); os.path.exists(T + '/inner.json') and os.remove(T + '/inner.json')
    a = {q for q in sys.argv[1:] if q in ('--quick', '--pics', '--palette', '--styles', '--real')}
    if not a or '--quick' in a: outer(); print(f'проверки: {time.time()-T0:.0f} с')
    if not a or '--pics' in a: pics(); print(f'картинки готовы, всего {time.time()-T0:.0f} с')
    if not a or '--palette' in a: pics('palette')
    if '--styles' in a: pics('styles')
    if '--real' in a: real()
    print('ВСЁ В ПОРЯДКЕ' if not bad else f'ОШИБОК {len(bad)}: ' + '; '.join(bad)); sys.exit(bool(bad))
