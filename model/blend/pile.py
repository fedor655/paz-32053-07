"""pile.py — россыпь деталей с настоящей физикой падения (для предметной съёмки и проверки материалов). Запускается Blender'ом:
  blender.exe -b --factory-startup -P pile.py -- job.json
 job: {pack: пакет .npz (export.py), n: [сколько штук каждой сетки], out: файл .json с матрицами [[№сетки, T 4×4 в мм],…], radius: радиус засыпки мм (70), seed, frames (220), wall: радиус бортика мм (0 — без него)}
 Детали падают на плоскость z=0 выпуклыми оболочками; масштаб физики 1 ед. = 10 мм (в метрах мелочь ведёт себя неустойчиво)."""
import bpy, sys, os, json, math, random
import numpy as np
from mathutils import Matrix, Quaternion, Vector
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from geo import Pack
J = json.load(open(sys.argv[sys.argv.index('--') + 1], encoding='utf-8')); p = Pack(J['pack']); rnd = random.Random(J.get('seed', 1)); K = .1; rad = J.get('radius', 70) * K
for o in list(bpy.data.objects): bpy.data.objects.remove(o)
sc = bpy.context.scene; bpy.ops.rigidbody.world_add(); w = sc.rigidbody_world; w.substeps_per_frame = 24; w.solver_iterations = 40; sc.gravity = (0, 0, -60); sc.frame_end = J.get('frames', 220); w.point_cache.frame_end = sc.frame_end
def body(o, kind, shape, fr=.7):
    bpy.context.view_layer.objects.active = o; o.select_set(True); bpy.ops.rigidbody.object_add(type=kind); r = o.rigid_body; r.collision_shape = shape; r.friction = fr; r.restitution = .05; r.use_margin = True; r.collision_margin = .004; r.linear_damping = .08; r.angular_damping = .35; o.select_set(False); return r
bpy.ops.mesh.primitive_cube_add(size=1); f = bpy.context.object; f.scale = (400, 400, 4); f.location = (0, 0, -2); bpy.ops.object.transform_apply(scale=True); body(f, 'PASSIVE', 'BOX', .8)
if J.get('wall'):
    r = J['wall'] * K
    for i in range(24):
        a = 2 * math.pi * i / 24; bpy.ops.mesh.primitive_cube_add(size=1); q = bpy.context.object; q.scale = (.6, r * .3, 60); q.location = (r * math.cos(a), r * math.sin(a), 30); q.rotation_euler = (0, 0, a); bpy.ops.object.transform_apply(location=False, rotation=False, scale=True); body(q, 'PASSIVE', 'BOX', .1)
items = [i for i, n in enumerate(J['n']) for _ in range(n)]; rnd.shuffle(items); D = {}; L = []; z = 3.0; bb = p.bounds()
for k, i in enumerate(items):
    if i not in D: V, F, N, S = p.mesh(i, True); me = bpy.data.meshes.new(str(i)); c = bb[i].mean(0); me.from_pydata(((V - c) * K).tolist(), [], F.tolist()); D[i] = (me, c)
    me, c = D[i]; o = bpy.data.objects.new(f'{k}', me); sc.collection.objects.link(o); a = rnd.uniform(0, 2 * math.pi); r = rad * math.sqrt(rnd.random()); size = float(np.linalg.norm(bb[i][1] - bb[i][0])) * K; z += size * .16; o.location = (r * math.cos(a), r * math.sin(a), z + size * .5); o.rotation_mode = 'QUATERNION'; q = Quaternion([rnd.gauss(0, 1) for _ in range(4)]); q.normalize(); o.rotation_quaternion = q; b = body(o, 'ACTIVE', 'CONVEX_HULL'); b.mass = max(.02, size ** 3 * .002); L.append((i, o))
for f in range(1, sc.frame_end + 1): sc.frame_set(f)
dg = bpy.context.evaluated_depsgraph_get(); out = []
for i, o in L:
    M = np.array(o.evaluated_get(dg).matrix_world); M[:3, 3] /= K; T = np.eye(4); T[:3, 3] = -D[i][1]; M = M @ T
    if np.linalg.norm(M[:2, 3]) < 900: out.append([i, M.tolist()])
json.dump(out, open(J['out'], 'w')); print('россыпь:', len(out), 'из', len(L), '→', J['out'])
