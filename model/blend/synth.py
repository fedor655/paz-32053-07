"""synth.py — синтетические figNN.pkl для проверки масштабируемости (формат registry.Fig.save). Запускать нашим PY:
  PY synth.py [--out DIR] [--figs 60] [--meshes 60] [--tris 1000] [--inst 13000]
Точёные детали со случайным ступенчатым профилем в габарите автобуса; строки берутся настоящие из data/rows.json."""
import sys, os, json, pickle, argparse, time
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); BUS = os.path.dirname(HERE); sys.path.insert(0, BUS)
for q in (sys.stdout, sys.stderr):
    if hasattr(q, 'reconfigure'): q.reconfigure(encoding='utf-8', errors='replace')      # вывод в файл на Windows
a = argparse.ArgumentParser(); a.add_argument('--out', default=os.path.join(BUS, 'tmp', 'blend', 'out')); a.add_argument('--figs', type=int, default=60); a.add_argument('--meshes', type=int, default=60); a.add_argument('--tris', type=int, default=1000); a.add_argument('--inst', type=int, default=13000); x = a.parse_args()
from core import MATS
t0 = time.time(); g = np.random.default_rng(7); R = json.load(open(os.path.join(BUS, 'data', 'rows.json'), encoding='utf-8')); by = {}
for r in R['rows']:
    if r['q']: by.setdefault(r['fig'], []).append(r['uid'])
figs = sorted(f for f in by if len(by[f]) > 3)[:x.figs]; os.makedirs(x.out, exist_ok=True); per = np.full(len(figs), x.inst // len(figs)); per[:x.inst - per.sum()] += 1; keys = [m for m in MATS if m not in ('glass_tint', 'electrolyte')]; n = 25; k = max(3, x.tris // (2 * n)); tri = ni = 0
def lathe(r0, h):
    """замкнутый профиль из k точек: снаружи ступени, внутри цилиндр; n сегментов"""
    m = k - 2; z = np.sort(np.r_[0, 1, np.repeat(g.random((m - 1) // 2 + 1), 2)[:m - 2]]) * h; r = r0 * (.62 + .38 * np.repeat(g.random(m), 2)[:m]); P = np.r_[np.c_[r, z], [[r0 * .4, h], [r0 * .4, 0]]]; an = np.arange(n) * 2 * np.pi / n
    V = np.stack([P[:, None, 0] * np.cos(an), P[:, None, 0] * np.sin(an), np.broadcast_to(P[:, None, 1], (k, n))], 2).reshape(-1, 3); i, j = np.meshgrid(np.arange(k), np.arange(n), indexing='ij'); A = i * n + j; B = i * n + (j + 1) % n; C = ((i + 1) % k) * n + (j + 1) % n; D = ((i + 1) % k) * n + j
    return V.astype('f4'), np.vstack([np.stack([A, B, C], 2).reshape(-1, 3), np.stack([A, C, D], 2).reshape(-1, 3)]).astype('u4')
for f, c in zip(figs, per):
    parts = []; ce = np.array([g.uniform(-5600, 1200), g.uniform(-1000, 1000), g.uniform(400, 2400)])
    for _ in range(x.meshes): V, F = lathe(g.lognormal(3.0, .7), g.lognormal(3.2, .7)); parts.append(dict(bodies=[(V, F, keys[g.integers(len(keys))])], low=None, proxy=None, info=dict(h=1.0))); tri += len(F)
    inst = []
    for q in range(c):
        i = q if q < x.meshes else int(g.integers(x.meshes)); T = np.eye(4); T[:3, :3] = np.linalg.qr(g.normal(size=(3, 3)))[0]; T[:3, :3] *= np.sign(np.linalg.det(T[:3, :3])); T[:3, 3] = ce + g.normal(size=3) * (420, 260, 220); inst.append((by[f][q % len(by[f])], i, T, g.normal(size=3) * 300))
    pickle.dump(dict(fig=f, title=R['figs'][str(f)], base=np.eye(4), parts=parts, inst=inst, skips={}, notes=[]), open(os.path.join(x.out, f'fig{f:02d}.pkl'), 'wb'), protocol=5); ni += c
print(f'синтетика: рисунков {len(figs)}, сеток {len(figs)*x.meshes}, треуг. {tri}, экземпляров {ni}, {time.time()-t0:.1f} с → {x.out}')
