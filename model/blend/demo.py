"""demo.py — показательные и проверочные сцены конвейера Blender из деталей fast.py:  PY demo.py ПАПКА [12…] [--sim]  → ПАПКА/out/figNN.pkl (в bus/out ничего не пишется)
 1 россыпь крепежа (рис.1; раскладка — demo_pile.json, --sim пересчитать её физикой Blender) · 2 натюрморт из материалов кузова (рис.2) · 3 ступица: разнос, срез, «призрак» (рис.18) · 4 палитра всех core.MATS (рис.24)
 5 проверочные рисунки 35 и 41: повторы между рисунками, сдвинутая копия, зеркало, неравномерный масштаб, упрощённые сетки"""
import sys, os, json, subprocess, time
HERE = os.path.dirname(os.path.abspath(__file__)); BUS = os.path.dirname(HERE); sys.path[:0] = [q for q in (BUS, HERE) if q not in sys.path]
import registry
registry.db()
from registry import *
from fast import *
import export
HERE = os.path.dirname(os.path.abspath(__file__))      # после импорта: в registry есть своя HERE
BL = os.environ.get('BLENDER') or 'C:/Program Files/Blender Foundation/Blender 4.0/blender.exe'
def spline(P, k=10):
    """гладкая кривая через точки (Катмулл — Ром), k точек на участок"""
    P = np.asarray(P, float); Q = np.vstack([2 * P[0] - P[1], P, 2 * P[-1] - P[-2]]); t = np.linspace(0, 1, k, endpoint=False)[:, None]; out = [.5 * (2 * b + (c - a) * t + (2 * a - 5 * b + 4 * c - d) * t * t + (3 * b - a - 3 * c + d) * t ** 3) for a, b, c, d in zip(Q, Q[1:], Q[2:], Q[3:])]; return np.vstack(out + [P[-1:]])
def rows_of(F, n): return ([r['row'] for r in F.rows.values() if r['q']] * 9)[:n]
def pile(D, sim=False):
    P = [(bolt(12, 50), 4), (bolt(10, 35), 5), (bolt(8, 25, washer=True), 5), (bolt(8, 30, head_='cyl', mat='phosphate'), 4), (bolt(6, 20, head_='pan'), 5), (bolt(10, 30, head_='hexflange'), 3), (bolt(6, 16, head_='csk', mat='zinc_white'), 4),
         (nut(12), 5), (nut(10), 5), (nut(8, kind='flange', mat='zinc_white'), 4), (nut(14, 1.5, kind='castle'), 3), (nut(10, kind='lock', mat='zinc_white'), 4), (nut(8, kind='cap', mat='chrome'), 3), (nut(8, kind='wing'), 2),
         (washer(12), 5), (washer(10, mat='zinc_white'), 5), (spring_washer(12), 6), (spring_washer(10, mat='phosphate'), 6), (tooth_washer(8, mat='spring'), 3), (cotter(4, 36, 0, mat='zinc_white'), 3), (stud(10, 45), 3), (grease(8, 1, 45), 2), (circlip_ext(22), 2), (balls(9.5), 4), (seal_washer(12, 18, 1.5), 4), (clevis(8, 30), 2)]
    f = os.path.join(HERE, 'demo_pile.json')
    if sim or not os.path.exists(f):
        F = Fig(1); [F.add(r, p, at=Tr(0, 0, 0)) for (p, _), r in zip(P, rows_of(F, len(P)))]; F.save(quiet=True); export.export(D + '/out', D + '/cache_out', [1], quiet=True); k = export.Pack(D + '/cache_out/fig01.npz'); assert len(k.meta['parts']) == len(P); o = [int(q) for q in k.P]
        json.dump(dict(pack=D + '/cache_out/fig01.npz', n=[n for _, n in P], out=D + '/pile.json', radius=44, wall=82, seed=5, frames=220), open(D + '/job.json', 'w')); r = subprocess.run([BL, '-b', '--factory-startup', '-P', HERE + '/pile.py', '--', D + '/job.json'], capture_output=True, text=True, encoding='utf-8', errors='replace')
        if not os.path.exists(D + '/pile.json'): raise SystemExit(r.stdout[-800:] + r.stderr[-800:])
        json.dump([[o.index(i), T] for i, T in json.load(open(D + '/pile.json'))], open(f, 'w'))
    F = Fig(1); R = rows_of(F, len(P)); [F.add(R[i], P[i][0], at=np.array(T)) for i, T in json.load(open(f))]; F.save(quiet=True)
def still(D):
    F = Fig(2); rows = [r['row'] for r in F.rows.values() if r['q']]; it = iter(rows)
    def A(p, T=None, mat=None): F.add(next(it), p, at=np.eye(4) if T is None else T, mat=mat)
    # панель кузова: гнутый лист с отбортовкой, цветная полоса, четыре винта; прислонена к стойке
    sec = strip2([(-150, -16), (-150, 0), (-62, 0), (-50, -7), (50, -7), (62, 0), (150, 0), (150, -16)], 1.6, 6); pan = on('yz', ext(sec, 210)).translate((-105, 0, 0)); pan = drill(pan, [Tr(x, y, 0) for x in (-88, 88) for y in (-132, 132)], 6.4)
    TP = Tr(-95, 10, 0) @ Rz(-8) @ Ry(76) @ Tr(-105, 0, 0); A(pan, TP, 'paint_body'); A(ext(rect2(210, 96, 2), .5).translate((0, 0, -7 + .8)), TP, 'paint_accent'); F.add(next(it), bolt(6, 14, head_='ocsk', mat='zinc_white'), at=[TP @ Tr(x, y, 1.6) for x, y in ((-88, -132), (-88, 132), (88, -132), (88, 132))])
    TG = Tr(52, 168, 3) @ Rz(62) @ Rx(83) @ Tr(0, 62, 0); A(rbox(150, 120, 5, 12, a='ccc'), TG, 'glass'); A(rbox(150, 10, 14, 3), Tr(52, 168, -2) @ Rz(62), 'rubber')
    A(Part([(rev([(9, 0), (24, 0), (24, 6), (19, 10), (19, 28), (24, 32), (24, 38), (9, 38)], r=1.6), 'rubber'), (tube(18, 12, 44, -3, c=.8), 'zinc')]), Tr(62, 58, 3))
    br = union(rbox(86, 60, 12, 10), rev([(0, 0), (23, 0), (23, 46), (0, 46)], r=1.5), ext(poly2([(-40, 0), (-20, 0), (-20, 38)], 2), 8).rotate((90, 0, 0)).translate((0, 4, 11)), ext(poly2([(40, 0), (20, 0), (20, 38)], 2), 8).rotate((90, 0, 0)).translate((0, 4, 11))); A(drill(diff(br, cyl(26, 80, -5)), grid_at(2, 2, 64, 40, 12), 9, cb=(17, 1.2)), Tr(40, -52, 0) @ Rz(28), 'cast_iron')
    al = diff(union(rev([(0, 0), (34, 0), (34, 6), (27, 9), (25, 24), (0, 28)], r=2.4), many(rev([(0, 0), (7, 0), (7, 10), (0, 10)], r=1), ring_at(4, 62)), many(rbox3(4, 18, 20, 1.5, a='ccl'), [Rz(a) @ Tr(26, 0, 2) @ Rz(90) for a in range(0, 360, 45)])), cyl(52, 20, -1, 46)); A(drill(al, ring_at(4, 62, z=10), 6.6), Tr(132, 24, 0), 'alu_cast')
    def lens(m, D=44, h=13): return Part([(rev_sheet([(0, h), (D * .3, h * .93), (D * .46, h * .55), (D / 2, 1), (D / 2 + 3, 1)], 2.2, 2) - union([torus(D * k, 1.4, h * z) for k, z in ((.2, .90), (.38, .84), (.56, .76), (.74, .62))]).translate((0, 0, -1.6)), m)])
    A(lens('lens_red'), Tr(126, -52, 0)); A(lens('lens_orange'), Tr(98, -108, 0)); A(rev_sheet([(0, 19), (8, 18.6), (15, 16.4), (21, 11.5), (24.5, 4), (25, 1), (31, 1)], 1.2, 4), Tr(176, 84, 0), 'chrome'); A(rbox3(96, 70, 16, 6), Tr(16, -150, 0) @ Rz(12), 'fabric'); A(rbox(60, 40, 9, 2), Tr(182, -30, 0) @ Rz(-30), 'plywood')
    A(tube(30, 22, 12, c=1), Tr(106, 92, 0), 'brass'); A(rev([(0, 0), (10, 0), (10, 18), (6, 22), (0, 22)], r=1), Tr(186, 34, 0), 'steel'); A(pipe(spline([(-20, -196, 5), (66, -200, 5), (150, -168, 5), (210, -96, 5), (228, -10, 5)]), 10, 6, r=0, n=32), None, 'hose')
    A(bolt(10, 40), Tr(150, -104, 8.6) @ Rz(52) @ Ry(96.4)); A(nut(10), Tr(174, -80, 0)); A(spring_washer(10), Tr(160, -62, 0)); A(washer(10, mat='copper'), Tr(206, 8, 0)); F.save(quiet=True)
def hub(D):
    F = Fig(18); it = iter([r['row'] for r in F.rows.values() if r['q']]); F.base = Tr(300, 0, 600) @ Ry(90)
    def A(p, mat=None, ex=None): F.add(next(it), p, at=np.eye(4), mat=mat, ex=ex)
    H = diff(union(rev([(0, 0), (78, 0), (78, 14), (56, 18), (50, 70), (0, 74)], r=4), many(rev([(0, 0), (13, 0), (13, 20), (0, 20)], r=1.5), ring_at(6, 134)), many(box(6, 30, 52, a='ccl'), [Rz(60 * i + 30) @ Tr(56, 0, 8) @ Rz(90) for i in range(6)])), cyl(80, 46, -1), cyl(52, 22, 44), cyl(34, 60, 60)); A(drill(H, ring_at(6, 134, z=20), 11, cb=(22, 1.2)), 'cast_iron', (0, 0, 170))
    A(tube(170, 82, 1.2, -1.2), 'paronite', (0, 0, 60)); C = diff(rev([(0, -14), (60, -14), (85, -12), (85, -1.2), (0, -1.2)], r=2), cyl(28, 40, -30)); A(drill(C, ring_at(6, 134, z=0), 11), 'alu_cast', (0, 0, -60)); A(union(cyl(24, 150, -60, c=1.5), cyl(30, 40, 2, c=.8), cyl(34, 6, 42, c=.5)), 'steel', (0, 0, -10))
    A(asm(('Кольцо наружное', rev([(33, 20), (40, 20), (40, 38), (33, 38), (33, 33), (31.6, 29), (33, 25)], r=.7), 'steel_bright'), ('Кольцо внутреннее', rev([(15, 20), (22, 20), (22, 25), (23.4, 29), (22, 33), (22, 38), (15, 38)], r=.7), 'steel_bright', (0, 0, 30)), ('Шарик', split(union([ball(11, (27.5 * math.cos(a), 27.5 * math.sin(a), 29)) for a in np.linspace(0, 2 * pi, 10)[:-1]])), 'chrome', ('r', 25)), ('Обойма шариков', tube(58, 52, 2, 28), 'brass', (0, 0, -25))), None, (0, 0, 95))
    A(Part([(rev([(17, 60), (26, 60), (26, 66), (22, 66), (17, 62.5)], r=.5), 'rubber'), (rev_sheet([(25.6, 60.4), (25.6, 65.6), (20, 65.6)], .8), 'steel')]), None, (0, 0, 250)); F.bolt_up(ring_at(6, 134, z=18.8), grip=30.8, top=[(next(it), spring_washer(10)), (next(it), bolt(10, 45))], bottom=[(next(it), nut(10))], ex=(0, 0, 190)); F.save(quiet=True)
def palette(D, nx=12):
    F = Fig(24); K = list(MATS); base = union(rbox3(34, 34, 9, 2.2), rev([(0, 8), (11, 8), (11, 10), (8, 12), (8, 14), (0, 14)], r=.6)); s = diff(union(base, ball(24, (0, 0, 23), n=48)), torus(24.4, 1.6, 23, n=48))
    for i, (k, r) in enumerate(zip(K, rows_of(F, len(K)))): F.add(r, Part(s, k), at=Tr((i % nx) * 44, -(i // nx) * 72, 0))
    F.save(quiet=True); return K
def checks(D):
    """рис.35 и 41: A — одна сетка на двух рисунках; B — та же сетка, «запечённая» в другом месте; C — зеркало; S — неравномерный масштаб; L — деталь с упрощённой сеткой"""
    brk = diff(union(box(40, 30, 6, a='ccl'), box(6, 30, 40, at=(-17, 0, 0), a='ccl')), cyl(8, 20, -5).translate((8, 6, 0))); far = tf(brk, Tr(310, -40, 25) @ Rz(37) @ Rx(20)); b8, n8 = bolt(8, 25), nut(8)
    raw = lambda F, k, p, M, mat: F.inst.append((F.uid(k), F._part(p, mat), np.asarray(M, float), np.zeros(3)))      # Fig.add запрещает зеркало и масштаб в матрице, но конвейер обязан пережить и такие данные
    F = Fig(35); R = rows_of(F, 9); F.add(R[0], brk, at=[Tr(0, 0, 0), Tr(0, 60, 0) @ Rz(90)], mat='steel', ex=(0, 0, 50)); F.add(R[1], far, at=Tr(0, 0, 0), mat='steel'); raw(F, R[2], brk, Tr(80, 0, 0) @ np.diag([1.0, -1, 1, 1]), 'steel'); raw(F, R[3], brk, Tr(160, 0, 0) @ np.diag([1.0, 2.0, 1, 1]), 'paint_grey'); F.add(R[4], b8, at=[Tr(i * 20, -80, 0) for i in range(12)]); F.save(quiet=True)
    G = Fig(41); R = rows_of(G, 9); G.add(R[0], tf(brk, np.eye(4)), at=Tr(0, 200, 0), mat='steel'); G.add(R[1], brk, at=Tr(80, 200, 0), mat='rubber'); G.add(R[2], b8, at=[Tr(i * 20, 280, 0) for i in range(5)], ex=(0, 0, 40)); G.add(R[3], n8, at=Tr(120, 280, 0)); G.save(quiet=True)
def build(D, which='1235', sim=False):
    D = os.path.abspath(D).replace('\\', '/'); os.makedirs(D + '/out', exist_ok=True); h = registry.HERE; registry.HERE = D
    try: return {k: {'1': lambda d: pile(d, sim), '2': still, '3': hub, '4': palette, '5': checks}[k](D) for k in which}
    finally: registry.HERE = h
if __name__ == '__main__':
    for q in (sys.stdout, sys.stderr):
        if hasattr(q, 'reconfigure'): q.reconfigure(encoding='utf-8', errors='replace')      # вывод в файл на Windows
    a = [q for q in sys.argv[1:] if not q.startswith('--')]; t = time.time()
    if not a: raise SystemExit(__doc__)
    build(a[0], a[1] if len(a) > 1 else '12345', '--sim' in sys.argv); print(f'сцены готовы за {time.time()-t:.1f} с → {a[0]}/out')
