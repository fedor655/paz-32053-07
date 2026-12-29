"""pack.py — упаковщик рисунков out/figNN.pkl + data/rows.json в компактные файлы веб-просмотра. Справка — B/docs/web.md.

  PY B/web/pack.py                              всё из B/out → B/web/data/*.js (открывать B/web/index.html)
  PY B/web/pack.py --src ПАПКА --dst ПАПКА      другая папка с figNN.pkl; в dst копируются index.html, app.js, style.css и кладётся data/
  ключи: --figs 1-20,35   только эти рисунки     --rows файл    другой rows.json      --single файл.html   ещё и один самодостаточный HTML
         --fig0           вместе с габаритным макетом рис. 0 (только проверить масштаб; без ключа рис. 0 в сборку не попадает)
         --cache файл|нет кэш кодирования (прерванный запуск продолжается с места остановки)     --chunk 1.5  размер куска, МБ до base64     --quiet

Что внутри (сжатие zlib, в браузере — DecompressionStream; .js с base64, поэтому работает и с диска, и с сервера):
  data/meta.js   JSON (рисунки, системы, строки, части, материалы, имена) + двоичные таблицы: экземпляры деталей и состав сборок (часть, имя, матрица, вынос);
                 деталь из нескольких физических вещей разложена на части (subparts.py): по именам из core.asm, а где их нет — по несвязанным кускам; одинаковые части хранятся один раз;
  data/gNNN.js   сетки: одинаковые хранятся один раз (по хэшу), вершины сварены, позиции — uint16 в коробке сетки (шаг ≥ 0,002 мм),
                 треугольники — обход в ширину по смежности (≈2 байта на треугольник вместе с вершинами),
                 три упрощённых уровня — только индексы в те же вершины (точный и средний — Manifold.simplify, грубый, для мелочи на экране, — кластеризация вершин);
                 нормали со сглаживанием по излому 33° (как crease в gl.py) браузер считает сам и пишет октаэдром 2×int16."""
import sys, os, json, pickle, time, zlib, base64, argparse, glob, shutil, struct, re
HERE = os.path.dirname(os.path.abspath(__file__)); B = os.path.dirname(HERE); sys.path.insert(0, B)
import numpy as np
from manifold3d import Manifold, Mesh, Error
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import breadth_first_order, connected_components
from core import MATS, mesh_hash
from registry import WHY
import subparts

FMT = 5                      # версия формата (проверяется в app.js)
Q0 = 0.002                   # самый мелкий шаг квантования, мм
# Уровни: 1 — точный, виден в неподвижном кадре; 2 — средний, для карт теней и движения на слабой видеокарте; 3 — грубый, для мелочи в несколько пикселей
R1, R2 = 0.009, 1 / 14       # уровни 1 и 2: допуск упрощения, уровень 3: ячейка кластеризации (в долях диагонали)
E1, T1 = 0.7, 0.4            # уровень 1: допуск не больше E1 мм и T1 толщины стенки — иначе лист пересекает сам себя, а обивка проступает сквозь соседний слой
E2, T2 = 6.0, 0.9            # то же для уровня 2
VER = (4, Q0, R1, R2, E1, T1, E2, T2)   # кэш кодирования годен, пока не изменилось ничего из этого
MAX_ALL, MAX_FILE = 45e6, 15e6   # пределы: весь набор и один файл
STREAMS = ('H', 'K', 'S', 'Q', 'Rl', 'Rh', 'Pl', 'Ph', 'Ll', 'Lh', 'X')   # порядок потоков в куске

# ───────────── системы (дерево слева) и кузовные рисунки, прозрачные в режиме «рентген» ─────────────
GROUPS = [('Двигатель', [1, 2, 3, 4, 5, 6, 7, 8]), ('Питание, впуск и выпуск', [9, 10, 11, 12, 13, 14, 15, 16]), ('Охлаждение', [17, 18, 19, 20]),
          ('Трансмиссия', [21, 22, 23, 24, 25, 26, 27, 28, 29]), ('Подвеска, мосты, колёса', [30, 31, 32, 33, 34, 35]), ('Рулевое управление', [36, 37, 38, 39, 40]),
          ('Тормоза и пневмосистема', [41, 42, 43, 44, 45, 46, 47, 48, 49, 50]), ('Электрооборудование', [51, 52, 53, 54, 55, 56, 57, 58]),
          ('Кузов', [59, 60, 61, 63, 64, 65, 66, 67, 68, 69, 70, 71, 72, 73, 74, 76, 89]), ('Двери', [77, 78, 79, 80]),
          ('Салон и кабина', [62, 75, 81, 82, 86, 87, 88]), ('Отопление', [83, 84, 85])]
SHELL = {60, 61, 63, 64, 66, 67, 68, 69, 70, 71, 72, 73, 74, 76, 77, 79, 80, 89}
MAT_RU = {'steel': 'сталь', 'steel_dark': 'сталь тёмная', 'steel_bright': 'сталь шлифованная', 'zinc': 'сталь, цинк жёлтый', 'zinc_white': 'сталь, цинк белый', 'phosphate': 'сталь, фосфат', 'chrome': 'сталь, хром', 'spring': 'сталь пружинная', 'cast_iron': 'чугун', 'forged': 'сталь, поковка',
          'alu': 'алюминий', 'alu_cast': 'алюминий, литьё', 'copper': 'медь', 'brass': 'латунь', 'bronze': 'бронза', 'babbitt': 'баббит', 'solder': 'припой', 'paint_body': 'сталь, эмаль белая', 'paint_accent': 'сталь, эмаль синяя', 'paint_grey': 'сталь, краска серая', 'paint_black': 'сталь, краска чёрная',
          'paint_engine': 'чугун, краска серая', 'paint_green': 'чугун, краска зелёная', 'paint_frame': 'сталь, грунт-эмаль чёрная', 'paint_wheel': 'сталь, эмаль колёсная', 'paint_red': 'сталь, краска красная', 'paint_yellow': 'сталь, краска жёлтая', 'primer': 'сталь, грунтовка', 'panel_int': 'сталь, эмаль салона', 'panel_hdf': 'ДВП, эмаль салона',
          'rubber': 'резина', 'tyre': 'резина шинная', 'rubber_grey': 'резина серая', 'hose': 'резина армированная', 'plastic_black': 'пластмасса чёрная', 'plastic_grey': 'пластмасса серая', 'plastic_white': 'пластмасса белая', 'plastic_red': 'пластмасса красная', 'plastic_blue': 'пластмасса синяя',
          'plastic_orange': 'пластмасса оранжевая', 'plastic_green': 'пластмасса зелёная', 'plastic_yellow': 'пластмасса жёлтая', 'nylon': 'полиамид', 'glass': 'стекло', 'glass_tint': 'стекло тонированное', 'lens_clear': 'рассеиватель прозрачный', 'lens_red': 'рассеиватель красный', 'lens_orange': 'рассеиватель оранжевый',
          'lens_green': 'рассеиватель зелёный', 'lens_blue': 'рассеиватель синий', 'mirror': 'зеркало', 'reflector': 'отражатель', 'fabric': 'ткань обивочная', 'fabric2': 'ткань обивочная бордовая', 'vinyl': 'винилискожа', 'foam': 'поролон', 'felt': 'войлок', 'insulation': 'утеплитель', 'linoleum': 'линолеум', 'plywood': 'фанера',
          'hardboard': 'ДВП', 'trim': 'пластик облицовочный', 'carpet': 'ковровое покрытие', 'gasket': 'прокладочный материал', 'paronite': 'паронит', 'cork': 'пробка', 'paper': 'фильтровальная бумага', 'friction': 'фрикционный материал', 'ceramic': 'керамика', 'carbon': 'графит', 'electrolyte': 'электролит',
          'label': 'табличка', 'label_red': 'табличка красная', 'copper_wire': 'медь обмоточная', 'wire_red': 'провод красный', 'wire_black': 'провод чёрный', 'wire_blue': 'провод синий', 'wire_yellow': 'провод жёлтый', 'wire_green': 'провод зелёный', 'wire_white': 'провод белый', 'wire_brown': 'провод коричневый',
          'pvc_tape': 'лента ПВХ', 'dial': 'шкала', 'dial_mark': 'деления шкалы', 'dial_needle': 'стрелка прибора', 'lubricant': 'смазка', 'silver': 'серебро'}
WHY_RU = {'ASM': 'Сборка: построены её составные части', 'ALT': 'Вариант исполнения: построена другая деталь', 'DUP': 'Та же деталь построена в другой строке', 'KIT': 'Расходный материал или комплект без собственной формы', 'NA': 'На ПАЗ-32053-07 не ставится'}

# ───────────── уровни детализации ─────────────
def rowids(V1, V):
    """номера строк V, совпадающих с V1 (Manifold.simplify оставляет подмножество исходных вершин)"""
    a = np.ascontiguousarray(V, np.float32).view('V12').ravel(); b = np.ascontiguousarray(V1, np.float32).view('V12').ravel(); u, ix = np.unique(a, return_index=True)
    j = np.searchsorted(u, b); j[j == len(u)] = 0; return ix[j], bool((u[j] == b).all())
def cluster(V, F, h):
    """кластеризация вершин с шагом h: ячейку представляет вершина, ближайшая к центру масс ячейки; номера вершин исходные"""
    used = np.unique(F); P = V[used].astype(np.float64); g = np.floor((P - P.min(0)) / h + .5).astype(np.int64); n = g.max(0) + 1
    u, iv = np.unique((g[:, 0] * n[1] + g[:, 1]) * n[2] + g[:, 2], return_inverse=True); m = len(u); c = np.bincount(iv, minlength=m)
    C = np.stack([np.bincount(iv, P[:, i], m) / c for i in range(3)], 1); d = ((P - C[iv]) ** 2).sum(1); o = np.lexsort((d, iv)); f = np.r_[True, np.diff(iv[o]) > 0]
    rep = np.empty(m, np.int64); rep[iv[o][f]] = used[o[f]]; mp = np.zeros(len(V), np.int64); mp[used] = rep[iv]; T = mp[F]
    T = T[(T[:, 0] != T[:, 1]) & (T[:, 1] != T[:, 2]) & (T[:, 2] != T[:, 0])]
    if not len(T): return T
    return np.unique(np.take_along_axis(T, (T.argmin(1)[:, None] + np.arange(3)) % 3, 1), axis=0)
def lods(V, F):
    """три упрощённых уровня [(треугольники, погрешность мм)]; нет выигрыша — (None, 0), тогда берётся предыдущий. Номера вершин исходные"""
    dg = float(np.linalg.norm(np.ptp(V, axis=0))); out = [(None, 0.)] * 3; base = F.astype(np.int64)
    if len(F) > 60:
        m = Manifold(Mesh(V, F)); was = 0.
        if m.status() == Error.NoError and abs(m.volume()) > 1e-9:
            t = 2 * abs(m.volume()) / max(m.surface_area(), 1e-9)                      # средняя толщина стенки
            for k, (e, gain) in enumerate(((min(R1 * dg, E1, T1 * t), .85), (min(R1 * dg, E2, T2 * t), .8))):
                if e < was * 1.5: continue
                s = m.simplify(e)
                if s.is_empty() or abs(s.volume() / m.volume() - 1) > .12 or s.num_tri() > len(base) * gain: continue
                g = s.to_mesh(); ids, ok = rowids(np.asarray(g.vert_properties)[:, :3], V)
                if ok: base = ids[np.asarray(g.tri_verts)].astype(np.int64); out[k] = (base, e); was = e
    if len(base) > 60:
        T = cluster(V, base, dg * R2)
        if 0 < len(T) < len(base) * .7: out[2] = (T, .45 * R2 * dg)
    return out

# ───────────── кодирование треугольников обходом по смежности ─────────────
def topo(T, nv):
    """обход в ширину: возвращает T в порядке обхода с вершинами (a,b — общая с предшественником сторона, c — третья), номера предшественников p, вид стороны s (3 — новая затравка),
    d — вершина предшественника напротив стороны, и для каждой «читаемой» вершины: значение, треугольник, признак первого появления, расстояние назад"""
    nt = len(T); T = T.astype(np.int64); u = T.ravel(); v = np.roll(T, -1, 1).ravel(); k = u * nv + v; o = np.argsort(k, kind='stable'); ks = k[o]; j = np.searchsorted(ks, v * nv + u); j[j == len(ks)] = 0
    tw = np.where(ks[j] == v * nv + u, o[j] // 3, np.repeat(np.arange(nt), 3)); r = np.repeat(np.arange(nt), 3); g = csr_matrix((np.ones(6 * nt, np.int8), (np.r_[r, tw], np.r_[tw, r])), shape=(nt, nt))
    nc, lab = connected_components(g, directed=False)
    if nc > 1: st = np.sort(np.unique(lab, return_index=True)[1]); g = g + csr_matrix((np.ones(2 * len(st) - 2, np.int8), (np.r_[st[:-1], st[1:]], np.r_[st[1:], st[:-1]])), shape=(nt, nt))
    od, pr = breadth_first_order(g, 0, directed=True, return_predecessors=True); assert len(od) == nt
    pos = np.empty(nt, np.int64); pos[od] = np.arange(nt); T = T[od]; p = np.r_[0, pos[pr[od[1:]]]]; PT = T[p]; s = np.full(nt, 3); rot = np.zeros(nt, np.int64)
    for r_ in range(3):
        a, b = T[:, r_], T[:, (r_ + 1) % 3]
        for q, (i, l) in enumerate(((1, 2), (2, 0), (0, 1))): h = (s == 3) & (PT[:, i] == b) & (PT[:, l] == a); h[0] = False; s[h] = q; rot[h] = r_
    # роль вершин зависит от поворота предшественника, поэтому сначала повернуть все, затем переопределить s
    T = np.take_along_axis(T, (rot[:, None] + np.arange(3)) % 3, 1); PT = T[p]; ok = s != 3; s2 = np.full(nt, 3)
    for q, (i, l) in enumerate(((1, 2), (2, 0), (0, 1))): h = ok & (s2 == 3) & (PT[:, i] == T[:, 1]) & (PT[:, l] == T[:, 0]); s2[h] = q
    s = s2; d = np.where(s == 0, PT[:, 0], np.where(s == 1, PT[:, 1], PT[:, 2])); root = s == 3
    seq = T.copy(); seq[~root, 0] = T[~root, 2]; m = np.ones((nt, 3), bool); m[~root, 1:] = False; val = seq[m]; tri = np.repeat(np.arange(nt), 3).reshape(nt, 3)[m]
    un, ix, iv = np.unique(val, return_index=True, return_inverse=True); o2 = np.argsort(ix); num = np.empty_like(o2); num[o2] = np.arange(len(o2)); new = np.zeros(len(val), bool); new[ix] = True
    back = np.cumsum(new) - 1 - num[iv]; return T, p, s, d, val, tri, new, back
def zig(a): return (a << 1) ^ (a >> 63)
def wrap(r): return ((r + 32768) & 65535) - 32768
def codes(T, p, s, tri, new, ext, st):
    """общие потоки уровня: K — код треугольника (шаг предшественника·8 + сторона·2 + «новая вершина»), Q — признаки «новая» у затравок, R — ссылки назад,
    X — не поместившиеся значения в том порядке, в каком их встретит декодер. ext — для каждой читаемой вершины ссылка/номер (−1 — нет)"""
    nt = len(p); dp = np.diff(p, prepend=0); root = s == 3; one = np.zeros(nt, np.int64); one[tri[new & ~root[tri]]] = 1; st['K'].append((np.minimum(dp, 31) * 8 + s * 2 + one).astype(np.uint8))
    st['Q'].append((new[root[tri]].reshape(-1, 3) * np.array([1, 2, 4])).sum(1).astype(np.uint8)); st['R'].append(ext[~new]); k = np.flatnonzero(dp >= 31); b = np.flatnonzero(ext >= 65535)
    st['X'].append(np.r_[dp[k], ext[b]][np.argsort(np.r_[np.searchsorted(tri, k) - .5, b], kind='stable')])
def encode(V, F):
    """сетка → потоки (словарь bytes) и сведения (числа вершин и треугольников, погрешности уровней, объём, коробка)"""
    st = {k: [] for k in ('K', 'S', 'Q', 'R', 'P', 'L', 'X')}; nv = len(V); lo = V.min(0).astype(np.float64); step = max(float(np.ptp(V, axis=0).max()) / 65535, Q0); q = np.minimum(65535, np.round((V - lo) / step)).astype(np.int64); L = lods(V, F)
    # уровень 0: топология и позиции (предсказание: параллелограмм a+b−d или одна из вершин стороны; остаток — zigzag по модулю 2^16)
    T, p, s, d, val, tri, new, back = topo(F, nv); codes(T, p, s, tri, new, np.where(new, -1, back), st); num = np.full(nv, -1, np.int64); num[val[new]] = np.arange(int(new.sum())); vi, ti = val[new], tri[new]; Q = q[vi]; rt = s[ti] == 3
    a, b, dd = q[T[ti, 0]], q[T[ti, 1]], q[d[ti]]; res = wrap(Q[None] - np.stack([a + b - dd, a, b])); sel = np.log2(np.abs(res) + 1.0).sum(2).argmin(0); r = res[sel, np.arange(len(Q))]
    r[rt] = wrap(Q - np.r_[np.zeros((1, 3), np.int64), Q[:-1]])[rt]; st['S'].append(sel[~rt].astype(np.uint8)); st['P'].append(zig(r).ravel()); ln = [0, 0, 0]
    # упрощённые уровни: номера вершин уровня 0, новые — разностью с вершиной a общей стороны
    for i, (T1, e) in enumerate(L):
        if T1 is None: continue
        T1 = num[T1]; assert (T1 >= 0).all(); T, p, s, d, val, tri, new, back = topo(T1, nv); vi, ti = val[new], tri[new]; dl = zig(vi - np.where(s[ti] == 3, np.r_[0, vi[:-1]], T[ti, 0])); ext = back.copy(); ext[new] = dl; codes(T, p, s, tri, new, ext, st); st['L'].append(dl); ln[i] = len(T1)
    out = {'H': struct.pack('<5I4f', int((num >= 0).sum()), len(F), *ln, *map(float, lo), step), 'X': np.concatenate(st['X']).astype(np.uint32).tobytes()}
    for k in ('K', 'S', 'Q'): out[k] = b''.join(x.tobytes() for x in st[k])
    for k in ('R', 'P', 'L'): z = np.minimum(np.concatenate(st[k]) if st[k] else np.zeros(0, np.int64), 65535).astype(np.uint16); out[k + 'l'] = (z & 255).astype(np.uint8).tobytes(); out[k + 'h'] = (z >> 8).astype(np.uint8).tobytes()
    P = V[F].astype(np.float64); vol = abs(float(np.einsum('ij,ij->i', P[:, 0], np.cross(P[:, 1], P[:, 2])).sum()) / 6)
    return out, dict(nv=nv, nt=len(F), ln=ln, e=[float(e) for _, e in L], vol=vol, lo=V.min(0).tolist(), hi=V.max(0).tolist())

# ───────────── упаковка ─────────────
def js(name, raw, lvl=9): return f'BUS_DATA("{name}","' + base64.b64encode(zlib.compress(raw, lvl)).decode() + '");\n'
def figset(t):
    out = set()
    for x in filter(None, t.split(',')): a, _, b = x.partition('-'); out |= set(range(int(a), int(b or a) + 1))
    return out
def container(meta, arrays):
    """[длина JSON][JSON][выравнивание][массивы] — разделы описаны в JSON: имя → [тип, смещение, число]"""
    sec, blob, off = {}, [], 0
    for k, (t, a) in arrays.items(): b = np.asarray(a).astype(t).tobytes(); sec[k] = [t.replace('<', ''), off, len(b) // np.dtype(t).itemsize]; pad = -len(b) % 8; blob.append(b + b'\0' * pad); off += len(b) + pad
    j = json.dumps({**meta, 'sec': sec}, ensure_ascii=False, separators=(',', ':')).encode(); j += b' ' * (-(len(j) + 4) % 8); return struct.pack('<I', len(j)) + j + b''.join(blob)
def main(argv=None):
    a = argparse.ArgumentParser(formatter_class=argparse.RawDescriptionHelpFormatter, description=__doc__)
    a.add_argument('--src', default=os.path.join(B, 'out')); a.add_argument('--dst', default=HERE); a.add_argument('--rows', default=os.path.join(B, 'data', 'rows.json')); a.add_argument('--figs', default=''); a.add_argument('--single', default='')
    a.add_argument('--cache', default=os.path.join(B, 'tmp', 'web', 'cache.pkl')); a.add_argument('--chunk', type=float, default=1.5); a.add_argument('--fig0', action='store_true'); a.add_argument('--quiet', action='store_true'); x = a.parse_args(argv); t0 = time.time(); say = (lambda *k, **q: None) if x.quiet else print; tty = sys.stdout.isatty(); sp = lambda n: f'{n:,}'.replace(',', ' ')
    db = json.load(open(x.rows, encoding='utf-8')); rows = db['rows']; r0 = os.path.join(B, 'data', 'rows0.json')
    if x.fig0 and os.path.exists(r0): rows = rows + [dict(r, fig=99) for r in json.load(open(r0, encoding='utf-8'))]; db['figs']['99'] = 'Габаритный макет (рис. 0, проверка масштаба)'       # 0 в просмотрщике значит «рисунок не выбран»
    known = {r['fig'] for r in rows} | ({0} if x.fig0 else set()); rid = {r['uid']: i for i, r in enumerate(rows)}; only = figset(x.figs)
    files = [f for f in sorted(glob.glob(os.path.join(x.src, 'fig*.pkl'))) if re.fullmatch(r'fig\d+\.pkl', os.path.basename(f)) and (not only or int(re.findall(r'\d+', os.path.basename(f))[0]) in only)]
    num = lambda f: int(re.findall(r'\d+', os.path.basename(f))[0]); skip = [f for f in files if num(f) not in known]; files = [f for f in files if num(f) in known]
    if skip: say('  не из каталога, пропущены: ' + ', '.join(f'рис. {num(f)}' for f in skip) + (' (габаритный макет; добавить — ключ --fig0)' if any(num(f) == 0 for f in skip) else ''))
    if not files: raise SystemExit(f'в папке {x.src} нет figNN.pkl с рисунками каталога')
    cache = {}; cf = None if x.cache in ('', 'нет', 'no', '0') else x.cache
    if cf and os.path.exists(cf):
        try: c = pickle.load(open(cf, 'rb')); cache = c['d'] if c.get('v') == VER else {}
        except Exception: cache = {}
    def keep(d):
        """записать кэш: сначала во временный файл, чтобы прерывание его не испортило"""
        if not cf: return
        os.makedirs(os.path.dirname(os.path.abspath(cf)), exist_ok=True); tmp = f'{cf}.{os.getpid()}.tmp'
        with open(tmp, 'wb') as h: pickle.dump(dict(v=VER, d=d), h, protocol=5)
        os.replace(tmp, cf)
    mats = {}; meshes = {}; order = []; parts = []; pkey = {}; shapes = subparts.Shapes(); sid = []; names = {('', 0): 0}; kits = []; kkey = {}; kbox = []; I = dict(row=[], part=[], m=[], e=[]); skips = {}; notes = {}; warn = []; hit = 0; saved = time.time()
    def mesh(V, F):
        """сетка → номер; кодируется один раз"""
        nonlocal hit
        V = np.asarray(V, np.float32); F = np.asarray(F, np.uint32); h = mesh_hash(V, F)
        if h not in meshes:
            if h in cache: hit += 1
            else: cache[h] = encode(V, F)
            meshes[h] = len(order); order.append(h)
        return meshes[h]
    def mat(m): return mats.setdefault(m, len(mats))
    for f in files:
        with open(f, 'rb') as fh: D = pickle.load(fh)
        n = D['fig']; pid = {}; need = {i for _, i, _, _ in D['inst']}
        for i, p in enumerate(D['parts']):
            if i not in need: continue
            g = lambda L: tuple((mesh(V, F), mat(m)) for V, F, m in L if len(F)); c = []
            def piece(k):
                if k not in pkey: pkey[k] = len(parts); parts.append(k)
                return pkey[k]
            try:
                S = subparts.split(p)
                if S is None:
                    k = (g(p['bodies']), g(p['low']) if p['low'] else ())
                    if not k[0]: warn.append(f'рис. {n}, деталь {i}: пустая сетка'); continue
                    c.append((piece(k), 0, np.eye(4), np.zeros(3)))
                else:
                    for q in S:
                        j, M = shapes.add(q['bodies'])
                        if j == len(sid): sid.append(piece((g(q['bodies']), ())))
                        c.append((sid[j], names.setdefault((q['name'], q['auto']), len(names)), M, q['ex']))
            except Exception as e: warn.append(f'рис. {n}, деталь {i}: {type(e).__name__} {e}'); continue
            k = tuple((a, b, np.round(M[:3], 4).tobytes(), np.round(e, 2).tobytes()) for a, b, M, e in c)
            if k not in kkey: kkey[k] = len(kits); kits.append(c); W = np.vstack([b[0] for b in p['bodies'] if len(b[1])]); kbox.append((*W.min(0), *W.max(0)))
            pid[i] = kkey[k]
        for u, i, T, e in D['inst']:
            if i not in pid: continue
            if u not in rid: warn.append(f'нет строки {u} в rows.json'); continue
            T = np.asarray(T, float)
            if not np.isfinite(T).all(): warn.append(f'{u}: матрица с NaN'); continue
            I['row'].append(rid[u]); I['part'].append(pid[i]); I['m'].append(T[:3, :4]); I['e'].append(np.asarray(e, float) if np.isfinite(e).all() else np.zeros(3))
        for u, s in D['skips'].items():
            if u in rid: skips[rid[u]] = [s['why'], [rid[o] for o in s.get('of', []) if o in rid], s.get('note', '') or '']
        if D.get('notes'): notes[n] = [str(t) for t in D['notes']]
        if tty: say(f'\r  рис. {n:2d}: деталей {len(kits)}, сеток {len(order)}, экземпляров {len(I["row"])}, {time.time() - t0:.0f} с   ', end='', flush=True)
        if len(order) - hit and time.time() - saved > 15: keep(cache); saved = time.time()
    if tty: say()
    if not order: raise SystemExit('в рисунках нет ни одной поставленной детали')
    keep(cache if only else {h: cache[h] for h in order})
    # порядок загрузки: сначала упрощённые тела крепежа и крупные сетки, мелочь в конце
    info = [cache[h][1] for h in order]; size = np.array([np.linalg.norm(np.subtract(i['hi'], i['lo'])) for i in info]); lowm = {m for k in parts for m, _ in k[1]}; rank = sorted(range(len(order)), key=lambda i: (i not in lowm, -size[i])); new = np.empty(len(order), np.int64); new[rank] = np.arange(len(order))
    data = os.path.join(x.dst, 'data'); os.makedirs(data, exist_ok=True); out = {}; chunks = []; cur = []; acc = 0
    def flush():
        nonlocal cur, acc
        if not cur: return
        S = [b''.join(cache[order[i]][0][k] for i in cur) for k in STREAMS]; raw = struct.pack('<4sII', b'BUSG', FMT, len(cur)) + struct.pack(f'<{len(S)}I', *map(len, S)) + b''.join(s + b'\0' * (-len(s) % 4) for s in S)
        name = f'g{len(chunks):03d}'; out[name] = js(name, raw); chunks.append([name, len(cur), len(out[name]), int(sum(info[i]['nt'] for i in cur))]); cur = []; acc = 0
    for i in rank:
        cur.append(i); acc += sum(len(v) for v in cache[order[i]][0].values()) * .62       # ≈ сжатый размер
        if acc > x.chunk * 1e6: flush()
    flush()
    # таблица экземпляров: по рисункам и строкам; матрицы float32
    o = np.lexsort((np.array(I['part'], int), np.array(I['row'], int))) if I['row'] else np.zeros(0, int); M = np.array(I['m'], np.float32).reshape(-1, 12)[o]; E = np.array(I['e'], np.float32).reshape(-1, 3)[o]
    mk = sorted(mats, key=mats.get); P = []
    for b0, b1 in parts:
        ms = [info[m] for m, _ in b0]; lo = np.min([i['lo'] for i in ms], 0); hi = np.max([i['hi'] for i in ms], 0); w = sum(info[m]['vol'] * MATS.get(mk[t], (0,) * 6 + (7.85,))[6] for m, t in b0) * 1e-6
        P.append([[v for m, t in b0 for v in (int(new[m]), t)], [v for m, t in b1 for v in (int(new[m]), t)], *(round(float(v), 3) for v in (*lo, *hi)), float(f'{w:.4g}')])
    multi = [k for k, c in enumerate(kits) if len(c) > 1]; at = {}; C = []; kb = {}
    for k in multi:                                      # состав сборок подряд; габарит — по вершинам самой детали
        at[k] = len(C); C += kits[k]; kb[k] = [*(round(float(v), 1) for v in kbox[k]), float(f'{sum(P[p][8] for p, *_ in kits[k]):.4g}')]
    pieces = int(sum(len(kits[k]) for k in I['part']))
    figs = sorted({r['fig'] for r in rows}); G = [[g, [f for f in L if f in figs]] for g, L in GROUPS]; rest = [f for f in figs if not any(f in L for _, L in G)]
    if rest: G.append(['Прочее', rest])
    col = lambda k: [r.get(k) for r in rows]; built = set(I['row'])
    meta = dict(v=FMT, title='ПАЗ-32053-07', date=time.strftime('%d.%m.%Y'), figs=[[f, db['figs'].get(str(f), f'Рисунок {f}'), int(f in SHELL)] for f in figs], groups=G, notes={**{str(k): v for k, v in notes.items()}},
                mats=[[k, MAT_RU.get(k, k), *MATS.get(k, (150, 150, 150, 0, .5, 1, 7.85))] for k in mk], why=WHY_RU, rows=dict(fig=col('fig'), row=col('row'), page=col('page'), pos=col('pos'), code=col('code'), name=col('name'), q=col('q'), q2=col('q4234'), note={str(i): r['note'] for i, r in enumerate(rows) if r.get('note')}),
                skips={str(k): v for k, v in sorted(skips.items())}, parts=P, names=[[t, a] for t, a in names], kb=kb, chunks=chunks, meshes=len(order), err=[[float(f'{v:.4g}') for v in info[i]['e']] for i in rank], tris=int(sum(info[m]['nt'] for b0, _ in parts for m, _ in b0)))
    out['meta'] = js('meta', container(meta, dict(row=('<u2', np.array(I['row'], int)[o]), part=('<u2', np.array(I['part'], int)[o]), m=('<f4', M), e=('<f4', E), kn=('<u2', [len(c) for c in kits]), kp=('<u4', [at[k] if len(c) > 1 else c[0][0] for k, c in enumerate(kits)]),
                                             cp=('<u2', [c[0] for c in C]), cn=('<u2', [c[1] for c in C]), ct=('<f4', np.array([c[2][:3] for c in C], np.float32).reshape(-1)), ce=('<f4', np.array([c[3] for c in C], np.float32).reshape(-1)))))
    for f in glob.glob(os.path.join(data, '*.js')):
        if os.path.basename(f)[:-3] not in out: os.remove(f)
    for k, s in out.items():
        p = os.path.join(data, k + '.js'); tmp = f'{p}.{os.getpid()}.tmp'
        with open(tmp, 'w', encoding='ascii', newline='\n') as h: h.write(s)
        os.replace(tmp, p)
    if os.path.abspath(x.dst) != os.path.abspath(HERE):
        for f in ('index.html', 'app.js', 'style.css'):
            if os.path.exists(os.path.join(HERE, f)): shutil.copy2(os.path.join(HERE, f), os.path.join(x.dst, f))
    if x.single: single(x.single, out)
    tot = sum(map(len, out.values())); top = max(map(len, out.values())); act = [i for i, r in enumerate(rows) if r['q']]; nt = sum(i['nt'] for i in info)
    ktri = [sum(info[m]['nt'] for p, *_ in c for m, _ in parts[p][0]) for c in kits]; res = dict(files=len(out), bytes=tot, max=top, meshes=len(order), parts=len(parts), inst=len(I['row']), pieces=pieces, kits=len(kits), multi=len(multi), tris=nt, tris_inst=int(sum(ktri[k] for k in I['part'])), rows=len(act), built=sum(i in built for i in act), skipped=sum(i in skips and i not in built for i in act), warn=warn, sec=time.time() - t0)
    lv = lambda i, k: next((v for v in reversed(i['ln'][:k + 1]) if v), i['nt']); pc = ' / '.join('%.0f %%' % (100 * sum(lv(i, k) for i in info) / max(1, nt)) for k in range(3))
    say(f"рисунков {len(files)}, строк {res['built']} + пропуски {res['skipped']} из {len(act)}; деталей {len(kits)}, уникальных сеток {len(order)} (из кэша {hit}), экземпляров {res['inst']}\n"
        f"сборок {len(multi)}, разных частей {len(shapes.L)}, частей во всех экземплярах {pieces}\n"
        f"треугольников {sp(nt)} (во всех экземплярах {sp(res['tris_inst'])}), упрощённые уровни {pc}\n"
        f"файлов {len(out)}, {tot / 1e6:.2f} МБ (meta {len(out['meta']) / 1e6:.2f}, самый большой {top / 1e6:.2f}), {tot / max(1, nt):.2f} байт на треугольник, {res['sec']:.1f} с → {x.dst}")
    for w in warn[:20]: say('  ВНИМАНИЕ', w)
    if tot > MAX_ALL: say(f'  ВНИМАНИЕ: весь набор {tot / 1e6:.1f} МБ — больше {MAX_ALL / 1e6:.0f} МБ')
    if top > MAX_FILE: say(f'  ВНИМАНИЕ: самый большой файл {top / 1e6:.1f} МБ — больше {MAX_FILE / 1e6:.0f} МБ, уменьшите --chunk')
    if x.single: n = os.path.getsize(x.single); say(f'один файл: {x.single}, {n / 1e6:.1f} МБ' + (f' — больше {MAX_FILE / 1e6:.0f} МБ, публиковать лучше папкой' if n > MAX_FILE else ''))
    return res
def single(path, out):
    """один самодостаточный HTML: стили, код и данные внутри"""
    rd = lambda f: open(os.path.join(HERE, f), encoding='utf-8').read(); h = rd('index.html')
    h = re.sub(r'<link[^>]*href="style\.css"[^>]*>', lambda m: '<style>\n' + rd('style.css') + '\n</style>', h)
    h = re.sub(r'<script src="app\.js"></script>', lambda m: '<script>window.BUS_INLINE={};window.BUS_DATA=(n,s)=>{BUS_INLINE[n]=s}</script>\n' + ''.join(f'<script>{s}</script>\n' for s in out.values()) + '<script>\n' + rd('app.js').replace('</script', '<\\/script') + '\n</script>', h)
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    with open(path, 'w', encoding='utf-8', newline='\n') as f: f.write(h)
if __name__ == '__main__':
    for q in (sys.stdout, sys.stderr):
        if hasattr(q, 'reconfigure'): q.reconfigure(encoding='utf-8', errors='replace')      # вывод в файл на Windows
    main()
