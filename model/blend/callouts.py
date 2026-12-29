"""callouts.py — номера деталей поверх готового кадра. Вызывается из build_blend.py (ключи ракурса labels и ids) или вручную: PY callouts.py КАДР.json [--by pos|uid|name|fig] [--o файл.png] [--no-lines] [--no-draw]
 Рядом с кадром NAME.png лежат NAME.ids.png — карта экземпляров (номер k = R + 256·G + 65536·B, 0 — фон) и NAME.json: {image,W,H,by,camera,items:[{uid,pos,name,fig,xy,area,box,label}]}, items[k−1] — экземпляр k.
 xy — точка внутри видимой части, area — видимая площадь, пикс., box — рамка x0,y0,x1,y1, label — где стоит подпись. Годится и для подсказок/ссылок на картинке в вебе.
 Одна выноска на позицию рисунка (у экземпляра с наибольшей видимой площадью); у строк без номера («–») при by=pos выноски нет — берите by=uid. Подпись ищет свободное место рядом, не пересекая другие. Границы деталей обводятся тонкой линией (--no-lines — без неё)."""
import sys, os, json, math, re
import numpy as np
from PIL import Image, ImageDraw, ImageFont
def font(s, bold=True):
    for f in (('arialbd.ttf',) if bold else ()) + ('arial.ttf',):
        try: return ImageFont.truetype(f, s)
        except OSError: pass
    return ImageFont.load_default()
def edges(ids):
    """граница между разными номерами, линия в 2 пикселя карты: [h,w] 0…1"""
    e = np.zeros(ids.shape, bool); x = ids[:, 1:] != ids[:, :-1]; y = ids[1:] != ids[:-1]; e[:, 1:] |= x; e[:, :-1] |= x; e[1:] |= y; e[:-1] |= y; return e.astype(np.float32)
def load_ids(t, W):
    """карта номеров [h,w] и гладкие линии границ. Свежая NAME.ids.npy от Blender (бывает двойного разрешения) превращается в NAME.ids.png; при повторном рисовании линии строятся по PNG"""
    if os.path.exists(t + '.ids.npy'):
        a = np.load(t + '.ids.npy'); k = a.shape[1] // W; e = edges(a); h = a.shape[0] // k; e = e[:h * k, :W * k].reshape(h, k, W, k).mean((1, 3)); a = a[::k, ::k][:h, :W]; Image.fromarray(np.stack([a & 255, a >> 8 & 255, a >> 16 & 255], 2).astype(np.uint8)).save(t + '.ids.png', optimize=True); os.remove(t + '.ids.npy'); return a, e
    a = np.asarray(Image.open(t + '.ids.png')).astype(np.uint32); a = a[..., 0] | a[..., 1] << 8 | a[..., 2] << 16; return a, edges(a) * .6
def measure(J, ids):
    """дописать в items видимую площадь, рамку и точку внутри видимой части, самую далёкую от её края"""
    from scipy import ndimage as nd
    n = len(J['items']); area = np.bincount(ids.ravel(), minlength=n + 1); e = np.zeros(ids.shape, bool); e[:, 1:] |= ids[:, 1:] != ids[:, :-1]; e[1:] |= ids[1:] != ids[:-1]; e[[0, -1]] = True; e[:, [0, -1]] = True; D = nd.distance_transform_edt(~e); v = np.flatnonzero(area[1:]) + 1; m = dict(zip(v.tolist(), nd.maximum_position(D, ids, v))) if len(v) else {}; S = nd.find_objects(ids.astype(np.int32), n)
    for k, x in enumerate(J['items'], 1): x['area'] = int(area[k]); x['xy'] = [int(m[k][1]), int(m[k][0])] if k in m else None; x['box'] = [S[k - 1][1].start, S[k - 1][0].start, S[k - 1][1].stop, S[k - 1][0].stop] if S[k - 1] else None; x.pop('label', None)
def place(P, hw, r, occ, W, H, sweeps=6):
    """места подписей: P [n,2] — точки на деталях, hw [n] — полуширины подписей, r — полувысота, occ — интегральная карта занятости [H+1,W+1] → центры [n,2].
    Для каждой подписи перебираются направления и удаления; штрафы: наложение подписей (60), чужая точка под подписью (30), линия через подпись (20), пересечение линий (14), подпись поверх деталей (7), длина. Сначала крайние детали, затем проходы исправления"""
    n = len(P); a = np.arange(36) * 2 * math.pi / 36 + .09; R = np.array([2.2, 2.9, 3.8, 5, 6.5, 8.5, 11, 14, 18, 23, 29]); off = np.stack([np.outer(R, np.cos(a)) * r * 1.15, -np.outer(R, np.sin(a)) * r], 2).reshape(-1, 2); far = np.repeat(R, len(a)); cen = P.mean(0); C = np.full((n, 2), np.nan); cost = np.zeros(n); g = 3.0
    inside = lambda X, c, w, h: (np.abs(X[..., 0] - c[..., 0]) < w) & (np.abs(X[..., 1] - c[..., 1]) < h)
    side = lambda p, q, x: (q[..., 0] - p[..., 0]) * (x[..., 1] - p[..., 1]) - (q[..., 1] - p[..., 1]) * (x[..., 0] - p[..., 0])
    u = np.array([.15, .3, .45, .6, .75, .9])[:, None, None]
    for sweep in range(sweeps):
        moved = 0
        for i in np.argsort(-np.linalg.norm(P - cen, axis=1) if sweep == 0 else -cost, kind='stable'):
            if sweep and cost[i] < 14: continue                  # помех нет — не трогать
            c = P[i] + off; w = hw[i] + g; h = r + g; ok = (c[:, 0] - w > 2) & (c[:, 1] - h > 2) & (c[:, 0] + w < W - 2) & (c[:, 1] + h < H - 2)
            if not ok.any(): continue
            c = c[ok]; x0, y0, x1, y1 = (c[:, 0] - w).astype(int), (c[:, 1] - h).astype(int), (c[:, 0] + w).astype(int), (c[:, 1] + h).astype(int); d = c - P[i]; o = P[i] - cen
            s = (occ[y1, x1] - occ[y0, x1] - occ[y1, x0] + occ[y0, x0]) / ((x1 - x0) * (y1 - y0)) * 7 + far[ok] * .28 - (d @ o) / (np.linalg.norm(d, axis=1) * (np.linalg.norm(o) + 1)) * 1.2
            e = np.arange(n) != i; s = s + 30 * inside(P[e][None], c[:, None], w, h).sum(1); e &= ~np.isnan(C[:, 0])
            if e.any():
                Q, D, z = P[e][None], C[e][None], hw[e][None] + g; c_ = c[:, None]; p_ = P[i][None, None]
                s = s + 60 * inside(c_, D, w + z - g, 2 * r + g).sum(1) + 14 * ((side(p_, c_, Q) * side(p_, c_, D) < 0) & (side(Q, D, p_) * side(Q, D, c_) < 0)).sum(1)
                s = s + 20 * inside(p_ + (c_ - p_) * u[..., None], D, z, h).any(0).sum(1) + 20 * inside(Q + (D - Q) * u[..., None], c_, w, h).any(0).sum(1)
            k = int(s.argmin()); moved += not np.allclose(C[i], c[k]); C[i], cost[i] = c[k], s[k]
        if not moved: break
    return C
def contour(im, e, k=.6):
    """обвести границы деталей тонкой тёмной линией — мелочь на белом фоне читается, как на чертеже"""
    a = (e * k)[..., None]; return Image.fromarray(np.clip(np.asarray(im).astype(np.float32) * (1 - a) + np.array([24, 28, 34], np.float32) * a, 0, 255).astype(np.uint8))
def draw(J, ids, src, out, by='pos', lines=None):
    """нарисовать выноски → (их число, [подписи деталей, которых в кадре не видно])"""
    im = Image.open(src).convert('RGB'); im = im if lines is None else contour(im, lines); W, H = im.size; best = {}
    for k, x in enumerate(J['items']):
        t = str(x[by]) if by in ('uid', 'name', 'fig') else x['pos'] or '–'; g = (x['fig'], t)
        if x['area'] >= 3 and t != '–' and (g not in best or x['area'] > J['items'][best[g]]['area']): best[g] = k
    ss = 2; f = font(int(max(15, W / 80)) * ss); C = im.resize((W * ss, H * ss), Image.LANCZOS); dr = ImageDraw.Draw(C); L = [(t, J['items'][k]) for (_, t), k in best.items()]
    if L:
        r = f.size * .74 / ss * .95; bb = [f.getbbox(t) for t, _ in L]; hw = np.array([max(r, (b[2] - b[0]) / ss / 2 + r * .45) for b in bb]); P = np.array([x['xy'] for _, x in L], float); X = place(P, hw, r, np.pad((ids > 0).astype(np.float64), ((1, 0), (1, 0))).cumsum(0).cumsum(1), W, H); ink = (28, 32, 38); q = 2.6 * ss
        for (x0, y0), (cx, cy) in zip(P * ss, X * ss):
            if cx != cx: continue
            dr.line([(x0, y0), (cx, cy)], fill=(255, 255, 255), width=int(ss * 3.2)); dr.line([(x0, y0), (cx, cy)], fill=ink, width=int(ss * 1.3)); dr.ellipse((x0 - q - 2, y0 - q - 2, x0 + q + 2, y0 + q + 2), fill=(255, 255, 255)); dr.ellipse((x0 - q, y0 - q, x0 + q, y0 + q), fill=ink)
        for (t, x), (cx, cy), w in zip(L, X, hw):
            if cx != cx: continue
            x['label'] = [round(cx), round(cy)]; dr.rounded_rectangle([(cx - w) * ss, (cy - r) * ss, (cx + w) * ss, (cy + r) * ss], radius=r * ss, fill=(255, 255, 255), outline=ink, width=int(1.3 * ss)); dr.text((cx * ss, cy * ss), t, fill=(20, 22, 26), font=f, anchor='mm')
    key = lambda t: (int(re.sub(r'\D', '', t) or 0), t); tag = lambda x: str(x[by]) if by in ('uid', 'name', 'fig') else x['pos'] or '–'
    C.resize((W, H), Image.LANCZOS).save(out); return len(L), sorted({tag(x) for x in J['items']} - {t for t, _ in L} - {'–'}, key=key)
if __name__ == '__main__':
    for q in (sys.stdout, sys.stderr):
        if hasattr(q, 'reconfigure'): q.reconfigure(encoding='utf-8', errors='replace')      # вывод в файл на Windows
    a = sys.argv[1:]; opt = lambda k, d=None: a[a.index(k) + 1] if k in a else d; J = json.load(open(a[0], encoding='utf-8')); d = os.path.dirname(os.path.abspath(a[0])); t = os.path.join(d, os.path.splitext(J['image'])[0]); ids, line = load_ids(t, J['W']); measure(J, ids); by = opt('--by') or J.get('by') or 'pos'; J['by'] = by
    if '--no-draw' not in a: o = opt('--o') or t + '_lab.png'; n, no = draw(J, ids, os.path.join(d, J['image']), o, by, None if '--no-lines' in a else line); print(f'выноски: {n} шт. → {o}' + (f'; не видны: {", ".join(no)}' if no else ''))
    json.dump(J, open(a[0], 'w', encoding='utf-8'), ensure_ascii=False)
