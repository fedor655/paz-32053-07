"""looks.py — материалы и студия для Blender 4.0 (импортируется из build_blend.py).
 Materials(table)            table — core.MATS из mats.json; .get('zinc') → bpy-материал (создаётся по первому обращению); рецепты — в RECIPES, неизвестный ключ получает рецепт по числам
 Materials.mode(eevee)      стекло под движок; Materials.tune(...)         настройка под ракурс: мелкость фактуры (пиксель на метр), фаска кромок
 xray()                      материал отдельного прохода «призраков» (накладывает build_blend.Stage.ghost)
 Studio()                    фон, пол, софтбоксы; .fit(center,R,floor,az,style,…) — подогнать под кадр (всё масштабируется с размером объекта)
Координаты фактур — объектные (метры), UV не нужны; у каждого экземпляра свой сдвиг и лёгкий разброс блеска/тона."""
import bpy, math
from mathutils import Vector, Matrix
lin1 = lambda c: c / 12.92 if c <= .04045 else ((c + .055) / 1.055) ** 2.4
def lin(rgb): return tuple(lin1(c / 255) for c in rgb[:3])
def mixc(a, b, k): return tuple(x + (y - x) * k for x, y in zip(a, b))
# ───────────── узлы ─────────────
class NT:
    """тонкая обёртка над деревом узлов: t('ShaderNodeTexNoise',{'noise_dimensions':'3D'},Scale=100,Vector=сокет)"""
    def __init__(s, tree): s.t = tree
    def __call__(s, kind, props=None, **ins):
        n = s.t.nodes.new(kind)
        for k, v in (props or {}).items(): setattr(n, k, v)
        for k, v in ins.items(): s.set(n, k.replace('_', ' '), v)
        return n
    def set(s, n, k, v):
        i = n.inputs[k] if not (isinstance(k, str) and k.isdigit()) else n.inputs[int(k)]
        if i.type == 'VECTOR' and isinstance(v, (tuple, list)): v = v[:3]
        if isinstance(v, bpy.types.NodeSocket): s.t.links.new(v, i)
        elif i.type == 'RGBA' and len(v) == 3: i.default_value = (*v, 1)
        else: i.default_value = v
    def m(s, op, a, b=None, c=None, clamp=False):
        n = s.t.nodes.new('ShaderNodeMath'); n.operation = op; n.use_clamp = clamp
        for i, v in enumerate((a, b, c)):
            if v is None: continue
            if isinstance(v, bpy.types.NodeSocket): s.t.links.new(v, n.inputs[i])
            else: n.inputs[i].default_value = v
        return n.outputs[0]
    def ramp(s, x, a, b, c=0.0, d=1.0):
        """x: a..b → c..d с зажимом (гладко)"""
        n = s.t.nodes.new('ShaderNodeMapRange'); n.interpolation_type = 'SMOOTHSTEP'; s.t.links.new(x, n.inputs[0])
        for i, v in enumerate((a, b, c, d)): n.inputs[i + 1].default_value = v
        return n.outputs[0]
    def mix(s, f, a, b, mode='MIX'):
        """смешать цвета"""
        n = s.t.nodes.new('ShaderNodeMix'); n.data_type = 'RGBA'; n.blend_type = mode; n.clamp_factor = True
        for i, v in ((0, f), (6, a), (7, b)):
            if isinstance(v, bpy.types.NodeSocket): s.t.links.new(v, n.inputs[i])
            else: n.inputs[i].default_value = v if i == 0 else (*v[:3], 1)
        return n.outputs[2]
    def group(s, tree): n = s.t.nodes.new('ShaderNodeGroup'); n.node_tree = tree; return n
def arrange(tree):
    """разложить узлы по столбцам от выхода — чтобы материал можно было читать в редакторе"""
    out = [n for n in tree.nodes if n.type in ('OUTPUT_MATERIAL', 'OUTPUT_WORLD', 'OUTPUT_LIGHT', 'GROUP_OUTPUT')]; dep = {n.name: 0 for n in out}; q = list(out)
    while q:
        n = q.pop()
        for i in n.inputs:
            for l in i.links:
                if dep.get(l.from_node.name, -1) < dep[n.name] + 1: dep[l.from_node.name] = dep[n.name] + 1; q.append(l.from_node)
    row = {}
    for n in tree.nodes: d = dep.get(n.name, 9); n.location = (-230 * d, -190 * row.get(d, 0)); row[d] = row.get(d, 0) + 1
def _tree(name, outs, ins=()):
    t = bpy.data.node_groups.new(name, 'ShaderNodeTree')
    for k, ty in ins: t.interface.new_socket(k, in_out='INPUT', socket_type=ty)
    for k, ty in outs: t.interface.new_socket(k, in_out='OUTPUT', socket_type=ty)
    return t, NT(t), t.nodes.new('NodeGroupInput') if ins else None, t.nodes.new('NodeGroupOutput')
# ───────────── рецепты материалов ─────────────
# вид: metal — металл; cast — литьё/поковка (зерно мм, глубина мм); paint — краска (лак, шагрень, зерно литья под краской); plastic; rubber; glass; lens; fabric; matte — бумага, войлок, поролон…; wood; mirror; cut — свежий рез
RECIPES = {
 'steel': ('metal', dict(var=.08, ro=.32)), 'steel_dark': ('metal', dict(var=.08, gain=1.5, grey=.4)), 'steel_bright': ('metal', dict(var=.05)), 'zinc': ('metal', dict(var=.08, irid=1.0, grey=-.5, ro=.28)), 'zinc_white': ('metal', dict(var=.08, irid=.22, ro=.28)), 'phosphate': ('cast', dict(grain=.25, depth=.004, var=.08, spot=.05, gain=1.2)),
 'chrome': ('mirror', dict(ro=.07)), 'spring': ('metal', dict(var=.08, gain=1.7, grey=.6)), 'cast_iron': ('cast', dict(grain=.7, depth=.075, var=.10, spot=.03, gain=1.7, ro=.5, me=.95, big=.3)), 'forged': ('cast', dict(grain=1.8, depth=.08, var=.12, spot=.05, gain=1.7, ro=.46, me=1.0, big=.4)), 'alu': ('metal', dict(var=.08)), 'alu_cast': ('cast', dict(grain=.7, depth=.045, var=.08, spot=.03, big=.35)),
 'copper': ('metal', dict(var=.08)), 'brass': ('metal', dict(var=.07)), 'bronze': ('metal', dict(var=.08)), 'babbitt': ('metal', dict(var=.06)), 'solder': ('cast', dict(grain=1.4, depth=.03, var=.06)), 'copper_wire': ('metal', dict(var=.06)), 'silver': ('metal', dict(var=.04)),
 'paint_body': ('paint', dict(coat=1.0, peel=.5)), 'paint_accent': ('paint', dict(coat=1.0, peel=.5)), 'paint_grey': ('paint', dict(coat=.45, peel=.7)), 'paint_black': ('paint', dict(coat=.5, peel=.7, gain=1.5)), 'paint_engine': ('paint', dict(coat=.35, peel=.5, grain=1.2, depth=.075)), 'paint_green': ('paint', dict(coat=.35, peel=.5, grain=1.2, depth=.06)),
 'paint_frame': ('paint', dict(coat=.35, peel=1.0, gain=1.3)), 'paint_wheel': ('paint', dict(coat=.45, peel=.8)), 'paint_red': ('paint', dict(coat=.8, peel=.6)), 'paint_yellow': ('paint', dict(coat=.7, peel=.6)), 'primer': ('paint', dict(coat=0, peel=.8)), 'panel_int': ('plastic', dict(grain=.8, depth=.02)), 'panel_hdf': ('plastic', dict(grain=.8, depth=.02)),
 'rubber': ('rubber', dict(grain=.7, depth=.018, gain=2.1, ro=.62)), 'tyre': ('rubber', dict(grain=1.0, depth=.03, dust=.12, gain=2.1, ro=.7)), 'rubber_grey': ('rubber', dict(grain=.7, depth=.018)), 'hose': ('rubber', dict(grain=.5, depth=.012, gain=1.8, ro=.55)), 'carbon': ('matte', dict(grain=.3, depth=.01, gain=1.3)),
 'plastic_black': ('plastic', dict(grain=.55, depth=.010, gain=1.6)), **{'plastic_' + k: ('plastic', dict(grain=.55, depth=.006, coat=.15)) for k in ('grey', 'white', 'red', 'blue', 'orange', 'green', 'yellow')}, 'nylon': ('plastic', dict(grain=.4, depth=.004, coat=.2)), **{'wire_' + k: ('plastic', dict(coat=.25)) for k in ('red', 'blue', 'yellow', 'green', 'white', 'brown')}, 'wire_black': ('plastic', dict(coat=.25, gain=1.5)),
 'dial': ('plastic', dict(grain=.4, depth=.004, gain=1.3)), 'vinyl': ('plastic', dict(grain=1.7, depth=.17, cell=1, gain=1.2)), 'glass': ('glass', dict(tint=.10)), 'glass_tint': ('glass', dict(tint=.50)), 'electrolyte': ('glass', dict(tint=.05, ior=1.36)),
 'lens_clear': ('lens', dict(tint=.02)), 'lens_red': ('lens', dict(tint=1.0)), 'lens_orange': ('lens', dict(tint=1.0)), 'lens_green': ('lens', dict(tint=1.0)), 'lens_blue': ('lens', dict(tint=1.0)), 'mirror': ('mirror', {}), 'reflector': ('mirror', {}),
 'fabric': ('fabric', dict(pitch=1.7, depth=.32)), 'fabric2': ('fabric', dict(pitch=1.7, depth=.32)), 'carpet': ('matte', dict(grain=1.3, depth=.55, sheen=.5, var=.30)), 'felt': ('matte', dict(grain=.7, depth=.25, sheen=.4, var=.14)), 'foam': ('matte', dict(grain=.9, depth=.30, cell=1, sheen=.2, var=.10)), 'insulation': ('matte', dict(grain=2.0, depth=.8, sheen=.3, var=.18)),
 'linoleum': ('matte', dict(grain=1.4, depth=.03, var=.25, spec=.45)), 'plywood': ('wood', dict(cont=.30)), 'hardboard': ('matte', dict(grain=.6, depth=.03, var=.12)), 'trim': ('plastic', dict(grain=1.1, depth=.03)), 'gasket': ('matte', dict(grain=.4, depth=.015, var=.06)), 'paronite': ('matte', dict(grain=.4, depth=.015, var=.07)), 'cork': ('matte', dict(grain=1.8, depth=.12, var=.38, cell=1)),
 'paper': ('matte', dict(grain=.4, depth=.01, var=.05)), 'friction': ('matte', dict(grain=.9, depth=.04, var=.42)), 'ceramic': ('plastic', dict(coat=.8)), 'lubricant': ('plastic', dict(coat=.6)), 'label': ('plastic', {}), 'label_red': ('plastic', {}), 'dial_mark': ('plastic', {}), 'dial_needle': ('plastic', {}), 'pvc_tape': ('plastic', dict(grain=.8, depth=.01, gain=1.4)),
 'cut_steel': ('cut', {}), 'cut_iron': ('cut', dict(spec_=1)), 'cut_alu': ('cut', {}), 'cut_brass': ('cut', {}), 'cut_red': ('cut', dict(paint=1)), 'cut_white': ('cut', dict(paint=1)), 'cut_rubber': ('cut', dict(paint=1))}
EXTRA = {'cut_steel': (182, 185, 189, .5, .42, 1, 7.85), 'cut_iron': (126, 127, 128, .4, .52, 1, 7.2), 'cut_alu': (212, 215, 218, .5, .40, 1, 2.7), 'cut_brass': (214, 180, 96, .5, .38, 1, 8.5), 'cut_red': (186, 24, 18, 0, .62, 1, 7.85), 'cut_white': (232, 232, 228, 0, .62, 1, 7.85), 'cut_rubber': (70, 71, 74, 0, .8, 1, 1.2)}   # торцы среза: полуматовый металл — виден с любой стороны, а не только в бликах
def kind(key): return RECIPES.get(key, ('',))[0]
class Materials:
    def __init__(s, table):
        s.tab = {**EXTRA, **{k: tuple(v) for k, v in table.items()}}; s.mats = {}; g = bpy.data.node_groups; s._groups() if 'ПАЗ Кромка' not in g else None; s.g = {k: g['ПАЗ ' + k] for k in ('Кромка', 'Мелкость', 'Координаты')}
        for m in bpy.data.materials:
            if m.get('bus_key'): s.mats[m['bus_key']] = m
    def _groups(s):
        # Кромка: нормаль, при ненулевой фаске — скруглённая (узел Bevel, только Cycles)
        t, N, _, o = _tree('ПАЗ Кромка', [('Normal', 'NodeSocketVector')]); b = N('ShaderNodeBevel', dict(samples=6)); b.name = 'bevel'; g = N('ShaderNodeNewGeometry'); g.name = 'geom'; t.links.new(g.outputs['Normal'], o.inputs[0]); arrange(t)
        # Мелкость: 1 — деталь фактуры размером Size (мм) видна, 0 — мельче пикселя (чтобы издали фактура не шумела); Pixel — размер пикселя в этой точке, м
        t, N, i, o = _tree('ПАЗ Мелкость', [('Fac', 'NodeSocketFloat'), ('Pixel', 'NodeSocketFloat')], [('Size', 'NodeSocketFloat')]); k = N('ShaderNodeValue'); k.name = 'k'; b = N('ShaderNodeValue'); b.name = 'b'; k.outputs[0].default_value = 4e-4; b.outputs[0].default_value = 0; c = N('ShaderNodeCameraData')
        px = N.m('MULTIPLY_ADD', c.outputs['View Distance'], k.outputs[0], b.outputs[0]); t.links.new(N.ramp(N.m('DIVIDE', N.m('MULTIPLY', i.outputs[0], .001), N.m('MAXIMUM', px, 1e-9)), .6, 3.5), o.inputs[0]); t.links.new(px, o.inputs[1]); arrange(t)
        # Координаты: объектные + случайный сдвиг экземпляра
        t, N, _, o = _tree('ПАЗ Координаты', [('Vector', 'NodeSocketVector'), ('Random', 'NodeSocketFloat')]); c = N('ShaderNodeTexCoord'); r = N('ShaderNodeObjectInfo'); v = N('ShaderNodeVectorMath', dict(operation='MULTIPLY_ADD')); t.links.new(r.outputs['Random'], v.inputs[0]); v.inputs[1].default_value = (3.7, 5.3, 7.1); t.links.new(c.outputs['Object'], v.inputs[2])
        t.links.new(v.outputs[0], o.inputs[0]); t.links.new(r.outputs['Random'], o.inputs[1]); arrange(t)
    def tune(s, k=4e-4, b=0.0, bevel=0.0):
        """k,b — размер пикселя в метрах = расстояние·k+b; bevel — радиус видимого скругления кромок, мм (0 — выключено)"""
        t = s.g['Мелкость']; t.nodes['k'].outputs[0].default_value = k; t.nodes['b'].outputs[0].default_value = b; t = s.g['Кромка']; o = next(n for n in t.nodes if n.type == 'GROUP_OUTPUT')
        t.nodes['bevel'].inputs['Radius'].default_value = bevel * .001; src = t.nodes['bevel'] if bevel > 0 else t.nodes['geom']
        if not o.inputs[0].is_linked or o.inputs[0].links[0].from_node.name != src.name: t.links.new(src.outputs['Normal'], o.inputs[0])
    def mode(s, eevee):
        """стекло и линзы: в Cycles — настоящее преломление, в EEVEE (он не видит фон сквозь преломление) — полупрозрачность"""
        for m in s.mats.values():
            if m.get('bus_kind') in ('glass', 'lens'):
                q = next(n for n in m.node_tree.nodes if n.type == 'BSDF_PRINCIPLED'); q.inputs['Transmission Weight'].default_value = 0.0 if eevee else 1.0; q.inputs['Alpha'].default_value = m['bus_alpha'] if eevee else 1.0; m.blend_method = 'BLEND' if eevee else 'HASHED'; m.show_transparent_back = not eevee
    def get(s, key):
        if key not in s.mats: s.mats[key] = s._make(key)
        return s.mats[key]
    def _make(s, key):
        R = s.tab.get(key) or (150, 150, 150, 0, .6, 1, 1); rgb = lin(R); me, ro, al = R[3], R[4], R[5]; kind, p = RECIPES.get(key) or (('metal', dict(var=.08)) if me > .5 else ('glass', dict(tint=.2)) if al < .6 else ('lens', dict(tint=1.0)) if al < .95 else ('matte', dict(grain=.8, depth=.03)) if ro > .7 else ('plastic', {})); me, ro = p.get('me', me), p.get('ro', ro) if kind != 'mirror' else ro; g = sum(rgb) / 3; rgb = tuple(min(.97, (c + (g - c) * p.get('grey', 0)) * p.get('gain', 1.0)) for c in rgb)
        m = bpy.data.materials.new(key); m['bus_key'] = key; m['bus_kind'] = kind; m['bus_alpha'] = al; m.use_nodes = True; t = m.node_tree; t.nodes.clear(); N = NT(t); out = N('ShaderNodeOutputMaterial'); m.diffuse_color = (*rgb, al); m.metallic = me; m.roughness = ro
        co = N.group(s.g['Координаты']); vec, rnd = co.outputs['Vector'], co.outputs['Random']; edge = N.group(s.g['Кромка']).outputs[0]; q = N('ShaderNodeBsdfPrincipled', Metallic=me, Roughness=ro); noise = lambda size, det=3, rough=.55, v=None: N('ShaderNodeTexNoise', Vector=v or vec, Scale=1000 / size, Detail=det, Roughness=rough).outputs['Fac']   # size — мм
        def fine(size, k=0): g = N.group(s.g['Мелкость']); g.inputs[0].default_value = size; return g.outputs[k]
        def bump(h, dist, size, normal, st=1.0): b = N('ShaderNodeBump', Height=h, Distance=dist * .001, Normal=normal); N.set(b, 'Strength', N.m('MULTIPLY', fine(size), st)); return b.outputs[0]
        def cell(size): return N('ShaderNodeTexVoronoi', dict(feature='SMOOTH_F1'), Vector=vec, Scale=1000 / size, Smoothness=.6).outputs['Distance']
        rough = lambda var, size=9.0: N.m('ADD', ro - var * .75, N.m('MULTIPLY_ADD', noise(size, 4), var, N.m('MULTIPLY', rnd, var * .5)), clamp=True)
        tone = lambda c, k, size=14.0: N.mix(N.ramp(noise(size, 4), .3, .7), mixc(c, (0, 0, 0), k * .5), mixc(c, (1, 1, 1), k * .25)) if k else c
        nrm = edge; shader = q.outputs[0]
        if kind == 'metal':
            c = tone(rgb, .05, 30)
            if p.get('irid'):    # радужная хроматная плёнка: тон плывёт по поверхности и с углом зрения
                k = p['irid']; x = N.m('ADD', N.m('MULTIPLY', noise(11, 2), 1.5), N.m('MULTIPLY_ADD', N('ShaderNodeLayerWeight', Blend=.4).outputs['Facing'], .55, N.m('MULTIPLY', rnd, .5))); r = N('ShaderNodeValToRGB', Fac=N.m('FRACT', x)); el = r.color_ramp.elements; L = [(0, (1.10, 1.02, .80)), (.25, (.98, 1.06, .92)), (.5, (1.08, 1.0, .98)), (.75, (1.13, .93, .96)), (1, (1.10, 1.02, .80))]
                el[0].position, el[1].position = 0, 1
                for pos, col in L[1:-1]: el.new(pos)
                for e, (pos, col) in zip(sorted(el, key=lambda e: e.position), L): e.position = pos; e.color = (*mixc((1, 1, 1), col, k), 1)
                c = N.mix(1.0, c, r.outputs[0], 'MULTIPLY')
            N.set(q, 'Base Color', c); N.set(q, 'Roughness', rough(p.get('var', .06))); nrm = bump(noise(.35, 2, v=vec), .0016, .35, edge)
        elif kind == 'cast':
            g = p['grain']; h = N.m('MULTIPLY_ADD', noise(g, 3, .62), 1.0, N.m('MULTIPLY', noise(g * 6, 2), p.get('big', .9))); N.set(q, 'Base Color', tone(rgb, p.get('spot', .12), g * 3.5)); N.set(q, 'Roughness', rough(p['var'], g * 2)); nrm = bump(h, p['depth'] * 2.2, g, edge)
        elif kind == 'cut':
            # соседние детали различаются: у каждой свой тон и своё направление рисок, кромка торца обведена тонкой линией постоянной ширины в пикселях
            sg = N.m('SIGN', N.m('SUBTRACT', rnd, .5)); mv = N('ShaderNodeVectorMath', dict(operation='MULTIPLY')); N.set(mv, '0', vec); N.set(mv, '1', N('ShaderNodeCombineXYZ', X=sg, Y=1.0, Z=1.0).outputs[0]); lum = N.m('MULTIPLY_ADD', N.m('FRACT', N.m('MULTIPLY', rnd, 7.13)), .16 if p.get('paint') else .36, .90 if p.get('paint') else .74); sc = N('ShaderNodeVectorMath', dict(operation='SCALE')); N.set(sc, '0', rgb if p.get('paint') else tone(rgb, .10, 1.2 if p.get('spec_') else 8)); t.links.new(lum, sc.inputs['Scale'])
            ao = N('ShaderNodeAmbientOcclusion', dict(inside=True, only_local=True, samples=6)); t.links.new(N.m('MULTIPLY', fine(1.0, 1), 3.4), ao.inputs['Distance']); N.set(q, 'Base Color', N.mix(N.ramp(ao.outputs['AO'], .52, .90), mixc((0, 0, 0), rgb, .10), sc.outputs[0]))
            if not p.get('paint'): w = N('ShaderNodeTexWave', dict(bands_direction='DIAGONAL'), Vector=mv.outputs[0], Scale=1000 / 2.4, Distortion=.6, Detail=2.0, Detail_Scale=.3).outputs['Fac']; N.set(q, 'Roughness', rough(.08, 3)); nrm = bump(w, .010, .5, edge)
        elif kind == 'paint':
            N.set(q, 'Base Color', tone(rgb, .03, 60) if p['coat'] < .75 else rgb); q.inputs['Coat Weight'].default_value = p['coat']; q.inputs['Coat Roughness'].default_value = .035 if p['coat'] > .75 else .11; q.inputs['Roughness'].default_value = ro; q.inputs['Specular IOR Level'].default_value = .5 * (1 - .9 * p['coat']); q.inputs['Coat IOR'].default_value = 1.42; g = p.get('grain')      # под лаком краска сама почти не бликует — иначе цвет белесый
            if g: nrm = bump(N.m('MULTIPLY_ADD', noise(g, 3, .6), 1.0, N.m('MULTIPLY', noise(g * 6, 2), .9)), p['depth'] * 2.0, g, edge)
            pn = bump(noise(2.6, 1), .0042 * p.get('peel', .5), 2.6, nrm)   # шагрень лака
            N.set(q, 'Coat Normal', pn); nrm = pn if not g else nrm
        elif kind == 'plastic':
            N.set(q, 'Base Color', tone(rgb, .015, 40)); N.set(q, 'Roughness', rough(.02)); q.inputs['Coat Weight'].default_value = p.get('coat', 0); q.inputs['Coat Roughness'].default_value = .08; g = p.get('grain')
            if g: nrm = bump(cell(g) if p.get('cell') else noise(g, 2), p['depth'] * 1.6, g, edge)
        elif kind == 'rubber':
            du = p.get('dust', .08); c = N.mix(N.m('MULTIPLY', N.ramp(noise(26, 5, .62), .35, .75), du), rgb, mixc(rgb, (.16, .15, .135), .42)); N.set(q, 'Base Color', c); N.set(q, 'Roughness', rough(.06, 6)); q.inputs['Specular IOR Level'].default_value = .5; q.inputs['Sheen Weight'].default_value = .06; q.inputs['Sheen Roughness'].default_value = .4; nrm = bump(noise(p['grain'], 3, .6), p['depth'] * 2, p['grain'], edge)
        elif kind == 'matte':
            g = p['grain']; h = cell(g) if p.get('cell') else noise(g, 4, .65); N.set(q, 'Base Color', tone(rgb, p.get('var', .1), g * 2.2)); q.inputs['Specular IOR Level'].default_value = p.get('spec', .25); q.inputs['Sheen Weight'].default_value = p.get('sheen', 0); q.inputs['Sheen Roughness'].default_value = .5; nrm = bump(h, p['depth'] * 2, g, edge)
        elif kind == 'fabric':       # рогожка: сумма синусов по трём осям даёт переплетение на любой осевой плоскости
            pt = p['pitch']; k = 2 * math.pi * 1000 / pt; sp = N('ShaderNodeSeparateXYZ', Vector=co.outputs['Vector']); no = N('ShaderNodeSeparateXYZ', Vector=N('ShaderNodeTexCoord').outputs['Normal']); sn = [N.m('MULTIPLY', N.m('ABSOLUTE', N.m('SINE', N.m('MULTIPLY', sp.outputs[i], k))), N.ramp(N.m('ABSOLUTE', no.outputs[i]), .88, .60)) for i in range(3)]; h = N.m('ADD', N.m('ADD', sn[0], sn[1]), sn[2]);   # ось вдоль нормали гасится — нет муара на скруглениях
            h2 = N.m('ADD', h, N.m('MULTIPLY', noise(.25, 2), .6))
            f = fine(pt); c = N.mix(N.m('MULTIPLY', N.ramp(h, .4, 2.0), f), mixc(rgb, (0, 0, 0), .5), mixc(rgb, (1, 1, 1), .10)); c = N.mix(N.m('SUBTRACT', 1.0, f, clamp=True), c, rgb); N.set(q, 'Base Color', c); q.inputs['Specular IOR Level'].default_value = .15; q.inputs['Sheen Weight'].default_value = .35; q.inputs['Sheen Roughness'].default_value = .35; q.inputs['Sheen Tint'].default_value = (*mixc(rgb, (1, 1, 1), .5), 1); nrm = bump(h2, p['depth'], pt, edge)
        elif kind == 'wood':
            mp = N('ShaderNodeMapping', Vector=vec, Scale=(.09, 1.0, 1.0)); a = noise(5.5, 6, .62, mp.outputs[0]); b_ = noise(38, 3, .5, mp.outputs[0]); r = N.ramp(N.m('MULTIPLY_ADD', a, .6, N.m('MULTIPLY', b_, .4)), .36, .64); k = p['cont']; N.set(q, 'Base Color', N.mix(r, mixc(rgb, (.10, .04, .012), k * 1.3), mixc(rgb, (.95, .74, .45), k * .8))); nrm = bump(a, .05, 1.2, edge); q.inputs['Specular IOR Level'].default_value = .35
        elif kind == 'mirror': N.set(q, 'Base Color', rgb); q.inputs['Roughness'].default_value = min(ro, p.get('ro', .03))
        elif kind in ('glass', 'lens'):
            k = p['tint']; c = mixc((1, 1, 1), rgb, k) if kind == 'glass' or k < .5 else tuple(max(x, .004) for x in rgb); q.inputs['Roughness'].default_value = .0 if kind == 'glass' else max(.04, min(ro, .06)); q.inputs['IOR'].default_value = p.get('ior', 1.5); q.inputs['Transmission Weight'].default_value = 1.0; N.set(q, 'Base Color', c); m.blend_method = 'HASHED'; m.shadow_method = 'HASHED'; m.use_screen_refraction = True
            lp = N('ShaderNodeLightPath'); tr = N('ShaderNodeBsdfTransparent', Color=mixc((1, 1, 1), c, .9)); a = N('ShaderNodeMixShader'); t.links.new(N.m('MAXIMUM', lp.outputs['Is Shadow Ray'], lp.outputs['Is Diffuse Ray']), a.inputs[0]); t.links.new(q.outputs[0], a.inputs[1]); t.links.new(tr.outputs[0], a.inputs[2]); shader = a.outputs[0]   # свет проходит сквозь стекло без каустики
        if not (kind in ('glass',)): N.set(q, 'Normal', nrm)
        t.links.new(shader, out.inputs['Surface']); arrange(t); return m
def xray():
    """материал прохода «призраков»: каналы R, G, B — непрозрачность ближайшей поверхности на луче, 2–3-й и 4–8-й (к контуру растёт); объекты с pass_index 0 — обычные детали: закрывают то, что за ними, и дают альфу 1"""
    m = bpy.data.materials.get('Призрак') or bpy.data.materials.new('Призрак'); m.use_nodes = True; t = m.node_tree
    if 'xray' in t.nodes: return m
    t.nodes.clear(); N = NT(t); out = N('ShaderNodeOutputMaterial'); d = N('ShaderNodeLightPath').outputs['Transparent Depth']; front = N.m('SUBTRACT', 1.0, N('ShaderNodeNewGeometry').outputs['Backfacing']); f = N('ShaderNodeLayerWeight', Blend=.5).outputs['Facing']; al = N.m('MULTIPLY_ADD', N.m('POWER', f, 2.6), .86, .10)
    rng = lambda a, b: N.m('MULTIPLY', N.m('GREATER_THAN', d, a), N.m('LESS_THAN', d, b)); c = N('ShaderNodeCombineColor', Red=N.m('MULTIPLY', al, rng(-1, .5)), Green=N.m('MULTIPLY', N.m('MULTIPLY', al, front), rng(.5, 2.5)), Blue=N.m('MULTIPLY', N.m('MULTIPLY', al, front), rng(2.5, 7.5)))
    e = N('ShaderNodeEmission', Color=c.outputs[0]); e.name = 'xray'; a = N('ShaderNodeAddShader'); t.links.new(e.outputs[0], a.inputs[0]); t.links.new(N('ShaderNodeBsdfTransparent').outputs[0], a.inputs[1]); x = N('ShaderNodeMixShader'); t.links.new(N.m('GREATER_THAN', d, 7.5), x.inputs[0]); t.links.new(a.outputs[0], x.inputs[1]); t.links.new(N('ShaderNodeHoldout').outputs[0], x.inputs[2]); y = N('ShaderNodeMixShader'); t.links.new(N.m('GREATER_THAN', N('ShaderNodeObjectInfo').outputs['Object Index'], .5), y.inputs[0]); t.links.new(N('ShaderNodeEmission', Strength=0.0).outputs[0], y.inputs[1]); t.links.new(x.outputs[0], y.inputs[2]); t.links.new(y.outputs[0], out.inputs[0]); arrange(t); return m
# ───────────── студия ─────────────
STYLES = {   # фон в кадре: bot — в середине, top — по краям (sRGB), back — яркость; пол: floor — у предмета, far — вдали; env — общий уровень окружения, refl — яркость картины, видимой в отражениях, gloss — отражение пола, exp — экспозиция, ghost — цвет «призраков»
 'soft': dict(top=(120, 124, 130), bot=(226, 227, 228), back=1.15, floor=(226, 226, 226), far=(150, 152, 155), env=.62, refl=1.2, gloss=.42, exp=.35),
 'light': dict(top=(196, 199, 204), bot=(250, 250, 250), back=1.8, floor=(236, 236, 235), far=(206, 208, 211), env=.70, refl=1.2, gloss=.40, exp=.35),
 'white': dict(top=(255, 255, 255), bot=(255, 255, 255), back=3.0, floor=(225, 225, 225), env=.8, refl=.4, gloss=.5, exp=.3, catcher=True),
 'dark': dict(top=(12, 13, 16), bot=(74, 78, 85), back=1.2, floor=(112, 115, 121), far=(30, 31, 34), env=.42, refl=1.6, gloss=.30, exp=.3, ghost=(150, 186, 226)),
 'blue': dict(top=(30, 48, 72), bot=(150, 178, 204), back=1.5, floor=(150, 170, 190), far=(58, 78, 104), env=.55, refl=1.3, gloss=.35, exp=.3, ghost=(222, 236, 250)),
 'none': dict(top=(240, 240, 240), bot=(240, 240, 240), back=1.6, floor=None, env=.80, refl=1.0, exp=.3, alpha=True)}
class Studio:
    """студийное окружение: фон (градиент в кадре), пол с растворением в фон, шесть софтбоксов. Коллекция «Студия»"""
    LIGHTS = dict(key=(-54, 48, 4.4, 2.3, 2.3, 52.0), fill=(66, 22, 4.6, 3.0, 4.2, 4.6), rim=(156, 36, 4.4, 4.6, 1.2, 24.0), rim2=(-146, 26, 4.6, 1.0, 3.4, 12.0), top=(180, 84, 4.6, 5.0, 3.2, 8.0), head=(0, 0, 5.0, 3.6, 3.6, 20.0))   # азимут от камеры, высота°, дальность/R, ширина/R, высота/R, яркость; head — в проём среза (направление задаёт кадр), без среза выключен
    def __init__(s):
        s.col = bpy.data.collections.get('Студия') or bpy.data.collections.new('Студия')
        if s.col.name not in bpy.context.scene.collection.children: bpy.context.scene.collection.children.link(s.col)
        s.lights = {}
        for k in s.LIGHTS:
            n = 'Софтбокс ' + k; o = bpy.data.objects.get(n)
            if o is None:
                L = bpy.data.lights.new(n, 'AREA'); L.shape = 'RECTANGLE'; o = bpy.data.objects.new(n, L); s.col.objects.link(o); L.use_nodes = True; t = L.node_tree; t.nodes.clear(); N = NT(t); u = N('ShaderNodeNewGeometry').outputs['Parametric']; sp = N('ShaderNodeSeparateXYZ', Vector=u)
                ex = [N.m('MULTIPLY', N.ramp(sp.outputs[i], 0, .22), N.ramp(sp.outputs[i], 1.0, .78)) for i in (0, 1)]; e = N('ShaderNodeEmission', Strength=N.m('MULTIPLY_ADD', N.m('MULTIPLY', *ex), .85, .15)); out = N('ShaderNodeOutputLight'); t.links.new(e.outputs[0], out.inputs[0]); arrange(t)   # мягкий спад к краям софтбокса — плавные блики
                o.visible_camera = False
            s.lights[k] = o
        s.floor = bpy.data.objects.get('Пол')
        if s.floor is None:
            me = bpy.data.meshes.new('Пол'); me.from_pydata([(-1, -1, 0), (1, -1, 0), (1, 1, 0), (-1, 1, 0)], [], [(0, 1, 2, 3)]); s.floor = bpy.data.objects.new('Пол', me); s.col.objects.link(s.floor); m = bpy.data.materials.new('Пол студии'); m.use_nodes = True; t = m.node_tree; t.nodes.clear(); N = NT(t); out = N('ShaderNodeOutputMaterial')
            c = N('ShaderNodeTexCoord').outputs['Object']; r = N('ShaderNodeVectorMath', dict(operation='LENGTH')); t.links.new(c, r.inputs[0]); d = N.ramp(r.outputs['Value'], .055, .30); pool = N('ShaderNodeMix', dict(data_type='RGBA')); pool.name = 'pool'; t.links.new(N.ramp(r.outputs['Value'], .012, .13), pool.inputs[0]); q = N('ShaderNodeBsdfPrincipled', Roughness=.42); q.name = 'floor'; t.links.new(pool.outputs[2], q.inputs['Base Color']); q.inputs['Specular IOR Level'].default_value = .35; tr = N('ShaderNodeBsdfTransparent'); a = N('ShaderNodeMixShader'); t.links.new(d, a.inputs[0]); t.links.new(q.outputs[0], a.inputs[1]); t.links.new(tr.outputs[0], a.inputs[2]); t.links.new(a.outputs[0], out.inputs[0]); m.blend_method = 'BLEND'; arrange(t); me.materials.append(m)
        w = bpy.data.worlds.get('Студия') or bpy.data.worlds.new('Студия'); bpy.context.scene.world = w; s.world = w; w.use_nodes = True; t = w.node_tree
        if 'cam' not in t.nodes:
            t.nodes.clear(); N = NT(t); out = N('ShaderNodeOutputWorld'); tc = N('ShaderNodeTexCoord'); sp = N('ShaderNodeSeparateXYZ', Vector=tc.outputs['Window']); dx = N.m('MULTIPLY', N.m('SUBTRACT', sp.outputs[0], .5), .75); dy = N.m('SUBTRACT', sp.outputs[1], .34); r = N.m('SQRT', N.m('ADD', N.m('MULTIPLY', dx, dx), N.m('MULTIPLY', dy, dy))); gr = N('ShaderNodeMix', dict(data_type='RGBA')); gr.name = 'grad'; t.links.new(N.ramp(r, .05, .80), gr.inputs[0])
            cam = N('ShaderNodeBackground'); cam.name = 'cam'; t.links.new(gr.outputs[2], cam.inputs[0]); z = N('ShaderNodeSeparateXYZ', Vector=tc.outputs['Generated']).outputs[2]; e = N.ramp(z, -.35, .75, .22, 1.0); env = N('ShaderNodeBackground', Color=(.96, .98, 1.0)); env.name = 'env'; lp = N('ShaderNodeLightPath')
            # отражения видят «студию»: тёмный горизонт, светлый верх — у металла и краски появляется объём; сквозь стекло виден тот же фон, что и рядом
            g_ = N.m('ADD', N.ramp(z, -.15, .02, .42, .10), N.ramp(z, .02, .66, 0.0, 1.0)); gk = N.m('MULTIPLY', g_, 1.0); gk.node.name = 'glossk'; mx = N('ShaderNodeMix', dict(data_type='FLOAT')); t.links.new(lp.outputs['Is Glossy Ray'], mx.inputs[0]); t.links.new(e, mx.inputs[2]); t.links.new(gk, mx.inputs[3])
            en = N.m('MULTIPLY', mx.outputs[0], .4); en.node.name = 'envk'; t.links.new(en, env.inputs[1]); a = N('ShaderNodeMixShader'); t.links.new(N.m('MAXIMUM', lp.outputs['Is Camera Ray'], lp.outputs['Is Transmission Ray']), a.inputs[0]); t.links.new(env.outputs[0], a.inputs[1]); t.links.new(cam.outputs[0], a.inputs[2]); t.links.new(a.outputs[0], out.inputs[0]); arrange(t)
    def lamps(s, L):
        """дополнительные светильники внутри машины (салон, моторный отсек): [[x,y,z],[x,y,z,яркость],…] мм; яркость 1 — на расстоянии 1 м светло, как от главного софтбокса"""
        for o in [o for o in s.col.objects if o.name.startswith('Лампа')]: bpy.data.lights.remove(o.data)
        for i, p in enumerate(L or []): l = bpy.data.lights.new(f'Лампа {i+1}', 'POINT'); l.energy = 60 * (p[3] if len(p) > 3 else 1); l.shadow_soft_size = .09; l.color = (1, .97, .92); o = bpy.data.objects.new(l.name, l); o.location = [v * .001 for v in p[:3]]; o.visible_camera = o.visible_glossy = o.visible_transmission = False; s.col.objects.link(o)
    def fit(s, c, R, floor=None, az=0.0, style='soft', light=None, el=20.0, head=None):
        """c — центр кадра (м), R — радиус объекта (м), floor — высота пола (м) или None, az — азимут камеры°, light: {az,key,fill,rim,top,head,env} — поворот и множители яркости, head — направление (x,y,z) на свет, заполняющий проём среза"""
        P = STYLES[style]; light = light or {}; c = Vector(c); az = az + light.get('az', 0)
        for k, (da, e, dist, w, h, br) in s.LIGHTS.items():
            o = s.lights[k]; a = math.radians(az + da); e = math.radians(e); d = Vector((math.cos(e) * math.cos(a), math.cos(e) * math.sin(a), math.sin(e))) if k != 'head' or head is None else Vector(head).normalized(); p = c + d * dist * R; o.matrix_world = Matrix.Translation(p) @ d.to_track_quat('Z', 'Y').to_matrix().to_4x4()
            L = o.data; L.size = w * R; L.size_y = h * R; m = light.get('rim' if k.startswith('rim') else k, float(head is not None) if k == 'head' else 1.0) * ({'key': 1.0, 'fill': .8, 'top': .9, 'head': .7}.get(k, 1.7) if style == 'dark' else 1.0) * (.75 if head is not None and k == 'key' else 1.0); L.energy = br * m * math.pi * (w * R) * (h * R) / 4 * .46; o.hide_render = m <= 0; L.color = {'key': (1, .985, .96), 'fill': (.93, .965, 1)}.get(k, (1, 1, 1))
        fl = P['floor'] is not None and floor is not None; s.floor.hide_render = s.floor.hide_viewport = not fl
        if fl: s.floor.location = (c.x, c.y, floor); s.floor.scale = (R * 40, R * 40, 1); t = s.floor.data.materials[0].node_tree.nodes; q = t['pool']; q.inputs[6].default_value = (*lin(P['floor']), 1); q.inputs[7].default_value = (*lin(P.get('far', P['floor'])), 1); t['floor'].inputs['Specular IOR Level'].default_value = P.get('gloss', .35); s.floor.is_shadow_catcher = bool(P.get('catcher'))
        t = s.world.node_tree; g = t.nodes['grad']; g.inputs[6].default_value = (*lin(P['bot']), 1); g.inputs[7].default_value = (*lin(P['top']), 1); t.nodes['cam'].inputs[1].default_value = P.get('back', 1.0); t.nodes['envk'].inputs[1].default_value = P['env'] * light.get('env', 1.0); t.nodes['glossk'].inputs[1].default_value = P.get('refl', 1.0); return dict(alpha=bool(P.get('alpha') or P.get('catcher')), white=bool(P.get('catcher')), exp=P.get('exp', 0.0))
