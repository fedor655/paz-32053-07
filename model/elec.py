"""elec.py — электрооборудование и мелкая арматура салона.   from elec import *   (core и fast подключаются внутри; справка — docs/elec.md)
СОГЛАШЕНИЯ. Все функции возвращают Part. Миллиметры, градусы.
 • Тела вращения и датчики: ось +Z; у датчиков z=0 — торец бобышки, резьба вниз (−Z), вывод вверх.
 • Всё, что ставится на щиток/стену (выключатели, лампы, приборы, фонари, динамик, коробка): плоскость крепления z=0, лицо +Z, верх +Y, «потроха» в −Z.
 • Наконечник: ось отверстия Z в (0,0), низ z=0, провод уходит по +X.  Колодка: провода входят снизу (z=0), стыковка вверх (+Z), длинная сторона X, защёлка +Y.
 • p.info — именованные рамки 4×4 в осях детали: plug (плоскость выводов, +Z навстречу разъёму), mount/at (крепёж), bulb (лампа), plus/minus (полюса АКБ), cut (размер выреза)…; после p.tf(T) рамки остаются в исходных осях: мировая = T@p.info['plug'].
   seat(p,'mount',T) — матрица, ставящая рамку mount детали в T;  plugged(a,b,T) — матрица детали b, воткнутой в a.
 • Цвет — 'red'|'красный'|ключ MATS. Обозначения каталога («А12-21-3», «АМН 12-3») понимаются кириллицей.
ОГЛАВЛЕНИЕ
 надписи      label2 label3 label_fit icon2 ICONS relief scale2                      цвет/установка  clr WIRES seat plugged
 провода      wire power_cable harness Curve                                      наконечники     ring_term fork_term spade_term pin_term bat_term
 разъёмы      connector RELAY5                                                    реле, защита    relay flasher fuse_link fuse_box
 выключатели  rocker_switch push_button knob_switch toggle_switch ignition_switch micro_switch foot_switch stalk_switch mass_switch
 приборы      gauge speedometer tachometer cluster pilot_lamp                     лампы           bulb bulb_socket
 фонари       lamp_round lamp_rect lamp_marker lamp_plate lamp_dome round_headlight
 сигналы      horn_disc horn_trumpet speaker antenna                              датчики         sensor_temp sensor_press sensor_speed switch_plunger fuel_sender
 агрегаты     battery motor coil solenoid_valve box_lid flex_shaft power_socket"""
__all__='''clr WIRES seat plugged relief label2 label3 label_fit icon2 ICONS scale2 ring_term fork_term spade_term pin_term bat_term connector RELAY5 wire power_cable harness Curve
relay flasher fuse_link fuse_box rocker_switch push_button knob_switch toggle_switch ignition_switch micro_switch foot_switch stalk_switch mass_switch gauge speedometer tachometer cluster pilot_lamp
bulb bulb_socket lamp_round lamp_rect lamp_marker lamp_plate lamp_dome round_headlight horn_disc horn_trumpet speaker antenna sensor_temp sensor_press sensor_speed switch_plunger fuel_sender
battery motor coil solenoid_valve box_lid flex_shaft power_socket'''.split()
import math, re, os
from functools import lru_cache
from core import *
import core
import fast
# ═════════════ цвета и служебное ═════════════
_RUC={'красный':'red','чёрный':'black','черный':'black','синий':'blue','голубой':'blue','жёлтый':'yellow','желтый':'yellow','зелёный':'green','зеленый':'green','белый':'white','коричневый':'brown','оранжевый':'orange','серый':'grey','gray':'grey','прозрачный':'clear','бесцветный':'clear','amber':'orange'}
_FB={'lens':{'white':'clear','yellow':'orange','grey':'clear','black':'clear','brown':'orange'},'wire':{'orange':'yellow','grey':'white','clear':'white'},'plastic':{'brown':'black'},'paint':{'white':'body','blue':'accent','brown':'red','orange':'yellow'}}
WIRES=('wire_red','wire_black','wire_blue','wire_yellow','wire_green','wire_white','wire_brown')
def clr(c,fam='plastic'):
    """имя цвета (red|красный|…) или готовый ключ MATS → ключ материала семейства fam: lens | wire | plastic | paint"""
    if c in MATS: return c
    k=str(c).lower(); k=_RUC.get(k,k); k=f"{fam}_{_FB.get(fam,{}).get(k,k)}"
    if k not in MATS: raise ValueError(f"нет цвета «{c}» для {fam}; есть: "+', '.join(m[len(fam)+1:] for m in MATS if m.startswith(fam+'_')))
    return k
def _lat(s):
    """кириллица-двойник → латиница, верхний регистр, без пробелов: «А 12-21» → «A12-21»"""
    return str(s).upper().translate(str.maketrans('АВСЕНКМОРТХ,','ABCEHKMOPTX.')).replace(' ','')
class _One:
    """одна часть сборки: p('материал', тело, …) — добавить тела (одинаковые материалы сливаются)"""
    def __init__(s,name,ex=(0,0,0),w=0): s.name=name; s.ex=ex; s.w=w; s.d={}
    def __call__(s,mat,*b):
        L=s.d.setdefault(mat,[])
        for x in b:
            if isinstance(x,(list,tuple)): L.extend(y for y in x if y is not None)
            elif x is not None: L.append(x)
        return s
class _B(_One):
    """накопитель сборки. b('материал', тело, …) — в основную часть (имя name); b.p('Крышка',вынос[,w])('материал',…) — отдельная часть; b.e(…)('материал',[тела]) — каждое тело отдельная часть с одним именем;
    b.put(деталь,T,'Лампа',вынос) — вложить готовую деталь вместе с её частями («Лампа › Нить»). Вынос ex — как в core.asm: вектор, ('r',мм[,вверх]) или функция центра; у вложенной детали — вектор.
    w — старшинство: где части налезают друг на друга, место уступает та, у которой w меньше, при равных — та, что крупнее (в ней остаётся гнездо)"""
    def __init__(s,name='Корпус',w=0): super().__init__(name,(0,0,0),w); s.P=[s]
    def p(s,name,ex=(0,0,0),w=0): q=_One(name,ex,w); s.P.append(q); return q
    def e(s,name,ex=(0,0,0),w=0):
        def f(mat,*b):
            for x in b:
                if isinstance(x,(list,tuple)): f(mat,*x)
                elif x is not None: s.p(name,ex,w)(mat,x)
            return s
        return f
    def put(s,p,T=None,name=None,ex=(0,0,0),w=0):
        """вложить готовую деталь (Part) рамкой T; name — общее имя (у простой детали — имя части)"""
        p=p if T is None else p.tf(T); G={}; one=len({m.gid for _,m in p.bodies if isinstance(m,core.SM)})<2; ex=np.asarray(ex,float)
        for b,m in p.bodies:
            sm=isinstance(m,core.SM); k=m.gid if sm and not one else 0
            if k not in G: G[k]=s.p((name or (m.sub if sm else s.name)) if one else f'{name} › {m.sub}' if name and name!=m.sub else m.sub,ex+m.ex if sm and not one else ex,w)
            G[k](str(m),b)
        return s
    def bodies(s):
        L=[(q,[[union(v),m] for m,v in q.d.items() if v]) for q in s.P]; L=[(q,v) for q,v in L if v]
        if len(L)==1 and len(L[0][1])==1: return [tuple(x) for x in L[0][1]]      # простая деталь: имя ей даёт каталог
        if len(L)>1: _carve(L); L=[(q,[x for x in v if x[0] is not None]) for q,v in L]; L=[(q,v) for q,v in L if v]
        o=[]
        for q,v in L:
            B=np.array([x[0].bounding_box() for x in v]); e=core._subex(q.ex,(B[:,:3].min(0)+B[:,3:].max(0))/2); g=next(core._GID); o+=[(x,core.SM(m,q.name,e,g)) for x,m in v]
        return o
    def part(s,low=None,proxy=None,**info): return Part(s.bodies(),low=low,proxy=proxy,**info)
def _carve(L,v0=2.0,f0=.015):
    """разные части не должны занимать одно место: там, где они заметно налезают друг на друга, в уступающей части вырезается гнездо под другую"""
    I=[(i,x) for i,(q,v) in enumerate(L) for x in v]; N=len(I); B=np.array([x[0].bounding_box() for _,x in I]); V=[None]*N; own=np.array([i for i,_ in I]); C={}
    vol=lambda k: V[k] if V[k] is not None else V.__setitem__(k,I[k][1][0].volume()) or V[k]
    H=(np.minimum(B[:,None,3:],B[None,:,3:])-np.maximum(B[:,None,:3],B[None,:,:3])).min(2)>.05
    for a,b in zip(*np.nonzero(np.triu(H,1)&(own[:,None]!=own[None]))):
        a,b=int(a),int(b); v=(I[a][1][0]^I[b][1][0]).volume()
        if v<v0 or v<f0*min(vol(a),vol(b)): continue
        ka,kb=(L[own[a]][0].w,-vol(a)),(L[own[b]][0].w,-vol(b)); lo,hi=(a,b) if ka<kb else (b,a); C.setdefault(lo,[]).append(hi)
    src=[x[0] for _,x in I]
    for k,h in C.items():
        r=diff(src[k],[src[j] for j in h])
        q=r.volume()/vol(k); I[k][1][0]=None if q<.3 and L[own[k]][0].w<=-5 else r if q>.02 else src[k]      # w≤−5: бандаж, почти целиком ушедший внутрь соседнего, не нужен
def seat(part,key='mount',T=None):
    """матрица установки: рамка part.info[key] детали совпадёт с рамкой T (для F.add(..,at=seat(p,'mount',T)))"""
    M=part.info[key]; return (np.eye(4) if T is None else np.asarray(T,float))@inv(M)
def relief(cs,T=None,t=.3,sink=.05):
    """рельеф из эскиза cs высотой t над плоскостью z=0 рамки T (утоплен на sink, чтобы срастись с деталью) → Manifold"""
    s=ext(cs,t+sink,-sink); return s if T is None else tf(s,T)
def _bar(p0,p1,w,h=None):
    """брусок w×h между точками"""
    T,L=along(p0,p1); return tf(box(w,h or w,L),T)
def _scr(d=4,L=0,slot=True,kind='pan',n=12):
    """упрощённый винтик: головка на z=0 вверх (шлиц), гладкий стержень вниз на L; 60–90 треугольников → Manifold"""
    D=1.9*d;k=.62*d
    s=rev([(0,0),(D/2,0),(D/2,k*.35),(D*.36,k*.82),(D*.14,k),(0,k)],n) if kind=='pan' else cyl(D,k,c=0,c2=k*.15,n=n)
    if slot: s=s-box(D*1.2,d*.24,k,(0,0,k*.52))
    return s+cyl(d,L+.02,-L,n=8) if L>0 else s
def _thr(D,d,L,p=1.5,n=20,c=1.0):
    """резьбовая втулка/стержень упрощённо: кольцевые канавки шагом ~2p одним телом вращения; Ø D (внутр. d, 0 — сплошная), z=0..L, фаска c сверху и снизу → Manifold"""
    k=max(2,int(round((L-2*c)/(2.2*p)))); h=(L-2*c)/k; t=.55*p; P=[(d/2,0),(D/2-c,0)]
    for i in range(k): z=c+h*i; P+=[(D/2,z+h*.12),(D/2,z+h*.55),(D/2-t,z+h*.72),(D/2-t,z+h*.95)]
    return rev(P+[(D/2-c,L),(d/2,L)],n)
def _blade(w=6.3,L=8.5,t=.8,hole=True):
    """штыревая плоская клемма w×t: из z=0 вверх на L, заострённый конец, отверстие-фиксатор; ширина по X → Manifold"""
    c=min(1.2,w*.2); s=on('xz',ext(CrossSection([[(-w/2,0),(w/2,0),(w/2,L-c),(w/2-c,L),(-w/2+c,L),(-w/2,L-c)]])-(circ2(w*.26,(0,L*.55),8) if hole and w>4 else CrossSection()),t,-t/2)); return s
# ═════════════ надписи и пиктограммы ═════════════
@lru_cache(None)
def _font(bold):
    from PIL import ImageFont
    for f in (('arialbd.ttf','DejaVuSans-Bold.ttf','LiberationSans-Bold.ttf') if bold else ())+('arial.ttf','DejaVuSans.ttf','LiberationSans-Regular.ttf','segoeui.ttf'):
        try: return ImageFont.truetype(f,96)
        except OSError: pass
    return ImageFont.load_default(96)
def _contours(a,lv=.5):
    """контуры уровня lv растра a (марширующие квадраты, края растра — фон): список замкнутых ломаных [(x,y)] в пикселях"""
    b=a>lv; q=b[:-1,:-1]*1+b[:-1,1:]*2+b[1:,1:]*4+b[1:,:-1]*8; I,J=np.nonzero((q>0)&(q<15)); nx={}; P={}
    # рёбра клетки: 0 верх, 1 право, 2 низ, 3 лево; ключ ребра — (i,j,вид)
    SEG={1:[(3,0)],2:[(0,1)],3:[(3,1)],4:[(1,2)],5:[(3,0),(1,2)],6:[(0,2)],7:[(3,2)],8:[(2,3)],9:[(2,0)],10:[(0,1),(2,3)],11:[(2,1)],12:[(1,3)],13:[(1,0)],14:[(0,3)]}
    f=lambda u,v: (lv-u)/(v-u)
    for i,j in zip(I.tolist(),J.tolist()):
        E=((i,j,0),(i,j+1,1),(i+1,j,0),(i,j,1))
        for s,e in SEG[int(q[i,j])]:
            nx[E[s]]=E[e]
            for k in(s,e):
                r,c,o=E[k]
                if E[k] not in P: P[E[k]]=(c+f(a[r,c],a[r,c+1]),float(r)) if o==0 else (float(c),r+f(a[r,c],a[r+1,c]))
    out=[]
    while nx:
        s,e=nx.popitem(); L=[P[s]]
        while e!=s: L.append(P[e]); e=nx.pop(e)
        out.append(L)
    return out
@lru_cache(8192)
def _glyph(ch,bold):
    """(контуры буквы при высоте прописных 1, шаг)"""
    from PIL import Image,ImageDraw,ImageFont
    f=_font(bold)
    if ch>'\u04ff' and bytes(f.getmask(ch))==bytes(f.getmask('\ufffe')):   # знака нет в основном шрифте
        for q in('seguisym.ttf','segoeui.ttf','DejaVuSans.ttf'):
            try: g=ImageFont.truetype(q,96)
            except OSError: continue
            if bytes(g.getmask(ch))!=bytes(g.getmask('\ufffe')): f=g; break
    cap=-f.getbbox('H',anchor='ls')[1]; adv=f.getlength(ch); w=int(adv)+48; im=Image.new('L',(w,190),0); ImageDraw.Draw(im).text((24,130),ch,font=f,fill=255,anchor='ls')
    return [np.array([((x+.5-24)/cap,(130-y-.5)/cap) for x,y in L]) for L in _contours(np.asarray(im,float)/255)],adv/cap
@lru_cache(2048)
def label2(s,h=5,align='c',bold=True,sx=1.0,gap=0.0,tol=None):
    """надпись → CrossSection. h — высота прописных, мм; центр по высоте в y=0, align c|l|r по X; sx — сжатие по ширине, gap — разрядка в долях h; строки через \\n. Кириллица есть"""
    P=[]; LS=str(s).split('\n'); lh=1.55*h
    for k,l in enumerate(LS):
        x=0; Q=[]
        for ch in l:
            g,a=_glyph(ch,bold); Q+=[q*(h*sx,h)+(x,0) for q in g]; x+=(a+gap)*h*sx
        w=x-gap*h*sx if l else 0; dx={'c':-w/2,'l':0,'r':-w}[align]; dy=((len(LS)-1)/2-k)*lh-h/2; P+=[q+(dx,dy) for q in Q]
    if not P: return CrossSection()
    return CrossSection(P,FillRule.EvenOdd).simplify(tol or max(.022*h,min(.09,.05*h)))
def label3(s,h=5,t=.4,T=None,**k):
    """объёмная надпись толщиной t (z=0..t, чуть утоплена), T — рамка поверхности → Manifold"""
    return relief(label2(s,h,**k),T,t)
def label_fit(s,w,h,**k):
    """надпись, вписанная в прямоугольник w×h → CrossSection"""
    c=label2(s,10,**k); b=c.bounds(); q=min(w/(b[2]-b[0]),h/(b[3]-b[1])); return label2(s,round(10*q,2),**k)
# — эскизы пиктограмм на поле 24×24 —
def _s(pts,w=1.7,closed=False,r=0): return strip2(pts,w,r,closed)
def _arc(x,y,r,a0,a1,w=1.7): return sector2(2*r+w,a0,a1,2*r-w,max(3,int(abs(a1-a0)/24))).translate((x,y)) if abs(a1-a0)<359 else (CrossSection.circle(r+w/2,20)-CrossSection.circle(r-w/2,20)).translate((x,y))
def _dot(x,y,d): return CrossSection.circle(d/2,10).translate((x,y))
def _pg(*p): return poly2(p)
def _rays(x,y,r0,r1,A,w=1.5): return [_s([(x+r0*math.cos(math.radians(a)),y+r0*math.sin(math.radians(a))),(x+r1*math.cos(math.radians(a)),y+r1*math.sin(math.radians(a)))],w) for a in A]
def _wave(x0,y0,L,A,n=3,w=1.6,a=90):
    q=[(L*i/(4*n),A*math.sin(i*pi/2)) for i in range(4*n+1)]; c,s=math.cos(math.radians(a)),math.sin(math.radians(a)); return _s([(x0+u*c-v*s,y0+u*s+v*c) for u,v in q],w)
def _dlamp(x,sg=1): # D-образная фара: выпуклостью к sg
    return _s([(x,-6.5),(x,6.5)]+[(x+sg*8*math.sin(math.radians(t)),6.5*math.cos(math.radians(t))) for t in range(20,170,22)],1.7,True)
def _paren(r=10.6): return [_arc(0,0,r,132,228),_arc(0,0,r,-48,48)]
def _add(L): return CrossSection.batch_boolean([x for x in L if not x.is_empty()],OpType.Add)
def _icons():
    I={}
    def ic(name):
        def d(f): I[name]=f; return f
        return d
    ic('light')(lambda:[_arc(0,0,4.6,0,360)]+_rays(0,0,7.2,11,range(0,360,45)))
    ic('lamp')(lambda:[_arc(0,0,9,0,360),_s([(-6.4,-6.4),(6.4,6.4)]),_s([(-6.4,6.4),(6.4,-6.4)])])
    ic('bulb')(lambda:[_arc(0,1,5.6,-60,240),_s([(-2.8,-4),(-2.8,-8),(2.8,-8),(2.8,-4)]),_s([(-2,-10.6),(2,-10.6)])]+_rays(0,1,8,11,(0,45,90,135,180)))
    ic('dome')(lambda:[_s([(-10,3),(10,3)]),_arc(0,3,6,180,360)]+_rays(0,3,8.6,12.5,(205,237,270,303,335)))
    ic('beam_high')(lambda:[_dlamp(0,1)]+[_s([(-11,y),(-2.6,y)]) for y in(-6,-3,0,3,6)])
    ic('beam_low')(lambda:[_dlamp(0,1)]+[_s([(-11,y-3),(-2.6,y)]) for y in(-4.5,-1,2.5,6)])
    ic('fog_rear')(lambda:[_dlamp(-1,-1)]+[_s([(1.6,y),(11.5,y)]) for y in(-4.6,0,4.6)]+[_wave(6.5,-9,18,1.7)])
    ic('fog_front')(lambda:[_dlamp(1,1)]+[_s([(-11.5,y-2),(-1.6,y)]) for y in(-3.6,1,5.6)]+[_wave(-6.5,-9,18,1.7)])
    ic('position')(lambda:[_s([(-2,-4),(-2,4)]+[(-2-4.4*math.sin(math.radians(t)),4*math.cos(math.radians(t))) for t in(30,65,115,150)],1.5,True),_s([(2,-4),(2,4)]+[(2+4.4*math.sin(math.radians(t)),4*math.cos(math.radians(t))) for t in(30,65,115,150)],1.5,True)]+[_s([(sg*8,y*.7),(sg*11.6,y*1.35)],1.3) for sg in(-1,1) for y in(-4,0,4)])
    ic('turn')(lambda:[_pg((-11.5,0),(-5,6),(-5,2.6),(-1.2,2.6),(-1.2,-2.6),(-5,-2.6),(-5,-6)),_pg((11.5,0),(5,6),(5,2.6),(1.2,2.6),(1.2,-2.6),(5,-2.6),(5,-6))])
    ic('left')(lambda:[_pg((-10,0),(0,8.5),(0,3.6),(10,3.6),(10,-3.6),(0,-3.6),(0,-8.5))])
    ic('right')(lambda:[_pg((10,0),(0,8.5),(0,3.6),(-10,3.6),(-10,-3.6),(0,-3.6),(0,-8.5))])
    ic('up')(lambda:[_pg((0,10),(-8.5,0),(-3.6,0),(-3.6,-10),(3.6,-10),(3.6,0),(8.5,0))])
    ic('down')(lambda:[_pg((0,-10),(-8.5,0),(-3.6,0),(-3.6,10),(3.6,10),(3.6,0),(8.5,0))])
    ic('hazard')(lambda:[_s([(-10.4,-7.6),(10.4,-7.6),(0,10.2)],1.9,True),_s([(-4.9,-4.4),(4.9,-4.4),(0,3.9)],1.6,True)])
    ic('fan')(lambda:[_dot(0,0,4)]+[(_dot(0,6.2,8.2)^_pg((-1.2,1.2),(-1.2,12),(6,12),(3.4,2))).rotate(a)+_s([(0,0),(0,4)],1.6).rotate(a) for a in(0,90,180,270)])
    ic('heater')(lambda:[x for q in(-7,0,7) for x in(_wave(q,-9.5,14,1.8,2),_pg((q-2.7,4),(q+2.7,4),(q,10.5)))])
    ic('defrost')(lambda:[_s([(-11,-6),(-7.5,8.5),(7.5,8.5),(11,-6)]+[(x,-6-2.4*math.cos(x/11*pi/2)*-1) for x in(6,0,-6)],1.6,True)]+[_wave(q,-10.5,12,1.5,2,1.4) for q in(-4.6,0,4.6)]+[_pg((q-2,1),(q+2,1),(q,5)) for q in(-4.6,0,4.6)])
    ic('wiper')(lambda:[_arc(0,-9,16,45,135),_arc(0,-9,6.4,45,135),_s([(11.9,2.9),(4.0,-5.0)]),_s([(-11.9,2.9),(-4.0,-5.0)]),_s([(0,-10),(-5.5,6.5)],1.7),_dot(0,-9.6,4)])
    ic('washer')(lambda:[_arc(0,-9,16,45,135),_arc(0,-9,6.4,45,135),_s([(11.9,2.9),(4.0,-5.0)]),_s([(-11.9,2.9),(-4.0,-5.0)]),_s([(0,-9),(0,4.5)],1.6)]+[_dot(sg*x,y,1.9) for sg in(-1,1) for x,y in((2.6,4.6),(5,2.2),(6,-1))])
    ic('door')(lambda:[_s([(-9.5,-10),(-9.5,10),(9.5,10),(9.5,-10)],1.7,True),_s([(0,-10),(0,10)],1.5),_pg((-8,0),(-4.4,3.4),(-4.4,1),(-1.6,1),(-1.6,-1),(-4.4,-1),(-4.4,-3.4)),_pg((8,0),(4.4,3.4),(4.4,1),(1.6,1),(1.6,-1),(4.4,-1),(4.4,-3.4))])
    ic('bus')(lambda:[_s([(-11,-5.5),(-11,6),(9.5,6),(11,1),(11,-5.5)],1.7,True)]+[_s([(x,1),(x,4.4)],3.2) for x in(-7.6,-3,1.6,6.2)]+[_dot(x,-6.4,4.6) for x in(-6.2,6)])
    ic('pump')(lambda:[_arc(0,0,8.8,0,360),_pg((-5,-6),(-5,6),(7.4,0))])
    ic('drop')(lambda:[_dot(0,-3.4,12.4)+_pg((0,11),(-5.3,-.4),(5.3,-.4))])
    ic('dryer')(lambda:[_dot(-4,-3.4,9)+_pg((-4,8.6),(-7.9,-1),(-.1,-1)),_wave(6.5,-9.5,13,1.7,2),_pg((3.6,3),(9.4,3),(6.5,10))])
    ic('battery')(lambda:[_s([(-10,-7),(-10,4.4),(10,4.4),(10,-7)],1.8,True),_s([(-6.5,4),(-6.5,8)],3.6),_s([(6.5,4),(6.5,8)],3.6),_s([(-7.8,-1),(-3,-1)]),_s([(3,-1),(7.8,-1)]),_s([(5.4,-3.4),(5.4,1.4)])])
    ic('oil')(lambda:[_pg((-7,-5),(-7,2.4),(-2.6,2.4),(-2.6,4.6),(-4.4,4.6),(-4.4,6.4),(2,6.4),(2,4.6),(.2,4.6),(.2,2.4),(4,2.4),(9.6,6),(10.6,4.4),(5,-5)),_s([(-7,1),(-11,3.4)],1.8),_dot(10.4,-1.2,3)])
    ic('temp')(lambda:[_dot(0,-4.6,6.4),_s([(0,-4),(0,10.4)],2.6),_s([(0,8.6),(4.4,8.6)],1.5),_s([(0,5),(4.4,5)],1.5),_s([(0,1.4),(4.4,1.4)],1.5),_wave(-11,-9,7,1.2,1,1.5,0),_wave(4.4,-9,7,1.2,1,1.5,0),_wave(-11,-5,7,1.2,1,1.5,0),_wave(4.4,-5,7,1.2,1,1.5,0)])
    ic('fuel')(lambda:[_pg((-9,-10),(-9,10),(2.6,10),(2.6,-10))-_pg((-6.6,2),(-6.6,7.6),(.2,7.6),(.2,2)),_s([(2.4,-1),(5.6,-1),(5.6,-7),(9,-7),(9,4.4),(5.4,8)],1.6)])
    ic('filter')(lambda:[_s([(-8,-6),(-8,6),(8,6),(8,-6)],1.7,True)]+[_s([(x,-6),(x,6)],1.7) for x in(-4,0,4)]+[_s([(-10,9.2),(10,9.2)],2),_s([(-10,-9.2),(10,-9.2)],2)])
    ic('brake')(lambda:[_arc(0,0,7,0,360),*_paren(),_s([(0,-1),(0,4.4)],2),_dot(0,-3.6,2.2)])
    ic('park')(lambda:[_arc(0,0,7,0,360),*_paren(),label2('P',7.6)])
    ic('abs')(lambda:[_arc(0,0,7.6,0,360),*_paren(11.1),label2('ABS',4.3,sx=.92)])
    ic('stop')(lambda:[label2('STOP',7.5,sx=.8)])
    ic('glow')(lambda:[_s([(-11.5,-2.6),(11.5,-2.6)],1.6)]+[_arc(x,.9,3.5,0,360,1.6) for x in(-5.4,0,5.4)])
    ic('horn')(lambda:[_pg((-10,-2.6),(-10,2.6),(-6,2.6),(6,8),(6,-8),(-6,-2.6)),_s([(8.4,-4),(11.6,-6)]),_s([(8.4,0),(12,0)]),_s([(8.4,4),(11.6,6)])])
    ic('engine')(lambda:[_s([(-8,-6),(-8,3),(-4.5,3),(-2.5,5.6),(5,5.6),(5,2.6),(8.4,2.6),(8.4,-2.6),(5,-2.6),(2.4,-6)],1.8,True),_s([(-11,-3.6),(-11,2.6)],1.8),_s([(-11,-.6),(-8,-.6)],1.6),_s([(-3,8.6),(4,8.6)],1.8),_s([(.6,5.6),(.6,8.6)],1.6),_s([(11.2,-3),(11.2,3)],2)])
    ic('mass')(lambda:[_s([(0,9),(0,0)]),_s([(-8.5,0),(8.5,0)]),_s([(-5.4,-4),(5.4,-4)]),_s([(-2.4,-8),(2.4,-8)])])
    ic('plus')(lambda:[_s([(-8,0),(8,0)],3.4),_s([(0,-8),(0,8)],3.4)])
    ic('minus')(lambda:[_s([(-8,0),(8,0)],3.4)])
    ic('power')(lambda:[_arc(0,-1,8,125,415),_s([(0,2),(0,10.5)],2)])
    ic('bell')(lambda:[_pg((-9,-6),(9,-6),(6.4,-3),(6.4,3),(4,7),(-4,7),(-6.4,3),(-6.4,-3)),_dot(0,-8,4.4),_dot(0,8,3)])
    return I
ICONS=_icons()
@lru_cache(512)
def icon2(name,size=12):
    """пиктограмма → CrossSection, вписана в квадрат size×size, центр в (0,0), верх по +Y. Имена — в словаре ICONS; «brake:1» — тормозной круг со скобками и своим текстом; любое другое слово печатается текстом"""
    if name in ICONS: c=_add(ICONS[name]())
    elif str(name).startswith('brake:'): c=_add([_arc(0,0,7,0,360),*_paren(),label_fit(name[6:],8.4,7.4)])
    else: c=label_fit(name,24,15)
    return c.scale((size/24,size/24)).simplify(max(.012,.0035*size))
# ═════════════ наконечники и клеммы ═════════════
_TE=np.array([[0,-1,0,0],[0,0,1,0],[-1,0,0,0],[0,0,0,1]],float)   # клемма (провод по +X, ось болта Z) → «кабельные» оси (+Z наружу, Y вверх)
def _barrel(b,x0,wd,t,zc,mat,boot=None,copper='copper_wire'):
    """обжимная часть наконечника вдоль +X от x0: жила Ø0,6wd, обжим жилы, обжим изоляции. Возвращает (x начала изоляции, x конца)"""
    dc=.62*wd; L1=1.5*wd+1.5; L2=max(1.8,.9*wd); X=lambda s,x: tf(s,Tr(x,0,zc)@Ry(90))
    a=tube(dc+2*t,dc*.96,L1,n=12)-box(dc,.5*wd,.42*L1,(-(dc/2+t),0,.3*L1)); c=tube(wd+1.7*t,wd*.98,L2,n=12)-box(wd,.24*wd,L2*3,(-(wd/2),0,-L2))
    b(mat,X(a,x0),X(c,x0+L1+.8),_bar((x0+L1-.4,0,zc-dc/2-t*.6),(x0+L1+1.3,0,zc-wd/2-t*.35),dc*.9,t)); b.p('Жила',(1.4*wd+8,0,0))(copper,X(cyl(dc*.95,L1+2.2,n=8,c=.12*dc),x0-1.4))
    xi=x0+L1+.4; xe=x0+L1+.8+L2
    if boot: b.p('Трубка изолирующая',(3*wd+18,0,0))(clr(boot,'plastic') if boot not in MATS else boot,X(tube(wd+2*t+1.3,wd*.98,L1+L2+3.5,c=.3,n=12),x0+.6)); xe=x0+L1+L2+4.1
    return xi,xe
def ring_term(d=6,wd=4,boot=None,mat='zinc_white',fork=False,h=None):
    """кольцевой наконечник под болт М d на провод Ø wd: ось отверстия Z в (0,0), низ z=0, провод уходит по +X. boot — цвет изолирующей трубки. info: h — толщина, wire — рамка провода"""
    b=_B('Наконечник'); t=h or round(max(.8,min(3,.17*wd)),2); D=1.85*d+1.2 if d<14 else 1.7*d; zc=(wd+(2*t+1.3 if boot else 1.7*t))/2; w=min(.62*wd+2*t,D*.9); x0=D/2+max(1.2,.2*wd)
    s=circ2(D,n=max(16,seg(D/2)))+poly2([(D*.2,-min(D*.45,w*.75)),(D*.2,min(D*.45,w*.75)),(x0,w/2),(x0+1.5,w/2),(x0+1.5,-w/2),(x0,-w/2)])
    s=s-circ2(d+.4,n=max(12,seg(d/2)))
    if fork: s=s-poly2([(0,-d/2-.1),(0,d/2+.1),(-D,d/2+.7),(-D,-d/2-.7)])
    b(mat,ext(s,t),_bar((x0-.6,0,t*.5),(x0+1.2,0,zc-.31*wd-t*.4),w*.8,t*.9)); xi,xe=_barrel(b,x0,wd,t,zc,mat,boot)
    return b.part(low=[(box(x0+D/2,D*.8,t,(-D/2,0,0),'lcl')+box(xe-x0,wd*1.2,wd*1.2,(x0,0,0),'lcl'),mat)],h=t,kind='term',d=d,L=xe,back=xi,zc=zc,wire=frame((xi,0,zc),(1,0,0),(0,1,0)))
def fork_term(d=5,wd=3,boot=None,mat='zinc_white'):
    """вилочный наконечник под винт М d (прорезь в сторону −X), остальное как ring_term"""
    return ring_term(d,wd,boot,mat,fork=True)
def spade_term(gender='f',w=6.3,wd=3,boot='white',mat='zinc_white'):
    """плоская клемма w×0,8 («f» — гнездо, «m» — штырь): кончик в x=0, провод уходит по +X, середина толщины z=0. boot — цвет чехла или None"""
    b=_B('Наконечник'); t=.45 if w>4 else .32; k=w/6.3; L=8*max(.8,k)
    if gender=='f':
        s=strip2([(-.55*k,1.0),(-3.1*k,1.05),(-3.75*k,.15),(-3.2*k,-.75),(3.2*k,-.75),(3.75*k,.15),(3.1*k,1.05),(.55*k,1.0)],t); b(mat,on('yz',ext(s,L)))
    else: b(mat,tf(_blade(w,L+.5),frame((L+.5,0,0),(-1,0,0),(0,1,0))))
    dc=.62*wd; x0=L+2.4*k+.8; b(mat,_bar((L-.5,0,-.6 if gender=='f' else 0),(x0+.4,0,-dc/2-t*.4),(dc+2*t)*.9,t)); xi,xe=_barrel(b,x0,wd,t,0,mat)
    if boot:
        m=boot if boot in MATS else clr(boot,'plastic'); H=max(4.2,wd+1.9); B=on('yz',ext(rect2(w+3.2,H,1.2),xe+2.5))-on('yz',ext(rect2(w+2,H-1.3,.8),L+3.2,-1))-on('yz',ext(circ2(wd,n=10),40)); b.p('Чехол',(3*wd+16,0,0))(m,B.translate((.4,0,0))); xe+=2.9
    return b.part(low=[(box(xe,w+(2 if boot else 0),wd*1.2,a='lcc'),m if boot else mat)],kind='term',L=xe,back=xi,zc=0.0,wire=frame((xi,0,0),(1,0,0),(0,1,0)))
def pin_term(d=4,wd=3,gender='m',boot=None,mat='brass'):
    """штекер круглый Ø d (пуля «m» / гнездо «f»): кончик в x=0, провод по +X, ось z=0"""
    b=_B('Наконечник'); X=lambda s: tf(s,Ry(90)); L=13
    if gender=='m': b(mat,X(rev([(0,0),(d*.28,0),(d*.5,d*.35),(d*.5,3.2),(d*.4,3.9),(d*.4,4.6),(d*.5,5.3),(d*.5,L),(0,L)],12)))
    else: b(mat,X(tube(d+1.6,d,L,n=12)-box(.7,d*3,L-3,(0,0,-1))-cyl(d,L-1.5,-1,n=12)+cyl(d+1.6,1.5,L-1.5,n=12)))
    xi,xe=_barrel(b,L+.6,wd,.45,0,mat); b(mat,_bar((L-.3,0,0),(L+1.2,0,-wd*.31),wd*.8,.6))
    if boot: b.p('Чехол',(3*wd+22,0,0))(boot if boot in MATS else clr(boot,'plastic'),X(tube(d+4,max(wd,d+1.4 if gender=='f' else wd),xe-L*.35+4,c=.6,n=14)).translate((L*.35 if gender=='m' else 1.5,0,0))); xe+=4
    return b.part(low=[(X(cyl(d+1,xe,n=8)),mat)],kind='term',L=xe,back=xi,zc=0.0,wire=frame((xi,0,0),(1,0,0),(0,1,0)))
def bat_term(pol='+',wd=12,bolt=True,mat='solder',boot=None):
    """клемма аккумуляторная на конусный полюс: ось полюса Z в (0,0), низ z=0, кабель Ø wd уходит по +X, стяжной болт М8 вдоль Y у ушек (−X). bolt=False — без болта (рамка info['bolt'], пакет info['grip'])"""
    b=_B('Клемма'); d=19.6 if pol=='+' else 18.0; H=17; D=d+12; xl=-(D/2+7)
    s=cyl(D,H,c=.8)+box(D/2+16,17,H-3,(-D/2-14,0,1.5),'lcl')+tf(cyl(min(wd+6.5,H),26,D/2-4,c=1,n=20),Tr(0,0,H/2)@Ry(90))
    s=s-rev([(0,-1),(d/2+.056,-1),(d/2-1,H+1),(0,H+1)],20)-box(D/2+20,3.2,H+4,(0,0,-1),'hcl')-tf(cyl(8.6,60,-30,n=12),Tr(xl,0,H/2)@Rx(90)); b(mat,s); b.p('Жила кабеля',(24,0,0))('copper_wire',tf(cyl(wd*.72,8,D/2+13,n=10),Tr(0,0,H/2)@Ry(90)))
    if pol in '+-' : b(mat,relief(icon2('plus' if pol=='+' else 'minus',6),Tr(D/2-3.4,0,H),.5))
    TB=frame((xl,8.5,H/2),(0,1,0),(0,0,1))
    if bolt: b.p('Болт стяжной',(0,34,0),2)('zinc',tf(hexp(13,5.3),TB),tf(cyl(8,26,-26,n=12,c=.8,c2=0),TB)); b.p('Гайка',(0,-22,0),1)('zinc',tf(hexp(13,6.5),frame((xl,-8.5,H/2),(0,-1,0),(0,0,1))))
    if boot: b.p('Чехол',(44,0,0))(boot if boot in MATS else clr(boot,'plastic'),tf(tube(wd+9,wd,20,c=1),Tr(D/2+18,0,H/2)@Ry(90)))
    return b.part(low=[(tube(D,d,H,n=12)+box(14,17,H-3,(-D/2+1,0,1.5),'hcl')+box(22,wd+5,wd+5,(D/2-3,0,H/2),'lcc'),mat)],h=H,kind='term',L=D/2+22,back=D/2+16,zc=H/2,bolt=TB,grip=17.0,wire=frame((D/2+16,0,H/2),(1,0,0),(0,1,0)))
# ═════════════ колодки разъёмов ═════════════
_PIT={6.3:(9.6,8.6,25.),4.8:(8.,7.4,23.),2.8:(5.4,5.6,19.),1.5:(4.,4.6,17.)}
RELAY5=((0,7.6,0),(0,.2,0),(0,-8.0,90),(-8.6,.4,90),(8.6,.4,90))   # 87, 87a, 30, 86, 85 (x,y,поворот)
H4P=((0,6.5,0),(-7.2,-2.0,90),(7.2,-2.0,90))   # лампа H4: «масса», дальний, ближний
def connector(n=6,rows=None,gender='f',color='white',blade=6.3,layout=None,latch=True,tails=0,seal=False):
    """колодка разъёма на n контактов в rows рядов: провода входят снизу (z=0, со стороны −Z), стыковка вверх (+Z, плоскость z=info['H']); длинная сторона X, защёлка на +Y.
    gender 'f' гнездовая / 'm' штыревая; blade 6.3|4.8|2.8|1.5 — ширина контакта; layout='relay' — под реле, 'h4' — под лампу H4, или [(x,y,поворот)]; tails=L — хвостики проводов длиной L; seal — герметичная (кольцо и заглушка)"""
    b=_B('Колодка'); m=color if color in MATS else clr(color,'plastic'); blade=min(_PIT,key=lambda q:abs(q-blade)); px,py,H=_PIT[blade]; w=blade
    if layout is not None:
        if layout=='h4': w,latch=7.8,False
        L={'relay':RELAY5,'h4':H4P}[layout] if isinstance(layout,str) else layout; A=[tuple(map(float,q))+(0.,)*(3-len(q)) for q in L]; n=len(A); W=2*max(abs(q[0]) for q in A)+(9.5 if w>4 else 6); D=2*max(abs(q[1]) for q in A)+(9.5 if w>4 else 6)
    else:
        rows=rows or (1 if n<=3 else 2); nc=int(math.ceil(n/rows)); A=[((i%nc-(nc-1)/2)*px,((rows-1)/2-i//nc)*py,0.) for i in range(n)]; W=nc*px+1.8; D=rows*py+1.8
    zc=round(min(H*.36,H-11.6),2); R=1.2 if w>2 else .8; ct='brass' if w>2 else 'zinc_white'; hole=min(px,py)*.62
    at=lambda s: [tf(s,Tr(x,y,0)@Rz(a)) for x,y,a in A]
    if gender[0]=='f':
        s=ext(rect2(W+2.2,D+2.2,R+.6),zc)+rbox(W,D,H-zc+.5,R,(0,0,zc-.5),c=.7); cw,ch=w+.95,min(3.5,py-2.); c=[ext(rect2(cw,ch,.3),16,H-11.6)]
        g=[box(1.1,1.2,H,(x,sg*D/2,zc+1.5)) for x in sorted({round((p[0]+q[0])/2,3) for p,q in zip(A,A[1:]) if layout is None and p[1]==q[1]}) for sg in(-1,1)]
        s=diff(s,*[at(q) for q in c],at(cyl(hole,H*.3,-1,n=10)),g)
        r=ext(rect2(w+.6,min(2.6,ch-.4))-rect2(w+.06,1.0),10.6,H-11.7); b.e('Контакт',(0,0,-H-4))(ct,at(r))
        if latch:
            y=D/2; k=1 if w>4 else .72; q=[(y-.3,H-1.0),(y+1.5,H-1.6),(y+2.9*k+.3,H-3.4),(y+2.9*k+.3,H-5.4),(y+4.3*k+.3,H-8.2),(y+4.3*k+.3,H-8.8),(y+2.9*k+.3,H-8.8),(y+2.9*k+.3,H*.40),(y+3.9*k+.3,H*.1),(y+3.2*k+.3,H*.04),(y+1.75,H*.04),(y+1.75,H-4.6),(y-.3,H-4.6)]   # зацеп — на 8,8 мм от стыковочной плоскости
            s=s+on('yz',ext(poly2(q),7.4*k,-3.7*k))+box(5.5*k,.6,.7,(0,y+3.75*k+.3,H*.12))
        if seal: b.p('Кольцо уплотнительное',(0,0,H*.8))('plastic_orange' if m!='plastic_orange' else 'rubber_grey',ext(rect2(W+.8,D+.8,R)-rect2(W-.6,D-.6,R),2.6,zc+2.2))
    else:
        zf=H-13; O=rect2(W+3.6,D+3.6,R+1.2); s=ext(rect2(W+.8,D+.8,R),zf+.5)+ext(O,13,zf)-ext(rect2(W+.7,D+.7,R),13,zf+1.6)
        s=diff(s,at(cyl(hole,H*.3,-1,n=10)),[box(1.6,3,8,(sg*W*.3,-D/2-1,H-7)) for sg in(-1,1)])
        if latch: k=1 if w>4 else .72; s=s+box(11.4*k,4.9*k-.8,10.6,(0,D/2+1.2,H-11.2),'cll')-box(8.1*k,3.3*k+.4,13,(0,D/2+.1,H-11.4),'cll')-box(8.1*k,9,5,(0,D/2+1,H-7.5),'cll')   # мостик над защёлкой с окном
        b.e('Контакт',(0,0,-H-4),1)(ct,at(_blade(w,9.6,.8 if w>3 else .6,hole=False).translate((0,0,zf+1.4))))
    if seal: b.p('Уплотнитель проводов',(0,0,-H*.45))('rubber_grey',ext(rect2(W-.4,D-.4,R),1.2,-1.0)-union(at(cyl(hole*.8,9,-4,n=10))))
    b(m,s); P=[(x,y) for x,y,_ in A]
    if tails:
        dw=min(2.6,hole*.8)
        for i,(x,y) in enumerate(P): b.p('Провод',(0,0,-2*H))(WIRES[i%7],_rope([(x,y,H*.2),(x,y,-3),(x*.86,y*.8,-tails*.55),(x*.72+.3*(i%3-1),y*.7,-tails)],dw/2,7))
    lo=[(ext(rect2(W+2,D+2),zc if gender[0]=='f' else H-13)+ext(rect2(W+(0 if gender[0]=='f' else 3),D+(0 if gender[0]=='f' else 3)),H-.02,.01),m)]
    return b.part(low=lo,kind='connector',n=n,H=H,W=round(W,2),D=round(D,2),cells=P,back=H,plug=Tr(0,0,H if gender[0]=='f' else H-11.3),dw=round(min(2.6,hole*.8),2))
def plugged(a,b,T=None):
    """матрица ответной детали b, воткнутой в деталь a (стоит в T): плоскости info['plug'] совмещаются лицом к лицу, верх +Y сохраняется. Колодка 'f' ↔ 'm', реле/выключатель/датчик ↔ колодка-гнездо"""
    return (np.eye(4) if T is None else np.asarray(T,float))@a.info['plug']@Ry(180)@inv(b.info['plug'])
# ═════════════ провода и жгуты ═════════════
def _rope(P,R,n=8,up=None,fr=None):
    """круглый пруток по точкам P (сглаживать заранее); R — радиус: число или по точкам → Manifold"""
    P=np.asarray(P,float); k=len(P); T,N,B=fr if fr is not None else path_frames(P,up); R=np.broadcast_to(np.asarray(R,float),(k,)); a=np.linspace(0,2*pi,n,endpoint=False)
    V=P[:,None]+R[:,None,None]*(np.cos(a)[None,:,None]*N[:,None]+np.sin(a)[None,:,None]*B[:,None]); V=np.vstack([V.reshape(-1,3),P[0],P[-1]]); j=np.arange(n); j1=(j+1)%n; i=np.arange(k-1)[:,None]*n
    a_=(i+j).ravel(); b_=(i+j1).ravel(); e=(k-1)*n; c0=np.full(n,k*n)
    return mesh_solid(V,np.vstack([np.stack([a_,b_,b_+n],1),np.stack([a_,b_+n,a_+n],1),np.stack([c0,j1,j],1),np.stack([c0+1,e+j,e+j1],1)]),'провод')
class Curve:
    """осевая линия провода/жгута: сглаженная (радиус r) ломаная с длиной дуги L. up — вектор «верха» в начале или пара (в начале, в конце). at(s) → точки и оси; frame(s) — рамка: Z по ходу, Y «вверх», X вбок; out(k) — рамка конца k (0|1) с Z наружу"""
    def __init__(s,path,r=20,up=None):
        P=np.asarray(path,float)
        if P.ndim!=2 or len(P)<2: raise ValueError('в траектории провода меньше двух точек')
        P=P[np.r_[True,np.linalg.norm(np.diff(P,axis=0),axis=1)>1e-4]]
        if len(P)<2: raise ValueError('точки траектории провода совпадают')
        P=round_path(P,r) if r and len(P)>2 else P
        u,u1=up if up is not None and len(up)==2 else (up,None); t0=unit(P[1]-P[0]); u=(0,0,1) if u is None else u
        if abs(np.dot(unit(u),t0))>.97: u=(1,0,0) if abs(t0[0])<.9 else (0,1,0)
        s._set(P,u)
        if u1 is not None:   # плавный доворот до заданного «верха» в конце
            t=s.T[-1]; d=np.asarray(u1,float); d=d-t*np.dot(d,t)
            if np.linalg.norm(d)>1e-3*np.linalg.norm(u1):
                g=math.atan2(np.dot(np.cross(s.N[-1],d),t),np.dot(s.N[-1],d))
                if abs(g)>.02:
                    st=s.L/max(1,math.ceil(abs(g)/.35)); Q=[P[0]]
                    for a,b in zip(P,P[1:]): m=max(1,int(math.ceil(np.linalg.norm(b-a)/st-1e-6))); Q+=[a+(b-a)*(i+1)/m for i in range(m)]
                    s._set(np.array(Q),u); w=(g*s.S/s.L)[:,None]; s.N=s.N*np.cos(w)+np.cross(s.T,s.N)*np.sin(w); s.B=np.cross(s.T,s.N)
    def _set(s,P,u): s.P=P; s.T,s.N,s.B=path_frames(P,u); s.S=np.r_[0,np.cumsum(np.linalg.norm(np.diff(P,axis=0),axis=1))]; s.L=float(s.S[-1])
    def at(s,q):
        q=np.atleast_1d(np.asarray(q,float)); i=np.clip(np.searchsorted(s.S,q,'right')-1,0,len(s.S)-2); h=(q-s.S[i])/(s.S[i+1]-s.S[i]); f=np.clip(h,0,1)[:,None]; p=s.P[i]+(s.P[i+1]-s.P[i])*h[:,None]
        g=lambda A:(lambda v:v/np.linalg.norm(v,axis=1,keepdims=True))(A[i]*(1-f)+A[i+1]*f); n=g(s.N); t=g(s.T); t=t-n*(t*n).sum(1,keepdims=True); t/=np.linalg.norm(t,axis=1,keepdims=True); return p,t,n
    def frame(s,q):
        p,t,n=(a[0] for a in s.at(q)); M=np.eye(4); M[:3,0]=np.cross(n,t); M[:3,1]=n; M[:3,2]=t; M[:3,3]=p; return M
    def out(s,k):
        if k: return s.frame(s.L)
        M=s.frame(0); M[:3,0]*=-1; M[:3,2]*=-1; return M
    def knots(s,a,b,step=None):
        """параметры узлов ломаной между a и b (с концами); step — не реже"""
        q=[a]+[x for x in s.S if a+1e-3<x<b-1e-3]+[b]
        if step:
            r=[q[0]]
            for x in q[1:]: m=max(1,int(math.ceil((x-r[-1])/step))); y=r[-1]; r+=[y+(x-y)*(i+1)/m for i in range(m)]
            q=r
        o=[q[0]]
        for x in q[1:]:
            if x-o[-1]>.05: o.append(x)
        if len(o)>1 and o[-1]!=q[-1]: o[-1]=q[-1]
        return np.array(o)
    def strand(s,a,b,o0=(0,0),o1=(0,0),l0=20,l1=20,bulge=(0,0)):
        """точки пряди между a и b: сдвиг (X вбок, Y вверх) o0 в начале сходит на нет на длине l0, o1 — нарастает к концу на длине l1"""
        L=b-a; l0=min(l0,L*.96); l1=min(l1,L*.96); z=lambda q: np.any(np.abs(q)>.02); q=set(s.knots(a,b).tolist())
        if z(o0): q|={a+l0*i/5 for i in range(6)}
        if z(o1): q|={b-l1*i/5 for i in range(6)}
        if z(bulge): q|={a+L*i/6 for i in range(7)}
        r=[]
        for x in sorted(q):
            if not r or x-r[-1]>max(.3,L*.004): r.append(x)
        r[-1]=b; q=np.array(r); sm=lambda u:(lambda v:v*v*(3-2*v))(np.clip(u,0,1)); f0=1-sm((q-a)/max(l0,1e-6)); f1=1-sm((b-q)/max(l1,1e-6)); g=np.sin(pi*np.clip((q-a)/L,0,1))**2
        p,t,n=s.at(q); x=np.cross(n,t); return p+x*(o0[0]*f0+o1[0]*f1+bulge[0]*g)[:,None]+n*(o0[1]*f0+o1[1]*f1+bulge[1]*g)[:,None]
def _cable(p): return p.tf(_TE)
_ENDN={'bare':'Жила','cap':'Колпачок','boot':'Чехол'}
def _endn(e): return _ENDN.get(str(e).partition(':')[0]) if isinstance(e,str) else None if len(e.bodies)>1 else 'Наконечник'
def _end(e,D):
    """концевая деталь по обозначению → (Part в «кабельных» осях: крайняя точка в (0,0,0), +Z наружу, Y вверх; отступ начала изоляции; [(x,y)] входов проводов)"""
    if isinstance(e,Part): return e,float(e.info.get('back',0)),[tuple(map(float,q[:2])) for q in e.info.get('cells',[(0,0)])]
    e=str(e).strip(); q=re.fullmatch(r'c(\d+)(?:x(\d))?([mf]?)(s?)(?::(\w+))?',e)
    if q or e in('relay','relay_m','h4'):
        p=connector(layout='h4') if e=='h4' else connector(5,layout='relay',gender='m' if e.endswith('_m') else 'f',color='black') if not q else connector(int(q[1]),int(q[2]) if q[2] else None,q[3] or 'f',q[5] or 'white',blade=2.8 if q[4] else 6.3); return p.tf(Tr(0,0,-p.info['H'])),p.info['H'],p.info['cells']
    k,_,bt=e.partition(':'); bt=bt or None; q=re.fullmatch(r'(ring|fork)([\d.]*)',k)
    if q: p=ring_term(float(q[2] or 6),D,bt,fork=q[1]=='fork',mat='copper' if D>7 else 'zinc_white')
    elif k in('spade','spade_f','spade_m'): p=spade_term('m' if k[-1]=='m' else 'f',6.3 if D>1.9 else 2.8,D,bt or 'white')
    elif k in('pin','pin_f'): p=pin_term(4,D,'f' if k=='pin_f' else 'm',bt)
    elif k in('bat+','bat-'): p=bat_term(k[-1],D,boot=bt)
    elif k=='bare': return Part(cyl(D*.6,9,-9,n=7,c=0,c2=D*.1),'copper_wire'),8.,[(0,0)]
    elif k=='cap': return Part(rev([(0,-16),(D/2+.8,-16),(D/2+1.2,-14),(D/2+1.2,-1.5),(D/2+.2,0),(0,0)],12),'rubber'),14.,[(0,0)]
    elif k=='boot': return Part(rev([(0,-34),(D/2+1.2,-34),(D/2+1.6,-26),(D/2+3.6,-24),(D/2+3.6,-3),(D/2+4.4,-2.4),(D/2+4.4,0),(D/2+1.8,0),(D/2+1.8,-14),(0,-14)],16),'rubber'),32.,[(0,0)]
    else: raise ValueError(f"конец провода «{e}»? есть: ring6 fork5 spade spade_m pin pin_f bat+ bat- bare cap boot cN cNxR[m][s][:цвет] relay h4 (и «:цвет» для трубки)")
    return _cable(p),p.info['back'],[(0.,p.info['zc'])]
def _framed(e): return isinstance(e,(tuple,list)) and len(e) in(2,3) and isinstance(e[1],np.ndarray) and e[1].shape==(4,4)
def _aim(P,ends,D,up):
    """концы вида (обозначение, рамка[, подвод]) → (дополненная ломаная, up, простые обозначения). Рамка — info['plug'] прибора (Z навстречу разъёму, Y вверх); для ring/fork/bat — рамка болта: Z по болту, провод уходит по X"""
    P=[np.asarray(p,float) for p in P]; U=[up,None]; E=list(ends)
    for k in(0,1):
        if not _framed(E[k]): continue
        s,T=E[k][0],np.asarray(E[k][1],float); l=E[k][2] if len(E[k])>2 else max(45,5*D)
        if isinstance(s,str) and re.match('ring|fork|bat',s): q,a,u=pt(T),vec(T,(1,0,0)),vec(T,(0,0,1))
        else:
            p=s if isinstance(s,Part) else _end(s,D)[0] if not re.match(r'fan|\d+\*',str(s)) else None; o=p.info['plug'][2,3]-p.info['H'] if p is not None and p.info.get('kind')=='connector' else 0; q,a,u=pt(T,(0,0,o)),vec(T,(0,0,1)),vec(T,(0,1,0))
        P=P+[q+a*l,q] if k else [q,q+a*l]+P; U[k]=u; E[k]=s
    return P,(tuple(U) if U[1] is not None else U[0]),E
def wire(path,D=2.5,color='red',ends=(None,None),r=None,up=None,n=None):
    """одиночный провод Ø D по точкам path (скругление r, по умолчанию 4D). ends — наконечники начала и конца: 'ring6','fork5','spade','spade_m','pin','bare','cap','boot','bat+','relay','c2' или Part; крайние точки path — ось отверстия/кончик наконечника.
    up — куда смотрит «верх» (ось болта наконечника): вектор или пара для начала и конца. Конец (обозначение, рамка[, подвод]) — точно по рамке прибора или болта, см. harness"""
    ends=(ends,ends) if isinstance(ends,(str,Part)) else (None,None) if ends is None else (None,ends) if _framed(ends) else ends; path,up,ends=_aim(path,ends,D,up)
    b=_B('Провод'); C=Curve(path,4*D if r is None else r,up); m=color if color in MATS else clr(color,'wire'); lo=[]; E=[]
    for k,e in enumerate(ends):
        if e is None: E.append((0.,(0.,0.))); continue
        p,back,at=_end(e,D); T=C.out(k); b.put(p,T,_endn(e),vec(T,(0,0,1))*(22+3*D)); lo+=[(tf(x,T),y) for x,y in (p.low or [])]; back=min(back,C.L*.45); o=at[0]; E.append((back,(o[0]*(1 if k else -1),o[1])))
    P=C.strand(E[0][0],C.L-E[1][0],E[0][1],E[1][1],6*D+8,6*D+8); b(m,_rope(P,D/2,n or (8 if D<5 else 12)))
    return b.part(low=lo+[(_rope(P,D/2,5),m)],kind='wire',L=round(C.L,1),D=D)
def power_cable(path,D=11,ends=('bat+','ring10'),color='black',r=None,up=None):
    """силовой провод (АКБ, стартер, «масса») Ø D с наконечниками: концы path — оси отверстий наконечников (как в wire). «:red» после имени — цветная трубка: 'ring10:red'"""
    return wire(path,D,color,ends,2.6*D if r is None else r,up)
@lru_cache(256)
def _taped(L,D,p,t,n):
    """прямой ствол Ø D, обмотанный лентой: винтовая ступенька шагом p, высотой t; вдоль Z 0..L"""
    K=n*(int(math.ceil(L/p))+3); q=np.arange(K+1); a=2*pi*q/n; z=p*q/n-1.5*p; c,s_=np.cos(a),np.sin(a); r0,r1=D/2-t,D/2; e=.07*p
    V=np.vstack([np.stack([r1*c,r1*s_,z],1),np.stack([r0*c,r0*s_,z+e],1),[[0,0,z[0]-.01],[0,0,z[-1]+e+.01]]]); C=K+1; cb=2*C; ct=cb+1; i=np.arange(K); F=[np.stack([i,i+1,C+i+1],1),np.stack([i,C+i+1,C+i],1)]; i=np.arange(K-n); F+=[np.stack([C+i,C+i+1,i+1+n],1),np.stack([C+i,i+1+n,i+n],1)]
    lo=np.r_[np.arange(n,-1,-1),C]; up=np.r_[np.arange(C+K-n,C+K+1),K]; F+=[np.stack([np.full(len(lo),cb),lo,np.roll(lo,-1)],1),np.stack([np.full(len(up),ct),up,np.roll(up,-1)],1)]
    return mesh_solid(V,np.vstack(F),'изолента')^cyl(D+2,L,n=8)
def _wrap(C,s,l,r0,r1,n=10,k=None):
    """бандаж изолентой длиной l вокруг ствола C в точке s: радиус r0 на краях → r1 в середине; повторяет изгиб"""
    k=.6/l if k is None else k; q=np.clip(s+l*np.array([-.5,-.5+k,0,.5-k,.5]),0,C.L); q=q[np.r_[True,np.diff(q)>.05]]; p,t,g=C.at(q); R=np.full(len(q),r1); R[0]=R[-1]=r0; return _rope(p,R,n,fr=(t,g,np.cross(t,g)))
def _pack(n,D,w):
    """места n проводов Ø w в круге Ø D (по углу)"""
    if n<=1: return [(0.,0.)]
    r=min(max((D-w)/2,.1),w*.52/math.sin(pi/n)) if n<=6 else (D-w)/2; k=n if n<=6 else n-1; L=[(r*math.cos(2*pi*i/k+.4),r*math.sin(2*pi*i/k+.4)) for i in range(k)]; return L if n<=6 else L+[(0.,0.)]
def _match(S,A):
    """соответствие проводов и гнёзд без перехлёста: по углу (или по X для одного ряда)"""
    one=max(a[1] for a in A)-min(a[1] for a in A)<.5; key=(lambda q:q[0]) if one else (lambda q:math.atan2(q[1],q[0])); i=sorted(range(len(S)),key=lambda k:key(S[k])); j=sorted(range(len(A)),key=lambda k:key(A[k])); return [(S[a],A[b],b) for a,b in zip(i,j)]
def harness(branches,ends=None,wrap='auto',fan=None,colors=WIRES,mat='pvc_tape',band=None,r=None,up=None,seed=0):
    """жгут проводов. branches=[(точки,D[,конец[,начало]]),…]: первая — ствол, у ответвлений первая точка лежит на стволе (выход сглаживается, стык обмотан). D≤3,2 — одиночный цветной провод.
    Конец (обозначение, рамка[, подвод]) сам дописывает подход и точно втыкает колодку: рамка = T@прибор.info['plug'] (для ring/fork — рамка болта: Z по болту, провод уходит по X).
    Концы (или ends={номер ветви:конец | (начало,конец)}): None — заделка лентой; 'c6','c8x2m','c3s' — колодка (n, ряды, m — штыревая, s — мелкая), 'relay'; 'fan4' — веер зачищенных проводов; '4*spade','3*ring6' — веер с наконечниками; 'ring8','spade' — один провод; Part.
    Последняя точка ветви — самый край разъёма/наконечника. wrap: 'tape' спиральная изолента | 'tube' гладкая трубка с бандажами | 'bare' голый пучок с бандажами | 'gofra' | 'auto' (до ~2,5 м — tape). fan — длина расплетки, band — шаг бандажей"""
    rng=np.random.default_rng(seed); b=_B('Обмотка'); lo=_One(''); prev=[]; tot=0; info=dict(ends=[]); Cs=[]; taped=False
    for i,q in enumerate(branches):
        q=tuple(q); D=float(q[1] or 8); e1=q[2] if len(q)>2 else None; e0=q[3] if len(q)>3 else None
        if ends is not None and (i in ends if isinstance(ends,dict) else i<len(ends)):
            v=ends[i]; e0,e1=(v if isinstance(v,(tuple,list)) and not _framed(v) else (e0,v))
        P,up_,(e0,e1)=_aim(q[0],(e0,e1),D if D<=3.2 else min(2.7,max(1.7,D*.3)),up); P=np.asarray(P,float); rr=(4*D if D<=3.2 else max(2.2*D,14)) if r is None else r; joint=None
        if prev and i:   # выход из ближайшей из уже построенных ветвей — по касательной
            best=None
            for C0,D0 in prev:
                S=np.linspace(0,C0.L,max(8,int(C0.L/6))); p,t,_=C0.at(S); d=np.linalg.norm(p-P[0],axis=1); k=int(d.argmin())
                if best is None or d[k]<best[0]: best=(d[k],C0,D0,S[k],t[k])
            d,C0,D0,s0,t=best
            if d<max(D0,D)*1.5+8 and len(P)>1:
                v=P[1]-P[0]; l=np.linalg.norm(v); sg=1 if np.dot(t,v)>=0 else -1; back=min(2.2*D0+D,.4*l,(s0 if sg>0 else C0.L-s0)); a=C0.at(s0-sg*back)[0][0]; m=C0.at(s0-sg*back*.35)[0][0]; P=np.vstack([a,m,P[0]+v/l*min(.25*l,1.3*D0+D)+0*t,P[1:]]) if back>1 else P; joint=(C0,s0-sg*back*.55,D0,back)
        C=Curve(P,rr,up_); prev.append((C,D)); Cs.append(C); tot+=C.L; solo=D<=3.2; off={}; dw=D if solo else min(2.7,max(1.7,D*.3)); s0,s1=0.,C.L; nw=max(2,min(8,int(round(.62*(D/dw)**2)))) if not solo else 1
        for k,e in((0,e0),(1,e1)):
            if e is None: continue
            T=C.out(k); sg=1 if k else -1
            q=re.fullmatch(r'(?:fan(\d+)|(\d+)\*(.+))',e) if isinstance(e,str) else None
            if q:   # веер отдельных концов
                m=int(q[1] or q[2]); u=q[3] or 'bare'; Lf=fan or min(max(38,3*D+7*m),.5*C.L); p,bk,at=_end(u,dw); A=C.L-Lf if k else Lf; W=p.bbox(); pit=max(3.2*dw,W[1][0]-W[0][0]+1.5); S=_pack(m,max(D-1,2*dw),dw)
                for j,(a,g,idx) in enumerate(_match(S,[((h-(m-1)/2)*pit,0.) for h in range(m)])):
                    short=(idx%2)*min(9,Lf*.18)+rng.uniform(0,3); ang=math.degrees(math.atan2(g[0]*.55,Lf)); Te=T@Tr(g[0],rng.uniform(-1,1)*dw,-short)@Ry(ang); b.put(p,Te,_endn(u),vec(T,(0,0,1))*40)
                    e_=pt(Te,(at[0][0],at[0][1],-bk)); d_=vec(Te,(0,0,1)); st=pt(T,(a[0]*(1 if k else 1),a[1],-Lf-4)); L=np.linalg.norm(e_-st); c1=st+vec(T,(0,0,1))*L*.45; c2=e_-d_*L*.35; u_=np.linspace(0,1,7)[:,None]
                    X=(1-u_)**3*st+3*(1-u_)**2*u_*c1+3*(1-u_)*u_**2*c2+u_**3*e_; mc=colors[(idx+i)%len(colors)]; b.p('Провод',vec(T,(0,0,1))*14,3)(mc,_rope(X,dw/2,7)); lo(mc,_rope(X[::3],dw/2,4))
                s0,s1=(s0,A) if k else (A,s1); info['ends'].append(T); continue
            p,bk,at=_end(e,dw if not(isinstance(e,str) and re.match('ring|fork|spade|pin|bat|cap|boot|bare',e)) or solo else (D if D<=5 or re.match('bat',str(e)) else dw)); b.put(p,T,_endn(e),vec(T,(0,0,1))*(60 if not solo else 22+3*D)); info['ends'].append(T)
            for x,y in (p.low or p.bodies): lo(y,tf(x,T))
            if solo:
                if k: s1=C.L-bk
                else: s0=bk
                off[k]=at[0]; continue
            Wm=max([abs(a[0]) for a in at]+[0]); Lf=(fan or max(26,min(75,.55*Wm+16+1.5*D)))+bk; Lf=min(Lf,.62*C.L); A=C.L-Lf if k else Lf; E=C.L-bk if k else bk; w=min(dw,p.info.get('dw',dw)); S=_pack(len(at),max(D-1,2*w) if len(at)<9 else D,w)
            for a,g,idx in _match(S,at):
                B=rng.uniform(-1,1,2)*min(4.5,.09*Lf); X=C.strand(A-4,E+min(4,bk*.18),(a[0],a[1]),(g[0],g[1]),Lf*.5,Lf*.8,B) if k else C.strand(E-min(4,bk*.18),A+4,(-g[0],g[1]),(-a[0],a[1]),Lf*.8,Lf*.5,B)
                mc=colors[(idx+i)%len(colors)]; b.p('Провод',vec(T,(0,0,1))*14,3)(mc,_rope(X,w/2,7)); lo(mc,_rope(X[::4] if len(X)>8 else X,w/2,4))
            s0,s1=(s0,A) if k else (A,s1)
        if solo:
            o0=off.get(0,(0,0)); X=C.strand(s0,s1,(-o0[0],o0[1]),off.get(1,(0,0)),6*D+8,6*D+8); mc=colors[i%len(colors)]; b.p('Провод',(0,0,0),3)(mc,_rope(X,D/2,8)); lo(mc,_rope(X,D/2,4))
        else:
            Ls=s1-s0; pw=min(22,max(9,1.15*D)); n=10 if D<16 else 12; w_=wrap if wrap!='auto' else ('tape' if sum(float(np.linalg.norm(np.diff(np.asarray(z[0],float),axis=0),axis=1).sum()) for z in branches)<2600 else 'tube')
            X=C.strand(s0,s1); lo(mat,_rope(X,D/2,5)); band_=lambda s,l: b.p('Бандаж',C.at(s)[2][0]*(1.2*D+12),-5)(mat,_wrap(C,s,l,D/2+.5,D/2+1.,n))
            if w_=='tape' and Ls>pw:
                st=_taped(round(Ls,2),D,round(pw,2),max(.35,.045*D),n)
                b(mat,st.warp_batch(lambda V: (lambda p,t,m: p+np.cross(m,t)*V[:,:1]+m*V[:,1:2])(*C.at(V[:,2]+s0))))
            elif w_=='bare':
                m=nw+2; S=_pack(m,D,min(dw,D*.36)); Q=C.knots(s0,s1,45)
                p,t,g=C.at(Q); x=np.cross(g,t)
                for j,(u,v) in enumerate(S): th=(Q-s0)/260*2*pi*.6; cu,su=np.cos(th),np.sin(th); b.p('Провод',(0,0,0),3)(colors[(j+i)%len(colors)],_rope(p+x*(u*cu-v*su)[:,None]+g*(u*su+v*cu)[:,None],min(dw,D*.36)/2,6))
            elif w_=='gofra':
                pg=max(3.5,.32*D); m=max(2,int(Ls/pg)); Z=np.linspace(s0,s1,2*m+1); p,t,g=C.at(Z); b.p('Гофротрубка',(0,0,0),1)('plastic_black' if mat=='pvc_tape' else mat,_rope(p,np.where(np.arange(2*m+1)%2,D/2,D/2-.07*D-.3),n,fr=(t,g,np.cross(t,g))))
            else: b.p('Трубка',(0,0,0),1)('hose' if mat=='pvc_tape' else mat,_rope(X,D/2,n))
            bs=band or (170 if w_=='bare' else 260); m=int(Ls//bs); Z=[] if w_ in('tape','gofra') else [s0+(Ls-bs*(m-1))/2+bs*j for j in range(m)] if m else []
            Z=[(z,18) for z in Z]+([(s0+7,14)] if s0>0 or e0 is None else [])+([(s1-7,14)] if Ls>30 else []); taped|=w_=='tape'
            for z,l in Z: b(mat,_wrap(C,z,l,D/2+.5,D/2+1.,n)) if w_=='tape' else band_(z,l)
        if joint:
            C0,sj,D0,bk=joint
            if D0>3.2: l=20 if solo else min(bk*1.2+10,44); (b if taped else b.p('Бандаж',C0.at(sj)[2][0]*(1.2*D0+12),-5))(mat,_wrap(C0,sj,l,D0/2+.4,(D0+min(D,D0)*.5)/2+.6,10,.27))
    info['L']=round(tot,1); info['curves']=Cs
    return b.part(low=[(union(v),m) for m,v in lo.d.items() if v],kind='harness',**info)
# ═════════════ реле и предохранители ═════════════
def _ear(w,h,d,t=1.5,x=0):
    """ушко крепления в плоскости XZ (толщина t по +Y от y=0): ширина w, от z=0 до z=h, отверстие Ø d у скруглённого верха → (Manifold, z отверстия)"""
    r=w/2; z=h-r; s=ext(box2(w,h-r,(x,(h-r)/2))+circ2(w,(x,z))-circ2(d,(x,z),12),t,-t); return on('xz',s),z
box2=lambda w,h,c=(0,0): rect2(w,h,0,c)
def relay(pins=5,w=30,d=30,h=27,ear=1,color='black',label='90.3747\n12V 30A',layout=None,blade=6.3,hole=6.4):
    """реле автомобильное (90.3747, 738.3747): корпус z=0..h, выводы-ножи вниз (−Z) по схеме 30/85/86/87/87a, металлический кронштейн на стороне −Y с ушком выше крышки.
    pins 4|5|8 или layout=[(x,y,поворот)]; ear — число ушек (0..2). info: mount — рамка отверстия на тыльной плоскости ушка (+Z к головке винта), h — толщина ушка, plug — рамка плоскости выводов"""
    b=_B('Основание'); m=clr(color); A=layout or {4:[q for i,q in enumerate(RELAY5) if i!=1],5:RELAY5,8:[(x,y,0) for y in(12.6,4.2,-4.2,-12.6) for x in(-9.5,9.5)]}.get(pins)
    if A is None: A=[((i-(pins-1)/2)*min(9,(w-4)/pins),0,90) for i in range(pins)]
    b(m,rbox(w,d,3.3,2.2)); hk_=(h-5.4)*.62; eK=1.42*h+hk_+22; K=b.p('Кожух',(0,0,eK))(m,rbox(w-1.2,d-1.2,h-3.2,2.6,(0,0,3.2),c=1.0)-rbox(w-4.2,d-4.2,h-5.2,1.6,(0,0,3.1)));
    dk=min(w,d)*.44; hk=hk_; b.p('Катушка',(0,0,h*.42),1)('copper_wire',tube(dk,dk*.42,hk-1.6,4.4,n=18))('plastic_white',tube(dk+2,dk*.42,.9,3.5,n=16),tube(dk+2,dk*.42,.9,2.7+hk,n=16))
    b.p('Магнитопровод с якорем',(0,0,h*.42+hk+8))('steel_dark',cyl(dk*.4,hk+.6,3.5,n=12),box(dk*.8,1.4,hk+1.8,(0,dk*.5+1.9,3.5)),box(dk*.8,dk+3,1.2,(0,1,hk+4.3)))
    B=tf(_blade(blade,11,.8),Rx(180)); b.e('Вывод',(0,0,-18))('zinc_white',[tf(B,Tr(x,y,.2)@Rz(a)) for x,y,a in A])
    H={}; t=1.5
    if ear:
        xs=[0] if ear==1 else [-w*.3,w*.3]; y0=-d/2-.2; we=15 if ear==1 else 13; s=box(we if ear==1 else w*.86,d*.55,t,(0,y0,h-.05),'cll')
        for x in xs: e,z=_ear(we,20,hole,t,x); s=s+tf(e,Tr(0,y0+t,h-.05)); H.setdefault('at',[]).append(frame((x,y0,h+z-.05),(0,1,0),(1,0,0)))
        b.p('Скоба',(0,0,eK+16))('zinc',s.trim_by_plane((0,0,1),h)); b.p('Винт',(0,0,eK+32))('zinc',_scr(4,0,False).translate((0,y0+d*.36,h+t-.05)))
    if label: L=label_fit(label,w*.72,min(h*.42,4.1*(1+label.count('\n')*1.5))); K('label',relief(L,frame((0,d/2-.6,h*.5),(0,1,0),(-1,0,0)),.2))
    return b.part(low=[(box(w,d,h),m)]+([(box(15,t,20,(0,-d/2,h),'cll'),'zinc')] if ear else []),kind='relay',h=t,plug=frame((0,0,0),(0,0,-1),(-1,0,0)),pins=[(x,y,a) for x,y,a in A],**({'mount':H['at'][0],'at':H['at']} if H else {}))
def flasher(label='РС950К\n12В',w=46,d=40,h=52,color='black'):
    """реле-прерыватель указателей поворота (РС950К): корпус с 8 выводами в два столбца, рёбра на крышке, два ушка; оси как у relay"""
    p=relay(8,w,d,h,2,color,None); s=union([box(1.6,1.2,h-16,(x,d/2-.7,8),'cll') for x in np.linspace(-w*.36,w*.36,6)]); L=label_fit(label,w*.62,9); 
    k=next(m for _,m in p.bodies if m.sub=='Кожух'); s=diff(s,[b for b,m in p.bodies if m.sub=='Скоба']); q=p.tf(np.eye(4)); q.bodies=[(b+s if m==k and m.gid==k.gid else b,m) for b,m in p.bodies]+[(relief(L,frame((0,-d/2+.6,h*.48),(0,-1,0),(1,0,0)),.2),core.SM('label',k.sub,k.ex,k.gid))]; return q
_AMP={3:'white',5:'orange',7.5:'brown',8:'white',10:'red',15:'blue',16:'red',20:'yellow',25:'white',30:'green',40:'orange',60:'yellow'}
def fuse_link(kind='blade',amp=15,L=None,n=12):
    """предохранитель. 'blade' — флажковый: ножи вниз от z=0, цвет по номиналу, цифры сверху; 'cyl' — цилиндрический (ПР119) вдоль Z, 0..25; 'strip' — плавкая вставка-пластина 60 А плашмя вдоль X, низ z=0. (n — граней у цилиндрического)"""
    b=_B(); c=clr(_AMP.get(amp,'blue'))
    if kind=='blade':
        b(c,rbox(19,5,9.5,1,(0,0,1.8)),box(15.6,3.6,2,(0,0,0)),box(19,3.4,2,(0,0,11.2))); T=tf(_blade(5.2,9.5,.65,False),Rx(180)); b.p('Вставка',(0,0,-14))('zinc_white',T.translate((7,0,.2)),T.translate((-7,0,.2))); b('label',relief(label_fit(amp,7,2.9),Tr(0,0,13.2),.15)); return b.part(low=[(box(19,5,13),c)],kind='fuse',h=13.2)
    if kind=='cyl':
        L=L or 25; b(c,cyl(5.2,L-5,2.5,n=n)); k=rev([(0,0),(1,0),(3.1,2.2),(3.1,4.4),(0,4.4)],n); b.p('Вставка',(0,14,0))('zinc_white',k,tf(k,Tr(0,0,L)@Rx(180)),box(1.6,.5,L-6,(0,2.75,3))); return b.part(low=[(cyl(5.4,L,n=6),c)],kind='fuse',h=L)
    L=L or 42; s=slot2(L,12)-circ2(5.4,(L/2-6,0),10)-circ2(5.4,(6-L/2,0),10)-box2(12,4.2,(0,5.2))-box2(12,4.2,(0,-5.2)); b.name='Плавкая вставка'; b('zinc_white',ext(s,.8)); b('label',relief(label_fit(f'{amp}A',8.4,2.7),Tr(-9.15,0,.8)@Rz(90),.15)); return b.part(low=[(box(L-6,11,.8),'zinc_white')],kind='fuse',h=.8)
def fuse_box(n=10,kind='cyl',amps=None,rows=1,cover=None,color='black',label=None):
    """блок предохранителей на n вставок (в rows рядов), вдоль X; основание z=0, вставки поперёк (Y), винтовые клеммы по краям, крепёжные ушки на торцах. kind 'cyl' (ПР112) | 'blade' | 'strip' (11.3722).
    amps — номиналы (число или список); cover: None — открыт, 'on' — с прозрачной крышкой, 'only' — одна крышка в тех же осях. info: at — точки крепления, size"""
    m=clr(color); b=_B(); nc=int(math.ceil(n/rows)); px={'cyl':11.,'blade':9.,'strip':20.}[kind]; wy={'cyl':50.,'blade':34.,'strip':62.}[kind]; W=nc*px+8; D=wy*rows+4*(rows>1); hb={'cyl':9.,'blade':14.,'strip':12.}[kind]; hc={'cyl':24.,'blade':34.,'strip':26.}[kind]; at=[(sg*(W/2+6),0,3.) for sg in(-1,1)]
    lid=diff(rbox(W+1,D+1,hc,3,c=1.5)-rbox(W-2,D-2,hc-1.6,2,(0,0,-.01)),[box(6,1,3,(x,sg*(D/2+.3),1)) for x in(-W*.3,W*.3) for sg in(-1,1)]).translate((0,0,2.5))
    if cover=='only': return Part(lid,'lens_clear',low=[(box(W,D,hc,(0,0,2.5)),'lens_clear')],kind='box',h=0)
    e=ext(union2([slot2(W+24,12),rect2(W,D,2)])-circ2(5.4,at[0][:2],12)-circ2(5.4,at[1][:2],12),3); s=[e,rbox(W,D,hb-2.5,2,(0,0,2.5))]; A=(list(amps) if isinstance(amps,(list,tuple)) else [amps or {'cyl':16,'blade':15,'strip':60}[kind]]*n)
    for i in range(n):
        x=(i%nc-(nc-1)/2)*px; y=((rows-1)/2-i//nc)*(wy+2); wall=i%nc<nc-1   # wall — перегородка справа от вставки
        if kind=='cyl':
            b.put(fuse_link('cyl',A[i%len(A)],n=8),Tr(x,y-12.5,hb+6.2)@Rx(-90)@Rz(22.5),'Предохранитель',(0,0,40))
            for sg in(-1,1): b.p('Контакт',(0,0,16))('brass',on('yz',ext(poly2([(sg*12.45,hb-.5),(sg*22.1,hb-.5),(sg*22.1,hb+.85),(sg*13.35,hb+.85),(sg*13.35,hb+9.4),(sg*12.45,hb+9.9)]),7.4,-3.7)).translate((x,y,0))); b.p('Винт',(0,sg*8,28))('zinc',_scr(4,0,n=8).translate((x,y+sg*18.0,hb+.8)))
            if wall: s.append(box(1.2,wy-8,5,(x+px/2,y,hb-.05)))
        elif kind=='blade':
            s.append(rbox(px-1,9,2,.8,(x,y,hb-.1))); b.put(fuse_link('blade',A[i%len(A)]),Tr(x,y,hb+1.95)@Rz(90),'Предохранитель',(0,0,34))
            if wall: s.append(box(1,wy-6,1.6,(x+px/2,y,hb-.1)))
            if rows==1: [b.p('Вывод',(0,sg*14,0))('zinc_white',_bl_x(6.3,8).rotate((0,0,90-90*sg)).translate((x,y+sg*(wy/2+.1),hb*.5))) for sg in(-1,1)]
        else:
            b.put(fuse_link('strip',A[i%len(A)]),Tr(x,y,hb+3)@Rz(-90),'Плавкая вставка',(0,0,26))
            if wall: s.append(box(1.4,wy-6,9,(x+px/2,y,hb-.05)))
            for sg in(-1,1): b.p('Контакт',(0,0,12))('brass',box(12,18,3,(x,y+sg*19.5,hb-.02))); b.e('Винт',(0,0,42))('zinc',_scr(5,0,n=8).translate((x,y+sg*15,hb+3.8)),_scr(5,0,n=8).translate((x,y+sg*24.5,hb+2.95)))
    if label: b('label',relief(label_fit(label,W*.7,5),frame((0,-D/2,hb*.55),(0,-1,0),(1,0,0)),.2))
    b(m,s)
    if cover=='on': b.p('Крышка',(0,0,hc+50))('lens_clear',lid)
    return b.part(low=[(box(W,D,hb)+box(W+24,12,3),m),(box(W-4,D*.5,8,(0,0,hb)),clr(_AMP.get(A[0],'blue')))],kind='box',h=3,at=[Tr(*q) for q in at],size=(W,D,hb))
def union2(L):
    """объединение списка эскизов"""
    return CrossSection.batch_boolean(list(L),OpType.Add)
def _bl_x(w,L,t=.8): return tf(_blade(w,L,t),frame((0,0,0),(0,1,0),(1,0,0)))      # нож вдоль +Y
# ═════════════ выключатели и контрольные лампы ═════════════
def rocker_switch(icon='light',w=26,h=50,state=0,color='black',key=None,icon_color='dial_mark',lamp=None,pins=6,depth=36,ribs=6):
    """клавишный выключатель (82.3709, 77.3709, П150): лицо +Z, верх +Y, плоскость щитка z=0, корпус в −Z. Верхняя половина клавиши рифлёная, нижняя — приподнятый уступ с рельефной пиктограммой icon (см. ICONS; None — пусто).
    state=1 — клавиша нажата вниз; key — цвет клавиши; lamp='green' — глазок подсветки; pins — число выводов. info: cut=(ширина,высота) выреза, plug — рамка выводов"""
    b=_B(); m=clr(color); mk=clr(key) if key else m; wk,hk=w-5.2,h-5.6; q=h/50; y1=hk/2-.3; 
    b(m,rbox(w,h,2.8,4*q,c=.9)-ext(rect2(wk+.9,hk+.9,2.2),10,-1),rbox(w-4,h-4.4,depth,1.5,(0,0,-depth+.2))-rbox(wk+.9,hk+.9,20,1.5,(0,0,-5.5)))
    P=[(-y1,-5),(-y1,1.2),(-y1+1.6,9.3*q),(-y1+3,10.*q),(-3.2*q,5.4),(1.2*q,4.4),(5.5*q,5.)]; a0,a1=(5.8*q,5.1),(y1-1.6,3.3)
    for i in range(ribs): 
        f=lambda u:(a0[0]+(a1[0]-a0[0])*u,a0[1]+(a1[1]-a0[1])*u); p0,p1,p2=f(i/ribs),f((i+.62)/ribs),f((i+.95)/ribs); P+=[p0,(p0[0]+.25,p0[1]+.75),(p1[0]-.2,p1[1]+.65),p1,p2]
    P+=[(y1-.8,2.9),(y1,1.6),(y1,-5)]; K=on('yz',ext(poly2(P),wk,-wk/2))^ext(rect2(wk,2*y1,2.2),40,-10); TK=Tr(0,0,-1)@Rx(-7 if state else 0)@Tr(0,0,1); KL=b.p('Клавиша',(0,0,26),1)(mk,tf(K,TK))
    A,B=np.array(P[3]),np.array(P[4]); c=(A+B)/2; F=TK@frame((0,c[0],c[1]),(0,-(B-A)[1],(B-A)[0]),(1,0,0)); L=float(np.linalg.norm(B-A))
    if icon: KL(icon_color,relief(icon2(icon,min(wk-4,L-2.2)),F,.28))
    if lamp: b.p('Светофильтр',(0,0,42),2)(clr(lamp,'lens'),tf(rbox(4.5,2.2,1.6,.5,(0,0,-.8)),TK@frame((0,2.6*q,4.55),(0,-.1,1),(1,0,0))))
    b(m,[on('yz',ext(poly2([(0,0),(1.9,-1.2),(1.9,-3),(0,-11)]),8,-4)).translate((0,h/2-2.3,-.4)),on('yz',ext(poly2([(0,0),(-1.9,-1.2),(-1.9,-3),(0,-11)]),8,-4)).translate((0,-h/2+2.3,-.4))])
    nc=2 if pins>3 else 1; nr=int(math.ceil(pins/nc)); T=tf(_blade(6.3 if nr<4 else 4.8,8.5),Rx(180)); b.e('Вывод',(0,0,-16))('zinc_white',[T.translate(((i%nc-(nc-1)/2)*9.4,((nr-1)/2-i//nc)*min(10,(h-10)/nr),-depth+.4)) for i in range(pins)])
    return b.part(low=[(box(w,h,2.8)+box(w-4,h-4.4,depth,(0,0,-depth)),m),(on('yz',ext(poly2([P[0],P[2],P[4],(y1,3),(y1,-5)]),wk,-wk/2)),mk)],kind='switch',h=0,cut=(w-3.6,h-4),plug=frame((0,0,-depth),(0,0,-1),(-1,0,0)))
def pilot_lamp(color='red',icon=None,shape='sq',size=None,depth=38,icon_color='dial',wires=0):
    """контрольная лампа с патроном: лицо +Z, верх +Y, щиток z=0. shape 'sq' — квадратная 2202.3803 (size 24) с пиктограммой icon на светофильтре; 'round' — круглая с хромированным ободком и гайкой (size 20). wires=L — два провода длиной L вместо ножей"""
    b=_B(); L=clr(color,'lens')
    if shape=='sq':
        s=size or 24; b('plastic_black',rbox(s,s,3,1.6,c=.7)-ext(rect2(s-4.4,s-4.4,1),9,-1),(rbox(s-3,s-3,depth*.62,1,(0,0,-depth*.62+.2))-ext(rect2(s-5.6,s-5.6,.6),depth*.5,-depth*.5))+box(s-3,s-3,1.2,(0,0,-depth*.62))); b.p('Патрон',(0,0,-16))('plastic_black',cyl(13,depth*.38+.1,-depth,c=.8,c2=0,n=16))
        b('plastic_black',[tf(on('yz',ext(poly2([(0,0),(1.8,-1),(1.8,-2.4),(0,-9)]),6,-3)).translate((0,s/2-1.6,-.5)),Rz(a)) for a in(0,180)]); SF=b.p('Светофильтр',(0,0,16),1)(L,rbox(s-4.7,s-4.7,2.4,.9,(0,0,.6),c=.5)); 
        if icon: SF(icon_color,relief(icon2(icon,s-7),Tr(0,0,3.),.22))
        zb=-depth; lo=[(box(s,s,2.8)+box(s-3,s-3,depth*.62,(0,0,-depth*.62)),'plastic_black'),(box(s-5,s-5,.4,(0,0,2.7)),L)]; cut=(s-2.6,s-2.6)
    else:
        s=size or 20; b.p('Ободок',(0,0,12))('chrome',rev([(s*.34,0),(s/2+2.6,0),(s/2+2.9,1),(s/2+2,3.4),(s/2-.4,4.4),(s*.40,3.6),(s*.34,1)])); b.p('Светофильтр',(0,0,26),1)(L,rev([(0,-1),(s*.395,-1),(s*.395,4),(s*.33,6.2),(s*.19,7.8),(0,8.3)],20)); 
        th=tube(s*.86,s*.62,16,-16+.1,n=20)+union([tube(s*.86+.9,s*.8,.8,-3.5-2.1*i,n=20) for i in range(5)]); b('zinc',th); b.p('Гайка',(0,0,-28),-1)('zinc',hexp(round(s*1.2),3.2,0).translate((0,0,-6.2))-cyl(s*.84,9,-8,n=20)); b.p('Патрон',(0,0,-44),-1)('plastic_black',cyl(s*.6,depth-15,-depth,c=1,c2=0,n=16)); zb=-depth; cut=(s*.9,s*.9); lo=[(cyl(s+5.6,3.6,n=16),'chrome'),(cyl(s*.8,4,3.6,s*.4,n=12),L),(cyl(s*.86,depth,-depth,n=10),'plastic_black')]
    if wires: [b.p('Провод',(0,0,-64))(WIRES[k],_rope([(sg*2.6,0,zb+3),(sg*2.6,0,zb-4),(sg*3.6,sg*1.0,zb-wires*.5),(sg*2.4,0,zb-wires)],1.1,7)) for k,sg in((0,-1),(1,1))]
    else: T=tf(_blade(6.3 if shape=='sq' else 4.8,8.5),Rx(180)); b.e('Вывод',(0,0,-30 if shape=='sq' else -58))('zinc_white',T.translate((0,3.2,zb+.3)),T.translate((0,-3.2,zb+.3)))
    return b.part(low=lo,kind='lamp',h=0,cut=cut,plug=frame((0,0,zb),(0,0,-1),(-1,0,0)))
def push_button(D=22,color='red',icon=None,shape='round',bezel='chrome',travel=6,depth=26,nut=True,pins=2,mushroom=False):
    """кнопка: лицо +Z, щиток z=0. D — диаметр кнопки, ободок D+8; shape 'round'|'sq'; icon — пиктограмма/текст; mushroom — «грибок»; сзади резьбовая втулка с гайкой и ножи pins"""
    b=_B(); m=clr(color); R=D/2
    if shape=='round':
        b.p('Ободок',(0,0,28))(bezel if bezel in MATS else clr(bezel),rev([(R+.3,0),(R+4,0),(R+4.2,1),(R+3,3.6),(R+1.2,4.2),(R+.3,3.6)])); k=rev([(0,-4),(R,-4),(R,travel),(R-1,travel+1.3),(R*.5,travel+1.9),(0,travel+2.1)]) if not mushroom else rev([(0,-4),(R*.6,-4),(R*.6,travel),(R*1.25,travel+1),(R*1.35,travel+3),(R*1.2,travel+6),(R*.7,travel+8.2),(0,travel+9)]); zt=travel+(1.75 if not mushroom else 8.4)
        b('plastic_black',cyl(D+1.6,depth*.55,-depth*.55,n=seg(R)),cyl(D*.8,depth*.45+.2,-depth,c=.8,c2=0))
        if nut: b.p('Гайка',(0,0,14),-1)('zinc_white',tube(D+7,D+1,3,-6,c=.5)-union([box(2.4,4,9,(D/2+3.5,0,-8)).rotate((0,0,60*i)) for i in range(6)]))
        cut=(D+2,D+2)
    else:
        b.p('Ободок',(0,0,28))(bezel if bezel in MATS else clr(bezel),rbox(D+6,D+6,3,3,c=.8)-ext(rect2(D+.6,D+.6,1.6),9,-1)); k=rbox(D,D,travel+5,1.5,(0,0,-4),c=1.2); zt=travel+1; b('plastic_black',rbox(D+1,D+1,depth*.6,1.5,(0,0,-depth*.6)),box(D*.7,D*.7,depth*.4+.2,(0,0,-depth))); cut=(D+2,D+2)
    KN=b.p('Кнопка',(0,0,46),1)(m,k)
    if icon: KN('dial_mark' if color not in('white','clear') else 'dial',relief(icon2(icon,D*.62),Tr(0,0,zt),.35,.5))
    T=tf(_blade(6.3 if D>14 else 2.8,8),Rx(180)); b.e('Вывод',(0,0,-14))('zinc_white',[T.translate((0,(i-(pins-1)/2)*min(8,D*.36),-depth+.3)) for i in range(pins)])
    return b.part(low=[(cyl(D+8,4,n=14) if shape=='round' else box(D+6,D+6,3),bezel if bezel in MATS else clr(bezel)),(cyl(D,travel+1,n=12),m),(cyl(D,depth,-depth,n=10),'plastic_black')],kind='switch',h=0,cut=cut,plug=frame((0,0,-depth),(0,0,-1),(-1,0,0)))
def knob_switch(D=21,icon='hazard',color='plastic_black',icon_color='label_red',collar=34,h=25,depth=36,pins=8):
    """выключатель с круглой ручкой-вытяжкой (249.3710 — аварийная сигнализация): лицо +Z, щиток z=0; ступенчатый воротник Ø collar, рифлёная ручка Ø D высотой h с пиктограммой, сзади резьбовая шейка с гайкой, корпус и ножи"""
    b=_B(); R=D/2; Rc=collar/2; m=clr(color); n=24; b.p('Воротник',(0,0,40))('plastic_black',rev([(R+.5,0),(Rc,0),(Rc,1.8),(Rc-1.2,3),(Rc-3.4,3.4),(Rc-3.6,6),(Rc-4.4,6.8),(R+.5,6.8)],30))
    star=CrossSection([[((R if i%2 else R*.93)*math.cos(2*pi*i/(2*n)),(R if i%2 else R*.93)*math.sin(2*pi*i/(2*n))) for i in range(2*n)]]); KN=b.p('Ручка',(0,0,72),1)(m,ext(star,h-11.6,10),rev([(0,-4),(R*.74,-4),(R*.74,9),(R*.92,10.2),(0,10.2)],22),rev([(0,h-1.8),(R*.97,h-1.8),(R*.97,h-1.2),(R*.86,h),(0,h)],28)); KN(icon_color,relief(icon2(icon,D*.68),Tr(0,0,h),.3,.5))
    b.p('Втулка резьбовая',(0,0,14),1)('zinc_white',_thr(18,0,13,1.5).translate((0,0,-13))); b.p('Гайка',(0,0,27))('zinc_white',(hexp(24,3.4)-cyl(17.4,9,-3,n=16)).translate((0,0,-7))); b('plastic_black',rbox(30,28,depth-12.4,2.5,(0,0,-depth),c=1.2)); k=(pins+1)//2; pt_=min(9,27/k); T=tf(_blade(6.3 if pt_>7.6 else 4.8 if pt_>5.8 else 2.8,8.5),Rx(180)); b.e('Вывод',(0,0,-16))('brass',[T.translate(((i//2-(k-1)/2)*pt_,7*(1 if i%2 else -1),-depth+.3)) for i in range(pins)])
    return b.part(low=[(cyl(collar,5,n=14)+cyl(D,h,n=12)+cyl(16,14,-13,n=8)+box(30,28,depth-12,(0,0,-depth)),'plastic_black')],kind='switch',h=0,cut=(18.4,18.4),plug=frame((0,0,-depth),(0,0,-1),(-1,0,0)))
def toggle_switch(angle=18,pins=3,L=17):
    """тумблер с металлическим рычажком: щиток z=0, рычаг в +Z (наклон angle° к +Y), корпус в −Z"""
    b=_B(); b.p('Втулка резьбовая',(0,0,14),1)('zinc_white',cyl(11.4,8.5,-3,n=20)-cyl(7.5,8,2,n=16)); b.p('Гайка',(0,0,28))('zinc_white',hexp(14,2.6)-cyl(11.4,8,-3,n=20)); b.p('Рычажок',(0,0,40))('chrome',tf(rev([(0,-2),(2,-2),(1.7,2),(2.6,L-3.5),(2.9,L-1.6),(2,L-.2),(0,L)],14),Tr(0,0,4)@Rx(-angle)),cyl(8,2,3.2,n=14)); b('plastic_black',rbox(15,28,17,1.2,(0,0,-20))); b.p('Скоба',(0,0,7))('zinc_white',box(15.6,29,1.2,(0,0,-3.0))); b.e('Вывод',(0,0,-14))('zinc_white',[tf(_blade(4.8,8),Tr(0,(i-(pins-1)/2)*9,-19.8)@Rx(180)) for i in range(pins)]); return b.part(low=[(box(15,28,20,(0,0,-20)),'plastic_black'),(cyl(12,6,n=8)+cyl(5,L+3,n=6),'chrome')],kind='switch',h=0,cut=(12.4,12.4))
def ignition_switch(D=24,key=True,depth=62):
    """выключатель зажигания (1902.3704): лицо +Z, щиток z=0; кольцо, личинка с прорезью, корпус с ножами назад; key=True — ключ вставлен"""
    b=_B(); R=D/2; b.p('Кольцо',(0,0,24))('chrome',rev([(R*.62,-2),(R+.5,-2),(R+.5,0),(R+3.4,0),(R+3.6,1.4),(R+2.4,4.4),(R,5.4),(R*.68,4.8),(R*.62,3.4)])); b.p('Личинка',(0,0,44),1)('zinc_white',cyl(D*.6,7,-3,c2=.5)-box(1.9,D*.42,4,(0,0,2))); b('zinc_white',cyl(D+1,24,-26)); b.p('Гайка',(0,0,12),-1)('zinc_white',tube(D+9,D,4,-7,c=.6,n=6)); b.p('Контактная группа',(0,0,-18))('plastic_black',cyl(D+9,depth-28,-depth+2,c=1.5,c2=.8),box(8,D+15,14,(0,0,-depth+8)),cyl(D+3,3,-depth,c=.8,c2=0))
    T=tf(_blade(6.3,8.5),Rx(180)); b.e('Вывод',(0,0,-34))('zinc_white',[T.rotate((0,0,60*i)).translate(((D*.36)*math.cos(math.radians(60*i+90)),(D*.36)*math.sin(math.radians(60*i+90)),-depth+.3)) for i in range(6)],T.translate((0,0,-depth+.3)))
    if key: b.p('Ключ',(0,0,66))('steel_bright',box(1.6,8,16,(0,0,1.5)),on('yz',ext(rect2(20,16,6,(0,24))-circ2(5,(0,28)),1.6,-.8)))('plastic_black',on('yz',ext(rect2(24,19,7,(0,25))-circ2(5.4,(0,28.5)),4.2,-2.1)))
    return b.part(low=[(cyl(D+7,4.5,n=14),'chrome'),(cyl(D+7,depth,-depth,n=10),'plastic_black')]+([(box(4,24,20,(0,0,15)),'plastic_black')] if key else []),kind='switch',h=0,cut=(D+1.4,D+1.4),plug=frame((0,0,-depth),(0,0,-1),(-1,0,0)))
def micro_switch(lever=True,roller=True,w=28,d=10.3,h=16):
    """микропереключатель (МП110): корпус z=0..h, кнопка вверх, два отверстия вдоль Y, выводы вниз; lever/roller — рычаг с роликом"""
    b=_B(); s=rbox(w,d,h,.8); A=[(-w/2+3.2,3.2),(w/2-3.2,3.2)] if h<14 else [(-w/2+3,h-3.2),(w/2-3,3.2)]; s=s-union([tf(cyl(3.1,40,-20,n=10),Tr(x,0,z)@Rx(90)) for x,z in A])-box(w+2,.5,.5,(0,-d/2,h*.62)); b('plastic_black',s); b.p('Кнопка',(0,0,9))('plastic_red',cyl(3,3,h-.6,c2=.6,c=0,n=10).translate((-w*.17,0,0)))
    b.e('Вывод',(0,0,-10))('zinc_white',[tf(_blade(4.8,7,.6,True),Tr(x,0,.2)@Rx(180)@Rz(90)) for x in(-w*.36,0,w*.36)])
    if lever:
        P=[(w*.36,h-.2),(w*.36,h+1.6),(w*.30,h+2.3),(-w*.42,h+4.4)]; RL=b.p('Рычаг',(0,0,20))('zinc_white',on('xz',ext(strip2(P,.5),d*.42,-d*.21)))
        if roller: b.p('Ролик',(0,0,34))('nylon',tf(cyl(5,3.4,-1.7,n=14),Tr(-w*.42,0,h+6.4)@Rx(90))); b.p('Ось ролика',(0,-14,34),1)('zinc_white',tf(cyl(1.6,6,-3,n=8),Tr(-w*.42,0,h+6.4)@Rx(90))); RL('zinc_white',[box(4,.5,4.2,(-w*.42,sg*2.4,h+3.6)) for sg in(-1,1)],box(4,5,.5,(-w*.42,0,h+3.9)))
    return b.part(low=[(box(w,d,h),'plastic_black')],kind='switch',h=d,at=[frame((x,-d/2,z),(0,-1,0),(1,0,0)) for x,z in A])
def foot_switch(w=62,l=36,depth=34,terminals=3):
    """ножной переключатель света (П53-АБ): фланец на полу z=0 (длина w по X, два отверстия Ø6,5), кнопка с резиновым колпачком вверх, корпус и винтовые выводы вниз. info: at — рамки крепления"""
    b=_B(w=1); A=[(sg*(w/2-7),0,2.5) for sg in(-1,1)]; b('zinc_white',ext(hull2([circ2(14,(x,0),14) for x,_,_ in A]+[rect2(w*.6,l,4)])-circ2(6.5,A[0][:2],12)-circ2(6.5,A[1][:2],12),2.5),rbox(w*.58,l-2,depth*.7,3,(0,0,-depth*.7+.2)),tube(22,15,9,2.3,c=1,n=22)); b.p('Шток',(0,0,22))('steel_bright',cyl(14.4,12,3,c=0,n=16)); b.p('Колпачок',(0,0,44))('rubber',rev([(0,13),(12,13),(13.5,14.5),(13.5,18),(11.5,20),(0,20.6)],22),tube(24,15,3,10,n=20))
    b.p('Изолятор',(0,0,-14))('plastic_black',rbox(w*.54,l-6,5,2,(0,0,-depth*.7-4.6))); b.e('Вывод',(0,0,-28))('brass',[cyl(6,9,-depth-.0,c=.5,c2=0,n=10).translate((x,0,0)) for x in np.linspace(-w*.18,w*.18,terminals)]); b.e('Винт',(0,0,-42))('zinc',[_scr(3.5,0,n=8).rotate((180,0,0)).translate((x,0,-depth)) for x in np.linspace(-w*.18,w*.18,terminals)])
    return b.part(low=[(box(w,l*.8,2.5)+box(w*.58,l,depth,(0,0,-depth)),'zinc_white'),(cyl(27,20,2,n=10),'rubber')],kind='switch',h=2.5,at=[Tr(*p) for p in A],plug=frame((0,0,-depth),(0,0,-1),(-1,0,0)))
def stalk_switch(Dc=42,L=150,side='l',icon='turn',icon_r='beam_high',tail=0,color='black'):
    """подрулевой переключатель: ось колонки Z в (0,0), корпус z=0..38 с хомутом на трубу Ø Dc, рычаг вбок: side 'l' (−X), 'r' (+X), 'lr' — два; рычаг слегка поднят (+Z), на лопатке пиктограмма. tail=L — жгутик с колодкой 'c8' вниз (рамка info['plug'])"""
    b=_B(); m=clr(color); Do=Dc+16; H=38; s=cyl(Do,H,c=1.5)
    for sg in [{'l':-1,'r':1}[q] for q in side]: s=s+rbox(26,34,H-6,4,(sg*(Do/2+4),0,3),c=2)
    s=s+box(18,15,16,(0,-Do/2-2,H/2),'ccc')-cyl(Dc,H*3,-H)-box(2.2,40,H*3,(0,-Do/2,-H)); b(m,s-tf(cyl(5.4,60,-30,n=10),Tr(0,-Do/2-4,H/2)@Ry(90))); S=fast.head('pan',5,drive='slot')[0]; b.p('Винт',(30,0,0),1)('zinc',tf(S,Tr(9,-Do/2-4,H/2)@Ry(90)),tf(cyl(5,19,-1,n=10),Tr(-9,-Do/2-4,H/2)@Ry(90))); b.p('Гайка',(-18,0,0))('zinc',tf(hexp(8,4),Tr(-9,-Do/2-4,H/2)@Ry(-90)))
    for k,q in enumerate(side):
        sg={'l':-1,'r':1}[q]; x0=Do/2+15; W=lambda x,z:(sg*x,0,z); P=round_path([W(x0-6,H/2),W(x0+8,H/2+1),W(x0+.42*L,H/2+18),W(x0+.6*L,H/2+22)],30); b.p('Рычаг',(sg*28,0,0),2)('steel_dark',_rope(P,4,10)); b.p('Чехол рычага',(sg*14,0,0))(m,tf(rev([(0,0),(9,0),(7.5,7),(5,11),(0,11)],16),Tr(sg*(x0-3),0,H/2)@Ry(90*sg)))
        T=frame(W(x0+.52*L,H/2+20.6),(sg*1,0,.12),(0,1,0)); l=.48*L; R=[(5,5),(6,5.4),(8.6,4.6),(9.6,4.2),(9.4,4),(7.6,3.6),(3,2)]; Z=[0,.06*l,.25*l,.6*l,.85*l,.95*l,l]; a=np.linspace(0,2*pi,16,endpoint=False); se=lambda c:np.sign(c)*np.abs(c)**.7
        RK=b.p('Рукоятка',(sg*(.5*L+30),0,.1*L))(m,tf(loft([[(rx*se(math.cos(t)),ry*se(math.sin(t)),z) for t in a] for (rx,ry),z in zip(R,Z)]),T)); ic=icon if k==0 else icon_r
        if ic: F=T@frame((0,sg*4.45,.62*l),(0,sg,.02),(1,0,0)); RK('dial_mark',relief(icon2(ic,13).rotate(-90),F,.3,.7))
    b(m,rbox(24,14,12,2,(0,Do/2+3,-9)))
    inf={}
    if tail: h=harness([([(0,Do/2+3,-8),(0,Do/2+6,-tail*.4),(0,Do/2+3,-tail)],8,'c8')],wrap='tube',band=1e4,up=(0,1,0)); b.put(h,None,'Жгут',(0,0,-24)); inf['plug']=h.info['ends'][0]
    return b.part(low=[(cyl(Do,H,n=16)-cyl(Dc,H*3,-H,n=12),m)]+[(tf(cyl(12,L,n=6),Tr({'l':-1,'r':1}[q]*(Do/2+14),0,H/2+4)@Ry({'l':-80,'r':80}[q])),m) for q in side],kind='switch',h=H,**inf)
def mass_switch(kind='remote',D=62,h=72,label='1302.3737'):
    """выключатель «массы». 'remote' — дистанционный 1302.3737: цилиндр вдоль Z на фланце z=0 с двумя ушками (отверстия вдоль X, info['at']), сверху два силовых болта М10 и ножи управления; 'manual' — ручной ВК318: круглый корпус, кнопка-шток с чехлом, боковые болты"""
    b=_B()
    if kind=='remote':
        a=D/2+9; b('zinc_white',ext(hull2([circ2(20,(a,0)),circ2(20,(-a,0)),circ2(D+4,n=36)])-circ2(8.5,(a,0),14)-circ2(8.5,(-a,0),14),2.5),cyl(D,h-14,0,c=0,c2=2,n=36),torus(D+.4,2.2,h-18,n=36,m=8)); b.p('Крышка',(0,0,24))('plastic_black',cyl(D-5,15,h-14.5,c=0,c2=2,n=32),rbox(5,D-8,15,1,(0,0,h-2)))
        for sg in(-1,1): q=lambda s: s.translate((sg*D*.24,0,0)); b.p('Болт силовой',(0,0,36),1)('copper',q(cyl(10,26,h-1,c2=1,n=14))); b.p('Гайка',(0,0,62))('zinc',q(hexp(17,7,h+.4))); b.p('Шайба',(0,0,72))('zinc',q(cyl(20,2,h+7.4,n=20))); b.p('Гайка',(0,0,84))('zinc',q(hexp(17,8,h+9.4)))
        b.e('Вывод',(0,0,40))('zinc_white',[_blade(6.3,9).translate((x,sy*D*.28,h)) for x in(-7,7) for sy in(1,-1)]); 
        if label: b.p('Табличка',(0,-18,0))('label',ext(rect2(30,16,1),.7).transform((frame((0,-D/2+.45,h*.42),(0,-1,0),(1,0,0)))[:3,:4]))('dial',relief(label_fit(label+'\n12V',25,10),frame((0,-D/2-.2,h*.42),(0,-1,0),(1,0,0)),.2))
        return b.part(low=[(cyl(D,h,n=14)+box(2*a+18,20,2.5),'zinc_white')],kind='switch',h=2.5,at=[Tr(a,0,2.5),Tr(-a,0,2.5)],plus=frame((D*.24,0,h+9.4)),out=frame((-D*.24,0,h+9.4)))
    D=min(D,66); a=D/2+8; b('zinc_white',ext(hull2([circ2(18,(a,0)),circ2(18,(-a,0)),circ2(D,n=36)])-circ2(7,(a,0),14)-circ2(7,(-a,0),14),3),cyl(D-4,26,0,c=0,c2=3)); b.p('Чехол',(0,0,26))('rubber',rev([(0,25.5),(17,25.5),(17,29),(12,31),(13.5,34),(10,37),(11,40),(7.5,43),(0,43)],20)); b.p('Кнопка',(0,0,46))('plastic_red',cyl(17,8,42.5,c=0,c2=2),); b.p('Изолятор',(0,20,0))('plastic_black',box(30,14,16,(0,D/2-2,5),'cll')); b.p('Изолятор',(0,-20,0))('plastic_black',box(30,14,16,(0,-D/2+2,5),'chl'))
    for sg in(-1,1): T=Tr(0,sg*(D/2+11.5),13)@Rx(-90*sg); b.p('Болт силовой',(0,sg*38,0),1)('copper',tf(cyl(10,17,0,c2=1,c=0,n=14),T)); b.p('Гайка',(0,sg*56,0))('zinc',tf(hexp(17,7),T)); b.p('Шайба',(0,sg*68,0))('zinc',tf(cyl(20,2,7,n=18),T))
    return b.part(low=[(cyl(D,26,n=14)+box(2*a+16,18,3),'zinc_white'),(cyl(20,24,26,n=8),'plastic_red')],kind='switch',h=3,at=[Tr(a,0,3),Tr(-a,0,3)],plus=frame((0,D/2+18.5,13),(0,1,0),(1,0,0)),out=frame((0,-D/2-18.5,13),(0,-1,0),(1,0,0)))
def hull2(L):
    """выпуклая оболочка списка эскизов"""
    return CrossSection.batch_hull(L)
# ═════════════ стрелочные приборы ═════════════
def _quads(L):
    """много четырёхугольников одним эскизом: L — [(r0,r1,ширина,угол°)] радиальные риски"""
    P=[]
    for r0,r1,w,a in L: c,s=math.cos(math.radians(a)),math.sin(math.radians(a)); P.append([(r0*c+w/2*s,r0*s-w/2*c),(r1*c+w/2*s,r1*s-w/2*c),(r1*c-w/2*s,r1*s+w/2*c),(r0*c-w/2*s,r0*s+w/2*c)])
    return CrossSection(P,FillRule.NonZero)
def _labels(scale):
    """шкала → (подписи, значения): (v0,v1,шаг) или список подписей"""
    if isinstance(scale,tuple) and len(scale)==3 and not isinstance(scale[0],str):
        v0,v1,st=scale; n=int(round((v1-v0)/st)); V=[v0+st*i for i in range(n+1)]; return [f'{v:g}'.replace('.',',') for v in V],V
    return [str(x) for x in scale],list(range(len(scale)))
def scale2(R,scale,arc=(225,-45),minor=4,hd=None,mid=True,every=1,lw=1.0,over=0):
    """эскиз шкалы: риски и подписи на окружности радиуса R (наружный край рисок). scale — (от,до,шаг) или список подписей; arc — углы начала и конца (против часовой от +X); minor — делений между подписями; over — сколько мелких рисок продолжить за концом шкалы; hd — высота цифр. Возвращает (CrossSection, функция значение→угол)"""
    T,V=_labels(scale); n=len(T)-1; ang=lambda v: arc[0]+(arc[1]-arc[0])*(v-V[0])/(V[-1]-V[0]); k=R/28*lw; Lm=.17*R; Q=[]
    for i in range(n):
        for j in range(1,int(minor)): h=(mid and minor%2==0 and j==minor//2); Q.append((R-Lm*(.8 if h else .55),R,(.75 if h else .5)*k,ang(V[i]+(V[i+1]-V[i])*j/minor)))
    Q+=[(R-Lm*.55,R,.5*k,ang(V[-1]+(V[-1]-V[-2])*(j+1)/minor)) for j in range(over)]+[(R-Lm,R,1.15*k,ang(v)) for v in V]; hd=hd or max(2.6,min(9,.235*R)); C=[_quads(Q)]
    for i,(t,v) in enumerate(zip(T,V)):
        if t and i%every==0: c=label2(t,round(hd,2),sx=.92); b=c.bounds(); a=math.radians(ang(v)); r=R-Lm-1.0*k-abs(math.cos(a))*(b[2]-b[0])/2-abs(math.sin(a))*hd/2; C.append(c.translate((r*math.cos(a),r*math.sin(a))))
    return union2(C),ang
def _hand(b,L,w,a,z,mat='dial_needle',hub=None,tail=.36,ez=24.):
    """стрелка длиной L под углом a° на высоте z с втулкой Ø hub"""
    h_=b.p('Стрелка',(0,0,ez)); s=ext(poly2([(-tail*L,-w*.62),(-tail*L,w*.62),(0,w*.75),(L*.94,w*.2),(L,0),(L*.94,-w*.2),(0,-w*.75)]),max(.5,w*.3)); h_(mat,s.rotate((0,0,a)).translate((0,0,z)))
    h=hub or w*3.6; h_('plastic_black',rev([(0,z-.9),(h/2,z-.9),(h/2,z+w*.55),(h*.36,z+w*.9),(0,z+w*.9)],16)) if hub!=0 else None
def _case(b,D,depth,bezel,glass,studs,pins,bracket,lights,dial):
    """корпус прибора: ободок, стекло, циферблат, стакан, шпильки, скоба, выводы"""
    R=D/2; u=D/60; k=max(.8,min(1.5,D/70)); q=[(R-2.4*k,.4),(R-.2,.4),(R-.2,0),(R+3.4*k,0),(R+3.8*k,1.2*k),(R+3.0*k,4.2*k),(R+1.2*k,6.0*k),(R-1.2*k,6.2*k),(R-2.6*k,5.4*k),(R-2.6*k,4.4*k),(R-1.4*k,3.6*k)]; n=max(32,min(48,seg(R))); b.p('Ободок',(0,0,58*u))(bezel,rev(q,n)); S=b.p('Шкала',(0,0,14*u))
    if glass: b.p('Стекло',(0,0,46*u))('glass',cyl(D-3.4*k,1.3*k,3.9*k,n=n))
    if dial: S(dial,cyl(D-2.2,.9,.45,n=n))
    b.p('Кольцо распорное',(0,0,34*u))('plastic_black',rev([(R-1.5*k,1.2),(R-1.5*k,3.9*k),(R-2.1*k,3.9*k),(R-3.4*k,1.2)],n)); b('paint_black',rev([(0,-depth),(R-3.4,-depth),(R-.95,-depth+2.6),(R-.95,.6),(R-1.9,.6),(R-1.9,-depth+3),(R-3.8,-depth+.9),(0,-depth+.9)],n))
    for i in range(studs): x=(i-(studs-1)/2)*D*.56; b.p('Шпилька',(0,0,-16),1)('zinc',cyl(5,14,-depth-13.4,c=.7,c2=0,n=10).translate((x,0,0))); b.p('Гайка',(0,0,-62))('zinc',hexp(8,3.6).translate((x,0,-depth-(8.2 if bracket else 3.4))))
    if bracket and studs: e=R+2.4; pr=strip2([(-e-5,-3.2),(-e,-3.2),(-e,-depth-3.4),(e,-depth-3.4),(e,-3.2),(e+5,-3.2)],1.4,2.4); s=on('xz',ext(pr,13,-6.5)); s=s-union([cyl(5.6,40,-depth-20,n=10).translate(((i-(studs-1)/2)*D*.56,0,0)) for i in range(studs)]); b.p('Скоба',(0,0,-40))('zinc_white',s)
    if pins: b.p('Колодка выводов',(0,0,-12))('plastic_black',box(8.4*pins+2,9,3,(0,-R*.5,-depth-2.8))); T=tf(_blade(6.3,8.5),Rx(180)); b.e('Вывод',(0,0,-26))('zinc_white',[T.translate(((i-(pins-1)/2)*8.4,-R*.5,-depth-2.5)) for i in range(pins)])
    for i in range(lights): x=(i-(lights-1)/2)*D*(.5 if lights<3 else .28); b.p('Патрон лампы',(0,0,-24))('plastic_black',cyl(11,8,-depth-7.6,c=.6,c2=0,n=12).translate((x,R*.45,0)),box(15,3,2.4,(x,R*.45,-depth-3)))
    return S
def gauge(D=60,scale=(0,10,2),label='',needle=None,arc=(225,-45),minor=4,zones=(),icon=None,hd=None,depth=None,bezel='plastic_black',dial='dial',mark='dial_mark',hand='dial_needle',glass=True,studs=2,pins=3,bracket=True,lights=1,odo=None,pilots=(),label_y=None,label_h=None,shaft=False,over=0):
    """стрелочный указатель: лицо +Z, верх +Y, щиток z=0, стакан Ø D в −Z, ободок ≈ D+7. scale — (от,до,шаг) или список подписей ['0','1/2','П']; needle — показание (в единицах шкалы; для списка — номер деления, можно дробный);
    arc — углы начала и конца шкалы; zones=[(от,до,'red'[,доля])] цветные сектора у рисок (доля радиуса — внутренний край, 0,9); label/icon — надпись и пиктограмма; odo='012345'|('012345',ширина,y в долях R) — окно счётчика; pilots=[(угол,доля R,цвет)] — глазки; shaft — штуцер гибкого вала сзади. info: cut — Ø выреза"""
    b=_B(); R=D/2; depth=depth or round(20+.35*D); k=D/60; S=_case(b,D,depth,bezel,glass,studs,pins,bracket,lights,dial); Rs=R-3.6*max(.8,min(1.5,D/70)); C,ang=scale2(Rs,scale,arc,minor,hd,over=over); zt=1.35; S(mark,relief(C,Tr(0,0,zt),.18)); _,V=_labels(scale)
    for q in zones: a0,a1=ang(q[0]),ang(q[1]); S(q[2] if q[2] in MATS else {'plastic_red':'label_red'}.get(clr(q[2]),clr(q[2])),ext(sector2(2*Rs,min(a0,a1),max(a0,a1),2*Rs*(q[3] if len(q)>3 else .9)),.16,zt-.05))
    if label: m2='\n' in label; h=label_h or .085*D; c=label2(label,round(h,2)); q=c.bounds()[2]*2/((.56 if m2 else .92)*R); c=c if q<=1 else label2(label,round(h/q,2)); S(mark,relief(c,Tr(0,(label_y if label_y is not None else -.60 if m2 else -.68)*R,zt),.18))
    if icon: S(mark,relief(icon2(icon,round(.38*R,2)),Tr(0,-.40*R if label_y is None else -.62*R,zt),.18))
    if odo: o,ow,oy=(odo,.86,-.63) if isinstance(odo,str) else odo; _odo(S,o,ow*R,(.17 if ow>.7 else .14)*R,oy*R,.7*k,zt,mark)
    for a,f,c in pilots: b.p('Светофильтр',(0,0,19*k))(clr(c,'lens'),ball(.13*R,(f*R*math.cos(math.radians(a)),f*R*math.sin(math.radians(a)),zt),n=12)^box(D,D,9,(0,0,zt-.2)))
    _hand(b,Rs*.86,1.7*k,ang(V[0] if needle is None else needle),2.4*max(.8,min(1.5,D/70))-.2,hand,hub=.15*D,ez=25*k)
    if shaft: b.p('Штуцер',(0,0,-30))('brass',_thr(18,9,15,1.5).translate((0,0,-depth-15)),cyl(13,3,-depth-2.8,n=12))
    return b.part(low=[(tube(D+7,D-5,5.5,n=20),bezel),(cyl(D-4,1,.4,n=20),dial),(cyl(D-2,depth,-depth,n=14),'paint_black')],kind='gauge',h=0,cut=D+.6,ang=float(ang(V[0] if needle is None else needle)),plug=frame((0,-R*.5,-depth-3),(0,0,-1),(-1,0,0)))
def _odo(b,s,w,h,y,k,zt,mark):
    """окно счётчика: рамка, барабанчики с цифрами; последняя цифра — на белом"""
    n=len(s); p=w/n; b('plastic_black',ext(rect2(w+2.4*k,h+2.2*k,.8*k,(0,y))-rect2(w,h,0,(0,y)),.8,zt-.1)); b(mark,relief(union2([label2(c,round(h*.66,2)).translate((-w/2+p*(i+.5),y)) for i,c in enumerate(s[:-1])]),Tr(0,0,zt),.2),box(p*.94,h*.96,.25,(w/2-p/2,y,zt-.05))); b('dial',relief(label2(s[-1],round(h*.66,2)).translate((w/2-p/2,y)),Tr(0,0,zt+.18),.15))
def speedometer(D=130,vmax=120,needle=0,odo='024816',step=20,**k):
    """спидометр (48.3802): шкала 0..vmax км/ч, внизу окно счётчика между двумя зелёными глазками поворотов, сверху синий глазок дальнего света, сзади штуцер гибкого вала; оси и прочие параметры — как у gauge"""
    q=dict(label='km/h',label_y=.33,label_h=.045*D,minor=2,arc=(226,-44),odo=(odo,.60,-.71) if odo else None,pilots=[(90,.80,'blue'),(238,.80,'green'),(-58,.80,'green')],shaft=True,pins=0,lights=2,hd=.076*D); q.update(k); return gauge(D,(0,vmax,step),needle=needle,**q)
def tachometer(D=100,vmax=30,needle=0,step=10,zones=((12,18,'green',.72),(29.6,33.4,'red',.80)),**k):
    """тахометр (3691.3813): шкала 0..vmax ×100 min⁻¹ с запасом рисок за концом, зелёная зона экономичных и красная — предельных оборотов; остальное как у gauge"""
    q=dict(label='×100\nmin⁻¹',minor=10 if step>=10 else 5,arc=(220,-19),over=3,zones=zones,hd=.085*D,label_y=-.50); q.update(k); return gauge(D,(0,vmax,step),needle=needle,**q)
def cluster(D=140,center=(0,10,2),label='кгс/см²',needles=(0,.4),windows=((90,'temp',('40','80','120'),1.0,(1.5,2)),(0,'fuel',('0','1/2','П'),1.2,(0,.3)),(-90,'battery',('8','12','16'),1.3),(180,'oil',('0','3','6'),1.0)),depth=52,bezel='plastic_black',parts=False):
    """комбинация приборов (36.3801): в центре двухстрелочный манометр (шкала center, показания needles, сзади два штуцера М12), вокруг дуговые указатели windows=[(угол места,значок,подписи,показание — номер деления[,красная зона])…], справа снизу красный глазок, сзади две колодки: 'c6' (info['plug']) и 'c4' (info['plug2']); оси как у gauge.
    parts=True — словарь отдельных деталей в общих осях: case (корпус 36.3801), air (манометр 21.3830), temp (35.3807), fuel (33.3806), battery (вольтметр 27.3812), oil (32.3810); info['ex'] — вынос по Z"""
    b=_B(); R=D/2; S=_case(b,D,depth,bezel,True,2,0,True,3,None); zt=1.35; zi=.45; ri=.47*R; r0,r1=.60*R,R-5.4; sp=31; n=48; P={}; ex={'case':0.}; hole=[circ2(2*ri,n=n)]; io=[Tr(x,.23*R,0) for x in(-.16*R,.16*R)]
    S('plastic_black',ext(circ2(2*ri+5)-circ2(2*ri),1.7,zt-.1))
    # манометр
    q=P['air']=_B('Механизм'); q1=q.p('Шкала',(0,0,14))('dial',cyl(2*ri+1.6,.8,zi-.8,n=36)); C,ang=scale2(ri-1,center,(223,-43),2,hd=.17*ri); q1('dial_mark',relief(union2([C,label2(label,round(.13*ri,2)).translate((0,-.45*ri))]),Tr(0,0,zi),.18))
    for i,v in enumerate(needles): _hand(q,(ri-1)*(.82-.1*i),1.8,ang(v),zi+1.6+.7*i,('dial_needle','dial_mark')[i%2],hub=.2*ri if i==len(needles)-1 else 0,ez=28.+10*i)
    q('zinc',cyl(1.5*ri,24,zi-24.7,c=1.5,c2=0,n=24)); q.e('Штуцер',(0,0,-22))('brass',[tf(cyl(8,depth-20,-depth-1,n=10)+hexp(14,7,-depth-8.6)+_thr(12,6,10,1.5,14).translate((0,0,-depth-18.4)),T) for T in io]); ex['air']=60.
    for a,ic,tx,val,*zn in windows:
        q=P[ic]=_B('Каркас'); q1=q.p('Шкала',(0,0,12)); F=sector2(2*r1,a-sp,a+sp,2*r0); hole.append(F); S('plastic_grey',ext(F.offset(1.1,JoinType.Round,2,8)-F,1.1,zt-.1)); g=1 if 20<a%360<200 else -1; c,an=scale2(r1-.6,tx,(a+g*(sp-5),a-g*9),4,hd=.064*R,lw=.5)
        rr=.745*R; ai=math.radians(a-g*21); q1('dial',ext(F.offset(.8,JoinType.Miter),.8,zi-.8)); q1('dial_mark',relief(union2([c,icon2(ic,round(.185*R,2)).translate((rr*math.cos(ai),rr*math.sin(ai)))]),Tr(0,0,zi),.18)); t=an(val)
        if zn: q1('label_red',ext(sector2(2*r1-1.2,*sorted((an(zn[0][0]),an(zn[0][1]))),2*r1*.93),.16,zi-.05))
        q.p('Стрелка',(0,0,24))('dial_needle',(ext(poly2([(r0+.6,-.9),(r0+.6,.9),(r1-4.2,.35),(r1-4.2,-.35)]),.5,zi+.7)+cyl(2.6,2.2,zi-.7,n=8).translate((r0+1.9,0,0))).rotate((0,0,t)))
        T=Rz(a-90)@Tr(0,.75*R,0); w=.36*R; q('plastic_white',tf(rbox(w,.26*R,3,1.5,(0,0,zi-3.7)),T),tf(rbox(w,.26*R,3,1.5,(0,0,zi-19)),T)); q.p('Катушка',vec(T,(0,.34*R,0)))('copper_wire',tf(cyl(.23*R,13,zi-16.4,n=14),T)); q.e('Вывод',(0,0,-14))('brass',[tf(cyl(3,8,zi-26.6,n=8,c=.4,c2=0),T@Tr(x,0,0)) for x in(-w*.3,w*.3)]); ex[ic]=60.
    S('dial',ext(circ2(D-2.2,n=n)-union2(hole),.9,.45)-cyl(.125*R,9,-4,n=12).translate((.76*R*math.cos(pi/4),-.76*R*math.sin(pi/4),0)))
    b.p('Светофильтр',(0,0,48))('lens_red',(ball(.12*R,(.76*R*math.cos(pi/4),-.76*R*math.sin(pi/4),zt),n=14)^box(D,D,9,(0,0,zt-.9)))); b.d['paint_black']=[union(b.d['paint_black'])-union([cyl(8.6,20,-depth-10,n=10).translate(tuple(pt(T))) for T in io])]
    pl=[]
    for sg in(-1,1): c=connector(6 if sg<0 else 4,2,'m','white'); T=frame((sg*D*.2,-R*.42,-depth-9),(0,0,-1),(-1,0,0)); b.put(c,T,'Разъём',(0,0,-34)); pl.append(T@c.info['plug'])
    lo=[(tube(D+9,D-6,8,n=24),bezel),(cyl(D-4,1,.4,n=24),'dial'),(cyl(D-2,depth,-depth,n=16),'paint_black')]; inf=dict(h=0,cut=D+.6,plug=pl[0],plug2=pl[1])
    if parts: return {'case':b.part(low=lo,kind='gauge',ex=0.,**inf)}|{k:q.part(low=[(cyl(2*ri,24,zi-24,n=12),'zinc')] if k=='air' else [(box(.36*R,.26*R,19,(0,0,zi-19)).transform((Rz(next(w[0] for w in windows if w[1]==k)-90)@Tr(0,.75*R,0))[:3,:4]),'plastic_white')],kind='gauge',h=0,ex=ex[k]) for k,q in P.items()}
    for k,q in P.items(): b.put(q.part(),None,dict(air='Манометр',temp='Указатель температуры',fuel='Указатель уровня топлива',battery='Вольтметр',oil='Указатель давления масла').get(k,'Указатель'),(0,0,16))
    return b.part(low=lo,kind='gauge',**inf)
# ═════════════ лампы накаливания ═════════════
def _coil(D,L,turns,d,T=None):
    """спираль нити: ось X, центр (0,0,0)"""
    P=helix(D,L/turns,turns,-L/2,n=6)[:,[2,0,1]]; return _rope(P if T is None else pts_tf(T,P),d/2,4)
def _shell(out,t,n=16,inner=None):
    """колба/рассеиватель: тело вращения профиля out=[(r,z)…] (снизу вверх, от стенки к оси) с толщиной стенки t; inner — упрощённый профиль для внутренней стороны (отступ t тот же)"""
    A=rev([(0,out[0][1])]+list(out),n); P=np.array(out if inner is None else inner,float); return A-rev([(0,P[0,1]-1)]+[(max(0,r-t),(z-1 if i==0 else min(z,P[-1,1]-t))) for i,(r,z) in enumerate(P)],n)
_BALIAS={'P21W':'A12-21','P21/5W':'A12-21-5','R5W':'A12-5','R10W':'A12-10','T4W':'AMH12-4','C5W':'AC12-5','C10W':'AC12-10','W5W':'A12-1.2'}
def _bk(kind):
    """марка лампы → ключ латиницей: «АКГ 60+55»→AKG…, 24-вольтовые и зарубежные обозначения → аналог"""
    q=re.sub(r'^(AMH|AC|A)24',r'\g<1>12',_lat(kind).replace('Г','G')); return 'A12-1.2' if q.endswith('-1.2') else _BALIAS.get(q,q)
def bulb(kind='A12-21'):
    """лампа, ось Z, колба вверх. 'A12-21' (BA15s, Ø26), 'A12-21-5' (двухнитевая), 'A12-5' (BA15s, Ø19), 'AMH12-3' (BA9s, приборная), 'A12-1.2' (бесцокольная) — z=0 нижний контакт; 'AC12-5' — софитная, концы в z=0 и z=41;
    'H4' (АКГ12-60-55) — z=0 посадочная плоскость фланца, ножи в −Z. Принимаются обозначения каталога кириллицей и P21W/R5W/T4W/C5W/W5W. info: L, D, seat — высота штифтов/фланца"""
    q=_bk(kind); b=_B('Цоколь')
    if q.startswith(('H','AKG')):
        b('steel_bright',rev([(0,-2),(12.4,-2),(12.4,-1),(18.6,-1),(18.6,0),(12.6,0),(12.6,6.5),(9.6,8.5),(0,8.5)],24),[box(7.5,6,1,(0,18.6,-1)).rotate((0,0,a)) for a in(0,125,235)]); b.p('Колодка',(0,0,-14))('plastic_black',cyl(23,8,-9.8,c=1,c2=0,n=20)); B=tf(_blade(7.8,9.2,.8,False),Rx(180)); b.e('Вывод',(0,0,-28))('zinc_white',B.translate((0,6.5,-9.6)),[tf(B,Tr(x,-2,-9.6)@Rz(90)) for x in(-7.2,7.2)])
        b.p('Колба',(0,0,72))('glass',_shell([(7.6,8.4),(8.4,11),(8.4,38),(8.1,40)],1,18))('paint_black',rev([(8.4,38),(8.7,38.2),(8.3,43),(6.2,46.5),(2.4,48.6),(0,49)][::-1]+[(0,40),(7.4,39)],18)); b.e('Нить',(0,0,38))('steel_dark',_coil(1.5,6,6,.3,Tr(0,0,26)@Ry(90)),_coil(1.5,6,6,.3,Tr(0,2.2,34)@Ry(90))); b.p('Держатель нитей',(0,0,20))('zinc_white',[_rope([(x,y,7),(x,y,z0),(x*.3,y*.3+(2.2 if z0>25 else 0),z1)],.35,5) for x,y,z0,z1 in((3.4,0,21,23.2),(-3.4,0,27,29),(3.4,3,29,31),(-3.4,3,35,37))],ext(sector2(10,150,390,8.6),7.5,31).translate((0,1.6,0))+box(8,1,.8,(0,-2.4,30.6)))
        return b.part(low=[(cyl(37,1,-1,n=12)+cyl(22,9,-9.8,n=10),'zinc_white'),(cyl(17,40,8,n=10),'glass')],kind='bulb',h=0,L=49,D=17,seat=0.,plug=frame((0,0,-9.8),(0,0,-1),(-1,0,0)))
    if q.startswith(('AC','C5W')):
        L=41; b.name='Колба'; b('glass',tube(11,9.4,L-13,6.5,n=14)); k=rev([(0,0),(1.6,.3),(1.6,1.4),(3.4,3.6),(3.6,7.4),(5.7,8.2),(5.7,10.4),(0,10.4)],14); b.p('Наконечник',(0,0,-14))('zinc_white',k); b.p('Наконечник',(0,0,14))('zinc_white',tf(k,Tr(0,0,L)@Rx(180))); b.p('Нить',(0,14,0))('steel_dark',_coil(1.1,11,8,.3,Tr(0,0,L/2)@Ry(90)))('zinc_white',_rope([(0,0,9),(0,0,L/2-5)],.3,5),_rope([(0,0,L/2+5),(0,0,L-9)],.3,5)); return b.part(low=[(cyl(9,L,n=8),'glass')],kind='bulb',h=0,L=L,D=11,seat=0.)
    if q.startswith(('A12-1.2','W')):
        b.name='Колба'; b('glass',_shell([(2.4,5),(2.6,7),(2.6,16),(1.9,18.6),(0,19.8)],.5,12),box(5,2.4,5.6,(0,0,0))); b.p('Нить',(0,12,0))('steel_dark',_coil(.7,3.2,5,.2,Tr(0,0,13.5))); b.e('Вывод',(0,0,-12))('zinc_white',[union(_rope([(x,0,5),(x,0,.2),(x,1.4,.2),(x,1.4,4.4)],.3,5),_rope([(x*1.03,0,4),(x*1.143,0,11),(x*1.143,0,13.5)],.2,4)) for x in(-1.4,1.4)]); return b.part(low=[(cyl(5.2,19.8,n=6),'glass')],kind='bulb',h=0,L=19.8,D=5.2,seat=2.)
    R0,Rg,L,hc=(7.6,13.2,52,17.5) if q.startswith('A12-21') else (4.6,5.3,28,13) if q.startswith('AM') else (7.6,9.5,38,17.5)
    b('brass',rev([(R0*.34,1.2),(R0-.8,1.2),(R0-.8,2.4),(R0,3.2),(R0,hc-1),(R0+.5,hc-.6),(R0+.5,hc),(R0*.8,hc),(0,hc),(0,2)],16),[tf(cyl(2,2*R0+2.6,-R0-1.3,n=8),Tr(0,0,hc*.42)@Ry(90))]); b.p('Изолятор',(0,0,-8))('ceramic',cyl(R0*1.36,1.6,.7,n=12)); D2=q.startswith('A12-21-5'); b.e('Контакт',(0,0,-14))('solder',[ball(R0*.42,(x,0,.8),n=8) for x in((-R0*.33,R0*.33) if D2 else (0,))])
    zc=L-Rg; a=np.linspace(-58,90,8); G=[(R0-1.2,hc-.6)]+[(Rg*math.cos(math.radians(t)),zc+Rg*math.sin(math.radians(t))) for t in a] if Rg>8 else [(R0-.6,hc-.6),(Rg,hc+3),(Rg,L-Rg*.9),(Rg*.75,L-Rg*.3),(Rg*.35,L-.3),(0,L)]; G[-1]=(0,L); b.p('Колба',(0,0,1.25*L))('glass',_shell(G,.7,18 if Rg>8 else 12,G[:2]+G[3:-1:2]+G[-1:] if Rg>8 else None))
    zf=zc+(1 if Rg>8 else -3.5); s=Rg*.36; b.e('Нить',(0,0,.68*L))('steel_dark',_coil(1.2 if Rg>6 else .8,2*s,6 if Rg>6 else 5,.3,Tr(0,0,zf)),_coil(1.0,1.5*s,5,.25,Tr(0,3.4,zf-3.4)) if D2 else None); ST=b.p('Ножка с выводами',(0,0,.42*L))('zinc_white',[_rope([(sg*R0*.4,0,hc-1),(sg*R0*.45,0,hc+4),(sg*s,0,zf)],.35,5) for sg in(-1,1)],[_rope([(sg*R0*.3,2,hc-1),(sg*s*.75,3.4,zf-3.4)],.3,5) for sg in(-1,1)] if D2 else None); ST('glass',cyl(R0*.9,3.5,hc-.5,R0*.5,n=8))
    return b.part(low=[(cyl(2*R0,hc,n=8),'brass'),(ball(2*Rg,(0,0,zc),n=8)+cyl(R0*1.6,zc-hc+1,hc-.5,n=8),'glass')],kind='bulb',h=0,L=L,D=2*Rg,seat=round(hc*.42,2))
def bulb_socket(kind='A12-21',h=14):
    """патрон под лампу kind: металлический стакан вдоль Z от z=0 (кромка z=h) с фигурными пазами → Part; info['bulb'] — рамка установки лампы"""
    R0=4.6 if _bk(kind).startswith('AM') else 7.6; s=tube(2*R0+2.2,2*R0+.5,h,n=18)+cyl(2*R0+2,1.2,n=18)+tube(2*R0+5,2*R0+1.5,1,h-1,n=18); z=max(1.2,h-9); s=s-box(4*R0+9,2.6,h,(0,0,z+1.6))-tf(box(4*R0+9,2.6,2.8,(0,0,z+1.4)),Rz(14)); b=_B('Стакан')('zinc_white',s); b.p('Изолятор',(0,0,8))('ceramic',cyl(2*R0,1.3,1.2,n=12)); p=b.part(kind='socket',h=h); p.info['bulb']=Tr(0,0,2.4); return p
# ═════════════ фонари ═════════════
_BL={'A12-21':(52,26.4),'A12-5':(38,19),'AMH':(28,10.6),'A12-1.2':(20,5.2)}
def _bulbseat(b,kind,x,y,z0,wx,wy,top,flag=False):
    """патрон с лампой kind в ячейке wx×wy (центр x,y, дно z0, потолок top): стоя, если хватает высоты, иначе лёжа вдоль длинной стороны на стойке. Возвращает рамку лампы; b.hb — на сколько отводить рассеиватель, чтобы открылись патрон и лампа"""
    q=_bk(kind); L,D=next((v for k,v in _BL.items() if q.startswith(k)),(52,26.4)); s=bulb_socket(kind,12 if D>12 else 9)
    if top-z0>=L+6: T=Tr(x,y,z0)
    else:
        zc=z0+max(D/2+1.5,10.5 if D>12 else 7.5); T=(Tr(x-L/2-2,y,zc)@Ry(90)) if wx>=wy else (Tr(x,y-L/2-2,zc)@Rx(-90)); p=pt(T); b.p('Стойка патрона',(0,0,16))('zinc_white',box(1.6 if wx>=wy else 14,14 if wx>=wy else 1.6,zc-z0+5,(p[0],p[1],z0-.2)))
    b.hb=(34+2.6*L if top-z0>=L+6 else 70) if flag else 44
    b.put(s,T,'Патрон',(0,0,26)); B=T@s.info['bulb']
    if flag: b.put(bulb(kind if flag is True else flag),B,'Лампа',(0,0,34 if top-z0>=L+6 else 48))
    return B
def _fest(b,T,ex=(0,0,44)): b.put(bulb('AC12-5'),T,'Лампа',ex)
def lamp_round(D=105,color='red',h=34,base='plastic_black',rings=5,screws=2,gasket=True,bezel=None,bulb=False,wires=0,studs=0,kind='A12-21',flat=.0):
    """круглый фонарь (ФП115/ФП116/ФП117/УП115, ПФ116): плоскость крепления z=0, свет в +Z. D — наружный диаметр, h — высота; rings — кольцевых рёбер рассеивателя; screws — винтов на рассеивателе; bezel='chrome' — ободок;
    flat=1 — плоский рассеиватель; kind — под какую лампу патрон; bulb=True|'A12-5' — вставить лампу (обычно она отдельной строкой: рамка info['bulb']); studs/wires — шпильки и провода длиной за плоскостью крепления"""
    b=_B(); R=D/2; zb=round(h*.36,1); zg=zb+(1.6 if gasket else 0); zs=zg+4.5; L=clr(color,'lens'); B=_bulbseat(b,kind,0,0,2.6,2*R*.8,R,h-3,bulb); hb=b.hb
    b(base if base in MATS else clr(base),rev([(0,0),(R-3,0),(R-1.4,1.2),(R-.6,zb),(R-4.5,zb),(R-5.4,2.4),(0,2.4)],seg(R)))
    if gasket: b.p('Прокладка',(0,0,hb))('rubber',tube(D+.8,D-9,1.7,zb-.05,n=seg(R)))
    # рассеиватель: борт, скругление, купол с кольцами
    n=min(36,seg(R)); r1=R-2.2; f=lambda r: zg+5.2+(h-zg-5.2)*(1-(r/r1)**2)**(.62 if flat<.5 else .3); o=[(R-.8,zg),(R-.8,zg+3.4),(r1,zg+5.2)]
    for i in range(rings): r=r1*(1-(i+.8)/(rings+.6)); o+=[(r+.8,f(r+.8)),(r,f(r)-1.),(r-.8,f(r-.8))]
    if not rings: o+=[(r1*u,f(r1*u)) for u in(.93,.8,.6,.35)]
    o.append((0,h)); lens=_shell(o,2.3,n,o[:3]+[(r1*u,f(r1*u)) for u in(.86,.6,.3)]+[(0,h)]); W=[(R*.80*math.cos(2*pi*i/screws),R*.80*math.sin(2*pi*i/screws)) for i in range(screws)]
    if screws: lens=lens+union([cyl(10.5,h,zg,n=12).translate((x,y,0))^rev([(0,zg)]+o,n) for x,y in W]); lens=lens-union([cyl(8.4,h*2,zs,n=12).translate((x,y,0))+cyl(3.6,9,zg-2,n=8).translate((x,y,0)) for x,y in W]); b.e('Винт',(0,0,hb+52),1)('zinc',[_scr(4,zs-zb+1).translate((x,y,zs)) for x,y in W])
    b.p('Рассеиватель',(0,0,hb+16))(L,lens)
    if bezel: b.p('Ободок',(0,0,hb+36))(bezel,rev([(R-1.5,zg+1.2),(R+1.4,zg-1),(R+2,zg+1),(R+1,zg+4.6),(R-1.4,zg+6),(R-2.6,zg+5.4)],seg(R)))
    b.p('Отражатель',(0,0,14))('reflector',rev([(0,2.45),(R*.5,3.2),(R-6.2,zb),(R-6.8,zb+.6),(R*.5,4.0),(0,3.2)],n))
    if studs: b.e('Шпилька',(0,0,-24),1)('zinc',[cyl(6,16+2,-16,c=.8,c2=0,n=10).translate((R*.55*math.cos(2*pi*i/studs),R*.55*math.sin(2*pi*i/studs),0)) for i in range(studs)])
    if wires: b.p('Втулка',(0,0,-10))('rubber',cyl(9,3,-2.6,n=12)); [b.p('Провод',(0,0,-26),1)(WIRES[k],_rope([(x,0,2),(x,0,-6),(2*x,2,-wires*.6),(1.4*x,0,-wires)],1.2,7)) for k,x in((0,-2),(1,2))]
    return b.part(low=[(cyl(D-1,zg,n=16),base if base in MATS else clr(base)),(rev([(0,zg),(R-1,zg),(R-1.5,zg+5),(R*.6,h*.9),(0,h)],16),L)],kind='lamp',h=h,bulb=B)
def _wavetop(w,n,z,a=.8):
    """верхняя линия длиной w с n−1 чёткими канавками глубиной a (от +w/2 к −w/2)"""
    P=[(w/2,z)]
    for i in range(1,n): x=w/2-w*i/n; P+=[(x+.75,z),(x,z-a),(x-.75,z)]
    return P+[(-w/2,z)]
def lamp_rect(w=160,h=70,sections=('orange','red','clear'),depth=42,weights=None,base='plastic_black',screws=2,r=5,ribs=6.0,gasket=True,bulb=False,wires=0,kind='A12-21'):
    """прямоугольный (многосекционный) фонарь: крепление z=0, свет +Z, длина w по X. sections — цвета слева направо ('red','orange','clear'…; ':r' после цвета — световозвращатель с сеткой); weights — доли ширины;
    ribs — шаг вертикальных рёбер рассеивателя (0 — гладкий). info: bulb — рамки ламп (список)"""
    b=_B(); mb=base if base in MATS else clr(base); zb=round(depth*.52,1); zg=zb+(1.8 if gasket else 0); n=len(sections); q=np.array(weights if weights is not None else [1]*n,float); q=q/q.sum()*(w-1); x0=-(w-1)/2; B=[]; LN=[]
    b(mb,rbox(w,h,zb,r)-ext(rect2(w-6,h-6,max(1,r-3)),depth,2.4)); 
    GK=b.p('Прокладка')
    if gasket: GK('rubber',ext(rect2(w+.6,h+.6,r)-rect2(w-8,h-8,max(1,r-4)),1.9,zb-.05))
    env=rbox(w-.8,h-.8,depth-zg,r,(0,0,zg),c=2.2)
    for i,(s,wi) in enumerate(zip(sections,q)):
        c,_,o=str(s).partition(':'); L=clr(c,'lens'); xc=x0+wi/2; m=max(2,int(round(wi/ribs))) if ribs and not o else 0
        top=_wavetop(wi+(.02 if n>1 else 0),m,depth) if m else [(wi/2,depth-.5),(-wi/2,depth-.5)]; body=on('xz',ext(poly2([(-wi/2,zg),(wi/2,zg)]+top),h,-h/2)); inn=rbox(wi-4.4,h-5,depth-zg-3.2,2,(0,0,zg-.01)); s_=(body-inn).translate((xc,0,0))^env
        if o: nx,ny=max(2,int((wi-10)/6)),max(2,int((h-10)/6)); s_=s_+ext(CrossSection([[(xc+(i_-(nx-1)/2)*6+a,(j-(ny-1)/2)*6+c_) for a,c_ in((2.6,0),(0,2.6),(-2.6,0),(0,-2.6))] for i_ in range(nx) for j in range(ny)],FillRule.NonZero),.6,depth-.6)
        if i: b(mb,box(1.6,h-6,zb-2,(x0,0,2.3)))
        x0+=wi; LN.append([L,s_])
        if not o: b.p('Отражатель',(0,0,12))('reflector',box(wi-6,h-8,.5,(xc,0,2.35))); B.append(_bulbseat(b,kind,xc,0,2.6,wi-6,h-8,depth-3,bulb))
    W=[(sg*(w/2-7),0) for sg in(-1,1)] if screws==2 else [(sx*(w/2-7),sy*(h/2-7)) for sx in(-1,1) for sy in(-1,1)] if screws==4 else []; zs=depth-6
    if W:
        for q_ in LN:      # каждая цветная секция рассеивателя — отдельная деталь
                body=q_[1]; g=[]
                for x,y in W:
                    k=cyl(10.5,depth-zg,zg,n=12).translate((x,y,0))^env
                    if (box(4,4,3,(x,y,zg+.3))^union(body.hull())).volume()>1: g.append(k)
                q_[1]=diff(union(body,g),[cyl(8.6,depth,zs,n=12).translate((x,y,0)) for x,y in W],[cyl(4,depth,zg-1,n=8).translate((x,y,0)) for x,y in W])
        b.e('Винт',(0,0,getattr(b,'hb',20)+52),1)('zinc',[_scr(4,zs-zb+2).translate((x,y,zs)) for x,y in W])
    hb=getattr(b,'hb',20); GK.ex=(0,0,hb); [b.p('Рассеиватель',(0,0,hb+16))(L,s) for L,s in LN]
    if wires: b.p('Втулка',(0,0,-10))('rubber',cyl(10,3,-2.6,n=12)); [b.p('Провод',(0,0,-26),1)(WIRES[k%7],_rope([((k-n/2)*2.4,0,2),((k-n/2)*2.4,0,-6),((k-n/2)*4,2,-wires*.6),((k-n/2)*2.6,0,-wires)],1.2,7)) for k in range(n+1)]
    lo=[(box(w,h,zg),mb)]; x0=-(w-1)/2
    for s,wi in zip(sections,q): lo.append((box(wi,h-1,depth-zg,(x0+wi/2,0,zg)),clr(str(s).partition(':')[0],'lens'))); x0+=wi
    return b.part(low=lo,kind='lamp',h=depth,bulb=B)
def lamp_marker(w=112,h=42,depth=26,color='orange',reflex=True,base='plastic_black',bulb=False,wires=0):
    """габаритный (маркерный) фонарь 43.3731: крепление z=0, длина w по X, два винта в ушках, рассеиватель со световозвращающей сеткой. info: at — рамки винтов, bulb — рамка лампы"""
    b=_B(); mb=base if base in MATS else clr(base); L=clr(color,'lens'); wl=w-30; A=[(sg*(w/2-8),0) for sg in(-1,1)]; pl=hull2([rect2(wl+2,h,6)]+[circ2(16,a,16) for a in A]); b(mb,(ext(pl,3)+rbox(wl+3,h-1,7,6))-union([cyl(5.2,20,-5,n=10).translate((x,y,0)) for x,y in A])-ext(rect2(wl-4,h-8,4),9,1.6)); b.p('Прокладка',(0,0,-12))('rubber',ext(pl,1.2,-1.2)-union([cyl(5.2,20,-5,n=10).translate((x,y,0)) for x,y in A]))
    s=rbox(wl,h-4,depth-6.8,5.5,(0,0,6.8),c=3)-rbox(wl-4.6,h-8.6,depth-6.8-2.4,3.5,(0,0,6.79),c=2)
    if reflex: nx,ny=int((wl-14)/7),int((h-14)/7); s=s+ext(CrossSection([[((i-(nx-1)/2)*7+a,(j-(ny-1)/2)*7+c) for a,c in((3.1,0),(0,3.1),(-3.1,0),(0,-3.1))] for i in range(nx) for j in range(ny)],FillRule.NonZero),.6,depth-.05)
    B=_bulbseat(b,'AMH12-3',0,0,1.5,wl-6,h-8,depth-3,bulb); b.p('Рассеиватель',(0,0,b.hb+12))(L,s); b.e('Винт',(0,0,26),1)('zinc',[_scr(4.5,6).translate((x,y,3)) for x,y in A])
    if wires: [b.p('Провод',(0,0,-30),1)(WIRES[k],_rope([(x,0,2),(x,0,-6),(2*x,2,-wires*.6),(1.4*x,0,-wires)],1.1,7)) for k,x in((0,-2),(1,2))]
    return b.part(low=[(box(w,16,3)+box(wl,h,7),mb),(box(wl,h-4,depth-7,(0,0,7)),L)],kind='lamp',h=depth,at=[Tr(x,y,3) for x,y in A],bulb=B)
def lamp_plate(w=84,h=40,depth=38,base='plastic_black',bulb=False):
    """фонарь освещения номерного знака (15.3717, ФП131): крепление z=0 (выступ в +Z), окно-рассеиватель смотрит вниз (−Y), сверху козырёк, два винта. info: bulb — рамка софитной лампы"""
    b=_B(); mb=base if base in MATS else clr(base); pr=poly2([(-h/2,0),(-h/2,depth*.62),(-h*.12,depth),(h*.3,depth),(h/2,depth*.7),(h/2,0)],2.5); s=on('yz',ext(pr,w,-w/2)); inn=on('yz',ext(poly2([(-h/2-4,4),(-h/2-4,depth*.56),(-h*.1,depth-3.5),(h*.26,depth-3.5),(h*.36,4)],1.5),w-14,-(w-14)/2)); b(mb,s-inn,ext(rect2(w+22,h*.62,8)-circ2(5.5,(w/2+5,0),10)-circ2(5.5,(-w/2-5,0),10),3)); T=frame((0,-h/2-.6,depth*.31),(0,-1,0),(1,0,0))
    b.p('Рассеиватель',(0,-2.2*h,0))('lens_clear',tf(rbox(w-15,depth*.5,3,2,(0,0,-1.6))+union([box(1.2,depth*.46,.8,(x,0,1.3)) for x in np.linspace(-(w-22)/2,(w-22)/2,9)]),T)); b.e('Винт',(0,0,26),1)('zinc',[_scr(4.5,5).translate((x,0,3)) for x in(-w/2-5,w/2+5)]); b.p('Отражатель',(0,-1.15*h,0))('reflector',box(w-16,h*.7,.6,(0,-h*.02,4))); B=Tr(-20.5,-h*.02,depth*.42)@Ry(90); b.e('Контакт',(0,-1.15*h,14))('brass',[box(.8,8,depth*.42,(x,-h*.02,4)) for x in(-20.2,20.2)]); 
    if bulb: _fest(b,B,(0,-1.15*h,34))
    return b.part(low=[(s,mb)],kind='lamp',h=3,at=[Tr(x,0,3) for x in(-w/2-5,w/2+5)],bulb=B)
def lamp_dome(w=230,h=110,depth=36,kind='rect',color='clear',base='plastic_white',switch=False,screws=2,bulb=False):
    """плафон освещения салона (2902.3714 — 'rect', 2802.3714 — 'round' Ø w): крепление z=0, свет в +Z; матовый ребристый рассеиватель в рамке, винты; switch — клавиша. info: bulb — рамки ламп"""
    b=_B(); mb=base if base in MATS else clr(base); L=clr(color,'lens'); zb=11.
    if kind=='round':
        R=w/2; b(mb,rev([(0,0),(R,0),(R,3),(R-2.5,zb),(R-8,zb),(R-9.5,2),(0,2)],seg(R))); o=[(R-8.6,zb-3),(R-8.6,zb+2)]+[((R-9.5)*math.cos(t),zb+2+(depth-zb-2)*math.sin(t)-dz) for t0 in np.linspace(.3,1.3,5) for t,dz in((t0-.02,0),(t0,1),(t0+.02,0))]+[(0,depth)]; b.p('Рассеиватель',(0,0,80 if bulb else 50))(L,_shell(o,2,min(40,seg(R)),o[:2]+o[2:-1:6]+[(0,depth)])); B=[Tr(-20.5,sg*R*.28,12)@Ry(90) for sg in(-1,1)]; W=[]; lo=[(cyl(w,zb,n=16),mb),(cyl(w-16,depth-zb,zb,w*.5,n=16),L)]
        b(mb,[tf(box(6,3,2.4,(0,R-8,zb-2.4)),Rz(a)) for a in(0,120,240)])
    else:
        b(mb,rbox(w,h,zb,9,c=2)-ext(rect2(w-22,h-22,5),40,2)); m=int((w-24)/9); pr=poly2([(-(w-24)/2,zb-4),((w-24)/2,zb-4)]+[(x,z-(3.5 if abs(x)>(w-24)/2-.1 else 0)) for x,z in _wavetop(w-24,m,depth,.9)]); s=(on('xz',ext(pr,h,-h/2))^rbox(w-23.4,h-23.4,depth,5,c=5))-rbox(w-29,h-29,depth-2.6,3,c=4); b.p('Рассеиватель',(0,0,80 if bulb else 50))(L,s); W=[(sg*(w/2-6),0) for sg in(-1,1)][:screws]; b.e('Винт',(0,0,30),1)('zinc_white',[_scr(4,8).translate((x,y,zb-.2)) for x,y in W]); B=[Tr(x-20.5,0,12)@Ry(90) for x in(-w*.2,w*.2)]; lo=[(box(w,h,zb),mb),(box(w-24,h-24,depth-zb,(0,0,zb)),L)]
        if switch: b.p('Клавиша',(0,0,22),1)('plastic_black',rbox(18,9,4,1,(w/2-26,-h/2+6,zb-1.5),c=.6))
    b.p('Отражатель',(0,0,14))('reflector',(cyl(w-24,.5,2,n=24) if kind=='round' else box(w-28,h-28,.5,(0,0,2)))); [b.e('Контакт',(0,0,26))('brass',[tf(box(9,1,8.5,(-4.2,0,z),'ccc'),t) for z in(.4,40.6)]) for t in B]
    if bulb: [_fest(b,t) for t in B]
    return b.part(low=lo,kind='lamp',h=depth,bulb=B)
# ═════════════ фара в разборе ═════════════
def _flutes(D,z0,sag,t=3.6):
    """рассеиватель фары: выпуклое стекло Ø D с призматическими валиками на внутренней стороне. Кромка на z=z0, вершина на z0+sag"""
    R=D/2; Rs=(R*R+sag*sag)/(2*sag); f=lambda r2: np.sqrt(np.maximum(Rs*Rs-r2,0))-(Rs-sag)
    g=np.linspace(R,0,9); out=rev([(0,z0-t)]+[(R,z0-t)]+[(r,z0+float(f(r*r))) for r in g[:-1]]+[(0,z0+sag)],48); inn=rev([(0,z0-t-1),(R-5,z0-t-1)]+[(r,z0-t+float(f(r*r))-.0) for r in np.linspace(R-5,0,7)],48)
    # раскладка: верх — вертикальные валики, середина — косые блоки, низ — частые
    Q=[]; a=R-6; rows=[(.36,.98,.13,0),(-.10,.33,.155,0),(-.52,-.13,.155,.05),(-.98,-.55,.09,0)]   # (низ, верх, шаг, скос) в долях радиуса
    for y0,y1,p,sk in rows:
        n=int(2/p)
        for i in range(n+1): x=(i-n/2)*p; Q.append([(u*a,v*a) for u,v in((x-p*.36,y0),(x+p*.36,y0),(x+p*.36+sk,y1),(x-p*.36+sk,y1))])
    c=CrossSection(Q,FillRule.NonZero)^circ2(2*a,n=36); rb=ext(c,1.5,-.2).refine_to_length(max(12,D/7)); W=lambda V: np.stack([V[:,0],V[:,1],z0-t-V[:,2]+f(V[:,0]**2+V[:,1]**2)],1)
    r=rb.warp_batch(W); r=r if r.volume()>0 else _flip(r); return (out-inn)+r
def _flip(m):
    """вывернуть тело (после зеркального искажения)"""
    V,F=mesh_vf(m); return Manifold(Mesh(V,F[:,::-1]))
def round_headlight(D=178,asm=False,glass='glass'):
    """круглая фара (ФГ122/ФГ140) в разборе: словарь деталей в общих осях сборки — ось Z вперёд (по свету), z=0 — плоскость кузовной панели, верх +Y. D — диаметр оптического элемента (ободок D+36).
    Ключи: gasket прокладка, body корпус с колодкой и проводом, grommet втулка, optic оптический элемент (рассеиватель+отражатель), boot пылеотражатель, bulb лампа H4, rim_in внутренний ободок, adj регулировочный винт (2 рамки info['at']), rim_out наружный ободок, screw винт М4×22 (6 рамок info['at']: 0 — низ наружного ободка, 1 — третье ушко внутреннего, 2–5 — фланец); body.info['at'] — 4 винта 4×18 с гайками, body.info['plug'] — разъём провода.
    У каждой info['ex'] — вынос по Z для разнесённого вида. asm=True — одна собранная деталь"""
    R=D/2; P={}; Rf=R+17.8; n=48; zl=22.; zo=zl-4; zp=zl-8.6; re_=R+8.4; EA=(90,-20,200); csk=rev([(0,1),(4,1),(4,0),(2.2,-2),(2.2,-30),(0,-30)],12); at=lambda s,a,z=0.: tf(s,Rz(a-90)@Tr(0,re_,z))
    ho=[((Rf-6.9)*math.cos(math.radians(a)),(Rf-6.9)*math.sin(math.radians(a))) for a in np.arange(22.5,360,45)]   # 8 отверстий фланца: 0,3,4,7 — винты 4×18 с гайками, остальные — М4×22
    nk=21.; dr=.5*R; rp=[(R-3,zo),(R-4,zo-2)]+[(r,zo-2-dr*(1-(r/(R-4))**2)) for r in np.linspace(R-4,nk,9)[1:]]; zn=rp[-1][1]-10.   # zn — плоскость фланца лампы
    B4=bulb('H4'); con=connector(layout='h4'); Tc=plugged(B4,con,Tr(0,0,zn)); zc=Tc[2,3]; zb=min(-.92*R,zc-9); yg=-.3*R   # колодка на лампе, дно корпуса, втулка провода
    P['gasket']=Part(ext(circ2(2*Rf,n=n)-(circ2(D-2.6,n=n)-box2(D*2,20,(0,R+5.5)))-union2([circ2(6,c,10) for c in ho]),2.5)-at(cyl(5,9,-3,n=10),EA[2]),'rubber',low=[(tube(2*Rf,D-3,2.5,n=20),'rubber')],h=2.5,ex=-120.)
    Ts0=Tr(0,-(Rf-4.),17.2)@Rx(62)
    b=_B(); s=rev_sheet([(Rf-1,3.2),(R-6.2,3.2),(R-10,-8),(R*.80-2,zb*.52),(R*.62,zb*.86),(R*.46,zb),(0,zb)],1.4,r=5,n=n)+rev_sheet([(R+4.45,3.2),(R+4.45,zp),(R+8.9,zp)],1.2,n=n)
    b('paint_black',s-union([cyl(6,30,-10,n=10).translate((*ho[i],0)) for i in(0,3,4,7)]+[csk.translate((*ho[i],3.9)) for i in(1,2,5,6)]+[at(cyl(4.4,40,-10,n=10),EA[2])]+[at(cyl(4.2,9,zp-4,n=10),a) for a in EA[:2]]+[tf(cyl(4.4,24,-23,n=10),Ts0)])-cyl(15,30,zb-15,n=14).translate((0,yg,0)))
    b.e('Кронштейн',(0,0,24))('zinc_white',[at(box(16,9,1.5,(0,.5,zp-2.2))+box(16,1.5,9,(0,-3.95,zp-10.2))-cyl(4.2,30,n=10),a) for a in EA])
    b.put(con,Tc,'Колодка лампы',(0,0,46)); cells=con.info['cells']
    for i,q in enumerate(cells): x,y=q[:2]; b.p('Провод',(0,0,26))(WIRES[(1,0,5)[i]],_rope(spline([(x,y,zc+4),(x,y,zc-1.8),(x*.5,(y+yg)/2,zc-2.6),(x*.17,yg+2.2,zc-3),(x*.17,yg,zb+4.4)],4),1.2,6))
    cb=spline([(0,yg,zb+6.2),(0,yg,zb-14),(0,yg-.12*R,zb-38),(0,yg-.45*R,zb-54)],5); b.p('Трубка',(0,0,-10))('hose',_rope(cb,3.6,10)); d_=unit(cb[-1]-cb[-2]); ce=connector(3,1,'m','white'); Te=frame(cb[-1]-d_*2,d_,(1,0,0)); b.put(ce,Te,'Разъём',d_*34)
    P['body']=b.part(h=3.9,ex=-60.,at=[Tr(*ho[i],3.9) for i in(0,3,4,7)],plug=Te@ce.info['plug'],low=[(rev_sheet([(Rf-1,3.2),(R-6,3.2),(R*.78,zb*.52),(R*.5,zb),(0,zb)],2,n=20),'paint_black')])
    P['grommet']=Part(rev([(3.7,-6),(8.6,-6),(8.6,-4.6),(7.3,-4),(7.3,-2.2),(9.6,-1.6),(9.6,.6),(5.5,2.2),(3.7,2.2)],16).translate((0,yg,zb+3.1)),'rubber',h=0,ex=-150.)
    b=_B('Отражатель'); sg=R*.17; b.p('Рассеиватель',(0,0,60))(glass,_flutes(D-3,zo+4,sg)); ref=rev_sheet(rp+[(nk,rp[-1][1]-9)],1.2,n=n)+tube(2*nk+7,2*nk-1,2.4,zn,n=24)+rev([(R-3.4,zo-1),(R,zo-1),(R,zo+2.6),(R-1.4,zo+2.6),(R-3.4,zo+1)],n); b('reflector',ref); b.p('Фланец лампы',(0,0,-22))('steel_bright',tube(2*nk+1,34,1.2,zn+.4,n=24)); b.p('Прокладка рассеивателя',(0,0,34))('rubber',tube(D-.6,D-4,1.6,zo+1,n=n))
    P['optic']=b.part(h=0,ex=120.,seat=Tr(0,0,zn),low=[(rev([(0,zo),(R,zo),(R*.7,zo+sg*.6),(0,zo+sg+4)],24),glass),(rev_sheet(rp[::3],2,n=20),'reflector')])
    P['bulb']=B4.tf(Tr(0,0,zn)); P['bulb'].info['ex']=60.
    P['boot']=Part(rev([(13,-7.6),(16,-8.2),(18,-5.8),(nk+1.2,-3.4),(nk+5.2,-1.8),(nk+5.2,2.6),(nk+3.7,2.6),(nk+3.7,.7),(nk+1,.7),(nk+1,-1.8),(16,-4),(13,-4.4)],24).translate((0,0,zn-.9)),'rubber',h=0,ex=20.)
    s=rev([(R+.6,zo-3.9),(R+1.8,zo-3.9),(R+2.0,zo+4.6),(R-2.4,zo+8.4),(R-6.2,zo+8.8),(R-6.0,zo+7.6),(R-2.9,zo+7.1),(R+.6,zo+3.6)],n); ear=box(13,13,1.4,(0,-2.4,zo-3.9)); ze=zo-2.5
    P['rim_in']=Part(s+union([at(ear-cyl(4.4,40,-10,n=10),a) for a in EA[:2]]+[at(ear-csk.translate((0,0,ze)),EA[2])]),'zinc_white',low=[(tube(D+4,D-9,11,zo-3,n=20),'zinc_white')],h=0,ex=170.)
    sc=fast.bolt(4,10,head_='pan',drive='slot'); P['adj']=Part(sc.bodies,low=sc.low,h=sc.info['h'],ex=215.,at=[Rz(a-90)@Tr(0,re_,ze) for a in EA[:2]])
    ro=rev([(Rf-1,3.4),(Rf+2.4,3.4),(Rf+2.8,6),(Rf+.6,13),(R+8.9,zl+1),(R,zl+8.6),(R-4,zl+9.4),(R-4.9,zl+7.8),(R-1.3,zl+6.9),(R+6.7,zl-.4),(Rf-1.2,12.4),(Rf+.6,6.4)],n)-tf(csk,Ts0)
    P['rim_out']=Part(ro,'chrome',low=[(rev([(Rf-1,3.4),(Rf+2.4,3.4),(R+8.9,zl+1),(R-4,zl+9.4),(R-4.9,zl+7.8),(R+6.7,zl-.4)],24),'chrome')],h=0,ex=280.)
    s2=fast.bolt(4,22,head_='ocsk',drive='slot'); P['screw']=Part(s2.bodies,low=s2.low,h=s2.info['h'],ex=310.,at=[Ts0,Rz(EA[2]-90)@Tr(0,re_,ze)]+[Tr(*ho[i],3.9) for i in(1,2,5,6)])
    if not asm: return P
    NM=dict(gasket='Прокладка',body='Корпус',grommet='Втулка провода',optic='Оптический элемент',bulb='Лампа',boot='Чехол',rim_in='Ободок внутренний',adj='Винт регулировочный',rim_out='Ободок наружный',screw='Винт'); B=[]; lo=[]
    for k,p in P.items():
        for T in (p.info['at'][:2] if k in('adj','screw') else [np.eye(4)]): q=p.tf(T); B.append((NM[k],q,None,(0,0,p.info['ex']))); lo+=(q.low or []) if k in('gasket','body','optic','rim_out') else []
    return core.asm(*B,low=lo,kind='lamp',h=3.9,at=P['body'].info['at'],plug=P['body'].info['plug'])
# ═════════════ звуковые сигналы ═════════════
def _loft_path(P,Rn,Rb,up=(0,0,1),n=20):
    """тело переменного эллиптического сечения вдоль точек P: Rn — полуось по «вверх», Rb — вбок (по точкам)"""
    P=np.asarray(P,float); T,N,B=path_frames(P,up); a=np.linspace(0,2*pi,n,endpoint=False); k=len(P); Rn=np.broadcast_to(np.asarray(Rn,float),(k,)); Rb=np.broadcast_to(np.asarray(Rb,float),(k,))
    return loft(P[:,None]+Rn[:,None,None]*np.cos(a)[None,:,None]*N[:,None]+Rb[:,None,None]*np.sin(a)[None,:,None]*B[:,None])
def _hanger(b,L=46,t=1.6,n=2,z=0.,d=8.4,w=20,e0=24):
    """подвеска сигнала: пакет n пружинных пластин вверх (+Y) от оси, отверстие Ø d. → рамка отверстия (+Z наружу от тыла)"""
    for i in range(n if L else 0): b.p('Пластина подвески',(0,0,-e0-12*i))('zinc',ext(slot2(L+w,w,90,(0,L/2))-circ2(d,(0,L),12)-circ2(8,(0,0),10),t-.12,z-(i+1)*t))
    return Tr(0,L,z-n*t)@Rx(180)
def horn_disc(D=100,h=44,color='paint_black',grille='chrome',label='12V',hanger=46):
    """сигнал звуковой дисковый (С304/С305, С311): ось +Z по направлению звука, подвеска-пластины сзади вверх (+Y). D — диаметр, h — глубина корпуса. info: mount — рамка отверстия подвески (М8), plug — рамка клемм"""
    b=_B(); R=D/2; n=36; m=color if color in MATS else clr(color,'paint'); zf=h*.62
    b(m,rev([(0,0),(R*.52,0),(R*.60,h*.05),(R*.62,h*.30),(R*.70,h*.36),(R*.90,h*.44),(R*.93,zf),(0,zf)],n),tube(D,D*.8,3.4,zf-1.7,n=n)); b.p('Мембрана',(0,0,22))('steel_dark',cyl(D-3,2,zf+1.4,n=n))
    b.p('Крышка',(0,0,46))(grille,(rev([(0,zf+3),(R-2,zf+3),(R-2,zf+5.2),(R*.86,h*.86),(R*.55,h*.97),(R*.2,h),(0,h)],n)-union([tf(rbox(R*.44,R*.085,9,R*.04,(R*.60,0,h*.74)),Rz(30*i)) for i in range(12)])-cyl(R*.7,h,h*.72,n=18)+union([tf(box(R*.36,2.4,2.4,(R*.30,0,h*.90)),Rz(120*i)) for i in range(3)])+cyl(R*.30,h*.16,h*.84,n=12)))
    b.e('Винт',(0,0,74))('zinc',[_scr(4,0,n=8).translate((R*.955*math.cos(a),R*.955*math.sin(a),zf+1.7)) for a in np.arange(6)*pi/3+.3]); b.p('Гайка',(0,0,74))('zinc',hexp(13,5).translate((0,0,h)))
    M=_hanger(b,hanger,z=.1); b.p('Шпилька',(0,0,-12),1)('zinc',cyl(8,8,-7.6,n=10)); b.p('Гайка',(0,0,-56))('zinc',hexp(13,5).rotate((180,0,0)).translate((0,0,-3)))
    b.p('Колодка выводов',(0,-10,-18))('plastic_black',rbox(24,11,7,1,(0,-R*.40,-6.8))); T=tf(_blade(6.3,9),Rx(180)); b.e('Вывод',(0,-10,-34))('zinc_white',[T.translate((x,-R*.40,-6.7)) for x in(-6,6)])
    if label: b('label',relief(label_fit(label,R*.5,R*.16),Tr(0,-R*.40,0)@Rx(180)@Tr(0,-R*.26,0),.2))
    return b.part(low=[(cyl(R*1.2,h*.4,n=12)+cyl(D,h*.45,h*.4,D*.7,n=16),m)]+([(box(20,hanger+20,3,(0,hanger/2,-3.2)),'zinc')] if hanger else []),kind='horn',h=3.2,mount=M,plug=frame((0,-R*.40,-6.8),(0,0,-1),(-1,0,0)))
def horn_trumpet(D=88,turns=1.15,mouth=62,label='12V',color='plastic_black',tone=1.0,hanger=40,mirror=False):
    """сигнал звуковой рожковый-«улитка» (С302Д/С303Д): ось мембраны Z, мотор на стороне −Z, спиральный рупор вокруг оси, раструб Ø mouth смотрит по −Y (вниз). tone — растяжение спирали (низкий тон ≈1,12). mirror — раструб с другой стороны. info: mount — отверстие подвески, mouth — рамка раструба"""
    b=_B('Рупор'); R=D/2*tone; m=color if color in MATS else clr(color); b(m,rev([(0,0),(R*.80,0),(R*.86,3),(R*.86,8),(R*.6,14),(0,16)],30)); b.p('Мембрана',(0,0,-16))('steel_dark',tube(R*1.80,R*1.5,3.2,-2.6,n=30)); b.p('Корпус',(0,0,-34))('paint_black',rev([(0,-24),(R*.42,-24),(R*.48,-21),(R*.48,-9),(R*.62,-6),(R*.84,-2.4),(0,-2.4)],30))
    # спираль: от центра наружу, сечение растёт; затем прямой участок и раструб
    k=26; t=np.linspace(0,1,k); A=-(turns*2*pi)*(1-t)+pi; rr=R*(.30+.52*t**.8); w=5+9*t**1.1; z=9+w*.75; P=np.stack([rr*np.cos(A),rr*np.sin(A),z],1); x1=P[-1,0]; q=np.array([[x1,-12,z[-1]+1],[x1-.5,-R*.62,z[-1]+3],[x1-1,-R*.86,z[-1]+4.5],[x1-1.5,-R*1.04,z[-1]+6],[x1-2,-R*1.14,z[-1]+7]]); w2=np.array([15.2,18.5,mouth*.36,mouth*.45,mouth*.5]); P=np.vstack([P,q]); W=np.r_[w,w2]
    body=_loft_path(P,W*np.r_[np.full(k,.92),[.92,.92,.95,.98,1]],W,n=18); j=k-6; Pi=P[j:].copy(); e=unit(Pi[-1]-Pi[-2]); Pi[-1]=Pi[-1]+e*1.0; inn=_loft_path(Pi,(W*np.r_[np.full(k,.92),[.92,.92,.95,.98,1]])[j:]-2,W[j:]-2,n=18); lip=tf(tube(mouth+3,mouth-3.4,2.6,-2.2,n=24),frame(P[-1],e,(1,0,0)))
    b(m,(body-inn)+lip); b.e('Винт',(0,0,-52))('zinc',[_scr(4,0,n=8).rotate((180,0,0)).translate((R*.82*math.cos(a),R*.82*math.sin(a),-2.6)) for a in np.arange(6)*pi/3+.2]); M=_hanger(b,hanger+R*.35 if hanger else 0,z=-23.9,e0=58); b.p('Шпилька',(0,0,-46),1)('zinc',cyl(8,8,-31.6,n=10)); b.p('Гайка',(0,0,-92))('zinc',hexp(13,5).rotate((180,0,0)).translate((0,0,-27)))
    b.p('Колодка выводов',(0,-24,-34))('plastic_black',rbox(22,10,8,1,(0,-R*.62,-13))); T=tf(_blade(6.3,9),Rx(180)); b.e('Вывод',(0,-24,-50))('zinc_white',[T.translate((x,-R*.62,-12.9)) for x in(-5.6,5.6)])
    if label: b('dial_mark' if 'black' in m else 'dial',tf(relief(label_fit(label,R*.5,R*.2),None,.35),Tr(0,0,15.8)@(Mir('x') if mirror else np.eye(4))))
    p=b.part(low=[(cyl(R*1.7,24,-8,n=14)+_loft_path(P[[k-9,k-1,-4,-1]],W[[k-9,k-1,-4,-1]],W[[k-9,k-1,-4,-1]],n=8),m)],kind='horn',h=3.2,mount=M,mouth=frame(P[-1],e,(1,0,0)),plug=frame((0,-R*.62,-13),(0,0,-1),(-1,0,0)))
    return p if not mirror else _mir(p)
def _mir(p):
    """зеркало детали по X вместе с рамками info"""
    q=p.tf(Mir('x')); S=Mir('x')
    for k,v in list(q.info.items()):
        if isinstance(v,np.ndarray) and v.shape==(4,4): q.info[k]=S@v@S
        elif isinstance(v,list) and v and isinstance(v[0],np.ndarray) and v[0].shape==(4,4): q.info[k]=[S@x@S for x in v]
    return q
# ═════════════ датчики и выключатели-датчики ═════════════
def _seatthr(M,P,L,taper=0.0):
    """резьбовой хвостовик М×P вниз от z=0 на L (taper — на сколько тоньше конец: трубная коническая) → Manifold"""
    s=fast._rod(round(float(M),2),round(float(P),2),round(float(L),2),0.0,round(P*.8,2),0.0,14 if M<13 else 18).translate((0,0,-L)); 
    return s if not taper else s.warp_batch(lambda V: np.stack([V[:,0]*(1+taper*V[:,2]/L/M),V[:,1]*(1+taper*V[:,2]/L/M),V[:,2]],1))
def _topterm(b,z,term,x=(0,),d=4,e=14.):
    """вывод сверху датчика: 'blade' — нож, 'screw' — шпилька с гайкой и шайбой, 'c2'… — колодка, None"""
    for i in x:
        if term=='screw': b.p('Вывод',(0,0,e+10),1)('zinc',cyl(d,11,z-.5,c2=.5,c=0,n=10).translate((i,0,0))); b.p('Шайба',(0,0,e+24))('zinc',cyl(d*2.2,.9,z+.6,n=12).translate((i,0,0))); b.p('Гайка',(0,0,e+32))('zinc',hexp(1.75*d,d*.75,ch=False).translate((i,0,z+1.5)))
        elif term=='blade': b.p('Вывод',(0,0,e+12))('zinc_white',_blade(6.3,9).translate((i,0,z-.3)))
def sensor_temp(M=16.7,L=30,S=19,d=11.5,term='screw',h=26,P=1.4,mat='brass'):
    """датчик температуры (ТМ100-В, ТМ111 — term='blade', S=22): резьба (по умолчанию К 3/8") вниз от z=0, гильза Ø d до −L, шестигранник S и изолятор с выводом вверх. z=0 — торец бобышки"""
    b=_B(); lt=min(12,L*.5); b(mat,_seatthr(M,P,lt,.7),rev([(0,-L),(d/2-1.5,-L),(d/2,-L+1.5),(d/2,-lt+.05),(0,-lt+.05)],16),cyl(S*.82,2.2,-.1,n=16),hexp(S,h*.36,2,both=True),rev([(0,1),(S*.40,1),(S*.40,h*.42),(S*.36,h*.50),(0,h*.50)],18)); zt=h*.72; b.p('Изолятор',(0,0,14))('plastic_black' if term!='screw' else 'carbon',cyl(S*.6,zt-h*.48,h*.48,c=0,c2=.8,n=16)); _topterm(b,zt,term)
    return b.part(low=[(cyl(M,lt,-lt,n=8)+cyl(d,L-lt+.1,-L,n=8)+cyl(S*1.08,h*.45,n=6)+cyl(S*.6,h*.4,h*.4,n=8),mat)],kind='sensor',h=0,M=M,L=L,S=S,top=Tr(0,0,zt),plug=Tr(0,0,zt))
def sensor_press(kind='switch',M=None,D=None,H=None,S=None,term=None,P=1.5):
    """датчик давления: резьба вниз от z=0. 'switch' — сигнализатор ММ111-В/ММ124 (шестигранник 24–27 и завальцованный изолятор); 'can' — датчик-реостат ММ355/18.3829 (стакан Ø D, высота H, винтовые клеммы). term: 'blade'|'screw'|None"""
    b=_B()
    if kind=='switch':
        M=M or 13.2; S=S or 24; D=D or S*.98; H=H or 34; term=term or 'screw'; lt=11; z1=3+H*.32; b('zinc_white',_seatthr(M,P,lt,.6)-cyl(3.4,lt+2,-lt-1,n=8),cyl(M+3,3.2,-.1,n=16),hexp(S,H*.32,3,both=True),rev([(0,z1-1),(D/2,z1-1),(D/2,z1+4.5),(D*.42,z1+6.6),(D*.40,z1+5),(0,z1+5)],24)); b.p('Изолятор',(0,0,14))('plastic_black',rev([(0,z1+3),(D*.41,z1+3),(D*.41,z1+5.4),(D*.32,z1+6.6),(D*.28,H-8),(D*.18,H-6),(0,H-6)],20)); _topterm(b,H-6.2,term)
        return b.part(low=[(cyl(M,lt,-lt,n=8)+cyl(S*1.1,z1+5,n=6),'zinc_white'),(cyl(D*.6,H-z1-9,z1+3,n=8),'plastic_black')],kind='sensor',h=0,M=M,S=S,top=Tr(0,0,H-6.2))
    M=M or 13.2; S=S or 17; D=D or 46; H=H or 46; term=term or 'screw'; lt=12; z0=11; R=D/2
    b('zinc_white',_seatthr(M,P,lt,.6)-cyl(3.4,lt+2,-lt-1,n=8),cyl(M+2.5,3,-.1,n=16),hexp(S,8,2.6,both=True),cyl(S*.8,4,9,n=14),rev([(0,z0),(R*.86,z0),(R,z0+2.4),(R,z0+7),(R+1.8,z0+7.6),(R+1.8,z0+10.6),(R-.6,z0+11),(R-.6,H-7),(R-3,H-4),(0,H-4)],36)); b.p('Изолятор',(0,0,14))('plastic_black',rbox(R*1.15,R*.62,5,2,(0,0,H-4.2)))
    _topterm(b,H+.6,term,(-R*.33,R*.33)); b('dial_mark',relief(label2('МПа 0–1,0' if D>40 else '12V',2.8),frame((0,-R+.75,H*.62),(0,-1,0),(1,0,0)),.35,.4))
    return b.part(low=[(cyl(M,lt+z0,-lt,n=8)+cyl(D+2,H-4-z0,z0,n=14),'zinc_white')],kind='sensor',h=0,M=M,S=S,top=Tr(0,0,H+.6))
def sensor_speed(kind='pulse',M=22,L=36,cable=0,plug=None):
    """датчик скорости. 'pulse' — импульсный (4202.3843) на привод спидометра: накидная гайка М22 у z=0, квадрат привода вниз, корпус с колодкой вверх; 'abs' — индуктивный датчик Ø16 (сердечник вниз на L, буртик z=0, отвод кабеля вбок). cable — длина кабеля с колодкой"""
    b=_B()
    if kind=='pulse':
        b.p('Гайка накидная',(0,0,-26))('zinc_white',hexp(27,15,-7,both=True)-cyl(M,9.5,-7.5,n=20)); b.p('Валик привода',(0,0,-46),1)('steel_bright',box(2.8,2.8,L*.7,(0,0,-L*.7+1)),cyl(8,5,-3.5,n=10)); b('plastic_black',rev([(0,7),(11,7),(16,10),(17,12),(17,34),(15.4,37),(0,37)],28),[tf(box(3,2,20,(0,16.6,13)),Rz(a)) for a in range(0,360,45)]); E=Tr(0,0,48 if cable else 55); lo=[(cyl(30,14,-7,n=6),'zinc_white'),(cyl(34,30,7,n=12)+box(18,10,E[2,3]-37,(0,0,37)),'plastic_black')]; h=0
        if cable: b.p('Втулка кабеля',(0,0,14))('rubber',rev([(0,36),(7,36),(7,39),(5.4,41),(4.2,48),(0,48)],14))
        else: b.put(connector(3,1,'m','black',blade=2.8,latch=True),Tr(0,0,36),'Разъём',(0,0,16))
    else:
        b('steel_bright',cyl(16,L,-L,c=.8,c2=0,n=20)-tube(18,15.2,2.6,-L*.55,n=20)); b.p('Головка',(0,0,16))('plastic_black',cyl(19,4,c2=.8,c=0,n=18),rbox(15,15,12,3,(0,0,3.5),c=1.5),tf(cyl(9.5,14,n=12),Tr(4,0,9)@Ry(90))); b.p('Сердечник',(0,0,-12))('steel_dark',cyl(5,1.4,-L-1.2,n=10)); E=Tr(18,0,9)@Ry(90); lo=[(cyl(16,L+4,-L,n=8),'steel_bright'),(box(16,16,16),'plastic_black')]; h=4
    if cable:
        p0=pt(E,(0,0,-2)); d=vec(E,(0,0,1)); q=[p0,p0+d*min(22,cable*.3),p0+d*cable*.45+np.array([cable*.35,0,-cable*.18 if kind=='pulse' else cable*.05]),p0+d*cable*.5+np.array([cable*.55,0,-cable*.45 if kind=='pulse' else -cable*.35])]; b.put(wire(spline(q,5),5,'black',(None,plug or connector(2,1,'f','black',blade=2.8).tf(Tr(0,0,-19))),r=0),None,'Кабель',d*(30 if kind=='pulse' else 24)+np.array([0,0,0 if kind=='pulse' else 16.]))
    return b.part(low=lo,kind='sensor',h=h,M=M,top=E,plug=E)
def switch_plunger(M=14,P=1.5,L=14,S=22,h=24,plunger='ball',term='blade',travel=5):
    """выключатель-датчик с нажимным штоком (ВК418 заднего хода/стоп-сигнала, ВК409): резьба вниз от z=0, на конце шток plunger 'ball' | 'pin' длиной travel, шестигранник S и изолятор с двумя выводами вверх"""
    b=_B(); b('zinc_white',_seatthr(M,P,L),cyl(S*.9,1.6,-.1,n=16),hexp(S,7,1.4,both=True),rev([(0,7),(S*.44,7),(S*.44,11.4),(S*.38,12.6),(0,12.6)],20)); b.p('Шарик' if plunger=='ball' else 'Шток',(0,0,-14),1)('steel_bright',ball(M*.52,(0,0,-L-M*.05),n=12) if plunger=='ball' else rev([(0,-L-travel),(M*.17,-L-travel),(M*.22,-L-travel+1),(M*.22,-L+1),(0,-L+1)],12))
    b.p('Изолятор',(0,0,14))('plastic_black',rev([(0,11),(S*.37,11),(S*.37,h-3),(S*.32,h-1),(0,h-1)],20)); z=h-1; d=S*.17
    if term=='blade': b.e('Вывод',(0,0,26))('zinc_white',[_blade(6.3,8.5).rotate((0,0,90)).translate((x,0,z-.3)) for x in(-d,d)])
    else: _topterm(b,z,'screw',(-d*1.2,d*1.2),3.5)
    return b.part(low=[(cyl(M,L,-L,n=8)+cyl(S*1.1,8,n=6),'zinc_white'),(cyl(S*.72,h-9,8,n=8),'plastic_black')],kind='sensor',h=0,M=M,S=S,top=Tr(0,0,z))
def fuel_sender(H=330,D=69,arm=210,level=.35,term='screw',bolts=5):
    """датчик уровня топлива (5402.3827, БМ158): фланец Ø D на z=0 с отверстиями bolts×Ø5,5 и клеммами вверх, штанга и реостат вниз, рычаг с поплавком; H — глубина бака, level 0..1 — положение поплавка. info: at — рамки винтов"""
    b=_B('Фланец'); A=[Tr(D*.41*math.cos(2*pi*i/bolts+.3),D*.41*math.sin(2*pi*i/bolts+.3),2.4) for i in range(bolts)]; b('zinc_white',rev([(0,0),(D/2,0),(D/2,2.4),(D*.27,2.4),(D*.24,6),(0,6)],32)-union([cyl(5.5,20,-9,n=10).transform(T[:3,:4]) for T in A])); b.p('Прокладка',(0,0,-10))('rubber',tube(D,D*.55,2.4,-2.4,n=28)-union([cyl(5.5,20,-9,n=10).transform(T[:3,:4]) for T in A])); b.p('Колодка выводов',(0,0,12))('plastic_black',rbox(26,15,4,2,(0,0,5.9))); _topterm(b,9.6,term,(-7,7))
    zb=-H*.52; b.p('Стойка',(0,0,-24))('zinc_white',_rope([(-8,0,1),(-8,0,zb)],2.6,8),box(20,1.2,H*.5+8,(-3,3.4,zb-6),'ccl')); b.p('Реостат',(0,-16,-24))('plastic_white',rbox(30,10,34,2,(2,-1.6,zb-16))); b.p('Ось рычага',(0,-34,-24))('brass',tf(cyl(9,3,n=14),frame((4,-6.6,zb),(0,-1,0)))); a=math.radians(-62+level*104); e=(4+arm*math.cos(a),-8.6,zb+arm*math.sin(a)); b.p('Рычаг',(0,-54,-24),1)('steel_bright',_rope(round_path([(4,-6.6,zb),(4,-8.6,zb),(e[0],e[1],e[2]),(e[0],e[1]+22,e[2])],4),1.25,7)); b.p('Поплавок',(0,-6,-24))('plastic_black',tf(rev([(0,-19),(13,-19),(15,-17),(15,17),(13,19),(0,19)],20),frame((e[0],e[1]+22,e[2]),(0,1,0))))
    b.p('Провод',(0,18,-24),1)('wire_red',_rope(spline([(-6,0,0),(-1,2,zb*.4),(-5,-3,zb*.8),(-4,-5,zb+14)],5),1.1,6)); b.p('Провод',(0,18,-24),1)('wire_black',_rope(spline([(6,0,0),(2,1,zb*.5),(4,-3,zb*.85),(6,-5,zb+14)],5),1.1,6))
    return b.part(low=[(cyl(D,3,n=14)+box(8,5,H*.52,(-5,2,zb)),'zinc_white'),(_bar((4,-8,zb),e,2.4),'steel_bright'),(tf(cyl(30,38,-19,n=8),frame((e[0],e[1]+22,e[2]),(0,1,0))),'plastic_black')],kind='sensor',h=2.4,at=A,top=Tr(0,0,9.6))
# ═════════════ аккумулятор ═════════════
def battery(w=189,l=513,h=230,plugs=6,terms='end',label='6СТ-132',color='black',lid=None,handles=True,maker='АКБ',spec='12V  132 А·ч'):
    """аккумуляторная батарея: дно z=0, габарит l по X (с ручками), w по Y, h по пробкам. terms: 'end' — оба вывода у торца +X («+» со стороны −Y), 'side' — у длинной стороны −Y по углам («+» справа), 'side-' — «+» слева, 'diag' — по торцам. plugs — пробок; наклейка на сторонах ±Y.
    info: plus, minus — рамки под клемму bat_term: Z вверх, кабель уходит по X наружу (F.add(…, bat_term('+'), at=[p.info['plus']]))"""
    b=_B('Бак'); eK=max(50.,.35*h); m=clr(color); ml=clr(lid) if lid else m; hl=h-(9. if plugs else 6.); hb=hl-32.; side=terms.startswith('side'); l=l-17. if handles else l
    b(m,rbox(l-7,w-7,hb,6),rbox(l-1,w-1,9,4),[box(4,w-3.4,hb-26,(x,0,18)) for x in np.linspace(-l/2+l/12,l/2-l/12,6)] if l>300 else None)
    c=rbox(l,w,hl-hb,5,(0,0,hb),c=2.5); zp=hl-15
    P={'end':((l/2-24,-w/2+28),(l/2-24,w/2-28)),'side':((l/2-28,-w/2+24),(-l/2+28,-w/2+24)),'side-':((-l/2+28,-w/2+24),(l/2-28,-w/2+24)),'diag':((l/2-26,0),(-l/2+26,0))}[terms]
    X_={k:(0,math.copysign(1,k[1]),0) if terms=='end' else (math.copysign(1,k[0]),0,0) for k in P}   # куда уходит кабель; ушки клеммы — внутрь выемки
    c=c-union([rbox(48 if terms=='end' else 80,(48 if side else 54) if terms!='end' else 80,40,3,(x+(math.copysign(5,x) if terms!='end' else 5),y+(math.copysign(5,y) if terms=='end' else -5 if side else 0),zp)) for x,y in P]); K=b.p('Крышка',(0,0,eK),1)(ml,c)
    lp=l-(96 if terms=='end' else 134 if terms=='diag' else 40); xc=-(22 if terms=='end' else 0); yc=14 if side else 0
    if plugs:
        K(ml,rbox(lp,46,4.5,6,(xc,yc,hl-.2),c=1.5)); b.e('Пробка',(0,0,eK+45),2)('plastic_yellow' if m=='plastic_white' else 'plastic_grey' if ml!='plastic_grey' else 'plastic_black',[(rev([(0,hl+4),(15,hl+4),(15,hl+7.5),(13.6,hl+9),(0,hl+9)],16)-box(21,3.4,3,(0,0,hl+6.8))-box(3.4,21,3,(0,0,hl+6.8))-cyl(2,9,hl+5,n=6)).translate((xc+(i-(plugs-1)/2)*lp/plugs,yc,0)) for i in range(plugs)])
    inf={}
    for (x,y),s,d in zip(P,'+-',(19.5,17.9)): b.p('Вывод «плюс»' if s=='+' else 'Вывод «минус»',(0,0,eK+30),2)('solder',rev([(0,zp-2),(14,zp-2),(14,zp+2),(d/2,zp+2),(d/2-.97,zp+19.5),(d/2-1.7,zp+20.3),(0,zp+20.3)],20).translate((x,y,0))); inf['plus' if s=='+' else 'minus']=frame((x,y,zp+2.2),(0,0,1),X_[x,y])
    for (x,y),s in zip(P,'+-'): K('label_red' if s=='+' else 'plastic_black' if ml=='plastic_white' else 'label',relief(icon2('plus' if s=='+' else 'minus',17),Tr(x-math.copysign(38 if terms=='end' else 48,x),y+(4 if side else math.copysign(4,y) if abs(y)>1 else 0),hl),.8,.3)) if terms!='diag' or not plugs else None
    if handles:
        for sg in(-1,1): b.p('Ручка',(sg*36,0,eK))(ml,box(12,w*.52,5,(sg*(l/2-7),0,hb+4)).translate((sg*9,0,0)),[box(18,5,12,(sg*(l/2-1),y,hb+3)) for y in(-w*.26,w*.26)])
    if label:
        lw,lh=min(l*.62,250),hb*.62; zc=hb*.52
        for sg in(-1,1):
            F=frame((0,sg*(w/2-(1.7 if l>300 else 3.5)-.05),zc),(0,sg,0),(-sg,0,0)); T=lambda x,y: F@Tr(x,y,.5); NK=b.p('Наклейка',(0,sg*36,0),2)('label',tf(rbox(lw,lh,.55,4,(0,0,0)),F)); NK('label_red',tf(rbox(lw-6,lh*.30,.25,2,(0,lh*.30,.45)),F)); NK('label',relief(label_fit(maker,lw*.5,lh*.17),T(-lw*.18,lh*.30)@Tr(0,0,.18),.15)); NK('dial',relief(label_fit(label,lw*.84,lh*.30),T(0,-lh*.06),.15),relief(label_fit(spec,lw*.62,lh*.12),T(-lw*.1,-lh*.36),.15))
            NK('label_red',relief(icon2('hazard',lh*.2),T(lw*.38,-lh*.36),.15))
    return b.part(low=[(rbox(l-3,w-3,hb,5),m),(box(l,w,hl-hb,(0,0,hb)),ml)]+([(box(lw,.8,lh,(0,sg*(w/2-1.4),zc-lh/2)),'label') for sg in(-1,1)] if label else [])+[(cyl(17,20,zp,n=8).translate((x,y,0)),'solder') for x,y in P],kind='battery',h=h,**inf)
# ═════════════ катушки, моторы, клапаны ═════════════
def coil(D=34,L=42,d=12,wire_d=1.2,leads=22,mat='copper_wire'):
    """катушка (обмотка на каркасе): ось Z, z=0..L, наружный Ø D, отверстие Ø d; видны витки провода wire_d; leads — длина двух выводов вверх"""
    b=_B('Каркас'); t=max(1.6,D*.06); R=D/2; r=R-max(1.2,.09*D); k=max(3,min(22,int((L-2*t)/wire_d))); p=(L-2*t)/k; b('plastic_white',tube(D,d,t,n=28),tube(D,d,t,L-t,n=28),tube(d+2.6,d,L,n=20)); Q=[(d/2+1.2,t)]
    for i in range(k): z=t+p*i; Q+=[(r-.42*p,z),(r-.03*p,z+.3*p),(r-.03*p,z+.7*p)]
    b.p('Обмотка',(0,0,L+12))(mat,rev(Q+[(r-.42*p,L-t),(d/2+1.2,L-t)],20))
    if leads: [b.p('Вывод',(0,0,L+30),1)(c,_rope(spline([(sg*r*.5,-r*.72,L-t-2),(sg*r*.5,-r*.8,L+3),(sg*r*.6,-r*.7,L+leads)],4),1.,6)) for c,sg in(('wire_red',-1),('wire_black',1))]
    return b.part(low=[(cyl(D-3,L-2,1,n=12),mat),(tube(D,d,t,n=12)+tube(D,d,t,L-t,n=12),'plastic_white')],kind='coil',h=L)
def motor(D=80,L=110,shaft=(8,24),flange=None,vents=True,leads='c2',color='zinc_white',label=None,bolts=2,rear=None,flat=True):
    """электродвигатель коллекторный (отопитель, стеклоочиститель, вентилятор): ось Z, корпус z=0..L, вал (Ø,длина) вверх из передней крышки z=L; шпильки М5 bolts у передней крышки. flange=Ø или (Ø,отв.Ø,число) — фланец у z=L; shaft=None — без вала; rear=(Ø,длина) — второй конец вала вниз;
    leads — 'c2'/None: провода с колодкой сзади; vents — окна на задней крышке. info: front — рамка торца, at — рамки шпилек/отверстий"""
    b=_B(); R=D/2; m=color if color in MATS else clr(color,'paint'); n=min(44,seg(R)); e=max(9,.14*L); ri=R-2.2; zf=2.3*L; b(m,rev([(ri,e*.6),(R,e*.6),(R,L-e*.7),(ri,L-e*.7)],n)); b.p('Крышка задняя',(0,0,-.55*L))(m,rev([(0,0),(R*.72,0),(R*.95,e*.35),(R+1.1,e*.7),(R+1.1,e*1.1),(R,e*1.1),(R,e*.6),(R-3,e*.6),(R*.7,e*.42),(0,e*.42)],n)-(union([tf(rbox(R*.30,R*.16,e,R*.07,(R*.52,0,-.2)),Rz(a)) for a in range(0,360,60)])^cyl(D,e*.5,-.1,n=12) if vents else Manifold()))
    b.p('Крышка передняя',(0,0,zf))('zinc' if m!='zinc' else 'zinc_white',rev([(0,L-e*.45),(R*.6,L-e*.45),(R-3,L-e*.7),(R,L-e*.7),(R,L-e*1.1),(R+1.2,L-e*1.1),(R+1.2,L-e*.55),(R*.93,L-e*.15),(R*.34,L),(R*.30,L+3.5),(0,L+3.5)],n)); A=[]
    if flange: fd,fh,fn=flange if isinstance(flange,(tuple,list)) else (flange,5.5,4); b.p('Фланец',(0,0,zf+.25*L),-1)('zinc_white',ext(circ2(fd,n=n)-circ2(D*.7,n=n)-union2([circ2(fh,(fd*.5-fh*1.1,0),10).rotate(360*i/fn+15) for i in range(fn)]),2.5,L-2.4)); A=[Rz(360*i/fn+15)@Tr(fd*.5-fh*1.1,0,L+.1) for i in range(fn)]
    elif bolts: A=[Rz(360*i/bolts+90)@Tr(R*.72,0,L-e*.1) for i in range(bolts)]; b.e('Шпилька',(0,0,zf+.16*L),2)('zinc',[tf(cyl(5,16,-6,c2=.6,c=0,n=10),T) for T in A]); b.e('Гайка',(0,0,zf+.16*L+26),1)('zinc',[tf(hexp(8,3.6),T@Tr(0,0,.1)) for T in A])
    d,ls=shaft or (0,0)
    dv=max(5.,.16*R) if not shaft else d; za=L-1.6*e; zk=.22*L; hk=.13*L; ra=.62*ri
    b.p('Якорь',(0,0,1.15*L))('steel_dark',tube(2*ra,dv,za-.37*L,.37*L,n=20))('copper_wire',tube(1.72*ra,dv,.05*L,.32*L,c=.02*L,n=16),tube(1.72*ra,dv,.05*L,za,c=.02*L,n=16)); b.p('Коллектор',(0,0,.95*L))('brass',tube(.6*R,dv,hk,zk-hk/2,n=20))
    b.e('Магнит',('r',1.3*R))('phosphate',[ext(sector2(2*ri-.2,q-58,q+58,2*ra+1.6,12),za-.35*L,.35*L) for q in(110,290)]); [b.p('Щётка',('r',.75*R),1)('carbon',tf(box(5,min(8,hk),.36*R,(0,0,.3*R)),Rz(q)@Tr(0,0,zk)@Ry(90)@Rz(90))) for q in(20,200)]
    VL=b.p('Вал',(0,0,1.65*L),3)
    if rear or not shaft: VL('steel_bright',cyl(dv,L-.65*e-(2.9 if rear else .45*e),2.9 if rear else .45*e,n=14))
    if shaft: s=cyl(d,ls+4+(.9*L if not rear else 0),.1*L if not rear else L,c=0,c2=min(.8,d*.1),n=16); s=s-box(d,d,ls*.6,(d*.36,0,L+4+ls*.42),'lcl') if flat and d>=5 else s; VL('steel_bright',s); b.p('Втулка',(0,0,zf+14),2)('bronze',tube(d+5,d+.3,1.2,L+3.2,n=14))
    if rear: VL('steel_bright',cyl(rear[0],rear[1]+3,-rear[1],c=.5,c2=0,n=14)); b.p('Втулка',(0,0,-.55*L-14),2)('bronze',tube(rear[0]+5,rear[0]+.3,1.2,-1,n=14))
    for a in(20,200): b.p('Колпачок щёткодержателя',('r',1.35*R),1)('plastic_black',tf(cyl(9,5,c2=.6,c=0,n=12)-box(9,1.4,2,(0,0,4)),Rz(a)@Tr(R-1.5,0,L*.22)@Ry(90)))
    if label: F=frame((0,-R,L*.55),(0,-1,0),(0,0,1)); k=R*.2; NK=b.p('Табличка',(0,-.45*R-10,0),1)('label',tf(ext(rect2(L*.44,D*.46,2),k+2,-k),F)^tube(D+.6,D,L,n=n)); NK('dial',tf(ext(label_fit(label,L*.38,D*.32),k+2,-k),F)^tube(D+1,D-1,L,n=n))
    lo=[(cyl(D,L,n=14),m)]+([(cyl(d,ls+4,L,n=6),'steel_bright')] if shaft else []); pl=None
    if leads:
        ll=60; b.p('Втулка провода',(0,0,-.55*L-12),2)('rubber',cyl(9,4,-1.6,n=12).translate((0,-R*.78,1.2))); E=(0,-R*.78-6,-ll); p=connector(int(re.sub(r'\D','',str(leads)) or 2),1,'m','white') if isinstance(leads,str) else connector(2,1,'m','white'); T=frame(E,(0,0,-1),(1,0,0))@Tr(0,0,-p.info['H']); b.put(p,T,'Разъём',(0,0,-.55*L-50)); pl=frame(E,(0,0,-1),(1,0,0)); lo+=[(tf(x,T),y) for x,y in p.low]
        for i,(x,y) in enumerate(p.info['cells'][:4]): q=pt(T,(x,y,6)); b.p('Провод',(0,0,-.55*L-28),3)(WIRES[i],_rope(spline([(x*.25,-R*.78,1),(x*.3,-R*.78,-6),(q[0]*.8,-R*.78-3,(q[2]-4)*.55),(q[0],q[1],q[2]+9),q],4),1.3,7))
    return b.part(low=lo,kind='motor',h=L,front=Tr(0,0,L),at=A,plug=pl if pl is not None else Tr(0,0,0),axis=Tr(0,0,L+3.5+ls))
def solenoid_valve(d=8,L=64,D=30,H=38,port='barb',body='brass',plug='blade',mount=True,label='12V',ways=2):
    """электромагнитный клапан (ЭМ19, ЭКТ12, ПЭКТ): корпус с каналом вдоль X на оси z=0, катушка Ø D высотой H вверх (+Z) с гайкой и выводами. port 'barb' — ёлочка под шланг Ø d, 'thread' — резьба М(d+6); ways=3 — третий штуцер вниз; mount — скоба на стороне −Y.
    info: a, b — рамки концов штуцеров (+Z наружу), c — третий, mount — отверстие скобы, plug — выводы"""
    b=_B(); S=max(18,d+12); z1=S/2+3; g=.62*d; B=rbox(S+2,S,S*.5+z1,2,(0,0,-S*.5)); l=(L-S-2)/2+1
    if port=='barb': st=rev([(0,-1),(d*.62,-1),(d*.62,l*.22)]+[p for i in range(3) for p in((d*.40,l*(.24+.24*i)),(d*.56,l*(.26+.24*i)),(d*.44,l*(.44+.24*i)))]+[(d*.40,l),(0,l)],16)
    else: st=hexp(d+8,l*.35)+fast._rod(d+6.,1.5 if d<8 else 2.0,round(l*.68,2),0.0,0.0,.9,14).translate((0,0,l*.33))
    P=[frame((S/2+1,0,0),(1,0,0),(0,1,0)),frame((-S/2-1,0,0),(-1,0,0),(0,1,0))]+([frame((0,0,-S*.5),(0,0,-1),(1,0,0))] if ways==3 else []); B=union([B]+[tf(st,T) for T in P])-tf(cyl(g,L+4,-L/2-2,n=12),Ry(90)); B=B-cyl(g,60,-60,n=12) if ways==3 else B
    b(body if body in MATS else clr(body),B,cyl(D*.5,z1-S*.5+2,S*.4,n=16)); eM=12 if mount else 0; b.p('Кожух',(0,0,eM+2*H+16))('zinc_white',rev([(D*.12,z1),(D/2-1,z1),(D/2,z1+1),(D/2,z1+H-1),(D/2-1,z1+H),(D*.12,z1+H)],28)-box(D*.62,D,H*.62,(0,-D*.72,z1+H*.19))-cyl(D-2.4,H-2,z1+1,n=24)); CO=b.p('Катушка',(0,0,eM+H+8))('plastic_black',tube(D-2.4,D*.24,H-2,z1+1,n=24)); b.p('Сердечник',(0,0,eM+6),1)('steel_bright',cyl(D*.236,H-1.6,z1+1.2,n=12)); b.p('Гайка',(0,0,eM+2*H+52))('zinc',hexp(max(10,round(D*.42)),4.4,z1+H-.05)); b.p('Шпилька',(0,0,eM+2*H+34),1)('zinc',cyl(D*.22,8,z1+H,c2=.6,c=0,n=12))
    F=frame((0,D/2-1.5,z1+H*.30),(0,1,0),(1,0,0)); b.p('Колодка выводов',(0,16,eM+H+8))('plastic_black',tf(rbox(17,11,8,1.4),F))
    if plug=='blade': b.e('Вывод',(0,30,eM+H+8))('zinc_white',[tf(_blade(6.3,9),F@Tr(x,0,7.8)@Rz(90)) for x in(-4.6,4.6)])
    if label: CO('dial_mark',tf(ext(label_fit(label,D*.5,H*.2),D*.4,-D*.3),frame((0,-D/2+1.2,z1+H*.52),(0,-1,0),(1,0,0)))^tube(D-1.6,D-4,H,z1,n=28))
    inf={}
    if mount: k=ext(hull2([rect2(D*.9,8,1,(0,-S*.10)),rect2(20,2,1,(0,-S/2-12))])-circ2(D*.26,(0,0),14)-slot2(9,6.4,0,(0,-S/2-7)),2,z1-1.9); b.p('Скоба',(0,0,eM))('zinc',k); inf['mount']=Tr(0,-S/2-7,z1)
    return b.part(low=[(box(L,d*1.1,d*1.1,(0,0,0),'ccc')+box(S,S,S,(0,0,-S/2)),body if body in MATS else clr(body)),(cyl(D,H,z1-.2,n=12),'zinc_white')],kind='valve',h=2,a=P[0]@Tr(0,0,l),b=P[1]@Tr(0,0,l),plug=F@Tr(0,0,8),**({'c':P[2]@Tr(0,0,l)} if ways==3 else {}),**inf)
# ═════════════ связь, коробки, прочее ═════════════
def antenna(L=900,tilt=25,base=34,whip='rod',cable=0):
    """антенна: основание Ø base на панели z=0, штырь длиной L с наклоном tilt° к −X, внизу резьба М8 с гайкой. whip 'rod' — телескоп/прут с шариком, 'helix' — гибкий с навивкой. cable — длина кабеля вниз со штекером"""
    b=_B('Основание'); R=base/2; b.p('Прокладка',(0,0,-10))('rubber',tube(base,9,1.6,n=24)); b('plastic_black',rev([(0,1.6),(R,1.6),(R,3.4),(R*.86,7),(R*.50,14),(R*.42,17),(0,17)],24)); b.p('Шпилька',(0,0,-24),1)('zinc',fast._rod(8.,1.25,18.,0.0,.8,0.0,12).translate((0,0,-17.5))); b.p('Гайка',(0,0,-56))('zinc',hexp(13,5).translate((0,0,-8.2))); b.p('Шайба',(0,0,-44))('zinc',tube(19,8.4,1.6,-3.4,n=16)); T=Tr(0,0,16)@Ry(-tilt); b.p('Держатель',vec(T,(0,0,20)),1)('chrome',tf(rev([(0,-3),(4,-3),(4.4,0),(4.4,9),(3,13),(0,13)],14),T))
    if whip=='rod': [b.p('Колено',vec(T,(0,0,40+26*i)),i)('chrome',tf(cyl(5.2-1.4*i,L/3+4,11+i*L/3-2*(i>0),n=8,c2=.4,c=0),T),tf(ball(6,(0,0,11+L),n=8),T) if i==2 else None) for i in range(3)]
    else: k=int(max(6,min(40,L/9))); g=lambda u: 2.6-.9*u; b.p('Штырь',vec(T,(0,0,40)))('plastic_black',tf(rev([(0,11),(2.6,11)]+[(g((i+f)/k)+dr,11+L*(i+f)/k) for i in range(k) for f,dr in((.0,0),(.3,.55),(.6,0))]+[(1.7,11+L),(0,11+L)],8),T),tf(ball(6.4,(0,0,11+L),n=8),T))
    if cable: b.put(wire([(0,0,-16),(0,0,-40),(cable*.3,0,-cable*.5),(cable*.35,0,-cable)],4.6,'black',(None,'pin'),30),None,'Кабель',(0,0,-76))
    return b.part(low=[(cyl(base,14,n=10,d2=base*.5),'plastic_black'),(tf(cyl(4,L+12,n=5),T),'chrome')],kind='antenna',h=1.6,tip=T@Tr(0,0,11+L))
def speaker(D=130,depth=52,grille=True,holes=4,color='black',square=False):
    """динамик (громкоговоритель): рамка на панели z=0, диффузор и магнит назад (−Z), защитная решётка вперёд (+Z). grille=False — видны диффузор и колпачок. info: at — рамки винтов, cut — Ø выреза"""
    b=_B('Диффузородержатель'); R=D/2; m=clr(color); A=[Tr(*(np.array([math.cos(a),math.sin(a)])*(R*.92 if not square else R*1.22)),2) for a in np.arange(holes)*2*pi/holes+pi/4]; o=(rect2(D,D,R*.24) if square else circ2(D,n=48)); H=union([cyl(4.6,20,-9,n=8).transform(T[:3,:4]) for T in A])
    b('zinc_white',ext(o-circ2(D*.80,n=40),2)-H,rev_sheet([(R*.80,.8),(R*.80,-6),(R*.42,-depth*.56),(R*.22,-depth*.60)],1.2,n=40)-union([tf(box(R*.34,R*.36,depth,(R*.62,0,-depth*.5),'ccc'),Rz(60*i)) for i in range(6)])); b.p('Магнит',(0,0,-26))('steel_dark',cyl(D*.56,depth*.26,-depth*.86,c=1,n=32)); b.p('Фланец магнита',(0,0,-44))('steel_dark',cyl(D*.44,depth*.14+1,-depth,c=1,c2=0,n=28)); b.p('Подвес',(0,0,30))('rubber',torus(D*.74,5,1.0,n=32,m=6)); b.p('Диффузор',(0,0,depth*.4+4))('paper' if color!='black' else 'plastic_black',rev([(R*.70,.2),(R*.72,1.2),(R*.20,-depth*.36),(R*.16,-depth*.36)],36)); b.p('Колпачок',(0,0,depth*.8+16))('zinc_white' if color=='black' else 'plastic_black',ball(R*.42,(0,0,-depth*.36-R*.02),n=16)^box(D,D,R,(0,0,-depth*.36)))
    b.e('Вывод',(0,-18,0))('brass',[box(6.3,.8,9,(x,-R*.5,-depth*.72),'ccl') for x in(-7,7)]); b.e('Винт',(0,0,depth*.8+70))('zinc',[tf(_scr(4,0,n=8),T@Tr(0,0,2.4 if grille else 0)) for T in A])
    if grille:
        g=ext(o-circ2(D*.78,n=36),2.6,1.95)-H; dome=lambda q: 4.2+7*(1-(q/(R*.8))**2); k=max(5,min(9,int(R/8.5)))
        b.p('Решётка',(0,0,depth*.8+42))(m,union([g,cyl(R*.22,1.6,dome(0)-1,n=12)]+[rev([(q-1.5,dome(q)-1.2),(q+1.5,dome(q)-1.2),(q+1.2,dome(q)+.8),(q-1.2,dome(q)+.8)],16 if q<R*.45 else 28) for q in np.linspace(R*.22,R*.79,k)]+[tf(on('xz',ext(poly2([(R*.05,dome(0)-2.4)]+[(q,dome(q)-2.4) for q in np.linspace(R*.3,R*.82,4)]+[(q,dome(q)-.9) for q in np.linspace(R*.82,R*.05,4)]),2.4,-1.2)),Rz(60*i)) for i in range(6)]))
    return b.part(low=[(ext(o,4),m),(cyl(D*.8,depth*.6,-depth*.6,n=12),'zinc_white'),(cyl(D*.56,depth*.42,-depth,n=10),'steel_dark')],kind='speaker',h=2,at=A,cut=D*.84)
def box_lid(w=120,l=160,h=60,screws=4,t=2.5,color='black',lid=None,part='both',ears=2,glands=(),label=None,metal=False,r=6,ribs=True,with_screws=True):
    """коробка с крышкой на винтах (распредкоробка, щиток, блок управления): дно на стене z=0, крышка +Z; w по X, l по Y, h — полная высота. ears — крепёжных ушек (0|2|4) по ±Y; glands=[(сторона,сдвиг,Ø),…] — кабельные вводы, сторона '+x','-x','+y','-y';
    part: 'both' | 'box' | 'lid' (в общих осях); with_screws=False — без винтов крышки. metal=True — штампованная стальная (окрашенная). info: at — рамки ушек, screws — рамки винтов крышки, glands — рамки вводов"""
    b=_B(); m=(color if color in MATS else clr(color,'paint' if metal else 'plastic')); ml=m if lid is None else (lid if lid in MATS else clr(lid)); hl=max(6,h*.16) if not metal else 8; zl=h-hl; A=[]; q=(w/2-t-4,l/2-t-4); S=[Tr(x,y,h) for x,y in {1:[(0,0)],2:[(0,q[1]),(0,-q[1])],4:[(sx*q[0],sy*q[1]) for sx in(-1,1) for sy in(-1,1)],6:[(sx*q[0],sy*q[1]) for sx in(-1,1) for sy in(-1,0,1)]}.get(screws,[])]; G=[]
    for s,o,d in glands: a={'+x':0,'+y':90,'-x':180,'-y':270}[s]; T=Tr(*{'+x':(w/2,o),'-x':(-w/2,o),'+y':(o,l/2),'-y':(o,-l/2)}[s],max(d*.5+t+5,zl*.5))@Rz(a)@Ry(90); G.append((T,d))
    if part!='lid':
        o=rect2(w,l,r); e=[o]
        if ears: E=[(sx*(w/2-10),sy*(l/2+7)) for sy in(-1,1) for sx in((-1,1) if ears>2 else (0,))]; A=[Tr(x,y,3) for x,y in E]; e+=[hull2([circ2(14,p,16),rect2(20,4,0,(p[0],p[1]-math.copysign(9,p[1])))]) for p in E]
        s=union(ext(union2(e),3) if ears else ext(o,3),ext(o-rect2(w-2*t,l-2*t,max(.6,r-t)),zl),ext(rect2(w-2*t-.5,l-2*t-.5,max(.6,r-t))-rect2(w-2*t-2.6,l-2*t-2.6,max(.4,r-t-1)),zl+1.6-4,4),[cyl(8,zl-1,n=12).translate((T[0,3],T[1,3],0)) for T in S]); s=diff(s,[cyl(5.4,20,-9,n=10).translate((T[0,3],T[1,3],0)) for T in A],[cyl(3.2,14,zl-12,n=8).translate((T[0,3],T[1,3],0)) for T in S],[tf(cyl(d+.6,t*4,-t*2,n=14),T) for T,d in G]); b(m,s)
        for T,d in G: b.p('Ввод кабельный',vec(T,(0,0,22)))('plastic_grey' if m!='plastic_grey' else 'plastic_black',tf(hexp(d*1.75,4.5)+hexp(d*1.6,8,6)+cyl(d*1.35,8,-3,n=14)-cyl(d,40,-9,n=12),T))
    if part!='box':
        c=rbox(w+1.6,l+1.6,hl,r+.8,(0,0,zl),c=1.4)-ext(rect2(w-2*t,l-2*t,max(.6,r-t)),hl-t,zl-.01); c=union(c,[cyl(9,hl-1,zl+.02,n=12).translate((T[0,3],T[1,3],0)) for T in S]); c=diff(c,[cyl(7.6,9,h-2.4,n=12).translate((T[0,3],T[1,3],0))+cyl(4,60,-9,n=8).translate((T[0,3],T[1,3],0)) for T in S])
        if ribs and not metal: c=union(c,[ext(rect2(w*.62,2,.9,(0,y)),1.3,h-.1) for y in np.linspace(-l*.26,l*.26,5) if not label or abs(y)>l*.12])
        KR=b.p('Крышка',(0,0,.5*h+16))(ml,c); b.e('Винт',(0,0,.5*h+42),1)('zinc',[_scr(4,10,n=10).translate((T[0,3],T[1,3],h-2.5)) for T in S] if with_screws else None)
        if label: KR('label' if 'black' in ml else 'dial',relief(label_fit(label,w*.66,l*.16),Tr(0,0,h),.3))
    return b.part(low=([(box(w,l,zl),m)] if part!='lid' else [])+([(box(w+1.6,l+1.6,hl,(0,0,zl)),ml)] if part!='box' else []),kind='box',h=3,at=A,screws=S,glands=[T for T,_ in G])
def flex_shaft(path,D=11,nut=(30,19),style='rib',r=70,color='hose',core=2.8,tip=22):
    """вал гибкий спидометра (ГВ300-Ж): оболочка Ø D по точкам path; крайние точки — торцы накидных гаек nut=(Ø|S,длина), style 'rib' — ребристая рукой / 'hex' — под ключ; из гаек выступает квадрат троса core×core на tip"""
    b=_B('Оболочка'); C=Curve(path,r); S,ln=nut; q=C.strand(ln*.7,C.L-ln*.7); b(color,_rope(q,D/2,12)); m='zinc_white' if style=='hex' else 'plastic_black'
    E=(hexp(S,ln,-ln,both=True) if style=='hex' else rev([(0,-ln),(S*.42,-ln),(S*.46,-ln+1.6),(S*.46,-1.2),(S*.44,0),(0,0)],24)+union([tf(box(S*.09,S*.085,ln*.72,(0,S*.45,-ln*.86)),Rz(22.5*i)) for i in range(16)]))-cyl(S*.72,ln*.62,-ln*.62+.01,n=20)
    F=rev([(0,-ln-26),(D/2+1.1,-ln-26),(D/2+1.1,-ln-20.6),(D/2+.6,-ln-20),(D/2+.6,-ln-18),(D/2+1.4,-ln-17),(D/2+2.2,-ln-9),(S*.36,-ln+.2),(0,-ln+.2)],18)
    for k in(0,1): T=C.out(k); O=lambda x: vec(T,(0,0,x)); b.p('Гайка накидная',O(34))(m,tf(E,T)); b.p('Наконечник оболочки',O(14))('zinc_white',tf(F,T),tf(tube(S*.70,S*.52,ln*.5,-ln*.62,n=20),T)); b.p('Трос',O(64),1)('steel_bright',tf(box(core,core,ln*.62+tip+1,(0,0,-ln*.62-1)),T))
    return b.part(low=[(_rope(q[::2] if len(q)>9 else q,D/2,5),color)]+[(tf(cyl(S,ln,-ln,n=8),C.out(k)),m) for k in(0,1)],kind='wire',L=round(C.L,1),D=D)
def power_socket(D=44,depth=42,open_=0,holes=3):
    """розетка переносной лампы (ПС500): фланец Ø D на панели z=0 с винтами, пружинная крышка на шарнире (сверху, +Y) закрыта или открыта на open_°, стакан и выводы в −Z. info: at — рамки винтов, cut — Ø выреза"""
    b=_B(); R=D/2; A=[Rz(360*i/holes-90)@Tr(R-4.6,0,2.4) for i in range(holes)]; di=D*.46; b('zinc_white',(rev([(0,0),(R,0),(R,2.4),(R-9,2.4),(R-9.6,5),(di/2-1,5),(di/2-1,.5),(0,.5)],32)-union([tf(cyl(4.4,20,-9,n=10),T) for T in A]))-cyl(di,40,-20,n=20),tube(di+4,di,depth*.72,-depth*.72+.3,n=22),box(5,4,6,(-5,R*.60,2)),box(5,4,6,(5,R*.60,2))); b.e('Винт',(0,0,30),1)('zinc',[tf(_scr(4,0,n=10),T) for T in A]); b.p('Ось крышки',(26,0,0),1)('zinc',tf(cyl(2,16,-8,n=8),Tr(0,R*.62,6.6)@Ry(90)))
    H=Tr(0,R*.62,6.6)@Rx(open_)@Tr(0,-R*.62,-6.6); b.p('Изолятор',(0,0,-16))('plastic_black',cyl(di+3,depth*.28,-depth,c=1,c2=0,n=20)); b.p('Крышка',vec(H,(0,0,20)))('zinc_white',tf(rev([(0,5.1),(R-9.2,5.1),(R-8.2,6),(R-8.4,8.4),(R*.34,9.6),(0,9.6)],26)+box(9,8,2.2,(0,R*.52,5.4))+box(9,7,1.6,(0,-R*.66,6.4)),H)); b.p('Контакт',(0,0,-16-.6*depth),1)('brass',cyl(4,depth*.5,-depth*.8,n=10)); b.e('Вывод',(0,0,-32))('brass',[_blade(6.3,8).rotate((180,0,0)).translate((x,0,-depth+.3)) for x in(-5,5)])
    return b.part(low=[(cyl(D,3,n=14)+cyl(D*.55,6,3,n=10)+cyl(di+4,depth,-depth,n=10),'zinc_white')],kind='socket',h=2.4,at=A,cut=di+5,plug=frame((0,0,-depth),(0,0,-1),(-1,0,0)))
