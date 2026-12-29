"""rot.py — детали вращения и передачи: подшипники, шестерни, валы, шлицы, шкивы и ремни, уплотнения, пружины, чехлы, кольца, крыльчатки, ручки.
    from registry import *; from rot import *          (core и fast импортируются отдельно; мм, градусы; справка с примерами — docs/rot.md)
СОГЛАШЕНИЯ
 • Ось детали — Z, нижний торец z=0, тело вверх (z=0..h), если в докстринге не сказано иное. Всё возвращает Part, кроме отмеченных * (Manifold/CrossSection — заготовки и вырезы).
 • info['h'] — толщина/длина вдоль оси (для пакета крепежа), d, D — внутренний и наружный Ø. proxy шестерён и шлицев — по делительному Ø: сцепленные детали не дают «пересечений» в check.py.
 • bore — Ø отверстия, key=True|(b,t2) — шпоночный паз по ГОСТ 23360 (на +X), spline=(z,d,D,b) прямобочные | (D,m[,z]) эвольвентные | строка '10x46x54x9', hub=(D,L[,z0]) — ступица, top/bot=[ступени] — вал заодно с деталью вверх/вниз.
 • Зуб №0 (шлиц, лопасть, паз) — на +X. hand/helix: + правый, − левый. Свои отверстия и приливы: cut(p,тела), fuse(p,тела).
 • Составные детали собраны через core.asm: кольца, шарики, половины сепаратора, лопасти, заклёпки, манжета и пружина сальника — отдельные именованные части (первое тело — основное; cut/fuse имена сохраняют).
ОГЛАВЛЕНИЕ
 подшипники  brg('60206') brg_dims BRG BRG_APPROX | ball_bearing roller_bearing taper_bearing needle_bearing thrust_bearing release_bearing joint_bearing
 валы        shaft([(d,L,{опции}),…]) knurl cam2* key_dims key_cut* KEY
 шлицы       spline_hub spline_rod* spline_cut* spline2*
 шестерни    gear ring_gear sector_gear rack rack_cut* gear2* | mate(g1,g2,азимут) — матрица сцепленной шестерни (и конической, и на рейке)
 конические  bevel_gear (сателлиты) spiral_bevel final_drive (главная передача, гипоидная) diff_frames
 винтовые    worm screw_rod
 прочее      sprocket ratchet jaws | dog_ring sync_ring sync_sleeve synchronizer
 ремни       pulley sheave vbelt belt_path belt_fit BELT
 уплотнения  oil_seal garter_spring oring felt_ring cup_seal | boot — чехлы и пыльники
 пружины     spring spring_ext spring_tor belleville wave_washer diaphragm_spring
 кольца      piston_ring snap_ring wire_ring
 крыльчатки  fan impeller blower
 ручки       knob_turn handwheel
 общие       cut fuse"""
__all__='''brg brg_dims BRG BRG_APPROX ball_bearing roller_bearing taper_bearing needle_bearing thrust_bearing release_bearing joint_bearing shaft knurl cam2 key_dims key_cut KEY spline_hub spline_rod spline_cut spline2
gear ring_gear sector_gear rack rack_cut gear2 mate bevel_gear spiral_bevel final_drive diff_frames worm screw_rod sprocket ratchet jaws dog_ring sync_ring sync_sleeve synchronizer pulley sheave vbelt belt_path belt_fit BELT
oil_seal garter_spring oring felt_ring cup_seal boot spring spring_ext spring_tor belleville wave_washer diaphragm_spring piston_ring snap_ring wire_ring fan impeller blower knob_turn handwheel cut fuse'''.split()
# ───────────── общие мелочи ─────────────
import re, math
from functools import lru_cache
import numpy as np
from core import *
from core import _T
import fast
from fast import rod,tap,PITCH,near
def _n(D,lo=12,hi=72): return int(min(hi,max(lo,seg(abs(D)/2))))
def _clip(x,a,b): return max(a,min(b,x))
def _around(s,n,a0=0):
    """n копий тела s вокруг оси Z с шагом 360/n"""
    return Manifold.batch_boolean([s.rotate((0,0,a0+360*i/n)) for i in range(n)],OpType.Add)
def _main(s,k=.002):
    """убрать осколки булевых операций (меньше доли k от основного куска)"""
    D=s.decompose()
    if len(D)<2: return s
    V=[abs(q.volume()) for q in D]; m=max(V); L=[q for q,v in zip(D,V) if v>k*m]; return L[0] if len(L)==1 else union(L)
def _xy(r,a): return (r*math.cos(math.radians(a)),r*math.sin(math.radians(a)))
def _arc(cx,cy,r,a0,a1,k): return [(cx+r*math.cos(t),cy+r*math.sin(t)) for t in np.radians(np.linspace(a0,a1,k))]
def _flat(L): return [t.solid() if isinstance(t,Part) else t for x in L for t in (x if isinstance(x,(list,tuple)) else [x]) if t is not None]
def cut(p,*tools):
    """вычесть тела-инструменты (Manifold, Part или списки) из всех тел детали p → новая деталь (материалы, low, proxy, info сохраняются)"""
    T=_flat(tools)
    if not isinstance(p,Part): return diff(p,T)
    B=[(diff(b,T),m) for b,m in p.bodies]; return _mk([(b,m) for b,m in B if not b.is_empty()],p)
def fuse(p,*adds):
    """приварить тела (Manifold, Part или списки) к первому (основному) телу детали p → новая деталь"""
    A=_flat(adds)
    if not isinstance(p,Part): return union(p,A)
    q=_mk([(union(p.bodies[0][0],A),p.bodies[0][1])]+p.bodies[1:],p)
    if q.proxy is not None: q.proxy=union(q.proxy,A)
    if q.low is not None: q.low=q.low+[(a,p.bodies[0][1]) for a in A]
    return q
def _mk(bodies,p):
    if not bodies: raise ValueError('пустая деталь: всё вырезано')
    q=p.__class__.__new__(p.__class__); q.bodies=list(bodies); q.low=p.low; q.proxy=p.proxy; q.info=dict(p.info); return q
# ───────────── подшипники ─────────────
def _groove(Rp,Rg,h,zc,sg,k=4):
    """дуга желоба под шарик снизу вверх; h — расстояние кромки буртика от оси дорожки"""
    a=math.acos(_clip(h/Rg,.05,.98)); return [(Rp+sg*Rg*math.cos(x),zc+Rg*math.sin(x)) for x in np.linspace(-a,a,k)]
def _ribbon(n,Rp,Dw,w,t,k=5,rivets=True,zm=1e9):
    """штампованный змейковый сепаратор, середина при z=0 → (нижняя половина, верхняя половина, [заклёпки])"""
    Ri=min(Dw/2*1.02/math.cos(pi/2/k),zm-t); Ro=Ri+t; a0=math.asin(min(.9,t/Ro)); f=np.arange(k+1)/k; st=[]
    for j in range(n):
        for x in f:
            a,b=pi*x,a0+(pi-2*a0)*x; st.append([(2*pi*j/n-Ri*math.cos(a)/Rp,Ri*math.sin(a)),(2*pi*j/n-Ro*math.cos(b)/Rp,Ro*math.sin(b))])
    S=np.array(st); c=lambda q,r: np.stack([r*np.cos(S[:,q,0]),r*np.sin(S[:,q,0]),S[:,q,1]],1); r1,r2=Rp-w/2,Rp+w/2
    h=loft(np.stack([c(0,r1),c(0,r2),c(1,r2),c(1,r1)],1),closed=True); L=[]
    if rivets: dr=max(.8,.19*Dw); r=cyl(dr,2.9*t,-1.45*t,n=6); L=[r.translate((*_xy(Rp,360*(j+.5)/n),0)) for j in range(n)]; h=diff(h,[r.translate((*_xy(Rp,360*(j+.5)/n),0)) for j in range(n)])
    return h.mirror((0,0,1)),h,L
def _shield(kind,r_in,r_out,rs,z,Dw,mat=None):
    """шайба (уплотнение) у верхнего торца z=B: r_in — буртик внутреннего кольца, rs — кромка буртика наружного, r_out — дно посадочной выточки"""
    n=_n(2*r_out)
    if kind=='metal':
        t=_clip(.045*Dw,.35,.8); z1=z-_clip(.12*Dw,.8,2.2); z2=z-t*.9; q=r_out-(r_out-rs)*.5-t
        return [(rev_sheet([(r_out,z1),(q,z1),(q-.1*Dw,z2),(r_in+.04*Dw+.1,z2),(r_in+.04*Dw,z2-.7*t)],t,n=n),mat or 'steel')]
    t=_clip(.13*Dw,.9,2.2); z2=z-_clip(.03*Dw,.2,.6); w=r_out-r_in; f=lambda a:r_in+w*a
    return [(rev([(f(.02),z2-t*.8),(f(.0)+.02,z2-t*.45),(f(.08),z2-.1*t),(f(.16),z2-.1*t),(f(.22),z2-.35*t),(f(.80),z2-.35*t),(f(.86),z2),(f(.96),z2),(f(1),z2-.3*t),(f(1),z2-t),(f(.2),z2-t)],n),mat or 'rubber')]
def _lowtube(D,d,B,z=0): return tube(D,d,B,z,n=16)
def ball_bearing(d,D,B,shield=None,sides=2,groove=False,angular=False,only=None,n=None,Dw=None,ext=0,rows=1,mat='steel'):
    """радиальный шариковый подшипник d×D×B, ось Z, торцы z=0 и z=B: кольца с желобами, шарики, змейковый сепаратор на заклёпках.
    shield: None | 'metal' (защитные шайбы) | 'rubber' (уплотнения); sides — с двух сторон или с одной (1 — только у z=B). groove — канавка под стопорное кольцо на наружном кольце (у z=B),
    angular — радиально-упорный (срезан буртик наружного кольца у z=B), only: 'in' — внутреннее кольцо с шариками, 'out' — наружное; ext — выступание внутреннего кольца за z=B, rows — рядов шариков"""
    Dw=Dw or min(.3*(D-d),.72*B/rows,*(((B/2/rows-1.2)/.68,B/2/rows/.85) if shield else ())); Rp=(d+D)/4; h=.3*Dw; Rg=.515*Dw; c=_clip(.018*D,.3,3); N=_n(D); n=n or max(6,int(round(.6*2*pi*Rp/Dw)))
    zc=[B/2] if rows==1 else [B*(i+.5)/rows for i in range(rows)]; rs,ro=Rp-h,Rp+h; Bi=B+ext; S=[]
    I_=[(rs,0)]+[p for z in zc for p in _groove(Rp,Rg,h,z,-1)]+[(rs,Bi)]
    inner=rev([(d/2,c),(d/2+c,0)]+I_+[(d/2+c,Bi),(d/2,Bi-c)],N)
    G=[p for z in zc for p in _groove(Rp,Rg,h,z,1)]; sd=[] if not shield else [B] if sides==1 else [B,0]; w=_clip(.24*Dw,.8,4); dz=_clip(.2*Dw,1.1,3.4) if shield else 0
    lo=[(ro,0)] if 0 not in sd else [(ro+w,0),(ro+w,dz),(ro,dz)]
    up=[(ro,B)] if B not in sd else [(ro,B-dz),(ro+w,B-dz),(ro+w,B)]
    if angular: G=[(r,z) for r,z in G if z<=B/2]+[(Rp+Rg,B/2)]; up=[(Rp+Rg*1.03,B)]
    out=[(D/2,B-c),(D/2,c)]
    if groove: a,b,g=_clip(.034*D,2,4.2),_clip(.027*D,1.3,3.6),_clip(.02*D,.8,2.5); out=[(D/2,B-c),(D/2,B-a),(D/2-g,B-a),(D/2-g,B-a-b),(D/2,B-a-b),(D/2,c)]
    outer=rev(lo+G+up+[(D/2-c,B)]+out+[(D/2-c,0)],N)
    closed=len(sd)==2; q=8 if closed else 12 if Dw<16 else 16; b1=ball(Dw,n=q); bl=[[b1.translate((*_xy(Rp,360*i/n+(180/n if j%2 else 0)),z)) for i in range(n)] for j,z in enumerate(zc)]
    cg=[_ribbon(n,Rp,Dw,.36*Dw,_clip(.085*Dw,.35,1.8),3 if closed or rows>1 or n>10 else 4,not closed,B/2/rows-(0 if not closed else _clip(.12*Dw,.8,2.2)+_clip(.045*Dw,.35,.8) if shield=='metal' else _clip(.03*Dw,.2,.6)+_clip(.13*Dw,.9,2.2))-.05) for j in range(rows)]; pl=lambda s,j:s.rotate((0,0,180/n if j%2 else 0)).translate((0,0,zc[j]))
    u=lambda j:.7*B+1.3*Dw+3.2*Dw*j; zt=u(rows-1)+1.9*Dw      # разборка вдоль оси: наружное кольцо на месте, внутреннее вниз, шарики между половинами сепаратора вверх, шайбы — дальше всех
    if only!='out':
        S+=[('Внутреннее кольцо',inner,mat,None if only else (0,0,-Bi-.3*B))]+[('Шарик',q_,'steel_bright',(0,0,u(j))) for j,q_ in enumerate(bl)]
        for j,(c0,c1,rv) in enumerate(cg): S+=[('Половина сепаратора',pl(c0,j),'zinc',(0,0,u(j)-.8*Dw)),('Половина сепаратора',pl(c1,j),'zinc',(0,0,u(j)+.8*Dw))]+([('Заклёпка сепаратора',[pl(r,j) for r in rv],'zinc',(0,0,u(j)+1.8*Dw))] if rv else [])
    if only!='in':
        S+=[('Наружное кольцо',outer,mat)]
        for z in sd:
            for s,m in _shield(shield,rs,ro+w,ro,B,Dw): S.append(('Защитная шайба' if shield=='metal' else 'Уплотнение',s if z else s.mirror((0,0,1)).translate((0,0,B)),m,(0,0,(zt if z else -Bi-.8*B) if not only else (.6*B if z else -.6*B))))
    x0=d if only!='out' else 2*ro; x1=D if only!='in' else 2*Rp+Dw; pr=tube(x1,x0,B,n=N)
    if ext and only!='out': pr=pr+tube(2*rs,d,Bi,n=N)
    return asm(*S,low=[(_lowtube(x1,x0,B),mat)],proxy=pr,kind='bearing',h=B,d=d,D=D,Dw=round(Dw,3),n=n)
def _roll(d,L,c=None,n=12,d2=None):
    """ролик вдоль +Z от z=0 с фасками"""
    c=_clip(.05*d,.15,1) if c is None else c; return cyl(d,L,0,d2,n=n,c=c)
RKIND={2:'N',12:'NF',32:'NU',42:'NJ',92:'NUP',102:'N'}   # тип ГОСТ → международный: где стоят бортики
def roller_bearing(d,D,B,kind='NU',only=None,n=None,Dw=None,Lw=None,cage_mat='brass',mat='steel'):
    """роликовый подшипник с короткими цилиндрическими роликами, ось Z, z=0..B. kind: 'NU' (32000, гладкое внутреннее кольцо), 'N' (2000, гладкое наружное), 'NJ' (42000, один борт внутри), 'NF' (12000), 'NUP' (92000);
    only: 'in' — внутреннее кольцо (с роликами, если они держатся на нём), 'out' — наружное (с роликами у NU/NJ), 'inner' — одно голое внутреннее кольцо (или втулка), 'rollers' — ролики с сепаратором"""
    kind=RKIND.get(kind,kind); Rp=(d+D)/4; Dw=Dw or .28*(D-d); Lw=Lw or max(.6*B,min(Dw,.76*B)); N=_n(D); c=_clip(.018*D,.3,3); h=.2*Dw; z1,z2=(B-Lw)/2,(B+Lw)/2; g=.01*Dw; n=n or int(2*pi*Rp/Dw*.82)
    ri,ro=Rp-Dw/2-g,Rp+Dw/2+g; bi={'NU':(0,0),'NJ':(1,0),'NUP':(1,1),'N':(1,1),'NF':(1,1)}[kind]; bo={'NU':(1,1),'NJ':(1,1),'NUP':(1,1),'N':(0,0),'NF':(1,0)}[kind]
    P=[(d/2,c),(d/2+c,0)]+([(ri+h,0),(ri+h,z1),(ri,z1)] if bi[0] else [(ri-.02*Dw,0),(ri,z1*.5)])+([(ri,z2),(ri+h,z2),(ri+h,B)] if bi[1] else [(ri,B-z1*.5),(ri-.02*Dw,B)])+[(d/2+c,B),(d/2,B-c)]
    Q=[(D/2,c),(D/2-c,0)]+([(ro-h,0),(ro-h,z1),(ro,z1)] if bo[0] else [(ro+.02*Dw,0),(ro,z1*.5)])+([(ro,z2),(ro-h,z2),(ro-h,B)] if bo[1] else [(ro,B-z1*.5),(ro+.02*Dw,B)])+[(D/2-c,B),(D/2,B-c)]
    inner,outer=rev(P,N),rev(Q,N); C=[Tr(*_xy(Rp,360*i/n),z1) for i in range(n)]; r1=_roll(Dw,Lw); rl=[tf(r1,t) for t in C]
    e=min(z1*.72,.24*Dw); cg=diff(tube(2*Rp+.44*Dw,2*Rp-.44*Dw,Lw+2*e,z1-e,n=N),[many(cyl(Dw*1.05,Lw+.04*Dw,-.02*Dw,n=12),C)])
    hold='in' if kind in('N','NF') else 'out'; k0,k1=(None,(0,0,-1.35*B)) if hold=='in' else ((0,0,-1.35*B),None); inner=('Внутреннее кольцо',inner,mat,None if only else k0); outer=('Наружное кольцо',outer,mat,None if only else k1); w=[('Ролик',rl,'steel_bright',(0,0,1.3*B)),('Сепаратор',cg,cage_mat,None if only=='rollers' else (0,0,2.5*B))]
    S={None:[inner,outer]+w,'in':[inner]+(w if hold=='in' else []),'out':[outer]+(w if hold=='out' else []),'inner':[inner],'outer':[outer],'rollers':w}[only]
    x0=d if only in(None,'in','inner') else 2*ro if only=='outer' or (only=='out' and hold=='in') else 2*ri; x1=D if only in(None,'out','outer') else 2*ri if only=='inner' or (only=='in' and hold=='out') else 2*ro
    return asm(*S,low=[(_lowtube(x1,x0,B),mat)],proxy=tube(x1,x0,B,n=N),kind='bearing',h=B,d=d,D=D,Dw=round(Dw,3),n=n)
def taper_bearing(d,D,T,B=None,C=None,alpha=14,only=None,n=None,mat='steel'):
    """конический роликовый подшипник: d×D×T (T — монтажная высота, B — ширина внутреннего кольца, C — наружного). Ось Z: z=0 — широкий торец внутреннего кольца (большие торцы роликов), z=T — упорный торец наружного.
    alpha — угол наружной дорожки (27000-е — 25…28). only: 'in' — внутреннее кольцо с роликами и сепаратором, 'out' — наружное кольцо; посадка колец в общих осях"""
    B=B or .93*T; C=C or .8*T; H=(D-d)/2; Dw=.5*H; ta=math.radians(alpha); N=_n(D); c=_clip(.018*D,.4,3); zb=max(.14*B,T-C-.03*T)
    Rp=(d+D)/4+.02*H; L=min(.8*C,(B-zb)*.86)
    for _ in range(4):   # γ — наклон оси ролика, ε — полуугол ролика
        ga=ta if _==0 else ta-ep; q=Rp/math.sin(ga); ep=math.asin(min(.2,Dw/2/q))
    ai=ga-ep; zm=zb+L/2*math.cos(ga); za=zm+Rp/math.tan(ga); ro=lambda z:(za-z)*math.tan(ta); ri=lambda z:(za-z)*math.tan(ai); zs=zm+L/2*math.cos(ga)
    wall=.07*H+.8
    if ro(T-C)>D/2-wall or ri(min(zs,B))<d/2+wall:   # тонкие стенки — ужать ролик
        k=.9; return taper_bearing(d,D,T,B,C,alpha-1 if alpha>11 else alpha,only,n,mat) if alpha>11 else _taper(d,D,T,B,C,N,c,mat)
    rb,rs=(q+L/2)*math.tan(ep),(q-L/2)*math.tan(ep); n=n or int(2*pi*(Rp+L/2*math.sin(ga))/(2*rb*1.12)); hr=.34*Dw
    zl=min(B-.3,zs+.02*Dw); zr=lambda r:max(.05*B,zb+(r-Rp-L/2*math.sin(ga))*math.tan(ga)-.015*Dw); zi=zr(ri(zb)); inner=rev([(d/2,c),(d/2+c,0),(ri(zb)+hr*.92,0),(ri(zb)+hr,.03*B),(ri(zb)+hr,zr(ri(zb)+hr)),(ri(zi)-.01*Dw,zi),(ri(zl)-.01*Dw,zl),(ri(zl)+.13*Dw,zl+.02*Dw),(ri(zl)+.13*Dw,B),(d/2+c,B),(d/2,B-c)],N)
    outer=rev([(ro(T-C)+.01*Dw,T-C),(D/2-.5*c,T-C),(D/2,T-C+.5*c),(D/2,T-c),(D/2-c,T),(ro(T)+.03*Dw,T),(ro(T-.02*T)+.01*Dw,T-.02*T)],N)
    u=(-math.sin(ga),0,math.cos(ga)); T0=frame((Rp+L/2*math.sin(ga),0,zb),u,(1,0,0)); A=[Rz(360*i/n)@T0 for i in range(n)]
    r1=_roll(2*rb,L,n=12 if len(A)<15 else 10,d2=2*rs); rl=[tf(r1,t) for t in A]; t=_clip(.09*Dw,.5,2.2); nx,nz=math.cos(ga),math.sin(ga); off=.13*Dw; P=lambda s,o:(Rp+L/2*math.sin(ga)-s*math.sin(ga)+o*nx,zb+s*math.cos(ga)+o*nz)
    a,b=-min(.24*Dw,zb*.7),L+.2*Dw; cg=rev_sheet([P(a,off),P(b,off),P(b+.02*Dw,-.2*Dw)],t,n=N); cg=diff(cg,[many(cyl(2*rb*1.06,L*1.03,-.015*L,2*rs*1.06,n=10),A)])
    S=[]
    if only!='out': S+=[('Внутреннее кольцо',inner,mat),('Ролик',rl,'steel_bright',('r',2.6*Dw)),('Сепаратор',cg,'zinc',(0,0,1.2*B))]
    if only!='in': S+=[('Наружное кольцо',outer,mat,None if only else (0,0,2.2*T))]
    x=[(d/2,0),(ri(zb)+hr,0),(ri(zb)+hr,zb*.8)]; y=[(ro(T)-.02,T),(ro(T)-.02,B)] if B<T else [(ro(T)-.02,B)]
    pin=rev([(d/2,0),(ri(zb)+hr,0),(ro(zb)-.02,zb),(ro(zs)-.02,zs),(ri(zs)+.1*Dw,B),(d/2,B)],N); pout=rev([(ro(T-C),T-C),(D/2,T-C),(D/2,T),(ro(T),T)],N); pr={None:pin+pout,'in':pin,'out':pout}[only]
    lo={None:lambda:rev([(d/2,0),(ri(zb)+hr,0),(D/2,T-C),(D/2,T),(ro(T),T),(d/2,B)],16),'in':lambda:rev([(d/2,0),(ro(zb),zb*.5),(ro(zs),zs),(d/2,B)],16),'out':lambda:rev([(ro(T-C),T-C),(D/2,T-C),(D/2,T),(ro(T),T)],16)}[only]()
    return asm(*S,low=[(lo,mat)],proxy=pr,kind='bearing',h=T,d=d,D=D,B=B,C=C,T=T,n=n)
def _taper(*a): raise ValueError('taper_bearing: слишком тонкие кольца — уменьшите alpha или проверьте d,D,T')
def needle_bearing(d,D,B,kind='ring',inner=None,dn=None,n=None,seal=True,mat='steel'):
    """игольчатый подшипник, ось Z, z=0..B. d — диаметр вала под иглами, D — наружный. kind: 'ring' — наружное кольцо с бортиками, сепаратор и иглы (ИК8…); 'cup' — глухой стакан крестовины (дно у z=0, открыт вверх, иглы без сепаратора, seal — резиновое уплотнение, выступает за B на 6 %);
    'cage' — иглы/ролики в сепараторе без колец; 'full' — насыпные иглы кольцом. inner=диаметр отверстия — добавить внутреннее кольцо (d — его наружный диаметр)"""
    N=_n(D); H=(D-d)/2; dn=dn or {'ring':_clip(.45*H,1.5,4),'cup':_clip(.42*H,1.6,4),'cage':H,'full':H}[kind]; Rp=d/2+dn/2; full=kind in('cup','full'); n=n or int(2*pi*Rp/dn*(.985 if full else .62)); S=[]; q=8 if dn<4.5 else 10
    if kind=='cup':
        bt=_clip(.12*B,1.5,4); R=Rp+dn/2; c=_clip(.03*D,.6,1.5); hs=_clip(.2*B,3,7) if seal else 0; z0,z1=bt+.4,B-hs-.3 if seal else B-.8
        S=[('Стакан',rev([(0,0),(D/2-c,0),(D/2,c),(D/2,B-.5*c),(D/2-.5*c,B),(R,B),(R,bt),(0,bt)],N),mat)]
        r1=cyl(dn*.985,z1-z0,z0,n=q); S+=[('Игла',[r1.translate((*_xy(Rp,360*i/n),0)) for i in range(n)],'steel_bright',(0,0,1.25*B))]
        if seal: r1=d/2+.15; S+=[('Уплотнение',rev([(R,B-hs),(R,B),(R+.35*(D/2-R),B),(R+.35*(D/2-R),B+.06*B),(r1+.3*dn,B+.06*B),(r1,B-.3*hs),(r1+.35*dn,B-.55*hs),(r1+.3*dn,B-hs)],N),'rubber',(0,0,1.8*B))]
        return asm(*S,low=[(_lowtube(D,d,B-bt,bt)+cyl(D,bt,n=16),mat)],proxy=tube(D,d,B-bt+.0,bt,n=N)+cyl(D,bt,n=N),kind='bearing',h=B,d=d,D=D,n=n,z_in=bt)
    e=.12*B if kind!='full' else 0; L=B-2*e-(.04*B if kind!='full' else 0)
    if kind=='ring':
        R=Rp+dn/2; c=_clip(.02*D,.3,1.2); f=.07*B; L=B-2*f-.06*B; e=(B-L)/2
        S+=[('Наружное кольцо',rev([(R,f),(R-.55*dn,f),(R-.55*dn,0),(D/2-c,0),(D/2,c),(D/2,B-c),(D/2-c,B),(R-.55*dn,B),(R-.55*dn,B-f),(R,B-f)],N),mat)]
    C=[_xy(Rp,360*i/n) for i in range(n)]; r1=_roll(dn*.98,L,n=q) if dn>=4 else cyl(dn*.98,L,n=q); S+=[('Ролик' if dn>=4 else 'Игла',[r1.translate((x,y,e)) for x,y in C],'steel_bright',(0,0,1.3*B) if kind=='ring' else ('r',2.4*dn))]
    if not full:
        t=.52*dn if kind=='cage' else .36*dn; z0=(.0 if kind=='cage' else e-.02*B); S+=[('Сепаратор',diff(tube(2*Rp+t,2*Rp-t,B-2*z0,z0,n=N),[many(cyl(dn*1.04,L*1.01,e-.005*L,n=q),C)]),'zinc' if dn<4 else 'steel',(0,0,2.5*B) if kind=='ring' else None)]
    if inner: S+=[('Внутреннее кольцо',tube(d-.02,inner,B,n=N,c=.4,ci=.6),mat,(0,0,-1.3*B))]
    x0=inner or d; return asm(*S,low=[(_lowtube(D,x0,B),mat)],proxy=tube(D,x0,B,n=N),kind='bearing',h=B,d=d,D=D,n=n)
def thrust_bearing(d,D,H,roller=False,cover=False,n=None,mat='steel'):
    """упорный подшипник d×D×H, ось Z: нижнее (тугое) кольцо z=0, верхнее (свободное) до z=H, между ними шарики (roller=True — ролики) в сепараторе; cover=True — с наружным штампованным кожухом (шкворень)"""
    N=_n(D); Rp=(d+D)/4; W=(D-d)/2; Dw=min(.52*H,.62*W); c=_clip(.015*D,.3,1.5); tc=_clip(.02*D,.8,1.5); D1=D-(.05*W if not cover else 2*tc+.3); d2=d+.05*W
    if roller:
        Dw=min(.42*H,.36*W); tw=(H-Dw)/2; n=n or int(2*pi*Rp/Dw*.62); Lw=.66*W; r1=tf(_roll(Dw,Lw,n=10),Tr(0,0,H/2)@Ry(90)@Tr(0,0,Rp-Lw/2)); bl=[r1.rotate((0,0,360*i/n)) for i in range(n)]; g=0
        lo=tube(D1,d,tw,n=N,c=c,ci=c); up=tube(D if not cover else D1,d2,tw,H-tw,n=N,c=c,ci=c); pk=many(tf(cyl(Dw*1.06,Lw*1.03,-.015*Lw,n=10),Tr(0,0,H/2)@Ry(90)@Tr(0,0,Rp-Lw/2)),[Rz(360*i/n) for i in range(n)]); w=.86*W
    else:
        g=.2*Dw; tw=(H-Dw)/2+g; Rg=.53*Dw; a=math.degrees(math.acos(1-g/Rg)); n=n or int(2*pi*Rp/Dw*.84); r1=ball(Dw,n=12); bl=[r1.translate((*_xy(Rp,360*i/n),H/2)) for i in range(n)]
        zc=tw-g+Rg; lo=rev([(d/2,c),(d/2+c,0),(D1/2-c,0),(D1/2,c),(D1/2,tw)]+_arc(Rp,zc,Rg,-90+a,-90-a,4)+[(d/2,tw)],N)
        zc=H-tw+g-Rg; up=rev([(d2/2,H-c),(d2/2+c,H),(D/2-c if not cover else D1/2-c,H),(D/2 if not cover else D1/2,H-c),(D/2 if not cover else D1/2,H-tw)]+_arc(Rp,zc,Rg,90-a,90+a,4)+[(d2/2,H-tw)],N); pk=many(cyl(Dw*1.02,Dw,-Dw/2,n=10),[(*_xy(Rp,360*i/n),H/2) for i in range(n)]); w=.8*W
    if cover: w=min(w,W-2*_clip(.02*D,.8,1.5)-.4)      # сепаратор не задевает кожух
    gp=H-2*tw; cg=diff(tube(2*Rp+w,2*Rp-w,.62*gp,H/2-.31*gp,n=N),[pk]); S=[('Тугое кольцо',lo,mat),('Свободное кольцо',up,mat,(0,0,3.1*H)),('Ролик' if roller else 'Шарик',bl,'steel_bright',(0,0,2*H)),('Сепаратор',cg,'zinc',(0,0,H))]
    if cover: t=_clip(.02*D,.8,1.5); S+=[('Кожух',rev([(d2/2+.1*W,H+.02),(D/2-t,H+.02),(D/2-t,.18*H),(D/2,.18*H),(D/2,H-.2*t),(D/2-.35*t,H+.65*t),(D/2-1.2*t,H+t),(d2/2+.1*W,H+t)],N),'steel',(0,0,4.4*H))]
    h=H+(t if cover else 0); return asm(*S,low=[(_lowtube(D,d,h),mat)],proxy=tube(D,d,h,n=N),kind='bearing',h=h,d=d,D=D,n=n)
def release_bearing(d,D,B,face=None,mat='steel'):
    """подшипник выключения сцепления: закрытый упорно-радиальный, z=0 — посадочный торец (к муфте), z=B — выпуклый упорный торец под рычаги/лепестки; face — диаметр упорного пояска"""
    N=_n(D); Rp=(d+D)/4; face=face or 2*Rp; W=(D-d)/2; t=_clip(.02*D,.8,1.6); Bi=.74*B; Dw=min(.3*(D-d),.6*Bi); h=.3*Dw; zc=Bi/2; Rg=.515*Dw
    zb=max(0,.03*B-t/2)+t+.02; outer=rev([(D/2-t,zb+.02*D),(D/2-t-.02*D,zb),(Rp+h,zb)]+_groove(Rp,Rg,h,zc,1)+[(Rp+h,Bi),(D/2-t,Bi)],N)
    f=face/2; ring=rev([(d/2+.10*W,.0),(d/2,.05*B),(d/2,B*.86),(f-.16*W,B*.97),(f-.06*W,B),(f+.06*W,B),(f+.16*W,B*.96),(f+.2*W,B*.86),(f+.2*W,B*.79),(Rp-h,B*.77)]+_groove(Rp,Rg,h,zc,-1)[::-1]+[(Rp-h,0)],N)
    z0,z1=max(0,.03*B-t/2),Bi+1.1*t; sh=rev([(Rp+.05*W,z0+t),(D/2-t,z0+t),(D/2-t,z1-t),(f+.27*W,z1-t),(f+.27*W,z1),(D/2-1.2*t,z1),(D/2-.3*t,z1-.3*t),(D/2,z1-1.2*t),(D/2,z0+1.2*t),(D/2-.3*t,z0+.3*t),(D/2-1.2*t,z0),(Rp+.05*W,z0)],N); n=max(8,int(.62*2*pi*Rp/Dw)); r1=ball(Dw,n=12); bl=[r1.translate((*_xy(Rp,360*i/n),zc)) for i in range(n)]
    return asm(('Внутреннее кольцо',ring,mat,(0,0,2.1*B)),('Наружное кольцо',outer,mat),('Шарик',bl,'steel_bright',(0,0,1.1*B)),('Кожух',sh,'zinc',(0,0,-1.3*B)),low=[(_lowtube(D,d,B),mat)],proxy=tube(D,d,Bi,n=N)+tube(2*f+.4*W,d,B-Bi+.01,Bi-.01,n=N),kind='bearing',h=B,d=d,D=D,n=n)
def joint_bearing(d,D,B,C,only=None,mat='steel'):
    """шарнирный сферический подшипник ШС: d×D×B, C — ширина наружного кольца; центр сферы на оси, z=0..B"""
    N=_n(D); Rs=min(.44*D,math.hypot(d/2+.10*(D-d),B/2)); c=_clip(.015*D,.4,1.2); a=math.degrees(math.asin(min(.98,B/2/Rs))); b=math.degrees(math.asin(min(.98,C/2/Rs)))
    inner=rev([(d/2,c),(d/2+c,0)]+[(x,z+B/2) for x,z in _arc(0,0,Rs,-a,a,11)]+[(d/2+c,B),(d/2,B-c)],N); g=.05*D
    outer=rev([(x,z+B/2) for x,z in _arc(0,0,Rs+.03,-b,b,9)]+[(D/2-c,B/2+C/2),(D/2,B/2+C/2-c),(D/2,B/2+g),(D/2-.4*g,B/2+g*.6),(D/2-.4*g,B/2-g*.6),(D/2,B/2-g),(D/2,B/2-C/2+c),(D/2-c,B/2-C/2)],N)
    outer=diff(outer,[tf(cyl(.06*D,D,0,n=8),Tr(0,0,B/2)@Rz(a_)@Ry(90)) for a_ in(90,)],box(D,.012*D+.15,C*2,(D/2,0,B/2),a='ccc'))
    S=[('Внутреннее кольцо',inner,mat,None if only else (0,0,1.2*B))]*(only!='out')+[('Наружное кольцо',outer,'steel_dark')]*(only!='in'); x0=d if only!='out' else 2*Rs; x1=D if only!='in' else 2*Rs*.96
    return asm(*S,low=[(_lowtube(x1,x0,C if only!='in' else B,(B-C)/2 if only!='in' else 0),mat)],proxy=(tube(D,d,C,(B-C)/2,n=N)+tube(d+.2*(D-d),d,B,n=N)) if only is None else S[0][1],kind='bearing',h=B,d=d,D=D)
# — таблица обозначений ГОСТ —
_S={1:{0:(26,8),1:(28,8),2:(32,9),3:(35,10),4:(42,12),5:(47,12),6:(55,13),7:(62,14),8:(68,15),9:(75,16),10:(80,16),11:(90,18),12:(95,18),13:(100,18),14:(110,20),15:(115,20),16:(125,22),17:(130,22),18:(140,24),19:(145,24),20:(150,24)},
 2:{0:(30,9),1:(32,10),2:(35,11),3:(40,12),4:(47,14),5:(52,15),6:(62,16),7:(72,17),8:(80,18),9:(85,19),10:(90,20),11:(100,21),12:(110,22),13:(120,23),14:(125,24),15:(130,25),16:(140,26),17:(150,28),18:(160,30),19:(170,32),20:(180,34)},
 3:{0:(35,11),1:(37,12),2:(42,13),3:(47,14),4:(52,15),5:(62,17),6:(72,19),7:(80,21),8:(90,23),9:(100,25),10:(110,27),11:(120,29),12:(130,31),13:(140,33),14:(150,35),15:(160,37),16:(170,39),17:(180,41),18:(190,43),19:(200,45),20:(215,47)},
 4:{3:(62,17),4:(72,19),5:(80,21),6:(90,23),7:(100,25),8:(110,27),9:(120,29),10:(130,31),11:(140,33),12:(150,35),13:(160,37),14:(180,42)},
 5:{0:(30,14),1:(32,14),2:(35,14),3:(40,16),4:(47,18),5:(52,18),6:(62,20),7:(72,23),8:(80,23),9:(85,23),10:(90,23),11:(100,25),12:(110,28)},
 6:{0:(35,17),1:(37,17),2:(42,17),3:(47,19),4:(52,21),5:(62,24),6:(72,27),7:(80,31),8:(90,33),9:(100,36),10:(110,40)}}   # серия диаметров: {код d: (D,B)}
_SM={14:(4,12,4),15:(5,14,5),16:(6,17,6),17:(7,19,6),18:(8,22,7),19:(9,24,7),23:(3,10,4),24:(4,13,5),25:(5,16,5),26:(6,19,6),27:(7,22,7),28:(8,24,8),29:(9,26,8),34:(4,16,5),35:(5,19,6)}   # d<10
_TP={102:{},202:{3:(40,13.25,12,11),4:(47,15.25,14,12),5:(52,16.25,15,13),6:(62,17.25,16,14),7:(72,18.25,17,15),8:(80,19.75,18,16),9:(85,20.75,19,16),10:(90,21.75,20,17),11:(100,22.75,21,18),12:(110,23.75,22,19),13:(120,24.75,23,20),14:(125,26.25,24,21),15:(130,27.25,25,22),16:(140,28.25,26,22),17:(150,30.5,28,24),18:(160,32.5,30,26)},
 303:{4:(52,16.25,15,13),5:(62,18.25,17,15),6:(72,20.75,19,16),7:(80,22.75,21,18),8:(90,25.25,23,20),9:(100,27.25,25,22),10:(110,29.25,27,23),11:(120,31.5,29,25),12:(130,33.5,31,26),13:(140,36,33,28),14:(150,38,35,30),15:(160,40,37,31)},
 5:{6:(62,21.25,20,17),7:(72,24.25,23,19),8:(80,24.75,23,19),9:(85,24.75,23,19),10:(90,24.75,23,19),11:(100,26.75,25,21),12:(110,29.75,28,24),13:(120,32.75,31,27),14:(125,33.25,31,27),15:(130,33.25,31,27),16:(140,35.25,33,28),17:(150,38.5,36,30),18:(160,42.5,40,34),19:(170,45.5,43,37),20:(180,49,46,39)},
 6:{4:(52,22.25,21,18),5:(62,25.25,24,20),6:(72,28.75,27,23),7:(80,32.75,31,25),8:(90,35.25,33,27),9:(100,38.25,36,30),10:(110,42.25,40,33),11:(120,45.5,43,35),12:(130,48.5,46,37),13:(140,51,48,39),14:(150,54,51,42),15:(160,58,55,45)}}   # (D,T,B,C)
_TP[2]=_TP.pop(202);_TP[3]=_TP.pop(303);_TP.pop(102)
_TH={1:{0:(24,9),1:(26,9),2:(28,9),3:(30,9),4:(35,10),5:(42,11),6:(47,11),7:(52,12),8:(60,13),9:(65,14),10:(70,14),11:(78,16),12:(85,17)},2:{0:(26,11),1:(28,11),2:(32,12),3:(35,12),4:(40,14),5:(47,15),6:(52,16),7:(62,18),8:(68,19),9:(73,20),10:(78,22)},3:{5:(52,18),6:(60,21),7:(68,24),8:(78,26),9:(85,28),10:(95,31)}}   # упорные 8100/8200/8300: (D,H)
_dc=lambda k:{0:10,1:12,2:15,3:17}.get(k,5*k)
# нестандартные и часто нужные: обозначение → (тип, d, D, B[, доп. параметры]); ≈ — размеры приблизительные (по памяти, уточнить по месту)
BRG={'20703':('ball',17,40,14,dict(shield='metal',sides=1,ext=2)),'280203':('ball',17,40,12,dict(shield='metal')),'280114':('ball',70,110,20,dict(shield='metal')),
 '804704':('needle',22,35,26.5,dict(kind='cup')),'804805':('needle',25,39,30,dict(kind='cup')),'704702':('needle',16.3,30,25,dict(kind='cup')),'704902':('needle',15.2,28,20,dict(kind='cup')),
 '7718':('taper',90,150,38,dict(B=36,C=30)),'7815':('taper',75,135,44.5,dict(B=43,C=36)),'27709':('taper',45,100,32,dict(B=29.5,C=20.5,alpha=25)),'27911':('taper',55,130,42.5,dict(B=39,C=29,alpha=24)),
 '102409':('roller',45,120,29,dict(kind='N')),'636905':('ball',25,42,12,dict(shield='rubber',ext=3)),'108903':('thrust',17,30,10,{}),'8208':('thrust',40,68,19,{}),'263706':('taper',30,60,20,dict(B=19,C=15,alpha=20)),
 '1160305':('ball',25,62,21,dict(shield='rubber',sides=1)),'618':('ball',8,22,7,{}),'ИК8-45x55x16':('needle',45,55,16,dict(kind='ring')),'ШС-30':('joint',30,55,32,dict(C=22)),'688811':('release',55,90,22,{}),'688911':('release',52,92,24,{})}
BRG_APPROX={'20703','804704','804805','704702','704902','7718','7815','27709','27911','636905','108903','263706','1160305','ШС-30','688811','688911'}   # размеры ≈
def _norm(code):
    s=str(code).upper().replace('Х','x').replace('X','x').replace('×','x').replace(' ','').replace('ГОСТ','|').split('|')[0]; s=re.sub(r'^(ПОДШИПНИК|ШАРИКОПОДШИПНИК|РОЛИКОПОДШИПНИК)[А-Я]*','',s)
    if 'ШС' in s: return 'ШС-'+re.search(r'\d+',s).group()
    m=re.search(r'ИК8-?(\d+x\d+x\d+)',s)
    if m: return 'ИК8-'+m.group(1)
    s=re.sub(r'^[АВA-Z]?\d{0,3}-(?=\d{3})','',s); m=re.match(r'^[А-ЯA-Z]?(\d{2,7})',s)
    if not m: raise ValueError(f'обозначение подшипника не распознано: {code}')
    return m.group(1)
def brg_dims(code):
    """обозначение ГОСТ («60206», «6-7205А ГОСТ…», «В6-180502К1С9») → (тип, d, D, B, доп.параметры); стандартные серии раскодируются автоматически, особые — в BRG"""
    m=re.match(r'^(6[0-4]\d\d(?!\d)|6[23]\d\d\d(?!\d)(?=.*(?:RS|Z)))[-. ]?(2RS|RS|ZZ|2Z|Z)?',str(code).upper())   # международные: 6303, 6205-2RS, 62303.2RS
    if m: g=m.group(1); x=m.group(2) or ''; q=int(g[-2:]); D,B=_S[{'62':2,'63':3,'60':1,'64':4}[g[:2]] if len(g)==4 else {'622':5,'623':6}[g[:3]]][q]; return 'ball',_dc(q),D,B,(dict(shield='rubber' if 'R' in x else 'metal',sides=1 if x in('RS','Z') else 2) if x else {})
    k=_norm(code)
    if k in BRG: t,d,D,B,*kw=BRG[k]; return t,d,D,B,dict(kw[0] if kw else {})
    n=int(k); q=n%100; ser=n//100%10; typ=n//1000%10; var=n//10000%100
    if n<1000 and q in _SM and ser==0 or (ser==0 and q in _SM and n>=1000): d,D,B=_SM[q]
    elif typ==7:
        if ser in _TP and q in _TP[ser]: D,T,B,C=_TP[ser][q]; return 'taper',_dc(q),D,T,dict(B=B,C=C,**({'alpha':26} if var%10==2 else {}))
        raise ValueError(f'нет размеров подшипника {code}: добавьте в BRG или вызовите taper_bearing(d,D,T)')
    elif typ==8 and ser in _TH and q in _TH[ser]: D,H=_TH[ser][q]; return 'thrust',_dc(q),D,H,{}
    elif ser in _S and q in _S[ser]: D,B=_S[ser][q]; d=_dc(q)
    else: raise ValueError(f'нет размеров подшипника {code}: добавьте в BRG или стройте по d,D,B')
    if typ==2: return 'roller',d,D,B,dict(kind=RKIND.get(var*10+2,'NU'))
    if typ in(3,1): return 'ball',d,D,B,dict(rows=2)
    kw=dict(angular=True) if typ==6 else {}; v=var%10; w=var%100
    if v==6: kw.update(shield='metal' if w<10 else 'rubber',sides=1)
    if v==8: kw.update(shield='metal' if w in(8,28) else 'rubber')
    if v==5: kw.update(groove=True); kw.update(dict(shield='metal',sides=1) if w==15 else {})
    return 'ball',d,D,B,kw
for _c in ('60206 180206 114 102409 180604 6303 180502 50408 50409 50308 207 208 209 305 306 307 308 309 310 42205 180205 180603 80200 205 206 7205 7609 7610 7611 7612 7613 '+' '.join(f'75{_i:02d}' for _i in range(6,21))).split(): BRG.setdefault(_c,brg_dims(_c))   # ходовые — явно в таблице
@lru_cache(None)
def _brg(code,kw):
    t,d,D,B,k=brg_dims(code); k.update(dict(kw)); d=k.pop('d',d); D=k.pop('D',D); B_=k.pop('B0',None) or B
    p={'ball':ball_bearing,'roller':roller_bearing,'taper':taper_bearing,'needle':needle_bearing,'thrust':thrust_bearing,'release':release_bearing,'joint':joint_bearing}[t](d,D,B_,**k); p.info['code']=_norm(code); p.info['approx']=int(_norm(code) in BRG_APPROX); return p
def brg(code,**kw):
    """подшипник по обозначению ГОСТ: brg('60206'), brg('7510А',only='in'), brg('6-7205А ГОСТ 27365-87'). kw — параметры построителя (only, shield, groove…) или свои d,D (B0 — ширина). Ось Z, z=0..h; info: d,D,h,code,approx=1 — размеры приблизительные"""
    return _brg(str(code),tuple(sorted(kw.items())))
# ───────────── зубчатые тела: кольца точек «на зуб» ─────────────
def _tooth(z,ha=1.0,hf=1.25,x=0.0,alpha=20,nf=3,jn=.04,rmin=None):
    """полупрофиль эвольвентного зуба в долях модуля: (r[k],ψ[k]) для одного зуба с осью φ=0, слева направо: впадина, боковая вверх, боковая вниз, впадина"""
    al=math.radians(alpha); rp=z/2; rb=rp*math.cos(al); ra=rp+ha+x; rf=max(rp-hf+x,.35*rp if rmin is None else rmin); inv=lambda a:math.tan(a)-a
    psi=lambda r:pi/(2*z)+2*x*math.tan(al)/z+inv(al)-(inv(math.acos(min(1,rb/r))) if r>rb else 0)-jn/2/r
    while psi(ra)*ra<.12 and ra>rp: ra-=.05   # не дать зубу заостриться
    rs=max(rb,rf+.22*(ra-rf)) if rb<ra-.5 else rf+.25*(ra-rf); R=rs+(ra-rs)*np.linspace(0,1,nf)**.9; P=np.array([psi(r) for r in R]); p0=min(psi(rs)+.30/rf*(1 if rs>rf+.3 else .5),pi/z*.97)
    return np.r_[rf,R,R[::-1],rf],np.r_[-p0,-P,P[::-1],p0]
def gear2(m,z,ha=1.0,hf=1.25,x=0,alpha=20,nf=3,jn=.04,a0=0):
    """плоский контур прямозубого колеса (CrossSection): модуль m, z зубьев, ось зуба №0 на +X; ha, hf — высоты головки/ножки в модулях, x — смещение, nf — точек на боковую сторону"""
    r,p=_tooth(z,ha,hf,x,alpha,nf,jn); F=2*pi*np.arange(z)/z+math.radians(a0); a=(F[:,None]+p).ravel(); q=np.tile(r*m,z); return CrossSection([np.stack([q*np.cos(a),q*np.sin(a)],1)])
def _tring(z,r,phi,zz,rot=0):
    """кольцо точек [z,k,3]: r,φ,z — на один зуб"""
    k=len(phi); a=2*pi*np.arange(z)[:,None]/z+np.asarray(phi)+rot; r=np.broadcast_to(np.asarray(r,float),(k,)); return np.stack([r*np.cos(a),r*np.sin(a),np.broadcast_to(np.asarray(zz,float),(k,))+0*a],2)
def _cring(z,q,r,zz,rot=0):
    """окружность из z·q точек, центральная точка группы — на оси зуба"""
    c=(q-1)//2; return _tring(z,r,(np.arange(q)-c)*2*pi/z/q,zz,rot)
def _q(z): return 1 if z>=34 else 2 if z>=16 else 3 if z>=10 else 4 if z>=8 else 5
def _stack(R,closed=False,what='зубчатое тело'):
    """замкнутая сетка по стопке колец [z,k,3] (k может меняться от кольца к кольцу). closed — замкнуть последнее кольцо на первое (тело с отверстием), иначе торцы закрываются веером"""
    V=[];o=0;off=[];F=[]
    for r in R: off.append(o); V.append(r.reshape(-1,3)); o+=r.shape[0]*r.shape[1]
    def link(i,j):
        A,B=R[i],R[j]; z,ka,kb=A.shape[0],A.shape[1],B.shape[1]
        if ka==kb: n=z*ka; a=np.arange(n)+off[i]; b=np.arange(n)+off[j]; a1,b1=np.roll(a,-1),np.roll(b,-1); return [np.stack([a,a1,b1],1),np.stack([a,b1,b],1)]
        fl=ka<kb
        if fl: ka,kb,oa,ob=kb,ka,off[j],off[i]
        else: oa,ob=off[i],off[j]
        J=np.arange(z); c=(kb-1)//2; a=lambda s,e=0:oa+((J+e)%z)*ka+s; b=lambda s:ob+((J*kb+c+s)%(z*kb)); f=[np.stack([a(s),a(s+1),b(0)],1) for s in range(ka-1)]; h=(kb-1)//2 if kb%2 else kb//2
        for s in range(h): f.append(np.stack([a(ka-1),b(s+1),b(s)],1))
        f.append(np.stack([a(ka-1),a(0,1),b(h)],1))
        for s in range(h,kb): f.append(np.stack([a(0,1),b(s+1),b(s)],1))
        return [x[:,::-1] for x in f] if fl else f
    for i in range(len(R)-1): F+=link(i,i+1)
    if closed: F+=link(len(R)-1,0)
    else:
        for i,fl in((0,True),(len(R)-1,False)):
            n=R[i].shape[0]*R[i].shape[1]; V.append(R[i].reshape(-1,3).mean(0)[None]); a=np.arange(n)+off[i]; f=np.stack([a,np.roll(a,-1),np.full(n,o)],1); o+=1; F.append(f[:,::-1] if fl else f)
    return mesh_solid(np.vstack(V),np.vstack(F),what)
# ───────────── шлицы ─────────────
def _spl(spec):
    """(z,d,D,b) или 'z×d×D×b' — прямобочные; (D,m[,z]) или 'D×m[×z]' — эвольвентные (и треугольные) → (z, r[k], φ[k], rвпадин, Rвершин)"""
    if isinstance(spec,str): spec=[float(t.replace(',','.')) for t in re.findall(r'\d+(?:[.,]\d+)?',spec)]
    if len(spec)==4:
        z,d,D,b=spec; z=int(z); r,R=d/2,D/2; a,A=math.asin(min(.95,b/2/r)),math.asin(b/2/R); p=pi/z; rr=[r,R,R,r,r]; ff=[-a,-A,A,a,p]
        if A>math.radians(7): rr.insert(2,R); ff.insert(2,0)
        if a>=p*.98: raise ValueError(f'шлицы {spec}: зубья шире шага')
        return z,np.array(rr),np.array(ff),r,R
    D,m=spec[0],spec[1]; z=int(spec[2]) if len(spec)>2 else int(round(D/m-1.05)); R=D/2-.03*m; r=D/2-1.08*m; rp=(R+r)/2; h=(R-r)/2*math.tan(math.radians(30)); q=pi/2/z
    return z,np.array([r,R,R,r]),np.array([-q-h/r,-q+h/R,q-h/R,q+h/r]),r,R
def spline2(spec,clear=0.0):
    """плоский контур шлицевого вала (CrossSection), зуб №0 на +X; clear>0 — для втулки (вырез с зазором). spec: (z,d,D,b) прямобочные 'z×d×D×b' | (D,m[,z]) эвольвентные"""
    z,r,f,_,_=_spl(spec); f=f+np.sign(f)*np.where(np.abs(f)<pi/z*.98,clear/r,0); a=(2*pi*np.arange(z)[:,None]/z+f).ravel(); q=np.tile(r+clear,z); return CrossSection([np.stack([q*np.cos(a),q*np.sin(a)],1)])
def spline_rod(spec,L,c0=None,c1=None,run0=0,run1=0):
    """шлицевый стержень z=0..L (Manifold): c0,c1 — заходные фаски снизу/сверху, run0,run1 — длина выхода фрезы (впадины плавно выклиниваются) внутри L"""
    z,r,f,rm,R=_spl(spec); dep=R-rm; c=.55*dep; c0=c if c0 is None else c0; c1=c if c1 is None else c1; S=[]
    k=lambda s:np.maximum(r,rm+dep*s*s)   # профиль на долях выхода s=0..1
    if run0: S+=[_tring(z,k(s)*(1 if s<1 else .9995),f,run0*(1-s)) for s in(1,.75,.4,0)]
    elif c0: S+=[_tring(z,np.minimum(r,R-c0),f,0),_tring(z,r,f,c0)]
    else: S+=[_tring(z,r,f,0)]
    if run1: S+=[_tring(z,k(s)*(1 if s<1 else .9995),f,L-run1*(1-s)) for s in(0,.4,.75,1)]
    elif c1: S+=[_tring(z,r,f,L-c1),_tring(z,np.minimum(r,R-c1),f,L)]
    else: S+=[_tring(z,r,f,L)]
    return _stack(S,what='шлицевый вал')
def spline_cut(spec,L,z=0,clear=.06,lead=True):
    """вырез шлицевого отверстия во втулке, z..z+L (Manifold для diff/cut); lead — заходные фаски с обоих торцов"""
    s=ext(spline2(spec,clear),L+.02,z-.01)
    if lead: _,_,_,r,R=_spl(spec); e=R+.06*(R-r)+.15; q=r*.97; dz=(e-q)*.7; s=union(s,rev([(0,z-.02),(e,z-.02),(e,z),(q,z+dz),(0,z+dz)]),rev([(0,z+L-dz),(q,z+L-dz),(e,z+L),(e,z+L+.02),(0,z+L+.02)]))
    return s
def spline_hub(spec,D,L,flange=None,mat='steel'):
    """шлицевая втулка: наружный D, длина L, z=0..L; flange=(D2,t) — фланец у z=0"""
    s=cyl(D,L,c=_clip(.03*D,.5,2)); s=s+cyl(flange[0],flange[1],c=.5) if flange else s; z,r,f,rm,R=_spl(spec)
    return Part(diff(s,spline_cut(spec,L)),mat,low=[(tube(D,2*rm,L,n=14),mat)]+([(tube(flange[0],2*rm,flange[1],n=16),mat)] if flange else []),proxy=(tube(D,rm+R,L)+(tube(flange[0],rm+R,flange[1]) if flange else Manifold())),kind='hub',h=L,d=2*rm,D=D)
# ───────────── шпонки ─────────────
KEY=[(8,2,2,1.2,1.0),(10,3,3,1.8,1.4),(12,4,4,2.5,1.8),(17,5,5,3,2.3),(22,6,6,3.5,2.8),(30,8,7,4,3.3),(38,10,8,5,3.3),(44,12,8,5,3.3),(50,14,9,5.5,3.8),(58,16,10,6,4.3),(65,18,11,7,4.4),(75,20,12,7.5,4.9),(85,22,14,9,5.4),(95,25,14,9,5.4),(110,28,16,10,6.4),(150,32,18,11,7.4)]   # ГОСТ 23360: (вал до, b, h, t1 вала, t2 втулки)
def key_dims(d):
    """(b,h,t1,t2) призматической шпонки для вала Ø d"""
    return next((k[1:] for k in KEY if d<=k[0]),KEY[-1][1:])
def key_cut(d,L=400,z=-200,b=None,t2=None,a=0):
    """вырез шпоночного паза в отверстии Ø d втулки (Manifold): паз вверх по +X (повёрнут на a°), z..z+L"""
    kb,_,_,kt=key_dims(d); b=b or kb; t2=t2 or kt; return box(d/2+t2,b,L,(0,0,z),a='lcl').rotate((0,0,a))
def _keyslot(d,b,l,t1,zc,a=0,wood=None):
    if wood: return tf(cyl(wood,b,-b/2,n=28),Rz(a)@Tr(d/2-t1+wood/2,0,zc)@Rx(90))
    return tf(ext(slot2(l,b),d),Rz(a)@frame((d/2-t1,0,zc),(1,0,0),(0,0,1)))
def cam2(D0,lift,nose=None,a=0):
    """контур кулачка (CrossSection) для ступени вала sec=…: D0 — начальная окружность, lift — подъём, nose — радиус вершины, a — угол вершины от +X"""
    nose=nose or .28*D0; h=D0/2+lift-nose; return CrossSection.hull(circ2(D0)+circ2(2*nose,(h,0))).rotate(a)
# ───────────── ступенчатый вал ─────────────
def _dog(z,D,L,h=None,point=True,d=None):
    """зубчатый венец муфты/синхронизатора z=0..L (Manifold): наружный D, z зубьев высотой h, вершины зубьев у z=L заострены «домиком»"""
    m=D/(z+2); h=h or 1.9*m; r,p=_tooth(z,ha=1,hf=max(.6,h/m-1),alpha=25,nf=2,jn=.12); r=r*m; pt_=.75*m if point else 0; S=[_tring(z,r,p,0),_tring(z,r,p,L-pt_)]
    if point: q=p.copy(); q[1:-1]*=.12; S.append(_tring(z,np.where((np.arange(len(r))>0)&(np.arange(len(r))<len(r)-1),r-.06*m,r),q,np.where((np.arange(len(r))>0)&(np.arange(len(r))<len(r)-1),L,L-.02)))
    if d: q=_q(z); S+=[_cring(z,q,d/2,L-.02 if point else L),_cring(z,q,d/2,0)]
    return _stack(S,closed=bool(d),what='зубчатый венец')
def _knurl(d,L,kind='straight',pitch=None,c=None,n=None):
    """накатанный цилиндр z=0..L (Manifold): kind 'straight' — прямая накатка, 'cross' — сетчатая (ромбы); d — по вершинам, pitch — шаг, n — число рисок"""
    kind='straight' if kind is True else kind; pitch=pitch or (max(_clip(.03*d+.7,.8,2.4)*1.25,math.sqrt(.0145*d*L)) if kind=='cross' else _clip(.03*d+.7,.8,2.4)); n=int(n or _clip(round(pi*d/pitch),8 if kind=='cross' else 12,56 if kind=='cross' else 72)); p=pi*d/n; h=min(.42*p,.12*d); c=min(.6*p if c is None else c,.3*L); r=d/2; a=pi*np.arange(2*n)/n; alt=np.arange(2*n)%2
    if kind=='cross': m=max(2,int(round((L-2*c)/(max(p,math.sqrt(4*n*L*p/2600)) *.87/2)))); m+=m%2; Z=[0]+list(np.linspace(c,L-c,m+1))+[L]; Rr=[np.full(2*n,r-h-.3*c)]+[r-h*((alt+j)%2) for j in range(m+1)]+[np.full(2*n,r-h-.3*c)]
    else: Z=[0,c,L-c,L]; Rr=[np.full(2*n,r-h-.3*c),r-h*alt,r-h*alt,np.full(2*n,r-h-.3*c)]
    K=len(Z); V=np.vstack([np.stack([q*np.cos(a),q*np.sin(a),np.full(2*n,z)],1) for q,z in zip(Rr,Z)]+[[[0,0,0],[0,0,L]]]); F=[]; i=np.arange(2*n); i1=(i+1)%(2*n)
    for j in range(K-1):
        A,B,A1,B1=j*2*n+i,(j+1)*2*n+i,j*2*n+i1,(j+1)*2*n+i1; w=((i+(j-1 if 0<j<K-2 and kind=='cross' else 1 if kind=='cross' and j==K-2 and (K-3)%2 else 0))%2==0) if kind=='cross' else np.ones(2*n,bool)   # диагональ — по впадинам
        F.append(np.where(w[:,None],np.stack([A,A1,B],1),np.stack([A,A1,B1],1))); F.append(np.where(w[:,None],np.stack([A1,B1,B],1),np.stack([A,B1,B],1)))
    F+=[np.stack([np.full(2*n,K*2*n),i1,i],1),np.stack([np.full(2*n,K*2*n+1),(K-1)*2*n+i,(K-1)*2*n+i1],1)]; return mesh_solid(V,np.vstack(F),'накатка')
def knurl(D,L,kind='straight',pitch=None,bore=None,c=None,mat='steel'):
    """накатанная втулка/головка z=0..L: kind 'straight' — прямые риски, 'cross' — сетка ромбами; D — по вершинам, pitch — шаг рисок, bore — отверстие, c — фаски торцов"""
    s=_knurl(D,L,kind,pitch,c); s,rb=_bore_ops(s,bore,0,L,None,None); lo=cyl(D*.97,L,n=14); lo=lo-cyl(2*rb,L+2,-1,n=8) if rb else lo; return Part(s,mat,low=[(lo,mat)],proxy=lo if not rb else tube(D*.97,2*rb,L),kind='knurl',h=L,D=D)
def _steps(steps,c,f,top=True):
    """ступени → (сердцевина rev-контуром, добавки, вырезы, контуры proxy/low, длина)"""
    S=[];Z=0.0
    for st in steps:
        d,L=st[0],float(st[1]); o=dict(st[2]) if len(st)>2 and st[2] else {}
        if d is None:
            if 'gear' in o: g=o['gear']; g=dict(m=g[0],z=g[1],helix=g[2] if len(g)>2 else 0) if isinstance(g,(tuple,list)) else g; d=g['m']*(g['z']/math.cos(math.radians(g.get('helix',0)))+2)
            elif 'spline' in o: d=2*_spl(o['spline'])[4]
            elif 'sec' in o: q=o['sec'].bounds(); d=2*max(abs(v) for v in q)
            else: raise ValueError('shaft: d=None можно только у ступеней gear, spline или sec')
        d0,d1=(d if np.ndim(d) else (d,d)); S.append([d0/2,d1/2,Z,Z+L,o]); Z+=L
    n=len(S); add=[];cutters=[];core=[];pro=[]
    nb=lambda i:0 if i<0 or i>=n else S[i][1] if i<cur else S[i][0]
    for cur,(r0,r1,z0,z1,o) in enumerate(S):
        L=z1-z0; d=2*max(r0,r1); a,b=nb(cur-1),nb(cur+1); lo_,hi_=a>r0*1.001,b>r1*1.001; e0=.02 if lo_ else 0; e1=.02 if hi_ else 0; sp=False; rc0,rc1,rp0,rp1=r0,r1,r0,r1; place=lambda s:add.append(s.translate((0,0,z0-e0)))
        if 'thread' in o:
            P=near(PITCH,d) if o['thread'] is True else float(o['thread']); w=min(1.6*P,.25*L) if o.get('relief',True) else 0; g0,g1=(w if lo_ else 0),(w if hi_ else 0); rq=(d-1.3*P)/2
            s=rod(d,P,L-g0-g1+(0 if g0 else e0)+(0 if g1 else e1),0 if lo_ and not g0 else P*.8,0 if hi_ and not g1 else P*.8); add.append(s.translate((0,0,z0+g0-(0 if g0 else e0))))
            for g,zz in((g0,z0-.01),(g1,z1-g1-.05)):
                if g: add.append(cyl(2*rq,g+.06,zz,n=_n(d)))
            rc0=rc1=.8*rq; rp0=rp1=(d-.65*P)/2; sp=True
        elif 'spline' in o:
            _,_,_,rm,R=_spl(o['spline']); w=min(o.get('run',math.sqrt(max(0,2*35*(R-rm)))),.4*L); s=spline_rod(o['spline'],L+e0+e1,None if not lo_ else 0,None if not hi_ else 0,w if lo_ else 0,w if hi_ else 0); place(s); rc0=rc1=.8*rm; rp0=rp1=(rm+R)/2; sp=True
        elif 'gear' in o:
            g=o['gear']; g=dict(m=g[0],z=g[1],helix=g[2] if len(g)>2 else 0) if isinstance(g,(tuple,list)) else dict(g); place(_gear_rod(b=L+e0+e1,**g)); rc0=rc1=.8*g['m']*(g['z']/2-1.25); rp0=rp1=g['m']/math.cos(math.radians(g.get('helix',0)))*g['z']/2; r0=r1=rp0+g['m']; sp=True
        elif 'dog' in o:
            q=_dog(int(o['dog']),d,L+e0+e1,o.get('h')); q=q.mirror((0,0,1)).translate((0,0,L+e0+e1)) if lo_==False and hi_ else q; place(q); rc0=rc1=.8*(r0-(o.get('h') or 1.9*d/(o['dog']+2))); rp0=rp1=.96*r0; sp=True
        elif 'sec' in o: place(ext(o['sec'],L+e0+e1).rotate((0,0,o.get('ang',0)))); rc0=rc1=min(r0,o.get('core',.45*d)); rp0=rp1=rc0; sp=True
        elif 'hex' in o or 'sq' in o:
            k,Sg=(6,o['hex']) if 'hex' in o else (4,o['sq']); q=ext(ngon2(k,Sg,o.get('ang',0)),L+e0+e1); q=q^rev([(0,0),(r0-(0 if lo_ else .06*d),0),(r0,0 if lo_ else .05*d),(r0,L+e0+e1-(0 if hi_ else .05*d)),(r0-(0 if hi_ else .06*d),L+e0+e1),(0,L+e0+e1)]); place(q); rc0=rc1=.45*Sg; rp0=rp1=Sg/2; sp=True
        elif 'knurl' in o: k=o['knurl']; k={} if k is True else {'kind':k} if isinstance(k,str) else dict(k); place(_knurl(d,L+e0+e1,**k)); rc0=rc1=.55*r0; rp0=rp1=.97*r0; sp=True
        G=[]
        if 'clip' in o:
            for x in (o['clip'] if isinstance(o['clip'],(list,tuple)) else [o['clip']]): t=max(.8,d*.035+.4)*1.1+.05; G.append(((L-t)/2 if x is True else x,t,max(.35,.0225*d)))
        if 'groove' in o: G+=[o['groove']] if np.ndim(o['groove'])==1 else list(o['groove'])
        G=sorted([(x if x>=0 else L+x-w,w,h) for x,w,h in G])
        if 'key' in o:
            k=o['key']; kb,_,kt,_=key_dims(d); k=() if k is True else k; k=k if isinstance(k,(tuple,list)) else (kb,k); b_=k[0] if len(k)>0 and k[0] else kb; l=k[1] if len(k)>1 and k[1] else max(b_*1.2,.8*L); off=k[2] if len(k)>2 and k[2] is not None else (L-l)/2; cutters.append(_keyslot(d,b_,l,k[3] if len(k)>3 and k[3] else kt if b_==kb else .55*b_,z0+off+l/2,o.get('key_a',0)))
        if 'wood' in o: k=o['wood']; cutters.append(_keyslot(d,k[0],0,k[3] if len(k)>3 else .32*k[1],z0+(k[2] if len(k)>2 and k[2] is not None else L/2),o.get('key_a',0),wood=k[1]))
        if 'holes' in o:
            for h in ([o['holes']] if np.ndim(o['holes'])==1 else o['holes']): dh,x=h[0],h[1]; ang=h[2] if len(h)>2 else 0; dp=h[3] if len(h)>3 else None; q=cyl(dh,2*d+2 if dp is None else dp+d,-d-1 if dp is None else d/2-dp,n=max(8,_n(dh,8))); cutters.append(tf(q,Tr(0,0,z0+(x if x>=0 else L+x))@Rz(ang)@Ry(90)))
        if 'flats' in o:
            k=o['flats']; k=k if isinstance(k,(tuple,list)) else (k,); x=k[1] if len(k)>1 and k[1] is not None else 0; l=k[2] if len(k)>2 and k[2] else L-x; m_=int(k[3]) if len(k)>3 else 2
            for j in range(m_): cutters.append(box(d,2*d,l+(.02 if not x and not lo_ else 0),(k[0]/2,0,z0+x-(.02 if not x and not lo_ else 0)),a='lcl').rotate((0,0,o.get('flat_a',0)+360*j/m_)))
        if sp:
            for x,w,h in G: cutters.append(tube(2*d,2*(r0-h),w,z0+x))
            G=[]
        core.append((rc0,rc1,z0,z1,sp,G,o)); pro.append((rp0,rp1,z0,z1,max(r0,rp0),max(r1,rp1)))
    P=[(0,0)]; cc=lambda r,L,o:min(o.get('c',c if c is not None else _clip(.022*2*r,.25,1.6)),.4*L,.45*r); ff=lambda r,o:o.get('r',f if f is not None else _clip(.02*2*r,0,1.5) if r>5 else 0)
    for i,(r0,r1,z0,z1,sp,G,o) in enumerate(core):
        L=z1-z0; a=core[i-1][1] if i else 0; b=core[i+1][0] if i<n-1 else 0; c0=0 if sp or r0<=a else min(cc(r0,L,o),(r0-a)*.9); c1=0 if sp or r1<=b else min(cc(r1,L,o),(r1-b)*.9)
        f0=0 if sp or r0>=a or (i and core[i-1][4]) else min(ff(r0,o),(a-r0)*.45,.3*L); f1=0 if sp or r1>=b or (i<n-1 and core[i+1][4]) else min(ff(r1,o),(b-r1)*.45,.3*L)
        if G: g0,g1=.9*max(0,min(q[0] for q in G)),.9*max(0,L-max(q[0]+q[1] for q in G)); c0,f0,c1,f1=[0 if q<.05 else q for q in(min(c0,g0),min(f0,g0),min(c1,g1),min(f1,g1))]
        P+=[(r0-c0,z0),(r0,z0+c0)] if c0 else [(r0+f0,z0),(r0+.29*f0,z0+.29*f0),(r0,z0+f0)] if f0 else [(r0,z0)]
        for x,w,h in G: r=lambda q:r0+(r1-r0)*q/L; P+=[(r(x),z0+x),(r(x)-h,z0+x),(r(x+w)-h,z0+x+w),(r(x+w),z0+x+w)]
        P+=[(r1,z1-c1),(r1-c1,z1)] if c1 else [(r1,z1-f1),(r1+.29*f1,z1-.29*f1),(r1+f1,z1)] if f1 else [(r1,z1)]
    P.append((0,Z)); Q=[P[0]]
    for p in P[1:]:
        if abs(p[0]-Q[-1][0])+abs(p[1]-Q[-1][1])>1e-7: Q.append(p)
    pr=[(0,0)]+[q for r0,r1,z0,z1,_,_ in pro for q in((r0,z0),(r1,z1))]+[(0,Z)]; lo=[(0,0)]+[q for _,_,z0,z1,r0,r1 in pro for q in((r0,z0),(r1,z1))]+[(0,Z)]
    return Q,add,cutters,pr,lo,Z,S
def _center(d,z,sg):
    """центровое отверстие типа A в торце Ø d на высоте z; sg=+1 — верхний торец"""
    a=_clip(.13*d,.8,6.3); D=2.12*a; h=(D-a)/2*math.tan(math.radians(60)); s=rev([(0,.01),(D/2,.01),(D/2,0),(a/2,-h),(a/2,-h-.9*a),(0,-h-1.15*a)],12); return (s if sg>0 else s.mirror((0,0,1))).translate((0,0,z))
def shaft(steps,bore=None,bore1=None,centers=True,tap0=None,tap1=None,c=None,r=None,mat='steel'):
    """ступенчатый вал вдоль +Z от z=0. steps=[(d,L[,опции]),…]; d=(d0,d1) — конус, d=None — взять по шестерне, шлицам или профилю sec; опции (dict): c — фаска, r — галтель, thread=P|True — резьба, spline=(z,d,D,b)|(D,m[,z]) — шлицы (run — выход фрезы), gear=(m,z[,β]) — венец-шестерня, dog=z — зубья муфты,
    key=True|(b,l[,отступ,глубина]) — паз призматической шпонки, wood=(b,D[,центр]) — сегментной, key_a — угол паза, clip=отступ|True — канавка стопорного кольца, groove=(отступ,ширина,глубина)|[…], holes=(Ø,отступ[,угол,глубина])|[…], flats=(S[,отступ,длина,n]) — лыски, hex=S, sq=S, knurl=True|'cross', sec=CrossSection (кулачок cam2; ang — поворот).
    Отрицательный отступ — от конца ступени. bore=d (насквозь) или [(d,L),…] снизу, bore1 — сверху; tap0/tap1=(M,P,глубина) — резьбовые отверстия в торцах; centers — центровые отверстия"""
    Q,add,cu,pr,lo,Z,S=_steps(steps,c,r); s=rev(Q,_n(2*max(p[0] for p in Q)))
    if add: s=union(s,add)
    b0=[(bore,Z+2)] if np.isscalar(bore) and bore else list(bore or []); b1=list(bore1 or []); in0=in1=0
    for L,sg in((b0,1),(b1,-1)):
        z=-.01 if sg>0 else Z+.01
        for j,(d,h) in enumerate(L):
            q=_clip(.05*d,.3,1.5) if j==0 else 0; h=h+.01 if j==0 else h; t=rev([(0,0),(d/2+q,0),(d/2,q),(d/2,h),(0,h if h>Z else h+d*.28)]) if j==len(L)-1 else rev([(0,0),(d/2+q,0),(d/2,q),(d/2,h),(0,h)]); cu.append(t.translate((0,0,z)) if sg>0 else t.mirror((0,0,1)).translate((0,0,z))); z+=sg*h
        if L and L[0][1]>Z: d=L[0][0]; q=_clip(.05*d,.3,1.5); cu.append(rev([(0,Z-q),(d/2,Z-q),(d/2+q+.01,Z+.01),(0,Z+.01)]))
    for t,z,sg in((tap0,0,-1),(tap1,Z,1)):
        if t: M,P,h=(list(t)+[None,None])[:3] if isinstance(t,(tuple,list)) else (t,None,None); P=P or near(PITCH,M); h=h or 1.8*M; q=union(tap(M,P,h+.02).translate((0,0,-h)),rev([(0,-.55*M),(.55*M,0),(.55*M,.02),(0,.02)]),rev([(0,-h-.9*M),(.425*M,-h-.6*M),(.425*M,-h+.1),(0,-h+.1)])); cu.append((q if sg>0 else q.mirror((0,0,1))).translate((0,0,z)))
    if centers:
        if not b0 and not tap0 and S[0][0]>3.5: cu.append(_center(2*S[0][0],0,-1))
        if not b1 and not tap1 and not(b0 and np.isscalar(bore)) and S[-1][1]>3.5: cu.append(_center(2*S[-1][1],Z,1))
    if cu: s=diff(s,cu)
    if add: s=_main(s)
    P_=rev(pr,28); L_=rev(lo,12)
    if b0 or b1:
        for L,sg in((b0,1),(b1,-1)):
            z=0
            for d,h in L: k=cyl(d,h+.02,z-.01,n=20); k=k if sg>0 else k.mirror((0,0,1)).translate((0,0,Z)); P_=P_-k; z+=h
    return Part(s,mat,low=[(L_,mat)],proxy=P_,kind='shaft',h=Z,L=Z,d=2*max(q[0] for q in lo))
# ───────────── цилиндрические шестерни ─────────────
def _teeth(m,z,b,helix=0,x=0,ch=None,nf=3,alpha=20,z0=0,a0=0,ha=1.0,hf=1.25,lead=0):
    """кольца зубчатого венца z0..z0+b (m — нормальный модуль), + радиусы (делит., вершин, впадин)"""
    cb=math.cos(math.radians(helix)); mt=m/cb; nf=2 if z>70 and nf==3 else nf; r,p=_tooth(z,ha*cb,hf*cb,x*cb,alpha,nf); r=r*mt; rp=mt*z/2; ra,rf=r.max(),r.min(); ch=(.28*m if z<=64 else 0) if ch is None else ch; ch=min(ch,b*.3)
    tw=b*math.tan(math.radians(helix))/rp; k=max(1,int(math.ceil(abs(math.degrees(tw))/7))); hs=[(0,ra-ch,0)]*(ch>0)+[(h,ra,0) for h in np.linspace(ch,b-ch,k+1)]+[(b,ra-ch,1)]*(ch>0)
    if lead:   # заход со стороны стартера: торец зубьев у z=b заострён с одной стороны
        q=p.copy(); n=len(p)//2; q[1:n]=p[1:n]+(p[n]-p[1:n])*.55; S=[_tring(z,np.minimum(r,R),p,z0+h,a0) for h,R,_ in hs[:-1] if h<b-lead]+[_tring(z,r,p,z0+b-lead,a0),_tring(z,np.minimum(r,ra-ch-.15*m),q,z0+b,a0)]; return S,rp,ra,rf
    return [_tring(z,np.minimum(r,R),p,z0+h,a0+tw*h/b) for h,R,_ in hs],rp,ra,rf
def _gear_rod(m,z,b,helix=0,x=0,ch=None,nf=3,alpha=20,ha=1.0,hf=1.25): return _stack(_teeth(m,z,b,helix,x,ch,nf,alpha,ha=ha,hf=hf)[0],what='венец')
def _ends(s,top,bot,z1,z0,c=None,r=None,bore=None):
    """приварить к телу ступени вала: top — вверх от z1, bot — вниз от z0"""
    for q in (*top,*bot):
        if bore and q[0] is not None and min(np.atleast_1d(q[0]))<=bore+.5: raise ValueError(f'ступень Ø{q[0]} не больше отверстия bore={bore:g}')
    A=[];C=[];P=[];L=[]; h=[0,0]
    for k,(st,z,sg) in enumerate(((top,z1,1),(bot,z0,-1))):
        if not st: continue
        st=[tuple(q) for q in st]; st[0]=(st[0][0],st[0][1]+.02,*st[0][2:]); d0=st[0][0] if np.isscalar(st[0][0]) else st[0][0][0]; Q,add,cu,pr,lo,Z,_=_steps([(d0*.9,.5)]+st,c,r); f=lambda q:(q.translate((0,0,-.52)) if sg>0 else q.translate((0,0,-.52)).mirror((0,0,1))).translate((0,0,z))
        A+=[f(rev(Q,_n(2*max(p[0] for p in Q))))]+[f(q) for q in add]; C+=[f(q) for q in cu]; P.append(f(rev(pr,24))); L.append(f(rev(lo,12))); h[k]=Z-.52
    s=diff(union(s,A),C); return (_main(s) if len(A)>2 else s),P,L,h
def _bore_ops(s,bore,z0,z1,key,spline,c=None):
    """отверстие с фасками, шпоночный паз, шлицы: → (тело, радиус отверстия для proxy)"""
    if key and not bore: raise ValueError('key (шпоночный паз) требует bore — диаметр отверстия')
    C=[]; rb=(bore or 0)/2
    if spline: C.append(spline_cut(spline,z1-z0+.04,z0-.02)); _,_,_,r,R=_spl(spline); rb=(r+R)/2
    elif bore: q=min(_clip(.04*bore,.4,2),.25*(z1-z0)) if c is None else c; C.append(rev([(0,z0-.01),(rb+q,z0-.01),(rb,z0+q),(rb,z1-q),(rb+q,z1+.01),(0,z1+.01)],_n(bore)))
    if key and bore: k=() if key is True else key if isinstance(key,(tuple,list)) else (key,); C.append(key_cut(bore,z1-z0+2,z0-1,*(k[:2] if k else ())))
    return (diff(s,C) if C else s),rb
def _ring_holes(holes,r0,r1,rmax,what):
    """облегчающие отверстия n|(n,Ø[,Dц]) между радиусами r0 и r1 (первое — на полшага от +X)"""
    k=(holes,) if np.isscalar(holes) else tuple(holes); n=int(k[0]); dh=k[1] if len(k)>1 and k[1] else .55*(r1-r0); Dc=k[2] if len(k)>2 and k[2] else r0+r1
    if dh<(1 if len(k)>1 and k[1] else max(2.5,.1*r1)) or Dc/2+dh/2>rmax or (not(len(k)>2 and k[2]) and dh>r1-r0): raise ValueError(f'{what}: отверстия holes={holes} не помещаются (свободно от Ø{2*r0:.0f} до Ø{2*r1:.0f}); задайте (n,Ø,Dц)')
    return many(cyl(dh,2e3,-1e3,n=_n(dh)),[_xy(Dc/2,360*(i+.5)/n) for i in range(n)])
def gear(m,z,b,bore=None,helix=0,hub=None,web=None,rim=None,holes=None,key=None,spline=None,x=0,top=(),bot=(),ch=None,nf=3,alpha=20,lead=0,mat='steel'):
    """цилиндрическая эвольвентная шестерня, ось Z, венец z=0..b, зуб №0 на +X. m — нормальный модуль, helix — угол наклона (+ правый, − левый), bore — отверстие, hub=(D,L[,z0]) — ступица (полная длина L, z0=0 — заподлицо снизу), web=t|(t,z) — толщина диска (по середине),
    rim — толщина обода под зубьями, holes=n|(n,Ø[,Dц]) — облегчающие отверстия, key=True|(b,t2) — шпоночный паз, spline — шлицы отверстия, top/bot=[ступени как в shaft()] — вал/зубчатый венец муфты вверх от верхнего торца / вниз от нижнего, x — смещение, ch — фаска вершин, lead — заход зубьев (венец маховика)"""
    R,rp,ra,rf=_teeth(m,z,b,helix,x,ch,nf,alpha,lead=lead); q=_q(z); steps=bool(top or bot); late=steps or spline or key; rb=0 if late or not bore else bore/2; c=_clip(.012*2*ra,.4,2); B=(bore/2 if bore else (_spl(spline)[4] if spline else 0))
    if web and not hub: hub=(max(2*B*1.55,2*B+8) if B else .3*2*rf,b)
    rh=hub[0]/2 if hub else 0; h0=(hub[2] if len(hub)>2 else (0 if hub[1]>=b else (b-hub[1])/2)) if hub else 0; h1=h0+hub[1] if hub else b
    if web: tw,zw=web if isinstance(web,(tuple,list)) else (web,None); zw=(b-tw)/2 if zw is None else zw
    ri=rf-(rim or max(2.2*m,3)); rec=bool(web) and ri>rh+2; f=min(3,.12*(ri-rh)) if rec else 0
    def side(face,wz,hz,sg):
        """путь торца от венца к оси; sg=+1 — верх"""
        P=[]
        if rec and (face-wz)*sg>.4: g=min(f,(face-wz)*sg*.6); P+=[(ri,face),(ri-.06*abs(face-wz),wz+sg*g),(ri-.06*abs(face-wz)-g,wz)]; P+=[(rh+g,wz),(rh,wz+sg*g)] if (hz-wz)*sg>g+.3 else []
        elif rec: P+=[(ri,face)]
        if hub and rh>rb+.3:
            if (hz-face)*sg<-.05 and not(rec and (face-wz)*sg>.4): P+=[(rh,face),(rh,hz)]
            elif abs(hz-face)>.05 or P: k=min(c,(rh-rb)*.3,abs(hz-(wz if rec else face))*.5); P+=([(rh,face)] if not rec and abs(hz-face)>.05 else [])+[(rh,hz-sg*k),(rh-k,hz)]
        e=hz if hub else face
        if rb: k=min(_clip(.04*2*rb,.3,2),((rh or rf)-rb)*.3); P+=[(rb+k,e),(rb,e-sg*k)]
        return [_cring(z,q,r_,z_) for r_,z_ in P]
    T=side(b,zw+tw if web else 0,h1,1); O=side(0,zw if web else 0,h0,-1)
    s=_stack(R+T+O[::-1],closed=True,what='шестерня') if rb else _stack(O[::-1]+R+T,what='шестерня'); zt,zb=(h1 if hub else b),(h0 if hub else 0)
    pr=[(0,min(zb,0)),(rp,0),(rp,b),(0,max(b,zt))] if not hub else [(0,min(h0,h1)),(rh,h0),(rh,0),(rp,0),(rp,b),(rh,b),(rh,h1),(0,h1)]
    if hub and (h0>0 or h1<b): pr=[(0,min(h0,0)),(rp,0),(rp,b),(0,max(h1,b))]
    if web and rec: pr=[(0,h0),(rh,h0),(rh,zw),(ri,zw),(ri,0),(rp,0),(rp,b),(ri,b),(ri,zw+tw),(rh,zw+tw),(rh,h1),(0,h1)]
    pr=rev(pr,_n(2*rp,16,40)); lo=cyl(2*ra*.98,b,n=16); lo=lo+cyl(2*rh,h1-h0,h0,n=12) if hub else lo; e=[0,0]
    if steps: s,P_,L_,e=_ends(s,top,bot,zt,zb,bore=bore); pr=union(pr,P_); lo=union(lo,L_)
    if late: s,rb=_bore_ops(s,bore,zb-e[1],zt+e[0],key,spline)
    if holes: s=diff(s,[_ring_holes(holes,rh if hub else B+2,ri if rec else rf-1.2*m,rf,'gear')])
    if rb: t=cyl(2*rb,1e3,-500,n=24); pr=pr-t; lo=lo-cyl(2*rb,1e3,-500,n=10)
    return Part(s,mat,low=[(lo,mat)],proxy=pr,kind='gear',h=max(b,zt)+e[0],m=m,z=z,b=b,d=2*rp,da=round(2*ra,3),helix=helix,bore=bore or 0)
def ring_gear(m,z,b,D=None,helix=0,x=0,ch=None,alpha=20,holes=None,mat='steel'):
    """колесо с внутренними зубьями: m — нормальный модуль, z зубьев, ширина b, наружный D, z=0..b; зуб №0 на +X (вершиной к оси); holes=(n,Ø,Dц) — крепёжные отверстия"""
    cb=math.cos(math.radians(helix)); mt=m/cb; r,p=_tooth(z,1.25*cb,1.0*cb,x,alpha,3,-.04); n=len(r)//2; w=pi/z; ri=np.r_[r[n:],r[:n]]*mt; pi_=np.r_[p[n:]-w,p[:n]+w]; rp=mt*z/2; D=D or 2*(ri.max()+2.5*m); ch=.28*m if ch is None else ch; ch=min(ch,.3*b); r0=ri.min(); q=_q(z); c=_clip(.01*D,.4,2)
    tw=b*math.tan(math.radians(helix))/rp; k=max(1,int(math.ceil(abs(math.degrees(tw))/7))); R=([_tring(z,np.maximum(ri,r0+ch),pi_,0)] if ch else [])+[_tring(z,ri,pi_,h,tw*h/b) for h in np.linspace(ch,b-ch,k+1)]+([_tring(z,np.maximum(ri,r0+ch),pi_,b,tw)] if ch else [])
    s=_stack(R+[_cring(z,q,D/2-c,b),_cring(z,q,D/2,b-c),_cring(z,q,D/2,c),_cring(z,q,D/2-c,0)],closed=True,what='венец внутренний')
    if holes: s=drill(s,ring_at(int(holes[0]),holes[2]),holes[1])
    return Part(s,mat,low=[(tube(D,2*rp,b,n=20),mat)],proxy=tube(D,2*rp,b),kind='ringgear',h=b,m=m,z=z,b=b,d=2*rp,D=D,helix=helix)
def mate(g1,g2,a=0,phase=0,z=0):
    """матрица для шестерни g2, сцепленной с g1 (Part от gear/ring_gear/bevel_gear/spiral_bevel), стоящей в начале координат с поворотом phase°. a — азимут оси g2 от g1. Цилиндрические: межосевое и фаза зубьев подбираются (g1=ring_gear — g2 внутри), z — подъём g2.
    Конические (оси под 90°): вершины конусов совмещаются, ось g2 горизонтальна, тело с азимута a. Рейка (g1=rack): a — координата x оси колеса или сектора, ось вдоль Y, z — сдвиг его торца по Y. Червяк (g1=worm): колесо сбоку с азимута a, z — высота его оси (0 — середина нарезки)"""
    i1,i2=g1.info,g2.info; z2=i2['z']
    if i1['kind']=='rack': t=((a-i1['x0'])/(pi*i1['m']))%1.0; return Tr(a,z,i2['d']/2)@Rx(90)@Rz(-90-i2.get('a0',0)-t*360/z2)
    if i1['kind']=='worm':
        h2=i2.get('helix',0); mt=i2['m']/math.cos(math.radians(h2))
        if abs(mt-i1['m'])>.02*i1['m'] or abs(h2-i1['helix'])>1.5: raise ValueError(f"mate: к червяку нужно колесо gear({i1['mn']:.4g}, z, b, helix={i1['helix']:.4g}), а дано m={i2['m']:g}, helix={h2:g}")
        zc=z or i1['L']/2; P=pi*i1['m']; zt=i1['hand']*i1['lead']*(a-phase)/360+P/2-1.7*i1['lead']; zt+=P*round((zc-zt)/P); r2=i2['d']/2; b=i2['b']; u=np.array([*_xy(1,a),0.]); w=np.array([*_xy(1,a+90),0.])
        return frame(u*(i1['d']/2+r2)-w*b/2+np.array([0,0,zc]),w,-u)@Rz(math.degrees((zt-zc-b/2*math.tan(math.radians(h2)))/r2)-180/z2)
    z1=i1['z']; m1,m2=i1['m'],i2['m']
    if abs(m1-m2)>.02*m1 and i1['kind']!='spiral': raise ValueError(f'mate: модули шестерён разные ({m1:g} и {m2:g})')
    if i1['kind'] in('gear','ringgear'):
        h1,h2=i1.get('helix',0),i2.get('helix',0)
        if abs(h1-h2 if i1['kind']=='ringgear' else h1+h2)>.5: raise ValueError(f'mate: углы наклона зубьев {h1:g}° и {h2:g}° не сцепляются — '+('у внутреннего зацепления они одинаковые' if i1['kind']=='ringgear' else 'у наружной пары они противоположны'))
    t=((a-phase)*z1/360)%1.0; p2=360/z2   # t — доля шага: где ось зуба g1 относительно направления a
    if i1['kind'] in('bevel','spiral'): u=np.array([*_xy(1,a),0.]); return frame(np.array([0,0,i1['apex']])+u*i2['apex'],-u,(0,0,-1))@Rz((t-.5)*p2)
    if i1['kind']=='ringgear': return Tr(*_xy((i1['d']-i2['d'])/2,a),z)@Rz(a+(.5-t)*p2)
    return Tr(*_xy((i1['d']+i2['d'])/2,a),z)@Rz(a+180+(t+.5)*p2)
def sector_gear(m,z,n,b,hub=(30,30),bore=None,spline=None,key=None,web=None,x=0,top=(),bot=(),mat='steel'):
    """зубчатый сектор: n зубьев из полного числа z, середина сектора на +X, ось Z, венец z=0..b; hub=(D,L[,z0]) — ступица; top/bot — ступени вала (вал-сектор рулевого механизма); web=t — толщина полотна сектора"""
    p=360/z; a=n*p/2; g=gear2(m,z,x=x,a0=0 if n%2 else p/2); rf=m*(z/2-1.25+x); ra=m*(z/2+1+x); rh=hub[0]/2; h0=hub[2] if len(hub)>2 else (0 if hub[1]>=b else (b-hub[1])/2); h1=h0+hub[1]; A=poly2([(0,-rh*.96)]+_arc(0,0,ra*1.3,-a,a,7)+[(0,rh*.96)]); cs=(g^A); ch=.28*m
    s=ext(cs,b)^rev([(0,0),(ra-ch,0),(ra+.01,ch),(ra+.01,b-ch),(ra-ch,b),(0,b)],_n(2*ra))
    if web: r1=rf-2.2*m; w=tube(2*r1,2*rh+1,b); s=s-(w-tube(2*r1+1,2*rh-1,web,(b-web)/2))
    s=s+cyl(2*rh,h1-h0,h0,c=_clip(.02*rh,.4,1.5)); pr=ext(poly2([(0,-rh*.96)]+_arc(0,0,m*(z/2+x),-a,a,9)+[(0,rh*.96)]),b)+cyl(2*rh,h1-h0,h0,n=24); lo=pr; e=[0,0]
    if top or bot: s,P_,L_,e=_ends(s,top,bot,h1,h0,bore=bore); pr=union(pr,P_); lo=union(lo,L_)
    s,rb=_bore_ops(s,bore,h0-e[1],h1+e[0],key,spline)
    if rb: pr=pr-cyl(2*rb,1e3,-500,n=24); lo=pr
    return Part(s,mat,low=[(lo,mat)],proxy=pr,kind='gear',h=max(b,h1)+e[0],m=m,z=z,n=n,b=b,d=m*z,da=2*ra,helix=0,a0=0 if n%2 else p/2)
def rack_cut(m,n,b,alpha=20,helix=0):
    """инструмент для нарезки рейки: впадины n зубьев вдоль +X от x=0, делительная прямая z=0, зубья вверх, ширина b по Y (Manifold для cut)"""
    p=pi*m; t=math.tan(math.radians(alpha)); w=p/4-.02*m; P=[(0,4*m),(0,-1.25*m)]
    for i in range(n): c=(i+.5)*p; P+=[(c-w-1.25*m*t,-1.25*m),(c-w+m*t,m),(c-w+m*t,m+1e-3),(c+w-m*t,m+1e-3),(c+w-m*t,m),(c+w+1.25*m*t,-1.25*m)]
    P+=[(n*p,-1.25*m),(n*p,4*m)]; s=tf(ext(poly2(P),b+2,-b/2-1),PLANES['xz']); M=np.eye(4); M[0,1]=math.tan(math.radians(helix)); return tf(s,M)
def rack(m,n,b,h=None,L=None,x0=None,helix=0,round_=False,mat='steel'):
    """зубчатая рейка вдоль +X: n зубьев, ширина b (по Y, посередине), h — высота от подошвы до вершин, L — полная длина (зубья с x0, по умолчанию посередине); делительная прямая z=0, зубья вверх; round_=True — на круглой скалке Ø b"""
    p=pi*m; h=h or (b if round_ else 4*m); L=L or n*p; x0=(L-n*p)/2 if x0 is None else x0
    s=tf(cyl(b,L,c=min(1,.05*b)),Tr(0,0,m-b/2)@Ry(90)) if round_ else box(L,b,h,(0,0,m-h),a='lcl'); s=s-mv(rack_cut(m,n,b*1.5,helix=helix),x0)
    pr=tf(cyl(b,L,n=20),Tr(0,0,m-b/2)@Ry(90)) if round_ else box(L,b,h,(0,0,m-h),a='lcl'); pr=pr-box(n*p,b*2,3*m,(x0,0,0),a='lcl')
    return Part(s,mat,low=[(pr,mat)],proxy=pr,kind='rack',h=m,m=m,n=n,L=L,x0=x0)
# ───────────── конические шестерни ─────────────
def _spiral(Rs,Rm,beta,rc):
    """угол линии зуба в развёртке делительного конуса при радиусах Rs (круговой зуб, резец радиуса rc)"""
    b=math.radians(beta); cx,cy=Rm-rc*math.sin(b),rc*math.cos(b); c=math.hypot(cx,cy); t=math.atan2(cy,cx); f=lambda R:t-np.arccos(np.clip((R*R+c*c-rc*rc)/(2*R*c),-1,1)); return f(np.asarray(Rs,float))-f(np.array(Rm))
def _cone_gear(m,z,delta,b,x=0,beta=0,hand=1,rc=None,ha=1.0,hf=1.2,nf=3,alpha=20,back=None,bore=None,hub=None,sphere=None,front=None,key=None,spline=None,top=(),bot=(),holes=None,apex=False,rim=None,mat='steel',kind='bevel'):
    d=math.radians(delta); sd,cd=math.sin(d),math.cos(d); re=m*z/2; Re=re/sd; b=min(b,.42*Re); zv=z/cd; r,p=_tooth(zv,ha,hf,x,alpha,nf); h=(r-zv/2)*m; p=p/cd; si=1-b/Re; q=_q(z)
    if beta: k=max(4,int(math.ceil(b/Re*z*.0+abs(b*math.tan(math.radians(beta))/(re*(1-b/Re/2)))/math.radians(9)))); ss=np.linspace(1,si,k+1); Rm=Re*(1+si)/2; rot=-hand*_spiral(ss*Re,Rm,beta,rc or .9*Rm)/sd
    else: ss=[1,si]; rot=[0,0]
    J=[_tring(z,(re+h*cd)*s,p,(-Re*cd+h*sd)*s,w) for s,w in zip(ss,rot)]; hr=h.min(); hm=h.max()
    e=.5*m*(1 if not rim else 0)+(rim or 0); rf,zf=re+hr*cd,-Re*cd+hr*sd; P0=(rf-e*cd,zf-e*sd); eb=back if back is not None else (e*.0 if sphere else 1.3*m); rb=(bore/2 if bore else _spl(spline)[4] if spline else 0); late=bool(spline or key or top or bot); r0=0 if late or not bore else bore/2; c=_clip(.015*2*re,.4,2)
    # тыльная сторона
    B=[P0]
    if sphere:
        Rs=math.hypot(*P0) if sphere is True else sphere; t0=math.atan2(P0[0],-P0[1]); t1=math.asin(min(.98,rb/Rs)) if rb else 0; B+=[(Rs*math.sin(t),-Rs*math.cos(t)) for t in np.linspace(t0,t1,5)[1:-1]]; z0=-Rs*math.cos(t1); rin=r0 or 0
        if r0: B+=[(r0,z0)]
        hubl=0
    else:
        z0=P0[1]-eb; B+=[(P0[0],z0+min(c,eb*.5)),(P0[0]-min(c,eb*.5),z0)] if eb>.3 else [(P0[0],z0)] if eb>.02 else []; hubl=0
        if hub: rh,hubl=hub[0]/2,hub[1]; g=min(2,.3*hubl,.4*(P0[0]-rh)) if P0[0]-rh>1 else 0; B+=([(rh+g,z0),(rh,z0-g)] if g else [(rh,z0)])+[(rh,z0-hubl+c),(rh-c,z0-hubl)]
        if r0: k=_clip(.04*2*r0,.3,2); B+=[(r0+k,z0-hubl),(r0,z0-hubl+k)]
    # лицевая сторона
    e2=.5*m*si; F0=(rf*si-e2*cd,zf*si-e2*sd); zt=F0[1] if front is None else max(F0[1]-1e-3,-front) if False else F0[1]; A=[]
    if F0[0]>max(rb,1)+.6: A=[F0]
    else: raise ValueError(f'коническая шестерня: отверстие Ø{2*rb:.0f} выходит в зубья у малого торца (Ø{2*F0[0]:.0f}) — уменьшите b или bore')
    if front: A+=[(rb+front[0],F0[1]),(rb+front[0],F0[1]+front[1])] if rb+front[0]<F0[0]-.5 else []; zt=A[-1][1]
    if r0: k=_clip(.04*2*r0,.3,2); A+=[(r0+min(k,(A[-1][0]-r0)*.5),zt),(r0,zt-k)]
    sh=0 if apex else -(z0-hubl); mvz=lambda L:[(a,z_+sh) for a,z_ in L]; J=[np.concatenate([g[...,:2],g[...,2:]+sh],2) for g in J]; Bc=[_cring(z,q,a,z_,rot[0]) for a,z_ in mvz(B)]; Ac=[_cring(z,q,a,z_,rot[-1]) for a,z_ in mvz(A)]
    s=_stack(J+Ac+Bc[::-1],closed=True,what='коническая шестерня') if r0 else _stack(Bc[::-1]+J+Ac,what='коническая шестерня')
    pit=[(0,z0-hubl+sh)]+mvz([(a,z_) for a,z_ in B[::-1]])+[(re,-Re*cd+sh),(re*si,-Re*cd*si+sh)]+mvz(A)+[(0,zt+sh)]; pr=rev(pit,_n(2*re,16,40)); out=[(0,z0-hubl+sh)]+mvz(B[::-1])+[(re+hm*cd,-Re*cd+hm*sd+sh),((re+hm*cd)*si,(-Re*cd+hm*sd)*si+sh),(0,zt+sh)]; lo=rev(out,14); ee=[0,0]
    if top or bot: s,P_,L_,ee=_ends(s,top,bot,zt+sh,z0-hubl+sh,bore=bore); pr=union(pr,P_); lo=union(lo,L_)
    if late: s,rb=_bore_ops(s,bore,z0-hubl+sh-ee[1],zt+sh+ee[0],key,spline)
    if holes: zh=z0-hubl+sh; hh=(cyl(holes[1],4*Re,-2*Re,n=_n(holes[1])) if len(holes)<4 else cyl(holes[1],holes[3]+1,zh-1,n=_n(holes[1]))); s=diff(s,[many(hh,[_xy(holes[2]/2,360*i/holes[0]) for i in range(int(holes[0]))])])
    if rb: t=cyl(2*rb,4*Re+400,-2*Re-200,n=24); pr=pr-t; lo=lo-cyl(2*rb,4*Re+400,-2*Re-200,n=10)
    return Part(s,mat,low=[(lo,mat)],proxy=pr,kind=kind,h=zt+sh+ee[0],m=m,z=z,b=round(b,3),d=2*re,da=2*(re+hm*cd),delta=delta,apex=sh,beta=beta,hand=hand,Re=Re)
def bevel_gear(m,z,z2,b,bore=None,hub=None,spline=None,key=None,sphere=False,back=None,rim=None,x=None,front=None,top=(),bot=(),apex=False,delta=None,mat='steel'):
    """коническая прямозубая шестерня (сателлит, шестерня полуоси): m — внешний модуль, z — зубьев, z2 — зубьев парной (угол осей 90°), b — длина зуба. Ось Z, зубья вверх (к вершине конуса), z=0 — тыльный торец, info['apex'] — высота вершины делительного конуса: у пары вершины совпадают.
    apex=True — начало координат в вершине (тело вниз по −Z). hub=(D,L) — ступица с тыльной стороны, sphere=True|R — сферическая тыльная поверхность (сателлит), back — толщина за зубьями, front=(t,h) — буртик у отверстия на малом торце"""
    dl=math.degrees(math.atan2(z,z2)) if delta is None else delta; x=(.39*(1-(min(z,z2)/max(z,z2))**2)*(1 if z<z2 else -1) if z!=z2 else 0) if x is None else x
    return _cone_gear(m,z,dl,b,x,bore=bore,hub=hub,spline=spline,key=key,sphere=sphere,back=back,rim=rim,front=front,top=top,bot=bot,apex=apex,mat=mat)
def spiral_bevel(m,z,z2,b,beta=35,hand=1,bore=None,hub=None,spline=None,key=None,back=None,rim=None,x=None,rc=None,holes=None,top=(),bot=(),apex=False,delta=None,mat='steel'):
    """коническая шестерня с круговым (спиральным) зубом — ведущая/ведомая главной передачи: m — внешний окружной модуль, z, z2 — парной, b — длина зуба, beta — угол спирали в середине, hand=+1 правый / −1 левый (у пары разные), rc — радиус резцовой головки.
    Оси как у bevel_gear(): z=0 — тыльный торец, зубья вверх, info['apex'] — вершина конуса. bore/back/holes=(n,Ø,Dц) — кольцо ведомой шестерни; top/bot=[ступени как в shaft()] — хвостовик ведущей"""
    dl=math.degrees(math.atan2(z,z2)) if delta is None else delta; x=(.42*(1-(min(z,z2)/max(z,z2))**2)*(1 if z<z2 else -1) if z!=z2 else 0) if x is None else x
    return _cone_gear(m,z,dl,b,x,beta=beta,hand=hand,rc=rc,ha=.85,hf=1.03,nf=4 if z<12 else 3,bore=bore,hub=hub,spline=spline,key=key,back=back,rim=rim,holes=holes,top=top,bot=bot,apex=apex,mat=mat,kind='spiral')
def final_drive(z1,z2,D2,b=None,offset=0,beta=35,hand=None,side=1,bore=None,back=None,holes=None,bot=(),top=(),pinion=None,mat='steel'):
    """пара главной передачи (коническая с круговым зубом или гипоидная): → (ведущая, ведомая, T1). Ведомая стоит в своих осях: ось Z, тыл z=0, внешний делительный Ø D2, bore, back — толщина за зубьями, holes=(n,Ø,Dц[,глубина от тыла]). T1 — матрица ведущей в осях ведомой: её ось по +X (side=−1 — по −X),
    хвостовик bot=[ступени] — наружу, top=[ступени] — передняя цапфа. offset — гипоидное смещение оси ведущей вдоль Y (0 — без смещения), hand — направление зуба ведомой (сама подбирается по offset); pinion — словарь доп. параметров spiral_bevel для ведущей. Фаза зубьев подогнана"""
    m=D2/z2; d2=math.atan2(z2,z1); Re=D2/2/math.sin(d2); b=b or .3*Re; b=min(b,.42*Re); Rm=Re-b/2; rm=Rm*math.sin(d2); hand=hand or (1 if not offset else -1 if offset*side>0 else 1); rc=.9*Rm
    g=spiral_bevel(m,z2,z1,b,beta,hand,bore=bore,back=back,holes=holes,rc=rc,mat=mat); E=abs(offset); th=math.asin(min(.8,E/rm)); r1=Rm*math.cos(d2)
    for _ in range(12):   # θ — азимут расчётной точки: касание делительных конусов при смещении E
        d1=math.asin(math.cos(d2)*math.cos(th)); e=math.degrees(math.acos(min(1,math.sin(d2)*math.cos(th)/math.cos(d1)))); k=math.cos(math.radians(beta))/math.cos(math.radians(min(65,beta+e))); L=k*r1/math.cos(d1); th=math.asin(min(.8,E/(rm+math.cos(d2)*L)))
    R1m=k*r1/math.sin(d1); b1=b*(1.0 if not E else 1.08); m1=2*(R1m+b1/2)*math.sin(d1)/z1; p=spiral_bevel(m1,z1,z2,b1,min(65,beta+e),-hand,rc=rc,bot=bot,top=top,delta=math.degrees(d1),mat=mat,**(pinion or {}))
    P=np.array([rm*math.cos(th),rm*math.sin(th),g.info['apex']-Rm*math.cos(d2)]); n=np.array([math.cos(d2)*math.cos(th),math.cos(d2)*math.sin(th),math.sin(d2)]); Q=P+n*L; xa=P[0]-R1m*math.cos(d1); y=Q[1]*(1 if offset>=0 else -1); s=1 if side>0 else -1
    T=frame((s*(xa+p.info['apex']),y,Q[2]),(-s,0,0),(0,0,-1)); best=None
    for i in range(16): W=T@Rz(360/z1*i/16); v=(tf(p.bodies[0][0],W)^g.bodies[0][0]).volume(); best=(v,W) if best is None or v<best[0] else best
    return p,g,best[1]
def diff_frames(side,sat,n=4,a0=0):
    """расстановка дифференциала: side — шестерня полуоси, sat — сателлит (обе bevel_gear) → ([T нижней, T верхней шестерни полуоси],[T сателлитов]); нижняя стоит в начале координат, сателлиты с азимута a0"""
    z=side.info['z']; W=[mate(side,sat,a0+360*i/n) for i in range(n)]; f=2*a0-(180/z if sat.info['z']%2 else 0)
    return [np.eye(4),Rz(f)@Tr(0,0,2*side.info['apex'])@Rx(180)],W
# ───────────── червяки, звёздочки, храповики, кулачки ─────────────
def _helicoid(R,U,P,starts,L,n=20,hand=1):
    """винтовое тело z=0..L: профиль витка в осевом сечении — радиусы R[k] при смещениях U[k] (возрастают, период P), starts заходов"""
    k=len(R); H=k*starts; lead=P*starts; K=n*(int(math.ceil(L/lead))+3); q=np.arange(K+1); a=2*pi*q/n; V=np.concatenate([np.stack([R[h%k]*np.cos(a),R[h%k]*np.sin(a),lead*q/n+P*(h//k)+U[h%k]-1.7*lead],1) for h in range(H)]); o=np.arange(H)*(K+1); F=[]; i=np.arange(K)
    for h in range(H-1): a0,b0=o[h],o[h+1]; F+=[np.stack([a0+i,a0+i+1,b0+i+1],1),np.stack([a0+i,b0+i+1,b0+i],1)]
    i=np.arange(K-n); a0,b0=o[H-1],o[0]+n; F+=[np.stack([a0+i,a0+i+1,b0+i+1],1),np.stack([a0+i,b0+i+1,b0+i],1)]
    lo=np.r_[np.arange(n,-1,-1),o[1:]]; up=np.r_[o[H-1]+np.arange(K-n,K+1),(o[:-1]+K)[::-1]]; cb=len(V); V=np.vstack([V,[[0,0,V[lo,2].mean()],[0,0,V[up,2].mean()]]]); F+=[np.stack([np.full(len(lo),cb),lo,np.roll(lo,-1)],1),np.stack([np.full(len(up),cb+1),up,np.roll(up,-1)],1)]
    s=mesh_solid(V,np.vstack(F),'винтовое тело'); s=s if hand>0 else s.mirror((0,1,0)); return s
def worm(m,z1,D,L,bore=None,hand=1,key=None,spline=None,top=(),bot=(),alpha=20,mat='steel'):
    """червяк: m — осевой модуль, z1 — заходов, D — наружный диаметр, L — длина нарезки, ось Z, z=0..L; hand=−1 — левый; top/bot — ступени вала как в gear(). Делительный Ø = D−2m, ход = π·m·z1 (info lead). Колесо к нему: gear(w.info['mn'],z,b,helix=w.info['helix']), установка — mate(w,колесо,a)"""
    P=pi*m; t=math.tan(math.radians(alpha)); w=P/4; r1,r2=D/2-2.2*m,D/2; s=_helicoid([r1,r2,r2,r1],[P/2-w-1.2*m*t,P/2-w+m*t,P/2+w-m*t,P/2+w+1.2*m*t],P,z1,L,_n(D,16,32),hand); s=s^rev([(0,0),(r1,0),(r2,min(2.2*m*.6,.2*L)),(r2+.1,L-min(2.2*m*.6,.2*L)),(r1,L),(0,L)],36); s=_main(s)
    pr=cyl(D-2*m,L,n=24); lo=cyl(D-m,L,n=12); e=[0,0]
    if top or bot: s,P_,L_,e=_ends(s,top,bot,L,0,bore=bore); pr=union(pr,P_); lo=union(lo,L_)
    s,rb=_bore_ops(s,bore,-e[1],L+e[0],key,spline)
    if rb: pr=pr-cyl(2*rb,1e3,-500); lo=lo-cyl(2*rb,1e3,-500,n=8)
    g=math.atan(z1*m/(D-2*m)); return Part(s,mat,low=[(lo,mat)],proxy=pr,kind='worm',h=L+e[0],m=m,z=z1,d=D-2*m,lead=P*z1,L=L,hand=hand,mn=m*math.cos(g),helix=hand*math.degrees(g))
def screw_rod(d,P,L,starts=1,kind='trap',hand=1,h=None,mat='steel'):
    """ходовой винт z=0..L: kind 'trap' — трапецеидальная резьба, 'sq' — прямоугольная, 'round' — круглый профиль (винт шариковой гайки); d — наружный Ø, P — шаг между витками, starts — заходов, h — высота профиля"""
    h=h or (.55*P if kind!='round' else .33*P); r=d/2-h; q=(-1,-.6,-.2,.2,.6,1) if L/P<16 else (-1,-.45,.45,1); n=int(_clip(5200*P/L/2/(len(q) if kind=='round' else 4),10,_n(d,16,28)))
    if kind=='round': R=[d/2-h*(1-abs(x)**2.2) for x in q]; U=[P/2+.36*P*x for x in q]
    else: s_=0 if kind=='sq' else h*math.tan(math.radians(15)); R=[r,d/2,d/2,r]; U=[P/2-.25*P-s_/2,P/2-.25*P+s_/2,P/2+.25*P-s_/2,P/2+.25*P+s_/2]
    s=_main(_helicoid(R,U,P,starts,L,n,hand)^rev([(0,0),(r,0),(d/2+.1,h),(d/2+.1,L-h),(r,L),(0,L)],2*n)); return Part(s,mat,low=[(cyl(d-h,L,n=10),mat)],proxy=cyl(d-h,L),kind='screwrod',h=L,d=d,lead=P*starts)
def _flat_wheel(cs,ra,b,bore,hub,key,spline,ch,mat,sq=None,**info):
    """плоский венец по контуру cs: фаски вершин, ступица, отверстие"""
    s=ext(cs,b); s=s^rev([(0,0),(ra-ch,0),(ra+.01,ch*.6),(ra+.01,b-ch*.6),(ra-ch,b),(0,b)],_n(2*ra)) if ch else s; H=b; pr=cyl(2*ra*.94,b)
    if hub: H=max(b,hub[1]); s=s+rev([(0,0),(hub[0]/2,0),(hub[0]/2,hub[1]-.8),(hub[0]/2-.8,hub[1]),(0,hub[1])],_n(hub[0])); pr=pr+cyl(hub[0],hub[1])
    s,rb=_bore_ops(s,bore,0,H,key,spline)
    if sq: s=s-ext(ngon2(4,sq),H+2,-1); rb=sq/2
    if rb: pr=pr-cyl(2*rb,1e3,-500)
    return Part(s,mat,low=[(pr,mat)],proxy=pr,h=H,b=b,**info)
def sprocket(p,z,dr,b,bore=None,hub=None,key=None,spline=None,mat='steel'):
    """звёздочка роликовой цепи: шаг p, z зубьев, ролик Ø dr, ширина венца b, hub=(D,L) — ступица вверх от z=0, bore/key/spline — отверстие"""
    R=p/2/math.sin(pi/z); ra=.5*p*(.55+1/math.tan(pi/z)); r=.505*dr; P=[]
    for i in range(z): c=360*(i+.5)/z; cx,cy=_xy(R,c); P+=[_xy(ra,c-158/z)]+[(cx-r*math.cos(t),cy-r*math.sin(t)) for t in np.radians(c+np.linspace(68,-68,6))]+[_xy(ra,c+158/z)]
    return _flat_wheel(poly2(P),ra,b,bore,hub,key,spline,.18*b,mat,kind='sprocket',z=z,d=2*R,da=2*ra)
def ratchet(D,z,b,h=None,bore=None,hub=None,key=None,sq=None,spline=None,hand=1,mat='steel'):
    """храповое колесо: наружный D, z пилообразных зубьев высотой h (радиальная грань — упор), z=0..b; hand — направление; sq — квадратное отверстие"""
    h=h or .75*pi*D/z*.6; r=D/2-h; P=[]
    for i in range(z): a=360*i/z; P+=[_xy(r,a),_xy(D/2,a+1.2*8/z),_xy(D/2,a+30/z)]+[_xy(r+h*(1-t)**1.3,a+(30+330*t)/z) for t in(.35,.7)]
    cs=poly2(P); cs=cs if hand>0 else cs.mirror((0,1)); return _flat_wheel(cs,D/2,b,bore,hub,key,spline,0,mat,sq,kind='ratchet',z=z,d=2*r,da=D)
def jaws(D,d,L,n=2,h=8,bore=None,key=None,spline=None,hub=None,fill=.47,mat='steel'):
    """кулачковая полумуфта: диск Ø D толщиной L (z=0..L), n торцевых кулачков высотой h вверх на кольце d…D (fill — доля шага), hub=(Dст,Lст) — ступица вниз от z=0; парная ставится Rx(180) со сдвигом на 180/n"""
    a=180*fill/n; s=rev([(0,0),(D/2-.8,0),(D/2,.8),(D/2,L+h-.8),(D/2-.8,L+h),(d/2+.6,L+h),(d/2,L+h-.6),(d/2,L),(0,L)],_n(D)); z0=0
    g=poly2([(0,0)]+[_xy(D,x) for x in np.linspace(a,360/n-a,max(3,int(9/n)+2))]); s=diff(s,[_around(ext(g,h+1,L),n)])
    if hub: s=s+cyl(hub[0],hub[1]+.02,-hub[1],c=.8,c2=0); z0=-hub[1]
    s,rb=_bore_ops(s,bore,z0,L,key,spline); s=s-cyl(2*rb,h+2,L-.01) if 2*rb>d else s
    return Part(s,mat,low=[(s,mat)],kind='jaws',h=L,D=D,n=n)
# ───────────── синхронизаторы ─────────────
def dog_ring(D,z,b,bore=None,spline=None,h=None,cone=None,point=True,mat='steel'):
    """зубчатый венец муфты/синхронизатора, ось Z: наружный Ø D, z зубьев высотой h, ширина b, острия зубьев («домик», point) у z=b; bore или spline — отверстие; cone=(Ø,L[,угол°]) — конус трения вверх от z=b (Ø — у основания). На шестерне или валу то же даёт ступень (D,b,dict(dog=z))"""
    ht=h or 1.9*D/(z+2); ri=D/2-ht; H=b; s=_dog(z,D,b,h,point); lo=[cyl(D*.95,b,n=16)]; pr=cyl(2*ri+ht,b)
    if cone: Dc,Lc=cone[:2]; Dc=min(Dc,2*ri-.4); k=math.tan(math.radians(cone[2] if len(cone)>2 else 7)); c=min(1,.1*Lc); H=b+Lc; q=rev([(0,b-.6*b),(Dc/2,b-.6*b),(Dc/2,b),(Dc/2-k*(Lc-c),H-c),(Dc/2-k*Lc-c,H),(0,H)],_n(D)); s=s+q; lo.append(q); pr=pr+q
    s,rb=_bore_ops(s,bore,0,H,None,spline); t=cyl(2*rb,H+2,-1,n=20) if rb else None; f=lambda x:x-t if t else x
    return Part(s,mat,low=[(f(union(lo)),mat)],proxy=f(pr),kind='dogring',h=H,D=D,z=z)
def sync_ring(D,z,h=None,d=None,cone=7,slots=3,sw=None,mat='brass'):
    """блокирующее кольцо синхронизатора: наружный Ø зубчиков D, z зубчиков, высота h; ось Z, зубчатый поясок у z=0 (остриями вниз), конус трения внутри расширяется к z=0; d — малый внутренний Ø; slots — пазы под сухари шириной sw"""
    h=h or .16*D; d=d or .72*D; t=.26*h; ht=1.7*D/(z+2); r0=D/2-ht; k=math.tan(math.radians(cone)); ri=d/2; rb=ri+k*h; gr=[]; n=4
    for i in range(n): z_=h*(.88-.72*i/(n-1)); r_=ri+k*(h-z_); gr+=[(r_,z_+.04*h),(r_+.014*D,z_-.03*h)]
    body=rev([(ri,h),(ri+.1*D*.5,h)]+[(r0-.4*(r0-ri),h-.02*h),(r0-.25*(r0-rb),t+.12*h),(r0+.02*ht,t),(r0+.02*ht,0),(rb,0)]+gr[::-1],_n(D)); g=_dog(z,D,t,ht,True,d=2*(r0-1.2)); g=g.mirror((0,0,1)).translate((0,0,t)); s=body+g; s=s-rev([(0,-1),(rb,-1),(rb,0),(ri,h),(ri,h+1),(0,h+1)],_n(D))
    if slots: sw=sw or .11*D; s=s-_around(box(D,sw,h,((r0-.35*(r0-ri)),0,t*.9),a='lcl'),slots)
    return Part(s,mat,low=[(tube(D*.97,d,h,n=16),mat)],proxy=tube(2*r0+.6*ht,2*rb,t)+tube(2*(r0-.25*(r0-rb)),2*rb,h),kind='syncring',h=h,D=D,z=z)
def sync_sleeve(D,b,spline,gw=None,gd=None,mat='steel'):
    """скользящая муфта синхронизатора: наружный D, ширина b, внутренние шлицы spline, канавка под вилку gw×gd посередине; z=0..b"""
    gw=gw or .36*b; gd=gd or .06*D; _,_,_,r,R=_spl(spline); c=.02*D; s=rev([(0,0),(D/2-c,0),(D/2,c),(D/2,b/2-gw/2),(D/2-gd,b/2-gw/2),(D/2-gd,b/2+gw/2),(D/2,b/2+gw/2),(D/2,b-c),(D/2-c,b),(0,b)],_n(D)); s=s-spline_cut(spline,b)
    return Part(s,mat,low=[(tube(D,2*r,b,n=16),mat)],proxy=tube(D,r+R,b)-tube(D+2,D-2*gd,gw,b/2-gw/2),kind='sleeve',h=b,D=D)
def synchronizer(D,L,spline,Dr=None,z=None,npin=3,mat='steel',ring_mat='brass'):
    """инерционный синхронизатор с пальцами (тип ЗИЛ-130) в сборе, ось Z, z=0..L: каретка со шлицами spline и диском Ø D под вилку, зубчатые венцы каретки, два латунных конусных кольца Ø Dr, npin блокирующих и npin фиксирующих пальцев"""
    Dr=Dr or .84*D; _,_,_,r,R=_spl(spline); Dh=max(2*R*1.28,.5*D); Dt=Dh*1.16; Lc=.66*L; z0=(L-Lc)/2; t=.13*L; tr=.21*L; rp=(Dr/2+Dr*.415)/2; zt=z or int(2*round(Dt/3.4/2)); N=_n(D,24,48)
    s=cyl(Dh,Lc,z0,n=N)+rev([(0,L/2-t/2),(D/2-.8,L/2-t/2),(D/2,L/2-t/2+.8),(D/2,L/2+t/2-.8),(D/2-.8,L/2+t/2),(0,L/2+t/2)],N); g=_dog(zt,Dt,.14*L); s=union(s,g.translate((0,0,z0+Lc-.14*L)),g.mirror((0,0,1)).translate((0,0,z0+.14*L))); dp=.052*D; df=.036*D
    s=diff(s,[spline_cut(spline,Lc,z0),many(cyl(dp*1.12,L),[_xy(rp,360*i/npin) for i in range(npin)]),many(cyl(df*1.12,L),[_xy(rp,360*(i+.5)/npin) for i in range(npin)])])
    a,b=Dr*.415,Dr*.375; q=[(Dr/2-.6,0),(Dr/2,.6),(Dr/2,tr-.6),(Dr/2-.6,tr),(b,tr)]; gv=[]
    for i in range(3): f=.82-.64*i/2; rr=b+(a-b)*(1-f); gv+=[(rr,f*tr+.04*tr),(rr+.009*D,f*tr-.03*tr)]
    k=rev(q+gv+[(a,0)],N); rings=[k,k.mirror((0,0,1)).translate((0,0,L))]; m=L/2; p1=rev([(0,.02*L),(dp*.55,.02*L),(dp*.55,tr*.35),(dp/2,tr*.35),(dp/2,m-t*.9),(dp*.36,m-t*.55),(dp*.36,m+t*.55),(dp/2,m+t*.9),(dp/2,L-tr*.35),(dp*.55,L-tr*.35),(dp*.55,L-.02*L),(0,L-.02*L)],12); p2=rev([(0,tr*.6),(df/2,tr*.6),(df/2,m-.12*L),(df*.42,m),(df/2,m+.12*L),(df/2,L-tr*.6),(0,L-tr*.6)],10)
    hol=[many(cyl(dp*1.1,4*L,-L,n=12),[_xy(rp,360*i/npin) for i in range(npin)]),many(cyl(df*1.02,L-1.2*tr,tr*.6,n=10),[_xy(rp,360*(i+.5)/npin) for i in range(npin)])]; pins=[[p.translate((*_xy(rp,360*(i+j/2)/npin),0)) for i in range(npin)] for j,p in enumerate((p1,p2))]; rings=[diff(x,hol) for x in rings]
    pr=tube(Dh,r+R,Lc,z0)+tube(D,r+R,t,m-t/2)+tube(Dr,2*a,L); return asm(('Каретка',s,mat),('Конусное кольцо',rings[0],ring_mat,(0,0,-.8*L)),('Конусное кольцо',rings[1],ring_mat,(0,0,.8*L)),('Блокирующий палец',pins[0],'steel_bright',(0,0,2.1*L)),('Фиксирующий палец',pins[1],'steel_bright',(0,0,2.1*L)),low=[(tube(Dr,2*a,L,n=16),ring_mat),(tube(D,2*r,t,m-t/2,n=16),mat)],proxy=pr,kind='sync',h=L,D=D)
# ───────────── шкивы и ремни ─────────────
BELT={'O':(10,6,8.5),'A':(13,8,11),'B':(17,10.5,14),'C':(22,13.5,19),'8.5x8':(10.4,8,8.5),'11x10':(13,10,11),'14x10':(16.5,10,14),'14x13':(17,13,14),'16x11':(19,11,16),'19x12.5':(22,12.5,19),'21x14':(24,14,21),'SPZ':(10,8,8.5),'SPA':(13,10,11)}   # ремень: (ширина верха, высота, расчётная ширина); клин 40°
def _belt(sec):
    if isinstance(sec,(tuple,list)): return tuple(sec)
    k=str(sec).upper().replace('Х','x').replace('X','x').replace('×','x').replace(',','.'); m=re.search(r'(\d+(?:\.\d+)?x\d+(?:\.\d+)?)',k); k=m.group(1) if m else {'А':'A','Б':'B','В':'C','О':'O','Z':'O'}.get(k,k)
    if k not in BELT: raise ValueError(f'сечение ремня {sec}? есть: {", ".join(BELT)} или (ширина, высота, расчётная ширина)')
    return BELT[k]
def _vee(D,sec,ang=36):
    """канавка: (полуширина у края, полуширина дна, глубина)"""
    w,t,wp=_belt(sec); a=math.radians(ang/2); top=w/2+.5; dep=t+2.5; return top,max(1.2,top-dep*math.tan(a)),dep
def pulley(D,n=1,sec='11x10',bore=None,hub=None,W=None,web=None,holes=None,key=None,spline=None,kind='cast',t=None,e=None,spokes=None,dish=0,ang=36,bolts=None,mat=None):
    """клиноремённый шкив: D — наружный Ø, n — ручьёв, sec — сечение ремня ('11x10','14x13','A','B'…), ось Z, обод z=0..W, bore — отверстие, hub=(D,L[,z0]) — ступица (z0 — от нижнего торца обода, может быть <0), e — шаг ручьёв.
    kind='cast' литой/точёный: web=t|(t,z) — диск, spokes=n — спицы вместо диска, holes=(n,Ø[,Dц]); kind='sheet' — штампованный из листа t (dish — вынос ступичной плоскости вверх); bolts=(n,Ø,Dц) — крепёжные отверстия; key/spline — отверстие. info: gz — высоты середин ручьёв, W"""
    tp,bt,dep=_vee(D,sec,ang); t=t or (2.2 if kind=='sheet' else None); e=e or 2*tp+(2.6 if kind=='cast' else 1.2*t); f=tp+(2.6 if kind=='cast' else 1.6*t); W0=(n-1)*e+2*f; W=max(W or 0,W0); zc=[W/2+(i-(n-1)/2)*e for i in range(n)]; N=_n(D); ro=D/2; rg=ro-dep
    if hub and hub[0]/2>rg-(t or 0): raise ValueError(f'pulley: ступица Ø{hub[0]:g} больше дна ручья Ø{2*(rg-(t or 0)):.0f} (D={D:g}, сечение {sec})')
    mat=mat or ('cast_iron' if kind=='cast' else 'zinc'); rb=0
    G=[p for z in zc for p in((ro,z-tp),(rg,z-bt),(rg,z+bt),(ro,z+tp))]; B_=bore or (2*_spl(spline)[4] if spline else 0)
    if kind=='cast':
        ri=rg-(t or max(4,.035*D)); hub=hub or ((min(max(B_*1.7,B_+14),2*rg-1),W) if B_ else None); rh=hub[0]/2 if hub else 0; h0=(hub[2] if len(hub)>2 else (W-hub[1])/2) if hub else 0; h1=h0+hub[1] if hub else W; solid=ri<rh+6 or (not web and not spokes and D<90)
        tw,zw=(web if isinstance(web,(tuple,list)) else (web or max(5,.05*D),None)); zw=(W-tw)/2 if zw is None else zw; c=.8; dr=.05*W
        rim=[(ro-c,0),(ro,c)]+G+[(ro,W-c),(ro-c,W)]
        if solid: P=[(0,0)]+rim+[(0,W)]; s=rev(P,N); s=union(s,cyl(2*rh,h1-h0,h0,c=1)) if hub else s
        elif spokes:
            s=rev([(ri+dr,0)]+rim+[(ri+dr,W),(ri,W*.5)],N)+cyl(2*rh,h1-h0,h0,c=1); sp=box(ri-rh+4,max(8,.09*D),tw,((ri+rh)/2,0,zw),a='ccl')+box(ri-rh+4,tw*.8,min(W,.8*(h1-h0))*.9,((ri+rh)/2,0,W/2),a='ccc'); s=union(s,[_around(sp^cyl(2*ri+2,4*W+99,-2*W-50),int(spokes))])
        else:
            g=min(3,.2*(ri-rh)); s=rev([(0,zw),(ri-g-dr*.5,zw),(ri-dr*.4,zw-g),(ri,0)]+rim+[(ri,W),(ri-dr*.4,zw+tw+g),(ri-g-dr*.5,zw+tw),(0,zw+tw)],N)
            if hub: s=s+rev([(0,h0),(rh-1,h0),(rh,h0+1),(rh+.0,zw-g),(rh+g,zw+.01),(rh+g,zw+tw-.01),(rh,zw+tw+g),(rh,h1-1),(rh-1,h1),(0,h1)] if h0<zw-g-1 and h1>zw+tw+g+1 else [(0,h0),(rh-1,h0),(rh,h0+1),(rh,h1-1),(rh-1,h1),(0,h1)],_n(2*rh))
        z0,z1=(min(0 if solid else zw,h0),max(W if solid else zw+tw,h1)) if hub else ((0,W) if solid else (zw,zw+tw))
    else:
        q=[(ro,0)]+G+[(ro,W)]   # катаный обод: наружная поверхность — ручьи и отбортовки, толщина внутрь
        s=_sheet(q,t,1,N); zw=zc[(n-1)//2]; rw=rg-.5*t; r1=max(hub[0]/2+2 if hub else min(.45*rg,B_/2+20),B_/2+6,bolts[2]/2+.9*bolts[1] if bolts else 0)
        P=[(0,zw+dish),(r1,zw+dish),(r1+max(3,abs(dish)*.6),zw),(rw,zw)] if abs(dish)>.5 else [(0,zw),(rw,zw)]; s=s+_sheet(P,t,0,N); z0,z1=zw+dish-t/2,zw+dish+t/2
        if hub: h0=hub[2] if len(hub)>2 else z0; s=s+cyl(hub[0],hub[1],h0,c=.6); z0,z1=min(z0,h0),max(z1,h0+hub[1])
        rh=hub[0]/2 if hub else B_/2; ri=rg-t; tw=t
    s,rb=_bore_ops(s,bore,z0,z1,key,spline); C=[]
    if holes: C.append(_ring_holes(holes,rh if hub else B_/2+2,ri,rg-1,'pulley'))
    if bolts: C.append(many(cyl(bolts[1],999,-500,n=12),[_xy(bolts[2]/2,360*i/bolts[0]) for i in range(int(bolts[0]))]))
    s=diff(s,C) if C else s; pr=rev([(rb,zw)]+[(ri,zw),(ri,0),(ro,0)]+G+[(ro,W),(ri,W),(ri,zw+tw),(rb,zw+tw)],28) if not(kind=='cast' and solid) else rev([(rb,0),(ro,0)]+G+[(ro,W),(rb,W)],28)
    if hub: pr=pr+tube(hub[0],2*rb,z1-z0,z0,n=20) if rb else pr+cyl(hub[0],z1-z0,z0,n=20)
    if kind=='sheet':   # штампованный: обод, диск и ступица — отдельные детали, сваренные между собой
        q=[('Обод',s-cyl(2*(rg-t)-.2,9*W+999,-4*W-499,n=N),mat)]; m_=s^cyl(2*(rg-t)-.2,9*W+999,-4*W-499,n=N); hc=cyl(hub[0],9*W+999,-4*W-499,n=_n(hub[0])) if hub else None; q+=[('Диск',m_-hc if hub else m_,mat,(0,0,-1.3*W-abs(dish)))]+([('Ступица',m_^hc,mat,(0,0,-1.6*W-abs(dish)-hub[1]))] if hub else [])
    p=asm(*(q if kind=='sheet' else [('Шкив',s,mat)]),low=[(rev([(rb,0),(ro,0),(ro,W),(rb,W)],16),mat)],proxy=pr,kind='pulley',h=max(W,z1),D=D,W=round(W,3),n=n); p.info['gz']=[round(z,4) for z in zc]; return p
def _sheet(P,t,side=0,n=None):
    """тело вращения из листа: ломаная P [(r,z),…] толщиной t (side: 0 — по оси листа, +1 слева, −1 справа), обрезано по r≥0"""
    Q=[P[0]]
    for p in P[1:]:
        if math.dist(p,Q[-1])>1e-3: Q.append(p)
    return Manifold.revolve(strip2(Q,t,side=side)^CrossSection.square((1e5,2e5),False).translate((0,-1e5)),n or _n(2*max(p[0] for p in P)))
def sheave(D,W,bore,rope=None,hub=None,dep=None,mat='steel'):
    """ролик под трос/ленту: наружный D, ширина W, отверстие bore, rope — Ø троса (полукруглая канавка глубиной dep; None — гладкий ролик с ребордами dep), hub=(D,L) — ступица по центру; z=0..W"""
    r=D/2; N=_n(D); c=min(.6,.08*W)
    if rope: a=rope*.55; dep=dep or min(1.1*rope,.35*D); y=min(W/2-c-.3,a+(dep-a)*.35); P=[(r-c,0),(r,c),(r,W/2-y)]+[(r-dep+a-a*math.cos(t),W/2+a*math.sin(t)) for t in np.radians(np.linspace(-80,80,6))]+[(r,W/2+y),(r,W-c),(r-c,W)]
    else: dep=dep if dep is not None else .1*D; f=min(.16*W,4); P=[(r-c,0),(r,c)]+([(r,f),(r-dep,f*1.4),(r-dep,W-f*1.4),(r,W-f)] if dep else [])+[(r,W-c),(r-c,W)]
    s=rev([(0,0)]+P+[(0,W)],N); z0,z1=0,W
    if hub: z0,z1=W/2-hub[1]/2,W/2+hub[1]/2; s=s+cyl(hub[0],hub[1],z0,c=c); z0,z1=min(z0,0),max(z1,W)
    s,rb=_bore_ops(s,bore,z0,z1,None,None); return Part(s,mat,low=[(tube(D,bore,W,n=14),mat)],proxy=(s if s.num_tri()<900 else tube(D,bore,W)),kind='sheave',h=z1,D=D,d=bore)
def belt_path(pulleys,off=0.0,step=11):
    """обход шкивов ремнём в плоскости XY: pulleys=[(x,y,D[,сторона]),…] по ходу ремня; сторона +1 — огибает против часовой, −1 — по часовой (натяжной ролик снаружи). off — добавка к радиусу для +1 (для −1 вычитается). → (точки [k,2], правые нормали [k,2], длина)"""
    C=[(np.array(p[:2],float),(p[3] if len(p)>3 else 1),p[2]/2) for p in pulleys]; n=len(C); C=[(c,s,r+off*s) for c,s,r in C]; U=[]
    for i in range(n):
        c0,s0,r0=C[i]; c1,s1,r1=C[(i+1)%n]; d=c1-c0; D=float(np.linalg.norm(d)); k=(s0*r0-s1*r1)/D
        if abs(k)>=1: raise ValueError(f'belt_path: шкивы {i} и {(i+1)%n} пересекаются или вложены')
        a=math.atan2(d[1],d[0])-math.acos(k); nr=np.array([math.cos(a),math.sin(a)]); U.append((c0+s0*r0*nr,c1+s1*r1*nr,a))
    P=[];Nn=[];L=0
    for i in range(n):
        c,s,r=C[i]; a0,a1=U[i-1][2],U[i][2]; w=(a1-a0)%(2*pi) if s>0 else -((a0-a1)%(2*pi))
        if abs(w)>2*pi-1e-6: w=0
        if n>2 and abs(w)>(1.7 if s>0 else 1.25)*pi: raise ValueError(f'belt_path: шкив {i} не касается ремня — проверьте порядок обхода, сторону и координаты')
        k=max(1,int(math.ceil(abs(math.degrees(w))/step)))
        for j in range(k+1): t=a0+w*j/k; nn=np.array([math.cos(t),math.sin(t)]); P.append(c+s*r*nn); Nn.append(nn)
        L+=abs(w)*r+float(np.linalg.norm(U[i][1]-U[i][0]))
    return np.array(P),np.array(Nn),L
def vbelt(pulleys,sec='11x10',z=0,cog=False,step=11,sink=0,mat='rubber'):
    """клиновой ремень по шкивам: pulleys=[(x,y,D[,сторона]),…] по ходу против часовой, D — НАРУЖНЫЙ Ø шкива (как в pulley), сторона −1 — ролик снаружи (спинка, D — по гладкому ободу). Ремень в плоскости XY, середина сечения на высоте z; sink — утопание верха ремня в ручье; cog — зубчатый снизу. info: L — расчётная длина"""
    w,t,wp=_belt(sec); up=.8-sink; Q=[(p[0],p[1],p[2]+(2*up if (p[3] if len(p)>3 else 1)>0 else 0),p[3] if len(p)>3 else 1) for p in pulleys]; P,Nn,L=belt_path(Q,0,step); yb=w/2-t*math.tan(math.radians(20)); c=.07*w
    S=[(0,-w/2+c),(-c,-w/2),(-t+.5,-yb-.1),(-t,-yb+.5),(-t,yb-.5),(-t+.5,yb+.1),(-c,w/2),(0,w/2-c)]   # (по нормали наружу, по Z)
    if cog:   # плотнее по длине: впадины снизу
        d=np.r_[0,np.cumsum(np.linalg.norm(np.diff(np.vstack([P,P[:1]]),axis=0),axis=1))]; m_=max(8,min(90,int(d[-1]/(1.1*t))))*4; x=np.linspace(0,d[-1],m_,endpoint=False); PP=np.vstack([P,P[:1]]); NN=np.vstack([Nn,Nn[:1]]); P=np.stack([np.interp(x,d,PP[:,i]) for i in(0,1)],1); Nn=np.stack([np.interp(x,d,NN[:,i]) for i in(0,1)],1); Nn/=np.linalg.norm(Nn,axis=1,keepdims=True)
    S=np.array(S); R=np.zeros((len(P),len(S),3))
    for i,(p,n_) in enumerate(zip(P,Nn)): x=S[:,0]*(1 if not cog or i%4 in(0,1) else np.where(S[:,0]<-.5*t,.66,1)); R[i,:,:2]=p+x[:,None]*n_; R[i,:,2]=z+S[:,1]
    keep=[i for i in range(len(P)) if np.linalg.norm(P[i]-P[i-1])>1e-3]; s=loft(R[keep],closed=True); Pl,Nl,_=belt_path(Q,0,34); j=[i for i in range(len(Pl)) if np.linalg.norm(Pl[i]-Pl[i-1])>1e-3]; S4=np.array([(0,-w/2),(-t,-yb),(-t,yb),(0,w/2)]); lo=loft(np.stack([np.concatenate([Pl[i]+S4[:,:1]*Nl[i],z+S4[:,1:]],1) for i in j]),closed=True); Lp=belt_path(Q,-(w-wp)/2/math.tan(math.radians(20)) if wp<w else 0)[2]
    return Part(s,mat,low=[(lo,mat)],proxy=lo if cog else None,kind='belt',h=w,L=round(Lp,1),w=w,t=t)
def belt_fit(pulleys,L,i=-1,dir=(1,0),sec='11x10',span=120):
    """подогнать привод под ремень расчётной длины L (число или обозначение '1-11×10-1250'): сдвигает шкив №i вдоль dir (в плоскости ремня, не дальше ±span) → новый список pulleys для vbelt/шкивов; ValueError, если длина недостижима"""
    if isinstance(L,str): sec=L; L=float(re.findall(r'[-x×хХ ](\d{3,4})(?!\d)',L.split('ГОСТ')[0])[-1])
    w,t,wp=_belt(sec); u=np.array(dir,float)/np.linalg.norm(dir); i%=len(pulleys); off=-(w-wp)/2/math.tan(math.radians(20)) if wp<w else 0
    def mk(s): Q=[tuple(p) for p in pulleys]; p=Q[i]; Q[i]=(round(float(p[0]+u[0]*s),4),round(float(p[1]+u[1]*s),4),*p[2:]); return Q
    def f(s):
        try: return belt_path([(p[0],p[1],p[2]+(1.6 if (p[3] if len(p)>3 else 1)>0 else 0),p[3] if len(p)>3 else 1) for p in mk(s)],off)[2]-L
        except ValueError: return None
    X=np.linspace(-span,span,121); F=[f(x) for x in X]; R=[(abs(a+b),a,b) for a,b,fa,fb in zip(X[:-1],X[1:],F[:-1],F[1:]) if fa is not None and fb is not None and fa*fb<=0]
    if not R: q=[x+L for x in F if x is not None]; raise ValueError(f'belt_fit: ремень {L} не подходит, возможные длины {min(q):.0f}…{max(q):.0f}' if q else 'belt_fit: шкивы пересекаются')
    _,a,b=min(R); fa=f(a)
    for _ in range(40):
        c=(a+b)/2; fc=f(c)
        if fa*fc<=0: b=c
        else: a,fa=c,fc
    return mk((a+b)/2)
# ───────────── уплотнения ─────────────
def _sealdims(t):
    m=re.search(r'(?:([12])[.,]\d-)?(\d+(?:[.,]\d+)?)\s*[xXхХ×]\s*(\d+(?:[.,]\d+)?)(?:\s*[-xXхХ×]\s*(\d+(?:[.,]\d+)?))?',t)
    if not m: raise ValueError(f'обозначение манжеты «{t}» не распознано: нужно вида 1.2-45×65-3 или 25×35-5')
    f=lambda v:float(v.replace(',','.')); d,D=f(m.group(2)),f(m.group(3)); b=f(m.group(4)) if m.group(4) and not m.group(1) else 7 if d<=14 else 10 if d<=70 else 12 if d<=125 else 15; return d,D,b,m.group(1)=='2'
def garter_spring(d,D=None,dw=None,mat='spring'):
    """браслетная пружина манжеты: d — внутренний Ø кольца, D — Ø витка, dw — проволока; или обозначение garter_spring('25-0,3×1,8'). Ось Z, z=0..D; витки показаны рифлением"""
    if isinstance(d,str): q=[float(v.replace(',','.')) for v in re.findall(r'\d+(?:[.,]\d+)?',d)]; d,D,dw=q[0],max(q[1:3]),min(q[1:3])
    k=int(_clip(pi*(d+D)/(dw or .2*D)/2,16,45)); a=2*pi*np.arange(2*k)/(2*k); b=2*pi*np.arange(8)/8; r=D/2*np.where(np.arange(2*k)%2,.80,1); e=np.stack([np.cos(a),np.sin(a),0*a],1); P=e[:,None]*((d+D)/2+r[:,None]*np.cos(b))[:,:,None]; P[:,:,2]=D/2+r[:,None]*np.sin(b)
    return Part(loft(P,closed=True),mat,low=[(torus(d+D,D,D/2,n=12,m=4),mat)],proxy=torus(d+D,D*.95,D/2,m=6),kind='spring',h=D,d=d,D=d+2*D)
def oil_seal(d,D=None,b=None,dust=None,case='rubber',spring=True,mat='rubber'):
    """манжета (сальник) ГОСТ 8752 d×D×b или по обозначению: oil_seal('1,2-45×65-3'), oil_seal('25×35-5') (тип 2.x — с пыльником; b, если не указано, — по ряду ГОСТ). z=0 — глухой наружный торец, z=b — открытая сторона с браслетной пружиной (к маслу). dust=True — пыльник, case='metal' — наружная стальная обойма; рабочая кромка ровно Ø d, spring=False — без пружины"""
    if isinstance(d,str): spring=spring and 'без пружины' not in d.lower(); d,D,b0,q=_sealdims(d); b=b or b0; dust=q if dust is None else dust
    H=(D-d)/2; R=D/2; r=d/2; N=_n(D); c=_clip(.09*b,.4,1.2); tw=_clip(.2*H,1.1,3); wf=_clip(.26*b,1.6,4); rn=r+.10*H+.25; zc=.60*b; zt=.93*b; ds=_clip(min(.15*H,.22*b),.7,2.4); rl=r+min(.34*H,(zt-zc)*1.05); ro=r+.40*H+ds*.35; gz=zc+.10*b; rg=r+.21*H+.4
    lip=[(R-tw,wf),(rn+.17*H+.5,wf),(rg+.02*H,gz-ds*.62),(rg,gz-ds*.45),(rg,gz+ds*.45),(ro,gz+ds*.75),(ro,zt),(rl,zt),(r,zc),(rn,.33*b)]+([(rn,.24*b),(r+.02,.10*b),(r+.12*H+.2,.0)] if dust else [(rn,.04*b),(rn+.04*b,0)])
    if case=='metal':
        t=_clip(.06*H+.6,.8,1.6); cs=rev([(R-.42*H,0),(R-c,0),(R,c),(R,b-.3),(R-t,b),(R-t,t),(R-.42*H,t)],N); s=rev([(R-t-.02,t+.02),(R-t-.02,wf),*lip[1:],(R-.42*H,0),(R-.42*H,t+.02)],N); S=[('Манжета',s,mat,(0,0,1.3*b)),('Обойма',cs,'zinc')]
    else: S=[('Манжета',rev([(R-c,0),(R,1.6*c),(R,b-1.6*c),(R-c,b),(R-tw,b)]+lip,N),mat)]
    if spring: S+=[('Браслетная пружина',torus(2*(rg+ds/2),ds,gz,n=N,m=6),'steel_bright',(0,0,(2.4 if case=='metal' else 1.2)*b))]
    return asm(*S,low=[(tube(D,d,b*.6,n=16),mat)],proxy=tube(D,2*rn,wf,n=N)+tube(D,D-2*tw,b,n=N)+tube(2*ro,d,.3*b,gz-.1*b,n=N),kind='seal',h=b,d=d,D=D)
def oring(d,cs=None,mat='rubber'):
    """резиновое кольцо круглого сечения: d — внутренний Ø, cs — Ø сечения; или обозначение ГОСТ 9833: oring('042-045-19'). Ось Z, z=0..cs"""
    if isinstance(d,str):
        a=re.search(r'(\d{3})-(\d{3})-(\d{2})',d)
        if not a: raise ValueError(f'обозначение кольца «{d}» не распознано: нужно вида 042-045-19')
        v,D_,cs=int(a.group(1)),int(a.group(2)),int(a.group(3))/10; d=v-.5 if v<50 else v*.985
    n=_n(d+2*cs,12,56); return Part(torus(d+cs,cs,cs/2,n=n,m=10 if cs>3 else 8),mat,low=[(torus(d+cs,cs,cs/2,n=12,m=4),mat)],kind='oring',h=cs,d=d,D=d+2*cs)
def felt_ring(d,D,b,taper=True,mat='felt'):
    """войлочное (фетровое) сальниковое кольцо d×D×b, трапециевидное сечение (taper) под канавку, z=0..b"""
    k=.16*b if taper else 0; return Part(rev([(d/2,0),(D/2-.0,k),(D/2,b-k),(d/2,b)],_n(D)),mat,low=[(tube(D,d,b,n=14),mat)],kind='felt',h=b,d=d,D=D)
def cup_seal(d,D,h,t=None,mat='rubber'):
    """манжета поршня (воротник П-образный или чашка): D — по кромке, d — отверстие (0 — глухая чашка), h — высота, z=0 — дно, кромка вверх"""
    t=t or _clip(.14*(D-d)/2 if d else .1*D,1,4); R=D/2; bot=[(0,0)] if not d else [(d/2,0)]
    if d and (D-d)/2>4.5*t: P=[(d/2+.25*t,0),(R-.8*t,0),(R-.5*t,.4*t),(R-.3*t,1.2*t),(R,h-.5*t),(R-.5*t,h),(R-1.25*t,1.7*t),(d/2+1.25*t,1.7*t),(d/2+.5*t,h*.92),(d/2,h*.92-.5*t),(d/2+.05*t,1.2*t),(d/2,.4*t)]
    else: P=bot+[(R-.9*t,0),(R-.5*t,.4*t),(R-.3*t,1.2*t),(R,h-.5*t),(R-.5*t,h),(R-1.25*t,1.8*t),(R-2*t,1.2*t)]+([(0,1.2*t)] if not d else [(d/2,1.2*t)])
    return Part(rev(P,_n(D)),mat,kind='seal',h=h,d=d,D=D)
# ───────────── пружины ─────────────
def _wire(P,d,m=8,N=None):
    """проволока Ø d вдоль точек P [k,3] (Manifold); N [k,3] — приближённые нормали (для витков — радиальные), иначе рамки без закрутки"""
    P=np.asarray(P,float); k=len(P)
    if N is None: _,N,B=path_frames(P)
    else:
        t=np.gradient(P,axis=0); t/=np.linalg.norm(t,axis=1,keepdims=True); B=np.cross(t,N); B/=np.linalg.norm(B,axis=1,keepdims=True); N=np.cross(B,t)
    a=2*pi*np.arange(m)/m; V=np.concatenate([(P[:,None]+d/2*(np.cos(a)[None,:,None]*N[:,None]+np.sin(a)[None,:,None]*B[:,None])).reshape(-1,3),P[:1],P[-1:]]); i=np.arange(k-1)[:,None]*m; j=np.arange(m); j1=(j+1)%m
    A,A1,C,C1=[(i+x).ravel() for x in(j,j1,j+m,j1+m)]; F=np.vstack([np.stack([A,A1,C1],1),np.stack([A,C1,C],1),np.stack([np.full(m,k*m),j1,j],1),np.stack([np.full(m,k*m+1),(k-1)*m+j,(k-1)*m+j1],1)]); return mesh_solid(V,F,'проволока')
def _wseg(D,d,n=1,lim=3000):
    """(точек на виток, граней проволоки) — с ограничением числа треугольников на всю пружину"""
    N,m=(12 if D<11 else 16 if D<26 else 20 if D<70 else 24 if D<130 else 28),(5 if d<1.2 else 6 if d<3 else 8 if d<9 else 10)
    while 2*N*m*n>lim and (N>10 or m>5):
        if m>6 or N<=10: m-=2 if m>6 else 1
        else: N-=2
    return (8,4) if 2*N*m*n>1.7*lim else (N,m)
def spring(D,d,L,n=None,ends='ground',hand=1,D2=None,a0=0,mat='spring'):
    """пружина сжатия, ось Z, z=0..L: D — НАРУЖНЫЙ Ø, d — проволока, L — длина (в сжатом рабочем состоянии), n — витков всего (None — по шагу), ends: 'ground' поджатые шлифованные, 'closed' поджатые, 'plain' открытые; hand=−1 — левая; D2 — наружный Ø верхнего торца (коническая)"""
    D2=D2 or D; Dm=max(D,D2)-d; e=ends!='plain'; z0,z1=(-d/4,L+d/4) if ends=='ground' else (d/2,L-d/2); pe=1.03*d; H=z1-z0; nm=(H/(1.12*d) if e else H/(1.06*d)); n=n or max(3 if e else 2,min(nm,2*e+max(1.5,(H-2*pe)/max(1.35*d,min(.33*Dm,4*d))))); n=min(n,nm)
    N,m=_wseg(max(D,D2),d,n); ne=min(1,.25*n) if e else 0
    def path(N):
        k=max(6,int(round(n*N))); t=np.linspace(0,n,k+1); f=np.ones(k+1)
        if e: f=np.clip((np.minimum(t,n-t)-.8*ne)/(.4*ne),0,1); f=f*f*(3-2*f)
        tr=lambda y:np.r_[0,np.cumsum((y[1:]+y[:-1])/2)]*n/k; I1,I0=tr(f),tr(1-f); p=(H-pe*I0[-1])/I1[-1] if e else H/n; z=z0+(pe*I0+p*I1 if e else p*t); r=(D+(D2-D)*np.clip((z-z0)/H,0,1)-d)/2; a=hand*2*pi*t+math.radians(a0); return np.stack([r*np.cos(a),r*np.sin(a),z],1),np.stack([np.cos(a),np.sin(a),0*a],1)
    g=lambda s:s.trim_by_plane((0,0,1),0).trim_by_plane((0,0,-1),-L) if ends=='ground' else s
    s=g(_wire(path(N)[0],d,m,path(N)[1])); lo=g(_wire(path(6)[0],d,3,path(6)[1])); pr=rev([(D/2-d,0),(D/2,0),(D2/2,L),(D2/2-d,L)],24); return Part(s,mat,low=[(lo,mat)],proxy=pr,kind='spring',h=L,D=D,d=D-2*d,n=round(float(n),2))
def _arcto(p,t0,dr,r,k=4):
    """плавный отгиб: из точки p с касательной t0 в направление dr (⊥ t0) радиусом r"""
    p,t0,dr=[np.asarray(x,float) for x in(p,t0,dr)]; return [p+r*(math.sin(w)*t0+(1-math.cos(w))*dr) for w in np.linspace(0,pi/2,k+1)[1:]]
def _herm(p0,t0,p1,t1,k):
    u=np.linspace(0,1,k+1)[1:-1,None]; return (2*u**3-3*u**2+1)*p0+(u**3-2*u**2+u)*t0+(-2*u**3+3*u**2)*p1+(u**3-u**2)*t1
def spring_ext(D,d,L,n=None,hook='loop',hook2=None,hl=None,a=0,hand=1,mat='spring'):
    """пружина растяжения с зацепами, ось Z: z=0 и z=L — внутренние вершины зацепов (там лежат пальцы, палец верхнего зацепа — вдоль Y). D — наружный Ø, n — рабочих витков (None — виток к витку), hook: 'loop' полное кольцо, 'half' полукольцо, 'long' вытянутый крюк длиной hl, 'none'; hook2 — нижний зацеп, a — угол между плоскостями зацепов"""
    R=(D-d)/2; N,m=_wseg(D,d,1+min(n or 1e9,L/d)); K={}; hk=(hook,hook2 or hook)
    for h in set(hk): K[h]={'loop':1.05*R,'half':.30*R,'long':max((hl or 1.6*D)-(R-d/2),.4*R),'none':0}[h]   # высота центра кольца над последним витком
    top=lambda h:K[h]+R-d/2 if h!='none' else d/2
    zs,ze=top(hk[1]),L-top(hk[0]); Hb=ze-zs
    if Hb<1.5*d: raise ValueError(f'spring_ext: длина {L} мала для зацепов (нужно > {L-Hb+2*d:.0f}); возьмите hook="half" или hl')
    nn=min(n or 1e9,Hb/(1.03*d)); tot=max(1,round(nn-a/360))*360+a if nn>=1 else 360*nn
    if tot/360*1.02*d>Hb: tot-=180 if abs(a)<1 else 360
    tot=max(tot,180); q=max(8,int(round(tot/360*N))); fe=-90.; fs=fe-tot; f=np.radians(np.linspace(fs,fe,q+1)); z=np.linspace(zs,ze,q+1); C=np.stack([R*np.cos(f),R*np.sin(f),z],1); NN=np.stack([np.cos(f),np.sin(f),0*f],1)
    def end(h):   # зацеп над верхним витком: виток кончается в (0,−R) с касательной +X
        if h=='none': return np.zeros((0,3))
        zc=ze+K[h]; b0,b1={'loop':(-38,268),'half':(-10,186),'long':(0,196)}[h]; b=np.radians(np.linspace(b0,b1,max(6,int((b1-b0)/360*N)+1))); A=np.stack([R*np.cos(b),0*b,zc+R*np.sin(b)],1); p0=np.array([0,-R,ze]); w=np.array([-math.sin(b[0]),0,math.cos(b[0])])
        G=[]
        if h=='long' and K[h]>1.1*R: A=np.vstack([[[R,0,ze+.95*R]],A])
        return np.vstack([_herm(p0,np.array([1.5*R,0,.1*R]),A[0],1.35*R*w,7),A])
    E0=end(hk[0]); ze_=ze; E1=end(hk[1]); g=math.radians((fs+fe)/2); u=np.array([math.cos(g),math.sin(g)])
    if len(E1): E1=E1.copy(); E1[:,2]=zs-(E1[:,2]-ze); xy=E1[:,:2]; E1[:,:2]=2*(xy@u)[:,None]*u-xy; E1=E1[::-1]
    P=np.vstack([E1,C,E0]); s=_wire(P,d,m); lo=[tube(D,D-2*d,Hb+d,zs-d/2,n=10)]
    if hand<0: s=s.mirror((0,1,0))
    for E in(E0,E1):
        if len(E): x=_wire(E[::3] if len(E)>9 else E,d,3); lo.append(x if hand>0 else x.mirror((0,1,0)))
    lz=[(b,mat) for b in lo]; pr=union(tube(D,max(.1,D-2*d),Hb+d,zs-d/2,n=20),lo[1:]); return Part(s,mat,low=lz,proxy=pr,kind='spring_ext',h=L,D=D,n=round(tot/360,2))
def spring_tor(D,d,n,a=90,l1=None,l2=None,ends='tan',pitch=None,hand=1,mat='spring'):
    """пружина кручения, ось Z, витки z=0..H: D — наружный Ø, n ≈ витков, l1/l2 — длины концов, a — угол между концами (от нижнего к верхнему по ходу навивки). Нижний конец направлен по +X: 'tan' — по касательной (на y=+Rср), 'rad' — радиально наружу, 'ax' — вдоль оси. ends может быть парой ('tan','rad')"""
    R=(D-d)/2; N,m=_wseg(D,d,n); l1=1.2*D if l1 is None else l1; l2=l1 if l2 is None else l2; e0,e1=(ends,ends) if isinstance(ends,str) else ends; p=max(pitch or 1.03*d,1.02*d); fs=90. if e0=='tan' else 0.; fe=a-90 if e1=='tan' else a; fe+=360*max(0,math.ceil((fs+360*(n-.5)-fe)/360))
    q=max(6,int(round((fe-fs)/360*N))); f=np.radians(np.linspace(fs,fe,q+1)); z=d/2+p*(f-f[0])/2/pi; C=np.stack([R*np.cos(f),R*np.sin(f),z],1); H=z[-1]+d/2; tn=lambda x:np.array([-math.sin(x),math.cos(x),0.]); rd=lambda x:np.array([math.cos(x),math.sin(x),0.]); r=1.4*d
    def leg(p0,t,k,l,x,sg):
        if l<=0: return []
        if k=='tan': return [p0+t*l*s_ for s_ in(.08,.5,1)]
        D_=rd(x) if k=='rad' else np.array([0,0,sg]); A=_arcto(p0,t,D_,r); return A+[A[-1]+D_*(l-r)*s_ for s_ in(.5,1)]
    A=leg(C[0],-tn(f[0]),e0,l1,f[0],-1); B=leg(C[-1],tn(f[-1]),e1,l2,f[-1],1); s=_wire(np.vstack([np.array(A[::-1]).reshape(-1,3),C,np.array(B).reshape(-1,3)]),d,m); lo=[tube(D,D-2*d,H,n=10)]+[_wire([c]+[x[-1]],d,3) for c,x in((C[0],A),(C[-1],B)) if x]
    if hand<0: s=s.mirror((0,1,0)); lo=[x.mirror((0,1,0)) for x in lo]
    return Part(s,mat,low=[(x,mat) for x in lo],proxy=union(lo),kind='spring_tor',h=H,D=D,d=D-2*d,n=round((fe-fs)/360,2))
def belleville(D,d,t,h=None,mat='spring'):
    """тарельчатая пружина: D×d×t, h — полная высота; z=0 — наружная кромка, конус сужается вверх"""
    h=h or t+.045*(D-d); c=min(.2*t,.4); return Part(rev([(D/2-c,0),(D/2,c),(D/2,t-c),(D/2-c,t),(d/2+c,h),(d/2,h-c),(d/2,h-t+c),(d/2+c,h-t)],_n(D)),mat,low=[(rev([(D/2,0),(D/2,t),(d/2,h),(d/2,h-t)],14),mat)],kind='belleville',h=h,d=d,D=D)
def wave_washer(D,d,t,h,n=3,mat='spring'):
    """волнистая пружинная шайба: D×d×t, h — полная высота волны, n — число волн; z=0..h"""
    k=max(24,8*n); a=2*pi*np.arange(k)/k; z=(h-t)/2*(1+np.cos(n*a)); g=lambda r,dz:np.stack([r*np.cos(a),r*np.sin(a),z+dz],1); A=np.stack([g(D/2,t),g(d/2,t)],1); B=np.stack([g(D/2,0),g(d/2,0)],1); return Part(skin2(A,B,closed_u=True),mat,low=[(tube(D,d,h,n=12),mat)],kind='wave',h=h,d=d,D=D)
def diaphragm_spring(D,d,t,h,n=18,w=None,Dw=None,dw=None,mat='spring'):
    """диафрагменная (лепестковая) пружина сцепления: наружный D, Ø по концам лепестков d, толщина t, полная высота h; n лепестков с прорезями w и окнами шириной dw у окружности Dw; z=0 — наружная кромка, лепестки вверх"""
    Dw=Dw or d+.62*(D-d); w=w or max(1.5,.012*D); dw=dw or min(.42*pi*Dw/n,4.5*w); r=(D/2,Dw/2,d/2+.12*(D-d)/2,d/2); f=lambda x:t/2+(h-t)*x; s=_sheet([(r[0],f(0)),(r[1],f(.38)),(r[2],f(.86)),(r[3],f(1))],t,0,2*n if n>=18 else 4*n); s=s.trim_by_plane((0,0,1),0)
    c=ext(rect2(Dw/2+dw*.4,w,0,((Dw/2+dw*.4)/2,0))+slot2(1.7*dw,dw,0,(Dw/2+.35*dw,0)),4*h+4*t,-h-t); s=diff(s,[_around(c,n)]); return Part(s,mat,low=[(rev([(D/2,0),(D/2,t),(d/2,h),(d/2,h-t)],16),mat)],proxy=rev([(D/2,0),(D/2,t),(d/2,h),(d/2,h-t)],36),kind='diaphragm',h=h,d=d,D=D)
# ───────────── чехлы ─────────────
def boot(d1,L,d2=None,n=5,depth=None,t=1.6,c1=None,c2=None,D=None,cuff=1.0,profile=None,mat='rubber'):
    """гофрированный чехол (пыльник), ось Z, z=0..L: d1 — внутренний Ø нижней манжеты (длина c1), d2 — верхней (c2), n складок глубиной depth (к верху уменьшаются вместе с Ø), D — наибольший наружный Ø складок, t — толщина резины. n=0 — гладкий куполообразный пыльник (шаровой палец). cuff — утолщение манжет (в t). profile=[(r,z),…] — своя осевая линия стенки"""
    d2=d2 or d1; c1=_clip(.12*L,3,12) if c1 is None else c1; c2=c1 if c2 is None else c2; r1,r2=d1/2+t/2,d2/2+t/2
    if profile is None:
        P=[(r1,0),(r1,c1)]; z0,z1=c1,L-c2; dep=depth or _clip(.5*(z1-z0)/max(n,1)*1.1,3*t,.22*max(d1,d2)+4*t)
        if n: # гофр: вершины скруглены двумя точками
            p=(z1-z0)/n; ro=lambda f:(D/2-t/2 if D else r1+dep)*(1-f)+(r2+dep*(.75 if d2<.8*d1 else 1))*f; ri=lambda f:r1+(r2-r1)*f+(.18*dep if D is None else max(0,.22*(D/2-r1)))*math.sin(pi*f); w=.13*p
            for i in range(n):
                zc=z0+p*(i+.5); f=i/max(1,n-1); P+=[(ro(f)-.10*dep,zc-w),(ro(f),zc),(ro(f)-.10*dep,zc+w)] if n<7 else [(ro(f),zc-.45*w),(ro(f),zc+.45*w)]
                if i<n-1: f=(i+1)/n; zc=z0+p*(i+1); P+=[(ri(f),zc-.45*w),(ri(f),zc+.45*w)] if n<7 else [(ri(f),zc)]
        else:
            Rm=(D or max(d1,d2)*1.28)/2-t/2; P+=[(r1+(Rm-r1)*math.sin(u)**.8,c1+(z1-c1)*(.30*u/(pi/2))) for u in np.linspace(0,pi/2,5)[1:]]+[(r2+(Rm-r2)*math.cos(u)**.8,c1+(z1-c1)*(.42+.58*math.sin(u))) for u in np.linspace(0,pi/2,7)[:-1]]
        P+=[(r2,L-c2),(r2,L)]
    else: P=[tuple(p) for p in profile]; L=max(p[1] for p in P)
    q=[P[0]]
    for p in P[1:]:
        if math.dist(p,q[-1])>.15: q.append(p)
    Dm=2*max(p[0] for p in q); N=_n(Dm,16,32 if n<7 else 28); S=[_sheet(q,t,0,N)]
    if profile is None and cuff:
        e=cuff*t
        for rr,c,sg,zz in((r1,c1,1,0),(r2,c2,-1,L)):
            if c>=4: x=[(rr-t/4,0),(rr+t/2+e*.8,0),(rr+t/2+e,.12*c),(rr+t/2+e,.24*c),(rr+t/2+.15*e,.30*c),(rr+t/2+.15*e,.72*c),(rr+t/2+e*.9,.78*c),(rr+t/2+e*.9,.9*c),(rr,c)]; S.append(rev([(a,zz+sg*b) for a,b in x],N))   # манжета с канавкой под хомут
    s=union(S); lo=_sheet(q[::2]+[q[-1]],t,0,10); return Part(s,mat,low=[(lo,mat)],kind='boot',h=L,d1=d1,d2=d2,D=Dm+t)
# ───────────── кольца с разрезом ─────────────
def _cring_part(cs,Rm,gap,a,mat,**info):
    g=math.degrees(2*math.asin(min(.9,gap/2/Rm))); D=2*cs.bounds()[2]; n=_n(D); s=Manifold.revolve(cs,n,360-g).rotate((0,0,g/2+a)); lo=Manifold.revolve(cs,14,360-g).rotate((0,0,g/2+a)); return s,lo
def piston_ring(D,b,t=None,kind='comp',gap=None,a=0,mat='cast_iron'):
    """поршневое кольцо: D — наружный (по цилиндру), b — высота, t — радиальная толщина; z=0..b, замок gap на угле a. kind: 'comp' компрессионное, 'chrome' с хромированной бочкообразной поверхностью, 'trap' трапециевидное (дизель), 'scraper' с проточкой снизу, 'oil' маслосъёмное с канавкой, окнами и расширителем"""
    t=t or _clip(D/24,1.5,6); gap=gap or max(.5,.006*D); R=D/2; r=R-t; c=min(.12*b,.3); S=[]
    if kind=='oil': g=.30*b; e=max(R-.25*b,r+c+.2*t); P=[(r,c),(r+c,0),(e,0),(R,.10*b),(R,.26*b),(R-.42*t,.36*b),(R-.42*t,.64*b),(R,.74*b),(R,.90*b),(e,b),(r+c,b),(r,b-c),(r,.70*b),(r+.24*t,.5*b),(r,.30*b)]
    elif kind=='trap': k=.09*t; P=[(r,k*1.6),(R-c,0),(R,c),(R,b-c),(R-c,b),(r,b-k*1.6)]
    elif kind=='scraper': P=[(r,c),(r+c,0),(R-.30*t,0),(R-.30*t,.32*b),(R-.06*t,.30*b),(R,b-c),(R-c,b),(r+c,b),(r,b-c)]
    elif kind=='chrome': P=[(r,c),(r+c,0),(R-.8*c,0),(R-.4*c,.2*b),(R,.5*b),(R-.4*c,.8*b),(R-.8*c,b),(r+c,b),(r,b-c)]
    else: P=[(r,c),(r+c,0),(R-c,0),(R,c),(R,b-c),(R-c,b),(r+c,b),(r,b-c)]
    s,lo=_cring_part(poly2(P),R-t/2,gap,a,mat); B=[(s,mat)]
    if kind=='oil':
        k=max(6,int(round(pi*D/36))); s=s-_around(box(2*t,.55*pi*D/k,.26*b,(R-t*.9,0,.37*b),a='ccl'),k,a+180/k); de=.40*b; B=[(s,mat),(Manifold.revolve(circ2(de,(r-de*.12,b/2),8)-rect2(9*t,3*b,0,(r+4.5*t+.17*de,b/2)),_n(D)),'spring')]
    return asm(*[(nm,x,m,e) for (x,m),nm,e in zip(B,('Кольцо','Пружинный расширитель'),(None,(0,0,2.5*b)))],low=[(lo,mat)],proxy=tube(D,2*r,b),kind='piston_ring',h=b,D=D,t=t)
def snap_ring(d,D,t,gap=None,a=0,c=None,mat='spring'):
    """пружинное кольцо прямоугольного сечения с разрезом: внутренний d, наружный D, толщина t, зазор gap на угле a; z=0..t (стопорные кольца подшипников, синхронизаторов)"""
    c=min(.12*t,.3) if c is None else c; r,R=d/2,D/2; s,lo=_cring_part(poly2([(r+c,0),(R-c,0),(R,c),(R,t-c),(R-c,t),(r+c,t),(r,t-c),(r,c)]),(r+R)/2,gap or max(2,.05*D),a,mat); return Part(s,mat,low=[(lo,mat)],kind='snap',h=t,d=d,D=D)
def wire_ring(D,d,gap=0,a=0,mat='spring'):
    """кольцо из проволоки Ø d (замковое, стопорное) с наружным Ø D и разрезом gap (0 — без разреза); z=0..d"""
    cs=circ2(d,((D-d)/2,d/2),8 if d<4 else 10); s,lo=(_cring_part(cs,(D-d)/2,gap,a,mat) if gap else (Manifold.revolve(cs,_n(D)),Manifold.revolve(cs,12))); return Part(s,mat,low=[(lo,mat)],kind='snap',h=d,d=D-2*d,D=D)
# ───────────── вентиляторы, крыльчатки ─────────────
def _blade(r0,r1,w0,w1,b0,b1,camber=.09,skew=0.0,nu=6,nv=6,z=0.0,tw=lambda f:f,wf=None):
    """срединная поверхность лопасти [nu][nv][3]: радиусы r0→r1, хорды w0→w1, углы установки b0→b1 (° к плоскости вращения); скруглённая вершина"""
    P=np.zeros((nu,nv,3)); v=np.linspace(-.5,.5,nv)
    for i,f in enumerate(np.linspace(0,1,nu)):
        r=r0+(r1-r0)*f; w=(w0+(w1-w0)*f)*(1 if wf is None else wf(f)); b=math.radians(b0+(b1-b0)*tw(f)); q=camber*w*(1-4*v*v); y=v*w*math.cos(b)-q*math.sin(b)+skew*f*w; h=v*w*math.sin(b)+q*math.cos(b); a=y/max(r,1e-3); P[i]=np.stack([r*np.cos(a),r*np.sin(a),z+h],1)
    return P
def fan(D,n=6,b=None,dh=None,bore=None,bolts=None,kind='steel',w=None,ang=None,t=None,hub=None,ring=False,hand=1,mat=None,blade_mat=None):
    """осевой вентилятор, ось Z, плоскость крепления z=0 (к двигателю), лопасти примерно −b/2…+b/2: D — наружный Ø (с кольцом, если оно есть), n лопастей, b — осевая глубина (или ang=(у корня,у вершины)°), w=(у корня,у вершины) — хорды, dh — Ø ступичного диска, bore — центровое отверстие, bolts=(n,Ø,Dц), hand — направление.
    kind='steel' — стальной: крестовина с приклёпанными лопастями; 'plastic' — литой со стаканом-ступицей hub=(D,h) и профильными лопастями, ring=True — с наружным кольцом"""
    R=D/2; dh=dh or (.30*D if kind=='steel' else .34*D); rh=dh/2; w=w if isinstance(w,(tuple,list)) else (w or .9*pi*D*.52/n*(.62 if n<7 else .9),)*2; w=(w[0],w[-1]); b=b or .14*D
    if ang is None: g=math.degrees(math.asin(min(.75,b/w[1]))); ang=(min(58,g*1.35),g) if kind!='steel' else (g*1.1,g)
    ang=(hand*ang[0],hand*ang[1]) if hand>0 else (-ang[0],-ang[1]); C=[]
    if kind=='steel':
        t=t or _clip(.004*D,.8,2); r0=.62*rh+.38*R*.62; r0=max(r0,rh+.03*D); ti=1.4*t; rm=r0+.42*(R-r0)
        wf=lambda f:1-.10*f**6-.12*max(0,1-f/.12)**2; P=_blade(r0,R,w[0],w[1],*ang,camber=.075,wf=wf,z=t*.5+ti); bl=skin(P,t); wa=min(.52*w[0],.95*rh*math.sin(pi/n)*2)
        # луч крестовины: у ступицы плоский, под лопастью — точно вдоль её граней (ряды и столбцы сетки лопасти), смещён по нормали
        v6=np.linspace(-.5,.5,6); dn=(ti+t)/2+.06; bang=lambda fb:math.radians(ang[0]+(ang[1]-ang[0])*fb)
        def on_blade(fb,v,dn):
            x=min(fb*5,4.999); k=int(x); Rw=P[k]*(1-x+k)+P[k+1]*(x-k); q=np.stack([np.interp(v,v6,Rw[:,c]) for c in range(3)],-1); a=np.arctan2(q[...,1],q[...,0]); be=bang(fb); return q+dn*np.stack([-np.sin(a)*math.sin(be),np.cos(a)*math.sin(be),-math.cos(be)+0*a],-1)
        W0=w[0]*wf(0); vv=lambda wd,W_:np.array([-min(.49,wd/2/W_),-.1,.1,min(.49,wd/2/W_)]); e0=on_blade(0,vv(wa,W0),dn); A=[]
        for r in (rh*.80,rh*.97,rh+.35*(r0-rh),rh+.70*(r0-rh)):
            f=_clip((r-rh)/(r0-rh),0,1); f=f*f*(3-2*f); y=np.linspace(-.5,.5,4)*wa*(1-f)+np.hypot(e0[:,0],e0[:,1])*np.arctan2(e0[:,1],e0[:,0])*f; A.append(np.stack([r*np.cos(y/r),r*np.sin(y/r),ti/2*(1-f)+e0[:,2]*f],1))
        A+=[e0]+[on_blade(fb,vv(wa*k,(w[0]+(w[1]-w[0])*fb)*wf(fb)),dn) for fb,k in((.2,.94),(.4,.80))]; arm=skin(np.array(A),ti,0); rm=r0+.4*(R-r0); rv=[]; hl=[]
        for r in np.linspace(r0+.06*(R-r0)+3,rm-5,3):   # заклёпки
            fb=(r-r0)/(R-r0); be=bang(fb); c_=on_blade(fb,np.array([0.]),(ti+.06)/2)[0]; a=math.atan2(c_[1],c_[0]); nn=np.array([math.sin(a)*math.sin(be),-math.cos(a)*math.sin(be),math.cos(be)]); d_=max(4,2.6*t); H=(t+ti+.06)/2; k=rev([(0,-H-.35*d_),(.35*d_,-H-.3*d_),(.55*d_,-H+.02),(.55*d_,-H+.1),(.3*d_,-H+.1),(.3*d_,H-.1),(.55*d_,H-.1),(.55*d_,H-.02),(.35*d_,H+.3*d_),(0,H+.35*d_)],8); rv.append(tf(k,frame(c_,nn,(1,0,0)))); hl.append(tf(cyl(.6*d_,8*H,-4*H,n=8),frame(c_,nn,(1,0,0))))
        arm=diff(arm,hl); bl=diff(bl,hl); disc=cyl(dh,ti,c=.2*ti); sp=union(disc,[_around(arm,n)]); C=[cyl(bore,99,-50)] if bore else []; C+=[many(cyl(bolts[1],99,-50,n=12),[_xy(bolts[2]/2,360*i/bolts[0]) for i in range(int(bolts[0]))])] if bolts else []; sp=diff(sp,C) if C else sp
        A=[360*i/n for i in range(n)]; B=[('Крестовина',sp,mat or 'steel_dark'),('Лопасть',[bl.rotate((0,0,a)) for a in A],blade_mat or mat or 'steel_dark',('r',.30*R,.10*R)),('Заклёпка',[k.rotate((0,0,a)) for a in A for k in rv],'zinc',('r',.30*R,.28*R))]; zz=P[...,2]; lo=[(_around(skin(P[::5,::5],t),n),B[1][2]),(cyl(dh*1.3,ti,n=10),B[0][2])]
    else:
        t=t or _clip(.012*D,1.6,5); hub=hub or (dh,max(.75*b,12)); rh=hub[0]/2; hh=hub[1]; nu,nv=(6,6) if n<8 else (5,5); wf=lambda f:1-.06*f**8; R-=.6*t if ring else 0; P=_blade(rh-.6,R-(t*.4 if ring else 0),w[0],w[1],*ang,camber=.10,skew=.10,nu=nu,nv=nv,z=hh/2,wf=wf); v=np.linspace(-1,1,nv); th=t*(.22+.78*np.sqrt(np.clip(1-v**2,0,1)))/2; nn=np.cross(np.gradient(P,axis=0),np.gradient(P,axis=1)); nn/=np.linalg.norm(nn,axis=2,keepdims=True); bl=skin2(P+nn*th[None,:,None],P-nn*th[None,:,None]); lb=_around(bl,n); lb=lb-cyl(2*rh-2.4*t,9*b+99,-4.5*b-49)
        tb=1.1*t; cup=rev([(0,0),(rh-1.4*t,0),(rh-.5*t,.4*t),(rh,1.4*t),(rh,hh-.3),(rh-.3,hh),(rh-t,hh),(rh-1.05*t,2.2*tb),(rh-2*t,tb*1.3),(0,tb*1.3)]); s=union(cup,lb)
        if bore: s=s+cyl(max(1.9*bore,bore+6),min(.8*hh,1.6*bore+4)); C.append(cyl(bore,999,-500)); s=s+_around(box(rh-bore*.9,t*.8,.55*hh,((rh+bore*.9)/2-.5,0,0)),6)
        if bolts: C.append(many(cyl(bolts[1],999,-500,n=12),[_xy(bolts[2]/2,360*i/bolts[0]) for i in range(int(bolts[0]))]))
        if ring: z0,z1=P[-1,:,2].min(),P[-1,:,2].max(); s=s+rev([(R-t*.8,z0-.3),(R,z0-.3),(R,z1+.3),(R+.6*t,z1+.9*t),(R+.6*t-.3*t,z1+1.2*t),(R-t*.8,z1+.5*t)],_n(D))
        s=diff(s,C) if C else s; B=[('Крыльчатка',s,mat or 'plastic_black')]; zz=P[...,2]; lo=[(_around(skin(P[::nu-1,::nv-1],t),n),B[0][2]),(cyl(2*rh,hh,n=10),B[0][2])]
    z0,z1=float(zz.min()),float(zz.max()); px=rev([(bore/2 if bore else 0,0),(rh,0),(rh,ti if kind=='steel' else hh),(bore/2 if bore else 0,ti if kind=='steel' else hh)],20)
    return asm(*B,low=lo,proxy=px+tube(D,2*rh-2,(z1-z0)*.6,z0+.2*(z1-z0),n=24),kind='fan',h=(ti if kind=='steel' else hh),D=D,n=n,zmin=round(z0,2),zmax=round(z1,2))
def _curve_blade(r1,r2,sweep,t,k=7,t2=None,lead=0):
    """контур загнутой лопатки от r1 (угол lead°) до r2 с отставанием sweep°; толщина t→t2"""
    f=np.linspace(0,1,k); r=r1+(r2-r1)*f; a=np.radians(lead-sweep*f**1.15); P=np.stack([r*np.cos(a),r*np.sin(a)],1); d=np.gradient(P,axis=0); d/=np.linalg.norm(d,axis=1,keepdims=True); N=np.stack([-d[:,1],d[:,0]],1); w=(t+((t2 or t)-t)*f)[:,None]/2; return poly2([tuple(p) for p in np.vstack([P+N*w,(P-N*w)[::-1]])])
def impeller(D,n=6,b=None,bore=None,hub=None,disc=None,t=None,sweep=50,b2=None,eye=None,cover=False,holes=None,ribs=0,key=None,spline=None,hand=1,mat='cast_iron'):
    """центробежное колесо насоса, ось Z: диск z=0..disc, лопатки вверх на b (у обода b2), вход Ø eye; bore — отверстие, hub=(D,L[,z0]) — ступица, t — толщина лопаток, sweep — отгиб назад (°), cover=True — покрывной диск, holes=(n,Ø,Dц) — разгрузочные отверстия, ribs — рёбер на тыльной стороне, hand — направление"""
    R=D/2; b=b or .16*D; b2=b2 or .72*b; disc=disc or max(2.5,.035*D); t=t or max(2.2,.032*D); hub=hub or (max(1.9*(bore or .12*D),.24*D),disc+.9*b); rh=hub[0]/2; h0=hub[2] if len(hub)>2 else 0; h1=h0+hub[1]; eye=eye or min(.52*D,2*rh+.36*(D-2*rh)); re=eye/2; r1=max(rh-1,.62*re) if not cover else max(rh+1,.8*re); N=_n(D); top=[(0,disc+b),(re,disc+b),(R+1,disc+b2)]
    bl=_around(ext(_curve_blade(r1,R-.01,sweep,t*.75,t2=t),b+.03,disc-.02),n)^rev([(0,0)]+[(R,0),(R,top[2][1]-.01),(re,disc+b),(0,disc+b)],N); c=min(1,.3*disc); s=union(rev([(0,0),(R-c,0),(R,c),(R,disc),(0,disc)],N),bl,rev([(0,h0),(rh-1,h0),(rh,h0+1),(rh,h1-1.2),(rh-1.2,h1),(0,h1)],_n(2*rh)))
    if cover: tc=.8*disc; q=[(re-tc,disc+b+.35*b+tc),(re-tc*.2,disc+b*.95),(re+.10*(R-re),disc+b*.90),(R,disc+b2-.02)]; s=s+rev(q+[(R,disc+b2+tc),(re+.12*(R-re)+tc*.5,disc+b*.95+tc),(re+tc*.8,disc+b*1.08+tc),(re+.1*tc,disc+b+.35*b+tc)],N)
    if ribs: s=s+(_around(box(R-rh-1,t*.8,.6*disc+.02,((R+rh)/2,0,-.6*disc)),int(ribs)))
    if hand<0: s=s.mirror((0,1,0))
    z0=min(0,h0)-(.6*disc if ribs else 0); s,rb=_bore_ops(s,bore,min(h0,0) if h0<0 else 0,max(h1,disc),key,spline)
    if holes: s=drill(s,[(*_xy(holes[2]/2,360*(i+.5)/holes[0]),0) for i in range(int(holes[0]))],holes[1])
    pr=rev([(rb,0),(R,0),(R,disc+b2),(re,disc+b),(rh,disc+b),(rh,h1),(rb,h1)] if h1>disc+b else [(rb,0),(R,0),(R,disc+b2),(re,disc+b),(rb,disc+b)],28); pr=pr+tube(2*rh,2*rb,-h0,h0) if h0<0 and rb else pr
    lo=[(tube(D,2*rb,disc,n=14) if rb else cyl(D,disc,n=14),mat),(cyl(2*rh,h1-h0,h0,n=8),mat),(_around(ext(_curve_blade(r1,R-.01,hand*sweep,t,k=3),b2,disc),n),mat)]; return Part(s,mat,low=lo,proxy=pr,kind='impeller',h=max(h1,disc+b),D=D,n=n)
def blower(D,L,n=32,di=None,bore=None,hub=None,t=None,disc=None,cone=0,double=False,hand=1,mat='zinc'):
    """барабанное («беличье») колесо вентилятора отопителя: D — наружный, L — ширина, n — вперёд загнутых лопаток, di — внутренний Ø; диск у z=0 (double=True — посередине, вход с двух сторон), cone — вынос ступичной части диска внутрь, hub=(D,L) — ступица с отверстием bore; ось Z, z=0..L"""
    di=di or .80*D; pl='plastic' in mat; t=t or (1.8 if pl else max(.6,.006*D)); disc=disc or max(1.,1.3*t); R,r=D/2.04,di/2; N=_n(D); bore=bore or 0; hub=hub or (max(2.2*bore,.16*D),max(.35*L,8)); rh=hub[0]/2; zd=L/2-disc/2 if double else 0
    k=5; f=np.linspace(0,1,k); rr=r+(R-r)*f; a=hand*np.radians(1.0*360/n)*(f**2.0*1.25-.55*f); P=np.stack([rr*np.cos(a),rr*np.sin(a)],1); bs=strip2([tuple(p) for p in P],t); Z=[(0,L)] if pl else [(0,zd),(zd+disc,L)] if double else [(disc,L)]      # пластмассовое колесо — одна отливка, стальное — лопаточный барабан, диск и ступица
    s=[_around(ext(bs,b-a,a),n)^cyl(2*R,L,n=N) for a,b in Z]
    wr=max(1.2*t,.05*(D-di)); lip=lambda z0,z1:tube(D,2*(R-.62*(R-r)),z1-z0,z0,n=N); rt=max(1.4*t,.02*L); s[-1]=s[-1]+lip(L-rt,L)
    if double: s[0]=s[0]+lip(0,rt)
    prof=[(0,zd+cone+disc/2),(rh+2,zd+cone+disc/2),(rh+2+max(4,abs(cone)),zd+disc/2),(R-.05,zd+disc/2)] if cone else [(0,zd+disc/2),(R-.05,zd+disc/2)]; dk=_sheet(prof,disc,0,N); z0=zd+cone; hb=cyl(hub[0],hub[1],z0 if not double else z0+disc/2-hub[1]/2,c=.6); hole=[cyl(bore,9*L,-4*L)] if bore else []
    if pl: S=[('Колесо',diff(union(s,dk,hb),hole),mat)]
    else: S=[('Лопаточный барабан',x,mat,None if not double else (0,0,sg*.7*L)) for x,sg in zip(s,(-1,1))]+[('Диск',diff(dk,[hb]+hole),mat,None if double else (0,0,-.5*L-abs(cone))),('Ступица',diff(hb,hole),mat,(0,0,1.9*L if double else 1.2*L))]
    pr=tube(D,di,L,n=24)+tube(D,bore,max(disc,2),zd,n=24) if bore else tube(D,di,L,n=24)+cyl(D,max(disc,2),zd,n=24); lo=[(tube(D,di,L,n=14),mat),(cyl(D,disc,zd,n=14),mat)]; return asm(*S,low=lo,proxy=pr,kind='blower',h=L,D=D,n=n)
# ───────────── ручки, маховички ─────────────
def knob_turn(D,h,kind='flute',n=None,bore=None,depth=None,insert=None,stud=None,skirt=None,dome=.12,mark=False,flat=None,mat='plastic_black'):
    """поворотная ручка/головка, ось Z, z=0 — нижний торец, вверх на h: kind 'knurl' прямая накатка, 'cross' сетка, 'flute' с n выемками, 'star' лепестковая (n лучей), 'wing' барашек, 'round' гладкая, 'ball' шар, 'cone' грибок. bore×depth — отверстие снизу (flat — лыска под D-вал), insert=(D,L[,M]) — металлическая втулка (с резьбой M), stud=(M,L) — шпилька вниз, skirt=(D,h) — юбка, mark=True — белая риска по +X"""
    R=D/2; dz=dome*h; N=_n(D,20); c=min(.06*D,.12*h,1.5); T=[(R-.9*c,h-dz-.9*c),(R-2.2*c,h-dz),(.45*R,h-.12*dz),(0,h)] if dome else [(R,h-c),(R-c,h),(0,h)]; body=rev([(0,0),(R-c,0),(R,c)]+([(R,h-dz-2*c)] if dome else [])+T,N); B=[]
    if kind in('knurl','cross'):
        m=.10*h; pk=_clip(.03*D+.7,.8,2.4) if kind=='knurl' else max(1.6,math.sqrt(.03*D*h)); ri=R-.42*pk*1.08-.35; zk=h-dz-m if dome else h-m   # сердцевина ниже впадин накатки
        s=union(_knurl(D,zk-m,'straight' if kind=='knurl' else 'cross',pitch=pk,c=.4).translate((0,0,m)),rev([(0,0),(ri-.5,0),(ri,.5),(ri,zk+.3*m),(ri-.05*D,h-.45*(h-zk)),(.45*R,h-.1*(h-zk)),(0,h)],N))
    elif kind=='flute': n=n or max(6,int(pi*D/7)); q=.30*pi*D/n; s=body-_around(cyl(2*q,h*.80+1,-1,n=10,c2=q*.8).translate((R+.35*q,0,0)),n) if h>2 else body
    elif kind=='star': n=n or 5; ri=.60*R; rl=min(.62*pi*(R*.72)/n,.32*R); cs=CrossSection.batch_boolean([circ2(2*ri)]+[CrossSection.hull(circ2(2*rl,_xy(R-rl,360*i/n))+circ2(rl*1.5,_xy(.35*R,360*i/n))) for i in range(n)],OpType.Add); g=.16*D; cs=cs.offset(g*.5,JoinType.Round,2,16).offset(-g*.5,JoinType.Round,2,16); s=ext(cs,h)^body
    elif kind=='wing': rc=.26*R+2; w=max(3,.22*rc*2); s=union(rev([(0,0),(rc-.6,0),(rc,.6),(rc*.9,h*.62),(rc*.7,h*.66),(0,h*.66)],20),[_around(ext(poly2([(rc*.4,0+.12*h),(rc*.95,.06*h),(R*.72,.36*h),(R*.98,.66*h),(R*.99,.86*h),(R*.88,.98*h),(R*.70,h),(R*.52,.86*h),(rc*.9,.56*h),(rc*.4,.56*h)]),w,-w/2).rotate((90,0,0)),2)])
    elif kind=='ball': s=ball(D,n=max(20,N//2*2)).translate((0,0,h-R)).trim_by_plane((0,0,1),max(0,h-1.93*R)); z_=max(0,h-1.93*R); s=s+cyl(.62*D,z_+.12*D,0,c=.5,c2=0) if z_>.5 else s.translate((0,0,-z_))
    elif kind=='cone': s=rev([(0,0),(.34*R,0),(.38*R,.1*h),(.42*R,.38*h),(.62*R,.56*h),(.95*R,.64*h),(R,.72*h),(.94*R,.82*h),(.70*R,.93*h),(.36*R,.985*h),(0,h)],N)
    else: s=body
    if skirt: s=s+rev([(0,0),(skirt[0]/2-.4,0),(skirt[0]/2,.4),(skirt[0]/2,skirt[1]*.6),(R*.9,skirt[1]*1.5),(0,skirt[1]*1.5)],N)
    z0=0
    if insert: Di,Li=insert[:2]; M=insert[2] if len(insert)>2 else None; e=.02*h; s=s-cyl(Di,Li-e+.01,-.01); b=cyl(Di,Li,-e,c=.3); b=b-(tap(M,near(PITCH,M),Li+1).translate((0,0,-e-.5)) if M else cyl(bore or .55*Di,Li+2,-e-1)); B=[('Втулка',b,'brass',(0,0,-1.3*Li))]; z0=-e
    elif bore: dp=depth or .6*h; k=cyl(bore,dp+.02,-.02); k=k-box(bore,bore*2,dp+1,(bore/2-.0+ (flat-bore/2 if flat else bore),0,-.5),a='lcl') if flat else k; s=s-union(k,rev([(0,-.01),(bore/2+.5,-.01),(bore/2-.05,.5),(0,.5)],16))
    if stud: M,Ls=stud; P=near(PITCH,M); B.append(('Шпилька',rod(M,P,Ls+.4*h,c0=P*.8).translate((0,0,-Ls)),'zinc',(0,0,-.8*h))); s=s-cyl(M+.02,.4*h+.02,-.02); z0=-Ls
    mk=[]
    if mark: wm=max(.9,.035*D); zt=h-dz; k=box(R*.62,wm,3*h,(R*.80,0,-h)); k=k^s; k=k-s.translate((0,0,-.35)); k=k^cyl(2*D if kind not in('knurl','cross') else 2*ri-.2,2*h,(zt-2.2*c if kind not in('knurl','cross') else zk) if dome else h-c); mk=[(k.translate((0,0,.02)),'label')] if not k.is_empty() else []
    lo=[(box(D,.3*D,h),mat)] if kind=='wing' else [(rev([(0,0),(.4*R,0),(.45*R,.4*h),(R,.7*h),(.7*R,.93*h),(0,h)],8),mat)] if kind=='cone' else [(rev([(0,0),(.31*D,0),(.5*D,h-R),(.36*D,h-.14*D),(0,h)],8),mat)] if kind=='ball' else [(cyl(D*.95,h,n=10),mat)]; lo+=[(cyl(stud[0],stud[1]+.1*h,-stud[1],n=6),'zinc')] if stud else []; return asm(('Ручка',Part([(s,mat)]+mk)),*B,low=lo,kind='knob',h=h,D=D)
def handwheel(D,dr=None,spokes=4,hub=None,bore=None,dish=0,handle=None,waves=0,sq=None,key=None,mat='cast_iron',grip_mat='plastic_black'):
    """маховичок, ось Z, ступица z=0..: D — наружный Ø обода, dr — Ø сечения обода, spokes — спиц, hub=(D,L), bore/sq/key — отверстие, dish — подъём плоскости обода над серединой ступицы, handle=(Ø,h) — ручка-палец на ободе, waves — волн на ободе (вентильный маховичок)"""
    dr=dr or max(5,.09*D); Rm=(D-dr)/2; hub=hub or (max(.2*D,2*(bore or sq or 6)),max(1.3*dr,.16*D)); rh=hub[0]/2; zr=hub[1]/2+dish; N=_n(D,24); m=8 if dr<10 else 10
    if waves: k=max(24,(10 if waves<5 else 8)*waves); a=2*pi*np.arange(k)/k; r=Rm-.045*D*(1+np.cos(waves*a))/2; P=np.stack([r*np.cos(a),r*np.sin(a),0*a+zr],1); b=2*pi*np.arange(m)/m; e=np.stack([np.cos(a),np.sin(a),0*a],1); rim=loft(P[:,None]+dr/2*(np.cos(b)[None,:,None]*e[:,None]+np.sin(b)[None,:,None]*np.array([0,0,1.])),closed=True); Rm=Rm-.045*D
    else: rim=torus(2*Rm,dr,zr,n=N,m=m)
    dsp=.62*dr; k=4 if dish else 2; X=np.linspace(rh*.7,Rm,k+1); f=(X-X[0])/(X[-1]-X[0]); Z=hub[1]/2+dish*f*f*(3-2*f); b=2*pi*np.arange(8)/8; R_=np.stack([np.stack([0*b+x,dsp*.62*(1.25-.35*g)*np.cos(b),z+dsp*.40*np.sin(b)],1) for x,z,g in zip(X,Z,f)]); sp=loft(R_)
    s=union(rim,[_around(sp,int(spokes),180/spokes if waves else 0)] if spokes else [cyl(2*Rm,.4*dr,zr-.2*dr,n=N)],rev([(0,0),(rh-.8,0),(rh,.8),(rh,hub[1]-.8),(rh-.8,hub[1]),(0,hub[1])],_n(2*rh))); s,rb=_bore_ops(s,bore,0,hub[1],key,None); s=s-ext(ngon2(4,sq),hub[1]+2,-1) if sq else s; B=[('Маховичок',s,mat)]
    b0=bore or sq or 0; pr=torus(2*Rm,dr*.95,zr,n=24,m=6)+(tube(2*rh,b0,hub[1]) if b0 else cyl(2*rh,hub[1])); lo=[(torus(2*Rm,dr,zr,n=14,m=4),mat),(cyl(2*rh,hub[1],n=8),mat)]
    if handle: dh,hh=handle; zt=zr+.40*dr; g=rev([(0,zt),(.32*dh,zt),(.40*dh,zt+.06*hh),(.5*dh,zt+.55*hh),(.46*dh,zt+.86*hh),(.28*dh,zt+.98*hh),(0,zt+hh)],14).translate((Rm,0,0)); B.append(('Рукоятка',g-s,grip_mat,(0,0,1.3*hh))); q=cyl(.9*dh,hh,zt,n=8).translate((Rm,0,0)); pr=pr+q; lo.append((q,grip_mat))
    return asm(*B,low=lo,proxy=pr,kind='handwheel',h=hub[1],D=D)
