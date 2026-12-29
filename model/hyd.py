"""hyd.py — трубопроводы, шланги, пневматика, гидравлика, баки и баллоны, тросы и тяги.   import hyd / from hyd import *
ОДНО ПРАВИЛО НА ВСЁ — «РАМКА СТЫКА»: начало — в плоскости торца штуцера (место посадки трубки), +Z — ИЗ штуцера В трубку.
 • у штуцеров, баллонов, клапанов такие рамки лежат в info['ports'];  у трубок, шлангов, тросов — в info['ends'];
 • накидная гайка, ниппель, муфта построены сразу в рамке стыка: union_nut(16).tf(порт) сидит на штуцере, F.add(…,at=труба.info['ends']) — на трубе;
 • трасса начинается прямо из порта: route(портA,None,портB,None,r=40).
Ввёртные детали — как болты в fast: опорная плоскость z=0, +Z наружу, резьба уходит вниз. Рамки в info едут вместе с деталью при .tf()/.mirror().
ОГЛАВЛЕНИЕ
 трассы     port_of, route, flex, coil_path, fillet, at_path, clip_on, end_frames, path_len
 стык       union_nut, tube_nut, nipple, ferrule, flare, joint
 трубки     tube_line, pipe_flange
 штуцеры    fitting, elbow, tee, cross, multi, bulkhead, adapter, coupling, plug, banjo, banjo_bolt, banjo_set
 шланги     hose, rad_hose, bellows_hose, spiral_guard
 крепление  p_clip, clip_multi, tube_block, grommet, sleeve, cable_tie
 баки       air_tank, tank_strap, tank_cradle, tank_box, filler_neck, filler_cap, chain
 арматура   drain_cock, drain_valve, hand_valve, test_valve, check_valve, sensor, manometer
 тросы,тяги cable, wire_rope, rod_end, tie_rod
СОСТАВ: детали из нескольких физических вещей приходят с именами частей (core.SM: имя и вынос при разборке) — «Рукав», «Гайка накидная», «Ниппель», «Муфта обжимная»…; bodies[0] — всегда основное тело."""
import sys, math
import numpy as np
import fast
from core import *
from fast import near, seal_washer, clamp_worm
# ───────────── таблицы размеров ─────────────
SHEX={4:7,5:8,6:10,8:12,10:14,12:17,14:19,16:22,18:24,20:27,22:30,24:32,27:36,30:41,33:46,36:50,42:55,48:65}   # М → шестигранник штуцера/корпуса
SNUT={6:8,8:10,10:12,12:14,14:17,16:19,18:22,20:24,22:27,24:30,26:32,27:32,30:36,33:41,36:46,42:55}             # М → ключ накидной и упорной гайки
MTUB={4:10,5:10,6:12,8:14,10:16,12:18,14:20,15:22,16:24,18:26,20:27,22:30,25:33,28:36}                          # Ø трубки → М накидной гайки
def _P(M): return 1.5 if M>=11.5 else 1.0
def _M(D): return near(MTUB,D)
def _D(M): return min(MTUB,key=lambda d:(abs(MTUB[d]-M),-d))
_seen=set()
def _warn(s):
    if s not in _seen: _seen.add(s); print('hyd: ВНИМАНИЕ —',s,file=sys.stderr)
# ───────────── деталь с «живыми» рамками ─────────────
def _rh(M):
    M=np.array(M,float)
    if np.linalg.det(M[:3,:3])<0: M[:3,0]*=-1
    return M
def _mvi(v,T):
    if isinstance(v,np.ndarray):
        if v.shape==(4,4): return _rh(T@v)
        if v.ndim==2 and v.shape[1]==3: return pts_tf(T,v).view(type(v))
    if isinstance(v,(list,tuple)) and len(v) and isinstance(v[0],np.ndarray): return [_mvi(x,T) for x in v]
    return v
class FPart(Part):
    """Part, у которого рамки и трассы в info (ports, ends, at, tube, path…) преобразуются вместе с телом"""
    __slots__=()
    def tf(s,T): return _fp(Part.tf(s,T),np.asarray(T,float))
    def __add__(s,o): return _fp(Part.__add__(s,o))
def _fp(q,T=None):
    p=FPart.__new__(FPart); p.bodies,p.low,p.proxy=q.bodies,q.low,q.proxy; p.info=dict(q.info) if T is None else {k:_mvi(v,T) for k,v in q.info.items()}; return p
# ───────────── составные части ─────────────
def _in(p,name,ex=(0,0,0)):
    """тела детали p как часть(и) сборки: безымянные получают имя name, уже названные — «name › своё имя»; ex — вынос в осях p"""
    v=np.asarray(ex,float); own=SM('',name,v); G={}; o=[]
    for b,m in p.bodies:
        if isinstance(m,SM): g=G.setdefault(m.gid,SM('','').gid); o.append((b,SM(m,m.sub if m.sub==name else f'{name} › {m.sub}',v+m.ex,g)))
        else: o.append((b,SM(m,name,v,own.gid)))
    return o
def _tb(L,T,R=None):
    """тела [(тело,материал),…] вместе с выносами частей → в рамку T"""
    T=np.asarray(T,float); return [(tf(b,T),m.turn(T[:3,:3]) if isinstance(m,SM) else m) for b,m in L]
def _fin(B):
    """если часть всего одна — имена не нужны (деталь однодетальная)"""
    return B if len({m.gid for _,m in B if isinstance(m,SM)}|{0 for _,m in B if not isinstance(m,SM)})>1 else [(b,str(m)) for b,m in B]
def _side(P):
    """направление поперёк плоскости трассы — туда отводятся оплётка и оболочка, чтобы не налечь на рукав или трос"""
    P=np.asarray(P,float); u=np.linalg.svd(P-P.mean(0))[2]; v=u[2] if len(P)>2 else u[-1]; return v if v[np.argmax(np.abs(v))]>0 else -v
def _hole(M,z0,z1): return cyl(2*_ci(M/2,12)+.02,z1-z0,z0,n=12)      # гладкий проход под резьбу М (гайка сидит на резьбе без врезания)
# ───────────── сборщик: полное тело, упрощённое (low) и прокси без резьбы ─────────────
def _nt(d): return 10 if d<7 else 12 if d<13 else 16 if d<24 else 20 if d<34 else 24
def _nc(D): return 6 if D<1.5 else 8 if D<5 else 10 if D<8 else 12 if D<15 else 16 if D<26 else 20 if D<42 else 24 if D<85 else 32
def _r3(*a): return [round(float(x),3) for x in a]
def _cl(b):
    """выбросить вырожденные осколки (|V| < 0,05 мм³), остающиеся при касании поверхностей"""
    L=b.decompose()
    if len(L)<2: return b
    K=[x for x in L if abs(x.volume())>.05]; return b if len(K)==len(L) else Manifold.compose(K)
def _thr(d,P,L,z=0,c0=0,c1=0): d,P,L,c0,c1=_r3(d,P,L,c0,c1); return fast._rod(d,P,L,0.0,c0,c1,_nt(d)).translate((0,0,float(z)))
def _tap(d,P,L,z=0): d,P,L=_r3(d,P,L); return fast._rod(d,P,L,.06,0.0,0.0,_nt(d)).translate((0,0,float(z)))
class _Mk:
    """T — рамка, в которой задаются следующие элементы. put/cut: low/prox = 0 — как полное тело, None — не участвует.
    sub(имя,вынос) — следующие put идут в отдельную часть детали (low и прокси остаются общими); sub() — снова основное тело. Вырезы cut действуют на все части. Где части перекрываются, объём достаётся той, у которой p больше (основное тело — 0), при равных — последней;
    own=[тела] — у части свои вырезы и делёжка её не касается (гайка на резьбе)"""
    def __init__(s): s.b=[];s.c=[];s.lb=[];s.lc=[];s.pb=[];s.pc=[];s.T=None;s.px=False;s.ex=[];s.P=[];s.cur=None;s.nm={}
    def _t(s,b): return b if s.T is None else b.transform(np.asarray(s.T,float)[:3,:4])
    def _v(s,e): return np.asarray(e,float) if s.T is None else np.asarray(s.T,float)[:3,:3]@np.asarray(e,float)
    def sub(s,name=None,ex=(0,0,0),p=1,own=None):
        if name is None or isinstance(name,dict): s.cur=name
        else: s.cur=dict(name=name,ex=s._v(ex),p=p,own=None if own is None else [s._t(x) for x in own],b=[]); s.P.append(s.cur)
        return s.cur
    def put(s,b,low=0,prox=0):
        (s.b if s.cur is None else s.cur['b']).append(s._t(b))
        if low is not None: s.lb.append(s._t(b if isinstance(low,int) else low))
        if prox is not None: s.pb.append(s._t(b if isinstance(prox,int) else prox))
        return s
    def cut(s,b,low=None,prox=0):
        s.c.append(s._t(b))
        if low is not None: s.lc.append(s._t(b if isinstance(low,int) else low))
        if prox is not None: s.pc.append(s._t(b if isinstance(prox,int) else prox))
        return s
    def rev(s,pts,n=None,nl=8,low=None):
        """тело вращения; low — упрощённый контур"""
        m=max(p[0] for p in pts); return s.put(rev(pts,n or seg(m)),rev(low or pts,min(nl if m<20 else 12 if m<60 else 20,n or 99)))
    def bore(s,pts,n=None,low=None,prox=0): return s.cut(rev(pts,n or max(8,seg(max(p[0] for p in pts))//4*4)),low,prox)
    def hexa(s,S,h,z=0,ch=True,both=False,k=6): return s.put(hexp(S,h,z,ch,both,k),ext(ngon2(k,S),h,z))
    def thr(s,d,P,L,z=0,c0=None,c1=None):
        """наружная резьба z..z+L; c0,c1 — фаски концов (None — P·0,8)"""
        s.px=True; c0=P*.8 if c0 is None else c0; c1=P*.8 if c1 is None else c1
        return s.put(_thr(d,P,L,z,c0,c1),cyl(d-.4*P,L,z,n=8),cyl(d-.65*P,L,z,n=16))
    def tap(s,d,P,L,z=0,low=None):
        """внутренняя резьба z..z+L"""
        s.px=True; return s.cut(_tap(d,P,L,z),low,cyl(d-.6*P,L,z,n=16))
    def nose(s,M,P,L,z=0,rb=None):
        """резьбовой конец под накидную гайку: резьба z..z+L, на торце конус 74° под ниппель; rb — радиус канала"""
        rf,rb_=_cone(M,P); rb=min(rb or rb_,rf-.5); dz=(rf-rb)/math.tan(math.radians(37)); s.thr(M,P,L,z,0)
        return s.cut(rev([(0,z+L-dz),(rb,z+L-dz),(rf,z+L),(rf,z+L+1),(0,z+L+1)],16))
    def socket(s,M,P,z=0,h=None,rb=None):
        """внутренняя резьба под упорную гайку: вход при z, вглубь −Z; дно — конус"""
        h=h or _dep(M,P); rf=(M-1.0825*P)/2; rb=min(rb or .28*M,rf-1); s.tap(M,P,h+1,z-h); s.cut(rev([(0,z-.01-P*.7),(M/2-P*.55,z-.01-P*.7),(M/2+.4,z+.01),(M/2+.4,z+.5),(0,z+.5)],16))
        return s.cut(rev([(0,z-h-(rf-rb)),(rb,z-h-(rf-rb)),(rf,z-h),(rf,z-h+.2),(0,z-h+.2)],16))
    def also(s,b,mat,low=0,name=None,ex=(0,0,0),join=False):
        """тело другого материала — отдельной частью name (join — та же часть, что и предыдущая с этим именем)"""
        if name: q=s.nm.get(name) if join else None; mat=s.nm[name]=SM(mat,name,s._v(ex),None if q is None else q.gid)
        s.ex.append((s._t(b),mat,None if low is None else s._t(b if isinstance(low,int) else low))); return s
    def solid(s): return _cl(diff(union(s.b+[b for q in s.P for b in q['b']]),s.c))
    def pieces(s,mat,name=None,ex=(0,0,0),split=None):
        """[(тело,материал с именем части),…]: основное тело (name) и части; split=(z,имя,вынос) — верх основного тела выше z — отдельная часть"""
        if not s.P and not split: return [(s.solid(),SM(mat,name,ex) if name else mat)]
        L=[dict(name=name or 'Корпус',ex=np.asarray(ex,float),p=0,own=None,b=s.b)]+s.P; raw=[union(q['b']) for q in L]; o=[]
        for i,q in enumerate(L):
            b=_cl(diff(raw[i],s.c+(q['own'] if q['own'] is not None else [raw[j] for j,w in enumerate(L) if j!=i and w['own'] is None and (w['p'],j)>(q['p'],i)])))
            if i==0 and split: u,b=b.split_by_plane((0,0,1),split[0]); o+=[(b,SM(mat,q['name'],q['ex'])),(u,SM(mat,split[1],split[2]))]
            elif not b.is_empty(): o.append((b,SM(mat,q['name'],q['ex'])))
        return o
    def done(s,mat='zinc',name=None,split=None,**info):
        B=_fin(s.pieces(mat,name or ('Корпус' if s.nm else None),split=split)+[(b,m) for b,m,l in s.ex]); lo=[(diff(union(s.lb),s.lc),mat)]+[(l,str(m)) for b,m,l in s.ex if l is not None]
        pr=union(diff(union(s.pb),s.pc),[b for b,m,l in s.ex]) if s.px else None
        return FPart(B,mat,low=lo,proxy=pr,**info)
def _Ln(M): return round(.5*M+2)    # длина резьбы упорной гайки
def _dep(M,P=None):
    """глубина внутренней резьбы корпуса под упорную гайку с муфтой на штатную трубку"""
    P=P or _P(M); D=_D(M); return _Ln(M)+.5*D+2.5-max(0,(M-1.0825*P)/2-D/2-.5)+.4
def _ci(r,n): return r/math.cos(pi/n)    # радиус вершин многоугольника, описанного вокруг r — чтобы труба Ø 2r входила без врезания
def _cone(M,P): return (M-1.2269*P)/2-.8,max(1.2,.25*M)    # радиусы раструба на торце и канала
# ───────────── трассы ─────────────
class Route(np.ndarray):
    """готовая трасса (точки n×3, углы уже скруглены): tube_line, hose, cable берут её как есть"""
    def __array_finalize__(s,o): pass
def _route(P): return np.asarray(P,float).view(Route)
def _step(r): return min(12,max(4,math.degrees(2*math.acos(max(-1,1-min(1,.2/max(r,.2)))))))
def fillet(pts,r,lead=(0,0)):
    """скруглить углы ломаной радиусом r (число или список по внутренним вершинам), оставив прямые участки lead у концов; тесные углы получают меньший радиус. → Route"""
    P=[np.asarray(p,float) for p in pts]; Q=[P[0]]
    for p in P[1:]:
        if np.linalg.norm(p-Q[-1])>1e-3: Q.append(p)
    P=np.array(Q); n=len(P)
    if n<3: return _route(P)
    d=np.diff(P,axis=0); L=np.linalg.norm(d,axis=1); d=d/L[:,None]; th=np.arccos(np.clip((d[:-1]*d[1:]).sum(1),-1,1)); R=np.broadcast_to(np.asarray(r,float),(n-2,)).copy()
    if (th>math.radians(176)).any(): raise ValueError('трасса: разворот на 180° в одной точке — добавьте промежуточную точку via')
    do=(th>math.radians(21))|((th>math.radians(3))&(np.minimum(L[:-1],L[1:])>2.5*R)); t=np.where(do,R*np.tan(th/2),0.0)
    av=L.copy(); av[0]-=lead[0]; av[-1]-=lead[1]; av=np.maximum(av,L*.05); need=np.r_[0,t]+np.r_[t,0]; k=np.minimum(1,av/np.maximum(need,1e-9)); t=t*np.minimum(k[:-1],k[1:]); out=[P[0]]
    for i in range(n-2):
        b=P[i+1]
        if t[i]<1e-3: out.append(b); continue
        ri=t[i]/math.tan(th[i]/2); a=b-d[i]*t[i]; c=b+unit(d[i+1]-d[i])*(ri/math.cos(th[i]/2)); m=max(2,int(math.ceil(math.degrees(th[i])/_step(ri)-.01)))
        for w in np.linspace(0,th[i],m+1): out.append(c+(a-c)*math.cos(w)+d[i]*(ri*math.sin(w)))
    out.append(P[-1]); q=[out[0]]
    for p in out[1:]:
        if np.linalg.norm(p-q[-1])>1e-2: q.append(p)
    q[-1]=P[-1]; return _route(q)
def _pd(p,d):
    if np.shape(p)==(4,4): T=np.asarray(p,float); return T[:3,3],unit(T[:3,2] if d is None else d)
    return np.asarray(p,float),unit(d)
def route(p0,dir0,p1,dir1,via=(),r=40,lead=25):
    """трасса трубки/шланга от p0 до p1: dir0, dir1 — куда трубка ВЫХОДИТ из каждого конца (оба — от штуцера наружу); via — промежуточные точки; r — радиус гиба; lead — прямой участок у концов
    (одно число или пара). Вместо точки можно дать рамку стыка 4×4 и dir=None. → Route"""
    p0,u0=_pd(p0,dir0); p1,u1=_pd(p1,dir1); l0,l1=(lead,lead) if np.ndim(lead)==0 else lead; V=[np.asarray(v,float) for v in via]; w=p1-p0; D=np.linalg.norm(w)
    if not V and D>1e-6 and np.dot(u0,w)/D>.99999 and np.dot(u1,w)/D<-.99999: return _route([p0,p1])
    t0=t1=r
    for _ in range(30):
        q0=p0+u0*(l0+t0); q1=p1+u1*(l1+t1); a=(V[0] if V else q1)-q0; b=(V[-1] if V else q0)-q1; na,nb=np.linalg.norm(a),np.linalg.norm(b)
        A=math.acos(np.clip(np.dot(u0,a)/max(na,1e-9),-1,1)); B=math.acos(np.clip(np.dot(u1,b)/max(nb,1e-9),-1,1)); f=lambda x: r*math.tan(min(x,math.radians(150))/2)
        t0=.5*t0+.5*f(A); t1=.5*t1+.5*f(B)
    P=fillet([p0,p0+u0*(l0+t0),*V,p1+u1*(l1+t1),p1],r,(l0,l1)); m=_rmin(P)
    if m<.6*r: _warn(f'route: тесно, радиус гиба местами {m:.0f} вместо {r:g} мм (от {np.round(p0)} до {np.round(p1)})')
    return P
def flex(p0,dir0,p1,dir1,L=None,sag=0,lead=20,n=28):
    """свободно висящий шланг: плавная кривая между концами (dir — наружу из штуцеров). L — полная длина шланга, мм (кривая подбирается под неё); sag — провис вниз по −Z, мм. → Route"""
    p0,u0=_pd(p0,dir0); p1,u1=_pd(p1,dir1); l0,l1=(lead,lead) if np.ndim(lead)==0 else lead; a=p0+u0*l0; b=p1+u1*l1; D=max(np.linalg.norm(b-a),1.0); t=np.linspace(0,1,n+1)[:,None]
    def cur(k): C=a*(1-t)**3+(a+u0*k)*3*t*(1-t)**2+(b+u1*k)*3*t*t*(1-t)+b*t**3; C=C-np.array([0,0,1.0])*sag*16*(t*(1-t))**2; return np.vstack([p0[None],C,p1[None]])
    k=D*.4
    if L is not None:
        lo,hi=.02*D,.05*D; full=path_len(cur(lo))
        if L<full-.5: _warn(f'flex: длина {L:g} меньше минимально возможной {full:.0f} мм'); k=lo
        else:
            while path_len(cur(hi))<L and hi<60*D: hi*=1.6
            for _ in range(40): k=(lo+hi)/2; lo,hi=(k,hi) if path_len(cur(k))<L else (lo,k)
            if k<.2*D and path_len(cur(.2*D))>L+1: _warn(f'flex: при длине {L:g} мм шланг переломится у концов, нужно ≥ {math.ceil(path_len(cur(.3*D))/5)*5} мм (или L=None)')
    P=cur(k); q=[P[0]]
    for p in P[1:]:
        if np.linalg.norm(p-q[-1])>.05: q.append(p)
    return _route(q)
def coil_path(p0,p1,D=80,turns=1,pitch=14,at=.5,x=None,lead=25):
    """прямая трасса p0→p1 с петлёй-компенсатором: turns витков Ø D (по оси трубки), соседние витки сдвинуты на pitch; at — место петли (доля длины), x — в какую сторону от прямой она выступает. → Route"""
    T,L=along(p0,p1,x); m=max(1,int(round(turns))); H=pitch*m; zc=L*at; s=max(5,min(5*pitch,zc-lead,L-zc-lead)); a=np.linspace(0,2*pi*m,m*28+1); C=np.stack([D/2-D/2*np.cos(a),H*(a/(2*pi*m)-.5),zc+D/2*np.sin(a)],1)
    u=np.linspace(0,1,8)[:-1]; f=u*u*(3-2*u); A=np.stack([0*u,-H/2*f,zc-s+s*u],1); B=np.stack([0*u,H/2*f,zc+s-s*u],1)[::-1]; return _route(pts_tf(T,np.vstack([[(0,0,0)],A,C,B,[(0,0,L)]])))
def _path(path,r,rdef):
    if isinstance(path,Route): return np.asarray(path,float)
    r=rdef if r is None else r; return np.asarray(fillet(path,r),float) if np.max(r)>0 else np.asarray(path,float)
def path_len(P):
    """длина трассы, мм"""
    return float(np.linalg.norm(np.diff(np.asarray(P,float),axis=0),axis=1).sum())
def _rmin(P):
    P=np.asarray(P,float)
    if len(P)<3: return 1e9
    d=np.diff(P,axis=0); L=np.linalg.norm(d,axis=1); d/=L[:,None]; th=np.arccos(np.clip((d[:-1]*d[1:]).sum(1),-1,1)); m=th>.02; return float((np.minimum(L[:-1],L[1:])[m]/(2*np.tan(th[m]/2))).min()) if m.any() else 1e9
def port_of(p,i=0,T=None):
    """рамка стыка №i детали p (ports штуцера, клапана, бака или ends трубки, шланга); T — где стоит сама деталь (матрица из at). Для route: route(port_of(f1,0,T1),None,port_of(f2,0,T2),None,r=30). Не путать с registry.port(рисунок,имя) — та даёт посадочное место соседнего рисунка (рамки совместимы)"""
    L=p.info.get('ports') or p.info.get('ends')
    if not L: raise KeyError('у детали нет ни ports, ни ends')
    return np.array(L[i],float) if T is None else _rh(np.asarray(T,float)@L[i])
def end_frames(P,up=None):
    """[T0,T1] — рамки стыка на концах трассы (+Z внутрь трубки)"""
    P=np.asarray(P,float); return [frame(P[0],P[1]-P[0],up),frame(P[-1],P[-2]-P[-1],up)]
def at_path(P,s=None,up=(0,0,1),frac=None):
    """рамка на трассе на расстоянии s мм от начала (отрицательное — от конца) или на доле frac: +Z вдоль трассы, X — к направлению up"""
    P=np.asarray(P.info['path'] if isinstance(P,Part) else P,float); c=np.r_[0,np.cumsum(np.linalg.norm(np.diff(P,axis=0),axis=1))]; s=c[-1]*frac if s is None else (s+c[-1] if s<0 else s); i=int(np.clip(np.searchsorted(c,s,side='right')-1,0,len(P)-2)); d=P[i+1]-P[i]
    return frame(P[i]+d*((s-c[i])/(c[i+1]-c[i])),d,up)
def clip_on(clip,P,s=None,up=(0,0,1),frac=None,i=0):
    """матрица установки хомута/скобы/втулки clip на трассу P (или трубку) в точке s мм: ось трубки совпадает с info['tube'] хомута, нормаль его опорной плоскости смотрит вдоль up"""
    f=clip.info['tube'] if 'tube' in clip.info else clip.info['tubes'][i]; w=np.linalg.inv(f)[:3,:3]@np.array([0,0,1.0]); T=at_path(P,s,up,frac); return T@Rz(-math.degrees(math.atan2(w[1],w[0])) if np.hypot(w[0],w[1])>1e-6 else 0)@inv(f)
def _tubemesh(P,ro,ri=None,n=12,up=None,mod=None,tw=None,what='трубка'):
    """трубка вдоль точек P с радиусами ro[i] и каналом ri[i] (None — сплошная); mod[k,n] — добавка к наружному радиусу; tw[k] — поворот сечения, рад. Канал — описанный многоугольник (труба Ø 2ri входит)"""
    P=np.asarray(P,float); k=len(P); ro=np.broadcast_to(np.asarray(ro,float),(k,)); T,N,B=path_frames(P,up); N,B=(N,B) if tw is None else (N*np.cos(tw)[:,None]+B*np.sin(tw)[:,None],B*np.cos(tw)[:,None]-N*np.sin(tw)[:,None]); d=np.diff(P,axis=0); d/=np.linalg.norm(d,axis=1)[:,None]; d=np.vstack([d[:1],d,d[-1:]]); h=1/np.maximum(.35,(d[1:]*T).sum(1)); u=d[1:]-d[:-1]; l=np.linalg.norm(u,axis=1); u=np.where(l[:,None]>1e-6,u/np.maximum(l,1e-9)[:,None],0)
    a=2*pi*np.arange(n)/n; E=np.cos(a)[None,:,None]*N[:,None]+np.sin(a)[None,:,None]*B[:,None]; E=E+((h-1)[:,None]*np.einsum('kni,ki->kn',E,u))[:,:,None]*u[:,None]
    R=ro[:,None]+(0 if mod is None else mod)*np.ones((1,n)); V=[(P[:,None]+E*R[:,:,None]).reshape(-1,3)]; j=np.arange(n); j1=(j+1)%n; I=(np.arange(k-1)*n)[:,None]; a_=(I+j).ravel(); b_=(I+j1).ravel(); c_=b_+n; d_=a_+n; F=[np.stack([a_,b_,c_],1),np.stack([a_,c_,d_],1)]; e=(k-1)*n
    if ri is None: f=np.stack([np.zeros(n-2,int),j[1:-1],j[2:]],1); F+=[f[:,::-1],f+e]
    else:
        ri=np.minimum(_ci(np.broadcast_to(np.asarray(ri,float),(k,)),n),ro-.12); o=k*n; V.append((P[:,None]+E*ri[:,None,None]).reshape(-1,3)); F+=[np.stack([a_,c_,b_],1)+o,np.stack([a_,d_,c_],1)+o]
        F+=[np.stack([j,j+o,j1+o],1),np.stack([j,j1+o,j1],1),np.stack([j,j1+o,j+o],1)+e,np.stack([j,j1,j1+o],1)+e]
    return mesh_solid(np.vstack(V),np.vstack(F),what)
def _thin(P,tol):
    """прорядить трассу для упрощённого тела"""
    P=np.asarray(P,float); keep=[0,len(P)-1]; st=[(0,len(P)-1)]
    while st:
        a,b=st.pop()
        if b-a<2: continue
        d=P[b]-P[a]; l=np.linalg.norm(d); q=P[a+1:b]-P[a]; h=np.linalg.norm(q-np.outer(q@d/max(l*l,1e-9),d),axis=1) if l>1e-6 else np.linalg.norm(q,axis=1); i=int(np.argmax(h))
        if h[i]>tol: i+=a+1; keep.append(i); st+=[(a,i),(i,b)]
    return P[sorted(keep)]
def _trim(P,s0,s1):
    """трасса, укороченная на s0 от начала и s1 от конца (отрицательные — удлинить)"""
    P=[np.asarray(p,float) for p in P]
    for s in(s0,s1):
        if s<0: P[0]=P[0]-unit(P[1]-P[0])*(-s)
        while s>1e-9:
            l=np.linalg.norm(P[1]-P[0])
            if l>s+1e-6 or len(P)==2: P[0]=P[0]+(P[1]-P[0])*min(.98,s/l); break
            P.pop(0); s-=l
        P=P[::-1]
    return np.array(P)
def _off(P,L):
    """насколько трасса уходит от оси конца 0 на длине L"""
    P=np.asarray(P,float); u=unit(P[1]-P[0]); c=0; m=0
    for a,b in zip(P[:-1],P[1:]):
        l=np.linalg.norm(b-a); e=a+(b-a)*min(1,(L-c)/l) if l>1e-9 else b; v=e-P[0]; m=max(m,float(np.linalg.norm(v-u*np.dot(v,u)))); c+=l
        if c>=L: break
    return m
def _ends(e):
    """вид концов: строка (для обоих) | (вид, {параметры}) | (вид0, вид1), где вид — строка, None или (строка,{…}) → [(вид,{…}),(вид,{…})]"""
    if e is None or isinstance(e,str): e=(e,e)
    elif len(e)==2 and isinstance(e[0],str) and isinstance(e[1],dict): e=(e,e)
    return [('plain',{}) if x is None else (x,{}) if isinstance(x,str) else (x[0] or 'plain',dict(x[1])) for x in e]
# ───────────── стык: гайки, ниппели, муфты ─────────────
def _jd(M,P,D):
    """размеры стыка: внутр. Ø резьбы, Ø буртика ниппеля, Ø хвостовика, высота буртика"""
    dm=M-1.0825*P; dk=dm-.5; dt=min(1.05*D+2.4,dk-1.8); return dm,dk,(dt if dt>D+.7 else D),.1*M+1
def union_nut(M=16,P=None,S=None,D=None,e=None,neck=0,mat='zinc'):
    """накидная гайка М×P под ключ S на трубку Ø D, в рамке стыка: резьба навёрнута на штуцер (z −e..0), задняя стенка с отверстием — на трубке (z>0). neck — длина цилиндрической шейки сзади. info: z1 — задний торец"""
    P=P or _P(M); S=S or near(SNUT,M); D=D or _D(M); dm,dk,dt,zc=_jd(M,P,D); e=e or .5*M+1.5; rh=dt/2+.25; z1=zc+max(0,dm/2-rh)+max(3,.22*M); m=_Mk(); m.hexa(S,e+z1,-e,both=True)
    if neck: rn=min(S*.47,rh+max(2,.16*M)); m.rev([(0,z1-.1),(rn,z1-.1),(rn,z1+neck-.7),(rn-.7,z1+neck),(0,z1+neck)])
    m.tap(M,P,e+1.2,-e-.2); m.bore([(0,-e-1),(dm/2,-e-1),(dm/2,zc),(rh,zc+max(.01,dm/2-rh)),(rh,z1+neck+1),(0,z1+neck+1)],16,low=0,prox=None); m.pc.append(rev([(0,-e-1),((M-.6*P)/2,-e-1),((M-.6*P)/2,zc),(rh,zc+max(.01,(M-.6*P)/2-rh)),(rh,z1+neck+1),(0,z1+neck+1)],16))
    m.cut(rev([(0,-e-.01),(M/2+.5,-e-.01),(M/2-.65*P,-e+.9*P),(0,-e+.9*P)],16),prox=None)
    return m.done(mat,kind='nut',h=z1+neck,z1=z1+neck,e=e,d=M,P=P,S=S,D=D)
def nipple(D=10,M=None,P=None,L=None,mat='zinc'):
    """ниппель припаянный: конус в штуцер, буртик под накидную гайку, хвостовик на трубке до z=L (выступает из гайки). Рамка стыка; отверстие Ø D"""
    M=M or _M(D); P=P or _P(M); dm,dk,dt,zc=_jd(M,P,D); rf,rb=_cone(M,P); rf-=.12; zf=max(0,min((rf-D/2-.35)/math.tan(math.radians(37)),2.2)); L=L or zc+max(3,.22*M)+max(6,.45*M)
    if dt<=D: dt=D+1.2
    b=_ci(D/2,16); p=[(b,-zf),(rf-zf*math.tan(math.radians(37)),-zf),(rf,0),(dk/2-.4,0),(dk/2,.4),(dk/2,zc),(dt/2,zc+(dk-dt)/2),(dt/2,L-.6),(max(b+.2,dt/2-.5),L),(b,L)] if zf>.05 else [(b,0),(dk/2-.4,0),(dk/2,.4),(dk/2,zc),(dt/2,zc+(dk-dt)/2),(dt/2,L-.6),(max(b+.2,dt/2-.5),L),(b,L)]
    return FPart(rev(p,16),mat,low=[(rev(p,8),mat)],kind='nipple',h=L,zf=zf,D=D,d=M)
def tube_nut(M=14,P=None,S=None,D=None,L=None,k=None,gap=1.5,mat='zinc'):
    """упорная (штуцерная) гайка с НАРУЖНОЙ резьбой, вворачивается в корпус: резьба z −L..0, шестигранник от gap до gap+k, отверстие под трубку Ø D. Рамка стыка"""
    P=P or _P(M); S=S or near(SNUT,M); D=D or _D(M); L=L or _Ln(M); k=k or max(5,.5*M); m=_Mk(); r=M/2-.8*P; m.thr(M,P,L-1,-L+1); m.rev([(0,-L),(r-.6,-L),(r,-L+.5),(r,-L+1.1),(0,-L+1.1)],16); m.rev([(0,-.6),(r,-.6),(r,gap+.1),(0,gap+.1)],16); m.hexa(S,k,gap,both=True)
    m.bore([(0,-L-1),(D/2+1.2,-L-1),(D/2+1.2,-L),(D/2+.2,-L+1.4),(D/2+.2,gap+k-.8),(D/2+1,gap+k),(D/2+1,gap+k+1),(0,gap+k+1)],16,low=0); return m.done(mat,kind='nut',h=gap+k,z1=gap+k,L=L,d=M,P=P,S=S,D=D)
def ferrule(D=10,L=None,z=0,kind='olive',mat='brass'):
    """муфта конусная ('olive', двусторонний конус) или врезное кольцо ('cut') на трубку Ø D: занимает z−L..z (задним торцом к гайке). Для tube_nut z=−nut.info['L']"""
    L=L or .5*D+2.5; R=min(D/2+.13*D+.5,(_M(D)-1.0825*_P(_M(D)))/2-.25); b=_ci(D/2,16)
    if kind=='cut': p=[(b,-L),(D/2+.4,-L),(R-.7,-L*.42),(R-.4,-L*.36),(R,-L*.33),(R,-L*.2),(D/2+.8,0),(b,0)]
    else: p=[(b,-L),(D/2+.5,-L),(R,-L*.6),(R,-L*.38),(D/2+.8,0),(b,0)]
    return FPart(rev([(a,b+z) for a,b in p],16),mat,low=[(rev([(a,b+z) for a,b in p],8),mat)],kind='ferrule',h=L,D=D)
def flare(D=6,d=None,z=0,mat='steel'):
    """развальцованный конец трубки (конус с опорным валиком) перед упорной гайкой: занимает z−h..z"""
    d=d or D-2*max(.7,.08*D); R=min(D*.67+.3,(_M(D)-1.0825*_P(_M(D)))/2-.2); h=.42*D+1; p=[(d/2,z-h),(d/2+.8,z-h-.0),(R,z-h*.45),(R,z-h*.28),(D/2+.25,z),(d/2,z)]; return FPart(rev(p,16),mat,low=[(rev(p,8),mat)],kind='flare',h=h,D=D)
def joint(kind='nut',D=10,M=None,P=None,S=None,mat='zinc'):
    """детали стыка трубки по отдельности, все в рамке стыка (ставить at=info['ends'] трубки или порт штуцера): 'nut' → {'nut','nipple'}; 'male' → {'nut','ferrule'}; 'flare' → {'nut','flare'}. 'zt' — где кончается сама трубка"""
    M=M or _M(D); P=P or _P(M)
    if kind=='nut': n=nipple(D,M,P,mat=mat); return dict(nut=union_nut(M,P,S,D,mat=mat),nipple=n,zt=-n.info['zf'],z1=n.info['h'])
    n=tube_nut(M,P,S,D,mat=mat); L=n.info['L']
    if kind=='male': f=ferrule(D,z=-L); return dict(nut=n,ferrule=f,zt=-L-f.info['h'],z1=n.info['z1'])
    if kind=='flare': f=flare(D,z=-L,mat=mat); return dict(nut=n,flare=f,zt=-L-f.info['h']+.2,z1=n.info['z1'])
    raise ValueError(f"joint: вид '{kind}'? есть nut, male, flare")
# ───────────── металлические трубки ─────────────
def tube_line(path,D=10,d=None,r=None,ends='nut',up=None,mat='zinc_white',hw='zinc',n=None,**kw):
    """металлическая трубка Ø D (канал d) по трассе path (route(…) или ломаная — углы гнутся радиусом r, по умолчанию 2,5·D). ends — концы: 'nut' накидная гайка+ниппель, 'male' упорная гайка+муфта, 'flare' упорная гайка+развальцовка,
    'banjo' ушко на болт (ось болта проходит через точку конца, направление axis), 'flange' фланец на 2 болта, 'bead' зиг под шланг, None — срез; пара — разные, ('nut',{'M':14,'S':17}) — с размерами; общие размеры M,P,S,axis можно дать прямо. mat — трубка, hw — арматура.
    info: ends — рамки стыков, path, L; eyes — рамки ушек (z=0 нижняя плоскость ушка, +Z вдоль болта)"""
    P=_path(path,r,2.5*D); d=d if d is not None else D-2*max(.8,.08*D); n=n or _nc(D); T=end_frames(P,up); zt=[0,0]; eyes=[]; E=_ends(ends); X=[]
    for i,(k,q) in enumerate(E):
        q={**{a:b for a,b in kw.items() if b is not None},**q}; ax=q.pop('axis',None)
        if k in('nut','male','flare'):
            J=joint(k,D,**{a:q[a] for a in('M','P','S') if a in q},mat=hw); zt[i]=J['zt']
            for a,p in J.items():
                if isinstance(p,Part): h=J['nut'].info; h=1.2*(J['z1']+h.get('e',h.get('L',0))); nm,e={'nut':('Гайка накидная' if k=='nut' else 'Гайка упорная',h),'nipple':('Ниппель',2*h+4),'ferrule':('Муфта конусная',h+8),'flare':('Трубка',0)}[a]; p=p.tf(T[i]); X.append((p.bodies[0],p.low[0],p.solid(),nm,-T[i][:3,2]*e))
            if _off(P if i==0 else P[::-1],J['z1'])>.6: _warn(f'tube_line: прямой участок у конца {i} короче гайки ({J["z1"]:.0f} мм) — увеличьте lead')
        elif k=='banjo':
            M=q.get('M',near(MTUB,D)-2); b=banjo(M,D,h=q.get('h'),kind='tube',mat=hw); a=unit(ax if ax is not None else ((0,0,1) if abs(T[i][2,2])<.9 else (1,0,0))); W=frame(T[i][:3,3],a,T[i][:3,2]); W=W@Tr(0,0,-b.info['h']/2); p=b.tf(W); X.append((p.bodies[0],p.low[0],p.solid(),'Ушко',-T[i][:3,2]*20)); zt[i]=b.info['X']-min(6,D*.6); eyes.append(W)
        elif k=='flange':
            p=pipe_flange(D,q.get('B'),q.get('t'),q.get('bolt',8),mat=hw,a=q.get('a',0)).tf(T[i]); X.append((p.bodies[0],p.low[0],p.solid(),'Фланец',-T[i][:3,2]*25)); zt[i]=0
        elif k=='bead': pass
        elif k!='plain': raise ValueError(f"tube_line: вид конца '{k}'? есть nut, male, flare, banjo, flange, bead, None")
    Q=_trim(P,zt[0],zt[1]); ro=np.full(len(Q),D/2)
    for i,(k,q) in enumerate(E):     # зиги под шланг: вставить станции с утолщением
        if k=='bead':
            if i: Q=Q[::-1];ro=ro[::-1]
            u=unit(Q[1]-Q[0]); l=np.linalg.norm(Q[1]-Q[0]); h=max(.6,.05*D); zb=min(max(4,.18*D),l*.4); w=max(1.2,.08*D); st=[(0,-.4),(.5,0),(zb-w,0),(zb-w*.35,h),(zb+w*.35,h),(zb+w,0)]; st=[x for x in st if x[0]<l*.95]; Q=np.vstack([[Q[0]+u*a for a,_ in st],Q[1:]]); ro=np.r_[[D/2+b for _,b in st],ro[1:]]
            if i: Q=Q[::-1];ro=ro[::-1]
    t=_tubemesh(Q,ro,d/2 if d>0 else None,n); l=_tubemesh(_thin(Q,max(1.5,.25*D)),D/2,None,6); m=_rmin(P)
    if m<1.05*D: _warn(f'tube_line Ø{D:g}: слишком крутой гиб, радиус {m:.0f} мм')
    N=SM(mat,'Трубка'); bod=[(t,N)]; low=[(l,mat)]
    if X: bod+=[(x[0][0],SM(hw,x[3],x[4],N.gid if x[3]=='Трубка' else None)) for x in X]; low.append((union([x[1][0] for x in X]),hw))
    pr=union([_tubemesh(Q,D/2-.02,None,max(8,n))]+[x[2] for x in X]) if X else None
    inf=dict(kind='tube',ends=T,path=_route(P),L=path_len(P),D=D,d=d)
    if eyes: inf['eyes']=eyes
    return FPart(_fin(bod),mat,low=low,proxy=pr,**inf)
def pipe_flange(D=16,B=None,t=None,bolt=8,mat='steel',a=0):
    """овальный фланец трубки на 2 болта: z=0 — привалочная плоскость, трубка уходит в +Z; B — межосевое отверстий; at — рамки болтов (+Z к головке)"""
    B=B or D+2.4*bolt+4; t=t or max(6,.35*D); w=D+max(8,.5*D); e=ext(CrossSection.batch_hull([circ2(w),circ2(2.1*bolt,(B/2,0)),circ2(2.1*bolt,(-B/2,0))]),t); m=_Mk(); m.put(e,e); m.rev([(0,t-.1),(D/2+2.2,t-.1),(D/2+.2,t+2),(0,t+2)],16); m.cut(cyl(D,t+9,-1,n=16)); at=[Tr(s*B/2,0,t) for s in(1,-1)]
    m.cut(union([cyl(bolt+.8,t+2,-1,n=12).translate((s*B/2,0,0)) for s in(1,-1)])); return m.done(mat,kind='flange',h=t,at=at,B=B).tf(Rz(a))
# ───────────── штуцеры ─────────────
def _into(m,M,P,L,taper=False,top=0.0):
    """ввёртный конец: резьба −L..0 с проточкой под буртом (коническая — без проточки)"""
    if taper:      # конусность 1:16
        k=lambda b: b.warp_batch(lambda V: np.column_stack([V[:,:2]*(1-(top-V[:,2:3])/(16*M)),V[:,2]]))
        m.px=True; m.put(k(_thr(M,P,L+top,-L,P*.6,0)),cyl(M-.5*P-L/16,L+top,-L,M-.5*P,n=8),cyl(M-.7*P-L/16,L+top,-L,M-.7*P,n=16))
    else: g=min(1.5*P,L*.3); m.thr(M,P,L-g+.05,-L,None,0); m.put(cyl(M-1.45*P,g+.3,-g,n=16))
def _barb(dh,L=None):
    """ёлочка под шланг с внутр. Ø dh: контур [(r,z)] от 0 вверх, длина L"""
    L=L or 1.5*dh+8; r0=dh/2-.25; r1=dh/2+.05*dh+.35; n=3; p=(L-3)/n; q=[(0,0),(r0,0)]
    for i in range(n): z=2+i*p; q+=[(r0,z),(r1,z+.35),(r0,z+p*.92)]
    return q[:-1]+[(r0-.3,L-.6),(r0-.9,L),(0,L)],L
def _mbarb(m,dh,L=None,z=0):
    """ёлочка в сборщик m от высоты z; прокси — гладкий цилиндр (шланг натянут на неё без «пересечения»). → длина"""
    p,L=_barb(dh,L); m.px=True; m.put(rev([(a,b+z-.05) for a,b in p],16),cyl(dh+.4,L,z-.05,n=8),cyl(dh-.3,L,z-.05,n=16)); return L
def fitting(M1=16,M2=None,P1=None,P2=None,S=None,L1=None,L2=None,k=None,bore=None,barb=None,taper=False,mat='zinc'):
    """штуцер ввёртной прямой: резьба M1 вниз (z −L1..0), шестигранник S (0..k), вверх резьба M2 с конусом под ниппель — или barb=Ø ёлочка под шланг. taper — коническая резьба (К/КГ). ports=[верхний стык]"""
    M2=M2 or M1; P1=P1 or _P(M1); P2=P2 or _P(M2); S=S or near(SHEX,max(M1,barb or M2)); L1=L1 or round(.6*M1+3); k=k or round(.28*S+2); rb=bore/2 if bore else min(.27*M1,(barb/2-1.6) if barb else .25*M2); m=_Mk(); z0=2.0 if taper else 0.0; _into(m,M1,P1,L1,taper,z0+.1); m.hexa(S,k,z0,both=True); z=z0+k
    if barb: top=z+_mbarb(m,barb,L2,z); zp=z
    else: L2=L2 or round(.55*M2+4); g=1.2*P2; m.put(cyl(M2-1.45*P2,g+.2,z-.1,n=16)); m.nose(M2,P2,L2-g,z+g,rb); top=zp=z+L2
    m.cut(cyl(2*rb,top+L1+2,-L1-1,n=12)); return m.done(mat,kind='fitting',h=top,L=L1,d=M1,P=P1,S=S,ports=[Tr(0,0,zp)])
def adapter(M1=22,M2=16,P1=None,P2=None,S=None,L1=None,k=None,taper=False,mat='zinc'):
    """переходник/футорка: наружная резьба M1 вниз, сверху внутренняя M2 (под упорную гайку, датчик, кран). z=0 — опорная плоскость, верхний торец z=k. ports=[вход внутренней резьбы]"""
    P1=P1 or _P(M1); P2=P2 or _P(M2); S=S or near(SHEX,max(M1,M2+3)); L1=L1 or round(.6*M1+3); h2=max(round(.7*M2+3),_dep(M2,P2)); k=k or (round(.3*S+2) if M2<M1-5 else math.ceil(h2+3)); m=_Mk(); z0=2.0 if taper else 0.0; _into(m,M1,P1,L1,taper,z0+.1); m.hexa(S,k,z0,both=True); k+=z0; h2=min(h2,L1+k-3); m.socket(M2,P2,k,h2,.25*min(M1,M2)); m.cut(cyl(.5*min(M1,M2),L1+k,-L1-1,n=12)); return m.done(mat,kind='fitting',h=k,L=L1,d=M1,P=P1,S=S,ports=[Tr(0,0,k)])
def coupling(M1=16,M2=None,P1=None,P2=None,L=None,S=None,round_=False,mat='zinc'):
    """муфта соединительная: z=0..L, внутренние резьбы с обоих торцов (M1 снизу, M2 сверху), шестигранная или круглая с лысками (round_). ports=[верх, низ]"""
    M2=M2 or M1; P1=P1 or _P(M1); P2=P2 or _P(M2); S=S or near(SHEX,max(M1,M2)+2); h1,h2=max(round(.7*M1+3),_dep(M1,P1)),max(round(.7*M2+3),_dep(M2,P2)); L=L or math.ceil(h1+h2+.22*(M1+M2)+3); h1=min(h1,L*.4);h2=min(h2,L*.4); m=_Mk()
    if round_: b=cyl(S*1.12,L,c=1.2)-union([box(S*2,S,L*.36,(0,s*S*.98,L*.32)) for s in(1,-1)]); m.put(b,cyl(S*1.12,L,n=10))
    else: m.hexa(S,L,0,both=True)
    m.socket(M2,P2,L,h2); m.T=Rx(180); m.socket(M1,P1,0,h1); m.T=None; m.cut(cyl(.5*min(M1,M2),L+2,-1,n=12)); return m.done(mat,kind='fitting',h=L,L=L,S=S,ports=[Tr(0,0,L),Rx(180)])
def _locknut(M,P,S=None,h=None): S=S or near(SNUT,M)+(3 if M>10 else 1); h=h or max(4,.32*M); return hexp(S,h,both=True)-_tap(M,P,h+2,-1)-rev([(0,-.01),(M/2+.3,-.01),(M/2-.6*P,.7*P),(0,.7*P)],16),h,S
def bulkhead(M1=16,M2=None,P1=None,P2=None,S=None,L1=None,L2=None,k=None,t=3,nut=False,mat='zinc'):
    """проходник через панель: шестигранник сверху панели (z=0 — её поверхность, панель толщиной t вниз), длинная резьба M1 вниз на L1, короткая M2 вверх. nut=True — с контргайкой. ports=[верх, низ]; info['nut'] — рамка гайки под панелью"""
    M2=M2 or M1; P1=P1 or _P(M1); P2=P2 or _P(M2); S=S or near(SHEX,max(M1,M2)); k=k or round(.28*S+1); L1=L1 or round(M1+t+10); L2=L2 or round(.55*M2+4); rb=.25*min(M1,M2); m=_Mk(); m.hexa(S,k,0,both=True); g=1.2*P2; m.put(cyl(M2-1.45*P2,g+.2,k-.1,n=16)); m.nose(M2,P2,L2-g,k+g,rb)
    m.T=Rx(180); g=1.2*P1; m.put(cyl(M1-1.45*P1,g+.2,-.1,n=16)); m.nose(M1,P1,L1-g,g,rb); m.T=None; m.cut(cyl(2*rb,k+L1+L2+2,-L1-1,n=12)); N=Tr(0,0,-t)@Rx(180)
    if nut: b,h,s=_locknut(M1,P1); m.T=N; m.also(b,mat,ext(ngon2(6,s),h),'Контргайка',(0,0,L1+12)); m.T=None
    return m.done(mat,name='Штуцер' if nut else None,kind='fitting',h=k+L2,L=L1,d=M1,P=P1,S=S,ports=[Tr(0,0,k+L2),Tr(0,0,-L1)@Rx(180)],nut=N)
def multi(legs,S=None,mat='zinc'):
    """корпус-«кубик» с отростками. legs — список dict(dir=(1,0,0), M=16, P=…, kind='nose', X=…, L=…): kind 'nose' резьба с конусом под накидную гайку, 'into' ввёртной конец, 'female' внутренняя резьба, 'barb' ёлочка (M — Ø шланга), 'blank' глухой.
    Начало — пересечение осей; X — от него до торца кубика, L — длина резьбы. ports — рамки стыков по порядку отростков (кроме into и blank)"""
    G=[dict(M=16,kind='nose',dir=(1,0,0)) | g for g in legs]; S=S or near(SNUT,max(g['M'] for g in G))+(4 if any(g['kind']=='female' for g in G) else 0); m=_Mk(); ports=[]; D=[unit(g['dir']) for g in G]; rb=min(.25*g['M'] for g in G)
    if len(G)==2 and abs(np.dot(D[0],D[1]))<.999: m.T=frame((0,0,0),np.cross(D[0],D[1])); m.put(cyl(S,S,-S/2))
    for g,d in zip(G,D):
        M=g['M'];P=g.get('P') or _P(M);k=g['kind']; X=g.get('X') or (S/2+3 if k!='female' else max(S/2+3,_dep(M,P)+M/2+1)); L=g.get('L') or round((.6*M+3) if k=='into' else (.55*M+4)); m.T=frame((0,0,0),d,(0,1,0)); m.put(hexp(S,X,0,True,False,4).rotate((0,0,45)),box(S,S,X)); gr=1.2*P
        if k=='nose': m.put(cyl(M-1.45*P,gr+.2,X-.1,n=16)); m.nose(M,P,L-gr,X+gr,rb); m.cut(cyl(2*rb,X+L+1,0,n=12)); ports.append(m.T@Tr(0,0,X+L))
        elif k=='into': T=m.T; m.T=T@Tr(0,0,X)@Rx(180); _into(m,M,P,L); m.cut(cyl(2*rb,X+L+1,-L-1,n=12)); m.T=T
        elif k=='female': m.socket(M,P,X,min(_dep(M,P),X-2),rb); m.cut(cyl(2*rb,X,0,n=12)); ports.append(m.T@Tr(0,0,X))
        elif k=='barb': l=_mbarb(m,M,g.get('L'),X); m.cut(cyl(max(2,M-3.5),X+l+1,0,n=12)); ports.append(m.T@Tr(0,0,X))
    m.T=None; m.cut(ball(2*rb,n=12)); return m.done(mat,kind='fitting',S=S,h=S/2,ports=ports)
def _base(p,H):
    q=p.tf(Tr(0,0,H)); q.info['h']=float(q.bbox()[1][2]); return q
def elbow(M1=16,M2=None,a=90,kind='block',into=True,P1=None,P2=None,S=None,L1=None,L2=None,H=None,X=None,female=False,mat='zinc'):
    """угольник: ввёртной конец M1 вниз (z=0 — опорная плоскость), отвод M2 вдоль +X (a=90°; a — угол отвода от +Z). kind='block' — кованый кубик, 'bent' — гнутый штуцер с резьбой на обоих концах (под контргайку). into=False — оба конца под накидные гайки, начало в пересечении осей.
    H — высота оси отвода, X — вылет до торца кубика. ports=[отвод] или [низ, отвод]; bent: info['nut'] — рамка контргайки"""
    M2=M2 or M1; P1=P1 or _P(M1); P2=P2 or _P(M2); A=math.radians(a); e=(math.sin(A),0,math.cos(A))
    if kind=='bent':
        L1=L1 or round(.6*M1+4); L2=L2 or round(M2+2); z0=.75*M1+3; R=1.15*max(M1,M2); t=R*math.tan(A/2); H=max(H or 0,z0+t+1); C=np.array([0,0,H]); X=max(X or 0,t+1); d=min(M1,M2)-.3; ee=np.array(e); rb=.25*min(M1,M2); m=_Mk(); Q=fillet([(0,0,z0-.2),C,C+ee*(X+.2)],R); m.put(_tubemesh(Q,d/2,None,16),_tubemesh(Q,d/2,None,8)); m.thr(M1,P1,L1+z0,-L1); m.T=frame(C+ee*X,e,(0,1,0)); m.nose(M2,P2,L2,0,rb); pr=m.T@Tr(0,0,L2); m.T=None
        m.cut(_tubemesh(fillet([(0,0,-L1-1),C,C+ee*(X+L2+1)],R),rb,None,12)); return m.done(mat,kind='fitting',h=H+M2/2,L=L1,d=M1,P=P1,ports=[pr],nut=Tr(0,0,0))
    lo=dict(dir=(0,0,-1),M=M1,P=P1,kind='into' if into else ('female' if female else 'nose'),L=L1,X=H); hi=dict(dir=e,M=M2,P=P2,kind='female' if female else 'nose',L=L2,X=X); S=S or near(SNUT,max(M1,M2))+(4 if female else 0); lo['X']=lo['X'] or S/2+3; p=multi([lo,hi],S,mat)
    if not into: return p
    p=_base(p,lo['X']); p.info.update(d=M1,P=P1,L=L1 or round(.6*M1+3)); return p
def tee(M=16,M3=None,into=None,P=None,P3=None,S=None,X=None,L=None,H=None,kind='nose',mat='zinc'):
    """тройник: проход вдоль ±X (резьба M), отвод M3 вдоль +Z, начало — пересечение осей, ports=[+X,−X,+Z]. into=M1 — третий конец ввёртной вниз: z=0 — опорная плоскость, ось прохода на высоте H, ports=[+X,−X]. kind='female' — внутренние резьбы, 'barb' — ёлочки под шланг Ø M"""
    g=[dict(dir=(s,0,0),M=M,P=P,kind=kind,X=X,L=L) for s in(1,-1)]
    if into: S=S or near(SNUT,max(M,into))+(4 if kind=='female' else 0); H=H or S/2+3; p=_base(multi(g+[dict(dir=(0,0,-1),M=into,P=P3,kind='into',X=H)],S,mat),H); p.info.update(d=into,L=round(.6*into+3)); return p
    return multi(g+[dict(dir=(0,0,1),M=M3 or M,P=P3,kind=kind,X=H,L=L)],S,mat)
def cross(M=16,P=None,S=None,X=None,L=None,kind='nose',mat='zinc'):
    """крестовина: четыре конца M вдоль ±X и ±Z, начало — центр. ports=[+X,−X,+Z,−Z]"""
    return multi([dict(dir=d,M=M,P=P,kind=kind,X=X,L=L) for d in((1,0,0),(-1,0,0),(0,0,1),(0,0,-1))],S,mat)
def plug(M=16,P=None,L=None,kind='hex',S=None,k=None,taper=False,magnet=False,mat='zinc'):
    """пробка резьбовая: резьба вниз (−L..0), головка вверх. kind: 'hex' шестигранник с буртом, 'hexin' с внутренним шестигранником, 'square' квадрат, 'cap' — глухая накидная гайка-заглушка (в рамке стыка). taper — коническая резьба; magnet — магнит на конце"""
    P=P or _P(M); L=L or round(.6*M+3); m=_Mk()
    if kind=='cap':
        n=union_nut(M,P,S,D=.4*M); e,z1,S=n.info['e'],n.info['z1'],n.info['S']; m.hexa(S,e+z1-2,-e,both=False); m.rev([(0,z1-2.1),(S*.46,z1-2.1),(S*.44,z1-.8),(S*.3,z1+.6),(0,z1+1)]); m.tap(M,P,e+.6,-e-.2); m.cut(rev([(0,-e-.01),(M/2+.5,-e-.01),(M/2-.65*P,-e+.9*P),(0,-e+.9*P)],16)); return m.done(mat,kind='nut',h=z1+1,e=e,d=M,P=P,S=S)
    z0=2.0 if taper else 0.0; _into(m,M,P,L,taper,z0+.1)
    if kind=='hexin':
        S=S or max(3,round(.42*M)); 
        if taper: k=z0
        else: k=k or .3*M+1; m.rev([(0,0),(.72*M,0),(.75*M,.4),(.75*M,k-.8),(.75*M-.8,k),(0,k)])
        m.cut(ext(ngon2(6,S),M,k-.5*M)); 
    elif kind=='square': S=S or round(.55*M); k=k or .55*M; m.put(cyl(M*.92 if taper else M*1.35,1.6,max(0,z0-.1),c2=.4)); m.hexa(S,k,z0+1.4,k=4); k+=z0+1.4
    else: S=S or near(SHEX,M); k=k or round(.35*M+1); f=.1*M+.8 if not taper else 0; m.hexa(S,k,z0+f); k+=z0+f; (m.rev([(0,0),(S*.6-.4,0),(S*.6,.4),(S*.6,f-.2),(S*.6-.6,f+.3),(0,f+.3)]) if f else None)
    if magnet: m.also(cyl(.5*M,2,-L-2,c=.4,c2=0,n=16),'steel_dark',cyl(.5*M,2.2,-L-2,n=8),'Магнит',(0,0,-12))
    return m.done(mat,name='Пробка' if magnet else None,kind='plug',h=k,L=L,d=M,P=P,S=S)
# ───────────── поворотный угольник (банджо) ─────────────
def banjo(M=14,D=10,h=None,kind='tube',M2=None,P2=None,X=None,R=None,mat='zinc'):
    """ушко поворотного угольника под болт-штуцер М: ось болта Z, z=0..h, отвод вдоль +X на высоте h/2. kind: 'tube' втулка под пайку трубки Ø D, 'thread' резьба M2 под накидную гайку, 'barb' ёлочка под шланг с внутр. Ø D. X — вылет до торца отвода. ports=[стык отвода]"""
    h=h or round(.8*M+3); R=R or .5*M+max(3.5,.3*M); m=_Mk(); c=min(1.0,.06*h); m.rev([(0,0),(R-c,0),(R,c),(R,h-c),(R-c,h),(0,h)]); rn=min(h*.44,D/2+2.2) if kind!='thread' else h*.42; m.T=frame((0,0,h/2),(1,0,0),(0,0,1)); w=min(h*.47,R*.8)
    if kind=='thread': M2=M2 or _M(D);P2=P2 or _P(M2); x0=R+3; g=1.2*P2; L=round(.55*M2+4); rs=M2/2+.6; m.rev([(0,R*.4),(w,R*.4),(max(rn,rs*.9),R+1),(rs,R+1.5),(rs,x0),(0,x0)],16); m.put(cyl(M2-1.45*P2,g+.2,x0-.1,n=16)); m.nose(M2,P2,L-g,x0+g); X=xp=x0+L; rc=_cone(M2,P2)[1]
    elif kind=='barb': x0=R+1.5; m.rev([(0,R*.4),(w,R*.4),(D/2+1.2,R+.5),(D/2+1.2,x0),(0,x0)],16); L=_mbarb(m,D,None,x0); X=x0+L; xp=x0; rc=max(1,D/2-1.6)
    else: X=xp=X or R+.7*D+5; m.rev([(0,R*.4),(w,R*.4),(rn+.6,R+1.2),(rn,R+2.5),(rn,X-.6),(rn-.6,X),(0,X)],16); rc=max(1,D/2-1.2); s=min(6,.6*D); m.cut(cyl(D,s+1,X-s,n=_nc(D)))
    m.cut(cyl(2*rc,X+1,0,n=12)); m.T=None; m.cut(rev([(0,-1),(M/2+.8,-1),(M/2+.8,0),(M/2+.2,.6),(M/2+.2,h*.24),(M/2+.14*M,h*.3),(M/2+.14*M,h*.7),(M/2+.2,h*.76),(M/2+.2,h-.6),(M/2+.8,h),(M/2+.8,h+1),(0,h+1)],20),low=cyl(M,h+2,-1,n=8)); return m.done(mat,kind='banjo',h=h,X=X,R=R,d=M,ports=[frame((xp,0,h/2),(1,0,0),(0,0,1))])
def banjo_bolt(M=14,P=None,L=None,S=None,k=None,h=None,t=1.5,mat='zinc'):
    """болт-штуцер (полый) для ушка высотой h и двух шайб t: опорная плоскость головки z=0, стержень вниз на L, осевой канал с торца и поперечное сверление напротив середины ушка"""
    P=P or _P(M); h=h or round(.8*M+3); H=h+2*t; L=L or round(H+.75*M+2); S=S or near(SHEX,M); k=k or round(.45*M+1); m=_Mk(); m.hexa(S,k); m.put(cyl(S*.94,.4,0)); zc=-(t+h/2); r=M/2-.1; g=M/2-max(1,.09*M); w=h*.3; b=L-H+1
    m.put(rev([(0,-H+.9),(r,-H+.9),(r,zc-w),(g,zc-w+(r-g)),(g,zc+w-(r-g)),(r,zc+w),(r,.01),(0,.01)],20),cyl(M-.2,H,-H,n=8)); m.thr(M,P,b,-L,None,0); q=cyl(.36*M,M+2,-M/2-1,n=10); m.cut(cyl(.5*M,L+zc+.3*M+1,-L-1,n=12)); m.cut(tf(q,Tr(0,0,zc)@Ry(90))); m.cut(tf(q,Tr(0,0,zc)@Rx(90))); return m.done(mat,kind='bolt',h=k,L=L,d=M,P=P,S=S)
def banjo_set(M=14,D=10,P=None,h=None,t=1.5,L=None,a=0,gasket='copper',mat='zinc',**kw):
    """весь поворотный угольник: словарь {'eye','bolt','washer'} → (деталь, [рамки]); z=0 — поверхность корпуса, болт сверху, отвод под углом a° от +X. 'port' — рамка стыка отвода, 'part' — всё вместе одной деталью. kw → banjo (kind, M2, X…)"""
    e=banjo(M,D,h,mat=mat,**kw); h=e.info['h']; b=banjo_bolt(M,P,L,h=h,t=t,mat=mat); w=seal_washer(M+.3,M+max(5,.45*M),t,mat=gasket); Te=Tr(0,0,t)@Rz(a); R=dict(eye=(e,[Te]),bolt=(b,[Tr(0,0,2*t+h)]),washer=(w,[Tr(0,0,0),Tr(0,0,t+h)]),port=Te@e.info['ports'][0])
    p=None; l=b.info['L']
    for q,x,n,z in((e,Te,'Ушко',15),(b,R['bolt'][1][0],'Болт-штуцер',30+l),(w,R['washer'][1][0],'Шайба уплотнительная',0),(w,R['washer'][1][1],'Шайба уплотнительная',25)): q=_fp(q.tf(x)); q.bodies=_in(q,n,(0,0,z)); p=q if p is None else p+q
    p.info=dict(kind='banjo',h=2*t+h+b.info['h'],L=b.info['L']-2*t-h,d=M,ports=[R['port']]); R['part']=p; return R
# ───────────── шланги ─────────────
def _stn(P,extra=()):
    """трасса с дополнительными станциями на расстояниях extra (мм от начала): (точки, s)"""
    P=np.asarray(P,float); c=np.r_[0,np.cumsum(np.linalg.norm(np.diff(P,axis=0),axis=1))]; e=np.asarray(sorted(x for x in extra if 0<=x<=c[-1]),float); s=np.r_[e,[x for x in c if not len(e) or np.abs(e-x).min()>.2]]; s=np.sort(s); return np.stack([np.interp(s,c,P[:,i]) for i in range(3)],1),s
def _even(P,k):
    """k равных участков по длине"""
    P=np.asarray(P,float); c=np.r_[0,np.cumsum(np.linalg.norm(np.diff(P,axis=0),axis=1))]; s=np.linspace(0,c[-1],k+1); return np.stack([np.interp(s,c,P[:,j]) for j in range(3)],1)
def _crimp(D,z,L,rs,ng=3):
    """контур обжимной муфты: шланг Ø D входит с дальнего торца; z — ближний торец, L — длина, rs — радиус стержня, ng — обжатых поясков"""
    R=D/2+max(1.2,.09*D); g=min(.06*D+.3,R-D/2-.3); w=.55*L/ng; p=[(0,z),(rs+.6,z),(R-1.2,z+.4),(R,z+1.6)]
    for i in range(ng): c=z+L*(.2+.6*(i+.5)/ng); p+=[(R,c-w*.5),(R-g,c-w*.3),(R-g,c+w*.3),(R,c+w*.5)]
    ri=min(_ci(D/2,16),D/2+.22); return p+[(R,z+L-1),(R-.7,z+L),(ri,z+L),(ri,z+2.2),(0,z+2.2)]
def _hose_end(k,q,D,d,hw,T):
    """наконечник шланга в рамке стыка → (части [(тело,материал)], low, прокси, z начала резины, полная длина наконечника, рамка ушка)"""
    M=q.get('M') or _M(d); P=q.get('P') or _P(M); L=q.get('Lc') or D+9; rb=max(1.5,d/2-1.2); W=None; m=_Mk(); e=L+10; nm='Наконечник'; eo=(0,0,-e)
    if k=='nut':
        n=union_nut(M,P,q.get('S'),D=min(d,M-1.0825*P-4.5),mat=hw); dm,dk,dt,zc=_jd(M,P,n.info['D']); m.sub('Гайка накидная',(0,0,-e)); m.put(n.bodies[0][0],n.low[0][0],n.solid()); m.sub(); nm='Ниппель'; eo=(0,0,-(e+n.info['e']+n.info['z1']+9)); m.px=True; rf,_=_cone(M,P); rf-=.12; rb=min(rb,rf-2); z=n.info['z1']+2.5; h=min(1.8,(rf-rb-.5)/.754)
        m.rev([(0,-h),(rf-h*.754,-h),(rf,0),(dk/2-.4,0),(dk/2,.4),(dk/2,zc),(dt/2,zc+(dk-dt)/2),(dt/2,z+.1),(0,z+.1)],16); z0=-h; rs=dt/2
    elif k=='male':
        nm='Штуцер'; S=q.get('S') or near(SHEX,M); Lt=q.get('L') or round(.6*M+3); kk=round(.28*S+2); g=1.2*P; m.hexa(S,kk,0,both=True); m.put(cyl(M-1.45*P,g+.2,-g,n=16)); m.T=Rx(180); m.nose(M,P,Lt-g,g,rb); m.T=None; rs=min(D/2-.5,S*.42); z=kk+2; m.put(cyl(2*rs,2.2,kk-.1,n=16)); z0=-Lt
    elif k=='banjo':
        nm='Ушко'; ax=q.get('axis'); a=unit(ax if ax is not None else ((0,0,1) if abs(T[2,2])<.9 else (1,0,0))); W=frame(T[:3,3],a,T[:3,2]); M=q.get('M') or max(10,_M(d)-2); b=banjo(M,min(d,D-4),h=q.get('h'),kind='tube',X=q.get('X') or .5*M+max(3.5,.3*M)+5); W=W@Tr(0,0,-b.info['h']/2); m.T=inv(T)@W; m.put(b.bodies[0][0],b.low[0][0],b.solid()); m.T=None; m.px=True; z=b.info['X']-1.5; rs=min(D/2-.5,D/2); z0=z; m.put(rev([(rb,z-3),(rs*.8,z-3),(rs*.8,z+.2),(rb,z+.2)],16)); rb=None
    elif k=='pipe': z=q.get('L') or 1.3*D+4; dp=q.get('d') or d+1.6; m.put(cyl(dp,z+.2,c=.5,c2=0,n=16)); z0=0; rs=dp/2; rb=dp/2-1
    else: raise ValueError(f"hose: вид конца '{k}'? есть nut, male, banjo, pipe, None")
    m.sub('Муфта обжимная',(0,0,-L-6),p=-1); m.rev(_crimp(D,z,L,rs),16,low=[(0,z),(D/2+max(1.2,.09*D),z),(D/2+max(1.2,.09*D),z+L),(0,z+L)]); m.sub()
    if rb: m.cut(cyl(2*rb,z+3-z0+1,z0-1,n=12))
    return m.pieces(hw,nm,eo),union(m.lb),diff(union(m.pb),m.pc),z+2.2,z+L,W
def hose(path,D=18,d=None,r=None,ends='nut',braid=None,up=None,mat='hose',hw='zinc',n=None,**kw):
    """резиновый шланг Ø D/d по трассе route/flex (или ломаной с радиусом r, по умолчанию 3·D). ends: 'nut' обжимной наконечник с накидной гайкой, 'male' с наружной резьбой и шестигранником (вворачивается, z<0), 'banjo' с ушком на болт (ось болта через точку конца, направление axis),
    'pipe' с трубкой-хвостовиком, None — ровный срез (под хомут); пара — разные; размеры — ('nut',{'M':16,'S':22}) или прямо M=,P=,S=,axis=. braid: 'textile' — рельефная нитяная оплётка, 'steel' — металлическая. info: ends, path, L, eyes (как у tube_line)"""
    P=_path(path,r,3*D); d=d if d is not None else round(.55*D,1); n=n or _nc(D); T=end_frames(P,up); z=[0,0]; X=[]; eyes=[]
    for i,(k,q) in enumerate(_ends(ends)):
        q={**{a:b for a,b in kw.items() if b is not None},**q}
        if k=='plain': continue
        b,l,p,z[i],zl,W=_hose_end(k,q,D,d,hw,T[i]); X.append([_tb(b,T[i]),tf(l,T[i]),tf(p,T[i])])
        if W is not None: eyes.append(W)
        if _off(P if i==0 else P[::-1],zl)>.05*D: _warn(f'hose Ø{D:g}: прямой участок у конца {i} короче наконечника ({zl:.0f} мм) — задайте route/flex(…, lead={math.ceil(zl/5)*5+5})')
    Q=_trim(P,*z); L=path_len(Q); mod=None; mt=mat
    if braid:
        n=max(n,16); st=max(.22*D,L*n*4/9000); k=max(4,int(L/st)); Q=_even(Q,k); mod=((np.arange(k+1)[:,None]+np.arange(n)[None])%2)*-max(.4,.035*D); mt='steel_bright' if braid=='steel' and mat=='hose' else mat
        q=_trim(_thin(Q,.05*D),-1,-1); ch=_tubemesh(q,_ci(d/2,10),None,10); t=_tubemesh(Q,D/2,None,n,mod=mod); rm=(D/2-max(.4,.035*D))*math.cos(pi/n)-.05*D-.25; N=SM(mat,'Рукав')
        if rm>_ci(d/2,10)+.6: w=_tubemesh(q,rm,None,10); B=[(_cl((t^w)-ch),N),(_cl(t-w),SM(mt,'Оплётка',_side(P)*2*D))]      # резиновая камера и оплётка — отдельные части
        else: B=[(t-ch,SM(mt,'Рукав'))]
    else: B=[(_tubemesh(Q,D/2,d/2 if d>0 else None,n),SM(mt,'Рукав'))]
    m=_rmin(P)
    if m<1.4*D and len(P)>2: _warn(f'hose Ø{D:g}: слишком крутой изгиб, радиус {m:.0f} мм (надо ≥ {2.5*D:.0f}) — для литых патрубков есть rad_hose')
    lo=[(_tubemesh(_thin(Q,max(2,.2*D)),D/2,None,6),mt)]
    if X: B+=[y for x in X for y in x[0]]; lo.append((union([x[1] for x in X]),hw))
    pr=union([_tubemesh(_thin(Q,.3),.985*D/2,d/2 if d>0 else None,12)]+[x[2] for x in X]); inf=dict(kind='hose',ends=T,path=_route(P),L=path_len(P),D=D,d=d)
    if eyes: inf['eyes']=eyes
    return FPart(_fin(B),mat,low=lo,proxy=pr,**inf)
def rad_hose(path,D1=44,D2=None,t=5,r=None,clamps=False,ca=0,cuff=None,up=None,mat='hose',n=None):
    """дюритовый (литой) патрубок: D1, D2 — ВНУТРЕННИЕ посадочные Ø на концах (= наружный Ø трубы), стенка t, гибы радиусом r (по умолчанию 1,1 наружного Ø). Рамки хомутов — info['clamps'] (clamp_worm(info['Dc1']) встаёт точно), clamps=True — сразу с червячными хомутами, ca — угол винта"""
    D2=D2 or D1; Do=max(D1,D2)+2*t; P=_path(path,r,1.1*Do); L=path_len(P); c=min(cuff or max(22,.5*min(D1,D2)),L*.35); e=min(1.2,t*.3); x=[0,e,L-e,L]+([] if D1==D2 else list(np.linspace(c,L-c,9))); Q,s=_stn(P,x); u=np.clip((s-c)/max(1e-6,L-2*c),0,1); u=u*u*(3-2*u); ri=(D1+(D2-D1)*u)/2; ro=ri+t; ro[[0,-1]]-=e; n=n or _nc(Do); m=_rmin(P)
    if m<.62*Do: _warn(f'rad_hose Ø{Do:g}: радиус гиба {m:.0f} мм слишком мал — стенка пересечётся, нужно ≥ {.65*Do:.0f}')
    b=_tubemesh(Q,ro,ri,n); w=min(11,c*.5); T=end_frames(P,up); C=[T[0]@Tr(0,0,w),T[1]@Tr(0,0,w)]; B=[(b,mat)]; q=_thin(Q,.05*Do); lo=[(_tubemesh(q,np.interp(np.r_[0,np.cumsum(np.linalg.norm(np.diff(q,axis=0),axis=1))],s,ri+t),None,8),mat)]; pr=_tubemesh(Q,ro*.985,ri,n)
    if clamps:
        B=[(b,SM(mat,'Патрубок'))]
        for F,D in zip(C,(D1,D2)): k=clamp_worm(D+2*t).tf(F@Rz(ca)); B+=_in(k,'Хомут',-F[:3,2]*(w+20)); lo+=k.low; pr=pr+k.solid()
    return FPart(B,mat,low=lo,proxy=pr,kind='hose',ends=T,path=_route(P),L=L,D=Do,d=D1,clamps=C,Dc1=D1+2*t,Dc2=D2+2*t)
def bellows_hose(path,D=40,d=None,pitch=None,cuff=20,r=None,up=None,mat='hose',n=None,tmax=9000):
    """гофрированный рукав: D — по гребням, d — канал (по умолчанию 0,78·D), pitch — шаг гофра (0,16·D+1), cuff — гладкие манжеты у концов (число или пара). tmax — предел треугольников: при длинном рукаве шаг увеличится. info: ends, path, L"""
    P=_path(path,r,1.5*D); L=path_len(P); d=d or .78*D; n=n or max(14,_nc(D)-(4 if D>30 else 0)); pitch=pitch or .16*D+1; c0,c1=(cuff,cuff) if np.ndim(cuff)==0 else cuff; c0=min(c0,L*.4);c1=min(c1,L*.4); m=max(2,int(round((L-c0-c1)/pitch))); R=D/2; v=max(d/2+max(.8,.02*D),R-max(1.2,.075*D)); four=m*4*n*2<=tmax; m=min(m,tmax//(4*n)) if not four else m; p=(L-c0-c1)/m
    F=((.0,v),(.22,R),(.5,R),(.72,v)) if four else ((0,v),(.5,R)); st=[(0,v+.4)]+([(c0-1,v+.4)] if c0>3 else [])+[(c0+(i+a)*p,b) for i in range(m) for a,b in F]+[(L-c1,v)]+([(L-c1+1,v+.4)] if c1>3 else [])+[(L,v+.4)]; s,ro=np.array(st).T; Q,s2=_stn(P,s); b=_tubemesh(Q,np.interp(s2,s,ro),None,n)-_tubemesh(_trim(P,-1,-1),_ci(d/2,n),None,n)
    return FPart(b,mat,low=[(_tubemesh(_thin(P,.06*D),(R+v)/2,None,8),mat)],proxy=_tubemesh(P,np.where(np.arange(len(P))%(len(P)-1)==0,v,(R+v)/2),d/2,12),kind='hose',ends=end_frames(P,up),path=_route(P),L=L,D=D,d=d)
def spiral_guard(path,D=18,pitch=None,w=None,t=None,kind='strip',s0=0,s1=0,r=None,mat=None,tmax=6000):
    """спиральная защита поверх трубки/шланга Ø D: 'strip' — навитая лента шириной w, толщиной t; 'wire' — проволочная спираль Ø t. path — трасса или сама деталь-трубка (берётся её info['path']); s0, s1 — отступы от концов, мм"""
    P=np.asarray(path.info['path'],float) if isinstance(path,Part) else _path(path,r,3*D); P=_trim(P,s0,s1) if s0 or s1 else P; L=path_len(P); wire=kind=='wire'; t=t or (max(1.2,.12*D) if wire else max(1.0,.07*D)); pitch=pitch or (1.6*t+.12*D if wire else .7*D); w=w or .82*pitch; k=6 if wire else 4; e=t if wire else w; N=max(1.0,(L-e)/pitch); m=max(9,min(16,int(tmax/(N*k*2)))); 
    if N*m*k*2>tmax*1.2: N=tmax/(m*k*2); pitch=(L-e)/N
    K=int(N*m)+1; s=np.linspace(e/2,L-e/2,K); c=np.r_[0,np.cumsum(np.linalg.norm(np.diff(P,axis=0),axis=1))]; Q=np.stack([np.interp(s,c,P[:,i]) for i in range(3)],1); T,U,V=path_frames(Q); a=2*pi*(s-e/2)/pitch; E=np.cos(a)[:,None]*U+np.sin(a)[:,None]*V; q=[(D/2+.05+t/2+t/2*math.cos(x),t/2*math.sin(x)) for x in np.linspace(0,2*pi,6,endpoint=False)] if wire else [(D/2+.05,-w/2),(D/2+.05+t,-w/2),(D/2+.05+t,w/2),(D/2+.05,w/2)]
    G=np.stack([Q+E*x+T*y for x,y in q],1); n=len(q); V_=G.reshape(-1,3); j=np.arange(n); I=(np.arange(K-1)*n)[:,None]; A=(I+j).ravel(); B=(I+(j+1)%n).ravel(); f=np.stack([np.zeros(n-2,int),j[1:-1],j[2:]],1); F=np.vstack([np.stack([A,B,B+n],1),np.stack([A,B+n,A+n],1),f[:,::-1],f+(K-1)*n]); mt=mat or ('spring' if wire else 'plastic_black')
    b=mesh_solid(V_,F,'спираль'); h=_tubemesh(P,D/2+max(t*.8,.06*D+.3),D/2+.05,12); return FPart(b,mt,low=[(_tubemesh(_thin(P,.1*D),D/2+t*.8,None,6),mt)],proxy=h,kind='guard',path=_route(P),L=L,D=D+2*t,d=D)
# ───────────── крепление трубок ─────────────
def _arc(c,R,a0,a1,n=None,ri=None):
    """дуга-ломаная; ri — внутренний радиус полосы: вершины разводятся так, чтобы полоса не врезалась в круг радиуса ri"""
    n=n or max(3,int(abs(a1-a0)/360*seg(R)*1.0)+1); R=R if ri is None else R+(ri+.02)*(1/math.cos(math.radians(abs(a1-a0)/n/2))-1)+.02; return [(c[0]+R*math.cos(a),c[1]+R*math.sin(a)) for a in np.radians(np.linspace(a0,a1,n+1))]
def _uq(P):
    """убрать совпадающие подряд точки"""
    q=[P[0]]
    for p in P[1:]:
        if math.hypot(p[0]-q[-1][0],p[1]-q[-1][1])>.02: q.append(p)
    return q
def p_clip(D=12,w=14,t=1.2,M=6,e=None,liner=0,mat='zinc'):
    """хомутик-петля (P-образный) на трубку Ø D: начало — центр отверстия под болт М на опорной плоскости z=0, +Z к головке болта; трубка идёт вдоль X, её центр при y=−e. liner — толщина резиновой прокладки внутри петли.
    info: tube — рамка трубки (Z вдоль неё; ставить через clip_on), at — рамка болта сверху лапки, grip/h — толщина двух лапок"""
    Di=D+2*liner; R=Di/2+t/2; e=e or Di/2+t+max(1.15*M,.5*w*.9)+1; g=.12; rf=max(1.5*t,.12*Di); dz=t+g+rf-R; dy=math.sqrt(max(.01,(R+rf)**2-dz*dz)); c=(-e,t/2+R); cf=(-e+dy,1.5*t+g+rf); a1=math.degrees(math.atan2(cf[1]-c[1],cf[0]-c[0])); y1=max(w*.5,1.05*M)
    A=_arc(c,R,-90,-360+a1,ri=Di/2); A[0]=(c[0],t/2); P=[(y1,t/2)]+A+_arc(cf,rf,a1+180,270,4)[1:]+[(y1,1.5*t+g)]; b=on('yz',ext(strip2(_uq(P),t),w)).translate((-w/2,0,0)); H=e+R+t+9; b=b^ext(rect2(w,y1+H,min(w*.38,y1*.8),(0,(y1-H)/2)),4*R+4*t+9,-2); b=b-cyl(M+.8,9*t,-2*t,n=16); X=[(b,mat)]; z=t+Di/2; TT=frame((0,-e,z),(1,0,0),(0,0,1))
    lo=(on('yz',tube(Di+2*t,Di-.1,w,n=10)).translate((-w/2,-e,z)))+box(w,y1+e,2*t+g,(0,(y1-e)/2,0)); L=[(lo,mat)]
    if liner: X=[(b,SM(mat,'Скоба'))]; X.append((tf(rev([(D/2,-w/2-1),(Di/2+t*.7,-w/2-1),(Di/2+t*.7,-w/2-.05),(Di/2,-w/2-.05),(Di/2,w/2+.05),(Di/2+t*.7,w/2+.05),(Di/2+t*.7,w/2+1),(D/2,w/2+1)]),TT),SM('rubber','Прокладка',(w+12,0,0))))
    return FPart(X,mat,low=L,kind='clip',h=2*t+g,grip=2*t+g,D=D,tube=TT,at=Tr(0,0,2*t+g))
def _row(Ds,gap):
    Ds=[float(x) for x in Ds]; y=[0.0]
    for a,b in zip(Ds,Ds[1:]): y.append(y[-1]+a/2+b/2+gap)
    c=(y[0]-Ds[0]/2+y[-1]+Ds[-1]/2)/2; return Ds,[v-c for v in y]
def clip_multi(Ds=(10,10),gap=None,w=16,t=1.5,M=6,holes='ends',kind='wave',H=None,mat='zinc'):
    """держатель нескольких трубок Ds=[Ø,…] в ряд вдоль Y (трубки идут вдоль X), штампованный из полосы; опорная плоскость z=0, трубки лежат на ней. holes: 'ends' ушки с отверстиями М по краям, 'mid' отверстия между трубками, 'one' одно ушко (+Y), 'both'.
    kind='hat' — П-образная скоба поверх резинового блока tube_block(Ds) (его середина на высоте H/2; ставить блоки в tubes-плоскость Tr(0,0,H/2)). info: tubes — рамки трубок, at — рамки болтов, grip"""
    mid=holes in('mid','both'); rf=1.2*t; Ds=[float(x) for x in Ds]; hat=kind=='hat'; gap=gap if gap is not None else (4 if hat else (2*(t+rf)+(2.1*M+1 if mid else 1.5))); Ds,Y=_row(Ds,gap); ear=2.3*M+2; at=[]; zc=[]; P=[]; f=lambda y,z,s: _arc((y,z),rf,*((-90,0) if s>0 else (180,270)),3)
    if hat: H=H or 1.0*max(Ds)+14; W=Y[-1]+Ds[-1]/2+6; h=H+t/2; W+=t/2; P=f(-W-rf,t/2+rf,1)+_arc((-W+rf,h-rf),rf,180,90,3)+_arc((W-rf,h-rf),rf,90,0,3)+f(W+rf,t/2+rf,-1); a=-W-t/2;b=W+t/2; zc=[H/2]*len(Ds)
    else:
        for y,D in zip(Y,Ds):
            R=D/2+t/2; z=max(D/2,t/2+rf); P+=f(y-R-rf,t/2+rf,1)+_arc((y,z),R,180,0,max(6,int(seg(R)/2)),ri=D/2)+f(y+R+rf,t/2+rf,-1); zc.append(D/2)
        a=Y[0]-Ds[0]/2-t; b=Y[-1]+Ds[-1]/2+t
    if holes in('ends','both') or hat: at+=[a-ear*.52,b+ear*.52]
    if holes=='one' and not hat: at.append(b+ear*.52)
    y0=a-ear if (holes in('ends','both') or hat) else a-3-rf; y1=b+ear if (holes!='mid' or hat) else b+3+rf
    if mid and not hat: at+=[(Y[i]+Ds[i]/2+Y[i+1]-Ds[i+1]/2)/2 for i in range(len(Ds)-1)]
    s=on('yz',ext(strip2(_uq([(y0,t/2)]+P+[(y1,t/2)]),t),w)).translate((-w/2,0,0)); s=s^ext(rect2(w,y1-y0,w*.35,(0,(y0+y1)/2)),500,-9); s=s-union([cyl(M+.8,20,-9,n=16).translate((0,y,0)) for y in at]); return FPart(s,mat,kind='clip',h=t,grip=t,w=w,H=H or 0,tubes=[frame((0,y,z),(1,0,0),(0,0,1)) for y,z in zip(Y,zc)],at=[Tr(0,y,t) for y in at])
def tube_block(Ds=(10,10,10),gap=4,w=24,h=None,e=6,mat='rubber'):
    """резиновый уплотнитель-гребёнка (половинка) под ряд трубок Ds вдоль Y: плоскость разъёма z=0, канавки сверху, тело вниз на h; вторая половинка — Rx(180). info: tubes, H — высота пары"""
    Ds,Y=_row(Ds,gap); h=h or max(Ds)/2+7; L=Y[-1]-Y[0]+Ds[0]/2+Ds[-1]/2+2*e; c=(Y[0]-Ds[0]/2+Y[-1]+Ds[-1]/2)/2; p=rect2(L,h-.2,1.5,(c,-h/2-.1))-CrossSection.batch_boolean([circ2(D,(y,0)) for y,D in zip(Y,Ds)],OpType.Add); s=on('yz',ext(p,w)).translate((-w/2,0,0)); return FPart(s,mat,kind='block',h=h,H=2*h,w=w,L=L,tubes=[frame((0,y,0),(1,0,0),(0,0,1)) for y in Y])
def grommet(D=20,d=12,t=1.5,f=None,b=2.5,mat='rubber'):
    """резиновая втулка-проходка в отверстие Ø D листа толщиной t, внутренний Ø d: лист занимает z −t..0, наружный буртик 0..b, внутренний ниже листа; f — ширина буртиков. info: tube"""
    f=f or max(3,.18*D); R=D/2+f; r=min(b*.42,f*.4,(R-d/2)*.3); k=r*.3; c=lambda x,z,sx,sz: [(x-sx*r,z),(x-sx*k,z-sz*k),(x,z-sz*r)]; p=[(d/2,-t-b+r),(d/2+k,-t-b+k),(d/2+r,-t-b)]+c(R,-t-b,1,-1)+[(R,-t-.35*r),(R-.35*r,-t),(D/2,-t),(D/2,0),(R-.35*r,0),(R,.35*r)]+c(R,b,1,1)[::-1]+[(d/2+r,b),(d/2+k,b-k),(d/2,b-r)]; s=rev(p,max(20,seg(R)//4*4)); return FPart(s,mat,low=[(rev([(d/2,-t-b),(R,-t-b),(R,b),(d/2,b)],12),mat)],kind='grommet',h=b,D=D,d=d,tube=I())
def sleeve(D=16,d=10,L=25,slit=False,mat='rubber'):
    """втулка-подкладка на трубку под хомутик: z=0..L, slit — с разрезом вдоль (со стороны +X). info: tube — рамка середины"""
    s=tube(D,2*_ci(d/2,16),L,n=16 if D<24 else None,c=min(.8,(D-d)*.15)); s=s-box(D,max(.5,.04*D),L+2,(D/2,0,-1)) if slit else s; return FPart(s,mat,low=[(tube(D,d,L,n=8),mat)],kind='sleeve',h=L,D=D,d=d,tube=Tr(0,0,L/2))
def cable_tie(D=20,w=4.8,t=1.2,tail=12,a=0,mat='plastic_black'):
    """нейлоновая стяжка вокруг пучка Ø D: ось Z, лента по центру z=0, замок на +X (угол a), хвост длиной tail (0 — срезан). info: tube"""
    x=D/2+t/2; h=max(4.5,w*1.0); s=tube(D+2*t,D,w,-w/2,n=max(16,seg(D/2)//4*4)); k=rbox(h,h*1.1,w+2.4,.8,(x+h/2-t*.5,0,-(w+2.4)/2),c=.5)-box(t+.5,h*3,w+.3,(x+h*.55,0,-(w+.3)/2)); s=s+k
    if tail: y=h*.3; Q=[(x+h*.55,-h*.9),(x+h*.55,y+2),(x+h*.55+tail*.25,y+tail)]; s=s+ext(strip2(Q,t,4),w,-w/2)
    else: s=s+box(t,h*1.25,w,(x+h*.55,0,-w/2))
    return FPart(s,mat,low=[(tube(D+2*t,D,w,-w/2,n=10)+box(h,h,w,(x+h/2,0,-w/2))+(box(t,h+tail,w,(x+h*.55,(tail-h*.2)/2,-w/2)) if tail else cyl(1,1,n=3).translate((x+h/2,0,0))),mat)],kind='tie',h=w,D=D,tube=I()).tf(Rz(a))
# ───────────── баллоны, баки, горловины, крышки ─────────────
def _boss(M,P,h,depth,Db=None):
    """приварная бобышка: ось Z, z=0 — поверхность бака, торец z=h, корень уходит на depth вниз → (тело, вырез, прокси-вырез)"""
    rb=(Db or M+11)/2; w=min(3.5,.25*M); b=rev([(0,-depth),(rb+w,-depth),(rb+w,-.35*w),(rb+w*.45,w*.35),(rb,w),(rb,h-.8),(rb-.8,h),(0,h)],max(16,seg(rb)//4*4)); c=_tap(M,P,h+depth+3,-depth-3)+rev([(0,h-.7*P),(M/2-.55*P,h-.7*P),(M/2+.5,h+.01),(M/2+.5,h+1),(0,h+1)],16); return b,c,cyl(M-.6*P,h+depth+4,-depth-3,n=16)
def air_tank(D=246,L=600,ports=None,t=3,dome=None,seam=90,plate=20,boss_h=10,mat='paint_black'):
    """воздушный баллон: ось Z, z=0..L (по вершинам днищ), выпуклые днища высотой dome (0,2·D) вставлены в обечайку, кольцевые сварные швы и продольный шов под углом seam°. Полый, стенка t.
    ports — список бобышек (место, r|z, угол°, М[, шаг]): 'bot'/'top' — на днищах на радиусе r, 'side' — на обечайке на высоте z; по умолчанию две М22 по центрам днищ и сливная сбоку. plate — угол таблички (None — без неё). info['ports'] — рамки торцов бобышек по порядку"""
    R=D/2; h=dome or .2*D; sk=min(22,.09*D); zb=h+sk; Rh=R-t*.8; u=np.linspace(0,pi/2,9); E=lambda r,hh,z0: [(r*math.sin(a),z0+hh*(1-math.cos(a))) for a in u]; n=seg(R); wd=[(Rh,zb-4.5),(R-.2,zb-3.2),(R+1.4,zb-.6),(R+1.4,zb+1.4),(R,zb+3)]
    o=E(Rh,h,0)+wd; o=o+[(r,L-z) for r,z in o[::-1]]; i=E(Rh-t,h-t*.6,t)[::2]+[(Rh-t,zb+2),(R-t,zb+4)]; i=i+[(r,L-z) for r,z in i[::-1]]; S=rev(o,n); C=rev(i,n); B=[S]; cut=[C]; pc=[C]; P=[]; X=[]
    if seam is not None: B.append(cyl(7,L-2*zb-1,zb+.5,n=10).translate((R-2.2,0,0)).rotate((0,0,float(seam))))
    ports=[('bot',0,0,22),('top',0,0,22),('side',L/2,180,22)] if ports is None else ports
    for w,a,b,M,*q in ports:
        p=(q[0] if q else None) or _P(M)
        if w=='side': T=frame((R*math.cos(math.radians(b)),R*math.sin(math.radians(b)),a),(math.cos(math.radians(b)),math.sin(math.radians(b)),0),(0,0,1)); dp=t+R-math.sqrt(max(1,R*R-(M/2+9)**2))
        elif w in('top','bot'):
            k=lambda r: h*(1-math.sqrt(max(0,1-(r/Rh)**2))); z=k(a); dp=t*.8+k(min(Rh*.98,a+M/2+9))-z; T=Rz(b)@Tr(a,0,z)@Rx(180) if w=='bot' else Rz(b)@Tr(a,0,L-z)
        else: raise ValueError(f"air_tank: место бобышки '{w}'? есть top, bot, side")
        x,c,pc_=_boss(M,p,boss_h,dp); B.append(tf(x,T)); cut.append(tf(c,T)); pc.append(tf(pc_,T)); P.append(T@Tr(0,0,boss_h))
    bs=B[len(B)-len(P):]; b0=diff(union(B[:len(B)-len(P)]),cut+bs); zs=zb+.4; u,dn=b0.split_by_plane((0,0,1),zs); up,b=u.split_by_plane((0,0,1),L-zs)      # обечайка, днища и бобышки — отдельные части
    lo=[(union([rev([(r,z) for r,z in o[::3]]+[(0,L)],16)]+[tf(cyl(33,boss_h,n=8),T@Tr(0,0,-boss_h)) for T in P]),mat)]; X=[(b,SM(mat,'Обечайка')),(dn,SM(mat,'Днище',(0,0,-.35*D))),(up,SM(mat,'Днище',(0,0,.35*D)))]
    for x,T,(w,*_) in zip(bs,P,ports): X.append((_cl(diff(x,cut)),SM(mat,'Бобышка',T[:3,2]*(40+(0 if w=='side' else .35*D)))))
    if plate is not None: a=math.degrees(38/R); q=ext(sector2(D+1.4,plate-a,plate+a,D-.4,6),46,zb+14); v=math.radians(plate); X.append((q-b,SM('alu','Табличка',(30*math.cos(v),30*math.sin(v),0)))); lo.append((ext(sector2(D+7,plate-a,plate+a,D-9,2),46,zb+14),'alu'))
    return FPart(X,mat,low=lo,proxy=diff(union(B),pc),kind='tank',D=D,L=L,V=round(C.volume()*1e-6,1),ports=P)
def tank_strap(D=246,w=30,t=2,M=10,h=0,L=45,nuts=False,pad=0,mat='zinc'):
    """хомут-лента крепления баллона Ø D (U-образная, со шпильками М на концах): ось баллона Z, лента по центру z=0 охватывает сверху (+Y), концы уходят вниз; h — от низа баллона до плоскости под гайками y=−(D/2+h) (с tank_cradle: его info['H'] − D/2 + толщина балки), шпильки выступают за неё на L. pad — резиновая прокладка. info: at — рамки шпилек на этой плоскости (+Z к гайке)"""
    Di=D+2*pad; R=Di/2+t/2; y0=-(D/2+h); ye=min(-.25*D,y0+max(12,.06*D)); y1=ye+34; P=_arc((0,0),R,180,0,max(16,int(seg(R)/2)),ri=Di/2); P=[(P[0][0],ye)]+P+[(P[-1][0],ye)]; s=ext(strip2(P,t),w,-w/2); xs=R+t/2+M/2-.6; m=_Mk(); m.put(s); at=[]
    for g in(1,-1):
        T=frame((g*xs,y0,0),(0,-1,0),(0,0,1)); at.append(T); m.T=T; l=y1-y0; m.sub('Шпилька',(0,0,30),p=-1); m.put(cyl(M-.2,l-1,-l,c=.8,c2=0,n=12)); m.thr(M,near(fast.PITCH,M),L+1.05,-1.05,0)
        if nuts: q=fast.nut(M); m.sub('Гайка',(0,0,L+36),own=[]); m.put(q.bodies[0][0],q.low[0][0],q.solid())
        m.T=None; m.sub()
    if pad: m.also(ext(strip2([(-(D/2+pad/2),ye+12)]+_arc((0,0),D/2+pad/2,180,0,max(16,int(seg(R)/2)))+[(D/2+pad/2,ye+12)],pad),w+4,-w/2-2),'rubber',0,'Прокладка',(0,-.3*D,0))
    return m.done(mat,name='Лента',kind='strap',h=w,D=D,at=at)
def tank_cradle(D=246,w=50,t=4,h=40,ang=100,B=None,M=10,pad=3,mat='paint_frame'):
    """ложемент (кронштейн) под баллон/ресивер Ø D: опорная плоскость z=0, ось баллона вдоль X на высоте info['H']; h — зазор от опоры до низа баллона, ang — угол охвата дуги, w — ширина. info: tank — рамка оси баллона, at — рамки болтов на полке"""
    R=D/2+pad; zc=h+t+pad+D/2-t; a=ang/2; B=B or 2*(R+t)*math.sin(math.radians(a))+2*(2.4*M+4)-10; yb=B/2; arc=ext(strip2(_arc((0,zc),R+t/2,-90-a,-90+a,18),t),w); web=ext(poly2([(-(R+t/2)*math.sin(math.radians(a)),t/2),((R+t/2)*math.sin(math.radians(a)),t/2)]+_arc((0,zc),R+t/2,-90+a,-90-a,18)),t,w/2-t/2); at=[Tr(0,g*(yb-1.3*M),t) for g in(1,-1)]; hs=[cyl(M+1,3*t+20,-t,n=16).translate((0,g*(yb-1.3*M),0)) for g in(1,-1)]; bs=ext(rect2(w,B,8),t); web,arc=[on('yz',q).translate((-w/2,0,0)) for q in(web,arc)]; X=[]
    for q,c,n,e in((bs,[],'Основание',(0,0,0)),(web,[bs],'Ребро',(0,0,h+8)),(arc,[bs,web],'Ложе',(0,0,2*h+16))): X.append((Manifold.batch_boolean([x for x in diff(q,hs,c).decompose() if x.volume()>1],OpType.Add),SM(mat,n,e)))      # свариваются из трёх штамповок
    if pad: X.append((on('yz',ext(strip2(_arc((0,zc),D/2+pad/2,-90-a+1,-90+a-1,18),pad-.05),w)).translate((-w/2,0,0)),SM('rubber','Прокладка',(0,0,2*h+36))))
    return FPart(X,mat,kind='bracket',h=t,H=zc,D=D,tank=frame((0,0,zc),(1,0,0),(0,0,1)),at=at)
def _rr(a,b,r,z,nc=5):
    """кольцо точек скруглённого прямоугольника 2a×2b"""
    r=min(r,a-1,b-1); return np.array([(sx*(a-r)+r*math.cos(t),sy*(b-r)+r*math.sin(t),z) for sx,sy,t0 in((1,1,0),(-1,1,90),(-1,-1,180),(1,-1,270)) for t in np.radians(np.linspace(t0,t0+90,nc+1))])
def _ofs(Q,h):
    """сдвинуть вершины выпуклого контура (против часовой) наружу на h"""
    Q=np.asarray(Q,float); d=np.roll(Q,-1,0)-Q; d/=np.maximum(np.linalg.norm(d,axis=1),1e-9)[:,None]; n=np.stack([d[:,1],-d[:,0]],1); m=n+np.roll(n,1,0); m/=np.linalg.norm(m,axis=1)[:,None]; return Q+m*(h/np.maximum(.5,(m*n).sum(1)))[:,None]
def tank_box(Lx=900,Ly=450,Lz=300,r=60,re=28,seam=.5,f=14,t=1.5,draft=2.5,ribs=0,rib=(36,5),straps=(),strap=(50,3),ports=(),plate=True,mat='paint_black'):
    """топливный бак штампованный из двух половин: X×Y×Z, низ z=0, центр в плане — начало. r — радиус углов в плане, re — радиус верхних/нижних рёбер, seam — высота фланца-шва (доля Lz), f — ширина фланца, draft — уклон стенок°, полый со стенкой t.
    ribs — выпуклые зиги поперёк бака: число или список x (rib=(ширина,высота)); straps — x-координаты канавок под ленты (strap=(ширина,глубина)). ports=[(грань,u,v,что)…]: грань top/bot (u=x,v=y), front/back ±X (u=y,v=z), left/right ±Y (u=x,v=z);
    что: 22 — бобышка М22; {'D':54,'n':5,'d':5} — фланец датчика с резьбовыми отверстиями; {'neck':60,'h':40} — патрубок-горловина. info['ports'] — рамки их торцов"""
    zs=Lz*seam; td=math.tan(math.radians(draft)); a,b=Lx/2-f,Ly/2-f; re=min(re,zs*.8,(Lz-zs)*.8); th=np.radians([0,22.5,45,67.5,90])
    def prof(o): # (отступ внутрь, z) снизу вверх
        lo=[(td*zs+re*(1-math.sin(x))+o,re*(1-math.cos(x))+o) for x in th]; up=[(td*(Lz-zs)+re*(1-math.sin(x))+o,Lz-re*(1-math.cos(x))-o) for x in th[::-1]]; return lo+[(o,zs)]+up
    body=lambda o: loft([_rr(a-q,b-q,max(6,r-q),z) for q,z in prof(o)]); yz=lambda o: np.array([(b-q,z) for q,z in prof(o)]+[(-(b-q),z) for q,z in prof(o)[::-1]]); mk=lambda Q,x: np.stack([np.full(len(Q),x),Q[:,0],Q[:,1]],1)
    A=body(0); I_=body(t); q0=yz(0); R=[A,ext(rect2(Lx,Ly,r+f),2*t+.6,zs-t-.3)]; cut=[]; ci=[]; w,hh=rib
    for x in(np.linspace(-a,a,ribs+2)[1:-1] if np.ndim(ribs)==0 and ribs else ([] if np.ndim(ribs)==0 else ribs)): R.append(loft([mk(_ofs(q0,s),x+dx) for s,dx in((-.5,-w/2-.5),(hh*.55,-w/2+hh*.6),(hh,-w/2+hh*1.6),(hh,w/2-hh*1.6),(hh*.55,w/2-hh*.6),(-.5,w/2+.5))]))
    ws,ds=strap; big=lambda W,x: box(W,4*Ly,3*Lz,(x,0,-Lz)); 
    for x in straps: cut.append(big(ws,x)-on('yz',ext(CrossSection([list(map(tuple,_ofs(q0,-ds)))],FillRule.NonZero),ws+20)).translate((x-ws/2-10,0,0))); ci.append(big(ws+2*t,x)-on('yz',ext(CrossSection([list(map(tuple,_ofs(q0,-ds-t)))],FillRule.NonZero),ws+20+2*t)).translate((x-ws/2-10-t,0,0)))
    s=diff(union(R),cut) if cut else union(R); fl=ext(rect2(Lx,Ly,r+f)-rect2(2*a-2,2*b-2,r-1),2*t+.6,zs-t-.3); s=s+fl if cut else s; hol=diff(I_,ci) if ci else I_; P=[]; add=[];sub=[hol];ps=[hol];lw=[]
    for g,u,v,k in ports:
        sl=(v-zs)*td if v>zs else (zs-v)*td; T={'top':lambda:Tr(u,v,Lz),'bot':lambda:Tr(u,v,0)@Rx(180),'front':lambda:frame((a-sl,u,v),(1,0,0),(0,0,1)),'back':lambda:frame((-a+sl,u,v),(-1,0,0),(0,0,1)),'left':lambda:frame((u,b-sl,v),(0,1,0),(0,0,1)),'right':lambda:frame((u,-b+sl,v),(0,-1,0),(0,0,1))}[g]()
        if not isinstance(k,dict): x,c,p=_boss(k,_P(k),8,t+1.5); add.append(('Бобышка',tf(x,T),T[:3,2])); sub.append(tf(c,T)); ps.append(tf(p,T)); P.append(T@Tr(0,0,8))
        elif 'neck' in k: d=k['neck'];h=k.get('h',40); x=rev([(0,-t-1),(d/2+4,-t-1),(d/2+4,0),(d/2+t,4),(d/2+t,h-3),(d/2+t+2,h-2),(d/2+t+2,h),(0,h)]); c=cyl(d,h+30,-15); add.append(('Бобышка',tf(x,T),T[:3,2])); sub.append(tf(c,T)); ps.append(tf(c,T)); P.append(T@Tr(0,0,h)); lw.append(tf(cyl(d+2*t,h+1,-1,n=10),T))
        else:
            d=k['D'];nb=k.get('n',5);db=k.get('d',5); x=cyl(d+3.2*db,4+t,-t,c=0,c2=.8); hs=union([_tap(db,near(fast.PITCH,db),4+t+3,-t-2).translate((d/2*math.cos(q),d/2*math.sin(q),0)) for q in 2*pi*np.arange(nb)/nb]); c=cyl(d-2.6*db,40,-20)+hs; add.append(('Бобышка',tf(x,T),T[:3,2])); sub.append(tf(c,T)); ps.append(tf(cyl(d-2.6*db,40,-20)+union([cyl(db*.8,30,-15,n=8).translate((d/2*math.cos(q),d/2*math.sin(q),0)) for q in 2*pi*np.arange(nb)/nb]),T)); P.append(T@Tr(0,0,4))
    for i,q in enumerate([q for q in ports]): add[i]=('Бобышка' if not isinstance(q[3],dict) else 'Горловина' if 'neck' in q[3] else 'Фланец датчика',*add[i][1:])
    ad=[x for _,x,_ in add]; u,d_=diff(s,sub+ad).split_by_plane((0,0,1),zs); s=s+union(ad) if add else s; lo=[(loft([_rr(a-q,b-q,max(6,r-q),z,2) for q,z in prof(0)[::2]])+box(Lx-.4*r,Ly-r,2*t,(0,0,zs-t))+box(Lx-r,Ly-.4*r,2*t,(0,0,zs-t)),mat)]; lo=[(union([lo[0][0]]+lw),mat)] if lw else lo; X=[(d_,SM(mat,'Половина нижняя')),(u,SM(mat,'Половина верхняя',(0,0,.5*Lz)))]+[(_cl(diff(x,sub)),SM(mat,n,v*45+np.array([0,0,.5*Lz if x.bounding_box()[2]>zs else 0]))) for n,x,v in add]
    if plate: q=tf(box(70,40,1.2,(0,0,-.2)),frame((-a*.45,-b+td*zs*.5,zs*.5),(0,-1,-td),(1,0,0)))-A; X.append((q,SM('alu','Табличка',(0,-30,0)))); lo.append((q,'alu'))
    return FPart(X,mat,low=lo,proxy=diff(s,ps),kind='tank',h=Lz,V=round(hol.volume()*1e-6,1),zs=zs,ports=P)
def filler_neck(D=60,h=45,t=2,a=0,kind='bayonet',flange=None,mat='zinc'):
    """заливная горловина приварная: z=0 — поверхность бака, вверх на h, Ø D внутренний; кромка завальцована. kind: 'bayonet' — внутренний буртик с двумя вырезами (бензобак, крышка 'fuel'), 'rad' — вырезы в наружной кромке (радиатор, крышка 'rad'), 'thread' — наружная резьба (крышка 'plastic'), 'plain'. a — наклон верха к +X, flange — Ø приварного фланца. ports=[плоскость кромки под filler_cap]"""
    F=flange or D+2*t+16; H=h; r=D/2+t; T=I() if not a else Tr(0,0,h*.45)@Ry(a)@Tr(0,0,-h*.45); low_=[(0,0),(F/2,0),(F/2,t),(r+3,t),(r,t+3)]; hi_=[(r,H-4),(r+2.5,H-3),(r+2.5,H-.8),(r+1.7,H),(0,H)]
    if a:
        if (D/2+t)*math.tan(math.radians(abs(a)/2))>min(h*.45-t-3,h*.55-5): _warn(f'filler_neck Ø{D:g}: при наклоне {a:g}° нужна высота h ≥ {2.3*(D/2+t)*math.tan(math.radians(abs(a)/2))+12:.0f} мм')
        Q=pts_tf(T,np.array([(0,0,h*.45),(0,0,H-3.5),(0,0,H+2)])); k=seg(r); s=union(rev(low_+[(r,t+3.5),(0,t+3.5)],k),_tubemesh([(0,0,t+3),Q[0],Q[1]],r,None,k),tf(rev([(0,H-4)]+hi_,k),T))-_tubemesh([(0,0,-1),Q[0],Q[2]],D/2,None,k)
    else: s=rev(low_+hi_)-cyl(D,H+2,-1)
    if kind=='bayonet': s=s+tf(tube(D+1,.88*D,2,H-2)-box(.24*D,D+2,9,(0,0,H-5)),T)
    if kind=='rad': s=s-tf(box(D+20,.24*D,9,(0,0,H-5))-cyl(2*r+.5,60,H-9),T)
    if kind=='thread': s=s+tf(fast.rod(2*r+3.2,3,H*.4,1,1).translate((0,0,H*.58))-cyl(2*r-.4,H*3,-H),T)
    return FPart(s,mat,kind='neck',h=h,D=D,ports=[T@Tr(0,0,H)])
def chain(path,d=1.6,kind='link',sag=0,mat='zinc'):
    """цепочка вдоль path (ломаная, трасса или 2 точки; sag — провис по −Z): 'link' — овальные звенья из проволоки Ø d, 'ball' — шариковая из шариков Ø 2,2·d. info: path, L, n — число звеньев"""
    P=np.asarray(path,float)
    if sag: u=np.linspace(0,1,17); c=np.r_[0,np.cumsum(np.linalg.norm(np.diff(P,axis=0),axis=1))]; P=np.stack([np.interp(u*c[-1],c,P[:,i]) for i in range(3)],1)-np.outer(4*u*(1-u)*sag,(0,0,1))
    L=path_len(P)
    if kind=='ball':
        D=2.2*d;p=1.45*D; n=max(2,int(L/p)); Q=_even(P,n); s=Manifold.compose([Manifold.sphere(D/2,8 if n>60 else 12).translate(tuple(q)) for q in Q]); w=[]
        for a,b in zip(Q[:-1],Q[1:]): T,l=along(a,b); w.append(tf(cyl(d*.45,l,n=4),T))
        s=s+Manifold.batch_boolean(w,OpType.Add)
    else:
        p=3.7*d; n=max(2,int(round(L/p))); Q=_even(P,n); p=np.linalg.norm(Q[1]-Q[0]); W=1.2*d; l=(p+d*.96)/2-W; K=np.array([(l*sx+W*math.cos(t),W*math.sin(t),0) for sx,t0 in((1,-90),(-1,90)) for t in np.radians([t0,t0+60,t0+120,t0+180])]); a=2*pi*np.arange(5)/5; lk=sweep(K,np.stack([np.cos(a),np.sin(a)],1)*d/2,up=(0,0,1),closed=True); s=[]
        for i,(a_,b_) in enumerate(zip(Q[:-1],Q[1:])): T,_=along(a_,b_,(0,0,1) if abs(unit(b_-a_)[2])<.95 else (1,0,0)); s.append(tf(lk,T@Tr(0,0,p/2)@Rz(90*(i%2)+20)@Ry(-90)))
        c=Q.mean(0); s=[(x,SM(mat,'Звено',((a_+b_)/2-c)*.8)) for x,a_,b_ in zip(s,Q[:-1],Q[1:])] if n<=150 else Manifold.compose(s)      # каждое звено — отдельная часть (вынос растягивает цепочку)
    lo=_tubemesh(_thin(P,2*d),d*.9,None,5); return FPart(s,mat,low=[(lo,mat)],kind='chain',path=_route(P),L=L,n=n)
def filler_cap(D=60,kind='fuel',chain_=None,h=None,mat=None):
    """крышка/пробка на горловину с внутр. Ø D: z=0 — плоскость кромки горловины, крышка сверху. kind: 'fuel' — пробка бензобака (штампованная, с ручкой-гребнем, байонетом и прокладкой), 'rad' — пробка радиатора с двумя усиками и клапаном снизу, 'plastic' — пластмассовая ребристая (бачок), 'screw' — резьбовая пробка с шестигранником.
    chain_ — цепочка: длина, мм (свисает) или точка крепления (x,y,z). info: chain — рамка ушка"""
    X=[]; R=D/2+(6.5 if kind!='plastic' else 7); lw=[]
    if kind=='fuel':
        h=h or 12; mat=mat or 'zinc_white'; t=1.2; s=rev_sheet([(0,h-1),(R*.5,h-1),(R*.62,h-3.2),(R*.86,h-3.2),(R-t/2,h-6.5),(R-t/2,-5)],t,1.5,n=max(24,seg(R))); g=rbox(R*1.25,R*.36,8.5,R*.15,(0,0,h-1.6),c=2.2); di=.88*D-1; k=tube(di,di-2.6,7.4,-6.5)+cyl(di-.5,1.2,-.9)+rev([(0,0),(5,0),(5,h-1.5),(0,h-1.5)],12); lug=box(D-1.4,.17*D,1.6,(0,0,-4.8))-cyl(di-4,20,-15); v=cyl(1.6,40,-20,n=6); s=s-v; X+=[(diff(g,s,v),SM(mat,'Ручка',(0,0,30))),(_cl(diff(k+lug,s,g,v)),SM(mat,'Байонет',(0,0,-32)))]; lw=[box(R*1.25,R*.36,9,(0,0,h-2)),cyl(di,6,-6.5,n=10)]; X.append((tube(2*R-3,D-1,2,.15),SM('rubber','Прокладка',(0,0,-16))))
    elif kind=='rad':
        h=h or 9; mat=mat or 'zinc'; t=1.1; s=rev_sheet([(0,h-1),(R*.42,h-1),(R*.55,h-3),(R*.8,h-2.4),(R-t/2,h-5),(R-t/2,-4)],t,1.2,n=max(24,seg(R))); e=ext(CrossSection.batch_hull([circ2(R*.55,(R*1.12,0)),rect2(4,R*.95,0,(R*.8,0))]),t,-4); tb=ext(sector2(2*R-1,66,114,D+5.4,6),1,-4.4); s=s+(e+e.mirror((1,0,0))-cyl(2*R-2*t,40,-20))+tb+tb.mirror((0,1,0)); X.append((cyl(9,3,h-1.2,c2=.8,n=16)-s,SM(mat,'Заклёпка',(0,0,20)))); lw=[box(2.8*R,.5*R,t,(0,0,-4)),cyl(D-3,10,-13.5,n=10)]; X+=[(tube(D-3,D*.5,2.1,-13.5,c=.4),SM('rubber','Прокладка клапана',(0,0,-50))),(rev([(0,-11.4),(D*.42,-11.4),(D*.42,-10),(D*.3,-10),(D*.3,-7),(3,-7),(3,h-2),(0,h-2)],16),SM(mat,'Клапан',(0,0,-40))),(pipe(helix(D*.7,(h+4.1)/3.5,3.5,-9.0,n=12),1.8,r=0,n=6),SM('spring','Пружина',(0,0,-25))),(tube(2*R-3,D-1,1.6,.1),SM('rubber','Прокладка',(0,0,-14)))]
    elif kind=='plastic':
        b=5.2-(h or 20); h=5.2; mat=mat or 'plastic_black'; nr=16; r=R; s=rev([(0,b),(r,b),(r,h-6),(r-1.2,h-1.5),(r-3,h),(0,h)],32); s=union([s]+[cyl(4.4,h-1.6-b,b,n=8,c=0,c2=1).translate((r-.9,0,0)).rotate((0,0,360*i/nr)) for i in range(nr)])-cyl(2*r-5,1.6-b+3,b-3,n=32); s=s+rev([(r-2.2,b+1)]+[p for i in range(3) for p in((r-2.5,b+1.1+3*i),(r-3.4,b+2+3*i),(r-2.5,b+2.9+3*i))]+[(r-2.2,b+9)],32); X.append((tube(2*r-7.2,D-1,1.6),SM('rubber','Прокладка',(0,0,-25)))); lw=[cyl(2*R,h-b,b,n=12)]; s=s+ext(poly2([(-r*.62,-2),(-r*.62,2),(-2,2),(-2,r*.62),(2,r*.62),(2,2),(r*.62,2),(r*.62,-2),(2,-2),(2,-r*.62),(-2,-r*.62),(-2,-2)]),2.4,h-.4)-cyl(1.8,h*3,-h,n=6)
    else:
        h=h or 14; mat=mat or 'zinc'; s=cyl(2*R,4,1.8,c=.8)+hexp(.72*D,h-5.6,5.6)+fast.rod(D-1,2,13.9,1.5,0).translate((0,0,-12)); X.append((tube(2*R-2,D,1.8),SM('rubber','Прокладка',(0,0,-25)))); s=s-cyl(D-8,10,-13); lw=[cyl(D-1,9,-12,n=10)]
    lo=[(union([cyl(2*R,h+4,-4,n=12) if kind!='screw' else cyl(2*R,h,0,n=12)]+lw),mat)]; inf={}
    if chain_ is not None:
        lx=R+3.2; z0=-4.2 if kind!='screw' else 2.8; s=s+(ext(CrossSection.batch_hull([circ2(8,(lx,0)),rect2(2,9,0,(R-2.0,0))]),1.4,z0)-cyl(2*R-2.6,50,-25))-cyl(3.2,20,-10,n=10).translate((lx,0,0)); Q=[(lx,0,z0-2.5),(lx+4,0,z0-.45*chain_),(lx+1,0,z0-chain_)] if np.ndim(chain_)==0 else None; c=chain(spline(Q,5) if Q else [(lx+1,0,z0-2),tuple(chain_)],1.5,sag=0 if Q else .12*float(np.linalg.norm(np.asarray(chain_,float)))); e=c.info['path'][-1]; rg=torus(9,1.5,n=14,m=6).rotate((90,0,0)); q=union([b for b,_ in c.bodies],rg.translate((float(e[0]),float(e[1]),float(e[2])-3.6)),torus(6,1.4,n=10,m=6).rotate((90,0,0)).translate((lx+.2,0,z0+.2))); X.append((q,SM('zinc','Цепочка',(14,0,-10)))); lo.append((c.low[0][0],'zinc')); inf=dict(chain=Tr(lx,0,z0))
    return FPart([(s,SM(mat,'Крышка'))]+X,mat,low=lo,kind='cap',h=h,D=D,**inf)
# ───────────── краники, клапаны, датчики, приборы ─────────────
def _stem(m,M,P,L,taper,S,k):
    """ввёртной хвостовик + шестигранник; возвращает высоту верха шестигранника"""
    z0=2.0 if taper else 0.0; _into(m,M,P,L,taper,z0+.1); m.hexa(S,k,z0,both=True); return z0+k
def drain_cock(M=14,P=None,taper=True,S=None,spout=9,a=0,kind='lever',L=None,mat='brass'):
    """краник сливной пробковый (ВС8, ПС7): коническая резьба вниз, z=0 — поверхность; поперёк (ось Y) коническая пробка с рукояткой 'lever' (флажок) или 'wing' (барашек), повёрнутой на a°; сверху сливной носик Ø spout (направлен по +Z — от корпуса). ports=[носик]"""
    P=P or _P(M); S=S or near(SHEX,M)-2; L=L or round(.6*M+3); m=_Mk(); z=_stem(m,M,P,L,taper,S,round(.3*S+1)); D=.98*S; zc=z+D/2; Y=.62*S; m.rev([(0,z-.1),(.38*S,z-.1),(.38*S,zc),(0,zc)],16); m.T=Tr(0,0,zc)@Rx(-90); m.rev([(0,-Y),(D*.4,-Y),(D*.44,-Y+.8),(D/2,Y-1),(D/2-1,Y),(0,Y)],20); e=2*Y+12
    pl=m.sub('Пробка',(0,0,e)); m.put(rev([(0,-Y-.9),(.1*S,-Y-.9),(.1*S,-Y+.3),(.27*S,-Y+.3),(.31*S,Y),(0,Y)],14),None,None); m.put(cyl(.3*S,3.8,Y+2.9,n=10),None,None)      # конус внутри корпуса: снаружи не виден, пробка вынимается целиком
    m.rev([(0,Y-.1),(D*.4,Y-.1),(D*.4,Y+1.6),(D*.27,Y+2.2),(D*.27,Y+3.2),(0,Y+3.2)],16); f=[circ2(.62*S),circ2(.4*S,(1.25*S,0))]; h=CrossSection.batch_hull(f) if kind=='lever' else CrossSection.batch_hull(f)+CrossSection.batch_hull([circ2(.62*S),circ2(.4*S,(-1.25*S,0))]); h=ext(h,3.4,Y+3).rotate((0,0,float(a))); m.sub('Рукоятка',(0,0,e+16),p=.5); m.put(h,h); m.sub(pl); m.put(cyl(.36*S,1.4,Y+6.2,c2=.5,n=12)); m.sub('Шайба',(0,0,-10),p=.5); m.put(cyl(.5*S,1.2,-Y-1,n=12)); q=hexp(.42*S,.2*S,both=True); m.T=m.T@Tr(0,0,-Y-.8)@Rx(180); m.sub('Гайка',(0,0,20),p=.5); m.put(q,q); m.sub(pl); m.put(cyl(.2*S,.2*S+1.5,n=8),None); m.sub(); m.T=None
    zt=zc+D*.46; H=zt+1.5*spout+5; r=spout/2; m.rev([(0,zc),(D*.33,zc),(D*.33,zt),(r,zt+3),(r,H-3.4),(r+.8,H-2.6),(r+.8,H-1.6),(r,H-.8),(r-.5,H),(0,H)],16); m.cut(cyl(max(2,spout-2.6),H-zc-D*.1,zc+D*.2,n=12)); m.cut(cyl(.3*M,L+zc-D*.4,-L-1,n=12)); return m.done(mat,kind='valve',h=H,L=L,d=M,P=P,S=S,ports=[Tr(0,0,H)])
def hand_valve(M=20,barb=18,P=None,taper=True,S=None,wheel=36,kind='wheel',L=None,opened=.5,mat='brass'):
    """кран вентильный (отопителя, ВС-8-II): резьба вниз в корпус (z=0), отвод-ёлочка под шланг Ø barb вдоль +X, сверху сальник, шпиндель и маховичок Ø wheel ('wheel') или вороток ('tee'). ports=[отвод]"""
    P=P or _P(M); S=S or near(SHEX,M)-3; L=L or round(.55*M+3); m=_Mk(); z=_stem(m,M,P,L,taper,S,round(.28*S+1)); D=max(.96*S,barb+5); zc=z+.45*D+1; m.rev([(0,z-.1),(.42*S,z-.1),(.42*S,z+1),(D/2,z+3),(D/2,zc+.42*D),(D/2-2,zc+.5*D),(0,zc+.5*D)],24); m.T=frame((0,0,zc),(1,0,0),(0,0,1)); x0=D/2+3; m.rev([(0,0),(barb/2+1.8,0),(barb/2+1.8,x0),(0,x0)],16); l=_mbarb(m,barb,1.3*barb+6,x0); m.cut(cyl(barb-4,x0+l+1,0,n=14)); pr=m.T@Tr(0,0,x0); m.T=None
    zt=zc+.5*D; S2=near({k:k for k in(14,17,19,22,24,27,30)},.8*D); m.sub('Гайка сальника',(0,0,20),p=-1); m.hexa(S2,6,zt-.1,both=True); m.rev([(0,zt+5.8),(S2*.36,zt+5.8),(S2*.36,zt+10),(S2*.3,zt+11),(0,zt+11)],16); zw=zt+15+8*opened; sp=m.sub('Шпиндель',(0,0,45)); m.put(cyl(6,zw-zt+2,zt,n=10)); m.put(cyl(6,.3*D,zt-.28*D,n=10),None,None); m.sub(); m.cut(cyl(.45*M,L+zc,-L-1,n=12))
    if kind=='tee': m.sub(sp); m.T=Tr(0,0,zw+4); m.rev([(0,-6),(5,-6),(5,4),(4,5),(0,5)],12); m.T=m.T@Rx(90); m.sub('Вороток',(0,0,wheel*.65+14)); m.put(cyl(5,wheel*1.3,-wheel*.65,c=1,n=10)); m.sub(); m.T=None; H=zw+9
    else: w=wheel/2; q=rev([(0,zw),(5,zw),(5.5,zw+2.2),(w-6,zw+2.6),(w-4.5,zw),(w-1,zw),(w,zw+1.5),(w,zw+6.5),(w-1,zw+8),(w-4.5,zw+8),(w-6,zw+5.4),(6,zw+5.6),(5,zw+8.5),(0,zw+8.5)],36)-union([cyl(6.5,30,zw-9,n=10).translate((w+1.4,0,0)).rotate((0,0,45*i)) for i in range(8)])-cyl(6.02,8,zw-3,n=10); m.also(q,'plastic_black',cyl(wheel,8,zw,n=10),'Маховик',(0,0,62)); m.also(cyl(7,1.6,zw+8.4,c2=.5,n=6),'zinc',0,'Винт маховика',(0,0,80)); H=zw+10
    return m.done(mat,kind='valve',h=H,L=L,d=M,P=P,S=S,ports=[pr])
def drain_valve(M=22,P=None,S=None,ring=26,L=None,mat='brass'):
    """клапан сброса конденсата (с кольцом): ввёртывается в бобышку баллона снизу — z=0 её торец, +Z от баллона; наружу торчат корпус, шток и проволочное кольцо Ø ring"""
    P=P or _P(M); S=S or near(SHEX,M)-3; L=L or round(.5*M+1); m=_Mk(); k=round(.25*S+2); _into(m,M,P,L); m.hexa(S,k,0,both=True); r=max(.36*S,5.6); rc=min(4.5,r-2.2); m.rev([(0,k-.1),(r,k-.1),(r,k+4),(r-1.5,k+5.5),(rc,k+5.5),(rc,k+4.5),(0,k+4.5)],16); zs=k+16; m.sub('Шток',(0,0,24)); m.rev([(0,k+4),(2.5,k+4),(2.5,zs-6),(3.6,zs-5),(3.6,zs-.8),(2.8,zs),(0,zs)],12); m.sub(); m.cut(tf(cyl(2.6,20,-10,n=8),Tr(0,0,zs-2.9)@Rx(90))); m.cut(cyl(.45*M,L-3,-L-1,n=12)); q=torus(ring,2,n=24,m=6); R=Tr(0,0,zs-2.9+ring/2-.2)@Ry(90)@Rz(0); m.also(tf(q,R),'zinc',0,'Кольцо',(0,0,50)); m.cut(torus(ring,2.3,n=24,m=6).transform(R[:3,:4])); return m.done(mat,kind='valve',h=zs+ring-2,L=L,d=M,P=P,S=S)
def test_valve(M=16,P=None,S=None,cap=True,M2=16,L=None,mat='zinc'):
    """клапан контрольного вывода: резьба M вниз (z=0 — опора), шестигранник, штуцер M2×1,5 под манометр с защитным пластмассовым колпачком на ремешке (cap). ports=[штуцер под колпачком]"""
    P=P or _P(M); S=S or near(SHEX,max(M,M2)); L=L or round(.55*M+3); m=_Mk(); k=round(.3*S+2); _into(m,M,P,L); m.hexa(S,k,0,both=True); P2=1.5; zn=k+4; m.put(cyl(M2-1.2,4.4,k-.2,n=16)); h2=11; m.thr(M2,P2,h2,zn-.1,0); z1=zn+h2; m.cut(rev([(0,z1-7),(M2*.27,z1-7),(M2*.27,z1-.8),(M2*.33,z1+.1),(M2*.33,z1+1),(0,z1+1)],14)); m.sub('Золотник',(0,0,18),p=-1); m.put(cyl(3,6,z1-7.5,n=8),None); m.sub(); H=z1
    if cap:
        R=M2/2+2.6; H=z1+3; zc0=zn+1.2; b=rev([(0,z1+.3),(M2/2+.15,z1+.3),(M2/2+.15,zc0),(R,zc0),(R,H-1.5),(R-1.5,H),(0,H)],20)+union([cyl(1.8,H-zc0-2.5,zc0,n=6).translate((R,0,0)).rotate((0,0,30*i)) for i in range(12)]); rg=tube(M2+4,M2-1.1,1.6,k+.6,n=20); x=R+6.5; zs=k+.6; st=on('xz',ext(strip2(round_path2([(M2/2+.6,zs+.8),(x,zs+.8),(x+1.2,H+1.8),(R-4,H+1.0),(0,H+.5)],3.5),1.5),5,-2.5)); m.also(b+rg+st,'plastic_black',cyl(2*R,H-zc0,zc0,n=10)+box(x,5,H-k,(x/2,0,k),a='ccl'),'Колпачок',(0,0,40)); H+=2.6
    return m.done(mat,kind='valve',h=H,L=L,d=M,P=P,S=S,ports=[Tr(0,0,z1)])
def check_valve(M1=16,M2=None,P1=None,P2=None,S=None,H=None,into=True,mat='zinc'):
    """обратный/перепускной клапан проходной: ось Z, снизу резьба M1 (into — ввёртная, иначе под накидную гайку), корпус из двух шестигранников и бочонка со стрелкой потока (+Z), сверху резьба M2 с конусом. z=0 — нижний торец корпуса. ports=[верх] или [верх, низ]"""
    M2=M2 or M1; P1=P1 or _P(M1); P2=P2 or _P(M2); S=S or near(SHEX,max(M1,M2)+6); H=H or round(1.5*S); m=_Mk(); h1=round(.3*S+1); L=round(.6*M1+3); rb=.25*min(M1,M2); m.hexa(S,h1,0,both=True); cap=m.sub('Крышка',(0,0,30)); m.hexa(S,h1,H-h1,both=True); m.sub(); D=.9*S; m.rev([(0,h1-.1),(D/2-.8,h1-.1),(D/2-.8,h1+.8),(D/2,h1+1.6),(D/2,H-h1-3),(D/2-1,H-h1-2),(D/2-1,H-h1+.1),(0,H-h1+.1)],24); g=1.2*P2; L2=round(.55*M2+4); m.sub(cap); m.put(cyl(M2-1.45*P2,g+.2,H-.1,n=16)); m.nose(M2,P2,L2-g,H+g,rb); m.sub(); pr=[Tr(0,0,H+L2)]
    if into: _into(m,M1,P1,L)
    else: m.T=Rx(180); m.put(cyl(M1-1.45*P1,1.2*P1+.2,-.1,n=16)); m.nose(M1,P1,L-1.2*P1,1.2*P1,rb); m.T=None; pr.append(Tr(0,0,-L)@Rx(180))
    lz=H-2*h1-6; w=.16*S; c=(h1+H-h1)/2-.6; ar=ext(poly2([(-lz/2,-w*.45),(lz*.1,-w*.45),(lz*.1,-w*1.15),(lz/2,0),(lz*.1,w*1.15),(lz*.1,w*.45),(-lz/2,w*.45)]),D/2+.7); ar=tf(ar,frame((0,0,c),(1,0,0),(0,0,1)))^cyl(D+1.3,H,n=24); m.put(ar-cyl(D*.8,H,n=12),None); m.cut(cyl(2*rb,H+L+L2+2,-L-1,n=12)); return m.done(mat,kind='valve',h=H+L2,L=L,d=M1,P=P1,S=S,ports=pr)
def sensor(M=14,P=None,kind='screw',taper=False,S=None,D=None,h=None,n=1,bulb=None,L=None,mat='zinc',ins='plastic_black'):
    """датчик ввёртной (давления, температуры, включатель): резьба вниз, z=0 — опора, шестигранник S, корпус Ø D высотой h, изолятор. kind — вывод: 'screw' винтовая клемма М4 с гайкой (n штук), 'blade' ножевая 6,3 мм (n), 'plug' пластмассовый разъём с контактами (n), 'wire' провода,
    'drum' — большой завальцованный барабан Ø 62 с клеммой (датчик давления масла). bulb=(Ø,длина) — термобаллон под резьбой (ТМ100). info: pins — рамки клемм"""
    P=P or _P(M); S=S or near(SHEX,M)+(2 if kind=='drum' else 0); L=L or round(.6*M+3); m=_Mk(); k=round(.28*S+2); z=_stem(m,M,P,L,taper,S,k); drum=kind=='drum'; D=D or (62 if drum else .94*S); h=h or (28 if drum else 6); pins=[]; e0=26 if drum else 0
    if bulb: d_,l_=bulb; m.rev([(0,-L-l_),(d_/2-1.2,-L-l_),(d_/2,-L-l_+1.2),(d_/2,-L-.6),(M/2-P,-L+.1),(0,-L+.1)],14)
    if drum: m.rev([(0,z-.1),(S*.42,z-.1),(S*.42,z+3),(D/2-2.5,z+4.5),(D/2-1.2,z+5.5),(D/2-1.2,z+h*.52),(D/2,z+h*.55),(D/2,z+h*.55+4),(D/2-2,z+h*.55+5),(D/2-3,z+h*.55+5),(D/2-5,z+h),(D/2-6.5,z+h+1),(0,z+h+1)],36); m.cut(rev([(0,z+6),(D/2-3.5,z+6),(D/2-3.5,z+h*.5),(D/2-8,z+h-1),(0,z+h-1)],24),None,None); zi=z+h+1; ri=7
    else: m.rev([(0,z-.1),(D/2-1,z-.1),(D/2,z+.8),(D/2,z+h-1.2),(D/2-1.2,z+h),(0,z+h)],20); zi=z+h; ri=D*.37
    if kind in('screw','drum'):
        zt=zi+(6 if n==1 else 5); m.also(rev([(0,zi),(ri,zi),(ri,zt-1),(ri-1,zt),(0,zt)],16),ins,cyl(2*ri,zt-zi,zi,n=8),'Изолятор',(0,0,e0+10)); xs=[0] if n==1 else [ri*.52*x for x in(-1,1)]
        for x in xs:
            T4=Tr(x,0,zt); m.T=T4; w=cyl(4.05,20,-5,n=10); m.also(cyl(4,9,-.2,c=0,c2=.5,n=10),'brass',cyl(4,9,n=6),'Клемма',(0,0,e0+20)); m.also(hexp(7 if n==1 else 5.5,3,1,both=True)-w,'brass',None,'Гайка',(0,0,e0+42)); m.also(cyl(8 if n==1 else 6,.8,.1,n=12)-w,'brass',None,'Шайба',(0,0,e0+34)); m.T=None; pins.append(T4@Tr(0,0,4))
        H=zt+9
    elif kind=='blade':
        zt=zi+5; m.also(rev([(0,zi),(ri,zi),(ri,zt-1),(ri-1,zt),(0,zt)],16),ins,cyl(2*ri,zt-zi,zi,n=8),'Изолятор',(0,0,12)); xs=[0] if n==1 else [(i-(n-1)/2)*5.6 for i in range(n)]; b=[]
        for x in xs: q=on('yz',ext(poly2([(-3.15,-.5),(3.15,-.5),(3.15,8.6),(2.2,10),(-2.2,10),(-3.15,8.6)])-circ2(1.6,(0,6.2),8),.8,-.4)).translate((x,0,zt)); b.append(q); pins.append(Tr(x,0,zt+4))
        for q in b: m.also(q,'brass',0,'Контакт',(0,0,26))
        H=zt+10
    elif kind=='plug':
        n=max(2,n); w=8+5*n; d_=14; zt=zi+18; b=ext(rect2(w,d_,4),18,zi-.2)-ext(rect2(w-3,d_-3,2.6),14,zi+4.5)+rev([(0,zi-.1),(ri+1,zi-.1),(ri+1,zi+2),(ri,zi+3),(0,zi+3)],16)+rbox(6,2.2,5,.5,(0,d_/2+.8,zi+11)); ct=[box(.8,2.8,12,((i-(n-1)/2)*5,0,zi+3)) for i in range(n)]; m.also(diff(b,ct),ins,ext(rect2(w,d_),18,zi),'Колодка',(0,0,14)); [m.also(q,'brass',None,'Контакт',(0,0,36)) for q in ct]; pins=[Tr(0,0,zt)]; H=zt
    elif kind=='wire':
        n=max(1,n); zt=zi+9; m.also(rev([(0,zi),(ri,zi),(ri,zi+2),(ri*.7,zi+7),(ri*.6,zt),(0,zt)],14)-union([cyl(2.7,20,zi+5,n=6).translate(((1.5 if n>1 else 0)*math.cos(t),(1.5 if n>1 else 0)*math.sin(t),0)) for t in 2*pi*np.arange(n)/n]),'rubber',cyl(2*ri*.8,9,zi,n=8),'Уплотнитель',(0,0,14)); a=2*pi*np.arange(n)/n; o=1.5 if n>1 else 0; W=[pipe([(o*math.cos(t),o*math.sin(t),zi+5),(o*math.cos(t),o*math.sin(t),zt+14),(18+o*math.cos(t),o*math.sin(t),zt+34)],2.6,r=20,n=6) for t in a]
        for w,c in zip(W,('wire_red','wire_black','wire_blue','wire_yellow')*3): m.also(w,c,0,'Провод',(0,0,30))
        pins=[frame((18,0,zt+34),(18,0,20))]; H=zt+34
    else: raise ValueError(f"sensor: вид '{kind}'? есть screw, blade, plug, wire, drum")
    return m.done(mat,name='Корпус',split=(z+h*.53,'Крышка',(0,0,22)) if drum else None,kind='sensor',h=H,L=L,d=M,P=P,S=S,pins=pins)
def manometer(D=60,depth=30,value=.6,n=10,inlets=1,needles=None,M=12,red=.25,bezel='paint_black',mat='zinc'):
    """стрелочный прибор (манометр): z=0 — плоскость щитка, рамка и стекло сверху (+Z к глазу, 12 часов — +Y), корпус Ø D вниз на depth, сзади штуцеры М (inlets=1|2 — двухстрелочный). value — показание 0…1 (число или пара), n — делений, red — доля красной зоны. ports — задние стыки (+Z наружу, т.е. вниз)"""
    needles=needles or inlets; V=[value]*needles if np.ndim(value)==0 else list(value); V=[V[0],max(0,V[0]-.12)] if needles==2 and np.ndim(value)==0 else V; R=D/2; m=_Mk(); m.rev([(0,-depth),(R-2,-depth),(R-.6,-depth+1.4),(R-.6,0),(R-2.2,0),(R-2.2,-6),(0,-6)],36); m.cut(cyl(2*R-3.2,depth-8.2,-depth+1.2,n=24),None,None); ports=[]
    for x in([0] if inlets==1 else [-.42*R,.42*R]):
        P=_P(M); m.T=Tr(x,0,-depth)@Rx(180); m.sub('Штуцер',(0,0,22),p=-1); m.hexa(M+3,4,-.1); m.put(cyl(M-1.45*P,2.2,3.8,n=14)); m.nose(M,P,9,5.8,1.5); m.cut(cyl(3,17,0,n=8)); ports.append(m.T@Tr(0,0,14.8)); m.sub(); m.T=None
    st=[(.62*R*g,-.3*R) for g in(1,-1)]
    for x,y in st: m.sub('Шпилька',(0,0,-14),p=-1); m.put(cyl(4,9,-depth-8.9,n=8,c=.4,c2=0).translate((x,y,0)),None)
    m.sub()
    gs=cyl(2*R-4.7,1.2,.9,n=36); m.also(rev([(R-2.4,0),(R+3.2,0),(R+3.2,1.6),(R+.6,4.6),(R-2.2,4.6),(R-4.4,1.2),(R-4.4,.6),(R-2.4,.6)],40)-gs,bezel,tube(2*R+6,2*R-6,4,n=14),'Ободок',(0,0,50)); m.also(cyl(2*R-4.6,1,-5.95,n=36),'dial',cyl(2*R-4.6,1,-5.95,n=14),'Шкала',(0,0,14)); A=lambda f: math.radians(225-270*f); mk=[]
    for i in range(2*n+1): f=i/(2*n); b=i%2==0; l=(.16 if b else .09)*R; mk.append(box(l,.045*R if b else .025*R,.35,(R*.86-l/2,0,-5.05)).rotate((0,0,math.degrees(A(f)))))
    m.also(Manifold.compose(mk),'dial_mark',None,'Шкала',(0,0,14),True)
    if red: a0,a1=math.degrees(A(red)),math.degrees(A(0)); m.also(ext(sector2(1.62*R,a0,a1,1.44*R,10),.3,-5.0),'dial_needle',None,'Шкала',(0,0,14),True)
    ax=cyl(.2*R,3,-5,c=0,c2=.6,n=14)-union([ext(rect2(.6*R,.1*R),.52,-3.61+.9*j).rotate((0,0,math.degrees(A(v)))) for j,v in enumerate(V)])
    for j,v in enumerate(V): a=A(v); m.also(ext(CrossSection([[(-.22*R,-.05*R),(.74*R,-.012*R),(.74*R,.012*R),(-.22*R,.05*R)]]),.5,-3.6+.9*j).rotate((0,0,math.degrees(a))),'dial_needle' if j==0 else 'dial_mark',None,'Стрелка',(0,0,22+4*j))
    m.also(ax,'plastic_black',None,'Ось стрелки',(0,0,32)); m.also(gs,'glass',0,'Стекло',(0,0,40)); return m.done(mat,name='Корпус',kind='gauge',h=4.6,D=D,d=M,ports=ports,studs=[Tr(x,y,-depth)@Rx(180) for x,y in st])
# ───────────── тросы и тяги ─────────────
def _rope(P,D,tmax=5000,lay=None):
    """витой трос вдоль P: сечение-звёздочка из 6 прядей с закруткой"""
    P=np.asarray(P,float); L=path_len(P); n=12; lay=lay or 6.5*D; k=max(4,int(8*L/lay)); K=max(4,int(tmax/(2*n)))
    if k>K: k=K; lay=max(lay,6*L/k)
    k=max(k,len(P)-1); Q=_even(P,k); s=np.linspace(0,L,k+1); return _tubemesh(Q,D/2,None,n,mod=np.tile([0,-.13*D],6)[None,:],tw=2*pi*s/lay,what='трос')
def wire_rope(path,D=5,r=None,loops=(False,False),lay=None,tmax=5000,mat='steel'):
    """голый стальной трос Ø D (6 прядей) по трассе; loops — петли-огоны с обжимной втулкой на концах (начало/конец; петля строится вокруг точки конца трассы). info: ends, path, L"""
    P=_path(path,r,4*D); Nt=SM(mat,'Трос'); B=[]; px=[]; T=end_frames(P); s=[0,0]; R=max(8,1.6*D); lo=[]
    for i,q in enumerate(loops):
        if q: a=np.radians(np.linspace(-150,150,13)); N=T[i]; pts=[(0,.52*D,4.2*R),(0,.55*D,2.4*R)]+[(0,-R*math.sin(t),-R*math.cos(t)) for t in a]+[(0,-.55*D,2.4*R),(0,-.52*D,4.2*R)]; B.append((tf(_rope(fillet(pts,R),D,1500),N),SM(mat,'Трос',(0,0,0),Nt.gid))); sl=rev([(0,2.7*R),(1.25*D,2.7*R),(1.4*D,2.7*R+1),(1.4*D,4.3*R-1),(1.25*D,4.3*R),(0,4.3*R)],14); px+=[B[-1][0],tf(sl,N)]; sl=sl-ext(slot2(2.1*D,1.02*D,90),2*R,2.6*R); B.append((tf(sl,N),SM('alu','Втулка обжимная',N[:3,2]*(1.6*R+12)))); s[i]=3.6*R; lo+=[(tf(cyl(2.8*D,1.6*R,2.7*R,n=8),N),'alu'),(tf(torus(2*R,D,n=10,m=4).rotate((0,90,0)),N),mat)]
    Q=_trim(P,*s); B=_fin([(_rope(Q,D,tmax,lay),Nt)]+B); lo=[(_tubemesh(_thin(Q,D),D/2,None,5),mat)]+lo; return FPart(B,mat,low=lo,proxy=union([_tubemesh(_thin(Q,.2),D*.46,None,8)]+px),kind='rope',ends=T,path=_route(P),L=path_len(P),D=D)
def _cable_end(k,q,dw):
    """наконечник троса в рамке конца: начало — ось пальца/центр бочонка/торец резьбы, +Z вдоль троса; → (сборщик, где начинается трос)"""
    m=_Mk(); d=q.get('d'); r=dw/2; z=0
    if k=='eye': d=d or 6; R=d*.5+max(2.5,.35*d); t=max(2.5,1.2*dw); e=on('yz',ext(CrossSection.batch_hull([circ2(2*R),rect2(2.6*dw+1.5,3,0,(0,R+4))]),t,-t/2)); m.put(e,e); m.T=None; m.cut(tf(cyl(d,30,-15,n=14),Ry(90))); z=R+3
    elif k=='barrel': d=d or 3.2*dw+1.5; w=q.get('w',1.5*d); b=tf(cyl(d,w,-w/2,c=.4,n=14),Ry(90)); m.put(b,b); return m,0
    elif k=='ball': d=d or 3*dw+1; m.put(ball(d,n=14),ball(d,n=8)); z=d*.35; m.rev([(0,z-.4),(r+1.0,z-.4),(r+1.0,z+2*dw),(0,z+2*dw)],10); m.cut(cyl(2*_ci(r+.02,8),2*dw+2,z,n=8),None,None); return m,z
    elif k=='thread':
        M=d or 6; l=q.get('L',25); P=near(fast.PITCH,M); m.thr(M,P,l,0,None,0); z=l-.1
        if q.get('nuts',True):
            for c,e in((.45,M+12),(.45+.62*M/l,.5*M+6)): m.sub('Гайка',(0,0,-l*c-e),own=[_hole(M,-1,l+1)]); m.put(hexp(near(fast.HEX,M)[0],.5*M,l*c,both=True),None); m.sub()
    elif k=='fork': f=rod_end('fork',d=d or 6,M=q.get('M') or max(5,(d or 6)*.9),blind=True); m.put(f.bodies[0][0],f.low[0][0]); z=f.info['Lz']-.5
    elif k=='hook': d=d or 7; Q=[(0,d*.62*math.sin(t),-d*.62*math.cos(t)) for t in np.radians(np.linspace(-170,40,9))]+[(0,.3,d*1.4),(0,0,d*2.2)]; b=_tubemesh(Q,max(1.1,.75*dw),None,8); m.put(b,b); z=2*d
    else: raise ValueError(f"cable: вид конца '{k}'? есть eye, barrel, ball, thread, fork, hook, None")
    R=r+max(1.1,.55*dw); l=5*dw+5; m.rev([(0,z-.3),(R-.4,z-.3),(R,z+.3),(R,z+l-.8),(r+.4,z+l),(0,z+l)],12); m.cut(cyl(2*_ci(r+.02,8),1.3,z+l-1,n=8),None,None); return m,z+l-1
def cable(path,D=6,dw=1.8,bare=35,ends=('eye','thread'),stops='cap',r=None,mat='plastic_black',hw='zinc'):
    """трос (тяга Боудена) в оболочке Ø D: path — полная трасса троса между опорными точками наконечников; bare — вылет голого троса у концов до оболочки (число или пара). ends: 'eye' проушина (палец вдоль X рамки, d=Ø), 'barrel' бочонок, 'ball' шарик, 'thread' резьба с 2 гайками (d=М, L), 'fork' вилка, 'hook' крючок, None; ('eye',{'d':8}).
    stops — упоры оболочки: 'cap' колпачок, 'screw' регулировочная втулка с двумя гайками, None (пара — разные). bare=None — трос без оболочки. info: ends, stops (рамки торцов оболочки), path, L"""
    P=_path(path,r,12*D); T=end_frames(P); hwb=[];hwl=[];z=[0,0]
    for i,(k,q) in enumerate(_ends(ends)):
        if k!='plain': m,z[i]=_cable_end(k,q,dw); hwb+=_tb([(b,SM(x,x.sub,x.ex+(0,0,-26),x.gid)) for b,x in m.pieces(hw,'Наконечник')],T[i]); hwl.append(tf(union(m.lb),T[i]))
    W=_trim(P,*[max(0,x) for x in z]); lo=[]; st=[]; rope=lambda Q,m: _rope(Q,dw,m) if dw>=1.2 else _tubemesh(Q,dw/2,None,6); B=[]
    if bare is None: B=[(rope(W,3000),SM('steel','Трос'))]
    else:
        b0,b1=(bare,bare) if np.ndim(bare)==0 else bare; S=_trim(P,b0,b1); L_=path_len(P); w0,w1=max(0,z[0]),max(0,z[1]); cs=[]
        if b0>w0+1: cs.append(rope(_trim(P,w0,L_-b0-3),900))
        if b1>w1+1: cs.append(rope(_trim(P,L_-b1-3,w1),900))
        cs.append(_tubemesh(_trim(P,b0+3.05,b1+3.05),dw*.46,None,6)); sd=_side(P)*(4*D+8); B=[(_tubemesh(S,D/2,dw/2+.25,_nc(D)+2),SM(mat,'Оболочка',sd)),(Manifold.compose(cs),SM('steel','Трос'))]; lo.append((_tubemesh(_thin(S,D),D/2,None,6),mat)); F=end_frames(S); st=F; nh=len(hwb); e=stops if isinstance(stops,(tuple,list)) else (stops,stops)
        for f,x in zip(F,e):
            m=_Mk(); R=D/2+.7; c=dw/2+.4; nm='Колпачок оболочки'
            if x=='cap': m.rev([(c,-1.5),(R-1.2,-1.5),(R,-.3),(R,10),(R-.5,10.8),(D/2,10.8),(D/2,0),(c,0)],14)
            elif x=='screw':
                nm='Втулка регулировочная'; M=round(D+2); P_=1.0; L=5*D; m.thr(M,P_,L,-L+4,.8,0); m.rev([(0,3.9),(R+1,3.9),(R+1,14),(R+.3,14.8),(0,14.8)],14); 
                for s,e in((.42,.45*M+6),(.42-.55*M/L,.9*M+12)): m.sub('Гайка',(0,0,-L+L*s-e),own=[_hole(M,-L,5)]); m.put(hexp(M+3,.45*M,-L*s,both=True),None); m.sub()
                m.cut(cyl(2*c,L+3,-L+3,n=8)); m.cut(cyl(2*_ci(D/2,14),22,0,n=14))
            elif x is None: continue
            else: raise ValueError(f"cable: упор '{x}'? есть cap, screw, None")
            hwb+=_tb([(b,SM(q,q.sub,q.ex+(0,0,-20),q.gid)) for b,q in m.pieces(hw,nm)],f); hwb=[(b,SM(q,q.sub,q.ex+sd,q.gid) if j>=nh else q) for j,(b,q) in enumerate(hwb)]; nh=len(hwb); hwl.append(tf(union(m.lb),f))
    if hwb: B+=hwb; lo.append((union(hwl),hw))
    lo.append((_tubemesh(_thin(W,1.5*D),dw/2,None,4),'steel')); pr=union([_tubemesh(_thin(W,.3),dw*.46,None,8)]+([_tubemesh(_thin(S,.3),D/2-.02,None,10)] if bare is not None else [])+[b for b,_ in hwb]); return FPart(_fin(B),mat,low=lo,proxy=pr,kind='cable',ends=T,stops=st,path=_route(P),L=path_len(P),D=D)
def _nk(m,R,w,h,d):
    """переход от кольца ушка (радиус R, ширина w вдоль X) к круглому хвостовику радиуса h; возвращает высоту его конца"""
    z0=.78*R; z1=R+max(1.5,.12*d); y=math.sqrt(max(1,R*R-z0*z0)); b=hull(box(w-.8,2*min(y,h),.4,(0,0,z0)),cyl(2*h,.4,z1-.4,n=20)); m.put(b,b); return z1
def rod_end(kind='fork',d=10,M=None,L=None,male=0,boot=True,blind=False,mat='zinc'):
    """наконечник тяги: начало — на оси пальца (палец/ось отверстия вдоль X), тяга уходит в +Z. 'fork' вилка под палец Ø d, 'eye' проушина Ø d, 'joint' ушко со сферическим вкладышем, 'ball' шаровой шарнир с конусным пальцем (резьба М d) вдоль +X и резиновым чехлом.
    M — резьба под тягу (внутренняя; male=длина — наружная резьба вместо неё), L — от оси до торца. info: Lz, rod — рамка торца (Z вдоль тяги, сюда же контргайка), pin — рамка пальца, w — ширина в месте пальца"""
    M=M or {'ball':1.2*d}.get(kind,d); P=near(fast.PITCH,M) if M<20 else 1.5; m=_Mk(); X=I()@Ry(90); w=0; nm='Проушина'; nx=[]; h=max(1.62*M,M+5)/2; ex=[]
    if kind=='fork': g=1.12*d; c=.42*d+1; w=g+2*c; R=1.08*d; Lb=2.75*d; b=on('yz',ext(CrossSection.batch_hull([circ2(2*R),rect2(2*R,1,0,(0,Lb-.5))]),w,-w/2)); b=b^rev([(0,-2*R),(4*R,-2*R),(4*R,Lb-.35*R),(1.02*max(R,w/2),Lb+.001),(0,Lb+.001)],24); s=box(g,5*R,3*R+1.75*d-g/2,(0,0,-3*R))+tf(cyl(g,5*R,-2.5*R,n=16),Tr(0,0,1.75*d-g/2)@Rx(90)); m.put(b,b); m.cut(s,s); m.cut(tf(cyl(d+.2,2*w,-w,n=16),X)); z=Lb; h=min(h,R*1.0)
    elif kind=='eye': w=1.25*d; R=1.05*d+1; b=tf(cyl(2*R,w,-w/2,c=.06*d,n=24),X); m.put(b,tf(cyl(2*R,w,-w/2,n=12),X)); m.cut(tf(cyl(1.36*d,2*w,-w,n=18),X)); nx=[('Втулка',(1.3*w+8,0,0))]; ex=[(tf(tube(1.36*d,d,w+.6,-w/2-.3,n=18),X),'bronze')]; z=_nk(m,R,w,h,d)
    elif kind=='joint': w=.95*d; R=1.3*d+1; rb=.88*d; nx=[('Вкладыш сферический',(1.2*w+10,0,0))]; b=tf(cyl(2*R,w*.86,-w*.43,c=.05*d,n=26),X); m.put(b,tf(cyl(2*R,w*.86,-w*.43,n=12),X)); m.cut(ball(2*rb,n=24)); ex=[((ball(2*rb-.1,n=24)^tf(cyl(3*rb,1.16*w,-.58*w,n=24),X))-tf(cyl(d,3*w,-1.5*w,n=16),X),'steel_bright')]; z=_nk(m,R,w*.86,h,d)
    elif kind=='ball':
        nm='Корпус шарнира'; nx=[('Палец шаровой',(1.6*d+10,0,0)),('Чехол',(5.4*d+22,0,0))]; R=1.2*d+2; w=1.9*d; b0=[(0,-w*.52),(R*.72,-w*.52),(R*.78,-w*.44),(R*.95,-w*.44),(R,-w*.38),(R,w*.18),(R*.72,w*.42),(R*.6,w*.46),(0,w*.46)]; m.T=X; m.rev(b0,24); m.T=None; z=R*.8; q=_Mk(); q.T=X; t0=w*.4; t1=t0+.75*d; t2=t1+1.35*d; t3=t2+1.35*d; q.rev([(0,t0),(.55*d,t0),(.55*d,t1),(.66*d,t1+.05*d),(.53*d,t2),(0,t2)],16); q.thr(d,near(fast.PITCH,d) if d<14 else 1.5,t3-t2+.1,t2-.1,0); q.cut(tf(cyl(max(2,.2*d),3*d,-1.5*d,n=8),Tr(0,0,t3-.38*d)@Rx(90))); m.cut(tf(cyl(1.1*d+.02,w,t0,n=16),X),None,None); ex=[(q.solid(),'steel',union(q.lb))]; m.px=True
        if boot: ex.append((tf(rev([(.56*d,t0+.1),(R*.8,t0+.1),(R*.86,t0+.25*d),(.9*d,t1-.05*d),(.78*d,t1+.12*d),(.67*d,t1+.12*d),(.56*d,t1)],20),X),'rubber'))
    else: raise ValueError(f"rod_end: вид '{kind}'? есть fork, eye, joint, ball")
    if male: Lz=L or z+.35*M+2; z_=z*.5 if kind=='ball' else z-.3; m.rev([(0,z_),(h*1.02,z_),(h*1.02,Lz-1.5),(M/2-.6*P,Lz),(0,Lz)],20); m.thr(M,P,male+.2,Lz-.2,0)
    else:
        Lz=L or (z+1.35*M+2); z_=z*.4 if kind=='ball' else z-.3; m.rev([(0,z_),(h,z_),(h,Lz-1),(h-1,Lz),(0,Lz)],20)
        if not blind: hh=min(1.5*M,Lz-(z*.98 if kind=='ball' else .72*R+2 if kind!='fork' else 1.8*d)); m.tap(M,P,hh+1,Lz-hh); m.cut(rev([(0,Lz-.6*P),(M/2-.6*P,Lz-.6*P),(M/2+.3,Lz+.01),(0,Lz+.01)],16))
    if kind in('eye','joint'): m.cut(tf(cyl((1.36 if kind=='eye' else 1.6)*d,2*w,-w,n=18),X),None) if kind=='eye' else m.cut(ball(2*rb,n=24))
    if kind=='ball' and boot: ex[1]=(ex[1][0]-m.solid(),'rubber',ex[1][0])      # чехол надет на корпус
    for x,(n,e) in zip(ex,nx): m.also(x[0],x[1],x[2] if len(x)>2 else 0,n,e)
    return m.done(mat,name=nm,kind='rod_end',h=Lz,Lz=Lz,w=w,d=d,M=M,P=P,rod=Tr(0,0,Lz),pin=X)
def tie_rod(path,D=12,ends='fork',d=None,M=None,r=None,axis=None,nuts=True,tube_=0,mat='zinc',hw='zinc',**kw):
    """тяга по точкам path (от оси пальца до оси пальца; [p0,p1] или с изгибами радиуса r): стержень Ø D (tube_ — канал, если труба) с наконечниками rod_end и контргайками. ends: 'fork','eye','joint','ball', None — просто срез; пара — разные; ('fork',{'d':10,'M':10}).
    axis — направление осей пальцев (вектор или пара). info: ends — рамки осей пальцев (Z вдоль тяги, X вдоль пальца), path, L"""
    P=_path(path,r,2.5*D); E=_ends(ends); ax=(axis,axis) if axis is None or np.ndim(axis[0])==0 else axis; T=[frame(P[0],P[1]-P[0],ax[0]),frame(P[-1],P[-2]-P[-1],ax[1])]; lo=[];pr=[]; z=[0,0]; B=[]; rod=[]; hs=[]; N=SM(mat,'Тяга')
    for i,(k,q) in enumerate(E):
        if k=='plain': continue
        q={**kw,**q}; d_=q.pop('d',None) or d or max(6,.8*D); M_=q.pop('M',None) or M or min(D,max(5,round(D*.95))); e=rod_end(k,d_,M_,mat=hw,**{'blind':True,**q}); f=T[i]; L=e.info['Lz']; Pt=e.info['P']; e=e.tf(f)
        lo+=e.low; pr.append(e.solid()); m=_Mk(); m.T=f; lt=1.9*M_+2; ml=q.get('male',0); eb=_in(e,'Наконечник',-f[:3,2]*((ml or 1.5*M_)+16))
        if ml and D>M_+1.6: hs.append(tf(_hole(M_,L-.1,L+ml+1),f))                       # резьба наконечника сидит в трубе тяги
        elif not ml and q.get('blind',True): eb[0]=(eb[0][0]-tf(_hole(M_,L-.9*M_-.1,L+1),f),eb[0][1])      # гнездо под резьбу тяги
        B+=eb
        if not q.get('male'): m.thr(M_,Pt,lt+.9*M_,L-.9*M_,0,0); z[i]=L+lt-.6; m.rev([(0,L+lt-1.2),(M_/2-.5*Pt,L+lt-1.2),(D/2,L+lt+.4),(0,L+lt+.4)],16) if D>M_ else None
        else: z[i]=L+2
        if nuts and not q.get('male'): m.sub('Контргайка',(0,0,-1.5*M_-6),own=[_hole(M_,L-1,L+M_)]); m.hexa(near(fast.HEX,M_)[0],.5*M_,L+.1,both=True); m.sub()
        if m.b: w=m.pieces(mat,'Тяга'); rod.append(w[0][0]); B+=w[1:]; lo.append((union(m.lb),mat)); pr.append(diff(union(m.pb),m.pc))
    Q=_trim(P,*z); s=_tubemesh(Q,D/2,tube_/2 if tube_ else None,_nc(D)+2); B=[(diff(union([s]+rod),hs) if hs else union([s]+rod),N)]+B; lo.append((_tubemesh(_thin(Q,.3*D),D/2,None,6),mat)); pr.append(s); return FPart(_fin(B),mat,low=lo,proxy=union(pr),kind='rod',ends=T,path=_route(P),L=path_len(P),D=D)
