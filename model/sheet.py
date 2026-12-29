"""sheet.py — листовой металл, рама и кузов, остекление, уплотнители.   from sheet import *   (core уже внутри; мм, градусы)
СОГЛАШЕНИЯ
 • Профили: длина вдоль +X от x=0, сечение в осях (y,z), низ z=0. Вместо длины L можно дать траекторию [(x,y,z),…]; ось z сечения смотрит на up.
 • Панели, крышки, стёкла: лежат в XY по центру, толщина z=0..t, лицо — +Z; борт уходит вниз (−Z), выштамповка с плюсом — вверх.
 • Контур: (w,h,r) — прямоугольник со скруглением; вместо w можно дать CrossSection или список точек [(x,y),…], тогда h не нужен.
 • Отверстия holes=[…]: (x,y,d) круг | (x,y,L,W[,a]) паз | ('rect',x,y,w,h[,r[,a]]) окно | ('hex',x,y,S) | ('sq',x,y,S) | ('cs',x,y,d,D) потай | ('cb',x,y,d,D,глуб) цековка
   | ('flg',x,y,d[,h]) с отбортовкой внутрь | CrossSection.  У профилей впереди можно назвать стенку: ('top',x,y,d), ('web',x,z,d) …
 • Рамки отверстий (начало на поверхности, +Z наружу) едут вместе с деталью при .tf()/.mirror()/гибке: info['at'] — лицо листа (у профилей и кронштейнов — наружная грань стенки), info['at2'] — изнанка.
   Проще всего frames(p,'+z') — рамки, смотрящие в нужную сторону: F.bolt_up(frames(q,'+z'),grip=…,top=…,bottom=…)
ОГЛАВЛЕНИЕ
 контуры     shape2 ring2 window_path trapeze_path fillet2 inset arc_path arc3 ring_path resample
 отверстия   row rim (раскладка по линии и по контуру) | frames (рамки под крепёж) | cut fuse (вычесть / приварить с сохранением рамок)
 сечения     sec_channel sec_angle sec_hat sec_zed sec_c sec_rtube sec_tube sec_flat sec_tbar sec_bent | profile(имя | код каталога), словари PROFILES и CODES
 профили     bar channel angle hat zed cprofile rtube flat_bar tbar bent | molding drip trim end_cap
 изгиб       fold wrap bend_x bend_y bend_cyl bulge warp_to surf | на поверхность кузова: on_body body_f nb
 листы       plate contour_body flanged lid beaded press bead_line bead_path bead_rect bead_ring bead_area curved_panel corrugated
 проёмы      louvers louvers_on grille
 крепления   gusset (= gusset_plate) bracket bracket_L bracket_U bracket_Z bracket_hat strap
 петли,замки hinge lock_cam latch lock_door striker keyhole2 escutcheon stay stay_gas buffer
 ручки       handle_bow handle_strap handle_cap handle_door handle_lever
 остекление  glass glazing seal_frame
 салон       ribbed_mat plywood insulation
 сварка      weld_bead weld_ring spot_welds
СОСТАВ: петли, замки, упоры, ручки, буфера, остекление и кронштейны с приварными рёбрами приходят с именами частей (core.SM: «Карта», «Ось», «Корпус», «Личинка», «Ригель»…); cut, fuse, fold, warp_to имена сохраняют. bodies[0] — основное тело."""
import math
from collections import namedtuple
from core import *
from core import _T
_A=np.asarray
# ───────────── 0. деталь с рамками отверстий ─────────────
def _rh(M):
    if np.linalg.det(M[:3,:3])<0: M=M.copy(); M[:3,0]*=-1
    return M
def _frs(v): return [v] if isinstance(v,np.ndarray) and v.shape==(4,4) else [_A(a,float) for a in v if np.shape(a)==(4,4)] if isinstance(v,(list,tuple)) else []
def _mvi(v,T):
    """значение из info после переноса: матрицы 4×4 и списки матриц едут вместе с телом"""
    if isinstance(v,np.ndarray): return _rh(T@v) if v.shape==(4,4) else v
    return [_rh(T@_A(a,float)) for a in v] if isinstance(v,(list,tuple)) and len(v) and all(np.shape(a)==(4,4) for a in v) else v
class SPart(Part):
    """Part, у которого рамки в info (at, at2 — отверстия, и любые другие матрицы 4×4) едут вместе с деталью при .tf()/.mirror(); при + списки at/at2 складываются"""
    __slots__=()
    def tf(s,T): q=Part.tf(s,T); q.__class__=SPart; T=_A(T,float); q.info={k:_mvi(v,T) for k,v in q.info.items()}; return q
    def __add__(s,o):
        q=Part.__add__(s,o); q.__class__=SPart; i=getattr(o,'info',{})
        for k in('at','at2'):
            if k in s.info or k in i: q.info[k]=_frs(s.info.get(k))+_frs(i.get(k))
        return q
    def __radd__(s,o): return s if isinstance(o,int) else _mk(o,o.bodies,o.low,o.proxy)+s if isinstance(o,Part) else _mk(as_part(o),as_part(o).bodies)+s      # Part+SPart, sum([…])
def _mk(p,bodies,low=None,proxy=None,info=None):
    """собрать SPart; p — деталь, у которой взять info (если info не дано)"""
    for b,m in bodies:
        if m not in MATS: raise ValueError(f'нет материала «{m}»; есть: {", ".join(MATS)}')
    if not bodies: raise ValueError('пустая деталь')
    q=SPart.__new__(SPart); q.bodies=list(bodies); q.low=low or None; q.proxy=proxy; q.info=dict(p.info if info is None else info); return q
def _flat(L): return [t for x in L for t in (x if isinstance(x,(list,tuple)) else [x]) if t is not None]
def cut(p,*tools):
    """вычесть тела-инструменты (Manifold или списки) из всех тел детали; материалы, рамки и info сохраняются"""
    T=_flat(tools); T=[t.solid() if isinstance(t,Part) else t for t in T]
    if not isinstance(p,Part): return diff(p,T)
    B=[(diff(b,T),m) for b,m in p.bodies]; return _mk(p,[(b,m) for b,m in B if not b.is_empty()],p.low,p.proxy)
def fuse(p,*adds):
    """приварить тела (Manifold или списки) к первому телу детали → новая деталь. Привариваемое сливается с этим телом и отдельно не снимается; если это самостоятельная вещь (косынка, усилитель, гайка) — собирайте через asm"""
    A=[t.solid() if isinstance(t,Part) else t for t in _flat(adds)]
    if not isinstance(p,Part): return union(p,A)
    return _mk(p,[(union(p.bodies[0][0],A),p.bodies[0][1])]+p.bodies[1:],None if p.low is None else p.low+[(a,p.bodies[0][1]) for a in A],None if p.proxy is None else union(p.proxy,A))
_DIR=dict(x=(1,0,0),y=(0,1,0),z=(0,0,1))
def frames(p,dir='+z',i=None,tol=45):
    """рамки отверстий детали, смотрящие в сторону dir ('+z', '-y', … или вектор): у сквозного отверстия берётся та грань, что обращена к dir; отверстия поперёк dir пропускаются. i — номер или номера отверстий (с нуля, порядок info['at']).
    F.bolt_up(frames(q,'+z'), grip=пакет, top=[…], bottom=[…]) — головка болта со стороны dir"""
    d=_A(_DIR[dir[-1]],float)*(-1 if dir[0]=='-' else 1) if isinstance(dir,str) else _A(dir,float); d=d/np.linalg.norm(d); A,B=_frs(p.info.get('at')),_frs(p.info.get('at2'))
    C=[[a,b] for a,b in zip(A,B)] if len(A)==len(B) else [[a] for a in A+B]; C=C if i is None else [C[k] for k in np.atleast_1d(i)]; C=[max(c,key=lambda a:float(a[:3,2]@d)) for c in C]; return [a for a in C if float(a[:3,2]@d)>math.cos(math.radians(tol))]
# ───────────── 1. контуры ─────────────
def _area(P): return .5*float(np.sum(P[:,0]*np.roll(P[:,1],-1)-np.roll(P[:,0],-1)*P[:,1]))
def _ccw(P): return P if _area(P)>=0 else P[::-1]
def _nseg(r,a):
    """число хорд дуги радиуса r на угол a°"""
    return max(1 if abs(a)<14 else 2,int(round(abs(a)/max(5.,min(30.,480/seg(max(r,.5)))))))
def fillet2(pts,r=0,closed=True,k=None):
    """скруглить углы плоской ломаной или контура: r — радиус или список радиусов по вершинам, k — хорд на 90° (сам подберёт). Возвращает массив точек (n,2)"""
    P=_A(pts,float)[:,:2]; n=len(P); R=np.broadcast_to(_A(r,float),(n,)); E=np.roll(P,-1,0)-P; L=np.maximum(np.hypot(*E.T),1e-9); D=E/L[:,None]; T=np.zeros(n); A=np.zeros(n)
    for i in range(n):
        if R[i]<=0 or (not closed and i in(0,n-1)): continue
        A[i]=math.atan2(D[i-1,0]*D[i,1]-D[i-1,1]*D[i,0],float(D[i-1]@D[i]))
        if 1e-3<abs(A[i])<3.1: T[i]=R[i]*math.tan(abs(A[i])/2)
    for i in range(n if closed else n-1):
        j=(i+1)%n; s=T[i]+T[j]
        if s>L[i]*.9995: g=L[i]*.9995/s; T[i]*=g; T[j]*=g
    out=[]
    for i in range(n):
        if T[i]<1e-6: out.append(P[i][None]); continue
        a=A[i]; q=T[i]/math.tan(abs(a)/2); d=D[i-1]; nl=np.array([-d[1],d[0]])*(1 if a>0 else -1); c=P[i]-d*T[i]+nl*q; m=_nseg(q,math.degrees(a)) if k is None else max(1,round(k*abs(a)/(pi/2))); w=np.linspace(0,a,m+1); e=-nl
        out.append(c+q*np.stack([e[0]*np.cos(w)-e[1]*np.sin(w),e[0]*np.sin(w)+e[1]*np.cos(w)],1))
    Q=np.vstack(out); keep=np.linalg.norm(Q-np.roll(Q,1,0),axis=1)>1e-6
    if not closed: keep[0]=True
    return Q[keep]
def window_path(w,h,r=60):
    """контур окна w×h по центру, углы r (число или [лев.низ, прав.низ, прав.верх, лев.верх]) → точки (n,2) против часовой стрелки"""
    return fillet2([(-w/2,-h/2),(w/2,-h/2),(w/2,h/2),(-w/2,h/2)],r)
def trapeze_path(w0,w1,h,r=60,dx=0):
    """трапециевидный контур: низ w0, верх w1, высота h, dx — сдвиг середины верха; r — как в window_path. Точки (n,2) против часовой"""
    return fillet2([(-w0/2,-h/2),(w0/2,-h/2),(dx+w1/2,h/2),(dx-w1/2,h/2)],r)
def shape2(w,h=None,r=0):
    """контур → CrossSection: (w,h,r) прямоугольник по центру (можно одной тройкой); (d) круг; CrossSection как есть; список точек — многоугольник с углами r (число/список)"""
    if isinstance(w,CrossSection): return w
    if np.ndim(w)==1: return shape2(*w)
    if np.ndim(w)==0:
        if h is None: return circ2(w)
        return CrossSection.square((float(w),float(h)),True) if np.ndim(r)==0 and r<=0 else CrossSection([window_path(w,h,r)])
    return CrossSection([_ccw(fillet2(w,r))],FillRule.NonZero)
def ring2(w,h=None,r=0):
    """то же, что shape2, но в виде точек (n,2) наружного контура против часовой стрелки"""
    if isinstance(w,CrossSection): return _ccw(max(w.to_polygons(),key=lambda p:abs(_area(p))))
    if np.ndim(w)==1: return ring2(*w)
    if np.ndim(w)==0: return ring2(circ2(w)) if h is None else window_path(w,h,r)
    return _ccw(fillet2(w,r))
def _offp(P,d):
    """сместить замкнутый контур (против часовой) наружу на d без изменения числа точек; вывернутые дуги стягиваются в угол"""
    P=_A(P,float)
    if d==0: return P.copy()
    n=len(P); E=np.roll(P,-1,0)-P; L=np.maximum(np.linalg.norm(E,axis=1),1e-12); E=E/L[:,None]; N=np.stack([E[:,1],-E[:,0]],1); m=N+np.roll(N,1,0); q=np.maximum((m*m).sum(1),.25); Q=P+2*d*m/q[:,None]
    for _ in range(6):
        G=np.roll(Q,-1,0)-Q; bad=(G*E).sum(1)<-1e-9*L
        if not bad.any() or bad.all(): break
        s=int(np.flatnonzero(~bad)[0]); i=0
        while i<n:
            a=(s+i)%n
            if not bad[a]: i+=1; continue
            k=0
            while bad[(a+k)%n] and k<n: k+=1
            p,q_=(a-1)%n,(a+k)%n; A,B=P[p]+N[p]*d,P[q_]+N[q_]*d; den=E[p,0]*E[q_,1]-E[p,1]*E[q_,0]
            X=A+E[p]*(((B-A)[0]*E[q_,1]-(B-A)[1]*E[q_,0])/den) if abs(den)>1e-6 else (Q[a]+Q[q_])/2
            for j in range(k+1): Q[(a+j)%n]=X
            i+=k
    return Q
def inset(path,d):
    """контур внутрь на d (минус — наружу), число и порядок точек сохраняются: край стекла из проёма, линия винтов по кромке и т.п."""
    return _offp(ring2(path),-d)
def arc_path(p0,p1,sag,up=(0,0,1),n=None):
    """дуга по хорде p0–p1 и стрелке sag (в сторону up; минус — обратно): дуги крыши, бамперы. Точки (n,3)"""
    a,b=_A(p0,float),_A(p1,float); c=np.linalg.norm(b-a)
    if abs(sag)<1e-6: return np.array([a,b])
    x=(b-a)/c; u=_A(up,float); u=unit(u-x*(u@x))*(1 if sag>0 else -1); s=abs(sag); R=(c*c/4+s*s)/(2*s); w=4*math.atan2(2*s,c); o=(a+b)/2+u*(s-R)
    t=np.linspace(-w/2,w/2,(n or max(3,_nseg(R,math.degrees(w))))+1); return o+R*(np.sin(t)[:,None]*x+np.cos(t)[:,None]*u)
def arc3(c,R,a0,a1,plane='xz',n=None):
    """дуга окружности R с центром c от a0° до a1° в плоскости 'xy' | 'xz' | 'yz' (угол от первой оси ко второй): арки колёс, гибы. Точки (n,3)"""
    i,j=['xyz'.index(k) for k in plane]; t=np.radians(np.linspace(a0,a1,(n or max(2,_nseg(R,a1-a0)))+1)); P=np.tile(_A(c,float),(len(t),1)); P[:,i]+=R*np.cos(t); P[:,j]+=R*np.sin(t); return P
def ring_path(D,z=0,n=None):
    """окружность Ø D на высоте z как замкнутая траектория (n,3) — для кольцевых швов и уплотнителей (closed=True)"""
    return arc3((0,0,z),D/2,0,360,'xy',n or max(8,seg(D/2)))[:-1]
def resample(path,step,closed=False):
    """переразбить ломаную с шагом ≈step (по длине)"""
    P=_A(path,float); P=np.vstack([P,P[:1]]) if closed else P; s=np.r_[0,np.cumsum(np.linalg.norm(np.diff(P,axis=0),axis=1))]; n=max(1,int(round(s[-1]/step))); t=np.linspace(0,s[-1],n+1); Q=np.stack([np.interp(t,s,P[:,k]) for k in range(P.shape[1])],1); return Q[:-1] if closed else Q
# ───────────── 2. отверстия ─────────────
_KIND=('rect','hex','sq','cs','cb','flg')
def _hole(h):
    """разобрать описание → (стенка|None, вид, числа|CrossSection)"""
    if isinstance(h,CrossSection): return None,'2d',h
    q=list(h); wall=kind=None
    while q and isinstance(q[0],str):
        s=q.pop(0)
        if s in _KIND: kind=s
        else: wall=s
    if q and isinstance(q[0],CrossSection): return wall,'2d',q[0]
    if kind is None: kind={3:'o',4:'slot',5:'slot'}.get(len(q))
    need={'rect':4,'hex':3,'sq':3,'cs':4,'cb':5,'flg':3}.get(kind,3)
    if kind is None or len(q)<need: raise ValueError(f'отверстие {h}: ожидается (x,y,d) | (x,y,L,W[,a]) | (\'rect\',x,y,w,h[,r[,a]]) | (\'cs\',x,y,d,D) | (\'cb\',x,y,d,D,глуб) | (\'flg\',x,y,d[,h]) | (\'hex\',x,y,S)')
    return wall,kind,[float(v) for v in q]
def _h2(k,p,t=2):
    """сквозной контур отверстия в плоскости детали (t — толщина листа, нужна отбортовке)"""
    if k=='2d': return p
    if k in('o','cs','cb'): return circ2(p[2],p[:2])
    if k=='flg': return circ2(p[2]+4*t-.02,p[:2])
    if k=='slot': return slot2(p[2],p[3],p[4] if len(p)>4 else 0,p[:2])
    if k=='rect': return shape2(p[2],p[3],p[4] if len(p)>4 else 0).rotate(p[5] if len(p)>5 else 0).translate((p[0],p[1]))
    return ngon2(6 if k=='hex' else 4,p[2],0 if k=='hex' else 45).translate((p[0],p[1]))
def _h3(k,p,t):
    """(вычесть, прибавить) по оси отверстия: z=0 — наружная поверхность листа толщиной t, +Z наружу"""
    if k=='cs': d=p[3]; return rev([(0,-d/2),(d/2,0),(d/2,50),(0,50)],n=max(12,seg(d/2))),None
    if k=='cb': return cyl(p[3],1000,-p[4]),None
    if k=='flg':
        d=p[2]; hf=p[3] if len(p)>3 else max(2.6*t,.14*d); R=2*t; return None,Manifold.revolve(CrossSection([_strip([(d/2+R+.8,0),(d/2,0),(d/2,-max(hf,R+.3))],t,t,1)]),seg(d/2))
    return None,None
def _punch(body,holes,t,depth=None):
    """пробить отверстия в листе z=0..t (сверху вниз). Возвращает (тело, рамки лица, рамки изнанки)"""
    sub=[];add=[];at=[];at2=[]
    for h in holes:
        _,k,p=_hole(h); sub.append(ext(_h2(k,p,t),t+200,-100) if depth is None else ext(_h2(k,p,t),depth+100,t-depth))
        if k=='2d': b=p.bounds(); x,y=(b[0]+b[2])/2,(b[1]+b[3])/2
        else: x,y=p[:2]
        a,b=_h3(k,p,t) if k!='2d' else (None,None)
        if a is not None: sub.append(a.translate((x,y,t)))
        if b is not None: add.append(b.translate((x,y,t)))
        at.append(Tr(x,y,t)); at2.append(Tr(x,y,0)@Rx(180))
    if sub: body=diff(body,sub)
    if add: body=union(body,add)
    return body,at,at2
def row(p0,p1,n,*spec):
    """n отверстий в ряд от точки p0 до p1 (x,y): row((0,20),(300,20),7,6) → [(x,y,6),…]; spec — что идёт после x,y (диаметр, паз L,W…), вид отверстия — первым: row(p0,p1,5,'cs',6,12)"""
    k=[spec[0]] if spec and isinstance(spec[0],str) else []; q=spec[len(k):]; return [(*k,p0[0]+(p1[0]-p0[0])*t,p0[1]+(p1[1]-p0[1])*t,*q) for t in (np.linspace(0,1,n) if n>1 else [.5])]
def rim(contour,off,step,*spec):
    """отверстия вдоль края контура ((w,h,r), точки, CrossSection) с отступом off внутрь и шагом ≈step (int — ровно столько штук): rim((400,300,30),12,80,6.5) → список для holes"""
    P=inset(ring2(*contour) if isinstance(contour,tuple) and np.ndim(contour[0])==0 else contour,off); L=np.linalg.norm(np.roll(P,-1,0)-P,axis=1); i=int(np.argmax(L)); P=np.roll(P,-i,0); s=np.r_[0,np.cumsum(np.roll(L,-i))]; n=step if isinstance(step,int) and step<40 else max(3,int(round(s[-1]/step))); t=(np.arange(n)+.5)*s[-1]/n; t=(t-t[0]+(s[1]/2)%(s[-1]/n))%s[-1]; W=np.vstack([P,P[:1]]); k=[spec[0]] if spec and isinstance(spec[0],str) else []; return [(*k,float(np.interp(v,s,W[:,0])),float(np.interp(v,s,W[:,1])),*spec[len(k):]) for v in np.sort(t)]
# ───────────── 3. сечения ─────────────
def _strip(pts,t,r=0,side=1,sharp=False,raw=False):
    """лента толщиной t вдоль ломаной-грани: side=+1 — металл слева по ходу, −1 — справа; r — внутренний радиус гибов → контур (n,2)"""
    P=_A(pts,float); n=len(P); D=np.diff(P,axis=0); L=np.linalg.norm(D,axis=1); D=D/L[:,None]; nl=lambda d: np.array([-d[1],d[0]]); A=[0]+[math.atan2(D[i-1,0]*D[i,1]-D[i-1,1]*D[i,0],float(D[i-1]@D[i])) for i in range(1,n-1)]+[0]
    q=np.zeros(n)+r; tg=np.array([abs(math.tan(w/2)) for w in A]); o=np.array([t if (w>0)==(side>0) else 0 for w in A])
    for i in range(n-1):            # поджать радиусы, если полка короче гибов
        e=(q[i]+o[i])*tg[i]+(q[i+1]+o[i+1])*tg[i+1]-L[i]*.999; g=tg[i]+tg[i+1]
        if e>0 and g>0: q[i]=max(0,q[i]-e/g); q[i+1]=max(0,q[i+1]-e/g)
    a=[P[0]];b=[P[0]+nl(D[0])*side*t]
    for i in range(1,n-1):
        w=A[i]; d=D[i-1]
        if abs(w)<1e-3: a.append(P[i]); b.append(P[i]+nl(D[i])*side*t); continue
        outer=(w>0)==(side>0); ro,ri=q[i]+t,q[i]; rl,rm=(ro,ri) if outer else (ri,ro); g=1 if w>0 else -1
        if sharp: m=nl(d)+nl(D[i]); a.append(P[i]); b.append(P[i]+m*side*t*2/float(m@m)); continue
        c=P[i]-d*rl*math.tan(abs(w)/2)+nl(d)*g*rl; e=-nl(d)*g
        for v in np.linspace(0,w,_nseg(ro,math.degrees(w))+1): x=np.array([e[0]*math.cos(v)-e[1]*math.sin(v),e[0]*math.sin(v)+e[1]*math.cos(v)]); a.append(c+x*rl); b.append(c+x*rm)
    a.append(P[-1]); b.append(P[-1]+nl(D[-1])*side*t); Q=np.array(a+b[::-1]); return Q if raw else _ccw(Q)
class Sec:
    """сечение профиля в осях (y,z): polys — контуры (наружные против часовой, отверстия по часовой), walls — {стенка:(ось второй координаты, грань, знак наружной нормали)}, main — стенка по умолчанию"""
    __slots__=('polys','t','r','walls','main','mat')
    def __init__(s,polys,t=0,r=0,walls=None,main=None,mat=None):
        s.polys=[_A(p,float) for p in ([polys] if np.ndim(polys[0])==1 else polys)]; s.t=t; s.r=r; s.walls=walls or {}; s.main=main; s.mat=mat
    def shift(s,y,z): return Sec([p+(y,z) for p in s.polys],s.t,s.r,{k:(a,f+(z if a=='y' else y),g) for k,(a,f,g) in s.walls.items()},s.main,s.mat)
    def bounds(s): V=np.vstack(s.polys); return V.min(0),V.max(0)
    def cs(s): return CrossSection([list(map(tuple,p)) for p in s.polys],FillRule.NonZero)
def _rr(r,t): return max(1.,t) if r is None else r
def sec_channel(h=100,b=50,t=4,r=None,b2=None,sharp=False):
    """швеллер: стенка y=0..t, полки к +Y, z=0..h; b2 — ширина верхней полки, если другая; r — внутренний радиус гиба"""
    return Sec(_strip([(b,0),(0,0),(0,h),(b2 or b,h)],t,_rr(r,t),-1,sharp),t,_rr(r,t),{'web':('z',0,-1),'bot':('y',0,-1),'top':('y',h,1)},'web')
def sec_c(h=100,b=50,t=2,lip=15,r=None,sharp=False):
    """С-профиль: швеллер с отбортовками lip внутрь на кромках полок"""
    return Sec(_strip([(b,lip),(b,0),(0,0),(0,h),(b,h),(b,h-lip)],t,_rr(r,t),-1,sharp),t,_rr(r,t),{'web':('z',0,-1),'bot':('y',0,-1),'top':('y',h,1),'front':('z',b,1)},'web')
def sec_angle(h=40,b=40,t=3,r=None,sharp=False):
    """уголок: вершина в (0,0), полка b вдоль +Y (z=0..t), полка h вдоль +Z (y=0..t)"""
    return Sec(_strip([(b,0),(0,0),(0,h)],t,_rr(r,t),-1,sharp),t,_rr(r,t),{'web':('z',0,-1),'bot':('y',0,-1)},'bot')
def sec_hat(h=40,b=50,t=2,f=20,a=90,r=None,sharp=False):
    """шляпа (омега): дно шириной b на высоте h, полки f по бокам на z=0..t, симметрична по Y; a — угол стенок (90 — прямые, меньше — развал)"""
    e=(h-t)/math.tan(math.radians(a)) if a<90 else 0; y=b/2
    return Sec(_strip([(-y-e-f,t),(-y-e,t),(-y,h),(y,h),(y+e,t),(y+e+f,t)],t,_rr(r,t),-1,sharp),t,_rr(r,t),{'top':('y',h,1),'bot':('y',0,-1),'web':('z',-y-e/2,-1),'front':('z',y+e/2,1)},'top')
def sec_zed(h=60,b=30,t=2,b2=None,r=None,sharp=False):
    """Z-профиль: стенка y=0..t высотой h, нижняя полка b к −Y (z=0..t), верхняя b2 к +Y (z=h−t..h)"""
    return Sec(_strip([(t-b,0),(t,0),(t,h-t),(b2 or b,h-t)],t,_rr(r,t),1,sharp),t,_rr(r,t),{'web':('z',0,-1),'bot':('y',0,-1),'top':('y',h,1)},'web')
def sec_rtube(h=40,b=40,t=2,r=None,sharp=False):
    """прямоугольная труба: b по Y (по центру), h по Z (от 0); r — наружный радиус углов (по умолчанию 2t)"""
    R=0 if sharp else min(2*t if r is None else r,h/2-.01,b/2-.01); o=fillet2([(-b/2,0),(b/2,0),(b/2,h),(-b/2,h)],R); i=fillet2([(-b/2+t,t),(b/2-t,t),(b/2-t,h-t),(-b/2+t,h-t)],max(0,R-t))
    return Sec([o,i[::-1]],t,R,{'top':('y',h,1),'bot':('y',0,-1),'web':('z',-b/2,-1),'front':('z',b/2,1)},'top')
def sec_tube(D=25,t=2,n=None,sharp=False):
    """круглая труба Ø D, ось сечения в (0,0); t=0 — сплошной пруток"""
    n=8 if sharp else n or max(12,min(32,seg(D/2))); a=np.linspace(0,2*pi,n,endpoint=False); c=np.stack([np.cos(a),np.sin(a)],1)*D/2; return Sec([c]+([(c*(1-2*t/D))[::-1]] if t else []),t or D,0,{'top':('y',D/2,1),'bot':('y',-D/2,-1),'web':('z',-D/2,-1),'front':('z',D/2,1)},'top')
def sec_flat(h=4,b=30,r=0,sharp=False):
    """полоса: ширина b по Y (по центру), толщина h по Z (от 0)"""
    return Sec(fillet2([(-b/2,0),(b/2,0),(b/2,h),(-b/2,h)],0 if sharp else r),h,0,{'top':('y',h,1),'bot':('y',0,-1)},'top')
def sec_tbar(h=40,b=40,t=4,sharp=False):
    """тавр: полка b на z=h−t..h, стенка вниз до z=0, симметричен по Y"""
    return Sec(fillet2([(-t/2,0),(t/2,0),(t/2,h-t),(b/2,h-t),(b/2,h),(-b/2,h),(-b/2,h-t),(-t/2,h-t)],0 if sharp else [0,0,t*.7,0,0,0,0,t*.7]),t,0,{'top':('y',h,1),'web':('z',-t/2,-1),'front':('z',t/2,1)},'top')
def sec_bent(pts,t=2,r=None,side=1,sharp=False):
    """произвольный гнутый профиль: ломаная [(y,z),…] — грань листа, металл слева (side=1) или справа (−1) по ходу"""
    P=_A(pts,float); q=_strip(P,t,_rr(r,t),side,sharp); lo,hi=q.min(0),q.max(0); return Sec(q,t,_rr(r,t),{'top':('y',hi[1],1),'bot':('y',lo[1],-1),'web':('z',lo[0],-1),'front':('z',hi[0],1)},'z')
def _secs(x,kw=None):
    """любое описание сечения → [Sec,…]"""
    if isinstance(x,str): return profile(x,**(kw or {}))
    if isinstance(x,Sec): return [x]
    if isinstance(x,CrossSection): return [Sec(x.to_polygons())]
    if isinstance(x,tuple) and len(x)==2 and isinstance(x[1],str): s=_secs(x[0])[0]; return [Sec(s.polys,s.t,s.r,s.walls,s.main,x[1])]
    if isinstance(x,list) and x and (isinstance(x[0],(Sec,CrossSection)) or (isinstance(x[0],tuple) and len(x[0])==2 and isinstance(x[0][1],str))): return [s for y in x for s in _secs(y)]
    return [Sec(_ccw(_A(x,float)))]
# ───────────── 4. протяжка ─────────────
def _axes(P,up,closed):
    """оси сечения (y,z) вдоль траектории и поправка на скос в изломах: T,Y,Z,m,k"""
    n=len(P); D=np.diff(np.vstack([P,P[:1]]) if closed else P,axis=0); l=np.linalg.norm(D,axis=1)
    if (l<1e-7).any(): raise ValueError('траектория: совпадающие точки подряд')
    D/=l[:,None]; d0,d1=(np.roll(D,1,0),D) if closed else (np.vstack([D[:1],D]),np.vstack([D,D[-1:]])); T=d0+d1; T/=np.maximum(np.linalg.norm(T,axis=1,keepdims=True),1e-9)
    if up is None: up=(0,0,1) if abs(T[0,2])<.9 else (1,0,0)
    up=_A(up,float)
    if up.ndim==1 and np.abs(T@unit(up)).max()>.97: Z=path_frames(P,up,closed)[1]      # путь идёт вдоль up — ось z переносится без закрутки
    else: Z=np.broadcast_to(up,(n,3)); Z=Z-T*(Z*T).sum(1,keepdims=True); Z=Z/np.maximum(np.linalg.norm(Z,axis=1,keepdims=True),1e-9)
    Y=np.cross(Z,T); b=np.cross(d0,d1); bn=np.linalg.norm(b,axis=1); k=1/np.sqrt(np.maximum((1+(d0*d1).sum(1))/2,.12)); k[bn<1e-9]=1; m=np.cross(T,b)/np.maximum(bn,1e-12)[:,None]; return T,Y,Z,m,k
def _sweep(P,polys,up=None,closed=False,var=None,dx=None):
    """тело протяжки контуров polys (y,z) по точкам P; var — [k,N,2] сечения по точкам; dx=(начало,конец) — сдвиг торцевых точек вдоль хода (косые торцы)"""
    P=_A(P,float); T,Y,Z,m,k=_axes(P,up,closed); Q=np.vstack(polys)[None] if var is None else var; q=Q[...,0:1]*Y[:,None,:]+Q[...,1:2]*Z[:,None,:]; q=q+((q*m[:,None,:]).sum(2)*(k-1)[:,None])[...,None]*m[:,None,:]; R=P[:,None,:]+q
    if dx is not None: R[0]+=dx[0][:,None]*T[0]; R[-1]-=dx[1][:,None]*T[-1]
    n,N=len(P),R.shape[1]; i=np.arange(n if closed else n-1)[:,None]*N; j=((np.arange(n if closed else n-1)+1)%n)[:,None]*N; F=[];o=0
    for p in polys:
        a=np.arange(len(p))+o; b=np.roll(a,-1); o+=len(p); F+=[np.stack([(i+a).ravel(),(i+b).ravel(),(j+b).ravel()],1),np.stack([(i+a).ravel(),(j+b).ravel(),(j+a).ravel()],1)]
    if not closed:
        def cap(w): s=np.cumsum([0]+[len(p) for p in polys]); return _A(m3.triangulate([np.ascontiguousarray(w[s[g]:s[g+1]],float) for g in range(len(polys))]))
        F+=[cap(Q[0])[:,::-1],cap(Q[-1])+(n-1)*N]
    return mesh_solid(R.reshape(-1,3),np.vstack(F),'протяжка')
def _path3(L,rp,closed):
    if np.ndim(L)==0: return np.array([[0,0,0],[float(L),0,0]])
    P=_A(L,float); P=np.column_stack([P,np.zeros(len(P))]) if P.shape[1]==2 else P
    if closed and np.linalg.norm(P[0]-P[-1])<1e-6: P=P[:-1]
    return round_path(P,rp,closed) if np.any(_A(rp)>0) else P
def _simp(polys,k=.045):
    V=np.vstack(polys); e=float(np.ptp(V,axis=0).max())*k; c=CrossSection([list(map(tuple,p)) for p in polys],FillRule.NonZero); s=c.offset(e*.4,JoinType.Miter,2).simplify(e).offset(-e*.4,JoinType.Miter,2).simplify(e*.5); return (s if not s.is_empty() else c).to_polygons()
def bar(sec,L,holes=(),notch=(),miter=(0,0),bevel=(0,0),up=None,rp=0,closed=False,c=False,flat='bot',mat=None,args=None,low=True,**info):
    """профиль: сечение sec (Sec, CrossSection, точки (y,z), имя/код из profile() или функция sec_* с параметрами args) длиной L вдоль +X или по траектории L=[(x,y,z),…] (rp — радиус скругления её углов, up — куда смотрит ось z сечения).
    Любой размер в args может быть списком [(x,значение),…] — профиль переменного сечения (flat='top' — ровный верх). holes — см. шапку, x — по длине; notch=[(стенка,x0,x1[,q0,q1[,глуб]])] — вырез полки (x0<0 — от конца, x1=None — до конца);
    miter=(нач,кон)° — косые торцы в плане (плюс — короче со стороны +Y), bevel — в профиль (плюс — короче сверху); c=True — ось через центр сечения"""
    P=_path3(L,rp,closed); s=np.r_[0,np.cumsum(np.linalg.norm(np.diff(np.vstack([P,P[:1]]) if closed else P,axis=0),axis=1))]; tot=float(s[-1]); fn=callable(sec); args=dict(args or {})
    vk=[k for k,v in args.items() if isinstance(v,(list,tuple,np.ndarray)) and np.ndim(v)==2] if fn else []
    def at(x,**kw):
        S=sec(**{k:(float(np.interp(x,*_A(v,float).T)) if k in vk else v) for k,v in args.items()},**kw);
        if vk and flat!='bot': lo,hi=S.bounds(); S=S.shift(0,(H1-hi[1]) if flat=='top' else (H1-hi[1]-lo[1])/2)
        if c: lo,hi=S.bounds(); S=S.shift(*(-(lo+hi)/2))
        return S
    if vk:
        kn=np.unique(np.round(np.clip(np.concatenate([_A(args[k],float)[:,0] for k in vk]),0,tot),4)); H1=max(sec(**{k:(float(np.interp(x,*_A(v,float).T)) if k in vk else v) for k,v in args.items()}).bounds()[1][1] for x in np.r_[kn,0,tot])
        new=np.array([x for x in kn if np.abs(s-x).min()>1e-3]); al=np.sort(np.r_[s,new]); P=np.stack([np.interp(al,s,P[:,k]) for k in range(3)],1); up=np.stack([np.interp(al,s,_A(up,float)[:,k]) for k in range(3)],1) if np.ndim(up)==2 else up; s=al
    SS=[at(0)] if fn else _secs(sec,args)
    if c and not fn: V=np.vstack([np.vstack(S.polys) for S in SS]); o=-(V.min(0)+V.max(0))/2; SS=[S.shift(*o) for S in SS]
    def dxs(Q0,Q1):
        if not(any(miter) or any(bevel)): return None
        g=lambda Q,a,b: (0 if not a else (Q[:,0]-(Q[:,0].min() if a>0 else Q[:,0].max()))*math.tan(math.radians(a)))+(0 if not b else (Q[:,1]-(Q[:,1].min() if b>0 else Q[:,1].max()))*math.tan(math.radians(b)))+np.zeros(len(Q)); return g(Q0,miter[0],bevel[0]),g(Q1,miter[1],bevel[1])
    B=[];Lo=[]
    for S in SS:
        m=mat or S.mat or 'paint_frame'
        if vk:
            W=[at(x).polys for x in s]; n0=[len(p) for p in W[0]]
            if any([len(p) for p in w]!=n0 for w in W): raise ValueError('переменное сечение: у сечений разное число точек — задайте угол/радиус постоянными')
            var=np.array([np.vstack(w) for w in W]); body=_sweep(P,W[0],up,closed,var,dxs(var[0],var[-1]))
        else: Q=np.vstack(S.polys); body=_sweep(P,S.polys,up,closed,None,dxs(Q,Q))
        B.append([body,m])
        if low and body.num_tri()>260:
            if fn and vk: W=[at(x,sharp=True).polys for x in s]; Lo.append((_sweep(P,W[0],up,closed,np.array([np.vstack(w) for w in W])),m))
            else: j=np.arange(len(P)) if len(P)<14 else np.arange(0,len(P),2) if closed else np.unique(np.r_[np.arange(0,len(P),2),len(P)-1]); Lo.append((_sweep(P[j],at(0,sharp=True).polys if fn else _simp(S.polys),_A(up)[j] if np.ndim(up)==2 else up,closed),m))
    A0=[];A1=[]
    if len(holes) or len(notch):
        T,Y,Z,_,_=_axes(P,up,closed); D=np.diff(np.vstack([P,P[:1]]) if closed else P,axis=0)
        def fr(x):
            i=int(np.clip(np.searchsorted(s,x,'right')-1,0,len(D)-1)); j=(i+1)%len(P); w=(x-s[i])/(s[i+1]-s[i]); t_=unit(D[i]); z=Z[i]*(1-w)+Z[j]*w; z=unit(z-t_*(z@t_)); M=np.eye(4); M[:3,0]=t_; M[:3,1]=np.cross(z,t_); M[:3,2]=z; M[:3,3]=P[i]+D[i]*w; return M
        sub=[];add=[]
        for h in holes:
            w,k,p=_hole(h); S=at(p[0] if k!='2d' else 0) if fn else SS[0]; w=w or S.main or 'z'; x=0 if k=='2d' else p[0]; M=fr(x); q=p if k=='2d' else [0]+p[1:]; t=S.t or 3; lo,hi=S.bounds()
            if w in('y','z'): ax,f,g,dp='y' if w=='z' else 'z',(hi[1] if w=='z' else lo[0]),(1 if w=='z' else -1),1e4
            elif w in S.walls: (ax,f,g),dp=S.walls[w],t*1.7+.5
            else: raise ValueError(f'нет стенки «{w}»; есть {list(S.walls)} и сквозные y, z')
            G=np.eye(4); G[:3,1]=(0,1,0) if ax=='y' else (0,0,1); G[:3,2]=(0,0,1) if ax=='y' else (0,-1,0); G[:3,3]=(0,0,f) if ax=='y' else (0,f,0); up_=(g>0)==(ax=='y')
            sub.append(tf(ext(_h2(k,q,t),dp+60,-dp if up_ else -60),M@G)); b=q.bounds() if k=='2d' else None; v=(b[1]+b[3])/2 if k=='2d' else q[1]; u=(b[0]+b[2])/2 if k=='2d' else 0; o=G@Tr(u,v,0); n=np.array([0,0,g]) if ax=='y' else np.array([0,g,0]); A=M@frame(o[:3,3],n,(1,0,0))
            a_,b_=_h3(k,q,t) if k!='2d' else (None,None)
            if a_ is not None: sub.append(tf(a_,A))
            if b_ is not None: add.append(tf(b_,A))
            A0.append(A); A1.append(A@Tr(0,0,-(t if dp<1e3 else (hi-lo)[1 if w=='z' else 0]))@Rx(180))
        for nt in notch:
            w,x0,x1,*q=nt; x0=tot+x0 if x0<0 else x0; x1=tot+1 if x1 is None else tot+x1 if x1<0 else x1; S=at((x0+x1)/2) if fn else SS[0]; ax,f,g=S.walls[w]; lo,hi=S.bounds(); q0=q[0] if len(q)>0 and q[0] is not None else -1e4; q1=q[1] if len(q)>1 and q[1] is not None else 1e4; dp=q[2] if len(q)>2 else S.t+S.r+.02; x0=x0-1 if x0<=1e-6 else x0
            a,b=sorted((f-g*dp,f+g*50)); bx=box(x1-x0,q1-q0,b-a,(0,q0,a),'lll') if ax=='y' else box(x1-x0,b-a,q1-q0,(0,a,q0),'lll'); M=fr(max(0,min(tot,x0))); M=M@Tr(min(0,x0),0,0) if x0<0 else M; sub.append(tf(bx,M))
        for b in B: b[0]=diff(b[0],sub)
        if add: B[0][0]=union(B[0][0],add)
    return _mk(None,[(b,m) for b,m in B if not b.is_empty()],Lo or None,None,{'kind':'profile','L':tot,'t':SS[0].t,**({'at':A0,'at2':A1} if A0 else {}),**info})
def channel(L,h=100,b=50,t=4,r=None,b2=None,**k):
    """швеллер гнутый: стенка y=0..t, полки к +Y, z=0..h. Стенки для holes: web (по умолчанию, (x,z,d)), top, bot ((x,y,d)). Остальное — см. bar.  Консоль: channel(420,h=[(0,150),(90,150),(260,90),(420,80)],flat='top')"""
    return bar(sec_channel,L,args=dict(h=h,b=b,t=t,r=r,b2=b2),**k)
def cprofile(L,h=100,b=50,t=2,lip=15,r=None,**k):
    """С-профиль (швеллер с отбортовками lip): оси как у channel, стенки web, top, bot, front"""
    return bar(sec_c,L,args=dict(h=h,b=b,t=t,lip=lip,r=r),**k)
def angle(L,h=40,b=40,t=3,r=None,**k):
    """уголок: вершина на оси X, полка b вдоль +Y (стенка 'bot', по умолчанию, (x,y,d)), полка h вдоль +Z ('web', (x,z,d))"""
    return bar(sec_angle,L,args=dict(h=h,b=b,t=t,r=r),**k)
def hat(L,h=40,b=50,t=2,f=20,a=90,r=None,**k):
    """шляпа/омега: дно b на z=h ('top', по умолчанию), полки f на z=0 ('bot', y по обе стороны), боковины web (−Y) и front (+Y)"""
    return bar(sec_hat,L,args=dict(h=h,b=b,t=t,f=f,a=a,r=r),**k)
def zed(L,h=60,b=30,t=2,b2=None,r=None,**k):
    """Z-профиль: стенка y=0..t ('web'), нижняя полка к −Y ('bot'), верхняя к +Y ('top')"""
    return bar(sec_zed,L,args=dict(h=h,b=b,t=t,b2=b2,r=r),**k)
def rtube(L,h=40,b=40,t=2,r=None,**k):
    """прямоугольная труба: b по Y (по центру), h по Z от 0; стенки top, bot, web(−Y), front(+Y); ('z',x,y,d) и ('y',x,z,d) — насквозь"""
    return bar(sec_rtube,L,args=dict(h=h,b=b,t=t,r=r),**k)
def flat_bar(L,b=30,t=4,r=0,**k):
    """полоса b×t: ширина по Y по центру, толщина z=0..t"""
    return bar(sec_flat,L,args=dict(h=t,b=b,r=r),**k)
def tbar(L,h=40,b=40,t=4,**k):
    """тавр: полка сверху (z=h−t..h), стенка вниз"""
    return bar(sec_tbar,L,args=dict(h=h,b=b,t=t),**k)
def bent(L,pts,t=2,r=None,side=1,**k):
    """произвольный гнутый профиль: ломаная [(y,z),…] — грань листа, металл слева (side=1) / справа (−1) по ходу; отверстия — ('z',x,y,d), ('y',x,z,d), top/bot/web/front — по крайним граням"""
    return bar(sec_bent(pts,t,r,side),L,**k)
# ───────────── 5. изгиб готовых плоских тел ─────────────
def _bis(L):
    """порядок резов «пополам»: так на каждую плоскость приходится мало лишних диагоналей"""
    L=list(L); 
    if len(L)<3: return L
    k=len(L)//2; return [L[k]]+_bis(L[:k])+_bis(L[k+1:])
def _slice(V,F,ax,levels,eps=1e-3):
    """разрезать треугольники плоскостями V[ax]=const: вершины появляются только там, где нужны для изгиба, сетка остаётся замкнутой"""
    lo,hi=V[:,ax].min(),V[:,ax].max()
    for c in _bis([c for c in sorted(levels) if lo+eps<c<hi-eps]):
        d=V[:,ax]-c; S=np.where(np.abs(d)<eps,0,np.sign(d)).astype(int)[F]; hit=(S.min(1)<0)&(S.max(1)>0)
        if not hit.any(): continue
        G=F[hit]; H=S[hit]; z=(H==0).any(1); r=np.where(z,(H==0).argmax(1),(H==-H.sum(1)[:,None]).argmax(1)); a,b,k=np.take_along_axis(G,(r[:,None]+np.arange(3))%3,1).T   # a — вершина на плоскости или одиночная по знаку
        E=np.sort(np.vstack([np.stack([np.where(z,b,a),np.where(z,k,b)],1),np.stack([a,k],1)[~z]]),1).astype(np.int64); _,f,iv=np.unique(E[:,0]*len(V)+E[:,1],return_index=True,return_inverse=True); U=E[f]; w=d[U[:,0]]/(d[U[:,0]]-d[U[:,1]]); N=V[U[:,0]]+(V[U[:,1]]-V[U[:,0]])*w[:,None]; N[:,ax]=c
        iv=iv.ravel()+len(V); p=iv[:len(a)]; q=iv[len(a):]; V=np.vstack([V,N]); n=~z; a1,b1,k1,p1=a[n],b[n],k[n],p[n]; s=(np.linalg.norm(V[p1]-V[k1],axis=1)<=np.linalg.norm(V[b1]-V[q],axis=1))[:,None]
        F=np.vstack([F[~hit],np.stack([a[z],b[z],p[z]],1),np.stack([a[z],p[z],k[z]],1),np.stack([a1,p1,q],1),np.where(s,np.stack([p1,b1,k1],1),np.stack([p1,b1,q],1)),np.where(s,np.stack([p1,k1,q],1),np.stack([b1,k1,q],1))])
    return V,F
def _warp(s,F,cuts,fn,tol=.004):
    """в осях рамки F разрезать тело плоскостями cuts=[(ось,[уровни]),…] и переставить вершины функцией fn(V[n,3]); работает для Manifold и Part (вместе с рамками отверстий)"""
    G=inv(F); cuts=[(ax,np.unique(np.round(_A(lv,float),6))) for ax,lv in cuts if len(lv)]; thin=[(ax,np.unique(np.r_[lv[::2],lv[-1]])) for ax,lv in cuts]
    def body(b,cuts=cuts):
        V,T=mesh_vf(b); V=pts_tf(G,V.astype(float)); T=T.astype(int)
        for ax,lv in cuts: V,T=_slice(V,T,ax,lv)
        if len(cuts)>1:             # лишние вершины убираются в «гофрированном» состоянии: клетки между резами плоские, линии реза — нет
            zz=lambda V: sum(np.interp(V[:,ax],lv,(np.arange(len(lv))%2)*(.12*np.median(np.diff(lv)) if len(lv)>1 else 1.)) if len(lv)>1 else np.abs(V[:,ax]-lv[0])*.1 for ax,lv in cuts); V=V.copy(); V[:,2]+=zz(V); V,T=mesh_vf(mesh_solid(V,T,'изгиб').simplify(.003)); V=V.astype(float); V[:,2]-=zz(V); return mesh_solid(pts_tf(F,fn(V)),T,'изгиб')
        return mesh_solid(pts_tf(F,fn(V)),T,'изгиб').simplify(tol)
    if isinstance(s,Manifold): return body(s)
    def fr(a): o,z,x=pt(G@a),vec(G@a,(0,0,1)),vec(G@a,(1,0,0)); q=fn(np.array([o,o+z*.01,o+x*.01])); return F@frame(q[0],q[1]-q[0],q[2]-q[0])
    p=_mk(s,[(body(b),m) for b,m in s.bodies],None if s.low is None else [(body(b,thin),m) for b,m in s.low],None if s.proxy is None else body(s.proxy,thin))
    for k,v in list(p.info.items()):
        if L:=_frs(v): p.info[k]=fr(L[0]) if isinstance(v,np.ndarray) else [fr(a) for a in L]
    return p
def _thick(s,t):
    if t is not None: return float(t)
    if isinstance(s,Part) and s.info.get('t'): return float(s.info['t'])
    lo,hi=bbox(s); return float(hi[2]-lo[2])
def _bendfn(X,Q,M,d0,d1):
    """узлы: x → точка Q(x,z) и вектор толщины M; за крайними узлами — прямо по касательным d0, d1"""
    def fn(V):
        x=V[:,0]; q=np.stack([np.interp(x,X,Q[:,k])+np.minimum(x-X[0],0)*d0[k]+np.maximum(x-X[-1],0)*d1[k]+V[:,2]*np.interp(x,X,M[:,k]) for k in(0,1)],1); return np.stack([q[:,0],V[:,1],q[:,1]],1)
    return fn
def fold(s,x0=0,a=90,r=None,dir=0,y0=0,t=None):
    """согнуть плоский лист (z=0..t) по прямой, как на листогибе: часть за линией поворачивается на a° вверх (a<0 — вниз), r — внутренний радиус. dir — в какую сторону от точки (x0,y0) лежит отгибаемая часть: 0 — x>x0, 90 — y>y0, 180 — x<x0, −90 — y<y0, любой угол.
    Размеры сохраняются по наружным граням: лист длиной A+B, согнутый на x0=A, даёт уголок A×B. Сгибать можно последовательно; отверстия и рамки едут следом"""
    t=_thick(s,t); r=max(.05,_rr(r,t)); w=math.radians(abs(a)); g=1 if a>0 else -1
    if not 0<abs(a)<=165: raise ValueError('fold: угол должен быть в пределах ±165°')
    T=(r+t)*math.tan(w/2); m=max(2,_nseg(r+t,abs(a))); u=np.arange(m+1)/m; X=-T+2*T*u; f=g*w*u; q=r+t if g>0 else r; N=np.stack([-np.sin(f),np.cos(f)],1); Q=np.array([-T,g*q])-g*q*N
    return _warp(s,Tr(x0,y0,0)@Rz(dir),[(0,X)],_bendfn(X,Q,N,(1,0),(math.cos(f[-1]),math.sin(f[-1]))))
def _curve(path,r=0):
    """плоская линия (x,z) → узлы для _bendfn: длины, точки, векторы толщины (влево по ходу), касательные концов"""
    P=_A(path,float); P=P[:,[0,2]] if P.shape[1]==3 else P; P=fillet2(P,r,False) if np.any(_A(r)>0) else P; D=np.diff(P,axis=0); L=np.linalg.norm(D,axis=1); D/=L[:,None]; d0=np.vstack([D[:1],D]); d1=np.vstack([D,D[-1:]]); m=d0+d1; m=np.stack([-m[:,1],m[:,0]],1)*2/np.maximum((m*m).sum(1),.3)[:,None]; return np.r_[0,np.cumsum(L)],P,m,D[0],D[-1]
def wrap(s,path,r=0,start=None):
    """обернуть плоское тело вдоль линии path=[(x,z),…] (ломаная с радиусами r или готовая кривая): x тела → длина по линии, z → наружу влево по ходу, y не меняется. start — какой x тела попадает в начало линии (по умолчанию левый край). Бамперы, арки, гнутый капот, обечайки"""
    X,Q,M,a,b=_curve(path,r); X=X+(bbox(s)[0][0] if start is None else start); return _warp(s,I(),[(0,X)],_bendfn(X,Q,M,a,b))
def _even(lo,hi,x0,st): return x0+st*np.arange(math.ceil((lo-x0)/st),math.floor((hi-x0)/st)+1)
def bend_cyl(s,R,a=0,at=(0,0)):
    """согнуть плоское тело по цилиндру радиуса R: направление гиба a° в плане (0 — вдоль X, 90 — вдоль Y), R>0 — выпуклость к +Z (края вниз), R<0 — края вверх. Точка at остаётся на месте, длины по z=0 сохраняются"""
    F=Tr(at[0],at[1],0)@Rz(a); lo,hi=bbox(tf(s,inv(F)))
    def fn(V): w=V[:,0]/R; q=R+V[:,2]; return np.stack([q*np.sin(w),V[:,1],q*np.cos(w)-R],1)
    return _warp(s,F,[(0,_even(lo[0],hi[0],0,abs(R)*2*pi/seg(abs(R))))],fn)
def bend_x(s,R,x0=0):
    """согнуть по цилиндру вдоль X (образующие ∥ Y): R>0 — концы вниз, R<0 — вверх; x0 неподвижна"""
    return bend_cyl(s,R,0,(x0,0))
def bend_y(s,R,y0=0):
    """согнуть по цилиндру вдоль Y (образующие ∥ X): боковина кузова, стёкла боковины. R>0 — края вниз (выпукло к +Z)"""
    return bend_cyl(s,R,90,(0,y0))
def surf(P,x,y,k=3):
    """гладкая поверхность через сетку точек P[i][j]=(X,Y,Z) или высот z: x — параметры строк (список или (x0,x1)), y — столбцов → быстрая функция f(x,y) для warp_to/curved_panel. Вместо P можно дать медленную функцию (x,y)→(X,Y,Z): surf(f,(x0,x1),(y0,y1)) затабулирует её на сетке 33×33 (или на списках x, y)"""
    from scipy.interpolate import RectBivariateSpline as RB
    if callable(P): x=np.linspace(*x,33) if len(x)==2 else _A(x,float); y=np.linspace(*y,33) if len(y)==2 else _A(y,float); P=_surff(P)(x[:,None],y[None])
    P=_A(P,float); n,m=P.shape[:2]; x=np.linspace(*x,n) if len(x)==2 and n!=2 else _A(x,float); y=np.linspace(*y,m) if len(y)==2 and m!=2 else _A(y,float); S=[RB(x,y,P[:,:,c],kx=min(k,n-1),ky=min(k,m-1)) for c in range(P.shape[2] if P.ndim==3 else 1)] if P.ndim==3 else [RB(x,y,P,kx=min(k,n-1),ky=min(k,m-1))]
    return (lambda a,b: np.stack([q.ev(a,b) for q in S],-1)) if P.ndim==3 else (lambda a,b: S[0].ev(a,b))
def _surff(f):
    """f(x,y) → высота z или точка (X,Y,Z), векторная или обычная → векторная функция точек [...,3]"""
    def g(x,y):
        x,y=np.broadcast_arrays(_A(x,float),_A(y,float))
        try:
            r=f(x,y); r=np.stack([np.broadcast_to(_A(q,float),x.shape) for q in r],-1) if isinstance(r,(tuple,list)) else _A(r,float)
            if r.shape==() : r=np.broadcast_to(r,x.shape)
            if r.shape not in(x.shape,x.shape+(3,)): raise ValueError
        except Exception: r=np.array([np.ravel(_A(f(float(a),float(b)),float)) for a,b in zip(x.ravel(),y.ravel())]); r=r.reshape(x.shape+((3,) if r.shape[1]==3 else ()))
        return r if r.ndim==x.ndim+1 else np.stack([x,y,r],-1)
    return g
def _adapt(P,X,tol,nmax=64):
    """линии реза вдоль первой оси сетки точек P[n][m][3]: гуще там, где больше кривизна (отклонение хорды ≤ tol)"""
    h=X[1]-X[0]; k=np.linalg.norm(P[2:]-2*P[1:-1]+P[:-2],axis=2).max(1)/h**2; k=np.r_[k[0],k,k[-1]]; d=np.sqrt(k/(8*tol)); c=np.r_[0,np.cumsum((d[1:]+d[:-1])/2*h)]; n=min(nmax,int(math.ceil(c[-1]))) if c[-1]>.12 else 1; return np.interp(np.arange(1,n)*c[-1]/n,c,X) if n>1 else []
def _dyad(g,ax,lo,hi,tol,nmax=96):
    """линии реза вдоль оси ax на общей двоичной сетке (…,−64,0,64,96,…): у панели, стекла и уплотнителя на одной поверхности они совпадают; гуще там, где больше кривизна"""
    a,b=float(lo[ax]),float(hi[ax]); X=np.linspace(a,b,129); Y=np.linspace(lo[1-ax],hi[1-ax],9); P=g(X[:,None],Y[None]) if ax==0 else g(Y[None],X[:,None]); h=X[1]-X[0]; k=np.linalg.norm(P[2:]-2*P[1:-1]+P[:-2],axis=2).max(1)/h**2; x=X[1:-1]; S=2.**math.ceil(math.log2(max(abs(a),abs(b),1))); out=[]; st=[(-S,S)]
    while st:
        p,q=st.pop(); c,d=max(p,a),min(q,b)
        if d-c<1e-6: continue
        m=(x>=c-h)&(x<=d+h)
        if k[m].max()*(q-p)**2/8>tol and q-p>(b-a)/nmax:
            c=(p+q)/2; st+=[(p,c),(c,q)]
            if a<c<b: out.append(c)
    return sorted(out)
def warp_to(s,f,tol=.5,flip=False):
    """положить плоское тело на поверхность f(x,y): точка (x,y,z) → P(x,y)+z·нормаль. f возвращает высоту z или точку (X,Y,Z); готовая сетка точек — через surf(). tol — допуск хорды (мм), flip — толщина в обратную сторону нормали. Панель, стекло, уплотнитель, решётка с одной и той же f точно сядут друг на друга"""
    g=_surff(f); lo,hi=bbox(s); e=.05; sg=-1 if flip else 1; cuts=[(ax,_dyad(g,ax,lo,hi,tol)) for ax in(0,1)]
    def fn(V):
        x,y=V[:,0],V[:,1]; n=np.cross(g(x+e,y)-g(x-e,y),g(x,y+e)-g(x,y-e)); return g(x,y)+n*(sg*V[:,2]/np.maximum(np.linalg.norm(n,axis=1),1e-12))[:,None]
    return _warp(s,I(),cuts,fn)
_BP={}; _BN=[None,0]      # узлы поверхности кузова: считаются медленно, поэтому хранятся на диске (tmp/sheet/body_<хеш layout.py>.npz)
def _body_load():
    import layout,hashlib,os,atexit,glob
    here=os.path.dirname(os.path.abspath(__file__)); h=hashlib.md5(open(layout.__file__,'rb').read()).hexdigest()[:10]; _BN[0]=os.path.join(here,'tmp','sheet',f'body_{h}.npz')
    def load():
        try: z=np.load(_BN[0]); return {('xz yz xy'.split()[k[0]],int(k[1]),int(k[2]),int(k[3]),float(k[4])):None if np.isnan(v[0]) else (v[:3],v[3:]) for k,v in zip(z['K'],z['V'])}
        except Exception: return {}
    def save():
        if len(_BP)<=_BN[1]: return
        try: d={**load(),**_BP}; os.makedirs(os.path.dirname(_BN[0]),exist_ok=True); t=_BN[0]+f'.{os.getpid()}.npz'; np.savez(t,K=np.array([('xz yz xy'.split().index(k[0]),*k[1:]) for k in d],int),V=np.array([np.full(6,np.nan) if v is None else np.r_[v[0],v[1]] for v in d.values()])); os.replace(t,_BN[0]); [os.remove(o) for o in sorted(glob.glob(os.path.join(os.path.dirname(_BN[0]),'body_*.npz')),key=os.path.getmtime)[:-3]]      # старые версии layout.py
        except Exception: pass
    _BP.update(load()); _BN[1]=len(_BP); atexit.register(save)
def _body_node(plane,side,i,j,h):
    """узел (i·h, j·h) поверхности кузова из layout.surf_pt; вне кузова — None"""
    if _BN[0] is None: _body_load()
    q=(plane,int(side),int(i),int(j),float(h))
    if q not in _BP:
        import layout
        try: p,n=layout.surf_pt(i*h,j*h,plane,side); _BP[q]=(_A(p,float),_A(n,float))
        except Exception: _BP[q]=None
    return _BP[q]
def body_f(plane='xz',side=1,box_=None,h=50.):
    """поверхность кузова из layout.py как функция f(u,v) → (X,Y,Z) для warp_to: plane 'xz' — борт (u=X, v=Z; side +1 левый, −1 правый), 'yz' — торец (u=Y, v=Z; +1 перед, −1 зад), 'xy' — крыша; box_=(u0,v0,u1,v1) — нужная область"""
    i0,j0=int(math.floor(box_[0]/h))-1,int(math.floor(box_[1]/h))-1; n,m=int(math.floor(box_[2]/h))+3-i0,int(math.floor(box_[3]/h))+3-j0; G=[[_body_node(plane,side,i0+i,j0+j,h) for j in range(m)] for i in range(n)]; ok=np.array([[g is not None for g in r] for r in G]); P=np.array([[g[0] if g is not None else (0,0,0) for g in r] for r in G],float)
    if not ok.any(): raise ValueError(f'область {box_} вне поверхности кузова ({plane},{side})')
    for ax in(0,1,0):               # узлы за краем кузова — продолжить по прямой
        if ok.all(): break
        for k in range(ok.shape[1-ax]):
            o=ok[:,k] if ax==0 else ok[k]; q=np.flatnonzero(o)
            if len(q)<2 or o.all(): continue
            L=P[:,k] if ax==0 else P[k]
            for a in np.flatnonzero(~o): e,d=((q[0],q[1]) if a<q[0] else (q[-1],q[-2]) if a>q[-1] else (q[q<a][-1],q[q>a][0])); L[a]=L[e]+(L[d]-L[e])*(a-e)/(d-e)
            o[:]=True
    def f(u,v):                     # бикубическая интерполяция по 4×4 узлам — одинакова для всех деталей
        a,b=u/h-i0,v/h-j0; i=np.clip(np.floor(a).astype(int),1,n-3); j=np.clip(np.floor(b).astype(int),1,m-3); w=lambda t: (.5*(-t+2*t*t-t**3),.5*(2-5*t*t+3*t**3),.5*(t+4*t*t-3*t**3),.5*(t**3-t*t)); A,C=w(a-i),w(b-j); return sum((A[p]*C[q])[...,None]*P[i+p-1,j+q-1] for p in range(4) for q in range(4))
    return f
def on_body(s,plane='xz',side=1,off=0,tol=.5):
    """положить плоскую деталь (панель, стекло, уплотнитель, решётку), вычерченную в координатах проекции layout.py, на наружную поверхность кузова: 'xz' — борт (x детали = X машины, y = Z), 'yz' — торец (x=Y, y=Z), 'xy' — крыша (x=X, y=Y). z=0 детали ложится на глубину off, +z — всегда наружу"""
    lo,hi=bbox(s); f=body_f(plane,side,(lo[0]-5,lo[1]-5,hi[0]+5,hi[1]+5)); u,v=(lo[0]+hi[0])/2,(lo[1]+hi[1])/2; p=[f(_A(a,float),_A(b,float)) for a,b in((u+1,v),(u-1,v),(u,v+1),(u,v-1))]; n=np.cross(p[0]-p[1],p[2]-p[3]); out={'xz':(0,side,0),'yz':(side,0,0),'xy':(0,0,1)}[plane]; return warp_to(mv(s,0,0,-off),f,tol,flip=float(n@_A(out,float))<0)
def nb(sec,flip=False,**kw):
    """сечение (имя, код каталога, Sec, …) в осях функций layout.py rail/seal/belt/post/roof_arc: n — наружу от кузова (= z сечения), b — вбок (= y) → CrossSection.
    flip=True — вывернуть: плоскость z=0 сечения ложится на поверхность изнутри, профиль уходит внутрь кузова (шляпа полками к обшивке; глубина off — толщина обшивки)"""
    return CrossSection([p[:,::-1]*((-1,1) if flip else (1,1)) for q in _secs(sec,kw) for p in q.polys],FillRule.EvenOdd)
def bulge(s,H,w,h,p=2,at=(0,0),tol=None):
    """вспучить плоское тело: добавить к z выпуклость высотой H в пределах w×h вокруг at (на границе ноль, поэтому борта остаются прямыми); p — полнота (2 — парабола, 4 — почти плоский верх)"""
    f=lambda x,y: H*np.maximum(0,1-np.abs(2*(x-at[0])/w)**p)*np.maximum(0,1-np.abs(2*(y-at[1])/h)**p); tol=tol or max(.12,abs(H)/40); X,Y=np.linspace(at[0]-w/2,at[0]+w/2,49),np.linspace(at[1]-h/2,at[1]+h/2,49); g=_surff(f)
    return _warp(s,I(),[(0,np.r_[X[0],_adapt(g(X[:,None],Y[None,::6]),X,tol),X[-1]]),(1,np.r_[Y[0],_adapt(g(X[None,::6],Y[:,None]),Y,tol),Y[-1]])],lambda V: V+np.stack([V[:,0]*0,V[:,0]*0,f(V[:,0],V[:,1])],1))
# ───────────── 6. листы ─────────────
def contour_body(contour,prof):
    """заготовка (Manifold) «по контуру»: prof=[(отступ,z),…] — на высоте z контур смещён наружу на отступ (минус — внутрь); первое и последнее сечения закрыты плоскими торцами. Фаски, бортики, коробчатые крышки"""
    P=ring2(contour); n=len(P); R=np.array([np.column_stack([_offp(P,o),np.full(n,float(z))]) for o,z in prof]); k=len(R); i=np.arange(k-1)[:,None]*n; a=np.arange(n); b=np.roll(a,-1)
    F=[np.stack([(i+a).ravel(),(i+b).ravel(),(i+n+b).ravel()],1),np.stack([(i+a).ravel(),(i+n+b).ravel(),(i+n+a).ravel()],1)]; T=lambda q: _A(m3.triangulate([np.ascontiguousarray(q[:,:2])])); F+=[T(R[0])[:,::-1],T(R[-1])+(k-1)*n]; return mesh_solid(R.reshape(-1,3),np.vstack(F),'контурное тело')
def _low(b,cs,t): return [(ext(cs.simplify(max(.05,math.sqrt(abs(cs.area()))*.004)),t),'')] if b.num_tri()>260 else None
def _sheet(body,t,holes,mat,low,**info):
    """общая концовка листовых деталей: отверстия, рамки, Part"""
    body,a,b=_punch(body,holes,t); return _mk(None,[(body,mat)],[(q,mat) for q,_ in low] if low and body.num_tri()>260 else None,None,{'t':t,'h':t,'at':a,'at2':b,**info})
def plate(w,h=None,t=2,r=0,holes=(),slots=(),ch=0,mat='paint_frame',**info):
    """плоская пластина/лист z=0..t: контур (w,h,r), CrossSection или список точек (r — скругление углов, число или список по вершинам); slots=[(x,y,L,W[,a])] — пазы (можно и в holes); ch — фаска по наружной кромке с обеих сторон"""
    cs=shape2(w,h,r); H=[*holes,*slots]
    if ch: c=min(ch,t*.45); o=CrossSection([ring2(cs)]); b=contour_body(cs,[(-c,0),(0,c),(0,t-c),(-c,t)]); v=o-cs; b=b if v.is_empty() else b-ext(v,t+2,-1)
    else: b=ext(cs,t)
    return _sheet(b,t,H,mat,[(ext(cs.simplify(max(.05,math.sqrt(abs(cs.area()))*.004)),t),'')],kind='sheet',**info)
def flanged(w,h=None,t=1.2,flange=15,rc=None,r=None,a=90,lip=0,sides='all',holes=(),beads=(),crown=0,mat='paint_body',**info):
    """панель/крышка с отбортовкой: лицо z=0..t, борт высотой flange (от лица) вниз, r — внутренний радиус гиба, rc — углы в плане, a — угол борта (<90 — развал наружу), lip — подгиб кромки внутрь.
    sides='all' — по всему контуру (любому); 'lrtb' — только выбранные стороны прямоугольника (l −X, r +X, t +Y, b −Y) с вырезами в углах. flange<0 — борт вверх. crown — выпуклость лица, beads — зиги (см. bead_*)"""
    r=_rr(r,t); up=flange<0; f=abs(flange)
    if sides=='all':
        rc=(max(r+t,6) if np.ndim(w)==0 else 0) if rc is None else rc; P=ring2(w,h,rc); T=(r+t)*math.tan(math.radians(a)/2)+.3; c,s=math.cos(math.radians(a)),math.sin(math.radians(a)); q=[(-T,t),(0,t),(f*c,t-f*s)]+([(f*c-lip,t-f*s)] if lip else []); b=contour_body(P,_strip(q,t,r,-1,raw=True))
    else:
        if np.ndim(w): raise ValueError("flanged: sides='lrtb' — только для прямоугольника (w,h)")
        g=(r+t)*math.tan(math.radians(a)/2)+.2; X=[-w/2,w/2];Y=[-h/2,h/2]; S=set(sides); c=rect2(w,h); k=dict(l=(-1,0),r=(1,0),b=(0,-1),t=(0,1)); cut_=[]
        for i,j in((-1,-1),(1,-1),(1,1),(-1,1)):
            if ('l' if i<0 else 'r') in S and ('b' if j<0 else 't') in S: cut_.append(rect2(2*g,2*g,0,(i*w/2,j*h/2)))
        for q in S: i,j=k[q]; c=c+(rect2(f*2,h,0,(i*w/2,0)) if i else rect2(w,f*2,0,(0,j*h/2)))
        for q in cut_: c=c-q
        for i,j in((-1,-1),(1,-1),(1,1),(-1,1)):      # углы развёртки между бортами и нескруглённые углы
            if ('l' if i<0 else 'r') in S and ('b' if j<0 else 't') in S: c=c-rect2(2*f,2*f,0,(i*(w/2+f),j*(h/2+f)))-rect2(2*f,2*g,0,(i*(w/2+f),j*h/2))-rect2(2*g,2*f,0,(i*w/2,j*(h/2+f)))
        b=ext(c,t)
        for q in sorted(S): i,j=k[q]; b=fold(b,i*w/2,-a,r,math.degrees(math.atan2(j,i)),j*h/2,t)
        P=ring2(w,h)
    lo=[(ext(CrossSection([P]).simplify(.4),t),'')]
    p=_mk(None,[(b,mat)],None,None,{'t':t})
    if beads: p=press(p,beads,t)
    q=_sheet(p.bodies[0][0],t,holes,mat,lo,kind='sheet',**info)
    if crown: l,u=P.min(0),P.max(0); q=bulge(q,crown,*(u-l),at=(l+u)/2)
    return q.tf(Tr(0,0,t)@Rx(180)) if up else q
def lid(w,h=None,r=40,t=1.5,flange=20,crown=8,step=None,rb=None,holes=(),mat='paint_body',**info):
    """выпуклая крышка люка: борт flange вниз, выпуклость crown, step=(отступ,высота) — ступень (приподнятая середина). Контур — (w,h,r) или любой"""
    P=ring2(w,h,r); q=min(25,step[0]*.6) if step else 0; B=[bead_area(CrossSection([inset(P,step[0]+q)]).offset(q,JoinType.Round,2,seg(q)),step[1])] if step else (); return flanged(P,t=t,flange=flange,rc=0,r=rb,crown=crown,beads=B,holes=holes,mat=mat,**info)
# — выштамповки —
Bead=namedtuple('Bead','cs H s kind')
def bead_area(contour,H=6,s=None,kind='flat'):
    """выштамповка по любому контуру (CrossSection, точки или (w,h,r)): высота H (минус — вниз), s — ширина откоса, kind 'flat' — плоское дно, 'round' — полукруглая"""
    return Bead(shape2(contour),float(H),s,kind)
def bead_line(x0,y0,x1,y1,w=20,H=6,s=None,kind='flat'):
    """прямой зиг от (x0,y0) до (x1,y1) включая скруглённые концы, ширина w, высота H; kind='round' — полукруглое сечение"""
    L=math.hypot(x1-x0,y1-y0); return Bead(CrossSection.square((max(L-w,.01),.01),True).offset(w/2,JoinType.Round,2,max(16,seg(w/2)*2//12*4)).rotate(math.degrees(math.atan2(y1-y0,x1-x0))).translate(((x0+x1)/2,(y0+y1)/2)),float(H),s,kind)
def bead_path(pts,w=16,H=5,r=0,closed=False,s=None,kind='flat'):
    """зиг шириной w вдоль ломаной/кривой (r — скругление углов); closed — по замкнутому контуру"""
    P=fillet2(pts,r,closed)
    if closed: return Bead(CrossSection([_ccw(_offp(_ccw(P),w/2)),_ccw(_offp(_ccw(P),-w/2))[::-1]]),float(H),s,kind)
    c=strip2(P,w); return Bead(c+circ2(w,P[0],16)+circ2(w,P[-1],16),float(H),s,kind)
def bead_rect(x,y,w,h,r=10,H=5,s=None,kind='flat'):
    """прямоугольная площадка w×h с углами r и центром (x,y), приподнятая на H (минус — вдавленная)"""
    return Bead(shape2(w,h,r).translate((float(x),float(y))),float(H),s,kind)
def bead_ring(x,y,D,w=12,H=4,s=None,kind='flat'):
    """кольцевой зиг: D — по оси, w — ширина; w>=D — круглая площадка Ø D"""
    return Bead(circ2(D,(x,y)) if w>=D else circ2(D+w,(x,y))-circ2(D-w,(x,y)),float(H),s,kind)
def _lift(lv,t):
    """лист толщиной t по вложенным контурам [(CrossSection,z),…] от внешнего к внутреннему: между контурами — откос, внутри последнего — площадка"""
    V=[];I_=[];o=0;F=[]
    for cs,z in lv:
        L=[p for p in cs.to_polygons() if len(p)>2]; J=[]
        for p in L: V.append(np.column_stack([p,np.full(len(p),float(z))])); J.append(np.arange(len(p))+o); o+=len(p)
        I_.append((L,J))
    tri=lambda L,J: np.concatenate(J)[_A(m3.triangulate([np.ascontiguousarray(p) for p in L],-1,False))]
    for (pa,ia),(pb,ib) in zip(I_,I_[1:]): F.append(tri(pa+[p[::-1] for p in pb],ia+[i[::-1] for i in ib]))
    F.append(tri(*I_[-1])); F=np.vstack(F); V=np.vstack(V); W=[]
    for a in I_[0][1]: b=np.roll(a,-1); W+=[np.stack([a,b,b+o],1),np.stack([a,b+o,a+o],1)]
    return mesh_solid(np.vstack([V,V+(0,0,t)]),np.vstack([F[:,::-1],F+o]+W),'выштамповка')
def _press(b,t,z=0):
    """заплаты и контуры реза для одной группы зигов"""
    L=[]
    for c in b.cs.decompose():
        lo=c.bounds(); wd=min(lo[2]-lo[0],lo[3]-lo[1]); off=lambda d: c.offset(-d,JoinType.Round,2,20).simplify(.01)
        if b.kind=='round':
            m=wd/2
            while off(m*.8).is_empty(): m*=.85
            K=4; O=[m*(1-math.cos(math.radians(q))) for q in np.linspace(0,78,K+1)[1:]]; Zs=[b.H*math.sin(math.radians(q))/math.sin(math.radians(78)) for q in np.linspace(0,78,K+1)[1:]]
        else:
            s=b.s or max(abs(b.H)*.9,2*t); s=min(s,wd*.42)
            while off(s).is_empty(): s*=.85
            K=3 if abs(b.H)<3 else 4; O=[s*q/K for q in range(1,K+1)]; Zs=[b.H*(.5-.5*math.cos(pi*q/K)) for q in range(1,K+1)]
        L.append((c,_lift([(c.offset(.5,JoinType.Round,2,16).simplify(.01),z),(c,z)]+[(off(o),z+q) for o,q in zip(O,Zs)],t)))
    return L
def press(s,beads,t=None,z=0,trim=None):
    """выдавить на плоском листе (z..z+t) зиги/площадки beads=[bead_*(…),…]; пересекающиеся зиги одной высоты сливаются. trim — контур, по которому обрезать зиги, выходящие за край. Повторный вызов с z=H — зиги на уже приподнятой площадке"""
    t=_thick(s,t); G={}
    for b in beads: G.setdefault((b.H,b.s,b.kind),[]).append(b.cs)
    L=[q for (H,w,k),c in G.items() for q in _press(Bead(CrossSection.batch_boolean(c,OpType.Add) if len(c)>1 else c[0],H,w,k),t,z)]
    cut_=[ext(c,t+1,z-.5) for c,_ in L]; add=[b for _,b in L]
    if trim is not None: e=ext(shape2(trim),2000,-1000); add=[b^e for b in add]
    def f(m): return union(diff(m,cut_),[b for b in add if not b.is_empty()])
    return f(s) if isinstance(s,Manifold) else _mk(s,[(f(s.bodies[0][0]),s.bodies[0][1])]+s.bodies[1:],s.low,s.proxy)
def beaded(w,h=None,t=1.2,beads=(),r=0,holes=(),mat='paint_body',**info):
    """панель с выштампованными зигами: beads=[bead_line(…),bead_rect(…),…]; зиги могут выходить за край (обрежутся по контуру)"""
    cs=shape2(w,h,r); p=_mk(None,[(ext(cs,t),mat)],None,None,{'t':t}); o=any(not(b.cs-cs).is_empty() and (b.cs-cs).area()>.01 for b in beads); return _sheet((press(p,beads,t,trim=cs if o else None) if beads else p).bodies[0][0],t,holes,mat,[(ext(cs.simplify(.4),t),'')],kind='sheet',**info)
def curved_panel(f,w,h=None,t=1.2,r=0,holes=(),beads=(),flange=0,face='out',tol=.5,mat='paint_body',**info):
    """криволинейная панель кузова: контур (w,h,r)/точки в плоскости параметров (x,y), вырезы holes и зиги beads там же, затем всё ложится на поверхность f(x,y) → z или (X,Y,Z). face='out' — на поверхности лежит наружная (по нормали) грань, 'in' — внутренняя, 'mid' — середина листа; flange — борт по контуру"""
    p=flanged(w,h,t,flange,r,holes=holes,beads=beads,mat=mat,**info) if flange else beaded(w,h,t,beads,r,holes,mat,**info); return warp_to(p.tf(Tr(0,0,{'out':-t,'in':0,'mid':-t/2}[face])),f,tol)
def corrugated(w,h,t=.8,pitch=40,depth=10,kind='trap',a=60,flat=.5,holes=(),mat='zinc_white',**info):
    """профнастил/гофролист w×h: волны вдоль X, шаг pitch по Y, высота depth (z=0..depth+t); kind 'trap' (a — угол стенок, flat — доля полки) или 'sine'"""
    n=max(1,int(round(h/pitch))); p=h/n; P=[]
    for i in range(n):
        y=-h/2+i*p
        if kind=='sine': P+=[(y+p*k/8,depth*(.5-.5*math.cos(2*pi*k/8))) for k in range(8)]
        else: e=min(depth/math.tan(math.radians(a)),p*.24); u=(p-2*e)*flat; d=(p-2*e-u)/2; P+=[(y,0),(y+d,0),(y+d+e,depth),(y+d+e+u,depth),(y+d+2*e+u,0)]
    P.append((h/2,0)); q=[P[0]]
    for x in P[1:]:
        if abs(x[0]-q[-1][0])+abs(x[1]-q[-1][1])>1e-6: q.append(x)
    b=_sweep(np.array([[-w/2,0,0],[w/2,0,0]]),[_strip(q,t,t if kind!='sine' else 0,1,sharp=kind=='sine')]); return _sheet(b,t,holes,mat,[(box(w,h,depth+t),'')],kind='sheet',**info)
# ───────────── 7. жалюзи и решётки ─────────────
def _louver(L,W,H,t,lite=False):
    """один козырёк жалюзи: щель вдоль X длиной L, открытая кромка на y=0, глухая на y=W; → (козырёк, контур выреза в листе)"""
    a=np.radians([4,40,90] if lite else [4,26,48,69,90]); x=np.r_[-(L/2-W)-W*np.cos(a),(L/2-W)+W*np.cos(a[::-1])]; ym=np.r_[W*np.sin(a),W*np.sin(a[::-1])]; v=np.array([0,.45,.78,1.] if lite else [0,.3,.6,.82,1.]); dx=np.maximum(np.abs(x)-(L/2-W),0)/W; Y=ym[:,None]*v; q=np.minimum(1,np.sqrt((Y/W)**2+dx[:,None]**2)); Z=H*np.cos(pi/2*q); X=np.repeat(x[:,None],len(v),1); A=np.stack([X,Y,Z],2); g=1 if H>0 else -1
    P=np.vstack([[(x[0],0)],np.stack([x,ym],1),[(x[-1],0)]]); O=_offp(P[::-1],.6)[::-1][1:-1]; O[:,1]=np.maximum(O[:,1],ym); A=np.concatenate([A,np.column_stack([O,0*ym])[:,None]],1)      # плоский поясок 0,6 мм: сглаживание не заползает на лист
    s=skin2(A+(0,0,t),A); return s,CrossSection([_ccw(np.vstack([P[:2],O,P[-2:]]))]).offset(-.12,JoinType.Miter,2)
def louvers_on(s,at,L=120,W=16,H=8,t=None):
    """прорезать и выдавить жалюзи на готовом плоском листе: at=[(x,y[,a°]),…] — центры щелей, L — длина, W — ширина козырька, H — высота (минус — внутрь), a — поворот щели"""
    t=_thick(s,t); k,c=_louver(L,W,H,t,len(at)>24); T=[Tr(q[0],q[1],0)@Rz(q[2] if len(q)>2 else 0)@Tr(0,-W/2,0) for q in at]; C=ext(c,t+1,-.5); return fuse(cut(s,[tf(C,q) for q in T]),[tf(k,q) for q in T])
def louvers(w,h=None,n=8,L=None,W=None,H=None,pitch=None,rows=1,t=1,r=8,vert=False,flange=0,margin=None,holes=(),mat='paint_body',**info):
    """панель с жалюзи: n щелей с шагом pitch, щели вдоль X друг под другом (vert=True — вертикальные щели вдоль Y, рядом), rows — столбцов; L, W, H — размеры козырька (по умолчанию по месту); flange — борт вниз"""
    q=ring2(w,h,r); lo,hi=q.min(0),q.max(0); S=(hi-lo)[::-1] if vert else hi-lo; m=margin if margin is not None else min(S)*.1; pitch=pitch or (S[1]-2*m)/n; W=W or min(pitch*.62,22); H=H or W*.55; g=(S[0]-2*m)/rows; L=L or g-(12 if rows>1 else 0); c=(lo+hi)/2
    A=[((j-(rows-1)/2)*g,((n-1)/2-i)*pitch) for i in range(n) for j in range(rows)]; at=[(c[0]+b,c[1]+a,90) if vert else (c[0]+a,c[1]+b) for a,b in A]
    p=flanged(q,t=t,flange=flange,rc=0,holes=holes,mat=mat,**info) if flange else plate(q,t=t,holes=holes,mat=mat,**info); u=louvers_on(p,at,L,W,H,t); u.low=[(ext(CrossSection([q]).simplify(.4),t),mat)]; u.info['kind']='sheet'; return u
def grille(w,h=None,nx=6,ny=6,bar_=3,frame_=12,depth=12,r=4,kind='cells',tilt=0,rc=None,draft=0,mullions=0,holes=(),mat='plastic_black',**info):
    """решётка z=0..depth: kind 'cells' — ячейки nx×ny с перемычками bar_ (draft — уклон стенок ячеек, мм); 'slats' — ny ламелей вдоль X с наклоном tilt° и mullions стоек; 'slots' — лист с nx×ny пазами. frame_ — ширина рамки, depth — глубина"""
    q=ring2(w,h,r); lo,hi=q.min(0),q.max(0); c=(lo+hi)/2; W,H=hi-lo-2*frame_; out=CrossSection([q]); P=[(c[0]-W/2+W*(i+.5)/nx,c[1]-H/2+H*(j+.5)/ny) for j in range(ny) for i in range(nx)]
    if kind=='slats':
        inn=rect2(W,H,max(0,r-frame_)).translate(tuple(c)); b=ext(out-inn,depth); g=math.radians(tilt or 0); wd=min(depth/max(.35,math.cos(g)),depth*1.5)*.98; s=on('yz',ext(rect2(bar_,wd,bar_*.45).rotate(tilt),W+1,-(W+1)/2))
        L=[s.translate((c[0],c[1]-H/2+H*(j+.5)/ny,depth/2)) for j in range(ny)]+[box(bar_,H+1,depth*.8,(c[0]-W/2+W*(i+1)/(mullions+1),c[1],depth*.1)) for i in range(mullions)]; b=union(b,L)^box(1e4,1e4,depth)
    else:
        cw,ch=W/nx-bar_,H/ny-bar_
        if kind=='slots': m=min(cw,ch); f=[CrossSection.square((max(cw-m,1e-3),max(ch-m,1e-3)),True).offset(m/2,JoinType.Round,2,8 if nx*ny>60 else 16)]
        else: f=[rect2(cw,ch,min(cw,ch)*.12 if rc is None else rc)]
        if draft: k=ext(f[0].offset(-draft,JoinType.Miter,2),depth+.02,-.01,scale=(cw/(cw-2*draft),ch/(ch-2*draft))); b=diff(ext(out,depth),[k.translate((x,y,0)) for x,y in P])
        else: b=ext(out-CrossSection.batch_boolean([f[0].translate(p) for p in P],OpType.Add),depth)
    return _sheet(b,depth,holes,mat,[(ext(out.simplify(.3)-rect2(W,H).translate(tuple(c)),depth),''),(box(W,H,depth*.3,(c[0],c[1],depth*.35)),'')],kind='grille',**info)
# ───────────── 8. косынки и кронштейны ─────────────
def gusset(a,b=None,t=3,c=None,k=None,flange=0,holes=(),arc=0,r=2,mat='paint_frame',**info):
    """косынка в плоскости XY: прямой угол в начале, катеты a вдоль +X и b вдоль +Y, толщина z=0..t; c — притупление концов, k — срез прямого угла (под сварку), arc — прогиб гипотенузы внутрь (мм), flange — отбортовка гипотенузы вверх (минус — вниз). Второе имя — gusset_plate"""
    b=b or a; c=min(a,b)*.12 if c is None else c; k=max(2,min(a,b)*.1) if k is None else k; A,E=np.array([a,c],float),np.array([c,b],float); d=unit(E-A); n=np.array([d[1],-d[0]]); f=abs(flange)
    m=[A+(E-A)*s-n*arc*4*s*(1-s) for s in np.linspace(0,1,9)[1:-1]] if arc and not f else []; w=[A+d*1.5,A+d*1.5+n*f,E-d*1.5+n*f,E-d*1.5] if f else []
    P=[(k,0),(a,0),A,*w,*m,E,(0,b),(0,k)]; R=[0,r,r]+([0,min(r,2),min(r,2),0] if f else [0]*len(m))+[r,r,0]; p=plate(P,t=t,r=R,holes=holes,mat=mat,**info)
    return fold(p,A[0],90 if flange>0 else -90,None,math.degrees(math.atan2(n[1],n[0])),A[1],t) if f else p
gusset_plate=gusset
def bracket(pts,w,t=3,r=None,holes=(),rc=0,side=1,ribs=(),darts=(),tr=None,mat='paint_frame',**info):
    """кронштейн из полосы шириной w (по Y, по центру), согнутой по ломаной pts=[(x,z),…] — это грань полосы, металл слева по ходу (side=−1 — справа); r — внутренний радиус гибов, rc — скругление концов.
    holes=[(участок,s,y,d…)]: номер прямого участка с нуля, s — от его начала, y — от середины, дальше как обычно: (0,20,0,9), (1,30,0,20,9) паз, (2,'rect',30,0,20,10). ribs=[(вершина,y,катет вперёд,катет назад)] — приварные рёбра в угол, darts=[(вершина,y,размер)] — выштампованные ребра-«зубы» на гибе. Нужна фигурная заготовка — plate(…) + fold(…)"""
    P=_A(pts,float); r=_rr(r,t); D=np.diff(P,axis=0); D=D/np.linalg.norm(D,axis=1)[:,None]; mk=lambda sh: on('xz',ext(CrossSection([_strip(P,t,r,side,sh)]),w,-w/2)); body=mk(False); sub=[];add=[];A0=[];A1=[]; v3=lambda q,y=0: (float(q[0]),float(y),float(q[1]))
    for i,h in enumerate(holes):
        g=int(h[0]); _,kd,p=_hole(h[1] if len(h)==2 and isinstance(h[1],(tuple,CrossSection)) else h[1:]); d=D[g]
        if kd=='2d': b=p.bounds(); s,y=(b[0]+b[2])/2,(b[1]+b[3])/2; c2=p.translate((-s,-y))
        else: s,y=p[:2]; c2=_h2(kd,[0,0]+p[2:],t)
        M=frame(v3(P[g]+d*s,y),v3(np.array([d[1],-d[0]])*side),v3(d)); c2=c2.mirror((0,1)) if M[1,1]<0 else c2; sub.append(tf(ext(c2,t*1.6+31,-t*1.6-.5),M)); a_,b_=_h3(kd,[0,0]+p[2:],t) if kd!='2d' else (None,None)
        if a_ is not None: sub.append(tf(a_,M))
        if b_ is not None: add.append(tf(b_,M))
        A0.append(M); A1.append(M@Tr(0,0,-t)@Rx(180))
    for o,d,q in((P[0],D[0],np.ravel(rc)[0]),(P[-1],-D[-1],np.ravel(rc)[-1])):
        q=min(float(q),w/2-.01)
        if q>0: K=rect2(q+1,w+2,0,((q-1)/2,0))-circ2(2*q,(q,w/2-q))-circ2(2*q,(q,-w/2+q))-rect2(2*q,w-2*q,0,(q,0)); sub.append(tf(ext(K,2*t+2,-t-1),frame(v3(o),v3((-d[1],d[0])),v3(d))))
    def corner(i):
        a,b=D[i],-D[i-1]; s=abs(a[0]*b[1]-a[1]*b[0]); q=(a+b)*t/max(s,.2); ins=((D[i-1][0]*D[i][1]-D[i-1][1]*D[i][0])>0)==(side>0); na=b-a*(a@b); nb=a-b*(a@b); return a,b,P[i]+(q if ins else 0),P[i]-(0 if ins else q),na/np.linalg.norm(na),nb/np.linalg.norm(nb)
    tr=tr or t; rib=[]
    for i,y,ra,rb in ribs: a,b,c0,_,na,nb=corner(i); u=r+1.5; kk=max(t,min(ra,rb)*.1); rib.append((np.array([na[0]+nb[0],0,na[1]+nb[1]])*28,on('xz',ext(CrossSection([_ccw(np.array([c0+a*u-na*.1,c0+a*ra-na*.1,c0+a*ra+na*kk,c0+b*rb+nb*kk,c0+b*rb-nb*.1,c0+b*u-nb*.1]))]),tr,-y-tr/2))))
    for i,y,e in darts:
        a,b,c0,c1,na,nb=corner(i); g=max(1.,min(e*.42,w/2-abs(y)-.6)); H=lambda c,o: hull(Manifold.hull_points([v3(c+a*e+na*o,y-g*.2),v3(c+a*e+na*o,y+g*.2),v3(c+b*e+nb*o,y-g*.2),v3(c+b*e+nb*o,y+g*.2),v3(c+(na+nb)*o,y-g),v3(c+(na+nb)*o,y+g)])); add.append(H(c0,-.15)); sub.append(H(c1,-.02))
    body=diff(body,sub); body=union(body,add) if add else body; B=[(body,mat)]
    if rib: B=[(body,SM(mat,'Кронштейн'))]+[(diff(b,body),SM(mat,'Ребро',v)) for v,b in rib]      # рёбра приварные — отдельные части
    return _mk(None,B,[(mk(True),mat)] if sum(b.num_tri() for b,_ in B)>260 else None,None,{'t':t,'h':t,'kind':'sheet','at':A0,'at2':A1,**info})
def _legs(holes,legs,dflt):
    out=[]
    for h in holes:
        if isinstance(h,CrossSection): raise ValueError('у кронштейна задайте отверстие числами или через bracket(…)')
        h=list(h); n=h.pop(0) if isinstance(h[0],str) and h[0] not in _KIND else dflt
        if n not in legs: raise ValueError(f'нет полки «{n}»; есть {list(legs)}')
        kd=[h.pop(0)] if isinstance(h[0],str) else []; out+=[(sg,*kd,o+g*h[0],*h[1:]) for sg,g,o in legs[n]]
    return out
def _ys(n,w,e): return list(n) if np.ndim(n) else [] if not n else [0.] if n==1 else list(np.linspace(-w/2+e,w/2-e,int(n)))
def bracket_L(a,b,w,t=4,r=None,holes=(),ribs=0,rib=None,darts=0,dart=None,rc=0,ang=90,tr=None,mat='paint_frame',**info):
    """уголок-кронштейн: полка a вдоль +X (z=0..t), полка b вверх (x=0..t), ширина w по Y; наружный угол в начале. holes: ('a',x,y,d) — x от угла, ('b',z,y,d) — z от угла; ribs — число рёбер (или список y), rib=(по a, по b); darts — число выштампованных «зубов», dart — их размер; ang — угол между полками"""
    c,s=math.cos(math.radians(ang)),math.sin(math.radians(ang)); tr=tr or t; ra,rb=rib or ((a-t)*.75,(b-t)*.75); dart=dart or min(a,b)*.4
    return bracket([(b*c,b*s),(0,0),(a,0)],w,t,r,_legs(holes,dict(a=[(1,1,0)],b=[(0,-1,b)]),'a'),rc,1,[(1,y,ra,rb) for y in _ys(ribs,w,tr/2)],[(1,y,dart) for y in _ys(darts,w,w/4)],tr,mat,**info)
def bracket_U(a,b,w,t=4,r=None,holes=(),a2=None,ribs=0,rib=None,rc=0,mat='paint_frame',**info):
    """П-образный кронштейн (вилка): дно b вдоль X по центру (z=0..t), щёки высотой a вверх (a2 — правая), ширина w по Y. holes: ('base',x,y,d), ('sides',z,y,d) — обе щеки, ('left'|'right',z,y,d); ribs — рёбра в углах, rib=(по дну, по щеке)"""
    a2=a2 or a; ra,rb=rib or (min(b*.3,a*.5),a*.5); Y=_ys(ribs,w,t/2)
    return bracket([(-b/2,a),(-b/2,0),(b/2,0),(b/2,a2)],w,t,r,_legs(holes,dict(base=[(1,1,b/2)],left=[(0,-1,a)],right=[(2,1,0)],sides=[(0,-1,a),(2,1,0)]),'base'),rc,1,[(1,y,ra,rb) for y in Y]+[(2,y,rb,ra) for y in Y],(),None,mat,**info)
def bracket_Z(a,h,b,w,t=4,r=None,holes=(),ang=90,darts=0,dart=None,rc=0,mat='paint_frame',**info):
    """Z-кронштейн: нижняя полка a от x=0 (z=0..t), стенка вверх под углом ang, верхняя полка b (верх на z=h), ширина w по Y. holes: ('a',x,y,d) — x от начала, ('web',s,y,d) — вдоль стенки снизу, ('b',x,y,d) — x от стенки"""
    e=(h-t)/math.tan(math.radians(ang)) if ang!=90 else 0; dart=dart or min(a,b,h)*.4; Y=_ys(darts,w,w/4)
    return bracket([(0,0),(a,0),(a+e,h-t),(a+e+b,h-t)],w,t,r,_legs(holes,dict(a=[(0,1,0)],web=[(1,1,0)],b=[(2,1,0)]),'a'),rc,1,(),[(1,y,dart) for y in Y]+[(2,y,dart) for y in Y],None,mat,**info)
def bracket_hat(b,h,f,w,t=3,r=None,holes=(),ang=90,rc=0,mat='paint_frame',**info):
    """омега-кронштейн из полосы: площадка b вдоль X на высоте h, лапки f на z=0..t, ширина w по Y. holes: ('top',x,y,d) — x от середины, ('feet',x,y,d) — обе лапки, x от стенки наружу, ('left'|'right',x,y,d)"""
    e=(h-t)/math.tan(math.radians(ang)) if ang!=90 else 0; y=b/2
    return bracket([(-y-e-f,t),(-y-e,t),(-y,h),(y,h),(y+e,t),(y+e+f,t)],w,t,r,_legs(holes,dict(top=[(2,1,y)],left=[(0,-1,f)],right=[(4,1,0)],feet=[(0,-1,f),(4,1,0)]),'top'),rc,-1,mat=mat,**info)
def strap(D,w=20,t=2,f=20,d=7,H=None,mat='zinc_white',**info):
    """скоба для трубы Ø D, лежащей на плоскости z=0 вдоль Y (ось на высоте H, по умолчанию D/2): полоса w×t, две лапки f с отверстиями Ø d (0 — без)"""
    zc=max(D/2 if H is None else H,2*t+.5); R=D/2+t; q=np.linspace(pi,0,_nseg(R,180)+1); Q=fillet2([(-R-f,t),(-R,t),(-R,zc)],[0,min(t,zc-t-.2),0],False); Q=np.vstack([Q[:-1] if zc-t>1e-6 else Q,np.stack([R*np.cos(q),zc+R*np.sin(q)],1),-Q[::-1][1:]*(1,-1)])
    b=on('xz',ext(CrossSection([_strip(Q,t,0,-1,True)]),w,-w/2)); rc=min(w/2-.01,6); K=ext(rect2(2*(R+f),w,rc),R*2+zc+9); X=(R+f*.5+1,-R-f*.5-1) if d else (); b=diff(b^K,[cyl(d,t+2,-1).translate((x,0,0)) for x in X]); return _mk(None,[(b,mat)],None,None,{'t':t,'h':t,'kind':'sheet','at':[Tr(x,0,t) for x in X],'at2':[Tr(x,0,0)@Rx(180) for x in X],**info})
# ───────────── 9. петли, замки, упоры, ручки ─────────────
Hinge=namedtuple('Hinge','a b pin')
def hinge(L,w=30,t=1.5,d=4,n=None,open=180,holes=None,dh=None,w2=None,kind='piano',r=None,gap=.5,mat='zinc_white',matp='steel',**info):
    """петля → Hinge(a,b,pin): ось вращения — ось X (y=0,z=0), длина L по центру; лист a к +Y, лист b к −Y (w, w2 — вылет от оси), низ листов z=−(d/2+t). open — угол раскрытия: 180 — развёрнута, 0 — сложена (b поднимается через +Z и ложится на a).
    kind 'piano' — рояльная (n звеньев по ≈28 мм, отверстия в ряд), 'card' — карточная (3 звена, скруглённые листы, ось с головками). holes — None (сами), число на лист или список (x,y,d…), y от оси; можно ((…),(…)) — разные для a и b"""
    R=d/2+t; w2=w2 or w; n=n or (3 if kind=='card' else max(3,2*int(round(L/56))+1)); q=L/n; r=(min(6,w*.2) if kind=='card' else 0) if r is None else r; dh=dh or (4.2 if w<36 else 5.5); y0=R+gap; sec=circ2(2*R,n=20)-circ2(d+.25,n=16)+rect2(y0+1,t,0,((y0+1)/2,-R+t/2))-rect2(R+.2,.25,0,(R*.6+.2,-R+t+.125))
    def leaf(w,ev,H):
        if H is None or np.ndim(H)==0:
            k=int(H or (4 if kind=='card' else max(2,round(L/75)+1))); y=(y0+w)/2; e=min(L*.16,20)
            H=[('cs',x,y+(0 if kind!='card' or w-y0<4.2*dh else (1 if i in(0,k-1) else -1)*(w-y0)*.17),dh,dh*1.95) for i,x in enumerate(np.linspace(-L/2+e,L/2-e,k))] if k else []
        c=shape2([(-L/2,y0),(L/2,y0),(L/2,w),(-L/2,w)],r=[0,0,r,r]); p=_sheet(ext(c,t),t,H,mat,None,kind='hinge',**info).tf(Tr(0,0,-R)); K=[on('yz',ext(sec,q-gap*(.5 if i in(0,n-1) else 1),-L/2+i*q+(0 if i==0 else gap/2))) for i in range(n) if i%2==(0 if ev else 1)]; p=fuse(p,K); p.low=[(ext(c,t,-R),mat)]+([(on('yz',cyl(2*R,L,-L/2,n=8)),mat)] if ev else []); return p
    Ha,Hb=holes if isinstance(holes,(tuple,list)) and len(holes)==2 and np.ndim(holes[0])!=0 and (len(holes[0])==0 or isinstance(holes[0][0],(tuple,list))) else (holes,holes)
    a=leaf(w,True,Ha); b=leaf(w2,False,Hb).mirror('y').tf(Rx(-(180-open))); s=cyl(d,L-(1 if kind!='card' else 0),-L/2+(.5 if kind!='card' else 0),n=16,c=0 if kind=='card' else .3)
    if kind=='card': c=rev([(0,-.02),(d*.49,-.02),(d*.49,.05),(R*.98,.05),(R*.98,d*.16),(R*.6,d*.42),(0,d*.46)],16); s=union(s,c.translate((0,0,L/2)),c.mirror((0,0,1)).translate((0,0,-L/2)))
    return Hinge(named(a,'Карта',(0,25,0)),named(b,'Карта',vec(Rx(-(180-open)),(0,-25,0))),named(Part(on('yz',s),matp,low=[(on('yz',cyl(d,L,-L/2,n=6)),matp)],kind='pin',d=d,L=L),'Ось',(min(L*1.05,90),0,0)))
def keyhole2(d=8,w=3.5,h=14):
    """контур ключевины (CrossSection): круг Ø d в начале и прорезь w вниз (−Y) на полную высоту h"""
    return circ2(d)+rect2(w,h-d/2,min(.6,w/4),(0,-(h-d/2)/2))
def escutcheon(D=36,t=2,H=4,hole=None,d=4,mat='chrome'):
    """накладка под ключ (розетка): диск Ø D на z=0 с выпуклой серединой высотой H, вырез hole (CrossSection, по умолчанию ключевина), два крепёжных отверстия Ø d"""
    b=rev([(0,0),(D/2,0),(D/2,t*.6),(D/2-t*.5,t),(D*.32,t),(D*.24,H-.5),(D*.21,H),(0,H)]); b=diff(b,ext(hole if hole is not None else keyhole2(D*.2,D*.09,D*.36).translate((0,D*.05)),H+2,-1),[cyl(d,H+2,-1).translate((x,0,0)) for x in(-D*.4,D*.4)] if d else []); return _mk(None,[(b,mat)],None,None,{'t':t,'kind':'sheet','at':[Tr(x,0,t) for x in(-D*.4,D*.4)] if d else []})
def _down(z): return Tr(0,0,z)@Rx(180)
def lock_cam(D=30,M=22,P=1.5,L=26,hh=4,key='tri',S=7,tongue=45,tw=16,tt=3,jog=0,a=0,lid=2,mat='zinc_white'):
    """замок крышки люка с язычком под спецключ → словарь body, axis, spring, nut, tongue, washer, nut2 (все на местах). Ось Z, z=0 — наружная грань крышки: головка Ø D×hh наружу (+Z), резьбовой ствол M×P длиной L внутрь.
    key: 'tri' трёхгранник, 'sq' квадрат, 'slot' шлиц, 'hex'; tongue,tw,tt — вылет, ширина и толщина язычка, jog — его отгиб к крышке, a° — поворот; lid — толщина крышки. Отверстие в крышке Ø M+0,5"""
    import fast as F_; dk=min(M*.56,12.5); ds=8 if M>=18 else 6; mt=6 if ds==8 else 5; pt_=1. if mt==6 else .8; sq=ds*.8; zc=-min(14,L*.55); q=(1-lid+L+2.2*P)
    br=F_.rod(M,P,L,c0=1.2).translate((0,0,-L))^box(M*.88,M+2,L+2,(0,0,-L-1))
    body=diff(union(cyl(D,hh,0,c=0,c2=min(1.4,hh*.35)),br,cyl(M*.86,3,-2.5)),cyl(dk+.4,hh-zc+1,zc),cyl(ds+.3,L+9,-L-1),rev([(0,hh-1),(dk/2+.2,hh-1),(dk/2+1.3,hh+.1),(0,hh+.1)]))
    kb={'tri':ngon2(3,S*1.0,90),'sq':ngon2(4,S*.86,45),'hex':ngon2(6,S)}.get(key); top=hh-1; h0=-2.5 if kb is not None else top
    ax=[cyl(dk,h0-zc-6.5,zc+6.5,c=.4),cyl(ds,L+zc+7.6,-L-.6),ext(ngon2(4,sq,45),tt+.6,-L-.6-tt+.05),F_.rod(mt,pt_,9.6,c0=.6).translate((0,0,-L-.6-tt-9.5))]+([ext(kb,top-h0+.1,h0-.1)^cyl(dk*.93,99,-50)] if kb is not None else []); ax=union(ax)
    if key=='slot': ax=ax-box(dk+1,1.8,3,(0,0,top-2.6))
    sp=pipe(helix(dk-1.7,5.2/4.6,4.6,zc+.6,n=12),1.1,r=0,n=6)
    c=shape2([(-tw*.55,-tw*.55),(tw*.4,-tw*.55),(tongue*.55,-tw*.5),(tongue,-tw*.36),(tongue,tw*.36),(tongue*.55,tw*.5),(tw*.4,tw*.55),(-tw*.55,tw*.55)],r=[tw*.4,2,4,3,3,4,2,tw*.4]); tg=plate(c,t=tt,holes=[('sq',0,0,sq+.2)],mat=mat)
    if jog: g=45 if jog>0 else -45; tg=fold(tg,tw*.75,g,tt*.6,t=tt); u=abs(jog)*math.sqrt(2); F=Tr(tw*.75,0,tt if g<0 else 0)@Ry(-g)@Tr(0,0,-tt if g<0 else 0); tg=fold(tg.tf(inv(F)),u,-g,tt*.6,t=tt).tf(F) if u+tw*.75<tongue*.8 else tg
    zt=-L-.6; rz=Rz(a); px=union(cyl(dk,top-zc-6.5,zc+6.5,n=16),cyl(ds,L+zc+7.6,-L-.6,n=16),ext(ngon2(4,sq,45),tt+.6,zt-tt+.05),cyl(mt-1.3*pt_,9.6,zt-tt-9.5,n=16)); pb=union(cyl(D,hh,n=20),cyl(M-1.3*P,L+.1,-L,n=20))-cyl(dk+.4,hh-zc+1,zc,n=20)-cyl(ds+.3,L+9,-L-1,n=20)
    d_=dict(body=Part(body,mat,low=[(cyl(D,hh,n=14)+cyl(M*.92,L,-L,n=10),mat)],proxy=pb,kind='lock',h=hh),axis=Part(ax,'zinc_white',low=[(cyl(dk,hh,-1,n=8)+cyl(ds,L+tt+9,-L-tt-9,n=6),'zinc_white')],proxy=px,kind='lock').tf(rz),spring=Part(sp,'spring',low=[(tube(dk-.6,dk-2.8,6.2,zc+.1,n=8),'spring')],kind='spring'),nut=F_.nut(M,P,kind='round',D=M+10,m=6,mat=mat).tf(_down(-lid)@Rz(-360*((q/P)%1))),tongue=tg.tf(Tr(0,0,zt-tt)@Rz(a)),washer=F_.washer(mt,mat=mat).tf(_down(zt-tt)),nut2=F_.nut(mt,mat=mat).tf(_down(zt-tt-F_.washer(mt).info['h'])))
    N=dict(body=('Корпус',0),axis=('Личинка',L+22),spring=('Пружина',L*.55+10),nut=('Гайка корпуса',-L-6),tongue=('Язычок',-L*.6-18),washer=('Шайба',-L*.6-28),nut2=('Гайка язычка',-L*.6-38)); return {k:named(v,N[k][0],(0,0,N[k][1])) for k,v in d_.items()}
def latch(W=62,H=44,T=20,out=14,bw=14,d=5.2,flange=11,mat='zinc_white'):
    """защёлка накладная → словарь body, bolt: привалочная плоскость z=0, коробчатый корпус со скосами вверх (+Z), язычок со скошенным носом выходит за край фланца по +X на out; 4 отверстия Ø d; ползун сверху"""
    fl=plate(W+2*flange,H,2,6,holes=[('cs',x,y,d,d*1.9) for x in(-W/2-flange/2+.5,W/2+flange/2-.5) for y in(-H/2+7,H/2-7)],mat=mat); h0=contour_body(shape2(W,H*.86,6),[(0,1.9),(0,T*.62),(-T*.38*.8,T)]); zb=2.2; hb=T*.5; x1=W/2+flange
    ch=box(W+99,bw+.6,hb+.6,(-W*.32,0,zb-.3),'lcl'); sl=ext(slot2(W*.42,7.4,0,(-W*.05,0)),T+2,zb); body=[(fl.bodies[0][0],SM(mat,'Основание')),(diff(h0,ch,sl,fl.bodies[0][0]),SM(mat,'Кожух',(0,0,T+12)))]
    q=on('xz',ext(CrossSection([_ccw(np.array([(-W*.3,zb),(x1+out,zb),(x1+out,zb+hb*.25),(x1+out-hb*.75,zb+hb),(-W*.3,zb+hb)]))]),bw,-bw/2)); kn=union(cyl(6.6,T-zb-hb+3,zb+hb-1),rev([(0,T+1.2),(6,T+1.2),(6.8,T+2.2),(6.8,T+5),(5.6,T+6.5),(0,T+7)])).translate((-W*.05,0,0)); r=_mk(fl,body,[(box(W+2*flange,H,2),mat),(contour_body(shape2(W,H*.86),[(0,1.9),(0,T*.62),(-T*.3,T)]),mat)],None); r.info.update(kind='lock',h=2); return dict(body=r,bolt=Part([(q,SM('steel','Ригель',(0,0,T*.4+4))),(diff(kn,q),SM('steel','Ползун',(0,0,2*T+24)))],kind='lock'))
def lock_door(W=86,H=58,T=18,mat='zinc_white'):
    """замок двери роторный → словарь body, rotor, lever: привалочная плоскость z=0, корпус вверх (+Z); торцевая планка на x=W/2 (снаружи — ротор), рычаг выключения сверху"""
    P=[(-W/2,-H*.32),(-W*.3,-H/2),(W/2,-H/2),(W/2,H/2),(-W*.18,H/2),(-W/2,H*.18)]; b=contour_body(fillet2(P,5),[(0,0),(0,T-2.5),(-2.5,T)]); fp=on('yz',ext(rect2(H+8,T+14,4,(0,(T+14)/2-7)),3,W/2-1)); X=[(H*.38,T+2.5),(-H*.38,T+2.5),(-H*.4,2.5)]; hs=[on('yz',cyl(6.5,9,W/2-4)+rev([(0,2),(3.2,2),(6.4,5.2),(0,5.2)]).translate((0,0,W/2-3))).translate((0,y,z)) for y,z in X]
    cr=[tf(rev([(0,0),(4.4,0),(4.2,1),(2.4,2.2),(0,2.4)],14),Tr(x,y,T-.05)) for x,y in((-W*.3,-H*.18),(W*.3,-H*.3),(W*.25,H*.3))]; sl=box(34,24,12.4,(W/2-15.5,0,T/2-6.2),'lcl'); body=[(diff(b,hs,sl,fp),SM(mat,'Корпус')),(diff(fp,hs,sl),SM(mat,'Планка',(28,0,0)))]+[(diff(q,b),SM(mat,'Заклёпка',(0,0,22))) for q in cr]
    Tq=Tr(W/2-3,0,T/2-4.5)@Rz(20); ro,ra=[tf(q,Tq) for q in(union([ext(slot2(13,5.4,0,(4.6,0)),9).rotate((0,0,72*i)) for i in range(5)])-cyl(9,30,-9),cyl(9,11.6,-1.3))]; lv=plate([(-9,-7),(30,-5),(44,-9),(44,3),(28,6),(-9,7)],t=2.5,r=4,holes=[(0,0,6.2),(38,-3,4.5)],mat=mat).tf(Tr(-W*.12,H*.05,T+.3)@Rz(125)); lv=named(lv,'Рычаг',(0,0,16))+named(Part(rev([(0,0),(5.5,0),(5,1.5),(2.6,2.6),(0,2.8)],14).translate((-W*.12,H*.05,T+2.8)),'steel'),'Ось рычага',(0,0,32))
    for k in('at','at2'): lv.info[k]=lv.info[k][1:]      # первое отверстие занято осью
    return dict(body=Part(body,low=[(ext(shape2(P),T),mat),(fp,mat)],kind='lock',at=[frame((W/2+2,y,z),(1,0,0)) for y,z in X]),rotor=Part([(ro,SM('steel_dark','Ротор',(26,0,0))),(ra,SM('steel_dark','Ось ротора',(26,0,18)))],kind='lock'),lever=lv)
def striker(kind='pin',w=40,h=60,t=4,d=10,out=26,mat='zinc_white'):
    """ответная часть замка, привалочная плоскость z=0: 'pin' — палец с буртиком на пластине w×h, 'loop' — скоба из прутка Ø d, 'plate' — пластина с окном, 'angle' — уголок-упор с окном (полка вверх на out)"""
    if kind=='angle': return bracket_L(h*.6,out,w,t,holes=[('a','cs',h*.36,y,6.5,12.5) for y in(-w*.28,w*.28)]+[('b','rect',out*.55,0,out*.42,w*.5,2)],rc=4,mat=mat,kind='lock')
    H=[('cs',0,y,6.5,12.5) for y in(-h*.36,h*.36)]; p=plate(w,h,t,6,holes=H+([('rect',0,0,w*.45,h*.36,3)] if kind=='plate' else []),ch=.4,mat=mat); p.info['kind']='lock'
    q=named(p,'Пластина')
    if kind=='pin': return q+named(Part(rev([(0,t),(d*.75,t),(d*.75,t+2),(d/2,t+3),(d/2,out-4),(d*.78,out-3),(d*.78,out-.8),(d*.68,out),(0,out)]),'steel'),'Палец',(0,0,24))
    if kind=='loop': return q+named(Part(pipe([(0,-h*.2,t),(0,-h*.2,out-d/2),(0,h*.2,out-d/2),(0,h*.2,t)],d,r=d*.9),'steel'),'Скоба',(0,0,24))
    return p
def stay(L1=160,L2=None,w=18,t=3,d=8.2,open=150,slot=0,mat='zinc_white'):
    """складной упор крышки из двух звеньев → словарь a, b, pin: ось первого ушка — Z в начале, звено a вдоль +X (z=0..t), звено b сверху (z=t..2t) от шарнира (L1,0,·), open — угол в шарнире (180 — в линию, 0 — сложен); slot — длина паза у дальнего ушка. Рамки ушек — info['at']"""
    L2=L2 or L1; c=lambda L,s: slot2(L+s+w,w,0,((L+s)/2,0))
    def lk(L,s): return plate(c(L,s),t=t,holes=[(0,0,d),(L,0,s+d,d) if s else (L,0,d)],ch=.4,mat=mat)
    k=rev([(0,-1.6),(d*.55,-1.6),(d*.8,-.4),(d*.8,0),(d/2-.05,0),(d/2-.05,2*t),(d*.8,2*t),(d*.8,2*t+.4),(d*.55,2*t+1.6),(0,2*t+1.6)],16); T=Tr(L1,0,0); return dict(a=named(lk(L1,0),'Звено'),b=named(lk(L2,slot).tf(T@Tr(0,0,t)@Rz(180-open)),'Звено',(0,0,14)),pin=named(Part(k.translate((L1,0,0)),'steel',kind='rivet'),'Заклёпка',(0,0,34)))
def stay_gas(L=320,D=18,dr=8,body=.55,mat='paint_black'):
    """газовый упор между центрами шаровых шарниров: от начала вдоль +Z на L; Ø цилиндра D (доля длины body), шток dr; на концах — чашки под шар Ø 10, оси шаров вдоль +X"""
    b=L*body; c=rev([(0,14),(D*.3,14),(D/2,17),(D/2,b-4),(D/2-1.4,b-1),(dr/2+1.2,b),(0,b)],seg(D/2)); s=cyl(dr,L-b-13.99,b); e=lambda z,g: union(tf(cyl(14,11,-5.5,c=1),Tr(0,0,z)@Ry(90)),cyl(8,14,z if g>0 else z-14))-tf(cyl(10.2,20,0),Tr(0,0,z)@Ry(90))-ball(10.2,(0,0,z),16); sx=(L-b)*.6; return Part([(c,SM(mat,'Цилиндр')),(s,SM('chrome','Шток',(0,0,sx))),(e(0,1),SM('plastic_black','Наконечник',(0,0,-26))),(e(L,-1),SM('plastic_black','Наконечник',(0,0,sx+26)))],kind='stay',L=L)
def buffer(kind='mush',D=22,h=12,d=8,tp=2,L=18,mat='rubber'):
    """резиновый буфер/упор на плоскости z=0 (рабочий торец вверх): 'mush' — грибок с ножкой-защёлкой в отверстие Ø d листа tp; 'stud' — конус с шайбой и шпилькой M d длиной L вниз; 'screw' — цилиндр под винт с утопленной шайбой; 'block' — брусок D×D*0,6×h с двумя отверстиями Ø d"""
    if kind=='mush': return Part(rev([(0,h),(D*.28,h*.97),(D*.42,h*.78),(D/2,h*.35),(D/2,.8),(D/2-.8,0),(d/2,0),(d/2,-tp),(d*.7,-tp-1.6),(d*.5,-tp-d*.8),(d*.3,-tp-d),(0,-tp-d)]),mat,kind='buffer',h=h)
    if kind=='block': return plate(D,D*.6,h,3,holes=[('cb',x,0,d*.7,d*1.3,h*.5) for x in(-D*.28,D*.28)],ch=1,mat=mat)
    if kind=='screw': return Part([(diff(rev([(0,0),(D/2-.6,0),(D/2,.6),(D*.44,h-1.5),(D*.38,h),(0,h)]),cyl(d*2.1,h,h*.5),cyl(d,h*3,-h)),SM(mat,'Буфер')),(tube(d*2,d,1.2,h*.5),SM('zinc','Шайба',(0,0,h+6)))],kind='buffer',h=h*.5+1.2)
    import fast as F_; P={6:1.,8:1.25,10:1.5,12:1.75}.get(d,1.); return Part([(rev([(0,1.9),(D/2-.3,1.9),(D/2,2.6),(D*.4,h-2),(D*.34,h),(0,h)])-cyl(D*.96,2,c=.3),SM(mat,'Буфер')),(cyl(D*.96,2,c=.3),SM('zinc','Шайба',(0,0,-12))),(F_.rod(d,P,L,c0=.8).translate((0,0,-L)),SM('zinc','Шпилька',(0,0,-26)))],kind='buffer',h=h)
def handle_bow(L=160,H=45,d=12,r=None,feet='flange',dh=5.5,mat='chrome',**info):
    """ручка-скоба/поручень из прутка Ø d: концы на плоскости z=0 в x=±L/2, высота H; feet: 'flange' — овальные фланцы с двумя потайными отверстиями Ø dh (рамки в info['at']), 'thread' — резьбовые отверстия M dh в торцах, 'weld' — просто торцы"""
    r=min(H*.6,L*.3) if r is None else r; fl=[]; b=pipe([(-L/2,0,0),(-L/2,0,H-d/2),(L/2,0,H-d/2),(L/2,0,0)],d,r=r); at=[]
    if feet=='flange':
        q=2.1*d+dh; f=contour_body(slot2(q+2*dh+2,1.8*d,90),[(0,0),(0,2.4),(-1.2,3.8)]); at=[Tr(x,y,3.8) for x in(-L/2,L/2) for y in(-q/2+dh*.1,q/2-dh*.1)]; q=[drill(diff(mv(f,x),b),at,dh,cs=dh*1.9) for x in(-L/2,L/2)]; b=drill(b,at,dh,cs=dh*1.9); fl=[(x,SM(mat,'Фланец',(0,0,-18))) for x in q]
    elif feet=='thread': import fast as F_; at=[_down(0)@Tr(x,0,0) for x in(-L/2,L/2)]; b=F_.tapped(b,at,int(dh),h=min(15,H*.4))
    return _mk(None,[(b,SM(mat,'Скоба') if fl else mat)]+fl,None,None,{'kind':'handle','at':at,'h':3.8,**info})
def handle_strap(L=220,H=32,w=24,t=4,f=30,d=6,mat='vinyl',**info):
    """ременная ручка: лента w×t дугой высотой H, концы f лежат на z=0 (отверстия Ø d), по X длина L"""
    e=(L-2*f)*.2; return bracket([(-L/2,0),(-L/2+f,0),(-L/2+f+e,H-t),(L/2-f-e,H-t),(L/2-f,0),(L/2,0)],w,t,min(H*.8,e*.9),[(0,f*.45,0,d),(4,f*.55,0,d)] if d else (),w*.35,1,mat=mat,**{'kind':'handle',**info})
def handle_cap(w=28,L=40,h=9,t=2,d=6,mat='chrome'):
    """наконечник-накладка на конец ременной ручки/штапика: крышечка L×w×h на z=0, открыта со стороны +X, отверстие Ø d под винт"""
    b=contour_body(fillet2([(-L/2,-w/2),(L/2,-w/2),(L/2,w/2),(-L/2,w/2)],[w*.4,1,1,w*.4]),[(0,0),(0,h-2.5),(-.8,h-.8),(-2.5,h)]); b=b-rbox(L,w-2*t,h-t,min(4,w*.3),(t+.01,0,-.01),'ccl'); return _punch_part(b,[(-L*.08,0,d)] if d else [],h,mat)
def _punch_part(b,holes,t,mat): return _sheet(b,t,[('cs',*h,h[-1]*1.9) for h in holes],mat,None,kind='handle')
def handle_door(L=170,w=32,H=40,button=True,mat='chrome'):
    """наружная ручка двери: основание-накладка L×w на z=0, скоба высотой H вдоль X, на +X — тумба с кнопкой и ключевиной"""
    b=contour_body(slot2(L,w),[(0,0),(0,3),(-1.2,4.4),(-3,5)]); x0,x1=-L*.36,L*.31; g=bar(sec_flat,[(x0,0,3),(x0,0,H-6),(x1-8,0,H-6),(x1,0,H-10),(x1,0,3)],args=dict(h=10,b=w*.62,r=4),c=True,rp=[0,16,10,12,0],mat=mat).bodies[0][0]
    B=[(b,SM(mat,'Основание')),(g-b,SM(mat,'Скоба',(0,0,22)))]
    if button: x2=L*.5-w*.5; c=rev([(0,4.5),(w*.43,4.5),(w*.41,13),(w*.37,14.5),(w*.29,14.5),(w*.29,11),(0,11)]).translate((x2,0,0)); k=rev([(0,11),(w*.28,11),(w*.28,20),(w*.25,21.5),(0,21.5)]).translate((x2,0,0))-ext(rect2(1.6,8,.3,(x2,0)),5,19); B+=[(diff(c,b,g),SM(mat,'Корпус замка',(0,0,22))),(k,SM('steel','Кнопка',(0,0,44)))]
    return Part(B,low=[(ext(slot2(L,w),5),mat),(box(x1-x0,w*.6,10,((x0+x1)/2,0,H-11)),mat)],kind='handle',h=5)
def handle_lever(L=115,D=52,H=48,w=18,t=10,bend=12,mat='chrome'):
    """рычажная ручка: розетка Ø D на z=0, шейка вдоль +Z, рычаг вдоль +X длиной L на высоте H с отгибом конца bend к двери"""
    n=seg(D/2); sh=rev([(0,1.5),(w*.5,1.5),(w*.5,H-t/2),(0,H-t/2)],n); b=rev([(0,0),(D/2,0),(D/2,4),(D/2-2,6.5),(D*.24,8),(D*.2,11),(w*.5,12),(0,12)],n)-sh; g=bar(sec_flat,[(-w*.1,0,H-t/2),(L*.45,0,H-t/2),(L-8,0,H-t/2-bend*.8),(L,0,H-t/2-bend)],args=dict(h=[(0,t),(L,t*.7)],b=[(0,w),(L,w*.9)],r=t*.33),flat='mid',rp=[0,60,10,0],mat=mat).bodies[0][0]; lo,hi=bbox(g); r_=union(sh,g.translate((0,0,-t/2)),cyl(w*1.02,t*1.02,H-t*1.01,c=2)); return Part([(r_,SM(mat,'Рычаг',(0,0,24))),(b,SM(mat,'Розетка'))],kind='handle')
# ───────────── 10. стёкла ─────────────
def glass(w,h=None,r=60,t=5,R=None,Ry=None,ch=.6,holes=(),mat='glass',**info):
    """стекло z=0..t с фаской кромки ch: контур (w,h,r) или любой; R — радиус гнутья вдоль X (концы уходят вниз, выпукло к +Z), Ry — вдоль Y; holes — как у plate. Сложная кривизна — warp_to(glass(…),f)"""
    P=ring2(w,h,r); b=contour_body(P,[(-ch,0),(0,ch),(0,t-ch),(-ch,t)] if ch else [(0,0),(0,t)]); p=_sheet(b,t,holes,mat,[(ext(CrossSection([P]).simplify(.4),t),'')],kind='glass',**info); p=bend_x(p,R) if R else p; return bend_y(p,Ry) if Ry else p
# ───────────── 11. библиотека сечений ─────────────
def _pc(cs,mat,t=2,eps=.03): return [Sec(cs.simplify(eps).to_polygons(),t,0,{'top':('y',cs.bounds()[3],1),'bot':('y',cs.bounds()[1],-1),'web':('z',cs.bounds()[0],-1),'front':('z',cs.bounds()[2],1)},'z',mat)]
def _pg(pts,r=0,k=2): return CrossSection([_ccw(fillet2(pts,r,True,k))],FillRule.NonZero)
def _bx(y0,z0,y1,z1): return rect2(y1-y0,z1-z0,0,((y0+y1)/2,(z0+z1)/2))
def _hgeo(tg,tp,g,dg,dp,H): return tp/2,H/2,-g/2
def _pH(tg=5,tp=2,g=7,dg=10,dp=9,H=17,lock=True,mat='rubber'):
    zm,e,c=_hgeo(tg,tp,g,dg,dp,H); a,b=tp/2,tg/2; up=[(1.2,e),(c+1.5,e),(c+1.5,e-1.9),(c+2.6,e-2.9),(c+1.9,e-5),(c-1.9,e-5),(c-2.6,e-2.9),(c-1.5,e-1.9),(c-1.5,e),(-g-1.2,e)] if lock else [(1.2,e),(-g-1.2,e)]
    P=[(-.3,-a),(-.3,a),(dp,a+.1),(dp,a+1.5),(dp-3.2,e-1.2),*up,(-g-dg+3.2,e-1.2),(-g-dg,b+1.5),(-g-dg,b+.1),(-g+.3,b),(-g+.3,-b),(-g-dg,-b-.1),(-g-dg,-b-1.5),(-g-dg+3.2,1.2-e),(-g-1.2,-e),(1.2,-e),(dp-3.2,1.2-e),(dp,-a-1.5),(dp,-a-.1)]
    return _pc(_pg(P,[0,0,0,.8,1.5,1]+([0,0,0,0,0,0,0,0] if lock else [])+[1,1.5,.8,0,0,0,0,.8,1.5,1,1,1.5,.8,0],1).translate((0,zm)),mat)
def _plock(tg=5,tp=2,g=7,dg=10,dp=9,H=17,mat='rubber_grey'):
    zm,e,c=_hgeo(tg,tp,g,dg,dp,H); return _pc(_pg([(c-1.7,e-4.8),(c+1.7,e-4.8),(c+2.4,e-2.9),(c+1.35,e-2),(c+1.35,e+.05),(c+3.1,e+.05),(c+2.4,e+1.5),(c,e+2),(c-2.4,e+1.5),(c-3.1,e+.05),(c-1.35,e+.05),(c-1.35,e-2),(c-2.4,e-2.9)],[.6,.6,.4,0,0,.3,.8,2,.8,.3,0,0,.4],1).translate((0,zm)),mat)
def _pU(tg=5,d=9,wb=3.2,wl=2.2,mat='rubber'): return _pc(_pg([(wb,-wl),(wb,tg+wl),(-d,tg+wl-.8),(-d,tg+.1),(.3,tg),(.3,0),(-d,-.1),(-d,.8-wl)],[1.2,1.2,.6,0,0,0,0,.6]),mat)
def _pguide(tg=5,d=11,wb=2.5,wl=1.6,gap=1.6,mat='rubber'):
    a=-gap;b=tg+gap; return _pc(_pg([(wb,a-wl),(wb,b+wl),(-d,b+wl),(-d-.6,b+.2),(3-d,tg+.05),(3.7-d,tg+.5),(2.6-d,b),(-d*.42,b),(1-d*.42,tg+.05),(1.7-d*.42,tg+.5),(.7-d*.42+1.2,b),(.3,b),(.3,a),(.7-d*.42+1.2,a),(1.7-d*.42,-.5),(1-d*.42,-.05),(-d*.42,a),(2.6-d,a),(3.7-d,-.5),(3-d,-.05),(-d-.6,a-.2),(-d,a-wl)],[.8,.8,.5]+[0]*18+[.5]),mat)
def _clip(tp,d,wl,wb):
    e=.35; lo=[(d,-.25),(d-2,0),(d-2.5,-e),(d*.45,-e),(d*.45-1.6,0),(d*.45-2.1,-e),(-.2,-e)]; return _pg([(-wb,-wl),(d,-wl+.5),*lo,*[(y,tp-z) for y,z in lo[::-1]],(d,tp+wl-.5),(-wb,tp+wl)],[min(wl,wb)*.7]+[0]*16+[min(wl,wb)*.7])
def _pkant(tp=2,d=9,wl=1.6,wb=2.2,mat='rubber'): return _pc(_clip(tp,d,wl,wb),mat)
def _pdoor(tp=3,d=11,D=13,wt=1.8,side='z',mat='rubber'):
    c=_clip(tp,d,2,2.6); o=(d*.32,tp+2+D/2-.9) if side=='z' else (-2.6-D/2+.9,tp/2); q=circ2(D,o,18); return _pc((c+q)-circ2(D-2*wt,o,14),mat)
def _pD(w=12,h=11,wt=1.8,mat='rubber'): a=w/2; f=lambda q: _pg([(-a+q,q),(a-q,q),(a-q,h*.45),(a*.62,h-q),(-a*.62,h-q),(-a+q,h*.45)],[.6,.6,h*.3,h*.35,h*.35,h*.3],3); return _pc(f(0)-f(wt),mat)
def _pbulb(D=11,L=14,wt=1.8,tb=2.2,mat='rubber'): return _pc(circ2(D,(0,D/2),18)+_bx(0,0,D/2+L,tb)-circ2(D-2*wt,(0,D/2),14),mat)
def _pcord(d=6,mat='rubber'): return _pc(circ2(d,n=max(8,min(20,seg(d/2)))),mat)
def _pfin(w=10,h=1.8,d=8,s=1.6,b=3.2,mat='rubber_grey'):
    P=[(-w/2,0),(-s/2,0)]+[q for i in range(3) for q in((-s/2,-1.2-i*(d-1.6)/3),(-b/2,-1.7-i*(d-1.6)/3),(-s/2,-2.7-i*(d-1.6)/3))]; P+=[(-s/3,-d)]; P=P+[(-y,z) for y,z in P[::-1]]; n=len(P); return _pc(_pg(P+[(w*.3,h),(-w*.3,h)],[.3]+[0]*(n-2)+[.3,h*1.5,h*1.5]),mat)
def _pT(tp=10,h=2.2,d=8,s=2.4,mat='rubber'): return _pc(_pg([(-h,.8),(-h*.4,0),(0,0),(0,tp/2-s/2),(d*.4,tp/2-s/2),(d*.5,tp/2-s),(d*.75,tp/2-s/2),(d,tp/2-s*.3),(d,tp/2+s*.3),(d*.75,tp/2+s/2),(d*.5,tp/2+s),(d*.4,tp/2+s/2),(0,tp/2+s/2),(0,tp),(-h*.4,tp),(-h,tp-.8)],[h*.4,h*.3]+[0]*12+[h*.3,h*.4]),mat)
def _pcover(w=26,h=6,t=1.5,mat='plastic_grey'): a=w/2; return _pc(_pg([(-a+3,1.6),(-a+2.6,0),(-a+1,0),(-a,1.4),(-a+.4,h-1),(-a+2.5,h),(a-2.5,h),(a-.4,h-1),(a,1.4),(a-1,0),(a-2.6,0),(a-3,1.6),(a-t-.3,1.8),(a-t-.6,h-t),(-a+t+.6,h-t),(-a+t+.3,1.8)],[0,.4,.4,0,1,2,2,1,0,.4,.4,0,0,.8,.8,0],1),mat)
def _parch(tp=2,w=34,d=11,t=3.2,mat='rubber'): return _pc(_clip(tp,d,1.8,2.4)+_pg([(-2.4,tp),(1.6,tp+1),(1.2,tp+w*.6),(-1.4,tp+w),(-3.4,tp+w-.6),(-2.4-t*.3,tp+w*.55)],[0,0,6,.9,.9,8]),mat)
def _pshtapik(w=16,h=13,t=1.3,mat='alu'): return [Sec(_strip([(w*.62,2.6),(w*.62,0),(0,0),(0,h*.5),(w*.34,h),(w,h),(w,h-3.2)],t,.7,-1),t,.7,{'bot':('y',0,-1),'top':('y',h,1),'web':('z',0,-1)},'bot',mat)]
def _pstrip(w=30,h=5,t=1.1,mat='alu'):
    a=np.linspace(-1,1,9); P=[(-w/2+2.2,0),(-w/2,0),*[(x*w/2,h*(.45+.55*(1-x*x))) for x in a],(w/2,0),(w/2-2.2,0)]; return [Sec(_strip(P,t,0,-1,True),t,0,{'top':('y',h,1),'bot':('y',0,-1)},'top',mat)]
def _pmolding(w=24,h=9,t=1,mat='chrome'):
    a=np.linspace(180,0,10); P=[(-w/2+2.6,0),*[(w/2*math.cos(math.radians(q)),h*math.sin(math.radians(q))**.8) for q in a],(w/2-2.6,0)]; return [Sec(_strip(P,t,0,-1,True),t,0,{'top':('y',h,1),'bot':('y',0,-1)},'top',mat)]
def _pdrip(h=22,g=13,lip=6,t=1.2,mat='paint_body'): return [Sec(_strip([(h,t),(0,t),(-1.2,g),(lip,g+1.5)],t,1.5,1),t,1.5,{'bot':('y',0,-1),'top':('y',t,1)},'top',mat)]
def _pstep(b=45,h=28,t=2.5,n=6,mat='alu'): return _pc(CrossSection.batch_boolean([_pg([(b,h-t),(b,h),(0,h),(0,0),(t,0),(t*.8,h-t)],[.4,.4,t*1.2,.4,.4,t*.6])]+[_bx(4+i*5,h-.1,6.4+i*5,h+1.3) for i in range(n)],OpType.Add),mat,t)
def _pcorner(h=30,b=30,t=2,n=3,mat='alu'): return _pc(CrossSection.batch_boolean([_pg([(0,0),(b,0),(b,t),(t,t),(t,h),(0,h)],[t*.8,.3,.3,t*.8,.3,.3])]+[_bx(5+i*6,t-.1,6.6+i*6,t+.9) for i in range(n)],OpType.Add),mat,t)
def _pframe(b=20,W=38,t=1.6,f=12,n=2,mat='alu'):
    q=(W-t)/n; return _pc(CrossSection.batch_boolean([_bx(-t,0,0,W),_bx(-.1,W-t,f,W)]+[_bx(-b,i*q,0,i*q+t) for i in range(n+1)]+[_bx(-b,i*q-(.9 if i else 0),-b+1.4,i*q+t+(.9 if i<n else 0)) for i in range(n+1)],OpType.Add),mat,t)
def _prail(b=42,h=26,t=1.8,mat='alu'): o=_pg([(0,0),(b*.55,0),(b*.55,h-t*2-3),(b,h-t*2-3),(b,h-t-3),(b*.62,h-t-3),(b*.62,h),(b*.3,h),(0,h*.55)],[3,.6,0,.4,.4,0,.6,10,8],3); i=_pg([(t,t),(b*.55-t,t),(b*.55-t,h-t),(b*.33,h-t),(t,h*.55)],[1.5,.4,.4,8,6],3); return _pc(o-i,mat,t)
def _pfloor(w=38,h=6,mat='plastic_grey'): a=w/2; return _pc(_pg([(-a,0),(a,0),(a,.8),(a*.55,h*.8),(0,h),(-a*.55,h*.8),(-a,.8)],[0,0,0,9,20,9,0])-_bx(-a*.5,-1,a*.5,1.2)+_bx(-3.4,-7,-1.9,1.5)+_bx(1.9,-7,3.4,1.5),mat,1.5)
def _pleaf(D=30,L=34,wt=3,f=22,mat='rubber'): return _pc((_pg([(0,-D/2),(L-D*.4,-D/2),(L,-D*.2),(L,D*.2),(L-D*.4,D/2),(0,D/2)],[1,D*.3,D*.3,D*.3,D*.3,1],3)-_pg([(wt,wt-D/2),(L-D*.4,wt-D/2),(L-wt,-D*.18),(L-wt,D*.18),(L-D*.4,D/2-wt),(wt,D/2-wt)],[1,D*.22,D*.22,D*.22,D*.22,1],3))+_bx(-7,-2.4,.5,2.4)+_pg([(-10,-f/2),(-6.6,-f/2),(-6.6,f/2),(-10,f/2)],1),mat,wt)
def _pbrush(b=14,h=26,t=3,mat='rubber'): return _pc(_pg([(0,0),(b*.5,0),(b*.5,t),(t+.5,t+1),(t*.8,h*.7),(t*1.8,h),(t*1.8-1.4,h+.4),(0,h*.68)],[1,.6,.6,2,6,.4,.4,6]),mat,t)
PROFILES={   # вид: (функция, что это)
 'H':(_pH,'Н-образный уплотнитель стекла: кромка проёма y=0, лист y>0 z=0..tp, стекло y<−g; tg tp g dg dp H lock'),'lock':(_plock,'замковый шнур в паз Н (те же размеры и тот же контур)'),'glassU':(_pU,'П-образный на кромку стекла: стекло y<0, z=0..tg; tg d'),
 'guide':(_pguide,'направляющая подвижного стекла с усиками: стекло y<0, z=0..tg'),'kant':(_pkant,'П-образный кант на кромку листа: лист y>0, z=0..tp'),'door':(_pdoor,'дверной: зажим на отбортовку (лист y>0, z=0..tp) + трубка Ø D; side z|y'),'arch':(_parch,'окантовка арки: зажим на лист + юбка w наружу (+z)'),
 'D':(_pD,'трубчатый Д-образный на плоскость z=0; w h'),'bulb':(_pbulb,'Р-образный: трубка + хвост к +y; D L'),'cord':(_pcord,'круглый шнур Ø d'),'fin':(_pfin,'«ёлочка»: шляпка w на z=0, ножка с усиками вниз'),'T':(_pT,'Т-кант на торец щита толщиной tp: щит y>0'),
 'leaf':(_pleaf,'пустотелый уплотнитель створки двери: пятка y<0, баллон к +y; D L'),'brush':(_pbrush,'фартук-скребок: полка вдоль y, язык вверх (+z) на h'),'cover':(_pcover,'накладка-защёлка на плоскость z=0; w h'),'floor':(_pfloor,'порожек пола на z=0 с ножками; w h'),
 'shtapik':(_pshtapik,'штапик алюминиевый: полка на z=0, лицо вверх; w h'),'strip':(_pstrip,'облицовочная полоса, z=0; w h'),'molding':(_pmolding,'молдинг полукруглый, z=0; w h'),'drip':(_pdrip,'капельник/водосточный желоб: полка h вдоль +y на z=0, жёлоб g наружу (+z)'),
 'step':(_pstep,'накладка ступени: рифлёная полка b сверху (z=h), стенка вниз; b h'),'corner':(_pcorner,'уголок прессованный с рифлением; h b'),'frame':(_pframe,'рамка сдвижного окна: n дорожек к −y, полка f к +y; b W'),'rail':(_prail,'профиль багажной полки, пустотелый; b h')}
CODES={      # код каталога: (вид, размеры, назначение)
 'ПР-004':('H',dict(tg=6,tp=2.5,g=8,dg=12,dp=11,H=20),'уплотнитель ветрового стекла'),'ПР-015':('H',{},'уплотнитель бокового стекла'),'ПР-186-01':('H',dict(dg=9,dp=8,H=16),'уплотнитель стекла'),'ПР-209':('H',dict(H=18,dg=11),'уплотнитель стекла'),
 'ПР-028':('lock',{},'замок уплотнителя'),'НТ-8':('lock',{},'замок уплотнителя'),'ПР-032':('glassU',{},'уплотнитель неподвижного стекла'),'ПР-038':('guide',{},'уплотнитель подвижного стекла'),'ПР-074':('door',{},'уплотнитель капота/проёма двери'),'ПР-083':('door',dict(D=16,d=12),'уплотнитель проёма двери'),
 'ПР-261':('leaf',{},'уплотнитель створки двери'),'ПР-263':('leaf',dict(D=26,L=26),'уплотнитель створки двери'),'ПР-265':('brush',{},'уплотнитель створки двери нижний'),'ППР-051':('arch',{},'окантовка арки колеса'),'ППР-061':('cover',{},'облицовка профиля полки'),'ППР-062':('fin',dict(w=12,h=2.2),'кант штапика'),
 'ПА-144':('shtapik',{},'штапик'),'ПА-145':('shtapik',dict(w=20,h=15),'штапик'),'ПА-161':('strip',{},'профиль облицовочный'),'ПА-186':('rail',{},'профиль багажной полки'),'ПА-188':('step',{},'профиль ступени'),'ПА-189':('step',dict(b=30,h=22,n=4),'профиль ступени'),'ПА192-10':('corner',{},'уголок'),'ПА-003-01':('frame',{},'рамка сдвижного окна'),'ПК 02109-6':('floor',{},'профиль пола ПВХ')}
_LAT=str.maketrans('ABEKMHOPCTX','АВЕКМНОРСТХ')
def _cd(s): return ''.join(c for c in s.upper().translate(_LAT) if c.isalnum())
_CD={_cd(k):v for k,v in CODES.items()}
def profile(name,**kw):
    """сечение из библиотеки → [Sec,…]: имя вида из PROFILES ('H','lock','glassU','guide','kant','door','arch','D','bulb','cord','fin','T','leaf','brush','cover','floor','shtapik','strip','molding','drip','step','corner','frame','rail') или код каталога из CODES ('ПР-015', 'ПА-144', …); размеры можно переопределить: profile('door',D=16)"""
    if name in PROFILES: return PROFILES[name][0](**kw)
    q=_cd(name); k=q if q in _CD else max((c for c in _CD if q.startswith(c)),key=len,default=None)
    if k is None: raise ValueError(f'нет профиля «{name}»; виды: {", ".join(PROFILES)}; коды: {", ".join(CODES)}')
    v=_CD[k]; return PROFILES[v[0]][0](**{**v[1],**kw})
def molding(L,kind='molding',**k):
    """молдинг вдоль L|пути на плоскости z=0: kind 'molding' (полукруглый), 'strip' (плоский), 'cover'; размеры — args=dict(w=…,h=…)"""
    return bar(kind,L,**k)
def drip(L,h=22,g=13,lip=6,t=1.2,**k):
    """капельник/водосточный желобок: полка h лежит на стенке (z=0, вдоль +y), жёлоб выступает наружу (+z) на g; L — длина или путь (стенка — плоскость пути, up — наружу)"""
    return bar('drip',L,args=dict(h=h,g=g,lip=lip,t=t),**k)
def trim(L,tp=2,kind='kant',**k):
    """резиновый кант на кромку листа толщиной tp (лист слева по ходу, z=0..tp): 'kant', 'T' (на торец фанеры), 'door', 'arch'; прочие размеры — args=dict(…)"""
    a=k.pop('args',{}); return bar(kind,L,args={'tp':tp,**a},**k)
def end_cap(sec,L=12,t=1.2,mat='plastic_black',args=None):
    """наконечник на торец профиля: надевается на конец x=0 (стенка x=−t..0, юбка x=0..L) по наружному обводу сечения sec (имя, код, Sec, CrossSection)"""
    s=CrossSection.batch_boolean([q.cs() for q in _secs(sec,args)],OpType.Add).hull().simplify(.05); o=s.offset(t,JoinType.Round,2,16); return Part(on('yz',ext(o,L+t,-t)-ext(s,L+1,0)),mat,kind='cap')
# ───────────── 12. уплотнители и рамки по контуру ─────────────
def _around(P,polys,sg):
    """тело по замкнутому контуру P (против часовой): точка сечения (y,z) → контур, смещённый наружу на sg·y, на высоте z"""
    n=len(P); V=[];F=[];o=0; b=np.arange(n); c=np.roll(b,-1)
    for p in polys:
        m=len(p); V+=[np.column_stack([_offp(P,sg*y),np.full(n,z)]) for y,z in p]; i=(np.arange(m)*n)[:,None]; j=((np.arange(m)+1)%m*n)[:,None]; F+=[np.stack([(o+i+b).ravel(),(o+i+c).ravel(),(o+j+c).ravel()],1),np.stack([(o+i+b).ravel(),(o+j+c).ravel(),(o+j+b).ravel()],1)]; o+=m*n
    return mesh_solid(np.vstack(V),np.vstack(F),'рамка по контуру')
def seal_frame(contour,prof='H',flip=False,mat=None,z=0,low=True,**kw):
    """уплотнитель/рамка по замкнутому контуру (CrossSection, точки, (w,h,r) — как window_path(…)): prof — вид из PROFILES, код каталога, Sec (sec_angle(…)), CrossSection или точки. Ось y сечения — НАРУЖУ от центра контура, z — вверх; flip=True — y к центру (кант по наружному краю панели). kw — размеры профиля.
    Контур для 'H','lock','door','kant','arch' — кромка проёма в листе z=0..tp; для 'glassU','guide' — кромка стекла z=0..tg. Гнуть — warp_to той же f, что и панель"""
    P=ring2(*contour) if isinstance(contour,tuple) and np.ndim(contour[0])==0 else ring2(contour); P=P if len(P)<140 else ring2(CrossSection([P]).simplify(.06)); S=_secs(prof,kw); B=[];Lo=[]; Q=ring2(CrossSection([P]).simplify(.8))
    for s in S: m=mat or s.mat or 'rubber'; B.append((_around(P,s.polys,-1 if flip else 1).translate((0,0,float(z))),m)); Lo.append((_around(Q,_simp([max(s.polys,key=lambda p:abs(_area(p)))],.12),-1 if flip else 1).translate((0,0,float(z))),m))
    return _mk(None,B,Lo if low and sum(b.num_tri() for b,_ in B)>260 else None,None,{'kind':'seal','t':S[0].t})
def glazing(contour,tp=2,tg=5,kind='H',lock=True,face='in',mat='glass',**kw):
    """остекление проёма с контуром кромки contour → словарь glass, seal, lock (для kind='glassU' — glass, seal; контур — кромка стекла): всё сразу на местах. Лист проёма z=0..tp (face='out' — z=−tp..0, как у curved_panel). На гнутую панель — {k: warp_to(v,f) for k,v in glazing(…).items()}"""
    P=ring2(*contour) if isinstance(contour,tuple) and np.ndim(contour[0])==0 else ring2(contour); z=-tp if face=='out' else 0
    if kind!='H': return dict(glass=named(mv(glass(P,t=tg,mat=mat),0,0,z),'Стекло',(0,0,50)),seal=named(seal_frame(P,kind,z=z,tg=tg,**kw),'Уплотнитель'))
    q={**dict(tg=tg,tp=tp),**kw}; g=q.get('g',7); d=dict(glass=named(glass(inset(P,g),t=tg,r=0,mat=mat).tf(Tr(0,0,z+(tp-tg)/2)),'Стекло',(0,0,40)),seal=named(seal_frame(P,'H',z=z,lock=lock,**q),'Уплотнитель'))
    if lock: d['lock']=named(seal_frame(P,'lock',z=z,**q),'Замок уплотнителя',(0,0,80))
    return d
# ───────────── 13. салон ─────────────
def ribbed_mat(w,h=None,t=2.5,pitch=8,hr=1.5,r=0,kind='ribs',edge=0,holes=(),mat='rubber',**info):
    """рифлёный коврик/лист: основа z=0..t, рельеф высотой hr сверху; контур любой. kind 'ribs' — рёбра вдоль X с шагом pitch, 'coin' — круглые пятаки (шаг pitch, от 16), 'tread' — «чечевица» (рифлёный металл). edge — гладкая кайма. На больших коврах шаг пятаков/чечевиц увеличивается сам (не больше 700/900 штук)"""
    P=ring2(w,h,r); lo,hi=P.min(0),P.max(0); W,H=hi-lo; c=(lo+hi)/2; cs=CrossSection([P]); inn=(cs.offset(-edge,JoinType.Miter,2) if edge else cs)
    if kind=='ribs':
        n=max(1,int(H//pitch)); y0=c[1]-n*pitch/2; q=[(lo[1]-1,t)]+[v for i in range(n) for v in((y0+(i+.22)*pitch,t),(y0+(i+.32)*pitch,t+hr),(y0+(i+.68)*pitch,t+hr),(y0+(i+.78)*pitch,t))]+[(hi[1]+1,t)]
        u=on('yz',ext(CrossSection([[(lo[1]-1,-1)]+[(hi[1]+1,-1)]+q[::-1]],FillRule.NonZero),W+2,lo[0]-1)); b=ext(cs,t+hr+1)^u if not edge else union(ext(cs,t),ext(inn,hr+.2,t-.2)^u)
    else:
        pitch=max(pitch,16 if kind=='coin' else 14,math.sqrt((W-2*edge)*(H-2*edge)/(700 if kind=='coin' else 900))); nx,ny=max(1,int((W-2*edge)/pitch)),max(1,int((H-2*edge)/pitch)); X=[(c[0]+(i-(nx-1)/2)*pitch,c[1]+(j-(ny-1)/2)*pitch,i+j) for j in range(ny) for i in range(nx)]
        if kind=='coin': e=cyl(pitch*.66,hr+.1,t-.1,d2=pitch*.6,n=14 if nx*ny<150 else 9 if nx*ny<300 else 7); K=[e.translate((x,y,0)) for x,y,_ in X]
        else: e=Manifold.hull_points([(-pitch*.45,0,t-.1),(pitch*.45,0,t-.1),(0,pitch*.12,t-.1),(0,-pitch*.12,t-.1),(-pitch*.2,0,t+hr),(pitch*.2,0,t+hr)] if nx*ny>300 else [(-pitch*.44,0,t-.1),(pitch*.44,0,t-.1),(0,pitch*.12,t-.1),(0,-pitch*.12,t-.1),(-pitch*.2,pitch*.09,t-.1),(pitch*.2,pitch*.09,t-.1),(-pitch*.2,-pitch*.09,t-.1),(pitch*.2,-pitch*.09,t-.1),(-pitch*.26,0,t+hr*.7),(pitch*.26,0,t+hr*.7),(0,.6,t+hr),(0,-.6,t+hr)]); a=[e.rotate((0,0,45)),e.rotate((0,0,-45))]; K=[a[k%2].translate((x,y,0)) for x,y,k in X]
        b=Manifold.compose(K); full=abs(cs.area()-W*H)<1; b=union(ext(cs,t),b if full else b^ext(inn,hr+1,t-.2))
    return _sheet(b,t,[],mat,[(ext(cs.simplify(.4),t+hr*.6),'')],kind='mat',**info) if not len(holes) else (lambda p: _mk(p,p.bodies,[(ext(cs.simplify(.4),t+hr*.6),mat)],None))(_sheet(b,t+hr,holes,mat,None,kind='mat',**info))
def plywood(w,h=None,t=10,r=0,holes=(),layers=5,mat='plywood',mat2='hardboard',**info):
    """фанерный щит z=0..t с отверстиями: контур любой; layers — число слоёв, видных на торце (1 — сплошной: ДВП, картон)"""
    p=plate(w,h,t,r,holes,mat=mat,**info)
    if layers<2: return p
    b=p.bodies[0][0]; B=[]
    for i in range(1,layers): c,b=b.split_by_plane((0,0,1),t*i/layers)[::-1]; B.append((c,mat if i%2 else mat2))
    B.append((b,mat if layers%2 else mat2)); return named(_mk(p,B,p.low or [(p.bodies[0][0],mat)],p.bodies[0][0]),'Щит')
def insulation(w,h=None,t=20,r=8,kind='slab',pitch=90,mat='insulation',**info):
    """утеплитель/войлок z=0..t: контур любой, мягкие кромки; kind 'slab' — ровная плита, 'quilt' — простёганный мат с шагом pitch (прямоугольный)"""
    if kind=='quilt':
        nx,ny=max(1,round(w/pitch)),max(1,round(h/pitch)); q=np.array([0,.06,.2,.5,.8,.94]); u,v=[np.unique(np.round(np.r_[(np.arange(n)[:,None]+q).ravel(),n],6)) for n in(nx,ny)]; f=lambda a: np.abs(np.sin(pi*a))**.45; Z=t*(.3+.7*f(u)[:,None]*f(v)[None]); X=np.broadcast_to((u/nx-.5)[:,None]*w,Z.shape); Y=np.broadcast_to((v/ny-.5)[None]*h,Z.shape)
        return Part(skin2(np.stack([X,Y,Z],2),np.stack([X,Y,Z*0],2)).simplify(.01),mat,low=[(box(w,h,t*.8),mat)],kind='mat',t=t,**info)
    q=min(t*.3,6); P=ring2(w,h,r); return Part(contour_body(P,[(-q*.6,0),(0,q*.6),(0,t-q),(-q*.4,t-q*.35),(-q*1.3,t)]),mat,low=[(ext(CrossSection([P]).simplify(.4),t),mat)],kind='mat',t=t,**info)
# ───────────── 14. сварка ─────────────
def weld_bead(path,a=4,up=(0,0,1),ang=90,closed=False,ripple=True,step=None,mat='paint_frame',**info):
    """сварной валик с чешуйками вдоль линии стыка path=[(x,y,z),…]: a — катет, up — направление из угла наружу (биссектриса; для угла пол–стенка, где стенка со стороны −Y: up=(0,1,1)), массив up — по точкам; ang — угол между свариваемыми поверхностями (90 — тавр/угол, 180 — стык встык на плоскости)"""
    P=_A(path,float); P=np.column_stack([P,np.zeros(len(P))]) if P.shape[1]==2 else P; L=np.linalg.norm(np.diff(np.vstack([P,P[:1]]) if closed else P,axis=0),axis=1); s0=np.r_[0,np.cumsum(L)]; tot=s0[-1]; n=int(max(3,min(56,round(tot/(step or a*.8))))); n+=n%2 if closed else 0; s=np.linspace(0,tot,n+1); keep=s0[1:-1]
    s=np.unique(np.round(np.r_[s,[k for k in keep if np.abs(s-k).min()>.3]],5)); s=s[:-1] if closed else s; W=np.vstack([P,P[:1]]) if closed else P; Q=np.stack([np.interp(s,s0,W[:,k]) for k in range(3)],1); u=_A(up,float)
    if u.ndim==2: u=np.vstack([u,u[:1]]) if closed else u; u=np.stack([np.interp(s,s0,u[:,k]) for k in range(3)],1)
    b=math.radians(ang/2); y,z=a*math.sin(b),a*math.cos(b); c=a*.34; k=len(Q); f=np.where(np.arange(k)%2==0,1.,.25) if ripple else np.ones(k); e=np.ones(k)
    if not closed: e[[0,-1]]=.55
    base=np.array([[-y,z-.12*a],[0,-.18*a],[y,z-.12*a],[y*.98,z+.04*a],[y*.5,z],[0,z],[-y*.5,z],[-y*.98,z+.04*a]]); cr=np.array([0,0,0,0,.78,1,.78,0])*c; V=np.repeat(base[None],k,0); V[:,:,1]+=cr*f[:,None]; V[:,:,0]*=(.84+.16*f)[:,None]; V=V*e[:,None,None]
    m=_sweep(Q,[base],u,closed,V); j=np.unique(np.r_[np.arange(0,k,max(1,k//6)),k-1]); return Part(m,mat,low=[(_sweep(Q[j],[base[[0,1,2,5]]],u[j] if u.ndim==2 else u,closed),mat)] if m.num_tri()>260 else None,kind='weld',L=float(tot),**info)
def weld_ring(D,a=4,z=0,inside=False,n=None,**k):
    """круговой шов вокруг трубы Ø D, стоящей на плоскости z (inside — внутри трубы)"""
    P=ring_path(D,z,n or max(16,min(48,int(pi*D/(a*.8))//2*2))); u=P-np.array([0,0,z]); u=u/(D/2)*(-1 if inside else 1)+(0,0,1); return weld_bead(P,a,u,90,True,**k)
def spot_welds(at,d=6,mat='paint_body',**info):
    """точки контактной сварки: at — рамки или точки (x,y[,z]) на поверхности (+Z наружу), Ø d — мелкие лунки с валиком"""
    e=rev([(0,-.25),(d*.62,-.25),(d*.62,0),(d*.5,.3),(d*.36,.12),(0,.06)],12); L=[tf(e,_T(t)) for t in at]; return Part(union(L),mat,low=[(union([tf(cyl(d,.45,-.25,n=5),_T(t)) for t in at]),mat)],kind='weld')
