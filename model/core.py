"""core.py — базовая геометрия. Единицы: мм, градусы. Все твёрдые тела — manifold3d.Manifold (замкнутые).
Правило осей: тела вращения и крепёж строятся вдоль локальной +Z, затем ставятся матрицей 4x4 (frame/Tr/Rx/…)."""
import math, hashlib, itertools
import numpy as np
import manifold3d as m3
from manifold3d import Manifold, CrossSection, Mesh, OpType, JoinType, FillRule
pi=math.pi
# ───────────── матрицы ─────────────
def I(): return np.eye(4)
def Tr(x=0,y=0,z=0):
    if np.ndim(x)==1: x,y,z=x
    M=np.eye(4); M[:3,3]=(x,y,z); return M
def _rot(ax,a):
    a=math.radians(a); c,s=math.cos(a),math.sin(a); M=np.eye(4); i,j={'x':(1,2),'y':(2,0),'z':(0,1)}[ax]
    M[i,i]=c; M[j,j]=c; M[i,j]=-s; M[j,i]=s; return M
def Rx(a): return _rot('x',a)
def Ry(a): return _rot('y',a)
def Rz(a): return _rot('z',a)
def Rot(axis,a,o=(0,0,0)):
    """поворот на a° вокруг оси axis, проходящей через точку o"""
    k=unit(axis); a=math.radians(a); K=np.array([[0,-k[2],k[1]],[k[2],0,-k[0]],[-k[1],k[0],0]])
    M=np.eye(4); M[:3,:3]=np.eye(3)+math.sin(a)*K+(1-math.cos(a))*K@K
    return Tr(*o)@M@Tr(*(-np.asarray(o,float)))
def Mir(ax='y'):
    M=np.eye(4); M['xyz'.index(ax),'xyz'.index(ax)]=-1; return M
def mul(*Ts):
    M=np.eye(4)
    for t in Ts: M=M@t
    return M
def inv(T): return np.linalg.inv(T)
def unit(v):
    v=np.asarray(v,float); n=np.linalg.norm(v)
    if n<1e-12: raise ValueError('нулевой вектор')
    return v/n
def frame(o=(0,0,0),z=(0,0,1),x=None):
    """матрица: локальная +Z смотрит вдоль z, начало в o; x — желаемое направление локальной +X"""
    z=unit(z)
    r=np.asarray(x,float) if x is not None else (np.array([1.,0,0]) if abs(z[0])<0.9 else np.array([0,1.,0]))
    r=r-z*np.dot(r,z)
    if np.linalg.norm(r)<1e-6: r=np.array([0,1.,0]) if abs(z[1])<0.9 else np.array([0,0,1.]); r=r-z*np.dot(r,z)
    x=unit(r); y=np.cross(z,x); M=np.eye(4); M[:3,0]=x; M[:3,1]=y; M[:3,2]=z; M[:3,3]=o; return M
def along(p0,p1,x=None):
    """(матрица, длина): +Z от p0 к p1"""
    p0=np.asarray(p0,float); p1=np.asarray(p1,float); return frame(p0,p1-p0,x),float(np.linalg.norm(p1-p0))
def pt(T,p=(0,0,0)): return (np.asarray(T)@np.array([p[0],p[1],p[2],1.0]))[:3]
def vec(T,v): return np.asarray(T)[:3,:3]@np.asarray(v,float)
def pts_tf(T,P): P=np.asarray(P,float); return P@np.asarray(T)[:3,:3].T+np.asarray(T)[:3,3]
PLANES={'xy':np.eye(4),'yz':frame((0,0,0),(1,0,0),(0,1,0)),'zx':frame((0,0,0),(0,1,0),(0,0,1)),'xz':frame((0,0,0),(0,-1,0),(1,0,0))}
def on(plane,s):
    """эскиз построен в XY и выдавлен по +Z → положить в плоскость: 'yz' (выдавливание +X), 'zx' (x→Z,y→X, +Y), 'xz' (x→X,y→Z, выдавливание −Y)"""
    return tf(s,PLANES[plane])
def tf(s,T):
    if isinstance(s,Part): return s.tf(T)
    return s.transform(np.asarray(T,float)[:3,:4])
def mv(s,x=0,y=0,z=0): return s.translate((float(x),float(y),float(z))) if not isinstance(s,Part) else s.tf(Tr(x,y,z))
# ───────────── сегментация ─────────────
QUALITY=1.0
def seg(r,tol=0.12):
    r=abs(r)
    if r<=0.3: return 6
    n=pi/math.acos(max(0.0,1-min(0.9,tol*(1+r/160)/r)))
    return int(min(144,max(8,4*math.ceil(n*QUALITY/4))))
# ───────────── 2D ─────────────
def poly2(pts,r=0,rin=None):
    """многоугольник; r — скругление всех углов (rin — отдельно для внутренних)"""
    cs=CrossSection([[(float(a),float(b)) for a,b in pts]],FillRule.NonZero)
    if cs.area()<=0: cs=CrossSection([[(float(a),float(b)) for a,b in pts][::-1]],FillRule.NonZero)
    if r:
        n=seg(r); cs=cs.offset(-r,JoinType.Miter,4,n).offset(r,JoinType.Round,2,n)
        q=r if rin is None else rin
        if q: n=seg(q); cs=cs.offset(q,JoinType.Miter,4,n).offset(-q,JoinType.Round,2,n)
    return cs
def rect2(w,h,r=0,c=(0,0)):
    r=min(r,w/2-1e-3,h/2-1e-3)
    if r>0: cs=CrossSection.square((w-2*r,h-2*r),True).offset(r,JoinType.Round,2,seg(r))
    else: cs=CrossSection.square((w,h),True)
    return cs.translate((float(c[0]),float(c[1])))
def circ2(d,c=(0,0),n=None): return CrossSection.circle(d/2,n or seg(d/2)).translate((float(c[0]),float(c[1])))
def ngon2(k,S,a0=0):
    """правильный k-угольник с размером под ключ S (для чётных k)"""
    R=S/2/math.cos(pi/k); return CrossSection([[(R*math.cos(2*pi*i/k+math.radians(a0)),R*math.sin(2*pi*i/k+math.radians(a0))) for i in range(k)]])
def slot2(L,W,a=0,c=(0,0)):
    """паз длиной L (полная) и шириной W, вытянут по X, повёрнут на a°"""
    return CrossSection.square((max(L-W,1e-3),1e-3),True).offset(W/2,JoinType.Round,2,seg(W/2)).rotate(a).translate((float(c[0]),float(c[1])))
def sector2(D,a0,a1,d=0,n=None):
    n=n or max(3,int(abs(a1-a0)/360*seg(D/2))+1); A=np.radians(np.linspace(a0,a1,n+1)); o=[(D/2*math.cos(a),D/2*math.sin(a)) for a in A]
    i=[(d/2*math.cos(a),d/2*math.sin(a)) for a in A[::-1]] if d>0 else [(0,0)]
    return poly2(o+i)
def strip2(pts,t,r=0,closed=False,side=0):
    """полоса толщиной t вдоль ломаной (профиль гнутого листа). side: 0 — по оси, +1 — слева, −1 — справа. r — радиус гиба по оси"""
    P=round_path2(pts,r,closed) if r else [tuple(map(float,p)) for p in pts]
    P=np.array(P,float); d=np.linalg.norm(np.diff(P,axis=0),axis=1); P=P[np.r_[True,d>1e-6]]      # без повторов точек
    if closed and len(P)>2 and np.linalg.norm(P[0]-P[-1])<1e-6: P=P[:-1]
    n=len(P); L=[];Rr=[]
    a,b={0:(t/2,-t/2),1:(t,0),-1:(0,-t)}[side]
    for i in range(n):
        d0=P[i]-P[i-1] if (i>0 or closed) else None; d1=P[(i+1)%n]-P[i] if (i<n-1 or closed) else None
        if d0 is None: d0=d1
        if d1 is None: d1=d0
        d0=d0/np.linalg.norm(d0); d1=d1/np.linalg.norm(d1); m=d0+d1; m=m/max(np.linalg.norm(m),1e-9); nn=np.array([-m[1],m[0]]); k=1/max(0.25,float(np.dot(m,d1)))
        L.append(P[i]+nn*a*k); Rr.append(P[i]+nn*b*k)
    if closed: return CrossSection([list(map(tuple,L)),list(map(tuple,Rr[::-1]))],FillRule.EvenOdd)
    return CrossSection([list(map(tuple,L+Rr[::-1]))],FillRule.NonZero)
def round_path2(pts,r,closed=False): return [tuple(p[:2]) for p in round_path([(a,b,0) for a,b in pts],r,closed)]
def ext(cs,h,z=0,twist=0,scale=1.0,nd=0):
    """выдавить CrossSection на высоту h по +Z от z"""
    if h<0: z=z+h; h=-h
    s=Manifold.extrude(cs,float(h),nd or (max(1,int(abs(twist)/4)) if twist else 0),float(twist),(float(scale),float(scale)) if np.ndim(scale)==0 else scale)
    return s.translate((0,0,float(z))) if z else s
# ───────────── 3D примитивы ─────────────
def rev(pts,n=None,deg=360,r=0):
    """тело вращения вокруг Z: pts — замкнутый контур [(r,z),…]; r — скругление"""
    P=[(max(0.0,float(a)),float(b)) for a,b in pts]; cs=poly2(P,r)
    return Manifold.revolve(cs,n or seg(max(p[0] for p in P)),deg)
def rev_sheet(pts,t,r=0,n=None,side=0):
    """штампованная чашка/крышка из листа: ломаная [(r,z),…] толщиной t"""
    cs=strip2(pts,t,r,side=side); m=max(p[0] for p in pts)
    cs=cs^CrossSection.square((m*2+t*4+1,1e5),False).translate((0,-5e4))
    return Manifold.revolve(cs,n or seg(m))
def cyl(d,h,z=0,d2=None,n=None,c=0,c2=None):
    """цилиндр/конус вдоль +Z от z до z+h; c — фаска снизу, c2 — сверху (по умолчанию как снизу)"""
    if h<0: z=z+h; h=-h
    d2=d if d2 is None else d2; c2=c if c2 is None else c2
    if c or c2:
        return rev([(0,z),(d/2-c,z),(d/2,z+c),(d2/2,z+h-c2),(d2/2-c2,z+h),(0,z+h)],n or seg(max(d,d2)/2))
    return Manifold.cylinder(float(h),d/2,d2/2,n or seg(max(d,d2)/2)).translate((0,0,float(z)))
def tube(D,d,h,z=0,n=None,c=0,ci=0):
    """втулка: наружный D, внутренний d, фаски c (наруж.) и ci (внутр.)"""
    if h<0: z=z+h; h=-h
    p=[(d/2+ci,z),(D/2-c,z)]+([(D/2,z+c),(D/2,z+h-c)] if c else [(D/2,z),(D/2,z+h)])+[(D/2-c,z+h),(d/2+ci,z+h)]+([(d/2,z+h-ci),(d/2,z+ci)] if ci else [(d/2,z+h),(d/2,z)])
    q=[p[0]]
    for a in p[1:]:
        if abs(a[0]-q[-1][0])+abs(a[1]-q[-1][1])>1e-9: q.append(a)
    return Manifold.revolve(poly2(q),n or seg(D/2))
def box(x,y,z,at=(0,0,0),a='ccl'):
    """параллелепипед; a — привязка по осям: c — по центру, l — от 0 в плюс, h — от 0 в минус"""
    d=[(-s/2 if k=='c' else 0 if k=='l' else -s) for s,k in zip((x,y,z),a)]
    return Manifold.cube((float(x),float(y),float(z))).translate(tuple(float(p+q) for p,q in zip(d,at)))
def rbox(x,y,z,r,at=(0,0,0),a='ccl',c=0):
    """параллелепипед со скруглением r вертикальных рёбер и фаской/уклоном c сверху"""
    s=ext(rect2(x,y,r),z) if not c else Manifold.batch_boolean([ext(rect2(x,y,r),z-c),ext(rect2(x,y,r),c+1e-3,z-c-1e-3,scale=((x-2*c)/x,(y-2*c)/y))],OpType.Add)
    d=[(0 if k=='c' else s_/2 if k=='l' else -s_/2) for s_,k in zip((x,y),a[:2])]+[-z/2 if a[2]=='c' else 0 if a[2]=='l' else -z]
    return s.translate(tuple(float(p+q) for p,q in zip(d,at)))
def rbox3(x,y,z,r,at=(0,0,0),a='ccl',n=None):
    """параллелепипед со скруглением всех рёбер"""
    n=n or max(8,seg(r)//4*4); s=Manifold.sphere(r,n); P=[(sx*(x/2-r),sy*(y/2-r),sz*(z/2-r)) for sx in(-1,1) for sy in(-1,1) for sz in(-1,1)]
    h=Manifold.batch_hull([s.translate(p) for p in P])
    d=[(0 if k=='c' else s_/2 if k=='l' else -s_/2) for s_,k in zip((x,y,z),a)]
    return h.translate(tuple(float(p+q) for p,q in zip(d,at)))
def ball(d,at=(0,0,0),n=None): return Manifold.sphere(d/2,n or seg(d/2)).translate(tuple(map(float,at)))
def torus(D,d,z=0,n=None,m=None):
    """кольцо круглого сечения: D — по оси сечения, d — диаметр сечения"""
    return Manifold.revolve(CrossSection.circle(d/2,m or max(8,seg(d/2))).translate((D/2,float(z))),n or seg(D/2+d/2))
def hexp(S,h,z=0,ch=True,both=False,k=6):
    """шестигранник под ключ S высотой h с фаской 30° сверху (both — с обеих сторон)"""
    s=ext(ngon2(k,S),h,z)
    if ch:
        R=S/math.cos(pi/k)/2; e=S*0.475; dz=(R-e)*math.tan(math.radians(30)); n=max(24,seg(R))
        p=[(0,z-1),(R+1,z-1)] if not both else [(0,z),(e,z),(R+1,z+dz+(1)*math.tan(math.radians(30)))]
        p+=[(R+1,z+h-dz-math.tan(math.radians(30))),(e,z+h),(0,z+h)]
        s=s^rev(p,n)
    return s
# ───────────── траектории ─────────────
def round_path(pts,r,closed=False,step=None):
    """скруглить углы 3D-ломаной радиусом r (число или список по вершинам)"""
    P=[np.asarray(p,float) for p in pts]; n=len(P); out=[]
    for i in range(n):
        if not closed and i in(0,n-1): out.append(P[i]); continue
        a,b,c=P[i-1],P[i],P[(i+1)%n]; u=a-b; v=c-b; lu,lv=np.linalg.norm(u),np.linalg.norm(v)
        if lu<1e-9 or lv<1e-9: continue
        u/=lu; v/=lv; ang=math.acos(max(-1,min(1,float(np.dot(u,v)))))
        ri=r[i] if np.ndim(r)==1 else r
        if ri<=0 or ang>math.radians(179) or ang<math.radians(1): out.append(b); continue
        t=ri/math.tan(ang/2); lim=min(lu*(.6 if (not closed and i==1) else .499),lv*(.6 if (not closed and i==n-2) else .499))
        if t>lim: t=lim; ri=t*math.tan(ang/2)
        bis=unit(u+v); cc=b+bis*(ri/math.sin(ang/2)); s0=b+u*t; s1=b+v*t; tot=pi-ang; k=max(2,int(math.ceil(tot/math.radians(step or max(8,min(20,360/seg(ri)))))))
        e0=s0-cc; ax=np.cross(u,v); ax=-unit(ax)
        for j in range(k+1):
            w=tot*j/k; out.append(cc+e0*math.cos(w)+np.cross(ax,e0)*math.sin(w))
    q=[out[0]]
    for p in out[1:]:
        if np.linalg.norm(p-q[-1])>1e-4: q.append(p)
    return np.array(q)
def spline(pts,n=8,closed=False):
    """центростремительный Catmull–Rom через точки; n — шагов на участок"""
    P=np.asarray(pts,float); N=len(P)
    if N<3 and not closed: return P
    G=np.vstack([P[-1],P,P[0],P[1]]) if closed else np.vstack([2*P[0]-P[1],P,2*P[-1]-P[-2]]); out=[]
    for i in range(1,len(G)-2):
        p0,p1,p2,p3=G[i-1:i+3]; t0=0; t1=t0+max(1e-6,np.linalg.norm(p1-p0)**.5); t2=t1+max(1e-6,np.linalg.norm(p2-p1)**.5); t3=t2+max(1e-6,np.linalg.norm(p3-p2)**.5)
        for t in np.linspace(t1,t2,n,endpoint=False):
            A1=(t1-t)/(t1-t0)*p0+(t-t0)/(t1-t0)*p1; A2=(t2-t)/(t2-t1)*p1+(t-t1)/(t2-t1)*p2; A3=(t3-t)/(t3-t2)*p2+(t-t2)/(t3-t2)*p3
            B1=(t2-t)/(t2-t0)*A1+(t-t0)/(t2-t0)*A2; B2=(t3-t)/(t3-t1)*A2+(t-t1)/(t3-t1)*A3; out.append((t2-t)/(t2-t1)*B1+(t-t1)/(t2-t1)*B2)
    if not closed: out.append(P[-1])
    return np.array(out)
def path_frames(P,up=None,closed=False):
    """рамки вдоль траектории без закрутки: N,B для каждой точки (сечение задаётся в осях N,B)"""
    P=np.asarray(P,float); n=len(P)
    T=np.zeros_like(P)
    for i in range(n):
        a=P[(i-1)%n] if (closed or i>0) else P[i]; b=P[(i+1)%n] if (closed or i<n-1) else P[i]
        d0=P[i]-a; d1=b-P[i]; l0=np.linalg.norm(d0); l1=np.linalg.norm(d1); v=(d0/l0 if l0>1e-9 else 0)+(d1/l1 if l1>1e-9 else 0); T[i]=unit(v)
    if up is None: up=(0,0,1) if abs(T[0][2])<0.9 else (1,0,0)
    r=np.asarray(up,float); r=unit(r-T[0]*np.dot(r,T[0])); N=[r]
    for i in range(1,n):
        v1=P[i]-P[i-1]; c1=np.dot(v1,v1)
        rl=N[-1]-(2/c1)*np.dot(v1,N[-1])*v1; tl=T[i-1]-(2/c1)*np.dot(v1,T[i-1])*v1; v2=T[i]-tl; c2=np.dot(v2,v2)
        r=rl-(2/c2)*np.dot(v2,rl)*v2 if c2>1e-12 else rl; N.append(unit(r-T[i]*np.dot(r,T[i])))
    N=np.array(N)
    if closed:   # распределить остаточный разворот
        B=np.cross(T,N); v1=P[0]-P[-1]; c1=np.dot(v1,v1); rl=N[-1]-(2/c1)*np.dot(v1,N[-1])*v1; tl=T[-1]-(2/c1)*np.dot(v1,T[-1])*v1; v2=T[0]-tl; c2=np.dot(v2,v2)
        r=rl-(2/c2)*np.dot(v2,rl)*v2 if c2>1e-12 else rl; ang=math.atan2(np.dot(np.cross(N[0],r),T[0]),np.dot(N[0],r))
        for i in range(n):
            a=-ang*i/n; N[i]=N[i]*math.cos(a)+np.cross(T[i],N[i])*math.sin(a)
    return T,N,np.cross(T,N)
def mesh_solid(V,F,what='mesh'):
    s=Manifold(Mesh(np.asarray(V,np.float32),np.asarray(F,np.uint32)))
    if s.status()!=m3.Error.NoError: raise ValueError(f'{what}: сетка не замкнута ({s.status()})')
    if s.volume()<0: s=Manifold(Mesh(np.asarray(V,np.float32),np.asarray(F,np.uint32)[:,::-1]))
    return s
def cap_tris(ring):
    """триангуляция плоского (почти) кольца точек → индексы"""
    c=ring.mean(0); u,s,vt=np.linalg.svd(ring-c); q=(ring-c)@vt[:2].T
    a=0.5*np.sum(q[:,0]*np.roll(q[:,1],-1)-np.roll(q[:,0],-1)*q[:,1]); 
    if a<0: q=q*np.array([1,-1])
    t=np.array(m3.triangulate([q.astype(np.float64)],1e-6,True))
    return t if a>=0 else t[:,::-1]
def loft(rings,closed=False,cap=True):
    """натянуть тело на сечения: rings — массив [k][n][3] (одинаковое n, одно направление обхода)"""
    R=np.asarray(rings,float); k,n,_=R.shape; V=R.reshape(-1,3); F=[]
    for i in range(k if closed else k-1):
        a=np.arange(n)+i*n; b=np.arange(n)+((i+1)%k)*n; a1=np.roll(a,-1); b1=np.roll(b,-1); F+= [np.stack([a,a1,b1],1),np.stack([a,b1,b],1)]
    if not closed and cap:
        F.append(cap_tris(R[0])[:,::-1]); F.append(cap_tris(R[-1])+(k-1)*n)
    F=np.vstack(F)
    # ориентация торцов: проверить по замкнутости, при ошибке — перевернуть
    if not closed and cap:
        m0=len(F)-len(cap_tris(R[0]))-len(cap_tris(R[-1])); e0=cap_tris(R[0]); e1=cap_tris(R[-1])+(k-1)*n
        for f0 in(e0,e0[:,::-1]):
            for f1 in(e1,e1[:,::-1]):
                s=Manifold(Mesh(V.astype(np.float32),np.vstack([F[:m0],f0,f1]).astype(np.uint32)))
                if s.status()==m3.Error.NoError and abs(s.volume())>1e-9:
                    return s if s.volume()>0 else Manifold(Mesh(V.astype(np.float32),np.vstack([F[:m0],f0,f1])[:,::-1].astype(np.uint32)))
        raise ValueError('loft: не удалось замкнуть тело')
    return mesh_solid(V,F,'loft')
def sweep(path,sec,up=None,closed=False,twist=0,scale=None):
    """протянуть сечение sec (CrossSection или список точек (n,b)) вдоль ломаной path. up — куда смотрит ось n сечения в начале.
    Сечение с отверстием протягивается как разность контуров."""
    if isinstance(sec,CrossSection): polys=[np.asarray(p) for p in sec.to_polygons()]
    else: polys=[np.asarray(sec,float)]
    P=np.asarray(path,float); T,N,B=path_frames(P,up,closed); k=len(P); 
    # поправка толщины на изломах
    m=np.ones(k)
    for i in range(k):
        if closed or 0<i<k-1:
            d1=unit(P[(i+1)%k]-P[i]); m[i]=1/max(0.5,float(np.dot(d1,T[i])))
    out=[]
    for q in polys:
        A=0.5*np.sum(q[:,0]*np.roll(q[:,1],-1)-np.roll(q[:,0],-1)*q[:,1]); rings=[]
        for i in range(k):
            s=1 if scale is None else (scale(i/(k-1)) if callable(scale) else scale); a=math.radians(twist*i/max(1,k-1)); c_,s_=math.cos(a),math.sin(a)
            x=(q[:,0]*c_-q[:,1]*s_)*s; y=(q[:,0]*s_+q[:,1]*c_)*s; rings.append(P[i]+x[:,None]*N[i]+y[:,None]*B[i])
        out.append((A,loft(rings,closed)))
    s=out[0][1] if len(out)==1 else Manifold.batch_boolean([o for A,o in out if A>0],OpType.Add)-Manifold.batch_boolean([o for A,o in out if A<0],OpType.Add)
    return s
def pipe(path,D,d=0,r=None,n=None,closed=False):
    """трубка/шланг/проволока: наружный D, внутренний d (0 — сплошная), r — радиус гиба (по умолчанию 2·D)"""
    P=round_path(path,2*D if r is None else r,closed) if (r is None or r>0) else np.asarray(path,float); n=n or max(8,min(32,seg(D/2)))
    a=np.linspace(0,2*pi,n,endpoint=False); c=np.stack([np.cos(a),np.sin(a)],1); s=sweep(P,c*D/2,closed=closed)
    if d>0:
        if not closed:
            t0=unit(P[1]-P[0]); t1=unit(P[-1]-P[-2]); Q=np.vstack([P[0]-t0*0.5,P,P[-1]+t1*0.5]); s=s-sweep(Q,c*d/2)
        else: s=s-sweep(P,c*d/2,closed=True)
    return s
def helix(D,pitch,turns,z=0,a0=0,n=24,D2=None):
    k=int(max(4,round(abs(turns)*n))); t=np.linspace(0,turns,k+1); r=(D+((D if D2 is None else D2)-D)*t/max(turns,1e-9))/2; a=2*pi*t+math.radians(a0)
    return np.stack([r*np.cos(a),r*np.sin(a),z+pitch*t],1)
def skin(P,t,side=0,closed_u=False,closed_v=False):
    """оболочка толщиной t по сетке точек P[nu][nv][3] (панели кузова, выпуклые крышки). side: 0 — симметрично, ±1 — в сторону нормали"""
    P=np.asarray(P,float); nu,nv,_=P.shape
    def dif(a,ax,cl):
        g=np.gradient(a,axis=ax)
        if cl: g=np.roll(a,-1,ax)-np.roll(a,1,ax)
        return g
    N=np.cross(dif(P,0,closed_u),dif(P,1,closed_v)); N/=np.maximum(np.linalg.norm(N,axis=2,keepdims=True),1e-12)
    a,b={0:(t/2,-t/2),1:(t,0),-1:(0,-t)}[side]; A=P+N*a; B=P+N*b
    return skin2(A,B,closed_u,closed_v)
def skin2(A,B,closed_u=False,closed_v=False):
    """тело между двумя сетками одинаковой размерности"""
    A=np.asarray(A,float);B=np.asarray(B,float); nu,nv,_=A.shape; V=np.vstack([A.reshape(-1,3),B.reshape(-1,3)]); o=nu*nv; F=[]
    iu=np.arange(nu if closed_u else nu-1); iv=np.arange(nv if closed_v else nv-1); U,W=np.meshgrid(iu,iv,indexing='ij'); U=U.ravel();W=W.ravel(); U1=(U+1)%nu; W1=(W+1)%nv
    a=U*nv+W; b=U1*nv+W; c=U1*nv+W1; d=U*nv+W1
    F+=[np.stack([a,b,c],1),np.stack([a,c,d],1),np.stack([a+o,c+o,b+o],1),np.stack([a+o,d+o,c+o],1)]
    def edge(i,j,flip):
        q=[np.stack([i,j+o,j],1),np.stack([i,i+o,j+o],1)]; return [x[:,::-1] for x in q] if flip else q
    if not closed_v:
        i=iu*nv; j=((iu+1)%nu)*nv; F+=edge(i,j,False); F+=edge(i+nv-1,j+nv-1,True)
    if not closed_u:
        i=iv; j=(iv+1)%nv; F+=edge(i,j,True); F+=edge(i+(nu-1)*nv,j+(nu-1)*nv,False)
    return mesh_solid(V,np.vstack(F),'skin')
# ───────────── операции ─────────────
def union(*a):
    L=[x for y in a for x in (y if isinstance(y,(list,tuple)) else [y]) if x is not None]
    return L[0] if len(L)==1 else Manifold.batch_boolean(L,OpType.Add)
def diff(a,*b):
    L=[x for y in b for x in (y if isinstance(y,(list,tuple)) else [y]) if x is not None]
    return a if not L else Manifold.batch_boolean([a]+L,OpType.Subtract)
def inter(*a): return Manifold.batch_boolean(list(a),OpType.Intersect)
def hull(*a):
    L=[x for y in a for x in (y if isinstance(y,(list,tuple)) else [y])]; return Manifold.batch_hull(L)
def many(s,Ts):
    """объединить копии тела s, поставленные матрицами Ts (или точками (x,y[,z]))"""
    return Manifold.batch_boolean([tf(s,_T(t)) for t in Ts],OpType.Add)
def _T(t):
    t=np.asarray(t,float); return t if t.shape==(4,4) else Tr(t[0],t[1],t[2] if len(t)>2 else 0)
def drill(s,at,d,h=None,z=None,cb=None,cs=None):
    """отверстия Ø d в точках/рамках at вдоль их локальной Z. По умолчанию насквозь. cb=(D,глубина) — цековка сверху, cs=D — зенковка 90° сверху (от z=0 рамки вниз)"""
    if h is None: c=cyl(d,4000,-2000)
    else: c=cyl(d,h+0.01,-h if z is None else z)
    if cb: c=c+cyl(cb[0],1000,-cb[1])
    if cs: c=c+rev([(0,-(cs)/2),(cs/2,0),(cs/2,500),(0,500)])
    return diff(s,[tf(c,_T(t)) for t in at])
def ring_at(n,D,a0=0,z=0,out=False,ax=(0,0,1)):
    """n рамок по окружности Ø D: локальная Z вдоль оси (или наружу по радиусу при out=True)"""
    L=[]
    for i in range(n):
        a=math.radians(a0+360*i/n); c,s=math.cos(a),math.sin(a); L.append(frame((D/2*c,D/2*s,z),(c,s,0) if out else ax,(0,0,1) if out else (c,s,0)))
    return L
def grid_at(nx,ny,dx,dy,z=0,c=(0,0)): return [Tr(c[0]+(i-(nx-1)/2)*dx,c[1]+(j-(ny-1)/2)*dy,z) for j in range(ny) for i in range(nx)]
def line_at(p0,p1,n,z=(0,0,1),x=None):
    """n рамок равномерно от p0 до p1"""
    p0=np.asarray(p0,float);p1=np.asarray(p1,float); return [frame(p0+(p1-p0)*(i/(n-1) if n>1 else .5),z,x) for i in range(n)]
def bbox(s):
    if isinstance(s,Part): return s.bbox()
    b=s.bounding_box(); return np.array(b[:3]),np.array(b[3:])
# ───────────── деталь = набор тел с материалами ─────────────
class SM(str):
    """материал тела, который помнит, какой составной части тело принадлежит: sub — имя, ex — вынос при разборке сборки (оси детали), gid — номер части. Для всего остального кода это обычная строка-материал"""
    def __new__(c,m,sub,ex=(0,0,0),gid=None): o=str.__new__(c,str(m)); o.sub=sub; o.ex=np.asarray(ex,float); o.gid=next(_GID) if gid is None else gid; return o
    def turn(s,R): return SM(s,s.sub,np.asarray(R)@s.ex,s.gid)
    def __reduce__(s): return str,(str(s),)
_GID=itertools.count(1)
class Part:
    """bodies: [(Manifold, 'материал'),…]; low — упрощённые тела для дальнего вида; proxy — тело для проверки пересечений; info — размеры (h — толщина в пакете и т.п.)"""
    __slots__=('bodies','low','proxy','info')
    def __init__(s,bodies,mat='steel',low=None,proxy=None,**info):
        s.bodies=_bodies(bodies,mat); s.low=None if low is None else _bodies(low,mat); s.proxy=proxy; s.info=info
        for b,m in s.bodies:
            if b.is_empty(): raise ValueError('пустое тело в детали')
            if m not in MATS: raise ValueError(f'нет материала «{m}»; есть: {", ".join(MATS)}')
    def tf(s,T):
        R=np.asarray(T,float)[:3,:3]; g=lambda L: None if L is None else [(b.transform(np.asarray(T,float)[:3,:4]),m.turn(R) if isinstance(m,SM) else m) for b,m in L]
        p=Part.__new__(Part); p.bodies=g(s.bodies); p.low=g(s.low); p.proxy=None if s.proxy is None else s.proxy.transform(np.asarray(T,float)[:3,:4]); p.info=dict(s.info); return p
    def mirror(s,ax='y'): return s.tf(Mir(ax))
    def __add__(s,o):
        o=as_part(o); p=Part.__new__(Part); p.bodies=s.bodies+o.bodies; p.low=None if (s.low is None and o.low is None) else (s.low or s.bodies)+(o.low or o.bodies)
        p.proxy=None if s.proxy is None and o.proxy is None else union(s.solid(),o.solid()); p.info={**o.info,**s.info}; return p
    def solid(s): return s.proxy if s.proxy is not None else union([b for b,m in s.bodies])
    def remat(s,mat): p=s.tf(np.eye(4)); k=lambda m: SM(mat,m.sub,m.ex,m.gid) if isinstance(m,SM) else mat; p.bodies=[(b,k(m)) for b,m in p.bodies]; p.low=None if p.low is None else [(b,mat) for b,m in p.low]; return p
    def bbox(s):
        B=[b.bounding_box() for b,m in s.bodies]; B=np.array(B); return B[:,:3].min(0),B[:,3:].max(0)
    def tris(s): return sum(b.num_tri() for b,m in s.bodies)
def _bodies(b,mat):
    if isinstance(b,Manifold): return [(b,mat)]
    if isinstance(b,Part): return list(b.bodies)
    if isinstance(b,tuple) and len(b)==2 and isinstance(b[1],str): return [b]
    out=[]
    for x in b: out+=_bodies(x,mat)
    return out
def as_part(x,mat='steel'): return x if isinstance(x,Part) else Part(x,mat)
# ───────────── сборка из именованных частей: строка каталога одна, а разбирается до каждой физической детали ─────────────
def split(b):
    """отдельные, не связанные между собой куски тела, крупные первыми (лопасти, заклёпки, витки надписи…)"""
    return sorted((x for x in b.decompose() if x.volume()>1e-3),key=lambda x:-x.volume())
def _subex(ex,c):
    if ex is None: return np.zeros(3)
    if callable(ex): return np.asarray(ex(c),float)
    if isinstance(ex[0],str):                                   # ('r',40) — от оси Z наружу; ('r',40,25) — ещё и вверх на 25
        d=np.array([c[0],c[1],0.]); n=np.linalg.norm(d); v=d/n*ex[1] if n>1e-3 else np.zeros(3); v[2]+=ex[2] if len(ex)>2 else 0; return v
    return np.asarray(ex,float)
def asm(*items,low=None,proxy=None,**info):
    """деталь-сборка: asm(('Корпус',тело,'alu_cast'),('Крышка',part,None,(0,0,30)),('Лопасть',split(лопасти),'steel',('r',60)),('Заклёпка',закл,'zinc',(0,0,25),[рамки]),h=…)
    часть: (имя, тело|Part|список тел, материал|None, вынос ex, рамки at). Список тел или рамок — столько же отдельных одинаковых частей. ex — (x,y,z) в осях сборки, ('r',мм[,вверх]) от оси Z или функция центра.
    Часть, которая сама asm, раскрывается: «Подшипник › Шарик». Результат — обычный Part (F.add, tf, cut работают как всегда)."""
    B=[];LO=[];PX=[];has=[False,False]
    for it in items:
        name,x,mat,ex,at=(tuple(it)+(None,)*5)[:5]; X=[x] if isinstance(x,(Part,Manifold)) or (isinstance(x,tuple) and len(x)==2 and isinstance(x[1],str)) else list(x)
        if not name or not X: raise ValueError(f'asm: у части нет имени или тела: {name!r}')
        for y in X:
            for t in ([None] if at is None else [at] if np.shape(at)==(4,4) else list(at)):
                p=as_part(y,mat or 'steel'); p=p.remat(mat) if mat and isinstance(y,Part) else p; p=p if t is None else p.tf(t); a,b=p.bbox(); v=_subex(ex,(a+b)/2); G={}; own=next(_GID)
                for q,m in p.bodies:
                    if isinstance(m,SM): G.setdefault(m.gid,next(_GID)); B.append((q,SM(m,m.sub if m.sub==name else f'{name} › {m.sub}',v+m.ex,G[m.gid])))
                    else: B.append((q,SM(m,name,v,own)))
                LO+=[(q,str(m)) for q,m in (p.low or p.bodies)]; has[0]|=p.low is not None; has[1]|=p.proxy is not None; PX.append(p)
    return Part(B,low=low if low is not None else LO if has[0] else None,proxy=proxy if proxy is not None else union([p.solid() for p in PX]) if has[1] else None,**info)
def named(p,name,ex=None):
    """вся деталь — одна именованная часть (чтобы вложить её в asm под своим именем или подписать)"""
    p=as_part(p); g=next(_GID); q=p.tf(np.eye(4)); a,b=p.bbox(); v=_subex(ex,(a+b)/2); q.bodies=[(b_,SM(m,name,v,g)) for b_,m in q.bodies]; return q
# ───────────── материалы: (r,g,b sRGB, металл, шероховатость, альфа, плотность г/см³) ─────────────
MATS={
 'steel':(168,172,176,1,.38,1,7.85),'steel_dark':(88,90,94,1,.5,1,7.85),'steel_bright':(205,208,212,1,.2,1,7.85),'zinc':(198,190,150,1,.36,1,7.85),'zinc_white':(196,202,208,1,.34,1,7.85),
 'phosphate':(60,62,64,.8,.6,1,7.85),'chrome':(225,228,232,1,.08,1,7.85),'spring':(70,74,82,1,.42,1,7.85),'cast_iron':(104,104,102,.75,.68,1,7.2),'forged':(92,90,88,.85,.58,1,7.85),
 'alu':(196,200,204,1,.36,1,2.7),'alu_cast':(172,176,178,.95,.55,1,2.7),'copper':(196,120,84,1,.35,1,8.9),'brass':(204,172,92,1,.32,1,8.5),'bronze':(168,124,74,1,.42,1,8.7),'babbitt':(150,152,156,1,.4,1,7.5),'solder':(170,172,170,1,.45,1,8.5),
 'paint_body':(238,238,232,0,.28,1,7.85),'paint_accent':(88,178,212,0,.28,1,7.85),'paint_grey':(120,124,128,0,.42,1,7.85),'paint_black':(28,29,31,0,.42,1,7.85),'paint_engine':(112,120,122,.1,.5,1,7.2),'paint_green':(66,96,80,0,.45,1,7.4),
 'paint_frame':(38,40,43,0,.5,1,7.85),'paint_wheel':(206,208,206,0,.42,1,7.85),'paint_red':(170,34,30,0,.36,1,7.85),'paint_yellow':(226,172,32,0,.38,1,7.85),'primer':(120,66,52,0,.7,1,7.85),'panel_int':(214,210,196,0,.55,1,7.85),'panel_hdf':(214,210,196,0,.6,1,.95),
 'rubber':(30,30,32,0,.82,1,1.2),'tyre':(26,26,28,0,.88,1,1.15),'rubber_grey':(78,80,82,0,.8,1,1.3),'hose':(34,35,38,0,.7,1,1.25),'plastic_black':(32,33,36,0,.5,1,1.1),'plastic_grey':(126,130,134,0,.5,1,1.1),'plastic_white':(226,226,220,0,.45,1,1.1),
 'plastic_red':(190,36,32,0,.42,1,1.1),'plastic_blue':(40,84,170,0,.42,1,1.1),'plastic_orange':(224,112,28,0,.42,1,1.1),'plastic_green':(46,130,72,0,.42,1,1.1),'plastic_yellow':(228,196,52,0,.42,1,1.1),'nylon':(222,218,204,0,.4,1,1.14),
 'glass':(176,206,204,0,.04,.24,2.5),'glass_tint':(96,122,118,0,.05,.38,2.5),'lens_clear':(236,240,242,0,.08,.38,1.2),'lens_red':(200,24,24,0,.14,.78,1.2),'lens_orange':(240,132,20,0,.14,.78,1.2),'lens_green':(40,170,80,0,.14,.78,1.2),'lens_blue':(40,90,200,0,.14,.78,1.2),
 'mirror':(228,234,238,1,.02,1,2.5),'reflector':(236,238,240,1,.1,1,2.0),'fabric':(58,72,104,0,.92,1,.4),'fabric2':(120,50,46,0,.92,1,.4),'vinyl':(44,46,50,0,.6,1,1.2),'foam':(222,204,140,0,.95,1,.05),'felt':(150,146,138,0,.98,1,.3),
 'insulation':(196,188,166,0,.97,1,.06),'linoleum':(92,90,86,0,.62,1,1.4),'plywood':(186,148,98,0,.7,1,.65),'hardboard':(150,112,74,0,.75,1,.9),'trim':(210,208,198,0,.6,1,1.2),'carpet':(66,66,70,0,.97,1,.5),
 'gasket':(74,84,92,0,.8,1,1.8),'paronite':(96,104,112,0,.8,1,1.9),'cork':(176,130,86,0,.9,1,.3),'paper':(228,214,170,0,.9,1,.5),'friction':(86,74,62,0,.88,1,2.2),'ceramic':(232,230,224,0,.35,1,2.4),'carbon':(40,40,42,.2,.6,1,1.8),
 'electrolyte':(210,222,226,0,.1,.4,1.2),'label':(240,240,236,0,.5,1,1.0),'label_red':(196,30,30,0,.5,1,1.0),'copper_wire':(200,118,78,1,.4,1,8.9),'wire_red':(196,40,36,0,.5,1,2.5),'wire_black':(34,34,36,0,.5,1,2.5),'wire_blue':(44,86,176,0,.5,1,2.5),
 'wire_yellow':(226,190,48,0,.5,1,2.5),'wire_green':(48,136,74,0,.5,1,2.5),'wire_white':(226,226,222,0,.5,1,2.5),'wire_brown':(120,76,44,0,.5,1,2.5),'pvc_tape':(38,38,42,0,.55,1,2.2),'dial':(20,21,23,0,.6,1,1.2),'dial_mark':(240,240,232,0,.5,1,1.2),'dial_needle':(224,60,34,0,.5,1,1.2),
 'lubricant':(170,120,40,0,.3,1,.9),'silver':(214,214,210,1,.25,1,10.5)}
def mesh_vf(m):
    """(V float32, F uint32) тела Manifold"""
    g=m.to_mesh(); V=np.asarray(g.vert_properties)[:,:3].astype(np.float32); F=np.asarray(g.tri_verts).astype(np.uint32); return V,F
def mesh_hash(V,F): return hashlib.blake2b(V.tobytes()+F.tobytes(),digest_size=12).hexdigest()
