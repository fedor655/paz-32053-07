"""sdf.py — литьё и «мягкие» формы через поле расстояний, фланцы/прокладки, сиденья, надписи.   from sdf import *   (справка: docs/sdf.md)
 1. ПОЛЕ (класс SDF, мм; <0 внутри).  Примитивы: sbox scyl scone scapsule ssphere sellip storus sprism srev stube ssweep sloft splane sfunc
    Операции: a|b  a-b  a&b;  с галтелью k: sunion(a,b,…,k=) sdiff(a,b,…,k=) sinter(a,b,k=);  методы: .tf(T) .mv(x,y,z) .mirror(ось,both) .many(рамки) .ring(n)
    .offset(r) .shell(t) .hollow(t,open) .core(полость) .bake();  точная мехобработка ПОСЛЕ отливки: .drill(рамки,d,h,cb,cs) .tapped(рамки,d,P,h) .face(T) .cut(тело)
    cast(поле,res=) → замкнутый Manifold (острые кромки сохраняются; повторно — из кэша на диске); поле.part(материал) → Part
 2. ЛИТЬЁ: boss (бобышка) rib (ребро) sgusset (косынка) flange_outline (контур фланца/прокладки) flange (плита) gasket (прокладка) sflange (фланец-поле)
    runner (патрубок) collector (коллектор) housing (картер по сечениям) volute (улитка) outline_at (болты по контуру) bevel (выдавить с фаской/скруглением)
 3. МЯГКОЕ: cushion (подушка: валики, панель, кант) foam (поролон) cord (кант) stitches (строчка) steering_wheel knob (рукоятка-шар…) grip (ручка на стержень)
 4. НАДПИСИ: text2 (контур) text3d (тело) emboss (рельеф/врезка на теле) emblem (эмблема ПАЗ) dial (циферблат) scale_line (линейная шкала) nameplate (табличка)
Оси: тела вращения — вдоль +Z от z=0; фланцы-поля и порты — привалочная плоскость z=0, +Z НАРУЖУ, тело вниз; надписи — в плоскости XY, лицом к +Z."""
import math, os, sys, hashlib, types
from functools import lru_cache
import numpy as np, manifold3d as m3
from core import *
import core
__all__='SDF sbox scyl scone scapsule ssphere sellip storus sprism srev stube ssweep sloft splane sfunc sunion sdiff sinter cast boss rib sgusset flange_outline flange gasket sflange runner collector housing volute outline_at bevel cushion foam cord stitches steering_wheel knob grip text2 text3d emboss emblem dial scale_line nameplate'.split()
# ═════════════ 1. ПОЛЕ РАССТОЯНИЙ ═════════════
_KR=1.2      # радиус галтели → ширина зоны сглаживания полинома
_H=0.0       # шаг сетки текущей отливки: скругления мельче _RR·шаг сетка не держит — кромка отливается острой (и чистой), галтели мельче _RK·шаг — тоже
_RR,_RK=1.7,.6
def _smin(a,b,k):
    if k<=0: return np.minimum(a,b)
    h=np.maximum(k-np.abs(a-b),0); return np.minimum(a,b)-h*h*(.25/k)
def _smax(a,b,k): return np.maximum(a,b) if k<=0 else -_smin(-a,-b,k)
def _L2(a,b,r):
    """скруглённое пересечение двух расстояний (плоский угол радиуса r)"""
    if r<_RR*_H: r=0
    if r>0: a=a+r; b=b+r
    d=np.sqrt(np.maximum(a,0)**2+np.maximum(b,0)**2)+np.minimum(np.maximum(a,b),0); return d-r if r>0 else d
def _L2r(a,b,r): a=a+r; b=b+r; return np.sqrt(np.maximum(a,0)**2+np.maximum(b,0)**2)+np.minimum(np.maximum(a,b),0)-r
class _N:
    """узел дерева. ev — значение; prep — значения в центрах блоков + план отсечения дальних ветвей; evb — значение внутри блока b по плану"""
    def prep(s,x,y,z,R): return s.ev(x,y,z),None
    def evb(s,b,pl,x,y,z): return s.ev(x,y,z)
class _Leaf(_N):
    def __init__(s,f,lo,hi): s.f=f; s.lo=np.array(lo,float); s.hi=np.array(hi,float)
    def ev(s,x,y,z): return s.f(x,y,z)
class _Nary(_N):
    """объединение (sg=1) или пересечение (sg=-1) с шириной сглаживания k"""
    def __init__(s,kids,k,sg,box=None):
        s.kids=kids; s.k=float(k); s.sg=sg; L=np.array([q.lo for q in kids]); H=np.array([q.hi for q in kids])
        s.lo,s.hi=box if box is not None else (L.min(0),H.max(0)) if sg>0 else (L.max(0),H.min(0)); s.cl=sg>0 and k>0; s.bb=[(float(a),float(b)) for a,b in zip(s.lo,s.hi)]
    def _c(s,L,x,y,z):
        r=L[0]; f=_smin if s.sg>0 else _smax; k=s.k if s.k>=_KR*_H*(_RK if s.sg>0 else _RR) else 0
        for q in L[1:]: r=f(r,q,k)
        if s.cl and k and len(L)>1:                 # совпадающие грани слагаемых не вспучиваются: подрезать по точному габариту
            for i,c in enumerate((x,y,z)):
                a,b=s.bb[i]
                if a>-1e9 and (not _H or c.min()<a+4*_H): r=np.maximum(r,a-c)
                if b<1e9 and (not _H or c.max()>b-4*_H): r=np.maximum(r,c-b)
        return r
    def ev(s,x,y,z): return s._c([q.ev(x,y,z) for q in s.kids],x,y,z)
    def prep(s,x,y,z,R):
        L,pl=zip(*[q.prep(x,y,z,R) for q in s.kids]); D=np.stack([np.broadcast_to(v,x.shape) for v in L])*s.sg; return s._c(L,x,y,z),(D<=D.min(0)+2*R+s.k,pl)
    def evb(s,b,pl,x,y,z): m,p=pl; return s._c([q.evb(b,p[i],x,y,z) for i,q in enumerate(s.kids) if m[i,b]],x,y,z)
class _Map(_N):
    """поле → g(поле): отступ, оболочка, инверсия; d — на сколько растёт габарит"""
    def __init__(s,q,g,d=0.0): s.q=q; s.g=g; s.lo=q.lo-d; s.hi=q.hi+d
    def ev(s,x,y,z): return s.g(s.q.ev(x,y,z))
    def prep(s,x,y,z,R): v,p=s.q.prep(x,y,z,R); return s.g(v),p
    def evb(s,b,pl,x,y,z): return s.g(s.q.evb(b,pl,x,y,z))
def _neg(q): return _Map(q,lambda v:-v,np.inf)
class _Fold(_N):
    """поле в «сложенных» координатах (зажим, модуль): w(x,y,z)→(x,y,z), не растягивающее"""
    def __init__(s,q,w,lo,hi): s.q=q; s.w=w; s.lo=np.array(lo,float); s.hi=np.array(hi,float)
    def ev(s,x,y,z): return s.q.ev(*s.w(x,y,z))
    def prep(s,x,y,z,R): return s.q.prep(*s.w(x,y,z),R)
    def evb(s,b,pl,x,y,z): return s.q.evb(b,pl,*s.w(x,y,z))
def _cmin(v,c): return v if v.max()<=c else np.minimum(v,c)
def _cmax(v,c): return v if v.min()>=c else np.maximum(v,c)
def _lin(r,x,y,z):
    o=None
    for c,v in zip(r,(x,y,z)):
        if c: u=v if c==1 else -v if c==-1 else v*c; o=u if o is None else o+u
    return o+r[3] if r[3] else o
class _Co:
    """перенос координат блока; последний результат запоминается — тело и его стержень считаются в одних и тех же массивах"""
    def __init__(s,M):
        s.M=M; A=np.linalg.inv(M); A[np.abs(A)<1e-12]=0; A=np.where(np.abs(np.abs(A)-1)<1e-12,np.sign(A),A); s.A=[[float(v) for v in r] for r in A[:3]]; s.k=(None,)*3; s.v=None
    def __call__(s,x,y,z):
        k=s.k
        if not(k[0] is x and k[1] is y and k[2] is z): s.v=[_lin(r,x,y,z) for r in s.A]; s.k=(x,y,z)
        return s.v
class _Tf(_N):
    """поле, перенесённое матрицей 4×4 (подобие; при разном масштабе по осям — оценка снизу)"""
    def __init__(s,q,M,pool=None):
        pool={} if pool is None else pool; k=0
        if isinstance(q,_Tf): k=id(q.co); M=np.asarray(M,float)@q.co.M; q=q.q
        if k not in pool: pool[k]=_Co(np.asarray(M,float))
        s.co=pool[k]; s.q=q; M=s.co.M; s.s=float(np.linalg.svd(M[:3,:3],compute_uv=False).min()); s.s=1.0 if abs(s.s-1)<1e-9 else s.s
        lo,hi=np.clip(q.lo,-1e9,1e9),np.clip(q.hi,-1e9,1e9); W=np.array([[(lo,hi)[i][0],(lo,hi)[j][1],(lo,hi)[k][2]] for i in(0,1) for j in(0,1) for k in(0,1)])@M[:3,:3].T+M[:3,3]
        s.lo=np.where(W.min(0)<-1e8,-np.inf,W.min(0)); s.hi=np.where(W.max(0)>1e8,np.inf,W.max(0))
    def ev(s,x,y,z): v=s.q.ev(*s.co(x,y,z)); return v if s.s==1 else v*s.s
    def prep(s,x,y,z,R): v,p=s.q.prep(*s.co(x,y,z),R/s.s); return v*s.s,p
    def evb(s,b,pl,x,y,z): v=s.q.evb(b,pl,*s.co(x,y,z)); return v if s.s==1 else v*s.s
class _Memo(_N):
    """узел, входящий в дерево дважды (тело и полость с отступом): значение блока запоминается"""
    def __init__(s,q): s.q=q; s.lo=q.lo; s.hi=q.hi; s.k=(None,)*4; s.v=None
    def ev(s,x,y,z): return s.q.ev(x,y,z)
    def prep(s,x,y,z,R): return s.q.prep(x,y,z,R)
    def evb(s,b,pl,x,y,z):
        k=s.k
        if not(k[0]==b and k[1] is x and k[2] is y and k[3] is z): s.v=s.q.evb(b,pl,x,y,z); s.k=(b,x,y,z)
        return s.v
class _Stock(_N):
    """припуск под фрезерование плоскости z=0 рамки T: сечение тела на глубине d продолжено вверх на a — потом плоскость срезается начисто, без литейной ряби; R — только в круге этого радиуса"""
    def __init__(s,q,T,d,a,R=None):
        n=T[:3,2]/np.linalg.norm(T[:3,2]); n=np.where(np.abs(n)<1e-9,0,n); s.q=q; s.n=[float(v) for v in n]; s.o=[float(v) for v in T[:3,3]]; s.c=float(n@T[:3,3]); s.d=float(d); s.a=float(a); s.R=R; e=n*(a+d); s.lo=np.minimum(q.lo,q.lo+e); s.hi=np.maximum(q.hi,q.hi+e)
    def _s(s,ev,x,y,z):
        Z=_lin((*s.n,-s.c),x,y,z)
        if Z.max()<-s.d: return ev(x,y,z)
        t=np.maximum(Z+s.d,0); q=[p-t*k if k else p for p,k in zip((x,y,z),s.n)]
        if not s.R: return np.maximum(ev(*q),Z-s.a)              # что было выше плоскости, всё равно срежется: хватает одного вычисления
        r=np.sqrt(np.maximum((x-s.o[0])**2+(y-s.o[1])**2+(z-s.o[2])**2-Z*Z,0))-s.R; v=ev(x,y,z)
        return v if r.min()>4*_H else np.minimum(v,np.maximum(np.maximum(np.maximum(ev(*q),Z-s.a),-s.d-Z),r))
    def ev(s,x,y,z): return s._s(s.q.ev,x,y,z)
    def prep(s,x,y,z,R): return s._s(s.q.ev,x,y,z),s.q.prep(x,y,z,R+1.8*s.a)[1]
    def evb(s,b,pl,x,y,z): return s._s(lambda *p:s.q.evb(b,pl,*p),x,y,z)
class _Poly:
    """точное знаковое расстояние до плоского контура (CrossSection, с отверстиями); знак — чётность пересечений отрезка от опорной точки c"""
    def __init__(s,cs):
        L=[np.asarray(p,float) for p in cs.to_polygons()]
        if not L: raise ValueError('пустой контур')
        A=np.vstack(L); B=np.vstack([np.roll(p,-1,0) for p in L]); d=B-A; l2=(d*d).sum(1); k=l2>1e-14; A,B,d,l2=A[k],B[k],d[k],l2[k]; s.lo=A.min(0); s.hi=A.max(0); s.c=s.lo-(s.hi-s.lo)*.37-1.2345
        s.e={t:[v.astype(t)[:,None] for v in (A[:,0],A[:,1],B[:,0],B[:,1],d[:,0],d[:,1],1/l2)] for t in('f4','f8')}; s.o=s._side(s.c[:1],s.c[1:])
    def _side(s,x,y): ax,ay,_,_,dx,dy,_=s.e['f8']; return dx*(y-ay)-dy*(x-ax)>=0
    def _d(s,E,o,c,ins,x,y,full=False):
        x,y=np.broadcast_arrays(x,y); sh=x.shape; ax,ay,bx,by,dx,dy,il=E; f4=ax.dtype==np.float32
        X=x.reshape(-1); Y=y.reshape(-1); n=len(X); out=np.empty(n,ax.dtype); m=max(64,int((1.6e5 if f4 else 7e4)//len(ax))); cx,cy=(ax.dtype.type(v) for v in c); qx,qy,rx,ry=ax-cx,ay-cy,bx-cx,by-cy; K=[]
        for i in range(0,n,m):
            x=X[i:i+m]; y=Y[i:i+m]; px=x-ax; py=y-ay
            if o is not None: w=(dx*py-dy*px>=0)!=o
            t=px*dx; t+=py*dy; t*=il; np.maximum(t,0,out=t); np.minimum(t,1,out=t); px-=t*dx; py-=t*dy; px*=px; py*=py; px+=py; d=np.sqrt(px.min(0))
            if full: K.append(np.sqrt(px))
            if o is None: out[i:i+m]=-d if ins else d; continue
            ux=x-cx; uy=y-cy; w&=(ux*qy-uy*qx>=0)!=(ux*ry-uy*rx>=0); out[i:i+m]=np.where(np.bitwise_xor.reduce(w,0)!=ins,-d,d)
        return (out,np.concatenate(K,1)) if full else out.reshape(sh)
    def __call__(s,x,y): return s._d(s.e['f4' if np.result_type(x,y)==np.float32 else 'f8'],s.o,s.c,False,x,y)
    def plan(s,x,y,R):
        """(значения в центрах блоков, план: близкие рёбра, их стороны, центры, знак)"""
        v,D=s._d(s.e['f8'],s.o,s.c,False,x,y,True); m=D<=np.abs(v)+2*R; return v,(m,s._side(x,y),np.stack([x,y],1),v<0,np.abs(v)>R,{})
    def sub(s,b,pl,x,y):
        m,o,c,ins,far,ca=pl; t='f4' if np.result_type(x,y)==np.float32 else 'f8'; k=(b,t)
        if k not in ca: I=np.flatnonzero(m[:,b]); ca[k]=([v[I] for v in s.e[t]],None if far[b] else o[I,b][:,None],c[b],ins[b])
        return s._d(*ca[k],x,y)
class _PLeaf(_N):
    """лист с плоскими контурами: uv(x,y,z) — их плоские координаты (не растягивающие), fin(g,x,y,z) — поле по расстояниям g(номер контура). В блоке считаются только близкие рёбра"""
    def __init__(s,ps,uv,fin,lo,hi,ps0=None,r=0): s.ps=ps; s.uv=uv; s.fin=fin; s.lo=np.array(lo,float); s.hi=np.array(hi,float); s.p0=ps0; s.r=r      # ps0 — те же контуры без скругления r
    def _p(s): return s.p0 if s.p0 and s.r<_RR*_H else s.ps
    def ev(s,x,y,z): u,v=s.uv(x,y,z); P=s._p(); return s.fin(lambda i:P[i](u,v),x,y,z)
    def prep(s,x,y,z,R): u,v=s.uv(x,y,z); L=[p.plan(u,v,R) for p in s._p()]; return s.fin(lambda i:L[i][0],x,y,z),[q[1] for q in L]
    def evb(s,b,pl,x,y,z): u,v=s.uv(x,y,z); P=s._p(); return s.fin(lambda i:P[i].sub(b,pl[i],u,v),x,y,z)
class _Rect:
    """прямоугольник w×h со скруглением r (круг при r=w/2) — замкнутая формула вместо многоугольника"""
    soft=False      # True — сгладить гребни поля внутри контура (для плавных переходов сечений)
    def __init__(s,w,h,r=0,cx=0,cy=0): s.w,s.h,s.r,s.c=float(w/2),float(h/2),float(min(r,w/2,h/2)),(float(cx),float(cy)); s.lo=np.array([cx-w/2,cy-h/2]); s.hi=np.array([cx+w/2,cy+h/2])
    def __call__(s,x,y):
        x=x-s.c[0] if s.c[0] else x; y=y-s.c[1] if s.c[1] else y
        if s.r==s.w==s.h: return np.sqrt(x*x+y*y)-s.r
        a,b=np.abs(x)-s.w,np.abs(y)-s.h
        if not s.soft: return _L2(a,b,s.r) if s.r<.6*min(s.w,s.h) else _L2r(a,b,s.r)
        a=a+s.r; b=b+s.r; m=np.maximum(a,b); k=np.maximum(-1.3*m,1e-4); q=np.maximum(k-np.abs(a-b),0); return np.sqrt(np.maximum(a,0)**2+np.maximum(b,0)**2)+np.minimum(m+q*q*(.25/k),0)-s.r
    def plan(s,x,y,R): return s(x,y),None
    def sub(s,b,pl,x,y): return s(x,y)
class _Sweep(_N):
    """сечение (ширина W по N, высота H по B, радиус углов R — по точкам) вдоль ломаной; fl — плоские торцы (начало, конец), иначе круглое сечение кончается сферой, а прямоугольное/овальное — плоскостью со скруглёнными кромками"""
    def __init__(s,P,W,H,R,up=None,closed=False,fl=(True,True)):
        P=np.asarray(P,float); T,N,B=path_frames(P,up,closed); k=np.arange(len(P) if closed else len(P)-1); j=(k+1)%len(P); D=P[j]-P[k]; l=np.linalg.norm(D,axis=1); W,H,R=(np.asarray(v,float) for v in(W,H,R)); s.rnd=bool(np.allclose(W,H) and np.allclose(R*2,W))
        sn=np.clip((W[j]-W[k])/2/l,-.95,.95) if s.rnd else 0*l; g=[*P[k].T,*D.T,1/(l*l),W[k]/2,(W[j]-W[k])/2,sn/np.sqrt(1-sn*sn)/l]
        if not s.rnd: g+=[H[k]/2,(H[j]-H[k])/2,R[k],R[j]-R[k],*N[k].T,*(N[j]-N[k]).T,*B[k].T,*(B[j]-B[k]).T,1/np.sqrt(1+(np.maximum(np.abs(W[j]-W[k]),np.abs(H[j]-H[k]))/2/l)**2)]
        s.rr=[0.0 if f or s.rnd else float(.45*min(W[i],H[i])) for f,i in zip(fl,(0,-1))]; fl=fl if s.rnd else (True,True)
        S=np.r_[0,np.cumsum(l)]; big=max(W.max(),H.max()); z=np.zeros(len(k),bool); s.e0=(S[:-1]<.75*big) if fl[0] and not closed else z; s.e1=(S[-1]-S[1:]<.75*big) if fl[1] and not closed else z; s.end=[[float(v) for v in q] for q in(P[0],T[0],P[-1],T[-1])]
        s.g={t:[v.astype(t)[:,None] for v in g] for t in('f4','f8')}; m=(np.sqrt(W*W+H*H)/2 if not s.rnd else W/2)[:,None]; s.lo=(P-m).min(0); s.hi=(P+m).max(0); s.all=np.arange(len(k))
    def _d(s,I,x,y,z,full=False):
        x,y,z=np.broadcast_arrays(x,y,z); sh=x.shape; f4=x.dtype==np.float32; g=[v[I] for v in s.g['f4' if f4 else 'f8']]; X,Y,Z=x.reshape(-1),y.reshape(-1),z.reshape(-1); n=len(X); out=[]; m=max(64,int((1.2e5 if f4 else 5e4)//len(I))); e0,e1=s.e0[I],s.e1[I]; p0,t0,p1,t1=s.end; ax,ay,az,dx,dy,dz,il,w,dw,ta=g[:10]
        for i in range(0,n,m):
            x,y,z=X[i:i+m],Y[i:i+m],Z[i:i+m]; px=x-ax; py=y-ay; pz=z-az; t=px*dx; t+=py*dy; t+=pz*dz; t*=il
            if s.rnd: t+=np.sqrt(np.maximum(px*px+py*py+pz*pz-t*t/il,0))*ta
            np.maximum(t,0,out=t); np.minimum(t,1,out=t); px-=t*dx; py-=t*dy; pz-=t*dz; d=np.sqrt(px*px+py*py+pz*pz)
            if s.rnd: d-=w+dw*t
            else:
                h,dh,r,dr,nx,ny,nz,mx,my,mz,bx,by,bz,cx,cy,cz,cs=g[10:]; r,dr=(r,dr) if not _H else s._rc(r,dr,w,h,dw,dh)
                u=np.abs(px*(nx+t*mx)+py*(ny+t*my)+pz*(nz+t*mz)); v=np.abs(px*(bx+t*cx)+py*(by+t*cy)+pz*(bz+t*cz)); f=d/np.maximum(np.sqrt(u*u+v*v),1e-6); r=r+dr*t; a=u*f-(w+dw*t)+r; b=v*f-(h+dh*t)+r; d=(np.sqrt(np.maximum(a,0)**2+np.maximum(b,0)**2)+np.minimum(np.maximum(a,b),0)-r)*cs
            if e0.any(): d[e0]=_L2(d[e0],(p0[0]-x)*t0[0]+(p0[1]-y)*t0[1]+(p0[2]-z)*t0[2],s.rr[0]) if s.rr[0] else np.maximum(d[e0],(p0[0]-x)*t0[0]+(p0[1]-y)*t0[1]+(p0[2]-z)*t0[2])
            if e1.any(): d[e1]=_L2(d[e1],(x-p1[0])*t1[0]+(y-p1[1])*t1[1]+(z-p1[2])*t1[2],s.rr[1]) if s.rr[1] else np.maximum(d[e1],(x-p1[0])*t1[0]+(y-p1[1])*t1[1]+(z-p1[2])*t1[2])
            out.append(d if full else d.min(0))
        o=np.concatenate(out,-1); return o if full else o.reshape(sh)
    def _rc(s,r,dr,w,h,dw,dh): k=(np.maximum(r,r+dr)<_RR*_H)&(r<.6*np.minimum(w,h))&(r+dr<.6*np.minimum(w+dw,h+dh)); return (r*~k,dr*~k) if k.any() else (r,dr)
    def ev(s,x,y,z): return s._d(s.all,x,y,z)
    def prep(s,x,y,z,R): D=s._d(s.all,x,y,z,True); v=D.min(0); return v,D<=v+2*R
    def evb(s,b,pl,x,y,z): return s._d(np.flatnonzero(pl[:,b]),x,y,z)
def _T4(t):
    t=np.asarray(t,float)
    if t.shape==(3,4): t=np.vstack([t,[0,0,0,1]])
    return t if t.shape==(4,4) else Tr(t[0],t[1],t[2] if len(t)>2 else 0)
def _ats(at):
    """рамки/точки → список: принимает и одну рамку 4×4, и одну точку (x,y[,z])"""
    return [_T4(at)] if np.isscalar(at[0]) or len(at)==4 and all(np.shape(t)==(4,) for t in at) else [_T4(t) for t in at]
def _flat(a): return [x for y in a for x in (_flat(y) if isinstance(y,(list,tuple)) else [y]) if x is not None]
def _mn(*a): a=[v for v in a if v]; return min(a) if a else None
class SDF:
    """литейная форма. n — тело (узел поля); st — стержень: полость, которая при отливке вычитается из ВСЕГО, с чем тело объединено;
    cuts — точная мехобработка после отливки; at — именованные рамки (болты 'bolt', порты 'port'), едут вместе с телом; w — тончайшая стенка (для выбора res)"""
    __slots__=('n','st','cuts','at','w')
    def __init__(s,n,st=None,cuts=(),at=None,w=None): s.w=w; s.n=n; s.st=st; s.cuts=list(cuts); s.at=dict(at or {})
    def __or__(s,o): return sunion(s,o)
    __add__=__or__
    def __sub__(s,o): return sdiff(s,o)
    def __and__(s,o): return sinter(s,o)
    def __call__(s,P):
        """значение поля в точках P[n,3] (с учётом стержня)"""
        P=np.asarray(P,float).reshape(-1,3); return np.broadcast_to(s._root().ev(P[:,0],P[:,1],P[:,2]),(len(P),)).copy()
    def _root(s): return s.n if s.st is None else _Nary([s.n,_neg(s.st)],0,-1,(s.n.lo,s.n.hi))
    def bbox(s): return s.n.lo.copy(),s.n.hi.copy()
    # — расстановка —
    def tf(s,T):
        """перенести матрицей 4×4 (вместе со стержнем, отверстиями и рамками)"""
        T=_T4(T); p={}; return SDF(_Tf(s.n,T,p),None if s.st is None else _Tf(s.st,T,p),[(c[0],T@c[1],*c[2:]) if isinstance(c,tuple) else c.transform(T[:3,:4]) for c in s.cuts],{k:[T@t for t in v] for k,v in s.at.items()},s.w)
    def transform(s,M): return s.tf(M)
    def mv(s,x=0,y=0,z=0): return s.tf(Tr(x,y,z))
    def translate(s,v): return s.tf(Tr(*v))
    def mirror(s,ax='y',both=False,k=0):
        """зеркало по оси; both=True — исходное и отражённое вместе"""
        M=Mir(ax) if isinstance(ax,str) else Mir('xyz'[int(np.argmax(np.abs(ax)))]); m=s.tf(M); return sunion(s,m,k=k) if both else m
    def many(s,Ts,k=0):
        """копии в рамках/точках Ts, объединённые (k — галтель между ними)"""
        return sunion([s.tf(_T4(t)) for t in Ts],k=k)
    def ring(s,n,a0=0,k=0):
        """n копий вокруг оси Z"""
        return s.many([Rz(a0+360*i/n) for i in range(n)],k)
    # — форма —
    def offset(s,r):
        """нарастить (r>0) или уменьшить (r<0) тело на r"""
        return SDF(_Map(s.n,lambda v:v-r,r),s.st,s.cuts,s.at,s.w)
    def shell(s,t):
        """замкнутая оболочка: стенка t внутрь от поверхности (открыть — вычесть сверху что нужно)"""
        return SDF(_Map(s.n,lambda v:np.abs(v+t/2)-t/2),s.st,s.cuts,s.at,_mn(s.w,t))
    def hollow(s,t,open='',k=0):
        """полость-стержень с толщиной стенки t; open — открытые стороны: '-z', '+x-z'… (полость выходит прямо наружу)"""
        n=s.n if isinstance(s.n,_Memo) else _Memo(s.n); s=SDF(n,s.st,s.cuts,s.at,_mn(s.w,t)); q=_Map(n,lambda v:v+t,0); lo,hi=n.lo,n.hi; e=max(1.6*t,.04*float((hi-lo).max()))
        for i in range(0,len(open),2):
            a='xyz'.index(open[i+1]); up=open[i]=='+'; c=float(hi[a]-e if up else lo[a]+e); l2,h2=q.lo.copy(),q.hi.copy(); (h2 if up else l2)[a]=np.inf if up else -np.inf
            q=_Fold(q,(lambda a,c,f:lambda *p:[f(v,c) if j==a else v for j,v in enumerate(p)])(a,c,_cmin if up else _cmax),l2,h2)
        return s.core(SDF(q),k=k)
    def core(s,*c,k=0):
        """добавить литейный стержень (полость/канал): вычитается в самом конце из всей отливки"""
        c=[x.n for x in _fld(_flat(c))]; L=([] if s.st is None else [s.st])+c; return SDF(s.n,L[0] if len(L)==1 else _Nary(L,k*_KR,1),s.cuts,s.at,s.w)
    def bake(s):
        """вырезать стержень сейчас (чтобы потом добавить детали ВНУТРИ полости)"""
        return SDF(s._root(),None,s.cuts,s.at,s.w)
    def warp(s,w,lo,hi):
        """поле в искажённых координатах: w(x,y,z)→координаты исходного тела (растяжение ≤1), lo/hi — новый габарит"""
        return SDF(_Fold(s.n,w,lo,hi),None if s.st is None else _Fold(s.st,w,lo,hi),s.cuts,s.at,s.w)
    # — точная обработка после отливки —
    def cut(s,*m): return SDF(s.n,s.st,s.cuts+_flat(m),s.at,s.w)
    def drill(s,at,d,h=None,z=None,cb=None,cs=None,name=None):
        """отверстия как в core.drill: рамки at (+Z наружу), вглубь −Z на h (None — насквозь), cb=(D,глуб) цековка, cs=D зенковка; name — запомнить рамки в .at"""
        at=_ats(at); c=_hole(d,h,z,cb,cs); r=s.cut([tf(c,t) for t in at])
        if name: r.at[name]=r.at.get(name,[])+at
        return r
    def tapped(s,at,d,P=None,h=None,name=None,thread=None):
        """резьбовые отверстия М d×P глубиной h (2·d) в рамках at. thread: True — настоящая резьба (≈1000–1600 треуг. на отверстие), False — гладкое Ø под витки с заходной фаской (≈100), None — резьба, если отверстий не больше 6"""
        import fast
        at=_ats(at); P=P or fast.near(fast.PITCH,d); H=h or 2*d; thread=len(at)<=6 if thread is None else thread
        t=fast.tap(d,P,H).translate((0,0,-H+.001))+rev([(0,-d*.55),(d*.55,0),(d*.55,.01),(0,.01)]) if thread else rev([(0,-H-.25*d),(d/2-.35*P,-H),(d/2-.35*P,-.05*d-.35*P),(d*.55,0),(d*.55,.01),(0,.01)]); r=s.cut([tf(t,a) for a in at])
        if name: r.at[name]=r.at.get(name,[])+at
        return r
    def face(s,T=None,D=None,h=60):
        """фрезеровать плоскость: снять ВСЁ выше z=0 рамки T (число — z в мировых осях); D — только в круге Ø D на высоту h (когда рядом торчит то, что резать нельзя). Припуск под фрезу добавляется сам: плоскость выходит идеально ровной"""
        T=np.eye(4) if T is None else Tr(0,0,T) if np.isscalar(T) else _T4(T); return SDF(s.n,s.st,s.cuts+[('p',T,D,h)],s.at,s.w)
    def cast(s,**kw): return cast(s,**kw)
    def part(s,mat='cast_iron',**kw):
        """отлить и вернуть Part из материала mat (kw — параметры cast); рамки .at — в info['at']"""
        return Part(cast(s,**kw),mat,at=dict(s.at))
def _hole(d,h=None,z=None,cb=None,cs=None):
    c=cyl(d,4000,-2000) if h is None else cyl(d,h+1,-h if z is None else z)
    if cb: c=c+cyl(cb[0],400,-cb[1])
    if cs: c=c+rev([(0,-cs/2),(cs/2,0),(cs/2,200),(0,200)])
    return c
def _mk(f,lo,hi): return SDF(_Leaf(f,lo,hi))
def _nary(a,k,sg):
    L=[]
    for q in a: L+=q.kids if isinstance(q,_Nary) and q.sg==sg and abs(q.k-k)<1e-9 and sg>0 else [q]
    return L[0] if len(L)==1 else _Nary(L,k,sg)
def _mrg(a):
    d={}
    for s in a:
        for k,v in s.at.items(): d[k]=d.get(k,[])+v
    return d
def _fld(a):
    for x in a:
        if not isinstance(x,SDF): raise TypeError(f'нужно поле SDF, а не {type(x).__name__}: галтель задавайте как k=…, а Manifold/Part соединяйте после .cast()')
    return a
def sunion(*a,k=0):
    """объединение полей с галтелью радиуса k (0 — без галтели). Стержни объединяются отдельно и вычитаются при отливке из всего"""
    a=_fld(_flat(a)); st=[s.st for s in a if s.st is not None]; return SDF(_nary([s.n for s in a],k*_KR,1),_nary(st,k*_KR,1) if st else None,[c for s in a for c in s.cuts],_mrg(a),_mn(*[s.w for s in a]))
def sdiff(a,*b,k=0):
    """вычесть b из a; k — радиус скругления кромки"""
    b=_fld(_flat([a,*b]))[1:]; return SDF(_Nary([a.n]+[_neg(q.n) for q in b],k*_KR,-1,(a.n.lo,a.n.hi)),a.st,a.cuts,a.at,a.w)
def sinter(*a,k=0):
    """пересечение полей; k — радиус скругления кромки"""
    a=_fld(_flat(a)); st=[s.st for s in a if s.st is not None]; return SDF(_Nary([s.n for s in a],k*_KR,-1),_nary(st,0,1) if st else None,[c for s in a for c in s.cuts],_mrg(a),_mn(*[s.w for s in a]))
# ───────────── примитивы ─────────────
def sfunc(f,lo,hi):
    """своё поле: f(x,y,z)→расстояние (массивы numpy; с наклоном ≤1), lo/hi — габарит тела"""
    return _mk(f,lo,hi)
def splane(T=None):
    """полупространство z<0 рамки T (или числа z); для пересечений и вычитаний"""
    T=np.eye(4) if T is None else Tr(0,0,T) if np.isscalar(T) else _T4(T); i=np.inf; return SDF(_Tf(_Leaf(lambda x,y,z:z,(-i,-i,-i),(i,i,0)),T))
def sbox(x,y,z,r=0,at=(0,0,0),a='ccl'):
    """параллелепипед со скруглением всех рёбер r; привязка как у core.box: c — центр, l — от 0 в плюс, h — в минус"""
    r=min(r,x/2,y/2,z/2)*1.0; c=[float(p+(0 if k=='c' else d/2 if k=='l' else -d/2)) for p,k,d in zip(at,a,(x,y,z))]; h=[float(d/2) for d in(x,y,z)]
    def f(X,Y,Z):
        q=r if r>=_RR*_H else 0.0; u=np.abs(X-c[0])-(h[0]-q); v=np.abs(Y-c[1])-(h[1]-q); w=np.abs(Z-c[2])-(h[2]-q); return np.sqrt(np.maximum(u,0)**2+np.maximum(v,0)**2+np.maximum(w,0)**2)+np.minimum(np.maximum(np.maximum(u,v),w),0)-q
    return _mk(f,[c[0]-x/2,c[1]-y/2,c[2]-z/2],[c[0]+x/2,c[1]+y/2,c[2]+z/2])
def scyl(d,h,z=0,r=0,d2=None):
    """цилиндр Ø d (вверху d2) вдоль +Z от z до z+h, r — скругление кромок"""
    if h<0: z=z+h; h=-h
    if d2 is not None and d2!=d: return scone(d,d2,h,z,r)
    R=float(d/2); zc=float(z+h/2); H=float(h/2); r=float(min(r,R,H)); return _mk(lambda X,Y,Z:_L2(np.sqrt(X*X+Y*Y)-R,np.abs(Z-zc)-H,r),(-R,-R,z),(R,R,z+h))
def scone(d1,d2,h,z=0,r=0):
    """усечённый конус Ø d1 (внизу) → Ø d2 (вверху), r — скругление кромок"""
    return srev([(0,z),(d1/2,z),(d2/2,z+h),(0,z+h)],r)
def scapsule(p0,p1,d0,d1=None):
    """капсула от p0 до p1: диаметры d0 → d1 (концы сферические)"""
    d1=d0 if d1 is None else d1; return SDF(_Sweep([p0,p1],[d0,d1],[d0,d1],[d0/2,d1/2],fl=(False,False)))
def ssphere(d,at=(0,0,0)):
    """шар Ø d"""
    c=[float(v) for v in at]; R=float(d/2); return _mk(lambda X,Y,Z:np.sqrt((X-c[0])**2+(Y-c[1])**2+(Z-c[2])**2)-R,np.array(c)-R,np.array(c)+R)
def sellip(dx,dy,dz,at=(0,0,0)):
    """эллипсоид с полными осями dx,dy,dz"""
    c=[float(v) for v in at]; a=[float(v)/2 for v in(dx,dy,dz)]; m=min(a)
    def f(X,Y,Z):
        u,v,w=(X-c[0])/a[0],(Y-c[1])/a[1],(Z-c[2])/a[2]; k0=np.sqrt(u*u+v*v+w*w); k1=np.sqrt((u/a[0])**2+(v/a[1])**2+(w/a[2])**2); return np.maximum(np.where(k0<.5,(k0-1)*m,k0*(k0-1)/np.maximum(k1,1e-9)),np.minimum((k0-1)*m,-.35*m))      # в глубине — оценка снизу, чтобы не завышать
    return _mk(f,np.array(c)-a,np.array(c)+a)
def storus(D,d,z=0):
    """тор: D — по оси сечения, d — диаметр сечения, ось Z"""
    R=float(D/2); r=float(d/2); z=float(z); return _mk(lambda X,Y,Z:np.sqrt((np.sqrt(X*X+Y*Y)-R)**2+(Z-z)**2)-r,(-R-r,-R-r,z-r),(R+r,R+r,z+r))
def _cs(c):
    """CrossSection из контура: сам CrossSection, список точек, (w,h[,r[,cx,cy]]) или число-диаметр"""
    if isinstance(c,CrossSection): return c
    if np.isscalar(c): return circ2(c)
    if np.ndim(c)==1: return rect2(c[0],c[1],c[2] if len(c)>2 else 0,tuple(c[3:5]) if len(c)>4 else (0,0))
    return poly2(c)
def _sh(c):
    """плоское поле контура: замкнутая формула для круга и прямоугольника, иначе многоугольник"""
    if np.isscalar(c): return _Rect(c,c,c/2)
    if isinstance(c,(tuple,list)) and np.isscalar(c[0]): return _Rect(*c)
    return _Poly(_cs(c))
def sprism(cs,h,z=0,r=0,rb=None,draft=0):
    """выдавить контур (CrossSection | точки | (w,h,r) | Ø) по +Z от z на h. r — скругление верхних рёбер, rb — нижних (по умолчанию как r), draft — литейный уклон, ° (вверх сужается)"""
    if h<0: z=z+h; h=-h
    q=_sh(cs); rb=r if rb is None else rb; zc=float(z+h/2); H=float(h/2); r,rb=float(min(r,h/2)),float(min(rb,h/2)); ta=math.tan(math.radians(draft)); ca=math.cos(math.radians(draft)); z=float(z); g=max(0,-h*ta)
    def f(G,X,Y,Z):
        d=G(0)
        if draft: d=(d+(Z-z)*ta)*ca
        w=np.abs(Z-zc)-H
        return _L2(d,w,r) if r==rb else np.where(Z>zc,_L2(d,w,r),_L2(d,w,rb))
    return SDF(_PLeaf([q],lambda X,Y,Z:(X,Y),f,(q.lo[0]-g,q.lo[1]-g,z),(q.hi[0]+g,q.hi[1]+g,z+h)))
def srev(pts,r=0):
    """тело вращения вокруг Z: pts — замкнутый контур [(радиус,z),…] (или CrossSection), r — скругление"""
    P=pts if isinstance(pts,CrossSection) else None; p0=None
    if P is None:
        L=[(max(0.0,float(a)),float(b)) for a,b in pts]; Q=[]
        for i,p in enumerate(L):
            Q.append(p); n=L[(i+1)%len(L)]
            if p[0]<1e-6 and n[0]<1e-6 and abs(p[1]-n[1])>1e-9: m=2*max(a for a,_ in L)+abs(p[1]-n[1])+50; Q+=[(-m,p[1]),(-m,n[1])]    # ось — не граница тела
        P=poly2(Q,r); p0=[_Poly(poly2(Q))] if r else None
    q=_Poly(P); R=float(q.hi[0]); return SDF(_PLeaf([q],lambda X,Y,Z:(np.sqrt(X*X+Y*Y),Z),lambda G,X,Y,Z:G(0),(-R,-R,q.lo[1]),(R,R,q.hi[1]),p0,r))
def _vals(v,u,u0):
    """значения вдоль пути: число | список по исходным точкам (или равномерно) | функция доли 0..1 | [(доля,значение),…]"""
    if callable(v): return np.array([v(t) for t in u],float)
    v=np.asarray(v,float)
    if v.ndim==0: return np.full(len(u),float(v))
    if v.ndim==2: return np.interp(u,v[:,0],v[:,1])
    return np.interp(u,u0 if len(v)==len(u0) else np.linspace(0,1,len(v)),v)
def _path(path,r=None,closed=False,ang=26,step=5):
    """путь для протяжки: углы скруглить радиусом r; пологие изломы (<ang°) сгладить сплайном, острые оставить → (точки, доли длины, доли исходных точек)"""
    P=np.asarray(path,float); L=lambda Q:np.r_[0,np.cumsum(np.linalg.norm(np.diff(Q,axis=0),axis=1))]; u0=L(P); u0=u0/u0[-1]
    if r: P=round_path(P,r,closed,step=step)
    elif len(P)>2:
        Q=np.vstack([P[-1],P,P[0]]) if closed else P; d=np.diff(Q,axis=0); d=d/np.linalg.norm(d,axis=1,keepdims=True); k=np.degrees(np.arccos(np.clip((d[:-1]*d[1:]).sum(1),-1,1)))
        if closed:
            if k.max()<ang and k.max()>step: P=spline(P,int(math.ceil(k.max()/step)),True)
        else:
            c=[0]+[i+1 for i in range(len(k)) if k[i]>=ang]+[len(P)-1]; out=[]
            for a,b in zip(c[:-1],c[1:]): km=k[a:b-1].max() if b-a>1 else 0; out.append((spline(P[a:b+1],int(math.ceil(km/step))) if km>step else P[a:b+1])[:-1])
            P=np.vstack(out+[P[-1:]])
    S=L(P); return P,S/S[-1],u0
def stube(path,D,r=None,flat=True,closed=False):
    """труба/пруток вдоль ломаной path: D — диаметр: число, список (по точкам или равномерно), функция доли 0..1; r — радиус скругления углов; flat — плоские торцы (иначе сферы); пологие изломы сглаживаются сами"""
    P,u,u0=_path(path,r,closed); d=_vals(D,u,u0); fl=flat if isinstance(flat,tuple) else (flat,flat); return SDF(_Sweep(P,d,d,d/2,closed=closed,fl=fl))
def _sec(v):
    """сечение (w,h,r): число-диаметр | (w,h) — овал | (w,h,r)"""
    if np.isscalar(v): return (float(v),float(v),v/2)
    w,h=float(v[0]),float(v[1]); return (w,h,min(float(v[2]) if len(v)>2 else 1e9,w/2,h/2))
def ssweep(path,secs,up=None,r=None,flat=True,closed=False):
    """переменное сечение вдоль пути: secs — одно сечение или список: Ø | (w,h) овал | (w,h,r) прямоугольник со скруглением; список распределяется равномерно, либо [(доля,сечение),…]. w — вдоль up×путь… см. up: куда смотрит w в начале"""
    P,u,_=_path(path,r,closed)
    if isinstance(secs,list):
        if isinstance(secs[0],tuple) and len(secs[0])==2 and not np.isscalar(secs[0][1]) or (isinstance(secs[0],tuple) and len(secs[0])==2 and secs[0][0]==0): t=[float(a) for a,_ in secs]; q=[_sec(b) for _,b in secs]
        else: q=[_sec(b) for b in secs]; t=np.linspace(0,1,len(q))
    else: q=[_sec(secs)]*2; t=[0,1]
    q=np.array(q); W,H,R=(np.interp(u,t,q[:,i]) for i in range(3)); fl=flat if isinstance(flat,tuple) else (flat,flat); return SDF(_Sweep(P,W,H,R,up,closed,fl))
def sloft(secs,r=0,rb=None,smooth=True):
    """тело по сечениям вдоль Z: secs=[(z,контур),…], контур — (w,h[,r[,cx,cy]]) | CrossSection | точки | Ø. smooth — плавно (иначе линейчато); r/rb — скругление торцевых рёбер (верх/низ)"""
    secs=sorted(secs,key=lambda t:t[0]); Z=np.array([float(a) for a,_ in secs]); Q=[_sh(b) for _,b in secs]; n=len(Z)
    for q in Q: q.soft=True
    zf=np.linspace(Z[0],Z[-1],40*(n-1)+1); E=np.eye(n)
    if smooth and n>2:
        from scipy.interpolate import CubicHermiteSpline
        def basis(v):
            d=np.gradient(v,Z); d[0]=0 if v[0]==v[1] else (v[1]-v[0])/(Z[1]-Z[0]); d[-1]=0 if v[-1]==v[-2] else (v[-1]-v[-2])/(Z[-1]-Z[-2]); return CubicHermiteSpline(Z,v,d)(zf)
        B=[basis(E[i]) for i in range(n)]
    else: B=[np.interp(zf,Z,E[i]) for i in range(n)]
    G=[np.gradient(b,zf) for b in B]; e=.6*float(max(np.max([q.hi for q in Q],0)-np.min([q.lo for q in Q],0))); u,v=np.meshgrid(*[np.linspace(a-e,b+e,22) for a,b in zip(np.min([q.lo for q in Q],0),np.max([q.hi for q in Q],0))]); g=np.stack([q(u.ravel(),v.ravel()) for q in Q],1)@np.stack(G)
    gm=float((g*g).max())*1.03; g1=np.abs(g*np.gradient(g,zf,axis=1)/(1+g*g)**1.5).max(); D1=float(np.clip(.16/max(g1,1e-9),4,1e4))      # у поверхности делим на местный наклон стенки, вдали — на наибольший: расстояние не должно завышаться
    zc=float((Z[0]+Z[-1])/2); H=float((Z[-1]-Z[0])/2); rb=r if rb is None else rb; r,rb=float(r),float(rb)
    def f(G_,X,Y,z):
        zz=np.clip(z,Z[0],Z[-1]); a,b=float(np.min(zz)),float(np.max(zz)); i0=np.searchsorted(zf,a,'right')-1; i1=np.searchsorted(zf,b)+1; d=0;g=0
        for i,(bb,gg) in enumerate(zip(B,G)):
            if np.abs(bb[max(0,i0):i1+1]).max()>1e-9 or np.abs(gg[max(0,i0):i1+1]).max()>1e-9: v=G_(i); d=d+v*np.interp(zz,zf,bb).astype(z.dtype); g=g+v*np.interp(zz,zf,gg).astype(z.dtype)
        g=g*g; d=d/np.sqrt(1+g+np.maximum(gm-g,0)*np.minimum(np.abs(d)/D1,1)); w=np.abs(z-zc)-H; return _L2(d,w,r) if r==rb else np.where(z>zc,_L2(d,w,r),_L2(d,w,rb))
    lo=np.min([q.lo for q in Q],0); hi=np.max([q.hi for q in Q],0); e=.06*(hi-lo) if smooth and n>2 else 0*lo; return SDF(_PLeaf(Q,lambda X,Y,Z:(X,Y),f,(*(lo-e),Z[0]),(*(hi+e),Z[-1])))
# ───────────── отливка: поле → сетка ─────────────
_BL=16      # размер блока сетки, узлов
class _Field:
    """вычислитель поля на сетке lo+h·(i,j,k), разбитой на блоки: дальние ветви дерева в блоке не считаются"""
    def __init__(s,n,lo,h,N,mar=2.6):
        B=_BL; s.n=n; s.lo=lo; s.h=h; s.N=N; s.f8=float(np.abs([lo,lo+h*np.array(N)]).max())>1500*h; s.nb=[(m+B-1)//B for m in N]; c=[lo[i]+h*(B*np.arange(s.nb[i])+(B-1)/2) for i in range(3)]; X=np.stack(np.meshgrid(*c,indexing='ij'),-1).reshape(-1,3); v,s.pl=n.prep(X[:,0],X[:,1],X[:,2],(B*math.sqrt(3)/2+mar)*h); s.v=np.broadcast_to(v,(len(X),))
    def grid(s):
        """значения во всех узлах (float32), плитами-блоками; вдали от поверхности — константа нужного знака"""
        B=_BL; h=s.h; D=np.empty(s.N,np.float32); ax=[(s.lo[i]+h*np.arange(s.N[i])).astype(np.float32) for i in range(3)]; near=np.abs(s.v)<=(B*math.sqrt(3)/2+2.1)*h*1.03; J=[]; b=0
        for i in range(s.nb[0]):
            for j in range(s.nb[1]):
                for k in range(s.nb[2]):
                    q=(slice(i*B,(i+1)*B),slice(j*B,(j+1)*B),slice(k*B,(k+1)*B))
                    if near[b]: J.append((b,q))
                    else: D[q]=s.v[b]
                    b+=1
        s.act=len(J)
        for b,q in J: D[q]=s.n.evb(b,s.pl,ax[0][q[0]][:,None,None],ax[1][q[1]][None,:,None],ax[2][q[2]][None,None,:])
        return D
    def block(s,P): q=np.clip(((P-s.lo)/(s.h*_BL)).astype(np.int64),0,np.array(s.nb)-1); return (q[:,0]*s.nb[1]+q[:,1])*s.nb[2]+q[:,2]
    def at(s,P):
        """точные значения в точках P[n,3] (внутри сетки)"""
        b=s.block(P); o=np.argsort(b,kind='stable'); b=b[o]; Q=P[o] if s.f8 else P[o].astype(np.float32); st=np.r_[0,np.flatnonzero(np.diff(b))+1,len(b)] if len(b) else [0]; out=np.empty(len(P))
        for i in range(len(st)-1): a,e=st[i],st[i+1]; out[a:e]=s.n.evb(b[a],s.pl,Q[a:e,0],Q[a:e,1],Q[a:e,2])
        r=np.empty(len(P)); r[o]=out; return r
_W4=np.array([[1,-1,-1],[-1,-1,1],[-1,1,-1],[1,1,1]],float)
@lru_cache(None)
def _tables():
    """таблицы двойственного контурирования: [знаки 8 углов][решения по 6 граням][ребро] → номер лоскута поверхности в ячейке"""
    bit=lambda p:p[0]|p[1]<<1|p[2]<<2; E={}; EL=[]; FC=[]
    for a in range(3):
        u,v=(a+1)%3,(a+2)%3
        for j in range(4): p=[0,0,0]; p[u]=j&1; p[v]=j>>1; q=list(p); q[a]=1; EL.append((bit(p),bit(q))); E[frozenset(EL[-1])]=len(EL)-1
        for sd in(0,1):
            c=[]
            for du,dv in((0,0),(1,0),(1,1),(0,1)): p=[0,0,0]; p[a]=sd; p[u]=du; p[v]=dv; c.append(bit(p))
            FC.append(c)
    T=np.full((256,64,12),-1,np.int8); C=np.zeros((256,64),np.int8)
    for cs in range(256):
        ins=[cs>>b&1 for b in range(8)]; amb=[i for i,c in enumerate(FC) if ins[c[0]]==ins[c[2]]!=ins[c[1]]==ins[c[3]]]; cr=[i for i,(p,q) in enumerate(EL) if ins[p]!=ins[q]]
        for m in range(1<<len(amb)):
            dec=sum(1<<amb[t] for t in range(len(amb)) if m>>t&1); par=list(range(12))
            def fd(i):
                while par[i]!=i: i=par[i]
                return i
            for fi,c in enumerate(FC):
                e=[E[frozenset((c[i],c[(i+1)%4]))] for i in range(4)]; x=[i for i in range(4) if ins[c[i]]!=ins[c[(i+1)%4]]]
                if len(x)==2: par[fd(e[x[0]])]=fd(e[x[1]])
                elif len(x)==4:
                    for i in range(4):
                        if ins[c[i]]!=(dec>>fi&1): par[fd(e[i-1])]=fd(e[i])
            ids={}
            for i in cr: T[cs,dec,i]=ids.setdefault(fd(i),len(ids))
            C[cs,dec]=len(ids)
    return T,C,FC
def _dual(D,lo,h,f,tops=()):
    """двойственное контурирование: вершина на лоскут ячейки в точке минимума ошибки касательных плоскостей (острые кромки и углы сохраняются) → V,F. tops — плоскости (нормаль, смещение) верха припусков: там корень известен сразу"""
    T,C,FC=_tables(); S=D<0; I=[];A=[];B=[]
    for a in range(3):
        s0=[slice(None)]*3; s1=[slice(None)]*3; s0[a]=slice(0,-1); s1[a]=slice(1,None); i=np.stack(np.nonzero(S[tuple(s0)]!=S[tuple(s1)]),1); j=i.copy(); j[:,a]+=1; I.append(i); A.append(D[tuple(i.T)].astype(float)); B.append(D[tuple(j.T)].astype(float))
    ax=np.repeat([0,1,2],[len(i) for i in I]); I=np.vstack(I); d0=np.concatenate(A); d1=np.concatenate(B); M=len(I); ar=np.arange(M)
    if not M: return np.zeros((0,3)),np.zeros((0,3),int)
    G=lo+h*I; t=np.clip(d0/(d0-d1),.001,.999); e=.02*h; Ib=I.copy(); Ib[ar,ax]+=1
    def grad(q): v=f.at((q[None]+_W4[:,None]*e).reshape(-1,3)).reshape(4,-1); return v.T@_W4/(4*e)
    def gnode(J):                                   # наклон поля в узле — центральные разности по сетке
        g=np.empty((M,3)); top=np.array(D.shape)-1
        for i in range(3): a=J.copy(); b=J.copy(); a[:,i]=np.maximum(a[:,i]-1,0); b[:,i]=np.minimum(b[:,i]+1,top[i]); g[:,i]=(D[tuple(b.T)].astype(float)-D[tuple(a.T)])/(h*(b[:,i]-a[:,i]))
        return g
    ga,gb=gnode(I),gnode(Ib); la,lb=np.linalg.norm(ga,axis=1),np.linalg.norm(gb,axis=1); ok=(np.abs(la-1)<.012)&(np.abs(lb-1)<.012)&((ga*gb).sum(1)>.975*la*lb)
    s0,s1=ga[ar,ax]*h,gb[ar,ax]*h                    # гладкое место: корень эрмитова кубического полинома, нормаль — между узлами
    c2,c3=3*(d1-d0)-2*s0-s1,2*(d0-d1)+s0+s1; th=t.copy()
    for _ in range(2): v=((c3*th+c2)*th+s0)*th+d0; g=(3*c3*th+2*c2)*th+s0; th=np.clip(th-v/np.where(np.abs(g)<.05*h,np.inf,g),.001,.999)
    tp=[]
    for nn,cc in tops: z0,z1=G@nn-cc,(G+h*(Ib-I))@nn-cc; k=np.flatnonzero((np.abs(np.where(d0<0,d1-z1,d0-z0))<1e-3*h)&(z0*z1<0)); th[k]=np.clip(z0[k]/(z0[k]-z1[k]),.001,.999); ok[k]=True; tp.append((k,nn))
    t=np.where(ok,th,t); J=np.flatnonzero(~ok); f0=d0.copy(); f1=d1.copy(); a0=np.zeros(M); a1=np.ones(M)
    for k in range(3):                              # иначе — точные значения поля: секущие с вилкой
        p=G.copy(); p[ar,ax]+=h*t
        if k==2 or not len(J): break
        v=f.at(p[J]); m=(v<0)==(f0[J]<0); bad=np.abs(v)>.004*h; a0[J]=np.where(m,t[J],a0[J]); f0[J]=np.where(m,v,f0[J]); a1[J]=np.where(m,a1[J],t[J]); f1[J]=np.where(m,f1[J],v); J=J[bad]
        t[J]=np.clip(a0[J]+(a1[J]-a0[J])*f0[J]/np.where(f0[J]==f1[J],1,f0[J]-f1[J]),.001,.999)
    n=ga+(gb-ga)*t[:,None]; J=np.flatnonzero(~ok)
    if len(J): n[J]=grad(p[J])
    for k,nn in tp: n[k]=nn
    n/=np.maximum(np.linalg.norm(n,axis=1,keepdims=True),1e-9); nc=np.array(D.shape)-1; ci=[];ce=[]
    for j in range(4): c=I.copy(); c[ar,(ax+1)%3]-=j&1; c[ar,(ax+2)%3]-=j>>1; ci.append((c[:,0]*nc[1]+c[:,1])*nc[2]+c[:,2]); ce.append(ax*4+j)
    ci=np.stack(ci,1); ce=np.stack(ce,1); uc,sl=np.unique(ci.ravel(),return_inverse=True); sl=sl.reshape(ci.shape); cx=np.stack([uc//(nc[1]*nc[2]),uc//nc[2]%nc[1],uc%nc[2]],1)
    cv=np.stack([D[cx[:,0]+(b&1),cx[:,1]+(b>>1&1),cx[:,2]+(b>>2&1)] for b in range(8)],1).astype(float); cs=((cv<0)*(1<<np.arange(8))).sum(1); dec=np.zeros(len(uc),int)
    for i,c in enumerate(FC): q=cv[:,c]; u=q<0; am=(u[:,0]==u[:,2])&(u[:,1]==u[:,3])&(u[:,0]!=u[:,1]); x=q[:,0]*q[:,2]; y=q[:,1]*q[:,3]; dec|=(am&np.where(u[:,0],x>y,y>x)).astype(int)<<i
    nv=C[cs,dec].astype(int); base=np.r_[0,np.cumsum(nv)[:-1]]; vid=base[sl]+T[cs[sl],dec[sl],ce]; nV=int(nv.sum()); org=lo+h*(cx[np.repeat(np.arange(len(uc)),nv)]+.5)
    w=vid.ravel(); r=np.repeat(ar,4); cnt=np.bincount(w,minlength=nV).astype(float); pr=p[r]-org[w]; nr=n[r]; sm=lambda q:np.bincount(w,q,nV)/cnt; m=np.stack([sm(pr[:,i]) for i in range(3)],1); dd=(nr*pr).sum(1); Q=np.zeros((nV,3,3))
    for i in range(3):
        for j in range(i,3): Q[:,i,j]=Q[:,j,i]=sm(nr[:,i]*nr[:,j])
    b=np.stack([sm(nr[:,i]*dd) for i in range(3)],1)-np.einsum('nij,nj->ni',Q,m); lam,U=np.linalg.eigh(Q); iv=np.where(lam>.05*lam[:,2:],1/np.maximum(lam,1e-9),0); dx=m+np.einsum('nij,nj->ni',U,iv*np.einsum('nji,nj->ni',U,b))
    X=np.clip(dx,-h,h)+org; j=np.flatnonzero(sum(sm(nr[:,i])**2 for i in range(3))<.985); j=j[np.abs(f.at(X[j]))>.02*h]; q=np.clip(dx[j],-.5*h,.5*h)+org[j]
    if len(j):                                      # не острая кромка: посадить на поверхность вдоль средней нормали
        g=np.stack([sm(nr[:,i]) for i in range(3)],1)[j]; g/=np.maximum(np.linalg.norm(g,axis=1,keepdims=True),1e-6)
        for _ in range(2): q=q-g*np.clip(f.at(q),-.5*h,.5*h)[:,None]
    X[j]=q; q=vid[:,[0,1,3,2]]; q=np.where((d0<0)[:,None],q,q[:,::-1]); m1=(X[q[:,0]]+X[q[:,2]])/2; m2=(X[q[:,1]]+X[q[:,3]])/2; far=np.abs(((m1-m2)*n).sum(1))>.012*h; pick=np.zeros(M,bool)
    if far.any(): v=np.abs(f.at(np.vstack([m1[far],m2[far]]))).reshape(2,-1); pick[far]=v[1]<v[0]
    return X,np.where(pick[:,None],q[:,[0,1,3,1,2,3]],q[:,[0,1,2,0,2,3]]).reshape(-1,3)
def _solid(V,F):
    s=Manifold(Mesh(np.ascontiguousarray(V,np.float32),np.ascontiguousarray(F,np.uint32))); return s if s.status()==m3.Error.NoError and not s.is_empty() else None
def _crumbs(V,F,keep,h=1.0,say=True):
    """выбросить обособленные крошки и залить пузырьки меньше доли keep от наибольшего куска; о потерянных и отдельно лежащих телах — предупредить (обычно это бобышка, не достающая до тела)"""
    from scipy.sparse import coo_matrix
    from scipy.sparse.csgraph import connected_components
    n,l=connected_components(coo_matrix((np.ones(len(F)*2,np.int8),(np.r_[F[:,0],F[:,1]],np.r_[F[:,1],F[:,2]])),shape=(len(V),)*2),directed=False)
    if n==1: return V,F
    c=l[F[:,0]]; o=V.mean(0); u=np.bincount(c,np.einsum('ij,ij->i',V[F[:,0]]-o,np.cross(V[F[:,1]]-o,V[F[:,2]]-o))/6,n); v=np.abs(u); m=int(np.argmax(v)); ok=v>=keep*v[m]; q=[i for i in np.flatnonzero((v>30*h**3)&(u*u[m]>0)) if i!=m]      # у пустот объём другого знака
    if q and say: _say(f'cast: отдельных кусков, не касающихся тела: {len(q)} — '+', '.join(f'у {np.round(V[l==i].mean(0)).astype(int).tolist()} {v[i]/1000:.1f} см³'+('' if ok[i] else ' (выброшен)') for i in q[:5])+'; заглубите их в тело')
    F=F[ok[c]]; u,i=np.unique(F,return_inverse=True); return V[u],i.reshape(-1,3)
def _vol(V,F): o=V[F[0,0]]; return float(np.einsum('ij,ij->',V[F[:,0]]-o,np.cross(V[F[:,1]]-o,V[F[:,2]]-o)))/6
def _closed(F):
    """замкнута ли сетка: у каждого ребра есть встречное (то же условие, что у Manifold, но в десятки раз быстрее)"""
    n=int(F.max())+1; a=np.concatenate([F[:,0],F[:,1],F[:,2]]); b=np.concatenate([F[:,1],F[:,2],F[:,0]]); return bool((a!=b).all()) and np.array_equal(np.sort(a*n+b),np.sort(b*n+a))
def _qem(V,F,n,agg=6.0):
    """упрощение по квадрикам до n треугольников → (V,F) или None, если сетка перестала быть замкнутой"""
    import fast_simplification as fs
    a,b=fs.simplify(np.ascontiguousarray(V,np.float64),np.ascontiguousarray(F,np.int32),target_count=int(min(max(4,n),len(F))),agg=agg); b=np.asarray(b,np.int64); return (np.asarray(a,float),b) if len(b)>3 and _closed(b) else None
def _reduce(V,F,tol,f,v0):
    """упрощать ступенями, пока отклонение сетки от поля не превысит допуск: tol — на 97 % площади кривых мест, 0,6·tol — на 60 % (плавные стенки)"""
    def dev(V,F):
        P=V[F]; b=f.block(P.mean(1)); k=b*7919%1009<1009*min(1,72/max(1,f.act)); P=P[k] if k.sum()>200 else P[::(len(P)//4000)+1]; P=P[::len(P)//4500+1];      # выборка блоками: заходов в дерево поля меньше
        A=np.linalg.norm(np.cross(P[:,1]-P[:,0],P[:,2]-P[:,0]),axis=1); d=np.abs(f.at(np.vstack([P.mean(1),(P[:,0]+P[:,1])*.45+P[:,2]*.1,(P[:,1]+P[:,2])*.45+P[:,0]*.1,(P[:,2]+P[:,0])*.45+P[:,1]*.1]))).reshape(4,-1).max(0); c=d>.05*tol; T=A.sum(); A=A[c]; d=d[c]
        if A.sum()<.002*T: return np.zeros(2)
        o=np.argsort(d); c=np.cumsum(A[o]); return d[o][np.minimum(len(d)-1,np.searchsorted(c,np.array([.6,.97])*c[-1]))]
    best=(V,F); lim=np.hypot([.6*tol,tol],1.04*dev(V,F)); n=.1*len(F); lo=0
    for _ in range(8):
        q=_qem(best[0],best[1],n); d=np.inf if q is None or abs(_vol(*q)-v0)>.01*v0 else float((dev(q[0],q[1])/lim).max()); n0=len(best[1])
        if d<=1:
            best=q; n1=len(q[1])
            if n1>.95*n0: break
            n=max(n1*min(.8,max(.35,d)),(n1+lo)/2 if lo else 0)
        else: lo=max(lo,n); n=math.sqrt(n0*n)
        if n>.88*len(best[1]) or n<8: break
    return _solid(*best) if best[1] is not F else None
class _NoKey(Exception): pass
def _fp(h,x,seen):
    """отпечаток поля для кэша: обойти дерево узлов, замыкания функций, контуры и тела; незнакомый объект → _NoKey (не кэшировать)"""
    t=type(x); w=lambda *a:h.update(repr(a).encode())
    if x is None or t in(bool,int,float,str,bytes): return w(t.__name__,x)
    if isinstance(x,np.generic): return w('n',x.item())
    if id(x) in seen: return w('=',seen[id(x)][0])
    seen[id(x)]=(len(seen),x)
    if t is np.ndarray:
        if x.dtype==object: raise _NoKey
        w('a',x.dtype.str,x.shape); h.update(np.ascontiguousarray(x).tobytes())
    elif t in(tuple,list): w(t.__name__,len(x)); [_fp(h,v,seen) for v in x]
    elif t is dict: w('d',len(x)); [(w(str(k)),_fp(h,x[k],seen)) for k in sorted(x,key=str)]
    elif t is CrossSection: _fp(h,[np.asarray(p) for p in x.to_polygons()],seen)
    elif t is Manifold: _fp(h,list(mesh_vf(x)),seen)
    elif t is types.CodeType: w('c',x.co_code,x.co_names,x.co_varnames,x.co_freevars); _fp(h,x.co_consts,seen)
    elif t is types.FunctionType:
        w('f',x.__module__,x.__qualname__)
        if x.__module__==__name__ and not x.__closure__ and '<' not in x.__qualname__ or (x.__module__ or '').split('.')[0] in('numpy','scipy','core','fast'): return      # тексты модулей в ключе и так есть
        _fp(h,x.__code__,seen); _fp(h,x.__defaults__,seen); _fp(h,x.__kwdefaults__,seen); [_fp(h,c.cell_contents,seen) for c in x.__closure__ or ()]
        if x.__module__!=__name__:                          # своя функция пользователя: и значения её глобальных имён
            C=[x.__code__]; N=set()
            while C: c=C.pop(); N|=set(c.co_names); C+=[k for k in c.co_consts if type(k) is types.CodeType]
            for k in sorted(N&set(x.__globals__)): w(k); _fp(h,x.__globals__[k],seen)
    elif t in(set,frozenset): w('s',sorted(map(repr,x)))
    elif t is types.ModuleType:
        w('m',x.__name__); p=getattr(x,'__file__',None) or ''
        if p and x.__name__ not in('sdf','core','fast') and 'site-packages' not in p and not os.path.abspath(p).lower().startswith((sys.base_prefix.lower(),sys.prefix.lower())):      # свой модуль — по содержимому файла
            with open(p,'rb') as g: h.update(g.read())
    elif t is type:
        if x.__module__.split('.')[0] not in('builtins','numpy',__name__): raise _NoKey
        w('t',x.__qualname__)
    elif t in(types.BuiltinFunctionType,np.ufunc,type(...)) or t.__module__.split('.')[0]=='numpy' and callable(x): w('b',getattr(x,'__name__',str(t)))
    elif t.__module__==__name__: w(t.__name__); d={k:getattr(x,k) for k in x.__slots__ if k!='at'} if t is SDF else {'A':x.A} if t is _Co else {'q':x.q} if t is _Memo else dict(vars(x)); _fp(h,d,seen)
    else: raise _NoKey
def _src():
    h=hashlib.blake2b(digest_size=8); D=os.path.dirname(os.path.abspath(sys.modules['core'].__file__))
    for n in(os.path.abspath(__file__),os.path.join(D,'core.py'),os.path.join(D,'fast.py')):
        with open(n,'rb') as f: h.update(f.read())
    return h.hexdigest()
try: _SRC=_src()
except OSError: _SRC=None
CACHE=os.path.join(os.path.dirname(os.path.abspath(__file__)),'tmp','sdf','cache')      # папка готовых отливок; отключить — переменная среды SDF_CACHE=0 или cast(…,cache=False)
def field_key(s,*par):
    """отпечаток поля и параметров отливки (None — поле содержит незнакомые объекты, кэш не используется)"""
    if _SRC is None: return None
    try:
        h=hashlib.blake2b(_SRC.encode(),digest_size=16); _fp(h,[s,list(par)],{}); return h.hexdigest()
    except (_NoKey,RecursionError,OSError,ValueError): return None
def _load(k):
    try:
        with np.load(os.path.join(CACHE,k+'.npz')) as z: m=_solid(z['V'],z['F']); i=eval(str(z['i']),{}); 
        if m is None: return None
        os.utime(os.path.join(CACHE,k+'.npz')); 
        for t in i.pop('msg'): print(t)
        return m,i
    except Exception: return None
def _store(k,m,i,msg):
    """записать отливку; вернуть тело, каким его потом отдаст кэш (одинаковый результат при первом и повторном запуске)"""
    V,F=mesh_vf(m); q=_solid(V,F)
    if q is None or abs(q.volume()/m.volume()-1)>1e-5: return m
    try:
        os.makedirs(CACHE,exist_ok=True); p=os.path.join(CACHE,k); t=f'{p}.{os.getpid()}.tmp.npz'; np.savez_compressed(t,V=V,F=F,i=repr(dict(i,msg=msg))); os.replace(t,p+'.npz'); L=[e for e in os.scandir(CACHE)]
        if len(L)>900:
            for e in sorted(L,key=lambda e:e.stat().st_mtime)[:300]: os.remove(e.path)
    except OSError: pass
    return q
_MSG=[]
def _say(t): _MSG.append(t); print(t)
def cast(s,bounds=None,res=None,simplify=None,tris=None,keep=.02,method='dual',info=False,cache=True):
    """отлить поле в замкнутый Manifold. res — шаг сетки, мм (None: габарит/90 в пределах 0,6…4 и не крупнее половины стенки); bounds=((x,y,z),(x,y,z)) — обрезать коробкой;
    simplify — допуск упрощения, мм (None: 0,05·res; 0 — не упрощать); tris — вместо допуска нужное число треугольников (до сверления); keep — выбросить куски мельче этой доли;
    method: 'dual' — с острыми кромками, 'mc' — marching cubes (scikit-image). Скругления кромок мельче 1,7·res отливаются острыми. После отливки выполняются .drill/.tapped/.face/.cut.
    Готовая отливка запоминается в tmp/sdf/cache: то же поле с теми же параметрами второй раз берётся с диска за миллисекунды (cache=False — отлить заново)"""
    global _H
    k=field_key(s,bounds,res,simplify,tris,keep,method) if cache and os.environ.get('SDF_CACHE')!='0' else None; r=_load(k) if k else None
    if r is None:
        _MSG.clear()
        try: r=_cast(s,bounds,res,simplify,tris,keep,method)
        finally: _H=0.0
        if k: r=(_store(k,*r,list(_MSG)),r[1])
    return r if info else r[0]
def _cast(s,bounds,res,simplify,tris,keep,method):
    global _H
    n=s._root()
    if bounds is not None: a,b=np.minimum(*bounds),np.maximum(*bounds); n=_Nary([n,sbox(*(b-a),at=(a+b)/2,a='ccc').n],0,-1)
    lo,hi=n.lo,n.hi
    if not np.isfinite(lo).all() or not np.isfinite(hi).all(): raise ValueError('поле бесконечно — задайте bounds')
    L=float((hi-lo).max()); h=float(res) if res else min(4.0,max(.6,L/90))
    if s.w and not res: h=max(min(h,s.w*.5),L/240)
    if s.w and h>.85*s.w: _say(f'cast: шаг {h:.1f} мм грубее стенки {s.w:.1f} мм — тонкие места могут пропасть, уменьшите res')
    lim=float(np.prod((hi-lo)/h+4))
    if lim>3.5e7: h*=(lim/3.5e7)**(1/3); _say(f'cast: сетка слишком мелкая для габарита {np.round(hi-lo)} — res увеличен до {h:.2f} мм')
    _H=h; tops=[]
    for c in s.cuts:
        if isinstance(c,tuple) and (not c[2] or c[2]>4*h): n=_Stock(n,c[1],min(.7,.6*h),1.5*h,c[2]/2-.6*h if c[2] else None); tops.append((np.array(n.n),n.c+n.a))
    lo,hi=n.lo,n.hi; lo=lo-1.637*h; N=tuple(int(math.ceil((hi[i]-lo[i])/h+1.6))+1 for i in range(3)); f=_Field(n,lo,h,N); D=f.grid()
    for i in range(3): q=np.moveaxis(D,i,0); np.maximum(q[0],.3*h,out=q[0]); np.maximum(q[-1],.3*h,out=q[-1])      # габарит указан тесно — закрыть по границе сетки
    if not (D<0).any(): raise ValueError(f'пустая отливка: поле нигде не отрицательно (res={h:.2f} мм, габарит {np.round(hi-lo,1)})')
    if method=='mc':
        from skimage.measure import marching_cubes
        D=np.where(np.abs(D)<1e-3*h,1e-3*h,D); V,F,_,_=marching_cubes(D,0.0,spacing=(h,)*3,gradient_direction='ascent'); V=V+lo
    else: V,F=_dual(D,lo,h,f,tops)
    del D
    if keep: V,F=_crumbs(V,F,keep,h)
    v0=_vol(V,F); n0=len(F); tol=max(.07,.05*h) if simplify is None else simplify
    if v0<0: F=F[:,::-1]; v0=-v0
    def raw():                                      # тело из полной сетки строится долго (сотни тысяч треугольников) — только если упростить не вышло
        m=_solid(V,F)
        if m is None: raise ValueError('отливка не замкнулась — измените res')
        return m
    if tris: q=_qem(V,F,tris); m=(_solid(*q) if q else None) or raw().simplify(tol)
    elif tol>0: m=(_reduce(V,F,tol,f,v0) or raw()).simplify(.02*h)
    else: m=raw()
    m=_machine(m,s.cuts,keep,h); return m,dict(res=float(h),nodes=N,raw=n0,tris=m.num_tri())
def _machine(m,cuts,keep=.02,h=1.0):
    C=[c for c in cuts if not isinstance(c,tuple)]
    for c in cuts:
        if isinstance(c,tuple):
            if c[2]: C.append(cyl(c[2],c[3]).transform(c[1][:3,:4])); continue
            z=c[1][:3,2]/np.linalg.norm(c[1][:3,2]); m=m.trim_by_plane(tuple(-z),float(-z@c[1][:3,3]))
    if C: m=Manifold.batch_boolean([m]+C,OpType.Subtract)
    if cuts: m=m.simplify(.01)
    if cuts and keep:
        V,F=mesh_vf(m); V,G=_crumbs(V.astype(float),F.astype(np.int64),keep,h,not any('отдельных' in t for t in _MSG))      # обрезки выбросить; закрытые полости (оболочки с отрицательным объёмом) остаются
        if len(G)<len(F): m=_solid(V,G) or m
    if m.is_empty(): raise ValueError('мехобработка срезала всю отливку')
    return m
# ═════════════ 2. ЛИТЕЙНЫЕ ЗАГОТОВКИ ═════════════
def bevel(cs,h,z=0,c=1.0,cb=0,round_=False,n=3):
    """выдавить контур (CrossSection | точки | (w,h,r) | Ø) на h от z с фаской c по верхним рёбрам и cb по нижним (и у отверстий); round_ — скругление вместо фаски, n — шагов скругления → Manifold"""
    cs=_cs(cs); L=[np.asarray(p,float) for p in cs.simplify(1e-4).to_polygons()]
    if h<0: z=z+h; h=-h
    c=min(c,h*.499 if cb else h*.98); cb=min(cb,h*.499 if c else h*.98)
    def lev(c,top):       # [(отступ внутрь, z)] от стенки к торцу
        if c<=0: return []
        a=[(c*(1-math.cos(t)),c*(1-math.sin(t))) for t in np.linspace(0,pi/2,n+1)] if round_ else [(0,c),(c,0)]
        return [(d,(z+h-e) if top else (z+e)) for d,e in a]
    lv=(lev(cb,False)[::-1] or [(0,z)])+(lev(c,True) or [(0,z+h)]); M=[]
    for p in L:
        d=np.roll(p,-1,0)-p; d/=np.maximum(np.linalg.norm(d,axis=1,keepdims=True),1e-12); nn=np.stack([-d[:,1],d[:,0]],1); q=np.roll(nn,1,0); M.append((nn+q)/np.maximum(1+(nn*q).sum(1),.25)[:,None])      # смещение внутрь по биссектрисе
    P=np.vstack(L); M=np.vstack(M); N=len(P); st=np.r_[0,np.cumsum([len(p) for p in L])]; nx=np.concatenate([np.roll(np.arange(a,b),-1) for a,b in zip(st[:-1],st[1:])]); i=np.arange(N)
    for k in(1,.5,.25):
        try:
            V=np.vstack([np.c_[P+M*o*k,np.full(N,zz)] for o,zz in lv]); F=[]
            for j in range(len(lv)-1): a=i+j*N; b=nx+j*N; F+=[np.stack([a,b,b+N],1),np.stack([a,b+N,a+N],1)]
            for j,up in((0,False),(len(lv)-1,True)):
                Q=V[j*N:(j+1)*N,:2]; t=np.asarray(m3.triangulate([Q[a:b] for a,b in zip(st[:-1],st[1:])],1e-7,True))+j*N; F.append(t if up else t[:,::-1])
            s=_solid(V,np.vstack(F))
            if s is not None and s.volume()>0 and s.volume()>.5*cs.area()*h: return s
        except Exception: pass
    return ext(cs,h,z)
def _xy(p):
    """точка из (x,y), (x,y,z) или рамки 4×4"""
    p=np.asarray(p,float); return p[:2,3] if p.shape==(4,4) else p[:2]
def flange_outline(points,D_boss,body=None,hull=None,r=None,band=None):
    """контур фланца/крышки/прокладки по точкам болтов (точки или рамки): бобышки Ø D_boss + середина body (Ø | (w,h,r) | контур). hull=True — касательные прямые (ромб, овал),
    hull=False — вогнутые касательные дуги радиуса r (по умолчанию D_boss·0.8). band=w — только лента шириной w по ломаной через точки (крышка картера). → CrossSection"""
    Q=[_xy(p) for p in points]; B=[circ2(D_boss,tuple(q)) for q in Q]; C=None if body is None else (_cs(body) if not np.isscalar(body) else circ2(body)); hull=(C is None and band is None) if hull is None else hull
    if hull: return CrossSection.batch_hull(B+([C] if C is not None else []))
    s=CrossSection.batch_boolean(B+([C] if C is not None else []),OpType.Add)
    if band: s=s+strip2([tuple(q) for q in Q],band,closed=True)
    r=D_boss*.8 if r is None else r
    if r>0: n=max(24,seg(r)); s=s.offset(r,JoinType.Round,2,n).offset(-r,JoinType.Round,2,n).simplify(.04)
    return s
def flange(points,t,d,D_boss=None,bore=None,body=None,c=.8,outline=None,**kw):
    """плита фланца 0..t: контур flange_outline(points,D_boss,body,**kw) или готовый outline, отверстия Ø d под болты, окно bore (Ø | (w,h,r) | контур), фаска c сверху → Manifold"""
    o=outline if outline is not None else flange_outline(points,D_boss or 2.2*d,body,**kw)
    if bore is not None: o=o-_cs(bore)
    return bevel(o,t,c=c)-union([cyl(d,t*3,-t).translate((*map(float,_xy(p)),0)) for p in points]) if d else bevel(o,t,c=c)
def gasket(points,d,D_boss=None,bore=None,body=None,t=.8,mat='paronite',outline=None,**kw):
    """прокладка 0..t по тем же правилам, что flange: отверстия Ø d, окно bore, контур по болтам → Part (info h=t)"""
    o=outline if outline is not None else flange_outline(points,D_boss or 2.2*d,body,**kw)
    if bore is not None: o=o-_cs(bore)
    if d: o=o-CrossSection.batch_boolean([circ2(d,tuple(map(float,_xy(p)))) for p in points],OpType.Add)
    return Part(ext(o,t),mat,kind='gasket',h=t)
def outline_at(cs,n,off=0,z=0,a0=0):
    """n рамок равномерно вдоль наружного контура (CrossSection | (w,h,r) | Ø), отступ off наружу (минус — внутрь), +Z вверх; a0 — сдвиг начала, доля шага → список 4×4 (болты картеров, крышек)"""
    q=_cs(cs); q=q.offset(off,JoinType.Round,2,48) if off else q; p=max((np.asarray(a,float) for a in q.to_polygons()),key=lambda a:abs(np.sum(a[:,0]*np.roll(a[:,1],-1)-np.roll(a[:,0],-1)*a[:,1])))
    k=int(np.argmax(p[:,0]*1e3+p[:,1])); p=np.roll(p,-k,0); p=np.vstack([p,p[:1]]); S=np.r_[0,np.cumsum(np.linalg.norm(np.diff(p,axis=0),axis=1))]; u=((np.arange(n)+a0)/n%1)*S[-1]; return [Tr(float(np.interp(v,S,p[:,0])),float(np.interp(v,S,p[:,1])),z) for v in u]
def boss(d,D,h,P=None,deep=None,draft=2.5,r=1.0,sink=None,cb=None,name='bolt'):
    """бобышка под болт (поле): основание z=0, торец z=h вверх, Ø D у торца, литейный уклон draft°. d — отверстие (0 — глухая), deep — глубина от торца (None: h+0,6·D; 'thru' — насквозь);
    P — шаг: вместо гладкого отверстия резьба М d×P. sink — заглубление в тело (до 5 мм). Приварить: sunion(тело,boss(…).tf(T),k=3). Рамка торца — .at[name]"""
    k=min(D*.5,5) if sink is None else sink; ta=math.tan(math.radians(draft)); s=scone(D+2*(h+k)*ta,D,h+k,-k,min(r,h*.4)); H=None if deep=='thru' else (h+.6*D if deep is None else deep); T=Tr(0,0,h)
    if d: s=s.tapped([T],d,P,H or h+D) if P else s.drill([T],d,H,cb=cb)
    s.at[name]=[T]; return s
def rib(p0,p1,h,t,h1=None,up=(0,0,1),draft=1.5,r=None,sink=None):
    """ребро жёсткости (поле) от p0 к p1 по поверхности: высота h (у p1 — h1), толщина по верху t, к основанию шире на draft°; верх скруглён r (0,35·t); sink — заглубление"""
    p0,p1=np.asarray(p0,float),np.asarray(p1,float); u=unit(up); h1=h if h1 is None else h1; x=p1-p0; T=frame(p0,u,x); L=float(np.dot(x,T[:3,0])); dz=float(np.dot(x,u)); k=t if sink is None else sink; r=.35*t if r is None else r; return _web([(0,-k),(L,dz-k),(L,dz+h1),(0,h)],t,draft,r).tf(T)
def _web(pts,t,draft,r):
    """пластина контура pts в плоскости XZ, толщина t по Y (к низу шире на draft°), кромки скруглены r"""
    q=_Poly(poly2(pts)); r=float(min(r,t*.49)); ta=math.tan(math.radians(draft)); ca=math.cos(math.radians(draft)); zt=float(q.hi[1]); g=t/2+max(0,(zt-q.lo[1])*ta); return SDF(_PLeaf([q],lambda X,Y,Z:(X,Z),lambda G,X,Y,Z:_L2(G(0),(np.abs(Y)-(t/2+(zt-Z)*ta))*ca,r),(q.lo[0],-g,q.lo[1]),(q.hi[0],g,q.hi[1])))
def sgusset(a,b,t,R=0,draft=1.0,r=None,sink=None):
    """косынка (поле) в углу: катет a вдоль +X (по полке), b вдоль +Z (по стенке), толщина t по Y; R — вогнутая дуга вместо прямой гипотенузы"""
    k=t*.8 if sink is None else sink; q=[(-k,-k),(a,-k),(a,0)]
    if R:
        m=np.array([a,b])/2; l=math.hypot(a,b); R=max(R,l*.52); n=np.array([b,a])/l; c=m+n*math.sqrt(R*R-l*l/4); a0=math.atan2(-c[1],a-c[0]); a1=math.atan2(b-c[1],-c[0]); a1=a1-2*pi if a1>a0 else a1; q+=[(c[0]+R*math.cos(w),c[1]+R*math.sin(w)) for w in np.linspace(a0,a1,10)[1:-1]]
    return _web(q+[(0,b),(-k,b)],t,draft,.35*t if r is None else r)
def sflange(points,t,d,D_boss=None,bore=None,body=None,spot=True,r=1.5,outline=None,P=None,clear=None,name='bolt',**kw):
    """фланец литой детали (поле): привалочная плоскость z=0 (+Z наружу, фрезеруется), плита −t..0. Отверстия Ø d насквозь (P — резьба), bore — окно (Ø | (w,h,r) | контур) уходит в стержень,
    spot — цековка площадок под гайки с тыла на высоту clear (d+2). Контур — как flange_outline. Рамки болтов — .at[name], порт — .at['port']"""
    o=outline if outline is not None else flange_outline(points,D_boss or 2.2*d,body,**kw); s=sprism(o,t+2.5,-t,0,min(r,t*.3)); Q=[Tr(*map(float,_xy(p)),0) for p in points]; clear=d+2 if clear is None else clear
    s=s.cut(ext(o.offset(1.2,JoinType.Round,2,32),40)+ext(o.offset(9,JoinType.Round,2,32),12))      # снять припуск 2,5 мм и галтели вокруг, соседей выше 12 мм не трогать
    if d: s=s.tapped(Q,d,P,t+4) if P else s.drill(Q,d,t+.3)
    if d and spot and not P: s=s.cut([cyl((D_boss or 2.2*d)*.96,clear,-t-clear-.04).transform(T[:3,:4]) for T in Q])
    if bore is not None: s=s.core(sprism(bore,t+6,-t-3) if not isinstance(bore,SDF) else bore)
    s.at[name]=Q; s.at['port']=[np.eye(4)]; return s
def runner(path,D0,D1=None,t=5,r=None,up=None,ext=None,flat=(True,True)):
    """патрубок (поле): проход D0→D1 (Ø | (w,h) овал | (w,h,r)) вдоль ломаной path, стенка t, r — радиус гибов, up — куда смотрит w. Проход — стержень, выпущен за плоские торцы на ext (2·t+2).
    Рамки торцов (+Z наружу, +X вдоль w) — .at['in'], .at['out']"""
    P,u,_=_path(path,r); a=_sec(D0); b=_sec(D0 if D1 is None else D1); e=2*t+2 if ext is None else ext; T,N,_=path_frames(P,up); S=lambda q,i:np.interp(q,[0,1],[a[i],b[i]])
    Q=np.vstack(([P[0]-T[0]*e] if flat[0] else [])+[P]+([P[-1]+T[-1]*e] if flat[1] else [])); v=np.r_[[0]*bool(flat[0]),u,[1]*bool(flat[1])]
    return SDF(_Sweep(P,S(u,0)+2*t,S(u,1)+2*t,S(u,2)+t,up,fl=flat),_Sweep(Q,S(v,0),S(v,1),S(v,2),up,fl=flat),at={'in':[frame(P[0],-T[0],N[0])],'out':[frame(P[-1],T[-1],N[-1])]},w=t)
def collector(path,D,ports=(),t=6,k=None,r=None,rp=None,ends=('cap','cap')):
    """коллектор (поле): магистраль — проход D (Ø | (w,h) | (w,h,r)) вдоль path, стенка t. ports=[(T,проход[,фланец]),…]: T — рамка привалочной плоскости (+Z наружу), фланец — словарь аргументов sflange или готовое поле.
    Патрубок сам подводится от ближайшей точки магистрали по дуге rp; k — галтели (t); ends — 'cap' заглушен, 'open' открыт. Рамки: .at['port'], .at['bolt'], .at['end']"""
    k=t if k is None else k; fl=tuple(q!='cap' for q in ends); m=runner(path,D,t=t,r=r,flat=fl); E=[m.at[n][0] for n,f in zip(('in','out'),fl) if f]; m.at={}; Q=m.n; P,_,_=_path(path,r); L=np.vstack([P[:1]]+[np.linspace(P[i],P[i+1],12)[1:] for i in range(len(P)-1)]); big=max(_sec(D)[:2]); A=[m];F=[]
    for q in ports:
        T=_T4(q[0]); p,z=T[:3,3],T[:3,2]; d=(p-L)@z; M=p-d[:,None]*z; g=np.linalg.norm(M-L,axis=1); i=int(np.argmin(g+.05*np.abs(d)+1e6*(d<0))); w=[p,M[i]]
        if g[i]>.3*big: w+=[L[i]]
        c=runner(w,q[1],t=t,r=(rp or .62*min(g[i],max(1,d[i]))) if len(w)>2 else None,up=T[:3,0],flat=(True,False)); c.at={}; A.append(c)
        if len(q)>2 and q[2] is not None: f=q[2] if isinstance(q[2],SDF) else sflange(**q[2]); f=f.tf(T); f.at.pop('port',None); F.append(f)
    s=sunion(sunion(*A,k=k),*F,k=k*.7) if F else sunion(*A,k=k); s.at['port']=[_T4(q[0]) for q in ports]; s.at['end']=E; return s
def housing(secs,t=6,open='-z',flange=None,n=0,d=9,bolts=None,D_boss=None,r=None,smooth=True,k=None):
    """картер/кожух (поле) по сечениям secs=[(z,контур),…] (как sloft), стенка t, открыт по сторонам open ('-z', '+z', '-z+z' или ''). flange=(вылет,толщина) — фланец по открытому краю наружу,
    n — болтов Ø d равномерно (или bolts=[точки]), вокруг них бобышки D_boss. r — скругление закрытых торцов (2,5·t). Рамки болтов — .at['-z'], .at['+z'] (+Z наружу от разъёма)"""
    secs=sorted(secs,key=lambda q:q[0]); r=2.5*t if r is None else r; k=.8*t if k is None else k; s=sloft(secs,0 if '+z' in open else r,0 if '-z' in open else r,smooth); s=s.hollow(t,open) if open else s.hollow(t); w,ft=flange or (0,1.6*t); D_boss=D_boss or 2.3*d; H=secs[-1][0]-secs[0][0]; A=[]
    for sd,(z,c) in (('-z',secs[0]),('+z',secs[-1])):
        if sd not in open or not(flange or n or bolts): continue
        c=_cs(c); o=c.offset(w,JoinType.Round,2,48) if w else c; Q=[tuple(_xy(p)) for p in bolts] if bolts else [tuple(T[:2,3]) for T in outline_at(c,n,max(w*.55,w-D_boss*.42,d*.5+.6*k+1) if w else D_boss*.4)] if n else []
        if Q: o=flange_outline(Q,D_boss,o,hull=False)
        T=[Tr(a,b,z)@(Rx(180) if sd=='-z' else I()) for a,b in Q]; f=sprism(o,ft,z if sd=='-z' else z-ft,1.2 if sd=='+z' else 1.2,0) if sd=='-z' else sprism(o,ft,z-ft,0,1.2); A.append((f,T,sd,z))
    for f,T,sd,z in A: s=sunion(s,f,k=k)
    for f,T,sd,z in A:
        s=s.face(Tr(0,0,z)@(Rx(180) if sd=='-z' else I()))
        if T: s=s.drill(T,d,ft+k+1,name=sd)
    return s
def volute(D,d_out,d_in=None,t=5,b=None,h_in=None,L_out=None,a0=0,D_back=None,h_back=None,bolts=None,dz=.3,ccw=True,k=None):
    """улитка насоса/турбокомпрессора (поле), ось Z: D — Ø колеса с диффузором, проход спирали растёт до Ø d_out и уходит по касательной патрубком длиной L_out; a0 — угол конца витка, ccw — раскрутка против часовой (вид с +Z).
    d_in — осевой вход Ø до z=h_in; b — щель под колесо; D_back — окно с тыла в плоскости z=−h_back, bolts=(n,D_окр,d[,P]) — его крепёж; dz — смещение спирали к входу. Рамки (+Z наружу): .at['in'], .at['out'], .at['back'], .at['bolt']"""
    b=.16*D if b is None else b; k=t if k is None else k; L_out=max(.4*D+.35*d_out,.5*D+.3*d_out+t+8) if L_out is None else L_out; h_back=b/2+t if h_back is None else h_back; a=np.radians(np.linspace(28,360,56)); d=d_out*np.sqrt(np.linspace(28,360,56)/360); R=D/2+d*.36; P=np.stack([R*np.cos(a),R*np.sin(a),dz*d],1); u=unit([P[-1][0]-P[-2][0],P[-1][1]-P[-2][1],0]); P=np.vstack([P,P[-1]+u*L_out*.5,P[-1]+u*L_out]); d=np.r_[d,d_out,d_out]
    Q=np.vstack([P,P[-1]+u*(2*t+3)]); q=np.r_[d,d_out]; s=SDF(_Sweep(P,d+2*t,d+2*t,d/2+t,fl=(False,True)),_Sweep(Q,q,q,q/2,fl=(False,True)),w=t); at={'out':[frame(P[-1],u,(0,0,1))]}
    top=b/2+t; A=[srev([(0,-h_back),(D/2+.12*d_out,-h_back),(D/2+.12*d_out,top),(0,top)],min(2,t*.4))]; C=[scyl(D+.1*d_out,b,-b/2)]
    if d_in: h_in=top+.7*d_in if h_in is None else h_in; o=d_in/2+t; A.append(srev([(0,0),(min(D/2,o*1.5),0),(min(D/2,o*1.45),top*1.02),(o,top+(h_in-top)*.45),(o,h_in),(0,h_in)],1)); C.append(srev([(0,-b/4),(d_in/2,-b/4),(d_in/2,h_in+9),(0,h_in+9)])); at['in']=[Tr(0,0,h_in)]
    if D_back:
        e=(bolts[1]/2+bolts[2]*1.15 if bolts else D_back/2+t); g=min(1.8*t,h_back+b/2); A.append(srev([(0,-h_back),(e,-h_back),(e,-h_back+g),(0,-h_back+g)],1.2)); C.append(scyl(D_back,h_back+6,-h_back-6)); at['back']=[Tr(0,0,-h_back)@Rx(180)]
    s=sunion(s,*A,k=k).core(*C)
    if D_back: s=s.face(at['back'][0],2*e+20,h=max(20,d_out))
    if d_in: s=s.face(at['in'][0],d_in+4*t)
    if bolts: T=[at['back'][0]@M for M in ring_at(bolts[0],bolts[1])]; s=s.tapped(T,bolts[2],bolts[3],2*bolts[2]) if len(bolts)>3 else s.drill(T,bolts[2],1.8*t); at['bolt']=T
    s.at=at
    if not ccw: s=s.mirror('y'); s.at={k_:[T@Mir('y') for T in v] for k_,v in s.at.items()}
    return s.tf(Rz(a0)) if a0 else s
# ═════════════ 3. МЯГКИЕ ФОРМЫ ═════════════
def _ss(t): t=np.clip(t,0,1); return t*t*(3-2*t)
def _along(path,step,closed=False):
    """точки и касательные вдоль ломаной с равным шагом ≈step"""
    P=np.asarray(path,float); P=np.c_[P,np.zeros(len(P))] if P.shape[1]==2 else P; P=np.vstack([P,P[:1]]) if closed else P; d=np.diff(P,axis=0); l=np.linalg.norm(d,axis=1); k=l>1e-9; P=np.vstack([P[:-1][k],P[-1:]]); d,l=d[k],l[k]; S=np.r_[0,np.cumsum(l)]; n=max(1,int(round(S[-1]/step))); u=(np.arange(n)+.5)*S[-1]/n; i=np.minimum(np.searchsorted(S,u,'right')-1,len(l)-1)
    return P[i]+d[i]*((u-S[i])/l[i])[:,None],d[i]/l[i][:,None]
def cushion(w,l,h,r=None,re=None,crown=None,rolls=0,dir='y',panel=None,groove=None,quilt=None,wrap=None,bolster=None,bend=(0,0),puff=None,piping=0,seam=False,mat='vinyl',pipe_mat=None,only=None,t=2.5,res=None):
    """подушка или спинка сиденья: X — ширина w, Y — глубина l (+Y — передний край; у спинки — верх), низ z=0, высота h (+ выпуклость crown). r — углы в плане, re — скругление верхней кромки, puff — выпуклость боков.
    rolls — число валиков или список координат швов, dir — вдоль какой оси тянутся валики, wrap — заходят на торцы (по умолчанию да, если нет канта); panel=(ширина,длина[,cx,cy]) — прострочена только средняя вставка; quilt — простёжка ромбом, шаг; groove — глубина швов;
    bolster=(ширина,высота) — боковая поддержка; bend=(ax,ay) — подъём краёв по X и по Y, мм; piping — Ø канта по верхней кромке; seam — строчка вокруг вставки; only: 'cover' — обивка толщиной t, 'foam' — набивка под неё → Part"""
    r=min(60,.16*min(w,l)) if r is None else r; re=min(.4*h,40) if re is None else re; re=min(re,h*.9,r) if r>0 else min(re,h*.9); crown=.08*h if crown is None else crown; puff=.03*h if puff is None else puff; ax,ay=bend; bw,bh=bolster or (1,0); rc=_Rect(w-2*puff,l-2*puff,max(0,r-puff)); rb=min(6,h*.15); H=float(h)
    pw,pl,cx,cy=(tuple(panel)+(0,0))[:4] if panel else (w,l,0,0); a,b=(pw,pl) if dir=='y' else (pl,pw); c0=(cx,cy) if dir=='y' else (cy,cx)
    if np.ndim(rolls): S=np.sort(np.asarray(rolls,float))
    elif rolls: S=c0[0]+np.linspace(-a/2,a/2,int(rolls)+1); S=S if panel else S[1:-1]
    else: S=np.array([c0[0]-a/2,c0[0]+a/2]) if panel else np.zeros(0)
    pit=float(np.diff(S).min()) if len(S)>1 else float(quilt or .4*min(a,b)); pit=min(pit,float(quilt or 1e9)); G=min(.22*pit,.14*h,9) if groove is None else groove; G=0 if not(len(S) or quilt) else G; E=2.6
    wrap=not piping if wrap is None else wrap; o_=.29*re
    f1=lambda q,o:np.maximum(0,1-q/o)**E         # спад от шва: 1 на шве, 0 на расстоянии o
    def gr(X,Y):
        """глубина швов 0..1"""
        u,v=(X,Y) if dir=='y' else (Y,X); g=0
        if len(S): i=np.clip(np.searchsorted(S,u),1,len(S)-1) if len(S)>1 else np.zeros(np.shape(u),int); lo,hi=(S[i-1],S[i]) if len(S)>1 else (S[0],S[0]); o=np.where((u<S[0])|(u>S[-1]),pit/2,np.maximum((hi-lo)/2,1)); g=f1(np.minimum(np.abs(u-lo),np.abs(u-hi)),o)
        if quilt: q=quilt/math.sqrt(2); p1,p2=(u+v)/math.sqrt(2)/q,(u-v)/math.sqrt(2)/q; g=np.maximum(g,1-(1-f1(np.abs(p1-np.round(p1)),.5))*(1-f1(np.abs(p2-np.round(p2)),.5)))
        if panel: e=np.abs(v-c0[1])-b/2; eu=np.abs(u-c0[0])-a/2; ins=(e<0)&(eu<0); k=f1(np.abs(e),pit/2); q=f1(np.sqrt(np.maximum(e,0)**2+np.maximum(eu,0)**2),min(pit/2,22)); g=np.where(ins,1-(1-g)*(1-k),q)
        if piping: q=rc(X,Y)+o_; k=f1(np.abs(q),min(pit/2,.9*re))*(.6 if panel else 1); g=np.where(q<0,1-(1-g)*(1-k),k)
        return g
    s2=(4*crown/min(w,l))**2+(1.5*bh/(.7*bw))**2+(4*ax/w)**2+(4*ay/l)**2+(2*E*G/pit)**2+(2*puff/h)**2; sc=1/math.sqrt(1+s2)
    def f(X,Y,Z):
        z=Z-ax*(2*X/w)**2-ay*(2*Y/l)**2; dz=crown*np.maximum(0,1-(2*X/w)**2)*np.maximum(0,1-(2*Y/l)**2)
        if bh: dz=dz+bh*_ss((np.abs(X)-(w/2-bw))/(.7*bw))*(1-.6*_ss((np.abs(Y)-(l/2-1.6*re))/(1.6*re)))
        z=z-dz*np.clip(z/H,0,1); q=rc(X,Y); q=q-puff*np.sin(pi*np.clip(z/H,0,1)) if puff else q; d=np.where(z>H*.5,_L2(q,z-H,re),_L2(q,-z,rb))
        if G: d=d+G*gr(X,Y)*(_ss((z-.12*H)/(.25*H)) if wrap else _ss((z-(H-1.25*re))/(.5*re)))
        return d*sc
    top=H+crown+bh+ax+ay; hz=min(4.0,max(1.6,min(max(w,l)/130,pit/9 if G else 99))) if res is None else res; body=sfunc(f,(-w/2,-l/2,-.5),(w/2,l/2,top)); B=cast(body,res=hz,simplify=.08*hz)
    F=lambda P:f(P[:,0],P[:,1],P[:,2])
    def drop(P):      # опустить точки (x,y) на верхнюю поверхность
        lo=np.full(len(P),H*.3); hi=np.full(len(P),top+5.0)
        for _ in range(26): m=(lo+hi)/2; k=F(np.c_[P,m])<0; lo=np.where(k,m,lo); hi=np.where(k,hi,m)
        return np.c_[P,lo]
    if True:      # обивка (чехол, открытый снизу) и набивка под ней
        inn=cast(SDF(body.hollow(t/sc if sc>.8 else t*1.15,'-z').st),res=hz if only else 1.5*hz,simplify=(.08 if only else .4)*hz,bounds=((-w,-l,-12),(w,l,top+9)))
        big=lambda b: max(b.decompose(),key=lambda q:q.volume())
        if only: return Part(big(inn^B),'foam') if only=='foam' else Part(big(B-inn),mat)
    L=[(big(B-inn),mat)]; KP=[('Поролон',big(inn^B),'foam',(0,0,-1.1*H-20))]
    if piping:
        P,_=_along(np.asarray(rect2(w-2*o_,l-2*o_,max(1,r-o_)).to_polygons()[0]),max(6,.02*(w+l)),True); P=np.c_[P[:,:2],np.full(len(P),H-o_)+ax*(2*P[:,0]/w)**2+ay*(2*P[:,1]/l)**2]
        for _ in range(12): g=np.stack([(F(P+np.eye(3)[i]*.05)-F(P-np.eye(3)[i]*.05))/.1 for i in range(3)],1); P=P-g*(F(P)/np.maximum((g*g).sum(1),.05))[:,None]
        KP+=[('Кант',pipe(P+g/np.linalg.norm(g,axis=1,keepdims=True)*piping*.22,piping,r=0,n=8,closed=True),pipe_mat or mat,(0,0,.35*h+30))]
    if seam: p2=np.asarray(rect2(pw+9,pl+9,6,(cx,cy)).to_polygons()[0]) if panel else np.asarray(rect2(w-2*re-6,l-2*re-6,max(4,r-re)).to_polygons()[0]); P,_=_along(p2,4,True); L+=[(b,str(m)) for b,m in stitches(drop(P[:,:2]),closed=True).bodies]
    return asm(('Обивка',Part(L,mat)),*KP)
def foam(x,y,z,r=12,re=6,holes=0,mat='foam'):
    """поролоновый блок x×y×z, низ z=0: r — углы в плане, re — скругление верхних рёбер; holes — шаг глухих отверстий снизу (литой пенополиуретан) → Part"""
    s=bevel(rect2(x,y,r),z,c=re,round_=True,n=4)
    if holes: nx,ny=int((x-holes)//holes),int((y-holes)//holes); s=s-many(cyl(holes*.45,z*.6,-1,d2=holes*.36,n=12),grid_at(max(1,nx),max(1,ny),holes,holes))
    return Part(s,mat)
def cord(path,d=6,r=None,closed=False,mat='vinyl',flap=0,up=(0,0,1)):
    """кант/уплотнительный шнур Ø d вдоль path (r — скругление углов); flap — ширина пришивной полоски вдоль −up → Part"""
    P=round_path(path,r,closed) if r else np.asarray(path,float); s=pipe(P,d,r=0,n=max(8,min(16,seg(d/2))),closed=closed)
    if flap: s=s+sweep(P,[(0,-.5),(0,.5),(-flap-d/2,.5),(-flap-d/2,-.5)],up,closed)
    return Part(s,mat)
def stitches(path,pitch=6.5,L=None,d=1.1,closed=False,mat='plastic_white'):
    """строчка: стежки вдоль ломаной path (n×3, на поверхности) с шагом pitch, длиной L, толщиной нити d; 16 треугольников на стежок → Part (одно тело)"""
    C,T=_along(path,pitch,closed); L=.72*pitch if L is None else L; n=len(C); u=np.where(np.abs(T[:,2:])<.9,[[0,0,1.]],[[1.,0,0]]); N=np.cross(T,u); N/=np.linalg.norm(N,axis=1,keepdims=True); B=np.cross(T,N); V=[C-T*L/2]
    for s in(-.27,.27): V+=[C+T*L*s+(N*math.cos(a)+B*math.sin(a))*d/2 for a in np.arange(4)*pi/2]
    V=np.stack(V+[C+T*L/2],1).reshape(-1,3); q=[]
    for i in range(4): j=(i+1)%4; q+=[(0,1+j,1+i),(1+i,1+j,5+j),(1+i,5+j,5+i),(5+i,5+j,9)]
    F=(np.asarray(q)[None]+np.arange(n)[:,None,None]*10).reshape(-1,3); return named(Part(mesh_solid(V,F,'стежки'),mat),'Строчка')
def _bands(z0,z1,n,R,dr,flat=.45):
    """профиль с n кольцевыми рёбрами: [(радиус,z),…] от z0 до z1, впадины глубиной dr"""
    p=(z1-z0)/n; q=[]
    for i in range(n): a=z0+p*i; q+=[(R-dr,a+p*.07),(R,a+p*(.5-flat/2)),(R,a+p*(.5+flat/2)),(R-dr,a+p*.93)]
    return q
def knob(kind='ball',d=40,h=None,hole=(10,16),collar=True,lobes=5,mat='plastic_black',insert=None):
    """рукоятка-наконечник на стержень, ось Z, посадочный торец z=0, верх +Z: kind 'ball' шар Ø d | 'pear' груша рычага КПП | 'mushroom' гриб | 'cyl' цилиндр с накаткой-рёбрами | 'star' барашек-звезда с lobes лучами | 'tee' поперечная.
    h — высота (None — по типу), hole=(Ø,глубина) снизу, insert — Ø латунной втулки в отверстии → Part"""
    R=d/2; hd,hh=hole or (0,0); A=lambda c,a0,a1,r,k=14:[(c[0]+r*math.cos(a),c[1]+r*math.sin(a)) for a in np.radians(np.linspace(a0,a1,k))]
    if kind=='ball': n=max(hd*.9,.26*d); z=math.sqrt(max(0,R*R-n*n)); c0=.12*d if collar else 0; H=c0+z+R; a=math.degrees(math.asin(min(1,z/R))); p=[(0,0),(n-.8,0),(n,.8),(n,c0)]*bool(collar) or [(0,0),(n,0)]; s=rev(p+A((0,c0+z),-a,90,R)[1:])
    elif kind in('pear','mushroom'):
        H=h or (1.45*d if kind=='pear' else .8*d); q=([(.27,0),(.29,.04),(.27,.2),(.29,.35),(.42,.55),(.5,.74),(.46,.88),(.3,.975),(0,1)] if kind=='pear' else [(.3,0),(.31,.05),(.25,.25),(.26,.42),(.42,.52),(.5,.62),(.48,.74),(.34,.92),(.16,.99),(0,1)]); P=spline([(x*d,0,z*H) for x,z in q],3); s=rev([(0,0)]+[(max(0,x),z) for x,_,z in P[:-1]]+[(0,H)])
    elif kind=='cyl': H=h or 1.1*d; k=max(12,int(pi*d/4.5)); s=rev([(0,0),(R-1,0),(R,1),(R,H-R*.25)]+A((R*.75,H-R*.25),0,90,R*.25,6)+[(0,H)])-many(cyl(d*.055,H*.62,H*.16,n=8),[Rz(360*i/k)@Tr(R+d*.008) for i in range(k)])
    elif kind=='star':
        H=h or .5*d; a=np.linspace(0,2*pi,24*lobes,endpoint=False); rr=R*(.86+.14*np.cos(lobes*a)); cs=poly2(np.stack([rr*np.cos(a),rr*np.sin(a)],1)); s=bevel(cs,H*.62,H*.38,c=H*.17,cb=H*.1,round_=True,n=4)+rev([(0,0),(R*.42,0),(R*.46,H*.05),(R*.5,H*.4),(0,H*.4)])
    elif kind=='tee': H=h or .75*d; s=cast(sunion(stube([(-R*.72,0,H*.68),(0,0,H*.72),(R*.72,0,H*.68)],[H*.5,H*.62,H*.5],flat=False),scyl(H*.5,H*.7,0,1,d2=H*.42),k=H*.2),res=max(.5,d/70))
    else: raise ValueError(f'knob: нет вида «{kind}» (ball, pear, mushroom, cyl, star, tee)')
    L=[]
    if hd: s=s-cyl(insert or hd,hh+.5,-.5)
    if insert: L=[(tube(insert,hd,hh-.3,.3 if hh>1 else 0,c=.4),'brass')]
    return asm(('Рукоятка',s,mat),('Втулка',L,None,(0,0,-hh-8)),h=H) if L else Part([(s,mat)],mat,h=H)
def grip(L=110,D=30,d=16,kind='ribs',closed=True,mat='rubber'):
    """резиновая/пластиковая ручка на стержень Ø d: ось Z, открытый конец z=0, торец z=L; kind 'ribs' кольцевые рёбра | 'finger' выемки под пальцы | 'smooth' бочкообразная | 'bike' с буртиком и продольными рёбрами → Part"""
    R=D/2; e=min(R*.35,5); T=[(R-e+e*math.cos(a),L-e+e*math.sin(a)) for a in np.linspace(0,pi/2,6)]
    if kind=='ribs': n=max(4,int(L/11)); q=[(R*1.12,0),(R*1.12,3),(R*.94,4.5)]+_bands(6,L-e-3,n,R,min(1.8,R*.14))
    elif kind=='finger': z=np.linspace(4,L-e-2,29); q=[(R*1.08,0),(R*1.12,2)]+[(R*(.93+.09*math.cos(2*pi*4*(a-4)/(L-e-6))),a) for a in z]
    elif kind=='bike': q=[(R*1.45,0),(R*1.5,1.5),(R*1.45,4),(R*1.06,6)]
    else: z=np.linspace(1.5,L-e,15); q=[(R*.8,0)]+[(R*(.86+.14*math.sin(pi*min(1,max(0,(a/L)))**.8)),a) for a in z]; T=[(q[-1][0]-e+e*math.cos(a),L-e+e*math.sin(a)) for a in np.linspace(0,pi/2,6)]
    s=rev([(0,0)]+q+T+[(0,L)],24)
    if kind=='bike': k=int(pi*D/5); s=s-many(cyl(1.8,L*.72,10,n=6),[Rz(360*i/k)@Tr(R+.25) for i in range(k)])
    s=s-cyl(d,(L-max(3,(D-d)/2)) if closed else L+2,-1); return Part(s,mat)
def steering_wheel(D=480,d=27,spokes=3,dish=70,hub=110,h_hub=62,bore=22,well=(66,20),tilt=6,waves=0,pad=None,w_spoke=(74,46),t_spoke=17,mat='plastic_black',insert='steel',emblem_=None,res=None):
    """рулевое колесо, ось Z — к водителю, z=0 — нижний торец ступицы на валу: D — Ø обода по оси сечения, d — Ø сечения, dish — высота плоскости обода над z=0; ступица Ø hub × h_hub с колодцем well=(Ø,глубина) под кнопку сигнала, bore — Ø вала (стальная втулка со шлицами).
    spokes: 2 | 3 (две широкие боковые и нижняя, −Y — низ) | 4 | список углов; tilt — провисание боковых спиц, °; waves — волны под пальцы с тыла обода; w_spoke — ширина спицы у ступицы и у обода; pad=(верх,низ,высота) — широкая трапециевидная середина с колодцем вместо круглой (руль ПАЗ: spokes=2, pad=(150,104,132)) → Part (info rim_z, well)"""
    A={2:(-tilt,180+tilt),3:(-tilt,180+tilt,270),4:(-tilt-12,192+tilt,232,308)}[spokes] if np.isscalar(spokes) else list(spokes); R=D/2; rh=hub/2; w0,w1=w_spoke; zt=h_hub
    if waves:
        def frm(X,Y,Z): q=np.sqrt(X*X+Y*Y); a=np.arctan2(Y,X); return (np.sqrt((q-R)**2+(Z-dish)**2)-d/2+.045*d*(1-np.cos(a*waves))*np.clip((dish-Z)/d*2+.4,0,1))*.9
        rim=sfunc(frm,(-R-d,-R-d,dish-d),(R+d,R+d,dish+d))
    else: rim=storus(D,d,dish)
    L=[rim]
    for a in A:
        k=1.25 if len(A)==3 and a==270 else 1; z0=zt-t_spoke*.75; P=np.array([(rh*.35,0,z0),(rh*.95,0,z0),(rh+(R-rh)*.42,0,z0+(dish-z0)*.3),(R-d*.85,0,dish-d*.1),(R-d*.12,0,dish-d*.02)]); L.append(ssweep(P,[(0,(w0*k,t_spoke*1.25,t_spoke*.5)),(.45,(w0*k*.86,t_spoke,t_spoke*.45)),(.85,(w1*k,t_spoke*.8,t_spoke*.4)),(1,(w1*k*1.35,t_spoke*.75,t_spoke*.37))],up=(0,1,0)).tf(Rz(a)))
    c=srev([(0,0),(rh*.62,0),(rh*.72,h_hub*.25),(rh*.96,h_hub*.55),(rh,h_hub*.72),(rh*.97,zt),(0,zt)],3); s=sunion(*L,c,k=7)
    if pad: a,b,q=pad; y=q*.36; tr=lambda o:poly2([(a/2-o,y-o),(b/2-o,y-q+o),(-b/2+o,y-q+o),(-a/2+o,y-o)],24-o); s=sunion(s,sprism(tr(0),h_hub*.5+6,h_hub*.5,5,8,draft=-4),k=8).core(sprism(tr(7),60,h_hub+6-well[1],0,3)); zt=h_hub+6
    elif well: s=s.core(srev([(0,zt-well[1]),(well[0]/2,zt-well[1]),(well[0]/2+1,zt+40),(0,zt+40)],0))
    q=bore+13 if insert else bore; m=cast(s,res=res or min(3.6,D/130),simplify=.22)-cyl(q,h_hub*2,-h_hub*.5); B=[('Обод со спицами',m,mat)]
    if insert: hi=zt-(well[1] if well else 6); n=36; B.append(('Ступица',rev([(bore/2,-6),(q/2-1,-6),(q/2,-5),(q/2,hi-.2),(q/2+5,hi-.2),(q/2+5,hi+4),(bore/2+1.5,hi+4),(bore/2,hi+2.5)])-many(cyl(1.4,hi+20,-10,n=6),[Rz(360*i/n)@Tr(bore/2+.15) for i in range(n)]),insert,(0,0,-hi-20)))
    if emblem_ and well: B.append(('Крышка с эмблемой',emblem(well[0]-3,t=5).tf(Tr(0,0,zt-5)),None,(0,0,40)))
    p=dict(rim_z=dish,well=(well[0],zt-well[1]) if well else None); return asm(*B,**p) if len(B)>1 else Part(m,mat,**p)
# ═════════════ 4. НАДПИСИ ═════════════
_FONTS={'bold':'arialbd','arial':'arial','narrow':'arialnb','black':'ariblk','italic':'ariali','bolditalic':'arialbi','impact':'impact','din':'bahnschrift','mono':'courbd','serif':'timesbd','tahoma':'tahomabd','verdana':'verdanab'}
@lru_cache(None)
def _font(name):
    from fontTools.ttLib import TTFont
    n=_FONTS.get(name,name); D=os.path.join(os.environ.get('WINDIR','C:/Windows'),'Fonts')
    for p in (n,os.path.join(D,n+'.ttf'),os.path.join(D,'arialbd.ttf'),os.path.join(D,'arial.ttf')):
        if os.path.isfile(p): break
    f=TTFont(p,lazy=True); G=f.getGlyphSet(); cap=getattr(f['OS/2'],'sCapHeight',0) or .716*f['head'].unitsPerEm; ker={}
    try: ker=dict(f['kern'].kernTables[0].kernTable)
    except Exception: pass
    return f.getBestCmap(),G,float(cap),ker
@lru_cache(4096)
def _glyph(font,ch,q):
    """контуры буквы в долях высоты прописной + ширина; q — шагов на кривую Безье"""
    from fontTools.pens.basePen import decomposeQuadraticSegment
    from fontTools.pens.recordingPen import DecomposingRecordingPen
    cm,G,cap,_=_font(font); n=cm.get(ord(ch)) or cm.get(ord('□')) or '.notdef'; pen=DecomposingRecordingPen(G); G[n].draw(pen); C=[];c=[]; t=np.linspace(0,1,q+1)[1:]
    for op,a in pen.value:
        if op=='moveTo': c=[a[0]]
        elif op=='lineTo': c.append(a[0])
        elif op=='curveTo':
            p=[np.array(v,float) for v in (c[-1],*a)]; c+=[tuple((1-s)**3*p[0]+3*(1-s)**2*s*p[1]+3*(1-s)*s*s*p[2]+s**3*p[3]) for s in t]
        elif op=='qCurveTo':
            if a[-1] is None: a=list(a[:-1]); c=[((a[-1][0]+a[0][0])/2,(a[-1][1]+a[0][1])/2)]; a=a+[c[0]]
            for b,z in (decomposeQuadraticSegment(a) if len(a)>2 else [tuple(a)] if len(a)==2 else []): p0=c[-1]; c+=[((1-s)**2*p0[0]+2*(1-s)*s*b[0]+s*s*z[0],(1-s)**2*p0[1]+2*(1-s)*s*b[1]+s*s*z[1]) for s in t]
            if len(a)==1: c.append(a[0])
        elif op in('closePath','endPath') and len(c)>2:
            if abs(c[0][0]-c[-1][0])+abs(c[0][1]-c[-1][1])<1e-6: c=c[:-1]
            C.append(np.array(c,float)/cap)
    return C,G[n].width/cap,n
@lru_cache(512)
def text2(s,h=10,font='bold',align='cc',spacing=0,line=1.45,arc=0,width=None,q=None):
    """контур надписи (CrossSection) в плоскости XY: h — высота прописных, мм; font — bold arial narrow black italic impact din mono serif… или имя/путь TTF; align — 'l|c|r'+'b|c|t'; spacing — добавка между буквами, доли h; line — межстрочный шаг (строки через \\n);
    arc=Ø — по окружности (центр окружности в начале координат, + по верху, − по низу); width — сжать/растянуть до ширины; q — шагов на кривую"""
    q=q or (1 if h<3.5 else 2 if h<12 else 3 if h<40 else 4 if h<100 else 6); s=str(s); K=_font(font)[3]; cap=_font(font)[2]; L=s.split('\n'); out=[]; R=arc/2
    for j,row in enumerate(L):
        x=0; P=[]; pr=None
        for ch in row:
            C,w,n=_glyph(font,ch,q); x+=K.get((pr,n),0)/cap if pr else 0; P+=[(c+[x,0],x,w) for c in C]; x+=w+spacing; pr=n
        W=max(1e-6,x-spacing); k=width/(W*h) if width else 1; dx={'l':0,'c':-W/2,'r':-W}[align[0]]; dy=-j*line+({'b':0,'c':-.5+(len(L)-1)*line/2,'t':-1+0}[align[1]] if len(align)>1 else 0)
        for c,x0,w in P:
            c=(c+[dx,dy])*[h*k,h]
            if arc: xc=(x0+w/2+dx)*h*k; a=xc/abs(R); r=c[:,1]; u=c[:,0]-xc; ca,sa=math.cos(a),math.sin(a); c=np.stack([u*ca+(abs(R)+r)*sa,-u*sa+(abs(R)+r)*ca],1) if R>0 else np.stack([u*ca+(abs(R)-r)*sa,u*sa-(abs(R)-r)*ca],1)
            out.append(c)
    if not out: raise ValueError('пустая надпись')
    return CrossSection(out,FillRule.NonZero).simplify(.004*h)
def text3d(s,h=10,depth=1.0,font='bold',c=0,align='cc',**kw):
    """объёмная надпись: лежит в XY, читается вдоль +X, лицом к +Z, от z=0 до depth; h — высота прописных, c — фаска по лицевым рёбрам, прочее — как text2 → Manifold"""
    cs=text2(s,h,font,align,**kw); return bevel(cs,depth,c=c) if c else ext(cs,depth)
def _wrap(m,D,step=None):
    """обернуть плоское тело вокруг цилиндра Ø D с осью ∥Y: z=0 ложится на поверхность, ось — в точке (0,·,−D/2)"""
    R=D/2; m=m.refine_to_length(float(step or max(.6,R*.12)))
    def w(P): P=np.asarray(P); a=P[:,0]/R; r=R+P[:,2]; return np.stack([r*np.sin(a),P[:,1],r*np.cos(a)-R],1)
    return m.warp_batch(w)
def emboss(body,s,T=None,h=10,depth=.8,inside=False,fit=None,wrap=None,mat=None,font='bold',c=None,reach=None,**kw):
    """надпись s на теле: T — рамка на поверхности (начало — центр надписи, +X — по строке, +Z — наружу), h — высота букв, depth — высота рельефа (или глубина при inside=True — врезка). Рельеф повторяет форму поверхности.
    s — строка или готовый CrossSection; fit=(ширина,высота) — вписать в рамку; wrap=Ø — обернуть вокруг цилиндра (ось ∥ оси Y рамки); mat — буквы отдельным материалом (краска) → Part; reach — на сколько искать поверхность вглубь. Возвращает тот же тип, что body"""
    T=np.eye(4) if T is None else _T4(T); P=body if isinstance(body,Part) else None; B=P.bodies[0][0] if P else body; cs=s if isinstance(s,CrossSection) else text2(s,h,font,**kw)
    if fit: b=cs.bounds(); k=min(fit[0]/(b[2]-b[0]),fit[1]/(b[3]-b[1])); cs=cs.translate((-(b[0]+b[2])/2,-(b[1]+b[3])/2)).scale((k,k))
    b=cs.bounds(); size=max(b[2]-b[0],b[3]-b[1]); reach=(max(3*depth,.12*size) if not wrap else 2*depth) if reach is None else reach; M=T[:3,:4]; n=T[:3,2]; g=ext(cs,reach+depth+(reach if not wrap else .2),-reach)
    if wrap: g=_wrap(g if not inside else ext(cs,2*depth+.2,-depth-.1),wrap)
    g=g.transform(M); lo,hi=np.array(g.bounding_box()[:3])-depth-1,np.array(g.bounding_box()[3:])+depth+1; loc=B^box(*(hi-lo),tuple((lo+hi)/2),'ccc'); sh=loc.translate(tuple(map(float,n*(-depth if inside else depth)))) if not wrap else None
    if wrap: L=g if inside else ((ext(cs,depth*1.5,-depth*.5) if c is None else bevel(cs,depth*1.5,-depth*.5,c=c)),)
    if wrap and not inside: L=_wrap(L[0],wrap).transform(M)
    elif not wrap:
        if inside: cut_=g-sh; L=(g^loc)-sh if mat else cut_
        elif c: L=bevel(cs,depth+.6*depth,-.6*depth,c=c).transform(M)
        else: L=(g^sh)-(loc if mat else loc.translate(tuple(map(float,-n*min(.3,depth*.5)))))
    if L.is_empty(): raise ValueError('emboss: надпись не попала на тело — проверьте рамку T (начало на поверхности, +Z наружу)')
    r=B-(L if wrap else cut_) if inside else (B if mat else B+L)
    if P or mat:
        m0=P.bodies[0][1] if P else 'steel'; ml=core.SM(mat,m0.sub,m0.ex,m0.gid) if mat and isinstance(m0,core.SM) else mat      # буквы — принадлежность той же части, на которой они нанесены
        o=Part([(r,m0)]+(P.bodies[1:] if P else [])+([((L if inside else L-B if wrap or c else L),ml)] if mat else []),**(P.info if P else {})); return o if isinstance(m0,core.SM) or not mat else named(o,'Деталь с надписью') if len(o.bodies)==2 else o
    return r
def emblem(D=60,kind='ring',t=4,mat='chrome',bg='plastic_black',text='ПАЗ',c=None):
    """эмблема завода, лежит на z=0, лицом к +Z: kind 'ring' — кольцо Ø D с ромбом и тремя лучами (крышка сигнала, решётка моторного люка) | 'oval' — овал D×0,56·D с надписью | 'word' — отдельные буквы шириной D; bg — материал подложки (None — без неё) → Part"""
    c=min(.22*t,.012*D) if c is None else c; w=.062*D
    if kind=='ring':
        a=.205*D; o=(0,.075*D); q=[(-a,o[1]),(0,o[1]-a),(a,o[1]),(0,o[1]+a)]; R=.46*D; rays=[[(-a,o[1]),(-R*.94,o[1]-.17*D)],[(a,o[1]),(R*.94,o[1]-.17*D)],[(0,o[1]-a),(0,-R)]]
        cs=(circ2(D)-circ2(.845*D))+strip2(q,w,closed=True)+CrossSection.batch_boolean([strip2(p,w) for p in rays],OpType.Add)^circ2(D); base=circ2(D*.95)
    elif kind=='oval': o=CrossSection.circle(D/2,96).scale((1,.56)); cs=(o-o.offset(-.045*D,JoinType.Round,2,48))+text2(text,.27*D,'bold',width=.66*D); base=o.offset(-.02*D,JoinType.Round,2,48)
    elif kind=='word': cs=text2(text,D*.36,'bold',width=D); base=None
    else: raise ValueError("emblem: kind — 'ring', 'oval' или 'word'")
    L=[(bevel(cs,t*(.62 if bg and base else 1),t*.38 if bg and base else 0,c=c),mat)]; return asm(('Эмблема',L,None,(0,0,max(8,2.5*t))),('Подложка',bevel(base,t*.45,c=min(.3,t*.1)),bg)) if bg and base is not None else named(Part(L,mat),'Эмблема')
def _num(v): return f'{v:g}'.replace('.',',')
def dial(D=100,lo=0,hi=120,step=20,sub=4,a0=225,a1=-45,value=None,labels=None,unit='',title='',zones=(),h=None,needle=True,t=1.0,relief=.15,face='dial',ink='dial_mark',needle_mat='dial_needle',outline=None,font='arial'):
    """круглый циферблат Ø D толщиной t (z=0 — тыл, лицо к +Z, 12 часов — +Y): шкала lo…hi через step, sub делений между цифрами; a0/a1 — углы начала и конца от +X против часовой, ° (225→−45 — обычный прибор, 150→30 — верхний сектор);
    value — куда показывает стрелка (None — ноль), labels — свои подписи, unit/title — надписи на свободном месте под осью (вторая — ниже), zones=[(от,до,'lens_red'),…] — цветные дуги, h — высота цифр, outline — свой контур лица вместо круга → Part"""
    R=D/2; n=max(1,int(round((hi-lo)/step))); an=lambda v:a0+(a1-a0)*(v-lo)/(hi-lo); h=(.105 if n<8 else .088)*D if h is None else h; M=[];LB=[]; ro=.95*R; cs=lambda L:CrossSection.batch_boolean(L,OpType.Add); dn=lambda a:np.array([math.cos(math.radians(a)),math.sin(math.radians(a))]); tick=lambda a,l,w:rect2(l,w).translate((ro-l/2,0)).rotate(a)
    for i in range(n*max(1,sub)+1): mj=i%max(1,sub)==0; M.append(tick(a0+(a1-a0)*i/(n*max(1,sub)),(.17 if mj else .1)*R,(.034 if mj else .016)*R))
    for i in range(n+1):
        s=_num(lo+i*step) if labels is None else str(labels[i]) if i<len(labels) else ''
        if s: q=text2(s,h,font); b=q.bounds(); a=an(lo+i*step); e=dn(a); r=ro-.2*R-abs(e[0])*(b[2]-b[0])/2-abs(e[1])*h/2; M.append(q.translate(tuple(map(float,e*r)))); LB.append((float(e[0]*r),float(e[1]*r),(b[2]-b[0])/2,h/2))
    up=math.sin(math.radians((a0+a1)/2))>-.01; Q=[text2(q,h*.72,font) for q in(unit,title) if q]
    lim=lambda y:.9*R if (y<0)==up and abs(y)>.98*R*abs(math.sin(math.radians(a0))) else .76*R; Y=[]
    for q in Q:                                     # свободное место: между цифрами, ниже их, по другую сторону оси; не влезло — уменьшить
        b=q.bounds(); W=b[2]-b[0]; best=None
        for y in (.44,.3,.72,.6,-.34,-.5):
            y=(-y if up else y)*R; hh=h*.4
            if any(abs(y-v)<h*.95 for v in Y): continue
            w=2*math.sqrt(max(0,lim(abs(y)*(-1 if y<0 else 1)+(hh if y>0 else -hh))**2-(abs(y)+hh)**2))
            for (cx,cy,p,c) in LB:
                if abs(cy-y)<c+hh: w=min(w,2*(abs(cx)-p-.02*D)) if abs(cx)>p else 0
            k=min(1,w/W)
            if best is None or k>best[0]+.12: best=(k,y)
        k,y=best; k=max(k,.35); Y.append(y); M.append(q.scale((k,k)).translate((0,y)))
    L=[(ext(outline,t) if outline is not None else cyl(D,t,c=0,c2=min(.2,t*.2)),face),(ext(cs(M)^outline if outline is not None else cs(M),relief,t),ink)]
    for v0,v1,m in zones: x,y0=sorted((an(v0),an(v1))); L.append((ext(sector2(2*ro+.045*D,x,y0,2*ro+.004*D),relief,t),m))
    HN=[]
    if needle: a=an(lo if value is None else value); z=t+max(1.2,.02*D); q=poly2([(-.2*R,-.03*R),(-.2*R,.03*R),(.05*R,.034*R),(.8*R,.008*R),(.8*R,-.008*R),(.05*R,-.034*R)]); HN=[(ext(q.rotate(a),max(.4,.008*D),z),needle_mat),(cyl(.15*D,max(1.4,.03*D),z+.1,c2=max(.3,.006*D))+cyl(.03*D,z-t+.2,t),'plastic_black')]
    return asm(('Шкала',Part(L,face)),*([('Стрелка',Part(HN,face),None,(0,0,max(8,.2*D)))] if HN else []))
def scale_line(L=80,lo=0,hi=10,step=1,sub=5,h=3,tick=None,labels=None,plate=None,relief=.15,ink='paint_black',mat='label',font='arial',unit=''):
    """линейная шкала вдоль +X от x=0 (lo) до x=L (hi), штрихи вниз от y=0, цифры над ними (y>0), лицом к +Z: tick — длина штриха, plate=(ширина,высота,толщина) — подложка с центром под шкалой (z от −толщины до 0) → Part"""
    n=int(round((hi-lo)/step)); tick=1.5*h if tick is None else tick; M=[]; w=max(.12,.09*h)
    for i in range(n*sub+1): k=1 if i%sub==0 else .75 if sub%2==0 and i%sub==sub//2 else .5; M.append(rect2(w if k==1 else w*.7,tick*k).translate((L*i/(n*sub),-tick*k/2)))
    for i in range(n+1): s=_num(lo+i*step) if labels is None else str(labels[i]); s=s+(' '+unit if unit and i==n else ''); M+=[text2(s,h,font,'cb').translate((L*i/n,.35*h))] if s else []
    M.append(rect2(L+w,w*.7,0,(L/2,0))); B=[(ext(CrossSection.batch_boolean(M,OpType.Add),relief),ink)]; q=Part(B+([(bevel(rect2(plate[0],plate[1],min(2,plate[1]*.1),(L/2,(1.35*h-tick)/2)),plate[2],-plate[2],c=min(.2,plate[2]*.2)),mat)] if plate else []),ink); return named(q,'Шкала')
def nameplate(w=90,h=50,lines=('ПАЗ-32053-07',),t=.8,r=3,holes=3.2,frame_=True,relief=.2,mat='alu',ink='paint_black',font='bold',margin=None):
    """табличка w×h×t лицом к +Z (z=0 — тыл), центр в начале: lines — строки сверху вниз ('текст' или ('текст',высота) или ('текст',высота,шрифт)), сами вписываются по ширине; holes — Ø угловых отверстий под заклёпки (0 — нет), frame_ — рамка по краю → Part (info at — центры отверстий)"""
    m=.055*min(w,h)+(holes*.9 if holes else 1.5) if margin is None else margin; dx,dy=w/2-m*.95,h/2-m*.95; at=[] if not holes else [(sx*dx,sy*dy) for sx in(-1,1) for sy in((-1,1) if h>holes*5 else (0,))]; o=rect2(w,h,r); B=bevel(o,t,c=min(.2,t*.25))
    if at: B=B-union([cyl(holes,t*3,-t).translate((float(x),float(y),0)) for x,y in at])
    ins=m*(2.0 if holes and h<=holes*5 else 1.25); Q=[(q,None,font) if isinstance(q,str) else (tuple(q)+(None,font))[:3] if len(q)<3 else tuple(q) for q in lines]; n=len(Q); H=h-2*(m*.8 if holes else m*1.6); au=[q[1] or .56*H/n for q in Q]; gap=(H-sum(au))/(n+1); y=H/2; M=[]
    for (s,_,f),hh in zip(Q,au):
        y-=gap; q=text2(s,hh,f or font); b=q.bounds(); k=min(1,(w-2*ins-(1.6*holes if holes and abs(y-hh/2)>dy-holes*1.3 else 0))/max(1e-6,b[2]-b[0])); M.append(q.scale((k,1 if k>.72 else k/.72)).translate((0,y-hh/2))); y-=hh
    if frame_: e=.35*m if holes else .5*m; g=max(.35,.012*min(w,h)); M.append(o.offset(-e,JoinType.Round,2,32)-o.offset(-e-g,JoinType.Round,2,32)); 
    ik=CrossSection.batch_boolean(M,OpType.Add)
    if at: ik=ik-CrossSection.batch_boolean([circ2(holes*1.5,p) for p in at],OpType.Add)
    return named(Part([(B,mat),(ext(ik,relief,t),ink)],mat,at=at,h=t),'Табличка')
