"""fast.py — крепёж по ГОСТ/ОСТ с настоящей винтовой резьбой.
Соглашение: ОПОРНАЯ ПЛОСКОСТЬ при z=0, локальная +Z — НАРУЖУ от поверхности.
 болт/винт: головка вверх (0..k), стержень вниз (0..−L);  гайка/шайба: тело 0..h вверх;  шпилька: середина 0, ввёртный конец вниз (см. stud).
info: h — сколько занимает в пакете снаружи, L, d, P, S."""
import re, math
from functools import lru_cache
from core import *
PITCH={2:.4,2.5:.45,3:.5,3.5:.6,4:.7,5:.8,6:1.0,7:1.0,8:1.25,10:1.5,12:1.75,14:2.0,16:2.0,18:2.5,20:2.5,22:2.5,24:3.0,27:3.0,30:3.5,33:3.5,36:4.0,42:4.5}
HEX={4:(7,2.8,3.2),5:(8,3.5,4),6:(10,4,5),7:(11,5,5.5),8:(13,5.5,6.5),10:(17,7,8),12:(19,8,10),14:(22,9,11),16:(24,10,13),18:(27,12,15),20:(30,13,16),22:(32,14,18),24:(36,15,19),27:(41,17,22),30:(46,19,24),33:(50,21,26),36:(55,23,29),42:(65,26,34)}  # d:(S,k болта,m гайки)
PLAIN={2:(2.2,5,.3),2.5:(2.7,6.5,.5),3:(3.2,7,.5),4:(4.3,9,.8),5:(5.3,10,1),6:(6.4,12.5,1.6),7:(7.4,14,1.6),8:(8.4,17,1.6),10:(10.5,21,2),12:(13,24,2.5),14:(15,28,2.5),16:(17,30,3),18:(19,34,3),20:(21,37,3),22:(23,39,3),24:(25,44,4),27:(28,50,4),30:(31,56,4)}
SPRW={3:(3.1,.8,.8),4:(4.1,1.0,1.2),5:(5.1,1.2,1.4),6:(6.1,1.4,1.6),7:(7.2,1.8,2),8:(8.1,2.0,2.2),10:(10.1,2.5,3),12:(12.1,3,3.5),14:(14.2,3.2,4),16:(16.3,3.5,4.5),18:(18.3,4,5),20:(20.5,4.5,5.5),22:(22.5,5,6),24:(24.5,5.5,6.5),27:(27.5,6,7),30:(30.5,6.5,8)} # d:(внутр., s, b)
def near(tab,d): return tab[min(tab,key=lambda k:abs(k-d))]
@lru_cache(None)
def _rod(d,P,L,clear=0.0,c0=0.0,c1=0.0,n=None):
    """резьбовой стержень вдоль +Z от 0 до L; clear>0 — «метчик» для внутренней резьбы. c0,c1 — фаски концов"""
    D=d+2*clear; dm=(d-1.2269*P if clear==0 else d-1.0825*P)+2*clear
    n=n or (12 if d<5 else 16 if d<9 else 20 if d<17 else 24 if d<31 else 32)
    K=n*(int(math.ceil(L/P))+3); q=np.arange(K+1); a=2*pi*q/n; z=P*q/n-1.6*P; c,s_=np.cos(a),np.sin(a)
    V=np.vstack([np.stack([dm/2*c,dm/2*s_,z],1),np.stack([D/2*c,D/2*s_,z+P/2],1),[[0,0,z[0]-.01],[0,0,z[-1]+P/2+.01]]]); C=K+1; cb=2*C; ct=cb+1   # впадина: 0..K, гребень: C..C+K
    i=np.arange(K); F=[np.stack([i,i+1,C+i+1],1),np.stack([i,C+i+1,C+i],1)]; i=np.arange(K-n); F+=[np.stack([C+i,C+i+1,i+1+n],1),np.stack([C+i,i+1+n,i+n],1)]
    lo=np.r_[np.arange(n,-1,-1),C]; up=np.r_[np.arange(C+K-n,C+K+1),K]
    F+=[np.stack([np.full(len(lo),cb),lo,np.roll(lo,-1)],1),np.stack([np.full(len(up),ct),up,np.roll(up,-1)],1)]
    s=mesh_solid(V,np.vstack(F),f'резьба {d}x{P}'); e=[(0,0)]
    e+=[(D/2-c0,0),(D/2,c0),(D/2+1,c0+.6)] if c0 else [(D/2+1,0)]
    e+=[(D/2+1,L-c1-.6),(D/2,L-c1),(D/2-c1,L)] if c1 else [(D/2+1,L)]
    e+=[(0,L)]
    return s^rev(e,n*2)
def rod(d,P,L,c0=0,c1=0): return _rod(round(float(d),3),round(float(P),3),round(float(L),3),0.0,round(float(c0),3),round(float(c1),3))
def tap(d,P,L,clear=.06): return _rod(round(float(d),3),round(float(P),3),round(float(L),3),clear)
def tapped(s,at,d,P=None,h=None,ch=True):
    """нарезать внутреннюю резьбу М d×P глубиной h (None — насквозь 1000) в точках/рамках at, вход при z=0 рамки, вглубь −Z"""
    P=P or near(PITCH,d); H=h or 60
    t=tap(d,P,H).translate((0,0,-H+0.001)); 
    if ch: t=t+rev([(0,-d*.55),(d*.55,0),(d*.55,.01),(0,.01)])
    return diff(s,[tf(t,_T4(a)) for a in at])
def _T4(t):
    t=np.asarray(t,float); return t if t.shape==(4,4) else Tr(t[0],t[1],t[2] if len(t)>2 else 0)
def _shank(d,P,L,b,d1=None,tip='ch'):
    """стержень 0..−L: гладкая часть и резьба b снизу"""
    b=min(b,L); g=L-b; c=min(P*.9,L*.2)
    th=rod(d,P,b+0.02,c0=c); s=th.translate((0,0,-L))
    if g>0.05: s=s+cyl(d1 or d,g+0.01,-g)
    if tip=='dog': s=s+cyl(d*.65,d*.5,-L-d*.5+.01,c=.5)
    if tip=='cone': s=(s^rev([(0,-L),(d/2+.5,-L+d/2+.5),(d/2+.5,1),(0,1)]))
    return s,g
# ───────────── головки ─────────────
def _drive(s,kind,size,z,depth):
    if kind=='slot': return s-box(size*3,max(.6,size*.2),depth+5,(0,0,z-depth))
    if kind=='ph':
        w=max(.5,size*.17); a=box(size,w,depth+5,(0,0,z-depth)); b=box(w,size,depth+5,(0,0,z-depth)); co=cyl(size*.12,depth+.01,z-depth,size*1.04); return s-((a+b)^cyl(0.3*size,depth+5,z-depth,size*2.2,n=16))-cyl(size*.2,depth,z-depth,size*.45,n=12)
    if kind=='hex': return s-ext(ngon2(6,size),depth+5,z-depth)
    if kind=='sq': return s-ext(ngon2(4,size),depth+5,z-depth)
    return s
def head(kind,d,S=None,k=None,drive=None,dk=None):
    """головка: (тело, высота k, утопание) — опорная плоскость z=0"""
    Sx,kx,_=near(HEX,d)
    if kind in('hex','hexflange','sem'):
        S=S or Sx;k=k or kx; s=hexp(S,k)
        if kind=='hexflange': s=s+rev([(0,0),(S*.62,0),(S*.62,k*.18),(S*.5,k*.42),(0,k*.42)])
        else: s=s+cyl(S*.94,.4,-.0)
        return _drive(s,drive,S*.45,k,k*.4) if drive else s,k
    if kind=='sq': S=S or Sx;k=k or kx; return hexp(S,k,k=4),k
    if kind=='cyl': dk=dk or 1.5*d;k=k or d; return _drive(cyl(dk,k,0,c=0,c2=d*.08),drive or 'hex',S or {3:2.5,4:3,5:4,6:5,8:6,10:8,12:10,14:12,16:14,20:17}.get(int(d),d*.8),k,k*.55),k
    if kind=='pan':   # полукруглая
        dk=dk or 1.75*d;k=k or .62*d; R=(dk*dk/4+k*k)/(2*k); a=np.linspace(0,math.asin(min(1,dk/2/R)),7); p=[(R*math.sin(t),k-R*(1-math.cos(t))) for t in a]; p[-1]=(dk/2,0) if R>=k else p[-1]
        s=rev([(0,0)]+[(dk/2,0),(dk/2*.985,k*.16)]+[q for q in p[::-1] if q[1]>k*.17]) ; return _drive(s,drive or 'ph',dk*.5,k,k*.6),k
    if kind=='cheese': dk=dk or 1.55*d;k=k or .65*d; return _drive(cyl(dk,k,0,c=0,c2=d*.06),drive or 'slot',dk*.5,k,k*.45),k
    if kind=='csk':   # потайная: верх на z=0
        dk=dk or 1.88*d; s=rev([(0,-dk/2+d*.02),(d*.5,-dk/2+d*.5),(dk/2,-.12*d*.6),(dk/2,0),(0,0)]) ; return _drive(s,drive or 'ph',dk*.52,0,(dk-d)/2*.85),0
    if kind=='ocsk':  # полупотайная
        dk=dk or 1.88*d;k=k or .28*d; R=(dk*dk/4+k*k)/(2*k); a=np.linspace(0,math.asin(dk/2/R),6); p=[(R*math.sin(t),k-R*(1-math.cos(t))) for t in a]
        s=rev([(0,-dk/2+d*.02),(d*.5,-dk/2+d*.5),(dk/2,-.07*d)]+p[::-1]); return _drive(s,drive or 'ph',dk*.52,k*.8,(dk-d)/2*.95),k
    if kind=='carriage': dk=dk or 2.1*d;k=k or .5*d; s,_=head('pan',d,dk=dk,k=k,drive='none'); return s+box(d,d,d*.55,a='cch'),k
    if kind=='tee': k=k or .7*d; return box(2.6*d,d*1.1,k),k
    if kind=='none': return None,0
    raise ValueError(kind)
def bolt(d,L,P=None,b=None,head_='hex',S=None,k=None,drive=None,dk=None,cotter_hole=0,mat='zinc',tip='ch',d1=None,wire_hole=0,washer=False):
    """болт/винт М d×P×L. head_: hex, hexflange, cyl(внутр. шестигранник), pan, cheese, csk, ocsk, sq, carriage, tee, none. b — длина резьбы. cotter_hole — Ø отверстия под шплинт у конца. washer=True — невыпадающая пружинная шайба (SEMS)"""
    P=P or near(PITCH,d); b=b if b is not None else (L if L<=2.2*d+6 else 2*d+6); b=min(b,L)
    if L-b<P: b=L
    if head_ in('csk','ocsk'): b=min(b,L-.45*d)
    cs_=head_ in('csk','ocsk'); h,kk=head(head_,d,S,k,'none' if cs_ else drive,dk); s,g=_shank(d,P,L,b,d1,tip)
    full=s if h is None else s+h
    if cs_: dh=dk or 1.88*d; full=_drive(full,drive or 'ph',dh*.52,0 if head_=='csk' else kk*.8,(dh-d)/2*(.85 if head_=='csk' else .95))      # шлиц — после приварки стержня
    if h is not None and head_ not in('csk','ocsk'): full=full+cyl(d1 or d,.02,-.01)
    if cotter_hole: full=full-tf(cyl(cotter_hole,d*3,-d*1.5,n=10),Tr(0,0,-L+max(cotter_hole*1.2,P*2))@Ry(90))
    if wire_hole and h is not None: full=full-tf(cyl(wire_hole,60,-30,n=8),Tr(0,0,kk*.5)@Rx(90))
    pr=cyl(d-.62*P if b>=L-.1 else d-.02,L-b if b<L else L,-(L-b) if b<L else -L,n=16)
    if b<L: pr=pr+cyl(d-.65*P,b+.01,-L,n=16)
    lo=cyl(d-.3*P,L,-L,n=8)
    if h is not None:
        hs=ext(ngon2(6,S or near(HEX,d)[0]),kk) if head_ in('hex','hexflange') else h; pr=pr+hs.translate((0,0,.0)); lo=lo+(hs if head_ in('hex','hexflange') else cyl((dk or 1.75*d),max(kk,.3),0 if kk else -.3,n=12))
    p=Part(full,mat,low=[(lo,mat)],proxy=pr,kind='bolt',h=kk,L=L,d=d,P=P,S=S or near(HEX,d)[0])
    if washer:
        w=spring_washer(d); p=asm(('Болт' if head_ in('hex','hexflange') else 'Винт',full.translate((0,0,w.info['h'])),mat),('Пружинная шайба',w,None,(0,0,-L-w.info['h']-2)),low=[(lo.translate((0,0,w.info['h'])),mat)],proxy=pr.translate((0,0,w.info['h'])),kind='bolt',h=kk+w.info['h'],L=L-w.info['h'],d=d,P=P,S=p.info['S'])
    return p
screw=bolt
def tapping(d,L,head_='pan',drive='ph',dk=None,k=None,mat='zinc'):
    """самонарезающий винт d×L (острый конец, крупный шаг)"""
    P={2.9:1.1,3:1.2,3.5:1.3,3.9:1.35,4:1.75,4.2:1.4,4.8:1.6,5:2.0,5.5:1.8,6:2.5,6.3:1.8}.get(d,d*.42); h,kk=head(head_,d,None,k,drive,dk); s=_rod(float(d),float(P),float(L)+.02,0.0,0.0,0.0,12).translate((0,0,-L))
    s=(s^rev([(0,-L),(.25,-L),(d/2+.2,-L+d*1.1),(d/2+.2,.02),(0,.02)],16))+h
    return Part(s,mat,low=[(cyl(.8,d,-L,d*.85,n=6)+cyl(d*.85,L-d,-L+d,n=6)+(cyl(dk or 1.8*d,max(kk,.3),0 if kk else -.3,n=10)),mat)],proxy=cyl(d*.7,L-1,-L+1,n=10)+h,kind='screw',h=kk,L=L,d=d,P=P)
# ───────────── гайки ─────────────
def nut(d,P=None,S=None,m=None,kind='hex',mat='zinc',D=None,slot=None):
    """гайка: hex, castle (корончатая), flange (с буртом), washer (с шайбой), lock (с нейлоновым кольцом), cap (колпачковая), wing (барашек), sq, round (круглая шлицевая, D — наружный), weld (приварная), low (низкая)"""
    P=P or near(PITCH,d); Sx,_,mx=near(HEX,d); S=S or Sx; m=m or (mx*.6 if kind=='low' else mx); mt=m; ex=[]
    if kind in('hex','low'): s=hexp(S,m,both=True)
    elif kind=='castle':
        m=m if m>mx*1.2 else m*1.35; mt=m; h0=m*.66; s=hexp(S,m,both=True).rotate((0,0,30))      # прорези посередине граней, одна — вдоль местной X (для шплинта)
        w=slot or near({6:2.,8:2.5,10:2.8,12:3.5,14:3.5,16:4.5,18:4.5,20:4.5,22:5.5,24:5.5,27:5.5,30:7.},d); s=s-union([box(S*2,w,m,(0,0,h0*.98)).rotate((0,0,60*i)) for i in range(3)])
    elif kind in('flange','washer'):
        s=hexp(S,m)+rev([(0,0),(S*(.72 if kind=='flange' else .85),0),(S*(.72 if kind=='flange' else .85),m*.16),(S*.5,m*.34 if kind=='flange' else m*.2),(0,m*.34)])
        if kind=='washer': ws=rev([(0,0),(S*.85,0),(S*.85,m*.16),(S*.5,m*.2),(0,m*.2)])-cyl(d*1.08,m,-m/2); ex=[('Невыпадающая шайба',ws,mat,(0,0,-1.2*m))]      # шайба завальцована на гайке, но это отдельная деталь
    elif kind=='lock': s=hexp(S,m)+cyl(S*.9,m*.32,m-.01,c2=.8); mt=m*1.3; ex=[('Нейлоновая вставка',tube(S*.8,d*.96,m*.2,m*1.04),'nylon',(0,0,.8*m))]; s=s-cyl(S*.8,m*.2+.02,m*1.04-.01)
    elif kind=='cap': s=hexp(S,m)+rev([(0,m-.01),(S*.46,m-.01),(S*.46,m+d*.25),(S*.36,m+d*.55),(S*.2,m+d*.72),(0,m+d*.76)]); mt=m+d*.76
    elif kind=='wing':
        s=cyl(d*1.9,m*1.1,c=.4); w=ext(poly2([(0,0),(d*2.1,m*.9),(d*2.3,m*2.1),(d*1.5,m*2.2),(d*.6,m*.9),(0,m*.9)],d*.25),d*.42).rotate((90,0,0)).translate((0,d*.21,0)); s=s+w+w.mirror((1,0,0)); mt=m*1.1
    elif kind=='sq': s=hexp(S,m,k=4)
    elif kind=='round':
        D=D or d*1.6; s=cyl(D,m,c=.7)-union([box(D*.16,D*.12,m*3,(D/2,0,-m)).rotate((0,0,60*i)) for i in range(6)])
    elif kind=='weld': s=hexp(S,m)+union([box(S*.16,S*.16,.8,(S*.42,0,-.4)).rotate((0,0,120*i)) for i in range(3)])
    else: raise ValueError(kind)
    H=mt+1 if kind!='cap' else m+d*.35; t=tap(d,P,H+2).translate((0,0,-1 if kind!='cap' else -1)); c=rev([(0,-.01),(d*.54,-.01),(d*.54,0),(d*.40,d*.14),(0,d*.14)]); full=s-t-c
    if kind not in('cap','lock'): full=full-c.mirror((0,0,1)).translate((0,0,mt))
    lo=(ext(ngon2(6,S),mt) if kind!='round' else cyl(D,m,n=16)) if kind!='cap' else cyl(S,mt,n=6); lo=lo.rotate((0,0,30)) if kind=='castle' else lo; pr=s-cyl(d-.6*P,H+2,-1,n=16)
    if kind=='washer': full=hexp(S,m).trim_by_plane((0,0,1),m*.2)-t-c.mirror((0,0,1)).translate((0,0,mt))
    return asm(('Гайка',full,mat),*ex,low=[(lo-cyl(d-.6*P,mt*3,-mt,n=8) if kind!='cap' else lo,mat)],proxy=pr,kind='nut',h=mt,d=d,P=P,S=S)
# ───────────── шайбы ─────────────
def washer(d=None,do=None,t=None,di=None,mat='zinc',c=.0):
    """плоская шайба: по резьбе d (ГОСТ 11371) или явные размеры di,do,t"""
    a=near(PLAIN,d) if d else (di,do,t); di=di or a[0];do=do or a[1];t=t or a[2]; s=tube(do,di,t,c=min(c,t*.4)); return Part(s,mat,low=[(tube(do,di,t,n=12),mat)],kind='washer',h=t,d=d or di)
def spring_washer(d,kind='N',mat='zinc'):
    """пружинная шайба ГОСТ 6402 (сжатая): L — лёгкая, N — нормальная, T — тяжёлая, OT — особо тяжёлая"""
    di,s,b=near(SPRW,d); f={'L':.8,'N':1,'T':1.12,'OT':1.3}.get(kind,1); h=s*f; do=di+2*b*(1 if kind!='OT' else 1.08); r=tube(do,di,h,n=max(24,seg(do/2))); g=box(do,max(.7,.09*d),h*4,(do/2,0,-h*1.5)); g=tf(g,Rx(18))
    return Part(r-g,mat,low=[(tube(do,di,h,n=10),mat)],proxy=tube(do,di,h,n=16),kind='washer',h=h,d=d)
def tooth_washer(d,do=None,t=None,ext_=True,n=12,mat='zinc'):
    a=near(PLAIN,d);do=do or a[1]*.95;t=t or max(.5,d*.07); s=cyl(do*.8,t)+union([tf(box(do*.13,do*.15,t,(do*.43,0,0)),Rz(360*i/n)@Rx(12)) for i in range(n)])
    s=s-cyl(a[0],50,-25); return Part(s,mat,low=[(tube(do,a[0],t,n=12),mat)],proxy=tube(do*.8,a[0],t),kind='washer',h=t,d=d)
def tab_washer(d,do,t=1,tab=(12,10),up=0,mat='steel'):
    """стопорная шайба с усиком tab=(длина,ширина), up — отогнутая вверх часть"""
    s=cyl(do,t)+box(do/2+tab[0],tab[1],t,a='lcl'); 
    if up: s=s+box(t,tab[1],up,(do/2+tab[0]-t,0,0),a='lcl')
    return Part(s-cyl(d+.4,50,-25),mat,kind='washer',h=t,d=d)
def seal_washer(di,do,t=1.5,mat='copper'): return Part(tube(do,di,t,c=t*.12),mat,low=[(tube(do,di,t,n=12),mat)],kind='washer',h=t,d=di)
# ───────────── шпильки, шплинты, пальцы, заклёпки ─────────────
def stud(d,L,b_in=None,b_out=None,P=None,P_in=None,d1=None,mat='zinc'):
    """шпилька: z=0 — поверхность детали, ввёртный конец b_in уходит вниз, наружу выступает L (резьба b_out на конце)"""
    P=P or near(PITCH,d);P_in=P_in or P;b_in=b_in or 1.25*d;b_out=min(b_out or 2*d+6,L); a=rod(d,P_in,b_in+.02,c0=P_in*.8).translate((0,0,-b_in)); b=rod(d,P,b_out,c1=P*.8).translate((0,0,L-b_out)); g=L-b_out
    s=a+b+(cyl(d1 or d-.05*d,g+.04,-.02) if g>.05 else None or cyl(d*.8,.04,-.02)); return Part(s,mat,low=[(cyl(d-.3*P,L+b_in,-b_in,n=8),mat)],proxy=cyl(d-.65*P,L+b_in,-b_in,n=16),kind='stud',h=L,L=L,d=d,P=P)
def cotter(d,L,bend=1,hole_l=None,mat='zinc'):
    """шплинт d×L: ушко при x<0, ножки вдоль +X, ось отверстия — ось X, z=0. bend=1 — ножки разведены после отверстия длиной hole_l"""
    w=d*.92; hl=hole_l if hole_l is not None else L*.45; r=w/4; e=d*1.05
    def leg(s):
        A=[(0,0,s*r)]; 
        if bend: A+=[(hl,0,s*r),(hl+w*.5,0,s*(r+w*.55)),(hl+w*.7,0,s*(r+(L-hl)*.92))]
        else: A+=[(L if s>0 else L*.93,0,s*r)]
        return A
    a=np.linspace(-150,150,13); ey=[(-e*1.0-e*math.cos(math.radians(t)),0,e*math.sin(math.radians(t))) for t in a[::-1]]
    ey=[(-.2*e-e+e*math.cos(math.radians(t)),0,e*math.sin(math.radians(t))) for t in np.linspace(25,335,15)]
    P=leg(1)[::-1]+ey+leg(-1); q=np.array(P); 
    sec=np.array([(math.cos(t)*w/2*.55,math.sin(t)*w/2) for t in np.linspace(0,2*pi,8,endpoint=False)])
    keep=[q[0]]
    for p in q[1:]:
        if np.linalg.norm(p-keep[-1])>.02: keep.append(p)
    s=sweep(np.array(keep),sec,up=(0,0,1) if bend else (0,0,1))
    return Part(s,mat,low=[(tf(cyl(w,L,n=6),Ry(90)),mat)],proxy=tf(cyl(w*.8,hl,n=8),Ry(90)),kind='cotter',h=0,L=L,d=d)
def clevis(d,L,hole=None,dk=None,k=None,mat='zinc'):
    """палец (ось с головкой) d×L с отверстием под шплинт: опорная плоскость головки z=0, стержень вниз"""
    dk=dk or d*1.55;k=k or max(1.6,d*.3);hole=hole or max(1.6,d*.25); s=cyl(dk,k,0,c=0,c2=k*.25)+cyl(d,L,-L,c=d*.08,c2=0); s=s-tf(cyl(hole,d*3,-d*1.5,n=10),Tr(0,0,-L+hole*1.3)@Ry(90)); return Part(s,mat,low=[(cyl(dk,k,n=12)+cyl(d,L,-L,n=8),mat)],kind='clevis',h=k,L=L,d=d,hole=hole)
def rivet(d,L,head_='round',grip=None,mat='zinc'):
    """заклёпка: закладная головка сверху (z=0..k), стержень вниз, замыкающая головка снизу на глубине grip (None — не расклёпана). head_: round, csk, flat, blind (вытяжная)"""
    k=d*.6;dk=1.8*d
    H={'round':lambda:head('pan',d,dk=dk,k=k,drive='none')[0],'flat':lambda:cyl(dk*1.05,k*.45,c2=k*.1),'csk':lambda:head('csk',d,drive='none')[0],'blind':lambda:cyl(2*d,d*.28,0,c2=d*.1)-cyl(d*.55,d,-.2,n=10)}[head_]()
    g=grip if grip is not None else L; o=0 if grip is None else .3; s=H+cyl(d,g+.01+o,-g-o,n=max(10,seg(d/2)))      # стержень заходит в замыкающую головку на 0,3 — тело цельное
    if grip is not None:
        if head_=='blind': s=s+rev([(0,-g-d*1.2),(d*.5,-g-d*1.2),(d*.85,-g-d*.6),(d*.85,-g-d*.25),(d*.5,-g),(0,-g)],14)
        else: s=s+cyl(1.55*d,.42*d,-g-.42*d,c=.12*d,c2=0)
    return Part(s,mat,low=[(cyl(dk,k*.7,n=8)+cyl(d,g,-g,n=6),mat)],proxy=cyl(d*.98,g,-g,n=10)+cyl(dk*.9,k*.5,n=10),kind='rivet',h=k,L=L,d=d)
def pin(d,L,c=None,mat='steel',spring=False):
    """штифт цилиндрический (z=0..L); spring — разрезной пружинный"""
    s=cyl(d,L,c=c if c is not None else d*.12)
    if spring: s=s-cyl(d*.66,L*3,-L)-box(d,d*.16,L*3,(d/2,0,-L))
    return Part(s,mat,kind='pin',h=L,L=L,d=d)
def key(b,h,L,mat='steel'): return Part(ext(rect2(L,b,b/2-.01),h),mat,kind='key',h=h,L=L)
def woodruff(b,D,h=None,mat='steel'):
    """сегментная шпонка b×D (хорда сверху в z=0, сегмент вниз), толщина по Y"""
    h=h or D*.4; c=on('xz',cyl(D,b,-b/2)).translate((0,0,D/2-h)); return Part(c^box(D*2,b*2,h,a='cch'),mat,kind='key',h=h,L=D)
def circlip_ext(d,t=None,mat='spring'):
    t=t or max(.8,d*.035+.4);w=max(1.6,d*.1); s=cyl(d+2*w,t)-cyl(d*.98,50,-25); s=s+union([cyl(w*2,t).translate((-(d/2+w*.9)*math.cos(math.radians(14)),sg*(d/2+w*.9)*math.sin(math.radians(14)),0)) for sg in(1,-1)]); s=s-cyl(d*.98,50,-25)-ext(sector2(4*d,180-8,180+8),50,-25)-union([cyl(w*.7,50,-25,n=10).translate((-(d/2+w*.9)*math.cos(math.radians(14)),sg*(d/2+w*.9)*math.sin(math.radians(14)),0)) for sg in(1,-1)])
    return Part(s,mat,kind='circlip',h=t,d=d)
def circlip_int(D,t=None,mat='spring'):
    t=t or max(.8,D*.03+.4);w=max(1.6,D*.075); ri=D/2-w; L=union([cyl(w*2.1,t).translate((-(ri-w*.1)*math.cos(math.radians(12)),sg*(ri-w*.1)*math.sin(math.radians(12)),0)) for sg in(1,-1)]); s=(tube(D*1.02,2*ri,t)+L)-ext(sector2(2*D,180-6,180+6),50,-25)-union([cyl(w*.7,50,-25,n=10).translate((-(ri-w*.1)*math.cos(math.radians(12)),sg*(ri-w*.1)*math.sin(math.radians(12)),0)) for sg in(1,-1)])
    return Part(s,mat,kind='circlip',h=t,d=D)
def grease(M=6,P=1.0,angle=0,mat='zinc'):
    """пресс-маслёнка: резьба вниз, angle 0/45/90 — поворотная головка (наклон к +X); внутри — запорный шарик и пружина"""
    s=rod(M,P,6,c0=.6).translate((0,0,-6))+hexp(M+3,4); n=rev([(0,0),(2.2,0),(2.2,3.2),(3.2,4.6),(2.9,6.2),(1.6,7.4),(0,7.4)],16); T=Tr(1.5,0,6.6)@Ry(angle) if angle else Tr(0,0,3.9); s=s+tf(n,T)
    if angle: s=s+cyl(M+1.5,5,3.9,c2=.8)
    s=s-tf(rev([(0,0),(1.3,0),(1.3,5.2),(.45,6.05),(.45,8),(0,8)],8),T)-cyl(1.8,T[2,3]+7.1,-7,n=8); a=T[:3,2]      # канал смазки, гнездо шарика
    return asm(('Корпус',s,mat),('Шарик',ball(2.2,(0,0,4.8),n=10).transform(T[:3,:4]),'steel_bright',a*13),('Пружина',tf(pipe(helix(1.95,1.0,3.3,.25,n=7),.35,r=0,n=4),T),'spring',a*8.5),kind='grease',h=11,d=M)
def plug_cone(d,h,sq=None,hexin=None,mat='steel'):
    """пробка коническая резьбовая (К/КГ): торец сверху z=0, вниз h"""
    P=1.8 if d>14 else 1.35; s=(rod(d,P,h,c0=P*.5).translate((0,0,-h)))^cyl(d*.93,h,-h,d+.2); 
    if sq: s=s+box(sq,sq,sq*.8,(0,0,-.01))
    if hexin: s=s-ext(ngon2(6,hexin),h*.6,-h*.6)
    return Part(s,mat,kind='plug',h=(sq or 0)*.8,d=d)
def plug_bolt(d,P,L,S=None,k=None,flange=None,mat='zinc'):
    """резьбовая пробка с шестигранником и буртом"""
    b=bolt(d,L,P,b=L,S=S or d*1.35,k=k or d*.45,mat=mat); f=cyl(flange or (S or d*1.35)*1.12,2); return Part([(union([x for x,_ in b.bodies]).translate((0,0,1.9))+f,mat)],mat,proxy=b.proxy.translate((0,0,1.9))+f,kind='plug',h=(k or d*.45)+2,L=L-1.9,d=d)
def welch(D,t=1.5,h=None,mat='steel'):
    """заглушка чашечная: дно при z=0, борт вверх h"""
    h=h or D*.25; return Part(rev_sheet([(0,t/2),(D/2-t/2,t/2),(D/2-t/2,h)],t,r=t*1.6),mat,kind='plug',h=0,d=D)
def clamp_worm(D,w=9,t=.7,mat='zinc_white',screw_a=0):
    """хомут червячный на шланг Ø D: ось Z, лента по центру z=0, винт под углом screw_a°"""
    b=tube(D+2*t,D,w,-w/2); y=D/2+t; h=box(w*.9,13,w*1.02,(y+w*.32,0,0),a='ccc')-cyl(D+2*t,3*w,-1.5*w)-tf(cyl(w*.55,30,-15),Tr(y+w*.42,0,0)@Rx(90)); sc=bolt(w*.55,16,1.2,head_='hex',S=7,k=4.5,drive='slot'); S=union([q for q,_ in sc.bodies]); S=tf(S,Tr(y+w*.42,-7,0)@Rx(90)); tail=tf(box(t,D*.18+8,w,(y+t*1.6,6,-w/2),a='lll'),Rz(4))
    hp=tube(D+2*t,D,w,-w/2)+box(w*.9,13,w*1.02,(y+w*.32,0,0),a='ccc')-tf(cyl(w*.55,30,-15),Tr(y+w*.42,0,0)@Rx(90)); return asm(('Лента',b+tail,mat),('Замок',h,mat,(1.8*w,0,0)),('Винт',S,mat,(1.8*w,-24,0)),low=[(tube(D+2*t,D,w,-w/2,n=16)+box(w,13,w,(y+w*.3,0,0),a='ccc'),mat)],proxy=hp,kind='clamp',h=w,d=D).tf(Rz(screw_a))
def clamp_band(D,w=14,t=1.2,ear=14,M=6,mat='zinc',a=0,gap=None):
    """хомут ленточный с двумя ушками (без болта): ось Z, ушки по +X; отверстия под М в info['at']"""
    gap=gap if gap is not None else max(4,M*.8); y=gap/2; ri=D/2; a0=math.degrees(math.asin(min(.9,(y+t)/ri))); r=tube(D+2*t,D,w,-w/2)-box(D,gap,w*3,(D/2,0,0),a='ccc'); e=union([box(ear+4,t,w,(ri-2,sg*(y+t/2),0),a='lcc') for sg in(1,-1)]); s=(r+e)-tf(cyl(M+.8,60,-30),Tr(ri+ear*.55,0,0)@Rx(90)); p=Part(s,mat,kind='clamp',h=w,d=D); p.info['at']=Tr(ri+ear*.55,y+t,0)@Rx(-90); p.info['grip']=gap+2*t; q=p.tf(Rz(a)); q.info['at']=Rz(a)@p.info['at']; return q
def balls(d): return Part(ball(d,n=12 if d<6 else 16 if d<12 else 24),'steel_bright',low=[(ball(d,n=8),'steel_bright')],kind='ball',h=d,d=d)
# ───────────── разбор наименований каталога ─────────────
_n=lambda s: float(s.replace(',','.'))
WCODE={'251036': 10.0, '252002': 4.0, '252003': 5.0, '252004': 6.0, '252005': 8.0, '252006': 10.0, '252007': 12.0, '252017': 16.0, '252037': 6.0, '252038': 8.0, '252132': 4.0, '252133': 5.0, '252134': 6.0, '252135': 8.0, '252136': 10.0, '252137': 12.0, '252138': 14.0, '252154': 6.0, '252155': 8.0, '252156': 10.0, '252160': 18.0, '252263': 6.0}      # код нормали → Ø (по строкам каталога, где размер указан)
NCODE={'250462': (4.0, 0.7), '250464': (5.0, 0.8), '250501': (12.0, 1.75), '250508': (6.0, 1.0), '250510': (8.0, 1.25), '250511': (8.0, 1.0), '250512': (10.0, 1.5), '250514': (12.0, 1.75), '250515': (12.0, 1.25), '250559': (14.0, 1.5), '250561': (16.0, 1.5), '250565': (20.0, 1.5), '250610': (8.0, 1.25), '250615': (12.0, 1.25), '250636': (16.0, 1.5), '250638': (18.0, 1.5), '250976': (10.0, 1.0), '251015': (20.0, 1.5), '251260': (5.0, 0.8), '251261': (6.0, 1.0), '251512': (6.0, 1.0), '251646': (10.0, 1.25)}
def spec(name,code=''):
    """разобрать наименование → словарь {type,d,P,L,...} или None"""
    c=(code or '').strip()
    if c and not re.search(r'\d',name) and re.match(r'\s*[МM]\s*\d|\d{1,2}(?:[.,]\d)?\s*(?:ОТ|Т|Л|\.65|\.0|65Г|$)|\d(?:[.,]\d)?\s*[×хx]\s*\d',c): name=f'{name} {c}'      # размер стоит в графе обозначения
    s=name.replace('х','×').replace('x','×').replace('M','М').replace('–','-').replace('H','Н'); r={}
    s=re.sub(r'(×\s*\d+)\.(?:\d{2,3})\.?(?:\d{0,3}[а-яА-Я]{0,2}\d{0,3})(?:\.\d{2,3})?',r'\1 ',s); s=re.sub(r'(\s\d{1,2})\.(?=65Г|01\.|02\.|04\.|06\.)',r'\1 ',s)      # ×20.88.35.019 — это длина 20 и класс прочности; 8.65Г.06 — это 8
    ost=re.search(r'ОСТ 37\.001\.(\d+)',s); r['ost']=ost.group(1) if ost else None; w=s.split()[0].lower() if s.split() else ''
    s=re.sub(r'(×\s*\d{2,3}),(?=6g)',r'\1-',s)      # опечатка «М8×16,6g»
    m=re.search(r'М\s*(\d+(?:[.,]\d+)?)(?:\s*×\s*(\d(?:[.,]\d+)?)(?=[^\d]|$))?',s)
    if m:
        d=_n(m.group(1)); p=_n(m.group(2)) if m.group(2) else None
        if p and not(p<=near(PITCH,d)*1.05): p=None
        if p and p in(1.6,) and d in(8,10): p=None      # опечатки каталога «М8×1,6g», «М10×1,6Н» = допуск 6g/6Н
        r['d']=d; r['P']=p or near(PITCH,d)
    ln=re.search(r'×\s*(\d+(?:[.,]\d+)?)(?!.*×\s*\d)',s)
    if w.startswith(('болт','винт','шпилька')) or 'винт' in s.lower():
        if ln and not(m and m.group(2) and _n(ln.group(1))==_n(m.group(2)) and s.count('×')==1): r['L']=_n(ln.group(1))      # «Шпилька М10×1,25» — это шаг, а не длина
        r['type']='stud' if w.startswith('шпилька') else 'bolt' if w.startswith('болт') else 'screw'
        if not m:
            q=re.search(r'(\d(?:[.,]\d)?)\s*×\s*(\d+)',s)
            if q: r.update(type='tapping',d=_n(q.group(1)),L=_n(q.group(2)))
            else: return None
        elif 'СП' in s: r['type']='tapping'
        return r if 'L' in r else None
    if w.startswith('гайка') and not m and (code or '').strip()[:6] in NCODE: r['d'],r['P']=NCODE[code.strip()[:6]]; r.update(type='nut',kind='hex'); return r
    if w.startswith('гайка') and m: r['type']='nut'; r['kind']='lock' if 'само' in s else 'washer' if 'с шайбой' in s else 'wing' if 'бараш' in s else 'hex'; return r
    if w.startswith('шайба'):
        q=re.search(r'Шайба(?:\s+пружинная)?\s+(?:Д\s*)?(\d+(?:[.,]\d+)?)\s*(ОТ|Т|Л|пружинная)?',s)
        if not q and (code or '').strip()[:6] in WCODE: r.update(d=WCODE[code.strip()[:6]],kind='N',type='spring' if re.match(r'\s*2521[3-6]\d',code) else 'washer'); return r
        if q: 
            k=q.group(2) or ('N' if 'пружин' in s else None); r['d']=_n(q.group(1)); r['type']='spring' if (k or r['ost']=='115' or '65' in s or re.match(r'\s*2521[3-6]\d',code or '')) else 'washer'; r['kind']={'ОТ':'OT','Т':'T','Л':'L'}.get(k,'N'); return r
        return None
    q=re.search(r'(\d+(?:[.,]\d+)?)\s*×\s*(\d+(?:[.,]\d+)?)',s)
    if q and w.startswith(('шплинт','палец','заклепка','заклёпка','штифт')): r.update(type={'шп':'cotter','па':'clevis','за':'rivet','шт':'pin'}[w[:2]],d=_n(q.group(1)),L=_n(q.group(2))); return r
    return None
def auto(name,code='',**kw):
    """деталь крепежа по наименованию каталога; kw переопределяет параметры (head_, L, kind, mat…). Если размера в названии нет — ValueError"""
    r=spec(name,code)
    if not r: raise ValueError(f'размер не распознан: {name}')
    t=kw.pop('type',r['type']); d=kw.pop('d',r['d']); mat=kw.pop('mat','zinc'); L=kw.pop('L',r.get('L')); P=kw.pop('P',r.get('P'))
    if t=='bolt': return bolt(d,L,P,mat=mat,**kw)
    if t=='screw':
        h=kw.pop('head_',{'126':'csk','125':'cheese','127':'pan','130':'pan','129':'ocsk','123':'hex'}.get(r['ost'],'pan')); 
        if 'дин 912' in name.lower() or 'din 912' in name.lower(): h='cyl'
        return bolt(d,L,P,head_=h,mat=mat,**({'drive':'slot'} if h in('cheese',) and 'drive' not in kw else {}),**kw)
    if t=='tapping': return tapping(d,L,kw.pop('head_','ocsk' if r['ost'] in('188','187') else 'pan'),mat=mat,**kw)
    if t=='nut': return nut(d,P,kind=kw.pop('kind',r['kind']),mat=mat,**kw)
    if t=='washer': return washer(d,mat=mat,**kw)
    if t=='spring': return spring_washer(d,kw.pop('kind',r['kind']),mat=mat)
    if t=='cotter': return cotter(d,L,mat=mat,**kw)
    if t=='clevis': return clevis(d,L,mat=mat,**kw)
    if t=='rivet': return rivet(d,L,mat=mat,**kw)
    if t=='pin': return pin(d,L,**kw)
    if t=='stud': return stud(d,L,P=P,mat=mat,**kw)
    raise ValueError(t)
