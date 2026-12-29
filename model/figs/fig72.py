"""Рис. 72 — задок кузова с остеклением: каркас (стойки, пояса, дуга), наружные и внутренние панели, окно из двух стёкол, гнёзда фонарей.
Приём: деталь чертится плоско в проекции (корма: x=Y, y=Z; z — наружу, 0 — наружная поверхность) и кладётся на поверхность кузова.
Строится левая половина, правая — зеркало."""
import sys,os; sys.path.insert(0,os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from pathlib import Path
from scipy.spatial import ConvexHull,HalfspaceIntersection
import core; from registry import *; from layout import *; import layout as LY; from sheet import *; import sheet as SH
F=Fig(72); A=np.array
FR,IN='paint_grey','panel_int'; T1=1.0
XF=X_SIDE[1]                                                             # стык с боковинами
XS=-5124.0                                                               # ось боковой стойки задка и дуги (перед ней — своя стойка боковины)
yz0,yz1,hz0,hz1,hr=OPEN['lid_r'][1:6]; wz0,wz1=OPEN['rg_l'][3:5]; hr=5.0      # верхние углы проёма люка почти прямые — чертежи рис. 72, 73 и фотография сзади (в layout.py R 30)
ZP=1120.0                                                                # шов: средняя наружная панель / панель фонарей (стр. 4)
_wo=A(sorted((p for p in LY._rg(1) if p[0]>800),key=lambda p:p[1])); _wo=_wo[(_wo[:,1]>wz0+95)&(_wo[:,1]<wz1-95)]; WE=np.polyfit(_wo[:,1],_wo[:,0],1)      # наружная кромка стёкол |Y|(Z) — прямая, из layout.py
REC,REW,SEO=13.0,3.5,9.0                                                 # подштамповка вокруг окна: ширина, уклон; кромка листа на 9 мм внутри видимого наружного края резинки (он снят с фото)
SEAM_LO=1116.0                                                           # вертикальный шов с угловой панелью 7/29: внизу прямой |Y|=1116 (photo_rear_left.jpg — 1106, чертёж — прямая линия), у окна идёт вдоль его кромки, в 4,5 мм за подштамповкой
def YS(z): z=A(z,float); return np.minimum(SEAM_LO,np.polyval(WE,z)+REC+4.5)
ZKN=float((SEAM_LO-REC-4.5-WE[1])/WE[0])                                 # высота перелома шва
# ════════ укладка на поверхность ════════
def smp(p,e=.09):
    if isinstance(p,Manifold): return p.simplify(e)
    p.bodies=[(b.simplify(e),m) for b,m in p.bodies]; return p
SL=lambda p,tol=.4: smp(on_body(p,'xz',1,0,tol))                             # левый борт
def _par(z):
    z=A(z,float); w=np.interp(z,CONTOUR[:,1],CONTOUR[:,0]); X0=LY._XR(z); b=LY.BOW_R(z)*.9025*np.minimum(1.,w/1100); rc=np.minimum(LY.RC_R(z),.45*w); k=2*b/950**2; y=w-rc
    for _ in range(12): y=w-rc+rc*np.sin(np.arctan(k*y))
    f0=np.arctan(k*y); return w,X0,b,rc,y,f0,b*(y/950)**2+rc*np.cos(f0)
def wrap_pt(s,z):
    """развёртка угла: s — длина по контуру от стыка X=XF назад, вокруг угла и к середине кормы; z — высота (левая сторона)"""
    w,X0,b,rc,y0,f0,cx=_par(z); Ls=XF-(X0+cx); La=rc*(pi/2-f0); a=np.clip(pi/2-(s-Ls)/rc,f0,pi/2); yr=y0-(s-Ls-La)/np.sqrt(1+(2*b*y0/950**2)**2)
    X=np.where(s<Ls,XF-s,np.where(s<Ls+La,X0+cx-rc*np.cos(a),X0+b*(yr/950)**2)); Y=np.where(s<Ls,w,np.where(s<Ls+La,w-rc+rc*np.sin(a),yr)); return np.stack([X+.33*np.clip((s-Ls)/La,0,1),Y,np.broadcast_to(z,X.shape)],-1)
def LS(y,z):
    """s точки с данным |Y| на корме"""
    w,X0,b,rc,y0,f0,cx=_par(z); Ls=XF-(X0+cx); La=rc*(pi/2-f0); return np.where(A(y)>y0,Ls+rc*(pi/2-np.arcsin(np.clip((y-(w-rc))/rc,-1,1))),Ls+La+(y0-y)*np.sqrt(1+(2*b*y0/950**2)**2))
_ws,_wz=np.r_[np.arange(-40,200,40),np.arange(200,860,11.)],np.r_[np.arange(400,2600,45.),np.arange(2600,2741,14.)]
WF=surf(wrap_pt(_ws[:,None],_wz[None]),_ws,_wz)
WR=lambda p,tol=.4: smp(warp_to(p,WF,tol))                                   # развёртка угла → машина
def rear_f(y,z):
    """корма как функция (Y,Z) → точка: та же гладкая поверхность, что у развёртки угла wrap_pt, — панели 21…23 и 7/29 сходятся в шве без ступеньки"""
    y,z=np.broadcast_arrays(A(y,float),A(z,float)); w,X0,b,rc,y0,f0,cx=_par(z); q=np.abs(y); an=np.arcsin(np.clip((q-(w-rc))/rc,-1,.9995)); arc=q>y0
    X=np.where(arc,X0+cx-rc*np.cos(an),X0+b*(y/950)**2); return np.stack([X+.33*np.where(arc,np.clip((pi/2-an)/(pi/2-f0),0,1),1),y,z],-1)
RR=lambda p,tol=.25: smp(warp_to(p,rear_f,tol,flip=True))                    # корма
def rf(y,z,off=0.0,x=(0,-1,0)): p,n=rear_pt(y,z,off); return frame(p,n,x)   # рамка на корме: +Z наружу, +Y вверх
def P(b,mat=FR,**k): return Part(b,mat,**k)
C=lambda pts: CrossSection([[(float(a),float(b)) for a,b in pts]],FillRule.NonZero) if SH._area(A(pts,float))>0 else CrossSection([[(float(a),float(b)) for a,b in pts][::-1]],FillRule.NonZero)
def zk(a,b,st=75):
    q=np.linspace(a,b,max(2,int(math.ceil((b-a)/st))+1)); k=[v for v in(1690.,ZKN) if a+8<v<b-8]; return np.sort(np.r_[[v for v in q if not k or min(abs(v-t) for t in k)>12 or v in(q[0],q[-1])],k])
def SS(z): return LS(YS(z),z)                                              # шов на развёртке угла
def YA(d,z): return wrap_pt(SS(z)-d,A(z,float))[...,1]                    # |Y| точки в d мм от шва по дуге (плюс — к борту)
def half(x0,z0,z1,d=0.0):
    """область левой половины кормы: от |Y|=x0 до шва YS+d"""
    Z=zk(z0,z1); return C([(x0,z0)]+[(YA(d,z),z) for z in Z]+[(x0,z1)])
def side_of(d,z0,z1): Z=zk(z0,z1); return C([(YA(d,z),z) for z in Z]+[(1400,z1),(1400,z0)])          # всё, что дальше шва+d
def sheet_(cs,t=T1,z=None): return ext(cs,t,-t if z is None else z)
# ════════ сосед: бампер рис. 59 (болты и наружная грань); пока его нет — числа по умолчанию ════════
def bumper():
    try:
        L=[m.bounding_box() for _,_,m in placed(59,[142])]; S=sorted({(round((b[0]+b[3])/2,1),round((b[2]+b[5])/2,1)) for b in L if b[1]>1100 and b[0]<-5000},key=lambda t:-t[1]); C0=[(round((b[1]+b[4])/2,1),round((b[2]+b[5])/2,1)) for b in L if 0<b[1]<1000 and b[3]<-5500]; B=placed(59,[143])[0][2]
        def face(y,z): c=B^box(400,.6,.6,at=(-5700,y,z),a='ccc'); return c.bounding_box()[0]
        return S or [(-5352.,800.),(-5352.,640.)],C0 or [(437.,800.)],face
    except Exception: return [(-5352.,800.),(-5352.,640.)],[(437.,800.)],lambda y,z: -5702.6+.05*(abs(y)-800)
BUM,BUC,bface=bumper()
# ════════ наружные панели ════════
OPN=poly2(rrect(yz0,yz1,hz0-120,hz1,hr,k=10)); B_=Bead(OPN.offset(6,JoinType.Round,2,24),-13.0,6.0,'flat')     # уступ (фальц) под крышку люка: глубина 13
LIPX=yz1-15.4                                                            # край язычка панели 21 под фальцем

def _win():
    """проём обоих стёкол: наружные края трапецией вдоль борта (layout.py), общий для одного уплотнителя"""
    z=np.linspace(wz0,wz1,7); r=[(float(np.polyval(WE,v))-SEO,v) for v in z]; return poly2(fillet2(r+[(-a,b) for a,b in r[::-1]],[90]+[0]*5+[90,90]+[0]*5+[90],k=12))
W0=_win(); W30=W0.offset(REC,JoinType.Round,2,48)
HYC=330.0; Hy=[s*HYC+d for s in(-1,1) for d in(-16,16)]; HZ=hz1+33             # болты петель люка: Y, Z на поясе
YE,HT=1010.0,24.0                                                        # верхний профиль 30: полудлина, высота
ZTOP=2618.0                                                              # низ верхнего профиля 30 и верх угловых стоек
def outer_flange(z0,z1,h=10.5,d=0.0):
    """отбортовка внутрь вдоль шва YS"""
    Z=zk(z0,z1); return ext(C([(YA(-1.5+d,z),z) for z in Z]+[(YA(-.5+d,z),z) for z in Z[::-1]]),h,-h-.5)
TOPF=(850.0,2677.0)                                                      # центр верхнего габаритного фонаря: |Y|, Z
ZD=2616.0                                                                # шов купола 1 с панелью окна и угловыми панелями: на борту виден на photo_rear_right_side.jpg (Z≈2614), сзади — у самой резинки окна
def pan21():
    z0,z1=hz1+.4,ZD-.5; r=[(YA(-.5,z),z) for z in zk(z0,z1)]; cs=C([(-LIPX,hz1-15),(LIPX,hz1-15),(LIPX,z0)]+r+[(-x,z) for x,z in r[::-1]]+[(-LIPX,z0)])
    s=press(sheet_(cs),[Bead(W30,-8.0,REW,'flat'),B_],T1,-T1,trim=cs); s=diff(s,ext(W0,40,-20),[cyl(7,20,-10).translate((y,HZ,0)) for y in Hy])
    f=outer_flange(z0+30,ZD-3,d=-1.2); tab=union([ext(rect2(2*(TOPF[0]-66),24,0,(0,z1+9)),1.05,-2.05)]+[ext(rect2(252,7.4,0,(sg*909.5,z1+1.1)),1.05,-2.05) for sg in(1,-1)]); return P(RR(union(s,f,f.mirror((1,0,0)),tab)),'paint_body')      # tab — подсечённая кромка под куполом, к ней приварен профиль 30
F.add(33,pan21(),ex=(-1840,0,190))
def coat(q):
    """средняя панель, окрашенная по-заводскому: белый лист и две голубые полосы от шва до люка — краска на нём, деталь одна. q — плоская заготовка; полоса — лицевые 0,5 мм листа (заходит и на уступ под крышку люка), изнанка белая"""
    w=RR(q).set_tolerance(1e-3); S=(STRIPE['up'],STRIPE['mid']); B=lambda x0,x1,z0,z1: union([ext(rect2(x1-x0,b-a,0,((x0+x1)/2,(a+b)/2)),z1-z0,z0) for a,b in S])      # уступ — при |Y| меньше 530
    f=RR(union(B(526,1180,-.5,5),q.translate((0,0,.5))^B(460,530,-20,5))); k=union([box(500,760,b-a-2,at=(-5800,460,a+1),a='lll') for a,b in S]); v=w-f; return named(Part([(v-k,'paint_body'),(v^k,'paint_body'),(w^f,'paint_accent')]),'Панель')
def pan23():
    """панель средняя наружная левая: фальц у люка, борт у угловой стойки, снизу три язычка под панель фонарей"""
    z0,z1=ZP+.5,hz1-.4; cs=half(yz1-15,z0,z1,-.5); s=press(sheet_(cs),[B_],T1,-T1,trim=cs); y1=float(YA(-.5,z0))
    tab=[ext(poly2([(a+3,z0-15),(b-3,z0-15),(b,z0-11),(b,z0+6),(a,z0+6),(a,z0-11)]),1.05,-2.05) for a,b in((yz1+6,yz1+44),(yz1+66,y1-190),(y1-168,y1-55))]
    return union(s,tab,outer_flange(z0,z1,d=-1.0))
p23=coat(pan23()); F.add(35,p23,ex=(-2560,0,200)); F.add(31,p23.mirror('y'),ex=(-2640,0,200))
# — панели фонарей: карман с пологой внутренней стенкой, три отверстия —
LY_=[1025.0,900.0,775.0]; LZ=992.0; LD=35.0; LAMP_Z0=880.0
def pocket(C0,C1,h,t=1.0):
    """карман: C0 — контур на поверхности, C1 — дно на глубине h"""
    i=hull(ext(C0,.02,-.02),ext(C1,.02,-h)); o=hull(ext(C0.offset(t),.02,-.04),ext(C1.offset(t),.02,-h-t)); return union(i,ext(C0,5,-.03)),diff(o,i)
def pan22():
    z0,z1=LAMP_Z0-9,ZP-.5; cs=half(yz1-15,z0,z1,-.5); s=press(sheet_(cs),[B_],T1,-T1,trim=cs)
    c0=poly2(rrect(590,1098,900,1080,12)); c1=poly2(rrect(698,1086,922,1066,10)); i,o=pocket(c0,c1,LD)
    s=union(diff(s,i),o,outer_flange(z0,z1)); return diff(s,[cyl(90,30,-LD-10).translate((y,LZ,0)) for y in LY_])
p22=P(RR(pan22()),'paint_black'); F.add(34,p22,ex=(-2790,0,110)); F.add(32,p22.mirror('y'),ex=(-2880,0,80))          # чёрный прямоугольник с нишей — как на фотографиях сзади
# — боковые наружные (угловые) панели: развёртка вокруг угла, пять вентиляционных ковшей, карман под бампер, внизу — стопа у аварийной двери (photo_rear_right_side.jpg) —
BX,BZ=-5322.0,(618.0,874.0); BD=12.0                                     # карман под боковину бампера: передний край X, высоты, глубина
MK=(-5247.0,712.0)                                                      # боковой габаритный фонарь
def scoop(L=108.0,W=136.0,H=14.0,t=1.0):
    """вентиляционный ковш: щель на u=0 (вперёд), сходит на нет к u=W; ось v — вдоль щели"""
    U=np.r_[0,.2,.42,.66,.86,1.0]*W; V=np.r_[-L/2-1,-L/2,-L/2+1,-L/2+3.5,-L/2+9]; V=np.r_[V,-V[::-1]]; U=np.r_[U,W+1]
    d=np.clip((L/2-np.abs(V))/9,0,1); sh=np.sqrt(1-(1-d)**2); g=np.clip(1-(U/W)**1.25,0,1); Z=H*g[:,None]*sh[None]; G=np.stack([np.repeat(U[:,None],len(V),1),np.repeat(V[None],len(U),0),Z],2)
    return core.skin(G,t,-1)
EDG=[(.5,384.),(118,384.),(118,442.),(121,472.),(129,496.),(144,517.),(181,546.),(334,590.)]      # нижняя кромка угловой панели (длина от стыка, высота)
EDL=[(.5,495.),(62,497.),(110,512.),(181,546.),(334,590.)]      # на левом борту стопы нет: низ идёт от юбки боковины вверх к бамперу (photo_rear_left.jpg)
def pan29(EDG=EDG):
    ZT=ZD-.5; Z=zk(602,ZT,75); rear=[(float(SS(z))-.5,z) for z in Z]; cs=C(EDG+[(float(SS(602))-.5,602)]+rear[1:]+[(.5,ZT)])
    s=press(sheet_(cs),[Bead(poly2([(XF-BX,BZ[0]),(1100,BZ[0]),(1100,BZ[1]),(XF-BX,BZ[1])],16),-BD,9.0,'flat'),],T1,-T1,trim=cs)
    sc=scoop(); at=[(66,z) for z in(2437,2309,2181,2050,1920)]; s=diff(s,[box(136,108,9,at=(x,z,-5),a='lcl') for x,z in at]); s=union(s,[sc.translate((x,z,0)) for x,z in at])
    rf_=[(float(SS(z))-.5,z) for z in zk(BZ[1]+20,ZD-3)]; fl=ext(C([(a+.0,z) for a,z in rf_]+[(a-1.0,z) for a,z in rf_[::-1]]),10.5,-11)
    hol=[(XF-MK[0],MK[1],22),(XF-MK[0]-48,MK[1],5.2),(XF-MK[0]+48,MK[1],5.2),(XF-BUM[0][0],BUM[0][1],9),(XF-BUM[1][0],BUM[1][1],9),(float(SS(758))-34.5,758,9)]
    return diff(union(s,fl),[cyl(d,40,-25).translate((x,y,0)) for x,y,d in hol])
p29,p29l=[P(WR(P(pan29(e),'paint_body')).bodies[0][0],'paint_body') for e in(EDG,EDL)]      # угловые панели — белые, без полос
F.add(43,p29l,ex=(0,580,10)); F.add(11,p29.mirror('y'),ex=(0,-840,-60))
# ════════ верхняя наружная панель (купол) с гнёздами верхних габаритов ════════
XJ=XF-.5                                                                 # стык с крышей
DZE,DR,XCR,DDR=2745.0,80.0,-5160.0,8.0                                     # форма купола по силуэтам трёх фото (невязка 3 мм): высота прямой верхней кромки задней стенки, радиус её скругления, станция перегиба, понижение дуги у перегиба
def _dome_pts():
    """опорные точки выпуклого купола: пояс кузова на Z=2605, дуга крыши у стыка и чуть опущенная у перегиба, шаровые точки прямой задней кромки → (точки, нормали, смещаемые; центры шаров)"""
    q=outline(2605.0); d=np.roll(q,-1,0)-np.roll(q,1,0); n=np.stack([d[:,1],-d[:,0]],1); n/=np.linalg.norm(n,axis=1,keepdims=True); m=q[:,0]<XF+70; w=side_y(2605.0); q,n=np.vstack([q[m],[(XF+70,w),(XF+70,-w)]]),np.vstack([n[m],[(0,1),(0,-1)]]); B0=np.c_[q,np.full(len(q),2605.0)]; NB=np.c_[n,np.zeros(len(n))]
    k0=int(np.argmax(CONTOUR[:,1]>=2608)); a=np.vstack([CONTOUR[k0:],(CONTOUR[k0:]*[-1,1])[::-1]]); g=np.gradient(a,axis=0); na=np.stack([g[:,1],-g[:,0]],1); na/=np.linalg.norm(na,axis=1,keepdims=True); na*=np.sign((na*(a-[0,2300])).sum(1))[:,None]; N3=np.c_[np.zeros(len(a)),na]
    a2=a.copy(); a2[:,1]-=DDR*np.clip((a[:,1]-2700)/150,0,1); Pt=np.vstack([B0,B0-[0,0,60],np.c_[np.full(len(a),XF+70.),a],np.c_[np.full(len(a),XF),a],np.c_[np.full(len(a),XCR),a2]]); Nn=np.vstack([NB,NB,N3,N3,N3])
    e=q-n*(DR+.08*(DZE-DR-2605)); C=np.c_[e,np.full(len(e),DZE-DR)]; return Pt,Nn,C[C[:,0]<-5290.]
_DP=_dome_pts(); _DD={}
def dome_solid(off):
    """выпуклое тело купола, смещённое внутрь на off: задняя стенка с прямой верхней кромкой, развёртываемый скат к дуге крыши — как на чертеже поз. 1 и на фото"""
    if off not in _DD:
        if not _DD:
            Pt,Nn,C=_DP; u=np.array([(math.cos(a)*math.cos(b),math.sin(a)*math.cos(b),math.sin(b)) for b in np.radians(np.linspace(0,90,8)) for a in np.linspace(0,2*pi,24,endpoint=False)]); H=ConvexHull(np.vstack([Pt,(C[:,None]+u[None]*DR).reshape(-1,3)])); _DD['eq']=np.unique(H.equations.round(7),axis=0)
        e=_DD['eq'].copy(); e[:,3]+=off; _DD[off]=Manifold.hull_points(HalfspaceIntersection(e,A([-5150.0,0,2680.0])).intersections)      # каждая грань сдвинута внутрь ровно на off
    return _DD[off]
def dome(off,t,xj,z0):
    """лист купола толщиной t на глубине off: выше z0, позади xj"""
    return (dome_solid(off)-dome_solid(off+t)).trim_by_plane((-1,0,0),-xj).trim_by_plane((0,0,1),z0)
def dome_x(y,z,off=0.0):
    """X задней стенки купола в точке (Y,Z)"""
    b=(dome_solid(off)^box(700,.4,.4,at=(-5100,y,z),a='hcc')).bounding_box(); return b[0]
def top_pocket():
    """гнездо верхнего габаритного фонаря: рамка дна (ось +Z наружу и чуть вверх)"""
    z1=TOPF[1]+54; p=(dome_x(TOPF[0],z1-2),); a=math.radians(10); n=A([-math.cos(a),0,math.sin(a)]); o=A([p[0]+3.0,TOPF[0],z1-2]); v=np.cross(n,(0,-1,0)); v=v/np.linalg.norm(v)*np.sign(np.cross(n,(0,-1,0))[2]); o=o-v*54; return frame(o,n,(0,-1,0))
TT=top_pocket()
def pan1():
    s=dome(0,T1,XJ,ZD+.5); B0=dome_solid(0); c=rect2(116,112,9)
    for M in(TT,Mir('y')@TT@Mir('x')):
        s=diff(s,tf(ext(c,140,0),M)); s=union(s,tf(diff(ext(c.offset(1),140,-1),ext(c,141,0)),M)^B0)
        s=diff(s,tf(cyl(90,20,-10),M))
    return P(s.simplify(.13),'paint_body')
F.add(3,pan1(),ex=(-110,0,390))
# ════════ каркас ════════
SC=lambda pts,t,r,side: CrossSection([p for p in sec_bent(pts,t,r,side).polys],FillRule.EvenOdd).simplify(.16)      # гнутое сечение без лишних точек на гибах
def vb(path,pts,side=-1,t=2.0,r=2.5):
    """стойка в плоскости кормы/борта: path — точки (x,z) сверху вниз; сечение pts=(вбок +x, наружу)"""
    return bar(SC(pts,t,r,side),[(x,z,0) for x,z in path],up=(0,0,1),mat=FR,low=False).bodies[0][0]
def hb(x0,x1,z,pts,side=-1,t=2.0,r=2.5):
    """пояс вдоль +x на высоте z: сечение pts=(вверх, наружу)"""
    return bar(SC(pts,t,r,side),[(x0,z,0),(x1,z,0)],up=(0,0,1),mat=FR,low=False).bodies[0][0]
CH=lambda h,d=39.0,o=1.05: [(0,-d),(0,-o),(h,-o),(h,-d)]                  # швеллер стенкой к обшивке
def ends(b,d0,d1,x0=None):
    """подогнать пояс к стойкам: полки до стенки угловой стойки (шов+d0), стенка пояса до её полки (шов+d1); x0=(полки,стенка) — у стойки люка"""
    Z=(400,2700); far=ext(side_of(d0,*Z),200,-150); web=ext(side_of(d1,*Z),12,-5.6); b=diff(b,far,web)
    if x0: b=diff(b,box(900,3000,200,at=(x0[0],1500,-150),a='hcl'),box(900,3000,12,at=(x0[1],1500,-5.6),a='hcl'))
    return b
# угловые стойки (6 правая, 7 левая)
HAT4=[(-12.5,-1.6),(-6,-1.6),(-6,-39),(34,-39),(34,-1.6),(52,-1.6)]
def post4():
    b=vb([(float(SS(z)),z) for z in zk(625,ZTOP-.05,75)[::-1]],[(-x,d) for x,d in HAT4[::-1]]); Z=zk(BZ[0]-8,BZ[1]+5); cut_=ext(C([(SS(z)-4,z) for z in Z]+[(100,Z[-1]),(100,Z[0])]),40,-BD-1.6); return diff(b,cut_)      # вырез под карман бампера
c4=P(WR(post4())); F.add(7,c4,ex=(0,0,0)); F.add(6,c4.mirror('y'))
# стойки люка (27 правая, 28 левая): полка за фальцем, ниже пола мельче (поперечина рамы)
ZF=870.0; Z15_TOP=676.2                                                # нижняя стойка стоит на нижнем поясе
def post16():
    q=yz1-430; f=lambda d: [(407+q,-14.05),(430+q,-14.05),(430+q,-d),(478+q,-d),(478+q,-1.05),(498+q,-1.05)]; u=vb([(0,hz1+5.8),(0,ZF)],f(39)); l=union(vb([(0,ZF+.01),(0,703.9)],[(407+q,-6.4),(478+q,-6.4),(478+q,-1.05),(498+q,-1.05)]),box(91,2,44,at=(407+q,702,-45.05),a='lll'),vb([(0,702.05),(0,Z15_TOP)],[(407+q,-28.6),(478+q,-28.6),(478+q,-41)])); return [diff(b,[cyl(9,60,-50).translate((y,z,0)) for y,z in BUC if abs(y-454-q)<20]) for b in(u,l,box(52,2,20,at=(454+q,ZF,-41),a='chl'))]
def gusset_cut():
    """прорези в стойке под косынки рис. 59 (они проходят сквозь её стенки и приварены)"""
    try: return [m.minkowski_sum(box(.3,.3,.3,a='ccc')) for k in(6,7,8,9) for _,_,m in placed(59,[k]) if m.bounding_box()[1]>0 and m.bounding_box()[0]<-5500]
    except Exception: return []
_gc=gusset_cut(); c16=[diff(RR(diff(b,box(30.5,101,14,at=(yz1+.2,629,-15),a='lll'))),_gc) for b in post16()]
post_=lambda L: asm(('Стойка',L[0],FR),('Стойка нижняя',L[1],FR,(0,0,-90)),('Заглушка торца',L[2],FR,(90,0,0))); F.add(28,post_(c16)); F.add(27,post_([b.mirror((0,1,0)) for b in c16]))          # окно в стенке — под кронштейн буксирной проушины рис. 59
# пояс подоконный (30)
Z18=hz1+6.0; H18=wz0-REC-1.5-Z18
b18=ends(hb(-1200,1200,Z18,CH(H18)),-8.2,-14.6); b18=diff(b18,ext(side_of(-8.2,400,2700).mirror((1,0)),200,-150),ext(side_of(-14.6,400,2700).mirror((1,0)),12,-5.6),[cyl(7,20,-10).translate((y,HZ,0)) for y in Hy])
b18=RR(b18)
# средние (21,22), уголки фонарей (23,24), нижние (25,26)
b13=ends(hb(300,1300,ZP,[(-31,-1.05),(-15,-1.05),(-15,-37),(15,-37),(15,-1.05),(31,-1.05)]),-8.2,-14.6,(yz1+50.2,yz1+68.4)); b13=RR(b13)
b14=ends(hb(300,1300,LAMP_Z0,[(17,-1.05),(0,-1.05),(0,-32)],1),-8.2,-14.6,(yz1+50.2,yz1+68.4)); b14=RR(b14)
Z15,H15=628.0,48.0
b15=ends(hb(300,1300,Z15,CH(H15,54,28.55)),-8.2,-14.6,(yz1-25,yz1-25)); b15=diff(b15,[cyl(9,20,-38).translate((x,Z15+24,0)) for x in(yz1,yz1+32)]); b15=max(diff(RR(b15),_gc).decompose(),key=lambda q:q.volume())
# верхний профиль (44)
b30=hb(-YE,YE,ZTOP,CH(HT,33.5,2.1)); b30=RR(b30); b30=diff(b30,[tf(ext(rect2(120,116,10),200,-2.2),M) for M in(TT,Mir('y')@TT@Mir('x'))])      # вырезы под гнёзда верхних фонарей
# боковые стойки (8,9) и дуга (4)
HAT5=[(-33,-1.05),(-16,-1.05),(-16,-39),(16,-39),(16,-1.05),(33,-1.05)]
def post5(z0=398):
    b=vb([(XS,2636),(XS,z0)],[(a,-1.5 if d>-2 else d) for a,d in HAT5]); return diff(b,[cyl(9,12,-46).translate((XS,z,0)) for z in(2320,1240)])      # отверстия в стенке — как на чертеже
_in5=lambda p: P(p.bodies[0][0]-dome_solid(LINING_OFF-.1).trim_by_plane((0,0,1),2613.6))      # верх стойки не проходит сквозь внутреннюю панель купола
c5=_in5(P(SL(post5()))); F.add(9,_in5(P(SL(post5(512))))); F.add(8,c5.mirror('y'))
def arc2():
    c=max(dome_solid(0).transform(A([[0,1,0,0],[0,0,1,0],[1,0,0,0]],float)).slice(XS).to_polygons(),key=len); c=A(c,float); c=c[c[:,1]>2600]; c=c[np.argsort(np.arctan2(c[:,1]-2300,c[:,0]))]; l=np.r_[0,np.cumsum(np.linalg.norm(np.diff(c,axis=0),axis=1))]; t=np.arange(0,l[-1],2.0); c=np.stack([np.interp(t,l,c[:,k]) for k in(0,1)],1); c=c[c[:,1]>=2636.6]; v=np.r_[0,np.cumsum(1+9*np.abs(np.gradient(np.unwrap(np.arctan2(*np.gradient(c,axis=0).T)))[1:]/2*57.3))]; m=np.interp(np.linspace(0,v[-1],91),v,np.arange(len(c))).round().astype(int); L_=c[m]; d=np.gradient(L_,axis=0); n=np.stack([d[:,1],-d[:,0]],1); n*=np.sign((n*(L_-[0,1500])).sum(1))[:,None]
    n/=np.linalg.norm(n,axis=1,keepdims=True); k=np.clip((L_[:,1]-2700)/150,0,1)*DDR/(XF-XCR); N=np.stack([-k*n[:,1],n[:,0],n[:,1]],1); N/=np.linalg.norm(N,axis=1,keepdims=True); Pp=np.stack([0*L_[:,0]+XS,L_[:,0],L_[:,1]],1); return rail(Pp,N,CrossSection([p[:,::-1] for p in sec_bent([(a,d if d>-9 else -37.0) for a,d in HAT5],2.0,2.5,-1).polys],FillRule.EvenOdd),b=(1,0,0))
try: _HA=[(T[:3,3],float(ports(55)['проход дуга задка'].get('D',24))) for T in port(55,'проход дуга задка',I())]
except (KeyError,FileNotFoundError,OSError): _HA=[(A([-5124.,g*637.,2842.]),24.) for g in(1,-1)]
F.add(4,P((arc2()^dome_solid(1.05)).simplify(.12)-union([tf(cyl(D_,60,-30,n=24),frame(p_,(1,0,0),(0,1,0))) for p_,D_ in _HA])),ex=(0,0,0))      # отверстия под жгуты крыши — рис. 55      # полки прижаты к изнанке купола
# боковые пояса вокруг угла: подоконный (14 ×2), средний (15,16), нижний (17,18), верхний (45,46)
def ring(z,h,d=39.0,rear=True,o=1.05):
    """пояс в развёртке угла: от боковой стойки вокруг угла до угловой стойки (rear=False — до торца верхнего профиля |Y|=YE)"""
    s0=XF-XS; e=lambda q,z: float(SS(z))-q if rear else float(LS(YE+.6,z)); b=hb(s0,1000,z,CH(h,d,o)); Z=zk(z-40,z+h+40,40); area=lambda q: C([(e(q,v),v) for v in Z]+[(1300,z+h+40),(1300,z-40)])
    b=diff(b,ext(area(37.4),90,-70),box(18.2,h+80,90,at=(s0-1,z-40,-70),a='lll')); return diff(b,box(34.4,h+80,9+o-1.05,at=(s0-1,z-40,-4.55-o),a='lll'),*([ext(area(52.6),9+o,-4.55-o)] if rear else []))
W_=lambda b: P(WR(P(diff(b,ext(C([(-9,300)]+[(a,b+2.) for a,b in EDG[1:]]+[(float(SS(602)),604),(float(SS(602)),300)]),90,-80)))).bodies[0][0])        # низ пояса подрезан по кромке угловой панели
B9=W_(ring(Z18,H18)); B10=W_(ring(878,26,34)); B11=W_(diff(ring(Z15,H15,39,True,14.3),[cyl(18,60,-50).translate((XF-x,z,0)) for x,z in BUM])); B31=W_(ring(ZTOP,HT,33.5,False))      # 45,46: вровень с профилем 30, за швом купола

F.add(14,B9); F.add(14,B9.mirror('y')); F.add(16,B10); F.add(15,B10.mirror('y')); F.add(18,B11); F.add(17,B11.mirror('y')); F.add(45,B31); F.add(46,B31.mirror('y'))
# ════════ окно: одно уплотнение на два стекла, средник из профиля с двумя резинками ════════
WD=-8.0                                                                  # окно утоплено на глубину подштамповки
G=glazing(W0,tp=1.0,tg=5.0,kind='H',face='out')                          # стекло: z=-3…+2 от листа
g0=G['glass'].tf(Tr(0,0,WD)); xg=4.4
gl=RR(P(g0.bodies[0][0]^ext(rect2(1300,1200,0,(xg+650,(wz0+wz1)/2)),60,-40),'glass')); F.add(40,gl,ex=(-5440,0,1700)); F.add(39,gl.mirror('y'),ex=(-4900,0,1290))
F.add(36,RR(G['seal'].tf(Tr(0,0,WD))),ex=(-5460,0,1280)); F.add(37,RR(G['lock'].tf(Tr(0,0,WD))),ex=(-5560,0,1280)); F.skip(38,'ALT',of=37)
za,zb=wz0+17.6,wz1-17.6; zc=WD-.5                                        # средник — между губами основного уплотнителя
u_=SH._pU(5.0,9.0,3.2,2.2)[0]                                            # П-резинка на вертикальной кромке стекла
us=bar(u_,[(xg,za,zc-2.5),(xg,zb,zc-2.5)],up=(0,0,1),mat='rubber',low=False); usL=RR(P(us.bodies[0][0],'rubber')); F.add(41,usL,ex=(-5350,0,1570)); F.add(41,usL.mirror('y'),ex=(-5090,0,1450))
pr=rect2(2.0,13.0)+rect2(26,1.5,.7,(0,5.75))+rect2(26,1.5,.7,(0,-5.75))          # двутавр с губками
for x,y in((12.4,4.75),(-12.4,4.75),(12.4,-4.75),(-12.4,-4.75)): pr=pr+rect2(1.2,1.4,.3,(x,y))
mid=bar(pr,[(0,za,zc),(0,zb,zc)],up=(0,0,1),mat='alu',low=False); F.add(42,RR(P(mid.bodies[0][0],'alu')),ex=(-5230,0,1510))
# ════════ внутренние панели: обшивка на глубине 42 ════════
OI,TI=-LINING_OFF+.3,1.0
def frame_ring(cs,h,t=TI,out=True): o=cs.offset(t,JoinType.Round,2,40) if out else cs; i=cs if out else cs.offset(-t,JoinType.Round,2,40); return ext(o-i,h)
W11=W0.offset(11,JoinType.Round,2,48); ZI0,ZI1=Z18+26,2626.0
def pan10():
    Z=zk(ZI0,ZI1); r=[(YA(1.5,z),z) for z in Z]; cs=C(r+[(-x,z) for x,z in r[::-1]]); s=sheet_(cs-W11,TI,OI-TI); s=union(s,frame_ring(W11,23.2).translate((0,0,OI-.2)))      # лицо и отбортовка к уплотнителю
    s=union(s,ext(cs-C([(-1200,ZI0+TI),(1200,ZI0+TI),(1200,2700),(-1200,2700)]),8,OI-TI-8)); return s
F.add(10,P(RR(pan10()),IN),ex=(2130,0,-200))
# средние внутренние (12 правая, 13 левая): отбортовка у люка, окно к фонарям, у левой ещё ниша с защёлкой
def pan13(left):
    x0=yz1-3.6; cs=half(x0,FLOOR_Z+3,ZI0-.6,1.5); w=rect2(420,150,8,(882,993)); cs2=cs-w
    if left: n=rect2(170,112,9,(770,1560)); cs2=cs2-n
    ear=poly2([(x0+2,Z18+26),(x0-66,Z18+14),(x0-66,Z18-2),(x0+2,Z18-36)],3); s=union(sheet_(cs2+ear,TI,OI-TI),box(TI,ZI0-.6-FLOOR_Z-3-80,24,at=(x0,FLOOR_Z+3,OI-.2),a='lll'),frame_ring(w,5,TI,False).translate((0,0,OI-.2)))
    s=diff(s,[cyl(5,30,OI-20).translate((x,z,0)) for x,z in((yz1+40,1200),(yz1+40,1500),(1050,1300))])
    if left: s=union(s,frame_ring(n,36,TI,False).translate((0,0,OI-36.2)),ext(n.offset(12)-n,TI,OI-TI-36+35),ext(rect2(14,22,3,(692,1560)),3,OI-34),diff(cyl(9,7,OI-41),cyl(5,20,OI-60)).translate((692,1560,0)))
    return s
def scr_(p):
    """отверстия Ø3,6 под саморезы плинтусов пола — по порту рис. 60"""
    try: T=[t for t in port(60,'саморезы стен',F.base) if t[0,3]<XF-1]
    except Exception: T=[]
    return Part([(diff(b,[tf(cyl(3.6 if m!=IN else 4.3,40,-34),t) for t in T]) if T else b,m) for b,m in p.bodies])
F.add(13,scr_(P(RR(pan13(True)),IN)),ex=(790,0,30)); F.add(12,scr_(P(RR(pan13(False)),IN).mirror('y')),ex=(800,0,80))
# боковые внутренние (19 правая, 20 левая) — вокруг угла
def pan20():
    z0,z1=FLOOR_Z+3,ZI1; Z=zk(z0,z1,150); r=[(float(SS(z))-2,z) for z in Z]; cs=C([(7,z0)]+r+[(7,z1)]); s=sheet_(cs,TI,OI-TI); zt=z1-TI; e=float(SS(zt))-2; s=union(s,ext(C([(7,zt),(e,zt),(e,z1),(7,z1)]),9,OI-TI-9)); return diff(s,cyl(6,30,OI-20).translate((210,1090,0)))
i20=P(WR(P(pan20(),IN)).bodies[0][0],IN); 
def trim70():
    """саморезы 70.024 левой обивки у задней стойки: рамки по готовому рис. 70 (+Z — от головки в салон)"""
    try: T=[t for _,t,m in placed(70,[24]) if m.bounding_box()[3]<XF+30 and m.bounding_box()[1]>0 and m.bounding_box()[0]<-5040]
    except Exception: T=[]
    return T
T70=trim70(); i20L=diff(i20.bodies[0][0],[tf(cyl(3.6,40,-34,n=14),t) for t in T70]) if T70 else i20.bodies[0][0]
tp19=WR(P(sheet_(C([(-3.2,2577.),(7.2,2577.),(7.2,ZI1),(-8.1,ZI1),(-8.1,2598.),(-3.2,2598.)]),TI,OI-TI),IN)).bodies[0][0]      # клапан панелей 19 и 20 над задней стойкой боковины — до обшивки проёма 67.023 и пояса 66.106: в щель был виден стык наружных листов
F.add(20,scr_(P(union(i20L,tp19),IN)),ex=(0,-660,20)); F.add(19,scr_(P(union(i20.bodies[0][0],tp19),IN).mirror('y')),ex=(0,680,50))
# верхняя внутренняя «полумесяц»
def lin5():
    """внутренняя панель купола: у бортов кромка доведена до крыши (X=−5040) и до верха боковых панелей 19, 20 — раньше там оставались щели 22 и 6 мм, видна изнанка"""
    s=dome(LINING_OFF,TI,XF-22,ZI1-6.4); q=dome(LINING_OFF,TI,-5040.3,ZI1-12.1); f=q^box(24,3000,400,at=(XF-22.5,0,2700),a='lcc')-box(60,2*953.6,500,at=(XF-30,0,2700),a='lcc'); l=(q^box(440,3000,7.2,at=(-5440,0,ZI1-12.4),a='lcl'))-box(440,2*940,40,at=(-5440,0,2616),a='lcc')
    n=[i20.bodies[0][0],i20.mirror('y').bodies[0][0],RR(pan10())]; return max(diff(union(s,f,l),[m.translate((0,0,d)) for m in n for d in(0,.12)]).decompose(),key=lambda m:m.volume())
F.add(5,P(lin5().simplify(.16),IN),ex=(380,0,-80))
# ════════ косынки проёма люка ════════
gus=ext(poly2([(0,0),(64,0),(64,8),(8,74),(0,74)],2),2.0)                 # катеты: 64 вдоль пояса к середине люка, 74 вниз по стойке
def gus_at(s):
    """угол проёма (стойка × пояс) на глубине 33: x — к середине люка, y — вниз"""
    x,z=yz1-3.9,Z18-.1; p,_=rear_pt(s*x,z,33.0); q,_=rear_pt(s*x,z-74,33.0); r,_=rear_pt(s*(x-64),z,33.0); y=unit(q-p); ex_=unit(r-p); n=np.cross(ex_,y); return frame(p,n,ex_)
F.add(29,P(gus),[gus_at(1),gus_at(-1)],ex=(-90,0,0))
# ════════ каркас в сборе (строка 2): порог люка, приварные гайки, стойки торцов бампера, сварные швы ════════
SX,SZ,LKY=-5665.5,870.0,-20.0                                            # ось винтов упора замка люка, низ порога, |Y| замка
def sill():
    b=hb(-yz1+2.6,yz1-2.6,SZ,[(28,-13),(0,-13),(0,-41)],1); return diff(b,[box(60,60,60,at=(sg*(yz1-23.4),SZ+2.05,-41.5),a=('l' if sg>0 else 'h')+'ll') for sg in(1,-1)],[box(60,20,30,at=(sg*(yz1-23.4),SZ-5,-16.5),a=('l' if sg>0 else 'h')+'ll') for sg in(1,-1)])
sl=RR(sill()); sl=diff(sl,[cyl(5.6,20,-10).translate((SX,LKY+y,SZ)) for y in(33,-33)])
wn6=fast.nut(6,kind='weld').proxy; wn5=diff(box(10,14,2.7,at=(0,0,-2.7),a='ccl'),cyl(4.4,9,-5,n=16)); nut_h=[tf(wn6,rf(y,HZ,3.05)@Rx(180)) for y in Hy]; nuts=[tf(wn5,Tr(SX,LKY+y,SZ+.05)) for y in(33,-33)]
def bpost():
    """стойка крепления торца бампера: шляпа между нижним и средним боковыми поясами; дно — под шайбами болтов М8 (|Y|=1209…1211), полки лежат на углублении панели"""
    x=BUM[0][0]; z0,z1=Z15+H15+.3,877.7; h=z1-z0; bx=lambda x0,x1,y0,y1: box(x1-x0,y1-y0,h,at=(x+x0,y0,z0),a='lll'); hat_=union(bx(-19,19,1209.15,1211.15),bx(-19,-17,1210,1245),bx(17,19,1210,1245))^BODY(BD+1.12); fl=SHELL(BD+1.12,2.0)^union(bx(-31,-17.5,1190,1260),bx(17.5,31,1190,1260))
    return diff(union(hat_,fl),[tf(cyl(9,90,-30),frame((px,1209,pz),(0,1,0))) for px,pz in BUM])
lb=bpost()
def welds():
    """угловые швы по полкам поясов у стенок стоек (левая сторона, развёртка кормы): пояс → его швы"""
    o={k:[] for k in('18','13','14','15','30')}; tri=lambda x,z,sx,sz,z0=-36,z1=-6: ext(poly2([(x,z-.2*sz),(x+3*sx,z-.2*sz),(x,z+3*sz)]),z1-z0,z0)
    xi=lambda z: float(YA(-8.2,z))
    o['18']+=[tri(xi(Z18+H18),Z18+H18,-1,1),ext(poly2([(yz1+50.1,Z18+.2),(yz1+53.1,Z18+.2),(yz1+50.1,Z18-3)]),30,-36)]
    for k,zt,zb,zd in(('13',ZP+17,ZP-17,-34),('14',LAMP_Z0+2,LAMP_Z0,-30),('15',Z15+H15,Z15,-52)): o[k]+=[tri(xi(zt),zt,-1,1,zd,-31 if k=='15' else -6),tri(xi(zb),zb,-1,-1,zd,-31 if k=='15' else -6)]
    o['30']+=[ext(rect2(4,HT-6,.8,(YE+.3,ZTOP+HT/2)),1.4,-4.4),box(1.6,4.3,30,at=(YE-.6,ZTOP+1.8,-36),a='lll')]      # угол: профиль 30 — пояс 31
    for k,zt,zb,zd in(('13',ZP+17,ZP-17,-34),('14',LAMP_Z0+2,LAMP_Z0,-21)): o[k]+=[tri(yz1+50.1,zt,1,1,zd),tri(yz1+50.1,zb,1,-1,zd)]
    return {k:[RR(b) for b in v] for k,v in o.items()}
MY=lambda b: b.mirror((0,1,0)); w_=welds(); wb=lambda b,k,both=False: union(b,w_[k],*([MY(x) for x in w_[k]] if both else []))
F.add(30,asm(('Пояс',wb(b18,'18',True),FR),('Гайка приварная М6',nut_h,'zinc',(70,0,0))))
for k,b,l,r in(('13',b13,22,21),('14',b14,24,23),('15',b15,26,25)): b=wb(b,k); F.add(l,P(b)); F.add(r,P(MY(b)))
F.add(44,P(wb(b30,'30',True)))
F.add(2,asm(('Порог люка',sl,FR),('Гайка приварная М5',nuts,'zinc',(0,0,-60)),('Стойка торца бампера',[lb,MY(lb)],FR,lambda c:(0,70*np.sign(c[1]),0))))
F.skip(1,'ASM',of=[2,3,5,10,11,12,13,19,20,31,32,33,34,35,43])
# ════════ посадочные места ════════
RP=dict(top=1285.0,sh=1219.0,bot=975.0,D=16.5,d0=1.5,w1=530.0,w2=350.0,w3=270.0,lz=1251.0,ly=56.0)      # углубление под номер в крышке люка (строит рис. 73): верх, плечи, низ, глубина вверху, ширины; фонари номера
_d=RP['d0']+RP['D']*(RP['lz']-RP['bot'])/(RP['top']-RP['bot']); _a=math.degrees(math.atan(RP['D']/(RP['top']-RP['bot'])))
F.port('фонарь',[rf(sg*y,LZ,LD) for sg in(1,-1) for y in LY_],'задние фонари Ø105 на дне кармана панелей 20/22; по чертежу стоят В РЯД: левые наружный (указатель поворота), средний (габарит), внутренний (стоп), затем правые так же; +Z назад, +Y вверх',d=90)
FOGZ,FOG,REV=796.0,800.0,950.0                                           # фонари на верхней полосе заднего бампера (стр. 4)
def onb(y,z): d=14.0; n=np.cross((0,0,1),A([bface(y+d,z)-bface(y-d,z),2*d,0])); n=unit(n)*(1 if n[0]<0 else -1); return frame((bface(y,z)-.05,y,z),n,(0,-1,0))
P59=ports(59) if (Path(core.__file__).parent/'out'/'fig59.pkl').exists() else {}; nb59=lambda k,y: P59[k]['T'] if k in P59 else [onb(sg*y,FOGZ) for sg in(1,-1)]      # дно ниш бампера рис. 59
F.port('противотуманный',nb59('противотуманный',FOG),'фонарь 2452.3716 (130×70) на дне ниши верхнего пояса заднего бампера (рис. 59); левый, правый; +Y вверх',d=6)
F.port('задний ход',nb59('задний ход',REV),'фонарь заднего хода ФП117 Ø105 в той же нише бампера рядом с противотуманным; левый, правый; +Y вверх',d=6)
F.port('габарит верхний',[TT,Mir('y')@TT@Mir('x')],'верхние задние габаритные фонари ФП116 Ø105 в гнёздах панели 1; левый, правый; +Y вверх',d=90)
F.port('габарит боковой',[frame(side_pt(MK[0],MK[1],sg,-1.25)[0],side_pt(MK[0],MK[1],sg)[1],(-sg,0,0)) for sg in(1,-1)],'задний боковой маркерный фонарь 43.3731 на панелях 7/29; винты ±48 по X; рамка на 1,25 мм снаружи панели — под прокладку фонаря; левый, правый; +Y вверх',d=5.2)
F.port('номерной знак',[rf(sg*RP['ly'],RP['lz'],_d)@Rx(-_a) for sg in(1,-1)],'фонари номера 15.3717 на дне углубления крышки люка (рис. 73), под облицовкой 6; свет вниз (−Y); левый, правый',**{k:v for k,v in RP.items()})
F.port('люк',rf(0,(hz0+hz1)/2),'середина проёма люка на наружной поверхности; фальц под крышку глубиной 13 с полкой 15 внутрь проёма, порог снизу Z=870…898',w=yz1*2,h=hz1-hz0,HY=HYC,HZ=HZ,HL=hz1-40)
F.port('люк болты',[rf(y,HZ) for y in Hy],'болты М6 петель люка в приварные гайки подоконного пояса',d=6,P=1.0)
F.port('люк упор',[Tr(SX,LKY+y,SZ+2.1) for y in(33,-33)],'винты М5 упора замка люка в порог (сверху вниз)',d=5,P=.8)
F.port('бампер болты',[f_ for sg in(1,-1) for f_ in([frame(side_pt(x,z,sg,BD)[0],side_pt(x,z,sg)[1],(-sg,0,0)) for x,z in BUM]+[rf(sg*y,z,22) for y,z in BUC])],'болты М8 заднего бампера: два в торце через углубление панелей 7/29 и стойку каркаса (дно на глубине 41), один сзади в заднюю поперечину рамы; левые, правые',d=9)
F.port('проводка',[r_ for sg in(1,-1) for r_ in(frame(rear_pt(sg*900,1040,LINING_OFF+2)[0],(1,0,0),(0,1,0)),frame((dome_x(sg*850,2690,32),sg*850,2690),(1,0,0),(0,1,0)))]+[frame(rear_pt(-300,Z18+30,LINING_OFF)[0],(1,0,0),(0,1,0))],'вводы жгута: левый — к нижним фонарям, к верхнему габариту; правый — так же; к фонарям номера у петли люка; +Z в салон, +Y вверх')
F.port('стык крыши',frame((XJ,0,float(roof_pt(XF-50,0)[0][2])),(1,0,0),(0,1,0)),'передний торец купола задка (панель 1, дуга 2): сюда приходит панель крыши 16 рис. 74')
F.port('стык боковины',[frame((XF,sg*side_y(Z_MOULD[0]),Z_MOULD[0]),(1,0,0),(0,1,0)) for sg in(1,-1)],'вертикальный стык с боковинами; стойки задка 5 стоят по X=%.0f'%XS)
F.port('косынка лонжерона',[rf(sg*(yz1+24),795,14)@Rx(180) for sg in(1,-1)],'стойка люка 16 (прорези под косынки): сюда приходят косынки крепления задка к лонжеронам (рис. 59)')
F.notes+=['Рис. 72: кромка внутренней панели купола (поз. 5) у бортов доведена до крыши X=−5040 и до верха боковых панелей 19, 20 — допущение: на чертеже форма кромки не видна']
F.notes+=['Нижний пояс каркаса задка поднят на Z 628…676: низ заднего бампера по фотографии на Z≈622, из-под него каркас не виден']
F.notes+=['Шов угловых панелей 7/29: до окна |Y|=1116 (photo_rear_left.jpg — 1106), выше идёт вдоль кромки окна, как на чертеже; ступеньки у подоконника больше нет',
 'Верх задка (панель 1) построен по силуэтам трёх фотографий и чертежу: задняя стенка с прямой верхней кромкой Z≈2745, скругление R 80, от неё ровный скат к дуге крыши у X=−5160; невязка 3 мм. Прежний круглый купол layout.py был выше фотографии на 45…75 мм. На борту и сзади купол доходит до Z=2616',
 'Окно: наружная кромка по layout.py (|Y| 1105 внизу, 1040 вверху — видимый край резинки), кромка листа на 9 мм внутри',
 'На photo_rear_right_side.jpg весь угол задка на 35…50 мм дальше назад, чем в layout.py (сравнение силуэта на 17 высотах); оставлено по layout.py',
 'Средние болты заднего бампера (рис. 59, |Y|=437) держит задняя поперечина рамы; прежние кронштейны под порогом люка убраны. Ниже Z 703 стойка люка и нижний пояс уведены вперёд до X ≥ −5650 — место под завал бампера',
 'Стык задка с крышей принят по чертежам рис. 72 и 74 у X=−5040 (купол задка — одна панель 1)',
 'Порог люка с приварными гайками, и стойки крепления торцов бампера входят в каркас задка (строка 2), отдельных строк не имеют; сварные швы — в своих поясах','Панели фонарей 20/22 чёрные — по фотографиям этой машины; фонари прямоугольные, по три в ряд, как на фотографиях; на чертеже они круглые, круглые отверстия Ø90 под ними остались','Жабры угловых панелей: пять, шаг 129, высота 108, передний край в 66 мм от стыка — по photo_rear_right_side.jpg (на чертеже показаны четыре-пять); нижняя кромка угловой панели поднята, на правом борту у аварийной двери — стопа до порога, на левом её нет: по фотографиям','Боковой маркерный фонарь: X −5247, Z 712 — вплотную к бамперу с зазором 30 мм, как на фотографии']
F.notes+=['Рис. 72: под шов купола с панелью окна (Z 2616) у верхних фонарей подложена такая же подсечённая кромка, как посередине, а боковые внутренние панели (поз. 12, правая и левая) вверху доведены вперёд за стойку боковины: иначе сквозь щели видно улицу. На чертеже этих кромок нет, это допущение']
F.view=dict(dir='-141.5,15',ex=1.0)
F.save()
