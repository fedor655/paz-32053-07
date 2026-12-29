"""Рис. 6 — выпускной коллектор Д-245.9, турбокомпрессор ТКР-6 (улитки, колёса, вал, подшипник), маслопровод подвода и слив масла в картер.
Узел стоит на ПРАВОЙ стенке головки. Свои оси рисунка — оси двигателя, повёрнутые на 180° вокруг вертикали: x назад, y вправо (наружу от двигателя), z вверх.
Компрессор смотрит входом вперёд (−x), турбина выходом назад (+x), ось ротора вдоль x."""
import sys,os; sys.path.insert(0,os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from registry import *; import core
from rot import *; import hyd; from hyd import clamp_worm,rad_hose
from layout import *; from sdf import *
F=Fig(6); F.base=ENGINE@Rz(180)
Yf=lambda x,y,z: frame((x,y,z),(0,1,0),(1,0,0))        # рамка +Z наружу, +X назад (второй координатой — вниз)
Xp=lambda x,y,z: frame((x,y,z),(1,0,0),(0,1,0)); Xm=lambda x,y,z: frame((x,y,z),(-1,0,0),(0,-1,0))
PE=port(3,'коллектор выпускной',F.base); PB=port(3,'коллектор выпускной болты',F.base); YH=PE[0][1,3]; ZE=PE[0][2,3]; XE=PE[0][0,3]
B=[p[:3,3] for p in PB]; TG=1.2; Y0=YH+TG                                    # плоскость фланцев коллектора
# ═════ положение ТКР ═════
XF=-10.; AY,AZ=290.,480.; LY_,LZ=178.,398.; YO=220.; TF=12.; VT=-82.            # плоскость турбины x, ось ротора (y,z), ось магистрали коллектора, плоскость выходного фланца, толщина фланца ТКР, смещение входа улитки по z
BF=[(sx*46.,sz*31.) for sx in(1,-1) for sz in(1,-1)]; ZO=AZ+VT
# ═════ прокладки 22, 23 и фланцы коллектора ═════
def endpl(i): b=[(B[k][0]-(XE if i==0 else -XE),B[k][2]-ZE) for k in(2*i,2*i+1)]; m=np.sign(b[0][0]*b[0][1]); return CrossSection.batch_hull([circ2(16 if m*qx*qz>0 else 40,(qx*(42-(8 if m*qx*qz>0 else 20)),qz*(32-(8 if m*qx*qz>0 else 20)))) for qx in(1,-1) for qz in(1,-1)]),b
OV=slot2(38,23,90); MID=[(B[4][0],B[4][2]-ZE),(B[5][0],B[5][2]-ZE)]; midpl=CrossSection.batch_hull([circ2(29,MID[0]),circ2(29,MID[1]),circ2(58)])
def onY(cs): return cs.mirror((0,1))                                            # (x,z) → координаты рамки Yf (вторая ось вниз)
def gsk(cs): return Part(ext(onY(cs),TG-.1),'gasket')
e0,b0=endpl(0); e1,b1=endpl(1)
G22=gsk(e0-OV.offset(1.5)-circ2(13,b0[0])-circ2(13,b0[1])); G23=gsk(midpl-circ2(40)-circ2(13,MID[0])-circ2(13,MID[1]))
F.add(22,G22,[Yf(XE,YH+.05,ZE),frame((-XE,YH+TG-.05,ZE),(0,-1,0),(1,0,0))],ex=(0,-70,0)); F.add(23,G23,Yf(0,YH+.05,ZE),ex=(0,-70,0))
# ═════ коллектор 20 ═════
def manifold():
    P=[(-XE,Y0,ZE),(-XE,LY_,LZ),(XE,LY_,LZ),(XE,Y0,ZE)]; w=6.
    q=core.round_path(P,46); sl=np.r_[0,np.cumsum(np.linalg.norm(np.diff(q,axis=0),axis=1))]; u=np.clip((np.minimum(sl,sl[-1]-sl)-22)/55,0,1)      # у фланцев канал — овал 38×23 окна, дальше 48×32
    log=lambda a: ssweep(q,[(38+10*k+a,23+9*k+a,(23+9*k+a)/2-.1) for k in u],up=(0,0,1))
    fl=lambda cs,t: sprism(onY(cs),t,0,1.2)
    s=sunion(log(2*w),stube([(0,Y0,ZE),(0,LY_,LZ)],[37+2*w,40+2*w]),
        *[fl(e,14).tf(Yf(sx*XE,Y0,ZE)) for sx,e in((1,e0),(-1,e1))],fl(midpl,14).tf(Yf(0,Y0,ZE)),
        ssweep([(XF,LY_-6,LZ),(XF,YO,ZO)],[(62,58,24),(86,56,14)],up=(1,0,0)),sprism(rect2(122,92,14),16,-16,1.5).tf(Yf(XF,YO,ZO)),k=6)
    s=s.core(log(0),*[ssweep([(sx*XE,Y0-4,ZE),(sx*XE,Y0+4,ZE)],[(38,23,11.4)]*2,up=(0,0,1)) for sx in(1,-1)],stube([(0,Y0-3,ZE),(0,LY_,LZ)],[37,40]),ssweep([(XF,LY_-4,LZ),(XF,YO+4,ZO)],[(46,42,18),(70,40,8)],up=(1,0,0)))
    s=s.face(frame((0,Y0,0),(0,-1,0))).face(Yf(XF,YO,ZO),D=190).drill([Tr(0,Y0+14,0)@Tr(b[0],0,b[2])@Rx(-90) for b in B],13,14.5)
    s=s.tapped([Yf(XF+a,YO,ZO+b) for a,b in BF],10,1.5,18,name='выход'); s=s.cut(union([tf(cyl(26,13),frame((b[0],Y0+14,b[2]),(0,1,0))) for b in B])); return s.part('cast_iron',res=2.6,simplify=.12)
M20=manifold(); F.add(20,M20,ex=(0,0,0))
w25=Part(tube(24,13,3,c=.4),'zinc',kind='washer',h=3.,d=12)
F.bolt_up([frame((b[0],Y0+14,b[2]),(0,1,0),(1,0,0)) for b in B],0,top=[(25,w25),24],ex=(0,30,0))
g21=Part(ext(rect2(120,90,14)-rect2(73,43,8)-circ2(11,BF[0])-circ2(11,BF[1])-circ2(11,BF[2])-circ2(11,BF[3]),1.3)+ext(rect2(79,49,10)-rect2(73,43,8),1.5),'gasket'); F.add(21,g21,Yf(XF,YO+.05,ZO),ex=(0,115,0))
# ═════ турбокомпрессор 5 (в осях двигателя) ═════
c=np.array([0,AY,AZ]); YT=YO+1.6
def pts_spiral(x,a0,a1,rc0,rc1,n=25): A=np.radians(np.linspace(a0,a1,n)); R=np.linspace(rc0,rc1,n); return [(x,AY+r*math.cos(a),AZ+r*math.sin(a)) for a,r in zip(A,R)]
def meridian(R,r_in,r_h,H,b,back=2.5):
    """меридиональные обводы колеса: ступица и край лопаток, u=0 — вход, u=1 — наружный диаметр → (r,z)"""
    return (lambda u:(r_h+(R-r_h)*(1-math.cos(u*pi/2)),back+(H-back)*(1-math.sin(u*pi/2)))),(lambda u:(r_in+(R-r_in)*(1-math.cos(u*pi/2))**.9,back+b+(H-back-b)*(1-math.sin(u*pi/2))))
WC=(30.5,21.,7.,24.,3.4); WT=(30.,24.,8.,22.,7.); ZWC=4.6; ZWT=-7.                      # колесо компрессора и турбины; осевое положение тыльных плоскостей
def shroud(W,z0,gap): f=meridian(*W)[1]; return [(f(u)[0]+gap,z0+f(u)[1]+gap*.4) for u in np.linspace(1,0,9)]      # расточка корпуса эквидистантно лопаткам
XB=XF-30.; XC=XF-96.; XCO=XC-33.                                                   # задний торец корпуса турбины; плоскость диффузора/задней стенки компрессора; ось спирали компрессора
AXT=Tr(*c)@frame((0,0,0),(1,0,0),(0,1,0))                                         # локальная z = x двигателя вдоль ротора
WGA=(XF+27.,AY+6.,AZ-37.); WGS=(XF+42.,AY+19.)                                      # перепускной клапан: центр седла; ось рычага (x, y)
def turb_h():
    """корпус турбины: вход-фланец снизу-сбоку, спираль, выход вперёд с рёбрами и квадратным фланцем"""
    n=25; sp=pts_spiral(XF,-90,238,-VT,46,n)
    def slot_(x,y,z): a=(np.degrees(np.arctan2(z-AZ,y-AY))+90)%360; return np.maximum(np.abs(x-XF)-4.5,np.hypot(y-AY,z-AZ)-(-VT+(46+VT)*np.clip(a/328,0,1)))      # щель улитка — колесо: до оси спирали по всей окружности
    noz=sfunc(slot_,(XF-6,AY-90,AZ-90),(XF+6,AY+90,AZ+90)); d=np.r_[42,np.linspace(42,10,n)]; P=[(XF,YT+30,AZ+VT)]+sp; w=5.5
    s=sunion(stube(P,list(d+2*w)),ssweep([(XF,YT,ZO),(XF,AY-18,ZO)],[(82,54,14),(46+2*w,46+2*w,20)],up=(1,0,0)),sprism(rect2(118,88,13),TF,0,1.2).tf(frame((XF,YT,ZO),(0,1,0),(1,0,0))),
        srev([(0,XB),(56,XB),(56,XB+9),(62,XF-12),(62,XF+14),(47,XF+34),(40,XF+50),(40,XF+76),(0,XF+76)],r=1.5).tf(Tr(*c)@frame((0,0,0),(1,0,0),(0,1,0))),
        *[rib((XF+18,AY+52*math.cos(a),AZ+52*math.sin(a)),(XF+68,AY+38*math.cos(a),AZ+38*math.sin(a)),11,5,h1=8,up=(0,math.cos(a),math.sin(a))) for a in np.radians([-30,0,30,60,90,120,150,180])],
        scyl(48,42,0,4).tf(Xp(XF+12,AY+5,AZ-32)),scyl(21,44,0,2).tf(frame((WGS[0],WGS[1],AZ-40),(0,0,-1))),sprism(rect2(86,86,10),11,XF+66,1.2).tf(Tr(*c)@frame((0,0,0),(1,0,0),(0,1,0))),k=5)
    s=s.core(stube(P,list(d)),ssweep([(XF,YT-3,ZO),(XF,AY-14,ZO)],[(70,40,8),(42,42,20)],up=(1,0,0)),noz,srev([(0,XF-4.5),(40,XF-4.5),(40,XF+4.5),(30.9,XF+4.5)]+[q for q in shroud(WT,XF+ZWT,.8) if q[1]>XF+4.6]+[(24.8,XF+18),(29,XF+60),(29,XF+80),(0,XF+80)]).tf(Tr(*c)@frame((0,0,0),(1,0,0),(0,1,0))),srev([(0,XB-5),(37,XB-5),(37,XF-3),(0,XF-3)]).tf(Tr(*c)@frame((0,0,0),(1,0,0),(0,1,0))),scyl(28,26,0,3).tf(Xp(WGA[0],AY+5,AZ-32)))
    s=s.drill(Xp(WGA[0]+.2,WGA[1],WGA[2]),11,24).drill(frame((WGS[0],WGS[1],AZ-84),(0,0,-1)),11,46)
    s=s.face(frame((WGS[0],WGS[1],AZ-84),(0,0,-1)),D=26).face(frame((XF,YT,ZO),(0,-1,0)),D=150).face(Xp(XF+77,AY,AZ),D=130).face(Xm(XB,AY,AZ),D=124).drill([frame((XF+a,YT+TF,ZO+b),(0,1,0),(1,0,0)) for a,b in BF],11,TF+1).cut(union([tf(cyl(20,37.5,-.6),frame((XF+a,YT+TF,ZO+b),(0,1,0),(1,0,0))) for a,b in BF])).tapped([Xp(XF+77,AY+a,AZ+b) for a in(31,-31) for b in(31,-31)],10,1.5,11,name='выход',thread=False)
    s=s.cut(union([tf(cyl(6.05,7,XB-.5),AXT@Rz(a+30)@Tr(50.5,0,0)) for a in range(0,360,60)]+[tf(ext(slot2(28,15,0,(6.5,0)),12,2.5),Xp(*WGA)),cyl(15,14,AZ-43.8).translate((WGS[0]-1,WGS[1],0))]))
    return s.part('cast_iron',res=2.4,simplify=.12)
RCC=62.; SPC=[(XC-10.-q/2,AY+(45+q/2)*math.cos(a),AZ+(45+q/2)*math.sin(a)) for a,q in zip(np.radians(np.linspace(-325,0,25)),np.linspace(12,34,25))]      # спираль: сечение растёт вперёд и наружу от щели диффузора; впереди 10 мм стенки под глухие резьбы
def comp_h():
    """корпус компрессора: спираль, патрубок вверх, входной раструб назад, стяжные ушки"""
    n=25; d=np.r_[np.linspace(12,34,n),40,43]; Rc=RCC; sp=SPC; L=74.; P=sp+[(XCO,AY+Rc,AZ+.45*L),(XCO,AY+Rc,AZ+L)]; w=4.
    A=Tr(*c)@frame((0,0,0),(-1,0,0),(0,-1,0)); X=lambda x:-x
    s=sunion(stube(P,list(d+2*w)[:-1]+[51.6]),srev([(0,X(XC)),(66,X(XC)),(66,X(XC-9)),(58,X(XC-14)),(51,X(XC-37)),(47,X(XC-39)),(47,X(XC-45)),(39,X(XC-46.5)),(33.8,X(XC-55)),(33.8,X(XF-190)),(0,X(XF-190))],r=1.5).tf(A),
        *[sprism(slot2(26,17,0,(66,0)),10,X(XC),1).tf(A@Rz(a)) for a in range(50,410,60)],k=5)
    s=s.core(stube(P+[(XCO,AY+Rc,AZ+L+5)],list(d)+[43]),srev([(0,X(XC)+3.9),(54,X(XC)+3.9),(54,X(XC)+17.),(44,X(XC)+13),(41,X(XC)+10.9),(31.4,X(XC)+10.9)]+[q for q in shroud(WC,X(XC)+ZWC,.7) if q[1]>X(XC)+11]+[(21.7,X(XC)+31),(28,X(XC)+54),(28,X(XF-200)),(0,X(XF-200))]).tf(A),scyl(100,8,X(XC)-4).tf(A))
    s=s.face(Xp(XC,AY,AZ),D=170).face(frame((XCO,AY+Rc,AZ+L),(0,0,1)),D=62).face(Xm(XF-190,AY,AZ),D=75)
    s=s.tapped([frame(pt(A@Rz(a),(72,0,X(XC))),(1,0,0)) for a in range(50,410,60)],6,1.0,9.5,name='ушки',thread=False).cut(union(tf(tube(70,50,28),frame((XCO,AY+Rc,AZ+L-27.5),(0,0,1))),tf(tube(90,66,33),frame((XF-157.5,AY,AZ),(-1,0,0))))); return s.part('alu_cast',res=2.2,simplify=.1),(XCO,AY+Rc,AZ+L)
TH=turb_h(); CH,CO=comp_h()
XG=(XB+XC)/2; PADT=AZ+53.; PADB=AZ-53.; LUG=20.
def bear_h():
    """корпус подшипника: фланцы к улиткам, прилив подвода масла сверху, слива снизу"""
    s=sunion(srev([(0,XC),(69,XC),(69,XC+7),(44,XC+9),(34,XC+18),(30,XG),(33,XB-16),(46,XB-9),(56,XB-7),(56,XB),(36,XB),(36,XB+8),(0,XB+8)],r=1).tf(AXT),
        ssweep([(XG,AY,AZ),(XG,AY,PADT+4)],[(40,34,10),(58,26,10)],up=(0,1,0)),ssweep([(XG,AY,AZ),(XG,AY,PADB-4)],[(44,38,10),(58,30,10)],up=(0,1,0)),*[sprism(slot2(26,17,0,(66,0)),7,XC,1).tf(AXT@Rz(180-a)) for a in range(50,410,60)],k=5)
    s=s.core(srev([(0,XC-3),(13,XC-3),(13,XC+9),(24,XC+14),(24,XC+17),(11.6,XC+17),(11.6,XB-12),(22,XB-12),(22,XB-7),(9.5,XB-7),(9.5,XB+12),(0,XB+12)]).tf(AXT),stube([(XG,AY,AZ),(XG,AY,PADT+3)],[7,7]),ssweep([(XG,AY,AZ-14),(XG,AY,PADB-3)],[(30,16,7),(18,18,8.9)],up=(0,1,0)))
    s=s.cut(union([box(34,90,30,at=(XG,AY,z),a='ccl') for z in(PADT,PADB-30)])).tapped([Tr(XG,AY+q,PADT) for q in(LUG,-LUG)],8,1.25,15,name='подвод').tapped([Tr(XG,AY+q,PADB)@Rx(180) for q in(LUG,-LUG)],8,1.25,15,name='слив')
    s=s.drill([AXT@Tr(0,0,XC+7)@Rz(-a+180)@Tr(72,0,0) for a in range(50,410,60)],6.2,8,name='ушки').drill([AXT@Rz(a+30)@Tr(50.5,0,XB+1) for a in range(0,360,60)],7.2,9,name='турбина').cut(union([tf(rev([(0,XC-1),(26.3,XC-1),(26.3,XC+.1),(22.3,XC+5.1),(0,XC+5.1)]),AXT),tf(tube(130,87,4.2,XB-11.15),AXT),tf(tube(130,90,30,XB-41),AXT)]+[tf(cyl(14.5,12),AXT@Tr(0,0,XC+7)@Rz(-a+180)@Tr(72,0,0)) for a in range(50,410,60)])); return s.part('cast_iron',res=1.9,simplify=.1)
BH=bear_h()
def blades(n,hub,shr,th,t0=1.2,ph=0.):
    """лопатки: hub, shr — функции доли пути 0…1 → (r,z), th — угол закрутки"""
    U=np.linspace(0,1,9); o=[]
    for i in range(n):
        A=[];C=[]
        for u in U:
            ra,rb=[],[]
            for v in np.linspace(0,1,4):
                h,s=np.array(hub(u)),np.array(shr(u)); q=h*(1-v)+s*v+np.array([-1.,0])*(1-v)*.8; a=math.radians(th(u))+2*pi*(i+ph)/n; e=(t0*(1-.35*v))/2/max(q[0],3); ra.append((q[0]*math.cos(a-e),q[0]*math.sin(a-e),q[1])); rb.append((q[0]*math.cos(a+e),q[0]*math.sin(a+e),q[1]))
            A.append(ra);C.append(rb)
        o.append(core.skin2(A,C))
    return o
def wheel(R,r_in,r_h,H,b,n,tw,mat,split=False,back=2.5):
    """колесо: z=0 — тыльная плоскость диска, вход со стороны z=H"""
    hub,shr=meridian(R,r_in,r_h,H,b,back)
    body=rev([(0,0),(R-1,0),(R,.6)]+[hub(u) for u in np.linspace(1,0,9)]+[(r_h,H+3),(0,H+3)]); th=lambda u: -tw*(1-u)**1.6
    B_=blades(n,hub,shr,th)
    if split: g=lambda f:(lambda u:f(.38+.62*u)); B_+=blades(n,g(hub),g(shr),lambda u:th(.38+.62*u),ph=.5)
    return union([body]+B_)^cyl(2*R,H+4)
cw=wheel(*WC,6,58,'alu',True); tw_=wheel(*WT,11,-48,'steel_dark')
Acw=Tr(*c)@frame((0,0,0),(-1,0,0),(0,-1,0))@Tr(0,0,-XC+ZWC); Atw=AXT@Tr(0,0,XF+ZWT)
cw=cw-cyl(6.4,40,-2); shaft_=rev([(0,XC-33),(2.4,XC-33),(3.1,XC-32),(3.1,XC+9.3),(5.5,XC+9.3),(5.5,XC+17),(5.0,XC+18),(5.0,XB-13),(9.,XB-12.5),(9.,XF-6.5),(0,XF-6.5)])
tnut=fast.nut(6,1.0,kind='hex',mat='steel_dark')
bush=tube(23,10.1,XB-XC-30.5,XC+17.5)-tube(30,20.8,9,XG-4.5)-tf(cyl(5,40,-20),Tr(0,0,XG)@Rx(90))-tf(cyl(5,40,-20),Tr(0,0,XG)@Ry(90))
thr=tube(23,11.1,3.2,XC+10); sleeve_=tube(15,6.3,13,XC-3.9,c=.4)-tube(20,13.4,1.6,XC+1.5); ring_=tube(17.8,13.6,1.4,XC+1.6)
plate_=rev([(8,XC-3.8),(49.7,XC-3.8),(49.7,XC-.05),(26,XC-.05),(22,XC+5),(13,XC+5),(13,XC-.5),(8,XC-.5)]); shield=rev_sheet([(10.5,XF-9.5),(33,XF-9.5),(36,XB+9.2)],1.0)
# крепёж корпусов: 6 болтов М6 в глухие резьбы корпуса компрессора (под двумя — кронштейн исполнительного механизма), 6 болтов М6 с сухарями у турбины
AC=Tr(*c)@frame((0,0,0),(-1,0,0),(0,-1,0)); CAP=np.array([0,AY+48.,AZ-104.]); XCB=XC+7.; TBR=3.                                          # ось капсулы исполнительного механизма; плоскость кронштейна
sw6=fast.spring_washer(6,'N'); sw6d=fast.spring_washer(6,'N',mat='steel_dark'); bC=[];wC=[]
for a in range(50,410,60):
    br=a in(230,290); T=AXT@Tr(0,0,XCB+(TBR if br else 0))@Rz(-a+180)@Tr(72,0,0); wC.append(sw6.tf(T)); bC.append(fast.bolt(6,20 if br else 16,b=14).tf(T@Tr(0,0,sw6.info['h'])))
def clampseg(): return ext(sector2(118,-17,17,88),4,XB-11.05)-cyl(6.6,20,XB-16).translate((50.5,0,0))
sG=[];bT=[];wT=[]
for a in range(0,360,60): T=AXT@Rz(a+30); Tb=T@Tr(50.5,0,XB-11.1)@Rx(180); sG.append(tf(clampseg(),T)); wT.append(sw6d.tf(Tb)); bT.append(fast.bolt(6,16,b=12,mat='steel_dark').tf(Tb@Tr(0,0,sw6d.info['h'])))
# ── исполнительный механизм: капсула с мембраной и пружиной на кронштейне, тяга к рычагу перепускного клапана
KX=lambda x: Tr(x,CAP[1],CAP[2])@frame((0,0,0),(1,0,0),(0,1,0)); X1=XCB-46.
cupF=rev_sheet([(4.6,0),(20,0),(25,4),(25,19),(29,20)],1.2); cupR=rev_sheet([(29,22.4),(25,23.4),(25,41),(20,45),(5,45)],1.2)
memb=rev([(0,14.5),(14,14.5),(17,21.3),(28.9,21.3),(28.9,22.),(18,22.),(15.5,16),(0,16)]); mpl=rev([(0,16.1),(14,16.1),(14,17.6),(3.2,17.6),(3.2,19),(0,19)]); rodL=WGS[0]-X1
sprg=pipe([(8.5*math.cos(t),8.5*math.sin(t),18.9+5.0*t/(2*pi)) for t in np.linspace(0,2*pi*4.6,90)],1.8,0,r=0)
rod_=union(cyl(6,rodL-24-19.1,19.1),tf(ext(slot2(30,11),4,-2),frame((0,0,rodL-9.5),(0,1,0),(0,0,1))))-tf(cyl(6.2,30,-15),frame((0,0,rodL),(0,1,0)))
fork_=lambda t: tf(t,KX(X1))
PIN_Z=CAP[2]
stF=[fork_(tf(cyl(6,14,44),Tr(0,s_*17,0))) for s_ in(1,-1)]
def bracket_():
    """кронштейн исполнительного механизма: лист 3 мм под двумя болтами корпуса компрессора"""
    e=[tuple((inv(AXT)@np.r_[(AC@Rz(a)@Tr(72,0,0))[:3,3],1])[:2]) for a in(230,290)]; k=tuple((inv(AXT)@np.r_[CAP,1])[:2]); o=CrossSection.batch_hull([circ2(20,e[0]),circ2(20,e[1]),circ2(48,k)])-circ2(100)-circ2(6.6,e[0])-circ2(6.6,e[1])-circ2(12,k)
    for s_ in(1,-1): o=o-circ2(6.6,(k[0],k[1]+s_*17))
    return tf(ext(o,TBR-.3,XCB+.25),AXT)-BH.bodies[0][0]
nut6=[fast.nut(6,1.0).tf(KX(XCB+TBR+.05)@Tr(0,s_*17,0)) for s_ in(1,-1)]
VX=lambda z: Tr(WGS[0],WGS[1],z)                                                    # ось рычага клапана — вертикальная, снизу наружу
zL=PIN_Z-2.1; lev=tf(ext(CrossSection.batch_hull([circ2(15),circ2(13,(0,CAP[1]-WGS[1]))])-circ2(7.9)-circ2(6.1,(0,CAP[1]-WGS[1])),4.,-4.),Tr(WGS[0],WGS[1],zL)); lsh=cyl(7.9,AZ-39-(zL-6),zL-6).translate((WGS[0],WGS[1],0)); wbu=tf(tube(11,8.0,40,c=.3),Tr(WGS[0],WGS[1],AZ-84.5)); lpin=union(cyl(6,PIN_Z+5-(zL-4.6),zL-4.6),cyl(9,1.5,zL-6.1)).translate((WGS[0],CAP[1],0))
flp=union(tf(cyl(17,3,.35),Xp(*WGA)),tf(cyl(6,10,3.2),Xp(*WGA))); arm=union(tf(ext(slot2(np.hypot(WGS[1]-WGA[1],0)+11,11,0,((WGS[1]-WGA[1])/2,0)),4,4.),Xp(*WGA)@Tr(0,0,0)),cyl(11.5,8,AZ-41).translate((WGS[0]-1,WGS[1],0)))-tf(cyl(6.1,30,-5),Xp(*WGA))-cyl(8.0,40,AZ-60).translate((WGS[0],WGS[1],0))
# ── воздуховод от улитки компрессора к капсуле
A1=np.array([XC-61.,AY+RCC,AZ+20]); A2=np.array([X1-3.4,CAP[1],CAP[2]]); pth=round_path([A1-(4.2,0,0),A1+(-28,0,0),A1+(-34,8,-26),A2+(-32,14,24),A2+(-27,0,0),A2-(4.2,0,0)],[0,14,26,26,14,0]); hose_=pipe(pth,10,6.5,r=0)
def fit(A,back): return tf(union(hexp(14,6),cyl(6.4,16,-1),cyl(9,back,-back+.1))-cyl(4,60,-30),frame(A+(2,0,0),(-1,0,0)))
clh=[tf(tube(12.6,10.05,7,c=.3),frame(A_+(-6,0,0),(-1,0,0))) for A_ in(A1,A2)]; fA=[fit(A1,7.5),fit(A2,3.)]
bossd=tf(cyl(16,16.4,-16.45),frame(A1+(2,0,0),(-1,0,0)))-tf(cyl(9,60,-30),frame(A1,(-1,0,0)))
CHB=CH.bodies[0][0]; mask=stube(SPC+[(XCO,AY+RCC,AZ+60)],[float(q)+1 for q in np.r_[np.linspace(12,34,25),42]]).cast(res=2.4); ch2=union(CHB,bossd-mask)-tf(cyl(9.1,8,-7.9),frame(A1+(2,0,0),(-1,0,0)))
UL=np.array([-150.,70,-75]); D_=lambda x,y=0,z=0: tuple(UL+(x,y,z))
TKR=asm(('Корпус подшипника',BH),('Корпус турбины',TH,None,(200,0,0)),('Вал с колесом турбины',Part([(tf(shaft_,AXT),'steel_bright'),(tf(tw_,Atw),'steel_dark')]),None,(110,0,0)),('Теплоэкран',tf(shield,AXT),'steel',(45,0,0)),
    ('Втулка подшипника',tf(bush,AXT),'bronze',(-62,0,0)),('Подшипник упорный',tf(thr,AXT),'bronze',(-72,0,0)),('Кольцо маслоотражательное',tf(ring_,AXT),'steel_dark',(-82,0,0)),('Втулка распорная',tf(sleeve_,AXT),'steel_bright',(-95,0,0)),('Крышка маслоуплотнительная',tf(plate_,AXT),'alu',(-108,0,0)),
    ('Колесо компрессора',tf(cw,Acw),'alu',(-135,0,0)),('Гайка ротора',tnut.tf(Acw@Tr(0,0,27.1)),None,(-160,0,0)),('Корпус компрессора',ch2,'alu_cast',(-240,0,0)),
    ('Болт корпуса компрессора',bC,None,(45,0,0)),('Шайба пружинная компрессора',wC,None,(30,0,0)),('Сухарь крепления турбины',sG,'steel_dark',(-22,0,0)),('Болт корпуса турбины',bT,None,(-45,0,0)),('Шайба пружинная турбины',wT,None,(-33,0,0)),
    ('Исполнительный механизм › Кронштейн',bracket_(),'zinc',D_(40)),('Исполнительный механизм › Крышка капсулы',fork_(cupF),'zinc',D_(-60)),('Исполнительный механизм › Мембрана',fork_(memb),'rubber',D_(-45)),('Исполнительный механизм › Пружина',fork_(sprg),'spring',D_(-15)),
    ('Исполнительный механизм › Корпус капсулы',Part([(fork_(cupR),'zinc')]+[(b_-fork_(cyl(49,30,15)),'zinc') for b_ in stF]),None,D_(10)),('Исполнительный механизм › Тяга',Part([(fork_(mpl),'zinc'),(fork_(rod_),'zinc')]),None,D_(-30)),('Исполнительный механизм › Гайка',nut6,None,D_(60)),
    ('Воздуховод › Шланг',hose_,'hose',D_(-140,30,60)),('Воздуховод › Штуцер',fA,'brass',lambda c_:D_(-110) if c_[2]<AZ-40 else (-275,0,0)),('Воздуховод › Хомут',clh,'zinc',lambda c_:D_(-125) if c_[2]<AZ-40 else (-262,0,0)),
    ('Перепускной клапан › Клапан',flp,'steel_dark',(235,0,30)),('Перепускной клапан › Рычаг внутренний',arm,'steel_dark',(255,0,0)),('Перепускной клапан › Втулка',wbu,'bronze',(200,0,-60)),('Перепускной клапан › Ось с наружным рычагом',Part([(union(lev,lsh),'steel')]),None,(200,0,-110)),('Перепускной клапан › Палец тяги',lpin,'steel',(200,40,-135)))
F.add(5,TKR,ex=(-110,400,40))
F.bolt_up([frame((XF+a,YT+TF,ZO+b),(0,1,0),(1,0,0)) for a,b in BF],0,top=[(19,fast.bolt(10,28,1.5,b=22,mat='steel_dark'))],ex=(-110,455,40))
# ═════ подвод масла: прокладка 3, трубка 4 ═════
lugT=slot2(2*LUG+20,22,90); lens=CrossSection.batch_hull([circ2(20,(0,LUG)),circ2(20,(0,-LUG)),circ2(30)]); ztop=PADT+1.0+7
F.add(3,Part(ext(lens-circ2(9)-circ2(9,(0,LUG))-circ2(9,(0,-LUG)),1.),'gasket'),Tr(XG,AY,PADT+.02),ex=(-110,400,115))
BJ=port(2,'маслоподвод ткр',F.base)[0]; bj=BJ[:3,3]; XT4,YT4=-51.,212.; ZRUN=126.          # ось трубки у планки 7; высота прогона под маслозаливной горловиной
def feed():
    """трубка Ø10: фланец на корпусе подшипника, петля вверх, вниз между коллектором и турбокомпрессором мимо планки 7, U-компенсатор, прогон назад к бобышке блока, наконечник с болтом-штуцером"""
    x,y=XG,AY; xd=XG-13.; yb=bj[1]+8.6; ze=bj[2]+18.; P=[(x,y,PADT+1.1),(x,y,AZ+124),(xd,208,AZ+124),(xd,208,322),(XT4,YT4,225),(XT4,YT4,14),(XT4+34,YT4-4,14),(XT4+34,YT4-8,ZRUN),(bj[0],yb,ZRUN),(bj[0],yb,ze)]
    q=round_path(P,[0,24,24,46,46,16.9,16.9,18,18,0]); t=pipe(q,10,7,r=0); fl_=tf(ext(lens-circ2(10.1)-circ2(9,(0,LUG))-circ2(9,(0,-LUG)),7),Tr(x,y,PADT+1.04)); S=Tr(bj[0],yb,bj[2])
    eye=diff(union(tf(tube(24,14.4,14,1.6),BJ),tf(cyl(14,8.6,9.3),S)),tf(cyl(14.4,40,-10),BJ),tf(cyl(7,30),S)); weld=tf(torus(12,3,0),Tr(x,y,PADT+8.1))-fl_-tf(cyl(9.9,20,-10),Tr(x,y,PADT+8)); sl=tf(tube(13.4,10.05,9,c=.4),Tr(bj[0],yb,ze+.05))
    bolt_=diff(fast.bolt(14,24,1.5,b=12,S=19).bodies[0][0],cyl(6,28,-25),tf(cyl(4.5,40,-20),Tr(0,0,-7)@Rx(90))); T=BJ@Tr(0,0,17.1); sw=[tf(tube(20,14.3,1.5),BJ@Tr(0,0,z)) for z in(.05,15.6)]
    return asm(('Трубка',union(t,weld),'zinc'),('Фланец трубки',fl_,'zinc',(0,0,-35)),('Наконечник',eye,'zinc',(0,0,-45)),('Муфта наконечника',sl,'zinc',(0,0,-22)),('Болт-штуцер М14',tf(bolt_,T),'zinc',(0,75,-45)),('Шайба уплотнительная',sw,'copper',lambda c:(0,55 if c[1]>bj[1]+9 else -25,-45))),q
F4,pathF=feed(); F.add(4,F4,ex=(-110,400,170))
F.bolt_up([Tr(XG,AY+q,PADT+8.06) for q in(LUG,-LUG)],0,top=[2,1],ex=(-110,400,175))
# ═════ слив масла: прокладка 18, труба 16, рукав 15, хомуты 11, крышка 14, прокладка 13 ═════
TK=port(2,'маслослив ткр',F.base)[0]; tk=TK[:3,3]; TKB=port(2,'маслослив ткр болты',F.base); YC=tk[1]+1.; ZN=tk[2]; YN=YC+22.
F.add(18,Part(ext(lens-circ2(19)-circ2(9,(0,LUG))-circ2(9,(0,-LUG)),1.),'gasket'),Tr(XG,AY,PADB-1.02),ex=(-110,400,-5))
XN=tk[0]-52.; ZT_=ZN-15.                                                                       # конец патрубка крышки
def drain_():
    """труба слива: вниз мимо насоса гидроусилителя, под ним внутрь и назад к рукаву; фланец надет на трубу и приварен"""
    P=[(XG,AY,PADB-1.1),(XG,AY,235),(-160,AY-2,ZT_+14),(-160,YN,ZT_),(XN-22,YN,ZT_)]; q=round_path(P,[0,60,34,30,0]); fl_=tf(ext(lens-circ2(20.1)-circ2(9,(0,LUG))-circ2(9,(0,-LUG)),8),Tr(XG,AY,PADB-9.04)); K=frame((XN-26,YN,ZT_),(1,0,0))
    return asm(('Труба',union(pipe(q,20,16.4,r=0),tf(torus(21.5,3.4,0),Tr(XG,AY,PADB-9.4))-tf(cyl(18,20,-10),Tr(XG,AY,PADB-9))-fl_,tf(torus(19.2,1.6,0),K)-tf(cyl(18,20,-10),K)),'zinc'),('Фланец трубы',fl_,'zinc',(0,0,40)))
F.add(16,drain_(),ex=(-110,400,-70))
F.bolt_up([Tr(XG,AY+q,PADB-9.06)@Rx(180) for q in(LUG,-LUG)],0,top=[2,1],ex=(-110,400,-80))
hs=Part(tube(29,20.4,56,c=.6),'hose'); TH_=frame((XN-11-28,YN,ZT_),(1,0,0)); F.add(15,hs,TH_,ex=(-165,190,-60))
cl=clamp_worm(29.1,w=9,screw_a=0); F.add(11,cl,[TH_@Tr(0,0,z)@Rz(-60) for z in(9,47)],ex=[(-190,190,-60),(-140,190,-60)])
def cover():
    """штампованно-литая крышка слива: плита 88×88 со срезанными углами, чаша и патрубок вперёд"""
    T=Yf(tk[0],YC,tk[2]); o=poly2([(-44,-40),(-40,-44),(26,-44),(44,-38),(44,37),(40,40.5),(-34,40.5),(-44,34)],5); L=tk[0]-XN
    s=sunion(sprism(o,6,0,1),srev([(0,0),(31,0),(31,24),(26,36),(0,36)],r=3),stube([(0,15,22),(-L+26,15,22),(-L,15,22)],[25,20,20]),k=4); s=s.core(srev([(0,-2),(27,-2),(27,22),(22,31),(0,31)]),stube([(0,15,22),(-L-2,15,22)],14)).face(Rx(180)).face(Tr(0,0,35.4)); p=s.cast(res=1.1,simplify=.04)
    p=drill(p,[Tr(0,0,0)@Tr(*(inv(T)@np.r_[q[:3,3],1])[:2],7) for q in TKB],9,20); p=union(p,tf(torus(19.2,1.6,0),frame((-L+4,15,22),(1,0,0)))-tf(cyl(14,20,-10),frame((-L+4,15,22),(1,0,0)))); return Part(tf(p,T),'alu_cast')
F.add(14,cover(),ex=(0,95,-60))
o13=rect2(85,81,6)-circ2(56)
for q in TKB: o13=o13-circ2(9,tuple((inv(Yf(*tk))@np.r_[q[:3,3],1])[:2]))
F.add(13,Part(ext(o13,.9),'gasket'),Yf(tk[0],tk[1]+.05,tk[2]),ex=(0,45,-60))
i6=0; Tb=[frame((q[0,3],YC+6,q[2,3]),(0,1,0),(1,0,0)) for q in TKB]                # болт поз. 6 с планкой — в первом отверстии (переднее верхнее)
F.bolt_up([t for i,t in enumerate(Tb) if i!=i6],0,top=[2,12],ex=(0,135,-60))
# ═════ планка 7 с хомутом 17 трубки 4 ═════
pb=Tb[i6][:3,3]; XL=XT4-5.1; YS7=195.; HZ=18.                                      # болт крышки; наружная грань длинной полки; ось болта хомута
def bar():
    """угольник 3 мм: короткая полка под болтом крышки, длинная с пазом отходит от двигателя вдоль трубки"""
    a=strip2([(pb[0]-10,pb[1]+1.51),(XL-1.5,pb[1]+1.51),(XL-1.5,226.)],3.,3.); b=ext(a,HZ,pb[2]-HZ/2+3)
    k=tf(ext(slot2(12,6.8),20,-10),frame((XL-1.5,YS7,pb[2]),(1,0,0),(0,1,0))); m=tf(ext(rect2(300,HZ,4.),200,-100),frame((XL,226.-150,pb[2]+3),(1,0,0),(0,1,0))); return Part(diff(b^m,k,tf(cyl(9,30,-15),Tb[i6])),'zinc')
B7=bar(); F.add(7,B7,ex=(0,175,-20)); F.bolt_up(Tr(0,3.02,0)@Tb[i6],0,top=[2,6],ex=(0,205,-20))
def clip17():
    """хомутик: лента 1,5 мм прижимает трубку жёлобом к длинной полке; болт М6 приварен к лапке"""
    g=[(YT4-5.95*math.cos(a),XT4+5.95*math.sin(a)) for a in np.linspace(-.35,pi+.35,15)]; c=strip2([(YS7-9,XL+.8),(YT4-7.2,XL+.8)]+g+[(YT4+7.2,XL+.8),(YT4+14,XL+.8)],1.5,.8)
    b=tf(ext(c,16,-8),frame((0,0,pb[2]),(0,0,-1),(0,1,0)))-tf(cyl(6.05,30,-15),frame((XL,YS7,pb[2]),(1,0,0))); return asm(('Лента хомута',b,'zinc'),('Болт М6 приварной',fast.bolt(6,16,b=16).tf(frame((XL+1.57,YS7,pb[2]),(1,0,0))),None,(35,0,0)))
F.add(17,clip17(),ex=(55,215,-20))
F.bolt_up(frame((XL-3.02,YS7,pb[2]),(-1,0,0)),0,top=[8,9,10],ex=(-40,175,-20))
# ═════ порты ═════
EX=[t for t in TH.info['at']['выход']]
F.port('выход ткр',Xp(XF+77,AY,AZ),'фланец корпуса турбины 86×86 (+Z назад, наружу): прокладка 16.026 и фланец приёмной трубы; окно Ø58',D=58.,S=86.)
F.port('выход ткр болты',EX,'4 резьбовых отверстия М10, квадрат 62×62 (фланец 11 мм)',d=10.,P=1.5,h=11.)
F.port('воздух вход ткр',Xm(XF-190,AY,AZ),'входной патрубок компрессора: торец, наружный Ø66 под рукав (+Z вперёд)',D=66.,d=56.,L=34.)
F.port('воздух выход ткр',frame(CO,(0,0,1),(1,0,0)),'напорный патрубок компрессора вверх: торец, наружный Ø50 (+Z вверх)',D=50.,d=43.,L=34.)
F.notes+=['Рис. 6: ТКР-6 построен полностью (корпуса, ротор, моновтулка, упорный подшипник, теплоэкран, исполнительный механизм с тягой и перепускным клапаном); внутренние размеры — по типоразмеру ТКР-6 и разрезу sec_turbo',
 'Рис. 6: узел стоит на правой стенке головки, компрессор вперёд, турбина назад; ось ротора y=−290, z=480, наружный край улитки y=−373 (на 8 мм дальше ориентира −365): иначе приёмная труба касается маслозаливной горловины',
 'Рис. 6: магистраль коллектора — овал 60×44 вместо круглой: между головками болтов М12 и маслозаливной горловиной остаётся 72 мм',
 'Рис. 6: трубка 4 от петли-компенсатора идёт назад вдоль блока под горловиной: бобышка подвода стоит у масляного фильтра (x=−143), на чертеже наконечник нарисован ближе',
 'Рис. 6: прокладка поз. 13 (240-1002444-А) той же марки стоит ещё под корпусом сапуна (03.031); под крышкой слива это отдельная деталь, поэтому построена и здесь']
F.view=dict(dir='40,22',ex=1.0)
F.save()
