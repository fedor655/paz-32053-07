"""Рис. 49 — задние тормозные камеры тип 24/24 с пружинным энергоаккумулятором: мембранная часть, цилиндр с поршнем и силовой пружиной, винт растормаживания.
Оси камеры: z=0 — плоскость кронштейна рис. 41, +Z — из кронштейна в камеру (назад), X — вверх (ось шпилек), шток выходит в −Z.
Положение «расторможено»: поршень отжат воздухом к дну цилиндра, пружина сжата, шток втянут. Обе камеры собраны из подробных деталей."""
import sys,os; sys.path.insert(0,os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from registry import *; from layout import *; import rot
F=Fig(49)
info=ports(41)['камера']; ZP=-float(info['l_r']); BR=60.3; DW=float(info['D_r']); CH=port(41,'камера')[2:]
TB=max(-(m^cyl(27,60,-40).translate((BR,0,0))).bounding_box()[2] for u,T,m in placed(41,[8,9],CH[0]) if (m^cyl(27,60,-40).translate((BR,0,0))).volume()>1)+.03      # толщина плиты кронштейна
R=88.0; ZM=58.0; t=3.0; P=98.0                                 # радиус зажатой кромки, её плоскость, лист корпуса, плоскость фланца цилиндра
hh=lambda r: 2+(R-r)*.25                                       # полутолщина клиновой кромки мембраны
def phase(p,q,T=None,n=12):
    """довернуть деталь p вокруг оси Z так, чтобы витки её резьбы легли во впадины детали q (T — место q в осях p)"""
    b=q.bodies[0][0] if T is None else tf(q.bodies[0][0],T); a=p.bodies[0][0]; return p.tf(Rz(min((360*i/n for i in range(n)),key=lambda w:(a.rotate((0,0,w))^b).volume())))
def turn(p,q,T,n=24):
    """рамка T детали p, довёрнутая вокруг своей оси так, чтобы резьба p легла во впадины резьбы q"""
    b=tf(q.bodies[0][0],inv(T)); a=p.bodies[0][0]; return T@Rz(min((360*i/n for i in range(n)),key=lambda w:(a.rotate((0,0,w))^b).volume()))
def fillet2(pts,r):                                            # скругление ломаной эскиза; r — список по вершинам
    return [tuple(q) for q in np.asarray(round_path([(a,b,0) for a,b in pts],r))[:,:2]]
def body(Ro,R,ZM,t,holes,dc,ds):
    """чашка z=0…: дно с отверстиями, стенка, отогнутая наружу кромка под хомут"""
    zr=lambda r: ZM-hh(r)-.03
    P=fillet2([(0,t/2),(Ro-t/2,t/2),(Ro-t/2,zr(Ro-t/2)-t*.516),(R+3,zr(R+3)-t*.516)],[0,4,3,0])
    s=Manifold.revolve(strip2(P,t)^rect2(2*R,900),72)
    s=s-rev([(0,-1),(dc/2,-1),(dc/2,t+1),(0,t+1)],40); s=drill(s,holes,ds)
    return s
def flange(tk,half,z0,dc,lip,M,Pp,zt,bs,zth):
    """ромбовидная плита: шпильки по диагонали; z0 — низ плиты, lip=(Ø,глубина) — гнездо буртика чехла, zt — конец шпилек, zth — начало резьбы"""
    pl=CrossSection.batch_hull([circ2(2*(half-bs+.2),(q*bs,0),32) for q in(1,-1)]+[circ2(34,(0,q*(half-19)),40) for q in(1,-1)])
    s=hull(ext(pl.offset(-2),.02,z0),ext(pl,tk-3,z0+2),ext(pl.offset(-1),.02,z0+tk-.02)); s=diff(s,cyl(dc,60,-5,n=48),cyl(lip[0],lip[1]+5,z0-5,n=48),rev([(0,z0+tk-1),(dc/2,z0+tk-1),(dc/2+1.5,z0+tk+.5),(0,z0+tk+.5)],48))
    st=[]
    for q in(1,-1):
        b=union(cyl(M,abs(zth)+z0+tk,zth,n=28),cyl(M*1.55,3,z0+tk-.05,c2=.7,c=0,n=28)); th=fast.rod(M,Pp,zth-zt+.3,c0=1.2).translate((0,0,zt)); st.append((b+th).translate((q*bs,0,0)))
    return s,st
def clamp_half(R,ZM,t,tc=2.5,g=3.5,r0=78.8,rw=None,lug=20.0,w=20.5):
    """половина хомута: корытце с клиновыми полками; полки на концах разведены и усиливают ушко с отверстием под болт М8"""
    rw=rw or R+1.2; a=lambda r: hh(r)+t*1.031+.06; O=poly2([(r0,ZM-a(r0)-tc),(rw+tc-1,ZM-a(rw+tc-1)-tc),(rw+tc,ZM-a(rw+tc)-tc+.8),(rw+tc,ZM+a(rw+tc)+tc-.8),(rw+tc-1,ZM+a(rw+tc-1)+tc),(r0,ZM+a(r0)+tc)]); I=poly2([(r0-2,ZM-a(r0-2)),(rw,ZM-a(rw)),(rw,ZM+a(rw)),(r0-2,ZM+a(r0-2))])
    s=Manifold.revolve(O-I,84)^box(400,200,400,at=(0,g,0),a='clc'); L=[]; re=rw+tc; r1=re+lug-1; hb=a(rw)+tc-.3; tk=2.0       # hb — полуширина корытца, tk — толщина щёк ушка
    pl=CrossSection([[(re-2,-hb+.4),(re,-hb+.2),(re+3,-w/2),(r1-3,-w/2),(r1,-w/2+3),(r1,w/2-3),(r1-3,w/2),(re+3,w/2),(re,hb-.2),(re-2,hb-.4)]])
    lp=ext(pl,tc).transform(np.array([[1,0,0,0],[0,0,1,g],[0,-1,0,ZM]],float))
    bx=lambda x0,x1,z0,h: box(x1-x0,h,tk,at=((x0+x1)/2,g+h/2,z0+tk/2),a='ccc')
    ck=[]
    for q in(1,-1):
        zb=hb-tk if q>0 else -hb; zl=w/2-tk if q>0 else -w/2
        ck+=[hull(bx(re-2.2,re-1.2,ZM+zb,11),bx(re+2.6,re+3.2,ZM+zl,10)),hull(bx(re+2.6,re+3.2,ZM+zl,10),bx(r1-3.4,r1-3,ZM+zl,tc+2.5))]
    e=union(lp,ck)-tf(cyl(9,30,-15,n=20),frame((re+11,g,ZM),(0,1,0)))
    for q in(1,-1): L.append(e if q>0 else e.mirror((1,0,0)))
    return Part(union(s,L),'zinc'),re+11,2*(g+tc)
def bellows(D,dn,zl,zn,nr,dneck,dlip,tl,ds):
    """гофрированный чехол: буртик внутри корпуса, шейка в отверстии дна, гофры в окне кронштейна, манжета на штоке. zl — верх буртика"""
    r=D/2; z0=-.15; p=(z0-zn-4)/nr; out=[(dlip/2,zl),(dlip/2,zl-tl),(dneck/2,zl-tl),(dneck/2,z0)]
    for i in range(nr):
        a=z0-p*i; out+=[(r-1.6,a-.02),(r-.4,a-.22*p),(r,a-.5*p),(r-.4,a-.78*p),(r-1.6,a-p+.12*p)]+([(r-3.1,a-p+.0*p-.02)] if i<nr-1 else [])
    out+=[(r-3.5,zn+3.2),(ds/2+3.2,zn+2.6),(ds/2+3.2,zn),(ds/2,zn),(ds/2,zn+5.2),(r-6.0,zn+6)]
    for i in range(nr)[::-1]:
        a=z0-p*i; out+=[(r-5.3,a-.92*p),(r-2.8,a-.55*p),(r-2.8,a-.45*p),(r-5.3,a-.08*p)]
    out+=[(dneck/2-3,z0+1),(dneck/2-3,zl)]; return Part(rev(out,44),'rubber')
def fork(H,zs,wcheek=36.0,slot=23.0):
    """вилка: щёки со скруглением вокруг пальца, хвостовик с резьбой М16×1,5; начало — ось пальца Ø12 (вдоль Y), хвостовик в +Z"""
    c=hull(ext(circ2(28,(0,0),40),1),ext(rect2(28,1,0,(0,zs+8.5)),1)); prof=CrossSection.batch_hull([circ2(28,(0,0),44),rect2(28,2,0,(0,zs+7.5))]); s=on('xz',ext(prof,wcheek,-wcheek/2)); s=s^hull(box(28.1,wcheek-3,.1,at=(0,0,-14.2),a='ccl'),box(28.1,wcheek,zs+8.3+11,at=(0,0,-11),a='ccl'))
    s=diff(s+cyl(27,H-zs-5,zs+5,c2=1.5,c=0,n=40),union(box(60,slot,zs+30-4,at=(0,0,-30),a='ccl'),tf(cyl(slot,60,-30,n=28),frame((0,0,zs-4),(1,0,0)))^box(60,slot,40,at=(0,0,-20),a='ccl')),tf(cyl(12.15,80,-40,n=28),frame((0,0,0),(0,1,0))))
    s=fast.tapped(s,[Tr(0,0,H)],16,1.5,h=H-zs+8); pn=fast.clevis(12,wcheek+7,hole=3.6).tf(frame((0,wcheek/2,0),(0,1,0),(1,0,0))); ct=fast.cotter(3.2,22,hole_l=12.8).tf(frame((0,-wcheek/2-7+3.6*1.3,0),(0,1,0),(1,0,0))@Tr(-6.4,0,0)@Rx(90))
    return asm(('Вилка',s,'zinc'),('Палец',pn,None,(0,45,0)),('Шплинт',ct,None,(0,-30,0)))
# ═════ 23 корпус с угольником под шланг ═════
at2=[Tr(q*BR,0,0) for q in(1,-1)]; DC=DW-6.5; YH=105.0; ZE1,ZE2=40.0,P+154
def elbow_tube(z,dz,r0):
    """приваренная трубка Ø12 с изгибом: из стенки по радиусу (+Y), затем вдоль оси; конец — с зигом под шланг"""
    pth=[(0,r0,z),(0,YH,z),(0,YH,z+dz)]; q=pipe(pth,12,9,14,n=20); e=frame((0,YH,z+dz-math.copysign(5,dz)),(0,0,1)); return q,cyl(9,YH-r0-16,0,n=20).transform(frame((0,r0-6,z),(0,1,0))[:3,:4]),e
q1,h1,_=elbow_tube(ZE1,30,80.5); weld=lambda z,r: tf(rev([(5.9,0),(8.6,0),(5.9,3)],20),frame((0,r,z),(0,1,0)))
ang1=tf(q1+weld(ZE1,81.4),Rz(-90)); h1=tf(h1,Rz(-90)); F_body=asm(('Корпус',body(82,R,ZM,t,at2,DC,16.6)-h1-ang1,'paint_black'),('Угольник шланга',ang1,'paint_black',(45,0,0)))
# ═════ 28 фланец со шпильками М16×1,5 ═════
WO=F.P(24); NU=F.P(23)
pl,st=flange(6,73,t+.05,54.5,(61.6,2.3),16,1.5,-(TB+WO.info['h']+26+4),BR,-9)
STUDS=Part(union(st),'steel'); F_flange=asm(('Фланец',diff(pl,st),'steel'),('Шпилька',st,'steel',(0,0,45)),proxy=union(pl,[cyl(15.0,TB+46,-(TB+34)).translate((q*BR,0,0)) for q in(1,-1)],[cyl(24.8,3,t+6).translate((q*BR,0,0)) for q in(1,-1)]))
# ═════ мембранная часть: 29 пружина, 30 шток, 19 гайка, 31 шайба, 32 диск, 33 колпачок ═════
ZT=79.9; ZF=t+.05+6; ZW=53.0; F_spring=rot.spring(68,4,ZW-ZF-.1,5.4,D2=47)
HF=52.0; ZH=ZP+HF; ZS=ZH-31.0; ZB=44.0
F_rod=Part(union(cyl(16,ZB-2-(ZH+12),ZH+12,n=32),fast.rod(16,1.5,ZH+12.3-ZS,c0=1.5).translate((0,0,ZS)),fast.rod(16,1.5,72-ZB+2.3,c1=1.5).translate((0,0,ZB-2.3))),'steel_bright',proxy=cyl(14.8,72-ZS,ZS)+cyl(16,ZB-2-(ZH+12),ZH+12))
F_w31=fast.washer(16,do=47,t=3,di=17); F_jam=fast.nut(16,1.5,S=24,m=8)
F_disc=Part(rev([(13.1,56),(17.2,56),(18.2,57),(18.2,69),(27,69),(31,73.2),(46,73.2),(50.5,75.5),(51.5,77.2),(51.5,78.7),(50.3,ZT),(35,ZT),(33.5,ZT-1.2),(31.5,ZT-1.2),(30,ZT),(22.8,ZT),(22.8,ZT-5.2),(13.1,ZT-5.2)],64),'steel')
F_cap=Part(fast.tapped(union(cyl(26,18.8,56.3,c=1.2,c2=0,n=40),cyl(45,5,ZT-5.1,c=.6,n=48)),[Tr(0,0,56.3)@Rx(180)],16,1.5,h=16.5),'zinc')
# ═════ 34 мембрана ═════
def membrane(tm,zb,rd):
    """резиновая мембрана: клиновая кромка, конус, плоское дно с накладкой Ø46 под толкатель"""
    L=fillet2([(0,zb+tm/2),(rd,zb+tm/2),(77.5,ZM+1.8),(82,ZM)],[0,8,4,0]); bead=poly2([(79.5,ZM-hh(79.5)),(R,ZM-2),(R,ZM+2),(79.5,ZM+hh(79.5))])
    return Manifold.revolve((strip2(L,tm)+bead)^rect2(400,900,0,(200,0)),72)+cyl(46,2.05,zb+tm-.1,c2=.8,c=0,n=48)
F_mem=Part(membrane(4,ZT+.05,56.5),'rubber'); ZC=ZT+.05+4+1.95+.05       # ZC — плоскость толкателя
# ═════ 37 фланец-корпус между камерой и цилиндром ═════
ZR=ZC+6; ZQ=80.0; RC=78.2; PH=17.0; LA=[45+90*i for i in range(4)]; RL=96.0; WL=11.0; TU=44.0; ZTOP=P+27
hl=lambda z: [Rz(a)@Tr(RL,s*WL,z) for a in LA for s in(1,-1)]
def lugs(z,h,r0):                                              # четыре пары ушек под болты М8
    c=CrossSection.batch_hull([rect2(2,50,0,(r0,0)),circ2(17,(RL+.3,13.2),28),circ2(17,(RL+.3,-13.2),28)]); return union([ext(c,h,z).rotate((0,0,a)) for a in LA])
def housing():
    rim=[(R,ZM+hh(R)+.03),(R,ZM+hh(R)+3),(83,ZM+hh(83)+3),(81,ZM+hh(81)+6),(81,P-10),(83,P-7),(R-.5,P-7),(R-.5,P)]      # наружный контур
    s=rev([(0,ZM+hh(80)+.03),(80,ZM+hh(80)+.03)]+rim+[(RC,P),(RC,P+5.6),(RC-1,P+6.6),(70.5,P+6.6),(69,P+5),(69,P-.5),(67.5,P+2.5),(53.5,P+2.5),(51.5,P+1.2),(50.5,P-2),(37,P-3),(33.5,P-1),(31.5,P+3),(31,ZTOP-1.5),(29.5,ZTOP),(0,ZTOP)],72)
    s=union(s,lugs(P-7,7,79),[tf(cyl(25,24,-24,c2=1.2,c=0,n=32),Rz(180+q*PH)@frame((101,0,ZQ),(1,0,0))) for q in(1,-1)])
    s=diff(s,rev([(0,ZM),(80,ZM),(80,ZM+hh(80)+.03),(78,ZM+hh(80)+.6),(73.5,ZM+13),(63.5,ZR-3),(61.5,ZR+1.6),(55,ZR+1.6),(53.5,ZR-1.8),(33,ZR-1.8),(32,ZR),(0,ZR)],64),cyl(TU+.6,90,ZR-1,n=48),rev([(0,ZR+5),(26.05,ZR+5),(26.05,ZR+17.1),(0,ZR+17.1)],48),rev([(0,ZR+20),(26.05,ZR+20),(26.05,ZR+27.1),(0,ZR+27.1)],48))
    s=drill(s,hl(P-7),9); s=fast.tapped(s,[Rz(180+q*PH)@frame((101,0,ZQ),(1,0,0)) for q in(1,-1)],16,1.5,h=15)
    a=Rz(180-PH); b=Rz(180+PH); return diff(s,tf(cyl(9,60,-46,n=20),a@frame((101,0,ZQ),(1,0,0))),tf(cyl(9,60,-28,n=20),b@frame((101,0,ZQ),(1,0,0))),tf(cyl(4.5,40,ZQ-2,n=16),b@Tr(75,0,0)))      # каналы: рабочая полость и полость под поршнем
F_house=Part(housing(),'alu_cast')
F_push=Part(diff(union(rev([(0,ZC),(24.5,ZC),(26,ZC+1.5),(26,ZC+3.2),(24.2,ZC+3.7),(24.2,ZC+5.95),(0,ZC+5.95)],56),fast.rod(38,1.5,18.6,c1=1.5).translate((0,0,ZC+5.4))),cyl(22,30,ZC+7,n=36,c=0)),'steel',proxy=cyl(52,5.95,ZC)+tube(36.3,22,18,ZC+5.95))
F_r36=rot.oring(38.3,2.7)                                       # 36 уплотнение толкателя в трубе
F_r38=Part(rev([(RC+.3,P+.05),(83.5,P+.05),(84.5,P+1),(84.5,P+4.6),(83.5,P+5.6),(82,P+5.6),(81,P+4.9),(80,P+5.6),(RC+.3,P+5.6)],72),'rubber')
# ═════ 15 труба, 16 уплотнение, 17 направляющее кольцо ═════
ZT0=ZR+2.9; ZT1=P+108; F_tube=Part(fast.tapped(tube(TU,37,ZT1-ZT0,ZT0,n=56,c=.6),[Tr(0,0,ZT0)@Rx(180)],38,1.5,h=20),'steel_bright')
F_r17=Part(tube(52,TU+.1,12,ZR+5.05,n=48,c=.8,ci=.8),'plastic_grey')
F_r16=Part(rev([(TU/2-.05,ZR+20.1),(26,ZR+20.1),(26,ZR+26.4),(25.4,ZR+27),(24.9,ZR+27),(24.3,ZR+23.5),(23.7,ZR+23.5),(23.1,ZR+27),(22.5,ZR+27),(TU/2-.05,ZR+26.2)],48),'rubber')
# ═════ 8 поршень, 7 уплотнитель, 6 направляющее кольцо, 9 шайба ═════
Z8=P+78; RP=77.9; RI=66.8
def piston():
    G=lambda a,b,r: [(RP,a),(r,a),(r,b),(RP,b)]
    o=[(29,Z8+2),(31,Z8),(66,Z8),(74,Z8+3),(RP,Z8+11)]+G(Z8+27,Z8+36.2,71.6)+G(Z8+41,Z8+49.2,73.8)+[(RP,Z8+55),(RP-1,Z8+56),(RI+3.5,Z8+56),(RI+1.5,Z8+54),(RI+.2,Z8+18),(RI-.4,Z8+9.5),(RI-2.4,Z8+6.5),(36,Z8+6.5),(31.5,Z8+8.5),(29.5,Z8+13),(28.6,Z8+44.5),(27,Z8+46),(12.9,Z8+46),(12.9,ZT1+8.2),(TU/2-.02,ZT1+8.2),(TU/2-.02,Z8+2)]
    s=rev(o,80); return s
F_piston=Part(piston(),'alu_cast')
F_seal=Part(rev([(71.75,Z8+27.3),(73.6,Z8+27.1),(74.6,Z8+31.6),(75.6,Z8+31.6),(77.4,Z8+27.1),(78.45,Z8+27.6),(78.2,Z8+32),(77.8,Z8+35.6),(77.2,Z8+36.1),(71.75,Z8+36.1)],80),'rubber')
F_guide=Part(diff(tube(156.8,147.9,8,Z8+41.1,n=80,c=.5),ext(poly2([(70,-3),(82,0),(82,2),(70,-1)]),30,Z8+30),[rev([(73,Z8+z),(74.9,Z8+z+.1),(74.9,Z8+z+1.3),(73,Z8+z+1.4)],80) for z in(42.7,46.1)]),'plastic_white',proxy=tube(156.8,147.9,8,Z8+41.1,n=80))
F_w9=Part(tube(TU-.1,25.4,7.9,ZT1+.1,n=48,c=1.2,ci=.8),'steel')
# ═════ 1 винт, 2 шайба, 14 13 12 11 10 упорный подшипник на конце винта ═════
ZN0,ZN1=P+146,P+170; F_g2=fast.seal_washer(24.3,34,2.0); ZHD=ZN1+2; TIP=P+18.0; HS=14.0
zb=TIP+4.6                                                     # низ упорного кольца 13
def screw():
    s=union(rev([(0,TIP),(5.5,TIP),(8,TIP+2.2),(8,TIP+3.45),(7.45,TIP+3.45),(7.45,TIP+4.55),(8,TIP+4.55),(8,zb+13.3),(7.45,zb+13.3),(7.45,zb+14.4),(8,zb+14.4),(8,zb+16.5),(10.6,zb+19),(10.6,zb+22),(0,zb+22)],36),fast.rod(24,2,ZHD-(zb+18.5)+.5,c0=2.2).translate((0,0,zb+18.5)),hexp(36,HS,ZHD,True)); return s
F_screw=Part(screw(),'zinc',proxy=union(rev([(0,TIP),(7.9,TIP),(7.9,TIP+3.4),(7.4,TIP+3.4),(7.4,TIP+4.6),(7.9,TIP+4.6),(7.9,zb+13.2),(7.4,zb+13.2),(7.4,zb+14.5),(7.9,zb+14.5),(7.9,zb+20),(0,zb+20)],36),cyl(21.4,ZHD-(zb+18.5),zb+18.5),ext(ngon2(6,36),HS,ZHD)))
F_c14=fast.circlip_ext(16)
race=torus(26,6.3,0)
F_r13=Part(tube(36,16.15,5.8,0,n=48,c=.8,ci=.4)-race.translate((0,0,5.8+2.2)),'steel_bright')
F_r11=Part(tube(36,18.6,3.0,0,n=48,c=.5,ci=.4)-race.translate((0,0,-2.2)),'steel_bright')
bl=[Rz(45*i)@Tr(13,0,0) for i in range(8)]; F_b12=asm(('Сепаратор',diff(tube(35,17.4,2.2,-1.1,n=40,c=.3),[cyl(6.15,10,-5,n=20).translate((float(q[0,3]),float(q[1,3]),0)) for q in bl]),'brass'),('Шарик',ball(6.0,n=16),'steel_bright',(0,0,18),bl))
# ═════ 3 цилиндр ═════
def cylinder():
    L=fillet2([(80.0,P+9),(80.0,P+172.5),(47,P+172.5),(46.2,P+155.5),(0,P+155.5)],[0,14,3.2,3.2,0]); s=Manifold.revolve(strip2(L,3)^rect2(300,1200,0,(150,0)),80)
    m=rev([(84.7,P+.03),(87.6,P+.03),(87.6,P+7.2),(86,P+9.4),(81.5,P+13),(78.5,P+13),(78.5,P+7),(80,P+5.9),(84.7,P+5.9)],80); m=drill(union(m,lugs(P+.03,5,85)-cyl(169.6,20,P-5,n=80)),hl(P+5),9)
    q,h,_=elbow_tube(ZE2,-30,79.8); ang=q+weld(ZE2,80.9); nt=hexp(41,ZN1-ZN0,ZN0,True,both=True); fil=rev([(0,P+156.9),(26,P+156.9),(19.5,P+162),(0,P+162)],40)
    nt=fast.tapped(nt+fil,[Tr(0,0,ZN1)],24,2,h=ZN1-ZN0+2); s=diff(s,h,ang,hexp(41,ZN1-ZN0,ZN0,True,both=True)+fil,cyl(26,60,P+140)); return asm(('Цилиндр',s-m,'paint_black'),('Кольцо с ушками',m,'paint_black',(0,0,-45)),('Гайка приварная',nt,'paint_black',(0,0,60)),('Угольник шланга',ang,'paint_black',(0,45,0))),Part(nt)
F_cyl,NUTC=cylinder()
LS=(P+171)-(Z8+6.5)-.1; F_power=rot.spring(128,14,LS,5.0)
# ═════ 40 шланг, 39 хомуты ═════
zh0,zh1=ZE1+15,ZE2-15; F_hose=Part(tube(18,11.9,zh1-zh0,zh0,n=24,c=.5),'hose')
def snap_clamp(D,w=9,t_=1.0):
    """хомут-защёлка: лента с окном и загнутым язычком-зацепом"""
    s=tube(D+2*t_,D,w,-w/2,n=36); r=D/2+t_/2; n=ext(rect2(9,3.0,0,(r,-2.2)),w+2,-w/2-1); s=s-n
    tongue=box(5,8.4,w*.42,at=(r,-1.4,0),a='ccc')^(tube(D+4*t_,D+2*t_-.1,w,-w/2,n=36)); hook=box(2.4,1.1,w*.42,at=(D/2+t_+1.0,-5.2,0),a='ccc'); ears=[box(2.6,1.0,w*.9,at=(D/2+t_+.9,3.4,0),a='ccc')]; return asm(('Хомут',max(union(s,tongue,hook,ears).decompose(),key=lambda q:q.volume()),'zinc_white'))
F_sc=snap_clamp(18.05)
# ═════ хомут кромки, чехол, вилка ═════
F_cl,RB,GR=clamp_half(R,ZM,t,r0=85.8); ZN=ZH+8.1; F_boot=bellows(DW-3.2,DC,t+2.2,ZN+1.2,7,DC,60.8,2.1,15.9); F_fork=fork(HF,19.5)
F_rod=phase(F_rod,F_fork,Tr(0,0,ZP)); F_jam=phase(F_jam,F_rod,Tr(0,0,-ZH-.05)); F_jm2=phase(F_jam,F_rod,Tr(0,0,-ZW+8.05)); F_cap=phase(F_cap,F_rod); F_push=phase(F_push,F_tube); F_screw=phase(F_screw,NUTC)
w8=F.P(26); n8=F.P(27); b8c=fast.bolt(8,25,b=20); b8f=fast.bolt(8,25,b=18)
# ═════ сборка ═════
DN=np.array([-335.,0,0])                                       # второй ряд разнесённого вида — ниже первого, как на чертеже
for k,T in enumerate(CH):
    H=Rz(-90)                                                  # угольники и дренажный шланг — сверху (разрез камеры и фото моста)
    with F.sub(T,ex=(0,0,0) if k==0 else (0,-420,0)):
        F.add(25,F_body); F.add(30,F_flange,ex=(0,0,128)); F.add(31,F_spring,Tr(0,0,ZF+.05),ex=(0,0,205)); F.add(32,F_rod,ex=(0,0,335)); F.add(21,F_jm2,Tr(0,0,ZW-8.05),ex=(0,0,385)); F.add(33,F_w31,Tr(0,0,ZW),ex=(0,0,405))
        F.add(34,F_disc,ex=(0,0,450)); F.add(35,F_cap,ex=(0,0,525)); F.add(36,F_mem,ex=(0,0,605)); F.add(37,F_push,ex=(0,0,665)); F.add(38,F_r36,Tr(0,0,ZC+5.98),ex=(0,0,705)); F.add(39,F_house,ex=(0,0,840)); F.add(40,F_r38,ex=(0,0,940))
        F.add(22,F_boot,ex=(0,0,-85)); F.add(21,F_jam,Tr(0,0,ZH+.05),ex=(0,0,-125)); F.add(20,F_fork,Tr(0,0,ZP),ex=(0,0,-155))
        sb=[Tr(q*BR,0,-TB-.02)@Rx(180) for q in(1,-1)]; hw=WO.info['h']; F.add(24,WO,sb,ex=(0,0,-45)); F.add(23,NU,[turn(NU,STUDS,a@Tr(0,0,hw+.02+i*13.05)) for i in(0,1) for a in sb],ex=[(0,0,-68-i*24) for i in(0,1) for a in sb])
        for q,ez in((1,75),(-1,45)):
            with F.sub(Rz(45 if q>0 else 225)):
                F.add(28,F_cl,ex=(0,105,ez)); y=GR/2; F.add(29,b8c,frame((-RB,y,ZM),(0,1,0)),ex=(0,150,ez)); Tn=frame((RB,y,ZM),(0,1,0)); F.add(26,w8,Tn,ex=(0,130,ez)); F.add(27,n8,Tn@Tr(0,0,w8.info['h']),ex=(0,148,ez))
        e=lambda z: DN+(0,0,z)
        F.add(19,F_r17,ex=e(-450)); F.add(18,F_r16,ex=e(-435)); F.add(17,F_tube,ex=e(-395)); F.add(16,F_c14,Tr(0,0,TIP+3.52),ex=e(-275)); F.add(15,F_r13,Tr(0,0,zb),ex=e(-260)); F.add(14,F_b12,Tr(0,0,zb+5.8+2.2),ex=e(-240)); F.add(13,F_r11,Tr(0,0,zb+5.8+4.4),ex=e(-220)); F.add(12,F_c14,Tr(0,0,zb+13.37),ex=e(-205)); F.add(11,F_w9,ex=e(-225))
        F.add(10,F_piston,ex=e(-110)); F.add(9,F_seal,ex=e(-20)); F.add(7,F_guide,ex=e(20)); F.add(6,F_power,Tr(0,0,Z8+6.55),ex=e(95)); F.add(4,F_cyl,H,ex=e(330)); F.add(5,b8c,hl(P+5.05),ex=e(385)); F.add(3,F_g2,Tr(0,0,ZN1),ex=e(370)); F.add(2,F_screw,H,ex=e(550))
        nt=[a@Rx(180) for a in hl(P-7.02)]; F.add(26,w8,nt,ex=(0,0,815)); F.add(27,n8,[a@Tr(0,0,w8.info['h']) for a in nt],ex=(0,0,798))
        xh,yh,zh=75.,0.,300.; hx=(xh,yh,zh); F.add(42,F_hose,H@Tr(0,YH,0),ex=hx); F.add(41,F_sc,[H@Tr(0,YH,z)@Rz(90) for z in(zh0+8,zh1-8)],ex=[(xh,yh,zh-40),(xh,yh,zh+40)])
F.per([2,3,4,5,6,7,9,10,11,12,13,14,15,16,17,18,19,20,21,22,23,24,25,26,27,28,29,30,31,32,33,34,35,36,37,38,39,40,41,42],2,'Рис. 49: количества подробных строк в каталоге даны на одну камеру, в машине камер две — поставлены обе, все детали ×2')
F.skip(1,'ASM',of=[2,3,4,5,6,10,17,20,25,32,36,39]); F.skip(8,'ASM',of=[9,10,11,17])
F.port('тормоз',[T@Rz(180-PH)@frame((101,0,ZQ),(1,0,0),(0,0,1)) for T in CH],'штуцерный вход рабочей (мембранной) полости задней камеры (левая, правая): резьба М16×1,5 глубиной 15 во фланце, снизу; +Z — наружу (вниз)',M=16,d=16,P=1.5,depth=15)
F.port('растормаживание',[T@Rz(180+PH)@frame((101,0,ZQ),(1,0,0),(0,0,1)) for T in CH],'вход полости под поршнем энергоаккумулятора (левая, правая): резьба М16×1,5 глубиной 15 во фланце, снизу; +Z — наружу (вниз)',M=16,d=16,P=1.5,depth=15)
F.port('винт',[T@Tr(0,0,ZHD+HS) for T in CH],'торец головки винта механического растормаживания S36; для вывинчивания нужно место по +Z',S=36)
F.view=dict(dir='135,33',ex=1.0)
F.notes+=['Рис. 49: камера тип 24/24 — кромка Ø176, цилиндр Ø163, длина от кронштейна 284 мм; показано расторможенное положение: пружина сжата до 88 мм, ход поршня 51 мм',
 'Рис. 49: на каждой шпильке М16×1,5 гайка с контргайкой (в каталоге 4 гайки и 2 шайбы на камеру)',
 'Рис. 49: входы воздуха М16×1,5 сделаны бобышками снизу фланца поз. 37 (на чертеже не видны); дренажный шланг поз. 40 с угольниками — сверху, по разрезу камеры',
 'Рис. 49: пальца вилки в каталоге нет — палец Ø12 со шплинтом сделан заодно с вилкой поз. 18']
F.save()
