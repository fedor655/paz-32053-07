"""Рис. 27 — карданная передача (исполнение ** АМЗ/КЗА): промежуточный вал с опорой, вал заднего моста, три шарнира."""
import sys,os; sys.path.insert(0,os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from registry import *; from rot import *; from layout import *; import sdf as S
F=Fig(27); M_=lambda m,T: m.transform(np.asarray(T,float)[:3,:4])
XZ=lambda P,y0,y1,r=0: tf(ext(poly2(P,r) if not isinstance(P,CrossSection) else P,y1-y0),frame((0,y1,0),(0,-1,0),(1,0,0)))
YZ=lambda P,x0,x1,r=0: mv(on('yz',ext(poly2(P,r) if not isinstance(P,CrossSection) else P,x1-x0)),x0)
# ════ геометрия передачи ════
PF=port(24,'фланец')[0]; BF=port(24,'фланец болты'); PR=port(29,'фланец')[0]; BR_=port(29,'фланец болты')
HJ=60.; TA=1.5                                                             # плоскость фланца 9 — центр шарнира; толщина пластины переходника
o1,d1=PF[:3,3],unit(PF[:3,2]); J1=o1+d1*(HJ+TA); MID=np.array(PROP_MID); LB=np.linalg.norm(MID-J1); u1=(MID-J1)/LB
o3,d3=PR[:3,3],unit(PR[:3,2]); J3=o3+d3*(HJ+TA); S2=192.; J2=MID+u1*S2; L2=np.linalg.norm(J3-J2); u2=(J3-J2)/L2
b1=unit(np.cross((0,1,0),u1)); b1=b1 if b1[2]>0 else -b1; c2=unit(np.cross(u2,b1)); c2=c2 if c2[1]>0 else -c2; dv=unit(np.cross(d3,c2)); dv=dv if dv[2]>0 else -dv      # направления ушей: b1 — вал 15 и вилка 31 (вертикально), c2 — вал 11, dv — задний фланец
SH=frame(MID,u1,b1)                                                         # ось промежуточного вала: +Z назад, 0 — середина подшипника, +X вверх
# ════ шарнир: размеры ГАЗ-53 (подшипник 35, размах 98) ════
RC,DC,BC,DT=49.,35.,27.,22.; HB=22.5                                        # торец стакана от центра, наружный Ø стакана, высота, Ø шипа; болты М6 на ±22,5 от оси стакана
def cross():
    """крестовина: шипы Ø22 со смазочными каналами, пояски под уплотнения, облегчённая середина; +Z — сторона клапана"""
    s=S.sunion(S.sbox(36,36,28,5,at=(0,0,-14)),*[S.scyl(31,34,-17,2).tf(frame((0,0,0),(1,0,0)) if i else frame((0,0,0),(0,1,0))) for i in(0,1)],k=5).face(13).face(Tr(0,0,-13)@Rx(180)).cast(res=1.1,simplify=.05)
    ax=[frame((0,0,0),(1,0,0)),frame((0,0,0),(0,1,0))]; r1=RC-.12*BC-.1
    t=[M_(cyl(DT-.06,2*r1,-r1,c=1.5),T) for T in ax]+[M_(cyl(27,35,-17.5,c=.6),T) for T in ax]
    s=diff(union(s,t),[M_(cyl(6,120,-60),T) for T in ax],S.ssphere(16).cast(res=1.2),fast.tap(8,1,15).translate((0,0,-.98)),cyl(15,6,13),cyl(20,6,-19),[M_(tube(34.7,27.05,4,17.6),T@Rz(0)) for T in ax],[M_(tube(34.7,27.05,4,17.6),T@Rx(180)) for T in ax])
    return Part(s,'forged')
CR=cross()
def valve():
    """предохранительный клапан крестовины: корпус-пробка М8×1 с шестигранником, подпружиненный колпачок с дренажным отверстием"""
    b=union(fast.rod(8,1,7.5,c0=.6).translate((0,0,-7.5)),hexp(11,4.2,0)); cap=rev([(0,4.2),(4.4,4.2),(4.4,6.6),(3.2,8),(0,8)],20)
    return asm(('Корпус клапана',diff(b,cyl(3,20,-8)),'steel'),('Колпачок с дренажом',diff(cap,cyl(1.6,6,4)),'brass',(0,0,18)),kind='valve')
VA=valve()
nb=needle_bearing(DT,DC,BC,'cup'); groove=box(60,8,1.7,at=(0,0,-.01),a='ccl')
neck=tube(DC+2,31.8,BC-20.5+1,20.5)                                         # ступень стакана у открытого торца
from core import SM
_m=nb.bodies[0][1]; CUP=Part([(nb.bodies[0][0]-groove-neck,SM('steel_bright','Стакан',_m.ex,_m.gid))]+nb.bodies[1:],low=nb.low,proxy=nb.proxy-groove-neck,kind='bearing')
RNG=Part(rev([(13.65,0),(17,0),(17.3,1),(17.3,3.6),(16.6,4.2),(16.1,4.2),(15.7,2.5),(13.65,2.3)],40),'cork')     # уплотнение между крестовиной и стаканом, z=0 — у крестовины
def cover():
    """крышка подшипника: фигурная пластина с выдавкой в паз стакана и двумя отверстиями"""
    o=CrossSection.batch_hull([circ2(13,(HB,0)),circ2(13,(-HB,0)),rect2(30,33,8)]); s=ext(o,2.8,.02)+ext(rect2(24,7.4,2),1.4,-1.3)-ext(rect2(21,4.8,1.8),4,-.3)
    return Part(drill(s,[(HB,0,3),(-HB,0,3)],6.6),'steel_dark',h=2.8)
CV=cover()
def lock():
    """стопорная пластина: полоса 0,8 мм с двумя площадками, усики отогнуты на грани болтов"""
    o=(rect2(12.6,11.8,1.5,(HB,0))+rect2(12.6,11.8,1.5,(-HB,0))+rect2(2*HB-8,7.4)).offset(-1.2).offset(1.2); s=ext(o,.8)
    for g in(1,-1): s=union(s,[box(7,.8,4.6,at=(g*HB,q*5.5,.1),a='ccl') for q in(1,-1)],box(.8,5,4.6,at=(g*(HB+6.3-.4),0,.1),a='ccl'))
    return Part(drill(s,[(HB,0,3),(-HB,0,3)],6.4),'zinc',h=.8)
LK=lock(); B6=F.P(7)
# ════ вилки ════  (оси: начало — центр шарнира, +Z к валу или фланцу, уши вдоль ±X)
def yoke(hub,cutz,res=1.5,web=True):
    """поковка вилки: уши с округлым концом под крышки, щёки, перемычка web (прямоугольная, как на чертеже) и ступица hub (поля); cutz — тыльный торец"""
    B=CrossSection.batch_hull([circ2(43,(0,-9)),circ2(51),rect2(50,8,3,(0,26))]); p=[]; xo=39.5 if web else 34
    for g in(1,-1):
        p.append(S.sprism(B,21,0,2).tf(frame((g*28.5,0,0),(g,0,0),(0,g,0))))
        p.append(S.ssweep([(g*39.5,0,4),(g*39.5,0,32),(g*xo,0,cutz-7)],[(48,18,6),(48,17,6),(52,18,7)],up=(0,1,0)))
        p.append(S.ssweep([(g*46.5,0,14),(g*46.5,0,30),(g*(xo+5),0,cutz-8)],[(10,7,3),(10,7,3),(12,6,3)],up=(0,1,0)))
    if web: p.append(S.sprism(rect2(94,52,14),13,cutz-14,3.5))
    s=S.sunion(*p,*hub,k=6).face(cutz)
    for g in(1,-1): T=frame((g*RC,0,0),(g,0,0),(0,0,1)); s=s.face(T,D=66).drill(T,DC+.04,30).cut(M_(cyl(39,15,-1),frame((g*(28.5+.5),0,0),(-g,0,0))))
    m=s.cast(res=res,simplify=.07); return diff(m,[M_(tf(fast.tap(6,1,11),Tr(0,0,-10.9)),frame((g*RC,0,z),(g,0,0),(0,0,1))) for g in(1,-1) for z in(HB,-HB)])
def flange9(Dc):
    """фланец-вилка 51-4913: четыре уха под М12, центрирующий буртик Ø95, окно"""
    R4=[(Dc/2*c,Dc/2*s_) for c,s_ in((.70710678,.70710678),(-.70710678,.70710678),(-.70710678,-.70710678),(.70710678,-.70710678))]
    o=S.flange_outline(R4,30,112,hull=False,r=42); hub=[S.sprism(o,8,HJ-7,2),S.sprism(circ2(100),13,HJ-13,3)]
    m=yoke(hub,HJ,web=False); m=m-cyl(62,40,40)
    m=union(m,tube(94.8,80,TA+2.1,HJ-.02,c=.6)); m=diff(m,[cyl(22,30,HJ-7-30).translate((x,y,0)) for x,y in R4]); return Part(drill(m,[(x,y,HJ+1) for x,y in R4],12.6,30),'forged')
FA=FB_=flange9(130.)
VT=lambda: yoke([S.sprism(circ2(76),14,54,2),S.scone(70,76,10,50,2)],68)      # вилка под приварку к трубе Ø76
YT=diff(union(VT(),cyl(69.9,10,67.9)),S.ssphere(48,(0,0,40)).cast(res=2),cyl(30,40,45))
def adapter(Dc,h,flare):
    """переходник 3306-2200094: пластина с четырьмя втулками, переводящими отверстия Ø14,5 под М14 на болты М12×1,25; у передней втулки резьбовые и развальцованы"""
    R4=[(Dc/2*c,Dc/2*s_) for c in(.70710678,-.70710678) for s_ in(.70710678,-.70710678)]; o=S.flange_outline(R4,28,112,hull=False)-circ2(95.3); s=ext(o,TA-.06,.03); z1=-h
    for x,y in R4: s=union(s,cyl(14.3,h+.1,z1).translate((x,y,0)),*([tube(18.4,14,2,z1-2.05,c=.5).translate((x,y,0)),cyl(14.3,2.2,z1-2.05).translate((x,y,0))] if flare else []))
    return Part(diff(s,[(tf(fast.tap(12,1.25,h+8),Tr(x,y,-h-4)) if flare else cyl(12.5,h+8,-h-4).translate((x,y,0))) for x,y in R4]),'steel')
A1,A3=adapter(130.,14.,True),adapter(130.,12.9,False)
def tubeshaft(z0,z1,rings=(),D=76.,t=3.2):
    """труба вала с кольцевыми швами на концах и приваренные балансировочные пластины"""
    return union(tube(D,D-2*t,z1-z0,z0),*[torus(D-.4,3.4,z) for z in(z0,z1)]),[tf(ext(rect2(38,26,4),2.2),frame((D/2*math.cos(a),D/2*math.sin(a),z),(math.cos(a),math.sin(a),0),(0,0,1)))-cyl(D-1,60,z-30)-cyl(D+.1,60,z-30) for z,a in rings]
# ════ промежуточный вал 15 (оси SH) ════
SPL=(16,48,54,5)
def shaft15():
    out=[(0,-215),(35-.1,-215),(35-.1,-205),(38,-205),(38,-66),(40,-64),(40,-44),(43,-42),(43,-37),(40,-36),(40,-10),(34.98,-10),(34.98,40),(32.8,40),(32.8,54),(0,54)]
    b=union(rev(out,56),fast.rod(68,2,42,c1=1.2).translate((0,0,40))); b=diff(b,spline_cut(SPL,82-(-95),-95),cyl(58,130,-218),cyl(57,4,-97),tf(fast.tap(6,1,14),SHN@Tr(0,0,-12)))
    z0=-LB+68; y=M_(YT,Tr(0,0,-LB)); (t,pl)=tubeshaft(z0+.0,-205,[(z0+45,.3),(-260,2.2)]); plug=rev([(0,-214),(28,-214),(28.95,-212),(28.95,-203),(27.5,-203),(27,-211),(0,-211)],40)
    t=diff(union(t,torus(76.4,4,-205)),y,b); plug=diff(plug,b); return asm(('Вилка приварная',y,'forged',(0,0,-120)),('Труба',t,'steel_dark'),('Пластина балансировочная',pl,'steel_dark',('r',45)),('Заглушка',plug,'steel',(0,0,70)),('Втулка шлицевая',b,'steel_dark',(0,0,150)))
SHN=frame((38,0,-140),(1,0,0),(0,0,-1))                                    # отверстие под маслёнку шлицев
S15=shaft15()
RFL=Part(rev([(40.05,-36),(47,-36),(50,-34.2),(50,-31),(48.7,-31),(48.4,-33.2),(46.4,-34.4),(40.05,-34.4)],64),'zinc')     # отражатель передний
BR=ball_bearing(70,110,20)
c17=diff(rev([(48.1,-30),(49.6,-30),(49.6,-20.2),(57.8,-20.2),(59.2,-18.8),(59.2,-4),(57.25,-4),(57.25,-18.2),(48.1,-18.2),(48.1,-19.6),(48.5,-19.6),(48.5,-29.2),(46.6,-29.2),(46.6,-30)],72),[])
NIP=frame((-54.3,0,-20.2),(0,0,-1),(0,1,0)); c17=diff(union(c17,M_(cyl(9.6,3.2,-3.2),NIP)),tf(fast.tap(6,1,12),NIP@Tr(0,0,-9)))
c17=Part(c17,'zinc')
c19=rev([(55.1,-17),(57.1,-17),(57.1,14),(55.8,16.2),(50.2,16.2),(50.2,26),(46.6,26),(46.6,25.2),(48.5,25.2),(48.5,14.2),(53,14.2),(55.1,12.4)],72)
c19=Part(diff(c19,[box(24,14,9,at=(0,0,-17.5),a='ccl').transform((Rz(a)@Tr(57,0,0))[:3,:4]) for a in(45,135,180,225,315)]),"zinc")
SL=oil_seal(80,96,9)
RT29=[box(5,4.4,2.6,at=(37.5,0,35.5),a='ccl').transform(Rz(a)[:3,:4]) for a in(0,180)]                    # усики отражателя в пазах втулки
SL28=Part(diff(rev([(35.05,10.05),(38,10.05),(40,11.2),(40,35),(44,35.6),(44,38),(35.05,38)],64),[box(8,5,3,at=(37,0,35.2),a='ccl').transform(Rz(a)[:3,:4]) for a in(0,180)]),'steel')
RFR=Part(union(rev([(35.05,38.05),(47,38.05),(52,35.2),(54,32),(55.2,32.6),(53.2,36.2),(47.6,39.6),(35.05,39.6)],64),RT29),'zinc')
def nut30():
    s=rev([(33,0),(45,0),(46,1),(46,13),(45,14),(33,14)],64); s=s^union(cyl(86,14),hexp(84,14)) ; s=diff(s,[box(20,7,5,at=(45,0,9.2),a='ccl').transform(Rz(a)[:3,:4]) for a in range(0,360,60)],cyl(20,30,-5))
    return Part(diff(union(s,cyl(70,14)),fast.tap(68,2,18).translate((0,0,-2))),'steel',kind='nut',h=14)
N30=nut30()
def holder33():
    """обойма сальника: накатанная гайка на конце вала, внутри шайбы и кольца"""
    s=knurl(84,35.2); s=s if isinstance(s,Manifold) else s.bodies[0][0]
    return Part(diff(s,fast.tap(68,2,22).translate((0,0,-2)),cyl(66.4,15.1,17.1),cyl(55,60,-5),rev([(27,35.3),(30.5,35.3),(27,31.8)],48)),'steel')
H33=holder33()
W32=Part(rev([(27.2,0),(33.1,0),(33.1,1.6),(31.5,1.9),(27.2,1.9)],56),'steel'); R34=Part(rev([(26.95,0),(33.1,0),(33.1,4),(26.95,4),(27.6,2)],56),'felt')
def yoke31():
    """вилка скользящая: ухо, шейка и шлицевой хвостовик 16×48×54 (в осях вилки, +Z вперёд)"""
    hub=[S.sprism(circ2(74),13,52,3),S.scone(66,56,12,62,2)]; y=yoke(hub,70,web=False); y=diff(y,S.ssphere(44,(0,0,38)).cast(res=2)); z1=S2+90.; rod_=diff(union(cyl(53.9,30,64),tf(spline_rod(SPL,z1-92,run0=6),Tr(0,0,92))),cyl(30,z1,75))
    return asm(('Вилка скользящая',union(y,rod_),'forged'),('Заглушка',rev([(0,z1-4),(14.9,z1-4),(14.9,z1-9),(13.6,z1-9),(13.6,z1-5.4),(0,z1-5.4)],32),'steel',(0,0,45)))
Y31=yoke31()
_y2=M_(YT,Tr(0,0,L2)@Rx(180)); _t,_p=tubeshaft(68,L2-68,[(120,.6),(L2-130,.6),(L2-130,3.9)])
S11=asm(('Вилка приварная передняя',YT,'forged',(0,0,-120)),('Труба',diff(union(_t,torus(76.4,4,L2/2)),YT,_y2),'steel_dark'),('Пластина балансировочная',_p,'steel_dark',('r',45)),('Вилка приварная задняя',_y2,'forged',(0,0,120)))
SPO=82.-(S2-(S2+90.)); SPI=S2-97.2-74.; SPU=SPO-100.                       # сидит шлиц; ход внутрь — до обоймы сальника; наружу — пока в зацеплении остаётся 100 мм
# ════ опора промежуточного вала (оси машины вокруг PROP_MID) ════
PB=port(59,'опора кардана болты'); ZP0,ZP1=726.,732.; TC=7.5; ZE=ZP0-TC; TS=Tr(*MID); TSi=inv(TS); hB=ZE-4-MID[2]; WB_,HW=75.,31.
def rubber35():
    """резиновая подушка: блок с гнездом под крышки подшипника и рядами дуговых карманов с обеих сторон"""
    o=poly2(round_path2([(-WB_,hB-.1),(-WB_,-20),(-52,-hB+.2),(52,-hB+.2),(WB_,-20),(WB_,hB-.1)],[6,46,46,46,46,6],True)); b=YZ(o,-HW+3,HW-3); C=TSi@SH; Ci=M_(union(cyl(114.45,60,-17.5),cyl(118.65,40,-44),cyl(104,30,10)),C); b=b-Ci
    P=[]
    for r,n,a,ph in((62.4,14,16,0),(67.6,14,16,12.9),(72.8,14,14,0),(78,14,9,12.9)):
        for i in range(n):
            t=np.linspace(ph+360*i/n-a/2-1,ph+360*i/n+a/2+1,7); q=[(r*math.cos(math.radians(x)),r*math.sin(math.radians(x))) for x in t]; P.append(strip2(q,2.6))
    P=CrossSection.batch_boolean(P,OpType.Add)^o.offset(-4); return Part(diff(b,YZ(P,-HW-1,-HW+22),YZ(P,HW-22,HW+1),M_(cyl(16,40,-6),C@NIP)),'rubber')
from manifold3d import OpType
def bracket36():
    """кронштейн-хомут: U-образная полоса с ушами, зигами на стенках, отбортованными кромками снизу и отверстиями"""
    y1=WB_+.05; zb=-hB+.15; z1=hB
    L=[(-128,z1-2),(-y1-2,z1-2),(-y1-2,-20),(-54,zb-2),(54,zb-2),(y1+2,-20),(y1+2,z1-2),(128,z1-2)]; Q=strip2(L,4,[0,6,47,47,47,47,6,0]); s=YZ(Q,-HW,HW)
    rim=poly2(round_path2([(-y1-2,z1-26),(-y1-2,-20),(-54,zb-2),(54,zb-2),(y1+2,-20),(y1+2,z1-26)],[0,47,47,47,47,0]))-poly2(round_path2([(-y1+4.5,z1-25),(-y1+4.5,-20),(-54+2.7,zb+4.5),(54-2.7,zb+4.5),(y1-4.5,-20),(y1-4.5,z1-25)],[0,40.5,40.5,40.5,40.5,0]))-rect2(400,60,0,(0,z1+4))
    s=union(s,YZ(rim,-HW,-HW+2.9),YZ(rim,HW-2.9,HW))                       # кромки отогнуты внутрь и держат подушку от сдвига вдоль вала
    ear=ext(poly2([(-HW,-129),(HW,-129),(HW,129),(-HW,129)],14),400,-200); s=s^ear
    for g in(1,-1):                                                        # зиги на боковых стенках и косынки под ушами
        bd=hull(ext(slot2(78,22,90),.5,0),ext(slot2(74,17,90),3.4,0)); s=union(s,M_(bd,frame((0,g*(y1+3.9),z1-62),(0,g,0),(1,0,0))))
        for x in(-HW+2,HW-2): s=union(s,YZ([(g*(y1+3.8),z1-3.9),(g*(y1+34),z1-3.9),(g*(y1+3.8),z1-40)][::g],x-2,x+2))
    s=drill(s,[(0,y*g,zb+5) for g in(1,-1) for y in(22,)]+[(0,0,zb+5)],11,14); return Part(drill(s,[(PB[i][0,3]-MID[0],PB[i][1,3]-MID[1],z1+1) for i in(0,1)],12.8,8),'paint_black')
def plate27():
    """накладка: уши под болты, середина с отогнутыми вниз кромками, охватывающими подушку"""
    z=hB+.02; s=ext(poly2([(-HW,-129),(HW,-129),(HW,129),(-HW,129)],14),4,z); lip=[XZ([(g*(HW),z+3.9),(g*(HW),z-13),(g*(HW-3),z-13),(g*(HW-3),z+3.9)][::-g],-WB_-4,WB_+4,.6) for g in(1,-1)]
    s=union(s,[x-union(box(200,8.5,40,at=(0,WB_+4,z-39.9),a='ccl'),box(200,8.5,40,at=(0,-WB_-4,z-39.9),a='ccl')) for x in lip]); return Part(drill(s,[(PB[i][0,3]-MID[0],PB[i][1,3]-MID[1],z+5) for i in(0,1)],12.8,12),'paint_black')
R35,B36,P27=rubber35(),bracket36(),plate27()
R35=Part(R35.bodies[0][0]-P27.bodies[0][0],'rubber')
CSH=lambda up: Part(rev([(9.3,0),(17,0),(20,2.2),(20,TC-1.2),(18.8,TC),(10.8,TC),(10.8,TC),(9.3,TC-.02)],48),'rubber',h=TC)
C24,C22=CSH(1),CSH(0); W12=fast.washer(12,do=36,t=3,di=12.8); LS=2*TC+(ZP1-ZP0); SP=Part(tube(18.4,12.8,LS-.1,.05,c=.6,ci=.4),'steel',h=LS)
# ════ установка ════
exS=lambda s: u1*s                                                         # вынос вдоль промежуточного вала (назад +)
E11=np.array([620.,430.,-260.])                                            # общий вынос заднего вала
def packs(J,ax,axis,e0):
    """два уха одного вала: стакан, уплотнение, крышка, пластина, болты; axis — направление вдоль вала (линия болтов)"""
    for g in(1,-1):
        d=ax*g; T=frame(J+d*RC,d,axis); Ti=frame(J+d*RC,-d,axis); e=np.asarray(e0,float)
        F.add(15,RNG,frame(J+d*17.65,d,axis),ex=e+d*45); F.add(13,CUP,Ti,ex=e+d*85); F.add(11,CV,T,ex=e+d*135); F.add(9,LK,T@Tr(0,0,2.85),ex=e+d*160); F.add(7,B6,[T@Tr(x,0,3.65) for x in(HB,-HB)],ex=e+d*195)
def jcross(J,a,b,vdir,e):
    z=np.cross(a,b); b=b if np.dot(z,vdir)>0 else -b; T=frame(J,np.cross(a,b),a); F.add(27,CR,T,ex=e); F.add(32,VA,T@Tr(0,0,13.02),ex=np.asarray(e,float)+unit(vdir)*55)
Y=np.array([0,1.,0])
# передний шарнир
T9f=frame(J1,-d1,(0,1,0)); e9=-u1*330.; ec=-u1*150.
F.add(25,FA,T9f,ex=e9); packs(J1,Y,-d1,e9); jcross(J1,Y,b1,-u1,ec); packs(J1,b1,u1,(0,0,0))
T_a=frame(o1,d1,(0,1,0)); F.add(24,A1,T_a,ex=e9-u1*70)
F.bolt_up([xT for xT in [frame(t[:3,3]+d1*(TA+7+.05),d1) for t in BF]],0,top=[19,22],ex=e9+u1*40,gap=2)
# вал, отражатель, подшипник с крышками, опора
F.add(37,S15,SH,ex=(0,0,0)); F.add(33,fast.grease(6,1),SH@SHN,ex=(0,0,90)); F.add(35,RFL,SH,ex=(0,0,0))
F.add(40,SL,SH@Tr(0,0,-28.6),ex=exS(175)); F.add(41,c17,SH,ex=exS(205)); F.add(42,BR,SH@Tr(0,0,-10),ex=exS(285)); F.add(45,c19,SH,ex=exS(375)); F.add(40,SL,SH@Tr(0,0,24.6)@Rx(180),ex=exS(420)); F.add(33,fast.grease(6,1),SH@NIP,ex=exS(190)+[0,0,-95])
F.add(70,R35,TS,ex=exS(560)); F.add(72,B36,TS,ex=exS(560)+[0,0,-90]); F.add(54,P27,TS,ex=exS(560)+[0,0,130])
eb=exS(560)+[0,0,130]
for t in PB:
    x,y=t[0,3],t[1,3]; B=lambda z,k=1: Tr(x,y,z)@(I() if k>0 else Rx(180)); z=ZP1+TC
    F.add(51,C24,B(ZP1+.02),ex=eb+[0,0,150]); F.add(48,C22,B(ZP0-.02,-1),ex=eb+[0,0,40]); F.add(49,SP,B(ZP0-TC),ex=eb+[0,0,85]); F.add(52,W12,B(z),ex=eb+[0,0,185]); F.add(53,F.P(53),B(z+3),ex=eb+[0,0,225])
    w=F.P(47); F.add(47,w,B(ZE-8.05,-1),ex=exS(560)+[0,0,-120]); F.add(46,F.P(46),B(ZE-8.05-w.info['h'],-1),ex=exS(560)+[0,0,-150])
F.add(55,SL28,SH,ex=exS(690)); F.add(56,RFR,SH,ex=exS(725)); F.add(58,N30,SH@Tr(0,0,40),ex=exS(765))
F.add(65,R34,SH@Tr(0,0,82.1),ex=exS(850)); F.add(62,W32,SH@Tr(0,0,86.15),ex=exS(885)); F.add(65,R34,SH@Tr(0,0,88.1),ex=exS(920)); F.add(62,W32,SH@Tr(0,0,92.15),ex=exS(955)); F.add(64,H33,SH@Tr(0,0,62),ex=exS(1000)); e31=exS(1040)
F.add(60,Y31,frame(J2,-u1,b1),ex=e31); jcross(J2,b1,c2,u2,e31); packs(J2,b1,-u1,e31)
# задний вал
T11=frame(J2,u2,c2); F.add(29,S11,T11,ex=E11); packs(J2,c2,u2,E11); packs(J3,c2,-u2,E11)
eq=E11+u2*150; jcross(J3,c2,dv,-d3,eq); ef=E11+u2*300; T9r=frame(J3,-d3,dv); F.add(25,FB_,T9r,ex=ef); packs(J3,dv,-d3,ef); F.add(24,A3,frame(o3,d3,dv),ex=ef+u2*70)
for t in BR_:
    F.add(21,F.P(21),frame(t[:3,3]+d3*(TA+7+.05),d3),ex=ef-u2*70); n=frame(t[:3,3]-d3*(13+.05),-d3); w=F.P(19); F.add(19,w,n,ex=ef+u2*125); F.add(17,F.P(17),n@Tr(0,0,w.info['h']),ex=ef+u2*155)
# ════ пропуски ════
F.skip(1,'ASM',of=[25,27,37,41,42,45,60,29,70,72]); F.skip(3,'ASM',of=[25,27,29,60]); F.skip(5,'ASM',of=[25,27,37]); F.skip(69,'ASM',of=[70,72,41,42,45,54])
for a,b in((8,7),(10,9),(12,11),(14,13),(16,15),(18,17),(20,19),(23,[21,22]),(26,25),(28,27),(30,29),(34,33),(36,35),(38,37),(50,49),(57,56),(59,58),(61,60),(63,62),(66,65),(67,65),(68,62),(71,70)): F.skip(a,'ALT',of=b,note='исполнение * (МЗА)')
F.skip(43,'ALT',of=[41,42,45],note='исполнение * (МЗА)'); F.skip(44,'ALT',of=[29,37],note='исполнение *; в исполнении ** балансировочные пластины приварены к трубам и входят в валы')
F.port('масленка шлицев',SH@SHN,'маслёнка шлицевого соединения на промежуточном валу, +Z наружу',d=6); F.port('вал',[frame(J1,u1,b1),frame(J2,u2,c2)],'центры переднего и среднего шарниров, +Z вдоль валов назад',D=76)
F.notes+=['Рис. 27: построено исполнение ** (АМЗ/КЗА); крестовина — подшипники Ø35, размах 98, шипы Ø22; трубы валов Ø76×3,2; шлицы 16×48×54 — по аналогии с ГАЗ-53',
 'Рис. 27: передний вал — %.0f мм между шарнирами и опорой, задний — %.0f мм между шарнирами; от фланца коробки до фланца моста %.0f мм; шлицы сидят на %.0f мм, запас хода вилки %.0f мм внутрь и %.0f мм наружу'%(LB,L2,np.linalg.norm(o3-o1),SPO,SPI,SPU),
 'Рис. 27: переходник 3306-2200094 — пластина с втулками, переводящая отверстия Ø14,5 фланцев КПП и моста (обе окружности Ø130) на болты М12×1,25: спереди втулки резьбовые (болты М12×22 без гаек), сзади гладкие (болты М12×32 с гайками), как распределён крепёж на чертеже']
F.view=[dict(dir='45,24',ex=1.0),dict(dir='45,24',ex=1.0,zoom='27.022*3.6',crop=(.0,.4,.42,1)),dict(dir='45,24',ex=1.0,zoom='27.070*3.2',crop=(.33,0,.9,.58)),dict(dir='45,24',ex=1.0,zoom='27.021*3.4',crop=(.5,.42,1,1))]
F.save()
