"""Рис. 29 — редуктор заднего моста: гипоидная пара 7×37 (i=5,29), стакан ведущей шестерни, дифференциал на 4 сателлитах, картер с крышками подшипников.
Оси рисунка — оси моста: X вперёд, Y влево, Z вверх, начало в середине моста (REAR_AXLE). Ось ведущей шестерни параллельна X и опущена на 40 мм; ведомая шестерня слева (+Y), зубьями вправо."""
import sys,os; sys.path.insert(0,os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from registry import *; from rot import *; from sdf import *; from layout import *
F=Fig(29); F.base=REAR_AXLE
# ════════ общие размеры и построители ════════
ZP=PINION[2]-WZ; XPF=PINION[0]+WB                                # ось и торец фланца ведущей шестерни в осях моста: Z=−40, X=+420
XR,XR2,RST=69.,84.,207.                                          # фланец картера: привалочная плоскость, площадки под гайки, радиус шпилек
ANG=[s*a for a in(13,33,51,68,100,118,138,168) for s in(1,-1)]   # 16 шпилек: угол от +Y к +Z; 17-е отверстие чертежа (0°) свободно
YZ=PLANES['yz']; PX=Tr(0,0,ZP)@YZ; PL=frame((0,0,0),(0,1,0),(1,0,0)); PR=frame((0,0,0),(0,-1,0),(1,0,0))      # местная Z → ось ведущей (+X); влево (+Y); вправо (−Y)
def pol(r,a,z=0): return (r*math.cos(math.radians(a)),r*math.sin(math.radians(a)),z)
def cx(d,x0,x1,y=0,z=ZP): return tf(cyl(d,x1-x0),frame((x0,y,z),(1,0,0),(0,1,0)))
def cy(d,y0,y1,x=0,z=0): return tf(cyl(d,abs(y1-y0)),frame((x,y0,z),(0,np.sign(y1-y0),0),(1,0,0)))
def E3(x,y=0,z=0): return (float(x),float(y),float(z))           # вектор выноса
def proxied(p,*t):
    """вычесть инструменты и из упрощённых тел (дальний вид, проверка)"""
    q=cut(p,*t); q.proxy=diff(p.proxy,*t); q.low=None if p.low is None else [(diff(b,*t),m) for b,m in p.low]; return q
# ════════ гипоидная пара ════════
D2=362.; B7,T7,D7=36.5,39.5,123.825; XS=209.                                 # наружный делительный Ø ведомой; подшипник 27911А: ширина внутреннего кольца, монтажная высота, наружный Ø; торец буртика ведущей
pk=dict(offset=ZP,beta=33,bore=208,back=15,pinion=dict(back=4)); T0=final_drive(7,37,D2,50,**pk)[2]
G0=lambda T: Tr(0,T[2,3],0)@frame((0,0,0),(0,-1,0),(1,0,0))     # тыл ведомой Y=T[2,3], зубья к −Y
X0=float(T0[0,3]); XB1=XS+B7; XB2=XB1+19.5; XE=XB2+B7; XN=386.; n15=fast.nut(30,2,S=46,m=20.5,kind='castle',mat='steel'); hN=n15.info['h']; XHOLE=XN+5+hN*.80      # кольца 209…245,5, втулка 19,5, 265…301,5; торец ступицы фланца; гайка; отверстие под шплинт
pin_,gear_,T1=final_drive(7,37,D2,50,**pk,top=[(35,23.5)],bot=[(74,XS-X0),(53.975,XE-XS-.3),(52,80.4,dict(spline=(52,2),run=9)),(30,37.4,dict(thread=2))])
_g=gear_.bodies[0][0]; _iv=np.linalg.inv(T1); _tq=np.linalg.inv(G0(T1)@T1); _roll=lambda f: _tq@Rot((1,0,0),-f,(0,0,ZP))@Rot((0,1,0),-f*7/37)@G0(T1)      # ведомая в осях ведущей, когда пара повёрнута на f° ведущей
_tool=union(*[(tf(_g,_roll(f)@Rz(q))^box(260,260,150,(0,0,-20),a='ccl')).simplify(.03) for f in np.arange(8)*360/56 for q in(-.05,.05)])      # обкатка: впадины ведущей добираются по зубу ведомой за полный шаг зацепления, чтобы пара проворачивалась без врезаний
pin_=proxied(pin_,*[tf(_tool,Rz(360/7*j)) for j in range(7)])
YB=float(T1[2,3]); Tp=G0(T1)@T1; b_=pin_.bodies[0][0].bounding_box(); ctr=rev([(0,.01),(5,.01),(5,0),(2.2,-4.9),(2.2,-8),(0,-9)],12)
pinion=proxied(pin_,tf(ctr,frame((0,0,b_[2]),(0,0,-1))),tf(ctr,Tr(0,0,b_[5])),tf(cyl(5.5,60,-30,n=12),np.linalg.inv(Tp)@Tr(XHOLE,0,ZP)))
WEB=(56.,67.); RB,RV=84.,118.5; A12=[15+30*i for i in range(12)]  # полотно ведомой по Y; радиусы болтов чашек и заклёпок; азимуты
gt=[rev([(0,-1),(150,-1),(149,YB-WEB[1]),(0,YB-WEB[1])],72),rev([(0,YB-WEB[0]),(128.3,YB-WEB[0]),(130.1,YB-WEB[0]+1.6),(130.7,YB-WEB[0]+7),(131.2,31),(139.5,40.5),(139.5,60),(0,60)],72),many(cyl(12.4,99,-9),[pol(RV,a) for a in A12]),cyl(208,60,-1,n=96)]
F.add(47,proxied(gear_,gt).tf(G0(T1)),mat='steel',ex=E3(0,493,425)); F.add(12,pinion,Tp,mat='steel_bright',ex=E3(548))
# ════════ ведущий вал: подшипники, стакан, крышка, фланец ════════
XC,XH=293.,276.8; out1,out2=XS+T7,XE-T7                          # передний торец стакана; передняя плоскость картера; упорные торцы наружных колец 248,5 и 262
F.add(13,brg('27911А',d=53.975,D=D7,B0=T7,B=B7,C=29.5),[frame((XS,0,ZP),(1,0,0),(0,1,0)),frame((XE,0,ZP),(-1,0,0),(0,1,0))],ex=[E3(780),E3(1111)])
XJ=102.4; F.add(11,brg('102307М'),frame((XJ,0,ZP),(1,0,0),(0,1,0)),ex=E3(464))
RC,AC=86.,0.; Q8=[pol(RC,AC+45*i) for i in range(8)]; holes8=lambda d,h=60: [cyl(d,2*h,-h,n=16).translate(q) for q in Q8]      # 8 болтов стакана М12 на Dц=172
lobe=flange_outline([Tr(*q) for q in Q8],27,body=176,hull=False,r=14).simplify(.12)        # фестончатый контур стакана, прокладок и крышки
def cup8():
    """стакан: посадка Ø144, гнёзда двух подшипников с перегородкой, окна для масла"""
    s=union(rev([(0,213),(71,213),(72,214.5),(72,XH+1.2),(0,XH+1.2)],72),tf(bevel(lobe,XC-XH-1.2,c=1.2,cb=1),Tr(0,0,XH+1.2)))
    s=diff(s,rev([(0,212),(63,212),(D7/2,215),(D7/2,out1),(54,out1),(53,out1+2),(53,out2-2),(54,out2),(D7/2,out2),(D7/2,XC-2),(63,XC+1),(0,XC+1)],72),holes8(12.8,400))
    return diff(s,[tf(ext(slot2(26,13),40),Rz(a)@frame((50,0,(out1+out2)/2),(1,0,0),(0,1,0))) for a in(90,210,330)])
F.add(14,tf(cup8(),PX),mat='cast_iron',ex=E3(920))
F.add(10,Part(ext(lobe-circ2(144.6,n=60),.6)-union(holes8(12.8)),'steel',h=.6),[PX@Tr(0,0,XH+.6*i) for i in(0,1)],ex=[E3(158),E3(186)])
F.add(15,Part(tube(68,54.1,19.5,c=.6),'steel_bright',h=19.5),PX@Tr(0,0,XB1),ex=E3(1045)); F.add(16,Part(tube(76,52.3,4,c=.5),'steel',h=4),PX@Tr(0,0,XE),ex=E3(1178))
F.add(17,Part(ext(lobe-circ2(127.5,n=60),.8)-union(holes8(12.8)),'paronite',h=.8),PX@Tr(0,0,XC),ex=E3(1284))
XK=XC+13.; XO=328.                                               # крышка: площадки под болты; торец под отражатель
def cover12():
    s=union(tf(bevel(lobe,XK-XC-2.,c=1.6),Tr(0,0,XC+.8)),[cyl(25,3,XK-3.2,c2=.8,c=0).translate((*q[:2],0)) for q in Q8],rev([(0,XC+2),(72.5,XC+2),(72.5,XK-2.6),(71,XK-1),(71,XK+3.2),(69.2,XK+5),(59.4,XK+5),(57.4,XK+7),(56.8,XO-2),(55,XO),(0,XO)],72))
    return diff(s,rev([(0,XC),(58,XC),(57,XE+6.6),(44,XE+7),(39.5,XE+8.5),(39.5,XO-15),(45,XO-13),(45,XO-1),(46,XO+1),(0,XO+1)],64),holes8(12.8,400))
F.add(18,tf(cover12(),PX),mat='cast_iron',ex=E3(1415)); F.add(19,oil_seal(65,90,12,dust=True,case='metal'),frame((XO-.5,0,ZP),(-1,0,0),(0,1,0)),ex=E3(1535))
RF=65.; EAR=[pol(RF,45+90*i) for i in range(4)]         # отверстия под кардан
def flange14():
    """фланец со шлицами 52×2, выточкой под гайку, центрирующей выточкой и напрессованным отражателем"""
    ear=flange_outline([Tr(*e) for e in EAR],35,body=104,hull=False,r=60).simplify(.1)
    s=union(rev([(0,XE+4),(30.5,XE+4),(32.5,XE+6),(32.5,XO+4),(39,XO+4),(39,XO+17),(41,XO+22),(43.5,XPF-34),(47,XPF-12.5),(0,XPF-12.5)],56),tf(bevel(ear,13,c=1.4,cb=1.4),Tr(0,0,XPF-13)))
    s=diff(s,tf(spline_cut((52,2),XN-XE,XE+4),Rz(aS)),rev([(0,XN),(33,XN),(35.5,XN+3),(36.5,XPF+1),(0,XPF+1)],48),rev([(0,XPF-3),(47.5,XPF-3),(48.2,XPF+1),(0,XPF+1)],56),[cyl(14.5,40,n=16).translate((*e[:2],XPF-30)) for e in EAR])
    rf=tf(rev_sheet([(39,XO+9.4),(60.4,XO+9.4),(60.4,XO-9)],1.6,3),PX); return asm(('Фланец',tf(s,PX),'forged'),('Отражатель',rf,'zinc',(-45,0,0)),proxy=union(tf(s-cyl(50.1,XN-XE,XE+3),PX),rf))
v_=np.linalg.inv(PX)[:3,:3]@Tp[:3,0]; aS=math.degrees(math.atan2(v_[1],v_[0]))              # азимут шлица ведущей в осях вала
F.add(20,flange14(),ex=E3(1630))
w15=tube(58,31,5,c=.6); FN=frame((XN,0,ZP),(1,0,0),(0,0,1))
F.add(21,asm(('Шайба',w15,'steel',(0,0,-25)),('Гайка',named(n15,'Гайка'),None,(0,0,25),Tr(0,0,5)),proxy=union(w15,n15.proxy.translate((0,0,5))),kind='nut',h=hN+5),FN,ex=E3(1790))      # гайка вместе с шайбой: на чертеже шайба без номера, строки в таблице нет
F.add(22,fast.cotter(5,56,bend=1,hole_l=47.6,mat='steel'),frame((XHOLE,0,ZP+23.7),(0,1,0),(0,0,-1)),ex=E3(1790,0,95))
w18=fast.spring_washer(12,'N'); b17=fast.bolt(12,50,1.25); at8=[PX@Tr(*q[:2],XK) for q in Q8]
F.add(24,w18,at8,ex=E3(1490)); F.add(23,b17,[t@Tr(0,0,w18.info['h']) for t in at8],ex=E3(1560))
# ════════ дифференциал ════════
UY,UZ=63.,425.; UP=np.array([0,UY,UZ])                           # общий вынос дифференциала на чертеже
sd=bevel_gear(5.5,22,11,20,spline=(52,2.5),hub=(74,36)); st=bevel_gear(5.5,11,22,20,bore=30,sphere=True); ap=sd.info['apex']; A_,W_=diff_frames(sd,st,4); DF=Tr(0,-ap,0)@PL
YS,TW,RS=ap-36.,2.0,68.1; FS=[DF@A_[0],DF@A_[1]@Rz(-5*360/22 if abs((DF@A_[1]@Rz(-5*360/22))[0,0])<1e-6 else 5*360/22)]      # левая повёрнута на 5 зубьев: выступ шлица приходит на вертикаль, и фланцы обеих полуосей встают одинаково; спинка полуосевой шестерни |Y|; опорная шайба; сфера сателлита; рамки правой и левой шестерён
F.add(26,sd,FS,mat='steel_bright',ex=[E3(0,UY-66,UZ),E3(0,UY+76,UZ)])
stb=asm(('Сателлит',Part(st.bodies),None),('Втулка',rev([(13.05,.4),(15,.2),(15,21),(13.05,21)],24),'bronze',(0,0,45)),proxy=st.proxy,kind='gear'); Ws=[DF@w for w in W_]; RAD=[unit(w[:3,3]) for w in Ws]
F.add(34,stb,Ws,ex=[tuple(UP+118*r) for r in RAD]); arc_=lambda R,a,b: [(R*math.sin(t),R*math.cos(t)) for t in np.linspace(math.asin(a/RS),math.asin(b/RS),5)]
F.add(33,Part(rev(arc_(RS+.05,13.4,27.5)+arc_(RS+2.05,27.5,13.4),32),'bronze'),[frame((0,0,0),r) for r in RAD],ex=[tuple(UP+190*r) for r in RAD])
def spider():
    """крестовина: кольцо и четыре шипа Ø26 с лысками для смазки втулок"""
    s=union(tf(tube(84,54,27,-13.5,c=2.5,ci=1.5),PL),[tf(cyl(25.95,64,32,c=0,c2=1.2,n=32),frame((0,0,0),r)) for r in RAD])
    return diff(s,[tf(union(box(9,60,29,(14.2,0,41.6),a='ccl'),box(9,60,29,(-14.2,0,41.6),a='ccl')),frame((0,0,0),r,(0,1,0))) for r in RAD],tf(cyl(54,60,-30),PL))
F.add(35,spider(),mat='steel_bright',ex=tuple(UP))
F.add(27,Part(tube(114,79,TW,c=.3),'steel',h=TW),[PR@Tr(0,0,YS+.03),PL@Tr(0,0,YS+.03)],ex=[E3(0,UY-211,UZ),E3(0,UY+213,UZ)])
YH=112.; HT,HS,NZ,NS=46.,14.,77.,60.; SH=[45,135,225,315]; LG=[a for a in A12 if a not in SH]      # торец чашек под подшипник |Y|; площадки головок длинных и коротких болтов; гайки: на фланце и в карманах; азимуты коротких и длинных
at_=lambda r,L,z: [pol(r,a,z) for a in L]
def bored(s):
    """общая расточка чашек: сфера сателлитов, гнездо и ступица полуосевой шестерни, половинки гнёзд крестовины, болты"""
    s=s.cut(ball(2*(RS+2.12),n=64)^box(300,300,200,(0,0,-2)),cyl(2*57.6,YS+TW+.1-20,20),cyl(74.4,YH-25-YS,YS),cyl(62,300,20)).cut([tf(cyl(26.05,60,56,n=32),frame((0,0,0),pol(1,90*i),(0,0,1))) for i in range(4)])
    return s.cut([cyl(14.4,300,-60,n=14).translate(q) for q in at_(RB,A12,0)])
def cup22():
    """правая чашка: фестончатый фланец, 8 высоких и 4 низких бобышки, окна смазки, шейка Ø75"""
    b=srev([(0,-2),(100,-2),(100,HS),(84,HS+5),(76,34),(66,54),(54,88),(48,104),(48,YH+2),(0,YH+2)]); s=sunion(b,[scyl(27,HT+3,-2,1.5).mv(*q) for q in at_(RB,LG,0)],k=5)
    s=sunion(s,rib((79,0,30),(44,0,102),7,9,up=(1,0,0),r=2.5).ring(4),k=4); s=sunion(s,scyl(80,34.5,YH-1,.8),k=1.5).face(Rx(180))
    s=s.cut(tube(260,195,80,-20,n=96),[cyl(29,80,-20,n=36).translate(q) for q in at_(104,[a for a in range(0,360,30) if a%90],0)])      # фестоны фланца между болтами
    s=s.cut([cyl(27.5,80,HS,n=20).translate(q) for q in at_(RB,SH,0)],[cyl(33,80,HT,n=28).translate(q) for q in at_(RB,LG,0)],[tf(cyl(30,80,30,n=24),frame((0,0,6),(*pol(1,a)[:2],.80))) for a in SH])
    return bored(s.cut(tube(200,80,60,YH)))
def cup38():
    """левая чашка: фланец с заклёпками под ведомую шестерню, 12 рёбер к шейке подшипника"""
    b=srev([(0,-2),(97,-2),(97,55),(104,55),(104,WEB[1]-1),(148.5,WEB[1]-1),(148.5,NZ),(74,NZ),(64,86),(52,106),(48,YH+2),(0,YH+2)]); b=sdiff(b,scyl(24,34,19,3).mv(103).ring(12),k=2)
    s=sunion(b,sprism([(40,70),(146.5,70),(146.5,80.5),(72,95),(52,110),(40,110)],7.5,-3.75,2).tf(PLANES['xz']).ring(12),k=3.5); s=sunion(s,scyl(80,34.5,YH-1,.8),k=1.5).face(Rx(180))
    s=s.cut([cyl(29.5,30,NZ,n=24).translate(q) for q in at_(RB,LG,0)],[cyl(29.5,60,NS,n=24).translate(q) for q in at_(RB,SH,0)],[cyl(12.4,60,50,n=12).translate(q) for q in at_(RV,A12,0)],[cyl(24.5,40,NZ,n=20).translate(q) for q in at_(RV,A12,0)])
    return bored(s.cut(tube(200,80,60,YH),tube(400,207.7,20.04,WEB[1]-20.04)-cyl(207.6,20,WEB[1]-20)))
def casting(o,mat,res,tris,tl=1500,far=None):
    """отливка с упрощённым видом для показа издали"""
    p=o.part(mat,res=res,tris=tris); p.low=[((far or SDF(o.n,o.st)).cast(res=2.4*res,tris=tl),mat)]; return p
F.add(28,casting(cup22(),'cast_iron',1.6,5200,900),PR,ex=E3(0,UY-367,UZ)); F.add(45,casting(cup38(),'cast_iron',2.2,6000,1200),PL,ex=E3(0,493,425))
F.add(46,fast.rivet(12,36,'round',grip=NZ-WEB[0],mat='steel_dark'),[PL@Tr(*q) for q in at_(RV,A12,NZ)],ex=E3(0,493,425)); n14=fast.nut(14,1.5,kind='lock')
F.add(32,fast.bolt(14,140,1.5,mat='steel_dark'),[PR@Tr(*q) for q in at_(RB,LG,HT)],ex=E3(0,UY-600,UZ)); F.add(29,fast.bolt(14,90,1.5,mat='steel_dark'),[PR@Tr(*q) for q in at_(RB,SH,HS)],ex=E3(0,UY-560,UZ))
F.add(44,n14,[PL@Tr(*q) for q in at_(RB,LG,NZ)+at_(RB,SH,NS)],ex=E3(0,UY+640,UZ))
b24=brg('7516А'); F.add(30,b24,[PR@Tr(0,0,YH),PL@Tr(0,0,YH)],ex=[E3(0,UY-520,UZ),E3(0,UY+725,UZ)])
YN=YH+b24.info['T']+.05; HN=12.; YP=(114.,160.); MN=(144,2.0)    # регулировочная гайка М144×2: начало, ширина; ширина опор подшипников по |Y|
F.add(31,Part(diff(fast.rod(*MN,HN,c0=1.2,c1=1.2),cyl(112,60,-20),cyl(115,4,HN-1.5),[box(9,9,40,(60,0,-10),a='ccl').rotate((0,0,20*i)) for i in range(18)]),'steel',h=HN),[PR@Tr(0,0,YN),PL@Tr(0,0,YN)],ex=[E3(0,UY-640,UZ),E3(0,UY+835,UZ)])
# ════════ картер ════════
def sx(d,x0,x1,y=0,z=0,r=0,d2=None): return scyl(d,x1-x0,0,r,d2).tf(frame((x0,y,z),(1,0,0),(0,1,0)))                      # поле-цилиндр вдоль X
def sy(d,y0,y1,x=0,z=0,r=0): return scyl(d,abs(y1-y0),0,r).tf(frame((x,y0,z),(0,1 if y1>y0 else -1,0),(1,0,0)))          # … вдоль Y
half=lambda x,s: splane(frame((x,0,0),(s,0,0)))                  # полупространство X<x (s=+1) или X>x (s=−1)
YW=(102.,111.); BC,ZC,PC=133.,86.,152.; THR=(158.,-36.)          # стенка у ведомой шестерни |Y|; болты крышек |Y|,|Z|; штифты |Y|; опорный болт (X,Z)
_tn=union(fast.tap(*MN,YP[1]-YN+1.),rev([(0,YP[1]-YN-1.2),(70.8,YP[1]-YN-1.2),(73,YP[1]-YN+1),(0,YP[1]-YN+1)],48))
def seat(s): return union(cy(140.04,s*112.5,s*(YN+.2)),tf(_tn,(PL if s>0 else PR)@Tr(0,0,YN)))                          # расточка под подшипник и резьба под гайку
def lug(s,x0,x1,z,r=5): return sprism(slot2(YP[1]-YP[0],40),x1-x0,x0,r).tf(YZ).mv(0,s*(YP[0]+YP[1])/2,z)                 # колонка под болт крышки со штифтом
def housing3(hollow=True):
    """литьё: колокол над главной парой, выступ над ведомой шестерней, горловина стакана, фланец, опоры дифференциала, перемычка заднего подшипника, рёбра слева"""
    S=[(80,CrossSection.batch_hull([circ2(382),circ2(130,(-153,8))])),(128,CrossSection.batch_hull([circ2(328,(0,-6)),circ2(150,(-96,-1))])),(168,circ2(270,(0,-20))),(206,circ2(186,(0,ZP)))]
    bell=sloft(S,smooth=True).tf(YZ); hump=sinter(sy(414,-40,100),sprism(poly2([(70,-27),(150,-23),(167,68),(164,94),(70,94)],11),230,40))
    o=sinter(sunion(sunion(bell,sinter(sy(2*(D2/2+14.5),10,94,r=10),half(62,-1)),k=8),hump,k=2),splane(frame((0,YW[1],0),(0,1,0))),k=5); o=sunion(o,sx(166,182,262,0,ZP),k=12); o=sunion(o,sx(200,258,280,0,ZP,r=3),sx(458,66,XR2,r=2.5),k=5)
    ci=sinter(sloft([(56,circ2(384)),(80,circ2(370)),(128,circ2(308,(0,-6))),(168,circ2(250,(0,-20))),(206,circ2(166,(0,ZP)))]).tf(YZ),splane(frame((0,YW[0],0),(0,1,0))),half(199,1),sx(372,50,210),k=5)
    core=sunion(ci,sinter(sy(2*(D2/2+6.5),-20,82.5,r=4),half(60,-1)),sx(128,118,200,0,ZP),k=5); env=bell.offset(-3); out=o; o=o.core(core).bake() if hollow else o; A=[]; IN=[]      # hollow=False — без полости, для вида издали; IN — опоры внутри колокола, A — снаружи
   
    for s in(1,-1):
        ring=sinter(sy(174,s*YP[0],s*YP[1],r=3),half(-3,-1)); wb=lambda x,h: sbox(x-20,18,h,4,at=(20,s*137,0),a='lcc')
        (A if s>0 else IN).append(sunion(ring,*([lug(s,-3,81,z) for z in(ZC,-ZC)]+[wb(81,150)] if s>0 else [sinter(q,sunion(env,half(92,1))) for q in(lug(s,-3,118,ZC),lug(s,-3,118,-ZC),wb(150,196))]),k=6))
    IN.append(sunion(sx(106,101.3,124.6,0,ZP,r=2.5),sinter(sdiff(sprism([(14,8),(-190,60),(-190,-150),(-60,-190),(14,-190),(14,-90)],15,104,4),scyl(44,60,90,3).mv(-92,-62)).tf(YZ),env),k=7))
    co2=core.offset(4)      # рёбра начинаются в толще стенки, не выступая в полость
    pl=lambda z,y1,x1,t=10: sdiff(sprism([(76,YW[0]+1),(76,y1),(94,y1),(x1,106),(x1,90)],t,z-t/2,2),co2)
    A+=[pl(76,196,182),pl(11,206,196),pl(-76,200,186),sbox(20,9,150,2.5,at=(80,158,0),a='lcc'),scyl(46,30,70,3).mv(101,160)]
    A+=[sy(50,YW[0]-3,135,*THR,r=3),sy(42,YW[0]-12,YW[0]+2,*THR),sdiff(sbox(74,14,9,2.5,at=(188,81,11),a='llc'),co2),sdiff(sprism([(262,ZP+60),(262,ZP+97),(222,ZP+97),(176,ZP+72)],17,-8.5,3).tf(PLANES['xz']),co2),sdiff(sbox(38,17,50,3.5,at=(80,16.5,202),a='lcc'),co2),sdiff(sy(46,-66,-112,196,-8,r=3),co2)]
    return sunion(sinter(sunion(o,*IN,k=5),sunion(out,half(72,1))),*A,k=5)      # галтели внутренних опор не выступают на наружную поверхность
ST=[frame((XR2,*pol(RST,a)[:2]),(1,0,0),(0,0,1)) for a in ANG]; Tt=frame((THR[0],135,THR[1]),(0,1,0),(0,0,1)); Tpl=frame((196,-112.05,-8),(0,-1,0),(0,0,1)); XZ4=[(s,z) for s in(1,-1) for z in(ZC,-ZC)]
hs=housing3().face(frame((XH,0,ZP),(1,0,0)),214).face(frame((0,0,0),(-1,0,0))).cut(tf(tube(480,385,30,n=96),frame((XR,0,0),(-1,0,0))))          # привалочные плоскости; центрирующий поясок Ø385
hs=hs.drill(ST+[frame((XR2,RST,0),(1,0,0))],15,30).cut([tf(cyl(33,60),frame((XR2+.05,*t[1:3,3]),(1,0,0))) for t in ST if t[1,3]<175])
hs=hs.cut(tf(tube(2*D2/2+11,2*127.3,56,n=96),frame((0,25.,0),(0,1,0),(1,0,0))),cx(144.2,196,300),cx(80.04,99,126),cx(110,122.7,140),box(32,14,90,at=(112,56.6,ZP),a='ccc'),seat(1),seat(-1),tube(60,40,14).transform(frame((THR[0],YW[0]-13.5,THR[1]),(0,1,0))[:3,:4]))      # простор зубьям ведомой у прилива заднего подшипника; гнёзда; проход заклёпкам и торцам зубьев ведущей у прилива; поясок Ø40 под кольцо маслоуловителя
hs=hs.tapped([PX@Tr(*q[:2],XH) for q in Q8],12,1.25,24,thread=False).tapped([frame((XR2,*pol(RST,a)[:2]),(1,0,0)) for a in(153,-153)],14,1.5,20,thread=False)      # болты стакана; два отверстия под болты-съёмники
hs=hs.tapped([frame((0,s*BC,z),(-1,0,0)) for s,z in XZ4],18,1.5,46,thread=False).cut([tf(cyl(9.98,12.5,-12),frame((0,s*PC,z),(-1,0,0))) for s,z in XZ4])
LB=135+16+7-YB-.3; hs=hs.cut(tf(fast.tap(24,2,58).translate((0,0,27.5-LB)),Tt),tf(rev([(0,-12),(13.2,0),(13.2,1),(0,1)]),Tt),tf(fast.tap(26,1.8,30).translate((0,0,-29.5)),Tpl),tf(cyl(38,40),Tpl)).drill([frame((106,30,206),(0,1,0))],11,40)
F.add(9,casting(hs,'paint_frame',2.7,18000,2200,far=housing3(False)))
# ── крышки подшипников дифференциала, штифты, болты, стопоры ──
HB=62.; CX=-960.                                                 # высота бобышек крышки; вынос назад
def cap31():
    s=sunion(sinter(sy(176,*YP,r=4),half(3,1)),*[lug(1,-HB-2,3,z,7) for z in(ZC,-ZC)],k=7); s=sunion(s,sbox(26,22,96,4,at=(-101,149,0),a='lcc'),k=5)
    s=s.face(frame((0,0,0),(1,0,0))).face(frame((0,YP[1],0),(0,1,0))).face(frame((0,YP[0],0),(0,-1,0))).drill([frame((-HB,BC,z),(-1,0,0)) for z in(ZC,-ZC)],19,cb=(37,0))
    return s.cut([tf(cyl(9.98,12.5,-12),frame((0,PC,z),(1,0,0))) for z in(ZC,-ZC)]).tapped([frame((-92,YP[1],z),(0,1,0)) for z in(13,-13)],8,1.25,14,thread=False).cast(res=1.9,tris=1500)
c0=cap31(); cap=lambda s: Part(diff(c0 if s>0 else c0.mirror((0,1,0)),seat(s)),'cast_iron')
def lock32():
    """стопорная пластина болта: язычок отогнут на грань головки, второй — на бобышку крышки"""
    p=ext(circ2(35)+rect2(20,15.5,0,(0,7.75))+rect2(25,20,0,(-12.5,0)),1.6); return Part(union(p,box(20,1.8,10,(0,14.6,0),a='ccl'),box(1.6,20,10,(-24.2,0,1.6),a='cch'))-cyl(19,20,-10),'zinc',kind='washer',h=1.6)
def stop34():
    """стопор гайки: лапка с усиком, входящим в паз гайки"""
    c=poly2([(-101,-21),(-84,-21),(-70,-9),(-70,-3.9),(-54,-3.9),(-54,3.9),(-70,3.9),(-70,9),(-84,21),(-101,21)],2.5); return Part(diff(ext(c,4)+box(9.5,7.8,9.5,(-58.8,0,-6.5),a='ccl'),[cyl(8.6,20,-10).translate((-92,z,0)) for z in(13,-13)]),'steel_dark',h=4)
l32,s34=lock32(),stop34(); s35=Part(diff(union(ext(rect2(16,42,3,(-92,0)),1.2),[box(12,1.2,6.5,(-92,z,0),a='ccl') for z in(20.4,-20.4)]),[cyl(8.6,20,-10).translate((-92,z,0)) for z in(13,-13)]),'zinc',h=1.2)
b33,b36,p30=fast.bolt(18,100,1.5,mat='steel_dark'),fast.bolt(8,12,1.25),fast.pin(9.95,22,mat='steel_bright')
for s in(1,-1):
    F.add(38,cap(s),ex=E3(CX)); q=(PL if s>0 else PR)@Tr(0,0,YP[1]+.02)
    for z in(ZC,-ZC): t=frame((-HB,s*BC,z),(-1,0,0),(0,0,-np.sign(z))); F.add(39,l32,t,ex=E3(CX-62)); F.add(40,b33,t@Tr(0,0,1.6),ex=E3(CX-155)); F.add(37,p30,frame((-11,s*PC,z),(1,0,0)),ex=E3(CX+150))
    F.add(41,s34,q,ex=E3(CX,s*62)); F.add(42,s35,q@Tr(0,0,4),ex=E3(CX,s*112)); F.add(43,b36,[q@Tr(-92,z,5.2) for z in(13,-13)],ex=E3(CX,s*155))
# ── опорный болт ведомой шестерни, пробка, маслоуловитель ──
F.add(7,Part(union(rev([(0,-LB),(7.5,-LB),(9.5,-LB+1.5),(9.5,-LB+6),(10.4,-LB+7),(0,-LB+7)],24),fast.rod(24,2,LB-6.5,c0=1.6,c1=1.6).translate((0,0,-LB+6.5)),ext(rect2(14,14,2),9,-.5)),'steel',kind='stud',d=24),Tt@Tr(0,0,23),ex=E3(0,275))      # зазор 0,3 мм до тыла шестерни; хвостовик под ключ 14
F.add(8,fast.nut(24,2,m=16,mat='steel'),Tt,ex=E3(0,180)); F.add(25,fast.plug_cone(26,17,hexin=12),Tpl@Tr(0,0,.4),mat='steel_dark',ex=E3(0,-110))
def scoop41():
    """маслоуловитель: кольцо на пояске бобышки опорного болта и лоток, собирающий масло с тыла ведомой шестерни"""
    y0,y1,zb,zt=86.6,100.,THR[1]+22.,THR[1]+45.; plan=ext(poly2([(120,70),(171,70),(183,85.8),(183,91),(170,101.5),(120,101.5)]),80,-50)
    tr=on('yz',ext(strip2([(y0,zt),(y0,zb),(y1,zb),(y1,zt)],1.8,2.5),64)).translate((131,0,0))^plan; fins=[box(64,1.5,4,(131,y,zb),a='lcl')^plan for y in(90.8,95.6)]
    ring_=diff(tf(ext(rect2(52,47,9,(0,2.6)),11.6),frame((THR[0],YW[0]-11.8,THR[1]),(0,1,0),(1,0,0))),cy(40.1,80,110,*THR))
    return asm(('Лоток',diff(diff(union(tr,fins,box(24,9,14,(THR[0],96,THR[1]+15.),a='ccl')^box(90,40,40,(150,95,zb+.5),a='cch')),cy(41,80,110,*THR)),ring_),'zinc',(0,0,45)),('Кольцо',ring_,'zinc'))
F.add(48,scoop41(),ex=E3(-285,-30))
for k,o in((1,[47,12,9]),(2,[12,13,14,20]),(3,[9,38,40]),(4,[12,47]),(5,[18,19]),(6,[28,45,35,34,26]),(36,[38,37])): F.skip(k,'ASM',of=o)
# ── посадочные места ──
F.port('фланец',frame((XPF,0,ZP),(1,0,0),(0,1,0)),'торец фланца ведущей шестерни под кардан; центрирующая выточка Ø95 глубиной 3, гайка вала утоплена',D=95,depth=3,t=13)
F.port('фланец болты',[PX@Tr(*e[:2],XPF) for e in EAR],'4 отверстия Ø14,5 под М14×1,5 (через переходник — М12×1,25), Dц=130, под углом 45°',d=14,P=1.5,hole=14.5,Dc=130,t=13)
F.port('картер моста',frame((XR,0,0),(-1,0,0),(0,1,0)),'привалочная плоскость к кольцу картера моста (между ними прокладка 1 мм)',D=458)
F.port('шпильки картера',ST,'площадки под гайки шпилек крепления редуктора, отверстия Ø15',d=14,P=1.5,t=XR2-XR)
F.port('шлицы полуоси',[FS[1],FS[0]],'полуосевые шестерни (левая, правая): +Z к середине моста, +X — по выступу шлица 52×2,5',d=52,m=2.5,apex=ap)
F.port('проушина',frame((106,25,206),(0,1,0),(1,0,0)),'ушко на картере редуктора, отверстие Ø11 вдоль Y — тройник/кронштейн шлангов задних тормозов',d=11,t=17)
F.notes+=['Гипоидная пара 7×37 (i=5,286), наружный Ø ведомой 362 мм, смещение ведущей вниз 40 мм — по PINION; модуль и угол спирали подобраны','Подшипники по обозначениям ЗИЛ — по таблице руководства: 306500-П = 27911А (53,975×123,825×39,5), 306447-П = 102307М (35×80×21), 485437-П = 7516А (80×140×35,25); манжета 486420-П = 65×90×12','Шайба под гайкой фланца (на рис. 29 без номера, строки в таблице нет) построена вместе с гайкой поз. 15','Из набора регулировочных прокладок поз. 4 поставлены две по 0,6 мм; распорная втулка поз. 9 — 19,5 мм','Дифференциал: модуль 5,5 мм, числа зубьев 11 и 22; болты чашек М14×1,5 длиной 140 и 90, заклёпки Ø12']
F.view=dict(dir='45,35',ex=1.0)
if __name__=='__main__': F.save()
