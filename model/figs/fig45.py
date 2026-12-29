"""Рис. 45 — пневмокомпрессор А29.05.000 на площадке крышки распределения.
Местные оси (u,v,w): u — вдоль коленвала к крышке подшипника (назад по машине), v — вправо по машине (к блоку), w — вверх; начало — ось коленвала на оси цилиндра."""
import sys,os; sys.path.insert(0,os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from registry import *; from layout import *; from rot import *; from sdf import *; import hyd
F=Fig(45); F.base=ENGINE
PAD=port(2,'компрессор',F.base)[0][:3,3]; PB=[t[:3,3] for t in port(2,'компрессор болты',F.base)]; OILP=port(2,'маслоподвод компрессора',F.base)[0]; WIN=port(2,'маслослив компрессора',F.base)[0][:3,3]; TD=port(5,'шестерня тнвд малая',F.base)[0]; DRV=TD[:3,3]      # площадка, болты, окно; ведущий венец z=37 шестерни ТНВД
M_,ZD,ZI,ZC=2.5,37,30,38; AD,AC=M_*(ZD+ZI)/2+.3,M_*(ZI+ZC)/2+.2      # прямозубые m=2,5; межосевые с боковым зазором
YI=PAD[1]; ZI0=DRV[2]+math.sqrt(AD**2-(YI-DRV[1])**2); DV=35.; ZC0=ZI0+math.sqrt(AC**2-DV**2); XC,YC=DRV[0]+9+24,YI+DV
C=Tr(XC,YC,ZC0)@Rz(180); L=lambda p: pt(np.linalg.inv(C),p)          # точка двигателя → местная
WI=ZI0-ZC0; TG=1.0; WB=PAD[2]+TG-ZC0                                 # ось промежуточной шестерни; нижняя плоскость картера
BB=[L(p) for p in PB]; HB=[(b[0],b[1]) for b in BB]                   # три шпильки и болт (последний)
WO=tuple(L(WIN)[:2])                                                  # середина окна площадки
fu=lambda u,v=0,w=0,s=1: frame((u,v,w),(s,0,0),(0,s,0))               # ось вдоль ±u
cu=lambda D,u0,u1,v=0,w=0,**k: tf(cyl(D,u1-u0,**k),fu(u0,v,w))
fv=lambda u,v,w,s=1: frame((u,v,w),(0,s,0),(0,0,1))
G0,G1=13.,35.                                                         # шестерни по u (середина — против венца z=37)
TG_=lambda T,p: math.degrees(math.atan2(*(np.linalg.inv(T)@np.array([*p,1.]))[[1,0]])); US_=-7.                # азимут точки в осях рамки; начало оси промежуточной шестерни
UC=56.; UF=-46.                                                       # плоскость крышки; задний торец
WT=57.; R,LR=19.,100.; TH=math.radians(35); PIN=(R*math.sin(TH),R*math.cos(TH)); WP=PIN[1]+math.sqrt(LR**2-PIN[0]**2); BETA=math.degrees(math.asin(PIN[0]/LR))
WCYL=R+LR+36+.5+0; ST=[(x,y) for x in(38,-38) for y in(38,-38)]; CS=[(v,w) for v in(-44,44) for w in(-44,44)]
SH=[(-14.,49.5)]
# ═════ картер ═════
def crankcase():
    side=[(51,WT-6),(55.5,WT-12),(59,36),(61.3,24),(62.4,10),(62.6,-4),(61.8,-20),(60.6,-36),(60.6,-48),(62,-58)]; con=poly2([(-v,w) for v,w in side]+[(-62,WB),(66,WB),(66,-60)]+side[::-1][1:],0)      # бочкообразные бока, как на чертеже
    toYZ=fu(0); P=lambda cs,u0,u1,r=3: sprism(cs,u1-u0,0,r=r).tf(fu(u0))
    U0,U1=PAD[0]-55,PAD[0]+55; u0,u1=XC-U1,XC-U0; v0,v1=YC-PAD[1]-82,YC-PAD[1]+82
    body=sunion(P(con,-34,50,11),P(circ2(104),-46,-20,6),k=9)
    s=sunion(body,sprism(rect2(u1-u0,v1-v0,14,((u0+u1)/2,(v0+v1)/2)),16,WB,2),sprism(rect2(102,102,15),15,WT-15,2),
        P(rect2(112,112,16),44,UC,1.5),P(circ2(104,(35,WI))^rect2(140,120,0,(35,WB+60)),5,47,4),
        scyl(27,29,WB,2).mv(HB[3][0],HB[3][1]),*[sbox(25,25,21,3,at=(a,b,WB),a='ccl') for a,b in HB[:3]],
        scyl(36,34,0,2).tf(fv(24,-48,-52,-1)),scyl(27,24,0,2).tf(fu(-29,-12,-66,-1)),*[scyl(20,50,0,2).tf(fu(6,v,w)) for v,w in CS],k=5)
    s=s.core(scyl(104,90,0).tf(fu(-23)),scyl(111,27,0,3).tf(fu(-14)),sbox(58,32,60,4,at=(14,-2,WB-20),a='ccl'),scyl(91,26,0,2).tf(fu(11,35,WI)),scyl(83,60,20))
    s=s.face(WT).face(Tr(0,0,WB)@Rx(180))
    m=s.cast(res=1.7,simplify=.16); sh=lambda a,b: cu(33,a,b,35,WI)^box(200,200,18,at=(0,35,WB+3),a='cch')
    m=union(m,sh(US_-1.2,G0-2),sh(G1+2,US_+62))      # приливы оси опущены в окно площадки
    cut=[box(60,200,300,at=(UC,0,-58),a='lcl'),cu(101.02,30,70),cu(72.02,-41.1,-20,c=1),cu(60,-43,-40),cyl(82.05,40,WT-30),cu(18.1,US_-.4,70,35,WI),cyl(4.02,33,WI-18).translate((US_+57,35,0)),
         cyl(11,60,WB-1).translate((*HB[3],0)),cyl(24,5,WB+28.5).translate((*HB[3],0)),cu(5.6,-24,-2,-12,-66),tf(cyl(24,15,-14,c=1.5),fv(24,-82,-52,-1))]
    m=diff(m,cut); m=drill(m,[Tr(x,y,WT) for x,y in ST],8.02,15); m=drill(m,[fu(UC,v,w) for v,w in CS],8.02,16)
    m=drill(m,[Tr(a,b,WB)@Rx(180) for a,b in HB[:3]],10.02,16); m=fast.tapped(m,[fu(-53,-12,-66,-1)],12,1.5,29)
    return Part(m,'paint_engine')
case=crankcase()
# ═════ цилиндр ═════
rot4=lambda f:[f(a,b) for a,b in ST]
dia=(sum([circ2(25,p) for p in ST],CrossSection())+rect2(97,97,18)).offset(5).offset(-5); st_h=[circ2(8.8,p) for p in ST]      # общий контур фланца и прокладок
def cylinder():
    s=union(rev([(0,58),(42,58),(42,76),(46,WCYL-22),(46,WCYL-14),(0,WCYL-14)],96),cyl(94,6,57.8,c=.8),cyl(81.9,7,52.3,c=1),bevel(dia,14.5,c=.01,cb=2).translate((0,0,WCYL-14.5)))
    notch=sum([CrossSection.batch_hull([circ2(17.5,p),circ2(26,(p[0]*1.7,p[1]*1.7))]) for p in ST],CrossSection())      # каналы под шпильки: рёбра разорваны по углам
    fins=[bevel((rect2(w,w,20)-notch).offset(-2.4).offset(2.4),4.6,c=1.3,cb=1.3).translate((0,0,76.2+12.2*i)) for i,w in enumerate((88,91,94,96,98))]
    s=union(s,fins)
    s=diff(s,cyl(72.04,200,0,n=96),cyl(74,1.5,51.7,72),[cyl(9,200).translate((x,y,0)) for x,y in ST],[cyl(2.5,8,WCYL-7,n=12).translate((x,y,0)) for x,y in PINS],[box(130,130,.01)])
    return Part(s,'paint_engine')
PINS=[(-15.,-38.5),(13.,-38.5)]
cylr=cylinder()
G2=Part(ext(circ2(94)-circ2(82.2),.8),'gasket',h=.8)
# ═════ прокладки, клапаны, плита (z от своей нижней плоскости) ═════
def dsub(a,L):
    for b in L: a=a-b
    return a
SV=17.; SUC=[(-4+9.2*math.cos(math.radians(a)),-12+9.2*math.sin(math.radians(a))) for a in(180,240,300,0)]; DIS=[(-9.5,SV),(9.5,SV)]; SCR=[(-37,SV),(37,SV)]      # седло всасывания — дугой, нагнетание — два под пластиной
def valve6():
    """пластина клапана: круглое окно, в нём язычок-диск на трёх спиральных перемычках (как на чертеже)"""
    arms=[strip2([(-4+r*math.cos(math.radians(a0+a)),-12+r*math.sin(math.radians(a0+a))) for r,a in zip(np.linspace(11.5,20.5,9),np.linspace(0,95,9))],3.4) for a0 in(30,150,270)]
    return house-circ2(38,(-4,-12))+circ2(27,(-4,-12))+sum(arms[1:],arms[0])
house=poly2([(-15,-44),(19,-43),(33,-9),(26,16),(12,38),(-6,43),(-39,24),(-40,-6),(-26,-21),(-25,-36)],3.5)
g4=Part(ext(dsub(dia,st_h+[circ2(73.5)]+[circ2(2.7,p,) for p in PINS]),.8),'gasket'); g5=Part(ext(dsub(dia,st_h+[house.offset(.3)]),.6),'gasket')
v6=Part(ext(dsub(valve6(),[circ2(2.6,p) for p in PINS]+[circ2(8.6,p) for p in DIS]),.5,.05),'spring')
plo=(circ2(128,n=96)-poly2([(-70,50),(-20,70),(-70,90)])-poly2([(-64,22),(-10,62),(-40,90),(-90,60)])+circ2(26,ST[2]))-rect2(20,30,0,(68,-4)); plo=plo.offset(2).offset(-4).offset(2)
plate=drill(ext(plo,10),[(x,y,10) for x,y in ST],9); plate=diff(plate,[cyl(7,12,-1).translate((x,y,0)) for x,y in SUC+DIS],[cyl(2.5,6,-.1,n=12).translate((*p,0)) for p in PINS])
plate=Part(fast.tapped(plate,[Tr(x,y,10) for x,y in SCR],6,1.0,9),'steel_bright')
v9=Part(ext(CrossSection.batch_hull([circ2(12.6,(-37.7,0)),circ2(12.6,(20.5,0))])-circ2(6.4,(-37,0)),.5),'spring')
HL,HR=.52,.02                                                         # опорные плоскости ограничителя: слева на пластине клапана, справа на плите
def limiter():
    t=1.8; c=[(-45,HL+t/2),(-31,HL+t/2),(-20,3.5),(20,3.5),(29,HR+t/2),(45,HR+t/2)]; m=tf(ext(strip2(round_path([(x,z,0) for x,z in c],[0,6,6,6,6,0])[:,:2],t),13,-6.5),frame((0,0,0),(0,-1,0),(1,0,0)))
    e=lambda s: CrossSection.batch_hull([circ2(11.4,(s*37,0)),circ2(8.6,(s*24,0))]); o=(e(1)+e(-1)+rect2(50,12.8,3)).offset(2).offset(-2); return Part((m^ext(o,20,-5))-cyl(6.4,20,-5).translate((-37,0,0))-cyl(6.4,20,-5).translate((37,0,0)),'steel')
lim=limiter(); BAND=(-1.,8.)
cham=circ2(108,n=96); 
for p in ST: cham=cham-circ2(22,p)
cham=cham.offset(-3).offset(3); sucA=cham-rect2(200,100,0,(0,BAND[0]+50)); disA=cham-rect2(200,100,0,(0,BAND[1]-50)); sucA,disA=[a.offset(-3).offset(3) for a in(sucA,disA)]
g21=Part(ext(dsub(circ2(126,n=96)-poly2([(-64,22),(-10,62),(-40,90),(-90,60)])+circ2(25,ST[2]),st_h+[sucA,disA]),.8),'gasket')
# ═════ головка ═════
INL=(0.,-17.); OUT=(0.,30.); HI,HO=36.,30.
def head20():
    s=sunion(srev([(0,0),(64,0),(64,15),(61,19),(56,21),(0,21)],r=1.5),*[scyl(23,26,0,1.5).mv(*p) for p in ST],scyl(43,HI,4,2,).mv(*INL),scyl(34,HO,4,2).mv(*OUT),k=3)
    s=s.core(sprism(sucA,14.5,-1,2),sprism(disA,14.5,-1,2),scyl(26,20,8).mv(*INL),scyl(17,20,8).mv(*OUT)).face(Rx(180)).face(Tr(*INL,HI+3),46).face(Tr(*OUT,HO+3),35)
    m=s.drill([(*p,26) for p in ST],9,cb=(19,.8)).cast(res=1.3,simplify=.1); m=fast.tapped(m,[Tr(*INL,HI+3)],27,1.5,17); m=fast.tapped(m,[Tr(*OUT,HO+3)],22,1.5,17.5); return Part(m,'alu_cast')
head_=head20()
# ═════ поршневая группа (0 — ось пальца) ═════
RZ=[(26,28.5),(20,22.5),(12,17.2)]
def piston():
    s=rev([(0,-30),(35.94,-30),(35.94,36),(0,36)],96); gr=[diff(cyl(80,b-a,a),cyl(65.4 if i<2 else 64.6,b-a+2,a-1)) for i,(a,b) in enumerate(RZ)]
    core_=diff(union(cyl(61,44,-31),hull(cyl(61,.5,12),cyl(50,.5,20))),[hull(tf(cyl(33,60),frame((0,sg*11.5,0),(0,sg,0))),box(33,60,26,at=(0,sg*41.5,8),a='ccl')) for sg in(1,-1)])
    s=diff(s,gr,core_,tf(cyl(22,100,-50),frame((0,0,0),(0,1,0))),[tf(cyl(23.4,1.6),frame((0,sg*29.3,0),(0,sg,0))) for sg in(1,-1)],[tf(cyl(3,40),frame((0,0,14.6),(math.cos(a),math.sin(a),0))) for a in np.radians([30,60,120,150,210,240,300,330])],[box(16,3,8,at=(0,sg*36.2,0),a='ccc') for sg in(1,-1)])
    return Part(s,'alu')
PT=Tr(0,0,WP)@Rz(90)                       # палец вдоль u
pist=piston(); ppin=Part(rev([(6.5,-28.5),(10,-28.5),(10.95,-27.5),(10.95,27.5),(10,28.5),(6.5,28.5)],48),'steel_bright')
r1=piston_ring(72,2.4,kind='chrome',a=40); r2=piston_ring(72,2.4,kind='comp',a=200); seg=Part(rev([(33.9,0),(35.98,.05),(35.98,.7),(33.9,.75)],96)-box(20,1.2,3,at=(35,0,-1),a='ccl'),'steel_bright')
def expander(n,ax):
    a=np.linspace(0,2*math.pi*.99,n*8+1); 
    if ax: P=np.stack([34.5*np.cos(a),34.5*np.sin(a),2.6+1.35*np.sin(n*a)],1); s=sweep(P,rect2(.55,.8),up=(0,0,1))
    else: rr=33.0+.33*np.sin(n*a); P=np.stack([rr*np.cos(a),rr*np.sin(a),0*a+2.6],1); s=sweep(P,rect2(4.6,.4),up=(0,0,1))
    return s
e29=Part(expander(24,True),'spring'); e30=Part(expander(18,False)-cyl(65,12,-3),'spring'); cl=fast.circlip_int(22,1.1)
# ═════ шатун (0 — ось пальца, вниз до шейки −100; ось отверстий y→u) ═════
def rod_():
    oy=lambda D,L,z=0,x=0,**k: tf(cyl(D,L,-L/2,**k),frame((x,0,z),(0,1,0)))
    sh=lambda pl,t: tf(ext(pl,t,-t/2),frame((0,0,0),(0,-1,0),(1,0,0)))
    web=sh(poly2([(-9,-8),(9,-8),(12,-84),(-12,-84)]),12)
    pk=[ (tf(ext(poly2([(-5.2,-20),(5.2,-20),(7.2,-72),(-7.2,-72)],2.5),6),frame((0,-3.2,0),(0,-1,0),(1,0,0)))),(tf(ext(poly2([(-5.2,-20),(5.2,-20),(7.2,-72),(-7.2,-72)],2.5),6),frame((0,9.2,0),(0,-1,0),(1,0,0))))]
    big=sh(poly2([(-29,-100),(29,-100),(29,-91),(22,-84),(12,-78),(-12,-78),(-22,-84),(-29,-91)],3),20); s=union(diff(web,pk),oy(34,21,c=1.5),big,oy(44,20,-100)^box(80,40,40,at=(0,0,-100),a='ccl'))
    s=diff(s,oy(22.02,40),oy(30.08,40,-100),box(90,50,40,at=(0,0,-99.98),a='cch'),cyl(5,20,8),cyl(8,6,14),[cyl(8.4,3,-100.5).translate((x,0,0)) for x in(-21.5,21.5)],tf(cyl(3,20),frame((0,0,-98),(.7,0,.75))))
    s=fast.tapped(s,[Tr(x,0,-99.98)@Rx(180) for x in(-21.5,21.5)],8,1.25,20); c=diff(union(sh(poly2([(-29,-100),(29,-100),(29,-110),(-29,-110)],2),20),oy(43,20,-100)^box(80,40,60,at=(0,0,-100),a='cch')),oy(30.08,40,-100),box(90,50,40,at=(0,0,-100.02),a='ccl'),[cyl(8.6,30,-125).translate((x,0,0)) for x in(-21.5,21.5)],[box(19.6,30,20,at=(sg*23.2,0,-110.0),a='cch') for sg in(1,-1)])
    return Part(s,'forged'),Part(c,'forged')
rod34,cap53=rod_(); RT=Tr(0,0,WP)@Rx(BETA)@Rz(90)                       # наклон в плоскости (v,w)
b54=F.P(55,mat='steel_dark'); 
w55=Part(diff(union(ext(rect2(15.2,18,2),1,0),box(11,1,6,at=(0,8.4,.0),a='ccl')),cyl(8.4,4,-1)),'steel',h=1.0,d=8,kind='washer')
# ═════ коленвал с шестернёй ═════
gi=gear(M_,ZI,G1-G0,bore=24,hub=(34,G1-G0+1,0),web=13); gc=gear(M_,ZC,G1-G0,bore=20,web=15); gd=gear(M_,ZD,18,bore=30)
TI=np.linalg.inv(C)@TD@mate(gd,gi,a=TG_(TD,(XC,YI,ZI0))); TI[:3,3]=(G1,35,WI); TC=TI@mate(gi,gc,a=TG_(TI,(G1,0,0))); TC[:3,3]=(G1,0,0)      # фаза зубьев — от венца z=37 рис. 5
def crank():
    pv,pw=PIN; d=math.degrees(math.atan2(pw,pv)); W=ext(CrossSection.batch_hull([circ2(37,(R,0)),circ2(46)])+(sector2(88,180-62,180+62)+circ2(46)),10.5); W=W.rotate((0,0,d)); 
    s=union(cu(35,-41,-23,c=1),cu(41,-24,-21),tf(W,fu(-22)),cu(29.95,-12,G0+1,pv,pw),cu(66,G0+.5,G1-1),cu(43,G1-1,38),cu(35,37.5,53.5,c=1))
    m=Part(s,'steel')+gc.tf(TC); g=union(s,*[b for b,_ in gc.bodies and [(tf(b,TC),0) for b,_ in gc.bodies]])
    a=np.array([28.,0,0]); b=np.array([3.,pv*.8,pw*.8]); T,LL=along(a,b); H=[cu(16.2,28,60),tf(cyl(6,LL+2,-2),T),tf(cyl(5,30),frame((0,pv,pw),(0,.8,.6)))]; return Part(diff(g,H),'steel',proxy=diff(s,H))
crk=crank(); brg207=brg('207'); s36=spring(13.5,1.6,15.4,5); s37=Part(rev([(3,0),(8,0),(8,7),(6.5,9),(6.5,12),(3,12)],36),'rubber')
# ═════ крышка, прокладка ═════
cov=(sum([circ2(23,p) for p in CS],circ2(112))+rect2(96,96,10)).offset(4).offset(-4)
g39=Part(ext(dsub(cov.offset(.3),[circ2(101.4)]+[circ2(8.6,p) for p in CS]),.8),'gasket')
def cover():
    s=union(ext(cov,7,.8),tube(100.9,72.05,19.5,-18,c=1),rev([(0,5),(46,5),(46,7),(44.5,11),(39,11.8),(36,9.2),(15,9.2),(13,14),(0,14)],72)); s=diff(s,cyl(72.05,17.6,-18.1,c=.8),cyl(58,1,-1.4),cyl(6,30,-5),[cyl(9,20,-1).translate((*p,0)) for p in CS],box(70,34,10,at=(-40,-50,7.02),a='ccl'))
    return Part(fast.tapped(s,[Tr(0,0,14)],10,1.0,13),'paint_engine')
cov40=cover(); UB=UC+14
# ═════ промежуточная шестерня ═════
bush=Part(tube(24.05,18.03,24,c=.8,ci=.6),'bronze'); a50=Part(diff(rev([(0,0),(7.5,0),(9,1.5),(9,6.4),(6.5,6.4),(6.5,9.7),(9,9.7),(9,58.6),(6.5,58.6),(6.5,61.9),(9,61.9),(9,62.6),(8,63.5),(0,63.5)],48),tf(cyl(4,40,-20),frame((0,0,57),(0,1,0))),tf(cyl(3,20),frame((0,0,25),(0,1,0))),cyl(5,30,-1)),'steel_bright')
or46=oring(13.0,2.5); p49=fast.pin(4,28)
def hollow(P,D,d,up=(0,0,1)):
    """рукав: наружное тело минус проход (кольцевое сечение sweep перекрывает торцы)"""
    P=np.asarray(P,float); a,b=unit(P[0]-P[1]),unit(P[-1]-P[-2]); return diff(sweep(P,circ2(D,n=36),up=up),sweep(np.vstack([P[0]+a*2,P,P[-1]+b*2]),circ2(d,n=24),up=up))
# ═════ сборка: корпус ═════
with F.sub(C):
    F.add(2,case); F.add(3,G2,Tr(0,0,WT),ex=(0,0,70)); F.add(4,cylr,ex=(0,0,130)); z=WCYL
    F.add(5,g4,Tr(0,0,z),ex=(0,0,190)); z+=.8; F.add(6,g5,Tr(0,0,z),ex=(0,0,222)); F.add(7,v6,Tr(0,0,z),ex=(0,0,266)); z+=.6
    F.add(8,fast.pin(2.5,12),[Tr(*p,z+5.5-12) for p in PINS],ex=(-35,0,296)); F.add(9,plate,Tr(0,0,z),ex=(0,0,322)); z+=10
    F.add(10,v9,Tr(0,SV,z),ex=(0,0,376)); F.add(11,lim,Tr(0,SV,z),ex=(0,0,404)); W6=F.P(12)
    F.add(12,W6,[Tr(x,SV,z+(HL if x<0 else HR)+1.82) for x,_ in SCR],ex=(0,0,442)); F.add(13,F.P(13),[Tr(x,SV,z+(HL if x<0 else HR)+1.82+W6.info['h']) for x,_ in SCR],ex=(0,0,466))
    F.add(22,g21,Tr(0,0,z),ex=(0,0,498)); z+=.8; F.add(21,head_,Tr(0,0,z),ex=(0,0,546)); ZH=z; zt=z+25.2
    w24=F.P(24); n23=F.P(23); st=fast.stud(8,zt-WT+w24.info['h']+n23.info['h']+2.5,b_in=13,b_out=22); NX=(60,150,0)
    F.add(25,st,[Tr(x,y,WT) for x,y in ST],ex=(0,150,240)); F.add(24,w24,[Tr(x,y,zt) for x,y in ST],ex=(0,150,290)); F.add(23,n23,[Tr(x,y,zt+w24.info['h']) for x,y in ST],ex=(0,150,315))
    # впускной угольник с шлангом, выпускной
    TIN=Tr(*INL,ZH+HI+3); AI=21.; d=np.array([math.cos(math.radians(AI)),math.sin(math.radians(AI)),0]); q=lambda a,h: np.array([0,0,h])+d*a
    path=round_path([q(0,-14),q(0,22),q(42,64)],[0,24,0]); e17=union(pipe(path,26,r=0)-cyl(60,14.02,-14.02) ,fast.rod(27,1.5,14).translate((0,0,-14)),cyl(30,5,0),tf(torus(26.5,3.2),Tr(*q(38,60))@frame((0,0,0),q(1,1)))); e17=Part(e17-pipe(round_path([q(0,-20),q(0,22),q(46,68)],[0,24,0]),19.5,r=0),'zinc'); F.add(18,e17,TIN,ex=(0,0,608))
    n=unit(q(1,1)); H0=q(26,48); PA=inv(TIN)@inv(C)@port(13,'отбор воздуха компрессора',F.base)[0]; pa,na=PA[:3,3],PA[:3,2]                                              # штуцер на трубе наддува рис. 13
    _t=np.linspace(0,1,24)[:,None]; _a,_b=H0+n*24,pa+na*6; hp=np.vstack([H0,(1-_t)**3*_a+3*(1-_t)**2*_t*(_a+n*110)+3*(1-_t)*_t**2*(_b+na*110)+_t**3*_b,pa-na*24])      # дуга R≈80 над двигателем под крышкой капота
    _v=np.diff(hp,axis=0); _l=np.linalg.norm(_v,axis=1); _c=np.arccos(np.clip((_v[1:]*_v[:-1]).sum(1)/_l[1:]/_l[:-1],-1,1)); print('шланг воздуха: длина %.0f, наименьший радиус %.0f'%(_l.sum(),(_l[1:]/np.maximum(_c,1e-6)).min()))
    hs=diff(hollow(hp,37,26.7),[tf(b,inv(TIN)@inv(C)) for _,_,b in placed(13,[22],F.base)]); hs=Part(max(hs.decompose(),key=lambda s:s.volume()),'hose'); F.add(14,hs,TIN,ex=tuple(n*170+np.array([0,0,588])))
    TB=TIN@frame(tuple(H0+n*9),tuple(n),(0,0,1)); band=Part(ext(strip2(round_path([(19.2*math.cos(a),19.2*math.sin(a),0) for a in np.radians(np.linspace(62,388,40))]+[(12.2,16.9,0),(8.5,20.6,0),(-13,20.6,0)],[0]*40+[3,4,0])[:,:2],.9),11),'zinc_white'); F.add(17,band,TB,ex=tuple(n*95+np.array([0,0,608])))
    bk=diff(rbox(16,9,15,2),box(12.6,3,40,at=(0,-3.0,0),a='ccc')); bk=Part(diff(bk,tf(cyl(4.0,30,-15),frame((0,2.2,0),(0,0,1)))),'zinc_white'); TK=TB@Tr(0,20.6+3.5,-2); F.add(16,bk,TK,ex=tuple(n*115+np.array([0,0,623]))); F.add(15,fast.cotter(3.2,25,hole_l=15.6),TK@frame((0,2.2,-.2),(1,0,0),(0,0,1)),ex=tuple(n*135+np.array([0,0,633])))
    F.port('воздух вход',TIN@frame(tuple(hp[-1]),tuple(unit(hp[-1]-hp[-2]))),'торец шланга подвода воздуха, надет на штуцер трубы наддува рис. 13: внутренний Ø26, наружный Ø37; +Z из шланга',d=26.,D=37.)
    TO=Tr(*OUT,ZH+HO+3); ad=hyd.adapter(22,14); F.add(20,ad,TO,ex=(0,0,608)); hA=ad.info.get('h',0) if 'ports' not in ad.info else 0; TA=TO@ad.info['ports'][0] if 'ports' in ad.info and ad.info['ports'] else TO@Tr(0,0,10)
    el=hyd.elbow(14,22,a=45,kind='bent'); TE=TA@Rz(180-35); F.add(19,el,TE,ex=(0,0,658)); F.port('воздух выход',hyd.port_of(el,0,TE),'наружная резьба М22×1,5 угольника под накидную гайку трубки к влагоотделителю/муфте; +Z из штуцера',d=22.,P=1.5)
    # поршень, шатун
    E=lambda w,u=215: (u,40,w)
    F.add(32,pist,PT,ex=E(190)); F.add(27,r1,PT@Tr(0,0,26.05),ex=E(300)); F.add(28,r2,PT@Tr(0,0,20.05),ex=E(285)); F.add(29,seg,[PT@Tr(0,0,12.05)@Rz(90),PT@Tr(0,0,16.4)@Rz(270)],ex=[E(240),E(275)]); F.add(30,e29,PT@Tr(0,0,12),ex=E(265)); F.add(31,e30,PT@Tr(0,0,12),ex=E(252))
    TP=Tr(0,0,WP)@frame((0,0,0),(1,0,0),(0,1,0)); F.add(33,ppin,TP,ex=E(190,290)); F.add(34,cl,[TP@Tr(0,0,29.55),TP@Rx(180)@Tr(0,0,29.55)],ex=[E(190,320),E(190,150)])
    F.add(35,rod34,RT,ex=E(110)); F.add(54,cap53,RT,ex=E(-60)); BT=[RT@Tr(x,0,-110)@Rx(180) for x in(-21.5,21.5)]; F.add(56,w55,[BT[0]@Rz(90) @Rz(-90),BT[1]],ex=E(-85)); F.add(55,b54,[t@Tr(0,0,1.0) for t in BT],ex=E(-110))
    # коленвал, подшипники, крышка
    F.add(36,crk,ex=E(0)); F.add(39,brg207,[fu(-41),fu(38)],ex=[(120,20,0),(318,40,0)]); F.add(37,s36,fu(28.05),ex=(252,40,0)); F.add(38,s37,fu(43.5),ex=(280,40,0))
    F.add(40,g39,fu(UC),ex=(345,40,0)); F.add(41,cov40,fu(UC),ex=(365,40,0)); s41=fast.stud(8,18,b_in=14,b_out=14); w8=F.P(43); n8=F.P(44); far=lambda v,w: v<0 and w<0
    TS=2.0; F.add(42,s41,[fu(UC,v,w) for v,w in CS],ex=(430,40,0)); F.add(43,w8,[fu(UC+7.8+(TS if far(v,w) else 0),v,w) for v,w in CS],ex=(455,40,0)); F.add(44,n8,[fu(UC+7.8+(TS if far(v,w) else 0)+w8.info['h'],v,w) for v,w in CS],ex=(468,40,0))
    # промежуточная шестерня
    F.add(53,gi,TI,ex=(255,40,-85)); F.add(52,bush,fu(G0-1,35,WI),ex=(330,40,-105)); F.add(51,a50,fu(US_,35,WI),ex=(395,40,-125)); F.add(47,or46,[fu(US_+u,35,WI) for u in(6.5,59)],ex=[(412,40,-125),(425,40,-125)]); F.add(50,p49,Tr(US_+57,35,WI-16),ex=(395,40,-165))
    # крепление компрессора
    F.add(66,Part(ext(dsub(rect2(110,164,14,((PAD[0]*0+XC-PAD[0]),YC-PAD[1])),[rect2(68,94,3,WO)]+[circ2(11,p) for p in HB]),TG),'gasket'),Tr(0,0,WB-TG),ex=(0,0,-60))
    s62=fast.stud(10,28,b_in=14.5,b_out=18); N=[Tr(a,b,WB)@Rx(180) for a,b in HB[:3]]; GP=[TG+(14 if pt(F.base,(*p[:2],0))[0]>pt(F.base,(315.,0,0))[0] else 9.95) for p in PB[:3]]; w61=F.P(62); n60=F.P(61)
    F.add(63,s62,N,ex=(0,0,-110)); F.add(62,w61,[t@Tr(0,0,g) for t,g in zip(N,GP)],ex=(0,0,-145)); F.add(61,n60,[t@Tr(0,0,g+w61.info['h']) for t,g in zip(N,GP)],ex=(0,0,-165))
    w44=Part(tube(18,10.3,1.5,c=.2),'copper',h=1.5,d=10,kind='washer'); F.add(26,F.P(26),Tr(*HB[3],WB+28.5+1.5),ex=(0,0,110)); F.add(45,w44,Tr(*HB[3],WB+28.5),ex=(0,0,60))
    # болт А29.01.252-Б с хвостовиком
    b63=fast.bolt(12,24,1.5,b=20,mat='zinc'); b63=Part([(union(b63.bodies[0][0],cyl(5,54,-50,c=1)),'zinc')],h=0,kind='bolt',d=12,L=50); w64=Part(tube(20,12.3,1.5,c=.2),'copper'); B63=fu(-53,-12,-66,-1); F.add(65,w64,B63,ex=(-75,0,0)); _t=tf(case.bodies[0][0],inv(B63@Tr(0,0,1.5)))^cyl(16,40,-39); _a=min(range(0,360,10),key=lambda a:(tf(b63.bodies[0][0],Rz(a))^_t).volume()); F.add(64,b63,B63@Tr(0,0,1.5)@Rz(_a),ex=(-130,0,0))
    # маслопровод
    UE=UB+1.5+7; J=fu(UB); TF=np.linalg.inv(C)@OILP
    f48=hyd.fitting(14,14); _f=union([b for b,_ in f48.bodies]); _g=cyl(19,16,-16)-tf(fast.tap(14,1.5,17),Tr(0,0,-16)); _a=min(range(0,360,10),key=lambda a:(tf(_f,Rz(a))^_g).volume())      # довернуть штуцер: витки попадают во впадины резьбы блока
    F.add(49,f48,TF@Rz(_a),ex=(500,-60,-75)); PF=hyd.port_of(f48,0,TF); a,b=PF[:3,3],PF[:3,2]
    AO=math.radians(68); dn_=np.array([0,-math.sin(AO),-math.cos(AO)]); VC,WC=-82.,-96.                                                    # отвод ушка — влево-вниз, мимо фланца ТНВД
    pp=hyd.hose(hyd.route((UE,0,0),tuple(dn_),tuple(a),tuple(b),via=[(UE+5,VC,-61),(UE+6,VC,WC),(UE+14,VC,-185)],r=40,lead=46),14,7,ends=(('banjo',{'M':10,'axis':(1,0,0),'h':14}),('nut',{'M':14,'P':1.5}))); hp2=np.asarray(pp.info['path'],float)
    F.add(48,pp,ex=(500,-10,-60))
    F.add(45,w44,[fu(UB),fu(UB+15.5)],ex=[(440,40,0),(520,-10,-60)])
    b45=fast.bolt(10,27,1.0,b=12,mat='zinc').bodies[0][0]; b45=Part(diff(b45,cyl(5,24,-28),tf(cyl(4,30,-15),frame((0,0,-1.5-7),(1,0,0)))),'zinc',kind='bolt',L=27,d=10); F.add(46,b45,fu(UB+17),ex=(550,-10,-60))
    # хомутик маслопровода на нижней шпильке крышки
    k=int(np.argmin(np.abs(hp2[:,2]-WC))); k=max(1,min(k,len(hp2)-2)); td=unit(hp2[k+1]-hp2[k-1]); p0=hp2[k]+td*((WC-hp2[k][2])/td[2]); uc,vc=p0[:2]; US=UC+7.8+TS/2; g=.1
    arc_=lambda a0,a1,n: [(uc+8.1*math.cos(t),vc+8.1*math.sin(t)) for t in np.radians(np.linspace(a0,a1,n))]; clr=tf(cyl(14.05,80,-40),frame(tuple(p0),tuple(td)))
    p58=strip2([(US,-30),(US,vc+8.1)]+arc_(150,20,11)+[(uc+10,vc+1+g),(uc+27,vc+1+g)],TS); p57=strip2(arc_(-165,-20,12)+[(uc+10,vc-1-g),(uc+27,vc-1-g)],TS)
    hB=fv(uc+19,vc-2-g,WC,-1); sB=[tf(cyl(6.6,20,-10),hB),cu(8.8,UC,UC+20,-44,-44)]; mk=lambda s,lo=8,hi=8: diff(ext(s,lo+hi,WC-lo),clr,sB)
    bar=tf(ext(CrossSection.batch_hull([circ2(20,(-44,-44)),circ2(15,(-60.5,-62.5))])+CrossSection.batch_hull([circ2(15,(-60.5,-62.5)),circ2(16,(vc+16,WC))])+rect2(24+16+8,16,0,(vc+16-24,WC)),60),fu(US-6)@Rz(0))      # полоса от шпильки к шлангу, с изгибом в своей плоскости: обходит угол лапы картера (зазор около 2 мм)
    F.add(59,Part(mk(p58,8,70)^bar,'zinc'),ex=(130,-60,-190)); F.add(58,Part(mk(p57),'zinc'),ex=(200,-60,-190))
    b56=fast.bolt(6,16); F.add(57,b56,hB,ex=(245,-60,-190)); hN=fv(uc+19,vc+2+g,WC,1); F.add(12,W6,hN,ex=(130,-90,-200)); F.add(60,F.P(60),hN@Tr(0,0,W6.info['h']),ex=(130,-105,-200))
    F.port('масло вход',fu(UB),'торец крышки подшипника: подвод масла к коленвалу, болт-штуцер М10×1',d=10.); F.port('масло слив',Tr(*WO,WB-TG)@Rx(180),'слив масла в картер шестерён через окно площадки',L=68.,W=94.)
    F.port('шестерня привода',TI,'промежуточная шестерня компрессора z=30, m=2,5, прямозубая: от переднего венца z=37 шестерни ТНВД (рис. 5) к шестерне коленвала компрессора z=38; зуб №0 — по +X рамки; ширина 22 вдоль +Z',z=ZI,m=M_,beta=0.,b=G1-G0)
F.skip(1,'ASM',of=list(range(2,67)))
F.view=dict(dir='125,27',ex=1.0)
F.notes+=['Рис. 45: поршень Ø72, ход 38 (А29.05); длина шатуна 100 и толщины отливок приняты; привод — от переднего венца z=37 шестерни ТНВД: промежуточная z=30, на коленвалу компрессора z=38, все прямозубые m=2,5','Рис. 45: болт поз. 56 в таблице записан М8×16, но стоит с гайкой М6 и шайбой 6 через отверстие скобы — построен М6×16','Рис. 45: пластина клапана, седла и ограничитель — по чертежу; полости головки: всасывание слева (под угловым штуцером поз. 17), нагнетание у блока (под поз. 19), поэтому плита повёрнута под расположение бобышек головки','Рис. 45: шланг подвода воздуха поз. 13 на чертеже показан коротким отрезком; здесь проложен до штуцера на трубе наддува рис. 13, длина около 420 мм принята по месту','Рис. 45: лапа под болт поз. 25 стоит у глухого отверстия площадки рис. 2 (передний правый угол)']
F.save()
