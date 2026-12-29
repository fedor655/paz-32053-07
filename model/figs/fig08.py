"""Рис. 8 — масляный фильтр на правой стенке блока и масляный радиатор в пакете между водяным радиатором и охладителем наддува."""
import sys,os; sys.path.insert(0,os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from registry import *; from rot import spring; from hyd import fitting,plug,spiral_guard; import hyd; from layout import *; import sdf
from sdf import sunion,sprism,scyl,sbox,stube,srev,scapsule
F=Fig(8); F.base=ENGINE; V=lambda *a: np.array(a,float); hull2=CrossSection.batch_hull
# ═════ корпус фильтра (оси двигателя): привалочная плоскость y=−132 (порт рис. 2), фильтр висит вниз по оси AX ═════
YF_=port(2,'фильтр масляный',F.base)[0][1,3]; tg_=.8; AX,AY=port(2,'фильтр масляный',F.base)[0][0,3],-220.; ZN=48.; out=lambda x,z,y=YF_: frame((x,y,z),(0,-1,0),(1,0,0)); up=lambda x,y,z: Tr(x,y,z); FB=[T for T in port(2,'фильтр масляный болты',F.base)]; CH=port(2,'фильтр масляный каналы',F.base)
bx=sorted({(round(T[0,3]),round(T[2,3])) for T in FB}); LONG=(-292,72); Xr=lambda x,y,z,s=1: frame((x,y,z),(s,0,0),(0,s,0))
CONT=[(-305,59),(-172.5,59),(-172.5,177),(-262,177),(-305,168)]
yb1,zb1,XA1=-170.,132.,-196.; yb2,zb2,XA2=-148.,101.,-298.                     # оси клапанов: верхний цилиндр (сливной, пробка спереди) и нижний (редукционный, пробка сзади)
T44=[out(-262,136,-199.),out(-222,94,-258.)]; TS1=up(-236,yb1,153.); TS2=out(-222,135,-194.); T25=[out(-253.6,168,-159.),out(-291,131,-176.)]
T27=[out(-291,101,-176.),frame((-194,AY,100),(1,0,0),(0,1,0))]
def body22():
    """чугунный корпус: привалочная плита, поперечный цилиндр клапана с бобышкой, горловина под фильтр, прилив с двумя отверстиями у нижнего заднего угла"""
    To=out(0,0,YF_-tg_); neck=srev([(0,ZN),(37,ZN),(37,ZN+6),(33,ZN+9),(30.8,ZN+13),(30.8,ZN+18),(33.5,ZN+27),(33.5,104),(29,116),(18,125),(0,128)],r=1.5).mv(AX,AY)
    pad=hull2([circ2(30,(-291,101)),circ2(20,(-291,131))]); bz=lambda x,z: 32. if (x,z)==LONG else 17.
    s=sunion(sprism(poly2(CONT,12),13,r=1.5).tf(To),scyl(34,94,0,2.5).tf(Xr(-290,yb1,zb1)),sbox(84,42,46,6,at=(-241,-153,zb1-19)),neck,sbox(50,70,50,10,at=(AX,-176,60)),scapsule((-206,-178,120),(-220,-222,98),24,26),scapsule((-270,-178,122),(-256,-216,100),20,20),k=7)
    s=sunion(s,scyl(30,59,0,2).tf(Xr(-298,yb2,zb2)),sprism(pad,43.2+.5,r=1.5).tf(To),*[scyl(22 if (x,z)==LONG else 26,bz(x,z)+.5,r=1).tf(out(x,z,YF_-tg_)) for x,z in bx],*[scyl(31,28,-27.5,1.5).tf(T) for T in T44],scyl(30,24,-23.5,1.5).tf(T27[1]),scyl(24,24,-23.5,1).tf(TS1),scyl(24,26,-25.5,1).tf(TS2),
        scyl(20,26,-25.6,1.5).tf(T25[0]),sbox(20,25,10,1,at=(-253.6,-146.,167)),k=3.5)
    s=s.core(stube([(CH[0][0,3],-121,CH[0][2,3]),(-232,-160,75),(-236,-205,62)],15),stube([(CH[1][0,3],-121,CH[1][2,3]),(-260,-170,131),(-250,-200,117),(AX,AY,100)],14),scapsule((-244,yb2,zb2),(-236,-172,84),7,7),stube([(-253.6,-140,166),(-253.6,-142,148),(-252,-166,133)],5))
    s=s.face(To@Rx(180)).face(up(AX,AY,ZN)@Rx(180)).face(Xr(XA1,yb1,zb1),D=34).face(Xr(XA2,yb2,zb2,-1),D=32)
    for x,z in bx: s=s.face(out(x,z,YF_-tg_-bz(x,z)),D=22.6 if (x,z)==LONG else 27)
    for T,D in [(T44[0],33),(T44[1],33),(T27[1],32),(TS1,26),(TS2,26),(T25[0],22)]: s=s.face(T,D=D)
    s=s.cut(ext(pad.offset(.6)-circ2(33,(-262,136)),20).transform(out(0,0,-176.)[:3,:4]))
    s=s.drill([out(x,z,-232) for x,z in bx],10.8,110).drill(up(AX,AY,ZN)@Rx(180),52,19.).drill(up(AX,AY,ZN)@Rx(180),15,62)
    s=s.drill(Xr(XA1,yb1,zb1),18.2,66).drill(Xr(XA2,yb2,zb2,-1),18.2,58)
    p=s.cast(res=1.5); p=fast.tapped(p,[up(AX,AY,ZN+19)@Rx(180)],20,1.5,20); p=fast.tapped(p,[Xr(XA1,yb1,zb1),Xr(XA2,yb2,zb2,-1)],22,1.5,13); p=drill(p,T44,12,32); p=fast.tapped(p,T44,20,1.5,15); p=drill(p,[T27[0]],10,26); p=drill(p,[T27[1]],12,24); p=fast.tapped(p,T27,20,1.5,13.5); p=drill(p,[TS1,TS2],7,22); p=fast.tapped(p,[TS1,TS2],14,1.5,13); p=drill(p,T25,8.8,13); p=drill(p,[T25[1]],4,30)
    return p
bd=body22(); dip=[q for u,W,q in [(u,W,q) for u,W,q in placed(2,['02.063','02.062'],F.base)]]      # выборка в углу корпуса под штуцер и трубку щупа
bd=diff(bd,[k.translate(tuple(1.3*V(*d))) for q in dip for k in [q] for d in((1,0,0),(-1,0,0),(0,1,0),(0,-1,0),(0,0,1),(0,0,-1),(-.7,-.7,0),(-.7,0,.7),(0,-.7,.7))]); bd=max(bd.decompose(),key=lambda q:q.volume()); eF=V(0,0,0); F.add('p22',Part(bd,'cast_iron'))
# прокладка фланца 21: рамка с перемычкой между каналами
g=poly2(CONT,12); pc,qc=[V(T[0,3],T[2,3]) for T in CH]; mc=(pc+qc)/2; du=unit([*(qc-pc),0])[:2]; nv=V(-du[1],du[0]); win=g.offset(-13)-strip2([tuple(mc-nv*90),tuple(mc+nv*90)],7,0)
for x,z in bx: win=win-circ2(27,(x,z))
win=win+circ2(20,tuple(pc))+circ2(20,tuple(qc)); g=g-win
for x,z in bx: g=g-circ2(11,(x,z))
F.add('p21',Part(ext(g,tg_).transform(out(0,0,YF_)[:3,:4]),'paronite'),ex=(0,95,20))
cu=Part(tube(21,10.4,2.0,0,c=.3),'copper')
for x,z in bx:
    Lg=(x,z)==LONG; T=out(x,z,YF_-tg_-(32 if Lg else 17)); n=T[:3,2]; k=110 if Lg else 95; F.add('p16',cu,T,ex=n*k); F.add('p15' if Lg else 'p26',F.P('p15' if Lg else 'p26'),T@Tr(0,0,2.0),ex=n*(k+45))
# клапаны: сливной (задний) и редукционный (передний)
pl19=hyd.plug(22,1.5,L=11,S=24,k=8); vlv=Part(rev([(0,0),(8.2,0),(9,1),(9,20),(6.6,20),(6.6,4),(0,4)]),'steel_bright')
A1,A2=Xr(XA1,yb1,zb1),Xr(XA2,yb2,zb2,-1); u1,u2=V(1,0,0),V(-1,0,0)
F.add('p20',Part(tube(28,22.2,1.6),'copper'),A1,ex=u1*150); F.add('p19',pl19,[A1@Tr(0,0,1.6),A2],ex=[u1*180,u2*175]); F.add('p18',vlv,[A1@Tr(0,0,-61),A2@Tr(0,0,-57.5)],ex=[u1*60,u2*60])
c23=Part(rev([(0,0),(8.8,0),(8.8,9),(6.5,9),(6.5,3),(0,3)])-cyl(4,20,-5),'steel'); F.add('p23',c23,A1@Tr(0,0,-9.5)@Rx(180),ex=u1*125)
z24a,z24b=-61+4.05,-12.55; sp24=spring(12.4,1.6,z24b-z24a,n=10); F.add('p24',sp24,A1@Tr(0,0,z24a),ex=u1*90); z17a,z17b=-57.5+4.05,-11.05; F.add('p17',spring(12.4,1.5,z17b-z17a,n=9),A2@Tr(0,0,z17a),ex=u2*115)
p25=hyd.plug(10,1.0,L=9,S=12,k=7,taper=True); F.add('p25',p25,T25,ex=[T[:3,2]*70 for T in T25]); p27=hyd.plug(20,1.5,L=12,S=24,k=10); F.add('p27',p27,T27,ex=[T[:3,2]*110 for T in T27])
# ═════ сам фильтр: z вниз от торца корпуса ═════
QL=[math.radians(t) for t in(-128,-8,112)]; C=lambda z: Tr(AX,AY,z); dz=lambda k: V(0,0,-k)
def sht14():
    s=union(cyl(20,2,65,c=.5),fast.rod(20,1.5,20,c1=1).translate((0,0,66.5)),hexp(27,10,56.9,both=True),fast.rod(16,1.5,23.5,c0=1).translate((0,0,33.8))); return s-cyl(10.5,90,10)
F.add('p14',Part(sht14(),'steel'),C(0),ex=dz(75))
sh6=union(cyl(33,5,3.6,c=1),cyl(26,3,8.5),fast.rod(22,1.5,42.3,c1=1).translate((0,0,11.3))); sh6=sh6-fast.tap(16,1.5,60).translate((0,0,.8)); F.add('p6',Part(sh6,'steel'),C(0),ex=dz(330))
n13=hexp(30,10,43.6,both=True)+cyl(27.5,5,39,c=.5); n13=n13-fast.tap(22,1.5,20).translate((0,0,35.3)); F.add('p13',Part(n13,'steel'),C(0),ex=dz(105))
def dno():
    scal=[circ2(26,(63.5*math.cos(q),63.5*math.sin(q))) for q in np.arange(12)*pi/6]; s=rev([(0,30),(43.5,30),(43.5,31.5),(54,31.5),(54,42),(51,44.5),(33.5,45.2),(33.5,42.6),(26,42.6),(26,43.6),(0,43.6)])
    s=s-union([ext(k,10.,31.4) for k in scal]); s=diff(s,tube(98,91.0,3.0,30.9),rev([(0,39),(13.9,39),(13.9,46),(0,46)]),cyl(24,40,20)); return s-union([cyl(6.5,40,20).translate((20.5*math.cos(q),20.5*math.sin(q),0)) for q in np.arange(8)*pi/4])
F.add('p11',Part(dno(),'alu_cast'),C(0),ex=dz(165)); F.add('p12',Part(rev([(26.8,42.7),(33.2,42.7),(33.2,47),(32.2,47.95),(27.8,47.95),(26.8,47)]),'rubber'),C(0),ex=dz(135))
F.add('p10',Part(rev([(12.2,26.4),(25,26.4),(27.5,29.9),(12.8,29.9),(12.2,29)])+rev([(12.2,24.2),(14.6,24.2),(14.6,26.5),(12.2,26.5)]),'rubber'),C(0),ex=dz(200)); F.add('p9',Part(rev([(15.,25.2),(25,25.2),(25,26.3),(15.,26.3)])+rev([(24.2,19),(25.4,19),(25.4,26.3),(24.2,26.3)]),'steel'),C(0),ex=dz(222)); F.add('p8',spring(34,1.8,10.6,n=3),C(14.55),ex=dz(250))
tri=hull2([circ2(10,(37.5*math.cos(q+t),37.5*math.sin(q+t))) for q in QL for t in(-.36,.36)])^circ2(88)      # треугольник с широкими срезанными углами, как на чертеже
F.add('p7',Part(ext(tri-circ2(26.6),3.5,11.0),'steel'),C(0),ex=dz(290))
# элемент 5: крышки, перфорированный кожух, гофрированная бумага, внутренняя трубка
def element():
    R=41.; zt,zb=3.5,-98.; H=zt-zb; sh=tube(2*R,2*R-1.4,H-3,zb+1.5); hl=[tf(cyl(3.6,6,-3,n=6),frame((R*math.cos(q+(i%2)*pi/24),R*math.sin(q+(i%2)*pi/24),z),(math.cos(q+(i%2)*pi/24),math.sin(q+(i%2)*pi/24),0))) for i,z in enumerate(np.linspace(zb+9,zt-9,11)) for q in np.arange(24)*pi/12]
    it=tube(28,26,H-3,zb+1.5); hi=[tf(cyl(4,40,-20,n=6),frame((0,0,z),(math.cos(q),math.sin(q),0))) for z in np.linspace(zb+10,zt-10,7) for q in np.arange(3)*pi/3]
    caps=[rev([(15.5,z0),(R+.6,z0),(R+.6,z1),(15.5,z1)]) for z0,z1 in((zt-1.5,zt),(zb,zb+1.5))]+[tube(31,27.8,3,zt-4),tube(31,27.8,3,zb+1)]
    a=np.arange(0,144)*2*pi/144; r=np.where(np.arange(144)%2==0,38.6,16.0); pp=CrossSection([np.stack([r*np.cos(a),r*np.sin(a)],1)]); pap=ext(pp-pp.offset(-.4),H-3.2,zb+1.6)
    return asm(('Кожух перфорированный',diff(sh,hl)-union(caps),'zinc_white',(0,0,0)),('Крышка',[union(caps[0],caps[2]),union(caps[1],caps[3])],'zinc_white',lambda c:(0,0,60 if c[2]>-40 else -60)),('Трубка внутренняя',diff(it,hi),'zinc_white',(0,0,190)),('Штора бумажная',pap-union(caps),'paper',(0,0,-190)),proxy=tube(2*R+1.2,31,H,zb))
F.add('p5',element(),C(0),ex=dz(480))
v4=union(rev([(0,-104.5),(21,-104.5),(21,-103),(23,-103),(23,-98.1),(15.2,-98.1),(13.,-95.),(7.5,-94.),(7.5,-80),(5,-78),(0,-78)])); v4=v4-cyl(9,26,-102)-union([box(40,4,8,(0,0,-93),a='ccl').rotate((0,0,q)) for q in(0,90)]); v4b=union(cyl(12.5,2.4,-92.5),cyl(5,14,-92)) ; F.add('p4',asm(('Корпус клапана',v4-cyl(13,3,-93.4),'steel'),('Золотник',cyl(8.6,2,-101.9)+cyl(5,18,-101),'brass',(0,0,-28)),('Пружина',spring(8,.9,8.0,n=4).bodies[0][0].translate((0,0,-99.8)),'spring',(0,0,-14))),C(0),ex=dz(565))
F.add('p3',spring(33,2.2,14.6,n=3.5,ends='closed'),C(-119.2),ex=dz(600))
def cap1():
    P=[(47.3,32.6),(47.3,-108),(45.5,-116),(39,-120.6),(20,-121.2),(0,-121.2)]; s=rev([(46.3,33.4),(47.6,33.4),(47.6,-107),(45.8,-116),(39.5,-120.8),(20,-121.),(0,-121.),(0,-119.7),(20,-119.7),(39,-119.5),(44.6,-115),(46.3,-107)]); s=s+rev([(47.5,24),(48.6,25),(48.6,27),(47.5,28)])
    for q in QL:       # выдавки-замки: внутри опираются на прижим 7
        lugi=ext(CrossSection.batch_hull([circ2(.6,(46.8*math.cos(q+t),46.8*math.sin(q+t))) for t in np.linspace(-.3,.3,7)]+[circ2(.6,(42.0*math.cos(q+t),42.0*math.sin(q+t))) for t in(-.22,.22)]),3.2,14.6); sct=lambda w: hull2([circ2(1,(70*math.cos(q+t),70*math.sin(q+t))) for t in(-w,w)]+[circ2(1)]); rec=ext((circ2(100)-circ2(93.4))^sct(.40),4.4,14.); s=s+ext((circ2(97.6)-circ2(94))^sct(.47),7.5,12.4); s=(s+lugi)-rec
    return s
F.add('p1',Part(cap1(),'paint_accent'),C(0),ex=dz(790)); F.add('p2',Part(rev([(45.6,30.95),(48.9,30.95),(48.9,33.85),(45.6,33.85)])-rev([(46.2,30),(47.7,30),(47.7,33.4),(46.2,33.4)]),'rubber'),C(0),ex=dz(765))
# ═════ 44, 45 ввёртные штуцеры, 42 штуцеры шлангов ═════
w45=Part(tube(27,20.3,1.5,0,c=.2),'copper')
def sh44():
    s=union(fast.rod(20,1.5,13.1,c0=1).translate((0,0,-13)),hexp(27,14,0,both=True)); return Part(diff(s,fast.tap(16,1.5,13).translate((0,0,1.02)),cyl(10,60,-30)),'zinc',proxy=diff(cyl(19,13,-13)+hexp(27,14,0),cyl(16.0,13,1.1),cyl(10,60,-30)))
def sh42():
    """штуцер шланга: резьба М16 вниз (z<0), шестигранник, хвостовик-ёлочка вверх"""
    s=union(fast.rod(16,1.5,11.6,c0=1).translate((0,0,-11.5)),hexp(24,9,0,both=True),cyl(13,42,8.5),[cyl(13.0,2.6,z,14.6) for z in(20,28,36,44)]); return Part(s-cyl(8.5,80,-20),'zinc')
s44,s42=sh44(),sh42(); F.add('p45',w45,T44+[T@Tr(0,0,15.52) for T in T44],ex=[T[:3,2]*k for k in(60,150) for T in T44]); F.add('p44',s44,[T@Tr(0,0,1.51) for T in T44],ex=[T[:3,2]*90 for T in T44]); E42=[T@Tr(0,0,17.05) for T in T44]
BJ_=port(2,'маслоподвод ткр',F.base); F.port('маслоподвод ткр',BJ_,'отбор масла к турбокомпрессору: резьба в главной магистрали блока (порт рис. 2), трубка — рис. 6',d=14.0,P=1.5)
F.port('датчик давления масла',[TS1,TS2],'бобышки М14×1,5 корпуса фильтра: первая вверх, вторая вправо от двигателя',d=14.0,P=1.5)
# ═════ масляный радиатор: на ушках боковин водяного радиатора рис. 17, перед ним; выводы — к двигателю ═════
Ei=I(); RT=port(17,'масляный радиатор',F.base); YC=(RT[0][1,3]+RT[2][1,3])/2; XE=RT[0][0,3]; ZC=(RT[0][2,3]+RT[1][2,3])/2; XT=XE+10.55; PT=40.; YL=262.
zt=[ZC+(2.5-i)*PT for i in range(6)]
def oilrad():
    ax=lambda z,y0,y1: [(0,y0,z),(0,y1,z)]; p=[]; r=PT/2; arcp=lambda y,zc,s: [(0,y+s*r*math.sin(t),zc+r*math.cos(t)) for t in np.linspace(0,pi,11)]
    path=[(0,-YL-46,zt[0])]
    for i in range(6):
        if i%2==0:
            path.append((0,YL+13,zt[i])); path+=arcp(YL+13,(zt[i]+zt[i+1])/2,1)[1:]
        elif i<5: path.append((0,-YL-14,zt[i])); path+=arcp(-YL-14,(zt[i]+zt[i+1])/2,-1)[1:]
        else: path.append((0,-YL-46,zt[i]))
    t=pipe(path,12,d=10,r=0,n=14); fins=[]; fy=np.arange(-240,241,12.)
    fin=tube(27,12.1,.6,-.3,n=8)
    fins=[tf(fin,frame((0,y,z),(0,1,0))) for z in zt for y in fy]; nutp=[]
    for z in(zt[0],zt[5]):
        T=frame((0,-YL-44,z),(0,-1,0)); n=hexp(24,16,0,both=True)+cyl(18,9,-8.5,c=1); nutp.append(tf(diff(n,fast.tap(16,1.5,12.4).translate((0,0,3.62)),cyl(10,40,-20)),T))
    return asm(('Трубка-змеевик',t-union([tf(cyl(18,9,-8.5),frame((0,-YL-44,z),(0,-1,0))) for z in(zt[0],zt[5])]),'steel'),('Гайка-штуцер',nutp,'steel',(0,-60,0)),('Пластина охлаждающая',fins,'alu',(-70,0,0)),proxy=union([t]+nutp)).mirror('y')
oR=oilrad(); eO=V(0,0,0)
def rail(rear):
    """31 — передняя планка-швеллер, 33 — задний кронштейн с проушинами; в полках полукруглые гнёзда под трубки. Начало — ось трубок"""
    W=26.; H=5*PT+40; sx=1 if not rear else -1; xw=sx*8.0; t=2.5 if rear else 2.0; web=on('yz',ext(rect2(W,H,3,(0,ZC)),t,(xw-t) if rear else xw)); lips=[box(6.9 if rear else 7.4,2.0,H,(sx*(4.65 if rear else 4.4),s*(W/2-1),ZC-H/2),a='ccl') for s in(1,-1)]; q=union(web,lips)-union([tf(cyl(12.2,60,-30),frame((0,0,z),(0,1,0))) for z in zt])
    if rear:
        out_=[]
        for zz in(RT[0][2,3],RT[1][2,3]): sg=1 if zz>ZC else -1; out_.append(on('yz',ext(hull2([circ2(27,(38,zz)),circ2(27,(33,zz)),rect2(4,30,0,(11,zz-sg*14))])+hull2([rect2(26,2,0,(0,zz-sg*30)),rect2(20,2,0,(3,zz-sg*2))]),t,xw-t)))
        q=union(q,out_); q=q-union([on('yz',ext(slot2(18,9,0,(38,zz)),20,xw-10)) for zz in(RT[0][2,3],RT[1][2,3])])
    return q-union([on('yz',ext(circ2(6.6,(0,z)),60,-30)) for z in bz34])
bz34=[(zt[0]+zt[1])/2,(zt[2]+zt[3])/2,(zt[4]+zt[5])/2]; r33=Part(rail(True),'paint_black'); r31=Part(rail(False),'paint_black'); r33m,r31m=r33.mirror('y'),r31.mirror('y')
with F.sub(Ei):
    OR=Tr(XT,YC,0); F.add('p28',oR,OR); b34,w30,n29=F.P('p34'),F.P('p30'),F.P('p29')
    for s in(1,-1):
        T=OR@Tr(0,s*YL,0); F.add('p33',r33 if s>0 else r33m,T,ex=(-150,0,0)); F.add('p31',r31 if s>0 else r31m,T,ex=(130,0,0))
        F.add('p34',b34,[T@Tr(-10.5,0,z)@Ry(-90) for z in bz34],ex=(-240,0,0)); F.add('p30',w30,[T@Tr(10.05,0,z)@Ry(90) for z in bz34],ex=(175,0,0)); F.add('p29',n29,[T@Tr(10.05+w30.info['h'],0,z)@Ry(90) for z in bz34],ex=(200,0,0))
    b37,w36,n35=F.P('p37'),F.P('p36'),F.P('p35'); Tb=[t@Tr(0,0,2.55) for t in RT]; Tn=[t@Tr(0,0,-2.55)@Rx(180) for t in RT]; F.add('p37',b37,Tb,ex=(-95,0,0)); F.add('p36',w36,Tn,ex=(-190,0,0)); F.add('p35',n35,[t@Tr(0,0,w36.info['h']) for t in Tn],ex=(-215,0,0))
F.skip(1,'ASM',of=['p1','p2','p3','p4','p5','p6','p7','p8','p9','p10','p11','p12','p13']); F.skip(2,'ALT',of=['p1','p5','p11']); F.skip(3,'ASM',of=['p6','p7']); F.skip(4,'ASM',of=['p22','p14','p1']); F.skip(5,'ASM',of=['p22','p17','p18','p19','p24']); F.skip(6,'ASM',of=['p28','p31','p33'])
# ═════ шланги ═════
Ho=[OR@frame((0,YL+44+16.03,z),(0,1,0)) for z in(zt[0],zt[5])]; Hf=[E42[1],E42[0]]      # шланги перекрещены, как на чертеже: верхний вывод радиатора — к нижнему штуцеру фильтра
VIA=[[(321,-374,zt[0]),(236,-374,296),(20,-374,186),(Hf[0][0,3],-374,Hf[0][2,3])],[(321,-401,zt[5]),(20,-401,168),(Hf[1][0,3],-401,Hf[1][2,3])]]; RV=[(44,60,90,44),(44,120,46)]
OD,ID=21.,13.2; TL=11.
def hose_path(a,b,via,r):
    p0,p1=a[:3,3]+a[:3,2]*TL,b[:3,3]+b[:3,2]*TL; return round_path([p0]+[V(*v) for v in via]+[p1],[0,*r,0])
band=Part(union(tube(OD+1.7,OD+.1,10,-5),tube(OD+3.1,OD+1.6,10,-5)-box(9,40,20,(-OD/2-4,0,-10),a='ccl'),box(1.0,14,10,(OD/2+3.2,5,-5),a='ccl')+box(2.4,1.0,10,(OD/2+2.3,-1.5,-5),a='ccl')),'zinc_white'); xb=OD/2+1.6
bk=box(10.2,15,13,(xb+5.15,0,-6.5),a='ccl')-box(8,17,10.6,(xb+4.95,0,-5.3),a='ccl')-box(3,8,10.2,(xb,0,-5.1),a='ccl')-cyl(6.9,30,-15,n=16).translate((xb+5.75,0,0)); bk=Part(bk,'zinc_white'); ctr=fast.cotter(6.3,22.4,bend=0)
with F.sub(Ei):
    for i,(row,mt) in enumerate((('p32',0),('p38',1))):
        P=hose_path(Ho[i],Hf[i],VIA[i],RV[i]); ez=V(0,0,(40,-40)[i]); F.add(row,Part(pipe(P,OD,d=ID,r=0,n=16),'hose'),ex=ez); g_=spiral_guard(P,OD+.1,pitch=9.,w=7.4,t=1.3,s0=46,s1=60,tmax=9000); F.add('p43',g_,ex=ez*2.2)
        Tn_=(P[1]-P[0])/np.linalg.norm(P[1]-P[0]); Tm_=(P[-2]-P[-1])/np.linalg.norm(P[-2]-P[-1])
        for e,(H,p_,d_) in enumerate(((Ho[i],P[0],Tn_),(Hf[i],P[-1],Tm_))):
            K=frame(p_+d_*15,d_,(0,0,1) if e==0 else (.2,0,1)); dv=V(*d_); kx=-40 if e==0 else 70; F.add('p42',s42,H,ex=ez-dv*(30 if e==0 else 55)); F.add('p41',band,K,ex=ez+dv*kx*(0 if e==0 else -.2)+V(0,0,34*(1-e))); F.add('p40',bk,K,ex=ez+V(0,0,58)); F.add('p39',ctr,K@Tr(xb+5.75,0,-1)@Ry(-90)@Tr(-7,0,0),ex=ez+V(0,0,85))
FO='6,7,8,9,10,11,12,13,14,15,16,17,18,19,20,21,22,23,24,25,26,27,44,45'
F.view=[dict(dir='-122,25',ex=1.0,only=','.join('p'+k for k in FO.split(',')),crop=(0,0,.6,.64)),dict(dir='-122,25',ex=1.0,only='p1,p2,p3,p4,p5',crop=(.6,.05,1,.52)),dict(dir='28,22',ex=1.0,only=','.join(f'p{k}' for k in range(28,46)),crop=(0,.64,1,1))]
F.notes+=['Рис. 8: корпус фильтра построен по площадке блока 108×92 мм (порт рис. 2), форма — по чертежу; пробки 27 заглушают прилив у нижнего заднего угла и бобышку спереди, штуцеры 44 масляного радиатора — в двух бобышках М20 на правой стороне; бобышек под два датчика давления на чертеже не видно, они добавлены','Рис. 8: размеры фильтра (Ø95×154, элемент Ø83×102) — по пропорциям чертежа; ось фильтра отнесена от блока на 88 мм, чтобы колпак прошёл мимо фланца поддона','Рис. 8: прокладка поз. 20 одна (под пробкой сливного клапана) — как в таблице, хотя на чертеже показаны две','Рис. 8: масляный радиатор закреплён четырьмя болтами М8 на ушках боковин водяного радиатора (рис. 17), между ним и охладителем наддувочного воздуха; шланги идут к двигателю над отводящей трубой рис. 17 и перекрещиваются, как на чертеже']
F.save()
