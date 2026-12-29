"""Рис. 36 — рулевой механизм 64229-3400010-60 с распределителем: винт — шариковая гайка-рейка — сектор вала сошки, торсион, роторный распределитель.
Оси рисунка: начало — на оси винта против вала сошки; +Z вдоль винта вверх (к колонке), +Y вдоль вала сошки наружу машины, +X вперёд (от сектора к спинке гайки)."""
import sys,os; sys.path.insert(0,os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from registry import *; from rot import *; from sdf import *; from layout import SW,PITMAN
F=Fig(36); rad=math.radians
# ════════ положение в машине ════════
AC=66.5                                                  # межосевое: ось винта — ось вала сошки
Sx,Sz=PITMAN['axis'][0],PITMAN['axis'][2]; ax_=np.array(SW['axis']); ax_=ax_/np.linalg.norm(ax_)
ZJ=1050.; J=np.array(SW['c'],float)-ax_*((SW['c'][2]-ZJ)/ax_[2])                       # центр карданного шарнира на оси рулевой колонки
LJ=math.hypot(Sx-J[0],Sz-J[2]); t=math.atan2(Sx-J[0],J[2]-Sz)+math.asin(AC/LJ)         # наклон винта: ось проходит через шарнир и на расстоянии AC от вала сошки
u=np.array([-math.sin(t),0,math.cos(t)]); n_=np.array([math.cos(t),0,math.sin(t)]); P0=np.array([Sx,J[1],Sz])+AC*n_; F.base=frame(P0,u,n_); ZC=float((J-P0)@u)
YM=float(port(59,'рулевой механизм',F.base)[0][1,3]); FT=np.array([(T[0,3],T[2,3]) for T in port(59,'рулевой механизм болты',F.base)])      # плоскость плиты кронштейна (y<0) и её резьбовые отверстия
YF=54.; SX=-AC; EAR=[6.7+90*k for k in range(4)]; EAR4=[18.2+90*k for k in range(4)]; RB=63.  # торцы картера ±YF; болты М10 крышек сектора
SP=lambda a,r,y: (SX+r*math.cos(rad(a)),y,r*math.sin(rad(a)))
YA=lambda x,y,z,s=1: frame((x,y,z),(0,s,0),(1,0,0)); SH=YA(SX,0,0); G4=SH@Rx(180)       # SH: ось вала сошки, +z к сошке; G4: +z к лонжерону
XZ=lambda cs,y0,y1: on('xz',ext(cs,y1-y0,-y1)); yc=lambda D,y0,y1,x=SX,z=0.,**k: tf(cyl(D,y1-y0,**k),YA(x,y0,z)); yr=lambda P,**k: tf(rev(P,**k),SH)
EP=[frame(SP(a,RB,YF+13),(0,1,0)) for a in EAR]; EM=[frame(SP(a,RB,-YF-13),(0,-1,0)) for a in EAR4]; A45=[45,135,225,315]
def oseal(ri,ro,h,mat='rubber'):
    """резиновое кольцо, обжатое в канавке: сечение — скруглённый прямоугольник ri…ro × h, z=0…h"""
    w=ro-ri; return Part(tf(Manifold.revolve(rect2(w,h,min(w,h)*.42).translate(((ri+ro)/2,h/2)),56),I()),mat,h=h)
EXG=np.array((235.,235.,40.)); ez=lambda x=0,y=0,z=0: tuple(EXG+(x,y,z))                  # общий вынос винта с гайкой: влево от картера, как на чертеже
def castle(d,P):
    """корончатая гайка по чертежу: шестигранник во всю высоту, шесть прорезей посередине граней (прорезь — вдоль местной X)"""
    q=fast.nut(d,P,kind='castle'); m=q.info['h']; b=q.bbox(); S=round(min(b[1][0]-b[0][0],b[1][1]-b[0][1])); w=max(1.2,d*.2); hx=hexp(S,m,both=True).rotate((0,0,30))
    s=diff(hx,fast.tap(d,P,m+4).translate((0,0,-2)),[box(S*2,w,m,(0,0,m*.647),a='ccl').rotate((0,0,60*i)) for i in range(3)])
    return Part(s,'zinc',low=[(hexp(S,m).rotate((0,0,30))-cyl(d,m+2,-1,n=12),'zinc')],kind='nut',h=m,d=d,S=S)
far=lambda s,m,e=.5: [((s.bodies[0][0] if isinstance(s,Part) else s).simplify(e),m)]      # вид издали
# ════════ винт, шарики, гайка-рейка ════════
RBL,PH,DB=18.5,13.0,7.938; M_=5.5; HN=46.0; ZCI=(-1.5*PH,1.5*PH); ZS=(-39.3,0,39.3)
def circuit(zc,h,r=10):
    """дорожка одного потока: 2,5 витка по винту и возврат через направляющую на спинке гайки"""
    a=np.radians(np.linspace(90,990,181)); H=np.stack([RBL*np.cos(a),RBL*np.sin(a),zc+PH*(a-rad(540))/(2*pi)],1); z0,z1=H[0][2],H[-1][2]
    return H,np.asarray(round_path([(0,-RBL,z1),(h,-RBL,z1),(h,RBL,z0),(0,RBL,z0)],[0,r,r,0]))
def resample(P,n):
    s=np.r_[0,np.cumsum(np.linalg.norm(np.diff(P,axis=0),axis=1))]; q=np.arange(n)*s[-1]/n; return np.stack([np.interp(q,s,P[:,k]) for k in range(3)],1),s[-1]
hB=36.6
for _ in range(20): H,R=circuit(0,hB); hB+=(51*(DB+.03)-resample(np.vstack([H,R[1:]]),51)[1])/2      # высота направляющей — чтобы 51 шарик встал вплотную
BL=[resample(np.vstack([H,R[1:]]),51)[0] for H,R in (circuit(zc,hB) for zc in ZCI)]
a0=math.atan2(BL[0][0][1],BL[0][0][0])-2*pi*BL[0][0][2]/PH; hx=lambda z0,z1,k=18: np.stack([[RBL*math.cos(2*pi*z/PH+a0),RBL*math.sin(2*pi*z/PH+a0),z] for z in np.linspace(z0,z1,int((z1-z0)/PH*k)+1)])
def screw():
    s=rev([(0,-91.2),(13.5,-91.2),(15,-89.7),(15,-71),(17.7,-71),(17.7,71),(15,71),(15,92.5),(13.9,93.5),(13.9,96),(0,96)],48)
    sp=ext(spline2((28,1.5)),35,94)^rev([(0,94),(14.2,94),(14.2,127.2),(12.4,129),(0,129)]); s=union(s,sp)
    return diff(s,pipe(hx(-60,58),DB+.16,r=0),cyl(14.2,90,54),rev([(0,125),(7.1,125),(9.2,129.1),(0,129.1)]),rev([(0,-92),(4.5,-92),(1.2,-86),(0,-82)]),yc(5.02,-30,30,0,64.5),torus(35.4,1.6,68))
scr=Part(screw(),'steel_bright',low=[(cyl(35,183,-91.5,n=16)+cyl(28,40,90,n=16),'steel_bright')]); rk0=rack(M_,6,44,h=16); LR=rk0.info['L']; TR=frame((-33.5,0,-LR/2),(-1,0,0),(0,0,1))
def nut():
    b=ext(poly2([(-28.4,-22),(-15,-22),(-9,-26.5),(34,-26.5),(34,26.5),(-9,26.5),(-15,22),(-28.4,22)],1.2),2*HN,-HN); s=union(b,rk0.tf(TR).bodies[0][0]^box(60,60,2*HN,(-30,0,-HN),a='ccl')); cut=[cyl(37.6,120,-60)]
    for zc in ZCI: H,R=circuit(zc,hB); cut+=[pipe(H[::2],DB+.34,r=0),pipe(R,10.7,r=0)]
    cut+=[ball(DB+.5,tuple(p)) for q in BL for p in q if -4<p[0]<8 and abs(p[1])>17.5]
    return fast.tapped(diff(s,cut),[frame((34,0,z),(1,0,0)) for z in ZS],6,1.0,9)
pr=union(box(43,53,2*HN,(12.5,0,-HN),a='ccl'),box(20,44,2*HN,(-18,0,-HN),a='ccl')-box(20,38,82,(34,0,-41),a='ccl'),box(6,40,86,(-30.5,0,-43),a='ccl'))-cyl(37.7,120,-60); nutp=Part(nut(),'steel',low=[(pr,'steel')],proxy=diff(pr,[pipe(circuit(zc,hB)[1],10.7,r=0) for zc in ZCI],[pipe(circuit(zc,hB)[0][::3],DB+.5,r=0) for zc in ZCI],[ball(DB+.5,tuple(p)) for q in BL for p in q if -4<p[0]<8 and abs(p[1])>17.5],[cyl(6,20,0).transform(frame((25,0,z),(1,0,0))[:3,:4]) for z in ZS]))
def guide():
    """направляющая: желоб с загнутыми концами, открытый к гайке"""
    R=circuit(0,hB)[1]; s=(pipe(R,10.5,r=0)-pipe(R,8.4,r=0))^box(60,80,90,(13,0,-45),a='lcl'); q=R[R[:,0]>16]; return Part(diff(s,[pipe(q-[d,0,0],8.4,r=0) for d in(2.5,5,8)]),'steel')
gd=guide()
def clampbar():
    """прижим: лента с двумя горбами над направляющими и тремя отверстиями"""
    x0,xt=34.75,hB+6.0; P=[(x0,-45),(x0,-33.6),(xt,-31),(xt,-8),(x0,-5.6),(x0,5.6),(xt,8),(xt,31),(x0,33.6),(x0,45)]; return drill(on('xz',ext(strip2(P,1.3,1.0),15,-7.5)),[frame((x0+2,0,z),(1,0,0)) for z in ZS],6.4,8)
F.add(37,scr,ex=ez()); F.add(38,nutp,ex=ez()); T,E=[],[]
for q in BL:
    for p in q: T.append(Tr(*p)); E.append(ez(62) if p[0]>21.5 else ez())
F.add(36,fast.balls(DB),T,ex=E); F.add(35,gd,[Tr(0,0,zc) for zc in ZCI],ex=ez(62)); F.add(32,Part(clampbar(),'steel_dark'),ex=ez(125))
w6=F.P(34); WT=[frame((35.45,0,z),(1,0,0)) for z in ZS]; F.add(34,w6,WT,ex=ez(160)); F.add(33,fast.bolt(6,8,head_='pan',drive='slot'),[q@Tr(0,0,w6.info['h']) for q in WT],ex=ez(190))
# ════════ подшипники винта ════════
brg_=taper_bearing(30,72,20.75,19,16); F.add(19,brg_,[Tr(0,0,71),Tr(0,0,-71)@Rx(180)],ex=[ez(0,0,95),ez(0,0,-95)])
# ════════ вал сошки с сектором ════════
sg_=sector_gear(M_,12,4,44,hub=(50,44)); TS=Tr(0,22,0)@TR@mate(rk0,sg_,LR/2); cn=castle(33,1.5); YNUT=141.5; CH=YNUT+cn.info['h']*.83; SPL=(97.4,43.0,44.0,40.0)      # шлицы под сошку: начало, длина, Ø у буртика, Ø у резьбы
def pitman():
    s=union(yr([(0,-50),(21,-50),(22.5,-48.5),(22.5,96),(21.6,97.5),(0,97.5)]),yr([(0,-22),(26,-22),(27,-21),(27,21),(26,22),(0,22)]),sg_.tf(TS).bodies[0][0],
        tf(Manifold.extrude(spline2((44,1.5)),SPL[1],0,0,(40/44,40/44)),SH@Tr(0,0,SPL[0])),yc(30.4,140,143.5),tf(fast.rod(33,1.5,33.5,c0=1.2,c1=1.8),SH@Tr(0,0,142.5)))
    return diff(s,PCUT)
PCUT=[yr([(0,-51),(14,-51),(14,-36),(0,-36)]),yr([(0,178),(5,178),(1.5,171),(0,167)]),tf(cyl(5.4,60,-30),frame((SX,CH,0),(0,0,1)))]
psp=diff(union(yc(45,-50,97.5),yc(54,-22,22),sg_.tf(TS).proxy if sg_.proxy is not None else yc(66,-22,22),tf(cyl(43.2,43,0,39.2),SH@Tr(0,0,97.4)),yc(31,140,176)),PCUT); ps_=pitman(); F.add(18,Part(ps_,'steel_bright',low=[(psp.simplify(.3),'steel_bright')],proxy=psp),ex=(0,150,0))
# ════════ картер ════════
def outline(r0,r1,rr=RB,ang=EAR,k=9):
    """контур крышки: круг и четыре ушка под болты"""
    c=circ2(2*r0); P=lambda a,q: (q*math.cos(rad(a)),q*math.sin(rad(a)))
    for a in ang: c=c+CrossSection.batch_hull([circ2(2*r1,P(a,rr)),circ2(2*r1+12,P(a,.55*rr))])
    return c.offset(k,JoinType.Round).offset(-k,JoinType.Round)
O4=outline(55.5,11,ang=EAR4);      # ушки крышки 4 довёрнуты на 11,5°: заднее отходит от рычага педали тормоза (рис. 42)
O4x=O4.translate((SX,0)); O27=outline(60,11.5); O27x=O27.translate((SX,0)); yb=-YM; TH=20.0; TP_=13.0; YC4=YF+11.3      # TH — толщина под болтами (бобышки), TP_ — сама плита; за YC4 окно крышки 4 открыто назад
def case():
    pl=CrossSection.batch_hull([circ2(40,tuple(p)) for p in FT]); qz=[(np.linalg.inv(F.base)@[x,0,z,1])[[0,2]] for x,z in((880,597),(972,597),(972,704),(880,704))]
    ap=(O4x.offset(1.6)+poly2([tuple(p) for p in qz],0)).offset(4,JoinType.Round).offset(-4,JoinType.Round); ap0=O4x.offset(1.6).offset(4,JoinType.Round).offset(-4,JoinType.Round); rnd=lambda c,r=3.5: c.offset(-r,JoinType.Round).offset(r,JoinType.Round)      # окно под крышку 4, сзади открытое: там кронштейн рессоры
    ys=lambda cs,y0,y1,r: on('xz',sprism(cs,y1-y0,-y1,r))
    s=sunion(scyl(105,188,-88,2),sprism(outline(56,13,57,A45),18,-88,2),srev([(0,48),(53,48),(57,53),(57,71),(54,74.5),(54,84),(0,84)],1),sprism(outline(59,12,56,A45),20,80,2),      # труба винта, нижний и верхний фланцы
       ys(circ2(123,(SX,0)),-YF+1,YF-6,2),ys(O27x.offset(.6),YF-20,YF,1.5),ys(rnd((O4x.offset(8)^pl.offset(4))-ap,2.5),-yb,-YF+1,2),ys(O4x.offset(1),-YF,-YF+24,2),ys(rnd(pl-ap),-yb,-yb+TP_,2),*[ys(circ2(34.5,tuple(p)),-yb,-yb+TH+2,1.5) for p in FT],ys(O4x.offset(7.5)-ap0,-YC4,-YF+1,2),              # бочка вала сошки, фланец крышки 27, горловина крышки 4, привалочная плита
       ys(CrossSection.batch_hull([circ2(90,(SX,0)),circ2(70,(0,0))]),-38,38,4),sbox(56,40,128,6,at=(6,-52,-8),a='ccc'),sbox(70,16,30,5,at=(40,-68,30),a='ccc'),k=6)      # переход бочки в трубу, рёбра плиты
    s=s.face(Tr(0,0,100),D=145).face(Tr(0,0,-88)@Rx(180),D=145).face(YA(0,YM,0,-1)); s=s.drill([frame(SP(a,RB,sg*YF),(0,sg,0)) for sg,E_ in((1,EAR),(-1,EAR4)) for a in E_],9.2,14)
    hole=lambda d,h: rev([(0,.01),(d/2,.01),(d/2,-h),(0,-h-d*.3)],20); P=lambda r,q: (r*math.cos(rad(q)),r*math.sin(rad(q)))
    m=s.cut(XZ(CrossSection.compose([circ2(56,tuple(p)) for p in FT])-pl,YM-2,YM+TH+4),XZ(O27x.offset(4),YF,YF+30),cyl(90,155,-89),cyl(72.02,40,65),cyl(92,6,95),yc(102,-YF-40,YF+1),XZ(ap.offset(-.05),YM-5,-YC4),XZ(ap0.offset(-.05),-YC4-.1,-YF+.001),torus(90,1.4,-25),*[tf(hole(10.8,12.5),Tr(*P(57,q),-88)@Rx(180)) for q in A45],*[tf(hole(9.2,15),Tr(*P(56,q),100)) for q in A45],
       *[yc(17,YM-1,YM+30,*p) for p in FT],*[yc(30,YM+TH,YM+TH+17,*p) for p in FT]).cast(res=2.2,simplify=.12)
    PB=[(SP(EAR[0],RB,0),1),(SP(EAR4[0],RB,0),-1)]; bb=[tf(cyl(20,9,-46,c=1),frame(p,(0,sg,0))@Rx(180)) for p,sg in PB]      # приливы в трубе: иначе два ближних к винту отверстия М10 вышли бы в масляную полость
    return Part(union(m,*bb)-union([tf(rev([(0,YF+1),(4.6,YF+1),(4.6,41.4),(0,40.2)],20),frame(p,(0,sg,0))) for p,sg in PB]),'cast_iron')
cs_=case(); F.add(7,Part(cs_.bodies,low=far(cs_,'cast_iron')))
# ════════ вкладыши, иглы, кольца ════════
LP,LM=SH@Tr(0,0,YF-31),G4@Tr(0,0,YF-31); XC=np.array((-110.,-330.,-170.))      # XC — вынос крышки 4 с заглушкой вбок, как на чертеже
ln=Part(drill(rev([(31.1,0),(49.6,0),(50.92,1.4),(50.92,28.4),(48.6,28.4),(48.6,30.9),(23,30.9),(23,20.6),(27.55,20.6),(27.55,4),(31.1,4)],64),[(40*math.cos(q),40*math.sin(q),30.9) for q in np.radians(np.arange(0,360,30))],8.1,9),'steel')
def needles():
    """двухрядный роликовый подшипник ИК8-45×55×16: сепаратор и два ряда роликов Ø5"""
    n=18; ro=lambda D,L,z: [cyl(D,L,z+q,n=12).translate((25.0,0,0)).rotate((0,0,360*i/n)) for i in range(n) for q in(0,7.6)]
    return asm(('Сепаратор',tube(53.4,46.6,16)-union(ro(5.1,6.4,1.0)),'brass'),('Ролик',ro(4.96,6.2,1.1),'steel_bright',lambda c:(c[0]*.7,c[1]*.7,(c[2]-8)*3)),kind='bearing',h=16)
F.add(22,ln,[LP,LM],ex=[(0,405,0),(0,-215,0)]); F.add(21,needles(),[LP@Tr(0,0,4.3),LM@Tr(0,0,4.3)],ex=[(0,372,0),(0,-150,0)]); F.add(20,Part(rev([(22.8,0),(30.9,0),(30.9,3.8),(22.8,3.8)],48),'steel'),LP@Tr(0,0,.1),ex=(0,340,0))
F.add(23,oseal(48.7,50.95,2.4),[LP@Tr(0,0,28.45),LM@Tr(0,0,28.45)],ex=[(0,428,0),(0,-250,0)])
FX=[SH@Tr(0,-40,YF),G4@Tr(0,40,YF)]; F.add(6,Part(diff(cyl(8,15,-8,c=.8),box(1.2,10,2,(0,0,5.4),a='ccl')),'steel_dark'),FX,ex=[(0,452,0),tuple(XC+(0,75,0))])
# ════════ крышка с манжетами ════════
def cover27():
    s=union(XZ(O27x,YF,YF+13),yr([(0,YF),(41,YF),(41,YF+34),(39.5,YF+38),(0,YF+38)],n=64),yr([(40.9,YF+12.9),(45,YF+12.9),(41,YF+17),(40.9,YF+17)],n=64))
    return drill(diff(s,yc(47,YF-1,YF+20),yc(65,YF+6,YF+40),yc(68,YF+32.4,YF+35),yc(72,YF-1,YF+.6),tf(cyl(8.05,8.4,-1),FX[0])),EP,10.6,14)
yy=YF+6.05; cl=fast.circlip_int(65); pr30=Part(rev([(23,0),(32.4,0),(32.4,3),(30.4,3),(30.4,1.8),(26.6,1.8),(26.6,3),(24.5,3),(23,1.5)],48),'nylon')
F.add(28,Part(cover27(),'cast_iron'),ex=(0,490,0)); F.add(26,oil_seal('1,2-45×65-3'),[SH@Tr(0,0,yy+10)@Rx(180),SH@Tr(0,0,yy+23.1)@Rx(180)],ex=[(0,560,0),(0,580,0)])
F.add(31,pr30,[SH@Tr(0,0,yy+10.05),SH@Tr(0,0,yy+23.15)],ex=[(95,545,95),(95,560,95)]); F.add(2,cl,[SH@Tr(0,0,YF+32.5),G4@Tr(0,0,YF+34)],ex=[(95,590,95),tuple(XC+(0,-165,0))])
F.add(27,Part(yr([(22.4,YF+38.2),(41.05,YF+38.2),(41.05,YF+28),(44.6,YF+28),(44.6,YF+39),(42.4,YF+41.2),(37,YF+41.2),(35,YF+43.2),(27,YF+43.2),(27,YF+41.4),(22.4,YF+41.4)],n=56),'rubber'),ex=(0,632,0)); F.bolt_up(EP,0,top=[24,25],ex=(0,505,0))
# ════════ крышка регулировочная, пружина, шайба, винт, гайка, заглушка ════════
def cover4():
    s=union(ext(O4,13,YF),rev([(0,YF),(46.5,YF),(46.5,YF+16),(42,YF+19),(42,YF+39.5),(41,YF+40.5),(0,YF+40.5)],64))
    s=diff(s,cyl(64.05,22,YF-1),cyl(45.05,40,YF),cyl(65.05,12,YF+30),cyl(68,2.5,YF+33.95),cyl(90,1.6,YF-1),cyl(8.05,8.4,YF-1).translate((0,40,0)),[box(9,6,7,(33,0,YF-1),a='ccl').rotate((0,0,q)) for q in(20,200)]); return drill(tf(s,G4),EM,10.6,14)
F.add(5,Part(cover4(),'cast_iron'),ex=tuple(XC)); F.bolt_up(EM,0,top=[24,25],ex=tuple(XC+(0,-25,0))); F.add(42,spring(26,3,20,3),G4@Tr(0,0,36),ex=(0,-275,0)); star=[]
for a in np.arange(8)*pi/4: star+=[(r*math.cos(a+d),r*math.sin(a+d)) for r,d in((31.4,-.17),(31.4,.17),(26,.24),(26,.545))]
F.add(43,Part(ext(poly2(star,.8)-circ2(18.4),1.9),'steel_dark'),G4@Tr(0,0,56.05),ex=(0,-310,0))
adj=diff(union(tf(fast.rod(42,1.5,15,c0=1,c1=1),Tr(0,0,58)),cyl(17.4,23,36.05,c=1.5)),ext(ngon2(6,14),12,61.5),box(60,10,5,(0,0,69),a='ccl'),box(30,60,5,(29,0,69),a='ccl')); F.add(44,Part(adj,'steel'),G4,ex=(0,-345,0))
F.add(45,Part(diff(rev([(20,58),(30,58),(31.9,59.5),(31.9,74.9),(20,74.9)],64),fast.tap(42,1.5,30).translate((0,0,50)),[cyl(5,8,70).translate((26.5*math.cos(q),26.5*math.sin(q),0)) for q in(.6,.6+pi)]),'steel',proxy=tube(63.8,42.6,16.9,58)),G4,ex=(0,-385,0))
F.add(3,Part(rev([(0,77),(21.6,77),(22.4,77.8),(22.4,79),(20.9,79),(20.9,81.2),(22.4,81.2),(22.4,84.05),(32.4,84.05),(32.4,87.4),(31.5,87.9),(12,87.9),(11,85.5),(0,85.5)],56),'steel_dark'),G4,ex=tuple(XC+(0,-115,0))); F.add(4,oseal(20.95,22.5,2.0),G4@Tr(0,0,79.1),ex=tuple(XC+(0,-70,0)))
# ════════ гайка вала сошки, болты к кронштейну рамы ════════
F.add(29,cn,SH@Tr(0,0,YNUT)@Rz(90),ex=(120,640,60)); F.add(30,fast.cotter(5,60,hole_l=50.8),frame((SX,CH,24.5),(0,1,0),(0,0,-1)),ex=(120,640,170)); F.bolt_up([frame((x,YM+TH,z),(0,1,0)) for x,z in FT],0,top=[8,9],ex=(0,65,0))
# ════════ прокладки и нижняя крышка ════════
gsk=outline(52,12.2,57,A45); C57=[(sx*40.3,sy*40.3) for sx in(1,-1) for sy in(1,-1)]; ZB=-88.0
for k,(row,th,m) in enumerate(((10,.5,'paronite'),(11,.3,'steel_bright'),(12,.2,'steel_bright'),(13,.15,'steel_bright'))): ZB-=th; F.add(row,Part(ext(gsk-circ2(90.6)-circ2(12.8,C57[0])-circ2(12.8,C57[1])-circ2(12.8,C57[2])-circ2(12.8,C57[3]),th-.01),m),Tr(0,0,ZB),ex=(0,0,-62-24*k))
B15=[Tr(x,y,ZB-13.9)@Rx(180) for x,y in C57]; c15=diff(union(ext(rect2(107,107,14),13.9,ZB-13.9),cyl(88,3,ZB-16.5,c=1),cyl(89.8,-ZB-72,ZB-.01,c2=1)),cyl(72.02,40,-91.76),cyl(50,10,-96),cyl(94,5.2,-83.2)-cyl(82.6,6,-84))
F.add(16,Part(drill(c15,B15,12.8,20),'cast_iron'),ex=(0,0,-185)); F.add(17,oseal(41.35,44.98,5.0),Tr(0,0,-83.1),ex=(0,0,-160)); F.bolt_up(B15,0,top=[14,15],ex=(0,0,-190))
# ════════ торсион, фиксатор, кольцо ════════
ZT=176.0
F.add(40,Part(diff(rev([(0,57),(6,57),(7,58),(7,73),(5.3,78),(5.3,ZT-6),(8.4,ZT),(8.4,ZT+29),(7.6,ZT+30),(6.4,ZT+30),(4,ZT+30.6),(4,ZT+38.5),(3.4,ZT+39),(0,ZT+39)],40),yc(5.0,-30,30,0,64.5),torus(16.8,1.2,ZT+4),yc(6.02,-20,20,0,ZT+10)),'spring'),ex=ez(0,0,165))
F.add(41,fast.pin(5,34),YA(0,-17,64.5),ex=ez(0,-75,0)); F.add(39,oseal(4.02,5.98,2.2),Tr(0,0,ZT+33),ex=ez(0,0,215))
# ════════ распределитель с входным валом (строка 1: своих строк у его деталей нет) ════════
ZD=100.0; Z1=180.0; Z2=196.0; RP=64.0; LV=dict(a=(114,122.),p=(58,140.),b=(91,158.),t=(-25,160.)); PD={k:np.array([math.cos(rad(a)),math.sin(rad(a)),0]) for k,(a,_) in LV.items()}; BP={k:frame(PD[k]*RP+[0,0,z],PD[k],(0,0,1)) for k,(a,z) in LV.items()}
def dbody():
    o=outline(50,13,56,A45,14); s=sunion(sprism(o,16,ZD,2),scyl(94,70,ZD+4,2),sprism(o,20,Z1-20,2),*[scyl(24.4,Z1-ZD-6,ZD+3,1).mv(56*math.cos(rad(q)),56*math.sin(rad(q)),0) for q in A45],*[scyl(38,30,-29,1.5).tf(T) for T in BP.values()],k=4)
    s=s.face(Z1).face(Tr(0,0,ZD)@Rx(180))
    for T in BP.values(): s=s.face(T,D=62)
    B=lambda d,k,h: tf(rev([(0,.01),(d/2+.8,.01),(d/2,-.8),(d/2,-h),(0,-h-d*.3)],24),BP[k]); s=s.cut(cyl(62.1,Z1-ZD-5.9,ZD+6),cyl(76,20,Z1-6),*[tf(cyl(9 if k!='t' else 14,40,-40),BP[k]) for k in BP],*[B(16.6 if k!='t' else 20.4,k,17) for k in BP],*[cyl(10.6,120,ZD-5).translate((56*math.cos(rad(q)),56*math.sin(rad(q)),0)) for q in A45]).cast(res=2.0,simplify=.12)
    sp=union(cyl(91.5,5.2,95.0),tube(71.6,50,3.3,91.85)); s=union(s,sp)-cyl(50,20,90); return s-cyl(45,30,90)
def sleeve():
    """гильза распределителя: на шлицах винта, три кольцевые канавки с окнами и четыре фторопластовых кольца"""
    s=rev([(14.8,107),(21,107),(21,106.2),(31,106.2),(31,172),(21.05,172),(21.05,120),(14.8,120)],64); s=diff(s,cyl(29,20,104)); s=union(s,(tube(29.4,22,12.8,107.2)-ext(spline2((28.2,1.5)),20,105)))
    g=[tube(70,56,7,LV[k][1]-3.5) for k in'apb']; sl=[tube(70,57.5,2.4,z) for z in(112.2,129.8,147.8,165.6)]; w=[tf(cyl(6,16,20),frame((0,0,LV[k][1]),(math.cos(q),math.sin(q),0))) for i,k in enumerate('apb') for q in np.radians(np.arange(3)*120+40*i)]; ch=[box(5,3.2,34,(21.6,0,126),a='ccl').rotate((0,0,60*i)) for i in range(6)]
    return diff(s,g,sl,w,ch),union([tube(62.05,57.6,2.3,z) for z in(112.25,129.85,147.85,165.65)])
sv,svr=sleeve()
def spool():
    """входной вал-золотник: полость под торсион, шесть продольных канавок, шейка подшипника, шлицы под вилку кардана"""
    s=rev([(0,120.4),(20.9,120.4),(20.9,172),(16,173.5),(15,174.5),(15,206),(14,207),(14,262.5),(0,262.5)],48); s=(s-cyl(30,60,208))+(ext(spline2((28,1.5)),47,208)^rev([(0,208),(14.2,208),(14.2,253.5),(12.6,255),(0,255)]))+rev([(0,207.9),(12.2,207.9),(12.2,215),(0,215)])
    ch=[box(5,3.2,34,(20.6,0,126),a='ccl').rotate((0,0,60*i+30)) for i in range(6)]; return diff(s,cyl(31,11,120),cyl(17,ZT+30.1-120,120),cyl(12.02,ZT+39.6-120,120),ch,yc(6.02,-20,20,0,ZT+10),tf(torus(29.6,7,0),Tr(0,0,236)))
def dcover():
    o=outline(50,13,56,A45,14); s=union(ext(o,Z2-Z1,Z1),cyl(66,8,Z2,c2=2),cyl(75.9,6,Z1-6)); s=diff(s,tube(80,74,2.6,Z1-4.7),cyl(55.02,20,Z1-7),cyl(47.02,30,Z1+8),cyl(33,60,Z1-20)); return drill(s,[(56*math.cos(rad(q)),56*math.sin(rad(q)),Z2) for q in A45],10.6)
bz=Z1-5.4; b6=ball_bearing(30,55,13); s2=oil_seal(30,47,8); bl=Part(union(hexp(17,7),cyl(9.9,Z2+2.6-ZD+13,-(Z2+2.6-ZD+13),c=1)),'zinc'); w10=fast.spring_washer(10); BT=[Tr(56*math.cos(rad(q)),56*math.sin(rad(q)),Z2) for q in A45]
db_,dc_=dbody(),dcover(); UPR=[bl.tf(T@Tr(0,0,w10.info['h'])) for T in BT]
F.add(1,asm(('Корпус распределителя',db_,'cast_iron'),('Гильза',sv,'steel',(0,0,-120)),('Кольцо гильзы фторопластовое',split(svr),'nylon',lambda c:(0,0,-230+1.2*(c[2]-139))),('Входной вал с золотником',spool(),'steel_bright',(0,0,120)),
    ('Штифт торсиона',yc(5.98,-14.8,14.8,0,ZT+10),'steel',(0,-60,120)),('Подшипник входного вала',b6.tf(Tr(0,0,bz)),None,(0,0,222)),('Кольцо крышки',oseal(37.02,37.96,2.4).tf(Tr(0,0,Z1-4.6)),'rubber',(0,0,245)),('Крышка распределителя',dc_,'cast_iron',(0,0,262)),
    ('Манжета входного вала',s2.tf(Tr(0,0,Z2)),None,(0,0,300)),('Шайба пружинная',w10,None,(0,0,290),BT),('Болт М10',UPR,None,(0,0,345)),
    low=far(db_,'cast_iron')+far(dc_,'cast_iron')+[(cyl(28,60,Z2,n=16),'steel_bright')]+[(cyl(17,9,n=6).transform(T[:3,:4]),'zinc') for T in BT]),ex=(0,0,175))
# ════════ порты ════════
F.port('вал сошки',SH@Tr(0,0,SPL[0]),'конические шлицы под сошку: начало рамки — у буртика вала (внутренний торец ступицы сошки), +Z наружу машины; дальний торец ступицы — на z=44,1 (на него садится гайка М33×1,5, она уже стоит)',D=44.0,D2=40.0,L=43.0,m=1.5,z=28,M=33,P=1.5,hub=44.1)
F.port('вал входной',Tr(0,0,255)@I(),'торец входного вала распределителя, +Z к колонке; шлицы Ø28 m1,5 длиной 46 ниже торца, проточка Ø24 под стяжной болт вилки на z=−19; ось винта пересекает ось колонки в точке порта «шарнир колонки»',D=28,m=1.5,L=46,bolt=-19)
F.port('шарнир колонки',Tr(0,0,ZC),'центр карданного шарнира: пересечение осей винта и рулевой колонки')
nt='торец бобышки распределителя под поворотный штуцер, +Z наружу; резьба М18×1,5 глубиной 17; пакет: кольцо 2, ушко 24, кольцо 2, головка болта'
for nm,k in(('нагнетание','p'),('цилиндр a','a'),('цилиндр b','b')): F.port(nm,BP[k],nt,d=18,P=1.5,h=17,eye=24,ring=2)
F.port('слив',BP['t'],'торец бобышки под сливной штуцер, резьба М22×1,5 глубиной 17',d=22,P=1.5,h=17)
F.port('кожух колонки',Tr(0,0,Z2+8),'верхний торец крышки распределителя, +Z к колонке',D=66)
F.view=dict(dir='135,30',ex=1.0,local=True)
F.notes+=['Рис. 36: корпус распределителя, гильза, золотник с входным валом, крышка и четыре болта в таблице отдельных строк не имеют — построены внутри строки 1 (механизм с распределителем в сборе) отдельными частями',
 'Рис. 36: картер стоит на плите кронштейна рамы; ось винта наклонена на ≈10° (≈8° по руководству) — так она пересекает ось рулевой колонки в карданном шарнире',
 'Рис. 36: «Вал рулевого механизма» (поз. 36) на чертеже — шариковая гайка-рейка, «Винт» 5336-3401038 (без позиции) — винт; размеры по кольцам 082-090, 098-102, подшипнику 45×55×16, шарику 7,938 и пропорциям чертежа: 2 потока по 51 шарику, шаг 13, рейка и сектор m=5,5',
 'Рис. 36: подшипник 263706Е принят 30×72×20,75 (по пропорции с крышкой Ø90 на чертеже); кольцо поз. 19 по количеству каталога одно — со стороны сошки']
F.notes+=['Рис. 36: ушки крышки поз. 4 довёрнуты на 11,5° от чертежа и окно под неё в привалочной плите открыто назад — иначе не проходят рычаг педали тормоза (рис. 42) и кронштейн рессоры']
F.save()
