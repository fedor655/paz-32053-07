"""Рис. 19 — вентилятор с приводом, СПРАВА от двигателя (вид спереди — data/ref/paz/cooling_front.jpg): спереди назад — опора со шкивом на правом лонжероне, шкив и «паук» 38 с валом, кожух 34 с вентилятором внутри, за ним охладитель наддува и радиатор. Всё перпендикулярно оси двигателя.
Местные оси вентилятора (рамка FF): X — вправо по машине (−y двигателя), Y — вверх, Z — НАЗАД (число = 996 − x двигателя, плоскость ремня 498); начало — ось вентилятора. RF — то же на оси ролика; MF — на оси промежуточного шкива (число = 980 − x: ручьи 482 и 498 меняются местами)."""
import sys,os; sys.path.insert(0,os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from registry import *; from rot import *; from sdf import *; from layout import *; import core
F=Fig(19); F.base=ENGINE; F.dups(); PULLEY=dict(PULLEY)
def put(row,p,at=I(),ex=(0,0,0)):                # выносы записаны в осях, повёрнутых к машине на 180° (вправо и назад — плюс)
    fl=lambda e: (-e[0],-e[1],e[2]); F.add(row,p,at=at,ex=[fl(e) for e in ex] if isinstance(ex,list) else fl(ex))
_P=belt_fit([(*PULLEY[k][0],PULLEY[k][1]) for k in('pump','mid')],BELT['mid'][0],1,(PULLEY['mid'][0][0]-PULLEY['pump'][0][0],PULLEY['mid'][0][1]-PULLEY['pump'][0][1]),span=20); PULLEY['mid']=(tuple(_P[1][:2]),*PULLEY['mid'][1:])      # ремень 1400 насос—шкив натянут
C_=lambda k: PULLEY[k][0]; XF=lambda k,x0=996.: frame((x0,*C_(k)),(-1,0,0),(0,-1,0)); FF,MF,RF=XF('fan'),XF('mid',980.),XF('roller'); G1,G2=GROOVE[2],GROOVE[3]
up=lambda x,y,z: Tr(x,y,z); dn=lambda x,y,z: Tr(x,y,z)@Rx(180); pol=lambda r,a: (r*math.cos(math.radians(a)),r*math.sin(math.radians(a))); rz=lambda s,a: tf(s,Rz(a)); aset=lambda a0,n: [a0+360*i/n for i in range(n)]
def gro(ro,zs,tp=6.6,bt=2.7,dep=12.3): return [p for z in zs for p in((ro,z-tp),(ro-dep,z-bt),(ro-dep,z+bt),(ro,z+tp))]
fcut=lambda s,L: diff(s,[tf(cyl(6.65,h,0),T) for T,h in L])
# ═════ планка 1: контур снят с чертежа (вид сзади: u — вправо, v — вверх от левого отверстия), два отверстия — на двух болтах кольца корпуса через 60° ═════
RB,XP,TP1=290.,513.,3.0; HA=247.; Sx=RB/math.hypot(240,51); A0=np.array(pol(RB,HA)); B0=np.array(pol(RB,HA-60)); q0=np.array([-240.,-51.]); ang=math.degrees(math.atan2(*(B0-A0)[::-1])-math.atan2(q0[1],q0[0]))
def uv(u,v): c,s=math.cos(math.radians(ang)),math.sin(math.radians(ang)); x,y=-u*Sx,v*Sx; return (A0[0]+c*x-s*y,A0[1]+s*x+c*y)
def vu(p): c,s=math.cos(math.radians(ang)),math.sin(math.radians(ang)); d=np.array(p)-A0; return (-(c*d[0]+s*d[1])/Sx,(-s*d[0]+c*d[1])/Sx)
_p=[np.array(uv(u,np.interp(u,(63,118,177),(-7,-33,-46))))*(-1,1)+np.array(C_('fan')) for u in(100.,130.)]; _P=belt_fit([(*PULLEY['fan'][0],PULLEY['fan'][1]),(*_p[0],PULLEY['roller'][1]),(*PULLEY['mid'][0],PULLEY['mid'][1])],BELT['fan'][0],1,tuple(_p[1]-_p[0]),span=60); PULLEY['roller']=(tuple(_P[1][:2]),*PULLEY['roller'][1:]); RF=XF('roller')      # ролик на оси паза, ремень 1400 натянут
RL=(np.array(C_('roller'))-np.array(C_('fan')))*(-1,1); ur,vr=vu(RL); SL=np.array([(63.,-7.),(118.,-33.),(177.,-46.)]); SL[:,1]+=vr-np.interp(ur,SL[:,0],SL[:,1])
arc=[(218+38*math.cos(math.radians(a)),38+38*math.sin(math.radians(a))) for a in range(60,201,10)]; BO=uv(*arc[7]); AB,RBO=math.degrees(math.atan2(BO[1],BO[0])),math.hypot(*BO)      # дуговой паз; место болта 28

def plate1():
    out=[(0,15.5),(18,17),(50,25),(82,20),(112,9),(140,2),(168,4),(168,35),(215,35),(257,35),(257,-77),(216,-80),(180,-67),(150,-54),(104,-47),(60,-36),(22,-17),(0,-15.5)]
    P=[uv(*p) for p in out]; o=CrossSection([P]); o=o if o.area()>0 else CrossSection([P[::-1]]); o=o+circ2(31*Sx,uv(0,0))+circ2(94*Sx,uv(215,35)); o=o.offset(12,JoinType.Round,2,64).offset(-26,JoinType.Round,2,64).offset(14,JoinType.Round,2,64)
    s2=strip2([uv(*p) for p in fine(SL)],12.6)+circ2(12.6,uv(*SL[0]))+circ2(12.6,uv(*SL[-1])); a2=strip2([uv(*p) for p in arc],10.8)+circ2(10.8,uv(*arc[0]))+circ2(10.8,uv(*arc[-1]))
    return Part(ext(o-s2-a2-circ2(8.6,tuple(A0))-circ2(8.6,tuple(B0)),TP1,XP),'zinc')
def fine(P): return [tuple(p) for p in round_path([(a,b,0) for a,b in P],[0,60,0])[:,:2]]
# ═════ корпус привода 38: ступица, шесть тавровых спиц, кольцо с 12 отверстиями ═════
XR=XP+TP1; TR=3.0; SA=aset(AB,6); HB=aset(HA,12); GA=AB+150-0.
TGN=frame((*pol(27.,GA),508.4),(*pol(math.cos(math.radians(33)),GA),math.sin(math.radians(33))),(0,0,1))      # маслёнка: наклонный канал в полость между подшипниками, головка — в окне позади шкива
def spider38():
    rim=rev([(273,XR),(304,XR),(304.5,XR+.5),(304.5,XR+TR-.5),(304,XR+TR),(277.6,XR+TR),(277.4,XR+27),(273.6,XR+27),(273,XR+26.4)],180)
    hub=rev([(26,487.5),(37.5,487.5),(39,489),(39.6,512),(39.5,533),(37.5,535),(26,535)],64); sp=[]
    for a in SA:
        f=ext(poly2([(30,-19),(60,-14.5),(262,-11),(275,-18),(275,18),(262,11),(60,14.5),(30,19)],3),5,XR+1); w=ext(poly2([(30,XR+1),(275,XR+1),(275,XR+24),(240,XR+13),(110,XR+15),(60,XR+18),(30,XR+18)]),6,-3); w=tf(w,frame((0,0,0),(0,-1,0),(1,0,0)))
        sp+=[rz(f,a),rz(w,a)]
    s=union(rim,sp,hub,cyl(36,24,XR).translate((*BO,0)),tf(cyl(14,19.5,2,c=1),TGN))
    s=diff(s,cyl(62.02,18.6,487.4),cyl(54,100,470),cyl(62.02,30,511),cyl(65.4,2.3,510.85),cyl(65.4,2.3,529.05),[cyl(8.6,20,XR-2).translate((*pol(RB,a),0)) for a in HB],tf(cyl(5,40,-4),TGN),tf(cyl(9.1,10,12.5),TGN))
    return Part(fast.tapped(s,[dn(*BO,XR)],10,1.5,24),'alu_cast',proxy=diff(s,cyl(10,26,XR-1).translate((*BO,0))))
sp38=spider38(); put(43,sp38,FF,ex=(-240,0,0))
put(3,plate1(),FF,ex=(-60,-420,-430))
put(47,fast.grease(10,1.0,45),FF@TGN@Tr(0,0,21.55)@Rz(90),ex=(-240,0,60))
# ═════ вал 37, подшипники, кольца, втулка, шкив 40 ═════
b62=brg('60206'); SPL=(20,1.0)
def shaft37():
    s=union(spline_rod(SPL,11.5).translate((0,0,478.5)),cyl(17.4,14,476.2,c=1),cyl(29.98,16.2,489.9,c=.6),cyl(38,7,506,c=.6),cyl(29.98,16.3,512.9,c=.6),cyl(22,10.8,529,c=.5),spline_rod(SPL,23.4).translate((0,0,539.6)),cyl(17.4,26,539))
    s=union(diff(s,torus(20.5,2,489.2)))^cyl(80,84.5,478.5)
    return Part(fast.tapped(s,[dn(0,0,478.5),up(0,0,563)],8,1.25,20),'steel',proxy=diff(union(cyl(18.5,84.4,478.55),cyl(29.96,16,490),cyl(38,7,506),cyl(29.96,16,513),cyl(22,10,529)),cyl(8.2,21.5,476),cyl(8.2,24,542)))
put(42,shaft37(),FF,ex=(-125,0,0)); put(7,b62,[FF@dn(0,0,505.95),FF@up(0,0,513.1)],ex=[(-185,0,0),(-45,0,0)])
ci=fast.circlip_int(62,2.0); put(41,ci,[FF@up(0,0,511),FF@up(0,0,529.2)],ex=[(-85,0,0),(-12,0,0)])
put(40,Part(tube(32,22.1,10,529.15,c=.8,ci=.6),'steel'),FF,ex=(20,0,0))
def pulley40():
    """глубокий шкив-«шляпа»: диск впереди, обод с ручьём надвинут на ступицу корпуса 38"""
    ro=PULLEY['fan'][1]/2; rg=ro-12.3; s=rev([(8,478),(30,478),(31,479.2),(41,479.2),(49.4,481),(50.6,483),(50.6,489.6),(52,490.4),(ro-.6,490.4),(ro,491)]+gro(ro,[G2])+[(ro,506.2),(ro-.6,506.8),(45.7,506.8),(45.7,487),(43.5,485),(20.6,484.6),(20,485.2),(20,489.2),(19.5,489.8),(8,489.8)],72); hh=[cyl(13,30,470).translate((*pol(33,a),0)) for a in aset(0,4)]
    return Part(diff(s,hh,spline_cut(SPL,20,473),cyl(32,5.4,472.6)),'cast_iron',proxy=diff(s,hh,cyl(20.4,30,466),cyl(32,5.4,472.6)))
put(45,pulley40(),FF,ex=(-400,0,0)); w31=Part(tube(28,8.6,3,c=.6),'zinc',h=3.0); w8=F.P(35)
put(36,w31,FF@dn(0,0,478),ex=(-660,0,0)); put(35,w8,FF@dn(0,0,475),ex=(-690,0,0)); put(46,F.P(46),FF@dn(0,0,475-w8.info['h']),ex=(-725,0,0))
# ═════ ступица 33 и вентилятор 32 ═════
XV,BET=562.0,30.
def hub33():
    s=rev([(8,539.2),(41,539.2),(42,540.2),(42,546.2),(41,547.2),(27,547.2),(22,549.5),(20,555.5),(24,558.5),(24,560),(8,560)],56); s=union(s,ext(rect2(26,26,2),3.6,560),[rz(box(22,5,16,at=(28,0,543),a='ccl'),a)^rev([(0,541),(42,541),(42,548),(22,558),(0,558)],40) for a in aset(45,4)])
    s=diff(s,[ext(slot2(16,9),20,535).translate((32,0,0)).rotate((0,0,a)) for a in aset(0,4)]); q=diff(s,cyl(20.4,60,530)); return Part(diff(s,spline_cut(SPL,50,530)),'cast_iron',proxy=q)
put(38,hub33(),FF,ex=(640,0,60))
def rs(w,t,a,n=6): c,s=math.cos(math.radians(a)),math.sin(math.radians(a)); q=np.linspace(-w/2,w/2,n+1); return [(c*x-s*y,s*x+c*y) for x,y in [(x,-t/2) for x in q]+[(x,t/2) for x in q[::-1]]]
def fan32():
    """вентилятор разбирается полностью: крестовина (диск с шестью лучами), 6 лопастей, 6 усилителей, 36 заклёпок. Лопасть лежит на луче сзади, вогнутостью назад (гонит воздух на радиатор при вращении двигателя), усилитель — поверх неё"""
    R1=258.; T0=lambda a: frame((0,0,XV),(*pol(1,a),0),(*pol(1,a+90),0)); cb,sb=math.cos(math.radians(BET)),math.sin(math.radians(BET)); W=72.; CM=5.5; u=np.linspace(-1,1,9); TB=Rz(-BET)
    prof=lambda y0,w,t: strip2([(w/2*k,y0+CM*(w/W*k)**2) for k in u],t); hole=lambda w,d: tf(cyl(d,30,-15),TB@frame((w[0],0,w[1]),(0,1,0),(1,0,0)))
    pl=[(7*k,r) for r in(100,124,148) for k in(-1,1)]; HO=[hole(w,5.1) for w in pl]
    form=CrossSection.batch_hull([rect2(46,2,0,(0,84)),rect2(W,2,0,(0,128))])+rect2(W,R1-127-24,0,(0,(127+R1-24)/2))+CrossSection.batch_hull([circ2(48,(k*(W/2-24),R1-24.8)) for k in(1,-1)])        # к корню лопасть сужена, конец закруглён
    blade=ext(prof(2.45,W,1.8),R1-80,80)^tf(ext(form,60,-30),frame((0,0,0),(0,-1,0),(1,0,0)))
    st=ext(prof(4.4,24,2.),66,91)^tf(ext(rect2(24,66,5,(0,124)),60,-30),frame((0,0,0),(0,-1,0),(1,0,0)))
    tw=lambda k: -BET*k*k*(3-2*k); P=[(42,0,42),(46,0,40)]+[(46+36*k,tw(k),40-4*k) for k in np.linspace(.1,1,10)]+[(152,-BET,36),(160,-BET,24)]; arm=loft([np.array([(x,y,r) for x,y in rs(w,3.0,a)]) for r,a,w in P])
    blade,st,arm=[diff(tf(b,TB) if i<2 else b,HO) for i,b in enumerate((blade,st,arm))]; A=[T0(a) for a in aset(90,6)]
    star=diff(union(ext(circ2(96),4,XV-2),[tf(arm,T) for T in A]),ext(rect2(26.1,26.1,2),20,XV-10))
    RV=[T@TB@frame((x,-1.5,r),(0,-1,0),(1,0,0)) for T in A for x,r in pl]; back=lambda c: (0,0,75.)
    return asm(('Крестовина',star,'steel_dark',(0,0,-60)),('Лопасть',blade,'steel_dark',lambda c: (c[0]*.45,c[1]*.45,0),A),('Усилитель лопасти',st,'zinc',lambda c: (c[0]*.45,c[1]*.45,60.),A),('Заклёпка',rvt,'zinc_white',lambda c: (c[0]*.45,c[1]*.45,-110.),RV))
rvt=union(cyl(9,2.4,0,n=12,c2=1.),cyl(5,7.3,-7.2,n=10),cyl(8.4,1.7,-8.95,n=12,c=.5)); fan=fan32(); put(37,fan,FF,ex=(790,0,60))
put(36,w31,FF@up(0,0,XV+2),ex=(930,0,60)); put(35,w8,FF@up(0,0,XV+5),ex=(960,0,60)); put(34,F.P(34),FF@up(0,0,XV+5+w8.info['h']),ex=(1000,0,60))
# ═════ кожух 34: обечайка с фланцем, короб к пакету радиатора, четыре пластины на боковины радиатора ═════
bi,bb=BOX['intercooler']; br_,rr=BOX['radiator']; EI=inv(ENGINE)
def exb(c,x): p=EI@np.array([*c,1.]); return p[0]+x             # x двигателя: середина ящика + смещение поперёк
ZR=996-(exb(bi,bb[0]/2)+1.5); ZRAD=996-exb(br_,0); DB=46.; BW,BH,YC=620.,588.,2.; ts=1.5; RD=Tr(0,YC,ZR); XS=rr[1]/2+1.6; SY=(190.,-190.)      # ZR — задний край короба перед охладителем; ZRAD — середина боковины радиатора; XS — внутренняя грань пластин
def shroud34():
    o=rect2(BW,BH,20); big=cyl(560,400,-DB-200,n=128).translate((0,-YC,0)); lay=[(-DB,10),(-DB+3,4.7),(-DB+10,0),(0,0)]
    sh=lambda d: [core.hull(ext(rect2(BW-2*d-2*a,BH-2*d-2*a,20-d),.01,z+(d if z<-DB+5 else 1)),ext(rect2(BW-2*d-2*b,BH-2*d-2*b,20-d),.01,w+(d if w<-DB+5 else 1)-.01)) for (z,a),(w,b) in zip(lay,lay[1:])]
    b=diff(union(sh(0)),union(sh(ts))); b=union(b^ext(rect2(900,900),DB,-DB),ext(o,ts,-ts)-ext(rect2(BW-32,BH-32,8),9,-5))
    b=diff(b,[ext(poly2([(-BW/2-5,y+15-YC),(-BW/2+22,y+11-YC),(-BW/2+22,y-11-YC),(-BW/2-5,y-15-YC)],5),16,-12) for y in(58,-41)],[cyl(9,40,-DB-10).translate((sx*260,y-YC,0)) for sx in(1,-1) for y in(155,-187)])      # два выреза левой стенки и 4 отверстия спереди — по чертежу и cooling_front.jpg
    b=tf(diff(b,big),RD); zf_=ZR-DB; c=union(tube(560,557,zf_+ts-(XR+TR),XR+TR,n=180),tube(608,557,ts,XR+TR,n=180)); c=diff(c,[cyl(8.6,9,XR+TR-2).translate((*pol(RB,a),0)) for a in HB]); b=diff(b,cyl(560.1,40,zf_-20,n=180))
    z0,z1=ZR-DB+12,ZRAD+14.; k=XS-BW/2-.1; pl=[]
    for sx in(1,-1):
        path=[(BW/2+1.6,z0),(BW/2+1.6,ZR+2),(XS+1.5,ZR+2+(XS-BW/2)*1.6),(XS+1.5,z1)]; q=ext(strip2([(sx*x,z) for x,z in path],3.),30,-15); q=tf(q,frame((0,0,0),(0,-1,0),(1,0,0)))
        for y in SY: pl.append(tf(diff(q,tf(cyl(9,60,-30),frame((sx*XS,0,ZRAD),(1,0,0)))),Tr(0,y+YC,0)))
    return asm(('Обечайка с фланцем',c,'paint_black',(0,0,-90)),('Короб',b,'paint_black'),('Пластина крепления к радиатору',pl,'zinc',lambda c: (math.copysign(70,c[0]),0,50)))
sh34=shroud34(); put(39,sh34,FF,ex=(150,0,0))
# ═════ болты кольца 12 компл. ═════
inP=lambda a: min(abs((a-HA+180)%360-180),abs((a-HA+60+180)%360-180))<1
zf=XR+TR+ts; hb=[pol(RB,a) for a in HB]; b41,n8=F.P(46),F.P(48); IR=int(np.argmin([np.hypot(*(np.array(p)+C_('fan')-C_('roller'))) for p in hb]))       # IR — болт под ободом шкива ролика: поставлен головкой назад, чтобы стержень не доставал до шкива
put(46,b41,[FF@up(*p,zf+w8.info['h']) if i!=IR else FF@dn(*p,XR-w8.info['h']) for i,p in enumerate(hb)],ex=[(95,0,0) if i!=IR else (-330,0,0) for i in range(12)])
put(35,w8,[FF@up(*p,zf) if i!=IR else FF@dn(*p,XR) for i,p in enumerate(hb)],ex=[(65,0,0) if i!=IR else (-300,0,0) for i in range(12)]); put(48,n8,[(FF@dn(*p,XP if inP(a) else XR) if i!=IR else FF@up(*p,zf)) for i,(p,a) in enumerate(zip(hb,HB))],ex=[(-300,0,0) if i!=IR else (75,0,0) for i in range(12)])
w10f=F.P(31); w10=F.P(32); zb=XP; TB=[FF@dn(*BO,zb)]; put(31,w10f,TB,ex=(-85,-420,-430)); put(32,w10,[TB[0]@Tr(0,0,w10f.info['h'])],ex=(-102,-420,-430)); put(33,F.P(33),[TB[0]@Tr(0,0,w10f.info['h']+w10.info['h'])],ex=(-130,-420,-430))
# ═════ натяжной ролик ═════
ER=np.array((-60.,-420.,-430.)); er=lambda d: tuple(ER+(d,0,0))
hub20=diff(rev([(15.6,468),(24,468),(24.9,469),(24.9,501.9),(36,501.9),(36.8,502.6),(36.8,505),(36,505.4),(27,505.4),(25,507),(25,510),(24,511),(15.6,511)],64),cyl(40.02,40.05,468),cyl(42.6,1.9,470.6),[cyl(5.2,20,495).translate((*pol(30.8,a),0)) for a in aset(90,3)])
put(25,Part(hub20,'steel'),RF,ex=er(-90))
def pulley19():
    ro=PULLEY['roller'][1]/2; rg=ro-12.3; s=rev([(24.95,496.9),(rg-9,496.9),(rg-5,493),(rg-4.3,489.6),(ro-.6,489.6),(ro,490.2)]+gro(ro,[G2])+[(ro,505.8),(ro-.6,506.4),(rg-4.3,506.4),(rg-4.6,502.6),(rg-5.2,501.9),(24.95,501.9)],72); return Part(diff(s,[cyl(5.2,20,490).translate((*pol(30.8,a),0)) for a in aset(90,3)]),'cast_iron')
put(24,pulley19(),RF,ex=er(-150))
ra=aset(90,3); F.per([26,27],3,'в строках указана одна заклёпка с шайбой, а фланец ступицы и шкив на чертеже имеют три отверстия'); w5=F.P(26); put(26,w5,[RF@up(*pol(30.8,a),505.45) for a in ra],ex=er(-55)); rv5=fast.rivet(5,14,grip=505.45+w5.info['h']-496.9); put(27,rv5,[RF@up(*pol(30.8,a),505.45+w5.info['h']) for a in ra],ex=er(-30))
put(23,brg('20703А1'),RF@up(0,0,494),ex=er(-210)); put(22,Part(tube(25.5,17.1,2.9,491.05,c=.5),'steel'),RF,ex=er(-240)); put(21,brg('280203А'),RF@up(0,0,479),ex=er(-280))
ax=diff(union(cyl(16.98,509.9-476,476,c=.8),cyl(12,6.2,509.5),tf(fast.rod(10,1.5,16.4,c1=1),Tr(0,0,512.9))),tube(30,16.2,1.25,477.75),box(30,2.4,4,at=(0,0,476),a='ccc'))
put(20,Part(ax,'steel_bright',proxy=diff(union(cyl(16.96,33.9,476),cyl(12,6.2,509.5),cyl(9,16.4,512.9)),tube(30,16.2,1.25,477.75))),RF,ex=er(-340))
put(19,fast.circlip_ext(17,1.15),RF@up(0,0,477.8),ex=er(-385)); put(18,fast.circlip_int(40,1.7),RF@up(0,0,470.7),ex=er(-415))
put(17,Part(rev([(0,474.2),(9,474.2),(10,473.4),(13.2,472.6),(17.6,472.6),(18.2,474.2),(19.9,474.2),(19.9,475.4),(17,475.4),(16.8,473.8),(13.6,473.8),(10.6,474.6),(9.6,475.4),(0,475.4)],48),'zinc'),RF,ex=er(-450))
put(28,Part(tube(28,12.5,2.9,510.05,c=.6),'zinc'),RF,ex=er(-25)); w10s=fast.spring_washer(10,'L'); put(29,w10s,RF@up(0,0,XR),ex=er(45)); put(30,F.P(30),RF@up(0,0,XR+w10s.info['h']),ex=er(75))
# ═════ промежуточная опора: рычаг-ось 7, шкив 6 с длинной ступицей, кронштейн 8 ═════
EM=np.array((260.,-1050.,-620.)); em=lambda d: tuple(EM+(d,0,0)); LA=-50.; PIN=pol(60.,LA)
XH0,XB0=452.,456.                      # задний торец ступицы шкива; задний торец заднего подшипника
def pulley6():
    ro=PULLEY['mid'][1]/2; rg=ro-12.3; ri=rg-5
    s=rev([(31,XH0),(37,XH0),(38,XH0+1),(39.5,481),(43,485.5),(ri-4,486.5),(ri,482),(ri+.6,473.6),(ro-.6,473.6),(ro,474.2)]+gro(ro,[G1,G2])+[(ro,506),(ro-.6,506.6),(ri+.6,506.6),(ri,498),(ri-4,493.5),(42,493.5),(39,496),(39,509.5),(38,510.5),(31,510.5)],96)
    ribs=[]
    for a in aset(0,6): ribs+=[rz(union(box(56,4,14,at=(60,d,493),a='ccl'),ext(poly2([(32,486.5),(88,486.5),(88,476),(62,474),(36,462),(32,462)]),4,-2).transform(np.array([[1,0,0,0],[0,0,1.,d],[0,1,0,0]]))),a) for d in(-9,0,9)]
    s=union(s,[r-cyl(75,60,455) for r in ribs]); win=[rz(ext(sector2(2*(ri-9),12.,48.)-circ2(98),30,480),a) for a in aset(0,6)]
    return Part(diff(s,cyl(62.02,70,450),cyl(65.4,2.3,XB0-2.25),cyl(65.4,2.3,506.05),win,[cyl(4,8,472).translate((*pol(ri+3.4,a),0)) for a in(262,268)]),'cast_iron')
put(9,pulley6(),MF,ex=em(-190)); put(7,b62,[MF@dn(0,0,XB0+16),MF@up(0,0,490)],ex=[em(-10),em(75)])
put(8,Part(diff(union(cyl(61.6,17.94,XB0+16.03),cyl(61.9,2,XB0+24)),cyl(54,40,460),[rz(box(6,2.4,40,at=(26,0,460),a='ccl'),a) for a in aset(0,16)]),'steel'),MF,ex=em(32)); put(5,ci,[MF@up(0,0,XB0-2.05),MF@up(0,0,506.1)],ex=[em(-255),em(150)]); put(6,fast.circlip_ext(30,1.5),[MF@up(0,0,506.12),MF@up(0,0,XB0-1.58)],ex=[em(115),em(-290)])
def lever7():
    """«ось в сборе»: щека, запрессованная в неё ось подшипников и палец с резьбой"""
    pl=diff(bevel(CrossSection.batch_hull([circ2(52),circ2(46,PIN)]),12,c=1).translate((0,0,432)),cyl(30.02,30,425),cyl(24.02,30,425).translate((*PIN,0)))
    ax=union(cyl(29.98,509.8-432,432,c=1.2),cyl(41,9.8,444.1,c=1.2)); ax=diff(ax,tube(60,28.6,1.6,506.1),tube(60,28.6,1.6,XB0-1.64),cyl(6,51,430),cyl(9.1,10,430.9),tf(cyl(4,40,0),frame((0,0,479),(0,1,0))))
    pn=union(cyl(23.98,443-392,392,c=1),tf(fast.rod(16,1.5,33.5,c0=1.2),Tr(0,0,358.8))); mv_=lambda b: tf(b,Tr(*PIN,0))
    return asm(('Щека',pl,'forged'),('Ось подшипников',Part(ax,'steel_bright'),None,(0,0,70)),('Палец с резьбой',Part(mv_(pn),'steel_bright',proxy=mv_(union(cyl(23.98,51,392),cyl(14.4,33.2,358.8)))),None,(0,0,-70)))
put(10,lever7(),MF,ex=em(-330)); put(14,fast.grease(10,1.0),MF@dn(0,0,430.95),ex=em(-400))
PX_,PZ_=-C_('mid')[0]+PIN[0],C_('mid')[1]+PIN[1]; TBR=frame((980.,0,0),(-1,0,0),(0,-1,0)); iB=inv(ENGINE@TBR)
HP=[inv(TBR)@t for t in port(59,'опора промежуточная вентилятора болты',F.base)]; YW=float(inv(TBR)@port(59,'опора промежуточная вентилятора',F.base)[0]@np.array([0,0,0,1.])@np.array([1.,0,0,0]))+.05
vm=lambda x,z: tuple(float(q) for q in (iB@np.array([x,-545.,z,1.]))[[2,1]])      # точка машины (X;Z) на стенке лонжерона → (z;y) местные
def bracket8():
    """бобышка пальца; широкая полоса обходит её сверху, спускается снаружи к правому лонжерону и переходит в плиту с тремя отверстиями; полосу подпирает косынка. Болты М10 — в гайки, приваренные за стенкой лонжерона"""
    c=(PX_,PZ_); t=6.; xm=YW+t/2; top=c[1]+27.5+t/2-.05; zt=vm(980,873)[1]; prof=strip2(round_path([(c[0]-6,top,0),(xm,top,0),(xm,-150,0)],[0,26,0])[:,:2],t)
    bs=diff(cyl(55,40,391,c=1.2),cyl(24.04,70,380)).translate((*c,0)); st=ext(prof,130,386)
    # вид на полосу сбоку (z;y): узкая у бобышки, ступенька, ниже — плита 925…1040 × 770…873 вдоль лонжерона
    F_=[vm(1040,873),vm(1040,790),vm(1018,770),vm(925,770),vm(925,860),vm(935,873)]; z1=F_[4][0]; lim=poly2([(391,200),(431,200),(431,c[1]+4),(441,c[1]-2),(446,zt+26),(z1-14,zt+2),F_[4],F_[3],F_[2],F_[1],F_[0],(391,zt+22)],3)
    st=st^tf(ext(lim.mirror((1,0)),900),frame((0,0,0),(1,0,0),(0,0,-1)))
    st=diff(st,cyl(55.1,60,380).translate((*c,0)),[tf(cyl(11,40,-20),T) for T in HP])
    g=poly2([(c[0]-25,c[1]-8),(c[0]-20,c[1]-30),(c[0]-4,c[1]-52),(YW-9,zt+9),(YW,zt+7),(YW,c[1]+8)],4); g=diff(ext(g,6,408),cyl(55.1,60,380).translate((*c,0)))
    b10=F.P(33); sw=fast.spring_washer(10); hp=[T@Tr(0,0,t+.05) for T in HP]
    return asm(('Бобышка',bs,'paint_frame',(0,0,-60)),('Полоса с плитой',st,'paint_frame'),('Косынка',g,'paint_frame',(-60,0,0)),('Шайба пружинная',sw,None,(45,0,0),hp),('Болт М10×20',b10,None,(75,0,0),[T@Tr(0,0,sw.info['h']) for T in hp]))
put(11,bracket8(),TBR,ex=em(-450)); PT=MF@Tr(*PIN,0)
wt=Part(rev([(8.6,.0),(23.5,0),(24,.5),(24,3.4),(23.5,4),(8.6,4)],40),'spring'); put(13,wt,PT@dn(0,0,391),ex=em(-540)); n16=F.P(12); put(12,n16,[PT@dn(0,0,387),PT@dn(0,0,374)],ex=[em(-580),em(-625)])
# ═════ ремни 39 ═════
pl_=lambda k: [(PULLEY[i][0][0],PULLEY[i][0][1],PULLEY[i][1]) for i in BELT[k][2]]
bf=vbelt(pl_('fan'),BELT['fan'][0]); bm=vbelt(pl_('mid'),BELT['mid'][0]); put(44,bf,frame((G2,0,0),(1,0,0),(0,1,0)),ex=(-520,0,0)); put(44,bm,frame((G1,0,0),(1,0,0),(0,1,0)),ex=(-620,0,0))
# ═════ сборочные строки, порты ═════
F.skip(1,'ASM',of=[34,37,38,39,43]); F.skip(2,'ASM',of=[7,40,41,42,43]); F.skip(4,'ASM',of=[5,6,7,8,9,10,11,12,13]); F.skip(15,'ASM',of=[3,20,21,22,23,24,25]); F.skip(16,'ASM',of=[20,21,22,23,24,25,26,27])
RM=FF@RD
F.port('кожух',RM,'задний край короба кожуха перед охладителем наддува, +Z назад, к пакету радиатора; наружный размер L×H',L=BW,H=BH)
F.port('кожух болты',[FF@frame((sx*(XS+3),y+YC,ZRAD),(sx,0,0),(0,0,1)) for y in SY for sx in(-1,1)],'4 отверстия Ø9 в пластинах кожуха на боковинах радиатора (плоскость поперёк радиатора — его середина): нужны М8 в боковинах; +Z наружу (в рис. 19 крепежа нет)',d=9.0)
F.port('кожух отверстия спереди',[RM@frame((sx*260,y-YC,-DB),(0,0,-1),(1,0,0)) for y in(155,-187) for sx in(-1,1)],'4 отверстия Ø9 в передней стенке короба, +Z вперёд',d=9.0)
F.port('ось вентилятора',FF@up(0,0,XV),'центр вентилятора Ø516, +Z назад; лопасти занимают x двигателя 408…446',D=516.0)
F.port('кронштейн промежуточного вала болты',[TBR@T@Tr(0,0,6.05) for T in HP],'3 отверстия Ø11 в плите кронштейна 8 на наружной стенке правого лонжерона; болты М10×20 входят в строку 11',d=11.0)
F.port('шкив промежуточный',[frame((x,*C_('mid')),(1,0,0),(0,1,0)) for x in(G1,G2)],'середины ручьёв промежуточного шкива Ø210',D=PULLEY['mid'][1])
RG=lambda *a: ','.join(map(str,a)); V_='55,22'
F.view=[dict(dir=V_,ex=1.0),dict(dir=V_,ex=1.0,only=RG(34,35,36,37,38,39,40,41,42,43,44,45,46,47,48),crop=(0,0,.6,.5)),dict(dir=V_,ex=1.0,only=RG(3,*range(17,34)),crop=(.24,.18,.8,.75)),dict(dir=V_,ex=1.0,only=RG(5,6,8,9,10,11,12,13,14),crop=(.46,.48,1,1))]
F.notes+=['Рис. 19: источники расходятся в том, откуда берёт вращение промежуточный шкив. На схеме руководства (вид спереди) ремень идёт от шкива коленвала; в каталоге же у шкива коленвала 04.023 два ручья, оба заняты двумя ремнями 1250 рис. 18, а у шкива насоса 18.032 три — третий ручей свободен. Построено по каталогу: ремень 1400 идёт от третьего ручья насоса',
 'Рис. 19: привод вентилятора стоит справа от двигателя, перпендикулярно его оси: опора со шкивом — на наружной стенке правого лонжерона, вентилятор — перед охладителем наддува и радиатором; место и вид спереди — по схеме системы охлаждения из руководства',
 'Рис. 19: размеры кожуха, корпуса-«паука», планки и лопастей приняты по пропорциям чертежа; кожух по глубине (82 мм) и расстояние между подшипниками вала меньше, чем на чертеже, — столько места между плоскостью ремня и охладителем',
 'Рис. 19: плита кронштейна 8 стоит снаружи лонжерона, полоса идёт от бобышки вправо (на чертеже — влево); три болта М10×20 с шайбами, которыми он прикручен к раме, в каталоге не названы и включены в строку кронштейна',
 'Рис. 19: четыре пластины, которыми кожух держится за боковины радиатора, в каталоге не названы и включены в строку кожуха',
 'Рис. 19: один болт кольца (против шкива натяжного ролика) поставлен головкой вперёд — иначе стержень почти касается обода','Рис. 19: заклёпок шкива натяжного ролика поставлено 3 (в строке каталога 1) — по числу отверстий фланца на чертеже']
F.save()
