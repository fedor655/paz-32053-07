"""Рис. 40 — насос и бачок гидроусилителя. Насос справа за щитом распределения, привод z=18 — от шестерни распредвала. Оси рисунка параллельны осям двигателя, начало — на оси привода у задней стороны щита распределения: +X вперёд, +Y влево, +Z вверх."""
import sys,os; sys.path.insert(0,os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from registry import *; from rot import *; import sdf,hyd; from sdf import *; from layout import *
F=Fig(40); PF=port(2,'насос гур',ENGINE)[0]; O=PF[:3,3]; F.base=ENGINE@Tr(*O); HB=[T[:3,3] for T in port(2,'насос гур болты',F.base)]      # отверстия щита (x=0)
Xf=lambda x,y=0.,z=0.: frame((x,y,z),(1,0,0),(0,1,0)); Xb=lambda x,y=0.,z=0.: frame((x,y,z),(-1,0,0),(0,1,0)); Zu=lambda x,y,z: Tr(x,y,z); Zd=lambda x,y,z: Tr(x,y,z)@Rx(180)
def px(cs,x0,x1): return tf(ext(cs,abs(x1-x0)),Xf(min(x0,x1)))            # призма по контуру (y,z) от x0 до x1
def cx(d,x0,x1,y=0.,z=0.,**k): return tf(cyl(d,abs(x1-x0),**k),Xf(min(x0,x1),y,z))
def spx(cs,x0,x1,r=2): return sdf.sprism(cs,abs(x1-x0),0,r).tf(Xf(min(x0,x1)))
def scx(d,x0,x1,y=0.,z=0.,r=2): return sdf.scyl(d,abs(x1-x0),0,r).tf(Xf(min(x0,x1),y,z))
def pick(f): return min(HB,key=f)[1:]
B_=pick(lambda p:p[1]-p[2]); D_=pick(lambda p:p[2]); A_=pick(lambda p:-p[2] if p[1]>-20 else 0)
# три уха корпуса: верхнее (длинный болт, общий с насосом), левое, нижнее
SY,SZ=90.0,76.0; H4=[(B_[0]+a*SY,B_[1]-b*SZ) for a,b in((0,0),(1,0),(1,1),(0,1))]; FC=(B_[0]+SY/2,B_[1]-SZ/2)        # отверстия фланца насоса; дальнее верхнее — общее с длинным болтом
XH0,XH1=-1.0,-53.0; XP=-54.0; TF=14.0; XE=-20.0                            # корпус привода; передняя плоскость насоса; толщина фланца; плоскость под болты ушей
c3=[tuple(B_),tuple(A_),tuple(D_)]
# ═════════ прокладки ═════════
RJ=__import__('manifold3d').JoinType.Round
def web(pts,D,base,r=16):
    """контур с ушами: каждое ухо Ø D касательными сходится к кругу base, вогнутые переходы радиусом r"""
    c=base
    for q in pts: c=c+CrossSection.batch_hull([circ2(D,tuple(q)),base^circ2(64,tuple(np.asarray(q)*.18))])
    return c.offset(r,RJ,2,64).offset(-r,RJ,2,64)
W2=lambda o=0:web(c3,23-2*o,circ2(85-2*o)); W7=lambda o=0:web([H4[0],H4[3]],23-2*o,CrossSection.batch_hull([circ2(23-2*o,H4[1]),circ2(23-2*o,H4[2]),circ2(78-2*o)]))
g2=Part(diff(ext(W2(.5)-circ2(72.6),.95),*[cyl(8.8,3,-1).translate((y,z,0)) for y,z in c3]),'paronite',h=1.0)
g7=Part(diff(ext(W7(.5)-circ2(60),.95),*[cyl(8.8,3,-1).translate((y,z,0)) for y,z in H4]),'paronite',h=1.0)
F.add(6,g2,Xf(-.98),ex=(265,0,0)); F.add(11,g7,Xf(-53.98),ex=(-18,0,0))
# ═════════ корпус привода ═════════
def housing6():
    """отливка: передний фланец с тремя ушами, стакан подшипников, рог под длинный болт, коробчатая задняя часть с фланцем под насос"""
    H1,H2=H4[1],H4[2]; hl=lambda *c:CrossSection.batch_hull([circ2(d,tuple(q)) for d,q in c])
    s=sunion(spx(W2(),XH0,XE,1.5),scx(80,XH0,-30),scx(68,XH0,XH1),spx(hl((24,B_),(50,(2,10))),XH0,XH1),spx(W7(),-40,XH1,1.5),spx(hl((22,H1),(22,H2),(56,(4,4))),-31,XH1),spx(hl((21,H1),(30,(17,19))),XH0-10,XH1),spx(hl((21,H2),(32,(16,-8))),XH0-10,XH1),spx(hl((21,H4[3]),(44,(-6,-8))),XH0-20,XH1),k=4)
    pk=CrossSection.batch_hull([circ2(18,tuple(A_)),circ2(18,(A_[0]+30,A_[1]))]); s=sdiff(s,sdf.sprism(pk,80,0,0).tf(Xb(XE)),k=2)      # карман под болт левого уха: иначе его не вставить
    s=s.face(Xf(XH0)).face(Xb(XH1)).face(Xb(XE,*A_),D=18).face(Xb(XE,*D_),D=22); m=s.cast(res=1.7)+cx(71.7,-3,8.6,c2=1)
    m=diff(m,cx(52,-24.1,20),cx(43,-80,20),cx(55.4,-8.95-.05,-7.0),cx(60,XH1-1,XH1+3)-cx(44,XH1-1,XH1+3),cx(8.8,-80,5,*B_),*[cx(8.8,-30,5,*q) for q in(A_,D_)],*[tf(fast.tap(8,1.25,22),Xf(XH1-.5,*q)) for q in H4[1:3]],tf(fast.tap(8,1.25,40),Xf(XH1-1,*H4[3])))
    clr=[tf(box(a,b,c,at=q,a='lll'),inv(F.base)) for a,b,c,q in((40,8,24,(698,-192.9,940)),(26,34,12,(698,-320,998.9)))]      # подрезка литья у прилива блока и у задней крышки генератора: зазор 1,5 мм
    m=max(Manifold.decompose(diff(m,*clr)),key=lambda q:q.volume()); return Part(m,'cast_iron')
F.add(10,housing6(),ex=(60,0,0))
# ═════════ шестерня с хвостовиком, подшипники, кольца ═════════
SPL=(6,13,16,3.5); MC=port(5,'шестерня распредвала',F.base)[0]; GX=float(MC[0,3]); BG=24.0; BC_=ports(5)['шестерня распредвала']      # шестерня распредвала z=36, левый наклон; здесь — правый
gC=gear(3,BC_['z'],BG,bore=30,helix=BC_['helix']); g5=gear(3,18,BG,bore=13.2,helix=-BC_['helix'],bot=[(36,GX-8.1),(24.98,48.1)])
az=math.degrees(math.atan2(*(inv(MC)@np.array([GX,0,0,1.]))[[1,0]])); MG=MC@mate(gC,g5,a=az)
cv=union(cyl(21,13,BG-12.0,23),cyl(17,40,-14),spline_cut(SPL,33,-(GX-8.1)-48.1-.5),tube(30,23.8,1.35).translate((0,0,-(GX+25.3)-.02)))
g5=Part(diff(g5.bodies[0][0],cv),'steel',low=g5.low,proxy=(g5.proxy or g5.bodies[0][0])-cv,**{k:v for k,v in g5.info.items() if k not in('mat',)}); F.add(5,g5,MG,ex=(345,0,0))
b205=brg('205'); F.add(8,b205,[Xf(-7.0),Xf(-24.0)],ex=[(210,0,0),(125,0,0)]); F.add(7,fast.circlip_int(52,1.85),Xf(-8.93),ex=(168,0,0)); F.add(9,fast.circlip_ext(25,1.2),Xf(-25.27),ex=(95,0,0))
# ═════════ насос НШ-10: корпус ═════════
ZSU=-38.0                                                                # посадка всасывающего фланца — на низ корпуса
YC=-25.0; Ybc=YC/2; XB1=-150.0; XC1=-168.0; ZB0,ZB1=-38.0,40.0; ZT=43.0; XPO=-108.0     # второй вал; середина корпуса; разъём с задней крышкой; низ и верх корпуса; площадка; ось каналов
T4=[(13,26),(-38,26),(15,-23),(-40,-23)]                                    # стяжные шпильки-болты насоса (гайки — в кармане фланца)
SQ18=[(XPO+19*a,Ybc+19*b) for a,b in((1,0),(0,1),(-1,0),(0,-1))]; q4=SQ18      # четыре отверстия крест-накрест, как на чертеже
body2=poly2([(Ybc-43,-26),(Ybc-31,ZB0),(Ybc+31,ZB0),(Ybc+43,-26),(Ybc+43,28),(Ybc+31,ZB1),(Ybc-31,ZB1),(Ybc-43,28)],9); eight=circ2(31)+circ2(31,(YC,0))+rect2(YC,16,0,(YC/2,0))
def pump16():
    fl=rect2(SY+22,SZ+22,10,FC); s=sunion(spx(fl,XP,XP-TF,1.5),spx(body2,XP-6,XB1,2),sdf.sbox(64,64,20,3,at=(XPO,Ybc,ZT-20)),k=3).face(Xf(XP)).face(Xb(XB1)); m=s.cast(res=2.0)-box(100,200,40,at=(XP-TF-.02,0,ZT),a='rcl')-box(100,200,40,at=(XP-TF-.02,0,ZB0),a='rch')
    keep=union(*[ext(circ2(21,p),9) for p in H4],ext(CrossSection.batch_hull([circ2(40),circ2(31,(YC,0))]),6)); poc=ext(fl.offset(-6,RJ,2,32),9)-keep+union(*[ext(circ2(17,p),9) for p in T4]); m=m-tf(poc,Xf(XP-7.0))
    ch=[px(eight,-76,XB1-1),cx(16.4,-80,XP+1),cx(30.02,-65,XP+1),cx(24,-77,-60,YC,0),tf(cyl(16,60),Zu(XPO,Ybc,8)),tf(cyl(18,60),Zu(XPO,Ybc,-60)),tf(cyl(56,10),Zu(XPO,Ybc,ZSU-10)),tf(tube(24.4,18.6,2.5),Zu(XPO,Ybc,ZSU-.05))]
    ch+=[cx(8.6,-200,XP-6.9,*p) for p in T4]+[cx(8.8,XP-TF-1,XP+1,*p) for p in H4]+[px(CrossSection.batch_hull([circ2(17,h),circ2(17,(h[0]+30,h[1]))]),-111,XP-TF) for h in H4[1:3]]      # пазы под болты крепления насоса
    ch+=[tf(fast.tap(8,1.25,l),Zu(x,y,ZT-l+.1)) for (x,y),l in zip(q4,(14.35,11,14.35,11))]+[tf(fast.tap(8,1.25,12.5),Zu(x,y,ZSU-.1)) for x,y in SQ18]
    ch+=[cx(8,XB1-1,XPO,Ybc,27.5),tf(fast.tap(10,1,14),Xf(XB1-.1,Ybc,27.5))]; return Part(diff(m,*ch),'alu_cast')
eP=np.array([-120.,0,0]); F.add(16,pump16(),ex=eP)
F.add(18,Part(diff(cyl(8.9,9,c=.8),cyl(2.2,20,-1),cyl(5,5,4.5,n=6),box(12,1.6,1.6,at=(0,0,-.01),a='ccl')),'steel'),Xb(XB1+10.5,Ybc,27.5),ex=eP+[-150,0,0])
# качающий узел: шестерни с валами, втулки, манжета, стяжные болты
PHG=math.degrees(math.atan2(MG[2,0],MG[1,0]))      # шлицы вала насоса — в фазе со шлицами шестерни
def core15():
    G=gear(2.5,10,24,bore=None,top=[(17,24)],bot=[(17,24)],x=0); Q=mate(gear(2.5,10,24,bore=None),G,a=180); a=Xf(-124)
    drv=Part([(union(G.tf(a).bodies[0][0],cx(16,-76.5,-42),tf(spline_rod(SPL,25.4),Xf(-43.2)@Rz(PHG)),cx(12,-19,-15,c2=1.5)),'steel')])
    sh8=lambda x0,x1:diff(px(eight.offset(-.05),x0,x1),cx(17.05,x0-1,x1+1),cx(17.05,x0-1,x1+1,YC,0),box(60,4,2,at=((x0+x1)/2,YC/2,14.7),a='ccc'))
    return asm(('Вал-шестерня ведущая',drv,None),('Вал-шестерня ведомая',G.tf(a@Q),None,(-30,-40,0)),('Втулка подшипников передняя',sh8(-99.95,-76.1),'bronze',(45,0,0)),('Втулка подшипников задняя',sh8(-149.9,-124.05),'bronze',(-60,0,0)),
        ('Манжета вала',oil_seal(16,30,7).tf(Xb(-57.5)),None,(75,0,0)),('Кольцо стопорное',circlip_like()[0][0],'steel',(95,0,0)),
        ('Болт стяжной',fast.bolt(8,113.5,b=22),None,(-150,0,0),[Xb(XC1-.02,y,z) for y,z in T4]),('Гайка болта',fast.nut(8),None,(120,0,0),[Xf(XP-6.98,y,z) for y,z in T4]))
def circlip_like(): return fast.circlip_int(30,1.2).tf(Xf(-57.2)).bodies
F.add(15,core15(),ex=eP+[0.5,0,0])
# задняя крышка насоса
def cover17():
    s=sunion(spx(body2,XB1-.05,XC1,2),k=2).face(Xf(XB1-.05)).face(Xb(XC1)); m=s.cast(res=1.9)
    return Part(diff(m,cx(17.4,XB1-14,XB1+1),cx(17.4,XB1-14,XB1+1,YC,0),cx(8,XC1-1,XB1+1,Ybc,27.5),cx(9,XC1-1,XB1-8,Ybc,-2),tf(cyl(6,14),frame((XB1-9,Ybc,-12),(0,0,1))),*[cx(8.6,XC1-1,XB1+1,*p) for p in T4],*[tf(fast.tap(10,1.5,17),Xf(XC1-.5,Ybc+s_*31,4.5)) for s_ in(1,-1)]),'alu_cast')
F.add(17,cover17(),ex=eP+[-75,0,0])
# ═════════ клапанная коробка ═════════
VX=-191.0; ZV0,ZV1=-22.0,52.0
def valve49():
    s=sunion(sdf.scyl(38,ZV1-ZV0,ZV0,3).mv(VX,Ybc),sdf.sbox(20,34,64,3,at=(-180,Ybc,-18)),spx(flange_outline([(Ybc+31,4.5),(Ybc-31,4.5)],23,rect2(32,36,6,(Ybc,-1)),hull=True),XC1,XC1-12,2),sdf.sbox(40,44,14,3,at=(VX+3,Ybc,ZV1-14)),k=3)
    s=s.face(Xf(XC1)).face(Zu(0,0,ZV1)).face(Xb(XC1-12,Ybc+31,4.5),D=19).face(Xb(XC1-12,Ybc-31,4.5),D=19); m=s.cast(res=1.5)
    return Part(diff(m,cyl(20,70,-16).translate((VX,Ybc,0)),tf(fast.tap(22,1.5,19.6),Zu(VX,Ybc,ZV1-19.5)),tf(cyl(25,2.0,-1.95),Zu(VX,Ybc,ZV1)),cx(8,VX,XC1+1,Ybc,27.5),cx(9,VX,XC1+1,Ybc,-2),*[cx(10.8,-220,XC1+1,Ybc+q*31,4.5) for q in(1,-1)]),'cast_iron')
Tv=Tr(VX,Ybc,0); eV=eP+[-150,0,0]; up=lambda z: eV+[0,0,z]
F.add(49,valve49(),ex=eV)
F.add(50,Part(diff(tube(19.96,14,47,-15.9,c=.6),*[tf(cyl(d,40,-20),frame((0,0,z),(math.cos(a),math.sin(a),0))) for z,d in((-2,8),(27.5,7)) for a in(0,pi/2)],tube(24,18.6,2).translate((0,0,12))),'steel'),Tv,ex=up(95))
spool=rev([(0,-12),(4.5,-12),(4.5,-9),(6.97,-8),(6.97,-3),(6,-2.6),(6,-.6),(6.97,-.2),(6.97,5),(6.3,5.3),(6.3,6.4),(6.97,6.7),(6.97,12),(5.8,12.6),(5.8,18),(0,18)])
spool=diff(spool,cyl(7.3,30,-6),tf(fast.tap(8,1,30),Tr(0,0,8)),tf(cyl(2,30,-15),frame((0,0,-1.6),(1,0,0)))); F.add(28,Part(spool,'steel_bright'),Tv,ex=up(150))
F.add(55,Part(tube(7,3.2,.5),'zinc',h=.5),Tv@Tr(0,0,-5.95),ex=up(195)); F.add(27,spring(6.6,1.0,8.3,n=5),Tv@Tr(0,0,-5.4),ex=up(208))
F.add(26,Part(rev([(0,-4.6),(2,-4.6),(2.1,2.9),(3.1,2.9),(3.1,4.0),(1.3,4.4),(0,3.9)]),'steel'),Tv,ex=up(228)); F.add(25,Part(ball(3.969,(0,0,5.95),n=20),'steel_bright'),Tv,ex=up(244))
F.add(54,Part(tube(12.4,8.2,.48),'zinc',h=.5),[Tv@Tr(0,0,18.02+.5*i) for i in range(5)],ex=[up(262+4*i) for i in range(5)])
seat=union(tf(fast.rod(8,1,13.0),Tr(0,0,8.0)),hexp(11,4.4,20.6)-cyl(30,1,19.55),cyl(8,1.2,24.6)); F.add(23,Part(diff(seat,cyl(2.6,40,0),cyl(5,20,11),cyl(6.6,3,24.2)),'steel'),Tv,ex=up(305))
mesh=ext(circ2(6.5),.25,0); mesh=diff(mesh,*[cyl(.55,1,-.3,n=6).translate((x,y,0)) for x in np.arange(-2.4,2.5,.8) for y in np.arange(-2.4,2.5,.8) if x*x+y*y<7])+tube(6.5,5.7,.9)
F.add(24,Part(mesh,'brass'),Tv@Tr(0,0,24.7),ex=up(325))
F.add(21,oring(21,1.9),Tv@Tr(0,0,ZV1-1.9),ex=up(345)); plugt=union(hexp(27,10,ZV1+.05),cyl(27.4,1.5,ZV1+.05),tf(fast.rod(22,1.5,16.5),Tr(0,0,ZV1-15)))-cyl(14,9,ZV1-15.5)-torus(23.0,2.3,ZV1-.95); F.add(20,Part(plugt,'zinc'),Tv,ex=up(375))
w10=fast.spring_washer(10); b10=F.P(51); vb=[Xb(XC1-12,Ybc+q*31,4.5) for q in(1,-1)]; F.add(52,w10,vb,ex=eV+[-40,0,0]); F.add(51,b10,[T@Tr(0,0,w10.info['h']) for T in vb],ex=eV+[-75,0,0])
# ═════════ угловая муфта и всасывающий штуцер ═════════
L9=[(XPO+19,Ybc),(XPO-19,Ybc)]; NZ=ZT+11.0; YN=Ybc-52.0      # патрубок смотрит вправо, наружу от блока
def elbow9():
    """угловая муфта: планка с двумя бобышками под болты, приливом канала посередине и цилиндрическим патрубком с резьбой М20×1,5"""
    n=(0,-1,0); s=sunion(*[sdf.scyl(23,17,0,1).mv(x,y,ZT) for x,y in L9],sdf.sprism(CrossSection.batch_hull([circ2(15,p) for p in L9]),12,ZT,1),sdf.sbox(20,20,21.5,3,at=(XPO,Ybc-1,ZT)),sdf.scyl(20,37,0,1).tf(frame((XPO,Ybc,NZ),n)),k=2.5).face(Zd(0,0,ZT+.02)); [s:=s.face(Zu(x,y,ZT+17),D=19) for x,y in L9]
    nz=hyd.multi([dict(dir=n,M=20,P=1.5,kind='nose')],S=24).bodies[0][0].translate((XPO,YN+30,NZ))^box(40,15.1,40,at=(XPO,YN+15.1,NZ),a='chc'); m=s.cast(res=1.3)-tf(cyl(9.8,60),frame((XPO,YN+15.2,NZ),n))+nz
    return Part(diff(m,tf(cyl(9.8,80),frame((XPO,Ybc+6,NZ),n)),tf(cyl(12,NZ-ZT+3,-.1),Zu(XPO,Ybc,ZT)),*[tf(cyl(8.8,40,-10),Zu(x,y,ZT)) for x,y in L9]),'steel')
eN=eP+[0,0,70]; F.add(19,elbow9(),ex=eN); F.add(47,F.P(47),[Zu(x,y,ZT+17) for x,y in L9],ex=eP+[0,0,125])
ZS=ZSU-.05
s18=union(cyl(54,6,-6,c=1),cyl(20,18.5,-22.5,c=1),torus(20,1.6,-19.5),torus(21,2.4,-6.6)); s18=diff(s18,cyl(15.5,60,-50),*[cyl(8.8,20,-10).translate((x-XPO,y-Ybc,0)) for x,y in SQ18]); F.add(30,Part(s18,'steel'),Zu(XPO,Ybc,ZS),ex=eP+[0,0,-95])
F.add(29,oring(19,2.5),Zu(XPO,Ybc,ZSU-.05),ex=eP+[0,0,-45]); w8=F.P(31); sb=[Zd(x,y,ZS-6) for x,y in SQ18]
F.add(31,w8,sb,ex=[eP+[0,0,-120-12*(i%2)] for i in range(4)]); F.add(32,F.P(32),[T@Tr(0,0,w8.info['h']) for T in sb],ex=[eP+[0,0,-140-24*(i%2)] for i in range(4)])
# ═════════ крепление насоса и корпуса ═════════
ws=fast.spring_washer(8); bs,bl=fast.bolt(8,30),fast.bolt(8,78,b=28); RB=[(Xb(XE,*A_),(20,0,0)),(Xb(XE,*D_),(20,0,0)),(Xb(XP-TF,*H4[1]),(-80,0,0)),(Xb(XP-TF,*H4[2]),(-80,0,0))]
for T,e in RB+[(Xb(XP-TF,*H4[0]),(-80,0,0))]:
    long=T is not None and abs(T[1,3]-H4[0][0])<.1 and abs(T[2,3]-H4[0][1])<.1; e=np.array(e,float)
    if T[0,3]<-60: e=eP+[-45,0,0]
    F.add(14,ws,T,ex=e+[-10,0,0]); F.add(13 if long else 12,bl if long else bs,T@Tr(0,0,ws.info['h']),ex=e+[-32,0,0])
# ═════════ бачок ═════════
TKM=Tr(1080.,150.,1150.); TK=inv(F.base)@TKM; RTK=62.0; ZBT=-128.0; RX,RY=-30.0,30.0; HK=[(31,-129),(-25,-129)]      # бачок — слева спереди в моторном отсеке, над балкой рамы (steering_hoses.jpg, photo_hood_open_big.jpg)
def eT(z): return (inv(F.base)[:3,:3]@np.array([0,0,float(z)]))+eK
eK=inv(F.base)[:3,:3]@np.array([-560,420,60.])
def tank34():
    o=rev([(0,ZBT-9),(10,ZBT-9),(34,ZBT-8),(49,ZBT-6),(56,ZBT-2),(60,ZBT+6),(61,ZBT+16),(61,-52),(62,-50),(62,-46),(63.6,-45),(63.6,-41),(62,-40),(62,-14),(63.2,-12.5),(63.2,-10.5),(61.2,-9),(60.6,0),(58.8,0),(59.4,-9.5),(60.6,-13),(60.4,-46),(59.4,-50),(59.4,ZBT+16),(58.5,ZBT+6.8),(55,ZBT-.2),(48.6,ZBT-4.4),(33.8,ZBT-6.4),(10,ZBT-7.4),(0,ZBT-7.4)])
    o=diff(o,cyl(20.1,40,ZBT-30),cyl(20.1,40,ZBT-30).translate((RX,RY,0)))
    neck=diff(union(cyl(20,84,ZBT-46,c=1),torus(20,1.8,ZBT-42),tube(24,19,2.2,ZBT-7.35)),cyl(16,100,ZBT-50),tf(cyl(8.4,14),frame((0,0,ZBT+27),(1,0,0))))      # центральный ниппель заходит внутрь фильтра; окно под крючок шпильки
    ret=diff(union(cyl(20,42.2,-46,c=.5),tube(23,19,2.4,-6.0),torus(20,1.8,-42)),cyl(16,60,-50)).translate((RX,RY,ZBT)); ret=max(Manifold.decompose(ret-o),key=lambda q:q.volume())
    XZ=lambda P,y,t: tf(ext(poly2(P,2),t),frame((0,y,0),(0,-1,0),(1,0,0)))      # лист в плоскости X–Z: от y наружу (вправо) на t
    dr=[tf(cyl(9,20,-10),frame((x,-84,z),(0,1,0))) for x,z in HK]
    pl=diff(XZ([(-35,-79),(53,-79),(53,-146),(44,-150),(-26,-150),(-35,-146)],-83.05,3),*dr)
    st=XZ([(20,-79),(53,-79),(53,-139),(49,-139),(26,-101),(20,-101)],-80,3); lg=diff(box(3,27,22,at=(20,-80.5,-101),a='lll'),cyl(2*61.95,200,-160))
    return asm(('Стакан бачка',o,'paint_black'),('Ниппель всасывающий',neck,'paint_black',(0,0,-70)),('Ниппель сливной',ret,'paint_black',(0,0,-70)),('Кронштейн',pl,'paint_black',(0,-60,0)),('Планка кронштейна',union(st,lg),'paint_black',(0,-35,0)))
F.add(46,tank34(),TK,ex=eT(0))
def lid26():
    o=rev([(4.4,17),(9,17),(10.5,15.5),(13,11.5),(22,9.5),(36,5),(40,1.6),(54,1.6),(57,3.6),(64.6,3.6),(66,2.4),(66,-8.4),(64.7,-8.4),(64.7,1.9),(63.8,2.4),(57.6,2.4),(54.6,.4),(39.4,.4),(35.4,3.8),(21.6,8.2),(12.2,10.2),(9.4,14.2),(8.4,15.6),(4.4,15.6)])
    hb=tf(diff(union(hexp(17,8,-7.6),cyl(12.0,2.6,-.2)),cyl(9.2,30,-15)),Tr(*DP,0)); return asm(('Крышка',o-tf(cyl(12.2,30,-10),Tr(*DP,0)),'paint_black'),('Втулка щупа',hb,'zinc',(0,0,-30)))
DP=(-34.,34.); F.add(38,lid26(),TK,ex=eT(335)); F.add(39,Part(rev([(56.9,.05),(64.3,.05),(64.3,2.3),(57.7,2.3),(56.9,1.6)]),'rubber'),TK,ex=eT(305))
def zz(row,p,z,e,**k): F.add(row,p,TK@Tr(0,0,z),ex=eT(e),**k)
ZF0,ZF1=ZBT-1.55,-43.0                                                  # фильтр
def filt():
    n=20; H=ZF1-ZF0; pts=[]
    for i in range(2*n): a=pi*i/n; r=42 if i%2 else 25; pts+=[(r*math.cos(a-.05),r*math.sin(a-.05)),(r*math.cos(a+.05),r*math.sin(a+.05))]
    o=CrossSection([pts]); pl=ext(o-o.offset(-1.1),H-6,3); fr=tube(48,45.5,H-6,3)-union(*[tf(cyl(5,60,-30,n=8),frame((0,0,z),(math.cos(a),math.sin(a),0))) for z in np.arange(12,H-8,13) for a in(0,pi/4,pi/2,3*pi/4)])
    cap=rev([(11.5,0),(43,0),(43.5,1),(43.5,6),(42.6,6),(42.6,3),(11.5,3)]); top=rev([(4.6,H),(9,H),(10,H-1.4),(40,H-.8),(43,H-.8),(43.5,H-1.8),(43.5,H-6),(42.6,H-6),(42.6,H-2.9),(12,H-4),(4.6,H-3)])
    return asm(('Штора фильтрующая',pl,'paper' if 'paper' in MATS else 'gasket'),('Каркас',fr,'zinc',(0,0,-95)),('Крышка нижняя',cap,'zinc',(0,0,-125)),('Крышка верхняя',top,'zinc',(0,0,45)))
zz(45,filt(),ZF0,150)
F.add(53,Part(torus(20+3.4,3.4,1.7),'rubber'),TK@Tr(0,0,ZF0-3.5),ex=eT(110))
wsh=lambda D,d,t,mat='zinc':Part(tube(D,d,t,c=.15),mat,h=t)
z=ZF1+.05; zz(44,wsh(20,8.3,2,'rubber'),z,215); z+=2.0; w29=wsh(22,8.4,1.4); zz(41,w29,z,226); z+=1.4; zz(43,spring(16,1.8,28,n=9,ends='ground'),z,240); z+=28; zz(41,w29,z,256); z+=1.4; n28=fast.nut(8,kind='low'); zz(40,n28,z,270); assert z+5<2,z
hook=pipe(round_path([(0,0,-20),(0,0,ZBT+27),(16.5,0,ZBT+27)],[0,7.5,0]),7.0); nub=[ball(4.4,(x,0,ZF1-24)) for x in(-3.6,3.6)]      # шпилька-крючок: зацеплена за окно ниппеля; две выштамповки держат шайбу
zz(42,Part(union(hook,tf(fast.rod(8,1.25,60),Tr(0,0,-26)),*nub),'zinc'),0,190)
z=17.05; w25=wsh(20,8.3,1.6,'rubber'); zz(37,w25,z,358); z+=1.6; w23=wsh(24,8.6,1.6); zz(35,w23,z,385); z+=1.6; zz(34,fast.nut(8,kind='wing'),z,405)
dip=union(cyl(17,5,3.05,c=1),cyl(9,9,-5),cyl(3,86,-88),box(4.6,1.5,28,at=(0,0,-90),a='ccl'),tube(17,12,2.4,7.6),*[box(5.4,2.4,.8,at=(0,0,z_),a='ccl') for z_ in(-72,-86)])
F.add(33,Part([(dip,'plastic_black')]),TK@Tr(*DP,0),ex=eT(425))
# ═════════ прочее ═════════
F.skip(1,'ASM',of=[46,38,45,33]); F.skip(2,'ASM',of=[15,16,17,49]); F.skip(3,'ASM',of=[49,50,28,20]); F.skip(4,'ASM',of=[5,8,10]); F.skip(22,'ASM',of=[23,24]); F.skip(48,'ASM',of=[49,50]); F.skip(36,'KIT')
F.port('насос вход',Zd(XPO,Ybc,ZS-22.5),'торец всасывающего штуцера под шланг Ø20, +Z вниз; от торца до головок болтов фланца 9 мм',D=20.0); F.port('насос выход',frame((XPO,YN,NZ),(0,-1,0)),'торец угловой муфты под накидную гайку нагнетательного шланга, +Z вправо (наружу)',M=20,P=1.5)
F.port('бачок всасывание',TK@Zd(0,0,ZBT-46),'торец центрального патрубка Ø20 бачка, +Z вниз',D=20.0); F.port('бачок слив',TK@Zd(RX,RY,ZBT-46),'торец бокового патрубка Ø20 бачка, +Z вниз',D=20.0)
F.port('бачок крепление',[TK@frame((x,-86.05,z),(0,-1,0)) for x,z in HK],'отверстия Ø9 кронштейна бачка (лист 3 мм в плоскости X–Z), +Z вправо — к стойке на передней балке рамы (рис. 59)',d=8.0); F.port('шестерня привода',MG,'венец z=18, m=3 от шестерни распредвала: +X — ось зуба №0 на заднем торце',m=3.0,z=18,b=BG,helix=-BC_['helix'])
F.port('корпус привода болты',[Xf(0,*q) for q in c3],'три болта корпуса привода на щите распределения, +Z вперёд',d=8.,P=1.25)
F.port('бачок пробка',TK,'плоскость верхней кромки бачка, +Z вверх',D=132.0)
F.notes+=['Рис. 40: в таблице 5 болтов крепления (4 коротких и длинный) на 6 отверстий чертежа — нижнее дальнее отверстие фланца насоса (на приливе корпуса) оставлено без болта','Рис. 40: качающий узел m=2,5, z=10, b=24 (≈9,4 см³/об — НШ-10), стянут четырьмя болтами М8 с гайками в кармане фланца; показан в строке 15 именованными частями; кольцо поз. 17 — по обозначению 019-023, на чертеже нарисовано крупнее','Рис. 40: бачок — спереди слева в моторном отсеке над передней балкой рамы (схема руководства и фото открытого капота); стойки под его кронштейн и болтов крепления в каталоге нет','Рис. 40: пружинных шайб поз. 19 четыре — отданы болтам всасывающего фланца; болты муфты стоят без шайб']
F.view=dict(dir='48,26',ex=1.0)
F.save()
