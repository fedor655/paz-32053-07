"""Рис. 38 — силовой цилиндр гидроусилителя руля ЦГ50-250 с корпусом шарового шарнира, кронштейном на лонжероне и задним шарниром ШС-30.
Оси рисунка: начало — центр заднего шарнира, +X вдоль штока вперёд к сошке, +Z вверх, +Y — к борту (к сошке)."""
import sys,os; sys.path.insert(0,os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from registry import *; from rot import *; from sdf import *; from layout import STEER_CYL
F=Fig(38); rad=math.radians; F.dups()
A,B=np.array(STEER_CYL['rear'],float),np.array(STEER_CYL['rod'],float); LC=float(np.linalg.norm(B-A)); ex_=(B-A)/LC; ez_=np.array([0,0,1.]); ey_=np.cross(ez_,ex_); C=np.eye(4); C[:3,0],C[:3,1],C[:3,2],C[:3,3]=ex_,ey_,ez_,A; F.base=C
W=inv(C)                                                 # машина → рисунок: W@рамка
VY=(W@np.array([0,1,0,0]))[:3]; VX=(W@np.array([1,0,0,0]))[:3]
XF=lambda x,y=0,z=0,s=1: frame((x,y,z),(s,0,0),(0,0,1)); YF=lambda x,y,z,s=1: frame((x,y,z),(0,s,0),(1,0,0))      # +Z вдоль ±X (местная X — вверх) / вдоль ±Y
xr=lambda P,n=48: tf(rev(P,n),XF(0)); xc=lambda D,x0,x1,y=0,z=0,**k: tf(cyl(D,x1-x0,**k),XF(x0,y,z)); yr=lambda P,x=0,n=48: tf(rev(P,n),YF(x,0,0)); yc=lambda D,y0,y1,x=0,z=0,**k: tf(cyl(D,y1-y0,**k),YF(x,y0,z))
def oseal(ri,ro,h,mat='rubber',k=.42):
    """кольцо в канавке: скруглённый прямоугольник ri…ro × h, z=0…h"""
    w=ro-ri; return Part(Manifold.revolve(rect2(w,h,min(w,h)*k).translate(((ri+ro)/2,h/2)),56),mat,h=h)
def castle(d,P):
    """корончатая гайка по чертежу: шестигранник во всю высоту, шесть прорезей посередине граней (прорезь — вдоль местной X)"""
    q=fast.nut(d,P,kind='castle'); m=q.info['h']; b=q.bbox(); S=round(min(b[1][0]-b[0][0],b[1][1]-b[0][1])); w=max(1.2,d*.2); hx=hexp(S,m,both=True).rotate((0,0,30))
    s=diff(hx,fast.tap(d,P,m+4).translate((0,0,-2)),[box(S*2,w,m,(0,0,m*.647),a='ccl').rotate((0,0,60*i)) for i in range(3)])
    return Part(s,'zinc',low=[(hexp(S,m).rotate((0,0,30))-cyl(d,m+2,-1,n=12),'zinc')],kind='nut',h=m,d=d,S=S)
far=lambda s,m,e=.5: [((s.bodies[0][0] if isinstance(s,Part) else s).simplify(e),m)]      # вид издали
# ════════ размеры вдоль штока ════════
RI,RO=25.0,31.0; X0,XP1,XP2,XS,XE=48.0,57.0,355.0,361.0,410.0      # дно, задний и передний каналы, расточка Ø54, торец трубы
XM=(X0+14+XP2-6)/2; LPi=34.0; RR=12.5; DTH=18.0; RBOSS=46.0       # поршень в среднем положении; шток Ø25, хвостовик М18×1,5; торец бобышек
SPT=[(x,RBOSS) for x in(XP1,XP2)]
# ════════ труба с задней головкой ════════
def barrel():
    h=sunion(on('xz',sprism(CrossSection.batch_hull([circ2(70),rect2(4,64,1,(34,0))]),36,-18,1.5)),scyl(65,26,0,2).tf(XF(34)),scyl(38,24,RBOSS-24,1.5).tf(Tr(XP1+2,0,0)),k=5); hd=h.face(Tr(XP1,0,RBOSS)).cast(res=1.7,simplify=.1)
    b2=sunion(scyl(38,24,RBOSS-24,1.5).tf(Tr(XP2,0,0)),scyl(61.4,54,-27,2).tf(XF(XP2)),k=4).face(Tr(XP2,0,RBOSS)).cast(res=1.7,simplify=.1)
    s=union(hd,xr([(0,44),(RO,44),(RO,XE-1),(RO-1,XE),(0,XE)],64),xr([(0,58),(RO+2.2,59.5),(RO+2.2,66),(RO,68.5),(0,68.5)],64),b2)
    s=diff(s,xr([(0,X0+3),(7,X0+3),(9,X0),(RI,X0),(RI,XS-1),(27,XS+1),(27,XE-1.2),(28.2,XE+.1),(0,XE+.1)],64),xr([(20,400),(28.6,400),(28.6,404.2),(20,404.2)],64),yc(47.1,-30,30,n=72),yc(49.6,9.05,10.95),yc(49.6,-10.95,-9.05),yc(50,15.5,30),yc(50,-30,-15.5))
    for x,_ in SPT: s=diff(s,cyl(8.5,30,20).translate((x,0,0)),rev([(0,RBOSS+.01),(9.4,RBOSS+.01),(8.3,RBOSS-1.2),(8.3,RBOSS-16),(0,RBOSS-19)],24).translate((x,0,0)))
    return drill(s,[YF(28*math.cos(rad(a)),sg*18,28*math.sin(rad(a)),sg) for a in(45,135,225,315) for sg in(1,-1)],4.3,9)
br_=barrel(); XJ=78.4                                    # стык трубы с задней головкой (сварка по окружности)
def split15():
    """строка «Труба» сварная: головка с проушиной и задней бобышкой, сама труба, передняя бобышка"""
    H=box(XJ+200,300,300,at=(-200,0,0),a='lcc'); hd=(br_^H)+xr([(RI+.5,XJ-3.2),(RO-.5,XJ-3.2),(RO+1.7,XJ-1.2),(RO+1.7,XJ-.02),(RI+.5,XJ-.02)],64); r=br_-H; t=r^xc(2*RO+.04,0,XE+5,n=64); b=max((r-t).decompose(),key=lambda q:q.volume())
    return asm(('Головка с проушиной',hd-xc(2*RI,X0+3,XJ+1,n=64),'paint_black',(-90,0,0)),('Труба цилиндра',max(t.decompose(),key=lambda q:q.volume()),'paint_black'),('Бобышка передняя',b,'paint_black',(0,0,50)),low=far(br_,'paint_black'))
F.add(15,split15())
# ════════ задний шарнир: подшипник, кольца, втулки, уплотнители, винты, палец ════════
TP=W@frame(A,(0,1,0),(1,0,0)); HX=33.0; TO=YF(0,-11,0); jb=joint_bearing(30,47,22,18,only='in').tf(inv(TO)@TP@Tr(0,0,-11))+joint_bearing(30,47,22,18,only='out'); F.add(14,jb,TO,ex=(-60,75,0))      # внутреннее кольцо — по пальцу, наружное — по цилиндру
ea=[(21.7*math.cos(q),21.7*math.sin(q)) for q in(.27,-.27)]; cl47=Part(ext((circ2(49.3)-circ2(42.6)-poly2([(0,0),(40,7.5),(40,-7.5)],0))+circ2(6,ea[0])+circ2(6,ea[1])-circ2(2.4,ea[0])-circ2(2.4,ea[1]),1.75),'spring'); K45=(45,135,225,315)
for sg in(1,-1): F.add(7,cl47,YF(0,sg*9.1,0,sg),ex=np.array((-60 if sg>0 else 0,105*sg if sg>0 else -45,0)))
def gasket_(sg):
    """резиновый уплотнитель: фланец под шайбу и конус с кромкой по втулке пальца (втулка наклонена на угол цилиндра)"""
    T=YF(0,sg*18.05,0,sg); Q=TP@(I() if sg>0 else Rx(180)); fl=tf(tube(66,46,3),T); ring=lambda r0,r1,M,z0,z1: tf(cyl(2*r0,z1-z0,z0),M); o=hull(tf(cyl(46.7,1.4,1.6),T),tf(cyl(41.6,3.2,28.4),Q)); i=hull(tf(cyl(41.4,3.6,-2),T),tf(cyl(37.0,2.6,27.6),Q)); s=union(fl,o)
    s=diff(s,i,tf(cyl(37.2,30,20),Q)); return drill(s,[T@Tr(28*math.cos(rad(a)),28*math.sin(rad(a)),3) for a in K45],5.6)
bu=Part(rev([(15.05,0),(18.5,0),(18.5,21.2),(17.9,21.8),(15.05,21.8)],40),'bronze'); ws=Part(drill(tube(66,46,2.0,c=.4),[(28*math.cos(rad(a)),28*math.sin(rad(a)),3) for a in K45],5.6,6),'steel'); sc=fast.bolt(5,12,head_='pan',drive='ph')
for sg in(1,-1):
    Q=TP@(I() if sg>0 else Rx(180)); T=YF(0,sg*18.05,0,sg); e=lambda d: np.array((-60 if sg>0 else 0,sg*d,0))
    F.add(6,bu,Q@Tr(0,0,11.1),ex=e(165 if sg>0 else 85)); F.add(5,gasket_(sg),mat='rubber',ex=e(135 if sg>0 else 75)); F.add(4,ws,T@Tr(0,0,3.02),ex=e(185 if sg>0 else 125)); F.add(3,sc,[T@Tr(28*math.cos(rad(a)),28*math.sin(rad(a)),5.05) for a in K45],ex=e(215 if sg>0 else 155))
YB1,YB2,YB3,YB4=-57.0,-HX,HX,50.0; YPL=52.0; XK=17.2      # щёки кронштейна (от оси шарнира, вдоль Y машины); XK — ось стопорного болта пальца
def pin11():
    s=rev([(0,-60),(14,-60),(15,-59),(15,YPL-1),(14,YPL),(0,YPL)],40); g=tf(cyl(10.6,40,-20),frame((XK,0,(YB1+YB2)/2),(0,1,0))); s=diff(s,g,cyl(6,8,YPL-6),torus(29.6,1.6,0)); return diff(s,rev([(0,-61),(4,-61),(1,-56),(0,-55.5)]))
# TP: +z вдоль Y машины, +x вперёд, +y = z×x = вниз
F.add(13,Part(pin11(),'steel_bright'),TP,ex=np.array((-60,300,0)))
# ════════ кронштейн (в осях машины) ════════
bp=[np.asarray(T) for T in port(59,'цилиндр гур болты')]; ZL=bp[0][2,3]; YL=bp[2][1,3]; XB=sorted({round(T[0,3],1) for T in bp}); YT=bp[0][1,3]; ZS=bp[2][2,3]; ax,ay,az=A; H1=15.0; T2=14.0
def bracket():
    """отливка по чертежу: полка на лонжероне, две стойки со сплошной тонкой стенкой между ними, лапы нижних болтов, плечо, две круглые щеки и огибающая задняя перемычка"""
    b=lambda x0,x1,y0,y1,z0,z1,r=2: sbox(x1-x0,y1-y0,z1-z0,r,at=((x0+x1)/2,(y0+y1)/2,(z0+z1)/2),a='ccc'); yp=lambda cs,y0,y1,r=1.5: on('xz',sprism(cs,y1-y0,-y1,r)); yz=lambda P,x0,w,r=2,q=0: sprism(poly2(P,q),w,x0,r).tf(np.array([[0,0,1,0],[1,0,0,0],[0,1,0,0],[0,0,0,1.]]))
    c0=(ax,az); y1,y2,y3,y4=ay+YB1,ay+YB2,ay+YB3,ay+YB4; X0,X1=XB; ZT_=ZS+72
    cb=CrossSection.batch_hull([circ2(66,c0),rect2(50,8,1,(ax-23,az+68))])+CrossSection.batch_hull([circ2(40,(ax,az+6)),rect2(25,14,2,(ax+16.5,az+24.5))]); cf=CrossSection.batch_hull([circ2(68,c0),rect2(44,8,1,(ax-20,az+46))])      # задняя щека с приливом стопорного болта, передняя щека
    arc=(circ2(108,c0)-circ2(82,c0))^rect2(140,140,0,(ax-70+2,az)); top=(circ2(108,c0)-circ2(82,c0))^rect2(40,60,0,(ax+10,az+45))
    hf=circ2(108,c0)^rect2(140,140,0,(ax-70+2,az))      # задняя половина щёк — по обводу перемычки, ступицы под палец выступают наружу
    s=sunion(sprism(rect2(X1-X0+38,YL+T2-YT+20,9,((X0+X1)/2,(YT-20+YL+T2)/2)),H1+.6,ZL,2.5),b(X0-14,X1+14,YL,YL+8,ZS-8,ZL+6,1.5),b(X0-18,X0+16,YL,YL+T2,ZS,ZL+H1-1,3),b(X1-16,X1+18,YL,YL+T2,ZS,ZL+H1-1,3),      # полка, стенка, стойки
       *[scyl(44,17.6,0,2).tf(frame((x,YL,ZS),(0,1,0))) for x in XB],                                     # лапы под нижние болты
       yp(cb,y1,y2,2),yp(cf,y3,y4,2),yp(hf,y1+4,y2,2),yp(hf,y3,y4-4,2),yz([(YL,az+46),(YL,ZT_+52),(YL+9,ZT_+52),(y1+9,az+118),(y2-2,az+68),(y2-2,az+46)],ax-49,51,3,2),       # щёки и плечо
       yp(arc,y1+4,y4-4,2),yp(top,y2-8,y4-4,2),                                                      # огибающая перемычка
       *[yz([(YL+T2-4,az+50),(y4-6,az+50),(y4-6,az+57),(y1+12,az+118),(YL+T2-4,ZT_+20)],x,9,1.5) for x in(ax-46,ax-6)],k=5)      # рёбра
    yhole=lambda d,x,z,y,L: tf(cyl(d,L),frame((x,y,z),(0,1,0))); XP,YP=ax+XK,ay+(YB1+YB2)/2
    return s.cut(Manifold.cube((400,120,ZL-500)).translate((ax-200,YL-120,500)),Manifold.cube((400,YL-521.6,2)).translate((ax-200,521.6,ZL-.1)),yhole(80,ax,az,ay-HX,2*HX),Manifold.cube((130,2*HX,120)).translate((ax+30.5,ay-HX,az-38)),Manifold.cube((130,2*HX,78.5)).translate((ax+2,ay-HX,az-38)),yhole(30.06,ax,az,ay-70,140),
        *[cyl(15,40,ZL-5).translate((x,YT,0)) for x in XB],*[cyl(28,20,ZL+H1).translate((x,YT,0)) for x in XB],*[yhole(15,x,ZS,YL-5,60) for x in XB],*[yhole(29,x,ZS,YL+17,60) for x in XB],
        cyl(10.6,60,az-8).translate((XP,YP,0)),cyl(8.7,40,az-36).translate((XP,YP,0)),cyl(24,62,az+ZK).translate((XP,YP,0)),tf(union(xc(74,24,160),cyl(50,70,30).translate((XP1,0,0))),C)).cast(res=2.0,simplify=.12)
ZK=30.5; EB=np.array((-250,40,70)); bk_=bracket().transform(W[:3,:4]); F.add(12,Part(bk_,'cast_iron',low=far(bk_,'cast_iron')),ex=EB)
b14=fast.bolt(14,30,1.5,b=26); w14=fast.spring_washer(14); TB=[W@frame((x,YT,ZL+H1),(0,0,1)) for x in XB]+[W@frame((x,YL+17,ZS),(0,1,0)) for x in XB]
for T in TB: F.add(9,w14,T,ex=EB+T[:3,2]*28); F.add(8,b14,T@Tr(0,0,w14.info['h']),ex=EB+T[:3,2]*66)
TK=W@frame((ax+XK,ay+(YB1+YB2)/2,az+ZK),(0,0,1)); w10=F.P(11); F.add(11,w10,TK,ex=EB+(0,0,95)); F.add(10,F.P(10),TK@Tr(0,0,w10.info['h']),ex=EB+(0,0,140))
# ════════ поршень, шток, уплотнения ════════
SR=455.0; xa,xb=XM-LPi/2,XM+LPi/2; HB=LC; XRE=HB-38.0; nut18=castle(18,1.5); XN=xa-3.0
def rod_(th=1):
    s=xr([(0,xa-28),(8,xa-28),(8.9,xa-27),(9,xa-26),(9,xb),(11.5,xb),(RR,xb+1.5),(RR,XRE-1.5),(RR-1.5,XRE),(0,XRE)]); s=diff(s,xc(40,xa-30,xa-1.0)-xc(16.2,xa-31,xa)); s=union(s,tf(fast.rod(18,1.5,26.5,c0=1.2) if th else cyl(17,26.5),XF(xa-28)))
    return diff(s,tf(cyl(4.4,60,-30),frame((XN-nut18.info['h']*.83,0,0),(0,0,1))),cyl(5.05,60,-30).translate((HB-47,0,0)))
F.add(21,Part(rod_(),'chrome',low=far(rod_(0),'chrome',.3),proxy=rod_(0)),ex=(SR,0,0))
GX=XM-2.6; pis=diff(xr([(0,xa),(23.5,xa),(24.8,xa+1.3),(24.8,xa+9),(24.0,xa+9.6),(24.0,xa+12),(24.8,xa+12.6),(24.8,xb-12.6),(24.0,xb-12),(24.0,xb-9.6),(24.8,xb-9),(24.8,xb-1.3),(23.5,xb),(0,xb)],64),xc(18.06,xa-1,xb+1),xr([(18.7,GX),(26,GX),(26,GX+5.2),(18.7,GX+5.2)],64))
F.add(20,Part(pis,'cast_iron'),ex=(385,0,0)); F.add(19,oseal(22.55,24.98,5.0,'nylon',.15),XF(GX+.1),ex=(335,0,0)); F.add(18,oseal(18.75,22.5,4.8),XF(GX+.2),ex=(302,0,0))
F.add(17,fast.washer(18,t=2.95,do=30),XF(xa-3.0),ex=(270,0,0)); F.add(16,nut18,XF(XN,0,0,-1),ex=(245,0,0)); F.add(50,fast.cotter(4,40,hole_l=29),frame((XN-nut18.info['h']*.83,0,14.5),(1,0,0),(0,0,-1)),ex=(245,0,45))
# ════════ передняя крышка-направляющая, манжеты, стопорное кольцо, грязесъёмник, крышка ════════
c22=diff(xr([(0,XS+1.2),(24.5,XS+1.2),(26.9,XS+3.2),(26.9,XS+5),(22.4,XS+5),(22.4,XS+12.2),(26.9,XS+12.2),(26.9,XS+19),(25.6,XS+20),(25.6,XS+24),(26.9,XS+25),(26.9,399.9),(0,399.9)],64),xc(25.1,0,500),xr([(12,XS+5),(17.6,XS+5),(17.6,XS+13.2),(12,XS+13.2)]),*[xc(6.8,382,401,20.3*math.cos(rad(a)),20.3*math.sin(rad(a))) for a in(90,210,330)])
ulip=lambda ri,ro,h: Part(Manifold.revolve(poly2([(ri,h),(ri-.0,.6),(ri+1.1,0),((ri+ro)/2-.5,h*.55),((ri+ro)/2+.5,h*.55),(ro-1.1,0),(ro,.6),(ro,h)]),56),'rubber_grey')      # манжета двухсторонняя: губки к давлению (z=0)
F.add(24,Part(c22,'cast_iron'),ex=(SR+30,0,0)); F.add(22,ulip(RR+.02,17.55,8.0),XF(XS+5.1),ex=(SR-55,0,0)); F.add(23,ulip(22.45,26.98,7.0),XF(XS+5.1),ex=(SR-20,0,0))
ring=Part(ext(circ2(57)-circ2(50.6)-rect2(10,9,0,(28,0)),3.9),'spring'); F.add(26,ring,XF(400.15),ex=(SR+95,0,0))
wip=Part(Manifold.revolve(poly2([(15.95,0),(15.95,6.5),(14.6,6.5),(RR+.05,10.8),(RR+.05,9.2),(13.6,5.2),(13.6,1.0),(14.4,0)]),48),'rubber_grey'); F.add(25,wip,XF(404.2),ex=(SR+68,0,0))
A3=(90,210,330); BR=20.3; c25=diff(xr([(0,404.1),(24.9,404.1),(26.8,404.6),(26.8,XE+.05),(31.4,XE+.05),(31.4,421),(30.4,422),(0,422)],64),xc(25.3,0,500),xr([(12,404),(16.0,404),(16.0,410.8),(12,410.8)]),xr([(12,410.7),(14.8,410.7),(14.8,423),(12,423)]),*[xc(8.6,390,430,BR*math.cos(rad(a)),BR*math.sin(rad(a))) for a in A3])
F.add(27,Part(c25,'cast_iron'),ex=(SR+125,0,0)); w8=fast.spring_washer(8,'T'); T3=[XF(422,BR*math.cos(rad(a)),BR*math.sin(rad(a))) for a in A3]; F.add(49,w8,T3,ex=(SR+165,0,0)); F.add(48,fast.bolt(8,30,b=18),[T@Tr(0,0,w8.info['h']) for T in T3],ex=(SR+205,0,0))
# ════════ корпус шарнира ════════
TBH=Tr(HB,0,0); SB=485.0; PQ=Tr(HB,0,0)@frame((0,0,0),VY,VX)       # PQ: ось шарового пальца: +z к сошке (вдоль Y машины)
def jh():
    s=sunion(scyl(74,52,-30,3).tf(YF(0,0,0)),sbox(56,42,42,10,at=(-55,0,0),a='ccc'),sbox(28,44,40,5,at=(-67,18,0),a='ccc'),scyl(60,14,18,1).tf(YF(0,0,0)),k=4)
    s=s.face(YF(0,-30,0,-1)).face(XF(-82,0,0,-1)).face(YF(0,31,0)); s=s.cut(tf(rev([(0,-31),(25.4,-31),(24.6,-29.6),(24.6,-18),(23.95,-17),(23.95,18.2),(18.2,18.2),(18.2,25),(20.4,31.1),(0,31.1)],56),YF(0,0,0)),
        tf(tube(67,60,10,22),YF(0,0,0)),xc(25.06,-90,-37),box(33,60,2.6,at=(-83,5,0),a='lcc'),cyl(5.02,60,-30).translate((-47,0,0)),cyl(14.6,70,-35).translate((-68,23.5,0)),cyl(30,20,18.5).translate((-68,23.5,0)),cyl(30,20,-38.5).translate((-68,23.5,0)),
        box(25,34.5,20,(0,-31.5+17.25,33.0),a='ccl'),cyl(16,20,33.0).translate((0,-6,0)),cyl(9.2,16,25.5).translate((0,-6,0)),cyl(4,20,18).translate((0,-6,0)),*[tf(cyl(5.1,13,-12.9),YF(29.4*math.cos(rad(a)),-30,29.4*math.sin(rad(a)),-1)) for a in(30,150,270)]); return s.cast(res=1.5,simplify=.1)
jh_=jh(); F.add(33,Part(jh_,'cast_iron',low=far(jh_,'cast_iron')),TBH,ex=(SB,0,0)); F.add(34,fast.grease(10,1.0,45),TBH@Tr(0,-6,33.0),ex=(SB,0,45)); F.add(45,fast.pin(5,36),TBH@Tr(-47,0,-18),ex=(SB,0,80))
b44=fast.bolt(14,55,1.5,b=26); TL=TBH@Tr(-68,23.5,18.5); F.add(47,w14,TL,ex=(SB,0,45)); F.add(46,b44,TL@Tr(0,0,w14.info['h']),ex=(SB,0,85)); F.add(32,fast.nut(14,1.5),TBH@Tr(-68,23.5,-18.5)@Rx(180),ex=(SB,0,-55))
# ════════ шаровой палец и его детали ════════
RBa=19.0; YC=48.0; LCo=30.0; ncast=castle(20,1.5); YNt=YC+LCo+1.0; YCt=YNt+ncast.info['h']*.83
def ballpin(th=1):
    a=np.linspace(-90,math.degrees(math.acos(12/RBa)),13); P=[(max(0,RBa*math.cos(rad(t))),RBa*math.sin(rad(t))) for t in a]; P[0]=(0,-RBa); P=[(0,-17.6),(7,-17.6)]+[p for p in P if p[1]>-17.4]+[(12,YC-14),(13,YC-10),(13,YC),(13-LCo/16,YC+LCo),(9,YC+LCo),(9,YC+LCo+4),(0,YC+LCo+4)]
    s=union(rev(P,40),tf(fast.rod(20,1.5,24.5,c0=.6,c1=1.6) if th else cyl(19,24.5),Tr(0,0,YC+LCo+1.5))); return diff(s,tf(cyl(4.4,60,-30),frame((0,0,YCt),(0,1,0))))
F.add(37,Part(ballpin(),'steel_bright',proxy=ballpin(0)),PQ,ex=(SB,-175,0)); sph=ball(2*RBa+.1,(0,0,0))
YH=TBH@YF(0,0,0); s34=diff(rev([(12,3),(23.9,3),(23.9,13.8),(12,13.8)],48),sph,cyl(29,30,10)); F.add(36,Part(s34,'steel'),YH,ex=(SB,-125,0))
F.add(35,Part(rev([(14.6,14.0),(23.8,14.0),(23.8,17.9),(18.0,17.9),(17.6,24.5),(16.4,26.5),(15.6,26.5),(15.2,18),(14.6,16)],48),'steel_dark'),YH,ex=(SB,-88,0))
F.add(38,Part(diff(rev([(9,-13.2),(23.9,-13.2),(23.9,-3),(9,-3)],48),sph,rev([(0,-14),(17.4,-14),(17.4,-11.6),(0,-11.6)])),'steel'),YH,ex=(SB,-225,0))
F.add(39,spring(34,1.8,11.2,2.9),TBH@YF(0,-11.65,0,-1),ex=(SB,-262,0))
p38=diff(tf(fast.rod(50,1.5,9.6,c0=.8,c1=.8),Tr(0,0,-29.4)),cyl(35.4,4,-22.9),cyl(18,30,-40),rev([(0,-30),(21,-30),(21,-27.4),(19.6,-26.6),(0,-26.6)]),[cyl(5,30,-35).translate((sx*14.5,0,0)) for sx in(1,-1)]) ; F.add(40,Part(p38,'steel',proxy=tube(49,18,9.6,-29.4)-cyl(35.4,4,-22.9)),YH,ex=(SB,-305,0))
TBk=TBH@YF(0,-30,0,-1); H3=[(29.4*math.cos(rad(a)),29.4*math.sin(rad(a))) for a in(30,150,270)]; F.add(41,Part(drill(cyl(69,.95),[(x,y,1) for x,y in H3],6.6,3),'paronite'),TBk,ex=(SB,-345,0)); cv=drill(union(cyl(69,2.0,1.0,c2=.6),rev([(0,2.9),(19,2.9),(17,4.4),(0,4.4)])),[(x,y,3) for x,y in H3],6.6,6)
F.add(42,Part(cv,'steel'),TBk,ex=(SB,-385,0)); w6=fast.spring_washer(6,'T'); F.add(44,w6,[TBk@Tr(x,y,3.0) for x,y in H3],ex=(SB,-420,0)); F.add(43,F.P(43),[TBk@Tr(x,y,3.0+w6.info['h']) for x,y in H3],ex=(SB,-450,0))
# чехол (резина) и обойма
def bootp():
    T0,Q=YF(0,0,0),frame((0,0,0),VY,VX); d=lambda D,M,z,t: tf(cyl(D,t,z),M); o=[d(64.4,T0,30,2.6),d(60,Q,38,2),d(40,Q,45,2.8)]; i=[d(60.04,T0,29,2.4),d(55.6,Q,37.2,1),d(34,Q,43.4,1)]
    return union(diff(union(hull(o[0],o[1]),hull(o[1],o[2])),hull(i[0],i[1]),hull(i[1],i[2]),d(60.04,T0,20,11.3),d(25.4,Q,40,30)),tf(tube(64.4,60.04,9.4,22.4),T0))      # пояс на шейке корпуса и купол к пальцу
F.add(30,Part(bootp(),'rubber'),TBH,ex=(SB,115,0)); F.add(31,Part(tf(diff(rev([(33.2,22.7),(34.3,22.7),(35.2,23.6),(35.2,30.4),(34.3,31.3),(33.2,31.3)],64)+union([rev([(32.22,z-.9),(33.4,z-1.4),(33.4,z+1.4),(32.22,z+.9)],64) for z in(24.3,27.0,29.7)]),[torus(71.4,1.0,z) for z in(25.6,28.4)]),YF(0,0,0)),'spring'),TBH,ex=(SB,62,0))
NT=PQ@Tr(0,0,YNt)@Rz(90); F.add(29,ncast,NT,ex=(SB,190,0)); F.add(28,fast.cotter(4,40,hole_l=31.8),PQ@frame((0,-15.6,YCt),(0,0,1),(0,1,0)),ex=(SB,190,60))
# ════════ штуцеры: кольца и болты (сами поворотные штуцеры и резиновые кольца 019-023 — рис. 39) ════════
HE=24.0; r50=Part(tube(32,23.2,1.95,c=.3),'steel',h=1.95); bb=[Tr(x,0,RBOSS) for x in(XP1,XP2)]
hb=diff(union(hexp(27,12),cyl(17.9,28,-28),cyl(17.8,16,-28-15.5)^cyl(17.6,60,-60),tf(fast.rod(18,1.5,15,c0=1.2),Tr(0,0,-43.5))),cyl(8.5,36,-44),tube(30,15.4,10,-19),[tf(cyl(7,40,-20),frame((0,0,-14),(1,0,0),(0,0,1))@Rz(0)),tf(cyl(7,40,-20),frame((0,0,-14),(0,1,0)))]); hbp=Part(hb,'zinc',proxy=diff(union(hexp(27,12),cyl(17.9,28,-28),cyl(16.4,16,-43.5)),cyl(8.5,36,-44),tube(30,15.4,10,-19)),kind='bolt',d=18,L=43.5,h=12)
for i,T in enumerate(bb): F.add(52,r50,[T,T@Tr(0,0,2.0+HE)],ex=[(0,0,25),(0,0,75)]); F.add(54,hbp,T@Tr(0,0,2*2.0+HE),ex=(0,0,120))
# ════════ пропуски и порты ════════
F.skip(1,'ASM',of=[15,20,21,24,27,33,37]); F.skip(2,'ASM',of=[15,20,21,24,27])
nt='торец бобышки цилиндра под поворотный штуцер, +Z вверх; резьба М18×1,5; пакет: кольцо поз. 50 (2), ушко штуцера 24, кольцо 2, головка болта поз. 51; болт Ø19 и кольца поз. 50 уже стоят в рис. 38'
F.port('цилиндр a',bb[0],'задний (поршневая полость): '+nt,d=18,P=1.5,eye=HE,ring=2.0,bolt=18.9); F.port('цилиндр b',bb[1],'передний (штоковая полость): '+nt,d=18,P=1.5,eye=HE,ring=2.0,bolt=18.9)
F.port('корпус шарнира',PQ@Tr(0,0,YC),'шаровой палец под проушину сошки: начало — широкий торец конуса 1:8 Ø26, +Z к резьбе М20×1,5; толщина проушины 31 (гайка садится на z=31, она и шплинт уже стоят); центр шара на z=−48',D=26.0,K=8,L=LCo+1,M=20,P=1.5,ball=YC)
F.port('проём в стенке арки',W@frame((sum(XB)/2,YL+T2/2,ZL),(0,0,1),(1,0,0)),'через лист кожуха арки (рис. 60, лежит на верхней полке лонжерона) вниз проходит стенка кронштейна: нужен вырез L×B с центром в начале рамки (L — вдоль X машины)',L=XB[1]-XB[0]+40,B=T2+4)
F.port('шарнир задний',TP,'центр подшипника ШС-30, +Z вдоль пальца к борту',D=30)
F.view=dict(dir='45,30',ex=1.0,local=True)
F.notes+=['Рис. 38: цилиндр Ø50×250 по обозначению ЦГ50-250, показан в среднем положении; подшипник ШС-30 принят 30×47×22 (под стопорные кольца Б47), шток Ø25, М18×1,5 — по пропорциям чертежа','Рис. 38: болты без размера в каталоге: поз. 6 — М14×1,5×30, поз. 44 — М14×1,5×55, поз. 46 — М8×30, винты поз. 1 — М5×12']
F.notes+=['Рис. 38: кронштейн поз. 10 выше чертёжного — высоту задают гайки лонжерона (рис. 59: Z=865 и 656) и ось пальца Z=560; через лист кожуха арки (рис. 60.025) нужен вырез по порту «проём в стенке арки»']
F.save()
