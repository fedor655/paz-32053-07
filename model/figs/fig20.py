"""Рис. 20 — шторка радиатора в правом переднем углу, перед кожухом вентилятора: рамка со стойкой, полотно с пружинным барабаном, держатель с роликами, трос через ролики к передку, цепочка к водителю."""
import sys,os; sys.path.insert(0,os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from registry import *; from rot import spring_tor,felt_ring; from hyd import wire_rope,chain; from layout import *
F=Fig(20); V=lambda *a: np.array(a,float); hull2=CrossSection.batch_hull
ey=lambda cs,y0,y1: on('xz',ext(cs,y1-y0,-y1))
# ═════ оси рамки: x вперёд, y влево от оси вентилятора, z вверх; наклон как у радиатора. Стопка по x: стойка рамки 1035…1037 → ролики → держатель → барабан → полотно 1058,4
XP=1035.; ZB,ZT=643.,1195.; HW=281.5; XD,ZD=1048.,1167.; XF,ZF=535.,-22.; FAN=inv(ENGINE)@port(19,'ось вентилятора')[0]; L0=ENGINE@Tr(XF-XP,FAN[1,3],ZF-ZB); LI=inv(L0); CW=HW-41.5      # XF — плоскость стойки в осях двигателя: впереди шкива и болта вентилятора (529)
# ── 16 рамка ──
CB=[LI@t for t in port(19,'кожух отверстия спереди')]      # четыре отверстия передней стенки кожуха: сюда болтами М8 крепятся лапы рамки
def frame16():
    zc=(ZB+ZT)/2; o=rect2(2*HW,ZT-ZB,50,(0,zc)); band=on('yz',ext(o-o.offset(-2.5),26,XP)); fr3=on('yz',ext(o,400,XP-200))
    pads=[box(46,1.2,ZT-ZB-140,(XP+26.3-23,s*(HW+.62),ZB+70),a='ccl') for s in(1,-1)]          # боковые накладки: шире обода, выступают назад
    pw=27.; pl=rect2(2*pw,ZT-ZB-5.1,0,(0,zc)); foot=[hull2([rect2(2*pw,2,0,(0,zz+sg*14)),rect2(2*pw+18,2,0,(0,zz+sg*3.6))]) for zz,sg in((ZB,1),(ZT,-1))]
    pl=(pl+foot[0]+foot[1])-slot2(ZT-ZB-60,17,90,(0,zc-4)); pl=pl-rect2(7,60,0,(0,ZT-24)); post=on('yz',ext(pl,2,XP)); notch=box(9,7,8,(XP+3.5,0,ZT-6),a='ccl')      # прорезь под трос
    legs=[]; loops=[]
    for T in CB:             # лапы: идут назад вдоль боковины, отогнутый конец прижат болтом М8 к передней стенке кожуха
        y,z,xf=T[1,3],T[2,3],T[0,3]+.03; s=1 if y>0 else -1; yl=s*(HW-2.5-1.25-.03); leg=ext(strip2([(XP+22,yl),(xf+1.25,yl),(xf+1.25,s*(abs(y)-14))],2.5,[0,4,0]),52,z-26)
        keep=on('yz',ext(hull2([circ2(26,(y,z)),rect2(3,52,0,(s*(HW-4),z))]),12,xf-1))+box(XP+30-xf-10,12,60,((XP+30+xf+10)/2,s*(HW-4),z),a='ccc'); legs.append((leg^keep)-tf(cyl(9,30,-15),T)-band)
    for s in(1,-1):
        for dz in(80,-37):   # петли с окном под жгут и шланги, отогнуты внутрь
            z=zc+dz; yl=s*(HW-2.5-1.25-.03); xf=XP-16.; leg=ext(strip2([(XP+22,yl),(xf,yl),(xf,s*(HW-44))],2.4,[0,4,0]),52,z-26); prof=hull2([circ2(20,(s*(HW-33),z)),rect2(3,52,0,(s*(HW-4),z))]); keep=on('yz',ext(prof,6,xf-3))+box(40,12,60,(xf+22.5,s*(HW-4),z),a='ccc'); win=on('yz',ext(hull2([circ2(9,(s*(HW-20),z)),rect2(2,28,0,(s*(HW-9),z))]),8,xf-4)); loops.append((leg^keep)-win-on('yz',ext(circ2(6.6,(s*(HW-33),z)),30,xf-15)))
    cut=[cyl(5.6,12,ZB-4).translate((1051,y,0)) for y in BY]+[on('yz',ext(circ2(6.6,(0,ZB+16)),20,XP-9)),notch]+[tf(cyl(6.6,20,-10),frame((1048,s*HW,z),(0,1,0))) for s in(1,-1) for z in(ZB+57,ZB+82,ZT-92)]
    c=lambda q: diff(q,cut); b8=fast.bolt(8,16); w8=fast.spring_washer(8); n8=fast.nut(8); hw=w8.info['h']; sy=lambda a: (lambda p:(0,a if p[1]>0 else -a,0)); TB=[T@Tr(0,0,2.55) for T in CB]; TN=[T@Tr(0,0,-1.75)@Rx(180) for T in CB]; pk='paint_black'
    return asm(('Обод',c(band),pk),('Стойка',c(post)-band,pk,(-50,0,0)),('Накладка боковая',[c(p) for p in pads],pk,sy(50)),('Лапа крепления к кожуху',legs,pk,(-90,0,0)),('Петля с окном',loops,pk,(-60,0,0)),('Болт М8 лапы',[b8.tf(t@Tr(0,0,hw+.02)) for t in TB],None,(-60,0,0)),('Шайба пружинная',[w8.tf(t@Tr(0,0,.01)) for t in TB],None,(-75,0,0)),('Гайка М8',[n8.tf(t) for t in TN],None,(-130,0,0)))
BY=(-160.,0.,160.)
fr=frame16(); exF=V(-330,0,0); F.add(37,fr,L0,ex=exF)
F.port('кожух вентилятора болты',[L0@T for T in CB],'лапы рамки на передней стенке кожуха рис. 19 (его порт «кожух отверстия спереди»), болты М8, +Z вперёд',d=9.0)
# ── 5 полотно, 6 держатель нижний, 7 гайки ──
RB=10.; rc=RB+.45; a=np.radians(np.arange(0,331,15)); arc=[(XD+rc*math.cos(t),ZD+rc*math.sin(t)) for t in a]; path=[(XD+rc,653.)]+arc; exC=V(470,0,0)
cur=ey(strip2(path,.8,0),-CW,CW); F.add(5,Part(cur,'vinyl'),L0,ex=exC)
xc=XD+rc; bar=strip2([(xc-.97,672),(xc-.97,652),(xc+.97,652),(xc+.97,672)],1.0,.0); bar=ey(bar,-CW-2,CW+2)+ey(strip2([(xc-1.6,658),(xc-1.6,646.2),(1043,646.2)],1.2,1.6),-CW+23,CW-23); st=[cyl(5,12.5,646-8.0).translate((1051,y,0)) for y in BY]
stu=[tf(fast.rod(5,.8,647.0-ZB+5.6),Tr(1051,y,647.0)@Rx(180))+cyl(8,.9,646.6).translate((1051,y,0)) for y in BY]; bar=diff(bar,stu); F.add(6,asm(('Планка',bar,'zinc'),('Шпилька приварная',stu,'zinc',(0,0,25))),L0,ex=exC); n5=F.P(7); F.add(7,n5,[L0@Tr(1051,y,ZB)@Rx(180) for y in BY],ex=exC+V(0,0,-60))
# ── барабан: 20 ось, 22 труба, 23 сальники, 27 шайбы, 25 пружина, 21/26 держатели пружины, 24 кольцо, 3 стопорные кольца ──
D_=L0@Tr(XD,0,ZD)@frame((0,0,0),(0,1,0),(1,0,0)); exD=V(250,0,0); La=HW-20.5; HT=CW+7; axis=lambda ds: exD+V(0,ds,0)
with F.sub(D_):
    ax=cyl(6,2*La,-La,c=.6); fl=lambda z0,h: box(20,20,h,(0,0,z0),a='ccl')-box(20,4.4,h+2,(0,0,z0-1),a='ccl')
    ax=ax-fl(La-9.5,10)-fl(-La-.5,10); ax=diff(ax,[tube(9,4.9,.8,s*(La-3.6)-.4) for s in(1,-1)],tube(9,5,.75,-34.4)); ax=ax-tf(cyl(2.1,20,-10),Tr(0,0,-25)@Ry(90))
    tb=tube(2*RB,2*RB-2.4,2*HT,-HT); crimp=[tf(cyl(2.4,1.0,-1.4,n=10),frame(((RB)*math.cos(q),(RB)*math.sin(q),105),(math.cos(q),math.sin(q),0))) for q in(0,2.1,4.2)]
E=lambda s: tuple(inv(D_)[:3,:3]@V(*s))
with F.sub(D_):
    F.add(20,Part(ax,'steel_bright'),ex=E(exD)); F.add(22,Part(diff(tb,tube(2*RB+2,2*RB-1.6,2.0,104)),'zinc_white'),ex=E(exD))
    ft=Part(tube(17.2,6.1,8,0,c=.5),'felt'); w6=F.P(27); hw=w6.info['h']; w6d=Part(tube(12.0,6.4,1.2,0),'zinc'); zf=HT-1.5
    F.add(23,ft,[Tr(0,0,zf-9.2),Tr(0,0,-zf+1.2)],ex=[E(exD+V(0,120,0)),E(exD+V(0,-120,0))]); w6d=F.P(27); hw=w6d.info['h']
    F.add(27,w6d,[Tr(0,0,zf-1.2),Tr(0,0,zf-9.25-hw),Tr(0,0,-zf+1.2-hw),Tr(0,0,-zf+9.25)],ex=[E(exD+V(0,d,0)) for d in(145,95,-145,-95)])
    # держатель пружины 336 закреплён в барабане (z 98…112), держатель 336-Б — штифтуется на оси (z −34…−18)
    hA=union(tube(17.4,6.3,14,98),tube(11,6.3,16,83)); hA=hA-box(2.0,3,12,(4.9,0,83),a='ccl'); F.add(21,Part(hA,'steel_dark'),ex=E(exD+V(0,60,0)))
    hB=union(tube(15.5,6.05,8,-33),tube(11,6.05,18,-26),tube(12,6.05,4,-33)); hB=hB-box(2.0,3,14,(4.9,0,-20),a='ccl'); F.add(26,Part(hB,'steel_dark'),ex=E(exD+V(0,-60,0)))
    sp=helix(13.4,2.6,int((92+16)/2.6)); sp=np.asarray(sp,float); sp[:,2]=sp[:,2]/sp[-1,2]*(108-1.4) -17.0+.7; z0,z1=sp[0,2],sp[-1,2]; sp=np.vstack([(4.4,-.86,z0),(6.0,-.86,z0),(6.6,-.6,z0),sp,(6.6,.6,z1),(6.0,.86,z1),(4.4,.86,z1)])      # концы отогнуты внутрь и сидят в прорезях держателей
    F.add(25,Part(pipe(sp,1.2,r=0,n=6),'spring'),ex=E(exD))
    F.add(24,fast.circlip_ext(6),Tr(0,0,-34.4+0),ex=E(exD+V(0,-80,0))); c1=fast.circlip_ext(6); F.add(3,c1,[Tr(0,0,La-4.0),Tr(0,0,-La+3.2)],ex=[E(exD+V(0,230,0)),E(exD+V(0,-230,0))])
# ── 15 держатель: 32 полоса, 33 скобы, 30 кронштейн, 34 трубка, 35 ось, 36 ролики, 31 шплинт ──
exH=V(-60,0,0); xs=1053.; zs1,zs0=ZD-18.,ZD-44.
strip=ey(strip2([(xs-6,zs1+.8),(xs,zs1+.8),(xs,zs0)],1.5,[0,1.5,0]),-HW+28.5,HW-28.5); F.add(32,Part(strip,'paint_black'),L0,ex=exH)
sk=ey(hull2([circ2(14,(XD,ZD+4)),rect2(12,8,0,(xs-5.5,zs0+4))]),0,2)-ey(rect2(6.1,4.5,0,(XD,ZD)),-5,5)-ey(circ2(4.5,(xs-6,zs0+7)),-5,5)
F.add(33,Part(sk,'paint_black'),[L0@Tr(0,HW-28.48,0),L0@Tr(0,-HW+26.48,0)],ex=[exH+V(0,30,0),exH+V(0,-30,0)])
xr,zr=1043.2,ZD-35.
def br30():
    """П-образный кронштейн: основание на полосе, щёки охватывают стойку рамки, загнутые кромки держат её сзади"""
    b=ext(strip2([(1034.1,21),(1034.1,30),(1051.4,30),(1051.4,-30),(1034.1,-30),(1034.1,-21)],1.5,[0,.8,1.2,1.2,.8,0]),30,ZD-48)
    side=ey(hull2([circ2(14,(xr,zr)),rect2(18,30,0,(xr,ZD-33))]),-40,40)+box(3.4,70,18,(1034.4,0,ZD-44),a='ccl'); b=b^side; tab=box(1051-1033.2,7,2,(1042.1,0,zs0-3.0),a='ccl')+box(1.5,24,8,(1051.4,0,zs0-3.0),a='ccl'); return diff(union(b,tab),tf(cyl(6.2,90,-45),frame((xr,0,zr),(0,1,0))),cyl(3.3,20,ZD-55).translate((1035.6,0,0)))
b30=br30(); F.add(30,Part(b30,'paint_black'),L0,ex=exH+V(-45,0,0))
ctube=cyl(4.9,16,0)-cyl(3.1,20,-2); F.add(34,Part(ctube,'copper'),L0@Tr(1035.6,0,zs0-1.0),ex=exH+V(-45,0,30))
R_=L0@frame((xr,-34.5,zr),(0,1,0),(1,0,0)); axr=union(cyl(6,73,0,c=.5),cyl(9,2.0,1.4)); axr=axr-tf(cyl(3.2,20,-10,n=12),Tr(0,0,68.2)@Rx(90))
F.add(35,Part(axr,'steel_bright'),R_,ex=exH+V(-45,-75,0)); rl=Part(rev([(3.05,0),(6.0,0),(6.0,3),(5.2,4),(5.2,10),(6.0,11),(6.0,14),(3.05,14)]),'steel'); F.add(36,rl,[L0@frame((xr,y,zr),(0,1,0),(1,0,0)) for y in(11,-25)],ex=[exH+V(-45,25,-25),exH+V(-45,-25,-25)])
F.add(31,fast.cotter(3.1,25,hole_l=12.5),L0@Tr(xr,33.7,zr)@Ry(90),ex=exH+V(-45,70,0))
# ═════ проводка троса. Стенка пояса передка 63.018: s — назад от неё, h — вверх вдоль неё, t — вдоль борта к борту влево; стенка дугой в плане
def wall(y,z=1443.):      # задняя грань стенки пояса — 30 мм от обвода; ниже усилителя 63.017
    p=front_pt(y,z)[0]; g=lambda dy,dz: (front_pt(y+dy,z+dz)[0]-front_pt(y-dy,z-dz)[0]); t=unit(g(4.,0.)); su=unit(np.cross(t,g(0.,25.))); su=su*(-np.sign(su[0])); return p+su*30.1,su,t,unit(np.cross(t,su))*np.sign(np.cross(t,su)[2])
def Tw(y,h=0,s=0): W,su,t,hu=wall(y); return frame(W+su*s+hu*h,hu,su)      # +X назад от стенки, +Z вверх вдоль неё, +Y вправо
hc=20.5; rg=13.5; rolW=17.; Y1=-436.; ZU=1441.; ZL=1404.
W1,su,tw,hu=wall(Y1); R1c=W1+su*28.6+hu*hc                      # центр ролика у стенки
tp_=vec(L0,(0,0,1)); P0_=pt(L0,(XP+.6,0,zs0-14)); D=P0_+tp_*((ZL-P0_[2])/tp_[2]); up_=V(0,0,1)      # трос идёт вдоль стойки рамки до нижнего ролика, дальше отвесно
e=unit((R1c-D)*[1,1,0])
for _ in range(6): de=math.atan2(e@(-su),e@tw); pS=R1c+rg*(math.cos(de)*(-su)-math.sin(de)*tw); e=unit((pS-D)*[1,1,0])
nl=np.cross(up_,e)                                            # влево поперёк троса
U=V(D[0],D[1],ZU)+e*rg; Lr=V(D[0],D[1],ZL)-e*rg
def rol(R,Rg,W,bore=6.2,hub=None,g=3.0):
    p=[(bore/2,0),(R*.62,0),(R*.62,W*.12),(R*.8,W*.12),(R*.8,0),(R,0),(R,W*.5-g*1.5),(Rg,W*.5-g*.35),(Rg,W*.5+g*.35),(R,W*.5+g*1.5),(R,W),(R*.8,W),(R*.8,W*.88),(R*.62,W*.88),(R*.62,W),(bore/2,W)]; return Part(rev(p),'nylon')
r10=rol(16,rg-1.25,rolW); pin28=F.P(18); w6=F.P(9); hw=w6.info['h']; ct=fast.cotter(2,16,hole_l=6.4); hL=pin28.info['hole']*1.3
def roller_set(row_p,pin_,T,extra,L,ex,ew):
    """палец головкой вверх (+Z рамки T — низ головки z=0), ролик под ней, ниже — кронштейн, шайба, шплинт"""
    F.add(row_p,pin_,T,ex=ex+T[:3,2]*70); F.add(9,w6,T@Tr(0,0,-extra)@Rx(180),ex=ex-T[:3,2]*(25+ew)); F.add(8,ct,T@Tr(0,0,-L+pin_.info['hole']*1.3),ex=ex-T[:3,2]*(42+ew))
def ang11(xh=28):
    """угольник 11: полка с двумя отверстиями под палец (z 0…2) и полка с двумя пазами"""
    a_=ext(poly2([(0,-45),(33,-45),(40,-38),(40,38),(33,45),(0,45)],2),2)+box(2,90,17.5,(1,0,0),a='ccl'); a_=diff(a_,[cyl(6.3,10,-3).translate((xh,y,0)) for y in(0,-26)],[tf(ext(slot2(10,6.6,0),12,-6),frame((1,y,10),(1,0,0),(0,1,0))) for y in(-25,25)]); return Part(a_,'zinc')
# второй угольник: пазами вверх — под горизонтальную полку облицовочного профиля 65.005, полка с отверстиями висит вертикально вдоль троса, к ней приварен кронштейн 20
ZW=1504.05; XW=979.; cl=(XW-D[0]+nl[0]*12.6)/e[0]; SB=V(D[0],D[1],0)+e*cl-nl*13.55; SB[2]=ZW
a11=ang11(); a11w=ang11(28.55); T11=[Tw(Y1,hc-rolW/2-2.05,.05),frame(SB,nl,(0,0,-1))]; e1,e2=V(20,30,190),V(-20,-40,310); F.add(16,a11w,T11[0],ex=e1); F.add(16,a11,T11[1],ex=e2)
sc=F.P(17); w18=F.P(39); n17=F.P(38); h18=w18.info['h']; WS=[]
for i,(T,ee) in enumerate(zip(T11,(e1,e2))):
    f=[T@Tr(2,y,10)@Ry(90) for y in(-25,25)]; su_=T[:3,0]
    if i==0:       # головка винта сзади, шайбы и гайка — внутри пояса
        F.add(17,sc,f,ex=ee+su_*45); b=[T@Tr(-x_,y,10)@Ry(-90) for x_,y in((2.8,-25),(2.45,25))]; F.add(9,w6,b,ex=ee-su_*40); F.add(39,w18,[t@Tr(0,0,hw) for t in b],ex=ee-su_*55); F.add(38,n17,[t@Tr(0,0,hw+h18) for t in b],ex=ee-su_*72)
    else:
        F.add(9,w6,f[0],ex=ee+su_*22); F.add(39,w18,[f[0]@Tr(0,0,hw),f[1]],ex=ee+su_*36); F.add(17,sc,[f[0]@Tr(0,0,hw+h18),f[1]@Tr(0,0,h18)],ex=ee+su_*52)
F.port('кронштейны роликов винты',[T11[0]@Tr(2,y,10)@Ry(90) for y in(-25,25)],'2 отверстия Ø6,6 в задней стенке пояса передка 63.018 под винты М6 кронштейна 11; +Z назад, поперёк стенки',d=6.6)
F.port('кронштейн роликов профиль винты',[T11[1]@Tr(0,y,10)@Ry(90) for y in(-25,25)],'2 отверстия М6 (приварные гайки сверху) в горизонтальной полке облицовочного профиля 65.005 под винты второго кронштейна 11; +Z вниз',d=6.0,P=1.0)
# ролик у стенки
T1=frame(R1c+hu*(rolW/2+.3),hu,su); F.add(15,r10,T1@Tr(0,0,-.3-rolW),ex=e1+hu*35); roller_set(18,pin28,T1,.3+rolW+2.1,28,e1,0)
# кронштейн 20 с двумя роликами: рамка — центр ролика U, X вдоль троса к передку, Y вверх, Z вправо
TA=frame(U,-nl,e); lq=tuple((inv(TA)@np.r_[Lr,1])[:2]); ca=cl-rg                           # ca — середина угольника 11 вдоль троса
def arm20():
    arm=hull2([circ2(18),rect2(10,14,0,(ca+14,0))]); low=hull2([circ2(18),circ2(18,lq)]); top=rect2(32,ZW-ZU-20,3,(ca+3,(ZW-ZU-20)/2-0)); hl=lambda q: q-circ2(6.3)-circ2(6.3,lq)
    A=ext(hl(arm+low+top),2.4,rolW/2+.6); B=ext(hl(arm+low),2.4,-rolW/2-3.0); web=box(46,2.4,rolW+1.3,(ca-6,-5.8,0),a='ccc')+box(2.4,6,rolW+1.3,(ca+17.8,-4,0),a='ccc'); return union(A,B,web)
F.add(41,Part(arm20(),'zinc'),TA,ex=e2+V(-60,0,-30))
for c,row in((U,0),(Lr,1)):
    T=frame(c-nl*(rolW/2+3.05),-nl,up_); ee=e2+V(-60,0,-30); F.add(15,r10,frame(c-nl*(rolW/2),nl,up_),ex=ee+V(0,45,-15)); roller_set(18,pin28,T,rolW+6.1,28,ee,45)
# ═════ 40 кронштейн, 10 ролик шторки, 11 палец 6×48 ═════
Y5=475.; h5=6.; s5=34.; Hh=36.; e5=V(-60,230,60); W5,su5,tw5,hu5=wall(Y5)
def br19():
    lug=lambda z: ext(hull2([circ2(24,(s5,0)),rect2(4,34,0,(2,0))]),2.5,z); b=union(lug(Hh/2),lug(-Hh/2-2.5),box(2.5,34,Hh+5,(1.25,0,-Hh/2-2.5),a='ccl')); return Part(diff(b,cyl(6.3,80,-40).translate((s5,0,0)),tf(cyl(10,20,-10),Tr(0,0,0)@Ry(90))),'zinc')
T5=Tw(Y5,h5,1.2); F.add(40,br19(),T5,ex=e5+su5*60); r5=diff(rev([(3.2,-17.7),(9,-17.7),(9,-8),(24,-8),(24,-3.6),(19.6,-2.2),(19.6,2.2),(24,3.6),(24,8),(9,8),(9,17.7),(3.2,17.7)]),[cyl(5,30,-15).translate((14.5*math.cos(q),14.5*math.sin(q),0)) for q in np.arange(5)*2*pi/5]); Tq=T5@Tr(s5,0,0)
F.add(10,Part(r5,'nylon'),Tq,ex=e5+su5*110); p48=F.P(11); Tp=Tq@Tr(0,0,Hh/2+2.55); F.add(11,p48,Tp,ex=e5+su5*110+hu5*60); F.add(9,w6,Tq@Tr(0,0,-Hh/2-2.55)@Rx(180),ex=e5+su5*110-hu5*50); F.add(8,ct,Tp@Tr(0,0,-48+p48.info['hole']*1.3),ex=e5+su5*110-hu5*70)
# ═════ 14 трос, 13 трубки, 12 цепочка ═════
def arc3p(c,e1_,e2_,r,a0,a1,n=9): return [c+(e1_*math.cos(t)+e2_*math.sin(t))*r for t in np.radians(np.linspace(a0,a1,n))]
el=math.degrees(math.atan2(pS[2]-ZU-rg,(pS-U)@e)); pt0=P0_
c1p=[pt0,V(D[0],D[1],ZL)]+arc3p(U,e,up_,rg,180,90+el)+arc3p(R1c,tw,-su,rg,90+math.degrees(de),90); J0=c1p[-1]; J1=J0+tw*48+V(0,0,-1.)
def keep_t(P):
    P=np.asarray(P); k=[0]+[i for i in range(1,len(P)) if np.linalg.norm(P[i]-P[i-1])>.3]; return P[k]
c1p.append(J1); ea=V(60,0,230); F.add(14,wire_rope(keep_t(c1p),2.4,r=0),ex=ea)
crimp=Part(tube(4.9,2.45,14,-7,c=.4),'copper'); dj=unit(J1-J0); F.add(13,crimp,[frame(J1-dj*3,dj),frame(pt0+tp_*3,tp_)],ex=[ea+V(0,60,30),ea+V(0,0,-40)])
C5=pt(Tq,(0,0,0)); rc5=21.2; d5=unit((C5-su5*rc5)-J1); HK=V(949.5,361.5,1413.5)      # вырез-крючок у верхнего заднего угла боковой стенки панели 65.006: звено цепочки зацепляется в нём
ae=min(np.arange(90,175,.5),key=lambda a: abs(np.cross((su5*math.sin(math.radians(a))+tw5*math.cos(math.radians(a)))*(1,1,0),unit((HK-(C5+(-su5*math.cos(math.radians(a))+tw5*math.sin(math.radians(a)))*rc5))*(1,1,0)))[2]))      # сход с ролика — по касательной к крючку
q0=arc3p(C5,-su5,tw5,rc5,0,ae,13); end=V(949.5,331.,1322.); cp=keep_t([J1+dj*4.5]+q0+list(round_path([q0[-1],HK,V(949.5,331.,1409.),end],[0,9,12,0]))[1:]); ch=chain(cp,1.6,'link'); ring=tf(torus(28,3.2,0),frame(end-V(0,0,15.5),(0,1,0),(0,0,-1)))
F.add(12,asm(('Цепочка',Part(ch.bodies)),('Кольцо',ring,'zinc',(0,0,-40))),ex=ea+V(0,60,-20))
F.skip(1,'ASM',of=[5,6,7,14,20,22]); F.skip(2,'ASM',of=[15,18]); F.skip(4,'ASM',of=[5,6,7]); F.skip(19,'ASM',of=[20,21,22,23,24,25,26,27]); F.skip(28,'ASM',of=[29,31,34,35,36]) ; F.skip(29,'ASM',of=[30,32,33])
F.view=dict(dir='148,26',ex=1.0)
F.notes+=['Рис. 20: рамка стоит перед кожухом вентилятора (рис. 19) и держится четырьмя лапами на его передней стенке; болты М8 в каталоге не названы и включены в рамку. По ширине рамка 563 мм: между шкивом промежуточной опоры и правым бортом','Рис. 20: шторка показана поднятой: барабан с держателем поднят тросом по стойке рамки, полотно смотано с пружинного барабана и закрывает вентилятор, низ полотна закреплён на рамке','Рис. 20: первый кронштейн 11 — на задней стенке подоконного пояса передка (63.018) левее привода правого стеклоочистителя, второй с кронштейном 20 — под полкой облицовочного профиля 65.005; трос между ними идёт наискось, чтобы обойти стеклоочиститель. На чертеже обе полки прикручены к продольной стенке, такой стенки в каталоге нет','Рис. 20: цепочка идёт вдоль передка к водителю через ролик 5 на поясе 63.018 (Y=475), поворачивает назад и выходит в вырез-крючок панели 65.006 у капота; звено в крючке держит шторку, кольцо висит у правой руки водителя']
F.save()
