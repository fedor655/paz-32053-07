"""Рис. 26 — дистанционное управление коробкой передач: рычаг с рукояткой на шаровой опоре, соединительные муфты, гнутая тяга с вилкой, защитные колпаки.
Оси машины. Рычаг стоит у водителя сбоку капота: LEVER=(330,315) на верху подиума; отверстие под него рис. 60 берёт из порта «рычаг в полу»; конец рычага коробки — порт «рычаг» рис. 25."""
import sys,os; sys.path.insert(0,os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import core
from registry import *; from layout import *; import rot; from rot import *; from sdf import *
F=Fig(26); F.dups()
first=lambda t: t[0] if isinstance(t,list) else t
# ═══════════ размеры и рамки ═══════════
HX,HY,HZ=330.0,315.0,PODIUM_Z                                                # центр овального отверстия 130×96 в панели 24 рис. 60, верх коврика (место — LAYOUT.md, photo_dash.jpg)
K=first(port(25,'рычаг')); LEAN=5.0                                          # рычаг наклонён от капота к водителю
az=np.array([0,math.sin(math.radians(LEAN)),math.cos(math.radians(LEAN))]); A=lambda Z: np.array([HX,HY,HZ])+az*((Z-HZ)/az[2])      # точка оси рычага на высоте Z
ZB=835.0; ZM=925.0; ZT=1455.0; DB=36.0; DL=20.0                              # центр шара, муфта, верх рычага; Ø шара и рычага
B0=A(ZB); LT=lambda s: frame(B0+az*s,az,(1,0,0)); SM=(ZM-ZB)/az[2]; ST=(ZT-ZB)/az[2]
EY=44.0                                                                     # вылет проушины муфты
def coup(T,to):
    """рамка муфты (x — к точке to, z — по рычагу), центр пальца и рамка вилки тяги (x — вдоль тяги, y — ось пальца)"""
    z=T[:3,2]; c=T[:3,3]; p=c
    for _ in range(4): d=unit(np.asarray(to)-p); x=unit(d-z*(d@z)); p=c+EY*x
    y=np.cross(z,x); d=unit(np.asarray(to)-p); d=unit(d-y*(d@y)); return frame(c,z,x),p,frame(p,np.cross(d,y),d)
W1=np.array([-117.,80.,966.]); W2=np.array([-104.,220.,972.]); W3=np.array([120.,262.,962.])      # изломы тяги: S-образный гиб у коробки, проход над картером сцепления и стартером, ниже панели 24
MR,PR,VR=coup(K,W1); MF,PF,VF=coup(LT(SM),W3)
# ═══════════ рычаг ═══════════
def lev16():
    s=union(ball(DB,n=56),rev([(0,0),(9.3,0),(9.3,20),(DL/2,24),(DL/2,340),(8.4,352),(7.2,ST-22),(5,ST-22),(5,ST-2),(0,ST-2)],36)); th=fast.rod(10,1.5,20.2,c1=1).translate((0,0,ST-22)); return Part([(union(diff(s,cyl(14,30,ST-21.9)),th),'paint_black')],kind='shaft')
F.add(18,lev16(),LT(0))
F.add(19,F.P(19),LT(ST-21.8),ex=az*62)
def knob18():
    """рукоятка: шайба с накатанным ободом, на торце — схема переключения (только штрихи, как на чертеже)"""
    s=rev([(0,0),(9,0),(9.5,-6),(12,-6.5),(16,-3),(23,0),(27,4),(27.5,8),(27.5,17),(26.5,20),(22.5,22.6),(21,22.8),(20.4,22.2),(0,22.2)],72); s=diff(s,[box(2.6,2.2,20,at=(27.7,0,1),a='ccl').rotate((0,0,i*360/44)) for i in range(44)])
    q=[box(17,2,3,at=(0,y,21.2),a='ccl') for y in(-10,0,10)]+[box(2,22,3,at=(0,0,21.2),a='ccl')]; s=diff(s,q,cyl(9,14,-7)); return asm(('Рукоятка',Part([(s,'plastic_black'),(union([intersect_(b) for b in q]),'plastic_white')])),h=22)
intersect_=lambda b: b^cyl(60,.5,21.3)
F.add(20,knob18(),LT(ST-6.9),ex=az*105)
# ═══════════ кронштейн с шаровой опорой ═══════════
HB=46.0; ZP=ZB-HB; BT=Tr(B0[0],B0[1],ZP); BH=[(sx*47.5,sy*19) for sx in(1,-1) for sy in(1,-1)]
def br5():
    """кронштейн рычага: плита с четырьмя лапами, купол, шейка с канавкой под колпак, внутри шаровое гнездо"""
    pl=CrossSection.batch_hull([circ2(22,q) for q in BH]+[circ2(60)]); s=sunion(sprism(pl,9,0,r=1.2,rb=0),srev([(0,0),(40,0),(40,17),(37.5,24),(31,33),(27.5,41),(25,47),(25,58),(0,58)],r=0),*[scyl(20,12,0,r=1).mv(*q) for q in BH],k=3)
    s=s.face(Rx(180)).face(Tr(0,0,58)); s=s.cast(res=1.4,simplify=.06) if False else s
    s=s.cut(tube(80,46,5.2,46.6),rev([(0,-1),(36.4,-1),(36.4,3.2),(32.5,3.4),(32.5,15),(22.1,29),(22.1,40.6),(18.3,40.8),(18.3,HB),(0,HB)],72),ball(DB+.3,(0,0,HB),n=64),rev([(0,40),(13.9,40),(13.9,52.5),(16.8,58.1),(0,58.1)],48)).drill([(x,y,12) for x,y in BH],9)
    return s.cast(res=1.5,simplify=.06)
b5=br5(); F.add(7,Part([(b5,'cast_iron')],low=[(b5.simplify(.8),'cast_iron')]),BT,ex=(0,0,-70))
F.bolt_up([BT@Tr(x,y,12) for x,y in BH],top=[8,9],ex=(0,0,-20))
op=diff(rev([(14.6,29.6),(21.8,29.6),(21.8,40),(14.6,40)],64,),ball(DB+.1,(0,0,HB),n=64)); F.add(6,Part(op,'steel'),BT,ex=(0,0,-135))
F.add(5,spring(57,3.6,26.7,3.2,ends='closed',D2=42.5),BT@Tr(0,0,2.85),ex=(0,0,-185)); F.add(4,Part(diff(cyl(71.6,2.6,c=.3),cyl(9,5,-1)),'zinc'),BT@Tr(0,0,.12),ex=(0,0,-232))
cap8=union(rev_sheet([(23.6,49.2),(27.2,48.2),(28.4,51),(28.2,58),(33.5,62),(36.6,69),(36.2,77),(31.5,85),(23.5,89.5),(18.5,88.5),(17,84.8),(14.6,84.8),(13.6,90),(11.5,91)],2.4,1.8,64),tube(24.6,DL-.1,6,86.6,c=.7)); cap8=diff(cap8,cyl(50.2,6.4,51.7)); cap8=cap8.warp(lambda v:(v[0],v[1]+math.tan(math.radians(LEAN))*(v[2]-HB)*min(1,max(0,(v[2]-60)/24)),v[2])); F.add(10,Part(cap8,'rubber'),BT,ex=(0,0,-14))
# ═══════════ соединительные муфты ═══════════
def muf():
    """муфта: ступица на рычаге, разрезные ушки со стяжным болтом (−x), проушина под палец (+x)"""
    yc=lambda D,x,L: tf(scyl(D,L,-L/2,r=1.2),frame((x,0,0),(0,1,0),(0,0,1)))
    s=sunion(scyl(36,22,-11,r=1.5),yc(22,EY,14),sbox(EY,14,20,2,at=(EY/2,0,0),a='ccc'),yc(20,-21.5,22),sbox(22,22,19,2,at=(-11,0,0),a='ccc'),k=4)
    s=s.face(11).face(Tr(0,0,-11)@Rx(180)).face(frame((EY+6,7,0),(0,1,0)),D=48).face(frame((EY+6,-7,0),(0,-1,0)),D=48).cut(cyl(DL+.06,40,-20),box(44,3,40,at=(-22,0,-20),a='ccl'))
    return s.drill(frame((EY,20,0),(0,1,0)),10.2).drill([frame((-21.5,11,0),(0,1,0))],10.6,cb=(20,.0)).face(frame((-21.5,11,0),(0,1,0)),D=30).face(frame((-21.5,-11,0),(0,-1,0)),D=30).cast(res=1.3,simplify=.06)
mf=Part([(muf(),'forged')]); XE=[(-1,0),(1,0)]
def ex_(T,v): return T[:3,:3]@np.asarray(v,float)
eT=np.array([-60.,95.,-40.]); dF,dR=np.array([0.,0,0]),eT+ex_(VR,(-150,0,12))
F.add(12,mf,[MF,MR],ex=[dF,dR])
for T,e in((MF,dF),(MR,dR)):
    sg=1 if (T[:3,1]@np.array([.8,.6,0]))>0 else -1; Q=T@frame((-21.5,sg*11,0),(0,sg,0)); F.bolt_up(Q,22,top=[11],bottom=[13,14],ex=e)
# ═══════════ тяга и вилка ═══════════
def cheeks(x1):
    """П-образная вилка: щёки y ±7,5…18, скругление вокруг пальца, перемычка к x1"""
    o=CrossSection.batch_hull([circ2(25),rect2(8,25,2,(18,0))]); s=tf(bevel(o,36,c=1.2,cb=1.2),frame((0,18,0),(0,-1,0),(1,0,0))); return diff(union(s,box(x1-14,36,25,at=((x1+14)/2,0,0),a='ccc')^box(200,34.6,25,a='ccc')),box(60,15,60,at=(-15.5,0,0),a='ccc'),tf(cyl(10.2,60,-30),frame((0,0,0),(0,1,0))))
def rod1():
    """тяга в осях машины: приварная вилка у рычага, труба Ø30 с гибами, у коробки — хвостовик Ø20 под зажим вилки поз. 22"""
    e0=pt(VF,(28,0,0)); dr=VR[:3,0]; e1=pt(VR,(90,0,0)); P=round_path([e0,W3,W2,W1,e1],[0,90,62,60,0]); s=pipe(P,30,n=36); t=tf(rev([(0,20),(9.2,20),(DL/2,20.8),(DL/2,82),(12.2,84),(12.2,87),(15,89.95),(0,89.95)],36),frame(VR[:3,3],dr)); f=tf(union(cheeks(24),cyl(30,8).transform(frame((20,0,0),(1,0,0))[:3,:4]),torus(31,5).transform(frame((24.4,0,0),(1,0,0))[:3,:4])),VF); return asm(('Труба',s,'paint_black'),('Вилка',f,'paint_black',tuple(VF[:3,0]*-60)),('Хвостовик',t,'paint_black',tuple(-dr*60)),kind='shaft')
F.add(3,rod1(),ex=eT)
SX=(37.,60.); ZH=45.45
def fork22():
    """вилка тяги: щёки под палец, разрезная втулка Ø20 с двумя стяжными болтами М10×40 над тягой"""
    s=sunion(*[sbox(26,10.4,25,1.5,at=(6,q*12.7,0),a='ccc') for q in(1,-1)],*[tf(scyl(25,10.4,-5.2,r=1.2),frame((0,q*12.7,0),(0,1,0))) for q in(1,-1)],sbox(12,36,25,2,at=(19,0,0),a='ccc'),tf(scyl(35,49,0,r=1.5),frame((23,0,0),(1,0,0))),sbox(49,28,34,2.5,at=(47.5,0,9),a='ccc'),k=2.5)
    s=s.face(frame((72,0,0),(1,0,0))).cut(box(60,15,70,at=(-15.8,0,0),a='ccc'),tf(cyl(DL+.12,60,n=36),frame((19,0,0),(1,0,0))),box(70,3.4,40,at=(56,0,0),a='ccl')).drill(frame((0,30,0),(0,1,0)),10.2).drill([frame((x,14,17.0),(0,1,0)) for x in SX],10.8)
    return s.face(frame((48,14,17),(0,1,0)),D=60).face(frame((48,-14,17),(0,-1,0)),D=60).cast(res=1.4,simplify=.06)
eV=eT+ex_(VR,(-62,0,4)); F.add(24,Part([(fork22(),'forged')]),VR,ex=eV)
sg=1 if (VR[:3,1]@np.array([.8,.6,0]))>0 else -1
F.bolt_up([VR@frame((x,sg*14,17.0),(0,sg,0)) for x in SX],28,top=[25],bottom=[(13,F.P(13)),(14,F.P(14))],ex=eV)
# ═══════════ пальцы, шайбы, шплинты ═══════════
pn=fast.clevis(10,50,hole=3.5); ck=fast.cotter(3.2,20,hole_l=10)
for V,e in((VF,eT),(VR,eV)):
    s=1 if (V[:3,1]@np.array([.8,.6,0]))>0 else -1; T=V@frame((0,s*18.05,0),(0,s,0),(1,0,0)); n=V[:3,1]*s
    F.add(23,pn,T,ex=e+n*60); F.add(22,F.P(22),T@Tr(0,0,-36.1)@Rx(180),ex=e-n*28); F.add(21,ck,T@Tr(-5.1,0,-ZH)@Rx(90),ex=e-n*52)
# ═══════════ чехол в полу и кольцо ═══════════
SA,SB_=80.0,63.0
def boot13():
    """защитный колпак: овальный фланец на полу, вертикальный борт, складки и воротник вокруг рычага"""
    n=72; ph=np.linspace(0,2*np.pi,n,endpoint=False); m2=60.; pr=[(m2,1.5),(.80*m2,1.5),(.785*m2,24),(.72*m2,29),(.635*m2,26),(.60*m2,11),(.52*m2,7.5),(.455*m2,9),(.40*m2,17),(.33*m2,14),(.27*m2,4.5),(.13*m2,3.5),(.05*m2,7),(0,7.2)]
    Q=np.array(round_path2(pr,3.0)); d=np.diff(Q,axis=0); keep=np.r_[True,np.hypot(*d.T)>.15]; Q=Q[keep]; t=np.gradient(Q,axis=0); t/=np.hypot(*t.T)[:,None]; N=np.stack([-t[:,1],t[:,0]],1)
    c0=B0+az*((HZ+7-ZB)/az[2])
    def g(o):
        G=[]
        for (q,zz) in Q+N*o:
            u=q/m2; a_,b_=10.6+(SA-10.6)*u,10.6+(SB_-10.6)*u; w=min(1,max(0,1-u/.78)); G.append(np.stack([HX+a_*np.cos(ph),HY+(c0[1]-HY)*w+b_*np.sin(ph),np.full(n,HZ+zz)],1))
        return np.array(G)
    m=core.skin2(g(1.25),g(-1.25),closed_v=True); m=m if m.volume()>0 else core.skin2(g(-1.25),g(1.25),closed_v=True)
    m=union(m,tf(tube(26,DL-.1,11,-5,c=.8),frame(c0,az))); return Part([(diff(m,tf(cyl(DL-.12,80,-40),frame(c0,az)),[cyl(6.4,20,-10).translate((x,y,HZ)) for x,y in SC]),'rubber')])
SC=[(HX+(SA-6.2)*math.cos(math.radians(a)),HY+(SB_-6.2)*math.sin(math.radians(a))) for a in(40,140,220,320)]
el=lambda a,b: CrossSection([[(a*math.cos(t),b*math.sin(t)) for t in np.linspace(0,2*np.pi,96,endpoint=False)]])
F.add(15,boot13(),ex=(0,0,46))
rg=union(ext(el(SA+.4,SB_+.4)-el(SA-11.6,SB_-8.4),1.6),ext(el(SA+1.8,SB_+1.8)-el(SA+.2,SB_+.2),4.4,-2.8)); F.add(16,Part([(diff(rg,[cyl(6.6,20,-10).translate((x-HX,y-HY,0)) for x,y in SC]),'steel_dark')]),Tr(HX,HY,HZ+2.85),ex=(0,0,92))
F.add(17,F.P(17),[Tr(x,y,HZ+4.5) for x,y in SC],ex=(0,0,140))
# ═══════════ опорная площадка (в каталоге отдельной строкой не показана) ═══════════
def shelf():
    """принятая опора кронштейна поз. 5: гнутый лист 4 мм с косынками и четырьмя приварными гайками М8, приварен к внутренней грани стенки левого лонжерона подрамника (порт рис. 1 «подрамник стенка»)"""
    W=port(1,'подрамник стенка')[0]; y0,y1,x0,x1=B0[1]-32,float(W[1,3])-.05,HX-62,HX+62; zw=lambda x: float(W[2,3])-(x-float(W[0,3]))*math.tan(math.radians(7.3))-11.; zl=zw(x0); s=union(box(x1-x0,y1-y0,4,at=(HX,(y0+y1)/2,ZP-4),a='ccl'),tf(ext(poly2([(x0,ZP),(x0,zw(x0)),(x1,zw(x1)),(x1,ZP)]),4),frame((0,y1,0),(0,-1,0),(1,0,0))),box(x1-x0,4,16,at=(HX,y0+2,ZP-16),a='ccl'))
    gs=[tf(ext(poly2([(y1-1,ZP-1),(y0+2,ZP-1),(y0+2,ZP-15),(y1-1,zl+8)]),4),frame((x,0,0),(1,0,0),(0,1,0))) for x in(x0,x1-4)]
    gs=[g-s for g in gs]; s=diff(s,[cyl(9,10,ZP-8).translate((B0[0]+x,B0[1]+y,0)) for x,y in BH],cyl(30,20,ZP-10).translate((B0[0],B0[1],0))); nt=fast.nut(8); return asm(('Площадка',s,'paint_frame'),('Косынка',gs,'paint_frame',lambda c:(70 if c[0]>HX else -70,0,-30)),('Гайка приварная',nt,None,(0,0,-45),[Tr(B0[0]+x,B0[1]+y,ZP-4)@Rx(180) for x,y in BH]),kind='bracket')
F.add(1,shelf(),ex=(0,0,-320))
F.skip(2,'ASM',of=[3,24,25,13,14])
F.port('рычаг в полу',Tr(HX,HY,HZ),'центр овального отверстия 130 (по X) × 96 (по Y) в панели над КПП и коврике под рычаг и колпак поз. 13; плоскость — верх коврика, +Z вверх; вокруг — 4 отверстия под винты М6 (порт «колпак болты»)',L=130,W=96)
F.port('колпак болты',[Tr(x,y,HZ) for x,y in SC],'отверстия Ø6,5 под винты М6×18 кольца колпака',d=6.5)
F.port('рукоятка',LT(ST+15.3),'верх рукоятки рычага переключения передач, +Z по рычагу',D=55); F.port('кронштейн рычага',BT@Rx(180),'+Z вниз, к площадке: низ плиты кронштейна поз. 5: четыре отверстия Ø9 (95 × 38 мм) под болты М8; ей нужна площадка у подрамника — здесь принята приварная (строка 1)',d=9)
F.port('кронштейн рычага болты',[BT@Tr(x,y,0) for x,y in BH],'М8, снизу гайки площадки',d=8,P=1.25)
F.view=dict(dir='48,30',ex=1.0,only=','.join(str(i) for i in range(3,26)))
F.notes+=['Рис. 26: на чём стоит кронштейн рычага (поз. 5), в каталоге не показано; принята приварная площадка 4 мм с косынками и гайками М8 на внутренней грани стенки левого лонжерона подрамника (рис. 1) — её тело записано в строку «Рычаг … в сборе» (26.001), остальные детали узла — по своим строкам','Рис. 26: рычаг стоит в точке X=330, Y=315 (у водителя, сбоку капота) и наклонён на 5° к водителю; трасса тяги проложена над картером сцепления под панелью над КПП, гибы — по характеру чертежа (S-образный у коробки, слабый у рычага)','Рис. 26: на торце рукоятки выполнены только штрихи схемы, как на чертеже, без цифр']
F.save()
