"""Рис. 87 — зеркала: два наружных на трубчатых скобах с литыми поворотными кронштейнами и внутреннее на средней стойке."""
import sys,os; sys.path.insert(0,os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from registry import *; from rot import *; from layout import *
F=Fig(87); A=np.array; UP=port(63,'зеркало верх',F.base)[0]; DN=port(63,'зеркало низ',F.base)[0]; UB=port(63,'зеркало верх болты',F.base); LB=port(63,'зеркало низ болты',F.base)
PX,PY=812.0,1195.0; ZM=2010.0            # ось поворота скобы (вертикаль), центр зеркала по высоте — для левой стороны; место, высоты и вылет — по фото
LEG={1:(808.0,1378.0),-1:(788.0,1365.0)}                        # наружная ветвь скобы: левая, правая (X, |Y|)
ZT0,ZT1=2180.0,2226.0; ZB0,ZB1=1894.0,1940.0; HF=12.5                    # тела верхнего и нижнего кронштейнов по высоте
cylz=lambda D,z0,z1,x=PX,y=PY,**k: cyl(D,z1-z0,z0,**k).translate((x,y,0))
# ── литые кронштейны (левая сторона, в осях машины) ──
def bracket(T,z0,z1,up):
    """лапа на панели с двумя отверстиями по высоте и полое тело с вертикальной расточкой; открыто к стенке. Лапа узкая и толстая: спереди она нависает над губой уплотнителя стекла"""
    d=np.cross(T[:3,2],(1.,0,0)); T=frame(T[:3,3],T[:3,2],d*np.sign(d[2]))      # вдоль линии X=const: край уплотнителя отвесный
    a,b=(-27,z1-T[2,3]+2) if up else (z0-T[2,3]-2,27); fl=on('yz',ext(poly2([(-15,.35),(3.85,.35),(3.85,10.8),(8.0,10.8),(8.0,HF),(-15,HF)],.4),b-a,a)); s=tf(fl,T); face=lambda z,x,o: (T@A([z-T[2,3],x,o,1]))[:3]
    root=lambda w,o,m: [face(z,x,o) for z in(z0+m,z1-m) for x in w]
    body=Manifold.hull_points(np.vstack([mesh_vf(cylz(31,z0,z1,n=32))[0],A(root((-14,2.6),.6,0))])); cav=Manifold.hull_points(np.vstack([mesh_vf(cylz(20,z0+5,z1-5,y=PY-3,n=20))[0],A(root((-10.5,.2),-4,5))])); cav=cav-cylz(27,z0-1,z1+1)
    eds=[hull(*[tf(box(5,3.2,.5,at=(x,-13.2,z),a='ccc'),T) for x,z in(((a+8,2),(a+8,HF),(z0-T[2,3],2),(z0-T[2,3]+2,HF+12)) if up else ((b-8,2),(b-8,HF),(z1-T[2,3],2),(z1-T[2,3]-2,HF+12)))])]
    s=union(s,body,eds); s=diff(s,cav,cylz(16.4,z0-9,z1+9)); s=s-tf(box(400,200,60,at=(0,0,.35),a='cch'),T)-tf(on('yz',ext(poly2([(3.85,-9),(40,-9),(40,10.8),(3.85,10.8)]),300,-150)),T)                                                  # выборка над губой уплотнителя
    if up: s=union(s,box(5,7,7,at=(PX+17,PY,z1-7),a='ccl'))-cylz(16.4,z0-9,z1+9)                     # упор складывания — спереди: верхние кронштейны левый и правый зеркальны
    return diff(s,[tf(cyl(6.8,40,-20),T@Tr(d,0,0)) for d in(-16,16)],[tf(cyl(13.5,16,HF),T@Tr(d,0,0)) for d in(-16,16)])
B3=Part(bracket(UP,ZT0,ZT1,True),'cast_iron').remat('paint_black'); B2=B3.mirror('y'); B4=Part(bracket(DN,ZB0,ZB1,False),'paint_black')
# ── держатель: труба Ø22, стакан и палец сверху, палец снизу ──
def holder(LX,LY_):
    r=46; zt,zb=2302.0,1795.0; P=round_path([(PX,PY,ZT1+10),(PX,PY,zt),(LX,LY_,zt),(LX,LY_,zb),(PX,PY,zb),(PX,PY,ZB0-20)],r); t=pipe(P,22,18,r=0,n=24)
    cup=rev([(8,ZT1+.1),(12.5,ZT1+.1),(14.6,ZT1+2),(14.6,ZT1+15),(12.4,ZT1+15),(12.4,ZT1+11),(8,ZT1+9)],32).translate((PX,PY,0)); top=union(rev([(0,ZT0-2),(6.5,ZT0-2),(8,ZT0-.5),(8,ZT1+16),(0,ZT1+16)],28).translate((PX,PY,0)),fast.rod(8,1.25,41).translate((PX,PY,ZT0-42)))
    bot=rev([(0,-40),(8.9,-40),(8.9,-24),(13,-23),(13,-18),(8,-18),(8,48),(6.5,50),(0,50)],28).translate((PX,PY,ZB0)); t=t-cylz(18.1,ZT1,ZT1+17); tp=union(cup,top); return asm(('Труба',diff(t,tp,bot),'paint_black'),('Палец верхний со стаканом',tp,'paint_black',(0,0,-50)),('Палец нижний',bot,'paint_black',(0,0,60)))
H1={s:holder(*LEG[s]) for s in(1,-1)}; SP8=spring(22,2.6,20); SP5=spring(22,2.4,17.8); W38=fast.washer(di=8.6,do=23,t=2.0); N8=F.P(7)
# ── зеркало: корпус с жёлобом под трубу и карманом болта; +Z — нормаль стекла, z=0 — стекло, +Y вверх; ось трубы (0,·,−40) ──
GW,GH,ZTB,ZBL=206.0,396.0,-40.0,-18.5
def mirror13():
    out=lambda d: hull(ext(rect2(GW-2*d,GH-2*d,30-d),9,-9),ext(rect2(GW-26-2*d,GH-34-2*d,34),1,-22+d),ext(rect2(118-2*d,250-2*d,40),1,-46+d),ext(rect2(84-2*d,190-2*d,34),1,-51+d))
    o=out(0); i=out(2.4)-box(400,600,3,at=(0,0,-1.6),a='ccl'); chn=lambda e: union(tf(cyl(25+2*e,700,-350,n=28),frame((0,0,ZTB),(0,1,0))),box(25+2*e,700,60,at=(0,0,ZTB),a='cch'))
    ZF=ZBL+9.5; rnd=lambda e: hull(box(4,44+2*e,60,at=(36-e,0,ZF+e),a='lch'),cyl(44+2*e,60,ZF+e-60).translate((62,0,0)))
    vo=lambda e: union(chn(e),box(52+2*e,42+2*e,60,at=(-9,0,ZF+e),a='cch'),rnd(e)); wall=box(19,48,60,at=(26.5,0,ZF),a='cch')^o; nub=tf(cyl(12.6,13,0),frame((4.9,0,ZBL),(1,0,0)))
    s=union(diff(o,i),(vo(2.2)^o),wall-box(14,43,60,at=(26.5,0,ZBL-9),a='cch')); s=diff(union(diff(s,vo(0)),nub),tf(cyl(8.8,60,0),frame((4,0,ZBL),(1,0,0)))); s=diff(s,ext(rect2(GW-7,GH-7,27),4.4,-4.2)); rim=ext(rect2(GW+3,GH+3,31.5)-rect2(GW-13,GH-13,25),1.2,-.1)+ext(rect2(GW+3,GH+3,31.5)-rect2(GW+.1,GH+.1,30),11,-10.5)
    gl=ext(rect2(GW-8,GH-8,26.5),4,-4.15); return asm(('Корпус',diff(s,rim,gl),'plastic_black'),('Уплотнитель',diff(rim,gl),'rubber',(0,0,95)),('Зеркальный элемент',gl,'mirror',(0,0,55)),kind='mirror')
M13=mirror13(); 
def clamp12():
    """хомут: полоса 2,5 вокруг втулки, губки к стеклу, на дальней губке — приварная гайка"""
    a=np.radians(np.linspace(72,-252,30)); R=14.4; P=[(3.4,ZBL+7.5)]+[(R*math.cos(q),ZTB+R*math.sin(q)) for q in a]+[(-3.4,ZBL+7.5)]; cs=strip2(P,2.4); s=tf(ext(cs,30,-15),A([[1,0,0,0],[0,0,1,0],[0,1,0,0],[0,0,0,1.]])); X=frame((0,0,ZBL),(1,0,0)); s=diff(s,tf(cyl(8.6,40,0),X),tf(cyl(8.6,40,-40),X))
    n=tf(fast.nut(8,1.25,kind='hex',m=6).bodies[0][0],frame((-4.7,0,ZBL),(-1,0,0))); return asm(('Хомут',diff(s,n),'zinc'),('Гайка М8 приварная',n,'zinc',(-35,0,0)))
C12=clamp12(); V14=Part(tf(tube(26.2,22.1,28,-14)-box(3.2,40,60,at=(0,0,-30),a='cll'),frame((0,0,ZTB),(0,-1,0),(1,0,0)) ),'plastic_black')
B10=F.P(10); W5=F.P(11); B6=F.P(4)
AZ={1:22.0,-1:-40.0}
for s in(1,-1):
    g=lambda p: p if s>0 else p.mirror('y'); u=A([0,s,0.])
    F.add(3 if s>0 else 2,B3 if s>0 else B2,ex=(0,s*0,0)); F.add(5,B4 if s>0 else B4.mirror('y'),ex=(0,0,0)); eh=A([0,s*150,0.]); LX,LY_=LEG[s]; F.add(1,H1[s] if s>0 else H1[s].mirror('y'),ex=eh)
    ax=lambda z: Tr(PX,s*PY,z); F.add(9,SP8,ax(ZT0-.1-20),ex=eh+[0,0,-25]); F.add(8,W38,ax(ZT0-22.15),ex=eh+[0,0,-45]); F.add(7,N8,ax(ZT0-22.2)@Rx(180),ex=eh+[0,0,-60]); F.add(6,SP5,ax(ZB0-17.95),ex=eh+[0,0,45+30])
    for L in(UB,LB): F.bolt_up([q@Tr(0,0,HF+.05) for q in(L[:2] if s>0 else L[2:])],0,top=[4],ex=(0,s*12,0))
    th=math.radians(AZ[s]); n=A([-math.cos(th),-math.sin(th),0]); up=A([0,0,1.]); x=np.cross(up,n); TM=frame(A([LX,s*LY_,ZM])-n*ZTB,n,-x); x=-x; em=eh+A([40,s*230,60.])-n*60
    F.add(17,M13,TM,ex=em); F.add(12,C12,TM,ex=em-n*150+A([0,s*60,0.])); F.add(14,V14,TM,ex=em-n*150+A([0,s*60,55.])); wb=TM@frame((36.05,0,ZBL),(1,0,0)); F.add(11,W5,wb,ex=em+x*40); F.add(10,B10,wb@Tr(0,0,W5.info['h']+.02),ex=em+x*60)
# ════════ внутреннее зеркало ════════
VI=port(63,'зеркало внутреннее',F.base)[0]; VB=port(63,'зеркало внутреннее болты',F.base); TR=16.0
def tube_path(): return round_path([(0,0,3),(0,0,64),(-72,0,64)],24)                                 # в осях порта: +X порта — вправо (−Y), +Y вверх, +Z в салон; конец — к водителю
def hold24():
    pl=CrossSection.batch_hull([circ2(23,(0,34)),circ2(23,(0,-34)),circ2(56)]); hs=[(inv(VI)@q)[:3,3] for q in VB]; s=ext(pl,3.2,.1); tr_=diff(union(pipe(tube_path(),TR,12,r=0,n=20),rev([(7.9,3.3),(11,3.3),(7.9,6.4)],24)),cyl(12,20,-5)); return asm(('Труба',tr_,'paint_black',(0,0,60)),('Пластина',diff(s,tr_,cyl(12,20,-5),[rev([(0,1),(6.5,1),(6.5,-.3),(3.4,-3.3),(3.4,-12),(0,-12)],28).translate((h[0],h[1],3.3)) for h in hs]),'paint_black'))
H24=hold24(); F.add(24,H24,VI,ex=(0,0,0)); SC=F.P(23,head_='csk'); F.add(23,SC,[q@Tr(0,0,3.05) for q in VB],ex=tuple(VI[:3,2]*75))
E0=(VI@A([-54,0,64,1]))[:3]; ta=unit((VI@A([-1,0,0,0]))[:3]); tl=math.radians(9); l0=VI[:3,2]; dn=-unit(np.cross(ta,l0)); dn=dn*(-np.sign(dn[2])); ld=unit(l0*math.cos(tl)+dn*math.sin(tl)); ba=unit(np.cross(ta,ld)); ba=ba*np.sign(ba[2]); KT=frame(E0,ba,ld)      # +Z — ось болта (вверх), +X — к зеркалу, ±Y вдоль трубы
ro=TR/2+2.0; DB=24.0
V25=Part(tube(2*ro,TR+.1,30,-15)-box(40,2.6,60,at=(0,0,-30),a='lcl'),'plastic_black'); FT=KT@frame((0,0,0),(0,-1,0),(1,0,0))      # ось трубы по −Y KT
def clip22():
    """скоба: полоса 2,5×27 вокруг втулки, губки прямоугольные, параллельны (под болт)"""
    R=ro+1.35; h=5.6; a0=math.asin(h/R) if h<R else 1.0; a=np.linspace(a0,2*pi-a0,30); P=[(DB+9,h)]+[(R*math.cos(q),R*math.sin(q)) for q in a]+[(DB+9,-h)]; cs=strip2(P,2.5); s=tf(ext(cs,27,-13.5),A([[1,0,0,0],[0,0,1,0],[0,1,0,0],[0,0,0,1.]])); m=ext(rect2(60,27,1.5,(DB+9-30,0)),60,-30); return Part(diff(s^m,cyl(8.6,60,-30).translate((DB,0,0))),'zinc')
C22=clip22(); hl=5.6+1.25; WT=2.0; ze=hl+WT+.05; te=2.5; YAW=20.0
def mirror20():
    """корпус с ушками; начало — ось болта, +X к стеклу"""
    w,h,t=203.0,118.0,11.0; X0=20.0; P=A([[0,0,1,0],[1,0,0,0],[0,1,0,0],[0,0,0,1.]]); L=lambda s: tf(s,Tr(X0,0,0)@P)      # эскиз (Y,Z) → вдоль +X
    sh=diff(union(ext(rect2(w,h,17),6,5),hull(ext(rect2(w,h,17),1,5),ext(rect2(w-16,h-16,12),1,0))),hull(ext(rect2(w-3,h-3,15.5),10,5.5),ext(rect2(w-19,h-19,11),1,1.3))); rim=ext(rect2(w+3.5,h+3.5,18.5)-rect2(w-7,h-7,13.5),1.2,10.6)+ext(rect2(w+3.5,h+3.5,18.5)-rect2(w+.1,h+.1,17),8,3)
    gl=ext(rect2(w-3.6,h-3.6,15),3.2,7.3); pad=union(ext(rect2(30,46,3),1.6,-1.65),[cyl(5,1.8,-3.2,n=12).translate((x,y,0)) for x in(-10,10) for y in(-19,19)]); ears=[]
    for g in(1,-1): z0=ze if g>0 else -ze-te; e=ext(CrossSection.batch_hull([circ2(21),rect2(2,28,0,(X0-1.2,0))]),te,z0)-cyl(8.6,60,-30); ears.append(e)
    sh,rim,gl=L(sh),L(rim),L(gl); pe=union([diff(L(pad),sh)]+ears); return asm(('Корпус',diff(sh,rim,gl,pe),'plastic_grey'),('Кронштейн с ушками',pe,'zinc',(-45,0,0)),('Уплотнитель',diff(rim,gl),'rubber',(80,0,0)),('Зеркальный элемент',gl,'mirror',(45,0,0)))
M20=mirror20(); MT=KT@Tr(DB,0,0)@Rz(YAW if (KT[:3,:3]@A([math.cos(math.radians(YAW)),math.sin(math.radians(YAW)),0]))[1]>(KT[:3,0])[1] else -YAW); T1=KT@Tr(DB,0,0); mv_=ld*170+ta*60
F.add(25,V25,FT,ex=tuple(ta*70)); F.add(22,C22,KT,ex=tuple(ta*70+ld*60-ba*70)); F.add(20,M20,MT,ex=tuple(mv_)); zs=[ze+te,hl+.03,-hl-.03-WT,-ze-te-WT]
F.add(19,W38,[T1@Tr(0,0,z) for z in zs],ex=[tuple(mv_+ba*45),tuple(mv_-ld*45-ba*25),tuple(mv_-ld*45-ba*50),tuple(mv_-ba*50)]); F.add(18,F.P(18),T1@Tr(0,0,ze+te+WT+.02),ex=tuple(mv_+ba*85)); F.add(21,F.P(21),T1@Tr(0,0,-ze-te-WT-.02)@Rx(180),ex=tuple(mv_-ba*70))
F.skip(13,'ALT',of=12,note='хомут для зеркала 53205-8201020-10'); F.skip([15,16],'ALT',of=14,note='втулки под другие исполнения зеркала')
F.view=[dict(dir='-20,24',ex=1.0,only='1,2,4,5,6,7,8,9,10,11,12,14,17',crop=(.44,0,1,1),zoom='87.002*11'),dict(dir='50,24',ex=1.0,only='18,19,20,21,22,23,24,25',crop=(0,0,.44,1))]
F.notes+=['Рис. 87: зеркало построено одно из трёх взаимозаменяемых (39.8201020 / 24-8201020 / 53205-8201020-10); хомут и втулки других исполнений не дублируются','Рис. 87: место и размеры наружных зеркал — по фотографиям: скоба Z 1784…2313, вылет левой ветви 183 (|Y| 1378), правой 170 (1365), зеркало Z 1812…2208; на photo_front_left левое зеркало другого исполнения (на кронштейне у двери), его ветвь на 15 мм дальше; левое зеркало вынесено на 12 мм наружу и 8 вперёд против замера, чтобы его не задевала дверь водителя, открытая на 75°','Рис. 87: кронштейны стоят на белой полосе между уплотнителем ветрового стекла и бортом (X≈820); лапа толще чертежной (12,5 мм), чтобы головки болтов стояли над губой уплотнителя']
F.save()
