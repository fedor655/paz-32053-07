"""Рис. 73 — люк задка: крышка (наружный лист с углублением под номер, внутренний поддон), петли, облицовка фонарей номера, замок с упором, крышки лючков, уплотнитель.
Чертится плоско в проекции кормы (x=Y, y=Z, z — наружу) и кладётся на поверхность кузова; проём, петли, упор и фонари номера — по портам рис. 72."""
import sys,os; sys.path.insert(0,os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from registry import *; from layout import *; from rot import spring; from sheet import *; import sheet as SH
F=Fig(73); A=np.array
yz0,yz1,hz0,hz1,hr=OPEN['lid_r'][1:6]; PO=ports(72); NP=PO['номерной знак']; RP={k:NP[k] for k in('top','sh','bot','D','d0','w1','w2','w3','lz','ly')}
def smp(p,e=.07):
    if isinstance(p,Manifold): return p.simplify(e)
    p.bodies=[(b.simplify(e),m) for b,m in p.bodies]; return p
RR=lambda p,tol=.3: smp(on_body(p,'yz',-1,0,tol))
def rf(y,z,off=0.0,x=(0,-1,0)): p,n=rear_pt(y,z,off); return frame(p,n,x)               # +Z наружу, +Y вверх
def ri(y,z,off=0.0): p,n=rear_pt(y,z,off); return frame(p,-n,(0,1,0))                     # +Z в салон, +Y вверх, +X влево
def ring(cs,h,z,t,out=False): o=cs.offset(t,JoinType.Round,2,32) if out else cs; i=cs if out else cs.offset(-t,JoinType.Round,2,32); return ext(o-i,h,z)
def C_(p): p=[(float(a),float(b)) for a,b in p]; return CrossSection([p if SH._area(A(p))>0 else p[::-1]],FillRule.NonZero)
def csk(k):
    """винт с потайной головкой по строке k: крестовой шлиц прорезан заново (в fast.bolt его заполняет стержень)"""
    p=F.P(k,head_='csk'); d=p.info['d']; dk=1.88*d; h=(dk-d)/2*.85; c=cyl(dk*.8,h+.1,-h); tool=c-fast._drive(c,'ph',dk*.52,0,h); q=p.tf(np.eye(4)); q.bodies=[(b-tool,m) for b,m in q.bodies]; return q
T1=1.0; PZ=-28.0; PT=1.2                                                 # наружный лист; поддон: наружная грань и толщина
_L=PO['люк']; HY,HZ,HL=_L['HY'],_L['HZ'],_L['HL']; Hy=[s*HY+d for s in(-1,1) for d in(-16,16)]             # болты петель: на кузове (HZ) и на крышке (HL)
LY,LZ=-20.0,934.0                                                        # ось замка
# ════════ крышка в сборе ════════
OUT=C_(fillet2([(-yz1+1.6,873),(yz1-1.6,873),(yz1-1.6,hz1-1.6),(-yz1+1.6,hz1-1.6)],[6,6,3.5,3.5]))      # верхние углы почти прямые, как на чертеже и фотографии
w1,w2,w3=RP['w1']/2,RP['w2']/2,RP['w3']/2
REC=C_(fillet2([(-w1,RP['bot']),(w1,RP['bot']),(w1,RP['sh']),(w2,RP['sh']),(w3,RP['top']),(-w3,RP['top']),(-w2,RP['sh']),(-w1,RP['sh'])],[26,26,20,12,16,16,12,20]))
_t=A([0,RP['D']/(RP['top']-RP['bot']),1.0]); _t/=np.linalg.norm(_t); fl=lambda dz: (tuple(_t),float(_t@A([0,RP['bot'],-RP['d0']+dz])))          # плоскость дна: у номера мелко, у фонарей глубоко
def recess(cs,dz,ztop):
    """объём углубления: стенки с уклоном, дно — наклонная плоскость"""
    b=contour_body(cs,[(-13,-20),(0,0)]); b=union(b,ext(cs,ztop+.02,-.02)) if ztop>0 else b; n,o=fl(dz); return b.trim_by_plane(n,o)
DZ=RP['top']-1270.0; RO=[(88,1229+DZ,14),(36,1229+DZ,14)]                                           # отверстия под провода фонарей номера (с втулками)
BOSS=[(-237,RP['sh']-74),(237,RP['sh']-74)]                                            # резьбовые втулки под номерной знак — две, как на чертеже
TR7=[(x,z+DZ) for x,z in((-130,1281),(0,1281),(130,1281),(-173,1248),(173,1248),(-167,1214),(167,1214))]        # винты облицовки: три в выемках сверху, по одному в торцах, два снизу у углов
FD=lambda y: -RP['d0']-RP['D']*(y-RP['bot'])/(RP['top']-RP['bot'])       # глубина дна углубления
def skin_():
    s=diff(ext(OUT,T1,-T1),ext(REC,9,-6)); r=diff(recess(REC.offset(1.1,JoinType.Round,2,24),-1.0,0),recess(REC,0.0,5)); s=union(s,r,ring(OUT,8.5,-9,T1))
    H=[cyl(7,20,-10).translate((y,HL,0)) for y in Hy]+[cyl(15,20,-10).translate((LY,LZ,0)),ext(slot2(12,4,90),20,-10).translate((LY,LZ+21,0))]+[cyl(3.3,20,-10).translate((x,y,0)) for x,y in TR7]+[cyl(d,60,-30).translate((x,y,0)) for x,y,d in RO]+[cyl(9,40,-30).translate((x,y,0)) for x,y in BOSS]
    return diff(s,H+[cyl(4.2,40,-30).translate((sg*RP['ly']+d,RP['lz'],0)) for sg in(1,-1) for d in(47,-47)])
PW,PH=yz1-34.0,hz1-31.0; P0=C_(fillet2([(-PW,899.5),(PW,899.5),(PW,PH),(-PW,PH)],[22,22,12,12]))
CV=[1310.0,1040.0]                                                       # высоты двух лючков поддона
LS4=[(-26,15),(26,15),(-26,-25),(26,-25)]                                # винты замка от его оси
def pan():
    s=press(ext(P0,PT,PZ-PT),[bead_line(sg*x,952,sg*x,PH-53,22,5,s=4.6) for sg in(1,-1) for x in(PW-134,PW-66)],PT,PZ-PT); s=union(s,ring(P0,27.0,PZ-PT+.05,PT),ring(P0.offset(-PT),1.1,-2.15,8.5+PT,True))
    H=[ext(rect2(168,46,8,(0,z)),20,-40) for z in CV]+[cyl(6.6,20,-40).translate((x,z,0)) for z in CV for x in(-90,90)]+[cyl(17,20,-40).translate((LY,LZ,0))]+[cyl(14,20,-40).translate((x,y,0)) for x,y,d in RO]+[cyl(6.6,20,-40).translate((LY-x,LZ+y,0)) for x,y in LS4]; return diff(s,H)
wn=fast.nut(6,kind='weld').proxy; nut_h=[tf(wn,rf(y,HL,1.05+2)@Rx(180)) for y in Hy]; nuts=[tf(wn,rf(x,z,-PZ)) for z in CV for x in(-90,90)]+[tf(wn,rf(LY-x,LZ+y,-PZ)) for x,y in LS4]
rein=[RR(plate(C_(fillet2([(sg*HY-34,HL-20),(sg*HY+34,HL-20),(sg*HY+34,HL+6),(sg*HY-34,HL+6)],5)),t=2,holes=[(sg*HY+d,HL,7) for d in(-16,16)]).bodies[0][0].translate((0,0,-3.05))) for sg in(1,-1)]          # усилители под петли
bs=diff(union(cyl(12.5,.9,0),cyl(8.8,9,-9)),cyl(5.3,20,-11),cyl(5.3,.7,.3,6.4)); _tilt=-math.degrees(math.asin(_t[1]))
boss=[tf(bs,rf(x,y,-FD(y))@Rx(_tilt)) for x,y in BOSS]; grom=[tf(rev([(4.5,-3.2),(8.6,-3.2),(8.6,-1.1),(6.9,-1.1),(6.9,.05),(8.6,.05),(8.6,1.3),(4.5,1.3)]),rf(x,y,-FD(y))@Rx(_tilt)) for x,y,d in RO]
grp=[tf(rev([(4.5,-PT-1.3),(8.6,-PT-1.3),(8.6,-PT-.13),(6.5,-PT-.13),(6.5,.32),(8.6,.32),(8.6,1.5),(4.5,1.5)]),rf(x,y,-PZ)) for x,y,d in RO]                      # втулки проводов в панели, против втулок в нише
lid_=asm(('Лист наружный',RR(skin_()),'paint_body',(-45,0,0)),('Панель внутренняя',RR(pan()),'panel_int',(75,0,0)),('Усилитель петли',rein,'paint_frame'),('Гайка усилителя М6',nut_h,'zinc',(25,0,0)),
         ('Гайка панели М6',nuts,'zinc',(35,0,0)),('Втулка крепления номера',boss,'zinc',(-85,0,0)),('Втулка проводов',grom,'rubber',(-85,0,0)),('Втулка панели',grp,'rubber',(115,0,0)))
F.add(5,lid_)
# ════════ уплотнитель крышки: Д-образный, приклеен к изнанке листа по периметру ════════
SC=[(-yz1+8.8,-hz1+9.0),(yz1-8.8,-hz1+9.0),(yz1-8.8,-884.0),(-yz1+8.8,-884.0)]           # контур в зеркальных (перевёрнутых) осях
F.add(14,RR(seal_frame(C_(fillet2(SC,[14,14,8,8])),'D',w=10.5,h=11.8).tf(Tr(0,0,-1.05)@Rx(180)),.4),ex=(330,0,0))
# ════════ петли ════════
AZ,XH=21.0,(-12.0,-9.0,30.0,48.0)                                        # ось петли над листом кузова; кожух по X: левая щека (снаружи, внутри), конец лица, край правого отворота
YZ=lambda cs,x0,x1: ext(cs,x1-x0).transform(np.array([[0,0,1,x0],[1,0,0,0],[0,1,0,0]],float))      # эскиз (y,z), толщина вдоль оси петли
AX=lambda x=0.0: frame((x,0,AZ),(1,0,0),(0,1,0))
def hinge_(sy):
    """наружная накладная петля: x — вправо по корме (строго вдоль оси обеих петель), y вверх, z наружу; ось вынесена на AZ от листа.
    Крыло кузова — пластина с двумя завитыми ушками, крыло крышки — пластина с кожухом-скобой (вертикальные гибы, правый край отогнут), щека кожуха входит между ушками. sy — сторона кузова: пластины довёрнуты по его изгибу"""
    TQ=inv(TH[sy])@TS[sy]; lf=lambda y0,y1: tf(ext(C_(fillet2([(-29,y0),(29,y0),(29,y1),(-29,y1)],[5,5,5,5])),3.0),TQ)
    a=np.radians(np.arange(150,-151,-15.)); st=strip2([(26,1.5),(5.5,1.5),(5.5,AZ-1)],3.0,3.2); K=lambda x0,x1: union(YZ(st,x0,x1),tf(tube(14,7.1,x1-x0),AX(x0)))
    up=union(lf(19.5,47.5),union(K(-27.5,XH[0]-.8),K(XH[1]+.8,24.0))-tf(box(80,20,9,at=(0,17.5,2.98),a='cll'),TQ)); up=diff(up,tf(cyl(7.2,90,-40),AX()),[tf(cyl(6.8,9,-2).translate((x,33.5,0)),TQ) for x in(-16,16)])
    ck=C_(fillet2([(-32,1.5),(-20,1.5),(-5,6.5),(6,10.5),(14.5,17),(14.5,34.5),(-28,34.5),(-32,29)],[1,3,6,6,3,1,1,3])); lx,ex_=XH[2],XH[3]
    sec=strip2([(XH[0]+1.5,20),(XH[0]+1.5,33),(lx,33),(ex_,33-(ex_-lx)*.72)],3.0,4.0); hood=ext(sec,42.5).transform(np.array([[1,0,0,0],[0,0,1,-28],[0,1,0,0]],float))
    lip=[box(9,9,30,at=(ex_+3,y,8),a='hcl')-cyl(12,40,5).translate((ex_-5.2,y-s*6,0)) for y,s in((14.5,1),(-28,-1))]            # скругления углов отворота
    lo=union(lf(-56,-18),diff(hood,[l^box(9,12,60,at=(ex_+3.4,y,0),a='hcl') for l,y in zip(lip,(14.5,-28))]),YZ(ck,XH[0],XH[1]),ext(C_([(XH[1]-.1,2.9),(XH[1]+2,2.9),(XH[1]-.1,5)]),12).transform(np.array([[1,0,0,0],[0,0,1,-31.5],[0,1,0,0]],float))); lo=diff(lo,tf(cyl(7.2,90,-40),AX()),[tf(cyl(6.8,9,-2).translate((x,-39.5,0)),TQ) for x in(-16,16)])
    up,lo=[b.trim_by_plane(tuple(TQ[:3,2]),float(TQ[:3,2]@TQ[:3,3])) for b in(up,lo)]                          # низ — вровень с листом
    pin=tf(union(cyl(7,78.4,-29.2,c=.6),rev([(0,-32.2),(3.6,-32.0),(5.6,-30.6),(5.6,-29.2),(0,-29.2)])),AX()); wsh=[tf(tube(12,7.2,1.5,z),AX()) for z in(-29.1,24.1)]
    return asm(('Крыло кузова',up,'paint_body',(0,45,0)),('Крыло крышки',lo,'paint_body',(0,-45,0)),('Ось',pin,'steel',(-105,0,0)),('Шайба',wsh,'zinc',lambda c:((-40 if c[0]<0 else 45),0,0)),kind='hinge')
eh=(-30,0,118); TS={sg:rf(sg*HY,hz1-.5,-.18) for sg in(1,-1)}; TH={}
for sg in(1,-1): n_=TS[sg][:3,2]*[1,0,1]; TH[sg]=frame(TS[sg][:3,3],unit(n_),(0,-1,0))                       # оси обеих петель — на одной прямой вдоль Y
for row_,sg in((1,-1),(2,1)): F.add(row_,hinge_(sg),TH[sg],ex=eh)
TX=TH[1]@AX(); TX=frame((TX[0,3],0,TX[2,3]),(0,1,0),(1,0,0)); F.port('люк ось',TX,'ось вращения крышки люка (+Z влево, вдоль обеих петель): открывание — поворот на +0…100° вокруг +Z; вместе с крышкой идут строки 5…10, 14…17, крылья крышки петель 1 и 2 с нижними болтами 3, 4, фонари номера 51.070, 51.071 и провода 55.015',hi=100)
b25,sw=F.P(4),F.P(3)
for sg in(1,-1):
    for d in(-16,16):
        for z,k in((33.5,0),(-39.5,1)): T=TS[sg]@Tr(d,z,3.02); F.add(3,sw,T,ex=A(eh)+A([-60-20*k,0,-70])); F.add(4,b25,T@Tr(0,0,sw.info['h']),ex=A(eh)+A([-92-20*k,0,-70]))
# ════════ облицовка фонарей номера ════════
Y0,Y1,ZM=1207.0+DZ,1288.0+DZ,42.0
def trim6():
    """литая облицовка: четверть овала с торцами; винты — в выемках тела (как на чертеже: вырезы на верхней кромке и в торцах), снизу два окна для света"""
    a=np.linspace(0,pi/2,17); prof=lambda e: [(Y0+e+(Y1-Y0-2*e)*math.cos(t),(ZM-e)*math.sin(t)) for t in a]
    o=C_(prof(0)+[(Y0,0)]); i=C_(prof(1.6)+[(Y0+1.6,-1)]+[(Y1-1.6,-1)]); yz=lambda cs,x0,x1: ext(cs,x1-x0).transform(np.array([[0,0,1,x0],[1,0,0,0],[0,1,0,0]],float)); O=yz(o,-180,180); s=diff(O,yz(i,-178.4,178.4))
    pk=lambda e: [ext(rect2(11+2*e,24+2*e,5.4+e,(x,TR7[0][1]+6.5)),60) for x in(-130,0,130)]+[ext(rect2(26+2*e,12+2*e,4+e,(sg*179.5,1248+DZ)),16+e) for sg in(1,-1)]+[ext(rect2(12+2*e,26+2*e,4+e,(sg*167,1206.5+DZ)),16+e) for sg in(1,-1)]
    s=diff(union(s,[b^O for b in pk(1.4)],box(1.3,60,42,at=(0,Y0+1,.2),a='cll')^O),[b.translate((0,0,1.3)) for b in pk(0)],[box(100,9,31,at=(sg*RP['ly'],Y0,4.5),a='ccl') for sg in(1,-1)],[cyl(4.4,20,-9).translate((x,y,0)) for x,y in TR7])
    return s
F.add(6,P6:=Part(RR(trim6().translate((0,0,.05))),'paint_black'),ex=(-60,0,95)); F.add(7,F.P(7),[rf(x,y,-1.4) for x,y in TR7],ex=(-115,0,95))
# ════════ замок ════════
TL=ri(LY,LZ,-PZ+PT+.28)                                                  # привалочная плоскость замка на поддоне: +Z в салон, +X влево, +Y вверх
def lock_():
    """внутренний замок: основание, коробка, засов с пружиной, поводок с квадратом, крышка с движком"""
    base=diff(ext(rect2(64,52,5,(0,-5)),1.5),[cyl(6.6,9,-2).translate((x,y,0)) for x,y in LS4],cyl(16,9,-2)); b0=rect2(40,50,4,(0,-5)); wall=diff(ext(b0-b0.offset(-1.3),9.6,1.4),box(24.6,20,6.9,at=(0,-30,1.45),a='ccl'))
    cover=diff(ext(b0,1.3,11),cyl(12.2,5,9),ext(slot2(18,6.2,90,(0,-19)),6,9)); bolt=ext(C_([(-12,0),(12,0),(12,-54),(9,-61.6),(-9,-61.6),(-12,-54)])-rect2(16.4,17,1,(0,0))-rect2(9,6.4,.6,(-10.5,-5.0)),6.6,1.6); bolt=diff(bolt,tf(box(40,20,8,at=(0,0,0),a='ccl'),Tr(0,-61.6,5.6)@Rx(30)))
    hub=diff(union(cyl(15.6,10.9,.4),cyl(11.8,12.9,.4),ext(C_([(-3,2),(-13.5,-3),(-13.5,-7),(-3,-7)])^circ2(30),5.8,2.0)),ext(rect2(8.1,8.1,.4),20,-2))      # поводок поднимает засов за вырез
    kn=union(cyl(5.8,5.6,8.1).translate((0,-19,0)),rev([(0,12.6),(5,12.6),(6,13.6),(6,17),(5,18.2),(0,18.4)]).translate((0,-19,0))); 
    pl=[tf(spring(6.0,.9,18.4,6).bodies[0][0],Tr(x,.1,5.0)@Rx(-90)) for x in(-9.0,9.0)]
    return asm(('Корпус',union(base,wall),'zinc_white'),('Крышка',cover,'zinc_white',(0,0,60)),('Засов',bolt,'steel',(0,-30,16)),('Поводок',hub,'steel_dark',(0,0,38)),('Движок',kn,'steel_dark',(0,0,85)),('Пружина засова',[x.simplify(.06) for x in pl],'spring',(0,45,16)),kind='lock')
el=A([-40,0,-150]); F.add(10,lock_(),TL,ex=el); F.add(17,F.P(17),[TL@Tr(x,y,1.5) for x,y in LS4],ex=[el+A([70,0,(26 if y>0 else -26)]) for x,y in LS4])
# накладка с откидной шторкой и шайба
TE=rf(LY,LZ)
def esc():
    b=diff(union(rev([(7.4,0),(16.5,0),(17,1.2),(16.2,3.2),(12.5,4.4),(9,4.4),(8.6,3.4),(7.4,3.4)]),tube(14.7,12.6,6.4,-6.2),ext(slot2(16,9,90,(0,17)),4.4)),cyl(12.6,20,-9),cyl(3.3,20,-9).translate((0,21,0))); fl_=union(cyl(24,1.8,4.5,c2=.5),ext(slot2(30,9,90,(0,10.5)),1.8,4.5),cyl(6,1.2,6.2)); pn=union(cyl(3.2,13.3,-6.4),rev([(0,-6.6),(2.6,-6.6),(2.6,-5.4),(0,-5.4)]),rev([(0,6.32),(3,6.32),(2.4,7.7),(0,8.)])).translate((0,21,0)); return asm(('Накладка',b,'chrome'),('Шторка',fl_-cyl(3.3,20,-2).translate((0,21,0)),'chrome',(0,14,18)),('Ось шторки',pn,'steel',(0,0,38)))
F.add(9,Part(tube(34,15.4,2.0),'rubber'),TE@Tr(0,0,.13),ex=(-130,0,-150)); F.add(8,esc(),TE@Tr(0,0,2.18),ex=(-195,0,-150))
# ════════ упор замка: регулировочные пластины и винты на пороге ════════
UP=PO['люк упор']['T']; TU=UP[0].copy(); TU[:3,3]=(UP[0][:3,3]+UP[1][:3,3])/2; TU=TU@Rz(90)                # x — вдоль кормы (влево), z — вверх
ou=C_(fillet2([(-46,-4.5),(-39,-9.8),(39,-9.8),(46,-4.5),(46,4.5),(39,9.8),(-39,9.8),(-46,4.5)],3)); 
pl=lambda t: ext(ou-rect2(28,8.4,1.2)-slot2(7.6,5.6,90,(33,0))-slot2(7.6,5.6,90,(-33,0)),t)
us=union(pl(3.0),[ext(rect2(28+8,1.8,.5,(0,sg*6.4)),1.6,2.9) for sg in(1,-1)])
shim=pl(1.0)
for i in range(3): F.add(11,shim,TU@Tr(0,0,.14+i*1.02),mat='zinc_white',ex=(0,0,-262+13*i))
F.add(12,us,TU@Tr(0,0,3.21),mat='steel_dark',ex=(0,0,-205)); s5=F.P(13,head_='cheese'); F.add(13,s5,[TU@Tr(x,0,6.23) for x in(-33,33)],ex=(0,0,-165))
# ════════ крышки лючков поддона ════════
def cover():
    b=flanged(200,70,1.0,4.0,rc=6,mat='panel_int').bodies[0][0].translate((0,0,3.0)); D=[(x,0,0) for x in(-90,90)]; b=union(b,[rev([(3.3,.05),(4.7,.05),(7.6,3.1),(7.6,3.9),(3.3,3.9)]).translate(p) for p in D]); return Part(diff(b,[rev([(0,-1),(3.3,-1),(3.3,1.15),(5.95,4.02),(5.95,6),(0,6)]).translate(p) for p in D]),'panel_int')
cv=cover(); s14=csk(15)
for i,z in enumerate(CV): T=ri(0,z,-PZ+PT+1.36); F.add(16,cv,T,ex=(300,430,-150)); F.add(15,s14,[T@Tr(x,0,4.0) for x in(-90,90)],ex=(330,445,-200))
F.notes+=['Высота язычка замка и размеры углубления под номер сняты с чертежа рис. 73 пропорционально крышке','Крышка люка снизу заходит на порог до Z=873 (у бампера), чтобы закрыть щель под проёмом layout.py; проём с почти прямыми углами R 5']
F.notes.append('Крышка целиком белая, без полос, петли — в цвет кузова, как на фотографии сзади; облицовка фонарей номера чёрная'); F.view=dict(dir='158,24',ex=1.0)
F.notes+=['Рис. 73: ниша под номер — ширина у плеч 530 мм (на ней лежит знак 520×112), плечи Z≈1219, низ Z≈975; облицовка фонарей номера Z 1222…1303 — по photo_rear_left.jpg']
F.notes+=['Рис. 73: петли наружные накладные, ось вынесена на %.0f мм от листа и общая для обеих; кожух на крыле крышки ниже и короче, чем на чертеже, — иначе при открывании он упирается в кузов; крышка открывается на 100°'%AZ,'Рис. 73: в панели крышки против втулок ниши добавлены два отверстия Ø14 с втулками для проводов фонарей номера — на чертеже изнанка крышки не показана']
F.save()

