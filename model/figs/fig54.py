"""Рис. 54 — фара ФГ122/ФГ140 (две): корпус с посадочным кольцом, проводом и колодкой, оптический элемент, лампа Н4, ободки, прокладка, крепёж. Стоит на кольцевых площадках панелей поз. 26/30 рис. 63."""
import sys,os; sys.path.insert(0,os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from registry import *; from rot import *; from elec import *; from layout import *; from core import split, SM
F=Fig(54); T0=port(63,'фара',F.base); H=round_headlight()      # общие оси фары: Z — вперёд, z=0 — кузовная панель, верх +Y
R=89.; RF=R+17.8; RE=R+8.4; ZP=22-8.6; ZE=22-4-2.5; EA=(90,-20,200); YG=-.3*R; ZB=-.92*R      # радиусы оптики, фланца, ушей; полки; углы ушей (0,1 — регулировка, 2 — неподвижное); втулка провода; дно
ZTR=-27.0                      # задний конец длинной трубки верхнего регулировочного гнезда (на чертеже выходит за фланец)
at=lambda s,a,z=0.: tf(s,Rz(a-90)@Tr(0,RE,z)); HO=[t[:2,3] for t in H['body'].info['at']]; HA=[(RF-6.9)*np.array([math.cos(math.radians(a)),math.sin(math.radians(a))]) for a in np.arange(22.5,360,45)]; HM=[HA[i] for i in(1,2,5,6)]
csk=rev([(0,1),(4,1),(4,0),(2.2,-2),(2.2,-30),(0,-30)],16); TS0=H['screw'].info['at'][0]
# ── корпус: круглая чаша, фланец, посадочное кольцо с отогнутым внутрь торцом (на нём лежит оптический элемент), три уха с резьбовыми гнёздами, внутри планка с пружиной ──
def body9(turn):
    """turn — поворот наружного конца провода с колодкой вокруг втулки, °: колодка отведена к борту от рулевого управления и вентилятора"""
    RT=Tr(0,YG,0)@Rz(turn)@Tr(0,-YG,0)
    n=72; el=[(34+48.8*math.cos(a)**1.3,ZB+78*(1-math.sin(a))) for a in np.radians(np.linspace(6,90,13))]; prof=[(RF-1,3.2),(R-6.2,3.2)]+el+[(0,ZB)]
    s=rev_sheet(prof,1.4,n=n); inside=rev([(0,3)]+[(R-6.6,3)]+[(r-.3,z) for r,z in el]+[(0,ZB)],n)
    ring=rev([(R+3.3,2.6),(R+4.5,2.6),(R+4.5,15.6),(R+3.9,16.6),(R+2.8,16.95),(R-2.6,16.95),(R-2.6,15.75),(R+2.6,15.75),(R+3.3,15.1)],n); ring=ring-union([at(box(16,10,7,(0,-2,10.9),'ccl'),a) for a in EA])       # вырезы под уши
    b=union(s,ring); hol=[cyl(6,30,-10,n=12).translate((*q,0)) for q in HO]+[csk.translate((*q,3.9)) for q in HM]+[at(cyl(5 if a!=EA[0] else 9.8,16,-5,n=20),a) for a in EA]+[tf(cyl(4.4,24,-23,n=12),TS0),cyl(15,30,ZB-15,n=20).translate((0,YG,0))]
    heads=[cyl(8.6,6,3.95,n=20).translate((*q,0)) for q in HO]; B=[('Корпус',diff(b,hol),'paint_black')]
    ears=[at(union(box(16,9,1.5,(0,.5,ZP-2.2)),box(16,1.5,9.3,(0,-3.95,ZP-10.5)),box(1.5,5,3,(7.2,1,ZP-4.8)),box(1.5,5,3,(-7.2,1,ZP-4.8)))-cyl(5,40,-10,n=12),a) for a in EA]; B.append(('Ушко',[diff(q,heads) for q in ears],'zinc_white',('r',45,10)))
    sock=lambda z0: fast.tapped(union(cyl(9.5,ZP-2.2-z0-.02,z0,n=20),cyl(4.95,1.6,ZP-2.3,n=16)),[Tr(0,0,ZE-2.1)],4.12,.7,14); B+=[('Гнездо винта',[diff(at(sock(4.65),a),heads) for a in EA[1:]],'plastic_white',('r',45,-25)),('Гнездо винта длинное',diff(at(sock(ZTR),EA[0]),at(cyl(4.4,24.2,ZTR-1,n=14),EA[0])),'plastic_white',('r',45,-25))]
    # планка-хорда на стенках чаши и пружина, оттягивающая провод к стенке: на чертеже видны через горловину
    x=-58.; z=-20.; pl=diff(union(box(1.4,150,13,at=(x,0,z),a='ccc'),*[box(9,150,1.4,at=(x-4.2,0,z+g*5.8),a='ccc') for g in(1,-1)]),[tf(cyl(4,30,-10,n=14),frame((x,yy,z),(1,0,0))) for yy in(24,-24)],tf(cyl(3,20,-10,n=12),frame((x-5,20,z-5.8),(0,0,1))))^inside; B.append(('Планка',pl,'zinc',(0,0,70)))
    zw=min(q[1] for q in el if q[0]>66); sp=spring_ext(10,1.4,z-8-zw,10,hook='loop'); B.append(('Пружина',sp.tf(frame((x-5,20,zw),(0,0,1),(1,0,0))),None,(25,0,95))); B.append(('Зацеп пружины',tf(tube(7,3.4,2.0,-1),frame((x-6.5,20,zw+.2),(0,1,0)))^inside,'zinc',(25,0,45)))
    bead=rev([(24,ZB+.2),(24,ZB+1.4),(25,ZB+3.0),(28,ZB+3.0),(29,ZB+1.4),(29,ZB+.2)],n)-cyl(24,60,ZB-10,n=24).translate((0,YG,0)); B[0]=('Корпус',B[0][1]+bead,'paint_black')          # выштамповка дна
    keep=[(q,m) for q,m in H['body'].bodies if m not in('paint_black','zinc_white') and getattr(m,'sub','') not in('Корпус','Ушко')]; own=[(tf(q,RT) if q.bounding_box()[5]<-72 else q,m) for q,m in keep if isinstance(m,SM)]; loose=[(q,m) for q,m in keep if not isinstance(m,SM)]      # провод с колодками — из библиотеки
    loose=[(tf(q,RT) if q.bounding_box()[5]<-72 else q,m) for q,m in loose]
    if loose: own+=asm(('Провод с колодками',Part(loose),None,(0,0,-60))).bodies
    g=lambda n: [y for q in B if q[0]==n for y in (q[1] if isinstance(q[1],list) else [q[1]])]; so=g('Гнездо винта')+g('Гнездо винта длинное'); ea=[diff(e_,so) for e_ in g('Ушко')]; sp_=g('Пружина')[0].solid(); B=[(n,diff(x,ea,so,sp_) if n=='Корпус' else ea if n=='Ушко' else x,*r) for n,x,*r in B]
    p=asm(*B); return Part(p.bodies+own,low=H['body'].low,h=3.9,plug=RT@H['body'].info['plug'],at=H['body'].info['at'])
BD=[body9(100.),body9(-100.)]; BODY=BD[0]      # левая и правая фара отличаются только поворотом провода
# ── ободок внутренний: юбка укорочена до посадочного кольца, три уха заподлицо ──
def rim3():
    n=72; zo=18.; s=rev([(R+.5,zo-.95),(R+1.9,zo-.95),(R+2.0,zo+4.6),(R+1.1,zo+6.6),(R-2.4,zo+8.4),(R-6.4,zo+8.8),(R-6.2,zo+7.5),(R-2.9,zo+7.1),(R-.3,zo+5.7),(R+.5,zo+4.2)],n)
    ear=union(ext(CrossSection.batch_hull([rect2(13,8,1,(0,-3.5)),circ2(9.4,(-1.8,0)),circ2(9.4,(1.8,0))]),1.4,ZE-1.4),box(13,1.3,5,(0,-6.6,ZE-1.4)))-cyl(4.5,40,-10,n=14); return Part(union(s,[at(ear,a) for a in EA]),'zinc_white',low=H['rim_in'].low)
RIN=rim3()
# ── ободок наружный: выпуклый лист 1,3 с плоским передним пояском и внутренней отбортовкой ──
def rim2_():
    n=84; o=[(RF+2.4,3.4),(RF+3.0,5.5),(RF+2.6,9.5),(RF+.6,14.0),(R+14.2,19.0),(R+9.4,24.0),(R+4.6,28.0),(R+.6,30.6),(R-1.2,31.3),(R-6.2,31.6),(R-6.9,30.9),(R-6.9,27.4)]; q=[(R-5.6,27.4),(R-5.6,30.2),(R-1.6,29.9),(R-.2,29.3),(R+3.8,26.8),(R+8.4,22.9),(R+13.0,18.1),(RF-.8,13.4),(RF+1.2,9.2),(RF+1.6,5.9),(RF+1.0,3.4)]
    return Part(rev(o+q,n)-tf(csk,TS0),'paint_black',low=[(q,'paint_black') for q,_ in H['rim_out'].low])      # ободок чёрный (фото передка)
ROUT=rim2_()
# ── прокладка: плоская верхняя кромка окна, канавка по окружности ──
def gask():
    g=H['gasket'].bodies[0][0]-at(cyl(5,26,-10,n=12),EA[1])-at(cyl(10.2,26,-10,n=20),EA[0]); g=g-rev([(RF-2.4,1.9),(RF-3.4,1.9),(RF-3.4,3),(RF-2.4,3)],72)-rev([(R+1.2,1.9),(R+2.2,1.9),(R+2.2,3),(R+1.2,3)],72); return Part(g,'rubber',low=H['gasket'].low,h=2.5)
GSK=gask()
def named_by(p,names):
    """имена частей детали библиотеки, если библиотека их ещё не дала: материал → имя"""
    if any(isinstance(m,SM) for _,m in p.bodies): return p
    L=[]
    for b,m in sorted(p.bodies,key=lambda t:t[0].volume()): L.append((diff(b,[x for x,_ in L]),m))      # мелкие детали вырезаны из крупных: каждая — своё тело
    q=asm(*[(names.get(str(m),(str(m),0))[0],[b] if len(split(b))<2 else split(b),str(m),(0,0,names.get(str(m),('',0))[1])) for b,m in L],low=p.low,proxy=p.proxy); q.info=dict(p.info); return q
OPT=named_by(H['optic'],{'glass':('Рассеиватель',45),'reflector':('Отражатель',0),'steel_bright':('Фланец лампы',-35),'rubber':('Уплотнитель',22)})
# ── гайка 292665: пружинная скоба с пластиной и резьбовой втулкой; пластина сдвинута от соседнего винта уха ──
def nut10():
    p=ext(rect2(11.6,13,1.2,(2.95,0)),1.2); br=cyl(5.8,5.6,0,n=20); tab=[hull(box(5,.8,.8,at=(4,g*5.7,.8),a='ccl'),box(4,.8,.8,at=(4,g*6.6,4.2),a='ccl')) for g in(1,-1)]
    ears=box(1,9,3.2,at=(8.2,0,0),a='ccl'); s=union(p,br,tab,ears); return Part(fast.tapped(s,[Rx(180)],4,.7,8),'zinc',h=5.6,d=4)
N10=nut10(); S8=F.P(8,head_='pan'); T_PAN=1.22
# уши −20° и 200° одинаковы: у правой фары неподвижное ухо зеркально (отверстие в панели поз. 30 зеркально панели 26) — детали общие, меняются местами винты
sc=H['screw']; EXF={'rim_out':430.,'rim_in':300.,'optic':165.,'bulb':75.,'boot':28.}
for i,T in enumerate(T0):
    with F.sub(T):
        e=lambda z,x=0,y=0: (x,y,z); fx,ad=(EA[2],EA[1]) if i==0 else (EA[1],EA[2]); E3=lambda a: Rz(a-90)@Tr(0,RE,ZE)
        F.add(12,GSK,ex=e(-250)); F.add(9,BD[i],ex=e(-90)); F.add(11,H['grommet'],ex=e(-150,0,-35)); F.add(7,H['boot'],ex=e(EXF['boot'])); F.add(6,H['bulb'],ex=e(EXF['bulb'])); F.add(5,OPT,ex=e(EXF['optic']))
        F.add(3,RIN,ex=e(EXF['rim_in'])); F.add(4,H['adj'],[E3(90),E3(ad)],ex=e(335)); F.add(2,ROUT,ex=e(EXF['rim_out']))
        A=sc.info['at']; n0=A[0][:3,2]; F.add(1,sc,[A[0],E3(fx)@Tr(0,0,2.1)]+list(A[2:]),ex=[tuple(n0*45+np.array([0,0,430.]))]+[e(350)]+[e(-35)]*4)      # винт ободка; винт неподвижного уха; 4 винта фланца корпуса
        F.add(8,S8,BODY.info['at'],ex=e(-35)); L=[]
        for q in HO:
            c=np.array([math.cos(math.radians(EA[1])),math.sin(math.radians(EA[1]))])*RE*np.array([np.sign(q[0]),1]) if q[1]<0 else q*np.array([.96,.86]); L.append(frame((*q,-T_PAN),(0,0,-1),(*(q-c),0)))
        F.add(10,N10,L,ex=e(-170))
F.port('разъем фары',[T@b.info['plug'] for T,b in zip(T0,BD)],'трёхконтактная колодка провода фары (левая, правая): +Z из колодки навстречу разъёму жгута, за кронштейном фары со стороны борта',n=3)
F.port('фара стекло',[T@Tr(0,0,31.6) for T in T0],'наружный край ободка фары, ось света +Z',D=178)
F.port('фара винты М4',[T@Tr(*q,-T_PAN)@Rx(180) for T in T0 for q in HM],'концы 4 винтов М4×22 фланца корпуса за панелью (по 4 на фару): ввёрнуты в приварные гайки М4 панелей поз. 26/30 рис. 63',d=4,P=.7)
F.view=dict(dir='58,24',ex=1.0)
F.notes+=['Рис. 54: винтов М4×22 по 6 на фару: ободок, неподвижное ухо внутреннего ободка и четыре отверстия фланца корпуса; винты 4×18 с гайками 292665 — в остальных четырёх','Рис. 54: гайка 292665 принята пружинной скобой с резьбовой втулкой (по силуэту чертежа); регулировочных винтов по 2 на фару']
F.save()
