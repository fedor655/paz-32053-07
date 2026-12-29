"""Рис. 53 — стартер AZJ3385 (редукции нет: якорь — муфта на винтовых шлицах — венец маховика).
Местные оси: Z — от маховика вперёд по машине, z=0 — привалочная плоскость фланца на заднем листе; X — влево, Y — вверх. Шестерня показана в исходном положении."""
import sys,os; sys.path.insert(0,os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from registry import *; from layout import *; from rot import *; from sdf import *; import elec
F=Fig(53); F.base=ENGINE
P0=port(2,'стартер',F.base)[0]; T0=frame(P0[:3,3],(1,0,0),(0,1,0)); IT=np.linalg.inv(T0); BT=[pt(IT,t[:3,3])[:2] for t in port(2,'стартер болты',F.base)]; CK=pt(IT,(0,0,0))[:2]   # болты фланца; ось коленвала в местных осях
YS=88.; ZG0,ZG1=P0[0,3]*0-23.1,-43.1                                    # ось реле; венец маховика по z
pol=lambda r,a: (r*math.cos(math.radians(a)),r*math.sin(math.radians(a)))
RR=[(46.,0.),(-46.,0.)]; SR=[pol(27.,a) for a in(135,-45)]; SR=[(x,y+YS) for x,y in SR]                        # стяжные шпильки; винты реле
XA=lambda D,x0,x1,y,z,**k: tf(cyl(D,x1-x0,**k),frame((x0,y,z),(1,0,0),(0,1,0)))
# ═════ передняя крышка 1 ═════
def cover1():
    zn=np.linspace(-66,-10,29); rn=lambda z,r0,r1,z0,z1: r0+(r1-r0)*np.sqrt(np.clip(1-((z1-z)/(z1-z0))**2,0,1))      # плавный купол носка вместо ломаных конусов
    nose=srev([(0,-74.5),(14.5,-74.5),(15.6,-73.4),(15.6,-65)]+[(max(15.6,rn(z,14.,43.,-66,-10)),z) for z in zn]+[(43,6),(0,6)],r=0)
    fl=sprism(CrossSection.batch_hull([circ2(25,p) for p in BT]+[circ2(96)])^union2([circ2(156)]),12,0,1.5)
    s=sunion(nose,scyl(91.7,12,-7.0,.6),fl,srev([(0,8),(50.5,8),(51.5,46),(0,46)]),k=4)
    s=sunion(s,srev([(0,47.5),(56,47.5),(57,50),(57,59),(0,59)],r=1.5),scyl(66,38,24,2).mv(0,YS),scyl(71,11.5,47.5,1.5).mv(0,YS),sbox(38,58,30,5,at=(0,62,27),a='ccl'),*[scyl(13,34,27,2).mv(*p) for p in SR],
        sbox(52,30,11,3,at=(0,55,47.5),a='ccl'),scyl(24,50,-25,2).tf(frame((0,54,40),(1,0,0))),k=5)
    s=s.core(srev([(0,-55),(17,-55)]+[(max(17,rn(z,12.,37.,-60,-10)),z) for z in np.linspace(-54,-10,23)]+[(37,4),(44.5,12),(45,62),(0,62)],r=0),sbox(27,62,28,4,at=(0,62,28),a='ccl'),scyl(45,34,28,2).mv(0,YS))
    m=s.face(58).cast(res=1.35,simplify=.1); m=union(m,[cyl(12,16,41.99).translate((*p,0))^cyl(102.4,40,30) for p in RR]); m=diff(m,cyl(74,11.2,12.9).translate((0,YS,0)))
    dx,dy=CK; m=diff(m,tube(260,91.7,40,-40.02)); w1=cyl(2*218.3,32.2,-51,n=220).translate((dx,dy,0)); w2=cyl(2*218.3,27,-77,n=220).translate((dx,dy,0))      # окно под венец и маховик
    keep=cyl(29.5,30,-75); m=diff(m,(w1+w2)-keep,cyl(18.02,40,-75),cyl(22,3,-59),[cyl(13,20,-3).translate((*p,0)) for p in BT],[cyl(24,20,12).translate((*p,0)) for p in BT],XA(10.2,-40,40,54,40),[cyl(6.4,60,20).translate((*p,0)) for p in SR],[cyl(12.5,7,20).translate((*p,0)) for p in SR],
        cyl(110.1,2.0,56.5),[cyl(5.02,16,43).translate((*p,0)) for p in RR],cyl(45,40,28).translate((0,YS,0)))
    m=union(m,(tube(29.5,18.02,17,-74.4)^cyl(200,60,-75))); return Part(m,'alu_cast')
def union2(L): return sum(L[1:],L[0])
c1=cover1(); b4=Part(tube(18.06,14.05,16,c=.6,ci=.5),'bronze')
# ═════ реле 2 (втягивающее), начало — плоскость фланца z=58 ═════
ZR0=58.05; ZT=138.
def relay2():
    body=union(cyl(64,10.5,0,c=.8),cyl(57,57,10,c=1),cyl(58.4,5,62,c=.6),cyl(44.6,7,-6.8,c=1),cyl(30,9,-8.2,c=1)); body=diff(body,cyl(18.2,40,-20),cyl(49,55.5,12),[cyl(5.02,14,-1).translate((x,y-YS,0)) for x,y in SR])
    # внутренности: каркас с втягивающей и удерживающей обмотками, сердечник, шток с контактным диском
    bob=union(tube(21.6,18.3,37,12.05),tube(48.8,18.3,1.3,12.05),tube(48.8,18.3,1.3,47.7)); coil=union(tube(35,21.7,34.1,13.45),tube(48,35.6,34.1,13.45)); core_=diff(union(cyl(48.9,4,49.1),cyl(18.1,30.5,22,c=1)),cyl(7,60,10)); rod_=union(cyl(6,36,26),cyl(12,2,57.6),cyl(10,2.4,62.1)); plate_=tube(43,6.1,2.4,59.65)
    cap=union(diff(cyl(56,11,67,c=2),cyl(47,6,66)),cyl(48,3,77,c=1),[ext(rect2(20,17,3,(0,sg*16)),6,77) for sg in(1,-1)],box(4,34,5,at=(0,0,77),a='ccl')); st=[]; nt=[]
    for x,y,d,L in((0,16,10,20),(0,-16,10,20),(17,0,5,14)): st.append(union(cyl(d*.86,11,71),*([cyl(13,2.6,69.4)] if d>8 else []),fast.rod(d,1.5 if d>8 else .8,L+2).translate((0,0,80))).translate((x,y,0))); nt.append(tf(fast.nut(d,1.5 if d>8 else .8,kind='low').bodies[0][0],Tr(x,y,83.05)))
    nt+=[tf(fast.nut(10,1.5,kind=k_).bodies[0][0],Tr(0,y_,z_)) for k_,y_,z_ in(('hex',16,90.),('low',-16,91.1))]; bl=box(9,.8,14,at=(-17,0,74),a='ccl')
    pl=union(cyl(18,22,-20,c=1),diff(cyl(12,24,-29),box(5.2,30,17,at=(0,0,-30),a='ccl'))); pl=diff(pl,XA(5.0,-10,10,0,-24)); pn=XA(4.95,-7.5,7.5,0,-24,c=.4); sp=[(tf(spring(27.5,1.8,9.1,2.6).bodies[0][0],Tr(0,0,-17.45)),'spring'),(bob,'plastic_black'),(coil,'copper'),(core_,'steel'),(rod_,'steel_bright'),(plate_,'copper'),(tube(29.5,12.4,1.0,-18.5),'steel')]
    sc=[tf(fast.bolt(6,40,head_='cyl').bodies[0][0],Tr(x,y-YS,27-ZR0+.0)@Rx(180)) for x,y in SR]; rs=tf(spring(10.6,.8,4.35,2.5).bodies[0][0],Tr(0,0,53.15))
    return asm(('Корпус',body,'zinc_white'),('Винт крепления',sc,'zinc',(0,0,-75)),('Якорь (сердечник тяги)',diff(pl,tube(19,12.3,1.06,-18.53)),'steel_bright',(0,0,-60)),('Палец тяги',pn,'steel',(30,0,-60)),('Пружина возвратная',sp[0][0],'spring',(0,0,-32)),('Шайба упорная',sp[6][0],'steel',(0,0,-44)),('Каркас обмоток',sp[1][0],'plastic_black',(0,0,75)),
        ('Обмотка удерживающая',tube(48,35.6,34.1,13.45),'copper',(0,55,75)),('Обмотка втягивающая',tube(35,21.7,34.1,13.45),'copper',(0,-50,75)),('Сердечник неподвижный',core_,'steel',(0,0,120)),('Пружина контактного диска',rs,'spring',(0,0,135)),('Шток',rod_,'steel_bright',(0,0,155)),('Диск контактный',plate_,'copper',(0,0,160)),
        ('Крышка',diff(cap,st+[bl]),'plastic_black',(0,0,195)),('Болт контактный',st[:2],'copper',(0,0,177)),('Болт вывода обмотки',st[2],'copper',(0,0,177)),('Гайка',nt,'brass',(0,0,220)),('Вывод ножевой',bl,'brass',(-15,0,195)))
r2=relay2()
# ═════ рычаг 3 ═════
def lever3():
    s=tf(ext(CrossSection.batch_hull([circ2(15,(54,0)),circ2(8.4,(72,-6))])+CrossSection.batch_hull([circ2(8.4,(72,-6)),circ2(8.4,(88,-6))])-slot2(8,5.2,0,(88,-6)),4.8,-2.4),np.array([[0,0,1,0],[1,0,0,0],[0,1,0,40],[0,0,0,1.]]))
    s=diff(s,XA(10.1,-10,10,54,40)); collar=diff(XA(18,-8,8,54,40,c=.8),XA(10.1,-10,10,54,40))
    arm=[]
    for sg in(1,-1):
        P=round_path([(sg*3.4,58,40),(sg*3.4,40,40),(sg*22.8,27,38.5),(sg*22.8,-6,37)],[0,8,10,0]); arm.append(sweep(P,rect2(11,3.6,1),up=(0,0,1))); arm.append(tf(cyl(6,5.5),frame((sg*21.6,0,37),(-sg,0,0)))); arm.append(XA(13,min(sg*21,sg*24.6),max(sg*21,sg*24.6),0,37))
    f=union([s,collar]+arm); f=diff(f,XA(10.1,-10,10,54,40)); b=tf(union(fast.bolt(8,62,b=14).bodies[0][0]-cyl(7.5,0.01),cyl(9.95,50.5,-50.5)),frame((25.05,54,40),(1,0,0))); w_=tf(fast.spring_washer(8).bodies[0][0],frame((-25.05,54,40),(-1,0,0))); n=tf(fast.nut(8).bodies[0][0],frame((-27.1,54,40),(-1,0,0)))
    return asm(('Рычаг',f,'steel_dark'),('Ось рычага',b,'zinc',(45,0,0)),('Шайба пружинная',w_,'zinc',(-22,0,0)),('Гайка',n,'zinc',(-38,0,0)))
l3=lever3()
# ═════ муфта привода 11 (бендикс) ═════
def bendix():
    """муфта свободного хода: шестерня с обоймой, пять роликов с пружинами между ней и наружной обоймой, втулка с винтовыми шлицами и пазом под вилку"""
    g=gear(3,10,18,bore=16.1); gb=tf(union([b for b,_ in g.bodies]),Tr(0,0,-20)); shank=rev([(8.05,-2.5),(14.4,-2.5),(14.4,20),(11.4,20),(11.4,4),(8.05,4)],54)
    outer=rev([(20.6,-.6),(23.3,-.6),(25.8,1.4),(25.8,22.6),(25.4,24.5),(20,26),(17,26),(17,30.5),(21,30.5),(21,33.2),(16.6,33.2),(16.6,41),(21,41),(21,43.8),(17,43.8),(16,45),(11.05,45),(11.05,20.6),(20.6,20.6)],54)
    shell=rev([(15.6,-2),(24,-2),(27,.5),(27,22),(25.9,22),(25.9,1.2),(23.5,-.8),(15.6,-.8)],54); rol=[cyl(6.0,15,2.5,c=.4).translate((*pol(17.5,a),0)) for a in range(0,360,72)]
    sp=[tf(spring(4.2,.5,7,4).bodies[0][0],frame((*pol(17.6,a+12.5),10),(-math.sin(math.radians(a+24)),math.cos(math.radians(a+24)),0))) for a in range(0,360,72)]
    pr=union(tube(30.5,16.2,18,-20),tube(54,22.2,28,-2),outer,shank)
    return asm(('Шестерня с обоймой',union(gb,shank),'steel',(0,0,-45)),('Кожух',shell,'zinc_white',(0,0,-22)),('Ролик',rol,'steel_bright',('r',22,-5)),('Пружина ролика',sp,'spring',('r',30,14)),('Обойма наружная со втулкой',diff(outer,torus(51.9,1.5,22.8)),'steel',(0,0,40)),('Кольцо пружинное',torus(51.9,1.4,22.8),'steel_dark',(0,0,20)),proxy=pr)
bx=bendix()
# ═════ средняя крышка 12 ═════
def mid12():
    s=rev([(10.1,46.5),(20,46.5),(22,48.5),(22,56),(30,56),(33,53.5),(40,53.5),(42,56.6),(55,56.6),(55,61),(44,61),(41,58),(34,58),(31,60),(15.5,60),(15.5,49.5),(10.1,49.5)],72)
    s=diff(s,[cyl(6.4,20,50).translate((*p,0)) for p in RR],[ext(poly2([(17,-3),(24,-3),(24,3),(17,3)]).rotate(a),20,44)-cyl(39.5,30,40) for a in range(30,390,60)],[ext((sector2(80,a-16,a+16)-circ2(60)),20,48)-cyl(1,1) for a in(60,240)]); return Part(s,'alu_cast')
c12=mid12()
# ═════ корпус с обмоткой возбуждения 5 ═════
Z50,Z51,Z5S=61.05,162.,152.
def stator5():
    y=union(tube(110,100.4,Z5S-Z50,Z50),tube(104.9,100.4,Z51-Z5S+.5,Z5S-.5)); win=[]
    ax=lambda a,r0: frame((*pol(r0,a),0),(math.cos(math.radians(a)),math.sin(math.radians(a)),0),(0,0,1)); w1=poly2([(74,-19),(97,-19),(97,19),(74,19)],3); w2=poly2([(113,-19),(136,-19),(136,8),(127,19),(113,19)],3)
    for a in(45,135,225,315): win.append(tf(ext(w1+w2,20),ax(a,44))); win.append(tf(rev([(0,30),(4.05,30),(4.05,50.6),(8.2,54.8),(8.2,60),(0,60)],24),ax(a,0)@Tr(105,0,0)))
    slit=[box(20,2.4,Z51-Z50+4,at=(-54,0,Z50-1),a='ccl')]; y=diff(y,win,slit,box(15,30,13,at=(0,55,137.5),a='ccl')); scr=[]
    pole=[]; coil=[]
    for a in(45,135,225,315):
        R=Rz(a); core_=ext(sector2(100.2,-22,22)-circ2(76.4),76,73); tip=ext(sector2(77,-30,30)-circ2(68.6),80,71); hs=tf(cyl(7.95,30,30),frame((0,0,105),(1,0,0)))
        pole.append(tf(union(core_,tip)-hs,R)); scr.append(tf(fast.bolt(8,16,head_='csk').bodies[0][0],ax(a,0)@Tr(105,0,54.7))); c=ext(sector2(100.0,-38,38)-circ2(78),94,64)-ext(sector2(102,-23,23)-circ2(70),78,72); coil.append(tf(c,R))
    coil=diff(union(coil),box(12,120,200,at=(0,0,40),a='ccl')^cyl(1,1),[cyl(8.4,120,50).translate((*p,0)) for p in RR]); 
    lead=sweep(round_path([(0,47,148),(0,59,148),(0,63,148.0),(0,64.5,148.0)],[0,2,.3,0]),rect2(2,9),up=(0,0,1)); lug=ext(rect2(19,17,2,(0,YS-16))-circ2(10.6,(0,YS-16)),2,147.0); gr=union(box(17,2.4,15,at=(0,55.2,136.5),a='ccl'),box(17,2.4,15,at=(0,59.0-.3,136.5),a='ccl'),box(14.8,9,12.8,at=(0,51,137.6),a='cll'))-box(9.2,30,2.4,at=(0,56,146.8),a='ccl')
    br=[tf(pipe([(*pol(44,a),158),(*pol(44,a),166),(*pol(37,a-28 if a==135 else a+28),172)],3.2,r=3),I()) for a in(135,225)]
    return asm(('Корпус',y,'paint_black'),('Полюс',pole,'steel_dark',lambda c:(0,0,-120)),('Катушка возбуждения',split(coil),'copper',lambda c:(0,0,-210)),('Вывод обмотки',union(lead,lug),'copper',(0,45,0)),('Втулка вывода',gr,'rubber',(0,22,0)),('Винт полюса',scr,'zinc',('r',35)),('Провод щёточный',br,'copper',(0,0,40)))
s5=stator5()
# ═════ ротор 10 ═════
def rotor10():
    sh=rev([(0,-73),(6,-73),(6.98,-72),(6.98,-50),(8,-50),(8,4.3),(9.95,4.3),(9.95,80),(12,80),(12,160),(8,160),(8,186.5),(6.48,186.5),(6.48,206),(6,206.6),(0,206.6)],40)
    spl=ext(circ2(22,n=60)-sum([rect2(3.2,3.6,0,(10.6,0)).rotate(60*i) for i in range(6)],CrossSection()),38,8,twist=70); sh=union(sh,spl); sh=diff(sh,tube(20,13.4,1.7,-46.6),tube(20,11.4,1.1,204.4))
    n=27; lam=circ2(67.6,n=108)-sum([rect2(6,3.1,0,(32.4,0)).rotate(360/n*i) for i in range(n)],CrossSection())-circ2(24.05); core_=ext(lam,66,85)
    bars=ext(sum([rect2(4.2,2.6,0,(31.6,0)).rotate(360/n*i) for i in range(n)],CrossSection()),66.4,84.8); ends=[]
    def turns(z0,z1,r0,r1,tw):
        o=[]
        for i in range(n):
            a=360/n*i; q0=pol(r0,a); q1=pol((r0+r1)/2+2,a+tw*.5); q2=pol(r1,a+tw); o.append(sweep(np.array([(*q0,z0),(*q1,(z0+z1)/2),(*q2,z1)]),rect2(3.0,5.4),up=(0,0,1)))
        return union(o)
    e1=turns(85.5,74.5,31.2,22,34); e2=turns(150.4,160.5,31.2,20,-30); wrap=union(cyl(45,9,75.6),cyl(42,8.6,150.9)); band=tube(68,58,4,153)
    com=ext(circ2(41,n=108)-sum([rect2(3,.7,0,(20,0)).rotate(360/n*i) for i in range(n)],CrossSection())-circ2(28),21,162); riser=ext(circ2(48)-sum([rect2(3,.7,0,(24,0)).rotate(360/n*i) for i in range(n)],CrossSection())-circ2(28),3.4,159.6); ins=tube(28,16,24,159.8)
    return asm(('Вал',sh,'steel_bright',(0,0,-110)),('Пакет железа',core_,'steel_dark'),('Обмотка',diff(union(bars,e1,e2),[core_,wrap,com,riser]),'copper',(0,0,95)),('Изоляция лобовых частей',split(wrap-cyl(24.05,200,0)),'plastic_black',lambda c:(0,0,-22 if c[2]<110 else 175)),('Коллектор',union(com,riser),'copper',(0,0,205)),('Втулка коллектора',ins,'plastic_black',(0,0,240)),proxy=union(diff(sh,tube(24,19.9,40,7)),tube(67.6,20,66,85),tube(62,20,11,74.5),tube(62,20,12,150),tube(41,16,24,159.6)))
r10=rotor10()
# ═════ щёткодержатель 6, щётки и пружины 7 ═════
ZP=189.; AB=(45,135,225,315); BZ=(169.5,183.5)
def holder6():
    pl=ext(ngon2(8,92).offset(-3).offset(3)-circ2(46)-sum([circ2(8,p) for p in RR],CrossSection())-circ2(4.4,(0,38))-circ2(4.4,(0,-38)),2.4,ZP); bxs=[]; pst=[]
    for a in AB:
        b=box(16,12.4,ZP-168+.1,at=(23,0,168),a='lcl'); b=diff(b,box(40,9.1,BZ[1]-BZ[0]+.4,at=(20,0,BZ[0]-.2),a='lcl'),box(10,5,30,at=(30,0,166),a='lcl')); bxs.append(tf(b,Rz(a))); pst.append(tf(union(cyl(5,ZP-171,171),box(1.4,5,ZP-171,at=(0,0,171),a='ccl')).translate((36,13.2,0)),Rz(a)))
    bush=[tube(9,4.4,4.4,ZP+2.4).translate((0,s*38,0)) for s in(1,-1)]; sc=[tf(fast.bolt(4,14,head_='pan').bodies[0][0],Tr(0,s*38,201.05+.8)) for s in(1,-1)]; ws=[tube(9,4.2,.8,201.05).translate((0,s*38,0)) for s in(1,-1)]
    nt=[tf(fast.nut(4,kind='low').bodies[0][0],Tr(0,s*38,ZP-.05)@Rx(180)) for s in(1,-1)]
    return asm(('Плата',pl,'steel_dark'),('Коробка щётки',bxs,'brass',(0,0,-25)),('Стойка пружины',pst,'brass',('r',12,-25)),('Втулка изоляционная',bush,'plastic_black',(0,0,18)),('Гайка',nt,'zinc',(0,0,-14)),('Шайба',ws,'zinc',(0,0,30)),('Винт',sc,'zinc',(0,0,45)))
h6=holder6()
def brushes():
    b=[tf(box(14,8.8,BZ[1]-BZ[0],at=(20.7,0,BZ[0]),a='lcl')-box(3,4,30,at=(33.5,0,160),a='lcl'),Rz(a)) for a in AB]; w=[]
    for a in AB:
        e=(38 if a in(45,225) else 41); w.append(union([tf(pipe(spline([(30+q,-1.6,168.8+.9),(31+q,-3,165.6),(38+q*.4,-10-q,165),(44-q*.3,-15-q*.6,170)],8),1.7,r=0),Rz(a)) for q in(0,2.6)]))
    return asm(('Щётка',b,'carbon',('r',14)),('Провод щётки',w,'copper',('r',26)))
b7=brushes()
def springs7():
    o=[]
    for a in AB:
        t=np.linspace(math.pi*.5,math.pi*.5+2*math.pi*2.5,41); r=np.linspace(3.0,6.6,41); P=[(36+a_*math.cos(b_),13.2+a_*math.sin(b_),177.) for a_,b_ in zip(r,t)]+[(41.6,7.,177.),(41.2,2.,177.),(39.5,.6,177.),(35.3,0,177.)]
        o.append(tf(sweep(np.array(P),rect2(4.2,.6),up=(0,0,1)),Rz(a)))
    return asm(('Пружина щётки',o,'spring',('r',15)))
s7=springs7()
# ═════ задняя крышка 8, втулка 9 ═════
def cover8():
    s=rev([(6.6,191.5),(12,191.5),(12,197.4),(38,197.4),(48,197.4),(52.5,192),(52.5,Z5S+.05),(55,Z5S+.05),(55,193),(50,201),(18,201),(18,203.2),(6.6,203.2)],96); s=union(s,torus(110,1.6,158),torus(110,1.6,163))
    s=diff(s,cyl(16.02,12.4,190.6),cyl(13.6,30,190),[cyl(6.4,20,190).translate((*p,0)) for p in RR],[cyl(12.5,5,200.0).translate((*p,0)) for p in RR],[cyl(4.4,20,190).translate((0,sg*38,0)) for sg in(1,-1)],[cyl(3.98,20,191).translate((sg*pol(22.5,30)[0]*1.0,sg*pol(22.5,30)[1],0))^cyl(100,20,196) for sg in(1,-1)])
    e=[(pol(22.5,30)[0]*sg,pol(22.5,30)[1]*sg) for sg in(1,-1)]
    lugs=[cyl(9.5,3,200.2).translate((*p,0)) for p in e]; s=diff(union(s,lugs),[cyl(3.98,30,194).translate((*p,0)) for p in e])
    cap=diff(union(ext(CrossSection.batch_hull([circ2(33)]+[circ2(10,p) for p in e]),1.6,204.35),rev([(0,214),(11,214),(14,211),(14,204.5),(0,204.5)],40)),rev([(0,212.4),(10.4,212.4),(12.5,210.4),(12.5,200),(0,200)],40),[cyl(4.4,20,200).translate((*p,0)) for p in e]); oring_=tf(torus(28.5,2.3),Tr(0,0,204.35-1.1)); oring_=oring_^cyl(60,1.15,203.2)
    sc=[tf(fast.bolt(4,9,head_='pan').bodies[0][0],Tr(*p,205.95+.72)) for p in e]; ws=[tube(8,4.05,.65,205.97).translate((*p,0)) for p in e]; return Part(s,'paint_black'),asm(('Кольцо уплотнительное',oring_,'rubber'),('Колпачок',cap,'steel_dark',(0,0,18)),('Шайба',ws,'zinc',(0,0,30)),('Винт',sc,'zinc',(0,0,40)))
c8,c8b=cover8(); b9=Part(tube(16.05,13.05,11.4,c=.5,ci=.4),'bronze')
# ═════ комплект крепёжных деталей 13 ═════
rod13=Part(union(cyl(5.2,150,46),fast.rod(5,.8,13).translate((0,0,43.5)),cyl(5.2,1,100),fast.rod(6,1.0,16).translate((0,0,194))),'zinc'); w13=fast.spring_washer(6,mat='zinc'); n13=fast.nut(6)
K=[]                                                                    # (деталь, рамки, вынос)
stopc=Part(diff(rev([(8.05,-45.8),(11.5,-45.8),(11.5,-41),(8.05,-41)],36),tube(18.6,10,1.9,-45.9)),'steel'); snap=Part(tube(18.2,13.6,1.4,-46.45)-box(20,3,4,at=(8,0,-47),a='lcl'),'spring')
hooks=Part(union(tf(spring_tor(29,2,4.2,60,9,9).bodies[0][0],Tr(0,0,50.2))),'spring'); cupw=Part(rev([(10.2,63.2),(17,63.2),(20,61.9),(21,62.5),(17.4,64.6),(10.2,64.6)],48),'steel'); tooth=Part(ext(circ2(40)-circ2(20.4)-sum([rect2(7,5,0,(20,0)).rotate(a) for a in(0,90,180,270)],CrossSection()),1.6,65.2),'steel_dark')
wa=Part(tube(26,16.2,1.0,184.3),'steel'); wb=Part(tube(22,16.2,.8,185.5),'textolite' if 'textolite' in MATS else 'plastic_black'); wc=Part(tube(20,13.2,.9,187.0),'steel'); clipE=Part(ext(circ2(18)-circ2(11.6)-rect2(20,8.5,0,(10,0)),.95,204.5),'spring')
# ═════ сборка ═════
R0=-185.
with F.sub(T0):
    F.skip(1,'ASM',of=[3,4,5,6,7,9,11,13,14,15,16,18,20,21]); F.skip(2,'ALT',of=[3,4,5,7,9,16,18]); F.skip(8,'ALT',of=7); F.skip(10,'ALT',of=9); F.skip(12,'ALT',of=11); F.skip(17,'ALT',of=16); F.skip(19,'ALT',of=18)
    F.add(3,c1,ex=(0,0,0)); F.add(6,b4,Tr(0,0,-73),ex=(0,0,-55)); F.add(4,r2,Tr(0,YS,ZR0),ex=(0,30,130)); F.add(5,l3,ex=(0,-10,320)); F.add(7,s5,ex=(0,0,350)); F.add(9,h6,ex=(0,0,400)); F.add(11,b7,ex=(0,90,440)); F.add(13,s7,ex=(0,60,500))
    F.add(14,c8,ex=(0,2*R0+60,-200)); F.add(14,c8b,ex=(0,2*R0+60,-130)); F.per(14,2,'задняя крышка: корпус отдельно от колпачка с кольцом и винтами — как в выносе чертежа'); F.add(15,b9,Tr(0,0,190.65),ex=(0,2*R0+60,-300)); F.add(18,bx,ex=(0,R0,90)); F.add(20,c12,ex=(0,R0,110)); F.add(16,r10,ex=(0,R0,365))
    kit=[(snap,I(),(0,R0,50)),(stopc,I(),(0,R0,70)),(hooks,I(),(0,R0,170)),(cupw,I(),(0,R0,190)),(tooth,I(),(0,R0,210)),(wa,I(),(0,R0,395)),(wb,I(),(0,R0,410)),(wc,I(),(0,R0,425)),(clipE,I(),(0,R0,430))]
    for sg,p in zip((1,-1),RR): kit+=[(rod13,Tr(*p,0),(0,R0-75-12*sg,200)),(w13,Tr(*p,201.05-1.0),(0,R0-75-12*sg,240)),(n13,Tr(*p,201.05-1.0+w13.info['h']),(0,R0-75-12*sg,260))]
    # крепление стартера: сверху две шпильки М12 в резьбе картера маховика рис. 21, снизу болт из проёма картера (голова в зазоре 16 мм перед венцом), гайки спереди
    w12s,n12=fast.spring_washer(12),fast.nut(12); hw=w12s.info['h']; ZL=-7.22      # ZL — передняя плоскость картера маховика
    st12=fast.stud(12,-ZL+12+hw+n12.info['h']+2.5,b_in=17.5,b_out=24); b12=fast.bolt(12,45)      # нижний болт длиннее: поверх гайки фланца на него ложится наконечник провода «массы» рис. 55 со своей гайкой
    for i,p in enumerate(BT):
        lo=i==2; e1=30. if lo else 62.; q=Tr(*p,ZL) if not lo else Tr(*p,ZL)@Rx(180)
        kit+=[(b12 if lo else st12,q,(0,0,-120) if lo else (0,0,-90)),(w12s,Tr(*p,12.02),(0,0,e1)),(n12,Tr(*p,12.02+hw),(0,0,e1+22))]
    for d,t,e in kit: F.add(21,d,t,ex=e)
    F.per(21,len(kit),'Рис. 53: «Крепежные детали» (комплект ×1) собраны из %d предметов чертежа: стопорное кольцо и упор хода шестерни, пружина, чашка, зубчатая шайба, три шайбы и стопор якоря, две стяжные шпильки с шайбами и гайками; плюс крепление стартера к картеру маховика (на чертеже не показано, отдельной строки нет): две шпильки и болт М12, три шайбы и гайки'%len(kit))
    F.port('плюс',Tr(0,YS+16,ZR0+86.2),'верхний болт М10 тягового реле: наконечник кабеля от АКБ под наружную гайку; +Z вперёд',d=10.); F.port('управление',[Tr(17,YS,ZR0+86),Tr(-17,YS,ZR0+88)],'болт М5 и ножевой вывод 9,5 обмотки реле (клемма 50); +Z вперёд',d=5.)
    F.port('шестерня стартера',Tr(0,0,-20),'задний торец шестерни m=3, z=10 в исходном положении; ход к венцу 21 мм назад (−Z рамки)',m=3.,z=10); F.port('масса',Tr(*BT[2],12.),'фланец стартера: нижнее ухо, сюда и гайка крепления; +Z вперёд',d=12.); F.port('стартер болты',[Tr(*p,12.) for p in BT],'три уха фланца толщиной 12: плоскости под гайки/головки М12',d=12.,h=12.)
F.view=dict(dir='-128,18',ex=1.0)
F.notes+=['Рис. 53: построен вариант AZJ3385; строки второго варианта (AZJ3124) отмечены как взаимозаменяемые','Рис. 53: щётки и пружины (по одной строке ×1) — комплекты на четыре щётки; в корпусе с обмоткой через окна видны катушки возбуждения и полюса','Рис. 53: фланец с тремя ушами — по отверстиям заднего листа рис. 2 (на чертеже каталога два уха); внутренности реле и муфты свободного хода (пять роликов с пружинами) приняты по типовой схеме','Рис. 53: длины узлов вдоль оси приняты по пропорциям чертежа и посадочным местам рис. 2, 21, 4']
F.save()
