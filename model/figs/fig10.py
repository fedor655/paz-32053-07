"""Рис. 10 — топливные фильтры: тонкой очистки (слева на кронштейне у площадок блока x=±48, над регулятором ТНВД, вход — вперёд по ходу) и грубой очистки (на стенке правого лонжерона)."""
import sys,os; sys.path.insert(0,os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from registry import *; import hyd,sdf; from sdf import *; from layout import *
F=Fig(10)
# ════════ фильтр тонкой очистки: ось Z, z=0 — плоскость нижней бобышки, −Y — наружу от двигателя ════════
TF=ENGINE@Tr(0,184,366)@Rz(180)             # слева между 2-й и 3-й форсункой: корпус на 28 мм выше крышки корректора ТНВД, верхнее ушко — сзади, под штуцером 3-й форсунки
R0,HB=47.0,142.0; SQ=[(38,38),(-38,38),(-38,-38),(38,-38)]; BI,BO=1.5,14.0        # корпус Ø94; шпильки; кольцо, ушко
YB,TE=22.0,12.0; EAR=[(62.,16.),(-62.,16.),(62.,58.)]                               # ушки по бокам корпуса: привалочная плоскость, толщина, отверстия М10 (x,z)
flo=lambda off=0.: flange_outline(SQ,18,body=107,hull=True).offset(off)
PGX=(23.,-21.)                                # пробка слива
BX,BZ=-60.0,66.0                            # бобышка входа: торец по −X — перпендикулярно оси ушек, как на чертеже
def body1():
    s=sunion(srev([(0,9),(38,9),(R0,18),(R0,136),(0,136)],r=2),sprism(flo(),12,HB-12,r=1),k=4)
    s=sunion(s,*[scyl(18,20,HB-20,r=2).mv(x,y,0) for x,y in SQ],k=3)
    s=sunion(s,scyl(27,24,0,r=1),scyl(24,26,0,r=1).mv(*PGX,0),ssweep([(PGX[0],PGX[1],10),(PGX[0]*.97,PGX[1]*.97,30),(PGX[0]*.72,PGX[1]*.72,54)],[24,24,18],up=(1,1,0)),k=6)                       # нижние бобышки: выход (центр) и пробка слива (прилив по стенке)
    s=sunion(s,scyl(28,24,0,r=1).tf(frame((BX,0,BZ),(1,0,0))),k=5)
    s=s.core(srev([(0,15),(39,15),(42.5,19),(42.5,150),(0,150)]))
    m=s.face(HB).face(Rx(180)).cast(res=1.7); ear=[]
    for x,z in EAR:                                                                   # ушко — плоская проушина с косынкой к стенке
        g=1 if x>0 else -1; ear.append(tf(hull(cyl(23,TE,c=1),box(6,30 if z>50 else 26,TE,at=(-g*(abs(x)-38),-1 if z>50 else 1,0),a='ccl')),frame((x,YB-TE,z),(0,1,0),(1,0,0)))); ear.append(hull(box(6,2,16,at=(g*47,YB-TE+1,z),a='ccc'),box(3,20,12,at=(g*42.5,YB-TE-10,z),a='ccc')))
    ax=lambda d,h,z0=0.: cyl(d,h,z0,n=28); cv=union(cyl(84.9,200,19),cyl(76,30,15.2)); m=union(m,union(ear)-cv)
    m=diff(m,[tf(cyl(10.8,30,-15,n=20),frame((x,YB-5,z),(0,1,0))) for x,z in EAR])
    m=diff(m,[tf(union(fast.tap(8,1.25,18),cyl(6.6,2,-1.9,n=16)),Tr(x,y,HB-17.75)) for x,y in SQ],[tf(fast.tap(14,1.5,15),Tr(0,0,-.05)@Tr(0,0,0)),fast.tap(14,1.5,15).translate((*PGX,.05)),tf(fast.tap(14,1.5,15),frame((BX-.05,0,BZ),(1,0,0)))],
        cyl(8,30,0,n=16),cyl(8,22,0,n=16).translate((*PGX,0)),tf(cyl(8,40,0,n=16),frame((BX,0,BZ),(1,0,0))))
    m=union(m,tube(20,11,10,12)+tube(30,19,3,14.5))                                   # посадочная горловина элемента вокруг выхода
    return Part(diff(m,cyl(10.5,40,8,n=20)),'alu_cast')
B1=body1()
gk=Part(ext(flo(-.4)-circ2(86)-CrossSection.batch_boolean([circ2(9,p) for p in SQ],OpType.Add),1.0),'paronite',h=1.0)
CX,CY,HC=-24.0,4.0,27.0                           # бобышка болта штуцера на крышке
def cover1():
    """крышка: фланец по контуру корпуса, над ним плоский круглый поддон, четыре столбика под шпильки, высокая бобышка штуцера"""
    s=sunion(sprism(flo(),8,0,r=1),k=1); s=sunion(s,srev([(0,5),(49,5),(48,13.5),(40,14.5),(0,15.5)],r=1.2),k=1.2)
    s=sunion(s,*[scyl(18.5,16,0,r=1).mv(x,y,0) for x,y in SQ],scyl(22,HC,1,r=1).mv(CX,CY,0),*[sbox(11,5,6.5,r=1,at=(48*math.cos(a),48*math.sin(a),4.5),a='ccl') if abs(math.cos(a))>.5 else sbox(5,11,6.5,r=1,at=(48*math.cos(a),48*math.sin(a),4.5),a='ccl') for a in np.radians([0,90,180,270])],k=1.5)
    s=s.core(srev([(0,-1),(41,-1),(40,9),(36,10.5),(0,11.5)])); m=s.face(Rx(180)).face(Tr(CX,CY,HC),D=26).cast(res=1.4)
    m=union(m,cyl(12,15,-2.45),cyl(16,9,8).translate((CX,CY,0)))                          # упор элемента, прилив под резьбу
    return Part(diff(m,[cyl(8.8,40,-5,n=20).translate((x,y,0)) for x,y in SQ],tf(fast.tap(10,1,17,.3),Tr(CX,CY,HC-16.95)),[cyl(17.5,20,16,n=24).translate((x,y,0)) for x,y in SQ],cyl(5,40,-1,n=12).translate((CX,CY,0))),'alu_cast')
C1=cover1()
def element():
    """бумажный элемент в перфорированном картонном кожухе: завальцованные крышки, штора-гармошка, внутренняя трубка"""
    D,H=80.0,126.0; hs=[tf(cyl(5.5,8,-4,n=10),frame((D/2*math.cos(a),D/2*math.sin(a),z),(math.cos(a),math.sin(a),0))) for i in range(10) for a in [math.radians(36*i)] for z in ((22,58,94) if i%2 else (40,76))]
    sh=diff(tube(D,D-1.6,H-4,2),union(hs)); n=36; r=lambda i: 37.5 if i%2 else 20.5
    star=CrossSection([[(r(i)*math.cos(math.pi*i/n),r(i)*math.sin(math.pi*i/n)) for i in range(2*n)]]); star=star-star.offset(-.7,JoinType.Miter,3); pap=ext(star,H-9.8,4.9)
    it=diff(tube(37,35.6,H-9.8,4.9),union([tf(cyl(5,60,-30,n=8),Tr(0,0,z)@Rz(a)@Rx(90)) for z in range(15,112,16) for a in(0,60,120)]))
    cap=lambda hole: rev([(hole,0),(D/2-.6,0),(D/2+.9,1.2),(D/2+.9,6),(D/2+.1,6),(D/2+.1,2.2),(33,2.2),(28,4.6),(hole,4.6)] if hole else [(0,3.2),(27,3.2),(31,0),(D/2-.6,0),(D/2+.9,1.2),(D/2+.9,6),(D/2+.1,6),(D/2+.1,1.6),(31.5,1.6),(28,4.8),(0,4.8)])
    ring=tube(24.1,20.1,3.4,.6)                                                               # уплотнитель горловины
    return asm(('Кожух перфорированный',sh,'cardboard' if 'cardboard' in MATS else 'felt',(110,0,0)),('Штора бумажная',pap,'paper' if 'paper' in MATS else 'gasket'),('Трубка внутренняя',it,'zinc',(0,0,-150)),('Крышка нижняя',cap(12.1),'zinc',(0,0,-45)),('Крышка верхняя',tf(cap(0),Tr(0,0,H)@Rx(180)),'zinc',(0,0,50)),('Кольцо уплотнительное',ring,'rubber',(0,0,-75)))
EL=element()
bb=hyd.banjo_bolt(14,h=BO,t=BI); r9=fast.seal_washer(14.3,24.4,BI,'copper'); r13=fast.seal_washer(14.3,24.4,BI,'alu')
def sleeve_(): return Part(diff(tube(20,14.3,BO,c=.5,ci=.5),tf(cyl(6.5,30,-15,n=14),Tr(0,0,BO/2)@Ry(90)),tf(cyl(6.5,30,-15,n=14),Tr(0,0,BO/2)@Rx(90))),'zinc')
sl=sleeve_()
P1=Rx(180); PI=frame((BX,0,BZ),(-1,0,0),(0,-1,0)); PC=Tr(CX,CY,HB+1+HC); pg=Tr(*PGX,0)@Rx(180)
def banjo(T,bolt,ringu,slv,ringd,ex,u):
    """стык поворотного угольника на бобышке T: кольцо 13, втулка (внутри ушка трубки рис. 9), кольцо 9, болт"""
    n=np.asarray(ex,float); F.add(ringd,r13,T,ex=n+u*22); F.add(slv,sl,T@Tr(0,0,BI),ex=n+u*44); F.add(ringu,r9,T@Tr(0,0,BI+BO),ex=n+u*66); F.add(bolt,bb,T@Tr(0,0,2*BI+BO),ex=n+u*105)
with F.sub(TF):
    F.add(5,B1); F.add(18,EL,Tr(0,0,17.7),ex=(-150,130,0)); F.add(6,gk,Tr(0,0,HB),ex=(0,0,60)); F.add(7,C1,Tr(0,0,HB+1),ex=(0,0,130))
    st=fast.stud(8,29,b_in=14,b_out=20); w8=F.P(11); n8=F.P(10); at=[Tr(x,y,HB+17) for x,y in SQ]
    F.add(12,st,[Tr(x,y,HB) for x,y in SQ],ex=(0,0,215)); F.add(11,w8,at,ex=(0,0,255)); F.add(10,n8,[t@Tr(0,0,w8.info['h']) for t in at],ex=(0,0,275))
    banjo(P1,15,13,16,17,(0,0,-20),np.array([0,0,-1.])); banjo(PI,15,13,16,17,(-20,0,0),np.array([-1.,0,0]))
    F.add(13,r9,pg,ex=(0,0,-42)); pl=hyd.plug(14,L=13); F.add(14,pl,pg@Tr(0,0,BI),ex=(0,0,-85))
    r4=fast.seal_washer(10.3,18,BI,'copper'); hb5=hyd.banjo_bolt(10,P=1,h=10,t=BI,L=26)
    F.add(8,r4,PC,ex=(0,0,185)); F.add(9,hb5,PC@Tr(0,0,3*BI+BI*0+10+0),ex=(0,0,225))
    F.port('фто вход',PI,'бобышка входа корпуса, М14×1,5: кольцо 1,5, ушко 14 мм с отверстием Ø20,3 (внутри — втулка поз. 12), кольцо 1,5, болт поз. 11 уже стоит',d=14,P=1.5,t=BI,h=BO)
    F.port('фто выход',P1,'нижняя бобышка выхода к ТНВД, устройство то же',d=14,P=1.5,t=BI,h=BO)
    F.port('фто слив',PC,'крышка, М10×1: кольцо поз. 4 (1,5), прокладка 1,5, ушко 10 мм перепускной трубки, прокладка 1,5, болт поз. 5 стоит',d=10,P=1,t=BI,h=10.)
    F.port('фто кронштейн',Tr(0,YB,0)@frame((0,0,0),(0,1,0),(1,0,0)),'привалочная плоскость ушек корпуса, +Z к двигателю'); F.port('фто кронштейн болты',[frame((x,YB,z),(0,1,0)) for x,z in EAR],'три отверстия Ø10,8 в боковых ушках, толщина ушка 12',d=10,t=TE)
    F.port('фто пробка',pg@Tr(0,0,BI+pl.info['h']),'пробка слива отстоя')
# ════════ фильтр грубой очистки: z=0 — плоскость стыка корпуса со стаканом, −Y — от лонжерона ════════
YP=62.0; TG=Tr(-575,-LON_WEB-.05-YP,752); E4=[(R_*math.cos(math.radians(a)),R_*math.sin(math.radians(a))) for R_ in[60.0] for a in(40,140,220,320)]
IN2,OUT2=(-2.,-27.),(6.,14.); HI,HO=30.0,36.0; MT=[(-28.,46.),(28.,46.)]
def body2():
    s=sunion(sprism(circ2(108),12,0,r=1.5),*[scyl(20,16,0,r=1).mv(x,y,0) for x,y in E4],k=4); s=sunion(s,srev([(0,8),(40,8),(34,17),(0,17)],r=2),k=3)
    s=sunion(s,scyl(27,HI,2,r=1.2).mv(*IN2,-2),scyl(29,HO,2,r=1.2).mv(*OUT2,-2),sbox(30,16,17,r=4,at=(-20,-10,10),a='ccl'),k=4)       # приливы каналов
    pl=sprism(poly2([(-42,.4),(42,.4),(42,34),(28,60),(-28,60),(-42,34)],8),11,-11,r=1).tf(frame((0,YP,0),(0,1,0),(-1,0,0)))
    s=sunion(s,pl,sgusset(26,30,8).tf(Tr(-26,YP-10,10)@Rz(-90)),sgusset(26,30,8).tf(Tr(26,YP-10,10)@Rz(-90)),sbox(60,24,12,r=2,at=(0,YP-14,0),a='ccl'),k=4)
    s=sunion(s,scyl(91.5,12,-10,r=1.5),k=2)
    s=s.core(srev([(0,-14),(39,-14),(39,2),(30,9),(0,9)]))
    m=s.face(frame((0,YP,0),(0,1,0))).cast(res=1.8); rc=ext(rect2(30,5,1)+rect2(5,24,1,(-14,0))+rect2(5,24,1,(14,0)),5,-3)            # облегчение «I» на лице фланца
    m=union(m,cyl(26,14.5,-4.5)); m=diff(m,torus(94.8,3.6,-1.9),box(300,300,2.3,at=(0,0,-2.25),a='ccl')-cyl(99,9,-5),[cyl(8.8,60,-20,n=20).translate((x,y,0)) for x,y in E4],[tf(cyl(11,40,-20,n=22),frame((x,YP,z),(0,1,0))) for x,z in MT],[cyl(17,20,16,n=20).translate((x,y,0)) for x,y in E4],tf(rc,frame((0,YP-12,18),(0,-1,0),(1,0,0))))
    for (x,y),h in((IN2,HI),(OUT2,HO)): m=diff(m,tf(fast.tap(14,1.5,15),Tr(x,y,h-14.95)),cyl(9,h+10,-6 if h==HO else 4,n=16).translate((x,y,0)))
    ar=poly2([(-8,-1.3),(1,-1.3),(1,-3.6),(8,0),(1,3.6),(1,1.3),(-8,1.3)]); m=union(m,[tf(ext(ar,2.2),Tr(x,y,15.6)@Rz(a)) for x,y,a in((25,-3,-60),(17,-20,150))])      # литые стрелки «вход — выход»
    m=diff(m,tf(fast.tap(12,1.5,13),Tr(0,0,-4.55)),cyl(5,30,-6,n=12).translate((-33,0,0)),cyl(5,30,-6,n=12).translate((33,0,0)))
    return Part(m,'alu_cast')
B2=body2(); DG=101.0; HG=108.0
or98=Part(torus(94.8,3.5,0),'rubber'); 
def glass_():
    """штампованный стакан: отбортованный верх с четырьмя ушками, дно со сливной бобышкой"""
    t=1.5; ear=flange_outline(E4,17,body=120,hull=False); fl=ext(ear-circ2(DG-2*t),2.2,-2.2); w=rev_sheet([(DG/2+5,-1.1),(DG/2+.2,-1.1),(DG/2-t/2,-3.5),(DG/2-t/2,-HG+12),(DG/2-13,-HG+t/2),(14,-HG+t/2),(12,-HG-3),(0,-HG-3)],t,3)
    b=diff(tube(24,11,14,-HG-3.8),tf(fast.tap(12,1.5,20),Tr(0,0,-HG-3.85)),w); s=union(fl,w); return asm(('Стакан',split(diff(s,[cyl(8.8,9,-6,n=20).translate((x,y,0)) for x,y in E4],cyl(12.4,40,-HG-20)))[0],'zinc_white'),('Бобышка сливная',split(b)[0],'zinc_white',(0,0,-35)))
G2=glass_()
ds=Part(diff(rev_sheet([(0,0),(26,0),(30,-3),(38.5,-3)],1.4,1.5),cyl(12.3,9,-4),[tf(cyl(5.2,12,-6,n=12),Rz(a)@Tr(17.2,0,0)) for a in range(0,360,45)]),'zinc')
def refl():
    """отражатель: конус с сеткой из тонких рёбер, шестигранник и резьбовой хвостовик М12"""
    c=rev_sheet([(10,-14),(14,-20),(39,-46),(42,-52)],1.4,3); rb=[tf(hull(box(1,1.0,1.6,at=(14.5,0,-20.6),a='cll'),box(1,1.2,1.4,at=(39,0,-46.2),a='cll')),Rz(a)) for a in range(0,360,9)]
    rg=[tube(2*r+1.4,2*r-.4,1.1,z) for r,z in((20,-26.4),(26,-32.6),(32,-38.9),(37,-44.0))]; hx=hexp(17,14,-14,both=True); m_=union(c,hx,cyl(20,2,-16),fast.rod(12,1.5,14).translate((0,0,-1))); return asm(('Отражатель',m_,'zinc'),('Сетка',diff(union(rb+rg),m_),'brass',(0,0,-30)))
RF=refl()
def wingplug():
    b=union(cyl(12.6,3,0),cyl(19,2.4,0,c=.4),cyl(12,9,2)); w=[hull(box(6,5,8,at=(sg*4,0,3.5),a='ccl'),tf(cyl(10,4.6,-2.3),frame((sg*19,0,14),(0,1,0)))) for sg in(1,-1)]; return Part(union(b-cyl(12.6,3,0) if False else b,w,fast.rod(12,1.5,13).translate((0,0,-12.7))),'zinc')
WP=wingplug(); r22=Part(tube(20,12.3,2,c=.4),'rubber',h=2.0)
with F.sub(TG,ex=(1200,40,430)):
    F.add(21,B2); F.add(22,or98,Tr(0,0,-1.9),ex=(0,0,-45)); F.add(23,ds,Tr(0,0,-4.55-.75),ex=(0,0,-85)); F.add(24,RF,Tr(0,0,-4.55-1.5),ex=(0,0,-125)); F.add(25,G2,ex=(0,0,-205))
    b30=F.P(27); F.add(27,b30,[Tr(x,y,-2.2)@Rx(180) for x,y in E4],ex=(0,0,-262)); at=[Tr(x,y,16) for x,y in E4]; F.add(11,w8,at,ex=(0,0,40)); F.add(10,n8,[t@Tr(0,0,w8.info['h']) for t in at],ex=(0,0,65))
    Pp=Tr(0,0,-HG-3.8)@Rx(180); F.add(26,r22,Pp,ex=(0,0,-232)); F.add(28,WP,Pp@Tr(0,0,2),ex=(0,0,-275))
    PO=Tr(*OUT2,HO); banjo(PO,19,13,20,17,(0,0,20),np.array([0,0,1.]))
    F.port('фго вход',Tr(*IN2,HI),'передняя бобышка крышки, М14×1,5: сюда ввёрнут штуцер поз. 30 рис. 9 с прокладкой, на нём угольник от муфты 37',d=14,P=1.5)
    F.port('фго выход',PO,'задняя бобышка: кольцо 1,5, ушко 14 мм с отверстием Ø20,3 (внутри — втулка поз. 16), кольцо 1,5, болт поз. 15 уже стоит',d=14,P=1.5,t=BI,h=BO)
    F.port('фго крепление',frame((0,YP,0),(0,1,0),(1,0,0)),'привалочный фланец к стенке правого лонжерона, +Z к лонжерону'); F.port('фго крепление болты',[frame((x,YP-12,z),(0,-1,0)) for x,z in MT],'отверстия Ø11, толщина фланца 12; крепёж в каталоге на рис. 9, 10 не указан',d=10,t=12.)
# ════════ строки «в сборе» и третий болт ════════
P11=port(11,'насос вход'); F.add(15,bb,P11[0]@Tr(0,0,2*2.5+12.0),ex=(-90,0,0)) if P11 is not None else None
F.port('болт подкачивающего насоса',P11[0],'третий болт поз. 11 ввёрнут во вход подкачивающего насоса; прокладки (2,5) и угольник — рис. 9',t=2.5,h=12.0)
F.per(27,4,'Рис. 10: в каталоге болт поз. 23 М8×30 — 1 шт., но ушек у стакана 4, а гаек и шайб поз. 6, 7 — по 8 (4 на тонком, 4 на грубом фильтре): поставлены 4 болта')
F.skip(1,'ASM',of=[21,22,23,24,25,26,27,28,19,20]); F.skip(2,'ASM',of=[5,6,7,8,9,10,11,12,13,14,15,16,17,18]); F.skip(3,'ASM',of=[5,12,14]); F.skip(4,'ASM',of=[7,8,9])
F.notes+=['Рис. 10: размеры фильтров сняты по чертежу относительно крепежа М8 и кольца 98 (корпус тонкой очистки Ø94×185, стакан грубой Ø101×108)','Рис. 10: защитные втулки поз. 12 и 16 показаны на своём месте — внутри ушек трубок рис. 9, вокруг болтов поворотных угольников','Рис. 10: место фильтра грубой очистки на стенке правого лонжерона (X=−575) и его высота приняты: в каталоге рамы кронштейна нет','Рис. 10: из трёх болтов поз. 11 два держат трубки фильтра тонкой очистки, третий — угольник на входе подкачивающего насоса']
F.view=[dict(dir='49,32',ex=1.0,only='5,6,7,8,9,10,11,12,13,14,15,16,17,18',crop=(0,0,.62,1)),dict(dir='-50,32',ex=1.0,only='21,22,23,24,25,26,27,28,19,20',crop=(.62,0,1,1))]
F.save()
