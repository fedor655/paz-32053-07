"""Рис. 28 — задний мост: сварной картер-банджо с цапфами и фланцами тормозов, полуоси, крепёж редуктора и полуосей, сапун, пробки.
Оси рисунка — оси моста: X вперёд, Y влево, Z вверх, начало в середине моста (REAR_AXLE). Сам редуктор (поз. 4) — рис. 29."""
import sys,os; sys.path.insert(0,os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from registry import *; from rot import *; from sdf import *; from layout import *
F=Fig(28); F.base=REAR_AXLE; F.dups()
PY=frame((0,0,0),(0,1,0),(1,0,0)); PN=frame((0,0,0),(0,-1,0),(1,0,0)); PX=PLANES['yz']; SIDES=((1,PY),(-1,PN))      # местная Z → влево, вправо, вперёд (x→Y,y→Z)
def pol(r,a,z=0): return (r*math.cos(math.radians(a)),r*math.sin(math.radians(a)),z)
# ── размеры ──
XF=68.; RR,RO,RST=229.,193.,207.                                 # кольцо под редуктор: привалочная плоскость X, наружный радиус, окно, радиус шпилек
ANG=[s*a for a in(13,33,51,68,100,118,138,168) for s in(1,-1)]; GUIDE=[a for a in ANG if abs(a) in(51,138)]     # шпильки (от +Y к +Z), из них 4 направляющие
HX,HZ=57.,58.                                                    # полуширина (X) и полувысота (Z) чулка
YB,YS,YE=745.,781.,1010.                                         # |Y|: привалочная плоскость фланца тормоза; упор внутреннего подшипника; конец цапфы
YR=759.; YO=970.; YH=1014.; RS=78.; RFL=94.                               # уступ под кольцо манжеты; упор наружного подшипника под гайку; торец ступицы; радиус шпилек полуоси
ZIG=[LON_Y-69,LON_Y,LON_Y+69]                                    # зиги на верхней полке
XPD=-71.; QPD=[(252.,66.),(318.,34.),(286.,-58.)]            # площадка под кронштейн разжимного кулака позади моста: плоскость X, болты М14 (|Y|, Z)
# ── картер: сварная балка ──
TOP=[(150,178),(188,152),(222,129),(255,109),(290,91),(330,75),(370,64.5),(410,59.4),(450,HZ),(722,HZ)]
def contour(off=0,y1=722.):
    """вид спереди: кольцо банджо с плавным переходом в чулки"""
    a=np.linspace(math.atan2(178,150),pi/2,9)[1:]; T=[(233*math.cos(t),233*math.sin(t)) for t in a[::-1]]+TOP; T=[(y,z) for y,z in T if y<y1]+[(y1,HZ)]; up=[(-y,z) for y,z in T[:0:-1]]+T
    c=poly2(up+[(y,-z) for y,z in up[::-1]]); return c.offset(off,JoinType.Round,2,48) if off else c
DOME=lambda a,b,n=15: [(a*math.sin(t),-80-b*math.cos(t)) for t in np.linspace(0,pi/2,n)]      # задний колпак — эллипсоид за плоскостью X=−80
def beam():
    arms=sprism(contour(0,640.),2*HX,-HX,19).tf(PX); bx=rect2(2*HX,2*HZ,19)
    neck=sunion(*[sloft([(590,bx),(721,bx)]).tf(P) for _,P in SIDES])      # короб идёт до самого фланца; круглая шейка цапфы выступает из его граней (на чертеже — полукруглые наплывы на каждой грани)
    drum=srev([(0,-82),(213,-82),(217.5,-76),(233,20),(233,52),(0,52)]).tf(PX); dome=srev(DOME(207,127)+[(207,-66),(0,-66)]).tf(PX)
    s=sunion(sunion(arms,drum,k=12),dome,neck)
    s=sunion(s,scyl(31,30,100,1.5).mv(0,-238),scyl(46,24,-242,2.5).mv(-12,0),scyl(40,24,-22,2).tf(LV),*[sbox(116,152,14,4,at=(0,sg*LON_Y,-61.5)) for sg in(1,-1)],k=3)      # бобышки сапуна и пробок, площадки рессор
    ci=sprism(contour(-10.5,672.),2*(HX-10.5),-HX+10.5,10).tf(PX); cd=srev([(0,-76),(198,-76),(222,20),(222,60),(0,60)]).tf(PX); cc=srev(DOME(199.5,119.5)+[(199.5,-60),(0,-60)]).tf(PX)
    return s.core(sunion(ci,cd,cc,k=4))
_u=unit((-1,1,0)); LZ=15.                                         # контрольная пробка: ось под 45° назад-влево на высоте LZ
_t=np.linspace(0,pi/2,900); _r=207*np.sin(_t); _k=_r>LZ; _i=np.argmin(np.abs(np.sqrt(_r[_k]**2-LZ**2)-80-127*np.cos(_t[_k]))); LL=float(np.hypot(np.sqrt(_r[_k][_i]**2-LZ**2),80+127*np.cos(_t[_k][_i]))); LV=frame(_u*(LL+5)+np.array([0,0,LZ]),_u,(0,0,1))      # торец бобышки на колпаке
body=beam().cast(res=4,tris=13000); far=SDF(beam().n).cast(res=8,tris=1500)      # тело и упрощённый вид издали (без полости)
# цапфы и фланцы тормозов — точные тела вращения
def spindle():
    p=[(0,652),(54,652),(60.5,658.5),(65.5,667),(69,679),(71,693),(71.6,708),(72.5,717.5),(72.5,YB-15),(101.5,YB-15),(103,YB-13.5),(103,YB-1.5),(101.5,YB),(67,YB),(69,YR-3),(71,YR-1.2),(69.8,YR),(47.5,YR),(46,YR+1.5),(46,YS-6.5),(44.6,YS-5),(43.5,YS-3.6),(42.5,YS-2.6),(42.5,918),(41.6,919.5),(40,921),(36.8,923),(36.8,925),(37.5,926),(37.5,YO-7),(36,YO-6),(36,YO-4),(0,YO-4)]
    s=union(rev(p,48),fast.rod(75,2,YE-YO+4.2,c1=1.6).translate((0,0,YO-4.2))); s=diff(s,box(9,12,YE-YO+12,(37.5+4.5-5.5,0,YO-10),a='ccl'))      # паз под замочную шайбу
    return drill(s,[pol(86.5,22.5*i,YB) for i in range(16)],14,18)
sp=spindle(); bore=rev([(0,640),(44,640),(44,680),(31,697),(31,YE-3),(33,YE+1),(0,YE+1)],48)      # проход полуоси Ø62
slot_up=lambda P: P@Rz(90 if P is PN else -90)                   # паз цапфы — вверх
def weld(P,d=7): return pipe(P,d,r=0,n=6)
def seams():
    """сварные швы: стык верхней и нижней половин, клиновые вставки у кольца, кольцо, задний колпак"""
    w=[]
    for s in(1,-1):
        w+=[weld([(HX,s*y,0) for y in(652,338)],6.5),weld([(-HX,s*y,0) for y in(652,338)],6.5)]
        for z in(1,-1): w+=[weld([(HX,s*338,0),(HX,s*216,z*51)],6.5),weld([(-HX,s*338,0),(-HX,s*213,z*51)],6.5)]
        w.append(tf(torus(2*71.6,7,718,n=36,m=6),PY if s>0 else PN))
    w+=[tf(torus(2*RR+1.5,8,53,n=64,m=6),PX),tf(torus(2*208,8,-82.5,n=64,m=6),PX)]; return w
ring=tf(rev([(RO,49),(RR-1,49),(RR,50),(RR,XF-2.2),(RR-2.2,XF),(RO+1.5,XF),(RO,XF-1.5)],80),PX)
zigs=[tf(hull(ext(slot2(82,14),4,HZ-2),ext(slot2(77,9),7.5,HZ-2)),Tr(0,s*y,0)) for s in(1,-1) for y in ZIG]
body=diff(union(body,ring,[tf(sp,slot_up(P)) for _,P in SIDES],seams(),zigs),[tf(bore,P) for _,P in SIDES])
stF=[frame((XF,RST*math.cos(math.radians(a)),RST*math.sin(math.radians(a))),(1,0,0),(0,0,1)) for a in ANG]
hole14=rev([(0,-60),(6.55,-60),(6.55,-.7),(7.4,.1),(7.4,1),(0,1)],16); T0=frame((XF,RST,0),(1,0,0)); DR=Tr(-12,0,-242)@Rx(180); BR=Tr(0,-238,130)
body=diff(body,[tf(hole14,t) for t in stF],tf(hole14^cyl(20,16,-14),T0),tf(cyl(2*RO-.2,60,20),PX),[tf(cyl(200,30),Tr(0,sg*LON_Y,-61)@Rx(180))^box(240,200,40,(0,sg*LON_Y,-61),a='cch') for sg in(1,-1)])
body=diff(body,tf(fast.tap(24,1.5,22).translate((0,0,-21.9)),DR),tf(cyl(22.6,20,-41),DR),tf(fast.tap(16,1.5,24).translate((0,0,-23.9)),BR),tf(cyl(14.6,40,-60),BR),tf(fast.tap(20,1.8,20).translate((0,0,-19.9)),LV),tf(cyl(18,20,-38),LV),[tf(cyl(D,20,.0),t) for D,t in((32,BR),(42,LV),(50,DR))])      # торцы бобышек
# площадки под кронштейны разжимных кулаков (рис. 41 поз. 6): накладки 14 мм на задней стенке балки, обваренные по контуру
_pc=poly2([(238,-78),(262,-82),(338,-52),(338,52),(262,82),(238,86)],9); PB={}
for s_ in(1,-1):
    T=frame((-HX,0,0),(-1,0,0),(0,s_,0)); c=_pc if s_<0 else _pc.mirror((0,1)); c=c if abs((T@np.array([250.,30,0,1]))[2]-30)<1 else c.mirror((0,1))
    pd=tf(union(ext(c,-XPD-HX),hull(ext(c.offset(5),.5),ext(c.offset(.5),5))),T); q=[frame((XPD,s_*y,z),(-1,0,0),(0,s_,0)) for y,z in QPD]; tp=[tf(fast.tap(14,1.5,21).translate((0,0,-20.9)),t) for t in q]
    PB[s_]=diff(pd,body,*tp); body=diff(body,tp); PB[s_,'q']=q
# сварной картер разбирается на заготовки: верхняя и нижняя половины балки, кольцо, задний колпак, клиновые вставки, цапфы, фланцы тормозов, бобышки
def side(P,r0,r1,z0,z1,n=64): return tf(tube(2*r1,2*r0,z1-z0,z0,n=n) if r0 else cyl(2*r1,z1-z0,z0,n=n),P)
clean=lambda m,v=60: union([q for q in m.decompose() if q.volume()>v]).simplify(.03)
REG=[]                                                          # (имя, область, материал, вынос) — вырезаются по очереди
for s_,P in SIDES:
    REG.append(('Фланец тормоза',side(P,72.53,110,721.6,YB+3,48),'paint_frame',(0,s_*170,0))); REG.append(('Цапфа',side(P,0,110,721.6,1100),'steel',(0,s_*330,0)))
REG.append(('Кольцо под редуктор',side(PX,0,237,48.9,90,96),'paint_frame',(170,0,0)))
REG.append(('Бобышка контрольной пробки',tf(cyl(45,60,-26),LV),'paint_frame',tuple(_u*330))); REG.append(('Колпак задний',side(PX,0,237,-260,-78.4,96),'paint_frame',(-230,0,0)))
REG.append(('Бобышка сапуна',tf(cyl(36,40,-34),BR),'paint_frame',(0,0,230))); REG.append(('Бобышка сливной пробки',tf(cyl(51,40,-24),DR),'paint_frame',(0,0,-230)))
for s_ in(1,-1):
    for k in(1,-1): REG.append(('Вставка клиновая',tf(ext(poly2([(337.8,0),(208,54.2),(208,-54.2)]),40),frame((k*46.,0,0),(k,0,0),(0,s_,0))),'paint_frame',(k*120,s_*40,0)))
PC=[]
for nm,rg,mt,ex in REG: PC.append((nm,clean(body^rg),mt,ex)); body=body-rg
PC+=[('Половина балки верхняя',clean(body.trim_by_plane((0,0,1),0.)),'paint_frame',(0,0,130)),('Половина балки нижняя',clean(body.trim_by_plane((0,0,-1),0.)),'paint_frame',(0,0,-130))]+[('Площадка кронштейна кулака',PB[s_],'paint_frame',(-130,s_*40,0)) for s_ in(1,-1)]
spl=rev([(0,700),(72,700),(72,YB-15),(103,YB-15),(103,YB),(70,YB),(70,YR),(42.5,YR),(42.5,920),(37,920),(37,YE),(0,YE)],16)
F.add(2,asm(*PC,low=[(union(far,[tf(spl,P) for _,P in SIDES])-tf(cyl(2*RO,60,20),PX),'paint_frame')]))
# ── прокладка, шпильки и гайки редуктора ──
F.add(4,Part(ext(circ2(2*RR-3)-circ2(2*RO+3)-CrossSection.batch_boolean([circ2(15,pol(RST,a)[:2]) for a in [0]+ANG],OpType.Add),1),'paronite',h=1),PX@Tr(0,0,XF),ex=(318,0,0))
s7=fast.stud(14,54,b_in=17,b_out=30,P=1.5); s8=fast.stud(14,36,b_in=17,b_out=22,P=1.5); n5=fast.nut(14,1.5,kind='lock')
gi=[t for t,a in zip(stF,ANG) if a in GUIDE]; oi=[t for t,a in zip(stF,ANG) if a not in GUIDE]
F.add(8,s7,gi,ex=(105,0,0)); F.add(9,s8,oi,ex=(105,0,0)); XN=port(29,'шпильки картера',F.base,default=[Tr(84,0,0)])[0][0,3]
F.add(6,n5,[Tr(XN-XF,0,0)@t for t in stF],ex=(430,0,0))
# ── сапун, пробки ──
def breather():
    s=diff(union(fast.rod(16,1.5,20,c0=1.2).translate((0,0,-20)),hexp(24,11,both=True),cyl(12,22,10)),cyl(6,60,-21),[tf(cyl(3.2,30,-15,n=10),Tr(0,0,26)@Rz(60*i)@Rx(90)) for i in range(3)])
    k=diff(rev([(0,12.5),(8.4,12.5),(8.4,34),(7.4,35.5),(0,35.5)],24),cyl(13.4,30,3.5),cyl(12.06,20,13)); k=diff(rev([(0,13),(8.4,13),(8.4,34),(7.4,35.5),(0,35.5)],24),cyl(13.6,21,12),[box(2.4,20,4,at=(0,0,12.5),a='ccl').rotate((0,0,a)) for a in(0,90)])
    return asm(('Корпус',s,'zinc'),('Колпачок',union(k,[box(1,1.4,9,at=(6.35*math.cos(a),6.35*math.sin(a),18.5),a='ccl') for a in(.8,2.9,5.)]),'zinc',(0,0,30)),kind='plug')
F.add(7,breather(),BR,ex=(0,0,95))
def drainplug():
    """сливная пробка с магнитом: головка-бурт с шестигранником снаружи, магнит внутри"""
    s=union(fast.rod(24,1.5,15,c0=1.3).translate((0,0,-15)),cyl(34,4.5,0,c=.6),hexp(24,10,4.4)); return asm(('Пробка',s,'zinc'),('Магнит',cyl(16,9,-24,c=1),'steel_dark',(0,0,-30)),kind='plug',d=24)
F.add(3,drainplug(),DR,ex=(0,0,-110))
F.add(10,fast.plug_cone(20,14,sq=12),LV,mat='zinc',ex=tuple(_u*70))
# ── полуоси ──
A12=[30*i for i in range(12)]; CON=(30,150,270); TG=.8; TFL=12.; YI=34.                 # 12 шпилек, три из них с разжимными втулками; толщина прокладки и фланца; внутренний конец |Y|
FI,FO=YH+TG,YH+TG+TFL
def halfshaft():
    L=FI-YI; s=shaft([(52,62,dict(spline=(52,2.5),run=16)),(50,L-62+1)],centers=False).bodies[0][0]
    fl=rev([(0,L-14),(25,L-14),(25.8,L-8),(29,L-3),(34,L),(RFL-1.5,L),(RFL,L+1.5),(RFL,L+TFL-1.5),(RFL-1.5,L+TFL),(56,L+TFL),(51,L+TFL+3),(37,L+TFL+14),(34,L+TFL+15.5),(0,L+TFL+15.5)],72)
    s=diff(union(s,fl),[cyl(17,60,L-20).translate(pol(RS,a)) for a in A12 if a not in CON],[cyl(22.4,TFL+.02,L-.01,25.4).translate(pol(RS,a)) for a in CON],[cyl(10.6,60,L-20,n=16).translate(pol(RS,a)) for a in(105,285)],rev([(0,L+TFL+3),(8,L+TFL+6),(8,L+TFL+11),(11,L+TFL+15),(11,L+TFL+17),(0,L+TFL+17)],20),rev([(0,-1),(6,-1),(2.5,5),(2.5,9),(0,11)],16))
    return Part(s,'forged',proxy=diff(union(cyl(46.6,63),cyl(49.2,L-62,62),fl),[cyl(17,60,L-20).translate(pol(RS,a)) for a in A12 if a not in CON],[cyl(22.4,TFL+.02,L-.01,25.4).translate(pol(RS,a)) for a in CON]),kind='shaft')
hsf=halfshaft(); gk=Part(ext(circ2(2*RFL-2)-circ2(136)-CrossSection.batch_boolean([circ2(17,pol(RS,a)[:2]) for a in A12],OpType.Add),TG),'paronite',h=TG)
bush=Part(diff(cyl(22.3,TFL+2,0,25.65),cyl(16.4,40,-5),box(20,2.2,40,(12,0,-5))),'steel',h=TFL+2); s10=fast.stud(16,36,b_in=25,b_out=26,P=1.5); w14=fast.spring_washer(16,'N'); n13=fast.nut(16,1.5)
sw=port(29,'шлицы полуоси',F.base,default=[PN,PY])       # фаза шлицов полуосевых шестерён (левая, правая)
for (s,P),T in zip(SIDES,sw):
    x=vec(inv(P),T[:3,0]); az=math.degrees(math.atan2(x[1],x[0])); e=lambda v:(0,s*v,0)
    dz=((az+9)%18)-9; F.add(12,hsf,P@Tr(0,0,YI)@Rz(dz),ex=e(325)); F.add(16,gk,P@Tr(0,0,YH)@Rz(dz),ex=e(245))
    q=[P@Rz(dz)@Tr(*pol(RS,a,YH)) for a in A12]; F.add(11,s10,q,ex=e(105)); F.add(13,bush,[P@Rz(dz)@Tr(*pol(RS,a,FI)) for a in CON],ex=e(372))
    zf=lambda a: FO+2.0 if a in CON else FO; F.add(15,w14,[P@Rz(dz)@Tr(*pol(RS,a,zf(a)+.03)) for a in A12],ex=e(405)); F.add(14,n13,[P@Rz(dz)@Tr(*pol(RS,a,zf(a)+.05+w14.info['h'])) for a in A12],ex=e(440))
    if s>0: DZ=[dz]
    else: DZ.append(dz)
F.skip(1,'ASM',of=[2,4,6,7,8,9,11,12])
# ── посадочные места ──
F.port('площадка рессоры',[frame((0,s*LON_Y,-61),(0,0,-1),(1,0,0)) for s in(1,-1)],'низ чулка (левая, правая): фрезерованная площадка 116 (вдоль X) × 152 (вдоль Y) под подушку рессоры; рессора подвешена снизу',l=116,w=152,half_x=HX)
F.port('площадка рессоры отверстия',[frame((sx*(HX+14),s*LON_Y+sy*48,-61),(0,0,-1),(1,0,0)) for s in(1,-1) for sx in(1,-1) for sy in(1,-1)],'оси ветвей стремянок М20×1,5: проходят снаружи чулка (стенки X=±57), отверстий в самом чулке нет',d=21,P=1.5)
F.port('буфер',[frame((0,s*LON_Y,HZ),(0,0,1),(1,0,0)) for s in(1,-1)],'верхняя полка чулка (левая, правая); поперёк неё три зига 77×9 высотой 5,5 мм на |Y|=441, 510, 579 (местные y=0, ±69)',h=5.5,step=69,l=82,b=14,half_x=HX)
F.port('тормоз',[P@Tr(0,0,YB) for _,P in SIDES],'наружная плоскость фланца чулка под суппорт (левый, правый); центрирующий поясок Ø142, фланец Ø206×15',D=206,d=142,t=15,Dc=173,n=16)
F.port('тормоз болты',[P@Tr(*pol(86.5,22.5*i,YB)) for _,P in SIDES for i in range(16)],'16+16 отверстий Ø14 под заклёпки/болты суппорта, Dц=173, первое — на оси X',d=14,Dc=173,t=15)
F.port('цапфа',[P@Tr(0,0,YS) for _,P in SIDES],'ось цапфы, начало — упор внутреннего кольца подшипника 7517А (в кольцо манжеты); z: −22 уступ Ø142/Ø92 под кольцо, −22…−5 посадка Ø92, 0…137 Ø85, 145…185 Ø75 под 7815, 189 — упор гайки, 189…229 резьба М75×2 с пазом 12 мм сверху, 233 — торец ступицы',d1=85,d2=75,d_ring=92,z_ring=-22,z2=189,z_end=229,z_hub=233,d=75,P=2.0,bore=62)
F.port('полуось',[P@Tr(0,0,YH) for _,P in SIDES],'торец ступицы под фланец полуоси (прокладка 0,8 и фланец Ø188×12 построены здесь); торец ступицы — не меньше Ø188',D=2*RFL,t=TFL,tg=TG,Dc=2*RS,n=12)
F.port('полуось шпильки',[P@Rz(dz)@Tr(*pol(RS,a,YH)) for (_,P),dz in zip(SIDES,DZ) for a in A12],'24 резьбовых отверстия М16×1,5 глубиной 28 в торце ступицы, Dц=156: шпильки (28.011, они же 34.028) построены здесь',d=16,P=1.5,depth=28)
F.port('кронштейн кулака',[frame((XPD,s*286,0),(-1,0,0),(0,0,1)) for s in(1,-1)],'плоскость площадки (левая, правая) на задней стенке балки у редуктора под кронштейн разжимного кулака рис. 41 поз. 6: |Y| 238…338, Z от −52 до +52 у наружного края и от −78 до +86 у внутреннего; +Z рамки назад, +X вверх',t=XPD+HX)
F.port('кронштейн кулака болты',[t for s in(1,-1) for t in PB[s,'q']],'по три глухих отверстия М14×1,5 глубиной 20 (левые, правые): (|Y|; Z от оси моста) = (252; +66), (318; +34), (286; −58) — болты рис. 41 поз. 8 с шайбами 14',d=14,P=1.5,depth=20)
F.port('шланг',port(29,'проушина',F.base,default=[frame((106,25,206),(0,1,0),(1,0,0))]),'ушко на картере редуктора (рис. 29), отверстие Ø11 вдоль Y: кронштейн/тройник шлангов задних тормозов',d=11,t=17)
F.port('картер моста',frame((XF,0,0),(1,0,0),(0,1,0)),'плоскость кольца под редуктор',D=2*RR,Dc=2*RST)
F.notes+=['Поперечные размеры картера моста сняты с чертежа (масштаб — по посадкам подшипников Ø85/Ø75); вдоль оси балка растянута под колею макета: фланец тормоза |Y|=745 (на чертеже 637), конец цапфы 1010 (на чертеже 962)','Окно под редуктор Ø386 и окружность шпилек Ø414 увеличены на 5 % против чертежа, чтобы проходила ведомая шестерня Ø362','На чертеже 17 отверстий под шпильки редуктора, по каталогу шпилек 16: отверстие на оси моста слева оставлено глухим и свободным','Площадки под кронштейны разжимных кулаков стоят на задней стенке балки у редуктора, по фото моста; на чертеже рис. 28 их не видно, форма и места болтов приняты','Шпильки полуоси стоят на Ø156, фланец полуоси Ø188: при меньшей окружности резьба выходила бы в расточку под подшипник Ø135','Отверстия Ø14 (по 16) на фланцах тормозов — под заклёпки суппортов 256876-П рис. 41','Резьбы пробок и сапуна приняты: слив М24×1,5, контроль К1/2″ (≈20 мм), сапун М16×1,5']
F.view=dict(dir='45,35',ex=1.0)
if __name__=='__main__': F.save()
