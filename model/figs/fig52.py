"""Рис. 52 — генератор 28.3771010 с кронштейном, растяжкой и натяжной планкой.
Местные оси: X — влево (y двигателя), Y — вверх, Z — вперёд (x двигателя, число то же); начало — ось генератора."""
import sys,os; sys.path.insert(0,os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from registry import *; from layout import *; from rot import *; from sdf import *; import elec
F=Fig(52); F.base=ENGINE; F.dups()
(YG,ZG),DP,_=PULLEY['gen']; GT=frame((0,YG,ZG),(1,0,0),(0,1,0)); q=lambda y,z,x=0.: (y-YG,z-ZG,x)
EAR=[t[:3,3] for t in port(2,'генератор',F.base)]; EX=EAR[0][0]; EP=[q(p[1],p[2])[:2] for p in EAR]      # «ухо»: три отверстия
up=lambda x,y,z: Tr(x,y,z); dn=lambda x,y,z: Tr(x,y,z)@Rx(180); pol=lambda r,a: (r*math.cos(math.radians(a)),r*math.sin(math.radians(a)))
PV=(-34.,-86.5); TL=pol(90.,85.); RA=math.hypot(TL[0]-PV[0],TL[1]-PV[1]); A0=math.degrees(math.atan2(TL[1]-PV[1],TL[0]-PV[0])); PE=q(-66.,302.)[:2]   # ось подвески (левее «уха», полоса кронштейна проходит между ними), натяжная проушина, конец планки у водяного насоса
XWC=-24.0; HB_=q(-240.,160.)[:2]                                         # правый край проушин у полосы кронштейна; ухо насоса ГУР за щитом (рис. 40)
Z1,Z2=348.,378.; TA=[45,135,225,315]; TS=[pol(73.5,a) for a in TA]       # пакет статора, стяжные винты
DS=lambda d,z0,z1,**k: cyl(d,z1-z0,z0,**k)
def fan_cut(r0,r1,a,w,t0,t1):
    """трапециевидное окно в торце крышки"""
    c=poly2([(r0,-w*.36),(r1,-w*.5),(r1,w*.5),(r0,w*.36)],2.2).rotate(a); return ext(c,t1-t0,t0)
# ═════ крышка привода 6 ═════
def cover6():
    S=[(0,378),(70,378),(70,408),(66,424),(60,428),(0,428)]
    s=sunion(srev(S,r=2.5),*[scyl(13,22,376,1.5).mv(*p) for p in TS],sprism(CrossSection.batch_hull([circ2(27,TL),circ2(34,pol(60,100)),circ2(30,pol(58,72))]),17,404.5,2),
        sprism(CrossSection.batch_hull([circ2(28,PV),circ2(32,(-36,-48)),circ2(34,(-14,-52))]),17,404.5,2),sprism(CrossSection.batch_hull([circ2(20,(PV[0],PV[1]+12)),circ2(40,(-26,-46))]),20,405,2),k=4)
    s=s.core(srev([(0,370),(65.6,370),(65.6,405),(61.5,419),(58,421),(0,421)],r=2)); m=s.cast(res=1.35,simplify=.1)
    hub=union(tube(59,46,22,402),[tf(box(38,4,18,at=(0,0,0),a='lcl'),Tr(0,0,404)@Rz(a)@Tr(27,0,0)) for a in range(18,378,36)],[cyl(11,19,402).translate((*pol(31.5,a),0)) for a in TA]); m=union(m,hub^cyl(131,60,380))
    m=diff(m,cyl(47.02,21,400),cyl(27.4,40,410),[fan_cut(37,57,a,19,410,440) for a in range(0,360,36)],torus(62,1.6,428.2),cyl(200,20,358),[cyl(5.02,17,376).translate((*p,0)) for p in TS],[cyl(4.98,14,401).translate((*pol(31.5,a),0)) for a in TA])
    m=diff(m,box(40,60,60,at=(XWC,-70.3,390),a='lhl'),box(60,40,6,at=(PV[0],PV[1]-2.5,421.02),a='ccl'),box(70,40,10,at=(PV[0],PV[1]-6,404.98),a='cch'),box(60,60,20,at=(TL[0]+14,TL[1]+18,404.98),a='cch')^cyl(40,40,370).translate((*TL,0)),cyl(10.6,60,390).translate((*PV,0)),[box(6,6,20,at=(PV[0]+d,PV[1]+20,414),a='ccl') for d in(-6,8)],[box(6,7,20,at=(*pol(74,a),414),a='ccl') for a in(78,91)],box(80,80,30,at=(TL[0]+5,TL[1]+18,421.0),a='ccl')^cyl(29,40,415).translate((*TL,0)))
    return Part(fast.tapped(m,[dn(*TL,405)],8,1.25,17),'alu_cast')
c6=cover6()
# ═════ задняя крышка 17 ═════
SC,SB=(296.,333.),46.                                                    # полка щёточного узла: пределы z, высота
RS=[pol(48,a) for a in(205,270,335)]
ZR,ZN=284.95,328.                                                       # растяжка (передняя плоскость ZR+4) и передний торец задней проушины
def cover17():
    S=[(0,348),(70,348),(70,322),(67,304),(60,296),(0,296)]
    s=sunion(srev(S,r=2.5),*[scyl(13,18,344-14,1.5).mv(*p) for p in TS],sprism(CrossSection.batch_hull([circ2(28,PV),circ2(34,(-38,-46)),circ2(34,(-14,-53))]),12,ZN-12,2),scyl(28,ZN-ZR-4+2,ZR+3,1.5).mv(*PV),
        sprism(CrossSection.batch_hull([circ2(20,(PV[0],PV[1]+10)),circ2(24,(PV[0],-52))]),ZN-304+1,304,2),k=4)
    s=s.core(srev([(0,360),(65.4,360),(65.4,320),(62.5,307),(57,301),(0,301)],r=2)); m=s.cast(res=1.35,simplify=.1)
    m=diff(m,box(64,60,SC[1]-280,at=(0,SB,280),a='cll'),cyl(200,20,348),box(56,60,40,at=(PV[0]-4,-55,ZN),a='chl')-cyl(140.4,60,320),cyl(40,20,ZR+4.05-20).translate((*PV,0)))
    pad=(ext(sector2(139,254,326),39,298.5)-cyl(121,60,290))^rev([(0,296),(58,296),(64.5,303),(68.5,322),(68.5,340),(0,340)],96); m=diff(union(m,pad),box(40,60,80,at=(XWC,-70.3,270),a='lhl'),ext(poly2([(-23.9,-75.5),(-15,-71.4),(4,-63.4),(64,-54.0),(64,-95),(-23.9,-95)]),34,303.4),cyl(25.6,30,276.5).translate((*HB_,0)))      # лыска над «ухом» крышки распределения и выборка под ухо насоса ГУР; стенка изнутри усилена
    sh=union(box(66,4,SC[1]-296,at=(0,SB-4,296),a='cll'),box(66,30,3.4,at=(0,SB-4,SC[1]),a='cll'),[box(4,30,SC[1]-299,at=(s*32,SB-4,299),a='cll') for s in(1,-1)])^rev([(0,296),(60,296),(66.6,304.2),(69.6,322),(69.6,350),(0,350)],96)      # стенки не выходят за купол
    hub=union(tube(45,35.02,16,296),cyl(45,5,296),[cyl(12,8.0,296).translate((*p,0)) for p in RS],[cyl(9,10,0).transform(np.asarray(frame((x,SB-1,z),(0,-1,0)))[:3,:4]) for x,z in BM])
    m=diff(union(m,sh,hub),cyl(35.02,17,294.0),cyl(47.5,1.2,295),box(27.4,40,20.6,at=(0,30,321.6),a='clc'))
    win=[fan_cut(28,54,a,11.5,290,303) for a in(-5,166,185,223,244,296,317)]; m=diff(m,win,cyl(10.6,80,280).translate((*PV,0)),[cyl(5.6,40,320).translate((*p,0)) for p in TS],[cyl(5.02,12,293.9).translate((*p,0)) for p in RS],[tf(cyl(4.98,20,-16),frame((x,SB,z),(0,1,0))) for x,z in BM],cyl(16,20,290).translate((*BP,0)))
    m=diff(m,[cyl(10.6,40,300).translate((*p,0)) for p in TS]); m=union(m,[tube(13,5.6,7.9,340.05).translate((*p,0))-cyl(131,60,300) for p in TS])
    return Part(m,'alu_cast')
BM=[(-21.,312.),(21.,326.)]; BP=(46.,12.)                                # винты щёточного узла; болт «+»
c17=cover17()
# ═════ подшипники, втулки, пластина ═════
b7=brg('180603'); b20=brg('180502')
def square4(): return (rect2(56,56,8)-circ2(29.5)-circ2(5.4,pol(31.5,45))-circ2(5.4,pol(31.5,135))-circ2(5.4,pol(31.5,225))-circ2(5.4,pol(31.5,315)))
p8=Part(ext(square4(),2.1),'steel'); sp11=Part(tube(26,17.03,13.8,c=.8,ci=.5),'steel'); sl5=Part(tube(26.5,17.03,17.4,c=.8,ci=.5),'steel')
lid=Part(union(ext((ngon2(8,46).offset(-1).offset(1))-circ2(17),2.6,-2.6),tube(35,29,1.2,-.1)),'zinc_white')
# ═════ ротор 13 ═════
def claw_half(ph,z0,sg):
    """полюсная половина с шестью клювами; z0 — торец, sg — куда смотрят клювы"""
    o=[]
    for i in range(6):
        a=60*i; f=lambda w,z,r0,r1: ext(rect2(r1-r0,w,1,((r0+r1)/2,0)),.6).translate((0,0,z)); o.append(union(hull(f(30,0,22,47),f(27,11.4,30,50)),hull(f(26,11,37.5,50),f(11,44,43.5,50))).rotate((0,0,a)))
    s=union(cyl(58,12),o)^rev([(0,0),(46.5,0),(49,3),(49,44),(48,45.5),(0,45.5)],72); s=diff(s,[cyl(9,30,-1).translate((*pol(41,60*i+30),0)) for i in range(6)] )
    return tf(s,Tr(0,0,z0)@(np.eye(4) if sg>0 else Rx(180))@Rz(ph))
KZ=451.5
def rotor():
    sh=rev([(0,298),(6.5,298),(7.48,299),(7.48,311.6),(9,311.6),(9,334),(12,334),(12,338),(8.5,338),(8.5,460),(7.9,460),(7.9,480),(0,480)],40); sh=union(sh,fast.rod(16,1.5,18.6).translate((0,0,461.4)))
    sh=diff(sh,cyl(4,6,294,1.5),cyl(4,5,475.5)); co=tube(72,27,20,353)
    lead=pipe([(11.5,0,330),(15,0,334),(15,0,351)],2,r=2); cut_=union(cyl(27.03,60,330),pipe([(15,0,334),(15,0,351)],2.6,r=0)); H1_,H2_=claw_half(0,388,-1)-cut_,claw_half(30,338,1)-cut_
    return sh,[('Втулка магнитопровода',diff(cyl(27,49,338.2),cyl(17.02,60,330)),'steel'),('Половина полюсная',H1_,'steel_dark',(0,0,55)),('Половина полюсная',H2_,'steel_dark',(0,0,-55)),('Каркас обмотки',tube(73,27.05,25,350.5)-tube(80,29.9,21,352.5)-pipe([(15,0,340),(15,0,351.2)],2.4,r=0),'plastic_black'),('Обмотка возбуждения',tube(69.4,30,20.9,352.55),'copper',(0,0,22)),
        ('Колодка колец изоляционная',tube(29,18.02,20.5,311.8)-union([tube(40,24,8.1,z) for z in(312.6,322.6)]),'plastic_black',(0,0,-75)),('Кольцо контактное',[tube(30,24.02,8,z) for z in(312.65,322.65)],'copper',lambda c:(0,0,-90 if c[2]>322 else -105)),('Вывод обмотки',lead,'copper',(0,30,-62))]
key12=Part(tf(ext(poly2([(-8,2.2),(8,2.2),(8,0),(5.2,-4.3),(-5.2,-4.3),(-8,0)],.3),4,-2),frame((0,0,0),(0,-1,0),(1,0,0))),'steel')
def rotor_key(): # паз под сегментную шпонку: по её же контуру
    return tf(ext(poly2([(-8.05,6),(8.05,6),(8.05,0),(5.25,-4.35),(-5.25,-4.35),(-8.05,0)]),4.03,-2.015),frame((0,0,0),(0,-1,0),(1,0,0)))
TKEY=frame((8.5,0,KZ),(1,0,0),(0,0,1))
sh13,B13=rotor(); rot13=asm(('Вал',diff(sh13,tf(rotor_key(),TKEY)),'steel',(0,0,130)),*B13); rot13.proxy=diff(union([b for b,_ in rot13.bodies]),tube(17,14.1,20,461.2))
# ═════ статор 14 ═════
def stator():
    n=18; ring=circ2(140,n=108)-circ2(124,n=108); teeth=[rect2(12,7.5,0,(57.5,0)).rotate(20*i) for i in range(n)]; shoe=[(sector2(103.6,-7.6,7.6)-circ2(99.4,n=96)).rotate(20*i) for i in range(n)]
    lam=(sum(teeth+shoe,ring)).offset(-.4).offset(.4); lam=lam-sum([CrossSection.batch_hull([circ2(7,p),circ2(9,(p[0]*1.08,p[1]*1.08))]) for p in TS],CrossSection())-sum([rect2(3,26,0,(70.2,0)).rotate(a+22) for a in TA],CrossSection())
    iron=ext(lam,Z2-Z1,Z1); iron=diff(iron,[tube(150,139,.7,Z1+3.6+3.4*i) for i in range(8)])
    t,h=9.4,(Z2-Z1)/2+5; w=6.7
    path=round_path([(0,-w,-h),(0,w,-h),(0,w,h),(0,-w,h)],3.8,closed=True)
    c=sweep(path,rect2(8.0,4.6,1.4),up=(1,0,0),closed=True); coil=tf(c,Tr(57.4,0,(Z1+Z2)/2)); co=[coil.rotate((0,0,20*i)) for i in range(n)]
    L=[]; T=[]
    for i,(a,b) in enumerate(((213,RS[0]),(262,RS[1]),(327,RS[2]))):
        p0=pol(57,a); e=RT[i]; P=spline([(*p0,Z1-7),(*pol(56,a+3),Z1-13),(e[0]*1.24,e[1]*1.24,331),(e[0]*1.16,e[1]*1.16,329.95)],10); L.append(pipe(P,3,r=0)); T.append(diff(ext(circ2(9,e)+strip2([e,(e[0]*1.2,e[1]*1.2)],5),1,327.4),cyl(4.3,6,325).translate((*e,0))))
    return asm(('Пакет железа',iron,'steel_dark'),('Катушка',co,'copper',('r',45,60)),('Вывод фазы',L,'wire_black',(0,0,-40)),('Наконечник вывода',T,'zinc_white',(0,0,-65)))
RT=[pol(41,a) for a in(222,251,318)]                                     # выводы фаз на выпрямителе
st14=stator()
# ═════ блок выпрямителей 16 ═════
ZA,ZB=304.1,318.1
def rect16():
    hs=(sector2(118,158,382,56)+rect2(15,17,2,(47.5,16))+rect2(15,17,2,(-47.5,16))).offset(1).offset(-1); hs2=(sector2(114,163,377,58)).offset(1).offset(-1)
    holes=[circ2(8,p) for p in RS]; dA=[pol(43,a) for a in(182,238,302)]; dB=[pol(43,a) for a in(190,236,292)]; A=hs; B=hs2
    for h in holes: A=A-h; B=B-circ2(5.4,(0,0)).translate(tuple(RS[holes.index(h)]))
    A=A-circ2(8.4,BP)-circ2(6,(-47,15)); notch=[circ2(15,p) for p in dA]; 
    pa=ext(A,3,ZA); pb=ext(B-sum([circ2(10,p) for p in RT],CrossSection()),3,ZB)
    di=lambda p,z,h=7: union(cyl(12.6,h*.55,0),cyl(9,h,0),cyl(3,h+2.6,0)).translate((*p,z)); ins=[tube(11,5.4,ZB-ZA-3,ZA+3).translate((*p,0)) for p in RS]+[tube(7.9,5.4,3.2,ZA-.05).translate((*p,0)) for p in RS]
    stud=[union(cyl(4,16,-3),ext(ngon2(6,7),2.6,7.3)).translate((*p,ZB+3)) for p in RT]; blk=[tube(9.8,4.1,9,ZB-2.8).translate((*p,0)) for p in RT]
    bolt_=fast.bolt(8,32,mat='zinc').bodies[0][0]; bt=tf(bolt_,Tr(*BP,ZA+3.05)); ins2=tube(15.8,8.2,10,ZA-10); nt=[tf(fast.nut(8).bodies[0][0],dn(*BP,z)) for z in(292.0,284.)]
    ins2=diff(union(cyl(15.6,ZA-.05-293.4,293.4),cyl(20,2,291.3+.75),cyl(20,2.9,ZA-3)),cyl(8.2,30,285)).translate((*BP,0))
    small=[tf(union(cyl(5,9,-4.5),cyl(1,22,-11)),frame((*pol(33.5,a),ZB+5.6),(-math.sin(math.radians(a)),math.cos(math.radians(a)),0))) for a in(215,325)]
    jm=[tf(pipe([(*p,ZB+11.4),(*pol(36,math.degrees(math.atan2(p[1],p[0]))+9),ZB+12),(r[0]*.93,r[1]*.93,ZB+13.6)],1.4,r=2),I()) for p,r in zip(dB,RT)]
    return asm(('Теплоотвод «плюс»',pa,'alu',(0,0,-30)),('Теплоотвод «минус»',pb,'alu',(0,0,15)),('Диод',[di(p,ZA+3.0,8) for p in dA],'steel_bright',(0,0,-12)),('Диод',[di(p,ZB+3.0) for p in dB],'steel_bright',(0,0,38)),('Втулка изоляционная',split(union(ins)),'plastic_black',(0,0,0)),('Колодка изоляционная',blk,'plastic_black',(0,0,27)),('Втулка болта «плюс»',ins2,'plastic_black',(0,0,-52)),('Шпилька вывода',stud,'brass',(0,0,48)),('Болт «плюс»',bt,'zinc',(0,0,55)),('Гайка',nt,'zinc',lambda c:(0,0,-70 if c[2]>287 else -84)),('Диод добавочный',small,'plastic_black',('r',35,30)),('Перемычка',jm,'copper',(0,0,65)))
r16=rect16()
# ═════ щёткодержатель 23, регулятор 24 (z — вдоль вала, y — вверх от полки SB) ═════
H1=SB+12; H2=H1+3
xz=lambda cs,h,y0: tf(ext(cs,h),frame((0,y0,319),(0,1,0),(1,0,0)))        # эскиз в плоскости x,z (−z вверх эскиза), выдавливание +Y
def brush_unit():
    s=(xz(rect2(16,26,1.5,(-20.5,0))+rect2(16,26,1.5,(20.5,0)),12,SB+.05),xz(rect2(56,20,1),4,SB+.05),box(26.8,H1-17,20,at=(0,17.0,321.6),a='clc')); base=union(s)
    slots=[box(5.2,70,6.6,at=(0,10,z),a='clc') for z in(316.65,326.65)]; h25=[tf(cyl(3.98,50,-46),frame((x,H2,321.6),(0,1,0))) for x in(-9.5,9.5)]; h21=[tf(cyl(5.3,60,-55),frame((x,H2,z),(0,1,0))) for x,z in BM]
    base=diff(base,slots,h25,h21); br=[box(5,20,6.4,at=(0,15.05,z),a='clc') for z in(316.65,326.65)]; sp=[tf(spring(4.6,.6,H1-35.2,6).bodies[0][0],frame((0,35.1,z),(0,1,0))) for z in(316.65,326.65)]
    bx=xz(rect2(58,27.6,2),24,H1+.05)-xz(rect2(53,23.6,1),21.6,H1); wells=union([xz(circ2(12,(x,319-z)),19.6,H2+1.1) for x,z in BM])
    bx=union(bx,wells^xz(rect2(57,26.5),30,H1)); bx=diff(bx,[tf(cyl(9.6,40),frame((x,H2+3.1,z),(0,1,0))) for x,z in BM],[tf(cyl(5.4,40,-20),frame((x,H2+3.1,z),(0,1,0))) for x,z in BM],xz(rect2(30,16,2),4,H1+22.6),xz(rect2(3,40,0),2,H1+22.9))
    bx=union(bx,xz(rect2(30,3,.5),1.6,H1+22.4)); bl=[box(14,6.3,.8,at=(28,H1+4,z),a='lll') for z in(312,326)]; bx=diff(bx,bl); return asm(('Основание щёткодержателя',base,'plastic_black'),('Щётка',br,'carbon',(0,-30,0)),('Пружина щётки',sp,'spring',(0,-14,0))),asm(('Крышка',bx,'plastic_black'),('Вывод ножевой',bl,'brass',(28,0,0)))
bu,bcap=brush_unit()
def regul():
    pl=xz(poly2([(-26.3,-11.6),(26.3,-11.6),(26.3,11.6),(-26.3,11.6)],2)-circ2(12.4,(BM[0][0],319-BM[0][1]))-circ2(12.4,(BM[1][0],319-BM[1][1]))-sum([circ2(4.4,(x,-2.6)) for x in(-9.5,9.5)],CrossSection()),1.8,H1+.05)
    blk=xz(rect2(13,18,1.5,(0,0)),7,H1+1.8); tr=[xz(rect2(5,6,1,(x*1.05,6)),5,H1+1.8) for x in(-11,11)]; lab=tf(label2_('Я112А1'),frame((0,H1+8.75,319),(0,1,0),(1,0,0))); return asm(('Основание',pl,'alu'),('Корпус микросхемы',Part([(blk,'plastic_black'),(lab,'label')]),None,(0,16,0)),('Вывод',tr,'plastic_black',(0,10,0)))
def label2_(s): return ext(elec.label2(s,2.2),.25)
r24=regul(); w4=Part(tube(8,4.2,.8),'zinc',h=.8,d=4,kind='washer'); w5=Part(tube(9.4,5.3,1.0),'zinc',h=1.0,d=5,kind='washer'); b21=fast.bolt(5,28,head_='hex',S=8,k=3.4,mat='zinc'); s25=fast.bolt(4,32,head_='pan')
# ═════ шкив, вентилятор, гайка ═════
def pull():
    p=pulley(DP,2,'11x10',bore=17.03,e=14,W=32); z0=GROOVE[0]-p.info['gz'][0]; m=union([b for b,_ in p.bodies]); W=p.info['W']; m=tf(m,Tr(0,0,z0)); m=diff(m,rev([(0,466.05),(19,466.05),(21.5,490),(0,490)],40)); m=diff(m,tf(rotor_key(),TKEY@Tr(0,0,.1))^box(30,4.1,40,at=(0,0,KZ),a='lcc')); return Part(m,'steel_dark',proxy=diff(rev([(8.52,z0),(DP/2-10,z0),(DP/2-10,z0+W),(21.6,z0+W),(19.1,466.05),(8.52,466.05)],48),tf(rotor_key(),TKEY))),z0
pl3,ZP=pull()
def fan4():
    t=2.; z=ZP-t-.05; disk=rev([(8.52,z),(26,z),(28,z-2.2),(31,z-2.2),(33,z),(73,z),(75,z-1.2),(75,z-1.2+t),(73,z+t),(33,z+t),(31,z-2.2+t),(28,z-2.2+t),(26,z+t),(8.52,z+t)],72)
    fl=[ext(poly2([(62,-1),(75,-1),(75,1),(62,1)]),.1).translate((0,0,0)) for _ in()]; bl=[hull(box(13,1.8,.6,at=(62,0,z+.2),a='lll'),box(9,1.8,.6,at=(66,1.5,z-10),a='lll')).rotate((0,0,a)) for a in np.arange(12)*30.+np.array([0,2,-3,1,3,-2,0,2,-3,1,3,-2])]
    return Part(union(disk,bl),'steel'),z
f4,ZF=fan4(); bv=belleville(30,16.4,1.8,2.6); BVH=2.7
sl5=Part(tube(26.5,17.03,ZF-.05-421.05,c=.8,ci=.5),'steel')
# ═════ кронштейн 28 ═════
ZE=421.4; TB=5.; XW=-20.0; BL=46.0; EB=EP[1]; HK=15.; KS=(9.2,EX+30.)      # полоса, брусок под болт 47, болт 33 (x, вылет)
def bracket():
    b0,b1=-150,-60; path=[(PV[0]-17,ZE+TB/2),(XW,ZE+TB/2),(XW,EX+TB/2+.05),(60,EX+TB/2+.05)]
    sh=strip2(path,TB,5); M=np.array([[1,0,0,0],[0,0,-1,b1],[0,1,0,0],[0,0,0,1.]]); s=ext(sh,b1-b0).transform(M[:3,:4]); yc=PV[1]
    e=CrossSection.batch_hull([circ2(2*HK,PV),rect2(4,2*HK,0,(XW-4,yc))])+rect2(26,2*HK,0,(XW+8,yc)); A=s^ext(e,200,EX+25)
    band=rect2(EP[1][0]-XW+30,2*HK,0,((XW-30+EP[1][0])/2,yc)); lug=CrossSection.batch_hull([circ2(24,(EP[1][0]-3,EP[1][1]+3)),circ2(26,EP[2]),circ2(22,(13,-106)),circ2(24,EP[0])]); B=s^ext((band+lug).offset(4).offset(-8).offset(4)-(rect2(60,200,0,(XW+2.8-30,yc))-band),25.05,EX)
    dome=cyl(94,90,EX-10).translate((*q(*STEER_PUMP_AX)[:2],0)); k=diff(box(30,21,BL,at=(3.,EB[1]-9,EX+TB+.03),a='cll'),cyl(94,60,EX-20).translate((*q(*STEER_PUMP_AX)[:2],0)))
    s=union(A,diff(B,dome),k); s=drill(s,[up(*PV,ZE+TB)],10.8,TB+4); s=diff(s,[cyl(d,20,EX-5).translate((*p,0)) for d,p in((10.8,EP[0]),(13,EP[2]),(9,(22.5,-101)),(9,(9.5,-108.5)))],cyl(8.8,80,EX-5).translate((*EB,0)))
    s=fast.tapped(s,[frame((KS[0],EB[1]+12,KS[1]),(0,1,0))],8,1.25,19.5); return Part(s,'steel_dark')
br28=bracket()
# ═════ растяжка 26, планка 38 ═════
HW=q(-118.,203.,250.); TR=4.                                 # бобышка М10 на правой стенке блока: торец y=−118 (просьба к рис. 2)
def strut26():
    yw=HW[0]-TR/2-.05; path=[(PV[0]-15,ZR+TR/2),(yw,ZR+TR/2),(yw,HW[2]-15)]; sh=strip2(path,TR,9); M=np.array([[1,0,0,0],[0,0,-1,-10],[0,1,0,0],[0,0,0,1.]]); s=ext(sh,110).transform(M[:3,:4])
    # контур в развёртке: s — вдоль полосы; проушина генератора стоит ниже, полоса поднимается над корпусом насоса ГУР
    h0,h1=-44.,-27.; hm=(h0+h1)/2; c1=strip2([PV,(-9,hm),(170,hm)],h1-h0,14)+CrossSection.batch_hull([circ2(28.6,PV),circ2(17,(PV[0]+10,PV[1]+20))])
    A=s^ext(c1,40,ZR-6); b=HW[1]
    k=ext(CrossSection.batch_hull([circ2(24.6,(b,HW[2])),rect2(h1-h0,2,0,((h0+h1)/2,HW[2]+34))])+rect2(h1-h0,80,0,((h0+h1)/2,HW[2]+33+40)),60)
    K=np.array([[0,0,1,HW[0]-40],[1,0,0,0],[0,1,0,0],[0,0,0,1.]]); B=(s^k.transform(K[:3,:4]))^box(300,300,200,at=(0,0,ZR-6),a='cch'); s=union(A,B); return Part(diff(s,cyl(10.8,30,ZR-10).translate((*PV,0)),tf(cyl(10.8,30,-15),frame(HW,(1,0,0)))),'steel_dark')
st26=strut26()
ZL=405-1.6-F.P(42).info['h']-4.05
def plank():
    P=np.array(PV); arc=lambda a0,a1,n=13: [tuple(P+RA*np.array(pol(1,a))) for a in np.linspace(a0,a1,n)]; mid=arc(A0+15,A0-9,17); e=np.array(PE); t=unit(np.append(np.array(mid[-1])-np.array(mid[-2]),0))[:2]
    pts=mid+[tuple(np.array(mid[-1])+t*22)]+[tuple(e+unit(np.append(np.array(mid[-1])+t*22-e,0))[:2]*24),tuple(e)]; pth=round_path([(x,y,0) for x,y in pts],[0]*17+[90,30,0])[:,:2]
    b=strip2([tuple(p) for p in pth],24)+circ2(24,mid[0])+circ2(27,PE); sl=strip2(arc(A0+12,A0-9,13),9)+circ2(9,arc(A0+12,0)[0])+circ2(9,arc(A0-9,0)[0]); return Part(ext(b.offset(-2).offset(2)-sl-circ2(10.8,PE),4),'steel_dark')
pl38=plank()
# ═════ сборка ═════
H=lambda k: F.P(k).info['h']
with F.sub(GT):
    F.skip(1,'ASM',of=[2,3,4,5,6,7,8,11,14,15,16,17,19,20,22,23,29,30]); F.skip([9,10],'ALT',of=8); F.skip([24,25],'ALT',of=23); F.skip(26,'ASM',of=[27,28,29,30,31])
    F.add(4,pl3,ex=(0,0,340)); F.add(5,f4,ex=(0,0,300)); F.add(6,sl5,Tr(0,0,421.05),ex=(0,0,245)); F.add(3,bv,Tr(0,0,466.1),ex=(0,0,390)); F.add(2,F.P(2),Tr(0,0,466.1+BVH),ex=(0,0,415))
    F.add(7,c6,ex=(0,0,190)); F.add(8,b7,Tr(0,0,402),ex=(0,0,95)); F.add(11,p8,Tr(0,0,399.85),ex=(0,0,65)); W5=F.P(13); Z8=399.85
    P8=[dn(*pol(31.5,a),Z8) for a in TA]; F.add(13,W5,P8,ex=(0,0,45)); F.add(12,F.P(12),[t@Tr(0,0,W5.info['h']) for t in P8],ex=(0,0,32)); F.add(14,sp11,Tr(0,0,388.1),ex=(0,0,8)); F.add(15,key12,TKEY,ex=(30,-60,-30))
    F.add(16,rot13,ex=(0,0,-95)); F.add(17,st14,ex=(0,0,-200)); F.add(19,r16,ex=(0,0,-330)); PR=[up(*p,ZB+3) for p in RS]; F.add(13,W5,PR,ex=(0,0,-275)); F.add(18,fast.bolt(5,28,head_='pan'),[t@Tr(0,0,W5.info['h']) for t in PR],ex=(0,0,-260))
    F.add(20,c17,ex=(0,0,-430)); F.add(23,b20,Tr(0,0,297.05),ex=(0,0,-500)); F.add(22,lid,Tr(0,0,295.9),ex=(0,0,-530)); PT_=[dn(*p,340) for p in TS]; F.add(13,W5,PT_,ex=(0,0,-500)); F.add(21,F.P(21),[t@Tr(0,0,W5.info['h']) for t in PT_],ex=(0,0,-540))
    bx=np.array([0,95,-430]); F.add(29,bu,ex=tuple(bx)); F.add(29,bcap,ex=tuple(bx+[0,95,0])); F.per(29,2,'щёткодержатель строится двумя частями — основание со щётками и крышка: между ними по чертежу стоит регулятор')
    F.add(30,r24,ex=tuple(bx+[0,38,0])); s1=[frame((x,H1+1.87,321.6),(0,1,0)) for x in(-9.5,9.5)]; F.add(28,w4,s1,ex=tuple(bx+[0,52,0])); F.add(31,s25,[t@Tr(0,0,.8) for t in s1],ex=tuple(bx+[0,64,0]))
    s2=[frame((x,H2+3.1,z),(0,1,0)) for x,z in BM]; F.add(28,w5,s2,ex=tuple(bx+[0,120,0])); F.add(27,b21,[t@Tr(0,0,1.0) for t in s2],ex=tuple(bx+[0,132,0]))
    # подвеска: кронштейн
    e=np.array([0,235,0]); F.add(34,br28,ex=tuple(e)); F.add(35,F.P(35),up(*PV,ZE+TB+.05),ex=tuple(e+[0,0,75])); n1=dn(*PV,405); F.add(51,F.P(51),n1,ex=tuple(e+[0,40,-15])); F.add(37,F.P(37),n1@Tr(0,0,H(51)),ex=tuple(e+[0,40,15]))
    F.add(49,F.P(49),up(*EP[2],EX+TB+.05),ex=tuple(e+[0,0,60])); T47=dn(*EB,EX-31+.2); F.add(41,F.P(41),T47,ex=tuple(e+[0,0,-60])); F.add(53,F.P(53),T47@Tr(0,0,H(41)),ex=tuple(e+[0,0,-90])); T46=up(*EB,EX+TB+.05+BL); F.add(41,F.P(41),T46,ex=tuple(e+[0,0,35])); F.add(52,F.P(52),T46@Tr(0,0,H(41)),ex=tuple(e+[0,0,50]))
    T33=frame((KS[0],EB[1]+12,KS[1]),(0,1,0)); F.add(40,F.P(40),T33,ex=tuple(e+[0,18,0])); F.add(39,F.P(39),T33@Tr(0,0,H(40)),ex=tuple(e+[0,40,0]))
    # растяжка
    g=e+[90,0,-60]; F.add(32,st26,ex=tuple(g)); T27=dn(*PV,ZR); F.add(36,F.P(36),T27,ex=tuple(g+[0,0,-25])); F.add(33,F.P(33),T27@Tr(0,0,H(36)),ex=tuple(g+[0,0,-75])); n2=up(*PV,ZN+.05); F.add(36,F.P(36),n2,ex=tuple(e+[0,60,40])); F.add(51,F.P(51),n2@Tr(0,0,H(36)),ex=tuple(e+[0,60,58])); F.add(37,F.P(37),n2@Tr(0,0,H(36)+H(51)),ex=tuple(e+[0,60,75]))
    T41=frame((HW[0]-TR-.05,HW[1],HW[2]),(-1,0,0)); F.add(48,F.P(48),T41,ex=tuple(g+[-30,0,0])); F.add(47,F.P(47),T41@Tr(0,0,H(48)),ex=tuple(g+[-60,0,0]))
    # планка
    k=np.array([60,60,-560]); T35=dn(*TL,404.98); F.add(41,F.P(41),T35,ex=tuple(k+[0,0,70])); F.add(42,F.P(42),T35@Tr(0,0,1.62),ex=tuple(k+[0,0,45])); F.add(44,pl38,Tr(0,0,ZL),ex=tuple(k)); T37=dn(*TL,ZL-.02); F.add(38,F.P(38),T37,ex=tuple(k+[0,0,-20])); F.add(43,F.P(43),T37@Tr(0,0,H(38)),ex=tuple(k+[0,0,-50]))
    T40=up(*PE,ZL+4.02); F.add(45,F.P(45),T40,ex=tuple(k+[0,0,20])); F.add(38,F.P(38),T40@Tr(0,0,H(45)),ex=tuple(k+[0,0,32])); F.add(46,F.P(46),T40@Tr(0,0,H(45)+H(38)),ex=tuple(k+[0,0,85]))
    # выводы
    F.port('плюс',dn(*BP,277.5),'болт М8 «+» выпрямителя на задней крышке: наконечник под вторую гайку, +Z назад',d=8.); F.port('возбуждение',[frame((42.,H1+7.15,z+.4),(1,0,0),(0,0,1)) for z in(312,326)],'два ножевых вывода 6,3 регулятора сбоку щёточного узла, +Z — наружу',d=6.3); F.port('масса',T27@Tr(0,0,H(36)+7),'масса — через болт подвески на задней проушине; +Z назад',d=10.)
    F.port('планка насоса',dn(*PE,ZL)@Rx(180)@Tr(0,0,0),'задняя плоскость натяжной планки у водяного насоса: сюда бобышка корпуса насоса с резьбой М10 глубиной ≥41 (назад); +Z вперёд',d=10.,P=1.5,h=41.); F.port('растяжка к блоку',frame(HW,(-1,0,0)),'отверстие М10×16 в правой стенке блока под болт растяжки (бобышка Ø26, торец y=−118, x=250, z=203); +Z вправо',d=10.,P=1.5,h=16.)
F.view=dict(dir='56,21',ex=1.0)
F.notes.append('Рис. 52: диаметр пакета статора 140, вылеты и проушины сняты по пропорциям чертежа; кронштейн — как на чертеже, без зеркала: передняя пластина с проушиной генератора снаружи, пластина с пятью отверстиями на «ухе» крышки распределения')
F.notes.append('Рис. 52: растяжка поднимается от проушины над корпусом насоса ГУР к правой стенке блока; на чертеже оба её конца выше середины')
F.notes.append('Рис. 52: строки 27 и 28 (болт специальный, шайбы) крепят щёткодержатель и регулятор; болт «+» выпрямителя (на чертеже ошибочно «28» и «27») включён в блок выпрямителей')
F.notes.append('Рис. 52: винты поз. 15 приняты М5×28')
F.save()
