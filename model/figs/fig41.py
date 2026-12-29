"""Рис. 41 — тормозные механизмы передних и задних колёс: барабаны, колодки, кулаки, суппорты, щитки, кронштейны камер, регуляторы, кольца АБС.
Спереди всё описано в осях ПРАВОГО колеса: X вперёд, Y вверх, Z наружу, начало — упор внутреннего подшипника ступицы (порты «цапфа» рис. 32 и 28); левое — зеркало по Y.
Сзади разжимной кулак стоит ЗА мостом, поэтому X смотрит назад: в осях тормоза описано ЛЕВОЕ колесо, правое — зеркало."""
import sys,os; sys.path.insert(0,os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from registry import *; from rot import *; from sdf import *; from layout import *
F=Fig(41); M=np.diag([1.,-1,1,1]); RAD=math.radians
P32,P28=port(32,'цапфа',F.base),port(28,'цапфа',F.base)
G={(a,s):frame(p[i][:3,3],p[i][:3,2],(1 if a=='f' else -1,0,0)) for a,p in(('f',P32),('r',P28)) for i,s in((0,'L'),(1,'R'))}
_mir={}
MI=lambda ax,s: (s=='L')==(ax=='f')                                            # эта сторона ставится зеркально
FA=44.                                                                         # передний тормоз повёрнут вокруг оси колеса: разжимной кулак впереди вверху, оси колодок сзади внизу (front_axle.jpg, sec_front_brake_rzaa.jpg)
for s_ in 'LR': G['f',s_]=G['f',s_]@Rz(-FA if MI('f',s_) else FA)
VF=Tr(150,0,0)@Rz(-FA)@Tr(-150,0,0)                                            # поворот вокруг оси переднего кулака обратно к вертикали: в этих осях описаны рычаг, кронштейн и камера
uf=lambda x,y: tuple(float(v) for v in (Rz(-FA)@np.array([x,y,0,1.]))[:2])     # точка, неподвижная относительно поворотного кулака
def mir(p):
    p=as_part(p) if not isinstance(p,Part) else p
    if id(p) not in _mir: _mir[id(p)]=(p.mirror('y'),p)
    return _mir[id(p)][0]
def A(ax,k,part,T=None,ex=(0,0,0),mat=None,chir=False,side='LR'):
    """поставить деталь на обе стороны моста ax; T — рамка или список в осях тормоза; chir — деталь несимметрична по Y; k — строка или (левая, правая)"""
    if not isinstance(part,Part): part=as_part(part,mat or 'steel')
    Ts=[np.eye(4)] if T is None else ([T] if np.shape(T)==(4,4) else T)
    for s in side:
        g=G[ax,s]; row=k if not isinstance(k,tuple) else k[0 if s=='L' else 1]
        for t in Ts:
            t=np.asarray(t,float); t=t if t.shape==(4,4) else Tr(*t); e=np.array(ex,float)+[0,0,260.]          # весь узел — наружу, чтобы внутренние цепочки левой и правой стороны не сходились
            if MI(ax,s): t=M@t@M; e=e*[1,-1,1]
            F.add(row,mir(part) if (chir and MI(ax,s)) else part,g@t,ex=g[:3,:3]@e)
def pack(ax,at,L,ex=(0,0,0),gap=1.0,side='LR'):
    """пакет от поверхности наружу: [(строка, деталь)…]; разнос вдоль оси крепежа"""
    for t in at:
        t=np.asarray(t,float); z=o=0.; Lb=max([p.info.get('L',0) for _,p in L if p.info.get('kind')=='bolt'] or [0])
        for k,p in L:
            o+=(14+(Lb if p.info.get('kind')=='bolt' else 0))*gap; A(ax,k,p,t@Tr(0,0,z),ex=np.asarray(ex,float)+t[:3,2]*o,side=side); z+=p.info['h']
pl=lambda r,a,z=0.: Tr(r*math.cos(RAD(a)),r*math.sin(RAD(a)),z)
inw=lambda T: T@Rx(180)                                                       # рамка +Z внутрь машины
# ═════════ осевые размеры: ZC — середина колодок ═════════
ZC=dict(f=76.,r=20.); ZW=dict(f=163.,r=104.); DISC=dict(f=(-35.,-23.),r=(-36.,-22.)); PIN=[(-166.,30.),(-166.,-30.)]; YR=37.1; EXC=2.5; PINX=[(x-EXC,y) for x,y in PIN]       # PINX — ось концов пальца (эксцентрик 2,5 мм); оси колодок — на 169 от центра, ролики ±37 от оси кулака (разрезы РЗАА)
LUG1=52.                 # вилка суппорта у осей колодок: наружная щека zc+32…zc+LUG1, внутренняя — zc−60…zc−36
ZL=lambda a: (ZC[a]-60,ZC[a]-36); SH=lambda a: ZL(a)[0]-2.05                     # плоскости проушин суппорта; внутренняя сторона щитка
SEAT=dict(f=(112.,76.),r=(112.,-33.75)); SCR=dict(f=[35,90,145,215,-75,-35],r=[40,90,140,-140,-90,-56]); RSC=dict(f=147.,r=126.); RIN=dict(f=140.5,r=113.); QB=dict(r=[(sx*28.,sy*28.) for sx in(1,-1) for sy in(1,-1)],f=[(28.,30.),(28.,-30.),(-12.,40.),(-12.,-40.)])      # болты опоры и переднего кронштейна вокруг вала
LV=dict(f=145.,r=145.); ZREG=dict(f=-242.,r=-545.)                                  # плечо регулятора и его плоскость
holes8=ring_at(8,275,22.5); SPL=63.; SPLB=SPL-180.                                 # стык половин щитка: вверху и внизу (внизу — клиновой просвет, в него смотрит лоток маслоуловителя)
# ═════════ барабан ═════════
def drum():
    s=rev([(110.35,3),(113.2,0),(158,0),(205,-13),(210,-23),(210,-166),(234,-166),(234,-157),(229,-155),(229,-147),(234,-145),(234,-137),(226,-134),(226,-18),(208,2),(170,10),(165,14),(110.35,14)],96)
    s=drill(s,holes8,21); s=diff(s,[tf(box(44,28,46,(221,0,-34),a='ccl'),Rz(a)) for a in(90,270)],[tf(rev([(0,14.1),(13,14.1),(10,12.4),(0,12.4)],20),t) for t in holes8])
    return Part(s,'cast_iron')
D=drum()
for a in 'fr': A(a,26,D,Tr(0,0,ZW[a])@Rz(-FA if a=='f' else 0),ex=(0,0,980))      # отверстия барабана — против болтов ступицы
# ═════════ колодка: обод, два ребра, поперечные пальцы пружин, заклёпки накладок ═════════
arc=lambda r,a0,a1,n=24: [(r*math.cos(RAD(t)),r*math.sin(RAD(t))) for t in np.linspace(a0,a1,n)]
PADS=((31,85),(95,149)); PR=[(z,a) for a0,a1 in PADS for a in np.linspace(a0+8,a1-8,4) for z in(-38,38)]
SL=lambda a: slot2(44,17,a-90,(167*math.cos(RAD(a)),167*math.sin(RAD(a))))                 # окна в рёбрах колодки
def shoe():
    rim=ext(poly2(arc(189,27,153,40)+arc(183,153,27,40)),100,-50)
    w=poly2([(173,36),(171.5,62)]+arc(184.5,23,157,30)+[(-187,54),(-189,31),(-143,31),(-140,58),(-112,99)]+arc(150,137,45,20)+[(109,102),(124,72),(128,36)],2)
    w=w-circ2(20.3,(150,YR+.1))-circ2(28.2,PIN[0])-SL(66)-SL(95)-circ2(15,(167*math.cos(RAD(118)),167*math.sin(RAD(118))))
    web=[ext(w,8,z) for z in(22,-30)]; pins=[cyl(10,62,-31).translate((x,114,0)) for x in(112,-112)]
    rv=[tf(cyl(8,12,-7)+cyl(12.5,2.2,-8.6)+cyl(13.5,2.6,4.2),frame((189*math.cos(RAD(a)),189*math.sin(RAD(a)),z),(math.cos(RAD(a)),math.sin(RAD(a)),0))) for z,a in PR]
    rh=[tf(cyl(8.02,12,-7),frame((189*math.cos(RAD(a)),189*math.sin(RAD(a)),z),(math.cos(RAD(a)),math.sin(RAD(a)),0))) for z,a in PR]
    s=diff(union(rim,web),rh,[cyl(10.02,70,-35).translate((x,114,0)) for x in(112,-112)])
    return asm(('Колодка',s,'paint_black'),('Палец пружины',pins,'steel_dark',lambda c:(0,0,70)),('Заклёпка накладки',rv,'brass',lambda c:tuple(np.array([c[0],c[1],0])/math.hypot(c[0],c[1])*-34)),low=[(union(rim,web),'paint_black')],proxy=union(s,pins))
def lining():
    """накладка: середина на оси +Y, 8 потайных гнёзд под заклёпки"""
    s=ext(poly2(arc(209.4,63,117,22)+arc(189.05,117,63,22)),120,-60)
    h=[]
    for a in np.linspace(63+8,117-8,4):
        for z in(-38,38): t=frame((189*math.cos(RAD(a)),189*math.sin(RAD(a)),z),(math.cos(RAD(a)),math.sin(RAD(a)),0)); h.append(tf(cyl(8.3,30,-5,n=12)+cyl(15,30,4.1,n=16),t))
    return Part(diff(s,h),'friction')
SHOE,LIN=shoe(),lining()
for a,row in(('r',20),('f',49)):
    for up,T in((1,Tr(0,0,ZC[a])),(-1,Tr(0,0,ZC[a])@Rx(180))):
        for s in 'LR': q=-1 if MI(a,s) else 1; e=(0,q*up*170,410); A(a,row,SHOE,T,ex=e,side=s); A(a,21,LIN,[T@Rz((p0+p1)/2-90) for p0,p1 in PADS],ex=e,side=s)      # у зеркальной стороны местная ось Y смотрит вниз
# ролики
roll=Part(rev([(0,-31),(8.5,-31),(10,-29),(10,-22.2),(12,-21.6),(17,-19),(17,19),(12,21.6),(10,22.2),(10,29),(8.5,31),(0,31)],28),'steel_bright')
for a in 'fr': A(a,27,roll,[Tr(150,y,ZC[a]) for y in(YR,-YR)],ex=(75,0,440))
# стяжные пружины: крючок, витки, прямая середина, витки, крючок
def tspring():
    d,R,H=3.6,8.6,114.; n=15; p=3.7
    def coil(y0,turns,a0=0): 
        m=int(turns*10); return [(R*math.cos(2*pi*i/10+a0),y0+p*i/10,R*math.sin(2*pi*i/10+a0)) for i in range(m+1)]
    top=[(6.85*math.cos(RAD(t)),H+6.85*math.sin(RAD(t)),0) for t in(215,180,145,110,75,40,5,-30)]
    c2=coil(H-14-n*p-6,n); c1=coil(-(H-14)+6,n)
    bot=[(x,-y,z) for x,y,z in top]
    Q=bot+[(R*.6,-(H-14),0)]+c1+[(R,0,0)]+c2+[(R*.6,H-14,0)]+top[::-1]
    return Part(pipe(np.array(Q,float),d,r=0,n=6),'spring',proxy=union(*[tf(cyl(2*R-1,54),frame((0,q*(H-20),0),(0,-q,0))) for q in(1,-1)],cyl(1.6,3.2,-1.6).translate((0,H+6.6,0)),cyl(1.6,3.2,-1.6).translate((0,-H-6.6,0))))
SP=tspring()
for a,row in(('r',22),('f',50)): A(a,row,SP,[Tr(112,0,ZC[a])@Rz(180),Tr(-112,0,ZC[a])],ex=(0,0,410))
# ═════════ оси колодок, гайки, шайбы ═════════
def axpin():
    """ось колодки: большая и малая опорные шейки соосны, средняя шейка под колодку смещена на EXC; начало — ось концов"""
    s=union(cyl(37,LUG1-31.1+3,31.1,c=1.5),cyl(27.9,64.2,-33).translate((EXC,0,0)),cyl(25.9,26,-58.5,c=1),tf(fast.rod(20,1.5,29,c0=1.8),Tr(0,0,-87))); return Part(diff(s,box(40,6,6,(0,0,LUG1+3),a='ccl')),'steel_bright',proxy=union(cyl(37,LUG1-28.1,31.1),cyl(27.9,64.2,-33).translate((EXC,0,0)),cyl(25.9,26,-58.5),cyl(18.2,30,-87)))
AP=axpin(); w20=F.P(17); n20=fast.nut(20,1.5)
for a in 'fr':
    A(a,19,AP,[Tr(x,y,ZC[a]) for x,y in PINX],ex=(0,0,250)); pack(a,[inw(Tr(x,y,SH(a))) for x,y in PINX],[(17,w20),(16,n20)],ex=(0,0,-60))
F.per([16,17],2,'Рис. 41: гайки и шайбы осей колодок (поз. 13, 14 — по 4) даны на один мост: осей 8, поставлено по 8')
F.per(27,2,'Рис. 41: ролики (поз. 23 — 4 шт.) даны на один мост: в четырёх тормозах их 8'); F.per(4,2,'Рис. 41: шайба кулака (поз. 2 — 2 шт.) дана на один мост: кулаков 4'); F.per(35,6,'Рис. 41: маслёнка указана одна на узел: стоит на двух передних кронштейнах, двух задних кронштейнах и двух опорах — всего 6')
# ═════════ разжимные кулаки ═════════
def cam(zcam,zend,left,a_='f'):
    """S-образная головка и вал со шлицами; отверстие под шплинт у конца. z=0 — середина головки"""
    pr=[]
    for h in(0,180):
        for t in np.linspace(0,168,18): r=20+19.*(t/168)**1.25; pr.append((r,90+h+t))
    cs=poly2([(r*math.cos(RAD(q)),r*math.sin(RAD(q))) for r,q in pr],1.2)
    head_=diff(ext(cs,41,-19.5),[cyl(34.15,60,-30).translate((0,y,0)) for y in(YR,-YR)]); L=-zend; sp=62.
    ho=tf(cyl(6.6,60,-30,n=12),Tr(0,0,-L+6)@Rx(90)); s=union(head_,cyl(37.9,L-sp-21.4-16.2,-(L-sp-16.2)),cyl(44,4.6,-24),*([rev([(18.9,-134),(21.5,-131.5),(21.5,-128.5),(18.9,-126)],40)] if a_=='r' else []),spline_rod((37.6,2),sp).translate((0,0,-(L-16.2))),cyl(30,16.3,-L,c=1.5)); s=s-ho
    p=Part(s,'forged',proxy=union(head_,cyl(37.6,L-sp-37.2,-(L-sp-16.2)),cyl(33,sp+2,-(L-16.2)),cyl(30,16.3,-L))-ho)
    return p.mirror('y') if left else p
ZEND=dict(f=-286.,r=-589.)
for a,rows in(('f',(52,53)),('r',(28,29))):
    for s,row in zip('LR',rows): A(a,row,cam(ZC[a],ZEND[a]-ZC[a],False,a),Tr(150,0,ZC[a]),ex=(60,0,410),chir=True,side=s)
# ═════════ суппорты ═════════
def suport(a):
    d0,d1=DISC[a]; z0,z1=ZL(a); zc=ZC[a]; H=CrossSection.batch_hull
    c=lambda x,y,D: circ2(D,(x,y))
    zr=z1+(22 if a=='r' else 0)                                                   # верхний край чаши
    s=sunion(scyl(276,d1-d0,d0,2),srev([(120,d0),(138,d0),(138,zr),(126,zr),(126,d1),(120,d1)],r=2),srev([(127,z0),(159,z0),(159,z0+9),(138.5,z1),(127,z1)],r=2),k=4)
    lug=H([c(150,0,88),c(140,66,32),c(140,-66,32),c(118,52,20),c(118,-52,20),c(177,30,34),c(177,-30,34)]); base=H([c(*PINX[0],50),c(*PINX[1],50),c(-122,56,20),c(-122,-56,20)])
    s=sunion(s,sprism(lug,z1-z0,z0,3),sprism(base,z1-z0,z0,3),*[scyl(24,14,z0,2).tf(pl(RSC[a],q)) for q in SCR[a]],scyl(36,d1-d0+3,d0,1).tf(pl(*SEAT[a])),k=6)
    s=sunion(s,sprism(H([c(*PINX[0],52),c(*PINX[1],52),c(-134,34,12),c(-134,-34,12)]),LUG1-32,zc+32,3),sbox(11,76,zc+LUG1-4-z0,3,at=(-133.5,0,z0+2)),sbox(62,13,zc+40-z0,3,at=(-160,0,z0+4)),k=5)      # вилка: внутренняя и наружная щёки, перемычка между колодками
    if a=='f': s=sunion(s,*[sbox(12,20,z1-d1+2,2,at=(129,0,d1-2)).tf(Rz(q)) for q in(35,-35,-75)],k=4)
    s=s.cut(cyl(700,60,d0-60) if z0>d0 else (cyl(277,60,d0-60)-union([cyl(24,70,d0-65).translate(pl(RSC[a],q)[:3,3]) for q in SCR[a]]))+cyl(700,60,z0-60))                                                   # привалочная плоскость
    s=s.cut(ext(circ2(420)-circ2(277),60,z0-60)) if z0>d0 else s
    s=s.cut(ext(H([c(150,0,120),c(140,66,40),c(140,-66,40),c(118,52,20),c(118,-52,20),c(177,30,40),c(177,-30,40)]),30,z1),ext(circ2(400)-circ2(276),24,z1)-union(box(100,120,60,(-160,0,z1-10),a='ccl')))
    s=s.cut(cyl(243,60,d1+3.2),tf(cyl(33,20,d1+3.2),pl(*SEAT[a])),cyl(249.5,60,d1+12) if a=='r' else cyl(1,1),box(120,96 if a=='f' else 84,60,(115 if a=='f' else 108,0,z0-60),a='lcl')^cyl(420,300,-150),*[cyl(35,60,z0-60).translate((x,y,0)) for x,y in PINX])
    if a=='r': s=s.cut(cyl(142.1,80,-60)).drill([pl(86.5,22.5*i,d1) for i in range(16)],14.1)
    else: s=s.cut(ext((circ2(146)^rect2(128,200)).rotate(-FA),80,-60)).drill([(*uf(sx*84.,y),d1) for sx in(1,-1) for y in(-51,-17,17,51)],16.4).cut(tf(box(80,34,14,(118,0,d1+.01),a='ccl'),Rz(SPLB)))
    if a=='r': s=s.cut(ext((circ2(282)-circ2(240))^(rect2(80,54,0,(-125,48))+rect2(80,54,0,(-125,-48))),14,zc-32.5))      # проход рёбер колодок у осей
    if a=='f': s=s.cut(rev([(0,104),(108,104),(155,139),(0,139)],72))            # обход рёбер вращающейся ступицы
    if a=='r': s=s.cut(tf(cyl(34,70),frame(pl(100,118,-13)[:3,3],pl(1,118)[:3,3],(0,0,1))))            # смотровое окно в стенке чаши
    s=s.drill((150,0,z1),55,z1-z0+2).drill([(x,y,zc+LUG1+10) for x,y in PINX],37.1,LUG1-22).drill([(x,y,z1) for x,y in PINX],26,z1-z0-1).drill([(x,y,z0+20) for x,y in PINX],20.6,40).drill([inw(Tr(150+x,y,z0)) for x,y in QB[a]],10.9,z1-z0+2)
    s=s.drill([inw(pl(RSC[a],q,z0)) for q in SCR[a]],7.2,13).drill(pl(*SEAT[a]),22,60)
    return s.part('paint_frame',res=2.6,simplify=.12)
SF,SR=suport('f'),suport('r'); A('f',(46,47),SF,chir=True); A('r',18,SR,chir=True)
# заклёпки заднего суппорта к фланцу чулка
rv=Part(union(rev([(0,0),(12,0),(12,1.2),(10.3,4),(7,6),(0,6.6)],20),cyl(14,29.2,-29.1,n=20),rev([(0,-29.05),(11,-29.05),(11,-31),(8.5,-34),(0,-35)],20)),'zinc',proxy=cyl(24,5,0,n=16)+cyl(13.9,29,-29,n=16)+cyl(21,5,-34.05,n=16))
A('r',31,rv,[pl(86.5,22.5*i,DISC['r'][1]) for i in range(16)],ex=(0,0,90))
# болты переднего суппорта (М16×1,5 с гайками) — в составе «тормоз передний в сборе»: отдельной строки в каталоге нет
b16=fast.bolt(16,56,1.5,b=30,mat='steel_dark'); sw=fast.spring_washer(16); n16=fast.nut(16,1.5)
SB=[uf(sx*84.,y) for sx in(1,-1) for y in(-51,-17,17,51)]; zt=DISC['f'][1]+2.1
hw=sw.info['h']; KIT=lambda SB: asm(('Болт суппорта',b16,None,(0,0,90),[Tr(x,y,zt) for x,y in SB]),('Шайба пружинная',sw,None,(0,0,-30),[inw(Tr(x,y,-54.05)) for x,y in SB]),('Гайка болта суппорта',n16,None,(0,0,-55),[inw(Tr(x,y,-54.1-hw)) for x,y in SB]))
A('f',(2,1),KIT([(x,-y) for x,y in SB]),ex=(0,0,120),side='L'); A('f',(2,1),KIT(SB),ex=(0,0,120),side='R')
# ═════════ кольца АБС и маслоуловители ═════════
def abs_ring(r0,z0,hc):
    """возбудитель датчика: посадочный поясок, диск и 80 торцевых зубьев к мосту"""
    s=rev([(r0,z0+1),(118,z0),(118,z0+10),(r0+9,z0+10),(r0+9,z0+hc),(r0,z0+hc)],80)
    return Part(diff(s,[tf(box(24,4.3,5.2,(110.5,0,z0-.2),a='ccl'),Rz(4.5*i)) for i in range(80)],[tf(box(16,8,3,(104,0,z0+9),a='ccl'),Rz(45*i)) for i in range(8)]),'steel',proxy=s)
A('f',51,abs_ring(83.02,-7,18),ex=(0,0,760)); A('r',24,abs_ring(86.02,-12,18),ex=(0,0,760))
def oil_r():
    """маслоуловитель задний: чаша, зажатая гайками шпилек к барабану изнутри, с горловиной вокруг хвостовика; за отбортовкой — кольцо поз. 21"""
    s=rev([(100.5,101.05),(100.5,103.95),(155.6,103.95),(158.6,98.55),(168,98.55),(168,96.0),(157.2,96.0),(154.4,101.05)],96)+rev([(92.3,20),(92.3,90),(100.5,103.95),(103,103.95),(103,101.05),(94.8,88),(94.8,22),(109.4,13.5),(109.4,4),(107.4,4),(107.4,12.4)],96)
    return drill(s,holes8,21)
A('r',23,oil_r(),ex=(0,0,640),mat='zinc'); A('r',25,oring(326.5,3.6),Tr(0,0,98.6),ex=(0,0,860))
def oil_f():
    """маслоуловитель передний: кольцо под болтами суппорта с внутренней отбортовкой и лотком вниз"""
    z=DISC['f'][1]+.03; s=ext(circ2(217)-circ2(123),2,z)+tube(217,213,8,z)+tube(127,123,9,z-7)
    s=diff(s,tf(box(20,24,20,(107,0,z+2),a='ccl'),Rz(SPLB)))
    tr=union(box(56,24,2,(130,0,z),a='ccl'),[box(50,2,8,(131,y,z),a='ccl') for y in(-11,11)],tf(box(16,24,2,(0,0,0),a='lcl'),Tr(157,0,z)@Ry(40))); s=s+tf(tr,Rz(SPLB))
    s=diff(s,[cyl(17,20,z-8).translate((x,y,0))+cyl(30,20,z+2).translate((x,y,0)) for x,y in SB],tf(cyl(46,30,z-10),pl(*SEAT['f'])))
    return max(s.decompose(),key=lambda q:q.volume())
A('f',48,oil_f(),ex=(0,0,210),chir=True,mat='zinc')
# ═════════ кронштейн датчика ═════════
def clipb():
    """втулка датчика: буртик снаружи суппорта, прорезная гильза, зажим с ушком"""
    s=union(tube(21.6,16.2,20,-15),rev([(8.1,0),(14.5,0),(14.5,2.4),(8.1,2.4)],28)); s=diff(s,box(30,2.2,12,(0,0,-15.1),a='lcl'),box(30,2.2,12,(0,0,-15.1),a='rcl'))
    ear=diff(box(13,9,2.4,(-20,0,0),a='ccl')+cyl(9,2.4).translate((-26,0,0)),cyl(4.4,9,-3).translate((-26,0,0))); return asm(('Втулка с ушком',s+ear,'zinc_white'),('Пружинный зажим',tube(16.19,14.6,10,-13),'spring',(0,0,-28)))
CB=clipb()
for a in 'fr': A(a,30,CB,pl(*SEAT[a],DISC[a][1]+3.25)@Rz(SEAT[a][1]+90),ex=(0,0,110))
# ═════════ щитки: две половины, стянутые по стыку болтами с гайками ═════════
def shield(a,right):
    z=SH(a)+1; d=23.5; s=rev_sheet([(RIN[a],z),(193,z),(204,z-d),(221,z-d),(225,z-d-9)],2,r=2,n=96)
    h=[cyl(60,40,z-20).translate((150,0,0))]+[cyl(21,40,z-20).translate((x,y,0)) for x,y in PINX]+[tf(cyl(9,40,z-20),pl(RSC[a],q)) for q in SCR[a]]+[cyl(13,40,z-20).translate((150+x,y,0)) for x,y in QB[a]]
    if a=='r': h+=[tf(ext(slot2(46,34,90),60,z-40),pl(171,q)) for q in(-99,-135)]+[tf(cyl(28,40,z-20),pl(*SEAT[a]))]      # смотровые окна, проход датчика АБС
    lip=tube(2*RIN[a]+.6,2*RIN[a]-3,10 if a=='f' else 6,z-(9 if a=='f' else 5))-union([cyl(26,30,z-20).translate(pl(RSC[a],q)[:3,3]) for q in SCR[a]]+[cyl(48,30,z-20).translate((x,y,0)) for x,y in PIN]+[box(90,120 if a=='f' else 82,30,(150,0,z-20),a='ccl')])      # отбортовка по внутренней кромке, прервана у крепежа
    h+=[tf(ext(poly2([(120 if a=='f' else 100,-21),(142,-20),(203,-2),(203,2),(142,20),(120 if a=='f' else 100,21)]),60,z-40),Rz(SPLB))]                          # клиновой просвет внизу
    s=diff(s+lip,h); T=Rz(SPL); half=tf(box(300,600,300,(.35 if not right else -.35,0,-150),a='lcl' if not right else 'rcl'),T@Rz(-90)); s=s^half
    sg=-1 if not right else 1                                                 # со стороны половины: ушки на стыке, отогнутые внутрь машины
    for r0 in(212.5,-212.5):
        s=s+tf(box(18,2,17,(r0,sg*(.35+1),z-d-17),a='ccl')-tf(cyl(9,20,-10),frame((r0,0,z-d-9.5),(0,1,0))),T)
    return Part(s,'paint_black')
for a,rows in(('r',(12,15)),('f',(44,45))):
    for right,row in((True,rows[0]),(False,rows[1])):
        n=np.array([math.cos(RAD(SPL+90)),math.sin(RAD(SPL+90)),0])*(1 if right else -1); A(a,row,shield(a,right),ex=np.array([0,0,-210])+n*28,chir=True)
b812=F.P(13); w8=F.P(14); n8=F.P(39)
for a in 'fr':
    pack(a,[inw(pl(RSC[a],q,SH(a))) for q in SCR[a]],[(14,w8),(13,b812)],ex=(0,0,-230)); z=SH(a)+1-23.5-9.5
    for r0 in(212.5,-212.5):
        T=Rz(SPL)@frame((r0,0,z),(0,1,0),(1,0,0)); pack(a,[T@Tr(0,0,2.4)],[(13,b812)],ex=(0,0,-210)); pack(a,[T@Tr(0,0,-2.4)@Rx(180)],[(14,w8),(39,n8)],ex=(0,0,-210))
# ═════════ опора кулака, кронштейны, втулки, кольца, маслёнки ═════════
OFF=Tr(150,0,0)
def opora():
    zi=SH('r'); s=union(ext(rect2(76,76,9),10,zi-10),cyl(54.9,29,zi-.1,c2=1),cyl(54.4,20.5,zi-20.4,c=1.5)); g=zi-15.5
    s=union(s,tf(cyl(14,10),frame((0,24,g),(0,1,0)))); s=diff(s,cyl(46.1,60,zi-26),tf(cyl(5.95,30),frame((0,15,g),(0,1,0))))
    return drill(s,[Tr(x,y,0) for x,y in QB['r']],13),g
OP,gz=opora(); zi=SH('r'); BUSH_=lambda L: Part(diff(tube(46.05,38.15,L,c=.8,ci=.6),torus(38.6,2,L/2)),'bronze'); RNG=Part(rev([(19.0,0),(23.05,0),(23.05,3.8),(19.0,3.8),(20.2,1.9)],36),'rubber')
[A('r',34,OP,OFF@Rz(0 if s_=='L' else 180),ex=(0,0,-110),mat='cast_iron',side=s_) for s_ in 'LR']      # деталь одна на обе стороны: справа повёрнута на 180°, чтобы бобышка маслёнки смотрела туда же
B1=BUSH_(40.5); A('r',33,B1,OFF@Tr(0,0,zi-16),ex=(0,0,-60)); A('r',32,RNG,[OFF@Tr(0,0,zi+25)],ex=(0,0,40)); A('r',32,RNG,[OFF@Tr(0,0,zi-20.4)],ex=(0,0,-150))
GR=fast.grease(6,1.0); A('r',35,GR,frame((150,34,gz),(0,1,0)),ex=(0,60,-110))
b35=F.P(38); w12=F.P(36); s12=F.P(37); pack('r',[inw(Tr(150+x,y,zi-10)) for x,y in QB['r']],[(36,w12),(37,s12),(38,b35)],ex=(0,0,-120))
TB=(ZREG['r']+34.,ZREG['r']+99.); PB=port(28,'кронштейн кулака болты',F.base); XB=-3600.-PB[0][0,3]                                   # торцы втулки кронштейна; плоскость площадки моста в осях тормоза
QA=[(float((np.linalg.inv(G['r','L'])@t)[1,3]),float((np.linalg.inv(G['r','L'])@t)[2,3])) for t in PB if t[1,3]>0]; TL=14.        # три болта М14 (высота; вдоль вала), толщина лап
def br6():
    """кронштейн заднего кулака: площадка с тремя лапами к балке моста, втулка вала, литой короб с рёбрами и плита под два болта тормозной камеры"""
    c=lambda x,y,D: circ2(D,(x,y)); yc=LV['r']; zp=ZREG['r']; toX=lambda b: b.tf(np.array([[0,0,1,XB],[1,0,0,0],[0,1,0,0],[0,0,0,1]],float))          # эскиз (высота, вдоль вала) → плита по X
    foot=CrossSection.batch_hull([c(y,z,30) for y,z in QA]); s=sunion(toX(sprism(foot,11,0,2)),*[toX(scyl(32,TL,0,2).mv(y,z)) for y,z in QA],scyl(62,TB[1]-TB[0],TB[0],2).mv(150),k=5)
    wall=poly2([(XB,-34),(112,-44),(198,-46),(281,yc-80),(281,yc+80),(260,yc+80),(122,86),(XB,84)],8); band=wall-wall.offset(-9); dr=np.array([math.cos(RAD(49)),math.sin(RAD(49))])
    cross=CrossSection.batch_boolean([rect2(8,400).rotate(49).translate(tuple(np.array([150,0])+dr*t)) for t in(66,104,142)],OpType.Add)^wall.offset(-4)      # короб открыт к колесу: дно, борта, три поперечных ребра
    s=sunion(s,sprism(wall,11,TB[0]+1,2),sprism(band,41,TB[0]+6,2),sprism(cross,31,TB[0]+6,2),sbox(13,160,116,4,at=(276.5,yc,zp-37)),*[sgusset(40,34,9,R=30).tf(frame((271,yc+q*37,TB[0]+2),(0,0,-1),(-1,0,0))) for q in(1,-1)],
        sbox(66,9,40,2,at=(XB+38,0,TB[0]+8)),scyl(20,14).tf(frame((150,24,TB[0]+34),(0,1,0))),k=4)
    s=s.face(frame((282,yc,zp),(1,0,0))).cut(ext(rect2(500,500)-rect2(40,190,0,(280,yc))-rect2(60,400,0,(XB+TL+2-30,0)),60,TB[0]-59.98))
    s=s.cut(tf(cyl(60,80,-40),frame((277,yc,zp),(1,0,0)))).cut(box(60,500,300,(XB,0,TB[0]),a='hcc')).drill([frame((282,yc+q*60.3,zp),(1,0,0)) for q in(1,-1)],17,30,name='камера').cut(*[tf(cyl(15,60,-30),t) for t in QE],*[tf(cyl(30,48,0),t) for t in QE])
    s=s.face(frame((150,38,TB[0]+34),(0,1,0)),D=30).drill(frame((150,38,TB[0]+34),(0,1,0)),6.1,22).drill((150,0,0),46.1,2000)
    return s.part('paint_frame',res=2.2,simplify=.12)
QE=[frame((XB+TL,y,z),(1,0,0)) for y,z in QA]
BR6=br6(); DR=370.; A('r',(8,9),BR6,ex=(0,0,-430+DR),chir=True)                     # DR — в разнесённом виде узел у редуктора и так далеко от щита
A('r',33,B1,OFF@Tr(0,0,TB[0]+12.3),ex=(0,0,-360+DR)); A('r',32,RNG,[OFF@Tr(0,0,TB[1]-3.9)],ex=(0,0,-330+DR)); A('r',32,RNG,[OFF@Tr(0,0,TB[0]+.1)],ex=(0,0,-520+DR)); A('r',35,GR,frame((150,38,TB[0]+34),(0,1,0)),ex=(0,60,-430+DR))
b14=fast.bolt(14,35,1.5); s14=F.P(10); pack('r',QE,[(10,s14),(11,b14)],ex=(20,0,-430+DR))
def upor():
    """упор скобы регулятора: полка приварена к дну короба, стойка с выштампованным носком входит в паз скобы. Начало — середина паза на привалочной плоскости, X — от вала"""
    st=on('xz',ext(poly2([(-6,-4),(22,-4),(22,-44),(5,-52),(5,-70),(-5,-70),(-5,-50),(-6,-44)],1.5),5,-2.5)); s=union(st,ext(poly2([(-6,-2.5),(22,-2.5),(22,22),(16,28),(0,28),(-6,22)],2),4,-4.0)); return Part(diff(s,cyl(7,10,-6).translate((8,15,0))),'zinc')
A('r',7,upor(),Tr(198,-26,TB[0]+.93)@Rz(math.degrees(math.atan2(-26,48))),ex=(110,-40,-480+DR))
TF_=(-208.,42.); QBF=[(float(v[0]),float(v[1])) for v in ((Rz(FA)@np.array([x,y,0,1.])) for x,y in QB['f'])]      # торцы трубы; болты фланца в осях рычага
def br37():
    """кронштейн передней камеры: труба вала с фланцем на четырёх ушках и дуга к С-образной плите камеры (окно под шток открыто к середине машины)"""
    z=SH('f'); c=lambda x,y,D: circ2(D,(x,y)); yc=LV['f']; zp=ZREG['f']
    fl=CrossSection.batch_boolean([CrossSection.batch_hull([c(150+x,y,25) for x,y in(QBF[0],QBF[3])]),CrossSection.batch_hull([c(150+x,y,25) for x,y in QBF[1:3]]),c(150,0,61.6)],OpType.Add)
    s=sunion(sprism(fl,12,z-12,2),scyl(56,z-6-TF_[0],TF_[0],2).mv(150),*[ssweep([(150,q*20,z-6),(150,q*27,z-22),(150,q*22,z-60)],[(12,20,3),(12,14,3),(10,8,3)],up=(1,0,0)) for q in(1,-1)],k=5)
    s=sunion(s,sbox(14,162,80,4,at=(77,yc,zp-34)),*[scyl(36,20,r=2).tf(frame((66,yc+q*60.3,zp),(1,0,0))) for q in(1,-1)],
        ssweep([(150,18,zp+66),(142,48,zp+62),(118,76,zp+52),(84,yc-54,zp+34)],[(38,16,5),(36,15,5),(34,14,5),(32,14,5)],up=(1,0,0)),ssweep([(158,18,zp+70),(168,66,zp+62),(154,128,zp+54),(120,176,zp+48),(82,yc+58,zp+34)],[(34,15,5),(28,14,5),(28,14,5),(28,14,5),(30,14,5)],up=(1,0,0)),
        ssweep([(128,66,zp+58),(163,96,zp+58)],[(16,9,3),(16,9,3)],up=(0,0,1)),k=6)
    s=s.face(frame((65,yc,zp),(-1,0,0))).cut(cyl(200,40,z)).cut(tf(cyl(48,70,-35),frame((77,yc,zp),(1,0,0))),box(60,48,80,(77,yc,zp-80),a='ccl')).drill([frame((65,yc+q*60.3,zp),(-1,0,0)) for q in(1,-1)],16.5,40,name='камера')
    s=s.drill([Tr(150+x,y,z) for x,y in QBF],13,30).cut(*[cyl(27,60,z-72).translate((150+x,y,0)) for x,y in QBF]).cut(ext(rect2(260,300),60,TF_[0]-60)^ext(circ2(80,(150,0)),70,TF_[0]-65)); m=s.cast(res=2.2,simplify=.12)
    zg=-60.; m=union(m,tube(54.9,45,TF_[1]-z+2,z-2).translate((150,0,0)),tf(cyl(14,12),frame((150,26,zg),(0,1,0)))); m=diff(m,cyl(46.1,400,-300).translate((150,0,0)),tf(cyl(5.95,30),frame((150,10,zg),(0,1,0))))
    bs=[tube(46.05,38.15,50,z0,c=.8).translate((150,0,0)) for z0 in(TF_[1]-54.5,TF_[0]+4.5)]
    return asm(('Кронштейн',m,'paint_frame'),('Втулка вала',bs,'bronze',lambda c:(0,0,75 if c[2]>-150 else -75)))
BR37=br37(); A('f',(43,42),BR37,VF,ex=(0,0,-400),chir=True)
A('f',32,RNG,[OFF@Tr(0,0,TF_[1]-3.9)],ex=(0,0,-60)); A('f',32,RNG,[OFF@Tr(0,0,TF_[0]+.1)],ex=(0,0,-540)); A('f',35,GR,VF@frame((150,38,-60),(0,1,0)),ex=VF[:3,:3]@np.array([0,60,-400.]))
QF=[inw(Tr(150+x,y,SH('f')-12)) for x,y in QB['f']]; pack('f',QF[:3],[(37,s12),(41,b35)],ex=(0,0,-430)); pack('f',QF[3:],[(36,w12),(37,s12),(41,b35)],ex=(0,0,-430))
# ═════════ регулировочные рычаги ═════════
GRF=frame((44.7*math.cos(RAD(215)),44.7*math.sin(RAD(215)),0),(math.cos(RAD(215)),math.sin(RAD(215)),0))
def regul(L,sp=0.):
    """регулятор: корпус с рычагом, червяк с шестигранным хвостовиком, червячное колесо со шлицами, крышки на заклёпках, поводок скобы"""
    s=sunion(scyl(90,44,-22,3),ssweep([(0,20,0),(0,62,0),(0,L,0)],[(62,34,8),(44,24,6),(30,16,5)],up=(1,0,0)),scyl(34,20,-10,2).mv(0,L),scyl(36,80,-40,3).tf(Tr(0,41,0)@Ry(90)),scyl(20,10).tf(frame((-24,64,0),(-.8,.6,0))),k=6)
    s=s.cut(cyl(78.4,30,14),cyl(78.4,30,-44),cyl(66,60,-30),tf(cyl(24,70,-35),Tr(0,41,0)@Ry(90)),tf(cyl(26,8,33),Tr(0,41,0)@Ry(90)),tf(cyl(26,10,-42),Tr(0,41,0)@Ry(90))).drill((0,L,0),14.2).drill((0,L-30,0),12.2).cut(tf(cyl(5.95,20,-14),GRF),*[tf(cyl(6.3,60,-30,n=12),pl(34.4,a)) for a in(20,200,250,290,340)]); body=s.cast(res=1.9,simplify=.12)
    wh=ext(gear2(3,19),26,-13)^cyl(64,60,-30); wh=wh+cyl(50,56,-28,c=1.5); wh=wh-spline_cut((38,2),70,-35).rotate((0,0,sp))      # sp — поворот шлицев относительно рычага
    w=worm(3,1,22,52).bodies[0][0]; b=w.bounding_box(); w=w.translate((0,0,-(b[2]+b[5])/2)); w=union(w,cyl(14,72,-28),hexp(12,12).translate((0,0,44)),cyl(18,3,41)); w=tf(w,Tr(0,41.5,0)@Ry(90))
    cov=[diff(cyl(78,3,14.05 if q>0 else -17.05),[cyl(50.6,60,-30)]+[tf(cyl(6.05,60,-30,n=12),pl(34.4,a)) for a in(20,200,250,290,340)]) for q in(1,-1)]; rvs=[tf(cyl(6,38,-19,n=12)+cyl(9,1.6,-18.6,n=12)+cyl(9,1.6,17,n=12),pl(34.4,a)) for a in(20,200,250,290,340)]
    plug=tf(cyl(25.8,5,-39),Tr(0,41,0)@Ry(90)); ctl=diff(ext(CrossSection.batch_hull([circ2(64),circ2(22,(48,-26))])-circ2(51)-slot2(16,8,-28,(48,-26)),3,-25.2),cyl(1,1,90))
    arrow=ext(poly2([(-9,0),(-1,7),(-1,3),(9,3),(9,-3),(-1,-3),(-1,-7)]),1,0).translate((0,L*.56,7.6 if L<170 else 9))-body
    return asm(('Корпус с рычагом',Part([(body,'paint_black')]+([(arrow,'paint_black')] if arrow.volume()>1 else [])),None),('Червячное колесо',wh-tf(cyl(24.5,80,-40),Tr(0,41.5,0)@Ry(90)),'steel_dark',(0,0,-75)),('Червяк',w,'steel_bright',(95,0,0)),('Крышка корпуса',cov,'zinc',lambda c:(0,0,60 if c[2]>0 else -115)),
        ('Заклёпка крышки',rvs,'zinc_white',(0,0,95)),('Заглушка червяка',plug,'zinc',(-60,0,0)),('Поводок',ctl,'zinc',(0,0,-150)),('Втулка пальца',tube(14.15,12.1,20,-10).translate((0,L,0)),'bronze',(0,0,40)),('Маслёнка',GR.tf(GRF),None,(-40,-28,0)),proxy=union(body-cyl(37,90,-45),wh,plug)),None
WA=Part(diff(cyl(58,2.4),cyl(39.2,9,-3)),'steel_bright',h=2.4); W2=Part(tube(52,30.6,4,c=.6),'zinc',h=4); ct=fast.cotter(6,44,hole_l=30); ct.proxy=None      # проверки — по настоящему телу: с усиками и ушком
for a,row in(('r',5),('f',40)):
    zr=ZREG[a]; R,_=regul(LV[a],FA if a=='f' else 0.); dr_=DR if a=='r' else 0.; A(a,row,R,(VF if a=='f' else np.eye(4))@Tr(150,0,zr),ex=(0,0,-620+dr_),chir=True); z1=TB[0] if a=='r' else TF_[0]
    g=(z1-(zr+28)); A(a,6,WA,[OFF@Tr(0,0,z1-2.45)],ex=(0,0,-560+dr_)); A(a,6,WA,[OFF@Tr(0,0,zr+28.05)],ex=(0,0,-590+dr_))
    A(a,4,W2,OFF@Tr(0,0,zr-32.1),ex=(0,0,-690+dr_)); A(a,3,ct,OFF@Tr(0,0,ZEND[a]+6)@Rz(90)@Rx(90)@Tr(-15.5,0,0),ex=(0,60,-720+dr_))
# ═════════ порты ═════════
order=[('f','L'),('f','R'),('r','L'),('r','R')]
def W(a,s,T,v=False): T=(VF if v and a=='f' else np.eye(4))@np.asarray(T,float); return G[a,s]@(M@T@M if MI(a,s) else T)
upx=lambda o,z: frame(o,z,(0,1,0))
CH=dict(f=upx((65,LV['f'],ZREG['f']),(-1,0,0)),r=upx((282,LV['r'],ZREG['r']),(1,0,0)))
F.port('камера',[W(a,s,CH[a],True) for a,s in order],'плоскость кронштейна под тормозную камеру (перед. лев., перед. прав., зад. лев., зад. прав.), +Z — из кронштейна к камере, X — вверх; шток выходит из камеры навстречу, через окно; до оси пальца рычага: спереди 85, сзади 132 мм; свободный объём: спереди Ø165×115, сзади Ø185×285 от плоскости',D_f=48,L_f=115,L_r=285,D_r=60,l_f=85,l_r=132)
F.port('камера болты',[W(a,s,CH[a]@Tr(q*60.3,0,0),True) for a,s in order for q in(1,-1)],'по два отверстия под шпильки камеры, шаг 120,6 мм по вертикали; толщина стенки: спереди 20, сзади 13 мм',d=16,t_f=20,t_r=13)
F.port('рычаг тормоза',[W(a,s,frame((150,LV[a],ZREG[a]),(0,0,1),(0,1,0)),True) for a,s in order],'ось отверстия Ø12 рычага регулятора под палец вилки камеры (середина ширины), +Z — вдоль оси (наружу машины), X — вверх, вдоль рычага; ширина рычага 20',d=12,t=20)
F.port('датчик абс',[W(a,s,pl(*SEAT[a],DISC[a][1]-12)@Rx(180)) for a,s in order],'гнездо датчика АБС Ø14,6 (втулка-зажим поз. 25), +Z — из гнезда внутрь машины (откуда вставляется датчик); торец датчика — на глубине 21 мм от начала рамки, зазор до зубьев ≈1 мм',d=14.6,depth=21)
F.port('шланг',[W('r',s,frame((276.5,LV['r']+80,ZREG['r']),(0,1,0),(1,0,0))) for s in 'LR'],'верхняя кромка плиты кронштейна задней камеры (лев., прав.): место хомута тормозного шланга',t=13)
F.view=[dict(dir='135,28',ex=1.0,only='1,2,3,4,13,14,16,17,19,21,26,27,30,32,35,36,37,39,6,40,41,42,43,44,45,46,47,48,49,50,51,52,53',cut='-y=0',zoom='41.043,41.002,41.052*2.1',crop=(0,0,.72,1)),dict(dir='135,28',ex=1.0,cut='-y=0',zoom='41.008,41.028*2.1',crop=(.28,.12,1,1))]
F.notes+=['Рис. 41: исполнение РЗАА — барабан Ø420, накладки 120 мм, литые колодки с двумя рёбрами; ось кулака в 150 мм от центра колеса, ролики Ø34 на ±37 от неё, оси колодок Ø28 в 169 мм от центра на ±30 — по разрезам переднего тормоза и задней ступицы РЗАА. Размеры с картинок Ø380 (другой завод) не взяты',
 'Рис. 41: задние разжимные кулаки — ЗА мостом (X=−3750, Z=480), валы длинные: опора поз. 29 у щита, кронштейн поз. 6 на трёх болтах М14 к площадке балки у редуктора; рычаги вверх, камеры за мостом осью вдоль X, вилкой вперёд — по фотографиям моста',
 f"Рис. 41: задний рычаг и камера стоят на |Y|={781+ZREG['r']:.0f}, а не 215: ближе к середине вал и рычаг задели бы задний колпак моста",
 'Рис. 41: суппорт держит оси колодок вилкой (наружная и внутренняя щёки, перемычка между колодками); концы осей эксцентричны средней шейке на 2,5 мм; маслоуловитель, барабан и фланец задней ступицы собраны в порядке разреза РЗАА — барабан изнутри фланца',
 'Рис. 41: у задних щитков внутренний вырез Ø226 — сразу за фланцем моста, отверстие кулака отдельное (чертёж, sec_rear_hub_rzaa); у передних вырез Ø281: внутрь щитка выступает чаша суппорта, поэтому отверстие кулака сливается с вырезом, на чертеже между ними перемычка',
 'Рис. 41: болты М16×1,5 крепления передних суппортов к кулакам в каталоге отдельной строкой не показаны — включены в строки «Тормоз передний в сборе»',
 'Рис. 41: передний тормоз повёрнут так, что разжимной кулак стоит впереди вверху (44° над горизонтом; на разрезах ≈54°, больше не даёт гайка верхнего рычага рис. 32); камера сзади рычага, над поворотным кулаком, шток вперёд; плечи рычагов спереди и сзади одинаковые, 145 мм — как на чертеже']
F.save()
