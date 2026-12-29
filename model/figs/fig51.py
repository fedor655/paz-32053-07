"""Рис. 51 — электрооборудование автобуса: наружные фонари, плафоны, лампы, выключатели, датчики, сигналы, предохранители, блок АБС.
На листах каталога это схема, поэтому места приборов взяты из портов соседних рисунков, руководства (docs/refs.md) и фотографий (docs/photo.md)."""
import sys,os; sys.path.insert(0,os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from registry import *; import elec; from elec import *; from elec import _B,_bulbseat; import fast; from core import named,split; from layout import *
F=Fig(51); F.dups(); A=np.array
X_,Y_,Z_=(1,0,0),(0,1,0),(0,0,1)
# вводы проводов рис. 55 в корпусах приборов: строка → [(точка на наружной стенке, ось наружу, Ø провода, части, глубина)], оси машины
_dn,_up=(0,0,-1),(0,0,1)
WIN={76:[((-1210,-969,2467.1),_up,3.,'Корпус|Отражатель',8)],58:[((616.3,-470,1590),(-1,0,0),3.,'Корпус',8)],25:[((-900,944.95,1004.2),(0,-1,0),5.,'Крышка задняя',9)],
 5:[((x,-633.5,z),(0,0,q),8. if (x,q)==(-1925,1) else 5.,'Крышка',3) for x in(-1925,-1905) for z,q in((743.4,-1),(806.6,1))],88:[((967,y,1406.6),_up,3.,'Крышка',3) for y in(792,808)],89:[((967,y,1274.4),_dn,3.,'Крышка',3) for y in(794,806)],
 100:[((-1818,-1175.5,1566.74),_dn,2.2,'Корпус',4.5)]}
def bore(row,p,at):
    """просверлить вводы: первая рамка at, рядом с которой лежит точка, даёт место в осях детали (сетка у всех экземпляров общая)"""
    B=p.bbox(); lo,hi=A(B[0],float),A(B[1],float); C=[]
    for q,n,D,names,dp in WIN[row]:
        for T in at:
            M=inv(T); c,a=pt(M,q),vec(M,n)
            if (c>lo-2).all() and (c<hi+2).all(): C.append((tf(cyl(D+1.9,dp+2.,-dp,n=18),frame(c,a)),names.split('|'))); break
        else: print('  !! ввод: не найден прибор',row,q)
    q=Part([(union(b)-union(*[c for c,k in C if subname(m) in k]) if any(subname(m) in k for _,k in C) else b,m) for b,m in p.bodies],low=p.low); q.info.update(p.info); return q
_add=F.add
def _add_bored(row,part,at=None,*a,**k):
    if row in WIN and part is not None and at is not None: part=bore(row,part,at if isinstance(at,(list,tuple)) else [at])
    return _add(row,part,at,*a,**k) if at is not None else _add(row,part,*a,**k)
F.add=_add_bored
def zv(T,s,extra=(0,0,0)): return tuple(np.asarray(T)[:3,2]*s+A(extra,float))
def subname(m): return getattr(m,'sub','')
def plus(p,*items):
    """добавить к библиотечной детали свои именованные части (имена библиотеки остаются без приставки)"""
    q=asm(*items); r=Part(list(p.bodies)+list(q.bodies),low=(list(p.low)+[(b,str(m)) for b,m in q.bodies if b.volume()>800]) if p.low else None); r.info.update(p.info); return r
def pierce(p,names,*cuts):
    """прорезать отверстия в указанных частях, сохранив имена"""
    c=union(*cuts); q=Part([((b-c) if subname(m) in names else b,m) for b,m in p.bodies],low=p.low); q.info.update(p.info); return q
def drop(p,*names): q=Part([(b,m) for b,m in p.bodies if subname(m) not in names],low=p.low); q.info.update(p.info); return q
def rename(p,a,b_):
    q=Part([(b,SM(m,b_,m.ex,m.gid) if subname(m)==a else m) for b,m in p.bodies],low=p.low); q.info.update(p.info); return q
def stap(d,L): return fast.screw(d,L,head_='pan')
def dims(n,name,W,H):
    q=ports(n)[name]; return q.get('W',W),q.get('H',H)
# ════════ наружные прямоугольные фонари ════════
def lamp(w,h,depth,color,at,kind='A12-21',d=4,L=14,nut=None,wires=26,ribs=6.0,screws=2,flag=False):
    """фонарь: корпус, отражатель, патрон, прокладка, рассеиватель на двух винтах; крепится винтами изнутри корпуса (at — точки), nut — толщина листа, за которым гайки"""
    p=rename(lamp_rect(w,h,[color],depth,kind=kind,wires=wires,ribs=ribs,screws=screws,bulb=flag),'Винт','Винт рассеивателя'); D=d*2.15
    p=pierce(p,('Корпус',),*[cyl(d+.4,8,-2).translate((x,y,0)) for x,y in at]); p=pierce(p,('Отражатель',),*[cyl(D+1.2,6,1).translate((x,y,0)) for x,y in at])
    it=[('Винт крепления',stap(d,L),None,(0,0,40),[Tr(x,y,2.43) for x,y in at])]
    if nut: n=fast.nut(d); w_=fast.washer(d); hw=w_.info['h']; it+=[('Шайба',w_,None,(0,0,-34),[Tr(x,y,-nut-.02)@Rx(180) for x,y in at]),('Гайка',n,None,(0,0,-46),[Tr(x,y,-nut-.04-hw)@Rx(180) for x,y in at])]
    return plus(p,*it)
B21,B5=[],[]                    # рамки ламп А12-21-3 и А12-5: (рамка, вынос)
def put(row,part,at,ex,blist,dz=95.0):
    """поставить фонарь и запомнить места ламп: лампа отдельной строкой уходит дальше рассеивателя"""
    F.add(row,part,at,ex=[zv(T,ex) for T in at]); bs=part.info.get('bulb'); bs=bs if isinstance(bs,list) else [bs]
    if blist is not None: blist+=[(T@b,zv(T,ex+dz)) for T in at for b in bs]
pair=lambda n,name: port(n,name)
two=lambda dx,dy=0: [(-dx,-dy),(dx,dy)]
UP=[T@Tr(0,0,.05) for T in pair(63,'указатель поворота')]; PF=[T@Tr(0,0,.05) for T in pair(63,'подфарник')]; GV=[T@Tr(0,0,.05) for T in pair(63,'габарит верхний')]
w,h=dims(63,'указатель поворота',115,82); put(78,lamp(w,h-.6,42,'orange',two(42),d=4),UP,190,B21)
w,h=dims(63,'подфарник',115,60); put(62,lamp(w,h-.6,40,'clear',two(42),kind='A12-5',d=4),PF,190,B5)
w,h=dims(63,'габарит верхний',116,54); put(61,lamp(w,h,42,'clear',two(42),kind='A12-5',d=4,wires=12),GV,170,B5)      # хвостики короткие: за фонарём до облицовки 63.011 мало места
FN=pair(72,'фонарь'); fw,fh=dims(72,'фонарь',118,94); r3=lambda k: [FN[k]@Tr(0,0,.5),FN[k+3]@Tr(0,0,.5)]; q4=lambda w,h: [(-w/2+10,h/2-9),(w/2-10,-h/2+9)]
if 'W' in ports(72)['фонарь']: q4=lambda w,h: two(ports(72)['фонарь'].get('dx',42))
put(90,lamp(fw,fh,44,'orange',q4(fw,fh)),r3(0),200,B21); put(91,lamp(fw,fh,44,'red',q4(fw,fh)),r3(1),200,B21); put(92,lamp(fw,fh,44,'clear',q4(fw,fh)),r3(2),200,B21)
b59=lambda name: [T@Tr(0,0,.12) for T in pair(59,name)]; vv59=lambda name: 26 if any(k in ports(59)[name] for k in('ввод','D','wire')) else 0      # провод сквозь нишу — когда в бампере есть отверстие
put(74,lamp(146,76,46,'red',two(46),d=6,L=16,nut=2.3,wires=vv59('противотуманный')),b59('противотуманный'),200,B21); put(69,lamp(125,70,42,'red',two(46),kind='A12-5',d=6,L=16,nut=2.3,wires=vv59('задний ход')),b59('задний ход'),200,B5)
GZ=pair(72,'габарит верхний'); gp=ports(72)['габарит верхний']; new72='W' in gp; gw,gh=dims(72,'габарит верхний',114,76); gl=lamp(gw,gh,40,'red',two(gp.get('dx',42)) if new72 else [(-47,29),(47,-29),(47,29),(-47,-29)],kind='A12-5',L=14 if new72 else 17,wires=12); GT=[T@Tr(0,0,.05 if new72 else 3.1) for T in GZ]
if not new72:       # гнездо рис. 72 — под круглый фонарь Ø105, отверстие Ø90: его закрывает резиновая подложка
    gl=plus(gl,('Подложка',ext(rect2(114,109,8),3,-3.05)-union([cyl(4.4,9,-6).translate((x,y,0)) for x in(47,-47) for y in(29,-29)])-cyl(10.4,9,-6),'rubber',(0,0,-26)))
put(68,gl,GT,180,B5)
# — боковые: маркерные 43.3731 (лампа в составе фонаря), повторители 141.3726 —
mk=lamp(114,60,44,'orange',two(48),kind='АМН12-3',d=4,L=14,wires=24,screws=4,flag=True); MT=[T@Tr(0,0,.2) for T in pair(66,'габарит боковой')+pair(67,'габарит боковой')]+[T@Tr(0,0,-1.05) for T in pair(72,'габарит боковой')]; F.add(75,mk,MT,ex=[zv(T,130) for T in MT])
RP=[T@Tr(0,0,.05) for T in pair(66,'повторитель')+pair(67,'повторитель')]; put(79,lamp(115,60,40,'orange',two(32),kind='A12-5',d=5,L=14),RP,190,B5)
# — номерной знак —
npl=rename(lamp_plate(),'Винт','Винт крепления'); NZ=[T@Tr(0,0,1.7) for T in pair(72,'номерной знак')]; F.add(70,npl,NZ,ex=[zv(T,150) for T in NZ]); F.add(71,bulb('АС12-5'),[T@npl.info['bulb'] for T in NZ],ex=[zv(T,150,tuple(-T[:3,1]*95)) for T in NZ])
# ════════ плафоны ════════
def ribs_(w,h,z,step=9.0): n=int((w-6)/step); return [box(1.6,h,1.2,((i-(n-1)/2)*step,0,z-.4)) for i in range(n)]
def dome(w=230,h=110,depth=46,n=2,dx=75.0):
    """плафон 2902.3714 / 2802.3714: основание, отражатель, патроны под А12-21-3, трапециевидный ребристый рассеиватель на двух винтах (photo_salon.jpg)"""
    b=_B(); zb=12.0; gc=(0,0,0) if n==2 else (0,h*.3,0); b('plastic_white',rbox(w,h,zb,9,c=2)-ext(rect2(w-24,h-22,5),40,2.4)-union([cyl(4.4,9,-2).translate((s*dx,0,0)) for s in(1,-1)])-cyl(12,9,-2).translate(gc)); BL=[]
    b.p('Отражатель',(0,0,14))('reflector',box(w-30,h-28,.5,(0,0,2.45))-union([cyl(10,9,0).translate((s*dx,0,0)) for s in(1,-1)])-cyl(17,9,0).translate(gc))
    c=(w-30)/n
    for i in range(n): BL.append(_bulbseat(b,'A12-21',(i-(n-1)/2)*c,-8 if n==2 else -6,2.95,c,h-30,depth-3))
    o=hull(ext(rect2(w-26,h-24,5),.1,zb-4),ext(rect2(w-26,h-24,5),.1,zb+3),ext(rect2(w-58,h-50,6),.1,depth-.1)); q=hull(ext(rect2(w-31,h-29,3),.1,zb-4.1),ext(rect2(w-31,h-29,3),.1,zb+2.4),ext(rect2(w-62,h-54,4),.1,depth-2.6)); fl=ext(rect2(w-3,28,6),2,zb+.05)-ext(rect2(w-31,h-29,3),9,zb-2); s=union(o,fl)-q; s=union(s,union(ribs_(w-60,h-54,depth)),); s=s-union([cyl(4.4,9,zb-2).translate((t*(w/2-6.5),0,0)) for t in(1,-1)])
    b.p('Рассеиватель',(0,0,95))('lens_clear',s); b.p('Втулка провода',(0,0,-16))('rubber',rev([(3,-3),(7.6,-3),(7.6,-.1),(5.9,.1),(5.9,2.3),(7.6,2.5),(7.6,4),(3,4)],16).translate(gc))
    p=b.part(kind='lamp',bulb=BL,low=[(box(w,h,zb),'plastic_white'),(o,'lens_clear')]); sc=stap(4,10); hd=stap(4,18)
    p=pierce(p,('Корпус',),*[cyl(3.6,12,2).translate((t*(w/2-6.5),0,0)) for t in(1,-1)])
    return plus(p,('Винт рассеивателя',sc,None,(0,0,135),[Tr(t*(w/2-6.5),0,zb+2.08) for t in(1,-1)]),('Винт крепления',hd,None,(0,0,44),[Tr(t*dx,0,2.43) for t in(1,-1)]))
D6=dome(); PS=[T@Tr(0,0,1.0) for T in pair(74,'плафон')]; put(54,D6,PS,170,B21,150.); PV=[T@Tr(0,0,.8) for T in pair(74,'плафон водителя')]; DV=dome(150,96,44,1,55.0); put(56,DV,PV,170,B21,150.)
def step_lamp():
    """плафон подножки 2602.3714-01: рамка снизу на днище кожуха, корпус с патроном уходит внутрь кожуха, рассеиватель вниз"""
    q=ports(77)['плафон подножки']; w,h,r=q['w'],q['h'],q['r']; b=_B(); H=33.0
    b('plastic_black',ext(rect2(w+34,h+18,8),2.6,.05)+ext(rect2(w-1.2,h-1.2,r),H,-H)-ext(rect2(w-5,h-5,r-2),H+9,-H+2)-union([cyl(4.4,9,-2).translate((s*(w/2+9),0,0)) for s in(1,-1)])); b.p('Отражатель',(0,0,12))('reflector',box(w-12,h-12,.5,(0,0,-H+2.05))); B=_bulbseat(b,'A12-21',0,0,-H+2.6,w-10,h-8,2.0)
    s=ext(rect2(w-5.6,h-5.6,r-2),6,-3)-ext(rect2(w-10,h-10,r-3),6,-5)+union([box(1.4,h-14,1,((i-9)*8.6,0,2.7)) for i in range(19)]); fl=ext(rect2(w+6,h+6,8),1.6,2.75)-ext(rect2(w-10,h-10,4),9,0); s=union(s,fl)-union([cyl(3.4,9,-1).translate((s_*(w/2+.2),0,0)) for s_ in(1,-1)]); b.p('Рассеиватель',(0,0,86))('lens_clear',s)
    p=b.part(kind='lamp',bulb=B); p=pierce(p,('Корпус',),*[cyl(2.7,14,-9).translate((s_*(w/2+.2),0,0)) for s_ in(1,-1)])
    return plus(p,('Винт рассеивателя',stap(3,7),None,(0,0,120),[Tr(s_*(w/2+.2),0,4.38) for s_ in(1,-1)]),('Винт крепления',stap(4,12),None,(0,0,34),[Tr(s_*(w/2+9),0,2.68) for s_ in(1,-1)]))
put(76,step_lamp(),[T for T in pair(77,'плафон подножки')],150,B21,130.)
# — подкапотная лампа ПД308-Б: под передним рельсом каркаса капота, светит вниз на двигатель —
HL=frame((645,-470,1599.95),(0,0,-1),Y_)
def hood_lamp():
    p=lamp_round(58,'clear',46,base='zinc_white',screws=0,kind='A12-5',bezel='chrome',rings=3); br=diff(union(ext(hull2_([rect2(40,30,4),circ2(16,(46,0)),circ2(16,(-46,0))]),2)),cyl(5.2,9,-2).translate((46,0,0)),cyl(5.2,9,-2).translate((-46,0,0)),cyl(4.3,9,-2).translate((0,12,0)),cyl(4.3,9,-2).translate((0,-12,0)))
    q=p.tf(Tr(0,0,2.05)); q.info.update(p.info); q.info['bulb']=Tr(0,0,2.05)@p.info['bulb']; q=pierce(q,('Корпус','Отражатель'),cyl(4.4,9,0).translate((0,12,0)),cyl(4.4,9,0).translate((0,-12,0))); q=pierce(q,('Отражатель',),cyl(9.6,9,2).translate((0,12,0)),cyl(9.6,9,2).translate((0,-12,0)))
    return plus(q,('Кронштейн',br,'zinc_white',(0,0,-22)),('Винт корпуса',stap(4,5),None,(0,0,30),[Tr(0,s*12,4.5) for s in(1,-1)]),('Винт крепления',stap(5,12),None,(0,0,26),[Tr(s*46,0,2.03) for s in(1,-1)]))
def hull2_(L): return CrossSection.batch_hull(L)
put(58,hood_lamp(),[HL],120,B5,110.)
# ════════ лампы отдельными строками ════════
b21,b5=bulb('А12-21-3'),bulb('А12-5'); F.add(55,b21,[t for t,_ in B21],ex=[e for _,e in B21]); F.add(59,b5,[t for t,_ in B5],ex=[e for _,e in B5])
# ════════ звуковые сигналы ════════
def horn(tone):
    p=horn_disc(100,44 if tone>1 else 48,grille='paint_black',label='С303Д' if tone>1 else 'С302Д'); m=p.info['mount'][:3,3]; hw=fast.washer(8); hs=fast.washer_spring(8) if hasattr(fast,'washer_spring') else hw; n=fast.nut(8); zf=m[2]+p.info['h']
    return plus(p,('Болт',fast.bolt(8,22),None,(0,0,34),[Tr(m[0],m[1],zf+.03)]),('Шайба',hw,None,(0,0,-26),[Tr(m[0],m[1],m[2]-3.1)@Rx(180)]),('Гайка',n,None,(0,0,-40),[Tr(m[0],m[1],m[2]-3.12-hw.info['h'])@Rx(180)])),m
for row,k,t in((20,0,1.12),(21,1,1.0)):
    p,m=horn(t); T=pair(63,'сигнал')[k]@Tr(-m[0],-m[1],-m[2]+.05); F.add(row,p,T,ex=zv(T,150))
# ════════ щиток: клавиши и лампа в свободных окнах рис. 58 ════════
W3=pair(58,'выключатели свободные'); F.add(102,rocker_switch('abs'),W3[0],ex=zv(W3[0],110)); F.add(106,rocker_switch('glow'),W3[1],ex=zv(W3[1],110)); F.add(107,pilot_lamp('orange','glow'),W3[2],ex=zv(W3[2],110))
# ════════ под щитком: замок зажигания и розетка на кронштейнах, предохранители и зуммер на стенке 65.006 ════════
ZP,XW=1450.65,982.4                      # низ полки щитка, стенка под щитком
def hang(y,xf,zc,dcut,w=44.0,x1=972.0):
    """Г-образный кронштейн под полкой щитка: полка сверху, стенка с отверстием лицом к водителю; рамка прибора и точки винтов"""
    h=ZP-zc+w/2-4; pr=ext(strip2([(x1-xf,0),(0,0),(0,-h)],2,2,side=-1),w,-w/2); b=tf(pr,frame((xf,y,ZP-2.05),(0,-1,0),X_)); lo=float(b.bounding_box()[0]); T=frame((lo,y,zc),(-1,0,0),(0,-1,0)); S=[frame((x1-12,y+s*(w/2-9),ZP-4.1),(0,0,-1),X_) for s in(1,-1)]
    return diff(b,tf(cyl(dcut+.5,20,-10),T),*[tf(cyl(4.4,9,-6),t) for t in S]),T,S
def hung(row,y,xf,zc,p,cut,name,extra=(),w=44.0):
    b,T,S=hang(y,xf,zc,cut,w); o=plus(p.tf(T@Tr(0,0,.05)),('Кронштейн',b,'paint_black',(18,0,0)),('Винт кронштейна',stap(4,12),None,(0,0,-30),S),*extra); F.add(row,o,ex=(-120,0,-70)); return T
ign=ignition_switch(); TI=hung(9,603,905,1420.5,ign,25.4,'Выключатель зажигания',w=36.0)
sk=power_socket(open_=0); TS=hung(60,853,903,1424,sk,sk.info['cut'],'Розетка',w=46.0)
WL=lambda y,z,top=(0,0,1): frame((XW-.1,y,z),(-1,0,0),(0,-1,0))      # рамка на стенке: +X вправо, +Y вверх, +Z к водителю
def fused(p,L=12,d=4): return plus(p,('Винт крепления',stap(d,L),None,(0,0,62),[t@Tr(0,0,.03) for t in p.info['at']]))
fb=fuse_box(10,'cyl',amps=[16]*10,label='ПР112'); fb2=fuse_box(10,'cyl',amps=[8]*10,label='ПР112'); F.add(22,fused(fb),WL(570,1372),ex=(-150,0,0)); F.add(22,fused(fb2),WL(570,1312),ex=(-150,0,0))
F.add(88,fused(fuse_box(1,'strip',amps=[30],cover='on',label='ПР117')),WL(800,1375),ex=(-150,0,0)); F.add(89,fused(fuse_box(1,'cyl',amps=[16],cover='on',label='ПР119')),WL(800,1300),ex=(-150,0,0))
bz=relay(2,label='733.3747'); TB=WL(914,1392)@Tr(0,0,1.7); F.add(99,bz,seat(bz,'mount',TB@Tr(0,0,0)),ex=(-150,0,0))
# ════════ подрулевой переключатель П105А: в приливе левого кожуха 39.038, рычаг через окно Ø30 ════════
SC_=pair(39,'подрулевой переключатель')[0]
def stalk():
    b=_B(); b('plastic_black',cyl(33,57.25,-60,n=36),cyl(27.5,3.,-3.,n=36),box(24,24,9,(0,0,-68.5))); thr=fast.rod(27.5,1.5,7).translate((0,0,-1)) if hasattr(fast,'rod') else cyl(27.5,7,-1); b('plastic_black',thr)
    b.p('Гайка',(0,0,46))('plastic_black',hexp(36,4.55,.05)-cyl(27.7,9,-1)); b.e('Вывод',(0,0,-30))('brass',[box(6.3,.8,11,(x,y,-79)) for x in(-7,7) for y in(-7,0,7)])
    P=round_path([(0,0,2),(0,0,17),(-14,52,29),(-34,112,37)],16); b.p('Рычаг',(0,0,85))('steel_dark',pipe(P,7,0,r=0)); b.p('Чехол рычага',(0,0,66))('rubber',rev([(3.6,4.7),(12.5,4.7),(12.5,6),(7.5,10),(8.5,12),(5.5,16),(3.6,16)],24))
    p0,p1=A(P[-1]),A(P[-2]); d=(p0-p1)/np.linalg.norm(p0-p1); T=frame(p0-d*26,d,(0,0,1)); g=loft([[(rx*math.cos(t),ry*math.sin(t),z) for t in np.linspace(0,2*pi,20,endpoint=False)] for z,rx,ry in((0,4.8,4.8),(3,5.6,5.6),(20,5.4,7.6),(44,4.2,9.6),(56,3.8,9.2),(60,2.4,7))]); b.p('Рукоятка',tuple(d*60+A((0,0,85))))('plastic_black',tf(g,T))('dial_mark',relief(icon2('turn',11),T@frame((4.1,0,40),(1,0,.08),(0,1,0)),.3,.9)); return b.part(kind='switch')
F.add(81,stalk(),SC_,ex=tuple(SC_[:3,2]*110+SC_[:3,1]*60))
# ════════ ножной переключатель света П53-АБ на подставке слева от педали сцепления ════════
def foot():
    p=foot_switch(); q=p; s=ext(strip2([(-52,-39),(-36,-39),(-36,-1.05),(36,-1.05),(36,-39),(52,-39)],2,2.5),46,-23); s=tf(s,frame((0,0,0),(0,-1,0),X_)); s=diff(s,ext(rect2(45,36,6),12,-6),*[cyl(4.6,9,-5).translate((x,0,0)) for x in(24,-24)],*[cyl(6.4,12,-45).translate((x,0,0)) for x in(45,-45)])
    return plus(q,('Подставка',s,'paint_black',(0,0,-34)),('Винт крепления',stap(4,10),None,(0,0,40),[Tr(x,0,2.53) for x in(24,-24)]),('Гайка',fast.nut(4),None,(0,0,-14),[Tr(x,0,-3.15)@Rx(180) for x in(24,-24)]),('Винт подставки',stap(6,16),None,(0,0,26),[Tr(x,0,-37.95) for x in(45,-45)]))
fz=975.1; TF_=frame((905,925,fz+40.05),(0,0,1),(0,1,0)); F.add(65,foot(),TF_,ex=(0,0,160))
# ════════ датчики ════════
def sens(row,part,at,ex): at=at if isinstance(at,list) else [at]; F.add(row,part,at,ex=[zv(T,ex) for T in at])
wsh=lambda d,D,t: Part(tube(D,d,t),'copper',h=t)
def with_seal(p,d=14.2,D=20): return plus(p.tf(Tr(0,0,1.45)),('Кольцо уплотнительное',tube(D,d,1.4,.02),'copper',(0,0,-24)))
sp=with_seal(sensor_press('switch',M=14,P=1.5))
from registry import load as _load
_d43=_load(43); AD=[T@Tr(0,0,10.02) for u,i,T,e in _d43['inst'] if u=='43.022']; q50=ports(50).get('датчик давления'); TP=q50['T'][0] if q50 else frame((-150,1062,1298),(0,1,0),(-1,0,0)); sens(33,sp,AD+[TP],70)
sens(42,with_seal(sensor_temp(M=14,P=1.5,L=22)),port(3,'датчик температуры'),70); PM=port(8,'датчик давления масла')
def extd(p,L):
    """датчик на переходнике: шестигранник прилива мешал бы корпусу датчика"""
    e=diff(union(fast.rod(14,1.5,10).translate((0,0,-10.05)),cyl(17,2,-.05),hexp(19,L-2,1.9)),cyl(13.95,12.3,L-12.2),cyl(5,L+20,-15)); q=p.tf(Tr(0,0,L+2.8)); return plus(q,('Переходник',e.translate((0,0,1.45)),'zinc',(0,0,-40)),('Кольцо уплотнительное',[tube(20,14.2,1.4,.02),tube(20,14.2,1.38,L+1.38)],'copper',lambda c: (0,0,-62 if c[2]<5 else -18)))
sens(43,extd(sensor_press('switch',M=14,P=1.5),18),PM[0],70); sens(44,extd(sensor_press('can',M=14,P=1.5,D=42),42),PM[1],90); sens(87,with_seal(sensor_press('switch',M=14,P=1.5,H=30)),port(47,'датчик стоп'),70)
swd=switch_plunger(M=14,L=7.1,plunger='ball'); swd=plus(swd,('Гайка',hexp(18,3.2)-cyl(14.05,9,-1),'zinc',(0,0,-26),[Tr(0,0,-4.35)])); sens(73,swd,port(79,'датчик двери'),70)
def abs_sensor():
    """датчик АБС: стальной стакан Ø14,5 с полюсным наконечником, обмотка и магнит внутри, литая головка с боковым выводом кабеля"""
    b=_B(); b('steel_bright',tube(14.5,12.5,38,-20.4)); b.p('Наконечник полюсный',(0,0,-30))('steel',cyl(5,14,-21),cyl(12.4,1.6,-18)); b.p('Обмотка',(0,0,-46))('copper_wire',tube(12,5.2,16,-15.4)); b.p('Магнит',(0,0,24))('steel_dark',cyl(9,8,-6.6)); b.p('Головка',(0,0,44))('plastic_black',cyl(18,11,17.7,c2=1.5),cyl(12.3,14,3.6),tf(cyl(9,15,0),frame((4,0,23.4),X_)))
    P=round_path([(17,0,23.4),(40,0,23.4),(52,0,34),(56,0,70)],14); b.p('Кабель',(26,0,44))('rubber',pipe(P,5.6,0,r=0)); b.p('Втулка кабеля',(14,0,44))('rubber',tf(rev([(2.85,0),(4.4,0),(3.4,16),(2.85,16)],12),frame((19.1,0,23.4),X_))); return b.part(kind='sensor')
AB=[T@Rz(a) for T,a in zip(port(41,'датчик абс'),(70,-70,0,0))];      # выводы кабеля в сторону от поворотных кулаков
sens(105,abs_sensor(),AB,90)
# ════════ электродвигатели отопителей МЭ255 ════════
mt=motor(D=56,L=90,shaft=(8,16),flange=None,leads=None,rear=None);
def studs(p):
    """шпильки на ±23 мм под отверстия крестовины отопителя, гайки — за её листом 2 мм"""
    o=[]; hole=[]
    for b,m in p.bodies:
        c=b.bounding_box(); cy=(c[1]+c[4])/2; n=subname(m); k=23/(28*.72)
        if n in('Шпилька','Гайка'): b=b.translate((0,cy*(k-1),3.15 if n=='Гайка' else 2.0)); 
        if n=='Шпилька': hole.append(b)
        o.append((b,m))
    q=Part([(b-union(hole) if subname(m)=='Крышка передняя' else b,m) for b,m in o],low=p.low); q.info.update(p.info); return q
mt=studs(mt); R4=mt.info['front']; YB=[frame((x,y,0),(0,0,-1)) for x,y in((0,13.5),(0,-13.5))]      # два вывода «массы» на задней крышке, между вентиляционными окнами
mt=pierce(mt,('Крышка задняя',),*[tf(cyl(4.0,9,-6,n=12),t) for t in YB]); mt=plus(mt,('Вывод «массы»',tf(fast.rod(4,.7,12.4),Tr(0,0,-5.2)),'zinc',(0,0,-70),YB),('Гайка вывода',hexp(7,2.2)-cyl(4.05,9,-3,n=12),'zinc',(0,0,-84),[t@Tr(0,0,.05) for t in YB]))
MF=[T@Rz(90)@inv(mt.info['front']) for T in port(84,'электродвигатель')]; F.add(25,mt,MF,ex=[zv(T,-170) for T in MF])
# ════════ ящик АКБ: дистанционный выключатель «+» и блок силовых предохранителей на задней стенке ════════
PB=port(57,'плюс')[0][:3,3]; ms=mass_switch('remote'); pl,ou=ms.info['plus'][:3,3],ms.info['out'][:3,3]; YW=-649.0                    # задняя стенка ящика, наружная сторона
def bat_switch(tl=2.2):
    """1302.3737 на полке; наконечник провода «+» 57.055 зажат между шайбой и верхней гайкой"""
    Q=ms.bodies; o=[]
    for b,m in Q:
        c=b.bounding_box()
        if subname(m)=='Гайка' and c[2]>pl[2]-.6 and c[0]>0: b=b.translate((0,0,tl+.05))
        o.append((b,m))
    p=Part(o,low=ms.low); p.info.update(ms.info); return p
aZ=-135.0; R_=Rz(aZ); off=(R_@A([*pl,1]))[:3]; TM=Tr(PB[0]-off[0],PB[1]-off[1],PB[2]-off[2]-.05)@R_; iM=inv(TM)
def shelf():
    z=TM[2,3]; cx,cy=TM[0,3],TM[1,3]; g=ext(hull2_([circ2(22,(cx+40*math.cos(math.radians(a)),cy+40*math.sin(math.radians(a)))) for a in(aZ,aZ+180)]+[circ2(66,(cx,cy)),rect2(80,2,0,(cx,YW+3.2))]),2.5,z-2.55); v=box(80,2.5,46,(cx,YW+1.3,z-48.5)); hs=[(cx+s*28,z-30) for s in(1,-1)]
    e=[cyl(8.4,9,z-6).translate((cx+s*40*math.cos(math.radians(aZ)),cy+s*40*math.sin(math.radians(aZ)),0)) for s in(1,-1)]; s_=diff(union(g,v),*e,*[tf(cyl(6.6,12,-6),frame((x,YW,zz),Y_)) for x,zz in hs]); return s_,hs
sh,HS=shelf(); b8,n8,w8=fast.bolt(8,16),fast.nut(8),fast.washer(8); b6,n6,w6=fast.bolt(6,14),fast.nut(6),fast.washer(6); ZB=TM[2,3]; EY=[TM@t for t in ms.info['at']]; hw=w8.info['h']; h6=w6.info['h']
SWP=plus(bat_switch().tf(TM),('Полка',sh,'paint_black',(0,20,-60)),('Болт',b8,None,(0,0,150),[t@Tr(0,0,hw+.04) for t in EY]),('Шайба',w8,None,(0,0,126),[t@Tr(0,0,.02) for t in EY]),('Гайка',n8,None,(0,0,-84),[t@Tr(0,0,-5.1)@Rx(180) for t in EY]),
   ('Болт полки',b6,None,(0,40,-60),[frame((x,YW+2.58+h6,z),Y_) for x,z in HS]),('Шайба полки',w6,None,(0,32,-60),[frame((x,YW+2.56,z),Y_) for x,z in HS]),('Гайка полки',n6,None,(0,-30,-60),[frame((x,YW-3.1,z),(0,-1,0)) for x,z in HS]))
F.add(3,SWP,ex=(0,170,-120))
FB=frame((-1915,YW+.1,775),Y_,X_); F.add(5,fused(fuse_box(2,'strip',amps=[60,60],cover='on',label='11.3722'),L=10),FB,ex=(-60,170,-120))
# ════════ кнопки 2812.3710: накладной корпус на двух винтах ════════
def pushbtn(color,icon):
    """накладная кнопка: корпус с фланцем, кнопка с пружиной, контакты, два винта"""
    b=_B(); bd=hull2_([circ2(34,n=40),circ2(13,(21,0)),circ2(13,(-21,0))]); b('plastic_black',diff(union(ext(bd,3,.05),cyl(34,19,.05,c2=2,n=40)),cyl(29.6,12.6,-.5,n=36),cyl(23.2,30,3,n=36),*[cyl(4.4,9,-2).translate((x,0,0)) for x in(21,-21)],box(8,8,6,(0,-15.5,-.2))))
    b.p('Кнопка',(0,0,36))(color,cyl(22.6,11.5,13,c2=1.6,n=36),cyl(27.6,1.5,10.4,n=36))('label',relief(label_fit(icon,16,8),Tr(0,0,24.5),.3)); b.p('Пружина',(0,0,-14))('spring',pipe(helix(10,2.0,4.1)+A((0,0,2.6)),.9,0,r=0)); b.p('Плата контактов',(0,0,-34))('plastic_grey',cyl(29,1.4,.2,n=32)); b.e('Контакт',(0,0,-26))('brass',[box(5,9,.6,(x,-3,1.62)) for x in(-9,9)])
    p=b.part(kind='switch'); return plus(p,('Винт крепления',stap(4,13),None,(0,0,30),[Tr(x,0,3.08) for x in(21,-21)]))
K1=frame((-1545,-899.95,2600),Y_,X_); F.add(47,pushbtn('plastic_red','ОТКР'),K1,ex=(0,110,0)); kb=pushbtn('plastic_red','СТОП')
from sheet import *; from scipy.interpolate import PchipInterpolator
_kc=(CONTOUR[:,1]<2600)&(CONTOUR[:,0]>1100); _cy=PchipInterpolator(CONTOUR[_kc,1],CONTOUR[_kc,0])
def on_lining(x,z):
    """рамка на лице обивки правого борта (рис. 70, глубина 44,25 от наружной поверхности), +Z в салон"""
    k=float(_cy(z+1)-_cy(z-1))/2; n=np.array([0,1.,k])/math.hypot(1,k); p=np.array([x,-float(_cy(z)),z])+n*(LINING_OFF-.75+LINING_T); return frame(p,n,X_)
KN=[on_lining(-1818,1588)@Tr(0,0,.35),on_lining(-4062,1582)@Tr(0,0,.35)]; F.add(100,kb,KN,ex=(0,110,0))
# ════════ блок управления АБС на стенке подиума за водителем ════════
def ecu():
    W,L,H=112.,190.,44.; bx=box_lid(w=W,l=L,h=H,metal=True,color='grey',label=None,ribs=False); C=[]
    c=connector(18,3,'m','black'); cb=c.bbox(); TC=[Tr(W/2-2.0,y,H*.5-2)@Ry(90)@Rz(90) for y in(-42,42)]
    cut=[tf(box(cb[1][0]-cb[0][0]+.4,cb[1][1]-cb[0][1]+.4,60,((cb[0][0]+cb[1][0])/2,(cb[0][1]+cb[1][1])/2,-20)),t) for t in TC]; p=pierce(bx,('Корпус','Крышка'),*cut); pcb=box(W-14,L-14,1.6,(0,0,8)); 
    ic=[box(18,18,2.4,(-20,-30,9.65)),box(12,30,3,(-22,20,9.65)),box(14,14,2.4,(-25,58,9.65))]; cap=[cyl(12,18,9.65).translate((-34,-66+16*i,0)) for i in range(2)]
    tz=bx.bbox()[1][2] if len(bx.info.get('screws',[]))==0 else bx.info['screws'][0][2,3]; TL=frame((0,0,tz-.02),Z_,Y_); pl_=Part([(ext(rect2(84,34,2),.5).transform(TL[:3,:4]),'zinc_white'),(label3('0 486 104 019\nABS 12 V',9,.25,TL@Tr(0,0,.48)),'dial')])
    return plus(p,('Табличка',pl_,None,(0,0,62)),*[('Разъём',c,None,(70,0,0),[t]) for t in TC],('Плата',Part([(pcb,'plastic_green')]),None,(0,0,30)),('Микросхема',ic,'plastic_black',(0,0,44)),('Конденсатор',cap,'alu',(0,0,52)),('Винт крепления',stap(5,16),None,(0,0,40),[t@Tr(0,0,.03) for t in bx.info['at']]))
EC=frame((-448.35,868,1010),(-1,0,0),(0,0,-1)); F.add(103,ecu(),EC,ex=(-190,0,0))
# ════════ пропуски, пояснения ════════
F.skip(13,'DUP',of=['58.048'],note='лампы А12-1,2 стоят в контрольных лампах щитка (строка 58.048)'); F.skip(72,'DUP',of=['78.002','78.006'],note='механизм двери построен по рис. 78 (привод ППДТС)'); F.skip(86,'ALT',of=['25.011'],note='выключатель заднего хода на коробке один: построен ВК 418А'); F.skip(96,'DUP',of=['09.068','14.006'],note='клапан в топливной магистрали построен на рис. 9, электромагнит останова — на рис. 14')
F.port('фонари',[T for T in UP+PF+GV+r3(0)+r3(1)+r3(2)+b59('противотуманный')+b59('задний ход')+[T for T in GZ]+RP],'выводы наружных фонарей за панелью, +Z — светом наружу; по парам левый, правый: указатель поворота, подфарник, верхний габарит, задние указатель, стоп, задний ход, противотуманный, нижний габарит, верхний габарит, повторитель')
F.port('маркерные',MT,'маркерные фонари: левый борт 2, правый 2, задок левый и правый'); F.port('предохранители',[WL(570,1372),WL(570,1312),WL(800,1375),WL(800,1300)],'блоки ПР112 (верхний 16 А, нижний 8 А) и держатели предохранителей подогревателя; основание, +Z к водителю'); F.port('замок зажигания',TI@ign.info['plug'],'выводы выключателя зажигания'); F.port('розетка',TS@sk.info['plug'],'выводы розетки'); F.port('выключатель акб',[TM@ms.info['plus'],TM@ms.info['out']],'силовые болты М10: «+» от батарей, выход к стартеру',d=10); F.port('блок предохранителей силовой',FB,'основание 11.3722',L=72)
F.port('блок абс',[EC@Tr(54+25,y,20)@Ry(90) for y in(-42,42)],'разъёмы блока АБС вниз',n=18); F.port('кнопки',[K1]+KN,'кнопки 2812.3710: экстренное открывание, сигнал водителю ×2'); F.port('зуммер',TB,'ушко зуммера')
F.notes+=['Рис. 51 в каталоге — электрическая схема; места приборов приняты по портам соседних рисунков, руководству и фотографиям',
 'Рис. 51: наружные фонари прямоугольные, как на фотографиях этой машины. Сзади снаружи внутрь: указатель поворота, стоп-сигнал, задний ход; в бампере — нижний габарит (тёмно-красный) и противотуманный. Круглого световозвращателя в бампере в таблице каталога нет',
 'Рис. 51: лампы А12-21-3 — 24 шт.: указатели поворота 4, стоп 2, задний ход 2, противотуманные 2, плафоны салона 6×2, плафон водителя 1, плафон подножки 1; лампы А12-5 — 11 шт.: габариты 8, повторители 2, подкапотная 1',
 'Рис. 51: у маркерных фонарей 43.3731 лампа отдельной строкой не записана — она часть фонаря','Рис. 51: пятый датчик аварийного давления воздуха (контур стояночного тормоза) поставлен на кран рис. 50, остальные четыре — на баллонах рис. 43',
 'Рис. 51: замок зажигания, розетка, зуммер, предохранители подогревателя, кнопки, подкапотная лампа и ножной переключатель — без размеров в источниках, места приняты; кронштейны и винты приборов входят в их строки']
F.port('вводы',[frame(q,n,X_ if abs(n[0])<.9 else Y_) for k in WIN for q,n,*_ in WIN[k]],'вводы проводов рис. 55 в крышках и корпусах: начало на наружной стенке, +Z наружу; порядок строк — в names, D — Ø провода',names=[f'51.{k:03d}' for k in WIN for _ in WIN[k]],D=[w[2] for k in WIN for w in WIN[k]])
F.view=[dict(dir='-150,22',ex=0),dict(dir='35,20',ex=1.0,page=109)]
F.save()
