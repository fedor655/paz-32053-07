"""Рис. 25 — механизм переключения передач: крышка КПП 433160-1702015, штоки, вилки, фиксаторы и замок, промежуточный рычаг 1-й передачи и ЗХ, предохранитель, качающийся рычаг с картером.
Оси: x вперёд, y влево, z вверх, параллельны осям двигателя; ось валов КПП y=z=0; передняя плоскость картера КПП — x=−510 (в осях двигателя −551). Посадочные места — порты рис. 24."""
import sys,os; sys.path.insert(0,os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import os,pickle,hashlib,inspect
from registry import *; from layout import *; import rot; from rot import *; from sdf import *
F=Fig(25); BASE=ENGINE@Tr(FLYW['gbox'][0]+510.,0,0); F.base=BASE; F.dups()
CACHE=os.path.join(HERE,'tmp','perekl'); os.makedirs(CACHE,exist_ok=True)
def cached(fn,*a):
    """отливка из кэша; ключ — текст функции, аргументы и числовые постоянные файла"""
    g={k:repr(v) for k,v in globals().items() if k[:1]!='_' and isinstance(v,(int,float,tuple,list,dict)) and len(k)<=4 and k not in('F',)}
    h=hashlib.md5((inspect.getsource(fn)+repr(a)+repr(sorted(g.items()))).encode()).hexdigest()[:16]; f=os.path.join(CACHE,f'c25_{fn.__name__}_{h}.pkl')
    if os.path.exists(f): V,T=pickle.load(open(f,'rb')); return mesh_solid(V,T,fn.__name__)
    s=fn(*a); q=s.to_mesh64(); V=np.asarray(q.vert_properties)[:,:3].astype(np.float32); T=np.asarray(q.tri_verts).astype(np.uint32); s=mesh_solid(V,T,fn.__name__); pickle.dump((V,T),open(f,'wb')); return s
# ═══════════ размеры ═══════════
P0=[float(round(v,3)) for v in port(24,'крышка кпп',BASE)[0][:3,3]]
CB=[tuple(float(round(v,3)) for v in t[:3,3]) for t in port(24,'крышка кпп болты',BASE)]                  # семь болтов поз. 36 и последний — установочный
XF=[float(round(port(24,n,BASE)[0][0,3],2)) for n in('вилка 4 и 5 передач','вилка 2 и 3 передач','вилка 1 передачи и зх')]      # плоскости вилок
ZC=P0[2]+.6; TF=12.0; ZF=ZC+TF                                       # низ крышки (прокладка 0,6), верх её фланца
YR=(63.,29.,-5.); ZR=112.0; DR=19.0                                 # штоки: 1–ЗХ, 4–5, 2–3 (слева направо, как на чертеже)
XW=(-729.,-705.); XD=-717.0                                         # задняя опорная стенка штоков; плоскость фиксаторов и замка
XL=-632.0; YL=40.0; YT=43.0; ZT=163.0                               # ось рычага, центр и верх площадки картера рычага
ZK=146.0; ZA=175.0; ZB=203.0                                        # уровень пазов головок (язык рычага), ось промежуточного рычага, центр шара
HT=[(XL+55,YT+42),(XL-55,YT+42),(XL-55,YT-42),(XL+55,YT-42)]        # болты картера рычага
HK=58.0; ZM=248.0; ZSW=149.5; YP=110.0; XS=-798.0; YS=YR[0]                                       # торец бобышки предохранителя; выключатель фонарей заднего хода (над штоком 1–ЗХ)
BE=(-580.,-550.,-572.)                                              # концы передних втулок штоков
Yp=lambda x,y,z: frame((x,y,z),(0,1,0),(0,0,1)); Xp=lambda x,y,z,s=1: frame((x,y,z),(s,0,0),(0,0,1))
def xcyl(D,x0,x1,y,z=ZR,**k): return tf(cyl(D,x1-x0,**k),frame((x0,y,z),(1,0,0),(0,0,1)))
def ycyl(D,x,y0,y1,z,**k): return tf(cyl(D,y1-y0,**k),frame((x,y0,z),(0,1,0),(0,0,1)))
R2=lambda x0,x1,y0,y1,r=0: rect2(x1-x0,y1-y0,r,((x0+x1)/2,(y0+y1)/2))
# ═══════════ крышка коробки ═══════════
FO=R2(P0[0]-174,P0[0]+174,P0[1]-101,P0[1]+101,18)
def cover():
    """крышка: фланец с 8 отверстиями, низкий передний отсек с тремя отверстиями штоков, башня под картер рычага, задний отсек, бобышка предохранителя"""
    fl=sprism(FO,TF,ZC,r=1.2,rb=0)
    front=sprism(poly2([(-509.5,-21),(-509.5,91),(-575,103),(-600,103),(-600,-28),(-565,-26)],11),140-ZC-2,ZC+2,r=5,draft=1); mid=sprism(R2(-831,-566,-28,103.5,12),148-ZC-2,ZC+2,r=6,draft=1)&splane(frame((-831,-10,132),(-.5,-.55,.67)))
    tow=sprism(R2(XL-66,XL+66,YT-52,YT+52,14),ZT-ZC-20,ZC+20,r=0,draft=.6); pad=tf(sprism(circ2(42,(0,0))+rect2(42,40,0,(0,-20)),30,-30,r=1.5),frame((XL,YP,ZK),(0,1,0),(-1,0,0)))
    sw=scyl(27,14,136).mv(XS,YS); lb=scyl(24,8,ZF-7,r=2).mv(CB[7][0]+1,CB[7][1]-1)
    s=sunion(fl,front,mid,tow,pad,sw,k=4)
    # полости: передний и средний отсеки, задний отсек; между ними опорная стенка штоков
    c=[sprism(R2(-590,-518,-14.5,82,8),133-ZC+6,ZC-6),sprism(R2(XW[1],-574,-21.5,96.5,8),141-ZC+6,ZC-6),sprism(R2(-824,XW[0],-21.5,96.5,8),141-ZC+6,ZC-6)&splane(frame(np.array([-831,-10,132])-7.5*unit((-.5,-.55,.67)),(-.5,-.55,.67)))]
    s=s.core(*c,sprism(R2(XW[0]-4,XW[1]+4,-21.5,96.5,0),98-ZC+6,ZC-6)).bake()
    s=sunion(s,*[tf(scyl(31,-517-x,0),frame((x,y,ZR),(1,0,0))) for y,x in zip(YR,BE)],scyl(24,14,135).mv(XS,YS),k=3)
    s=s.face(Tr(0,0,ZC)@Rx(180)).face(Tr(XL,YT,ZT)).face(Yp(XL,YP,ZK),D=81).face(Tr(XS,YS,ZSW),D=34)
    win=ext(R2(XL-42,XL+42,YT-38,YT+41.3,8)+R2(XL-9,XL+9,60,88.5,2),60,ZT-40)
    s=s.cut(win,[cyl(23,20,ZF).translate((x,y,0)) for x,y,z in CB])
    s=s.cut([xcyl(DR+.1,-745,-500,y) for y in YR],[xcyl(25.05,-513.1,-500,y) for y in YR],[cyl(8.95,30.5,ZR+.5).translate((XD,y,0)) for y in YR],ycyl(9.75,XD,YR[2],130,ZR),ycyl(12.05,XD,100,130,ZR))
    s=s.drill([(x,y,ZF) for x,y,z in CB[:7]],11).drill([(CB[7][0],CB[7][1],ZF)],10.1).cut(tf(cyl(4,40),along((CB[7][0],CB[7][1],ZC+5.5),(-808,86,ZC+5.5))[0]))
    s=s.tapped([(x,y,ZT) for x,y in HT],10,1.5,25,thread=False).cut([cyl(14.05,14,ZT-7).translate((*HT[i],0)) for i in(0,2)])
    s=s.tapped(Yp(XL,YP,ZK),22,1.5,27,thread=True).tapped((XS,YS,ZSW),16,1.5,17,thread=True)
    return s.cast(res=1.9,simplify=.07)
c35=cached(cover); F.add(39,Part([(c35,'cast_iron')],low=[(c35.simplify(1.0),'cast_iron')]))
gk=lambda cs,t,at: Part(ext(cs,t)-union([cyl(11,3,-1).translate((x,y,0)) for x,y in at]),'gasket')
F.add(38,gk(FO-R2(-838,-528,-48,101,10),.56,[c[:2] for c in CB]),Tr(0,0,P0[2]+.02),ex=(0,0,-34))
pl=Part(rev([(0,.9),(8,.4),(11,.1),(12.5,0),(12.5,2.9),(11.3,3.0),(10.9,1.6),(7.5,1.9),(0,2.4)],32),'zinc'); F.add(37,pl,[Xp(-513.0,y,ZR) for y in YR],ex=(95,0,-42))
B28=fast.bolt(10,28); WS=fast.spring_washer(10)
F.bolt_up([(x,y,ZF) for x,y,z in CB[:7]],top=[(16,WS),(40,B28)],ex=(0,0,34))
# установочный болт с каналом сапуна и сапун
def b12():
    s=union(hexp(17,9.5),cyl(10.0,14.2,-14.2,c=0,n=28),cyl(8.6,3,-16.5,n=20),fast.rod(10,1.5,17).translate((0,0,-32.5))); s=diff(s,cyl(4,24.6,-14.9),tf(cyl(3.6,20,-10),frame((0,0,-9.1),(1,0,0))),fast.tap(10,1,8.5).translate((0,0,1.2)),cyl(10.4,1,8.8,n=24)); return Part([(s,'zinc')],kind='bolt',d=10,L=32.5,h=9.5)
t12=Tr(CB[7][0],CB[7][1],ZF); wz=WS.info['h']; ca=along((CB[7][0],CB[7][1],0),(-808,86,0))[0][:3,2]; F.add(16,WS,t12,ex=(0,0,60)); F.add(15,b12(),t12@Tr(0,0,wz)@Rz(math.degrees(math.atan2(ca[1],ca[0]))),ex=(0,0,88))
sap=asm(('Корпус сапуна',union(fast.rod(10,1,6.6).translate((0,0,-6.6)),hexp(13,6),cyl(9.5,3.5,5.5))-cyl(3.5,22,-7),'zinc'),('Колпачок',rev([(5.5,8.4),(7.6,8.4),(8,10),(8,18),(6.8,22.5),(4,25),(0,25.6),(0,22),(5.4,19),(5.4,10)],28),'zinc',(0,0,30)),kind='plug'); F.add(14,sap,t12@Tr(0,0,wz+9.55),ex=(0,0,150))
F.add(17,Part(union(cyl(12,2.4,c=.4),cyl(8,1,-.9)),'zinc'),Yp(XD,100.1,ZR),ex=(0,30,0))
# ═══════════ штоки ═══════════
def notch(xs,y,s=1): return [ball(8.9,(x,y,ZR+DR/2-2.7+4.45),n=20) for x in xs]
def side(x,y,s): return ball(9.75,(x,y+s*(DR/2-4.15+4.875),ZR),n=20)
def dimple(x,y,a): return tf(rev([(0,0),(5.2,5.2),(0,5.2)],20),frame((x,y,ZR),(0,math.cos(math.radians(a)),math.sin(math.radians(a))),(1,0,0))@Tr(0,0,5.0))
def rodp(x0,x1,y,cuts): return Part([(diff(xcyl(DR,x0,x1,y,c=1.5),*cuts),'steel_bright')],kind='shaft')
SB=dict(h=(XL,YR[0],-90),v23=(-775.5,YR[0],-12),v45=(-616.,YR[1],-90),v32=(-655.,YR[2],-90))                 # стопорные болты: x, y штока, угол в плоскости yz
r27=rodp(-796,-546,YR[0],notch((XD-27,XD,XD+24),YR[0])+[side(XD,YR[0],-1),dimple(*SB['h']),dimple(*SB['v23'])])
r30=rodp(-745,-529,YR[1],notch((XD-10,XD,XD+10),YR[1])+[side(XD,YR[1],1),side(XD,YR[1],-1),ycyl(6.2,XD,YR[1]-9,YR[1]+9,ZR),dimple(*SB['v45'])])
r31=rodp(-745,-529,YR[2],notch((XD-10,XD,XD+10),YR[2])+[side(XD,YR[2],1),dimple(*SB['v32'])])
EF=np.array([0,0,-205.]); E1,E4,E2=EF+[-10,38,-14],EF+[6,0,0],EF+[10,-46,22]                                    # общий вынос групп: 1–ЗХ, 4–5, 2–3
F.add(31,r27,ex=E1+[42,0,0]); F.add(34,r30,ex=E4+[34,0,0]); F.add(35,r31,ex=E2+[44,0,0])
# фиксаторы и замок
zb=ZR+DR/2-2.7+8.73/2+.05; b8=fast.balls(8.73); b9=fast.balls(9.525)
F.add(26,b8,[(XD,y,zb) for y in YR],ex=[E1+[0,0,30],E4+[0,0,30],E2+[0,0,30]]); zs=zb+8.73/2-.9
F.add(25,Part(spring(8.3,1.4,ZR+31-zs-.1,5,ends='closed').bodies,'spring'),[(XD,y,zs) for y in YR],ex=[E1+[0,0,48],E4+[0,0,48],E2+[0,0,48]])
g=lambda a,b: ((a+b)/2+4.78,(a+b)/2-4.78)
F.add(24,b9,[(XD,y,ZR) for y in g(YR[0],YR[1])+g(YR[1],YR[2])],ex=[E4+[-14,30,6],E4+[14,20,6],E4+[14,-20,8],E4+[-14,-30,8]])
F.add(23,Part(cyl(6,14.9,c=.7),'steel_bright'),Yp(XD,YR[1]-7.45,ZR),ex=E4+[0,-14,42])
# ═══════════ вилки и головка ═══════════
AR=lambda y,D: circ2(D,(y,ZR))
def bossb(x,y,a,D=18,L=19.5): return tf(scyl(D,L-6,6,r=1),frame((x,y,ZR),(0,math.cos(math.radians(a)),math.sin(math.radians(a))),(1,0,0)))
def sbolt(x,y,a): return frame((x,y,ZR),(0,math.cos(math.radians(a)),math.sin(math.radians(a))),(1,0,0))
def finish(s,y,x0,x1,sb):
    """расточка под шток, торцы ступицы, резьба М10 под стопорный болт"""
    T=sbolt(*sb); return s.cut(xcyl(DR+.08,x0-5,x1+5,y),tf(cyl(24,20,19.5),T)).tapped(T@Tr(0,0,19.5),10,1,12,thread=False)
def fork(R,w,t,y,x0,x1,sb,neck,xc,a0=-4,a1=184,pad=(9.,11.),xt=None):
    """вилка с лапками, охватывающими диск синхронизатора: R — радиус диска, w — ширина паза лапки, t — толщина пера"""
    Ro=R+17; ring=(circ2(2*Ro)-circ2(2*(R+3.2)))^poly2([(-200,-6),(200,-6),(200,200),(-200,200)]); nk=CrossSection.batch_hull(neck)-circ2(2*(R+3.2))
    o=(ring+nk).offset(5,JoinType.Round,2,32).offset(-5,JoinType.Round,2,32); xa,xb=xt or(xc-t/2,xc+t/2)
    s=sunion(on('yz',sprism(o,xb-xa,xa,r=2.5)),tf(scyl(29,x1-x0,0,r=1),frame((x0,y,ZR),(1,0,0))),bossb(*sb),k=5)
    for q in(1,-1): s=sunion(s,sbox(w+13,pad[0]+pad[1],37,2,at=(xc,q*(R+(pad[1]-pad[0])/2),0),a='ccc'),k=4)
    return s.cut(tf(cyl(2*R+1.6,w,-w/2,n=96),frame((xc,0,0),(1,0,0))))
def slotcut(y0,y1,z0,w=7.35): return box(2*w,y1-y0,60,at=(XL,(y0+y1)/2,z0),a='ccl')
def f29():
    y=YR[1]; s=fork(59,8.6,11,y,-646,-571,SB['v45'],[AR(y,25),circ2(18,(2,67)),circ2(18,(47,49))],XF[0]); s=sunion(s,sbox(29,7.6,37,2,at=(XL,38.8,ZR+6),a='ccl'),k=3)
    return finish(s,y,-646,-571,SB['v45']).cut(slotcut(30,46,ZK-9)).cast(res=1.7,simplify=.08)
def f32():
    y=YR[2]; s=fork(66,8.6,11,y,-692.5,-616,SB['v32'],[AR(y,25),circ2(18,(-10,70)),circ2(18,(34,67))],XF[1],xt=(XF[1]-4.5,XF[1]+5.5))
    s=sunion(s,on('yz',sprism(poly2([(-4,118),(-4,125),(3,137.5),(24.6,137.5),(24.6,155),(33.6,155),(33.6,127.8),(14,127.8),(8,120)]),29,XL-14.5,r=1.5)),k=2)
    return finish(s,y,-692.5,-616,SB['v32']).cut(slotcut(24,46,ZK-9)).cast(res=1.7,simplify=.08)
def f23():
    """вилка 1-й передачи и ЗХ: лапки-сухари входят в кольцевую канавку ступицы Ø74/Ø92"""
    y=YR[0]; xc=XF[2]; ring=(circ2(130)-circ2(97))^poly2([(-200,-4),(200,-4),(200,200),(-200,200)]); nk=CrossSection.batch_hull([AR(y,26),circ2(17,(24,52)),circ2(17,(55,26))])-circ2(97)
    o=(ring+nk).offset(5,JoinType.Round,2,32).offset(-5,JoinType.Round,2,32); s=sunion(on('yz',sprism(o,14.6,xc-6.8,r=2.5)),tf(scyl(30,25,0,r=1),frame((-788,y,ZR),(1,0,0))),bossb(*SB['v23'],L=19.5),k=5)
    for q in(1,-1): s=sunion(s,sbox(14.6,17,34,2,at=(xc+.5,q*57,0),a='ccc'),k=3)
    s=sunion(s.bake(),*[sbox(8.7,22,30,1,at=(xc,q*50,0),a='ccc') for q in(1,-1)],k=0).cut(tf(cyl(76.6,40,-20,n=72),frame((xc,0,0),(1,0,0))))
    s=s.cut(rev([(15.1,-.1),(12,-.1),(15.1,3.0)],32).transform(Xp(-788,y,ZR)[:3,:4]))            # фаска ступицы под щуп выключателя
    return finish(s,y,-788,-763,SB['v23']).cast(res=1.7,simplify=.08)
def h26():
    y=YR[0]; s=sunion(tf(scyl(32,32,0,r=1),frame((XL-16,y,ZR),(1,0,0))),sbox(32,18,27,3,at=(XL,75.5,ZR-1),a='ccc'),bossb(*SB['h']),k=4)
    return finish(s,y,XL-16,XL+16,SB['h']).cut(box(14,20,60,at=(XL,YR[0]+DR/2+.1+10,ZR),a='ccc')).cast(res=1.5,simplify=.08)
for row,fn,e in((33,f29,E4),(36,f32,E2),(27,f23,E1),(30,h26,E1)):
    b=cached(fn); F.add(row,Part([(b,'forged')],low=[(b.simplify(.8),'forged')]),ex=e)
# стопорные болты и проволока
b25=Part([(diff(union(fast.rod(10,1,9.8,c0=.6).translate((0,0,9.8)),hexp(12,7,19.55),rev([(0,5.6),(4.1,9.7),(4.1,9.9),(0,9.9)],20)),hull(*[tf(cyl(1.9,20,-10,n=12),frame((0,q,23.4),(1,0,0))) for q in(-.8,.8)])),'steel_dark')],kind='bolt',d=10,L=14)
F.add(29,b25,[sbolt(*SB[k]) for k in('v45','v32','h','v23')],ex=[E4+[0,0,-34],E2+[0,0,-34],E1+[0,0,-34],E1+[0,34,-8]])
def wire(dx,o=0.):
    """вязальная проволока: сквозь головку болта, вдоль ступицы и петлёй вокруг штока, концы скручены; ось z — ось болта (от штока), x — вдоль штока, 0 — ось штока"""
    q=math.copysign(1,dx); R=DR/2+1.05; a=np.radians(np.linspace(28,332,26)); loop=[(dx+q*.9*(i/25-.5)*2,R*math.sin(t),R*math.cos(t)) for i,t in enumerate(a)]
    p=round_path([(-q*7.8,o,23.4),(q*8,o,23.4),(dx,0,21.5),(dx,2.6,14.0)]+loop+[(dx+q*.9,-1.4,13.6),(dx+q*.4,-1.0,16.6)],1.6); th=np.linspace(0,9*math.pi,40)
    tw=[(dx-q*(0+9*i/39),-3.2+.85*math.cos(t),17.4+.85*math.sin(t)) for i,t in enumerate(th)]; return Part([(pipe(np.asarray(p),1.4,n=7),'steel_bright')],kind='wire')
w45,w32=wire(-649.5-SB['v45'][0]),wire(-612.0-SB['v32'][0]); F.add(32,w45,sbolt(*SB['v45']),ex=E4+[0,0,-58]); F.add(32,w32,sbolt(*SB['v32']),ex=E2+[0,0,-58])
wh=[wire(19.2,.8),wire(-19.2,-.8)]; wf=[wire(-759.6-SB['v23'][0],.8),wire(-791.4-SB['v23'][0],-.8)]
OFF=Tr(0,0,0)
for i,w in enumerate(wh): F.add(28,w,sbolt(*SB['h']),ex=E1+[8-16*i,0,-58])
for i,w in enumerate(wf): F.add(28,w,sbolt(*SB['v23']),ex=E1+[8-16*i,58,-12])
# ═══════════ картер рычага ═══════════
Z0=ZT+.6; ZD=Z0+HK
def house():
    """картер рычага переключения: плита с 4 болтами, горловина с шаровым гнездом и кольцевым буртом под чехол, сбоку карман и бобышка оси промежуточного рычага"""
    dy=YL-YT; s=sunion(sprism(rect2(132,104,14),12,0,r=1.2,rb=0),sloft([(6,(88,68,22)),(30,(74,62,28)),(HK-14,(61,61,30.4)),(HK-3,(61,61,30.4))],r=0).mv(0,dy/2),k=5)
    s=sunion(s,sprism((44,40,10),32,0,r=5).mv(0,27),tf(scyl(28,40,0,r=1.5),frame((0,17,ZA-Z0),(0,1,0))),k=5); s=sunion(s,scyl(65,9,HK-9,r=1).mv(0,dy),tf(scyl(13.6,8,26,r=1),frame((0,dy,ZB-Z0),(0,-1,0))),k=1.5)
    s=s.face(Rx(180)).face(HK).face(Yp(0,100-YT,ZA-Z0),D=34)
    s=s.cut(rev([(0,-1),(26,-1),(26,4.2),(28.8,4.4),(28.8,9.2),(26.5,12),(22,30),(22,ZB-Z0),(0,ZB-Z0)],72).translate((0,dy,0)),ball(40.3,(0,dy,ZB-Z0),n=72),rev([(0,30),(14.6,30),(14.6,HK-3.5),(18.2,HK+.1),(0,HK+.1)],48).translate((0,dy,0)))
    s=s.cut(rbox(43,36.5,30.5,5,at=(0,67.2-YT,-1),a='ccl')).drill(Yp(0,110-YT,ZA-Z0),12.1,30).drill([(x-XL,y-YT,12) for x,y in HT],11).cut([cyl(14.05,7.6,-.6).translate((HT[i][0]-XL,HT[i][1]-YT,0)) for i in(0,2)],[cyl(20,30,12).translate((x-XL,y-YT,0)) for x,y in HT])
    return s.tapped(frame((0,dy-34,ZB-Z0),(0,-1,0)),8,1,16,thread=False).cast(res=1.6,simplify=.07)
hs=cached(house); HF=Tr(XL,YT,Z0); EH=(0,0,292); F.add(46,Part([(hs,'cast_iron')],low=[(hs.simplify(1.0),'cast_iron')]),HF,ex=EH)
F.add(42,cut(gk(rect2(132,104,14)-rect2(98,80,9),.56,[(x-XL,y-YT) for x,y in HT]),*[cyl(14.2,3,-1).translate((HT[i][0]-XL,HT[i][1]-YT,0)) for i in(0,2)]),Tr(XL,YT,ZT+.02),ex=(0,0,64))
F.add(41,Part(tube(14,11,14.2,c=.7,ci=.5),'steel'),[(*HT[i],ZT-6.9) for i in(0,2)],ex=(0,0,32))
F.bolt_up([(x,y,Z0+12) for x,y in HT],top=[(4,WS),(3,fast.bolt(10,35))],ex=(0,0,300))
# рычаг, опора, пружина, чехол, стопор

def lev():
    """рычаг: стержень Ø20 с лыской, шар с пазом под стопор, внизу язык 14×8"""
    s=union(cyl(17.6,ZB-165,165,n=32,c=1),ball(40,(0,0,ZB),n=56),cyl(20,ZM+14-ZB,ZB,c=1.5,n=40),hull(cyl(17,3,167,n=32),ext(rect2(14,8,1.5),1,157)),hull(ext(rect2(14,8,1.5),1,157),ext(rect2(14,8,1.5),1,ZK-4),ext(rect2(10,5.5,1.2),.6,ZK-7.2)))
    return diff(s,box(30,10,21,at=(0,11,ZM-6),a='ccl'),hull(*[tf(cyl(5.6,8,15.6,n=16),frame((0,0,z),(0,-1,0))) for z in(ZB-5.5,ZB+5.5)]))
F.add(45,Part([(lev(),'steel')],kind='shaft'),Tr(XL,YL,0),ex=(0,0,206))
def seat():
    """опора рычага: чашка со сферическим гнездом и четырьмя пазами"""
    s=diff(rev([(13.6,ZB-18.8),(18.4,ZB-18.8),(18.4,ZB-17.4),(21.3,ZB-17.4),(21.3,ZB-5.4),(13.6,ZB-5.4)],64),ball(40.2,(0,0,ZB),n=64)); return diff(s,[box(9,8,6.5,at=(21,0,ZB-10.5),a='ccl').rotate((0,0,45+90*i)) for i in range(4)])
F.add(44,Part([(seat(),'steel')]),Tr(XL,YL,0),ex=(0,0,170))
sp=spring(56.4,3.6,ZB-17.5-(Z0+4.35),2.3,ends='closed',D2=44.4); F.add(43,sp,Tr(XL,YL,Z0+4.35),ex=(0,0,122))
bt=rev_sheet([(31.6,ZD-11.3),(34.3,ZD-11.3),(34.3,ZD+1.4),(38.4,ZD+3),(39,ZD+7),(35.5,ZD+10.6),(27,ZD+12),(20.5,ZD+11.2),(18,ZD+7.4),(15.2,ZD+7.4),(13.6,ZD+11.6),(11.2,ZD+11.6)],2.2,1.6,64); F.add(48,Part([(union(bt,tube(24.4,19.95,5.2,ZD+8.4,c=.6)),'rubber')]),Tr(XL,YL,0),ex=(0,0,352))
st43=Part([(diff(union(hexp(10,5),fast.rod(8,1,11.5).translate((0,0,-11.5)),cyl(5,7.5,-17.6,c=.6,n=20)),box(12,1.3,1.6,at=(0,0,3.6),a='ccl')),'zinc')],kind='bolt',d=8,L=17); F.add(47,st43,frame((XL,YL-34.05,ZB),(0,-1,0)),ex=(0,-46,310))
# ═══════════ промежуточный рычаг 1-й передачи и ЗХ ═══════════
Yb=(73.0,80.0)
def lev3():
    """пластина с проушиной на оси, поперечный паз под язык рычага с отверстием сухаря, нижний хвост в пазу головки"""
    o=CrossSection.batch_hull([circ2(30,(0,ZA)),rect2(31,2,0,(0,ZK+13))])+CrossSection.batch_hull([rect2(31,14,3,(0,ZK+5)),rect2(31,12,3,(0,ZK-5))])+CrossSection.batch_hull([rect2(31,3,1,(0,ZK-9)),rect2(13.4,3,1,(0,ZK-20))])+rect2(13.4,30,3,(0,ZR+3)); o=(o.offset(-1.5).offset(3).offset(-1.5))
    pl_=tf(bevel(o,Yb[1]-Yb[0],c=.8,cb=.8),frame((0,Yb[0],0),(0,1,0),(-1,0,0))); eye=ycyl(25,0,Yb[0]-.0,Yb[1],ZA); blk=box(29,Yb[0]-45.3+.5,17,at=(0,(45.3+Yb[0]+.5)/2,ZK),a='ccc')
    s=union(pl_,blk); s=diff(s,ycyl(14.06,0,60,90,ZA),ycyl(10.3,0,40,90,ZK),ycyl(15,0,40,59.6,ZK),box(14.7,11.6,40,at=(0,50,ZK),a='ccc'))
    return Part([(s,'forged')])
E3=(0,0,206); F.add(5,lev3(),Tr(XL,0,0),ex=E3)
ax=Part([(union(cyl(20,2.7,-2.9,c=.6),cyl(14,7.35,-.3,n=36),cyl(12,20,7,n=32),fast.rod(10,1.5,14.2).translate((0,0,26.8)),cyl(9,3,25,n=24))-box(16,2,1.2,at=(0,0,-3),a='ccl'),'steel_bright')],kind='shaft'); AT=Yp(XL,Yb[0],ZA); F.add(6,ax,AT,ex=np.add(E3,(0,40,0)))
nt=fast.nut(10); F.add(7,asm(('Гайка',nt,None,(0,0,25),Tr(0,0,wz)),('Шайба пружинная',WS),kind='nut'),Yp(XL,100.05,ZA),ex=(0,95,230))       # пружинная шайба оси (поз. 2) — часть этой строки: в строке каталога только 4 шт. под болты
skh=Part([(diff(union(ycyl(10,0,47,80.3,ZK,c=.8),ycyl(14,0,80.2,83.2,ZK,c=.7)),tf(tube(14,8.6,1.4),Yp(0,48.6,ZK))),'steel_bright')]); F.add(8,skh,Tr(XL,0,0),ex=(0,72,206))
F.add(9,Part(snap_ring(8.7,12.6,1.2,gap=3).bodies,'spring'),Yp(XL,48.7,ZK),ex=(0,82,206))
# ═══════════ предохранитель включения 1-й передачи и ЗХ ═══════════
body=diff(union(fast.rod(22,1.5,26,c0=1),cyl(20,3,24.5),hexp(27,17.5,26.02),),cyl(12.4,60,-1),cyl(16.0,60,4),fast.tap(18,1.5,13).translate((0,0,30.6)),cyl(18.6,3,42.6,c=0)); PT=Yp(XL,84,ZK)
F.add(19,Part([(body,'zinc')]),PT,ex=(0,72,0))
F.add(20,Part([(union(cyl(12,5.2,-.7,c=.8),cyl(15.6,3,4.05,c=.4),cyl(9.6,5,7,c=.6)),'steel_bright')]),PT,ex=(0,140,-20))
F.add(21,spring(14.6,2.0,24.9,7,ends='closed'),PT@Tr(0,0,7.1),ex=(0,160,-26))
F.add(22,Part([(union(fast.rod(18,1.5,11,c1=1),cyl(16,1,-.0))-box(30,3,3.2,at=(0,0,8.2),a='ccl')-cyl(10,5,-1),'steel')],kind='plug'),PT@Tr(0,0,32.1),ex=(0,205,-34))
# ═══════════ выключатель фонарей заднего хода ═══════════
SWT=Tr(XS,YS,ZSW); F.add(13,Part(tube(25,16.3,1.0,c=.2),'copper'),SWT,ex=(0,0,48)); F.add(12,Part(tube(24,16.3,1.5,c=.3),'paronite'),SWT@Tr(0,0,1.02),ex=(0,0,74))
hz=2.54; tip=ZR+12.6-ZSW-hz
term=box(.8,6.3,10,at=(0,0,23.5),a='ccl')-tf(cyl(1.8,4,-2,n=12),frame((0,0,31),(1,0,0)))
sw=asm(('Корпус',union(hexp(24,9),cyl(20,1.2,8.6),fast.rod(16,1.5,11,c0=1).translate((0,0,-11)),cyl(13.4,5,-14.5,c=.8,n=24))-cyl(5.6,10,-15,n=16),'zinc'),('Щуп',cyl(5.4,1.2+(-tip-14.6)+4.5,tip+2.4,n=16)+ball(6.2,(0,0,tip+3.1),n=16),'steel_bright',(0,0,-28)),
    ('Колодка',(cyl(18,11.6,9.85,c=.8,n=32)+rbox(15,6,3,1,at=(0,0,21),a='ccl')),'plastic_black',(0,0,24)),('Клемма ножевая',term,'brass',(0,0,45),[Tr(q*4.6,0,0) for q in(1,-1)]))
F.add(11,sw,SWT@Tr(0,0,hz)@Rz(35),ex=(0,0,112))
# ═══════════ пропуски, порты ═══════════
F.skip(1,'ASM',of=[18,3,5,14,15,17,27,30,31,33,34,35,36,37,39]); F.skip(2,'ASM',of=[5,8,9]); F.skip(10,'ASM',of=[19,20,21,22]); F.skip(18,'ASM',of=[41,42,43,44,45,46,47,48])
F.port('рычаг',Tr(XL,YL,ZM),'ось рычага 3205.70-1702120, середина места под соединительную муфту рис. 26: стержень Ø20, лыска 20 мм у торца (со стороны +Y), +Z вверх к торцу (торец на 14 выше); шар — на 45 ниже, ход муфты вперёд-назад ±9',D=20,top=14.,ball=45.)
F.port('выключатель заднего хода',SWT@Tr(0,0,hz+33.5)@Rz(35),'верх двух ножевых клемм 6,3×0,8 выключателя ВК 418А, шаг 9,2 по +X рамки, +Z вверх',d=6.3)
F.view=dict(dir='51,37',ex=1.0)
F.notes+=['Рис. 25: габариты крышки, картера рычага и вилок сняты по пропорциям чертежа в масштабе стыка с картером КПП (рис. 24); крепёж 201498 — М10×28, 201501 — М10×35 (по другим рисункам каталога)','Рис. 25: шарики фиксаторов Ø8,73, замка Ø9,53, штифт 6×14,9 приняты из условия работы замка: при включённом штоке два других заперты','Рис. 25: пружинная шайба гайки оси (поз. 2 на чертеже) — часть строки гайки: в таблице поз. 2 дано 4 шт., все стоят под болтами картера рычага','Рис. 25: проволока поз. 28 (2 шт.) поставлена на болты вилок 4–5 и 2–3, поз. 24 (4 шт.) — по две на болты вилки и головки штока 1–ЗХ']
F.save()
