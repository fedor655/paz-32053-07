"""Рис. 77 — дверь пассажирская с остеклением: две складные створки, петли, уплотнители, опора и ось, ролик с направляющей, кожух, фиксатор, ручка, поручень.
Оси створок (LF): начало — нижняя опора (порт «дверь петли»[0] рис. 67), z — вдоль оси поворота, x — вперёд (= X машины), y — в салон. Створка занимает y −22…+22."""
import sys,os; sys.path.insert(0,os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from registry import *; from layout import *; import layout as LY; from rot import *; from sheet import *; import core
F=Fig(77)
_p2=core.poly2
def poly2(pts,r=0,seg_=None):
    """многоугольник с радиусами: r — число или список по вершинам"""
    return CrossSection([list(map(tuple,fillet2(pts,list(r)) if np.ndim(r) else np.asarray(pts,float)))],FillRule.NonZero) if np.ndim(r) or not r else _p2(pts,r)
PB,PF,PI='paint_body','paint_grey','panel_int'
pL,pU=[t[:3,3] for t in port(67,'дверь петли')]
LF=frame((0,pL[1],pL[2]),(0,pU[1]-pL[1],pU[2]-pL[2]),(1,0,0)); ZT0=float(np.linalg.norm((pU-pL)[1:])); iLF=inv(LF); XP=float(pL[0])
DR=OPEN['door'][1:]; dR_,dF_=DR[0]+1652.,DR[1]+818.; DZD=DR[3]-2488.5       # сдвиги деталей у задней и передней стоек и всего, что стоит на поясе 66, от прежних размеров проёма
_s=LY.side_pt(-1200.,2538.5+DZD,-1); GF=frame((0,_s[0][1],_s[0][2]),-np.cross((1,0,0),_s[1])*[0,1,1],(1,0,0))      # полка пояса 66: y — в салон вдоль полки, z — вверх, 0 — её низ
if GF[2,2]<0: GF=GF@Rx(180)
# ════════ размеры створок ════════
# все высоты Z в осях машины сняты с фотографии правого борта (photo_right, ±12 мм); zl — в оси створок
zl=lambda Z: (Z-pL[2])/LF[2,2]
Z0,Z1=zl(512.),zl(2420.); W=353.; T2=22.; K=Z1-2080.; dz=Z0-26.; HS=float(ports(67)['дверь петли'].get('h',40.))-40.      # низ и верх створок; щели до кромок проёма 23 и 24 мм; K — сдвиг всего, что стоит над створкой; dz — что под ней; HS — прибавка высоты порога
E23=DR[0]+23.+W; E9=DR[1]-24.-W; XH=(E9+E23)/2; GH=(E9-E23)/2; YH=-32.                       # петлевые кромки (между ними 54), ось петель
HZ=(zl(557.),zl(1397.),Z1-33.)                                      # высоты петель (верхняя — вплотную к верху створки, Z≈2387)
OUT=(11.,W-11.,zl(589.),zl(2367.))                                  # выштамповка наружной панели (от петлевой кромки; низ, верх)
WEL=(26.7,318.3,zl(1443.)-3.3,zl(2351.)+3.3); R1=(42.,311.,zl(1190.),zl(1338.)); R2=(42.,311.,zl(604.),zl(1117.)); R2i=(42.,311.,zl(620.),zl(1020.))      # колодец окна (резинка 285 × 908 — на 3,3 меньше колодца), малая и большая филёнки
RW=72.                                                              # радиус углов колодца окна (фото)
def Q(b,r): x0,x1,z0,z1=b; return rect2(x1-x0,z1-z0,r,((x0+x1)/2,(z0+z1)/2))
def Y(cs,y0,y1): return on('xz',ext(cs,y1-y0,-y1))                   # эскиз (x,z), толщина по y от y0 до y1
def yc(d,x,z,y0,y1,d2=None,n=None): return tf(cyl(d,y1-y0,0,d2=d2,n=n),frame((x,y0,z),(0,1,0)))
def xcy(d,y,z,x0,x1,n=None): return tf(cyl(d,x1-x0,0,n=n),frame((x0,y,z),(1,0,0)))
def zc(d,x,y,z0,z1,d2=None,n=None,c=0): return cyl(d,z1-z0,z0,d2=d2,n=n,c=c).translate((x,y,0))
def bx(x0,x1,y0,y1,z0,z1): return box(x1-x0,y1-y0,z1-z0,(x0,y0,z0),'lll')
def rec(cs,ya,yb,dr=1.5,e=0):
    """углубление со скошенными стенками: контур cs на ya, меньше на dr на yb; e — раздать наружу"""
    o=lambda q: cs.offset(q,JoinType.Round,2,20) if q>0 else cs.offset(q,JoinType.Round,2,20); return hull(Y(o(e),ya,ya+.01),Y(o(e-dr),yb-.01,yb))
def skins(sg,feat,x_=(0.,W)):
    """панель створки в осях h (от петлевой кромки): sg=−1 наружная, +1 внутренняя (строится как наружная и отражается). feat(e) — углубления с раздачей e.
    Возвращает лист 1 мм и «занятое» тело для подрезки каркаса"""
    pl=lambda e: Q((x_[0]+e,x_[1]-e,Z0+e,Z1-e),2.)
    A=diff(Y(pl(0),-T2,0),feat(0.)); Bq=Y(pl(0).offset(3),-T2+1,1.); B=diff(Bq,[f.translate((0,1,0)) for f in feat(1.)])
    s=diff(A,B); fl=Y(pl(0)-pl(1.),-T2,-T2+17.); s=union(s,fl)-Y(Q((WEL[0]+12,WEL[1]-12,WEL[2]+12,WEL[3]-12),RW-12),-5,5)
    return s,A
F_OUT=lambda e: [rec(Q(OUT,RW+10),-T2-.01,-19.,2.,e),rec(Q(WEL,RW),-19.02,-1.,3.,e),rec(Q(R1,28.),-19.02,-12.,3.,e),rec(Q(R2,28.),-19.02,-12.,3.,e)]
F_INN=lambda e: [rec(Q(WEL,RW),-T2-.01,-1.,3.,e),rec(Q(R2i,28.),-T2-.01,-17.,3.,e)]
so,Ao=skins(-1,F_OUT); si,Ai=skins(1,F_INN); my=lambda s: s.mirror((0,1,0)); si,Ai=my(si),my(Ai)
# каркас: труба по контуру, поперечины, бонки под петли — подрезан по внутренним поверхностям панелей
RM=(R2[3]+R1[2])/2; RAIL=[(Z0+1.05,Z0+29),(RM-14,RM+14),(HZ[1]-14,HZ[1]+14),(Z1-29,Z1-1.05)]
def env(e):
    a=diff(Y(Q((1.05+e,W-1.05-e,Z0+1.05+e,Z1-1.05-e),2.6),-T2,.02),[f.translate((0,1.05+e,0)) for f in F_OUT(1.05+e)]); b=diff(Y(Q((1.05+e,W-1.05-e,Z0+1.05+e,Z1-1.05-e),2.6),-T2,.02),[f.translate((0,1.05+e,0)) for f in F_INN(1.05+e)])
    q=T2-1.05-e; return union(a^bx(-1,W+1,-q,.02,0,3e3),my(b)^bx(-1,W+1,-.02,q,0,3e3))
# каркас по частям: две стойки, поперечины между ними, накладки под петли; следующая часть вырезана по предыдущим
E0,E1=env(0),env(1.5); ZB0,ZB1=Z0+1.05,Z1-1.05
def cut(b,cs):
    """вычесть только то, что задевает тело"""
    q=b.bounding_box(); c=[k for k in cs for w in (k.bounding_box(),) if all(w[i]<q[i+3] and q[i]<w[i+3] for i in range(3))]; return diff(b,c) if c else b
def tapc(frames,d,P,h): return [tf(union(fast.tap(d,P,h).translate((0,0,-h+.001)),rev([(0,-d*.55),(d*.55,0),(d*.55,.01),(0,.01)])),T) for T in frames]
hb=[(33.,-22.),(33.,22.),(48.,0.)]                                   # отверстия карты петли: от кромки створки, по высоте
PST=[(1.05,29.),(W-29.,W-1.05)]; psts=[(bx(a,b,-30,30,ZB0,ZB1)^E0)-(bx(a+1.5,b-1.5,-30,30,ZB0+1.5,ZB1-1.5)^E1) for a,b in PST]
pads=[bx(29.05,62,-30,-8.,z-32,z+32)^E0 for z in HZ]
bars=[cut((bx(29.05,W-29.05,-30,30,a,b)^E0)-(bx(28,W-28,-30,30,a+1.5,b-1.5)^E1),[p.translate((0,.05,0)) for p in pads]+[p.translate((0,0,o)) for p in pads for o in(-.05,.05)]) for a,b in RAIL]
LV_=Z1-Z0; SPV=968.-(2054.-LV_)/2; SV=[Z0+16+i*SPV/5 for i in range(6)]; SV=SV+[z+1054.-(2054.-LV_)/2 for z in SV]       # винты планок вертикальных уплотнителей
def side_holes(x,sg): return [xcy(3.4,0,z,min(x,x-sg*20),max(x,x-sg*20),8) for z in SV]
HT=tapc([frame((h,-T2+1.0,z+dz),(0,-1,0)) for z in HZ for h,dz in hb],6,1.,14)
HO=[yc(6.6,h,z+dz,-30,-17,n=16) for z in HZ for h,dz in hb]; so=diff(so,HO)
def frame_(extra,cuts,place):
    """каркас створки: extra — [(имя, тело, вынос, «занятое» тело)…] — приваренные части; возвращает asm в осях двери"""
    K=[k for _,_,_,k in extra]; c=cuts+HT; it=[('Стойка каркаса',[cut(cut(p,K),c) for p in psts],PF,lambda q: (90 if q[0]>place(box(1,1,1,(W/2,0,0))).bounding_box()[0] else -90,0,0)),('Поперечина каркаса',[cut(cut(p,K),c) for p in bars],PF,(0,40,0)),('Накладка под петлю',[cut(cut(p,K),c) for p in pads],PF,(0,-60,0))]
    it+=[(n,[cut(q,c) for q in b] if isinstance(b,list) else cut(b,c),PF if n!='Ось створки' else 'steel_bright',e) for n,b,e,_ in extra]
    return asm(*[(n,[place(q) for q in b] if isinstance(b,list) else place(b),m,e) for n,b,m,e in it])
XT=(52.,154.,256.); XB=(30.,132.,234.); YS=-8.                       # винты горизонтальных уплотнителей (h), их ряд по y
TOPH=[zc(3.4,h,YS,Z1-20,Z1+1,n=8) for h in XT]; BOTH=[zc(3.4,h,YS,Z0-1,Z0+20,n=8) for h in XT]; BT9=[zc(3.4,h,YS,a,a+21,n=8) for h in XB for a in(Z0-1,Z1-20)]
edge=[*side_holes(0,-1),*side_holes(W,1)]
def place9(s): return s.translate((E9,0,0))
def place23(s): return s.mirror((1,0,0)).translate((E23,0,0))
# ════════ разнесённый вид: ведомая створка со всем своим уезжает назад ════════
EX23=np.array((-740.,0,0)); ex=lambda x=0,y=0,z=0: (x,y,z); ey=lambda x=0,y=0,z=0: tuple(EX23+(x,y,z))
# ── створка 9 ведущая: каркас с осью и гнездом опоры ──
hp=XP-E9; SH0=2126.65+K                                                # ось поворота; верх заплечика
shaft_=rev([(0,Z1-26),(12.5,Z1-26),(12.5,SH0),(10,SH0),(10,2169.6+K),(9.6,2170+K),(7,2170+K),(7,2171+K),(0,2171+K)],40); shaft_=union(shaft_.translate((hp,0,0)),tf(fast.rod(14,1.5,17.,c1=1.),Tr(hp,0,2170.5+K)))-bx(hp-3,hp+3,6.5,14,2148+K,2169+K)
base=diff(union(bx(hp-40,W-2.3,-21.5,21.5,Z1+.02,Z1+5)^zc(92,hp,0,Z1-1,Z1+6,n=48),rev([(12.7,Z1+4.9),(19,Z1+4.9),(13.6,Z1+11),(12.7,Z1+11)],40).translate((hp,0,0))),zc(25.1,hp,0,Z1-9,Z1+20,n=40))
foot=tf(ext(poly2([(-45,-21.5),(52,-21.5),(52,21.5),(-45,21.5)],[14,2,2,14]),5.93),Tr(hp,0,Z0-6)); seat=zc(34,hp,0,Z0+.02,Z0+20)
cone=lambda e: rev([(0,Z0-9),(14+e,Z0-9),(14+e,Z0),(8.3+e,Z0+20+e),(0,Z0+20+e)],40).translate((hp,0,0))
sock=zc(40,hp,0,Z1-28,Z1-1.0)-zc(25.1,hp,0,Z1-40,Z1+9,n=40)
hx9=14.5; YHAN=(zl(1189.),zl(1589.))                                          # аварийная ручка: h, высоты наконечников
HSB=[(hx9,z+d) for z in YHAN for d in(-15,15)]; hbar=[bx(4.,24.2,15.,19.35,z-28,z+28) for z in YHAN]
BF9=(W-64.,Z1-38.); BF23=[(W-55.,Z1-38.)]; BF3=(W-62.,zl(1055.))      # буферы: верхние наружные углы обеих створок (фото); третий — на внутренней стороне ведущей: снаружи его на фотографии нет, при открывании он встречает боковину подиума
bos=lambda h,z: yc(16,h,z,-20.85,-8)
FR9=frame_([('Ось створки',shaft_,(0,0,160),zc(25.1,hp,0,Z1-26.1,Z1+90,n=40)),('Втулка оси',sock,(0,0,70),zc(40.1,hp,0,Z1-28.05,Z1)),('Фланец оси',base,(0,0,110),base),('Гнездо опоры',seat,(0,0,-60),zc(34.1,hp,0,Z0-1,Z0+20.05)),('Пластина опоры',foot,(0,0,-90),foot),('Планка ручки',hbar,(0,60,0),union(hbar)),('Бонка буфера',bos(*BF9),(0,-60,0),bos(*BF9))],
    [cone(.15)]+edge+BT9+tapc([frame((h,20.95,z),(0,1,0)) for h,z in HSB],6,1.,14)+tapc([frame((BF9[0],-20.85,BF9[1]),(0,-1,0))],6,1.,14),place9)
tz=zc(29,hp,0,Z1-3,Z1+1); so9=diff(so,edge,BT9,tz,[zc(34.5,hp,0,Z0-1,Z0+1.2)]); si9=diff(si,yc(6.6,*BF3,15,30,n=16),[yc(6.6,h,z,15,30,n=16) for h,z in HSB],[zc(34.5,hp,0,Z0-1,Z0+1.2)],edge,tz)
so9=diff(so9,yc(6.6,*BF9,-30,-10,n=16))
with F.sub(LF):
    F.add(15,FR9); F.add(16,place9(so9),mat=PB); F.add(17,place9(si9),mat=PI)
F.skip(14,'ASM',of=[15,16,17]); F.skip(1,'ASM',of=[14,35])
# ── створка 23 ведомая ──
UPX=port(67,'дверь упор')
XF=(UPX[0][0,3]+UPX[1][0,3])/2+23.5; hf=E23-XF                                                 # штырь фиксатора
XR=-1590.+dR_; WR=91.; bc=pt(iLF@GF,(XR,WR,-15.5)); pl_=pt(iLF@GF,(XR,WR,-28.5))[2]      # центр подшипника ролика, низ направляющей над кронштейном
XFL=(-1535.+dR_,-1485.+dR_); hfl=[E23-x for x in XFL]                          # болты М8 кронштейна (внутренняя сторона), винты М6 сверху
HR=np.array([(W/2-17.+dx,z) for dx,z in((92.,zl(1072.)),(-92.,zl(1341.)))]); ah=math.atan2(HR[1,1]-HR[0,1],HR[0,0]-HR[1,0]); du=np.array((math.sin(ah),math.cos(ah)))      # поручень: (h,z) опор; ось кронштейна — поперёк трубы
HRS=[p+du*s for p in HR for s in(-32.,32.)]
hpad=[cut(yc(17,h,z,8.,20.85),[bx(-9,9e3,-30,31,a-.05,b+.05) for a,b in RAIL]) for h,z in HRS]; rpad=bx(min(hfl)-14,max(hfl)+14,8,20.85,Z1-52,Z1-1.1)-zc(9,1e4,0,0,1)
FR23=frame_([('Бонка поручня',hpad,(0,60,0),union(hpad)),('Накладка кронштейна ролика',rpad,(0,70,0),rpad.translate((0,.05,0))+rpad.translate((0,-.05,-.05))),('Бонка буфера',bos(*BF23[0]),(0,-60,0),bos(*BF23[0]))],
    edge+TOPH+BOTH+[zc(11,hf,0,Z0-2,Z0+40,n=24)]+tapc([frame((h,20.9,z),(0,1,0)) for h,z in HRS],6,1.,14)+tapc([frame((h,20.9,Z1-35),(0,1,0)) for h in hfl],8,1.25,14)+tapc([Tr(h,12.,Z1-1.05) for h in hfl],6,1.,16)+tapc([frame((BF23[0][0],-20.85,BF23[0][1]),(0,-1,0))],6,1.,14),place23)
so23=diff(so,edge,TOPH,BOTH,[yc(6.6,h,z,-30,-10,n=16) for h,z in BF23],[zc(11,hf,0,Z0-2,Z0+4,n=24)]); hsf=[(hf-52,Z0+76.),(hf-16,Z0+76.)]      # винты М8 фиксатора
si23=diff(si,[yc(6.6,h,z,15,30,n=16) for h,z in HRS],[yc(8.6,h,z,15,30,n=16) for h,z in hsf],[yc(8.6,h,Z1-35,15,30,n=16) for h in hfl],[zc(6.6,h,12.,Z1-2,Z1+1,n=16) for h in hfl],[zc(11,hf,0,Z0-2,Z0+4,n=24)],edge,TOPH)
with F.sub(LF):
    F.add(36,FR23,ex=ey()); F.add(37,place23(so23),mat=PB,ex=ey()); F.add(38,place23(si23),mat=PI,ex=ey())
F.skip(35,'ASM',of=[36,37,38])
# ── стёкла, уплотнители ПР-004, замки ПР-028 ──
wc=[tuple(p) for p in ring2(Q((WEL[0]+12,WEL[1]-12,WEL[2]+12,WEL[3]-12),RW-12).translate((-(WEL[0]+WEL[1])/2,-(WEL[2]+WEL[3])/2)))]
gz=glazing(wc,tp=2.0,tg=5,g=8,dg=12,dp=8.7,H=19); WG=lambda E,s: frame((E+s*(WEL[0]+WEL[1])/2,1.0,(WEL[2]+WEL[3])/2),(0,-1,0),(1,0,0))      # лицо наружу
with F.sub(LF):
    A2=[WG(E9,1),WG(E23,-1)]; e2=[ex(),ey()]
    F.add(60,gz['glass'],A2,ex=e2); F.add(61,gz['seal'],A2,ex=e2); F.add(62,gz['lock'],A2,ex=e2)
F.skip(63,'ALT',of=62,note='замок НТ-8 — вариант исполнения замка ПР-028')
# ════════ уплотнители створок ════════
def lip(pts,t,b=None,bi=0): s=strip2(pts,t,3); return s+circ2(b,pts[-1],18)-circ2(bi,pts[-1],12) if b else s
base2=poly2([(0,-21.5),(3.2,-21.5),(3.2,15.4),(0,15.4)],.6)+rect2(1.1,7,0,(-.5,0))
hk=lambda y,sg: poly2([(2.5,y),(4.4,y),(4.9,y+sg*1.8),(3,y+sg*2.6)],.3)      # бортики, центрирующие планку
S261=base2+lip([(1.6,-20),(20,-21.2),(36.5,-20.6),(2*GH-8.6,-19.4)],2.8,7.8,4.2)+lip([(1.6,14.1),(6,14.1)],2.6)+hk(-9.4,-1)+hk(9.4,1)
S261r=base2+lip([(1.6,-20),(5.2,-15.5),(11.5,-11.),(19.6,-14.),(21.9,-22.),(19.6,-33.6)],2.8,7.8,4.2)+lip([(1.6,14.1),(6,14.1)],2.6)+hk(-9.4,-1)+hk(9.4,1)      # тот же ПР-261 у задней стойки: губа прижата к кожуху проёма и отогнута наружу
S261b=base2.translate((0,0))+lip([(1.6,-20),(15,-20.4),(26+dz-3.4,-19.6),(26+dz+3.0,-18.4)],2.8)+lip([(1.6,14.1),(6,14.1)],2.6)
S263=base2+lip([(1.6,-20),(11,-20.8),(21.8,-16.9)],2.8,8.,4.4)+lip([(1.6,14.1),(9,14.6),(14.5,11.5)],2.6)+hk(-9.4,-1)+hk(9.4,1)
S265=poly2([(-22.1,.02),(-2.,.02),(-2.,3.),(-15.4,3.2),(-15.8,9),(-17.2,16.5),(-19.,16.2),(-18.4,8),(-19.2,5.4),(-22.6,5.4),(-24.4,3.6),(-24.4,-4.5),(-22.1,-4.5)],[0,0,.5,1,2,.6,.6,2,.8,1.,1.,.6,.6])      # (y,z): подошва, язык вверх, фартук вниз по лицу створки
EB,ET=27.6+dz,10.                                                       # вертикальные уплотнители длиннее створки: перекрывают угол до порога и притвора
def vseal(S,mat='rubber',EB=EB,ET=ET): return Part(diff(ext(S,Z1-Z0+EB+ET,Z0-EB),[xcy(4.5,0,z,-3,9,12) for z in SV],[] if S in(S261,S263) else [bx(9,40,-60,-13,Z0-EB-1,44.+dz)]),mat)
_v=vseal
def vseal(S,**k): v=_v(S,**k); return v if S is not S263 else Part(diff(v.bodies[0][0],bx(19.3,40,-60,30,zl(740.),zl(868.)),bx(23.93,40,-60,60,Z0-EB-1,Z0+30),bx(8.,40,-60,-13.,Z1+2.5,Z1+60)),'rubber')      # против конца консоли рамы (X=−810) губа поджата
v261,v261r,v263=vseal(S261),vseal(S261r,EB=ET,ET=EB),vseal(S263); V261r=v261r      # задний ставится перевёрнутым
fz=lambda x: Tr(x,0,0); flip=Ry(180)
def V261r_():
    """губа задней кромки, поджатая стойкой проёма рис. 67"""
    M=inv(LF@A10[1]); b=V261r.bodies[0][0]+bx(17.5,23.9,-13.,-10.4,Z0-ET,44.+dz); c=[tf(q,M) for _,_,q in placed(67,[13,14,41])]; return Part(max(diff(b,[x.translate(v) for x in c for v in((0,0,0),(-.06,0,0),(0,.06,0),(0,-.06,0))]).decompose(),key=lambda q:q.volume()),'rubber')
A10=[fz(E23),Tr(E23-W,0,Z0+Z1)@Ry(180),Tr(E9,0,0)@Rz(180)]             # кромка 23 у петель (губа снаружи), задняя кромка 23 (губа снаружи), кромка 9 у петель (губа изнутри)
def strip_(L,w=16,t=2.,holes=()): return Part(diff(ext(rect2(L,w,2),t),[cyl(4.3,9,-3,n=14).translate((x,0,0)) for x in holes]+[cyl(4.2,1.4,t-1.0,d2=7.2,n=14).translate((x,0,0)) for x in holes]),'zinc',h=t)
SL=SPV+48.; sh=[z-SV[0]-(SV[5]-SV[0])/2 for z in SV[:6]]; p11=strip_(SL,16,2.,sh); ZM=[(SV[0]+SV[5])/2,(SV[6]+SV[11])/2]; sc=F.P(33); sk=Part(tf(cyl(3.0,17,-17),I()),'zinc')
U3=3.25
with F.sub(LF):
    e=[ey(50),ey(-95),ex(-92)]; F.add(18,v261,[A10[0],A10[2]],ex=[e[0],e[2]]); F.add(18,V261r_(),A10[1],ex=e[1]); d=[1,-1,-1]; E3=[E23,E23-W,E9]; o=[ey,ey,ex]; so_=[(120,150),(-172,-205),(-168,-200)]
    at,xs,at2,xs2=[],[],[],[]
    for x,s,f,(a,b) in zip(E3,d,o,so_):
        for k,z in enumerate(ZM): at.append(frame((x+s*U3,0,z),(s,0,0),(0,0,1))); xs.append(f(a,0,14*(2*k-1)))
        for z in SV: at2.append(frame((x+s*(U3+2.),0,z),(s,0,0),(0,0,1))); xs2.append(f(b,0,14 if z>1050+K/2 else -14))
    F.add(19,p11,at,ex=xs); F.add(33,sc,at2,ex=xs2)
    T59=LF@fz(E9+W); n59=[(m,[c for _,_,q in placed(67,[20,99,100,47,64]) for c in(tf(q,inv(T59)),tf(q,inv(T59)).translate((-.06,0,0))) if not (c^m).is_empty()]) for m,_ in v263.bodies]
    pl59=(bx(6.,24.9,-27.6,-10.4,Z1+2.3,Z1+ET)^tf(on('xz',ext(hole('door',-.7),900,600)),inv(T59)))      # у верхнего угла губа укорочена — просвет до кожуха 67.100 закрывает её плоский конец внутри проёма
    n59=[(union(n59[0][0],pl59),n59[0][1])]; v263=Part(max(diff(n59[0][0],n59[0][1]).decompose(),key=lambda q:q.volume()) if n59[0][1] else n59[0][0],'rubber')      # губа прижата к стойке проёма рис. 67
    F.add(59,v263,fz(E9+W),ex=ex(60)); F.add(71,p11,[frame((E9+W+U3,0,z),(1,0,0),(0,0,1)) for z in ZM],ex=[ex(140,0,-14),ex(140,0,14)]); F.add(33,sc,[frame((E9+W+U3+2,0,z),(1,0,0),(0,0,1)) for z in SV],ex=[ex(165,0,14 if z>1050+K/2 else -14) for z in SV])
# горизонтальные: верхние ПР-265 (36, 39) с фартуком, нижние ПР-261 (15, 48)
def hs(S,x0,x1,xs,flipz=False): return diff(on('yz',ext(S,x1-x0,x0)),[zc(4.5,x,YS,-9,9,n=10) for x in xs])
X9t=[E9+h for h in XB]; X23t=[E23-h for h in XT]; X9b=[E9+h for h in XB]; X23b=X23t
s39=hs(S265,E9+2,XP-42,X9t); s36=diff(hs(S265,E23-W+2,E23-2,X23t),[bx(XFL[0]-16,XFL[1]+16,-4,0,-1,4)])
def bseal(x0,x1,xs):
    s=tf(ext(S261b-rect2(3,9,0,(-1.5,0)),x1-x0),np.array([[0,0,1,x0],[0,1,0,0],[-1,0,0,0],[0,0,0,1]],float)); return diff(s,[zc(4.5,x,YS,-9,9,n=10) for x in xs])
# фартук верхних уплотнителей вырезан над верхней петлёй; губа поз. 15 — сплошная до порога (в закрытом положении упор поз. 16 стоит за ней, при открывании резина отгибается)
hcut=bx(XH-GH-59.,XH+GH+59.,-60,-21.95,-60,1.); s39,s36=s39-hcut,s36-hcut
# язык верхних уплотнителей срезан у концов: на ходу концы проходят под полкой направляющей 38 и под кромкой верхней панели проёма
union2=lambda *q: CrossSection.batch_boolean(list(q),OpType.Add)
def tcut(xa,xb,za=10.3,zb=30.): return on('xz',ext(poly2([(xa,zb),(xa,za),(xb,za),(xb+(xb-xa)*.12,zb)]),40,0)).translate((0,-5,0))
s39=diff(s39,tcut(E9-1,E9+56),tcut(XP-30,XP-90,15.4)); s36=diff(s36,tcut(E23+1,E23-56),tcut(E23-W-1,E23-W+20))
LIPB=lip([(1.6,-20),(15,-20.4),(26+dz-3.4,-19.6),(26+dz+1.5,-18.5),(26+dz+12.,-17.45)],2.8); blip=lambda x0,x1: tf(ext(LIPB,x1-x0),np.array([[0,0,1,x0],[0,1,0,0],[-1,0,0,0],[0,0,0,1]],float))^bx(-3000,3000,-60,60,-80,-3.)      # губа до порога — во всю ширину створки, вплотную к боковым уплотнителям
s15=union(diff(bseal(E23-W+2,E23-2,X23b),zc(12,XF,0,-9,9)),blip(E23-W+.08,E23-.08)); s48=union(bseal(E9+2,XP-46,X9b),blip(E9+.08,XP-46),blip(E23+.08,E9+.2)^bx(-3000,3000,-60,60,-80,-EB-.12),bx(XP-47,E9+W-.08,-21.1,-18.5,-37.9-dz,-6.3),bx(XP-47,XP-30,-21.1,-18.5,-6.4,-.1)-ext(poly2([(-45.2,-21.7),(52,-21.7),(52,21.7),(-45.2,21.7)],[14,2,2,14]),9,-8).translate((XP,0,0)))      # перед осью остаётся одна губа: она закрывает просвет у опоры (на фото щель под дверью чёрная до самого края)
s36=union(s36,bx(E23-2.1,E23-.1,-24.4,-22.1,.2,10.2)); s39=union(s39,bx(E9-4.4,E9+2.1,-24.4,-22.1,.2,10.2),bx(XP-43,E9+W+1.2,-24.4,-22.3,-4.5,10.2),bx(XP-43,E9+W+5.9,-27.6,-24.3,5.,10.2),bx(XP-43,XP-41,-24.4,-17.9,.1,5.4))      # впереди кронштейна ролика остаётся один фартук: сплошная губа до угла проёма (photo_door_zoom)
c41=[tf(q,inv(LF@Tr(0,0,Z0))) for _,_,q in placed(67,[41,47])]; cl_=lambda s: max(diff(s,[c.translate(v) for c in c41 for v in((0,0,0),(0,-.1,0),(.1,0,0),(-.1,0,0))]).decompose(),key=lambda q:q.volume()); s15,s48=cl_(s15),cl_(s48)      # у углов проёма губа обрезана по косынкам стоек
with F.sub(LF):
    F.add(54,s39,Tr(0,0,Z1),mat='rubber',ex=ex(0,0,90)); F.add(51,s36,Tr(0,0,Z1),mat='rubber',ex=ey(0,0,90)); F.add(65,s48,Tr(0,0,Z0),mat='rubber',ex=ex(0,0,-75)); F.add(23,s15,Tr(0,0,Z0),mat='rubber',ex=ey(0,0,-75))
    # профиль поз. 8 — общая длина для трёх мест: отверстия по шагу винтов
    XSx=[(X9t,Z1,1,ex),(X23t,Z1,1,ey),(X9b,Z0,-1,ex)]
    P8=Part(diff(on('yz',ext(poly2([(-6,0),(6,0),(6,3.2),(4.6,3.2),(4.6,1.6),(-4.6,1.6),(-4.6,3.2),(-6,3.2)],.3),236,-118)),[(cyl(5.2,9,-3,n=14)+cyl(5.,2.,-.1,d2=8.4,n=14)).translate((x,0,0)) for x in(-102,0,102)]),'alu')
    for xs,z,s,f in XSx: F.add(13,P8,frame((sum((min(xs),max(xs)))/2,YS,z+s*3.25),(0,0,s),(1,0,0)),ex=f(-14,0,s*105))
    for xs,z,s,f in XSx+[(X23b,Z0,-1,ey)]: F.add(33,sc,[frame((x,YS,z+s*(4.95 if xs is not X23b else 3.2)),(0,0,s)) for x in xs],ex=f(0,0,s*135))
# ════════ петли ════════
HL=64.; h2_=HL/2; u1=GH+58.; w_=poly2([(33,-h2_),(u1,-h2_),(u1,h2_-18),(u1-20,h2_),(33,h2_)],[0,8,5,5,0])
def half():
    pl=Y(w_,-T2-4,-T2); j=tf(ext(poly2([(6.,YH-2),(24.5,YH-2),(33.5,-26.),(35,-26),(35,-22),(31.8,-22),(22.8,YH+2),(6.,YH+2)],[0,2,2,0,0,2,2,0]),HL,-HL/2),I())
    s=union(pl,j,zc(14,0,YH,-h2_,h2_,n=32)); s=diff(s,bx(-9,17,-45,-20,-15.9,.1),bx(-9,17,-45,-20,15.9,40)); s=diff(s,zc(8.2,0,YH,-40,40,n=24))
    return diff(s,[yc(6.8,GH+h,z,-30,-18,n=20) for h,z in hb],[yc(9.6,GH+h,z,-T2-4.01,-T2-3.4,n=20) for h,z in hb])
hf_=Part(half(),PB); pn=Part(rev([(0,-34.5),(4,-34.5),(5.4,-33.6),(5.4,-32.4),(4.05,-32.1),(4.05,32.2),(5.2,32.4),(5.2,33.4),(3.6,34.4),(0,34.4)],24),PB)
sm=poly2([(33,-h2_),(u1,-h2_),(u1,h2_-18),(u1-20,h2_),(33,h2_)],[0,8,5,5,0]); S47=Part(diff(Y(sm-rect2(2*(GH+OUT[0]+2.2),200),-22.0,-19.02),[yc(6.8,GH+h,z,-30,-18,n=20) for h,z in hb]),'rubber_grey')
HE=[(-365,0,-40),(-365,0,-40),(-365,0,0)]
with F.sub(LF):
    for z,e in zip(HZ,HE):
        F.add(11,hf_,[Tr(XH,0,z),Tr(XH,0,z)@Ry(180)],ex=[tuple(np.array(e)+(0,-30,0))]*2); F.add(12,pn,Tr(XH,YH,z),ex=tuple(np.array(e)+(0,-30,0)))
        at=[frame((XH+s*(GH+h),-T2-4,z+s*dz),(0,-1,0),(1,0,0)) for s in(1,-1) for h,dz in hb]; F.bolt_up(at,top=[9,8],ex=tuple(np.array(e)+(0,-50,0)),gap=1.6)
    F.add(64,S47,[Tr(XH,0,HZ[1]),Tr(XH,0,HZ[1])@Ry(180)],ex=[tuple(np.array(HE[1])+(20,60,0)),tuple(np.array(HE[1])+(-20,60,0))])
F.skip(10,'ASM',of=[11,12])
# ════════ нижняя опора ════════
bush=Part(diff(union(rev([(0,Z0-9.4),(17.5,Z0-9.4),(17.5,Z0-6.1),(13.9,Z0-6.1),(13.9,Z0),(8.2,Z0+20),(0,Z0+20)],40)),ball(20.4,(0,0,30+dz)),zc(20.4,0,0,Z0-12,30+dz,n=40)),'bronze')
opin=Part(union(tf(fast.rod(20,1.5,28.,c0=.8),Tr(0,0,-12)),tf(fast.rod(18,1.5,41.+HS,c0=1.2),Tr(0,0,-52-HS)),rev([(0,15.9),(9.9,15.9),(9.9,30+dz),*[(10*math.cos(a),30+dz+10*math.sin(a)) for a in np.radians(np.linspace(8,82,7))],(0,40+dz)],40)),'steel_bright')
plug=fast.tapped(union(hexp(30,11,-13.5),rev([(0,-2.6),(15.4,-2.6),(17,-1.6),(17,-.02),(0,-.02)],36),rev([(0,-20),(10,-20),(12.6,-17.5),(12.8,-13.4),(0,-13.4)],36)),[Tr(0,0,0)],18,1.5,15)
with F.sub(LF@Tr(XP,0,0)): F.add(4,bush,ex=(40,0,-95))
_c=pt(LF,(XP,0,30+dz)); _d=np.array((0,-.035,.9994)); _q=pL-_d*22; _q[1]-=.35       # опора самоустанавливается по шаровой головке: ось — от центра шара к середине втулки 67.068
PF_=frame(_c,_c-_q,(1,0,0))@Tr(0,0,-30-dz)
with F.sub(PF_): F.add(5,opin,ex=(40,0,-165)); F.add(6,F.P(6),Tr(0,0,.6),ex=(40,0,-250)); F.add(7,Part(plug,'steel_dark'),Tr(0,0,-45.6-HS),ex=(40,0,-300))
# ════════ верхняя ось: втулка, шпонка, рычаг, шайба, гайка ════════
# порт рычага: палец тяги цилиндра (рис. 78)
LV=np.array((XP-44.,pU[1]+79.1,2592.+DZD)); lv=pt(iLF,LV); la=math.degrees(math.atan2(lv[1],lv[0]-XP)); lr=math.hypot(lv[1],lv[0]-XP); lz=lv[2]-2146.1-K
def lever():
    hub=cyl(41,24.6,0,c=1.2); eye=mv(cyl(31,13,lz-6.5,c=1),lr); P=[(0,0,20),(25,0,21),(lr-24,0,lz),(lr,0,lz)]
    arm=loft([[(x,-w/2,z-t/2),(x,w/2,z-t/2),(x,w/2,z+t/2),(x,-w/2,z+t/2)] for x,w,z,t in((8,31,13,13),(17,30,15,14.5),(22.5,26,24.2,12.6),(lr-51,22,lz-2.2,13.5),(lr-45,20,lz,12),(lr-14,20,lz,12),(lr-4,23,lz,12))])
    s=diff(union(hub,arm,eye),cyl(20.15,60,-1,n=40),tf(cyl(12.6,40,lz-20,n=32),Tr(lr,0,0))); s=tf(s,Rz(la)); return diff(s,bx(-3.02,3.02,6,12.8,-1,40))      # шпоночный паз смотрит в +Y (как паз вала)
k6=fast.key(6,6,20); 
eyep=Part([(rev([(0,lz-21),(5.2,lz-21),(6.1,lz-20),(6.1,lz+15.5),(9,lz+15.5),(9,lz+18.5),(0,lz+18.5)],28)-tf(cyl(2.6,30,-15),frame((0,0,lz-18),(1,0,0))),'steel_bright')])
with F.sub(LF@Tr(XP,0,0)):
    F.add(66,Part(diff(rev([(0,2126.7),(21.5,2126.7),(21.5,2129.7),(15.6,2129.7),(15.6,2145.6),(15,2146.),(0,2146.)],40),cyl(20.3,60,2110)).translate((0,0,K)),'bronze'),ex=(0,0,85)); F.add(67,k6,Tr(0,0,2146.6+K)@frame((0,6.6,11.5),(0,1,0),(0,0,1)),ex=(0,0,135))
    L42=Part([(lever(),'forged')]); F.add(57,L42,Tr(0,0,2146.1+K),ex=(0,0,200)); wz=2146.1+K+24.6; F.add(56,F.P(56),Tr(0,0,wz),ex=(0,0,280)); F.add(55,F.P(55),Tr(0,0,wz+F.P(56).info['h']),ex=(0,0,325))
# ════════ буферы 43 ════════
buf=Part(diff(rev([(0,0),(15,0),(15,9),(13,15),(10,18),(0,18)],32),cyl(6.6,30,-1,n=16),cyl(13.6,30,6,n=24)),'rubber')
BA=[frame((E9+BF9[0],-T2,BF9[1]),(0,-1,0)),frame((E23-BF23[0][0],-T2,BF23[0][1]),(0,-1,0)),frame((E9+BF3[0],T2,BF3[1]),(0,1,0))]
with F.sub(LF):
    for T,f in zip(BA,(ex,ey,lambda x,y,z=0: ex(x,-y,z))):
        F.add(58,buf,T,ex=f(0,-25,0)); F.add(47,F.P(47),T@Tr(0,0,6),ex=f(0,-62,0)); F.add(49,F.P(49),T@Tr(0,0,6+F.P(47).info['h']),ex=f(0,-95,0))
    F.add(48,F.P(48),frame((E9+BF3[0],20.95,BF3[1]),(0,-1,0)),ex=ex(0,-45,0))
# ════════ направляющая ролика 38, уплотнитель проёма 53 ════════
# жёлоб и внутренняя кромка идут под углом BE к двери (как на чертеже): у переднего края жёлоб ближе к борту — ведомая створка складывается круче
GX=(-1645.+dR_,-825.+dF_); t_=1.5; BE=4.; WI=149.3; wi=lambda x: WI-math.tan(math.radians(BE))*(x-GX[0])      # линия гиба внутренней кромки
CH=Tr(XR,WR,0)@Rz(-BE); S0,S1=-22.,618.+dF_-dR_                             # ось жёлоба: x — вперёд вдоль хода ролика
cap2=lambda r,x0: rect2(S1-x0,2*r,0,((S1+x0)/2,0))+circ2(2*r,(S1,0),40)
gA=union(on('yz',ext(strip2([(17.75,-39),(17.75,-27.75),(60,-27.75)],t_,2.2),GX[1]-GX[0],GX[0])),ext(poly2([(GX[0],50),(GX[1],50),(GX[1],wi(GX[1])-6),(GX[0],WI-6)]),t_,-28.5),tf(on('yz',ext(strip2([(-9,-27.75),(0,-27.75),(0,-33.4)],t_,2.2),960,-60)),Tr(GX[0],WI,0)@Rz(-BE)))^bx(GX[0],GX[1],0,200,-60,0)
hat=diff(ext(cap2(18.75,S0),28.25,-28.5),ext(cap2(17.25,S0-60),26.75,-28.55)); hat=hat-tf(hull(bx(S0-1,S0+9,-30,30,-1.,1),bx(S0-1,S0-.9,-30,30,-9,1)),I())      # скос входного торца
fl38=ext(rect2(S1-S0-6,10,0,((S1+S0)/2,-23)),1.4,-27.02)-bx(248,270,-40,-18.8,-27.0,-20)      # полка приварки снаружи с вырезом посередине
wp=pt(inv(GF)@LF,(XP,0,2125.+K))[1]; XST=-1624.+dR_; WST=(WR-36.,WR+36.)
slot_=tf(ext(cap2(17.25,S0-20),6,-31),CH); gcut=[zc(52,XP,wp,-40,-20),ext(slot2(12,7,0,(GX[1]-17,66)),9,-32),*[zc(6.6,XST,w,-32,-24,n=16) for w in WST],bx(GX[0]-1,GX[0]+14,16,19.5,-29,-26.1)]; g38=tf(union(hat,fl38),CH); g38=asm(('Лист направляющей',cut(diff(gA,slot_)-g38,gcut),'zinc_white'),('Жёлоб',cut(g38,gcut),'zinc_white',(0,0,60)))
s53=bar('ПР-083',GX[1]-GX[0]-4,args=dict(tp=1.5,D=10.5,d=9)); s53=diff(s53.bodies[0][0],tf(cyl(29,60,-30),frame((GX[1]-2-XP,0,wp-17.),(0,1,0)))); EXG=np.array(EX23)+(225,0,735)
with F.sub(GF): 
    F.add(53,g38,ex=tuple(EXG)); F.add(70,Part(s53,'rubber'),frame((GX[1]-2,17.,-39.1),(0,1,0),(-1,0,0)),ex=tuple(EXG+(0,-25,-40)))
    # упор ролика 31 снизу направляющей: вырез под стакан оси открыт вперёд, дно выреза — крайнее заднее положение ролика (при ходе через мёртвую точку он отходит назад на 9,6)
    s31=diff(union(ext(poly2([(-1644+dR_,WR-54),(-1590+dR_,WR-54),(-1590+dR_,WR+54),(-1644+dR_,WR+54)],[9,9,9,9]),14.45,-43.),hull(ext(poly2([(-1644+dR_,WR-54),(-1590+dR_,WR-54),(-1590+dR_,WR+54),(-1644+dR_,WR+54)],[9,9,9,9]),.1,-43.),ext(poly2([(-1642+dR_,WR-52),(-1592+dR_,WR-52),(-1592+dR_,WR+52),(-1642+dR_,WR+52)],[7,7,7,7]),.1,-45.))),[ext(slot2(12,6.8,0,(XST,w)),40,-60) for w in WST],[ext(slot2(19,12.8,0,(XST,w)),5,-46) for w in WST],hull(zc(33,XR-10.4,WR-2.,-50,-20),zc(34,XR-10.,WR+5.5,-50,-20),bx(-1560+dR_,-1559+dR_,WR-19,WR+27,-50,-20)))
    eS=EX23+(250,0,440); F.add(46,Part(s31,'rubber_grey'),ex=tuple(eS)); 
    for w in WST:
        F.add(45,F.P(45),frame((XST,w,-41.),(0,0,-1)),ex=tuple(eS+(0,0,-60))); F.add(47,F.P(47),Tr(XST,w,-27.),ex=tuple(eS+(0,0,45))); F.add(48,F.P(48),Tr(XST,w,-27+F.P(47).info['h']),ex=tuple(eS+(0,0,75)))
# ════════ ролик с кронштейном (24–29, 34, 35) ════════
zn1=pl_+1.; zn0=zn1-13.; ze1=zn0-.05; ze0=ze1-26.; yb=bc[1]; xa,xb=XFL[0]-17,XFL[1]+17
arm=ext(poly2([(xa+4,-1.5),(xb,-1.5),(xb,T2+5),(xa+30,T2+6),(XR+12,yb+9),(XR-8,yb+11),(XR-11,yb-9),(XR+6,yb-13),(xa+4,T2-4)],[3,3,2,16,4,6,6,8,6]),5,Z1)
fl_=Y(poly2([(xa+4,Z1-54),(xb,Z1-54),(xb,Z1+5),(xa+4,Z1+5)],[8,8,.5,.5]),T2+.02,T2+5.); rb=hull(bx(sum(XFL)/2-2.5,sum(XFL)/2+2.5,T2+4,T2+6,Z1-23,Z1+1),bx(XR+8,XR+12,yb-6,yb-1,ze0+4,Z1+2))
k0=union(arm,fl_); kb=zc(29,XR,yb,ze0,ze1,c=1)-k0; rb=rb-k0.translate((0,0,-.02))-k0-kb; kc=[*[on('xz',ext(slot2(16,8.8,0,(x,Z1-35)),12,-T2-8)) for x in XFL],*[ext(slot2(10,6.6,90,(x,12)),12,Z1-2) for x in XFL],*tapc([Tr(XR,yb,ze1)],16,1.5,30)]; k26=asm(('Кронштейн',cut(k0,kc),'steel_dark'),('Втулка резьбовая',cut(kb,kc),'steel_dark',(0,0,40)),('Косынка',cut(rb,kc),'steel_dark',(0,40,0)))
ax_=union(tf(fast.rod(16,1.5,zn1-ze0+1,c0=1),Tr(0,0,ze0)),rev([(0,zn1+.9),(8,zn1+.9),(8,bc[2]-5.6),(6.6,bc[2]-5.6),(6.6,bc[2]-4.55),(4.99,bc[2]-4.55),(4.99,bc[2]+5.2),(4.3,bc[2]+5.8),(0,bc[2]+5.8)],32),cyl(12.6,1.,bc[2]+4.55))-bx(-5,5,-.8,.8,ze0-1,ze0+2.5)
br=ball_bearing(10,30,9,shield='metal',sides=2)
with F.sub(LF):
    e=lambda x=0,y=0,z=0: ey(-90+x,315+y,z); F.add(41,k26,ex=e()); F.add(42,F.P(42),Tr(XR,yb,zn0),ex=e(0,0,45)); F.add(43,Part(ax_,'steel_bright'),Tr(XR,yb,0),ex=e(0,0,95)); F.add(44,br,Tr(XR,yb,bc[2]-4.5),ex=e(0,0,150))
    F.bolt_up([frame((x,T2+5,Z1-35),(0,1,0)) for x in XFL],top=[39,40],ex=e(0,8,0)); F.bolt_up([Tr(x,12,Z1+5) for x in XFL],top=[47,50,49],ex=e(0,0,14))
F.skip(2,'ASM',of=[3,41,42]); F.skip(3,'ASM',of=[43,44])
# ════════ фиксатор 17 и упор 16 ════════
zt0,zt1=Z0+29.2,Z0+88.
plt=Y(poly2([(-10,zt0+4),(30,zt0+14),(66,zt0+30),(66,zt1+4),(-10,zt1+4)],[6,12,8,8,6]),17.2,20.95); body=union(zc(21,0,0,zt0,zt1,c=1),bx(-9,16,4,18,zt0+14,zt1-6))-plt
bcut=[zc(10.3,0,0,zt0-1,zt0+6,n=24),zc(15.2,0,0,zt0+5,zt1+1,n=32),*tapc([Tr(0,0,zt1)],16,1.5,12),*tapc([frame((52,20.95,Z0+76.),(0,1,0)),frame((16,20.95,Z0+76.),(0,1,0))],8,1.25,20)]; body=asm(('Корпус',cut(body,bcut),'steel_dark'),('Пластина крепления',cut(plt,bcut),'steel_dark',(0,30,0)))
pin26=Part(union(rev([(0,4.5),(2.6,4.9),(4.3,6.4),(5,9),(5,zt0+6),(7.3,zt0+6),(7.3,zt0+11),(3.6,zt0+11.4),(3.6,zt1-17),(0,zt1-17)],28)),'steel_bright'); plg=Part(diff(tf(fast.rod(16,1.5,10.,c0=1,c1=1),Tr(0,0,zt1-10.)),cyl(7.6,7,zt1-10.5),bx(-9,9,-.9,.9,zt1-2.5,zt1+1)),'zinc')
spr27=spring(13.4,1.5,(zt1-10.05)-(zt0+11.05),6)
kx=Tr(XF,0,0)
with F.sub(LF):
    e=lambda y=0,z=0: ey(-250,60+y,z); F.add(28,body,kx,ex=e()); F.add(26,pin26,kx,ex=e(0,0)); F.add(27,spr27,kx@Tr(0,0,zt0+11.05),ex=e(0,0)); F.add(29,plg,kx,ex=e(0,0))
    F.add(30,F.P(30),[frame((E23-h,T2,z),(0,1,0)) for h,z in hsf],ex=ey(-250,110,0))
F.skip(25,'ASM',of=[26,27,28,29])
c16=(UPX[0][:3,3]+UPX[1][:3,3])/2; T16=frame(c16,UPX[0][:3,2],(1,0,0)); xl=pt(inv(T16)@LF,(XF,0,8.)); yl=xl[1]
sy=1. if pt(T16,(0,1,0))[1]>pt(T16,(0,0,0))[1] else -1.; YI=60.; RB=lambda q,r=7.: rect2(126-2*q,14+YI-2*q,r,(0,sy*(YI-14)/2))      # 74 поперёк (чертёж): наружный край прежний, внутренний нависает над кромкой нижней ступени
# путь подпружиненного штыря, когда створки складываются (ролик идёт по жёлобу 38 под углом 4°): по нему сделан жёлоб упора, открытый к переднему торцу, как на чертеже
def pin_path(ths):
    H=np.array((XH,YH)); r=np.array((bc[0],bc[1])); d=r-H; L=np.hypot(*d); a0=a=math.atan2(d[1],d[0]); tb=math.tan(math.radians(4.)); o=[]
    for th in ths:
        t=math.radians(th); h=np.array((XP+(XH-XP)*math.cos(t)+YH*math.sin(t),-(XH-XP)*math.sin(t)+YH*math.cos(t))); f=lambda a: h[1]+L*math.sin(a)-r[1]+tb*(h[0]+L*math.cos(a)-r[0])
        for _ in range(40): a-=np.clip(f(a)/((f(a+1e-5)-f(a-1e-5))/2e-5),-.1,.1)
        c,s_=math.cos(a-a0),math.sin(a-a0); v=np.array((XF,0.))-H; o.append(h+(c*v[0]-s_*v[1],s_*v[0]+c*v[1]))
    return [tuple(pt(inv(T16)@LF,(p[0],p[1],8.))[:2]) for p in o]
PP_=pin_path(np.arange(0,48,3.)); chan=lambda d: union2(*[CrossSection.batch_hull([circ2(d,a),circ2(d,b)]) for a,b in zip(PP_[:-1],PP_[1:])])
# впадина по чертежу: бортик ≈15 мм у заднего торца, к переднему сужается в выход штыря; карман у наружного края — запертое положение штыря (между гнёздами винтов); дно идёт параллельно пути штыря, под ним снизу подушка
pan=poly2([(-48,9.5*sy),(12,9.5*sy),(14.5,-6.4*sy),(31,-6.4*sy),(33,10.5*sy),(66,27.5*sy),(66,40.8*sy),(43,47*sy),(-48,47*sy)][::int(sy)],[7,3,5,5,3,1,1,8,7])+chan(12.6)
flo=tf(box(400,400,40,(0,0,0),'ccl'),frame((0,yl,3.7),(0,.057*sy,1))); s16=union(hull(ext(RB(0),.01),ext(RB(0),6),ext(RB(4,6.),11,0)),hull(ext(rect2(112,34,7,(0,40*sy)),1,-.5),ext(rect2(108,30,5,(0,40*sy)),1,-2.6)))
s16=diff(s16,contour_body(pan,[(0,-9),(0,9.8),(1.3,11.2)])^flo,[ext(slot2(12,6.8,0,(x,0)),30,-5) for x in(-46,46)],[ext(slot2(14.4,12.6,0,(x,0)),10,7.2) for x in(-46,46)])
with F.sub(T16): F.add(24,Part(s16,'alu_cast'),ex=tuple(EX23+(-200,0,-160))); F.add(72,F.P(72),[Tr(x,0,7.2) for x in(-46,46)],ex=tuple(EX23+(-200,0,-105)))
# ════════ аварийная ручка 13 с наконечниками 12 ════════
hx=E9+hx9; 
YO=T2; R_=[(hx,YO+10,YHAN[0]+2),(hx,YO+17,YHAN[0]+20),(hx,YO+46,YHAN[0]+72),(hx,YO+46,YHAN[1]-72),(hx,YO+17,YHAN[1]-20),(hx,YO+10,YHAN[1]-2)]
h13=pipe(R_,15,0,r=22,n=20); hg=[torus(15.6,1.2,0,n=20,m=6).translate((hx,YO+46,z)) for z in np.linspace(YHAN[0]+95,YHAN[1]-95,14)]
def mk_tip():
    s=union(ext(rect2(64,23,9),6.5),hull(ext(rect2(26,21.5,8,(12,0)),.5,6),tf(cyl(21.5,10,0,c=2),mul(Tr(22,0,15),Ry(62))))); s=s^bx(-40,80,-20,20,0,60); s=diff(s,[cyl(6.8,30,-1,n=20).translate((x,0,0)) for x in(-15,15)],[cyl(6.8,3.0,3.55,d2=12.6,n=20).translate((x,0,0)) for x in(-15,15)],[cyl(12.8,40,6.5,n=20).translate((x,0,0)) for x in(-15,15)]); return s
tip0=mk_tip(); TT=[frame((hx,T2,YHAN[0]),(0,1,0),(0,0,1)),frame((hx,T2,YHAN[1]),(0,1,0),(0,0,-1))]
h13L=union(h13,hg); tipc=diff(tip0,tf(h13,inv(TT[0]))); h13f=diff(h13L,[tf(union([cyl(13.2,40,-1,n=20).translate((x,0,0)) for x in(-15,15)]),T) for T in TT])
with F.sub(LF):
    F.add(20,Part(tipc,'plastic_black'),TT,ex=[ex(0,310,-55),ex(0,310,55)]); F.add(21,Part(h13f,'plastic_red'),ex=ex(0,310,0)); F.add(22,F.P(22),[T@Tr(x,0,6.5) for T in TT for x in(-15,15)],ex=[ex(0,355,-55)]*2+[ex(0,355,55)]*2)
# ════════ поручень 19, кронштейны 20 ════════
D19=28.; hs_=52.; P0,P1=[np.array((E23-h,T2,z)) for h,z in HR]; tdir=unit(P1-P0); ydir=np.array((0,1.,0))
def brk():
    """кронштейн: лапа вдоль X на двух винтах М6, стойка и стакан под трубу; z=0 — опора, труба вдоль +Y на высоте hs_"""
    s=union(ext(slot2(92,26),6),hull(ext(slot2(52,22),1,5.5),ext(slot2(30,20),1,20)),hull(ext(circ2(22,n=32),1,18),tf(cyl(24,20,-10),frame((0,0,hs_),(0,1,0))))); cup=tf(cyl(D19+8,24,-6,c=1.5),frame((0,0,hs_),(0,1,0))); s=union(s,cup); s=diff(s,tf(cyl(D19+.1,40,0),frame((0,0,hs_),(0,1,0))),[cyl(6.8,30,-1,n=20).translate((x,0,0)) for x in(-32,32)],[cyl(13,40,6,n=24).translate((x,0,0)) for x in(-32,32)],tf(cyl(3.4,30,0,n=10),frame((0,10,hs_+D19/2+8),(0,0,-1))@Tr(0,0,-1)@Tr(0,0,0))); return s
b20=Part(diff(brk(),cyl(4.3,20,hs_+D19/2-4,n=12).translate((0,10,0))),'alu_cast');
def tb(P,d): y_=np.asarray(d); z_=np.array((0,1.,0)); return frame(P,z_,np.cross(y_,z_))
TB=[tb(P0,tdir),tb(P1,-tdir)]; LL=float(np.linalg.norm(P1-P0)); tb19=Part(diff(tube(D19,D19-4,LL-.4,.2),[tf(cyl(3.4,12,D19/2-8,n=10),mul(Tr(0,0,z),Rx(-90))) for z in(10,LL-10)]),'chrome')
T19=np.column_stack([np.r_[np.cross((0,1.,0),tdir),0],[0,1,0,0],np.r_[tdir,0],np.r_[P0+ydir*hs_,1]])
with F.sub(LF):
    e0=np.array((-440.,80,0)); q=lambda v: tuple(EX23+e0+v); F.add(31,tb19,T19,ex=q(0)); F.add(32,b20,TB,ex=[q(-tdir*38),q(tdir*38)]); F.add(34,F.P(34),[T@Tr(x,0,6) for T in TB for x in(-32,32)],ex=[q(-tdir*38+(0,45,0))]*2+[q(tdir*38+(0,45,0))]*2); F.add(33,sc,[T@Tr(0,10,hs_+D19/2+4.0) for T in TB],ex=[q(-tdir*38+(0,40,0)),q(tdir*38+(0,40,0))])
# ════════ кожух 37, штапик 52, кант 51 ════════
cl=[b for u,_,b in placed(74,[22])] ; YB=-900.; ZB=2489.+DZD; CX=(-1648.+dR_,-818.5+dF_); YD=-5.5; RB=35.; YE=lambda x: -997.9+YD-math.tan(math.radians(BE))*(x-CX[0])*.9916      # передняя кромка дна — вдоль внутренней кромки направляющей
def ceil(y,x=-1235.):
    b=cl[0]^box(6,1,400,(x,y,2650),'ccl') if cl else None; return b.bounding_box()[2] if b is not None and not b.is_empty() else 2719+.225*(y-YB)
zc0,zc1=min(ceil(YB,x) for x in(CX[0]+8,-1210,CX[1]-11)),min(ceil(YB+22,x) for x in(CX[0]+8,-1210,CX[1]-11)); sa=math.degrees(math.atan2(zc1-zc0,22.))
def yz(cs,x0,x1): return on('yz',ext(cs,x1-x0,x0))
KN=(-1018.+YD,2583.+DZD)                                                   # ось кнопки экстренного открывания (рис. 78)
pr=strip2(fillet2([(-985.,ZB+.6),(YB-.6,ZB+.6),(YB-.6,zc0-1.2),(YB+22,zc1-1.2)],[0,RB-.6,2.4,0]),1.2,0); c37=union(yz(pr,CX[0]+1.25,CX[1]-1.25),ext(poly2([(CX[0],-980.),(CX[0],YE(CX[0])),(CX[1],YE(CX[1])),(CX[1],-980.)]),1.2,ZB),ext(poly2([(CX[0],YE(CX[0])),(CX[1],YE(CX[1])),(CX[1],YE(CX[1])+1.2),(CX[0],YE(CX[0])+1.2)]),14,ZB))
zy=[(y,min(ceil(y,x) for x in(CX[0]+3,-1210,CX[1]-3))-2.2) for y in(-925.,-950.,-972.,-988.)]      # верх торцов — по внутренней панели крыши
wall=poly2([(YB-.6,ZB+.3),(YB-.6,zc0-1.5),*zy,(-1003,zy[-1][1]-18),(-1015,min(2672,zy[-1][1]-40)),(-1036,2652),(-1046,2636),(-1046+YD,2562+DZD),(-997.9+YD,2562+DZD),(-997.9+YD,ZB+.3)],[RB-.4,1,0,0,0,0,3,14,14,10,3,1,.5]); wall1=wall+poly2([(YE(CX[1]),ZB+.3),(-985.,ZB+.3),(-985.,ZB+14.),(YE(CX[1]),ZB+14.)]); nt=circ2(32,KN)+rect2(60,32,0,(KN[0]-30,KN[1]))
w37=[yz(wall-nt,CX[0],CX[0]+1.2),yz(wall1-nt,CX[1]-1.2,CX[1])]; rim_=lambda w: (w-nt)-(w-nt).offset(-1.2,JoinType.Miter); w37=[union(w37[0],yz(rim_(wall),CX[0],CX[0]+7)),union(w37[1],yz(rim_(wall1),CX[1]-7,CX[1]))]
w37[1]=w37[1]-bx(CX[1]-9,CX[1]-1.25,-1066,-1026,2524,2566)      # отбортовка торца прервана против рычага двери (он подходит сюда при открытой двери)
PL=(XH,-969.); HTB=(DR[0]+68.,-950.5); ccut=[tf(cyl(36,16,-8,n=36),(port(43,'втулки трубок')[2] if 'втулки трубок' in ports(43) and abs(port(43,'втулки трубок')[2][0,2])>.9 else frame((-1607.5,-981.,2460.),(1,0,0),(0,0,1)))),ext(rect2(180,42,8,PL),20,ZB-6),*[box(26,6,9,(x,YE(x),ZB+10),'ccl') for x in(CX[0]+148,-1290,CX[1]-141)],tf(ext(poly2([(-1000,zc0-38),(-870,zc0-8.),(-870,2790),(-1000,2790)]),44),np.array([[0,0,1,-1678.],[1,0,0,0],[0,1,0,0],[0,0,0,1]],float))]; XS0=-1632.+dR_; X52=np.linspace(-1612.+dR_,-852.+dF_,4)
TS=frame((XS0,YB+11,(zc0+zc1)/2-1.85),(0,math.sin(math.radians(sa)),-math.cos(math.radians(sa))),(1,0,0)); LS=CX[1]-XS0
ccut+=[tf(cyl(3.4,8,-4,n=10),TS@Tr(x-XS0,0,0)) for x in X52]; c37=cut(c37,ccut+w37); c37=asm(('Лист кожуха',c37,PI),('Стенка торцевая',[cut(w,ccut) for w in w37],PI,lambda c: (np.sign(c[0]+1210)*80,0,0)))
s52=poly2([(-10,0),(10,0),(10,3),(8.2,6.2),(4.6,6.2),(4.6,4.9),(6.,4.9),(6.,2.),(-6.,2.),(-6.,4.9),(-4.6,4.9),(-4.6,6.2),(-8.2,6.2),(-10,3)],[.6,.6,2,1.2,.3,0,.3,.3,.3,.3,0,.3,1.2,2]); b52=diff(on('yz',ext(s52,LS)),[cyl(4.2,9,-3,n=12).translate((x-XS0,0,0)) for x in X52])
s51=poly2([(-9,6.3),(9,6.3),(7.6,8.4),(-7.6,8.4)],[.4,.4,1.4,1.4])+rect2(5.2,2.2,0,(0,5.4))+poly2([(-2.6,4.7),(-5.6,4.75),(-4.4,3.6),(-2.2,3.3),(2.2,3.3),(4.4,3.6),(5.6,4.75),(2.6,4.7)],[0,.3,.5,.5,.5,.5,.3,0]); b51=diff(on('yz',ext(s51,LS)),[cyl(8.2,2.6,2.,n=16).translate((x-XS0,0,0)) for x in X52])
eC=EX23+(83,0,860)
F.add(52,c37,ex=tuple(eC)); F.add(69,Part(b52,'plastic_grey'),TS,ex=tuple(eC+(-60,120,60))); F.add(68,Part(b51,'rubber'),TS,ex=tuple(eC+(-60,120,32))); F.add(33,sc,[TS@Tr(x-XS0,0,2.02) for x in X52],ex=tuple(eC+(-60,120,2)))
# ════════ порты ════════
F.port('механизм',[LF@Tr(lv[0],lv[1],lv[2]),LF@Tr(XP,0,2160.+K)],'0 — середина глаза рычага механизма (Ø12,3, толщина 14, +Z вверх) в закрытом положении двери; 1 — ось поворота ведущей створки; открывание — поворот на −80…−90° вокруг оси (стык створок уходит в салон), глаз рычага идёт вперёд, шток выдвигается',d=12.3,h=14.,R=lr)
F.port('поручень',[LF@T for T in TB],'опоры поручня на ведомой створке, +Z в салон',D=D19); F.port('плафон подножки',frame((PL[0],PL[1],ZB),(0,0,-1),(1,0,0)),'проём под плафон освещения подножки в днище кожуха ролика, +Z вниз',w=180.,h=42.,r=8.)
F.port('габарит',LF@frame(((E9+W+E23-W)/2,-T2,(Z0+Z1)/2),(0,-1,0),(1,0,0)),'середина наружной поверхности закрытой двери, +Z наружу; петли выступают на 17, буферы на 18',w=E9+W-E23+W,h=Z1-Z0,t=2*T2)
F.port('кожух винты',[TS@Tr(x-XS0,0,2.02) for x in X52],'винты 4×18 верхнего края кожуха в панель крыши рис. 74, +Z — к головке',d=4,L=18); F.port('кожух втулка трубки',frame((-1609.,-981.,2460.),(1,0,0),(0,0,1)),'отверстие Ø36 в задней торцевой стенке кожуха под втулку трубки к пневмораспределителю (рис. 43 поз. 44), +Z вверх; штуцер распределителя — порт 78 «распределитель вход»',d=36)
F.port('кожух',[frame((x,KN[0],KN[1]),(s,0,0),(0,0,1)) for x,s in((CX[0],-1),(CX[1],1))],'вырезы Ø32 в торцах кожуха: задний — под кнопку экстренного открывания, передний — под провода; внутри кожуха Y −1050…−901, Z 2507…2700 (до |Y|=1000 — от Z 2435)',D=32.,box=(CX[0],CX[1],-994.+YD,YB,ZB,2700.))
F.notes+=['Рис. 77: размеры створок сняты с фотографии правого борта (photo_right, ±12 мм): ширина 353 мм, Z 512…2420, между створками 54 мм, щели до кромок проёма 23 и 24 мм, окно по резинке 285 × 908 мм (Z 1443…2351), филёнки Z 1190…1338 и 604…1117; петли и ось петель окрашены в цвет кузова; полос на двери нет',
 'Рис. 77: створки поставлены параллельно оси поворота, заданной портами рис. 67 (наклон 2,5°), толщина 44 мм; филёнки под окном — по фото и чертежу',
 'Рис. 77: у задней стойки уплотнитель поз. 10 показан поджатым: губа прижата к кожуху проёма и отогнута наружу; профиль тот же, что у двух других',
 'Рис. 77: буферы поз. 43 — по одному в верхних наружных углах створок (фото); место третьего на чертеже не показано, снаружи на фотографии его нет — принято на внутренней стороне ведущей створки (при открывании упирается в боковину подиума), его гайка поз. 33 — за панелью',
 'Рис. 77: средняя петля стоит в пределах неглубокой (3 мм) выштамповки наружной панели — прокладки поз. 47 заполняют её',
 'Рис. 77: жёлоб направляющей поз. 38 и передняя кромка дна кожуха поз. 37 скошены к двери на 4° (на чертеже ≈6°; больше не даёт ось ведущей створки); крепёж направляющей к поясу 66 рис. 67 в каталоге не указан',
 'Рис. 77: упор поз. 16 — 126×74 мм по чертежу: наружная часть на усилителе порога, внутренняя нависает над кромкой нижней ступени (зазор ≈5 мм); впадина ≈108×37 мм с бортиком вокруг, как на чертеже, к переднему торцу сужается в выход штыря фиксатора; весь путь штыря лежит внутри неё; винты поз. 55 — в бортике, оба на наружной части, где под упором есть металл',
 'Рис. 77: ход проверен на телах через 2° (0…90° ведущей створки) вместе с приводом рис. 78: врезаний в кузов, пол, подножку и поручни нет; язык верхних уплотнителей у концов срезан, внутренняя полка направляющей поз. 38 опущена на 6 мм',
 'Рис. 77: профилей поз. 8 три — на верхних уплотнителях обеих створок и на нижнем ведущей; нижний уплотнитель поз. 15 прижат винтами напрямую, рядом с фиксатором',
 'Рис. 77: каждая пара планок поз. 11 и 54 стоит встык по высоте; винты поз. 21: 48 — планки, 12 — горизонтальные уплотнители, 4 — штапик кожуха, 2 — поручень',
 'Рис. 77: резина доведена до соседей там, где у закрытой двери оставался просвет: губа нижнего уплотнителя у опоры поднята до её скруглённой пластины, конец губы у верхнего заднего угла достаёт до кожуха проёма, фартук верхнего уплотнителя — до края ведущей створки; на чертеже эти концы не видны — допущение']
F.view=dict(dir='-127,34',ex=1.0)
F.save()
