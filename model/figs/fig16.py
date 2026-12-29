"""Рис. 16 — выпуск газов: приёмная труба с металлорукавом, соединительный патрубок, два глушителя, две выхлопные трубы, подвески на ремнях, щиток.
Оси машины. От турбины (рис. 6, справа сзади двигателя) труба идёт назад и вниз, за коробкой передач под карданом поперёк влево, раздваивается коробом, дальше два глушителя вдоль левого лонжерона
и две трубы наискось назад-влево под задней частью бака к концам TAIL под юбкой. Ремни подвески висят на проушинах рамы (порт 59 «глушитель») и кронштейне 66.051."""
import sys,os; sys.path.insert(0,os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from registry import *; import core
from hyd import bellows_hose; from layout import *; from sdf import *
F=Fig(16); D0=57.; DI=53.; R0=D0/2                                               # труба Ø57×2 под металлорукав Ду60
MF=port(59,'глушитель'); BH=port(66,'глушитель кронштейн')                        # проушины рамы (две пары спереди, пара сзади) и кронштейн у концов труб
ZM=625.; YM=(410.,625.); XF_=-973.; XR_=-1675.                                    # ось глушителей, плоскости стыков спереди и сзади (703 мм, Ø180: длина к диаметру 3,9, как на чертеже)
XB1=MF[0][0,3]; XB2=MF[4][0,3]                                                   # станции кронштейнов 11 и 18
rp=round_path; J0=lambda x,y,s: frame((x,y,ZM),(s,0,0),(0,s,0))                    # рамка стыка
def tubep(P): return pipe(P,D0,DI,r=0)
def core_(P): return pipe(P,DI,0,r=0)
# ═════ фланцевое соединение: z=0 — плоскость ответного фланца, +z — к трубе с накидным фланцем ═════
RB=50.8; AN=np.radians((90,210,330)); BT=[Tr(RB*math.cos(a),RB*math.sin(a),0) for a in AN]
tri=CrossSection.batch_hull([circ2(27,(RB*math.cos(a),RB*math.sin(a))) for a in AN]+[circ2(90)]); ZJ=4.6; TFL=10.
gasket_=Part(union(tube(80,61,1.4,.1),tube(74,66,1.6,.02)),'gasket')
sleeve=Part(rev([(28.55,1.65),(40.3,1.65),(40.3,7.8),(36.6,8.6),(36.6,20),(35.2,21.5),(36.6,23),(35.2,24.5),(36.6,26),(36.6,27.5),(33.5,30),(28.55,30)]),'steel')   # втулка: бурт под фланец, кольцевые канавки
flange=Part(drill(diff(union(ext(tri,TFL,ZJ),rev([(37.4,ZJ+TFL-1),(40.4,ZJ+TFL-1),(39.8,ZJ+TFL+5),(37.4,ZJ+TFL+5)])),cyl(74.4,60,-5),cyl(81.6,3.9,ZJ-.1)),BT,11),'steel_dark')
CF=drill(ext(tri,10,-10)-cyl(DI,60,-30),BT,11)                                   # ответный фланец, приварен к глушителю или патрубку
def joint(T,ex):
    """прокладка 16, втулка 27, накидной фланец 26, болты 2, шайбы 3, гайки 4; вынос — вдоль трубы"""
    n=T[:3,2]; e=np.asarray(ex,float); F.add(17,gasket_,T,ex=e+n*28); F.add(28,sleeve,T,ex=e+n*50); F.add(27,flange,T,ex=e+n*88)
    F.bolt_up([T@b@Tr(0,0,ZJ+TFL+.02) for b in BT],0,top=[3],ex=e+n*92); F.bolt_up([T@b@Tr(0,0,-10.02)@Rx(180) for b in BT],0,top=[4,5],ex=e-n*2)
# ═════ 1 приёмная труба, 2 металлорукав, прокладка 25, болты 28 ═════
O=port(6,'выход ткр')[0]; OB=port(6,'выход ткр болты'); o=O[:3,3]; n=O[:3,2]
CK=np.array((-572.,YM[0],ZM)); JP=np.array((-528.,232.,ZM-16)); dJ=unit(CK-JP); JA=frame(JP,-dJ,(0,0,1))           # излом патрубка 10 и стык перед ним: труба подходит поперёк машины
QA=np.array((-139.,-311.,850.)); pa=rp([o+n*1.6,o+n*100,(-55.,-334.,944.),QA],[0,105,260,0]); d1=unit(pa[-1]-pa[-2]); s0=QA-d1*30; HE=JP-dJ*62          # жёсткая часть: фланец, колено, спуск за двигателем справа
hp=rp([s0,s0+d1*70,(-405.,-285.,588.),(-545.,-225.,540.),(-548.,20.,538.),HE-dJ*62,HE],[0,170,140,150,150,60,0])
def intake():
    sq=[(x,y,0) for x in(31,-31) for y in(31,-31)]; fl=drill(diff(union(ext(rect2(88,88,10),12,1.5),ext(circ2(68),5,13.4)),cyl(D0+.1,40,-5)),sq,11)
    a=tubep(pa)-tf(cyl(90,20,-18.4),O); return asm(('Труба',a,'steel'),('Фланец',tf(fl,O),'steel',tuple(n*-45)),('Патрубок стыка',tubep([HE-dJ*28,JP-dJ*2]),'steel',tuple(dJ*60)))
F.add(1,intake(),ex=(330,-160,60))
def smooth_(P,h=9.,k=60):
    """плавная ось металлорукава: равномерный шаг и сглаживание, прямые концы по 60 мм сохраняются"""
    s=np.r_[0,np.cumsum(np.linalg.norm(np.diff(P,axis=0),axis=1))]; t=np.linspace(0,s[-1],int(s[-1]/h)+1); Q=np.stack([np.interp(t,s,P[:,i]) for i in range(3)],1); w=np.clip((np.minimum(t,s[-1]-t)-55)/40,0,1)[:,None]*.5
    for _ in range(k): Q[1:-1]+=w[1:-1]*((Q[:-2]+Q[2:])/2-Q[1:-1])
    return Q
hp=smooth_(hp); hs=bellows_hose(hp,D=76,d=57.3,pitch=9.5,cuff=(40,40),mat='steel_bright',tmax=16000); cl=lambda p,q: tf(union(tube(69,65.45,18,4,c=.8),tube(72,65.45,4,11,c=1.)),frame(p,q-p))      # обжимная обойма на манжете
F.add(2,asm(('Рукав гофрированный',Part(hs.bodies,low=hs.low,proxy=hs.proxy)),('Обойма',[cl(hp[0],hp[1]),cl(hp[-1],hp[-2])],'steel',lambda c:tuple((hp[0]-hp[3] if c[2]>700 else hp[-1]-hp[-4])*2.))),ex=(330,-160,60))
HOSE_L=hs.info['L']
g25=ext(rect2(88,88,9)-circ2(56),1.4)
for x in(31,-31):
    for y in(31,-31): g25=g25-cyl(11,9,-3).translate((x,y,0))
F.add(26,Part(g25,'gasket'),O@Tr(0,0,.05),ex=(330,-160,60)-n*70); F.bolt_up([t@Tr(0,0,13.52) for t in OB],0,top=[(29,fast.bolt(10,25,1.5,b=20,mat='steel_dark'))],ex=(330,-160,60)+n*62)
joint(JA,(130,-60,30))
# ═════ 10 патрубок соединительный: труба со ступенькой к левому глушителю, короб к наружному ═════
XK=-668.; ZK=ZM+12.; HK=44.                                                       # короб: проходит НАД передней рессорой и под лонжероном, поэтому над рессорой он низкий, а у наружной трубы — во всю высоту
def conn():
    a=rp([JP+dJ*3.05,CK,(XF_+2,YM[0],ZM)],[0,85,0]); y1=YM[1]
    def c(t):
        w=58-2*t; sl=lambda y,h,z: box(w,2,h-2*t,at=(XK,y,z),a='ccc'); return union(hull(sl(YM[0]+13+t,HK,ZK),sl(562,HK,ZK)),hull(sl(561,HK,ZK),cyl(2*(28-t),60-2*t,ZM-30+t).translate((XK,y1+1,0)),cyl(14-t,60-2*t,ZM-30+t).translate((XK+21,y1+13,0))))
    out=[(XK-6,y1,ZM),(XF_+2,y1,ZM)]; hole=union(c(2.),core_(a),core_([(XK-14,y1,ZM),(XF_,y1,ZM)])); ta,to=tubep(a),tubep(out); ka,ko=union(ta,core_(a)),union(to,core_(out))
    K=frame(JP+dJ*11.8,dJ,(0,0,1)); weld=tf(torus(60,4,0),K)-ka-tf(CF,JA)
    return asm(('Труба внутренняя',union(diff(ta,c(2.)),weld),'steel'),('Короб',diff(c(0),[hole,ka,ko]),'steel',(0,60,-70)),('Труба наружная',diff(to,c(2.)),'steel',(-120,60,-70)),('Фланец',tf(CF-cyl(D0+.1,40,-43)-cyl(DI,60,-30),JA),'steel_dark',tuple(-dJ*50)))
F.add(11,conn())
# ═════ 17 глушители ═════
LM=XF_-XR_; RM=90.; nk=46.; ROT=30.                                               # ROT — поворот передних фланцев глушителей: ухо отведено от тормозного крана рис. 47
def muffler():
    """z от переднего стыка к заднему: фланцы, донья с закаткой, корпус с поясами, перфорированные трубы и перегородки внутри"""
    b0,b1=nk,LM-nk; sh=[(RM,b0+8)]
    for q in(.16,.30,.64,.78): z=b0+q*(b1-b0); sh+=[(RM,z-8),(RM+2.6,z-5.5),(RM+2.6,z-1.5),(RM+.4,z),(RM+2.6,z+1.5),(RM+2.6,z+5.5),(RM,z+8)]
    body=rev_sheet(sh+[(RM,b1-8)],1.6); end=lambda z,s: rev_sheet([(R0+2.4,z-s*7),(R0+2.4,z),(60,z+s*3),(78,z+s*6),(RM-3,z-s*1),(RM+1.75,z-s*1),(RM+1.75,z+s*14)],1.8)
    perf=lambda z0,L,za,zb: tube(D0,DI,L,z0)-union([tf(cyl(6,80,-40),Tr(0,0,z)@Rz(a)@Ry(90)) for z in np.arange(za,zb,19) for a in(0,60,120)])
    fl=lambda z: drill(ext(tri.mirror((0,1)),10,z)-cyl(DI,60,z-20),[Rx(180)@b for b in BT],11); w=lambda z: tf(torus(60,4,0),Tr(0,0,z))-cyl(DI,40,z-20)
    hol=union([cyl(28,LM).translate((58*math.cos(a),58*math.sin(a),0)) for a in np.radians((30,150,270))]); baf=[cyl(2*RM-3.6,1.5,z)-hol-(cyl(D0+.3,LM) if k!=1 else cyl(1,1)) for k,z in enumerate((208.,LM/2,LM-209.5))]
    f0,f1=[fl(z)-cyl(D0+.1,LM+40,-20) for z in(0,LM-10)]; f0=tf(f0,Rz(-ROT))
    px=union(cyl(2*RM+7,LM-92,46),tf(fl(0),Rz(-ROT)),fl(LM-10),cyl(D0,LM))-cyl(DI,LM+2,-1); return asm(('Корпус',body,'steel'),('Донышко переднее',end(b0,1),'steel',(0,0,-90)),('Донышко заднее',end(b1,-1),'steel',(0,0,90)),
        ('Труба перфорированная передняя',union(perf(1,224,96,200),w(11.6)-tube(200,10,10.05,0)),'steel',(0,0,-330)),('Труба перфорированная задняя',union(perf(LM-225,224,LM-198,LM-94),w(LM-11.6)-tube(200,10,10.05,LM-10.05)),'steel',(0,0,330)),
        ('Фланец передний',f0,'steel',(0,0,-390)),('Фланец задний',f1,'steel',(0,0,390)),*[(f'Перегородка',b,'steel_dark',(0,190,(k-1)*150.)) for k,b in enumerate(baf)],low=[(px,'steel')],proxy=px)
MU=muffler(); EM=np.array((-330.,0,0)); ER=np.array((-640.,0,60.))
for y in YM: F.add(18,MU,frame((XF_,y,ZM),(-1,0,0),(0,1,0)),ex=EM); joint(J0(XF_,y,1)@Rz(ROT),(0,0,0))
# ═════ 19, 20 выхлопные трубы с проушинами под ремни ═════
TL=np.array(TAIL); TG=.70; SL=.02                                               # концы труб; наклон в плане dX/dY; уклон к концу по Z на 1 мм Y
def tail(y,E_,T):
    """от фланца вниз под уровень бака, вдоль лонжерона и наискось назад-влево; T — рамка кронштейна кузова (+Z в салон, y — вниз вдоль ремня): в той же плоскости проушина"""
    e=TL[E_]; d=unit((-TG,1.,-SL)); K=e-d*((e[1]-y)/d[1]); q=rp([(XR_-2,y,ZM),(-1782.,y,ZM),(-1934.,y,K[2]+2),K,e],[0,80,80,190,0]); T0=T@Tr(0,0,.3)
    lug=diff(tf(ext(poly2([(-18,50),(-12,44),(12,44),(18,50),(18,78),(4,114),(-48,114),(-18,78)],2),4,-4.),T0),[tf(cyl(D0+.4,400,-300),frame(e,d)),tf(cyl(200,200),frame(e-d*3,d))]); lug=drill(lug,[T@Tr(0,BLT,0)],9)
    lug=max(lug.decompose(),key=lambda m:m.bounding_box()[5])
    return asm(('Труба',tubep(q),'steel'),('Проушина ремня',lug,'steel',(0,60,60))),q
BLT=64.; BO=sorted(BH,key=lambda t:-t[0,3])                                      # шаг отверстий ремня; кронштейны: передний (левая труба, от наружного глушителя), задний (правая)
P20,q20=tail(YM[1],0,BO[0]); P21,q21=tail(YM[0],1,BO[1]); F.add(20,P20,ex=ER); F.add(21,P21,ex=ER)
for y in YM: joint(J0(XR_,y,-1),ER+(110,0,0))
# ═════ стремянки 24, кронштейны 11 и 18 ═════
ZB=ZM-R0-.05; TB=4.; RU=31.8
ub=union(pipe([(0,-RU,-28)]+[(0,-RU*math.cos(a),RU*math.sin(a)) for a in np.linspace(0,pi,25)]+[(0,RU,-28)],6,0,r=0),*[tf(fast.rod(6,1.0,24),Tr(0,s*RU,-51.5)) for s in(1,-1)]); UB=Part(ub,'zinc',kind='ubolt',d=6)
WE=(MF[1][1,3]-MF[0][1,3])/2-5.05-TB; HE18=(MF[5][1,3]-MF[4][1,3])/2-5.05-TB; ZE=ZM+11.                                                               # полуширина кронштейна между ушками; высота отверстий ушек
def ubr(yl,yr,w,lean=0.,lip=0.):
    """П-образный кронштейн под трубы: yl, yr — внутренние грани ушек; низ труб лежит на полке"""
    zb=-R0-.05; P=[(yl-TB,28),(yl-TB,-6),(yl-TB+lean,zb-TB),(yr+TB-lean,zb-TB),(yr+TB,-6),(yr+TB,28)] if lean else [(yl-TB,28),(yl-TB,zb-TB),(yr+TB,zb-TB),(yr+TB,28)]
    c=poly2(P[::-1]); inn=[(yl,40),(yl,-6),(yl+lean+.6,zb),(yr-lean-.6,zb),(yr,-6),(yr,40)] if lean else [(yl,40),(yl,zb),(yr,zb),(yr,40)]; c=c-poly2(round_path2(inn,[0,8,4,4,8,0] if lean else [0,4,4,0],True))
    s=tf(ext(c,w,-w/2),frame((0,0,0),(1,0,0),(0,1,0)))
    if lip: s=union(s,box(TB,yr-yl-2*lean-4,14,at=(-w/2,(yl+yr)/2,zb-14),a='lcl'))
    ear=[tf(cyl(9,60,-30),frame((0,yy,11),(0,1,0))) for yy in(yl,yr)]; return diff(s,ear)
def slots(s,ys,L=13.): return diff(s,[tf(ext(slot2(L,7,90),20,-R0-14),Tr(0,y,0)) for y in ys])
def ears(s,w):
    """скруглить верхние углы ушек"""
    k=tf(ext(poly2([(-w/2,-80),(w/2,-80),(w/2,20),(w/2-8,28),(-w/2+8,28),(-w/2,20)],3),900,-450),frame((0,0,0),(0,-1,0),(1,0,0))); return s^k
B11=Part(ears(slots(ubr(-WE,WE,40.),(-RU,RU)),40.),'steel_dark'); yc=(MF[4][1,3]+MF[5][1,3])/2
B18=Part(ears(slots(ubr(-HE18,HE18,36.,lean=6.,lip=TB),[y-yc+q*RU for y in YM for q in(-1,1)]),36.),'steel_dark')
def ustack(x,y,ex,eb):
    F.add(25,UB,Tr(x,y,ZM),ex=ex+np.array([0,0,75.])); F.bolt_up([Tr(x,y+s*RU,ZB-TB)@Rx(180) for s in(1,-1)],0,top=[15,16,14],ex=eb)
E11=np.array((0,330.,-190.)); E18=ER+(40,0,-190.)
for y in YM: F.add(12,B11,Tr(XB1,y,ZM),ex=E11); ustack(XB1,y,np.zeros(3),E11+(0,0,-15))
F.add(19,B18,Tr(XB2,yc,ZM),ex=E18)
for y in YM: ustack(XB2,y,ER,E18+(0,0,-15))
# ═════ ремни 9 с втулками 7, накладками 8 и крепежом 12, 5, 6 ═════
TS=5.; WS=40.; EH=14.; TN=3.                                                      # ремень 40×5×92, отверстия через 64 мм в 14 мм от концов, накладка 3
SV=Part(tube(11.9,8.5,TS-.1,-(TS-.1)/2,c=.3),'steel'); NK=Part(drill(ext(rect2(38,24,4),TN),[(0,0,0)],8.6),'zinc')
B9=Part(drill(ext(rect2(WS,BLT+2*EH,2),TS,-TS/2),[Tr(0,s*BLT/2,0) for s in(1,-1)],12),'rubber')      # прямой ремень: x — ширина, y — длина, z — толщина
def stack(f,te,ex):
    """f — центр ремня у отверстия, +Z к ушку (к головке болта); te — толщина ушка: втулка 7 внутри ремня, накладка 8, болт 12, шайба 6, гайка 5"""
    ex=np.asarray(ex,float); F.add(8,SV,f,ex=ex+f[:3,2]*-9); F.add(9,NK,f@Tr(0,0,-TS/2-.03)@Rx(180),ex=ex-f[:3,2]*16); F.bolt_up(f@Tr(0,0,TS/2+te+.03),te+TS+TN+.08,top=[13],bottom=[7,6],ex=ex)
def hang(U,L,te,ex):
    """ремень между верхней рамкой U (ушко рамы, +Z к ремню) и нижней L (ушко кронштейна труб, +Z к ремню); обе — на грани ушка в центре отверстия"""
    fu,fl=[t@Tr(0,0,TS/2+.05)@Rx(180) for t in(U,L)]; pu,pl_=fu[:3,3],fl[:3,3]; v=pl_-pu; w=unit(fu[:3,2]); off=abs(v@w)
    if off<.6: F.add(10,B9,frame((pu+pl_)/2,w,np.cross(unit(v),w)),ex=ex)
    else: e=unit(v-w*(v@w)); q=rp([pu-e*EH,pu+e*20,pl_-e*18,pl_+e*EH],[0,9,9,0]); F.add(10,Part(diff(sweep(q,rect2(TS,WS,1.),up=w),[tf(cyl(12,30,-15),t) for t in(fu,fl)]),'rubber'),ex=ex)      # проушина рамы стоит в стороне: ремень с перегибом
    stack(fu,te[0],ex); stack(fl,te[1],ex)
Yr=lambda x,y,z,s: frame((x,y,z),(0,s,0),(1,0,0))
for k,y in enumerate(YM):
    for i,s in((0,-1),(1,1)): hang(MF[2*k+i],Yr(XB1,y+s*(WE+TB),ZE,s),(4.,TB),(0,330+s*75,-190.))
for i,s in((4,-1),(5,1)): hang(MF[i],Yr(XB2,yc+s*(HE18+TB),ZE,s),(4.,TB),E18+(0,s*70,40.))
for t in BO: hang(t@Tr(0,0,.35),t@Tr(0,BLT,.35),(3.4,4.),ER+(0,150,40))
# ═════ щиток 21, пластины 23, болты 22 ═════
dT=unit((-TG,1.,-SL)); nT=unit(np.cross((-1.,0,0),dT)); nT=nT*np.sign(nT[2]); YS=(810.,930.); ys=870.; xm=(TL[0][0]+TL[1][0])/2+TG*(1200-ys); zT=398+SL*(1200-ys); CP=np.array((xm,ys,zT)); PF_=frame(CP,nT,np.cross(dT,nT)); W_=152.; LS=230.; DS_=72.      # рамка середины пары труб: +Z вверх, y — вдоль труб
def plate(L,W,t,lip): 
    s=union(ext(rect2(W,L,3),t),*[box(t,L,lip,at=(sx*(W/2-t/2),0,-lip+t),a='ccl') for sx in(1,-1)]); return drill(s,[(0,y,0) for y in(-DS_,DS_)],9)
PL=Part(plate(LS,W_,2.,14.),'steel'); SH=Part(plate(LS+14,W_+5,1.5,20.),'zinc'); zt=R0+.1; ezt=nT*90
F.add(24,PL,[PF_@Tr(0,0,zt),PF_@Tr(0,0,-zt)@Ry(180)],ex=[ER+(0,0,90),ER+(0,0,-90)]); F.add(22,SH,PF_@Tr(0,0,zt+2.05),ex=ER+(0,0,130))
B100=fast.bolt(8,100,b=50); F.bolt_up([PF_@Tr(0,y,-zt-2.02)@Rx(180) for y in(-DS_,DS_)],0,top=[(23,B100)],ex=ER+(0,0,-95)); F.bolt_up([PF_@Tr(0,y,zt+3.6) for y in(-DS_,DS_)],0,top=[6],ex=ER+(0,0,150))
F.port('выхлопные трубы',[frame(TL[k],dT,(0,0,1)) for k in(0,1)],'срезы выхлопных труб Ø57 под юбкой: левая (передняя), правая; +Z вдоль трубы наружу',D=D0)
F.port('глушитель проушины',[Yr(XB1,YM[k]+s*(WE+TB+5.05),700.,-s) for k in(0,1) for s in(-1,1)]+[Yr(XB2,yc+s*(HE18+TB+5.05),700.,-s) for s in(-1,1)],'где нужны проушины рамы под ремни, чтобы все ремни висели отвесно: грань проушины в центре отверстия Ø9, +Z к ремню',d=9.)
F.notes+=[f'Рис. 16: труба Ø57 (металлорукав Ду60, 950 мм — по обозначению, в модели {HOSE_L:.0f}); глушители Ø180×703 между фланцами по пропорциям чертежа',
 'Рис. 16: передние ремни внутреннего глушителя с перегибом 20 мм: ось трубы отведена на Y=410 от кронштейна рессоры, проушины рамы стоят по Y=430',
 'Рис. 16: труба идёт справа над правым кронштейном задней опоры двигателя, за ним уходит вниз и внутрь, проходит за коробкой передач под фланцем кардана поперёк влево; короб патрубка 10 — между лонжероном и концом передней рессоры',
 'Рис. 16: выхлопные трубы идут от глушителей назад ниже бака и поворачивают наискось под его задней частью; на чертеже прямой участок до поворота короче']
F.view=dict(dir='50,28',ex=1.0)
F.save()
