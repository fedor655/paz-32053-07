"""Рис. 24 — коробка передач 3206.70 (основа — ЗИЛ-130): картер, первичный, вторичный и промежуточный валы, блок заднего хода, синхронизаторы, привод спидометра.
Построен базовый комплект 3206.70-1700010 (прямая 5-я передача, шестерни промежуточного вала на сегментных шпонках); остальные варианты — ALT.
Локальные оси КПП (KP): X вверх, Y влево, Z назад; начало — центр передней плоскости картера на оси первичного вала (x=−551 в осях двигателя)."""
import sys,os; sys.path.insert(0,os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import os,pickle,hashlib,inspect
from registry import *; from layout import *; import rot; from rot import *; from sdf import *
F=Fig(24); F.base=ENGINE; F.dups()
CACHE=os.path.join(HERE,'tmp','kpp'); os.makedirs(CACHE,exist_ok=True)
def cached(fn,*key):
    """отливка из кэша: ключ — исходный текст функции и параметры (без кэша всё строится заново)"""
    h=hashlib.md5((inspect.getsource(fn)+repr(key)).encode()).hexdigest()[:16]; f=os.path.join(CACHE,f'c_{fn.__name__}_{h}.pkl')
    if os.path.exists(f):
        V,T=pickle.load(open(f,'rb')); return mesh_solid(V,T,fn.__name__)
    s=fn(); g=s.to_mesh64(); V=np.asarray(g.vert_properties)[:,:3].astype(np.float32); T=np.asarray(g.tri_verts).astype(np.uint32); s=mesh_solid(V,T,fn.__name__); pickle.dump((V,T),open(f,'wb')); return s
# ═══════════ размеры ═══════════
X0=FLYW['gbox'][0]; L=X0-FLYW['gbox'][1]; SF=X0-GBOX_OUT[0]                # передняя плоскость картера, длина картера 350, выходной фланец на s=430
NS=-217.0                                                               # передний торец первичного вала (s): цапфа в подшипнике маховика, x=−334; картер сцепления 233 мм
KP=frame((X0,0,0),(-1,0,0),(0,0,1))
A=108.0                                                                 # межосевое расстояние (по чертежу: Ø шестерён 41 и 13 зубьев, m=4)
def P(s,u=0,v=0,a=0): return Tr(u,v,s)@Rz(a)                            # точка: s назад от передней плоскости, u вверх, v влево; поворот a
def B(s,u=0,v=0,a=0): return P(s,u,v,a)@Rx(180)                         # то же, деталь развёрнута вперёд
CU=-A                                                                   # ось промежуточного вала
a1,a2=3.75*(20+22)/2,4*(41+15)/2; IU=(a1**2-a2**2-A*A)/2/A; IV=math.sqrt(a2*a2-IU*IU); IAZ=math.degrees(math.atan2(IV,IU+A))      # ось блока заднего хода: слева внизу; азимут от промежуточного вала
hx=lambda m,z: math.degrees(math.acos(m*z/2/A))                         # угол наклона зубьев косозубой пары
MNT=[(46.,105.),(46.,-105.),(-69.,107.),(-69.,-107.)]                   # крепление к картеру сцепления (u,v), М16×1,5 — те же числа в fig21.py
FC=[(66.5*math.cos(math.radians(45+90*i)),66.5*math.sin(math.radians(45+90*i))) for i in range(4)]     # болты передней крышки
RC=[(68.5*math.cos(math.radians(33+60*i)),68.5*math.sin(math.radians(33+60*i))) for i in range(6)]     # болты задней крышки
CC=[(CU+33,49),(CU+33,-49),(CU-33,-49),(CU-33,49)]                      # болты крышки промежуточного вала
TOP=92.0; TV=(-76.,126.); OPN=(15.,331.,-50.,104.)                      # верхняя плоскость, её края по v, окно (s0,s1,v0,v1)
TB=[(16,115),(128,115),(232,115),(16,-62),(116,-62),(222,-62),(332,-62),(332,112)]      # болты верхней крышки (s,v); последний — установочный
HV=137.0; HC=(209.,-106.)                                               # люк: плоскость фланца v, центр (s,u)
HB=[(209.,-47.),(158.,-77.),(158.,-135.),(209.,-165.),(260.,-135.),(260.,-77.)]         # болты люка (s,u)
BR3=[(209.,24.),(302.,49.),(272.,-23.)]                                 # три бобышки на левой стенке (s,u), плоскость v=BRV
BRV=HV                                                                  # та же обрабатываемая плоскость, что у люка
# осевая разбивка валов (s)
S1=(25.,47.); S4=(103.,124.); S3=(127.5,149.); S2=(206.,230.); SR=(182.,203.); SP1=(246.,274.); S52=276.; SI=(183.,302.)     # венцы: пост. зацепление, 4-я, 3-я, 2-я, ЗХ, шестерня 1-й на валу, подвижная 1/ЗХ (нейтраль), блок ЗХ
NB=L-20.4                                                               # передний торец заднего подшипника вторичного вала
# ═══════════ синхронизаторы и конусы шестерён ═══════════
TG=math.tan(math.radians(7))
def _sr(spl): r,R=rot._spl(spl)[3:5]; return (r+R)/2                    # средний радиус шлицев
def dogcut(z,L_,z0=0,m=2.0): return ext(gear2(m,z,ha=1.09,hf=.84,alpha=25,nf=2,jn=-.12),L_,z0)      # внутренний зубчатый венец под каретку (вырез)
def collar(Dc,h,z,deep,rec):
    """венец шестерни под синхронизатор: наружный конус Ø Dc (у шестерни), внутри зубья под каретку глубиной deep, за ними расточка до глубины rec. Ось Z от торца шестерни вверх → (добавить, вычесть)"""
    r0=Dc/2-.35; add=rev([(0,-.5),(r0+1.6,-.5),(r0+1.6,.8),(r0,1.4),(r0-(h-2.2)*TG,h-.8),(r0-(h-2.2)*TG-.8,h),(0,h)],72)
    r=2*(z/2+1.09); return add,union(dogcut(z,deep+1,h-deep),cyl(2*r,rec-deep+.02,h-rec),rev([(0,h-1.1),(r-1.1,h-1.1),(r+.1,h+.05),(r+.1,h+1),(0,h+1)],48))
def sync(D,L_,spl,Dc,Dr,z,td=8.0,Lc=28.0,wr=11.0,m=2.0):
    """инерционный синхронизатор ЗИЛ-130 (Dr — наружный Ø колец по бобышкам пальцев, задаётся конусом Dc): каретка с диском под вилку и двумя зубчатыми венцами, два бронзовых конусных кольца, 3 блокирующих и 3 фиксирующих (разрезных) пальца. z=0…L_"""
    c=L_/2; Dt=m*(z+2); rp=Dc/2+1.5+3.3; Dr=2*(rp+5.6); R=[(rp*math.cos(math.radians(60*i)),rp*math.sin(math.radians(60*i))) for i in range(6)]; bl,fx=R[0::2],R[1::2]
    g=rot._dog(z,Dt,7.0,1.9*m,True); hub=union(cyl(Dt-3.7*m,Lc-1.6,c-Lc/2+.8,n=64),rev([(0,c-td/2-3),(Dt/2+1.5,c-td/2-3),(Dt/2+4,c-td/2),(D/2-1,c-td/2),(D/2,c-td/2+1),(D/2,c+td/2-1),(D/2-1,c+td/2),(Dt/2+4,c+td/2),(Dt/2+1.5,c+td/2+3),(0,c+td/2+3)],72),g.translate((0,0,c+Lc/2-7)),g.mirror((0,0,1)).translate((0,0,c-Lc/2+7)))
    hub=diff(hub,[spline_cut(spl,Lc,c-Lc/2)],[union(cyl(13.0,td+2,c-td/2-1,n=20),cyl(15.4,1.6,c-td/2-.6,13.0,n=20),cyl(13.0,1.6,c+td/2-1,15.4,n=20)).translate((x,y,0)) for x,y in bl],[cyl(10.4,td+2,c-td/2-1,n=16).translate((x,y,0)) for x,y in fx])
    lim=CrossSection.batch_hull([circ2(Dr-2*rp,p,24) for p in R])                              # контур кольца — шестигранник со скруглёнными углами
    r1=Dc/2; r2=r1-wr*TG; gv=[]
    for i in range(3): f=.82-.64*i/2; z_=wr*(1-f); r_=r1-z_*TG; gv+=[(r_,z_-.35),(r_+.7,z_-.1),(r_+.7,z_+.35),(r_,z_+.6)]
    con=rev([(0,-1),(r1+TG,-1)]+gv+[(r2-TG,wr+1),(0,wr+1)],54); ring=diff(bevel(lim,wr,c=.8,cb=.8),con); ring=diff(ring,[cyl(6.6,wr+2,-1,n=16).translate((x,y,0)) for x,y in R],[box(60,3,wr+2,(0,0,-1),a='lcl').rotate((0,0,30+120*i)) ^ cyl(Dc+3.2,wr+2,-1) for i in range(3)])
    rings=[ring,ring.mirror((0,0,1)).translate((0,0,L_))]
    n_=4.4; pin=rev([(0,-.4),(2.6,-.4),(3.25,.2),(3.25,wr),(5.6,wr+.05),(6.3,wr+.8),(6.3,c-td/2-2.2),(n_,c-td/2+1.2),(n_,c+td/2-1.2),(6.3,c+td/2+2.2),(6.3,L_-wr-.8),(5.6,L_-wr-.05),(3.25,L_-wr),(3.25,L_-.2),(2.6,L_+.4),(0,L_+.4)],24)
    half=union(cyl(6.5,L_-.8,.4,n=20),cyl(8.6,L_-2*wr-.1,wr+.05,n=20),cyl(9.6,2.4,c-1.2,n=20)); fix=diff(half,box(1.5,20,L_-2*wr-2,(0,0,wr+1),a='ccl')); leaf=sweep(np.array([(0.0,-2.6,wr+2),(.55,-2.6,c),(0,-2.6,L_-wr-2)])*[1,0,1],rect2(.5,6.0),up=(1,0,0))
    pr=tube(Dt-1.6,2*_sr(spl),Lc,c-Lc/2)+tube(D,Dt-4,td,c-td/2)+union([diff(cyl(Dr-3,wr,z_),cyl(Dc-1.2,wr+2,z_-1)) for z_ in(0,L_-wr)])
    hf=split(fix); M3=[Tr(x,y,0) for x,y in fx]; e_=L_/2
    return asm(('Каретка',hub,'steel'),('Кольцо конусное',rings,'bronze',lambda c_: (0,0,(-70 if c_[2]<e_ else 70))),('Палец блокирующий',pin,'steel_bright',('r',55),[Tr(x,y,0) for x,y in bl]),*[(f'Половина разрезного пальца',h_,'steel_dark',('r',55 if h_.bounding_box()[0]+h_.bounding_box()[3]>0 else 40),M3) for h_ in hf],('Пружина разрезного пальца',leaf,'spring',('r',75),M3),low=[(tube(Dr-4,Dc,L_,n=16),'bronze'),(tube(D,2*_sr(spl),td,c-td/2,n=20),'steel')],proxy=pr,kind='sync',h=L_,D=D)
SA,SB,SC,SD=(10,38,44,5.5),(10,46,52,6.5),(10,54,62,8),(10,38,45,6)      # шлицы вторичного вала: под синхронизатор 4–5, 2–3, под шестерню 1/ЗХ, под фланец
LS=(S4[0]-S1[1]-3,S2[0]-S3[1]-3)                                        # длины синхронизаторов по наружным торцам колец (зазор до шестерён 1,5)
sy45,sy23=sync(118,LS[0],SA,72,86,28),sync(132,LS[1],SB,80,94,32)
# ═══════════ шестерни ═══════════
b1=hx(3,67); b4=hx(3,65); b3=hx(3.25,61); b2=hx(3,63)
KW=(6,2.8)                                                              # паз под сегментную шпонку 6×10×25 в ступицах
# промежуточный вал: все зубья правые, паз шпонки и зуб № 0 — на +X
g36=gear(3,45,21.4,bore=48.16,helix=b1,hub=(66,33,0),web=(11,6),key=KW)
g34=gear(3,40,21,bore=48.16,helix=b4,hub=(62,52,-31),web=(11,5),key=KW)
g33=gear(3.25,31,21.5,bore=48.16,helix=b3,hub=(74,25,-3.5),key=KW)
g32=gear(3.75,20,21,bore=48.16,hub=(62,56,-33),key=KW)
g31=gear(3,23,24,bore=48.16,helix=b2,hub=(68,32.9,-.9),key=KW)
sp35=Part(tube(64,48.16,14,c=.8,ci=.6),'steel')
# вторичный вал: зубья левые
def withcollar(g,Dc,z,b,front,rec,bore=None):
    """приварить венец синхронизатора к торцу шестерни: front=True — к переднему (z=0), иначе к заднему (z=b)"""
    ad,cu=collar(Dc,12,z,8,rec); M=Rx(180) if front else Tr(0,0,b); h=cyl(bore,60,-30) if bore else None
    ad=ad if h is None else ad-h; g=fuse(g,tf(ad,M)); q=cut(g,tf(cu,M)); q.proxy=diff(union(g.proxy,tf(diff(rev([(0,-1),(Dc/2-.5,-1),(Dc/2-1.6,12),(0,12)],40),cyl(2*(z/2+.1)*2,14,-1)),M)),tf(cyl(4*(z/2+.1),rec+1,12-rec),M)); return q
g44=withcollar(gear(3,25,21,bore=52.16,helix=-b4),72,28,21,True,11.9,52.16)
g47=withcollar(gear(3.25,30,21.5,bore=48.16,helix=-b3,hub=(66,21.5,0),web=(12,9.5)),80,32,21.5,False,11.9,48.16)
g51=withcollar(gear(3,40,24,bore=54.16,helix=-b2,hub=(74,24,0),web=(14,3)),80,32,24,True,11.9,54.16)
# подвижная шестерня 1-й передачи и заднего хода: ступица с канавкой под вилку — вперёд
g52=gear(4,41,24,spline=SC,x=-.3,hub=(92,42,-18),web=(11,7)); g52=cut(g52,diff(cyl(100,9.2,-13),cyl(74,12,-14.4))); g52.proxy=g52.proxy-tube(100,74,9.2,-13)
# ═══════════ валы ═══════════
def v10():
    """вал первичный: спереди назад — цапфа Ø25, шлицы ведомого диска, шейка манжеты Ø42, посадка подшипника Ø60, венец 22 зуба, конус и зубья синхронизатора; сзади расточка под роликоподшипник вторичного вала"""
    g=gear(3,22,S1[1]-S1[0],helix=-b1,bot=[(64,3.0,dict(groove=(1,1,.8))),(66,1.0),(64,5.4,dict(c=.8)),(59.86,27.8,dict(groove=[(22.05,2.6,1.6)])),(42,16.8,dict(c=1.2)),(37,S1[0]-NS-170.0),(None,92,dict(spline=(10,32,40,5))),(28,2,dict(r=0)),(25,22,dict(c=1.2))])
    ad,cu=collar(72,12,28,8.5,11.5); b=S1[1]-S1[0]; g=fuse(g,tf(ad,Tr(0,0,b))); q=cut(g,tf(cu,Tr(0,0,b)),cyl(46.04,29.6,b-28.6),rev([(0,b-28.6-6),(8,b-28.6-4),(20,b-28.6+.1),(0,b-28.6+.1)],24),[tf(cyl(3.5,22,20,n=10),Rz((k+.5)*360/22)@Tr(0,0,b/2)@Ry(90)) for k in(0,7,15)])      # и три канала смазки во впадинах венца
    q.proxy=diff(union(g.proxy,tf(rev([(0,-1),(35.4,-1),(34.4,12),(0,12)],40),Tr(0,0,b))),cyl(46,29.6,b-28.6),cyl(56.2,14,b+.5)); return q
shin=v10(); S10=S1[0]                                                   # z=0 — передний торец венца
vst=20.5
main_=shaft([(28,27.0,dict(c=1)),(38,1.5),(None,54.0,dict(spline=SA,groove=(48.0,2.6,2.2))),(None,24.5,dict(spline=(10,38,44,5.5),c=.3)),(None,21.6,dict(spline=(10,42,48,6),c=.4)),(None,57.0,dict(spline=SB,groove=(50.9,2.6,2.2))),(None,24.1,dict(spline=(10,46,54,6.5),c=.3)),(None,95.8,dict(spline=SC)),(58,NB-326,dict(c=.5)),(49.86,384-NB,dict(c=.6)),(None,25.7,dict(spline=SD)),(30,18.8,dict(thread=2,c=1.4))])
WC=[41.,96.,136.5,180.,221.]                                            # середины сегментных шпонок
zc0=4.6
cnt=shaft([(29.86,17.2,dict(c=1)),(48,216.2,dict(groove=(.45,2.5,1.5),c=.6)),(54,6.0),(47,2.0,dict(r=0)),(None,28,dict(gear=dict(m=4,z=13,x=.3))),(44,NB+4-SP1[1],dict(c=.8)),(34.86,21.3,dict(c=.8)),(30,17,dict(thread=1.5,c=1.2))])
run_=rot._gear_rod(4,13,14,x=.3).translate((0,0,SP1[0]-12.5-zc0))^rev([(0,SP1[0]-7.95-zc0),(26,SP1[0]-7.95-zc0),(31.6,SP1[0]+1.4-zc0),(0,SP1[0]+1.4-zc0)],40)      # выход фрезы перед венцом
GRJ=[65.,124.,149.,205.]                                                # стыки ступиц: неглубокие канавки выхода шлифовального круга
cnt=cut(fuse(cnt,run_),[tube(60,46.6,2.0,s-1-zc0) for s in GRJ],[rot._keyslot(48,6,0,7.4,s-zc0,0,wood=25) for s in WC])
key30=fast.woodruff(6,25,10); KT=[P(s,CU)@frame((24+2.6,0,0),(1,0,0),(0,0,1)) for s in WC]
# ═══════════ блок шестерён заднего хода ═══════════
g18=gear(3.75,22,20,bore=41,ch=1.6,top=[(50,99,dict(c=.4)),(None,18,dict(gear=dict(m=4,z=15,x=.3)))])
ax21=shaft([(29,170,dict(c=1.2)),(34,29.0,dict(c=.8)),(28,4.4,dict(r=0)),(34,7,dict(c=1))]); ax21=cut(ax21,[tf(cyl(5,16),Rz(90)@Ry(90)@Tr(-z,0,2)) for z in(51,148)],cyl(8,160,-1))
rb19=needle_bearing(29.1,40.9,36,'cage',n=14); sp20=spring(40.4,2.8,61.4,8,ends='closed')
# ═══════════ подшипники, кольца, манжеты ═══════════
br11=ball_bearing(60,110,22,groove=True); br54=ball_bearing(50,110,27,groove=True); br28=ball_bearing(35,80,21,groove=True); br38=roller_bearing(30,62,16,'NU'); rb9=needle_bearing(28.1,45.95,25,'cage',n=11)
r12=snap_ring(105.9,119,2.55,gap=16); r13=snap_ring(57,71,2.5,gap=9); r27=snap_ring(77,88,1.9,gap=14); r39=snap_ring(54,66,2.2,gap=12); r37=snap_ring(45.2,57,2.4,gap=8); r42=snap_ring(39.8,49.5,2.4,gap=7); r49=snap_ring(47.8,58,2.4,gap=3)
cap40=Part(rev([(0,1.2),(12,1.0),(26,.2),(31.02,0),(31.02,2.0),(26,2.2),(12,3.0),(0,3.2)],48),'zinc')
def thw(D,spl,t,grooves=4):
    """упорная шайба со шлицевым отверстием и масляными канавками"""
    s=diff(cyl(D,t,c=.5),spline_cut(spl,t),[box(D,3,1,(0,0,t-.6),a='lcl').rotate((0,0,18+360*i/grooves)) for i in range(grooves)]); return Part(s,'steel',proxy=tube(D,2*_sr(spl),t),kind='washer',h=t)
w43=thw(51.6,SA,3.25); w50=thw(60,SB,3.2)
w46=Part(diff(tube(62,44.16,3.4,c=.5,ci=.4),[box(34,4,1,(0,0,2.8),a='lcl').rotate((0,0,60+120*i)) for i in range(3)]),'steel',proxy=tube(62,44.16,3.4),kind='washer',h=3.4)
b45=Part(diff(tube(52,44.16,21.0,c=.6,ci=.6),[box(1.2,2.2,30,(26,0,-1),a='hcl').rotate((0,0,11.25+22.5*i)) for i in range(16)]),'bronze',proxy=tube(52,44.16,21.0))      # втулка с продольными масляными канавками
sl14=oil_seal(42,62,10); sl57=oil_seal(55,80,10)
def carve(p,*c): p.proxy=diff(p.proxy,*c); return p
grv=lambda D,d,t,z: tube(D+8,d,t,z)                                     # кольцевая канавка
for b_,D_,B_ in((br11,110,22),(br54,110,27),(br28,80,21)): a_,w_,g_=max(2,min(4.2,.034*D_)),max(1.3,min(3.6,.027*D_)),max(.8,min(2.5,.02*D_)); carve(b_,grv(D_,D_-2*g_,w_,B_-a_-w_))
carve(cnt,grv(48,45,2.5,17.65),[rot._keyslot(48,6.05,0,7.45,s-zc0,0,wood=25.1) for s in WC]); carve(main_,grv(44,39.6,2.6,76.5),grv(52,47.6,2.6,179.5)); carve(shin,grv(60,56.8,2.6,-(9.4+22.05+2.6)))
for g_ in(g36,g34,g33,g32,g31): carve(g_,key_cut(48,400,-200,6.05,2.85))
# ═══════════ передняя крышка ═══════════
B10=fast.bolt(10,28,1.5); WS10=fast.spring_washer(10); B1016=fast.bolt(10,16,1.5); B8=fast.bolt(8,16); WS8=fast.spring_washer(8)
def packs(at_,bolt,ws,ex=60.,name='Болт'):
    """крепёж, которого нет отдельной строкой каталога, — именованные части детали: шайбы и болты (стержень без нарезки, он целиком в отверстии); вынос — вдоль оси болта"""
    i=bolt.info; S,k,d,L_=i['S'],i['h'],i['d'],i['L']; b=union(hexp(S,k),cyl(S*.94,.4,n=24),cyl(d-.12*d,L_,-L_,n=16,c=.1*d,c2=0)); at_=list(at_); z=np.asarray(at_[0])[:3,2]
    return [('Шайба пружинная',ws,None,tuple(z*ex*.7),at_),(name,b,'zinc',tuple(z*ex),[t@Tr(0,0,ws.info['h']) for t in at_])]
def cov15():
    """крышка подшипника первичного вала с направляющей трубой муфты сцепления; координаты — s"""
    s=rev([(21,-125),(24,-125),(25,-124),(25,-30),(27,-28.2),(36,-27.5),(38,-25.5),(39.5,-16.5),(41,-15),(56,-15),(58,-12),(74,-12),(75,-11),(75,-.5),(60.6,-.5),(60.6,-2.65),(55.4,-2.65),(55.4,-7),(47,-7),(47,-10.6),(33,-10.6),(33,-13.9),(31.02,-13.9),(31.02,-24.1),(26,-24.1),(26,-25.5),(21,-25.5)],80)
    s=diff(s,[cyl(10.5,30,-20).translate((u,v,0)) for u,v in FC],[cyl(20,20,-32.02).translate((u,v,0)) for u,v in FC],box(12,9,7,(41.5,0,-17.6+7),a='ccl').rotate((0,0,180)))
    return asm(('Крышка с направляющей трубой',s,'cast_iron'),('Шайба пружинная',WS10,None,(0,0,-22),[B(-12.02,u,v) for u,v in FC]),low=[(s.simplify(1.0),'cast_iron')],proxy=s)      # шайбы — части детали, болты поз. 17 — строка 20
c15=cov15()
gk8=Part(diff(tube(150,120.4,.5),[cyl(10.5,3,-1).translate((u,v,0)) for u,v in FC]),'paronite'); 
# ═══════════ задняя крышка вторичного вала с приводом спидометра ═══════════
SW0=356.65; WM=worm(1.5,6,60,27.2,bore=50.02); WM=cut(WM,box(14,8,7,(20,0,0),a='lcl')); SWM=SW0+13.6; SPA=-42.0                       # червяк; азимут привода спидометра (над червяком, между болтами крышки)
GS=gear(WM.info['mn'],14,14,helix=WM.info['helix'],bot=[(8,9,dict(c=.6))],top=[(10,50,dict(c=.6))]); GT=mate(WM,GS,a=SPA,z=13.6); DG=(WM.info['d']+GS.info['d'])/2
GS=cut(GS,ext(ngon2(4,5.2),22,43)); GS.proxy=GS.proxy-ext(ngon2(4,5.2),22,43)                                      # квадрат под гибкий вал
_er=np.array([math.cos(math.radians(SPA)),math.sin(math.radians(SPA)),0.]); _et=np.array([-_er[1],_er[0],0.])
def V(t,r=None,s=None): return frame(_er*(DG if r is None else r)+_et*t+[0,0,SWM if s is None else s],_et,(0,0,1))      # рамка привода: x — назад, y — от оси вала, z — наружу (влево-вверх)
FLT=-61.8                                                               # лыска между крышками двух валов (кольца подшипников почти касаются)
ROC=flange_outline([Tr(u,v) for u,v in RC],22,body=126,r=12)-rect2(20,44,0,(FLT-10,-2))
LUG=(23.0,5.0); TS=46.0                                                 # лапка под стопор штуцера (по радиусу, назад); торец прилива
def cov61():
    """крышка заднего подшипника вторичного вала: фланец с 6 ушками, корпус с расточкой под манжету, прилив привода спидометра (ось поперёк, над червяком)"""
    b=srev([(0,350.5),(52,350.5),(52,364),(50,372),(47.5,386),(45,393),(45,404),(0,404)],r=2); s=sunion(sprism(ROC,12,350.5,r=1.5),b,scyl(34,TS+24,r=2).tf(V(-24)),k=4); s=sunion(s,scyl(18.5,TS-29,r=1.5).tf(V(29,DG+LUG[0],SWM+LUG[1])),k=4)
    s=sunion(s,*[rib((u*.62,v*.62,362),(u*.93,v*.93,362),20,6,h1=2,up=(0,0,1)) for u,v in RC[1:5]],k=3)
    s=s.face(B(350.5)).face(P(404)).face(V(TS),D=34).cut(rev([(0,340),(60.6,340),(60.6,352.75),(55.5,352.75),(55.5,357.2),(42,357.2),(42,390.6),(35,390.6),(35,393.3),(40.02,393.3),(40.02,403),(41,404.1),(0,404.1)],80))
    s=s.cut(tf(rev([(0,-17.5),(4.06,-17.5),(4.06,-8.6),(12.55,-8.6),(12.55,TS-1),(13.4,TS+.1),(0,TS+.1)],28),V(0)))
    s=s.drill([P(362.5,u,v) for u,v in RC],10.5,cb=(21,.0)).tapped([V(TS,DG+LUG[0],SWM+LUG[1])],8,1.25,17,thread=False)
    return s.cast(res=1.8,simplify=.08)
_c=cached(cov61,DG,SWM,RC,LUG,TS,SPA); c61=asm(('Крышка',_c,'cast_iron'),*packs([P(362.52,u,v) for u,v in RC],B10,WS10),low=[(_c.simplify(1.0),'cast_iron')])
gk1=Part(ext(ROC-circ2(120.6),.5)-union([cyl(10.5,3,-1).translate((u,v,0)) for u,v in RC]),'paronite')
# штуцер гибкого вала, кольцо, стопор
nip=Part(diff(union(cyl(25,TS-9,9),cyl(29,3,TS),cyl(19,3.4,TS+2.9),hexp(19,5,TS+6.2,both=True),fast.rod(18,1.5,14,c1=1.2).translate((0,0,TS+11)),cyl(18,.4,TS+10.8)),cyl(10.1,90,-5),cyl(13,20,TS+16),tube(40,20.6,3.6,TS-10),tf(cyl(61.4,60,n=64),inv(V(0))@Tr(0,0,SWM-30))),'zinc')      # z=0 — середина венца, наружу +Z
orn=oring(20.6,2.3)
stp=Part(ext(CrossSection.batch_hull([circ2(19,LUG[::-1]),rect2(25,10,3,(0,4))])-circ2(19.8)-rect2(19.8,24,0,(0,-12))-circ2(8.6,LUG[::-1]),2.8),'zinc',kind='plate',h=2.8)
# ═══════════ крышка промежуточного вала ═══════════
CQ=[(u-CU,v) for u,v in CC]; COC=flange_outline([Tr(*q) for q in CQ],19,body=97,r=12)-ROC.translate((-CU,0)).offset(.5)
def cov24():
    s=union(ext(COC,7.5,.5),rev([(0,.5),(39.5,.5),(39.5,22),(37,27),(31,29.5),(0,30.5)],64)); s=diff(s,rev([(0,-1),(44.6,-1),(44.6,2.0),(40.3,2.0),(40.3,5.4),(34,5.4),(34,21),(31,24.2),(26,25.2),(0,26)],64),[cyl(10.5,30,-5).translate((*q,0)) for q in CQ])
    return asm(('Крышка',s,'cast_iron'),('Шайба пружинная',WS10,None,(0,0,20),[Tr(*q,8.02) for q in CQ]))      # пружинные шайбы под болты поз. 17 (в каталоге 6 шайб — у люка)
c24=cov24(); gk26=Part(ext(COC-circ2(89.4),.5)-union([cyl(10.5,3,-1).translate((*q,0)) for q in CQ]),'paronite')
n25=fast.nut(30,1.5,S=41,m=14,mat='steel_dark')
# ═══════════ фланец вторичного вала с отражателем ═══════════
FH=384.0; FB=[(65*math.cos(math.radians(45+90*i)),65*math.sin(math.radians(45+90*i))) for i in range(4)]      # Dц=130 — как у фланца моста (рис. 29): фланец кардана поз. 9 рис. 27 один и тот же
def fl58():
    pl=CrossSection.batch_hull([circ2(27,q) for q in FB]); s=union(cyl(55,34,FH,c=1.2,c2=0),bevel(pl,14,c=1.2,cb=1.2).translate((0,0,SF-14)),rev([(0,FH+20.5),(27.4,FH+20.5),(37,FH+24),(37,SF-17),(43,SF-13),(0,SF-13)],64))      # расширение ступицы вокруг колодца гайки связывает её с тарелкой
    s=diff(s,spline_cut(SD,26.2,FH),cyl(64,30,FH+26,c=1),rev([(0,SF-2.6),(47.5,SF-2.6),(48.2,SF+.1),(0,SF+.1)],72),[cyl(14.5,60,SF-30).translate((*q,0)) for q in FB],[cyl(24,8,SF-14-8+.6).translate((*q,0)) for q in FB])
    d=rev_sheet([(37.1,SF-18.3),(48.4,SF-18.3),(50.2,SF-20.5),(50.2,397.5)],1.6,1.6,64); return asm(('Фланец',s,'forged'),('Отражатель',d,'zinc',(0,0,-45)),low=[(s.simplify(1.0),'forged'),(d.simplify(1.0),'zinc')],proxy=union(diff(s,cyl(41.5,40,FH-1)),d))
f58=fl58(); w59=fast.washer(di=30.6,do=50,t=3,mat='steel'); n60=fast.nut(30,2,S=46,m=15,mat='steel_dark')
# ═══════════ люк картера, пробки, стопор оси ═══════════
HP=[(s-209.,u+106.) for s,u in HB]; HO=(rect2(125,140,27)-circ2(46,(76,-51),40)).offset(-5,JoinType.Round,2,32).offset(5,JoinType.Round,2,32)      # контур люка: сзади внизу выкружка под сливную пробку, как на чертеже
HW=(rect2(80,92,16,(0,2))-circ2(23,HP[0])-circ2(23,HP[3])).offset(-3).offset(3)
LV=lambda s,u,v: frame((u,v,s),(0,1,0),(0,0,1))                         # рамка на левой стенке: x — назад, y — вверх, z — наружу
def hatch():
    s=bevel(HO,6.0,c=1.0); return Part(drill(s,[(x,y,6.0) for x,y in HP],10.5),'cast_iron',kind='plate',h=6.0)
c7=hatch(); gk3=Part(ext(HO-HW,.8)-union([cyl(10.5,3,-1).translate((*q,0)) for q in HP]),'paronite')
def plug(h,D=26.4,p=1.81):
    """пробка с конической резьбой К3/4": витки кольцевыми рифлями, торец z=0, вниз h"""
    n=int(h/p); q=[(0,0),(D/2-.6,0)]+[(D/2-z/32-(1.05 if i%2 else 0),-z) for i,z in enumerate(np.arange(.6,h-.5,p/2))]+[(D/2-h/32-1.6,-h),(0,-h)]; return rev(q[::-1],24)
pl23=Part(plug(17)-ext(ngon2(4,12.2),11,-11)-cyl(16,.8,-.8,n=20),'steel_dark',kind='plug',h=0)
pl4=asm(('Пробка',union(plug(16),box(14,14,11,(0,0,-.01))),'steel_dark'),('Магнит',cyl(13,8.55,-24.5,c=.8),'carbon',(0,0,-25)),kind='plug',h=11)
s22=asm(('Шайба стопорная',tube(26,8.6,4,c=.5),'steel'),*packs([Tr(0,0,4.02)],B8,WS8,40.)); ST=(IU+27.2*math.cos(math.radians(45)),IV+27.2*math.sin(math.radians(45)))      # стопор: край входит в канавку оси

# ═══════════ картер коробки передач ═══════════
def hflange(): return CrossSection.batch_boolean([CrossSection.batch_hull([circ2(33,q) for q in MNT[:2]]+[circ2(168)]),CrossSection.batch_hull([circ2(33,q) for q in MNT[2:]]+[circ2(102,(CU,0))]),rect2(140,210,0,(-10,0))],OpType.Add).offset(9,JoinType.Round,2,40).offset(-9,JoinType.Round,2,40)      # контур привалочного фланца (по рис. 21 и 24)
def box24():
    """картер: корпус с полостью (стенка 7,5), привалочный фланец с 4 ушками, верхний пояс под крышку, люк с фланцем, три бобышки с рёбрами, приливы подшипников и оси заднего хода, приливы пробок"""
    O=(circ2(176,(CU,0))+poly2([(92,126),(40,124.5),(-83,121),(-131,112),(-181,49.5),(-150,-60),(CU,-88),(-60,-97),(0,-98.5),(50,-96),(92,-78)])).offset(8,JoinType.Round,2,40).offset(-8,JoinType.Round,2,40)
    body=sprism(O,L-12,12,r=4); pk=[]
    for u,v in MNT: q=math.copysign(1,v); pk.append(sunion(scyl(32,64,20,r=4).mv(u,v),sbox(32,44,64,4,at=(u,v+q*22,20))))      # карманы под головки болтов крепления к картеру сцепления
    body=sdiff(body,pk,k=5).hollow(7.5)
    HT=frame((TOP-16,(TV[0]+TV[1])/2,(L+2)/2),(1,0,0),(0,0,1)); top=sprism((L-2,TV[1]-TV[0],16),17,r=0,rb=2).tf(HT); ear=sbox(14,34,34,8,at=(TOP-7,-90,306),a='ccc')
    pads=[sunion(sbox(17,24,34,3,at=(TOP-19,120.5,q),a='ccc'),sbox(9,26,18,2,at=(TOP-14.5,122.5,q),a='ccc'),k=1) for q in(100,247)]      # приливы под верхним поясом слева
    fl=sprism(hflange(),20.5,-.5,r=0)
    hat=sprism(HO,44,-43,r=1).tf(LV(209.,-106.,HV))                        # фланец люка
    HB_=sprism(HO.offset(4),26,-43,r=6).tf(LV(209.,-106.,HV))              # его основание с уклоном
    bs=[scone(34,27,44,-43,r=1).tf(LV(s,u,BRV)) for s,u in BR3]
    rb=[sprism(strip2([a,b],w),44-d,-43,r=3).tf(LV(0,0,HV)) for a,b,w,d in((BR3[0],BR3[1],11,8),(BR3[1],BR3[2],11,8),(BR3[2],(256,-50),11,8),(BR3[0],(207,-50),13,8))]
    dr=scyl(39,60,-59,r=2).tf(LV(285.,-157.,99.)); fi=scyl(42,30,-29,r=2).tf(frame((-78,-106,118),(0,-1,0),(0,0,1)))
    s=sunion(body,top,ear,fl,pads,k=4); s=sunion(s,HB_,hat,bs,rb,dr,fi,k=5)
    s=s.core(sprism(HW,60,-50).tf(LV(209.,-106.,HV))).bake()
    # — внутри полости —
    ins=[scyl(132,24,326,r=2),scyl(104,18,332,r=2).mv(CU),scyl(54,28,322,r=2).mv(IU,IV),scyl(84,23,0,r=2).mv(CU),scyl(43,28,152,r=2).mv(IU,IV)]
    lug=[sprism(CrossSection.batch_hull([circ2(34,(IU,IV)),rect2(6,60,0,(-150,IV-20)),rect2(56,6,0,(IU-14,117))]),14,154,r=2)]
    bi=[scyl(25,20,-34,r=2).tf(LV(a,b,BRV)) for a,b in BR3]                 # внутренние приливы под глухие отверстия бобышек
    tb=[sbox(24,20 if v>0 else 23,20,6,at=(TOP-7,v-1 if v>0 else v-1.5,q),a='hcc') for q,v in TB]
    inner=sprism(O.offset(-1),L-3,1); s=sunion(s,sinter(sunion(ins,lug,tb,bi),inner),k=3)
    s=s.face(B(0)).face(P(L)).face(frame((TOP,0,0),(1,0,0))).face(LV(0,0,HV),D=2000)
    op=tf(ext(rect2(OPN[1]-OPN[0],OPN[3]-OPN[2],12),60,-17.5),frame((TOP,(OPN[2]+OPN[3])/2,(OPN[0]+OPN[1])/2),(1,0,0),(0,0,1)))
    s=s.cut(op,cyl(110.04,24,-1),cyl(110.04,30,L-28),cyl(62.04,27,-1).translate((CU,0,0)),cyl(66.4,2.5,3.05).translate((CU,0,0)),cyl(80.04,26,L-22).translate((CU,0,0)),cyl(34.04,40,L-38).translate((IU,IV,0)),cyl(29.05,40,150).translate((IU,IV,0)))
    s=s.cut([union(cyl(17,24,-2),cyl(31,9,20)).translate((*q,0)) for q in MNT])
    s=s.tapped([B(0,*q) for q in FC],10,1.5,17,thread=False).tapped([P(L,*q) for q in RC+CC],10,1.5,18,thread=False).tapped([P(L,*ST)],8,1.25,14,thread=False)
    s=s.tapped([LV(a,b,HV) for a,b in HB],10,1.5,16,thread=False).tapped([frame((TOP,v,q),(1,0,0)) for q,v in TB],10,1.5,22,thread=False)
    s=s.tapped([LV(a,b,BRV) for a,b in BR3[:2]],10,1.5,22,thread=False).tapped([LV(*BR3[2],BRV)],12,1.75,24,thread=False)
    s=s.cut(tf(cyl(25.4,70,-60,26.2),LV(285.,-157.,99.)),tf(cyl(25.4,40,-34,26.2),frame((-78,-106,118),(0,-1,0),(0,0,1))),tf(cyl(11,24,-15),frame((TOP,-94,306),(1,0,0))))
    return s.cast(res=2.0,simplify=.1)
bx24=cached(box24,[np.round(q,3).tolist() for q in HO.to_polygons()],L,CU,IU,IV,HV,BRV,TB,HB,BR3,MNT,OPN,TV,TOP,RC,CC,FC,ST)
# ═══ СБОРКА ═══
# разнесённый вид: ряды чертежа — вторичный вал вверху, ниже промежуточный, блок ЗХ, первичный — на своей оси впереди картера; положение вдоль оси — по пикселям чертежа (стр. 52)
ROW=dict(m=539.,c=297.,i=156.,p=0.)                                      # высота рядов над осью первичного вала
def sx(px,row): return (px-1410.9-.2*ROW[row])/1.315                      # пиксель чертежа → s
def exm(px,s): return (ROW['m'],0,sx(px,'m')-s)                           # деталь с серединой s на оси вторичного вала
def exc(px,s): return (ROW['c']-CU,0,sx(px,'c')-s)
def exi(px,s): return (ROW['i']-IU,-IV,sx(px,'i')-s)
def exp_(px,s): return (0,0,sx(px,'p')-s)
M16=fast.bolt(16,45,1.5); WS16=fast.spring_washer(16)
kpp=asm(('Картер',bx24,'cast_iron'),*packs([P(20.02,*q) for q in MNT],M16,WS16,80.,'Болт крепления к картеру сцепления'),low=[(bx24.simplify(2.0),'cast_iron')])      # 4 болта к картеру сцепления в каталоге строкой не выделены — части этой детали
with F.sub(KP):
    F.add(4,kpp)
    # — первичный вал —
    TG10=P(S1[0],CU)@mate(g36,shin,a=0)                                     # венцы в зацеплении: базой служит промежуточный вал (шпонки вверх)
    F.add(12,shin,TG10,ex=exp_(1060,-10)); F.add(11,rb9,P(21.6),ex=exp_(1204,34)); F.add(14,br11,B(15.55),ex=exp_(723,4)); F.add(15,r12,[P(-2.6,0,0,90),P(L,0,0,90)],ex=[exp_(645,-1),exm(1622,351)])
    F.add(16,r13,P(-9.02,0,0,90),ex=exp_(589,-8)); F.add(17,sl14,P(-24.05),ex=exp_(537,-19)); F.add(18,c15,ex=exp_(455,-12)); F.add(10,gk8,P(-.5),ex=exp_(1297,0))
    # — вторичный вал —
    F.add(74,main_,P(vst),ex=exm(1208,224)); F.add(58,sy45,P(S1[1]+1.5),ex=exm(95,75)); F.add(68,sy23,P(S3[1]+1.5),ex=exm(628,177)); F.add(60,r42,P(97.1,0,0,90),ex=exm(178,98)); F.add(61,w43,P(99.7),ex=exm(227,101))
    F.add(62,g44,P(S4[0],CU)@mate(g34,g44,a=0),ex=exm(325,113)); F.add(64,b45,P(103.0),ex=exm(395,113)); F.add(65,w46,P(124.05),ex=exm(445,126)); F.add(66,g47,P(S3[0],CU)@mate(g33,g47,a=0),ex=exm(512,138))
    F.add(69,r49,P(200.1,0,0,90),ex=exm(710,201)); F.add(70,w50,P(202.65),ex=exm(763,204)); F.add(71,g51,P(S2[0],CU)@mate(g31,g51,a=0),ex=exm(852,218)); F.add(73,g52,P(S52),ex=exm(985,288))
    F.add(75,br54,P(NB),ex=exm(1572,343)); F.add(76,WM,P(SW0),ex=exm(1662,370)); e61=exm(1702,356); F.add(88,c61,ex=e61); F.add(3,gk1,P(L),ex=(0,0,45)); F.add(84,sl57,B(403.5),ex=exm(1797,398)); F.add(85,f58,ex=exm(1868,408)); F.add(86,w59,P(410.05),ex=exm(1948,411)); F.add(87,n60,P(413.1),ex=exm(1990,420))
    # — привод спидометра —
    off=lambda t: tuple(np.array(e61)+_et*t); F.add(77,GS,P(SW0)@GT,ex=off(65)); F.add(79,orn,V(TS-9.3),ex=off(105)); F.add(78,nip,V(0),ex=off(130)); F.add(80,stp,V(TS+3.02),ex=off(175)); lt=V(TS+5.85,DG+LUG[0],SWM+LUG[1]); W8T=fast.spring_washer(8,'T'); F.add(82,W8T,lt,ex=off(195)); F.add(81,fast.bolt(8,20),lt@Tr(0,0,W8T.info['h']),ex=off(225))
    # — промежуточный вал —
    F.add(32,cnt,P(zc0,CU),ex=exc(1246,188)); F.add(34,key30,KT,ex=[(355-(CU+26),0,(px-1481.9)/1.315-s) for px,s in zip((1083,1136,1191,1241,1300),WC)])
    F.add(50,g36,P(S1[0],CU),ex=exc(478,38)); F.add(49,sp35,P(58,CU),ex=exc(556,65)); F.add(45,g34,P(S4[0],CU),ex=exc(645,108)); F.add(41,g33,P(S3[0],CU),ex=exc(753,137)); F.add(39,g32,P(SR[0],CU),ex=exc(868,188)); F.add(35,g31,P(S2[0],CU),ex=exc(957,221))
    F.add(54,r37,P(22.3,CU,0,90),ex=exc(391,23)); F.add(55,br38,P(5.6,CU),ex=exc(333,14)); F.add(56,r39,P(3.2,CU,0,90),ex=exc(270,4)); F.add(57,cap40,P(.05,CU),ex=exc(213,1))
    F.add(31,br28,P(L+4.8-21,CU),ex=exc(1527,344)); F.add(30,r27,P(L,CU,0,90),ex=exc(1591,351)); F.add(29,gk26,P(L,CU),ex=exc(1664,350)); F.add(28,n25,P(L+4.9,CU),ex=exc(1727,362)); e24=exc(1796,362); F.add(27,c24,P(L,CU),ex=e24)
    F.per(20,2,'КПП: болты поз. 17 даны на одну крышку (4 шт.), а стоят у двух — поз. 24 и поз. 15 (на чертеже показаны у обеих)'); F.add(20,B10,[P(L+8.02+WS10.info['h'],*q) for q in CC]+[B(-12.02-WS10.info['h'],*q) for q in FC],ex=[(e24[0],0,e24[2]+52)]*4+[(0,0,sx(300,'p')+20)]*4)
    # — блок заднего хода —
    TI=P(SR[0],CU)@mate(g32,g18,a=IAZ,z=SI[0]-SR[0]); F.add(21,g18,TI,ex=exi(843,252)); F.add(22,rb19,[P(184.6,IU,IV),P(282.4,IU,IV)],ex=[exi(1007,202),exi(1220,300)]); F.add(23,sp20,P(220.8,IU,IV),ex=exi(1117,251)); F.add(24,ax21,P(152,IU,IV),ex=exi(1410,257)); F.add(25,s22,P(L+.55,*ST),ex=exi(1590,354))
    # — люк, пробки —
    LH=LV(209.,-106.,HV); nh=lambda t:(0,t,0); F.add(5,gk3,LH,ex=nh(78)); F.add(9,c7,LH@Tr(0,0,.8),ex=nh(147)); hb=[LH@Tr(x,y,6.82) for x,y in HP]; F.add(8,WS10,hb,ex=nh(195)); F.add(7,B1016,[t@Tr(0,0,WS10.info['h']) for t in hb],ex=nh(222))
    F.add(6,pl4,LV(285.,-157.,99.6),ex=(0,165,48)); F.add(26,pl23,frame((-78,-106.2,118),(0,-1,0),(0,0,1)),ex=(225,0,110))
    # — порты —
    F.port('фланец',P(SF),'торец выходного фланца (центр GBOX_OUT); центрирующая выточка Ø95×2,5, под ней гайка М30 (S=46) в колодце Ø64',D=95.0,t=14.0); F.port('фланец болты',[P(SF,*q) for q in FB],'4 сквозных отверстия Ø14,5 на Ø130 (как у моста, рис. 29); толщина фланца 14',d=14.5,D=130.0,grip=14.0)
    F.port('крышка кпп',frame((TOP,(OPN[2]+OPN[3])/2,(OPN[0]+OPN[1])/2),(1,0,0),(0,0,-1)),'верхняя плоскость картера: +Z вверх, +X вперёд; пояс 348×202, окно 316×154 (r=12), середина окна смещена влево на 27 от оси валов',W=TV[1]-TV[0],Lx=L-2,w=OPN[3]-OPN[2],lx=OPN[1]-OPN[0])
    F.port('крышка кпп болты',[frame((TOP,v,q),(1,0,0),(0,0,-1)) for q,v in TB],'8 резьбовых М10 глубиной 22: семь под болты поз. 36 рис. 25, последняя рамка — установочный болт поз. 12 с сапуном',d=10.0,P=1.5,h=22.0)
    F.port('вилка 4 и 5 передач',P((S1[1]+S4[0])/2,0,0),'середина диска синхронизатора 4–5: Ø118×8, ось +Z назад; ход ±10',D=118.0,t=8.0); F.port('вилка 2 и 3 передач',P((S3[1]+S2[0])/2),'середина диска синхронизатора 2–3: Ø132×8; ход ±10',D=132.0,t=8.0); F.port('вилка 1 передачи и зх',P(S52-13+4.6),'середина канавки ступицы шестерни 1-й передачи и ЗХ (нейтраль): Ø74 по дну, ширина 9,2; ход вперёд 27, назад 24',D=74.0,w=9.2)
    F.port('привод спидометра',V(TS+25),'торец штуцера М18×1,5, +Z — наружу (влево-вверх); квадрат 5,2 внутри на глубине 16',d=18.0,P=1.5)
    F.port('цилиндр сцепления болты',[LV(*q,BRV) for q in BR3],'три бобышки на левой стенке картера КПП: первые две рамки — М10 глубиной 22, третья — М12 глубиной 24 (кронштейн рабочего цилиндра, рис. 22)',d=10.0,P=1.5)
    F.port('первичный вал носок',B(NS),'передний торец первичного вала: цапфа Ø25×22 под подшипник в маховике, за ней шлицы 10×32×40',d=25.0)
for a,b in((1,[4,12,32,74]),(83,[88,84])): F.skip(a,'ASM',of=b)
F.skip(2,'ALT',of=1,note='3206.70-10 с повышающей 5-й передачей')
for a,b in((13,12),(33,32),((36,37,38),35),(40,39),((42,43,44),41),((46,47,48),45),((51,52,53),50),(59,58),(63,62),(67,66),(72,71)): F.skip(a,'ALT',of=b)
F.skip(19,'DUP',of='04.009',note='подшипник цапфы первичного вала стоит в маховике: построен на рис. 4, поз. 1')
F.notes+=['КПП: межосевое 108 мм — по диаметрам шестерён чертежа (41 и 13 зубьев, m=4)',
 'КПП: числа зубьев приняты под передаточные 6,45–3,56–1,98–1,275–1,00, ЗХ 6,15: 22/45, 25/40, 30/31, 40/23, 41/13, 20–22/15–41',
 'КПП: зубья промежуточных шестерён косые (на чертеже условно прямые)',
 'КПП: крепёж, которого нет строками в каталоге (болты крышки поз. 61, стопора поз. 22, шайбы крышек поз. 15 и 24, 4 болта М16 к картеру сцепления), дан именованными частями этих деталей',
 'КПП: подшипники приняты 60×110×22, 50×110×27, 35×80×21, 30×62×16 — по размерам чертежа']
F.view=[dict(dir='68,12',ex=1.0),dict(dir='90,0',ex=0,cut='y=-60')]
F.save()
