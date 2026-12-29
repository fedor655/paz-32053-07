"""Рис. 67 — боковина кузова правая с остеклением: каркас, наружные панели, молдинги, арки, окна.
Всё чертится в развёртке борта: x = X машины, y = высота Z на наружной поверхности, z — наружу от неё (−off). WL() кладёт готовую деталь на поверхность layout.CONTOUR."""
import sys,os; sys.path.insert(0,os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from registry import *; from layout import *; import layout as LY; from sheet import *; import sheet as SH
from scipy.interpolate import PchipInterpolator
F=Fig(67); F.dups()
# ════════ развёртка → борт ════════
_K=CONTOUR[CONTOUR[:,1]<2712]; KZ=_K[:,1]; _SN=np.array([LY.side_pt(-2200.,z,-1)[1] for z in KZ]); _SN[:,0]=0
# ── передний загиб борта (X > ≈650, layout.py «Обводы кузова»): на сколько поверхность у X отходит внутрь от прямого борта. Угол кузова в плане — дуга RC_F, начало дуги XT(z)
def _bow():
    Z=_K[:,1]; w,rc,b=np.array([LY._shape(z)[:3] for z in Z]).T; k=2*b/950**2; q=w-rc
    for _ in range(12): q=w-rc+rc*np.sin(np.arctan(k*q))
    xt=LY._XF(Z)-b*(q/950)**2-rc*np.cos(np.arctan(k*q)); D=lambda x: rc-np.sqrt(np.maximum(rc**2-np.maximum(x-xt,0)**2,1)); e=D(815.)-np.array([side_y(z)-side_pt(815.,z)[0][1] for z in Z]); return [PchipInterpolator(Z,v) for v in(xt,rc,e)]
_xt,_rc,_eb=_bow()
def bend_in(x,z):
    x,z=np.asarray(x,float),np.clip(np.asarray(z,float),_K[0,1],_K[-1,1]); r=_rc(z); return r-np.sqrt(np.maximum(r*r-np.maximum(x-_xt(z),0)**2,1.))-_eb(z)*np.clip((x-740.)/75.,0,1)
def _srf(x,y):
    """глубина поверхности |Y|, наружная нормаль n и вектор глубины v в плоскости X=const (v·n=1), всё для левого борта: у правого Y с минусом"""
    c=lambda a: np.interp(y,KZ,a); e=.05; b=bend_in(x,y); gz=-c(_SN[:,2])/-c(_SN[:,1])-(bend_in(x,y+e)-bend_in(x,y-e))/.1; gx=-(bend_in(x+e,y)-bend_in(x-e,y))/.1
    n=np.stack([-gx,np.ones_like(gx),-gz],-1); l=np.linalg.norm(n,axis=-1,keepdims=True); v=n*[0,1,1]; return c(_K[:,0])-b,n/l,v*l/(v*v).sum(-1,keepdims=True)
def _map(V):
    """развёртка → борт; на переднем загибе (X > ≈620) глубина мерится по нормали, а стенки стоек остаются в плоскостях X"""
    f,_,v=_srf(V[:,0],V[:,1]); return np.stack([V[:,0],-f-V[:,2]*v[:,1],V[:,1]+V[:,2]*v[:,2]],1)
KZF=np.unique(np.concatenate([np.linspace(a,b,1+max(1,int(np.ceil((b-a)/40)))) if a>1100 else [a,b] for a,b in zip(KZ[:-1],KZ[1:])]))      # на загибе ряды по высоте чаще: соседние листы ложатся без щелей и врезаний
def WL(s):
    """деталь из развёртки → на борт (гиб точно по граням layout.CONTOUR, впереди X≈620 — ещё и по загибу угла; рамки отверстий едут следом)"""
    lo,hi=bbox(s); xc=[x for x in np.arange(630.,815.,18.) if lo[0]<x<hi[0]]; return SH._warp(s,I(),[(1,KZF if xc else KZ)]+([(0,xc)] if xc else []),_map,.004)
def _shr(x,y):
    """наклон отверстия, вычерченного поперёк развёртки: на загибе его ось идёт по нормали, как и винт"""
    _,n,v=_srf(np.array([float(x)]),np.array([float(y)])); return np.array([[1,0,n[0,0],0],[0,1,n[0,2]-v[0,2],0],[0,0,1,0]],float)
def WF(x,y,z=0.,n=(0,0,1),u=None):
    """рамка на борту: точка развёртки (x,y,z), +Z вдоль n (в осях развёртки), +X вдоль u"""
    if x>610 and n[0]==0 and n[1]==0: x,y=(_shr(x,y)@np.array([0,0,z,1.])+[x,y,0])[:2]      # крепёж поперёк листа стоит по нормали к загибу
    o,a=_map(np.array([[x,y,z],[x+n[0]*.5,y+n[1]*.5,z+n[2]*.5]],float)); q=None
    if x>610 and n[0]==0 and n[1]==0: _,m,_=_srf(np.array([x-0.]),np.array([y])); a=o+m[0]*[1,-1,1]*n[2]
    if x>610 and abs(n[0])==1: a=o+np.array(n,float)
    if u is not None: q=_map(np.array([[x+u[0]*.5,y+u[1]*.5,z+u[2]*.5]],float))[0]-o
    return frame(o,a-o,q)
# ════════ отверстия под крепёж соседей: саморезы обивки и пола, винты люков, болты сидений и поручней — по готовым рисункам (каждая стойка сверлится там, где в неё входит винт) ════════
def _neib(figs):
    """оси крепежа соседних рисунков, входящего в каркас борта: (рамка: +Z к головке, Ø отверстия, длина)"""
    H=[]
    for n in figs:
        try: D_=load(n)
        except FileNotFoundError: continue
        inf=[p['info'] for p in D_['parts']]
        for u,i,M_,_ in D_['inst']:
            q=inf[i]; k,d,L_=q.get('kind'),float(q.get('d') or 0),float(q.get('L') or 0)
            if k in('bolt','screw','rivet') and abs(M_[1,3])>1060 and d and d<=12: H.append((np.asarray(M_,float),3.5 if k=='rivet' else 3.6 if d<=4.3 else 5.7 if k=='screw' else 6.1 if d<=6 else d+1,L_))
        if n==82:
            for t in D_['ports'].get('уголки боковин М10',dict(T=[]))['T']: H.append((np.asarray(t,float)@Tr(0,0,20),11.,46.))
    return H
_HN=_neib((60,70,71,72,74,77,79,82,84,86,87,89)); _add=F.add
def bored(k,part,at=None,mat=None,ex=None,**kw):
    """F.add, но деталь каркаса в каждом месте получает отверстия под реально входящие в неё винты; без отверстий — общая сетка"""
    p0=as_part(part,mat or 'steel'); L=[np.eye(4)] if at is None else [np.asarray(at,float)] if np.shape(at)==(4,4) else [np.asarray(t,float) if np.shape(t)==(4,4) else Tr(*t) for t in at]; S_=p0.solid(); b=np.array(S_.bounding_box())
    exs=[(0,0,0)]*len(L) if ex is None else [ex]*len(L) if np.ndim(ex)==1 else list(ex); free=[]
    for t,e in zip(L,exs):
        J=np.linalg.inv(t); C=[]
        for M_,D_,l in _HN:
            m=J@M_; o,z=m[:3,3],m[:3,2]; q=np.array([o+z*.5,o-z*l]); lo,hi=q.min(0)-D_/2,q.max(0)+D_/2
            if (lo>b[3:]).any() or (hi<b[:3]).any(): continue
            if (tf(cyl(D_*.8,l+.5,-l,n=6),m)^S_).volume()>.3: C.append(tf(cyl(D_,l+1.5,-l-1,n=12 if D_<5 else 18),m))
        if not C: free.append((t,e)); continue
        _add(k,Part([(diff(s,C),m_) for s,m_ in p0.bodies],**p0.info),t,ex=e)
    if free: _add(k,part,[t for t,_ in free],mat=mat,ex=[e for _,e in free],**kw)
    return part
FR={23,24,25,27,28,30,34,36,38,40,43,46,48,50,52,53,55,57,59,62,64,69,70,72,75,76,78,79,80,82,87,89,90,91,92,93,95,96,99,100,102}      # строки каркаса, которые сверлятся по месту
F.add=lambda k,part,*a,**kw: (bored if int(F.uid(k)[3:]) in FR else _add)(k,part,*a,**kw)
def sep(*P):
    """приваренные друг к другу листы: каждый следующий без общего объёма с предыдущими"""
    o=[]
    for q in P: o.append(diff(q,o) if o else q)
    return o
# ════════ гнутые профили ════════
def bp(pts,t,side=1,r=1.6,k=2):
    """лента толщиной t по ломаной наружной грани; k — хорд на гиб 90°"""
    o=SH._nseg; SH._nseg=lambda r_,a: max(1,int(round(k*abs(a)/90)))
    try: q=SH._strip(pts,t,r,side)
    finally: SH._nseg=o
    return CrossSection([list(map(tuple,q))],FillRule.NonZero)
def vp(cs,y0,y1): return on('xz',ext(cs,y1-y0)).translate((0,float(y1),0))         # стойка: сечение (x,z), высота y0…y1
def hp(cs,x0,x1): return on('yz',ext(cs,x1-x0,x0))                                   # пояс: сечение (y,z), длина x0…x1
def bx(x0,x1,y0,y1,z0,z1): return box(x1-x0,y1-y0,z1-z0,(x0,y0,z0),'lll')
def zc(d,x,y,z0,z1,n=None): b=cyl(d,z1-z0,z0,n=n); return (b.transform(_shr(x,y)) if x>610 else b).translate((float(x),float(y),0))          # цилиндр поперёк борта
def yc(d,x,z,y0,y1,n=None): return on('zx',cyl(d,y1-y0,y0,n=n)).translate((float(x),0,float(z)))  # цилиндр вдоль высоты
def xc(d,y,z,x0,x1,n=None): return on('yz',cyl(d,x1-x0,x0,n=n)).translate((0,float(y),float(z)))  # цилиндр вдоль борта
def spots(P,z,out=True,d=5.5):
    """точки контактной сварки (лунки) на плоскости z"""
    s=cyl(d,.35,-.3,n=8,d2=d*1.12); s=s if out else s.mirror((0,0,1)); return [s.translate((float(x),float(y),float(z))) for x,y in P]
def UP(x,y,z): return frame((x,y,z),(0,1,0),(1,0,0))                                 # деталь «стоя»: её z — вверх, y — внутрь салона
def SD(x,y,z,s=1): return frame((x,y,z),(s,0,0),(0,1,0))                              # лицом вдоль борта (s=+1 вперёд), x детали — вверх
def IN(x,y,z): return frame((x,y,z),(0,0,-1),(1,0,0))                                 # деталь лицом в салон
# ════════ проёмы и опорные размеры ════════
XR,XF=-5039.5,814.4                                              # стыки с задком и передком
_o=lambda n: OPEN[n][1:]
W1,W2,W3,W4=_o('wR1'),_o('wR2'),_o('wR3'),_o('wR4')
D,R,G=_o('door'),_o('door_rear'),_o('grille'); HB,HT=_o('bat_hatch'),_o('tool_hatch')
XA=(-WB,0.); ZA=ARCH_CUT['z']; RA=ARCH_CUT['r']; ZM0,ZM1=Z_MOULD
B=1.05                                                           # начало каркаса под листом
EP=np.array((0.,-1000.,-1480.)); ep=lambda x=0,y=0,z=0: tuple(EP+(x,y,z))      # вынос наружных панелей (вниз и наружу, как на чертеже) и добавка к нему
EW=lambda y,z=0,x=0: (x,-y,2950.+z)                               # вынос окон: вверх, порядок снаружи внутрь — уплотнитель, замок, стекло, рамки
PF,PB,PI,PA='paint_grey','paint_body','panel_int','paint_accent'
# ── раскладка крепежа: заклёпки молдингов (поз. 6), винты арок и капельника ──
ML,MS=(R[1]+48.6,D[0]-49.2),(D[1]+23.2,XF-42.6); CAPX=13.            # концы молдингов: длинного и короткого (по фотографиям правого борта: у двери 79 в 28 мм от щели, перед пассажирской дверью — вместе с полосами, спереди X=793); вылет заклёпки наконечника
RVX={('L',ZM1):np.linspace(ML[0]+40,ML[1]-40,15),('L',ZM0):np.linspace(ML[0]+40,ML[1]-40,15),('S',ZM1):np.linspace(MS[0]+40,MS[1]-40,11),('S',ZM0):np.linspace(MS[0]+40,MS[1]-40,10)}
RVC=[(e-CAPX if k==0 else e+CAPX,z,k) for z in(ZM1,ZM0) for M_ in(ML,MS) for k,e in enumerate(M_)]      # 8 заклёпок наконечников
RVP=[(x,z) for (_,z),X in RVX.items() for x in X]
AO=(560.,550.); LX=538.4; A13=np.linspace(7,173,13); AR=np.r_[7,19,30,44,57.5,71,84,96,109,122.5,136,150,161,173]      # контур стенки арки: радиус и высота центра (сверху шире, у концов уже — как на чертеже); LX — подрезка задней ноги задней арки под стойку 24
def RS(a): q=AO[1]-ZA; return (RA+q*math.sin(a)+math.sqrt((AO[0]-2)**2-(q*math.cos(a))**2))/2-(5.5 if math.cos(a)<-.95 else 2.5)      # радиус винтов — середина облицовки
SA=lambda A,x: [(x+RS(a)*math.cos(a),ZA+RS(a)*math.sin(a)) for a in np.radians(A)]
DRX=np.linspace(XR+30,XF-30,32); YDR=2630.
def hz(d,P,z0,z1,n=6): return [zc(d,x,y,z0,z1,n) for x,y in P]
def holes(b,P,d=3.4,z0=-9.,z1=9.,n=6):
    """пробить отверстия под заклёпки и винты там, где они попадают на деталь"""
    q=b.bounding_box(); P=[(x,y) for x,y in P if q[0]-3<x<q[3]+3 and q[1]-3<y<q[4]+3]; return diff(b,hz(d,P,z0,z1,n)) if P else b
RIV=RVP+[(x,z) for x,z,_ in RVC]; SCR=SA(A13,XA[1])+SA(AR,XA[0]); DRP=[(x,YDR) for x in DRX]
# ── стойки проёмов 3205-5401196 (закрытое сечение 32,5×40), стойки 22 и 53 ──
def rt(x0,x1,z0=-B-40,z1=-B,t=2.,r=4.): return CrossSection([list(map(tuple,fillet2([(x0,z0),(x1,z0),(x1,z1),(x0,z1)],r,True,2)))])-CrossSection([list(map(tuple,fillet2([(x0+t,z0+t),(x1-t,z0+t),(x1-t,z1-t),(x0+t,z1-t)],r-t,True,2)))])
YT=2596.7                                                        # верх стоек под полкой верхнего пояса
def top_notch(s): return s-bx(-9e3,9e3,2584.6,2700,-2.75,9)       # верхний конец заходит за полку пояса 58
ZS30,ZS42=R[2]-9.,D[2]-2.; DZR=R[2]-514.; HS42=64.; ZBD=ZS42-HS42; DZD=D[3]-2488.5      # верх поясов-порогов задней и пассажирской дверей; высота порога пассажирской двери и низ кузова под ней (фото правого борта: Z≈410); DZD — сдвиг верхнего пояса 66 и всего, что на нём, от прежней высоты проёма
P24=(R[1]+2.7,R[1]+35.2); P64=(D[0]-34.9,D[0]-2.4); P67=(D[1]+2.4,D[1]+34.9)
def door_post(p,y0,cons=False):
    s=top_notch(vp(rt(*p),y0,YT))
    if cons: s=s-bx(FX['n1']-31,p[1]+9,724,866.5,-60,-12.9)       # вырез под конец консоли поперечины № 1 рамы (рис. 59)
    h=[xc(9,y,-21,p[0]-5,p[0]+5,12) for y in(1000,2060)] if p is P24 else []; return holes(diff(s,h) if h else s,RIV+[(x,y) for x,y in SCR if x<XA[0]-LX+9],3.4,-4,2)
F.add(34,WL(door_post(P24,ZS30+.1)),mat=PF); F.add(95,WL(door_post(P64,ZS42+.1)-zc(3.3,D[0]-10.1,1158.2,-46,-37,8)),mat=PF); F.add(99,WL(door_post(P67,ZS42+.1,True)),mat=PF)
F.skip(94,'ASM',of=95); F.skip(98,'ASM',of=99); F.skip(33,'ASM',of=[34,35])
# 22: швеллер с крючком внутренней полки (выноска чертежа), стенка к двери
xw=R[0]-2.7; c22=bp([(XR,-B),(xw,-B),(xw,-B-40),(xw-31,-B-40),(xw-31,-B-49)],1.6,-1)
YL,YH=1500.,1700.                                                # замок двери, поручень
p22=top_notch(vp(c22,ZS30+.1,YT))-bx(xw-3,xw+1,YL-56,YL+56,-38,-7); p22=union(p22,vp(bp([(XR-20,-B-.2),(XR+6,-B-.2)],1.4,-1),ZS30+.1,2584.5)); F.add(27,WL(p22)-union([tf(cyl(9.5,20,-10,n=16),T) for T in port(55,'проход стойка задняя',default=[frame((-5003.5,-1113,2564),(1,0,0),(0,1,0))])]),mat=PF)      # наружная полка заходит на 20 мм за боковую панель задка, как у левой стойки 66.061
u28=bp([(XR+1.7,-B-1.65),(xw-1.65,-B-1.65),(xw-1.65,-B-38.35),(xw-29,-B-38.35)],2.5,-1); r28=diff(vp(u28,YL-200,YH+60),[bx(xw-6,xw,YL-57,YL+57,-39.3,-2.8)]+[zc(8.5,xw-18,y,-B-42,-B-30,10) for y in(YL-170,YL-142,YL+100,YL+135)]); F.add(28,WL(r28),mat=PF)
F.skip(26,'ASM',of=[27,28])
ZMR=[float(np.mean([t[2,3] for t in np.reshape(port(63,k_,default=[Tr(0,0,z_)]),(-1,4,4)) if t[1,3]<=0])) for k_,z_ in(('зеркало верх',2145.),('зеркало низ',1967.))]      # окна в передней стенке под гайки кронштейнов зеркала на стойке передка (рис. 63)
# 53: швеллер стенкой к передку, полки назад, отбортовка
xs11=lambda y,d=21.,D=11: xc(D,0,0,-5,3,14).transform(np.array([[1,0,0,0],[0,1,0,0],[_shr(XF,y)[0,2],0,1,0]],float)).translate((XF,float(y),-d))      # отверстие вдоль X: на загибе ось остаётся прямой
c53=bp([(782.1,-1.15),(XF,-1.15),(XF,-39.4),(782.1,-39.4),(782.1,-B-30)],1.5,-1); p53=diff(top_notch(vp(c53,497,YT)),[xs11(y) for y in(560,800,1050,1400,1700,2050,2400)],[xs11(z_+q,7.6,15) for z_ in ZMR for q in(-16,16)]); F.add(78,WL(holes(p53,RIV,3.4,-4,2)),mat=PF)
# ════════ продольные пояса ════════
# 58: гнутый замкнутый профиль с полкой-отбортовкой окна
c58=bp([(2585,-B),(2638,-B),(2638,-B-40),(2597,-B-40),(2597,-B-1.6)],1.5,-1); HEM=[(W1[0]+106,W2[1]-106),(W3[0]+106,W4[1]-106)]; JN=[hp(poly2([(2588,-B-1.45),(2637,-B-1.45),(2637,-B),(2588,-B)]),XR-11,XR+3),hp(poly2([(2588,-4.9),(2637,-4.9),(2637,-3.6),(2588,-3.6)]),XF-6,XF+10),hp(poly2([(2588,-4.9),(2637,-4.9),(2637,-B-1),(2588,-B-1)]),XF-6,XF-.05)]      # накладки под стыки наружных листов у задка и передка: в стык 1 мм просвечивала улица (допущение)
p58=diff(union(hp(c58,XR,XF),JN,[bx(*h_,2585,2596.5,-B-.1,0) for h_ in HEM]),[zc(9.6,x,2618,-B-44,-B-36,14) for x in(-1560,-905)]); F.add(87,WL(holes(p58,DRP,3.3,-5,2)),mat=PB)
nb_=Part(fast.tapped(union(cyl(15,1.4,0,c=0,c2=.4),cyl(9,19.1,-19,c=.8,c2=0,n=20)),[Tr(0,0,1.4)],6,1.,22),'zinc',proxy=union(cyl(15,1.4),cyl(9,19.1,-19))-cyl(5.4,99,-50,n=12),kind='nut',h=1.4,d=6.)      # гайка-втулка: буртик на листе, втулка М6 за ним
F.add(88,nb_,[WF(x,2618,-B-40.02,(0,0,-1)) for x in(-1560,-905)],ex=(0,120,0)); F.skip(86,'ASM',of=[87,88])
# 59/56: подоконные
c59=bp([(1653,-B),(1565,-B),(1565,-B-40),(1640,-B-40),(1640,-B-1.6)],1.5,1)
A24,A64,A67=P24[1]+.1,P64[0]-.1,P67[1]+.1
F.add(89,WL(holes(union(hp(c59,A24,A64),bx(*HEM[0],1641.5,1653,-B-.1,0)),RIV,3.4,-5,2)),mat=PB)
F.skip(81,'ASM',of=[82,83,84])
# 36/47: средний и надарочный — С-профиль стенкой к листу
Y36=(1125.5,1195.5); c36=bp([(Y36[0]+15,-B-40),(Y36[0],-B-40),(Y36[0],-B),(Y36[1],-B),(Y36[1],-B-40),(Y36[1]-20,-B-40)],1.5,-1)
XL4=((HT[0]+HT[1])/2,(HB[0]+HB[1])/2); XN36=[x+q for x in XL4 for q in(-230,230)]; ZH4=-22.                                 # середины люков; болты петель крышек
p36=diff(hp(c36,A24,A64),[yc(7,x,ZH4,Y36[0]-3,Y36[0]+4,12) for x in XN36])

BTN=port(55,'проход пояс кнопки',default=[frame((-1690,-1229,1160),(0,0,1),(1,0,0))]); F.add(50,WL(holes(p36,RIV,3.4,-5,2))-union([tf(cyl(8.5,90,-45,n=16),T) for T in BTN]),mat=PF); nut6s=Part(fast.tapped(union(cyl(18,1.5,c=0,c2=.3),cyl(11,8.5,c=0,c2=.6)),[Rx(180)],6,1.,9),'zinc',proxy=union(cyl(18,1.5),cyl(11,8.5))-cyl(5.4,30,-9,n=12),kind='nut',h=8.5,d=6.); F.add(51,nut6s,[WF(x,Y36[0]+1.55,ZH4,(0,1,0),(1,0,0)) for x in XN36],ex=(0,0,70)); F.skip(49,'ASM',of=[50,51])
def ear47(x0):
    """ушко крепления воздушного фильтра: полка внутрь салона на верху пояса 47, косынка, подогнутый нос, паз под болт М8 (в составе пояса «в сборе» 3205-70-5401046)"""
    p=diff(ext(poly2([(-28,-22),(28,-22),(28,54),(16,66),(-16,66),(-28,54)],3),3),ext(slot2(22,9,90,(0,44)),9,-3)); u=box(56,3,26,(0,2.6,-25.9),'ccl'); r=hull(box(3,3,24,(0,5.5,-24),'ccl'),box(3,46,1,(0,28,-.9),'ccl'))
    return tf(union(p,u,r),UP(x0,Y36[1]+.1,-B-41.6))
XE47=(170.,425.)
# ── арка колеса (уголок по дуге с полкой и усилителем) ──
def arc(r,a0=0,a1=180,n=60,c=(0,ZA)):
    a=np.radians(np.linspace(a0,a1,int(round(n*abs(a1-a0)/180))+1)); return np.stack([c[0]+r*np.cos(a),c[1]+r*np.sin(a)],1)
def disc(r,yb,x=0): return poly2([(x+r,yb),*[(x+a,b) for a,b in arc(r)],(x-r,yb)])
def dsk(r,zc,yb,x=0): return poly2([(x+r,yb),*[(x+a,b) for a,b in arc(r,c=(0,zc))],(x-r,yb)])
YB=497.; Aout=lambda e=0,yb=YB,x=0: dsk(AO[0]+e,AO[1],yb,x); Ain=lambda e=0,yb=YB: dsk(RA+e,ZA,yb-9)
def arch(k):
    """арка колеса: стенка к листу, полка внутрь по кромке выреза, отбортовка полки; k=1 — задняя, с подрезкой под стойку"""
    s=union(ext(Aout()-Ain(.1),1.5,-B-1.5),ext(dsk(RA+1.6,ZA,YB)-Ain(.1),40,-B-40),ext(dsk(RA+17,ZA,YB)-Ain(.1),1.5,-B-40)); s=s-bx(-900,-LX,400,1300,-60,9) if k else s
    return holes(s,SA(AR if k else A13,0),3.3,-5,2)
def ausil():
    """усилитель арки (3205-5401074, на рис. 66 — отдельная строка): дуговая накладка с полкой внутрь"""
    v=poly2([(0,ZA)]+[tuple(q) for q in arc(900,92,136)]); u=lambda a,b: poly2(arc(b,88,140,80).tolist()+arc(a,88,140,80).tolist()[::-1])^v; return holes(union(ext(u(543,568),1.5,-B-3.05),ext(u(543,544.5),23.5,-B-25)),SA(A13,0)+SA(AR,0),3.3,-9,2)
for k,x in enumerate((XA[1],XA[0])): F.add(48,asm(('Арка колеса',WL(arch(k)),PF),('Усилитель арки',WL(ausil()),PF,(0,45,0))),Tr(x,0,0))
def off_arch(s,x):
    """вырезать место под полку и стенку арки"""
    return diff(s,ext(disc(RA+17.8,0,x),4,-43.2),ext(disc(RA+1.7,0,x),99,-60),ext(Aout(.2,YB-9,x)-(rect2(60,3000,0,(x-LX-30.1,900)) if x<-9 else rect2(1,1,0,(x,0))),9,-B-1.6))
# ── раскосы арок (пол) — швеллер, в который входит конец консоли рамы ──
YC=(799.,871.); cR=bp([(YC[0],-B-40),(YC[0],-B),(YC[1],-B),(YC[1],-B-40)],1.5,-1); XP38=(-2974.,HT[0]-1.1)
F.add(52,WL(off_arch(hp(cR,-3240,XP38[0]-.1),XA[0])),mat=PF); F.add(70,WL(off_arch(hp(cR,A67,-340),XA[1])-bx(-790,FX['n1']+32,790,805,-60,-12.9)),mat=PF); F.add(76,WL(off_arch(hp(cR,340,782),XA[1])),mat=PF)
# пластина крепления правого переднего кожуха
s=union(ext(rect2(60,34,4),3),box(60,3,62,(0,-15.5,0),'ccl')); s=diff(s,tf(cyl(9,20,-10),Tr(0,-15,38)@Rx(90)),[tf(box(30,20,30,a='ccc'),Tr(sx*34,-15,66)@Ry(45*sx)) for sx in(1,-1)]); pl52=on('zx',s.rotate((0,0,-90))).translate((674,YC[1]+.1,-B-24)); F.add(77,WL(pl52),mat=PF)
# ── нижние пояса у арки ──
cL=bp([(YB,-B-40),(YB,-B),(YB+40,-B),(YB+40,-B-40)],1.5,-1)
F.add(69,WL(off_arch(hp(cL,A67,-470),XA[1])),mat=PF); F.add(75,WL(off_arch(hp(cL,480,782),XA[1])),mat=PF)
# ── стойка 38: корытце, открытое в салон; в окно правой стенки входит консоль поперечины № 3 ──
c38=bp([(XP38[0],-B-40),(XP38[0],-B),(XP38[1],-B),(XP38[1],-B-40)],1.5,-1); F.add(53,WL(vp(c38,YB,Y36[0]-.1)-bx(XP38[1]-14,XP38[1]+9,724,866.5,-60,-12.9)-zc(3.4,-2942,752,-5,3,10)),mat=PF)
# ── средние стойки (шляпа полками к листу) с вырезами под рихтовочные профили ──
YS=(1240.,1360.); Y3=(Y36[1]+.1,1564.9)
def hatc(cx,wi,fl=15,t=1.5): return bp([(cx-wi/2-fl,-B),(cx-wi/2,-B),(cx-wi/2,-B-40+t),(cx+wi/2,-B-40+t),(cx+wi/2,-B),(cx+wi/2+fl,-B)],t,-1)
def mid(cx,wi,notch=True):
    s=vp(hatc(cx,wi),*Y3); h=[zc(6.5,cx,y,-B-43,-B-37,10) for y in(1300,1470)]; return diff(s,h,[bx(cx-60,cx+60,y-23,y+23,-B-10.2,3) for y in YS] if notch else [])
X61=(A24+(-2920-19.5))/2; X63=(-2920.,-2240.)
F.add(91,WL(mid(X61,34)),mat=PF); m63=WL(mid(0,36)); F.add(93,m63,[Tr(x,0,0) for x in X63],mat=PF)
X54=G[0]-2-33.; F.add(79,WL(mid(X54,36,False)),mat=PF)
# рихтовочные профили и раскосы задней арки
for y in YS: F.add(62,WL(hp(bp([(y-22,-B),(y-10,-B),(y-10,-B-9),(y+10,-B-9),(y+10,-B),(y+22,-B)],1.,-1),-3890,-1925)),mat=PF)
def brace(sg):
    x0=A24 if sg>0 else -2939.6; x1=X61-sg*18.6; c=bp([(-23,-14.5),(-23,-B-40),(23,-B-40),(23,-14.5)],1.5,1); a=math.degrees(math.atan2(-335,(x1-x0))); L=math.hypot(x1-x0,335)
    s=hp(c,-60,L+60); s=tf(s,Tr(x0,1548,0)@Rz(a)); s=s^bx(min(x0,x1)+.05,max(x0,x1)-.05,Y3[0],Y3[1],-60,0); return s
F.add(90,WL(brace(1)),mat=PF); F.add(90,WL(brace(-1)),mat=PF)
# ── верхние стойки между окнами: лицо — видимая полоса с подогнутыми кромками ──
def up_post(cs): s=vp(cs,1640.1,YT); return s-bx(-9e3,9e3,2584.9,2700,-2.7,9)-bx(-9e3,9e3,1600,1653.1,-2.7,9)
cx=(W1[1]+W2[0])/2; hw=(W2[0]-W1[1])/2
c62=CrossSection([fillet2([(cx-hw,0),(cx+hw,0),(cx+hw,-2.5),(cx+16,-2.5),(cx+16,-B-40),(cx-16,-B-40),(cx-16,-2.5),(cx-hw,-2.5)][::-1],[.6,0,3,3,0,.6,1.2,1.2][::1],True,2)],FillRule.NonZero)-rect2(29.6,37.8,2,(cx,-1.3-18.9)); F.add(92,WL(up_post(c62)),mat=PB)
cx=(W3[1]+W4[0])/2; hw=(W4[0]-W3[1])/2
c69=CrossSection([fillet2([(cx-hw,0),(cx+hw,0),(cx+hw,-2.5),(cx+1.9,-2.5),(cx+1.9,-11.6),(cx+20,-11.6),(cx+20,-B-40),(cx-20,-B-40),(cx-20,-11.6),(cx-1.9,-11.6),(cx-1.9,-2.5),(cx-hw,-2.5)][::-1],[.6,0,0,3,3,3,3,0,0,.6,1.2,1.2],True,2)],FillRule.NonZero)-rect2(37.2,26.8,2,(cx,-13-13.4))-rect2(1.,14,0,(cx,-1.4-7)); F.add(102,WL(up_post(c69)),mat=PB); F.skip(101,'ASM',of=102)
# ── косынки углов окон ──
def goss(sx,sy):
    """угол окна: (0,0) — угол проёма, проём в сторону (sx,sy)"""
    e=8.8; r=60.; P=[(-e,-e),(r+20,-e),(r+20,0),*[(r-r*math.sin(a),r-r*math.cos(a)) for a in np.radians(np.linspace(0,90,8))],(0,r+20),(-e,r+20)]
    s=ext(poly2([(sx*a,sy*b) for a,b in P]),.94,-3.5); return union(s,spots([(sx*a,sy*b) for a,b in((8,-4.6),(40,-4.6),(70,-4.6),(-4.6,8),(-4.6,40),(-4.6,70))],-3.5,False,5))
for sy,y in((1,1653.),(-1,2585.)):
    for sx,q in((1,0),(-1,1)): g_=WL(goss(sx,sy).translate((0,y,0))); F.add(85,g_,[Tr(w[q],0,0) for w in((W1,W2,W3) if q else (W1,W2,W3,W4))],mat=PB); q and F.add(85,WL(goss(sx,sy).translate((W4[1],y,-.05))),mat=PB)
# ── стойка проёма люков 39 с гайками и наружной накладкой ──
X39=(HT[1]+HB[0])/2; q=[(-26,-41),(-26,-24.5),(-9.9,-24.5),(-9.9,-1.1),(9.9,-1.1),(9.9,-24.5),(26,-24.5),(26,-41)]; p39=vp(bp([(X39+a,b) for a,b in q],1.8,-1),HB[2]-.9,Y36[0]-.1)-bx(X39-40,X39-13.5,1121,1130,-60,-10)-bx(X39+13.5,X39+40,1121,1130,-60,-10); N39=((1,880.),(-1,880.))
F.add(55,WL(diff(p39,[zc(7,X39+sx*15.,y,-60,-20,12) for sx,y in N39])),mat=PF)
F.add(56,nut6s,[WF(X39+sx*15.,y,-26.35,(0,0,-1)) for sx,y in N39],ex=(0,90,0)); F.skip(54,'ASM',of=[55,56,57])
q=[(-11,-21),(-11,0),(11,0),(11,-21)]; p57=vp(bp([(X39+a,b) for a,b in q],1.,-1,.8),HB[2]+.2,HB[3]-.2); F.add(57,WL(p57),mat=PB)      # узкая накладка между люками белая: на фотографии полоса между крышками прервана
# ── пояс 40: ступенька под крышки люков, пластины упоров замков, уголок ──
YB4=HB[2]-1.1; c40=bp([(473,-15),(473,-46),(YB4,-46),(YB4,-B),(496.6,-B)],2.,1)
DS=61.; DS42=34.; E30,E42=(XR,-4139.),(D[0]-74.,D[1]+80.)
F.add(59,WL(diff(hp(c40,XP38[1]+.1,A64)-bx(E42[0]-.15,9e3,400,ZS42+1.5,-60,0),[yc(10,x,-30,470,478,12) for x in(-2800,-2321,-1850)])),mat=PF)
Y60=YB4+17.2; Z60=-31.                                              # полка упора замка — на той же высоте и глубине, что у левого люка (рис. 66)
def lock60():
    """пластина крепления упора замка: гнутая скоба на поясе, косынки по краям, приварные гайки М6 под полкой"""
    s=hp(bp([(YB4+.1,-21),(YB4+.1,-44.2),(Y60,-44.2),(Y60,-20.6)],3.,1,2.),-45,45); r=[diff(hp(poly2([(Y60-2.5,-42),(Y60-2.5,-22),(YB4+3.2,-42)]),x-1.5,x+1.5),s) for x in(-43.4,43.4)]; s=diff(s,[yc(6.8,x,Z60,Y60-9,Y60+9,12) for x in(-28,28)])
    nt=fast.nut(6,kind='weld').bodies[0][0]; return asm(('Скоба',s,PF),('Косынка приварная',r,PF,(0,0,45)),('Гайка М6 приварная',[tf(nt,WF0(x,Y60-3.02,Z60,(0,-1,0),(1,0,0))) for x in(-28,28)],'zinc',(0,-25,0)))
def WF0(x,y,z,n,u=None): return frame((x,y,z),n,u)
b60=WL(lock60()); F.add(60,b60,[Tr(x,0,0) for x in XL4],ex=(0,0,110))
F.add(61,WL(diff(ext(bp([(A64-.05,YB4+61),(A64-.05,YB4+.1),(-1724.4,YB4+.1)],3.,-1,2.),30,-38),xc(9,YB4+39,-23,-1700,-1680,12),yc(9,-1708,-23,YB4-8,YB4+7,12))),mat=PF,ex=(0,0,120)); F.skip(58,'ASM',of=[59,60,61])
# ── пороги дверей: пояса-коробки 30 и 42, заглушки, опоры домкрата ──
XV,ZV,ZVT=D[1]-82.,-17.6,-34.; XG=(D[0]+D[1])/2; XU=(D[0]+57.,D[0]+149.)      # XV — ось ведущей створки; XU — винты упора ведомой (упор виден на фото под створкой у задней стойки)
def rs42(q=0.):
    """сечение порога пассажирской двери: коробка, наружная стенка ниже Z≈446 подана внутрь на 1 мм — на фото там граница света и тени; q — отступ внутрь"""
    return poly2(fillet2([(ZBD+q,-DS42+q),(ZS42-q,-DS42+q),(ZS42-q,-B-q),(ZS42-27.+.4*q,-B-q),(ZS42-30.+.4*q,-B-.9-q),(ZBD+q,-B-.9-q)],[max(.6,4-q),max(.6,4-q),max(.6,4-q),2,2,max(.6,4-q)],True,2))
def sill(y1,e,d,cut_=(),h=40.):
    s=hp(rt(y1-40,y1,-d,-B) if h==40 else rs42()-rs42(2.),*e); return diff(union(s,bx(e[0],e[0]+2,y1-h+2,y1-2,-d+2,-3) if h==40 else hp(rs42(1.9),e[0],e[0]+2)),[yc(8,x,-d/2-.5,y1-h-5,y1-h+4,12) for x in np.linspace(e[0]+90,e[1]-120,4)],list(cut_))
F.add(43,WL(sill(ZS30,E30,DS)),mat=PB); F.skip(42,'ASM',of=[43,44,45])
F.add(64,WL(sill(ZS42,E42,DS42,[yc(28,XV,ZV,ZS42-9,ZS42+6),yc(29.8,XV,ZV,ZBD-20,ZBD+9),yc(7,XG,ZV,ZS42-9,ZS42+6,12)]+[yc(9.5,x,ZV,ZS42-9,ZS42+6,12) for x in XU],HS42)),mat=PB); F.skip(63,'ASM',of=[64,65,66,68])
F.add(65,nut6s,WF(XG,ZS42-2.05,ZV,(0,-1,0),(1,0,0)),ex=(0,0,-90))
def plug(y1,xe,d):
    """заглушка торца пояса: крышка и юбка внутрь трубы"""
    o=rt(y1-40+.3,y1-.3,-d+.3,-B-.3,1.,3.8).hull(); i=rt(y1-37.8,y1-2.2,-d+2.2,-B-2.2,1.2,2.4)
    return union(hp(o,xe+.05,xe+1.55),hp(i,xe-12,xe+.1))-xc(8,y1-20,-d/2-.5,xe-2,xe+4,12)
F.add(44,WL(plug(ZS30,E30[1],DS)),mat=PF,ex=(140,0,-60)); F.add(44,WL(union(hp(rs42(.3),E42[1]+.05,E42[1]+1.55),hp(rs42(2.2)-rs42(3.4),E42[1]-12,E42[1]+.1))-xc(8,ZS42-HS42/2,-DS42/2-3,E42[1]-2,E42[1]+4,12)),mat=PF,ex=(140,0,-60))
def jack():
    """опора под домкрат: плита, стакан с конусным входом, два ребра; z=0 — низ пояса, вниз"""
    c=[cyl(22,21.5,-30.5,d2=20),cyl(26,3,-30.6,d2=21),cyl(9,30,-31)]; P=sep(ext(rect2(64,31,5),4,-4),cyl(33,26,-30,c=1.2,c2=0),union([hull(box(4,3,.5,(sx*30,0,-4.4),'ccl'),box(8,3,20,(sx*14,0,-24),'ccl')) for sx in(1,-1)])); P=[diff(q_,c) for q_ in P]; return asm(('Плита',P[0],PF),('Стакан под домкрат',P[1],PF,(0,0,-40)),('Косынка приварная',split(P[2]),PF,('r',25,-20)))
XJK=E42[1]-36.; jk=jack(); F.add(45,WL(jk.tf(UP(-4174,ZS30-40.1,-17.6))),ex=(0,0,-160)); F.add(66,WL(jk.tf(UP(XJK,ZBD-.1,-18.6))),ex=(0,0,-160))
# усилитель упора створки, направляющая втулка нижней опоры двери
XU0=sum(XU)/2; p43=plate(140,29,2.5,4).bodies[0][0]; p43=union(p43,[cyl(9.2,6,-6,n=16).translate((x-XU0,0,0)) for x in XU]); p43=fast.tapped(p43,[Tr(x-XU0,0,2.5) for x in XU],6,1.,12); F.add(67,p43,WF(XU0,ZS42+.2,ZV,(0,1,0),(1,0,0)),mat='steel_dark',ex=(0,0,140))
bsh=rev([(10.4,-HS42-2.5),(12.6,-HS42-2.5),(13.5,-HS42-1.6),(13.5,.05),(15.6,.05),(15.6,2.),(15.,2.6),(11.4,2.6),(10.4,1.6)],36); F.add(68,bsh,WF(XV,ZS42+.05,ZV,(0,1,0),(1,0,0)),mat='steel',ex=(0,0,140))
# ── косынки нижних углов дверных проёмов 29 (задние) и 34 (передние) ──
def corner(x0,yo,sg,y1,r=45.):
    """пластина в плоскости листа: закрывает скругление r угла проёма и лежит на лице пояса-порога"""
    P=[(.15,y1-36),(112,y1-36),(118,y1-30),(118,yo-8),(110,yo),(r+.1,yo),*[(max(.35,r-r*math.sin(a)),yo+r-r*math.cos(a)) for a in np.radians(np.linspace(0,84,7))[1:]],(.15,yo+r+4)]
    s=ext(poly2([(x0+sg*a,b) for a,b in P]),1.,-1.); return union(s,spots([(x0+sg*a,y1-b) for a in(16,46,76,104) for b in(28,14)],0,True,6))
for sg,x,row in((1,0,41),(-1,1,47)):
    for o_,y1 in((R,ZS30),(D,ZS42)): F.add(row,WL(corner(o_[x],o_[2],sg,y1,o_[4])),mat=PB)

# ════════ проём задней двери: ступенчатая рамка (выноска чертежа) ════════
XM=(R[0]+R[1])/2; MX=lambda b: tf(b.translate((-XM,0,0)).mirror((1,0,0)),Tr(XM,0,0)); ZP,ZF=-50.,-62.; XE=R[0]+24; YE=D[3]; YR=R[3]; YS_=YR-11.; YER=YR-42.; YJ=YER-45.1      # YE — верх проёма пассажирской двери (нижняя кромка утопленной полосы притвора); у задней: YR — верх проёма, YS_ — ступень притвора, YER — кромка под зажим уплотнителя
def ears(x0,x1,e,yt,yl,r=45.,yb=None):
    """полоса x0…x1 от yt вниз до края проёма yl; углы проёма скруглены (касание стороны на x0+e); yb — низ «ножек»"""
    A=np.radians(np.linspace(0,90,8)); L=[(x0+e+r-r*math.cos(a),yl-r+r*math.sin(a)) for a in A]; Rr=[(x1-e-r+r*math.sin(a),yl-r+r*math.cos(a)) for a in A]; yb=yl-r if yb is None else yb
    return poly2([(x0,yb),*([(x0+e,yb)] if e>0 else []),*L,*Rr,*([(x1-e,yb)] if e>0 else []),(x1,yb),(x1,yt),(x0,yt)])
c23=bp([(R[0]-1.1,-3),(R[0]-1.1,ZP),(R[0]+11,ZP),(R[0]+11,ZF),(XE,ZF)],1.5,-1)
def jamb(y0): s=vp(c23,y0,YR-.1); return s-bx(R[0]-1.05,XE+9,y0-9,517.6+DZR,-90,9)-bx(R[0]+11.05,XE+9,517+DZR,528.3+DZR,-90,ZF+.05)-bx(R[0]-1.05,XE+9,YS_-.6,2600,-90,9)-bx(R[0]-1.05,XE+9,YJ,2600,-90,ZF+.05)
j23=jamb(ZS30+.1); hj=[xc(9,YL+d,-22.5,R[0]-9,R[0]+3,14) for d in(-28,28)]
F.add(30,WL(diff(j23,hj)),mat=PB); F.add(40,WL(MX(j23)),mat=PB); F.skip(29,'ASM',of=[30,31,32])
F.add(46,WL(hp(bp([(a+DZR,b) for a,b in((507.5,-3),(507.5,ZP),(517.5,ZP),(517.5,ZF),(528.2,ZF))],1.5,-1),R[0]-1,R[1]+1)),mat=PB)
b31=fast.tapped(union(ext(rect2(104,27,3),4,-4),cyl(15,7.1,-11,c=.8,c2=0).translate((-28,0,0)),cyl(15,7.1,-11,c=.8,c2=0).translate((28,0,0)),box(70,3,20,(0,-12,-23.9),'ccl')),[Tr(d,0,0) for d in(-28,28)],8,1.25,13); F.add(31,WL(tf(b31,SD(R[0]-2.7,YL,-22.5))),mat='steel_dark',ex=(-120,0,0))
p32=fast.tapped(ext(rect2(28.6,90,3),4,-4),[Tr(-.8,d,0) for d in(-22,22)],6,1.,5); F.add(32,WL(tf(p32,IN(R[0]-17.15,YH,-45.15))),mat='steel_dark',ex=(0,140,0))
# 20 — верхняя панель проёма: у пассажирской двери снаружи, у задней — за верхом створки (упор уплотнителя); 21 — наружная, 19 — внутренняя с «ножками»
def head20(x0,x1,e,ys=2540.,ye=YE,r=45.): s=hp(bp([(2597,0),(ys,0),(ys,-10),(ye,-10)],1.,1,1.),x0,x1); return union(s-bx(-9e3,9e3,ye-80,ys-1,-20,-9),ext(ears(x0,x1,e,ys-.5,ye,r),1.,-11))
F.add(24,WL(head20(D[0]+.1,D[1]-.1,0.,r=D[4])),mat=PB); F.add(24,WL(head20(R[0]-.9,R[1]+.9,24.9,YS_,YER).translate((0,0,ZF+10))),mat=PB)
f21=ears(R[0]+.1,R[1]-.1,0.,2617.4,YR,R[4]); Y21=2574.; zig=hp(poly2([(Y21-4,-1.),(Y21-4,.9),(Y21-.4,.9),(Y21,.5),(Y21,-1.)]),R[0]+.1,R[1]-.1)      # над дверью — высокая глухая панель; вдоль неё, чуть ниже капельника, зиг (фото правого борта сзади)
VKT=frame((-4583,-1131,2443.08),(0,.12,.993),(-1,0,0))      # выключатель контроля двери рис. 51 стоит в полости над проёмом
F.add(25,WL(union(ext(f21,1.,-1.)-bx(-9e3,9e3,0,Y21-2,-3,-.2),ext(f21-rect2(9e3,900,0,(0,Y21-2+450)),1.1,-.2),zig,bx(R[0]+.1,R[1]-.1,YR,YR+1,ZP+.05,.3),bx(R[0]+.1,R[1]-.1,YR,YR+14,ZP+.05,ZP+1.05)))-tf(cyl(14.4,16,-8,n=24),VKT),mat=PB)
x0,x1=R[0]-30,R[1]+30; YN9=YER-90; f19=ears(x0,x1,54.,2632.6,YER,45.,YN9); F.add(23,WL(union(ext(f19,1.2,ZF-2.8),bx(x0,x0+1.2,YN9,2632.6,ZF-2,-41.2),bx(x1-1.2,x1,YN9,2632.6,ZF-2,-41.2),bx(x0,x1,2631.4,2632.6,ZF-2,-41.2))),mat=PI,ex=(0,300,430))
c26=bp([(XE,ZF-2.8),(R[0]-14,ZF-2.8),(R[0]-14,-41.2)],1.2,-1); F.add(36,WL(vp(c26,885,1390)),mat=PI)
XN=R[1]-1.6
def _yn():
    """высоты гаек поз. 27: по болтам кронштейна стойки рис. 86; рисунка нет — принятые"""
    try: Q=[np.asarray(M_,float) for u,_,M_,_ in load(86)['inst'] if u=='86.056' and abs(M_[0,3]-XN)<4 and M_[1,3]<-1100]
    except FileNotFoundError: Q=[]
    if len(Q)!=2: return 1395.,1473.
    g=np.arange(1100.,1600.,.25); G_=_map(np.stack([np.full_like(g,XN),g,np.full_like(g,ZF-1.55)],1)); o=[]
    for M_ in Q: d=G_-M_[:3,3]; o.append(float(g[np.argmin(np.linalg.norm(d-np.outer(d@M_[:3,2],M_[:3,2]),axis=1))]))
    return tuple(sorted(o))
YN=_yn(); c27=bp([(2*XM-XE,ZF-2.8),(R[1]+9,ZF-2.8),(R[1]+9,-42.35),(R[1]+31,-42.35)],1.2,1); F.add(38,WL(diff(vp(c27,885,1640),[zc(6.6,XN,y,-70,-50,12) for y in YN])),mat=PI); F.add(39,F.P(39),[WF(XN,y,ZF-1.55) for y in YN],ex=(0,200,0)); F.skip(37,'ASM',of=[38,39])
# ════════ пассажирская дверь: кожухи 65 и 68, верхний пояс 66 ════════
def case(x0,sg,yi,win,low=None,slot=None):
    """кожух дверного проёма: лист поперёк борта, наружный край — по стойке, внутренний — вертикаль |Y|=yi; полка вдоль внутреннего края, окно с бортиком, вырез"""
    YTC=2540.+DZD; Y=np.unique(np.r_[885.,[k for k in KZ if 890<k<YTC-5],YTC]); f=lambda y: -max(46.,(side_y(y)-yi)); g=[(y,f(y)) for y in Y]
    if low:      # low=(za,d,z1): ниже z1 лист кончается на глубине d от борта, ниже za — на 46
        za,dm,low=low if np.ndim(low) else (low,46.,low); g=[(885.,-46.),(za,-46.),(za,-dm),(low,-dm),(low,f(low)),*[q for q in g if q[0]>low+2]]
    P=[(885.,-3.2),*g,(YTC,-3.2)]; ce=CrossSection([[(a,b) for a,b in P]],FillRule.Positive); ce=CrossSection([[(a,b) for a,b in P][::-1]],FillRule.Positive) if ce.is_empty() else ce
    y,z,h,w=win; wn=rect2(h,w,8,(y,z)); s=hp(ce-wn-rect2(40,22,3,(y-88,f(y-88))),0,1.2); s=union(s,hp(wn.offset(1.2,JoinType.Round,2,16)-wn,-6,.6))
    q=[p for p in g if not low or (p[0]>=low and abs(p[1]-f(p[0]))<.01)]; st=CrossSection([[(a,b) for a,b in q]+[(a,b+1.2) for a,b in q[::-1]]],FillRule.NonZero)-rect2(46,40,0,(y-88,f(y-88))); s=union(s,hp(st,-26,1.2)); s=s-bx(-9,9,870,slot[0],*slot[1:])-bx(-40,9,870,889.4,-160,-92) if slot else s; s=diff(s,[xc(5.2,a,-21,-3,4,10) for a in(950,1250,1650,2050,2390)])
    s=s if sg>0 else s.mirror((1,0,0)); return s.translate((x0,0,0))
F.add(96,WL(case(D[0]-2.3,1,1110.,(1222.,-72.,86.,50.),slot=(1178.,-53.6,-44.2))),mat=PI); F.add(100,WL(case(D[1]+2.3,-1,1085.,(1230.,-104.,70.,50.),(1080.,94.,1094.6))),mat=PI)
XMD=[D[0]+92.,D[1]-530.,D[1]-312.]                            # болты панели привода рис. 78
def belt66():
    x0,x1=D[0]-.9,D[1]+.9; z=lambda q: q+DZD; s=hp(bp([(z(2518),-11.3),(z(2541),-11.3),(z(2541),-138),(z(2560),-138)],2.5,-1),x0,x1); hs=hp(bp([(z(2541.05),-46),(z(2541.05),-62),(z(2562),-62),(z(2562),-112),(z(2541.05),-112),(z(2541.05),-128)],2.,1),x0+14,x1-14)
    en=[ext(poly2([(z(2515),-13.9),(z(2538.4),-13.9),(z(2538.4),-137.9),(z(2521),-128)],3),3).transform(np.array([[0,0,1,x],[1,0,0,0],[0,1,0,0]],float)) for x in(x0,x1-3)]
    bo=yc(46,XV,ZVT-3,z(2531.5),z(2538.6),28); xs=XMD; wn=[yc(16,x,-87,z(2550),z(2560.1),16) for x in xs]
    c=[bx(x0-1,D[0]+.05,z(2500),z(2590),-16.1,0),bx(D[1]-.05,x1+1,z(2500),z(2590),-16.1,0),yc(32.2,XV,ZVT-3,z(2500),z(2600),28)]+[yc(9,x,-26,z(2530),z(2545),12) for x in np.linspace(x0+60,XV-90,5)]; P=[diff(q,c) for q in sep(s,hs,union(en),bo,union(wn))]; T_=[UP(x,z(2564.05),-87) for x in xs]
    P[1]=drill(P[1],T_,8.8,30); w3=[fast.tapped(q,[t],8,1.25,16) for q,t in zip([yc(16,x,-87,z(2550),z(2560.),16) for x in xs],T_)]
    return asm(('Пояс',WL(P[0]),PF),('Усилитель коробчатый',WL(P[1]),PF,(0,0,45)),('Щека',[WL(q) for q in split(P[2])],PF,lambda q:(60 if q[0]>XG else -60,0,0)),('Бобышка опоры двери',WL(P[3]),PF,(0,0,-45)),('Гайка М8 приварная',[WL(q) for q in w3],'zinc',(0,0,-25)))
F.add(97,belt66(),ex=(0,260,480))
# ════════ мелкие кронштейны переднего отсека ════════
l48=bracket_L(19.5,38,46,2.5,holes=[('b',24,0,8)],darts=2,dart=8,rc=5).bodies[0][0]; F.add(73,WL(tf(l48,UP(90,Y36[1]+.1,-21.2)@Rz(90))),mat=PF,ex=(0,-60,150))
def rod49():
    """кронштейн правой тяги радиатора: основание на поясе, стойка с наклонной лапой 4 мм (отверстие Ø16,5 под распорную втулку), две косынки; место лапы — порт 17 «тяга правая» (верх лапы, +Z вверх по тяге)"""
    B_=WF(515,Y36[1]+.1,-32.5,(0,1,0),(1,0,0)); q=port(17,'тяга правая',default=None); T=inv(B_)@np.asarray(q[0] if np.ndim(q)==3 else q,float) if q is not None and len(q) else Tr(9.,21.,47.1)@Ry(26.9)
    (cx,cy,cz),n=T[:3,3],T[:3,2]; k=n[0]/n[2]; zt=lambda x: cz-k*(x-cx)-2/n[2]; xw=-18.; w=40.
    p=ext(poly2([(-25,-13),(25,-13),(25,cy+23.5),(-25,cy+23.5)],3),4); prof=strip2([(xw,3.9),(xw,zt(xw)),(cx+21,zt(cx+21))],4,3.); leg=on('xz',ext(prof,w,-w/2)).translate((0,cy,0))
    r=[on('xz',ext(poly2([(xw-2,4),(16,4),(16,9),(xw+6,zt(xw)-12),(xw-2,zt(xw)-12)]),3)).translate((0,y,0)) for y in(cy-w/2,cy+w/2+3)]; c=tf(cyl(16.5,24,-12,n=32),T); leg=leg-c-box(200,200,9,(0,0,4),'ccl').translate((0,0,-9)); P=sep(p,leg,union(r)); return asm(('Основание',P[0],PF),('Стойка с лапой',P[1],PF,(0,0,35)),('Косынка приварная',split(P[2]),PF,lambda q_:(0,30 if q_[1]>cy else -30,10))),B_@T
s49,T49=rod49(); F.add(74,s49,WF(515,Y36[1]+.1,-32.5,(0,1,0),(1,0,0)),ex=(0,0,170))
a55=SH.bar(SH.Sec(np.array(fillet2([(0,-41),(0,-22),(-31,-22),(-31,-24),(-2,-24),(-2,-41)],[0,3,0,0,1,0],True,2))[::-1],2,1),[(X54+19.7,Y36[1]+1.5,0),(X54+19.7,1564.8,0),(120,1564.8,0)],up=(0,0,1),rp=42,mat=PF,low=False).bodies[0][0]; a55=diff(a55,hz(11.,[(G[0]+18,G[2]+13.5),(G[0]+18,G[3]-13.5)],-30,-15,12)); F.add(80,WL(a55),mat=PF,ex=(0,-120,0))
s83=asm(('Кронштейн',diff(union(ext(rect2(62,66,8),3),cyl(30,7,2.9,c=0,c2=1.2)),[cyl(6.6,9,-1).translate((x,y,0)) for x in(-22,22) for y in(-24,24)]),PF),('Буфер резиновый',rev([(0,9.92),(17,9.92),(18.5,11.5),(17,24),(12,30),(0,31)],28),'rubber',(0,0,35))); F.add(83,s83,WF(330,1613.5,-B-40.05,(0,0,-1)),ex=(0,160,0))
XHP=HOOD['x0']-2.6      # полка уголка — вплотную за задней вертикальной панелью капота
s84=diff(bent(70,[(38,0),(0,0),(0,42)],2.5,side=-1).bodies[0][0],[cyl(6.6,20,-9).translate((x,24,0)) for x in(16,54)],[tf(cyl(6.6,20,-10),Tr(x,0,27)@Rx(90)) for x in(16,54)]); F.add(84,WL(tf(s84,mul(IN(XHP,1567,-B-40.05),Rz(-90)))),mat=PF,ex=(0,160,0))

# ════════ наружные панели ════════
YTP=2617.4; YJ1=1626.                                              # верх простенков (под капельником), стык под верхним молдингом
def coat(b,*bands):
    """наружная панель, окрашенная по-заводскому: белый лист и голубые полосы — краска на нём, деталь одна. bands — (полоса из STRIPE, X от, X до).
    Полоса — лицевые 0,5 мм листа, изнанка под ней белая (отдельным телом: тогда упрощённые сетки просмотра не проступают сквозь полосу)"""
    r=lambda e,z0,z1: union([bx(x0+e,x1-e,STRIPE[k][0]+e,STRIPE[k][1]-e,z0,z1) for k,x0,x1 in bands]); f=r(0,-.5,4); q=r(1,-2,-.2); v=b-f; return named(Part([(v-q,PB),(v^q,PB),(b^f,PA)]),'Панель')
def fl_x(x,sg,y0,y1,d=16.): return bx(min(x,x+sg),max(x,x+sg),y0,y1,-d,-.4)         # подгиб вдоль стойки
def fl_y(y,x0,x1,d=16.): return bx(x0,x1,y,y+1,-d,-.4)                                # нижний подгиб
def hoop(o,d=18.): c=poly2(rrect(*o)); return ext(c.offset(1.,JoinType.Round,2,40)-c,d-.4,-d)
def strip(xd,xw,sg,r,E=105.,y0=YJ1+.5,y1=YTP,yf=None):
    """простенок у окна с «ушами» под скругления углов проёма; подгиб со стороны двери"""
    a=np.radians(np.linspace(0,90,10)); lo=[(r-r*math.sin(t),1653+r-r*math.cos(t)) for t in a]; hi=[(r-r*math.cos(t),2585-r+r*math.sin(t)) for t in a]
    P=[(xd,y0),*[(xw+sg*p,q) for p,q in [(E-8,y0),(E,y0+8),(E,1653),*lo,*hi,(E,2585),(E,y1-8),(E-8,y1)]],(xd,y1)]; s=ext(poly2(P),1.,-1.); return union(s,fl_x(xd,sg,y0,yf)) if yf else s
F.add(3,WL(strip(R[1],W1[0],1,70,yf=2577)),mat=PB,ex=ep(-230,0,-330)); F.add(14,WL(strip(D[0],W2[1],-1,70,yf=2584)),mat=PB,ex=ep(230,0,-330)); F.add(15,WL(strip(D[1],W3[0],1,60,yf=2584)),mat=PB,ex=ep(-230,0,-330)); F.add(22,WL(strip(XF,W4[1],-1,70)),mat=PB,ex=ep(230,0,-330))
p1=union(bx(XR,R[0],698.5,YTP,-1,0),fl_x(R[0],-1,698.5,2577)-bx(R[0]-3,R[0]+3,YL-46,YL+46,-19,-1.6)); F.add(2,WL(p1),mat=PB,ex=ep(-200,0,250))      # позади аварийной двери полос нет — фото правого борта
ZL7=ZS30-44.                                      # низ панелей у аварийной двери — ниже пояса-порога (фото: низ кузова за задней аркой Z≈370…390)
q=np.array([(XR,498),(-5026,488),(-5021,ZL7)]); t=np.linspace(0,1,9)[:,None]; bz=(1-t)**2*q[0]+2*t*(1-t)*q[1]+t*t*q[2]
p7=union(ext(poly2([(XR,697.8),(R[0],697.8),(R[0],ZL7+8),(R[0]-8,ZL7),(XR,ZL7)]),1.,-1.),fl_x(R[0],-1,ZS30+.3,697.8),fl_y(ZL7,XR+2,-5009,14)); F.add(9,WL(p7),mat=PB,ex=ep(-200,0,60))
p10=union(ext(poly2([(R[1],ZL7),(-4040,ZL7),(-4040,638.8),(R[1],638.8)])-disc(RA,0,XA[0]),1.,-1.),fl_x(R[1],1,ZS30+.3,638.8),fl_y(ZL7,-4141,XA[0]-RA-.2,14)); F.add(12,WL(holes(p10,SCR,3.6,-3,2)),mat=PB,ex=ep(0,0,-150))
def foot(x0,xt,xb,sg,rb):
    """подол панели со стопой у стойки пассажирской двери (фото правого борта): x0 — край двери, xt и xb — край стопы у юбки и у низа (скошен), rb — радиус нижнего угла"""
    return poly2(fillet2([(x0,ZBD),(xb,ZBD),(xt,495.),(xt-sg*300,495.),(xt-sg*300,700.),(x0,700.)],[0,rb,20,0,0,0]))
MK=[(-605.,752.),(-2990.,752.)]; RP=(-530.,1032.)                 # маркерные фонари; повторитель поворота
mk=lambda x,y: circ2(16,(x,y),16)+circ2(3.6,(x-48,y),10)+circ2(3.6,(x+48,y),10)
HA=(HT[0],HB[1],HB[2],HB[3],HB[4])
c11=(poly2([(R[1],495),(D[0]-200,495),(D[0],700),(D[0],YJ1),(R[1],YJ1)])+poly2([(D[0]-250,495),(D[0]-60,495),(D[0],600),(D[0]-250,900)])+foot(D[0],D[0]-93,D[0]-80,1,18))-disc(RA,0,XA[0])-rect2(200,400,0,(R[1]+20,439.6))-poly2(rrect(*HA))-mk(*MK[1])
p11=union(ext(c11,1.,-1.),fl_x(D[0],-1,ZS42+2,YJ1),fl_x(R[1],1,640,YJ1),hoop(HA,13.),fl_y(495,XA[0]+RA+1,D[0]-135)); p11=diff(p11,[bx(X39-11.2,X39+11.2,a,a+3,-19,-1.02) for a in(HB[2]-2.5,HB[3]-.4)]); F.add(13,WL(coat(holes(p11,RIV+SCR,3.6,-3,2),('up',XR,D[0]-24),('mid',XR,D[0]-24),('low',XR,D[0]-14))),ex=ep())      # у пассажирской двери полосы чуть не доходят до края: верхние кончаются вместе с молдингом (фото)
c17=(poly2([(D[1],700),(D[1]+200,495),(XF,495),(XF,YJ1),(D[1],YJ1)])+poly2([(D[1],600),(D[1]+60,495),(D[1]+250,495),(D[1]+250,900)])+foot(D[1],D[1]+106,D[1]+95,-1,40))-disc(RA,0,XA[1])-poly2(rrect(*G))-mk(*MK[0])-circ2(22,RP,20)-circ2(6.6,(RP[0]-32,RP[1]),12)-circ2(6.6,(RP[0]+32,RP[1]),12)
p17=union(ext(c17,1.,-1.),fl_x(D[1],1,ZS42+2,YJ1),fl_y(495,D[1]+132,XA[1]-RA-1),fl_y(495,XA[1]+RA+1,XF-2)); 
HY=(G[2]+.19*(G[3]-G[2]),G[3]-.19*(G[3]-G[2])); HG=[(G[1]-55.5,y+q) for y in HY for q in(-16,16)]      # винты карт петель переднего люка
def hatch_step(s,lo):
    """пояс у переднего люка (лист проёма заходит на пояс): лицевая стенка подштампована внутрь на глубину рамки; lo — пояс под люком, иначе над ним"""
    x0,x1=G[0]-8,G[1]+8; y=G[2]-1.8 if lo else G[3]+1.8; k=1 if lo else -1; yy=lambda a,b: (min(a,b),max(a,b)); s=s-bx(x0,x1,*yy(y,y+k*60),-30.4,9); ye=Y36[1]-.1 if lo else 1565.1; w=bx(x0,x1,*yy(y-k*1.5,y+.05*k),-31.9,-B-.1); p=bx(x0,x1,*yy(y-k*1.5,ye),-31.9,-30.4); e=[bx(x-.75,x+.75,*yy(y-k*1.5,ye),-31.9,-B-.1) for x in(x0,x1)]; return union(s,w,p,e)
GI=(G[0]+22,G[1]-66,G[2]+12,G[3]-12,34.); BF=[(G[0]+18,G[2]+13.5),(G[0]+18,G[3]-13.5)]      # просвет рамки за кромкой листа; буферы по задним углам
F.add(82,WL(holes(hatch_step(union(hp(c59,A67,782.),bx(*HEM[1],1641.5,1653,-B-.1,0)),False),RIV,3.4,-5,2)),mat=PB)
c47=holes(hatch_step(hp(c36,A67,782.),True),RIV,3.4,-5,2); F.add(72,asm(('Пояс',WL(c47),PF),('Ушко крепления воздушного фильтра',[WL(diff(ear47(x),c47)) for x in XE47],PF,(0,60,40)))); F.skip(71,'ASM',of=72)
def frame28():
    """рамка проёма переднего люка (photo_side_hatch_radiator.jpg): короб по кромке листа и утопленная полка вокруг просвета; спереди полка глубже и шире — под петли; в задних углах отверстия буферов"""
    c=poly2(rrect(*G)); w=c.offset(1.,JoinType.Round,2,40)-c; xs=G[1]-141.; o=c.offset(.6,JoinType.Round,2,40); n=poly2(rrect(*GI)); L=o-n
    a=ext(L,1.,-28.6)^bx(xs+20,G[1]+9,1100,1700,-40,0); b=ext(L,1.,-21.9)^bx(G[0]-9,xs+.9,1100,1700,-40,0); st_=hp(poly2([(G[2]-1,-21.9),(G[3]+1,-21.9),(G[3]+1,-20.9),(G[2]-1,-20.9)]),xs,xs+1)
    sk=on('xz',ext(poly2([(xs,-21.9),(xs+20.1,-28.6),(xs+20.1,-27.6),(xs,-20.9)]),900)).translate((0,1700,0))^ext(L,60,-50)      # скос между мелкой и глубокой полками
    s=union(ext(w,20.9,-21.9),ext(w,27.6,-28.6)^bx(xs,G[1]+9,1100,1700,-40,0),a,b,sk); s=diff(s,bx(484,546,1190,1214,-40,-19)); return diff(s,hz(6.8,HG,-40,-20,14)+hz(6.4,BF,-30,-15,14))      # вырез снизу — основание кронштейна тяги радиатора
EMX,EMZ=-461.,1541.                                              # эмблема: центр кольца
def emblem():
    """крылатая эмблема (photo_right.jpg): кольцо с чёрной эмалью и буквами, короткое крыло назад, длинное ступенчатое — вперёд; перья — продольные бороздки; сзади две шпильки под пружинные гайки"""
    lw=poly2(fillet2([(-16,14),(-69,15),(-66,-2),(-58,-8),(-16,-9)],[0,2.5,3,3,0])); rw=poly2(fillet2([(16,14),(173,8),(170,-6),(160,-10),(128,-11),(120,-17),(16,-18)],[0,2.5,3,3,4,4,0]))
    w=union([hull(ext(c.offset(.1),.1,.05),ext(c.offset(-1.4),.1,3.0)) if k==0 else union(ext(c.offset(.1),1.8,.05),ext(c.offset(-1.2),1.4,1.7)) for k,c in((0,lw),(1,rw))]); w=diff(w,[box(200,1.5,3,(x,y+dy,2.1),a) for x,a,dy in((-19,'rcl',0),(19,'lcl',0)) for y in(8.4,2.4,-3.6,-9.6)])
    ring_=diff(cyl(46,4.6,.05,c=0,c2=.8,n=48),cyl(41,3,3.6,n=48),cyl(48,1,-1)); hubc=cyl(29,1.4,3.55,c=0,c2=.5,n=40); en=diff(cyl(40.9,.7,3.6,n=48),cyl(29.05,9,0,n=40)); w=diff(w,cyl(46.1,9,-1,n=48))
    from elec import label_fit,relief
    st=[cyl(4,10.05,-10,n=14).translate((x,0,0)) for x in(-45,95)]; lt=relief(label_fit('ПАЗ',23,11),Tr(0,0,4.95),.5)
    return Part([(union(w,ring_,hubc,st),'chrome'),(en,'paint_black'),(lt,'paint_black')])
_em=emblem(); _en=ext(rect2(16,10,2),.8)-cyl(3.7,9,-3,n=14)+cyl(8,2.2,.7,n=16)-cyl(3.7,9,-3,n=14); EMH=[(EMX+x,EMZ) for x in(-45.,95.)]
p17=diff(p17,hz(4.6,EMH,-5,5,12)); _p=WL(coat(holes(p17,RIV+SCR,3.6,-3,2),('mid',D[1]-50,G[0]-14),('low',0,XF+50))); _n=fast.nut(6,kind='sq').bodies[0][0]
F.add(20,asm(('Панель',Part(_p.bodies)),('Рамка проёма люка',WL(frame28()),PB,(0,70,0)),('Гайка приварная М6',[tf(_n,WF(x,y,-28.62,(0,0,-1))) for x,y in HG],'zinc',(0,110,0)),('Эмблема ПАЗ',_em.tf(WF(EMX,EMZ,0,(0,0,1),(1,0,0))),None,(0,-90,0)),('Гайка пружинная эмблемы',[tf(_en,WF(x,y,-1.05,(0,0,-1),(1,0,0))) for x,y in EMH],'spring',(0,60,0))),ex=ep())      # между дверью и люком с жалюзи — одна средняя полоса, нижняя — только перед аркой
F.add(21,F.P(21),[WF(RP[0]+dx,RP[1],-1.05,(0,0,-1)) for dx in(-32,32)],ex=ep(0,150,0)); F.skip(19,'ASM',of=[20,21])

# ════════ молдинги: профиль (рейка на заклёпках), надетый молдинг, наконечники ════════
PM='plastic_black'
rail_=bp([(-7.6,5.85),(-11.5,5.85),(-11.5,.05),(11.5,.05),(11.5,5.85),(7.6,5.85)],1.2,1,.8); a_=np.linspace(0,math.pi,11)
mold=poly2([(13.5,.45)]+[(13.5*math.cos(q),6.05+4*math.sin(q)**.7) for q in a_]+[(-13.5,.45),(-11.7,.45),(-11.7,6.),(-6.7,6.),(-6.7,4.55),(-9.9,4.55),(-9.9,3.05),(9.9,3.05),(9.9,4.55),(6.7,4.55),(6.7,6.),(11.7,6.),(11.7,.45)])
def cap6():
    """наконечник молдинга: прямоугольная коробочка — поясок на конце молдинга и площадка с заклёпкой в цековке (photo_side_hatch_radiator.jpg); x — от конца молдинга"""
    s=ext(rect2(31,31,2.5,(5.5,0)),12)^on('xz',ext(poly2([(-10,0),(-10,11.4),(1.6,11.4),(1.6,8.6),(20,8.6),(21,7.4),(21,0)],.5),60,-30)); return diff(s,box(10.05,27.4,10.2,(-10.05,0,-.05),'lcl'),zc(3.6,CAPX,0,-5,15,10),zc(8.4,CAPX,0,2.4,22,16)).translate((0,0,.05))
cp6=cap6(); mw=lambda x,z,u=1: WF(x,z,0,(0,0,1),(u,0,0))
for M_,k,rows in((ML,'L',(4,5)),(MS,'S',(17,16))):
    x0,x1=M_; xm=(x0+x1)/2; h=[holes(hp(rail_,x0+3-xm,x1-3-xm),[(x-xm,0) for x in RVX[k,z]],3.5,-1,3) for z in(ZM1,ZM0)]; m_=hp(mold,x0-xm,x1-xm); onb=lambda b,z: WL(b.translate((xm,z,0)))      # короткий молдинг спереди гнётся по загибу борта
    if k=='L': F.add(rows[0],h[0],[mw(xm,z) for z in(ZM1,ZM0)],mat='alu',ex=ep(0,-260,40))
    else: F.add(rows[0],onb(h[0],ZM1),mat='alu',ex=ep(0,-260,40)); F.add(rows[0],onb(h[1],ZM0),mat='alu',ex=ep(0,-260,40))
    if k=='L': F.add(rows[1],m_,[mw(xm,z) for z in(ZM1,ZM0)],mat=PM,ex=ep(0,-520,70))
    else: [F.add(rows[1],onb(m_,z),mat=PM,ex=ep(0,-520,70)) for z in(ZM1,ZM0)]
F.add(6,cp6,[mw(e,z,1 if j else -1) for z in(ZM1,ZM0) for M_ in(ML,MS) for j,e in enumerate(M_)],mat=PM,ex=[ep(120 if j else -120,-520,70) for z in(ZM1,ZM0) for M_ in(ML,MS) for j in(0,1)])
rv=F.P(7,head_='blind',grip=3.85); rc=[F.P(7,head_='blind',grip=g) for g in(5.05,5.6)]; F.add(7,rv,[WF(x,z,1.27) for x,z in RVP],ex=ep(0,-390,55)); [F.add(7,rc[1 if abs(x-D[0])<40 or abs(x-D[1])<40 else 0],WF(x,z,2.47) if x<700 else mw(x-CAPX,z)@Tr(CAPX,0,2.47),ex=ep(170 if k else -170,-600,75)) for x,z,k in RVC]
# ════════ облицовки арок и резиновый профиль ППР-051 ════════
ZB_=495.3; Co=lambda e=0,yb=ZB_: dsk(AO[0]+e-2,AO[1],yb); Ai=lambda e=0,yb=ZB_: dsk(RA-e,ZA,yb)
rg=lambda o,i,z0,z1: ext(o-i,z1-z0,z0)
def trim16(ZB_=ZB_):
    """резиновая облицовка арки: накладка со ступенькой под профиль, губа по кромке выреза с отбортовкой"""
    y=ZB_-9; return union(rg(Co(-12.5,ZB_),Ai(1,y),.1,3.1),rg(Co(0,ZB_),Co(-13,y),1.2,4.2),rg(Ai(.1,ZB_),Ai(3.6,y),-15,20)^bx(-700,700,0,1200,-20,15.5),rg(Ai(.1,ZB_),Ai(6,y),11.5,15.5))
ZBR=ZL7+1.; t16,t16r=trim16(),trim16(ZBR); ho=lambda A: hz(4.4,SA(A,0),-6,9,10)
F.add(18,WL(diff(t16,ho(A13))),Tr(XA[1],0,0),mat='rubber',ex=ep(0,-600,-420))
F.add(18,WL(diff(t16r^bx(-700,-.4,0,1300,-40,40),ho(AR))),Tr(XA[0],0,0),mat='rubber',ex=ep(-70,-600,-420)); F.add(18,WL(diff(t16^bx(.4,900,0,1300,-40,40),ho(AR))),Tr(XA[0],0,0),mat='rubber',ex=ep(70,-600,-420)); F.skip(11,'ASM',of=18)
def prof8(z0): y_=z0-9; return union(rg(Co(1,z0),Co(-11.8,y_),.05,1.1),rg(Co(6.5,z0),Co(.05,y_),.05,4.6),rg(Co(5.2,z0),Co(1.2,y_),4.5,6.))
pr8=prof8(ZB_)
F.add(10,WL(pr8),Tr(XA[1],0,0),mat='rubber',ex=ep(0,-880,-280)); F.add(10,WL(union(prof8(ZBR)^bx(-700,0,652,1200,-9,9),pr8^bx(0,700,0,1200,-9,9))),Tr(XA[0],0,0),mat='rubber',ex=ep(0,-880,-280))
sc=F.P(8); F.add(8,sc,[WF(x,y,3.13) for x,y in SCR],ex=ep(0,-740,-420))
# ════════ капельник ════════
c70=bp([(2639.6,.2),(2618.7,.2),(2618.7,13.),(2627.5,13.8)],1.2,1,1.6); XD=(XR+1,XF-1); F.add(103,WL(holes(hp(c70,*XD),DRP,4.4,-4,4,10)),mat=PB,ex=(0,0,620)); F.add(8,sc,[WF(x,YDR,.25) for x in DRX],ex=(0,-110,620))

# ════════ остекление ════════
GK=dict(tp=3.5,tg=5,face='out',dp=8.4,H=17); ct=lambda w: np.asarray(window_path(w[1]-w[0],w[3]-w[2],w[4]))+((w[0]+w[1])/2,(w[2]+w[3])/2)
XW=[(w[0]+w[1])/2 for w in(W1,W2)]; HW=(W1[1]-W1[0])/2; C0=ct((-HW,HW,*W1[2:]))
g0=glazing(C0,**GK); g4=glazing(ct(W4),**GK); g3=glazing(ct(W3),**GK); 
sl,lk=WL(g0['seal']),WL(g0['lock']); at0=[Tr(x,0,0) for x in XW]
F.add(104,sl,at0,ex=EW(1150)); F.add(105,lk,at0,ex=EW(1010)); F.add(104,WL(g4['seal']),ex=EW(1150)); F.add(105,WL(g4['lock']),ex=EW(1010)); F.add(106,WL(g4['glass']),ex=EW(800))
F.add(107,WL(g3['seal']),ex=EW(1150)); F.add(108,WL(g3['lock']),ex=EW(1010)); F.add(109,WL(g3['glass']),ex=EW(800))
# — сдвижные окна wR1, wR2: рамка из прессованных профилей; u — внутрь от кромки, зажатой уплотнителем —
P7=np.asarray(inset(C0,7)); HX,YT7,YB7=HW-7,2578.,1660.; rc2=lambda a,b,c,d: rect2(b-a,d-c,0,((a+b)/2,(c+d)/2)); U2=lambda L: CrossSection.batch_boolean([rc2(-b,-a,c,d) for a,b,c,d in L],OpType.Add)
def ringw(L,cut_=()):
    """профиль по контуру окна; L — прямоугольники (u0,u1,z0,z1) сечения"""
    c=U2(L) if isinstance(L,list) else L; return SH._around(P7,[np.asarray(p) for p in c.to_polygons()],1)
def place(row,b,mat,ex,**k): F.add(row,WL(b) if isinstance(b,(Manifold,Part)) else b,at0,mat=mat,ex=ex)
YR0=2220.; YW=2236.; ZS_=-3.6; big=lambda x0,x1,y0,y1,z0=-60,z1=40: bx(x0,x1,y0,y1,z0,z1)
f93=ringw([(0,20,-.65,.75),(0,20,-4.25,-2.85),(0,1.4,-4.25,.75),(18.6,20,-20.75,4.75),(18.6,34,3.35,4.75),(18.6,34,-8.25,-6.85),(18.6,34,-20.75,-19.35)])
f93=diff(f93^big(-700,700,2203,2700),big(-HX+20.05,HX-20.05,2190,YW+.2),big(-700,700,2190,2213.4,-8.3,40),big(-9.2,12.2,2541,2557.95,-8.3,9),bx(-28.2,-19.8,YT7-18.55,YT7+1,-7.4,-.05),yc(4.4,-24,ZS_,2550,2562,12),[xc(4.7,2212,-14.5,min(sg*(HX-38),sg*(HX-2)),max(sg*(HX-38),sg*(HX-2)),12) for sg in(-1,1)])
place(129,f93,'alu',EW(150,820))
c83=CrossSection.batch_boolean([rc2(YR0,YR0+1.4,-20.75,4.75),*[rc2(YR0,YW,a,a+1.4) for a in(3.35,-8.25,-20.75)],rc2(2203,YR0+1,3.35,4.75),rc2(2203,YR0+1,-8.25,-6.85),circ2(7.6,(2212,-14.5),16),rc2(2212,YR0+.5,-15.4,-13.6)],OpType.Add)-circ2(3.86,(2212,-14.5),16)
f83=diff(hp(c83,-HX+20.1,HX-20.1),big(-9.2,12.2,YR0+1.45,YW+1,-8.3,9),yc(4.4,-24,-1.75,YR0-3,YR0+4,12)); place(116,f83,'alu',EW(620,-60))
# вертикальный профиль, кронштейны, винты и заклёпки
f90=vp(rc2(-9,-7.6,-8.25,4.75)+rc2(-9,12,3.35,4.75)+rc2(-9,12,-8.25,-6.85),YR0+1.5,YT7-20.05); YV=[(YT7-29.,YT7-46.),(YR0+13.,YR0+30.)]; f90=diff(f90,[xc(4.1,y,-1.75,-12,-6,12) for L in YV for y in L]); place(123,f90,'alu',EW(420,330))
def brk(sg):
    """кронштейн вертикального профиля: полка с резьбой М4 на профиле рамки, полка с двумя заклёпками на стойке; sg=+1 верхний, −1 нижний"""
    y0=YT7-20.05 if sg>0 else YR0+1.45; yy=lambda d: y0-sg*d; bb=lambda x0,x1,d0,d1: bx(x0,x1,min(yy(d0),yy(d1)),max(yy(d0),yy(d1)),-6.6,3.1)
    b=union(bb(-36,-9.1,0,3),bb(-10.6,-9.1,0,34)); b=diff(b,[xc(4.1,y,-1.75,-14,-6,12) for y in YV[0 if sg>0 else 1]]); return fast.tapped(b,[WF0(-24,y0,ZS_ if sg>0 else -1.75,(0,sg,0))],4,.7,8)
place(124,brk(1),'zinc',EW(420,440,-110)); place(125,brk(-1),'zinc',EW(420,220,-110))
F.add(126,F.P(126,grip=3.05),[a@WF(-10.62,y,-1.75,(-1,0,0)) for a in at0 for L in YV for y in L],ex=[EW(420,440 if k==0 else 220,-230) for a in at0 for k,L in enumerate(YV) for y in L])
F.add(128,F.P(128),[a@WF(-24,y,ZS_ if sg>0 else -1.75,(0,sg,0)) for a in at0 for y,sg in((YT7-18.55,1),(YR0-.05,-1))],ex=[EW(420,640 if sg>0 else 20,-110) for a in at0 for sg in(1,-1)])
F.add(130,F.P(130),[a@WF(sg*(HX-18.55),2212,-14.5,(sg,0,0)) for a in at0 for sg in(-1,1)],ex=[EW(620,-60,sg*170) for a in at0 for sg in(-1,1)])
# направляющие, уплотнители и стёкла
t77=ringw([(20.1,20.9,-19.2,-8.4),(20.1,33,-9.2,-8.4),(20.1,33,-19.2,-18.4)])^big(-700,700,YW+.4,2700); place(110,t77,'zinc_white',EW(260,600))
place(111,hp(rc2(YR0+1.5,YR0+2.3,-19.2,-8.4)+rc2(YR0+1.5,YR0+15,-9.2,-8.4)+rc2(YR0+1.5,YR0+15,-19.2,-18.4),-HX+20.3,HX-20.3),'zinc_white',EW(260,330))
U38=lambda a,s=1: (rc2(a,a+11*s,-18.35,-9.25) if s>0 else rc2(a-11,a,-18.35,-9.25))-(rc2(a+2.4,a+9,-17.1,-10.4)+rc2(a+8.9,a+12,-16.35,-11.15) if s>0 else rc2(a-9,a-2.4,-17.1,-10.4)+rc2(a-12,a-8.9,-16.35,-11.15))      # ПР-038
U32=lambda a,s=1,g=5.1: (rc2(a,a+12.5*s,-6.8,3.3) if s>0 else rc2(a-12.5,a,-6.8,3.3))-(rc2(a+2.9,a+10.5,-1.75-g/2-.7,-1.75+g/2+.7)+rc2(a+10.4,a+13,-1.75-g/2,-1.75+g/2) if s>0 else rc2(a-10.5,a-2.9,-1.75-g/2-.7,-1.75+g/2+.7)+rc2(a-13,a-10.4,-1.75-g/2,-1.75+g/2))      # ПР-032
place(121,ringw(U38(-21,-1))^big(-700,-3,YW+.4,2700),'rubber_grey',EW(380,480)); place(118,hp(U38(YR0+2.4),-HX+20.6,-3),'rubber_grey',EW(380,140))
place(122,vp(U38(17.,-1),YW+.4,YT7-33.3),'rubber_grey',EW(380,310,130))
place(112,ringw(U32(-20.1,-1))^big(12.3,700,YW+.2,2700),'rubber',EW(520,360)); place(114,hp(U32(YR0+1.5),12.3,HX-20.4),'rubber_grey',EW(520,70)); place(127,vp(U32(.4),YR0+14.2,YT7-32.7),'rubber',EW(520,230,-60)); place(115,hp(U32(2216.,-1,5.1),-HX+20.4,HX-20.4),'rubber',EW(700,-60))
def pane(x0,x1,y0,y1,rr,t,z): return glass(fillet2([(x0,y0),(x1,y0),(x1,y1),(x0,y1)],rr),t=t,r=0,ch=.4).tf(Tr(0,0,z))
place(113,pane(3.6,HX-23.3,YR0+4.6,YT7-23.3,[0,0,39,0],5,-4.25),None,EW(520,220)); place(119,pane(-HX+23.7,14.,YR0+5,YT7-23.7,[0,0,0,38.8],5,-16.25),None,EW(380,310))
place(117,pane(-HX+.1,HX-.1,YB7+.1,2213.,[63,63,0,0],5,-4.25),None,EW(800))
hd=union(contour_body(slot2(52,20,90),[(0,0),(0,2),(-1,3)]),contour_body(slot2(36,9,90),[(0,2),(0,13),(-1.4,15)])); F.add(120,WL(tf(hd,IN(-HX+80,2395,-16.26))),at0,mat=PM,ex=EW(300,310))
F.skip(1,'ASM',of=[r_ for r_ in range(26,103) if r_ not in(35,)])

# ════════ посадочные места ════════
IW=lambda x,y,z=-41.: WF(x,y,z,(0,0,-1),(-1,0,0)); LD_=lambda w: WF((w[0]+w[1])/2,(w[2]+w[3])/2,0,(0,0,1),(1,0,0))
F.port('повторитель',WF(*RP,0,(0,0,1),(1,0,0)),'боковой повторитель поворота на панели 17: проход Ø22, винты М6 в приварные гайки по ±32 вдоль X (симметрично левому борту); +Z наружу',D=22,dx=32,d=6,P=1.0)
F.port('повторитель болты',[WF(RP[0]+q,RP[1],0,(0,0,1),(1,0,0)) for q in(-32,32)],'гайки 67.021 за листом',d=6,P=1.0)
F.port('габарит боковой',[WF(*q,0,(0,0,1),(1,0,0)) for q in MK],'маркерные фонари правого борта: проход провода Ø16, саморезы по ±48 вдоль X (как на левом борту и на задке рис. 72); третий фонарь — на угловой панели рис. 72',D=16,dx=48,d=4.2)
pL,pU=_map(np.array([[XV,ZS42+2.65,ZV],[XV,2531.4+DZD,ZVT-3]],float)); ax_=unit(pU-pL)
F.port('дверь петли',[frame(pL,ax_,(1,0,0)),frame(pU,-ax_,(1,0,0))],'опоры ведущей створки пассажирской двери на одной оси: 0 — нижняя, втулка поз. 44 сквозь порог высотой h (Ø20,8 под опору М20×1,5), +Z вверх; 1 — верхняя, отверстие Ø32,2 в полке пояса 66 под втулку оси, +Z вниз',d=20.8,D=32.2,h=HS42)
F.port('дверь упор',[WF(x,ZS42+2.75,ZV,(0,1,0),(1,0,0)) for x in XU],'усилитель поз. 43 на пороге у задней стойки: резьба М6 под упор створки, +Z вверх',d=6,P=1.0); F.port('дверь порог',WF(XG,ZS42,ZV,(0,1,0),(1,0,0)),'гайка специальная М6 в середине порога (фиксатор створки), +Z вверх',d=6,P=1.0)
F.port('дверь проём',LD_(D),'проём пассажирской двери: боковые подгибы панелей на глубину 16, притвор верха — полоса на глубине 10 с нижней кромкой на Z=2433, порог Z=474, низ кузова под ним 410; кожухи 65/68 в плоскостях X −1614 и −805',w=D[1]-D[0],h=D[3]-D[2],r=D[4])
F.port('механизм двери',[WF(x,2564.1+DZD,-87,(0,1,0),(1,0,0)) for x in XMD],'усиленный профиль пояса 66 над дверью: три резьбовых отверстия М8, +Z вверх; ось створки — порт «дверь петли»[1]',d=8,P=1.25)
F.port('механизм двери панель',[IW(x,2618,-41.05-1.4) for x in(-1560,-905)],'гайки-втулки М6 в верхнем поясе 58 над дверью: панель управления или кожух, +Z в салон',d=6,P=1.0)
F.port('дверь задняя петли',[WF(-4176.5,y,0,(0,0,1),(1,0,0)) for y in(2085.,1010.)],'оси петель у переднего края проёма (фото правого борта и чертёж рис. 67, поз. 25); крыло кузова приваривается к стойке 24 (67.034)')
F.port('дверь задняя фиксатор',[WF(R[0]-1.05,YL+q,-22.5,(1,0,0),(0,1,0)) for q in(-28,28)],'резьба М8 в кронштейне 67.031 за откосом проёма, +Z к двери (вперёд)',d=8,P=1.25)
F.port('датчик двери',VKT,'отверстие Ø14,4 под выключатель контроля двери в нижней полке наружной панели проёма (67.025), +Z вверх, в полость; шток вниз, к верхней кромке двери',d=14.4)
F.port('дверь задняя притвор',IW((R[0]+R[1])/2,YER,ZF-2.8),'полка под зажим уплотнителя: кромка 24 мм внутрь проёма, глубина 62…64,8, верх Z=2403 (углы r=45), низ — притвор порога Z≈452; упор створки на глубине 50',x0=XE,x1=2*XM-XE,y0=528.2+DZR,y1=YER,r=45,stop=-ZP)
F.port('люки',[LD_(HB),LD_(HT)],'проёмы люков АКБ и инструмента (рис. 71): +Z наружу, +X вперёд; подгиб кромок на 13, опорные полки стойки 39 на глубине 24,5',w=584.0,h=HB[3]-HB[2],r=20.0,depth=24.5)
F.port('люки петля',[WF(x,Y36[0],ZH4,(0,-1,0),(1,0,0)) for x in XN36[2:]+XN36[:2]],'нижняя полка среднего пояса: отверстия Ø7 с гайками М6 внутри, по два на люк (АКБ, инструмент), +Z вниз',d=6,P=1.0)
def top60(x,y):
    """верх полки поз. 40 в точке (x,y) машины — по готовому телу"""
    return max(b[0].bounding_box()[5] for b in [((q^box(.4,.4,200,(x,y,YB4+10))),0) for q in [b60.bodies[0][0]]])
_f60=[WF(q,Y60,Z60,(0,1,0),(1,0,0)) for q in(-28,28)]; _y60=_f60[0][1,3]; _p60=[np.array((0,y,top60(0,y))) for y in(_y60-6,_y60+6)]; _s60=(_p60[1][2]-_p60[0][2])/12.
_f60=[frame((q,_y60,(_p60[0][2]+_p60[1][2])/2),(0,-_s60,1),(1,0,0)) for q in(-28,28)]
F.port('люки упор замка',[Tr(x,0,0)@t for x in XL4[::-1] for t in _f60],'полки пластин поз. 40 (67.060): гайки М6 снизу, по два на люк, +Z вверх; высота и глубина как у левого люка',d=6,P=1.0)
F.port('люки упор крышки',[WF(X39+sx*15.,y,-24.5,(0,0,1),(1,0,0)) for sx,y in N39],'гайки М6 в стойке 39 под кронштейны упоров крышек (АКБ, инструмент), +Z наружу',d=6,P=1.0)
F.port('люк передний',LD_(G),'проём переднего люка (решётка воздухозабора) в панели 17: рамка глубиной 22, у переднего края 28 с полкой 66; замок сзади, петли спереди; буферы — порт «люк передний буферы»',w=G[1]-G[0],h=G[3]-G[2],r=G[4],depth=18)
F.port('люк передний петли',[WF(x,y,-27.6,(0,0,1),(0,1,0)) for x,y in HG],'полка рамки проёма у переднего края люка: 4 отверстия с приварными гайками М6 (по два на петлю), +Z наружу',d=6,P=1.); F.port('люк передний буферы',[WF(x,y,-20.9,(0,0,1),(1,0,0)) for x,y in BF],'отверстия Ø6,4 в утопленной рамке проёма, задние углы: буфера 71.002 хвостом внутрь, +Z наружу к крышке',d=6.4,h=1.0); F.port('люк передний упор',WF(90,Y36[1]+24,-21.2,(0,0,1),(1,0,0)),'упор поз. 48 за нижней кромкой, +Z наружу',d=8); F.port('люк передний замок',WF(G[0]+11,(G[2]+G[3])/2,-24,(0,0,-1),(0,1,0)),'полка уголка поз. 55 у заднего края люка (глубина 22…24): язычок замка заходит за неё; +Z в салон')
OXR=[x for x in np.linspace(-4080,-1740,9)]+[x for x in np.linspace(-740,740,6)]
OXL=[100. if abs(x-148)<1 else 325. if abs(x-444)<1 else x for x in OXR]      # мимо ушек воздушного фильтра
F.port('обивка',[IW(x,1622,-41.05) for x in OXR]+[IW(x,1186,-41.05) for x in OXL]+[IW(X61,1400,-41.05),IW(X63[0],1400,-41.05),IW(X63[1],1400,-41.05),IW(X54,1400,-41.05)],'плоскость каркаса под обивку (глубина 41): верхний ряд — подоконный пояс, нижний — средний пояс, затем стойки 61, 63, 63, 54; +Z в салон; низ окон Z=1653, задний край — панель 27 (X −4165), передний — стык X=815',d=4)
F.port('поручень',[IW(R[0]-18,YH,-45.15),IW(XN,YN[0],ZF-2.8),IW(XN,YN[1],ZF-2.8)]+[IW(sum(p)/2,y,-41.05) for p in(P64,P67) for y in(1300.,2000.)]+[IW(x,2618,-41.05) for x in((W1[1]+W2[0])/2,(W3[1]+W4[0])/2)],'+Z в салон: 0 — усилитель у заднего края задней двери (М6 ±22 по высоте), 1–2 — гайки М6 панели 27 у переднего края, 3–6 — стойки пассажирской двери (задняя, передняя), 7–8 — верхний пояс над стойками окон',d=6,P=1.0)
F.port('сиденье уголок',[IW(x,1186,-41.05) for x in(-2060.,-2800.,-3600.)],'верхняя полка среднего пояса у сидений R1, R2, R3 (рис. 82), +Z в салон'); F.port('воздушный фильтр',[WF(x,Y36[1]+3.1,-B-41.6-44,(0,1,0),(1,0,0)) for x in XE47],'полки ушек пояса 47: пазы 22×9 поперёк борта под болты М8, +Z вверх; |Y|≈1163, Z≈1199',d=9,dx=XE47[1]-XE47[0])
F.port('тяга радиатора',T49,'правый кронштейн тяги радиатора поз. 49: верх лапы, отверстие Ø16,5 под втулку, лист 4 мм; +Z вверх по тяге',d=16.5,h=4)
F.port('капот упор',IW(330,1613.5,-72.),'резиновый буфер упора капота, +Z в салон',D=34); F.port('капот уголок',[WF(XHP,1567+q,-B-40.05-27,(-1,0,0),(0,1,0)) for q in(16,54)],'уголок крепления задней панели капота: отверстия Ø6,6, лист 2,5 мм, +Z назад',d=6.6)
F.port('кожух арки',WF(674,YC[1]+38.1,-B-41,(0,0,-1),(1,0,0)),'пластина поз. 52: отверстие Ø9 в полке толщиной 3 мм под правый передний кожух, +Z в салон',d=9); F.port('опора домкрата',[WF(x,y,-17.6,(0,-1,0),(1,0,0)) for x,y in((-4174,ZS30-70),(XJK,ZBD-30))],'гнёзда под домкрат, +Z вниз',D=22)
F.port('карниз',[WF(x,2638,-B,(0,1,0),(1,0,0)) for x in(XF-50,(XF+XR)/2,XR+50)],'верх пояса 58, стык с крышей; +Z вверх')
F.notes+=['рис. 67: передний конец борта (X > 620) изогнут по обводу угла кузова (layout.py): панели, стойка поз. 53, пояса, капельник, верхний молдинг, окно и рамка переднего люка сходятся с передком рис. 63 на X=815; на уровне окон борт уходит там внутрь на 23…47 мм. Стекло переднего окна гнуто вместе с проёмом (у настоящего, вероятно, плоское в мягкой резине)',
 'рис. 67: облицовка арки поз. 16 у правого переднего колеса та же, что у остальных (в рис. 66 и 67 одно обозначение 3205-5402195-01), поэтому арка симметрична. Форма уточнена по прямому снимку задней арки: половина ширины 565, верх Z=1115. На общем снимке справа все низкие детали сдвинуты вперёд на 25…45 мм (и задняя арка, и люки, и фонари) — это погрешность снимка']
F.notes+=['рис. 67: маркерные фонари бортов на Z=752 (X −605 и −2990), повторитель X −530, Z 1032 — сняты с трёх фотографий, на обоих бортах одинаково']
F.notes+=['рис. 67: отверстия Ø3,5…11 в стойках и поясах под крепёж обивки, пола, люков, сидений и поручней сверлятся по готовым рис. 60, 70, 71, 72, 74, 77, 79, 82, 84, 86, 87, 89 — после их перестановки рис. 67 запустить ещё раз; гайки поз. 27 стоят под болтами кронштейна стойки рис. 86','рис. 67: проём переднего люка и стойка 54 — по layout (X −18…758, Z 1172…1592: во всю высоту между молдингами, снято с фотографии правого борта); проём заходит на пояса 47 и 56, поэтому их лицевая стенка здесь подштампована внутрь на глубину рамки люка',
 'поз. 57: 16 одинаковых косынок приварены к полкам подоконных и верхнего поясов; у стоек дверных проёмов (24, 64, 67) между косынкой и стойкой остаётся 1…23 мм']
F.notes+=['рис. 67: пассажирская дверь — по фотографии правого борта (±12 мм): проём X −1613…−806, Z 476…2433, углы R 18; порог поз. 42 — коробка 34×64 мм, верх Z=474, низ кузова под дверью Z=410, стопы панелей у порога X −1706 и −700 со скруглёнными нижними углами; над дверью утопленная на 10 мм полоса Z 2433…2540; пояс поз. 66 с приводом опущен вслед за проёмом','рис. 67: окраска — по фотографиям настоящего автобуса: борт белый, голубые полосы на высотах STRIPE (layout.py) — две под окнами от аварийной двери до пассажирской, одна (средняя) от пассажирской двери до люка с жалюзи, нижняя — по панелям и люкам и перед передней аркой; полоса — лицевые 0,5 мм листа, то есть краска, а не деталь. Крылатая эмблема ПАЗ между дверью и люком с жалюзи (фото правого борта) отдельной строкой в каталоге не записана — построена названной частью панели поз. 17 (67.020) с двумя пружинными гайками',
 'толщины приняты: наружные панели 1,0, гнутые профили каркаса 1,5, стойки проёмов дверей 2,0 мм; каркас начинается на глубине 1,05 мм под листом',
 'поз. 9 «облицовка арки заднего колеса в сборе» собрана из двух половин поз. 16; третья поз. 16 — передняя арка',
 'поз. 6: 59 заклёпок — 51 на профилях молдингов и 8 на наконечниках; 59 винтов — 27 на облицовках арок и 32 на капельнике',
 'поз. 20: первая панель — над пассажирской дверью, вторая — за верхом створки задней двери (упор уплотнителя), как на чертеже; у задней двери проём ниже (Z=2450), поэтому её лист выше','поз. 19, 21: над аварийной дверью — высокая глухая панель до капельника с продольным зигом, как на фотографии',
 'поз. 7: на чертеже верхний угол уходит за стык с задком; там стоит угловая панель рис. 72, поэтому панель обрезана по X=−5039,5',
 'ушки воздушного фильтра входят в пояс поз. 47 (обозначение пояса 3205-70-…, отдельной строки у ушек нет)',
 'сечения молдинга, его профиля и наконечника, облицовки арки, профиля ППР-051 и капельника — те же, что на рис. 66: обозначения деталей общие',
 'места кронштейнов поз. 48…55 и люка воздухозабора сняты с чертежа по подогнанной проекции (±15 мм)']
_o='-41,30'; _w=','.join(map(str,range(104,131)))                      # виды альбома: каркас и панели; сдвижное окно; глухие окна; выноска притвора — задний и передний края проёма
F.notes+=['рис. 67: низ кожуха дверного проёма поз. 68 у подиума доведён до верхнего уголка надстройки, а у наружного края опущен за коврик её боковины (Z 1080): над подиумом была щель 4 мм на улицу; на чертеже вырез показан без размеров, это допущение']
F.notes+=['рис. 67: наружная полка задней стойки 67.027 заходит на 20 мм за боковую панель задка (стык X=−5040), как у левой стойки 66.061: на чертеже нахлёст не разобрать — допущение','рис. 67: концы молдингов — по фотографиям правого борта: у аварийной двери в 28 мм от щели, перед пассажирской дверью в 28 мм от проёма, спереди X=793; наконечник прямоугольный (photo_side_hatch_radiator)']
F.view=[dict(dir=_o,ex=1,hide=_w,crop=(.25,.01,1,.97)),dict(dir=_o,ex=1,only='104,105,'+_w[24:],zoom='67.117,67.129',crop=(.02,.52,.31,.95)),dict(dir=_o,ex=1,only='104,105,106,107,108,109',zoom='67.107,67.106',crop=(.01,.25,.24,.5)),
 dict(dir='-90,89.99',ex=0,only='27,30,36',cut='z=1100',crop=(.07,.06,.165,.21)),dict(dir='-90,89.99',ex=0,only='34,38,40',cut='z=1100',crop=(.155,.06,.25,.21))]
F.save()
