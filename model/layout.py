"""layout.py — размеры и компоновка ПАЗ-32053-07: единый источник чисел для всех узлов.  from layout import *
Оси машины: X вперёд, Y влево, Z вверх, мм; начало — на дороге под центром передней оси. Подробности и пояснения — LAYOUT.md."""
from core import *
import functools
from scipy.interpolate import PchipInterpolator as _P
# ════════ общие ════════
WB=3600.0; X_FRONT=1274.0; X_REAR=-5726.0; LEN=7000.0; WID=2500.0; HGT=2960.0
WZ=480.0                                   # высота центров колёс
TYRE_D=974.0; TYRE_B=236.0; RIM_BEAD=508.0 # шина 8,25R20; пятно контакта: z < −480 от центра прижать к −480
YF=1047.0; YR=925.0; YR_IN=785.0; YR_OUT=1065.0      # середины колёс: передние; ось сдвоенных задних; внутреннее и наружное
FRONT_AXLE=Tr(0,0,WZ); REAR_AXLE=Tr(-WB,0,WZ)
# ════════ рама (рис. 59) ════════
LON_T=865.0; LON_H=140.0; LON_B=LON_T-LON_H; LON_Y=510.0; LON_F=70.0; LON_S=5.0   # лонжерон-швеллер: верх, высота, низ, середина полок, ширина полки, толщина
LON_WEB=545.0; LON_IN=475.0                # стенка швеллера — СНАРУЖИ (наружная грань |Y|=545), полки смотрят ВНУТРЬ (до |Y|=475)
FX=dict(lon=1190.0,beam0=1175.0,out0=885.0,n1=-780.0,n2=-1725.0,n3=-2905.0,n4=-4320.0,c=-5190.0,rear=-5640.0)   # поперечины
FLARE=[(-4250,510),(-4700,660),(-5250,660),(-5640,510)]     # уширение лонжеронов в плане под запасное колесо (X,|Y|)
def lon_y(x):
    """|Y| оси лонжерона на станции x"""
    X=[-5640,-5250,-4700,-4250,1190]; return float(np.interp(x,X,[510,660,660,510,510]))
OUT_Y=1236.0                               # концы консолей
SPR_F=dict(front=(860.,LON_Y,582.),rear=(-850.,LON_Y,582.),pad=(0.,LON_Y,375.),pad_t=22.,top=474.,n=9,t=11.,w=75.,ub=(58.,46.5),nut_z=353.)  # передняя рессора: опоры, площадка балки (верх, толщина), верх коренного листа, стремянки (±x, ±y от центра, М16×1,5)
SPR_BR=dict(cav=53.,face=-27.,wy=43.,x_front=(-43.,66.),x_rear=(-78.,43.),lugs=((58,-64),(-58,-64),(58,64)))     # кронштейны рессор (передней и задней): полость ±cav по Z от центра опоры, ±wy по Y, по X — x_front у передних кронштейнов, x_rear у задних; плоскость разъёма с крышкой face (Z от центра); 3 болта М12×50 снизу: (x, y к наружной стороне)
BUF2=dict(c=(-265.,LON_Y,700.),dx=48.,d=11.)                      # дополнительный буфер передней рессоры: нижняя плоскость пластины рамы, 2 отверстия по ±x
SPR_R=dict(front=(-2925.,LON_Y,500.),rear=(-4275.,LON_Y,500.),axle=(-3600.,LON_Y,480.),w=75.)         # задняя рессора (подрессорная: под мостом)
SHOCK_F=dict(top=(-170.,597.,960.),bot=(-125.,597.,506.)); SHOCK_R=dict(top=(-3429.,145.,825.),bot=(-3429.,407.,285.))      # середины проушин; оси пальцев и передних, и задних — вдоль X (задние стоят ПЕРЕД мостом, верх на балке 59 поз. 64 у X≈−3365); верхний кронштейн передних (поз. 33 рис. 59) выступает над лонжероном: бобышка |Y| 531…560,5, конус от Ø18,6 (внутренний торец) до Ø25,5 (наружный) — как нижняя бобышка br16() в figs/fig30.py
BRK_R=dict(cam=(-3750.,480.),lever=145.,ch_y=236.,ch_z=625.,fork_x=-3750.,end_x=-4166.)      # задние тормоза: ось разжимного кулака (X,Z) за мостом; камеры с энергоаккумуляторами за мостом у редуктора, |Y|=ch_y, ось вдоль X
TAIL=((-2870.,1200.,398.),(-2970.,1200.,398.))                    # концы выхлопных труб: слева под юбкой перед задним колесом, на ремнях к кронштейну 66.051 (X≈−2911)
# ════════ силовой агрегат ════════
ENGINE=Tr(440,-60,795)@Ry(-7)              # оси двигателя: x вперёд (к вентилятору), y влево, z вверх; ось коленвала; начало — середина между 2 и 3 цилиндрами
CYL=(210.,70.,-70.,-210.); BORE=110.; STROKE=125.; ROD=230.; PIN=42.
BLOCK=dict(x0=-310.,x1=305.,deck=363.,pan=0.)        # задняя, передняя плоскости, плоскость разъёма с головкой, с поддоном (по оси коленвала — docs/engine.md)
# оси шестерён (y,z), docs/engine.md: распредвал СПРАВА, ТНВД СЛЕВА; m=3, наклон 19,76° (mt=3,18770): коленвал z=18 в (0,0), промежуточная 44, распредвал 36, ТНВД 36 (от промежуточной), насос ГУР 18 (от распредвала)
CAM=(-88.,119.); IDLER=(36.5735,91.8016); PUMP_AX=(151.9462,146.0918); STEER_PUMP_AX=(-174.0155,122.0037)
FLYW=dict(plate=(-310.,-318.),bell=(-318.,-551.),gbox=(-551.,-901.))   # задний лист, картер сцепления, картер КПП — границы по x в осях двигателя
GBOX_OUT=(-981.,0.,0.)                     # центр торца выходного фланца КПП в осях двигателя (в машине ≈ −534, −60, 675; до фланца моста 2657 мм — вал L=2645; идёт под поперечиной № 1)
def E(x,y,z): return pt(ENGINE,(x,y,z))
# ремённый привод спереди двигателя — в осях двигателя: центр (y,z), наружный Ø шкива, номера ручьёв; плоскости ручьёв по x — GROOVE. Длины ремней подогнаны (rot.belt_fit)
GROOVE=(452.,466.,482.,498.)
PULLEY=dict(crank=((0.,0.),150.,(0,1)),pump=((0.,282.),130.,(0,1,2)),gen=((-254.906,235.),75.,(0,1)),mid=((-416.8515,150.),210.,(2,3)),roller=((-591.84,109.2),110.,(3,)),fan=((-810.,320.),125.,(3,)))
BELT=dict(main=('1-11×10-1250',2,('pump','gen','crank')),mid=('1-11×10-1400',1,('pump','mid')),fan=('1-11×10-1400',1,('fan','roller','mid')))   # два ремня рис. 18; два ремня рис. 19: насос→промежуточный шкив и промежуточный→вентилятор (через натяжной ролик)
PROP_MID=(-1930.,-30.,640.); PINION=(-3180.,0.,440.)          # промежуточная опора карданной передачи, фланец ведущей шестерни
# ════════ пол, салон ════════
FLOOR_Z=883.0; PLY=(868.0,880.0)           # верх линолеума; низ и верх фанеры
PODIUM_Z=1090.0                            # верх передней надстройки (подиума) и плоской крыши передних арок
PODIUM_R=dict(x0=-812.,x1=-40.,y0=-292.,y1=-1205.); PODIUM_L=dict(x0=-445.,x1=-40.,y0=163.,y1=1205.)     # подиум справа (от двери) и слева (за водителем)
KPP_COVER=dict(x0=-552.,x1=0.,y0=-292.,y1=163.)                 # крышка люка над КПП: наклонная от пола 883 сзади до 1090 спереди
DRV_FLOOR=975.0; DRV=dict(x0=435.,x1=1020.,y0=640.,y1=1205.)    # полик водителя
STEP=dict(x0=-1608.,x1=-812.,y=-565.,z1=467.,z2=675.,ym=-900.)  # пассажирская подножка: X, внутренняя стенка, нижняя и верхняя ступени, граница ступеней
RSTEP=dict(x0=-4810.,x1=-4310.,y0=-750.,y1=-1190.,z=640.)       # подножка задней двери
ARCH_F=dict(x0=-445.,x1=435.,yl=640.,yr=-640.,top=1085.); ARCH_R=dict(x0=-4160.,x1=-3040.,y=640.,top=1085.)     # кожухи арок (короба с плоским верхом): проём в полу, внутренние стенки, верх
ARCH_CUT=dict(r=530.,z=500.)               # вырез арки в боковине: радиус, высота центра (по X — центр колеса)
SW=dict(c=(825.,690.,1710.),D=480.,axis=unit((-.25,.03,.968))) # рулевое колесо: центр, диаметр, ось (вверх-назад)
SGEAR=(1040.,665.,650.)                    # рулевой механизм: центр картера (снаружи левого лонжерона)
PITMAN=dict(axis=(1000.,760.,640.),ball=(960.,770.,480.)); KNUCKLE_BALL=(-150.,705.,600.)          # вал сошки (ось вдоль Y), шаровой палец тяги сошки; палец на верхнем рычаге левого кулака
STEER_CYL=dict(rear=(200.,625.,560.),rod=(905.,700.,560.))      # цилиндр ГУР: задний шарнир на кронштейне поз. 35 рис. 59, передний — на сошке
DSEAT=dict(c=(290.,690.),base=PODIUM_Z,cushion=1440.)            # сиденье водителя
HOOD=dict(x0=20.,x1=1000.,y0=-1156.,y1=240.,z=1634.)            # капот стоит ПОПЕРЁК машины: от правого борта до водителя; верх почти на уровне низа бокового окна (docs/relayout.md)
# ════════ агрегаты вне двигателя: центр, размеры (x,y,z) ════════
BOX={
 'radiator':((690,-870,1142),(80,638,595)),'intercooler':((764,-870,1151),(50,560,470)),
 'fuel_tank':((-2370,870,650),(860,500,300)),'battery_box':((-2030,-920,680),(540,560,320)),'tool_box':((-2615,-920,680),(550,560,320)),
 'air_tank_1':((-1440,855,645),(530,210,210)),'air_tank_2':((-1440,1070,645),(530,210,210)),'air_tank_in_left':((-2320,395,620),(500,190,190)),'air_tank_door':((-2320,-395,620),(500,190,190)),
 'air_dryer':((-1836,1100,622),(150,160,250)),'regen_tank':((-1840,870,582),(150,150,250)),
 'muffler_1':((-1324,410,625),(702,180,180)),'muffler_2':((-1324,625,625),(702,180,180)),
 'spare':((-4800,0,632),(974,974,236)),'heater':((-2620,-1070,1010),(640,240,250)),
 'steer_gear':((1040,665,650),(200,200,300)),'intermediate':((-1930,-30,640),(80,170,170))}
# ════════ поверхность кузова ════════
_SEC=[(1214,200),(1222,480),(1238,560),(1250,700),(1250,1150),(1235,1528),(1138,2585),(1114,2660),(1075,2714),(1012,2757),(915,2798),(800,2831),(660,2862),(480,2884),(265,2896),(0,2900)]      # плечи и конёк крыши — по стыкам панелей на трёх фото (27.12)
def _contour():
    """плавная половина наружного контура (|Y|,Z), снизу до середины крыши"""
    lo=[p for p in _SEC if p[1]<=2585]; z=np.r_[np.linspace(200,480,2)[:-1],np.linspace(480,700,6)[:-1],np.linspace(700,1150,4)[:-1],np.linspace(1150,1560,8)[:-1],np.linspace(1560,2585,8)[:-1]]
    y=_P([p[1] for p in lo],[p[0] for p in lo])(z); up=[p for p in _SEC if p[1]>=2585]
    hi=np.array(up,float); m=hi[-2::-1]*[-1,1]; d0=np.array([-97/1057.,1.])*40; G=np.vstack([hi[0]-d0,hi,m[:1]]); out=[]
    for i in range(1,len(G)-2):
        p0,p1,p2,p3=G[i-1:i+3]; t=[0]; 
        for a,b in((p0,p1),(p1,p2),(p2,p3)): t.append(t[-1]+max(1e-6,np.linalg.norm(b-a)**.5))
        for u in np.linspace(t[1],t[2],5,endpoint=False):
            A1=(t[1]-u)/(t[1]-t[0])*p0+(u-t[0])/(t[1]-t[0])*p1;A2=(t[2]-u)/(t[2]-t[1])*p1+(u-t[1])/(t[2]-t[1])*p2;A3=(t[3]-u)/(t[3]-t[2])*p2+(u-t[2])/(t[3]-t[2])*p3
            B1=(t[2]-u)/(t[2]-t[0])*A1+(u-t[0])/(t[2]-t[0])*A2;B2=(t[3]-u)/(t[3]-t[1])*A2+(u-t[1])/(t[3]-t[1])*A3;out.append((t[2]-u)/(t[2]-t[1])*B1+(u-t[1])/(t[2]-t[1])*B2)
    q=np.vstack([np.stack([y,z],1),np.array(out),[[14.,2899.96]]]); q=q[np.r_[True,np.diff(q[:,1])>1e-3]]; return q
CONTOUR=_contour()
# профиль передка по оси и выгиб в плане — по двум фотографиям (симметричные точки) и поясам 14, 11 чертежа рис. 63 (27.12; tmp/me/prof.py, plan63.py)
_XF=_P([200,735,900,1050,1290,1430,1528,1594,2585,2666,2735,2765,2790,2815,2835,2850,2865,2878,2890,2900],[1228,1234,1240,1251,1257,1230,1214,1206,1097,1082,1055,1036,1012,968,893,812,727,642,545,410])      # купол выше 2735 — по кромке крыши на двух фото (tmp/me/domefit.py)
BOW_F=lambda z: np.interp(z,[0,1600,2585,2700,2735,2800,2850,2900],[125,125,95,120,169,215,360,360])      # выгиб в плане, мм на (1 м)²
BOW_R=lambda z: np.interp(z,[0,1900,2585,2900],[88,88,65,50])
RC_F=lambda z: np.interp(z,[1290,1560,2000,2300,2585,2720,2900],[340,440,480,470,400,220,200]); RC_R=lambda z: np.interp(z,[200,2900],[200,200])      # радиусы углов кузова в плане (передний — по силуэту на фото на 10 высотах)
_XR=_P([200,480,1000,1690,2585,2700,2765,2825,2871,2890,2900],[-5688,-5695,-5700,-5656,-5518,-5494,-5470,-5418,-5305,-5190,-5030])
BUMP_F=dict(x0=1274.,bow=95.,yc=1172.,flap=320.,flare=58.)                 # передний бампер в плане: лицо x0−bow·(y/1 м)² до угла |Y|=yc, дальше щека назад на flap с разводом наружу на flare (чертёж рис. 59 даёт bow 76, фото 110)
def bumper_x(y): return BUMP_F['x0']-BUMP_F['bow']*(min(abs(y),BUMP_F['yc'])/1000)**2
NF,NC,NR=17,14,13
def side_y(z): return float(np.interp(z,CONTOUR[:,1],CONTOUR[:,0]))
def roof_z(y):
    k=np.argmax(CONTOUR[:,1]>=2585); return float(np.interp(-abs(y),-CONTOUR[k:,0],CONTOUR[k:,1]))
def _drop(y,w,rc,b):
    """отход поверхности от середины в плане: дуга-лук b·(y/950)², дальше угол радиуса rc"""
    y=min(abs(y),w); k=2*b/950**2; q=w-rc
    for _ in range(12): q=w-rc+rc*math.sin(math.atan(k*q))
    if y<=q: return b*(y/950)**2
    f0=math.atan(k*q); return b*(q/950)**2+rc*(math.cos(f0)-math.sqrt(max(0.,1-((y-w+rc)/rc)**2)))
def _shape(z,w=None):
    w=side_y(z) if w is None else w; s=min(1.,w/1100); return w,min(float(RC_F(z)),.45*w),float(BOW_F(z))*.9025*s,min(float(RC_R(z)),.45*w),float(BOW_R(z))*.9025*s
def front_x(z,y=0): w,rf,bf,_,_=_shape(z); return float(_XF(z))-_drop(y,w,rf,bf)
def rear_x(z,y=0): w,_,_,rr,br=_shape(z); return float(_XR(z))+_drop(y,w,rr,br)
def _corner(w,rc,b,sg):
    """носок/корма в плане: точки дуги-лука и угла; sg=+1 перед, −1 зад. Возвращает (y,dx) от y=−w до +w, dx — смещение от осевой точки внутрь"""
    k=2*b/950**2; y=w-rc
    for _ in range(12): y=w-rc+rc*math.sin(math.atan(k*y))
    f0=math.atan(k*y); n=NF if sg>0 else NR; ys=np.linspace(-y,y,n); bow=np.stack([ys,b*(ys/950)**2],1); cx=b*(y/950)**2+rc*math.cos(f0); cy=w-rc
    a=np.linspace(f0,pi/2,NC+1)[1:]; arc=np.stack([cy+rc*np.sin(a),cx-rc*np.cos(a)],1); return np.vstack([(arc*[-1,1])[::-1],bow,arc])
def outline(z,w=None):
    """контур кузова в плане на высоте z (против часовой, вид сверху): (N,2) X,Y; начиная с правого переднего угла"""
    w,rf,bf,rr,br=_shape(z,w); f=_corner(w,rf,bf,1); r=_corner(w,rr,br,-1)
    return np.vstack([np.stack([_XF(z)-f[:,1],f[:,0]],1),np.stack([_XR(z)+r[::-1,1],r[::-1,0]],1)])
@functools.lru_cache(None)
def _grid():
    P=np.array([np.c_[outline(z,y),np.full(NF+NR+4*NC,z)] for y,z in CONTOUR]); du=np.gradient(P,axis=0); dv=np.roll(P,-1,1)-np.roll(P,1,1); N=np.cross(dv,du); N[0,:,2]=0; N/=np.maximum(np.linalg.norm(N,axis=2,keepdims=True),1e-12)
    N[-1]=(0,0,1); return P,N
@functools.lru_cache(None)
def BODY(off=0.0):
    """сплошное тело по наружной поверхности кузова, смещённой внутрь на off (0…90 мм; отрицательное — наружу)"""
    P,N=_grid(); return loft(P-N*off)
@functools.lru_cache(None)
def SHELL(off,t): return BODY(float(off))-BODY(float(off+t))
def prism(cs,plane,side=1,rng=None):
    """призма контура cs, построенного в плоскости проекции: 'xz' — (X,Z), выдавлен по Y в сторону side; 'yz' — (Y,Z), side=+1 перед, −1 зад; 'xy' — (X,Y), вверх (крыша) или side=−1 вниз"""
    if not isinstance(cs,CrossSection): cs=poly2(cs)
    if plane=='xz': a,b=rng or (250,2000); s=ext(cs,b-a).transform(np.array([[1,0,0,0],[0,0,-1,0],[0,1,0,0]],float)); return s.translate((0,b if side>0 else -a,0))
    if plane=='yz': a,b=rng or ((300,2500) if side>0 else (-6500,-4900)); return ext(cs,b-a).transform(np.array([[0,0,1,0],[1,0,0,0],[0,1,0,0]],float)).translate((a,0,0))
    a,b=rng or ((2600,3200) if side>0 else (0,1500)); return ext(cs,b-a,a)
def skin(cs,plane,side=1,off=0.0,t=1.0,rng=None):
    """лист/стекло/обивка толщиной t по поверхности кузова на глубине off, обрезанный контуром cs (CrossSection с любыми вырезами) в проекции plane"""
    return SHELL(float(off),float(t))^prism(cs,plane,side,rng)
def inside(s,off=0.0): return s^BODY(float(off))       # обрезать тело по поверхности (оставить внутри)
def outside(s,off=0.0): return s-BODY(float(off))
# — точки на поверхности: (точка, нормаль наружу)
def _ring(z):
    P,N=_grid(); k=np.searchsorted(CONTOUR[:,1],z)-1; k=int(np.clip(k,0,len(CONTOUR)-2)); u=(z-CONTOUR[k,1])/(CONTOUR[k+1,1]-CONTOUR[k,1]); n=N[k]*(1-u)+N[k+1]*u; return P[k]*(1-u)+P[k+1]*u,n/np.linalg.norm(n,axis=1,keepdims=True)
def _hit(P,N,ax,v,ok):
    M=len(P); a=P[:,ax]-v; b=np.roll(a,-1); c=[i for i in range(M) if (a[i]<=0<b[i] or b[i]<=0<a[i]) and ok(P[i])]
    if not c: raise ValueError(f'точка вне кузова: {"xyz"[ax]}={v}')
    i=c[0]; t=a[i]/(a[i]-b[i]); j=(i+1)%M; n=N[i]*(1-t)+N[j]*t; return P[i]*(1-t)+P[j]*t,n/np.linalg.norm(n)
def side_pt(x,z,s=1,off=0.0): p,n=_hit(*_ring(z),0,x,lambda q:q[1]*s>0); return p-n*off,n
def front_pt(y,z,off=0.0): p,n=_hit(*_ring(z),1,y,lambda q:q[0]>-2000); return p-n*off,n
def rear_pt(y,z,off=0.0): p,n=_hit(*_ring(z),1,y,lambda q:q[0]<-2000); return p-n*off,n
def roof_pt(x,y,off=0.0):
    a,b=2590.,2899.9
    for _ in range(26):
        z=(a+b)/2; o=outline(z); q=o-[x,y]; c=np.roll(q,-1,0); w=np.sum(np.arctan2(q[:,0]*c[:,1]-q[:,1]*c[:,0],(q*c).sum(1)))
        if w>3: a=z
        else: b=z
    P,N=_ring(a); i=int(np.argmin(np.linalg.norm(P[:,:2]-[x,y],axis=1))); n=N[i]
    if abs(y)<side_y(a)*.98 and front_x(a)-60>x>rear_x(a)+60: k=roof_z(y+1)-roof_z(y-1); n=unit((0,-k/2,1)); return np.array([x,y,roof_z(y)])-n*off,n
    return np.array([x,y,a])-n*off,n
def surf_pt(u,v,plane,side=1,off=0.0): return {'xz':lambda:side_pt(u,v,side,off),'yz':lambda:(front_pt if side>0 else rear_pt)(u,v,off),'xy':lambda:roof_pt(u,v,off)}[plane]()
# — протяжка профилей по поверхности
def rail(P,N,sec,closed=False,b=None):
    """протянуть сечение вдоль точек P с нормалями N: координаты сечения (n — наружу от кузова, b — вбок = T×N; b=вектор — желаемое направление +b)"""
    P=np.asarray(P,float);N=np.asarray(N,float);k=len(P); T=np.roll(P,-1,0)-np.roll(P,1,0)
    if not closed: T[0]=P[1]-P[0];T[-1]=P[-1]-P[-2]
    T/=np.linalg.norm(T,axis=1,keepdims=True); N=N-T*(N*T).sum(1,keepdims=True); N/=np.linalg.norm(N,axis=1,keepdims=True); B=np.cross(T,N)
    if b is not None and np.dot(B[k//2],b)<0: B=-B
    m=np.ones(k)
    for i in range(k):
        if closed or 0<i<k-1: m[i]=1/max(.6,float(np.dot(unit(P[(i+1)%k]-P[i]),T[i])))
    pol=[np.asarray(q) for q in sec.to_polygons()] if isinstance(sec,CrossSection) else [np.asarray(sec,float)]; A=[];S=[]
    for q in pol:
        a=np.sum(q[:,0]*np.roll(q[:,1],-1)-np.roll(q[:,0],-1)*q[:,1]); r=P[:,None]+q[None,:,0,None]*N[:,None]+(q[None,:,1,None]*m[:,None,None])*B[:,None]; (A if a>0 or len(pol)==1 else S).append(loft(r,closed))
    s=union(A); return s-union(S) if S else s
def surf_path(pts,plane,side=1,off=0.0,step=70.0,closed=True):
    """ломаную/контур из плоскости проекции положить на поверхность → (P,N), с дроблением до step"""
    Q=np.asarray(pts,float); o=[]; n=len(Q)
    for i in range(n if closed else n-1):
        a,b=Q[i],Q[(i+1)%n]; m=max(1,int(np.ceil(np.linalg.norm(b-a)/step))); o+=[a+(b-a)*j/m for j in range(m)]
    if not closed: o.append(Q[-1])
    R=[surf_pt(p[0],p[1],plane,side,off) for p in o]; return np.array([r[0] for r in R]),np.array([r[1] for r in R])
def seal(pts,sec,plane,side=1,off=0.0,step=70.0):
    """уплотнитель/окантовка по замкнутому контуру pts проёма: сечение (n наружу от кузова, b — от середины проёма наружу)"""
    Q=np.asarray(pts,float); P,N=surf_path(Q,plane,side,off,step); c=P.mean(0); k=len(P)//2; return rail(P,N,sec,True,b=P[k]-c)
def belt(z,sec,a,b,off=0.0):
    """профиль вдоль горизонтального пояса кузова на высоте z от точки a=(x,y) до b=(x,y) против часовой (сверху: перед→левый борт→зад→правый борт). Сечение (n наружу, b вверх)"""
    P,N=_ring(z); L=[];M=len(P)
    def near(q):
        best=None
        for i in range(M):
            p0,p1=P[i,:2],P[(i+1)%M,:2]; d=p1-p0; t=float(np.clip(np.dot(q-p0,d)/max(1e-9,np.dot(d,d)),0,1)); e=np.linalg.norm(p0+d*t-q)
            if best is None or e<best[0]: best=(e,i+t)
        return best[1]
    s0,s1=near(np.asarray(a,float)),near(np.asarray(b,float)); s1+=M if s1<=s0+1e-6 else 0
    S=[s0]+[k for k in range(int(math.floor(s0))+1,int(math.ceil(s1)))]+[s1]; pp=[];nn=[]
    for s in S:
        i=int(math.floor(s)); t=s-i; p=P[i%M]*(1-t)+P[(i+1)%M]*t; n=unit(N[i%M]*(1-t)+N[(i+1)%M]*t)
        if not pp or np.linalg.norm(p-pp[-1])>.5: pp.append(p);nn.append(n)
    pp=np.array(pp);nn=np.array(nn); return rail(pp-nn*off,nn,sec,b=(0,0,1))
def post(x,z0,z1,sec,s=1,off=0.0,n=None):
    """стойка боковины по контуру на станции x: сечение (n наружу, b вперёд)"""
    z=[z0]+[q for q in CONTOUR[:,1] if z0+15<q<z1-15 and q<2750]+[z1]; R=[side_pt(x,q,s,off) for q in z]; return rail([r[0] for r in R],[r[1] for r in R],sec,b=(1,0,0))
def roof_arc(x,y0,y1,sec,off=0.0,n=17):
    """дуга крыши на станции x от y0 до y1: сечение (n вверх, b вперёд)"""
    R=[roof_pt(x,y,off) for y in np.linspace(y0,y1,n)]; return rail([r[0] for r in R],[r[1] for r in R],sec,b=(1,0,0))
def rrect(x0,x1,z0,z1,r=60,k=6):
    """точки скруглённого прямоугольника (против часовой)"""
    r=min(r,(x1-x0)/2-1,(z1-z0)/2-1); o=[]
    for cx,cz,a in((x1-r,z0+r,-90),(x1-r,z1-r,0),(x0+r,z1-r,90),(x0+r,z0+r,180)): o+=[(cx+r*math.cos(math.radians(a+90*i/k)),cz+r*math.sin(math.radians(a+90*i/k))) for i in range(k+1)]
    return np.array(o)
# ════════ проёмы: сторона, X (или Y для торцов), Z, радиус ════════
OPEN={      # 27.12: высоты низа двери и багажных люков, люк с жалюзи — сняты с фотографий (photo.py, ±10 мм), см. docs/photo.md
 'wR1':('R',-4129,-2946,1653,2585,70),'wR2':('R',-2894,-1711,1653,2585,70),'wR3':('R',-738,-418,1653,2585,60),'wR4':('R',-365,781,1653,2585,70),
 'door':('R',-1613,-806,476,2433,18),'door_rear':('R',-5000,-4174,438,2445,10),'grille':('R',-18,758,1172,1592,12),
 'wL1':('L',-1311,-128,1653,2585,70),'wL2':('L',-2546,-1363,1653,2585,70),'wL3':('L',-3781,-2598,1653,2585,70),'wL4':('L',-5016,-3833,1653,2585,70),'door_drv':('L',-80,778,1010,2468,130),
 'ws_l':('F',22,1010,1524,2590,90),'ws_r':('F',-1010,-22,1524,2590,90),'route':('F',-694,694,2645,2735,5),'grille_f':('F',-420,420,1027,1239,20),'lid_f':('F',-508,508,735,1433,12),'grille_fr':('F',-1076,-612,1303,1413,8),
 'rg_l':('B',14,1100,1765,2600,90),'rg_r':('B',-1100,-14,1765,2600,90),'lid_r':('B',-515,515,872,1690,5),
 'left_hatch':('L',-1484,-900,550,1122,20),'tank_hatch':('L',-2560,-2250,755,975,25),'bat_hatch':('R',-2310,-1726,550,1122,20),'tool_hatch':('R',-2916,-2332,550,1122,20),
 'hatch1':('T',-1512,-872,-460,460,90),'hatch2':('T',-2772,-2132,-460,460,90),'hatch3':('T',-4018,-3378,-460,460,90)}
_PL={'L':('xz',1),'R':('xz',-1),'F':('yz',1),'B':('yz',-1),'T':('xy',1)}
WS_PANO=True; WS_X=850.                    # лобовые стёкла панорамные: заходят за углы кузова, задний край проёма X=850 (фото, рис. 63)
def _rg(sg,g=0.0):
    """заднее стекло: внутренний край прямой у средней стойки, наружный — по фото |Y| 1105 внизу, 1040 вверху — трапеция со скруглёнными наружными углами"""
    z0,z1=1765.-g,2600.+g; o=[(float(np.interp(z,[1765,2600],[1105,1040]))+g,z) for z in np.linspace(z0,z1,9)]; P=round_path2([(14.-g,z0)]+o+[(14.-g,z1)],[6]+[90+g]+[0]*7+[90+g]+[6],True); P=np.array(P); return P if sg>0 else (P*[-1,1])[::-1]
SHAPE={'rg_l':lambda g:_rg(1,g),'rg_r':lambda g:_rg(-1,g)}      # проёмы не прямоугольной формы
def opening(name,grow=0.0):
    """(точки контура, плоскость, сторона) проёма; grow — расширить на столько мм"""
    if name in SHAPE: return (SHAPE[name](grow),)+_PL[OPEN[name][0]]
    s,a,b,c,d,r=OPEN[name]; return (rrect(a-grow,b+grow,c-grow,d+grow,max(1,r+grow)),)+_PL[s]
def hole(name,grow=0.0): return poly2(opening(name,grow)[0])
POSTS_R=(798.,-391.,-772.,-1662.,-2920.,-4152.,-5020.); POSTS_L=(-52.,-1337.,-2572.,-3807.,-5042.)       # оси стоек боковин
X_SIDE=(815.,-5040.)                      # стыки: передок / боковина / задок
STRIPE=dict(up=(1510.,1560.),mid=(1439.,1487.),low=(800.,891.))      # цветные полосы на белом кузове (по фото настоящего автобуса): две под окнами, одна внизу; где какая — LAYOUT.md «Цвета»
Z_SKIRT=495.; Z_SKIRT_RR=385.;      # низ кузова между арками; справа за задней аркой (под аварийной дверью) — ниже, по фото
Z_MOULD=(1146.,1616.); Z_CORNICE=2640.; X_ROOF=(-5480.,1060.); ROOF_BEAM_Y=505.
SKIN_T=1.0; POST_OFF=1.0; POST_D=40.0; LINING_OFF=42.0; LINING_T=3.0   # наружный лист; стойки: глубина начала и толщина; обивка
SEATS=[ # (код, x центра, y центра, поворот°, мест, боковая сторона) — пассажирские сиденья рис. 82
 ('L1',-950,765,0,2),('L2',-1690,765,0,2),('L3',-2430,765,0,2),('L4',-3480,765,0,2),('L5',-4330,765,0,2),('RL',-5130,745,0,2),('RM',-5130,0,0,1),('RR',-5130,-745,0,2),
 ('FR',-420,-940,0,1),('R1',-2060,-765,0,2),('R2',-2800,-765,0,2),('R3',-3600,-870,90,2)]
