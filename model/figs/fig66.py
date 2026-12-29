"""Рис. 66 — боковина кузова левая с остеклением: наружные панели, каркас, арки, подножка водителя, молдинги, капельники, окна wL1…wL4."""
import sys,os; sys.path.insert(0,os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from registry import *; import layout as LY; from layout import *; from sheet import *; import sheet as SHT
from scipy.interpolate import PchipInterpolator
F=Fig(66); pf,pb,pa='paint_grey','paint_body','paint_accent'
# ════════ плоская развёртка борта: x = X, y = Z машины, z = наружу (глубина d = −z). W() кладёт готовое тело на поверхность кузова ════════
_c=CONTOUR[CONTOUR[:,1]<2760]; _y=PchipInterpolator(_c[:,1],_c[:,0]); _dy=_y.derivative()
# ── передний загиб борта (X > ≈650, layout.py «Обводы кузова»): на сколько поверхность у X отходит внутрь от прямого борта. Угол кузова в плане — дуга RC_F, начало дуги XT(z)
def _bow():
    Z=_c[:,1]; w,rc,b=np.array([LY._shape(z)[:3] for z in Z]).T; k=2*b/950**2; q=w-rc
    for _ in range(12): q=w-rc+rc*np.sin(np.arctan(k*q))
    xt=LY._XF(Z)-b*(q/950)**2-rc*np.cos(np.arctan(k*q)); D=lambda x: rc-np.sqrt(np.maximum(rc**2-np.maximum(x-xt,0)**2,1)); e=D(815.)-np.array([side_y(z)-side_pt(815.,z)[0][1] for z in Z]); return [PchipInterpolator(Z,v) for v in(xt,rc,e)]
_xt,_rc,_eb=_bow()
def bend_in(x,z):
    x,z=np.asarray(x,float),np.clip(np.asarray(z,float),_c[0,1],_c[-1,1]); r=_rc(z); return r-np.sqrt(np.maximum(r*r-np.maximum(x-_xt(z),0)**2,1.))-_eb(z)*np.clip((x-740.)/75.,0,1)
def PN(x,z):
    """точка поверхности борта, наружная нормаль и вектор глубины v: v лежит в плоскости X=const, v·n=1 — глубина мерится по нормали, а стенки стоек и петель остаются в своих плоскостях X"""
    x,z=np.broadcast_arrays(np.asarray(x,float),np.asarray(z,float)); f=lambda a,b: _y(b)-bend_in(a,b); e=.05; gx=(f(x+e,z)-f(x-e,z))/.1; gz=(f(x,z+e)-f(x,z-e))/.1; n=np.stack([-gx,np.ones_like(gx),-gz],-1); l=np.linalg.norm(n,axis=-1,keepdims=True); v=n*[0,1,1]; return np.stack([x,f(x,z),z],-1),n/l,v*l/(v*v).sum(-1,keepdims=True)
def W(s,tol=.15):
    lo,hi=bbox(s); g=lambda x,z: PN(x,z)[0]
    def fn(V): p,_,v=PN(V[:,0],V[:,1]); return p+v*V[:,2:3]
    return SHT._warp(s,I(),[(ax,SHT._dyad(g,ax,lo,hi,tol)) for ax in(0,1)],fn)
def T(x,z,d=0,back=True):
    """рамка на поверхности борта: +Z наружу по нормали, +X назад (вперёд при back=False), +Y вверх (вниз)"""
    p,n,_=PN(x,z); return frame(p-n*d,n,(-1 if back else 1,0,0))
def TV(x,z,d=0,up=True):
    """рамка вдоль борта: +Z вверх (вниз) по поверхности — крепёж в полках поясов"""
    p,_,v=PN(x,z); k=-v[2]/v[1]; return frame(p-v*d,(0,k,1) if up else (0,-k,-1),(-1,0,0))
def TX(x,z,d,s): p,_,v=PN(x,z); return frame(p-v*d,(s,0,0),(0,0,1))                          # рамка вдоль оси X машины
bx=lambda x0,x1,z0,z1,r=0: rect2(abs(x1-x0),abs(z1-z0),r,((x0+x1)/2,(z0+z1)/2))               # прямоугольник в плоскости борта
sl=lambda cs,d0,d1: ext(cs,d1-d0,-d1)                                                         # пластина cs на глубине d0…d1
fb=lambda x0,x1,z0,z1,d0,d1: box(x1-x0,z1-z0,d1-d0,at=(x0,z0,-d1),a='lll')                    # брусок в осях развёртки
st=lambda pts,t=1.5,r=2.2: strip2(fillet2(pts,r,False,2) if r else pts,t)                      # гнутый лист по линии середины
hb=lambda cs,x0,x1: on('yz',ext(cs,x1-x0,x0))                                                 # профиль вдоль борта: сечение (Z,−d)
vb=lambda cs,z0,z1: on('zx',ext(cs,z1-z0,z0))                                                 # стойка: сечение (−d,X)
SH=lambda pts,t=1.5,r=2.2: st([(z,-d) for z,d in pts],t,r)                                    # сечение пояса точками (Z,d)
SV=lambda pts,t=1.5,r=2.2: st([(-d,x) for x,d in pts],t,r)                                    # сечение стойки точками (x,d)
def _nrm(b,x,z):
    """отверстие поперёк борта: на загибе ось наклонена по нормали — так же, как стоит винт в рамке T"""
    if x<610: return b
    _,n,v=PN(x,z); return b.transform(np.array([[1,0,n[0],0],[0,1,n[2]-v[2],0],[0,0,1,0]],float))
def hx(z,d,D,x0,x1,xr=None):
    """отверстие вдоль оси X машины в стенке стойки между x0 и x1 (на загибе борт уходит внутрь — ось отверстия остаётся прямой)"""
    xm=(x0+x1)/2 if xr is None else xr; b=on('yz',cyl(D,x1-x0,x0-xm)); b=b if xm<610 else b.transform(np.array([[1,0,0,0],[0,1,0,0],[PN(xm,z)[1][0],0,1,0]],float)); return b.translate((xm,z,-d))
hz=lambda L,D,d0=-10,d1=30: [_nrm(cyl(D,d1-d0,-d1,n=10),x,z).translate((x,z,0)) for x,z in L]            # отверстия поперёк борта
ho=lambda x,z,d,D,L=40: on('zx',cyl(D,L,-L/2)).translate((x,z,-d))                            # отверстие вдоль борта (ось Z)
minus=lambda cs,L: cs-CrossSection.batch_boolean(L,OpType.Add)
def poly(*p): return poly2([tuple(q) for q in p])
def arcp(c,r,a0,a1,n): a=np.radians(np.linspace(a0,a1,n+1)); return [(c[0]+r*math.cos(q),c[1]+r*math.sin(q)) for q in a]
def disk(x,z,r,n=96): return CrossSection([arcp((x,z),r,0,360,n)[:-1]])
def LOD(b,mat,e=.7): return Part(b,mat,low=[(b.simplify(e),mat)])
# ════════ опорные размеры (чего нет в layout.py — снято с чертежа) ════════
XF,XR=X_SIDE; XJ=OPEN['wL1'][2]; ZB=495.0; ZM,ZS=Z_MOULD; Rw,Zw=ARCH_CUT['r'],ARCH_CUT['z']; AX=(0.0,-WB); Z0=ZB+1.2
D0,D1,DZ,DT,DR=OPEN['door_drv'][1:]; DR=max(DR,130.0)      # радиус верхних углов проёма — по чертежам рис. 66 и 80 (панель поз. 1, капельник поз. 55, дверь) ≈130
D0=min(D0,-80.)      # задний край двери: на двух фотографиях (разрыв полос, скважина, ручка) и на чертеже панели поз. 1 он вплотную к окну wL1, X≈−80; в layout.py пока 8 (то же число — в fig80.py и fig70.py)
WZ0,WZ1=OPEN['wL1'][3:5]; PW=OPEN['wL1'][2]-OPEN['wL2'][2]; w1=OPEN['wL1']
RS=693.0; ZR_=Zw+RS                                          # порог двери водителя: спереди Z=1010, над аркой — дуга, концентричная колесу
def Sc(e=0,x0=None,x1=None,rf=150.):
    """линия порога двери (спереди назад), смещённая вверх на e"""
    x0=D0 if x0 is None else x0; x1=D1 if x1 is None else x1; xc=math.sqrt((RS+rf)**2-(DZ-Zw+rf)**2); a=math.degrees(math.atan2(DZ-Zw+rf,xc)); a1=90-max(0.,math.degrees(math.asin(x0/(RS+e))))      # задний край двери впереди оси колеса — дуга кончается раньше верхней точки
    return [(x1,DZ+e)]+arcp((xc,DZ+rf),rf-e,-90,-180+a,8)+arcp((0,Zw),RS+e,a,a1,13)[1:]+([(x0,ZR_+e)] if x0<0 else [])
def under(e,x0,x1): return poly(*(Sc(e,x0,x1)+[(x0,850),(x1,850)]))                 # всё ниже линии порога
def rib(e0,e1,x0,x1): return under(e1,x0,x1)-under(e0,x0-1,x1+1)                    # полоса между двумя эквидистантами порога
def door(e=0): return poly(*(Sc(-e,D0-e,D1+e)+[(D0-e,DT-DR-9),(D1+e,DT-DR-9)]))+bx(D0-e,D1+e,DT-3*DR,DT+e,DR+e)
AO=(560.0,550.0)                                             # наружная кромка стенки арки: радиус и высота центра (сверху шире, у концов уже) — по прямому снимку задней арки photo_rear_right_side: половина ширины ≈565 по канту, верх Z≈1115
def Ain(r,x=0,zb=Z0): return (disk(x,Zw,r)+bx(x-r,x+r,0,Zw))-bx(x-900,x+900,-200,zb)
def Aout(e=0,x=0,zb=Z0): return (disk(x,AO[1],AO[0]+e)+bx(x-AO[0]-e,x+AO[0]+e,0,AO[1]))-bx(x-900,x+900,-200,zb)
HL=OPEN['left_hatch'][1:]; HC=(HL[0]+HL[1])/2         # третий люк боковин (рис. 71, крышек 3) — слева, между панелями 5 и 8; размер как у правых
P1,P2,P3,P4,P5,P6,P7,P8,P9=-830.,-1337.,-1673.5,-2362.,-2572.,-2955.,-3807.,-4190.,-4880.   # стойки ниже окон
Z32=(1126.,1166.); Z52=(1595.,1641.5); Z38=HL[2]+13.; Z38o=551.0; Z41=(626.,666.); LT=(Z0,HL[2]-3.); LTo=(Z0,511.);      # нижний пояс: под багажным люком выше (проём люка с Z=550), у арок и впереди — прежний
LD,LF,dl=24.0,40.0,17.25     # пояса; притвор двери: ширина сзади/сверху, спереди, глубина полки
SW0=(590.,786.,562.,690.)                                    # окно подножки водителя
def stp(e=0): x0,x1,z0,z1=SW0; return CrossSection([fillet2([(x0-e,z0-e),(x1+e,z0-e),(x1+e,z1+e),(x0-e,z1+e)],[12+e,12+e,85+e,20+e])])
# ── разметка крепежа борта
def amid(q): a=math.radians(q); h_=AO[1]-Zw; ro=h_*math.sin(a)+math.sqrt((AO[0]-2)**2-(h_*math.cos(a))**2); r=(Rw+ro)/2-2.5; return r*math.cos(a),Zw+r*math.sin(a)      # середина облицовки арки
AS=[[(AX[0]+x,z) for x,z in map(amid,np.linspace(4,176,14))],[(AX[1]+x,z) for x,z in map(amid,np.linspace(4,176,13))]]                      # 27 винтов арок
DK=14.0                                                         # капельник двери у петельной стороны отступает от проёма на 14 мм дальше (на фото он почти у стыка с передком): иначе угол открываемой двери задевает его отворот
DS=[(D0-7.5,DT-145.),(D1+9.8+DK,DT-145.)]+[(x,DT+7.5) for x in np.linspace(D0+140,D1-140,5)]                                                          # капельник двери
_so=np.array(Sc(-11,D0,D1))[::-1]; SS=[(x,float(np.interp(x,_so[:,0],_so[:,1]))) for x in(D0+40,140.,235.,340.,450.,600.,D1-43)]                # порог двери
GX=[(XR+70+(XF-XR-110)*i/28,2633.0) for i in range(29)]; XSC=(692.,700.)                                                                    # капельник крыши; винт подножки
CX=20.8; XA=XJ-3-CX; XM=(XA+XR+3+CX)/2; LR=XA-(XM+1.5+CX); XB=XM-1.5-CX                                                                     # молдинг: торцы профилей
rvx=lambda n,a: [a-q for q in np.linspace(55,LR-55,n)]; RV={ZS:6,ZM:5}; ENDS=[(XA,False),(XM+1.5+CX,True),(XB,False),(XR+3+CX,True)]
RIV=[(x,z) for z,n in RV.items() for x in rvx(n,XA)+rvx(n,XB)+[x+(-13 if b else 13) for x,b in ENDS]]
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
FR={19,20,21,22,23,24,27,35,37,39,41,42,45,47,48,50,51,52,53,54,55,56,57,59,61,62,63,67,68,69,70,71,72,74,75,77,78,105,106}      # строки каркаса, которые сверлятся по месту
A=lambda k,*a,**kw: bored(k,*a,**kw) if k in FR else F.add(k,*a,**kw)
# ════════ каркас: пояса ════════
Xb0,Xb1=XJ+10.4,-5026.4; endc=[sl(bx(-5040,-5016.6,480,1700),0,2.6),sl(bx(XJ-.1,0,900,1700),0,2.6)]; rh_=hz(RIV,3.6)
sill=union(hb(SH([(1609,40.25),(Z52[0]+.75,40.25),(Z52[0]+.75,1.75),(WZ0-.1,1.75)]),Xb1,Xb0),hb(SH([(1628,40.25),(Z52[1]-.75,40.25),(Z52[1]-.75,2.4)]),Xb1,Xb0)); A(62,W(diff(sill,endc,rh_)),mat=pf)
top_=hb(SH([(2585.1,1.75),(2596.7,1.75)],r=0)+SH([(2609,40.25),(2596.75,40.25),(2596.75,1.75),(2639.2,1.75),(2639.2,40.25),(2628,40.25)]),XR,XF); _t106=W(diff(top_,hz(GX+DS,3.0)),.06)
try:        # пояс крыши 74.065 своей полкой заходит за внутреннюю отбортовку: в этом месте отбортовка подрезана
    for _,_,m_ in placed(74,[65]):
        for c_ in (_t106^m_).decompose():
            if c_.volume()>5:
                b_=c_.bounding_box(); n_=max(1,int((b_[3]-b_[0])/4)); w_=(b_[3]-b_[0])/n_
                for k_ in range(n_):
                    q_=(c_^box(w_,400,400,at=(b_[0]+(k_+.5)*w_,b_[1],b_[2]),a='ccc'))
                    if q_.volume()>.01: g_=q_.bounding_box(); _t106=_t106-box(w_+.6,g_[4]-g_[1]+.4,g_[5]-g_[2]+.4,at=((g_[0]+g_[3])/2,(g_[1]+g_[4])/2,(g_[2]+g_[5])/2),a='ccc')
except (KeyError,FileNotFoundError,OSError): pass
A(106,max(_t106.decompose(),key=lambda q:q.volume()),mat=pb)
mid=hb(SH([(Z32[0]+13,40.25),(Z32[0]+.75,40.25),(Z32[0]+.75,1.75),(Z32[1]-.75,1.75),(Z32[1]-.75,40.25),(Z32[1]-13,40.25)]),Xb1,Xb0); SN=[TV(HC+q,Z32[0]+1.5,22) for q in(-230,230)]
A(37,W(diff(mid,endc,rh_,[ho(HC+q,Z32[0],22,7,8) for q in(-230,230)])),mat=pf)
def low(x0,x1,LT=LTo,Z38=Z38o): f=1.75 if LT is LTo else 2.3; return hb(SH([(ZB+14,40.25),(LT[0]+.75,40.25),(LT[0]+.75,f),(LT[1]-.75,f),(LT[1]-.75,23.75),(Z38-.75,23.75),(Z38-.75,40.25),(Z38-13,40.25)]),x0,x1)
A(27,W(low(AO[0]+.5,791.7)),mat=pf); A(59,W(low(-5016.6,AX[1]-AO[0]-.5)),mat=pf)
A(45,W(diff(low(AX[1]+AO[0]+.5,-AO[0]-.5,LT,Z38),[ho(HC+q,Z38,31,6.6,8) for q in(-28,28)])),mat=pf)
# ── стойки
up=union(vb(SV([(-26,1.75),(26,1.75)],r=0),WZ0+.1,WZ1-.1),vb(SV([(-14.75,2.4),(-14.75,40.25),(14.75,40.25),(14.75,2.4)]),Z52[1]+.1,2595.9)); A(74,W(up),[Tr(x,0,0) for x in POSTS_L[1:4]],mat=pb)
A(61,W(diff(union(vb(SV([(-5060,3.4),(-5042,3.4),(-5039.2,1.75),(-5016.7,1.75)],r=0),Z0,2584.9),vb(SV([(-5028.2,2.4),(-5028.2,40.25),(-5059.2,40.25),(-5059.2,3.4)]),Z0,2595.9)),hz(RIV,3.6))),mat=pf)
zt_,zb_=Z52[0]-.15,Z32[1]+.15
s47=W(vb(SV([(8,18),(8,11.75),(-19.25,11.75),(-19.25,40.25),(19.25,40.25),(19.25,30)]),zb_,zt_)); A(55,s47,[Tr(x,0,0) for x in(P2,P4,P7,P8,P9)],mat=pf); A(77,s47,Tr(P5,0,0),mat=pf)
A(53,W(vb(SV([(-29,40.25),(-17,40.25),(-17,11.75),(17,11.75),(17,40.25),(29,40.25)]),zb_,zt_)),[Tr(x,0,0) for x in(P1,P3,P6)],mat=pf)
p47=lambda z: W(vb(SV([(-19.25,14),(-19.25,1.75),(19.25,1.75),(19.25,40.25),(-19.25,40.25),(-19.25,28)]),z+.1,Z32[0]-.1)); A(47,p47(Z38),[Tr(x,0,0) for x in(P3,P6)],mat=pf); A(47,p47(Z38o),Tr(P8,0,0),mat=pf)
A(41,W(diff(vb(SV([(-19.25,40.25),(-19.25,1.75),(19.25,1.75),(19.25,40.25)]),Z38+.1,Z32[0]-.1),on('yz',cyl(6.6,12,-26)).translate((0,880,-25)))),Tr(P1,0,0),mat=pf)
A(78,W(vb(SV([(20.8,16),(20.8,40.25),(62,40.25)]),zb_,zt_)),Tr(P5,0,0),mat=pf)
# ── проём двери водителя: стойки № 2, дополнительная № 2, № 1; ступень притвора под дверь
STR=(1560.,33.)                                              # ответная часть замка двери: Z и полушаг винтов
ntop=sl(bx(-300,900,2584.9,2600),-5,2.55)                    # подрезка наружных полок стоек под вертикальную полку верхнего пояса
JP=XJ+6.0                                                    # стык наружных панелей — посередине полки стойки поз. 60 (обе кромки лежат на ней)
XK=XJ+44.0                                                   # сдвоенная стойка: поз. 60 — корытный профиль X −128…−84, поз. 59 — у кромки проёма X −110…−56
A(70,W(diff(union(vb(SV([(XJ,1.75),(XJ+11.25,1.75),(XJ+11.25,40.25),(XK,40.25),(XK,19.5)]),1080.,2595.9)),sl(Aout(.6),-5,60),ntop)),mat=pf)
A(69,W(diff(vb(SV([(D0-30,1.75),(D0-2.25,1.75),(D0-2.25,dl),(D0+LD-.75,dl),(D0+LD-.75,40.25),(D0+LD-18,40.25)]),ZR_+.1,2595.9),hz(DS+SS,3.0),ntop,[on('yz',cyl(6.6,12,D0+LD-6)).translate((0,STR[0]+q,-29)) for q in(-STR[1],STR[1])])),mat=pf)
ring=lambda o,i: poly2([(-d,x) for x,d in o])-poly2([(-d,x) for x,d in i]); rng=lambda x0,x1,d0,d1,t=1.5: ring([(x0,d0),(x1,d0),(x1,d1),(x0,d1)],[(x0+t,d0+t),(x1-t,d0+t),(x1-t,d1-t),(x0+t,d1-t)])
DW,DG,XG=5.5,30.5,D1-16.0      # притвор у петель: стенка отступает от кромки проёма, вдоль неё — жёлоб глубиной DG, в который заходит передняя кромка открываемой двери (борт выпуклый, а ось петель прямая)
s86=ring([(D1+DW,1),(XF,1),(XF,39.8),(D1-LF,39.8),(D1-LF,16.5),(XG,16.5),(XG,DG),(D1+DW,DG)],[(D1+DW+1.5,2.5),(XF-1.5,2.5),(XF-1.5,38.3),(D1-LF+1.5,38.3),(D1-LF+1.5,18),(XG-1.5,18),(XG-1.5,DG+1.5),(D1+DW+1.5,DG+1.5)])
ZMR=[float(np.mean([t[2,3] for t in np.reshape(port(63,k_,default=[Tr(0,0,z_)]),(-1,4,4)) if t[1,3]>=0])) for k_,z_ in(('зеркало верх',2145.),('зеркало низ',1967.))]
HNG=[(1235.,()),(DT-323.,(-41,41))]; LIM=1418.0                  # петли двери: высоты и болты на стойке (нижняя приварена; верхняя Z=2145 — по двум фотографиям); ограничитель
hh=[hx(z+q,30,8.2,D1-LF-6,D1-LF+8,D1-LF) for z,Q in HNG for q in Q]+[hx(LIM-38,30,8.4,D1-LF-6,D1-LF+8,D1-LF)]+[fb(D1-34,XG+.1,z-62,z+62,15.5,20) for z,Q in HNG]+[hx(z+q,7.6,15,XF-5,XF+2,XF) for z in ZMR for q in(-16,16)]      # болты и карманы под шарниры петель; окна в передней стенке под гайки кронштейнов зеркала на стойке передка (рис. 63)
A(105,W(diff(union(vb(s86,DZ+.1,2595.9),vb(rng(792,XF,1,41),Z0,DZ+.3),sl(bx(XF-1.5,XF,Z0,1500),39.5,52)),hz(DS+SS,3.0,0,10),hh,ntop)),mat=pf)       # выше порога — с притвором двери; ниже подоконного пояса — отбортовка под стык с передком
X17=(D0-1,791.7); web17=under(0,*X17)-Aout(.6)-bx(-600,900,800,917)
A(19,W(diff(union(sl(web17,1,2.5),sl(rib(-1.5,0,*X17),2.4,41),sl(rib(-15,-1.4,*X17),39.5,41),sl(bx(465,X17[1],917,918.5),2.4,22)),hz(SS,3.0))),mat=pf)
A(20,W(union(sl(rib(-72,-40,D0+74,690),2.55,4.05),sl(rib(-41.5,-40,D0+74,690),4,38))),mat=pf)
g17=poly((D0+30,ZR_-1.7),(D0-1,ZR_-1.7),(D0-1,1080),(D0+72,1080),(D0+72,ZR_-62))-Aout(23); A(17,W(sl(g17,2.6,4.1)),mat=pf,at=[Tr(0,0,0),Tr(0,-35.2,0)])      # косынки связывают стойки поз. 59 и 60 с надарочным поясом: снаружи и за отбортовкой пояса
cr_=bx(D0+LD,D1-LF,2000,DT-LD,DR-LD); cb_=bx(D0+LD+.2,D1-LF-.2,DT-DR-4,DT-LD+.1)      # закруглённые концы профиля поз. 57 — опора уплотнителя двери в углах
A(67,W(diff(union(sl(cb_-cr_,dl-.75,dl+.75),sl((cr_.offset(1.5,JoinType.Round,2,48)-cr_)^cb_,dl,39.6),hb(SH([(2595.3,3.4),(DT+.85,3.4),(DT+.85,dl),(DT-LD+.75,dl),(DT-LD+.75,39.6)]),D0+LD+.2,D1-LF-.2)),hz(DS,3.0,0,20))),mat=pf)
ko=bx(D0+30,D1-48,2000,DT-29,DR-30); A(68,W(diff(union(sl(bx(D0-20,800.5,DT-135,2626,6)-ko-bx(782.5,900,2000,2441),41.1,42.1),sl((ko.offset(1.2,JoinType.Round,2,48)-ko)^bx(-200,900,DT-135,2700),34,41.2)),hz([(198.,2600),(588.,2600)],6,20,60))),mat=pb)
# ── арки, раскосы, распорки, малые стойки, труба бака
hA=hz(AS[0],3.0,0,6)+hz([(x+WB,z) for x,z in AS[1]],3.0,0,6)
A(21,W(diff(union(sl(Aout()-Ain(Rw+3),1,2.5),sl(Aout()-Aout(-1.5),2.4,22)),hA)),[Tr(x,0,0) for x in AX],mat=pf)
_s=poly((0,Zw),*arcp((0,Zw),900,92,166,12)); A(22,W(diff(union(sl((disk(0,Zw,568)-disk(0,Zw,543))^_s,2.55,4.05),sl((disk(0,Zw,544.5)-disk(0,Zw,543))^_s,4,26)),hA)),[Tr(x,0,0) for x in AX],mat=pf)
def brace(x0,z0,x1,z1,w,trim,d0=11.0,h=20.0,t=1.5):
    """швеллер раскоса шириной w между двумя точками, полками внутрь; концы подрезаны по поясам и стойкам"""
    s=on('yz',ext(st([(-w/2+.75,-d0-h),(-w/2+.75,-d0-.75),(w/2-.75,-d0-.75),(w/2-.75,-d0-h)],t),math.hypot(x1-x0,z1-z0)+160,-80)); return W(s.rotate((0,0,math.degrees(math.atan2(z1-z0,x1-x0)))).translate((x0,z0,0))^sl(trim,0,60))
A(42,brace(XJ+12,1562,P1+34,1186,36,bx(P1+30.2,XJ+10.3,zb_,zt_)),mat=pf); A(72,brace(P1-34,1190,P2+24,1574,45,bx(P1-30.2,P2+20.3,zb_,zt_)),mat=pf)
A(57,brace(-24,1574,-309,1186,28,bx(-309.8,-20.3,zb_,zt_)),[Tr(P2,0,0),Tr(P5-44,0,0),Tr(P7-52,0,0)],mat=pf)
def strut(zc,x0,x1,ax,h=38): return W(hb(SH([(zc-h/2+12,40.25),(zc-h/2+.75,40.25),(zc-h/2+.75,1.75),(zc+h/2-.75,1.75),(zc+h/2-.75,40.25),(zc+h/2-12,40.25)]),x0,x1)-sl(Aout(.3,ax),0,60))
A(39,strut(920.,P1+20.2,-300,0),mat=pf); A(52,strut(950.,AX[1]+300,P6-20.2,AX[1]),mat=pf); A(56,strut(930.,P8+20.2,AX[1]-300,AX[1]),mat=pf)
A(24,W(diff(hb(SH([(705,26),(692.75,26),(692.75,1.75),(729.25,1.75),(729.25,26),(717,26)]),400,791.7),sl(Aout(.3),0,60),hz([XSC],3.0))),mat=pf); A(23,W(vb(SV([(582,28),(582,1.75),(618,1.75),(618,28)]),730.2,916.8)),mat=pf)
A(49,W(hb(poly2([(Z41[0],-41),(Z41[1],-41),(Z41[1],-1.25),(Z41[0],-1.25)],4)-poly2([(Z41[0]+2,-39),(Z41[1]-2,-39),(Z41[1]-2,-3.25),(Z41[0]+2,-3.25)],2),P6+20.2,P3-20.2)),mat=pf)
th=OPEN['tank_hatch']; u42=lambda s: W(vb(SV([(s*36.5,2.5),(0,2.5),(0,38)],3,4),Z41[1]+.1,Z32[0]-.1)); A(50,u42(1),Tr(th[2]+13,0,0),mat=pf); A(50,u42(-1),Tr(th[1]-13,0,0),mat=pf)
A(48,W(vb(SV([(-15,30),(-15,1.75),(15,1.75),(15,30)]),Z38+.1,Z41[0]-.1)),Tr(-1987,0,0),mat=pf)
# ── гайки в поясах, кронштейны, опоры домкрата, уголки сидений
wnut=Part(diff(union(cyl(18,1.5),cyl(11,8.5,c2=.6)),fast.tap(6,1,12).translate((0,0,-1)),cyl(6.6,.8,-.01)),'zinc',kind='nut',h=8.5); A(38,wnut,[t@Tr(0,0,.08) for t in SN])
nut38=Part(diff(union(ext(rect2(20,12,2),2),cyl(10.5,7.5,c2=.5)),fast.tap(6,1,11).translate((0,0,-1))),'zinc',kind='nut',h=7.5); A(46,nut38,[TV(HC+q,Z38-1.85,31,False) for q in(-28,28)])
A(43,asm(('Уголок',W(diff(union(fb(HC-46,HC+46,Z38+.1,Z38+3.1,23.6,44.2),fb(HC-46,HC+46,Z38+.1,Z38+24,41.2,44.2)),[ho(HC+q,Z38,31,6.6) for q in(-28,28)])),pf),('Косынка приварная',[W(on('yz',ext(poly2([(Z38+3.15,-41.15),(Z38+16,-41.15),(Z38+3.15,-30)]),3,HC+q-1.5))) for q in(-44.5,44.5)],pf,(0,30,30))))
jack=asm(('Уголок опоры',W(union(fb(-40,40,ZB-3.2,ZB+1.0,19,46),fb(-40,40,ZB-3.2,Z38+6,42,46))),pf),('Косынка приварная',[W(on('yz',ext(poly2([(ZB+1,-46.05),(ZB+52,-46.05),(ZB+1,-66),(ZB-3.2,-66),(ZB-3.2,-46.05)]),4,q-2))) for q in(-32,32)],pf,(0,-40,0)),('Кольцо под домкрат',W(diff(on('zx',cyl(50,8.75,ZB-12,c=1.2)).translate((0,0,-33)),on('zx',cyl(38,12,ZB-13)).translate((0,0,-33)))),pf,(0,0,-40)))
A(40,jack,[Tr(-764,0,0),Tr(-2790,0,0)]); A(60,jack,Tr(-4246,0,0))
HM=[(q,530.) for q in sorted(t[0] for t in TAIL)]; xm=sum(q for q,_ in HM)/2; xk=P6+20.6                      # поз. 43: два отверстия Ø9 прямо над концами выхлопных труб, у задней арки
A(51,asm(('Кронштейн',W(diff(union(sl(bx(xm-86,xm+86,498,572,8),41.2,44.2),fb(xk,xm+80,Z38+.1,Z38+3.1,24.2,41.6)),hz(HM,9,30,60))),pf),('Косынка приварная',[W(on('yz',ext(poly2([(Z38+3.15,-41.15),(Z38+20,-41.15),(Z38+3.15,-26)]),3,q))) for q in(xk+3,xm+74)],pf,(0,0,40))))
nt8=fast.nut(8); SA=[-285.,-1015.,-1745.]; seat=W(diff(union(fb(-30,30,Z32[1]+.1,Z32[1]+4.1,6,41),fb(-30,30,Z32[1]+.1,Z32[1]+60,37,41)),hz([(-17,Z32[1]+40),(17,Z32[1]+40)],9,30,50)))
A(35,asm(('Уголок',seat,pf),('Гайка М8 приварная',[nt8.tf(T(q,Z32[1]+40,36.95)) for q in(-17,17)],'zinc',(0,40,0))),[Tr(x,0,0) for x in SA])
# ── косынки стоек (углы окон): слой в плоскости стоек и второй, заведённый за полки стойки и пояса
WC=lambda k,e=0: rrect(OPEN[k][1]-e,OPEN[k][2]+e,OPEN[k][3]-e,OPEN[k][4]+e,OPEN[k][5]+e,9); hW=lambda k,e=0: poly2(WC(k,e))      # контуры окон с дробными углами
def kos(front,top):
    xc=w1[2] if front else w1[1]; zc=WZ1 if top else WZ0; u=-1 if front else 1; v=-1 if top else 1; q=lambda a,b: bx(xc+u*a,xc+u*b,zc+v*a,zc+v*b)
    return W(union(sl(q(.1,61)-hW('wL1'),1,2.5),sl(q(-9.3,54)-hW('wL1',10.6),2.5,4.0)))
for f_ in(1,0):
    for t_ in(1,0): g=kos(f_,t_); A(63,g,Tr(0 if f_ else -PW*3,0,0),mat=pb); A(75,g,[Tr(-PW*i,0,0) for i in((1,2,3) if f_ else (0,1,2))],mat=pb)
# ── профили рихтовочные под средней панелью
rh=lambda x0,x1: hb(SH([(1420,1.75),(1432,1.75),(1435.5,10.3),(1454.5,10.3),(1458,1.75),(1470,1.75)],1.2,2.2),x0,x1); A(71,W(rh(XJ-1222,XJ-.5)),[Tr(0,0,0),Tr(-1222,0,0)],mat=pf); A(54,W(rh(-4992,XJ-2444.5)),mat=pf)
# ════════ наружные панели (лист off 0…1) ════════
ZT=2617.0; SK=lambda cs: ext(cs,.88,-.88); X89=-3700.0; TH=hole('tank_hatch'); c4=lambda L,d=4.4: [circ2(d,q,10) for q in L]     # верх панелей — под полкой капельника
ALL=(XR-50,XF+50)                                            # полоса на всю длину панели
def coat(s,*bands,tol=.15):
    """наружная панель, окрашенная по-заводскому: белый лист и голубые полосы — краска на нём, деталь одна. bands — (полоса из STRIPE, X от, X до).
    Делится уложенный на борт лист: полоса — его лицевые 0,5 мм, изнанка под ней белая (отдельным телом: тогда упрощённые сетки просмотра не проступают сквозь полосу)"""
    w=W(s,tol); r=lambda e,d0,d1: union([W(fb(x0+e,x1-e,STRIPE[k][0]+e,STRIPE[k][1]-e,d0,d1)) for k,x0,x1 in bands]); f=r(0,-4,.5); b=r(1,.2,2); v=w-f; return named(Part([(v-b,pb),(v^b,pb),(w^f,pa)]),'Панель')
fold_=lambda x0,x1: fb(x0,x1,ZB,ZB+1,0,18)                    # подгиб нижней кромки под пояс
MK=[(-605.,752.),(-2990.,752.)]; RP=(-530.,1032.); LMP=lambda x,z,g,D,d: [circ2(D,(x,z)),circ2(d,(x-g,z)),circ2(d,(x+g,z))]; exP=(0,970,-1450); ASH=c4(AS[0]+AS[1])
A(2,coat(union(SK(minus(bx(XJ,XF,ZB,ZT)-bx(XJ-1,JP,ZB-1,WZ0+.6)-Ain(Rw,0,300)-door()-bx(D1-300,D1,DT-400,DT,112)-stp(),ASH+c4(DS+SS+[XSC]))),fold_(Rw+.6,XF)),('up',-300,D0+5),('mid',-300,D0+5),('low',0,XF+50),tol=.06),ex=(0,340,-2380))      # две верхние полосы идут по двери (рис. 80) и продолжаются за ней, впереди двери их нет; нижняя — перед аркой
A(6,coat(union(SK(minus(bx(HL[1],JP-.6,ZB,ZM-12)-Ain(Rw,0,300),LMP(*RP,32,22,5)+LMP(*MK[0],48,16,3.4)+ASH)),fold_(HL[1],-Rw-.6),fb(HL[1],HL[1]+1,HL[2]+2,HL[3]-1,.5,16)),('low',*ALL)),ex=(290,970,-1570))
A(7,W(hb(st([(ZB+.5,-18),(ZB+.5,-.5),(HL[2]-1.6,-.5),(HL[2]-1.6,-22.45),(HL[2]+12.2,-22.45)],1.0,1.4),HL[0]+.4,HL[1]-.4)),mat=pb,ex=(250,970,-1570))
A(8,coat(SK(minus(bx(XR,JP-.6,ZM-10,WZ0),c4(RIV,3.6))),('up',*ALL),('mid',*ALL)),ex=exP)
A(9,coat(union(SK(minus(bx(X89+.4,HL[0],ZB,ZM-12)-Ain(Rw,AX[1],300)-TH,LMP(*MK[1],48,16,3.4)+ASH)),fold_(AX[1]+Rw+.6,HL[0]),fb(HL[0]-1,HL[0],HL[2]+2,HL[3]-1,.5,16),sl(TH.offset(1,JoinType.Round,2,24)-TH,.5,12)),('low',*ALL)),ex=(90,970,-1570))
A(10,coat(union(SK(minus(bx(XR,X89-.4,ZB,ZM-12)-Ain(Rw,AX[1],300),ASH)),fold_(XR,AX[1]-Rw-.6)),('low',*ALL)),ex=(-20,970,-1570))
A(11,W(SK(bx(XR,-4890,WZ0+.4,ZT)-hW('wL4'))),mat=pb,ex=(-260,370,0))
# ════════ подножка водителя (в осях машины: ниша горизонтальна) ════════
yx=lambda cs,y0,y1: on('xz',ext(cs,y1-y0)).translate((0,y1,0)); YS=float(_y(620.)); zf=SW0[2]; zt0=zf+3.5; xs_=(SW0[0]+SW0[1])/2
bp=[(xs_-60,YS-62.),(xs_+60,YS-62.),(xs_,YS-112.)]; H6=[cyl(6.6,100,500).translate((x,y,0)) for x,y in bp]
hous=union(W(sl((stp(14)-stp(.2))^bx(577.5,791.5,520,691.7),1.1,2.3)),inside(yx(stp(1.35)-stp(.15),YS-152,1260),1.1),yx(stp(1.35),YS-153.2,YS-152)); A(25,diff(hous,H6),mat=pf,ex=(0,-190,60))
ys0=YS-51.5; bb=lambda w,y0,y1,z0,z1: box(w,y1-y0,z1-z0,at=(xs_,y0,z0),a='cll')
A(26,diff(union(bb(176,ys0-98,ys0-2,zf-3.5,zf-1.5),bb(176,ys0-2.4,ys0-.4,zf-21.5,zf-1.5),bb(176,ys0-98,ys0-96,zf-21.5,zf-1.5),bb(176,ys0-98,ys0-86,zf-21.5,zf-19.5)),H6),mat=pf,ex=(0,-190,-90))
lin=union(W(sl((stp(9)+bx(XSC[0]-34,XSC[0]+34,688,707,5))-stp(-1.2),-1.3,-.1)),inside(yx(stp(-.05)-stp(-1.4),YS-150.5,1260),-.7),yx(stp(-.05),YS-151.9,YS-150.5)); A(28,diff(lin,H6,tf(cyl(4.4,9,-4),T(*XSC,-1))),mat='plastic_black',ex=(0,180,-100))
tr=union(bb(173,YS-142,YS+4,zt0-1.95,zt0),bb(173,YS+2,YS+4,zt0-20,zt0),[bb(168,YS-134+i*17.5,YS-131+i*17.5,zt0-.05,zt0+1.35) for i in range(8)],[bb(168,YS+3.95,YS+5.35,zt0-6-i*5,zt0-4-i*5) for i in range(3)])
A(29,diff(tr,H6,[cyl(14,3,zt0).translate((x,y,0)) for x,y in bp]),mat='alu',ex=(0,350,-170)); F.bolt_up([Tr(x,y,zt0) for x,y in bp],zt0-(zf-3.5),top=[32],bottom=[33,30],ex=(0,350,-170)); A(31,F.P(31),T(*XSC,-1.3),ex=(0,330,60))
# ════════ облицовка арок: резиновая накладка с губой, профиль-кант по наружному краю, саморезы ════════
Co=lambda e=0: Aout(e-2,0,ZB+.3); Ai=lambda e: Ain(Rw-e,0,ZB+.3)
def cover_(L): return LOD(W(diff(union(sl(Co(-12.5)-Ai(1),-3.1,-.1),sl(Co()-Co(-13),-4.2,-1.2),sl(Ai(.1)-Ai(3.6),-15,20),sl(Ai(.1)-Ai(6),-15.5,-11.5)),hz(L,4.4,-20,20))),'rubber')
kant=W(union(sl(Co(1)-Co(-11.8),-1.1,-.05),sl(Co(6.5)-Co(.05),-4.6,-.05),sl(Co(5.2)-Co(1.2),-6,-4.5)))
for i,x in enumerate(AX): A(3,cover_([(a-x,b) for a,b in AS[i]]),Tr(x,0,0),ex=(0,670,-2160)); A(4,kant,Tr(x,0,0),mat='rubber',ex=(0,900,-1960)); A(5,F.P(5),[T(a,b,-3.1) for a,b in AS[i]],ex=(0,1000,-2250))
# ════════ молдинги: алюминиевый профиль на заклёпках, вставка, наконечники ════════
railsec=st([(-7.6,5.2),(-10.9,5.2),(-10.9,.6),(10.9,.6),(10.9,5.2),(7.6,5.2)],1.2,0); a_=np.linspace(0,math.pi,11)
ins=poly2([(13.5,.4)]+[(13.5*math.cos(q),6+4*math.sin(q)**.7) for q in a_]+[(-13.5,.4),(-11.7,.4),(-11.7,5.95),(-6.7,5.95),(-6.7,4.5),(-9.9,4.5),(-9.9,3),(9.9,3),(9.9,4.5),(6.7,4.5),(6.7,5.95),(11.7,5.95),(11.7,.4)]); insL=on('yz',ext(ins,LR)); mold=asm(('Молдинг, отрезок передний',insL,'plastic_black'),('Молдинг, отрезок задний',insL.translate((XA-XB,0,0)),'plastic_black',(120,0,0)))
cap=(ext(bx(-10,21,-15.5,15.5,2.5),12)^on('xz',ext(poly2([(-10,0),(-10,11.4),(1.6,11.4),(1.6,8.6),(20,8.6),(21,7.4),(21,0)],.5),60,-30)))-box(10.05,27.4,10.2,at=(-10.05,0,-.05),a='lcl')-cyl(3.6,20,-5).translate((13,0,0))-cyl(8.4,20,2.4).translate((13,0,0)); rv,rvc=F.P(13,head_='blind',grip=3.75),F.P(13,head_='blind',grip=4.95)
for z,n in RV.items():
    e=np.array((0,1140,-930) if z==ZS else (0,1020,-1120)); A(15,diff(on('yz',ext(railsec,LR)),[cyl(3.6,9,-3,n=10).translate((XA-x,0,0)) for x in rvx(n,XA)]),[T(XA,z),T(XB,z)],mat='alu',ex=e); A(14,mold,T(XA,z),ex=e+(0,40,-150))
    for x,b in ENDS: s=-1 if b else 1; A(12,cap,T(x,z,0,b),mat='plastic_black',ex=e+(70*s,40,-150)); A(13,rvc,T(x,z,0,b)@Tr(13,0,2.4),ex=e+(110*s,70,-160))
    A(13,rv,[T(x,z)@Tr(0,0,1.2) for x in rvx(n,XA)+rvx(n,XB)],ex=e+(0,90,-60))
# ════════ капельники, облицовка порога двери; винты 4×18 ════════
A(16,W(diff(hb(SH([(2639.6,.35),(2618.7,.35),(2618.7,-13),(2627.5,-13.8)],1.2,1.6),XR,XF),hz(GX,4.4))),mat=pb,ex=(0,0,600)); upz=bx(-300,1000,DT-180,2700)
doork=lambda e: door(e)+(door(e).translate((DK,0))-bx(-900,300,0,3000))      # контур капельника: передний угол сдвинут на DK
A(66,W(diff(union(sl((doork(13.4)-doork(2.6))^upz,-1.5,-.05),sl((doork(2.7)-doork(1.4))^upz,-4.2,-.05)),hz(DS,4.4))),mat='rubber',ex=(0,520,40))
A(65,W(diff(union(sl((doork(13)-doork(3))^upz,-2.8,-1.6),sl((doork(4.2)-doork(3))^upz,-15.5,-1.7),sl((doork(9)-doork(3))^upz,-16.5,-15.3)),hz(DS,4.4,-10,30))),mat=pb,ex=(0,520,-170))
xo=(D0+.5,D1-.5); xi=(D0+LD+.4,D1-LF-.5); A(34,W(diff(union(sl(rib(.4,1.8,*xo),-2,16.2),sl(rib(.4,1.8,*xi),16,36),sl(rib(-20,1.6,*xo),-2,-.1),sl(rib(-20,-18.4,*xo),-4,-1.9),[sl(rib(1.5,2.5,*(xo if q<15 else xi)),q,q+1.6) for q in(2,7.5,13,19,25,31)]),hz(SS,4.4))),mat=pb,ex=(0,390,-55))      # белая: на фотографиях полоса под дверью не выделяется
w4=F.P(64); A(64,w4,[T(x,z,-.25) for x,z in GX],ex=(0,60,600)); A(64,w4,[T(x,z,-2.8) for x,z in DS],ex=(0,600,-330)); A(64,w4,[T(x,z,-2.0) for x,z in SS],ex=(0,470,-90))
# ════════ окна: wL1 и wL4 — аварийные, wL2 и wL3 — со сдвижной форточкой; всё чертится в проёме wL1 и ставится сдвигом на шаг окон ════════
C=WC('wL1'); Xf,Xr=w1[2],w1[1]; tp,tg,gg=2.5,5.0,7.0; Xc=(Xf+Xr)/2; ZF=2215.0                      # лист проёма, стекло, перемычка уплотнителя, середина, стык форточки с нижним стеклом
q2=lambda y0,y1,z0,z1: rect2(y1-y0,z1-z0,0,((y0+y1)/2,(z0+z1)/2)); U2=lambda *a: CrossSection.batch_boolean(list(a),OpType.Add); mz=lambda cs: cs.mirror((0,1)).translate((0,tp))
hS=lambda **k: profile('H',tg=tg,tp=tp,lock=True,**k)[0].cs().simplify(.12); lS=lambda **k: profile('lock',tg=tg,tp=tp,**k)[0].cs().simplify(.1)
def loop(sec,clip=None):
    """профиль по контуру проёма: y — наружу от центра окна (0 — кромка проёма), z — наружу от борта; clip — оставить внутри контура"""
    b=seal_frame(C,sec,z=0,low=False).bodies[0][0]; return b if clip is None else b^sl(clip,-60,60)
gls=lambda cs,z: glass([tuple(q) for q in ring2(cs)],t=tg,r=0).tf(Tr(0,0,z)).bodies[0][0]
em=[Tr(0,0,0),Tr(-3*PW,0,0)]; sm=[Tr(-PW,0,0),Tr(-2*PW,0,0)]; dxs=lambda e,k,n=1: [tuple(np.add(e,(q,0,0))) for q in(k,-k) for _ in range(n)]      # на разнесённом виде окна раздвинуты вдоль борта
# ── аварийное окно: стекло, уплотнитель с двумя замками; внутренний замок — с кольцом на шплинте
k6=dict(dg=9,dp=8,H=16); l186=lS(**k6); EX=lambda y,z=1650,x=0: (x,y,z)
Zk=2150.; dk=10.3; t_=T(Xr+gg/2,Zk+2.6,dk); KT=np.eye(4); KT[:3,0],KT[:3,1],KT[:3,2],KT[:3,3]=t_[:3,1],t_[:3,0],-t_[:3,2],t_[:3,3]      # шплинт: вверх в торец замка, ушко в стыке
lin_=diff(W(loop(mz(l186).translate((0,-tp)))-fb(Xr-10,Xr+20,Zk-4.5,Zk+3,4,15)),tf(cyl(2.1,18,-.5),KT@Ry(90)))
A(79,W(gls(CrossSection([inset(C,gg)]),-tp/2-tg/2)),em,mat='glass',ex=dxs(EX(700),430)); A(80,LOD(lin_,'rubber_grey'),em,ex=dxs(EX(850),430)); A(83,LOD(W(loop((hS(**k6)^mz(hS(**k6))).translate((0,-tp)))),'rubber'),em,ex=dxs(EX(1000),430)); A(80,LOD(W(loop(l186.translate((0,-tp)))),'rubber_grey'),em,ex=dxs(EX(1150),430))
eye=KT@Tr(-2.55,0,0); rg=pipe(ring_path(23.2,0,24),2.0,r=0,n=8,closed=True).translate((-11.6,0,0)); RT=np.eye(4); RT[:3,0]=t_[:3,1]; RT[:3,2]=t_[:3,2]; RT[:3,1]=np.cross(RT[:3,2],RT[:3,0]); RT[:3,3]=eye[:3,3]
A(82,F.P(82,bend=0),[m@KT for m in em],ex=dxs(EX(790,1630),430)); A(81,Part(rg,'steel_bright'),[m@RT@Ry(-9) for m in em],ex=dxs(EX(790,1600),430))
# ── окно с форточкой: рамка из двух дорожек (наружная — неподвижное стекло, внутренняя — сдвижное), нижнее стекло — прямо в уплотнителе
O0,O1,I0,I1,F0,F1=-6.05,3.55,-21.35,-7.55,-22.85,5.05; YB=-19.0; xa,xb=Xr-YB+.05,Xf+YB-.05; Zt=WZ1+YB; ZQ,dQ=ZF-3.8,15.0; xs,sz=Xc-8,-1.25
az=lambda x,d,D,z0,z1: on('zx',cyl(D,z1-z0,z0,n=14)).translate((x,0,-d)); ax_=lambda z,d,D,x0,x1: on('yz',cyl(D,x1-x0,x0,n=14)).translate((0,z,-d))
fin=lambda y0,y1: U2(q2(y0,y1,O1,F1),q2(y0,y1,I1,O0),q2(y0,y1,F0,I0))
fr=loop(U2(q2(YB,YB+1.5,F0,F1),fin(YB-17,YB+.1),q2(YB+1.4,-7.3,-3.7,1.2)-q2(YB+1.4,-8.5,-2.5,0)),bx(Xr-50,Xf+50,ZF,2700))      # ПА-003-01: шип в паз резины и две дорожки
fr=diff(union(fr-sl(bx(xa,xb,2000,ZF+16.2),-60,60),[sl(bx(x-.75,x+.75,ZF-12,ZF+.1),9.9,-F0) for x in(Xr-YB-.75,Xf+YB+.75)]),az(xs,-sz,4.3,Zt-3,Zt+5),az(xs,-sz,8,Zt+1.5,Zt+30),[ax_(ZQ,dQ,4.4,a,b) for a,b in((Xr,Xr+30),(Xf-30,Xf))])
s84=U2(q2(ZF,ZF+1.5,F0,F1),q2(ZF-15.5,ZF+.1,O1,F1),q2(ZF-15.5,ZF+.1,I1,O0),q2(ZF+1.4,ZF+15.5,O1,F1),q2(ZF+1.4,ZF+15.5,I1,O0),q2(ZF+1.4,ZF+15.5,F0,I0),circ2(7.6,(ZQ,-dQ),16)+q2(ZQ,ZF+.1,-dQ-1.5,-dQ+1.5))-circ2(3.86,(ZQ,-dQ),16)
Us,Gs=[profile(k_,tg=tg)[0].cs().simplify(.08) for k_ in('ПР-032','ПР-038')]; zg=-tp/2-tg/2; zs=(I0+I1)/2-tg/2            # П-образный и направляющий: y — от кромки стекла наружу, z 0…tg; положение двух стёкол по глубине
up_=lambda cs,z: cs.translate((z,0)); dn_=lambda cs,z: cs.mirror((1,0)).translate((z,0)); vs=lambda cs,x,z,s: CrossSection([[(z+b,x+s*a) for a,b in q] for q in cs.to_polygons()],FillRule.EvenOdd)
def brk(u): return diff(union(fb(Xc-1.6,Xc-.1,*((Zt-36,Zt-.1) if u else (ZF+1.6,ZF+42)),-3.4,5.4),fb(Xc-15,Xc-1.5,*((Zt-1.6,Zt-.1) if u else (ZF+1.6,ZF+3.1)),-3.4,5.4),az(xs,-sz,7.4,*((Zt-5,Zt-.2) if u else (ZF+1.7,ZF+6.5)))),az(xs,-sz,3.5,ZF,Zt+3),[ax_(z,1,4.1,Xc-5,Xc+5) for z in((Zt-30,Zt-21) if u else (ZF+24,ZF+34))])
z73=(ZF+15.8,Zt-17.2); v2=lambda x0,x1,z0,z1: q2(z0,z1,x0,x1); RV4=[ZF+24,ZF+34,Zt-30,Zt-21]; r4=[ax_(z,1,4.1,Xc-3,Xc+5) for z in RV4]
s73=U2(v2(Xc,Xc+1.5,I1,F1),v2(Xc+1.4,Xc+16,O1,F1),v2(Xc-12,Xc+16,I1,O0),v2(Xc-12,Xc-10.5,O0-.1,-2)); zgt=ZF-3.4; yo=YB-.05-3.2; yi=YB-1.1-2.5; hx,hz_=Xr+98,2394.0
V=dict(
 r107=(diff(loop(mz(hS()).translate((0,-tp))),az(xs,-sz,7.4,Zt+1.4,Zt+4.2)),'rubber',107,EX(1200,1250)), r80=(loop(mz(lS()).translate((0,-tp))),'rubber_grey',80,EX(1080,1250)),
 r104=(gls(CrossSection([inset(C,gg)])^bx(Xr,Xf,1600,zgt),zg),'glass',104,EX(960,1250)), r84=(fr,'alu',84,EX(620,2150)), r86=(loop(U2(q2(YB-1.05,YB-.05,I0+.1,I1-.1),q2(YB-13,YB-1,I0+.1,I0+1.1),q2(YB-13,YB-1,I1-1.1,I1-.1)),bx(Xr-50,Xf+50,ZF+16.4,2700)),'zinc_white',86,EX(700,2010)),
 r103=(diff(hb(s84,xa,xb),az(xs,-sz,4.3,ZF-1,ZF+3)),'alu',103,EX(960,1500)), r98=(hb(U2(q2(ZF+1.6,ZF+2.6,I0+.1,I1-.1),q2(ZF+2.5,ZF+14,I0+.1,I0+1.1),q2(ZF+2.5,ZF+14,I1-1.1,I1-.1)),xa+.1,xb-.1),'zinc_white',98,EX(700,1890)),
 r102a=(diff(hb(up_(Us,zgt).translate((0,zg)),xa+.1,xb-.1),az(xs,-sz,7.6,ZF-3.2,ZF+2)),'rubber',102,EX(960,1430)), r102b=(diff(hb(dn_(Us,ZF+4.8).translate((0,zg)),xa+.1,xb-.1),fb(Xc-15.2,Xc+1.6,ZF,ZF+60,-6,8)),'rubber',102,EX(960,1570)),
 r101=(fb(Xc+5.2,Xf+YB-3.6,ZF+4.95,ZF+6.95,-1.15,3.65),'rubber_grey',101,EX(880,1650,180)), r100=(gls(CrossSection([inset(C,-yo+.05)])^bx(Xc+4.85,Xf,ZF+7,2700),zg),'glass',100,EX(880,1760,180)), r99=(loop(Us.translate((yo,zg)),bx(Xc+1.55,Xf+50,ZF+16,2700)),'rubber',99,EX(800,1850,180)),
 r88=(diff(vb(vs(Us,Xc+4.75,zg,-1),*z73),[ax_(z,1,7,Xc+1,Xc+4.2) for z in RV4]),'rubber',88,EX(880,1770,60)), r89=(diff(vb(s73,*z73),r4),'alu',89,EX(900,1770,-20)),
 r94=(loop(Gs.translate((yi,zs)),bx(Xr-50,Xc+9,ZF+18,2700)),'rubber_grey',94,EX(800,1870,-280)), r97=(hb(dn_(Gs,ZF+5.15).translate((0,zs)),xa+.2,Xc+90),'rubber_grey',97,EX(900,1650,-280)), r93=(vb(vs(Gs,Xc+12.05,zs,1),ZF+16.6,WZ1+yi-11.3),'rubber_grey',93,EX(900,1770,-110)),
 r96=(diff(gls(CrossSection([inset(C,-yi+.05)])^bx(Xr,Xc+12,ZF+5.2,2700),zs),cyl(8,60,-50).translate((hx,hz_,0))),'glass',96,EX(880,1770,-280)),
 r95=(union(ext(slot2(46,20,90,(hx,hz_)),3.0,zs-3.1),ext(slot2(40,4.5,90,(hx,hz_)),13,zs-15.5)^on('yz',ext(poly2([(hz_-23,zs-3),(hz_+23,zs-3),(hz_+15,zs-15.5),(hz_-15,zs-15.5)],3),60,hx-30)),cyl(7.8,tg+.4,zs-.2).translate((hx,hz_,0)),cyl(17,2.3,zs+tg+.1,c=0,c2=.6).translate((hx,hz_,0))),'plastic_black',95,EX(780,1770,-280)),
 r90=(brk(1),'zinc',90,EX(900,1860,-20)), r91=(brk(0),'zinc',91,EX(900,1680,-20)))
for k_,(b,m,row_,e) in V.items():
    if k_=='r102b': A(row_,asm(*[('Уплотнитель, отрезок '+('передний' if q.bounding_box()[0]>Xc-20 else 'задний'),W(q),m,(40 if q.bounding_box()[0]>Xc-20 else -40,0,0)) for q in split(b)]),sm,ex=dxs(e,190)); continue
    b=W(b); A(row_,LOD(b,m) if b.num_tri()>700 else Part(b,m),sm,ex=dxs(e,190))
rr=F.P(92,grip=3.1); A(92,rr,[m@TX(Xc-1.6,z,1.0,-1) for m in sm for z in RV4],ex=dxs((-70,900,1770),190,4))
A(85,F.P(85),[m@t for m in sm for t in(TV(xs,Zt+1.5,-sz),)],ex=dxs(EX(620,2300),190)); A(85,F.P(85),[m@TV(xs,ZF,-sz,False) for m in sm],ex=dxs(EX(960,1380),190))
A(87,F.P(87),[m@TX(x,ZQ,dQ,s_) for m in sm for x,s_ in((Xf+YB+1.5,1),)],ex=dxs((90,960,1500),190)); A(87,F.P(87),[m@TX(Xr-YB-1.5,ZQ,dQ,-1) for m in sm],ex=dxs((-90,960,1500),190))
# ════════ сборки, посадочные места, заметки ════════
F.skip(1,'ASM',of=[19,20,21,22,23,24,25,26,27,37,39,41,42,45,47,48,49,50,52,53,54,55,56,57,59,61,62,63,67,68,69,70,71,72,74,75,77,105,106],note='каркас боковины без панелей')
for r_,o_ in((18,[19,20]),(36,[37,38]),(44,[45,46]),(58,[59,60]),(73,[74,75]),(76,[77,78])): F.skip(r_,'ASM',of=o_)
IN=lambda x,z,d: T(x,z,d)@Rx(180)                            # рамка, смотрящая в салон
F.port('повторитель',T(*RP),'боковой указатель поворота на панели 5: проход провода Ø22, саморезы по ±32 вдоль X (симметрично правому борту); +Z наружу',D=22,dx=32,d=5); F.port('повторитель болты',[T(RP[0]+q,RP[1]) for q in(-32,32)],'отверстия Ø5 в листе',d=5)
F.port('габарит боковой',[T(*q) for q in MK],'маркерные фонари левого борта (передний, у задней арки): проход провода Ø16, саморезы по ±48 вдоль X; третий фонарь борта стоит на угловой панели задка — порт рис. 72',D=16,dx=48,d=4.2)
F.port('люк бака',T((th[1]+th[2])/2,(th[3]+th[4])/2),'проём лючка бака в панели 8, кромка отбортована внутрь на 12; петли спереди, замок сзади (photo_rear_left.jpg)',w=th[2]-th[1],h=th[4]-th[3],r=th[5]); F.port('люк бака петли',[T(th[2]+1,(th[3]+th[4])/2+q,12) for q in(-45,45)],'передняя кромка проёма'); F.port('люк бака замок',T(th[1]-1,(th[3]+th[4])/2,12),'задняя кромка проёма')
F.port('люк боковины',T(HC,(HL[2]+HL[3])/2),'третий люк боковин (рис. 71) — слева, размер как у правых; глубина посадки крышки до ступени нижнего пояса 22',w=HL[1]-HL[0],h=HL[3]-HL[2],r=HL[4],depth=22)
F.port('люк боковины петля',[TV(HC+q,Z32[0],22,False) for q in(-230,230)],'низ среднего пояса, приварные гайки М6 внутри',d=6,P=1.0); F.port('люк боковины упор замка',[TV(HC+q,Z38+3.1,31) for q in(-28,28)],'кронштейн поз. 37 на нижнем поясе, гайки М6 под полкой',d=6,P=1.0)
for k_,o_ in(('люки','люк боковины'),('люки петля','люк боковины петля'),('люки упор замка','люк боковины упор замка')): F.ports[k_]=dict(F.ports[o_])      # те же имена, что на рис. 67
F.port('люки упор крышки',TX(P1-20,880,25,-1),'борт стойки поз. 35 у переднего края люка: отверстие Ø6,6 под винт М6 кронштейна упора; +Z — к люку (назад)',d=6)
WX=D1-LF; F.port('дверь водителя петли',[TX(WX,z,30,-1) for z,Q in HNG],'стенка передней стойки, к которой прилегает звено петли (нижняя приварена, верхняя на двух М8); +Z — к двери (назад)'); F.port('дверь водителя петли болты',[TX(WX,z+q,30,-1) for z,Q in HNG for q in Q],d=8,P=1.25)
F.port('дверь водителя ограничитель',TX(WX,LIM-38,30,-1),d=8,P=1.25); F.port('дверь водителя замок',[TX(D0+LD,STR[0]+q,29,1) for q in(-STR[1],STR[1])],'задняя стойка, ответная часть замка; +Z — к двери (вперёд)',d=6)
OX=np.linspace(-200,-4950,11); F.port('обивка',[IN(x,1634.5,41) for x in OX]+[IN(x,1159.5,41) for x in OX]+[IN(P5+45,z,41) for z in(1200,1320,1440,1560)],'кромки подоконного и среднего поясов и стык панелей у стойки X=−2572; +Z — в салон',d=4)
F.port('поручень',[IN(x,2560,41) for x in POSTS_L[1:4]]+[IN(D0+6,z,41) for z in(1450,1750)],'основания верхних стоек (верх) и стойка за дверью водителя; +Z — в салон',d=6)
F.port('сиденье уголок',[IN(x+q,Z32[1]+40,41) for x in SA for q in(-17,17)],'уголки поз. 31, приварные гайки М8',d=8,P=1.25); F.port('выпускные трубы',[frame(q,(0,1,0),(-1,0,0)) for q in TAIL],'концы двух выхлопных труб рис. 16 под юбкой (выреза в панели 8 нет); +Z наружу',D=57)
F.port('глушитель кронштейн',[IN(x,z,44.2) for x,z in HM],'кронштейн поз. 43 на нижнем поясе перед задней аркой: пластина 3 мм, отверстия Ø9 под ремни прямо над концами труб; +Z в салон (ремень с этой стороны, головка болта — в корыте пояса)',d=9,h=3); F.port('опора домкрата',[TV(x,ZB-12,33,False) for x in(-764,-2790,-4246)],D=38); F.port('консоль',[TX(x,835,20,s_) for x,s_ in((P1+20,1),(P3-20,-1),(P6+20,1))],'борта стоек у консолей рамы'); F.port('карниз',[T(x,2640,1) for x in(XF-50,(XF+XR)/2,XR+50)],'верх пояса боковины, стык с крышей')
F.notes+=['рис. 66: передний конец борта (X > 620) изогнут по обводу угла кузова (layout.py): панели, стойка поз. 86, верхний пояс, капельники и проём двери водителя сходятся с передком рис. 63 на X=815 без ступеньки; на уровне окон борт уходит там внутрь на 23…47 мм. Стенки стоек и отверстия под петли остались в плоскостях поперёк автобуса',
 'рис. 66: капельник над дверью у петельной стороны отступает от проёма на 14 мм — как на фотографии спереди, иначе угол открываемой двери задевал бы его', 'рис. 66: облицовка арок уточнена по прямому снимку арки (photo_rear_right_side): половина ширины 565, верх Z=1115',
 'рис. 66: окраска — по фотографиям настоящего автобуса: борт белый, голубые полосы на высотах STRIPE (layout.py) — две под окнами от передней кромки двери водителя до конца боковины, одна внизу по панелям и люкам; полоса — лицевые 0,5 мм листа, то есть краска, а не деталь. Облицовка арок с окантовкой и молдинги чёрные',
 'рис. 66: окна wL1 и wL4 — аварийные (глухие), wL2 и wL3 — со сдвижными форточками: на чертеже показано по одному окну каждого типа без привязки, расстановка принята симметрично правому борту (стр. 4)',
 'рис. 66: проём двери водителя X −80…778, верх Z=2468 (фото спереди-слева и сзади-слева): задний край двери — у самого окна wL1, как на чертеже панели поз. 1; между ними сдвоенная стойка поз. 59 и 60 (X −128…−56), снаружи закрыта передней панелью; капельник поз. 55 — над самым верхом двери. Низ проёма — S-линия по чертежу: спереди Z=1010, над аркой дуга R693',
 'рис. 66: лючок бака X −2560…−2250, Z 755…975 (layout.py, по фотографии левого борта); труба поз. 41 — под ним (Z 626…666), уголки поз. 42 — по его боковым кромкам',
 'рис. 66: выхлопные трубы выходят под юбкой перед задней аркой (фото), выреза в поясе и панели 8 нет; кронштейн поз. 43 — на нижнем поясе у стойки поз. 39 (X −3006…−2834), отверстия под ремни над концами труб X=−2970 и −2870, Z=530', 'рис. 66: отверстия Ø3,5…11 в стойках и поясах под крепёж обивки, пола, люков, сидений и поручней сверлятся по готовым рис. 60, 70, 71, 72, 74, 77, 79, 82, 84, 86, 87, 89 — после их перестановки рис. 66 запустить ещё раз', 'рис. 66: третий уголок поз. 31 стоит у X≈−285, как на чертеже, — сиденья рядом нет (кресло водителя выше), болтов к нему нет',
 'рис. 66: верх панелей Z=2617 под капельник, стык панелей 7 и 5/8/9 — под нижним молдингом Z=1146; молдинг-вставка разрезан на стыке профилей (иначе не поставить 8 наконечников)', 'рис. 66: толщина листа каркаса 1,5, панелей 1,0 — принято; прочие размеры сняты с чертежа по масштабу стоек']
F.view=[dict(dir='55,30',ex=1),dict(dir='55,30',ex=1,only='84,85,86,87,88,89,90,91,92,93,94,95,96,97,98,99,100,101,102,103,104,107',crop=(.73,.53,1,.96)),dict(dir='55,30',ex=1,only='79,80,81,82,83',crop=(.78,.07,1,.36))]
F.save()
