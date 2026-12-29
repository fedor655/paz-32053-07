"""Рис. 89 — капот двигателя: неподвижный каркас, съёмная и откидные панели, чехлы и шумоизоляция, застёжки, обдув бокового стекла; брызговики колёс.
Капот стоит ПОПЕРЁК машины: ровным концом к правому борту (дефростер правого окна, воздухоочиститель на правой арке), скруглённым — к водителю;
«задняя» панель 35 обращена в салон, «передние» 38 и 39 — к щитку. Узел построен в осях чертежа x′ (к правому борту), y′ (назад), z и ставится матрицей LM.
Профиль капота — кривая в плоскости x′z: ровный верх, сгиб, отвесный конец; s — длина вдоль неё, d — глубина от наружной грани стали внутрь (минус — в чехол)."""
import sys,os; sys.path.insert(0,os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from registry import *; from registry import load; import core; from rot import spring; from layout import *; from sheet import *; import sheet as SH
def ribs(sheet,Ts,L,D,h,z0,z1,t=1.2):
    """полые зиги: лист между z0 и z1 рамки, выпуклость наружу (+Z) на h"""
    f=lambda k,a,b,c: hull(ext(slot2(L-2*k,D-2*k),.05,a),ext(slot2(L-2*k-2*c,D-2*k-2*c),.05,b)); o=f(0,z1-.1,z1+h,3.2); i=f(1.3,z0-.1,z1+h-t,3.0); return diff(union([sheet]+[tf(o,T) for T in Ts]),[tf(i,T) for T in Ts])
F=Fig(89); V=lambda *a: np.array(a,float); _p2=core.poly2
def poly2(pts,r=0): return _p2([tuple(q) for q in np.asarray(fillet2([tuple(p) for p in pts],[float(q) for q in r]))[:,:2]],0) if isinstance(r,(list,tuple)) else _p2(pts,r)
UP=lambda x,y,z: Tr(x,y,z)
LM=np.array([[0,-1,0,343.],[-1,0,0,-235.],[0,0,1,0],[0,0,0,1]],float); LI=np.linalg.inv(LM); SM=np.diag([1.,-1.,1.,1.])      # оси чертежа → машина (с отражением: оно запекается в детали)
class Loc:
    """добавление деталей в осях чертежа: отражённая деталь + поворот; стандартный крепёж не отражается (резьба остаётся правой)"""
    def __init__(s): s.c={}
    def __call__(s,row,part,at=None,ex=(0,0,0)):
        if at is None: at=[np.eye(4)]
        elif np.shape(at)==(4,4): at=[at]
        if part.info.get('kind') in('bolt','screw','nut','washer','rivet','spring'): p=part
        else:
            if id(part) not in s.c: s.c[id(part)]=(part.mirror('y'),part)
            p=s.c[id(part)][0]
        exs=[ex]*len(at) if np.ndim(ex)==1 else list(ex); F.add(row,p,[LM@np.asarray(t,float)@SM for t in at],ex=[tuple(LM[:3,:3]@np.asarray(e,float)) for e in exs])
A_=Loc(); LP=lambda T: LM@T@SM                                                                       # LP — рамка порта в машину
# ═════════ 1. уровни ═════════
ZS=1624.0; TC=10.0; ZT=ZS+TC; TS=1.2; LOW=10.0; BASE=22.5; TB=1.5; IND=23.4; FLG=15.0           # верх стали панелей, чехол, лист; ступень рельса под уплотнитель, основание каркаса, низ утеплителя, низ борта панели
XF,X33,XH=919.0,290.0,-235.0; YL0,YL1=130.0,180.0; YR0,YR1=-283.0,-333.0; YV=323.0                  # перед каркаса (Y=-1154), середина профиля 33, ось петли Б–Б; рельсы (внутренняя и наружная стенки); наружная грань вертикальной панели 35 (X=20)
YP0,YP1=-301.0,148.0; YF0,YF1=-276.9,123.9; YM=(YP0+YP1)/2; DECK=1085.4; ZX=1160.0; ZPB=ZX+11.0; ZM=1090.6            # края подвижных панелей, их борта, середина; верх панелей 24 и 32 рис. 60, верх поперечины, низ панели, верх коврика полика
FLOOR=955.0                                                                                        # низ панелей у педалей: на 16 ниже настила 971, край настила — Y=246
# ═════════ 2. профиль ═════════
k1=k2=math.tan(math.radians(14.)); ZK,RB=1200.0,95.0; XC=-463.2+(ZS-ZPB)*k1                                 # уклон скруглённого конца 14°
t1=V(-k1,-1)/math.hypot(k1,1); t2=V(-k2,-1)/math.hypot(k2,1); C0=V(XC,ZS); th=math.acos(-t1[0]); tl=RB*math.tan(th/2); XT=XC+tl
_P=[V(XF+60,ZS)]; _N=[V(0,1)]
for a in np.linspace(0,th,11): _P.append(V(XT-RB*math.sin(a),ZS-RB*(1-math.cos(a)))); _N.append(V(-math.sin(a),math.cos(a)))
KK=C0+t1*((ZS-ZK)/-t1[1]); n2=V(t2[1],-t2[0]); m=(_N[-1]+n2)/(1+_N[-1]@n2); _P+=[KK,KK+t2*((ZK-940)/-t2[1])]; _N+=[m,n2]
_P=np.array(_P); _N=np.array(_N); _S=np.r_[0,np.cumsum(np.linalg.norm(np.diff(_P,axis=0),axis=1))]
def at(s,d=0.0): return np.array([np.interp(s,_S,_P[:,k])-d*np.interp(s,_S,_N[:,k]) for k in(0,1)])
def nrm(s): n=np.array([np.interp(s,_S,_N[:,k]) for k in(0,1)]); return n/np.linalg.norm(n)
sx=lambda x: XF+60-float(x)                                                                         # s по X на ровной части
sz=lambda z,d=0.0: float(np.interp(-z,-(_P[:,1]-d*_N[:,1]),_S))                                      # s по Z на наклонной части
def sts(a,b): return np.r_[a,_S[(_S>a+.5)&(_S<b-.5)],b]
def ring(rings):
    s=core.loft(np.array(rings)); return s if s.volume()>0 else core.loft(np.array([r[::-1] for r in rings]))
def along(sec,a,b,mod=None):
    """сечение [(y,d)…] вдоль профиля от s=a до s=b; mod(s) → (s', множитель d для верха) — скругление торцов"""
    S=sts(a,b); q=np.asarray(sec,float); R=[]
    if mod: S=np.unique(np.r_[a,a+1.2,a+4.5,S[(S>a+5)&(S<b-5)],b-4.5,b-1.2,b])
    for s in S:
        e=min(s-a,b-s); f=np.interp(e,[0,1.2,4.5],[.55,.85,1.]) if mod else 1.; R.append([(*(lambda p:(p[0],y,p[1]))(at(s,d*f if d<0 else d)),) for y,d in q])
    return ring(R)
def band(y0,y1,d0,d1,a,b): return along([(y0,d0),(y1,d0),(y1,d1),(y0,d1)],a,b)
def along0(p0,p1): T,L=core.along(p0,p1); return T,L
def bx(x0,x1,y0,y1,z0,z1): return box(abs(x1-x0),abs(y1-y0),abs(z1-z0),at=(min(x0,x1),min(y0,y1),min(z0,z1)),a='lll')
def fr(s,y,d=0.0,inward=False):
    """рамка на профиле: +Z наружу (или внутрь), +Y — вдоль Y машины"""
    p=at(s,d); n=nrm(s)*(-1 if inward else 1); return frame((p[0],y,p[1]),(n[0],0,n[1]),np.cross((0,1,0),(n[0],0,n[1])))
def XZ(pts,y0,y1,r=0): return on('xz',ext(poly2(pts,r) if not isinstance(pts,CrossSection) else pts,abs(y1-y0),-max(y0,y1)))
def YZ(cs,x0,x1): return on('yz',ext(cs,abs(x1-x0),min(x0,x1)))
def XZs(P,t,r,y0,y1): return XZ(strip2(P,t,r),y0,y1)
def YZs(P,t,r,x0,x1): return YZ(strip2(P,t,r),x0,x1)
def cylat(T,D,h,z=0.0): return tf(cyl(D,h,z),T)
def weldnut(T,d=6,out=False): return tf(fast.nut(d,kind='weld' if False else 'hex').bodies[0][0],T)
S0,SE,SEF=sx(XF),sz(DECK+1.0),sz(FLOOR+1.0)                                                                           # перед, низ зада
# ═════════ 3. соседи: тела, задевающие объём ═════════
_ld={}
def near(figs,b,rows=None,loc=True):
    """готовые тела рисунков figs внутри коробки b=(x0,x1,y0,y1,z0,z1); loc — в осях чертежа"""
    o=[]; b=np.array(b,float)
    for n in figs:
        if not os.path.exists(os.path.join(HERE,'out',f'fig{n:02d}.pkl')): continue
        if n not in _ld: _ld[n]=load(n)
        D=_ld[n]
        for u,i,T,e in D['inst']:
            if rows and int(u.split('.')[1]) not in rows: continue
            p=D['parts'][i]
            if '_bb' not in p: v=np.vstack([q[0] for q in p['bodies']]); a,c=v.min(0),v.max(0); p['_bb']=np.array([[x,y,z] for x in(a[0],c[0]) for y in(a[1],c[1]) for z in(a[2],c[2])])
            T=(LI@np.asarray(T,float)) if loc else np.asarray(T,float); q=p['_bb']@T[:3,:3].T+T[:3,3]; a,c=q.min(0),q.max(0)
            if a[0]>b[1] or c[0]<b[0] or a[1]>b[3] or c[1]<b[2] or a[2]>b[5] or c[2]<b[4]: continue
            if '_m' not in p: from manifold3d import Mesh; p['_m']=[Manifold(Mesh(vv,ff)) for vv,ff,_ in p['bodies']]
            o+=[w.transform(T[:3,:4]) for w in p['_m']]
    return o
import os; from registry import HERE
NB=(2,3,6,9,10,11,12,13,14,16,17,18,19,20,26,45,52)
def pockets(b,figs=NB,g=5.0,r=6.0,ax=1,loc=True,cap=False):
    """вырезы под соседние детали: прямоугольники с запасом g вокруг того, что заходит в коробку b; сквозные по оси ax"""
    B=bx(*[b[0]-g,b[1]+g,b[2]-g,b[3]+g,b[4]-g,b[5]+g]); R=[]
    for m in near(figs,b,loc=loc):
        c=m^B
        if c.is_empty() or c.volume()<1: continue
        for q in c.decompose(): w=np.array(q.bounding_box()); w[:3]-=g; w[3:]+=g; R.append(w)
    ch=True                                                                                             # сливаем перекрывающиеся
    while ch:
        ch=False
        for i in range(len(R)):
            for j in range(i+1,len(R)):
                if all(R[i][k]<R[j][k+3]+6 and R[j][k]<R[i][k+3]+6 for k in range(3) if cap or k!=ax): R[i]=np.r_[np.minimum(R[i][:3],R[j][:3]),np.maximum(R[i][3:],R[j][3:])]; R.pop(j); ch=True; break
            if ch: break
    for w in R:
        if not cap: w[ax]=b[2*ax]-20; w[ax+3]=b[2*ax+1]+20
    return [bx(w[0],w[3],w[1],w[4],w[2],w[5]) for w in R]
def shellcut(body,shell,figs=NB,g=6.0):
    """местные выборки в утеплителе: коробки с запасом g вокруг всего, что заходит в оболочку shell (тело с зазором)"""
    b=shell.bounding_box(); R=[]
    for m in near(figs,(b[0],b[3],b[1],b[4],b[2],b[5])):
        c=m^shell
        for d in ([] if c.is_empty() else c.decompose()):
            w=np.array(d.bounding_box())
            if d.volume()>1: R.append(bx(w[0]-g,w[3]+g,w[1]-g,w[4]+g,w[2]-g,w[5]+g))
    return diff(body,R) if R else body
# ═════════ 4. каркас неподвижного капота 37 ═════════
EB,EP,E38,E39,E36=(0,0,0),(120,40,980),(60,-520,-60),(420,-560,120),(-700,1080,20)
a0=S0; b0=bf=sz(ZX-1.2); t=TB; O=[];I_=[]; O2=[]
CR0,CR1=871.0,921.0
O+=[band(YL0,YL1,LOW,BASE+TB,a0,b0),band(YR1,YR0,LOW,BASE+TB,a0,bf),bx(CR0,CR1,YR1,YL1,ZS-BASE-TB,ZS-LOW)]
I_+=[band(YL0+t,YL1-t,LOW+t,BASE,a0+t,b0+5),band(YR1+t,YR0-t,LOW+t,BASE,a0+t,bf+5),bx(CR0+t,CR1-t,YR1+t,YL1-t,ZS-BASE,ZS-LOW-t)]
O2+=[band(YL0-12,YL1+t,BASE,BASE+TB,a0,sz(ZX)),band(YR1,YR0+12,BASE,BASE+TB,a0,sz(ZX)),bx(CR0-12,CR1,YR1,YL1,ZS-BASE-TB,ZS-BASE)]                               # полки-основания под уплотнители
O2+=[band(171.5,173,1.3,LOW+.2,a0,b0),band(171.5,YL1,1.3,2.8,a0,b0),band(YL1-t,YL1,1.3,LOW+.2,a0,b0)]
O2+=[band(YR1+7,YR1+8.5,1.3,LOW+.2,a0,sz(ZX)),band(YR1,YR1+8.5,1.3,2.8,a0,sz(ZX)),band(YR1,YR1+t,1.3,LOW+.2,a0,sz(ZX))]                                                         # ступень под горизонтальную полку панели 35
XW=float(at(sz(ZX-19))[0])-5.0; YB0,YB1=YR1+.1,320.4                                                       # нижняя поперечина: стенка к водителю, верхняя полка под уплотнитель; к полу — юбка с вырезом над чехлом рычага
CX=[(XW+1,ZX-36),(XW+1,ZX-1),(XW+40,ZX-1),(XW+40,ZX-14)]; O2.append(XZs(CX,2,[0,3,3,0],YB0,YB1))
yl=lambda X: 343.-X                                                                                    # X машины → y′
YK0=yl(438.)                                                                                            # до X=433 поперечина стоит на коврике полика, дальше вперёд закрывает уступ до пола у педалей
SKT=[bx(XW,XW+2,YK0,YB1,ZM,ZX-34),bx(XW,XW+22,YK0,YB1,ZM,ZM+2),bx(XW,XW+2,YB0,YK0+.1,FLOOR,ZX-34),bx(XW,XW+14,YK0-.1,YK0+1.9,FLOOR,ZM+2)]
O2+=SKT+[bx(XW,XW+41,YB1-2,YB1,ZX-34,ZX-1)]
STUD=[(X33+75.,YR0+24.),(X33+75.,YL0-37.),(838.,YR0+24.),(838.,YL0-37.)]
for x,y in STUD: x1=(446.,x+13) if x<600 else (x-13,CR0-10); O2.append(bx(x1[0] if x<600 else x1[0],x1[1],y-14,y+14,ZS-BASE-TB,ZS-BASE)) if x>600 else None      # ушки каркаса под шпильки съёмной панели (передние); задние — на профиле 33
O2+=[bx(X33-22,X33+22,100,120,ZS-BASE-TB,ZS-BASE),bx(X33-22,X33+22,YR0+10,YR0+30,ZS-BASE-TB,ZS-BASE)]
SC34=[(X33+dx,y) for y in(112.,YR0+18.) for dx in(-12.,12.)]
# ушки с отверстиями на рельсах (по чертежу): справа две лапы вниз под панель 39, внутри — опорные уголки шлангов
LUG=[(640.,YR1),(-20.,YR1),(540.,YL1)]
for x,y in LUG: s_=-1 if y<0 else 1; y0,y1=sorted((y-s_*1.5,y-s_*4)); O2.append(diff(XZ([(x-16,ZS-BASE),(x+16,ZS-BASE),(x+16,ZS-52),(x+9,ZS-60),(x-9,ZS-60),(x-16,ZS-52)],y0,y1),cylat(frame((x,y,ZS-50),(0,1,0)),9,40,-20)))
RL=[band(YL0-1.0,YL0-.02,LOW+3,BASE,sz(1270),sz(ZX+4)),band(YR0+.02,YR0+1.0,LOW+3,BASE,sz(1270),sz(ZX+4))]                                               # накладные усилители низа рельсов
c37=union(diff(union(O),union(I_)),O2)
XE,YE=XW+2.0,-500.                                                                                      # поперечина выступает за передний рельс, за панель 38, как на чертеже
BAR=union(bx(XE,XE+2,YE,yl(706.),ZX-36,ZX-1),bx(XE,XE+36,YE,YB0+.5,ZX-3,ZX-1),bx(XE+34,XE+36,YE,YB0+.5,ZX-12,ZX-1),bx(XE,XE+36,YE,YE+2,ZX-24,ZX-1)); BARC=bx(XE-.1,XE+36.6,YE-.6,YB0-.1,ZX-36.6,ZX-.4)
c37=union(c37,BAR)
def gutter(y0,y1,z1,x1):
    """отбортовка к правому борту: от края капота вниз, полкой под буфер 67.083 и до пояса 67.082 (зазор 1…2 мм), кромка загнута вниз"""
    return union(bx(CR1-1.5,CR1,y0,y1,1574,z1),bx(CR1-1.5,x1,y0,y1,1574,1575.5),bx(x1-1.5,x1,y0,y1,1564.6,1575.5))
c37=union(c37,gutter(YR1,YL1,ZS-BASE,955.1))      # раньше между каркасом и бортом была щель 32 мм: сквозь неё и жалюзи бокового люка видно улицу
H17=[frame((XW-0.,YM+q0+q,ZX-17.),(-1,0,0)) for q0 in(-165.,165.) for q in(-15,15)]; c37=diff(c37,[cylat(T,6.5,8,-4) for T in H17])
c37=diff(c37,[cylat(Tr(x,y,ZS-BASE),6.4,20,-10) for x,y in SC34],[cylat(Tr(x,y,ZS-BASE),8,20,-10) for x,y in STUD])
NUT6=fast.nut(6,kind='hex').bodies[0][0]-cyl(5.7,20,-5)
N37=[tf(NUT6,T@Tr(0,0,-2.02)@Rx(180)) for T in H17]+[tf(NUT6,Tr(x,y,ZS-BASE-TB-5.02)) for x,y in SC34]
# ═════════ 5. профиль 33 с петлёй 42 ═════════
yb0,yb1=YR0+.4,YL0-.4; ye0,ye1=YR0+26.,104.; N33=[]
c33=union(bx(X33-39.5,X33+39.5,yb0,yb1,ZS-BASE+.05,ZS-BASE+1.55),bx(X33-22,X33-20.5,ye0,ye1,ZS-BASE+1,ZS-LOW),bx(X33+20.5,X33+22,ye0,ye1,ZS-BASE+1,ZS-LOW),bx(X33-22,X33+22,ye0,ye1,ZS-LOW-1.5,ZS-LOW))
c33=union(c33,[bx(X33+39,x+14,y-14,y+14,ZS-BASE+.05,ZS-BASE+1.55) for x,y in STUD if x<600])
KA,KB=YR0+33.,100.; S9A=[(X33+14.,y) for y in(-190.,40.)]; S9B=[-216.,70.]                                                 # винты петли к профилю 33 и к борту средней панели
c33=diff(c33,[cylat(Tr(x,y,ZS),6.6,60,-40) for x,y in SC34],[cylat(Tr(x,y,ZS),8,60,-40) for x,y in STUD],[cylat(Tr(x,y,ZS-LOW),9.6,9,-8) for x,y in S9A],[cylat(Tr(x,y,ZS-BASE),8,8,-4) for x,y in S9A])
N33=[tf(NUT6,Tr(x,y,ZS-LOW-1.55-5)) for x,y in S9A]
ZKN=ZT+.9; RK=3.6; nk=13; yq=np.linspace(KA,KB,nk+1); kn=[];ax_=[]
KNA,KNB=[],[]
for i in range(nk): (KNA if i%2 else KNB).append((yq[i]+.2,yq[i+1]-.2))
tubeY=lambda x,z,D,di,y0,y1: tf(tube(D,di,y1-y0),frame((x,y0,z),(0,1,0)))
def leaf42(side,L,z):
    """лист петли: side=+1 на профиль 33, −1 — к средней панели, с отгибом вниз на её борт"""
    zz=z; b=[tubeY(X33,ZKN,2*RK,4.2,*q) for q in L]; b+=[bx(X33+side*(RK-1.2),X33+side*RK,q[0],q[1],zz,ZKN) for q in L]
    if side>0: b.append(bx(X33+RK-1.2,X33+21,KA,KB,zz,zz+1.2))
    else: b+=[bx(X33-RK+1.2,X33-32.65,KA,KB,zz,zz+1.2),bx(X33-32.65,X33-31.45,KA,KB,ZS-FLG+.4,zz+1.2)]+[bx(X33-32.65,X33-31.45,y-6.5,y+6.5,ZS-20.5,zz) for y in S9B]
    return union(b)
lA=leaf42(1,KNA,ZS-LOW+.05); lB=leaf42(-1,KNB,ZS-LOW+.05)
lA=drill(lA,[Tr(x,y,ZS-LOW+1.3) for x,y in S9A],6.6,4,cs=12.2); lB=diff(lB,[cylat(frame((X33-32,y,ZS-14.5),(1,0,0)),6.6,10,-5) for y in S9B])
c42=asm(('Карта к профилю',lA,'zinc',(60,0,0)),('Карта к средней панели',lB,'zinc',(-60,0,0)),('Ось',tf(union(cyl(4,KB-KA+4),cyl(6,1.2,-1.2),cyl(6,1.2,KB-KA+4)),frame((X33,KA-2,ZKN),(0,1,0))),'steel',(0,KB-KA+40,0)))
# ═════════ 6. стальные панели ═════════
def edge_ring(x0,x1,d1=FLG,yy=(YF0,YF1),sides='frlb'):
    """борт панели вниз по прямоугольнику на ровной части: x1 — передний, x0 — задний"""
    o=[]; z0,z1=ZS-d1,ZS-.6; y0,y1=yy[0]-TS,yy[1]+TS
    if 'l' in sides: o.append(bx(x0,x1,y1-TS,y1,z0,z1))
    if 'r' in sides: o.append(bx(x0,x1,y0,y0+TS,z0,z1))
    if 'f' in sides: o.append(bx(x1-TS,x1,y0,y1,z0,z1))
    if 'b' in sides: o.append(bx(x0,x0+TS,y0,y1,z0,z1))
    return o
X1A,X1B=X33+11,894.0; XF1A,XF1B=X33+34,866.2                                                              # съёмная панель 1 (край) и её борт
XD,YD=759.,-222.; XL,YLK=567.,-223.; LL,LW=190.,90.                                                     # дефростер; лючок
ov=lambda k=0.0: slot2(LL+2*k,LW+2*k,0,(XL,YLK))
p1=diff(union(bx(X1A,X1B,YP0,YP1,ZS-TS,ZS),edge_ring(XF1A,XF1B)),ext(ov(),20,ZS-10),cylat(Tr(XD,YD,ZS),88,20,-10))
studs=[tf(union(cyl(16,2,-3.21),fast.rod(6,1.,31).translate((0,0,-33)),cyl(6,6,-7)),Tr(x,y,ZS)) for x,y in STUD]
ins1=diff(ext(rect2(XF1B-XF1A-15.4,YF1-YF0-16.4,6,((XF1A+XF1B)/2,YM)),IND-TS-.1,ZS-IND),ext(ov(16),60,ZS-40),cylat(Tr(XL,YLK,ZS),128,60,-40),cylat(Tr(XD,YD,ZS),112,60,-40),[cylat(Tr(x,y,ZS),17,60,-40) for x,y in STUD],[bx(min(x,(XF1A if x<600 else x))-(20 if x<600 else 17),x+17 if x<600 else XF1B+5,y-18,y+18,ZS-IND-1,ZS-BASE+3.6) for x,y in STUD])
XM0,XM1=XH-7.,X33-11; XFM0,XFM1=XH+11.,X33-32.8                                                            # средняя панель
YK=np.linspace(YR0+3,YL0-3,14); KM=[(YK[i]+.3,YK[i+1]-.3) for i in range(13) if i%2==0]; KW=[(YK[i]+.3,YK[i+1]-.3) for i in range(13) if i%2]                      # звенья петли Б–Б: средней и нижней панелей
DAX=TS+6.7-.15; tubeH=lambda D,di,q: tubeY(XH,ZS-DAX,D,di,*q)
p5=union([bx(XM0,XM1,YP0,YP1,ZS-TS,ZS)]+[bx(XFM1-TS,XFM1,y-6.5,y+6.5,ZS-20.5,ZS-FLG+1) for y in S9B]+edge_ring(XFM0,XFM1,sides='frl')+[bx(XFM0,XFM0+TS,YF0-TS,YF1+TS,ZS-IND,ZS-.6)]+[tubeH(13.4,8.4,q) for q in KM])
p5=diff(p5,[cylat(frame((XFM1,y,ZS-14.5),(1,0,0)),6.6,10,-5) for y in S9B],[bx(XM0-1,XH+7.6,q[0]-.3,q[1]+.3,ZS-TS-.3,ZS+1) for q in KW])      # выемки против звеньев нижней панели: она поворачивается вокруг оси 7
N5=[tf(NUT6,frame((XFM1-TS-.02,y,ZS-14.5),(-1,0,0))) for y in S9B]
SLO=sz(ZPB); S40=sz(ZPB+90.); SQ=sx(XH-11.)                                                                 # низ нижней панели, верх облицовки 40, верхний край нижней панели
p6=union([band(YP0,YP1,0,TS,SQ,SLO),band(YF1,YF1+TS,.6,FLG,sx(XH-29.),SLO),band(YF0-TS,YF0,.6,FLG,sx(XH-29.),SLO),band(YF0-TS,YF1+TS,TS-.1,IND,sx(XH-27.),sx(XH-28.2)),band(YF0-TS,YF1+TS,.6,FLG,SLO-TS,SLO)])
p6=union([p6]+[tubeH(10.7,8.4,q) for q in KW]+[bx(XH-20,XH,q[0],q[1],ZS-2.45,ZS-1.3)-cylat(frame((XH,q[0]-1,ZS-DAX),(0,1,0)),8.4,60) for q in KW]+[bx(XH-20,XH-13,q[0],q[1],ZS-2.4,ZS-.6) for q in KW])
rod7=tf(rev([(0,0),(3.4,0),(4,.7),(4,YL0-YR0-8.7),(3.4,YL0-YR0-8),(0,YL0-YR0-8)],20),frame((XH,YR0+4,ZS-DAX),(0,1,0)))
S30=[(XH-18.5,(a+b)/2) for a,b in KM]; S30=[S30[i] for i in(0,1,2,4,5,6)]                                    # винты М4 пластины 31 — между звеньями нижней панели
p6=diff(p6,[cylat(Tr(x,y,ZS),4.4,12,-6) for x,y in S30])
# облицовка 40 с гнёздами 5 и ручкой 10
yS=(YM-165.,YM+165.); YH=YM-10.; yH=(YH-82.,YH+82.); s5=sz(ZPB+33); s10=sz(ZPB+67)
W40=[(YP0+3,-.1),(YP1-3,-.1),(YP1-3,-1.3),(YP0+3,-1.3)]
hem=along([(YP0+3,-.1),(YP1-3,-.1),(YP1-3,-3.4),(YP1-4.5,-4.6),(YP0+4.5,-4.6),(YP0+3,-3.4)],S40-9,S40)
p40=union(along(W40,S40-1,SLO+3),hem,along([(YP0+3,-.1),(YP1-3,-.1),(YP1-3,-1.3),(YP0+3,-1.3)],SLO,SLO+3))
S28_40=[(sz(z),y) for z in(ZPB+79,ZPB+45,ZPB+12) for y in(YP0+36,YP1-36)]+[(sz(ZPB+11),YM-85),(sz(ZPB+11),YM+28)]
S6=[(s5,y+q) for y in yS for q in(-19.,19.)]; H9=[(s10+q,y) for y in yH for q in(-6.5,6.5)]
H9=[(s10,y+q) for y in yH for q in(-9.,9.)]
p40=diff(p40,[cylat(fr(s,y),6.6,12,-4) for s,y in S6+H9],[cylat(fr(s,y),4.4,12,-4) for s,y in S28_40])
p6=diff(p6,[cylat(fr(s,y),6.6,12,-6) for s,y in S6+H9],[cylat(fr(s,y),3.3,12,-6) for s,y in S28_40])
N6=[tf(NUT6,fr(s,y,TS+.02,True)) for s,y in S6+H9]
# ═════════ 7. утеплитель 26, уголки 8–10, пластины 27, уплотнитель 32 ═════════
i26a=ext(rect2(XFM1-XFM0-15,YF1-YF0-16.4,4,((XFM0+XFM1)/2-3,YM)),IND-TS-.1,ZS-IND)
i26a=diff(i26a,[bx(XFM1-16,XFM1,y-9,y+9,ZS-24,ZS-4) for y in S9B])
SI0,SI1=sx(XH-32.),SLO-5
i26b=diff(band(YF0+8.2,YF1-8.2,TS+.1,IND,SI0,SI1),[cylat(fr(s,y),16,20,-14.5) for s,y in S6+H9])
i26b=shellcut(i26b,band(YF0,YF1,TS,IND+11,SI0,SI1))

def ang(a,b,side,rows,w=24.):
    """уголок крепления чехла: вертикальная полка у борта панели, горизонтальная держит край утеплителя снизу"""
    y=YF1-.05 if side>0 else YF0+.05; g=lambda k:y-side*k; q=[(g(0),3),(g(0),14.2),(g(6.8),14.2),(g(6.8),IND+1.25),(g(w),IND+1.25),(g(w),IND+.05),(g(8.0),IND+.05),(g(8.0),13.),(g(1.2),13.),(g(1.2),3)]
    return diff(along(q,a,b),[cylat(fr(s,g(16.5),IND),4.6,8,-4) for s in rows])
AY=lambda sd:(YF1-16.55 if sd>0 else YF0+16.55)
def free(z0s,side):
    """места винтов уголка на отвесной части, где изнутри ничего не стоит близко"""
    o=[]; y=AY(side)
    for z0 in z0s:
        for dz in(0,12,-12,24,-24,36,-36,48):
            z=z0+dz; p=at(sz(z),IND+4)
            if 1200<z<1520 and all(abs(z-w)>24 for w in o) and not near(NB,(p[0]-6,p[0]+8,y-7,y+7,z-7,z+7)): o.append(z); break
        else: o.append(z0)
    return [sz(z) for z in o]
AM=[sx(XH+35.),sx(25.),sx(X33-58.)]; AL={sd:free((1500.,1370.,1230.),sd) for sd in(1,-1)}
c8l,c8r=ang(sx(XFM1-6),sx(XFM0+4),1,AM),ang(sx(XFM1-6),sx(XFM0+4),-1,AM); c9,c10=[ang(sz(1530.),sz(ZPB+13),sd,AL[sd]) for sd in(-1,1)]
YV7=np.linspace(YM-172,YM+172,7); sA=sx(XFM0+12.); sB=SI0+9.
for i in range(7):
    for dy in(0,10,-10,20,-20,28,-28):
        y=YV7[i]+dy
        if all(not near(NB,(at(q,IND+4)[0]-6,at(q,IND+4)[0]+6,y-6,y+6,ZS-IND-5.4,ZS-IND-1.5)) for q in(sA,sB)): YV7[i]=y; break
pl27=Part(diff(box(15,374,1.5,at=(0,0,0),a='ccl'),[cylat(Tr(0,y-YM,0),4.4,8,-4) for y in YV7]),'steel_dark')
DB=.65; T27=[fr(sA,YM,IND+1.6,True),fr(sB,YM,IND+1.6+DB,True)]                                       # у сгиба пластина лежит на гребне: на DB глубже
mb=[at(sA-6.5,IND+.8),at(sA+8.4,IND+.8)]+[at(s,IND+.8+u) for s,u in zip(np.linspace(sx(XFM0-3),SI0-2,15),12*np.sin(np.linspace(0,np.pi,15))**1.5)]+[at(sB-8.4,IND+.8),at(sB+7,IND+.8)]
DR28=[cylat(fr(s,y),4.2,40,-30) for s in(sA,sB) for y in YV7]+[cylat(fr(s,AY(sd)),4.2,40,-30) for sd in(1,-1) for s in AM+AL[sd]]; i26a,i26b=diff(i26a,DR28),diff(i26b,DR28,[cylat(fr(s,y),4.2,40,-30) for s,y in S28_40])
c32=diff(XZs([tuple(p) for p in mb],1.5,0,YF0+26,YF1-26),[cylat(fr(s,y,IND),4.6,10,-5) for s in(sA,sB) for y in YV7])
# ═════════ 8. чехлы 23 и 22 ═════════
def cover(a,b,y0,y1,T=TC,nq=6,pitch=75.):
    """чехол: винилискожа поверх поролона, кромки скруглены; прострочен квадратами (фото открытого капота)"""
    q=lambda e:[(y0+e,-.05-e*0),(y1-e,-.05-e*0),(y1-e,-(T-4)),(y1-1.2-e*.7,-(T-1.2)+e*.5),(y1-4.5-e*.4,-T+e),(y0+4.5+e*.4,-T+e),(y0+1.2+e*.7,-(T-1.2)+e*.5),(y0+e,-(T-4))]
    o=along(q(0),a,b,True); i=along(q(1.3),a+1.3,b-1.3,True); g=[]; G=lambda c:[(c-1.6,-T-.3),(c+1.6,-T-.3),(c,-T+.95)]
    for c in np.linspace(y0,y1,nq+1)[1:-1]: g.append(along(G(c),a+7,b-7))
    n=max(2,round((b-a)/pitch))
    for u in np.linspace(a,b,n+1)[1:-1]: g.append(tf(on('xz',ext(poly2([(-1.6,.3),(1.6,.3),(0,-.95)]),y1-y0-14)),fr(u,y0+7,-T)@Tr(0,y1-y0-14,0)))
    return diff(o,i,g),i
v1,f1=cover(sx(X1B-2),sx(X1A+2),YP0+2,YP1-2)
cut1=[ext(ov(12),40,ZS-5),cylat(Tr(XD,YD,ZS),92,40,-5)]; lin=[ext(ov(12.0)-ov(10.9),TC-.6,ZS+.05),tf(tube(92,89.8,TC-.6,.05),Tr(XD,YD,ZS))]
v1,f1=union(diff(v1,cut1),lin),diff(f1,cut1); c23=asm(('Чехол',v1,'vinyl',(0,0,60)),('Поролон',f1,'foam'))
v2,f2=cover(sx(XM1-2),sx(XM0+1.5),YP0+2,YP1-2); v3,f3=cover(sx(XH-26.5),S40-9.5,YP0+2,YP1-2)
lipv=band(YP0+2,YP1-2,-.95,-.05,sx(XH-12.2),sx(XH-28.)); lipv=diff(lipv,[cylat(Tr(x,y,ZS),4.6,12,-6) for x,y in S30]); fl22=XZs([(XM0+8,ZT-.55),(XH-24.4,ZT-.55),(XH-24.4,ZS+6.2),(XH-12,ZS+6.2),(XM0+1.6,ZS+1.6)],1.1,[0,1.4,1.4,6,0],YP0+2.2,YP1-2.2)      # клапан чехла средней панели: накрывает петлю и винты пластины 31 (сечение Б–Б)
c22=asm(('Чехол средней панели',v2+fl22,'vinyl',(0,0,60)),('Поролон средней панели',f2,'foam'),('Чехол нижней панели',v3+lipv,'vinyl',(-80,0,40)),('Поролон нижней панели',f3,'foam',(-25,0,0)))
c31=diff(bx(XH-25.3,XH-12.4,YP0+6,YP1-6,ZS+1.0,ZS+2.2),[cylat(Tr(x,y,ZS),4.6,12,-6) for x,y in S30])
# ═════════ 9. уплотнители ═════════
def lip(L,D=7.8,c=-4.75):
    """ПР-083 на край панели: приклеенная полка и трубчатая губка; вдоль +X, край панели y=0, наружу +y, z вниз от низа листа"""
    return Part(on('yz',ext(lip2(D,c),L)),'rubber')
def lip2(D=7.8,c=-4.75): return rect2(15,2.0,.6,(-8.2,-1.05))+(circ2(D,(-5.0,c),n=18)-circ2(D-2.6,(-5.0,c),n=14))
def lipT(p,xdir,out,z=ZS-TS-.03): return frame(V(p[0],p[1],z),(0,0,1),xdir)                             # out = z×x — наружу
def lip_side(s0,s1,side,row,ex):
    q=np.array(lip2().to_polygons()[0],float); sec=[(YP1+y if side>0 else YP0-y,TS+.03-z) for y,z in q]; pl=[np.array(p) for p in lip2().to_polygons()]
    b=[along([(YP1+y if side>0 else YP0-y,TS+.03-z) for y,z in p],s0,s1) for p in pl]; b.sort(key=lambda m:-abs(m.volume())); return union([b[0]])-union(b[1:]) if len(b)>1 else b[0]
def drect(L,D=7.2): return on('yz',ext((rect2(9,1.6,.5,(0,.85))+circ2(D,(0,.15+D/2),n=18))-circ2(D-2.6,(0,.3+D/2),n=14),L))   # ПР-074 (каркас): полка и трубка высотой 7,35
SEALB=ZS-BASE+.05
def base_side(y,a,b):
    pl=[np.array(p) for p in ((rect2(9,1.6,.5,(0,.85))+circ2(7.0,(0,3.75),n=18))-circ2(4.6,(0,3.9),n=14)).to_polygons()]; bb=[along([(y+q,BASE-.05-z) for q,z in p],a,b) for p in pl]; bb.sort(key=lambda m:-abs(m.volume())); return bb[0]-union(bb[1:]) if len(bb)>1 else bb[0]
# ═════════ 10. вертикальная панель 35 и чехол 19 ═════════
def wall(d0,zb1,xf=XF-1.5):
    """контур вертикальной стенки в XZ: верх — профиль на глубине d0; низ: подиум zb1 сзади, пол zb2 спереди"""
    a,b=sx(xf),sz(zb1,d0); P=[tuple(at(s,d0)) for s in sts(a,b)]; P=[(x,z) for x,z in P if z>=zb1-.01]; return P+[(xf-34,zb1),(xf-34,max(zb1,1104.)),(xf,max(zb1,1104.))]
H84=[(-235.-float(np.asarray(T)[1,3]),float(np.asarray(T)[2,3])) for T in port(67,'капот уголок')]                 # отверстия уголка 67.084
c35=union(XZ(poly2(wall(0,DECK+.1)),YV-TS,YV)-bx(-900,XW,-900,900,0,2000)-bx(-900,-386,300,340,0,ZM),band(173.2,YV,0,TS,sx(XF-1.5),sz(ZX+2)),XZ(rect2(38,60,4,(924,1592)),YV-TS,YV),bx(914,968,YV-TS,YV,1104,1559.9),bx(960,973,YV-TS,YV,1258,1552),bx(914,947,YV-TS,YV,1550,1570),bx(966.8,968,YV-.1,YV+8.5,1141.5,1559.9))      # край у борта доведён до обшивки 70.001 (раньше щель 40 мм в моторный отсек)
c35=diff(c35,[cylat(frame((x,YV,z),(0,1,0)),6.6,10,-5) for x,z in H84],[m.translate(d) for m in near((70,),(960,975,YV+.5,YV+12,1130,1570)) for d in((0,0,0),(0,-.15,0))]); c35=max(c35.decompose(),key=lambda q:q.volume())
c35=union(c35,bx(917.4,CR1,YL1+.15,YV-.1,ZS-TS,ZS),gutter(YL1+.15,286.1,ZS-.1,955.1),gutter(286.,YV-TS+.1,ZS-.1,952.5))      # та же отбортовка у панели 35; у уголка 67.084 — короче
WX=bx(-900,XW,-900,900,0,2000); CORN=bx(909,1000,YV+.02,YV+40,1558,1700)                         # не дальше Y=240; угол у кузова под уголок 67.084
CS4=lambda T: tf(rev([(0,-5),(2.35,-5),(2.35,-1.9),(4.0,-.15),(4.0,2),(0,2)],20),T)
def FR(a,h): x=XF-a*1382.; return x,1092+h*490                                                        # место скобы на панели 35 по долям чертежа
yi=YV-TS; B35=[]
x,z=FR(.157,.48); B35.append(diff(XZ(rect2(30,30,3,(x,z)),yi-1.5,yi)+bx(x-15,x-13.5,yi-16,yi,z-15,z+15)+bx(x+13.5,x+15,yi-16,yi,z-15,z+15),cylat(frame((x,yi,z),(0,1,0)),7,10,-5)))        # коробочка
x,z=FR(.246,.44); B35.append(union(XZs([(x-9,z-12),(x-9,z+4),(x-3,z+13),(x+3,z+13),(x+9,z+4),(x+9,z-12)],1.6,3,yi-14,yi)))                       # держатель жгута
x,z=FR(.504,.43); B35.append(tf(tube(26,22,14,0),frame((x,yi,z),(0,-1,0)))+tf(tube(34,22,1.6,0),frame((x,yi,z),(0,-1,0))))                             # кольцо под шланг
x,z=FR(.61,.54); B35.append(XZ(rect2(74,36,3,(x,z)),yi-2,yi)-XZ(slot2(30,8,0,(x,z)),yi-5,yi+5))                                              # пластина
x,z=FR(.78,.58); B35.append(union(XZ(rect2(24,112,2,(x,z)),yi-2.5,yi),bx(x-20,x+20,yi-30,yi,z+34,z+36.5),bx(x-20,x+20,yi-30,yi,z-36.5,z-34))); B35[-1]=diff(B35[-1],[cylat(Tr(x,yi-17,z),9,100,-50)],[cylat(frame((x,yi,z+q),(0,1,0)),7,12,-6) for q in(0,50,-50)])       # двухполочный кронштейн
x,z=FR(.67,.07); B35.append(union(tf(tube(30,8,3,0),frame((x,yi,z),(0,-1,0))),bx(x-9,x+9,yi-14,yi,z-1.2,z+1.2)))                                    # опора
A1=[sx(x) for x in np.linspace(900,-222,6)]; A2=np.array([-372.,-270.,-170.,-60.,40.,145.]); A3=np.linspace(215,870,6)
def T18(k): return [fr(s,160.5,LOW-1.35) for s in A1] if k==0 else [frame((x,YV+1.45,1104.),(0,1,0),(1,0,0)) for x in(A2 if k==1 else A3)]
u18a=diff(along([(149.6,LOW-.05),(171.2,LOW-.05),(171.2,-5.5),(170,-5.5),(170,LOW-1.25),(149.6,LOW-1.25)],sx(XF-2),sx(-240)),[CS4(T) for T in T18(0)])
def u18(x0,x1,z0,z1): return YZs([(YV+.75,z1),(YV+.75,z0+.6),(YV+6.7,z0+.6)],1.2,[0,1.5,0],x0,x1)
u18b,u18c=[diff(u18(a_,b_,DECK+.1,1114),[CS4(T) for T in T18(k)]) for k,a_,b_ in((1,-385,171.9),(2,172.05,XF+39))]
u18b=union(u18b,bx(-385,59.1,YV+5,344.8,DECK+.1,DECK+1.3),bx(-401.4,-384.9,YV+.15,344.8,DECK+.1,DECK+1.3),bx(59,171.9,YV+5,355,DECK+.1,DECK+1.3),bx(XW+.2,-384,YV+.15,YV+1.35,ZM+.15,1114),bx(XW+.2,-384,YV+.15,YV+6.7,ZM+.15,ZM+1.35))      # слева, над ковриком площадки, полка выше — до угла капота      # полка у пола доведена до крышки над КПП и до края панели 60.047: в щель был виден двигатель (ширина полки — допущение)
c37=diff(c37,[cylat(T,3.2,14,-13) for T in T18(0)]); c35=diff(c35,[cylat(T,3.2,14,-13) for k in(1,2) for T in T18(k)])
c35=asm(('Панель',c35,'paint_frame'),*[(n_,b_,'paint_frame',(0,-45,0)) for n_,b_ in zip(('Коробочка','Держатель жгута','Кольцо под шланг','Пластина','Кронштейн двухполочный','Опора'),B35)])
ss0,ss1=sx(XF-3),sz(ZX+6)
l21=along([(173.4,-.1),(YV+4.8,-.1),(YV+4.8,-2.6),(YV+3.0,-4.6),(174.2,-4.6)],ss0,ss1); N84=bx(909.5,930,322.97,335,1555,1640); l20=along([(174.4,-4.7),(YV+3.0,-4.7),(YV+1.2,-7.4),(YV-1.5,-8.6),(178,-8.6),(175.5,-7.2)],ss0,ss1); l20,l21=l20-N84,l21-N84      # угол у борта срезан: там уголок 67.084 прижат к панели 35
l11=XZ(poly2(wall(.1,1116,xf=XF-3)),YV+.1,YV+4.8)
sk=[(171.7,-.1),(172.8,-.1),(172.8,-6.2),(174.6,-7.9),(178,-8.75),(YV-1,-8.75),(YV+2.4,-7.4),(YV+4.95,-4),(YV+4.95,12),(YV+6.3,12),(YV+6.3,-4.6),(YV+3.6,-8.6),(YV,-10),(177.4,-10),(173.8,-8.9),(171.7,-6.6)]
l19=union(along(sk,ss0,ss1),XZ(poly2(wall(11.5,1116,xf=XF-3)),YV+4.95,YV+6.3))
l11,l19=l11+bx(914,947,YV+.1,YV+4.8,1116,1555),l19+bx(914,947,YV+4.95,YV+6.3,1116,1555); l11,l19=l11-WX-CORN-bx(-900,XW+1.35,YV-1,YV+20,0,1200)-bx(945.6,960,YV-1,YV+20,0,2000)-bx(-900,1000,YV-1,YV+20,0,1116.45),l19-WX-CORN
zc_=float(np.interp(-(XW+1.35),-_P[:,0][::-1],_P[:,1][::-1])) if False else max(z for z in np.arange(1116,1200,.5) if at(sz(z))[0]<=XW+1.4)
l19=union(l19,bx(XW,XW+1.3,YV+.1,YV+5.1,1114.6,zc_),bx(XW,947,YV+.1,YV+6.3,1114.6,1116.4),bx(945.7,947,YV+.1,YV+5.1,1115,1555))-CORN      # подгиб обивки на торцы: слева у водителя, снизу и у борта
HOT=np.array([[153.1,-346.3,1180.],[-40.9,-334.8,960.]]); HOTM=(lambda T,L: tf(cyl(57+84,L+260,-130,n=40),T))(*along0(*HOT)); HOTL=HOTM.transform(LI[:3,:4])      # 42 мм вокруг приёмной трубы 16.001 (Ø57): горючие накладки вырезаны, остаётся металл
ZD_=bx(-900,900,0,900,1114.6,1170); W0_,W1_=[XZ(poly2(wall(d_,1100.)),YV+.1,YV+5.1) for d_ in(.1,1.4)]; EG=(W0_-W1_)^ZD_; l19=union(l19,(EG+(XZ(poly2(wall(.1,1100.)),YV+4.95,YV+6.3)^ZD_))-bx(-900,XW,-900,900,0,2000)); l11=max((l11-((XZ(poly2(wall(-2.,1100.)),YV-1,YV+5.3)-XZ(poly2(wall(1.45,1100.)),YV-2,YV+6))^ZD_.translate((0,0,.8)))).decompose(),key=lambda q:q.volume())      # у водителя ниже скругления обивка закрывает торец прокладки по скосу
l11,l19=l11-HOTL,max((l19-HOTL).decompose(),key=lambda q:q.volume()); YI=YV-TS-.1; i2t=band(182.6,YI,TS+.15,IND,sx(XF-4),sz(ZX+8)); i2v=XZ(poly2(wall(IND+.1,DECK+4,xf=XF-4)),YI-17,YI)-bx(-900,-430,-900,900,0,ZX+4)-bx(-900,-384,-900,900,0,ZM+.6)
bb=union(B35).bounding_box()
i2=diff(union(i2t,i2v),bx(XW-30,XW+54,150,YI+1,1000,ZX+4),[bx(*(lambda q:(q[0]-3,q[3]+3,300-10,YI+1,q[2]-3,q[5]+3))(m.bounding_box())) for m in B35],[bx(q[0,3]-5,q[0,3]+5,YI-14,YI+1,q[2,3]-5,q[2,3]+5) for q in T18(1)+T18(2)],bx(500,580,150,YL1+6,ZS-66,ZS-22))
i2=shellcut(i2,bx(-600,XF,YI-30,YI,1090,ZS-IND))-HOTL; I2=sorted(i2.decompose(),key=lambda q:-q.volume())

# ═════════ 11. передняя сторона: заглушка 36, панели 38 и 39 ═════════
ZLO,PL,ST=1554.5,1590.0,22.0; X39=-295.0; YF=-642.0; KN=(-581.,1427.); XB_=-617.; T38=1.5             # (27.12: 38 стоит шире конца капота — по чертежу скос до борта ног 65.006; её передний край уходит под профиль 65.007, уступ до конца капота закрывает заглушка 36) кайма (лежит над задней кромкой щитка рис. 65) и площадка полки 39 (над трубами рис. 13), её левый конец (Y=60), передний край X=985; перегиб и низ панели 38
y0r,y1r=343.-946.,YR1-1.6; YUP=343.-922.; ZJ,ZT38=PL-4.4,1215.; FL38=max([(m^bx(700,940,250,396,900,1100)).bounding_box()[5] for m in near((60,),(700,940,250,396,900,1100),rows=(39,),loc=False)]+[960.])+.15       # низ стоит на полу 60.039; выше Z=1443 край отступает от щитка рис. 65 до X=922
PR38=[(X39+12,PL-1.),(X39-25,PL-1.),(X39-30,ZJ),KN,(XB_,ZT38),(XB_,FL38+.8),(XB_+9,FL38+.8)]      # ступень под край панели 39, отвесный низ у пола
def off38(d,top=0.,bot=0.):
    """ось листа 38 от верха до пола, смещённая внутрь (к двигателю) на d"""
    Q=np.array([(X39-30,ZJ),KN,(XB_,ZT38),(XB_,FL38+.8)],float); t=np.diff(Q,axis=0); t/=np.linalg.norm(t,axis=1)[:,None]; n=np.c_[-t[:,1],t[:,0]]; Q[0]+=t[0]*top; Q[-1]-=t[-1]*bot; o=[]
    for k in range(4): m=n[max(0,k-1)]+n[min(2,k)]; o.append(tuple(Q[k]+m/(m@m)*2*d))
    return o
def side38(y,sg): return XZ(off38(.05)+off38(13.)[::-1],y,y+sg*T38)
YU2=343.-943.4; FRT=bx(-519.6,0,-900,YUP,1443,1800)+bx(-560,-519,-900,YU2,1451.4,1800)      # вырез под боковину короба щитка 65.001 (Y<284,6); левее, под щитком, лист идёт до самой его лицевой стенки (X=943,4)
TAB=XZ([(-593.5,1391),(-588.,1391),(-581.,1426.),(-541.5,1450.6),(-541.5,1451.5),(-593.5,1451.5)],y0r,y0r+T38)     # отгиб переднего края вверх до щитка: закрывает угол между 38, щитком и боковиной 65.006 (допущение); цепочка шторки рис. 20 проходит перед ним
y38=lambda z: -599.1+(z-1000.)*.0547      # линия вдоль задней кромки наклонного профиля 65.007, на 1,3 мм позади неё
b38=union(TAB,XZs(PR38,T38,[0,2,2,16,20,3,0],y0r,y1r)-FRT,side38(y0r,1)-FRT,side38(YUP,1)^bx(-519.6-T38,0,-900,900,1443,1800),XZs(PR38,T38,[0,2,2,16,20,3,0],343.-924.6,YUP+.1)^bx(-505.5,-380.,-900,900,1443,1800),XZs(PR38,T38,[0,2,2,16,20,3,0],343.-923.1,YUP+.1)^bx(-519.6,-505.4,-900,900,1443,1800),side38(YU2,1)^bx(-560,-519.6,-900,900,1449.5,1800),side38(y1r,-1),YZ(poly2([(y38(z)+d,z) for z,d in((FL38+.8,0),(FL38+.8,1.5),(ZT38-6.,1.5),(ZT38-6.,0))]),-624.,-617.))      # последнее — отгиб края за профиль 65.007: в щель 2 мм была видна решётка передка; два перед ним — край листа вплотную к лицевой стенке щитка 65.001 (X=923,3…925)
t38=V(X39-30-KN[0],ZJ-KN[1]); t38/=np.linalg.norm(t38); w38=V(KN[0]-XB_,KN[1]-ZT38); L38=np.linalg.norm(w38); w38/=L38
def on38(u,y,up=True):
    """рамка на лицевой стороне 38: u — от перегиба вдоль скоса (up) или вниз по стенке"""
    if up or u<L38: tt=t38 if up else w38; p=V(*KN)+tt*(u if up else -u)
    else: tt=V(0,1); p=V(XB_,ZT38-(u-L38))
    n=V(-tt[1],tt[0]); p=p+n*.75; return frame((p[0],y,p[1]),(n[0],0,n[1]),(0,1,0))
yy=lambda f: y0r+f*(y1r-y0r)
H38=[on38(252,yy(.86)),on38(262,yy(.52)),on38(262,yy(.20)),on38(180,yy(.66),False),on38(168,yy(.84),False),on38(272,yy(.80),False),on38(390,yy(.14),False),on38(430,yy(.18),False)]+[on38(u,YUP+14.) for u in(48,82,116,150,184)]                              # последние пять — пробки у переднего края
plugs=[union(tf(rev([(0,0),(11,0),(10,2.4),(6.5,3.4),(0,3.4)],20),T),tf(cyl(12.6,4,-4),T)) for i,T in enumerate(H38) if i!=1]
b38=diff(b38,[cylat(T,13,12,-6) for i,T in enumerate(H38) if i!=1],[cylat(H38[1],6,12,-6)])
TVA=frame((XB_-.75,yl(788.),995.),(-1,0,0),(0,0,1)); b38=b38-cylat(TVA,20,14,-7)                         # проход валика акселератора (порт 12)
grom=rev([(7.8,-4.4),(13.5,-4.4),(13.5,-1.62),(9.9,-1.62),(9.9,.12),(13.5,.12),(13.5,2.4),(12.5,3.6),(7.8,3.6)],28); grom=tf(grom,TVA)
def in38(a,b):
    """прокладка под 38 на глубинах a…b от листа"""
    lim=[(X39-30,ZJ),KN,(XB_,ZT38),(XB_,FL38+3),(0,FL38+3),(0,ZJ)]
    b_=XZ(off38(a+1.25,-6,12)+off38(b+1.25,-6,12)[::-1],y0r+6,y1r-6)^XZ(poly2(lim).offset(-.9),y0r,y1r); b_=b_-bx(-900,0,-900,YUP+6,1430,1800); q=[cylat(TVA,30,60,-50)]
    return shellcut(diff(b_,q),(b_.translate((9,0,0))+b_.translate((4,0,-8))+b_),figs=NB+(22,42,65),g=3)
c65,c66=[diff(q,b38,union(plugs),BARC) for q in(in38(0,4),in38(4.1,14))]
# 39: полка вдоль всей передней кромки капота: борт к рельсу, площадка и пониженная кайма вдоль передка; у правого борта скруглена по углу кузова
def smooth(P,n=40):
    from scipy.interpolate import CubicSpline; P=np.array(P,float); u=np.r_[0,np.cumsum(np.linalg.norm(np.diff(P,axis=0),axis=1))]; return [tuple(q) for q in CubicSpline(u,P,bc_type=((1,(1.,0.)),(1,(0.,1.))))(np.linspace(0,u[-1],n))]
R39=poly2([(X39,YF)]+smooth([(611,YF),(711,-629),(791,-599),(851,-554),(896,-492),(913,-435),(917,-375)])+[(917,YR1-1.7),(X39,YR1-1.7)])
S39=poly2([(X39-90,-552)]+[(q[0],q[1]) for q in smooth([(560,-552),(680,-546),(790,-524),(870,-492),(930,-450),(965,-400),(975,-360)])]+[(975,YR1+60),(X39-90,YR1+60)])
def plate39(z0,t_):
    """лист с площадкой: z0 — смещение нижней грани, t_ — толщина"""
    lo=ext(R39,t_,ZLO+z0); off=lambda k: S39.offset(k,JoinType.Round,2,24); clip=ext(R39,400,1200)
    top=hull(ext(off(ST+t_*.7),.02,ZLO+z0),ext(off(t_*.7),.02,PL+z0+t_-.02)); bot=hull(ext(off(ST),.02,ZLO+z0-.03),ext(off(0),.02,PL+z0-.02)); return ((lo-ext(off(ST),t_+1,ZLO+z0-.5))+(top-bot))^clip
rz=ZS-1.3+.42; rim=YZs([(YR1+8.2,rz+.75),(YR1-.9,rz+.75),(YR1-.9,PL+.75),(YR1-10,PL+.75)],T38,[0,2,2,0],X39,XF-3)
H39=[(X39+158,-478.),(X39+158,-400.),(-115.,YF+20),(-70.,YF+20),(95.,YF+22),(95.,YF+48),(329.,YF+18),(317.,YF+36),(305.,YF+54)]     # как на чертеже: две на площадке, по краю 2 + 2 + 3
p39=diff(union(plate39(0,T38),hull(ext(S39.offset(ST+T38*.7,JoinType.Round,2,24),.02,ZLO),ext(S39.offset(T38*.7,JoinType.Round,2,24),.02,PL+T38-.02))^ext(R39,400,1200)^bx(X39,X39+T38,-900,y0r-1.2,ZLO,1700)),[cylat(Tr(x,y,ZLO),6,300,-20) for x,y in H39]); c39=union(p39,rim)
n70=(plate39(-7.,6.8)-rim)^ext(R39.offset(-6),500,1200); n70=diff(n70,plate39(-.15,T38+.3),bx(-900,1000,-900,-580.,1000,2000),b38,bx(X39-5,X39+16,-900,0,1300,1700)); n70=shellcut(n70,n70.translate((0,0,-6))+n70,figs=(9,13,17,18,19,20,45,65),g=3)
c69=diff(plate39(T38+.1,5.),[cylat(Tr(x,y,ZLO),14,300,-20) for x,y in H39],rim,plate39(-.1,T38+.2),plate39(-7.,6.9))^ext(R39.offset(-3),500,1200)
# 36: под передним рельсом у скруглённого конца, до пола
XF36=-478.; in36=poly2([(XF36,FLOOR+1),(XF36,FL38+.6),(XB_+1.4,FL38+.6),(XB_+1.4,ZT38-.4),(KN[0]+1.5,KN[1]-1.4),(X39-30+.4,ZJ-2.2),(X39-1.5,ZJ-2.2),(X39-1.5,1300),(-300,1300),(-300,FLOOR+1)])      # закрывает уступ между концом капота и панелью 38; у кромки настила (Y=246) — ступень
q36=[tuple(at(s,20.)) for s in sts(sx(-200.),sz(ZX+.5,20.))]; c36_=in36-poly2(q36+[(-200.,q36[-1][1])])-rect2(160,ZX+.5-FLOOR,0,(-352,(ZX+.5+FLOOR)/2))+rect2(-X39-1.5+345-590+X39*-1 if False else 48,ZS-LOW-5-PL+3,0,(X39-25.5,(ZS-LOW-5+PL-3)/2))     # клин между передним рельсом и панелью 38, внизу — до пола
c36=XZ(c36_,YR1-1.3,YR1-.1)+bx(XB_+1.4+.1,XB_+2.7,YR1-.2,YR1+14,FL38+3,ZT38-12)                          # край отогнут, как на чертеже
S36=[(sz(1560.),BASE-7.5),(sz(1440.),BASE-7.5),(sz(1320.),BASE-7.5),(sz(1200.),BASE-7.5)]; T36=[frame((at(s,d)[0],YR1-1.35,at(s,d)[1]),(0,-1,0),(1,0,0)) for s,d in S36]
b38=diff(b38,[cylat(T,11,14,-1) for T in T36])                                                       # проход головок винтов
c36=diff(c36,BARC,[cylat(T,4.4,8,-4) for T in T36]); c36=shellcut(c36,XZ(c36_,YR1-8,YR1+8),g=5); c36=max(c36.decompose(),key=lambda q:q.volume()); c37=diff(c37,[cylat(T,3.7,20,-19) for T in T36])
# накладки на арке и кронштейнах КПП
arc=ext(poly2([(48,-733),(427,-733),(427,-1170),(48,-1170)],10),5,1085.2); c71=diff(arc,bx(161,429,-1154,-904,1000,1200),pockets((48,430,-1170,-733,1085,1093),figs=(13,17,67),g=5,ax=2,loc=False)); c71=max(c71.decompose(),key=lambda q:q.volume())
Y72=max((m^bx(150,250,-800,-600,930,1000)).bounding_box()[4] for m in near((60,),(150,250,-800,-600,930,1000),rows=(49,50),loc=False))+.1      # внутренняя (к двигателю) грань боковой стенки кожуха арки рис. 60
c72=XZ(rect2(452-22,186,8,(210,969)),Y72,Y72+5.4); c72=diff(c72,pockets((-5,425,Y72,Y72+5.4,876,1062),figs=(2,3,6,9,14,16,28,30,32,52,59),g=4,loc=False))
def pad60(row,side):
    """накладка по контуру кронштейна: сечение щеки кронштейна, уменьшенное на 9 мм"""
    m_=near((60,),(-730,-130,-320,170,780,1090),rows=(row,),loc=False); m_=max(m_,key=lambda q:q.volume()); b=m_.bounding_box(); y=(b[4]-1.) if side>0 else (b[1]+1.); cs=tf(m_,inv(frame((0,y,0),(0,-1,0),(1,0,0)))).slice(0).offset(-9,JoinType.Round,2,24); yo=b[4]+.1 if side>0 else b[1]-.1; pp=XZ(cs,*sorted((yo,yo+side*6.)))
    b6=tuple(q for a in zip(pp.bounding_box()[:3],pp.bounding_box()[3:]) for q in a); pp=diff(pp,pockets(b6,figs=(24,25,26,59,23,22,28,43),g=3,loc=False)); return diff(pp,near((60,),b6,loc=False)) if near((60,),b6,loc=False) else pp
c73,c74=pad60(156,-1)-HOTM,pad60(155,1)^bx(-443.5,400,-900,900,700,1200)      # левая — только под площадкой: сзади стенки 60.039 войлок выглядывал в салон; правая вырезана у приёмной трубы
c73=union([q for q in c73.decompose() if q.volume()>800])
# ═════════ 12. лючок 17, дефростер 16, воздуховод 13 ═════════
ZL=ZS+8.3
sec15=(rect2(9,4.4,1,(3.2,-.6))-rect2(12,1.3,0,(6.1,-.6)))+(circ2(6.6,(1.6,4.8),n=18)-circ2(4.2,(1.6,4.8),n=14)); ovp=[tuple(p) for p in ov(0).to_polygons()[0]]
c15=SH.seal_frame(ov(0),sec15,mat='rubber',z=ZS)
c32_=union(ext(ov(10),TS,ZL),ext(ov(10)-ov(8.8),5.5,ZL-4.6)); c32_=diff(c32_,ext(circ2(16.4,(XL,YLK))^rect2(14.6,30,0,(XL,YLK)),30,ZL-10))
lay33=Part(ext(slot2(LL-13,LW-13)-circ2(33),4.6),'insulation')
LK=SH.lock_cam(D=28,M=16,P=1.5,L=22,lid=TS,tongue=54,tw=16,key='tri',a=90); TL=Tr(XL,YLK,ZL+TS)
def defroster():
    """раструб с овальным соплом: гайка снизу затягивает его в панели"""
    b=rev([(43,-22),(43,.2),(50,.2),(52,5),(53.5,10),(57,12.5),(61,17),(63,23),(62.2,28.5),(58.8,32.8),(53,34.5),(49.2,33),(47.6,29),(46,22),(44,17),(39.5,11),(39.5,-22)],56); th_=[torus(85.8,1.4,z) for z in(-20.5,-17.,-13.5,-10)]
    ring_=rev([(43.4,17.4),(45.4,22),(46.9,28),(44.5,29.6),(41.2,28.6),(41.2,17.4)],56); bl=[tf(box(90,1.8,13,at=(0,0,-6.5),a='ccl'),Tr(0,y,22.8)@Rx(30)) for y in(-26,-8.7,8.7,26)]
    return asm(('Корпус',union([b]+th_),'plastic_black'),('Сопло с жалюзи',union([ring_]+[q^cyl(84,60) for q in bl]),'plastic_grey',(0,0,45)))
c16=defroster(); c14=Part(union(tube(103,87.0,14,0,c=1),[tf(box(5,3,14,at=(51.5,0,0),a='ccl'),Rz(a)) for a in range(0,360,30)]),'plastic_black')
TY0,TY1=YD-44.,YD+150.; Tcs=slot2(TY1-TY0,106,90,(XD,(TY0+TY1)/2)); ZD=ZS-IND-.1
c13=union(ext(Tcs.offset(9)-Tcs.offset(-1.8),2,ZD-2),hull(ext(Tcs,1,ZD-2),ext(Tcs.offset(-9),1,ZD-29))-hull(ext(Tcs.offset(-1.8),1,ZD-1.8),ext(Tcs.offset(-10.8),1,ZD-27.2))); inl=slot2(110,34,90,(XD,YD+78)); c13=union(diff(c13,ext(inl,40,ZD-45)),ext(inl.offset(1.8)-inl,14,ZD-40)); c13=c13-cylat(Tr(XD,YD,ZD),40,1,500)
ins1=diff(ins1,cylat(Tr(XD,YD,ZS),112,60,-40))
# ═════════ 13. застёжка 8, гнездо 5, ручка 10 ═════════
DAL=17.0; uz=V(-t2[0],-t2[1]); s8=sz(ZX-19.)
def TA(y): p=at(s8,-DAL); return frame((p[0],y,p[1]),(uz[0],0,uz[1]),(-n2[0],0,-n2[1]))                       # ось застёжки: +Z вверх вдоль панели, +X — к панели
T0=TA(0); xw=(inv(T0)@V(XW-1.,0,ZX-19.,1))[0]
def clasp():
    """скоба: пластина с двумя отверстиями и проушина под нижний конец стержня"""
    A_=inv(T0); pl_=bx(XW-2.6,XW-.05,-23,23,ZX-31,ZX-3); pl_=diff(pl_,[cylat(frame((XW-2,y,ZX-17),(-1,0,0)),6.6,12,-6) for y in(-15,15)]); e=[bx(XW-19,XW-1,q,q+2.2,ZX-27,ZX-10) for q in(-6.4,4.2)]; b=union([pl_]+e); b=tf(b,A_); return diff(b,cylat(frame((0,0,0),(0,1,0)),4.1,30,-15))

c16_=diff(union(cyl(5,58,3),hull(cylat(frame((0,-3.8,0),(0,1,0)),9,7.6),box(5,5,1,at=(0,0,8),a='ccl')),rev([(0,58.8),(3.6,58.8),(3.4,60.6),(2,61.8),(0,62)],16)),cylat(frame((0,0,0),(0,1,0)),4.3,30,-15))
w18=Part(tube(8.3,5.3,1.2),'zinc'); c20=union(tube(9.8,8.6,34,34),tube(9.8,5.4,1.6,34)); c19=spring(8.0,1.1,20.4)
ZHN=68.0
def tee():
    """ручка: втулка на гильзе и плоская «шляпка»-перекладина"""
    cup=diff(cyl(12,18,ZHN-8,c=.6),cyl(9.9,ZHN+6,-1)); cup=diff(cyl(12,20,ZHN-8,c=.8),cyl(9.9,8.2,ZHN-8.1),cyl(9.9,3,ZHN)); bar=hull(ext(slot2(54,15,90),3,ZHN+5.),ext(slot2(46,10,90),1,ZHN+11)); lip_=ext(slot2(54,15,90)-slot2(50,11,90),3,ZHN+3.)
    return union(diff(cyl(12,14,ZHN-8,c=.6),cyl(9.9,10,ZHN-8.1)),bar,lip_)
TR=frame((0,0,ZHN-3.),(0,1,0),(0,0,1)); c21=diff(tee(),cylat(frame((0,0,ZHN-3.),(0,1,0)),4.1,40,-20)); c20=diff(c20,cylat(frame((0,0,ZHN-3.),(0,1,0)),4.1,40,-20))
rv=fast.rivet(4,12.,grip=12.05); xF=at(s8,0); uF=float((at(s5)-at(s8))@uz)
def socket():
    """гнездо: пластина на облицовке и вилка, на которую ложится перекладина ручки"""
    x0=DAL-1.45; z1=ZHN+2.9; p=on('yz',ext(rect2(54,20,4,(0,uF)),2,x0-2)); fk=[]
    for q in(-1,1): fk.append(bx(-6.5,x0-1,q*7.2,q*9.6,uF-10,z1)); fk.append(hull(bx(-6.5,-4.3,q*7.2,q*17,z1-7,z1),bx(-6.5,-4.3,q*7.2,q*12,z1-16,z1-15)))
    fk.append(bx(x0-3,x0-.05,-9.6,9.6,uF-10,uF-4)); return diff(union([p]+fk),[cylat(frame((x0-2,y,uF),(-1,0,0)),6.6,12,-6) for y in(-19,19)])
c5=socket()
ex_l=lambda y:(-330,0,150) 
def grip10():
    """ручка-скоба из полосы: концы под наконечниками, дуга наружу"""
    h=82.; P=[(-h-17,1.25),(-h+20,1.25),(-h+34,18),(-18,27),(18,27),(h-34,18),(h-20,1.25),(h+17,1.25)]; b=on('xz',ext(strip2(P,2.5,[0,10,22,40,40,22,10,0]),20,-10)); return drill(b,[Tr(sg*h+q,0,2.5) for sg in(-1,1) for q in(-9,9)],6.8)
c10_=grip10(); cap41=Part(diff(contour_body((34,26,4),[(0,0),(0,3.4),(-1.4,5)]),ext(rect2(40,20.6,0,(3,0)),2.6,-.05),[tf(rev([(0,-9),(3.3,-9),(3.3,1.6),(6.4,5.2),(0,5.2)],16),Tr(q,0,0)) for q in(-9,9)]),'plastic_black')
def TH(y,rev_=False): T=fr(s10,y,-1.4); return T@(Rz(90) if not rev_ else Rz(-90))
# ═════════ 14. установка ═════════
E1=(0,0,1850.); E4=(-140,40,1400.); E19=(0,950,1500.); zz=lambda e,*d: tuple(np.asarray(e,float)+np.asarray(d,float))
CUT=[('Стенка под поперечиной',bx(-900,1000,-900,900,900,ZX-36.2),(-60,0,-140)),('Поперечина нижняя',bx(-900,1000,-900,900,900,ZX+.05),(-60,0,-60)),('Поперечина верхняя',bx(CR0-12.01,1000,YR0,YL0,900,2000),(70,0,0)),('Рельс передний',bx(-900,1000,-900,YM,ZX+.05,2000),(0,-70,0)),('Рельс задний',bx(-900,1000,YM,900,ZX+.05,2000),(0,70,0))]
P37=[]; rest=c37
for n_,b_,e_ in CUT: P37.append((n_,rest^b_,'paint_frame',e_)); rest=rest-b_
c37=asm(*P37,('Усилитель рельса',RL,'paint_frame',(0,0,-50)),('Гайка приварная',N37,'zinc',(0,0,-30)))
A_(62,c37,ex=EB)
A_(56,asm(('Профиль',c33,'paint_grey'),('Гайка приварная',N33,'zinc',(0,0,-30))),ex=(0,0,360)); b34=F.P(57,head_='cheese'); A_(57,b34,[UP(x,y,ZS-BASE+1.6) for x,y in SC34],ex=(0,0,470))
# съёмная панель 1 (строка «в сборе»: сам лист, шпильки и утеплитель — отдельных строк у них нет)
A_(1,asm(('Панель',p1,'paint_frame'),('Шпилька',studs,'steel_dark',(0,0,40)),('Утеплитель',ins1,'insulation',(0,0,-60))),ex=E1); A_(46,c23,ex=zz(E1,0,0,110))
wn=F.P(26); w24=F.P(47); A_(47,w24,[UP(x,y,ZS-BASE-TB-.05)@Rx(180) for x,y in STUD],ex=zz(E1,0,0,-170)); A_(26,wn if wn.info.get('wing') else fast.nut(6,kind='wing'),[UP(x,y,ZS-BASE-TB-.05-w24.info['h'])@Rx(180) for x,y in STUD],ex=zz(E1,0,0,-215))
A_(29,c15,ex=zz(E1,0,0,250)); el=zz(E1,0,0,420)
A_(32,Part(c32_,'paint_frame'),ex=el); A_(33,lay33,[UP(XL,YLK,ZL-4.75*k-4.7) for k in range(4)],ex=[zz(el,0,0,-22*k-26) for k in range(4)])
for r,k,dz in((34,'body',90),(35,'axis',160),(36,'spring',-150),(37,'tongue',-250),(38,'washer',-280)): A_(r,LK[k],TL,ex=zz(el,0,0,dz) if r!=36 else zz(el,0,0,125))
A_(39,F.P(39),TL@Tr(0,0,-TS-.05)@Rx(180),ex=zz(el,0,0,-190)); n40=F.P(40); A_(40,n40,TL@Tr(0,0,LK['washer'].bbox()[0][2] if np.ndim(LK['washer'].bbox())==2 else -26.6)@Rx(180),ex=zz(el,0,0,-305))
TD=UP(XD,YD,ZT); A_(30,c16,TD,ex=zz(E1,0,0,330)); A_(28,c14,UP(XD,YD,ZS-TS-14.1),ex=zz(E1,0,0,-110)); A_(27,Part(c13,'plastic_black'),ex=zz(E1,-60,-420,-330))
# подвижные панели 4
A_(5,asm(('Панель',p5,'paint_frame'),('Гайка приварная',N5,'zinc',(-30,0,0))),ex=E4); A_(6,asm(('Панель',p6,'paint_frame'),('Гайка приварная',N6,'zinc',(40,0,-10))),ex=zz(E4,-60,0,-60)); A_(7,Part(rod7,'steel'),ex=zz(E4,-30,-560,-30)); A_(45,c22,ex=zz(E4,-60,0,170))
A_(49,Part(i26a,'foam'),ex=zz(E4,0,0,-120)); A_(49,Part(i26b,'foam'),ex=zz(E4,30,0,-150))
A_(8,Part(c8l,'zinc'),ex=zz(E4,0,0,-190)); A_(8,Part(c8r,'zinc'),ex=zz(E4,0,0,-190)); A_(9,Part(c9,'zinc'),ex=zz(E4,120,0,-200)); A_(10,Part(c10,'zinc'),ex=zz(E4,120,0,-200))
s28=F.P(51); A_(50,pl27,T27,ex=[zz(E4,0,0,-260),zz(E4,60,0,-260)]); A_(55,Part(c32,'rubber'),ex=zz(E4,30,0,-225))
T28=[fr(s,y,IND+3.15+q,True) for s,q in((sA,0),(sB,DB)) for y in YV7]; A_(51,s28,T28,ex=zz(E4,30,0,-300))
A_(51,s28,[fr(s,AY(sd),IND+1.3,True) for sd in(1,-1) for s in AM],ex=zz(E4,0,0,-240)); A_(51,s28,[fr(s,AY(sd),IND+1.3,True) for sd in(-1,1) for s in AL[sd]],ex=zz(E4,150,0,-250))
A_(54,Part(c31,'zinc'),ex=zz(E4,-30,0,250)); A_(53,F.P(53),[UP(x,y,ZS+2.25) for x,y in S30],ex=zz(E4,-30,0,290)); A_(52,F.P(52),[UP(x,y,ZS-TS-.05)@Rx(180) for x,y in S30],ex=zz(E4,-30,0,-90))
E40=zz(E4,-200,0,-110); A_(75,Part(p40,'paint_frame'),ex=E40); A_(51,s28,[fr(s,y,-1.35) for s,y in S28_40],ex=zz(E40,-90,0,20))
T5=[TA(y) for y in yS]; A_(11,Part(c5,'zinc_white'),T5,ex=zz(E40,-130,0,-10)); A_(12,F.P(12),[fr(s,y,-3.5) for s,y in S6],ex=zz(E40,-190,0,-10))
E10=zz(E40,-700,0,100); s9=F.P(23); A_(24,Part(c10_,'chrome'),fr(s10,YH,-1.4)@Rz(90),ex=E10); A_(76,cap41,[fr(s10,yH[1],-1.45)@Rz(90),fr(s10,yH[0],-1.45)@Rz(-90)],ex=[zz(E10,0,70,0),zz(E10,0,-70,0)]); A_(23,s9,[fr(s,y,-6.5) for s,y in H9],ex=zz(E10,-70,0,-40))
# застёжки
E8=(-420,0,330.)
A_(17,asm(('Скоба',clasp(),'zinc'),('Ось',union(cylat(frame((0,0,0),(0,1,0)),4,14.4,-7.2),cylat(frame((0,-7.2,0),(0,1,0)),6.6,1.2,-1.1),cylat(frame((0,7.2,0),(0,1,0)),6.6,1.2,-.1)),'steel',(0,40,0))),T5,ex=zz(E8,0,0,-70)); A_(16,Part(c16_,'steel'),T5,ex=zz(E8,0,0,-20)); A_(18,w18,[T@Tr(0,0,z) for T in T5 for z in(35.65,57.55)],ex=[zz(E8,0,0,q) for _ in T5 for q in(45,95)]); A_(19,c19,[T@Tr(0,0,37.05) for T in T5],ex=zz(E8,0,0,60)); A_(20,Part(c20,'zinc'),T5,ex=zz(E8,0,0,120)); A_(21,Part(c21,'zinc_white'),T5,ex=zz(E8,0,0,170)); A_(22,rv,[T@frame((0,6.02,ZHN-3.),(0,1,0),(0,0,1)) for T in T5],ex=zz(E8,0,45,170))
T17=[frame((XW-2.65,y+q,ZX-17.),(-1,0,0)) for y in yS for q in(-15,15)]; A_(23,F.P(23,head_='pan'),T17,ex=zz(E8,-60,0,-70))
# петля 42
A_(77,c42,ex=(0,0,620)); A_(23,s9,[UP(x,y,ZS-LOW+1.3) for x,y in S9A],ex=(0,0,700)); A_(23,F.P(23,head_='pan'),[frame((X33-31.4,y,ZS-14.5),(1,0,0)) for y in S9B],ex=(120,0,560))
# уплотнители панелей: 7 — боковые нижней панели, прочие по краям панелей
def lipbar(x0,x1=None,y=None,a=None,b=None): return None
Ls=Part(lip_side(sz(1535.),SLO-1,1,13,0),'rubber'),Part(lip_side(sz(1535.),SLO-1,-1,13,0),'rubber'); [A_(13,p,ex=zz(E4,120,sg*170,-150)) for p,sg in zip(Ls,(1,-1))]
def lipx(x0,x1,side): return Part(lip_side(sx(x1),sx(x0),side,14,0),'rubber')
A_(14,lipx(X1A+17,X1B-17,1),ex=zz(E1,0,150,-120)); A_(14,lipx(X1A+17,X1B-17,-1),ex=zz(E1,0,-150,-120))
LT=YP1-YP0-2; LB=lip(LT); LBL=lip(LT,6.2,-3.95); A_(14,LB,lipT((X1B,YP1-1),(0,-1,0),1),ex=zz(E1,120,0,-120))
A_(14,LBL,lipT((X1A,YP0+1),(0,1,0),1),ex=zz(E1,-80,0,-120))
A_(14,lipx(XM0+22,XM1-17,1),ex=zz(E4,0,150,-160)); A_(14,lipx(XM0+22,XM1-17,-1),ex=zz(E4,0,-150,-160)); A_(14,LBL,lipT((XM1,YP1-1),(0,-1,0),1),ex=zz(E4,120,0,-160))
bot=tf(drect(YF1-YF0-30),frame((XW+24.,YF0+15,ZX+.05),(0,0,1),(0,1,0))); A_(14,Part(bot,'rubber'),ex=zz(E4,-160,0,-420))
mid9=(on('yz',ext(rect2(11,3.4,1.2,(0,1.8))+circ2(4.4,(-2,3.6),n=14),YF1-YF0-8))); mid9=diff(tf(mid9,frame((XH-23.,YF0+4,ZS-TS-.05),(0,0,-1),(0,1,0))),p6,p5,[cylat(Tr(x,y,ZS),9.4,12,-8) for x,y in S30]); A_(14,asm(('Уплотнитель',split(mid9),'rubber')),ex=zz(E4,-60,0,-140))
# ПР-074 на каркасе
LX=YL0-YR0-30; b25=Part(drect(LX),'rubber'); b25l=drect(LX,5.6); A_(48,b25,frame((XF1B-.6,YR0+15,ZS-BASE+.05),(0,0,1),(0,1,0)),ex=(110,0,110)); A_(48,Part(b25l,'rubber'),frame((XF1A+.6,YR0+15,ZS-BASE+1.6),(0,0,1),(0,1,0)),ex=(60,0,300)); A_(48,Part(diff(b25l,[bx(y-8-YR0-15,y+8-YR0-15,-9,9,1.9,9) for y in S9B]),'rubber'),frame((XFM1-.6,YR0+15,ZS-BASE+1.6),(0,0,1),(0,1,0)),ex=(-60,0,300)); A_(48,Part(tf(b25.bodies[0][0],frame((XW+13.4,YR0+15,ZX+.05),(0,0,1),(0,1,0))),'rubber'),ex=(-260,0,-130))
for sg,y in((1,YF1+TS/2),(-1,YF0-TS/2)): A_(79,Part(base_side(y,sx(XF1B-10),sx(XF1A+10)),'rubber'),ex=(0,-sg*60,150)); A_(78,Part(base_side(y,sx(XFM1-10),sz(ZX+9.)),'rubber'),ex=(0,-sg*60,150))
# неподвижная вертикальная сторона
E35=(-60,600,-60.); A_(58,c35,ex=E35); A_(2,asm(*[(n_,b_,'insulation',e_) for n_,b_,e_ in zip(('Лист на стенке','Лист под полкой')+('Вставка',)*9,I2,((0,0,0),(0,-30,60))+((0,-30,0),)*9)]),ex=zz(E35,0,1000,0)); A_(25,Part(l11,'felt'),ex=zz(E19,0,-60,0)); A_(44,Part(l21,'felt'),ex=zz(E19,0,-40,-90)); A_(43,Part(l20,'foam'),ex=zz(E19,0,-20,-45)); A_(42,Part(l19,'vinyl'),ex=E19)
s3=F.P(3)
for k,u in enumerate((u18a,u18b,u18c)): e=zz(E19,0,(-140,90,90)[k],(-40,-60,-60)[k]); A_(41,Part(u,'alu'),ex=e); A_(3,s3,T18(k),ex=zz(e,0,0 if k==0 else 60,60 if k==0 else 0))
# правая сторона
A_(60,Part(c36,'paint_frame'),ex=E36); A_(51,s28,T36,ex=zz(E36,0,-90,0)); A_(63,asm(('Панель',b38,'paint_frame'),('Пробка резиновая',plugs,'rubber',(-40,0,20)),('Втулка валика акселератора',grom,'rubber',(-60,0,0))),ex=E38); A_(65,Part(c65,'felt'),ex=zz(E38,130,0,-60)); A_(66,Part(c66,'insulation'),ex=zz(E38,250,0,-120))
A_(67,Part(c39,'paint_frame'),ex=E39); A_(69,Part(c69,'carpet'),ex=zz(E39,0,0,130)); A_(70,Part(max(n70.decompose(),key=lambda q:q.volume()),'felt'),ex=zz(E39,0,0,-130)); F.add(71,Part(c71,'felt'),ex=(-400,1750,-600)); F.add(72,Part(c72,'felt'),ex=(-400,1750,-820))
F.add(73,Part(c73,'felt'),ex=(-460,-100,-560)); F.add(74,Part(c74,'felt'),ex=(-460,100,-560))
# ═════════ 15. брызговики колёс ═════════
b9=F.P(88); GR=1.25+2.0
ZFL,WRB=866.3,344.0                                                        # низ отбортовок кожухов арок рис. 60 (к ним приварены уголки); ширина резинового фартука — одна на все четыре места
def rear_shield(w,dx,ya=0.,H=330.,yo=0.):
    """задний щиток с отбортовками: x=0 — задняя плоскость внизу, верх вынесен к кожуху арки на dx; у внутреннего края верх срезан под провода; лицо (к колесу) — +X"""
    P=[(dx,0.),(dx,-44.),(0.,-142.),(0.,-H)] if dx else [(0.,0.),(0.,-H)]; r=[0,12,24,0] if dx else 0; q=XZs([(x+.6,z) for x,z in P],1.2,r,-w/2,w/2); lip=XZs([(x-3.,z) for x,z in P],8.4,r,-w/2,w/2)^bx(-60,200,-w/2,w/2,-H+16,-50); lip=lip-bx(-60,200,-w/2+1.2,w/2-1.2,-H,0)
    out=poly2([(-w/2,-H),(w/2,-H),(w/2,0),(-w/2+105,0),(-w/2+97,-22),(-w/2,-22)],[14,14,0,6,6,4]); q=union(q,lip)^on('yz',ext(out,260)).translate((-60,0,0)); q=ribs(q,[frame((0,y,-240. if dx else -H/2+4),(1,0,0),(0,0,-1)) for y in(-w*.3,w*.3)],96. if dx else H-120,24,4.5,0,1.2)
    ys=yo+np.linspace(-WRB/2+26,WRB/2-26,5); q=diff(q,[cylat(frame((0,y,-H+18),(1,0,0)),4.1,20,-10) for y in ys],[cylat(frame((dx,ya+y,ZB2-ZT2),(1,0,0)),6.6,30,-15) for y in qb]); rv_=[tf(fast.rivet(4,12,grip=1.2+5+2.1).bodies[0][0],frame((1.25,y,-H+18),(1,0,0))) for y in ys]
    return asm(('Щиток',q,'paint_frame'),('Заклепка',rv_,'zinc',(60,0,0)))
def flap(H=330.,Hr=300.):
    """резиновый фартук 10 и планка 11: x=0 — задняя плоскость щитка"""
    w=WRB; ys=np.linspace(-w/2+26,w/2-26,5); hl=[cylat(frame((0,y,-H+18),(1,0,0)),4.1,40,-20) for y in ys]; r=ext(poly2([(-w/2,-H-Hr+34),(w/2,-H-Hr+34),(w/2,-H+34),(-w/2,-H+34)],[18,18,4,4]),5); r=on('yz',r).translate((-5.05,0,0)); lg=[tf(hull(on('yz',ext(rect2(w-52,3,1,(0,z)),.05)),on('yz',ext(rect2(w-56,1,.4,(0,z)),.05,1.3))),Tr(-.1,0,0)) for z in np.arange(-H-Hr+60,-H-6,22)]
    return Part(diff(union([r]+lg),hl),'rubber'),Part(diff(on('yz',ext(rect2(w-16,24,3,(0,-H+18)),2)).translate((-7.1,0,0)),hl),'zinc')
def ang1(L,t=2.0):
    """уголок крепления: одна полка приварена к кожуху арки, на другой две приварные гайки М6"""
    q=(-L/2+18,L/2-18); a=bx(435.1,437.1,-L/2,L/2,866.6,904)+bx(435.1,474,-L/2,L/2,866.6,868.6); a=diff(a,[cylat(Tr(457,y,866.6),6.6,20,-10) for y in q]); a=diff(a,[bx(440,470,-L/2-1,-L/2+.01,0,1)]); return asm(('Уголок',a,'steel_dark'),('Гайка приварная',[tf(NUT6,Tr(457,y,868.62)) for y in q],'zinc',(0,0,30))),q
U1,qa=ang1(110.); U2,qb=ang1(150.); ZT2=ZFL-3.; ZB2=ZFL-21.9                # высота верха заднего щитка и его болтов
RUB,PLK=flap(); UB=Tr(-435.1,0,-866.6)
def rear_set(row,s,part,Xa,dx,y0,y1,ya=0.,yo=0.,dz=0.):
    """Xa — плоскость уголка № 2 (его полка подведена снизу под отбортовку кожуха и приварена; ya — сдвиг уголка вбок, мимо винтов пола 60.116 и проводов), dx — на сколько низ щитка дальше от колеса"""
    yc=s*(y0+y1)/2; ye=yc+s*ya; T=Tr(Xa+.05-dx,yc,ZT2); F.add(row,part if s>0 else part.mirror('y'),T,ex=(170,s*160,0)); TR_=T@Tr(0,s*yo,-dz); F.add(89,RUB,TR_,ex=(-150,s*160,-260)); F.add(90,PLK,TR_,ex=(-260,s*160,-110))
    F.add(87,U2,frame((Xa,ye,ZFL),(-1,0,0),(0,0,-1))@UB,ex=(-60,s*160,60)); F.add(88,b9,[frame((Xa+1.3,ye+y,ZB2),(1,0,0)) for y in qb],ex=(250,s*160,0))
# у передних колёс низ щитка отнесён назад: шина повёрнутого колеса доходит до X=−559 на высоте оси, выше — ближе к арке
SRR=rear_shield(450.,0.,H=375.,yo=43.)      # задние: наружный край фартука |Y|=1130, низ Z=222 — по photo_rear_left (±20 мм)
for s,row,ya in((1,83,10.),(-1,82,-30.)): rear_set(row,s,rear_shield(350.,122.,ya),-455.,122.,810.,1160.,ya)
for s,row in((1,85),(-1,84)): rear_set(row,s,SRR,-4168.,0.,690.,1140.,yo=43.,dz=45.)
# передние щитки передних колёс: от передней стенки кожуха арки вперёд и вниз
PF=[(437.,865.9),(497.,865.9),(562.,730.),(576.,430.)]      # низ впереди X=559 — крайней точки шины повёрнутого колеса
def front_shield():
    w=330.; b=XZs(PF,1.2,[0,18,60,0],-w/2,w/2); q=[]
    for s_ in(1,-1): P=[(441,865.),(497,865.),(561.4,730.),(575.4,432.),(566,432.),(551,730),(487,852),(441,852)]; q.append(XZ(poly2(P,[0,14,40,2,2,40,14,0]),s_*w/2-(1.2 if s_>0 else 0),s_*w/2+(0 if s_>0 else 1.2)))
    d=V(14,-300)/math.hypot(14,300)
    return ribs(union([b]+q),[frame((569.23,y,575.),(-d[1],0,d[0]),(d[0],0,d[1])) for y in(-90,0,90)],220,26,4.8,-.6,.6)
SHF=front_shield()
yA,yB=-92.,78.
hF=[(457.,yA+q) for q in qa]+[(457.,yB+q) for q in qb]; SHFp=Part(diff(SHF,[cylat(Tr(x,y,866),6.6,20,-10) for x,y in hF]),'steel_dark'); U1p,U2p=U1,U2
for s,row in((1,80),(-1,81)):
    T=Tr(0,s*1012.,0); F.add(row,SHFp,T,ex=(190,s*160,-120)); F.add(86,U1p,T@Tr(0,yA,0),ex=(60,s*160,70)); F.add(87,U2p,T@Tr(0,yB,0),ex=(60,s*160,70)); F.add(88,b9,[T@Tr(x,y,865.25)@Rx(180) for x,y in hF],ex=(190,s*160,-230))
# ═════════ 16. строки «в сборе», порты, запись ═════════
F.skip(4,'ASM',of=[5,6,7,8,9,10,45,49,54,75]); F.skip(15,'ASM',of=[16,17,18,19,20,21,22]); F.skip(31,'ASM',of=[32,33,34,35,36,37,38,39,40])
F.port('верх капота',LP(UP(250,YM,ZT)),'верх чехлов, +Z вверх; капот поперёк машины: X 14…676, Y −1156…+240 (ровная часть до Y≈+40)',z=ZT)
F.port('перед капота',LP(frame((250,YR1,ZS-LOW),(0,-1,0),(1,0,0))),f'передний рельс каркаса X=676, Z {ZS-BASE-TB:.0f}…{ZS-LOW:.0f}: к нему крепится борт полки 39',w=1300.)
F.port('полка передняя',LP(UP(300,-440,PL+T38+5)),f'верх прокладки на полке 39: X 676…985, Y −1155…+60; площадка Z≤{PL+T38+5:.0f} до X=895, кайма Z {ZLO:.0f}…{ZLO+T38+5:.0f} над задней кромкой щитка; ниже — трубы рис. 13',z=PL+T38+5)
F.port('дефростер',LP(UP(XD,YD,ZT+34.5)),'сопло обдува правого бокового стекла (раструб Ø126), +Z вверх',D=126.); F.port('воздуховод обдува',LP(UP(XD,YD+78,ZD-40)@Rx(180)),'патрубок воздуховода 13 снизу: овал 110×34 под шланг отопителя, +Z вниз',L=110.,W=34.)
F.port('рельс передний лапы',[LP(frame((x,YR1+1.5,ZS-50),(0,-1,0))) for x,y in LUG if y<0],'лапы каркаса с отверстиями Ø9 под передним рельсом, +Z вперёд',d=9.); F.port('рельс задний лапа',LP(frame((540.,YL1-1.5,ZS-50),(0,1,0))),'лапа каркаса с отверстием Ø9, +Z назад',d=9.)
F.port('стенка капота',LP(frame((250,YV+6.3,1200),(0,1,0),(1,0,0))),'наружная поверхность чехла задней стенки (к салону) X=13,7, +Z назад; сталь стенки X=20',x=13.7); F.port('стенка к водителю',LP(fr(sz(1235.),YM,-1.4)),'лицо облицовки 40 нижней панели (уклон 14°), +Z к водителю; ручка и застёжки выступают до Y≈262 при Z 1130…1240')
F.port('стенка педалей',LP(on38(300,yy(.5),False)),'лицо панели 38 у педалей (Y≈383), +Z к водителю'); F.port('валик акселератора',LP(TVA),'отверстие Ø20 с резиновой втулкой (проход Ø15,6) под валик акселератора в панели 38; центр на 2 мм позади оси порта 12: там валик уже начинает изгиб',d=20.)
F.view=[dict(dir='53,33',ex=1.0,only=','.join(str(i) for i in range(1,80)))]
F.notes+=['Рис. 89: вокруг приёмной трубы глушителя (ось у стенки капота Y≈−340) войлок, утеплитель и обивка вырезаны на 42 мм — на чертеже вырез не показан (допущение); стальной край панели 35 и полка уголка 18 остаются в 7…8 мм от трубы: они закрывают проём в салон','Рис. 89: обивка 19 подогнута на торцы прокладки 11, край панели 35 у борта отогнут к штапику 70.036, нижний уголок 18 доведён от борта до угла капота у водителя (по сечению В–В; длина на чертеже не дана)','Рис. 89: ось петли 42 поднята на 5 мм, почти вровень с верхом чехлов: на разрезе А–А она чуть ниже, но тогда при откидывании чехлы сминаются; теперь средняя панель откидывается на 175° (до сопла обдува) без врезаний','Рис. 89: уголки № 2 приварены снизу к отбортовкам кожухов арок рис. 60; низ щитков передних колёс отнесён до |X|≈575, потому что шина повёрнутого колеса доходит до 559; фартук и планка одинаковы на всех четырёх местах; задние фартуки сдвинуты наружу и вниз — край |Y|=1130 и низ Z=222 по photo_rear_left. На фото задний фартук шире (≈490 мм), но в таблице это одна деталь на четыре места, поэтому ширина 344 осталась',
'Рис. 89: металл капота (каркас, панели 35…40, лючок) — чёрный по фото открытого капота и рабочего места водителя; в каталоге цвет не указан',
'Рис. 89: капот стоит поперёк машины (чертёж, фото открытого капота): задняя панель 35 на X=20, передний рельс X=676, полка 39 до X=985, скруглённый конец с ручкой и застёжками — к водителю, низ на Y=240',
 f'Рис. 89: верх чехлов Z={ZT:.0f} вместо 1580 (HOOD): трубы рис. 13 доходят до Z=1567, панель с чехлом и утеплителем толщиной 34 мм и гайки-барашки требуют Z≥1630; верхнее отверстие уголка 67.084 (Z=1617) и буфер 67.083 (Z=1609) подходят именно к этой высоте, низ окна Z=1653',
 'Рис. 89: уклон скруглённого конца 14° (по чертежу 14…20°): у стенки стоят фильтр тонкой очистки рис. 10 и головка компрессора рис. 45',
 'Рис. 89: сечения А–А, Б–Б, В–В — по схемам чертежа; толщины чехла 10, утеплителя 22, стали 1,2 и простёжка чехлов (по фото) — приняты',
 'Рис. 89: панель 38 (по чертежу шире и косее конца капота) отнесена к водителю до Y=382 и заходит передним краем под профиль 65.007 — закрывает моторный отсек от места водителя; заглушка 36 закрывает уступ между ней и концом капота; прежнее место Y=240 оставляло там просвет',
 'Рис. 89: у педалей (X 438…676) поперечина каркаса продолжена стенкой до настила: на чертеже её нет, но пол там на 119 мм ниже коврика полика',
 'Рис. 89: чертежа брызговиков в каталоге нет; щитки, фартуки с планками и уголки построены по наименованиям и месту в арках (№ 1 — по одному на передних щитках, № 2 — по одному на каждом из шести)']
F.notes+=['Рис. 89: край капота у правого борта (каркас поз. 37 и панель поз. 35) отбортован: лист идёт на 40 мм вниз, под буфером 67.083 — к поясу борта 67.082, зазор 1…2 мм. Раньше там была щель 32 мм, сквозь неё и жалюзи бокового люка было видно улицу. На чертеже у этого края каркаса есть широкая полка, но её форма не видна — это допущение. Подвижные панели капота её не задевают', 'Рис. 89: край панели поз. 38 подведён к щитку приборов вплотную, а у профиля 65.007 отогнут на 6 мм — в щели 2–3 мм был виден низ моторного отсека; допущение']
F.notes+=['Рис. 89: передний край панели поз. 38 отогнут вверх до щитка приборов и закрывает угол между капотом, щитком и боковиной 65.006 — допущение, на чертеже отгиб не показан', 'Рис. 89: панель поз. 35 с чехлом и прокладкой доведена до обшивки борта (Y −1204 и −1182) — раньше между ними была щель 40 мм в моторный отсек; полка нижнего уголка поз. 18 расширена до крышки над КПП (22 мм, у панели 60.047 — 32 мм) — допущение', 'Рис. 89: два отверстия под уголок 67.084 в панели поз. 35 остались без винтов: крепёж этого уголка в каталоге не записан']
F.save()
