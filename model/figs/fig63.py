"""Рис. 63 — передок в сборе с остеклением и вентиляцией.
Приём: детали чертятся плоско в развёртке передка (x=u — поперёк машины, при |u|≤1010 это Y; y — высота Z; z — наружу, 0 = наружная поверхность)
и кладутся на поверхность кузова одной и той же функцией, поэтому панели, пояса, стёкла и резина садятся друг на друга."""
import sys,time; sys.path.insert(0,__import__('os').path.dirname(__import__('os').path.dirname(__import__('os').path.abspath(__file__))))
from registry import *; from layout import *; import layout as LY; from rot import spring_ext; from sheet import *; import sheet as SH; import core; from core import split as pcs
from scipy.interpolate import PchipInterpolator as PCH
F=Fig(63); A=np.array; FR,IN='paint_frame','panel_int'
# ════════ развёртка передка: u → контур кузова в плане ════════
_SY=PCH(CONTOUR[:,1],CONTOUR[:,0]); XS=870.0
def _ol(z):
    """контур в плане на высоте z: полуширина, радиус угла, лук, конец лука, центр угла, осевая точка"""
    w=_SY(np.clip(z,200,2870)); s=np.minimum(1.,w/1100); rc=np.minimum(LY.RC_F(z),.45*w); b=LY.BOW_F(z)*.9025*s; k=2*b/950**2; y=w-rc
    for _ in range(14): y=w-rc+rc*np.sin(np.arctan(k*y))
    f=np.arctan(k*y); xf=LY._XF(z); return w,rc,b,y,w-rc,xf-(b*(y/950)**2+rc*np.cos(f)),xf,f
def _bow(y): c=2*float(LY.BOW_F(1300.))*1e-6; return .5*(y*np.sqrt(1+(c*y)**2)+np.arcsinh(c*y)/c)
def _zone(o,Y0=1010.):
    w,rc,b,yt,yc,xc,xf,f=o; l0=np.where(Y0>yt,0,_bow(yt)-_bow(Y0)); a=np.where(Y0>yt,np.arcsin(np.clip((Y0-yc)/rc,-1,1)),f); a1=np.where(XS>xc,np.arccos(np.clip((XS-xc)/rc,-1,1)),pi/2); l1=l0+rc*(a1-a); return l0,a,l1,l1+np.maximum(xc-XS,0)
def ysurf(x,o):
    """полуширина кузова на станции x: лук, угол или борт"""
    w,rc,b,yt,yc,xc,xf,f=o; q=np.clip((x-xc)/rc,-1,1); return np.where(x>xc+rc*np.cos(f),950*np.sqrt(np.maximum(xf-x,0)/np.maximum(b,1e-9)),np.where(x>xc,yc+rc*np.sqrt(1-q*q),w))
def unroll(US,Y0=1010.):
    """|u|≤Y0 — проекция (u=Y); дальше длина дуги вокруг угла до X=XS (u=US, на каждой высоте доля своей длины); дальше X=XS−(u−US)"""
    def f(u,z):
        u,z=np.broadcast_arrays(A(u,float),A(z,float)); g=np.where(u<0,-1.,1.); a=np.abs(u); o=_ol(z); w,rc,b,yt,yc,xc,xf,_f=o; l0,a0,l1,L=_zone(o,Y0); s=np.clip((a-Y0)/(US-Y0),0,1)*L
        c=lambda y: xc+rc*np.sqrt(np.maximum(1-np.clip((y-yc)/rc,-1,1)**2,0)); X1=np.where(a<=yt,xf-b*(a/950)**2,c(a)); yb=Y0+(yt-Y0)*np.clip(s/np.maximum(l0,1e-9),0,1); ph=a0+(s-l0)/rc
        X=np.where(s<l0,xf-b*(yb/950)**2,np.where(s<=l1,xc+rc*np.cos(ph),xc-(s-l1))); Y=np.where(s<l0,yb,np.where(s<=l1,yc+rc*np.sin(ph),w)); xx=XS-(a-US)
        return np.stack([np.where(a<=Y0,X1,np.where(a<=US,X,xx)),g*np.where(a<=Y0,a,np.where(a<=US,Y,ysurf(xx,o))),z*1.0],-1)
    return f
YU=700.0; UL=1010+float(_zone(_ol(A(1146.)))[3]); UU=YU+float(_zone(_ol(A(2100.)),YU)[3]); FL,FU=unroll(UL),unroll(UU,YU)      # низ (Z<1560) и верх (окна)
FY=unroll(1e4,960.)                                                      # верхняя грань над окнами: просто проекция u=Y (|Y|≤960)
uL=lambda x: UL+XS-x                                                     # u боковой станции X (X≤XS)
uU=lambda x: UU+XS-x
def at_uv(f,u,v,off=0.0,x=(0,1,0)):
    """рамка на поверхности: +Z наружу, +X — влево (по u)"""
    e=.5; p=f(u,v); n=unit(np.cross(f(u+e,v)-f(u-e,v),f(u,v+e)-f(u,v-e))); return frame(p-n*off,n,f(u+e,v)-f(u-e,v) if x is None else x)
def _dp(P,tol):
    """узлы ломаной с отклонением не больше tol"""
    keep={0,len(P)-1}; st=[(0,len(P)-1)]
    while st:
        i,j=st.pop()
        if j-i<2: continue
        u=P[j]-P[i]; w=P[i+1:j]-P[i]; e=np.linalg.norm(w-(w@u)[:,None]*u/(u@u),axis=1); k=int(np.argmax(e))
        if e[k]>tol: m=i+1+k; keep.add(m); st+=[(i,m),(m,j)]
    return sorted(keep)
def _vk(z0,z1,tol=.35): z=np.linspace(z0,z1,240); return z[_dp(np.stack([z,LY._XF(z),_SY(z)],1),tol)]
_fr=[126.*k for k in range(8)]; _oL=_ol(A(1146.)); _side=[XS-20,XS-37,XS-46,XS-56]
_a0,_a1=1010+float(_zone(_oL)[0]),UL; _cu=lambda L: np.array(sorted({round(g*x,3) for x in L for g in(1,-1)}))
_V=np.unique(np.r_[_vk(480,2790,.35),2712,2724,2734,2743,2751]); _US=_cu(_fr[:6]+list(np.linspace(YU,UU,22))+[uU(x) for x in _side]); CUT={FL:[(0,_cu(_fr+[1010]+list(np.linspace(_a0,_a1,17))+[uL(x) for x in _side])),(1,_V)],FU:[(0,_US),(1,_V)],FY:[(0,_cu(_fr[:7]+[787.5,819,850.5,882,913,940,958])),(1,_V)]}      # линии изгиба — общие для всех деталей, поэтому поверхности совпадают
def lay(p,f,mat=FR,sm=.02):
    """плоская деталь → на поверхность передка (x=u, y=высота, z=наружу)"""
    p=p if isinstance(p,Part) else Part(p,mat); e=.05
    def fn(V): u,v=V[:,0],V[:,1]; n=np.cross(f(u+e,v)-f(u-e,v),f(u,v+e)-f(u,v-e)); return f(u,v)+n*(V[:,2]/np.linalg.norm(n,axis=1))[:,None]
    q=SH._warp(p,I(),CUT[f],fn); return SH._mk(q,[(b.simplify(sm),m) for b,m in q.bodies],q.low,q.proxy) if sm else q
def nin(c): return (0,-math.copysign(70.,c[1]),0) if abs(c[1])>1090 and c[0]<1000 else (-70.,0,0)      # вынос приварных деталей: от панели внутрь кузова
def laid(f,*items):
    """сборка из частей, начерченных плоско: (имя, тело|список, материал, вынос в осях машины)"""
    q=[]
    for it in items: n,b,m,e=(tuple(it)+(None,)*4)[:4]; q.append((n,[lay(Part(x,m or FR),f) for x in (b if isinstance(b,(list,tuple)) else [b])],None,e))
    return asm(*q)
GAIKA=lambda b,M=6: (f'Гайка М{M} приварная',b,'zinc',nin)
# — плоские заготовки: off — глубина внутрь —
def slab(cs,o0,o1): return ext(cs,o1-o0,-o1)
def R2(u0,u1,v0,v1,r=0): return rect2(u1-u0,v1-v0,r,((u0+u1)/2,(v0+v1)/2))
def bx(u0,u1,v0,v1,o0,o1): return slab(R2(u0,u1,v0,v1),o0,o1)
def bent2(pts,t,r,side,k=2): return strip2(fillet2(pts,r,False,k) if r else pts,t,0,side=side)      # гнутый лист: k хорд на гиб
def hb(pts,u0,u1,t=2.0,r=2.5,side=1): return on('yz',ext(bent2([(v,-o) for v,o in pts],t,r,side),u1-u0,u0))      # пояс: сечение (высота, глубина)
def vb(pts,v0,v1,t=2.0,r=2.5,side=1): return on('xz',ext(bent2([(u,-o) for u,o in pts],t,r,side),v1-v0,-v1))     # стойка: сечение (u, глубина)
def hole(u,v,d,o0=-20,o1=80,n=None): return cyl(d,o1-o0,-o1,n=n or max(10,seg(d/2))).translate((float(u),float(v),0))
NW={4:(7,3.2),5:(8,4),6:(10,5),8:(13,6.5)}
def wn(M,u,v,off):
    """приварная гайка с изнанки: опорная плоскость на глубине off, уходит внутрь"""
    S,h=NW[M]; return (hexp(S,h,ch=False)-cyl(M*.975,h+2,-1,n=16)).translate((float(u),float(v),-off-h-.04))
mir=lambda s: s.mirror((1,0,0))
# ════════ опорные размеры ════════
XJ=X_SIDE[0]+.5; XA=852.0                                                 # стык с боковиной; середина короба передней стойки (рис. 63 поз. 12/55): стойка стоит за задним краем стекла
XP0,XP1,XP2,XP3=817.0,837.0,867.0,881.0                                   # передняя стойка: задняя полка (под панелью), стенки короба, передняя полка (только ниже окна)
XB,XM=886.0,820.0                                                         # болты боковин бампера (на двух фото X≈887): рядом со стойкой, на планках, приваренных к её коробу; болты кронштейнов зеркал сквозь заднюю полку (белая полоса между резинкой и бортом)
WS=opening('ws_l')[0]; ZW0,ZW1=OPEN['ws_l'][3:5]                          # проём ветрового окна
VT,VB=ZW1+24.0,ZW0-24.0                                                   # верх и низ наружных панелей окна: стыки прикрыты губой уплотнителя (на фото их не видно)
ZSH=ZW0-13.0                                                              # полка подоконного пояса поз. 14
VL,HL=1433.0,508.0; LID0=rrect(-HL,HL,735.0,VL,12)                         # проём моторного люка по фото (docs/oblik.md): верх, полуширина, контур
B14=VL-35.0; BRK=VL+22.0                                                  # подоконный пояс поз. 14: нижняя кромка и перелом (ниже — притвор под уплотнитель люка)
ZGR=(1015.0,1249.0)                                                       # чёрная полоса решёток поз. 25, 27, 33: низ и верх по фото
PW,PJ=748.0,862.0; VW=1460.0                                              # стеклоочиститель, жиклёр омывателя: |Y| — по чертежу рис. 63 (на фото головка с двумя осями |Y| 685…790), высота — по фото (Z 1468 у конца вала)
# ════════ наружные панели ветровых окон (поз. 20, 46), стёкла и уплотнители ════════
PANO=bool(getattr(LY,'WS_PANO',False))                                   # True — панорамные стёкла по чертежу: заходят за угол до передней стойки (X=850); False — плоские в границах OPEN «ws_l»
if PANO: WS=fillet2([(OPEN['ws_l'][1],ZW0),(uU(LY.WS_X),ZW0),(uU(LY.WS_X),ZW1),(OPEN['ws_l'][1],ZW1)],[90,110,110,90])
PEAK=poly2([(-84,VB-1),(-84,VB),(-60,VB+5),(-36,VB+15),(-20,VB+29),(-10,VB+44),(10,VB+44),(20,VB+29),(36,VB+15),(60,VB+5),(84,VB),(84,VB-1)])          # зубец панели поз. 28 между окнами
WCS=CrossSection([WS])
def pan20(ue):
    s=slab(R2(.4,ue,VB+.2,VT-.2)-WCS-PEAK.offset(.35),0,SKIN_T)
    fl=bx(.4,1.4,VB+64,VT-1,.5,41.15)                                      # борт средней стойки
    tab=[union(bx(a,b,VB+1,VB+9,.9,2.15),slab(poly2([(a,VB+2),(a,VB-6),(a+4,VB-9),(b-4,VB-9),(b,VB-6),(b,VB+2)]),1.45,2.15)) for a,b in((92,300),(478,690))]      # язычки под нижние панели
    top=[union(bx(a,b,VT-9,VT-1,.9,2.42),bx(a+3,b-3,VT-2,VT+12,2.1,2.45)) for a,b in((30,330),(380,700),(750,930),(960,1090))]
    fl=diff(fl,[hole(0,v,d,o,60) for v in MI for d,o in((8.4,5),(13.5,35.2))])      # выборка под винты и гайки внутреннего зеркала
    return diff(union(s,fl,tab,top),[cyl(6.6,12,-8,n=12).translate((uU(XM),z+d,0)) for z in ZMR for d in(-16.0,16.0)])
ZMR=(2145.0,1967.0)                                                       # болты кронштейнов наружных зеркал: верхний, нижний (по фото: кронштейны Z 2118…2226 и 1894…1994)
MI=(2478.0,2546.0)                                                        # винты внутреннего зеркала на средней стойке
P20=lay(Part(pan20(uU(XJ)),'paint_body'),FU)
def seal_wide(p):
    """широкая наружная губа только снаружи; внутри губа 9 мм (дальше — пояс и профиль каркаса); у средней стойки губы двух стёкол встречаются по оси"""
    lim=CrossSection([WS]); k=union(ext(lim.offset(80)-lim.offset(9.2),60,-60-SKIN_T-.3),bx(-60,.3,1400,2700,-60,60)); g=lambda L: [(b-k,m) for b,m in L]; return SH._mk(p,g(p.bodies),g(p.low) if p.low else None,None)
G=glazing(WS,tp=SKIN_T+.25,tg=6,face='out',H=17,dg=13,dp=26); G['seal']=named(seal_wide(G['seal']),'Уплотнитель')      # чёрная кайма 46 мм — по фото 40…45
GL={k:lay(p,FU,sm=.08) for k,p in G.items()}
def clip44():
    """накладка на стык замка уплотнителя: пластина с отогнутыми кромками"""
    s=hb([(ZW0-6.5,-4.),(ZW0-6.0,-10.3),(ZW0+13.,-10.3),(ZW0+13.5,-2.)],480,532,.8,1.2,1); return pcs(diff(s^slab(R2(480,532,ZW0-30,ZW0+40,5),-30,10),*[b for b,_ in G['seal'].bodies]))[0]      # кромки упираются в резину по обе стороны замка
P44=lay(Part(clip44(),'paint_black'),FU)      # на фото не выделяется — чёрная, как резина
# ════════ наружные угловые панели (поз. 21, 45) и нижняя панель окна (поз. 28) ════════
def u_of(x,z):
    """u угловой станции X на высоте z (низ)"""
    a=np.linspace(1000,UL+120,900); return float(np.interp(-x,-FL(a,A(float(z)))[:,0],a))
OP=(525.0,1132.0,741.0,1252.0)                                            # проём под решётку и фару: u0,u1,z0,z1
GS=[(1042.0,1224.0),(1042.0,1028.0),(608.0,1224.0),(608.0,1040.0)]        # винты решёток поз. 31 (фото и чертёж): верхние — в полку панели, нижние — в полку кронштейна фары
BS_I,BS_O=[(538.0,v) for v in(790.0,865.0,940.0)],[(1117.0,v) for v in(790.0,865.0,940.0)]      # винты кронштейна фары поз. 22
G44=(602.0,1105.0,1303.0,1413.0); _gr=8.0; S44=(G44[1]-12.5,(G44[2]+G44[3])/2)      # малая решётка: проём по фото (с рамкой Y −590…−1097, Z 1291…1425) и винт в язычке у наружного края
T44=R2(G44[1]-25,G44[1]+3,S44[1]-17,S44[1]+17,5)                         # язычок панели под винт
BUM=[(uL(XB) if XB<=XS else u_of(XB,z),z) for z in(512.0,685.0)]; GB=43.4                                       # болты боковин бампера сквозь стойку
UBM=1050.0                                                                # ближе к люку фартука нет — там утопленная часть бампера; у угла он кончается выше завала бампера, у борта доходит до низа
def pan21(right=False):
    ue=uL(XJ); cs=poly2([(HL+.3,736.2),(UBM,736.2),(UBM,602),(u_of(985,602),602),(u_of(925,497),497),(ue,495.2),(ue,VB-.2),(HL+.3,VB-.2)])-R2(0,HL+15.3,VL-25,VB+9)-R2(*OP,16); line=spline([(470,1270),(700,1270),(1120,1270),(u_of(1050,1282),1282),(u_of(975,1318),1318),(u_of(925,1356),1356),(u_of(893,1384),1384)],4)
    s=press(slab(cs,0,SKIN_T),[bead_path(line,9,-1.8),bead_area(R2(u_of(918,600),uL(XJ+20),470,696,14),-4,8)],SKIN_T,-SKIN_T,trim=cs)
    if right: g=R2(*G44,_gr)-T44; s=diff(s,slab(g,-5,20)); s=union(s,slab(g.offset(.02)-g.offset(-1),.4,9))
    fl=[bx(HL+.3,HL+1.3,736.2,VL-28,.4,27),bx(UBM+4,u_of(985,602)-2,602,603,.4,12),bx(UBM,UBM+1,606,729,.4,10),bx(OP[0],OP[0]+1,760,OP[3]-18,.4,7),bx(543,1114,741,742,.4,10.5),                                        # борта: у люка, низ, кромки проёма
        bx(560,1100,OP[3]-1,OP[3],.4,14),bx(560,1100,OP[3]-19,OP[3],13,14),*[slab(R2(u-16,u+16,v-15,OP[3],4),13,14) for u,v in GS[::2]],bx(1131,1132,758,OP[3]-16,.4,14),bx(1109.4,1132,744,OP[3]-16,13,14)]                            # полки решётки и кронштейна фары
    s=union(s,fl); s=diff(s,bx(UBM-9,u_of(1079,733)+4,732.0,735.5,-2,45),[hole(u,v,6.6,0,20) for u,v in GS[::2]+BS_O],hole(1117,1131,3.2,0,20),hole(PW,VW,25,-5,12),hole(PJ,VW,11,-5,12),[hole(*b,9,-5,20) for b in BUM])
    if right: s=diff(s,hole(*S44,6.6,-5,10,12))
    return asm(('Панель',lay(s,FL),'paint_body'),GAIKA([lay(wn(6,u,v,14),FL) for u,v in GS[::2]+BS_O]+([lay(wn(6,*S44,1),FL)] if right else [])))
P21=pan21(); P45=pan21(True).mirror('y')
HY0=325.0                                                                 # |Y| петель моторного люка (фото)
HB=[(s*HY0+d,VL+36.0) for s in(-1,1) for d in(-16.0,16.0)]               # болты петель люка на кузове
def pan28():
    cs=(R2(-HL-14.7,HL+14.7,VL-25,VB-.2)+PEAK)-CrossSection([LID0]); s=slab(cs,0,SKIN_T); f=slab(R2(-468,468,VL,VL+1),.4,12); lip=[slab((PEAK-PEAK.offset(-1))^R2(-90,90,a,b),.4,o) for a,b,o in((VB+3,ZSH+1.5,2.1),(ZSH+1.4,VB+60,9))]
    return diff(union(s,f,lip),[hole(u,v,7,-5,9) for u,v in HB])
P28=lay(Part(pan28(),'paint_body'),FL)
# ════════ каркас (поз. 11–19, 47–53, 55, 57) — в той же развёртке, глубина off 1…42 ════════
pU=uU(XA); pL=uL(XA); pB=uL(XB)                                                     # передняя стойка: u в верхней и нижней развёртке
def env(u,v0,v1):
    """габарит передней стойки — по нему подрезаются пояса; u — uU(XA) или uL(XA), знак — сторона"""
    c=abs(u)+XA; q=union(bx(c-XP3-.4,c-XP0+.4,v0,v1,1.0,3.6),bx(c-XP2-1.5,c-XP1+1.5,v0,v1,1.0,41.3)); return q if u>0 else mir(q)
def ynut(M,u,v,off,up=False):
    """приварная гайка осью вдоль высоты: под полкой (up — над полкой)"""
    return tf(wn(M,0,0,0),Tr(u,v,-off)@(Rx(-90) if not up else Rx(90)))
yhole=lambda u,v,off,d,h=8: tf(cyl(d,h,-h/2,n=max(10,seg(d/2))),Tr(u,v,-off)@Rx(90))
DB=[(-650.0,32.0),(-300.0,32.0),(300.0,32.0),(650.0,32.0)]                # болты щитка в верхней полке пояса: u, глубина (крайние — у края боковых внутренних панелей окна, |u|<760, чтобы ключ проходил)
WV=(1496.0,1278.0)                                                        # высоты площадок стеклоочистителя: на подоконном и среднем поясах
def wiper_plane():
    """плоскость крепления привода стеклоочистителя (левая сторона): рамки верхней и нижней площадок, +Z — наружу вдоль вала, +X — влево"""
    p=lambda u,v: at_uv(FL,u,v,46.0)[:3,3]; U,L=[(p(PW-45,v)+p(PW+45,v))/2 for v in WV]; e1=unit(p(PW+45,WV[0])-p(PW-45,WV[0])); e2=U-L; e2=unit(e2-e1*(e1@e2)); n=np.cross(e1,e2); return frame(U,n,e1),frame(L,n,e1)
WU,WL=wiper_plane()
def pad(T,v,o,w,h):
    """площадка с двумя гайками М6 строго поперёк вала и рёбрами до пояса"""
    s=diff(ext(rect2(w,h,3),3),[cyl(6.6,9,-3,n=12).translate((x,0,0)) for x in(-45,45)]); nt=[(hexp(10,5,ch=False)-cyl(5.85,9,-2,n=16)).translate((x,0,3.0)) for x in(-45,45)]; rb=[]
    for g in(-1,1): x=g*(w/2-2.5); q=pts_tf(T,[(x+a,y,z) for a in(-1.5,1.5) for y in(-h/2+1,h/2-1) for z in(.2,2.8)]); r=A([at_uv(FL,PW+x+a,v+y,o)[:3,3] for a in(-1.5,1.5) for y in(-h/2+1,h/2-1)]); rb.append(Manifold.hull_points(np.vstack([q,r])))
    return union(tf(s,T),rb),[tf(q,T) for q in nt]
def belt14():
    pr=lambda br,a,b: hb([(B14,42),(B14,28),(br,28),(br,2.2),(ZSH,2.2),(ZSH,42)],a,b,2,3,-1); U0,U1=-486.0,-384.0      # у роликов троса шторки (рис. 20) и по краям, у стеклоочистителей и трубок омывателя, перелом выше
    s=union(pr(1488,-pL+10,-600),pr(BRK,-600.01,U0),pr(1488,U0-.01,U1+.01),pr(BRK,U1,600.01),pr(1488,600,pL-10)); s=diff(s,env(pL,1380,1600),env(-pL,1380,1600))
    s=diff(s,[hole(u,v,7,0,9) for u,v in HB],[hole(g*PW,VW,30,20,35) for g in(-1,1)],[hole(g*PJ,VW,14,20,35) for g in(-1,1)],[yhole(u,ZSH-1,o,6.6) for u,o in DB],[slab(R2(g*HY0-6.5,g*HY0+6.5,VL+25,VL+48,3),-1,6) for g in(-1,1)],bx(-.15,.15,B14-10,ZSH+10,-1,60),[bx(g*(pL-60) if g>0 else -pL,pL if g>0 else -(pL-60),1488.5,ZSH+14,-1,4.3) for g in(-1,1)])      # окна заводки пластин с гайкой (стр. 66) и стык половин по оси
    sh=slab(R2(-22,22,BRK+3.5,ZSH-3,4),4.26,5.9); cg=[diff(slab(R2(g*HY0-34,g*HY0+34,VL+25.5,VL+58,3),4.2,9.2),slab(R2(g*HY0-31.6,g*HY0+31.6,VL+20,VL+56),3,8),slab(R2(g*HY0-26,g*HY0+26,VL+14,VL+48),7,12)) for g in(-1,1)]      # накладка стыка; обоймы, в которых плавают пластины с гайкой
    ear=[slab(CrossSection([fillet2([(g*(pL-62),ZSH+.02),(g*(pL-16.8),ZSH+.02),(g*(pL-16.8),ZSH+72),(g*(pL-34),ZSH+72),(g*(pL-62),ZSH+24)][::g],[0,0,3,14,16][::g],True,5)]),34,36.5) for g in(-1,1)]      # косынки к передним стойкам
    return laid(FL,('Половина пояса',pcs(s)),('Накладка стыка',sh,FR,(-120,0,0)),('Обойма пластины с гайкой',cg,FR,(-120,0,0)),('Косынка стойки',ear,FR,(0,0,80)),('Гайка М6 приварная',[ynut(6,u,ZSH-2.0,o) for u,o in DB],'zinc',(0,0,-60)))
def rail13():
    s=hb([(1482.5,30.8),(1482.5,42),(ZSH-2.1,42),(ZSH-2.1,27)],-1111,1111,1.5,2.5,1); W=[(g*(PW+d),WV[0]) for g in(-1,1) for d in(-45,45)]
    s=diff(s,[hole(u,v,15,36,50) for u,v in W],[box(40,20,13,(g*u,ZSH-2.1,-32),'ccc') for g in(-1,1) for u in(300,650)]); return s
def beltU(v0,v1,o,ua,ub,t=2): return hb([(v0,39),(v0,o),(v1,o),(v1,39)],ua,ub,t,2.5,-1)
def belt15(right=False):
    """пояс средний: швеллер, планка под стеклоочиститель, накладка у передней стойки; справа — кронштейны сигналов"""
    s=diff(beltU(1265.5,1290.5,3.7,556.2,pL-10),env(pL,1200,1350))
    eP=poly2([(pL-92,1262),(pL-20,1262),(pL-20,B14-1),(pL-98,B14-1),(pL-98,B14-18),(pL-78,B14-42),(pL-78,1330),(pL-92,1300)],5); e=union(slab(eP,39.02,41),slab((eP-eP.offset(-1.8))^R2(pL-102,pL-75,1300,1425),28,41)); e=diff(e,[hole(u,v,8.5 if right else 17,30,50) for u,v in TANK]); a=[('Пояс',s),('Косынка стойки',e,FR,(-90,0,0))]
    if right: a+=[('Кронштейн сигнала',[diff(on('yz',ext(bent2([(1270.75,-24),(1270.75,-73),(1222,-73)],3,4,-1),34,u-17)),hole(u,1238,8.6,60,90)) for u in HRN],FR,(0,0,-80))]
    q=laid(FL,*a)
    if not right:      # плоская площадка с двумя гайками под держатель бачка омывателя рис. 62: сама косынка изогнута по обводу
        s_=diff(ext(rect2(62,92,5),2.5),[cyl(6.6,9,-3,n=12).translate((0,y,0)) for y in TKY]); rb=[]
        for g in(-1,1): p=pts_tf(TKP,[(g*29+a,y,z) for a in(-1.2,1.2) for y in(-43,43) for z in(.3,2.4)]); r=A([at_uv(FL,TKU+g*29+a,TKV+y,40.9)[:3,3] for a in(-1.2,1.2) for y in(-43,43)]); rb.append(Manifold.hull_points(np.vstack([p,r])))
        q=q+asm(('Площадка держателя бачка',union(tf(s_,TKP),rb),FR,(-90,0,-40)),('Гайка М6 приварная',[tf(hexp(10,5,ch=False)-cyl(5.85,9,-2,n=16),TKP@Tr(0,y,2.52)) for y in TKY],'zinc',(-40,60,0)))
    return q
HRN=[610.0,850.0]; TKU,TKV,TKY=pL-57,1300.0,(20.0,-20.0); TANK=[(TKU,TKV+y) for y in TKY]; TKP=at_uv(FL,TKU,TKV,57.6)      # держатель бачка омывателя: место, рамка площадки (+Z наружу)
LEGF=[at_uv(FL,590.0,v,41.0) for v in(752,816)]; _w,_g,_b=fast.washer(10),fast.spring_washer(10),fast.bolt(10,25); _h=_w.info['h'],_g.info['h']      # крепление лапы к угольнику рамы рис. 59 (строк крепежа в каталоге нет)
LEGB=asm(('Шайба болта рамы',_w,None,(60,0,0),LEGF),('Шайба пружинная болта рамы',_g,None,(80,0,0),[T@Tr(0,0,_h[0]) for T in LEGF]),('Болт М10 крепления к раме',_b,None,(110,0,0),[T@Tr(0,0,sum(_h)) for T in LEGF]))
def post17():
    """стойка у моторного люка: ступенчатый профиль — притвор под люк, лицевая полка под решётку и кронштейн фары; внизу лапа с двумя отверстиями"""
    s=vb([(UA,60),(UA,28),(HL+1.8,28),(HL+1.8,13.2),(556,13.2),(556,41),(541,41)],735.8,B14-.2,2,3,-1)-bx(440,470,700,872,30.2,80); V=BS_I
    s=diff(s,[hole(u,v,6.6,5,22) for u,v in V],[hole(UB,v,8,20,40) for v in BUF],[tf(cyl(6.6,20,-10,n=10),Tr(UA,v,-46)@Ry(90)) for v in SPR])
    lap=diff(slab(poly2([(543,722),(612,722),(612,846),(560,846),(543,836)],5),41,45),[hole(590,v,11,30,60) for v in(752,816)])
    nx=[tf(wn(6,0,0,0),Tr(UA+2,v,-46)@Ry(-90)) for v in SPR]; ear=tf(diff(plate([(-26,-26),(26,-26),(26,26),(-26,26)],t=4,r=8).bodies[0][0],cyl(20,10,-3)),Tr(*EAR)@Rx(-35)@Ry(180)); web=[hull(box(3,18,20,(UA+3.52,1361,-46),'ccc'),box(3,18,3,(UA+5.6,EAR[1]+6,EAR[2]+7),'ccc'))]      # ребро уха — на стенке стойки
    return laid(FL,('Стойка',s,'paint_body'),('Лапа крепления к раме',lap,FR,(-80,0,0)),('Ухо тяги радиатора',union(ear,*web),FR,(-90,0,-30)),GAIKA(nx+[wn(6,u,v,15.2) for u,v in V]))+LEGB
UA,UB=452.0,465.0                                                        # стенка стойки (к середине машины) и ось буферов на притворе
BUF,SPR=(925.0,765.0),(945.0,1005.0)                                       # гнёзда буферов люка; винты кронштейна газового упора (рис. 64) — высоты
EAR=(482.0,1345.0,-72.0)                                                  # ухо тяги радиатора: u, высота, w
def hat_post(u,v0,v1,o=1.5,w=14.0,f=14.0,d=38.0): return vb([(u-w-f,o),(u-w,o),(u-w,d),(u+w,d),(u+w,o),(u+w+f,o)],v0,v1,2,2.5,-1)
U18=1172.0
def post18(): return laid(FL,('Стойка',hat_post(U18,735.8,1265.1,d=39.0)),('Накладка на пояс',bx(U18-31,U18+31,700,760,41.02,43.0),FR,(-80,0,0)))
def belt19():
    s=diff(hb([(699.5,40.9),(699.5,1.4),(731.7,1.4),(731.7,40.9)],UA+2,pL-10,2,2.5,-1),env(pL,650,760),bx(440,516,690,704,6,50)); return s      # вырез нижней полки под буксирную проушину рамы
MB=[(uU(XM),z+d) for z in ZMR for d in(-16.0,16.0)]                       # болты кронштейнов зеркала: верх, низ
ZP1=ZW1+65.0                                                              # верх стойки: стык с дугой поз. 57
def pillar():
    """передняя стойка: короб-шляпа за задним краем стекла. Задняя полка приварена к панелям, передняя — только ниже окна: в проёме её место занимает уплотнитель. Усилители под зеркало с гайками, планка бампера"""
    x=lambda X: uU(X); BU=float(np.interp(-XB,-FU(np.linspace(1000,UU,400),A(600.))[:,0],np.linspace(1000,UU,400))); s=vb([(x(XP3),1.5),(x(XP2),1.5),(x(XP2),38.2),(x(XP1),38.2),(x(XP1),1.5),(x(XP0),1.5)],486,ZP1,2,2.5,-1); s=diff(s,bx(x(XP3)-2,x(XP0)+9,470,708,0,5.3),bx(x(XP3)-5,x(XP2)+3.5,ZW0-13.5,ZW1+13.5,-1,18.5),bx(x(XP3)-5,x(XP2)+3.5,ZW1+13,ZP1+9,-1,5.0))
    H=[bx(x(XP1)+2.6,x(XP0)-.6,z-34,z+34,3.6,5.6) for z in ZMR]; H2=[bx(x(XP2)+2.1,x(XP1)-2.1,ZSH-30,ZSH+76,34.0,36.6)]; H3=[slab(R2(BU-15,x(XP1)-2,z-16,z+16,4),40.3,GB) for z in(512,685)]; HV=[slab(circ2(15,(BU,z)),1.05,40.25) for z in(512,685)]
    hm=[hole(u,v,6.6,-5,8) for u,v in MB]; hb_=[hole(BU,z,9,-9,60) for z in(512,685)]; D=lambda b: diff(b,hm,hb_)
    return laid(FU,('Стойка',D(s)),('Усилитель кронштейна зеркала',[D(b) for b in H],FR,(-60,0,0)),('Усилитель под косынку пояса',H2,FR,(-60,0,0)),('Планка болта бампера',[D(b) for b in H3],FR,(-60,0,0)),('Втулка распорная',[D(b) for b in HV],FR,(-30,-25,0)),GAIKA([wn(6,u,v,5.6) for u,v in MB]))
def gus(right_leg,o,g):
    """косынка: прямой угол в (u0, низ пояса), катет вдоль пояса g·right_leg, вниз 96; отбортовка по гипотенузе"""
    u0=556.2 if g>0 else UA-.2; q=arc_path((u0+g*right_leg,B14-9,0),(u0+g*9,B14-96,0),16,(-g,1,0),5)[:,:2]; P=[(u0,B14-.4),(u0+g*right_leg,B14-.4)]+[tuple(p) for p in q]+[(u0,B14-96)]
    e=strip2(q,1.6,side=-g); return union(slab(poly2(P),o,o+2),slab(e^poly2(P),o,o+12))
def pads(p,q,sides=(1,)):
    """добавить к поясу площадки стеклоочистителя с гайками"""
    b,nt=q; b=diff(b,p.bodies[0][0]); m=lambda x,g: x if g>0 else x.mirror((0,1,0)); return p+asm(('Площадка стеклоочистителя',[m(b,g) for g in sides],FR,(-110,0,0)),('Гайка М6 приварная',[m(x,g) for g in sides for x in nt],'zinc',(-170,0,0)))
PDU,PDL=pad(WU,WV[0],41.3,128,22),pad(WL,WV[1],38.4,142,30); C13=pads(laid(FL,('Усилитель',rail13())),PDU,(1,-1)); C15,C53=pads(belt15(),PDL),pads(belt15(True),PDL).mirror('y')
C14=SH.cut(belt14(),[tf(cyl(6.6,60,-30),t) for t in port(20,'кронштейны роликов винты',default=[])])      # отверстия под винты роликов троса шторки радиатора — там, где их ставит рис. 20
C17=post17(); C18=post18(); C19=lay(belt19(),FL); C12=pillar(); C16,C47=lay(gus(62,27,1),FL),lay(gus(62,31,-1),FL)
def prof11():
    s=hb([(ZW1+14.6,40),(ZW1+14.6,2.5),(ZW1+43,2.5),(ZW1+43,40)],-pU+10,pU-10,2,2.5,-1); s=diff(s,env(pU,2500,2700),env(-pU,2500,2700)); return laid(FU,('Профиль',s),('Планка',[bx(u-22,u+22,ZW1+11,ZW1+47,40.05,42) for u in(-1020,-520,0,520,1020)],FR,(-70,0,0)))
C11=prof11()
PST=port(55,'проход стойка передка',default=[frame((1194,g*14,1505.5),(-.148,0,.989),(0,1,0)) for g in(1,-1)]+[frame((1073,g*24,2601.3),(-.155,0,.988),(0,1,0)) for g in(1,-1)]+[frame((1068.6,g*24,2627.1),(-.155,0,.988),(0,1,0)) for g in(1,-1)])      # жгуты крыши рис. 55 внутри средней стойки: снизу — через полку подоконного пояса, сверху — через обе полки верхнего профиля
C14=SH.cut(C14,[tf(cyl(17,12,-5,n=24),T) for T in PST[:2]]); C11=SH.cut(C11,[tf(cyl(17,12,-5,n=24),T) for T in PST[2:]])
C13=SH.cut(C13,[tf(cyl(25,14,-9,n=24),T) for T in PST[:2]]+[tf(cyl(17,16,-37,n=20),T@Tr(0,0,0)) .translate((-8.5,0,0)) for T in PST[:2]])      # вырезы в кромках полок подоконного усилителя у этих жгутов
# ════════ дуга передка (поз. 57) под стыком с крышей и верхняя наружная панель (поз. 54) ════════
def section(x):
    """поперечное сечение поверхности кузова на станции x (≤930) выше Z 2590: функция y → (точка, нормаль); прямо по формулам обвода"""
    zz=np.linspace(2700,2899,2000); zt=float(np.interp(-x,-LY._XF(zz),zz)); t=np.linspace(0,1,320); z=np.r_[np.linspace(2590,2700,60)[:-1],zt-(zt-2700)*(1-t)**2]; z=z[:-1]; Yf=lambda x_,z_: ysurf(x_,_ol(np.asarray(z_,float))); Y=Yf(x,z); e=.25; zu=np.minimum(z+e,zt); Yx=(Yf(x+e,z)-Yf(x-e,z))/(2*e); Yz=(Yf(x,zu)-Yf(x,z-e))/(zu-z+e)
    N=np.stack([-Yx,np.ones(len(z)),-Yz],1); N/=np.linalg.norm(N,axis=1,keepdims=True); P=np.stack([np.full(len(z),float(x)),Y,z],1); n0=N[-1]*[1,0,1]; P=np.vstack([P,[x,0,zt]]); N=np.vstack([N,n0/np.linalg.norm(n0)])
    Y=P[:,1]; o=np.argsort(Y,kind='stable')
    def f(y):
        a=abs(y); p,n=[A([np.interp(a,Y[o],M[o,k]) for k in range(3)]) for M in(P,N)]; m=A([1,-1 if y<0 else 1,1]); return p*m,unit(n)*m
    return f,P,N
SEC={}
def rib(x,y):
    if x not in SEC: SEC[x]=section(x)
    return SEC[x][0](y)
XD=843.0                                                                  # ось дуги передка поз. 57
def arc_pts(off=0.0,n=16):
    """точки и нормали вдоль поперечного сечения в плоскости передних стоек X=XD: от борта до борта"""
    _,P,N=section(XD); k=int(np.searchsorted(P[:,2],ZP1+3.5)); P,N=P[k:],N[k:]; s_=np.r_[0,np.cumsum(np.linalg.norm(np.diff(P,axis=0),axis=1))]; t=np.r_[np.linspace(0,150,7)[:-1],np.linspace(150,s_[-1],n)]; g=lambda M: np.stack([np.interp(t,s_,M[:,i]) for i in range(3)],1); p,q=g(P),g(N); m=A([1,-1,1]); p,q=np.vstack([p,p[:-1][::-1]*m]),np.vstack([q,q[:-1][::-1]*m]); p,q=p[::-1],q[::-1]; return p-q*off,q
ARCH=port(55,'проход дуга передка',default=[frame((837,g*630.5,2805),(1,0,0),(0,1,0)) for g in(1,-1)])      # как проложены жгуты крыши рис. 55
def arc57():
    P,N=arc_pts(); sec=bent2([(-38,-14),(-2.4,-14),(-2.4,14),(-38,14)],2,2.5,1); s=LY.rail(P,N,sec,b=(1,0,0)); add=[]; ys=[]
    for y in(-1000,-760,-ROOF_BEAM_Y,ROOF_BEAM_Y,760,1000):                 # замыкающие планки; у продольных балок крыши — язычки назад, к стыку
        p,n=rib(XD,y); w=abs(y)==ROOF_BEAM_Y; add.append(tf(box(82 if w else 30,44 if w else 30,2,at=(15,0,0),a='hcl'),frame(p-n*40.05,n,(1,0,0))))
    for g in(1,-1): f=slab(poly2([(pU-13,ZW1+18),(pU+13,ZW1+18),(pU+13,ZP1+36),(pU-13,ZP1+36)],4),40.3,42.3); ys.append(lay(f if g>0 else mir(f),FU))
    s=diff(s,[tf(cyl(24,90,-45,n=24),T) for T in ARCH]); return asm(('Дуга',Part(s,FR)),('Планка крепления',[diff(a,s,box(100,1200,300,(796.8,0,2800),'rcc')) for a in add],FR,(-60,0,-40)),('Язычок к стойке',ys,None,(-60,0,-40)))
C57=arc57()
GZ0=2631.0; GT=lambda u: 2761.0-40*(abs(u)/925.)**2; GE=(960.0,940.0)       # решётка притока по фото: низ прямой, верх дугой; |Y| концов внизу и вверху
LMP=(834.0,2671.0); LMW=(142.0,64.0); LYAW=12.0                             # верхний габарит: |Y|, Z; гнездо под прямоугольный фонарь (на фото вокруг стекла чёрный просвет ≈14); разворот гнезда по обводу, °
LMT=frame(FY(LMP[0],A(LMP[1]))-36.0*A([math.cos(math.radians(LYAW)),math.sin(math.radians(LYAW)),0]),(math.cos(math.radians(LYAW)),math.sin(math.radians(LYAW)),0),(-math.sin(math.radians(LYAW)),math.cos(math.radians(LYAW)),0))      # дно гнезда левого фонаря: +Z наружу, +X к борту, +Y вверх
JC=250.0; JV=(2663.0,2718.0); JU=(JC-27,JC+27)                             # стык решёток; винты по обе стороны стыка: высоты и |Y| — по фото
SLT=(306.0,690.0,2650.0,2726.0)                                           # щели притока в панели поз. 54: две боковые, как на чертеже; середина глухая — белая панель видна между жалюзи
def shell_top(o0,o1):
    """оболочка верха передка с разреженной сеткой (узлы — из layout)"""
    P,N=LY._grid(); z=CONTOUR[:,1]; k0=int(np.searchsorted(z,2500)); R=[k0+i for i in _dp(np.stack([CONTOUR[k0:,0],z[k0:],LY._XF(z[k0:])],1),.25)]; n=P.shape[1]; nf,nc=LY.NF+2*LY.NC,LY.NC; C=[i for i in range(nf) if i<nc or i>=nf-nc or (i-nc)%2==0]+[i for i in range(nf,n) if (i-nf)%4==0]
    G=lambda o: loft(P[R][:,C]-N[R][:,C]*o); return G(o0)-G(o1)
def cap54():
    s=shell_top(0.0,SKIN_T).trim_by_plane((0,0,1),VT+.2).trim_by_plane((1,0,0),XJ-.78)      # край вплотную к панелям крыши рис. 74 (X=814,6): был сквозной шов 0,9 мм
    yz=lambda cs,a,b: prism(cs,'yz',1,(a,b)); c0=rect2(LMW[0]+4,LMW[1]+4,7); B0=BODY(0.0); add=[]; cut_=[]; nt=[]; lx=lambda cs,a,b: tf(ext(cs,b-a,a),LMT)
    for g in(1,-1):
        m=(lambda q: q) if g>0 else (lambda q: q.mirror((1,0)))
        my=(lambda q: q) if g>0 else (lambda q: q.mirror((0,1,0))); cut_+=[yz(m(R2(*SLT,10)),900,1300),my(lx(c0.offset(1.02),-2,200))]; add.append(my(diff(diff(lx(c0.offset(1),-1,200),lx(c0,0,200))^B0,lx(circ2(24)+circ2(5,(-42,0))+circ2(5,(42,0)),-9,3))))
        for u in JU:
            for v in JV: T=at_uv(FY,g*u,v,SKIN_T); cut_.append(tf(cyl(5.4,20,-10),T)); nt.append(tf(wn(5,0,0,0),T@Tr(0,0,.03)))
    Y=np.linspace(-870,870,29); zt=2800-45*(np.abs(Y)/1000.)**2-20*(np.abs(Y)/1000.)**8; bd=lambda h: prism(poly2([(y,z-h) for y,z in zip(Y,zt)]+[(y,z+h) for y,z in zip(Y[::-1],zt[::-1])]),'yz',1,(900,1300))
    ax=lambda w: box(700,w,600,(XJ,0,VT+.3),'lcl'); grv,rdg=shell_top(-.6,.8),shell_top(.95,1.75)      # зиг по верхнему краю лицевой грани и шов по оси: канавка снаружи, валик изнутри
    s=diff(union(diff(s,grv^union(bd(2.2),ax(4))),rdg^union(bd(3.2),ax(9))),cut_).simplify(.05)
    return asm(('Панель',s,'paint_body'),('Гнездо габаритного фонаря',add,'paint_black',(-110,0,0)),GAIKA([diff(q,s) for q in nt],5))
P54=cap54()
# ════════ облицовочные решётки лобовой вентиляции (поз. 39, 41, 42) ════════
def vgrille(u0,u1,a,b,lamp=False):
    """штампованная решётка с тремя продольными щелями под жалюзи (фото): корытце на лицевой грани панели, у винтов — лунки, у крайних — окно верхнего габарита; за щелями боковых — проёмы притока, за средней — белая панель"""
    U=np.linspace(u0,min(u1,GE[1]),41); cs=poly2([(u0,GZ0),(GE[0] if lamp else u1,GZ0)]+[(u,GT(u)) for u in U[::-1]]); cs=cs.offset(-7).offset(7,JoinType.Round,2,24) if lamp else cs
    scr=[(g*u,v) for g in(1,-1) for u in JU for v in JV if u0<g*u<u1]; s=press(ext(cs,1.2,7.2),[Bead(circ2(23,q,16),-7.1,5.5,'flat') for q in scr],1.2,7.2); s=union(s,ext(cs-cs.offset(-1.2),7.2,.5))
    ue=lambda z: 925.*math.sqrt(max(0.,(2761.-z-15)/40.)); rng=lambda z: (max(a,-ue(z)),min(b,ue(z))); ZS=A([JV[0],sum(JV)/2,JV[1]]); sl=[R2(*rng(z),z-6.5,z+6.5,6) for z in ZS]      # три щели, крайние — на уровне винтов: на двух фото сквозь них видна белая панель
    # каждая щель — отогнутая внутрь полка-жалюзи над ней: видно, как на фото, только чёрные полосы и просветы
    lv=[]
    for z in ZS: q=rng(z); lv.append(on('yz',ext(poly2([(z+6.5,8.3),(z+7.7,8.3),(z+2.8,1.6),(z+1.6,1.6)]),q[1]-q[0]-6,q[0]+3)))
    s=diff(s,ext(CrossSection.batch_boolean(sl,OpType.Add),30,-5),[cyl(5.6,30,-10,n=12).translate((*q,0)) for q in scr]); s=union(s,lv)
    if lamp: c=rect2(LMW[0]+2,LMW[1],6,(LMP[0]+1.5,LMP[1])); s=diff(s,ext(c,30,-5)); s=union(s,ext(c.offset(1.4)-c,8.6,1.4))
    return laid(FY,('Решётка',max(s.decompose(),key=lambda q:q.volume()),'plastic_black'))      # решётка чёрная (фото)
G42=vgrille(JC+1.5,GE[0],300.0,730.0,True); G39=G42.mirror('y'); G41=vgrille(-JC+1.5,JC-1.5,-202.0,202.0)
# ════════ внутренние панели окна (поз. 9, 10, 56) ════════
TCS=CrossSection([fillet2([(OPEN['ws_l'][1],ZW0),(uU(XP2+3.4),ZW0),(uU(XP2+3.4),ZW1),(OPEN['ws_l'][1],ZW1)],[90,105,100,90])])      # проём внутренних панелей: сзади — по стенке передней стойки, она стоит за краем стекла
def trim_side():
    ue=uU(XP1-16); cs=poly2([(775,ZW0-1),(905,ZW0-8.6),(ue,ZW0-8.6),(ue,ZW1+13.4),(905,ZW1+13.4),(775,ZW1+1.5),(775,ZW1-.1),(760,2300),(760,1700),(775,ZW0+.1)])-TCS; w=(TCS.offset(1.1)-TCS)^R2(790,1300,1450,2650); w1,w2=w^R2(700,uU(XP2+8),1450,2650),w^R2(uU(XP2+8),1400,1450,2650)
    return union(slab(cs,41.25,42.25),slab(w1,10.9,42.2),slab(w2,20.5,42.2))
def trim_mid():
    cs=R2(-118,118,ZW0-12.4,ZW1+13.4,4)-WCS-WCS.mirror((1,0)); w=((WCS.offset(1.1)-WCS)+(WCS.offset(1.1)-WCS).mirror((1,0)))^R2(-116,116,1450,2650); w=w^cs; s=union(slab(cs,41.25,42.25),slab(w,10.9,42.2)); return diff(s,[hole(u,v,5,30,50) for u in(-92,92) for v in(ZW0-6.5,ZW1+7.5)])
P9=lay(Part(trim_side(),'paint_black'),FU); P10=laid(FU,('Панель',diff(trim_mid(),[hole(0,v,6.6,30,50) for v in MI]),'paint_black'),('Гайка М6 приварная',[tf(wn(6,0,0,0),Tr(0,v,-41.25)@Rx(180)) for v in MI],'zinc',(60,0,0)))
def stop_at(p,n,x=None): n=unit(n); return frame(p,-n,np.cross((0,0,1.),-n) if x is None else x)
STL=stop_at(*side_pt(853.0,2289.33,1,42.25)); STR=stop_at(*front_pt(-1.0,2315.31,42.25)); STLH,STRH=[STL@Tr(0,y,0) for y in(18,-18)],[STR@Tr(x_,y,0) for x_,y in((6.5,12.5),(6.5,-12.5))]      # упоры направляющих шторки рис. 88: левый — на боковой панели, правый — на средней стойке
SC36=lambda T: tf(cyl(3.7,12,-8,n=16),T); P9L,C12L,P10=SH.cut(P9,[SC36(T) for T in STLH]),SH.cut(C12,[SC36(T) for T in STLH]),SH.cut(P10,[SC36(T) for T in STRH])
# ════════ верхняя внутренняя панель (поз. 8) и крышки лобовой вентиляции (поз. 1–7) ════════
def miter_skin(P,t):
    """лист толщиной t по сетке P[ns][nt]: излом вдоль nt — с точной толщиной"""
    P=A(P,float); ds=np.gradient(P,axis=0); seg=P[:,1:]-P[:,:-1]; n=np.cross(.5*(ds[:,1:]+ds[:,:-1]),seg); n/=np.linalg.norm(n,axis=2,keepdims=True); a=np.concatenate([n[:,:1],n],1); b=np.concatenate([n,n[:,-1:]],1); m=(a+b)/(1+(a*b).sum(2,keepdims=True)); return core.skin2(P,P+m*t)
SHV=(ZW1+21.5,ZW1+36.0); SHL=(lambda q: float(np.interp(770.,[np.linalg.norm(at_uv(FU,v,sum(SHV)/2,43.2)[:3,3]-q) for v in np.linspace(700,1100,81)],np.linspace(700,1100,81))))(at_uv(FU,130.,sum(SHV)/2,43.2)[:3,3]); SHU=(-560.0,-210.0,130.0,SHL)                     # гайки М5 полки панели: 130 и SHL — шторка водителя, между ними 770 по прямой
S8=np.unique(np.r_[np.linspace(-1,1,47),-.97,-.94,.94,.97]); _y8e=float(side_pt(847.0,ZW1+40)[0][1])-2; _y8=PCH([0,.86,1],[0,.8*_y8e,_y8e]); yy8=lambda s: math.copysign(float(_y8(abs(s))),s)
def c8(s):
    """сечение панели: полка на профиле 11, наклонная грань, полка под потолком крыши"""
    u=float(s)*uU(XP2+5); y=yy8(float(s)); g=lambda v,o: at_uv(FU,u,v,o)[:3,3]; p,n=rib(847.0,y); q=p-n*44.0; w=min(max((abs(y)-860)/130,0),1); p2,n2=[(1-w)*i+w*j for i,j in zip(rib(803.4,y),rib(840.0,y))]; q2=p2-n2*44.0; q2=q+(q2-q)*(q[0]-(794.25*(1-w)+w*q2[0]))/(q[0]-q2[0]); a,b=g(ZW1+12,43.2),g(ZW1+51,43.2); return [a,b,b+(q-b)*.14+(b-a)*.03,b+(q-b)*.5,b+(q-b)*.93,q,q2]
P8g=A([c8(s) for s in S8]); P8s=miter_skin(P8g,1.0)
def t8(y):
    """рамка у середины проёма вентиляции: +X по +Y машины, +Y вверх по склону, +Z — в полость, к наружной панели"""
    s=float(np.interp(abs(y),_y8(np.linspace(0,1,200)),np.linspace(0,1,200)))*(1 if y>0 else -1); P=A(c8(s)); a,b=P[2],P[4]; d=A(c8(s+.02))[3]-A(c8(s-.02))[3]; v=unit(b-a); z=np.cross(d,v); z=z if z[0]>0 else -z; o=(a+b)/2; return frame(o,z,d)
V8=[t8(g*515.0) for g in(1,-1)]
OW,OH,HY=292.0,92.0,66.0                                                          # проём крышки
def rim8():
    """плоская рамка проёма: дно на 8 мм в полость, бортик к панели"""
    o=rect2(352,150,12); i=rect2(OW,OH,8)+rect2(62,24,5,(-68,-OH/2)); return union(ext(o-i,1,8),ext(o.offset(1)-o,30,-21)),ext(o.offset(.5),60,-30)
def panel8():
    r,c=rim8(); s=P8s; k=1; thick=miter_skin(P8g,60.0)
    if inter(thick,tf(cyl(8,8,20),V8[0])).is_empty(): k=-1; thick=miter_skin(P8g,-60.0)
    Yb=lambda y,w: box(900,w,900,(700,y,2300),'lcl'); J=(-790.0,0.0,790.0); o=(1.0 if k>0 else 0.0)      # стыки листов: канавка со стороны салона, полоса-накладка со стороны полости
    if k<0: raise SystemExit('панель 8: лист построен в сторону салона')
    s=diff(s,[Yb(y,.3) for y in J]); s2=(miter_skin(P8g,2.0)-miter_skin(P8g,1.02)); nk=[s2^Yb(y,16).trim_by_plane((0,0,1),ZW1+49) for y in J]; pl=[q for g in(-1,1) for q in pcs(diff(s2^box(400,14,900,(870,g*515,ZW1+51),'lcl'),[tf(c,T) for T in V8])) if q.volume()>300]; rm=[]
    s=diff(s,[tf(c,T) for T in V8]); rm=[tf(r,T)^union(thick,P8s) for T in V8]; nk=[pcs(diff(q,rm,[tf(c,T) for T in V8]))[0] for q in nk]
    hd=[tf(cyl(5.4,9,3,n=12),T@Tr(x,HY,0)) for T in V8 for x in(-75,75)]+[tf(cyl(5.3,8,-4,n=12),at_uv(FU,u,v,43)) for u in SHU for v in SHV]; nt=[tf(wn(5,0,0,0),at_uv(FU,u,v,42.2)@Rx(180)) for u in SHU for v in SHV]+[tf(wn(5,0,0,0),T@Tr(x,HY,8.0)) for T in V8 for x in(-75,75)]
    return asm(('Лист',pcs(diff(s,hd))[:4],IN),('Накладка стыка',nk,IN,(90,0,60)),('Планка усиления',pl,IN,(90,0,60)),('Рамка проёма крышки',[diff(q,hd) for q in rm],IN,(60,0,110)),('Гайка М5 приварная',nt,'zinc',lambda c_: (90,0,60) if c_[2]<ZW1+42 else (90,0,190)))
def _pas8(Y):
    """проход жгута крыши через наклонную грань панели у средней стойки: +Z в полость"""
    q=min((t8(math.copysign(y,Y))@Tr(0,-6,0) for y in np.linspace(20,120,201)),key=lambda T: abs(T[1,3]-Y)); return q
PAS8=[_pas8(60.0),_pas8(-60.0)]
P8=panel8()      # отверстий под жгуты крыши здесь нет: рис. 55 проходит стороной (через 63.006 и дугу 63.065), а пустые дыры белели перед глазами водителя
# — крышка в осях проёма (z=8 — плоскость рамки снизу) —
PV=(51.0,20.0); HK=(66.0,37.0); PN=(-16.0,9.5)                            # ось поворота крышки (y,z), зацеп пружины на держателе, палец пружины на крышке
def holder5():
    """держатель пружин: планка с двумя парами ушек — ось крышки и зацеп пружины"""
    b=diff(ext(rect2(196,18,5,(0,HY)),1.5,9),[cyl(5.6,9,5,n=12).translate((x,HY,0)) for x in(-75,75)]); y0=HY; e=[]
    for x in(-58,56.5): e.append(diff(on('yz',ext(poly2([(y0-9,9),(y0+9,9),(HK[0]+5,HK[1]+6),(HK[0]-6,HK[1]+6),(PV[0]-6,PV[1]+7),(PV[0]-7,PV[1]-4)],3),1.5,x)),on('yz',cyl(3.6,9,x-4,n=10)).translate((0,*PV)),on('yz',cyl(3.0,9,x-4,n=8)).translate((0,HK[0]-1,HK[1]+1))))
    return asm(('Планка',b,'zinc'),('Ушко',[diff(q,b) for q in e],'zinc',(0,0,40)),h=1.5)
def lid6():
    """крышка: плоский лист с бортом, ушки оси и пальцы пружин, язычок-ручка в вырезе проёма"""
    p=flanged(338,134,1.2,7,8,1.5,mat=IN).bodies[0][0].translate((0,-5,-2.4)); e=[]
    for x in(-52.5,51.0): e.append(diff(on('yz',ext(poly2([(26,-1.3),(44,-1.3),(PV[0]+5,PV[1]-3),(PV[0]+5,PV[1]+5),(PV[0]-5,PV[1]+5),(30,9)],2.5),1.5,x)),on('yz',cyl(3.6,9,x-4,n=10)).translate((0,*PV)))); e.append(diff(on('yz',ext(poly2([(PN[0]-9,-1.3),(PN[0]+9,-1.3),(PN[0]+5,PN[1]+4.5),(PN[0]-5,PN[1]+4.5)],2),1.5,x+(9 if x<0 else -9))),on('yz',cyl(3.6,9,x+(9 if x<0 else -9)-4,n=10)).translate((0,*PN))))
    k=hb([(-OH/2-14,-1.0),(-OH/2-14,13.0),(-OH/2+2,17.0)],-90,-46,1.2,2,-1); return asm(('Крышка',p,IN),('Ушко оси',[diff(q,p) for q in e[::2]],'zinc',(0,0,45)),('Ушко пружины',[diff(q,p) for q in e[1::2]],'zinc',(0,0,45)),('Ручка',diff(k,p),IN,(0,-35,-20)))
HLD,LID=holder5(),lid6(); SEAL7=seal_frame(rect2(322,117,8,(0,-6.5)),'D',z=-1.15,w=11,h=9.1)
SP8=(-47.0,47.0); ls=math.hypot(HK[0]-1-PN[0],HK[1]+1-PN[1]); SPR8=spring_ext(10,1.4,ls,19,hook='loop')
CO32,CO20=F.P(10,hole_l=17),F.P(9,hole_l=10)
# ════════ кронштейны (поз. 25, 29) и панели крепления фар (поз. 26, 30) ════════
XR=1163.0; ZF,YH=875.0,759.0; YL_,ZT_,ZD_=1007.0,908.0,822.0               # плоскость крепления фары (X) и центры фары и фонарей — по фото (симметричные точки: стекло фары X≈1175, фонарей X≈1100); 8 мм вперёд — чтобы чаша фары не задевала рулевой механизм
PYAW=14.0; PDEP=34.0                                                      # карман фонарей развёрнут по обводу угла, °; глубина
def pocket(z,d=PDEP):
    """рамка на дне кармана фонарей (левая сторона): +Z наружу по нормали кармана, +X к борту, +Y вверх"""
    a=math.radians(PYAW); n=A([math.cos(a),math.sin(a),0]); return frame(FL(YL_,A(865.))+A([0,0,z-865.])-n*d,n,(-n[1],n[0],0))
F.notes.append('Рис. 63: глубина коробки кронштейна фары (поз. 25, 29) 62 мм принята: на чертеже размера нет, глубже мешают рулевой механизм рис. 36 и шланг сцепления рис. 22')
D25=62.0                                                                 # глубина коробки кронштейна фары: за ней (X<1115) — рулевой механизм рис. 36, шланг сцепления 22.049 и кожух колонки 39.007
UF=630.0                                                                 # внутренний край окна кронштейна у рамки: здесь проходит наклонная стенка панели фары (поз. 26); глубже стенка коробки отходит к u=642, от шлангов рис. 39
def bracket25():
    """коробчатый кронштейн: рамка с полками под винты, наклонные стенки, задняя стенка с отверстиями, усилитель-перегородка"""
    fcs=R2(HL+9,1130,743.5,1000,8)+R2(557.5,1108,900,1017,6)+CrossSection.batch_boolean([R2(u-17,u+17,990,v+14,5) for u,v in GS[1::2]],OpType.Add); fl=slab(fcs-R2(UF,1107,700,1002,9),10.9,12.9)
    i0,i1=R2(642,1107,745.3,1002,7),R2(688,1000,802,988,8); w=1.8; iF=R2(UF,1107,745.3,1002,7); bd=lambda c,d,z0,z1: union(hull(slab(iF.offset(d),10.9-z0,11),slab(c(0),29.8,30)),hull(slab(c(0),29.8,30),slab(c(1),D25+z1-.1,D25+z1))); ou=bd(lambda k:(i0,i1)[k].offset(w),w,0,w); inn=bd(lambda k:(i0,i1)[k],0,.5,0); s=union(fl,diff(ou,inn)); s=pcs(s)[0]
    dv=union(slab(R2(900,902,745,1004),29,D25+.5),slab(R2(914,916,745,1004),29,D25+.5),slab(R2(900,916,745,1004),29,31))^inn; rib=[hull(bx(u,u+2,744,750,29,33),bx(u,u+2,744,770,D25-8,D25+1),bx(u,u+2,790,800,D25-8,D25+1)) for u in(700,840)]
    hb4=[(YH+11+95*math.cos(math.radians(a)),870+80*math.sin(math.radians(a))) for a in(35,145,215,325)]
    B0,B1=D25-10,D25+10; H=[hole(YH+11,870,156,B0,B1)]+[hole(u,v,6,B0,B1) for u,v in hb4 if 805<v<986]+[hole(u,v,6.6,5,22) for u,v in BS_I+BS_O+GS[1::2]]+[hole(872,976,9,B0,B1)]; s=diff(s,H); ribs=[pcs(diff(r,inn,ou))[0] for r in rib]
    return laid(FL,('Кронштейн',s),('Перегородка',diff(dv,H),FR,(110,0,0)),('Усилитель',ribs,FR,(-60,0,-60)),GAIKA([wn(6,*q,12.9) for q in GS[1::2]]))
B25=bracket25()
def gnd55(row):
    """саморезы «массы» проводов рис. 55 — тела, чтобы под них были отверстия"""
    try: D=load(55)
    except FileNotFoundError: return []
    return [Manifold(Mesh(*D['parts'][i]['bodies'][k][:2])).transform(np.asarray(T,float)[:3]) for u,i,T,_ in D['inst'] if u==f'55.{row:03d}' for k,q in enumerate(D['parts'][i]['sub'] or []) if 'Саморез' in q[1]]
LH=[tf(cyl(36,60,-75,n=28),pocket(z)) for z in(ZT_,ZD_)]; B25,B29=SH.cut(B25,LH+gnd55(49)),SH.cut(B25.mirror('y'),[q.mirror((0,1,0)) for q in LH]+gnd55(49))      # в задней стенке, как на чертеже, два отверстия против вводов фонарей — под их провода
def ring_wall(Pf,Pb,c,t):
    """стенка между двумя замкнутыми линиями с одинаковым числом точек: толщина t — наружу от середины c"""
    o=lambda P: (P-c)*[0,1,1]; e=lambda P: P+t*o(P)/np.linalg.norm(o(P),axis=1,keepdims=True); Q=[Pf,Pb,e(Pf),e(Pb)]; n=len(Pf); return union([Manifold.hull_points(np.vstack([[q[i],q[(i+1)%n]] for q in Q])) for i in range(n)])      # по звеньям: площадка фары у люка утоплена, у угла выступает — знак высоты меняется
def rr_pts(w,h,r,c,k=6):
    """точки скруглённого прямоугольника (Y,Z): одинаковое число при любых размерах"""
    return A([(c[0]+sx*(w/2-r)+r*math.cos(math.radians(a)),c[1]+sy*(h/2-r)+r*math.sin(math.radians(a))) for sx,sy,a0 in((1,1,0),(-1,1,90),(-1,-1,180),(1,-1,270)) for a in np.linspace(a0,a0+90,k)])
def panel26():
    """панель крепления фары: плоская площадка под фару поперёк машины — у люка утоплена, у угла выступает над обводом; карман под два фонаря, развёрнутый по углу кузова, с перемычкой"""
    cs=R2(HL+19,1130,743.5,1012.5,10); p=union(slab(cs,0,1.2),slab(cs-cs.offset(-1.2),.6,10.6)); w=lay(Part(p,'paint_black'),FL).bodies[0][0]; X=lambda cs,x0,x1: prism(cs,'yz',1,(x0,x1)); SF=lambda Q,o=0.: A([(front_x(z,y)-o,y,z) for y,z in Q])
    q0,q1=rr_pts(262,240,40,(YH-1,ZF+2)),rr_pts(218,218,96,(YH,ZF)); c=A([XR,YH,ZF]); f0=SF(q0); f1=np.c_[np.full(len(q1),XR),q1]; wa=union(ring_wall(f0-[.3,0,0],f1-[.6,0,0],c,1.2),X(CrossSection([q1]),XR-1.2,XR)); w=diff(w,X(CrossSection([q0]),1050,1300))
    T=pocket(865.); b1=rr_pts(146,226,10,(0,0)); b0=rr_pts(152,232,12,(0,0)); n=T[:3,2]
    def onto(q):
        """точка кармана на обводе вдоль нормали кармана"""
        o=(T@A([q[0],q[1],0,1]))[:3]; t=PDEP
        for _ in range(12): r=o+n*t; t-=(r[0]-front_x(r[2],r[1]))/n[0]*.8
        return o+n*t
    g0=A([onto(q) for q in b0]); g1=(np.c_[b1,np.zeros(len(b1)),np.ones(len(b1))]@T.T)[:,:3]; o_=lambda P: (P-T[:3,3]); lat=lambda P: (lambda v: v/np.linalg.norm(v,axis=1,keepdims=True))(o_(P)-np.outer(o_(P)@n,n)); wb=core.skin2(np.stack([g0,g1-n*1.2],1),np.stack([g0+1.2*lat(g0),g1-n*1.2+1.2*lat(g1)],1),closed_u=True)
    w=diff(w,tf(ext(CrossSection([b0]),120,-20),T)); lx=lambda cs,a,b: tf(ext(cs,b-a,a),T); fb=lx(CrossSection([b1]),-1.2,0); sb=lx(rect2(145.6,3,0,(0,0)),-.5,16)
    c8=[(YH+99.9*math.cos(math.radians(k)),ZF+99.9*math.sin(math.radians(k))) for k in np.arange(22.5,360,45)]+[(YH+97.4*math.cos(math.radians(200)),ZF+97.4*math.sin(math.radians(200)))]
    s=union(w,wa,wb,fb,sb); return diff(s,X(circ2(176,(YH,ZF)),1050,XR+5),[X(circ2(5,c,10),1100,XR+5) for c in c8],X(circ2(10.6,(YH,ZF+97.4),20),1100,XR+5),[lx(circ2(26,(0,z-865.),16)+circ2(4.4,(-42,z-865.),8)+circ2(4.4,(42,z-865.),8),-5,3) for z in(ZT_,ZD_)])
HM4=[(99.9*math.cos(math.radians(a)),99.9*math.sin(math.radians(a))) for a in(67.5,112.5,247.5,292.5)]      # винты М4×22 фланца фары рис. 54
P26=asm(('Панель',panel26(),'paint_black'),('Гайка М4 приварная',[tf(wn(4,0,0,0),frame((XR-1.2,YH+a,ZF+b),(1,0,0),(0,1,0))) for a,b in HM4],'zinc',(-60,0,0))); P30=P26.mirror('y')      # облицовка чёрная — фото передка; правая — зеркало левой
# ════════ решётки передка (поз. 27, 33, 44) ════════
def cells(a0,a1,b0,b1,n,m,z1):
    """ячейки литой решётки: n×m окон с уклоном стенок, посередине каждого — тонкое ребро, утопленное от лица (чертёж 64); на глаз — вдвое больше окон 2:1, как на фото"""
    pu,pv=(a1-a0)/n,(b1-b0)/m; C=[]; w=pu/2-6.2
    for i in range(n):
        for j in range(m):
            y=b0+(j+.5)*pv; xm=a0+(i+.5)*pu; C.append(slab(R2(xm-6,xm+6,y-pv/2+4.2,y+pv/2-4.2),-8.3,-4.2))
            for g in(-1,1): q=lambda d: rect2(w-d,pv-8-d*.8,0,(xm+g*(w/2+1.5),y)); C.append(hull(slab(q(0),-8.2,-8.1),slab(q(6),z1,z1+.1)))
    return C
def grille27():
    """литая решётка: 5×7 двойных ячеек; стенки ячеек с уклоном; бобышки винтов утоплены"""
    u0,u1,(v0,v1)=HL+4,1128,ZGR; ue=OP[0]+2.6; s=union(bx(ue,u1-.4,v0,v1,-3,9),bx(u0,u1,v0,v1,-8,-.25)); s=diff(s,cells(u0+10,1093.0,v0+12,v1-25,5,7,9.3)); bo=[(GS[0],12.85),(GS[1],10.75),(GS[2],12.85),(GS[3],10.75)]; s=union(s,[cyl(17,b+7.9,-b,n=20).translate((*q,0)) for q,b in bo],cyl(12,12.85+7.9,-12.85,n=16).translate((1117.0,1131.0,0))); s=diff(s,bx(400,ue-1.2,900,1300,.2,40))
    return diff(s,[hole(*q,6.6,-20,30) for q,_ in bo],[hole(*q,13.6,-20,4) for q,_ in bo],hole(1117,1131,4.3,-20,30),hole(1117,1131,8.8,-20,5))
G27=lay(Part(grille27(),'plastic_black'),FL); G33=G27.mirror('y')
def grille44():
    """решётка с вертикальными наклонными перьями на весь проём; рамка лежит на панели, борт входит в проём, зацеп у люка и винт у наружного края"""
    u0,u1,v0,v1=G44; vm=S44[1]; fr_=R2(u0-12,u1+12,v0-12,v1+12,12); inn=R2(u0+2.6,u1-2.6,v0+2.6,v1-2.6,_gr-2); blk=T44.offset(3); a,b=u0+11.6,u1-13.0; fld=R2(a,b,v0+5.6,v1-5.6,3)-T44.offset(6); n=12; w=(b-a)/n
    s=union(slab(fr_-fld,-6,-.1),slab(inn-fld-blk,-.2,8.4)); sh=lambda i,d,o0,o1: bx(a+w*i-2+d,a+w*i+2+d,v0+5,v1-5,o0,o1); rb=[hull(sh(i,0,-5.2,-5.1),sh(i,10,8.3,8.4)) for i in range(1,n)]
    s=union(s,[r-slab(T44.offset(4),-20,20) for r in rb],bx(u0-9,u0+6,vm-21,vm+21,9.5,11.5),bx(u0+3,u0+6,vm-21,vm+21,8,11.5)); return diff(s,hole(*S44,6.6,-9,9))
G44P=lay(Part(grille44(),'plastic_black'),FL).mirror('y')
# ════════ заслонка обдува ног водителя (строка 32) — в глухой стенке 60.033 слева от колонки руля (photo_pedals.jpg) ════════
TD=port(60,'заслонка обдува',default=[frame((1016.8,832.0,1061.0),(-128,-34,0),(0,0,1))])[0]
def flap32():
    """рамка 104×134 с восемью вертикальными пластинами, за ней сдвижная заслонка с такими же окнами, барашек на винте сдвигает её вбок; закрыто. Оси рамки: x вверх, y — вправо по стенке (к колонке), z — в кабину"""
    H,W=104.0,134.0; n=8; pt_=(W-22)/n; yc=[-W/2+11+pt_*(k+.5) for k in range(n)]; sl=lambda dy,w,h: CrossSection.batch_boolean([slot2(h,w,0,(0,y+dy)) for y in yc],OpType.Add)
    pl=rect2(H,W,5); face=ext(pl-sl(0,6.6,76)-slot2(24,6.4,90,(0,yc[5]-pt_/2)),1.2,5.2)                                 # лист с окнами и пазом под винт барашка
    rib=union([hull(ext(slot2(80,6.4,0,(0,y)),.05,6.3),ext(slot2(77,3.0,0,(0,y)),.05,8.4)) for y in [q+pt_/2 for q in yc[:-1]]])-tf(cyl(27,20,0),Tr(0,yc[5]-pt_/2,0))
    wall=ext(pl-pl.offset(-1.2),9.0,-2.6); K=union(m for _,_,m in placed(60,[33])) if False else None
    skin_=[m for _,_,m in placed(60,[33],TD)]; box_=wall-union(skin_+[skin_[0].translate((0,0,-1.6))]) if skin_ else wall; box_=max(box_.decompose(),key=lambda q:q.volume())
    fr0=union(face,rib,box_)
    gd=[ext(rect2(5,W-26,0,(sg*45.0,0)),1.0,1.6)+ext(rect2(1.0,W-26,0,(sg*43.0,0)),3.7,1.6) for sg in(-1,1)]; gd=[q for q in gd]
    sh=ext(rect2(84.0,W-26,3)-sl(pt_/2,6.0,72)-circ2(5.2,(0,yc[5]-pt_/2)),1.2,3.6)                                       # окна сдвинуты на полшага — закрыто
    y0=yc[5]-pt_/2; Tk=Tr(0,y0,0); bolt=tf(union(cyl(8.6,2.0,1.5,n=16),cyl(5,20,3.2,n=16)),Tk)
    kn=union(cyl(13,3.0,6.6,n=20),rev([(0,9.4),(10.5,9.4),(12.5,11.5),(12.5,19.5),(10.5,21.8),(0,21.8)],36)-union([cyl(5.4,14,10.2,n=12).translate((14.6*math.cos(a),14.6*math.sin(a),0)) for a in np.arange(6)*pi/3]),*[tf(box(16,3.6,12,(6,0,10.4),'lcl'),Rz(a)) for a in(30,150,270)]); kn=tf(diff(kn,cyl(5.05,24,2,n=16)),Tk)
    return Part([(b.transform(TD[:3,:4]),*r) for b,*r in asm(('Рамка',fr0,'paint_black'),('Кронштейн рамки',gd,'paint_black',(0,0,-25)),('Заслонка',sh,'paint_black',(0,0,-45)),('Ось',bolt,'steel',(0,0,-75)),('Ручка',kn,'plastic_black',(0,0,60))).bodies]) if False else asm(('Рамка',fr0,'paint_black'),('Кронштейн рамки',gd,'paint_black',(0,0,-25)),('Заслонка',sh,'paint_black',(0,0,-45)),('Ось',bolt,'steel',(0,0,-75)),('Ручка',kn,'plastic_black',(0,0,60)))
Z32=flap32()
PN66=asm(('Пластина',plate(rect2(30,29,3,(0,4.8)),t=3,holes=[(0,0,6.6)],mat='steel').bodies[0][0].translate((0,0,-3)),'zinc'),('Гайка М6',fast.nut(6,kind='weld').bodies[0][0].translate((0,0,-8.02)),'zinc',(0,0,-30)),h=3)
# ════════ сборка: выносы сняты с чертежа (вид ≈ 44°, 19°) ════════
E20,E46=(1241,107,-236),(1241,-107,-236); E21,E45=(1035,0,-483),(1230,0,-348); E25,E29=(1125,0,-510),(1230,0,-348); E26,E30=(1556,0,-612),(1815,0,-438); E27,E33=(1478,0,-342),(1716,0,-367); E44=(1805,0,-315); E54=(1334,0,-17)
E41,E42,E39=(3781,0,695),(3781,100,695),(3781,-108,695); ES,EG=(4806,95,572),(4621,93,763); ED=(-1210,0,566); mY=lambda e: (e[0],-e[1],e[2]); ad=lambda e,*d: tuple(A(e,float)+A(d,float))
for a,b,p,ea,eb in((24,54,P20,E20,E46),(16,63,C12,(0,0,0),(0,0,0)),(21,56,C17,(0,0,0),(0,0,0)),(22,60,C18,(0,0,0),(0,0,0)),(23,59,C19,(0,0,0),(0,0,0)),(20,58,C16,(0,0,0),(0,0,0)),(55,57,C47,(0,0,0),(0,0,0)),(40,41,GL['seal'],ES,mY(ES)),(46,45,GL['glass'],EG,mY(EG)),(13,64,P9,(-1440,0,-57),(-1026,0,153))):
    F.add(a,P9L if a==13 else C12L if a==16 else p,ex=ea); F.add(b,p.mirror('y'),ex=eb)                          # левая деталь и её зеркало
F.add(25,P21,ex=E21); F.add(53,P45,ex=E45); F.add(33,P28,ex=(1395,0,-528)); F.add(62,P54,ex=E54); F.add(18,C14); F.add(17,C13,ex=(-1094,0,0)); F.add(19,C15); F.add(61,C53); F.add(15,C11); F.add(65,C57); F.add(14,P10,ex=(-900,0,112)); F.add(11,P8,ex=(-1000,0,312))
F.add(29,B25,ex=E25); F.add(34,B29,ex=E29); F.add(30,P26,ex=E26); F.add(35,P30,ex=E30); F.add(31,G27,ex=E27); F.add(38,G33,ex=E33); F.add(52,G44P,ex=E44); F.add(49,G41,ex=E41); F.add(50,G42,ex=E42); F.add(47,G39,ex=E39); F.add(32,Z32,TD,ex=(-420,0,-90))
for g,k in((1,0),(-1,1)):
    q=(lambda p: p) if g>0 else (lambda p: p.mirror('y')); F.add(42,q(GL['lock']),ex=ad(ES if g>0 else mY(ES),130,0,10)); F.add(44,q(P44),ex=ad(ES if g>0 else mY(ES),260,0,20))
# — крышки лобовой вентиляции —
for T in V8:
    with F.sub(T):
        Ri=T[:3,:3].T; e=Ri@A(ED,float); F.add(6,LID,ex=e); F.add(7,SEAL7,ex=e+(0,0,14)); F.add(5,HLD,ex=e+Ri@A((-35,0,105.))); F.add(4,F.P(4),[Tr(x,HY,10.5) for x in(-75,75)],ex=e+Ri@A((-60,0,165.)))
        for g,x in zip((-1,1),SP8):
            F.add(8,SPR8,along((x,*PN),(x,HK[0]-1,HK[1]+1),(1,0,0))[0],ex=e+(0,0,26)); F.add(10,CO32,frame((g*62,*PV),(0,0,1),(-g,0,0)),ex=e+(g*26,0,20)); F.add(9,CO20,frame((g*36.0,*PN),(0,0,1),(g,0,0)),ex=e+(-g*24,0,20))
# — крепёж —
mT=lambda T: Mir('y')@T@Mir('x')
def fast_at(f,u,v,off): T=at_uv(f,u,v,off); return [T,mT(T)]
for u,v in BS_I+BS_O:
    for T,e in zip(fast_at(FL,u,v,10.88),(ad(E25,90,0,0),ad(E29,90,0,0))): F.bolt_up(T,2,top=[27,28,26],ex=e)
for (u,v),o in zip(GS,(3.98,)*4):
    for T,e in zip(fast_at(FL,u,v,o),(ad(E27,60,0,0),ad(E33,60,0,0))): F.bolt_up(T,8,top=[37,36],ex=e)
for T,e in zip(fast_at(FL,1117,1131,4.98),(ad(E27,110,0,0),ad(E33,110,0,0))): F.add(39,F.P(39),T,ex=e)
for u in JU:
    for v in JV:
        for g in(1,-1): F.add(48,F.P(48),at_uv(FY,g*u,v,-1.38),ex=ad(E41 if u<JC else (E42 if g>0 else E39),110,0,0))
F.add(51,F.P(51),at_uv(FL,-S44[0],S44[1],-6.02),ex=ad(E44,120,-20,0))
F.add(66,PN66,[at_uv(FL,u,v,4.3) for u,v in HB],ex=(-120,0,0))
F.skip(1,'ASM',of=[18,24,25,33,53,54,62]); F.skip(3,'ASM',of=[15,16,17,18,19,21,23,56,63,65]); F.skip(43,'ALT',of=42,note='НТ-8 — взаимозаменяемый профиль замка, поставлен ПР-028')
# ════════ посадочные места для соседей ════════

def fr(x,y,z): return frame((x,y,z),(1,0,0),(0,1,0))                      # лицом вперёд: +Z=+X машины, +X=+Y, +Y=вверх
H4=[(99.9*math.cos(math.radians(a)),99.9*math.sin(math.radians(a))) for a in(22.5,157.5,202.5,337.5)]
def up_uv(f,u,v,off):
    """рамка на полке пояса: +Z — вверх вдоль поверхности"""
    T=at_uv(f,u,v,off); return frame(T[:3,3],T[:3,1],T[:3,0])
SD=(1,-1); mirT=lambda T: Mir('y')@T@Mir('x')
F.port('фара',[fr(XR,g*YH,ZF) for g in SD],'плоскость крепления фары на панели поз. 26/30 (левая, правая): +Z вперёд, +Y вверх; отверстие Ø176 под корпус, 8 отверстий Ø5 на Ø199,8',D=178,d=176)
F.port('фара винты М4',[fr(XR-1.2,g*YH+a,ZF+b) for g in SD for a,b in HM4],'приварные гайки М4 за панелью под винты М4×22 фланца фары (4 левой, 4 правой)',d=4,P=.7)
F.port('фара болты',[fr(XR,g*YH+a,ZF+b) for g in SD for a,b in H4],'винты 4×18 фары: 4 левой, 4 правой',d=4)
PK=lambda z: [pocket(z),mirT(pocket(z))]
F.port('указатель поворота',PK(ZT_),f'дно кармана панели фары, верхний фонарь — оранжевый (левый, правый): прямоугольный, по фото 115×82; карман 146 в ширину, глубина {PDEP:.0f}, развёрнут по углу кузова на {PYAW:.0f}°; +Z наружу, +Y вверх; ввод провода Ø26, винты Ø4,4 на ±42',W=115,H=82)
F.port('подфарник',PK(ZD_),'дно кармана панели фары, нижний фонарь — белый (левый, правый): прямоугольный, по фото 115×60, вплотную под поворотником; разворот и отверстия те же',W=115,H=60)
F.port('габарит верхний',[LMT,mirT(LMT)],f'дно гнезда верхней панели (левый, правый); гнездо и окно решётки {LMW[0]:.0f}×{LMW[1]:.0f} под прямоугольный белый фонарь 116×54 (фото), глубина 36, развёрнуто по обводу на {LYAW:.0f}°; ввод Ø24, винты Ø5 на ±42',W=116,H=54)
H0=FL(PW,A(VW)); WA=frame(H0,WU[:3,2],WU[:3,0]); WD=float((H0-WU[:3,3])@WU[:3,2]); sd=lambda T: [T,mirT(T)]
F.port('стеклоочиститель',sd(WA),f'отверстие Ø25 под втулку вала на наружной панели (левый, правый): +Z наружу вдоль вала; плоскость крепления привода — на {WD:.0f} мм внутрь (z=−{WD:.0f}), в подоконном поясе на 28…30 мм отверстие Ø30',d=25,depth=round(WD,1))
F.port('стеклоочиститель болты',[q@Tr(x,0,0)@Rx(180) for g in(0,1) for q in(sd(WU)[g],sd(WL)[g]) for x in(-45,45)],'гайки М6 привода изнутри, все в одной плоскости поперёк вала: по 4 на сторону (2 на усилителе подоконного пояса Z≈1496, 2 на среднем поясе Z≈1278), +Z внутрь машины',d=6,P=1.0)
F.port('омыватель жиклер',[at_uv(FL,g*PJ,VW) for g in SD],'отверстие Ø11 на наружной панели (левый, правый): +Z наружу',d=11)
for nm,z in zip(('верх','низ'),ZMR):
    F.port('зеркало '+nm,[at_uv(FU,g*uU(XM),z,0,(0,0,1)) for g in SD],'кронштейн зеркала '+nm+'ний на передней стойке (левый, правый): +Z наружу (вбок), +X вверх; два болта М6 через 32 мм по высоте',d=6,pitch=32)
    F.port('зеркало '+nm+' болты',[at_uv(FU,g*uU(XM),z+d,0,(0,0,1)) for g in SD for d in(-16,16)],'гайки М6 за панелью на глубине 5,6; наружная губа уплотнителя стекла начинается на 4 мм впереди болта (X 824)',d=6,P=1.0)
F.port('зеркало внутреннее',[at_uv(FU,0,sum(MI)/2,42.25)@Ry(180)],'держатель внутреннего зеркала на средней стойке: +Z в салон, +Y вверх',d=6)
F.port('зеркало внутреннее болты',[at_uv(FU,0,v,42.25)@Ry(180) for v in MI],'винты М6 внутреннего зеркала (низ, верх)',d=6,P=1.0)
F.port('шторка',[at_uv(FU,(130+SHL)/2,sum(SHV)/2,43.2)@Ry(180)],'вертикальная полка внутренней верхней панели над левым ветровым окном, середина барабана: +Z в салон, +Y вверх; длина по окну 988, между кронштейнами 770',L=770)
F.port('шторка болты',[at_uv(FU,u,v,43.2)@Ry(180) for u in(130,SHL) for v in SHV],'гайки М5 за панелью под винты кронштейнов шторки: правый (ближе к середине), левый',d=5,P=.8)
F.notes.append('Рис. 63: отверстия под жгуты крыши рис. 55 у концов средней стойки (поз. 11, 14; вырезы в кромках поз. 13) и в дуге передка приняты по месту, на чертеже их нет; в панели поз. 8 отверстий нет, как на чертеже')
F.port('жгут крыши стойка',PST,'отверстия Ø17 жгутов крыши рис. 55 у средней стойки: [0],[1] — верхняя полка подоконного пояса поз. 14, [2]–[5] — нижняя и верхняя полки верхнего профиля поз. 11; +Z вверх',d=17)
F.port('жгут крыши дуга',ARCH,'отверстия Ø24 в обеих стенках дуги поз. 57 (левое, правое) по трассе рис. 55, центр между стенками: +Z вперёд',d=24)
F.port('омыватель держатель болты',[TKP@Tr(0,y,0)@Ry(180) for y in TKY],'гайки М6 плоской площадки на косынке левого среднего пояса под держатель бачка омывателя (верхний, нижний): +Z в салон',d=6,P=1.0)
F.port('шторка упоры',[STL,STR],'места упоров направляющих шторки рис. 88 на внутренних панелях окна (левый — боковая панель, правый — средняя стойка): +Z в салон',d=4)
F.port('шторка упоры винты',STLH+STRH,'отверстия Ø3,7 под винты М4 упоров: 2 левого, 2 правого, +Z в салон',d=4)
F.port('щиток',[up_uv(FL,0,ZSH,32)],'верхняя полка подоконного пояса у середины: +Z вверх, +Y вперёд-назад по полке; полка тянется по всей ширине, глубина 2…42',D=40)
F.port('щиток болты',[up_uv(FL,u,ZSH,o) for u,o in DB],'отверстия Ø6,6 с гайками М6 снизу в верхней полке подоконного пояса',d=6,P=1.0)
ET=Tr(*EAR)@Rx(-35)@Ry(180)
def flat_fr(f,T):
    """рамку из развёртки — на поверхность"""
    e=.01; p=lambda q: (lambda B: B[:3,3]+B[:3,2]*q[2])(at_uv(f,q[0],q[1],0,None)); o=pt(T); return frame(p(o),p(o+T[:3,2]*e*50)-p(o),p(o+T[:3,0]*e*50)-p(o))
TIE=flat_fr(FL,ET@Tr(0,0,4))
F.port('радиатор тяга',[TIE,mirT(TIE)],'уши на стойках люка (левое, правое): отверстие Ø20 под резиновые подушки тяги, +Z назад-вниз к радиатору, толщина уха 4',d=20,h=4)
F.port('сигнал',[at_uv(FL,-u,1238,70) for u in HRN],'планки на среднем поясе справа, за решёткой: отверстие Ø8,6 (М8), +Z вперёд; перед планкой свободно 55 мм, вниз до Z 1020',d=8.6)
WB=at_uv(FL,YH+11,870,D25)@Ry(180); F.port('проводка',[WB,mirT(WB),LMT@Tr(0,0,-1)@Ry(180),mirT(LMT)@Tr(0,0,-1)@Ry(180),at_uv(FL,pL,1400,42)@Ry(180),at_uv(FL,-pL,1400,42)@Ry(180)],'проходы жгута, +Z внутрь машины: 0,1 — задние стенки кронштейнов фар (лев., прав.), 2,3 — гнёзда верхних габаритов (лев., прав.), 4,5 — передние стойки изнутри (лев., прав.) — трасса снизу вверх',d=30)
F.port('люк петли',[at_uv(FL,g*HY0,VL) for g in SD],'линия петель моторного люка на верхней кромке проёма (левая, правая): +Z наружу, +Y вверх',pitch=32)
F.port('люк петли болты',[at_uv(FL,u,v) for u,v in HB],'болты М6×30 петель в пластины с гайкой (строка 66): по порядку Y −316, −284, 284, 316',d=6,P=1.0)
F.port('люк упор болты',[flat_fr(FL,Tr(UA,v,-46)@Ry(-90)) for v in SPR]+[mirT(flat_fr(FL,Tr(UA,v,-46)@Ry(-90))) for v in SPR],'гайки М6 в стенке стоек люка под кронштейны газовых упоров (2 левых, 2 правых): +Z к середине машины',d=6,P=1.0)
F.port('люк буфер',[at_uv(FL,g*UB,v,28) for g in SD for v in BUF],'отверстия Ø8 в притворе стоек под резиновые буферы (2 левых, 2 правых): +Z наружу',d=8,t=2)
F.port('бампер болты',[at_uv(FL,g*u,v) for g in SD for u,v in BUM],f'отверстия Ø9 сквозь угловую панель, втулку и планку передней стойки под болты М8 боковин бампера (2 левых, 2 правых): X=886, Z=512 и 685, +Z наружу (вбок); площадка под шайбу — на {GB} мм внутрь от обвода',d=9,grip=GB)
F.port('низ болты',[at_uv(FL,g*590,v,45)@Ry(180) for g in SD for v in(752,816)],'лапы стоек люка (2 левых, 2 правых), Ø11: +Z назад, к раме',d=11)
F.port('крыша стык',[(lambda p,n: frame(p,n,(1,0,0)))(*rib(XJ,y)) for y in np.linspace(-1050,1050,9)],'линия стыка верхней панели передка с крышей: плоскость X=815,5 (как у боковин); всё впереди неё выше Z 2585 — панель поз. 54; дуга передка — ось X=843',D=2)
F.notes+=['Рис. 63: болты М10×25 с шайбами, которыми лапы стоек притянуты к торцевым пластинам лонжеронов рис. 59, в таблицах каталога не записаны — показаны в составе поз. 17 и 48',
 'Рис. 63: внутренние панели стоек ветрового окна поз. 9, 10, 56 чёрные — по фотографиям кабины',
 'Рис. 63: форма передка — обводы layout.py (по двум фотографиям); дуги поясов поз. 14 и профиля поз. 11 проверены наложением на чертёж: среднее отклонение 4 мм, наибольшее 11 мм',
 'Рис. 63: видимые размеры — по фотографии передка: моторный люк |Y| 508, верх Z=1433; решётки Z 1015…1249, край чёрного блока |Y| 1112…1117; фары |Y| 759 (на фото 753), Z=875; указатели и подфарники |Y| 1007, Z 908 и 822; малая решётка с рамкой Y −590…−1097, Z 1291…1425 (12 вертикальных перьев); решётка притока Z 2631…2761',
 'Стык передка с крышей и боковинами — плоскость X=815,5 (X_SIDE): на рис. 63 верхняя панель поз. 54 доходит до дуги поз. 57 в плоскости передних стоек; число X_ROOF=1060 к стыку не относится.',
 'Ветровые стёкла панорамные: проём Z 1524…2590, от |Y| 22 до X=850 за углом кузова; кайма уплотнителя 46 мм (26 снаружи проёма, 20 внутрь), как на фото. Стыки панелей поз. 20/46 с нижними и верхней панелями (Z=1500 и 2614) спрятаны под губой уплотнителя: на фото их не видно.',
 'Передняя стойка поз. 12/55 стоит за задним краем стекла: короб X 837…867, задняя полка до X=817 под панелью; линии X 831…878 на виде сбоку (стр. 4), принятые раньше за стойку, — это края резинки стекла. Болты боковин бампера (X=886 по двум фото) проходят рядом с коробом через планки и втулки, приваренные к стойке; на чертеже их не видно.',
 'Подоконный пояс поз. 14 — Z 1398…1511 (высота на чертеже ≈100 мм); усилитель поз. 13 закрывает его сзади под полкой.',
 'Решётки вентиляции поз. 39, 41, 42 — по двум фото: три продольные щели (крайние на уровне винтов), по концам окна прямоугольных фонарей (|Y|=834, Z=2671), стыки |Y|=250. Штриховка щелей на мелком чертеже косая. В панели поз. 54, как на чертеже, прорезаны две боковые щели, за средней решёткой панель глухая.',
 'Площадка фары на панели поз. 26/30 плоская, поперёк машины (X=1163): у люка она утоплена на ≈22 мм, у угла выступает; карман двух фонарей развёрнут по углу кузова на 14°, гнёзда верхних габаритов — на 12°.',
 'Панель поз. 9 (3205-5301151) в каталоге названа «правая», но по чертежу и по чётности номера это левая; поз. 56 (…150) — правая.',
 'По фотографиям передка решётки поз. 27, 33, 39, 41, 42, 44 и панели фар поз. 26, 30 — чёрные; остальные наружные панели передка — белые, без голубых полос.',
 'Винты роликов троса шторки радиатора: отверстия Ø6,6 в поясе поз. 14 сверлятся по порту рис. 20 «кронштейны роликов винты».',
 'Строки 42 и 43 (замки ПР-028 и НТ-8) — варианты одного замка: построен ПР-028, второй пропущен.',
 'Строка 44 «Пластина» 3205-5206030-01 на чертеже не показана: принята накладкой на стык замка уплотнителя (чёрная — на фото не выделяется). Строка 66 «Пластина с гайкой» ×4 — под болты петель моторного люка. Строка 32 «Заслонка обдува ног водителя» на чертеже не показана: по фото места водителя — прямоугольный люк с восемью вертикальными жалюзи и барашком в глухой стенке 60.033 слева от колонки руля; размер 134×104 — по пропорциям с кожухом колонки; сдвижная пластина за решёткой — допущение, поставлена закрытой.',
 'Фартук угловых панелей: у |Y|<1050 срезан по Z=736 (там бампер), на углу — по Z=602, у борта доходит до Z=497; прорезь под полку бампера Z 732,5…735.',
 'Площадки привода стеклоочистителя на усилителе поз. 13 и поясах поз. 15/53 и площадка держателя бачка омывателя добавлены: на чертеже видны только отверстия вала и жиклёра.',
 'Размеры профилей приняты: стойки и пояса из листа 2 мм глубиной 40 мм, косынки 2 мм, панели 1 мм, кронштейн фары 1,8 мм, внутренние панели 1 мм; стекло 6 мм.']
F.notes+=['Рис. 63: в левом кронштейне фар (поз. 25) вырезаны окна под штуцеры и сливной шланг гидроусилителя рис. 39 и под кожух рулевой колонки; на чертеже этих вырезов не видно, справа (поз. 29) их нет']
F.view=dict(dir='44,19',ex=1.0)
F.notes+=['Рис. 63: задний край верхней панели поз. 54 вплотную к крыше рис. 74 (X=814,7)']
F.save()
