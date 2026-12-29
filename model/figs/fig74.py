"""Рис. 74 — крыша кузова: 5 центральных и 6 боковых наружных панелей, каркас (дуги, стрингеры, пояса, карнизные профили), обшивка потолка со штапиками.
Приём: всё чертится в развёртке поперечного сечения крыши (x — вдоль машины, s — длина по наружному контуру от конька, + влево, h — высота над наружным листом, минус — внутрь)
и переносится на поверхность одной функцией M3, поэтому листы, дуги, обшивка и штапики ложатся друг на друга без зазоров и врезаний."""
import sys,os; sys.path.insert(0,os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from registry import *; from layout import *; from sheet import *; import sheet as SH
F=Fig(74); A=np.array; FR,PB,PI_='paint_frame','paint_body','panel_int'
# ════════ развёртка сечения крыши ════════
_k=int(np.argmax(CONTOUR[:,1]>=2560)); _C=CONTOUR[_k:]; _H=np.vstack([[0.,_C[-1,1]],_C[::-1]]); _H=_H[np.r_[True,np.linalg.norm(np.diff(_H,axis=0),axis=1)>1e-6]]; _S=np.r_[0,np.cumsum(np.linalg.norm(np.diff(_H,axis=0),axis=1))]
SN=A([0,106,212,319,431,532,590,643,693,743,803,863,917,970,1014,1042,1064,1086,1108,1132,1156,1177.6,1205,1235.]); _P=np.stack([np.interp(SN,_S,_H[:,k]) for k in(0,1)],1)
def _q(s): s=A(s,float); return np.stack([np.sign(s)*np.interp(np.abs(s),_S,_H[:,0]),np.interp(np.abs(s),_S,_H[:,1])],-1)
_t=_q(SN+14)-_q(SN-14); _N=np.stack([-_t[:,1],_t[:,0]],1); _N/=np.linalg.norm(_N,axis=1,keepdims=True)
def M3(x,s,h):
    """развёртка → машина"""
    x,s,h=np.broadcast_arrays(A(x,float),A(s,float),A(h,float)); a=np.abs(s); g=np.where(s<0,-1.,1.); return np.stack([x,g*(np.interp(a,SN,_P[:,0])+h*np.interp(a,SN,_N[:,0])),np.interp(a,SN,_P[:,1])+h*np.interp(a,SN,_N[:,1])],-1)
LV=np.r_[-SN[:0:-1],SN]
def W(b): return SH._warp(b,np.eye(4),[(1,LV)],lambda V: M3(V[:,0],V[:,1],V[:,2]))
def sY(y): return float(np.interp(abs(y),_H[:,0],_S))*(1 if y>=0 else -1)
SC=float(np.interp(-2640.6,-_H[:,1],_S))                                  # нижняя кромка крыши (карниз Z=2640)
def RF(x,s,h=0.0,dn=False,xd=None):
    """рамка: +Z наружу (dn — внутрь салона), +X — вперёд по машине либо в направлении xd=(вперёд, влево по развёртке)"""
    p=M3(x,s,h); a=abs(s); g=-1. if s<0 else 1.; n=A([0,g*np.interp(a,SN,_N[:,0]),np.interp(a,SN,_N[:,1])]); t=A([0,n[2],-n[1]]); X=(1,0,0) if xd is None else A([1.,0,0])*xd[0]+t*xd[1]; return frame(p,-n if dn else n,X)
def RFf(x,s,h=0.0,dn=False):
    """рамка на плоской грани развёртки: +Z — точная нормаль грани между узлами SN (у RF нормаль сглажена и на гнутом поясе уходит на 2–3°)"""
    a=abs(s); i=int(np.clip(np.searchsorted(SN,a,side='right')-1,0,len(SN)-2)); g=-1. if s<0 else 1.; t=M3(x,g*SN[i+1],h)-M3(x,g*SN[i],h); n=A([0,-t[2],t[1]]); n=n/np.linalg.norm(n)*(1 if (n@RF(x,s,h)[:3,2])>0 else -1); return frame(M3(x,s,h),-n if dn else n,(1,0,0))
def bS(pts,s0,s1,r=0):
    """профиль поперёк крыши: сечение (x,h), от s0 до s1 — ещё плоский"""
    c=pts if isinstance(pts,CrossSection) else poly2(pts,r); return ext(c,s1-s0).transform(A([[1,0,0,0],[0,0,-1,s1],[0,1,0,0]],float))
def bX(c,x0,x1): return ext(c,x1-x0).transform(A([[0,0,1,x0],[1,0,0,0],[0,1,0,0]],float))      # сечение (y,z) вдоль X
def sec(pts):
    """замкнутый контур (s,h) → контур (Y,Z) с изломами в узлах SN"""
    P=[tuple(map(float,p)) for p in pts]; o=[]
    for i,(a,b) in enumerate(zip(P,P[1:]+P[:1])):
        o.append(a); L=[v for v in LV if min(a[0],b[0])+.5<v<max(a[0],b[0])-.5]; o+=[(v,a[1]+(b[1]-a[1])*(v-a[0])/(b[0]-a[0])) for v in (L if b[0]>a[0] else L[::-1])]
    Q=M3(0,[p[0] for p in o],[p[1] for p in o]); return poly2(Q[:,1:])
def strip(pts,t,r=0,side=1): return CrossSection([SH._strip(pts,t,r,side)],FillRule.NonZero)
flip=Rz(180)
def LR(p,x,side): return Tr(x,0,0) if side>0 else Tr(x,0,0)@flip                     # деталь, начерченная для левого борта с серединой x=0
# ════════ станции ════════
XF,XR=X_SIDE; X0,X9=XF-38.6,XR+38.6                                       # передняя и задняя дуги (у стыков с передком и задком)
HT=[OPEN[k][1:3] for k in('hatch1','hatch2','hatch3')]                    # проёмы люков (Xзад, Xперед)
PIT=HT[0][0]-HT[1][0]; J=[XF-.5,HT[0][0]-124+PIT,HT[0][0]-124,HT[1][0]-124,HT[2][0]-124,XR+.5]         # стыки центральных панелей (по задней кромке верхнего листа): люк в 124 мм от заднего стыка своей панели
X2,X4,X6,X8=J[1]-18,J[2]-18,J[3]-18,J[4]-18                               # дуги № 1, № 2, средняя, № 3
X1=330.0; X3=-620.0; X5=-1990.0; X7=-3730.0                               # промежуточные боковые дуги: поз. 32 (передние), 34, 34, 32
Yh=OPEN['hatch1'][4]; HR_=90.0; YB=ROOF_BEAM_Y; SB=sY(YB)                            # полуширина проёма; стрингер
WB_=20.0; T_=1.5; HI,HO=-41.0,-1.05                                       # полуширина профиля, лист, глубина каркаса
SI=SB-WB_-.15; SO=SB+WB_+.15; SK=SC-26.1                                   # торцы центральных и боковых дуг, низ боковых дуг
SW_=sY(640); SR1,SR2=sY(705),sY(950)                                       # жгут; крепление рамок багажника
SL_=sY(1013.0); SB0=SL_+9                                                  # кромка обшивки потолка; ось продольного штапика
# ════════ сечения ════════
HAT=strip([(-38,HO),(-WB_+T_,HO),(-WB_+T_,HI+T_),(WB_-T_,HI+T_),(WB_-T_,HO),(38,HO)],T_,1.6,-1)            # дуга: шляпный профиль полками к наружному листу
CB=lambda t,l=12: strip([(-WB_+l,HO-.4),(-WB_,HO-.4),(-WB_,HI),(WB_,HI),(WB_,HO-.4),(WB_-l,HO-.4)],t,1.6,1)              # короб с отбортовками (стрингер, продольные)
def hnut(d,S,m,k=6): return diff(hexp(S,m,k=k,both=k==6),cyl(d*.87,m*3,-m,n=12),rev([(0,-.01),(d*.56,-.01),(d*.43,d*.12),(0,d*.12)],12))      # закрытая приварная гайка: резьба упрощена до гладкого отверстия
nut6=hnut(6,10,5)
def nuts(P): return [(tf(nut6,T),'zinc') for T in P]
in_=lambda x,s: Tr(x,s,HI+T_)                                              # гайка на дне профиля (внутри короба)
def pil(P,d=3.2): return [cyl(d,12,HI-4,n=10).translate((x,s,0)) for x,s in P]
LUG=50.0                                                                   # рамки багажника крепятся рядом с дугой: лапки на стенках, гайки М6 на ±50 от оси
NUT='Гайка приварная М6'
def lugs(ss,sides=(1,-1)): return [diff(box(LUG,40,2.5,at=(q*(WB_+.03),s,HI),a=('l' if q>0 else 'h')+'cl'),cyl(6.8,12,HI-4,n=14).translate((q*LUG,s,0))) for s in ss for q in sides]
def lug_parts(ss,sides=(1,-1)): return [('Лапка рамки багажника',[W(l) for l in lugs(ss,sides)],FR,(0,0,-45)),(NUT,[b for b,_ in nuts([RF(q*LUG,s,HI+2.52) for s in ss for q in sides])],'zinc',(0,0,40))]
# ════════ боковые дуги ════════
def side_arc(rack=True,pilots=True,foot=0,csec=None,px=(0,),pex=()):
    b=bS(csec or HAT,SO,SK); cut_=[tf(cyl(24,100,-50),Tr(0,SW_,-21)@Ry(90))]
    if pilots: cut_+=pil([(x,s) for x in px for s in(SL_-22,)]+list(pex),3.6 if pex else 3.2)
    b=diff(b,cut_); L=[('Дуга',W(b),FR)]
    if foot: L.append(('Пластина основания дуги',W(diff(box(94,3,30,at=(foot,SK-1.4,-37),a='ccl'),b)),FR,(0,60,-20)))
    if rack: L+=lug_parts((SR1,SR2))
    return asm(*L)
a32=side_arc(); a34=side_arc(px=(0,7,-7)); a33=side_arc(False,True,14); a36=side_arc(True,True,-14,pex=[(X4-(OPEN['door'][1]-38),SB0)])      # накол и под винт заднего конца продольного штапика у двери
a52=side_arc(False,False,0,strip([(20,HO),(-WB_,HO),(-WB_,HI),(20,HI)],2.0,2.0,1))              # «профиль крыши передний левый» — швеллер
E=lambda sd,x=0,y=0,z=0: (x,sd*(420 if sd>0 else 520)+y,(120 if sd>0 else 330)+z)
for x,sd in((X1,-1),(X7,-1),(X8,-1),(X1,1),(X2,1),(X7,1),(X8,1)): F.add(70,a32,LR(a32,x,sd),ex=E(sd))
for x,sd in((X3,-1),(X5,-1),(X6,-1),(X3,1),(X4,1),(X6,1)): F.add(72,a34,LR(a34,x,sd),ex=E(sd))
F.add(71,a33.tf(flip),Tr(X2,0,0),ex=E(-1)); F.add(76,a36.tf(flip),Tr(X4,0,0),ex=E(-1)); F.add(103,a52,Tr(POSTS_L[0],0,0),ex=E(1))
# ════════ площадки под поручни: пластина с двумя приварными гайками М6 и окном Ø30 ════════
def hplate():
    """край с отгибом прилегает к стенке профиля (y=0), плита уходит в +y; длина 100 по x; низ плиты z=0"""
    p=diff(union(box(100,60,2.5,at=(0,0,0),a='cll'),box(100,2.5,20,at=(0,0,0),a='cll')),cyl(30,9,-3).translate((0,31,0)),[cyl(6.8,9,-3,n=14).translate((x,31,0)) for x in(-36,36)]); return [(union(p,cyl(38,5,0,n=24).translate((0,31,0))-cyl(30,9,-3).translate((0,31,0))),FR)]+nuts([Tr(x,31,2.5) for x in(-36,36)])
HP=hplate(); HB=HI+.0
def hpT(x,s,dirn):
    """рамка площадки у стенки продольного (dirn=±1 — наружу по s) или поперечного (dirn=(±1,) — вперёд/назад) профиля"""
    if isinstance(dirn,tuple): return RF(x,s,HB)@Rz(-90*dirn[0])
    return RF(x,s,HB)@(np.eye(4) if dirn>0 else flip)
def plates(T,HP_=None,ex=(0,0,-45),exn=(0,0,40)):
    """приварные площадки поручней с гайками — именованные части для asm"""
    q=HP_ or HP; return [('Площадка поручня',[tf(q[0][0],t) for t in T],FR,ex),(NUT,[tf(b,t) for t in T for b,_ in q[1:]],'zinc',exn)]
RAIL=[]                                                                    # точки опор поручней (центр площадки): x, s
def rail_pt(T,note): c=pt(T,(0,31,0)); (RLATE if round(c[0]) in(-3838,-1400) else RAIL).append((c,T,note))      # добавленные под подвесы рис. 86 — в конец списка, чтобы номера прежних рамок порта не сдвинулись
RLATE=[]
# ════════ центральные дуги ════════
def mid_arc(extra=(),cut_=()):
    b=bS(HAT,-SI,SI); b=diff(b,*cut_) if cut_ else b; return W(b)
def A49():
    T=RF(WB_+.05,sY(306),HB)@Rz(-90); return asm(('Дуга',mid_arc(),FR),*plates([T])),T
def A39():
    T=RF(WB_+.05,sY(-337),HB)@Rz(-90); return asm(('Дуга',mid_arc(),FR),*plates([T])),T
a49,T49=A49(); a39,T39=A39(); a45=Part(mid_arc(),FR); a47=Part(mid_arc((),[box(12,96,3,at=(-WB_,0,-24),a='ccc')]),FR)
rail_pt(Tr(X2,0,0)@T49,'дуга № 1'); rail_pt(Tr(X8,0,0)@T39,'дуга № 3')
F.add(100,a49,Tr(X2,0,0)); F.add(98,a47,Tr(X4,0,0)); F.add(96,a45,Tr(X6,0,0)); F.add(80,a39,Tr(X8,0,0))
# ════════ передняя и задняя дуги ════════
def end_arc(back):
    b=bS(HAT,-SK,SK); c=[tf(cyl(24,100,-50),Tr(0,s*SW_,-21)@Ry(90)) for s in(-1,1)]+pil([(0+(6 if not back else -2),s) for s in np.linspace(-SL_+88,SL_-88,6)])
    b=diff(b,c)
    k=-1 if back else 1; b=union(b,bS(strip([(k*x,h) for x,h in ((30,HO-T_),(38.2,HO-T_),(40.4,HO-3.),(45.6,HO-4.))],T_-.1,.8,-1 if not back else 1),-SL_,SL_))      # отбортовка за кромку панели передка/задка: стык листов без сквозной щели
    return asm(('Дуга',W(b),FR),*lug_parts((SR1,SR2),(1,))) if back else Part(W(b),FR)
a30,a41=end_arc(False),end_arc(True)
F.add(68,a30,Tr(X0,0,0),ex=(840,0,60)); F.add(89,a41,Tr(X9,0,0),ex=(-620,0,100))
# ════════ продольные элементы между дугами ════════
CB15=CB(1.5,10)
def lon(x0,x1,s,cuts=(),holes=(),c=None):
    """прямой профиль вдоль машины на развёртке s, от x0 (зад) до x1 (перед); cuts — станции дуг, чьи полки надо обойти; начало детали — задний торец"""
    b=bX(c or CB15,0,x1-x0); return diff(b,[box(77.2,60,2.2,at=(x-x0,0,HO-1.8),a='ccl') for x in cuts],*holes)
XM=X1+WB_+.1                                                               # общий торец поз. 31 и 50 (у дуги X1)
L31=X0-WB_-.1-XM; p31=Part(lon(XM,X0-WB_-.1,0,[X0,X1]),FR); F.add(69,p31,[RF(XM,s,0) for s in(-sY(425),0,sY(425))],ex=(470,0,30))
x0=X2+WB_+.1; p50=Part(lon(x0,XM-.1,0,[X2]),FR); F.add(101,p50,RF(x0,0,0),ex=(110,0,-30))
x1=X8-WB_-.1; x0=X9+WB_+.1; p43=Part(lon(x0,x1,0,[X8,X9]),FR); F.add(92,p43,RF(x0,0,0),ex=(-420,0,40))
s35=sY(-830); x0,x1=X4+WB_+.1,X3-WB_-.1; p35=Part([(lon(x0,x1,0,[X4,X3],[cyl(5.2,12,HI-4,n=12).translate((q,0,0)) for q in(60,(x1-x0)/2,x1-x0-60)]),FR)]); P55b=[tf(cyl(d,70,-35,n=18),inv(RF(x0,s35,0))@T) for T,d in zip(port(55,'проход балка крыши',default=[frame((x,-824.5,2802.8),(0,-.966,-.257),(1,0,0)) for x in(-1420,-1250)]),(11,9.5))]; p35=Part([(diff(b,P55b),m) for b,m in p35.bodies]); F.add(73,p35,RF(x0,s35,0),ex=(0,-760,760))
# короткие поперечные: поз. 51 (к левому стрингеру) и 42 (к правому)
X51,X42=286.0,-4750.0
b51=diff(bS(HAT,WB_+.15,SI),[cyl(6.8,12,HI-4,n=14).translate((0,s,0)) for s in(150,206,262)]); a51=asm(('Профиль',W(b51),FR),(NUT,[b for b,_ in nuts([RF(0,s,HI+T_+.02) for s in(150,206,262)])],'zinc',(0,0,60))); F.add(102,a51,Tr(X51,0,0),ex=(110,60,40))
T42=RF(-WB_-.05,-290,HB)@Rz(90); a42=asm(('Дуга',W(bS(HAT,-SI,-WB_-.15)),FR),*plates([T42])); F.add(90,a42,Tr(X42,0,0),ex=(-300,-60,330)); rail_pt(Tr(X42,0,0)@T42,'поперечина поз. 42')
# ════════ стрингеры ════════
SX0,SX1=X9+WB_+.1,X0-WB_-.1
SEC=CB(2.0,12)
PL_L,PL_R=(-898.,-2083.,-3268.,-4410.),(-2155.,-3265.)                      # плафоны салона (по чертежу): левые, правые
RL_L,RL_R=(-281.,-2294.,-2735.,-4800.,-3838.,-1400.),(-318.,-2357.,-2782.,-4850.)          # опоры и подвесы поручней на стрингерах (−3838 и −1400 — подвесы поз. 22 рис. 86)
YPL=62.0; SPL=SB+WB_+YPL                                                             # ось плафона по развёртке
SW2=12.0                                                                   # винты сходящихся концов поперечных штапиков — в дно стрингера, по 12 от его оси
def loop():
    """кронштейн плафона: рамка 190×118 с отгибом к стенке стрингера (y=0) и двумя гайками М4; низ z=0"""
    o=poly2([(-95,0),(95,0),(95,88),(62,118),(-62,118),(-95,88)],8); i=poly2([(-72,14),(72,14),(72,76),(48,97),(-48,97),(-72,76)],8); f=ext(o-i,2)+box(150,2,18,at=(0,0,0),a='cll')
    lug=ext(slot2(40,22)-circ2(4.8),2); f=union(f,[lug.translate((x,YPL,0)) for x in(-68,68)]); return [(diff(f,[cyl(4.8,9,-3,n=12).translate((x,YPL,0)) for x in(-75,75)]),FR)]+[(tf(hnut(4,7,3.2,4),Tr(x,YPL,2)),'zinc') for x in(-75,75)]
LOOP=loop()
LP_=lambda T: [('Рамка плафона',[tf(LOOP[0][0],t) for t in T],FR,(0,0,-70)),('Гайка приварная М4',[tf(b,t) for t in T for b,_ in LOOP[1:]],'zinc',(0,0,40))]
def lpT(x,sd): return RF(x,sd*(SB+WB_+.5),HI)@(np.eye(4) if sd>0 else flip)
def stringer(sd,loops,rails):
    """начало детали — задний торец, оси RF; sd — борт; приварные площадки и кронштейны — в тех же осях"""
    B=inv(RF(SX0,sd*SB,0)); b=lon(SX0,SX1,0,[X9,X0],[cyl(3.2,12,HI-4,n=10).translate((X-SX0,q*SW2,0)) for X in(X4,X6,X8,*((-706.0,) if sd<0 else ())) for q in(1,-1)],SEC); Ts=[hpT(x,sd*(SB+WB_+.4),sd) for x in rails]
    for t in Ts: rail_pt(t,'левый стрингер' if sd>0 else 'правый стрингер')
    PT_=[B@t for t in Ts]; q=[('Стрингер',b,FR),*plates(PT_)]
    if loops: q+=LP_([B@lpT(x,sd) for x in loops])
    return q
# уголок аварийного привода левый — в составе левого стрингера (правый — 76.010, та же форма зеркально)
XH1,XH2=HT[0][1]-75,HT[1][1]-75; YL=Yh-25.5                                  # оси нижних кронштейнов рычагов люков 1 и 2 (X), |Y|
SP_=sY(Yh)+5.0; PL=M3(0,SP_,-36.0); LY,LZ=float(M3(0,sY(YL),-36)[1]),float(PL[2])           # |Y| и Z верха уголка на оси шпильки (внутренний конец полки отогнут в горизонт)
def lever_angle(em):
    """уголок рычагов люка: полка к стрингеру, вторая проходит через окно продольного профиля проёма и лежит на его нижней полке, и отогнута горизонтально; em — аварийный: открытый паз под шпильку и ушко фиксирующей тяги. Левый борт, x=0 — ось шпильки, Y и Z — машины"""
    s1=SB-WB_-.25; q=42 if em else 30; a=W(union(box(30+q,s1-SP_,3,at=(-30,SP_,-39),a='lll'),box(30+q,3,30,at=(-30,s1,-39),a='lhl'))); b=box(30+q,PL[1]+.6-LY+17,3,at=(-30,PL[1]+.6,LZ),a='lhh'); h=[cyl(14.6,20,-10).translate((0,LY,LZ))]
    if em: h.append(box(14.6,40,20,at=(0,LY,LZ-10),a='chl'))
    g=diff(union(a,b),h); return (g,diff(box(4,24,20,at=(40,LY,LZ-.1),a='ccl'),tf(cyl(10.4,30,-15,n=20),Tr(40,LY,LZ+10)@Ry(90)),g)) if em else g
Bl=inv(RF(SX0,SB,0)); ang,ear=[q.translate((XH2,0,0)) for q in lever_angle(True)]
# площадки под верхние опоры вертикальных стоек (рис. 86, поз. 32 и 33): плита от стрингера, две гайки М6 на ±36 по X, накол под саморез М6×30 ближе к стрингеру
sFind=lambda y: float(np.interp(y,np.abs(M3(0,np.linspace(400,1000,6001),HL_)[:,1]),np.linspace(400,1000,6001))); HL_=-LINING_OFF-LINING_T
STD=[(-1725.0,-sFind(574.0),-1),(-780.0,-sFind(602.0),1)]                  # X, развёртка, сторона третьего винта
def kozh():
    """винты верхнего края кожуха механизма двери: X и развёртка — по порту 77 «кожух винты» (наклонная ось до лица обшивки)"""
    try: T=[np.asarray(t) for t in ports(77)['кожух винты']['T']]
    except Exception: T=[frame((x,-888.4,2755.),(0,.31,-.95),(1,0,0)) for x in(-1573.0,-1328.7,-1084.3,-840.0)]
    o=[]
    for t in T:
        ss=np.linspace(-1000,-800,2001); f=M3(0,ss,HL_)[:,1:]-t[1:3,3]; d=t[1:3,2]; o.append((float(t[0,3]),float(ss[int(np.argmin(np.abs(f[:,0]*d[1]-f[:,1]*d[0])))])))
    return o
KOZH=kozh()
def splate(dy,sx):
    y1=dy+25; b=union(ext(poly2([(-50,0),(50,0),(50,y1-14),(36,y1),(-36,y1),(-50,y1-14)]),2.5),box(100,2.5,20,at=(0,0,0),a='cll')); return [(diff(b,[cyl(6.8,9,-3,n=14).translate((x,dy,0)) for x in(-36,36)],cyl(5.5,9,-3,n=12).translate((sx*12,dy-32,0)),cyl(26,9,-3).translate((0,dy,0))),FR)]+nuts([Tr(x,dy,2.5) for x in(-36,36)])
Br=inv(RF(SX0,-SB,0)); SPP=[]
for x,s_,sx in STD:
    T0=RFf(x,s_,HI); dy=float(np.linalg.norm(M3(x,s_,HI)-M3(x,-(SB+WB_),HI)))-.9; SPP.append((Br@T0@flip@Tr(0,-dy,0),splate(dy,-sx)))      # плита лежит на грани развёртки у стойки
_sp=[plates([t],h) for t,h in SPP]; _sp=[('Площадка стойки',[q[0][1][0] for q in _sp],FR,(0,0,-45)),(NUT,[b for q in _sp for b in q[1][1]],'zinc',(0,0,40))]
strL=asm(*stringer(1,PL_L,RL_L),('Уголок аварийного привода',tf(ang,Bl),FR,(0,-90,-30)),('Ушко тяги',tf(ear,Bl),FR,(60,-90,-30))); strR=asm(*stringer(-1,(),RL_R),*_sp); RAIL+=RLATE; F.add(93,strL,RF(SX0,SB,0),ex=(0,230,60)); 
def gnd55(row):
    """саморезы «массы» проводов рис. 55 — под них отверстия"""
    try: D=load(55)
    except FileNotFoundError: return []
    return [Manifold(Mesh(*D['parts'][i]['bodies'][k][:2])).transform(np.asarray(T,float)[:3]) for u,i,T,_ in D['inst'] if u==f'55.{row:03d}' for k,q in enumerate(D['parts'][i]['sub'] or []) if 'Саморез' in q[1]]
F.add(83,SH.cut(strR,[tf(q,inv(F.base@RF(SX0,-SB,0))) for q in gnd55(50)]),RF(SX0,-SB,0),ex=(0,-230,230))
F.add(84,asm(*LP_([np.eye(4)])),[lpT(x,-1) for x in PL_R],ex=(0,-330,260)); F.skip(82,'ASM',of=[83,84],note='составные: стрингер 83, кронштейны плафона 84, уголки 76.008 и 76.010')
# ════════ кронштейн аварийного привода и облицовки (поз. 46) ════════
XAX=HT[1][1]+254.0; XCV=XAX+38.0; HD=-20.0                                        # ось аварийного привода; центр облицовки; верх полки
def br46():
    """мостик между дугой № 2 и передней поперечиной люка 2: полка под фланец оси, четыре лапки под винты облицовки"""
    x0,x1=HT[1][1]+64.15,X4-WB_-.1; deck=bS(strip([(x0,-34),(x0,HD),(x1,HD),(x1,-34)],2.0,3.0,-1),-46,46); deck=union(deck,box(136,132,2,at=(XCV,0,HD-2),a='ccl')); leg=[]
    deck=diff(deck,cyl(34,40,-50).translate((XAX,0,0)),[cyl(3.2,40,-50,n=10).translate((XAX,s,0)) for s in(-24,24)])
    for sx in(-1,1):
        for sy in(-1,1): leg.append(diff(union(box(2,14,HD-HI,at=(XCV+sx*68,sy*58,HI),a=('h' if sx>0 else 'l')+'cl'),ext(circ2(13)+rect2(9,13,0,(sx*4.5,0)),2,HI).translate((XCV+sx*58,sy*58,0))),cyl(3.2,30,-60,n=10).translate((XCV+sx*58,sy*58,0))))
    return Part(W(union(deck,leg)),FR)
F.add(97,br46(),ex=(0,0,170))
# ════════ карнизные профили, пояса, боковые панели ════════
LEN=XF-XR-1.0; xa=XF-.5; ZK=2640.5                                        # низ крыши — на верхнем поясе боковины
def yz_at(h,z): s=np.linspace(1100,1235,2701); q=M3(0,s,h); return q[int(np.argmin(np.abs(q[:,2]-z))),1:]
CSEC=strip(np.vstack([M3(0,SK+.1,HI)[1:],M3(0,SK+.1,HO)[1:],yz_at(HO,ZK),yz_at(HI,ZK)]),2.0,2.0,-1); CW=(M3(0,SK+.1,HO)[1:]+yz_at(HO,ZK))/2
def cornice(L,holes=()):
    """профиль у карниза: швеллер стенкой к боковой панели, верхняя полка под торцами дуг, нижняя горизонтальна; x=0 — задний торец, Y и Z — машины (левый борт)"""
    b=bX(CSEC,0,L); return diff(b,[tf(cyl(d,40,-20,n=16),Tr(x,CW[0],CW[1])@Rx(90)) for x,d in holes])
L25,L26=1586.0,2162.0; L27=LEN-L25-L26-.4
EC=lambda sd,k,p=0: (p*270.0,sd*(430+70*k if sd>0 else 470+90*k),(-930-150*k if sd>0 else 1230+120*k))      # p: 1 — передняя, 0 — средняя, −1 — задняя секция
def cT(x,sd,L): return Tr(x,0,0) if sd>0 else flip@Tr(-(x+L),0,0)          # симметричный профиль: справа — поворотом на 180°
p25=Part(cornice(L25),FR); F.add(60,p25,cT(xa-L25,1,L25),ex=EC(1,1,1)); F.add(60,p25,cT(xa-L25,-1,L25),ex=EC(-1,1,1))
x26=xa-L25-.2-L26; door=[(X-x26,9) for X in(OPEN['door'][2]+22,-1010,-1235,-1460,OPEN['door'][1]-14)]
rdoor=[(X-(XR+.5),9) for X in(OPEN['door_rear'][2]+14,-4590,OPEN['door_rear'][1]-10)]
def mirY(p): return p.mirror('y')
F.add(61,mirY(Part(cornice(L26,door),FR)),Tr(x26,0,0),ex=EC(-1,1)); F.add(104,Part(cornice(L26),FR),Tr(x26,0,0),ex=EC(1,1))
F.add(62,mirY(Part(cornice(L27,rdoor),FR)),Tr(XR+.5,0,0),ex=EC(-1,1,-1)); F.add(105,Part(cornice(L27),FR),Tr(XR+.5,0,0),ex=EC(1,1,-1))
# боковые наружные панели: верхняя полоса под кромкой центральных, гладкие (на чертеже линии — образующие гнутого листа, на фото лист гладкий), снизу отбортовка; у средней подсечены оба торца
SE=round(float(np.interp(-2720.0,-_H[:,1],_S)),1); SA=SE-20.4; Lp=LEN/3      # нижняя кромка центральных панелей Z=2720 — по стыку на photo_rear_right_side и photo_right
LIP=sec(SH._strip([(SC-9,-1.0),(SC-1.2,-1.0),(SC-1.2,4.0)],1.0,0,1,sharp=True))                # отбортовка нижней кромки наружу, над капельником рис. 66 и 67
def side_panel(L,jog):
    X=[-L/2,-L/2+16.5,-L/2+17.5,L/2-17.5,L/2-16.5,L/2] if jog else [-L/2,L/2]; Z=A([[-2.03 if jog and i in(0,1,4,5) else -1.0]*2 for i in range(len(X))]); G=np.stack([*np.meshgrid(X,[SA,SC],indexing='ij'),Z],2); b=skin2(G+(0,0,1.0),G)      # концы средней панели утоплены на толщину листа под соседние
    if jog: b=diff(b,[box(17.7,60,9,at=(q*L/2,SK-.6,-4),a=('h' if q>0 else 'l')+'ll') for q in(1,-1)])      # подсечённый край не доходит до карнизного профиля: шов там закрывает соседняя панель
    l0=(L/2-17.8) if jog else L/2; return Part(union(W(b),bX(LIP,-l0,l0)),PB)
Lm=Lp+32; Ls=(LEN-Lm)/2+15.4; p24=side_panel(Lm,True); p55=side_panel(Ls,False); p23=p55.mirror('y'); xs=[xa-Ls/2,xa-LEN/2,XR+.5+Ls/2]
F.add(108,p55,[Tr(xs[0],0,0),Tr(xs[2],0,0)],ex=[EC(1,3,1),EC(1,3,-1)]); F.add(57,p23,[Tr(xs[0],0,0),Tr(xs[2],0,0)],ex=[EC(-1,2,1),EC(-1,2,-1)]); F.add(59,p24,LR(p24,xs[1],1),ex=EC(1,3)); F.add(59,p24,LR(p24,xs[1],-1),ex=EC(-1,2))
# ════════ центральные наружные панели ════════
def zig(x,s0,s1,w=72,H=8.0):
    """зиг поперёк крыши: выступ наружу, концы скруглены"""
    c=CrossSection.square((.02,s1-s0-w),True).offset(w/2,JoinType.Round,2,16).translate((x,(s0+s1)/2)); return c,SH._lift([(c.offset(.4,JoinType.Round,2,16),-1.0),(c,-1.0),(c.offset(-H*.92,JoinType.Round,2,16),H-1.0)],1.0)
def center_panel(xr,xf,full,short=(),opening=None,holes=(),rear=True,front=True,mirrored=False):
    """лист: задняя кромка (rear) и продольные кромки подняты на толщину листа — нахлёст на соседние; передняя заходит под предыдущий лист"""
    xg=[xr,xr+22,xr+23,xf] if rear else [xr,xf]; sg=[-SE,-SE+21,-SE+22,SE-22,SE-21,SE]; Z=A([[.05 if (rear and i<2) or j in(0,1,4,5) else -1.0 for j in range(6)] for i in range(len(xg))]); G=np.stack([*np.meshgrid(xg,sg,indexing='ij'),Z],2); b=skin2(G+(0,0,1.0),G)
    if front: b=diff(b,[box(22.6,30,4,at=(xf,q*(SE-21.6),0),a='h'+('l' if q>0 else 'h')+'c') for q in(1,-1)])
    zz=[zig(x,-962,962) for x in full]+[zig(x,q*578 if q>0 else -962,962 if q>0 else -578) for x in short for q in(1,-1)]
    b=diff(b,[ext(c,3,-2) for c,_ in zz]); b=union(b,[z for _,z in zz])
    if opening is not None: P=A(opening,float); P=np.stack([P[:,0],[sY(y) for y in P[:,1]]],1); b=diff(b,ext(poly2(P),6,-3))
    b=diff(b,[cyl(d,8,-4).translate((x,s,0)) for x,s,d in holes]); return Part(W(b),PB)
opn=rrect(HT[0][0],HT[0][1],-Yh,Yh,HR_,14); HGY=300.0; YRV=(230.0,190.0,Yh+16.4)      # петли люка по |Y|; заклёпки комингса: спереди, сзади, у бортов
EX=[(495,0,6250),(-262,0,6265),(-544,0,6250),(-823,0,6190),(-1149,0,6160)]
p3=center_panel(J[1],J[0],[J[1]+105+210*i for i in range(3)],front=False); F.add(9,p3,ex=EX[0])
RIV=[(HT[0][1]+17,YRV[0]*q) for q in(1,-1)]+[(HT[0][0]-17,YRV[1]*q) for q in(1,-1)]+[(sum(HT[0])/2+x,q*YRV[2]) for x in(-175,175) for q in(1,-1)]+[(HT[0][0]-48,q*HGY+d) for q in(1,-1) for d in(-13,13)]      # заклёпки люка: 8 комингса, 4 петель
XP=XAX-J[2]                                                                # ось аварийного привода от передней кромки панели
p8=center_panel(J[2],J[1]+22,[J[2]+105+203*i for i in(5,4)],[J[2]+105+203*i for i in(3,2,1,0)],opn,[(J[1]+XP,0,19)]+[(x,sY(y),3.5) for x,y in RIV]); F.add(24,p8,ex=EX[1]); F.add(24,p8,Tr(-PIT,0,0),ex=EX[2])
p13=center_panel(J[4],J[3]+22,[J[4]+112+206*i for i in range(6)]); F.add(33,p13,ex=EX[3])
p16=center_panel(J[5],J[4]+22,[J[4]-105-210*i for i in range(4)],rear=False); F.add(38,p16,ex=EX[4])
# ════════ внутренние панели ════════
TL=LINING_T; HL=-LINING_OFF-TL; XJ1,XJ2=X1,-706.0                    # лицо обшивки; стыки № 1 и № 2 (впереди люка 1; ближе к люку штапик попал бы под фланец опоры стойки X=−780)
JI=[X0+17.5,XJ1,XJ2,X4,X6,X8,X9-31.0]
RACK=[(X9+LUG,1),(X8+LUG,1),(X6-LUG,1),(X6+LUG,1),(X4-LUG,1),(X8+LUG,-1),(X6-LUG,-1),(X6+LUG,-1),(X4-LUG,-1)]     # рамки багажника (рис. 75): X, борт
def lining(k,cuts=(),wide=False):
    x1,x0=JI[k]-(1 if k else 0),JI[k+1]+(1 if k<5 else 0); c=[]
    s=box(x1-x0,2*SL_,TL,at=((x0+x1)/2,0,HL),a='ccl')
    for (p,T,n) in RAIL:
        if x0-60<p[0]<x1+60: c+=[tf(cyl(7,30,-20,n=14),inv0(T)@Tr(q,31,0)) for q in(-36,36)]
    for X,s_,sx in STD:
        if x0-60<X<x1+60: c+=[cyl(7,20,HL-6,n=14).translate((X+d,s_,0)) for d in(-36,36)]+[cyl(7,20,HL-6,n=14).translate((X+sx*12,s_+32,0))]
    c+=[cyl(4.8,20,HL-6,n=12).translate((X,s_,0)) for X,s_ in KOZH if x0<X<x1]      # винты 4×18 кожуха механизма двери (рис. 77)
    for X,q in RACK: c+=[cyl(8,20,HL-6,n=14).translate((X,q*z,0)) for z in(SR1,SR2) if x0-10<X<x1+10]
    for X,q in [(X,1) for X in PL_L]+[(X,-1) for X in PL_R]:
        if x0<X<x1: c+=[cyl(5,20,HL-6,n=12).translate((X+d,q*SPL,0)) for d in(-75,75)]+[cyl(22,20,HL-6).translate((X,q*SPL,0))]
    return diff(s,c,*[cc for cc in cuts])
def inv0(T):
    """рамка площадки поручня из осей машины в развёртку"""
    p=pt(T); y,z=p[1],p[2]; s=sY(y)
    for _ in range(4): q=M3(0,s,HI)[1:]; s+=(y-q[0])/max(.3,abs(q[1]-0) and np.cos(math.atan2(abs(float(np.interp(abs(s),SN,_N[:,0]))),1)))
    X=T[:3,0]; a=math.degrees(math.atan2(X[1],X[0])); return Tr(p[0],s,HI)@Rz(round(a/90)*90)
def hcut(i,g=0.0): return [ext(poly2([(x,sY(y)) for x,y in rrect(HT[i][0]-g,HT[i][1]+g,-Yh-g,Yh+g,HR_+g,14)]),30,HL-10)]
ring=[cyl(157,30,HL-10).translate((XCV,0,0))]+[cyl(5,30,HL-10,n=12).translate((XCV+sx*58,sy*58,0)) for sx in(-1,1) for sy in(-1,1)]
SCR=[]                                                                      # саморезы штапиков: (x, s) — отверстия в обшивке
EXI=[(516,0,6130),(243,0,6110),(-92,0,6115),(-682,0,6080),(-961,0,6060),(-1286,0,6035)]; _dl=RF(150.,sY(560),HL,True); _ds=sY(float((_dl@A([0,28.8,0,1.]))[1])); LIN=[(8,0,()),(14,1,[cyl(16,30,HL-10,n=20).translate((150.,_ds+5.5,0))]+[cyl(3.0,30,HL-10,n=10).translate((150.+q,sY(560),0)) for q in(-55,55)]),(22,2,hcut(0)),(25,3,hcut(1)+ring),(31,4,()),(36,5,())]
# ════════ штапики ПА-145, ПА-144, канты ППР-062, наконечники, винты ════════
S145=poly2([(-17,0),(-17,1.2),(-10,6.0),(10,6.0),(17,1.2),(17,0)])-(rect2(14,3.0,0,(0,3.0))+poly2([(-7,4.4),(7,4.4),(5.75,4.8),(5.75,8),(-5.75,8),(-5.75,4.8)]))   # ПА-145: v=0 — лицо обшивки, v>0 — в салон; паз под кант посередине
KPT=[(-9.2,6.05),(-5.6,6.05),(-5.6,4.85),(-6.7,4.3),(-6.7,3.4),(-4.5,3.4),(-4.5,5.9),(4.5,5.9),(4.5,3.4),(6.7,3.4),(6.7,4.3),(5.6,4.85),(5.6,6.05),(9.2,6.05),(8.6,7.1),(3.5,7.7),(-3.5,7.7),(-8.6,7.1)]; KANT=poly2(KPT)
toH=lambda c: c.mirror((0,1)).translate((0,HL))       # высота v → глубина h
CAPE=5.0; CAPI=9.0                                                          # вылет штапика за винт; кант кончается до наконечника
def cap():
    """наконечник: колпачок на конец штапика, винт через бобышку; ось винта — начало, закрытый торец к +x"""
    o=hull(ext(poly2([(-18.9,.75),(-18.9,2.2),(-10.8,8.3),(10.8,8.3),(18.9,2.2),(18.9,.75)]),17,-9).transform(A([[0,0,1,0],[1,0,0,0],[0,1,0,0]],float)),rbox(3,20,7.2,1.2,at=(9.2,0,.75),a='ccl')) ; i=ext((poly2([(-17.6,-3),(-17.6,1.85),(-10.3,6.6),(10.3,6.6),(17.6,1.85),(17.6,-3)])),CAPE+.3+10,-10).transform(A([[0,0,1,0],[1,0,0,0],[0,1,0,0]],float))
    b=union(diff(o,i),box(13,10.2,5.4,at=(-2,0,1.8),a='ccl')); return Part(diff(b,cyl(4.5,20,-5,n=14),cyl(8.2,10,5.4,n=16)),'plastic_grey')
CP=cap(); SV=5.4
def bead_t(s0,s1):
    """поперечный штапик по дуге, s0…s1 — оси крайних винтов; → (штапик, кант)"""
    b=bS(toH(S145),s0-CAPE,s1+CAPE); b=diff(b,[cyl(4.6,30,HL-15,n=12).translate((0,s,0)) for s in(s0,s1)]); return Part(W(b),'alu'),Part(W(bS(toH(KANT),s0+CAPI,s1-CAPI)),'plastic_grey')
PG=[(5.75,6.0),(5.75,4.8),(7,4.4),(7,1.5),(-7,1.5),(-7,4.4),(-5.75,4.8),(-5.75,6.0)]                                # паз под кант (справа налево)
S144=sec([(SB0+u,HL-v) for u,v in [(-17,0),(14.4,0),(14.4,-2.65),(17,-2.65),(17,1.4),(10,6.0)]+PG+[(-10,6.0),(-17,1.2)]]); KSEC=sec([(SB0+u,HL-v) for u,v in KPT])
def bead_l(L):
    """продольный штапик ПА-144 (левый борт): x=0…L между осями винтов; дальний край опущен на полку пояса"""
    return Part(diff(bX(S144,-CAPE,L+CAPE),[tf(cyl(4.6,30,-15,n=12),RF(x,SB0,HL)) for x in(0,L)]),'alu'),Part(bX(KSEC,CAPI,L-CAPI),'plastic_grey')
def ends_t(x,s0,s1,ex):
    for s,d in((s0,-1),(s1,1)): F.add(5,CP,RF(x,s,HL,True,(0,d)),ex=A(ex)+(0,d*70,-60)); F.add(6,F.P(6),RF(x,s,HL-SV,True),ex=A(ex)+(0,d*70,-190)); SCR.append((x,s))
sa,sb=SB-SW2,SB+SW2; sc=SL_-22.0                                          # винты: край средней части, начало и конец боковой
kEND=lambda ex: tuple(A(ex)+(0,0,-45))
def put_t(x,rows,s0,s1,part,sd,ex,ka):
    T=LR(None,x,sd); F.add(rows[0],part[0],T,ex=ex); F.add(rows[1],part[1],T,ex=kEND(ex)); u,v=(s0,s1) if sd>0 else (-s1,-s0); ends_t(x,u,v,ex)
full,mid_,side_,long_=bead_t(-sc,sc),bead_t(-sa,sa),bead_t(sb,sc),bead_t(-sa,sc)
EL=[(360,0,6060),(70,0,6060),(-300,0,6035),(-790,0,6020),(-1100,0,5990)]
put_t(XJ1,(53,17),-sc,sc,full,1,EL[0],1)
put_t(XJ2,(16,17),sb,sc,side_,-1,EL[1],1); put_t(XJ2,(110,111),-sa,sc,long_,1,EL[1],1)
put_t(X4,(16,17),sb,sc,side_,-1,EL[2],1); put_t(X4,(27,28),-sa,sa,mid_,1,EL[2],1); put_t(X4,(41,42),sb,sc,side_,1,EL[2],1)
put_t(X6,(41,42),sb,sc,side_,-1,EL[3],1); put_t(X6,(51,52),-sa,sa,mid_,1,EL[3],1); put_t(X6,(41,42),sb,sc,side_,1,EL[3],1)
put_t(X8,(45,46),sb,sc,side_,-1,EL[4],1); put_t(X8,(51,52),-sa,sa,mid_,1,EL[4],1); put_t(X8,(41,42),sb,sc,side_,1,EL[4],1)
# продольные: справа три (между проёмами дверей), слева два
xF,xE=X0-34,X9+34                                                           # крайние винты
DR=[(OPEN['door'][2]+16,xF),(-4204.0+14,OPEN['door'][1]-38),(xE,-4204.0-14)]; HL_=HL
def put_l(rows,x0,x1,sd,ex):
    L=x1-x0; b,k=bead_l(L); T=Tr(x0,0,0) if sd>0 else flip@Tr(-x1,0,0); F.add(rows[0],b,T,ex=ex); F.add(rows[1],k,T,ex=kEND(ex))
    for x,d in((x0,-1),(x1,1)): F.add(5,CP,RF(x,sd*SB0,HL,True,(d,0)),ex=A(ex)+(d*70,0,-60)); F.add(6,F.P(6),RF(x,sd*SB0,HL-SV,True),ex=A(ex)+(d*70,0,-190)); LSC.append((x,sd))
LSC=[]
for rows,(x0,x1),e in(((10,11),DR[0],(480,-330,6260)),((29,30),DR[1],(-380,-330,6260)),((34,35),DR[2],(-1000,-330,6260))): put_l(rows,x0,x1,-1,e)
xh=(xF+xE)/2
for (x0,x1),e in(((xh+14,xF),(300,520,6010)),((xE,xh-14),(-900,520,6010))): put_l((49,50),x0,x1,1,e)
# облицовочные профили: передний (узкий) и задний (широкий, перекрывает стык с куполом задка)
def trim_sec(a,b,tip=0):
    """планка с пазом под кант: от −a до +b по x; tip — подгиб дальнего края к соседней панели (минус — отгиб от неё: обшивка купола задка уходит вниз)"""
    o=[(-a,0),(-a,1.2),(-10,6.0),(10,6.0),(14.5,2.6),(b-6,1.65),(b,1.25-.9*tip),(b-.6,.25-.9*tip),(b-6.5,.25-.5*tip),(13,.25),(12.5,0)] if b>20 else [(-a,0),(-a,1.2),(-10,6.0),(10,6.0),(b,1.2),(b,0)]
    return poly2(o)-(rect2(14,3.0,0,(0,3.0))+poly2([(-7,4.4),(7,4.4),(5.75,4.8),(5.75,8),(-5.75,8),(-5.75,4.8)]))
def trim_p(x,c,rows,ex,sg):
    c=toH((c if sg>0 else c.mirror((1,0))).translate((0,.1))); S6=np.linspace(-SL_+88,SL_-88,6); b=diff(bS(c,-SL_+8,SL_-8),[cyl(4.6,30,HL-15,n=12).translate((0,s,0)) for s in S6]); F.add(rows[0],Part(W(b),'alu'),Tr(x,0,0),ex=ex); F.add(rows[1],Part(W(bS(toH(KANT),-SL_+8,SL_-8)),'plastic_grey'),Tr(x,0,0),ex=kEND(ex))
    F.add(7,F.P(7),[RF(x,s,HL-1.5,True) for s in S6],ex=tuple(A(ex)+(0,0,-160))); SCR.extend((x,s) for s in S6)
XT1,XT2=X0+6,X9-2
trim_p(XT1,trim_sec(17,30,-1.0),(3,4),(640,0,6030),1); trim_p(XT2,trim_sec(18,68,-1.05),(39,40),(-1600,0,5900),-1)
# пояса: внутренний короб угла крыши, гладкой стенкой в салон; отверстия под винты продольных штапиков — в верхней полке
SP0,HP_=SL_+1,-57.0; _z=np.linspace(1100,1235,2701); SPK,SP1=[float(_z[int(np.argmin(np.abs(M3(0,_z,HI)[:,2]-z)))]) for z in(2641.5,2619.8)]      # конец короба; низ отбортовки перекрывает верхний пояс боковины
belt_=sec(SH._strip([(SP0,HI-.05),(SP0+28.5,HI-.05),(SP0+33.5,HP_),(SPK-15,HP_),(SPK-10,HI-.05),(SP1,HI-.05)],1.2,0,-1,sharp=True))
L29=1829.0; L28=(LEN-L29-.4)/2; xc=[xa-L28/2,xa-L28-.2-L29/2,XR+.5+L28/2]
SBR=1126.0; BRK=[(X+q*65+d,sd) for X,sd,q in((X9+LUG,1,1),(X4-LUG,1,-1),(X8+LUG,-1,1),(X4-LUG,-1,-1)) for d in(-14,14)]      # винты М4 концевых кронштейнов багажника в поясе
def belt_p(L,cs): g=lambda P: sorted({round((x-c)*sd,2) for c in cs for x,sd in P if abs(x-c)<L/2-3}); return Part(diff(bX(belt_,-L/2,L/2),[tf(cyl(3.2,30,-15,n=10),RF(x,SB0,HI)) for x in g(LSC)],[tf(cyl(4.8,16,-8,n=12),RFf(x,SBR,HP_)) for x in g(BRK)]),PI_)
p28,p29=belt_p(L28,(xc[0],xc[2])),belt_p(L29,(xc[1],))
_nt=[box(82,60,60,at=(k*(L28/2-81),1067,2610.0),a=('l' if k>0 else 'r')+'ch') for k in(1,-1)]; p28=SH.cut(p28,_nt)      # у концов нижняя кромка подрезана: там верхний пояс боковины уходит внутрь по загибу угла (рис. 66, 67), и отбортовка лежит на нём сверху — без просвета
for sd in(1,-1): F.add(65,p28,[LR(p28,xc[0],sd),LR(p28,xc[2],sd)],ex=[EC(sd,0,1),EC(sd,0,-1)]); F.add(67,p29,LR(p29,xc[1],sd),ex=EC(sd,0))
# обшивка — после раскладки винтов
P55=[tf(cyl(d,24,-12,n=18),T) for T,d in zip(port(55,'проход обшивка у двери',default=[frame((x,-930,2744.3),(0,-.346,.938),(1,0,0)) for x in(-1420,-1250)]),(11,9.5))]      # провода рис. 55 к приводу двери и плафону подножки: проходят над обивкой и входят в кожух сверху, за его верхней кромкой
for row,k,c in LIN: F.add(row,Part(diff(W(lining(k,list(c)+[cyl(5,30,HL-10,n=12).translate((x,s,0)) for x,s in SCR])),P55 if k==2 else []),'panel_hdf'),ex=EXI[k])
# ════════ дубли и повторы таблицы ════════
F.dups(); F.skip(1,'ASM',of=[9,24,33,38,68,83,93,8,14,22,25,31,36])
F.skip(55,'DUP',of=53,note='строка поз. 22 напечатана дважды — в конце стр. 164 и в начале стр. 165; физически штапик один'); F.skip(56,'DUP',of=17,note='кант этого же штапика уже учтён в строке 17 (3 шт.: два для поз. 6 и один для поз. 22)'); F.skip(54,'DUP',of=52,note='повтор строки 52: кант 3205-5702068 ставится только на два штапика поз. 21')
# ════════ посадочные места ════════
F.port('плафон',[RF(X,SPL,HL,True) for X in PL_L]+[RF(X,-SPL,HL,True) for X in PL_R],'плафоны салона на обшивке потолка: +Z вниз, +X вперёд; два винта М4 на ±75 мм по X (гайки в кронштейнах), отверстие под провод Ø22 в центре',d=4,P=.7,dx=75.0)
F.port('плафон водителя',RF(150.0,sY(560),HL,True),'плафон места водителя на обшивке: +Z вниз; два отверстия под винты на ±55 по X, ввод провода Ø16 на 28,8 мм по +Y рамки',d=4)
F.port('люк',[Tr(sum(h)/2,0,float(_H[0,1])) for h in HT],'центры мест люков на наружном листе, +Z вверх; третий проём закрыт панелью без люка (74.033, 74.031)',L=HT[0][1]-HT[0][0],W=2*Yh,r=HR_,n_open=2,HGY=HGY,YRV=YRV)
F.port('люк заклёпки',[RF(x-PIT*i,sY(y),0) for i in(0,1) for x,y in RIV],'отверстия Ø3,5 у проёмов люков 1 и 2: по 8 под облицовочный профиль и по 4 под петли',d=3.3)
F.port('аварийный привод',[RF(XAX,0,HD-2,True)],'полка кронштейна поз. 46 снизу; ось привода; отверстие Ø19 в наружном листе по той же оси',HD=HD,xc=XCV,holes=58.0)
F.port('рычаги люков',[Tr(x,q*LY,LZ) for x in(XH1,XH2) for q in(1,-1)],'верх уголков нижних кронштейнов (горизонтально, +Z вверх): люк 1 левый, правый, люк 2 левый, правый',d=14,YL=YL)
F.port('поручень',[RF(q[0],q[1],HL,True,(1,0) if abs(T[0,0])>.5 else (0,1)) for p,T,n in RAIL for q in [pt(inv0(T),(0,31,0))]],'опоры поручней на обшивке потолка: +Z вниз; два винта М6 на ±36 мм по X рамки, в центре окно Ø30. Порядок: '+'; '.join(f'{n} X={p[0]:.0f} Y={p[1]:.0f}' for p,T,n in RAIL),d=6,P=1.0,dx=36.0)
F.port('опоры стоек',[RFf(x,s_,HL,True) for x,s_,sx in STD],'верхние опоры вертикальных стоек рис. 86 на обшивке, +Z вниз, +X вперёд: 0 — стойка у заднего угла подножки (поз. 32), 1 — стойка на подиуме (поз. 33); винты М6 на ±36 мм по X, саморез М6×30 в 32 мм к стрингеру и 12 мм по X',d=6,P=1.0,dx=36.0,third=[(sx*12.,32.) for x,s_,sx in STD])
SA_=[(X1,1),(X1,-1),(X2,1),(X2,-1),(X3,1),(X3,-1),(X4,1),(X4,-1),(X5,-1),(X6,1),(X6,-1),(X7,1),(X7,-1),(X8,1),(X8,-1)]
for sd,nm in((1,'левая'),(-1,'правая')): F.port('проводка '+nm,[RF(x,sd*SW_,-21)@Ry(90) for x in sorted({X0,X9,*([POSTS_L[0]] if sd>0 else []),*[x for x,q in SA_ if q==sd]},reverse=True)],'канал жгута над обшивкой: отверстия Ø24 в стенках дуг, спереди назад; +Z вперёд',d=24)
F.port('багажник',[RF(X,q*z,HL,True) for X,q in RACK for z in(SR1,SR2)],'рамки багажных полок: пары точек (у прохода, у окна) — '+', '.join(f"{'левая' if q>0 else 'правая'} X={X:.0f}" for X,q in RACK)+'; гайки М6 на лапках дуг, +Z вниз',d=6,P=1.0,depth=11.5)
F.port('багажник пояс',[RFf(X,q*SBR,HP_-1.25,True) for X,q in BRK],'отверстия Ø4,8 в поясе крыши под винты концевых кронштейнов багажника (по паре на конец: левая сзади, левая спереди, правая сзади, правая спереди); +Z в салон',d=4)
F.port('верхняя опора',[RF(X51,s,HL,True) for s in(150,206,262)],'профиль крепления верхней опоры (поз. 51): гайки М6, +Z вниз',d=6,P=1.0)
F.port('кожух двери',[RF(X4+WB_+.1+q,s35,HL,True) for q in(60,(X3-X4)/2-WB_,X3-X4-2*WB_-60)],'профиль крепления кожуха над пассажирской дверью (поз. 35): отверстия Ø5, +Z вниз',d=5)
F.port('стык передок',Tr(XF,0,float(_H[0,1]))@Ry(90),'плоскость стыка наружных панелей с передком, X=815'); F.port('стык задок',Tr(XR,0,float(_H[0,1]))@Ry(-90),'плоскость стыка наружных панелей с задком, X=−5040')
# ════════ принятое без источника ════════
F.notes+=['Рис. 74: полки передней и задней дуг отбортованы на 7 мм за кромки панелей передка и задка, чтобы стык листов не просвечивал, — допущение, на чертеже кромка не показана','Крыша построена между стыками X_SIDE (815…−5040): на рис. 74 центральные панели в сумме дают ≈5880 мм, а купола над лобовым и задним стёклами принадлежат панелям 63.062 и 72.003; число X_ROOF из layout (−5480…1060) относится ко всей поверхности крыши вместе с куполами.',
'Люков два: крышек, уплотнителей и облицовочных профилей по 2, петель 4, продольных профилей проёма 4 (рис. 76), панелей с люком 2 и одна панель «без люка» 4234-5701090, внутренняя панель № 4 «без выреза под люк». Третье место (X −4018…−3378) закрыто панелями 74.033 и 74.031, поперечины проёма на нём сохранены (6 шт. = 3×2).',
'Проём люка 640 (вдоль) × 920 (поперёк), радиус углов 90, задняя кромка в 124 мм от заднего стыка своей панели — из layout (чертёж рис. 74); стыки центральных панелей считаются от люков.',
'Рёбра наружных панелей: у панели с люком два длинных впереди и по четыре коротких с боков, как на чертеже; места, шаг 203…210 мм, ширина 72 и высота 8 мм — по теням и силуэту на photo_rear_right_side.jpg. На чертеже ряд рёбер сдвинут вперёд примерно на 60…80 мм против фотографии.',
'Нижняя кромка центральных панелей Z=2720 — по стыку на двух фотографиях; боковые панели гладкие (линии на чертеже — образующие гнутого листа), внизу отбортовка над капельником рис. 66 и 67.',
'Впереди X≈415 крыша опускается к передку: лист, дуга, продольные профили, обшивка и карнизы перенесены на поверхность кузова layout.py, поэтому стык с рис. 63 без ступеньки. На photo_right.jpg спуск больше: ось крыши у стыка X=815 на Z≈2820, в модели — 2850.',
'Стыки панелей и люки на photo_rear_right_side.jpg стоят на 25…50 мм дальше назад, чем в модели (на photo_right.jpg — на 10…45): места люков заданы в layout.py, оставлено.',
'Стык внутренних панелей № 1 и № 2 — X=−706, впереди люка 1: ближе к люку штапик попал бы под фланец опоры стойки X=−780.',
'Внутренние панели — окрашенная ДВП 3 мм (панель крепится штапиками с саморезами, сварки и рёбер на чертеже нет).',
'На общем виде стр. 4 нарисованы три люка (исполнение с тремя); по таблице 32053-07 крышек две, на третьем месте — цельная панель 4234-5701090 с шестью сплошными зигами.',
'Поперечина без номера позиции между поз. 31 и 50 на чертеже не построена: в таблице для 32053-07 центральных дуг четыре (поз. 39, 45, 47, 49), вторая дуга поз. 45 есть только у ПАЗ-4234.',
'Повторы таблицы на границе страниц 164/165 (строки 54, 55, 56) сведены: 17 штапиков + 2 облицовочных профиля = 19 кантов, 34 наконечника и 34 винта 4×25 (по одному на конец штапика), 12 винтов 4×30 — на облицовочные профили.',
'Сечения приняты: дуги — шляпный профиль 40×40×1,5, стрингеры — короб 40×40×2, карнизный профиль 26×40×2, пояс — гнутый лист 1,2, обшивка 3 мм; ',
'Плафоны, опоры поручней, уголки рычагов расставлены по рис. 74 (масштаб 6,53 мм/пикс); кронштейны плафонов вынесены на 82 мм от оси стрингера, чтобы плафон не заходил под багажную полку; левый уголок аварийного привода входит в левый стрингер (74.093), правый — 76.010.',
'На стрингерах добавлены площадки с гайками М6 под все четыре подвеса поз. 22 рис. 86 (слева X −3838, −2735, −1400, справа −2782) и две широкие площадки под верхние опоры вертикальных стоек (X −1725 и −780): на рис. 74 каталога они не прорисованы, но без них поручни держать нечему.']
# ════════ спуск крыши к передку: всё, что впереди XZ, переносится с ровной призмы на настоящую поверхность кузова (layout.py) ════════
def _sect(x):
    """сечение поверхности кузова на станции x (левая половина, снизу от Z=2560 до оси): плотная ломаная (|Y|,Z)"""
    zt=2900.0
    if front_x(2899.9,0)<x: zt=float(np.interp(-x,-A([front_x(z,0) for z in np.linspace(2600,2899.9,300)]),np.linspace(2600,2899.9,300)))
    o=[]
    for z in np.r_[np.linspace(2560,2800,49),2800+(zt-2800)*np.sin(np.linspace(0,pi/2,42))[1:]]:
        w=side_y(z)
        if front_x(z,w-.01)>=x: y=w
        elif front_x(z,0)<=x: y=0.0
        else:
            a,b=0.0,w-.01
            for _ in range(22): m=(a+b)/2; a,b=(m,b) if front_x(z,m)>x else (a,m)
            y=a
        o.append((y,z))
    o=A(o); o=o[np.r_[True,np.linalg.norm(np.diff(o,axis=0),axis=1)>.02]]; o[-1,0]=0.0; l=np.r_[0,np.cumsum(np.linalg.norm(np.diff(o,axis=0),axis=1))]; t=np.linspace(0,l[-1],1201); c=np.stack([np.interp(t,l,o[:,k]) for k in(0,1)],1); g=np.gradient(c,axis=0); g=np.stack([np.convolve(np.pad(g[:,k],9,mode='edge'),np.ones(19)/19,'valid') for k in(0,1)],1); g/=np.linalg.norm(g,axis=1,keepdims=True); return c,np.stack([g[:,1],-g[:,0]],1)
_c0,_n0=_sect(-2000.0); _xs=np.arange(XF-900.0,XF+.1,25.0); _se=[_sect(min(x,XF-.05)) for x in _xs]; _bad=[i for i,(c,n) in enumerate(_se) if np.abs(c-_c0).max()>.35]; XZ=float(_xs[max(0,_bad[0]-1)]) if _bad else 1e9      # XZ — отсюда вперёд крыша уже не призма
_CX=np.array([c-_c0 for c,n in _se]); _NX=np.array([n-_n0 for c,n in _se]); _NX[:,-1]=0; _CX[:max(0,_bad[0]) if _bad else 0]=0; _NX[:max(0,_bad[0]) if _bad else 0]=0
def fit(V):
    """точки машины с ровной призмы крыши → на поверхность кузова у передка"""
    V=np.atleast_2d(A(V,float)); y=np.abs(V[:,1]); sg=np.where(V[:,1]<0,-1.,1.); q=np.stack([y,V[:,2]],1); i=np.zeros(len(V),int)
    for a in range(0,len(V),4000): i[a:a+4000]=((q[a:a+4000,None]-_c0[None,::4])**2).sum(2).argmin(1)*4
    d=q-_c0[i]; t=np.stack([-_n0[i,1],_n0[i,0]],1); u=np.clip(i+(d*t).sum(1)/(np.linalg.norm(_c0[1]-_c0[0])),0,1200); h=(d*_n0[i]).sum(1); j=np.minimum(u.astype(int),1199); f=u-j; X=np.clip((V[:,0]-_xs[0])/25.0,0,len(_xs)-1.0001); k=X.astype(int); g=X-k
    def I_(T): a=T[k,j]*(1-f)[:,None]+T[k,j+1]*f[:,None]; b=T[k+1,j]*(1-f)[:,None]+T[k+1,j+1]*f[:,None]; return a*(1-g)[:,None]+b*g[:,None]
    e=I_(_CX)+h[:,None]*I_(_NX); return np.stack([V[:,0],sg*(y+e[:,0]*np.minimum(1,y/20)),V[:,2]+e[:,1]],1)
def fit_T(T):
    """рамку (крепёж, посадочное место) — жёстко, с поворотом по новой поверхности"""
    T=A(T,float); o=T[:3,3]; q=fit(np.stack([o,o+T[:3,0]*8,o+T[:3,1]*8])); X=unit(q[1]-q[0]); Z=unit(np.cross(X,q[2]-q[0])); return frame(q[0],Z,X)
if _bad:
    _lv=[x for x in(XZ,*(XF-A([900,780,680,600,520,440,370,310,255,205,160,120,85,55,27,0]))) if x>=XZ-.1]; _new=[]; _done={}
    for u,i,W_,e in F.inst:
        P_=F.parts[i]; q=P_[0] if isinstance(P_,tuple) else P_; a,b=q.tf(W_).bbox()
        if b[0]<=XZ: _new.append((u,i,W_,e)); continue
        if int(u.split('.')[1]) in(5,6,7): _new.append((u,i,fit_T(W_),e)); continue
        w=SH._warp(q.tf(W_),np.eye(4),[(0,_lv)],fit,.03); F.parts.append(w); _new.append((u,len(F.parts)-1,np.eye(4),e))
    F.inst[:]=_new; _u=sorted({i for _,i,_,_ in F.inst}); _m={i:k for k,i in enumerate(_u)}; F.parts[:]=[F.parts[i] for i in _u]; F.inst[:]=[(u,_m[i],w,e) for u,i,w,e in F.inst]; print('  спуск к передку: впереди X=%.0f перенесено деталей %d'%(XZ,sum(1 for q in F.inst if np.allclose(q[2],np.eye(4)))))
    for v in F.ports.values(): v['T']=[fit_T(t) if t[0,3]>XZ else t for t in v['T']]
F.view=dict(dir='45,35.26',ex=1.0)
F.save()
