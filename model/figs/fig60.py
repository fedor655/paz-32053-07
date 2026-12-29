"""Рис. 60 — кожухи арок колёс, настил и коврики пола ПАЗ-32053-07: доски, коврики, профили, полик водителя, подиум, крышка КПП, подножки."""
import sys,os; sys.path.insert(0,os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from registry import *; from registry import load; from layout import *; import sheet as SH
F=Fig(60); F.dups(); G=.12                                    # G — зазор между прилегающими поверхностями
# ═════════ 1. уровни и границы ═════════
B0,B1=PLY; FT=3.0; FZ=FLOOR_Z; WL=1205.0                      # фанера, толщина и верх ковра, внутренняя грань обивки борта
BASE=1066.0                                                   # верх арок/панелей под подиумом и труб надстройки: 1090 = 1066 + доска, прокладка, утеплитель, коврик
RT=ARCH_F['top']; PZ=PODIUM_Z; XA,XB=ARCH_F['x0'],ARCH_F['x1']; YL,YR_=ARCH_F['yl'],-ARCH_F['yl']; XP=PODIUM_L['x1']; XP0=PODIUM_R['x0']
RX0,RX1,RY,RTOP=ARCH_R['x0'],ARCH_R['x1'],ARCH_R['y'],ARCH_R['top']; KX0,KY0,KY1=KPP_COVER['x0'],KPP_COVER['y0'],KPP_COVER['y1']
KXK,KX1=-287.0,-4.0                                           # перелом крышки КПП (скат 38°) и её передний край — перед задней стенкой капота (X=20)
SX0,SX1,SY,SZ1,SZ2=STEP['x0'],STEP['x1']-1.4,STEP['y']-8.5,OPEN['door'][3]-9.0,round((OPEN['door'][3]-9.0+FLOOR_Z)/2); SYD,SYR=-1178.0,-1149.5  # нижняя ступень — вровень с порогом проёма (низ проёма снят с фото, Z=476), на 9 ниже — под губы двери рис. 77; верхняя — посередине до пола; SYR — наружный край задней стенки и пола у двери; подножка: передняя стенка — вплотную к консоли № 4, внутренняя — к пластине кронштейна рессоры на лонжероне; наружный край нижней ступени
T8=1.5                                                        # толщина облицовочных панелей подножки 88, 95
QX0,QX1,QY,QYD,QZ=RSTEP['x0'],RSTEP['x1'],RSTEP['y0'],-1160.0,RSTEP['z']; QXP,QYP=-5090.0,-1070.0   # задняя подножка (край — перед уплотнителем закрытой двери) и карман пола у двери
JX=FX['n3']; YC=-19.0; YS=(425.0,-436.0)                      # поперечный стык досок на поперечине № 3, продольный стык, оси профилей дорожки
SEAT=[tuple(t[:2,3]) for t in port(81,'сиденье водителя болты',default=[Tr(x,y,0) for x in(90,396) for y in(882,498)])]; FRS=[(-420+dx,-940+dy) for dx in(130,-130) for dy in(140,-140)]   # болты сиденья водителя (рис. 81) и правого переднего
DF=DRV_FLOOR; DS=DF-4.0                                       # верх коврика полика и верх стали полика
# ═════════ 2. инструменты ═════════
OUT=poly2(outline(883.0))
def INN(o): return OUT.offset(-float(o),JoinType.Round,2,48)
def R2(x0,x1,y0,y1): return CrossSection.square((float(abs(x1-x0)),float(abs(y1-y0)))).translate((float(min(x0,x1)),float(min(y0,y1))))
def onX(cs,x0,x1): return on('yz',ext(cs,abs(x1-x0),min(x0,x1)))           # эскиз (y,z) → вдоль X
def onY(cs,y0,y1): return on('xz',ext(cs,abs(y1-y0),-max(y0,y1)))          # эскиз (x,z) → вдоль Y
def shX(p,t,r,x0,x1): return onX(strip2(p,t,r),x0,x1)        # гнутый лист: ломаная (y,z) по середине толщины
def shY(p,t,r,y0,y1): return onY(strip2(p,t,r),y0,y1)
def bx(x0,x1,y0,y1,z0,z1): return box(abs(x1-x0),abs(y1-y0),abs(z1-z0),at=(min(x0,x1),min(y0,y1),min(z0,z1)),a='lll')
def hswp(p,sec,z=0.0,s=1):
    """профиль сечения sec [(d,z)…] вдоль плоской ломаной p (x,y); d — влево (s=1) или вправо (s=−1) от хода, углы — на ус"""
    p=np.asarray(p,float)[:,:2]; k=len(p); T=np.diff(p,axis=0); T/=np.linalg.norm(T,axis=1,keepdims=True); n=np.stack([-T[:,1],T[:,0]],1)*s; q=np.asarray(sec,float); L=[]
    for i in range(k): m=n[max(0,i-1)]+n[min(k-2,i)]; m=m/max(1e-9,m@m)*2; L.append(np.column_stack([p[i]+q[:,:1]*m,q[:,1]+z]))
    return loft(np.array(L))
def plen(p): return float(np.linalg.norm(np.diff(np.asarray(p,float)[:,:2],axis=0),axis=1).sum())
def walk(p,s):
    """точка и касательная ломаной p на расстоянии s от начала (s<0 — от конца)"""
    p=np.asarray(p,float)[:,:2]; d=np.linalg.norm(np.diff(p,axis=0),axis=1); c=np.r_[0,np.cumsum(d)]; s=s if s>=0 else c[-1]+s; i=int(np.clip(np.searchsorted(c,s,'right')-1,0,len(d)-1)); return p[i]+(p[i+1]-p[i])*(s-c[i])/d[i],(p[i+1]-p[i])/d[i]
def ribs(cs,z,t,hr=1.2,p=9.0,w=4.0,ax='x',edge=4.0):
    """рифлёный коврик: основа z…z+t, рёбра высотой hr вдоль оси ax с шагом p"""
    b=cs.bounds(); n=int((b[3]-b[1] if ax=='x' else b[2]-b[0])//p); c0=((b[1]+b[3]) if ax=='x' else (b[0]+b[2]))/2-(n-1)*p/2
    C=CrossSection.batch_boolean([R2(b[0],b[2],c0+i*p-w/2,c0+i*p+w/2) if ax=='x' else R2(c0+i*p-w/2,c0+i*p+w/2,b[1],b[3]) for i in range(n)],OpType.Add)
    return ext(cs,t,z)+ext(C^cs.offset(-edge,JoinType.Miter,2),hr+.3,z+t-.3)
def dent(sh,cs,z,dep,t,s=6.0):
    """выштамповка в горизонтальном листе (верх листа z, толщина t): выпуклый контур cs, глубина dep вниз (<0 — вверх), скос стенок s"""
    c2=cs.offset(-s,JoinType.Round,2,16); e=.02; up=dep<0; dep=abs(dep); o=cs.offset(t*.6,JoinType.Round,2,16); o2=c2.offset(t*.6,JoinType.Round,2,16); hh=lambda A,za,B,zb: hull(ext(A,e,za),ext(B,e,zb))
    if up: S=hh(cs,z-t-e,c2,z-t+dep-e); U=hh(o,z-t,o2,z+dep-e)
    else: S=hh(cs,z,c2,z-dep); U=hh(o,z-e,o2,z-dep-t)
    return (sh-ext(cs.offset(.02),t+2*e,z-t-e))+(U-S)
def rr(w,h,r,x=0,y=0,a=0): return rect2(w,h,r).rotate(a).translate((float(x),float(y)))
# — крепёж: рамка одновременно ставит винт и сверлит все детали, через которые он проходит
FAST={}; TOOL=[]
def fix(key,T,segs,ex=(0,0,0),only=None):
    """key — вид крепежа; T — рамка(и): опорная плоскость головки, +Z наружу; segs — отверстия по оси [(z0,z1,Ø[,Ø2])]; only — сверлить только детали с этими именами"""
    for t in ([T] if np.shape(T)==(4,4) else T): FAST.setdefault(key,[]).append((t,np.asarray(ex,float))); TOOL.append((t,tuple(segs),only))
def bore(T,segs,only=None):
    for t in ([T] if np.shape(T)==(4,4) else T): TOOL.append((t,tuple(segs),only))
S4=((4,-18.4,3.6),); S4L=((4,-25.4,3.6),); S6=((.5,-3.2,12.4,6.0),(-3.1,-31,5.4))      # саморезы 4×18, 4×25; потайной М6×30
P=[]
def put(name,row,body,mat='steel',ex=(0,0,0),ply=None,dr=True,nm=None):
    """деталь в осях машины; body — тело или части [(тело,материал,имя,вынос)…]; ply=(нормаль,отметка,толщина) — показать слои фанеры на торцах"""
    P.append(dict(name=name,row=row,b=[(body,mat)] if isinstance(body,Manifold) else [tuple(q) for q in body],ex=ex,ply=ply,dr=dr,nm=nm)); return body
def UP(x,y,z): return Tr(float(x),float(y),float(z))
def coat(b,dirs,mat='paint_black',base='panel_int',t=.5):
    """лист, окрашенный с одной стороны: слой t у граней с нормалями dirs [(нормаль[,коробка])…] — чёрный (мастика), остальное — base"""
    L=[]
    for q in dirs: d,B=(q,None) if len(q)==3 else q; k=(b-b.translate(tuple(-t*float(v) for v in d)))^b.translate(tuple((t+.12)*float(v) for v in d)); L.append(k if B is None else k^B)
    k=union(L); q=[p for p in k.decompose() if 2*p.volume()>.12*p.surface_area()]; k=union(q) if q else k; r=b-k; return [(r,base),(k,mat)]
def DN(x,y,z): return Tr(float(x),float(y),float(z))@Rx(180)
# ═════════ 3. сечения профилей (по разрезам А-А, В-В, М-М, Р-Р, видам П и Б) ═════════
def pa189(b=40.0,h=26.0,t=2.5):
    """ПА-189, наружный угол: d>0 — полка на полу (рифлёная), z<0 — полка вниз по стенке"""
    q=[(-t,-h+2.5),(-t,t*.3),(-t*.5,t*.85),(0,t)]
    for i in range(4):
        a=6+i*6.0
        if a+3<b-5: q+=[(a,t),(a+.5,t+.8),(a+2.4,t+.8),(a+2.9,t)]
    return q+[(b-5,t),(b,.9),(b,G),(0,G),(-G,0),(-G,-h)]
def pa188(a=28.0,t=2.5): return [(G,a),(G,2.0),(2.0,G),(a,G),(a,.9),(a-3.5,t),(t+2.0,t),(t,t+2.0),(t,a-3.5),(.9,a)]      # ПА-188, внутренний угол: d — от стенки, z — от пола
def pk(l=11.5,b=44.0,t=2.5):
    """ПК 02109-6: широкая полка с тремя канавками (d>0) и отгиб l вниз по кромке d=0"""
    q=[(-t,-l),(-t,t*.45),(-t*.55,t*.9),(0,t)] if l>0 else [(0,G),(0,t*.6),(2,t)]
    for i in range(3): a=11+i*10.0; q+=[(a,t),(a+.7,t-1),(a+3.3,t-1),(a+4,t)]
    return q+[(b-5,t),(b,.8),(b,G)]+([(-G,G),(-G,-l)] if l>0 else [])
def ang(a,b,t,r=1.2): return [(-t,-a),(-t,t-r),(-t+r,t),(b-1,t),(b,t-.8),(b,G),(-G,G),(-G,-a)]                # облицовочный уголок на наружный угол: полка b на полу, a вниз
def angi(a,b,t,c=5.0): return [(G,a),(G,c),(c,G),(b,G),(b,t*.6),(b-1.5,t),(t+1.5,t),(t,t+1.5),(t,a-1.5),(t*.6,a)]        # во внутренний угол
def wtrim(h=30.0,d=9.2,t=2.0): return [(1.9,0),(d-1.2,0),(d,-1.2),(d,-h),(d-t,-h),(d-t,-t),(1.9,-t)]          # уголок по верху ковра на стене: d — от обивки
def p74(w=46.0,h=4.0): a=w/2; return [(-a,G),(a,G),(a,.9),(a-7,h),(9,h),(8,h-.9),(5,h-.9),(4,h),(-4,h),(-5,h-.9),(-8,h-.9),(-9,h),(-a+7,h),(-a,.9)]
# ═════════ 4. доски пола ═════════
def well(o,y1=SYD,r=130.0):
    """контур проёма пассажирской подножки: видимая грань облицовки + o наружу"""
    return np.array(round_path2([(SX0-o,y1),(SX0-o,SY+o),(SX1+o,SY+o),(SX1+o,y1)],[0,r+o,r+o,0]))
def rwell(o,oi=None,y1=QYD): oi=o if oi is None else oi; return np.array([(QX1+o,y1),(QX1+o,QY+oi),(QX0-o,QY+oi),(QX0-o,QYP+o),(QXP-o,QYP+o),(QXP-o,y1)])
def wpoly(p): return poly2([(p[0][0],-1400)]+[tuple(q) for q in p]+[(p[-1][0],-1400)])
FL=INN(47.0); TKS,TKF=(-2074.0,906.0),(-2167.0,824.0); TKC=((TKS[0]+TKF[0])/2,(TKS[1]+TKF[1])/2); TKA=math.degrees(math.atan2(TKS[1]-TKF[1],TKS[0]-TKF[0])); FIL=(-2056.0,-1826.0,1112.0)          # люк бензобака — над датчиком уровня и фланцем забора (рис. 9), кожух горловины
tk=lambda o: rr(294+2*o,118+2*o,45+o,*TKC,TKA)
SPH=(-4800.0,-10.0); HEX_=tuple(port(83,'выхлоп',default=[Tr(-2620,-1070,0)])[0][:2,3]); HFT=[tuple(t[:2,3]) for t in port(83,'лапы болты',default=[])]      # люк запаски; выхлоп и лапы подогревателя (рис. 83)
tw=T8+1.6+41.2; well_b=wpoly(well(T8+2.1)); rw_b=wpoly(rwell(1.8,4.7))
b1=FL^R2(-5800,RX0-.3,720.2,1300); b6=FL^(R2(-5800,RX0-.2,-494.8,719.8)+R2(RX0-.3,RX1+.3,-RY+.3,RY-.3)+R2(RX1,JX-.2,-494.8,494.8)); b6=b6-rr(86,238,20,SPH[0],SPH[1])
tun=R2(KX0-4,200,KY0-17.6,KY1+2.6)
b11=(FL^(R2(RX1+.3,XA-.3,495.2,1300)+R2(JX+.2,XA-.3,YC+.2,495.4)))-tun-tk(-16)-R2(FIL[0]+16,FIL[1]-16,FIL[2]+22,1300)
b51=(FL^(R2(RX1+.3,XA-.3,-495.2,-1300)+R2(JX+.2,XA-.3,YC-.2,-495.4)))-tun-well_b-circ2(62,HEX_)-R2(SX0-tw,SX0,SYR+1.6,-1400)
b68=(FL^R2(-5800,RX0-.3,-495.2,-1300))-rw_b-R2(QX1,RX0,QYD+1.6,-1400)
for n,r,cs in(('b1',1,b1),('b6',10,b6),('b11',15,b11),('b51',74,b51),('b68',96,b68)): put(n,r,ext(cs,B1-B0,B0),'plywood',(0,0,0),ply=((0,0,1),B0,B1-B0),nm='Доска')
put('g56',84,[(bx(JX-30,JX+30,a,b,865+G,B0-G),'rubber_grey','Полоса прокладки',(0,40 if b>0 else -40,0)) for a,b in((-380,-19.6),(-18.4,380))],ex=(0,0,-90))
# — уголки крепления пола к бортам (разрез М-М): полка под доской, вторая вверх между торцом доски и обивкой
def lang(s,x0,x1): return shX([(s*1160,867.1),(s*(WL-.85),867.1),(s*(WL-.85),893)],1.5,2.5,x0,x1)
for n,r,s,x0,x1 in(('l125',125,1,XA-4,-1358),('l126',126,1,-1360,-2320),('l128a',128,1,-2322,RX1+3),('l127a',127,1,RX0-3,-4812),('l127b',127,1,-4814,-5424),('l124',124,-1,XA-4,SX1+30),('l123',123,-1,SX0-48,-2320),('l128b',128,-1,-2322,RX1+3)):
    put(n,r,lang(s,x0,x1),'paint_frame',(0,s*60,-120))
# — листы-галтели у бортов
ZT=1175.0                                                     # верх ковра на бортах — одна линия и над полом, и над арками
def fil(s,x0,x1,z=ZT-1.5): return shX([(s*1122,880.62),(s*(WL-3.1),880.62),(s*(WL-3.1),z)],1.0,[0,42,0],x0,x1)
cutF=bx(FIL[0]-1.6,FIL[1]+1.6,1100,1300,800,1119.6)
put('p2',2,fil(1,-5338,RX0-1),'zinc_white',(0,0,90)); put('p8',12,fil(1,RX1+1,-2410),'zinc_white',(0,0,90)); put('p9',13,fil(1,-2408,XA-1)-cutF,'zinc_white',(0,0,90)); put('p50',73,fil(-1,RX1+1,SX0-46),'zinc_white',(0,0,90))
# ═════════ 5. кожухи задних арок ═════════
plug=Part(rev([(0,1.4),(20,1.4),(21.5,.7),(24,.7),(25,-.1),(31,-.1),(31,-1.1),(24,-1.1),(22.8,-.3),(19.5,-.3),(18.5,.4),(0,.4)],24),'plastic_black')      # заглушка — снизу в отверстие листа, z=0 — низ листа
stp=Part(ext(rect2(64,64,8),3.0,-3.0)-cyl(9,10,-5),'paint_frame')
ARX={}
for s,rm,rv,nm in((1,5,6,'l'),(-1,79,80,'r')):
    m=lambda q: q if s>0 else q.mirror((0,1,0))
    main=shY([(RX0-38,867.1),(RX0+.75,867.1),(RX0+.75,RTOP-.75),(RX1-.75,RTOP-.75),(RX1-.75,867.1),(RX1+38,867.1)],1.5,[0,3,6,6,3,0],RY,WL-1.7)-bx(-5000,RX0-.01,1156,1300,800,880)-bx(RX1+.01,-2900,1156,1300,800,880)
    for y in(712,985): main=dent(main,rr(1010,48,20,-3600,y),RTOP,7,1.5,6)
    main=main+shX([(1185,RTOP-.75),(WL-.85,RTOP-.75),(WL-.85,1124)],1.5,4,RX0+6,RX1-6)
    pl=[(-3950,848),(-3160,848)] if s>0 else [(-3160,848)]; sp=[(-3630,848),(-3330,848),(-3630,1092),(-3330,1092)] if s>0 else [(-3760,848),(-3440,848)]; ARX[s]=(pl,sp)
    main=diff(main,[cyl(50.4,20,1070).translate((x,y,0)) for x,y in pl])
    if s<0: main=main+ext(CrossSection([[(x,-y) for x,y in((-4158.6,-1155.9),(-4158.6,-1207.6),(-4169.9,-1207.6),(-4169.9,-1199.2),(-4171.6,-1197.3),(-4182.4,-1197.3),(-4182.4,-1188.4),(-4184.4,-1185.2),(-4186.0,-1185.2),(-4186.0,-1160.15),(-4171.85,-1160.15),(-4171.85,-1155.9))]],FillRule.NonZero),1.5,866.35)      # угол у аварийной двери: лист доведён до профиля и стойки проёма (была дыра 14×45 мм в арку колеса; допущение)
    XM_=(RX0+RX1)/2; put('arR'+nm,rm,coat(m(main),[(0,0,-1),((1,0,0),bx(RX0-60,XM_,-1300,1300,800,1200)),((-1,0,0),bx(XM_,RX1+60,-1300,1300,800,1200))]),ex=(0,0,130),nm='Кожух'); put('arW'+nm,rv,coat(m(shX([(602,867.1),(RY+.75,867.1),(RY+.75,RTOP-2.4),(RY+16,RTOP-2.4)],1.5,[0,3,3,0],RX0+1.7,RX1-1.7)-bx(-3054,-3000,590,RY-.2,860,870)+bx(RX1-3.2,RX1-1.7,RY+1.4,RY+13,868.6,RTOP-3.3)+bx(RX0+1.7,RX0+3.2,RY+1.4,RY+7.5,868.6,RTOP-3.3)),[(0,s,0),(0,0,-1)]),ex=(0,-s*140,90),nm='Стенка')      # торцы стенки отогнуты под сварку: стык с кожухом не просвечивает
    F.add(7 if s>0 else 82,plug,[UP(x,s*y,RTOP-1.5) for x,y in pl],ex=(0,0,60)); F.add(8 if s>0 else 81,stp,[UP(x,s*y,RTOP-1.6) for x,y in sp],ex=(0,0,30)); bore([UP(x,s*y,RTOP) for x,y in sp],[(5,-6,9)],only=('arR'+nm,'c7','c52'))
# ═════════ 6. ковры пола и дорожка ═════════
cR=39.9
def band(p,r,a,b,x0,x1):
    """слой между смещениями a и b влево от скруглённой ломаной p (y,z), вдоль X"""
    c=np.array(round_path2(p,r)); T=np.diff(c,axis=0); T/=np.linalg.norm(T,axis=1,keepdims=True); n=np.stack([-T[:,1],T[:,0]],1); m=np.vstack([n[:1],n[:-1]+n[1:],n[-1:]]); m=m/(m*m).sum(1,keepdims=True)*np.r_[1,np.full(len(m)-2,2.0),1][:,None]; return onX(poly2(np.vstack([c+m*a,(c+m*b)[::-1]])),x0,x1)
def upst(x0,x1,z=ZT):
    """подъём ковра на борт поверх листа-галтели: у края листа ковёр опускается на доску"""
    q=[(1084,880.62),(WL-3.1,880.62),(WL-3.1,z)]; return band(q,[0,42,0],.62,3.6,x0,x1)+onX(poly2([(1056,B1+G/2),(1074,B1+G/2),(1085,881.24),(1085,884.22),(1073,B1+3.0),(1056,B1+3.0)]),x0,x1)
def upst0(x0,x1,z=ZT): return shX([(1056,881.56),(WL-5.35,881.56),(WL-5.35,z)],3.0,[0,40,0],x0,x1)     # без листа       # подъём ковра на борт поверх листа-галтели
def saddle():
    """ковёр на арке: передняя стенка, верх, задняя стенка и подъём на борт"""
    a=shY([(RX1+40,881.5),(RX1+1.65,881.5),(RX1+1.65,RTOP+1.65),(RX0-1.65,RTOP+1.65),(RX0-1.65,881.5),(RX0-40,881.5)],3.0,[0,7,7,7,7,0],RY+.2,WL-6.8)
    return a+shX([(1150,RTOP+1.65),(WL-5.35,RTOP+1.65),(WL-5.35,ZT)],3.0,4,RX0-2,RX1+2)+(ext((CrossSection.batch_boolean([R2(RX0+20,RX1-20,RY+45+i*14-3.5,RY+45+i*14+3.5) for i in range(34)],OpType.Add)),1.1,RTOP+2.9))-bx(RX1+3.3,RX1+60,1074,1300,870,896)-bx(RX0-60,RX0-3.3,1074,1300,870,896)
sad=saddle(); rear_in=INN(45+100)
lf=(R2(RX1+.2,XA-3.4,YS[0]+2,1066)+R2(FIL[1]+1.2,XA-3.4,1060,1066))-tk(1.5)-R2(FIL[0]-1.2,FIL[1]+1.2,FIL[2]-.2,1300)
lr=(rear_in^R2(-5800,RX0-.2,YS[0]+2,1300))^(R2(-5800,-5338,0,1300)+R2(-5339,RX0,0,1066)); ls_=R2(RX0-1,RX1+1,YS[0]+2,RY-2.8)
c7=union(ribs(lf,B1+G/2,2.1,.9,14,7),ribs(lr,B1+G/2,2.1,.9,14,7),ribs(ls_,B1+G/2,2.1,.9,14,7,edge=3),upst(RX1+2,XA-3.4)-bx(FIL[0]-1.2,FIL[1]+1.2,FIL[2]-.2,1300,800,1119.2),upst(-5338,RX0-2),sad,shY([(XA-40,881.5),(XA-1.75,881.5),(XA-1.75,1085.4)],3.0,[0,7,0],YS[0]+2,1199))
put('c7',11,c7,'linoleum',(0,0,330))
rf=(R2(RX1+.2,XP0-.4,YS[1]-2,-1066))-wpoly(well(T8+.3))-circ2(66,HEX_)-R2(SX0-tw,SX0,SYR,-1400); rl=(rear_in^R2(-5800,-5338,YS[1]-2,-1300))+R2(-5339,QXP,YS[1]-2,-1066)+R2(QXP-1,RX0-.2,YS[1]-2,-1200)-wpoly(rwell(.2,3.2))-R2(QX1,RX0,QYD,-1400); rs_=R2(RX0-1,RX1+1,YS[1]-2,-RY+2.8)
mr=lambda q: q.mirror((0,1,0))
band0=lambda q: poly2([q[0]]+[tuple(p) for p in round_path2(q,[0,40,0])]+[q[1]])                    # клин под галтелью ковра
R3E=ext(R2(QXP-44,QXP-2,-1056,-(WL-5.4)),2.94,B1+G/2)
c52=union(ribs(rf,B1+G/2,2.1,.9,14,7),ribs(rl,B1+G/2,2.1,.9,14,7),ribs(rs_,B1+G/2,2.1,.9,14,7,edge=3),mr(upst(RX1+2,SX0-46)),mr(upst0(-5338,QXP-43)+onX(band0([(1056,881.56),(WL-5.35,881.56),(WL-5.35,ZT)])+poly2([(WL-6,881.56),(WL-.4,881.56),(WL-.4,ZT),(WL-6,ZT)]),QXP-44.5,QXP-43)),R3E,ext(R2(SX0-47,SX0-2.9,-1060,SYR),2.94,B1+G/2),mr(sad))
if HFT: c52=c52-bx(min(q[0] for q in HFT)-40,max(q[0] for q in HFT)+40,-1122.5,-1010,FZ+.02,FZ+6)          # под лапами подогревателя ковёр обжат до общего уровня
put('c52',75,c52-cyl(66,30,870).translate((*HEX_,0)),'linoleum',(0,0,330))
CYL_,CYR_=KY0+2.2,KY1-2.0; th0=math.atan2(PZ-FZ,-287.0-KX0); LID0=onY(poly2([(KX0+q*math.cos(th0)+d*math.sin(th0),FZ+q*math.sin(th0)-d*math.cos(th0)) for q,d in((-1.68,-2.6),(80,-2.6),(80,26),(-1.68,26))]),CYL_-.05,CYR_+.05)      # след наклонной крышки люка
r73=(INN(45+5)^R2(-5800,XA-3.4,YS[1]+2,YS[0]-2))-R2(XP0-.4,200,-600,KY0+.2)-R2(KX0+3.4,200,-600,KY1+2.8)-R2(KX0-.85,200,KY0-2,CYL_)-R2(KX0-.85,200,CYR_,KY1+2.8)-rr(120,297,26,*SPH)-R2(-4612.4,-4609.1,-413,402)
put('c73',106,union(ribs(r73,B1+G/2,2.1,.9,12,6)-LID0,shY([(XA-40,881.5),(XA-1.75,881.5),(XA-1.75,1085.4)],3.0,[0,7,0],KY1+3,YS[0]-2)),'rubber_grey',(0,0,330))
# ═════════ 7. профили пола, арок и бортов; саморезы ═════════
E79=(0,0,560)                                                 # общий вынос саморезов вверх
def on_path(p,ss,d,z,s=1):
    """рамки на профиле вдоль ломаной p: на расстояниях ss, со смещением d вбок и высотой опорной плоскости z"""
    o=[]
    for q in ss: a,t=walk(p,q); n=np.array([-t[1],t[0]])*s; o.append(frame((*(a+n*d),z),(0,0,1),(*t,0)))
    return o
def spread(L,n,e=40.0): return [L/2] if n==1 else list(np.linspace(e,L-e,n))
def skipx(xs,y,bad,w=46.0,st=6.0):
    """сдвинуть отверстия, попавшие на поперечины и консоли рамы"""
    o=[]
    for x in xs:
        for b in bad:
            if abs(x-b)<w: x=b+(w if x>=b else -w)
        o.append(x)
    return o
FXB=[FX['n1'],FX['n2'],FX['n3'],-2922.0,FX['n4'],-4278.0,FX['c'],-2320.0]; FRE=[(-5445,-5325),(-5055,-4474),(-4166,-3164),(-3096,-3053),(-2757,-1873),(-1577,-928),(-632,-455)]      # свободные участки X под осями профилей дорожки
def free(x0,x1,n):
    """n точек поровну по свободным участкам между x0 и x1"""
    q=[(max(a,x0),min(b,x1)) for a,b in FRE if min(b,x1)-max(a,x0)>8]; L=sum(b-a for a,b in q); o=[]
    for t in np.linspace(0,L,n):
        for a,b in q:
            if t<=b-a+1e-6: o.append(a+t); break
            t-=b-a
    return o
# — профили 74 дорожки (по два с каждой стороны), винты 4×25 по 15 на профиль
for y,j in((YS[0],-2766.0),(YS[1],-2733.0)):
    xe=XA-3.6 if y>0 else XP0-29.0
    for k,(x0,x1) in enumerate(((-5648.0,j-1),(j+1,xe))):
        put(f'p74{y>0}{k}',107,onX(poly2(p74()),x0,x1).translate((0,y,FZ)),'alu',(0,0,420)); fix('w425',[UP(x,y,FZ+4) for x in free(x0+30,x1-30,15)],S4L,(0,0,470))
# — профиль 69 поперёк дорожки, профиль 71 у задка
p69=[(-4612.0,YS[1]+24),(-4612.0,YS[0]-24)]; put('p69',97,hswp(p69,pk(2.6),FZ,1),'plastic_grey',(0,0,420)); fix('w418',on_path(p69,spread(813,3,60),18,FZ+2.5),S4,E79)
def rimcut(o,a,b):
    """ломаная по контуру кузова на глубине o слева сзади: от точки x=a на борту (a<−2000) или y=a на задке до y=b на задке"""
    c=np.asarray(INN(o).to_polygons()[0],float); n=len(c); i=next(k for k in range(n) if c[k,0]>0 and c[(k+1)%n,0]<-5000 and c[k,1]>1000); c=np.roll(c,-i,0)
    def cr(k,w,i0=0):
        for m in range(i0,n-1):
            u,v=c[m],c[m+1]
            if v[0]<-5300 and u[k]>=w>v[k]: return m,u+(v-u)*(w-u[k])/(v[k]-u[k])
    m0,p0=cr(0 if a<-2000 else 1,a); m1,p1=cr(1,b,m0); return np.vstack([p0,c[m0+1:m1+1],p1])
bk=rimcut(45.0,402.0,-402.0); sec71=[(2,G),(38,G),(38,1.4),(31,4.6),(25,5.2),(25,3.2),(12,3.2),(12,9.4),(5,11),(2,11)]
put('p71',103,hswp(bk,sec71,FZ,1),'alu',(-60,0,420)); fix('w418',on_path(bk,spread(plen(bk),3,60),18.5,FZ+3.2),S4,(-60,0,560))
# — облицовочные панели задка 63 и 75 (разрез Д-Д) и брызговики фонарей
rp=rimcut(45.0,-5337.0,462.0); s75=np.asarray(strip2([(1.0,1168),(1.0,1137),(62,1052),(62,FZ+1.0),(106,FZ+1.0)],1.2,[0,10,14,10,0]).to_polygons()[0]); L75=plen(rp)
def oz(z,o):
    """контур кузова на высоте z, смещённый внутрь на o: точки соответствуют друг другу на всех высотах"""
    c=outline(z); T=np.roll(c,-1,0)-np.roll(c,1,0); T/=np.linalg.norm(T,axis=1,keepdims=True); return c+np.stack([-T[:,1],T[:,0]],1)*o
def wswp(sec,xa,yb):
    """сечение [(d от обивки, z)] вдоль задней левой части кузова от x=xa на борту до y=yb на задке — по поверхности на каждой высоте"""
    c=oz(1000.0,45.0); i=next(k for k in range(len(c)) if c[k,0]>0 and c[(k+1)%len(c),0]<-5000 and c[k,1]>1000); n=len(c); j=next(m for m in range(i+1,i+40) if c[(m+1)%n,1]<yb and c[(m+1)%n,0]<-5400); u0=i+(c[i,0]-xa)/(c[i,0]-c[(i+1)%n,0]); u1=j+(c[j%n,1]-yb)/(c[j%n,1]-c[(j+1)%n,1])
    U=np.r_[u0,np.arange(math.ceil(u0),math.floor(u1)+1),u1]; g=lambda A,u: A[int(u)%n]*(1-u%1)+A[(int(u)+1)%n]*(u%1); R=[oz(z,45.0+d) for d,z in sec]; return loft(np.array([[np.r_[g(R[k],u),sec[k][1]] for k in range(len(sec))] for u in U]))
chk=[(1.6,1137),(62,1052),(62,FZ+1.2),(1.6,FZ+1.2)]; wx=lambda z,d,y: float(np.interp(-y,-oz(z,45.0+d)[:,1][oz(z,45.0+d)[:,0]<-5400],oz(z,45.0+d)[:,0][oz(z,45.0+d)[:,0]<-5400]))
def pan(yb): return union(wswp(s75,-5337.0,yb),onX(poly2([(WL-d,z) for d,z in chk]),-5341.0,-5339.6),onY(poly2([(wx(z,d,yb+1),z) for d,z in chk]),yb+.05,yb+1.4))
put('p75',109,pan(449.6),'panel_int',(-90,0,200)); put('p63',91,mr(pan(460.6)),'panel_int',(-90,0,200))
sh=rimcut(45.0,1040.0,650.0); s83=np.asarray(strip2([(8,B0-.75),(52,B0-.75),(52,748)],1.0,[0,2.5,0]).to_polygons()[0]); shd=hswp(sh,s83,0,1); put('s83l',119,shd,'paint_black',(0,0,-190)); put('s83r',120,mr(shd),'paint_black',(0,0,-190))
for s in(1,-1):
    Tm=(lambda T: T) if s>0 else (lambda T: frame(T[:3,3]*[1,-1,1],T[:3,2]*[1,-1,1],T[:3,0]*[1,-1,1]))
    fix('w418',[Tm(T) for T in on_path(rp,[L75*.16,L75*.46,L75*.8],90,FZ+1.6)],S4,(-90,0,560))
    for q in(L75*.1,L75*.42,L75*.85): a,t=walk(rp,q); n=np.array([-t[1],t[0],0.]); fix('w418',[Tm(frame((*(a+n[:2]*(2.05 if q<L75*.2 else 1.6)),1153),n,(0,0,1)))],S4,(-90+n[0]*160,s*n[1]*160,200))
    for q in(plen(sh)*.12,plen(sh)*.5,plen(sh)*.88): a,t=walk(sh,q); n=np.array([-t[1],t[0]]); T=Tm(frame((*(a+n*34),B0-1.25),(0,0,-1),(*t,0))); fix('sh84',[T],(),(0,0,-215)); fix('w84',[T@Tr(0,0,2.45)],S4,(0,0,-250))
# — облицовка задних арок: 5 — кромка верха, 53 — у борта, 3 — у задней стенки, 99 — коврик внутренней стенки
ZC=RTOP+3.15
for s,n in((1,'l'),(-1,'r')):
    q=lambda b,s=s: b if s>0 else b.mirror((0,1,0)); y=lambda v,s=s: s*v
    put('p5'+n,9,q(hswp([(RX0-1,RY-2.7),(RX1+1,RY-2.7)],ang(26,42,2.0),ZC,1)),'plastic_grey',(0,0,430)); fix('w418',[UP(x,y(RY+24),ZC+2) for x in(-4085,-3600,-3115)],S4,E79)
    put('p53'+n,77,q(hswp([(RX1+1,WL-7.0),(RX0-1,WL-7.0)],angi(32,30,3.0),ZC,1)),'plastic_grey',(0,0,430)); fix('w418',[frame((x,y(WL-10.0),ZC+22),(0,-s,0),(1,0,0)) for x in(-4085,-3600,-3115)],S4,(0,-s*170,430))
    put('m99'+n,143,q(onX(R2(RY-2.55,RY-G,B1+.2,RTOP-.4),RX0+4,RX1-4)),'rubber',(0,-s*260,90))
    fix('sh98',[frame((x,y(RY-2.6),985),(0,-s,0),(1,0,0)) for x in(-3950,-3600,-3250)],(),(0,-s*290,90)); fix('w418',[frame((x,y(RY-3.4),985),(0,-s,0),(1,0,0)) for x in(-3950,-3600,-3250)],S4,(0,-s*330,90))
    xr=RX0-3.25; a3=angi(30,48,2.4); fl3=lambda y0,y1,z: onY(poly2([(xr-48,z+G),(xr-G,z+G),(xr-G,z+2.4),(xr-46.5,z+2.4),(xr-48,z+1.4)]),y0,y1)
    put('p3'+n,3,q((lambda b: b-bx(-4214,-4163,451.5,480.5,FZ+.05,FZ+9) if s>0 else b)(union(hswp([(xr,1072 if s>0 else -QYD-1),(xr,RY-3)],a3,FZ,-1),fl3(abs(YS[0] if s>0 else YS[1])+23.4,RY-2.99,FZ),hswp([(xr,1156),(xr,1071)],a3,FZ+1.45,-1) if s>0 else None))),'plastic_grey',(0,0,430),nm='Профиль'); fix('w418',[UP(xr-28,y(v),FZ+2.4) for v in(540,760,1040)],S4,E79)
# — уголки по верху ковров на бортах: 62, 77, 55, 87-01 (слева), 78 (справа)
def wt(name,row,s,x0,x1,z,n):
    b=onX(poly2([(WL-d,z+q) for d,q in wtrim()]),x0,x1); put(name,row,b if s>0 else b.mirror((0,1,0)),'plastic_grey',(0,-s*90,330)); L=abs(x1-x0); fix('w418',[frame((min(x0,x1)+q,s*(WL-9.2),z-19),(0,-s,0),(1,0,0)) for q in spread(L,n,45)],S4,(0,-s*170,330))
ZW=ZT+2.2
wt('t62l',90,1,-5335,-5100,ZW,2); wt('t62r',90,-1,-5335,QXP-10,ZW,2); wt('t77',111,1,-5098,-4073,ZW,3); wt('t55l',83,1,-4071,-3346,ZW,2); wt('t55r',83,-1,RX0-1,-3436,ZW,2); wt('t87a',113,1,-3344,-1898,ZW,4); wt('t87b',113,1,-1896,-450,ZW,4); wt('t78',112,-1,-3434,SX0-47,ZW,5)
def sink(pan,frs,board):
    """саморез в лунке листа под ковром: головка заподлицо; лунка вдавлена в доску"""
    o=next(q for q in P if q['name']==pan); cup=rev([(2,-3.5),(4.7,-3.5),(6.6,-1.0),(6.6,-.01),(5.9,-.01),(4.1,-2.5),(2,-2.5)],14); dsk=cyl(12.8,5,-3.2,n=14); b,m=o['b'][0]; o['b'][0]=(union(diff(b,[tf(dsk,T) for T in frs]),[tf(cup,T) for T in frs]),m)
    fix('w418',[T@Tr(0,0,-2.5) for T in frs],((1.6,-1.1,14.0,9.6),(-1.0,-18.4,3.6)),(0,0,200),only=(pan,board) if board else (pan,))
for pan,s,x0,x1,bd in(('p2',1,-5290,-4210,'b1'),('p8',1,-2990,-2460,'b11'),('p9a',1,-2360,-2110,'b11'),('p9b',1,-1800,-500,'b11'),('p50',-1,-2990,-1660,'b51')):
    n=max(2,round((x1-x0)/420)); sink(pan[:2] if pan[1]=='9' else pan,[UP(x,s*1134,881.12) for x in skipx(np.linspace(x0,x1,n),0,FXB)],bd)
    n=max(1,round((x1-x0)/900)); sink(pan[:2] if pan[1]=='9' else pan,[frame((x,s*(WL-3.6),968),(0,-s,0),(1,0,0)) for x in(np.linspace(x0+90,x1-90,n) if n>1 else [(x0+x1)/2])],None)
# ═════════ 8. люки пола, кожух горловины, кронштейны у задка ═════════
Rk=Tr(*TKC,0)@Rz(TKA); put('lid14',14,dent(ext(tk(0),2.0,B1+G),tk(-30),B1+G+2,-1.3,2.0,3),'zinc',(0,0,420)); fix('w418',[UP(*pt(Rk,(x,y,B1+G+2))) for x in(-74,74) for y in(-51,51)],S4,E79)
fx0,fx1=FIL[0],FIL[1]; zf=lambda d: 1092-(d-2)*187/72; yz=lambda L: poly2([(WL-d,z) for d,z in L]); zb=B1+G
cas=onX(yz([(2,1092),(74,zf(74)),(74,zb),(2,zb)]),fx0+13,fx1-13)-onX(yz([(-10,zf(-8.9)-.43),(72.8,zf(73.9)-.43),(72.8,860),(-10,860)]),fx0+14.2,fx1-14.2)
wf=onX(R2(WL-3.2,WL-2,zb,1118),fx0,fx1)^onY(rr(fx1-fx0,260,18,(fx0+fx1)/2,1118-130),1100,1300); wf=wf-bx(fx0+14.2,fx1-14.2,1190,1210,860,zf(3.2)-.4)
bf=ext(R2(fx0,fx1,WL-92,WL-2),1.2,zb)-bx(fx0+14.2,fx1-14.2,WL-72.8,1300,800,900)
put('cas76',110,union(cas,wf,bf),'panel_int',(0,-150,420)); fix('w418',[frame((x,WL-3.2,z),(0,-1,0),(1,0,0)) for x,z in((fx0+7,960),(fx1-7,960),((fx0+fx1)/2,1106))],S4,(0,-260,420)); fix('w418',[UP(x,WL-84,zb+1.2) for x in(fx0+45,fx1-45)],S4,E79)
lsp=dent(ext(rr(117,294,25,*SPH),2.0,zb),rr(76,222,16,*SPH),zb+2,-1.3,2.0,3); put('lid72',104,lsp,'zinc',(0,0,420)); fix('rv1',[UP(SPH[0],SPH[1]+134,zb+2)],((3,-8.8,3.5),(-8.7,-20,12)),(0,0,500))
BRK=[(-5467,238),(-5467,-260)]; z7=FZ+.1; loop=on('xz',ext(strip2([(-36,2.5),(-25,2.5),(-17,31),(17,31),(25,2.5),(36,2.5)],5,[0,6,8,8,6,0]),28,-14))
F.add(99,Part(ext(slot2(156,64)-circ2(9,(-59,0),12)-circ2(9,(59,0),12),3),'rubber'),[UP(x,y,z7) for x,y in BRK],ex=(0,0,410)); F.add(98,asm(('Пластина',ext(slot2(154,62)-circ2(9,(-59,0),12)-circ2(9,(59,0),12),4),'zinc'),('Скоба',loop.translate((0,0,4.0)),'zinc',(0,0,45))),[UP(x,y,z7+3.05) for x,y in BRK],ex=(0,0,460))
BB=[UP(x+dx,y,z7+7.05) for x,y in BRK for dx in(-59,59)]; bore(BB,((2,-23,9),))
# ═════════ 9. подножка пассажирская (разрез А-А) ═════════
YRR,YRF=-927.0,-829.0; RL=np.array([(SX0,YRR),(-1250.7,YRR),(-1050.7,YRF),(SX1,YRF)])        # подступенок: с выступом профиля 46 — Y −930 сзади и −832 спереди (граница складывания двери)
ex_=lambda p,o: np.array([(p[0][0]-60,p[0][1]+o)]+[(q[0],q[1]+o) for q in p[1:-1]]+[(p[-1][0]+60,p[-1][1]+o)])
def rside(o,up): c=ex_(RL,o); y=0 if up else -1500; return poly2([tuple(q) for q in c]+[(c[-1][0],y),(c[0][0],y)])        # область за подступенком (к салону) или перед ним
inn=lambda o: wpoly(well(o))^R2(-3000,0,SYD,0); ring=lambda a,b: inn(b)-inn(a); T2,T1=SZ2-3.0,SZ1-4.0
f88=union(ext(ring(0,T8),B1-T2-G,T2+G),ext(ring(0,T8)-R2(SX1-1,0,-1300,SY-130),FZ-B1,B1-.05),ext(ring(0,T8)^rside(-.1,False),T2-T1,T1+G))-bx(-1700,-1590,-1300,SYD+.3,T1-1,900); put('f88',129,f88,'panel_int',(0,0,-60))      # задняя кромка доведена до уплотнителя двери 77.018 (была щель 25 мм); створка при открывании ближе 7 мм не подходит
ta,tb=T8+.1,T8+1.6; w89=union(ext(ring(ta,tb),B0-G-T2+3.6,T2-3.6),ext(ring(ta,tb)^rside(4,False),T2-T1,T1-3.6),ext(ring(tb-.1,26)-R2(-960,-700,-720,0),1.5,B0-1.65),ext(ring(-22,ta+.1)^rside(5,True),1.5,T2-3.6),ext((ring(-22,ta+.1)^rside(-24,False))-R2(-3000,0,-1300,SYD+38),1.5,T1-3.6)); w89=w89-bx(-1700,-1590,-1300,SYR,T1-6,900)+bx(SX0-tb-41,SX0-tb+.1,SYR,SYR+1.5,T1-3.6,B0-G)+bx(SX0-tb-41,SX0-tb-39.5,SYR,SYR+16,T1-3.6,B0-G)+bx(SX1+tb-.1,SX1+tb+36,SYD,SYD+1.5,T1-3.6,719.0); w89=w89+bx(-1686,-1609.7,-1187,SYR+.8,T1-3.6,T1-2.1)+onX(poly2([(SYR+.6,460.8),(-1179.,460.8),(-1179.,480),(-1183.,500),(-1188.6,531),(-1194.3,560),(-1195.8,568),(-1195.8,B0-G),(SYR+.6,B0-G)]),SX0-tb,SX0-ta); put('w89',132,w89,'paint_frame',(0,0,-260))      # отгиб низа до балки 67.064 закрывает угол за ступенькой (была дыра 40×75 мм на улицу; допущение)
put('s90',133,ext(inn(ta-.15)^rside(2.6,True),2.0,T2-2),'paint_frame',(0,0,-120)); put('s91',134,union(ext((inn(ta-.2)^rside(2.6,True))-rside(4.1,True),T2-T1-.1,T1-3.6+.1),ext((inn(-23)^rside(4,True))-rside(29,True),1.5,T2-3.6),ext((inn(-23)^rside(2.7,False))-rside(-22,False),1.5,T1-3.6)),'paint_frame',(0,-180,-260))
f95=ext((inn(-.1)^rside(0,True))-rside(2.5,True),SZ2-T1-.2,T1+G); put('f95',139,f95,'panel_int',(0,-230,-160))
beam=onX(rect2(30,26,2.5,(SYD+20,T1-2.05-13))-rect2(26,22,1,(SYD+20,T1-2.05-13)),SX0+5,SX1-5); put('s92',135,[(ext(inn(ta-.15)^rside(2.5,False),2.0,T1-2),'paint_frame','Лист ступени'),(beam,'paint_frame','Труба опорная',(0,0,-90))],ex=(0,-150,-420))
put('m45',68,ribs(inn(-.25)^rside(2.7,True),T2+G/2,1.9,1.0,9,4.5),'rubber',(0,0,40)); put('m47',70,ribs(inn(-.25)^rside(-.12,False)^R2(-3000,0,SYD+.2,0),T1+G/2,2.6,1.3,9,4.5),'rubber',(0,-150,-300))
inC=ext(inn(-.4),2000,0); p46=hswp(ex_(RL,0),pa189(),SZ2,1)^inC; put('p46',69,p46,'alu',(0,-60,120)); fix('w418',[UP(x,y+31,SZ2+2.5) for x,y in((-1520,YRR),(-1300,YRR),(-920,YRF))],S4,(0,-60,250))
w93=well(0,YRR+46); w93[-1][1]=YRF+45; put('p93',137,hswp(w93,pa188(),SZ2,-1),'alu',(0,0,150)); L93=plen(w93); fix('w418',on_path(w93,[60,L93*.36,L93*.62,L93-60],17,SZ2+2.5,-1),S4,(0,0,290))
put('p94',138,hswp(ex_(RL,0),pa188(),SZ1,-1)^ext(inn(-.4),500,300),'alu',(0,-190,-180)); fix('w418',[UP(x,y-17,SZ1+2.5) for x,y in((-1440,YRR),(-1300,YRR),(-900,YRF))],S4,(0,-190,-60))
for n,r,x,y0,s in(('p43',66,SX1,YRF-29,-1),('p48',71,SX0,YRR-29,1)): put(n,r,hswp([(x,y0),(x,SYD+53)],pa188(),SZ1,s),'alu',(0,-190,-180)); fix('w418',[UP(x+s*17,(y0+SYD+53)/2,SZ1+2.5)],S4,(0,-190,-60))
def pa192(b=50.0,h=30.0):
    q=[(-3,-h)]; 
    for i in range(5): z=-h+3+i*4.6; q+=[(-5.2,z),(-5.2,z+2.6),(-4.4,z+2.8),(-4.4,z+4.2)]
    return q+[(-5.0,-1.5),(-3.6,1.6),(-1,3),(b-5,3),(b,1.1),(b,G),(-.6,G),(-1.2,-1.2),(-1.2,-h)]
put('p96',140,hswp([(SX0+3,SYD),(SX1-3,SYD)],pa192(),SZ1,1),'alu',(0,-230,-180)); fix('w516',[UP(x,SYD+20,SZ1+3) for x in(-1480,-1210,-940)],((.4,-2.9,10.4,5.6),(-2.8,-9.2,5.6),(-9.1,-12,4.6)),(0,-230,-60))
for (x,y,z),n in(((SX0,-735,770),(1,0,0)),((SX1,-790,SZ2+29),(-1,0,0)),((-1390,SY,770),(0,-1,0)),((-1030,SY,770),(0,-1,0))): fix('rv4',[frame((x,y,z),n,(0,0,1))],((3,-4.6,3.5),),np.array(n)*120+(0,0,-60))
for x,n in((SX0,(1,0,0)),(SX1,(-1,0,0))): fix('rv4',[frame((x,-1060,SZ1+105),n,(0,0,1))],((3,-4.6,3.5),),np.array(n)*120+(0,0,-60))
fix('rv4',[frame((x,y,SZ1+110),(0,-1,0),(1,0,0)) for x,y in((-1530,YRR),(-1275,YRR),(-1030,YRF),(-870,YRF))],((3,-4.6,3.5),),(0,-300,-160))
# профиль 117 с кантом 119 и наконечником 118 на задней боковой стенке (вид П)
z11=SZ2+24.0; y7,y8=SYR+5,YRR-3.5; s117=[(G,-12),(G,12),(7,12),(8,10.8),(8,7.2),(6.8,7.2),(6.8,8.6),(1.6,8.6),(1.6,-8.6),(6.8,-8.6),(6.8,-7.2),(8,-7.2),(8,-10.8),(7,-12)]; Ln=lambda L: poly2([(SX0+a,z11+b) for a,b in L])
put('p117',167,onY(Ln(s117),y7,y8),'alu',(150,-40,0)); put('e118',168,onY(Ln([(1.7,-6.9),(1.7,6.9),(6.4,6.9),(8.6,4.5),(8.6,-4.5),(6.4,-6.9)]),y7-.6,y7+17),'plastic_grey',(260,-60,0)); put('k119',169,onY(Ln([(4.0,-8.3),(4.0,8.3),(6.6,8.3),(6.8,6.9),(8.4,5.6),(8.8,0),(8.4,-5.6),(6.8,-6.9),(6.6,-8.3)]),y7+17.2,y8),'rubber',(230,-40,0))
fix('w418',[frame((SX0+8.6,y7+8.5,z11),(1,0,0),(0,0,1))],S4,(330,-60,0)); fix('rv5',[frame((SX0+1.6,y,z11),(1,0,0),(0,0,1)) for y in(-1085,-975)],((2.3,-6.4,3.5),),(200,-40,0))
bt=SH.bracket_L(46,52,40,3,holes=[('b',24,-9,10),('b',24,9,10)],rc=6,mat='paint_frame'); put('br136',136,bt.tf(frame((-1330,YRR+4.2,SZ1+85),(0,1,0),(0,0,1))).bodies,ex=(0,120,-260))
# ═════════ 10. подножка запасной двери (вид Б) ═════════
rin=lambda o,oi=None: wpoly(rwell(o,oi))^R2(-6000,-4000,QYD,0); rrg=lambda a,ai,b,bi: rin(b,bi)-rin(a,ai); ZL=OPEN['door_rear'][3]-1.0; TQ=QZ-3        # нижний лист подножки — вровень с порогом аварийной двери
def apart(L,g=.05):
    """части сварного узла: каждая следующая подрезана по уже поставленным"""
    o=[]; A=None
    for b,m,n,e in L: b=b if A is None else b-A; A=b if A is None else A+b; o.append((b,m,n,e))
    return o
CHK_=bx(QX0-3,QX1+3,QYD-1,QYD+6.8,437.4,480)      # вырез щёк под уплотнитель проёма рис. 79 и профиль рис. 67
YPK=-1204.0      # задняя стенка кармана у двери доведена до облицовки борта (раньше между ней и стойкой 72.008 была видна полость кузова; допущение)
PKT=CrossSection([[(-5091.4,-1159.9),(-4811.6,-1159.9),(-4811.6,-1176.),(-5004.4,-1176.),(-5004.4,-1203.9),(-5032.3,-1203.9),(-5032.3,-1194.4),(-5036.8,-1194.4),(-5036.8,-1240.8),(-5104.6,-1240.8),(-5104.6,-1205.6),(-5091.4,-1205.6)][::-1]],FillRule.NonZero)      # край кармана у стойки двери: лист ступени доведён до стоек 67.027, 72.008 и обшивки борта (была дыра 20×35 мм на улицу; допущение)
W116=[(ext(rin(1.4,4.5)+PKT,1.5,TQ-1.5),'Лист ступени',(0,0,-60)),
 (union(ext(rrg(0,3.1,1.5,4.6),B0-G-TQ+1.5,TQ-1.5),ext(rrg(1.4,4.5,24,27),1.5,B0-1.62),bx(QX1,-4172,QYD,QYD+1.5,TQ-1.5,B0-G)-bx(-4308.4,-4246,-1300,-1100,736,865.3),bx(QX1+1.4,-4172,QYD,QYD+22,B0-1.62,B0-G),bx(QXP,-4172,QYD,QYD+1.5,TQ-22,TQ),bx(QXP-1.5,QXP,YPK,QYD+.1,TQ-1.5,B0-G),bx(-4247.0,-4174.0,QYD-21.2,QYD+.1,862.4,863.9)),'Стенка верхняя',(0,0,60)),
 (bx(QX0-1.5,QX1+1.5,QY+3.1,QY+4.6,ZL-1.5,TQ),'Стенка задняя нижняя',(0,120,-60)),
 (union(bx(QX0-1.5,QX1+1.5,QYD,QY+4.6,ZL-1.5,ZL),bx(QX0-1.5,QX1+1.5,QYD,QYD+1.5,ZL-6,ZL)),'Лист нижний',(0,0,-180)),
 (bx(QX0-1.5,QX0,QYD,QY+4.6,ZL-1.5,TQ)-CHK_,'Щека',(-120,0,-60)),(bx(QX1,QX1+1.5,QYD,QY+4.6,ZL-1.5,TQ)-CHK_,'Щека',(120,0,-60)),
 (shY([(-4609,ZL+1),(-4581,ZL+1),(-4581,TQ-2.4),(-4553,TQ-2.4)],2,3,QYD+42,QY-10),'Подпорка ступени',(0,-80,-120))]
s116=apart([(diff(b,[cyl(22.4,20,ZL-11).translate((x,-960,0)) for x in(-4705,-4440)]),'panel_int',n,e) for b,n,e in W116]); XMQ=(QX0+QX1)/2; HL_,HR_=bx(-5300,XMQ,-1300,0,300,900),bx(XMQ,-4000,-1300,0,300,900); C116=[(0,0,-1),(0,1,0),((-1,0,0),HL_),((1,0,0),HR_)]
s116=[(b_,m_,n,e) for b,m,n,e in s116 for b_,m_ in (coat(b,C116,'paint_frame') if n!='Лист ступени' else [(b,'paint_frame')])]; put('s116',162,s116,ex=(0,0,-260))      # наружная сторона короба — чёрная, как рама (photo_rear_left), внутренняя — светлая
F.add(115,Part(rev([(0,2.2),(10,2.2),(14.5,1.6),(14.5,.1),(11.1,.1),(11.1,-1.6),(11.9,-2.6),(10.4,-5),(9,-5),(9,.4),(0,.4)],20),'plastic_grey'),[UP(x,-960,ZL) for x in(-4705,-4440)],ex=(0,0,-150))
put('m59',87,ribs(rin(-.3,-.2),TQ+G/2,1.9,1.0,9,4.5),'rubber',(0,0,-60)); put('m65',93,bx(QX0+.3,QX1-.3,QY,QY+3.0,TQ+.2,FZ-.2),'rubber',(0,-120,60))
for n,p,s,a in(('p64a',[(QX0,QY-31),(QX0,QYP+48)],-1,60),('p64b',[(QX1,QY-31),(QX1,QYP+48)],1,-60)): put(n,92,hswp(p,pa188(),QZ,1 if a>0 else -1),'alu',(a,0,60)); fix('w418',[UP(p[0][0]+(17 if a>0 else -17),(p[0][1]+p[1][1])/2,QZ+2.5)],S4,(a,0,190))
put('p66',94,hswp([(QX0+.4,QY),(QX1-.4,QY)],pa188(),QZ,-1),'alu',(0,-60,60)); fix('w418',[UP(x,QY-17,QZ+2.5) for x in(-4730,-4430)],S4,(0,-60,190))
pe=[(QX0+.5,QYD),(QX1-3,QYD)]; put('p58',86,hswp(pe,pa189(),QZ,1),'alu',(0,-120,60)); fix('w418',[UP(x,QYD+31,QZ+2.5) for x in(-4740,-4420)],S4,(0,-120,190)); put('p114',160,hswp(pe,pa189(h=7.0),ZL,1),'alu',(0,-160,-260)); fix('w418',[UP(x,QYD+31,ZL+2.5) for x in(-4740,-4420)],S4,(0,-160,-180))
u67=[(QX0,QYP+3),(QX0,QY),(QX1,QY),(QX1,QYD+1)]; put('p67',95,hswp(u67,ang(25,38,2.0),FZ+.05,1),'plastic_grey',(0,0,430)); fix('w418',on_path(u67,[60,plen(u67[:2])+80,plen(u67[:3])-80,-90],24,FZ+2.05),S4,E79)
put('p57',85,hswp([(QX1+39,QYD),(RX0-53,QYD)],ang(17.4,38,2.0),FZ+.05,1),'plastic_grey',(0,-60,430)); fix('w418',[UP((QX1+39+RX0-53)/2,QYD+24,FZ+2.05)],S4,E79)
u61=[(QX0-39,QYP),(QXP,QYP),(QXP,-(WL-3.2))]; put('p61',89,hswp(u61,ang(25,38,2.0),FZ+.05,-1),'plastic_grey',(0,-60,430)); fix('w418',on_path(u61,[50,200,-28],24,FZ+2.05,-1),S4,E79)
vk=lambda f: ext(poly2([f(d,n) for d,n in pk()]),215,QZ+1)
for n,r,f,T in(('v60a',88,lambda d,n:(QX0+n,QYP+d),((QX0+2.5,QYP+18),(1,0,0))),('v60b',88,lambda d,n:(QXP+n,QYD+d),((QXP+2.5,QYD+18),(1,0,0))),('v115a',161,lambda d,n:(QX1-n,QYD+d),((QX1-2.5,QYD+18),(-1,0,0))),('v115b',161,lambda d,n:(-4172-d,QYD-n),((-4190,QYD-2.5),(0,-1,0)))):
    b=vk(f); put(n,r,b-bx(-4309,-4246,-1300,-1100,736,866) if n=='v115a' else b-bx(QXP-20,QXP+.05,QYD-9,QYD+.02,600,900) if n=='v60b' else b,'plastic_grey',(T[1][0]*90,T[1][1]*120,60)); fix('w418',[frame((*T[0],QZ+62),T[1],(0,0,1))],S4,(T[1][0]*200,T[1][1]*230,60))
# ═════════ 11. передние арки, панели над КПП, полик водителя ═════════
P1=lambda n,name,d: (lambda t: (float(t[0,3]),float(t[1,3])))(port(n,name,default=[Tr(*d,0)])[0])
YH=246.0; COL=(*P1(39,'кожух пола',(1015.3,667.2)),150.0,84.0); BRP=(945.0,574.0,66.0,30.0); CLU=(*P1(22,'прорезь пола',(975.5,805.0)),66.0,24.0); LEV=(*P1(26,'рычаг в полу',(330.0,315.0)),130.0,96.0); H23=(448.0,890.0,430.0,560.0); H37=(10.0,170.0,345.0,475.0)      # левый край проёма двигателя (капот Y=240); проёмы: колонка, стойка тормоза, сцепление, рычаг КПП; люки 23 и центрального тормоза
FXF=1113.5; FA=np.array([(792,1203),(850,1165),(898,1116),(935,1055),(965,993),(998,905),(1021,832),(1037,758),(1098,756),(FXF,741),(FXF,YL),(FXF,592),(1113.6,520),(1113.7,447),(1114,380),(1114,YH)],float)     # внутренний обвод передка (с плана); у колонки пол доведён до X=1113,5 — под кожух колонки рис. 39
slot4=lambda q,o=0: rr(q[2]+2*o,q[3]+2*o,q[3]/2+o-.01,q[0],q[1]); brk=lambda o=0: rr(BRP[2]+2*o,BRP[3]+2*o,6+o,BRP[0],BRP[1]); hr_=lambda h,o=0,r=10: rr(h[1]-h[0]+2*o,h[3]-h[2]+2*o,max(2,r+o),(h[0]+h[1])/2,(h[2]+h[3])/2)
XOR=-6.0; OL=R2(XA-10,XB+30,KY1-90,KY1+2.4); OR=R2(XOR,XB+30,-400,-200)                    # проём двигателя слева (на плане — штриховая линия, продолжение края крышки КПП) и справа — шире: там приёмная труба рис. 16
REC=R2(-430,-55,200,1180)                                     # углубление под утеплитель левого подиума (общее для панели 24 и арки)
QC=poly2([(491,956),(491,800),(660,603),(1106,603),(1106,744),(1040,744),(1027,790),(1017,826),(955,872),(723,1022)],6); CLR=bx(936,1015.5,787,823,DS-3,DS+30)        # контур крышек 21+22; CLR — свободная зона муфты педали сцепления
pth=[(XA-38,867.1),(XA+.75,867.1),(XA+.75,RT-.75),(XB-.75,RT-.75)]; pthR=[(XA-38,867.1),(XA+.75,867.1),(XA+.75,BASE-.75),(XP-.75,BASE-.75),(XP-.75,RT-.75),(XB-.75,RT-.75)]
clipY=lambda b,y0,y1: b^bx(-900,1400,y0,y1,600,1400)
collar=lambda L,z: [cyl(9.4,5.2,z-6.6,n=12).translate((x,y,0)) for x,y in L]; C23=[(x,y) for x in(456,669,882) for y in(437.5,552.5)]; C37=[(x,y) for x in(18,162) for y in(353,467)]
# — пониженный внутренний край арок: сплошная кривая на плане между верхом арки и её вертикальной стенкой
DSH=RT-BASE
def shelf(s,x0,y):
    """контур пониженного края арки: y — линия вертикальной стенки, полка шириной 97, спереди кривая сходит к стенке (точки сняты с плана)"""
    c=spline([(225,97,0),(262,92,0),(296,79,0),(344,49,0),(384,15,0),(400,0,0)],24)
    return poly2([(x0,s*(y-30)),(420,s*(y-30))]+[(float(q[0]),s*(y+float(q[1]))) for q in c[::-1]]+[(x0,s*(y+97))])
CSL,CSR=shelf(1,XP+10,YL),shelf(-1,XP-30,-YR_)
def shin(cs,o=0.0,dz=0.0): return hull(ext(cs.offset(o,JoinType.Round,2,16),.02,RT+.5+dz),ext(cs.offset(o-12,JoinType.Round,2,16),60,BASE+dz)^ext(cs.offset(o-12,JoinType.Round,2,16),.02,BASE+dz))        # объём над пониженным краем
# — панель 24: площадка (под сиденьем водителя и рычагом КПП) с углублением, задняя стенка, ступень и пол у педалей
fw=poly2([(XB+30,YH)]+[tuple(q) for q in FA[:10:-1]]+[(FXF,YL-.1),(XB+30,YL-.1)])
a24=shY(pth+[(XB-.75,DS-.75),(XB+40,DS-.75)],1.5,[0,3,6,6,4,0],KY1+2.4,YL-.1); a24=clipY(dent(a24,REC,RT,RT-BASE,1.5,8),KY1+2.4,YL-.1)
a24=a24+bx(XP+22,404,YL-1.6,YL-.1,BASE+.1,RT-.4)          # у пониженного края арки — отбортовка вниз
a24=a24-ext(OL,40,RT-20)-ext(hr_(H37,-14),40,RT-20)-ext(slot4(LEV),40,RT-20)-bx(XB-9,XB+60,100,229,900,RT-1.6)-bx(XB+.1,XB+60,228.9,240.9,900,RT-1.6)      # край стенки между подиумом и полом заведён за полку каркаса капота 89.062 (была щель 6 мм)
f24=clipY(ext(fw,1.5,DS-1.5),YH,YL-.1)-ext(hr_(H23,-14),20,DS-10)-ext(QC.offset(-14),20,DS-10)-ext(brk(),20,DS-10)
fl24=ext((OL.offset(1.5,JoinType.Round,2,16)-OL)^R2(XA+1.6,XB-1,KY1+2,400),17,RT-18)+ext(R2(XB+2,1112,YH,YH+1.5),20,DS-21)
XS=675.7; YS_=240.85; led=diff(ext(R2(XB+2,XS,YS_,YH+2),20.5,DS-20.5),ext(R2(XB+3.5,XS-1.5,YS_+1.5,YH+3),30,DS-31.5))      # у рельса каркаса капота 89.062 край пола подведён к нему вплотную (раньше щель 5 мм на улицу)
f24=f24-bx(XB+3.6,XS-1.6,YH-1,YH+1.6,DS-40,DS-1.6); fl24=fl24-bx(XB+3.6,XS-1.6,YH-1,YH+1.6,DS-40,DS-1.5)
zs_=lambda x: 962+(x+400)*.783; sw24=ext(poly2([(XA+1.6,zs_(XA+1.6)),(-290,zs_(-290)),(-290,RT-1),(XA+1.6,RT-1)]),1.5).rotate((90,0,0)).translate((0,KY1+3.9,0))      # отгиб внутреннего края вниз до кронштейна наклонной крышки над КПП
p24_=union(a24,f24,fl24,led,sw24); put('p24',39,[(p24_,'paint_grey','Панель')]+[(q-p24_,'paint_grey','Гайка приварная',(0,0,-40)) for q in collar(C37,RT)+collar(C23,DS)],ex=(0,0,120))
# — кожух левой арки 22, вертикальная стенка из двух частей 24, 25, уголки 26, 27, 28
def ribs2(b,s,Y=(902,1062)):
    for y in Y: b=dent(b,rr(367,48,20,186,s*y),RT,6,1.5,6)
    return b
a22=ribs2(clipY(dent(dent(shY(pth+[(XB-.75,866.5)],1.5,[0,3,6,6,0],YL-40,WL-1.7),REC,RT,RT-BASE,1.5,8),CSL,RT,DSH,1.5,12),YL,WL-1.7),1,(940,1062))-bx(XA-60,XA-.01,1156,1300,800,880)+bx(XA+1,XB-1,WL-3.2,WL-1.7,RT-26,RT-.4)+bx(-155,205.5,WL-3.2,1227.4,RT-1.5,RT)+bx(-155,205.5,1225.9,1227.4,RT-16,RT)+bx(205.4,283,WL-3.2,1227.4,RT-1.5,RT)+bx(205.4,283,1225.9,1227.4,RT-16,RT)+bx(282.9,332,WL-3.2,1210.8,RT-1.5,RT)+bx(282.9,332,1209.3,1210.8,RT-14,RT);
Z20=np.array([(330,1063.),(340,1057.3),(350,1051.2),(360,1044.6),(370,1037.8),(380,1031.),(390,1023.5),(400,1016.),(410,1008.5),(420,1001.3),(430,995.3),(435,992.6)])-[0,.8]      # полка усилителя 66.020 вдоль арки: край кожуха идёт вдоль неё
a22=a22+onY(poly2([(330.,RT-24)]+[tuple(q) for q in Z20]+[(435.,RT-24)]),WL-3.2,WL-1.7)+onY(strip2([tuple(q) for q in Z20],1.5),WL-3.2,1210.9)+bx(XB-1.5,XB,WL-3.2,1244.3,940,989.5);      # полка к борту продолжена вперёд до порога двери водителя: в щель была видна арка колеса
AF_=[(0,0,-1),((1,0,0),bx(XA-60,0,-1300,1300,800,1200)),((-1,0,0),bx(0,XB+60,-1300,1300,800,1200))]; put('a22',22,coat(a22,AF_),ex=(0,120,120),nm='Кожух')
def bulge(b,s):
    """неглубокая выштамповка стенки арки наружу, к колесу: место кожуха амортизатора рис. 30 (|Y| до 636)"""
    T=frame((-160,s*YL,966),(0,-s,0),(1,0,0)); return tf(dent(tf(b,inv(T)),rr(168,156,26),0.0,10.0,1.5,11),T)
shk=lambda s: bx(-225,-75,s*400,s*(abs(YL if s>0 else YR_)-3),860,870)
w24=union(shX([(522,865.95),(YL+.75,865.95),(YL+.75,RT-1.65)],1.5,[0,3,0],XA+1.7,12)-bx(-432,-53,600,700,BASE-1.65,1200)-shk(1)-shin(CSL,1.1,-1.68)); put('w24',24,coat(bulge(w24,1),[(0,1,0),(0,0,-1)]),ex=(0,-60,-140),nm='Стенка')
CBR=[float(t[0,3]) for t in port(38,'проём в стенке арки',default=[Tr(200,552,865)])][0]        # нижняя полка стенки вырезана под литой кронштейн цилиндра рис. 38
w25=shX([(522,865.95),(YL+.75,865.95),(YL+.75,RT-1.65)],1.5,[0,3,0],12.2,XB-1.7)-bx(CBR-80,CBR+80,500,567,860,872)+bx(-14,14,YL+1.6,YL+3.1,872,RT-1.7)+bx(12.2,14,YL,YL+2,872,RT-1.7)-shin(CSL,1.1,-1.68); put('w25',25,coat(w25,[(0,1,0),(0,0,-1)]),ex=(60,-60,-140),nm='Стенка')
put('u26',26,shY([(XB+.87,936),(XB+.87,DS-2.35),(XB+27,DS-2.35)],1.5,[0,2.5,0],YL+4,1197),'paint_frame',(0,0,-190)); put('u27',27,shY([(1068.6,944),(1068.6,DS-2.35),(1051.2,DS-2.35)],1.5,[0,2.5,0],713,742),'paint_frame',(0,0,-190)); put('u28',28,shY([(504.1,944),(504.1,DS-2.35),(480,DS-2.35)],1.5,[0,2.5,0],812,946),'paint_frame',(0,0,-190))
# — полик 32 с угловой панелью передка 33, крышки 21, 22 над колонкой, люк 23 с опорой педали, люк центрального тормоза
r32=poly2([(XB+.2,YL+.1),(FXF,YL+.1)]+[tuple(q) for q in FA[9::-1]]+[(XB+.2,1203)]); arcP=FA[:11]
s32=ext(r32+R2(XB+.2,484,1202.5,1244.3)+R2(483.9,690,1202.5,1210.9),1.5,DS-1.5)+hswp(arcP,[(-1.6,-22),(-.1,-22),(-.1,-.1),(-1.6,-.1)],DS,1)+bx(XB+3,1108,YL+.1,YL+1.6,DS-18,DS-.2); s32=s32-ext(QC.offset(-14),40,DS-30)-CLR-bx(1088,1112.5,642,736,943,DS-1.55)
for x in(560,700): s32=dent(s32,rr(60,190,18,x,1090),DS,4,1.5,5) if x<650 else s32
put('s32',32,s32,'paint_grey',(0,0,120))
# 60.033: глухая стенка на всю ширину места водителя (photo_pedals.jpg): левый угол по обводу, у колонки руля уступ вперёд (уступ нижней кромки 65.006 на чертеже рис. 65), справа загнута назад вдоль боковины 65.006
XW3=1077.5; YW3=399.4; W33=np.vstack([FA[:8],[(1097,756),(FXF-.9,740.5),(FXF-.9,603),(XW3,579),(XW3,YW3),(930,YW3)]]).astype(float)
Z33=1196.0; DUCT=frame((1017.8-1.0,832.0,1061.0),(-128,-34,0),(0,0,1))                                         # заслонка обдува ног 63.032: середина люка на стенке, +Z в кабину, +X вверх
s33=hswp(W33[:-1],np.asarray(strip2([(-18,DS+.6),(0,DS+.6),(0,Z33),(17,Z33)],1.0,[0,4,4,0]).to_polygons()[0]),0,1)
s33=s33+hswp(W33[-3:],np.asarray(strip2([(-14,DS+.6),(0,DS+.6),(0,1052)],1.0,[0,3,0]).to_polygons()[0]),0,1)-bx(900,XW3+.6,YW3-40,YW3-.51,900,1300)            # низкий борт под боковиной короба 65.006
s33=s33-tf(cyl(42,60,-30),frame((965,993,1130),(.88,.47,0)))-ext(QC.offset(.8),3.2,DS-.5)-CLR-bx(780,842.6,1192.5,1230,1040,1210)-bx(846,906,1112,1185,1183.8,1210)-tf(ext(rect2(92,120,3),60,-30),DUCT)      # проход трубки, крышки 21/22, выемка под бачок омывателя рис. 62, проём обдува ног
s33=diff(s33,[tf(cyl(43.4,9.3,965),Tr((m.bounding_box()[0]+m.bounding_box()[3])/2,(m.bounding_box()[1]+m.bounding_box()[4])/2,0)) for *_,m in placed(43,['43.074']) if m.bounding_box()[0]>1000])      # втулка трубки рис. 43 у самой стенки
put('c33',33,s33,'paint_black',(170,120,200))
rear_=poly2([(300,500),(985,500),(988,622),(1015,667),(1046,697),(1200,697),(1200,860),(1200,1300),(300,1300)]); c21=(QC^rear_.offset(-.6,JoinType.Miter,2))-slot4(COL)-slot4(CLU); c22=(QC-rear_.offset(.6,JoinType.Miter,2))-slot4(COL)
put('c21',34,dent(ext(c21,2.0,DS+G),rr(210,120,24,655,850),DS+2+G,-2.4,2.0,4),'paint_grey',(0,0,260)); put('c22',35,ext(c22,2.0,DS+G),'paint_grey',(60,0,300)); fix('w418',[UP(x,y,DS+2+G) for x,y in((498.5,880),(585,703),(770,610.5),(812,955),(1030,610.3))],S4,E79)
ear=onX(strip2([(461,DS+36),(461,DS+3.5),(523,DS+3.5),(523,DS+36)],3,3),772,808)^onY(rect2(36,60,17.9,(790,DS+6.1)),400,600); ear=ear.translate((0,0,.1))-tf(cyl(16.1,200,-100),frame((790,492,DS+24),(0,1,0)))
fix('w418',[t@Tr(0,0,1.25) for t in port(22,'хомут шланга',default=[frame((1021.3,832,960),(.954,.3,0))])],S4,(120,60,0),only=('s32',))        # винт на переднем отвороте полика — зажимает хомут шланга рис. 22
put('l23',36,[(dent(ext(hr_(H23),2.0,DS+G),rr(250,76,20,620,495),DS+2+G,2.4,2.0,4),'paint_grey','Крышка люка'),(ear,'paint_grey','Скоба педали акселератора',(0,0,70))],ex=(0,0,300)); put('l37',37,dent(ext(hr_(H37),2.0,RT+G),rr(110,80,16,90,410),RT+2+G,-2.0,2.0,3),'paint_grey',(0,0,300))
fix('w614',[UP(x,y,DS+2+G) for x,y in C23]+[UP(x,y,RT+2+G) for x,y in C37],((4,-2.14,6.6),(-2.1,-16,5.2)),(0,0,360))
# — коврики 18, 19, 100
c100=(CSL.offset(4,JoinType.Round,2,16)+R2(340,XB+2.1,YL-40,YL+46))^R2(XP+4,XB+2.1,YL-1.4,1000)        # след коврика 100 на крыше арки: пониженный край и полоса к передней кромке
m18=R2(XP+3,XB-2,KY1+4,1199)-hr_(H37,1.5)-slot4(LEV,2)-c100.offset(.8,JoinType.Round,2,16); bore([UP(x,y,PZ) for x,y in SEAT],((3,-30,11),),only=('p24','a22','m18','m13','i15','g14')); bore([UP(x,y,FZ) for x,y in HFT],((3,-18,9),),only=('c52','b51')); bore(UP(*port(59,'поручень',default=[Tr(-780,-602,865),Tr(-1725,-602,865)])[1][:2,3],FZ),((3,-18,36),),only=('c52','b51'))
put('m18',29,ribs(m18,RT+G/2,3.5,1.4,9,4.5),'rubber',(0,0,300))
NOC=R2(936,1015.5,787,823)+R2(1000,1130,600,790); m19=(r32.offset(-3.6,JoinType.Miter,2)^poly2([(XB+3.6,YL+3),(1009,YL+3),(1009,778)]+[tuple(q+(-22,-8)) for q in FA[6::-1]]+[(XB+3.6,1190)]))-QC.offset(1.5)-NOC
m19s=R2(XB+3.8,XW3-20,431.2,YL+6)-brk(2)-QC.offset(1.5)-NOC         # продолжение коврика 19 в проход у педалей тормоза и акселератора: люк 23 под ним (на плане он показан штриховой линией)
hq=hr_(H23,1.5); eq=R2(764,816,454,530); lift=(m19s^hr_(H23,6))-eq-CrossSection.batch_boolean([circ2(15,c) for c in C23],OpType.Add)
put('m19',30,ribs((m19+m19s)-hq,DS+G/2,2.6,1.3,9,4.5)+ribs(lift,DS+2+G+G/2,2.6,1.3,9,4.5,edge=2),'rubber',(0,0,300))
# коврик 100: одна деталь — передняя стенка арки, полоса через кромку и пониженный край
m100f=(R2(YL-G-2.0,1198,DF+1.8,RT-.4)-R2(1150,1300,1040,1200))+circ2(96,(1150,1036.5))^R2(YL-G-2.0,1198,DF+1.8,RT-.4)
m100t=dent(ext(c100+(CSL^R2(XP+4,XB,YL-40,YL)),2.0,RT+G),CSL.offset(-1.4,JoinType.Round,2,16),RT+G+2.0,DSH,2.0,12)^bx(XP,XB+2.2,YL,1000,BASE-1,RT+3)
m100r=(ext(CrossSection.batch_boolean([R2(XP+30,230,y-2.2,y+2.2) for y in range(654,718,9)],OpType.Add),1.2,BASE+G+1.9))
put('m100',144,union(on('yz',ribs(m100f+R2(YL-1.4,YL+46,RT-2,RT+G+2),XB+G,2.0,1.0,9,4.5)),m100t,m100r),'rubber',(150,0,120))
# — правая арка 49, 50, панель 32
a49=dent(shY(pthR+[(XB-.75,866.5)],1.5,[0,3,6,4,4,6,0],YR_+40,-WL+1.7),CSR,RT,DSH,1.5,12)-bx(XP-80,XP-1.5,YR_+35,YR_-115,BASE+.02,RT+2)-(shin(CSR)^bx(XP-2,XP+3,YR_+35,YR_-115,BASE,RT+2))
a49=ribs2(clipY(a49,YR_,-WL+1.7),-1)-bx(XA-60,XA-.01,-1156,-1300,800,880)+bx(XA+1,XB-1,-WL+3.2,-WL+1.7,RT-26,RT-.4)-bx(XA,XP-1,-WL+3.3,-WL,BASE-.3,1200)-cyl(50.4,20,1070).translate((40,-982,0)); put('a49',49,coat(a49,AF_,base='paint_grey'),ex=(0,-120,120),nm='Кожух')
w50=shX([(-522,865.95),(YR_-.75,865.95),(YR_-.75,RT-1.65)],1.5,[0,3,0],XA+1.7,XB-1.7)-bx(XA,XP+4,YR_-20,YR_+20,BASE-1.65,1200)-shin(CSR,1.1,-1.68)-shk(-1); put('w50',50,coat(bulge(w50,-1),[(0,-1,0),(0,0,-1)]),ex=(0,60,-140),nm='Стенка')
F.add(51,plug,[UP(40,-982,RT-1.5)],ex=(0,-120,190)); PL7=[(170,-982),(330,-982)]; PL4=[(170,-1130),(320,-1130)]
p70=Part(ext(rect2(96,58,8)-circ2(9,(-28,0),12)-circ2(9,(28,0),12),3,-3),'paint_frame'); p74_=Part(ext(rect2(130,38,8)-circ2(9,(-45,0),12)-circ2(9,(45,0),12),3,-3),'paint_frame')
F.add(52,p70,UP(*PL7[0],RT-1.6),ex=(0,-120,50)); F.add(54,p70,UP(*PL7[1],RT-1.6),ex=(0,-120,50)); F.add(53,p74_,[UP(*q,RT-1.6) for q in PL4],ex=(0,-120,50)); AFB=[UP(x+dx,y,RT) for x,y in PL7 for dx in(-28,28)]+[UP(x+dx,y,RT) for x,y in PL4 for dx in(-45,45)]; bore(AFB,((5,-6,9),))
a32=shY(pthR+[(XB-.75,RT-32)],1.5,[0,3,6,4,4,6,0],KY0-17.4,YR_+.1)-ext(OR,60,RT-40)+bx(XA+1.6,XP-2,KY0-18.9,KY0-17.4,BASE-24,BASE-.4)+bx(XOR-1,XB-1.6,-401.5,-400,RT-18,RT-.4)+bx(XOR-1.5,XOR,-400,KY0-17.4,RT-18,RT-.4)+bx(XP-1,XOR,KY0-18.9,KY0-17.4,RT-18,RT-.4)+bx(XP-1,404,YR_+.1,YR_+1.6,BASE+.1,RT-.4)          # у арки — отбортовка вниз до её пониженного края
put('p32',47,a32,'paint_grey',(0,0,120))
# ═════════ 12. крышка люка над КПП (разрез Г-Г) и её кронштейны ═════════
TH=math.atan2(PZ-FZ,KXK-KX0); sn,cn,th2=math.sin(TH),math.cos(TH),math.tan(TH/2)
def cl(d,a=0.0,b=0.0): return [(KX0+a*cn+d*sn,FZ+a*sn-d*cn),(KXK+d*th2,PZ-d),(KX1-b,PZ-d)]                      # линия на глубине d под верхом крышки; a, b — отступы от заднего и переднего края
def lay(d0,d1,a=0.0,b=0.0): return poly2(cl(d0,a,b)+cl(d1,a,b)[::-1])
CY0,CY1=KY0+2.2,KY1-2.0; W0,W1=CY0+1.7,CY1-1.7; SLP=lambda q,y,d: frame((KX0+q*cn+d*sn,y,FZ+q*sn-d*cn),(-sn,0,cn),(cn,0,sn)); sL=(KXK-KX0)/cn; YM=(CY0+CY1)/2
kb=poly2([(KXK-1.5+400*th2,PZ-400),(KXK-1.5-200*th2,PZ+200),(-2000,PZ+200),(-2000,PZ-400)])                      # часть сзади перелома (по биссектрисе)
put('k101',145,union(onY(lay(1.0,2.9),W0,W1),[onY(lay(.02,1.2,29,29),YM-203+i*11.6,YM-198.4+i*11.6) for i in range(35)]),'rubber',(0,0,470)); put('k102',146,onY(lay(3.0,10.9),W0,W1),'insulation',(0,0,410))
put('k103',147,onY(lay(11,23,.95,.95)^kb,W0,W1),'plywood',(0,0,340),ply=((-sn,0,cn),float(np.dot((-sn,cn),cl(23)[0])),12.0),nm='Доска'); put('k104',148,onY((lay(11,23,.95,.95)-kb.offset(3,JoinType.Miter,2)),W0,W1),'plywood',(0,0,340),ply=((0,0,1),PZ-23.0,12.0),nm='Доска')
e105=onY(lay(-1.5,0),CY1-24,CY1)+onY(lay(-1.5,22.8),CY1-1.5,CY1)+onY(lay(-2.3,-1.4),CY1-20,CY1-17.5)+onY(lay(-2.3,-1.4),CY1-12,CY1-9.5); put('k105l',149,e105,'alu',(0,90,560)); put('k105r',150,e105.mirror((0,1,0)).translate((0,CY0+CY1,0)),'alu',(0,-90,560))
c106=Part(on('xz',ext(strip2([(26,.75),(-.85,.75),(-.85,-24.6),(15,-24.6)],1.5,[0,3,3,0]),CY1-CY0-49,-(CY1-CY0-49)/2)),'alu'); C106=[frame((KX0,YM,FZ),(-sn,0,cn),(cn,0,sn)),frame((KX1,YM,PZ),(0,0,1),(-1,0,0))]; bore([T@Tr(17,y,1.5) for T in C106 for y in(-150,0,150)],S4)
F.add(151,Part(diff(c106.bodies[0][0],[tf(cyl(3.6,8,-4,n=8),Tr(17,y,1.5)) for y in(-150,0,150)]),'alu'),C106,ex=[(-90,0,560),(90,0,560)]); fix('w418',[T@Tr(17,y,1.5) for T in C106 for y in(-150,0,150)],((4,3.9,.5),),(0,0,700),only=())
put('k107',152,shY([cl(24.1)[1]-np.array([46*cn,46*sn]),cl(24.1)[1],(cl(24.1)[1][0]+46,PZ-24.1)],2.0,[0,5,0],-190,70),'paint_frame',(0,0,250)); kk=cl(25.1)[1]
B108=[frame((kk[0]-26*cn,y,kk[1]-26*sn),(sn,0,-cn),(0,1,0)) for y in(-170,-95,-25,50)]+[DN(kk[0]+26,y,PZ-25.1) for y in(-170,-95,-25,50)]; fix('w412',B108,((3,-12.4,3.6),),(0,0,170))
xf=KX0+24.2*sn+(866.9-(FZ-24.2*cn))/math.tan(TH); fpth=[(-722,866.9),(xf,866.9),cl(24.2)[1],(KX1-59,PZ-24.2)]; KPB=[t[:2,3] for t in port(59,'панель кпп',default=[Tr(-684,y,865) for y in(-266,-234,109,141)])]      # отверстия кронштейна рамы 59.088 под лапы
XF=KX1+9; arc=[tuple(map(float,q[:2])) for q in spline([(XF,1058,0),(-23,1045,0),(-60,1035,0),(-120,1023,0),(-180,1011,0),(-240,997,0),(-285,980,0),(-322,957,0),(-358,927,0),(-392,893,0),(-425,856,0),(-452,820,0),(-472,788,0)],30)]       # нижняя кромка кронштейнов и коврик 28: от передка крышки над приёмной трубой, картером сцепления и тягой рычага вниз за коробку передач
def off2(p,d):
    """ломаная (x,z), смещённая на d вправо от хода"""
    c=np.array(p,float); T=np.gradient(c,axis=0); T/=np.linalg.norm(T,axis=1,keepdims=True); return c+np.stack([T[:,1],-T[:,0]],1)*d
put('k28',43,onY(strip2(off2(arc,2.9),3.6),KY0-14.9,KY1+.05)-onX(rr(310,260,30,-60,778),-560,-370),'rubber',(0,0,190))      # вырез сзади — под крышку коробки передач (рис. 25)
S109=[SLP(q,y,-1.5) for y in(CY1-12,CY0+12) for q in(70,235)]+[UP(-120,y,PZ+1.5) for y in(CY1-12,CY0+12)]
def br110(y0,sg,wi,wf):
    """кронштейн 110: стенка с передним ухом, полка под крышку, лапа под доску, полка по нижней дуге (на ней коврик 28), приварные гайки"""
    y=lambda a: y0+sg*a; web=onY(poly2(fpth[:3]+[(KX1,PZ-24.2),(KX1,PZ-12.4),(KX1+2.5,PZ-12.6),(KX1+5.5,PZ-18),(KX1+8,PZ-26)]+arc+[(-477,788),(-535,788),(-585,797),(-640,816),(-690,840),(-722,858)]),y(0),y(2))+bx(-722,-600,y(.5),y(-wf),865.08,867.88); fl=shY(fpth,2.0,[0,5,5,0],y(.5),y(-wi)); rimm=onY(strip2(arc,2.0),y(1),y(-16)); nt=[tf(hexp(10,5,-31.8),T) for T in S109 if (T[1,3]-YM)*sg>0]
    b=union(web,fl,rimm); return [(b,'paint_frame','Кронштейн')]+[(q-b,'zinc','Гайка приварная М6',(0,0,-45)) for q in nt]
put('br110l',155,br110(KY1+.2,1,26,72),ex=(0,0,-150)); put('br110r',156,br110(KY0-15.1,-1,38,91),ex=(0,0,-150)); fix('w630',S109,((6,-1.4,7),(-1.4,-26.5,6.8),(-26.4,-33,5.2)),(0,0,640),only=('k101','k102','k103','k104','k105l','k105r','br110l','br110r'))
put('r27',42,shY([(KX1-19,PZ-38.5),(KX1-19,PZ-24.2),(KX1-56,PZ-24.2),(KX1-56,PZ-38.5)],2.0,[0,3,3,0],KY0-15,KY1+.1),'paint_frame',(0,0,60))
# ═════════ 13. правый подиум: надстройка 122, доски, утеплитель, коврики, профили (разрез Р-Р, вид Л) ═════════
MF=3.0; X13=XP0+MF+.1; X37=X13+12.1; YB=KY0-MF-.1; Y37=YB-12.1; YR=-1200.0; TP=BASE; rt=lambda w,h,L,t=2.0: (rect2(w,h,2.5)-rect2(w-2*t,h-2*t,1))        # плоскости коврика, досок; торец у борта
Y3t=Y37-2.4; ym=(YR+Y3t)/2; LY=abs(YR-Y3t)-.2; xc1,xc2=X37+20.1,XA-18.6; EF=(0,-40,-90); PF='paint_frame'; zt=(B1+10.1,TP-10.1); yt=(Y3t-10.1,YR+10.1); Lx=xc2-18-(xc1+20)-.2
for i,z in enumerate(zt): put(f'tA{i}',173,on('xz',ext(rt(40,20,0),LY,-LY/2)).translate((xc1,ym,z)),PF,EF); put(f'tB{i}',174,on('xz',ext(rt(36,20,0),LY,-LY/2)).translate((xc2,ym,z)),PF,EF)
for i,(x,y) in enumerate((x,y) for x in(xc1,xc2) for y in yt): put(f'tC{i}',175,ext(rt(36,20,0),TP-B1-40.4,B1+20.2).translate((x,y,0)),PF,EF)
for i,(y,z) in enumerate((y,z) for y in yt for z in zt): put(f'tD{i}',176,on('yz',ext(rt(20,20,0),Lx)).translate((xc1+20.1,y,z)),PF,EF)
for i,y in enumerate((-520,-690)): put(f'tE{i}',177,on('yz',ext(rt(25,20,0),Lx)).translate((xc1+20.1,y,zt[1])),PF,EF)
hb=Part(on('xz',ext(strip2([(-19,-24),(-19,-1.25),(19,-1.25),(19,-24)],2.5,2.5),336,-168)),'paint_frame')
def withh(p,L,d): return Part([(diff(b,[cyl(d,60,-50,n=12).translate((x,y,0)) for x,y in L]),m) for b,m in p.bodies])
F.add(179,withh(hb,[(0,140),(0,-140)],9),[UP(-550,-940,TP-.1),UP(-420,-940,TP-1.6),UP(-290,-940,TP-1.6)],ex=(0,0,-150)); bore([UP(x,y,PZ) for x,y in FRS],((3,-60,9),),only=('d37','g35','i36','m38','a49'))
SLb=lambda d: KX0+d*sn+(B1+.2-(FZ-d*cn))/math.tan(TH)
def side29(d,top,x0): return poly2([(x0,B1+G),(SLb(d),B1+G),cl(d)[1],(KX1-4,PZ-d),(KX1-4,top),(x0,top)])
LID=(-680.0,994.0); 
put('d29',44,onY(side29(23.1,1078,X37),YB,Y37+.1),'plywood',(0,120,60),ply=((0,-1,0),-YB,12.0),nm='Доска')
face=lambda x0,x1,y0: union(bx(x0,x1,y0,-697,B1+G,1078),bx(x0,x1,-697,YR,B1+6.3,1078))
put('d113',159,face(X13,X37-.1,YB)-tf(ext(rect2(62,84,10),80,-40),frame((X13,*LID),(1,0,0),(0,1,0))),'plywood',(-120,0,60),ply=((1,0,0),X13,12.0),nm='Доска')
put('m112',158,union(face(XP0,XP0+MF,KY0)-tf(ext(rect2(62,84,10),80,-40),frame((X13,*LID),(1,0,0),(0,1,0))),onY(side29(23.1,1078,XP0),KY0,KY0-MF)),'rubber',(-190,70,60))
rcs=R2(-820,-432,-1112,-1300); p37=R2(X37,XP-.4,Y37,YR); put('d37',58,ext(p37^R2(-900,XP-6,0,-1300),12-G,BASE+G)-bx(X37-1,-430,-1114.8,-1111.9,1067,1090),'plywood',(0,0,120),ply=((0,0,1),BASE+G,12.0),nm='Доска'); put('g35',56,ext(p37-rcs,1.9,1078.05),'gasket',(0,0,170)); put('i36',57,ext(p37-rcs,5.9,1080.05),'insulation',(0,0,220))
r34=R2(XP-44.2,XP,KY0-46,-1300); m38=ribs(p37-rcs,1086.0,2.8,1.2,9,4.5)-ext(r34,10,PZ-2.55); m38b=ribs((p37^rcs)^R2(-900,-430,-1114.9,-1300),1078.0+G/2,2.8,1.2,9,4.5); put('m38',59,[(m38,'rubber','Коврик'),(m38b,'rubber','Полоса коврика у борта',(0,-40,0))],ex=(0,0,280))      # за профилем поз. 40 (на плане он стоит в ≈100 мм от борта) доска застелена той же резиной
p41=[(XP0,YR+.5),(XP0,KY0),(-325,KY0)]        # до выхода ската крышки на уровень подиума
put('p41',62,hswp(p41,pa189(),PZ,-1),'alu',(-40,30,420)); fix('w418',on_path(p41,[60,455,plen(p41[:2])-60,plen(p41[:2])+190,-40],31,PZ+2.5,-1),S4,E79)
put('p40',61,hswp([(-770.5,-1112),(-433,-1112)],pa189(h=21.5),PZ,1),'alu',(0,-40,420)); fix('w418',[UP(x,-1081,PZ+2.5) for x in(-690,-510)],S4,E79)
put('p34',55,hswp([(XP,KY0-46.7),(XP,YR+.3)],pk(2.35),PZ-2.5,-1),'plastic_grey',(40,0,420)); fix('w418',[UP(XP-18,y,PZ) for y in(-390,-735,-1080)],S4,E79)
b30=[(-562,KY0),(XP0,KY0),(XP0,-560)]; t30=hswp(b30,pa188(),FZ+.05,-1); dg=ext(poly2([(XP0,KY0),(XP0-300,KY0+300),(XP0+900,KY0+300),(XP0+900,KY0)]),400,800); put('p30',45,t30^dg,'alu',(0,60,430)); put('p31',46,t30-dg,'alu',(-60,0,430)); fix('w418',[UP(x,KY0+17,FZ+2.55) for x in(-780,-600)]+[UP(XP0-17,-430,FZ+2.55)],S4,E79)
XN=OPEN['door'][2]+6.0; NCH=lambda x,y,z=FZ+.5: bx(XP0-20,x,-1300,y,z,1300)      # выборка в наружном конце боковины подиума под передний уплотнитель закрытой двери; коврик боковины заходит в неё и закрывает торцы досок
for _p in P:
    if _p['name'] in('d113','p41'): _p['b']=[(q[0]-NCH(XN+3.1,-1151.9),*q[1:]) for q in _p['b']]
    if _p['name']=='m112': _p['b']=[(union(q[0]-NCH(XN,-1155.),bx(XP0+.5,XN,-1155,-1152,FZ+2.7,1078),bx(XN,XN+3,-1199.8,-1152,B0,PZ-1.2)),*q[1:]) for q in _p['b']]
    if _p['name'] in('d37','g35','i36','m38'): _p['b']=[(q[0]-NCH(XN+3.1,-1151.9),*q[1:]) for q in _p['b']]
wl=well(0,-1172.0); wl[0][1]=SYR+.4; wl[-1][1]=SY-137; k0=int(np.argmax(wl[:,1]>=SY-.01))
w49=np.vstack([wl[:k0+1],[(-1373,SY)]]); w44=np.vstack([[(-1371,SY)],wl[k0+1:]]); put('p49',72,hswp(w49,pa189(),FZ+.05,1),'alu',(0,0,430)); put('p44',67,hswp(w44,pa189(),FZ+.05,1)-bx(XP0-.3,-600,-1300,-200,FZ-3.4,FZ+30),'alu',(0,0,430))
fix('w418',on_path(w49,[60,330,plen(w49)*.72,-60],31,FZ+2.55)+on_path(w44,[90,300],31,FZ+2.55),S4,E79)
put('p42',65,hswp([(SX1-2.62,SY-138.5),(SX1-2.62,-1174)],pa189(b=14.5),B1+2.62,1),'alu',(-150,0,-40)); kv=lambda y0,y1: onY(poly2([(SX1-n,B1-d) for d,n in pk()]),y0,y1); put('p111',157,kv(SY-138.5,-941),'plastic_grey',(-90,0,-40)); put('q63',63,kv(-942,-1174.5),'plastic_grey',(-90,0,-40))
for _p in P:
    if _p['name'] in('p42','q63','b51'): _p['b']=[(q[0]-bx(SX1-9,XN+3.1,-1300,-1151.9 if _p['name']=='b51' else -1155,800,FZ+9),*q[1:]) for q in _p['b']]
fix('w418',[frame((SX1-5.12,y,B1-6),(-1,0,0),(0,1,0)) for y in(-760,-880,-1000,-1120)],S4,(-300,0,-40))
vk2=lambda f: ext(poly2([f(d,n) for d,n in pk()]),151,912); put('q64',64,vk2(lambda d,n:(XP0+d,KY0+n)),'plastic_grey',(-60,120,60)); put('q121',171,vk2(lambda d,n:(XN-.1-n,YR-.5+d)),'plastic_grey',(-240,0,60)); fix('w418',[frame((XP0+18,KY0+2.5,990),(0,1,0),(0,0,1))],S4,(-60,260,60)); fix('w418',[frame((XN-2.6,YR+17.5,990),(-1,0,0),(0,0,1))],S4,(-360,0,60))
lid=tf(ext(rect2(145,125,20),1.5),frame((XP0-.1,*LID),(-1,0,0),(0,1,0))); put('l120',170,lid,'panel_int',(-260,0,60)); fix('w418',[frame((XP0-1.6,LID[0]+q,LID[1]),(-1,0,0),(0,0,1)) for q in(-50,50)],S4,(-350,0,60))
def pku(l=11.5,b=44.0,t=2.5): return [(-t,G),(-t,l),(-G,l),(0,t+.6),(4,t),(12,t),(12.7,t-1),(15.3,t-1),(16,t),(23,t),(23.7,t-1),(26.3,t-1),(27,t),(b-5,t),(b,.8),(b,G)]
x25=(-401.0,-64.0); put('p25a',40,hswp([(x25[0],KY1+2.5),(XP+.4,KY1+2.5)],pk(),PZ,1),'plastic_grey',(0,0,420)); put('p25b',40,hswp([(-323.0,KY0-2.6),(-12.6,KY0-2.6)],pk(),PZ,-1)-bx(XP+.4,0,KY0-22.5,-400,PZ-20,PZ+20),'plastic_grey',(0,0,420)); fix('w418',[UP(x,y,PZ+2.5) for y,L in((KY1+2.5+18,(-340,-130)),(KY0-2.6-18,(-285,-130))) for x in L],S4,E79)
put('p39r',60,hswp([(x25[0],YR-.2),(x25[1],YR-.2)],pku(),PZ,1),'plastic_grey',(0,0,420)); put('p39l',60,hswp([(x25[0],-YR+.2),(x25[1],-YR+.2)],pku(),PZ,-1),'plastic_grey',(0,0,420)); fix('w418',[UP(x,y,PZ+2.5) for y in(YR+19.5,-YR-19.5) for x in(-340,-130)],S4,E79)
# ═════════ 14. левый подиум: прокладка, утеплитель, ковёр, профили ═════════
cr=REC.offset(-8.8,JoinType.Miter,2); put('g14',18,ext(cr,1.9,BASE+G),'gasket',(0,0,170)); put('i15',19,ext(REC.offset(-8.4,JoinType.Miter,2),16.8,BASE+2.1),'insulation',(0,0,230))
m13=ribs(R2(XA,XP-.2,KY1+2.8,1199.8),RT+G/2,3.7,1.2,14,7)-ext(R2(XP-44.2,XP,KY1+46,1300),10,PZ-2.55); put('m13',17,m13,'linoleum',(0,0,330))
put('p16',20,hswp([(XP,KY1+46.6),(XP,1199)],pk(2.35),PZ-2.5,1),'plastic_grey',(0,0,420)); fix('w418',[UP(XP-18,y,PZ) for y in(255,640,1020)],S4,E79)
put('p12',16,hswp([(XA-3.4,KY1+4),(XA-3.4,1199)],pk(),PZ,-1),'plastic_grey',(-40,0,420)); fix('w418',[UP(XA+14.6,y,PZ+2.5) for y in(230,520,810,1100)],S4,E79)
# ═════════ 15. коврик инструментального ящика, крепление сидений ═════════
# сам ящик в каталоге отдельной строкой не показан — коврик поставлен вместе с его сварным коробом между консолью (X=−2892) и балкой 59.124 (X=−2339,9), иначе он висел бы в воздухе
TX0,TX1,TY0,TY1,TZ=-2891.9,-2340.05,-1172.0,-656.0,523.9; TM=(TX0+TX1)/2
tbx=shY([(TX0+.75,846),(TX0+.75,TZ-.75),(TX1-.75,TZ-.75),(TX1-.75,846)],1.5,[0,4,4,0],TY0,TY1)+shX([(TY1-28,TZ-.8),(TY1-.75,TZ-.8),(TY1-.75,699.25),(TY1+14,699.25)],1.5,[0,3,3,0],TX0+2,TX1-2)      # дно с боковыми стенками; задняя стенка с отбортовкой, выше Z=700 — проход выхлопной трубы подогревателя
tbx=tbx+bx(TX0+5,TX1-5,TY0,TY0+1.5,TZ-1,TZ+18)
def zig(b,c,T,dep=5.0):
    """зиг жёсткости: выпуклый контур c в осях рамки T (z=0 — лицевая грань листа 1,5 мм), глубина dep в сторону −Z"""
    q=tf(b,inv(T)); return tf(dent(q,c,0.0,dep,1.5,5),T)
for x,u in((TX0+1.5,1),(TX1-1.5,-1)):
    for z in(600,690): tbx=zig(tbx,rr(420,26,12),frame((x,(TY0+TY1)/2,z),(u,0,0),(0,1,0)))
for z in(575,645): tbx=zig(tbx,rr(480,26,12),frame((TM,TY1-1.5,z),(0,-1,0),(1,0,0)))
for y in(-1050,-780): tbx=zig(tbx,rr(480,40,18),frame((TM,y,TZ),(0,0,1),(1,0,0)))
tbx=diff(tbx,[tf(cyl(9,20,-10,n=16),frame((TX1,t[1,3],t[2,3]),(1,0,0))) for t in port(59,'ящик инструмента болты',default=[Tr(TX1,y,835) for y in(-760,-1060)])])
put('mt76',76,[(ribs(rr(510,486,25,TM,-917),TZ+G/2,2.2,1.2,16,8,edge=8),'rubber','Коврик',(0,0,360)),(tbx,'paint_grey','Короб ящика')],ex=(0,-200,-200))
S66=port(66,'сиденье уголок',default=[Tr(x+d,WL+3.5,1205.4) for x in(-285,-1015,-1745) for d in(-17,17)]); XU=[float((S66[2*i][0,3]+S66[2*i+1][0,3])/2) for i in range(3)]; ZU=float(S66[0][2,3])
ub=Part(diff(on('yz',ext(strip2([(-52,24.5),(-1.5,24.5),(-1.5,-22)],3,4),64,-32)),[cyl(9,20,10,n=12).translate((x,-32,0)) for x in(-16,16)],[tf(cyl(9,20,-10,n=12),frame((x,0,0),(0,1,0))) for x in(-17,17)]),'paint_frame')
F.add(178,ub,[UP(x,WL-.15,ZU) for x in XU],ex=(0,-140,120))
# ═════════ 16. винты М6×30 (поз. 81): доски — к уголкам, фланцам и трубам ═════════
W81=lambda L,z=B1,ex=(0,0,200): fix('w81',[UP(x,y,z) for x,y in L],S6,ex)
for s,x0,x1,n in((1,XA,-1358,4),(1,-1360,-2320,4),(1,-2322,RX1,3),(1,RX0-3,-4812,3),(1,-4814,-5463,3),(-1,XA,SX1+30,2),(-1,SX0-48,-2320,3),(-1,-2322,RX1,3)): W81([(x,s*1179) for x in skipx(np.linspace(max(x0,x1)-60,min(x0,x1)+60,n),0,FXB)])
W81([(RX1+20,s*y) for s in(1,-1) for y in(720,1090)]+[(RX0-20,s*y) for s in(1,-1) for y in(720,1090)]+[(x,s*621) for s in(1,-1) for x in(-3950,-3600,-3250)])
W81([(XA-20,y) for y in(230,420,760,1080)]+[(XA-22,-y) for y in(420,720,1040)]); W81([tuple(q) for q in KPB])
W81([(SX0-14,-720),(SX0-14,-1010),(-1400,SY+15),(-1050,SY+15)]); W81([(QX0-13,-880),(-4690,QY+16),(-4470,QY+16),(QX0-120,QYP+13),(QXP-13,-1125)])
fix('w81',[frame((XP0,y,z),(-1,0,0),(0,1,0)) for y,z in((-319,1032),(-319,926),(-1140,1056),(-1140,891))],S6,(-420,0,60)); fix('w81',[frame((x,KY0,1056),(0,1,0),(1,0,0)) for x in(-700,-540)],S6,(0,330,60))
W81([(xc1,y) for y in(-400,-700,-890,-1090)]+[(xc2,y) for y in(-400,-640,-890,-1090)]+[(-130,-520),(-130,-1040)],BASE+12.0,(0,0,150))
# ═════════ 17. сборка: сверление, постановка, крепёж ═════════
def lampcut():
    """щель по кронштейну фары рис. 63 (строка 29): он пересекает передний край настила у колонки; отрезанные им уголки настила убираются"""
    try: D=load(63)
    except FileNotFoundError: return
    c=CrossSection()
    for u,i,T,_ in D['inst']:
        if u=='63.029': 
            for V,F_,_ in D['parts'][i]['bodies']:
                m=Manifold(Mesh(V,F_)).transform(np.asarray(T,float)[:3])
                for z in(952,962,970.5,973,979): c=c+m.slice(z)
    c=ext(c.offset(1.6,JoinType.Round,2,12),44,945)
    for p in P:
        if p['name'] in('s32','c21','c22','p24','m19','c33'): b,*q=p['b'][0]; k=(b-c).decompose(); p['b'][0]=(max(k,key=lambda m:m.volume()),*q)
HOT=tf(cyl(57+84,560,-120,n=40),along(np.array([153.1,-346.3,1180.]),np.array([-40.9,-334.8,960.]))[0])      # приёмная труба рис. 16, Ø57
for p in P:
    if p['name'] in('k28','k102','k103','k104','m112','m38','i36','g35','d37'): p['b']=[(max((q[0]-HOT).decompose(),key=lambda m:m.volume()) if not (q[0]^HOT).is_empty() else q[0],*q[1:]) for q in p['b']]
lampcut(); bore([UP(905,y,FZ+92) for y in(881.5,968.5)],((8,-30,6.7),),only=('s32','c21','m19')); bore([frame((XA-3.4,y,1010),(-1,0,0),(0,0,1)) for y in(766,970)],((4,-12,4.2),),only=('c7','a22'))      # винты ножного переключателя света и блока АБС рис. 51
def tool(segs):
    k=[]
    for q in segs:
        z0,z1,d=q[:3]; d2=q[3] if len(q)>3 else d; n=6 if d<4.5 else 8 if d<7 else 12 if d<14.5 else 20; k.append(cyl(d2,z0-z1,z1,d,n=n))
    return union(k)
NEAR=[82,86,26,39,22,42,12,84,89,77,78,58,71]                   # болты и винты этих рисунков, проходящие через пол, получают отверстия (если рисунок уже построен)
for n_ in NEAR:
    try: D_=load(n_)
    except FileNotFoundError: continue
    for u_,i_,T_,_ in D_['inst']:
        q_=D_['parts'][i_]['info']
        if q_.get('kind') in('bolt','screw','stud') and q_.get('L') and q_.get('d') and T_[2,3]<1300: bore(np.asarray(T_),((.4,-float(q_['L'])-.4,float(q_['d'])*(.86 if q_['kind']=='screw' else 1.12)),))
def trim(ts,cs):
    """подрезать мягкие слои и кромки досок по сгибам соседних листов"""
    C=[q[0] for p in P if p['name'] in cs for q in p['b']]
    for p in P:
        if p['name'] in ts:
            for k,q in enumerate(p['b']):
                n0=len(q[0].decompose()); d=diff(q[0],[c for c in C if not (q[0]^c).is_empty()]); L=sorted(d.decompose(),key=lambda x:-x.volume()); p['b'][k]=(union(L[:n0]) if len(L)>n0 else d,*q[1:])       # без отрезанных крошек
BRD=('b1','b6','b11','b51','b68'); trim(('arWl','arWr','s116'),('arRl','arRr')); trim(BRD,('arRl','arRr','arWl','arWr','a22','p24','a49','p32','l125','l126','l128a','l128b','l127a','l127b','l124','l123')); trim(('k103','k104','d37'),('br110l','br110r')); trim(('i36','g35'),('p32','a49')); trim(('c7','c52','c73'),('p2','p8','p9','p50','p75','p74True0','p74True1','p74False0','p74False1')); trim(('m100',),('a22','p24')); trim(('p74True0','p74False0'),('p75','p63'))
# — рукава отопления рис. 84, трубка к подогревателю, трубка 58 рис. 9, кран рис. 50
RUK=port(84,'проходы рукавов',default=[Tr(-447,y,z) for y,z in((575,915),(611,950))]); bore([frame(t[:3,3],(1,0,0)) for t in RUK],((22,-22,32),),only=('p24',)) # ковёр обжимает рукав — см. ниже
def RUKO(c,h):
    """куски рукавов рис. 84 около точки c (короб ±h), сплошные, на 0,2 мм толще: по ним прорезан ковёр"""
    c=np.asarray(c,float); h=np.asarray(h,float); o=[]
    try: L=placed(84,[2,9])
    except Exception: L=[]
    for _,_,m in L:
        q=m^bx(*np.ravel(np.column_stack([c-h,c+h])))
        for s in q.decompose():
            if s.volume()<200: continue
            s=s.hull(); a,b=np.array(s.bounding_box()[:3]),np.array(s.bounding_box()[3:]); k=[1+.4/(v if v>20 else 1e9) for v in b-a]; g=(a+b)/2; o.append(s.translate(tuple(-g)).scale(tuple(k)).translate(tuple(g)))
    return o
RKV=[s for t in RUK for s in RUKO(t[:3,3],(7,22,22))]
for _p in P:
    if _p['name'] in('c7','c73') and RKV: _p['b']=[(diff(q[0],RKV),*q[1:]) for q in _p['b']]
RU2=port(84,'проходы рукавов пол',default=[Tr(-2012,-581,FZ),Tr(-2056,-581,FZ)]); bore([UP(*t[:2,3],FZ) for t in RU2],((4,-20,32),),only=('b51',)); RKP=[s for t in RU2 for s in RUKO((t[0,3],t[1,3],FZ-1),(20,22,5))]
for _p in P:
    if _p['name']=='c52' and RKP: _p['b']=[(diff(q[0],RKP),*q[1:]) for q in _p['b']]
      # в доске Ø32, ковёр обжимает рукав
bore([UP(*t[:2,3],FZ) for t in port(84,'трубка подогревателя пол',default=[Tr(-2523.5,-1054.2,883)])],((4,-20,10),),only=('b51','c52'))
try: T58=[((q[0]+q[3])/2,(q[1]+q[4])/2) for _,_,b in placed(9,[61]) for q in [(b^bx(-5700,-450,-1200,1200,868,884)).bounding_box()] if q[3]>q[0]]
except Exception: T58=[(-2507.0,-1065.0)]
bore([UP(*q,FZ) for q in T58],((4,-20,10),),only=('b51','c52'))
try:                                                         # болты отопителей и насосов рис. 84 сквозь пол
    for _,_,b in placed(84,[1,7]):
        for q in (b^bx(-5700,-450,-1200,1200,869,880)).decompose():
            w=q.bounding_box(); d=max(w[3]-w[0],w[4]-w[1])
            if 2<d<20: bore(UP((w[0]+w[3])/2,(w[1]+w[4])/2,FZ),((4,-20,round(d+.6,1)),),only=('b1','b6','b11','b51','b68','c7','c52','c73'))
except Exception as e: print('рис. 84 не прочитан:',e)
bore([UP(*t[:2,3],PZ) for t in port(50,'панель крана болты',default=[Tr(x,y,PZ) for x in(-100,-200) for y in(979,999)])],((4,-34,3.3),),only=('m13','i15','g14','a22'))
for k_,z_ in zip(port(43,'втулки трубок',default=[Tr(-258,1018.2,1066),Tr(1096.2,508,971)])[:2],(PZ,DF)): bore(UP(*k_[:2,3],z_),((4,-40,36),),only=('a22','p24','s32')); bore(UP(*k_[:2,3],z_),((4,-40,48),),only=('i15','g14','m18','m19'))      # втулки трубок рис. 43: Ø36 в листе, Ø48 в мягких слоях над буртиком
T43=[((q[0]+q[3])/2,(q[1]+q[4])/2) for _,_,m_ in placed(43,[44,45,46]) for q in [(m_^bx(-420,-215,900,1060,PZ-4.6,PZ)).bounding_box()] if q[3]>q[0]]; bore([UP(*port(43,'втулки трубок',default=[Tr(-258,1018.2,1066)])[0][:2,3],PZ)] if T43 else [],((4,-6,38),),only=('m13',))      # ковёр обжимает трубки, под ним — втулка рис. 43
bore(UP(*port(43,'втулка пола',default=[Tr(-1668,-1060,886)])[0][:2,3],FZ),((4,-22,22),),only=('b51','c52','p50'))
# — проходы жгутов рис. 55 (резиновые втулки): АБС за перегородкой водителя, задние фонари, стенка площадки над КПП; провод питания подогревателя рис. 83
for t_,d_ in zip(port(55,'проход пол АБС',default=[Tr(-468.4,910,883.2),Tr(-468.4,826,883.2)]),(18,16)): bore(UP(*t_[:2,3],FZ),((4,-22,d_),),only=('b11','c7','a22'))
WLR=port(55,'проход пол задние фонари',default=[Tr(-5590,656,883.2)])[0]; bore(UP(*WLR[:2,3],FZ),((4,-20,20),),only=('b6','c7','s83l')); bore(UP(*WLR[:2,3],B0),((1.45,-4,27.2),),only=('b6','s83l'))      # снизу — гнездо 1,5 мм под бурт втулки: он заподлицо с брызговиком 119
for t_,d_ in zip(port(55,'проход пол отопление',default=[Tr(-712,1085,FZ),Tr(-1900,-1000,FZ),Tr(-505,642,FZ),Tr(-2484,-880,FZ)]) if 'проход пол отопление' in ports(55) else [Tr(-712,1085,FZ),Tr(-1900,-1000,FZ),Tr(-505,642,FZ),Tr(-2484,-880,FZ)],(15,12,11,12)): bore(UP(*t_[:2,3],FZ),((4,-20,d_),),only=('b1','b6','b11','b51','b68','c7','c52','c73'))      # провода отопителей и насосов рис. 84 — под сиденьями у бортов
bore(UP(-345,1135,PZ),((4,-32,10),),only=('m13','i15','g14','a22'))      # провод датчика стояночного тормоза рис. 55 у борта
HTW=UP(-2263,-977,FZ); bore(HTW,((4,-20,12),),only=('b51','c52'))
TB={}; TL=[]
for T,sg,only in TOOL:
    if not sg: continue
    if sg not in TB: TB[sg]=tool(sg)
    m=tf(TB[sg],T); b=m.bounding_box(); TL.append((m,np.array(b[:3]),np.array(b[3:]),only))
for p in P:
    raw=p['b']; nb=[]
    for b,m,*w in raw:
        q=b.bounding_box(); lo,hi=np.array(q[:3]),np.array(q[3:]); L=[t for t,a,c,only in TL if (only is None or p['name'] in only) and (a<=hi).all() and (lo<=c).all()]; nb.append((diff(b,L) if L else b,m,*w))
    low=[q[:2] for q in raw] if sum(q[0].num_tri() for q in nb)>1.5*sum(q[0].num_tri() for q in raw)+60 else None; pr=None
    if p['ply']:                                              # слои фанеры на торцах
        n,d,t=p['ply']; pr=r=nb[0][0]; B=[]
        for i in(1,2): hi_,lo_=r.split_by_plane(tuple(map(float,n)),float(d+t*i/3)); B.append((lo_,'plywood' if i==1 else 'hardboard')); r=hi_
        nb=[q for q in B+[(r,'plywood')] if not q[0].is_empty()]
    nm_=list(dict.fromkeys(t[2] for t in nb)) if len(nb[0])>2 else []          # куски с одним именем (лист и его покрытие) — одна часть
    D_=asm(*[(n,Part([t[:2] for t in nb if t[2]==n]),None,next((t[3] for t in nb if t[2]==n and len(t)>3),None)) for n in nm_],low=low) if nm_ else Part(nb,low=low,proxy=pr)
    F.add(p['row'],named(D_,p['nm']) if p['nm'] else D_,ex=p['ex'])
SCR={'w418':(114,F.P(114)),'w425':(108,F.P(108)),'w84':(121,F.P(121)),'sh84':(122,F.P(122)),'sh98':(142,F.P(142)),'rv1':(105,F.P(105,grip=8.62)),'rv4':(131,F.P(131,grip=4.12)),'rv5':(131,F.P(131,grip=5.72)),'w516':(141,F.P(141)),'w614':(38,F.P(38)),'w412':(153,F.P(153)),'w630':(154,F.P(154)),'w81':(116,F.P(116,head_='csk'))}
for k,(r,part) in SCR.items(): F.add(r,part,[T for T,_ in FAST[k]],ex=[e for _,e in FAST[k]])
F.bolt_up(BB,grip=z7+7.05-B0,top=[100],bottom=[101,102],ex=(0,0,120))
# ═════════ 18. пропуски, посадочные места, примечания ═════════
F.skip(4,'ASM',of=[5,6,7,8]); F.skip(78,'ASM',of=[79,80,81,82]); F.skip(21,'ASM',of=[22,24,25,26,27,28]); F.skip(23,'ASM',of=[24,25]); F.skip(31,'ASM',of=[32,33]); F.skip(48,'ASM',of=[49,50,51,52,53,54])
F.skip(130,'ASM',of=[132,133,134,135,136]); F.skip(172,'ASM',of=[173,174,175,176,177]); F.skip(41,'ASM',of=[145,146,147,148,149,150,151,152]); F.skip(117,'ALT',of=116,note='Е30414 — взаимозаменяемый винт СП М6×30 той же позиции 81')
F.port('люк кпп',UP((KX0+KX1)/2,(KY0+KY1)/2,PZ),'проём под крышку люка над КПП: X −552…−4, Y −292…163; крышка наклонная от пола (Z 883 при X=−552) до 1090 (перелом X=−287, скат 38°), +Z вверх; отверстий в крышке нет — рычаг КПП рис. 25 и тяга рис. 26 целиком под ней; снизу коврик 28 по дуге Z 1058 (X=5) … 1011 (X=−180) … 893 (X=−392) … 788, вырез под крышку КПП: Y −215…95, Z<908',x0=KX0,x1=KX1,y0=KY0,y1=KY1,xk=KXK)
F.port('люк кпп болты',S109,'винты М6×30 крышки люка в гайки кронштейнов поз. 110: 4 на наклонной части, 2 на плоской; +Z — к головке',d=6,P=1.0)
F.port('рычаг кпп',UP(LEV[0],LEV[1],PZ),'овальное отверстие 130 (по X) × 96 (по Y) в панели 24 и коврике 18 под рычаг и чехол рис. 26, рядом 4 отверстия под винты колпака; плоскость — верх коврика, +Z вверх',L=LEV[2],W=LEV[3])
F.port('педаль акселератора',UP(790,492,DS+24),'ось шарнира педали (вдоль Y) в ушах крышки люка 23, +Z вверх; низ ушей Z=973',d=16)
F.port('педаль акселератора втулки',[frame((790,492+31+1.5,DS+24),(0,1,0)),frame((790,492-31-1.5,DS+24),(0,-1,0))],'наружные плоскости ушей: отверстия Ø16 под втулки валика (толщина уха 3), +Z наружу',d=16,t=3)
F.port('колонка руля',UP(COL[0],COL[1],DS+2.1),'овальный проём 150 (по X) × 84 (по Y) в крышках 21, 22 и полу под рулевую колонку; центр — на оси руля, плоскость — верх крышек, +Z вверх',L=COL[2],W=COL[3])
F.port('педаль тормоза',UP(BRP[0],BRP[1],DS),'прорезь 66×30 (X 912…978, Y 559…589) в полу и коврике под стойку педали тормоза рис. 42, +Z вверх',L=BRP[2],W=BRP[3]); F.port('педаль сцепления',UP(CLU[0],CLU[1],DS+2.1),'прорезь 66×24 в крышке 21 под рычаг педали сцепления (муфта рис. 22), +Z вверх; полик и коврик вокруг свободны X 936…1015, Y 787…823',L=CLU[2],W=CLU[3])
F.port('заслонка обдува',DUCT,'проём 92 (по Z) × 120 в стенке 60.033 под заслонку обдува ног водителя 63.032; плоскость — лицо стенки, +Z в кабину, +X вверх; стенка вогнутая — середина на 3 мм глубже краёв',h=92.0,w=120.0)
F.port('полик',UP(720,950,DF),'верх коврика полика водителя, +Z вверх; сталь полика Z=971, толщина 1,5',z=DF)
F.port('люк бака',Tr(*TKC,B1+G+2)@Rz(TKA),'верх крышки люка бензобака (овал 294×118, длинная ось — +X рамки); проём в доске 262×86',L=294.0,W=118.0)
F.port('кожух горловины',frame(((FIL[0]+FIL[1])/2,WL-3.2,990),(0,-1,0),(1,0,0)),'кожух горловины бака у левого борта: X −2056…−1826, Z 880…1118, вылет 92 у пола, 3 у верха; в доске проём 198×69 под трубу',w=230.0,h=238.0)
F.port('отопитель',UP(-2620,-1070,FZ),'место жидкостного подогревателя рис. 83 на ковре правого борта, +Z вверх'); F.port('проход пол подогреватель',HTW,'отверстие Ø12 в ковре и доске пола под втулку провода питания подогревателя (рис. 55, строка 63); плоскость — верх ковра, +Z вверх; под доской до рамки батарей рис. 57 свободно Z 855…868',d=12); F.port('отопитель выхлоп',UP(*HEX_,FZ),'отверстие в ковре Ø66 и доске Ø62 под выхлопную трубу подогревателя, +Z вверх',d=62)
if HFT: F.port('отопитель болты',[UP(x,y,FZ) for x,y in HFT],'отверстия Ø9 в полу под лапы подогревателя (по рис. 83), пакет ковёр 3 + доска 12',d=9,grip=15)
F.port('сиденье водителя',[UP(x,y,PZ) for x,y in SEAT],'отверстия Ø11 сквозь коврик, утеплитель и лист площадки под болты М10 подставки сиденья (по рис. 81); +Z вверх; низ листа Z=1083,5',d=11)
F.port('сиденье переднее правое',[UP(x,y,PZ) for x,y in FRS],'отверстия Ø9 сквозь правый подиум и балки крепления сиденья (строка 179); низ балки Z≈1040, +Z вверх',d=9,grip=50)
F.port('ящик инструмента',UP(TM,(TY0+TY1)/2,TZ+3.5),f'инструментальный ящик за люком правого борта: X {TX0:.0f}…{TX1:.0f}, Y {TY0:.0f}…{TY1:.0f}, дно Z={TZ-1.5:.0f}, боковые стенки до 846, задняя до 700; верх открыт — над задней стенкой проходит выхлопная труба подогревателя',x0=TX0,x1=TX1,y0=TY0,y1=TY1,z0=TZ-1.5,z1=846.0)
F.port('уголки сидений',[UP(x+dx,WL-32,ZU+26) for x in XU for dx in(-16,16)],'верх полок уголков крепления передних сидений на левом борту: отверстия Ø9, +Z вверх',d=9,t=3)
F.port('сиденья арка левая',[UP(x,s_*y,RTOP+3.1) for s_ in(1,) for x,y in ARX[1][1]],'отверстия Ø9 в крыше левой задней арки над усиливающими пластинами 3 мм, +Z вверх',d=9,grip=7.6); F.port('сиденья арка правая',[UP(x,-y,RTOP+3.1) for x,y in ARX[-1][1]],'отверстия Ø9 в крыше правой задней арки над усиливающими пластинами 3 мм, +Z вверх',d=9,grip=7.6)
HRB=[t[:3,3] for t in port(59,'поручень',default=[Tr(-780,-602,865),Tr(-1725,-602,865)])]
PRU=[t[:3,3] for t in port(74,'поручень',default=[Tr(-343,302,0),Tr(-4109,-333,0),Tr(-4801,-286,0)])[:3]]
F.port('пол поручни',[UP(PRU[0][0],PRU[0][1],PZ),UP(-765,-345,PZ),UP(PRU[2][0],PRU[2][1],FZ),UP(PRU[1][0],PRU[1][1],FZ),UP(-4848,-712,FZ),UP(-4223.6,-478,FZ),UP(*HRB[1][:2],FZ),UP(*HRB[0][:2],PZ)],'точки под нижние опоры вертикальных поручней рис. 86, +Z вверх: 0 — левый подиум за водителем (под опорой крыши дуги № 1), 1 — угол правого подиума у подножки, 2 и 3 — пол под опорами крыши рис. 74 (X≈−4801 и −4109), 4 — задний угол подножки запасной двери, 5 — стойка поз. 12 рис. 86 у её переднего угла (два винта М6 на ±39 по X), 6 — задний угол пассажирской подножки: отверстие Ø36 сквозь ковёр и доску прямо над втулкой рамы 59.114 (Ø34,5, верх Z=865), 7 — верх правого подиума у переднего угла подножки (стойка 3205-07-8202052), под ним вторая втулка рамы, отверстия в подиуме нет')
F.port('проём двигателя',UP((KX1+XB)/2,(KY0+KY1)/2,RT),'проём панелей 24 и 32 под капотом: X −6…435; слева край Y=165,4, справа −400 (сзади X<−6 — тоннель крышки КПП, Y −309…165); верх панелей Z=1085; дальше вперёд, X 435…1114, пол водителя Z=971 начинается от Y=246; задняя стенка капота X=20 стоит на панелях между крышкой КПП (передний край X=−4, коврик 28 — до X=5, Z≤1060) и двигателем',x0=KX1,x1=XB)
F.port('кожух арки правой',AFB,'верх правой передней арки под капотом: отверстия Ø9 над пластинами 3 мм (строки 52–54) — опоры воздушного фильтра и т. п.',d=9,grip=4.6)
F.port('люк запаски',UP(*SPH,FZ),'люк 86×238 в полу над запасным колесом, крышка поворачивается на заклёпке у края Y=+134',L=238.0,W=86.0)
F.port('подножка',UP((SX0+SX1)/2,SYD,SZ1),'середина наружного края нижней ступени пассажирской подножки, +Z вверх; передняя кромка накладки Y=−1183',w=SX1-SX0); F.port('подножка запасной двери',UP((QX0+QX1)/2,QYD,QZ),'середина наружного края подножки запасной двери, +Z вверх; лист ступени Z=635,5…637, нижний лист zl, всё в пределах |Y|≤1163',w=QX1-QX0,zl=ZL); F.port('подножка запасной двери винты',[UP(x,QYD+31,QZ+2.5) for x in(-4740,-4420)],'саморезы 4×18 профиля 58 сквозь лист ступени: под ними полка стенки рис. 61',d=4,L=18)
F.port('саморезы стен',[T for T,_ in FAST['w418'] if abs(T[2,2])<.5 and (abs(T[1,3])>1188 or T[0,3]<-5540)],'саморезы 4×18, входящие в обивку и каркас бортов и задка: центр опорной плоскости головки, +Z в салон',d=4,L=18)
F.notes+=['Рис. 60: уголки крепления сидений 60.178 стоят в паре с уголками 66.035; передняя пара (X=−285, у стояночного тормоза) показана на чертеже рис. 66 (поз. 31, средний пояс сразу за передней аркой) и оставлена, хотя в этой планировке салона сиденья над ней нет: первое сиденье начинается дальше; третье место кроме чертежа ничем не подтверждено']
F.notes+=['полы: фанера 12 мм, ковёр 3 мм, коврики 4–5 мм, кожухи арок и панели — лист 1,5 мм (приняты по LAYOUT и пропорциям разрезов)','рис. 60, крышка люка над КПП: плоская часть X −287…−4 на Z=1090, скат 38° до пола у X=−552 (разрез Г-Г); рычаг коробки и тяга переключения проходят под ней, отверстия в крышке не нужны','поз. 24: площадка под сиденьем водителя и рычагом КПП — вся на уровне подиума; люк 23 (на плане начинается ещё под площадкой, X≈180) укорочен до X 448…890, потому что над этим местом стоит правая передняя лапа подставки сиденья рис. 81','у колонки полик, коврик и передняя крышка 22 выдвинуты вперёд до X=1113 — под кожух колонки рис. 39 (на плане обвод передка здесь ровный)','люк над центральным тормозом (поз. 23, строка 37) на плане не выделен — поставлен на площадке справа от сиденья','внутренний край передних арок понижен до 1066 по кривой плана (между верхом арки и вертикальной стенкой); коврик 100 закрывает его, переходит через кромку на переднюю стенку','люк бензобака передвинут против плана назад — над датчик уровня и фланец забора топлива рис. 9 (X≈−2120)','пассажирская подножка: нижняя ступень Z=467 — вровень с порогом проёма, снятым с фотографии (верх порога 474), верхняя Z=675 — посередине до пола; нижняя углублена в салон (подступенок Y −927…−829), задняя стенка кончается у Y=−1149,5 — для складывания створок рис. 77','подножка запасной двери: нижний лист опущен к порогу проёма (Z=437), ступень осталась на 640','поз. 25/39, 60/115, 121 и строка 64: одинаковые профили поставлены на все кромки (по 2 и по 1)','профиль 27 на плане стоит поперёк проёма у переднего края панелей (X≈470); там двигатель Д-245, поэтому он поставлен под переднюю кромку крышки люка','строка 76: коврик показан вместе со сварным инструментальным ящиком — отдельной строки на ящик в каталоге нет','поз. 28 — коврик по нижним дугам кронштейнов 110 (выноска 28 разреза Г-Г указывает на переднюю кромку дуги), сзади вырез 310 мм под крышку КПП рис. 25; низ кронштейнов на разрезе оборван, принят Z=788','сечения ПА-188 (внутренний угол), ПА-189, ПА192-10, ПК 02109-6 — по разрезам А-А и Р-Р']
V0=(0,.02,1,.345)
F.notes+=['Рис. 60: сторона кожухов арок, обращённая к колесу, и низ подножек показаны чёрными (мастика, краска рамы) — по фотографиям; в каталоге покрытие не указано','Рис. 60: коврик 28 и мягкие слои крышки люка КПП обрезаны на 42 мм от приёмной трубы глушителя (допущение)','Рис. 60: вертикальная стенка правой передней арки стоит на |Y|=640, как левая (в layout.py −725): так на плане ложится кривая пониженного края (|Y|≈737) и остаётся место для хода тормозной камеры; у амортизаторов обе стенки выштампованы наружу на 10 мм — на чертеже этого не видно','Рис. 60: передний край настила у колонки прорезан по кронштейну фары рис. 63 — вырез строится по самой детали']
F.view=[dict(dir='-90,89.99',ex=0,crop=V0),dict(dir='-62,32',ex=1,crop=V0),dict(dir='-62,32',ex=0,crop=V0),
 dict(dir='-6,9',ex=0,cut='x=-1241',zoom='132*1.08',crop=(.57,.36,1,.635),only='67,68,69,70,72,74,75,114,129,132,133,134,135,137,138,139,140,141'),            # А-А
 dict(dir='-88,5',ex=0,cut='-y=-64',zoom='155*1.12',crop=(.25,.63,.63,.815),only='145,146,147,148,149,151,152,153,154,155,43,42,15,106,114'),                       # Г-Г
 dict(dir='-60,20',ex=1,crop=(.25,.63,.63,.815),only='42,43,145,146,147,148,149,150,151,152,153,154,155,156'),                                                       # крышка люка КПП в разборе
 dict(dir='-90,3',ex=0,cut='-y=-655',zoom='175*1.35',crop=(.66,.635,1,.83),only='56,57,58,59,62,74,75,114,116,132,129,157,158,159,173,174,175,176,177,49,47,67,46'),          # Р-Р
 dict(dir='180,4',ex=0,cut='-x=-845',zoom='159*1.15',crop=(.3,.84,.61,.99),only='46,62,63,64,65,114,116,157,158,159,170,171,74,67,129,132'),                                      # Л
 dict(dir='180,3',ex=0,cut='-x=-4560',zoom='162*1.02',crop=(.68,.82,1,1),only='85,86,87,89,92,93,94,95,96,75,114,115,160,161,162'),                                 # Б
 dict(dir='177,3',ex=0,cut='-x=-2700',zoom='12*1.3',crop=(.03,.36,.32,.63),only='11,12,13,15,113,114,116,125,126,128'),                                               # М-М
 dict(dir='178,3',ex=0,cut='-x=-3601',zoom='79*1.15',crop=(.3,.38,.62,.57),only='9,10,75,77,79,80,81,83,106,107,112,114,142,143'),                                   # В-В
 dict(dir='-87,4',ex=0,cut='-y=-900',zoom='91*1.3',crop=(.03,.64,.27,.84),only='91,96,75,114,120,121,122'),                                                          # Д-Д
 dict(dir='3,5',ex=0,cut='x=-1300',zoom='167*2.2',crop=(.03,.85,.25,.98),only='48,71,72,114,129,132,167,168,169,138,137'),                                           # П
 dict(dir='-38,42',ex=0,zoom='30,39*.8',crop=(.74,.02,1,.2),only='17,20,29,30,32,33,34,35,36,37,38,39,40,60,114,144,16,22')]                                          # место водителя
F.notes+=['Рис. 60: край панели 60.039 у каркаса капота подведён к рельсу 89.062 (Y 240,9 вместо 246), внутренний край подиума отогнут вниз до кронштейна наклонной крышки над КПП — форма этих отгибов на чертеже не видна, принята, чтобы не было щелей на улицу', 'Рис. 60: у стенки подножки поз. 89 снизу сзади добавлен отгиб до нижнего пояса борта (X −1686…−1610) — допущение: на чертеже этот угол не показан']
F.notes+=['Рис. 60: чтобы из салона не было видно улицу, несколько кромок доведены до соседей с зазором 1–2 мм: лист ступени у аварийной двери — до стоек и обшивки борта (рядом была дыра 20×35 мм), кожух правой задней арки — до стойки этой двери, стенка ступеньки пола у капота — за полку каркаса капота, кожух левой передней арки и полик водителя — до усилителя борта у двери водителя, задняя стенка пассажирской подножки — до уплотнителя двери; торцы вертикальных стенок задних арок отогнуты под сварку. На чертеже этих кромок не видно, это допущение', 'Рис. 60: полоса кожуха правой передней арки между капотом и ковром покрашена в серый, как соседняя панель 60.047; на фотографиях это место закрыто, цвет — допущение']
F.save()
