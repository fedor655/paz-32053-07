"""Рис. 4 — кривошипно-шатунный механизм Д-245: коленвал с противовесами и вкладышами, шатуны, поршни, привод и шкив носка, маховик.
Оси — двигателя (ENGINE): x вперёд, y влево, z вверх, начало на оси коленвала между цилиндрами 2 и 3. Коленвал повёрнут на TH градусов после ВМТ цилиндров 1 и 4."""
import sys,os; sys.path.insert(0,os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from registry import *; from rot import *; from sdf import bevel; from layout import *
F=Fig(4); F.base=ENGINE; F.dups()
TH=40.0; R=STROKE/2; L=ROD; RC=Rx(-TH)                         # коленвал вращается по часовой, если смотреть спереди: +z → +y
Xf=lambda x,y=0,z=0: frame((x,y,z),(1,0,0),(0,1,0)); Xb=lambda x,y=0,z=0: frame((x,y,z),(-1,0,0),(0,1,0)); YZ=Xf(0)       # рамки: +Z вперёд / назад
cx=lambda d,x0,x1,y=0,z=0,**k: tf(cyl(d,x1-x0,**k),Xf(x0,y,z)); ex_=lambda c,x0,x1: tf(ext(c,x1-x0),Xf(x0)); bv=lambda c,x0,x1,q=2.0: tf(bevel(c,x1-x0,c=q,cb=q),Xf(x0)); rv=lambda P,n=96: tf(rev(P,n),YZ)      # rv: профиль [(r,x)…]
uz=lambda a: np.array([0,math.cos(math.radians(a)),math.sin(math.radians(a))])
# ═════════ коленчатый вал (местные оси: шейки 1 и 4 вверху, z) ═════════
DJ,DP=75.25,68.25; HP=23.0                                    # коренные и шатунные шейки; половина длины шатунной шейки
MB=[(280.,44.),(140.,44.),(0.,44.),(-140.,44.),(-273.,34.)]
WEB=[]                                                        # щёки: (x0,x1,знак кривошипа, x шатунной шейки, противовес?, передняя?)
for i,c in enumerate(CYL):
    s=1 if i in(0,3) else -1; WEB+=[(c+HP,c+47.4,s,c,i in(0,2),True),(c-(47.4 if i<3 else 45.5),c-HP,s,c,i in(1,3),False)]
XT0,XT1=-255.5,-290.5                                         # упорные торцы пятой коренной шейки
XF=-333.0; RB=39.0; AF=[90+45*k for k in range(8)]            # торец фланца; отверстия: первое (вверху) — штифт, остальные — 7 болтов
CAV_V,CAV_D=66.0,29.1                                          # полость шатунной шейки — под резьбовую заглушку М30
def web2(cw):
    """контур щеки: головка у шатунной шейки, талия, хвост (плоский — под противовес)"""
    return (CrossSection.batch_hull([circ2(74,(0,R),n=72),rect2(104,30,8,(0,-27))])+(circ2(104,n=96)^rect2(80,40,0,(0,-34)))) if cw else CrossSection.batch_hull([circ2(76,(0,R),n=72),circ2(108,n=72)])^rect2(220,300,0,(0,102))
W2={k:web2(k) for k in(True,False)}
def crank():
    A=[]; C=[]
    for x0,x1,s,c,cw,fr in WEB:
        b=bv(W2[cw],x0,x1,2.6); lip=x1 if fr else x0; q=1 if fr else -1
        tp=tf(box(90,200,40,a='ccl'),frame((lip,0,R+27.5),(q*.82,0,.57),(0,1,0))); b=b-tp                                     # косая фаска на верхушке щеки у коренной шейки
        b=union(b,cx(DP+5,*((x0-.5,x0+4) if fr else (x1-4,x1+.5)),0,R,n=72)); A.append(tf(b,Rx(0 if s>0 else 180)))
    for i,c in enumerate(CYL): s=1 if i in(0,3) else -1; A.append(cx(DP,c-HP-2,c+HP+2,0,s*R,n=96))
    J=[(257,303.5),(117,163),(-23,23),(-163,-117)]
    for a,b in J: A.append(cx(DJ,a,b,n=96))
    for a in(257.4,162.6,117.4,22.6,-22.6,-117.4,-162.6): k=.45*(1 if a in(257.4,117.4,-22.6,-162.6) else -1); A.append(cx(DJ+8,min(a+k,a-4*k/.45*1),max(a+k,a-4*k/.45),n=72))
    A.append(cx(104,XT0-.0,XT0+15,n=96))                                                                                   # упорная площадка восьмой щеки
    A.append(rv([(0,XT0+2),(DJ/2,XT0+2),(DJ/2,XT1-.5),(53,XT1),(53,-294),(50,-294),(50,XF+1.5),(48.5,XF),(0,XF)]))           # пятая шейка, упорный бурт, шейка сальника и фланец Ø100
    A.append(rv([(0,300),(DJ/2,300),(DJ/2,303),(DJ/2-1,304),(24,304),(24,317.2),(23.2,318),(19,318),(19,413.6),(18.2,415),(16,415),(16,436),(15,437),(0,437)]))      # носок: упор шестерни, Ø38, Ø32 под зажимные кольца
    s=union(A)
    for x0,x1,sg,c,cw,fr in WEB:                                                                                           # масляные каналы и заглушки
        T=Rx(0 if sg>0 else 180); xm=(x0+x1)/2
        if fr:
            mj=min((m for m,_ in MB),key=lambda m:abs(m-(c+70))); Tc,Lc=along((mj,0,-39),(xm,0,28)); C+=[tf(tf(cyl(7,Lc,n=14),Tc),T),tf(cyl(7,R+13,26,n=14),T@Tr(xm)),tf(cyl(14,9,-7.0,n=24),T@frame((xm,0,R+37),(0,0,1),(1,0,0)))]
        else:
            C+=[tf(cx(CAV_D,x0-1,c+HP+9,0,CAV_V,n=48),T),tf(cx(31,x0-1,x0+1.4,0,CAV_V,c2=1.2,n=48),T),tf(cyl(4.3,29,-28,n=10),T@frame((x0+8.5,0,R+37),(0,0,1),(1,0,0))),tf(cyl(6,40,CAV_V,n=16),T@Tr(c,0,0))]
    Tc,Lc=along((WEB[7][1]-12,54,6),(MB[4][0],0,0)); C+=[tf(cyl(7,Lc+3,-3,n=14),Tc),tf(cyl(14,9,-7,n=24),frame((WEB[7][1]-12,52,6),(0,1,0),(1,0,0)))]
    for i,(m,_) in enumerate(MB): C.append(tf(cyl(8,90,-45,n=16),Tr(m)@Rx(55)))
    for x0,x1,sg,c,cw,fr in WEB:                                                                                           # резьба под болты противовесов
        if cw: C+=[tf(cyl(12.9,40,-30,n=16),Rx(0 if sg>0 else 180)@frame((x1-12.2 if fr else x0+12.2,u,-42),(0,0,-1),(1,0,0))) for u in(27,-27)]
    C+=[tf(cyl(18.9,50,-49,n=24),Xf(437)),tf(cyl(21,3,-1.5,d2=21,n=24),Xf(437)),cx(52,XF-1,XF+22,n=64,c2=2),cx(22,XF-1,XF+34,n=32,c2=8)]
    FR=inv(RC); C+=[tf(cx(12 if k==0 else 12.9,XF-1,XF+25,*(RB*uz(a)[1:]),n=20),FR) for k,a in enumerate(AF)]                  # отверстия фланца заданы в осях двигателя
    for x in XK: C.append(tf(cyl(22.1,6.02,-3.01,n=40),Tr(x,0,21.5+11-9)@Rx(90)))                                            # пазы сегментных шпонок
    return diff(s,C)
XK=(333.0,361.5)
CR=Part(crank(),'forged',proxy=None); print('вал',CR.tris(),f'{time.time()-F.t0:.1f} с')
F.add(20,CR,RC)
E_=lambda v: tuple((RC[:3,:3]@np.asarray(v,float)))             # вектор местных осей вала → оси двигателя
SX=lambda s: RC@Rx(0 if s>0 else 180)
# ── противовесы, болты, стопорные пластины ──
CWW=29.0
def cweight():
    """противовес: сектор R114 с двумя колодцами под болты; ось x — толщина (0…29, 0 — со стороны коренной шейки), сидит на хвосте щеки"""
    c=circ2(228,n=144)^poly2([(-88,-42.05),(-88,-150),(88,-150),(88,-42.05)]); c=c.offset(-6).offset(6); wing=(circ2(228,n=144)^union2(poly2([(52.3,-60),(52.3,-20),(66,-16),(84,-34),(88,-60)],6),poly2([(-52.3,-60),(-52.3,-20),(-66,-16),(-84,-34),(-88,-60)],6)))
    s=union(bv(c,0,CWW,2.0),bv(wing,0,24.4,1.5)); s=diff(s,cx(104.4,-1,37,n=96))
    s=s-(cx(260,-1,3.0,n=96)-rv([(0,-2),(92.5,-2),(97.5,3.01),(0,3.01)],96))                                            # кромка со стороны коренной опоры срезана: проходит мимо лап передней крышки
    pk=[box(33,40,60,at=(12.2,u,-94),a='cch') for u in(29,-29)]; return diff(s,pk,[cyl(14.6,80,-120,n=20).translate((12.2,u,0)) for u in(27,-27)],box(8,14,40,at=(12.2,0,-108),a='cch'),tf(cyl(9,14,n=16),frame((CWW+.5,62,-66),(-1,0,0))),tf(cyl(9,14,n=16),frame((CWW+.5,-62,-66),(-1,0,0))))
def union2(*a): return CrossSection.batch_boolean(list(a),OpType.Add)
CW=Part(cweight(),'forged')
def lockplate():
    """стопорная пластина: ромбическая лапка с отверстием, край отогнут на грань головки"""
    p=ext(CrossSection.batch_hull([circ2(23,(0,0)),rect2(4,16,1,(-14.5,0)),rect2(3,21.5,1,(12,0))])-circ2(14.8),1.4); up=box(1.4,21,9,at=(10.7,0,0),a='lcl'); return Part(union(p^box(60,60,9,at=(12.1,0,-1),a='hcl'),up),'steel')
LP=lockplate(); BC=fast.bolt(14,75,1.5,b=30,S=21,k=9,mat='steel_dark')
for x0,x1,s,c,cw,fr in WEB:
    if not cw: continue
    T=SX(s)@(Tr(x1)@Rz(180) if fr else Tr(x0)); e=E_((0,0,-s)); e=np.array(e); F.add(34,CW,T,ex=25*e)
    for u in(27,-27): B=T@frame((12.2,u,-94),(0,0,-1),(0,math.copysign(1,u),0)); F.add(32,LP,B,ex=95*e); F.add(35,BC,B@Tr(0,0,1.45)@Rz(30),ex=150*e)
# ── заглушки, шплинты, трубки масляных полостей ──
P30=Part(diff(fast.rod(30,1.5,14,c0=1.2,c1=1.2),cyl(17,10,5,n=32),box(40,5,5,at=(0,0,10.5),a='ccl'),tf(cyl(4.3,40,n=10),Tr(0,0,6.9)@Ry(-90))),'steel')      # заглушка: стакан со шлицем и отверстием под шплинт
CT=fast.cotter(4,22,bend=0); TB=Part(tube(5.9,4,25,c=.4,n=16),'copper'); W14=fast.welch(14,1.2,6.5)
for x0,x1,s,c,cw,fr in WEB:
    T=SX(s); u=np.array(E_((0,0,s)))
    if fr: F.add(33,W14,T@frame(((x0+x1)/2,0,R+30.2),(0,0,1),(1,0,0)),ex=60*u)
    else:
        F.add(14,P30,T@frame((x0+15.4,0,CAV_V),(-1,0,0),(0,0,-1)),ex=(-62,0,0)); F.add(13,CT,T@frame((x0+8.5,0,R+36.6),(0,1,0),(0,0,-1)),ex=48*u); F.add(45,TB,T@Tr(c,0,R+34.1-25.4),ex=75*u)
F.add(33,W14,RC@frame((WEB[7][1]-12,45.2,6),(0,1,0),(1,0,0)),ex=60*np.array(E_((0,1,0))))
# ═════════ вкладыши, полукольца ═════════
def half(D,d,w,up,holes=(),groove=0,tab=0):
    """вкладыш: полуцилиндр (ось X), up=±1; holes — углы отверстий, groove — ширина масляной канавки, tab — усик в постель"""
    s=tf(tube(D,d,w,-w/2,n=96),YZ); s=s^box(w*2,D*2,D,at=(0,0,.04*up),a='ccl' if up>0 else 'cch'); s=s-tf(union(cyl(d+1.4,1.5,w/2-.7,d2=d+3,n=64),cyl(d+3,1.5,-w/2-.8,d2=d+1.4,n=64)),YZ)
    if groove: s=s-tf(tube(d+2.2,d-6,groove,-groove/2,n=96),YZ)
    s=diff(s,[tf(cyl(7.5,D,n=16),frame((0,0,0),uz(a))) for a in holes])
    if tab: s=s+box(5,1.4,3.4,at=(w/2-8,-D/2-1.0,.04*up),a='cl'+('l' if up>0 else 'h'))
    return Part([(s,'steel')],kind='shell')
aG=math.degrees(math.atan2(44,126)); aC=math.degrees(math.atan2(CAM[1],CAM[0]))        # направления каналов блока: главная магистраль, распредвал
MU=half(80.94,75.45,42,1,(aG,aC),4.5,1); ML=half(80.94,75.45,42,-1,(-60,),0,1); M5U=half(80.94,75.45,32.6,1,(aG,aC),4.5,1); M5L=half(80.94,75.45,32.6,-1,(-60,-120),0,1)
for m,_ in MB[:4]: F.add(30,MU,Tr(m),ex=(0,0,150)); F.add(19,ML,Tr(m),ex=(0,0,-150))
F.add(46,M5U,Tr(MB[4][0]),ex=(0,0,150)); F.add(11,M5L,Tr(MB[4][0]),ex=(0,0,-165))
def thrust(up):
    """упорное полукольцо 2,6 мм: две смазочные канавки, у нижнего — усики у стыка"""
    s=tube(102.6,83,2.6,n=96); s=s^box(200,120,20,at=(0,.05*up,-5),a='cll' if up>0 else 'chl'); s=diff(s,[tf(box(40,3.2,1.2,at=(46,0,2.0),a='ccl'),Rz(a*up)) for a in(45,90,135)])
    if up<0: s=union(s,[box(8,7,2.0,at=(q*46.6,-6,0),a='ccl')^cyl(103,3) for q in(1,-1)]); s=s-cyl(4,9,-1,n=14).translate((0,-46.4,0))
    return Part(tf(s,I()),'alu')
TU,TL=thrust(1),thrust(-1)
for x,q in((-256-2.55,1),(-290+2.55,-1)):
    G=Xf(x) if q>0 else Xb(x)
    F.add(47,TU,G,ex=(-14 if q<0 else 14,0,95)); F.add(12,TL,G,ex=(-14 if q<0 else 14,0,-95))
# ═════════ шатун ═════════
YB=44.4; ZS_,ZN=20.0,-29.0                                     # болты шатуна: y; опорные плоскости головки и гайки
def beam2(z,w): return rect2(w,.1,0,(0,z))
notch=box(5.4,2.4,4,at=(19-8,-36.5-1.3,0),a='clc')
def conrod():
    """шатун: двутавровый стержень с плавными переходами к головкам, верхняя головка с площадкой и отверстием смазки, нижняя — с плечами под болты"""
    big=CrossSection.batch_hull([rect2(107,34,3,(0,1)),rect2(84,2,0,(0,34))])+CrossSection.batch_hull([rect2(74,2,0,(0,33)),rect2(46,2,0,(0,56))]); sm=circ2(62,(0,L),n=72)+CrossSection.batch_hull([rect2(46,2,0,(0,L+22)),rect2(24,2,0,(0,L+32.5))])
    rod=CrossSection.batch_hull([rect2(44,2,0,(0,44)),rect2(31,2,0,(0,L-24))]); sil=(big+sm+rod).offset(16,JoinType.Round,2,48).offset(-16,JoinType.Round,2,48)      # силуэт с галтелями R16
    th=poly2([(-22.4,0),(22.4,0),(22.4,52),(14,84),(14,L-52),(19,L-26),(19,L+60),(-19,L+60),(-19,L-26),(-14,L-52),(-14,84),(-22.4,52)])                                  # толщина вдоль стержня
    s=union(bv(big,-22.4,22.4,1.6),bv(sm,-19,19,1.4),tf(bevel(sil,28,c=1.5,cb=1.5),Xf(-14)),tf(ext(sil.offset(-1.5),60),Xf(-30))^tf(ext(th,300),frame((0,150,0),(0,-1,0),(1,0,0))))
    pk=CrossSection.batch_hull([circ2(23,(0,76)),circ2(15,(0,L-46))]); c1=tf(union(hull(ext(pk.offset(2.6),.1,11),ext(pk.offset(-1.4),.1,0)),ext(pk.offset(2.6),21,10.95)),Xf(3.2)); cut=[c1,tf(c1,Rz(180))]      # карманы двутавра
    return diff(s,cut,cx(73,-60,60,n=96),cx(46,-60,60,0,L,n=72),[cyl(14.3,90,-20,n=24).translate((0,q*YB,0)) for q in(1,-1)],[union(cyl(21.4,60,ZS_,n=24),box(21.4,30,60,at=(0,0,ZS_),a='cll' if q>0 else 'chl')).translate((0,q*YB,0)) for q in(1,-1)],cyl(6,30,L+20,n=16),cyl(10,4,L+31,n=16),notch,box(300,300,60,a='cch'))
def concap():
    """крышка шатуна: плечи под гайки, рёбра жёсткости по дуге"""
    o=rect2(107,49,3,(0,-7.5)); s=union(bv(o,-22.4,22.4,1.6),bv(CrossSection.batch_hull([rect2(72,2,0,(0,-20)),rect2(66,2,0,(0,-32)),rect2(44,2,0,(0,-50))]),-22.4,22.4,1.6),bv(CrossSection.batch_hull([rect2(44,2,0,(0,-48)),rect2(30,2,0,(0,-56))]),-7,7,1.5))
    return diff(s,cx(73,-60,60,n=96),[cyl(14.3,90,-80,n=24).translate((0,q*YB,0)) for q in(1,-1)],[union(cyl(27,40,ZN-40,n=24),box(27,40,40,at=(0,0,ZN-40),a='c'+('l' if q>0 else 'h')+'l')).translate((0,q*YB,0)) for q in(1,-1)],notch,box(300,300,.08,a='ccc'),box(300,300,60,a='ccl'))
CROD=Part(conrod(),'forged'); CCAP=Part(concap(),'forged'); BU=Part(diff(tf(tube(46.02,42.05,37.6,-18.8,c=.8,ci=.8,n=72),YZ),cyl(6,60,n=16),tf(tube(44.4,40,4,-2,n=72),YZ)),'bronze')
SU_,SL_=half(72.95,68.5,38,1,(90,),0,1),half(72.95,68.5,38,1,(90,),0,1)
def rodbolt():
    """шатунный болт М14×1,5: головка с лыской против проворота, центрирующий поясок у разъёма"""
    b=fast.bolt(14,66,1.5,b=22,head_='cyl',dk=20,k=7.5,drive='none',d1=12.6,mat='steel_dark'); s=b.bodies[0][0]; s=union(s,cyl(14.2,16,-ZS_-8,c=.6,n=32))-box(30,10,30,at=(0,7.0,.01),a='cll')-box(30,10,30,at=(0,-6.4,.01),a='chl'); s=s^rev([(0,-90),(10.5,-90),(10.5,4.6),(7.4,7.6),(0,7.6)],48); return Part(s,'steel_dark',proxy=union(cyl(12.6,66,-66,n=20),cyl(14.2,16,-ZS_-8,n=20),(cyl(20,7.5,0)^box(30,13.4,30,at=(0,.3,-1),a='ccl'))),kind='bolt',h=7.5,L=66,d=14)
RBL=rodbolt(); RN=fast.nut(14,1.5,S=19,m=13,mat='steel_dark'); RW=Part(diff(union(cyl(26,1.5,n=40)-box(30,10,9,at=(0,11.2,0),a='clc'),box(12,1.5,8.5,at=(0,9.7,0),a='cll'),box(12,3,1.5,at=(0,8.2,0),a='cll')),cyl(14.5,9,-3,n=24)),'steel',kind='washer',h=1.5)      # край отогнут на грань гайки
# ═════════ поршень ═════════
ZC,ZK=70.0,-50.0; GR=[(22.5,3.2),(31.0,3.2),(40.5,5.2)]              # днище и низ юбки от оси пальца; кольцевые канавки: низ от днища, высота
def piston():
    """поршень: камера сгорания с горловиной Ø48, три канавки, бобышки пальца с канавками стопорных колец, полость юбки"""
    o=[(0,ZK),(52.6,ZK),(54.7,ZK+3),(54.85,0),(54.7,ZC-42)]
    for g,h in GR[::-1]: o+=[(54.6,ZC-g),(49.2,ZC-g),(49.2,ZC-g+h),(54.6,ZC-g+h)]
    o+=[(54.4,ZC-1),(53.4,ZC),(0,ZC)]; s=rev(o,120)
    bowl=rev([(0,ZC+1),(24.5,ZC+1),(24.2,ZC-1.4),(25,ZC-4),(29.5,ZC-13),(30,ZC-17),(27,ZC-22),(21,ZC-24),(14,ZC-21),(4,ZC-13),(0,ZC-12.4)],72)
    cv=rev([(0,ZK-1),(47.6,ZK-1),(47.6,ZK+5),(46.2,ZK+8),(46.2,ZC-46),(42,ZC-37),(33,ZC-33),(0,ZC-33)],96); bs=[hull(tf(cyl(62,40,n=48),frame((q*20,0,0),(q,0,0),(0,1,0))),box(34,44,2,at=(q*37,0,ZC-34),a='ccl')) for q in(1,-1)]
    s=diff(s,bowl,cv-union(bs),cx(42.05,-80,80,n=72),*[cx(44.8,q*46.2-1.15,q*46.2+1.15,n=72) for q in(1,-1)],[tf(cyl(3,20,n=10),Tr(0,0,ZC-GR[2][0]+GR[2][1]/2)@Rz(a)@Tr(42)@Ry(90)) for a in range(20,360,40)])
    return diff(s,[cx(44.4,min(q*47.6,q*60),max(q*47.6,q*60),n=72) for q in(1,-1)],[tf(cyl(5,34,n=12),frame((q*36,13,4),(0,.35,1))) for q in(1,-1)])
PN=Part(piston(),'alu'); PIN_=Part(rv([(14,-45),(20,-45),(20.98,-44),(20.98,44),(20,45),(14,45),(11.5,30),(11.5,-30)],72),'steel_bright')
R1,R2,R3=piston_ring(110,3,t=4.5,kind='chrome'),piston_ring(110,3,t=4.5,kind='comp'),piston_ring(110,5,t=4.5,kind='oil'); CL=snap_ring(37.6,44.4,2.0)
KIN=[]; ZQM=max(math.sqrt(L*L-(R*math.sin(math.radians(TH)))**2)+s*R*math.cos(math.radians(TH)) for s in(1,-1))      # в разносе поршневые группы стоят в один ряд на одной высоте
for i,c in enumerate(CYL):
    a=math.radians(TH+(0 if i in(0,3) else 180)); yp,zp=R*math.sin(a),R*math.cos(a); zq=zp+math.sqrt(L*L-yp*yp); d=np.array([0,-yp,zq-zp])/L; T=frame((c,yp,zp),d,(1,0,0)); P=Tr(c,0,zq); KIN.append((c,yp,zp,zq)); xp,zz=c*.9,360+ZQM-zq
    F.add(42,CROD,T,ex=(0,0,190)); F.add(43,BU,T@Tr(0,0,L),ex=(-70,0,190)); F.add(17,CCAP,T,ex=(0,0,-150)); F.add(18,SU_,T,ex=(0,0,105)); F.add(18,SL_,T@Rx(180),ex=(0,0,-85))
    for q in(1,-1):
        F.add(44,RBL,T@Tr(0,q*YB,ZS_)@Rz(0 if q<0 else 180),ex=(0,0,290)); B=T@Tr(0,q*YB,ZN)@Rx(180)@Rz(0 if q<0 else 180); F.add(15,RW,B,ex=(0,0,-185)); F.add(16,RN,B@Tr(0,0,1.5)@Rz(0),ex=(0,0,-215))
    F.add(39,PN,P,ex=(xp,0,zz)); F.add(40,PIN_,P,ex=(xp-110,0,zz)); F.add(41,CL,[P@Xf(-47.2),P@Xf(45.2)],ex=[(xp-120,0,zz),(xp+27,0,zz)])
    for k,(row,r,(g,h),z,an) in enumerate(((36,R1,GR[0],140,30),(37,R2,GR[1],122,150),(38,R3,GR[2],104,270))): F.add(row,r,P@Tr(0,0,ZC-g+.1)@Rz(an),ex=(xp,0,zz+z))
# ═════════ носок: шпонки, шестерни, маслоотражатель, шкив, зажимные кольца ═════════
BET=19.76; KW=(6.05,2.75); KD=Rx(-TH)[:3,:3]@np.array([0,0,1.])        # направление шпонок (к шейке 1)
WK=fast.woodruff(6,22,9); G13=gear(3,18,30,bore=38.02,helix=-BET,key=KW,mat='steel'); G14=gear(3,30,20,bore=38.02,helix=-BET,hub=(49,24.8,-2.9),web=(11,4.5),mat='steel'); X13,X14=318.0,351.0
_b38=cyl(38.05,80,-20,n=96); G13=Part([(G13.bodies[0][0]-_b38,'steel')],'steel',low=G13.low,proxy=G13.proxy-_b38,**G13.info); G14=Part([(G14.bodies[0][0]-_b38,'steel')],'steel',low=G14.low,proxy=G14.proxy-_b38,**G14.info)      # расточки точно по носку вала
G13.proxy=G13.proxy-box(22,6.05,60,at=(10.8,0,-10),a='ccl')            # паз шпонки — и в теле проверки
PHK=90-TH                                                       # азимут шпонок (и зуба №0 шестерни 13) в плоскости (y,z)
_T=port(7,'привод насоса масляного',ENGINE,default=[Xf(X14,0,-102.01)])[0]; _g=gear(3,34,20,20,helix=BET); _M=_T@mate(_g,G14,a=90); PH14=math.degrees(math.atan2(_M[2,0],_M[1,0]))      # зубья шестерни 14 попадают во впадины шестерни насоса рис. 7
_kc=tf(box(21.72,6.05,80,at=(0,0,-20),a='lcl'),Rz(PHK-PH14)); G14=Part(diff(G14.bodies[0][0],_kc),'steel',low=G14.low,proxy=G14.proxy-_kc,**G14.info)
for x in XK: F.add(31,WK,RC@frame((x,0,21.5),(0,0,1),(1,0,0)),ex=(30,0,70))
F.add(21,G13,Xf(X13)@Rz(PHK),ex=(60,0,0)); F.add(22,G14,Xf(X14)@Rz(PH14),ex=(105,0,0))
def slinger():
    """передний маслоотражатель: тарелка с 14 радиальными зигами"""
    s=rev_sheet([(19.05,.75),(30,.75),(42.5,4.2)],1.5,4,84); rb=[]
    for k in range(14):
        a=hull(box(4.2,3.4,.1,at=(26.0,0,1.4),a='lcl'),box(4.2,1.2,1.9,at=(26.6,0,1.4),a='lcl')); b=tf(hull(box(11,3.4,.1,a='lcl'),box(10,1.2,1.9,a='lcl')),frame((29.9,0,1.4),(-.264,0,.9645),(.9645,0,.264))); rb+=[tf(union(a,b),Rz(360*k/14))]
    return Part(diff(union(s,rb),[mv(b,0,0,-1.5) for b in rb]),'steel')
F.add(29,slinger(),Xf(373.0),ex=(125,0,150))
P0=pulley(150,2,'11x10',hub=(56,30),bore=30,web=(10,None),e=14); gz=P0.info['gz']; X15=GROOVE[0]-gz[0]; WP_=P0.info['W']; print('шкив gz',gz,'W',WP_,'x',X15,'→',X15+WP_)
def crankpulley():
    """шкив: обод с двумя ручьями на диске, длинная ступица Ø50 с буртиком и ступенчатой расточкой под зажимные кольца"""
    XH1=474.0; h=rv([(0,374.7),(24.2,374.7),(25,375.5),(25,438),(28,441),(33,X15+3),(33,X15+WP_/2),(29.5,470),(29.5,473),(28.5,XH1),(0,XH1)],96); s=union(tf(P0.bodies[0][0],Xf(X15)),cx(40,X15,470),h)
    s=diff(s,rv([(0,370),(19.6,370),(19.03,376),(19.03,415.6),(16.05,417),(16.05,425),(20.02,425),(20.02,XH1-1),(21,XH1+.1),(21,490),(0,490)],72)); m=[tf(box(1.2,9,8,at=(75,0,WP_),a='cch') ,Xf(X15)@Rz(a)) for a in(0,)]      # риска ВМТ на ободе
    return Part(diff(s,m),'cast_iron',proxy=None)
F.add(23,crankpulley(),RC,ex=(150,0,0))
rc=lambda x: 19.0-(x-425)*.17                                      # образующая зажимных колец
F.add(25,Part(rv([(16.02,425.05),(rc(425.05)-.03,425.05),(rc(433.4)-.03,433.4),(16.02,433.4)],64),'spring'),ex=(235,0,0)); F.add(26,Part(rv([(rc(426.2)+.03,426.2),(20.0,426.2),(20.0,434.6),(rc(434.6)+.03,434.6)],64),'spring'),ex=(262,0,0))
F.add(27,Part(rv([(16.3,434.7),(19.3,434.7),(19.9,435.3),(19.9,475.4),(19.3,476),(10.6,476),(10.6,440),(16.3,440)],64),'steel'),ex=(300,0,0))
F.add(28,fast.bolt(20,70,1.5,b=46,head_='hexflange',S=30,k=15,mat='steel_dark'),Xf(476.05),ex=(395,0,0))
# ═════════ маховик ═════════
XW=-385.0; XPAD=-393.0; XFL=-357.0; M_FW=(3.0,142,20.0)           # рабочая плоскость, площадки кожуха, дно выемки под болты; венец m, z, ширина
FP=lambda n: port(21,n,ENGINE)
BLT=FP('диск нажимной болты'); PINS=[t[:3,3] for t in FP('диск нажимной штифты')]; HB=[(XFL,*(RB*uz(a)[1:])) for a in AF]
def flywheel():
    """маховик: диск с рабочей плоскостью Ø346, выемка со ступицей под 7 болтов, прерывистые площадки обода, облегчающая выточка спереди; отдельно — зубчатый венец"""
    s=rv([(20,-326.4),(25.4,-326.4),(25.95,-327),(25.95,XF-.05),(66,XF-.05),(68,-335.5),(69,-341),(163,-341),(167,-336),(205.5,-335),(206.5,-336),(206.5,-354),(208.5,-354),(208.5,-357),(203.5,-366),(203.5,-380),(202.5,-381),(180,-381),(178.5,-379.5),(177,-379.5),(175.5,XW+1),(174.5,XW),(107.6,XW),(106.6,XW+1),(106.6,XFL),(26.02,XFL),(26.02,-337.4),(20,-337.4)][::-1],160)
    A=lambda p: math.degrees(math.atan2(p[2],p[1])); ab=[A(t[:3,3]) for t in BLT]; ap=[A(p) for p in PINS]; sec=[]
    for k in range(3): m=ab[3*k+1]; sec+=[(m-20.5,m+20.5)]
    for a in ap: sec+=[(a-5.2,a+5.2)]
    for a0,a1 in sec:
        a=np.radians(np.linspace(a0,a1,24)); o=[(202.5*math.cos(t),202.5*math.sin(t)) for t in a]+[(178.5*math.cos(t),178.5*math.sin(t)) for t in a[::-1]]; s=s+tf(bevel(poly2(o),12.6,c=0,cb=.8),Xf(XPAD))
    cut=[tf(cyl(9.35,45,-44,n=20),t) for t in[Xb(XPAD,*b[1:3,3]) for b in BLT]]+[tf(cyl(10.6,1.0,-.9,n=16),Xb(XPAD,*b[1:3,3])) for b in BLT]+[tf(cyl(14,22.5,-22,n=24),Xb(XPAD,*p[1:])) for p in PINS]+[tf(cyl(6,60,-50,n=12),Xb(XPAD,*p[1:])) for p in PINS]
    cut+=[tf(cyl(12.0 if k==0 else 14.5,60,-50,n=24),Xb(XFL,*p[1:])) for k,p in enumerate(HB)]+[tf(cyl(12,18,-17,n=20),Xf(-334,*(150*uz(a)[1:]))) for a in(-90,)]+[tf(cyl(9,14,-10,n=16),Xb(XPAD+8,*(191*uz(a)[1:]))) for a in(ab[1]+31,ab[4]+31,ab[7]+31)]
    m,z,b=M_FW; g=gear(m,z,b,bore=413,lead=3,nf=2); return asm(('Маховик',diff(s,cut),'cast_iron'),('Венец зубчатый',tf(g.bodies[0][0],Xb(-333.9)),'steel',(90,0,0)),proxy=union(s-union(cut),cx(m*z,-353.9,-333.9,n=96)-cx(413.2,-360,-330,n=160)),kind='flywheel')
FW=flywheel(); print('маховик',FW.tris(),f'{time.time()-F.t0:.1f} с')
F.add(49,FW,ex=(-250,0,0))
W48=fast.washer(di=14.4,do=25,t=2.5,mat='steel_dark',c=.5); B14=fast.bolt(14,45,1.5,b=30,S=19,k=9,mat='steel_dark')
for k,p in enumerate(HB):
    if k==0: F.add(10,fast.pin(12,40,c=1.2),Xb(-316.5,*p[1:]),ex=(-400,0,0)); continue
    T=Xb(*p); F.add(51,W48,T,ex=(-430,0,0)); F.add(52,B14,T@Tr(0,0,2.5),ex=(-490,0,0))
F.add(9,brg('180205'),Xb(-337.5),ex=(-560,0,0))
D50=Part(rev([(0,-21.5),(6,-21.5),(7.0,-20.3),(7.0,-.6),(5.98,.2),(5.98,9.2),(5,10.4),(0,10.4)],32),'steel_bright')
F.add(50,D50,[Xb(XPAD,*p[1:]) for p in PINS],ex=(-420,0,0))
F.bolt_up(BLT,4.4,top=[(56,fast.spring_washer(10,'OT')),55],ex=(-560,0,0))
def rearslinger():
    """задний маслоотражатель: штампованное кольцо с окнами по кругу"""
    s=rev_sheet([(50.05,.8),(70.5,.8),(72,5.5)],1.4,2.2,96); return Part(diff(s,[tf(box(9.5,8.5,9,at=(61.5,0,-3),a='ccl'),Rz(360*k/18)) for k in range(18)]),'steel')
F.add(48,rearslinger(),Xb(-294.05),ex=(-110,0,0))
# ═════════ строки «в сборе» ═════════
F.skip(1,'ASM',of=[39,40,41,36,37,38,42,43,17]); F.skip(2,'ASM',of=[20,30,19,46,11,18]); F.skip([3,4],'ASM',of=[20,34,35,32,14,13,33,45]); F.skip(5,'ASM',of=[42,43,17,44,16,15]); F.skip(6,'ASM',of=[49,50]); F.skip(7,'ASM',of=[44,16]); F.skip(8,'ASM',of=18)
# ═════════ порты ═════════
F.port('шкив коленвала',[Xf(g) for g in GROOVE[:2]],'середины двух ручьёв 11×10 шкива Ø150 (+Z вперёд)',D=150.0)
F.port('маховик',Xb(XW),'рабочая плоскость маховика под накладку ведомого диска, +Z назад; Ø213…349, выемка Ø213 до x=−357',D=346.0)
F.port('маховик болты кожуха',[Xb(XPAD,*t[1:3,3]) for t in BLT],'9 резьбовых М10 в приподнятых площадках обода (x=−393), +Z назад',d=10.0,P=1.5,h=44.0)
F.port('маховик штифты кожуха',[Xb(XPAD,*p[1:]) for p in PINS],'3 установочных штифта Ø12, выступают на 10 мм',d=12.0,h=10.0)
F.port('венец маховика',Xb(-333.9),'зубчатый венец: m=3, z=142, x −333,9…−353,9; Ø432; до оси стартера 228,8 — шестерня стартера m=3, z=10',m=3.0,z=142,b=20.0,D=432.0)
F.port('шестерня коленвала',Xf(X13)@Rz(PHK),'m=3, z=18, наклон 19,76° левый, x 318…348; +X рамки — ось зуба №0 в плоскости x=318',m=3.0,z=18,b=30.0,helix=-BET,phase=PHK)
F.port('шестерня маслонасоса на коленвале',Xf(X14)@Rz(PH14),'m=3, z=30, наклон 19,76° левый, x 351…371',m=3.0,z=30,b=20.0,helix=-BET,phase=PH14)
F.port('поршни',[Tr(c,0,zq+ZC) for c,_,_,zq in KIN],'центр днища поршня при повороте коленвала на 40° после ВМТ цилиндров 1 и 4',D=110.0)
F.port('подшипник первичного вала',Xb(-337.5),'передний торец подшипника 180205 (25×52×15) в маховике, +Z назад',D=52.0,d=25.0,B=15.0)
F.port('угол коленвала',RC,'оси вала: +Z рамки — направление шатунной шейки цилиндров 1 и 4',deg=TH)
F.view=dict(dir='135,17',ex=1.0)
F.notes+=['Рис. 4: коленвал показан на 40° после ВМТ цилиндров 1 и 4; положение поршней — точный расчёт (R=62,5, L=230)','Рис. 4: диаметры носка 38/32, болты маховика М14×1,5×45, болты противовесов М14×75, шатунные болты М14×1,5×66, венец m=3 z=142 приняты по пропорциям чертежа и свободному месту в картере','Рис. 4: при прокрутке на 360° через 7,5° щёки, противовесы и шатуны не задевают блок, крышки коренных опор, поддон и маслонасос; наименьшие зазоры — 0,5 мм у щёк и опор по оси вала, 1,3 мм у шатуна и гильзы','Рис. 4: зубчатый венец маховика — отдельная часть (напрессован)','Рис. 4: болты кожуха М10×45 (строка 55) и шайбы стоят, хотя сами диски 44 и 45 построены на рис. 21']
F.save()
