"""Рис. 75 — багажные полки салона: слева три полки (задняя и две средние), справа две средние; девять литых рамок под потолком, продольные профили ПА-186 с облицовкой.
Поперечное сечение строится для левого борта в координатах (Y, Z) машины; правая сторона — поворот на 180° вокруг вертикали."""
import sys,os; sys.path.insert(0,os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from registry import *; from layout import *; from sheet import *; import sheet as SH
if not ports(74): import subprocess; subprocess.run([sys.executable,'-X','utf8',os.path.join(HERE,'figs','fig74.py')],check=True)      # посадочные места берутся из рис. 74
F=Fig(75); A=np.array; AL,PT='alu_cast','panel_int'
# ════════ развёртка сечения крыши (как в fig74) ════════
_k=int(np.argmax(CONTOUR[:,1]>=2560)); _C=CONTOUR[_k:]; _H=np.vstack([[0.,_C[-1,1]],_C[::-1]]); _H=_H[np.r_[True,np.linalg.norm(np.diff(_H,axis=0),axis=1)>1e-6]]; _S=np.r_[0,np.cumsum(np.linalg.norm(np.diff(_H,axis=0),axis=1))]
SN=A([0,106,212,319,431,532,590,643,693,743,803,863,917,970,1014,1042,1064,1086,1108,1132,1156,1177.6,1205,1235.]); _P=np.stack([np.interp(SN,_S,_H[:,k]) for k in(0,1)],1)
def _q(s): s=A(s,float); return np.stack([np.sign(s)*np.interp(np.abs(s),_S,_H[:,0]),np.interp(np.abs(s),_S,_H[:,1])],-1)
_t=_q(SN+14)-_q(SN-14); _N=np.stack([-_t[:,1],_t[:,0]],1); _N/=np.linalg.norm(_N,axis=1,keepdims=True)
def M3(x,s,h):
    x,s,h=np.broadcast_arrays(A(x,float),A(s,float),A(h,float)); a=np.abs(s); g=np.where(s<0,-1.,1.); return np.stack([x,g*(np.interp(a,SN,_P[:,0])+h*np.interp(a,SN,_N[:,0])),np.interp(a,SN,_P[:,1])+h*np.interp(a,SN,_N[:,1])],-1)
LV=np.r_[-SN[:0:-1],SN]
def W(b): return SH._warp(b,np.eye(4),[(1,LV)],lambda V: M3(V[:,0],V[:,1],V[:,2]))
def sY(y): return float(np.interp(abs(y),_H[:,0],_S))*(1 if y>=0 else -1)
def RF(x,s,h=0.0,dn=False):
    p=M3(x,s,h); a=abs(s); g=-1. if s<0 else 1.; n=A([0,g*np.interp(a,SN,_N[:,0]),np.interp(a,SN,_N[:,1])]); return frame(p,-n if dn else n,(1,0,0))
flip=Rz(180); HL=-(LINING_OFF+LINING_T)                                     # лицо обшивки потолка
def bX(c,x0,x1): return ext(c,x1-x0).transform(A([[0,0,1,x0],[1,0,0,0],[0,1,0,0]],float))      # сечение (Y,Z) вдоль X
h2=lambda *c: CrossSection.batch_hull(list(c)); ay=lambda b,x,y,z: tf(b,frame((x,y,z),(0,1,0),(1,0,0)))      # тело вдоль +Z → вдоль +Y
def cx(d,x0,x1,y,z,n=None): return tf(cyl(d,x1-x0,n=n),frame((x0,y,z),(1,0,0)))      # цилиндр вдоль X
# ════════ места рамок — порт «багажник» рис. 74 ════════
_T=port(74,'багажник'); FX_=[(float(_T[2*i][0,3]),1 if _T[2*i][1,3]>0 else -1) for i in range(9)]; S1,S2=sY(705),sY(950)
LX=sorted(x for x,q in FX_ if q>0); RX=sorted(x for x,q in FX_ if q<0)          # слева: зад, стык задняя|средняя, пара у дуги, перед; справа: зад, пара, перед
SD=lambda q: np.eye(4) if q>0 else flip
def at(x,q): return Tr(x,0,0)@SD(q)                                          # деталь левой стороны с серединой x=0 → на место
# ════════ сечение ════════
YA,YW,Z0=626.0,1034.0,2452.0; ZA,ZW=Z0+14,2566.0                            # привалочные плоскости продольных профилей, низ рамки; низ профилей у прохода и у окна
RW=34.0; RD=14.0; TW=4.0; GAP=28.0                                          # рамка: ширина, глубина сечения, стенка; от потолка до опоры головки болта М6×40
top_=[tuple(M3(0,s,HL-GAP+TW)[1:]) for s in(985,930,900,850,800,765,705)]; TLc=tuple(M3(0,662,HL-GAP+TW)[1:])
OUT=fillet2([(YA,Z0),(944,Z0),(YW,2520),(YW,2644)]+top_+[TLc,(YA,2524)],[22,105,70,38,60]+[0]*6+[24,90]); O=CrossSection([SH._ccw(OUT)],FillRule.NonZero); IN=lambda d: O.offset(-d,JoinType.Round,2,28)
O2=O-((O-IN(5.0))^CrossSection.batch_boolean([rect2(840-712,40,0,(776,Z0)),rect2(200,2556-Z0+20,0,(1007,(2556+Z0-20)/2))],OpType.Add)); O2=O2.offset(-1.2,JoinType.Round,2,12).offset(1.2,JoinType.Round,2,12)      # обод утолщён площадками: у винтов М4 снизу и под профилем у окна (по чертежу)
RING=O2-IN(RD); CAV=O2.offset(-TW,JoinType.Round,2,28)-IN(RD)
BY=(684.0,868.0); ZB1=ZA+38; ZB2=ZW+38                                      # накладка: винты; болты М6×25 к профилям (середина жёлоба)
SWP=[(652.0,Z0+9.0),(966.0,2482.5),(YW-9,2588.0)]                            # крепление боковой стенки: три бобышки М4 на рамке
def rib(y,z,w=3):
    """перемычка поперёк жёлоба обода против точки (y,z)"""
    P=OUT; i=int(np.argmin(np.hypot(*(P-(y,z)).T))); d=P[(i+1)%len(P)]-P[i-1]; a=math.degrees(math.atan2(d[1],d[0]))+90; return CrossSection.square((60,w),True).rotate(a).translate(tuple(P[i]))^CAV
def frame_(kind):
    """литая рамка: замкнутый обод швеллерного сечения полками внутрь, приливы под болты; kind: 3 — концевая (высокие приливы до потолка), 19 — под кронштейн-проставку, 26 — то же, левая, с ушком для жгута"""
    b=bX(RING,-RW/2,RW/2)-bX(O2.offset(-TW,JoinType.Round,2,28)-IN(RD+2),-RW/2+3,RW/2-3); add=[]; cutt=[]
    ribs=[(1031,2662),(1018,2668),(1003,2675),(985,2680),(YW,2632),(650,2748),(YA,2462),(1006,2499),(958,2453)]
    add.append(bX(CrossSection.batch_boolean([rib(*r) for r in ribs],OpType.Add),-RW/2+2,RW/2-2))
    for s,sl in((S1,True),(S2,False)):       # приливы под болты М6×40
        T=RF(0,s,HL,True); z0=-1.2 if kind==3 else 18.8; add.append(tf(ext(rect2(RW,58 if kind==3 else 46,4),GAP-TW+1-z0,z0),T)); h=ext(slot2(13,6.8,90) if sl else circ2(6.8,n=20),60,-5); cutt.append(tf(h,T)); cutt.append(tf(cyl(13.6,9,GAP-.03),T))      # площадка под шайбу и головку
        if kind==3: cutt.append(tf(ext(rect2(RW-8,13,2),GAP-TW-7-z0,z0-1),T@Tr(0,20,0))); cutt.append(tf(ext(rect2(RW-8,13,2),GAP-TW-7-z0,z0-1),T@Tr(0,-20,0)))      # облегчающие карманы
    if kind!=3:
        for s in(S1+58,S2-58): T=RF(0,s,HL,True); add.append(tf(cyl(14,GAP-TW+.5-18.8,18.8,n=20),T)); cutt.append(tf(cyl(6.6,60,-5,n=18),T)); cutt.append(tf(cyl(13.6,9,GAP-.03),T))
    cutt.append(W(box(RW+8,S2-S1+90,12 if kind==3 else 32,at=(0,(S1+S2)/2,HL-(.1 if kind==3 else 20.1)),a='ccl')))      # верх приливов — по кривизне обшивки (проставки), зазор 0,1
    for y in BY: add.append(cyl(14,RD-.02,Z0,n=20).translate((0,y,0))); cutt+=[cyl(4.6,60,Z0-5,n=14).translate((0,y,0)),cyl(10.6,5.01,Z0-.01,n=20).translate((0,y,0))]
    add.append(ay(cyl(14,24,.5,c2=1,n=20),0,YA,ZB1)); cutt.append(ay(union(fast.tap(6,1,27),cyl(5.1,30,n=16)),0,YA-1,ZB1)); cutt.append(ay(cyl(6.7,30,-15,n=18),0,YW,ZB2))
    if kind==3: add+=[cx(10,-RW/2+1,RW/2-1,y,z,16) for y,z in SWP]; cutt+=[cx(3.6,-RW,RW,y,z,12) for y,z in SWP]+[tf(rev([(0,-2.4),(2.5,.1),(0,.1)],12),frame((q*RW/2,y,z),(q,0,0))) for y,z in SWP for q in(1,-1)]      # под М4: отверстие с фаской
    if kind==26: y,z=M3(0,850,HL-GAP-3)[1:]; add.append(bX(circ2(17,(y,z-4),20)^IN(1),-4,4)); cutt.append(cx(9,-10,10,y,z-5,16))
    return Part(diff(union(b,add),cutt),AL)
f3,f19,f26=frame_(3),frame_(19),frame_(26)
ENDS=[(LX[0],1,-1),(LX[-1],1,1),(RX[0],-1,-1),(RX[-1],-1,1)]; MIDS=[(LX[1],1),(LX[2],1),(LX[3],1),(RX[1],-1),(RX[2],-1)]       # концевые (x, борт, наружу по X) и промежуточные
E=lambda q,x=0,y=0,z=0: (x,q*y,z+(0 if q>0 else -1500))                     # правый борт на разнесённом виде опущен, чтобы не закрывал левый
F.add(6,f3,[at(x,q) for x,q,d in ENDS],ex=[E(q) for x,q,d in ENDS]); F.add(25,f19,[at(x,q) for x,q in MIDS if x!=LX[3] or q<0],ex=[E(q) for x,q in MIDS if x!=LX[3] or q<0]); F.add(26,f26,at(LX[3],1),ex=E(1))
# ════════ кронштейны-проставки между потолком и рамкой ════════
def spacer(front):
    """корытце по кривизне потолка: полка под рамку, продольная и торцевые стенки до обшивки, окно посередине; у переднего — приварные гайки М6"""
    s0,s1=S1-38,S2+36; h=HL-.12; b=union(box(44,s1-s0,2,at=(0,(s0+s1)/2,HL-20.0),a='ccl'),box(2,s1-s0,19.9,at=(22,(s0+s1)/2,HL-20),a='hcl'),[box(44,2,19.9,at=(0,s,HL-20),a='c'+k+'l') for s,k in((s0,'l'),(s1,'h'))],[ext(poly2([(-22,0),(-10,0),(-22,12)] if q>0 else [(-22,0),(-10,0),(-22,-12)]),2,HL-20+18-.1).translate((0,s0+2 if q>0 else s1-2,0)) for q in(1,-1)])
    b=diff(b,[cyl(6.8,40,h-35,n=16).translate((0,s,0)) for s in(S1,S2)],cyl(30,40,h-35).translate((-1,(S1+S2)/2,0)),[cyl(6.8,40,h-35,n=16).translate((0,s,0)) for s in(S1+58,S2-58)] if front else None)
    b=b.mirror((1,0,0))      # продольная стенка — с дальней от полки стороны (назад), открытая сторона вперёд, как на чертеже
    return asm(('Корпус кронштейна',W(b),'zinc_white'),('Гайка приварная М6',[tf(hexp(10,5,both=True)-cyl(5.2,20,-5,n=12),RF(0,s,HL-17.98)) for s in(S1+58,S2-58)],'zinc',(0,0,45))) if front else Part(W(b),'zinc_white')
spL,spF=spacer(False),spacer(True); spR=spL.mirror('y')
F.add(1,spF,Tr(LX[3],0,0),ex=E(1,0,0,330)); F.add(3,spL,[Tr(x,0,0) for x in LX[1:3]],ex=E(1,0,0,330)); F.add(2,spR,[Tr(x,0,0) for x in RX[1:3]],ex=E(-1,0,0,330))
F.bolt_up([at(LX[3],1)@RF(0,s,HL-GAP,True) for s in(S1+58,S2-58)],0,top=[8,9],ex=E(1,0,0,-70),gap=.8)
for x,q in FX_: F.bolt_up([at(x,q)@RF(0,s,HL-GAP,True) for s in(S1,S2)],0,top=[8,7],ex=E(q,0,0,-30),gap=.8)
# ════════ продольные профили ПА-186 и облицовка ППР-061 ════════
PRF=[(0,0),(0,54),(-16,54),(-16,47),(-14,47),(-14,52),(-2.5,52),(-2.5,24),(-14,24),(-14,29),(-16,29),(-16,22),(-10,22),(-9,20.8),(-8,22),(-2.5,22),(-2.5,0)]
CA=poly2([(YA+u,ZA+v) for u,v in PRF]); CWL=poly2([(YW-u,ZW+v) for u,v in PRF])
SPAN=[(LX[0],LX[1],'r'),(LX[1],LX[2],'m'),(LX[3],LX[4],'m')]; SPANR=[(RX[0],RX[1],'m'),(RX[2],RX[3],'m')]
LMID=min(b-a for a,b,k in SPAN+SPANR if k=='m')-6.0; LRE=LX[1]-LX[0]-6.0     # длины полок: средняя (одинаковая), задняя
BM,BR=[-480.,-240.,0.,240.,480.],[-330.,-110.,110.,330.]                     # болты М6×20 вдоль полки
SHV=[((a+b)/2,1,k) for a,b,k in SPAN]+[((a+b)/2,-1,k) for a,b,k in SPANR]
def pos(q): return [c+q*b for c,qq,k in SHV if qq==q for b in(BM if k=='m' else BR)]
def prof(x0,x1,q,wall):
    """профиль с отверстиями под болты полок и рамок; у окна — заклёпочные гайки М6 под болты рамок. Координаты левой стороны, x=0 — задний конец"""
    c=CWL if wall else CA; y=YW if wall else YA; zf,zh=(ZW+11,ZB2) if wall else (ZA+11,ZB1); L=x1-x0; g=(lambda X: X-x0) if q>0 else (lambda X: x1-X)
    b=bX(c,0,L); X6=[g(X) for X in pos(q) if x0<X<x1]; XF_=[g(X) for X,qq in FX_ if qq==q and x0<X<x1]; b=diff(b,[ay(cyl(6.7,30,-15,n=16),X,y,zf) for X in X6],[ay(cyl(9.1 if wall else 6.7,30,-15,n=18),X,y,zh) for X in XF_]); R=[]
    if wall:
        for X in XF_: R.append(ay(diff(union(cyl(9,11,.1,n=18),cyl(13,1.2,2.55,n=18)),union(fast.tap(6,1,7).translate((0,0,5)),cyl(5.2,20,-5,n=14))),X,y,zh))
        P30=[g(X-d*65) for X,qq,d in ENDS if qq==q and x0<X-d*65<x1]; b=diff(b,[cyl(6.7,20,ZW+44,n=16).translate((X,YW+9,0)) for X in P30],[box(17,4,8,at=(X,YW+15.5,ZW+44),a='ccl') for X in P30])
    return asm(('Профиль',b,'alu'),('Гайка заклёпочная М6',R,'zinc',(0,50,0))) if R else Part(b,'alu')
def put(row,x0,x1,q,wall,ex): F.add(row,prof(x0,x1,q,wall),Tr(x0,0,0) if q>0 else Tr(x1,0,0)@flip,ex=ex)
e_=RW/2; EA,EW=(0,-210,-70),(0,250,150)
for wall,ex in((False,EA),(True,EW)):
    put(19,LX[0]-e_,LX[2]+e_,1,wall,E(1,*ex)); put(20,LX[3]-e_,LX[4]+e_,1,wall,E(1,*ex)); put(21,RX[0]-e_,RX[3]+e_,-1,wall,E(-1,*ex))
COV=poly2([(-16.1,21.6),(-18.6,23),(-20,30),(-20,46),(-18.6,53),(-16.1,54.4),(-16.1,47.2),(-17.4,46.9),(-18.2,44),(-18.2,32),(-17.4,29.1),(-16.1,28.8)],.5)
for q in(1,-1): leg=[(-18.3,38+q*8.85),(-13.8,38+q*8.85),(-13.8,38+q*10.4),(-12.4,38+q*10),(-11.6,38+q*7.6),(-18.3,38+q*7.6)]; COV=COV+poly2(leg)
COV=COV.translate((YA,ZA)); cL,cR=[Part(bX(COV,0,L),'plastic_black') for L in(LX[4]-LX[0]+RW,RX[3]-RX[0]+RW)]
F.add(23,cL,Tr(LX[0]-e_,0,0),ex=E(1,0,-420,-140)); F.add(24,cR,Tr(RX[3]+e_,0,0)@flip,ex=E(-1,0,-420,-140))
for x,q in FX_:
    F.bolt_up([at(x,q)@frame((0,YA-2.5,ZB1),(0,-1,0))],0,top=[8,9],ex=E(q,0,-290,-95),gap=.7); F.bolt_up([at(x,q)@frame((0,YW-TW,ZB2),(0,-1,0))],0,top=[8,9],ex=E(q,0,-20,0),gap=.5)
# ════════ полки ════════
PATH=[(YA+.05,2490),(YA+.05,ZA+.1),(929,ZA+.1),(YW-.05,2540),(YW-.05,ZW+22)]; RAD=[0,5,100,60,0]; TS=1.2; _X,_Q,_M,_a,_b=SH._curve(PATH,RAD); LT=float(_X[-1])
def tq(y=None,z=None):
    """длина по развёртке полки до точки с данным Y (дно) или Z (стенка у окна)"""
    i=np.arange(len(_X)); P=_Q; return float(np.interp(y,P[2:,0],_X[2:])) if y is not None else float(np.interp(z,P[-6:,1],_X[-6:]))
def shelf(L,groups,bolts):
    """полка: развёртка с парными зигами, отбортовками к профилям, угловыми вырезами под рамки → гибка вдоль сечения; y развёртки — вдоль машины"""
    cs=poly2([(0,-L/2),(LT,-L/2),(LT,L/2),(0,L/2)]); nt=[rect2(tq(y=YA+17)*2,42,0,(0,q*L/2)) for q in(1,-1)]+[rect2(2*(LT-tq(y=982)),42,0,(LT,q*L/2)) for q in(1,-1)]; b=ext(cs-CrossSection.batch_boolean(nt,OpType.Add),TS); t0,t1=tq(y=YA+34),tq(z=2562); zz=[]
    for g in groups:
        for d in(-15.5,15.5):
            c=CrossSection.square((t1-t0-14,.02),True).offset(7,JoinType.Round,2,12).translate(((t0+t1)/2,g+d)); zz.append((c,SH._lift([(c.offset(.3,JoinType.Round,2,12),0),(c,0),(c.offset(-4.2,JoinType.Round,2,12),4.6)],TS)))
    b=union(diff(b,[ext(c,3,-1) for c,_ in zz]),[z for _,z in zz]); b=diff(b,[cyl(6.7,9,-4,n=16).translate((t,v,0)) for v in bolts for t in(13.0,LT-11.0)]); return Part(tf(SH.wrap(b,PATH,RAD,0),Rz(90)),PT)
sM=shelf(LMID,[(i-4)*(LMID-150)/8 for i in range(9)],BM); sR=shelf(LRE,[(i-2.5)*(LRE-150)/5 for i in range(6)],BR)
F.add(18,sM,[at(c,q) for c,q,k in SHV if k=='m'],ex=[E(q) for c,q,k in SHV if k=='m']); F.add(22,sR,[at(c,q) for c,q,k in SHV if k=='r'],ex=E(1))
for c,q,k in SHV:
    B=BM if k=='m' else BR; F.bolt_up([at(c,q)@frame((v,YA+.05+TS,ZA+11),(0,1,0)) for v in B],TS+.05+2.5,top=[16,17],bottom=[16,15],ex=E(q,0,-10,0),gap=1.6); F.bolt_up([at(c,q)@frame((v,YW-.05-TS,ZW+11),(0,-1,0)) for v in B],TS+.05+2.5,top=[16,17],bottom=[16,15],ex=E(q,0,20,10),gap=1.6)
# ════════ накладки с гайками специальными ════════
ZN=ZA+.1+TS+.05
def nakl():
    """накладка: полоса на концах полок, по краям рифлёные валики, две пары отверстий"""
    y0,y1=650.0,896.0; b=ext(poly2([(-16.5,y0),(16.5,y0),(16.5,y1),(-16.5,y1)],5),2.5); b=union(b,[tf(cyl(4,y1-y0-14,n=10),frame((x,y0+7,2.3),(0,1,0))) for x in(-14,-10.5,10.5,14)]); return Part(diff(b,[cyl(6.3,9,-3,n=18).translate((0,y,0)) for y in BY],[cyl(5.2,9,-3,n=14).translate((0,y,0)) for y in(BY[0]+26,BY[1]-26)]),'alu')
nk=nakl(); F.add(11,nk,[at(x,q)@Tr(0,0,ZN) for x,q in FX_],ex=[E(q,0,0,60) for x,q in FX_])
def snut():
    """гайка специальная: рифлёная круглая головка со шлицем, поясок в отверстие накладки, резьба М4"""
    g=ext(ngon2(4,1.6),9,-1); s=rev([(0,-2.3),(3.05,-2.3),(3.05,0),(8,0),(8,4.6),(6.6,7),(3,8.2),(0,8.4)],24); s=diff(s,[tf(g,Tr(8.25*math.cos(a),8.25*math.sin(a),0)@Rz(math.degrees(a)+45)) for a in np.linspace(0,2*pi,16,endpoint=False)],box(20,1.8,3,at=(0,0,6.4),a='ccl')); return Part(diff(s,fast.tap(4,.7,8.3).translate((0,0,-3))),'zinc')
sn=snut(); F.add(10,sn,[at(x,q)@Tr(0,y,ZN+2.5) for x,q in FX_ for y in BY],ex=[E(q,0,0,130) for x,q in FX_ for y in BY])
for x,q in FX_: F.bolt_up([at(x,q)@Tr(0,y,Z0+5)@Rx(180) for y in BY],0,top=[12,13],ex=E(q,0,0,-40),gap=1.3)
# ════════ боковые стенки концевых рамок ════════
def side_wall():
    """щека: низ и край у окна — по рамке, верх срезан наклонно; выдавленная площадка по контуру; наружу +x, начало — плоскость прилегания"""
    c=IN(2)^poly2([(560,2400),(1100,2400),(1100,2657),(YA,2516),(560,2496)]); c=c.offset(-9,JoinType.Miter,3).offset(9,JoinType.Round,2,20); k=c.offset(-27,JoinType.Round,2,20); s=SH._lift([(c,0),(k,0),(k.offset(-4,JoinType.Round,2,20),4)],1.2); s=diff(s,[cyl(4.7,9,-3,n=14).translate((y,z,0)) for y,z in SWP]); return Part(s.transform(A([[0,0,1,0],[1,0,0,0],[0,1,0,0]],float)),PT)
wA=side_wall(); wB=wA.mirror('x'); XO=RW/2+.05
for row,part,L in((4,wB,[(LX[0],1),(RX[-1],-1)]),(5,wA,[(LX[-1],1),(RX[0],-1)])):
    sg=1 if part is wA else -1; F.add(row,part,[at(x,q)@Tr(sg*XO,0,0) for x,q in L],ex=[tuple(A(E(q))+(sg*q*330,0,0)) for x,q in L])
    for x,q in L:
        P=[at(x,q)@frame((sg*(XO+1.2),y,z),(sg,0,0),(0,1,0)) for y,z in SWP]; ex=A(E(q))+(sg*q*420,0,0); F.bolt_up(P[:2],0,top=[14],ex=ex); F.bolt_up(P[2:],0,top=[12,14],ex=ex)
# ════════ концевые кронштейны: профиль 30, пластина 29 за поясом крыши ════════
_B=port(74,'багажник пояс'); ZT=ZW+54; qb=[tuple(M3(0,s,-59.3)[1:]) for s in(1141,1132,1108.5)]      # полка кронштейна лежит на гранях пояса крыши
BR30=strip2([(YW+1,ZT+1.05),(YW+28,ZT+1.05)]+qb,2.0,2.5)
b30=Part(diff(bX(BR30,-32,32),cyl(6.7,30,ZT-10,n=16).translate((0,YW+9,0)),[tf(cyl(4.8,20,-10,n=14),inv(at((_B[0][0,3]+_B[1][0,3])/2,1))@t) for t in _B[:2]]),'zinc_white')
pl29=Part(fast.tapped(ext(rect2(46,15,2),4,-5.35),[(-14,0,-1.3),(14,0,-1.3)],4,.7,9),'zinc')
for i,(x,q,d) in enumerate(ENDS):
    P=_B[2*i:2*i+2]; xc=float(P[0][0,3]+P[1][0,3])/2; T=at(xc,q); C=P[0].copy(); C[:3,3]=(P[0][:3,3]+P[1][:3,3])/2; F.add(30,b30,T,ex=E(q,0,250,240)); F.add(29,pl29,C,ex=E(q,0,330,330)); F.bolt_up([p@Tr(0,0,2.15) for p in P],0,top=[31],ex=E(q,0,150,150)); F.bolt_up([T@Tr(0,YW+9,ZT+2.05)],4.05,top=[16,17],bottom=[16,15],ex=E(q,0,250,240),gap=1.2)
F.skip([27,28],'ALT',of=[19,20,21],note='по сноске каталога — для другого варианта установки')
F.notes+=['Рамки и концевые кронштейны подогнаны под новую крышу: верх приливов вырезан по кривизне обшивки, под шайбами болтов М6×40 — ровные площадки.',
'Полки показаны как заказная комплектация (сноска *). Слева три полки (задняя + две средние), справа две средние: 4 средних + 1 задняя.',
'Рамок девять при пяти полках: стык «задняя — средняя» слева общий (как на чертеже), на двух остальных стыках у каждой полки своя рамка; там же разрезан левый профиль (длинный и передний короткий).',
'Короткие рамки поз. 19 (4) и левая (1) ставятся через кронштейны-проставки (1 передний, 2 правых, 2 левых), концевые поз. 3 — приливами прямо к потолку; пакет болта М6×40 одинаковый.',
'Раскладка болтов М6×20 (52): по 5+5 на среднюю полку, 4+4 на заднюю, 4 — концевые кронштейны (профиль 3205-5707050 с пластиной 3205-6403044 и двумя винтами М4×12 к поясу крыши).',
'Болты М6×25 (20): по одному к профилю у прохода и у окна на рамку, два — передний кронштейн. Шайбы 4 (22): 18 под винты М4×18, 4 — по одной на боковую стенку.',
'Размеры сечения рамки 408×293 мм и полки сняты с чертежа относительно длины полки; рамка литая, обод 34×14 мм; низ полок Z=2466.']
F.port('рамки багажника',[at(x,q)@frame((0,YA,ZB1),(0,-1,0),(1,0,0)) for x,q in FX_],'рамки багажных полок у прохода: ось болта М6 к профилю, +Z в проход')
F.view=[dict(dir='-45,35.26',ex=1.0),dict(dir='-60,28',ex=1.0,crop=(.66,.02,1,.68),zoom='75.026,75.001*1.35')]      # второй вид — рамка с кронштейном крупно
F.save()
