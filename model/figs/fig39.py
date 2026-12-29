"""Рис. 39 — рулевое управление с гидроусилителем и трубопроводами: шланги, поворотные штуцеры, сошка, кожухи колонки, кронштейн колонки. Оси рисунка — оси машины."""
import sys,os; sys.path.insert(0,__import__('os').path.dirname(__import__('os').path.dirname(__import__('os').path.abspath(__file__))))
from registry import *; from rot import *; import sdf,hyd; from hyd import *; from layout import *
F=Fig(39); F.dups(); P1=lambda n,k: port(n,k,F.base)[0]
C=P1(37,'шарнир'); U=C[:3,2]; TW=float((inv(C)@P1(37,'ступица руля'))[2,3]); w_=lambda *v: C[:3,:3]@np.array(v,float)      # C — колонка: +Z к водителю, +X вперёд-вверх, +Y влево
# ═════════ гидравлика: поворотные штуцеры ═════════
CX_,CY_=1128.0,510.0; ZP=879.6; ZR=ZP+46.0      # хомут 16 на верхней полке левого лонжерона: ось лонжерона, высоты нагнетательного и сливного шлангов
DN=20.0; DI=11.0; HE,TR_=24.0,2.0                                      # нагнетательный шланг; высота ушка и толщина кольца
eye=banjo(18,DI,h=HE,kind='thread',M2=20,P2=1.5); eb=banjo_bolt(18,1.5,L=43,h=HE,t=TR_); rg=Part(rev([(9.5,.02),(12.2,.02),(12.2,TR_-.02),(9.5,TR_-.02)]),'rubber',h=TR_)
EP=eye.info['ports'][0]
def banjo_at(T,to,ex,own=True):
    """штуцер на бобышке T (z наружу), отвод — как можно ближе к направлению to; возвращает рамку стыка шланга"""
    n=T[:3,2]; d=unit(np.asarray(to,float)-n*(n@np.asarray(to,float))); B=frame(T[:3,3],n,d); n=n*1.0; ex=np.asarray(ex,float)
    F.add(9,eye,B@Tr(0,0,TR_),ex=ex+n*(48 if own else 0))
    if own: F.add(10,rg,[B,B@Tr(0,0,TR_+HE)],ex=[ex+n*25,ex+n*72]); F.add(11,eb,B@Tr(0,0,2*TR_+HE),ex=ex+n*105)
    return B@Tr(0,0,TR_)@EP
def trass(T0,k0,V,k1,T1,r,lead=(0,0)):
    """трасса с явными углами: k0, k1 — от торцов стыка до первого и последнего угла вдоль оси штуцера"""
    return fillet([T0[:3,3],T0[:3,3]+T0[:3,2]*k0,*[np.array(v,float) for v in V],T1[:3,3]+T1[:3,2]*k1,T1[:3,3]],r,lead)
def soft(T0,V,T1,lead=60,lead1=None,rmin=56.):
    """плавная трасса без изломов: прямые участки у наконечников, между ними кубический сплайн через точки V"""
    from scipy.interpolate import CubicSpline
    lead1=lead1 or lead; a,b=T0[:3,3]+T0[:3,2]*lead,T1[:3,3]+T1[:3,2]*lead1; Q=np.vstack([a,*[np.array(v,float) for v in V],b]); u=np.r_[0,np.cumsum(np.linalg.norm(np.diff(Q,axis=0),axis=1))]; c=CubicSpline(u,Q,bc_type=((1,T0[:3,2]),(1,-T1[:3,2])))
    q=c(np.linspace(0,u[-1],int(u[-1]/9))); k0,k1=[max(2,round(l/9)) for l in(lead,lead1)]; P=np.vstack([np.linspace(T0[:3,3],a,k0+1)[:-1],q,np.linspace(b,T1[:3,3],k1+1)[1:]]); n=len(P); Q0=P; D2=np.zeros((n-2,n)); I_n=np.arange(n-2); D2[I_n,I_n]=D2[I_n,I_n+2]=1; D2[I_n,I_n+1]=-2
    near=np.linalg.norm(P-[CX_,CY_,ZP+23],axis=1)<34      # у хомута трасса не сдвигается
    best=(0,P)
    for lam in np.geomspace(.3,3e-6,60):      # упругая нить: чем меньше lam, тем плавнее; берётся первая, у которой радиус не меньше rmin
        W=np.full(n,lam); W[near]=4.; W[:k0+1]=W[n-k1-1:]=1e5; W[near]=np.maximum(W[near],4.); P=np.linalg.solve(D2.T@D2+np.diag(W),W[:,None]*Q0)
        d=np.diff(P,axis=0); L=np.linalg.norm(d,axis=1); t=d/L[:,None]; r=(L[1:]+L[:-1])/2/np.maximum(np.arccos(np.clip((t[1:]*t[:-1]).sum(1),-1,1)),1e-6)
        if np.abs(P-Q0).max()>16 and best[0]: break
        best=max(best,(r.min(),P),key=lambda q:q[0])
        if r.min()>=rmin: break
    P=best[1]
    return P.view(hyd.Route)
def phose(row,T0,k0,V,k1,T1,r=52,ex=(0,0,0)):
    h=hose(trass(T0,k0,V,k1,T1,r,(46,46)) if r else soft(T0,V,T1),DN,DI,ends='nut',M=20,P=1.5); F.add(row,h,ex=ex); return h
pN,pA,pB,pT=[P1(36,k) for k in('нагнетание','цилиндр a','цилиндр b','слив')]
if os.environ.get('GUR_T'): _K=P1(36,'кожух колонки'); pT=_K@Rz(float(os.environ['GUR_T']))@inv(_K)@pT      # проба: повернуть сливную бобышку распределителя вокруг его оси
HA=[(885,702,697),(790,698,688),(690,694,690),(560,674,670),(420,660,648)]; HB=[(945,754,907),(868,756,890),(782,756,815),(705,742,705)]; cA,cB=P1(38,'цилиндр a'),P1(38,'цилиндр b'); Z0=np.zeros(3)      # на чертеже узел показан почти собранным: выносы небольшие
qN=banjo_at(pN,(.08,0,-1),Z0); qA=banjo_at(pA,(-.92,0,-.42),Z0); qB=banjo_at(pB,(-.72,0,.69),Z0); eC=np.array([0,0,0.]); kA=banjo_at(cA,(.98,.2,0),eC,False); kB=banjo_at(cB,(.8,.6,0),eC,False)
CYL=[phose(2,qA,64,HA,60,kA,r=0),phose(22,qB,66,HB,64,kB,r=0)]      # над левой передней консолью и под ней
# нагнетание: распределитель → штуцер 24 → насос
XB,ZB=1102.0,800.0      # трасса сзади вдоль передней балки рамы (рис. 59: полки назад до X=1120); перевал через левый лонжерон с хомутом 16: нагнетательный снизу, сливной над ним
# от механизма: петля вниз перед картером, подъём между ребром картера и передней пластиной лонжерона, за стойкой передка 63.021 — на лонжерон, дальше над кронштейном 59.086 за балку
H21=[(1118,734,630),(1144,694,612),(1147,655,632),(1126,630,697),(1119,614,745),(1111,594,820),(1118,572,862),(1125,544,880),(CX_,CY_+16,ZP),(CX_,CY_,ZP),(CX_,CY_-16,ZP),(1115,435,881),(1104,385,873),(1101,336,845),(XB,290,811)]
u24=multi([dict(dir=(0,1,0),M=20,P=1.5,kind='nose'),dict(dir=(0,-1,0),M=20,P=1.5,kind='nose')],S=24); U24=Tr(XB,170,ZB); F.add(24,u24,U24,ex=(0,0,45)); uf,ur=[port_of(u24,i,U24) for i in(0,1)]
h21=phose(21,qN,0,H21,0,uf,r=0)
pu=P1(40,'насос выход'); h2=phose(2,pu,0,[(622,-396,968),(648,-414,925),(725,-416,856),(840,-415,812),(950,-393,800),(1060,-300,797),(1097,-180,798),(XB,-60,ZB),(XB,40,ZB)],0,ur,r=0)
# слив: распределитель → бачок
DS=26.0; DB=20.0; nT=pT[:3,2]; f17=fitting(22,P1=1.5,barb=19.4,S=24,L2=22); f17.proxy=f17.bodies[0][0]-(cyl(24,30,-30)-cyl(20.3,32,-31))      # для проверок: резьба М22 — по внутреннему диаметру, отверстие в механизме гладкое Ø20,4
s23=Part(rev([(11.2,.02),(14.6,.02),(14.6,1.98),(11.2,1.98)]),'rubber',h=2.0); F.add(23,s23,pT,ex=nT*14); F.add(17,f17,pT@Tr(0,0,2),ex=nT*36)
bT=P1(40,'бачок слив'); bS=P1(40,'бачок всасывание'); pS=P1(40,'насос вход'); T17=port_of(f17,0,pT@Tr(0,0,2)); eD=nT*80
R4=soft(T17@Tr(0,0,.6),[(1141,634,842),(1144,632,868),(1141,610,898),(1133,570,ZR-4),(CX_,CY_+28,ZR),(CX_,CY_-16,ZR),(1120,440,ZR-2),(1100,362,912),(1076,285,866),(1060,218,840)],bT@Tr(0,0,-30),22,50,30.); h4=rad_hose(R4,DB,DB,t=(DS-DB)/2); F.add(4,h4,ex=eD)
S0=frame(pS[:3,3]-pS[:3,2]*8.9,pS[:3,2])
R20=soft(bS@Tr(0,0,-30),[(1071,105,838),(1063,0,772),(1052,-170,756),(1000,-322,758),(900,-402,768),(790,-402,778),(700,-348,788)],S0,60,46,40.); h20=rad_hose(R20,DB,DB,t=(DS-DB)/2); eS=np.zeros(3); F.add(20,h20,ex=eS)
F.add(26,spiral_guard(h20,DS+.6,pitch=9,w=8,t=1.6,kind='strip',s0=75,s1=58,mat='plastic_black'),ex=eS)
ck=clamp_worm(DS); cS=[frame(bS[:3,3]+[0,0,14],(0,0,-1),(0,-1,0)),frame(pS[:3,3]+pS[:3,2]*-2.2,pS[:3,2],(0,-1,0)),frame(bT[:3,3]+[0,0,14],(0,0,-1),(0,1,0))]; F.add(18,ck,cS,ex=[(0,0,-14),(0,0,16),(0,0,-14)])
# нейлоновая стяжка двух шлангов под бачком
def loop2(a,Dh,t,w):
    """замкнутая лента вокруг двух кругов Ø Dh на расстоянии a (вдоль Y), ширина w по Z"""
    c=CrossSection.batch_hull([circ2(Dh,(0,q*a/2)) for q in(1,-1)]); return ext(c.offset(t,JoinType.Round,2,40)-c,w,-w/2)
JoinType=sdf.JoinType if hasattr(sdf,'JoinType') else __import__('manifold3d').JoinType
sb=bS[:3,3]+(bT[:3,3]-bS[:3,3])/2; vb=(bT[:3,3]-bS[:3,3])[:2]; aB=float(np.hypot(*vb)); ty=Part(union(loop2(aB,DS+.1,1.3,4.8),box(7,9,6,at=(DS/2+3.6,4,0),a='ccc'),tf(box(1.2,4.8,18),frame((DS/2+4,1.0,0),(0,-1,.35)))),'plastic_black'); F.add(37,ty,Tr(sb[0],sb[1],bS[2,3]-8)@Rz(math.degrees(math.atan2(vb[1],vb[0]))-90),ex=(0,0,-40))
# ═════════ хомут 16 с уплотнителями 34 ═════════
AX=np.array([0,-1.,0]); K=frame((CX_,CY_,ZP+22),AX,(0,0,1))      # ось Z вдоль шлангов, +X вверх — к сливному, как на чертеже
xo=24.0; xl=22.0; ro=15.0; T_=1.5
def clamp16():
    a=tube(2*ro+2*T_,2*ro,24,-12).translate((xo,0,0)); b=ext((rect2(29,29,5)-rect2(26,26,3.5)),24,-12).translate((-xl,0,0)); n=box(16.4,2*T_+.1,24,at=(.4,0,0),a='ccc')
    s=union(a,b,n)-box(15.6,.3,30,at=(0,0,0),a='ccc'); return Part(s-tf(cyl(6.6,20,-10),frame((0,0,0),(0,1,0))),'zinc')
def seal34(up):
    if up: s=rev([(DS/2+.05,-13.5),(ro+2.4,-13.5),(ro+2.4,-12.1),(ro-.05,-12.1),(ro-.05,12.1),(ro+2.4,12.1),(ro+2.4,13.5),(DS/2+.05,13.5)]); return Part(s-box(30,1,40,at=(15,0,0),a='ccc'),'rubber')
    s=ext(rect2(25.8,25.8,3.4)-circ2(DN+.1),28,-14); return Part(s-box(30,1,40,at=(15,0,0),a='ccc'),'rubber')
ek=np.array([60.,0,0]); K16=clamp16(); F.add(16,K16,K,ex=ek)
F.add(36,seal34(True),K@Tr(xo,0,0),ex=ek+[0,-32,0]); F.add(36,seal34(False),K@Tr(-xl,0,0),ex=ek+[0,-32,0])
BK=K@frame((0,T_+.05,0),(0,1,0),(0,0,1)); nb=BK[:3,2]; w14=F.P(14); F.add(14,w14,BK,ex=ek+nb*25); F.add(13,F.P(13),BK@Tr(0,0,w14.info['h']),ex=ek+nb*48); n15=F.P(15); F.add(15,n15,K@frame((0,-T_-.05,0),(0,-1,0),(0,0,1)),ex=ek-nb*30)
# ═════════ стяжные ленты с пряжками и шплинтами ═════════
def tape():
    r=DN/2+.05; c=(circ2(2*r+2.4)+rect2(3.4,20,0,(0,r+9)))-circ2(2*r)-rect2(1.0,13,0,(0,r+6)); return Part(ext(c,12,-6)+tf(cyl(3.6,12,-6),Tr(0,r+18.6,0))-tf(cyl(3.2,20,-10),frame((0,DN/2+7.5,0),(1,0,0))),'vinyl')
def buckle():
    r=DN/2; o=rect2(8.6,7,1.2,(0,r+7.5))-rect2(4.2,9,0,(0,r+7.5)); s=ext(o,15,-7.5)-box(20,3.2,3.2,at=(0,r+7.5,0),a='ccc'); return Part(s+box(8.6,7,1.2,at=(0,r+7.5,6.9),a='ccc')+box(8.6,7,1.2,at=(0,r+7.5,-6.9),a='ccc')-box(4.2,20,13,at=(0,r+7.5,0),a='ccc'),'zinc')
tp,bk=tape(),buckle(); sp=fast.cotter(2.5,14,hole_l=8.9); sp.proxy=None
for i,(h,s) in enumerate(((h2,path_len(h2.info['path'])-150),(h21,path_len(h21.info['path'])-150))):
    T=at_path(h.info['path'],s); T=frame(T[:3,3],T[:3,2],np.cross((0,0,1),T[:3,2])); e=np.array([0,0,35.])
    if T[2,1]<0: T=T@Rz(180)
    F.add(29,tp,T,ex=e); F.add(30,bk,T,ex=e+[0,0,30]); F.add(31,sp,T@frame((4.4,DN/2+7.5,0),(0,0,1),(-1,0,0)),ex=e+[0,30,30])
# ═════════ сошка ═════════
QS=P1(36,'вал сошки'); hs=ports(36)['вал сошки']; QC=P1(38,'корпус шарнира'); QT=P1(32,'сошка палец')
def pitman():
    o=QS[:3,3]; Ls=hs['hub']; ax=np.array([0,1.,0]); c1=QC[:3,3]; c2=QT[:3,3]; H=o+ax*Ls/2; m1=c1+ax*15.5; m2=c2+ax*18.25
    cy=lambda c,d,h:sdf.scyl(d,h,0,2.5).tf(frame(c,ax)); A=H+[-3,8,-34]
    s=sdf.sunion(cy(o,76,Ls),cy(c1,52,31),cy(c2,56,36.5),sdf.ssweep([H+[-2,4,-20],H+[-14,20,-75],m2+[14,-1,42],m2+[3,0,10]],[(46,30,9),(40,26,8),(38,28,8),(40,32,8)],up=(1,0,0)),sdf.ssweep([H+[-8,4,-26],H+[-34,-3,-46],m1+[22,1,10]],[(36,28,8),(32,26,7),(36,27,8)],up=(.5,0,.8)),k=7)
    s=s.face(frame(o,-ax),D=96).face(frame(o+ax*Ls,ax),D=80).face(frame(c1,-ax),D=62).face(frame(c1+ax*31,ax),D=62).face(frame(c2,-ax),D=66).face(frame(c2+ax*36.5,ax),D=66); m=s.cast(res=2.2)
    con=lambda T,d,k,L: tf(cyl(d+1/k+.06,L+2,-1,d-(L+1)/k+.06),T); D1,D2=hs['D'],hs['D2']; k_=(1-D2/D1)/43; bore=tf(Manifold.extrude(spline2((D1,hs['m'])).scale((1+k_,1+k_)).offset(.06),Ls+2,0,0,((1-k_*(Ls+1))/(1+k_),)*2),QS@Tr(0,0,-1))      # отверстие с коническими шлицами — по шлицам вала рис. 36
    m=diff(m,bore,con(QC,26,8,31),con(QT,28,8,36.5))
    return Part(m,'forged',proxy=diff(m,tf(cyl(D1+1.2,Ls+2,-1,D2+1.2),QS)))
F.add(12,pitman(),ex=(0,95,0))
# ═════════ кожух колонки 7, кольцо 25, винты ═════════
ZF=973.15; TU=57.0; a0=C[:3,3]+U*((ZF-C[2,3])/U[2]); cxx,cyy=float(a0[0]),float(a0[1]); HC=float(C[2,3]); t3=246.0
RC=74.0; tF=float((ZF-C[2,3])/U[2]); flo=box(400,400,600,at=(cxx,cyy,ZF),a='ccl')      # все пояса кожуха соосны колонке, низ срезан по полу
def casing(o):
    """кожух как на чертеже: круглый воротник Ø148, скруглённое плечо, труба Ø114→108, конус к трубе колонки"""
    r=lambda q:q-o; P=[(0,tF-60),(r(RC),tF-60),(r(RC),tF+50),(r(RC-1.6),tF+56),(r(RC-6),tF+61),(r(RC-13),tF+64),(r(57.2),tF+66),(r(56.2),tF+68),(r(54),158),(r(54.8),159),(r(54.8),161.5),(r(53.6),163),(r(32.2),t3),(r(32.2),t3+14),(0,t3+14)]
    return tf(rev(P,96),C)^flo.translate((0,0,-1 if o else 0))
_rf=RC+10; YMT=602.6; ZMT=975.35; BOOT=rect2(117.2,85.2,42.5,(932,574)); fc=CrossSection.batch_hull([circ2(2*_rf,(cxx,cyy)),circ2(44,(cxx-66,cyy+62))])-BOOT; SC=[(cxx+x,cyy+y) for x,y in((-66,62),(75,27),(56,-56),(-70,-37))]      # фланец: круг и один вытянутый угол; справа кромка лежит на коврике 60.030
fl7=union(ext(fc,2.4,ZF),ext(fc^rect2(400,200,0,(cxx,YMT-100)),2.4,ZMT))-casing(1.0); MATR=box(400,200,ZMT-ZF+10,at=(cxx,YMT,ZF-10),a='crl')
bd=casing(0)-casing(1.6)-tf(cyl(61.3,30,t3+1),C); k7=union(bd,fl7)-MATR; k7=diff(k7,*[(cyl(5,20,ZF-5)+cyl(4.4,2.45,ZF+.0,8.9)).translate((x,y,0)) for x,y in SC]); F.add(7,Part(k7,'plastic_black'),ex=U*0)
F.add(25,Part(rev([(28.53,t3+3),(30.55,t3+3),(30.55,t3+14.1),(34.2,t3+14.1),(34.2,t3+16.5),(32.6,t3+19),(28.53,t3+19)]),'rubber'),C,ex=U*28); F.add(35,F.P(35),[Tr(x,y,ZF+2.42) for x,y in SC],ex=(0,0,60))
# ═════════ кронштейн 38, стремянка 32 ═════════
TB=float((inv(C)@port(37,'опора колонки')[1])[2,3]); DB_=TB-470.0; e8=w_(70,0,0)
def bracket40():
    pr=[(30.2,TB+17),(30.2,TB-15.4),(114,TB-15.4),(114,TB+18)]; s=tf(ext(strip2(pr,3,4.5),66,-33),frame((0,0,0),(0,-1,0),(1,0,0)))      # профиль в плоскости X–Z, ширина по Y
    rib=[tf(ext(poly2([(31,TB-15),(31,TB-9.5),(60,TB-9.5),(100,TB-9),(107,TB+4),(113,TB+4),(113,TB-15)],2),2.4,q),frame((0,0,0),(0,-1,0),(1,0,0))) for q in(-33,30.6)]
    back=tf(ext(strip2(pr,3,4.5),76,-38),frame((0,0,0),(0,-1,0),(1,0,0)))^box(8,100,80,at=(29,0,TB),a='lcc')      # задний отгиб шире лотка: отверстия стремянки не выходят на кромку
    s=union(s,back,*rib); s=s-cyl(57.1,80,TB-40)-union(*[tf(cyl(6.6,14),frame((26,y,TB),(1,0,0))) for y in(-31.7,31.7)],*[tf(cyl(9,14),frame((106,y,TB+3),(1,0,0))) for y in(-17,17)]); return s
bk38=bracket40()-tf(box(12,14,14,at=(987.4,649,1518.5),a='lll'),inv(C));      # срезан уголок отгиба у корпуса комбинации приборов
XR=float((bk38^tf(cyl(11.5,12,-2),frame((29,31.7,TB),(1,0,0)))).bounding_box()[3]); F.add(40,Part(bk38,'zinc'),C,ex=e8)
LG=43.0; ub=pipe(np.array([(LG-.5,31.7,TB),(0,31.7,TB),*[(-31.7*math.sin(a),31.7*math.cos(a),TB) for a in np.linspace(.12,pi-.12,17)],(0,-31.7,TB),(LG-.5,-31.7,TB)]),5.9); ub=union(diff(ub,*[tf(cyl(9,40),frame((26,y,TB),(1,0,0))) for y in(31.7,-31.7)]),*[tf(fast.rod(6,1,20.1),frame((LG-20,y,TB),(1,0,0))) for y in(31.7,-31.7)])
F.add(34,Part(ub,'zinc'),C,ex=w_(-75,0,0)); NB=[C@frame((XR,y,TB),(1,0,0),(0,0,1)) for y in(31.7,-31.7)]; w6=F.P(32); w6s=F.P(6); ez=lambda q:w_(100+q*1.4,0,0)
F.add(32,w6,NB,ex=ez(0)); F.add(6,w6s,[T@Tr(0,0,w6.info['h']) for T in NB],ex=ez(8)); F.add(33,F.P(33),[T@Tr(0,0,w6.info['h']+w6s.info['h']) for T in NB],ex=ez(17))
# ═════════ кожухи 36 (левый), 37 (правый) ═════════
ZT=TW-9.0; prof=[(x,z+DB_) for x,z in((-41,470),(-34,446),(-8,434),(24,429),(72,427),(110,437),(110,472),(60,484),(54,496))]+[(54,ZT),(-41,ZT)]; YR,YLh=-41.5,41.0
def cowl():
    o=ext(poly2(prof,4),YLh-YR,-YLh); i=ext(poly2(prof,4).offset(-2.6),YLh-YR-5.2,-YLh+2.6); G=frame((0,0,0),(0,-1,0),(1,0,0)); o,i=tf(o,G),tf(i,G)
    return o,i
O_,I_=cowl(); EAR=(-6.0,60.0)
at_=lambda b:b.translate((*EAR,0)); ZE0,ZE1=ZT-124,ZT-34      # прилив под переключатель: низ и верх; ниже плавно сходит на стенку
ear=union(hull(at_(cyl(42,ZE1-ZE0,ZE0,c2=1.2)),box(46,2,ZE1-ZE0-6,at=(-8,36,ZE0),a='ccl')),hull(at_(cyl(42,.1,ZE0)),box(46,2,.1,at=(-8,36,ZE0),a='ccl'),box(38,2,.1,at=(-6,39.5,ZE0-56),a='ccl')))
eari=union(hull(at_(cyl(36.8,ZE1-ZE0-2.6,ZE0-.1)),box(40.8,2,ZE1-ZE0-9,at=(-8,34,ZE0-.1),a='ccl')),hull(at_(cyl(36.8,.1,ZE0)),box(40.8,2,.1,at=(-8,34,ZE0),a='ccl'),box(33,2,.1,at=(-6,36.5,ZE0-54),a='ccl'))); eart=cyl(30,80,ZT-100).translate((*EAR,0))
NPT=[(-34.5,ZT-14),(47.5,ZT-14),(47.5,ZT-66)]; oy=lambda x,z,y0,d,h,n=None: tf(cyl(d,h,n=n) if n else cyl(d,h),frame((x,y0,z),(0,1,0)))
bos=union(*[oy(x,z,YR+.5,11.5,YLh-YR-1) for x,z in NPT]); sh_=union(O_,ear); core_=union(I_-bos,eari)
shell=sh_-core_; shell=union(shell,(bos^O_)); shell=diff(shell,cyl(58.2,420,280),eart,box(70,68,60,at=(80,0,TB-15.6),a='ccl'),box(40,68,60,at=(90,0,TB-17.2),a='lcl'),tf(cyl(64.5,30),frame((40,1,TB+46.8),(1,0,0))))      # снизу и сверху — труба, спереди лоток открыт под кронштейн, над ним арочный вырез вокруг трубы
shell=diff(shell,*[oy(x,z,-60,6.6,120) for x,z in NPT],*[tf(hexp(10.4,20,0,0),frame((x,31,z),(0,1,0),(0,0,1))) for x,z in NPT],*[oy(x,z,YR-1,12.5,6) for x,z in NPT]); shell=shell-tf(cyl(16,20),frame((0,28.4,TW-22),(0,1,0)))
big=lambda y0,y1: box(400,y1-y0,400,at=(0,y0,350),a='cll'); lf=max(Manifold.decompose(shell^big(.05,120)),key=lambda q:q.volume()); rt=max(Manifold.decompose(shell^big(-120,-.05)),key=lambda q:q.volume())
eCw=w_(0,0,0); lf=diff(lf,tf(cyl(12,16,-8,n=20),inv(F.base@C)@frame((880.3,746,1484),(0,.8,-.6),(1,0,0)))); F.add(38,Part(lf,'plastic_black'),C,ex=eCw+w_(0,70,0)); F.add(39,Part(rt,'plastic_black'),C,ex=eCw+w_(0,-70,0))
F.add(15,n15,[C@frame((x,31.03,z),(0,1,0),(0,0,1)) for x,z in NPT],ex=eCw+w_(0,105,0))
# ═════════ прочее ═════════
F.skip(27,'DUP',of='36.008'); F.skip(28,'DUP',of='36.009'); F.mult[F.uid(10)]=F.mult[F.uid(11)]=.6; F.notes.append('Рис. 39: 2 болта поз. 11 и 4 кольца поз. 10 у цилиндра уже стоят в рис. 38 (строки 54, 52) — здесь 3 болта и 6 колец распределителя'); F.per([2],2,'Рис. 39: шланг поз. 2 на чертеже показан дважды (насос — штуцер 24 и распределитель — задняя полость цилиндра), в таблице записан один: без второго контур не замкнут, поставлены оба')
F.port('подрулевой переключатель',C@Tr(*EAR,ZT-34),'верх прилива левого кожуха под рычаг переключателя, окно Ø30, +Z к водителю',D=30.0); F.port('кронштейн колонки',[C@frame((115.5,y,TB+3),(1,0,0),(0,0,1)) for y in(17,-17)],'два отверстия Ø9 переднего отгиба кронштейна поз. 38 — крепление колонки к каркасу щитка, +Z вперёд',d=8.0)
F.port('кожух руля',C@Tr(0,0,ZT),'верх кожухов под ступицей колеса; габарит X −41…110, Y −39…+81 от оси колонки',z0=430+DB_-ZT); F.port('кожух пола',Tr(cxx,cyy,ZF),'основание кожуха колонки на крышках пола, 4 винта 4×12',L=2*_rf,W=_rf+86)
F.notes+=['Рис. 39: винтов, стягивающих половины верхнего кожуха (под 3 гайки поз. 15), в таблице каталога нет — не ставились','Рис. 39: шланги от насоса справа идут перед двигателем вдоль передней балки рамы под бачок и к механизму, хомут 16 — на верхней полке левого лонжерона (схема руководства); длины приняты по месту','Рис. 39: болты М16×40 и шайбы крепления механизма (строки 27, 28) уже стоят в рис. 36','Рис. 39: сошка — под конические шлицы вала рис. 36, палец цилиндра рис. 38 и палец тяги рис. 32; гайки пальцев — в тех рисунках']
F.view=dict(dir='45,24',ex=1.0)
F.save()
