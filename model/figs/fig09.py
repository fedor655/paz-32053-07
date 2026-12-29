"""Рис. 9 — топливные трубопроводы: высокое давление, дренаж, низкое давление, магистрали вдоль рамы, топливный бак с креплением."""
import sys,os; sys.path.insert(0,os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from registry import *; import hyd,sdf; from hyd import port_of,path_len; from layout import *
F=Fig(9); F.dups(); BI=1.5
def route(p0,d0,p1,d1,via=(),r=32,lead=26):
    """трасса по заданным вершинам; если первая (последняя) вершина не лежит на оси штуцера — вставляется прямой участок lead"""
    e=[]
    for p,d in((p0,d0),(p1,d1)):
        T=np.asarray(p,float); e.append((T[:3,3],T[:3,2]) if T.shape==(4,4) else (T,unit(np.asarray(d,float))))
    V=[np.asarray(v,float) for v in via]; A=[]; B=[]
    for (p,u),q,L in((e[0],V[0] if V else e[1][0],A),(e[1],V[-1] if V else e[0][0],B)):
        w=np.asarray(q)-p; k=float(np.dot(w,u))
        if np.linalg.norm(w-u*k)>.4 or k<0: L.append(p+u*(lead+r*math.tan(min(1.2,math.acos(max(-1,min(1,k/np.linalg.norm(w)))))/2)*.6))
    return hyd.fillet([e[0][0],*A,*V,*B,e[1][0]],r)
ev=lambda *v: vec(ENGINE,v); eo=lambda p: pt(inv(ENGINE),p)
N16,C10=hyd.joint('male',10)['nut'],hyd.joint('male',10)['ferrule']; ZT=17.5              # упорная гайка 10 и конусная муфта; трубка заходит в гнездо на ZT
J6=hyd.joint('nut',6,M=12,P=1.0); N12,NP6=J6['nut'],J6['nipple']
def runs(A,B,via=(),r=32,lead=26): return route(A,None,B,None,via=via,r=r,lead=lead)
def tubeS(P,D=10,ea=0,eb=0,mat='zinc_white'):
    """трубка по трассе с заходом концов на ea, eb внутрь гнёзд"""
    P=np.asarray(P,float); a=P[0]-unit(P[1]-P[0])*ea; b=P[-1]+unit(P[-1]-P[-2])*eb; Q=np.vstack([[a],P[1:-1] if ea else P[1:-1],[b]]) if len(P)>2 else np.array([a,b]); return hyd.tube_line(Q,D,ends=None,mat=mat)
def nuts(*T,ex=(0,0,0),s=1.0):
    """гайка упорная 10 + муфта конусная 10 в рамке гнезда (+Z — в трубку)"""
    for t in T: F.add(72,N16,t,ex=np.asarray(ex)+t[:3,2]*34*s); F.add(73,C10,t,ex=np.asarray(ex)+t[:3,2]*16*s)
def eyes(P,D,E,mat='zinc_white',ends=None,L=0,ro=None):
    """трубка с ушками: E — [(рамка ушка: z=0 низ, +Z вдоль болта; высота, наружный Ø, отверстие)]; трасса начинается/кончается в осях ушек"""
    t=hyd.tube_line(P,D,ends=ends or None,mat=mat); s=t.bodies[0][0]; rest=t.bodies[1:]; add=[];cut=[]
    for T,h,OD,b in E: add.append(tf(tube(OD,b,h,c=.5,ci=.3),T)); cut.append(tf(cyl(b+.01,h+4,-2,n=32),T))
    add2=[]
    for (T,h,OD,b) in E:            # втулка пайки у ушка
        c=pt(T,(0,0,h/2)); Q=np.asarray(P); k=[q for q in(Q if np.linalg.norm(Q[0]-c)<np.linalg.norm(Q[-1]-c) else Q[::-1])]
        if min(np.linalg.norm(Q[0]-c),np.linalg.norm(Q[-1]-c))<1: u=unit(k[1]-k[0]); add2.append(tf(cyl(min(D+3.4,h-.2),7,OD/2-1.2,c2=.8,c=0),frame(c,u)))
    m=diff(union([s]+add+add2),cut); return Part([(m,mat)]) if not rest else named(Part([(m,mat)]),'Трубка')+Part(rest)
# ═════════════════ высокое давление: ТНВД → форсунки ═════════════════
S_=port(14,'секции'); J_=port(15,'форсунки штуцер'); aj=lambda i,d: tuple(eo(pt(J_[i],(0,0,d))))      # точка на оси штуцера форсунки i
YK,ZK,ZV,XK1,XK2=154.0,430.0,459.0,139.0,-138.0      # колодки: ось пары трубок y, z; верхняя ветвь петель; места колодок по x (оси двигателя)
YA,YB_=YK+4.5,YK-4.5                                   # трубки в колодке — рядом, шаг 9 под общий горбик накладки
# 1 и 3: от секции вверх, назад через колодку, петля и возврат к форсунке; 2 и 4: через ту же колодку прямо к форсунке; 3 и 4 проходят за фильтром тонкой очистки
via=[ [(255,152,402),(255,YA,ZK),(104,YA,ZK),(104,158,ZV),aj(0,44)],
      [(217,152,392),(166,YB_,ZK),(112,YB_,ZK),aj(1,44)],
      [(179,152,384),(100,127,420),(-78,127,420),(-104,YA,ZK),(-172,YA,ZK),(-172,158,ZV),aj(2,44)],
      [(141,152,368),(92,118,420),(-84,118,420),(-110,YB_,ZK),(-156,YB_,ZK),aj(3,44)]]
HP=[]; seat=lambda r0,a: cyl(2*r0+8,6,-6)-rev([(0,-6.1),(max(.1,r0-6*math.tan(math.radians(a))),-6),(r0,0),(r0,.1),(0,.1)])      # что срезать у носка ниппеля, чтобы он лёг в конус штуцера: r0 — радиус устья, a — половина угла
SEATP,SEATF=seat(3.6,30),seat(4.42,32.6)      # устья конусов: штуцер секции ТНВД, штуцер форсунки
def turn(b,T,male):
    """довернуть накидную гайку в рамке стыка T: витки попадают во впадины наружной резьбы штуцера"""
    L=tf(b,inv(T)); a=min(range(0,360,10),key=lambda a:(tf(L,Rz(a))^male).volume()); return tf(b,T@Rz(a)@inv(T))
MJ=tf(fast.rod(14,1.5,12.5,c1=1.2),Tr(0,0,-12.5)); atJ=lambda b,T: np.linalg.norm(np.array(b.bounding_box()).reshape(2,3).mean(0)-T[:3,3])<20      # носок штуцера форсунки (рис. 15)
for i,(row,v) in enumerate(zip((8,9,14,16),via)):
    P=route(S_[i],None,J_[i],None,via=[E(*q) for q in v],r=14,lead=20); t=hyd.tube_line(P,7,d=2.2,n=16,ends=('nut',dict(M=14,P=1.5,S=17)),mat='zinc'); t.bodies=[(diff(b_,[tf(SEATP,S_[i]),tf(SEATF,J_[i])]) if 'Гайка' not in str(getattr(m_,'sub','')) else turn(b_,J_[i],MJ) if atJ(b_,J_[i]) else b_,m_) for b_,m_ in t.bodies]; t.proxy=None; HP.append(P); F.add(row,t,ex=ev(0,150+22*i,34*(i-1.5)))
# ── колодки на топливопроводах: основание с крючком и двумя шпильками М6; накладка с горбиком на две трубки зацеплена носком под крючок и прижата гайками ──
hc=lambda r: CrossSection.batch_hull([circ2(2*r,(x,0)) for x in(-4.5,4.5)]); q2=lambda x0,x1,z0,z1: poly2([(x0,z0),(x1,z0),(x1,z1),(x0,z1)]); XS6=24.0; Y6=(9.0,-9.0)
def clamp5():
    pr=poly2([(-20,-5.4),(-17,-9.2),(24,-10.6),(37,-10.6),(37,-1.7),(31.5,-1.7),(31.5,-3.6),(-15.6,-3.6),(-15.6,1.7),(-11,2.2),(-11,5.2),(-16.5,6.4),(-20,4)],0); s=on('xz',ext(pr.offset(.5).offset(-.5),34,-17))
    st=[fast.rod(6,1,16.5).translate((XS6,y,-4.0)) for y in Y6]; return asm(('Основание',diff(s,st),'steel_dark'),('Шпилька М6',st,'steel_dark',(0,0,30)))
def cap_(w,ys):
    pr=(q2(-15.2,-7,-1.5,1.5)+q2(7,33,-1.5,1.5)+(hc(6.6)^q2(-20,20,-1.5,20)))-hc(3.55)-q2(-8.05,8.05,-9,0); s=on('xz',ext(pr.offset(-.4,JoinType.Round).offset(.4,JoinType.Round),w,-w/2)); return Part(diff(s,[cyl(6.6,20,-8,n=20).translate((XS6,y,0)) for y in ys]),'steel_dark')
c5,c28,c27=clamp5(),cap_(33,Y6),cap_(15.4,(0,)); w6=F.P(26); n6=F.P(29)
K1,K2=(ENGINE@Tr(x,YK,ZK)@Rz(90) for x in(XK1,XK2))      # пластины лежат горизонтально, шпильки вверх и наружу — видны слева, как на чертеже
for K in(K1,K2):
    F.add(5,c5,K,ex=ev(0,150,-120)); T=[K@Tr(XS6,y,1.55) for y in Y6]
    F.add(26,w6,T,ex=ev(0,150,95)); F.add(29,n6,[q@Tr(0,0,w6.info['h']) for q in T],ex=ev(0,150,112))
F.add(28,c28,K1,ex=ev(0,150,60)); F.add(27,c27,[K2@Tr(0,y,0) for y in Y6],ex=ev(0,150,60))
# ═════════════════ форсунки: болты, защитные кольца ═════════════════
F.bolt_up(port(15,'форсунки фланец'),14,top=[23,18],ex=ev(0,60,60))
F.add(19,Part(tube(26.3,24.15,9,79,c=.6),'rubber'),port(3,'форсунки'),ex=ev(0,60,30))
# ═════════════════ дренаж, перепускные трубки, пневмокорректор ═════════════════
b10=hyd.banjo_bolt(10,P=1,h=14,t=BI,L=27); g10=fast.seal_washer(10.3,17,BI,'copper'); D0=port(15,'форсунки слив'); L0=D0[0]; hs,hd=14.0,6.5
xs=[float(pt(inv(L0),T[:3,3])[0]) for T in D0]       # станции форсунок вдоль L0
zl,zu=BI+hd/2,2*BI+hd+hd/2; h3=BI+hs/2
loc=lambda *p: pt(L0,p)
def drain15():
    pts=[(xs[0],0,zl),(xs[0]-22,0,zl),(xs[0]-48,0,-9),(xs[1]+48,0,-9),(xs[1]+22,0,zl),(xs[1],0,zl),(xs[1]-22,0,zl),(xs[1]-48,0,-9),(xs[2]+48,0,-9),(xs[2]+22,0,h3),(xs[2],0,h3),(xs[2]-22,0,h3),(xs[2]-48,0,-9),(xs[3]+48,0,-9),(xs[3]+22,0,zl),(xs[3],0,zl)]
    P=round_path([loc(*p) for p in pts],[0]+[14]*3+[14,0,14,14,14,14,0,14,14,14,14]+[0]); return eyes(P,6,[(L0@Tr(x,0,BI),hd if i!=2 else hs,18,10.3) for i,x in enumerate(xs)])
eu=lambda i: D0[i]@Tr(0,0,2*BI+hd)                                   # верхнее ушко на форсунке i
F.add(15,drain15(),ex=ev(0,120,120)); up=lambda T,k: T[:3,2]*k
for i,T in enumerate(D0):
    dbl=i!=2; Z=[0,BI+hd,2*BI+2*hd] if dbl else [0,BI+hs]; e=ev(0,120,120)
    for k,z in enumerate(Z): F.add(12,g10,T@Tr(0,0,z),ex=e+up(T,(-14,14,60)[k] if dbl else (-14,16)[k]))
    F.add(11,b10,T@Tr(0,0,Z[-1]+BI),ex=e+up(T,95))
PK=port(3,'пневмокорректор')
def stack10(T,h,ex):
    """болт штуцера с двумя прокладками на ушке высотой h"""
    n=T[:3,2]; ex=np.asarray(ex,float); F.add(12,g10,[T,T@Tr(0,0,BI+h)],ex=[ex+n*10,ex+n*46]); F.add(11,b10,T@Tr(0,0,2*BI+h),ex=ex+n*85)
q7,q6=PK[0]@Tr(0,0,BI),PK[1]@Tr(0,0,BI); c7,c6=eo(pt(q7,(0,0,hs/2))),eo(pt(q6,(0,0,hs/2))); i1=eo(pt(eu(0),(0,0,hd/2)))
lx=np.asarray(L0[:3,0])                                                 # направление «вперёд» в плоскости ушек форсунок
P7=round_path([pt(q7,(0,0,hs/2)),E(c7[0]-46,c7[1],c7[2]),E(i1[0]-34,i1[1],i1[2]-2),pt(eu(0),(0,0,hd/2))],[0,13,13,0])
F.add(7,eyes(P7,6,[(q7,hs,18,10.3),(eu(0),hd,18,10.3)]),ex=ev(-20,175,150)); stack10(PK[0],hs,ev(-20,175,150))
CO=port(14,'корректор')[0]; cc=eo(CO[:3,3])
NN6,NI6=hyd.union_nut(14,1.5,17,6,e=5),hyd.nipple(6,14); z6=NI6.info['zf']
P6=route(CO@Tr(0,0,-min(z6,1.2)),None,pt(q6,(0,0,hs/2)),ev(.6,0,-.8),via=[E(*q) for q in((106,152,300),(106,138,366),(284,138,366),(284,138,480),(284,c6[1],c6[2]-34.7))],r=14,lead=18)      # вперёд, вверх за трубками высокого давления, вдоль головки к передней футорке коллектора
F.add(6,asm(('Трубка',diff(eyes(P6,6,[(q6,hs,18,10.3)]).bodies[0][0],tf(seat(3.9,48),CO)),'zinc_white'),('Гайка накидная',turn(tf(NN6.bodies[0][0],CO),CO,tf(fast.rod(14,1.5,7.5,c1=1),Tr(0,0,-7.5))),'zinc',CO[:3,2]*-24),('Ниппель',tf(diff(NI6.bodies[0][0],seat(3.9,48)),CO),'zinc',CO[:3,2]*-10)),ex=ev(90,150,110)); stack10(PK[1],hs,ev(90,150,110))
FS=port(10,'фто слив')[0]; qf=FS@Tr(0,0,2*BI); cf=eo(pt(qf,(0,0,5))); i2=eo(pt(eu(1),(0,0,hd/2)))
P10=round_path([pt(eu(1),(0,0,hd/2)),E(i2[0]-30,i2[1],i2[2]+1),E(cf[0],i2[1]+20,cf[2]),pt(qf,(0,0,5))],[0,10,12,0])
F.add(10,eyes(P10,6,[(eu(1),hd,18,10.3),(qf,10,18,10.3)]),ex=ev(0,60,200)); F.add(12,g10,[FS@Tr(0,0,BI),qf@Tr(0,0,10)],ex=[ev(0,60,190),ev(0,60,212)])
# ═════════════════ фильтр тонкой очистки: кронштейн ═════════════════
HB_=[T for T in port(2,'кронштейны слева') if eo(T[:3,3])[2]>300]; FB=port(10,'фто кронштейн болты'); HBS=15.5      # верхняя пара отверстий: нижние закрыты регулятором ТНВД
def brk():
    """литой кронштейн: нижняя планка с двумя приливами к площадкам блока, две косые стойки наружу и вверх к боковым ушкам фильтра; за стойками свободно проходят трубки 3 и 4 цилиндров"""
    from sdf import sprism,scyl,sunion,sbox
    f=lambda y: frame((0,y,0),(0,-1,0),(1,0,0))          # эскиз (x,z), выдавливание к двигателю (−y)
    h=[eo(T[:3,3]) for T in HB_]; e=[eo(T[:3,3]) for T in FB]; ye=e[0][1]; yh=h[0][1]; TB_=8.0; zh=h[0][2]; g=lambda q: 1 if q[0]>0 else -1
    s=[sprism(CrossSection.batch_hull([circ2(23,(q[0],zh)) for q in h])-slot2(52,9,0,(0,zh)),9,0,r=1).tf(f(yh+10))]+[scyl(27,HBS,0,r=1).tf(f(yh+HBS)@Tr(q[0],zh,0)) for q in h]
    for sg in(1,-1):
        zt=max(q[2] for q in e if g(q)==sg)+11; pr=poly2([(yh+1,zh+4),(yh+HBS-1,zh+10),(yh+HBS+1,zh+17),(ye,zh+44),(ye,zt),(ye-11,zt),(ye-12,zh+52),(yh+3,zh+27)],3)
        s.append(sprism(pr,12,0,r=1).tf(frame((50*sg-6,0,0),(1,0,0),(0,1,0))))
    for q in e: s+=[scyl(23,TB_,0,r=1).tf(f(ye)@Tr(q[0],q[2],0)),sbox(14,TB_,21,r=1.5,at=(g(q)*54,ye-TB_/2,q[2]),a='ccc')]
    m=sunion(*s,k=3).face(frame((0,yh,0),(0,-1,0))).face(frame((0,ye,0),(0,1,0))).cast(res=1.6)
    return Part(diff(m,[tf(cyl(24,40,-40),f(yh+HBS)@Tr(q[0],q[2],0)) for q in h],[tf(cyl(11,60,-30),f(yh)@Tr(q[0],q[2],0)) for q in h],[tf(cyl(11,40,-20),f(ye)@Tr(q[0],q[2],0)) for q in e],
        [tf(cyl(21.5,14,0),frame((q[0],ye-TB_,q[2]),(0,-1,0))) for q in e]),'alu_cast')
F.add(21,brk(),ENGINE,ex=ev(0,60,-60)); F.bolt_up([T@Tr(0,0,HBS) for T in HB_],HBS,top=[23,18],ex=ev(0,95,-60))
b30=F.P(22); n10=F.P(24); F.add(22,b30,[T@Tr(0,0,-12)@Rx(180) for T in FB],ex=ev(0,150,0)); F.add(24,n10,[T@Tr(0,0,8) for T in FB],ex=ev(0,30,-60))
# ═════════════════ угольники, болты М14 ═════════════════
HE=12.0; EX=31.0
def elb():
    """угольник поворотный: ушко 12 мм под болт М14 и бобышка с внутренней М14×1,5"""
    s=union(cyl(27,HE,0,c=.8),hull(box(2,14,HE-1,at=(12,0,.5),a='ccl'),tf(cyl(19,4),frame((17.5,0,HE/2),(1,0,0)))),box(10,14,HE-1,at=(9,0,.5),a='ccl'),tf(cyl(20,EX-18,c2=.8),frame((18,0,HE/2),(1,0,0))))
    return Part(diff(s,cyl(14.3,60,-20,n=28),tf(fast.tap(14,1.5,13),frame((EX-12.95,0,HE/2),(1,0,0))),tf(cyl(8,30),frame((0,0,HE/2),(1,0,0)))),'zinc',h=HE)
EL=elb(); OUT=frame((EX,0,HE/2),(1,0,0),(0,0,1)); s68=hyd.adapter(14,16); H68=s68.info['h']; cu=lambda : fast.seal_washer(14.3,22,BI,'copper'); g14,g25=cu(),fast.seal_washer(14.3,22,2.5,'alu')
g35=fast.seal_washer(14.3,22,BI,'brass'); bb14=hyd.banjo_bolt(14,h=12,t=BI)
def feye(T,D_,b): return (T,14.0,27.5,b)
# ── низкое давление: подкачивающий насос → фильтр тонкой очистки (поз. 3) → ТНВД (поз. 4) ──
LO=port(11,'насос выход')[0]; FI,FO=port(10,'фто вход')[0],port(10,'фто выход')[0]; PI_=port(14,'подвод')[0]
c=lambda T,z=BI+7: pt(T,(0,0,z)); 
def nip(T): return hyd.tube_nut(14,D=10).tf(T).bodies[0][0]                     # напаянный ниппель М14 на конце трубки
def withnip(p,T): return asm(('Трубка',Part([(p.bodies[0][0]-nip(T),p.bodies[0][1])])),('Гайка накидная',nip(T),'zinc',T[:3,2]*-22))
TLO=frame(pt(LO,(0,0,BI)),LO[:3,2],ev(0,-.18,.98)); OLO=TLO@OUT; EXL,EXP=ev(70,120,-30),ev(-30,200,-10); b=eo(c(FI)); a=eo(OLO[:3,3])
P3=route(OLO,None,c(FI),ev(0,1,0),via=[OLO[:3,3]+OLO[:3,2]*34,E(262,232,330),E(250,229,394),E(92,230,394),E(b[0],b[1]+44,b[2])],r=20,lead=22); F.add(3,withnip(eyes(tubeS(P3,10,8,0).info['path'],10,[feye(FI@Tr(0,0,BI),10,20.3)]),OLO),ex=EXL)      # петля: вперёд-вверх у фланца насоса, назад над насосом к входу фильтра
F.add(34,EL,TLO,ex=EXL+ev(0,0,-40)); n=LO[:3,2]; F.add(36,g14,[LO,LO@Tr(0,0,BI+HE)],ex=[EXL+ev(-22,0,-40),EXL+ev(24,0,-40)]); F.add(35,bb14,LO@Tr(0,0,2*BI+HE),ex=EXL+ev(66,0,-40))
a,b=eo(c(FO)),eo(c(PI_,BI+6)); P4=round_path([c(FO),E(a[0]+34,a[1]+18,a[2]),E(b[0]-32,b[1]+1.5,a[2]),E(b[0],b[1],a[2]-26),c(PI_,BI+6)],[0,22,24,22,0])
F.add(4,eyes(P4,10,[feye(FO@Tr(0,0,BI),10,20.3),(PI_@Tr(0,0,BI),12.0,27.5,14.3)]),ex=EXP); n=PI_[:3,2]; F.add(36,g14,[PI_,PI_@Tr(0,0,BI+12)],ex=[EXP-n*16,EXP+n*22]); F.add(35,bb14,PI_@Tr(0,0,2*BI+12),ex=EXP+n*62)
# ── слив из ТНВД: угольник 67 на перепускном клапане ──
SL=port(14,'слив')[0]; TS=frame(pt(SL,(0,0,-HE/2)),SL[:3,2],ev(0,0,1)); XS=ev(0,150,40)
F.add(70,EL,TS,ex=XS); F.add(37,g35,[TS@Tr(0,0,-BI),TS@Tr(0,0,HE)],ex=[XS+ev(0,-20,0),XS+ev(0,20,0)])
F.add(71,s68,TS@OUT,ex=XS+ev(0,0,40)); A61=port_of(s68,0,TS@OUT)
# ── фильтр грубой очистки: вход (поз. 11, 12, 67, 68, 35, штуцер 30), выход — угольник без позиции ──
GI,GO=port(10,'фго вход')[0],port(10,'фго выход')[0]; XG=np.array([0,-520.,0])
H30=8.0
s30=Part(diff(union(hexp(22,H30,0,both=True),fast.rod(14,1.5,12.5).translate((0,0,-12.4)),cyl(12,1,-.6)),fast.tap(10,1,21,.2).translate((0,0,-11.5)),cyl(6,30,-20,n=14)),'zinc',h=H30)
F.add(37,g35,GI,ex=XG+(0,0,30)); F.add(30,s30,GI@Tr(0,0,BI)@Rz(252),ex=XG+(0,0,50)); T1_=GI@Tr(0,0,BI+H30); F.add(12,g10,[T1_,T1_@Tr(0,0,BI+HE)],ex=[XG+(0,0,72),XG+(0,0,115)]); F.add(11,b10,T1_@Tr(0,0,2*BI+HE),ex=XG+(0,0,150))
TI=T1_@Tr(0,0,BI); F.add(70,EL,TI,ex=XG+(0,0,92)); F.add(71,s68,TI@OUT,ex=XG+(40,0,92)); A36=port_of(s68,0,TI@OUT)
# выход грубого фильтра: ушко трубки на болте 15 рис. 10 — внутри втулка; угольник 34 дальше по линии
# ═════════════════ муфта, тройники, клапан, баковая арматура ═════════════════
def strap(C,b,n,t,side=1,D=10.,w=14.,foot=12.):
    """держатель на раму: полоска 1,5 мм обнимает трубку (или пачку трубок) и лапкой прихвачена к раме. C — центры трубок, b — точка поверхности, n — нормаль от неё, t — ход трубок; side — с какой стороны лапка"""
    b,n=np.asarray(b,float),unit(np.asarray(n,float)); t=unit(np.asarray(t,float)-n*(np.asarray(t,float)@n)); c0=np.asarray(C[0],float); o=c0-n*((c0-b)@n); T=frame(o,n,t); q=[(inv(T)@np.r_[np.asarray(c,float),1])[1:3] for c in C]
    H=CrossSection.batch_hull([circ2(D+.2,tuple(p)) for p in q]); y=max(p[0]*side for p in q)+D/2+.1; h=max(p[1] for p in q if p[0]*side>y-D/2-.5); S=lambda y0,y1,z0,z1: rect2(y1-y0,z1-z0,0,(side*(y0+y1)/2,(z0+z1)/2))
    s=(H.offset(1.5)-H)+(S(y,y+1.5,.03,h)-H)+S(y,y+foot,.03,1.53); s=(s-H)^rect2(400,400,0,(0,200.03)); return named(Part(tf(ext(s,w,-w/2),T@np.array([[0,0,1,0],[1,0,0,0],[0,1,0,0],[0,0,0,1.]])),'zinc'),'Держатель на раму',tuple(n*45))
leg=lambda d,k='female',M=16,**q: dict(dir=d,M=M,kind=k,**q)
T39=hyd.multi([leg((1,0,0)),leg((-1,0,0)),leg((0,0,1),'nose',12,P=1.0)]); LT=T39.info['ports']; m37=hyd.coupling(16)
TT1=frame((-600,200,778),(0,1,0),(1,0,0)); TT2=frame((-1712.2,-180,779),(-1,0,0),(0,1,0)); TT3=frame((-1712.2,-225,807),(-1,0,0),(0,1,0))      # тройники: слив у двигателя; слив и забор у бака
for T,e in((TT1,(0,0,60)),(TT2,(0,0,60)),(TT3,(0,0,60))): F.add(41,T39,T,ex=e)
W=lambda T,i: port_of(T39,i,T)
TM=frame((-668,-290,776),(1,0,0)); F.add(39,m37,TM,ex=(0,0,60)); MA,MB=port_of(m37,0,TM),port_of(m37,1,TM)          # MA — вперёд, MB — назад
def valve():
    """электромагнитный клапан КЭТ: корпус с двумя резьбами М14 по ±X, катушка с выводами снизу"""
    b=union(rbox(46,30,28,4,at=(0,0,-14),a='ccl'),cyl(30,8,-22)); b=diff(b,[tf(fast.tap(14,1.5,13),frame((sg*(23.05-13),0,0),(sg,0,0))) for sg in(1,-1)],tf(cyl(6,60,-30),Ry(90))); coil=cyl(38,46,-68,c=1.5); cap_=cyl(24,6,-74,c=1); bx=box(18,9,14,at=(0,17,-66),a='ccl'); tm=[box(6.3,.8,11,at=(x,17,-80),a='ccl') for x in(-5,5)]
    sc=rev([(0,2),(4.6,2),(2.45,-.1),(2.45,-9.5),(0,-9.5)],20); sc=diff(sc,box(1.0,12,1.4,at=(0,0,1.0),a='ccl')); SP=[Tr(x,0,14.05) for x in(-14,14)]; pl=rbox(62,36,1.95,3,at=(0,0,14.05),a='ccl'); wn=[tf(s_,q) for q in SP for s_ in(sc,)]; b=diff(b,wn); pl=diff(pl,wn)      # кронштейн-пластина между корпусом и поперечиной, два винта М5 впотай
    lab=label3_('КЭТ 01-01',frame((0,-15.0,0),(0,-1,0),(1,0,0))); return asm(('Корпус клапана',Part([(b,'alu_cast')]+lab)),('Кронштейн клапана',pl,'zinc',(0,0,35)),('Винт М5',wn,'zinc',(0,0,60)),('Катушка',diff(coil,bx),'zinc_white',(0,0,-45)),('Крышка катушки',cap_,'plastic_black',(0,0,-70)),('Колодка выводов',diff(bx,tm),'plastic_black',(0,25,-45)),('Вывод',tm,'brass',(0,25,-65)))
def label3_(t,T):
    import elec; return [(elec.label3(t,4.6,.5,T),'plastic_black')]
VC=(-830.1,-375.,803.); TV=frame(VC,(1,0,0),(0,-1,0)); VE=(0,0,40); F.add(68,valve(),TV,ex=VE); s72=hyd.adapter(14,16,k=19); V=[]
for sg in(1,-1):
    T=TV@frame((sg*23,0,0),(sg,0,0)); n=T[:3,2]; F.add(75,g14,T,ex=np.array(VE)+n*22); F.add(76,s72,T@Tr(0,0,BI),ex=np.array(VE)+n*50); V.append(port_of(s72,0,T@Tr(0,0,BI)))
VR,VF=V                                                                 # VR — назад (к баку), VF — вперёд
# ═════════════════ топливный бак ═════════════════
(bx_,by_,bz_),(LX,LY,LZ)=BOX['fuel_tank']; TB=Tr(bx_,by_,bz_-LZ/2); FLG_=20.0; ZS=118.0; STR=[745.-by_,995.-by_]; P62,P59,P73,PNK=(203.,-46.),(296.,36.),(40.,-2.),(-35.,215.)     # место: забор, датчик, клапан, горловина (x,y от центра)
def rr(o,z,r=62.): h=rect2(LX-2*FLG_-2*o,LY-2*FLG_-2*o,max(8,r-o)); return np.array([(x,y,z) for x,y in np.asarray(max(h.to_polygons(),key=len))])
def rrect3(o,z,r=62.,n=7):
    a,b=LX/2-FLG_-o,LY/2-FLG_-o; r=max(8,r-o*.6); P=[]
    for sx,sy,a0 in((1,-1,-90),(1,1,0),(-1,1,90),(-1,-1,180)): P+=[(sx*(a-r)+r*math.cos(math.radians(a0+90*i/n)),sy*(b-r)+r*math.sin(math.radians(a0+90*i/n)),z) for i in range(n+1)]
    return P
PR=[(30,0),(13,5),(4,16),(2,34),(0,ZS),(3,214),(6,233),(13,246),(53,289),(62,296),(74,LZ)]
bulgeAx=lambda o: hull(tf(cyl(2*(80-o),270-2*o,n=48),frame((-240+o,168,205),(1,0,0))),tf(cyl(2*(40-o*.7),1,n=32),frame((112-o,146,196),(1,0,0))),tf(cyl(2*(40-o*.7),1,n=32),frame((-322+o,146,196),(1,0,0))))
NK=frame((PNK[0],PNK[1],238),(0,math.cos(math.radians(32)),math.sin(math.radians(32))),(1,0,0)); neck=hyd.filler_neck(85,52)
def tank():
    t=1.6; out=loft([rrect3(o,z) for o,z in PR]); q=np.array(PR,float); dn=np.gradient(q,axis=0); dn/=np.linalg.norm(dn,axis=1)[:,None]; q2=q+np.stack([dn[:,1],-dn[:,0]],1)*t; q2[0]=(PR[0][0]+t*.6,t); q2[-1]=(PR[-1][0]+t*.6,LZ-t); inn=loft([rrect3(o,z) for o,z in q2]); s=[out]
    fl=union(ext(rect2(LX,LY,14)-rect2(LX-2*FLG_-6,LY-2*FLG_-6,58),3.4,ZS-1.7),ext(rect2(LX,LY,14)-rect2(LX-4,LY-4,12),11,ZS-9.3),box(2,LY-28,26,at=(-LX/2+1,0,ZS-24.3),a='ccl')); s.append(fl)      # фланец стыка половин: острые углы, отгиб вниз, сзади — глубже
    for x in(-330,-200,-70,60,190,320):                                      # вертикальные зиги по длинным сторонам: нижняя половина — на всю высоту, верхняя — короткие
        for sg in(1,-1):
            s.append(hull(box(30,1,94,at=(x,sg*(LY/2-FLG_-3.4),22),a='ccl'),box(20,1,84,at=(x,sg*(LY/2-FLG_+4),28),a='ccl'))); hu=60 if sg<0 or x>150 else 26; s.append(hull(box(28,1,hu,at=(x,sg*(LY/2-FLG_-4),ZS),a='ccl'),box(19,1,hu-8,at=(x,sg*(LY/2-FLG_+3),ZS),a='ccl')))
    s+=[bulgeAx(0),tf(cyl(120,30,-7,c2=2,n=48),NK)]                          # прилив под горловину
    ring=[cyl(72,4,LZ-2,c2=1).translate((x,y,0)) for x,y in(P62,P59)]+[cyl(38,6,LZ-3,c2=1).translate((*P73,0))]; pads=[cyl(72,5,LZ-5).translate((x,y,0)) for x,y in(P62,P59)]
    hol=[inn,bulgeAx(t)]; ncut=tf(cyl(80,72,-40,n=40),NK)
    scr=[tf(cyl(5.04,9,n=12),Tr(x+30*math.cos(a),y+30*math.sin(a),LZ+2-8.9)) for x,y in(P62,P59) for a in np.radians([18+72*i for i in range(5)])]
    b=diff(union(s),hol); rings=[g_-b for g_ in ring[:2]]; b=union(b,ring[2:],[p^inn for p in pads]); baf=[diff(box(1.5,LY-2*FLG_-8,170,at=(x,0,1),a='ccl')^inn,[tf(cyl(60,20,-10),frame((x,y,z),(1,0,0))) for y in(-120,0,120) for z in(45,)]) for x in(-140,)]
    b=diff(b,[cyl(46,30,LZ-20).translate((x,y,0)) for x,y in(P62,P59)],tf(fast.tap(22,1.5,14),Tr(*P73,LZ-10)),ncut,scr)
    dr=diff(union(cyl(34,8,-4)),tf(fast.tap(22,1.5,14),Tr(0,0,-5))).translate((300,10,0)); b=diff(b,cyl(22,14,-6).translate((300,10,0))); pg_=hyd.plug(22).bodies[0][0]
    cf_=[tf(fast.tap(22,1.5,14),Tr(*P73,LZ-10)),ncut,*scr]; hz=box(2000,2000,400,at=(0,0,ZS-400),a='ccl'); lo_,up_=b^hz,b-hz; drm=dr-b; rings=[diff(g_,cf_+[cyl(46,30,LZ-20).translate((x,y,0)) for x,y in(P62,P59)]) for g_ in rings]; bfl=diff(baf[0],b); nk=split(diff(tf(neck.bodies[0][0],NK),bulgeAx(t),b))[0]; PB='paint_black'
    up_=diff(up_,rings); bigs=lambda m: [q for q in split(m) if q.volume()>300]
    return asm(('Половина нижняя',union(bigs(lo_)),PB,(0,0,-160)),('Половина верхняя',union(bigs(up_)),PB,(0,0,160)),('Перегородка',bigs(bfl)[0],PB),('Кольцо фланца',rings,PB,(0,0,230)),('Бобышка сливная',drm,PB,(0,0,-210)),('Пробка сливная',tf(pg_,Tr(300,10,-4.02)@Rx(180)),'zinc',(0,0,-260)),('Горловина',nk,'zinc',NK[:3,2]*90+[0,0,160]))
TK=tank(); F.add(54,TK,TB); NT=TB@NK@neck.info['ports'][0]; F.add(78,hyd.filler_cap(85,'fuel',chain_=90),NT,ex=(0,150,-70)); F.port('горловина бака',NT,'торец горловины с пробкой поз. 74 против лючка бака рис. 66',D=85)
# ── забор топлива поз. 62 и датчик поз. 59 ──
A5=[18+72*i for i in range(5)]; g60=Part(diff(tube(72,46,2.0,n=48),[cyl(5.6,6,-2,n=14).translate((30*math.cos(a),30*math.sin(a),0)) for a in np.radians(A5)]),'rubber',h=2.0)
def f62():
    """фланец забора и слива: колонка с двумя гнёздами упорных гаек, две трубки в бак, сетчатый фильтр с донцем"""
    s=union(cyl(72,3.5,0,c=.4),cyl(36,24,3,c2=1),rbox(56,30,24,4,at=(0,-4,20),a='ccl'),hexp(24,7,43)); s=diff(s,[cyl(5.6,9,-2,n=14).translate((30*math.cos(a),30*math.sin(a),0)) for a in np.radians(A5)])
    ps=[frame((x,-19.05,32),(0,-1,0),(1,0,0)) for x in(-13.5,13.5)]; sk=[tf(hyd.adapter(14,16,k=22).bodies[0][0],Tr(0,0,0)) for _ in(0,)]
    neg=union(fast.tap(16,1.5,12.1).translate((0,0,-12)),cyl(10.6,9,-20.5),rev([(0,-9.9),(7.1,-9.9),(7.1,-14),(5.7,-17.8),(5.7,-21),(0,-21)])); s=diff(s,[tf(neg,T) for T in ps],[cyl(8,40,-6,n=14).translate((x,-2,0)) for x in(-10,10)])
    tb=[tube(10,8,232,-228).translate((-10,-2,0)),tube(10,8,90,-86).translate((10,-2,0))]; mh=union(tube(40,38.6,64,-242),cyl(42,3,-245,c=.5),tube(42,9.9,3,-180).translate((0,0,0))); mh=mh-cyl(10.05,20,-190).translate((-10,-2,0))
    rg=[tube(40.8,38.8,.9,z) for z in np.arange(-235,-182,8.5)]; ml=[box(.9,1.0,60,at=(0,19.8,-240),a='ccl').rotate((0,0,a)) for a in range(0,360,30)]
    return asm(('Фланец с колонкой',diff(s,tb),'zinc'),('Трубка заборная',tb[0],'steel_bright',(0,0,-60)),('Трубка сливная',tb[1],'steel_bright',(0,0,-60)),('Фильтр сетчатый',union([mh]+rg+ml),'brass',(0,0,-190)),h=3.5),ps
f_62,S62=f62(); T62=TB@Tr(*P62,LZ+2); T59=TB@Tr(*P59,LZ+2); w5=F.P(67); sc=F.P(66)
F.add(63,g60,[T62,T59],ex=[(0,0,90),(0,0,70)]); F.add(65,f_62,T62@Tr(0,0,2),ex=(0,0,215)); at5=lambda T: [T@Tr(30*math.cos(a),30*math.sin(a),2+3.5) for a in np.radians(A5)]
def f59():
    """датчик уровня: фланец, корпус реостата, рычаг с поплавком, контактные винты"""
    s=diff(union(cyl(72,3.5,0,c=.4),cyl(40,4,3.4,c2=1)),[cyl(5.6,9,-2,n=14).translate((30*math.cos(a),30*math.sin(a),0)) for a in np.radians(A5)]); ins=union(rbox(26,16,5,2,at=(0,0,7.3),a='ccl')); tm=[union(cyl(4,14,7,n=12),fast.nut(4).bodies[0][0].translate((x*0,0,12.4)),box(6,8,.8,at=(0,3,15.8),a='ccl')).translate((x,0,0)) for x in(-7,7)]
    bd=union(box(10,8,74,at=(-8,6,-74),a='ccl'),rbox(34,16,30,3,at=(2,0,-104),a='ccl'),tf(cyl(9,6),frame((2,-8,-90),(0,-1,0)))); lv=pipe(round_path([(2,-12,-90),(-50,-12,-128),(-104,-12,-160)],[0,20,0]),3); fl_=union(tf(cyl(38,54,-27,c=4),frame((-116,-12,-168),(0,1,0))),cyl(8,8,-172).translate((-104,-12,0)))
    return asm(('Фланец',diff(s,tm),'zinc'),('Изолятор',diff(ins,tm),'plastic_black',(0,0,30)),('Винт контактный',tm,'brass',(0,0,60)),('Реостат в корпусе',diff(bd,lv),'zinc_white',(0,0,-40)),('Рычаг',lv,'steel_bright',(-40,0,-60)),('Поплавок',diff(fl_,lv),'plastic_black',(-90,0,-60)),h=3.5)
F.add(62,f59(),T59@Tr(0,0,2),ex=(0,0,165))
for T,e in((T62,215),(T59,165)): q=at5(T); F.add(67,w5,q,ex=(0,0,e+25)); F.add(66,sc,[t@Tr(0,0,w5.info['h']) for t in q],ex=(0,0,e+48))
F.port('датчик уровня',T59@Tr(0,0,2+16.6),'контактные винты датчика поз. 59 (+Z вверх), по ±7 вдоль оси X',d=4)
SS=[T62@Tr(0,0,2)@q for q in S62]; SA,SR=(SS[1],SS[0]) if SS[1][0,3]>SS[0][0,3] else (SS[0],SS[1])          # SA — забор (ближе к переду), SR — слив
# ── клапаны бака: поз. 73 со штуцером, шланг 42, поз. 43 ──
def v73():
    b=diff(union(cyl(30,7,0,c=.5),hexp(27,9,6.9),cyl(17,12,15,c2=1),tf(fast.rod(22,1.5,12),Tr(0,0,-11.9)),tf(union(cyl(11,24,5,c=0),cyl(12.6,3,24,d2=11.2),cyl(12.6,3,18,d2=11.2)),frame((0,0,21.5),(-1,0,0)))),cyl(7,30,-13),tf(cyl(6.5,40,0),frame((0,0,21.5),(-1,0,0))))
    hk=ext(strip2([(8,24),(13,30),(9,37),(2,38)],1.6,3),7,-3.5); return asm(('Корпус клапана',b,'zinc'),('Скоба',tf(hk,Rx(90)),'zinc_white',(20,0,12)))
T73=TB@Tr(*P73,LZ+3); F.add(77,v73(),T73,ex=(0,0,60)); h0=frame(pt(T73,(-12,0,21.5)),(-1,0,0)); HX=-2842.; V43=frame((HX,792,832),(0,0,1)); RH42=42.5; YH=V43[1,3]+2*RH42
hp=route(h0,None,frame(pt(V43,(0,0,2)),(0,0,-1)),None,via=[(HX+4,YH,h0[2,3]),(HX+4,YH,V43[2,3]-20-RH42),(HX,V43[1,3],V43[2,3]-20-RH42)],r=RH42-.5,lead=18)      # за баком шланг опускается и петлёй радиусом 42 подходит к клапану снизу
hose42=hyd.hose(hp,17,11.05,ends=None); F.add(45,hose42,ex=(0,0,190))
def v43():
    """клапан: патрубок-ёлочка, тарелка с завальцованным краем, куполообразный колпак с отверстием в центре и отверстиями по поясу"""
    sh=rev([(0,1.5),(7,1.5),(7,3),(18,3),(19.2,4.6),(19.2,6.6),(18,8.2),(15.6,8.6),(15.6,20),(14.6,23),(12,25.2),(7.5,26),(0,26)],n=40); b=diff(union(cyl(11,22,-20.0,c=.4),cyl(12.4,3,-20,d2=11.2),sh),cyl(6,30,-21),cyl(27,14.5,7.5,c2=2),cyl(9,10,20,n=24),[tf(cyl(4.5,40,-20,n=12),Tr(0,0,12.5)@Rz(a)@Rx(90)) for a in(0,60,120)])
    return asm(('Корпус с колпаком',b,'zinc'),('Тарелка со штоком',union(cyl(20,2,8.1),cyl(5,13,10),tube(10,8,8,10.05)),'brass',(0,0,40)))
F.add(46,v43(),V43,ex=(0,0,300)); cl16=fast.clamp_band(17.2,w=9,t=1.0,ear=12,M=5)
for T,ang,e in((h0@Tr(0,0,11),0,(0,0,205)),(V43@Tr(0,0,-9)@Rx(180),0,(0,0,235))):
    F.add(48,cl16,T,ex=e)
    for t in cl16.info.get('at',[]): pass
CI=cl16.info
# ── крепление бака: стяжки, прокладки, балки, шпильки ──
BB=port(59,'бак болты'); fr,rr_=BB[:2],BB[2:]; XF,XR=fr[0][0,3],rr_[0][0,3]; ZF,ZR=fr[0][2,3],rr_[0][2,3]; ZT_=bz_+LZ/2; ZB_=bz_-LZ/2; tf_=4.0; WS=40.0
def strap50():
    """стяжка: полоса 40×4 с бортами вдоль бака, концы ступенькой опущены к консолям; y=0 — ось, z машины"""
    zb=ZT_+3.0; X=[(XF+20,ZF-tf_/2-.05),(XF-38,ZF-tf_/2-.05),(XF-50,zb+2),(XR+46,zb+2),(XR+34,ZR+tf_/2+.05),(XR-20,ZR+tf_/2+.05)]
    b=tf(ext(strip2(X,tf_,7),WS,-WS/2),frame((0,0,0),(0,-1,0),(1,0,0))); x0,x1=XR+62,XF-66
    be=[hull(box(x1-x0,9,1,at=((x0+x1)/2,y,zb+3),a='ccl'),box(x1-x0-8,4,1,at=((x0+x1)/2,y,zb+6.4),a='ccl')) for y in(-9,9)]      # два продольных зига
    return Part(diff(union(b,be),[cyl(14,60,z,n=24).translate((x,0,0)) for x,z in((XF,ZF-30),(XR,ZR-30))],[box(60,10,20,at=(XR,sg*(WS/2-1.2+5),ZR-5),a='ccl') for sg in(1,-1)]),'paint_black')      # задний конец на 1,2 мм уже с каждой стороны — ложится между рёбрами скоб рамы
x0,x1=bx_-LX/2+FLG_+70,bx_+LX/2-FLG_-70; g49=Part(union(ext(rect2(x1-x0,WS+8,2,((x0+x1)/2,0)),2.95,ZT_+.02),[box(x1-x0,2.4,9,at=((x0+x1)/2,sg*(WS/2+3),ZT_+.02),a='ccl') for sg in(1,-1)],[box(3,.9,8,at=(x,sg*(WS/2+4.5),ZT_+.5),a='ccl') for sg in(1,-1) for x in np.arange(x0+4,x1-3,8)]),'rubber')
ZU=ZB_-3.0; HBm=32.0
def beam53():
    """балка: короб из швеллера; верхняя полка у концов вырезана под гайку шпильки, дно и донышки приварены, стенки в частых вертикальных рифтах"""
    x0,x1=XR-26,XF+26; L=x1-x0; c=(x0+x1)/2; s=union(box(L-96,50,3.5,at=(c,0,ZU-3.5),a='ccl'),[box(L,3.5,HBm,at=(c,sg*23.25,ZU-HBm),a='ccl') for sg in(1,-1)],[box(3.5,50,HBm,at=(x,0,ZU-HBm),a='ccl') for x in(x0+1.75,x1-1.75)],[box(80,50,3.5,at=(x,0,ZU-HBm),a='ccl') for x in(x0+40,x1-40)],[box(3.5,46,HBm-5,at=(x,0,ZU-HBm+2),a='ccl') for x in(x0+50,x1-50)])
    s=union(s,[box(5,1.2,17,at=(x,sg*25.55,ZU-30.5),a='ccl') for x in np.arange(x0+52,x1-50,11) for sg in(1,-1)]); H=[cyl(14,HBm+10,ZU-HBm-5,n=24).translate((x,0,0)) for x in(XR,XF)]
    en=[box(3.5,43,HBm,at=(x,0,ZU-HBm),a='ccl') for x in(x0+1.75,x1-1.75)]; bt=[box(76.4,43,3.5,at=(x,0,ZU-HBm),a='ccl') for x in(x0+41.8,x1-41.8)]; pt_=[box(3.4,43,HBm-7.1,at=(x,0,ZU-HBm+3.55),a='ccl') for x in(x0+50,x1-50)]; PB='paint_black'
    return asm(('Швеллер с рифтами',diff(s,H,en,bt,pt_),PB),('Донышко торцевое',en,PB,lambda c: (30*np.sign(c[0]-(x0+x1)/2),0,0)),('Дно под шпильку',[diff(q,H) for q in bt],PB,(0,0,-30)),('Перегородка',pt_,PB,(0,0,-45)))
def pad52():
    x0,x1=XR+50,XF-50; return Part(union(box(x1-x0,54.4,2.95,at=((x0+x1)/2,0,ZU+.02),a='ccl'),[box(x1-x0,2.0,12,at=((x0+x1)/2,sg*26.2,ZU-9),a='ccl') for sg in(1,-1)]),'rubber')
nM=F.P(58); wM=F.P(57); HN=nM.info['h']; HW=wM.info['h']; Zlow=ZU-HBm; LR=353.0; rod=fast.stud(12,LR-70,b_in=70,b_out=45); sr,bm,p52=strap50(),beam53(),pad52()
for y in STR:
    Y=by_+y; T=Tr(0,Y,0); F.add(52,g49,T,ex=(0,0,300)); F.add(53,sr,T,ex=(0,0,360)); F.add(55,p52,T,ex=(0,0,-190)); F.add(56,bm,T,ex=(0,0,-290))
    for X,zt in((XF,ZF+4.0),(XR,ZR+tf_+.1)):
        zt2=zt+2*HN; F.add(58,nM,[Tr(X,Y,zt),Tr(X,Y,zt+HN)],ex=[(0,0,430),(0,0,455)]); B=Tr(X,Y,Zlow)@Rx(180); F.add(57,wM,B,ex=(0,0,-330)); F.add(58,nM,[B@Tr(0,0,HW),B@Tr(0,0,HW+HN)],ex=[(0,0,-350),(0,0,-372)])
        ztop=zt2+3.0; F.add(59,rod,Tr(X,Y,ztop-(LR-70)),ex=(0,0,-90))
F.port('стяжки бака',[Tr(X,by_+y,Zlow-HW-2*HN)@Rx(180) for y in STR for X in(XF,XR)],'нижние концы шпилек хомутов бака; стяжки поз. 50 идут на Y=745 и 995 (±25) над баком до консоли № 2, Z 757…824')
# ═════════════════ магистрали ═════════════════
ex0=np.array([0,0,60.])
NZ_,AX_,AY_=(0,0,-1),(1,0,0),(0,1,0); YW=lambda y,s=1: strap([(-1712.2,y,807),(-1712.2,y,779)],(-1698.9,y,793),(-1,0,0),AY_,side=s); PF_=lambda x,z: strap([(x,-490,715.8),(x,-503,715.8)],(x,-497,z),NZ_,AX_)      # держатели: стенка поперечины № 2, низ правого лонжерона
def line(row,A,B,via,r=32,ex=ex0,nut=(1,1),lead=26,st=()):
    P=route(A,None,B,None,via=via,r=r,lead=lead); t=tubeS(P,10,ZT if nut[0] else 0,ZT if nut[1] else 0)
    for q in st: t=t+q
    F.add(row,t,ex=ex); nuts(*[T for T,k in((A,nut[0]),(B,nut[1])) if k],ex=ex); return P
zT=float(SA[2,3]); xa,xr=float(SA[0,3]),float(SR[0,3]); LZ1=719.8
P48=line(51,SA,W(TT3,0),[(xa,692,zT),(-1943,692,zT),(-1943,572,zT),(-1943,572,LZ1),(-1943,432,LZ1),(-1943,432,807),(-1712.2,432,807)],r=26,ex=(0,0,150),st=[strap([(-1943,508,LZ1)],(-1943,508,725),NZ_,AY_),YW(330),YW(60),YW(-90)])
P47=line(50,SR,W(TT2,0),[(xr,664,zT),(-1972,664,zT),(-1972,572,zT),(-1972,572,LZ1),(-1972,404,LZ1),(-1972,404,779),(-1712.2,404,779)],r=26,ex=(0,0,190),st=[strap([(-1972,508,LZ1)],(-1972,508,725),NZ_,AY_,side=-1)])
P41=line(43,W(TT2,1),W(TT1,1),[(-1712.2,-270,779),(-1785,-270,779),(-1785,-270,715.8),(-1785,-503,715.8),(-985,-503,715.8),(-985,-461,715.8),(-985,-461,756),(-819.2,-461,756),(-819.2,-262,756),(-819.2,-262,795),(-740,-262,795),(-740,95,795),(-700,150,778),(-700,200,778)],r=20,st=[PF_(-1150,725),PF_(-1500,725),PF_(-1725,720.95),strap([(-819.2,-350,756)],(-814,-350,756),(-1,0,0),AY_),strap([(-740,-60,795)],(-750,-60,795),AX_,AY_)])
P66=line(69,W(TT3,1),VR,[(-1712.2,-302,807),(-1768,-302,807),(-1768,-302,715.8),(-1768,-490,715.8),(-1010,-490,715.8),(-1010,-460,715.8),(-1010,-460,790),(-985,-486,803),(-830.1,-486,803)],r=20)
P40=line(42,VF,MB,[(-830.1,-282,803),(-740,-282,803),(-715,-290,776)],r=20)
P36=line(38,MA,A36,[(-545,-290,776),(-490,-290,740),(-490,-290,700),(-490,-634,700),(-490,-634,float(A36[2,3]))],r=26,ex=(0,-160,0)); F.add(74,hyd.spiral_guard(P36,10,s0=60,s1=70),ex=(0,-160,0))
P61=line(64,A61,W(TT1,0),[A61[:3,3]+A61[:3,2]*30,E(168,228,eo(A61[:3,3])[2]+31),E(124,219,318),E(124,219,-8),(330,226,800),(-450,226,800),(-530,200,778)],r=20,ex=ev(0,150,40))      # над рычагом регулятора назад, вниз между подкачивающим насосом и электромагнитом, назад над левой опорой
Lp=path_len(P61); F.add(74,hyd.spiral_guard(P61,10,s0=760,s1=160),ex=ev(0,150,40))
# ── фильтр грубой очистки → подкачивающий насос: трубка из трёх отрезков, угольники без позиции ──
KI=port(11,'насос вход')[0]; TK_=frame(pt(KI,(0,0,2.5)),KI[:3,2],ev(-.82,.572,0)); XK=ev(0,140,30); F.add(34,EL,TK_,ex=XK); F.add(25,g25,[KI,KI@Tr(0,0,2.5+HE)],ex=[XK-(0,0,25),XK+(0,0,25)]); KO=TK_@OUT
# от фильтра под правым лонжероном, поперёк над карданным валом перед поперечиной № 1, вдоль левой стороны картеров над опорой, вверх снаружи электромагнита останова
GOe=GO@Tr(0,0,BI); go=pt(GOe,(0,0,7)); ko=eo(KO[:3,3])
PC=route(go,(-1,0,0),KO,None,via=[(-645,go[1],go[2]),(-645,go[1],700),(-645,-445,700),(-645,-445,748),(-645,242,748),(-560,242,748),(-500,242,800),(420,242,800),(505,229,800),E(116,289,-4),E(116,289,ko[2])],r=24,lead=30); Lc=path_len(PC); PCa=np.asarray(PC)
sl_=np.r_[0,np.cumsum(np.linalg.norm(np.diff(PCa,axis=0),axis=1))]; at_=lambda ax,v,m: float(next(sl_[k]+(v-PCa[k,ax])/(PCa[k+1,ax]-PCa[k,ax])*(sl_[k+1]-sl_[k]) for k in range(len(PCa)-1) if m(PCa[k]) and (PCa[k,ax]-v)*(PCa[k+1,ax]-v)<=0 and PCa[k,ax]!=PCa[k+1,ax]))
L1,L2=at_(1,130.,lambda q: abs(q[2]-748)<1),at_(0,60.,lambda q: abs(q[2]-800)<1); CUT=lambda a,b: hyd._trim(PC,a,Lc-b)      # стыки отрезков — на прямых участках
def bell(P,D=10):
    """раструб в начале отрезка: сюда вставлен и запаян конец предыдущей трубки"""
    P=np.asarray(P); u=unit(P[1]-P[0]); return tf(diff(union(cyl(13,16,0,c=.4),cyl(13,5,15.9,d2=10)),cyl(10.1,14,-1)),frame(P[0],u))
s1=eyes(CUT(0,L1),10,[feye(GOe,10,20.3)]); s2=hyd.tube_line(CUT(L1+.2,L2),10,ends=None,mat='zinc_white'); s3=hyd.tube_line(CUT(L2+.2,Lc+0.0),10,ends=None,mat='zinc_white')
mk=lambda t,P,x=(): Part(union(t.bodies[0][0]-tf(cyl(10.1,13,-1),frame(P[0],unit(np.asarray(P[1])-P[0]))),bell(P),*x),'zinc_white')
Pa=CUT(L1-13+.2,L2); Pb=CUT(L2-13+.2,Lc); s2=mk(hyd.tube_line(Pa,10,ends=None),Pa); s3=mk(hyd.tube_line(Pb,10,ends=None),Pb); s3=asm(('Трубка',s3-nip(KO) if False else Part([(s3.bodies[0][0]-nip(KO),'zinc_white')])),('Гайка накидная',nip(KO),'zinc',KO[:3,2]*-22)); XC=np.array([0,-160,0.])
F.add(38,s1,ex=XG+(0,-60,60) if False else XC); F.add(38,s2,ex=XC+(0,0,45)); F.add(38,s3,ex=XC+(0,0,90))
# ═════════════════ слив от форсунок к тройнику, трубки подогревателя ═════════════════
def small(P,A=None,ends=None): return P
NA,NB,NC=W(TT1,2),W(TT2,2),W(TT3,2); i4=eo(pt(eu(3),(0,0,hd/2)))
def capnut(T,ex): F.add(79,N12,T,ex=np.asarray(ex)+T[:3,2]*36)
P38=route(NA,None,pt(eu(3),(0,0,hd/2)),-lx,via=[(-600,268,778),(-556,268,790),(-500,234,813),(150,234,813),E(-262,274,60),E(-262,274,256),E(-262,160,262),E(-262,146,500),E(-250,i4[1],i4[2])],r=16,lead=20)      # от форсунки вниз у заднего торца, над стартером наружу, вниз и назад к тройнику
nn=lambda P,T: asm(('Трубка',Part([(P.bodies[0][0],'zinc_white')])),*([('Зиг',P.bodies[1][0],'zinc_white')] if False else []),('Ниппель',NP6.bodies[0][0].transform(np.asarray(T)[:3,:4]),'zinc',np.asarray(T)[:3,2]*-12))
F.add(40,nn(eyes(hyd._trim(P38,J6['zt'],0) if J6['zt']>0 else P38,6,[(eu(3),hd,18,10.3)]),NA),ex=ev(-60,140,120)); capnut(NA,(0,0,60))
P57=route(NB,None,(-2470,-430,762),(1,0,0),via=[(-1802,-180,779),(-1802,-445,779),(-1835,-496,752),(-2385,-496,752),(-2425,-430,762)],r=16,lead=20); t57=hyd.tube_line(hyd._trim(P57,max(0,J6['zt']),0),6,ends=(None,'bead'),mat='zinc_white'); sm6=lambda x,z: strap([(x,-496,752),(x,-485,752)],(x,-490,z),(0,0,1),AX_,D=6.,side=-1); F.add(60,nn(t57,NB)+sm6(-1950,730.)+sm6(-2300,735.1),ex=(0,-60,-20)); capnut(NB,(0,0,60))
F.port('фильтр подогревателя',frame((-2470,-430,762),(-1,0,0),(0,0,1)),'конец трубки Ø6 с зигом под шланг к фильтру поз. 30 рис. 84 (у правого лонжерона, перед осью подогревателя)',D=6)
PH=port(83,'топливо')[1]; ph=PH[:3,3]; yh=ph[1]+30
P58=route(NC,None,PH,None,via=[(-1818,-225,807),(-1818,-430,790),(-1850,-485,752),(-2335,-485,752),(-2375,-383,752),(-2600,-383,752),(-2640,-440,700),(-2640,-602,700),(-2640,-602,861),(-2722,-668,861),(ph[0],-668,861),(ph[0],yh,861),(ph[0],yh,ph[2])],r=14,lead=16)
F.add(61,nn(hyd.tube_line(hyd._trim(P58,max(0,J6['zt']),0),6,ends=None,mat='zinc_white'),NC),ex=(0,-60,-60)); capnut(NC,(0,0,60))
# ═════════════════ крепление ТНВД, штуцер маслопровода ═════════════════
MO=port(14,'масло')[0]; F.add(1,hyd.fitting(14,16),MO,ex=ev(-20,90,-20))
TP=port(2,'тнвд болты'); b120=F.P(2); ZC=97.0; F.add(2,b120,[T@Rx(180)@Tr(0,0,ZC) for T in(TP[0],TP[3])],ex=ev(170,0,0))
# ── винты и гайки хомутиков шланга ──
s49=F.P(49); n47=F.P(47)
for T,e in((h0@Tr(0,0,11),(0,0,205)),(V43@Tr(0,0,-9)@Rx(180),(0,0,235))):
    A=T@CI['at']; n=A[:3,2]; F.add(49,s49,A,ex=np.array(e)+n*26); F.add(47,n47,A@Tr(0,0,-CI['grip'])@Rx(180),ex=np.array(e)-n*22)
UP='1,2,3,4,5,6,7,8,9,10,11,12,14,15,16,18,19,21,22,23,24,26,27,28,29'; F.view=[dict(dir='100,14',ex=1.0,only=UP,crop=(0,0,1,.41)),dict(dir='45,28',ex=1.0,only=','.join(map(str,[25,30,34,35,36,37]+list(range(38,44))+list(range(45,80)))),crop=(0,.41,1,1))]
F.port('клапан электромагнитный',TV@frame((0,17,-80),(0,0,-1),(1,0,0)),'два вывода 6,3 катушки клапана поз. 65 (+Z — навстречу колодке)')
F.port('топливопроводы вд',[ENGINE@Tr(x,158,ZV) for x in(157,91,-121,-183)],'трубки высокого давления слева от головки: дальше всего наружу y=162, выше всего z=463 (оси двигателя)',D=7)
F.notes+=['Рис. 9: топливопроводы высокого давления идут слева от головки, как на чертеже: пары 1–2 и 3–4 стянуты колодками поз. 5 с накладками 28 и 27, трубки 3 и 4 проходят за фильтром тонкой очистки',
 'Рис. 9: по каталогу трубок поз. 36 — 4 шт., на чертеже одна: одна стоит между муфтой 37 и фильтром грубой очистки, три отрезка (раструб в раструб) образуют линию от фильтра под правым лонжероном, поперёк над карданным валом и вдоль левой стороны картеров к подкачивающему насосу',
 'Рис. 9: угольники без позиции (строка 34) поставлены на вход и выход подкачивающего насоса; штуцер поз. 30 — переходник М14/М10 под болт поз. 11 на входе фильтра грубой очистки',
 'Рис. 9: болты поз. 2 М10×120 вставлены спереди через крышку распределения и щит во фланец ТНВД (как на чертеже), в отверстия № 0 и 3 порта «тнвд болты»',
 'Рис. 9: магистрали от бака проходят под левым лонжероном, вдоль задней стенки поперечины № 2 (здесь оба тройника), под правым лонжероном и сквозь окно Ø60 поперечины № 1; электромагнитный клапан поз. 65 стоит на задней стенке поперечины № 1 на пластине с двумя винтами. Хомутов и кронштейна клапана в таблице рис. 9 нет: держатели (полоска вокруг трубки, лапка прихвачена к раме) примерно через полметра включены в состав трубок, пластина — в состав клапана; это допущение',
 'Рис. 9: трубка поз. 57 кончается зигом под шланг у правого лонжерона (фильтр подогревателя — рис. 84), поз. 58 проходит сквозь пол к патрубку подогревателя',
 'Рис. 9: размеры бака — по BOX fuel_tank (по чертежу он короче и выше); балки, стяжки и шпильки — по портам рамы и пропорциям чертежа; горловина Ø85 и пробка — по чертежу','Рис. 9: колонка забора поз. 62 ниже, чем на чертеже: между баком и фанерой пола 68 мм; клапан поз. 43 по той же причине стоит за баком, шланг поз. 42 за баком опускается и петлёй радиусом 42 мм подходит к клапану снизу']
F.save()
