"""Рис. 7 — масляный картер Д-245 с уплотнениями, масляный насос с приводом от коленвала, маслоприёмник, патрубок к фильтру.
Оси — двигателя (ENGINE); посадочные места берутся из портов рис. 2 (плоскость поддона z=0, лапы передней коренной крышки, прилив подвода масла)."""
import sys,os; sys.path.insert(0,os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from registry import *; from registry import HERE; import rot,inspect; from rot import gear,mate,oring; from sdf import *; from layout import *
F=Fig(7); F.base=ENGINE; TMP=os.path.join(HERE,'tmp','blok'); os.makedirs(TMP,exist_ok=True); YZ=PLANES['yz']
Q=lambda n: [t[:3,3] for t in port(2,n,F.base)]
#[размеры
ZP=BLOCK['pan']; G3=.8; ZT=ZP-G3; X0,X1=BLOCK['x0'],402.0; YR=160.0; YB=149.0; TF=10.0            # разъём, верх фланца поддона, концы, полуширина, ряд болтов, толщина фланца под болтами
ZS=-172.0; ZD=-292.0; RF,RR=85.0,97.0                                                                    # дно мелкой и глубокой части; радиусы прилива крышки распределения и опоры картера под уплотнения
MT=114.756/36; Z14,Z30=30,34; FX=(-18.,349.); FXC=(FX[0]+FX[1])/2; AZ=-(Z14+Z30)/2*MT; BZ=AZ-40.0; XG=(351.,371.)                          # привод: шестерня коленвала (рис. 4) z=30 → шестерня насоса z=34; оси ведущая и ведомая; плоскость шестерни
XR,XM,XF,XC=258.,304.,332.,344.                                                                         # насос: задний торец, начало и конец камеры шестерён, передний торец крышки
EAR_=[(281.,265.),86.,-77.]; OU=(318.,-44.,-122.); IN=(284.,14.,-180.); IB=[(12.,-21.),(-12.,21.)]; PL=(318.,12.); OUT=Q('подвод масла')[0]; OUB=Q('подвод масла болты'); HL=18.0; XB4=[(24.,AZ+26),(-24.,AZ+26),(24.,BZ-26),(-24.,BZ-26)]
#]размеры
with open(os.path.abspath(__file__),encoding='utf-8') as _f: CONST=_f.read().split('#[размеры')[1].split('#]размеры')[0]
Xf=lambda x,y=0,z=0: frame((x,y,z),(1,0,0),(0,1,0)); Xb=lambda x,y=0,z=0: frame((x,y,z),(-1,0,0),(0,1,0)); Dn=lambda x,y,z: frame((x,y,z),(0,0,-1),(1,0,0))
px=lambda c,x0,x1,r=0,rb=0: sprism(c,x1-x0,0,r=r,rb=rb).tf(Tr(x0,0,0)@YZ); cxs=lambda d,x0,x1,y=0,z=0,r=0: scyl(d,x1-x0,0,r=r).tf(Xf(x0,y,z)); ex_=lambda c,x0,x1: tf(ext(c,x1-x0),Tr(x0,0,0)@YZ); cx_=lambda d,x0,x1,y=0,z=0,n=None: tf(cyl(d,x1-x0,n=n),Xf(x0,y,z))
u2=lambda *a: CrossSection.batch_boolean([x for y in a for x in (y if isinstance(y,list) else [y])],OpType.Add); holes2=lambda P,d: u2([circ2(d,(float(p[0]),float(p[1])),n=20) for p in P])
def cast_(name,fn,**kw):
    """отливка с запоминанием в tmp/blok (ключ — текст функции и размеры)"""
    f=os.path.join(TMP,name+'_'+hashlib.md5((CONST+inspect.getsource(fn)+repr(kw)).encode()).hexdigest()[:10]+'.npz')
    if os.path.exists(f):
        with np.load(f) as d: return Manifold(Mesh(d['V'],d['F']))
    m=fn().cast(**kw); V,T=mesh_vf(m); [os.remove(os.path.join(TMP,q)) for q in os.listdir(TMP) if q.startswith(name+'_') and q.endswith('.npz')]; np.savez(f,V=V,F=T); return m
# ═════════ картер масляный ═════════
BP=Q('поддон болты')
SIDE=poly2(round_path2([(X0+1.2,90),(X0+2.5,-100),(-291,ZS+22),(-272,ZS+3),(-118,ZS-4),(-26,ZD),(357,ZD),(386,-150),(401.2,90)],[9,20,24,16,40,34,10,60,9],True)); TRAP=poly2([(-140.8,90),(-138.6,-82),(-134.5,-165),(-126,ZD),(126,ZD),(134.5,-165),(138.6,-82),(140.8,90)])      # вид сбоку (x,z) и поперечное сечение (y,z) наружной поверхности
def pan():
    """литой картер: глубокая часть спереди, мелкая сзади, фланец, по 4 наружных кармана с каждой стороны, торцевые стенки с дугами под уплотнения"""
    XZ=frame((0,0,0),(0,-1,0),(1,0,0)); W=6.5
    shell=lambda o,k: sinter(sprism(SIDE.offset(-o,JoinType.Round,2,48),300,-150).tf(XZ),px(TRAP.offset(-o,JoinType.Miter,3,48),-400,500),k=k)
    niche=lambda w,h,y0,y1: [sprism(slot2(h,w,90),y1-y0,0,r=4,rb=0).tf(frame((c,q*y0,ZT-34),(0,q,0),(1,0,0))) for c in CYL for q in(1,-1)]
    fl=sprism(rect2(X1-X0-.4,2*YR,12,((X0+X1)/2,0)),14,ZT-TF-1.5,r=0,rb=1.5)
    ends=[px(circ2(2*(RF+15))^rect2(300,200,0,(0,ZT-100)),379,X1-.2,2,2),px(circ2(2*(RR+15))^rect2(300,200,0,(0,ZT-100)),X0+.2,X0+20,2,2),*[sbox(30,46,34,6,at=(X1-15.2,q*137,ZT-31)) for q in(1,-1)],*[sbox(26,40,30,6,at=(X0+13.2,q*140,ZT-27)) for q in(1,-1)]]
    foot=sprism(rect2(FX[1]-FX[0]+6,256,24,(FXC,0)),6,ZD-.8,r=1.5,rb=0); body=sunion(sinter(shell(0,13),splane(ZT+3)),*niche(53,90,129,149.5),fl,*ends,foot,scyl(46,12,ZD-.8,r=1).mv(*PL),k=4)
    b=body.core(sunion(shell(W,9),*niche(43,80,122,143.6),k=4)).bake()
    keep=[px(circ2(2*(RF+14))^rect2(300,200,0,(0,ZT-100)),380,X1-.2),px(circ2(2*(RR+14))^rect2(300,200,0,(0,ZT-100)),X0+.2,X0+18.5)]
    return sunion(b,*keep,scyl(40,15,ZD).mv(*PL),k=4)
PN=cast_('pan',pan,res=3.0)
fins=[ext(rect2(FX[1]-FX[0] if abs(q)<11 else FX[1]-FX[0]-28,4.2,.8,(FXC,q*10.4)),13.5,ZD-13) for q in range(-11,12)]; keepout=cyl(49,40,ZD-20).translate((*PL,0)); PN=union(PN,[f-keepout for f in fins],cyl(46,13.5,ZD-13,c=1).translate((*PL,0)))
pc=[box(900,400,60,at=(50,0,ZT),a='ccl'),cx_(2*RF+1.0,370,X1+5),cx_(2*RF+12.7,384,392.4),cx_(2*RR+1.0,X0-5,X0+30),cx_(2*RR+12.7,X0+3.4,X0+11.8),box(30,400,300,at=(X1,0,-100),a='lcc'),box(30,400,300,at=(X0+.4,0,-100),a='hcc')]
pc+=[cyl(9,60,ZT-40,n=16).translate((x,y,0)) for x,y,_ in BP]+[cyl(17.4,26,ZT-TF-26,n=24).translate((x,y,0)) for x,y,_ in BP]+[tf(ellip,Tr(x,q*129.8,ZT-3)) for ellip in[Manifold.sphere(1,28).scale((15,6.4,15))] for x in(140,0,-140) for q in(1,-1)]+[cyl(14.9,60,ZD-20,n=24).translate((*PL,0))]+[box(12,6.8,6.8,at=(x,q*y,ZT+.1),a='cch') for x,y in((388.15,RF+3.15),(X0+7.55,RR+3.15)) for q in(1,-1)]
HE_=[(x,y,d) for x in(X0+9.1,X1-10.4) for y,d in((129.,6.6),(113.5,7.6))]      # по два отверстия без болтов в загнутых концах — как на чертеже поддона и прокладки 3
pc+=[cyl(d,16,ZT-15,n=16).translate((x,q*y,0)) for x,y,d in HE_ for q in(1,-1)]
PN=union(PN,[hull(box(17.2,36,8,at=(x,q*122,ZT),a='cch'),box(3,36,1,at=(x+(-6 if x<0 else 6),q*122,ZT-18),a='cch')) for x in(X0+9.1,X1-9.) for q in(1,-1)])      # широкие полки у торцов под эти отверстия
PN=max(diff(PN,pc).decompose(),key=lambda s:s.volume())
if __name__=='__main__' and '--pan' in sys.argv:
    from quick import show; print(PN.num_tri(),f'{time.time()-F.t0:.1f} с'); show([(PN,'paint_engine')],'tmp/blok/pan.png','44,37;-140,30;44,-35;90,0',size=2400); show([(PN,'paint_engine')],'tmp/blok/panc.png','90,15;60,35',cut='-y=0',size=2400); sys.exit()
# ═════════ прокладки и уплотнения поддона ═════════
_xy=[(float(x),float(y)) for x,y,_ in BP]
def g3():
    """прокладка одной стороны: внутренний край с выемками под карманы, загнутые концы к торцевым дугам"""
    c=u2(rect2(X1-X0-.6,YR-135,0,((X0+X1)/2,(YR+135)/2)),rect2(17.6,YR-98.4,0,(X0+9.1,(YR+98.4)/2)),rect2(20,YR-86.4,0,(X1-10.4,(YR+86.4)/2))); c=c.offset(14,JoinType.Round,2,24).offset(-14,JoinType.Round,2,24)-u2([slot2(44,26,0,(x,132.6)) for x in CYL],[circ2(24,(x,130.4)) for x in(140,0,-140)])
    c=c.offset(3,JoinType.Round,2,24).offset(-6,JoinType.Round,2,24).offset(3,JoinType.Round,2,24)^rect2(X1-X0-.4,2*YR,17,((X0+X1)/2,0)); return Part(ext(c-holes2([p for p in _xy if p[1]>0],9)-u2([circ2(d+.6,(x,y)) for x,y,d in HE_]),G3-.04),'paronite',kind='gasket',h=G3)
G3P=g3()
def seal(R,zc,w=7.9,h=6.2):
    """резиновое полукольцо прямоугольного сечения с головками на концах"""
    a0=math.degrees(math.asin(-zc/(R+h/2))); s=ex_(circ2(2*(R+h),n=120)-circ2(2*R,n=120),0,w)^ex_(sector2(400,180+a0,360-a0),-1,w+1)
    for q in(1,-1): p=((R+h/2)*math.cos(math.radians(a0))*q,zc); s=s+tf(cyl(h-.3,w+3.4,-(w+3.4)/2),Xf(w/2,p[0],p[1]-h/2))
    return Part(s,'rubber')
S2,S4=seal(RF+.05,ZT-.12),seal(RR+.05,ZT-.12)
# ═════════ пробка сливная ═════════
o8=oring(15.6,3.0); o8=Part([(b-box(40,40,9,at=(0,0,.36),a='cch'),m) for b,m in o8.bodies],kind='seal'); w9=Part(tube(30,16.3,4.6,c=.6)-cyl(22.2,2.62,-.01),'zinc'); p10=Part(union(hexp(24,12).translate((0,0,0)),cyl(26,2.6,0,c=.5),tf(fast.rod(16,1.5,20,c0=1.2),Tr(0,0,-24.6)),cyl(15.8,4.7,-4.68)),'zinc')
# ═════════ насос масляный ═════════
A=(0.,AZ); B_=(0.,BZ); P28=[(-31.5,AZ-2),(31.5,BZ+2)]; H2=CrossSection.batch_hull([circ2(60,A),circ2(60,B_)]); FL7=u2(CrossSection.batch_hull([H2,circ2(74,A,n=64),circ2(74,B_,n=64)]+[circ2(17,p) for p in XB4]),[circ2(14,p) for p in P28]).offset(5,JoinType.Round,2,24).offset(-5,JoinType.Round,2,24); XE=(EAR_[0][0]+EAR_[0][1])/2
def body():
    """корпус насоса: камера шестерён с фланцем, «восьмёрка» подшипников сзади, рука с двумя ушами к лапам коренной крышки, площадки нагнетания (вправо) и всасывания (вниз)"""
    o=[px(H2,XM-1.4,XF,2),px(FL7,XF-10,XF),px(u2(circ2(41,A),circ2(38,B_),rect2(27,40,0,(0,(AZ+BZ)/2))).offset(4,JoinType.Round,2,24).offset(-4,JoinType.Round,2,24),XR-1,XM+2,2),px(CrossSection.batch_hull([circ2(34,A),circ2(46,(0,BZ-2))]),XR+17,XM+2,3)]
    for q in(1,-1): o+=[sprism(CrossSection.batch_hull([circ2(25,(x,q*86)) for x in EAR_[0]]),17,-92.5,r=0,rb=2),ssweep([(XE,q*8,AZ-1),(XE,q*34,-97.5),(XE,q*60,-89),(XE,q*82,-85.5)],[(34,30,8),(28,21,6),(25,14,5),(25,13,5)],up=(1,0,0))]
    o+=[sprism(flange_outline([(0,-HL),(0,HL)],19,body=30,hull=True),24,-22,r=0,rb=0).tf(frame(OU,(0,-1,0),(1,0,0))),sprism(flange_outline(IB,19,body=33,hull=True),22,-20,r=0,rb=0).tf(frame(IN,(0,0,-1),(1,0,0))),stube([(IN[0],16,-176),(IN[0],27,-112)],32,flat=False),px(poly2([(-20,-178),(20,-178),(37,-150),(37,-116),(12,-104),(-12,-150)],8),IN[0]-15,XM+2),px(poly2([(8,-134),(37,-134),(37,-110),(8,-110)],5),IN[0]-6,XM+4)]
    return sunion(*o,k=4)
BD=cast_('oilpump',body,res=1.7); t8=7.1; OUT8=[frame((OU[0],OU[1],OU[2]+q*HL),(0,-1,0),(1,0,0)) for q in(1,-1)]; TI=frame(IN,(0,0,-1),(1,0,0)); IN8=[TI@Tr(*q) for q in IB]
bc=[box(40,300,300,at=(XF,0,-120),a='lcc'),box(40,300,300,at=(XR,0,-120),a='hcc'),box(70,60,30,at=(XE,86,EAR_[2]),a='ccl'),box(70,60,30,at=(XE,-86,EAR_[2]),a='ccl'),tf(box(49,66,30,a='ccl'),frame(OU,(0,-1,0),(1,0,0))),tf(box(96,90,30,a='ccl'),TI)]
bc+=[cx_(24,XR-1,XM+1,*A),cx_(20,XR-1,XM+1,*B_),cx_(48.5,XM,XF+1,*A),cx_(48.5,XM,XF+1,*B_),tf(cyl(16,38,-37,n=24),frame(OU,(0,-1,0))),tf(cyl(16,72,n=24),along((IN[0],16.,-182),(IN[0],27.,-112))[0]),cx_(15,IN[0],XM+1,21,OU[2]),ex_(rect2(16,13,4,(16,OU[2])),XM-9,XM+.5)]
bc+=[cyl(13,60,-120).translate((EAR_[0][0],q*86,0)) for q in(1,-1)]+[cyl(26,20,-112.5).translate((EAR_[0][0],q*86,0)) for q in(1,-1)]+[cyl(8,13,EAR_[2]-12,n=14).translate((EAR_[0][1],q*86,0)) for q in(1,-1)]+[cx_(9,XF-12,XF+1,*p,n=16) for p in XB4]+[cx_(17.2,XM-6,XF-10,*p) for p in XB4]+[cx_(6,XF-8,XF+1,*p,n=12) for p in P28]+[tf(cyl(t8,14,-13,n=14),T) for T in OUT8+IN8]
BD=max(diff(BD,bc).decompose(),key=lambda s:s.volume())
C27=Part(diff(ex_(FL7,XF+.05,XC),[cx_(24,XF-1,XC+1,*A),cx_(20,XF-1,XF+8.2,*B_)]+[cx_(t8,XF-1,XC+1,*p,n=16) for p in XB4]+[cx_(6,XF-1,XF+9,*p,n=12) for p in P28]),'cast_iron')
g24=gear(4,10,XF-XM-.1,20.0); g23=gear(4,10,XF-XM-.1,24.0); T23=mate(g24,g23,a=-90)
bs=lambda L: Part(tube(24,20.04,L,c=.8,ci=.8),'bronze'); b17,b29,b31=bs(XM-XR-.3),bs(XC-XF-.2),bs(XF-XM-.3)
v26=Part(cyl(20,108,c=1.5),'steel_bright'); a25=Part(cyl(20,XF+7.8-XR-1,c=1.2),'steel_bright'); s28=fast.pin(6,16,c=.8)
g30=gear(3,Z30,XG[1]-XG[0],20.0,helix=19.76,web=9,hub=(42,XG[1]-XG[0]+7,-5)); g30=g30
# ═════════ патрубок и маслоприёмник ═════════
P15=round_path([(OU[0],OU[1]-.8,OU[2]),(OU[0],-78.,OU[2]),(OUT[0],-84.,-150.),(OUT[0],OUT[1],OUT[2]-60.),(OUT[0],OUT[1],OUT[2]-G3)],[0,24,34,60,0]); ORf=frame((OUT[0],OUT[1],OUT[2]-G3),(0,0,1),OUB[0]-OUT); OLf=frame((OU[0],OU[1]-G3,OU[2]),(0,1,0),(1,0,0))
f1=flange([(-HL,0),(HL,0)],8,9,19,bore=15,body=29,hull=True,c=.8)
_so=pipe(P15,18.04,r=0,n=24); PP=asm(('Трубка',pipe(P15,18,15,r=0,n=24),'steel'),('Фланец к насосу',tf(f1,OLf@Rx(180)@Rz(90))-_so,'steel',(0,30,0)),('Фланец к блоку',tf(f1,ORf@Rx(180))-_so,'steel',(0,0,30))); g14=gasket([(-HL,0),(HL,0)],9,19,bore=17,body=29,hull=True,t=G3-.04)
ZI=IN[2]-G3
def intake():
    """маслоприёмник: литая колодка с двумя отверстиями, гнутая труба назад-вниз, наклонный колокол с сеткой у дна"""
    T=frame((IN[0],IN[1],ZI),(0,0,-1),(1,0,0)); fl=tf(flange(IB,9,9,19,body=33,hull=True,c=1),T); blk=tf(rbox(34,34,26,8,c=2),T)
    P=round_path([(IN[0]+4,IN[1],ZI-14.5),(212,12,ZI-15),(140,6,ZD+63),(120,5,ZD+45)],[0,60,40,0],step=9); E=P[-1]; d=unit(np.array([-.40,0,-1.])); TB=frame(E,d,(0,1,0)); sol=pipe(np.vstack([P[:-1],[E],[E+d*3]]),22,r=0,n=24); t=pipe(np.vstack([P[:-1],[E],[E+d*3]]),22,18,r=0,n=24)
    bell=tf(rev([(9.02,-4),(12.5,-4),(14,2),(27,8),(28.5,10),(28.5,18),(26.5,18),(26.5,10.6),(12.5,4),(11.02,2.5),(11.02,1),(9.02,1)],44),TB)-sol; mesh=tf(diff(cyl(52.9,1.2,14.6,n=40),[cyl(4.2,9,11,n=8).translate((6.4*i+3.2*(j%2),5.6*j,0)) for i in range(-5,6) for j in range(-4,5) if math.hypot(6.4*i+3.2*(j%2),5.6*j)<23.5]),TB); ring=tf(rev([(24.6,15.9),(26.45,15.9),(26.45,17.6),(24.6,17.6)],40),TB)
    s=union(fl,blk)-sol-tf(cyl(18,15,-.01,n=24),T); s=diff(s,[tf(union(cyl(9,60,-20,n=16),cyl(17.4,40,9.01)),T@Tr(*q)) for q in IB]); t=t-tf(cyl(18,15,-.01,n=24),T); v=lambda k: tuple(k*np.asarray(d))
    return asm(('Колодка с фланцем',s,'cast_iron',(35,0,0)),('Труба',t,'steel'),('Колокол',bell,'steel',v(35)),('Сетка',mesh,'steel_bright',v(60)),('Кольцо пружинное',ring,'spring',v(80))),T
I18,TI2=intake(); g19=gasket(IB,9,19,bore=21,body=33,hull=True,t=G3-.04)
if __name__=='__main__' and '--pump' in sys.argv:
    from quick import show; print(f'{time.time()-F.t0:.1f} с'); T=Xf(XM+.05,*A); show([(BD,'cast_iron'),C27,(g24,None,T),(g23,None,T@T23),(v26,None,Xf(264,*A)),(a25,None,Xf(XR+1,*B_)),(g30,None,Xf(XG[0],*A)),PP,I18,(G3P,None),S2,S4],'tmp/blok/pump.png','128,30;44,30;-60,20;90,-30',size=2400); show([(BD,'cast_iron')],'tmp/blok/pumpb.png','128,30;44,-20;-50,30;0,0',size=2000); sys.exit()
# ═════════ сборка ═════════
w8,w12=fast.spring_washer(8,'T'),fast.spring_washer(12,'OT'); w5=fast.washer(di=8.4,do=16,t=2); b25,b20,b12=fast.bolt(8,25),fast.bolt(8,20),fast.bolt(12,30); p11=fast.pin(8,22,c=1)
F.skip(1,'ASM',of=[5,14],note='поддон с пробкой'); F.skip(2,'ASM',of=[26,31,27,28,30,34]); F.skip(3,'ASM',of=[26,21,29]); F.skip(4,'ASM',of=[31,33])
F.add(5,Part(PN,'paint_engine',low=[(PN.simplify(.9),'paint_engine')]),ex=(0,0,-250)); F.add(7,G3P,[Tr(0,0,ZT+.02),Tr(0,0,ZP-.02)@Rx(180)],ex=(0,0,-115)); F.add(6,S2,Tr(384.2),ex=(250,0,-250)); F.add(8,S4,Tr(X0+3.6),ex=(-190,0,-190))
FB_=[Dn(x,y,ZT-TF) for x,y in _xy]; F.bolt_up([T for T in FB_ if T[0,3]<300],top=[(9,w5),(10,b25)],ex=(0,0,-262)); F.bolt_up([T for T in FB_ if T[0,3]>300],top=[(9,w5),(11,b25)],ex=(0,0,-262))
TP=Dn(PL[0],PL[1],ZD-13.02); F.add(12,o8,TP@Tr(0,0,-.35),ex=(0,0,-300)); F.add(13,w9,TP,ex=(0,0,-325)); F.add(14,p10,TP@Tr(0,0,4.62),ex=(0,0,-355))
E0=np.array([60.,0,-560.]); X_=lambda x=0,y=0,z=0: E0+(x,y,z)
F.add(26,BD,mat='cast_iron',ex=X_()); F.add(21,b17,Xf(XR+.2,*A),ex=X_(-62)); F.add(28,g24,Xf(XM+.05,*A),ex=X_(78)); F.add(27,g23,Xf(XM+.05,*A)@T23,ex=X_(78)); F.add(35,b31,Xf(XM+.15,*B_),ex=X_(42)); F.add(30,v26,Xf(264,*A),ex=X_(175)); F.add(29,a25,Xf(XR+1,*B_),ex=X_(165))
F.add(31,C27,ex=X_(300)); F.add(33,b29,Xf(XF+.15,*A),ex=X_(265)); F.add(32,s28,[Xf(XF-8,*p) for p in P28],ex=X_(330,0,-10)); F.add(34,g30,Xf(XG[0],*A),ex=X_(385))
F.bolt_up([Xb(XF-10,*p) for p in XB4],top=[(17,w8),(20,b20)],ex=X_(-45)); F.add(15,p11,[Tr(EAR_[0][1],q*86,EAR_[2]-11.9) for q in(1,-1)],ex=X_(0,0,48)); F.bolt_up([Dn(EAR_[0][0],q*86,-92.52) for q in(1,-1)],top=[(25,w12),(24,b12)],ex=X_(0,0,-22))
F.add(18,g14,[OLf@Rx(180)@Rz(90)@Tr(0,0,-G3+.02),ORf@Tr(0,0,.02)],ex=[X_(0,-60,0),X_(0,-120,45)]); F.add(19,PP,ex=X_(0,-120,0)); F.bolt_up([frame((OU[0],OU[1]-G3-8,OU[2]+q*HL),(0,-1,0)) for q in(1,-1)]+[Dn(p[0],p[1],ORf[2,3]-8) for p in OUB],top=[(17,w8),(16,b20)],ex=X_(0,-125,0))
F.add(23,g19,TI@Tr(0,0,.02),ex=X_(0,0,-45)); F.add(22,I18,ex=X_(0,0,-90)); F.bolt_up([TI2@Tr(*q)@Tr(0,0,9) for q in IB],top=[(17,w8),(20,b20)],ex=X_(0,0,-110))
# ═════════ посадочные места ═════════
F.port('привод насоса масляного',Xf(XG[0],*A),'ведомая шестерня насоса z=34, m=3, угол 19,76° правый, x 351…371; на коленвале под неё — шестерня z=30 левого наклона (240-1005033-01), ось коленвала выше на 102,0; гнездо зубьев совпадает при повороте по mate()',z=Z30,z_crank=Z14,m=3.,beta=19.76,x0=XG[0],x1=XG[1],a=-AZ)
F.port('слив масла',TP,'пробка сливная М16×1,5 (+Z вниз)',d=16.); F.port('низ поддона',[Dn(FXC,0.,ZD-13.),Dn(-160.,0.,ZS)],'нижние точки: глубокая часть x −26…357, дно z=−292, рёбра до −305; переход до x≈−118; мелкая x −300…−118, z≈−169…−176 — для подрамника, балки и тяг',z=[ZD-13.,ZS]); F.port('приёмник',frame((120,5,ZD+45),(-.37139,0,-.92848),(0,1,0)),'сетка маслоприёмника')
F.view=[dict(dir='44,37',ex=1.0,local=True,only='5,6,7,8,9,10,11,12,13,14',crop=(0,0,1,.57)),dict(dir='128,30',ex=1.0,local=True,only='15,16,17,18,19,20,21,22,23,24,25,26,27,28,29,30,31,32,33,34,35',crop=(0,.57,1,1))]
F.notes+=['Поддон — по продольному разрезу двигателя ПАЗ: глубокая часть спереди x −26…+357, дно z=−292, рёбра до −305; сзади мелкая z≈−172; скат между ними','Привод насоса: шестерни 30 (на коленвале) и 34 зуба, m=3, межосевое 102 — приняты по пропорциям чертежа','Насос: качающие шестерни m=4, z=10, ширина 28 — по пропорциям чертежа','Плоскость разъёма поддона — на оси коленвала (z=0), торцовые дуги с полукольцами 2 и 4 — полные полуокружности, как на чертеже','Отверстия фланцев нагнетательной трубки поз. 15 — через 36 мм, верхний фланец повёрнут на 52° к оси вала: проходит между коренной крышкой и щеками','Болты поз. 16 на чертеже длинные, по наименованию — М8×20: так и поставлены']
F.save()
