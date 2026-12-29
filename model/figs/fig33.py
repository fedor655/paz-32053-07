"""Рис. 33 — колёса: шина 8,25R20 с камерой, ободной лентой и вентилем, бортовое кольцо, диск с ободом 6,0-20, декоративные колпаки с кронштейнами, удлинители вентилей.
Оси колеса: Z — в сторону выпуклости диска, начало — середина обода, X — к дороге; привалочные плоскости диска z=131 и z=140."""
import sys,os; sys.path.insert(0,os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from registry import *; from sdf import *; from hyd import *; from layout import *
F=Fig(33); RAD=math.radians; pol=lambda r,a,z=0.: (r*math.cos(RAD(a)),r*math.sin(RAD(a)),z)
P34=port(34,'диск колеса',F.base); ZIN,ZOUT=131.,140.; FI=108.                       # угол вентиля от направления к дороге
down=lambda T: frame(T[:3,3],T[:3,2],(0,0,-1))
MF=[down(t) for t in P34[:2]]; MR=[down(t) for t in P34[2:]]                           # плоскости прилегания дисков
WF=[t@Tr(0,0,-ZIN) for t in MF]; WI=[t@Tr(0,0,-ZIN) for t in MR]; WO=[t@Tr(0,0,9+ZOUT)@Rx(180) for t in MR]      # передние; задние внутренние; задние наружные (перевёрнуты)
SB=port(59,'запасное колесо болты',F.base); c0=np.mean([t[:3,3] for t in SB],0); ZS=port(35,'запасное колесо',F.base,default=[Tr(0,0,c0[2])])[0][2,3]; SPARE=frame((c0[0],c0[1],ZS-ZOUT-.05),(0,0,1),pol(1,90-22.5))      # запасное — горизонтально, выпуклостью диска к балке
# ═════════ обод с диском ═════════
RIM=[(246.8,70),(255.5,70),(256.5,66),(253.5,61),(250.5,59),(250.5,54),(254,50),(254,-69),(258,-75),(276,-77),(284,-80),(287,-85),(284,-90),(279,-89),(274,-84.5),(262,-83.5),(254,-82),(248,-76),(246.8,-70)]
RING=[(250.9,54.4),(250.9,58.8),(253.8,61.4),(256.9,66.2),(257.4,71),(262,83),(274,84.5),(279,89),(284,90),(287,85),(284,80),(276,77),(264,75.5),(260.5,70),(259,58),(256.5,51.5),(254.4,50.6)]
WIN=[180-72*i for i in range(5)]                                                         # пять окон диска, симметрично вертикали
def disc():
    rim=rev(RIM,120); d=rev([(246.85,40),(246.85,86),(243.5,108),(208,138.5),(165,140),(110.6,140),(110.6,131),(160,131),(203,131),(234,105),(237.6,84),(237.6,40)],120)
    win=[tf(ext(hull2,60,96),Rz(a)) for a in WIN for hull2 in[CrossSection.batch_boolean([CrossSection.batch_hull([CrossSection.circle(28,40).translate((206*math.cos(RAD(q+d)),206*math.sin(RAD(q+d)))) for d in(0,4)]) for q in range(-12,12,4)],OpType.Add)]]
    emb=[tf(rev([(0,0),(17,0),(14.2,1.6),(0,1.6)],24),Tr(*pol(137.5,22.5+45*i,138.5))) for i in range(8)]
    cut_=lambda s: diff(s,win,[tf(cyl(20.6,60,110),Tr(*pol(137.5,22.5+45*i))) for i in range(8)],[tf(rev([(10.2,139),(11.6,140.01),(0,140.01),(0,139)],20),Tr(*pol(137.5,22.5+45*i))) for i in range(8)],slot,Manifold.cylinder(60,4.55,-1,16).translate(pol(184,-80,110)),cyl(11,60,110).translate(pol(184,80)))
    slot=tf(ext(slot2(44,16),40,235),frame((0,0,0),pol(1,FI),(0,0,1))); rim=rim-slot; d=cut_(d)-rim
    weld=torus(2*246.6-10,3.0,40.2,n=120,m=8)                                             # шов диска с ободом
    return asm(('Обод',rim,'paint_wheel'),('Диск',d+(weld-union(rim,d)),'paint_wheel',(0,0,160)),proxy=rim+d)
DISC=disc()
bead=rev(RING,120); bead=diff(bead,tf(box(60,5,60,(265,0,40),a='ccl'),Rz(-60)),[tf(box(9,26,9,(285,0,85),a='ccl'),Rz(a)) for a in(-50,-70)]); BEAD=Part(bead,'paint_wheel')
# ═════════ шина с камерой, лентой и вентилем ═════════
OUT=[(487,-58),(487,58),(484.5,74),(479,89),(469,101),(440,111),(412,116),(388,118),(362,116.5),(335,111),(312,101),(298,91),(291,82),(288.2,77.4)]
def tyre(cut):
    seat=[(277,76.3),(265,75.3),(261,70),(259.6,60),(257,52),(254.6,47)]; seat_=[(254.6,-47),(254.4,-66),(258.6,-74.6),(276,-76.7)]
    inn=[(257,40),(270,46),(288,60),(325,92),(362,104),(400,106),(430,101),(450,87),(457.5,64),(458.5,0)]
    prof=OUT+seat+inn+[(r,-z) for r,z in inn[::-1][1:]]+seat_+[(r,-z) for r,z in OUT[::-1][:-2]]
    N=96; s=rev(prof,N); cut_=[]; nz=36                                                  # nz — периодов рисунка протектора
    for z0,amp,w,ph in((-34,6,9,0),(34,6,9,1),(0,7,8,0)):
        P=np.array([(481.5*math.cos(2*pi*i/(2*nz)),481.5*math.sin(2*pi*i/(2*nz)),z0+amp*(1 if (i+ph)%2 else -1)) for i in range(2*nz)]); V=[]
        for sr,sz in((-6.5,-w*.36),(-6.5,w*.36),(8,w*.62),(8,-w*.62)): q=P.copy(); q[:,:2]*=(481.5+sr)/481.5; q[:,2]+=sz; V.append(q)
        V=np.vstack(V); M_=2*nz; Fc=[]
        for a in range(4):
            b=(a+1)%4
            for i in range(M_): j=(i+1)%M_; Fc+=[(a*M_+i,b*M_+i,b*M_+j),(a*M_+i,b*M_+j,a*M_+j)]
        m=mesh_solid(V,np.array(Fc),'канавка'); cut_.append(m if m.volume()>0 else mesh_solid(V,np.array(Fc)[:,::-1],'канавка'))
    lug=[]
    for i in range(nz):
        for sg in(1,-1): lug.append(tf(hull(box(16,9,1,(480,0,sg*44),a='ccc'),box(16,13,1,(486,0,sg*110),a='ccc'),box(22,13,1,(474,0,sg*110),a='ccc')),Rz(360/nz*(i+(.5 if sg>0 else 0))+2.5)))
    for i in range(2*nz):                                                                   # ламели на средних рёбрах
        lug.append(tf(box(12,2.2,17,(484,0,(17 if i%2 else -17)),a='ccc'),Rz(180/nz*i+1.5)))
    s=diff(s,cut_,lug)
    ribs=[rev([(r-1.2,zz(r)-1),(r+1.2,zz(r)-1),(r+.7,zz(r)+1.1),(r-.7,zz(r)+1.1)],N) for r in(318,419)]; ribs+=[q.mirror((0,0,1)) for q in ribs]
    T=[]
    for txt,a0,h in(('8,25R20',90,30),('ВСЕСЕЗОННАЯ',-90,17),('130/128K',0,17),('TUBE TYPE',180,17)):
        t=text3d(txt,h,7,arc=2*(376 if h>20 else 366)); T.append(tf(t,Rz(a0-90)@Tr(0,0,111.5)))
    T=union(T)^rev([(340,100),(410,100),(410,119.3),(388,120.2),(362,118.7),(340,114)],N); T=T.simplify(.2); s=union(s.simplify(.12),ribs,T,tf(T,Rx(180)))
    tube_=rev([(262,-38),(262,38),(292,60),(328,88),(362,101),(400,103),(428,98),(446,85),(454,62),(455,0),(454,-62),(446,-85),(428,-98),(400,-103),(362,-101),(328,-88),(292,-60)],48); in_=rev([(265,-36),(265,36),(294,57),(329,85),(362,98),(400,100),(427,95),(444,83),(451,61),(452,0),(451,-61),(444,-83),(427,-95),(400,-100),(362,-98),(329,-85),(294,-57)],48)
    flap=rev([(254.6,-45),(254.6,45),(261.4,41),(261.4,-41)],72)
    if cut: K=box(300,700,700,(WZ-.0,0,0),a='lcc'); s=s-K
    return s,tube_-in_,flap
zz=lambda r: float(np.interp(r,[p[0] for p in OUT[::-1]],[p[1] for p in OUT[::-1]]))
def valve(kind):
    """вентиль с обрезиненной пяткой: 'in' — короткий, к диску; 'out' — к открытой стороне обода, с колпачком"""
    s=1 if kind=='in' else -1; p=[pol(268,FI,0),pol(234.5,FI,0),pol(234.5,FI,s*(20 if kind=='in' else 66))]; b=pipe(round_path([(x,y,z) for x,y,z in p],[0,7,0]),8.6,r=0,n=14); e=np.array(p[2]); T=frame(e,(0,0,s),pol(1,FI))
    b=union(b,tf(union(fast.rod(8.2,1.0,11).translate((0,0,-1)),hexp(12,5).translate((0,0,-16))),T)); heel=tf(cyl(30,4)+cyl(15,17),frame(pol(262.5,FI,0),pol(-1,FI),(0,0,1)))-b; o=[('Вентиль',b,'brass',tuple(np.array(pol(-60,FI)))),('Пятка вентиля',heel,'rubber',tuple(np.array(pol(-25,FI))))]
    if kind=='out': o.append(('Колпачок вентиля',tf(diff(cyl(11,13,2,c2=1.5),cyl(8.3,9,1)),T),'plastic_black',tuple(np.array(pol(-60,FI))+[0,0,-30])))
    return o
tc,tubeb,flap=tyre(True); tw,_,_=tyre(False); hole=tf(cyl(15.4,60),frame(pol(300,FI,0),pol(-1,FI),(0,0,1)))+tf(cyl(30.3,4.3,-.15),frame(pol(262.5,FI,0),pol(-1,FI),(0,0,1))); flap=max((flap-hole-tw).decompose(),key=lambda q:q.volume()); tubeb=tubeb-hole
def wheel(t,kind): return asm(('Покрышка',t,'rubber'),('Камера',tubeb,'hose',(0,0,-260)),('Ободная лента',flap,'rubber_grey',(0,0,-420)),*[(n,b,m,tuple(np.array(v)+[0,0,-260])) for n,b,m,v in valve(kind)],proxy=t)
TA,TB,TS=wheel(tc,'in'),wheel(tc,'out'),wheel(tw,'in')
ALLW=[(w,TA,(0,0,0)) for w in WF]+[(w,TA,(0,0,0)) for w in WI]+[(w,TB,(0,0,0)) for w in WO]
def put(w,t,e_disc,e_t,e_r):
    r=w[:3,:3]; F.add(3,DISC,w,ex=r@np.array([0,0,e_disc])); F.add(1,t,w,ex=r@np.array([0,0,e_t])); F.add(2,BEAD,w,ex=r@np.array([0,0,e_r]))
# разборка колеса: сначала разрезное кольцо в сторону выпуклости диска (+Z), за ним шина, обод с диском остаётся
for w in WF: put(w,TA,60,330,560)
for w in WI: put(w,TA,-560,-290,-60)
for w in WO: put(w,TB,-760,-500,-260)      # перевёрнуто: минус — наружу машины
put(SPARE,TS,-300,-20,210)
# ═════════ колпаки: лист 2,4 мм — восемь спиц, окна, четыре гнезда под болты ═════════
def cap(R,H,Rs,Rc,Rp,zp,dep,t=2.4):
    """оболочка: наружное тело минус внутреннее; окна между спицами и гнёзда болтов — штампованные карманы со скосом стенок"""
    U=np.array([0,.12,.25,.4,.55,.7,.82,.91,.97,1.]); prof=lambda o: [(0,0 if not o else -1),(R-o,0 if not o else -1)]+[(Rs+(R-o-Rs)*u,(H-o)*math.sqrt(max(0,1-u**2.4))) for u in U[::-1]]+[(0,H-o)]
    T8=math.tan(RAD(22.5)); yl=lambda x: x*T8-23/math.cos(RAD(22.5)); x0,x1=Rc+7,(Rs-5)*.955
    o=CrossSection.batch_hull([circ2(24,(x0+12,q*max(.5,yl(x0+12)-8))) for q in(1,-1)]+[circ2(16,(x1-8,q*(yl(x1-8)-8))) for q in(1,-1)]+[circ2(12,((Rs-11)*math.cos(RAD(a)),(Rs-11)*math.sin(RAD(a)))) for a in(-9,0,9)])
    J=JoinType.Round; body=[]
    for d,extra in((0,0),(t,t)):
        rec=hull(ext(o.offset(1.5+d,J),.1,H+6),ext(o.offset(-6+d,J),.1,H-dep-extra)); poc=cyl(31+2*d,H+6-zp+extra,zp-extra,37+2*d,n=32)
        body.append(diff(rev(prof(d),128),[tf(rec,Rz(22.5+45*k)) for k in range(8)],[tf(poc.translate((Rp,0,0)),Rz(90*k)) for k in range(4)]))
    b=o.offset(-6,J).bounds(); a_,b_=(b[2]-b[0])/2-8,(b[3]-b[1])/2*.66; el=CrossSection.circle(1,40).scale((a_,b_)).translate(((b[0]+b[2])/2+2,0))
    lip=[tf(diff(ext(el.offset(2,J),4,H-dep-t-4+.1),ext(el,60,H-dep-40)),Rz(22.5+45*k)) for k in range(8)]
    s=diff(body[0]-body[1],[tf(ext(el,60,H-dep-40),Rz(22.5+45*k)) for k in range(8)],[cyl(9,60,zp-40).translate(pol(Rp,90*k)) for k in range(4)])+union(lip)+tube(2*R,2*R-2*t,6.1,-6,n=128)
    return Part(s.simplify(.08),'paint_grey')
CF=dict(R=253.,H=95.,Rs=200.,Rc=102.,Rp=180.,zp=72.,dep=24.); CR=dict(R=240.5,H=70.,Rs=175.,Rc=93.,Rp=163.,zp=48.,dep=19.); CAPF,CAPR=cap(**CF),cap(**CR)
JF=[frame((t[0,3],math.copysign(1143,t[1,3]),t[2,3]),t[:3,2],(0,0,1)) for t in MF]; JR=[frame((t[0,3],math.copysign(1158,t[1,3]),t[2,3]),t[:3,2],(0,0,1)) for t in MR]      # оси колпаков: X вверх
wn=lambda T: fast.nut(8,kind='weld',m=6.5,mat='zinc').tf(T)
def arm(P,w,hole_r,zh):
    """отогнутая полоса 3 мм в плоскости XZ с закруглённым концом и приварной гайкой М8 с тыла; конец полосы — у hole_r"""
    s=on('xz',ext(strip2([(p[0],p[2]) for p in P],3,3),w,-w/2)); e=ext(slot2(500,w,0,(hole_r+w/2-250,0)),600,-300); return diff(s^e,cyl(9,60,zh-30).translate((hole_r,0,0)))
b16,b25,w8,w8T=F.P(7),F.P(9),F.P(6),F.P(10)
def arms(P,w,hr,z): 
    st=[tf(arm(P,w,hr,z),Rz(90*i)) for i in range(4)]; nt=[wn(Rz(90*i)@Tr(hr,0,z-1.5)@Rx(180)) for i in range(4)]; return st,nt
# ── передний кронштейн: кольцо на четырёх болтах крышки ступицы, лапы ступенькой наружу ──
SL=8.0; HC=[frame(T[:3,3],T[:3,2],(0,0,1)) for T in port(34,'ступица колпак',F.base)]; HB=port(34,'ступица колпак болты',F.base); zr=3.52+SL; off=1143-1165.
def brF():
    zh=off+CF['zp']-2.4-1.6; st,nt=arms([(60,0,zr+1.5),(77,0,zr+1.5),(84,0,zh),(212,0,zh)],28,CF['Rp'],zh); H_=[cyl(8.8,30,zr-10).translate(pol(66,90*i)) for i in range(4)]+[cyl(15,30,zr+3.02).translate(pol(66,90*i)) for i in range(4)]; ring_=diff(tube(155,113,3,zr),H_); st=[diff(a,H_,tube(155.1,113,3.02,zr-.01),cyl(113,60,zr-20)) for a in st]
    return asm(('Кольцо',ring_,'zinc'),('Лапа',st,'zinc',('r',60)),('Гайка приварная',nt,'zinc',('r',60,-40)),proxy=union(ring_,st))
BF=brF(); sleeve_=Part(tube(15,8.6,SL,c=.6),'zinc',h=SL)
e=lambda T,z: T[:3,:3]@np.array([0,0,float(z)])
for T,J in zip(HC,JF):
    F.add(11,BF,T,ex=e(T,830)); F.add(8,CAPF,J,ex=e(J,1160))
    for t in HB:
        if (t[1,3]>0)!=(T[1,3]>0): continue
        F.add(12,sleeve_,t,ex=e(t,750)); F.add(10,w8T,t@Tr(0,0,SL+3.02),ex=e(t,910)); F.add(9,b25,t@Tr(0,0,SL+3.02+w8T.info['h']),ex=e(t,960))
def capbolts(Js,C,z0):
    for J in Js:
        for i in range(4): t=J@Tr(*pol(C['Rp'],90*i,C['zp']+.03)); F.add(6,w8,t,ex=e(J,z0)); F.add(7,b16,t@Tr(0,0,w8.info['h']),ex=e(J,z0+45))
capbolts(JF,CF,1230)
# ── задний кронштейн: чашка в центре, четыре лапы к колпаку и две ноги под гайки колеса ──
FT=port(34,'колпак задний лапы',F.base); zc=1110.-1158; zf=933.03-1158
def brR():
    zh=CR['zp']-2.4-1.6; st,nt=arms([(30,0,zc+1.5),(52,0,zc+1.5),(126,0,zh),(192,0,zh)],28,CR['Rp'],zh); L=[(30,0,zc-1.55),(103.5,0,zc-1.55),(103.5,0,zf+1.5),(168,0,zf+1.5)]
    leg=on('xz',ext(strip2([(p[0],p[2]) for p in L],3,5),34,-17))^ext(slot2(400,34,0,(137.5+19-200,0)),600,-400); leg=diff(leg,cyl(20.8,20,zf-5).translate((137.5,0,0))); cup=union(cyl(104,3,zc,c2=.8),tube(104,98,9,zc-9))
    A0=[math.degrees(math.atan2(*(np.linalg.inv(JR[0])@t)[1::-1,3])) for t in FT[:2]]; st=[a-cup for a in st]; legs=[diff(tf(leg,Rz(a)),cup,st) for a in A0]; return asm(('Чашка',cup,'zinc'),('Лапа',st,'zinc',('r',60)),('Нога под гайки колеса',legs,'zinc',('r',30,-60)),('Гайка приварная',nt,'zinc',('r',60,-40)),proxy=union(cup,st,legs))
BR=brR()
for J in JR: F.add(4,BR,J,ex=e(J,1090)); F.add(5,CAPR,J,ex=e(J,1390))
capbolts(JR,CR,1460)
# ═════════ удлинители вентилей внутренних задних колёс, кронштейн на наружном диске ═════════
def extension():
    a=pol(234.5,FI,20.); P=round_path([a,pol(234.5,FI,38),pol(231.9,FI,46),pol(231.9,FI,101),pol(218,FI,118),pol(205.3,FI,126),pol(205,FI,138)],[0,8,8,5,8,7,0]); T0=frame(a,(0,0,1),pol(1,FI)); T1=frame(pol(205,FI,150),(0,0,1),pol(1,FI)); L=path_len(P)
    body=pipe(P,8.8,r=0,n=14); fem=tf(diff(union(hexp(13,10),cyl(11,17,1)),cyl(8.5,12.5,-1)),T0); fer=[tf(cyl(12.4,10,-22),T1)]; male=tf(union(hexp(13,5).translate((0,0,-13)),fast.rod(10,1.0,29,c1=.8).translate((0,0,-8))),T1)
    k=tf(cyl(8.5,12.5,-1),T0); sh=[fem]+[union(fer,male)]; b_=body-k; return asm(('Рукав',diff(b_,sh),'hose'),('Наконечник к вентилю',fem,'brass',(0,0,-40)),('Наконечник с резьбой',union(fer,male),'brass',(0,0,40)),proxy=union(body-k,tf(cyl(9.1,29,-8)+cyl(12.4,14,-22),T1),fem))
EXT=extension(); n12=fast.nut(10,1.0,S=14,m=5,mat='zinc'); b10=F.P(16); K1,K2=np.array(pol(205,FI,ZOUT+9.03)),np.array(pol(184,80,ZOUT+9.03))
def br13():
    """полоса: узкий верх с отверстием под резьбу удлинителя, уширенный низ под болт диска, выштампованный зиг"""
    u=unit(K1-K2); Tm=frame(K2,(0,0,1),u); d=float(np.linalg.norm(K1-K2)); s=ext(CrossSection.batch_hull([circ2(24,(d,0)),circ2(24,(20,0))])+CrossSection.batch_hull([circ2(26,(26,0)),rect2(8,34,3,(-13,0))]),3); s=s+hull(box(40,5,.1,(d*.55,0,2.9),a='ccl'),box(36,2,1.6,(d*.55,0,3),a='ccl'))
    s=s+hull(box(3,34,3,(-17,0,0),a='ccl'),box(3,14,2.9,(-24,0,.05),a='ccl')); return Part(tf(diff(s,cyl(10.5,20,-5).translate((d,0,0)),cyl(10.6,20,-5)),Tm),'zinc')
B13=br13(); 
for w in WI:
    F.add(15,EXT,w,ex=e(w,150)); F.add(14,B13,w,ex=e(w,1010)); t=w@Tr(*K1); F.add(13,n12,[t@Tr(0,0,-5.05),t@Tr(0,0,3.03)],ex=[e(w,900),e(w,1060)]); F.add(16,b10,w@Tr(*K2)@Tr(0,0,3.02),ex=e(w,1090))
# ═════════ порты ═════════
F.port('запасное колесо',SPARE@Tr(0,0,ZOUT),'верхняя привалочная плоскость диска запасного колеса, +Z вверх; центральное отверстие Ø221, 8 отверстий Ø20,6 на Ø275',D=221,Dc=275,d=20.6)
F.port('вентиль',[w@Tr(*pol(234.5,FI,29.)) for w in WF]+[w@Tr(*K1)@Tr(0,0,21) for w in WI]+[w@Tr(*pol(234.5,FI,-79.))@Rx(180) for w in WO],'концы вентилей: передние, задние внутренние (с удлинителем), задние наружные')
F.view=[dict(dir='135,28',ex=1.0)]
F.notes+=['Рис. 33: шина 8,25R20 Ø974×236, рисунок протектора «всесезонный» (дорожка с тремя зигзаг-канавками и плечевыми пазами); всё ниже дороги Z=0 срезано','Рис. 33: способ крепления заднего кронштейна колпака по чертежу не читается: приняты две ноги под гайки колеса','Рис. 33: 7-е колесо — запасное, горизонтально под полом, диск вплотную к балке рис. 59']
F.save()
