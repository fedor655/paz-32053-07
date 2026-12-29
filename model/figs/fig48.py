"""Рис. 48 — передние тормозные камеры тип 20: корпус, фланец со шпильками, шток с диском, пружина, мембрана, крышка, хомуты, вилка.
Оси камеры: z=0 — плоскость кронштейна рис. 41, +Z — из кронштейна в камеру, X — вверх (ось шпилек), шток выходит в −Z."""
import sys,os; sys.path.insert(0,os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from registry import *; from layout import *; import rot
F=Fig(48)
# ── размеры: от плоскости кронштейна до оси пальца, толщина стенки кронштейна, окно под чехол ──
info=ports(41)['камера']; ZP=-float(info['l_f']); BR=60.3; DW=float(info['D_f'])
TB=max(-(m^cyl(21,60,-40).translate((BR,0,0))).bounding_box()[2] for u,T,m in placed(41,[43],port(41,'камера')[0]))+.03      # толщина кронштейна под гайками — по готовому телу
R=81.0; ZM=58.0; t=2.5                                          # радиус зажатой кромки, её средняя плоскость, толщина листа
hh=lambda r: 2+(R-r)*.25                                       # полутолщина клиновой кромки мембраны на радиусе r
def phase(p,q,T=None,n=12):
    """довернуть деталь p вокруг оси Z так, чтобы витки её резьбы легли во впадины детали q (T — место q в осях p)"""
    b=q.bodies[0][0] if T is None else tf(q.bodies[0][0],T); a=p.bodies[0][0]; return p.tf(Rz(min((360*i/n for i in range(n)),key=lambda w:(a.rotate((0,0,w))^b).volume())))
def turn(p,q,T,n=24):
    """рамка T детали p, довёрнутая вокруг своей оси так, чтобы резьба p легла во впадины резьбы q"""
    b=tf(q.bodies[0][0],inv(T)); a=p.bodies[0][0]; return T@Rz(min((360*i/n for i in range(n)),key=lambda w:(a.rotate((0,0,w))^b).volume()))
def fillet2(pts,r):                                            # скругление ломаной эскиза; r — список по вершинам
    return [tuple(q) for q in np.asarray(round_path([(a,b,0) for a,b in pts],r))[:,:2]]
# ═════ 11 корпус ═════
def body(Ro,R,ZM,t,holes,dc,ds):
    """чашка z=0…: дно с отверстиями, стенка, отогнутая наружу кромка под хомут"""
    zr=lambda r: ZM-hh(r)-.03
    P=fillet2([(0,t/2),(Ro-t/2,t/2),(Ro-t/2,zr(Ro-t/2)-t*.516),(R+3,zr(R+3)-t*.516)],[0,4,3,0])
    s=Manifold.revolve(strip2(P,t)^rect2(2*R,900),72)
    s=s-rev([(0,-1),(dc/2,-1),(dc/2,t+1),(0,t+1)],40); s=drill(s,holes,ds)
    return s
at2=[Tr(q*BR,0,0) for q in(1,-1)]
DC=DW-6.5                                                      # отверстие под чехол
F_body=Part(body(75,R,ZM,t,at2,DC,12.6),'paint_black')
# ═════ 10 фланец с двумя приваренными шпильками М12 ═════
def flange(tk,half,z0,dc,lip,M,Pp,zt,bs,zth):
    """ромбовидная плита: шпильки по диагонали; z0 — низ плиты, lip=(Ø,глубина) — гнездо буртика чехла, zt — конец шпилек, zth — начало резьбы"""
    pl=CrossSection.batch_hull([circ2(2*(half-bs+.2),(q*bs,0),32) for q in(1,-1)]+[circ2(34,(0,q*(half-19)),40) for q in(1,-1)])
    s=hull(ext(pl.offset(-2),.02,z0),ext(pl,tk-3,z0+2),ext(pl.offset(-1),.02,z0+tk-.02)); s=diff(s,cyl(dc,60,-5,n=48),cyl(lip[0],lip[1]+5,z0-5,n=48),rev([(0,z0+tk-1),(dc/2,z0+tk-1),(dc/2+1.5,z0+tk+.5),(0,z0+tk+.5)],48))
    st=[]
    for q in(1,-1):
        b=union(cyl(M,abs(zth)+z0+tk,zth,n=28),cyl(M*1.55,3,z0+tk-.05,c2=.7,c=0,n=28)); th=fast.rod(M,Pp,zth-zt+.3,c0=1.2).translate((0,0,zt)); st.append((b+th).translate((q*bs,0,0)))
    return s,st
pl,st=flange(9,70,t+.05,42,(49.5,2.3),12,1.75,-(TB+3.9+10+3.5),BR,-14)
STUDS=Part(union(st),'steel'); F_flange=asm(('Фланец',diff(pl,st),'steel'),('Шпилька',st,'steel',(0,0,45)),proxy=union(pl,[cyl(11.0,60,-(TB+17.4)).translate((q*BR,0,0)) for q in(1,-1)],[cyl(18,3,t+9).translate((q*BR,0,0)) for q in(1,-1)]))
# ═════ 9 пружина, 8 тарелка, 7 шток с диском ═════
ZD=78.4; TD=4.0                                                # низ и толщина опорного диска
ZF=t+.05+9; F_spring=rot.spring(57,3.6,ZD-1.55-ZF-.1,5.4,D2=41)
def plate():
    """тарелка пружины: квадратный лист, углы отогнуты к пружине и держат её малый виток"""
    a=21.5; c=5.5; sq=poly2([(a,a-c),(a-c,a),(-a+c,a),(-a,a-c),(-a,-a+c),(-a+c,-a),(a-c,-a),(a,-a+c)]); s=ext(sq,1.5,ZD-1.55)-cyl(16.4,20,ZD-10)
    d=(2*a-c)/math.sqrt(2); ear=on('xz',ext(strip2([(d-1.2,0),(d+1.3,0),(d+1.3,-7)],1.5,1.6),7.4,-3.7)); return union(s,[tf(ear,Tr(0,0,ZD-.8)@Rz(45+90*i)) for i in range(4)])
F_plate=Part(plate(),'steel_dark')
RD=45.5
F_disc=Part(rev([(7.05,ZD),(RD-3,ZD),(RD-.4,ZD+1.0),(RD,ZD+2),(RD-1,ZD+TD),(RD-4,ZD+TD),(RD-5,ZD+TD-.7),(8.4,ZD+TD-.7),(7.05,ZD+TD-1.6)],64),'steel')
HF=42.0; ZH=ZP+HF                                              # вилка: ось пальца → торец хвостовика
ZS=ZH-19.5; F_rod=Part(union(cyl(16,ZD-(ZH+14)+.1,ZH+14,n=32),cyl(14,2.6,ZD,n=28,c2=.5,c=0),fast.rod(16,1.5,ZH+14.2-ZS,c0=1.5).translate((0,0,ZS))),'steel_bright',proxy=union(cyl(14.8,ZH+14.2-ZS,ZS),cyl(16,ZD-ZH-14,ZH+14),cyl(14,2.6,ZD)))
# ═════ 6 мембрана ═════
YP=72.8; RP=20.5; ZPK=71.5; RU=18.5                                     # карман крышки: ось, радиус, дно; радиус выпуклости напротив
ZC=89.2                                                        # внутренняя плоскость купола крышки
def membrane(tm,zd,rd):
    """резиновая мембрана: клиновая кромка, конус, плоское дно с центральным утолщением"""
    L=fillet2([(0,zd+tm/2),(rd,zd+tm/2),(71.5,ZM+2.2),(75,ZM)],[0,7,4,0]); cone=strip2(L,tm); bead=poly2([(72.5,ZM-hh(72.5)),(R,ZM-2),(R,ZM+2),(72.5,ZM+hh(72.5))])
    s=Manifold.revolve((cone+bead)^rect2(400,900,0,(200,0)),72); s=s+cyl(46,ZC-.1-(zd+tm)+.5,zd+tm-.5,c2=1,c=0,n=48); return s-rev([(0,ZC+1),(7,ZC+1),(7,ZC-1.9),(6,ZC-2.6),(0,ZC-2.6)],32)
def dent(s,tm):
    """вмятина от кармана крышки: мембрана прижата к его стенке"""
    c=cyl(2*(RP+t+.25),60,ZPK-t-.3,n=40,c=5.6).translate((0,YP,0)); c2=cyl(2*(RP+t+.25+tm),60,ZPK-t-.3-tm,n=40,c=7.7).translate((0,YP,0)); full=Manifold.revolve(poly2(fillet2([(0,0),(0,82.5+tm),(49,82.5+tm),(71.5,ZM+2.2+tm*.6),(71.5,0)],[0,0,7,2,0])),72)
    return union(s-c,((c2^full)-c)^rev([(0,ZM+1),(70,ZM+1),(70,95),(0,95)],72))
F_mem=Part(dent(membrane(3.6,ZD+TD+.05,49.5),3.6),'rubber')
# ═════ 1 крышка ═════
def cover():
    I=fillet2([(0,ZC),(58.5,ZC),(73,ZM+hh(73)),(110,ZM+hh(110)),(110,20),(0,20)],[0,7,3.5,0,0,0])
    o=poly2(I).offset(t,JoinType.Round,2,24); out=Manifold.revolve(o^rect2(300,900,0,(150,0)),72); inn=Manifold.revolve(poly2(I),72)
    pk=lambda r,z,y,c=4: cyl(2*r,80,z,n=44,c=c).translate((0,y,0))
    bump=lambda g: cyl(2*(RU-g),ZC+t-1-g-(ZM+1),ZM+1,c2=3,c=0,n=44).translate((0,-52,0))
    rim=Manifold.revolve(poly2([(0,0),(R,0),(R,200),(0,200)]),72)
    out=(out-pk(RP,ZPK,YP))+bump(0); inn=(inn-pk(RP+t,ZPK-t,YP,5.5))+bump(t)
    s=((out-inn)^rim)-rev([(0,0),(90,0),(90,ZM+hh(90)+.03),(73,ZM+hh(73)+.03),(0,ZM+hh(73)+.03)],72)
    boss=fast.tapped(cyl(32,12,ZC+t-.3,c2=1.2,c=0,n=40),[Tr(0,0,ZC+t+11.7)],16,1.5,h=16); s=s-cyl(32,12,ZC+t-.3,n=40)-cyl(16.5,20,ZC-8)
    return asm(('Крышка',s,'paint_black'),('Бобышка',boss,'paint_black',(0,0,45)))
F_cov=cover(); ZIN=ZC+t+11.7
# ═════ 4 хомут: половина кольца-швеллера с двумя ушками ═════
def clamp_half(R,ZM,t,tc=2.5,g=3.5,r0=78.8,rw=None,lug=20.0,w=20.5):
    """половина хомута: корытце с клиновыми полками; полки на концах разведены и усиливают ушко с отверстием под болт М8"""
    rw=rw or R+1.2; a=lambda r: hh(r)+t*1.031+.06; O=poly2([(r0,ZM-a(r0)-tc),(rw+tc-1,ZM-a(rw+tc-1)-tc),(rw+tc,ZM-a(rw+tc)-tc+.8),(rw+tc,ZM+a(rw+tc)+tc-.8),(rw+tc-1,ZM+a(rw+tc-1)+tc),(r0,ZM+a(r0)+tc)]); I=poly2([(r0-2,ZM-a(r0-2)),(rw,ZM-a(rw)),(rw,ZM+a(rw)),(r0-2,ZM+a(r0-2))])
    s=Manifold.revolve(O-I,84)^box(400,200,400,at=(0,g,0),a='clc'); L=[]; re=rw+tc; r1=re+lug-1; hb=a(rw)+tc-.3; tk=2.0       # hb — полуширина корытца, tk — толщина щёк ушка
    pl=CrossSection([[(re-2,-hb+.4),(re,-hb+.2),(re+3,-w/2),(r1-3,-w/2),(r1,-w/2+3),(r1,w/2-3),(r1-3,w/2),(re+3,w/2),(re,hb-.2),(re-2,hb-.4)]])
    lp=ext(pl,tc).transform(np.array([[1,0,0,0],[0,0,1,g],[0,-1,0,ZM]],float))
    bx=lambda x0,x1,z0,h: box(x1-x0,h,tk,at=((x0+x1)/2,g+h/2,z0+tk/2),a='ccc')
    ck=[]
    for q in(1,-1):
        zb=hb-tk if q>0 else -hb; zl=w/2-tk if q>0 else -w/2
        ck+=[hull(bx(re-2.2,re-1.2,ZM+zb,11),bx(re+2.6,re+3.2,ZM+zl,10)),hull(bx(re+2.6,re+3.2,ZM+zl,10),bx(r1-3.4,r1-3,ZM+zl,tc+2.5))]
    e=union(lp,ck)-tf(cyl(9,30,-15,n=20),frame((re+11,g,ZM),(0,1,0)))
    for q in(1,-1): L.append(e if q>0 else e.mirror((1,0,0)))
    return Part(union(s,L),'zinc'),re+11,2*(g+tc)
F_cl,RB,GR=clamp_half(R,ZM,t)
# ═════ 14 чехол ═════
def bellows(D,dn,zl,zn,nr,dneck,dlip,tl,ds):
    """гофрированный чехол: буртик внутри корпуса, шейка в отверстии дна, гофры в окне кронштейна, манжета на штоке. zl — верх буртика"""
    r=D/2; z0=-.15; p=(z0-zn-4)/nr; out=[(dlip/2,zl),(dlip/2,zl-tl),(dneck/2,zl-tl),(dneck/2,z0)]
    for i in range(nr):
        a=z0-p*i; out+=[(r-1.6,a-.02),(r-.4,a-.22*p),(r,a-.5*p),(r-.4,a-.78*p),(r-1.6,a-p+.12*p)]+([(r-3.1,a-p+.0*p-.02)] if i<nr-1 else [])
    out+=[(r-3.5,zn+3.2),(ds/2+3.2,zn+2.6),(ds/2+3.2,zn),(ds/2,zn),(ds/2,zn+5.2),(r-6.0,zn+6)]
    for i in range(nr)[::-1]:
        a=z0-p*i; out+=[(r-5.3,a-.92*p),(r-2.8,a-.55*p),(r-2.8,a-.45*p),(r-5.3,a-.08*p)]
    out+=[(dneck/2-3,z0+1),(dneck/2-3,zl)]; return Part(rev(out,44),'rubber')
ZN=ZH+8.1                                                      # верх контргайки вилки
F_boot=bellows(DW-3,DC,t+2.2,ZN+1.2,5,DC,48.8,2.1,15.9)
# ═════ 16 вилка, 15 контргайка ═════
def fork(H,zs,wcheek=36.0,slot=23.0):
    """вилка: щёки со скруглением вокруг пальца, хвостовик с резьбой М16×1,5; начало — ось пальца Ø12 (вдоль Y), хвостовик в +Z"""
    c=hull(ext(circ2(28,(0,0),40),1),ext(rect2(28,1,0,(0,zs+8.5)),1)); prof=CrossSection.batch_hull([circ2(28,(0,0),44),rect2(28,2,0,(0,zs+7.5))]); s=on('xz',ext(prof,wcheek,-wcheek/2)); s=s^hull(box(28.1,wcheek-3,.1,at=(0,0,-14.2),a='ccl'),box(28.1,wcheek,zs+8.3+11,at=(0,0,-11),a='ccl'))
    s=diff(s+cyl(27,H-zs-5,zs+5,c2=1.5,c=0,n=40),union(box(60,slot,zs+30-4,at=(0,0,-30),a='ccl'),tf(cyl(slot,60,-30,n=28),frame((0,0,zs-4),(1,0,0)))^box(60,slot,40,at=(0,0,-20),a='ccl')),tf(cyl(12.15,80,-40,n=28),frame((0,0,0),(0,1,0))))
    s=fast.tapped(s,[Tr(0,0,H)],16,1.5,h=H-zs+8); pn=fast.clevis(12,wcheek+7,hole=3.6).tf(frame((0,wcheek/2,0),(0,1,0),(1,0,0))); ct=fast.cotter(3.2,22,hole_l=12.8).tf(frame((0,-wcheek/2-7+3.6*1.3,0),(0,1,0),(1,0,0))@Tr(-6.4,0,0)@Rx(90))
    return asm(('Вилка',s,'zinc'),('Палец',pn,None,(0,45,0)),('Шплинт',ct,None,(0,-30,0)))
F_fork=fork(HF,19.5); F_jam=fast.nut(16,1.5,S=24,m=8)
F_rod=phase(F_rod,F_fork,Tr(0,0,ZP)); F_jam=phase(F_jam,F_rod,Tr(0,0,-ZH-.05))
# ═════ сборка ═════
CH=port(41,'камера')[:2]; w12=F.P(24); n12=F.P(25); w8=F.P(5); n8=F.P(6); b8=fast.bolt(8,25,b=20); A45=I()      # разъём хомутов — в вертикальной плоскости, как на чертеже
for k,T in enumerate(CH):
    with F.sub(T,ex=(0,0,0) if k==0 else (0,900,0)):      # на разнесённом виде правая камера придвинута к левой
        F.add(22,F_body); F.add(20,F_flange,ex=(0,0,130)); F.add(18,F_spring,Tr(0,0,ZF+.05),ex=(0,0,205))
        F.add(14,F_plate,ex=(0,0,268)); F.add(15,F_rod,ex=(0,0,300)); F.add(16,F_disc,ex=(0,0,300)); F.add(10,F_mem,ex=(0,0,410)); F.add(3,F_cov,ex=(0,0,520))
        F.add(26,F_boot,ex=(0,0,-80)); F.add(28,F_jam,Tr(0,0,ZH+.05),ex=(0,0,-122)); F.add(29,F_fork,Tr(0,0,ZP),ex=(0,0,-150))
        sb=[Tr(q*BR,0,-TB-.02)@Rx(180) for q in(1,-1)]; F.add(24,w12,sb,ex=(0,0,-34)); F.add(25,n12,[turn(n12,STUDS,a@Tr(0,0,w12.info['h'])) for a in sb],ex=(0,0,-62))
        for q,ez in((1,470),(-1,560)):
            with F.sub(A45@Rz(0 if q>0 else 180)):
                F.add(7,F_cl,ex=(0,95,ez))
                y=GR/2; F.add(9,b8,frame((-RB,y,ZM),(0,1,0)),ex=(0,95+45,ez)); 
                Tn=frame((RB,y,ZM),(0,1,0)); F.add(5,w8,Tn,ex=(0,95+28,ez)); F.add(6,n8,Tn@Tr(0,0,w8.info['h']),ex=(0,95+48,ez))
F.skip(1,'ASM',of=[3,5,6,7,9,10,12,14,15,16,18,20,22,24,25,26,28,29]); F.skip(12,'ASM',of=[15,16])
F.port('вход',[T@Tr(0,0,ZIN) for T in CH],'торец бобышки крышки передней камеры (левая, правая): резьба М16×1,5 глубиной 14, +Z — наружу (к шлангу)',M=16,d=16,P=1.5,depth=14)
F.view=dict(dir='135,33',ex=1.0)
F.notes+=['Рис. 48: камера тип 20 — кромка Ø162, корпус Ø150×55, шпильки через 120,6 мм; размеры — по типоразмеру, кронштейну рис. 41 и пропорциям чертежа; показано отпущенное положение (мембрана прижата к крышке)',
 'Рис. 48: в каталоге нет строки пальца вилки (12×43 со шплинтом 3,2×22) — палец сделан заодно с вилкой (поз. 16), иначе шток не связан с регулировочным рычагом',
 'Рис. 48: у мембраны местная вмятина от кармана крышки (на чертеже она в свободном состоянии); отогнутая кромка корпуса под хомут на чертеже почти не видна']
F.notes.append('Рис. 48: опорный диск взят Ø91 (по пропорциям чертежа ≈ Ø104) — больший упёрся бы через мембрану в карман крышки')
F.save()
