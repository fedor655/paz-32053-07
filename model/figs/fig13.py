"""Рис. 13 — питание двигателя воздухом. Оси двигателя (F.base=ENGINE), воздухоочиститель — в осях машины (рамка VE).
Воздухоочиститель лежит на правой передней арке позади радиатора; рукава идут от него к входу компрессора (справа, смотрит вперёд);
из компрессора вверх 19 → 7 (за радиатором вправо) → 6 → 5 → 3 (над радиатором вперёд) → охладитель между радиатором и вентилятором → 3 → 16 → 21 → 20 → 6 → труба 25 впускного коллектора.
Трубы Ø60, рукава надеты на трубы, на каждом стыке хомут."""
import sys,os; sys.path.insert(0,os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from registry import *; import core
from hyd import clamp_worm; from layout import *; from sdf import *
F=Fig(13); F.dups(); F.base=ENGINE; VE=inv(ENGINE); D0=60.; W0=1.8; rp=round_path; V=lambda *a: np.array(a,float); X_,Y_,Z_=V(1,0,0),V(0,1,0),V(0,0,1)
IN=port(6,'воздух вход ткр',F.base)[0]; OUT=port(6,'воздух выход ткр',F.base)[0]; INT=port(3,'впуск',F.base)[0]; EAR=port(17,'онв крепление',F.base); ARC=port(60,'кожух арки правой')
def tube_(P,r=0,D=D0,t=W0): return pipe(rp(P,r) if np.any(r) else np.asarray(P,float),D,D-2*t,r=0)
def cone_(P,r,Da,Db,t,q=.75,u0=None):
    """гнутая труба с плавным переходом Ø от Da (начало) к Db; переход занимает долю q пути"""
    p=rp(P,r); s=np.r_[0,np.cumsum(np.linalg.norm(np.diff(p,axis=0),axis=1))]; v=[0.]+[x for a,b in zip(s[:-1],s[1:]) if b-a>.5 for x in np.linspace(a,b,max(1,int((b-a)/14))+1)[1:]]; p=np.array([[np.interp(x,s,p[:,k]) for k in range(3)] for x in v]); s=np.r_[0,np.cumsum(np.linalg.norm(np.diff(p,axis=0),axis=1))]; u=s/s[-1]; w=np.clip((u-((1-q)/2 if u0 is None else u0))/q,0,1); w=w*w*(3-2*w)
    D=Da+(Db-Da)*w; a=np.linspace(0,2*pi,40,endpoint=False); T,N,B=core.path_frames(p,None,False); sg=1 if np.dot(np.cross(N[0],B[0]),T[0])>0 else -1
    def f(off,e):
        q=p.copy(); q[0]-=e*unit(p[1]-p[0]); q[-1]+=e*unit(p[-1]-p[-2]); return loft(np.array([q[k]+(D[k]-off)/2*(np.cos(a)[:,None]*N[k]+sg*np.sin(a)[:,None]*B[k]) for k in range(len(q))]))
    return diff(f(0,0),f(2*t,1.5))
CL={}
def clamp(D,row): 
    k=(round(D,1),row)
    if k not in CL: CL[k]=clamp_worm(D,w=9 if row!=14 else 12)
    return CL[k]
def fr(p,z,a=0): 
    x=np.cross(z,Z_) if abs(unit(z)[2])<.9 else X_; return frame(p,z,x)@Rz(a)
def clamps(P,Da,Db,t,ex,rows,m=11.,a=(0,0)):
    """хомуты у обоих концов рукава по его трассе P"""
    for p,q,D,r,w in((P[0],P[1],Da,rows[0],a[0]),(P[-1],P[-2],Db,rows[1],a[1])): F.add(r,clamp(D+2*t+.35,r),fr(p+unit(q-p)*m,unit(q-p),w),ex=ex)
# ── рукав прямой (поз. 4, 2, 27): гофр-буртики по концам и посередине ──
def sleeve(D,L,t,b=1.6):
    r=D/2+.25; R=D/2+.05+t; z=[(r,0),(R+b,0),(R+b,3),(R,4.5),(R,18),(R+b,19.5),(R+b,L/2-6),(R+b*1.9,L/2-3),(R+b*1.9,L/2+3),(R+b,L/2+6),(R+b,L-19.5),(R,L-18),(R,L-4.5),(R+b,L-3),(R+b,L),(r,L)]; return Part(rev(z),'hose')
# у рукавов 2 внутри канавка по валику горловины, у рукава на трубе 25 (S4g) — по её валику
L4,T4=72.,4.; S4=sleeve(D0,L4,T4); S4g=Part(diff(S4.bodies[0][0],tube(63.6,59,11.4,13.)),'hose'); L2,T2=64.,4.; S2=Part(diff(sleeve(70.,L2,T2,1.2).bodies[0][0],tube(74.3,60,3.4,20.8)),'hose'); L27,T27=60.,4.; S27=sleeve(50.,L27,T27)
def put(row,S,L,D,t,p,z,ex,rc,a=0):
    """рукав S с центром в p вдоль z и два хомута"""
    z=unit(z); T=fr(p-z*L/2,z); F.add(row,S,T,ex=ex); [F.add(rc,clamp(D+2*t+.35,rc),fr(p+z*s,z,a),ex=ex) for s in(-L/2+11,L/2-11)]

TN=40.                                                     # наклон штуцера отбора воздуха от вертикали: назад, к компрессору
HA=90      # винты хомутов рукавов 2 — вбок, не к кожуху вентилятора
# ═════ 1 охладитель (между радиатором и кожухом вентилятора: x 340…398) ═════
XC,XN=365.,346.5; YL,YR=-598.,-1022.; YM=(YL+YR)/2; ZB,ZT=92.,557.; ZNL,ZNR=586.,607.; H3=100.; Z3L,Z3R=ZNL+4+H3,ZNR+4+H3          # середина сердцевины и ось горловин по x; оси бачков; низ и верх; верх горловин (левая ниже — под капотом), оси отводов патрубков 3
NTB=20; PT=(ZT-ZB-12)/NTB; ZTB=[ZB+6+PT*(k+.5) for k in range(NTB)]; ZE=float(EAR[0][2,3]); XE=float(EAR[0][0,3]); YE=abs(float(EAR[0][1,3])-YM); YH=abs(YL-YM)+51.; ZH=(ZE-15,ZE+15)      # ушки радиатора рис. 17; два отверстия под болты 30
def cooler():
    def ov(dx,dy,h,z,x): return ext(circ2(1,n=36).scale((dx,dy)),h,z).translate((x,0,0))
    def tank(s,d):
        ZN=ZNL if s>0 else ZNR
        """бачок: овальный корпус, сверху плавно переходит в круглую горловину; d — отступ внутрь"""
        lo=hull(ov(56-2*d,74-2*d,ZT-120-ZB,ZB+16+d,369.5),ov(34-2*d,50-2*d,1,ZB+d,369.5)); up=hull(ov(56-2*d,74-2*d,2,ZT-106,369.5),ov(72-2*d,72-2*d,2,ZT-46,XN+1.5)); nk=cyl(70-2*d if d else 70,ZN-ZT+50+(20 if d else 0),ZT-50).translate((XN,0,0))
        o=[lo,up,nk,box(44-2*d,37+(3 if d else 0),ZT-ZB-8-2*d,at=(XC,-s*20.5-(s*1.5 if d else 0),ZB+4+d),a='ccl')]
        if not d: o.append(cyl(74,3,ZN-9).translate((XN,0,0)))
        return union(o)
    y1=YL-39.; y0=YR+39.; w=y1-y0; it=[]
    for y,s,n in((YL,1,'левый'),(YR,-1,'правый')):
        t=diff(tank(s,0),tank(s,2.6)).translate((0,y,0)); lug=box(4,38,60,at=(XE+24,y+s*46,ZE-30),a='ccl')-union([tf(cyl(11,20,-10),frame((XE+24,YM+s*YH,z),(1,0,0))) for z in ZH]); lug=lug-ext(circ2(1,n=36).scale((54,72)),600,0).translate((369.5,y,0))
        it.append(('Бачок '+n,Part([(t+lug,'alu_cast')]),None,(0,s*170,0)))
    it.append(('Доска трубная',[box(50,3.6,ZT-ZB,at=(XC,y,ZB),a='ccl')-union([box(42,8,6.2,at=(XC,y,z),a='ccc') for z in ZTB]) for y in(y0+1.8,y1-1.8)],'alu',lambda c: (0,85 if c[1]>YM else -85,0)))
    tb=box(41.6,w,6,a='ccc')-box(39.6,w+20,4.4,a='ccc'); it.append(('Трубка',tb,'alu',None,[Tr(XC,YM,z) for z in ZTB]))
    n=int(w/9); zz=[(y0+5+(w-10)*k/n,(-1 if k%2 else 1)) for k in range(n+1)]; st=tf(ext(strip2([(y,s*(PT/2-3.25)) for y,s in zz],.35),44,-22),frame((XC,0,0),(1,0,0),(0,1,0)))
    it.append(('Лента охлаждающая',st,'alu',None,[Tr(0,0,(a+b)/2) for a,b in zip(ZTB[:-1],ZTB[1:])]))
    it.append(('Пластина крайняя',[box(50,w-8,3,at=(XC,YM,z),a='ccl') for z in(ZTB[0]-PT/2-1.6,ZTB[-1]+PT/2-1.4)],'alu',lambda c: (0,0,60 if c[2]>300 else -60)))
    BR=[]
    for s in(1,-1):       # кронштейн: от ушка радиатора вперёд уступом к проушине бачка; паз под болт М10 в ушко
        q=lambda a: YM+s*a; p=[(q(YE+15),XE+2.05),(q(YE-13),XE+2.05),(q(YE-25),XE+20),(q(YH-12),XE+20)]; b=ext(strip2(p,4,[0,5,5,0]),58,ZE-29); b=tf(b,np.array([[0,1,0,0],[1,0,0,0],[0,0,-1,2*ZE],[0,0,0,1.]])); b=b-tf(ext(slot2(26,11,90),30,-15),frame((XE,q(YE),ZE),(1,0,0),(0,1,0)))-union([tf(cyl(11,20,-10),frame((XE+20,q(YH),z),(1,0,0))) for z in ZH]); BR.append(b)
    it.append(('Кронштейн',BR,'steel_dark',lambda c: (-60,60 if c[1]>YM else -60,0)))
    ws=fast.washer(10); T=[frame((XE+4.1,YM+s*YE,ZE),(1,0,0)) for s in(1,-1)]; it+=[('Шайба крепления к радиатору',ws,None,(70,0,0),T),('Болт крепления к радиатору',fast.bolt(10,14),None,(110,0,0),[t@Tr(0,0,ws.info['h']) for t in T])]
    lo=[(union(tank(s,0)).translate((0,y,0)),'alu_cast') for y,s in((YL,1),(YR,-1))]+[(box(48,w,ZT-ZB-4,at=(XC,YM,ZB+2),a='ccl'),'alu')]+[(b,'steel_dark') for b in BR]
    return asm(*it,low=lo)
F.add(1,cooler())
F.bolt_up([frame((XE+26,YM+s*YH,z),(1,0,0)) for s in(1,-1) for z in ZH],8.05,top=[32],bottom=[31,30],ex=(0,0,0))
F.port('онв крепление',[frame((XE,YM+s*YE,ZE),(-1,0,0)) for s in(1,-1)],'пазы 26×11 кронштейнов охладителя (левый, правый), +Z назад — прилегают к ушкам радиатора рис. 17',d=11.,t=4.)
# ═════ патрубки 3 (одинаковые): z=0 — низ, выход вдоль +X на высоте H3 ═════
A3=124.; P3=Part(cone_([(0,0,0),(0,0,H3),(A3,0,H3)],[0,56.,0],70.,D0,W0,.42,.08),'alu'); A6=90.; R6=48.
NL,NR=V(XN,YL,Z3L),V(XN,YR,Z3R); E25,d25=INT[:3,3],unit(INT[:3,2]); g=6.
# правая ветвь: 3 смотрит точно назад; вершина Q6R патрубка 6, вершина C19 патрубка 19
R19,A19=50.,88.; oo,od=OUT[:3,3],unit(OUT[:3,2]); C19=oo+od*(A19+g); L5=118.; Q6R=NR-X_*(A3+g+L5+g+A6); UB=X_; dRr=-X_; U7=unit(C19-Q6R); CO6=float(U7@UB)      # CO6 — косинус угла между плечами патрубков 6 (≈79°)
# впускной тракт компрессора: вершины колен
XF,ZF=295.,1238.; DF=262.; YA,YB=-808.,-1125.; YN=-762.; pf=pt(VE,(XF,YN,ZF)); A15,R15=70.,42.; k=A15-28.; A13,R13=76.,48.
V1=IN[:3,3]+X_*(A15-28.); V2=V(V1[0],-430.,395.); u14=unit(V1-V2); L14=float(np.linalg.norm(V1-V2))-2*k; V4=pf+Y_*62.; V3=V(V4[0]+A13-28.+L14+k,V4[1],V4[2]); VB=V(V3[0],V2[1],V2[2]); u16=unit(VB-V3); L16=float(np.linalg.norm(VB-V3))-2*k
# левая ветвь: 16 и 20 под углом, между ними изогнутый патрубок 21; патрубок 6 тот же, что справа
Q6=E25+d25*(A6+13.); LQ=16.; Q6L=V(440,-320,Z3L-2.)
for _ in range(40):
    u=unit(Q6L-Q6); Q6L=V(Q6[0]-CO6*np.linalg.norm(Q6L-Q6),Q6L[1],Z3L-2.); dA=unit((Q6L-NL)*[1,1,0]); sA=NL+dA*(A3+g); Q6L=Q6L+Y_*(L16+LQ-np.linalg.norm(Q6L-sA))
aL=unit(Q6L-Q6); dd=unit(Q6L-sA); q16=sA+dd*L16; p20a=Q6L-aL*LQ; p20b=Q6+aL*(A6+g); L20=float(np.linalg.norm(p20a-p20b))
print('L14 %.0f L16 %.0f L20 %.0f L7 %.0f L18 %.0f угол6 %.1f'%(L14,L16,L20,np.linalg.norm(C19-Q6R)-A6-A19-2*g,V2[0]-VB[0]-2*k,math.degrees(math.acos(CO6))),'V3',V3.round(),'Q6R',Q6R.round(),'Q6L',Q6L.round(),'Q6',Q6.round())
def t3(y,d): return Tr(XN,y,(ZNL if y>YM else ZNR)+4.)@frame((0,0,0),(0,0,1),d)
# ── выносы по чертежу: трубы расходятся цепочкой от охладителя ──
e2,e3=Z_*75,Z_*165; G=92.
F.add(3,P3,[t3(YL,dA),t3(YR,dRr)],ex=[e3,e3])
for y,z in((YL,ZNL),(YR,ZNR)): put(2,S2,L2,70.,T2,V(XN,y,z+2.),Z_,e2,24,a=HA)
P6=Part(tube_([(A6,0,0),(0,0,0),(A6*CO6,A6*math.sqrt(1-CO6**2),0)],[0,R6,0]),'alu')
def t6(Q,a,b): return frame(Q,np.cross(a,b),a)                                      # плечи вдоль a и b
# ── 3 → рукав → 16 → 21 → 20 → рукав → 6 → рукав → труба 25 ──
eA=lambda k: e3+Y_*G*k
put(4,S4,L4,D0,T4,NL+dA*(A3+g/2),dA,eA(1),25)
P16=Part(tube_([(0,0,0),(0,0,L16)]),'alu'); F.add(18,P16,fr(sA,dd),ex=eA(2))
h21=rp([q16-dd*28,Q6L,p20a-aL*28],[0,50,0]); F.add(23,Part(pipe(h21,D0+9,D0+.1,r=0),'hose'),ex=eA(3)); clamps(h21,D0,D0,4.5,eA(3),(25,25))
# штуцер отбора воздуха к пневмокомпрессору (шланг 45.014): приварен к трубе 20 сразу за рукавом у впускного коллектора
sN=78.; nN=unit(Z_-aL*(Z_@aL)); nN=unit(nN*math.cos(math.radians(TN))+np.cross(aL,nN)*math.sin(math.radians(TN))); NT=frame(p20b+aL*sN,nN,aL); LN=D0/2+42.
def nipple():
    s=rev([(10,D0/2-3),(13,D0/2-3),(13,LN-8.6),(13.9,LN-7.4),(13.9,LN-5.6),(13,LN-4.4),(13,LN-.8),(12.2,LN),(10,LN)]); w=rev([(13.05,D0/2-2),(17.,D0/2-2),(13.05,D0/2+4.)]); m=tf(union(s,w),NT); return m-tf(cyl(D0-.02,200,-100),fr(p20b+aL*sN,aL))
F.add(22,asm(('Труба',tube_([p20b,p20a])-tf(cyl(20,60),NT),'alu'),('Штуцер отбора воздуха',nipple(),'alu',tuple(nN*60))),ex=eA(4)); F.port('отбор воздуха компрессора',NT@Tr(0,0,LN),'торец штуцера Ø26 с валиком на трубе поз. 20: сюда шланг подвода воздуха 45.014 (внутренний Ø26) от углового штуцера компрессора; +Z из штуцера',D=26.,L=34.); put(4,S4,L4,D0,T4,Q6+aL*(A6+g/2),aL,eA(5),25)
F.add(6,P6,t6(Q6,-d25,aL),ex=eA(6)); put(4,S4g,L4,D0,T4,E25+d25*6.5,d25,eA(6)-X_*G,25)
# ── 3 → рукав → 5 → рукав → 6 → рукав → 7 (с рукавом) → 19 → рукав 27 → ТКР ──
eC=lambda k: e3-X_*G*k; eD=lambda k: eC(4)+Y_*G*k; pB=NR-X_*A3; b6=Q6R+X_*A6
put(4,S4,L4,D0,T4,pB-X_*g/2,-X_,eC(1),25,a=180); F.add(5,Part(tube_([pB-X_*g,b6+X_*g]),'alu'),ex=eC(2)); put(4,S4,L4,D0,T4,b6+X_*g/2,-X_,eC(3),25); F.add(6,P6,t6(Q6R,UB,U7),ex=eC(4))
P7a,P7b=Q6R+U7*(A6+g),C19-U7*(A19+g); s7=fr(P7b+U7*(g/2-L4/2),U7); ch=clamp(D0+2*T4+.35,25)
F.add(7,asm(('Труба',tube_([P7a,P7b]),'alu'),('Рукав',S4.tf(s7),None,U7*110),('Хомут',ch,None,U7*200,[s7@Tr(0,0,s)@Rz(180) for s in(11,L4-11)])),ex=eD(2)); put(4,S4,L4,D0,T4,P7a-U7*g/2,U7,eD(1),25,a=180)
F.add(21,Part(cone_([oo+od*g,C19,C19-U7*A19],[0,R19,0],50.,D0,W0,.6),'alu'),ex=eD(3.3)); put(29,S27,L27,50.,T27,oo+od*g/2,od,eD(3.3)-Z_*75,28,a=90)
# ═════ воздухоочиститель 11 с элементами (в осях машины) ═════
A=frame((XF,YN,ZF),(0,-1,0),(1,0,0)); zl=lambda y: YN-y; z0,z1=zl(YA),zl(YB); NI,LI=64.,165.          # ось A: z от торца выходного патрубка к крышке; эксцентриситет и длина входного патрубка
ze=z0+8.; LE1=z1-23.-ze; LE2=LE1-24.; DY=lambda d: (0,-d,0)
def wing_nut():
    w=union(cyl(19,9,0,d2=16),*[tf(ext(poly2([(6,0),(23,7),(24,15),(17,17),(6,8)],2),4,-2),Rz(a)@Rx(90)) for a in(0,180)])-cyl(8.6,30,-5); return w
def filter_():
    r=DF/2; zs=z1-45.                                                              # zs — кромка крышки
    c=np.array([0,0,z0+68.]); u=V(.4,.917,0); n_=V(.917,-.4,0); p=c+n_*NI; L=LI; sh=rev_sheet([(50,0),(50,z0-6),(54,z0),(r-22,z0),(r-6,z0+5),(r,z0+22),(r,zs+8),(r+2,zs+10)],1.2)
    body=union(diff(sh,tf(cyl(94,400),frame(p,u))),diff(tf(cyl(96,L),frame(p,u)),tf(cyl(93,L+4,-1),frame(p,u)),cyl(DF-1,900,-300)),tf(tube(99,95,4,L-6),frame(p,u)),tf(torus(100.6,2.4,4),I()))
    cap=rev_sheet([(r+5.6,zs),(r+5.6,z1-16),(r-1,z1-5),(r-12,z1),(60,z1),(50,z1-4),(6,z1-4)],1.2,6)
    seal=rev([(r+.7,zs+2),(r+4.2,zs+2),(r+4.2,zs+7.5),(r+.7,zs+7.5)])
    ct=ze+LE2-70; cn=cyl(94,ct-5,5,d2=26)-cyl(91.6,ct-5.02,4.99,d2=23.6); hol=[tf(cyl(11,60,0,n=8),Tr(0,0,z)@Rz(q+(z//22%2)*20)@Ry(90)) for z in np.arange(34,ct-20,22) for q in range(0,360,40)]; cn=diff(cn,hol)+(cyl(27,4,ct-2)-cyl(9,9,ct-4))+(tube(97.6,91.8,3,5))
    rod_=tf(fast.rod(10,1.5,z1+17-ct+6),Tr(0,0,ct-6)); wn=wing_nut(); wsh=tube(28,10.6,1.6); zz=[ze+1.+LE2+.05,ze+LE1+.05,z1-2.75]          # опоры барашков: малый элемент, основной элемент, крышка
    T=[A@Tr(0,0,z) for z in zz]; a=A
    return [('Корпус',tf(body,a),'paint_black',(0,0,0)),('Конус выходной',tf(cn,a),'zinc',DY(-ct-45)),('Шпилька',tf(rod_,a),'zinc',DY(130)),('Кольцо уплотнительное',tf(seal,a),'rubber',DY(65)),('Крышка',tf(cap,a),'paint_black',DY(275)),('Шайба',wsh,'zinc',lambda c: DY(312 if c[1]<YB+6 else 205),[t for t in T]),('Гайка-барашек',wn,'zinc',lambda c: DY(340 if c[1]<YB+6 else 208),[t@Tr(0,0,1.65) for t in T])]
CY=(-925.,-1070.); RC=DF/2+.65; YH8=(-945.,-1057.); Y0C,Y1C=-1150.,-908.; ARC_T=ports(60)['кожух арки правой'].get('grip',4.6)+.05          # щёки ложемента; ленты-хомуты; края основания
def poly_w(sg): return ext(poly2([(0,0),(-160,190),(160,190)] if sg>0 else [(0,0),(-160,-190),(160,-190)]),40,-5)      # сектор ±40° снизу — опорная полка щеки
def cradle():
    """ложемент: основание с двумя щёками под корпус, опорные полки под хомутами; привёрнут к арке"""
    b=box(260,Y1C-Y0C,3,at=(XF,(Y0C+Y1C)/2,1085.1),a='ccl'); zc=ZF-1085.1; pl_=poly2([(-130,0),(130,0),(130,60),(118,87),(-118,87),(-130,60)],3)-circ2(2*RC+3,(0,zc)); o=[b]
    for y,s in((CY[0],-1),(CY[1],1)): o.append(tf(ext(pl_,3,-1.5),np.array([[1,0,0,XF],[0,0,-1,y],[0,1,0,1085.1],[0,0,0,1.]]))); o.append(tf(tube(2*RC+3,2*RC,30)^poly_w(s),frame((XF,y,ZF),(0,s,0),(1,0,0))))
    H=[t for t in ARC if (t[1,3]>-1000 and round(t[0,3]) in(198,358)) or (t[1,3]<-1100 and round(t[0,3]) in(215,365))]; s=drill(union(o),[(t[0,3],t[1,3],1088.1) for t in H],9,6); T=[Tr(t[0,3],t[1,3],1088.12) for t in H]
    ws=fast.washer(8); sp=fast.spring_washer(8,'N'); gr=3.1+ARC_T; D=V(0,0,-1)
    return [('Ложемент',s,'steel_dark',(0,0,-190)),('Ложемент › Шайба',ws,None,(0,0,-150),T),('Ложемент › Болт',fast.bolt(8,25,b=20),None,(0,0,-110),[t@Tr(0,0,ws.info['h']) for t in T]),('Ложемент › Шайба пружинная',sp,None,(0,0,-225),[t@Tr(0,0,-gr)@Rx(180) for t in T]),('Ложемент › Гайка',fast.nut(8),None,(0,0,-250),[t@Tr(0,0,-gr-sp.info['h'])@Rx(180) for t in T])]
E0=V(-170,-60,-210); F.add(11,asm(*filter_(),*cradle()),VE,ex=E0)
def element(Do,Di,L,n,mat='paper'):
    """гофрированная штора между перфорированными сетками с донышками"""
    a=np.linspace(0,2*pi,2*n,endpoint=False); r=np.where(np.arange(2*n)%2,Do/2-1.2,Di/2+1.6); p=np.stack([r*np.cos(a),r*np.sin(a)],1); inn=p*((np.where(np.arange(2*n)%2,Do/2-2.2,Di/2+.7)/r)[:,None])
    st=ext(poly2(p)-poly2(inn),L-10,5); hol=union([tf(cyl(9,Do+40,-Do/2-20,n=8),Tr(0,0,z)@Rz(q)@Ry(90)) for z in np.arange(20,L-14,26) for q in range(0,180,20)])
    return asm(('Штора фильтрующая',st,mat),('Сетка внутренняя',tube(Di+.6,Di-1,L-12.2,6.1)-hol,'zinc',(0,0,L*1.1)),('Сетка наружная',tube(Do+1.4,Do,L-12.2,6.1)-hol,'zinc',(0,0,-L*1.1)),('Донышко',union(cyl(Di-1,1.6,L-1.6)-cyl(10.8,9,L-5),tube(Do+3,Di-3,6,L-6,1)),'zinc',(0,0,L*2.2)),('Обойма',tube(Do+3,Di-3,6,0,1),'zinc',(0,0,-L*2.2)),('Кольцо уплотнительное',tube(Di+26,Di+4,7.4,-7.35),'rubber',(0,0,-L*2.35)))
E1=element(198,132,LE1,54); E2=element(118,99,LE2,30,'felt')
F.add(12,E1,VE@A@Tr(0,0,ze),ex=E0+V(0,-520,0)); F.add(13,E2,VE@A@Tr(0,0,ze+1.),ex=E0+V(0,-930,0))
def band():
    """стяжной хомут: лента 20 мм с ушками под винт М6"""
    R=DF/2+.65; w=20.; t=1.3; a=np.linspace(0,360,121)[:-1]; ri=R+1.62*np.clip((46-np.abs(a-270))/4,0,1)      # снизу лента огибает опорную полку ложемента
    q=lambda d: poly2([((x+d)*math.cos(math.radians(y))/math.cos(math.radians(1.5)),(x+d)*math.sin(math.radians(y))/math.cos(math.radians(1.5))) for x,y in zip(ri,a)]); b=ext(q(t)-q(0),w,-w/2)-box(16,60,w+4,at=(0,R,0),a='ccc'); e=[]
    for s in(1,-1): e.append(box(t,24,w,at=(s*8.6,R+11,0),a='ccc')); e.append(box(6,3,w,at=(s*10.,R+.9,0),a='ccc'))
    return Part(drill(union(b,e),[frame((20,R+15,0),(1,0,0))],6.6),'zinc'),R+15,8.6+t/2
BN,hb,xe=band(); nt=F.P(10)
for y in YH8:
    T=VE@frame((XF,y,ZF),(0,-1,0),(1,0,0)); xv=VE[:3,:3]@X_; F.add(8,BN,T,ex=E0)
    F.add(9,F.P(9,b=44),T@frame((xe+.05,hb,0),(1,0,0)),ex=E0+xv*80); F.add(10,nt,T@frame((-xe-.05,hb,0),(-1,0,0)),ex=E0-xv*45)
# ═════ тракт фильтр → ТКР: 13 → 14 → 15 → 16 → 18 (с рукавом) → 15 → 14 → 15 → компрессор ═════
t5=4.5; f=lambda *a: sum(np.asarray(x)*G*n for x,n in zip(a[::2],a[1::2]))
P13=[pf-Y_*30.,V4,V4+X_*A13]; q13=rp(P13,[0,R13,0]); e=E0+f(Y_,1.); F.add(15,Part(cone_(P13,[0,R13,0],103.2+2*5.,D0+.1+2*5.,5.),'hose'),ex=e); clamps(q13,103.2,D0,5.,e,(14,25),m=13.)
b14=V2+u14*k; F.add(16,Part(tube_([(0,0,0),(0,0,L14)]),'alu'),[fr(V4+X_*(A13-28.),X_),fr(b14,u14)],ex=[e+f(X_,1),e+f(X_,3.4,u16,2.4,u14,1)])
P15=Part(pipe(rp([(A15,0,0),(0,0,0),(0,A15,0)],[0,R15,0]),D0+.1+2*t5,D0+.1,r=0),'hose')
def el15(Q,a,b,ex,row=True,w=(0,0)):
    """колено 15 с вершиной Q, плечи вдоль a и b, на концах хомуты"""
    if row: F.add(17,P15,frame(Q,np.cross(a,b),a),ex=ex)
    clamps(rp([Q+a*A15,Q,Q+b*A15],[0,R15,0]),D0,D0,t5,ex,(25,25),a=w)
el15(V3,-X_,u16,e+f(X_,2)); F.add(18,P16,fr(V3+u16*k,u16),ex=e+f(X_,2,u16,1.2))
e18=e+f(X_,2.2,u16,2.4); el15(VB,X_,-u16,e18,False)
xa,xb=VB[0]+k,V2[0]-k; pn=V((xa+xb)/2,V2[1],V2[2]); un=unit(V(0,-.25,1))
def pipe18():
    st=tf(tube(16,8.6,16,D0/2-1.5),frame(pn,un)); b=tube_([V(xa,*V2[1:]),V(xb,*V2[1:])]); return union(b-tf(cyl(8.6,60),frame(pn,un)),st-tf(cyl(D0-2*W0,300,-150),frame(pn,X_)))
F.add(20,asm(('Труба со штуцером',pipe18(),'alu',X_*70),('Рукав',P15,None,(0,0,0),frame(VB,np.cross(X_,-u16),X_))),ex=e18)
el15(V2,-X_,u14,e+f(X_,3.4,u16,2.4),w=(180,0)); el=e+f(X_,3.4,u16,2.4,u14,2); Pd=[IN[:3,3]-X_*28.,V1,V1-u14*A15]; F.add(17,Part(cone_(Pd,[0,R15,0],66.1+2*t5,D0+.1+2*t5,t5,.6),'hose'),ex=el); clamps(rp(Pd,[0,R15,0]),66.,D0,t5,el,(25,25))
def sensor17():
    """датчик засорённости: резьбовой штуцер, корпус-«гриб», два вывода"""
    return asm(('Штуцер',union(tf(fast.rod(10,1.0,10),Tr(0,0,-10)),hexp(17,6),cyl(12,6,5.5)),'brass',(0,0,-25)),('Корпус',rev([(0,11),(14,11),(18,14),(18,24),(15.5,28),(0,28)]),'plastic_black'),('Вывод',[box(6.3,.8,9,at=(x,0,27.5),a='ccl') for x in(-5,5)],'brass',(0,0,25)))
TS=frame(pn+un*(D0/2+14.6),un,(1,0,0)); F.add(19,sensor17(),TS,ex=e18+un*60)
F.port('датчик засоренности',TS@Tr(0,0,28),'выводы датчика ДСФ-65 (+Z вдоль клемм)')
F.port('трубы сквозь капот',[fr((Q6R+C19)/2,-U7)],'середина трубы 7 позади радиатора, Ø60, вся под капотом: вырез в капоте не нужен',D=80.)
F.port('фильтр вход',VE@frame((A@np.r_[V(0,0,z0+68.)+V(.917,-.4,0)*NI+V(.4,.917,0)*LI,1])[:3],A[:3,:3]@V(.4,.917,0)),'тангенциальный вход воздухоочистителя Ø96',D=96.)
F.notes+=['Рис. 13: штуцер Ø26 на трубе поз. 20 для шланга подвода воздуха к пневмокомпрессору (рис. 45, поз. 13) на чертеже рис. 13 не показан: каталог не говорит, куда приходит второй конец шланга; место — ближайшая к компрессору труба с очищенным воздухом','Рис. 13: порядок соединения труб — по чертежу; Ø60×1,8 — по хомутам 58–75; длины труб и плечи патрубков подобраны по месту (воздухоочиститель на правой арке, компрессор справа смотрит вперёд, охладитель между радиатором и вентилятором)',
 'Рис. 13: на чертеже рукавов поз. 4 семь и патрубков поз. 15 четыре, в таблице шесть и три. Количества взяты из таблицы: четвёртое гибкое колено включено в «патрубок в сборе» поз. 18, седьмой рукав с двумя хомутами — в трубу поз. 7',
 'Рис. 13: ложемент воздухоочистителя (на чертеже без номера) построен вместе с поз. 11 и привёрнут к отверстиям кожуха правой арки',
 'Рис. 13: два болта М10×14 с шайбами (длиннее нельзя: за ушком трубки масляного радиатора), которыми кронштейны охладителя прикреплены к ушкам радиатора, в таблице не названы; они входят в поз. 1',
 'Рис. 13: корпус воздухоочистителя Ø262×317 — по месту и по пропорциям чертежа; крышка на центральной шпильке с тремя барашками — по разрезу фильтра в руководстве']
F.view=dict(dir='140,28',ex=1.0)
F.save()
