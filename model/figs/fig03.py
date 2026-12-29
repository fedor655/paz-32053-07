"""Рис. 3 — головка цилиндров Д-245: клапанный механизм, коромысла со стойками, крышка головки, колпак, сапун, впускной коллектор, воздухоподводящая труба.
Оси — двигателя (ENGINE): x вперёд, y влево, z вверх. Справа (−y) — распредвал, вертикальные штанги (y=−88) и выпуск; слева (+y) — впуск и форсунки, боковая стенка слева гладкая."""
import sys,os; sys.path.insert(0,os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from registry import *; from registry import HERE; from rot import *; import inspect; from sdf import *; from layout import *
F=Fig(3); F.base=ENGINE; TMP=os.path.join(HERE,'tmp','golovka'); os.makedirs(TMP,exist_ok=True); F.dups()
#[размеры
GSK=1.5; ZD=BLOCK['deck']; ZH=ZD+GSK; ZL=420.; ZF=450.; ZT=461.; ZS=428.                       # прокладка; низ головки; полка слева; дно клапанной полости; привалка крышки; опора коротких болтов
YV=-8.; EX=(237.,43.,-43.,-237.); IN=(183.,97.,-97.,-183.); RX=140.; RY=44.                     # ряд клапанов; выпускные и впускные; окна впуска сверху
SY,SZ=-55.,512.; YST=-34.; YL=17.                                                                      # ось коромысел; ряд шпилек стоек; болты крайних стоек между пружинами
TH=30.; TIP=(12.5,361.0); S0=22.0; SLG=90.0                                                      # форсунка: наклон влево, носок (y,z), опора прокладки и плоскость фланца — расстояния по оси от носка
YE=-128.; YLW=108.6; ZE=396.; XE=262.; XR=-310.; XF_=305.                                                    # выпуск: плоскость правой стенки; левая стенка; высота и x крайних окон; торцы
PW=(-294.5,79.); THC=(-27.,413.); HTC=(-28.,412.); MZ=563.; MY=46.                   # термостат, отвод отопителя (y,z); ось коллектора
#]размеры
with open(os.path.abspath(__file__),encoding='utf-8') as _f: CONST=_f.read().split('#[размеры')[1].split('#]размеры')[0]
def cast_(name,fn,**kw):
    """отливка с запоминанием в tmp/golovka"""
    f=os.path.join(TMP,name+'_'+hashlib.md5((CONST+OUT_SRC+inspect.getsource(fn)+repr(kw)).encode()).hexdigest()[:10]+'.npz')
    if os.path.exists(f):
        with np.load(f) as d: return Manifold(Mesh(d['V'],d['F']))
    m=fn().cast(**kw); V,T=mesh_vf(m); [os.remove(os.path.join(TMP,q)) for q in os.listdir(TMP) if q.startswith(name+'_') and q.endswith('.npz')]; np.savez(f,V=V,F=T); return m
u2=lambda *a: CrossSection.batch_boolean([x for y in a for x in (y if isinstance(y,list) else [y])],OpType.Add); cc=lambda D,P,n=None: u2([circ2(D,tuple(p)) if n is None else circ2(D,tuple(p),n=n) for p in P])
fil=lambda c,r: c.offset(r,JoinType.Round,2,40).offset(-r,JoinType.Round,2,40); rnd=lambda c,r: c.offset(-r,JoinType.Round,2,40).offset(r,JoinType.Round,2,40); off=lambda c,d: c.offset(d,JoinType.Round,2,40)
Xf=lambda x,y=0,z=0: frame((x,y,z),(1,0,0),(0,1,0)); Xb=lambda x,y=0,z=0: frame((x,y,z),(-1,0,0),(0,1,0)); Yf=lambda x,y,z: frame((x,y,z),(0,1,0),(1,0,0)); Yb=lambda x,y,z: frame((x,y,z),(0,-1,0),(1,0,0))
tap=fast.tap; at=lambda b,T,h,z=0: tf(b,T@Tr(0,0,z))
PB=lambda n: port(2,n,F.base)
HB=[tuple(t[:2,3]) for t in PB('головка болты')]; TAP=PB('толкатели'); WAT=[tuple(t[:2,3]) for t in PB('каналы жидкости')]; OIL=PB('канал масла в головку')[0][:2,3]; DOW=[tuple(t[:2,3]) for t in PB('головка штифты')]
CX=tuple(CYL); un=np.array([0,math.sin(math.radians(TH)),math.cos(math.radians(TH))]); INJ=[frame((c,*TIP),un,(1,0,0)) for c in CX]                                        # рамки форсунок: начало — носок, +Z вдоль оси наружу, +X вперёд
#{контуры
P0=poly2([(299,-128),(299,4),(255,42),(108,42),(100,39),(-100,39),(-108,42),(-260,42),(-304,4),(-304,-128)],5)                                             # крышка головки без колец впуска
RG=[(RX,RY),(-RX,RY)]; BC=[(266,19.5),(-271,19.5),(289.5,-116.5),(-294.5,-116.5)]; BL=(-140.,-116.)                                                              # окна впуска; болты крышки по углам; длинный болт колпака
OUT=fil(u2(P0,cc(75,RG),circ2(46,(280,-60))),10); INN=rnd(u2(P0.offset(-13,JoinType.Miter),cc(30,[(280,-60),(-280,-60)]))-cc(75,RG)-cc(23,BC)-circ2(22,BL),4)                                                         # наружный и внутренний контуры прокладки крышки
UPB=[(q*RX+s*30,84.) for q in(1,-1) for s in(1,-1)]; DNB=[(q*RX+s*41,RY+2) for q in(1,-1) for s in(1,-1)]                                                       # болты коллектора: сверху и снизу
C32=poly2([(299,-128),(299,4),(275.8,24),(182,24),(170,12.5),(110,12.5),(98,24),(-98,24),(-110,12.5),(-170,12.5),(-182,24),(-190,24),(-201,42),(-260,42),(-304,4),(-304,-128)],5); TOP=rnd(C32.offset(-12,JoinType.Miter)-circ2(24,BL)-rect2(24,24,3,(-279,24))-cc(16,[(284,-8),(-292,-30)]),4)      # колпак; окно под ним
FEX=flange_outline([(-28,-17),(28,17)],30,body=(50,62,8),hull=True); FEX={-1:FEX,1:FEX.mirror((1,0))}; FMD=flange_outline([(34,-15),(-34,15)],30,body=60,hull=True); FTH=rect2(88,94,8); FHT=flange_outline([(0,-33),(0,33)],27,body=52,hull=True)      # привалочные площадки: выпуск крайние и средняя, термостат, отопитель
ISL=u2([CrossSection.batch_hull([circ2(24,(c+a,b)) for a,b in((-34,34),(34,34),(-27,74),(27,74))]) for c in CX])                                                       # террасы под форсунками
JH=P0.offset(-12.5,JoinType.Miter)^rect2(581,140,0,(-2.5,-48)); JH=rnd(JH,6)                                                                                     # верхний ярус рубашки: внутри стенок верхнего пояса
BASE=CrossSection.batch_hull([circ2(48,(-2.5+q*280.5,85.15)) for q in(1,-1)]+[circ2(10,(-2.5+q*299.5,-123.35)) for q in(1,-1)])                              # плита головки: слева скругления R24, у выпускных фланцев справа углы почти прямые
LUG=u2([CrossSection.batch_hull([circ2(23,(q*RX+a*30,84)) for a in(1,-1)]+[circ2(23,(q*RX+a*41,46)) for a in(1,-1)]+[circ2(23,(q*RX+a*38,24)) for a in(1,-1)]) for q in(1,-1)])                                      # фланец впуска: трапеция по четырём болтам
#}контуры
OUT_SRC=open(os.path.abspath(__file__),encoding='utf-8').read().split('#{контуры')[1].split('#}контуры')[0]
# ═════════ головка цилиндров ═════════
def head_():
    """литьё: плита, верхний пояс, бобышки болтов и форсунок; рубашка охлаждения; каналы впуска (сверху, сдвоенные) и выпуска (вправо: крайние проходят между штангой и угловым болтом, средний сдвоенный обходит болт с двух сторон и выходит между штангами)"""
    H0=ZH-2; base=sprism(BASE,ZL-H0,H0,r=2,rb=0); up=sprism(OUT,ZT+2-(ZL-20),ZL-20,rb=0)
    pil=[scyl(34,ZF-385+1,385).mv(x,y) for x,y in((280,60),(0,60),(-280,60))]+[scyl(32,ZS-385+1,385).mv(x,y) for x,y in HB[12:]]
    pads=[sprism(u2(slot2(74,27),circ2(35)),SLG-40,41,r=0,rb=8).tf(t) for t in INJ]
    ex=[sprism(FEX[-s],12,-12,r=0).tf(Yb(s*XE,YE,ZE)) for s in(1,-1)]+[sprism(FMD,12,-12).tf(Yb(0,YE,ZE))]
    th=sprism(FTH,12,-12).tf(Xf(XF_,*THC)); ht=sprism(FHT,12,-12).tf(Xb(XR,*HTC))
    pl=scyl(28,ZL-400+4,400,r=1).mv(*PW); isl=sprism(ISL,24,ZL-15,r=1.5,rb=0); o=sunion(base,up,*pil,*pads,isl,*ex,th,ht,pl,k=4.5)
    jl=sunion(sbox(586,215,33,7,at=(-2.5,-10.5,377)),scyl(50,20,-32).tf(Xf(XF_,*THC)),sprism(slot2(37,25,90),20,-32).tf(Xb(XR,*HTC)),k=3); jh=sprism(JH,60,379,r=5,rb=5); pk=[scyl(27,44,358,r=0).mv(x,y) for x,y in PLG]+[sbox(17,30,18,4,at=(x,-92,379)) for x in(140,0,-140)]
    b=o.core(sunion(jl,jh,k=4),*pk).bake()
    pin=[]
    for q in(1,-1):
        pin.append(sunion(scyl(44,ZT+4-414,414).mv(q*RX,RY),ssphere(45).mv(q*RX,RY-2,413),*[ssweep([(q*RX,RY-3,411),(q*RX+s*25,12,409),(q*RX+s*43,YV,404)],[(42,40),(38,34),(36,34)],up=(0,0,1)) for s in(1,-1)],*[scyl(37,36,372,r=0).mv(q*RX+s*43,YV) for s in(1,-1)],*[ssphere(38).mv(q*RX+s*43,YV,403) for s in(1,-1)],k=5))
    pex=[sunion(scyl(33,30,372).mv(s*237,YV),ssphere(35).mv(s*237,YV,399),ssweep([(s*237,YV,398),(s*245,-36,ZE+1),(s*252.5,-61,ZE),(s*265.5,-90,ZE),(s*XE,YE-4,ZE)],[(30,32),(34,27),(38,22),(38,22.5),(38,23)],up=(0,0,1)),k=4) for s in(1,-1)]
    mid=sunion(*[sunion(scyl(33,30,372).mv(s*43,YV),ssphere(35).mv(s*43,YV,399),ssweep([(s*43,YV,398),(s*31,-36,ZE+1),(s*21.5,-62,ZE),(s*15.5,-86,ZE),(s*6,-108,ZE)],[(28,32),(34,24),(37,17),(36,23),34],up=(0,0,1)),k=4) for s in(1,-1)],scyl(37,28,-22).tf(Yb(0,YE,ZE)),k=4)
    ports_=pin+pex+[mid]; shells=[p.offset(5) for p in ports_]
    col=[scyl(29,ZF-364,364).mv(x,y) for x,y in HB[:12]]+[scyl(29,ZS-364,364).mv(x,y) for x,y in HB[12:]]+[scyl(32,42,408).mv(x,YV) for x in EX+IN]+[scyl(24,30,422).mv(x,YST) for x in CX]+[scyl(24,42,408).mv(q*210,YL) for q in(1,-1)]+[scyl(30,ZF-364,364).mv(t[0,3],t[1,3]) for t in TAP]
    inj=[sunion(scyl(37,74,16),scyl(24,34,0)).tf(t) for t in INJ]+[scyl(27,29,-29).tf(t@Tr(s*24,0,SLG)) for t in INJ for s in(1,-1)]
    bs=[scyl(25,33,-33).tf(Yb(x,YE,z)) for x,z in EXB]+[scyl(20,24,-24).tf(UP_)]+[scyl(15,OD_[1]+14,-2).tf(OD_[0]),scyl(24,20,-6).tf(OD_[0]),scyl(20,84,366).mv(OIL[0],OIL[1])]+[scyl(20,22,-22).tf(Xf(XF_,y,z)) for y,z in THB]+[scyl(20,22,-22).tf(Xb(XR,y,z)) for y,z in HTB]+[scyl(24,20,ZL-22).mv(*PW)]
    keep=sunion(base,up,*pil,*pads,isl,*ex,th,ht,pl).bake()
    return sunion(b,sinter(sunion(*shells,*col,*inj,*bs,k=3),keep),k=3).core(*ports_)
PLG=[(140,-100),(0,-100),(-140,-100),(140,79),(-140,79)]                                         # заглушки поз. 73 снизу
EXB=[(XE+28,413.),(XE-28,379.),(-XE-28,413.),(-XE+28,379.)]; EXB+=[(-34,411.),(34,381.)]                # шпильки/болты М12 выпускного коллектора (узел рис. 6, повёрнутый на 180° вокруг вертикали)
UP_=PB('упор горловины')[0]; UP_=frame((UP_[0,3],YE,UP_[2,3]),(0,-1,0),(1,0,0))
THB=[(THC[0]+a,THC[1]+b) for a in(-33,33) for b in(-36.5,36.5)]; HTB=[(HTC[0],HTC[1]-33),(HTC[0],HTC[1]+33)]
_a=np.array([-210,SY,ZF-15.]); _b=np.array([OIL[0],OIL[1],ZF-20.]); _d=unit(_b-_a); OD_=(frame(_a+_d*((-300.8-_a[0])/_d[0]),-_d),(-300.8-_a[0])/_d[0]); OP=(-282.,float((_a+_d*((-282-_a[0])/_d[0]))[1]))
Hc=cast_('head',head_,res=2.4,simplify=.3)
ZF0=ZF-5.
def over():
    """точные поверхности поверх литья: пояс, стаканы впуска, бобышки болтов, площадки — литьё оставляет только галтели"""
    e=[ext(OUT-off(OUT,-4.5)+(cc(75.2,RG)-cc(60,RG)),ZT-ZL-1,ZL+1),bevel(ISL.offset(.15),7,c=1.2).translate((0,0,ZL+2.1))]
    e+=[cyl(34.4,ZF-ZL-1,ZL+1).translate((x,y,0)) for x,y in((280,60),(0,60),(-280,60))]+[cyl(32.4,ZS-ZL-1,ZL+1).translate((x,y,0)) for x,y in HB[12:]]
    e+=[tf(ext(u2(slot2(74.4,27.4),circ2(35.4)),13,SLG-13),t) for t in INJ]+[tf(ext(FEX[-q].offset(.15),6,-6),Yb(q*XE,YE,ZE)) for q in(1,-1)]+[tf(ext(FMD.offset(.15),6,-6),Yb(0,YE,ZE)),tf(ext(FTH.offset(.15),6,-6),Xf(XF_,*THC)),tf(ext(FHT.offset(.15),6,-6),Xb(XR,*HTC))]
    return union(*e)
def relief():
    """дно клапанной полости: на 5 мм ниже опорных площадок пружин, стоек, болтов, штанг и заглушек"""
    pads=u2(cc(50,[(x,YV) for x in EX+IN]),[CrossSection.batch_hull([rect2(43,29,9,(x,SY-4)),circ2(29,(x,YST))]) for x in CX],cc(29,[(q*210,YL) for q in(1,-1)]),cc(37,HB[:9]),cc(29,PL_P),cc(28,[(t[0,3]+t[0,2]*(ZF-t[2,3])/t[2,2],t[1,3]+t[1,2]*(ZF-t[2,3])/t[2,2]) for t in TAP]),circ2(27,OP),[CrossSection.batch_hull([circ2(24,(x,YV)),circ2(24,(x+q*27,YV))]) for x,q in zip(EX,(-1,1,-1,1))])
    g=rnd(INNF-fil(pads,5),3.2); return ext(u2([q for q in g.decompose() if q.area()>900]),6,ZF0)
INNF=rnd(INN-cc(34,[(0,-119),(140,-119)]),3); PL_P=[(x,-15) for x in(140,0,-140,-283)]
def head():
    big=lambda z: box(800,500,200,at=(0,0,z),a='ccl')
    c=[big(ZT),box(800,500,200,at=(0,0,ZH),a='cch'),box(100,500,400,at=(XF_,0,400),a='lcc'),box(100,500,400,at=(XR,0,400),a='hcc'),box(800,100,400,at=(0,YLW,400),a='clc'),box(800,100,400,at=(0,YE,400),a='chc')]
    fl=u2([FEX[-q].translate((q*XE,ZE)) for q in(1,-1)],FMD.translate((0,ZE)),[circ2(26,(x,z)) for x,z in EXB]); c+=[tf(ext(rnd(rect2(592,63,8,(-2.5,404.5))-fl.offset(3),4),10,-3),Yb(0,YE,0))]                 # стенка между фланцами утоплена на 3 мм: нижний и верхний пояса и фланцы выступают
    c+=[ext(INNF,40,ZF),relief()]                                                                                 # дно клапанной полости; стенка справа — волнами
    c+=[cyl(37,60,ZF).translate((x,y,0)) for x,y in((281,62),(-281,62),(0,61.5))]+[cyl(37,60,ZS).translate((x+(2 if abs(x)>140 else -2)*(1 if x>0 else -1),y+2,0)) for x,y in HB[12:]]
    c+=[at(ext(u2(slot2(77,34),circ2(39)),70),t,0,SLG) for t in INJ]                                                                                             # площадки форсунок поперёк их оси
    c+=[cyl(17,120,ZH-1).translate((x,y,0)) for x,y in HB]
    for x in EX+IN: i=x in IN; c+=[cyl(18,80,390).translate((x,YV,0)),cyl(52 if i else 46,ZH+1+8-ZH,ZH-1).translate((x,YV,0)),cyl(40 if i else 35,12,ZH+7).translate((x,YV,0))]
    for t in TAP: g=t@Tr(0,0,(ZH-t[2,3])/t[2,2]); c+=[at(cyl(20,110),g,0,-10)]
    for t in INJ: c+=[at(union(cyl(10.5,60,-12),cyl(26.4,90,S0)),t,0)]+[tf(tap(10,1.5,21),t@Tr(s*24,0,SLG-20)) for s in(1,-1)]
    c+=[cyl(10,24,ZH-1).translate((x,y,0)) for x,y in WAT]+[cyl(13,12.5,ZH-.5).translate((x,y,0)) for x,y in WAT[:6]]+[cyl(30,6,ZH-1).translate((x,y,0)) for x,y in PLG]+[cyl(10.1,12,ZH-1).translate((x,y,0)) for x,y in DOW]
    c+=[cyl(20,30,428).translate((x,-15,0)) for x in PL59]+[cyl(52,16,ZT-14).translate((x,y,0)) for x,y in RG]+[cyl(49,1.2,ZT-15).translate((x,y,0)) for x,y in RG]
    c+=[tf(tap(12,1.75,21),Tr(x,YST,ZF-20)) for x in CX]+[tf(tap(12,1.75,36),Tr(q*210,YL,ZF-35)) for q in(1,-1)]
    c+=[tf(tap(8,1.25,h+1),Tr(x,y,ZT-h)) for (x,y),h in[(p,13) for p in BC]+[(BL,17)]]
    # масло: из блока вверх, косое сверление к задней стойке, подъём под стойку
    c+=[cyl(8,ZF-19-ZH+1,ZH-1).translate((OIL[0],OIL[1],0)),cyl(9,26,ZF-24).translate((*OP,0)),cyl(17,30,ZF).translate((*OP,0)),tf(cyl(6,OD_[1]),OD_[0]),tf(cyl(12,6),OD_[0]),tf(cyl(15,14.2,-14),OD_[0]),cyl(6,20,ZF-18).translate((-210,SY,0))]
    c+=[tf(cyl(11,22,-22,c2=0),Yb(x,YE,z)) for x,z in EXB]+[tf(cyl(7.1,17,-17),Xf(XF_,y,z)) for y,z in THB]+[tf(cyl(7.1,17,-17),Xb(XR,y,z)) for y,z in HTB]
    c+=[tf(cyl(54,14.5,-14.5),Xf(XF_,*THC)),tf(ext(slot2(40,28,90),18,-18),Xb(XR,*HTC)),tf(cyl(37,9,-9),Yb(0,YE,ZE))]+[tf(hull(ext(slot2(40,25,90),.1,-.1),ext(slot2(36,21,90),.1,-15)),Yb(s*XE,YE,ZE)) for s in(1,-1)]+[tf(cyl(7.1,17,-17),UP_),cyl(15.9,16,ZL-9).translate((*PW,0)),cyl(8,20,ZL-32).translate((*PW,0))]
    s=diff(union(Hc,over()),c); L=[q for q in s.decompose()]; s=max(L,key=lambda q:q.volume()).simplify(.08); return emboss(s,'245-1003015',frame((20,YLW,392),(0,1,0),(-1,0,0)),13,.7)
PL59=[140,0,-140,-283]
Hd=Part(head(),'paint_engine'); H=F.add(5,Hd)
# ═════════ прокладка головки, заглушки, втулки снизу ═════════
eu=(0,0,1)
og=rnd(fil(u2(rect2(606,234,24,(-2.5,-9.5)),cc(44,[(280,60),(-280,60),(280,-105),(-285,-105)])),30),6)-u2([rect2(38,11,2,(x,100.5)) for x in(140,0,-140)])
gh=u2([circ2(117,(c,0)) for c in CX],cc(17.6,HB),[circ2(22,(t[0,3],t[1,3])) for t in TAP],cc(11,WAT),circ2(9,tuple(OIL)),cc(10.6,DOW)); g74=asm(('Полотно прокладки',ext(og-gh,GSK-.04,ZD+.02),'gasket'),('Окантовка цилиндра',[ext(circ2(116.96,(c,0))-circ2(113.6,(c,0)),GSK-.02,ZD+.01) for c in CX],'steel',(0,0,25))); F.add(81,g74,ex=(0,0,-75))
F.add(80,Part(rev([(0,1.2),(12,1.2),(13,2.2),(13,5),(15,5),(15,.2),(0,.2)][::-1]),'steel'),[Tr(x,y,ZH) for x,y in PLG],ex=(0,0,-150))
F.add(79,Part(tube(13,10,11,c=.6),'brass'),[Tr(x,y,ZH+.3) for x,y in WAT[:6]],ex=(0,0,-165))
F.add(66,Part(rev([(0,0),(9,0),(10,1),(10,7),(8.4,7),(8.4,1.6),(0,1.6)]),'zinc'),[Tr(x,-15,ZF-7.2) for x in PL59],ex=(0,0,70))
F.add(58,Part(cyl(12.05,4,c=.8),'steel'),OD_[0]@Tr(0,0,.6),ex=(-70,0,0))
F.add(68,Part([(union([q for q,_ in fast.plug_cone(16.7,13,hexin=8).bodies]),'steel')]),Tr(*PW,ZL+4),ex=(0,0,45))
# ═════════ болты головки ═════════
w16=Part(tube(28,17,3,c=.4,ci=.4),'zinc'); b8=fast.bolt(16,140,1.5,b=48,k=10,mat='steel_dark'); b9=fast.bolt(16,118,1.5,b=44,k=10,mat='steel_dark')
for P,z,b,r in((HB[:12],ZF,b8,12),(HB[12:],ZS,b9,13)): F.add(11,w16,[Tr(x,y,z) for x,y in P],ex=(0,0,95)); F.add(r,b,[Tr(x,y,z+3) for x,y in P],ex=(0,0,125 if r==12 else 150))
# ═════════ кинематика: положение каждого клапана при показанном угле коленвала (рис. 4) и кулачках рис. 5 ═════════
SB=-10.2; tz=lambda t,z: t@Tr(0,0,(z-t[2,3])/t[2,2]); LR=(SZ-16.5-TAP[0][2,3])/TAP[0][2,2]                                                                                   # низ штанги в чашке толкателя; центр шара регулировочного винта (по оси штанги)
ysc=TAP[0][1,3]+TAP[0][1,2]*LR; ta=math.degrees(math.atan2(TAP[0][1,2],TAP[0][2,2]))                                                                                          # y шара; наклон оси
ZV=517.5; PAD=(YV-SY,21.8,16.)                                                                     # торец клапана; центр и радиус пятки коромысла
_K=ports(5)['кулачки']; _X=[float(t[0,3]) for t in port(5,'кулачки',F.base)]; _o=sorted(range(8),key=lambda i:-_X[i]); TH4=float(ports(4)['угол коленвала'].get('deg',0))
CAMH={float(t[0,3]):float(_K['lift'][_o[i]]) for i,t in enumerate(TAP)}                          # подъёмы толкателей — порт «кулачки» рис. 5 (кулачки там идут против тех же толкателей спереди назад)
cam_h=lambda x: CAMH[min(CAMH,key=lambda q:abs(q-x))]
def kin(x):
    """→ подъём толкателя, поворот коромысла (град. вокруг x), подъём клапана, рамка штанги"""
    t=min(TAP,key=lambda q:abs(q[0,3]-x)); h=cam_h(x); q0=SB+6; P=pt(t,(0,0,q0+h)); B0=np.array([0,ysc-SY,t[2,3]+t[2,2]*LR-SZ]); f=lambda a: np.linalg.norm(np.array([x,SY,SZ])+vec(Rx(-a),B0)-P)-(LR-q0)
    lo,hi=0.,25.
    for _ in range(50):
        m=(lo+hi)/2
        if f(m)<0: lo=m
        else: hi=m
    a=lo if h>1e-6 else 0.; zc=vec(Rx(-a),(0,PAD[0],PAD[1]))[2]; v=max(0.,ZV-(SZ+zc-PAD[2])) if a else 0.; B=np.array([x,SY,SZ])+vec(Rx(-a),B0)
    return h,-a,v,(frame(P,unit(B-P),(1,0,0))@Tr(0,0,-q0) if a else t)
KN={x:kin(x) for x in IN+EX}; VL={x:KN[x][2] for x in KN}; print('открыты клапаны (x: толкатель, коромысло°, клапан):',{x:tuple(round(float(q),2) for q in KN[x][:3]) for x in KN if KN[x][0]>0})
XT=[min(IN+EX,key=lambda x:abs(x-t[0,3])) for t in TAP]
# ═════════ клапаны ═════════
ZG0,ZG1=408.,466.; ZW=ZF+1.5; ZR=ZW+50; ZU=ZR+1.5
def valve(R,rs):
    zf=ZH+1.2; g=[(rs,ZU+4.0),(rs-.9,ZU+4.6),(rs-.9,ZU+6.4),(rs,ZU+7.0)]
    return Part(rev([(0,zf),(R-1,zf),(R,zf+.8),(R,zf+2.4),(R-4.2,zf+6.6),(R-9,zf+9.5),(rs+3,zf+17),(rs,zf+27)]+g+[(rs,ZV-1.2),(rs-1.2,ZV),(0,ZV)])-rev([(0,zf-1),(R-9,zf-1),(R-13,zf+1.6),(0,zf+1.6)]),'steel_bright')
def seat(Do,Di,R):
    zf=ZH+1.2; r=Di/2; return Part(rev([(R+.5,ZH+.15),(Do/2-.3,ZH+.15),(Do/2,ZH+.5),(Do/2,ZH+7.8),(r,ZH+7.8),(r,zf+2.5+(R-r)),(R+.15,zf+2.45),(R+.5,zf+2.2)]),'steel')
vi,ve=valve(24.,5.5),valve(21.,5.5); si,se=seat(51.95,40,24.),seat(45.95,35,21.)
VI=[Tr(x,YV,0) for x in IN]; VE=[Tr(x,YV,0) for x in EX]; VA=VI+VE; dn=lambda T: T@Tr(0,0,-VL[min(VL,key=lambda q:abs(q-T[0,3]))])
F.add(76,vi,[dn(t) for t in VI],ex=(0,0,-430)); F.add(77,si,VI,ex=(0,0,-330)); F.add(74,ve,[dn(t) for t in VE],ex=(0,0,-430)); F.add(75,se,VE,ex=(0,0,-330))
F.add(8,Part(rev([(5.55,ZG0),(7.4,ZG0),(9,ZG0+5),(9,ZG1-9),(8.2,ZG1-8.5),(8.2,ZG1-6),(9,ZG1-5.5),(9,ZG1-1),(8,ZG1),(5.55,ZG1)]),'cast_iron'),VA,ex=(0,0,45))
F.add(70,asm(('Манжета',rev([(9,ZG1-11),(11,ZG1-11),(11,ZG1+2),(7.8,ZG1+7),(5.52,ZG1+7),(5.52,ZG1+3.4),(7,ZG1+.4),(9,ZG1+.4)])-torus(16.4,1.65,ZG1+5.3),'rubber'),('Пружинное кольцо',torus(16.4,1.6,ZG1+5.3),'spring',(0,0,14))),VA,ex=(0,0,75))
F.add(78,Part(rev([(9.3,0),(22,0),(22.3,.5),(22.3,3),(21.7,3),(21.5,1.5),(9.3,1.5)]),'steel'),[Tr(x,YV,ZF) for x in IN+EX],ex=(0,0,100))
ATS=[Tr(x,YV,ZW) for x in IN+EX]; LV=sorted(set(round(v,3) for v in VL.values()))
for v in LV:                                                                                    # пружины открытых клапанов сжаты на подъём
    A=[t for t in ATS if round(VL[min(VL,key=lambda q:abs(q-t[0,3]))],3)==v]; F.add(69,spring(29,3.1,50-v,7,hand=-1) if 'hand' in inspect.signature(spring).parameters else spring(29,3.1,50-v,7),A,ex=(0,0,140)); F.add(45,spring(42.6,4.4,50-v,5.5),A,ex=(0,0,215))
F.add(71,Part(rev([(8.6,0),(21.5,0),(21.8,.4),(21.8,1.5),(8.6,1.5)]),'steel'),[dn(Tr(x,YV,ZR)) for x in IN+EX],ex=(0,0,275))
F.add(43,Part(rev([(7.1,0),(14.5,0),(15,1),(20.2,1),(20.6,1.6),(20.6,4),(14.5,5),(13.2,10.5),(12.6,11),(9.2,11)]),'steel_dark'),[dn(Tr(x,YV,ZU)) for x in IN+EX],ex=(0,0,300))
ks=rev([(5.55,.6),(7.0,.6),(9.0,11.0),(8.6,11.8),(5.55,11.8),(5.55,7.0),(4.65,6.4),(4.65,4.6),(5.55,4.0)]); kh=Part(ks^box(40,40,40,at=(.5,0,-5),a='lcl'),'steel'); F.add(42,kh,[dn(Tr(x,YV,ZU))@Rz(a) for x in IN+EX for a in(90,270)],ex=[(0,s*9,335) for x in IN+EX for s in(1,-1)])
# ═════════ толкатели, штанги, коромысла ═════════
tpp=Part(rev([(0,-18),(17.6,-18),(18,-17.4),(18,-15.2),(17.2,-14.6),(12.45,-11.2),(12.45,34),(11.6,35),(9,35),(9,-4),(5.6,-8.2),(0,-10.4)])-tf(cyl(5,40,-20,n=16),Tr(0,0,4)@Rx(90)),'steel'); F.add(73,tpp,[t@Tr(0,0,KN[x][0]) for t,x in zip(TAP,XT)],ex=(0,0,-520))
rodp=Part(union(rev([(0,SB),(3.5,SB+.7),(5.2,SB+3),(5.5,SB+6),(5.5,LR-14),(6.8,LR-10),(7.2,LR-7),(7.2,LR-.8),(6.4,LR),(0,LR)])-ball(10.3,(0,0,LR)))-cyl(3,LR+20,SB-2),'steel'); F.add(72,rodp,[KN[x][3] for x in XT],ex=(0,0,-360))
def rocker():
    """коромысло: ступица 28, клапанный носок (+y) с цилиндрической пяткой, глаз регулировочного винта (−y), двутавровые плечи. Оси: ось коромысел — x"""
    C=lambda r,p=(0,0): circ2(2*r,p); hl=CrossSection.batch_hull; e=ysc-SY+16.5*math.sin(math.radians(ta)); L=YV-SY; nose=hl([C(5,(L-5,19)),C(16,(L,21.8))^rect2(26,14,0,(L-1,12.7))]); T=PLANES['yz']; hub=ext(C(15.4),28,-14)
    web=u2(hl([C(12.5),C(8.5,(28,11.5))]),hl([C(8.5,(28,11.5)),C(6.5,(L-5,15.5))]),hl([C(12),C(8.5,(e,0))])); arm=ext(web,13,-6.5); rec=ext(web.offset(-3.6)-C(17)-C(10,(L-2,16))-C(12.5,(e,0)),20,3); arm=diff(arm,rec,ext(web.offset(-3.6)-C(17)-C(10,(L-2,16))-C(12.5,(e,0)),20,-23))
    s=tf(union(hub,arm),T); s=union(s,tf(ext(nose,17,-8.5),T)^ext(rect2(17,46,6,(0,L+12.6-23)),70,-20)); Te=Tr(0,e,0)@Rx(-ta); s=union(s,tf(cyl(20,16.5,-8.5,c=1),Te)); s=diff(s,tf(cyl(18,12,8.0),Te),tf(cyl(19.05,40,-20),T),tf(tap(10,1.25,40),Te@Tr(0,0,-20)),tf(cyl(4,30),Tr(0,-2,8)@Rx(25))); return Part(s,'forged'),Te
rk,TE=rocker(); RK=[Tr(x,SY,SZ)@Rx(KN[x][1]) for x in IN+EX]; SHX=(-150,-420,60); S_=np.array(SHX,float)
F.add(6,rk,RK,ex=[S_+[.5*(x+70),0,0] for x in IN+EX])
Tsc=TE@Tr(0,0,-16.55)                                                                                                                             # центр шара
scr=Part(diff(union(ball(9.9),cyl(6.6,5,3),tf(fast.rod(10,1.25,34,c0=.8,c1=1),Tr(0,0,6))),box(1.8,14,3,at=(0,0,37.6),a='ccl')),'steel_dark',proxy=union(ball(9.9),cyl(6.6,5,3),cyl(8.7,33,6))); F.add(59,scr,[r@Tsc for r in RK],ex=[S_+[.5*(x+70),0,-60] for x in IN+EX])
F.add(52,fast.nut(10,1.25,S=14,m=7,mat='steel_dark'),[r@TE@Tr(0,0,8.05) for r in RK],ex=[S_+[.5*(x+70),0,38] for x in IN+EX])
# ось
XA=253.
def shaft_():
    s=tf(cyl(19,2*XA,-XA,c=.8),PLANES['yz']); c=[tf(cyl(9,2*XA+2,-XA-1),PLANES['yz'])]+[tf(tap(12,1.5,18.5),Tr(q*XA,0,0)@(Ry(-90) if q>0 else Ry(90))@Tr(0,0,-.5)) for q in(1,-1)]+[cyl(4,12,-12).translate((x,0,0)) for x in IN+EX]+[cyl(6,12,-12).translate((-210,0,0)),tf(cyl(7.4,14,0),frame((-70,0,0),(0,-1,0)))]
    return Part(diff(s,c),'steel_bright')
F.add(10,shaft_(),Tr(0,SY,SZ),ex=S_)
F.add(7,spring(27.5,2.4,58.2,5,ends='closed'),[frame((x-29.1,SY,SZ),(1,0,0)) for x in(140,0,-140)],ex=[S_+[.5*(x+70),0,0] for x in(140,0,-140)])
F.add(56,Part(tube(31,12.4,2,c=.4),'steel'),[frame((q*(XA+.1),SY,SZ),(q,0,0)) for q in(1,-1)],ex=[S_+[q*150,0,0] for q in(1,-1)])
pl51=Part(union(hexp(17,8),cyl(18.5,2),tf(fast.rod(12,1.5,14,c0=1.2),Tr(0,0,-14)),cyl(10,.1,-.05)),'zinc',proxy=union(hexp(17,8),cyl(11,14,-14))); F.add(57,pl51,[frame((q*(XA+2.1),SY,SZ),(q,0,0)) for q in(1,-1)],ex=[S_+[q*190,0,0] for q in(1,-1)])
# стойки
def stand(end,oil=False,fix=False):
    """стойка: ступица оси, бобышка под шпильку, основание; крайняя — с дополнительной ногой под болт между пружинами. x=0,y=0,z=0 — под осью на дне полости"""
    h=SZ-ZF; ys=YST-SY; T=PLANES['yz']; C=lambda r,p=(0,0): circ2(2*r,p); hl=CrossSection.batch_hull
    fo=CrossSection.batch_hull([rect2(38,24,8,(0,-4)),circ2(24.5,(0,ys))]); foot=ext(fo,9)+ext(rnd(fo^rect2(24,80,0,(0,10)),6),14); body=u2(hl([C(15.5,(0,h)),rect2(26,2,0,(0,8))]),hl([C(15.5,(0,h)),rect2(25,2,0,(ys,h+9)),rect2(25,2,0,(ys,8))]))
    s=union(foot,tf(ext(body,16,-8),T),tf(ext(C(15.5,(0,h)),24,-12),T),cyl(24,h+10).translate((0,ys,0)))
    pk=body.offset(-5)-C(20,(0,h))-rect2(28,200,0,(ys,40)); s=diff(s,tf(ext(pk,10,4),T),tf(ext(pk,10,-14),T))
    if end:
        yb=YL-SY; s=union(s,cyl(23,50).translate((0,yb,0)),tf(ext(poly2([(ys,35),(yb,37),(yb,49),(ys,h+8)],3),6,-3),T),tf(ext(poly2([(ys+8,0),(yb,0),(yb,8),(ys+8,8)]),6,-3),T)); s=diff(s,cyl(13.4,80,-5).translate((0,yb,0)),cyl(27,40,50).translate((0,yb,0)))
    c=[box(60,60,40,at=(0,ys-12.6,h+10),a='cll'),tf(cyl(19.04,60,-30),Tr(0,0,h)@T),cyl(13,120,-5).translate((0,ys,0)),tf(cyl(27.6,60),Tr(0,-30,-1))]
    if oil: c.append(cyl(6,h-5,-1))
    if fix: c+=[tf(tap(10,1.5,20),frame((0,0,h),(0,-1,0))@Tr(0,0,6)),tf(cyl(24,20,14.9),frame((0,0,h),(0,-1,0)))]
    return Part(diff(s,c),'cast_iron')
ex_st=lambda x: S_+[.5*(x+70),0,0]
for r,x,p in((54,210,stand(1)),(55,-210,stand(1,oil=True)),(49,-70,stand(0,fix=True)),(50,70,stand(0))): F.add(r,p,Tr(x,SY,ZF),ex=ex_st(x))
TFX=frame((-70,SY-14.9,SZ),(0,-1,0)); F.add(48,F.P(48),TFX,ex=ex_st(-70)+[0,-60,0]); fx=Part(union(hexp(17,7),tf(fast.rod(10,1.5,9),Tr(0,0,-9)),cyl(7,8,-16,c=.8),cyl(8,.1,-.05)),'zinc',proxy=union(hexp(17,7),cyl(8.8,9,-9),cyl(7,8,-16))); F.add(47,fx,TFX@Tr(0,0,2.5),ex=ex_st(-70)+[0,-85,0])
F.add(53,F.P(53),[Tr(q*210,YL,ZF+50) for q in(1,-1)],ex=[ex_st(q*210)+[0,0,55] for q in(1,-1)]); F.add(51,F.P(51),[Tr(q*210,YL,ZF+52.5) for q in(1,-1)],ex=[ex_st(q*210)+[0,0,80] for q in(1,-1)])
ZN=SZ+10.; st=fast.stud(12,112,b_in=19,b_out=52,P=1.75); F.add(9,st,[Tr(x,YST,ZF) for x in CX],ex=(0,0,95)); F.add(41,F.P(41),[Tr(x,YST,ZN) for x in CX],ex=(0,0,165))
# ═════════ прокладка и крышка головки, стаканы впуска ═════════
ZC0,ZC1=ZT+1,ZT+58.5; BE=ZT+1; E12,E42,E40,E32,E33=400,440,500,540,545
g12=Part(ext(OUT-INN-cc(52.6,RG)-cc(9,BC)-circ2(9,BL),.96,ZT+.02),'gasket'); F.add(16,g12,ex=(0,0,E12))
def cover():
    """крышка головки (литьё): нижний и верхний фланцы, стенка с рёбрами и пояском, проходы впуска, приливы под болты"""
    z0,z1=ZC0,ZC1; ring=cc(62,RG); lug=LUG
    OT=fil(u2(OUT,lug),7); wo=OUT.offset(-6,JoinType.Round,2,40); wi=P0.offset(-11,JoinType.Round,2,40)-ring; band=OUT.offset(-1.5,JoinType.Round,2,40)-wi
    rb=u2([rect2(4,400,0,(x,0)) for x in(-245,-222,-205,-170,-85,-28,28,85,110,170,205,238)],[rect2(700,4,0,(0,y)) for y in(-95,-50,-14)],[rect2(4,200,0,(0,0)).rotate(a).translate((x,0)) for a,x in((38,287),(-38,-292))])
    s=union(ext(OUT-INN,7,z0),ext(OT-(TOP-ring),7,z1-7),ext(wo-wi,z1-z0,z0),ext(OUT.offset(-3,JoinType.Round,2,40)-wi-cc(44,BC),4,z0+27),diff(ext((rb^band)-cc(44,BC),z1-z0-2,z0+1),[cyl(19,30,z1-48).translate((x,y,0)) for x,y in DNB]),ext(u2(cc(22,UPB),cc(23,DNB)),18,z1-18),*[hull(cyl(19,1,z1-18).translate((x,y,0)),cyl(4,1,z1-34).translate((x+(q*RX-x)*.42,y+(44-y)*.42,0))) for q in(1,-1) for x,y in UPB if x*q>0],cyl(20,z1-z0,z0).translate((*BL,0)))
    s=union(s,ext(cc(25,BC)^wo,41,z0))
    c=[ext(cc(44,RG),80,z0-5),ext(cc(52,RG),15,z0-.01),ext(cc(49,RG),1,z0+14.5)]+[ext(CrossSection.batch_hull([circ2(18,(x,y)),circ2(18,(x*1.12,y*1.0+(22 if y>0 else -22)))]),29,z0+7) for x,y in BC]+[cyl(9,20,z0-1).translate((x,y,0)) for x,y in BC]
    c+=[cyl(9,80,z0-1).translate((*BL,0))]+[tf(tap(8,1.25,19),Tr(x,y,z1-18.4)) for x,y in UPB]+[cyl(9,30,z1-20).translate((x,y,0)) for x,y in DNB]+[cyl(2.5,6,z1-5).translate((*p,0)) for p in PIN]
    return diff(s,c)
PIN=[(286,-60),(-291,-60)]
F.add(46,Part(cover(),'paint_engine'),ex=(0,0,E42)); w8=F.P(15)
F.add(63,F.P(63),[Tr(x,y,ZC0+7+(0 if i==1 else 2)) for i,(x,y) in enumerate(BC)],ex=(0,0,E42+35)); F.add(15,w8,[Tr(x,y,ZC0+7) for i,(x,y) in enumerate(BC) if i!=1],ex=(0,0,E42+18))
F.add(67,Part(diff(cyl(51.9,28,ZT-13.5,c=.8),cyl(44,40,ZT-18),torus(49.5,2.8,ZT-6.6),torus(49.5,2.8,ZT+7.6)),'alu'),[Tr(x,y,0) for x,y in RG],ex=(0,0,105)); F.add(65,Part(torus(49.5,2.7),'rubber'),[Tr(x,y,z) for x,y in RG for z in(ZT-6.6,ZT+7.6)],ex=[(0,0,e) for _ in RG for e in(70,140)])
F.add(30,Part(cyl(2.5,10,ZC1-4.8,c=.3),'steel'),[Tr(*p) for p in[(a,b,0) for a,b in PIN]],ex=(0,0,E42+28))
# ═════════ колпак, гайки, сапун ═════════
ZK=ZC1+1; ZKT=ZT+96.0; F.add(44,Part(ext(C32-TOP-circ2(9,BL)-cc(3,PIN),.96,ZC1+.02),'gasket'),ex=(0,0,E40)); BR=(0.,-45.); B4=[(x+BR[0],y+BR[1]) for x in(31,-31) for y in(31,-31)]
def cap_():
    bd=C32.offset(-8,JoinType.Round,2,40)-circ2(24,BL); s=sunion(sprism(C32,6,ZK,r=1.2,rb=0),sprism(bd,ZKT-6-ZK,ZK,r=8,rb=0),sprism(C32.offset(-24,JoinType.Round,2,40),6,ZKT-9.5,r=3,rb=0),sprism((92,92,12),10,ZKT-10,r=1).mv(*BR),*[scyl(37,14,ZKT-13,r=1.2).mv(x,YST) for x in CX],scyl(24,9,ZK,r=1).mv(*BL),*[sbox(5,92,7,2,at=(x,YST-2,ZKT-9.5)) for x in(-245,245)],k=3.5)
    return s.core(sinter(sprism(C32.offset(-12,JoinType.Round,2,40)-circ2(31,BL),ZKT-10-ZK+20,ZK-20,r=6,rb=0)))
k32=cast_('cap',cap_,res=2.0,simplify=.18)
c=[box(800,400,50,at=(0,0,ZK),a='cch'),box(800,400,50,at=(0,0,ZKT),a='ccl'),cyl(9,80,ZK-2).translate((*BL,0)),cyl(26,30,ZK+8).translate((*BL,0)),cyl(42,40,ZKT-30).translate((*BR,0)),cyl(56,10,ZKT-3).translate((*BR,0)),cyl(48,4,ZKT-5).translate((*BR,0))]+[cyl(20,40,ZKT-30).translate((x,YST,0)) for x in CX]+[cyl(2.7,6,ZK-1).translate((*p,0)) for p in PIN]+[tf(cyl(7.1,40,-13),Tr(x,y,ZKT)) for x,y in B4]
rib_b=[cyl(16,14,ZKT-14).translate((x,y,0)) for x,y in B4]; F.add(36,Part(diff(union(k32,rib_b),c),'paint_engine'),ex=(0,0,E32))
F.add(15,w8,Tr(*BL,ZK+8),ex=(0,0,E32+95)); F.add(38,F.P(38),Tr(*BL,ZK+10),ex=(0,0,E32+125))
F.add(27,Part(tube(30,18.2,3,c=.8),'rubber'),[Tr(x,YST,ZKT) for x in CX],ex=(0,0,E32+45)); F.add(28,Part(tube(30,18.4,2,c=.3),'zinc'),[Tr(x,YST,ZKT+3) for x in CX],ex=(0,0,E32+68))
n25=diff(union(hexp(24,12),rev([(0,12),(10.5,12),(9,14.5),(0,14.5)]),cyl(17.8,8,-7),tf(fast.rod(17.8,1.5,14.1,c0=1),Tr(0,0,-21))),tf(tap(12,1.75,26),Tr(0,0,-21.5)),cyl(13,1.2,-21.2)); F.add(29,Part(n25,'zinc',proxy=diff(union(hexp(24,12),cyl(17.4,21,-21)),cyl(12,26,-21.5))),[Tr(x,YST,ZKT+5) for x in CX],ex=(0,0,E32+100))
# сапун
g27=gasket(B4,9,18,outline=rect2(88,88,13,BR)-circ2(57,BR)-cc(9,B4),t=.96,mat='gasket'); F.add(31,g27,Tr(0,0,ZKT+.02),ex=(0,0,E32+55)); ZB=ZKT+1
F.add(35,Part(union(rev([(13.2,-13),(14.6,-13),(14.6,-3),(27.6,-3),(27.6,-1.5),(14.6,-1.5),(14.6,5),(15.4,6),(14.6,7),(14.6,11),(15.4,12),(14.6,13),(14.6,23),(13.2,23)]),rev([(15,-3),(20.5,-3),(20.5,-7),(9,-16.5),(9,-19),(7.8,-19),(7.8,-16),(19.2,-6.5),(19.2,-1.6),(15,-1.6)]),diff(cyl(18,11.5,-29),cyl(15.6,20,-30),box(8,30,7.5,at=(4,0,-29),a='lcl'))),'steel'),Tr(*BR,ZKT),ex=(0,0,E32+85))
F.add(34,Part(rev([(15.6,-1.5),(27.4,-1.5),(27.8,.2),(27.8,6.4),(26.4,6.4),(26.2,.2),(17,.2),(17,3),(15.6,3)]),'steel'),Tr(*BR,ZKT),ex=(0,0,E32+125))
def breather():
    f=rect2(88,88,12); s=union(ext(f,7),ext(f-rect2(74,74,8),9.5),hull(ext(rect2(74,74,10),1,6),ext(rect2(30,30,10),1,38)),*[cyl(15,9.5).translate((x,y,0)) for x in(31,-31) for y in(31,-31)]); T=frame((14,0,29),(1,0,.05)); s=union(s,tf(cyl(24,52,c2=1),T),tf(torus(24,2,48),T))
    cv=hull(ext(rect2(62,62,8),1,-1),ext(rect2(22,22,8),1,33.5)); cv=cv^cyl(62,80,-1); s=diff(s,cv,tf(cyl(18,80,-10),T),[cyl(9,60,-1).translate((x,y,0)) for x in(31,-31) for y in(31,-31)],[cyl(17,40,9.5).translate((x,y,0)) for x in(31,-31) for y in(31,-31)]); return Part(s,'alu_cast'),T
br,TB=breather(); F.add(32,br,Tr(*BR,ZB),ex=(0,0,E32+160)); F.bolt_up([Tr(x,y,ZB+9.5) for x,y in B4],0,top=[15,33],ex=(0,0,E32+185)); F.port('сапун',Tr(*BR,ZB)@TB@Tr(0,0,52),'патрубок сапуна Ø24 под шланг',D=24)
# ═════════ впускной коллектор ═════════
ZM=ZC1+1; X1M=308.; X2M=-150.; RT=31.
B17=[(MY+42*math.cos(math.radians(a)),MZ+42*math.sin(math.radians(a))) for a in(82,205,335)]; PLT=[(226,84.5,MZ+1),(258,84.5,MZ+1)]; FL=(222.,44.,MZ+33.); BP=(104.,16.,MZ+24.)      # болты трубы; футорки; площадка фланца поз. 19; прилив с пробкой
foot=fil(u2(cc(74,RG),LUG,rect2(300,17,3,(0,34.5)),rect2(60,40,6,(RX,60)),rect2(60,40,6,(-RX,60))),9)-C32.offset(1.2,JoinType.Round,2,40)
def manif():
    cx=lambda d,a,b,r=0: scyl(d,b-a,0,r=r).tf(Xf(a,MY,MZ)); s=sunion(cx(2*RT,X2M,X1M-2),ssphere(2*RT).mv(X2M,MY,MZ),*[scyl(60,40,ZM).mv(x,y) for x,y in RG],*[sbox(56,40,34,8,at=(q*RX,58,ZM)) for q in(1,-1)],sprism(foot,10,ZM-1,r=1,rb=0),sbox(290,13,30,3,at=(0,36,ZM)),*[scyl(21,16,ZM,r=1).mv(x,y) for x,y in UPB],*[scyl(21,17,ZM).mv(x,y) for x,y in DNB],
        sprism(flange_outline(B17,21,body=circ2(72,(MY,MZ)),hull=True),16,-16).tf(Xf(X1M)),*[scyl(18,24,-26).tf(Xf(X1M,*B17[i])) for i in(0,2)],sbox(66,20,34,3,at=(239,74.5,MZ+1),a='ccc'),sprism(slot2(62,34,35),16,FL[2]-15).mv(*FL[:2]),sprism((25,25,7),27,BP[2]-27,r=1).mv(*BP[:2]),sbox(16,24,14,3,at=(BP[0],28,BP[2]-22)),scyl(25,12,-10).tf(Xb(X2M-RT-3,MY,MZ)),k=5)
    return s.core(sunion(cx(2*RT-10,X2M,X1M+10),ssphere(2*RT-10).mv(X2M,MY,MZ),*[scyl(44,44,ZM-6).mv(x,y) for x,y in RG],k=6))
mk=cast_('manif',manif,res=1.8,simplify=.22)
c=[box(800,400,50,at=(0,0,ZM),a='cch'),box(50,200,200,at=(X1M,MY,MZ),a='lcc'),box(66,20,60,at=(239,84.5,MZ),a='clc'),box(90,70,20,at=FL,a='ccl'),cyl(30,20,BP[2]).translate((*BP[:2],0)),box(20,60,60,at=(X2M-RT-3,MY,MZ),a='hcc')]
c+=[cyl(9,40,ZM-1).translate((x,y,0)) for x,y in UPB]+[cyl(17,60,ZM+15).translate((x,y,0)) for x,y in UPB]+[tf(tap(8,1.25,15),Tr(x,y,ZM-.5)) for x,y in DNB]+[tf(tap(8,1.25,20),Xf(X1M,*p)@Tr(0,0,-19.5)) for p in B17]
FM=[Tr(*FL)@Rz(35)@Tr(s*20,0,0) for s in(1,-1)]; c+=[tf(union(tap(16,1.5,13).translate((0,0,-12.5)),cyl(9,40,-40)),Yf(*p)) for p in PLT]+[tf(tap(6,1.0,13),t@Tr(0,0,-12.5)) for t in FM]+[tf(cyl(9,30,-29),Tr(*FL)),tf(cyl(9.0,14,-13.5),Tr(*BP)),tf(cyl(4,40,-38),Tr(*BP)@Rx(-28)),tf(union(tap(10,1.0,14).translate((0,0,-13.5)),cyl(7,24,-24)),Xb(X2M-RT-3,MY,MZ))]
F.add(37,Part(diff(mk,c),'alu_cast'),ex=(0,0,E33+15)); e33=lambda *d: tuple(np.array([0,0,E33+15.])+d)
for q in(1,-1):
    o=foot^rect2(400,300,0,(q*200,0)); o=o-circ2(46,(q*RX,RY))-cc(9,UPB+DNB); F.add(17,Part(ext(o.offset(-.4),.96,ZC1+.02),'paronite'),ex=(0,0,E33-20))
F.add(15,w8,[Tr(x,y,ZM+15) for x,y in UPB],ex=e33(0,0,50)); F.add(14,F.P(14),[Tr(x,y,ZM+17) for x,y in UPB],ex=e33(0,0,75)); Dn=[Tr(x,y,ZC1-18)@Rx(180) for x,y in DNB]; F.add(15,w8,Dn,ex=(0,18,E42-25)); F.add(14,F.P(14),[t@Tr(0,0,2) for t in Dn],ex=(0,18,E42-65))
ft=Part(diff(union(hexp(19,6),tf(fast.rod(16,1.5,11.5,c0=1),Tr(0,0,-11.5)),cyl(14,.1,-.05)),tf(tap(10,1.0,20),Tr(0,0,-12.5))),'zinc',proxy=diff(union(hexp(19,6),cyl(15,11.5,-11.5)),cyl(10,30,-13))); F.add(18,ft,[Yf(*p) for p in PLT],ex=e33(0,70,0))
ofl=slot2(60,32)-cc(6.8,[(20,0),(-20,0)]); F.add(22,Part(ext(ofl-circ2(11),.96,.02),'gasket'),Tr(*FL)@Rz(35),ex=e33(0,0,40)); pc=fast.plug_cone(9.8,9,mat='zinc'); pl22=Part(union(pc.bodies[0][0],hexp(12,7,-.01)),'zinc',proxy=union(cyl(8.6,9,-9),hexp(12,7)))
f19=Part(diff(ext(slot2(60,32),6,1)+ext(slot2(57,29),7,1)+cyl(20,11,1,c2=1),[cyl(6.8,30,-1).translate((s*20,0,0)) for s in(1,-1)],cyl(9.1,30,-1)),'steel'); F.add(23,f19,Tr(*FL)@Rz(35),ex=e33(0,0,60)); F.bolt_up([t@Tr(0,0,8) for t in FM],0,top=[24,25],ex=e33(0,0,75))
F.add(26,pl22,[Tr(FL[0],FL[1],FL[2]+12.05),Tr(*BP)],ex=[e33(0,0,125),e33(0,0,70)])
cw=fast.seal_washer(10.2,16,1.5); p35=Part(union(hexp(14,7),cyl(14.5,1.6),tf(fast.rod(10,1.0,11,c0=.8),Tr(0,0,-11)),cyl(8.6,.1,-.05)),'zinc',proxy=union(hexp(14,7),cyl(9.2,11,-11))); PT=[Xb(X2M-RT-3,MY,MZ),Tr(*OP,ZF)]
F.add(40,cw,PT,ex=[e33(-60,0,0),(0,0,55)]); F.add(39,p35,[t@Tr(0,0,1.5) for t in PT],ex=[e33(-85,0,0),(0,0,80)])
# труба воздухоподводящая
o17=flange_outline(B17,21,body=circ2(74,(MY,MZ)),hull=True); G17=tf(ext(o17-circ2(53,(MY,MZ))-cc(9,B17),.96,.02),Tr(X1M,0,0)@PLANES['yz']); F.add(19,Part(G17,'gasket'),ex=e33(75,0,0))
T17=Xf(X1M+1); t17=union(ext(o17,9),tf(union(rev([(29,0),(33,0),(31,16),(30,30),(30,76),(31.4,79),(31.4,83),(30,86),(30,92),(26,92),(26,0)])),Tr(MY,MZ,0))); t17=diff(t17,tf(cyl(52,120,-5),Tr(MY,MZ,0)),[cyl(9,20,-1).translate((*p,0)) for p in B17],[cyl(17,60,9).translate((*p,0)) for p in B17])
F.add(21,Part(t17,'alu_cast'),T17,ex=e33(150,0,0)); F.bolt_up([T17@Tr(*p,9) for p in B17],0,top=[15,20],ex=e33(215,0,0))
# ═════════ патрубок отопителя ═════════
HTF=Xb(XR,*HTC); HO=[(0,-33),(0,33)]; o57=flange_outline(HO,26,body=50,hull=True); F.add(64,Part(ext(o57-slot2(42,30,90)-cc(9,HO),.96,.02),'paronite'),HTF,ex=(-60,0,0))
TPO=frame((0,-3,6),(0,-math.sin(math.radians(14)),math.cos(math.radians(14))),(1,0,0))      # патрубок приподнят на 14°: проходит над профилем люка КПП (рис. 60)
SB_=frame((13,-1,11.0),(.98,-.2,0)); LPO=45.5      # бобышка датчика; длина патрубка: на 4,5 мм короче, чтобы торец и фланец рис. 84 отошли от задней панели капота
def patr():
    s=sunion(sprism(o57,10,1,r=1,rb=0),sprism(circ2(42),16,1,r=6),scyl(25,LPO+4,0).tf(TPO),scyl(29,22,0,r=1).tf(SB_),k=4).core(stube([(0,0,-2),tuple(TPO[:3,3]),tuple(TPO[:3,3]+TPO[:3,2]*70)],18),scyl(30,12,-2,r=5)); s=s.cast(res=1.3,simplify=.12)
    s=union(s,tf(torus(25,2.4,LPO-3),TPO)); return diff(s,box(100,100,20,at=(0,0,1),a='cch'),[cyl(9,40).translate((*p,0)) for p in HO],[cyl(17,13,11).translate((*p,0)) for p in HO],tf(cyl(18,40,14),TPO),tf(union(tf(tap(14,1.5,17).translate((0,0,6)),Rz(-110)),cyl(12.7,17,-6)),SB_),tf(box(80,80,20,at=(0,0,LPO),a='ccl'),TPO))
pt54=Part(patr(),'alu_cast'); F.add(60,pt54,HTF,ex=(-110,0,0))
F.add(15,w8,[HTF@Tr(*p,11) for p in HO],ex=(-175,0,0)); F.add(62,F.P(62),HTF@Tr(*HO[0],13),ex=(-200,0,0)); F.add(63,F.P(63),HTF@Tr(*HO[1],13),ex=(-200,0,0))
# ═════════ пропуски и порты ═════════
F.skip([1,2],'ASM',of=[5,8,74,75,76,77,79,80]); F.skip(3,'ASM',of=[46,37]); F.skip(4,'ASM',of=[59,52])
F.port('коллектор выпускной',[Yb(XE,YE,ZE),Yb(0,YE,ZE),Yb(-XE,YE,ZE)],'окна выпуска на правой стенке y=−128 (+Z вправо): переднее x=262, среднее, заднее x=−262; крайние — овал 38×23 (высокий), среднее — Ø37; фланцы ниже z=364 не опускать',D=37); F.port('коллектор выпускной болты',[Yb(x,YE,z) for x,z in EXB],'М12, глубина 22: по 2 на окно — переднее, заднее, среднее; у крайних верхний болт — наружный, у среднего верхний — ближе к заднему торцу (узел рис. 6 повёрнут на 180°)',d=12,P=1.75,h=22)
F.port('впуск',Xf(X1M+93,MY,MZ),'конец воздухоподводящей трубы, наружный Ø60 под рукав',D=60.0); F.port('термостат',Xf(XF_,*THC),'передний торец: площадка 88×94, окно Ø54 (+Z вперёд, +X влево)',D=54,L=66,W=73); F.port('термостат болты',[Xf(XF_,y,z) for y,z in THB],'М8, глубина 16: справа низ, справа верх, слева низ, слева верх',d=8,P=1.25,h=16)
F.port('отвод отопителя',HTF@TPO@Tr(0,0,LPO),'патрубок отопителя Ø25 под шланг (+Z назад и вверх 14°)',D=25); F.port('датчик температуры',HTF@SB_@Tr(0,0,22),'бобышка М14×1,5 в патрубке отопителя',d=14,P=1.5,h=16)
F.port('форсунки',INJ,'гнёзда: начало — носок распылителя, +Z по оси наружу (наклон 30° влево), +X вперёд; отверстие Ø10,5, выше расточка Ø26,4',s0=S0,flange=SLG,D=26.4); F.port('форсунки болты',[t@Tr(s*24,0,SLG) for t in INJ for s in(1,-1)],'М10, глубина 20, по 2 на форсунку (на площадке фланца)',d=10,P=1.5,h=20)
F.port('пневмокорректор',[Yf(p[0],p[1]+6,p[2]) for p in PLT],'футорки коллектора М10×1 под болты-штуцеры трубок 6 и 7 рис. 9 (+Z влево)',d=10,P=1.0,h=16); F.port('крышка верх',Tr(*BR,ZKT),'верх колпака головки',z=ZKT); F.port('гайки колпака',[Tr(x,YST,ZKT+19.5) for x in CX],'верх гаек колпака')
F.port('толкатели',[t@Tr(0,0,-18) for t in TAP],'тарелки толкателей Ø36: начало — рабочая плоскость (+Z вертикально вверх, y=−88) при клапане на седле; затылок кулачка R=19 от оси распредвала, подъём 7,5; lift — действительные подъёмы при показанном угле коленвала',D=36,r=19.0,lift=[float(KN[x][0]) for x in XT]); F.port('упор горловины болт',UP_,'М8 в правой стенке под упор маслозаливной горловины',d=8,P=1.25,h=16)
F.view=dict(dir='128,28',ex=1.0)
F.notes+=['Рис. 3: выпускные окна — на правой стенке головки: крайние проходят между штангой и угловым болтом, средний сдвоенный канал обходит болт головки с двух сторон и выходит между штангами цилиндров 2 и 3; отверстия и ушки фланцев — по коллектору и прокладкам рис. 6 (поз. 20, 22, 23)',
 'Рис. 3: ряд клапанов y=−8, ось коромысел y=−55, штанги и толкатели вертикально на y=−88 — по поперечному разрезу Д-245; отношение плеч коромысла 1,42 получается из этих размеров',
 f'Рис. 3: клапаны, коромысла, штанги и толкатели стоят в действительном положении для угла коленвала {TH4:.0f}° после ВМТ цилиндра 1: подъёмы взяты с кулачков рис. 5',
 'Рис. 3: головка построена по отверстиям блока рис. 2; высота 96,5 мм, клапаны Ø48/Ø42 и ход пружин приняты по пропорциям чертежа; сверление масла к стойкам закрыто приливом внутри рубашки','Рис. 3: у одного из четырёх угловых болтов крышки нет пружинной шайбы — в каталоге шайб 21 на 22 болта']
F.save()
