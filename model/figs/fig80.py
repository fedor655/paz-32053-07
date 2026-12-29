"""Рис. 80 — дверь водителя с остеклением: каркас с облицовкой, петли, ограничитель, замок с приводом, ручки, окно со сдвижным стеклом."""
import sys,os; sys.path.insert(0,os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from registry import *; import layout as LY; from layout import *; from sheet import *; import sheet as SHT
from scipy.interpolate import PchipInterpolator
F=Fig(80); A=F.add; pb,pa,zw='paint_body','paint_accent','zinc_white'
# ════════ плоская развёртка борта (как в fig66.py): x = X, y = Z машины, z = наружу (глубина d = −z) ════════
_c=CONTOUR[CONTOUR[:,1]<2760]; _y=PchipInterpolator(_c[:,1],_c[:,0]); _dy=_y.derivative()
# ── передний загиб борта (X > ≈650, layout.py «Обводы кузова»): на сколько поверхность у X отходит внутрь от прямого борта. Угол кузова в плане — дуга RC_F, начало дуги XT(z)
def _bow():
    Z=_c[:,1]; w,rc,b=np.array([LY._shape(z)[:3] for z in Z]).T; k=2*b/950**2; q=w-rc
    for _ in range(12): q=w-rc+rc*np.sin(np.arctan(k*q))
    xt=LY._XF(Z)-b*(q/950)**2-rc*np.cos(np.arctan(k*q)); D=lambda x: rc-np.sqrt(np.maximum(rc**2-np.maximum(x-xt,0)**2,1)); e=D(815.)-np.array([side_y(z)-side_pt(815.,z)[0][1] for z in Z]); return [PchipInterpolator(Z,v) for v in(xt,rc,e)]
_xt,_rc,_eb=_bow()
def bend_in(x,z):
    x,z=np.asarray(x,float),np.clip(np.asarray(z,float),_c[0,1],_c[-1,1]); r=_rc(z); return r-np.sqrt(np.maximum(r*r-np.maximum(x-_xt(z),0)**2,1.))-_eb(z)*np.clip((x-740.)/75.,0,1)
def PN(x,z):
    """точка поверхности борта, наружная нормаль и вектор глубины v: v лежит в плоскости X=const, v·n=1 — глубина мерится по нормали, а стенки стоек и петель остаются в своих плоскостях X"""
    x,z=np.broadcast_arrays(np.asarray(x,float),np.asarray(z,float)); f=lambda a,b: _y(b)-bend_in(a,b); e=.05; gx=(f(x+e,z)-f(x-e,z))/.1; gz=(f(x,z+e)-f(x,z-e))/.1; n=np.stack([-gx,np.ones_like(gx),-gz],-1); l=np.linalg.norm(n,axis=-1,keepdims=True); v=n*[0,1,1]; return np.stack([x,f(x,z),z],-1),n/l,v*l/(v*v).sum(-1,keepdims=True)
def W(s,tol=.15):
    lo,hi=bbox(s); g=lambda x,z: PN(x,z)[0]
    def fn(V): p,_,v=PN(V[:,0],V[:,1]); return p+v*V[:,2:3]
    return SHT._warp(s,I(),[(ax,SHT._dyad(g,ax,lo,hi,tol)) for ax in(0,1)],fn)
def Wd(s,tol=.15):
    """то же для тел, вычерченных по глубине (z = d, в кабину)"""
    fl=lambda b: b.transform(np.array([[1,0,0,0],[0,1,0,0],[0,0,-1,0]],float)); return W(fl(s) if isinstance(s,Manifold) else Part([(fl(b),m) for b,m in s.bodies]),tol)
def T(x,z,d=0,back=True):
    """рамка на поверхности борта: +Z наружу по нормали, +X назад, +Y вверх"""
    p,n,_=PN(x,z); return frame(p-n*d,n,(-1 if back else 1,0,0))
def TX(x,z,d,s,xr=None):
    """рамка вдоль оси X машины; xr — на каком X мерить глубину (весь пакет одного болта — по одному xr, иначе на загибе он разъедется)"""
    p,_,v=PN(x if xr is None else xr,z); q=p-v*d; q[0]=x; return frame(q,(s,0,0),(0,0,1))
def TV(x,z,d=0,up=True): p,_,v=PN(x,z); k=-v[2]/v[1]; return frame(p-v*d,(0,k,1) if up else (0,-k,-1),(-1,0,0))
IN=lambda x,z,d: T(x,z,d)@Rx(180)                            # рамка, смотрящая в кабину
bx=lambda x0,x1,z0,z1,r=0: rect2(abs(x1-x0),abs(z1-z0),r,((x0+x1)/2,(z0+z1)/2)); sl=lambda cs,d0,d1: ext(cs,d1-d0,-d1); fb=lambda x0,x1,z0,z1,d0,d1: box(x1-x0,z1-z0,d1-d0,at=(x0,z0,-d1),a='lll')
hb=lambda cs,x0,x1: on('yz',ext(cs,x1-x0,x0)); vb=lambda cs,z0,z1: on('zx',ext(cs,z1-z0,z0)); st=lambda pts,t=1.5,r=2.2: strip2(fillet2(pts,r,False,2) if r else pts,t); SV=lambda pts,t=1.5,r=2.2: st([(-d,x) for x,d in pts],t,r)
hy=lambda x,z,D,d0=-10,d1=60: _nrm(cyl(D,d1-d0,-d1,n=16),x,z).translate((x,z,0)); hv=lambda x,d,D,z0,z1: on('zx',cyl(D,z1-z0,z0,n=14)).translate((x,0,-d))
def _nrm(b,x,z):
    """отверстие поперёк борта: на загибе ось наклонена по нормали — как винт в рамке T"""
    if x<610: return b
    _,n,v=PN(x,z); return b.transform(np.array([[1,0,n[0],0],[0,1,n[2]-v[2],0],[0,0,1,0]],float))
def hx(z,d,D,x0,x1,xr=None,q=0):
    """отверстие вдоль оси X машины между x0 и x1; на загибе борт уходит внутрь — ось отверстия остаётся прямой. q — сдвиг петельной стороны"""
    xm=(x0+x1)/2 if xr is None else xr; b=on('yz',cyl(D,x1-x0,x0-xm,n=16)); b=b if xm+q<610 else b.transform(np.array([[1,0,0,0],[0,1,0,0],[PN(xm+q,z)[1][0],0,1,0]],float)); return b.translate((xm,z,-d))
def poly(*p): return poly2([tuple(q) for q in p])
def arcp(c,r,a0,a1,n): a=np.radians(np.linspace(a0,a1,n+1)); return [(c[0]+r*math.cos(q),c[1]+r*math.sin(q)) for q in a]
def LOD(b,mat,e=.7): return Part(b,mat,low=[(b.simplify(e),mat)])
# ════════ проём (те же линии, что в fig66.py) и размеры двери ════════
D0,D1,DZ,DT,DR=OPEN['door_drv'][1:]; DR=max(DR,130.0); D0=min(D0,-80.)      # радиус верхних углов проёма — по чертежам рис. 66 и 80 (панель поз. 1, капельник поз. 55, дверь) ≈130; задний край — как в fig66.py (по фото и чертежу у самого окна wL1)
Zw=ARCH_CUT['z']; RS=693.0; ZR_=Zw+RS
def Sc(e=0,x0=None,x1=None,rf=150.):
    x0=D0 if x0 is None else x0; x1=D1 if x1 is None else x1; xc=math.sqrt((RS+rf)**2-(DZ-Zw+rf)**2); a=math.degrees(math.atan2(DZ-Zw+rf,xc)); a1=90-max(0.,math.degrees(math.asin(x0/(RS+e))))      # задний край двери впереди оси колеса — дуга кончается раньше верхней точки
    return [(x1,DZ+e)]+arcp((xc,DZ+rf),rf-e,-90,-180+a,8)+arcp((0,Zw),RS+e,a,a1,13)[1:]+([(x0,ZR_+e)] if x0<0 else [])
def above(e,x0,x1,z1,r): return poly(*(Sc(e,x0,x1)+[(x0,z1-r-1),(x1,z1-r-1)]))+CrossSection([rrect(x0,x1,z1-3*r,z1,r,8)])      # область над линией порога: низ — S-линия, верх с углами r
def door(e): return above(-e,D0-e,D1+e,DT+e,DR+e)
qr,qf=D0+100.0,D1-800.0                                      # привязка: задняя кромка (замок, ручки, выключатель) и петельная кромка проёма
G0=6.0; BX=(D0+38.,D1-62.,DT-38.,DR-38); BZ=20.0; BW=D1-48.                    # зазор двери в проёме; внутренняя коробка: зад, перед, верх, радиус; отступ её низа от порога; BW — передняя стенка коробки у окна: она ближе к петлям, чем внизу
def core_(e=0): return above(BZ-e,BX[0]-e,BX[1]+e,BX[2]+e,BX[3]+e)+(above(BZ-e,BX[0]-e,BW+e,BX[2]+e,BX[3]+e)^rect2(3e3,3e3,0,(0,1618.-e+1500)))
WO=(39.,BW-10.7,1649.,2376.,85.)                               # окно двери: проём в листе (по фото: резинка X 30…737, Z ≈1640…2385)
def win2(e=0): return CrossSection([rrect(WO[0]-18-e,WO[1]+9.5+e,WO[2]-18-e,WO[3]+18+e,WO[4]+18+e,10)])      # коробка вокруг окна: спереди вплотную к передней стенке
def win(e=0): return CrossSection([rrect(WO[0]-e,WO[1]+e,WO[2]-e,WO[3]+e,WO[4]+e,10)])
DI,tI,FD=43.2,1.2,5.0; fcd=DI-FD; rnd_=lambda cs,r: cs.offset(-r,JoinType.Round,2,40).offset(r,JoinType.Round,2,40)      # скруглить выпуклые углы
FC=lambda e=0: rnd_(above(BZ+16-e,D0+52-e,D1-76+e,1612+e,20+e),18+e)      # внутренняя грань, толщина листа, углубление под облицовку: глубина лица и контур
# ── разметка (снята с чертежа внутреннего и наружного видов двери)
HL_,HU,LIM=1235.0,DT-323.0,1418.0; AXH=(782.0,11.3,11.0)      # высоты петель и ограничителя; ось петель: X (вся петельная сторона вычерчена при кромке 800 и ставится сдвигом qf), глубина у нижней и у верхней — в притворе за отворотом наружной панели; посередине двери борт выпуклый, там ось на 19 мм глубже кромки — поэтому кромка при открывании не задевает стойку
HB3=[(670.,1211.),(670.,1259.),(697.,1235.)]; HB2=[(HL_-34,21.),(HL_+34,21.)]; UB=[(HU-15,30.),(HU+15,30.)]      # болты: кронштейн нижней петли к внутренней панели и к передней стенке; верхняя петля — к передней стенке у окна
ZL=1560.0; H0,H1=qr+148,qr-37; KEY=(qr-44,1452.0); CUP=(qr+81,ZL,108.0,82.0,20.0)      # наружная ручка: высота, малая и большая опоры; выключатель с ключом; чаша под пальцы
xD=526.0; O1=bx(qr+4,631,1274,1410,18)+bx(390,631,1150,1300,18)-bx(454,563,1322,1500,18); O2=bx(qr+8,qr+82,1424,1551,10); O3=bx(xD-60,xD+60,1488,1541,12)       # проёмы внутренней панели: монтажный (Г-образный, с язычком), замка, привода
EH=[(375.,1545.),(190.,1545.)]; KN=(qr-4,1512.0); DV=[(xD-71,1498.),(xD+71,1498.),(xD,1552.)]                      # аварийная ручка, ручка фиксатора, винты привода
# ════════ 1. дверь: наружная панель с завальцованной кромкой и чашей ручки, внутренняя панель-коробка, приварные гайки, уплотнитель притвора ════════
cs_=lambda e: slot2(CUP[2]-e,CUP[3]-e,0,CUP[:2])
outer=union(diff(union(sl(door(-G0)-win(),0,1.0),sl(door(-G0)-door(-G0-1),.5,3.2),sl(door(-G0)-door(-G0-13),2.25,3.2)),sl(cs_(2),-5,1.5)),sl(cs_(0)-cs_(4),0,1),sl(cs_(2)-cs_(4),.5,CUP[4]),sl(cs_(2),CUP[4]-1,CUP[4]))
outer=diff(outer,[fb(D1-24,D1-12,z-60,z+60,2.24,6) for z in(HL_,HU)],hy(H0,ZL,6.6,-5,5),hy(H1,ZL,13,-5,5),[hy(H1+q,ZL+w,5.4,-5,5) for q,w in((-15,-9),(15,9))],diff(hy(*KEY,22.4,-5,5),fb(KEY[0]+9.6,KEY[0]+20,KEY[1]-20,KEY[1]+20,-6,6)))
inner=union(sl(door(-G0-1.2)-core_(-.6),1.03,1.03+tI),sl(core_()-core_(-tI),1.03,DI),sl(core_()-win2(tI)-FC(),DI-tI,DI),sl(FC(tI)-FC(),fcd-tI,DI),sl(FC(.3)-O1-O2-O3,fcd-tI,fcd),sl(win2(tI)-win2(),1.03,DI),sl(win2(.4)-win(),1.03,1.03+tI),sl(CrossSection([fillet2([(xD-88,1470),(xD+89,1470),(xD+89,1571),(xD-88,1571)],[9,34,34,9])])-CrossSection([fillet2([(xD-84,1474),(xD+85,1474),(xD+85,1567),(xD-84,1567)],[6,30,30,6])]),fcd-.3,fcd+2))      # зиг вокруг привода — по чертежу

inner=diff(inner,fb(D1-25,D1-9,HL_-62,HL_-18,1.0,2.5),[hx(z,d,8.6,D1-70,D1-55) for z,d in HB2],fb(D1-70,D1-55,LIM-23,LIM+23,24,33),[hy(x+qf,z,8.6,30,60) for x,z in HB3],[hx(z,d,8.6,BW-12,BW+9,BW) for z,d in UB],[fb(BW-3,BW+9,HU+q-10.5,HU+q+10.5,20,60) for q in(-41,41)],[hy(x,z,6.6,30,60) for x,z in EH],hy(*KN,12,30,60),[hy(x,z,5.4,30,60) for x,z in DV],[hx(ZL+q,24,5.4,D0+30,D0+45) for q in(-52,52)],fb(D0+34,D0+42,ZL-30,ZL+30,8,34))
sn=lambda d: Part(diff(hexp({5:8.,6:10.,8:13.}[d],{5:4.,6:5.,8:6.5}[d],both=True),cyl(d-.02,20,-5,n=14)),'zinc',kind='nut',h={5:4.,6:5.,8:6.5}[d]); wn8,wn6,wn5=sn(8),sn(6),sn(5); nuts=[wn6.tf(T(x,z,fcd-tI-.05)) for x,z in EH]+[wn5.tf(T(x,z,fcd-tI-.05)) for x,z in DV]
hc=[fb(D1-48,D1,z-q,z+q,2,20) for z,q in((HL_,64),(HU,62),(LIM-12,44))]; rr=lambda a,b,r: above(0,D0+8+a,D1-22-a,DT-9-a,r)-above(0,D0+8+b,D1-22-b,DT-9-b,r-(b-a))        # разрывы уплотнителя у петель и ограничителя
seal=diff(union(sl(rr(0,12,DR-12),3.25,4.8),sl(rr(0,2,DR-12),3.25,14.6),sl(rr(10,12,DR-22),3.25,14.6),sl(rr(1,11,DR-13),14.4,16.4)),sl(poly(*(Sc(16,-200,900)+[(-200,800),(900,800)])),-5,60),hc)
fart=union(sl(poly(*(Sc(BZ-.2,D0+26,D1-42)+Sc(2.9,D0+26,D1-42)[::-1])),31,34),sl(poly(*(Sc(BZ-.2,D0+26,D1-42)+Sc(BZ-3,D0+26,D1-42)[::-1])),20,41))          # фартук под дверью до порога
def coat(s,low=False):
    """наружная панель, окрашенная по-заводскому: белый лист и две верхние голубые полосы на всю ширину двери — краска на нём, деталь одна; высоты те же, что на боковине рис. 66. Полоса — лицевые 0,5 мм листа (в упрощённом виде — вся толщина), изнанка, завальцовка кромки и чаша ручки белые"""
    w=W(s).set_tolerance(1e-3); r=lambda e,d0,d1: union([W(fb(D0-20,D1+20,STRIPE[k][0]+e,STRIPE[k][1]-e,d0,d1)) for k in('up','mid')]); f=r(0,-4,2 if low else .5); v=w-f
    if low: return [(v,pb),(w^f,pa)]
    k=r(1,.2,2); return [(v-k,pb),(v^k,pb),(w^f,pa)]
b1=coat(outer,True)+[(W(inner),pb),(W(seal),'rubber')]; Y_=lambda y,x=0,z=0: (x,y,z)
A(1,asm(('Панель наружная',Part(coat(outer)),None,Y_(260)),('Панель внутренняя',W(inner),pb),('Гайка приварная М6',nuts[:2],'zinc',Y_(120)),('Гайка приварная М5',nuts[2:],'zinc',Y_(120)),('Уплотнитель проёма двери',W(seal),'rubber',Y_(-160)),('Фартук нижний',W(fart),'rubber',Y_(-160,0,-120)),low=[(b.simplify(.6),m) for b,m in b1]))
# ════════ 2. облицовка: корытце с выштамповками (подлокотник, поля, карман), окна под привод и ручку фиксатора ════════
tL=2.5; dB=44.5; r2=lambda x0,x1,z0,z1,r: bx(x0,x1,z0,z1,r); fl=FC(-2.5)
base=press(ext(fl,tL),[bead_area(r2(D0+65,D1-89,1386,1446,16),22,s=13),bead_area(r2(EH[1][0]-30,EH[0][0]+23,1492,1597,12),-4.6,s=2.6),bead_area(r2(D0+88,352,1262,1370,14),6,s=3.4),bead_area(r2(388,D1-92,1140,1370,14),7,s=4),bead_area(poly2([(236,1234),(352,1234),(352,1160)],6),6,s=3.4)],tL)
kr=lambda a,b: FC(-2.5-a)-FC(-2.5-b)                         # отбортованный кант по всему краю (двойная линия на чертеже)
lin=union(base.translate((0,0,dB)),ext(kr(0,8.5),2.4,dB+tL-.2),ext(kr(1.2,7),1.2,dB+tL+2.1),ext(fl-FC(-2.5-tL),dB-fcd+.6,fcd+.25)); hd=lambda x,z,D: cyl(D,120,0,n=16).translate((x,z,0))
lin=diff(lin,[hd(x,z,7) for x,z in EH],ext(r2(xD-80,xD+80,1476,1562,12),120),ext(r2(KN[0]-20,KN[0]+20,KN[1]-17,KN[1]+17,4),120)); xI=lambda y,x=0,z=0: (x,-y,z)
A(2,LOD(Wd(lin),'plastic_black',.5),ex=xI(870,-170))
# ════════ 3–5. аварийная ручка с наконечниками ════════
dR=dB-4.6+tL; ey=dR+.1; hpts=[(EH[0][0]-19.5,EH[0][1]-1,ey+2),(EH[0][0]-33,EH[0][1]-14,ey+44),(EH[1][0]+33,EH[1][1]-14,ey+44),(EH[1][0]+19.5,EH[1][1]-1,ey+2)]
hnd=union(pipe(hpts,12,r=17,n=12),[ext(slot2(42,23,2*s,(x-s*8.5,z-.5)),5,ey) for (x,z),s in zip(EH,(1,-1))]); hnd=diff(hnd,hd(*EH[0],6.6)); stud=cyl(6,18.5,c=.8,c2=0,n=16)
sT=tf(stud,T(*EH[1],ey+5)@Tr(0,0,.2)); A(3,asm(('Ручка',Wd(hnd)-sT,'chrome'),('Шпилька М6',sT,'zinc',(0,60,0))),ex=xI(1180,-165))
tip=hull(ext(rect2(24.5,26,8),1,0),ext(rect2(24.5,26,8),1,7),ext(rect2(18,20,6),1,10)); tip=diff(tip,cyl(6.5,30,-5),cyl(12.6,30,4)); ti=[IN(x,z,ey+5.05)@Tr(q,0,0) for (x,z),q in zip(EH,(0,0))]
A(4,tip,ti,mat='plastic_black',ex=xI(1270,-165)); A(5,F.P(5),IN(*EH[0],ey+9.05),ex=xI(1340,-165))
# ════════ 6, 26, 25, 24. ручка фиксатора замка: валик через розетку, шайба, шплинты, кривошип к замку ════════
KF=IN(*KN,0); dK=dB+tL; kb=lambda D,a,b: cyl(D,b-a,a)
knob=diff(union(kb(8,15,dK+22),rev([(0,dK+6),(15,dK+6),(17,dK+8),(17,dK+12),(14,dK+15),(0,dK+15)]),hull(box(34,9,6,at=(0,0,dK+11),a='ccl'),box(28,6,12,at=(0,0,dK+12),a='ccl'))),[tf(cyl(2.7,30,-15),Tr(0,0,q)@Ry(90)) for q in(dK-3.3,17.5)])
crank=diff(union(cyl(15,4,20.5),box(24,8,4,at=(-4,-4,20.5),a='lll').rotate((0,0,-90))),cyl(8.1,40,0)); A(6,asm(('Ручка с валиком',knob,'plastic_black'),('Кривошип',crank,'zinc',(0,0,-40))),KF,ex=xI(1230,-90))
bez=diff(union(ext(rect2(50,46,8),2.2,dK+.1),ext(rect2(38,34,4)-rect2(34.5,30.5,3),4.2,dK-4),rev([(0,dK),(13,dK),(11,dK+5.4),(0,dK+5.4)])),cyl(8.4,60,dK-20)); A(30,bez,KF,mat='plastic_black',ex=xI(1160,-90))
A(29,F.P(29),KF@Tr(0,0,dK-1.7),ex=xI(1115,-90)); ck=F.P(28,bend=1,hole_l=8); A(28,ck,[KF@Tr(-4.4,0,dK-3.3),KF@Tr(-4.4,0,17.5)],ex=[xI(1080,-90),xI(1050,-90)])
# ════════ 7. замок роторный с торцевой планкой, рычагом и ответной частью на стойке ════════
LW,LH,LT=82.,58.,22.; LX=BX[0]+tI+.1+LW/2+2; Lk=lock_door(LW,LH,LT); LF_=T(LX,ZL,34.0); lb=union([b for b,_ in Lk['body'].bodies]); ro=union([b for b,_ in Lk['rotor'].bodies])
lb=union(lb,box(3,126,32,at=(LW/2-1,0,-6),a='lcl')); lb=diff(lb,[tf(cyl(5.4,20,-10),Tr(LW/2,q,10)@Ry(90)) for q in(-52,52)],box(20,24,13,at=(LW/2-6,0,4.8),a='lcl')); n5=[wn5.tf(Tr(LW/2-1.05,q,10)@Ry(-90)) for q in(-52,52)]
RL=(12.,-52.); lev=diff(union(ext(poly2([(-9,6),(-16,-6),(RL[0]-7,RL[1]+4),(RL[0]-6,RL[1]-6),(RL[0]+6,RL[1]-6),(0,-8),(26.5,-7),(26.5,7),(9,6)],4),2.5,LT+.3),cyl(12,4.6,LT-.05,c2=1).translate((0,1,0))),cyl(5.4,9,LT-3).translate((*RL,0)))
q3=[pt(T(D0+24,ZL+q,29)) for q in(-33,0,33)]; SF=frame((q3[0]+q3[2])/2,(1,0,0),q3[2]-q3[0])      # ответная часть: на стенке задней стойки по наклону борта, +Z — к двери
stk=union(diff(ext(rect2(92,24,4),3),[cyl(6.4,9,-3).translate((q,0,0)) for q in(-33,33)],[rev([(0,-.1),(3.2,-.1),(6.5,3.2),(0,3.2)],20).translate((q,0,0)) for q in(-33,33)]),box(30,3,11.5,at=(4,10.4,0),a='ccl'),box(30,3,11.5,at=(4,-10.4,0),a='ccl'),tf(cyl(8,24,-12),Tr(10,0,7.4)@Rx(90)))
ms=Part(diff(union(rev([(0,-5),(3,-3),(6,0),(0,0)],20),cyl(6,14,-14,c=.8,c2=0,n=16)),box(13,1.3,3,at=(0,0,-1.6),a='ccl')),'zinc').tf(Tr(0,0,3.05)); fits=[(b,'zinc') for q in(-33,33) for b,_ in ms.tf(SF@Tr(q,0,0)).bodies]+[(b,'zinc') for q in(-33,33) for b,_ in sn(6).tf(SF@Tr(q,0,-1.6)@Rx(180)).bodies]
A(7,asm(('Корпус замка',tf(lb,LF_),zw),('Ротор',tf(ro,LF_),'steel_dark',(0,70,0)),('Рычаг привода',tf(lev,LF_),zw,(0,-60,0)),('Гайка приварная М5',[n.tf(LF_) for n in n5],'zinc',(60,0,0)),('Ответная часть › Скоба с пальцем',tf(stk,SF),zw,(-110,0,0)),('Ответная часть › Винт М6',[ms.tf(SF@Tr(q,0,0)) for q in(-33,33)],'zinc',(-60,0,0)),('Ответная часть › Гайка М6',[sn(6).tf(SF@Tr(q,0,-1.6)@Rx(180)) for q in(-33,33)],'zinc',(-160,0,0))),ex=(-240,-280,0))
# ════════ 21, 20, 23. внутренний привод замка на прокладке, тяга с зажимами ════════
xP=xD+40; fldr=r2(xD-79,xD+79,1480,1561,9); dish=r2(xD-58,xD+58,1490,1539,10); hD=[hd(x,z,5.4) for x,z in DV]
A(22,Wd(diff(ext(fldr-r2(xD-61,xD+61,1487,1542,11),1.0,fcd+.05),hD)),mat='gasket',ex=xI(500,-100))
f0=fcd+1.1; drv=union(diff(union(ext(fldr,1.5,f0),ext(dish,f0-20,20)),ext(dish.offset(-1.5,JoinType.Round,2,20),60,21.5),hD),on('zx',cyl(6,48,1490.5)).translate((xP,0,31)))
flap=union(ext(r2(xD-44,xP+6,1494,1535,6),2.2,33),ext(r2(xD-44,xD-40,1494,1535,1.5),11,33),diff(on('zx',cyl(10,40,1494.5)).translate((xP,0,31)),on('zx',cyl(6.2,60,1485)).translate((xP,0,31)))); arm=union(box(5,14,24,at=(xP,1506,8),a='ccl'),box(30,14,3,at=(xP-12,1506,8),a='ccl')); arm=diff(arm,cyl(5.4,20,0).translate((xP-22,1506,0))); slotD=box(12,18,8,at=(xP,1506,17),a='ccl')
dax=on('zx',cyl(6,48,1490.5)).translate((xP,0,31)); A(23,asm(('Чашка привода',Wd(diff(drv,slotD,dax)),zw),('Ось ручки',Wd(dax),'steel',(0,0,70)),('Ручка с рычагом',Wd(diff(union(flap,arm),on('zx',cyl(6.1,60,1485)).translate((xP,0,31)))),'plastic_black',(0,-60,0))),ex=xI(570,-100))
RA=(xP-22,1506.0); RB=(LX-RL[0],ZL+RL[1]); dA,dBr=9.5,34-LT-1.5; rod=pipe([(*RA,dA+9),(*RA,dA-4.5),(RB[0]+3,RB[1],dBr-4.5),(RB[0],RB[1],dBr-4.5),(RB[0],RB[1],dBr+8)],5,r=5,n=10); A(25,Wd(rod),mat='zinc',ex=xI(430,-170))
clip=diff(union(cyl(12,2,0),cyl(9,6,0,c2=1),box(4,14,2,at=(0,5,0),a='ccl')),cyl(4.9,30,-10)); A(26,clip,IN(*RB,dBr+1.6),mat='plastic_white',ex=xI(400,-215)); A(27,clip.rotate((0,0,180)),IN(*RA,dA+1.8),mat='plastic_white',ex=xI(470,-130))
s5=F.P(8); w5=F.P(24); A(24,w5,IN(*DV[2],f0+1.5),ex=xI(650,-100)); A(8,s5,[IN(*DV[0],f0+1.5),IN(*DV[1],f0+1.5),IN(*DV[2],f0+1.5+w5.info['h'])],ex=xI(700,-100)); A(8,s5,[TX(BX[0]-.05,ZL+q,24,-1) for q in(-52,52)],ex=(-360,-280,0))
# ════════ 12, 11, 13, 9. наружная ручка: скоба на двух опорах, кнопка с пружиной и толкателем, прокладки ════════
HF=T(0,ZL,0,False); a0,a1=H0,H1                               # оси ручки: +X вперёд, +Z наружу
boss=hull(ext(rect2(46,36,11,(a1,0)),1,2.1),ext(rect2(46,36,11,(a1,0)),1,20),ext(rect2(38,29,9,(a1,0)),1,27)); foot=hull(ext(slot2(27,21,0,(a0,0)),1,1.6),ext(slot2(27,21,0,(a0,0)),1,6),ext(slot2(20,15,0,(a0-1,0)),1,10))
bow=bar(sec_flat,[(a0-1,0,5),(a0-10,0,31),(a0-34,0,40),(a1+40,0,38),(a1+14,0,20)],args=dict(h=10,b=20,r=4),c=True,rp=[0,16,24,20,0],up=(0,0,1),mat='chrome').bodies[0][0]
hb_=diff(union(boss,foot,bow),cyl(22.4,60,20).translate((a1,0,0)),cyl(24.8,18.5,6).translate((a1,0,0)),cyl(8.6,40,-10).translate((a1,0,0))); stu=[cyl(6,22,-14,c=.8,c2=0,n=16).translate((a0,0,0)),*[cyl(5,17.2,-11.2,c=.7,c2=0,n=14).translate((a1+q,w,0)) for q,w in((-15,-9),(15,9))]]
nn=[sn(6).tf(Tr(a0,0,-1.1)@Rx(180)),*[sn(5).tf(Tr(a1+q,w,-1.1)@Rx(180)) for q,w in((-15,-9),(15,9))]]
A(14,asm(('Ручка',diff(hb_,stu),'chrome'),('Шпилька М6',stu[0],'zinc',(0,0,-30)),('Шпилька М5',stu[1:],'zinc',(0,0,-30)),('Гайка М6',nn[0],'zinc',(0,0,-60)),('Гайка М5',nn[1:],'zinc',(0,0,-60))),HF,ex=(0,240,-30)); A(11,diff(union(cyl(24.2,3,16.5),cyl(22,17,16.5,c=0,c2=1.6)),cyl(14.4,1.9,16.4)),HF@Tr(a1,0,0),mat='chrome',ex=(0,330,-30))
A(12,Part(pipe(helix(21.6,2.9,2.85,7.2,n=16),1.6,r=0,n=8),'spring'),HF@Tr(a1,0,0),ex=(0,295,-30)); A(13,union(cyl(14,1.6,16.45),cyl(8,25.6,-9.0,c=1)),HF@Tr(a1,0,0),mat='zinc',ex=(0,265,-30))
pq=lambda cs,h: ext(cs,h,.05); A(9,diff(pq(rect2(49,39,12,(a1,0)),2.0),cyl(12,9,-3).translate((a1,0,0)),[cyl(5.4,9,-3).translate((a1+q,w,0)) for q,w in((-15,-9),(15,9))]),HF,mat='rubber',ex=(0,130,-15)); A(15,diff(pq(slot2(30,24,0,(a0,0)),1.5),cyl(6.4,9,-3).translate((a0,0,0))),HF,mat='rubber',ex=(0,130,-15))
# ════════ 10. выключатель замка с ключом ════════
KY=T(*KEY,0,False); flat_=lambda s: s-box(9,40,60,at=(9.4,0,-40),a='lcl')
cylk=union(cyl(32,6.4,1.6,c=0,c2=1.4),flat_(cyl(22,29,-27))); cylk=diff(cylk,box(2.4,9,20,at=(0,0,-6),a='ccl')); key=union(box(2,8,40,at=(0,0,-5),a='ccl'),on('yz',ext(circ2(24,(0,46))-circ2(7,(0,50)),2,-1))); tail=union(cyl(7,9,-35.5),diff(ext(slot2(40,11,90,(0,-14)),3,-34.5),cyl(4,9,-40).translate((0,-29,0)))); clp=diff(ext(rect2(27,50,7,(0,3)),1.6,-2.8),ext(rect2(17,46,4,(0,11.3)),4,-4)); cylk=diff(cylk,[box(6,30,1.7,at=(x_,0,-2.85),a='lcl') for x_ in(8.45,-14.45)])      # вилка-фиксатор по чертежу: надета сверху в пазы цилиндра за листом
A(10,asm(('Личинка',cylk,'chrome'),('Ключ',key,'steel_bright',(0,0,60)),('Поводок',tail,'zinc',(0,0,-50)),('Вилка-фиксатор',clp,'spring',(0,55,0)),('Прокладка',tube(34,22.6,1.5,.05),'rubber',(0,0,-22))),KY,ex=(0,300,-60))
# ════════ 19, 17. петли: общая наклонная ось в притворе ════════
W0,T0,TX0,TV0,hx0=W,T,TX,TV,hx; W=lambda s,tol=.15: W0(s.translate((qf,0,0)),tol); T=lambda x,z,d=0,back=True: T0(x+qf,z,d,back); TX=lambda x,z,d,s,xr=None: TX0(x+qf,z,d,s,None if xr is None else xr+qf); hx=lambda z,d,D,x0,x1,xr=None: hx0(z,d,D,x0,x1,xr,qf)      # петельная сторона вычерчена при кромке проёма 800: сдвигается на qf и только потом ложится на борт (T внутри IN — эта же)
Pa,Pb=pt(TX(AXH[0],HL_,AXH[1],1)),pt(TX(AXH[0],HU,AXH[2],1)); uz=unit(Pb-Pa); HX=lambda z: frame(Pa+(Pb-Pa)*((z-HL_)/(HU-HL_)),uz,(1,0,0)); kn_=lambda T_,a,b: tf(tube(13,8.1,b-a,a,c=.4),T_)
def leaf(z,parts,ks,T_): return diff(union([W(q) for q in parts],[kn_(T_,a,b) for a,b in ks]),tf(cyl(8.1,300,-150),T_))
Tu,Tl=HX(HU),HX(HL_)
def eyes(z,h,t,x,d1,r=5,dc=11.4): return [vb(SV([(x,d1),(x,dc),(AXH[0]-4,dc)],t,r),z+a,z+b) for a,b in((26.5,h),(-h,-26.5))]
pinH=lambda L: union(cyl(8,L,-L/2,c=.6),cyl(11.5,2.6,L/2-.05,c=0,c2=1),cyl(10.5,2.2,-L/2-2.15,c=1,c2=0))
tap8=lambda T_: tf(fast.tap(8,1.25,24,.3),T_@Tr(0,0,-12)); xb=BW-qf      # xb — передняя стенка коробки двери в осях петель
door_u=leaf(HU,[vb(SV([(xb+2.7,41),(xb+2.7,8.6),(AXH[0]-4,8.6)],5.2,6),HU-25,HU+25)],[(-26,26)],Tu); door_u=diff(door_u,[tap8(TX(xb+.1,z,d,-1,xb)) for z,d in UB]); hs2=F.P(17).info['h']; tB=25-hs2-tI-5.3      # tB — прижимная планка под головками болтов со стороны окна: конец болта вровень со звеном
plk=diff(W(fb(xb-tI-tB,xb-tI-.03,HU-27,HU+27,24.,41.)),[W(hx(z,d,8.6,xb-tI-tB-3,xb+3,xb)) for z,d in UB])
post_u=leaf(HU,[fb(755.8,759.97,HU-58,HU+58,18.4,40.5)]+eyes(HU,54,4,757.8,30),[(26.4,54),(-54,-26.4)],Tu); post_u=diff(post_u,W(union([hx(HU+q,30,8.6,750,765,760) for q in(-41,41)]+[fb(750,758.2,HU-26.8,HU+26.8,17,42)]))); tp=diff(W(fb(761.7,768.7,HU-56,HU+56,21,37.4)),[tf(fast.tap(8,1.25,20,.32),TX(772,HU+q,30,-1,760)@Tr(0,0,-3)) for q in(-41,41)])
A(21,asm(('Звено двери',door_u,zw,(-35,-35,0)),('Планка прижимная',plk,zw,(-120,-35,0)),('Звено стойки',post_u,zw),('Планка резьбовая',tp,zw,(50,0,0)),('Ось петли',tf(pinH(112),Tu),'steel',(0,0,130))),ex=xI(230))
A(16,F.P(16),[TX(xb-tI-tB-hs2,z,d,-1,xb) for z,d in UB]+[TX(755.8-F.P(17).info['h'],HU+q,30,-1,760) for q in(-41,41)],ex=[(-270,-230,0)]*2+[(-150,-230,0)]*2); A(17,F.P(17),[TX(xb-tI-tB,z,d,-1,xb) for z,d in UB]+[TX(755.8,HU+q,30,-1,760) for q in(-41,41)],ex=[(-215,-230,0)]*2+[(-90,-230,0)]*2)
door_l=leaf(HL_,[fb(738.1,743.4,HL_-50,HL_+50,12,41),vb(SV([(740.75,30),(740.75,8.8),(AXH[0]-4,8.8)],5.3,6),HL_-25,HL_+25)],[(-26,26)],Tl); door_l=diff(door_l,[tap8(TX(741,z,d,1)) for z,d in HB2])
brL=diff(union(fb(731.7,736.7,HL_-50,HL_+50,9,36.9),fb(650,736.7,HL_-42,HL_+42,31.4,36.9),[on('zx',ext(poly2([(-31.5,731.9),(-31.5,690),(-12,731.9)]),4,HL_+q-2)) for q in(-15,15)]),[hx(z,d,8.6,725,740) for z,d in HB2]); brL=diff(W(brL),[tap8(T(x,z,34)) for x,z in HB3])
post_l=leaf(HL_,[fb(753.6,759.97,HL_-54,HL_+54,17.4,41),fb(748.5,759.97,HL_-54,HL_-49,14,41),fb(748.5,759.97,HL_+49,HL_+54,14,41)]+eyes(HL_,54,5.4,757,36,5,11.4),[(26.4,54),(-54,-26.4)],Tl)
A(19,asm(('Звено двери',door_l,zw,(-35,-35,0)),('Кронштейн',brL,zw,(-90,-60,0)),('Звено стойки',post_l,zw),('Ось петли',tf(pinH(112),Tl),'steel',(0,0,130))),ex=(330,-40,-40))
wp,ws_=F.P(18),F.P(17); hw,hs=wp.info['h'],ws_.info['h']; g3=[IN(x,z,fcd) for x,z in HB3]; g2=[TX(731.7,z,d,-1) for z,d in HB2]; e3,e2=xI(150,0,-60),(110,-40,-20)
A(18,wp,g3+g2,ex=[xI(400,30,-40)]*3+[(180,-40,-25)]*2); A(17,ws_,[t@Tr(0,0,hw) for t in g3+g2],ex=[xI(440,30,-40)]*3+[(140,-40,-20)]*2); A(16,F.P(16),[t@Tr(0,0,hw+hs) for t in g3+g2],ex=[xI(500,30,-40)]*3+[(80,-40,-15)]*2)
# ════════ 18. ограничитель: лента в скобе на стойке, проходит в дверь, на конце упор с буфером ════════
Lc=LIM; XS=686.0; brk=diff(union(fb(756.6,759.97,Lc-52,Lc+27,17.5,40.5),fb(744.5,757,Lc+23.8,Lc+27,20,37),fb(744.5,757,Lc-27,Lc-23.8,20,37)),hv(749.5,28.5,6.1,Lc-40,Lc+40),hx(Lc-38,30,8.6,750,765,760)); band=diff(union(fb(XS,749.5,Lc-20,Lc+20,26.5,30.5),hv(749.5,28.5,11,Lc-20,Lc+20)),hv(749.5,28.5,6.1,Lc-40,Lc+40))
bl=fast.bolt(8,16); nl=sn(8)
A(20,asm(('Скоба',W(brk),zw),('Лента',W(band),'steel_dark',(-60,0,0)),('Ось ленты',W(hv(749.5,28.5,6,Lc-29,Lc+29)),'steel',(0,0,80)),('Пластина упора',W(fb(XS-5,XS,Lc-28,Lc+28,14,36.4)),zw,(-140,0,0)),('Буфер',W(diff(fb(XS+.05,XS+10,Lc-26,Lc+26,15,36),fb(XS-9,XS+20,Lc-20.2,Lc+20.2,26.3,30.7))),'rubber',(-100,0,0)),('Болт М8×16',bl.tf(TX(756.6,Lc-38,30,-1,760)),'zinc',(-45,0,0)),('Гайка М8',nl.tf(TX(761.6,Lc-38,30,1,760)),'zinc',(50,0,0))),ex=(210,-60,0))
W,T,TX,TV,hx=W0,T0,TX0,TV0,hx0
# ════════ окно двери: резина в проёме, рамка из двух дорожек, направляющая, сдвижное (сзади) и неподвижное (спереди) стёкла ════════
C=rrect(WO[0],WO[1],WO[2],WO[3],WO[4],10); Xr,Xf,Zb,Zt=WO[:4]; tp,tg,gg=2.5,5.0,7.0; Xc=(Xr+Xf)/2+4; YB=-19.0; O0,O1_,I0,I1,F0,F1=-6.05,3.55,-21.35,-7.55,-22.85,5.05; xs,sz=Xc-6,-1.25
q2=lambda y0,y1,z0,z1: rect2(y1-y0,z1-z0,0,((y0+y1)/2,(z0+z1)/2)); U2=lambda *a: CrossSection.batch_boolean(list(a),OpType.Add); v2=lambda x0,x1,z0,z1: q2(z0,z1,x0,x1)
def loop(sec,clip=None,con=None):
    """профиль по контуру окна: y — наружу от центра (0 — кромка проёма), z — наружу от борта"""
    b=seal_frame(C if con is None else con,sec,z=0,low=False).bodies[0][0]; return b if clip is None else b^sl(clip,-60,60)
gls=lambda cs,z: glass([tuple(q) for q in ring2(cs)],t=tg,r=0).tf(Tr(0,0,z)).bodies[0][0]; ofs=lambda e: CrossSection([inset(C,-e)])
fin=lambda y0,y1: U2(q2(y0,y1,O1_,F1),q2(y0,y1,I1,O0),q2(y0,y1,F0,I0)); az=lambda D,z0,z1: hv(xs,-sz,D,z0,z1); ends=[(Zt+YB,1),(Zb-YB,-1)]
frm=diff(loop(U2(q2(YB,YB+1.5,F0,F1),fin(YB-17,YB+.1),q2(YB+1.4,-7.3,-3.7,1.2)-q2(YB+1.4,-8.5,-2.5,0))),[az(4.3,z-3,z+3) for z,s_ in ends],[az(8,*sorted((z+s_*1.5,z+s_*14))) for z,s_ in ends])
Us,Gs=[profile(k_,tg=tg)[0].cs().simplify(.08) for k_ in('ПР-032','ПР-038')]; zg=-tp/2-tg/2; zs=(I0+I1)/2-tg/2; yo=YB-.05-3.2; yi=YB-1.1-2.5; e0,e1=Zb-YB+.06,Zt+YB-.06; n0,n1=Zb-YB+17.2,Zt+YB-17.2
s15=profile('H',tg=tg,tp=tp,lock=False)[0].cs().simplify(.12).translate((0,-tp)); xW=lambda y,x=-1250,z=600: (x,y,z)
A(31,LOD(W(diff(loop(s15),[az(7.6,*sorted((z+s_*1.4,z+s_*4.4))) for z,s_ in ends])),'rubber'),ex=xW(560)); A(32,LOD(W(frm),'alu'),ex=xW(330))
A(40,W(loop(U2(q2(YB-1.05,YB-.05,I0+.1,I1-.1),q2(YB-13,YB-1,I0+.1,I0+1.1),q2(YB-13,YB-1,I1-1.1,I1-.1)))),mat=zw,ex=xW(120))
port_=union(vb(U2(v2(Xc,Xc+1.5,O0+.1,O1_-.1),circ2(7.4,(sz,xs),16),v2(xs,Xc+.1,sz-.8,sz+.8))-circ2(3.86,(sz,xs),16),e0,e1),vb(U2(v2(Xc,Xc+1.5,I1,F1),v2(Xc+1.4,Xc+16,O1_,F1),v2(Xc-13,Xc+16,I1,O0),v2(Xc-13,Xc-11.5,O0-.1,-2.5)),n0,n1)); A(36,W(port_),mat='alu',ex=xW(40,-1250,560))
A(38,F.P(38),[TV(xs,Zt+YB+1.5,-sz,True),TV(xs,Zb-YB-1.5,-sz,False)],ex=[(-1650,-60,700),(-1650,-60,500)])
A(33,W(gls(ofs(yo-.05)^bx(Xc+4.85,Xf,Zb,Zt),zg)),mat='glass',ex=xW(-40,-1250,150)); A(34,W(loop(Us.translate((yo,zg)),bx(Xc+1.55,Xf+50,Zb-50,Zt+50))),mat='rubber',ex=xW(-170,-1250,100))
A(35,W(vb(CrossSection([[(zg+b,Xc+4.75-a) for a,b in q] for q in Us.to_polygons()],FillRule.EvenOdd),n0-3.6,n1+3.6)),mat='rubber',ex=xW(-170,-1290,100))
gs_=ofs(yi-.05)^bx(Xr,Xc+12,Zb,Zt); kx,kz=Xr+22.7+66,2125.0; A(39,LOD(W(loop(Gs.translate((.05,zs)),con=ring2(gs_))),'rubber_grey'),ex=xW(-160,-1330,640))
kn=union(ext(circ2(26,(kx,kz)),3,zs-3.1),hull(ext(slot2(24,9,90,(kx,kz)),1,zs-4),ext(slot2(20,5,90,(kx,kz)),1,zs-14)),cyl(7.8,tg+.4,zs-.2).translate((kx,kz,0)),cyl(17,2.3,zs+tg+.1,c=0,c2=.6).translate((kx,kz,0)))
A(37,asm(('Стекло',W(diff(gls(gs_,zs),cyl(8,60,-50).translate((kx,kz,0)))),'glass'),('Ручка стекла',W(kn),'plastic_black',(0,-60,0))),ex=xW(-260,-1330,480))
# ════════ посадочные места, виды, заметки ════════
for nm,Q in(('дверь водителя петли болты',[TX(D1-40,HU+q,30,-1) for q in(-41,41)]),('дверь водителя замок',[SF@Tr(q,0,0) for q in(-33,33)]),('дверь водителя ограничитель',[TX(D1-40,LIM-38,30,-1)])):      # сверка с местами на боковине (рис. 66)
    for t,q in zip(port(66,nm,default=[]),Q):
        if np.linalg.norm(t[:3,3]-q[:3,3])>1: print(f'  РАСХОЖДЕНИЕ с рис. 66 «{nm}»: {np.round(t[:3,3]-q[:3,3],1)} мм')
F.port('ось петель',[Tl,Tu],'общая ось петель двери (+Z вверх): для открывания двери поворачивать вокруг неё наружу'); F.port('ручка наружная',HF@Tr(a0,0,0)); F.port('облицовка двери',[IN((D0+D1)/2,1300,dB+tL)],'лицо облицовки, +Z — в кабину')
F.view=[dict(dir='-49,20',ex=1,crop=(0,0,.62,1)),dict(dir='128,20',ex=1,only=','.join(map(str,range(1,31))),crop=(.56,0,1,1))]
F.notes+=[f'рис. 80: дверь по фотографиям спереди-слева и сзади-слева: проём X {D0:.0f}…{D1:.0f}, верх Z={DT:.0f}, окно по резинке X {WO[0]-9:.0f}…{WO[1]+9:.0f}, Z {WO[2]-9:.0f}…{WO[3]+9:.0f}; верхняя петля Z={HU:.0f} — на передней стенке у окна: окно на фото доходит почти до петельной кромки','рис. 80: внутренняя облицовка — чёрный пластик, как на фотографии открытой двери','рис. 80: поз. 10 — по чертежу: цилиндр с коротким хвостовиком и вилка-фиксатор; чем поводок ключа связан с замком, на чертеже не показано и в таблице такой детали нет — связь не построена',
 'рис. 80: дверь вписана в проём с зазором 6, верхние углы R130; низ — S-линия порога (как на рис. 66): спереди полка Z=1010, над колесом дуга R693; толщина 43',
 'рис. 80: передняя часть двери (X > 650) изогнута по обводу угла кузова вместе с боковиной рис. 66: у петельной кромки наружная панель, внутренняя панель, резинка, рамка и стекло уходят внутрь до 28 мм (на высоте 2000…2400); нижняя треть двери плоская',
 'рис. 80: крепёж разложен по чертежу: верхняя петля — 4 болта М8×25 с пружинными шайбами (2 в дверь, 2 в стойку), кронштейн нижней петли — 2 в переднюю стенку и 3 во внутреннюю панель, под ними плоские шайбы (итого 9/9/5); нижняя петля к стойке приварена',
 'рис. 80: винт М6×22 аварийной ручки в каталоге один, концов два — второй конец на приварной шпильке М6 (входит в деталь ручки)', 'рис. 80: уплотнитель притвора двери и фартук порога в таблице не названы — включены в строку «Дверь водителя»; ответная часть замка с винтами — в строку «Замок в сборе», гайки и шпильки наружной ручки — в «Ручка наружная в сборе»',
 'рис. 80: ось петель принята внутри притвора (X=760, глубина 11 у петель), наклонена вдоль борта; борт выпуклый, поэтому в стойке № 1 сделан жёлоб под кромку двери — проверено поворотом с боковиной, передком и крышей: 0…75° без касаний, ограничитель держит ≈75°; внутреннее устройство замка и привода — по типу роторного замка ГАЗ-4301']
F.save()
