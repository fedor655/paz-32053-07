"""Рис. 17 — радиатор водяной в правом переднем углу: подвеска на балке, тяги, шланги, трубы, наливная горловина и бачок."""
import sys,os; sys.path.insert(0,os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from registry import *; from hyd import *; import hyd; from layout import *; import sheet; from sheet import contour_body
from sdf import text3d
F=Fig(17); V=lambda *a: np.array(a,float); hull2=CrossSection.batch_hull; X_,Y_,Z_=V(1,0,0),V(0,1,0),V(0,0,1)
XR,YR,DZ=277.,-810.,-610.                                     # оси двигателя: середина сердцевины по x, ось радиатора по y, сдвиг высоты (z двигателя = z радиатора − 610)
RAD=ENGINE@Tr(XR,YR,DZ); RI=inv(RAD); Rp=lambda *p: pt(RAD,p); Rv=lambda *p: vec(RAD,p); Ev=lambda *p: vec(ENGINE,p)      # оси радиатора: x вперёд, y влево, z вверх, наклон 7° верхом назад
ey=lambda cs,y0,y1: on('xz',ext(cs,y1-y0,-y1))                # эскиз (x,z), вытянутый по Y от y0 до y1
def back(x,y,z): return frame((x,y,z),(-1,0,0),(0,0,1))
# ═════ шланг на валиках труб ═════
def rh(path,D,t,r=None,beads=()):
    """rad_hose, внутренний Ø = наружному Ø трубы; beads=[(от какого конца: 0 начало / 1 конец, расстояние до середины валика, высота валика, полуширина)] — на валике рукав растянут; хомут стоит за валиком, ближе к торцу рукава"""
    h=rad_hose(path,D,t=t,r=r); P=np.asarray(h.info['path'],float); L=hyd.path_len(P); bp=[(d if q==0 else L-d,z+.06,a) for q,d,z,a in beads]; x=[0,1.2,L-1.2,L]
    for s,z,a in bp: x+=[s-a-1.2,s-a,s+a,s+a+1.2]
    Q,s_=hyd._stn(P,x); u=np.zeros(len(s_))
    for s,z,a in bp: u=np.maximum(u,np.interp(s_,[s-a-1.2,s-a,s+a,s+a+1.2],[0,z,z,0]))
    ri=D/2+u; ro=ri+t; ro[[0,-1]]-=1.2; n=hyd._nc(D+2*t); b=hyd._tubemesh(Q,ro,ri,n); h.bodies=[(b,h.bodies[0][1])]; h.proxy=hyd._tubemesh(Q,ro-.12,ri,n); return h
# ═════ 1. радиатор: сердцевина, бачки, боковины, опоры ═════
W=320.; NU=V(-23,-168,1262); ND=V(-23,266,602); FN=V(0,28,1282); TS=V(-23,-92,1250); DC=V(-21,306,588); CLP=V(-13,120,1286)
ZBM=port(59,'радиатор',F.base)[0][2,3]; XBM=port(59,'радиатор',F.base)[0][0,3]; YBM=port(59,'радиатор',F.base)[0][1,3]; BP=212.; XP=XBM-13.; ZT=ZBM+4.   # балка: верх полки ZT, болты подвески на ±BP, X=XP
ZC=ZT+12.                                                     # низ чашек-опор (верх подушек), горизонтально в машине
EAR=(-46.,1182.); BK=[RI@t for t in port(19,'кожух болты',F.base)]        # отверстие ушка тяги (x,z); болты пластин кожуха в осях радиатора
OE=[(s*300.,z) for s in(1,-1) for z in(1054.,810.)]; XO=33.5; XI=59.; YI=302.; ZI=932.                      # ушки масляного радиатора рис. 8 и охладителя наддува рис. 13
def radiator():
    Yc=np.linspace(-298,298,38); tub=[box(21,2.4,538,(x,y,655),a='ccl') for y in Yc for x in(-11.4,11.4)]; tu=union(tub)
    n=40; zz=np.linspace(664,1185,2*n+1); g=(Yc[1]-Yc[0])/2-1.2-.25      # между трубками — гофрированная лента, зигзаг по высоте
    rb=ext(strip2([((g if i%2 else -g),z) for i,z in enumerate(zz)],.4,0),38,-19); rb=tf(rb,np.array([[0,0,1,0],[1,0,0,0],[0,1,0,0],[0,0,0,1.]])); tapes=[rb.translate((0,(a+b)/2,0)) for a,b in zip(Yc[:-1],Yc[1:])]
    # боковины: швеллеры с двумя прорезями и окном внизу, отверстия под болты кожуха
    sd=[]
    for s in(1,-1):
        c=union(box(50,1.6,592,(0,s*(W-.8),644),a='ccl'),[box(1.6,11.5,592,(x,s*(W-5.75),644),a='ccl') for x in(-24.2,24.2)])
        cut=[ey(slot2(L,10,90,c=(x,z)),-400,400) for x,z,L in((-12,775,170),(-12,1075,150))]+[ey(poly2([(-20,654),(6,654),(0,684),(-12,684)],2),-400,400)]+[tf(cyl(9,40,-20),t) for t in BK]
        sd.append(diff(c,cut))
    nut8=[tf(hexp(13,6.5,0,both=True)-cyl(8.2,20,-5),t@Tr(0,0,-3.4-1.6-6.55)) for t in BK]; b8=fast.bolt(8,16); w8=fast.spring_washer(8); hw=w8.info['h']
    # трубные доски с отбортовкой: трубки проходят насквозь
    up_=box(50,2*W-3.4,9,(0,0,1187),a='ccl')-box(46.6,2*W-7,8,(0,0,1188.8),a='ccl')-tu; dn_=box(50,2*W-3.4,8.8,(0,0,652.2),a='ccl')-box(46.6,2*W-7,8,(0,0,651.4),a='ccl')-tu
    up_,dn_=up_-union(sd),dn_-union(sd)
    clipz=[box(53,9,1.2,(0,y,1184.6),a='ccl')+union([box(1.2,9,14,(sx*25.8,y,1184.6),a='ccl') for sx in(1,-1)]) for y in(-225,-75,75,225)]+[box(53,9,1.2,(0,y,661.2),a='ccl')+union([box(1.2,9,13,(sx*25.8,y,649.4),a='ccl') for sx in(1,-1)]) for y in(-60,60)]
    clipz=[diff(c,box(49.9,40,30,(0,0,0),a='ccc').translate((0,(c.bounding_box()[1]+c.bounding_box()[4])/2,(c.bounding_box()[2]+c.bounding_box()[5])/2))) for c in clipz]
    # верхний бачок: купол, зиги, скосы по концам с заклёпками
    pr=hull2([rect2(46,8,0,(0,1200)),circ2(44,(-1,1262)),circ2(44,(1,1262))]); inn=pr.offset(-1.6); band=pr.offset(3.6)-rect2(100,8,0,(0,1196))
    top=ey(pr,-246,246); top=top+ey(band,150,186)+ey(band,58,66)+ey(band,84,92)+ey(band,-206,-160)
    end=[hull(ey(pr,s*245 if s>0 else -246,246 if s>0 else -245),box(46,2,44,(0,s*317.4,1195.5),a='ccl')) for s in(1,-1)]; top=union(top,end)-ey(inn+rect2(42,20,0,(0,1200)),-243,243); top=top-box(46.4,2*W-7,1,(0,0,1195.3),a='ccl')
    rv=[]
    for s in(1,-1):
        n_=unit((0,s*44.5,72.5)); T=lambda x,t: frame((x,s*(246+72.5*t),1284-44.5*t),n_); rv+=[tf(cyl(9,2.2,.05,6,n=10),T(x,t)) for x,t in((-9,.2),(-15,.5),(-17,.82),(9,.2),(13,.5),(12,.82))]
    # патрубок верхний, горловина с отводной трубкой, бобышки
    b=back(*NU); nu=tf(cyl(40,38,-4)+torus(40,3,31)-cyl(36.4,70,-6),b); top=top-tf(cyl(40.1,50,-6),b)
    fn=filler_neck(38,30,kind='rad',flange=46,mat='brass'); fnb=tf(union([q for q,_ in fn.bodies]),Tr(*FN)); ped=(hull(cyl(46,1.2,1281.2),box(40,46,1,(0,0,1270),a='ccl')).translate((0,FN[1],0))-cyl(38,24,1262).translate((0,FN[1],0))); sp=frame(FN+V(0,-19.9,20),(0,-1,0)); spt=tf(cyl(11,26)+cyl(12.2,1.6,19,c=.5)-cyl(7,40,-8),sp); ped=ped-top; fnb=diff(fnb,tf(cyl(7,40,-8),sp)); neck=union(ped,fnb)-spt; top=top-cyl(38,24,1262).translate((0,FN[1],0))
    ts=back(*TS); bs=fast.tapped(tf(cyl(23,9,-5,c2=1),ts),[ts@Tr(0,0,4)],14,1.5,12); bs=diff(bs,tf(cyl(12,30,-28),ts)); top=top-tf(cyl(23.1,14,-5.1),ts)-tf(cyl(12,30,-28),ts)
    bc=cyl(17,CLP[2]-1274,1274,c2=.8).translate((CLP[0],CLP[1],0)); bc=fast.tapped(bc-top,[Tr(*CLP)],8,1.25,12); top=top-cyl(8.4,40,1262).translate((CLP[0],CLP[1],0))
    # ушки тяг: полосы с двумя отверстиями снаружи боковин
    ears=[]; er=[]
    for s in(1,-1):
        e=hull2([circ2(24,EAR),circ2(24,(8,EAR[1]+20)),circ2(22,(8,EAR[1]-8))]); q=ey(e,W+.05,W+3.05) if s>0 else ey(e,-W-3.05,-W-.05); ears.append(diff(q,tf(cyl(8.6,900,-450),frame((EAR[0],0,EAR[1]),(0,1,0))))); er+=[tf(cyl(8,2,0,5,n=10)+cyl(3.8,6,-5.5,n=10),frame((x,s*(W+3.1),z),(0,s,0))) for x,z in((14,EAR[1]+16),(6,EAR[1]-8))]
    sd=[q-union([tf(cyl(4,40,-20,n=10),frame((x,0,z),(0,1,0))).translate((0,s*W,0)) for x,z in((14,EAR[1]+16),(6,EAR[1]-8))]) for q,s in zip(sd,(1,-1))]; ears=[q-union([tf(cyl(4,40,-20,n=10),frame((x,s*W,z),(0,1,0))) for x,z in((14,EAR[1]+16),(6,EAR[1]-8))]) for q,s in zip(ears,(1,-1))]
    # нижний бачок с вырезами под головки болтов, отстойник, опоры-чашки (низ чашек горизонтален в машине)
    M=lambda b: tf(b,RI); solid=hull(box(46,616,2,(0,0,651),a='ccl'),box(40,604,1,(0,0,640),a='ccl')); sm=hull(box(46,78,2,(0,278,650),a='ccl'),box(42,72,1,(0,278,577),a='ccl')); cv2=hull(box(42,612,2,(0,0,651.4),a='ccl'),box(36,600,1,(0,0,641.6),a='ccl'))
    low=(solid+sm)-cv2-hull(box(42,74,2,(0,278,647),a='ccl'),box(38,68,1,(0,278,578.6),a='ccl')); low=low-box(46.8,2*W-6.8,3,(0,0,651.3),a='ccl')
    cups=[]
    for s in(1,-1):
        yb=YBM+s*BP; c=hull(tf(box(46,52,1,(1,s*BP,650),a='ccl'),RAD),box(42,44,3,(XP,yb,ZC),a='ccl')); i_=hull(tf(box(43,49,1,(0,s*BP,650),a='ccl'),RAD),box(37,39,1,(XP-1,yb,ZC+3),a='ccl')); c=c-i_-cyl(10.6,20,ZC-5).translate((XP,yb,0))-box(60,34,20,(XP-40,yb,ZC+3),a='ccl'); cups.append(M(c)-solid-sm)
    b=back(*ND); nd=tf(cyl(44,40,-3)+torus(44,3,33)-cyl(40.4,70,-6),b); low=low-tf(cyl(44.1,50,-6),b); dc=back(*DC); db=fast.tapped(tf(cyl(22,5.6,-2.6,c2=1),dc),[dc@Tr(0,0,3)],14,1.5,12); low=low-tf(cyl(12.4,20,-10),dc); db=db-low-nd
    top,low=top-union(sd)-up_,low-union(sd)-dn_
    # ушки на передних кромках боковин: масляный радиатор (4) и охладитель наддува (2, с приварными гайками М10)
    oe=[]
    for y,z in OE: s=1 if y>0 else -1; g_=ext(strip2([(4,s*(W-3.0)),(XO-1.25,s*(W-3.0)),(XO-1.25,s*286)],2.5,[0,3,0]),28,z-14); oe.append(g_-on('yz',ext(slot2(12,9,0,(y,z)),40,XO-20))-union(sd)-box(3.2,9,60,(24.2,s*311,z),a='ccc'))
    ie=[]
    for s in(1,-1): g_=ext(strip2([(4,s*(W-3.1)),(XI-1.5,s*(W-3.1)),(XI-1.5,s*288)],3,[0,4,0]),40,ZI-20); ie.append(g_-on('yz',ext(circ2(10.5,(s*YI,ZI)),20,XI-10))-union(sd))
    in_=[tf(hexp(17,5,0,both=True)-cyl(8.6,20,-5),frame((XI-3.05-5,s*YI,ZI),(1,0,0))) for s in(1,-1)]
    px=union(box(45,2*W-4,540,(0,0,652),a='ccl'),union(sd),top,low,union(cups),union(ears),nu,nd,union(oe),union(ie),neck,spt,bs,bc,db)
    pk='paint_black'; f=V(1,0,0)
    return asm(('Трубка',tub,'brass'),('Лента охлаждающая',tapes,'copper',(90,0,0)),('Боковина',sd,pk,lambda c:(0,90 if c[1]>0 else -90,0)),('Доска трубная верхняя',up_,'brass',(0,0,60)),('Доска трубная нижняя',dn_,'brass',(0,0,-60)),('Зажим доски',[q for c in clipz for q in c.decompose()],pk,lambda c:(0,0,95 if c[2]>900 else -90)),
        ('Бачок верхний',top,pk,(0,0,130)),('Заклёпка бачка',rv,pk,(0,0,165)),('Патрубок верхний',nu,pk,(-90,0,130)),('Горловина',neck,'brass',(0,0,190)),('Трубка отводная',spt,'brass',(0,-50,190)),('Бобышка датчика',bs,pk,(-60,0,130)),('Бобышка скобы трубы',bc,pk,(0,0,185)),
        ('Бачок нижний',low,pk,(0,0,-130)),('Патрубок нижний',nd,pk,(-90,0,-130)),('Бобышка краника',db,pk,(-60,0,-130)),('Опора-чашка',cups,pk,(0,0,-185)),
        ('Ушко тяги',ears,pk,lambda c:(0,140 if c[1]>0 else -140,0)),('Заклёпка ушка',er,pk,lambda c:(0,170 if c[1]>0 else -170,0)),('Ушко масляного радиатора',oe,pk,lambda c:(60,110 if c[1]>0 else -110,0)),('Ушко охладителя наддува',ie,pk,lambda c:(90,120 if c[1]>0 else -120,0)),('Гайка приварная М10',in_,'zinc',lambda c:(50,120 if c[1]>0 else -120,0)),
        ('Гайка приварная М8',nut8,'zinc',lambda c:(0,60 if c[1]>0 else -60,0)),('Болт М8 крепления кожуха',[b8.tf(t@Tr(0,0,hw+.02)) for t in BK],None,lambda c:(0,190 if c[1]>0 else -190,0)),('Шайба пружинная',[w8.tf(t@Tr(0,0,.01)) for t in BK],None,lambda c:(0,165 if c[1]>0 else -165,0)),proxy=px)
rad=radiator(); F.add(1,rad,RAD)
# ═════ 17, 2, 13…16, 9…11 балка и упругая подвеска ═════
BB=[Tr(*T[:3,3]) for T in port(59,'радиатор болты',F.base)]; HB=[Tr(XP,YBM+s*BP,ZT) for s in(1,-1)]
x0,x1,HL=XP-17.,XP+28.,231.; beam=ext(poly2([(x0,YBM-HL),(x1-9,YBM-HL),(x1,YBM-HL+8),(x1,YBM+HL-8),(x1-9,YBM+HL),(x0,YBM+HL)],5),4,ZBM)+ext(poly2([(x1-4,YBM-HL+6),(x1,YBM-HL+6),(x1,YBM+HL-6),(x1-4,YBM+HL-6)]),34,ZBM)
beam=diff(beam,[cyl(22,20,ZBM-4).translate((T[0,3],T[1,3],0)) for T in HB]+[cyl(11,20,ZBM-8).translate((T[0,3],T[1,3],0)) for T in BB]); wn=[fast.tapped(hexp(17,8,ZBM+4.05,both=True).translate((T[0,3],T[1,3],0)),[Tr(T[0,3],T[1,3],ZBM+4.05)@Rx(180)],10,1.5,12) for T in BB]
F.add(17,asm(('Балка',beam,'paint_frame'),('Гайка приварная М10',wn,'zinc',(0,0,40))),ex=(0,0,-190))
F.bolt_up([T@Tr(0,0,-4)@Rx(180) for T in BB],0,top=[10,9,11],ex=(0,0,-330))
up_=rev([(7.6,-1.8),(10.8,-1.8),(10.8,0),(17,0),(17,5),(15.5,6.5),(15.5,12),(7.6,12)]); dn=tf(rev([(7.6,-1.8),(10.8,-1.8),(10.8,0),(16,0),(16,3),(14.6,4),(16,5),(16,7),(14.6,8),(14.6,10),(7.6,10)]),Tr(0,0,-4)@Rx(180))
pad=asm(('Подушка верхняя',up_,'rubber',(0,0,45)),('Подушка нижняя',dn,'rubber',(0,0,-30))); F.add(15,pad,HB,ex=(0,0,-235)); F.add(16,Part(tube(15,10.6,26,-14,ci=.5),'zinc'),HB,ex=(0,0,-290))
wsp=Part(tube(30,10.6,2.0,0,c=.3),'zinc'); F.add(14,wsp,[T@Tr(0,0,-14)@Rx(180) for T in HB],ex=(0,0,-330)); nz=-16.; cn=fast.nut(10,1.0,kind='castle',slot=3.6); F.add(13,cn,[T@Tr(0,0,nz)@Rx(180) for T in HB],ex=(0,0,-365))
b2=fast.bolt(10,42,P=1.0,b=24); zc=nz-cn.info['h']+2.0; zt=15.; b2=Part([(b2.bodies[0][0]-tf(cyl(3.4,30,-15,n=12),Tr(0,0,zc-zt)@Ry(90)),'steel_dark')],kind='bolt',d=10); F.add(2,b2,[T@Tr(0,0,zt+.05) for T in HB],ex=(0,0,-40)); F.add(12,fast.cotter(3.2,20,hole_l=11),[T@Tr(0,0,zc) for T in HB],ex=(0,-60,-365))
# ═════ 3, 44 тяги с упругими пакетами ═════
g,tp=7.0,4.0; gum=Part(rev([(7.8,.05),(17,.05),(18,1.5),(18,g-1.5),(17,g-.05),(7.8,g-.05)]),'rubber'); slv=Part(tube(15.4,10.5,2*g+tp,0,ci=.4),'zinc'); w5=Part(tube(28,10.5,3,0,c=.4),'zinc'); n8=F.P(8); w9=F.P(9); TY=W+3.1+2.5
PL=V(498.,-511.,912.); PR=V(524.,-1195.6,1242.); RAIL=865.                 # верх опорной пластины: левая — на верхней полке правого лонжерона, правая — кронштейн 67.074 (поз. 49 рис. 67)
def tie(s,P):
    """тяга: проушина на ушке радиатора, гиб, прямой стержень, резьба М10 внизу"""
    A=Rp(EAR[0],s*TY,EAR[1]); n=Rv(0,s,0); v=unit((P-A)-n*((P-A)@n)); k=A+v*36; d=unit(P-k); T=frame(P,-d,(0,1,0)); E=P+d*31; th=58.
    rod_=union(pipe(round_path([A+v*28,k,E-d*th],[0,6,0]),10,r=0),tf(fast.rod(10,1.5,th,c1=1),frame(E-d*th,d))); fT=frame(A,v,n); fl=hull(tf(cyl(22,5,-2.5),frame(A,n)),tf(box(5,16,1,(0,0,15),a='ccl'),fT))+hull(tf(box(5,16,1,(0,0,15),a='ccl'),fT),tf(cyl(10,1,30),fT)); eye=(rod_+fl)-tf(cyl(8.6,40,-20),frame(A,n)); return eye,T,d,A,n
def plate_left(P,T,d):
    """опорная пластина левой тяги: площадка поперёк тяги, гиб вниз и лапа на верхней полке лонжерона"""
    q=lambda x: (P[0]+x, P[2]-tp/2-x*d[0]/d[2]*1.); xl=P[0]-34.; pl=strip2([q(20),(xl,q(-34)[1]),(xl-3,RAIL+tp/2+.02),(xl-24,RAIL+tp/2+.02)],tp,[0,6,6,0]); pl=tf(ext(pl,44,-22),frame((0,P[1],0),(0,-1,0),(1,0,0))); pl=diff(pl,tf(cyl(16.4,60,-30),T),tf(cyl(38,2.5,0),T),tf(cyl(38,2.5,-tp-2.5),T)); return pl^box(400,400,400,(P[0],P[1],RAIL+.02),a='ccl')
for s,P,row in((1,PL,'p3'),(-1,PR,'p44')):
    eye,T,d,A,n=tie(s,P); oe=V(-190,s*40,-190)
    F.add(row,asm(('Стержень с проушиной',eye,'steel_dark'),('Пластина опорная',plate_left(P,T,d),'paint_frame',(-20,0,-90))) if s>0 else Part(eye,'steel_dark'),ex=oe); D_=T@Tr(0,0,-tp)@Rx(180)      # T: верх пластины, +Z вверх по тяге; D_: низ пластины, +Z к концу тяги
    F.add(6,gum,[T,D_],ex=[oe-d*0,oe+d*25]); F.add(7,slv,T@Tr(0,0,-tp-g),ex=oe+d*55); L=[T@Tr(0,0,g),D_@Tr(0,0,g)]; h5,h9=3.,w9.info['h']
    F.add(5,w5,L,ex=[oe-d*35,oe+d*85]); F.add(9,w9,[t@Tr(0,0,h5) for t in L],ex=[oe-d*50,oe+d*100]); F.add(8,n8,[t@Tr(0,0,h5+h9) for t in L],ex=[oe-d*68,oe+d*120])
    # верхний болт М8: головка с внутренней стороны ушка
    I_=frame(Rp(EAR[0],s*(W+.05),EAR[1]),-n,Rv(0,0,1)); O_=frame(Rp(EAR[0],s*(TY+2.55),EAR[1]),n,Rv(0,0,1)); b=F.P('p28'); F.add('p28',b,I_,ex=oe-n*70); w=F.P('p27'); h=0
    if s>0: F.add('p27',w,O_,ex=oe+n*45); h=w.info['h']
    F.add('p26',F.P('p26'),O_@Tr(0,0,h),ex=oe+n*75)
# ═════ 24 труба подводящая за радиатором, 25, 23, 46 — шланги верхней линии ═════
tH=port(18,'отвод к радиатору',F.base)[0]; tP=port(18,'подвод от радиатора',F.base)[0]
C=tH[:3,3]+tH[:3,2]*61; XT_=-116.; Kt=Rp(XT_,190,NU[2]); K=Rp(XT_,-225,NU[2]); N=Rp(XT_,-295,NU[2]); d1=unit(Kt-C); t4=4.5; dy=Rv(0,-1,0)
h25=rh([tH[:3,3]-tH[:3,2]*24.3,C,C+d1*80.5],40,t4,50,[(0,18.3,1.15,1.35),(1,17.5,1.2,1.25)]); qa=C+d1*55
main=round_path([qa,Kt,K],[0,70,0]); St=Rp(XT_,NU[1],NU[2]); Se=Rp(NU[0]-39,NU[1],NU[2]); stub=np.array([St,Se]); df=Rv(1,0,0)
bead=lambda T: tf(torus(40,2.4,0),T)
t24=union(pipe(main,40,r=0),pipe(stub,40,r=0),bead(frame(qa+d1*8,d1)),bead(frame(K-dy*8,dy)),bead(frame(Se-df*7,df))); t24=t24-pipe(np.vstack([main[0]-d1*3,main,main[-1]+dy*3]),36.8,r=0)-pipe(np.vstack([stub,stub[-1]+df*4]),36.8,r=0)
TAP84=port(84,'отверстия под краны отопления',default=[frame((662.93,-235.53,1470.58),(.007,.023,1.)),frame((619.89,-369.71,1433.95),(-.007,-.023,-1.))]); t24=diff(t24,[tf(cyl(12,14,-7),t) for t in TAP84])      # сливы из отопителей: под бобышками трубы 84.010
# скоба трубы: хомут, приваренный к трубе, с лапой на бобышку верхнего бачка
hp=XT_; lug=hull(box(CLP[0]+12-hp,24,3,((CLP[0]+12+hp)/2,CLP[1],CLP[2]),a='ccl'),box(8,24,3,(hp,CLP[1],CLP[2]),a='ccl'))+hull(box(20,24,3,(hp+4,CLP[1],CLP[2]),a='ccl'),box(34,24,1,(hp,CLP[1],NU[2]+16),a='ccl')); hoop=tf(tube(45,40.05,24,-12),frame((hp,CLP[1],NU[2]),(0,1,0))); Tc=Tr(*CLP)
lug=((lug+hoop)-tf(cyl(40.05,60,-30),frame((hp,CLP[1],NU[2]),(0,1,0)))-tf(cyl(9,20,-10),Tc)); lug=tf(lug,RAD); Tm=RAD@Tc
F.add('p24',asm(('Труба',t24,'paint_black'),('Скоба крепления',lug,'paint_black',tuple(Rv(40,0,45)))),ex=(-250,0,0)); F.add('p28',F.P('p28'),Tm@Tr(0,0,3+F.P('p27').info['h']),ex=(-250,0,140)); F.add('p27',F.P('p27'),Tm@Tr(0,0,3),ex=(-250,0,115))
h23=rh([Se-df*25,Rp(NU[0]-13,NU[1],NU[2])],40,t4,None,[(0,18,1.2,1.25),(1,18,1.5,1.5)]); h46=rh([K-dy*26,N-dy*30],40,t4,None,[(0,18,1.2,1.25),(1,24,1.2,1.25)])
F.add('p25',h25,ex=(-250,130,0)); F.add('p23',h23,ex=(-125,0,0)); 
def clamps(row,h,ends,up,ex,a=(0,0)):
    for i,n in enumerate(ends):
        if n: c=clamp_worm(h.info['Dc1' if i==0 else 'Dc2']); cf=h.info['clamps'][i]; z=cf[:3,2]; F.add(row,c,frame(cf[:3,3],z,up)@Rz(a[i]),ex=ex[i] if np.ndim(ex)>1 else ex)
def wclamp(h,i,up,a=0): c=clamp_worm(h.info['Dc1' if i==0 else 'Dc2']); cf=h.info['clamps'][i]; return c.tf(frame(cf[:3,3],cf[:3,2],up)@Rz(a))
F.add('p46',asm(('Шланг',h46),*[('Хомут червячный',wclamp(h46,i,(-1,0,-.8)),None,tuple(s*48*unit(h46.info['clamps'][i][:3,2]))) for i,s in((0,-1 if (h46.info['clamps'][1][:3,3]-h46.info['clamps'][0][:3,3])@h46.info['clamps'][0][:3,2]>0 else 1),(1,1 if (h46.info['clamps'][1][:3,3]-h46.info['clamps'][0][:3,3])@h46.info['clamps'][1][:3,2]>0 else -1))]),ex=(-250,-70,0))
clamps('p22',h25,(1,1),(-.3,1,0),[(-250,130,-25),(-250,105,0)]); clamps('p22',h23,(1,1),(0,.3,1),[(-140,0,0),(-110,0,0)],a=(0,0))
# ═════ 34…36, 33, 31, 32 наливная горловина у верха бокового люка ═════
Nf=frame(N,(0,-1,0),(0,0,1)); B2=[(-18.,37.),(-18.,-37.)]      # +Z — к пробке (вправо), +X вверх; z=0 — плоскость кронштейна
flg=hull2([circ2(24,p) for p in B2]+[circ2(50)]); nk=union(ext(flg,4,-4),cyl(40,62,-62),torus(40,2.4,-54)); nk=nk+tf(fast.rod(46,3,32),Tr(0,0,-.5)); nk=diff(nk,cyl(35,140,-80)); nk=drill(nk,[Tr(a,b,0) for a,b in B2],6.6)
F.add('p34',Part(nk,'paint_black'),Nf,ex=(-250,-170,0))
ZBELT=1563.                                                   # низ подоконного пояса 67.082 над люком
def neck_bracket():
    """кронштейн: лапы с приварными гайками М6, вырез под горловину; верх отогнут наружу и приварен снизу к подоконному поясу боковины"""
    H1=ZBELT-N[2]-33.; o=poly2([(-31,-48),(4,-48),(10,-42),(H1,-42),(H1,60),(14,60),(2,48),(-31,48)],6); u_=hull2([circ2(51),rect2(10,51,0,(-60,0))]); s=ext(o-u_,2.5); a=38.; L=(33.-2.)/math.cos(math.radians(a))
    top=tf(ext(poly2([(0,-42),(L,-42),(L,60),(0,60)],4),2.5),Tr(H1-.8,0,0)@Ry(-a)); s=union(s,top); s=diff(s,[cyl(6.6,20,-5).translate((a_,b_,0)) for a_,b_ in B2]); n=[fast.tapped(hexp(10,5,2.55,both=True).translate((a_,b_,0)),[Tr(a_,b_,2.55)@Rx(180)],6,1.0,8) for a_,b_ in B2]; return s,n
nb,nn=neck_bracket()
F.add('p33',asm(('Кронштейн',nb,'paint_black'),('Гайка приварная М6',nn,'zinc',(0,0,25))),Nf@Tr(0,0,.05),ex=(-250,-330,100)); T2=[Nf@Tr(a,b,-4)@Rx(180) for a,b in B2]; F.bolt_up(T2,0,top=['p32','p31'],ex=(-250,-120,0))
seal=Part(rev([(0,32.2),(20.4,32.2),(20.4,34.6),(0,34.6)])+rev([(12,8),(16.8,8),(17.2,9),(17.2,33),(0,33),(0,30),(12,30)]),'rubber'); capb=diff(rev([(0,12),(25.5,12),(27,13.5),(27,37),(25.5,38.4),(0,38.4)]),tf(fast.tap(46,3,35.4),Tr(0,0,-.5))); capb=diff(capb,[cyl(3,20,15,n=6).translate((28.2*math.cos(a),28.2*math.sin(a),0)) for a in np.arange(0,2*pi,pi/12)])
F.add('p35',seal,Nf,ex=(-250,-420,0)); F.add('p36',Part(capb,'plastic_black'),Nf,ex=(-250,-490,0))
# ═════ 29 пробка, 30 датчик, 18 краник ═════
F.add('p29',filler_cap(38,'rad'),RAD@Tr(FN[0],FN[1],FN[2]+30),ex=(0,0,75)); F.add('p30',sensor(14,1.5,taper=False,S=19,bulb=(9,14)),RAD@back(*TS)@Tr(0,0,3.9),ex=(-30,-10,95)); F.add(18,drain_cock(14,1.5,taper=False,a=90),RAD@back(*DC)@Tr(0,0,3)@Rz(180),ex=(-60,0,-20))
# ═════ нижняя линия (оси двигателя): радиатор — 4 — 19 — 25 — 21 — 23 — насос ═════
Q=lambda *p: E(*p); yn,zn=YR+ND[1],ND[2]+DZ; x0h=XR+ND[0]-15; U2,U3=Q(135,yn+16,110),Q(252,-440,104)
h4=rh([Q(x0h,yn,zn),Q(135,yn,zn),U2,U3],44,5,52,[(0,18,1.5,1.5),(1,17.5,1.2,1.4)])
p0=tP[:3,3]; dp=unit(tP[:3,2]); A=p0+dp*134.; du=unit(U3-U2); B=U3+du*56; g1=unit(B-A)
h23b=rh([p0-dp*24.5,p0+dp*29],38,4.2,None,[(0,18,1.4,1.7),(1,17.5,.8,1.6)]); t21a=p0+dp*8; t21b=A-dp*46; h25b=rh([A-dp*66,A,A+g1*76],38,t4,46,[(0,18,.8,1.6),(1,18.5,.8,1.6)])
t21=pipe([t21a,t21b],38,d=34.6)+tf(tube(39.6,37,3),frame(t21a+dp*2,dp))+tf(tube(39.6,37,3),frame(t21b-dp*3.5,dp))
T0=frame(U3-du*22,du); P19=round_path([pt(T0,(0,0,56)),B,A+g1*54],[0,55,0]); bell=rev([(20.3,0),(22,0),(22,3),(23.2,4.5),(22,6),(22,34),(20.6,36),(20.6,44),(19,48),(19,57),(17.3,57),(17.3,47),(18.8,43),(18.8,37),(20.3,34)]); t19=union(pipe(P19,38,d=34.6),tf(bell,T0),tf(tube(39.6,37,3),frame(A+g1*56,g1)))
F.add(4,h4,ex=(-150,0,0)); k45=clamp_worm(h4.info['Dc1']); c0,c1=h4.info['clamps']; F.add('p45',k45,[frame(c0[:3,3],c0[:3,2],(0,-1,.6)),frame(c1[:3,3],c1[:3,2],(0,.3,1))],ex=[(-130,0,0),(-135,0,0)])
F.add('p19',Part(t19,'paint_black'),ex=(-60,60,20)); F.add('p25',h25b,ex=(20,150,60)); F.add('p21',asm(('Патрубок',t21,'paint_black'),('Хомут червячный',wclamp(h23b,1,(.4,0,1)),None,tuple(dp*-40))),ex=(20,240,100)); F.add('p23',h23b,ex=(20,330,130))
clamps('p22',h25b,(1,1),(1,0,.3),[(20,170,68),(20,128,55)],a=(0,0)); clamps('p22',h23b,(1,0),(.4,0,1),(20,345,135))
# ═════ 39, 38 бачок; 37 хомут с кронштейном; 40…42 крепёж; 43 шланг ═════
WX,WY=150.,116.; TB=Tr(102,-1088,1306)@Rz(-90)               # местная +X — к борту (люку), +Y — вперёд; в машине бачок 116 по X, 150 по Y, сразу за задней панелью капота
prof=[(-7,0),(-1,3),(0,8),(0,62),(4,65),(4,70),(0,73),(0,104),(4,107),(4,112),(0,115),(0,150)]+[(-36+36*math.cos(t),150+48*math.sin(t)) for t in np.linspace(.12,1.42,11)]; body=contour_body((WX,WY,40),prof); inn=contour_body((WX,WY,40),[(a-2.4,z+(2.4 if z<20 else -2.0 if z>151 else 0)) for a,z in prof if a<=0]); nn_=cyl(40,16,195); tank=diff(union(body,nn_,tf(fast.rod(44,3,13),Tr(0,0,198)),tf(cyl(11,20)+cyl(12.2,1.6,14,c=.5),Tr(0,0,.5)@Rx(180))),inn,cyl(33,30,188),cyl(9,40,-22))
mx=tf(text3d('MIN',11,1.2,c=.1),frame((WX/2-.1,0,50),(1,0,0),(0,1,0))); ln=box(1,32,1.6,(WX/2,0,42),a='ccl')
F.add('p39',Part(union(tank,mx,ln),'plastic_white'),TB,ex=(0,-560,0))
pc=diff(union(cyl(58,3,198.5+0,c=.8),cyl(52,18,198.5,c2=1.5),hexp(30,13,216,both=True)),tf(fast.tap(44,3,14),Tr(0,0,198)),cyl(24,16,210)); F.add('p38',Part(pc,'plastic_black'),TB,ex=(0,-560,90))
zs=76.; hb=26.; X8=WX/2+9.; YH=33.
def strap():
    a=WX/2+.9; b=WY/2+.9; out=[]
    for s in(1,-1):
        P=[(X8,s*18),(X8,s*(b-10)),(a-8,s*b),(-a,s*b),(-a,s*4.),(-a-24,s*4.)]; k=ext(strip2(P,1.6,[0,3,14,40.9,2,0]),hb,zs); k=diff(k,tf(cyl(6.6,60,-30),frame((X8,s*YH,zs+hb/2),(1,0,0))),tf(cyl(6.6,200,-100),frame((-a-14,0,zs+hb/2),(0,1,0)))); out.append(k)
    # кронштейн: площадка с отогнутыми краями под ушами хомута, стойка вверх, верх отогнут к борту и приварен к подоконному поясу
    x0=X8+1.8; zt=ZBELT-.05-TB[2,3]; w=hb+8; br=ext(strip2([(x0+16,-52),(x0,-52),(x0,52),(x0+16,52)],2,[0,2,2,0]),w,zs-4); st=tf(ext(strip2([(x0,zs),(x0,zt-14),(x0+12,zt-1.0),(x0+34,zt-1.0)],2,[0,5,4,0]),30,-50),np.array([[1,0,0,0],[0,0,-1,0],[0,1,0,0],[0,0,0,1.]])); br=diff(union(br,st),[tf(cyl(6.6,60,-30),frame((X8,s*YH,zs+hb/2),(1,0,0))) for s in(1,-1)]); return asm(('Лента хомута',out,'zinc',lambda c:(0,60 if c[1]>0 else -60,0)),('Кронштейн',br,'paint_black',(70,0,0))),a
st,_a=strap(); F.add(37+1,st,TB,ex=(0,-330,-40))
T1=[TB@frame((X8+.8+2+.02,sy_*YH,zs+hb/2),(1,0,0)) for sy_ in (1,-1)]; Ti=[TB@frame((X8-.8,sy_*YH,zs+hb/2),(-1,0,0)) for sy_ in(1,-1)]; m6=F.P(43); w6=F.P(42); g6=F.P(41)
F.add(43,m6,Ti,ex=(0,-260,-40)); F.add(42,w6,T1,ex=(0,-425,-40)); F.add(41,g6,[t@Tr(0,0,w6.info['h']) for t in T1],ex=(0,-450,-40))
xe=-_a-14; Ta=TB@frame((xe,4.8,zs+hb/2),(0,1,0)); Tb=TB@frame((xe,-4.8,zs+hb/2),(0,-1,0)); F.add(43,m6,Ta,ex=(60,-330,-40)); F.add(42,w6,Tb,ex=(-35,-330,-40)); F.add(41,g6,Tb@Tr(0,0,w6.info['h']),ex=(-60,-330,-40))
P0=Rp(FN[0],FN[1]-20-7,FN[2]+20); tb=pt(TB,(0,0,-19)); hp_=np.vstack([round_path([P0,Rp(0,-46,1302),Rp(-64,-46,1296),Rp(-64,-52,1212)],[0,24,28,0]),spline([Rp(-64,-52,1210),Rp(-68,-90,1180),E(200,-990,560),E(190,-1080,560),V(500,-1171,1370),V(442,-1175,1285),V(370,-1175,1240),V(265,-1172,1222),V(170,-1160,1222),V(118,-1112,1240)],10)[1:],[tb-V(0,0,22),tb+V(0,0,16)]]); F.add('p43',Part(pipe(hp_,17,d=10.8,r=0),'hose'),ex=(0,-120,40))
# ═════ порты ═════
F.port('радиатор верх',RAD@back(NU[0]-34,NU[1],NU[2]),'верхний патрубок Ø40 с валиком, назад; занят шлангом 23',D=40.0); F.port('радиатор низ',RAD@back(ND[0]-37,ND[1],ND[2]),'нижний патрубок Ø44 в отстойнике слева, назад; занят шлангом 4',D=44.0)
F.port('кожух вентилятора',RAD@back(-25,0,932),'задняя плоскость сердцевины радиатора, ось по высоте вентилятора',L=640.0,H=592.0)
F.port('рамка',RAD@frame((25,0,932),(1,0,0),(0,1,0)),'передняя плоскость сердцевины радиатора, +Z вперёд; ширина по боковинам 640',L=640.0,H=592.0)
F.port('масляный радиатор',[RAD@frame((XO,y,z),(1,0,0),(0,1,0)) for y,z in OE],'4 ушка на боковинах радиатора с пазами 9×12 под болты М8 кронштейнов масляного радиатора рис. 8, +Z вперёд; порядок: левые верх/низ, правые верх/низ',d=9.0,t=2.5)
F.port('онв крепление',[RAD@frame((XI,s*YI,ZI),(1,0,0),(0,1,0)) for s in(1,-1)],'2 ушка на боковинах радиатора (левое, правое) под кронштейны охладителя наддува рис. 13: отверстие Ø10,5, сзади приварная гайка М10×1,5, +Z вперёд',d=10.0,P=1.5,t=3.0)
F.port('датчик температуры',RAD@back(*TS)@Tr(0,0,4),'бобышка датчика ТМ111 (М14×1,5) на верхнем бачке, назад; занята датчиком 30',d=14.0,P=1.5)
F.port('тяга правая',frame(PR,-tie(-1,PR)[2],(0,1,0)),'место лапы кронштейна 67.074 под правую тягу: верх лапы, +Z вверх по тяге; отверстие Ø16,5 под втулку 7, лист 4 мм',d=16.5,t=4.0)
_h=port(18,'отопитель',F.base,default=[])
if _h: F.port('отопитель',_h,'слив из отопителя в систему охлаждения: резьба КГ 3/8 в корпусе водяного насоса (тот же порт рис. 18); на самом радиаторе и трубах рис. 17 штуцера отопителя нет',d=16.6,P=1.34)
F.port('радиатор бок',[RAD@frame((0,s*320,1080),(0,s,0),(0,0,1)) for s in(1,-1)],'наружные стенки боковин радиатора')
F.view=dict(dir='148,26',ex=1.0)
F.notes+=['Рис. 17: сердцевина 600×530×48 (2 ряда плоских трубок, между ними гофрированные ленты), бачки и боковины — по пропорциям чертежа между балкой подвески и капотом; радиатор наклонён на 7°, поперёк оси двигателя, балка горизонтальна','Рис. 17: хомутов поз. 22 в таблице 7 и поз. 45 — 2, стыков на чертеже 12: недостающие три хомута включены частями: два — в шланг 46, один (дальний конец шланга 23) — в патрубок 21','Рис. 17: нижняя линия собрана по количествам для 32053-07 (насос — 23 — 21 — 25 — 19 — 4 — радиатор). Патрубок 20 в таблице имеет количество 0; труба 3205-70-1303041 с кранами отопления (рис. 84, поз. 10) по смыслу стоит на его месте, но третьего шланга 25 для неё каталог не даёт','Рис. 17: шайб 27 — две, как на чертеже: у левой тяги и у скобы трубы; у правой тяги гайка без шайбы','Рис. 17: левая тяга заканчивается на пластине, приваренной к верхней полке правого лонжерона (в каталоге пластина не названа), правая — в кронштейне 3205-1302038 боковины (рис. 67)','Рис. 17: болты М8 пластин кожуха вентилятора, ушки масляного радиатора и охладителя наддува в каталоге не названы — включены в радиатор; кронштейн бачка построен вместе с хомутом 37 и приварен к подоконному поясу']
F.save()
