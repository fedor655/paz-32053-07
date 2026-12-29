"""Рис. 62 — стеклоочистители (левый и правый) с приводом, рычагами-параллелограммами, щётками; омыватель: бачок с насосом, держатель, трубопроводы, жиклёры."""
import sys,os; sys.path.insert(0,os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from registry import *; from rot import *; from elec import *; from layout import *; from sheet import fillet2, cut; from core import split, SM
def p2(P,r):
    """контур с разными радиусами углов"""
    P=[tuple(map(float,q)) for q in P]; a=sum(P[i][0]*P[(i+1)%len(P)][1]-P[(i+1)%len(P)][0]*P[i][1] for i in range(len(P))); P,r=(P,r) if a>0 else (P[::-1],r[::-1]); return CrossSection([fillet2(P,r)])
F=Fig(62); A=np.array; TW=port(63,'стеклоочиститель',F.base); NB=port(63,'стеклоочиститель болты',F.base); JT=port(63,'омыватель жиклер',F.base)
ZF=round(float((inv(TW[0])@NB[0])[2,3]),2)-.05                 # плоскость прилегания привода (ось вала — Z рамки, +Z наружу; левый: +X к борту, центр машины в −X)
prism_x=lambda pts,x0,x1: tf(ext(poly2([(y,z) for z,y in pts]),x1-x0),np.array([[0,0,1,x0],[1,0,0,0],[0,1,0,0],[0,0,0,1.]]))     # контур (z,y) → призма вдоль X
# ════════ привод: кронштейн, редуктор с червяком, мотор, кривошип с тягой, вал в резьбовой трубе ════════
C=A([5.,-75.]); ZP=ZF-65.0; ZW=ZP-39.0                          # ось колеса; наружная (к салону) грань основной плиты; середина червячного колеса
HB=[(q:=(inv(TW[0])@N))[:2,3] for N in NB[:4]]                  # отверстия крепления в осях вала: верх ×2, низ ×2
YB,YT=HB[2][1]+18.0,HB[0][1]+19.0; YL_=HB[0][1]-9.0                                               # полки
def bracket():
    """гнутый кронштейн 3 мм: плита с окном под ступицу, полки вверху и внизу, лапки с овальными пазами, косынки сгиба"""
    x0=ZF-1.5; pr=[(x0,-27),(x0,YT-1.5),(ZP+1.5,YT-1.5),(ZP+1.5,YB+1.5),(x0,YB+1.5),(x0,YB-31)]; cs=strip2([(b,a) for a,b in pr],3,4.5); s=tf(ext(cs,142,-74),A([[0,0,1,0],[1,0,0,0],[0,1,0,0],[0,0,0,1.]]))
    arc=[(-12-34*math.sin(t),6+(YT-4.5)*math.cos(t)) for t in np.linspace(0,pi/2,14)]; main=p2([(-60,YB-2),(60,YB-2),(60,YT+2),(-22,YT+2),(-22,4),(-22,-86),(-60,-96)],[2,2,2,2,2,2,10])      # полки; сама плита — с дугой слева вверху
    face=poly2([(-60,YB-2),(60,YB-2),(60,YT+2),(-12,YT+2)]+arc+[(-46,-3),(-44,-8),(-44,-86),(-60,-96)],0); rim=strip2([(30,YT+.2)]+[(x+1.2,y-1.2) for x,y in arc]+[(-44.8,-3)],2.4)
    win=ext(rect2(36,42,4,(-17,10)),12,ZP-6); slt=[ext(slot2(13,3.2,0,(x,YT-11.5)),12,ZP-6) for x in(-8,10)]; wr=ext(rect2(40.5,46.5,6,(-17,10))-rect2(36,42,4,(-17,10)),4.2,ZP-1.5); up=p2([(-72,YL_),(-30,YL_),(-26,0),(26,0),(30,YL_),(70,YL_),(70,YT+2),(-72,YT+2)],[3,8,2,2,8,3,3,3])+circ2(54); lo=poly2([(-74,YB-30),(18,YB-30),(22,YB-20),(66,YB-20),(66,YB+2),(-74,YB+2)],2)
    s=s^union(ext(face,5.2,ZP-3),ext(main,ZF-5.2-ZP-2,ZP+2),ext(up,8,ZF-5.3),ext(lo,8,ZF-5.3)); slot=lambda x,y: ext(slot2(13 if y>0 else 10.4,6.8,90,(x,y+(0 if y>0 else .6))),12,ZF-8)
    s=union(s,ext(rim,9.5,ZP-1.5),wr); s=diff(s,win,slt,[slot(*h) for h in HB],ext(circ2(70,tuple(C)),20,ZP-8),[cyl(5.4,20,ZP-8).translate((C[0]+44*math.cos(a),C[1]+44*math.sin(a),0)) for a in np.radians((-60,60,180+30))],cyl(20.2,20,ZF-10))
    dart=[hull(box(5,.6,15,at=(x,YB+2.9,ZP+2.9),a='ccl'),box(5,15,.6,at=(x,YB+2.9,ZP+2.9),a='cll')) for x in(-34,34)]; emb=hull(ext(rect2(76,34,8),.1),ext(rect2(70,28,6),2.6)); emb=tf(emb,Tr(4,YB+2.8,ZF-32)@Rx(-90)); return union(s,dart,emb)
LV=44.0; CR=22.0                                                # рычаг вала, кривошип
def solve():
    """парковка: тяга и кривошип сложены в линию; возвращает углы рычага и кривошипа, длину тяги"""
    m=LV*A([-1,0]); L=math.sqrt(((m-C)**2).sum()); f=lambda a: np.linalg.norm(LV*A([math.cos(a),math.sin(a)])-C)-(L-CR)
    a,b=math.radians(180),math.radians(245)
    for _ in range(50):
        c=(a+b)/2
        if f(a)*f(c)<=0: b=c
        else: a=c
    p=LV*A([math.cos(a),math.sin(a)]); u=(p-C)/np.linalg.norm(p-C); return p,C-CR*u,L
PA,PB,LR=solve(); ZL,ZT,ZC=ZF-34,ZF-41,ZF-52                    # уровни: рычаг вала, тяга, кривошип (середины)
def link(p,q,w0,w1,t,z,hole=8): return diff(hull(cyl(w0,t,z-t/2).translate((*p,0)),cyl(w1,t,z-t/2).translate((*q,0))),[cyl(hole+.1,t+2,z-t/2-1).translate((*k,0)) for k in(p,q)])
def pin(p,z0,z1):
    """палец шарнира: головка, стержень Ø8, шайба и гайка М8"""
    b=union(cyl(7.9,z1-z0+13,z0-9.5),cyl(14,3,z1+.02)).translate((*p,0)); return [('Палец тяги',b,'steel_bright',(0,-150,75)),('Гайка пальца',diff(tf(hexp(13,6),Tr(*p,z0-7.62)),b),'zinc',(0,-150,-30)),('Шайба пальца',diff(tf(cyl(16,1.4,6.02),Tr(*p,z0-7.6)),b),'zinc',(0,-150,-5))]
def drive(mir):
    b=[]; g=lambda n,s,m,ex=None: b.append((n,s,m,ex)); WF=frame((C[0]+17,C[1]+36.75,ZW),(-1,0,0),(0,-1,0))
    bo=rev([(10.05,ZF-24),(13,ZF-24),(15,ZF-22),(15,ZF-13),(16.5,ZF-12.4),(16.5,ZF-3.05),(15,ZF-.1),(15,ZF+3),(10.05,ZF+3)],40); g('Кронштейн',diff(bracket(),bo),'paint_black'); g('Втулка вала',bo,'zinc_white',(0,0,45))          # кронштейн со ступенчатой бобышкой вала
    yw=C[1]+36.75; case=diff(union(rev([(0,ZW-14),(33.5,ZW-14),(38.5,ZW-10),(39,ZP-3.2),(48,ZP-3.2),(48,ZP-.05),(0,ZP-.05)],48).translate((*C,0)),tf(cyl(27,86,-52,n=28),frame((C[0]-3,yw,ZW),(1,0,0))),tf(cyl(72,5,0,n=44),frame((-46,yw,ZW),(1,0,0))),
        [hull(box(30,2.4,2.4,at=(-26,yw+g_*24,ZW),a='ccc'),box(2.4,2.4,2.4,at=(-40,yw+g_*30,ZW),a='ccc'),box(26,2.4,2.4,at=(-26,yw+g_*8,ZW),a='ccc')) for g_ in(-1,1)]),
        cyl(70,60,ZW-10.6,n=44).translate((*C,0)),tf(cyl(15.5,68,-50,n=24),frame((C[0]-3+8,yw,ZW),(1,0,0))),tf(cyl(8.06,28.2,0,n=20),frame((C[0]+5,yw,ZW),(1,0,0))),tf(cyl(30,3,-.1),frame((-46,yw,ZW),(1,0,0))),box(200,200,20,at=(C[0],yw,ZP-.05),a='ccl')); m=motor(72,100,shaft=None,leads=None,rear=None,vents=False,color='paint_black'); TM=frame((-146,yw,ZW),(1,0,0),(0,0,1)); case=diff(case,tf(m.solid(),TM),[tf(cyl(5.02,20,-10),Tr(C[0]+44*math.cos(a),C[1]+44*math.sin(a),ZP)) for a in np.radians((-60,60,210))]); g('Корпус редуктора',case,'alu_cast',(0,0,-120))
    # оребрённая ступица-крышка, видимая в окне плиты
    dish=diff(rev([(6.1,ZP-5),(33,ZP-5),(34.6,ZP-3.3),(34.6,ZP+3),(31,ZP+5),(18,ZP+7),(15,ZP+8.3),(6.1,ZP+8.3)],44),rev([(11,ZP-6),(31,ZP-6),(31,ZP+2),(16,ZP+4),(11,ZP+4)],32)); ribs=[tf(hull(box(16,2,1,at=(24.5,0,ZP+4.4),a='ccl'),box(2,2,3.2,at=(16,0,ZP+5),a='ccl'),box(2,2,2.4,at=(32,0,ZP+3.6),a='ccl')),Rz(30*k)) for k in range(12)]
    g('Крышка редуктора',union(dish,ribs).translate((*C,0)),'alu_cast',(0,-40,-25))
    wm=worm(1.25,1,13.5,34,top=[(8,26.5)],bot=[(8,11)]); g_=gear(wm.info['mn'],50,9,helix=wm.info['helix'],hub=(24,16,-3)); g('Червяк',wm.tf(WF).bodies[0][0],'steel',(0,110,-75)); G=g_.tf(WF@mate(wm,g_,a=0,z=17)); g('Червячное колесо',G.bodies[0][0]-cyl(12.05,40,ZW-20).translate((*C,0)),'nylon',(0,-30,-75))
    g('Ось колеса',union(cyl(11.98,ZC+2.5-ZW+9,ZW-9),fast.rod(10,1.25,5.2).translate((0,0,ZC+2.5))).translate((*C,0)),'steel_bright',(0,-150,-75))
    # кривошип с гайкой, тяга с втулками, рычаг вала
    g('Кривошип',diff(union(hull(cyl(26,5,ZC-2.5).translate((*C,0)),cyl(18,5,ZC-2.5).translate((*PB,0))),cyl(24,6.4,ZC-3.9).translate((*C,0))),cyl(12.05,20,ZC-9).translate((*C,0)),cyl(8.1,20,ZC-9).translate((*PB,0))),'zinc',(0,-150,15))
    g('Гайка кривошипа',tf(hexp(17,4.2)-cyl(9.95,20,-5),Tr(*C,ZC+2.6)),'zinc',(0,-150,40))                                   # низкая гайка кривошипа: под тягой остаётся зазор
    g('Тяга',link(PA,PB,20,20,4,ZT,14),'zinc_white',(0,-190,40)); g('Втулка тяги',[tube(13.9,8.1,6.4,ZT-3.2).translate((*q,0)) for q in(PA,PB)],'plastic_black',(0,-150,55))
    g('Рычаг вала',diff(union(link(PA*0,PA,24,18,5,ZL,8)),cyl(10.02,20,ZL-10)),'zinc',(0,-60,70)); g('Шайба вала',cyl(16,3.4,ZL-5.95)-cyl(10.2,20,ZL-10),'zinc',(0,-60,40))
    b.extend(pin(PA,ZT-3.3,ZL+2.55)); g('Палец кривошипа',union(cyl(8,ZT+5-ZC+3,ZC-3),cyl(12,1.2,ZC-3.75),cyl(13,ZT-3.3-ZC-2.55,ZC+2.55),cyl(14,2.6,ZT+3.3,c=.6)).translate((*PB,0)),'steel_bright',(0,-150,95))      # палец кривошипа расклёпан снизу, тяга — над гайкой вала
    # вал с накаткой и резьбовым концом
    g('Вал',union(cyl(9.98,17.2-ZL+6,ZL-6),knurl(10.6,5,'straight').bodies[0][0].translate((0,0,ZL-2.5)),rev([(0,17),(5,17),(5.6,18.3),(5.0,26.5),(3,27),(0,27)],20),knurl(11.0,6.5,'straight').bodies[0][0].translate((0,0,19.2)),fast.rod(6,1.0,10.5).translate((0,0,26.0))),'steel_bright',(0,0,190))
    g('Электродвигатель',m.tf(TM),None,(-150,0,-120)); g('Крышка подшипника электродвигателя',tf(union(cyl(46,7,-7.02,c=1.5),cyl(17,11,-10.9,c=1)),TM),'zinc',(-210,0,-120))
    g('Винт редуктора',[tf(union(hexp(8,3.5),cyl(5,9,-9)),Tr(C[0]+44*math.cos(a),C[1]+44*math.sin(a),ZP+3.05)) for a in np.radians((-60,60,210))],'zinc',(0,0,25))
    p=asm(*b,kind='wiper'); p=p.mirror('x') if mir else p
    tube_=union(diff(rev([(5.05,ZF-24.5),(10,ZF-24.5),(10,ZF+3.2),(8.9,ZF+3.2),(8.9,ZF+5),(7.4,ZF+5),(7.4,13.2),(7.4,17),(5.05,17)],32),box(30,30,8,at=(0,6.4,12.6),a='cll'),box(30,30,8,at=(0,-6.4,12.6),a='chl')),diff(fast.rod(19.8,1.5,12-ZF-3.4).translate((0,0,ZF+3.3)),cyl(14.4,80,-60)))
    return p+asm(('Труба вала',tube_,'steel',(0,0,110)))
def cable(s):
    """провод мотора с колодкой: вниз от корпуса у редуктора"""
    yw=C[1]+36.75; P=[(-70*s,yw-37.6,ZW),(-70*s,yw-52,ZW),(-76*s,yw-78,ZW+3),(-80*s,yw-100,ZW+12)]; h=harness([([tuple(map(float,q)) for q in P],8,'c4')],wrap='tube'); return h
SD=[(1,TW[0],False,1),(-1,TW[1],True,2)]; ENDS=[]
# ════════ стекло: наружная поверхность вдоль вертикали щётки ════════
GL=[b for u,T,b in placed(63,['63.046','63.045'])]
def glass(y,z):
    p,n=front_pt(y,z); s=tf(cyl(.5,24,-12,n=6),frame(p,n))^GL[0 if y>0 else 1]; v=mesh_vf(s)[0]; return p+n*float(((v-p)@n).max()),n
YS,ZS,HB_=276.0,1903.0,345.0                                    # щётка на парковке (по фото): |Y|, середина по высоте, полудлина
def blade_frame(s):
    g,n=glass(s*YS,ZS); y=unit(np.cross(n,(0,1,0))); y=y*np.sign(y[2]); T=frame(g,n,np.cross(y,n)); Y=np.linspace(-HB_,HB_,13); q=[(inv(T)@np.r_[glass(s*YS,ZS+t)[0],1])[:3] for t in Y*y[2]]; q=A(q); c=np.polyfit(q[:,1],q[:,2],4); return T,c
# ════════ щётка: резина с двумя пружинящими лентами, 8 захватов, 4 малых, 2 средних и главное коромысло ════════
CL,TP,SP=(62.,136.,258.,335.),(98.,297.),198.
def yoke(top,w,t,dep):
    """коромысло-швеллер: верхняя линия top [(y,h)], ширина w, высота стенок dep"""
    P=list(top); lo=[(y,h-d) for (y,h),d in zip(P,dep)]; o=poly2(P+lo[::-1]); q=[(y,h-t) for y,h in P]; i=poly2(q+[(y,h-60) for y,h in P[::-1]]); X=A([[0,0,1,0],[1,0,0,0],[0,1,0,0],[0,0,0,1.]]); return tf(ext(o,w,-w/2),X)-tf(ext(i,w-2*t,-(w-2*t)/2),X)
def brush(c):
    X=A([[1,0,0,0],[0,0,-1,0],[0,1,0,0],[0,0,0,1.]])
    prof=[(.45,.12),(1.0,4.2),(3.7,5.4),(3.7,6.4),(1.3,7.2),(1.3,8.2),(4.4,8.4),(4.4,9.9),(3.0,10.1),(3.0,11.3),(4.4,11.5),(4.4,12.9),(2.2,13.2)]; r=poly2(prof+[(-x,h) for x,h in prof[::-1]])
    rub=tf(ext(r,2*HB_,-HB_),X); fl=tf(ext(rect2(2.2,1.0,0,(4.2,10.7))+rect2(2.2,1.0,0,(-4.2,10.7)),2*HB_-6,-HB_+3),X)
    cl=[]; steel=[]; pins=[]
    for y in [g*k for g in(1,-1) for k in CL]: cl.append(tf(ext(poly2([(4.55,8.7),(6.9,8.7),(6.9,17.0),(-6.9,17.0),(-6.9,8.7),(-4.55,8.7),(-4.55,9.7),(-5.6,9.7),(-5.6,13.4),(-4.6,14.6),(4.6,14.6),(5.6,13.4),(5.6,9.7),(4.55,9.7)]),12,-6),Tr(0,y,0)@X))
    for g in(1,-1):
        for k,(a,b_) in enumerate(((CL[0],CL[1]),(CL[2],CL[3]))):
            m=TP[k]; top=sorted([(g*(a-7),17.2),(g*(a+5),17.6),(g*(m-14),22),(g*(m+14),22),(g*(b_-5),17.6),(g*(b_+7),17.2)]); steel.append(yoke(top,10.4,1.2,(4,5,8.5,8.5,5,4))-tf(cyl(3.1,30,-15,n=10),frame((0,g*m,17.8),(1,0,0)))); pins.append((g*m,17.8,13.4))
        top=sorted([(g*(TP[0]-9),24.6),(g*(TP[0]+12),26),(g*(SP-18),33),(g*(SP+18),33),(g*(TP[1]-12),26),(g*(TP[1]+9),24.6)]); steel.append(diff(yoke(top,13.4,1.2,(9.5,10.5,11,11,10.5,9.5)),[tf(cyl(3.1,30,-15,n=10),frame((0,g*k,h),(1,0,0))) for k,h in((TP[0],17.8),(TP[1],17.8),(SP,28))])); pins.append((g*SP,28,17.0))
    top=[(-SP-14,34.6),(-SP+14,36.4),(-52,46),(52,46),(SP-14,36.4),(SP+14,34.6)]; mn=diff(yoke(top,16.8,1.4,(10,12,17,17,12,10)),[tf(cyl(3.1,30,-15,n=10),frame((0,g*SP,28),(1,0,0))) for g in(1,-1)])
    mn=union(mn,cyl(20,1.6,45.9,n=24),cyl(8,8,38,n=16)); pn=union([tf(union(cyl(3.0,w+.4,-w/2-.2,n=10),cyl(5.4,1,w/2,n=12),cyl(5.4,1,-w/2-1,n=12)),frame((0,y,h),(1,0,0))) for y,h,w in pins])
    f=np.poly1d(c); W=lambda s,l: s.refine_to_length(l).warp_batch(lambda V: np.column_stack([V[:,0],V[:,1],V[:,2]+f(V[:,1])]))
    stud=fast.rod(8,1.25,13).translate((0,0,46)); st=[W(x,45) for x in steel]; rub=W(rub,60); fl=[W(x,60) for x in split(fl)]; mn=diff(W(mn,45),stud); pn=[W(x,60) for x in split(pn)]
    return asm(('Резинка',diff(rub,fl),'rubber',(0,0,-60)),('Лента пружинная',fl,'steel_bright',lambda c_: (25*np.sign(c_[0]),0,-60)),('Захват',[diff(W(x,30),rub,fl,st) for x in cl],'steel_dark',(0,0,-30)),('Коромысло малое',[st[i] for i in(0,1,3,4)],'paint_black'),('Коромысло среднее',[st[i] for i in(2,5)],'paint_black',(0,0,30)),('Коромысло главное',mn,'paint_black',(0,0,60)),('Заклёпка',[diff(x,st,mn) for x in pn],'zinc',(40,0,20)),('Шпилька крепления',stud,'zinc',(0,0,100)),low=[(W(union(rub,mn),120),'paint_black')],kind='brush')
HC=47.6                                                         # низ пластины держателя щётки над стеклом
# ════════ рычаг: две тяги параллелограмма, головки, нижняя планка, пластина держателя ════════
ZH=23.2; EH=34.0                                                # высота оси шарниров над панелью и вынос шарнира от оси
def chan(L,w0,w1,h0,h1,t,x0=0.):
    """швеллер, открытый вниз, переменной ширины: верх z=0, x от x0"""
    o=lambda d,z,e=0: Manifold.hull_points(A([(x,sg*(w/2-d),zz) for x,w,h in((x0-e,w0,h0),(x0+L+e,w1,h1)) for sg in(-1,1) for zz in((-t if z else 0),-h-(1 if z else 0))])); return o(0,0)-o(t,1,1)
def rivet(x,y=0,z1=0.,z0=-6.): return union(cyl(4,z1-z0,z0,n=10),rev([(0,0),(3.6,0),(2.6,1.7),(0,2.1)],12).translate((0,0,z1)),rev([(0,-1.6),(3,-1.2),(3.4,0),(0,0)],12).translate((0,0,z0))).translate((x,y,0))
def bar(L,dr,eye):
    """тяга рычага в осях шарнира: x — к щётке, z — от стекла; eye — рамка ушка на пальце пластины (низ ушка)"""
    b=[]; ph=tf(cyl(5.2,60,-30,n=14),frame((0,0,-6),(0,1,0))); g=lambda n,q,m,ex=None: b.append((n,q,m,ex))
    if dr:
        c1=chan(.50*L+8,28,17.5,13,9,1.5,-8); c1=diff(union(c1),ph); a=.46*L; c2=chan(.40*L,14.2,12.4,7.4,6.6,1.3,a).translate((0,0,-1.55)); s0=.82*L; zt=-2.95; rv=[(a+9,-3),(.50*L-9,-3),(s0+9,-6),(s0+.04*L-7,-6)]; g('Швеллер',diff(c1,[cyl(4,30,-20,n=10).translate((x,0,0)) for x,_ in rv[:2]]),'paint_black'); g('Швеллер внутренний',diff(c2,[cyl(4,30,-20,n=10).translate((x,0,0)) for x,_ in rv]),'paint_black',(0,0,-25)); w=9.4
    else:
        c1=chan(.15*L+8,22,17,11,8,1.5,-8); c1=diff(c1,ph); s0=.105*L; zt=-1.55; rv=[(s0+10,-4.6),(.15*L-9,-4.6)]; g('Обойма',diff(c1,[cyl(4,30,-20,n=10).translate((x,0,0)) for x,_ in rv]),'paint_black'); w=11
    e=eye[:3,3]; x1=e[0]-24; st=union(box(x1-s0,w,3,at=(s0,0,zt),a='lch'),hull(box(2,w,3,at=(x1-1,0,zt),a='lch'),tf(cyl(15,3,0,n=24),eye))); hol=[cyl(4,30,-20,n=10).translate((x,0,0)) for x,_ in rv if x>s0]; g('Полоса',diff(st,hol,tf(cyl(6.3,20,-8,n=16),eye)),'paint_black',(0,0,-50))
    z=[(0 if dr and i<2 else (-1.55 if dr else 0)) for i in range(len(rv))]; g('Заклёпка',[diff(rivet(x,0,zz+.02,zl),[q[1] for q in b]) for (x,zl),zz in zip(rv,z)],'zinc',(0,0,30)); W0=28 if dr else 22
    g('Ось шарнира',tf(union(cyl(5,W0+1,-W0/2-.5,n=14),cyl(8,1.4,W0/2+.02,n=16),cyl(8,1.4,-W0/2-1.42,n=16)),frame((0,0,-6),(0,1,0))),'zinc',(0,45,0))
    if dr: sp=spring_ext(9,1.5,72,14); g('Пружина',sp.tf(frame((13,0,-10.4),(1,0,0),(0,0,1))),None,(0,0,-85)); g('Штифт пружины',tf(cyl(3,24,-12,n=10),frame((83.4,0,-10.4),(0,1,0))),'zinc',(0,45,0)); b[0]=(b[0][0],diff(b[0][1],b[-1][1]),*b[0][2:])
    return asm(*b)
def head(dr,tilt):
    """головка на валу (или на пальце планки): бобышка и язык с шарниром; x — вдоль тяги, начало на оси вращения, z=0 — плоскость панели"""
    z0,z1=(18.6,28.4) if dr else (15.2,28.0); wl=24.6 if dr else 18.6; T=Tr(EH,0,ZH)@Ry(-tilt); lug=union(hull(cyl(23 if dr else 19,z1-z0-(1.5 if dr else 3),z0+(1.0 if dr else 2)),tf(tf(cyl(9.6,wl,-wl/2,n=20),frame((0,0,-6+6-0),(0,1,0))),T)))
    s=union(cyl(24 if dr else 19,z1-z0,z0,c=1),lug); zp=T@Tr(0,0,0); s=diff(s,tf(cyl(5.2,60,-30,n=14),T@frame((0,0,0),(0,1,0))))
    if dr: s=union(s,tf(hull(box(4,5,4,at=(2,0,-2.5),a='ccc'),tf(cyl(6,5,-2.5,n=12),frame((13,0,-4.4),(0,1,0)))),T)-tf(cyl(3.2,20,-10,n=10),T@frame((13,0,-4.4),(0,1,0)))); return diff(s,rev([(0,17),(5.55,17),(5.55,18.4),(5.45,26.5),(4.8,27),(4.8,40),(0,40)],20))
    return s-cyl(8.1,60)
def arm(s,B):
    """рычаг в сборе в осях вала: B — рамка щётки в тех же осях"""
    b=[]; st_=[]; g=lambda n,q,m,T=None,ex=None: b.append((n,q if T is None else tf(q,T),m,ex)); O=[A([0,0,0.]),A([-50.*s,0,0])]; pc=[B@A([k*s,0,HC+2.6,1]) for k in(25,-25)]
    for i,(o,p) in enumerate(zip(O,pc)):
        p=p[:3]; e=p-o; e[2]=0; e=unit(e); H=frame(o,(0,0,1),e); h=o+e*EH+A([0,0,ZH]); 
        # тяга: верх швеллера выше оси шарнира на 6; ушко лежит на пластине держателя
        tgt=p+B[:3,2]*0; d=tgt-h; Lx=np.linalg.norm(d); t0=2.95+3 if i==0 else 4.55                         # низ полосы относительно верха швеллера
        tl=math.degrees(math.asin(d[2]/Lx)); q=6.0-t0; tl-=math.degrees(math.asin(q/Lx)); T=H@Tr(EH,0,ZH)@Ry(-tl)@Tr(0,0,6); E=inv(T)@frame(tgt,B[:3,2],T[:3,0]); br=bar(float(E[0,3]),i==0,E); n_='Тяга ведомая' if i else 'Рычаг ведущий'; br=br.tf(T); hd=diff(tf(head(i==0,tl),H),[q for q,m in br.bodies if m.sub=='Ось шарнира']); br=cut(br,hd); st_+=[q for q,m in br.bodies if m.sub=='Полоса']; g(n_,br,None); g(n_+' › Головка',hd,'paint_black',None,tuple(-60*H[:3,0]))
    # планка на носке трубы с пальцем второй тяги
    pl=diff(hull(cyl(27,2.6,12.4),cyl(19,2.6,12.4).translate((-50*s,0,0))),diff(cyl(15,20,5),box(30,30,30,at=(0,6.45,0),a='cll'),box(30,30,30,at=(0,-6.45,0),a='chl'))); pp_=rev([(0,12.4),(6.2,12.4),(6.2,15.1),(4.0,15.1),(4.0,28.3),(3.2,28.3),(3.2,29.4),(4,29.4),(4,31),(0,31)],20).translate((-50*s,0,0)); g('Планка вала',diff(pl,pp_),'zinc',None,(0,0,-50)); g('Палец планки',pp_,'zinc',None,(0,0,-25)); g('Шайба стопорная',tube(12,6.5,1,28.35).translate((-50*s,0,0)),'spring',None,(0,0,45))
    # пластина держателя: трапеция с двумя окнами, отбортовка, пальцы, гайка
    pg=p2([(-34,-9),(-12,-22),(35,-30),(35,30),(-12,22),(-34,9)],[5,5,3,3,5,5]); wn=[poly2([(-10,sg*11.5),(29,sg*11.5),(29,sg*24),(-8,sg*17)][::sg],2.5) for sg in(1,-1)]; M=np.eye(4) if s>0 else Rz(180)
    pp=union(ext(pg-wn[0]-wn[1]-circ2(8.4),2.4,HC),box(2,58,7,at=(34,0,HC-4.6),a='ccl')); g('Пластина держателя щётки',diff(tf(pp,B@M),st_,[tf(cyl(6.05,30,HC-10),B@M@Tr(k,0,0)) for k in(25,-25)]),'paint_black')
    for k in(25,-25): g('Палец пластины',union(cyl(6,9.4,HC-.4),cyl(9,1.6,HC-1.6),cyl(10,1.2,HC+6.2),cyl(6.0,1,HC+7.3,4)),'zinc',B@M@Tr(k,0,0),(0,0,50))
    g('Гайка щётки',hexp(13,6.5,HC+4.08,both=True)-cyl(8,30,HC),'zinc',B,(0,0,90)); g('Шайба щётки',cyl(16.5,1.6,HC+2.45)-cyl(8.2,30,HC),'zinc',B,(0,0,70)); return asm(*b,kind='arm')
# ── фасонный болт (поз. 7), гайка, шайба, прокладка, втулка ──
b7=diff(union(cyl(9.4,5,24.0+5,n=24),hexp(12,7,32.4,both=True),cyl(13.6,1.6,31.0-2.5,n=24),cyl(9.6,3,39.4,c=.8)),cyl(5.95,40,0,n=16)); b7=diff(b7,cyl(30,28.45-20,20)); B7=Part(union(b7,cyl(9.6,1,39.4)),'zinc')
N8=fast.nut(20,1.5,S=27,m=6); W9=fast.washer(di=20.5,do=33,t=1.5); G10=Part(tube(34,20.2,3,c=.5),'rubber'); S11=Part(tube(24.7,20.3,.3-(ZF+3.3),ZF+3.3,c=.6),'plastic_black')
SPR=F.P(3); W4=fast.tooth_washer(6); W5=F.P(5); BL=F.P(6); d_=0
for s,T,mir,row in SD:
    B,c=blade_frame(s); Bl=inv(T)@B; dv=drive(mir); cb=cable(1 if s>0 else -1); dv=dv+asm(('Провод с колодкой',cb,None,(-150*s,0,-120))); br=brush(c)
    with F.sub(T):
        F.add(row,dv); E=cb.info['ends']; ENDS.append(T@np.asarray(E[-1] if not isinstance(E,dict) else list(E.values())[-1]))
        F.add(13,S11,ex=(0,0,75)); F.add(12,G10,Tr(0,0,1.05),ex=(0,0,120)); F.add(11,W9,Tr(0,0,4.1),ex=(0,0,140)); F.add(10,N8,Tr(0,0,5.65),ex=(0,0,160)); up=(0,60,300)
        F.add(8,arm(s,Bl),ex=(0,0,300)); F.add(9,B7,ex=(0,0,370)); F.add(7,br,Bl,ex=tuple(A([0,0,190.])))
        L=[inv(T)@q for q in (NB[:4] if s>0 else NB[4:])]
        for i,q in enumerate(L):
            w=q@Tr(0,0,3.05); hh=0
            F.bolt_up(w,0,top=[5,(4,W4),6] if i==2 else [3,6],ex=(0,0,-12))
F.port('электродвигатель',ENDS,'четырёхконтактная колодка мотора стеклоочистителя (левый, правый), +Z навстречу разъёму жгута',n=4)
# ════════ омыватель: держатель на косынке среднего пояса у левой передней стойки, бачок с насосом ════════
HB2=port(63,'омыватель держатель болты',F.base); H1,H2=[T[:3,3] for T in HB2]; mid=(H1+H2)/2; ni=unit(HB2[0][:3,2]+HB2[1][:3,2]); TH=frame(mid,ni,HB2[0][:3,0]*np.sign(HB2[0][0,0])); hs=[(inv(TH)@np.r_[h,1])[:3] for h in(H1,H2)]     # +X вперёд, +Y вверх, +Z в салон
def holder():
    """держатель: профиль с утопленной средней полосой, на которой два отверстия, крылья, язычок-защёлка сверху"""
    cs=strip2([(-32,9.2),(-12.5,9.2),(-12.5,.75),(12.5,.75),(12.5,9.2),(32,9.2)],1.5,1.6); s=tf(ext(cs,108,-60),A([[1,0,0,0],[0,0,1,0],[0,1,0,0],[0,0,0,1.]])@np.diag([1,1,1,1.]))
    m=p2([(-33,-47.5),(33,-47.5),(33,-24),(30,-24),(30,28),(14,32.5),(10,60),(-10,60),(-14,32.5),(-30,28),(-30,-24),(-33,-24)],[2,2,1,1,4,2,2,2,2,4,1,1]); s=s^ext(m,30,-2); s=diff(s,[cyl(6.8,20,-5).translate((h[0],h[1],0)) for h in hs],[cyl(6.5,20,3).translate((x,-32,0)) for x in(-22.5,22.5)])
    tp=tf(ext(strip2([(0,47.9),(0,53.0),(4,57.5),(20,58.5),(23,57.2)],1.5,1.8),20,-10),A([[0,0,1,0],[0,1,0,0],[1,0,0,.75],[0,0,0,1.]])); s=union(s^box(200,107.9,60,at=(0,-60,-5),a='cll'),tp)
    return Part(s.translate((0,0,.15)),'zinc')
HT,HD,HWX,OX=150.0,88.0,140.0,20.0; Y0T=-92.0      # глубина 88: между отбортовкой пояса 63.019 и боковиной 65.006
def washer_tank():
    """бачок ≈2 л: полый, со скруглёнными рёбрами, T-образный паз под держатель, ниша с выступом, горловина с крышкой, втулка и насос"""
    b=[]; z0=.9; o=rbox3(HWX,HT,HD,9,at=(OX,Y0T+HT/2,z0+HD/2),a='ccc'); inn=rbox3(HWX-5,HT-5,HD-5,7,at=(OX,Y0T+HT/2,z0+HD/2),a='ccc')
    x0=OX-HWX/2; cf=lambda e: on('xz',ext(poly2([(x0-40,z0-40),(x0+13+e*1.3,z0-40),(x0+13+e*1.3,z0),(x0,z0+24+e*2),(x0-40,z0+24+e*2)]),600)).translate((0,300,0)); o=o-cf(0); inn=inn-cf(2.5)      # скошенное ребро у облицовки стойки 70.030
    top=33.0; slot=union(box(68,400,5.2,at=(0,top,7.6),a='chl'),box(29,400,30,at=(0,Y0T-50,-10.8+.1),a='cll')^box(300,600,23.8,at=(0,0,-11),a='ccl'),hull(box(29,1,14,at=(0,top,-1),a='ccl'),box(46,1,14,at=(0,Y0T+HT+1,-1),a='ccl')),box(52,40,14,at=(0,Y0T-1,-1),a='cll')); wall=union(box(73,400,2.5,at=(0,top+2.5,12.8),a='chl'),*[box(2.5,400,16,at=(g*35.3,top+2.5,0),a='chl') for g in(1,-1)],box(73,2.5,16,at=(0,top,0),a='cll'),box(34,400,2.5,at=(0,Y0T-50,12.8),a='cll'),*[box(2.5,400,16,at=(g*15.7,top,0),a='cll') for g in(1,-1)],hull(box(34,1,15.3,at=(0,top,0),a='ccl'),box(51,1,15.3,at=(0,Y0T+HT,0),a='ccl')))
    boss=union(rbox(30,26,12.5,3,at=(0,Y0T+16,z0),a='ccl'),cyl(9,2,z0-.0,n=6).translate((0,Y0T+16,-0))) ; sh=diff(union(o-inn,wall^o),slot); sh=union(sh,boss^o); Tn=Tr(OX+10,Y0T+HT-.5,62)@Rx(-90)                    # рамка горловины: +Z вверх
    sh=diff(sh,tf(cyl(35,20,-12),Tn),tf(ext(strip2([(0,45),(0,53.0),(4,57.5),(20,58.5),(23.2,57.1)],1.9,1.8)+poly2([(-2,52),(3,57.6),(20.3,58.6),(23.4,57.2),(24,62),(-2,62)]),21,-10.5),A([[0,0,1,0],[0,1,0,0],[1,0,0,.9],[0,0,0,1.]])));      # гнездо на верхнем ребре под язычок держателя
    sh=union(sh,tf(tube(39,34.6,8,-2.0),Tn)); lv=label3('ОМЫВАТЕЛЬ',9,.5,Tr(OX,Y0T+70,z0+HD-.05)); b.append(('Бачок',Part([(sh,'plastic_white'),(lv,'plastic_white')]),None))
    kn=ext(CrossSection([[(23+(1.1 if k%2 else 0))*A([math.cos(t),math.sin(t)]) for k,t in enumerate(np.linspace(0,2*pi,73)[:-1])]]),11,1.0); cap=diff(union(kn,cyl(44,1.6,11.9,40)),cyl(39.4,8,.5),cyl(15,40)); b.append(('Крышка',tf(cap,Tn),'plastic_black',(0,35,0)))
    b.append(('Втулка насоса',tf(rev([(4.1,7.5),(7.4,7.5),(7.4,13.7),(10.5,13.9),(10.5,16.6),(4.1,16.6)],24),Tn),'rubber',(0,65,0))); pz=16.8
    pump=union(rev([(0,pz),(6,pz),(17,pz+5),(17,pz+8),(16.4,pz+8.3),(16.4,pz+37),(17,pz+37.3),(17,pz+41),(14,pz+43),(0,pz+43)],36),tf(union(cyl(6,15,0,n=14),cyl(4.4,24,0,n=14),*[cyl(4.4,2.2,15.6+2.8*i,4.8,n=14) for i in(0,1,2)]),frame((0,0,pz+6.5),(1,0,0))),box(20,9,8,at=(0,0,pz+42.8),a='ccl')); pump=diff(pump,box(17.6,6.8,8,at=(0,0,pz+44.4),a='ccl'),cyl(5,40,-50),tf(cyl(3,20,8),frame((0,0,pz+6.5),(1,0,0))))
    b.append(('Насос',tf(pump,Tn),'plastic_black',(0,110,0))); b.append(('Трубка заборная',tf(diff(cyl(8,64+pz-18,-46,n=16),cyl(5,90,-50)),Tn),'plastic_black',(0,85,0))); b.append(('Клемма',[tf(box(6.3,.8,6,at=(x,0,pz+44.4),a='ccl'),Tn) for x in(-4.6,4.6)],'brass',(0,140,0))); b.append(('Фильтр',tf(union(tube(12,8.05,6,-50),cyl(12,1,-51)),Tn),'plastic_blue',(0,60,0)))
    return asm(*b,kind='tank'),Tn,Tn@frame((24,0,pz+6.5),(1,0,0),(0,1,0)),Tn@Tr(0,0,pz+50)
TK,Tn,TO,TPL=washer_tank(); HO=holder()
with F.sub(TH):
    F.add(18,HO,ex=(0,0,60)); F.add(15,TK,ex=(0,-60,330)); at=[Tr(h[0],h[1],1.72) for h in hs]
    F.bolt_up(at,0,top=[17,16],ex=(0,0,80)); F.port('омыватель',TPL,'двухконтактный разъём насоса омывателя, +Z вверх',n=2)
    OUT=F.base@F._T[-1]@TO
# ════════ жиклёры и трубопроводы ════════
def nozzle():
    s=union(rev([(0,.35),(8,.35),(8,1.6),(7,3.6),(4.5,5.6),(0,6.6)],24),cyl(10.7,3.2,-2.8,n=20),cyl(7,9,-11.5,n=16),cyl(4.4,11,-22,n=14),*[cyl(4.6,2.0,-21.6+3.2*i,4.4,n=14) for i in(0,1,2)],hull(cyl(7,1,-10),*[box(3,1,.6,at=(g*5.4,0,-3.4),a='ccl') for g in(1,-1)])); s=diff(s,cyl(2.6,30,-27,n=10)); T=Tr(0,1.2,4.6)@Rx(-62); return asm(('Корпус',diff(s,tf(cyl(5.4,12,-1.8),T),tf(ball(5.3,(0,0,.6)),T)),'plastic_black'),('Шарик',tf(ball(5.2,(0,0,.6))-cyl(1.4,6,.2),T),'brass',(0,0,25)))
NZ=nozzle(); F.add(19,NZ,[t@np.eye(4) for t in JT],ex=[(-140.+30*t[0,2],0.,290.) for t in JT])
sp=lambda y,z,o: front_pt(y,z,o)[0]
ZR,OR,ZM=1434.0,16.0,1479.5; YT_=665.0                      # уровни трубок: под втулками валов; за полкой подоконного пояса (между швами петель и усилителем); место тройника
def hoses():
    """левая и правая ветви от жиклёров к тройнику по каналу за наружной панелью, спуск к насосу"""
    J=[(t@A([0,0,-11.6,1]))[:3] for t in JT]; J2=[(t@A([0,0,-18.6,1]))[:3] for t in JT]; P=[]
    tee=sp(YT_,ZR,OR); d=unit(sp(YT_+10,ZR,OR)-sp(YT_-10,ZR,OR)); n=front_pt(YT_,ZR)[1]; dn=unit(np.cross(d,n)); dn=dn*(-np.sign(dn[2])); a0=tee+d*8; a1=tee-d*8; a2=tee+dn*8
    L=[J[0],J2[0],sp(860,1440,OR+3),sp(842,ZR,OR+2)]+[sp(y,ZR,OR) for y in(800,748,700)]+[a0]
    R=[a1,sp(646,ZR+3,OR),sp(620,ZM-3,OR-1),sp(596,ZM,OR-1),sp(530,ZM,OR-1)]+[sp(y,ZM,OR-1) for y in np.linspace(440,-440,9)]+[sp(-530,ZM,OR-1),sp(-596,ZM,OR-1),sp(-620,ZM-3,OR-1),sp(-650,ZR+3,OR)]+[sp(-y,ZR,OR) for y in(700,748,800)]+[sp(-842,ZR,OR+2),sp(-860,1440,OR+3),J2[1],J[1]]
    o=OUT[:3,3]; ox=OUT[:3,2]; S=[a2,sp(YT_+3,1382,OR+3)]+[sp(y,1379,OR+3) for y in(720,820,915)]+[A([1012.,1042.,1394.]),A([977.,1077.,1401.]),o+ox*48,o+ox*-9]      # мимо низа пояса 63.018 и вокруг переднего края боковины 65.006 (Y=1062, X≤975)
    cu=lambda Q,r: pipe(round_path(Q,r),6.6,4.75,r=0,n=12)
    b=[('Трубка левая',cu(L,11),'hose',(0,60,0)),('Трубка правая',cu(R,16),'hose',(0,-60,0)),('Трубка к насосу',cu(S,42),'hose',(0,0,-60))]; tb=lambda v,l: union(tf(cyl(6.6,7,0,n=14),frame(tee,v)),tf(cyl(4.3,l,0,n=12),frame(tee,v)),tf(cyl(4.3,2,12,4.8,n=12),frame(tee,v))); t=diff(union(ball(7,tuple(tee)),*[tb(v,15) for v in(d,-d,dn)]),*[tf(cyl(2.4,30,0,n=8),frame(tee,v)) for v in(d,-d,dn)]); b.append(('Тройник',t,'plastic_white')); return asm(*b)
F.add(14,hoses(),ex=(-140,0,190))
F.view=[dict(dir='-32,20',ex=1.0,only='1,3,4,5,6,7,8,9,10,11,12,13',zoom='62.001*3.3',crop=(0,.0,.75,1)),dict(dir='-32,20',ex=1.0,only='14,15,16,17,18,19',crop=(.25,0,1,.6))]
F.notes+=['Рис. 62: размеры бачка омывателя 140×150×88 приняты по месту: между отбортовкой среднего пояса 63.019 и боковиной щитка 65.006','Рис. 62: длина щётки 690, её место (|Y| 276, середина Z=1903) и рычаг ≈650 между осями — по фотографии передка; парковка у средней стойки (рычаг наклонён к середине, как на чертеже)',
 'Рис. 62: место бачка омывателя каталогом не указано — принято на косынке среднего пояса у левой передней стойки (порт рис. 63 «омыватель держатель болты», гайки М6 приварены к косынке); паз под держатель смещён к задней стенке бачка, чтобы обойти облицовку стыка 70.030',
 'Рис. 62: шайбы: на 6 болтах — пружинные 6Т, на 2 — плоская 252004 и стопорная зубчатая 252263 (по 1 на сторону)','Рис. 62: гайка вала СЛ 45-005 — М20×1,5, болт фасонный СЛ 101 — с внутренней резьбой М6 на конец вала']
F.save()
