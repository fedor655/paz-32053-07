"""Рис. 88 — шторка противосолнечная перед водителем: барабан с пружиной на оси, храповик с собачкой, полотно на барабане, направляющие с упорами, распорная тяга с наконечниками."""
import sys,os; sys.path.insert(0,os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from registry import *; from rot import *; from layout import *
F=Fig(88); A=np.array; BP=port(63,'шторка болты',F.base)         # гайки М5: 0,1 — правый кронштейн (низ, верх), 2,3 — левый; +Z в салон
mR,mL=(BP[0][:3,3]+BP[1][:3,3])/2,(BP[2][:3,3]+BP[3][:3,3])/2; ex_=unit(mR-mL); ey=(BP[1][:3,3]-BP[0][:3,3])+(BP[3][:3,3]-BP[2][:3,3]); ey=unit(ey-ex_*(ex_@ey)); S=frame((mR+mL)/2,np.cross(ex_,ey),ex_); XB=float(np.linalg.norm(mR-mL)/2)
# оси шторки S: +X вправо (от борта к середине), +Y вверх вдоль панели, +Z в салон; z=0 — плоскость крепления; ось барабана z=D0
D0=34.0; XA=XB-15.0; YH=-238.0; GX,YG=361.0,-300.0; T_=.6; R1=17.1; TURN=3; R2=R1+.85*TURN; GZ=D0-R2-T_/2; TH_=6.6
Ax=lambda x,y=0.,z=D0: frame((x,y,z),(1,0,0),(0,1,0))            # вдоль оси барабана: местная Z — вправо, X — вверх, Y — в салон
exx=lambda cs,x0,L,y=0.,z=0.: tf(ext(cs,L),Ax(x0,y,z))           # эскиз (y,z), выдавленный по X
q_=[(inv(S)@q) for q in BP]
# ── кронштейны: лапа на панели с двумя отверстиями, щека с кольцевым буртом, гнездо направляющей ──
PN=[tf(m,inv(S)) for _,_,m in placed(63,[11],F.base)]             # полка панели чуть изогнута по обводу: лапы прижаты к ней по месту
def bracket(sg):
    """sg=−1 левый (с уступом собачки), +1 правый (с пальцем)"""
    x0=sg*XA; o=2.6; qq=q_[2:] if sg<0 else q_[:2]; n=(qq[0][:3,2]+qq[1][:3,2])/2; TF=frame((sg*XB,0,.85),n,(1,0,0)); zf=.85-(n[0]/n[2])*(x0-sg*XB)+o; fl=tf(ext(CrossSection.batch_hull([circ2(15,(sg*1.0,7.46)),circ2(15,(sg*1.0,-7.46))])+rect2(20,28,3,(-sg*9,0)),o),TF)
    ar=CrossSection.batch_hull([rect2(28,2,.5,(0,zf-.9)),circ2(38,(0,D0))]); a=exx(ar,min(x0,x0-sg*o),o); rim=tf(tube(38,33,2.0),Ax(min(x0-sg*o,x0-sg*(o+2.0)))); rim=diff(rim,box(900,60,40,at=(0,0,D0+5.5),a='ccl'),tf(cyl(11,900,-450),Ax(0,*SPA))) if sg<0 else rim; web=hull(box(o,28,3,at=(x0-sg*o/2,0,zf-1.6),a='ccl'),box(6,26,.4,at=(x0+sg*2,0,zf-.4),a='ccl'))
    tab=union(hull(exx(circ2(11,(-19,GZ)),min(x0-sg*o,x0-sg*(o+11)),11),exx(circ2(11,(-13,GZ)),min(x0-sg*o,x0-sg*(o+11)),11)),exx(CrossSection.batch_hull([circ2(11,(-19,GZ)),circ2(20,(-8,GZ+4))]),min(x0,x0-sg*o),o)); s=union(fl,a,rim,web,tab)
    if sg<0: s=union(s,exx(CrossSection.batch_hull([circ2(10,PV),circ2(26,(2,D0+4))]),x0,o))                       # уступ оси собачки, штырёк пружины
    s=diff(s,PN,[tf(cyl(5.4,40,-20),q) for q in qq],tf(cyl(4.3,11,0),frame((sg*GX,-13.4,GZ),(0,-1,0)))) 
    if sg<0: s=diff(s,tf(cyl(6.05,30,-15)-box(20,20,40,at=(2.3,0,0),a='lcc')-box(20,20,40,at=(-2.3,0,0),a='hcc'),Ax(x0)),tf(cyl(2.5,20,-10,n=12),Ax(x0,*PV))); pn=tf(cyl(3,8,-1),Ax(x0+o,*SPA)); return asm(('Кронштейн',diff(s,pn),'zinc_white'),('Штырёк пружины',pn,'zinc',(0,0,25)))
    pn=tf(rev([(0,-20.5),(1.9,-20.5),(2.5,-19.8),(2.5,0),(0,0)],20),Ax(x0-o+.5)); bt=tf(tube(11,5.02,3),Ax(x0-o-3.02)); s=union(s,exx((ar-ar.offset(-1.8))-rect2(60,30,0,(0,-6)),x0-.3,7.3)-tf(cyl(12,40,-30),frame((sg*GX,-13.4,GZ),(0,-1,0)))); return asm(('Кронштейн',diff(s,pn),'zinc_white'),('Палец',pn,'steel_bright',(-45,0,0)),('Втулка',bt,'zinc',(-20,0,0)))
PV=(9.5,D0+17.0); SPA=(-15.6,D0-9.0)                             # ось собачки и зацеп пружины (y,z)
F.add(10,bracket(-1),S,ex=tuple(ex_*-150+ey*45)); F.add(23,bracket(1),S,ex=tuple(ex_*95))
B5=F.P(9); inv_=S[:3,2]
F.add(9,B5,[q@Tr(0,0,3.5) for q in BP],ex=[tuple(ex_*95-ey*30+inv_*70)]*2+[tuple(ex_*-150-ey*0+inv_*75)]*2)
# ── барабан: труба Ø30 с внутренним фальцем; левая заглушка с храповиком; правая заглушка ──
seam=lambda e: exx(rect2(3.0+2*e,3.6+e,0,(0,D0-13.2+(1.8+e/2)-.6)),-400,800); XD=349.5
drum=union(exx(circ2(30,(0,D0))-circ2(28,(0,D0)),-XD,2*XD),exx(rect2(3,3.2,.4,(0,D0-12.6)),-XD,2*XD)); F.add(16,Part(drum,'zinc'),S,ex=tuple(ey*140))
nt=exx(rect2(3.8,6,0,(0,D0-13.6)),-XD,2*XD)                      # паз заглушек под фальц
X9=-XD-.05                                                       # торец левой заглушки у края барабана
def plug9():
    b=rev([(3.15,-1.8),(5.6,-1.8),(5.6,4),(8,4),(8,-1.8),(14.0,-1.8),(16.0,-1.2),(16.0,-.05),(13.95,-.05),(13.95,13),(12.2,13),(12.2,3),(9.5,3),(9.5,13.5),(7.4,14.5),(7.4,30),(6.6,31),(3.15,31)],40); rb=[tf(box(4,1.6,9.5,at=(10.9,0,2.9),a='ccl'),Rz(a)) for a in(0,72,144,216,288)]
    s=diff(union(b,rb),rev([(5.6,-3),(8,-3),(8,11.6),(5.6,11.6)],24),tf(box(3,2.2,9,at=(6.6,0,24),a='ccl'),I())); return union(diff(tf(s,Ax(X9)),nt),)
def ratchet8():
    """храповик: 8 косых зубьев, буртик и хвостовик-втулка с лысками, входит в гнездо заглушки"""
    r=ratchet(18,8,6,h=2.6,bore=6.4).bodies[0][0]; t=tube(15.9,11.3,12.5,6); return tf(union(r,t),Ax(X9-7.75))
R8=ratchet8(); F.add(14,Part(plug9(),'plastic_grey'),S,ex=tuple(ex_*-45)); F.add(13,Part(R8,'steel_bright'),S,ex=tuple(ex_*-70))
P17=tf(rev([(2.6,-1.6),(9,-1.6),(16.0,-1.2),(16.0,-.05),(13.95,-.05),(13.95,13),(12.4,13),(12.4,2.2),(6.0,2.2),(6.0,14),(2.6,14)],40),Ax(XD+.05)@Rx(180)); P17=diff(union(P17,[tf(box(6.6,1.4,8,at=(9.2,0,2),a='ccl'),Ax(XD+.05)@Rx(180)@Rz(a)) for a in(36,108,180,252,324)]),nt); F.add(22,Part(P17,'plastic_grey'),S,ex=tuple(ex_*45))
# ── ось с держателем пружины, пружина, «пыж» с шайбами и шплинтом ──
XH=-12.0; HD=15.4                                               # держатель пружины на оси
def axle():
    x0=-XA-.6; r=tf(cyl(6,XH-x0,0,n=20),Ax(x0)); r=diff(r,exx(rect2(20,20,0,(12.25,D0)),x0-1,3.8),exx(rect2(20,20,0,(-12.25,D0)),x0-1,3.8)); h=rev([(0,0),(5,0),(HD/2,1.5),(HD/2,14),(9.4,14.5),(9.4,18),(HD/2-2,20),(0,20)],32); h=diff(union(h,knurl(HD+.5,9,'cross',bore=HD-1).bodies[0][0].translate((0,0,3))),tf(cyl(2.3,40,-20,n=12),frame((0,0,20+1.05+12+1.05+2.2),(1,0,0)))); h=tf(h,Ax(XH)); r=union(r,tf(cyl(5,42+20,-.01,n=20),Ax(XH-.01))); r=diff(r,tf(cyl(2.3,40,-20,n=12),Ax(XH)@frame((0,0,20+1.05+12+1.05+2.2),(1,0,0)))); return asm(('Ось',r,'steel_bright'),('Держатель пружины',diff(h,r),'zinc',(45,0,0)))
F.add(18,axle(),S,ex=tuple(ex_*70)); XW=XH+20.05
def spring10():
    """длинная пружина кручения Ø19,6 из проволоки 2: левый усик — в пазу хвостовика заглушки, правый — за буртик держателя"""
    a,b=X9+17.5,XH+13.5; n=66; r=8.8; P=[(r*math.cos(t),r*math.sin(t),z) for t,z in zip(np.linspace(0,2*pi*n,n*14+1),np.linspace(a,b,n*14+1))]; 
    T=Ax(0); w=pipe(A(P),2,0,r=0,n=6); hk=[pipe([(r,0,a+.2),(6.4,.2,a+4),(5.4,0,a+8.5)],1.8,0,r=1.5,n=6)]; return tf(union([w]+hk),T)
F.add(15,Part(spring10(),'spring'),S,ex=tuple(ex_*70-ey*55)); W5=F.P(19); F.add(19,W5,[S@Ax(XW),S@Ax(XW+1.02+12.04)],ex=[tuple(ex_*95),tuple(ex_*145)])
pz=diff(rev([(2.6,0),(12.6,0),(13.8,1.2),(13.8,10.8),(12.6,12),(2.6,12)],36),box(10,3.8,40,at=(-13.6,0,0),a='ccc')); pz=tf(diff(rev([(2.6,0),(12.6,0),(13.8,1.2),(13.8,10.8),(12.6,12),(2.6,12)],36)),Ax(XW+1.03)); F.add(20,Part(diff(pz,exx(rect2(3.8,6,0,(0,D0-13.6)),-XD,2*XD)),'plywood'),S,ex=tuple(ex_*120)); F.add(21,fast.cotter(1.8,14,hole_l=5),S@frame((XH+20+1.05+12+1.05+2.2,2.6,D0),(1,0,0),(0,-1,0)),ex=tuple(ex_*165))
# ── собачка с винтом и пружиной, шнур ──
PC=lambda a,r: (r*math.cos(math.radians(a)),D0+r*math.sin(math.radians(a)))
TO=(-13.5,D0+21.0)                                               # отверстие под шнур на хвосте собачки
xp=-XA+2.75
def pawl3():
    """дугообразный рычажок: ось сверху, зуб к храповику, хвост вниз с отверстием под шнур"""
    P=[PV,(4.5,D0+18.2),(-2,D0+18.6),(-8,D0+18.8),TO]; b=strip2(P,6.0)+circ2(8.6,PV)+circ2(8,TO)+poly2([(6.0,D0+18),(-3.5,D0+18),(-1.2,D0+8.2),(.6,D0+7.4)]); s=exx(b-circ2(3.2,PV)-circ2(3.2,TO)-circ2(1.8,(-7.5,D0+17.6),10),xp,2.4); return s
F.add(8,Part(pawl3(),'zinc'),S,ex=tuple(ex_*-185-ey*65)); F.add(12,F.P(12),S@Ax(xp+2.45,*PV),ex=tuple(ex_*-92-ey*5)); hp=A([xp+2.05,-7.5,D0+17.6]); ha=A([xp+2.05,SPA[0],SPA[1]]); T6,L6=along(ha,hp,x=(1,0,0)); F.add(11,spring_ext(4.0,.7,L6,14,hook='loop').tf(T6),S,ex=tuple(ex_*-112+ey*12))
def cord():
    """шнур: узел-петля на хвосте собачки, нить и наконечник-«груша»"""
    y0,z0=TO; x=xp+1.2; lp=tf(torus(6.4,2.0,0,n=20,m=8),frame((x,y0-2.6,z0),(0,0,1))); kn=ball(5.0).translate((x,y0-6.6,z0)); ln=tf(cyl(2.2,232,0,n=10),frame((x,y0-6,z0),(0,-1,0))); tip=tf(rev([(1.2,0),(3.6,0),(4.2,3),(6.6,11),(7.4,18),(6.6,24),(4.5,26),(0,26)],24),frame((x,y0-236,z0),(0,-1,0))); cd=union(lp,kn,ln); return asm(('Шнур',cd,'rubber_grey'),('Наконечник',diff(tip,cd),'plastic_black',(0,-60,0)))
F.add(7,cord(),S,ex=tuple(ex_*-235-ey*95))
# ── полотно: виток под скобами, намотка, спуск со стороны стекла, карман с держателем, планка с ручкой ──
W2=345.0
def sheet_path():
    P=[]; a0=200.0
    for t in np.linspace(0,330,44): P.append((15.38,a0+t))                       # виток под скобами
    for t in np.linspace(330,390,9)[1:]: P.append((15.38+(R1-15.38)*(t-330)/60,a0+t))
    for t in np.linspace(390,360*(TURN+1)+20,40*TURN)[1:]: P.append((R1+(R2-R1)*(t-390)/(360*(TURN+1)+20-390),a0+t))
    q=[(r*math.sin(math.radians(a)),D0+r*math.cos(math.radians(a))) for r,a in P]; return q
def curtain():
    q=sheet_path()
    # докрутить до точки касания со стороны стекла (z=D0−R2, y=0) и опустить
    k=min(range(len(q)-30,len(q)),key=lambda i: abs(q[i][0])+abs(q[i][1]-(D0-R2))); q=q[:k]+[(0,D0-R2),(-6,D0-R2)]; zc=D0-R2; yt=YH+TH_+7
    c=[(yt,zc)]+[(YH+TH_*math.cos(a),zc+TH_*math.sin(a)) for a in np.radians(np.linspace(8,352,30))]; p=strip2(q+c,T_); return exx(p,-W2,2*W2)
cu=curtain()
bar_=exx(rect2(13,2.2,.8,(YH+TH_+9.5,D0-R2+1.45)),-W2+2,2*W2-4); bz=exx(rect2(13,1.0,.3,(YH+TH_+9.5,D0-R2-.85)),-W2+2,2*W2-4); rv=[tf(union(cyl(3,4.4,-1.6,n=10),rev([(0,2.6),(3,2.6),(2.2,3.9),(0,4.2)],12)),frame((x,YH+TH_+9.5,D0-R2),(0,0,1))) for x in(-330,-220,-110,110,220,330)]
yh=YH+TH_+9.5; hd=pipe(np.vstack([[(-31,yh,D0-R2+3.2)],[(-31*math.cos(t),yh+30*math.sin(t),D0-R2+8+15*math.sin(t)) for t in np.linspace(0,pi,21)],[(31,yh,D0-R2+3.2)]]),3.2,0,r=0,n=10)      # ручка-дужка
hs_=[tf(cyl(8,1.8,2.5,n=16),frame((x,YH+TH_+9.5,D0-R2),(0,0,1))) for x in(-31,31)]
rv_=union(rv); hd=union([hd]+hs_); hd=diff(hd,bar_); F.add(28,asm(('Полотно',diff(cu,rv_,bar_,bz),'fabric'),('Планка наружная',diff(bar_,rv_),'steel_dark',(0,0,30)),('Планка внутренняя',diff(bz,rv_),'steel_bright',(0,0,-30)),('Заклёпка',[diff(x,[]) for x in rv],'zinc',(0,0,70)),('Ручка',hd,'plastic_black',(0,0,100))),S,ex=tuple(ey*-175))
def clip12():
    a=np.linspace(-124,118,34); R=16.25; P=[(R*math.sin(math.radians(t)),R*math.cos(math.radians(t))) for t in a]; e=P[-1]; d=unit(A([P[-1][0]-P[-2][0],P[-1][1]-P[-2][1],0]))[:2]; return exx(strip2(P,.9),-6,12)     # местные (y,z) от оси
C12=Part(clip12(),'spring'); rt=0.0; F.add(17,C12,[S@Tr(x,0,D0) for x in(-290.,-145.,0.,145.,290.)],ex=tuple(ey*62))
# ── распорка: трубка-держатель, наконечники с кольцами на направляющих, тяга и пружина внутри ──
ZH=D0-R2; F.add(29,Part(tf(tube(11.6,9.4,2*337,-337,n=24),Ax(0,YH,ZH)),'alu'),S,ex=tuple(ey*-215))
def tip26():
    """наконечник: кольцо на направляющей (ось местная Y), стержень Ø9,2 с проточкой, ушко внутрь трубки; +X — внутрь"""
    r=tf(rev([(0,6),(3.6,6),(3.6,14),(4.6,14.5),(4.6,38),(3.4,39),(3.4,42),(0,42)],24),frame((0,0,0),(1,0,0))); ey_=tf(diff(union(cyl(13.5,8,-4,n=28)),cyl(5.6,20,-10,n=20)),frame((0,0,0),(0,1,0))); eye=diff(union(box(7,6,2.4,at=(44.5,0,0),a='ccc'),cyl(6,2.4,-1.2,n=14).translate((48,0,0))),cyl(2.6,10,-5,n=12).translate((48,0,0))); return Part(union(diff(r,tf(cyl(5.6,20,-10,n=20),frame((0,0,0),(0,1,0)))),ey_,eye),'plastic_black')
T26=tip26(); TL=S@Tr(-GX,YH,ZH); TR_=S@Tr(GX,YH,ZH)@Ry(180); F.add(31,T26,[TL,TR_],ex=[tuple(ex_*-95-ey*190),tuple(ex_*110-ey*250)]); xl,xr=-GX+48,GX-48
SP=spring_ext(7.0,1.1,100,36,hook='loop'); F.add(30,SP,S@frame((xl,YH,ZH),(1,0,0),(0,1,0))@Rz(0),ex=tuple(ey*-205-ex_*25)); xs=xl+100
rod=union(tf(cyl(2.2,xr-xs-8,4,n=10),Ax(xs,YH,ZH)),[tf(torus(5.4,1.8,0,n=18,m=8),frame((x,YH,ZH),v)) for x,v in((xs+1.9,(0,1,0)),(xr-1.9,(0,0,1)))]); F.add(27,Part(rod,'steel_bright'),S,ex=tuple(ey*-265))
# ── направляющие и упоры ──
M_=lambda p: (S@np.r_[A(p,float),1])[:3]; m_=lambda p: (inv(S)@np.r_[A(p,float),1])[:3]; up=A([0,0,1.])
gL,gR=A([-GX,YG,GZ]),A([GX,YG,GZ]); top=lambda s: [(s*GX,-13.6,GZ),(s*GX,-24,GZ)]
thr=lambda s: tf(fast.rod(5,.8,10.5),frame((s*GX,-24.4,GZ),(0,1,0)))
z_l=float(M_(gL)[2])-26; STL,STR=port(63,'шторка упоры',F.base); _w=[tf(m,inv(STL))^box(24,52,40,(0,0,0),'ccc') for _,_,m in placed(70,[29],F.base)] if ports(70) else []; DL=max([b.bounding_box()[5] for b in _w if not b.is_empty()]+[0.])+.1; STL=STL@Tr(0,0,DL); print('облицовка стойки под левым упором, мм',round(DL,1)); SH_=port(63,'шторка упоры винты',F.base); Q,nQ=STL[:3,3],-STL[:3,2]; E1=Q-nQ*13.0+up*9; E2=E1+up*30                             # левый упор — на боковой панели за стеклом, у передней стойки
gl=pipe([M_((-GX,-24.2,GZ)),M_(gL),E2,E1-up*6],4.9,0,r=11,n=12); F.add(6,Part(union(tf(gl,inv(S)),thr(-1)),'zinc'),S,ex=tuple(ex_*-60-ey*105))
yR=6.0; Qr,nR=STR[:3,3],-STR[:3,2]; qr=m_(Qr); G2=A([qr[0]-6,YG,qr[2]+7.6]); gu=unit(G2-gR); F.add(24,Part(union(pipe([(GX,-24.2,GZ),gR,G2],4.9,0,r=11,n=12),thr(1)),'zinc'),S,ex=tuple(ex_*100-ey*120))
def stop28():
    """левый упор: корпус с вертикальным гнездом, пластина с двумя ушками"""
    T=STL@Tr(0,0,.45); s=union(tf(ext(CrossSection.batch_hull([circ2(13,(0,18)),circ2(13,(0,-18)),rect2(17,24)]),3.2),T),hull(tf(ext(rect2(17,22,2),1,2),T),tf(cyl(13,22,-11,n=24),frame(Q-nQ*13,up)))); return diff(s,tf(cyl(5.1,40,-2),frame(E1-up*6.1,up)),[tf(cyl(4.4,30,-10,n=14),T@Tr(0,y,0)) for y in(18,-18)]),[T@Tr(0,y,3.25) for y in(18,-18)]
s28,h28=stop28(); mx=(S[:3,:3]@A([1,0,0])); F.add(33,Part(tf(s28,inv(S)),'plastic_black'),S,ex=tuple(ex_*-150-ey*150)); F.add(32,F.P(32),h28,ex=tuple(ex_*-150-ey*150-nQ*48))
def stop20():
    """правый упор: скруглённый корпус с горизонтальным гнездом, пластина с двумя ушками на средней стойке"""
    T=STR@Tr(0,0,.3); s=union(tf(ext(CrossSection.batch_hull([circ2(12,(6.5,12)),circ2(12,(6.5,-12)),rect2(12,30,3,(4,0))]),3.4),T)); body=hull(tf(ext(slot2(30,17,0,(-1,0)),1,2.0),T),tf(tf(cyl(13,24,-9,n=24),frame(G2,gu)),S)); s=union(s,body); h=[T@Tr(6.5,y,0) for y in(12.5,-12.5)]
    return diff(s,tf(tf(cyl(5.1,40,-39.9),frame(G2,gu)),S),[tf(cyl(4.4,30,-10,n=14),t) for t in h],[tf(cyl(9,30,3.4,n=18),t) for t in h]),[t@Tr(0,0,3.45) for t in h]
s20,h20=stop20(); F.add(25,Part(tf(s20,inv(S)),'plastic_black'),S,ex=tuple(ex_*165-ey*135)); F.add(26,F.P(26),h20,ex=tuple(ex_*165-ey*135-nR*45))
F.skip(1,'ASM',of=[6,7,8,9,10,11,12,13,14,15,16,17,18,22,23,24,25,28,29,33]); F.skip(2,'ASM',of=[10,18,20]); F.skip(3,'ASM',of=[18,15,19,20,21]); F.skip(4,'ASM',of=[10,8,11,12]); F.skip(5,'ASM',of=[13,14])
F.view=dict(dir='-135,30',ex=1.0)
F.notes+=['Рис. 88: полотно синее — по фотографиям кабины','Рис. 88: кронштейны повёрнуты лапой к вертикальной полке верхней панели (гайки М5 рис. 63): на чертеже отверстия лапы вдоль стенки','Рис. 88: полотно показано опущенным на ≈240 мм; размеры барабана Ø30×699, оси ≈410 и пружины ≈330 — по пропорциям чертежа','Рис. 88: упоры направляющих крепятся винтами-саморезами: правый — к средней стойке, левый — к боковой панели у передней стойки; отверстия Ø3,7 — порт рис. 63 «шторка упоры винты»']
F.save()
