"""Рис. 22 — привод сцепления: педаль на кронштейне главного цилиндра, главный цилиндр (с внутренностью), бачок в передке, шланг питания, трубка и гибкий шланг к рабочему цилиндру (рис. 23), кронштейн рабочего цилиндра, толкатель с вилкой.
Оси — машины. Плоскость педали Y=805 (слева от кожуха рулевой колонки), ось педали X=735, Z=925 под поликом, рычаг проходит пол у X≈976 (порт «прорезь пола» — по нему рис. 60 режет крышку полика).
Кронштейн — гнутая скоба по чертежу; он сидит щеками на короткой опорной балке, приваренной к передней левой консоли рамы."""
import sys,os; sys.path.insert(0,os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from registry import *; from layout import *; import rot,hyd,core; from rot import spring_ext,spring,cup_seal,boot,wire_ring
from hyd import *
F=Fig(22); F.dups(); e=.05
P1=lambda n,k: (lambda q: q[0] if np.ndim(q)==3 else q)(port(n,k))
XZ=lambda P,y0,y1,r=0: tf(ext(poly2(P,r) if not isinstance(P,CrossSection) else P,y1-y0),frame((0,y1,0),(0,-1,0),(1,0,0)))      # контур (x,z), толщина по y от y0 до y1
cyY=lambda d,x,z,y0,y1,c=0: tf(cyl(d,y1-y0,c=c),frame((x,y0,z),(0,1,0)))
bx=lambda x0,x1,y0,y1,z0,z1: box(x1-x0,y1-y0,z1-z0,at=(x0,y0,z0),a='lll')
Yp=805.; ZLID=971.                                                       # плоскость педали; низ крышки полика над педалью (рис. 60, поз. 21/22)
PX,PZ=735.,925.; AX,AZ=PX+10,PZ-46                                       # ось педали; отверстие нижнего плеча
XW=PX-78; WEBC=P1(59,'главный цилиндр сцепления')[0,3]-4.; TRAVEL=19.0      # привалочная плоскость цилиндра; внутренняя сторона стенки консоли; ход педали, градусы
up=(0,0,132.)                                                            # общий подъём педали и цилиндра над кронштейном, как на чертеже
# ═════ 1. Кронштейн главного цилиндра ═════
ZW,ZLEG,TNG=836.,786.,XW-84.                                               # низ стенки (верх опорной балки), низ щёк, отверстие языка под пружину
KX,KZ=722.,893.                                                          # винт хомута шланга на левой щеке
def bracket():
    """скоба: стенка с фланцем цилиндра и две щеки с ушами оси; щёки спускаются ниже стенки и охватывают опорную балку; назад от правой щеки отогнут язык пружины"""
    y0,y1=Yp-31,Yp+31; U=ext(strip2([(PX+40,y0+2),(XW+2,y0+2),(XW+2,y1-2),(PX+40,y1-2)],4,6),260,720); ear=circ2(36,(PX,PZ))
    side=CrossSection.batch_hull([ear,poly2([(XW-1,921),(XW-1,905),(XW+40,905)])])+CrossSection.batch_hull([ear,poly2([(XW-1,905),(XW-1,ZLEG),(XW+38,ZLEG),(XW+45,ZLEG+3),(XW+48,ZLEG+9)])])
    b=U^XZ(side,y0-1,y1+1); b=b-bx(XW-1,XW+7,y0+5,y1-5,700,ZW)
    lst=XZ([(XW+9,918),(TNG-1,940),(TNG-9,936),(TNG-11,925),(TNG-6,919),(XW+9,886)],y0,y0+4,3); b=union(b,lst)
    b=diff(b,cyY(16.3,PX,PZ,y1-6,y1+1),cyY(12.4,PX,PZ,y0-1,y0+6),tf(cyl(46,20,-10),frame((XW,Yp,AZ),(1,0,0))),[tf(cyl(9,20,-10),frame((XW,Yp,AZ+s*32),(1,0,0))) for s in(1,-1)],cyY(6,TNG,930,y0-1,y0+5),cyY(4.2,KX,KZ,y1-6,y1+1))
    # опорная балка: труба 54×50×4 под стенкой между щеками, передним концом входит в швеллер консоли и приварена к его стенке
    bm=lambda o: ext(rect2(ZW-ZLEG-.1-2*o,53.9-2*o,6-o,((ZW+ZLEG)/2,0)),WEBC-.05-XW); bT=np.array([[0,0,1,XW],[0,-1,0,Yp],[1,0,0,0],[0,0,0,1.]]); beam=tf(diff(bm(0),bm(4).translate((0,0,-1)).scale((1,1,1.1))),bT)
    fil=lambda y,s: tf(ext(poly2([(-.4*s,-.4),(4*s,-.4),(-.4*s,4)][::int(s)]),40),frame((XW+3,y,ZW-.1),(1,0,0),(0,1,0)))      # угловые швы балки к щекам сверху
    return asm(('Скоба',b,'paint_frame'),('Балка опорная',union(beam,fil(Yp-26.95,1)-b,fil(Yp+26.95,-1)-b),'paint_frame',(0,0,-110)))
F.add(1,bracket())
F.port('пружина педали',frame((TNG,Yp-29,930),(0,-1,0)),'отверстие Ø6 языка кронштейна под зацеп пружины',d=6)
# ═════ 4. Педаль: рычаг из листа 7 мм, ступица, нижнее плечо, площадка под буфер — форма с чертежа рис. 22 и схемы привода: длинное почти прямое плечо под полом, изгиб у прорези, дуга назад к ноге ═════
C=spline([(PX,PZ,0),(800,931.5,0),(860,938,0),(915,942,0),(947,948,0),(966,961,0),(973.5,983,0),(969,1012,0),(955,1055,0),(932,1093,0),(900,1123,0),(866,1144,0),(847,1153,0)],90)[:,:2]     # плечо ось—изгиб ≈240 мм
def outline(P,w):
    d=np.gradient(P,axis=0); d/=np.linalg.norm(d,axis=1)[:,None]; n=np.stack([-d[:,1],d[:,0]],1); w=w[:,None]/2; return np.vstack([P+n*w,(P-n*w)[::-1]])
u_=np.concatenate([[0],np.cumsum(np.linalg.norm(np.diff(C,axis=0),axis=1))]); W_=np.interp(u_,[0,180,240,300,u_[-1]],[38,33,33,32,25])
HX,HZ=C[-1]; hd=unit(C[-1]-C[-3]); 
lev=(poly2(outline(C,W_))+circ2(26,(HX,HZ))+circ2(52,(PX,PZ))+CrossSection.batch_hull([circ2(20,(AX,AZ)),circ2(40,(PX,PZ))])+CrossSection.batch_hull([circ2(20,(AX,AZ)),circ2(30,(PX+22,PZ-6))]))
lev=lev.offset(-4).offset(4).offset(6).offset(-6)
BX=903.; q_=C[:,0].argmax(); zb=float(np.interp(BX+15,C[:q_,0],C[:q_,1]))+16.8; ZBT=ZLID                      # буфер: место на верхней кромке рычага; низ крышки пола
tab=union(bx(BX-14,BX+14,Yp-21,Yp+21,zb-.6,zb+1.4),XZ([(BX-14,zb-9),(BX+14,zb-5),(BX+14,zb),(BX-14,zb)],Yp-3.5,Yp+3.5)); tab=tab^ext(slot2(42,28,90,(BX,Yp)),60,zb-30)
arm_=diff(XZ(lev,Yp-3.5,Yp+3.5),cyY(27,PX,PZ,Yp-40,Yp+40),cyY(8.4,AX,AZ,Yp-9,Yp+9),cyY(8.5,HX,HZ,Yp-9,Yp+9))
hub=diff(union(cyY(26.98,PX,PZ,Yp-24.4,Yp+24.4,c=1),[tf(torus(29,4,0),frame((PX,Yp+s*4,PZ),(0,1,0))) for s in(1,-1)]),cyY(20.05,PX,PZ,Yp-40,Yp+40))-arm_
bores=[tf(cyl(5.5,30,-15),Tr(BX,Yp+s*13,zb)) for s in(1,-1)]; tab=diff(tab,bores)-arm_; arm_=diff(arm_,bores)
F.add(4,asm(('Рычаг',arm_,'paint_black'),('Ступица',hub,'paint_black',(0,90,0)),('Площадка буфера',tab,'paint_black',(0,0,45))),ex=up)
SW_=[]
for a in np.linspace(0,TRAVEL,9):
    q=lev.translate((-PX,-PZ)).rotate(-a).translate((PX,PZ))^rect2(400,9.,0,(960,972.5)); SW_+=[v[0] for P_ in q.to_polygons() for v in np.asarray(P_)]
SL0,SL1=min(SW_)-2,max(SW_)+2; SLX,SLZ,SLL=(SL0+SL1)/2,ZLID+2.1,SL1-SL0          # продольное окно, которое рычаг проходит за весь ход
if '-v' in sys.argv: print('прорезь: центр X',round(SLX,1),'окно',round(SLL,1),'низ рычага над консолью',[round(float(P_[1]),1) for a in(0,TRAVEL) for P_ in [min((np.asarray(v) for p_ in (lev.translate((-PX,-PZ)).rotate(-a).translate((PX,PZ))^rect2(65,400,0,(887.5,900))).to_polygons() for v in p_),key=lambda v:v[1])]])
F.port('прорезь пола',Tr(SLX,Yp,SLZ),'прорезь в крышке полика под рычаг педали сцепления (в неё вставлена муфта поз. 6), +Z вверх; лист 2,1 мм, верх листа — плоскость рамки',L=SLL+10.,W=24.)
F.port('педаль ход',frame((PX,Yp,PZ),(0,1,0)),'ось качания педали; нажатие — поворот на 19° верхом вперёд',a=TRAVEL)
# ═════ 3, 15–17. Ось, втулки, гайка ═════
ax=union(cyl(25,8,0,c=0,c2=1.5),cyl(16,58.0,-58.0,c=0,c2=0),tf(fast.rod(12,1.25,19.5),Tr(0,0,-77.3)))
TA=frame((PX,Yp+31+e,PZ),(0,1,0),(0,0,1)); F.add(3,Part(ax,'zinc'),TA,ex=(0,245,132))
bu=Part(rev([(8.06,0),(8.06,21),(10.02,21),(10.02,2.5),(15,2.5),(15,.4),(14.6,0)],n=36),'bronze'); F.add(15,bu,[frame((PX,Yp+s*26.95,PZ),(0,-s,0)) for s in(1,-1)],ex=[(0,125,132),(0,-140,132)])
TN=frame((PX,Yp-31-e,PZ),(0,-1,0)); w12=F.P(17); F.add(17,w12,TN,ex=(0,-176,132)); F.add(16,F.P(16),TN@Tr(0,0,w12.info['h']),ex=(0,-205,132))
# ═════ 14, 13. Рычаг пружины и пружина ═════
ya=Yp-24.4; NX,NZ=PX-2,PZ+31.5
arm=(circ2(43,(PX,PZ))+CrossSection.batch_hull([circ2(36,(PX-1,PZ+2)),circ2(20,(PX-1,PZ+30.5))]))^poly2([(PX-40,PZ-40),(PX+40,PZ-40),(PX+40,PZ+40.5),(PX-40,PZ+40.5)]); arm=arm-circ2(27.1,(PX,PZ))-CrossSection.batch_hull([circ2(5,(NX,NZ)),circ2(6,(PX+14,PZ+37))])
F.add(14,XZ(arm.offset(-1).offset(1),ya,ya+4),mat='steel_dark',ex=(0,-22,132))
a_,b_=np.array([NX-2.5,ya+2,NZ]),np.array([TNG+2.9,Yp-29,930.]); sT,sL=along(a_,b_,x=(0,1,0))
sp=spring_ext(17,2,sL,46,hook='long',hook2='loop',hl=46); pr=union(cyl(17,sL-66,20),cyl(3,sL-2,1)); F.add(13,Part(sp.bodies,proxy=diff(pr,cyl(12.6,sL,0))),sT,ex=(-60,-40,262))
# ═════ 6, 20, 5, 7. Муфта, буфер ═════
LS=SLL; lip=slot2(LS,8.4,0); gr=union(ext(slot2(LS+20,33,0),4,-6.15),ext(slot2(LS+9.8,23.8,0),2.4,-2.3),ext(slot2(LS+20,33,0),.6,0)+hull(ext(slot2(LS+19,32,0),.5,.5),ext(slot2(LS+2,20,0),1,5)))
gr=gr-ext(lip,30,-15)-hull(ext(slot2(LS+6,15,0),1,-6.3),ext(lip,1,-4)); gr=diff(gr,XZ(lev.offset(.15),-3.7,3.7).translate((-SLX,0,-SLZ)))
F.add(6,gr,Tr(SLX,Yp,SLZ),mat='rubber',ex=(20,120,45))
hb=ZBT-(zb+1.4)-.1; bf=ext(slot2(42,28,90),hb); bf=hull(ext(slot2(42,28,90),hb-2),ext(slot2(39,25,90),hb)); bf=diff(bf,[union(cyl(5.4,hb+2,-1),cyl(10,hb,2.0),cyl(12,3,hb-1.2,c=0)).translate((0,s*13,0)) for s in(1,-1)])
TB=Tr(BX,Yp,zb+1.4+e); bf=bf-XZ(lev.offset(.1),Yp-3.6,Yp+3.6).transform(inv(TB)[:3,:4]); F.add(20,bf,TB,mat='rubber',ex=(0,0,162)); F.add(7,F.P(7),TB@Tr(0,13,2.0),ex=(0,0,215)); n5=F.P(5); F.add(5,n5,[Tr(BX,Yp+13,zb-.65-4.05*k)@Rx(180) for k in(0,1)],ex=[(0,0,95),(0,0,80)])
# ═════ 11, 12, 8–10. Площадка педали ═════
nf=unit((-.93,0,.37)); cP=np.array([HX,Yp+6.0,HZ])+nf*17+np.array([0,6,3]); TPd=frame(tuple(cP),tuple(nf),(0,1,0))            # z — к ступне, x — поперёк (к левому борту), y — вдоль площадки (z×x)
RPd=95.; H_,Wd=66.,58.
def shell(h,w,z0,z1,r,o=0):
    """изогнутая плита: выпуклостью к ступне, радиус по середине листа RPd"""
    t=np.radians(np.linspace(-1,1,17)*math.degrees((h/2)/RPd)); A=[((RPd+z1)*math.sin(q),(RPd+z1)*math.cos(q)-RPd) for q in t]; B=[((RPd+z0)*math.sin(q),(RPd+z0)*math.cos(q)-RPd) for q in t[::-1]]
    b=tf(ext(CrossSection([np.array(A+B)[::-1]]),w,-w/2),np.array([[0,0,1,0],[1,0,0,0],[0,1,0,0],[0,0,0,1.]])); return b^ext(rect2(w,h*.995,r),60,-40)
pl=shell(H_,Wd,0,3,7); lugp=np.linalg.inv(TPd); lg=XZ(CrossSection.batch_hull([circ2(24,(HX,HZ)),poly2([tuple(np.array([cP[0],cP[2]])+np.array([nf[0],nf[2]])*.5+np.array([nf[2],-nf[0]])*k*17+np.array([nf[0],nf[2]])*(-1.6)) for k in(-1,1)]+[tuple(np.array([HX,HZ])+np.array([1,0]))])]),Yp+3.5+e,Yp+8.5)
pl=union(pl,tf(lg,lugp)-shell(H_+20,200,1,60,1)); pl=diff(pl,tf(cyY(8.5,HX,HZ,Yp,Yp+12),lugp)); F.add(11,pl,TPd,mat='zinc',ex=tuple(np.array(up)+nf*70+[0,0,10]))
pn=shell(H_+7,Wd+7,-2.6,6.2,10); inn=union(shell(H_+.2,Wd+.2,-.05,3.05,7),shell(H_-9,Wd-9,-9,2,5)); pn=pn-inn-tf(lg.translate((0,0,0)),lugp)
grv=[]
for k in range(11):
    q=(k-5)*5.0/RPd; T=Tr(0,(RPd)*math.sin(q),RPd*math.cos(q)-RPd)@Rx(-math.degrees(q)); L_=Wd-10 if abs(k-5)<5 else Wd-20
    grv.append(tf(ext(slot2(L_,2.6),6,4.4),T))
pn=diff(pn,grv); F.add(12,pn,TPd,mat='rubber',ex=tuple(np.array(up)+nf*135+[0,0,10]))
F.bolt_up(frame((HX,Yp+8.5+e,HZ),(0,1,0)),grip=12+2*e,top=[9,8],bottom=[10],ex=up)
# ═════ 21, 2, 18, 19. Вилка толкателя главного цилиндра ═════
TM=frame((XW-e,Yp,AZ),(1,0,0),(0,0,1))                                   # ось главного цилиндра: z=0 — лицо фланца, +Z вперёд; x вверх, y — к раме
def fork(L,W,H,slot,ds,dp,M,P,c=2):
    """вилка: начало на оси пальца (вдоль Y), хвост к −Z; квадратная проушина, резьба М в хвосте"""
    b=union(ext(rect2(H,W,c),L,-L),tf(cyl(H,W,-W/2,c=.8),frame((0,0,0),(0,1,0)))); b=b^union(tf(cyl(H*1.0+.01,W+2,-W/2-1),frame((0,0,0),(0,1,0))),hull(ext(rect2(H,W,c),1,-3),ext(rect2(H-3,W-3,c),L-3,-L)),box(H,W+1,L-6,at=(0,0,-L+4),a='ccl'))
    return diff(b,box(H+2,slot,ds+H,at=(0,0,-ds),a='ccl'),tf(cyl(dp,W+4,-W/2-2),frame((0,0,0),(0,1,0))),tf(fast.tap(M,P,L-ds+2),Tr(0,0,-L-.01)))
fk=fork(28,22,17,7.5,15.5,8.2,8,1.0); TF=frame((AX,Yp,AZ),(1,0,0),(0,0,1)); F.add(21,fk,TF,mat='zinc',ex=(-69,0,132))
TP2=frame((AX,Yp+11+e,AZ),(0,1,0),(1,0,0)); p8=fast.clevis(8,30,hole=3.6); F.add(2,p8,TP2,ex=(0,60,132)); w8=F.P(19); TW=frame((AX,Yp-11-e,AZ),(0,-1,0)); F.add(19,w8,TW,ex=(0,-90,132))
c18=fast.cotter(3.2,20,hole_l=8.6); c18.proxy=None; F.add(18,c18,TP2@Tr(0,0,-30+1.3*3.6)@Rx(90)@Tr(-4.2,0,0),ex=(-22,-90,150))
# ═════ 22, 23. Гайка и толкатель поршня ═════
zc=AX-28-XW; n8l=fast.nut(8,1,kind='low'); F.add(22,n8l,TM@Tr(0,0,zc-.1)@Rx(180),ex=(-90,0,132))
ZPc=-19.0                                                                 # дно сферического гнезда поршня главного цилиндра
rod23=union(rev([(0,ZPc+.1),(2.4,ZPc+.6),(4.6,ZPc+3.2),(4.9,ZPc+5.5),(4.0,ZPc+8),(4.0,ZPc+18.6),(9.2,ZPc+19.0),(9.2,ZPc+20.6),(4,ZPc+21.0),(4,31),(0,31)],n=24),tf(fast.rod(8,1.0,zc+11-30.5),Tr(0,0,30.5))); F.add(23,rod23,TM,mat='zinc',ex=(-174,0,132))
# ═════ 36. Главный цилиндр 626298 с внутренностью ═════
ZE=-113.; PXp=-41.; ZPk=ZPc-20.                                             # глухой торец; ось бобышки питания; передний торец поршня (на нём манжета)
def master():
    fl=ext(poly2([(-42,-20),(-34,-27),(34,-27),(42,-20),(42,20),(34,27),(-34,27),(-42,20)],3),8,-8)
    b=union(fl,rev([(0,ZE),(16,ZE),(17.5,ZE+1.5),(17.5,ZE+16),(20,ZE+18),(20,-10),(23,-7),(0,-7)],n=48),rev([(0,-1),(22.6,-1),(22.6,3.2),(21.4,4.2),(21.4,6),(22.6,7),(22.6,8.6),(21.8,9.4),(0,9.4)],n=48))
    boss=hull(tf(cyl(25,20),frame((8,0,PXp),(1,0,0))),box(3,20,34,at=(12,0,PXp),a='ccc')); boss=union(boss,tf(cyl(25,14,c=1),frame((18,0,PXp),(1,0,0))),tf(cyl(28,3.5,c=1),frame((28.5,0,PXp),(1,0,0))))
    b=union(b,boss)
    bore=union(rev([(0,ZE+15),(3.4,ZE+15),(3.4,ZE+17),(8,ZE+17),(11.1,ZE+18.5),(11.1,.5),(14,1.2),(14,7.2),(15.2,7.8),(15.2,9.5),(0,9.5)],n=40),tf(rev([(0,-7.),(14.9,-7.),(14.9,-5.6),(0,-5.6)],n=36),Tr(0,0,11.6)))          # расточка, упор, канавка стопорного кольца
    ch=tf(rev([(0,-14),(3,-14),(9,-10),(9,.1),(10.5,.1),(10.5,-1.4+1.4),(0,.1)],n=30),frame((32,0,PXp),(1,0,0)))
    holes=[tf(cyl(4,16),frame((9,0,PXp+6.8),(1,0,0))),tf(cyl(1.6,16),frame((9,0,PXp-8.1),(1,0,0))),tf(cyl(8,60,ZE-1),Tr(0,0,0)),tf(fast.tap(16,1.5,13),Tr(0,0,ZE-.01))]
    b=diff(b,bore,ch,[tf(cyl(8.6,30,-20),Tr(s*32,0,0)) for s in(1,-1)],holes[0],holes[1],cyl(8,18,ZE-1),holes[3])
    pis=diff(rev([(0,ZPk),(7.6,ZPk),(11.04,ZPk),(11.04,ZPk+2.4),(7.5,ZPk+3.4),(7.5,ZPc-4),(8.2,ZPc-4),(8.2,ZPc+1),(11.04,ZPc+2),(11.04,-2),(10.2,-.6),(0,-.6)],n=36),rev([(0,ZPc),(2.5,ZPc+.5),(4.75,ZPc+3.2),(5.4,ZPc+6),(6.6,-.5),(0,-.5)],n=24),[cyl(2.4,8,ZPk-1).translate((5*math.cos(t),5*math.sin(t),0)) for t in np.radians(range(0,360,60))])
    zc1=ZPk-.05; c1=tf(cup_seal(0,22.2,8).bodies[0][0],Tr(0,0,zc1)@Rx(180)); 
    c2=rev([(8.25,ZPc-3.9),(11.12,ZPc-3.9),(11.12,ZPc+.9),(9.6,ZPc-.6),(8.25,ZPc-.4)],n=36)
    seat=ZE+18.6
    zs1=zc1-3.0; sprg=spring(16.5,1.6,zs1-1.25-(seat+5.05)-.1,11,D2=14).tf(Tr(0,0,seat+5.05)); cupc=rev([(0,zs1-3),(4.6,zs1-3),(5.0,zs1-1.2),(7.2,zs1-1.2),(7.2,zs1),(0,zs1)],n=24)
    valve=rev([(3.,seat),(9.8,seat),(9.8,seat+2),(7.8,seat+5),(5,seat+5),(5,seat+3.2),(3.,seat+3.2)],n=30); vd=rev([(0,seat+3.25),(4.6,seat+3.25),(4.6,seat+4.6),(0,seat+4.6)],n=20)
    ring=rev([(12.3,4.7),(14.8,4.7),(14.8,5.9),(12.3,5.9)],n=36)-box(6,6,4,at=(14,0,5),a='ccc'); stop=rev([(7.8,2.4),(13.9,2.4),(13.9,4.6),(7.8,4.6)],n=36)
    zb0=5.0; g=rev([(21.45,4.3),(24.2,4.0),(24.2,8.6),(21.6,10.2),(24,13.5),(24.2,15),(23.2,16.8),(17,20.4),(21.4,23.4),(21.6,25),(20.6,26.6),(14,30),(17.8,32.6),(18,34),(17.2,35.4),(9.5,38.2),(8,39.4),(8,45),(4.05,45),(4.05,39.2),(8.6,36.4),(15.6,33.9),(12.2,30.4),(12.2,29.2),(19.2,25.4),(15.2,20.9),(15.2,19.8),(21.6,15.6),(21.8,14.6),(19.9,11),(20,9.6),(22.7,8.7),(22.7,6.9),(21.45,6)],n=40)
    # угловой штуцер питания: запрессован в бобышку, трубка вверх и вбок к шлангу
    base=rev([(4.9,-1.5),(9,-6),(9,0),(11.8,0),(11.8,2.2),(8,3.2),(6.2,6),(4.9,6)],n=30); return b,pis,c1,c2,sprg,valve,vd,cupc,stop,ring,g,base
mb,pis,c1,c2,sprg,valve,vd,cupc,stop,ring,g,base=master()
TPb=TM@frame((32,0,PXp),(1,0,0),(0,0,1))                                  # торец бобышки: z вверх, x вперёд, y — к левому борту?
o_=TPb[:3,3]; EL=[o_+[0,0,-3],o_+[0,0,20],o_+[17,30,19]]; el=pipe(np.array(EL),10,7.6,r=15); eT=frame(tuple(EL[2]),tuple(unit(np.array(EL[2])-EL[1]))); bead=tf(torus(10.2,1.6,-3),eT)-tf(cyl(8,12,-9),eT); el=union(el,bead); iM=np.linalg.inv(TM)
def lineup(items,z,gap=7):
    """выносы вперёд (+Z) по порядку выхода из корпуса, чтобы части не накладывались: [(имя, тело, материал)] → части asm"""
    o=[]
    for n_,b_,m_ in items:
        lo,hi=b_.bounding_box()[2],b_.bounding_box()[5]; o.append((n_,b_,m_,(0,0,z-lo))); z+=hi-lo+gap
    return o
gc=asm(('Корпус',mb,'cast_iron'),*lineup([('Клапан обратный',valve,'rubber'),('Тарелка клапана',vd,'brass'),('Пружина поршня',sprg.bodies[0][0],'spring'),('Опора пружины',cupc,'steel_bright'),('Манжета главная',c1,'rubber'),('Поршень',pis,'alu')],26),
    ('Манжета вторичная',c2,'rubber',(0,0,213)),('Шайба упорная',stop,'steel_bright',(0,0,210)),('Кольцо стопорное',ring,'spring',(0,0,220)),('Чехол защитный',g,'rubber',(0,0,234)),('Угольник питания',union(tf(base,np.linalg.inv(TM)@TPb),tf(el,iM)),'zinc',(45,0,0)),low=[(mb.simplify(1.0),'cast_iron'),(g.simplify(1.),'rubber')])
F.add(36,gc,TM,ex=(-174,0,132))
bt=[TM@Tr(s*32,0,-8)@Rx(180) for s in(1,-1)]; w8t=F.P(24); F.add(24,w8t,bt,ex=(-200,0,132)); F.add(25,F.P(25),[t@Tr(0,0,w8t.info['h']) for t in bt],ex=(-235,0,132))
n10=F.P(10); F.add(10,n10,[Tr(XW+4+e,Yp,AZ+s*32)@Ry(90) for s in(1,-1)],ex=(75,0,132))
# ═════ 51, 52. Уплотнительная шайба и переходник ═════
xm=(-174,0,132); w16=Part(tube(22,16.2,1.5),'copper',h=1.5); TE=TM@Tr(0,0,ZE)@Rx(180); F.add(51,w16,TE@Tr(0,0,e/2),ex=(-184,0,132)); ad=adapter(16,12,P2=1.0,S=22,L1=12,k=22); F.add(52,ad,TE@Tr(0,0,1.5+e),ex=(-196,0,132)); TT0=TE@Tr(0,0,1.5+e)@ad.info['ports'][0]
# ═════ 35. Гибкий шланг, 55. гайка, 53. трубка ═════
pH=ports(59)['шланг сцепления']; TH=P1(59,'шланг сцепления'); dH=float(pH.get('d',14)); tH=float(pH.get('t',3)); XF=TH[0,3]; yh,zh=TH[1,3],TH[2,3]
nk=min(17.9,dH-.3); full=dH>=18.3
def hose_front():
    """передний наконечник: z=0 — задняя плоскость кронштейна, +Z вперёд: шестигранник за кронштейном, шейка в отверстии, перед ним резьба М18×1,5 под гайку и внутренняя М12×1 под трубку"""
    b=union(hexp(24,9,-9.05,both=True),cyl(17,3,-11.5),cyl(nk,tH+1.2,-.2),tf(fast.rod(18,1.5,20),Tr(0,0,tH+(.6 if not full else -.5))),cyl(16.2,2,-13))
    return diff(b,tf(fast.tap(12,1.0,13),Tr(0,0,tH+20.61 if not full else tH+19.51)@Rx(180)),rev([(0,tH+3),(2.2,tH+3),(5.2,tH+7.6),(0,tH+7.6)]),cyl(4.4,60,-30))
TF0=frame((XF-tH-e,yh,zh),(1,0,0)); ZF=tH+(20.6 if not full else 19.5)
# рабочий цилиндр: переходник и конец шланга
TS=P1(23,'подвод'); F.add(57,w16,TS@Tr(0,0,e/2),ex=tuple(TS[:3,2]*14)); ad2=adapter(16,12,P2=1.25,S=22,L1=12,k=15); F.add(56,ad2,TS@Tr(0,0,1.5+e),ex=tuple(TS[:3,2]*30))
TS2=TS@Tr(0,0,1.5+e)@ad2.info['ports'][0]; g12=Part(tube(18,12.2,1.5),'copper',h=1.5); F.add(58,g12,TS2@Tr(0,0,e/2),ex=tuple(TS[:3,2]*48)); TS3=TS2@Tr(0,0,1.5+e)
via=[(221,583,749),(75,601,683),(-51,554,658),(-170,450,656),(-230,411,739),(-286,344,871)]      # вдоль лонжерона снаружи, под ним внутрь позади заднего торца подрамника (X<−172), вверх и дугой сверху к бобышке рабочего цилиндра; радиус ≥60, до соседей ≥9 мм
s0=TF0@Tr(0,0,-13)@Rx(180); d1=TS3[:3,2]; p0=s0[:3,3]; p1=TS3[:3,3]
from scipy.interpolate import CubicSpline
def smooth(q0,d0,l0,via,q1,d1,l1,st=9.):
    """плавная трасса: прямые участки l0, l1 у концов (d — наружу от штуцера), между ними кубический сплайн через via; печатает наименьший радиус, если он мал"""
    q0,q1,d0,d1=[np.asarray(v,float) for v in(q0,q1,unit(d0),unit(d1))]; P=np.vstack([q0+d0*l0]+[np.asarray(v,float) for v in via]+[q1+d1*l1]); u=np.concatenate([[0],np.cumsum(np.linalg.norm(np.diff(P,axis=0),axis=1))])
    c=CubicSpline(u,P,bc_type=((1,d0),(1,-d1))); t=np.linspace(0,u[-1],max(8,int(u[-1]/st))+1); a,b=c(t,1),c(t,2); rr=np.linalg.norm(a,axis=1)**3/np.maximum(np.linalg.norm(np.cross(a,b),axis=1),1e-9); 
    if '-v' in sys.argv: print('трасса: радиус',round(float(rr.min())),'у',np.round(c(t[rr.argmin()])).tolist())
    return np.vstack([q0,c(t),q1])
HQ=smooth(p0,(-1,0,0),30,via,p1,d1,30)
hs=hyd.hose(HQ,13,5,r=0,ends=(None,('male',{'M':12,'P':1.25,'L':9,'S':17}))); fr=diff(tf(cyl(16.8,24,-37,c=1),TF0),tf(cyl(12.9,40,-39),TF0)); fr=union(tf(hose_front(),TF0),fr,[tf(torus(16.6,1.6,-20-5*k)-cyl(14,60,-50),TF0) for k in range(3)])
F.add(35,Part(hs.bodies+named(Part(fr,'zinc'),'Наконечник передний',(60,0,0)).bodies),ex=(0,0,0))
nz=XF+e; n18=F.P(55); F.add(55,n18,frame((nz if full else XF+.7,yh,zh),(1,0,0)),ex=(34,0,0))
TT1=TF0@Tr(0,0,ZF)
tb=[(460,757,858),(447,668,803)]; q0,q1=TT0[:3,3],TT1[:3,3]; TQ=smooth(q0,(-1,0,0),22,tb,q1,(1,0,0),22,7.)
tl=tube_line(TQ,8,6,r=0,ends=(('flare',{'M':12,'P':1.0}),('flare',{'M':12,'P':1.0}))); F.add(53,tl,ex=(-120,0,66))
# ═════ 39–48. Бачок на панели передка ═════
n=unit((1,.2175,0)); TR=frame((1031.1-.2175*4+n[0]*.1,792+n[1]*.1,1124),(0,0,1),tuple(n))      # x — вперёд от панели, y — к левому борту, z вверх; начало — на передней стороне панели рис. 60 (строка 33)
rc=(43.,23.35); RB=23.2; HK=(77.,2.2)
with F.sub(TR,ex=(-500,0,370)):
    tt=1.5; brk=ext(strip2([(tt/2,43),(tt/2,-tt/2),(70,-tt/2)],tt,2.2),38,-19); 
    kn=lambda z0,z1: union(ext(circ2(8.6,HK),z1-z0,z0),ext(poly2([(68,-tt),(77,-2.0),(77,-.2),(68,0)]),z1-z0,z0)); brk=union(brk,kn(-19,-10.5),kn(10.5,19)); brk=diff(brk,ext(circ2(4.9,HK),60,-30),tf(ext(slot2(8,5.5),10,-5),frame((13,0,0),(0,1,0),(1,0,0))))
    F.add(39,brk,mat='zinc',ex=(-52,-45,0))
    a=np.radians(np.arange(-24,233,8)); R_=RB-.2; arc=[(rc[0]+R_*math.cos(t),rc[1]+R_*math.sin(t)) for t in a]; P=[(HK[0]-.4,HK[1]+3.6),(rc[0]+R_*math.cos(a[0])+3.6,rc[1]+R_*math.sin(a[0])-5.0)]+arc
    Q=np.array(P+[(24.,1.7),(20.,.68),(4.2,.68)]); bd=strip2([tuple(q) for q in Q],1.2); cl=ext(bd,20,-10)
    cl=union(cl,ext(circ2(8.6,HK),20,-10)); cl=diff(cl,ext(circ2(4.9,HK),60,-30),tf(cyl(5.4,20,-10),frame((13,0,0),(0,1,0)))); F.add(47,cl,mat='zinc',ex=(0,75,-62))
    ct=fast.cotter(4.6,63,hole_l=41); ct.proxy=None; F.add(42,ct,Tr(*HK,20.4)@Ry(90)@Rx(90),ex=(-52,-45,74))
    F.add(48,F.P(48),frame((13,1.3,0),(0,1,0)),ex=(0,115,-62)); w5=F.P(38); s5=F.P(40); Tn=frame((13,-tt-e,0),(0,-1,0)); F.add(38,w5,Tn,ex=(-52,-75,0)); F.add(40,s5,Tn@Tr(0,0,1.02),ex=(-52,-91,0)); F.add(41,F.P(41),Tn@Tr(0,0,2.4),ex=(-52,-109,0))
    TBk=Tr(*rc,-50)                                                       # бачок: z=0 — низ конуса
    o=[(5,-21),(5.6,-20),(4.6,-17),(4.6,0),(9,1.2),(RB-1.5,9),(RB,11),(RB,38),(RB-.9,39),(RB-.9,61),(RB,62),(RB,70),(RB+.6,71),(RB+.6,74),(RB-1.8,79),(19.2,81.5),(19.2,83)]
    i=[(17.2,100),(17.2,82),(20.6,77.5),(21.2,73),(21.2,12),(8,3),(3,1.6),(3,-21)]; tank=union(rev(o+[(17.2,83)]+[q for q in i[1:]],n=48),tf(fast.rod(38,3,16.5),Tr(0,0,83.0))-cyl(34.4,40,75)); F.add(46,tank,TBk,mat='plastic_white' if 'plastic_white' in MATS else 'glass',ex=(0,0,0))
    rf=rev([(18.9,99.65),(18.9,100.85),(17.4,100.85),(15.6,98.6),(10.6,97.2),(10.2,98.4),(9.2,98.9),(8.2,98.4),(8.0,97.0),(8.0,93.5),(9.2,93.5),(9.2,95.8),(15.4,97.0),(15.4,74),(16.6,74),(16.6,99.65)],n=40); F.add(45,rf,TBk,mat='plastic_grey',ex=(0,0,48))
    cs=circ2(47)
    for k in range(6): cs=cs-circ2(16,(29.6*math.cos(k*pi/3),29.6*math.sin(k*pi/3)))
    cp=union(ext(cs,13.6,85.2),cyl(47,4.0,98.8,c=0,c2=1.4)) ; cp=cp-union(tf(fast.tap(38.3,3,17.5),Tr(0,0,83.0)),cyl(38.6,1.5,99.45)); cp=diff(cp,[box(25,5,3,at=(0,0,101.2),a='ccl').rotate((0,0,q)) for q in(45,135)],cyl(1.5,30,90)); F.add(44,cp,TBk,mat='plastic_black' if 'plastic_black' in MATS else 'rubber',ex=(0,0,92))
    F.port('бачок',Tr(*rc,-71),'нижний торец ниппеля бачка, +Z вверх',d=9.2)
# ═════ 49, 32, 50, 37. Шланг питания, хомуты ═════
Nz=(TR@Tr(*rc,-71))[:3,3]; CZ,CY=36.0,22.0                                # второй хомут — на переднем отвороте полика (рис. 60, поз. 32), шланг там идёт вертикально
nl=unit((.954,.300,0)); S2=np.array([1021.2,832.,960.])+nl*.1
h0=eT[:3,3]+(-eT[:3,2])*20; hd0=eT[:3,2]; c1p=np.array([KX,Yp+31+CZ,KZ+CY]); c2p=S2+nl*CZ+np.array([nl[1],-nl[0],0])*CY
g1=c1p-[13,0,0]; Zu=np.array([0,0,1.])                                  # хомуты сидят на прямых участках
HS=np.vstack([smooth(h0,hd0,14,[],g1,(-1,0,0),2),smooth(c1p+[13,0,0],(1,0,0),2,[(870,866,907),(985,846,889)],c2p-13*Zu,-Zu,2),smooth(c2p+13*Zu,Zu,6,[],Nz+[0,0,17],-Zu,14)]); HS=HS[np.concatenate([[True],np.linalg.norm(np.diff(HS,axis=0),axis=1)>2.])]; hv=hyd.hose(HS,16,10,r=0,ends=None); F.add(49,hv,ex=(-500,0,290))
kz=hyd.clamp_worm(16); Te=end_frames(HS); F.add(32,kz,[Te[0]@Tr(0,0,-9 if np.dot(Te[0][:3,2],hd0)<0 else 9)@Rz(200),Tr(Nz[0],Nz[1],Nz[2]+8)@Rz(-60)],ex=[(-500,0,290),(-500,0,335)])
def clip():
    """хомут крепления трубок: петля вокруг шланга Ø16, отогнутая лапка с отверстием. Начало — отверстие, z=0 опора, шланг вдоль X на (y=−CY, z=CZ)"""
    t=1.2; r=8.0+t/2+.45; 
    P=[(7.5,t/2),(-5,t/2),(-CY+r+t*.02,CZ-12.0)]+[(-CY+r*math.cos(q),CZ+r*math.sin(q)) for q in np.radians(np.arange(0,318,12))]
    b=on('yz',ext(strip2(P,t),12,-6)); b=b^union(box(40,60,60,at=(0,-CY-9,4),a='ccl'),ext(rect2(12,60,0,(0,-32)),6,-1),cyl(15,6,-1)); return b-cyl(6.0,8,-2)
kc=Part(clip(),'zinc',h=1.2); K1=frame((KX,Yp+31+e,KZ),(0,1,0),(1,0,0)); K2=frame(tuple(S2),tuple(nl),(0,0,-1))
for K_,c_ in((K1,c1p),(K2,c2p)): assert np.linalg.norm((K_@np.array([0,-CY,CZ,1]))[:3]-c_)<3,(K_@np.array([0,-CY,CZ,1]),c_)
F.port('хомут шланга',K2,'второй хомут поз. 48 на переднем отвороте полика рис. 60: отверстие Ø6 под его винт 4×18, +Z вперёд от отворота',d=6)
F.add(50,kc,[K1,K2],ex=[(-500,40,290),(-500,0,290)]); F.add(37,F.P(37,head_='pan'),K1@Tr(0,0,1.26),ex=(-500,85,270))
# ═════ 59–63, 31, 33. Кронштейн рабочего цилиндра ═════
BP=[t for t in port(21,'цилиндр сцепления болты')]; L23=[t for t in port(23,'лапа болты')]; yB=BP[0][1,3]+e; yL=L23[0][1,3]-11-e; hp=[t[:3,3] for t in BP]; hl=[t[:3,3] for t in L23]
xa=[max(q[0] for q in hl)+17,min(q[0] for q in hl)-20,max(q[0] for q in hp)+16,min(q[0] for q in hp)-36]; tk=5.
U=ext(strip2([(xa[0],yL-tk/2),(xa[1],yL-tk/2),(xa[2],yB+tk/2),(xa[3],yB+tk/2)],tk,9),200,560); zA=[q[2] for q in hl]
ol=poly2([(xa[0],zA[0]+30),(xa[0],zA[0]-15),(hl[1][0]+4,zA[1]-17),(hp[2][0]+15,hp[2][2]-6),(hp[2][0]+6,hp[2][2]-19),(hp[2][0]-24,hp[2][2]-19),(xa[3],hp[1][2]-28),(xa[3],hp[1][2]+30),(xa[2]+10,hp[0][2]+48)],1).offset(-13).offset(13)
AXc=P1(23,'ось')@Tr(0,0,-173.); keep=tf(box(300,300,400,at=(0,0,88.3),a='cch'),AXc); pb=diff(U^XZ(ol,60,160)^keep,[tf(cyl(d,30,-15),t) for t,d in zip(BP,(11,11,13))],[tf(cyl(9,60,-30),t) for t in L23]); F.add(59,pb,mat='paint_frame',ex=(0,-34,0))
fb=[frame((q[0],yB+tk+e,q[2]),(0,1,0)) for q in hp]; F.bolt_up(fb[:2],top=[60,62],ex=(0,40,0)); F.bolt_up(fb[2],top=[61,63],ex=(0,40,0))
F.add(24,w8t,L23,ex=(0,55,0)); F.add(31,F.P(31),[t@Tr(0,0,w8t.info['h']) for t in L23],ex=(0,85,0)); F.add(33,F.P(33),[frame((q[0],yL-tk-e,q[2]),(0,-1,0)) for q in hl],ex=(10,-150,0))
# ═════ 30, 65, 66, 26–28. Толкатель вилки ═════
AX3=P1(23,'ось'); TK=P1(23,'толкатель'); Ls=float(np.dot(AX3[:3,3]-TK[:3,3],AX3[:3,2])); fv=fork(34,31,24,16.4,19,12.2,10,1.5); ea=AX3[:3,2]; F.add(30,fv,AX3,mat='zinc',ex=(0,75,-70))
F.add(65,F.P(65),AX3@Tr(0,0,-34-e)@Rx(180),ex=tuple(ea*14))
F.add(66,union(rev([(0,-Ls+.1),(2.4,-Ls+.5),(5.4,-Ls+4),(5.4,-Ls+7),(4.7,-Ls+10),(4.7,-46),(0,-46)],n=24),tf(fast.rod(10,1.5,27),Tr(0,0,-47))),AX3,mat='zinc',ex=tuple(ea*14))
T28=frame(tuple(AX3[:3,3]+[0,15.5+e,0]),(0,1,0),tuple(ea)); F.add(28,fast.clevis(12,42,hole=4.4),T28,ex=(0,130,-70)); F.add(27,F.P(27),frame(tuple(AX3[:3,3]-[0,15.5+e,0]),(0,-1,0)),ex=(0,45,18)); c26=fast.cotter(4,25,hole_l=12.6); c26.proxy=None; F.add(26,c26,T28@Tr(0,0,-42+1.3*4.4)@Rx(90)@Tr(-6.3,0,0),ex=(-6,45,45))
F.skip(29,'ASM',of=[30,66]); F.skip(43,'ASM',of=[44,45,46])
F.port('трубка',TT0,'вход переходника главного цилиндра под трубку',M=12); F.port('педаль',TPd@Tr(0,0,6.2),'поверхность накладки педали, +Z к ступне')
only=lambda *a: ','.join(f'22.{int(k):03d}' for k in a)
F.view=[dict(dir='119,30',ex=1,only=only(*[k for k in range(1,29) if k not in(24,26,27,28)],36,51,52,53),crop=(0,.33,.62,.87)),dict(dir='119,30',ex=1,only=only(32,37,38,39,40,41,42,44,45,46,47,48,49,50),crop=(.43,0,.72,.68)),dict(dir='119,30',ex=1,only=only(24,26,27,28,30,31,33,35,56,57,58,59,60,61,62,63,65,66),zoom='22.059*2.6',crop=(.59,.56,1,.99))]
F.notes+=['Рис. 22: педаль, кронштейн и главный цилиндр построены по пропорциям чертежа (масштаб от болтов М8×22 и М8×30) и схеме привода: плечо от оси до изгиба 240 мм, дуга над полом отклонена назад на ≈125 мм; ход педали 19° (≈90 мм по накладке) — дальше рычаг коснулся бы верхней полки консоли рамы',
 'Рис. 22: на схеме кронштейн стоит щеками на передней консоли, а ось педали впереди неё; в машине с прорезью у X≈976 консоль (X 855…920) оказывается перед осью, поэтому скоба сидит на короткой опорной балке 54×50, приваренной к той же консоли, — балка принята, в каталоге её нет',
 'Рис. 22: в кронштейне открыто отверстие Ø46 под шейку главного цилиндра — на чертеже оно не показано','Рис. 22: винт буфера в каталоге один, гаек две — поставлены гайка и контргайка; второе отверстие буфера, видимое на чертеже, остаётся свободным',
 'Рис. 22: бачок стоит в передке перед внутренней угловой панелью; винт поз. 36 в каталоге один — он держит первый хомут поз. 48 на щеке кронштейна, второй хомут держит винт полика (рис. 60)','Рис. 22: внутренность главного цилиндра 626298 каталогом не расписана, построена по типовой схеме (поршень, две манжеты, пружина, обратный клапан, упорная шайба, кольцо, чехол)','Рис. 22: крепление полки кронштейна бачка к угловой панели на чертеже не показано — принята приварка']
F.save()
