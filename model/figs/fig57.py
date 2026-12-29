"""Рис. 57 — аккумуляторные батареи и их установка: сварной ящик, выдвижные салазки на роликах, откидные направляющие с растяжками, рамка-прижим, провода."""
import sys,os; sys.path.insert(0,os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from registry import *; from elec import *; from layout import *; from sheet import *
F=Fig(57); XC=-2027.5; F.base=Tr(XC,0,0); PF='paint_frame'; ZN='zinc'
# ── местные оси: x — от середины ящика вперёд, y и z — машины. «Правый» — если смотреть в открытый люк с правого борта, т. е. передний (+x)
B0=lambda x0,x1,y0,y1,z0,z1: box(x1-x0,y1-y0,z1-z0,at=(x0,y0,z0),a='lll')
def YZ(cs,x0,x1): return on('yz',ext(cs,x1-x0)).translate((x0,0,0))
def XZ(cs,y0,y1): return on('xz',ext(cs,y1-y0)).translate((0,y1,0))
def pl(pts,r=0):
    """контур: r — число или радиусы по вершинам"""
    if not isinstance(r,(list,tuple)): return poly2(pts,r)
    a=sum(p[0]*q[1]-q[0]*p[1] for p,q in zip(pts,pts[1:]+pts[:1])); pts,r=(pts,list(r)) if a>0 else (pts[::-1],list(r)[::-1]); q=fillet2(pts,r); return q if isinstance(q,CrossSection) else CrossSection([np.asarray(q)])
hx=lambda x,y,z,d,L=20: tf(cyl(d,L,-L/2),frame((x,y,z),(1,0,0)))
mx=lambda p: p.mirror('x')
def seq(*L):
    """части сварной детали: каждая следующая подрезана по предыдущим; L — (имя, тело, материал, вынос)"""
    o=[]; P=[]
    for n,b,m,e in L:
        c=diff(b,P) if P else b; v=c.volume(); c=union([x for x in c.decompose() if x.volume()>.002*v]); o.append((n,c,m,e)); P.append(b)
    return o
def beads(L,cut,w):
    """сварные швы по отрезкам [(p0,p1,up)], подрезанные по деталям cut"""
    return union([x for P,up in L for x in diff(weld_bead(P,w,up=up).bodies[0][0],cut).decompose() if x.volume()>1])
W,TW=268.9,1.5; YR,YF=-650.,-1176.; Z0,ZT=557.,862.; ZF=Z0+1.5; DH=Z0-524.        # стенка изнутри, толщина; зад, перед; дно, верх
YH,ZH=-1160.,543.6+DH; R_=262.; ZB=566.+DH                                    # ось петли откидной направляющей; плечо растяжки; дно батарей
A_=np.array([-1030.,822.]); L19,L22=225.,237.5; RR=np.array([YH,ZH+R_])
# ════════ ящик ════════
BB=sorted((t[:3,3] for t in port(59,'ящик акб болты',F.base)),key=lambda p:p[0]); B63=[p for p in BB if abs(p[0]+272.6)<2]; B62=[p for p in BB if abs(p[0])<200]
slot=lambda: slot2(70,13,0,(-930,790))
def side(s,nx):
    """боковая стенка: верхняя полка внутрь, вырез под балку рис. 59, паз, отверстие пальца растяжки с накладкой; s — знак x"""
    a=[(YF,Z0),(YR-TW-.05,Z0),(YR-TW-.05,ZT),(-732,ZT),(-732,841.8),(-778,841.8),(-778,ZT),(YF+34,ZT),(YF,ZT-34)]
    q=YZ(pl(a)-slot(),W,W+TW)+B0(W-12,W+.01,YF+36,-780,ZT-1.5,ZT)+B0(W-12,W+.01,-730,YR-TW-.05,ZT-1.5,ZT)
    dbl=YZ(rect2(30,48,5,(A_[0],A_[1]+6)),W-1.2,W-.01)      # приварная накладка под палец растяжки
    q=q+B0(W-9,W+.01,YR-TW-1.6,YR-TW-.05,Z0+40,ZT-2)          # вертикальный фланец под заднюю стенку
    C=[hx(W,*A_,8.6)]+[hx(W,p[1],p[2],9) for p in nx]; return diff(q,C),diff(dbl,C)
def wall(nx):
    q,d=side(1,nx); w=beads([([((W+TW-.02),y0,Z0+.02),((W+TW-.02),y1,Z0+.02)],(1,0,-1)) for y0,y1 in((-1150,-1090),(-960,-900),(-760,-700))],[q],1.2)
    return asm(('Стенка',Part([(q,'paint_grey'),(w,'steel_dark')])),('Накладка пальца',d,'paint_grey',(-50,0,0)),h=TW)
F.add(4,wall([]),I()); F.add(12,mx(wall(B63)),I())
GX,GZ=60.,828.                                                          # втулка уплотнительная в задней стенке
rear=B0(-W-TW,W+TW,YR-TW,YR,Z0,ZT)+B0(-W-TW,W+TW,YR-.01,YR+33,ZT-1.5,ZT)+hull(B0(-W,W,YR-.01,YR+1.2,ZT-2.7,ZT-1.4),B0(-W,W,YR-.01,YR+.01,ZT-4,ZT-1.4))
rear=diff(rear,tf(cyl(38,20,-10),frame((GX,YR,GZ),(0,1,0))),[tf(cyl(5.2,20,-10,n=14),frame((-35+k*26,YR,832),(0,1,0))) for k in(-28/26,28/26)],[tf(cyl(d,20,-10,n=14),frame((x_,YR,z_),(0,1,0))) for x_,z_,d in((250.4,711.,6.6),(194.4,711.,6.6),(82.4,775.,3.6),(142.4,775.,3.6))])      # последние четыре — под полку выключателя АКБ и блок предохранителей рис. 51
rw=beads([([(-200,YR,Z0),(-120,YR,Z0)],(0,1,-1)),([(120,YR,Z0),(200,YR,Z0)],(0,1,-1))],[rear],1.2); F.add(8,named(Part([(rear,'paint_grey'),(rw,'steel_dark')]),'Стенка'),I())
fl=rect2(2*W-.1,YR-TW-YF-.1,0,(0,(YF+YR-TW)/2))-rect2(180,245,10,(0,-867.5)); floor=ext(fl,1.5,Z0)+B0(-W+.1,W-.1,YR-TW-1.6,YR-TW-.05,Z0,Z0+18)+B0(-218,218,YR-TW-1.6,YR-TW-.05,Z0,Z0+38)+B0(-222,222,YF,YF+1.5,Z0,Z0+13)
floor=union(floor,[tf(rev([(0,0),(7,0),(5,1.2),(0,1.2)],16),Tr(x,YR-60,Z0+1.49)) for x in(-90,90)]); floor=diff(floor,[cyl(9,10,Z0-5,n=14).translate((x,YR-60,0)) for x in(-90,90)])
F.add(10,Part(floor,'paint_grey'),I())
# неподвижные направляющие: швеллер полками внутрь, спереди — отштампованное внутрь ушко петли
def guide():
    x1=W-.05; x0=234.; z0=ZF+.05; h=36; y1=YR-TW-9; y0=-1141.
    s=YZ(rect2(y1-y0,h,0,((y0+y1)/2,z0+h/2)),x0,x1)-B0(x0-1,x1-2.3,y0-1,y1+1,z0+2,z0+h-2)
    ear=lambda x,y0_: YZ(CrossSection.batch_hull([circ2(33,(YH,ZH)),rect2(2,33,0,(y0_,ZH))]),x,x+2.3)
    j=hull(YZ(rect2(.1,33,0,(-1139,ZH)),264.4,266.7),YZ(rect2(.1,33,0,(-1126,ZH)),x1-2.3,x1)); s=s-B0(x1-2.31,x1+1,y0-1,-1126,z0+2.01,z0+h-2.01)
    return diff(s+j+ear(264.4,-1139),hx(265,YH,ZH,8.6))
g_=guide(); gw=beads([([(234.,y0,ZF+.02),(234.,y1,ZF+.02)],(-1,0,1)) for y0,y1 in((-1120,-1080),(-960,-920),(-800,-760))],[g_,floor],3.); gd=named(Part([(g_,PF),(gw,'steel_dark')]),'Направляющая'); F.add(6,gd,I()); F.add(7,mx(gd),I())
# упор: боковая щека 85×36 с закруглённым передним углом вдоль торца направляющей и поперечная полка, в которую упирается задний ролик
st=Part(union(B0(238,262,-699,-662,ZF+2.1,ZF+5.1),B0(219.6,262,-702,-699,ZF+2.1,ZF+31),YZ(pl([(-738,ZF+.05),(YR-TW-1.7,ZF+.05),(YR-TW-1.7,ZF+36),(-738,ZF+36)],[2,0,0,14]),219.6,222),YZ(pl([(-699.5,ZF+5),(-672,ZF+5),(-699.5,ZF+27)]),248,251)),PF); F.add(3,st,[I()]); F.add(3,mx(st),[I()])
# принадлежности «ящика в сборе»: две подвески к балке 62, болты к балке 63 (отдельными строками в каталоге не даны)
acc=[]; arm_z=838.93; f3=[(n_a,f_) for n_a,f_ in(('Шайба 8',fast.washer(8)),('Шайба пружинная 8',fast.spring_washer(8)),('Гайка М8',fast.nut(8)))]; b60,n8_=fast.bolt(8,60),fast.nut(8)
for p in B62:
    a=strip2([(YR-TW-.05,arm_z-34),(YR-TW-.05,arm_z),(-776,arm_z)],3,4,side=-1); q=YZ(a,p[0]-18,p[0]+18); b=q.bounding_box(); q=q.translate((0,YR-TW-.05-b[4],arm_z+3-b[5])); gs=YZ(pl([(YR-TW-3,arm_z+.1),(YR-TW-3,arm_z-24),(YR-TW-46,arm_z+.1)]),p[0]-1.5,p[0]+1.5)-q
    acc+=[('Подвеска',diff(q,cyl(9,40,820).translate((p[0],p[1],0))),'paint_grey'),('Косынка подвески',gs,'paint_grey',(0,-10,-50))]; H_=2.75; T=Tr(p[0],p[1],LON_T+.05)
    acc.append(('Болт подвески',tf(cyl(19,H_-.5,0,c2=1)+box(8,8,3,at=(0,0,-3),a='ccl')+cyl(7.9,26,-26,n=16)+tf(fast.rod(8,1.25,21.1,c1=1),Tr(0,0,-47)),T),ZN,(0,0,60))); z=arm_z
    for k_,(n_a,f_) in enumerate(f3): acc.append((n_a,f_.tf(Tr(p[0],p[1],z)@Rx(180)),None,(0,0,-30-14*k_))); z-=f_.info['h']
for p in B63:
    y,z=p[1:]; acc+=[('Болт М8×60',b60.tf(frame((-W+.03,y,z),(1,0,0),(0,1,0))),None,(100,0,0)),('Втулка распорная',tf(tube(15,9,2.12),frame((-W-TW-.03,y,z),(-1,0,0))),ZN),('Гайка М8',n8_.tf(frame((-314.2,y,z),(-1,0,0),(0,1,0))),None,(-40,0,0))]
F.add(1,asm(*acc),I())
# ════════ батареи ════════
XP,YP,ZPL=165.,-36.,211.
def akb():
    """6СТ-132 с отдельными крышками элементов: моноблок, шесть банок с пробками, борны, свинцовые перемычки, два полюсных вывода у стороны −Y"""
    o=[]; L,Wd=513.,189.; zt=212.; m='plastic_black'
    c=ext(rect2(L-9,Wd-7,7),196,6)+ext(rect2(L-5,Wd-3,6),12,0)+hull(ext(rect2(L-9,Wd-7,7),1,176),ext(rect2(L,Wd,5),zt-182,182)) ; c=union(c,[B0(x-2,x+2,-Wd/2+1.7,Wd/2-1.7,10,182) for x in np.linspace(-200,200,6)],[B0(-L/2+2.4,L/2-2.4,y-2,y+2,10,182) for y in(-45,45)],[ext(rect2(222,96,8),Wd-3.4).rotate((90,0,0)).translate((0,Wd/2-1.7,113))])
    c=diff(c,ext(rect2(404,128,5),20,204),[ext(slot2(128,11,90,(s*(L/2-17),0)),40,190) for s in(-1,1)],[ext(slot2(128,3.5,90,(s*(L/2-5),0)),40,zt-1.6) for s in(-1,1)],[ext(rect2(20,110,4,(s*(L/2-1),0)),16,150) for s in(-1,1)]); o.append((c,m))
    cav=[B0(x-37,x+37,-81,81,14,192) for x in np.linspace(-198,198,6)]; o[0]=(diff(c,cav),m); pos,neg,sep=[],[],[]      # шесть банок с пакетами пластин: положительные, отрицательные, сепараторы
    for x in np.linspace(-198,198,6):
        for i in range(9): (neg if i%2==0 else pos).append(B0(x-34+i*7.9,x-34+i*7.9+(2.6 if i%2 else 2.2),-70,70,19,160)); (sep.append(B0(x-34+i*7.9+3.2,x-34+i*7.9+6.9,-72,72,19,163)) if i<8 else None)
        for L_,y in((neg,-36),(pos,36)): L_.append(B0(x-34,x+31.8,y-8,y+8,168,174)); L_+=[B0(x-34+i*7.9,x-34+i*7.9+2.4,y-6,y+6,159.9,168.1) for i in range(0 if L_ is neg else 1,9,2)]+[cyl(12,18.2,173.9,n=12).translate((x,y,0))]
    pri=[B0(x-30,x+30,y-3,y+3,14,18.98) for x in np.linspace(-198,198,6) for y in(-45,45)]
    lid,pl,ld=[],[],[]; px=66.; X=[(i-2.5)*px for i in range(6)]
    for i,x in enumerate(X):
        lid.append(hull(ext(rect2(64,124,4,(x,0)),2.4,204.02),ext(rect2(61,121,3,(x,0)),3.5,204.02))); lid.append(cyl(31,2.3,207.3,c2=.6).translate((x,0,0)))
        pl.append(tf(rev([(0,0),(12.5,0),(12.5,2.2),(10,3),(10,5),(7,6.6),(0,6.6)],20)-cyl(2.2,9,-1,n=8)-box(26,2.6,4,at=(0,0,4.6),a='ccl'),Tr(x,0,209.62)@Rz(30*i)))
        for y in(-1,1): ld.append(cyl(25,2.0,207.54,c2=.7,n=20).translate((x,y*36,0)))
    for i in range(5):
        y=36*(1 if i%2==0 else -1); ld.append(hull(ext(rect2(px+17,15,7,(X[i]+px/2,y)),3.6,208.6),ext(rect2(px+14,12,5.5,(X[i]+px/2,y)),1.6,212.0))); ld+=[cyl(11,1.4,213.4,c2=.4,n=16).translate((x,y,0)) for x in(X[i],X[i+1])]
    for sg,d in((1,19.5),(-1,17.9)): ld.append(rev([(0,207.54),(15,207.54),(15,212.6),(d/2,213),(d/2-.97,230.5),(d/2-1.7,231.3),(0,231.3)],24).translate((sg*XP,YP,0)))
    ld=split(union(ld)); top=lambda m: m.bounding_box()[5]; pol=sorted([m for m in ld if top(m)>225],key=lambda m:-m.bounding_box()[3]); br=[m for m in ld if top(m)<=225]
    for sg in(-1,1):
        T=frame((0,sg*(Wd/2-1.72),112),(0,sg,0),(-sg,0,0)); o.append((relief(label_fit('6СТ-132',190,46),T@Tr(0,16,0),.9),'label')); o.append((relief(label_fit('12V  132 А·ч',150,18),T@Tr(0,-26,0),.9),'label'))
    for sg,ic in((1,'plus'),(-1,'minus')): o.append((relief(icon2(ic,11),Tr(sg*(XP+36),YP+48,zt-.05)@Tr(0,-2,0),.7),'label_red' if sg>0 else 'label'))
    # разнос батареи снизу вверх: моноблок, опорные призмы, отрицательные полублоки, сепараторы, положительные полублоки, крышки элементов, перемычки и выводы, пробки
    return asm(('Моноблок',Part(o)),('Призма опорная',pri,'rubber',(0,0,215)),('Полублок отрицательных пластин',split(union(neg)),'solder',(0,0,228)),('Сепаратор',sep,'plastic_grey',(0,0,408)),('Полублок положительных пластин',split(union(pos)),'primer',(0,0,555)),
        ('Крышка элемента',split(union(lid)),'rubber',(0,0,565)),('Перемычка',br,'solder',(0,0,620)),('Вывод «плюс»',pol[0],'solder',(0,0,620)),('Вывод «минус»',pol[1],'solder',(0,0,620)),('Пробка',pl,'plastic_grey',(0,0,600)),low=[(box(512,188,211,at=(0,0,0),a='ccl'),m),(box(390,90,3,at=(0,0,211),a='ccl'),'solder')],kind='battery')
bt=akb(); YB=(-849.,-1040.); F.add(26,bt,[Tr(0,y,ZB) for y in YB],ex=(0,-498,100))
Z1=ZB+212.                                                              # верхняя кромка бортика батарей
# ════════ салазки ════════
SX=260.; RY=(-742.,-1090.); XROD=196.; YRr,YRf=-728.,-1160.
def slides():
    """салазки, сварные: две боковины (уголок с наделкой), задняя и передняя полки, щёки роликов, упоры батарей, проушины задних тяг"""
    t=2.5; sd,ch,lg,bs=[],[],[],[]; C=[hx(s*230,y,ZH,8.6) for s in(1,-1) for y in RY]+[hx(s*XROD,YRr,ZB+13,8.4,40) for s in(1,-1)]+[cyl(12,20,ZB-10,n=16).translate((x,-725,0)) for x in(-60,60)]
    up=pl([(-1138,ZB-.1),(-706,ZB-.1),(-706,ZB+22),(-790,ZB+22),(-815,ZB+36),(-1010,ZB+36),(-1035,ZB+22),(-1138,ZB+22)],[0,0,3,8,6,6,8,3])
    for s in(1,-1):
        X=lambda a,b: sorted((s*a,s*b)); sd.append(B0(*X(226,SX),-1138,-706,ZB-t,ZB)+YZ(up,*X(SX-t,SX)))
        for y in RY: ch.append(YZ(pl([(y-24,ZB-.5),(y+24,ZB-.5),(y+24,ZB-9),(y+13,ZH-11),(y-13,ZH-11),(y-24,ZB-9)],[0,0,3,9,9,3]),*X(228,231)))
        bs.append(on('yz',ext(strip2([(-752.8,ZB+16),(-752.8,ZB+1),(-737,ZB+1)],2.2,2),40)).translate((s*95-20,0,0)))
        for d in(-9.1,9.1): lg.append(YZ(CrossSection.batch_hull([rect2(22,2,0,(YRr,ZB)),circ2(17,(YRr,ZB+13))]),s*XROD+d-1.75,s*XROD+d+1.75))
    rr=B0(-SX,SX,-783,-706,ZB-t,ZB)+XZ(pl([(-SX,ZB-.1),(SX,ZB-.1),(SX,ZB+22),(SX-38,ZB+42),(-SX+38,ZB+42),(-SX,ZB+22)],[0,0,3,8,8,3]),-706-t,-706)
    fr=B0(-SX,SX,-1138,-1106,ZB-t,ZB)+XZ(pl([(-SX,ZB-.1),(SX,ZB-.1),(SX,ZB+22),(SX-30,ZB+22),(SX-46,ZB+13),(-SX+46,ZB+13),(-SX+30,ZB+22),(-SX,ZB+22)],[0,0,3,8,8,8,8,3]),-1138,-1138+t)
    L=[('Уголок задний',rr,PF,(0,90,0)),('Уголок передний',fr,PF,(0,-90,0))]+[('Уголок боковой',b,PF,(math.copysign(90,b.bounding_box()[0]),0,0)) for b in sd]+[('Щека ролика',b,PF,(math.copysign(90,b.bounding_box()[0]),0,-45)) for b in ch]+[('Проушина тяги',b,PF,(0,90,40)) for b in lg]+[('Упор батареи',b,PF,(0,90,50)) for b in bs]
    return asm(*seq(*[(n,diff(b,C),m,e) for n,b,m,e in L]))
F.add(36,slides(),I(),ex=(0,-1200,-130))
# ролики на пальцах 8×35 внутри неподвижных направляющих
pr=F.P(39); wr_=F.P(37); c4=F.P(38,hole_l=8); c4.proxy=None; RX0=231.15
rol=Part(diff(rev([(4.15,0),(9,0),(9,3),(14,3.6),(15.5,5),(15.5,19),(14,20.4),(9,21),(9,24),(4.15,24)],28),torus(23,2.2,3.4),torus(23,2.2,20.6)),'plastic_black')
for s in(1,-1):
    for y in RY:
        T=frame((s*227.95,y,ZH),(-s,0,0),(0,1,0)); F.add(39,pr,T,ex=(-s*90,-1200,-130)); F.add(48,rol,frame((s*RX0,y,ZH),(s,0,0)),ex=(s*35,-1200,-150)); F.add(37,wr_,frame((s*(RX0+24.05),y,ZH),(s,0,0)),ex=(s*85,-1200,-150)); F.add(38,c4,T@Tr(-4,0,-35+pr.info['hole']*1.3)@Rx(90),ex=(s*120,-1200,-150))
# задние стяжные тяги с барашками — принадлежность «салазок в сборе»
wing=fast.nut(8,1.25,kind='wing'); ztop=Z1+2.6
def rrod():
    zt=ztop+26-ZB; e=diff(tf(cyl(19,14,-7,c=1),Ry(90)),tf(cyl(8.4,20,-10),Ry(90))); return union(e,cyl(8,zt-13-40,8),tf(fast.rod(8,1.25,42),Tr(0,0,zt-13-42)))
ra=[]
for s in(1,-1):
    T=Tr(s*XROD,YRr,ZB+13); Tp=T@Ry(90*s)@Tr(0,0,10.9); ra+=[('Тяга задняя',tf(rrod(),T),ZN),('Палец 8×26',fast.clevis(8,26).tf(Tp),None,(s*45,0,0)),('Шплинт',fast.cotter(2,16,hole_l=8).tf(Tp@Tr(-4,0,-26+2.6)@Rx(90)),None,(-s*30,0,0)),('Гайка-барашек',wing.tf(Tr(s*XROD,YRr,ztop+.05)@Rz(65)),None,(0,0,60))]
F.add(35,asm(*ra),I(),ex=(0,-1200,-130))
# ════════ рамка-прижим ════════
def clampf():
    t=2.5; y0,y1=-1137.4,-751.6; xo=SX-.6; z=Z1+.1; o=[]
    out=rect2(2*xo,y1-y0,5,(0,(y0+y1)/2)); inn=rect2(2*xo-34,y1-y0-34,6,(0,(y0+y1)/2))+pl([(-150,y0+9),(150,y0+9),(163,y0+20),(163,y1-20),(150,y1-9),(-150,y1-9),(-163,y1-20),(-163,y0+20)]); wide=[rect2(150,1000,0,(s*xo,(y0+y1)/2)) for s in(1,-1)]; flg=out-inn+((out-rect2(2*xo-46,y1-y0-30,6,(0,(y0+y1)/2)))^(wide[0]+wide[1])); o.append(ext(flg,t,z)); o.append(ext(out-rect2(2*xo-2*t,y1-y0-2*t,3,(0,(y0+y1)/2)),24+t,z-24))
    fork=lambda: ext((rect2(33,30,0,(0,6))+circ2(14.5,(-9.25,21))+circ2(14.5,(9.25,21)))-slot2(40,9.2,90,(0,28.)),4,-1.5)
    fk=[tf(fork(),Tr(s*XROD,YRr-15.5,z)) for s in(1,-1)]+[tf(fork(),Tr(s*XROD,YRf+15.5,z)@Rz(180)) for s in(1,-1)]          # вилки под тяги, приварены встык к рамке
    b=union(o); cutb=B0(-xo+t,xo-t,y0+t,y1-t,z-30,z-.001); b=diff(b,cutb); return asm(*seq(('Рамка',b,PF,None),*[('Вилка',diff(f,cutb),PF,(0,55 if f.bounding_box()[1]>-900 else -55,0)) for f in fk]))
F.add(50,clampf(),I(),ex=(0,-1160,47))
# ════════ откидные направляющие (подняты), планка, растяжки ════════
YO,YI=YH-18,YH+18; ZE=ZH+R_+17
def rail():
    t=2.4; x0,x1=232.,264.3; web=CrossSection.batch_hull([circ2(36,(YH,ZH)),rect2(36,10,5,(YH,ZE-5))]); s=YZ(web,x1-t,x1)
    f=pl([(ZH+1,0),(ZE-2,0),(ZE-2,x1-x0-10),(ZE-12,x1-x0),(ZH+14,x1-x0),(ZH+1,x1-x0-12)],[0,0,3,4,4,4])
    for y in(YO,YI-t):
        s=s+tf(ext(f,t),np.array([[0,-1,0,x1],[0,0,-1,y+t],[1,0,0,0],[0,0,0,1.]]))
    tab=[tf(cyl(18,t),frame((x0+2,YI,z),(0,-1,0))) for z in(ZH+50,)]; return diff(union(s,tab),hx(x1,YH,ZH,8.6),hx(x1,*RR,8.6),hx(x1,YH,ZH+192,9))
rl=Part(rail(),PF); eR=(0,-1460,-130); F.skip(41,'ASM',of=[42,43,44]); F.add(42,rl,I(),ex=eR); F.add(43,mx(rl),I(),ex=eR)
def strap44():
    z0,z1=742.+DH,772.+DH; t=2.4; y=YO-.05; s=B0(-256,256,y-t,y,z0,z1)+B0(-226,226,y-.01,y+9,z0,z0+t)+B0(-226,226,y-.01,y+9,z1-t,z1); s=diff(s,tf(cyl(9,20,-10),frame((0,y,757+DH),(0,1,0))),[YZ(pl([(y+9.1,z0-1),(y+9.1,z1+1),(y+2,z1+1),(y+2,z0-1)]),*sorted((k*226.1,k*217))) for k in(1,-1)])
    return named(Part([(s,PF),(beads([([(k*234,y+.03,z),(k*254,y+.03,z)],(0,-1,1 if z>750+DH else -1)) for k in(1,-1) for z in(z0,z1)],[s],2.4),'steel_dark')]),'Планка')
F.add(44,strap44(),I(),ex=eR)
d_=np.linalg.norm(RR-A_); a_=(L19**2-L22**2+d_**2)/(2*d_); h_=math.sqrt(L19**2-a_**2); u_=(RR-A_)/d_; n_=np.array([-u_[1],u_[0]]); J=min((A_+u_*a_+k*n_*h_ for k in(1,-1)),key=lambda p:p[1])
def link(P,Q,x0,x1,t=2.2,ends=(8.6,8.6)):
    """растяжка: полоса с закруглёнными концами и продольным зигом"""
    P,Q=np.array(P),np.array(Q); d=(Q-P)/np.linalg.norm(Q-P); a=math.degrees(math.atan2(d[1],d[0])); L=np.linalg.norm(Q-P); s=ext(slot2(L+18,18,0,(L/2,0)),x1-x0); s=diff(s,[cyl(e,10,-5,n=20).translate((x,0,0)) for e,x in zip(ends,(0,L)) if e])
    return tf(s,frame((x0,P[0],P[1]),(1,0,0),(0,d[0],d[1])))
# нижняя — на стенке ящика, верхняя — на направляющей; между собой склёпаны
X19=(266.45,268.75-1.1); l22=link(RR,J,264.4,266.4,ends=(8.6,6.1)); l19=link(A_,J,X19[0],X19[1],ends=(8.6,0)); rv=tf(cyl(6,4.4,-.0),frame((264.4-1.4,J[0],J[1]),(1,0,0)))+tf(cyl(11,1.5,c=.5),frame((264.4-1.45,J[0],J[1]),(1,0,0)))
p19=asm(('Растяжка',l19-rv,ZN),('Заклёпка шарнира',rv,ZN,(-30,0,0))); p22=Part(l22,ZN)
for s,S_ in((1,lambda p:p),(-1,mx)): F.add(33,S_(p19),I(),ex=(0,-955,-15)); F.add(40,S_(p22),I(),ex=(0,-1430,-30))
pn=fast.clevis(8,10.4,dk=13,k=1.9); w8=F.P(15); ct=F.P(14,hole_l=8); ct.proxy=None      # усики разводятся поперёк пальца
def pinset(s,x,y,z,xw,e,rot=0,k=1):
    """палец головкой наружу (x — плоскость под головкой), шайба на xw, шплинт"""
    T=frame((s*x,y,z),(s,0,0),(0,math.cos(math.radians(rot)),math.sin(math.radians(rot)))); g=lambda d:(e[0]+s*d,e[1],e[2]); F.add(34,pn,T,ex=g(55*k)); F.add(15,w8,frame((s*xw,y,z),(-s,0,0)),ex=g(-60*k)); F.add(14,ct,T@Tr(-4,0,-10.4+2.6)@Rx(90),ex=g(-95*k))
for s in(1,-1):
    pinset(s,266.8,YH,ZH,261.85,eR,90); pinset(s,266.45,*RR,261.85,(0,-1450,-60),90); pinset(s,W+TW+.02,*A_,X19[0]-.05,(0,-780,0),20)
# ════════ рычаги, тяги, барашки передние ════════
ZL=694.+DH; XL=210.; ZK=ZB-2.6
def lever():
    y0,y1=-1171.,-1149.; t=5.; b=YZ(pl([(y0,ZK-8),(y1,ZK-8),(y1,ZL+11),(y0,ZL+11)],[0,0,10,10]),XL,XL+t); foot=ext(pl([(XL+t,y0),(XL+t,y1),(XL-8,y1),(XL-14,-1112),(XL-44,-1112),(XL-52,-1124),(XL-52,y0+8),(XL-44,y0)],[0,0,4,4,8,6,6,6]),t,ZK-5.1); foot=foot^B0(XL-60,XL+t,y0,-1100,ZK-6,ZK)
    b=b^B0(0,300,-1300,-1000,ZK-5.1,900); tab=ext(strip2([(XL+t-.1,-1157),(XL+36,-1157),(XL+46,-1161),(XL+46,-1172)],3.5,6),20,618+DH); tab=tab^on('xz',ext(rect2(60,20,4,(XL+20,628+DH)),60)).translate((0,-1130,0)); H=[hx(XL,-1160,ZL,8.6),hx(XL,-1160,ZL-26,8.6)]; return asm(*seq(('Рычаг',diff(union(b,foot),H),ZN,None),('Упор',diff(tab,H),ZN,(50,0,0))))
lv=lever(); F.add(45,lv,I(),ex=(20,-1800,-80)); F.add(47,mx(lv),I(),ex=(-20,-1730,-160))
def frod():
    zt=ztop+30; P=round_path([(XROD,YRf,zt-41),(XROD,YRf,ZL),(XL+5+1.6+7.5,YRf,ZL)],[0,11,0]); q=pipe(P,8,r=0)+tf(fast.rod(8,1.25,42),Tr(XROD,YRf,zt-42)); return Part(q-tf(cyl(2.1,20,-10,n=10),frame((XL+5.05+3.8,YRf,ZL),(0,1,0))),ZN)
rd=frod(); xw=XL+5.05
for s,m,e in((1,lambda p:p,(0,-1690,-185)),(-1,mx,(0,-1800,-110))):
    F.add(46,m(rd),I(),ex=e); F.add(49,wing,Tr(s*XROD,YRf,ztop+.05)@Rz(25*s+90*(s<0)),ex=(e[0],e[1],e[2]+75)); T=frame((s*xw,YRf,ZL),(s,0,0),(0,1,0)); F.add(15,w8,T,ex=(s*45,e[1]-60,e[2]-20)); F.add(14,ct,T@Tr(-4,0,1.6+2.2)@Rx(90),ex=(s*75,e[1]-60,e[2]-20))
# ════════ провода ════════
D=12.; ZC=ZB+ZPL+2.2+0.05                                               # низ клемм
def term(pol,x,y,cab): return frame((x,y,ZC),(0,0,1),cab)
YP1,YP2=YB[0]+YP,YB[1]+YP; tP,tM=bat_term('+',D,bolt=False),bat_term('-',D,bolt=False); zc=ZC+8.5
def wframe(p,T): return T@p.info['wire']
T2p,T2m=term('+',XP,YP2,(-1,0,0)),term('-',-XP,YP2,(1,0,0)); c1=np.array([.45,-1,0]); c1/=np.linalg.norm(c1); T1p,T1m=term('+',XP,YP1,tuple(c1)),term('-',-XP,YP1,(-c1[0],c1[1],0))
lug=ring_term(8,D); MS=port(59,'масса',F.base)[0]; mp=MS[:3,3]
def cable(P,D,col): return Curve(P,30.) 
E30=(60,-330,-900); E31=(-60,-330,-640); E34=(-290,-60,-640); E35=(-60,-60,-560)
def trimw(q,L):
    """провод, подрезанный по телам наконечников L"""
    c=[b for p in L for b,_ in p.bodies]; o=[]
    for b,m in q.bodies: k=diff(b,c); o.append((max(k.decompose(),key=lambda x:x.volume()),str(m)))
    return Part(o)
def full(ends,P,col):
    """провод с наконечниками: ends — [(деталь, рамка)|None]×2, P — промежуточные точки"""
    nm_=lambda p: 'Клемма' if 'bolt' in p.info else 'Наконечник'; w=[T@p.info['wire'] for p,T in ends]; a,b=[(q[:3,3]+q[:3,2]*.05,q[:3,3]+q[:3,2]*22) for q in w]; q=wire([a[0],a[1],*P,b[1],b[0]],D,col,(None,None),24.)
    return asm(('Провод',trimw(q,[p.tf(T) for p,T in ends])),*[(nm_(p),p.tf(T),None,tuple(-w_[:3,2]*60)) for (p,T),w_ in zip(ends,w)],low=q.low)
r10=ring_term(10,D,'red'); TE=frame((212,-606,GZ-6),(0,0,1),(-1,0,0))
c31=full([(tP,T2p),(r10,TE)],[(GX+26,YP2+45,829),(GX+9.5,YP2+130,GZ+1),(GX+9.5,-700,GZ),(GX+9.5,-632,GZ),(GX+32,-606,GZ+1)],'red'); F.add(55,c31,I(),ex=E31)
Tms=frame(mp+(0,-.05,0),(0,-1,0),(-1,0,0)); c30=full([(tM,T2m),(lug,Tms)],[(-60,YP2+20,827),(GX-9.5,-890,GZ+1),(GX-9.5,-700,GZ),(GX-9.5,-600,GZ),(GX+18,-553,GZ)],'black'); F.add(52,c30,I(),ex=E30)
bw=F.P(54); F.add(54,bw,frame(mp+(0,-.05-lug.info['h']-.05,0),(0,-1,0)),ex=(E30[0],E30[1]-60,E30[2])); F.add(53,F.P(53),frame(mp+(0,-.1-lug.info['h']-bw.info['h'],0),(0,-1,0)),ex=(E30[0],E30[1]-85,E30[2]))
# стяжные болты клемм: у «плюс» и «масса» под гайку надет плоский наконечник провода-перемычки
bl=F.P(29); w8t=F.P(57); n8=F.P(58); bolts=[]
def bolt_dir(p,T,k):
    """рамка у ушек клеммы: +Z наружу; k=±1 — сторона"""
    q=T@p.info['bolt']; c=q[:3,3]-q[:3,2]*8.5; z=q[:3,2]*k; return c,z
tl=math.radians(38); LUG={}
for nm,p,T,sx,e in(('p',tP,T2p,1,E31),('m',tM,T2m,-1,E30)):
    c,z=bolt_dir(p,T,1 if (T@p.info['bolt'])[1,2]<0 else -1); F.add(29,bl,frame(c+z*8.55,z),ex=tuple(np.array(e)+z*70)); z=-z; g=lambda k: tuple(np.array(e)+z*k); h=8.55
    F.add(57,w8t,frame(c+z*(h+lug.info['h']+.05),z),ex=g(75)); LUG[nm]=frame(c+z*h,z,(sx*math.cos(tl),0,math.sin(tl))); F.add(58,n8,frame(c+z*(h+lug.info['h']+.1+w8t.info['h']),z),ex=g(105))
for p,T,e in((tP,T1p,E34),(tM,T1m,E35)):
    c,z=bolt_dir(p,T,-1 if (T@p.info['bolt'])[1,2]<0 else 1); F.add(29,bl,frame(c+z*8.55,z),ex=tuple(np.array(e)+z*70))
def jump(T1,p,TL,s):
    a=wframe(p,T1); b=TL@lug.info['wire']; A,B=a[:3,3]+a[:3,2]*.05,b[:3,3]+b[:3,2]*.05; return [A,a[:3,3]+a[:3,2]*24,(s*223,YP1-75,zc+20),(s*226,(YP1+YP2)/2-22,zc+31),b[:3,3]+b[:3,2]*18,B]
J34,J35=jump(T1p,tP,LUG['p'],1),jump(T1m,tM,LUG['m'],-1)
def sheath(P,col):
    C=Curve(P,26.); w=wire(P,D,col,(None,None),26.); T=C.frame(C.L*.5) if hasattr(C,'frame') else None; return w,T
fuse_=lambda p: union([b for b,_ in p.bodies])
w34,T34=sheath(J34,'red'); F.add(59,asm(('Провод',Part(diff(w34.bodies[0][0],fuse_(tP.tf(T1p)),fuse_(lug.tf(LUG['p']))),w34.bodies[0][1])),('Кольцо',diff(tf(tube(D+3,D-.4,16,-8,c=.8),T34),w34.bodies[0][0]),'plastic_black'),low=w34.low),I(),ex=E34); F.add(60,tP,T1p,ex=E34); F.add(61,lug,LUG['p'],ex=E34)
w35,_=sheath(J35,'black'); F.add(62,asm(('Провод',trimw(w35,[tM.tf(T1m),lug.tf(LUG['m'])])),('Клемма',tM.tf(T1m),None,tuple(-(T1m@tM.info['wire'])[:3,2]*60)),('Наконечник',lug.tf(LUG['m']),None,tuple(-(LUG['m']@lug.info['wire'])[:3,2]*60)),low=w35.low),I(),ex=E35)
# втулка уплотнительная в задней стенке, два провода
g0=rev([(0,-7),(20,-7),(23,-5),(23,-.85),(18.9,-.85),(18.9,.85),(23,.85),(23,4),(19,7),(0,7)],36); g0=diff(g0,[cyl(D+.1,30,-15).translate((x,0,0)) for x in(-9.5,9.5)],[box(16,.8,30,at=(sx*22,0,0),a='ccc') for sx in(1,-1)])
TG=frame((GX,YR-TW/2,GZ),(0,1,0),(1,0,0))
def chan55():
    """канал Ø3,5 во втулке под провод катушки выключателя АКБ (рис. 55, строка 58) — по его оси"""
    try: w=max((q for _,_,m in placed(55,58,F.base@TG) for q in (m^box(60,60,22,at=(0,0,0),a='ccc')).decompose()),key=lambda q:q.volume())
    except (FileNotFoundError,ValueError): return cyl(3.5,30,-15,n=12).translate((-2.5,15.,0))
    P=[]
    for z in np.arange(-9.6,9.7,1.6):
        L=w.slice(float(z)).decompose()
        if L: b=max(L,key=lambda q:q.area()).bounds(); P.append(((b[0]+b[2])/2,(b[1]+b[3])/2,float(z)))
    P=np.array(P); return pipe([P[0]*1.5-P[1]*.5,*P,P[-1]*1.5-P[-2]*.5],3.5)
g0=diff(g0,chan55()); F.add(32,Part(g0,'rubber'),TG,ex=(0,-140,0))
# предохранитель ПР-117: вставка в открытом держателе на задней стенке (держатель отдельной строкой не дан)
fu=fuse_link('cyl',30); fb=fu.bbox(); TF=frame((-35,YR-TW-.05,832),(0,-1,0),(1,0,0)); 
zf=8+5.; BR='plastic_brown' if 'plastic_brown' in MATS else 'plastic_black'; o=[('Колодка держателя',diff(ext(rect2(74,20,4),8),[cyl(5.2,20,-5,n=14).translate((x,0,0)) for x in(-28,28)],[rev([(0,8.2),(5.1,8.2),(2.6,5.2),(0,5.2)],20).translate((x,0,0)) for x in(-28,28)],[tf(fast.tap(4,.7,8),Tr(x,0,8.05)@Rx(180)) for x in(-18,18)],box(32,3,3,at=(0,0,6),a='ccl')),BR),('Плавкая вставка',fu.tf(Tr(-12.5,0,zf)@Ry(90)),None,(0,0,70))]
sc4,sc5,nu5=fast.screw(4,7,head_='pan'),fast.screw(5,16,head_='csk'),fast.nut(5)
for s in(1,-1):
    ct_=on('yz',ext(strip2([(-4.4,zf+3.6),(-3.3,zf+1.6),(-3.6,zf),(-2.2,8.4),(2.2,8.4),(3.6,zf),(3.3,zf+1.6),(4.4,zf+3.6)],.7,1),6)).translate((s*10-3,0,0))+(box(22,8,.9,at=(s*18,0,8.02),a='ccl')-cyl(4.3,4,7,n=14).translate((s*18,0,0))-cyl(6,4,7,n=14).translate((s*28,0,0)))
    o+=[('Контакт держателя',ct_,'brass',(0,0,30)),('Винт М4',sc4.tf(Tr(s*18,0,8.95)),None,(0,0,50)),('Винт М5',sc5.tf(Tr(s*28,0,8.05)),None,(0,0,55)),('Гайка М5',nu5.tf(frame((s*28,0,-TW-.1),(0,0,-1))),None,(0,0,-30))]
F.add(24,asm(*o),TF,ex=(0,-240,60))
# ════════ порты ════════
Te=c31.info.get('ends'); F.port('плюс',TE,'свободный наконечник силового провода «+» АКБ (отверстие М10) за задней стенкой ящика — к выключателю батарей',d=10); F.port('масса',MS,'наконечник провода «−» АКБ на болте М8 правого лонжерона',d=8)
F.port('предохранитель',[TF@Tr(s*18,0,8.95) for s in(1,-1)],'винты М4 держателя предохранителя ПР-117',d=4); F.port('втулка проводов',frame((GX,YR,GZ),(0,1,0),(1,0,0)),'выход проводов из ящика'); F.port('ящик',Tr(0,(YR+YF)/2,ZT),'верх ящика')
F.view=dict(dir='-135,35.26',ex=1.0,crop=(0,.28,1,1))
F.notes+=['Рис. 57: по таблице пальцев 6, шайб и шплинтов по 8, а на чертеже шарниров больше — средний шарнир растяжек 19–22 принят клёпаным; окно в дне, упоры и перемычка направляющих сняты с чертежа',
 'Рис. 57: ящик 541×528, высота 305 мм: дно на Z=557 — откидные направляющие, опущенные наружу, проходят над нижней кромкой люка (Z=550) и поясом боковины, верх на 3 мм ниже настила; по пропорциям чертежа высота была бы около 335 мм — под полом она не помещается',
 'Рис. 57: растяжки 225 и 237,5 мм — складываются внутрь ящика и держат направляющую горизонтально; средний шарнир при повороте не задевает направляющую',
 'Рис. 57: батареи включены параллельно (12 В, лампы и генератор 28.3771 на 12 В) — так сходятся 4 болта, 2 гайки и 2 зубчатые шайбы каталога; подвески к балке 62, болты к балке 63 (вошли в строку 1), держатель предохранителя и задние барашки салазок (вошли в строку 35) приняты без источника',
 'Рис. 57: втулка проводов стоит в задней стенке, а не в правой, как на чертеже: справа к ящику вплотную прилегает консоль рис. 59; выключатели «−» и «+» со схемы battery_box.jpg в таблице рис. 57 не записаны (выключатель 1302.3737 — рис. 51)',
 'Рис. 57: батарея 6СТ-132 разбирается: моноблок, опорные призмы, полублоки пластин, сепараторы, крышки элементов, перемычки, выводы, пробки; число пластин в банке (9) принято']
F.save()
