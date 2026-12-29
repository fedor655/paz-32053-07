"""Рис. 30 — подвеска передняя: рессоры, крышки кронштейнов, буферы, стремянки, амортизаторы."""
import sys,os; sys.path.insert(0,os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from registry import *; from layout import *
from rot import spring
import sdf
F=Fig(30); S=SPR_F; xf,xr=S['front'][0],S['rear'][0]; xc=(xf+xr)/2; Ls=xf-xr; ZS=S['front'][2]; top=S['top']; t,w=S['t'],S['w']; Y0=LON_Y
# ── рессора: осевые линии листов (ось X, y=0) ──
XB,XE=560.,805.                                           # парабола до ±XB, плавный переход к горизонтальным концам от ±XE
_c=(ZS-top)/(XB**2+XB*(XE-XB))
def zc(x):
    """верх коренного листа"""
    a=np.abs(x); u=np.clip((a-XB)/(XE-XB),0,1); return top+_c*(np.minimum(a,XB)**2+2*XB*(XE-XB)*(u-u*u/2))
def slope(x): a=np.abs(x); return np.sign(x)*2*_c*np.minimum(a,XB)*(1-np.clip((a-XB)/(XE-XB),0,1))
def curve(k,x0,x1,n=41):
    """средняя линия листа k (1…9): эквидистанта вниз от верха коренного"""
    x=np.linspace(x0,x1,n); m=slope(x); q=np.sqrt(1+m*m); d=t*(k-.5); return np.stack([x+m/q*d,0*x,zc(x)-d/q],1)
def leaf(k,L,ends='cut'):
    P=curve(k,-L/2,L/2); s=sweep(P,rect2(t-.15,w,1.2),up=(0,0,1)); h=L/2; pl=poly2([(-h-3,-w/2+16),(-h+26,-w/2-1),(h-26,-w/2-1),(h+3,-w/2+16),(h+3,w/2-16),(h-26,w/2+1),(-h+26,w/2+1),(-h-3,w/2-16)],3)
    return s^ext(pl,600,top-300) if ends=='cut' else s
END=48.0; LL=[0,1710,1710,1500,1240,1100,920,690,540,380]
hole_c=cyl(12.4,400,top-200)
def main_leaf(k):
    """листы 1 и 2: концы отогнуты под 90° — первый вверх, второй вниз"""
    P=curve(k,-Ls/2-END,Ls/2+END,57); r=14; e=[]
    for q,d in((P[0],-1),(P[-1],1)):
        a=P[1] if d<0 else P[-2]; e.append((q,unit(q-a)))
    up=1 if k==1 else -1; n=lambda u: np.array([-u[2],0,u[0]])*(1 if u[0]>0 else -1)
    h=44 if k==1 else 33; A=P[0]+n(e[0][1])*up*h; B=P[-1]+n(e[1][1])*up*h; path=round_path(np.vstack([A,P,B]),[0]+[r]+[0]*(len(P)-2)+[r]+[0]); return sweep(path,rect2(t-.15,w,1.2),up=(1,0,0))
leaves=[None,main_leaf(1),main_leaf(2)]+[leaf(k,LL[k]) for k in range(3,10)]
CLIP=((-655,3),(-372,6),(372,6),(655,3))                 # хомуты: место по X и лист, к которому приклёпан (по чертежу и виду сбоку)
def clipT(x): return Tr(x,0,zc(x))@Ry(-math.degrees(math.atan(slope(x))))      # рамка на верху коренного листа, +Z по нормали
def cs_riv(k): u=-t*(k-1); return rev([(0,u),(8.4,u),(8.4,u-.6),(5,u-4),(5,u-t-1),(0,u-t-1)],20)      # отверстие под потайную заклёпку хомута
RC=[(dx,dy) for dx in(-24,24) for dy in(-24,24)]                               # заклёпки чашек
cutL={k:[hole_c] for k in range(1,10)}
for x,k in CLIP: cutL[k].append(tf(cs_riv(k).scale((1.02,1.02,1)),clipT(x)))
for k in(1,2): cutL[k]+=[cyl(8.2,120,ZS-80,n=16).translate((x+dx,dy,0)) for x in(xf,xr) for dx,dy in RC]
leaves=[None]+[diff(leaves[k],cutL[k]) for k in range(1,10)]
# принадлежности рессоры (строка «в сборе»): хомуты с болтами и распорными втулками, чашки концов, заклёпки
bare=lambda p: Part([(b,str(m)) for b,m in p.bodies],low=p.low,proxy=p.proxy)      # деталь библиотеки без её внутренних имён: имя даёт сборка
def clip(x,k):
    """хомут, приклёпанный снизу к листу k; сверху щёки стянуты болтом через распорную втулку"""
    T=clipT(x); hh=t*k+2.8; sg=1 if x>0 else -1; q=w/2+3.5; U=strip2([(-q,24),(-q,-hh),(q,-hh),(q,24)],5,4); U=ext(U,30,-15); U=on('yz',U)^on('yz',ext(rect2(w+30,400),30,-15)); ear=tf(cyl(30,w+30,-(w+30)/2),frame((0,0,12),(0,1,0)))+box(40,w+30,200,at=(0,0,12),a='cch'); U=U^ear
    U=diff(U,tf(cyl(8.6,w+30,-(w+30)/2,n=20),frame((0,0,14),(0,1,0))),cyl(10.2,20,-hh-10,n=20)); u=-t*(k-1)-.1; rv=rev([(0,u),(8.2,u),(8.2,u-.5),(5,u-3.9),(5,-hh-2.55),(8.5,-hh-2.55),(8.3,-hh-4.5),(5.5,-hh-7.5),(0,-hh-8)],20)
    return [('Хомут',Part(U,'steel_dark').tf(T),None,(sg*60,0,-70)),('Втулка распорная хомута',Part(tube(15,9,w+1.8,-(w+1.8)/2),'steel_dark').tf(T@frame((0,0,14),(0,1,0))),None,(sg*60,0,60)),
        ('Болт хомута',bare(fast.bolt(8,95,b=22)).tf(T@frame((0,w/2+6.1,14),(0,1,0))),None,(sg*60,115,60)),('Гайка хомута',bare(fast.nut(8)).tf(T@frame((0,-w/2-6.1,14),(0,-1,0))),None,(sg*60,-60,60)),('Заклёпка хомута',Part(rv,'steel_dark').tf(T),None,(sg*60,0,-110))]
def cup(sg):
    """штампованная чашка конца рессоры: дно 4 мм и два борта со скруглёнными углами; дно при z=0, борта вверх"""
    s=box(66,84,30,a='ccl')-box(90,76,40,at=(0,0,4),a='ccl'); s=s^tf(ext(poly2([(-33,-20),(33,-20),(33,30),(-33,30)],14),100,-50),Rx(90)); return drill(s,[(dx,dy,0) for dx,dy in RC],8.2)
IT=[]
for x,k in CLIP: IT+=clip(x,k)
rvc=rev([(0,7.4),(5,7),(7,5.2),(7.2,4.2),(4,4.2),(4,-2*t-4.2),(7.2,-2*t-4.2),(7,-2*t-5.2),(5,-2*t-7),(0,-2*t-7.4)],20)      # заклёпка сквозь обе чашки и листы 1 и 2
for x in(xf,xr):
    sg=1 if x>0 else -1; T=Tr(x,0,ZS); IT+=[('Чашка верхняя',cup(1),'steel_dark',(sg*60,0,60),T@Tr(0,0,.1)),('Чашка нижняя',cup(-1),'steel_dark',(sg*60,0,-60),T@Tr(0,0,-2*t-.1)@Rx(180)),('Заклёпка чашек',rvc,'steel_dark',(sg*60,0,105),[T@Tr(dx,dy,0) for dx,dy in RC])]
acc=asm(*IT)
for s in(1,-1):
    with F.sub(Tr(0,s*Y0,0)):
        F.add(8,acc)
        for k in range(1,10): F.add(8+k,leaves[k],mat='spring',ex=(0,0,-13.0*(k-1)))
# ── центровой болт ──
Lc=9*t; cb=fast.bolt(12,Lc+9,head_='cyl',b=24,mat='steel_dark'); cn=fast.nut(12,kind='low',mat='steel_dark')
for s in(1,-1): F.add(32,cb,frame((0,s*Y0,top-Lc),(0,0,-1)),ex=(0,0,-190)); F.add(29,cn,Tr(0,s*Y0,top),ex=(0,0,75))
# ── опоры рессор и крышки ──
rivp=[cyl(16,3.6,-.1,n=16).translate((dx,dy,0)) for dx,dy in RC]                 # выемки под головки заклёпок чашек
def rub(h): return diff(rub0(h),rivp)
def rub0(h): return hull(ext(rect2(70,68,6),h-14),ext(rect2(70,68,6),1,0))+ext(rect2(56,54,6),h,0)+hull(ext(rect2(70,68,6),1,h-15),ext(rect2(58,56,6),1,h-9))
hl,hu=SPR_BR['cav']-2*t-4.2,SPR_BR['cav']-4.2; rl,ru=Part(rub(hl),'rubber'),Part(rub(hu)-cyl(18,8,hu-7),'rubber'); fz=SPR_BR['face']; lug=SPR_BR['lugs']
def cover(front):
    """крышка кронштейна: литое корытце с выпуклым гладким дном и тремя ушками; внутри опорные рёбра, на них лежит нижняя опора; плоскость разъёма z=0, вниз"""
    a,b=SPR_BR['x_front' if front else 'x_rear']; wy=SPR_BR['wy']; dep=SPR_BR['cav']+fz; cx,lx=(a+b)/2,b-a; R_=lambda dx,dy,r,h,z: ext(rect2(lx+dx,2*wy+dy,r,(cx,0)),h,z)
    s=union(R_(16,16,12,dep+4,-dep-4),hull(R_(16,16,12,1,-dep-4),R_(4,4,14,1,-dep-11),R_(-22,-22,16,1,-dep-16)),[hull(cyl(29,15,-15).translate((x,y,0)),box(34,10,15,at=(x*.85,math.copysign(wy+2,y),-15),a='ccl')) for x,y in lug])
    pocket=hull(R_(0,0,8,1,-dep-1),R_(-6,-6,9,1,-dep-6),R_(-26,-26,10,1,-dep-10)); ribs=[box(6,2*wy+4,20,at=(cx+q,0,-dep),a='cch') for q in(-lx*.25,0,lx*.25)]+[box(lx+4,6,20,at=(cx,q,-dep),a='cch') for q in(-22,22)]
    s=diff(s,R_(0,0,8,dep+1,-dep),pocket-union(ribs),box(60,2*wy,dep+1,at=((a if front else b),0,-dep),a='ccl'))      # со стороны рессоры корытце открыто
    return drill(s,[(x,y,0) for x,y in lug],13.5)
w12=fast.spring_washer(12); cf,cr=cover(True),cover(False)
for s in(1,-1):
    for (row,part,x,ue) in((31,cf,xf,1),(3,cr,xr,-1)):
        P=part if s>0 else part.mirror((0,1,0)); c=Tr(x,s*Y0,ZS)
        F.add(row,P,c@Tr(0,0,fz),mat='cast_iron',ex=(0,0,-95)); F.add(4,rl,c@Tr(0,0,-2*t-4.1)@Rx(180),ex=(0,0,-55)); F.add(6,ru,c@Tr(0,0,4.1),ex=(0,0,55))
        F.bolt_up([c@Tr(a,s*b,fz-15)@Rx(180) for a,b in lug],0,top=[(2,w12),1],ex=(0,0,-110))
up_=ext(rect2(62,70,5),8.5)+ext(rect2(50,58,4),11)
for s in(1,-1): F.add(30,up_,frame((xf+SPR_BR['x_front'][1]-.1,s*Y0,ZS+4),(-1,0,0),(0,0,1)),mat='rubber',ex=(60,0,0))
# ── кронштейн амортизатора нижний, накладка с буфером, стремянки ──
P59=port(59,'амортизатор передний верх')        # задние торцы втулок рамы (левая, правая), +Z назад, к амортизатору: все четыре пальца стоят вдоль машины, амортизатор — позади кронштейнов
bx_,by_,bz_=SHOCK_F['bot']; H16=20.0; yb_=by_-Y0; x16=bx_+36.5        # нижняя проушина; задний торец бобышки кронштейна 16
def br16():
    """кованый кронштейн 16 (чертёж 30): плита 99×78 лежит на рессоре между ветвями стремянок, в середине окно под гайку центрового болта; у наружного края — бобышка пальца вдоль машины; рука к ней обходит снаружи заднюю ветвь стремянки"""
    dx,dy=S['ub']; zt=top+H16+.1; R=frame((x16,yb_,bz_),(-1,0,0)); V=frame((x16+29.5,yb_,bz_),(1,0,0))
    s=sdf.sunion(sdf.sprism((99,78,8),H16+4,top-2),sdf.sprism([(46,20),(46,36),(26,42),(-10,57),(-48,69),(-57,68),(-47,48),(-47,20)],H16+1.5,top-2,r=4),sdf.scyl(47,29.5,r=1.5).tf(V@Rx(180)),sdf.ssweep([(x16+12,yb_-6,bz_),(-60,67,501),(-44,59,495),(-24,46,487),(-10,28,483)],[(43,22,7),(42,19,7),(37,21,7),(27,24,7),(18,20,5)],up=(0,0,1),r=20),k=7)
    s=s.face(R,D=60).face(V,D=36).cut(*[cyl(21,300,350).translate((x,y,0)) for x in(-dx,dx) for y in(-dy,dy)],box(156,97,90,at=(0,0,zt),a='ccl'),box(400,400,60,at=(0,0,top+.1),a='cch'),leaves[1].translate((0,0,.12)),cyl(25,60,top-5),tf(rev([(0,-20),(12.75,-20),(12.75,-.1),(9.3,27.7),(9.3,60),(0,60)]),frame((x16,yb_,bz_),(1,0,0))))
    return s.cast(res=1.4)
b16=br16(); b16m=b16.mirror((0,1,0))
F.add(28,b16,Tr(0,Y0,0),mat='forged',ex=(0,0,120)); F.add(27,b16m,Tr(0,-Y0,0),mat='forged',ex=(0,0,120))
zp=top+H16+.1
def pad14():
    b=ext(rect2(150,w+20,10),14); bx=hull(ext(rect2(82,78,10),1,10),ext(rect2(70,62,9),1,74)); cav=hull(ext(rect2(74,66,8),1,-.01),ext(rect2(57,49,7),1,66)); 
    s=diff(union(b,bx,[box(30,w-4,20,at=(x,0,0),a='ccl') for x in(S['ub'][0],-S['ub'][0])]),[tf(cyl(16.6,200,-100),frame((x,0,20+8-1.5),(0,1,0))) for x in(S['ub'][0],-S['ub'][0])],cav,ext(rect2(48,40,5),40,60))
    return drill(s,[(x,y,0) for x in(S['ub'][0],-S['ub'][0]) for y in(S['ub'][1],-S['ub'][1])],17.5)
p14=pad14(); cone=hull(ext(rect2(46.5,38.5,6),1,62),ext(rect2(62,54,8),1,6.02)); buf=asm(('Буфер резиновый',union(cone,hull(ext(rect2(46.5,38.5,6),1,62),ext(rect2(42,34,9),1,92),ext(rect2(30,22,8),1,98))),'rubber',(0,0,45)),('Основание со шпилькой',union(ext(rect2(73,65,8),6),tf(fast.rod(12,1.75,9.6),Tr(0,0,-9.2))),'steel_dark'))
def ubolt():
    dx,dy=S['ub']; zt=zp+20+6.5; L=zt-S['nut_z']+34; r=16; P=round_path([(0,-dy,-L),(0,-dy,0),(0,dy,0),(0,dy,-L)],[0,14,14,0]); core_=pipe(P,16,r=0); th=[tf(fast.rod(16,1.5,60),Tr(0,y,-L-.2)) for y in(-dy,dy)]
    cut=[cyl(20,60.5,-L-1).translate((0,y,0)) for y in(-dy,dy)]; return Part([(union(diff(core_,cut),th),'steel_dark')],proxy=diff(pipe(P,14.2,r=0)),d=16),zt
ub,zt=ubolt()
for s in(1,-1):
    with F.sub(Tr(0,s*Y0,0)):
        F.add(25,p14,Tr(0,0,zp),mat='cast_iron',ex=(0,0,330)); F.add(26,buf,Tr(0,0,zp+.02),ex=(0,0,215)); F.add(24,ub,[Tr(x,0,zt) for x in(S['ub'][0],-S['ub'][0])],ex=(0,0,460))
        nz=[Tr(x,y,S['nut_z'])@Rx(180) for x in(S['ub'][0],-S['ub'][0]) for y in(S['ub'][1],-S['ub'][1])]; ws=fast.spring_washer(16); F.add(34,ws,nz,ex=(0,0,-60)); hn=fast.nut(16,1.5,kind='hex'); F.add(33,hn,[q@Tr(0,0,ws.info['h']) for q in nz],ex=(0,0,-95))
# ── дополнительный буфер под лонжероном ──
c2=BUF2['c']
fl=(slot2(134,34)+slot2(98,68)).offset(3).offset(-3); hold=Part(drill(union(ext(fl,5,-10),ext(slot2(100,70),10,-10))-ext(slot2(88,58),20,-9)-ext(slot2(80,50),30,-20),[(BUF2['dx']+7,0,0),(-BUF2['dx']-7,0,0)],11),'steel_dark')
bf2=Part(union(ext(slot2(87,57),6,-7),hull(ext(slot2(79,49),1,-8),ext(slot2(66,38),1,-52),ext(slot2(48,22),1,-62))),'rubber'); ins=Part(ext(slot2(86,56)^rect2(80,56,3),1.0,-1.0)+ext(rect2(74,46,4),.01,-.5),'rubber_grey')
for s in(1,-1):
    with F.sub(Tr(c2[0],s*c2[1],c2[2])):
        F.add(19,hold,ex=(0,0,-150)); F.add(20,bf2,ex=(0,0,-95)); F.add(21,ins,ex=(0,0,-45)); at=[Tr(sx*(BUF2['dx']+7),0,-10)@Rx(180) for sx in(1,-1)]
        F.bolt_up(at,10+6,top=[18],bottom=[22,23],ex=(0,0,-150))
# ── амортизаторы ──
A=np.array(SHOCK_F['bot']); B=P59[0][:3,3]+P59[0][:3,2]*36.5; LA=float(np.linalg.norm(B-A))      # верх — от бобышки рамы: до середины проушины 36,5 мм
def shock(L,ax=(1,0,0)):
    """телескопический амортизатор вдоль +Z от нижней проушины к верхней; ax — направление оси проушин в осях амортизатора. Внутри: рабочий цилиндр, поршень на штоке, клапаны, направляющая, сальник"""
    ax=np.array(ax,float); eye=lambda z: tf(tube(62,46,38,-19),frame((0,0,z),ax)); bore=[tf(cyl(46,60,-30),frame((0,0,z),ax)) for z in(0,L)]; nk=lambda z,q: hull(cyl(27,1,z),tf(cyl(24,26,-13),frame((0,0,q),ax)))
    zt_=268.; zp_=150.; res=union(rev([(0,30),(13.5,30),(15.5,37),(24,44),(30,52),(30,zt_),(27.7,zt_),(27.7,54),(25,50.5),(0,50.5)],44),eye(0),nk(30,8)-bore[0])
    up=union(rev([(0,L-26),(13.5,L-26),(16,L-37),(34.5,L-49),(37.5,L-56),(37.5,L*.40),(35,L*.40),(35,L-58),(17,L-51.5),(0,L-51.5)],44),nk(L-31,L-8)-bore[1],eye(L),torus(75.6,3,L-62)); up=up-cyl(20.1,24,L-56)
    barrel=tube(46,40,zt_-26-57,57,n=40); rod_=rev([(0,zp_-26),(5.1,zp_-26),(5.1,zp_-11.1),(6,zp_-11.1),(6,zp_+16.1),(10,zp_+16.1),(10,L-32.2),(0,L-32.2)],28)+tf(fast.rod(11.7,1.25,15),Tr(0,0,zp_-26))
    pist=diff(cyl(39.6,16,zp_,n=40),cyl(12.2,40,zp_-5),many(cyl(4,30,zp_-5,n=10),ring_at(8,28)),tube(44,35.6,4,zp_+6)); ring=tube(39.9,35.8,3.8,zp_+6.1,n=40)-box(30,1.2,20,at=(18,0,zp_),a='lcl')
    foot=diff(union(cyl(39.8,9,60,n=36),cyl(39.8,4,57,n=36),cyl(45.6,3,54,n=36),cyl(16,5,51,n=20)),many(cyl(4,30,50,n=10),ring_at(6,26))); vsp=bare(spring(30,2,8.6,D2=19,mat='spring'))
    guide=diff(rev([(10.1,zt_-27),(19.8,zt_-27),(19.8,zt_-25.8),(27.5,zt_-25.8),(27.5,zt_-17),(18,zt_-17),(18,zt_-20),(10.1,zt_-20)],40)); seal_=rev([(10,zt_-19.8),(17.8,zt_-19.8),(17.8,zt_-16.8),(25.3,zt_-16.8),(25.3,zt_-8.2),(16.5,zt_-8.2),(16.5,zt_-13),(14.6,zt_-13),(12.6,zt_-10),(10,zt_-10)],36)
    nut_=diff(rev([(10.6,zt_-1),(27.6,zt_-1),(27.6,zt_-16.7),(25.5,zt_-16.7),(25.5,zt_-8),(10.6,zt_-8)],40),many(cyl(5,20,zt_-6,n=12),ring_at(2,42)))
    low_=[(res,'paint_black'),(rev([(0,L-26),(14,L-26),(16,L-37),(36,L-51),(37.5,L-56),(37.5,L*.40),(0,L*.40)],16)+eye(L),'paint_black')]
    return asm(('Резервуар с нижней проушиной',res,'paint_black',(0,0,-330)),('Клапан сжатия',foot,'steel',(0,0,-270)),('Цилиндр рабочий',barrel,'steel',(0,0,-190)),('Пружина клапана отдачи',vsp,None,(0,0,-55),Tr(0,0,zp_-11)),('Тарелка клапана отдачи',tube(32,12.2,1.6,zp_-1.8,n=28),'steel_bright',(0,0,-30)),
        ('Поршень',pist,'cast_iron'),('Кольцо поршневое',ring,'cast_iron',(0,0,30)),('Гайка поршня',bare(fast.nut(12,1.25,mat='steel_dark')),None,(0,0,-85),Tr(0,0,zp_-22)),('Направляющая штока',guide,'bronze',(0,0,30)),('Сальник штока',seal_,'rubber',(0,0,65)),('Гайка резервуара',nut_,'zinc',(0,0,100)),('Шток',rod_,'chrome',(0,0,60)),('Кожух с верхней проушиной',up,'paint_black',(0,0,200)),low=low_)
sh=shock(LA,(math.cos(_q:=math.atan2(A[0]-B[0],B[2]-A[2])),0,-math.sin(_q)))        # ось проушин — точно вдоль машины, хотя сам амортизатор наклонён
bush=Part(rev([(11.1,.1),(29.5,.1),(31,2),(31,7.1),(22.9,7.3),(22.4,25),(11.1,25)]),'rubber')      # втулка с буртиком: z=0 — наружный торец буртика
g1=Part(rev([(11.2,0),(31,0),(34,-3),(34.8,-1),(31.5,5),(11.2,5)]),'steel_dark'); g2=Part(rev([(8.4,0),(31,0),(34,-3),(34.8,-1),(31.5,5),(8.4,5)]),'steel_dark')
# палец: z=0 — торец буртика со стороны амортизатора; +Z к амортизатору, −Z в кронштейн
Lp=5+2*7.2+38+5
def pinp():
    c=[(0,-31),(8,-31),(9.1,-2+-0),(12.8,-2) ,(17,-2),(17,0),(11,0),(11,Lp-6),(8,Lp-6),(8,Lp-2),(0,Lp-2)]; s=rev([(0,-33),(9.2,-33),(12.6,-5.2),(17,-5.2),(17,0),(11,0),(11,Lp-5.4),(8,Lp-5.4),(8,Lp-4),(0,Lp-4)])
    return Part(union(s,tf(fast.rod(16,1.5,24.5),Tr(0,0,-57)),tf(fast.rod(16,1.5,24.5),Tr(0,0,Lp-4.5))),'steel_bright')
pp=pinp(); w16=fast.spring_washer(16); n23=F.P(35); HX_,HY_,HZ_=330.,760.,-60.        # общий вынос амортизатора: наружу и вперёд от рессоры, как на чертеже
for s in(1,-1):
    for C in(A,B):
        d=np.array([-1.,0,0]); T=frame(C*[1,s,1]-d*31.2,d,(0,0,1)); e=lambda q: d*q+[HX_,s*HY_,HZ_]
        F.add(41,pp,T,ex=e(70)); F.add(40,g1,T@Tr(0,0,5)@Rx(180),ex=e(130)); F.add(37,bush,T@Tr(0,0,5),ex=e(165)); F.add(37,bush,T@Tr(0,0,5+7.2*2+38)@Rx(180),ex=e(345))
        z=5+14.4+38; F.add(36,g2,T@Tr(0,0,z),ex=e(385)); z+=5; F.add(34,w16,T@Tr(0,0,z),ex=e(415)); z+=w16.info['h']; F.add(35,n23,T@Tr(0,0,z),ex=e(445))
        zi=-35.0; F.add(34,w16,T@Tr(0,0,zi)@Rx(180),ex=e(-40)); F.add(35,n23,T@Tr(0,0,zi-w16.info['h'])@Rx(180),ex=e(-75))
    F.add(38,sh,frame((A[0],s*A[1],A[2]),(B-A)*[1,s,1],(1,0,0)),ex=(HX_-255,s*HY_,HZ_))
F.port('кронштейн амортизатора нижний',[frame((x16,s*by_,bz_),(-1,0,0)) for s in(1,-1)],'задний торец бобышки кронштейнов 16 (левый, правый): X=−88,5, |Y|=597, Z=506, ось вдоль машины, +Z назад, к амортизатору; конус Ø25,5 → Ø18,6 вперёд, гайка М16 спереди',d1=25.5,d2=18.6,L=29.5)
F.skip(5,'ALT',of=4); F.skip(7,'ALT',of=6); F.skip(39,'ALT',of=38)
F.view=[dict(dir='135,35.26',ex=1.0,cut='-y=0',zoom='30.028*10.5',crop=(.17,0,1,1)),dict(dir='145,26',ex=0)]
F.notes+=['Рис. 30: размеры рессоры (9 листов 75×11, пролёт 1710), амортизатора и отливок сняты по пропорциям чертежа и вида сбоку; крепёж — по обозначениям каталога',
 'Рис. 30: хомуты рессоры на ±655 и ±372 мм от оси, приклёпаны снизу к листам № 3 и № 6; чашки концов — штампованные, склёпаны через листы № 1 и № 2',
 'Рис. 30: рессора показана под снаряжённой машиной (стрела 108 мм); на виде сбоку из руководства она нарисована почти прямой — под полной нагрузкой',
 'Рис. 30: пальцы амортизаторов стоят вдоль машины (чертежи 30 и 59, вид сбоку); кронштейн 16 — плита между ветвями стремянок, как на чертеже, но бобышка вынесена назад на ≈50 мм дальше чертёжной: место нижней проушины X=−125 задано общей раскладкой',
 'Рис. 30: внутренности амортизатора (цилиндр, поршень, клапаны, направляющая, сальник, гайка) каталог не показывает — приняты по обычному двухтрубному амортизатору',
 'Рис. 30: шайбы 252139 и 252157 — пружинные, как на чертеже','Рис. 30: взаимозаменяемые варианты опор и амортизаторов (строки 5, 7, 39) не дублируются']
F.save()
