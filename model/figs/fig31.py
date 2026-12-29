"""Рис. 31 — подвеска задняя: рессоры под мостом, накладки, стремянки, буферы, амортизаторы, дополнительные пружины с серьгами.
Асимметричные детали описаны для ЛЕВОЙ стороны в осях: x от задней оси, y — |Y| машины, z — Z машины; правые — зеркало."""
import sys,os; sys.path.insert(0,os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from registry import *; import sdf; from sdf import sbox,scyl,sprism,sunion; from layout import *
F=Fig(31); S=SPR_R; Y0=LON_Y; XA=S['axle'][0]; xf,xr=S['front'][0]-XA,S['rear'][0]-XA; Ls=xf-xr; ZS=S['front'][2]; T0=Tr(XA,0,0); e=.05
ZB=float(port(28,'площадка рессоры')[0][2,3]); ZT=float(port(28,'буфер')[0][2,3])      # низ (419) и верх (538) чулка
beam=(placed(28,2,T0)[0][2]^box(150,420,170,at=(0,500,480),a='ccc')); bz=lambda dz: beam.translate((0,0,dz))
hull2=lambda L: CrossSection.batch_hull([circ2(2*r,(x,y)) for x,y,r in L])
def XZ(cs,y0,y1): return tf(ext(cs,y1-y0),np.array([[1,0,0,0],[0,0,-1,y1],[0,1,0,0],[0,0,0,1]],float))      # контур (x,z), толщина по y
G=(-180,-120,790); K=(-400,260,300); H=(-860,-190,190)      # общие выносы (вперёд, внутрь машины — у амортизатора наружу, вверх): пружины с серьгами, кронштейн серьги, амортизатор
def ad(a,*d): return tuple(p+sum(q[i] for q in d) for i,p in enumerate(a))
def LR(row,p,at=(np.eye(4),),ex=(0,0,0),sides=(1,-1),mat=None):
    """деталь p левой стороны и её зеркало справа; ex=(x, наружу, z)"""
    for s in sides: F.add(row,p if s>0 else p.mirror('y'),[T0@t for t in at],ex=(ex[0],s*ex[1],ex[2]))
def ax(x,y,z,s,k=1,up=1): return Tr(XA,0,0)@frame((x,s*y,z),(0,s*k,0),(-s*k*up,0,0))                                     # рамка на оси Y: +Z наружу (k=1); местная +Y смотрит по up·Z машины
# ════════ рессора: 10 листов 75×11 ════════
t,w,N=11.,S['w'],10; TP=20.; top=ZB-TP; XF0,XB,XE=85.,520.,625.; D2=XB-XF0
_c=(ZS-top)/(D2**2+D2*(XE-XB))
def zc(x):
    """верх коренного листа: прямая средняя площадка, парабола, горизонтальные концы"""
    a=np.abs(x); u=np.clip((a-XB)/(XE-XB),0,1); return top+_c*(np.clip(a-XF0,0,D2)**2+2*D2*(XE-XB)*(u-u*u/2))
def slope(x): a=np.abs(x); return np.sign(x)*2*_c*np.clip(a-XF0,0,D2)*(1-np.clip((a-XB)/(XE-XB),0,1))
def curve(k,x0,x1,n=37):
    x=np.linspace(x0,x1,n); m=slope(x); q=np.sqrt(1+m*m); d=t*(k-.5); return np.stack([x+m/q*d,0*x,zc(x)-d/q],1)
def leaf(k,L):
    P=curve(k,-L/2,L/2,max(15,int(L/32)|1)); s=sweep(P,rect2(t-.15,w,1.2),up=(0,0,1)); h=L/2
    return s^ext(poly2([(-h-3,-w/2+16),(-h+26,-w/2-1),(h-26,-w/2-1),(h+3,-w/2+16),(h+3,w/2-16),(h-26,w/2+1),(-h+26,w/2+1),(-h-3,w/2-16)],3),600,top-300)
END=48.; LL=[0,0,0,1170,1070,970,870,770,670,560,450]
def main_leaf(k):
    """листы 1 и 2: концы отогнуты под 90° — первый вверх, второй вниз"""
    P=curve(k,-Ls/2-END,Ls/2+END,49); up=1 if k==1 else -1; h=44 if k==1 else 33; n=lambda u: np.array([-u[2],0,u[0]])*(1 if u[0]>0 else -1)
    A=P[0]+n(unit(P[0]-P[1]))*up*h; B=P[-1]+n(unit(P[-1]-P[-2]))*up*h; return sweep(round_path(np.vstack([A,P,B]),[0]+[14]+[0]*(len(P)-2)+[14]+[0]),rect2(t-.15,w,1.2),up=(1,0,0))
hc=cyl(12.4,400,top-200); LV=[main_leaf(1)-hc,main_leaf(2)-hc]+[leaf(k,LL[k])-hc for k in range(3,N+1)]
_bt,_nt=fast.bolt(8,95,b=22),fast.nut(8); CL=[]                      # хомуты: лента, распорная трубка, болт М8, гайка — всё отдельно
for x,k in((-505,4),(-300,8),(300,8),(505,4)):
    T=Tr(x,0,zc(x))@Ry(-math.degrees(math.atan(slope(x)))); hh=t*k+1; U=strip2([(-w/2-3.5,26),(-w/2-3.5,-hh-3),(w/2+3.5,-hh-3),(w/2+3.5,26)],5,4)
    CL.append((tf(on('yz',ext(U,30,-15)),T)-tf(cyl(8.6,120,-60),T@frame((0,0,14),(0,1,0))),T))
RV=[(dx,dy) for dx in(-22,22) for dy in(-22,22)]; cT=lambda sg,x: Tr(x,0,zc(x))@Tr(0,0,.1 if sg>0 else -2*t-.1)@(np.eye(4) if sg>0 else Rx(180)); rvt=union(cyl(9,2.6,4,6,n=12),cyl(5.95,t+3.8,-t+.3,n=12))      # заклёпка стакана: головка в кармане резиновой опоры, стержень — в своём листе
def cup(sg,x):
    """штампованный стакан на конце коренного листа"""
    s=union(box(74,82,4,a='ccl'),box(74,4,30,at=(0,39,0),a='ccl'),box(74,4,30,at=(0,-39,0),a='ccl'))^rbox(74,82,60,.1,at=(0,0,-1),a='ccl')
    return tf(s-union([cyl(6.05,20,-5,n=12).translate((dx,dy,0)) for dx,dy in RV]),cT(sg,x))
for x in(xf,xr):
    for k,sg in((0,1),(1,-1)): LV[k]=LV[k]-union([tf(cyl(6.05,t+1,-t-.5,n=12),cT(sg,x)@Tr(dx,dy,0)) for dx,dy in RV])
_nm=['Лист 1 коренной','Лист 2 подкоренной']+[f'Лист {k}' for k in range(3,N+1)]
spr=asm(*[(_nm[k],l,'spring',(0,0,-26*k)) for k,l in enumerate(LV)],('Хомут',[c for c,_ in CL],'steel_dark',lambda c:(math.copysign(90,c[0]),0,-300)),
    ('Трубка распорная хомута',tube(16,9,w-1,-(w-1)/2),'steel_dark',(0,0,80),[T@frame((0,0,14),(0,1,0)) for _,T in CL]),('Болт хомута',_bt,None,(0,150,80),[T@frame((0,w/2+6,14),(0,1,0)) for _,T in CL]),('Гайка хомута',named(_nt,'Гайка хомута'),None,(0,-110,80),[T@frame((0,-w/2-6,14),(0,-1,0)) for _,T in CL]),
    ('Стакан верхний',[cup(1,x) for x in(xf,xr)],'steel_dark',(0,0,60)),('Стакан нижний',[cup(-1,x) for x in(xf,xr)],'steel_dark',(0,0,-330)),
    ('Заклёпка верхнего стакана',rvt,'steel',(0,0,110),[cT(1,x)@Tr(dx,dy,0) for x in(xf,xr) for dx,dy in RV]),('Заклёпка нижнего стакана',rvt,'steel',(0,0,-380),[cT(-1,x)@Tr(dx,dy,0) for x in(xf,xr) for dx,dy in RV]))
zst=top-N*t                                              # низ пакета листов
b1=fast.bolt(12,128,head_='cyl',b=30,mat='steel_dark')
for s in(1,-1):
    c=T0@Tr(0,s*Y0,0); F.add(11,spr,c)
    F.add(1,b1,c@Tr(0,0,zst)@Rx(180),ex=(0,0,-330)); F.add(20,F.P(20),c@Tr(0,0,top+e),ex=(0,0,45))
# ════════ опоры, крышки, упоры (как у передней подвески) ════════
def rub(h): return hull(ext(rect2(70,68,6),h-14),ext(rect2(70,68,6),1,0))+ext(rect2(56,54,6),h,0)+hull(ext(rect2(70,68,6),1,h-15),ext(rect2(58,56,6),1,h-9))
hl,hu=SPR_BR['cav']-2*t-4.2,SPR_BR['cav']-4.2; _pk=union([cyl(9.8,3.2,-.4,n=12).translate((dx,dy,0)) for dx,dy in RV]); rl,ru=Part(rub(hl)-_pk,'rubber'),Part(rub(hu)-cyl(18,8,hu-7)-_pk,'rubber'); fz=SPR_BR['face']; lug=SPR_BR['lugs']
def cover(front):
    """крышка кронштейна: корытце с замкнутым бортом и отбортовкой, внутри рамка-гнездо под нижнюю опору, снаружи рёбра, три ушка; плоскость разъёма z=0"""
    a,b=SPR_BR['x_front' if front else 'x_rear']; wy=SPR_BR['wy']; dep=SPR_BR['cav']+fz; cx,lx=(a+b)/2,b-a; W=2*wy; R2=lambda q,r: rect2(lx+q,W+q,r,(cx,0))
    s=union(ext(R2(16,12),10,-10),hull(ext(R2(11,10),1,-10.5),ext(R2(8,9),1,-dep-8)),[hull(cyl(29,15,-15).translate((x,y,0)),box(34,10,15,at=(float(np.clip(x*.85,a+11,b-11)),math.copysign(wy+2,y),-15),a='ccl')) for x,y in lug])
    s=diff(s,ext(R2(0,8),dep+1,-dep),box(60,W-6,4,at=((a if front else b),0,-3),a='ccl'))      # борт со стороны рессоры на 3 мм ниже
    nest=ext(rect2(72,70,5)-rect2(59.5,57.5,4),6,-dep-.1)+ext((rect2(lx+2,6,0,(cx,20))+rect2(lx+2,6,0,(cx,-20)))-rect2(60,58),3,-dep-.1)
    rib=[box(lx+2,6,7,at=(cx,y,-dep-14),a='ccl') for y in(-26,26)]+[box(6,W+2,7,at=(x,0,-dep-14),a='ccl') for x in(cx-34,cx,cx+34)]
    return drill(union(s,nest,rib),[(x,y,0) for x,y in lug],13.5)
cf,cr=cover(True),cover(False); up_=ext(rect2(62,70,5),8.5)+ext(rect2(50,58,4),11)
for s in(1,-1):
    for row,part,x in((7,cf,xf),(21,cr,xr)):
        c=T0@Tr(x,s*Y0,ZS); F.add(row,part if s>0 else part.mirror((0,1,0)),c@Tr(0,0,fz),mat='cast_iron',ex=(0,0,-125)); F.add(8,rl,c@Tr(0,0,-2*t-4.1)@Rx(180),ex=(0,0,-70)); F.add(9,ru,c@Tr(0,0,4.1),ex=(0,0,70))
        F.bolt_up([c@Tr(a,s*b,fz-15)@Rx(180) for a,b in lug],0,top=[6,5],ex=(0,0,-140))
    F.add(10,up_,frame((XA+xf+SPR_BR['x_front'][1]-.1,s*Y0,ZS+4),(-1,0,0),(0,0,1)),mat='rubber',ex=(200,0,0))
# ════════ стремянки рессоры и пакет на мосту ════════
UX,UY=71.,48.; UT=593.; UL=[(x,Y0+y) for x in(UX,-UX) for y in(UY,-UY)]; ZP=zst-20-e                                   # ось перемычки стремянки; низ подкладки
def ubolt(d,P,dy,zt,zb,r,b,sh=None,nuts=()):
    """П-образная стремянка: перемычка вдоль Y на высоте zt, ветви ±dy до zb, резьба длиной b на концах"""
    p=pipe(round_path([(0,-dy,zb+1),(0,-dy,zt),(0,dy,zt),(0,dy,zb+1)],[0,r,r,0]),sh or d,r=0); s=union(diff(p,[cyl(d+3,b,zb-.5).translate((0,y,0)) for y in(-dy,dy)]),[tf(fast.rod(d,P,b+1,1.2,0),Tr(0,y,zb)) for y in(-dy,dy)])
    px=union(diff(p,[cyl(d+3,b,zb-.5).translate((0,y,0)) for y in(-dy,dy)]),[cyl(d-.65*P,b+1,zb,n=16).translate((0,y,0)) for y in(-dy,dy)]); B=[(s,'steel_dark')]
    for n in nuts: B+=n.bodies
    if nuts: px=union([px]+[n.proxy if getattr(n,'proxy',None) is not None else n.bodies[0][0] for n in nuts])
    return Part(B,proxy=px,kind='ubolt',d=d)
n20=fast.nut(20,1.5,m=26,mat='steel_dark'); w20=fast.spring_washer(20,'T'); hw=w20.info['h']; ZE=ZP-hw-26-6; E1=(0,0,210)
def pad4():
    """подкладка рессор: плита с вогнутыми боками, четырьмя овальными окнами по диагоналям и круглым гнездом головки центрового болта"""
    o=poly2([(-91,-62),(-54,-62),(-46,-57),(46,-57),(54,-62),(91,-62),(91,-36),(87,-28),(87,28),(91,36),(91,62),(54,62),(46,57),(-46,57),(-54,62),(-91,62),(-91,36),(-87,28),(-87,-28),(-91,-36)])
    win=[slot2(54,32,-sx*sy*52,(sx*42,sy*28)) for sx in(1,-1) for sy in(1,-1)]; s=ext(o.offset(-6).offset(6),20,ZP)
    s=diff(s,[ext(c.offset(-2),40,ZP-10) for c in win],[hull(ext(c.offset(-2),1,ZP+2),ext(c,1,ZP-.5)) for c in win],cyl(27,40,ZP-10))
    return drill(s,[(x,y,zst+5) for x in(UX,-UX) for y in(UY,-UY)],21.5,60)
def seat17():
    """подушка: плита между чулком и рессорой с круглым окном под гайку центрового болта"""
    h=TP-2*e; pl=lambda q,z,t_: ext(rect2(116-q,112-q,9,(0,Y0)),t_,top+z); s=union(pl(0,e+1.5,h-3),hull(pl(3,e,1),pl(0,e+1.5,1)),hull(pl(3,e+h-1,1),pl(0,e+h-2.5,1)))
    s=diff(s,tf(cyl(27,60,top-1),Tr(0,Y0,0)),hull(tf(cyl(27,1,ZB-1.6),Tr(0,Y0,0)),tf(cyl(31,1,ZB+.4),Tr(0,Y0,0))),bz(-e)); return Part(max(s.decompose(),key=lambda m:m.volume()),'cast_iron')
def shim13():
    """прокладка обоймы буфера: плита с пазами под зиги чулка, губами по скруглениям и круглым окном"""
    s=union(ext(rect2(116,120,8,(0,Y0)),12.9,ZT+.1),[box(12,96,12,at=(x,Y0,ZT-8),a='ccl') for x in(52,-52)])
    s=diff(s,bz(e),[tf(ext(rect2(84,15.4,7),5.8,ZT-.1),Tr(0,Y0+y,0)) for y in(0,69,-69)],tf(cyl(46,60,ZT-20),Tr(0,Y0,0)),[tf(ext(slot2(62,15),30,ZT-5),Tr(0,Y0+y,0)) for y in(38,-38)]); return max(s.decompose(),key=lambda m:m.volume())
Z14=ZT+13+e
def plate14():
    """накладка рессоры: плита под четыре ветви, седла под перемычки стремянок, средний короб с гнездом буфера"""
    o=(rect2(184,120,16)); b=union(ext(o,14,Z14),hull(ext(rect2(100,96,8),1,Z14+12),ext(rect2(92,86,8),1,Z14+30)),[hull(box(32,72,1,at=(x,0,Z14+13),a='ccl'),box(25,62,1,at=(x,0,UT-6),a='ccl')) for x in(UX,-UX)],[box(30,9,20,at=(x*.78,y,Z14+13),a='ccl') for x in(UX,-UX) for y in(26,-26)])
    b=diff(b,[tf(cyl(20.6,200,-100),frame((x,0,UT),(0,1,0))) for x in(UX,-UX)],hull(ext(rect2(79,71,5),1,Z14+25),ext(rect2(81,73,5),1,Z14+30.2)),ext(rect2(70,40,6,(0,0))-rect2(12,60),10,Z14-1),cyl(12,60,Z14-1))
    return drill(b,[(x,y,UT+20) for x in(UX,-UX) for y in(UY,-UY)],21.5,200)
p4,p17,p13,p14=Part(pad4(),'cast_iron'),seat17(),Part(shim13(),'forged'),Part(plate14(),'cast_iron'); ZF=Z14+25
fr=lambda a,b,z,h,r=9: ext(rect2(a,b,r),h,z)
buf=asm(('Подушка резиновая',diff(union(fr(78,70,1.5,5),hull(fr(78,70,5.5,.5),fr(84,76,9,9),fr(66,58,40,1)),hull(fr(66,58,38,1),fr(64,56,66,1),fr(54,46,73,1))),cyl(12,40,-1),fr(78.1,70.1,-.1,3.62,6)),'rubber'),('Арматура',diff(fr(78,70,0,3.5,6),cyl(12.2,20,-5)),'steel_dark',(0,0,-40))); pin15=Part(cyl(11.9,44,-22,c=1.5),'steel')
u12=ubolt(20,1.5,UY,UT,ZE,16,62)
for s in(1,-1):
    c=T0@Tr(0,s*Y0,0); F.add(4,p4,c,ex=(0,0,-210)); F.add(16,p14,c,ex=E1); F.add(17,pin15,c@Tr(0,0,ZF-3),ex=(0,0,300)); F.add(18,buf,c@Tr(0,0,ZF+e),ex=(0,0,380)); F.add(13,u12,[c@Tr(x,0,0) for x in(UX,-UX)],ex=E1)
    q=[c@Tr(x,y,ZP-e)@Rx(180) for x in(UX,-UX) for y in(UY,-UY)]; F.add(3,w20,q,ex=(0,0,-245)); F.add(2,n20,[a@Tr(0,0,hw)@Rz(30) for a in q],ex=(0,0,-280))
LR(19,p17,ex=(0,0,70)); LR(15,p13,ex=(0,0,130))
# ════════ амортизаторы ════════
XS=SHOCK_R['top'][0]-XA; A,B=np.array([XS,*SHOCK_R['bot'][1:]]),np.array([XS,*SHOCK_R['top'][1:]])      # проушины: низ — у рессоры на уровне гаек стремянок, верх — на балке 64 рамы; оси пальцев вдоль X, амортизатор наклонён верхом к середине
ZPB,PB,YPB=396.,(436.,374.),405.; B29=(94.,PB[0]); P29=(94.,PB[1])      # подкладки 30: низ, |Y| наружной и внутренней, середина; болт и установочный штырь кронштейна 29 — у передних концов подкладок
def br29():
    """кронштейн нижней проушины: полка под передними концами обеих подкладок 30 — отверстия под болт и установочный штырь; лапа, отогнутая вниз и сужающаяся к бобышке под конус пальца (ось вдоль X)"""
    ya,za=A[1],A[2]; x0=XS-36.4-28; xc=x0+10; R=frame((x0,ya,za),(1,0,0)); bend=XZ(strip2([(82,ZPB-5-e),(xc,ZPB-5-e),(xc,za-30)],10,10),YPB-44,YPB+44)
    form=poly2([(YPB-44,ZPB+2),(YPB+44,ZPB+2),(YPB+44,ZPB-20),(ya+24,ZPB-54),(ya+24,za),(ya-24,za),(ya-24,ZPB-54),(YPB-44,ZPB-20)],3).offset(-7).offset(7)+circ2(48,(ya,za))
    s=union(bend^on('yz',ext(form,80,70)),tf(cyl(46,28,c=1.5),R)); s=diff(s,tf(rev([(0,-1),(9.3,-1),(9.3,.2),(12.75,28),(12.75,40),(0,40)]),R),tf(tube(80,46.2,40,-41),R))
    return Part(drill(s,[(*B29,ZPB),(*P29,ZPB)],13.6),'forged')
p29=br29(); LR(32,p29,ex=(K[0]-40,-K[1],K[2]-230))
for s in(1,-1): F.bolt_up([T0@Tr(B29[0],s*B29[1],ZPB-10-2*e)@Rx(180)],0,top=[31,30],ex=(K[0]-40,-s*K[1],K[2]-330))
def shock(L,a):
    """телескопический амортизатор вдоль +Z; ось проушин a (в местных осях)"""
    ey=lambda z,D,h: tf(cyl(D,h,-h/2),frame((0,0,z),a)); z1,z2,zp=44.,L*.52+34,L*.47      # днище, верх резервуара, поршень
    q=lambda z: tf(cyl(62,38,-19,c=1),frame((0,0,z),a)); bo=[ey(z,46,80) for z in(0,L)]; eye_=lambda z,*w: diff(union(q(z),*w),ey(z,46,80))
    tank=diff(union(tube(60,55,z2-z1-4,z1-2),rev([(0,26),(15,26),(19,31),(30,42),(30,46),(0,46)]),torus(60.5,3,47),hull(cyl(30,1,24),ey(4,30,30))),ey(0,62.05,80))
    nutr=diff(rev([(10.6,z2-10),(27.4,z2-10),(27.4,z2-6.1),(30,z2-5.9),(30,z2),(33,z2),(33,z2+4),(10.6,z2+4)]),cyl(32,8.1,z2-10.1),[cyl(5,9,z2+.5,n=12).translate((22*math.cos(k*pi/2),22*math.sin(k*pi/2),0)) for k in range(4)])
    seal=rev([(9.95,z2-9.9),(15.9,z2-9.9),(15.9,z2-2.1),(11.5,z2-2.1),(9.95,z2-3.5)]); spg=pipe(helix(23.6,1.5,2.2,z2-14.2,0,n=18),1.3,r=0,n=6)
    up=diff(union(rev([(0,L-26),(15,L-26),(19,L-31),(36,L-42),(37.5,L-48),(37.5,L*.40),(35,L*.40),(35,L-50),(0,L-50)]),torus(75.6,3,L-54),hull(cyl(30,1,L-25),ey(L-4,30,30))),ey(L,62.05,80),cyl(20.05,50,L-60))
    rod_=rev([(0,zp-26),(6,zp-26),(6,zp+.1),(10,zp+.1),(10,L-20),(0,L-20)])-ey(L,62.05,80); vh=lambda r,z,D: [cyl(D,60,z).translate((r*math.cos(k*pi/3),r*math.sin(k*pi/3),0)) for k in range(6)]
    pis=diff(cyl(39.6,18,zp-18,c=1),cyl(12.1,30,zp-25),[torus(40.5,1.6,zp-z_) for z_ in(6,12)],vh(14,zp-30,3.4)); foot=diff(union(cyl(44,6,z1+2.1),cyl(39.9,8,z1+8)),cyl(9,60,z1),[box(60,6,3,at=(0,0,z1+2),a='ccl').rotate((0,0,x_)) for x_ in(0,90)])
    gd=diff(rev([(10.1,z2-22),(19.9,z2-22),(19.9,z2-10.1),(10.1,z2-10.1)]),cyl(26,5,z2-15)); px=union(cyl(60,L*.52-10,44),up+cyl(74.9,L*.6-50,L*.4),eye_(0),eye_(L))
    return asm(('Проушина нижняя',eye_(0,diff(torus(38,3,31),ey(0,61,80),tank)),'paint_black',(0,0,-60)),('Резервуар',tank,'paint_black'),('Проушина верхняя',eye_(L,diff(torus(38,3,L-31),ey(L,61,80),up)),'paint_black',(0,0,L*1.3+70)),('Кожух',up,'paint_black',(0,0,L*1.3)),('Гайка резервуара',nutr,'steel',(0,0,L*.95)),
        ('Сальник штока',seal,'rubber',(0,0,L*.87)),('Пружина сальника',spg,'spring',(0,0,L*.8)),('Направляющая штока',gd,'bronze',(0,0,L*.72)),('Шток',rod_,'chrome',(0,0,L*.62)),('Поршень',pis,'steel_dark',(0,0,L*.5)),('Гайка поршня',hexp(19,10,zp-28.1)-cyl(12,40,zp-40),'zinc',(0,0,L*.44)),
        ('Цилиндр рабочий',tube(44,40,z2-10.1-(z1+8.1),z1+8.1),'steel_bright',(80,0,L*.4)),('Клапан сжатия',foot,'steel',(80,0,L*.33)),proxy=px)
TA,LA=along(A,B,x=(1,0,0)); sh=shock(LA,np.array([1.,0,0]))
bush=Part(rev([(11.1,.1),(29.5,.1),(31,2),(31,7.1),(22.9,7.3),(22.4,25.05),(11.1,25.05)]),'rubber')
g1=Part(rev([(11.2,0),(31,0),(34,-3),(34.8,-1),(31.5,5),(11.2,5)]),'steel_dark'); g2=Part(rev([(8.4,0),(31,0),(34,-3),(34.8,-1),(31.5,5),(8.4,5)]),'steel_dark')
Lp=5+2*7.2+38+5
pp=Part(union(rev([(0,-33),(9.2,-33),(12.6,-5.2),(17,-5.2),(17,0),(11,0),(11,Lp-5.4),(8,Lp-5.4),(8,Lp-4),(0,Lp-4)]),tf(fast.rod(16,1.5,24.5),Tr(0,0,-57)),tf(fast.rod(16,1.5,24.5),Tr(0,0,Lp-4.5))),'steel_bright')
w16,n16=fast.spring_washer(16,'T'),F.P(22); h16=w16.info['h']
for s in(1,-1):
    for i,C in enumerate((A,B)):
        k=1-2*i; T=T0@frame((C[0]-k*31.2,s*C[1],C[2]),(k,0,0),(0,0,1)); v=1-i; zi=-34.75 if i else -33.37      # низ: бобышка кронштейна позади проушины, верх: втулка балки впереди
        def at_(row,p,t,d,D=None): F.add(row,p,t,ex=(H[0]+k*(d if v else (D or 0)),s*H[1],H[2]))      # разборка вдоль пальца; верх на чертеже собран
        z=5+14.4+38
        at_(29,pp,T,-300); at_(28,g1,T@Tr(0,0,5)@Rx(180),-170); at_(25,bush,T@Tr(0,0,5),-110); at_(25,bush,T@Tr(0,0,z)@Rx(180),100); at_(24,g2,T@Tr(0,0,z),150); z+=5
        at_(23,w16,T@Tr(0,0,z),200,20); at_(22,n16,T@Tr(0,0,z+h16),250,40); at_(23,w16,T@Tr(0,0,zi)@Rx(180),-400,-60); at_(22,n16,T@Tr(0,0,zi-h16)@Rx(180),-440,-90)
    F.add(26,sh,T0@frame(A*[1,s,1],(B-A)*[1,s,1],(1,0,0)),ex=(H[0],s*H[1],H[2]))
# ════════ дополнительные пружины, серьги, кронштейн серьги ════════
# Узел описан «от стенки лонжерона»: y растёт от торца втулки рамы (y=U0) к пружинам. На машине пружины стоят внутри лонжеронов, поэтому узел левого борта — зеркало описания, сдвинутое на CY: |Y| = CY − y
PO=port(59,'ось дополнительной пружины',T0); PX=[float(p[0,3]) for p in PO[:2]]; PZ=float(PO[0][2,3]); U0=556.; CY=abs(float(PO[0][1,3]))+U0; LB=float(ports(59)['ось дополнительной пружины']['L'])      # ±325, 765; длина втулки
bzv=lambda dz: bz(dz).mirror((0,1,0)).translate((0,CY,0))
SA,SZ,CZ=80.,720.,650.; UE=U0+40; WE=46.                  # верхние отверстия серьги ±80, их высота, ось кронштейна; середина и ширина ушков
u1=UE-WE/2-5; u2=UE+WE/2+5                                # наружные плоскости буртиков втулок
nc=fast.nut(20,1.5,kind='castle'); hn=nc.info['h']; ct=fast.cotter(4,40,hole_l=31.5); nd=fast.nut(24,2,kind='castle',mat='steel_dark'); hd=nd.info['h']; cd=fast.cotter(5,36,hole_l=33.6)
bs=Part(rev([(15.6,0),(28.2,0),(28.8,.6),(28.8,5-e),(20.95,5-e),(20.95,22.8),(20,23),(15.08,23),(15.08,.5)]),'bronze')      # буртик 0…5, тело к середине ушка
def tail(z0,L,d=20,P=1.5,ho=4.4,hz=18):
    """хвостовик с резьбой от z0 вверх и отверстием под шплинт на высоте hz над опорой гайки"""
    return tf(fast.rod(d,P,L,0,1.5),Tr(0,0,z0)),tf(cyl(ho,60,-30,n=12),Tr(0,0,hz)@Rx(90))
def pin33():
    L=u2-u1; r,h=tail(L+6+6,hn+3.2,hz=L+12.15+hn*.86); hd_=cyl(42,9,-9,c=1.2)^box(60,37,20,at=(0,-2.5,-4),a='ccc')
    s=union(hd_,rev([(0,-.5),(15,-.5),(15,L+5.9),(14.2,L+6),(10.9,L+6),(10.9,L+11.6),(9.1,L+11.8),(9.1,L+13),(0,L+13)])); return Part(diff(union(s,r),h),'steel_bright')
def axle43():
    """ось: конус 1:10 во втулку лонжерона, буртик с лыской, цапфа под втулки, резьбы М24×2 и М20×1,5; z=0 — торец бобышки"""
    zf=u2-U0; r,h=tail(zf+5+e,hn+3,hz=zf+5+hn*.86); r2,h2=tail(-LB-hd-3.5,hd+2.5,24,2.,5.4,-LB-hd*.88); col=cyl(44,6,1,c=.8)^box(60,60,20,at=(0,17-30,4),a='ccc')
    s=union(rev([(0,-LB-1.5),(10.6,-LB-1.5),(10.6,-LB-.2),(13.2,-LB+.1),(14.05,-LB+1),(14.05,-78),(17.95,0),(17.95,1.5),(15,3),(15,zf-.1),(10.9,zf),(10.9,zf+4.8),(9.1,zf+5),(9.1,zf+6),(0,zf+6)]),col,r,r2); return Part(diff(s,h,h2),'steel_bright')
w42=asm(('Шайба',tube(57.6,30.4,5,c=.6),'steel_dark'),('Ригель',cyl(57.6,5.5,-5.5)^box(60,20,30,at=(0,17.4+10,0),a='ccc'),'steel_dark',(0,0,-30))); w40=Part(tube(57.6,22,5,c=.8),'steel_dark')
tri=hull2([(-SA,SZ,32),(SA,SZ,32),(0,CZ,32)]); p35=Part(XZ(tri-circ2(30.4,(-SA,SZ))-circ2(30.4,(SA,SZ))-circ2(30.4,(0,CZ)),u1-6-e,u1-e),'steel_dark'); p37=Part(XZ(tri-circ2(22,(-SA,SZ))-circ2(22,(SA,SZ))-circ2(22,(0,CZ)),u2+e,u2+6),'steel_dark')
UH=u1-6-2*e                                               # опорная плоскость головок пальцев и ригеля
zl,zu=CZ+16.3,SZ-16.3                                     # лыски головок нижнего и верхних пальцев
rg=poly2([(-52,zl),(52,zl),(72,zl+9),(84,zl+25),(84,zu),(63,zu),(57,zu-9),(44,zl+22),(-44,zl+22),(-57,zu-9),(-63,zu),(-84,zu),(-84,zl+25),(-72,zl+9)],1.5)
rg=rg.offset(-6).offset(6)-circ2(8,(29,zl+10))              # серп: рога упираются в лыски верхних пальцев, прямая кромка — в лыску нижнего
p34=named(Part([(XZ(rg,UH-5,UH),'steel_dark')]+[(tf(cyl(5,24,-12,n=10),frame((sx*36,UH-.3,zl),(1,0,0)))^box(400,3.2,400,at=(0,UH-1.6,CZ),a='ccc'),'steel_dark') for sx in(1,-1)]),'Ригель со швами')
# пружина: проволока Ø13, наружный Ø84, 8,5 витка; оба конца навёрнуты на нарезные хвосты ушков
Pf=[np.array([PX[0],UE,PZ]),np.array([SA,UE,SZ])]; LS=float(np.linalg.norm(Pf[1]-Pf[0])); z0=59.5; dw=13.; Dm=71.; n_=8.5; pi_=(LS-2*z0)/n_
H0=helix(Dm,pi_,n_,z0,-90,n=26); coil=pipe(H0,dw,r=0,n=12)
def ear(grease):
    """ушко: проушина и нарезной хвост с канавкой по виткам пружины, в шейке — окно, где виден конец проволоки"""
    T=frame((0,0,0),(1,0,0)); s=union(tf(cyl(58,WE,-WE/2,c=1),T),box(WE-3,43,31,a='ccl'),hull(ext(rect2(WE-3,43,8),1,30),cyl(66,6,45,c2=1)),cyl(66,46,49,c2=3)); g=pipe(np.vstack([helix(Dm,pi_,3.6,z0,-90,n=20)]),dw+.25,r=0,n=12)
    s=diff(s,g,box(22,30,16,at=(4,-34,z0-13),a='ccl'),tf(cyl(42,90,-45),T),cyl(26,80,30)); s=max(s.decompose(),key=lambda m:m.volume())
    return diff(s,tf(rev([(0,0),(5.2,0),(5.2,9.4),(7,11.2),(7,13),(0,13)]),frame((0,0,-18),(0,0,-1)))) if grease else s
er,er1=Part(ear(False),'forged'),Part(ear(True),'forged'); cl=Part(coil,'spring'); FLP=Tr(0,0,LS/2)@Rx(180)@Tr(0,0,-LS/2)
def base32():
    """кронштейн серьги: основание на чулке с седлами под стремянки, стойка с рёбрами, проушина Ø66"""
    B=ZT+.1; web=poly2([(-40,B+14),(44,B+14),(34,CZ),(-34,CZ)]); gus=poly2([(-80,B+14),(80,B+14),(80,B+26),(62,B+34),(44,B+58),(33,CZ+4),(-33,CZ+4),(-38,B+62),(-50,B+40),(-66,B+32),(-80,B+30)],6)
    xz=lambda cs,y0,y1: sprism(cs,y1-y0).tf(np.array([[1,0,0,0],[0,0,-1,y1],[0,1,0,0],[0,0,0,1]],float))
    s=sunion(sbox(172,43.6,29,5,at=(0,YB,B)),sbox(11,43.6,54,4,at=(81.5,YB,B)),sbox(112,60,22,5,at=(0,YB+4,B)),xz(web,578,612),xz(gus,603,615),scyl(66,WE,r=2).tf(frame((0,UE-WE/2,CZ),(0,1,0))),*[xz(poly2([(x-5,B+18),(x+5,B+18),(x*.6+5,CZ-20),(x*.6-5,CZ-20)]),606,634) for x in(-26,30)],k=5)
    s=s.face(Tr(0,0,B)@Rx(180)).cast(res=1.7); R=frame((0,0,CZ),(0,1,0))
    s=diff(s,tf(cyl(42,400,300),R),[tf(rev([(0,-1),(23,-1),(21,1.4),(0,1.4)]),frame((0,UE+q*WE/2,CZ),(0,-q,0))) for q in(1,-1)],[tf(cyl(16.7,400,400),frame((x,0,UTB),(0,1,0))) for x in(UBX,-UBX)],[box(17,5,60,at=(x,y,UTB),a='ccl') for x in(UBX,-UBX) for y in(YB-22,YB+22)],bzv(e),XZ(tri.offset(3),UE+WE/2-.05,UE+60),XZ(tri.offset(3),UE-60,UE-WE/2+.05))
    return s
UTB=ZT+31.; YB=CY-YPB; UBX=68.; b32=Part(base32(),'cast_iron'); w17,n17=w16,fast.nut(16,1.5,mat='steel_dark')
def pad30(L):
    """подкладка стремянок: полоса вдоль X под чулком, концы-бобышки подняты к скруглениям балки и выступают за стремянки; средний выступ — внутрь пакета; на торце литая буква. Снизу у одного конца резьба М12, у другого установочный штырь кронштейна 29: в паре одинаковые отливки стоят навстречу"""
    s=union(ext(slot2(214,27),12,ZPB),ext(slot2(211,24),26,ZPB),[ext(slot2(211,24)^rect2(46.5,40,0,(x,0)),40,ZPB) for x in(83.25,-83.25)],hull(ext(rect2(84,14,3,(0,12)),1,ZPB+25),ext(rect2(92,12,3,(0,8)),1,ZPB+8)),box(12,6,3,at=(0,-12.5,ZPB+15),a='ccl'))
    s=fast.tapped(drill(s,[(x,0,ZPB+60) for x in(UBX,-UBX)],17.,90),[Tr(-B29[0],0,ZPB)@Rx(180)],12,1.75,40)+cyl(12.4,9.5,ZPB-9,c=1).translate((P29[0],0,0))
    return sdf.emboss(s,L,frame((-8,-13.45,ZPB+6),(0,-1,0),(1,0,0)),9,.8)
_l,_r=pad30('Л'),pad30('П')
def clip(p,y,rot): m=tf(p,Tr(0,y,0)@(Rz(180) if rot else np.eye(4))); return diff(m,bz(-e))
UI,UO=CY-PB[0],CY-PB[1]; u31=ubolt(16,1.5,(UO-UI)/2,UTB,ZPB-h16-13-4,12,40); u31=asm(('Стремянка',u31),('Гайка',named(n17,'Гайка'),None,(0,0,-60),[Tr(0,y,ZPB-h16)@Rx(180) for y in(-31,31)]),kind='ubolt',d=16); PN,AL=pin33(),axle43()
for s in(1,-1):
    gp=_l if s>0 else _r
    for m in(clip(gp,PB[0],True),clip(gp,PB[1],False)): F.add(36 if s>0 else 35,Part(m if s>0 else m.mirror((0,1,0)),'cast_iron'),T0,ex=(K[0],-s*K[1],K[2]-60))
    F.add(37,u31,[T0@Tr(x,s*YPB,0) for x in(UBX,-UBX)],ex=(K[0],-s*K[1],K[2])); F.add(23,w17,[T0@Tr(x,s*y,ZPB-e)@Rx(180) for x in(UBX,-UBX) for y in PB],ex=(K[0],-s*K[1],K[2]-90))
    v=-s      # описание узла для борта v ставится на борт s со сдвигом s·CY
    with F.sub(Tr(0,s*CY,0)):
        LRp=lambda p: p if v>0 else p.mirror('y'); E=lambda d,z=0,x=0: (G[0]+x,v*(G[1]+d),G[2]+z)
        F.add(38 if s>0 else 39,LRp(b32),T0,ex=(K[0],v*K[1],K[2]+70)); F.add(42,LRp(p35),T0,ex=E(-230)); F.add(41,LRp(p34),T0,ex=E(-330)); F.add(44,LRp(p37),T0,ex=E(330))
        for x,z,up in((SA,SZ,-1),(-SA,SZ,-1),(0,CZ,1)):
            lo=0 if z==SZ else -90; F.add(40,PN,ax(x,UH,z,v,up=up),ex=E(-480,lo)); N0=ax(x,u2+6+e,z,v)@Rz(-90); F.add(45,nc,N0,ex=E(430)); F.add(46,ct,N0@Tr(0,0,hn*.86)@Tr(-14.4,0,0),ex=E(430,70))
            d=(110,-90) if z==SZ else (300,215); F.add(43,bs,[ax(x,u1,z,v)],ex=E(d[1])); F.add(43,bs,[ax(x,u2,z,v,-1)],ex=E(d[0]))
        for i,px in enumerate(PX):
            w_=1-i; sg=1 if i==0 else -1; P0,P1=np.array([px,v*UE,PZ]),np.array([sg*SA,v*UE,SZ]); d=P1-P0; X_=np.cross((0,0,1.),unit(d))
            TS=T0@frame(P0,d,X_)                               # местная +Y вверх → конец проволоки и окно ушка сверху
            TS=TS@Rz(180) if (TS@np.array([0,-1,0,0]))[2]<0 else TS
            F.add(51,cl,TS,ex=E(0)); F.add(50,er1,TS,ex=E(0)); F.add(50,er,TS@FLP,ex=E(0))
            O=ax(px,U0,PZ,v); F.add(53,AL,O,ex=E(-330*w_)); F.add(52,w42,ax(px,U0+7+e,PZ,v),ex=E(-190*w_)); F.add(43,bs,ax(px,u1,PZ,v),ex=E(-110*w_)); F.add(43,bs,ax(px,u2,PZ,v,-1),ex=E(100*w_)); F.add(47,w40,ax(px,u2+e,PZ,v),ex=E(170*w_))
            N1=ax(px,u2+5+2*e,PZ,v)@Rz(-90); F.add(45,nc,N1,ex=E(230 if w_ else 90)); F.add(46,ct,N1@Tr(0,0,hn*.86)@Tr(-14.4,0,0),ex=E(230 if w_ else 90,70))
            N2=ax(px,U0-LB-e,PZ,v,-1)@Rz(-90); F.add(55,nd,N2,ex=E(-520*w_-120*i)); F.add(54,cd,N2@Tr(0,0,hd*.88)@Tr(-17,0,0),ex=E(-520*w_-120*i,80))
F.skip(27,'ALT',of=26); F.skip([33,34],'ASM',of=[42,44,49,51,53]); F.skip(48,'ASM',of=[50,51]); F.skip(49,'ALT',of=50)
F.view=[dict(dir='135,35.26',ex=1.0,cut='-y=0',zoom='31.038*13'),dict(dir='125,30',ex=0)]
F.notes+=['Рис. 31: профиль рессоры (10 листов 75×11, пролёт 1350; число листов — по длине центрового болта М12×128), отливки, серьги (160×70 между осями) и пружины (Ø84, проволока 13, 8,5 витка) сняты по пропорциям чертежа; крепёж — по обозначениям каталога',
 'Рис. 31: амортизаторы стоят перед мостом, пальцы вдоль X: верх — на балке рамы (|Y|=145, Z=825), низ — |Y|=407, Z=285 у рессоры на уровне гаек стремянок (вид сбоку); на чертеже 31 амортизатор наклонён сильнее — верх ближе к середине',
 'Рис. 31: кронштейн нижней проушины (поз. 29) подведён под передние концы подкладок поз. 30: наружная держит его болтом поз. 27, внутренняя — установочным штырём (болтов в каталоге по одному на сторону, отверстий в кронштейне два)',
 'Рис. 31: гаек стремянок поз. 31 в каталоге нет (шайб 16 — на 8 больше, чем нужно пальцам амортизаторов): 8 гаек М16×1,5 входят в строку стремянок',
 'Рис. 31: шайбы 252139 и 252141 — пружинные 16Т и 20Т (так и на чертеже); внутренность амортизатора — по разрезу руководства: резервуар, рабочий цилиндр, поршень, направляющая, сальник с пружиной, гайка резервуара',
 'Рис. 31: резьбовое отверстие под маслёнку показано на чертеже только в ушке у рамы — так и сделано; дополнительные пружины с серьгами стоят внутри лонжеронов (|Y|=425), гайки осей поз. 45 — снаружи; ось поз. 43 — конус 1:10 длиной ≈80 мм, как на чертеже',
 'Рис. 31: взаимозаменяемые варианты амортизатора (строка 27) и ушка (строка 49) не дублируются']
F.save()
