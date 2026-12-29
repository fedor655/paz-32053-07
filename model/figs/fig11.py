"""Рис. 11 — топливоподкачивающий насос 37.1106010-20 с насосом ручной прокачки. Стоит на боку ТНВД (рис. 14) против эксцентрика кулачкового вала.
Местные оси: X вперёд, вдоль двигателя, Y — ось поршня, от ТНВД наружу (влево), Z вверх; начало — привалочная плоскость фланца.
Боковой ввертыш (спереди) — нагнетание, от него трубка поз. 3 рис. 9 идёт вверх к фильтру тонкой очистки; верхний ввертыш (сзади) — всасывание."""
import sys,os; sys.path.insert(0,os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from registry import *; from registry import HERE; from rot import *; import rot,inspect; from sdf import *; from layout import *
F=Fig(11); F.base=ENGINE; TMP=os.path.join(HERE,'tmp','tnvd'); os.makedirs(TMP,exist_ok=True); F.dups()
P0=port(14,'насос подкачивающий',F.base); P0=P0[0] if isinstance(P0,list) else P0; PR=port(14,'эксцентрик',F.base); PR=PR[0] if isinstance(PR,list) else PR
T0=frame(P0[:3,3],(0,0,1),(1,0,0)); WR=(inv(T0)@PR)[1,3]                      # y центра ролика толкателя на эксцентрике (≈ −21,3)
#[размеры
LUG=[(0.,28.),(20.,-22.),(-20.,-22.)]; TF=8.0                                 # отверстия фланца (x,z), толщина
V=dict(out=(22.,26.),inn=(-22.,26.)); VT=28.0; PA=(-30.,54.); PB=(2.,54.); PE=(33.,54.); ZP=36.0; XS=46.0; ZS_=9.0; YE=66.0      # клапаны, отверстия мостика, верх мостика, торец бокового штуцера, торец цилиндра
#]размеры
with open(os.path.abspath(__file__),encoding='utf-8') as _f: CONST=_f.read().split('#[размеры')[1].split('#]размеры')[0]
def cast_(name,fn,**kw):
    """отливка с запоминанием в tmp/tnvd"""
    f=os.path.join(TMP,name+'_'+hashlib.md5((CONST+inspect.getsource(fn)+repr(kw)).encode()).hexdigest()[:10]+'.npz')
    if os.path.exists(f):
        with np.load(f) as d: return Manifold(Mesh(d['V'],d['F']))
    m=fn().cast(**kw); V_,T=mesh_vf(m); [os.remove(os.path.join(TMP,q)) for q in os.listdir(TMP) if q.startswith(name+'_') and q.endswith('.npz')]; np.savez(f,V=V_,F=T); return m
Ya=lambda y=0.,x=0.,z=0.: frame((x,y,z),(0,1,0),(1,0,0)); Yb=lambda y=0.,x=0.,z=0.: frame((x,y,z),(0,-1,0),(1,0,0)); Xa=lambda x,y,z: frame((x,y,z),(1,0,0),(0,0,1)); Zu=lambda c,z: Tr(c[0],c[1],z)
def way(p0,p1): return frame(p0,-(np.array(p1,float)-np.array(p0,float)))                       # сверление от p0 к p1
def body11():
    """литой корпус: фланец на три шпильки, направляющий стакан толкателя, цилиндр поршня, две клапанные колонки, мостик со штуцерами"""
    h=lambda *c: CrossSection.batch_hull([circ2(d,p) for d,p in c]); fl=h(*[(17,(x,-z)) for x,z in LUG])       # призма вдоль Y: рамка Ya даёт X→x, Y→−z
    s=[sprism(fl,TF,0,r=1.5).tf(Ya()),scyl(36,24,-20,1).tf(Ya()),scyl(37,YE,0,1.5).tf(Ya()),sprism(h((28,PA),(28,PB),(32,PE)),ZP-22,22,r=2),scyl(25,VT+14,-14,3).mv(*V['out'],0),scyl(25,VT+14,-14,3).mv(*V['inn'],0)]
    s+=[scyl(24,36,-13,3).mv(*PA,0),scyl(31,40,-13,4).mv(*PE,0),scyl(31,20,-19,1.5).tf(Xa(XS,PE[1],ZS_)),sbox(17,30,22,3,at=(-26,40,-13)),sbox(17,30,22,3,at=(26,40,-13)),sbox(26,16,18,3,at=(0,46,10)),sbox(5,38,16,2,at=(0,24,14))]
    s=sunion(*s,k=2.5).face(ZP).face(Xa(XS,PE[1],ZS_),32).face(Ya(YE),36).cut(*[tf(cyl(14.5,9.5),Ya(TF,x,z)) for x,z in LUG]); s=s.face(Zu(V['out'],VT),23.5).face(Zu(V['inn'],VT),23.5)
    s=s.drill([Ya(TF,x,z) for x,z in LUG],6.6,TF+1).drill(Yb(-18.5),26.0,24.5).drill(Yb(-10),16.05,30).drill(Ya(YE),22.0,YE-18).drill(Ya(YE),27.05,12)
    for c in V.values(): s=s.drill(Zu(c,VT),18.05,12).drill(Zu(c,VT),16,26).drill(Zu(c,VT),14.02,36.5)
    s=s.drill([Zu(PA,ZP),Zu(PB,ZP)],18.05,12).drill(Zu(PA,ZP),8,45).drill(Zu(PB,ZP),8,16).drill(Xa(XS,PE[1],ZS_),18.05,13).drill(Xa(XS,PE[1],ZS_),9,22)
    q=lambda x: frame((x,68,-7),(0,1,0),(1,0,0))
    s=s.drill(q(-26),6,42).drill(q(26),6,42).drill([frame((26,68,-7),(0,1,0),(1,0,0)),frame((-26,65.4,-7),(0,1,0),(1,0,0))],3.1,16)      # технологические каналы под клапаны, заглушены гвоздями поз. 29: сзади — от всасывающего ввертыша, спереди — от рабочей полости
    s=s.drill(way((26,50,-7),(6,50,-3)),6,22).drill(way((-22,26,10),(-4,48,4)),6,30).drill(way((2,54,20),(-14,40,10)),6,20)                # рабочая полость над поршнем: к нагнетательному клапану, от всасывающего, к ручному насосу
    s=s.drill(way((26,54,9),(22,30,11)),7,26).drill(way((21,20,9),(5,20,5)),3.5,17)                                                   # за нагнетательным клапаном: к боковому ввертышу и в полость под поршнем
    s=s.cut(box(6.2,24,3,at=(0,-10,12.2),a='ccl'),tube(30.4,25.9,2.3,0).transform(Ya(-17.6)[:3,:4]))                                  # паз фиксатора и канавка кольца в стакане
    return s
B18=cast_('podkach',body11,res=1.1,simplify=.03); B18=diff(B18,[tf(tube(40,33.6,2.2),Ya(y)) for y in(-13.5,-8.5)],tf(tube(90,35.9,30),Yb(0)),tf(cyl(90,20,18.5),Yb(0)))      # канавки стакана
ex=lambda x=0,y=0,z=0: (x,y,z)
with F.sub(T0):
    F.add(18,B18,mat='alu_cast')
    # ── ввертыши подвода и отвода ──
    v14=fast.tapped(union(hexp(27,9),cyl(15.6,2,-1.5),fast.rod(18,1.5,11).translate((0,0,-12))),[(0,0,9)],14,1.5,19)-cyl(6.5,60,-30); v14=Part(v14,'zinc'); TA=Zu(PA,ZP); TS=Xa(XS,PE[1],ZS_)
    F.add(16,v14,[TA,TS],ex=[ex(z=20),ex(x=50)])
    # ── клапаны ──
    p7=Part(diff(union(hexp(22,8.5),cyl(15.6,2,-1.5),fast.rod(18,1.5,10).translate((0,0,-11))),cyl(12.6,9,-12)),'zinc'); s8=rot.spring(12.2,1.0,14.9,5.5,ends='closed').tf(Tr(0,0,-23.0)); 
    v9=Part(diff(rev([(0,-26),(6.6,-26),(7.5,-25.2),(7.5,-23.1),(5,-23.1),(5,-20.6),(4.2,-20),(2.6,-20),(2.6,-7.6),(2.2,-7),(0,-7)]),tube(12.4,9.6,1,-26.5)),'nylon'); s10=Part(rev([(4.4,-36.4),(7.05,-36.4),(7.05,-26.05),(5.0,-26.05),(4.4,-27)]),'steel')
    for c in V.values():
        T=Zu(c,VT); F.add(9,p7,T,ex=ex(z=186)); F.add(10,s8,T,ex=ex(z=164)); F.add(11,v9,T,ex=ex(z=136)); F.add(12,s10,T,ex=ex(z=117))
    # ── ручной насос ──
    b=ZP; TB=Zu(PB,0)
    c5=diff(union(fast.rod(18,1.5,10).translate((0,0,b-11)),cyl(15.6,3,b-1.5),cyl(22.6,9,b,c=.6),cyl(26.5,54,b+8,c=.8)),cyl(21,80,b+11),cyl(6,60,b-20)); pn=frame((0,-10.25,b+52),(1,0,0),(0,0,1)); c5=diff(c5,tf(cyl(2.82,60,-20),pn)); F.add(7,c5,TB,mat='zinc_white',ex=ex(z=222)); F.add(8,fast.pin(2.8,12.4),TB@pn@Tr(0,0,-6.2),ex=ex(x=45,z=222))
    F.add(6,Part(tube(26.4,21.1,1.9,b+62.05),'gasket'),TB,ex=ex(z=250))
    F.add(5,rev([(13.3,b+30),(18,b+30),(18,b+34),(17,b+35),(17,b+65),(15,b+70.5),(10.6,b+70.5),(10.6,b+64),(13.3,b+64)]),TB,mat='plastic_black',ex=ex(z=308))
    p1=diff(rev([(0,b+13),(9.6,b+13),(10.4,b+14),(10.4,b+15.5),(8.6,b+15.5),(8.6,b+18.5),(10.4,b+18.5),(10.4,b+71),(14,b+73),(20,b+73),(21,b+74),(21,b+76),(20.2,b+76.5),(20.2,b+78),(21,b+78.5),(21,b+80.5),(19.5,b+82.5),(17,b+82.5),(15.5,b+80),(8,b+80),(6.5,b+79),(5,b+75),(0,b+75)]),[box(30,6,46,at=(0,q*(8.6+3),b+21),a='ccl') for q in(1,-1)])
    F.add(3,p1,TB,mat='steel_bright',ex=ex(z=390)); F.add(4,Part(torus(19.0,2.0,b+17),'rubber'),TB,ex=ex(z=375))
    # ── поршень, пружина, пробка ──
    yp=22.0; F.add(13,tf(rev([(5.2,yp),(9.6,yp),(10.9,yp+1),(10.9,yp+26),(8.9,yp+26),(8.9,yp+12),(0,yp+12),(0,yp+8.5),(4.2,yp+8.5)]),Ya()),mat='steel_bright',ex=ex(y=105)); F.add(14,rot.spring(17.2,1.7,YE+3-(yp+12)-.1,11).tf(Ya(yp+12.05)),ex=ex(y=140))
    F.add(15,tf(diff(union(hexp(32,11),cyl(24.6,2,-1.5),fast.rod(27,1.5,10.5).translate((0,0,-11.5)),cyl(37,1.2,0)),cyl(18.4,16,-13)),Ya(YE)),mat='zinc',ex=ex(y=205))
    # ── втулка штока, шток, толкатель ──
    F.add(20,tf(diff(union(fast.rod(16,1.5,10.5).translate((0,0,6.8)),cyl(22,3.4,2.5,c=.5),cyl(13.6,1.2,5.8),cyl(17.8,2.5,.1,c=.5)),cyl(8.06,40,-5),[box(3,3,30,at=(q*9.6,0,-1),a='ccl') for q in(1,-1)]),Ya()),mat='bronze',ex=ex(y=-50))
    F.add(21,tf(rev([(0,-4.95),(3.4,-4.95),(3.98,-4.4),(3.98,-1.5),(3.3,-1.2),(3.3,.4),(3.98,.7),(3.98,yp+7.8),(3.5,yp+8.45),(0,yp+8.45)]),Ya()),mat='steel_bright',ex=ex(y=-95))
    F.add(22,rot.wire_ring(29.9,2.0,gap=8).tf(Ya(-17.45)),ex=ex(y=-105))
    W=Tr(0,WR,0); cx_=lambda d,x0,x1,n=None: tf(cyl(d,x1-x0,n=n),frame((x0,WR,0),(1,0,0),(0,0,1)))
    ck=lambda x: ext(poly2([(WR-6.3,-8.5),(-12,-8.5),(-12,8.5),(WR-6.3,8.5)]),3.3,x)          # щека: эскиз (y,z), вдоль X
    t23=union(tf(cyl(25.8,9,-14,c=.4),Ya()),*[tf(ck(x),frame((0,0,0),(1,0,0),(0,1,0))) for x in(7.4,-10.7)]); t23=(t23^tf(cyl(25.8,40,-35),Ya()))-tf(box(14.8,40,40,at=(0,-11.6-20,0),a='ccc'),I()); t23=diff(t23,cx_(8.02,-20,20),cyl(4.02,20,5).translate((0,-8.6,0)),tf(tube(9.4,7.9,1.2,8.6),frame((0,WR,0),(1,0,0),(0,0,1))) )
    F.add(28,t23,mat='steel_bright',ex=ex(y=-140)); F.add(27,Part(union(cyl(4,5.6,7.4),cyl(5.8,1.7,12.95,c=.4)),'steel_bright'),Tr(0,-8.6,0),ex=ex(y=-140,z=28))
    F.add(26,tf(tube(18,8.06,14.2,-7.1,c=.6,ci=.4),frame((0,WR,0),(1,0,0),(0,0,1))),mat='steel_bright',ex=ex(y=-185)); F.add(25,tf(rev([(0,-10.6),(3.6,-10.6),(3.98,-10.2),(3.98,8.6),(3.3,8.6),(3.3,9.7),(3.98,9.7),(3.98,10.3),(3.6,10.7),(0,10.7)]),frame((0,WR,0),(1,0,0),(0,0,1))),mat='steel_bright',ex=ex(y=-160,x=38)); F.add(24,rot.wire_ring(8.9,.9,gap=2).tf(frame((8.75,WR,0),(1,0,0),(0,0,1))),ex=ex(y=-160,x=58))
    F.add(29,Part(union(fast.pin(3,12).bodies[0][0].translate((0,0,-12)),rev([(0,0),(3,0),(3,.8),(1.8,2),(0,2)])),'steel'),[frame((26,68.35,-7),(0,1,0),(1,0,0)),frame((-26,65.9,-7),(0,1,0),(1,0,0))],ex=ex(y=28))
    F.port('насос вход',TA@Tr(0,0,9),'верхний ввертыш (сзади) — всасывание: торец, внутренняя М14×1,5 под болт штуцера трубки от фильтра грубой очистки; +Z вверх; до чехла ручного насоса 15 мм от оси',d=14.,P=1.5); F.port('насос выход',TS@Tr(0,0,9),'боковой ввертыш (спереди) — нагнетание: торец, внутренняя М14×1,5, трубка поз. 3 рис. 9 к фильтру тонкой очистки; +Z вперёд',d=14.,P=1.5)
F.skip(1,'ASM',of=[18,13]); F.skip(2,'ASM',of=[3,7]); F.skip(17,'ASM',of=[18,12]); F.skip(19,'ASM',of=[20,21]); F.skip(23,'ASM',of=[28,26,25])
F.view=dict(dir='-45,30',ex=1.0)
F.notes+=['Рис. 11: размеры сняты по пропорциям чертежа от отверстия под насос Ø36 и шпилек М6 рис. 14; положение толкателя — по эксцентрику вала (ход ±4 мм)','Рис. 11: нарезные гвозди 33.1111910 поставлены заглушками технологических каналов корпуса; ввертыш, помеченный на чертеже второй «15», — это второй ввертыш поз. 14','Рис. 11: боковой ввертыш смотрит вперёд и принят нагнетательным (от него на рис. 9 уходит трубка поз. 3), верхний — всасывающим; каналы корпуса просверлены по этой схеме']
F.save()
