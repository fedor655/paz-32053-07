"""Рис. 56 — панель блока реле (дополнительных приборов) над дверью водителя под кожухом: корытце на четырёх опорных скобах, реле, прерыватель, колодки, жгуты, облицовочная панель."""
import sys,os; sys.path.insert(0,os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from registry import *; from elec import *; from hyd import clip_multi; from layout import *
F=Fig(56)
# ── панель наклонно закрывает угол между бортом и крышей над проёмом двери водителя.
# местные оси: x — назад (−X машины), y — вниз вдоль панели (к проводам и колодкам), z — в кабину; z=0 — лицо листа. По чертежу вдоль панели считаем u от прерывателя вперёд: x=284−u
YB,ZB=1020.4,2676.6; tv=np.array([0,.5378,-.8431]); nv=np.array([0,-.8431,-.5378]); XC=393.; VB,SO=12.,18.2      # выступ пояса крыши 74.065, вниз вдоль панели, нормаль в кабину; середина проёма двери; место выступа по высоте панели и зазор до него
LB=frame(np.array([XC,YB,ZB])-tv*VB+nv*SO,nv,(-1,0,0)); F.base=LB; iLB=inv(LB); loc=lambda x,y,z: tuple(float(q) for q in pt(iLB,(x,y,z)))
L,D,T_=568.,165.,1.2; U=lambda u: 284.-u; PG='paint_grey'
B0=lambda x0,x1,y0,y1,z0,z1: box(x1-x0,y1-y0,z1-z0,at=(x0,y0,z0),a='lll')
def YZ(cs,x0,x1): return on('yz',ext(cs,x1-x0)).translate((x0,0,0))
# ════════ места приборов (u, y ушка) ════════
RL={11:(318.,14.),6:(350.,60.),12:(380.,14.),13:(421.,14.),14:(460.,14.)}      # строка → место крепёжного винта
FL=[(14.,75.),(106.,75.)]; UF=60.; DISH=[(119.,39.),(119.,122.),(495.,39.),(495.,122.)]; HT=62.
clip=clip_multi([6.8,11.4],holes='one',M=5); ty=[t[1,3] for t in clip.info['tubes']]; ha=clip.info['at'][0][1,3]; VT=143.6; VS=VT+abs(ty[1]-ty[0]); VH=VT-(ha-ty[1]); CU=[315.,527.]      # хомут развёрнут ушком к реле: жгут Ø10 на VT, Ø6 на VS
# ════════ панель ════════
BODY_=[m for f,u in((74,['74.065']),(66,['66.068','66.106'])) for _,_,m in placed(f,u,LB)]
def wall(x,v):
    """высота (z) обшивки борта и крыши под точкой панели"""
    z=[(m^box(3,1.0,80,(x,v,-70),'ccl')).bounding_box()[5] for m in BODY_ if (m^box(3,1.0,80,(x,v,-70),'ccl')).volume()>1e-3]; return max(z) if z else -45.
SBW,SBT=30.,2.0; ZF_=-6.35                                                                   # опорная скоба: ширина, лист; плоскость под выштамповкой
def stand(u,v):
    """опорная П-скоба под выштамповкой: полка с приварной гайкой М6, две щеки подогнаны по обшивке и приварены к ней"""
    x=U(u); vs=np.linspace(v-16,v+16,9); prof=[(q,wall(x,q)+.12) for q in vs]; ck=poly2([*prof,(v+16,ZF_),(v-16,ZF_)],0); s=union([B0(x-SBW/2,x+SBW/2,v-16,v+16,ZF_-SBT,ZF_)]+[YZ(ck,a,a+SBT) for a in(x-SBW/2,x+SBW/2-SBT)]); return s-cyl(7,20,ZF_-10).translate((x,v,0))
def tray():
    s=[B0(-L/2,L/2,0,D,-T_,0),B0(-L/2,L/2,0,T_,-11,-.1),B0(-L/2,L/2,D-T_,D,-11,-.1)]
    s=diff(union(s),[cyl(34,10,-5).translate((U(u),v,0)) for u,v in DISH])
    dish=rev([(16.9,0),(18.2,0),(18.2,-.01),(17.2,-T_),(12.4,-6.2),(3.5,-6.2),(3.5,-5.0),(11.8,-5.0)],28); s=union(s,[dish.translate((U(u),v,0)) for u,v in DISH]); o=[]
    for sg in(1,-1):
        g=poly2([(20,-.3),(136,-.3),(136,20),(97,HT),(66,HT),(20,17)]); xo=sg*L/2; g3=YZ(g,*sorted((xo-sg*T_,xo))); tab=ext(rect2(24,31,0,(xo+sg*(12-T_),81.5))-circ2(6.8,(xo+sg*11,81.5)),T_,HT-T_)
        o+=[g3,tab]
    s=union(s,o); holes=[(U(u),v) for u,v in list(RL.values())+FL]+[(U(u),VH) for u in CU]; s=drill(s,[(x,y,0) for x,y in holes],5.5)
    n5=fast.nut(5,kind='low',m=4); n6=fast.nut(6)
    return asm(('Панель',s,PG),('Гайка приварная М5',n5,None,(0,0,-22),[Tr(x,y,-T_)@Rx(180) for x,y in holes]),('Гайка приварная ушка М6',n6,None,(0,0,-22),[Tr(sg*(L/2+11),81.5,HT-T_)@Rx(180) for sg in(1,-1)]),
        ('Опорная скоба',[stand(u,v) for u,v in DISH],PG,(0,0,-55)),('Гайка скобы М6',n6,None,(0,0,-85),[Tr(U(u),v,ZF_-SBT)@Rx(180) for u,v in DISH]))
F.add(7,tray(),I())
# ════════ облицовочная панель: кожух над реле, двумя винтами к ушкам панели ════════
TT=1.2; XK=L/2+34; KV0,KV1=-4.,181.
def trim():
    hh=HT+.05; sec=poly2([(KV0,-30),(KV0,46),(12,hh+TT),(158,hh+TT),(KV1,38),(KV1,-30)],6); pr=poly2([(-XK,-30),(XK,-30),(XK,50),(XK-9,hh+TT),(-XK+9,hh+TT),(-XK,50)],5); xz=lambda c: on('xz',ext(c,400)).translate((0,300,0))
    s=diff(YZ(sec,-XK,XK)^xz(pr),YZ(sec.offset(-TT,JoinType.Round,2,16),-XK,XK)^xz(pr.offset(-TT,JoinType.Round,2,16)),B0(-400,400,-50,80,-60,1.5),B0(-400,400,80,250,-60,7))
    slot=[ext(slot2(46,5,90,(U(u),v)),20,HT-8) for u in(*range(26,95,13),*range(330,470,13)) for v in(52,108)]                                   # жалюзи против прерывателя и реле
    s=diff(s,slot,[cyl(6.8,20,HT-8).translate((sg*(L/2+11),81.5,0)) for sg in(1,-1)],B0(-XK-5,-XK+5,VT-10,VT+10,-5,ZT_+10)); return s
ZT_,ZS=5.75,3.45
F.add(8,Part(trim(),'panel_int'),I(),ex=(0,-40,330))
s9=F.P(9); F.add(9,s9,[Tr(sg*(L/2+11),81.5,HT+.05+TT) for sg in(1,-1)],ex=(0,-40,365))
# ════════ крепёж ════════
w6t=F.P(5); w6=F.P(1); s5=F.P(3); s6=F.P(15); ht=w6t.info['h']; hw=w6.info['h']
ZR=lambda u,v: -4.98
for u,v in DISH: F.add(5,w6t,Tr(U(u),v,ZR(u,v)),ex=(0,0,26)); F.add(15,s6,Tr(U(u),v,ZR(u,v)+ht),ex=(0,0,48))
def scr(u,v,z,flat=False,up=0.,ex=(0,0,0)):
    """винт М5 с зубчатой (и плоской) шайбой на высоте z"""
    e=np.array(ex,float); q=22.+up
    if flat: F.add(1,w6,Tr(U(u),v,z),ex=tuple(e+(0,0,q))); z+=hw; q+=11
    F.add(5,w6t,Tr(U(u),v,z),ex=tuple(e+(0,0,q))); F.add(3,s5,Tr(U(u),v,z+ht),ex=tuple(e+(0,0,q+18)))
rg=ring_term(5,3.0); hr=rg.info['h']
# ════════ реле ════════
def low_ear(p,h):
    """ушко библиотечного реле стоит на 1,5 мм выше своей опорной плоскости — опустить"""
    c=B0(-20,20,-30,30,h+1.46,h+40); return Part([(union(b-c,(b^c).translate((0,-1.5,0))),m) if m=='zinc' else (b,m) for b,m in p.bodies],low=p.low,**p.info)
r5=relay(5,label='90.3747\n12V 30A'); r5s=relay(5,label='738.3747\n12V'); r8=relay(8,40,30,30,label='738.3747\n12V 30A',layout=[(x,y,0) for y in(11.4,3.8,-3.8,-11.4) for x in(-9.5,9.5)]); R_={11:r5,6:r5s,12:r8,13:r5,14:r5}; R_={11:low_ear(r5,27),6:low_ear(r5s,27),12:low_ear(r8,30)}; R_[13]=R_[14]=R_[11]; RT={}
for k,(u,v) in RL.items():
    RT[k]=seat(R_[k],'mount',Tr(U(u),v,.02)); F.add(k,R_[k],RT[k]); mass=k in(13,14); scr(u,v,1.55+(hr if mass else 0),up=6 if mass else 0)
# прерыватель указателей поворотов РС-950-К: корпус со скошенной сзади крышкой, рамка по переду, вилка на лицевой стороне
def rs950():
    c=lambda k: poly2([(6+k,1.7+k),(95,1.7+k),(95,46-k),(34+k*.5,46-k),(6+k,20-k*.4)]); body=YZ(c(0),-36,36)+B0(-39,39,93,99,.6,49)+B0(-35.5,35.5,99-.1,100.4,4,46); body=diff(body,B0(-33,33,99.2,102,6.5,43.5),[YZ(poly2([(46+i*7,44.6),(49+i*7,44.6),(49+i*7,47),(46+i*7,47)]),-28,28) for i in range(6)])
    body=diff(body,YZ(poly2([(8.2,3.7),(92.5,3.7),(92.5,42.5),(35,42.5),(8.2,18.5)]),-33.8,33.8))                       # внутри: плата, катушка с якорем и контактами, конденсатор, транзистор, резисторы
    bh=[(x,y) for x in(-26,26) for y in(20,86)]; pcb=B0(-32,32,14,92.45,8,9.6)-union([cyl(3.2,9,5).translate((x,y,0)) for x,y in bh]); post=[cyl(5,4.35,3.68,n=10).translate((x,y,0)) for x,y in bh]; pin=cyl(4,20.4,9.63,n=14).translate((-16,40,0)); CI=cyl(4.1,40,5,n=14).translate((-16,40,0))
    core_=[('Плата',pcb,'plastic_green',(0,0,70)),('Стойка платы',post,'plastic_black',(0,0,20)),('Катушка',tf(cyl(17,19.8,9.65),Tr(-16,40,0))-CI,'copper_wire',(0,0,105)),('Сердечник катушки',pin,'steel',(0,0,140)),('Ярмо',B0(-26,-6,28,30,9.65,31.4),'zinc',(0,-30,105)),('Якорь с контактом',B0(-26,-6,28,52,31.5,32.7)+B0(-18,-14,50,62,31.5,32.3),'zinc',(0,0,170)),('Конденсатор',cyl(16,25,9.65,c2=1).translate((14,34,0)),'plastic_black',(30,0,100)),('Транзистор',B0(6,20,54,59,9.65,24),'plastic_black',(30,20,100)),('Резистор',[tf(cyl(3.2,9,n=10),frame((-26+k*7,72,11.25),(0,1,0))) for k in range(5)],'ceramic',(0,30,90))]
    ears=union([B0(*sorted((s*35.5,s*53.5)),67.5,82.5,.03,1.55)-cyl(5.6,9,-3).translate((s*46,75,0)) for s in(1,-1)]+[YZ(poly2([(70,1.5),(80,1.5),(80,8),(70,8)]),*sorted((s*35.9,s*37.2))) for s in(1,-1)])
    lab=relief(label_fit('РС950К\n12В',44,13),frame((0,34+26,44.6+1.4),(0,0,1),(-1,0,0)),.3); lb2=relief(label_fit('ГОСТ 3940',26,3.6),frame((-14,99.2,36),(0,1,0),(-1,0,0)),.25); return asm(('Корпус',Part([(body,'plastic_black'),(lab,'label'),(lb2,'label')]),None,(0,0,220)),*core_,('Лапа крепления',split(ears),'zinc',lambda c:(math.copysign(30,c[0]),0,0)))
fl=rs950(); m8=connector(8,2,'m','black'); TF=Tr(U(UF),0,0); TM=frame((0,99.25,17.5),(0,1,0),(1,0,0)); fl=Part(fl.bodies+asm(('Вилка',m8,None,(0,60,0))).tf(TM).bodies,kind='relay',h=1.52); F.add(10,fl,TF)
for u,v in FL: scr(u,v,1.56,flat=True,up=8)
# ════════ колодки ════════
c5=connector(5,layout='relay'); c8=connector(8,2,'f','white'); SOC={k:plugged(R_[k],c5,RT[k]) for k in(11,6,13,14)}; F.add(19,c5,[SOC[k] for k in(11,6,13,14)],ex=(0,24,0))
TC8=TF@plugged(m8,c8,TM); F.add(18,c8,TC8,ex=(0,24,0))
# ════════ хомуты ════════
TCL=[Tr(U(u),VH,.02)@Rz(180)@Tr(0,-ha,0) for u in CU]; F.add(4,clip,TCL,ex=(0,0,9))
scr(CU[0],VH,clip.info['at'][0][2,3]+.03+hr,up=16); ZC=clip.info['at'][0][2,3]+.03; scr(CU[1],VH,ZC+2*(hr+.02),up=18)      # под передним — два наконечника «массы»
# ════════ провода ════════
def herm(p,d,q,e,n=11):
    p,d,q,e=map(lambda a: np.array(a,float),(p,d,q,e)); t=np.linspace(0,1,n)[:,None]; return (2*t**3-3*t*t+1)*p+(t**3-2*t*t+t)*d+(3*t*t-2*t**3)*q+(t**3-t*t)*e
WC=['wire_red','wire_yellow','wire_green','wire_blue','wire_black','wire_brown','wire_white','wire_red']
TRK=[]                                                                                        # стволы жгутов: концы проводов обрезаются по ним
def wr(P,D,c):
    m=pipe(np.asarray(P),D,r=0,n=7)
    for t in TRK: m=m-t
    q=split(m); return (max(q,key=lambda b:b.volume()) if q else m,c)
def strands(W,ex=(0,0,25)):
    """провода жгута: где пряди прижаты друг к другу, следующая подрезается по предыдущим"""
    o=[]; K=[]
    for b,c in W:
        w=b.bounding_box(); cl=[q for q,h in K if all(h[i]<w[i+3] and h[i+3]>w[i] for i in range(3)) and (q^b).volume()>.3]; K.append((b,w))
        if cl: d=split(diff(b,cl)); b=max(d,key=lambda t:t.volume())
        o.append(('Провод',b,c,ex))
    return asm(*o).bodies
def tail(T,c,i): p=pt(T,(*c.info['cells'][i],.6)); return p,-vec(T,(0,0,1))*1.                     # точка входа провода в колодку и направление наружу
def fan(T,c,q,dq,Dw=2.4,via=26.,rq=3.,cols=WC):
    """провода от гнёзд колодки, сходящиеся в ствол в точке q по направлению dq"""
    n=len(c.info['cells']); o=[]; dq=np.array(dq,float); dq/=np.linalg.norm(dq); a=np.array([0,0,1.]); b=np.cross(dq,a)
    for i in range(n):
        p,d=tail(T,c,i); h=2*pi*i/n; q_=np.array(q)+rq*(a*math.sin(h)+b*math.cos(h)); L_=np.linalg.norm(q_-p); o.append(wr(herm(p,d*min(via,L_*1.1),q_,dq*L_*.9),Dw,cols[i%8]))
    return o
T0=[(U(306),VT,ZT_),(U(400),VT,ZT_),(U(L-20),VT,ZT_),(U(L+36),VT,ZT_)]
_NB=[m for f in(63,66,70,80,86) if ports(f) for _,_,m in placed(f) if (lambda b: b[3]>690 and b[0]<940 and b[4]>1000)(m.bounding_box())]
def inb(x,z,dx=7.,dz=9.):
    """ось жгута Ø10 вплотную изнутри к обшивке стойки на станции X, высоте Z"""
    w=box(2*dx,320,2*dz,(x,1130,z),'ccc'); B=[q.bounding_box() for q in(m^w for m in _NB) if not q.is_empty()]; return min([b[1] for b in B],default=1190.)-5.4
# под гребнем облицовок стыка 70.029/70.030 — жёлоб X 813…832 (внутри 11,5 мм) для этого жгута; между двумя винтами 88.032 и стенкой жёлоба жгут идёт на X=821
PIL=[(720,1040,2551),(737,1058,2542),(757,1074,2529),(777.7,1069.2,2513.5),(797.5,1062.4,2491.5),(810,1058.5,2464),(821,1055.1,2430),(821,1059.2,2380),(821,1063.6,2325),(821,1065.9,2302),(821,1069.6,2266),(821,1073.1,2240),(821,1078.4,2200),(821,1091,2100),(821,1102.8,2000),(821,1116.8,1900),(821,1130.3,1800),(821,1137.3,1740),(821,1142.3,1700),(821,1148.4,1650),(821,1154,1600),(821,1160.8,1550),(821,1168.7,1505),(824,1172.5,1483),(840,1169,1470),(862,1158,1455),(880,1135,1440),(895,1112,1426),(935,1105,1420)]      # с панели вперёд по стенке, вниз под облицовкой левой передней стойки, через вырез облицовки под левый край щитка (рис. 55 поз. 15)
def strap(p,n,t,s,r=5.3,w=12.,k=1.5):
    """скоба жгута из полосы 12×1,5: лапка на стенке в точке p с нормалью n, жгут вдоль t"""
    h=6.1; q=r+k/2+.35; e=math.degrees(math.asin((h-k/2-.3)/q)); P=[(q+15.,k/2+.35),(q+2.2,k/2+.35),(q,k/2+2.5)]+[(q*math.cos(math.radians(a)),h+q*math.sin(math.radians(a))) for a in np.linspace(0,180+e*.55,20)]
    n=np.array(n,float); t=np.array(t,float); t-=n*(t@n); return tf(on('yz',ext(strip2(P,k),w)).translate((-w/2,0,0)),iLB@frame(p,n,t*s))
UA=math.radians(26.47); uz=np.array(vec(iLB,(0,0,1)),float); tr=harness([(T0+[loc(*q) for q in PIL],10,'c13x2')],up=uz*math.cos(UA)+np.cross((1,0,0),uz)*math.sin(UA));      # поворот ствола — чтобы колодка на конце встала против ответной 55.044
TRK.append(pipe(np.array([(U(300),VT,ZT_),(U(L+20),VT,ZT_)]),10.4,r=0,n=20)); h2=[]
h2+=fan(SOC[11],c5,(U(309),VT,ZT_),(-1,0,0),via=60.)
for k,u in((13,474.),(14,517.)): h2+=fan(SOC[k],c5,(U(u),VT,ZT_),(-1,.12,-.02),via=62.,rq=2.3)                    # концы проводов уходят к стволу жгута
# реле стартера: провода с запасом — петля свисает за кромку панели (так на чертеже) и сверху возвращается в ствол
def loop6():
    o=[]; T=SOC[6]; n=len(c5.info['cells']); uc,yc=373.,151.
    for i in range(n):
        p0,d=tail(T,c5,i); h=2*pi*i/n; a,b=2.5*math.cos(h),2.5*math.sin(h); R=18.+a; q=[p0,p0+d*7]
        for g,z in((172,19),(140,15),(90,6),(40,3),(5,8),(-20,14)): t=math.radians(g); q.append((U(uc-(-R*math.cos(t))),yc+R*1.05*math.sin(t),z+b))
        q+=[(U(uc+30+a*.4),VT+4+a*.3,13.+b*.6),(U(uc+47),VT+.8+a*.6,ZT_+1.4+b*.7),(U(uc+62),VT+a*.4,ZT_-.8+b*.4)]; o.append(wr(spline([tuple(map(float,x)) for x in q],26),2.4,WC[i]))
    return o
h2+=loop6()
# реле 738.3747 без колодки: на каждом ноже свой наконечник
SPT=[]; sp=spade_term('f',6.3,2.6,'white'); si=sp.info; bk=si['back'] if 'back' in si else 24.
for i,(x,y,a) in enumerate(R_[12].info['pins']):
    B=RT[12]@Tr(x,y,.2-1.2)@Rz(a); TS=B@frame((0,0,0),(0,1,0),(0,0,-1)); zc_=float(np.mean([sp.bbox()[0][2],sp.bbox()[1][2]])) if 'zc' not in si else si['zc']
    TS=TS@Tr(-sp.bbox()[0][0]-0.0,0,-si.get('blade_z',.75)); SPT.append(TS); w=TS@si['wire'] if 'wire' in si else TS@Tr(bk,0,zc_)@Ry(90)
    p=w[:3,3]; d=vec(TS,(1,0,0)); h_=2*pi*i/8; q=np.array([U(436),VT,ZT_])+2.4*np.array([0,math.cos(h_),math.sin(h_)]); h2.append(wr(herm(p,d*55,q,np.array([-1,.12,-.02])*46),2.2,WC[i]))
# чехол из ПВХ-трубки на веере проводов у колодки щитка: с места водителя цветных проводов не видно (допущение)
def hood_():
    E_=np.array(loc(*PIL[-1]),float); c_=lambda m: (lambda k: np.array([(k[i]+k[i+3])/2 for i in range(3)]))(m.bounding_box())
    W=[b[0] for b in tr.bodies if 'wire' in str(b[1]) and np.linalg.norm(c_(b[0])-E_)<120]; V=np.vstack([w.to_mesh().vert_properties[:,:3] for w in W]).astype(float)
    B=[b[0] for b in tr.bodies if 'white' in str(b[1]) and 'wire' not in str(b[1]) and np.linalg.norm(c_(b[0])-E_)<60]; bb=max(B,key=lambda m:m.volume()); u=E_-np.array(loc(*PIL[-2]),float); u/=np.linalg.norm(u); K=bb.to_mesh().vert_properties[:,:3].astype(float)
    a=(V@u).min(); V=V[V@u<(K@u).min()+.5]; D_=[np.array(d,float)/np.linalg.norm(d) for d in np.ndindex(3,3,3) if d!=(1,1,1) for d in [tuple(k-1 for k in d)]]
    g=lambda r: Manifold.hull_points(np.vstack([V+d*r for d in D_]).astype(np.float32)); f=lambda m,t,s_: m.trim_by_plane(tuple(float(k) for k in u*s_),float(t*s_))
    e=(K@u).min()-.4; o=f(f(g(1.9),e,-1),a-1.,1); h=o-g(.45)-f(g(.45).translate(tuple(float(k) for k in u*6.)),e-8,1)
    for b in tr.bodies: h=h-b[0]
    q=split(h); return max(q,key=lambda m:m.volume())
F.add(2,Part(tr.bodies+asm(('Скоба жгута',[strap((780,1074.83,2514),(-.3793,-.9214,-.0845),(20,-6.8,-22),1),strap((812,1064.19,2465),(-.4774,-.8757,-.0731),(11.5,-3.6,-30),1)],'zinc',(0,0,0))).bodies+asm(('Чехол колодки',hood_(),'hose',(0,-40,0))).bodies+strands(h2)+asm(('Наконечник',sp,None,(0,15,0),SPT)).bodies),I(),ex=(0,30,0))
# жгут прерывателя и «массы» реле: вдоль кромки к первому хомуту, чёрный провод — под винт хомута, остальные — в общий ствол
t14=harness([([(U(112),VS,ZS),(U(220),VS,ZS),(U(332),VS,ZS)],6)]); TRK.append(pipe(np.array([(U(112),VS,ZS),(U(332),VS,ZS)]),6.3,r=0,n=16)); h14=fan(TC8,c8,(U(114),VS,ZS),(-1,.1,-.05),2.2,30.,1.6)
Tr14=Tr(U(CU[0]),VH,clip.info['at'][0][2,3]+.03)@Rz(180); a=Tr14@rg.info['wire']; h14.append(wr(herm(a[:3,3],a[:3,2]*28,(U(331),VS,ZS+1),(52,14,-10),15),2.6,'wire_black'))
for i,c in enumerate(('wire_brown','wire_yellow','wire_green')): h14.append(wr(herm((U(331),VS-1.5+1.5*i,ZS),(-30,0,0),(U(376),VT+2,ZT_+(i-1)*1.8),(-30,-10,0)),2.2,c))
F.add(16,Part(asm(('Обмотка',t14)).bodies+strands(h14)+asm(('Наконечник «массы»',rg,None,(0,0,20),Tr14)).bodies),I(),ex=(0,30,0))
# провода «массы» электродвигателя вентилятора: наконечники под винтами реле 11 и 12, другой конец — под винтом крепления панели к кузову
MT=[]; print('VH',VH,'ZC',ZC,rg.info['wire'][:3,3]); WAY13=[(404,12,2.2),(403,23,1.75),(403,60,1.75),(405,85,1.75),(420,105,1.75),(450,115,1.75),(478,VH,3.)]; WAY14=[(441.5,12,2.2),(440.5,23,1.75),(440.5,55,1.75),(447,78,1.75),(470,90,1.75),(500,VH-24,3.)]
def mwire(k,way,ang,n):
    u,v=RL[k]; T=Tr(U(u),v,1.55); a=T@rg.info['wire']; TR=Tr(U(CU[1]),VH,ZC+n*(hr+.02))@Rz(ang); b=TR@rg.info['wire']; MT.append(TR); e=b[:3,3]
    P=spline([a[:3,3],*[(U(q[0]),*q[1:]) for q in way],e+b[:3,2]*9,e],60); return asm(('Наконечник',rg,None,(0,10,12),[T,TR]),('Провод',pipe(np.asarray(P),3.0,r=0,n=9)-tf(cyl(5.3,60,-3,n=12),T)-B0(U(u)-7.7,U(u)+7.7,v-9,v+3,-1,1.54),'wire_black'))
F.add(17,mwire(13,WAY13,0,0),I(),ex=(0,0,16)); F.add(17,mwire(14,WAY14,-55,1),I(),ex=(0,0,16))
# ════════ порты ════════
F.port('панель',[Tr(U(u),v,ZF_-SBT) for u,v in DISH],'опорные скобы панели: гайки М6 под выштамповками; щеки скоб приварены к внутренней панели над дверью 66.068 и к поясу крыши 74.065, +Z в кабину',d=6,P=1.0)
F.port('колодки',[SOC[k] for k in(11,6,13,14)]+[TC8,tr.info['ends'][-1]],'гнёзда реле звуковых сигналов, стартера, отключения АКБ, возбуждения генератора; гнездо прерывателя; колодка жгута блока реле к кузовному жгуту — под левым краем щитка')
F.port('масса',MT,'наконечники проводов «массы» под винтом переднего хомута панели',d=5)
F.port('облицовка',Tr(0,(KV0+KV1)/2,HT+TT),'лицо кожуха блока реле, +Z в кабину')
F.port('жгут стойка',[iLB@frame(q,(0,-1,0),(1,0,0)) for q in PIL[6:23]],'ось жгута Ø10 вдоль левой передней стойки в жёлобе под облицовкой стыка рис. 70, +Z в кабину',D=10)
F.view=dict(dir='45,35.26',ex=1.0,local=True,zoom='56.007*1.7',crop=(.36,.38,1,1))
F.notes+=['Рис. 56: построен вариант 32053-07 (правый нижний на чертеже); масштаб — по реле 90.3747 (30 мм): панель 568×165 мм','Рис. 56: место — под кожухом над дверью водителя (руководство по ремонту); панель наклонена 32,5° от вертикали и закрывает угол между бортом и крышей','Рис. 56: номера 16 и 17 на чертеже и в таблице стоят накрест — количества таблицы (4 пятиконтактных гнезда реле и 1 восьмиконтактное прерывателя) соблюдены','Рис. 56: опорные скобы с гайками под четырьмя выштамповками на чертеже не показаны — без них панель не дотянулась бы до изогнутой обшивки','Рис. 56: кожух (строка 8) на чертеже не показан — форма принята; держится двумя винтами строки 9 на ушках панели','Рис. 56: провода «массы» вентилятора прижаты к панели винтом переднего хомута; жгут идёт под облицовкой левой передней стойки (жёлоб поз. 29 и 30 рис. 70) к щитку, как поз. 15 на рис. 55; две скобы жгута на стенке над облицовкой — допущение','Рис. 56: у реле стартера (поз. 6) провода уложены петлёй у нижней кромки панели, как на чертеже']
F.save()
