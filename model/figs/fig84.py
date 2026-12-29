"""Рис. 84 — система отопления: 4 салонных отопителя, насосы, рукава, краны, обдув лобовых стёкол, фильтр и выхлоп подогревателя."""
import sys,os; sys.path.insert(0,os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from registry import *; from layout import *; import core
from rot import blower,fan
import hyd,elec,sheet
F=Fig(84); F.dups(); V=lambda *a: np.array(a,float); X_,Y_,Z_=V(1,0,0),V(0,1,0),V(0,0,1)
# ═════════════ 1. рукава, переходники, хомуты ═════════════
OD,ID=27.0,20.0                                        # рукав 20×3,5 — под хомут АВА19-28
def spig(L=30,d=ID,bead=22.0): return [(0,0),(d/2,0),(d/2,-3),(bead/2,-4.2),(bead/2,-5.8),(d/2,-7),(d/2,-L),(0,-L)]       # наружный контур патрубка Ø20 с зигом: торец z=0, +Z из патрубка
SPIG=rev([(max(0,r+(.16 if r else 0)),z+(.05 if z==0 else 0)) for r,z in spig(29)],28)
def stub_(L,z0=0): return rev(spig(L),24)-cyl(16,L+2,-L-1,n=20)
HOSES={}
def soft(P,sg=16.,st=5.,tol=.18):
    """естественный изгиб рукава: сглаживание трассы гауссом по длине (концы и касательные сохраняются), затем прореживание по кривизне"""
    P=np.asarray(P,float); d=np.r_[0,np.cumsum(np.linalg.norm(np.diff(P,axis=0),axis=1))]; n=max(8,int(d[-1]/st)); t=np.linspace(0,d[-1],n+1); Q=np.stack([np.interp(t,d,P[:,k]) for k in range(3)],1)
    h=d[-1]/n; m=min(int(3*sg/h)+1,n//2); w=np.exp(-.5*(np.arange(-m,m+1)*h/sg)**2); w/=w.sum(); E=np.r_[2*Q[0]-Q[m:0:-1],Q,2*Q[-1]-Q[-2:-m-2:-1]]; S=np.stack([np.convolve(E[:,k],w,'valid') for k in range(3)],1); S[0],S[-1]=Q[0],Q[-1]
    keep=[0,len(S)-1]
    def rdp(a,b):
        if b-a<2: return
        v=S[b]-S[a]; L=np.linalg.norm(v)+1e-9; q=S[a+1:b]-S[a]; e=np.linalg.norm(q-np.outer(q@v/L/L,v),axis=1); i=int(e.argmax())
        if e[i]>tol: keep.append(a+1+i); rdp(a,a+1+i); rdp(a+1+i,b)
    rdp(0,len(S)-1); K=S[sorted(set(keep))]; return K
def hose_(name,pts,r,ends=(None,None),fine=None):
    """рукав по точкам: первая и последняя — на 25 мм внутрь патрубка; концы расточены под зиг"""
    P0=round_path(pts,r,step=None); P0=np.asarray(P0,float); a_,b_=P0[0]+unit(P0[1]-P0[0])*min(26,np.linalg.norm(P0[1]-P0[0])*.95),P0[-1]+unit(P0[-2]-P0[-1])*min(26,np.linalg.norm(P0[-2]-P0[-1])*.95)
    P=np.vstack([P0[:1],soft(np.vstack([a_[None],P0[1:-1],b_[None]])),P0[-1:]]) if len(P0)>2 else P0; s=pipe(P,OD,ID,0,n=18)
    c=[]
    for q,e in((P[0],0),(P[-1],1)):
        if ends[e] is None: d=unit(P[0]-P[1]) if e==0 else unit(P[-1]-P[-2]); c.append(tf(SPIG,frame(q-d*25,-d)))
        elif ends[e] is not False: c.append(ends[e])
    s=diff(s,c); L=float(np.sum(np.linalg.norm(np.diff(P,axis=0),axis=1))); HOSES[name]=(P,L); return Part(s,'hose',kind='hose',L=L,D=OD,d=ID)
cw=fast.clamp_worm(OD+.2); cw_v=fast.clamp_worm(24.2)
CL=[]                                                  # (деталь, рамка, вынос)
def clamps(name,which=(1,1),s=11,a=(0,0),off=48.,part=None):
    P,_=HOSES[name]
    for e in(0,1):
        if which[e]: d=unit(P[1]-P[0]) if e==0 else unit(P[-2]-P[-1]); q=P[0] if e==0 else P[-1]; CL.append((part or cw,frame(q+d*s,d,(0,0,1) if abs(d[2])<.9 else (1,0,0))@Rz(a[e]),V(*HEX[name])-d*off))
ad=Part(union(rev([(8,-28),(9.6,-28),(10,-27.6),(10,-25),(11,-23.8),(11,-22.2),(10,-21),(10,-1.5),(11.4,-1.5),(11.4,1.5),(10,1.5),(10,21),(11,22.2),(11,23.8),(10,25),(10,27.6),(9.6,28),(8,28)],28)),'zinc')      # переходник 6: трубка Ø20 с зигами и упорным буртиком
ADC=rev([(0,-28.1),(10.06,-28.1),(10.06,-25),(11.06,-23.8),(11.06,-22.2),(10.06,-21),(10.06,-1.6),(11.46,-1.6),(11.46,1.6),(10.06,1.6),(10.06,21),(11.06,22.2),(11.06,23.8),(10.06,25),(10.06,28.1),(0,28.1)],24)
vlv=hyd.hand_valve(16,16,kind='tee'); VO=vlv.info['ports'][0]; vz=vlv.info['h']-16.0
vlv=Part([(union(b.trim_by_plane((0,0,-1),-vz),tf(b.trim_by_plane((0,0,1),vz),Rz(90))),m) for b,m in vlv.bodies],low=None,**vlv.info)      # рукоятка — в плоскости отвода
VSOL=union([b for b,_ in vlv.bodies])
H42=62.0; ho42=Part(diff(rev([(8,0),(12,0),(12,24),(13.5,34),(13.5,H42),(10,H42),(10,36),(8,28)],24),tf(VSOL,inv(Tr(13.5,0,VO[2,3])@Ry(90))),tf(SPIG,Tr(0,0,H42-25)@Rx(180))),'hose',kind='hose')      # рукав-переходник 42: Ø16 (кран) → Ø20; z=0 — у крана
def valve_chain(row_ex,T,ex=(0,0,0),e42=(0,0,0),e6=(0,0,0),rot=0):
    """кран в рамке T (z — ось шпинделя наружу, x — отвод) + рукав 42 + переходник 6; возвращает рамку конца переходника (+Z в сторону рукава)"""
    F.add(8,vlv,T,ex=ex); O=T@Tr(13.5,0,VO[2,3])@Ry(90); d=O[:3,2]; F.add(49,ho42,O,ex=e42); A=O@Tr(0,0,H42-25+28); F.add(6,ad,A,ex=e6)
    xk=(0,0,1) if abs(d[2])<.9 else (0,-1,0); CL.append((cw_v,frame(pt(O,(0,0,10)),d,xk)@Rz(rot),V(*ex)*.5+V(*e42)*.5)); CL.append((cw,frame(pt(O,(0,0,H42-11)),d,xk)@Rz(rot),V(*e42)*.5+V(*e6)*.5)); return A@Tr(0,0,28)
def on_ad(E): return E[:3,3]-E[:3,2]*26.4                # начало рукава на переходнике (зазор 0,1 до буртика)
def scr(d,L):
    """саморез с полукруглой головкой: z=0 — под головкой, стержень вниз"""
    pr=[(0,0),(d*.42,0)]; z=0.
    while z>-L+d*1.1: pr+=[(d*.42,z-.3),(d*.5,z-.75),(d*.42,z-1.2)]; z-=1.6
    return union(rev(pr+[(d*.42,-L+d*.8),(0,-L)],10),rev([(0,-.1),(d*.98,-.1),(d*.98,.3),(d*.78,d*.42),(d*.3,d*.62),(0,d*.64)],16)-box(d*1.0,.9,2,at=(0,0,d*.38),a='ccl')-box(.9,d*1.0,2,at=(0,0,d*.38),a='ccl'))
# ═════════════ 2. салонный отопитель (строка 1) ═════════════
HW,HH,HZ=320.0,232.0,18.0                               # ширина, высота короба, подъём над полом
def heater():
    """x — вдоль короба (патрубки на +x), y — от решётки (y=0) к вентилятору, z=0 — пол"""
    w,h,z0=HW,HH,HZ; D1=60.0; B=[]; g=1.2; zc=z0+h/2; on_y=lambda y: frame((0,y,zc),(0,1,0),(1,0,0))     # лок. x=x, y=−z
    sk=lambda a,b,r: rect2(a,b,r)
    out=union(tf(ext(sk(w,h,6),D1),on_y(0)),tf(hull(ext(sk(w-2,h-2,6),.5),ext(circ2(229,n=40),.5,24)),on_y(D1-.6)),tf(cyl(226,42,n=44),on_y(D1+23)))
    inn=union(tf(ext(sk(w-2*g,h-2*g,5),D1+1),on_y(-1.0)),tf(hull(ext(sk(w-6,h-6,5),.5),ext(circ2(225.5,n=40),.5,23)),on_y(D1-.7)),tf(cyl(223.6,50,n=44),on_y(D1+20)))
    s=out-inn; ye=D1+65.0
    s=s+tf(tube(230,220,2.0,n=44),on_y(ye-2))                                                                     # отбортовка обечайки
    ports_=[(w/2,34,zc-h/2+36),(w/2,34,zc+34)]
    s=s-union([tf(cyl(23,6,-3,n=20),frame(p,(1,0,0))) for p in ports_]); s=s+union([box(20,D1-6,1.6,at=(sx*(w/2-34),D1/2,z0+1),a='ccl') for sx in(-1,1)])
    fh=[(sx*(w/2-60)-sx*16,D1/2+y,2.1) for sx in(-1,1) for y in(-28,28)]; sc=scr(5,16); hol=[cyl(5.6,8,-6,n=12).translate(p) for p in fh]
    feet=[diff(union(box(28,86,2,at=(sx*(w/2-60)-sx*13,D1/2,.05),a='ccl'),box(2,86,z0-.05,at=(sx*(w/2-60),D1/2,.05),a='ccl'),box(18,86,2,at=(sx*(w/2-60)+sx*8,D1/2,z0-2.),a='ccl')),hol) for sx in(-1,1)]
    B+=[('Кожух',s,'paint_frame'),('Лапа',feet,'paint_frame',(0,0,-85)),('Саморез',[tf(sc,Tr(*p)) for p in fh],'zinc',(0,0,-32))]
    # решётка из просечно-вытяжного листа с рамкой
    cx,cz=w-14,h-14
    gr=[tf(union([tf(box(520,1.5,1.2,at=(0,0,zz),a='ccl'),Tr(k*15.0,0,0)@Rz(sg*32)) for k in range(-26,27)])^ext(rect2(cx,cz),4,-1),on_y(1.0)) for sg,zz in((1,.6),(-1,1.7))]
    B.append(('Решётка',Part([(q,'steel_dark') for q in gr]+[(tf(ext(rect2(w-3,h-3,4)-rect2(cx-4,cz-4,3),2.6),on_y(.7)),'steel_dark')]),None,(0,-240,0)))
    # радиатор: боковые бачки (полые), трубки, пластины, патрубки
    y0,y1=9.0,55.0; yc=(y0+y1)/2; zt0,zt1=z0+5,z0+h-5; RO=[(yy,z) for z in np.linspace(zt0+16,zt1-16,9) for yy in(yc-11,yc+11)]
    tk=[tf(ext(rect2(24,y1-y0,6),zt1-zt0)-ext(rect2(20,y1-y0-4,4),zt1-zt0-4,2),Tr(sx*(w/2-17),yc,zt0)) for sx in(-1,1)]
    tb=[box(w-54,2.6,15,at=(0,yy,z),a='ccc') for yy,z in RO]; sl_=[box(w-50,2.7,15.1,at=(0,yy,z),a='ccc') for yy,z in RO]; bores=[tf(cyl(20,12,-6,n=24),frame((w/2-5,p[1],p[2]),(1,0,0))) for p in ports_]
    fc=rect2(y1-y0-4,zt1-zt0-4,0,(yc,(zt0+zt1)/2)); fc=fc-CrossSection.batch_boolean([rect2(2.7,15.1,0,q) for q in RO],OpType.Add); fs=on('yz',ext(fc,.6)); fn=[mv(fs,x,0,0) for x in np.linspace(-w/2+36,w/2-36,24)]
    ER=(0,-110,0); B+=[('Бачок радиатора',[diff(t,sl_,bores) for t in tk],'brass',ER),('Патрубок',[tf(stub_(39.9),frame((w/2+35,p[1],p[2]),(1,0,0))) for p in ports_],'brass',(40,-110,0)),('Трубка радиатора',tb,'copper',ER),('Пластина радиатора',fn,'alu',(0,-175,0))]
    # крестовина электродвигателя, крыльчатка, кольцевая решётка
    ym=96.0; ringm=tf(tube(72,66.6,16,n=36),on_y(ym-1)); arms=[tf(tf(box(82,14,2,at=(74,0,0),a='ccl'),Rz(45+90*i)),on_y(ym+6)) for i in range(4)]
    face=tf(diff(ext(circ2(72,n=36),2.0),[cyl(24,8,-3)]+[cyl(5.6,8,-3,n=12).translate((x,0,0)) for x in(-23,23)]),on_y(ym-3)); B.append(('Крестовина электродвигателя',union([ringm,face]+arms)^tf(cyl(223.2,60,n=44),on_y(ym-20)),'steel_dark',(0,115,0)))
    rot_=fan(196,6,b=20,bore=8,kind='plastic'); B.append(('Крыльчатка',tf(rot_.bodies[0][0],on_y(ym-22)),'plastic_black',(0,75,0)))
    dsk=ext(circ2(222,n=48)-circ2(70,n=36),1.4)
    sl=[]
    for rr,n_,ll in((92,18,20),(76,15,20),(60,12,19),(45,9,18)):
        for i in range(n_): sl.append(tf(ext(slot2(ll,9.5),8,-3),Rz(360*i/n_)@Tr(rr,0,0)@Rz(90)))
    dome=diff(union(dsk,rev([(35,0),(37,0),(37,9),(35,9)],36)),sl); B.append(('Решётка вентилятора',tf(dome,on_y(ye-3.6)),'plastic_black',(0,150,0)))
    # поворотная заслонка-отражатель на оси с рукояткой
    xh=-(w/2-14); pl=(rect2(96,214,24).translate((48,0))+rect2(40,214,3).translate((20,0)))-circ2(150,(-28,-58),n=40); pl=ext(pl,1.4,-.7); pl=(pl-cyl(8.8,240,-120,n=16).rotate((90,0,0)))+tube(9,6.2,196,-98,n=16).rotate((90,0,0))
    TH=frame((xh,ye+12,zc),unit((math.sin(math.radians(52)),-math.cos(math.radians(52)),0)),(math.cos(math.radians(52)),math.sin(math.radians(52)),0))
    B.append(('Заслонка',tf(pl,TH),'paint_frame',(0,210,0))); zr=zc+HH/2-6; B.append(('Ось заслонки',pipe([(xh,ye+12,zc-108),(xh,ye+12,zr+14),(xh,ye-30,zr+14),(xh+66,ye-34,zr+14)],6,r=9,n=10),'steel_bright',(0,0,250))); B.append(('Рукоятка',ball(13,(xh+70,ye-34,zr+14))-cyl(6.1,20,-10,n=10).rotate((0,90,0)).translate((xh+58,ye-34.3,zr+14)),'plastic_black',(45,0,250)))
    B.append(('Ушко заслонки',[box(2,ye+18-(D1-3),16,at=(xh-9,(ye+18+D1-3)/2,z-8),a='ccl')+box(20,16,2,at=(xh-1,ye+10,z-1),a='ccl')-cyl(6.3,20,z-10).translate((xh,ye+12,0)) for z in(zc-104,zc+104)],'steel_dark',(-70,0,0)))
    MF=on_y(ym-3)@Tr(0,0,2.0)@Rx(180)      # торец электродвигателя на лицевой щеке крестовины, вал к радиатору (−y)
    p=asm(*B,kind='heater'); p.info['motor']=MF; p.info['p']=[frame((w/2+35,q_[1],q_[2]),(1,0,0)) for q_ in ports_]; return p
ht=heater(); HP=ht.info['p']
# места: (рамка пола, вынос)
FZ=FLOOR_Z; TH_={'L1':Tr(-930,1130,FZ+1.2)@Rz(180),'L2':Tr(-2405,1130,FZ+1.2)@Rz(180),'L3':Tr(-4462,1002,FZ+1.2)@Rz(-90),'R1':Tr(-2120,-1150,FZ+1.55)}      # у стен ковёр поднят на галтель
HX={'L1':(0,170,70),'L2':(0,170,70),'L3':(-150,170,30),'R1':(0,-170,70)}
for k,T in TH_.items(): F.add(1,ht,T,ex=HX[k])
hp=lambda k,i: TH_[k]@HP[i]                             # патрубок i (0 — нижний, 1 — верхний) отопителя k
F.port('электродвигатель',[TH_[k]@ht.info['motor'] for k in('L1','L2','L3','R1')],'место электродвигателя МЭ255 (строка 51.025) в крестовине отопителя: рамка торца передней крышки, +Z по валу (к крыльчатке); корпус Ø≤66, длина ≤95 (сзади проходит кольцевую решётку Ø70), вал Ø8, вылет 12…20 (ступица крыльчатки на 4…11 мм от торца); отверстия под 2 шпильки М5 на ±23 по X; порядок: левые передний, средний, задний, правый',D=66.,d=8.)
stub_at=lambda T,i=25: T[:3,3]-T[:3,2]*i
# ═════════════ 3. насос 351.3730 (строка 7) ═════════════
def pump():
    """ось по Z к патрубку входа; z=0 — торец входного патрубка, корпус вниз; выход — +X в плоскости улитки; лапа на −Y"""
    B=[]; z1=-34.0; vol=rev([(0,z1-24),(31,z1-24),(33,z1-22),(33,z1-6),(30,z1-1),(14,z1+4),(0,z1+4)],36); ot=tf(stub_(40),frame((58,20,z1-14),(1,0,0))); oc=hull(tf(cyl(25,2,26,n=24),frame((0,20,z1-14),(1,0,0))),box(4,30,20,at=(0,16,z1-24),a='ccl'),box(16,4,16,at=(10,30,z1-22),a='ccl'))
    z2=z1-24; m=elec.motor(54,82,shaft=(5,17),bolts=0,leads='c2',color='zinc_white'); mb=[(tf(b,Tr(0,0,z2-82.0)),q) for b,q in m.bodies]
    lg=[tf(rbox(12,14,20,2,(31,0,z2-2),'ccl'),Rz(a)) for a in(60,180,300)]; own_=[b for b,q in mb if b.bounding_box()[5]>z2-6]; hs=union([vol,oc]+lg)
    hs=diff(hs,cyl(57,30,z2-29.99,n=44),own_,cyl(5.4,20,z2,n=14),cyl(54,14,z1-18,n=40),cyl(16,24,z1-5,n=20),tf(cyl(16,40,-26,n=16),frame((58,20,z1-14),(1,0,0))))      # полость крыльчатки Ø54, вход Ø16 по оси, выход по касательной
    hs=union(hs,rev(spig(37.9),24)-cyl(16,46,-41,n=20),ot-oc-cyl(54,14,z1-18,n=40)); B.append(('Корпус насоса',hs,'plastic_black',(0,0,330)))
    imp=union(cyl(50,1.8,z1-16.6,n=36),cyl(12,11,z1-16.6,n=20),[tf(box(16,1.6,8,at=(16,0,z1-15),a='ccl'),Rz(60*i)) for i in range(6)])-cyl(5.05,13.1,z1-17,n=14); B.append(('Крыльчатка',imp,'plastic_white',(0,0,270)))
    B.append(('Электродвигатель',Part(mb),None,(0,0,0)))
    zb=z2-42.; bd=tf(ext(strip2([(28.6*math.cos(math.radians(a)),28.6*math.sin(math.radians(a))) for a in range(10,351,10)],2.0,0,side=0),24,-12),Tr(0,0,zb)@Rz(-90)); base=box(70,2.5,26,at=(0,-41.0,zb-13),a='ccl'); leg=[box(3,14,24,at=(sx*12,-34.5,zb-12),a='ccl') for sx in(-1,1)]
    s=diff(union(bd,base,leg),tf(cyl(6.4,20,-10,n=12),frame((-27,-41,zb),(0,1,0))),tf(cyl(6.4,20,-10,n=12),frame((27,-41,zb),(0,1,0))),cyl(55.1,30,zb-15,n=40)); B.append(('Скоба крепления',s,'steel_dark',(0,0,-300)))
    B.append(('Саморез',[tf(scr(5,16),frame((x,-39.7,zb),(0,1,0))) for x in(-27,27)],'zinc',(0,14,-265)))
    p=asm(*B,kind='pump'); p.info['out']=frame((58,20,z1-14),(1,0,0)); p.info['plug']=Tr(0,0,z2-82.0)@m.info['plug']; p.info['h']=42.25; return p
pm=pump()
# ═════════════ 4. фланец с двумя кранами на патрубке головки ═════════════
S0=port(3,'отвод отопителя',F.base)[0]; a0=S0[:3,2]; ax_x=V(0,1,0); up_=unit(np.cross(a0,ax_x)); up_=up_ if up_[2]>0 else -up_
OFF=0.0; TF4=np.eye(4); TF4[:3,0]=ax_x; TF4[:3,1]=np.cross(a0,ax_x); TF4[:3,2]=a0; TF4[:3,3]=S0[:3,3]+up_*OFF-a0*11.4; sy=1 if TF4[2,1]>0 else -1       # x — влево по машине (от торца выпускного коллектора), y — вверх/вниз
VANG=45.0; VR=46.0; VZ=-18.0; VFI=8.0                                # как на чертеже: оба крана с одной стороны, вверх и вниз под 45°; сторона — левая: справа, в 5 мм от рукава, стоял торец выпускного коллектора; оси кранов — в зазоре между головкой и накладкой капота 89.002
ZP0,ZP1=-16.5,-9.5                                       # щека фланца
def flange4():
    """щека с двумя ушками, глухой стакан на патрубок Ø25 (вода возвращается кольцом к каналам), две бобышки М16×1,5 под краны"""
    yo=-sy*OFF; pl=ext(CrossSection.batch_hull([circ2(68,n=40)]+[circ2(28,(0,q*45),16) for q in(-1,1)]),ZP1-ZP0,ZP0); s=[pl,cyl(58,1.2,ZP1-.05,n=40,c=.4),rev([(0,ZP0),(18.6,ZP0),(19.5,ZP1+1),(19.5,12.6),(18.6,13.6),(0,13.6)],36).translate((0,yo,0))]
    dd=[(math.cos(math.radians(a)),sy*math.sin(math.radians(a)),0) for a in(VANG,-VANG)]; s+=[tf(cyl(21,VR-14,14,c=.8,n=24),frame((0,0,VZ),d)) for d in dd]+[cyl(33,-3.6-ZP0,ZP0,n=30,c=1.2).translate((8,0,0))]
    return diff(union(s),cyl(34,25.3,-14,n=32).translate((0,yo,0)),cyl(25.1,40,-30,n=28).translate((0,yo,0)),[cyl(11,30,-25,n=16).translate((0,x,0)) for x in(-45,45)],[tf(fast.tap(16,1.5,18),frame((0,0,VZ),d)@Tr(0,0,VR-18)) for d in dd],[tf(cyl(9,VR-8,-1,n=16),frame((-3,0,VZ+1.9),d)) for d in dd])
f4=flange4(); own=[tf(b,inv(TF4)) for _,_,b in placed(3,[60],F.base)]; bh4=[tf(b,inv(TF4)) for _,_,b in placed(3,[15,62,63],F.base) if np.linalg.norm(np.array(b.bounding_box())[:3]-S0[:3,3])<120]
f4=diff(f4,own+[box(*(np.array(b.bounding_box())[3:]-np.array(b.bounding_box())[:3]+1.6),at=(np.array(b.bounding_box())[:3]+np.array(b.bounding_box())[3:])/2,a='ccc') for b in bh4]); f4=max(f4.decompose(),key=lambda q:q.volume())
EF=V(-170,-330,170); F.add(4,Part(f4,'alu_cast'),TF4,ex=EF)
def v_frame(a,sg):
    d=V(math.cos(math.radians(a)),sy*math.sin(math.radians(a)),0); o=V(sg*math.sin(math.radians(a)),-sy*abs(math.cos(math.radians(a))),0); T=TF4@frame((0,0,VZ)+d*(VR+.1),d,o); return T@Rz(math.copysign(VFI,(T@Rz(20))[:3,0]@a0-(T@Rz(-20))[:3,0]@a0)*-1)
dv=lambda T,k: V(*(T[:3,2]*k)); do=lambda T,k: V(*(T[:3,0]*k))
TVA,TVB=v_frame(VANG,1),v_frame(-VANG,1)                  # А — верхний: рукав влево-вниз (левый контур), Б — нижний: рукав вправо-вниз (правый контур)
EA=valve_chain(0,TVA,ex=EF+dv(TVA,70),e42=EF+do(TVA,75)+dv(TVA,35),e6=EF+do(TVA,150)+dv(TVA,35),rot=0); EB=valve_chain(0,TVB,ex=EF+dv(TVB,70),e42=EF+do(TVB,75)+dv(TVB,35),e6=EF+do(TVB,150)+dv(TVB,35),rot=0)
# ═════════════ 5. труба подводящая правая с двумя кранами ═════════════
def axis24():
    """ось прямого участка трубы 24 рис. 17 (от термостата к верхнему бачку) — по сечениям готовой детали"""
    b=placed(17,[25])[0][2]; q=[]
    for y in(-220.,-480.): c=np.array((b^box(400,.4,400,at=(600,y,1450),a='ccc')).bounding_box()); q.append((c[:3]+c[3:])/2)
    return q[0],unit(q[1]-q[0])
A24,D10=axis24(); L10=340.0; D10o,D10i=44.0,40.3; O10=A24+D10*((-196.-A24[1])/D10[1]); T10=frame(O10,D10,(0,0,1)); at10=lambda t: O10+D10*t; TC_,TD_=42.0,182.0      # места кранов В и Г вдоль трубы
def pipe10():
    """труба-муфта: надета на трубу 24 рис. 17 и пропаяна по торцам, две бобышки М16×1,5 под краны"""
    s=rev([(D10i/2,0),(D10i/2+.8,0),(D10o/2,1.2),(D10o/2,5),(D10o/2+1.4,6.5),(D10o/2+1.4,8.5),(D10o/2,10),(D10o/2,L10-10),(D10o/2+1.4,L10-8.5),(D10o/2+1.4,L10-6.5),(D10o/2,L10-5),(D10o/2,L10-1.2),(D10i/2+.8,L10),(D10i/2,L10)],40); b=[]; h=[]
    for t,d in((TC_,UPC),(TD_,DND)): w=inv(T10)@frame(at10(t),d,D10); b.append(tf(cyl(25,BO,12,c=1,n=24)+hull(cyl(27,1,20.0),cyl(32,.5,16)),w)); h.append(tf(fast.tap(16,1.5,BO),w@Tr(0,0,14)))
    core_=cyl(D10i,L10+2,-1,n=40); return diff(union([s]+[x-core_ for x in b]),h)
perp=lambda v: unit(np.asarray(v,float)-D10*(np.asarray(v,float)@D10)); UPC,DND=perp((0,0,1)),perp((0,0,-1)); BO=21.0
E10=V(0,0,360); F.add(10,Part(pipe10(),'zinc'),T10,ex=E10)
F.port('труба подводящая правая',[T10@Rx(180),T10@Tr(0,0,L10)],'труба 10 надета муфтой на прямой участок трубы 24 рис. 17 (3205-70-1303012-10): торцы муфты, +Z вдоль трубы; наружный Ø44, внутренний Ø40,3',D=44.)
F.port('отверстия под краны отопления',[frame(at10(t)+d*20,d) for t,d in((TC_,UPC),(TD_,DND))],'в трубе 24 рис. 17 под бобышками нужны два отверстия Ø12: центр на стенке трубы, +Z наружу; через них жидкость из отопителей возвращается в трубу',D=12.)
HV=12+BO+.1; YAWD=math.radians(-24.)                    # опорная плоскость крана над осью трубы; поворот отвода крана Г к оси машины
TVC=frame(at10(TC_)+UPC*HV,UPC,(-1,0,0)); TVD=frame(at10(TD_)+DND*HV,DND,(-math.cos(YAWD),-math.sin(YAWD),0))
F.add(8,vlv,TVC,ex=E10+V(0,0,70)); ED=valve_chain(0,TVD,ex=E10+V(0,0,-70),e42=E10+TVD[:3,0]*75+V(0,0,-70),e6=E10+TVD[:3,0]*150+V(0,0,-70),rot=0)
# ═════════════ 6. обдув: радиатор 21, труба 20, шланг 19, вентилятор 18, воздуховоды 12, 13, 17 ═════════════
ZD0=1552.9; TR=Tr(1128,0,ZD0)@Rz(-2.29)@Rx(.35); TL=Tr(1128,0,ZD0)@Rz(-.26); LD,LL=860.0,720.0      # правая и левая панели лежат на щитке рис. 65: x вперёд, y по борту, z=0 — дно у передней стенки
SHY=lambda y1: np.array([[1,0,0,0],[0,0,-1,y1],[0,1,0,0],[0,0,0,1.]])             # эскиз (x,z) → вдоль y
def sec_deep(o=0): return poly2([(-44+o,o-1.7),(0-o,o),(0-o,50),(9-o,64),(9-o,72 if o else 64),(-3+o,72 if o else 67),(-3+o,67),(-13+o,54-o),(-17+o,50-o),(-44+o,50-o)])
def sec_thin(o=0): return poly2([(-18+o,38+o),(-o,38+o),(-o,58),(3-o,66),(3-o,72 if o else 66),(-3+o,72 if o else 66),(-3+o,66),(-6+o,58-o),(-18+o,58-o)])
def duct(right):
    """панель воздуховода: короб с щелевым соплом по верхней передней кромке; у левой панели за проёмом щитка — переход к узкому концу между стенкой щитка и стеклом"""
    pr=lambda y0,y1,sec: tf(ext(sec,y1-y0),SHY(y1))
    W0,W1=190.,290.                                      # клин в плане: дно и верх на полной высоте до торцовой стенки, как на чертеже
    nd=lambda o: poly2([(-17+o,49),(-o,49),(9-o,64),(9-o,72 if o else 64),(-3+o,72 if o else 67)]); nt=lambda o: poly2([(-6+o,57),(-o,57),(3-o,66),(3-o,72 if o else 66),(-3+o,72 if o else 66)]); at_=lambda q,y: tf(ext(q,.3),SHY(y))
    def tr(o): return union(hull(at_(poly2([(-44+o,o-1.7),(-o,o),(-o,50-o),(-44+o,50-o)]),W0),at_(poly2([(-18+o,o),(-o,o),(-o,50-o),(-18+o,50-o)]),W1-o)),hull(at_(nd(o),W0),at_(nt(o),W1+o)))
    if right: A=pr(-LD,-3,sec_deep()); B=pr(-LD+1,10,sec_deep(1.0))
    else: A=union(pr(3,W0,sec_deep()),tr(0),pr(W1-.3,LL,sec_thin())); B=union(pr(-10,W0-.2,sec_deep(1.0)),tr(1.0),pr(W1+.7,LL-1,sec_thin(1.0)),pr(W1-2,W1+2,poly2([(-17,39),(-1,39),(-1,49),(-17,49)])))
    s=A-B; sg=-1 if right else 1; Y=[y for y in range(70,870,100) if y<(LD if right else LL)-20 and (right or not W0-5<y<W1+10)]
    rib=[tf(ext(poly2([(-7,53),(-2,50),(7,62),(-3,64)]) if right or y<W0 else poly2([(-5,59),(-.5,58),(2,65),(-2.5,65)]),1.2),SHY(sg*y+.6)) for y in Y]                              # перемычки щели
    hem=lambda a,b,q: tf(ext(strip2(q,1.0,2),b-a),SHY(b)); s=union([s]+rib+([hem(-LD+3,-3,[(-3.4,66.4),(-9,69),(-15,64.5)])] if right else [hem(3,W0,[(-3.4,66.4),(-9,69),(-15,64.5)]),hem(W1,LL,[(-3.3,65.6),(-7,68),(-11,64.5)])]+[hull(at_(strip2([a,b],1.0,0),W0),at_(strip2([c,d],1.0,0),W1)) for a,b,c,d in(((-3.4,66.4),(-9,69),(-3.3,65.6),(-7,68)),((-9,69),(-15,64.5),(-7,68),(-11,64.5)))]))      # завальцованная кромка
    if not right: s=s+(pr(-6,16,sec_deep(1.1)^rect2(80,46,0,(-20,22)))-pr(-20,20,sec_deep(2.3)))        # внутренняя накладка стыка
    for y in BY[right]: s=diff(s,cyl(9,12,-6,n=16).translate((-26,y,0)),cyl(6.6,14,46,n=14).translate((-26,y,0)))
    if right: s=diff(s,box(34,180,6,at=(-22,YB,-4),a='ccl'))
    return s
BY={True:(-310.,-820.),False:(45.,222.)}
YB=-456.0; ED1=V(0,0,760); EL=ED1+V(0,60,0)
d13=duct(True); d12=duct(False); 
S17=[(-22+du,YB+dy) for dy in(-104,104) for du in(-11.5,11.5)]
def studw(x,y,z,up=1,L=11.5): return tf(union(cyl(9,1.02,-1.0,n=14),fast.rod(6,1.0,L)),Tr(x,y,z)@(I() if up>0 else Rx(180)))      # приварная шпилька М6
F.add(13,asm(('Панель воздуховода',diff(d13,[cyl(6.2,8,-4,n=12).translate((x,y,0)) for x,y in S17]),'paint_black'),('Шпилька приварная М6',[studw(x,y,.9-.04*abs(x),-1,L=21) for x,y in S17],'zinc',(0,0,-45))),TR,ex=ED1); q12=split(d12); F.add(12,asm(('Панель воздуховода',q12[0],'paint_black'),*([('Накладка стыка',q12[1:],'paint_black',(0,-60,0))] if len(q12)>1 else [])),TL,ex=EL)
ZF17=-121.0; CU=-79.0
FZ17=lambda x: -7.4+.077*x                             # верх фланца 17 — под обивкой щитка (панель зажата между 13 и 17)
def duct17():
    sh=np.array([[1,0,0,0],[0,1,0,0],[.077,0,1,-7.4],[0,0,0,1.]]); f=tf(ext(rect2(42,234,5,(-22,YB))-rect2(33.5,178,3,(-22,YB)),1.5,-1.5),sh); b=ext(rect2(82,156,6,(CU,YB))-rect2(48,108,4,(CU,YB)),1.5,ZF17)
    q=lambda o,t,d: hull(tf(ext(rect2(35.5-o,180-o,4,(-22,YB)),t,-1.5-d),sh),ext(rect2(50.4-o,110.4-o,4,(CU,YB)),t,ZF17+1.4-(1 if o else 0)))
    s=union(f,b,q(0,.3,0)-q(2.4,.4,-.1)-tf(ext(rect2(33.1,177.6,3,(-22,YB)),3,-2.2),sh)-ext(rect2(48,108,4,(CU,YB)),3,ZF17-.2))
    return diff(s,[cyl(7,9,-14,n=14).translate((x,y,0)) for x,y in S17],[cyl(7,6,ZF17-2,n=14).translate((x,y,0)) for x,y in SB])
SB=[(CU+du,YB+dy) for du in(-33.5,33.5) for dy in(-70,70)]; ns=F.P(14)
F.add(17,Part(duct17(),'paint_grey'),TR,ex=(0,0,520)); F.add(14,ns,[TR@Tr(x,y,FZ17(x)-1.63)@Ry(-4.4)@Rx(180) for x,y in S17],ex=(0,0,640))
ZC=-207.0; RH=72.0; U0,U1=CU-30,CU+30                   # ось ротора (z), корпус по u
yz=lambda s: tf(s,np.array([[0,0,1,0],[1,0,0,YB],[0,1,0,0],[0,0,0,1.]]))       # эскиз (y,z), выдавливание +u
shp=lambda o: CrossSection.batch_hull([circ2(2*(RH-o),(0,ZC),48),rect2(2*(RH-o),20,0,(0,ZF17-9))])
def housing():
    top=ZF17-1.6; s=yz(ext(shp(0),U1-U0,U0))-yz(ext(shp(1.2),U1-U0-2.4,U0+1.2))-yz(ext(circ2(138,(0,ZC),48),6,U1-3)); s=s-box(200,300,100,at=(CU,YB,top-.0),a='ccl')
    fl=ext(rect2(82,156,6,(CU,YB))-rect2(48,108,4,(CU,YB)),1.5,top); s=union(s-ext(rect2(48,108,4,(CU,YB)),4,top-2),fl)
    s=s+yz(ext(ring_e:=(CrossSection.batch_hull([circ2(2*RH+16,(0,ZC),48),rect2(2*RH+16,20,0,(0,ZF17-20))])-shp(1.3))^rect2(400,400,0,(0,ZF17-206)),1.5,U1-1.5))      # отбортовка под диск
    col=tf(rev([(39,-6),(40,-6),(40,20),(41.6,22),(40,24),(40,30),(39,30)],44),frame((U0+.6,YB,ZC),(-1,0,0))); s=s-tf(cyl(78,20,-10,n=44),frame((U0,YB,ZC),(-1,0,0))); s=s+col
    sp=[(math.cos(math.radians(a))*(56.5+(a-125)*.058),math.sin(math.radians(a))*(56.5+(a-125)*.058)+ZC) for a in range(125,361,15)]; s=s+yz(ext(strip2(sp,1.2,0),U1-U0-3,U0+1))                    # спираль улитки
    for y,z in HB: s=s-tf(cyl(5.6,10,-5,n=12),frame((U1,YB+y,ZC+z),(1,0,0)))
    return s
HB=[(75.5*math.cos(math.radians(a)),75.5*math.sin(math.radians(a))) for a in(200,235,305,340)]
F.add(24,asm(('Корпус улитки',diff(housing(),[cyl(6.2,6,ZF17-4,n=12).translate((x,y,0)) for x,y in SB]),'paint_grey'),('Шпилька приварная М6',[studw(x,y,ZF17-1.65,1,L=13.1) for x,y in SB],'zinc',(0,0,40))),TR,ex=(0,0,230)); F.add(14,ns,[TR@Tr(x,y,ZF17+1.63) for x,y in SB],ex=(0,0,370))
OU=lambda u: TR@frame((u,YB,ZC),(-1,0,0),(0,1,0))      # рамка оси вентилятора: +Z назад по машине (к шлангу)
RD=2*(RH+7.5)
gsk=Part(diff(ext(circ2(RD,n=48)-circ2(140,n=48),1.0),[tf(cyl(6,4,-1,n=12),Tr(0,0,0)@Tr(y,z,0)) for y,z in HB]),'gasket')
def pat(P): return [(y,z) for y,z in P]
MU=np.array([[0,0,-1,0],[1,0,0,0],[0,-1,0,0],[0,0,0,1.]])
def disc21():
    s=rev([(12.5,-18),(36,-18),(37.5,-17),(37.5,-1.5),(RD/2,-1.5),(RD/2,0),(39,0),(39,-19.5),(12.5,-19.5)],48); s=diff(s,[cyl(6,4,-3,n=12).translate((y,-z,0)) for y,z in HB],[cyl(5.6,8,-22,n=12).translate((x,0,0)) for x in(-22,22)])
    sc=fast.bolt(5,10,head_='pan'); nt=fast.nut(5); return asm(('Диск',s,'steel_dark'),('Винт М5',[tf(sc.bodies[0][0],Tr(y,-z,0)) for y,z in HB],'zinc',(0,0,45)),('Гайка М5',[tf(nt.bodies[0][0],Tr(y,-z,-4.1)@Rx(180)) for y,z in HB],'zinc',(0,0,-45)))
# рамка диска: z=0 — наружная (к двигателю) плоскость, +Z вперёд по машине
DU=lambda u: TR@frame((u,YB,ZC),(1,0,0),(0,1,0))       # +Z вперёд: лок. x=y, лок. y=−(−z)… см. ниже
gd=diff(ext(circ2(RD,n=48)-circ2(140,n=48),1.0),[cyl(6,4,-1,n=12).translate((y,z,0)) for y,z in HB]); ysg=1.0 if (DU(0)[:3,1]@V(0,0,1))>0 else -1.0
F.add(25,Part(gd if ysg>0 else gd.mirror((0,1,0)),'gasket'),DU(U1),ex=(130,0,230)); D21=disc21() if ysg<0 else disc21().mirror('y'); F.add(21,D21,DU(U1+2.6),ex=(180,0,230))
UC=U1+2.6-19.5                                          # дно чашки диска (сторона ротора)
F.add(20,Part(diff(ext(circ2(70,n=40)-circ2(25,n=24),1.0),[cyl(5.6,4,-1,n=12).translate((x,0,0)) for x in(-22,22)]),'gasket'),DU(UC+1.5),ex=(225,0,230))
UM=UC+2.6; LM=57.0; mt=elec.motor(56,LM,shaft=(8,37),bolts=0,leads=None,flat=False); mb=[]
for b,m in mt.bodies:
    if m=='steel_bright': b=union(b^cyl(12,LM+41-11.2,0,n=20),tf(fast.rod(8,1.25,11.3),Tr(0,0,LM+41-11.3)))
    mb.append((b,m))
sn=fast.nut(5); AX=[('Электродвигатель',Part(mb),None),('Шпилька М5',[tf(fast.rod(5,.8,10.2),Tr(0,x,LM)) for x in(-22,22)],'zinc',(0,0,250)),('Гайка М5',[tf(sn.bodies[0][0],Tr(0,x,LM+2.65)) for x in(-22,22)],'zinc',(0,0,290))]
cn_=elec.connector(2,1,'m','white'); PLG=frame((0,-92,-4),(0,-1,0),(1,0,0)); hc=cn_.info['H']      # провода с колодкой — вбок от задней крышки
AX+=[('Разъём',cn_.tf(PLG@Tr(0,0,-hc)),None,(0,-60,-60)),('Втулка провода',cyl(9,2.0,-2.05,n=12).translate((0,-23,0)),'rubber',(0,-20,-50))]+[('Провод',pipe(core.spline([(x*.4,-23,-2.2),(x*.5,-24.5,-6),(x,-40,-9),(x,-92+hc+4,-4)],5),2.6,r=0,n=8),m,(0,-40,-75)) for x,m in((-3.5,'wire_red'),(3.5,'wire_black'))]
MT=OU(UM)@Rz(90)@Tr(0,0,-LM); F.add(23,asm(*AX,kind='motor'),MT,ex=(300,0,230)); F.port('обдув',MT@PLG,'разъём электродвигателя обдува 52.3780: плоскость выводов колодки, +Z навстречу ответной колодке')
ro=blower(108,30,28,bore=8,cone=8,hub=(20,14),mat='zinc'); URO=UC-10.5; F.add(22,ro,OU(URO),ex=(95,0,230)); F.add(15,F.P(15),OU(URO-22.1),ex=(40,0,230))
# специальные болты: головка снизу, М8 с гайкой 15 и шайбой 33 под дном, ступень М6 с гайкой 14 сверху
sp_=Part(union(hexp(13,5.3).translate((0,0,-115.3)),cyl(8,60.1,-110.1,n=20),fast.rod(8,1.25,60).translate((0,0,-50)),cyl(8,39,9.9,n=20),fast.rod(6,1.0,12.5).translate((0,0,48.4))),'zinc',kind='bolt',d=8)
w8=F.P(40); n8=F.P(15); n6=F.P(14).remat('paint_black'); SPB=[]      # панели воздуховода под лобовыми стёклами и гайки на них — чёрные: на фото кабины светлой полосы под стеклом нет
def under(T,y):
    """низ обивки щитка рис. 65 на оси болта (в осях панели воздуховода); рисунка нет — 9 мм под коробом"""
    try: L=placed(65,[1,3])
    except FileNotFoundError: return -9.0
    c=pt(T,(-26,y,0)); q=[]
    for _,_,b in L:
        for o in (b^cyl(17,60,-55,n=12).translate((c[0],c[1],c[2]))).decompose(): q.append(o.bounding_box()[2]-c[2])
    return float(min(q))-.1 if q else -9.0
for T,ys_ in((TR,BY[True]),(TL,BY[False])):
    for y in ys_:
        Q=T@Tr(-26,y,0); e=ED1 if T is TR else EL; zu=under(T,y); SPB.append(Q@Tr(0,0,zu)@Rx(180)); F.add(16,sp_,Q,ex=e+V(0,0,-250)); F.add(40,w8,Q@Tr(0,0,zu)@Rx(180),ex=e+V(0,0,-45)); F.add(15,n8,Q@Tr(0,0,zu-w8.info['h'])@Rx(180),ex=e+V(0,0,-85)); F.add(14,n6,Q@Tr(0,0,50.05),ex=e+V(0,0,75))
F.port('панель воздуховода',[TR@Tr(-22,-LD/2,0)@Rx(180),TL@Tr(-22,120,0)@Rx(180)],'дно панелей воздуховода 13 (правая, Y −3…−860) и 12 (левая, Y 3…720) лежит на верхе щитка рис. 65; короб 44 (вдоль X) × 50, щель сопла к стеклу; +Z вниз')
F.port('болты воздуховода',SPB,'специальные болты 16 проходят сквозь верх щитка рис. 65: нужны отверстия Ø9; +Z вниз, снизу шайба 8Т и гайка М8, стержень и головка (S=13) уходят на 115 мм ниже короба',d=8.)
F.port('проём воздуховода',TR@Tr(-22,YB,-5),'нужен проём 178 (по Y) × 34 (по X) в правой облицовочной панели 65.003 под горловину воздуховода 17 и 4 отверстия Ø7 под шпильки М6 (±104 по Y, ±11,5 по X); панель зажата между воздуховодами 13 и 17',L=178.,W=34.)
# ── радиатор обдува (строка 28): клиновой короб — сердцевина по диагонали, патрубок на передней стенке ──
CB=V(768.3,-420.2,1371.); wx=unit(V(.698,-.716,0)); ny=V(-wx[1],wx[0],0); TB=np.eye(4); TB[:3,0]=wx; TB[:3,1]=ny; TB[:3,3]=CB      # x — от патрубков вправо-вперёд, y — по ходу воздуха (влево-вперёд)
inl=TR@frame((U0-30,YB,ZC),(-1,0,0)); Pin=inl[:3,3]
RW,RH2,RD_=240.0,198.0,45.0; loc=lambda x,y: V(*(TB@V(x,y,0,1))[:2]); _a,_c=loc(-RW/2-1,RD_/2+1),loc(RW/2+1,RD_/2+1); XF_,YL_=_c[0],_a[1]; HO=frame((XF_+1.05,-443.5,1346.),(1,0,0),(0,1,0)); FS=(94.0,120.0); FH=(41.0,54.0)      # передняя стенка X=XF_, левая Y=YL_
HX21=[(-RW/2-30,0,-51.),(-RW/2-30,0,11.)]                  # патрубки: нижний и верхний
def rad21():
    H=RH2; hc_=H-17; zc0=-H/2+3; RO=[(y,z) for z in np.linspace(zc0+16,zc0+hc_-16,8) for y in(-10,10)]
    tk=[tf(ext(rect2(26,RD_-3,6),hc_)-ext(rect2(22,RD_-7,4),hc_-4,2),Tr(sx*(RW/2-14),0,zc0)) for sx in(-1,1)]; bo=[tf(cyl(20,12,-6,n=24),frame((-RW/2+2,p[1],p[2]),(-1,0,0))) for p in HX21]
    tb=[box(RW-56,2.6,15,at=(0,y,z),a='ccc') for y,z in RO]; sl=[box(RW-52,2.7,15.1,at=(0,y,z),a='ccc') for y,z in RO]
    fc=rect2(RD_-6,hc_-8,0,(0,zc0+hc_/2))-CrossSection.batch_boolean([rect2(2.7,15.1,0,q) for q in RO],OpType.Add); fs=on('yz',ext(fc,.6)); fn=[mv(fs,x,0,0) for x in np.linspace(-RW/2+31,RW/2-31,26)]
    # кожух: пятиугольник в плане, сзади открыт к сердцевине, рамка по кромке окна
    b_=(inv(TB)@V(XF_,YL_,CB[2],1))[:2]; w=RW/2+1; pl=lambda o: poly2([(-w+o,-RD_/2-1),(w-o,-RD_/2-1),(w-o,RD_/2+1-o*.4),tuple(b_-np.array([0,1.41*o])),(-w+o,RD_/2+1-o*.4)]); sh=ext(pl(0),H,-H/2)-ext(pl(1.0),H-2,-H/2+1); sh=sh-box(RW-24,8,H-22,at=(0,-RD_/2-2,0),a='ccc')
    L=inv(TB)@HO; sh=diff(sh,tf(cyl(76,12,-8,n=40),L),[tf(cyl(20.4,8,-4,n=20),frame((-w,p[1],p[2]),(1,0,0))) for p in HX21],[cyl(4.2,8,H/2-4,n=10).translate((x,-10,0)) for x in PLX],[tf(cyl(6.2,8,-5,n=10),L@Tr(x,y,0)) for x,y in F4])
    pk=diff(ext(slot2(196,20),2.5,H/2+.05),[ext(slot2(18,8),6,H/2-2).translate((x,0,0)) for x in(-83,83)],[cyl(4.2,8,H/2-4,n=10).translate((x+15,0,0)) for x in PLX]).translate((-15,-10,0)) # планка крепления
    ER=(0,-95,0); return [('Кожух',sh,'paint_grey'),('Бачок радиатора',[diff(t,sl,bo) for t in tk],'brass',ER),('Патрубок',[tf(stub_(32.0),frame(p,(-1,0,0))) for p in HX21],'brass',(-45,-95,0)),('Трубка радиатора',tb,'copper',ER),('Пластина радиатора',fn,'alu',(0,-150,0)),('Планка крепления',pk,'paint_grey',(0,0,35)),('Шпилька приварная М6',[tf(studw(x,y,-2.08,1,L=14.2),L) for x,y in F4],'zinc',tuple((inv(TB)[:3,:3]@V(40,0,0))))]
F4=[(x,y) for x in(-FH[0],FH[0]) for y in(-FH[1],FH[1])]; PLX=(-45.,30.)                                            # саморезы кронштейна и планки в крышку кожуха
def bracket21():
    """кронштейн: лапа на планке радиатора, стойка вверх к отверстию лапы под передним рельсом капота рис. 89"""
    R=port(89,'рельс передний лапы',F.base)[1]; x0,yl,zl=R[0,3]+.1,R[1,3],R[2,3]; zt=CB[2]+RH2/2+2.6; h1,h2=[(TB@V(x,-10,0,1))[:2] for x in PLX]
    a=ext(poly2([(x0,yl+20),(x0,yl-22),(h1[0]-19,h1[1]-2),(h2[0]-12,h2[1]-16),(h2[0]+13,h2[1]+4),(h1[0]+16,h1[1]+18),(x0+34,yl-12),(x0+30,yl+20)],3),2.5,zt); b=box(2.5,42,zl+13-zt,at=(x0+1.25,yl-1,zt),a='ccl'); s=diff(union(a,b),[cyl(5.4,8,zt-3,n=12).translate((*h,0)) for h in(h1,h2)],tf(cyl(9,20,-10,n=16),R@Tr(0,0,2)),tf(cyl(50,L10+20,-10,n=40),T10))
    bl=fast.bolt(8,16); nt=fast.nut(8); thk=TLUG; q=lambda p,T: p.tf(inv(TB)@T)
    return [('Кронштейн',tf(s,inv(TB)),'paint_grey',(0,0,75)),('Саморез',[tf(scr(5,11),inv(TB)@Tr(h[0],h[1],zt+2.55)) for h in(h1,h2)],'zinc',(0,0,115)),('Болт М8',q(bl,R@Tr(0,0,2.65)),None,tuple(inv(TB)[:3,:3]@V(45,0,75))),('Гайка М8',q(nt,R@Tr(0,0,-thk)@Rx(180)),None,tuple(inv(TB)[:3,:3]@V(-45,0,75)))]
TLUG=2.45
EB21=V(-430,0,230); dq=V(1.,0,0); F.add(28,asm(*rad21(),*bracket21(),kind='radiator'),TB,ex=EB21)
def pipe20():
    """труба с фланцем: z=0 — плоскость фланца на кожухе радиатора"""
    fl=ext(rect2(*FS,9)-circ2(78,n=40),2.0,.15); t=rev([(39,.2),(40,.2),(40,LP-10),(41.6,LP-8),(40,LP-6),(40,LP),(39,LP)],44); w_=torus(80,5,2.6); w_=w_-cyl(78.2,10,-4,n=44)
    return diff(union(fl,t,w_),[cyl(7,8,-3,n=14).translate((x,y,0)) for x,y in F4])
LP=46.0; F.add(27,Part(pipe20(),'paint_grey'),HO,ex=EB21+dq*110); F.add(14,ns,[HO@Tr(x,y,2.28) for x,y in F4],ex=EB21+dq*150)
OE=HO@Tr(0,0,LP); p0=OE[:3,3]-OE[:3,2]*25; p1=Pin-inl[:3,2]*25; dI=inl[:3,2]
path=round_path([p0,p0+OE[:3,2]*46,p1+dI*46,p1],[0,40,40,0])

def bellows(path,D,d,pitch=8.,cuff=28.,t=1.2,M=44):
    """гофрированный шланг сеткой: волна стенки постоянной толщины строго по нормали к оси, гладкие манжеты"""
    from manifold3d import Mesh
    P=np.asarray(path,float); u0,u1=unit(P[1]-P[0]),unit(P[-2]-P[-1]); P=np.vstack([P[0]+u0*np.linspace(0,cuff-2,8)[:,None],soft(np.vstack([P[0]+u0*cuff,P[1:-1],P[-1]+u1*cuff]),sg=18.,st=2.,tol=0.),P[-1]+u1*np.linspace(cuff-2,0,8)[:,None]]); c=np.r_[0,np.cumsum(np.linalg.norm(np.diff(P,axis=0),axis=1))]; L=c[-1]; n=max(1,round((L-2*cuff)/pitch)); pt_=(L-2*cuff)/n
    S=[0.,cuff-3,cuff-1]+[cuff+pt_*(i+f) for i in range(n) for f in(0,.18,.32,.68,.82)]+[L-cuff,L-cuff+1,L-cuff+3,L]; S=np.array(sorted(set(np.round(S,4))))
    w=lambda q: 0. if q<cuff or q>L-cuff else float(np.interp((q-cuff)/pt_%1,[0,.18,.32,.68,.82,1],[0,.1,1,1,.1,0])); h=(D-d)/2-t; W=np.array([w(q) for q in S])
    C=np.stack([np.interp(S,c,P[:,k]) for k in range(3)],1); G=np.gradient(P,axis=0); G/=np.linalg.norm(G,axis=1)[:,None]; U=np.stack([np.interp(S,c,G[:,k]) for k in range(3)],1); U/=np.linalg.norm(U,axis=1)[:,None]
    x=unit(np.cross(U[0],(0,1,0))); a=np.linspace(0,2*np.pi,M,endpoint=False); O_,I_=[],[]
    for i in range(len(S)):
        x=unit(x-U[i]*(x@U[i])); y=np.cross(U[i],x); e=np.cos(a)[:,None]*x+np.sin(a)[:,None]*y; O_.append(C[i]+e*(d/2+t+h*W[i]+(1.8 if S[i]<cuff-1.5 or S[i]>L-cuff+1.5 else 0))); I_.append(C[i]+e*(d/2+h*W[i]))
    v=np.vstack(O_+I_[::-1]); K=2*len(S); f=[]
    for i in range(K):
        j=(i+1)%K
        for m in range(M): n1=(m+1)%M; f+=[(i*M+m,i*M+n1,j*M+n1),(i*M+m,j*M+n1,j*M+m)]
    m_=Manifold(Mesh(v.astype(np.float32),np.array(f,np.uint32))); return m_ if m_.volume()>0 else Manifold(Mesh(v.astype(np.float32),np.array(f,np.uint32)[:,::-1]))
bhb=diff(bellows(path,92,80.4,pitch=7.,cuff=25.),tf(rev([(0,-40),(40.3,-40),(40.3,-10),(41.9,-8),(40.3,-6),(40.3,.1),(0,.1)],44),OE),tf(rev([(0,-40),(40.4,-40),(40.4,-10.4),(42.1,-8.4),(42.1,-7.6),(40.4,-5.6),(40.4,.1),(0,.1)],44),inl)); F.add(26,Part(bhb,'hose',low=pipe(path,90,80.4,0,n=16)),ex=(-135,0,230))
R11=(lambda m: float(np.linalg.norm(m,axis=1).max()))(np.asarray((tf(bhb,inv(frame(p0,OE[:3,2])))^box(300,300,12,at=(0,0,6),a='ccl')).to_mesh().vert_properties)[:,:2]); c11=fast.clamp_worm(2*R11+.5,w=12,t=.8); F.add(11,c11,[frame(p0+OE[:3,2]*13,OE[:3,2],(0,0,1)),frame(p1+dI*13,dI,(0,0,-1))],ex=[(-230,0,230),(-60,0,230)])
# ═════════════ 7. подогреватель: топливо и выхлоп ═════════════
FT=port(9,'фильтр подогревателя',F.base,default=[frame((-2470,-430,762),(-1,0,0),(0,0,1))])[0]; pf=port(83,'топливо',F.base); wl=placed(83,[12],F.base)[0][2]
def ffilter():
    """фильтр топливный 26-1015630-02: ось трубок X (z рамки — от входа внутрь), стакан вниз"""
    B=[]; dn=V(0,0,-1); xl=lambda x: frame((-x,0,0),(-1,0,0),(0,0,1))        # x — вдоль хода топлива
    hd=[cyl(46,20,-12,n=36,c=2),cyl(16,1.8,7.95,n=16)]+[hull(tf(cyl(18,1,0,n=6),xl(30)),tf(cyl(20,1,0,n=20),xl(38)))]
    C=Tr(-62,0,0); s=union(tf(union(hd[0],hd[1]),C),tf(cyl(15,39,19,n=20),xl(0)),tf(cyl(15,39,66,n=20),xl(0)))
    s=diff(s,tf(cyl(6.3,16,-1,n=16),xl(0)),tf(cyl(4,130,0,n=12),xl(0)))
    B.append(('Корпус',s-tf(cyl(38.1,9,-12.1,n=30),C)-tf(cyl(6.3,20,100-14+0,n=14),xl(0))-tf(fast.tap(8,1.25,13),C@Tr(0,0,-1.5)),'alu_cast'))
    B.append(('Гайка накидная',[tf(hexp(17,13,10),xl(0))-tf(cyl(7.4,30,0,n=14),xl(0))-tf(cyl(15.1,9,18.5,n=20),xl(0)),tf(hexp(17,13,101),xl(0))-tf(cyl(6.3,30,95,n=14),xl(0))-tf(cyl(15.1,10,95.5,n=20),xl(0))],'brass',lambda c: (45 if c[0]>-40 else -45,0,0)))
    B.append(('Стакан отстойника',tf(rev([(0,-34),(17,-34),(20,-31),(20.9,-14.3),(18.5,-14.3),(18,-30),(16,-32),(0,-32)],36),C),'glass',(0,0,-60))); B.append(('Прокладка стакана',tf(tube(42,37.5,2,-14.2,n=30),C),'gasket',(0,0,-14))); B.append(('Элемент фильтрующий',tf(cyl(26,16,-28,n=24)-cyl(20,20,-29,n=20),C)+tf(cyl(12,9,-13,n=16)-cyl(7,10,-13.5,n=12),C)+tf(tube(25,6,1.5,-13.5,n=24),C),'brass',(0,0,-34)))
    bail=pipe([(0,-25.5,0),(0,-25.5,-33),(0,-9,-43.0),(0,9,-43.0),(0,25.5,-33),(0,25.5,0)],2.4,r=5,n=8); B.append(('Скоба стакана',tf(union(bail,cyl(8,2.4,-44.2,n=12),[tf(cyl(6,3,0,n=10),frame((0,s_*23.15,0),(0,s_,0))) for s_ in(-1,1)])-cyl(4.2,9,-48,n=10),C),'zinc',(0,0,-100))); B.append(('Винт прижимной',tf(union(cyl(9,3.8,-48.1,n=6),cyl(4,10.2,-44.4,n=10)),C),'zinc',(0,0,-125)))
    # скоба к нижней полке лонжерона
    zf=735.1-FT[2,3]; st=strip2([(-6,10.9),(-41,10.9),(-41,zf+1.2),(-84,zf+1.2)],2.2,3); k=tf(ext(st,22,-11),C@np.array([[0,0,1,0],[1,0,0,0],[0,1,0,0],[0,0,0,1.]])); k=diff(k,tf(cyl(8.6,30,0,n=12),C)); B.append(('Кронштейн',k-tf(cyl(46.3,20.2,-12,n=36),C),'steel_dark',(0,0,55))); B.append(('Болт М8',tf(union(fast.rod(8,1.25,13).translate((0,0,-.9)),hexp(13,5.3).translate((0,0,12.05))),C),'zinc',(0,0,90)))
    return asm(*B,kind='filter')
TFF=np.eye(4); TFF[:3,3]=FT[:3,3]+FT[:3,2]*-17.0; ff=ffilter(); EFF=(0,-90,-170); F.add(37,ff,TFF,ex=EFF); Fo=TFF@frame((-114,0,0),(-1,0,0),(0,0,1))
F.port('топливный фильтр',[TFF@frame((-2,0,0),(1,0,0),(0,0,1)),Fo],'фильтр поз. 30: [0] — входной штуцер (к трубке 29, строка 09.060), [1] — выходной (к трубке 31); +Z из фильтра в трубку',D=6.)
ph=pf[0][:3,3]; xo=Fo[:3,3]
p38=[xo-Fo[:3,2]*12,xo+Fo[:3,2]*20+V(0,0,0),xo+V(-64,0,-6),V(-2657,-470,690),V(-2657,-585,690),V(-2657,-604,770),V(-2657,-604,859),V(ph[0],-640,859),V(ph[0],ph[1]+13.5,859),V(ph[0],ph[1]+13.5,ph[2]),ph+V(0,.4,0)]
F.add(38,Part(pipe(p38,6,4,r=11,n=10),'zinc_white'),ex=(0,-90,-110))
h43=[]; ch=fast.clamp_worm(10.95,w=7)
for i,P_ in enumerate(pf):
    o=P_[:3,3]; T=frame(o-P_[:3,2]*15,P_[:3,2],(0,0,1)); h43.append(T); 
fx=union([s for _,_,s in placed(83,[85,89,91],F.base)]); hb=tube(10.8,6.35,29,n=16)
F.add(50,Part(hb-tf(fx,inv(h43[0]))-tf(fx,inv(h43[1])),'hose'),h43,ex=[(60,30,40),(60,-30,40)]); F.add(43,ch,[h43[0]@Tr(0,0,23)@Rz(0),h43[1]@Tr(0,0,23-9.5)@Rz(180)],ex=[(110,60,70),(110,-60,70)])
# выхлоп: патрубок 38 на патрубок подогревателя, стянут стремянкой 37 через накладку 35
XW=port(83,'выхлоп',F.base)[0]; xe=XW[:3,3]; zt=925.6; Dp=51.0; dp=45.3
ptx=[V(xe[0],xe[1],zt),V(xe[0],xe[1],796),V(-2830,-775,772),V(-2738,-600,760),V(-2738,-600,500)]; ex38=pipe(round_path(ptx,[0,62,150,62,0]),Dp,Dp-3,0,n=30)
top_=tf(tube(Dp,dp,34,-34,n=36),Tr(xe[0],xe[1],zt)); ex38=(ex38-tf(cyl(60,34,-34),Tr(xe[0],xe[1],zt)))+top_; zs=zt-20.0
slots=[box(4,80,24,at=(xe[0],xe[1],zt-22),a='ccl')]; ex38=diff(ex38,slots)+tf(torus(Dp+1,3.0,0)-cyl(48,8,-4),Tr(xe[0],xe[1],zt-33.5)); cutz=box(300,300,60,at=(-2738,-600,498),a='ccl')^tf(box(400,400,60,at=(0,0,-60),a='ccl'),Tr(-2738,-600,512)@Ry(0)@Rx(18)); ex38=ex38-cutz
EX=V(0,-60,-300); F.add(45,Part(ex38,'paint_black'),ex=EX)
ys=xe[1]; UA=18.0; UB=frame((xe[0],ys,zs),(0,0,1),(-1,0,0))@Rz(UA)     # стремянка в горизонтальной плоскости, концы назад, под спинку сиденья
rU=Dp/2+4.2; ub=union(pipe([(42,-rU,0),(0,-rU,0)]+[(rU*math.cos(math.radians(a)),rU*math.sin(math.radians(a)),0) for a in range(-100,-261,-10)]+[(0,rU,0),(42,rU,0)],8,r=0,n=14)-box(30,100,20,at=(34.2,0,0),a='lcc'),[tf(fast.rod(8,1.0,28),frame((34,s*rU,0),(1,0,0))) for s in(-1,1)])
F.add(44,Part(ub,'steel_dark',kind='ubolt'),UB,ex=(0,-150,-120))
def saddle():
    """накладка: вилка из полосы, обнимает трубу двумя рёбрами-язычками, щека под гайки"""
    w=22.0; st=ext(rect2(46,78,6,(24.5,0))-circ2(Dp+.3,n=40)-rect2(30,40,0,(10,0)),2.6,-1.3)
    pl=box(3,80,w,at=(47.5,0,-w/2),a='ccl'); up_=[st.translate((0,0,z)) for z in(-w/2+1.3,w/2-1.3)]; s=union([pl]+up_); s=s-union([tf(cyl(8.8,14,40,n=16),frame((0,y,0),(1,0,0))) for y in(-rU,rU)]); return s
F.add(42,Part(saddle(),'steel_dark'),UB,ex=(0,130,-120)); nu=[UB@frame((49.05,s*rU,0),(1,0,0)) for s in(-1,1)]; F.add(40,w8,nu,ex=(0,190,-120)); F.add(41,F.P(41),[q@Tr(0,0,w8.info['h']) for q in nu],ex=(0,225,-120))
# ═════════════ 8. трассы рукавов ═════════════
fz=FZ+OD/2+.4; YR2,YS2=724.0,760.0      # под сиденьями слева пара рукавов идёт посередине двойного сиденья, между двумя пассажирами
YR_,YS=575.0,611.0                       # левый жгут: обратка ближе к проходу, подача у стены
exL,exR=(0,0,0),(0,0,0)
# левый контур: кран А → 42 → 6 → рукав 2 → L1 верх; L1 низ → 5 → L2 верх; L2 низ → 2 → L3 низ; L3 верх → 25 → тройник → 3 → насос → 9 → кран В
b0=on_ad(EA); db=EA[:3,2]
L1u,L1d,L2u,L2d,L3u,L3d,R1u,R1d=[hp(k,i) for k in('L1','L2','L3','R1') for i in(1,0)]
out=lambda T,d: T[:3,3]+T[:3,2]*d
h2a=hose_('2a',[b0,b0+db*46,V(75,112,1056),V(40,166,1020),V(-5,216,1026),V(-60,268,1022),V(-140,290,1022),V(-200,330,1036),V(-338,380,1030),V(-338,YS,1022),V(-424,YS,950),V(-488,YS,948),V(-585,YS2,fz),V(-1160,YS2,fz),V(-1190,840,fz),V(-1190,1000,1020),out(L1u,58)+V(0,-20,0),out(L1u,40),stub_at(L1u)],[0,45,45,45,45,45,60,60,50,45,45,60,60,60,60,45,30,20,0],ends=(tf(ADC,EA@Tr(0,0,-28)),None))
XL2=L2u[0,3]-35
h5=hose_('5',[stub_at(L1d),out(L1d,62),V(-1198,1010,936),V(-1206,880,fz),V(-1250,YS2,fz),V(XL2+40,YS2,fz),V(XL2-28,840,fz),V(XL2-28,1000,1020),out(L2u,60)+V(0,-14,0),out(L2u,42),stub_at(L2u)],[0,40,40,60,60,60,60,45,30,20,0])
h2b=hose_('2b',[stub_at(L2d),out(L2d,62)+V(0,0,0),V(L2d[0,3]-69,1010,930),V(L2d[0,3]-79,880,fz),V(L2d[0,3]-130,745,fz),V(-2940,YS,fz),V(-4060,YS,fz),V(-4185,YS,fz+8),V(-4318,YS,fz+4),V(L3d[0,3],690,936),stub_at(L3d)],[0,40,40,60,60,90,90,90,60,50,0])
# тройник на верхнем патрубке L3
T25=L3u[:3,3]; d25=L3u[:3,2]; h25=hose_('25',[stub_at(L3u),T25+d25*84],0)
TT=frame(T25+d25*(84-25+40),d25,(0,0,1))                # середина тройника, z вдоль рукава, x вверх
tee=Part(diff(union([tf(stub_(28.),Tr(0,0,40)),tf(stub_(28.),Tr(0,0,-40)@Rx(180)),cyl(25,25,-12.5,n=28,c=1),tf(cyl(20,16,8,n=24,c=.8),Ry(90))]),cyl(16,90,-45,n=20),tf(fast.tap(10,1.0,20),Ry(90)@Tr(0,0,6))),'brass'); F.add(46,tee,TT,ex=(0,0,90))
bv=asm(('Корпус клапана',diff(union(fast.rod(10,1.0,9).translate((0,0,-9)),hexp(11,8,0),rev([(0,8),(4,8),(4,9.5),(3,11),(3,13),(4.4,14.5),(3,18.5),(0,18.5)],18)),cyl(2.4,24,-3,n=10),cyl(6.2,8.2,-9.1,n=14)),'brass'),('Шарик клапана',ball(5,(0,0,-2.6)),'steel_bright',(0,0,-25)),('Пружина клапана',cyl(4.6,3.6,-8.8,n=12)-cyl(3.4,4,-9,n=10),'spring',(0,0,-38)),kind='valve'); F.add(47,bv,TT@frame((24.05,0,0),(1,0,0)),ex=(0,0,150))
cap_=Part(diff(rev([(0,20.6),(4.5,20.6),(6.2,18.8),(6.6,9.2),(5.6,8.6),(0,8.6)],20)+pipe([(6,0,10.5),(9.5,0,9.8),(10.5,0,5)],2,r=3,n=8),rev([(0,18.55),(3.05,18.55),(4.45,14.5),(3.05,13),(3.05,11),(4.05,9.5),(4.05,8),(0,8)],18)),'rubber'); F.add(48,cap_,TT@frame((24.05,0,0),(1,0,0)),ex=(0,0,205))
E3=TT[:3,3]+d25*40; PL=(-1110.,711.); zp=FZ+42.25+.1

def pump_T(x,y,sx):
    """насос лапой вниз: вход смотрит вдоль sx·X, выход — вверх"""
    z=V(sx,0,0) if np.isscalar(sx) else V(*sx); yv=V(0,0,1); xv=np.cross(yv,z); T=np.eye(4); T[:3,0]=xv; T[:3,1]=yv; T[:3,2]=z; T[:3,3]=(x,y,zp); return T
TPL=pump_T(PL[0],PL[1],-1); OL=TPL@pm.info['out']; F.add(7,pm,TPL,ex=(0,0,120))
h3=hose_('3',[E3-d25*25,E3+d25*34,V(-4404,592,1030),V(-4300,YR_+4,930),V(-4185,YR_,fz+8),V(-4060,YR_,fz),V(-2895,YR_,fz),V(-2680,YR2,fz),V(PL[0]-160,YR2,fz),V(PL[0]-95,PL[1],zp),V(PL[0]+25,PL[1],zp)],[0,45,45,60,60,90,90,90,60,60,0])
h9l_end=TVC[:3,3]+TVC[:3,2]*VO[2,3]+V(-13.6,0,0)
o9=OL[:3,3]; d9=OL[:3,2]
vc=tf(VSOL,TVC)
h9l=hose_('9l',[o9-d9*25,o9+d9*42,V(o9[0]+100,630,925),V(-862,650,912),V(-790,655,912),V(-705,YR2-4,912),V(-632,YR2-4,912),V(-535,YR_+2,914),V(-474,YR_,915),V(-360,YR_,915),V(-290,YR_,935),V(-285,430,1000),V(-215,330,1000),V(-160,318,972),V(-38,310,974),V(28,274,1022),V(92,208,1024),V(111,138,1056),V(94,130,1150),V(84,60,1230),V(88,-34,1372),V(200,-170,1440),V(420,h9l_end[1],h9l_end[2]-10),h9l_end+V(-60,0,0),h9l_end],[0,38,60,60,60,60,45,45,70,70,60,60,60,60,60,60,60,70,70,90,90,110,140,40,0],ends=(None,vc))
# правый контур: кран Б → 42 → 6 → рукав 2 → R1 низ; R1 верх → 24 → насос → 27 → подогреватель → 9 → 6 → 23 → радиатор обдува → 26 → 6 → 42 → кран Г
# правые рукава у двери идут ПОД полом: вдоль правого лонжерона изнутри, ниже поперечин № 1 и № 2, за подножкой — под лонжероном наружу и вверх сквозь пол под первым сиденьем (раньше лежали на кромке верхней ступени)
Y2,Y9,ZU=-418.0,-386.0,697.0; X2U,X9U,YU=-2012.0,-2056.0,-581.0; a0_=on_ad(EB); da=EB[:3,2]
h2r=hose_('2r',[a0_,a0_+da*46,V(26,-154,1010),V(-28,-192,992),V(-100,-212,970),V(-204,-232,948),V(-260,-264,916),V(-330,-312,854),V(-404,-338,802),V(-500,-374,752),V(-600,-416,702),V(-690,Y2,ZU),V(X2U,Y2,ZU),V(X2U,YU,ZU),V(X2U,YU,948),V(-1992,-700,fz+6),V(-1944,-852,fz),V(-1884,-946,fz+8),V(-1882,-1040,936),V(-1882,R1d[1,3]+4,936),out(R1d,30),stub_at(R1d)],[0,45,60,60,60,60,60,60,60,60,60,60,50,50,45,60,45,34,30,34,10,0,0][:22],ends=(tf(ADC,EB@Tr(0,0,-28)),None))
PRX=(-2711.,-823.); TPR=pump_T(PRX[0],PRX[1],(0,-1,0));      # насос — под тем же сиденьем, перед подогревателем; рукава к ним идут по полу вдоль борта, ноги пассажиров не задевают
YW,YV,Y24=-1168.,-1137.,-852.; OR=TPR@pm.info['out']; F.add(7,pm,TPR,ex=(0,0,120))
h24=hose_('24',[stub_at(R1u),out(R1u,43),V(-1882,-1000,1051),V(-1905,-850,1030),V(-2010,Y24,930),V(-2095,Y24,fz+2),V(-2320,Y24,fz+2),V(-2320,YW,fz+9),V(PRX[0],YW,fz+9),V(PRX[0],PRX[1]-60,zp),V(PRX[0],PRX[1]+25,zp)],[0,38,45,45,60,60,60,60,60,0])
WIN=port(83,'жидкость вход',F.base)[0]; WOUT=port(83,'жидкость выход',F.base)[0]; wcut=tf(wl,I()); rw=20.0
o7,d7=OR[:3,3],OR[:3,2]
h27=hose_('27',[o7-d7*25,o7+d7*38,V(o7[0]+38,WIN[1,3],WIN[2,3]),WIN[:3,3]+V(-25,0,0)],[0,30,50,0],ends=(None,wcut))
JR=V(205.,-500.,905.)
h9r=hose_('9r',[WOUT[:3,3]+V(-25,0,0),WOUT[:3,3]+V(rw+3,0,0),V(WOUT[0,3]+rw+3,YV,1063),V(-2610,YV,1040),V(-2520,YV,fz+9),V(-2366,YV,fz+9),V(-2366,-650,fz+9),V(-2300,YU,fz+9),V(-2215,YU,fz+9),V(-2150,YU,944),V(X9U,YU,944),V(X9U,YU,ZU),V(X9U,Y9,ZU),V(-720,Y9,ZU),V(-630,-354,704),V(-588,-342,752),V(-520,-380,820),V(-404,-386,846),V(-310,-462,914),V(-130,-462,914),V(-86,-486,892),V(60,JR[1],905),JR+V(0,0,0)],[0,rw,45,50,50,60,45,45,45,38,50,50,60,45,45,60,60,60,60,60,60,60,0],ends=(wcut,tf(ADC,frame(JR+V(1.4,0,0),(1,0,0)))))
Tj=frame(JR+V(1.4,0,0),(1,0,0),(0,0,1)); F.add(6,ad,Tj,ex=(-60,-60,60)); J2=JR+V(2.8,0,0); AD9,AD23=[tf(ADC,Tj)]*2
q0,q1=[TB@frame(p,(-1,0,0)) for p in HX21]
h23=hose_('23',[J2,J2+V(60,0,0),V(430,-470,905),V(560,-450,905),V(655,-370,940),V(655,-305,1080),V(645,-286,1220),out(q0,46),stub_at(q0)],[0,40,90,75,75,80,50,30,0],ends=(AD23,None))
d0=on_ad(ED); dd=ED[:3,2]
h26=hose_('26',[d0,d0+dd*62,d0+dd*62+V(0,92,-10),out(q1,50),stub_at(q1)],[0,45,45,30,0],ends=(tf(ADC,ED@Tr(0,0,-28)),None))
HEX={'2a':(0,40,0),'5':(0,40,60),'2b':(0,40,0),'25':(0,0,45),'3':(0,0,0),'9l':(0,0,0),'2r':(0,-40,0),'24':(0,-40,60),'27':(0,-60,60),'9r':(0,-40,0),'23':(-60,60,30),'26':(-330,70,200)}
for r,p,n in((2,h2a,'2a'),(5,h5,'5'),(2,h2b,'2b'),(32,h25,'25'),(3,h3,'3'),(9,h9l,'9l'),(2,h2r,'2r'),(31,h24,'24'),(34,h27,'27'),(9,h9r,'9r'),(30,h23,'23'),(33,h26,'26')): F.add(r,p,ex=HEX[n])
# хомуты 22 (24 шт.): все концы, кроме шести — у насосов и подогревателя; при разборке хомут сходит вдоль рукава за его конец
for n,w in(('2a',(1,1)),('5',(1,1)),('2b',(1,1)),('25',(1,1)),('3',(1,0)),('9l',(0,1)),('2r',(1,1)),('24',(1,0)),('9r',(0,1)),('23',(1,1)),('26',(1,1))): clamps(n,w)
for p,T,e in CL: F.add(29,p,T,ex=e)
F.port('насос',[TPL@pm.info['plug'],TPR@pm.info['plug']],'разъёмы насосов 351.3730: [0] — левый контур, [1] — правый (перед подогревателем); плоскость выводов колодки, +Z навстречу ответной')
WALL=[('левая стенка подиума X −445 (панель 60.039, ковры 60.011/60.106)',[(-447,YR_,915),(-447,YS,950)])]
F.port('проходы рукавов',[frame(p,(1,0,0)) for _,L in WALL for p in L],'нужны отверстия Ø32 в деталях рис. 60 под рукава отопления: [0,1] — левая стенка подиума X=−445; правые рукава подиум не проходят — идут под полом',D=32.)
F.port('проходы рукавов пол',[Tr(X2U,YU,FZ),Tr(X9U,YU,FZ)],'вертикальные проходы правых рукавов Ø27 сквозь пол под первым правым сиденьем: Ø32 в доске, в ковре — по рукаву; [0] — рукав 2 к правому отопителю, [1] — рукав 9 от подогревателя; +Z вверх. Под полом рукава лежат внутри правого лонжерона: оси Y −418 и −386, Z 697 (X −690…−1890 и −720…−2020), под лонжероном — на X −1890 и −2020',D=32.)
F.port('трубка подогревателя пол',frame((ph[0],ph[1]+13.5,883),(0,0,1)),'проход трубки Ø6 (строка 38) сквозь пол: отверстие Ø10',D=10.)
F.skip(18,'ASM',of=[20,21,22,23,24,25]); F.skip(19,'ASM',of=[20,21,22,23])
F.view=[dict(dir='-150,38',ex=1.0),dict(dir='180,14',ex=.55,only='4,8,49,6,29',crop=(0,0,.27,.37),zoom='4*3.4'),dict(dir='-150,30',ex=.8,only='32,46,47,48,29',crop=(0,.37,.25,.69),zoom='46*3.6'),dict(dir='-30,30',ex=.4,only='40,41,42,44,45',crop=(.72,.74,.91,.92),zoom='44*4.5'),dict(dir='-150,38',ex=.6,only='8,10,11,12,13,14,15,16,17,20,21,22,23,24,25,26,27,28,30,33,40',crop=(.66,.03,.98,.44),zoom='24*7')]
F.notes+=['Рис. 84: путь двух правых рукавов у двери на чертеже не показан (только схема соединений); они проведены под полом вдоль правого лонжерона, чтобы не лежать на кромке верхней ступени, и выходят сквозь пол под первым сиденьем. Втулок для этих проходов в таблице нет: ковёр обжимает рукав','Рис. 84: сидений на чертеже нет, видно только, что подогреватель с насосом стоят справа, за отопителем. Поставлены под второе правое сиденье (подогреватель поперёк), насос левого контура — под первое левое; рукава к ним идут по полу у борта. Место — допущение','Рис. 84: где на чертеже сиденья, не показано; отопители целиком задвинуты под сиденья, а пара рукавов слева идёт посередине двойных сидений, чтобы не мешать ногам. Места вдоль борта — допущение','Рис. 84: отопители салона чёрные по фото перегородки водителя',
'Рис. 84: топология контуров прочитана по чертежу: левый — верхний кран фланца 4 → рукав 2 → передний отопитель → 5 → средний → 2 → задний → 25, тройник 39, рукав 3 → насос → 9 → кран трубы 10; правый — нижний кран фланца → рукав 2 → правый отопитель → 24 → насос → 27 → подогреватель → 9 → 23 → радиатор обдува → 26 → второй кран трубы 10',
'Рис. 84: рукава приняты Ø27×20 (под хомут АВА19-28), гофрированный шланг обдува — Ø80, отопители — короб 320×232×225 мм по пропорциям чертежа',
'Рис. 84: хомутов 22 по каталогу 24 на 30 концов рукавов — без хомута оставлены 6 концов: 4 на штуцерах насосов и 2 на патрубках подогревателя',
'Рис. 84: наименования поз. 35 «Стремянка» и 37 «Хомут» в таблице не совпадают с чертежом: форма взята по чертежу (35 — накладка-вилка, 37 — скоба с резьбовыми концами)',
'Рис. 84: пятая гайка М8 (поз. 15) крепит ротор 22 на валу электродвигателя, четыре — на специальных болтах 16; гайки М6: 4 на болтах, 4 на стыке 13–17, 4 на стыке 17–18, 4 на фланце трубы 20',
'Рис. 84: фланец 4 — ушки вверх и вниз, оба крана с одной стороны под 45°, как на чертеже, но сторона левая (на чертеже — правая): справа рукав и хомуты оказывались в 5…8 мм от торца выпускного коллектора; теперь до коллектора и приёмной трубы не меньше 50 мм. Это допущение; насажен стаканом на патрубок отопителя сзади головки, болты в ушки в каталоге не указаны',
'Рис. 84: труба 10 (3205-70-1303041, «подводящая правая») с двумя кранами надета муфтой на прямой участок подводящей трубы 24 рис. 17 между термостатом и радиатором и пропаяна по торцам: рукавов и хомутов для отдельного стыка каталог для 32053-07 не даёт (патрубок 20 рис. 17 — 0 шт., шлангов 25 — два вместо трёх), а по чертежу труба стоит поперёк машины под щитком. Это допущение',
'Рис. 84: радиатор обдува 21 — клиновой короб, как на чертеже: сердцевина по диагонали, труба 20 выходит вперёд к вентилятору. Он стоит под щитком между радиатором двигателя и генератором и подвешен кронштейном к лапе переднего рельса капота рис. 89; место тесное, поэтому труба 20 и шланг 19 короче чертёжных (46 и 104 мм)',
'Рис. 84: на photo_partition.jpg (другая машина этого семейства) отопитель у перегородки водителя повёрнут решёткой назад; здесь передний левый отопитель поставлен, как на чертеже рис. 84 — решёткой к борту, вентилятором в проход',
'Рис. 84: шланга к соплу обдува правого бокового стекла (порт рис. 89 «воздуховод обдува») и отдельного отопителя бокового стекла в таблице рис. 84 нет — не построены; гнёзда обдува рис. 65 рукавами каталог тоже не связывает']
F.save()
