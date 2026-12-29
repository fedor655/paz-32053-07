"""test_sheet.py — проверка sheet.py: все тела замкнуты, рамки отверстий на местах, размеры, треугольники, время; листы prev/kit_sheet_1…7.png
  python test_sheet.py        всё;    python test_sheet.py x      только числа;    python test_sheet.py 3 5      только листы 3 и 5"""
import sys,os,time; B=os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0,B); T0=time.perf_counter()
for q in (sys.stdout,sys.stderr):
    if hasattr(q,'reconfigure'): q.reconfigure(encoding='utf-8',errors='replace')      # вывод в файл на Windows
from sheet import *; import sheet as S, fast
only=[int(a) for a in sys.argv[1:] if a.isdigit()]; PIC='x' not in sys.argv; SH={}; bad=[]; stat=[]
def flat(p):
    """словарь/Hinge/список частей → (список деталей, сумма)"""
    L=list(p.values()) if isinstance(p,dict) else list(p) if isinstance(p,(S.Hinge,list)) else [p]; L=[x if isinstance(x,Part) else as_part(x) for x in L]; q=L[0]
    for x in L[1:]: q=q+x
    return L,q
def T(sh,name,f,d='-60,35',k=1.0,at=None,cut=None,clash=True):
    """один пример: построить, проверить, поставить в лист sh"""
    if only and sh not in only: return
    t=time.perf_counter()
    try: r=f()
    except Exception as e: bad.append(f'{name}: {type(e).__name__} {e}'); print(f'  {name:28s} ОШИБКА {e}'); return
    dt=(time.perf_counter()-t)*1000; L,q=flat(r); e=[]
    for p in L:
        for b,m in p.bodies+(p.low or []):
            if b.status()!=m3.Error.NoError or b.volume()<=0: e.append(f'битое тело {b.status()}')
        g=p.solid()
        for a in list(p.info.get('at',[]))+list(p.info.get('at2',[])) if clash else ():      # в сборке отверстия заняты крепежом
            if abs(np.linalg.det(a[:3,:3])-1)>1e-6: e.append('рамка не правая')
            if (tf(cyl(.6,1.4,-1),a)^g).volume()>.02: e.append('рамка не над отверстием')
    if clash:
        for i in range(len(L)):
            for j in range(i):
                a,b=L[i].solid(),L[j].solid(); v=(a^b).volume()
                if v>max(3,.004*min(a.volume(),b.volume())): e.append(f'пересечение {i}×{j}: {v:.1f} мм³')      # порог как в check.py
    lo,hi=q.bbox(); stat.append((name,q.tris(),dt)); bad.extend(f'{name}: {x}' for x in e)
    print(f"  {name:28s} тр. {q.tris():6d}  упрощ. {sum(b.num_tri() for b,_ in (q.low or [])):5d}  {dt:5.0f} мс  габарит {np.round(hi-lo,1)}  {'; '.join(e) or 'ok'}"); SH.setdefault(sh,[]).append((name,q,d,k,at,cut))
def C(name,ok):
    print(f"  проверка: {name:60s} {'ok' if ok else 'НЕТ'}")
    if not ok: bad.append(name)
bb=lambda p: np.r_[p.bbox()[0],p.bbox()[1]]
E='0,0'; wall=lambda y0,y1,z0,z1,m='paint_body': Part(box(20,y1-y0,z1-z0,(10,(y0+y1)/2,z0)),m)
# ── 1. сечения ──
for n,f in dict(channel=lambda:channel(20,60,40,4),cprofile=lambda:cprofile(20,60,40,2,12),angle=lambda:angle(20,40,30,4),hat=lambda:hat(20,40,50,2,18),zed=lambda:zed(20,50,25,2),rtube=lambda:rtube(20,40,40,3),flat_bar=lambda:flat_bar(20,30,5,1),tbar=lambda:tbar(20,40,40,4),bent=lambda:bent(20,[(0,0),(20,0),(20,15),(35,15),(35,40)],2)).items(): T(1,n,f,E)
for n in S.PROFILES: T(1,f"'{n}'",lambda: bar(n,20),E)
T(1,'H: стекло+лист+замок',lambda:[bar('H',20),bar('lock',20),wall(-26,-7,-1.5,3.5,'glass'),wall(0,22,0,2)],E); T(1,'door на отбортовке',lambda:[bar('door',20),wall(0,20,0,3)],E); T(1,'guide со стеклом',lambda:[bar('guide',20),wall(-20,0,0,5,'glass')],E)
# ── 2. профили ──
T(2,'швеллер с отверстиями',lambda:channel(300,120,50,4,holes=[(50,60,40),(130,60,60,20),('top',200,25,9),('bot',200,25,9),('flg',240,60,50)]),'-35,26'); T(2,'лонжерон rp=150',lambda:channel([(0,0,0),(500,0,0),(700,0,90),(1100,0,90),(1300,0,0),(1700,0,0)],120,50,4,rp=150,holes=[(600,60,30),('top',900,25,9)]),'-35,26')
T(2,'консоль перем. высоты',lambda:channel(420,h=[(0,150),(90,150),(260,90),(420,80)],b=50,t=4,flat='top',holes=[(60,75,40),(200,100,34),(340,110,28)]),'-60,20'); T(2,'уголок, косые торцы',lambda:angle(200,40,50,4,holes=[(100,25,9),('web',60,20,9),('web',130,20,30,9)],miter=(45,45)),'60,30')
T(2,'шляпа a=80',lambda:hat(200,40,50,2,18,holes=[(50,0,8),('bot',50,34,6),('bot',50,-34,6)],a=80),'35,30'); T(2,'дуга крыши',lambda:hat(arc_path((0,-1000,0),(0,1000,0),250),40,50,2,18),'35,20'); T(2,'зет',lambda:zed(200,60,30,2,holes=[(40,30,8),('top',160,18,7)]),'40,20')
T(2,'труба, скосы',lambda:rtube(200,40,40,2,holes=[('z',60,0,9),(100,0,9),('y',140,20,9)],bevel=(30,-30)),'-60,25'); T(2,'С-профиль, вырезы',lambda:cprofile(260,100,50,2.5,15,notch=[('top',0,40),('bot',-40,None)]),'60,20'); T(2,'полоса',lambda:flat_bar(160,30,4,holes=[(20,0,9),('cs',80,0,6,12),(130,0,30,10)]),'-50,40')
T(2,'труба гнутая',lambda:rtube([(0,0,0),(0,0,600),(500,0,900),(1200,0,900)],40,40,2,rp=120),'-60,20'); T(2,'кольцо из уголка',lambda:bar(S.sec_angle,ring_path(300),closed=True,args=dict(h=20,b=30,t=3)),'35,35'); T(2,'арка колеса',lambda:angle(arc3((0,0,0),480,180,0),30,40,2),'60,20'); T(2,'накладка ступени ПА-188',lambda:bar('ПА-188',200),'40,40'); T(2,'профиль полки ПА-186',lambda:bar('ПА-186',200),'40,30')
T(2,'молдинг по пути',lambda:molding([(0,0,0),(300,0,0),(300,200,0)],rp=60),'-60,40'); T(2,'капельник',lambda:drip(300),'60,30'); T(2,'кант Т на фанеру',lambda:trim(200,10,'T'),'-60,30'); T(2,'наконечник молдинга',lambda:[end_cap('molding'),bar('molding',60)],'130,30'); T(2,'окантовка арки',lambda:trim(arc3((0,0,0),400,0,180,'xz')[::-1],2,'arch',up=(0,-1,0)),'-60,10')
T(2,'труба sec_tube по пути',lambda:bar(S.sec_tube,[(0,0,0),(0,0,300),(250,0,480)],rp=90,args=dict(D=32,t=2.5)),'-60,20'); T(2,'fuse: косынка к швеллеру',lambda:fuse(channel(200,80,50,4,holes=[(150,40,12)]),gusset_plate(44,60,4).tf(Tr(60,4,4)@frame((0,0,0),(1,0,0),(0,1,0)))),'60,30')
# ── 3. листы ──
T(3,'plate',lambda:plate(200,120,4,15,holes=[(-80,-40,9),(80,-40,9),('rect',0,10,60,40,6),('cs',-80,40,7,14),('hex',80,40,14)],ch=.6),'-60,40'); T(3,'plate по точкам',lambda:plate([(0,0),(120,0),(120,40),(40,120),(0,120)],t=5,r=[5,10,20,20,10],holes=[(20,20,11),(90,20,11),(20,90,11)]),'-60,40'); T(3,'row, rim',lambda:plate(400,300,3,30,holes=rim((400,300,30),12,80,6.5)+row((-150,0),(150,0),5,'cs',8,16)),'-60,45')
T(3,'flanged кругом, lip',lambda:flanged(300,200,1.5,18,30,lip=6),'-60,-30'); T(3,"flanged sides='lrt'",lambda:flanged(300,200,2,25,sides='lrt',holes=[(-100,0,9)]),'-60,-30'); T(3,'lid',lambda:lid(420,300,50,1.5,20,10,step=(45,6)),'-60,30'); T(3,'beaded: line, ring',lambda:beaded(400,400,1.2,[bead_line(-150,-150,150,150,30,7),bead_line(-150,150,150,-150,30,7),bead_ring(0,0,120,24,7)]),'-60,45')
T(3,'beaded: round насквозь',lambda:beaded(600,300,1,[bead_line(-400,y,400,y,24,6,kind='round') for y in(-90,-30,30,90)],holes=[(0,0,60)]),'-60,40'); T(3,'beaded: rect ±',lambda:beaded(600,300,1,[bead_rect(-140,0,220,220,30,8),bead_rect(140,0,220,220,30,-8)]),'-60,40'); T(3,'beaded: path',lambda:beaded(400,300,1,[bead_path([(-150,-100),(150,-100),(150,100),(-150,100)],20,6,40,True),bead_path([(-80,-40),(0,40),(80,-40)],18,6,15)]),'-60,40')
T(3,'fold ×2',lambda:fold(fold(plate(260,60,3,holes=[(-100,0,9),(0,0,30),(100,0,9)]),60,90),-60,-90,dir=180),'-60,30'); T(3,'fold под 45°',lambda:fold(plate(200,200,3,20),40,60,4,45,40),'-60,30'); T(3,'wrap: бампер',lambda:wrap(beaded(1200,200,2,[bead_line(-550,0,550,0,60,12)],holes=[(0,60,30)]),[(-500,-150),(-450,0),(450,0),(500,-150)],120),'-60,35'); T(3,'bend_y',lambda:bend_y(beaded(600,900,1.2,[bead_line(-250,y,250,y,30,7) for y in(-200,0,200)],20,[('rect',0,330,400,150,40)]),900),'-60,20')
T(3,'curved_panel',lambda:curved_panel(lambda x,y:60*np.cos(x/300)*np.cos(y/250),700,500,1.2,60,holes=[('rect',0,80,360,200,50)],beads=[bead_line(-250,-150,250,-150,30,6)]),'-60,35'); T(3,'curved_panel, борт',lambda:curved_panel(lambda x,y:-x*x/1800-y*y/2500,500,400,1.2,40,flange=15),'-60,35'); T(3,'corrugated trap',lambda:corrugated(500,400,.8,50,12,holes=[(0,0,30)])); T(3,'corrugated sine',lambda:corrugated(500,300,.8,30,8,'sine'))
T(3,'louvers',lambda:louvers(300,300,8,flange=12)); T(3,'louvers vert, 18',lambda:louvers(480,260,18,vert=True,flange=15)); T(3,'louvers_on',lambda:louvers_on(plate(300,200,1.5,20,mat='zinc'),[(x,y,a) for x,y,a in((-70,40,0),(-70,-40,0),(80,0,90))],110,18,9)); T(3,'grille cells',lambda:grille(260,160,10,6,3,12,20,12,mat='plastic_grey'),'-60,45'); T(3,'grille slats',lambda:grille(300,160,1,7,3,14,22,10,kind='slats',tilt=30,mullions=2,mat='plastic_grey'),'-60,45'); T(3,'grille slots',lambda:grille(200,140,3,9,4,14,2,10,kind='slots',mat='zinc'),'-60,45')
T(3,'press ×2, bead_area',lambda:press(press(plate(400,300,1.2,10,mat='paint_body'),[bead_area(ring2(300,200,40),8)]),[bead_ring(0,0,100,16,4)],z=8)); T(3,'bend_cyl под 30°',lambda:bend_cyl(plate(400,200,2,20,holes=[(0,0,40)],mat='paint_body'),300,30),'-60,30'); T(3,'bulge',lambda:bulge(plate(300,200,1.5,30,mat='paint_body'),25,300,200)); T(3,'contour_body: лоток',lambda:Part(contour_body(inset(ring2(140,100,24),4),[(0,0),(4,4),(4,22),(2,24),(-3,24),(-3,3)]),'plastic_grey'),'-60,45')
# ── 4. кронштейны, петли ──
T(4,'gusset',lambda:gusset(120,90,4,holes=[(35,30,20)],mat='paint_grey'),'-60,45'); T(4,'gusset flange',lambda:gusset(120,120,3,flange=18,holes=[(40,40,30)],mat='paint_grey'),'-60,40'); T(4,'gusset arc',lambda:gusset(120,120,4,arc=22,mat='paint_grey'),'-60,45'); T(4,'bracket_L dart',lambda:bracket_L(60,80,40,4,holes=[('a',48,0,9),('b',62,0,20,9)],rc=8,darts=1,mat='paint_grey'),'40,30'); T(4,'bracket_L ribs=2',lambda:bracket_L(80,100,60,5,holes=[('a',55,-15,11),('a',55,15,11),('b',70,0,13)],ribs=2,mat='paint_grey'),'40,30')
T(4,'bracket_L 120°',lambda:bracket_L(60,60,30,3,ang=120,holes=[(40,0,9),('b',40,0,9)],mat='paint_grey'),'40,30'); T(4,'bracket_U',lambda:bracket_U(60,50,40,4,holes=[(0,0,11),('sides',45,0,10)],rc=19,mat='paint_grey'),'-60,30'); T(4,'bracket_U ribs',lambda:bracket_U(70,80,50,5,holes=[(0,0,11),('sides',52,0,14)],ribs=1,rc=12,mat='paint_grey'),'-60,30'); T(4,'bracket_Z darts',lambda:bracket_Z(50,40,45,35,4,holes=[('a',18,0,9),('b',30,0,9)],rc=8,darts=1,mat='paint_grey'),'-60,30'); T(4,'bracket_Z 60°',lambda:bracket_Z(50,40,45,35,4,ang=60,holes=[('a','cs',20,0,7,13),('b',28,0,18,9)],rc=8,mat='paint_grey'),'-60,30')
T(4,'bracket_hat',lambda:bracket_hat(60,30,30,30,3,holes=[(0,0,9),('feet',18,0,9)],rc=8,mat='paint_grey'),'-60,30'); T(4,'bracket (ломаная)',lambda:bracket([(0,60),(0,0),(50,0),(80,30),(120,30)],30,4,holes=[(0,20,0,9),(1,25,0,20,8),(3,20,0,9)],rc=10,mat='paint_grey'),'-60,30'); T(4,'strap',lambda:strap(40,24,2.5,24),'-60,30')
T(4,'hinge piano 180',lambda:hinge(300,30,1.5,4),'-60,40'); T(4,'hinge piano 120',lambda:hinge(150,30,1.5,4,open=120),'-60,30'); T(4,'hinge card',lambda:hinge(100,38,2.5,7,kind='card'),'-60,40'); T(4,'hinge card 60',lambda:hinge(100,38,2.5,7,kind='card',open=60),'-60,30'); T(4,'hinge торец 150',lambda:hinge(60,30,2,6,open=150),E); T(4,'hinge сложена',lambda:hinge(60,30,2,6,open=0),E)
# ── 5. замки, ручки, упоры ──
T(5,'lock_cam',lambda:lock_cam(),'-60,30'); T(5,'lock_cam разрез',lambda:lock_cam(),E,1,None,(1,0,0,0)); T(5,"lock_cam 'sq', jog",lambda:lock_cam(key='sq',jog=8,a=20,tongue=60),'-60,-20'); T(5,'latch',lambda:latch(),'-60,40'); T(5,'lock_door',lambda:lock_door(),'-30,35',clash=True); T(5,'striker pin',lambda:striker(),'-60,40'); T(5,'striker loop',lambda:striker('loop'),'-60,40'); T(5,'striker angle',lambda:striker('angle',t=3),'40,40'); T(5,'striker plate',lambda:striker('plate',t=2),'-60,40'); T(5,'escutcheon',lambda:escutcheon(),'-60,50')
T(5,'stay',lambda:stay(160,140,slot=40),'-60,40'); T(5,'stay_gas',lambda:stay_gas(),'-30,20'); T(5,'buffer mush',lambda:buffer(),'-60,20'); T(5,'buffer stud',lambda:buffer('stud'),'-60,20'); T(5,'buffer screw',lambda:buffer('screw',D=28,h=18,d=6),'-60,45'); T(5,'buffer block',lambda:buffer('block',D=60,h=20),'-60,40')
T(5,'handle_bow',lambda:handle_bow(),'-60,30'); T(5,'handle_bow thread',lambda:handle_bow(300,60,20,feet='thread',dh=8),'-60,-20'); T(5,'handle_strap',lambda:handle_strap(),'-60,30'); T(5,'handle_cap',lambda:handle_cap(),'-30,30'); T(5,'handle_door',lambda:handle_door(),'-60,35'); T(5,'handle_lever',lambda:handle_lever(),'-60,35')
# ── 6. остекление, кузов, салон, сварка ──
W1=window_path(600,400,80); fs=lambda x,y:-x*x/3000-y*y/1800
T(6,'glazing',lambda:glazing(window_path(900,600,90)),'-60,40'); T(6,'glazing в разрезе',lambda:{k:S.cut(v,box(2000,2000,99,(1000,0,-50))) for k,v in glazing(window_path(200,150,40)).items()},'20,15'); T(6,'glassU + стекло',lambda:glazing(trapeze_path(300,240,200,[20,20,40,40]),kind='glassU'),'-60,45'); T(6,'glass R=2500',lambda:glass(1200,700,90,6,R=2500),'-60,30')
T(6,'гнутое окно (warp_to)',lambda:{**{k:warp_to(v,fs) for k,v in glazing(W1,face='out').items()},'p':curved_panel(fs,900,650,2,40,holes=[CrossSection([W1])])}); T(6,'кант по краю, flip',lambda:[plate(200,140,2,20,mat='paint_body'),seal_frame((200,140,20),'kant',flip=True)],'-60,40'); T(6,'рамка ПА-003-01',lambda:seal_frame((400,300,0),'ПА-003-01'),'-60,30'); T(6,'рамка из уголка',lambda:seal_frame((400,300,30),S.sec_angle(30,25,3),mat='paint_grey'),'-60,30'); T(6,'ПР-083 в проёме',lambda:[seal_frame((500,900,70),'ПР-083',tp=3),plate(620,1020,3,holes=[('rect',0,0,500,900,70)],mat='paint_body')],'-60,40')
if os.path.exists(B+'/layout.py'):
    import layout as LY
    def side():
        pts,pl,sd=LY.opening('wR2'); lo,hi=np.min(pts,0),np.max(pts,0); c=(lo+hi)/2; w,h=hi-lo; return {**{k:on_body(v,pl,sd) for k,v in glazing(pts,face='out').items()},'p':on_body(plate(w+300,h+420,1.2,20,holes=[CrossSection([pts-c])],mat='paint_body').tf(Tr(*c,-1.2)),pl,sd)}
    T(6,'on_body: окно борта',side,'-60,25')
    def ribs():
        x=-1650; N=S.nb; return [on_body(plate(500,700,1,mat='paint_body').tf(Tr(x,1250,-1)),'xz',1),Part(LY.post(x+60,930,1570,N(S.sec_hat(30,50,2,18),True),1,1),'paint_grey'),Part(LY.belt(1200,N(S.sec_angle(30,30,2),True),(x+230,1200),(x-230,1200),32),'zinc'),Part(LY.seal(rrect_(x-120,1250,150,240),N('D'),'xz',1,-.2),'rubber')]
    rrect_=lambda x,z,w,h: window_path(w,h,40)+(x,z)
    T(6,'nb: борт изнутри',ribs,'-40,25',clash=False); T(6,'nb: борт снаружи',ribs,'140,20',clash=False)
T(6,'ribbed_mat ribs',lambda:ribbed_mat(300,200,r=20,edge=12,mat='rubber_grey'),'-60,40'); T(6,'ribbed_mat coin',lambda:ribbed_mat(300,200,pitch=22,kind='coin',edge=8,mat='rubber_grey'),'-60,40'); T(6,'ribbed_mat tread',lambda:ribbed_mat(300,200,3,pitch=20,kind='tread',mat='alu'),'-60,40'); T(6,'plywood',lambda:plywood(300,200,12,10,holes=[(-120,-70,9),(120,70,9),('cs',0,0,8,16)]),'-60,40'); T(6,'plywood: слои',lambda:plywood(60,40,12,4),'-60,30'); T(6,'insulation quilt',lambda:insulation(400,300,25,kind='quilt'),'-60,40'); T(6,'insulation slab',lambda:insulation(300,200,20,20),'-60,40')
T(6,'weld_bead угол',lambda:[Part([(box(120,40,4,(60,20,-4)),'paint_grey'),(box(120,4,40,(60,-2,-4)),'paint_grey')]),weld_bead([(5,0,0),(115,0,0)],5,(0,1,1),mat='steel')],'50,30',clash=False); T(6,'weld_bead стык',lambda:[plate(120,60,4,mat='paint_grey'),weld_bead([(-60,0,4),(60,0,4)],5,ang=180,mat='steel')],'-60,35',clash=False); T(6,'weld_ring',lambda:[Part([(cyl(120,4,-4),'paint_grey'),(cyl(50,50),'paint_grey')]),weld_ring(50,6,mat='steel')],'-60,30',clash=False); T(6,'spot_welds',lambda:[plate(120,30,1.5,mat='paint_body'),spot_welds([(x,0,1.5) for x in range(-50,51,20)])],'-60,40',clash=False)
# ── 7. узел «люк» и крупные планы ──
def hatch():
    """крышка с жалюзи на рояльной петле, рамка из уголка, уплотнитель, замок, упор, буферы, заклёпки по рамкам отверстий"""
    w,h=460,300; L={}; fl=seal_frame((w+8,h+8,0),S.sec_angle(28,24,2),mat='paint_grey').tf(Tr(0,0,-28)); L['рамка']=fl
    q=rim((w,h,0),10,70,5); lid_=louvers(w,h,6,rows=2,t=1.5,r=0,L=150,H=7,flange=14,margin=62,holes=[(0,-h/2+42,22.6)],mat='paint_body'); hg=hinge(w-60,26,1.5,4,mat='zinc_white',holes=(row((-180,16),(180,16),5,4.2),row((-180,16),(180,16),5,4.2))); L['a']=hg.a.tf(Tr(0,h/2+8,3.5)); L['b']=hg.b.tf(Tr(0,h/2+8,3.5)); L['ось']=hg.pin.tf(Tr(0,h/2+8,3.5))
    lid_=S.cut(lid_.tf(Tr(0,0,-1.5)),[tf(cyl(4.2,20,-10),A) for A in L['b'].info['at']]); L['крышка']=lid_; L['замок'],*_=[flat(lock_cam(tongue=48,a=-90,lid=1.5))[1].tf(Tr(0,-h/2+42,0))]
    for n,A in enumerate(L['b'].info['at']): L[f'закл{n}']=fast.rivet(4,8).tf(A)
    return L
T(7,'люк в сборе',hatch,'-50,40',clash=False); T(7,'люк: петля и заклёпки',hatch,'-50,40',4,(-120,150,0),clash=False); T(7,'люк снизу',hatch,'-50,-35',clash=False)
T(7,'угол остекления',lambda:glazing(W1),'-60,35',4.5,(-260,-170,0)); T(7,'звенья петли',lambda:hinge(120,30,1.5,5),'-60,40',1.7); T(7,'замок крупно',lambda:lock_cam(),'-60,30',1.6,(0,0,-8)); T(7,'валик крупно',lambda:[plate(120,120,4,mat='paint_grey'),weld_bead([(-60,0,4),(60,0,4)],5,ang=180,mat='steel')],'-60,45',2.6,(0,0,4),clash=False); T(7,'жалюзи крупно',lambda:louvers(300,300,8,mat='zinc'),'-50,40',4,(-110,-20,0)); T(7,'угол ПР-083',lambda:[seal_frame((500,900,70),'ПР-083',tp=3),plate(620,1020,3,holes=[('rect',0,0,500,900,70)],mat='paint_body')],'-60,40',7,(-225,-425,5))
# ── проверки размеров ──
print('размеры:'); q=lambda a,b,e=.02: bool(np.all(np.abs(_A(a)-_A(b))<e)); _A=np.asarray
C('швеллер 800×120×50',q(bb(channel(800,120,50,4)),[0,0,0,800,50,120])); C('уголок по наружным граням',q(bb(angle(100,40,50,4)),[0,0,0,100,50,40])); C('шляпа h b f',q(bb(hat(100,40,50,2,18)),[0,-43,0,100,43,40]))
p=plate(200,60,3,holes=[(60,0,9)]); C('fold вверх: уголок 100×100 по наружным граням',q(bb(fold(p,0,90)),[-100,-30,0,0,30,100])); C('fold вниз',q(bb(fold(p,0,-90)),[-100,-30,-97,0,30,3])); a=fold(p,0,90).info['at'][0]; C('рамка отверстия после fold: x=−3 (внутр. грань), z=60, нормаль −X',q(a[:3,3],[-3,0,60],.05) and q(a[:3,2],[-1,0,0]))
b=bend_x(plate(500,20,2),300); r=np.hypot(*(mesh_vf(b.bodies[0][0])[0][:,[0,2]]-[0,-300]).T); C('bend_x: все вершины на R и R+t',bool(np.all(np.minimum(abs(r-300),abs(r-302))<.02)))
f=lambda x,y:-x*x/2500-y*y/4000; V=mesh_vf(warp_to(plate(600,400,2),f).bodies[0][0])[0]; z=f(V[:,0],V[:,1]); C('warp_to: нижняя грань на поверхности',float(np.abs(V[:,2]-z).min())<1e-3 and float((V[:,2]-z).max())<2.2)
h=[sum((x.solid()^y.solid()).volume() for x,y in((u.a,u.b),(u.a,u.pin),(u.b,u.pin))) for u in(hinge(100,30,1.5,5,open=o) for o in range(0,271,30))]; C('петля 0…270° без пересечений',max(h)<1)
g=channel(100,60,40,4,holes=[(30,30,9)]); m=g.mirror('y'); C('mirror: рамка едет и остаётся правой',q(m.info['at'][0][:3,3],[30,0,30]) and q(m.info['at'][0][:3,2],[0,1,0]) and np.linalg.det(m.info['at'][0][:3,:3])>.99)
C('сечения: площадь = сумма стенок',abs(sum(abs(q.area()) for q in [S.sec_c(100,50,2,15).cs()])-2*(100+2*50+2*15-8*2+.0))<16 and S.sec_rtube(40,40,2).cs().area()<4*40*2 and S.sec_zed(60,30,2).cs().area()>0 and S.sec_flat(4,30).cs().area()==120 and S.sec_tbar(40,40,4).cs().area()>=304 and S.sec_bent([(0,0),(30,0),(30,20)],2).cs().area()>90)
P=fillet2([(0,0),(100,0),(100,60),(0,60)],[0,10,20,30]); C('fillet2: габарит и углы',q(P.min(0),[0,0]) and q(P.max(0),[100,60]) and len(P)>8); C('ring2/shape2/inset',q(inset(ring2(100,60,10),5).max(0),[45,25]) and abs(shape2((100,60,10)).area()-(6000-(4-pi)*100))<12); r=resample([(0,0,0),(100,0,0),(100,50,0)],10); C('resample: шаг не больше заданного',bool(np.linalg.norm(np.diff(r,axis=0),axis=1).max()<=10.01))
G=surf([[(x,y,-x*x/2000) for y in np.linspace(-200,200,5)] for x in np.linspace(-300,300,13)],np.linspace(-300,300,13),np.linspace(-200,200,5)); v=_A(G(_A([10.,155.]),_A([5.,-70.]))); C('surf: сетка → гладкая функция',q(v[...,2],[-.05,-12.01],.1)); C('cut/fuse сохраняют рамки',len(fuse(cut(g,box(5,5,5,(80,0,0))),box(5,5,5,(50,-4,0))).info['at'])==1); C('keyhole2: площадь',50<keyhole2().area()<110)
h=channel(100,60,40,4,holes=[(50,30,9),('top',50,25,9),('bot',50,25,9)]); z=lambda d,i=None: [a[:3,3].round(3).tolist() for a in frames(h,d,i)]; C('frames: грань выбирается по направлению',z('+z')==[[50,25,60],[50,25,4]] and z('-z')==[[50,25,56],[50,25,0]] and z('-y')==[[50,0,30]] and z((0,1,0),0)==[[50,4,30]])
c=fast.clamp_band(40,12); p=plate(60,40,3,holes=[(0,0,9)],mount=Tr(5,5,3)); u=(c+p).tf(Tr(1,2,3)); C('сложение с деталями других модулей: рамки едут',len(u.info['at'])==2 and q(u.info['at'][1][:3,3],[1,2,6]) and q(u.info['mount'][:3,3],[6,7,6]) and len(sum([p,c,p]).bodies)==3 and q(fold(p,-15,90,dir=180).tf(Tr(0,0,1)).info['mount'][:3,3],[5,5,4]))
C('все коды каталога строятся',all(bar(c,50).bodies[0][0].volume()>0 for c in S.CODES)); C('код с латиницей и хвостом',profile('ПP-015-1300')[0].mat=='rubber')
# ── листы ──
if PIC:
    from gl import Scene; from view import axes,font; from PIL import Image,ImageDraw
    sc=Scene((1,1,1)); os.makedirs(B+'/prev',exist_ok=True)
    def cell(P,d,k,at,cut,W,H,n):
        sc.items=[]; lo,hi=P.bbox()
        for i,(b,m) in enumerate(P.bodies): V,F=mesh_vf(b); sc.add((n,i),V,F,m,np.eye(4)[None],[1])
        R,U,Vw=axes(d); K=np.array([[x,y,z] for x in(lo[0],hi[0]) for y in(lo[1],hi[1]) for z in(lo[2],hi[2])]); c=(lo+hi)/2; q=(K-c)@np.stack([R,U],1); a,b=q.min(0),q.max(0); c=c+R*(a[0]+b[0])/2+U*(a[1]+b[1])/2; w,h=b-a
        im,_=sc.render(c if at is None else _A(at,float),R,U,Vw,max(h/2,w/2*H/W,.5)*1.12/k,np.linalg.norm(hi-lo)*2+20,W,H,cut=cut)
        for v in list(sc.cache.values()):
            if v[0] is not None: v[0].release()
        sc.cache.clear(); return im
    for sh,L in sorted(SH.items()):
        cols,W,H=(3,660,460) if sh==7 else (7,300,250); im=Image.new('RGB',(cols*W,-(-len(L)//cols)*H),'white'); dr=ImageDraw.Draw(im); ft=font(15)
        for i,(name,P,d,k,at,cut) in enumerate(L): x,y=i%cols*W,i//cols*H; im.paste(cell(P,d,k,at,cut,W-2,H-24,i),(x+1,y+23)); dr.rectangle((x,y,x+W-1,y+H-1),outline=(190,190,190)); dr.text((x+6,y+3),f'{name}  · {P.tris()}',fill=(20,20,20),font=ft)
        im.save(f'{B}/prev/kit_sheet_{sh}.png'); print('лист',f'{B}/prev/kit_sheet_{sh}.png',im.size)
t=np.array([s[2] for s in stat]); n=np.array([s[1] for s in stat]); print(f'\nпримеров {len(stat)}; время медиана {np.median(t):.0f} мс, больше 200 мс: {[(s[0],round(s[2])) for s in stat if s[2]>200]}; треугольников медиана {int(np.median(n))}, больше 8000: {[(s[0],s[1]) for s in stat if s[1]>8000]}; всего {time.perf_counter()-T0:.0f} с'); print('ОШИБКИ:' if bad else 'ошибок нет',*bad,sep='\n  ')
