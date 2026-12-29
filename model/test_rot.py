"""Тест rot.py: строит варианты всех функций, проверяет тела, цельность, proxy/low, размеры подшипников и зацепления; листы — prev/kit_rot_1..N.png
запуск: PY test_rot.py [номер листа …] [--nopic]"""
import sys,os,time,math; B=os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0,B)
for q in (sys.stdout,sys.stderr):
    if hasattr(q,'reconfigure'): q.reconfigure(encoding='utf-8',errors='replace')      # вывод в файл на Windows
import numpy as np
from core import *
import core, rot
from rot import *
NOPIC='--nopic' in sys.argv; ONLY={int(a) for a in sys.argv[1:] if a.isdigit()}; BAD=[]; TT=[0.0,0,0]; USED=set()
for _n in rot.__all__:   # какие функции реально вызваны
    f=getattr(rot,_n)
    if callable(f) and not isinstance(f,type):
        def w(*a,_f=f,_n=_n,**k): USED.add(_n); return _f(*a,**k)
        w.info_=_n; globals()[_n]=w
def bad(name,msg): BAD.append(f'{name}: {msg}'); print('   !!',msg)
def chk(name,fn,pieces=1,wide=False):
    """pieces — сколько отдельных кусков допустимо в каждом теле (None — не проверять)"""
    t=time.perf_counter(); p=fn(); dt=time.perf_counter()-t; q=as_part(p); lo,hi=q.bbox(); sz=hi-lo; TT[0]+=dt; TT[1]+=1; TT[2]+=q.tris()
    print(f'{name:34s} тр={q.tris():5d} low={sum(b.num_tri() for b,_ in (q.low or [])):4d} {dt*1000:6.1f} мс  {sz[0]:.0f}×{sz[1]:.0f}×{sz[2]:.0f}')
    for b,m in q.bodies:
        if b.status()!=m3.Error.NoError or b.volume()<=0: bad(name,f'тело {m}: {b.status()} V={b.volume():.3g}')
        k=len(b.decompose())
        if pieces and k>pieces and m not in('steel_bright','label'): bad(name,f'тело {m}: кусков {k}, ожидалось ≤{pieces}')
    if dt>.2: bad(name,f'медленно: {dt:.2f} с')
    if isinstance(p,Part):
        if 'h' not in p.info: bad(name,'нет info[h]')
        for what,x in (('proxy',p.proxy),('low',union([b for b,_ in p.low]) if p.low else None)):
            if x is None: continue
            if x.status()!=m3.Error.NoError or x.volume()<=0: bad(name,f'{what}: {x.status()} V={x.volume():.3g}'); continue
            a,b=bbox(x); d=max((lo-a).max(),(b-hi).max()); e=max((a-lo).max(),(hi-b).max()); T=.06*sz.max()+1.2
            if d>T or (e>.16*sz.max()+1.5 and not wide): bad(name,f'{what}: габарит расходится (наружу {d:.1f}, внутрь {e:.1f})')
    return q
from gl import Scene
from PIL import Image,ImageDraw,ImageFont
def axes(az,el):
    a,e=np.radians([az,el]); V=np.array([np.cos(e)*np.cos(a),np.cos(e)*np.sin(a),np.sin(e)]); R=np.cross([0,0,1],V); R/=np.linalg.norm(R); return R,np.cross(V,R),V
def sheet(items,file,cols=7,cell=300,az=35,el=30,pad=1.14):
    """items: [(имя, Part, опции)]: T — поворот, cut=1 — разрез плоскостью Y=0, az/el — вид"""
    if NOPIC: return
    rows=(len(items)+cols-1)//cols; sc=Scene((1,1,1)); fs=max(12,cell//24); f=ImageFont.truetype('arial.ttf',fs); S=Image.new('RGB',(cols*cell,rows*cell),(255,255,255)); dr=ImageDraw.Draw(S)
    for i,(name,p,o) in enumerate(items):
        T0=o.get('T',np.eye(4)); cut=o.get('cut'); R,U,V=axes(o.get('az',68 if cut else az),o.get('el',14 if cut else el)); sc.items=[]; M=[(mesh_vf(b),m) for b,m in p.bodies]; A=pts_tf(T0,np.vstack([v for (v,_),m in M])); c=(A.min(0)+A.max(0))/2; q=(A-c)@np.stack([R,U],1); a,b=q.min(0),q.max(0); c=c+R*(a[0]+b[0])/2+U*(a[1]+b[1])/2; sz=A.max(0)-A.min(0)
        for j,((v,fc),m) in enumerate(M): sc.add((i,j),v,fc,m,np.array([T0]),[i*100+j+1])
        im,_=sc.render(c,R,U,V,max(b-a)/2*pad,float(np.linalg.norm(sz))+10,cell,cell,cut=(0,1,0,float((A.min(0)+A.max(0))[1]/2)) if cut else None); x,y=(i%cols)*cell,(i//cols)*cell; S.paste(im,(x,y)); dr.rectangle((x,y,x+cell-1,y+cell-1),outline=(214,214,214)); dr.text((x+5,y+3),name,fill=(0,0,0),font=f); dr.text((x+5,y+cell-fs-6),f'{p.tris()} тр.  {sz[0]:.0f}×{sz[1]:.0f}×{sz[2]:.0f}',fill=(110,110,110),font=f)
    os.makedirs(f'{B}/prev',exist_ok=True); S.save(f'{B}/prev/{file}'); print('→',f'prev/{file}',S.size)
def group(n,title):
    def dec(fn):
        if ONLY and n not in ONLY: return fn
        print(f'── лист {n}: {title}'); L=[]
        def a(name,f,pieces=1,wide=False,**o): L.append((name,chk(name,f,pieces,wide),o))
        fn(a,L); sheet(L,f'kit_rot_{n}.png'); return fn
    return dec
V=lambda A,TA,B_,TB: (tf(A.bodies[0][0],TA)^tf(B_.bodies[0][0],TB)).volume()
def mesh_ok(name,v,lim):
    print(f'   зацепление {name}: пересечение {v:.1f} мм³'); 
    if v>lim: bad(name,f'зубья пересекаются: {v:.1f} мм³ > {lim}')
# ───── 1. подшипники ─────
REF='''60206 30 62 16|180206 30 62 16|6-114 70 110 20|207 35 72 17|208 40 80 18|209 45 85 19|305 25 62 17|306 30 72 19|307 35 80 21|308 40 90 23|309 45 100 25|310 50 110 27|102409 45 120 29|180604 20 52 21|6303 17 47 14|180502 15 35 14|280203 17 40 12
50408 40 110 27|50409 45 120 29|50308 40 90 23|42205 25 52 15|7506А 30 62 21.25|7507А 35 72 24.25|7508А 40 80 24.75|7509А 45 85 24.75|7510А 50 90 24.75|7511А 55 100 26.75|7512А 60 110 29.75|7513А 65 120 32.75|7514А 70 125 33.25|7515А 75 130 33.25|7516А 80 140 35.25
7517А 85 150 38.5|7518А 90 160 42.5|7519А 95 170 45.5|7520А 100 180 49|7609 45 100 38.25|7611 55 120 45.5|7612 60 130 48.5|7613 65 140 51|6-7205А ГОСТ 27365-87 25 52 16.25|В6-180502К1С9 15 35 14|6205-2RS 25 52 15|62303.2RS 17 47 19|8206 30 52 16|76-180205К1С17 25 52 15'''.replace('\n','|').split('|')
@group(1,'подшипники')
def g1(a,L):
    for r in REF:
        c,d,D,H=r.rsplit(' ',3); t=brg_dims(c)
        if tuple(map(float,(d,D,H)))!=tuple(map(float,t[1:4])): bad(c,f'размеры {t[1:4]}, должно быть {d}×{D}×{H}')
    for c in '60206 180206 6-114 804704 804805 27709 27911 7609 7611 7612 7613 7815 7718 102409 180604 6303 180502 20703 280203 50408 50409 50308 207 208 209 305 306 307 308 309 310 42205'.split()+[f'75{i:02d}А' for i in range(6,21)]:
        p=brg(c); lo,hi=p.bbox(); t=brg_dims(c)
        if abs(hi[0]-t[2]/2)>.02*t[2]+.1: bad(c,f'наружный Ø {2*hi[0]:.1f} вместо {t[2]}')
        if rot._norm(c) not in BRG: bad(c,'нет в таблице BRG')
        if any(b.status()!=m3.Error.NoError or b.volume()<=0 for b,_ in p.bodies): bad(c,'битое тело')
    for c in('60206','180206','20703','50308','7510А','102409','42205','804704','6-ИК8-45×55×16','ШС-30','8208'): a(f'brg {c}',lambda:brg(c),pieces=2 if c=='180206' else 1)
    a('60206 разрез',lambda:brg('60206'),cut=1); a('180206 разрез',lambda:brg('180206'),pieces=2,cut=1); a('7510А разрез',lambda:brg('7510А'),cut=1); a('102409 разрез',lambda:brg('102409'),cut=1); a('804704 разрез',lambda:brg('804704'),cut=1)
    a("7510А only='in'",lambda:brg('7510А',only='in')); a("7510А only='out'",lambda:brg('7510А',only='out')); a('ball angular',lambda:ball_bearing(30,72,19,angular=True),cut=1); a('ball rows=2',lambda:ball_bearing(30,62,23.8,rows=2),cut=1)
    a('roller NU',lambda:roller_bearing(40,90,23,'NU'),cut=1); a('taper 27709',lambda:taper_bearing(45,100,32,29.5,20.5,25),cut=1); a('needle cage',lambda:needle_bearing(30,36,20,'cage')); a('needle full',lambda:needle_bearing(24,32,18,'full')); a('thrust',lambda:thrust_bearing(40,68,19),cut=1); a('thrust roller',lambda:thrust_bearing(50,80,16,roller=True)); a('release',lambda:release_bearing(55,90,22)); a('release разрез',lambda:release_bearing(55,90,22),cut=1); a('joint',lambda:joint_bearing(30,55,32,22),cut=1)
# ───── 2. валы и шлицы ─────
@group(2,'валы, шлицы, накатка')
def g2(a,L):
    a('вал КПП',lambda:shaft([(30,40,dict(spline=(10,26,32,4))),(35,20,dict(clip=True)),(45,30,dict(key=True)),(60,8),(40,50),(24,30,dict(thread=2)),(18,10)]))
    a('вал резьба+лыски',lambda:shaft([(16,24,dict(thread=1.5)),(20,40,dict(flats=(16,8,20))),(26,30,dict(holes=(6,15))),(20,20,dict(groove=(8,3,1.5)))],tap1=8))
    a('вал hex/sq',lambda:shaft([(20,20,dict(hex=17)),(16,40),(14,16,dict(sq=11)),(10,20,dict(thread=True))])); a('вал полый',lambda:shaft([(50,30),(70,12),(50,60,dict(spline=(48,2)))],bore=[(30,40),(22,99)]),cut=1)
    a('вал-шестерня',lambda:shaft([(35,40),(58,34,dict(gear=(4,13,22))),(35,24),(30,30,dict(wood=(6,22))),(20,24,dict(thread=1.5,relief=True))]))
    c=cam2(36,8); a('распредвал',lambda:shaft([(50,20)]+[q for i in range(3) for q in((52,14,dict(sec=c,ang=120*i)),(32,16),(48,18))]+[(30,20,dict(key=True))],centers=False),wide=True)
    a('вал конус+накатка',lambda:shaft([(12,20,dict(thread=1.75)),(26,14,dict(knurl='cross')),((20,14),30),(8,12)])); a('торцевые отв.',lambda:shaft([(40,60)],tap0=(12,1.75,24),bore1=[(20,12),(12,20)]),cut=1)
    a('шлиц прямобочный',lambda:Part(spline_rod('10x46x54x9',60,run1=18),h=60)); a('шлиц эвольв.',lambda:Part(spline_rod((50,2),40),h=40)); a('spline_hub',lambda:spline_hub('8x32x36x6',56,40,flange=(90,8))); a('spline_hub разрез',lambda:spline_hub((45,2.5),64,44),cut=1)
    a('spline_cut+key_cut',lambda:cut(Part(cyl(60,24),'steel',h=24),spline_cut((6,23,28,6),24))); a('шпон. паз втулки',lambda:cut(Part(tube(44,24,30),'steel',h=30),key_cut(24)))
    a('knurl прямая',lambda:knurl(30,12)); a('knurl сетка',lambda:knurl(24,18,'cross',bore=8)); a('cut/fuse',lambda:fuse(cut(gear(3,20,14,bore=16),cyl(6,40,-10).translate((20,0,0))),cyl(34,20)))
    h=spline_hub('10x46x54x9',70,40); s=shaft([(54,40,dict(spline='10x46x54x9'))],centers=False); v=V(h,I(),s,I()); mesh_ok('шлицевой вал во втулке',v,30); key_dims(24); a('spline2 треуг.',lambda:Part(ext(spline2((30,1),.0),16),h=16))
# ───── 3. цилиндрические ─────
@group(3,'цилиндрические шестерни, рейка, венцы')
def g3(a,L):
    a('gear m3 z20',lambda:gear(3,20,18,bore=20,key=True)); a('косозубая web',lambda:gear(4,35,28,bore=50,helix=24,web=10,holes=6,key=True)); a('hub+spline LH',lambda:gear(3.5,28,22,helix=-20,hub=(70,40,-8),spline=(46,2))); a('web разрез',lambda:gear(4,35,28,bore=50,helix=24,web=10,holes=6),cut=1)
    a('с муфтой и конусом',lambda:gear(3.5,30,20,bore=52,helix=25,top=[(90,8,dict(dog=36)),((76,72),14)])); a('блок шестерён',lambda:gear(4,17,30,bot=[(50,12),(35,30)],top=[(60,10),(76,24,dict(gear=(3.5,20))),(35,30)])); a('венец маховика',lambda:gear(3,130,14,bore=360,lead=4)); a('z=9 x=.4',lambda:gear(5,9,24,bore=14,x=.4))
    a('ring_gear',lambda:ring_gear(3,48,22,D=170,holes=(6,9,158))); a('sector_gear вал',lambda:sector_gear(6,14,3,34,hub=(38,40,-3),bot=[(38,40)],top=[(38,30),(34,40,dict(spline=(34,1.5)))])); a('sector_gear web',lambda:sector_gear(3,60,18,8,hub=(36,20),bore=18,web=4)); a('rack',lambda:rack(3,14,20,L=170)); a('rack round',lambda:rack(2.5,16,24,L=260,x0=90,round_=True))
    a('gear2 ext',lambda:Part(ext(gear2(2,24),6),h=6)); a('rack_cut в гайке',lambda:cut(Part(box(80,60,50,(40,0,-46),a='ccl'),'steel',h=50),mv(rack_cut(5,4,60),40-2*5*math.pi,0,0)))
    g=gear(3,25,20,bore=20); q=gear(3,17,20,bore=15); m=mate(g,q,35,phase=13); mesh_ok('прямозубые 25/17',V(g,Rz(13),q,m),3); L.append(('mate 25/17',g.tf(Rz(13))+q.tf(m),dict(el=88,az=-90)))
    g=gear(3,25,20,bore=20,helix=22); q=gear(3,33,20,bore=15,helix=-22); m=mate(g,q,50); mesh_ok('косозубые',V(g,I(),q,m),3); L.append(('mate косозубые',g+q.tf(m),dict(el=50)))
    g=ring_gear(3,60,20,220); q=gear(3,18,20,bore=15); m=mate(g,q,33,phase=7); mesh_ok('внутреннее',V(g,Rz(7),q,m),3); L.append(('mate внутр.',g.tf(Rz(7))+q.tf(m),dict(el=70)))
    g=rack(4,7,30,h=20); q=gear(4,17,26,bore=18); s=sector_gear(4,16,4,26,hub=(34,40,-7),bore=20); m=mate(g,q,20,z=13); m2=mate(g,s,66,z=13); mesh_ok('рейка-колесо',V(g,I(),q,m),5); mesh_ok('рейка-сектор',V(g,I(),s,m2),5); L.append(('mate рейка',g+q.tf(m),dict(el=12,az=-70)))
# ───── 4. конические и прочее ─────
@group(4,'конические, винтовые, храповики, синхронизаторы')
def g4(a,L):
    st=lambda:bevel_gear(5.5,11,22,24,bore=28,sphere=True); sd=lambda:bevel_gear(5.5,22,11,24,spline=(54,2.5),hub=(76,28)); a('сателлит',st); a('полуось',sd); a('полуось сзади',sd,T=Rx(180)); a('сателлит сзади',st,T=Rx(180))
    a('spiral ведомая',lambda:spiral_bevel(9.5,40,7,58,35,1,bore=240,back=22,holes=(12,14,270,18))); a('ведомая сзади',lambda:spiral_bevel(9.5,40,7,58,35,1,bore=240,back=22,holes=(12,14,270,18)),T=Rx(180)); a('spiral ведущая',lambda:spiral_bevel(9.5,7,40,58,35,-1,top=[(35,24)],bot=[(65,38),(60,50),(50,40,dict(spline=(50,2))),(36,30,dict(thread=2))]))
    for z1,z2,D2,b,E,sg in((7,40,380,58,0,1),(7,40,380,58,32,1),(6,38,360,52,40,-1)):
        t=time.perf_counter(); p,g,T=final_drive(z1,z2,D2,b,E,side=sg,bore=D2*.62,back=22,bot=[(D2*.17,38),(D2*.14,40)]); dt=time.perf_counter()-t; mesh_ok(f'гл. передача {z1}/{z2} E={E}',V(p,T,g,I()),.002*p.bodies[0][0].volume()); print(f'   final_drive {dt*1000:.0f} мс'); pv=(tf(p.proxy,T)^g.proxy).volume(); L.append((f'final_drive E={E}',g+p.tf(T),{}))
        if pv>.004*p.proxy.volume(): bad('final_drive',f'proxy пересекаются: {pv:.0f}')
    q=sd(); s=st(); A,W=diff_frames(q,s,4,10); mesh_ok('сателлит-полуось',max(V(s,w,q,x) for w in W for x in A),5); L.append(('diff_frames',sum([s.tf(w) for w in W],q+q.tf(A[1])),{}))
    a('worm',lambda:worm(3,1,36,50,bore=16,key=True)); a('worm вал LH',lambda:worm(2.5,4,30,40,hand=-1,top=[(20,15),(16,20,dict(key=True))],bot=[(20,15)])); w=worm(2,4,24,34,bore=9); q=gear(w.info['mn'],16,14,helix=w.info['helix'],bore=8); m=mate(w,q,60,phase=20,z=15); mesh_ok('червяк-колесо',V(w,Rz(20),q,m),1); L.append(('mate червяк',w.tf(Rz(20))+q.tf(m),{})); a('screw trap',lambda:screw_rod(24,5,80)); a('screw round',lambda:screw_rod(32,10,90,kind='round'))
    a('sprocket',lambda:sprocket(12.7,18,8.5,5,bore=20,hub=(34,16),key=True)); a('ratchet',lambda:ratchet(70,14,10,bore=20,key=True)); a('ratchet sq LH',lambda:ratchet(34,9,4,sq=9,hand=-1)); a('jaws',lambda:jaws(70,34,10,3,9,bore=20,key=True,hub=(40,18)))
    a('dog_ring',lambda:dog_ring(90,30,9,spline=(56,2),cone=(74,16))); a('sync_ring',lambda:sync_ring(92,42)); a('sync_ring снизу',lambda:sync_ring(92,42),T=Rx(180)); a('sync_sleeve',lambda:sync_sleeve(110,30,(74,2))); a('synchronizer',lambda:synchronizer(150,64,(10,46,54,9)),pieces=6); a('synchr. разрез',lambda:synchronizer(150,64,(10,46,54,9)),pieces=6,cut=1)
# ───── 5. шкивы, ремни, уплотнения ─────
@group(5,'шкивы, ремни, уплотнения, кольца')
def g5(a,L):
    P=[('литой 2р',lambda:pulley(180,2,'11x10',bore=30,hub=(56,48),web=8,holes=(4,26),key=True)),('литой 1р',lambda:pulley(130,1,'14x13',bore=25,hub=(48,30,-4),key=True)),('спицы 3р',lambda:pulley(260,3,'B',bore=40,spokes=5,hub=(76,70),key=True)),('малый',lambda:pulley(75,1,'11x10',bore=17,key=(5,2.3))),('лист 1р',lambda:pulley(140,1,'11x10',bore=40,kind='sheet',dish=8,bolts=(3,9,62))),('лист 2р',lambda:pulley(170,2,'11x10',bore=62,kind='sheet',hub=(74,30),holes=(6,14)))]
    for n,f in P: a('pulley '+n,f)
    for n,f in P[:2]+P[4:]: a(n+' разрез',f,cut=1)
    a('sheave трос',lambda:sheave(40,10,8,rope=4,hub=(16,14)),cut=1); a('sheave реборды',lambda:sheave(30,40,8,mat='nylon'))
    D=belt_fit([(0,0,180),(330,-30,130),(150,260,120)],1250,2,(0,1)); p=[pulley(d[2],2,'11x10',bore=25,hub=(46,44)) for d in D]; gz=p[0].info['gz']; b=[vbelt(D,'11x10',z=z) for z in gz]; q=b[0]+b[1]
    for x,d in zip(p,D): q=q+x.tf(Tr(d[0],d[1],0)); mesh_ok('ремень-шкив',V(b[0],I(),x,Tr(d[0],d[1],0)),1)
    print('   длина ремня',b[0].info['L']); abs(b[0].info['L']-1250)>1 and bad('belt_fit','длина не сошлась'); L.append(('привод: vbelt+belt_fit',q,dict(el=48,az=-60))); belt_path([(0,0,100),(200,0,80)])
    a('vbelt с роликом',lambda:vbelt([(0,0,180),(330,-30,110),(200,120,80,-1),(150,260,120)],'14x13')); a('vbelt зубчатый',lambda:vbelt([(0,0,150),(230,0,90)],'14x10',cog=True))
    a('oil_seal',lambda:oil_seal(45,65,10)); a('oil_seal разрез',lambda:oil_seal(45,65,10),cut=1); a('seal пыльник',lambda:oil_seal(20,40,10,dust=True),cut=1); a('seal металл',lambda:oil_seal(100,130,12,case='metal')); a('seal металл разр.',lambda:oil_seal(45,70,10,case='metal'),cut=1); a('oring ГОСТ',lambda:oring('042-045-19-2-3')); a('oring',lambda:oring(12,3)); a('garter_spring',lambda:garter_spring('25-0,3×1,8')); a('манжета 1,2-45×65-3',lambda:oil_seal('1,2-45×65-3'),T=Rx(180)); a('felt_ring',lambda:felt_ring(50,64,8),cut=1); a('cup_seal П',lambda:cup_seal(30,60,12),cut=1); a('cup_seal чашка',lambda:cup_seal(0,22,8),cut=1)
    a('piston_ring',lambda:piston_ring(110,3)); a('piston_ring oil',lambda:piston_ring(110,6,kind='oil'),pieces=2); a('piston_ring trap',lambda:piston_ring(60,3,kind='trap')); a('ring chrome',lambda:piston_ring(60,3,kind='chrome')); a('ring scraper',lambda:piston_ring(60,3,kind='scraper'),cut=1); a('snap_ring',lambda:snap_ring(80,90,2.5)); a('wire_ring',lambda:wire_ring(40,2,gap=6)); a('wire_ring цельное',lambda:wire_ring(40,2))
# ───── 6. пружины, чехлы ─────
@group(6,'пружины и чехлы')
def g6(a,L):
    a('spring ground',lambda:spring(32,4,70)); a('spring n=8',lambda:spring(48,6,110,8)); a('spring конич. LH',lambda:spring(60,5,80,D2=36,hand=-1)); a('spring closed',lambda:spring(7,.8,22,ends='closed')); a('spring plain',lambda:spring(20,2,50,ends='plain')); a('spring сжатая',lambda:spring(40,5,42,8)); a('spring разрез',lambda:spring(32,4,70),cut=1)
    a('ext loop',lambda:spring_ext(16,2,70),az=-60); a('ext half',lambda:spring_ext(20,2.5,80,hook='half'),az=-60); a('ext long',lambda:spring_ext(14,1.6,90,n=20,hook='long',hl=26,hook2='loop',a=90),az=-60); a('ext LH',lambda:spring_ext(12,1.2,60,hand=-1),az=-60); a('ext none',lambda:spring_ext(12,1.5,50,hook='none'))
    a('tor tan',lambda:spring_tor(24,2.5,5,90,40,30)); a('tor rad',lambda:spring_tor(18,2,4,180,20,ends='rad')); a('tor tan/ax',lambda:spring_tor(30,3,3,45,50,25,ends=('tan','ax'))); a('tor LH',lambda:spring_tor(24,2.5,3,120,30,30,hand=-1))
    a('belleville',lambda:belleville(50,20,3,5),cut=1); a('wave_washer',lambda:wave_washer(40,28,.8,4)); a('diaphragm',lambda:diaphragm_spring(300,80,4,28)); a('diaphragm n=12',lambda:diaphragm_spring(200,60,3,18,n=12))
    a('boot 5',lambda:boot(60,110,30,5)); a('boot D=78',lambda:boot(40,60,22,3,D=78,c1=8,c2=8)); a('boot купол',lambda:boot(44,34,18,0,t=2)); a('boot n=9',lambda:boot(30,160,n=9)); a('boot 5 разрез',lambda:boot(60,110,30,5),cut=1); a('boot купол разрез',lambda:boot(44,34,18,0,t=2),cut=1); a('boot profile',lambda:boot(20,50,profile=[(12,0),(12,8),(26,14),(26,20),(16,26),(22,34),(9,44),(9,52)]),cut=1)
# ───── 7. крыльчатки, ручки ─────
@group(7,'крыльчатки, ручки, маховички')
def g7(a,L):
    a('fan steel 6',lambda:fan(480,6,b=62,dh=130,bore=40,bolts=(6,9,90)),pieces=20); a('fan снизу',lambda:fan(480,6,b=62,dh=130,bore=40,bolts=(6,9,90)),pieces=20,T=Rx(180)); a('fan steel 4',lambda:fan(400,4,b=60,w=(110,130),bore=25,bolts=(4,9,60)),pieces=20); a('fan plastic ring',lambda:fan(420,8,kind='plastic',bore=16,ring=True)); a('fan plastic LH',lambda:fan(180,5,kind='plastic',bore=8,hand=-1))
    a('impeller',lambda:impeller(110,6,b=16,bore=17)); a('impeller cover',lambda:impeller(130,7,b=18,bore=20,cover=True,holes=(4,8,48),mat='brass')); a('cover разрез',lambda:impeller(130,7,b=18,bore=20,cover=True,mat='brass'),cut=1); a('impeller прямые',lambda:impeller(60,4,b=12,bore=8,sweep=0,mat='plastic_grey')); a('impeller ribs',lambda:impeller(110,6,b=16,bore=17,ribs=4,hand=-1),T=Rx(180))
    a('blower',lambda:blower(150,70,32,bore=8,cone=18)); a('blower double',lambda:blower(130,120,28,bore=8,double=True)); a('blower разрез',lambda:blower(150,70,32,bore=8,cone=18),cut=1)
    a('knob knurl',lambda:knob_turn(30,18,'knurl',bore=6,flat=2,mark=True)); a('knob cross',lambda:knob_turn(26,14,'cross',stud=(6,18),mat='steel')); a('knob flute',lambda:knob_turn(40,20,'flute',mark=True,skirt=(48,3))); a('knob star',lambda:knob_turn(60,26,'star',insert=(16,14,8))); a('knob star снизу',lambda:knob_turn(60,26,'star',insert=(16,14,8)),T=Rx(180)); a('knob wing',lambda:knob_turn(46,24,'wing',bore=6)); a('knob ball',lambda:knob_turn(40,42,'ball',insert=(14,14,10))); a('knob cone',lambda:knob_turn(36,30,'cone',stud=(8,20))); a('knob round',lambda:knob_turn(24,16,'round',mark=True)); a('knob разрез',lambda:knob_turn(40,42,'ball',insert=(14,14,10)),cut=1)
    a('handwheel',lambda:handwheel(160,spokes=5,bore=14,key=True,handle=(18,50))); a('handwheel waves',lambda:handwheel(80,waves=6,spokes=3,sq=8,mat='paint_red')); a('handwheel dish',lambda:handwheel(220,14,3,(46,40),bore=18,dish=40,mat='steel'))
# ───── обозначения из каталога, сообщения об ошибках, случаи, найденные случайным перебором (без картинки) ─────
if not ONLY:
    print('── обозначения, ошибки, регрессии')
    for q,w in (('1-11×10-1250',(13,10,11)),('I-11×10-1250 ГОСТ 5813-93',(13,10,11)),('Ремень 1-11х10-1400 привода вентилятора',(13,10,11)),('Б',(17,10.5,14)),('14x13',(17,13,14))):
        if rot._belt(q)!=w: bad('сечение '+q,f'{rot._belt(q)} вместо {w}')
    for q,w in (('1,2-45×65-3',(45,65,10)),('Манжета без пружины 2.2-24×46-1',(24,46,10)),('25×35-5',(25,35,5)),('1.2-60х85-1',(60,85,10))):
        i=oil_seal(q).info
        if (i['d'],i['D'],i['h'])!=w: bad('манжета '+q,f'{i} вместо {w}')
    for q,w in (('Кольцо 015-019-25-2-2 ГОСТ 9833-73',2.5),('021-024-19',1.9)):
        i=oring(q).info
        if abs(i['h']-w)>.06: bad('кольцо '+q,f'сечение {i["h"]} вместо {w}')
    if abs(belt_fit([(0,0,180),(330,-30,110),(150,260,120)],'1-11×10-1250',2,(0,1))[2][1]-170.06)>.1: bad('belt_fit','длина из обозначения не прочиталась')
    BRG['999777']=('ball',33,71,18); brg('999777').info['D']==71 or bad('BRG','своя строка из 4 чисел не принята'); del BRG['999777']
    ERR=dict(key_без_bore=lambda:gear(3,20,18,key=True),отверстия=lambda:gear(3,20,18,bore=36,holes=6),модули=lambda:mate(gear(3,20,18),gear(4,20,18)),наклон=lambda:mate(gear(3,20,18,helix=20),gear(3,20,18,helix=20)),шкив=lambda:pulley(70,1,bore=20,holes=4),кольцо=lambda:oring('кольцо'),манжета=lambda:oil_seal('манжета'),подшипник=lambda:brg('2007'),d_None=lambda:shaft([(None,20)]),ступица=lambda:pulley(68,1,'14x10',bore=27,kind='sheet',hub=(55,29)),ступень=lambda:gear(3,67,26,bore=101,top=[(77,20)]),ремень=lambda:belt_path([(0,0,100),(50,0,80),(500,0,100)]),сечение=lambda:vbelt([(0,0,100),(300,0,80)],'7x7'))
    for n,f in ERR.items():
        try: f(); bad('ошибка '+n,'ожидался ValueError с пояснением')
        except ValueError as e: str(e) or bad('ошибка '+n,'пустое сообщение')
    REG=[('вал канавка+венец',lambda:shaft([(76,49,dict(groove=(1,2,.6))),(81,39,dict(gear=(6,14)))])),('вал 5 ступеней',lambda:shaft([(75,50,dict(hex=63.75)),(62,14,dict(spline=(8,49.6,62,8.68))),(68,78),(60,13,dict(thread=True)),(64,22,dict(dog=24))])),('вал по шестерне',lambda:shaft([(20,20),(None,24,dict(gear=(2.5,14,20))),(24,10),(None,30,dict(spline=(8,20,24,5)))])),
        ('сальник 7 мм',lambda:oil_seal(91,121,7,dust=True,case='metal')),('барабан двойной с конусом',lambda:blower(131,39.7,44,bore=6,cone=13,double=True)),('винт 2-зах.',lambda:screw_rod(43,3,87,2)),('винт кругл. 2-зах.',lambda:screw_rod(14,2,116,2,'round')),('тонкая сетка',lambda:shaft([(5,38,dict(knurl='cross')),(9,48)])),('шестерня с отв. без ступицы',lambda:gear(3,40,14,bore=20,holes=6)),('пружина 60 витков',lambda:spring_ext(22,2,192,hook='none'))]
    for n,f in REG:
        p=chk(n,f); p.tris()>9000 and bad(n,f'тяжёлая: {p.tris()} тр.')
# ───── посадки: соседние детали не пересекаются, размеры точные, тела внутри детали не заходят друг в друга ─────
if not ONLY:
    import itertools, fast
    print('── посадки и размеры'); W=lambda p:union([b for b,_ in p.bodies]) if isinstance(p,Part) else p; NF=[0]
    def fit(name,A,B_,T=I(),lim=.02):
        """пересечение A (в нуле) с B_ (в матрице T) — не больше lim % меньшего тела"""
        a,b=W(A),tf(W(B_),T); r=(a^b).volume()/min(a.volume(),b.volume())*100; NF[0]+=1
        if r>lim: bad('посадка '+name,f'пересечение {r:.2f} % > {lim} %')
    for kind in('cast','sheet'):
        for sec,D,n in(('11x10',140,1),('11x10',170,2),('14x13',150,1),('8.5x8',100,1),('B',200,3)):
            p=pulley(D,n,sec,bore=30,kind=kind); [fit(f'ремень {sec} в шкиве {kind} Ø{D}',p,vbelt([(0,0,D),(400,0,D)],sec,z=z)) for z in p.info['gz']]
    for d in(10,20,30,50,80): fit(f'стопорное кольцо Ø{d}',shaft([(d,20,dict(clip=6))]),fast.circlip_ext(d),Tr(0,0,6.05),.1)
    for d in(12,20,30,45,70):
        b,h,t1,t2=key_dims(d); s_=shaft([(d,40,dict(key=(b,32)))]); g=gear(3,max(20,int(d*1.2)),30,bore=d,key=True); T=frame((d/2-t1,0,20),(1,0,0),(0,0,1)); fit(f'шпонка-вал {d}',s_,fast.key(b,h,32),T,.05); fit(f'шпонка-втулка {d}',g,fast.key(b,h,32),Tr(0,0,-5)@T); fit(f'вал-втулка {d}',g,s_,Tr(0,0,-5))
    for sp in((50,2),(34,1.5),(30,1),'10x46x54x9',(8,32,36,6)): D=2*rot._spl(sp)[4]; fit(f'шлицы {sp}',spline_hub(sp,1.4*D,30),shaft([(D,30,dict(spline=sp))]))
    for D,m in((74,2),(100,2.5),(60,1.5)): z=int(round(D/m-1.05)); fit(f'муфта Ø{D} на венце',sync_sleeve(1.45*D,30,(D,m)),gear(3.5,34,20,bore=40,top=[(D,8,dict(dog=z))]),Tr(0,0,-20))
    for n in(2,3,6): j=jaws(70,34,10,n,9,bore=20); fit(f'кулачки n={n}',j,j,Tr(0,0,29)@Rx(180)@Rz(180/n))
    for c in('7510А','207','102409','42205','27709','50308'): fit(f'кольца {c}',brg(c,only='in'),brg(c,only='out'))
    fit('сальник на валу',oil_seal(45,65,10),cyl(45,30,-10)); fit('винт в гайке',screw_rod(24,5,80),tube(40,24.1,20,10))
    INT=[brg(c) for c in('60206','180206','80200','7510А','27911','102409','42205','804704','8208','6-ИК8-45×55×16','ШС-30')]+[ball_bearing(30,62,23.8,rows=2),thrust_bearing(50,80,16,roller=True),thrust_bearing(35,60,14,cover=True),release_bearing(55,90,22),oil_seal(45,65,10,case='metal'),synchronizer(150,64,(10,46,54,9)),knob_turn(60,26,'star',insert=(16,14,8)),handwheel(160,spokes=5,handle=(18,50))]+[Part(fan(400,n,bore=30,hand=h).bodies[:2]) for n,h in((4,1),(6,-1),(8,1))]
    for p in INT:
        for (a,ma),(b,mb) in itertools.combinations(p.bodies,2):
            r=(a^b).volume()/min(a.volume(),b.volume())*100; NF[0]+=1
            if r>1: bad(f'{p.info.get("kind")} {p.info.get("d","")}',f'тела {ma} и {mb} пересекаются на {r:.1f} %')
    def size(name,p,D=None,d=None,h=None):
        v=np.vstack([mesh_vf(b)[0] for b,_ in p.bodies]); r=np.hypot(v[:,0],v[:,1]); NF[0]+=1
        # у отверстия вершины могут лежать на середине грани, поэтому допуск на d шире
        for what,x,y in(('D',2*r.max(),D),('d',2*r.min(),d),('h',np.ptp(v[:,2]),h)):
            if y and abs(x-y)>(.02 if what=='d' else .004)*y+.06: bad('размер '+name,f'{what}={x:.2f} вместо {y}')
    for n,p,*q in (('шариковый',ball_bearing(30,62,16),62,30,16),('роликовый',roller_bearing(40,90,23),90,40,23),('конический',taper_bearing(45,100,32),100,45,32),('упорный',thrust_bearing(50,80,16,roller=True),80,50,16),('выжимной',release_bearing(55,90,22),90,55,22),('шестерня',gear(3,20,18,bore=20),66,20,18),('венец',ring_gear(3,48,22,D=170),170,None,22),('муфта',sync_sleeve(110,30,(74,2)),110,None,30),('червяк',worm(3,1,36,50,bore=16),36,16,50),
        ('храповик',ratchet(70,14,10,bore=20),70,20,10),('шкив литой',pulley(180,2,bore=30),180,30,None),('шкив лист',pulley(170,2,bore=40,kind='sheet'),170,40,None),('блок',sheave(40,10,8),40,8,10),('сальник',oil_seal(45,65,10),65,45,10),('кольцо',oring(42,3),48,42,3),('войлок',felt_ring(50,64,8),64,50,8),('манжета',cup_seal(30,60,12),60,30,12),('чехол',boot(60,110,30,5,D=90),90,30,110),('пружина',spring(32,4,70),32,24,70),('тарелка',belleville(50,20,3,5),50,20,5),('поршн. кольцо',piston_ring(110,3),110,None,3),('стоп. кольцо',snap_ring(80,90,2.5),90,80,2.5),
        ('вентилятор',fan(480,6,bore=40),480,40,None),('вентилятор с кольцом',fan(420,8,kind='plastic',bore=16,ring=True),420,16,None),('крыльчатка',impeller(110,6,b=16,bore=17),110,17,None),('барабан',blower(150,70,32,bore=8),150,8,70),('ручка',knob_turn(40,20,'flute'),40,None,20),('маховичок',handwheel(160,spokes=5,bore=14),160,14,None)): size(n,p,*q)
    print(f'   проверено посадок, пар тел и размеров: {NF[0]}')
if not ONLY:
    miss=[n for n in rot.__all__ if callable(getattr(rot,n)) and n not in USED]
    if miss: bad('покрытие','не вызваны: '+', '.join(miss))
print(f'\nпостроено {TT[1]} деталей за {TT[0]:.2f} с (в среднем {TT[0]/max(1,TT[1])*1000:.0f} мс, {TT[2]//max(1,TT[1])} тр.)'); print('ОШИБКИ:' if BAD else 'всё в порядке'); print('\n'.join(' - '+b for b in BAD)); sys.exit(1 if BAD else 0)
