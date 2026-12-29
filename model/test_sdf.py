"""test_sdf.py — проверка sdf.py (запуск из папки bus; каждая часть < 60 с).
 PY test_sdf.py x — числа: объёмы, расстояния, отсечение, реальные отливки (плоскостность, расточки, время), надписи, мягкие формы
 PY test_sdf.py d — выполнить все примеры docs/sdf.md;   f [сид [сколько]] — случайные формы против Монте-Карло
 PY test_sdf.py 1 | 2 | 3 | 4 | 5 — листы prev/kit_sdf_N.png (примитивы и операции, заготовки, отливки, мягкое, надписи);   без аргументов — всё подряд
Шаблоны отливок (lever, bracket, thermostat, pump, gearbox, block) берутся прямо из справки — проверяется то, чем пользуются."""
import sys,os,re,time
for q in (sys.stdout,sys.stderr):
    if hasattr(q,'reconfigure'): q.reconfigure(encoding='utf-8',errors='replace')      # вывод в файл на Windows
HERE=os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0,HERE); os.environ['SDF_CACHE']='0'      # мерить настоящее время отливки
from registry import *
from sdf import *
import sdf as S
BAD=[]
def ck(ok,what,info=''):
    """одна проверка: печатает строку, ошибки копит"""
    ok=bool(ok); print(('  ok     ' if ok else '  ПЛОХО  ')+what+(f': {info}' if not isinstance(info,str) or info else ''));
    if not ok: BAD.append(what)
def fine(b): return b.status()==m3.Error.NoError and b.volume()>0
def recipes():
    """пространство имён с шаблонами отливок из справки"""
    G={}; exec('from registry import *\nfrom sdf import *',G)
    for c in re.findall(r'```python\n(.*?)```',open(os.path.join(HERE,'docs','sdf.md'),encoding='utf-8').read(),re.S):
        if 'def lever' in c: exec(c,G)
    return G
# ───────────── измерения ─────────────
def plane_err(m,T,D=None,win=.6):
    """привалочная плоскость z=0 рамки T (D — только в круге): (наибольшее отклонение вершин, мм; площадь, см²)"""
    V,F=mesh_vf(m.transform(inv(T)[:3,:4])); P=V.astype(float)[F]; n=np.cross(P[:,1]-P[:,0],P[:,2]-P[:,0]); A=np.linalg.norm(n,axis=1)/2; c=P.mean(1); k=(np.abs(P[:,:,2]).max(1)<win)&(n[:,2]>.98*2*A)&(A>1e-9)
    if D: k&=np.hypot(c[:,0],c[:,1])<D/2
    return (float(np.abs(P[k][:,:,2]).max()),float(A[k].sum())/100) if k.any() else (9.9,0.0)
def bore_err(m,T,D,z):
    """расточка Ø D на глубине z рамки T: (смещение оси; отклонение вершин от радиуса; Ø по площади) или None, если круга там нет"""
    for p in m.transform(inv(T)[:3,:4]).slice(-float(z)).to_polygons():
        p=np.asarray(p,float); x,y=p.T; r=np.hypot(x,y); a=.5*np.sum(x*np.roll(y,-1)-np.roll(x,-1)*y)
        if a<0 and abs(np.median(r)-D/2)<.05*D and r.min()>.4*D: return math.hypot((x.max()+x.min())/2,(y.max()+y.min())/2),float(np.abs(r-D/2).max()),2*math.sqrt(-a/pi)
def fidelity(s,**kw):
    """отливка без мехобработки против поля: отклонение поверхности (медиана, 90 %, 99 % площади), мм"""
    q=SDF(s.n,s.st,[],s.at,s.w); m,i=q.cast(info=True,**kw); V,F=mesh_vf(m); P=V.astype(float)[F]; A=np.linalg.norm(np.cross(P[:,1]-P[:,0],P[:,2]-P[:,0]),axis=1); k=np.random.default_rng(1).choice(len(F),4000,p=A/A.sum()); w=np.random.default_rng(2).dirichlet((1,1,1),4000); S._H=i['res']; d=np.sort(np.abs(q((P[k]*w[:,:,None]).sum(1)))); S._H=0.0; return d[2000],d[3600],d[3960]
# ───────────── числа ─────────────
def nums():
    t0=time.time(); print('— объёмы примитивов против формул'); V=lambda R,h:pi*R*R*h; rb=lambda x,y,z,r:(x-2*r)*(y-2*r)*(z-2*r)+2*r*((x-2*r)*(y-2*r)+(y-2*r)*(z-2*r)+(z-2*r)*(x-2*r))+pi*r*r*(x+y+z-6*r)+4/3*pi*r**3
    L=[('sbox r=0',sbox(100,60,40),240000),('sbox r=8',sbox(100,60,40,8),rb(100,60,40,8)),('sbox повёрнут',sbox(100,60,40).tf(Rx(20)@Rz(31)),240000),('scyl',scyl(60,50),V(30,50)),('scone',scone(80,40,50),pi*50/3*(1600+800+400)),('ssphere',ssphere(60),4/3*pi*27000),('sellip',sellip(100,60,40),4/3*pi*50*30*20),
        ('storus',storus(80,20),2*pi*pi*40*100),('scapsule',scapsule((0,0,0),(60,30,20),24),V(12,70)+4/3*pi*12**3),('sprism',sprism((80,60),40),192000),('sprism уклон 5°',sprism((80,60),40,draft=5),None),('srev кольцо',srev([(20,0),(40,0),(40,30),(20,30)]),V(40,30)-V(20,30)),('stube',stube([(0,0,0),(90,0,0)],30),V(15,90)),('ssweep',ssweep([(0,0,0),(0,0,80)],(40,20,0)),64000),('sloft',sloft([(0,60),(50,60)]),V(30,50)),('оболочка',sbox(100,60,40).shell(5),240000-90*50*30)]
    for n,s,v in L:
        m=s.cast(); lo,hi=bbox(m); a,b=s.bbox()
        if v is None: t=40*math.tan(math.radians(5)); v=40/3*(4800+(80-2*t)*(60-2*t)+math.sqrt(4800*(80-2*t)*(60-2*t)))
        ck(fine(m) and abs(m.volume()/v-1)<.006 and (lo>a-.1).all() and (hi<b+.1).all(),n,f'{m.volume():.0f} из {v:.0f} ({100*(m.volume()/v-1):+.2f} %), {m.num_tri()} треуг.')
    print('— поле не завышает расстояние (наклон ≈ 1) и быстрый расчёт блоками равен полному'); g=np.random.default_rng(7); G=recipes()
    for n,s in [('галтели',sunion(sbox(100,60,20,3),scyl(40,50,r=2),rib((-45,0,20),(45,0,20),25,6),k=8)),('вычитание',sdiff(sbox(80,80,40,5),scyl(40,50,-5),k=4)),('sloft',sloft([(0,(120,80,10)),(40,(60,60,30)),(100,70)],r=4)),('sloft крутой',sloft([(0,(200,40,5)),(20,60),(40,(40,200,5))])),('sellip плоский',sellip(100,60,20)),('ssweep',ssweep([(0,0,0),(60,0,20),(120,0,0)],[(50,16),24,(60,14,3)],up=(0,1,0))),('звезда',sprism([(40*math.cos(a)*(1 if i%2 else .5),40*math.sin(a)*(1 if i%2 else .5)) for i,a in enumerate(np.arange(10)*pi/5)],30,0,3,0,draft=3)),('улитка',volute(90,50,60,D_back=94)),('картер КПП',G['gearbox']()),('насос',G['pump']())]:
        lo,hi=s.bbox(); e=.15*(hi-lo).max(); P=lo-e+(hi-lo+2*e)*g.random((20000,3)); h=.05; k=np.sqrt(sum(((s(P+np.eye(3)[i]*h)-s(P-np.eye(3)[i]*h))/2/h)**2 for i in range(3))); r=s._root(); st=float((hi-lo).max()/80); q=S._Field(r,lo-1.6*st,st,tuple(int(v) for v in np.ceil((hi-lo)/st)+4)); D=q.grid(); J=np.stack([g.integers(0,v,20000) for v in D.shape],1); v=s(q.lo+st*J); d=D[tuple(J.T)]; near=np.abs(v)<2.2*st
        ck((np.percentile(k,99.9)<1.25 or n[:6]=='sellip') and np.abs(v-d)[near].max()<.002*st and not (((v<0)!=(d<0))&(np.abs(v)>1e-3)).any(),n,f'наклон 99,9 % {np.percentile(k,99.9):.3f}, наиб. {k.max():.2f}; расхождение блоков {np.abs(v-d)[near].max():.5f} мм')
    print('— операции'); b=sbox(100,70,50,10).hollow(5,'-z'); m=b.cast(); c=m.slice(20.); ck(fine(m) and abs(c.area()-(100*70-90*60-(4-pi)*(100-25)))<60 and m.slice(47.).area()>5500,'hollow: стенка 5, дно открыто',f'сечение {c.area():.0f} мм²')
    s=sunion(b.bake(),scyl(20,45,3),k=3); ck(abs(s.cast().slice(20.).area()-c.area()-pi*100)<15,'bake: стойка внутри полости осталась'); s=sunion(b,scyl(20,45,3),k=3); ck(abs(s.cast().slice(20.).area()-c.area())<15,'без bake полость вырезает и её')
    s=sunion(sbox(80,60,20,3,at=(0,0,0)),boss(8,20,10,name='датчик').mv(20,0,20),sflange([(20,0),(-20,0)],10,9,name='вход').tf(frame((-40,0,10),(-1,0,0))),k=3).drill([(0,-20,20),(0,20,20)],6,10,name='штифты').tf(Tr(5,6,7)@Rz(90)); ck({k:len(v) for k,v in s.at.items()}=={'датчик':1,'вход':2,'port':1,'штифты':2} and np.allclose(s.at['датчик'][0][:3,3],(5,26,37)),'рамки .at едут с полем',{k:len(v) for k,v in s.at.items()}); ck(fine(s.cast()),'и отливаются')
    a,b_=[sbox(60,60,30).tapped([(x,y,30) for x in(-20,20) for y in(-20,20)][:n],8,1.25,14).cast().num_tri() for n in(4,4)][0],sbox(90,60,30).tapped([(x,y,30) for x in(-30,-10,10,30) for y in(-20,20)],8,1.25,14).cast().num_tri(); ck(a>3000 and b_<1500,'резьба до 6 отверстий настоящая, дальше гладкая',f'4 отв. {a}, 8 отв. {b_} треуг.')
    m=sunion(sbox(60,40,10),sbox(10,40,60),k=6).cast(); lo,hi=bbox(m); ck(abs(lo-(-30,-20,0)).max()<.06 and abs(hi-(30,20,60)).max()<.06,'совпадающие грани с галтелью не вспухают',np.round(np.r_[lo,hi],2)); ck(sbox(100,100,60).cast(res=3,tris=300).num_tri()<=300,'tris= соблюдается'); w=(sbox(100,100,60)-ssphere(24,(0,0,30))).cast(res=2); ck(abs(w.volume()/6e5-1)<1e-3,'закрытая пустота < 2 % заливается'); w=(sbox(100,100,60)-sbox(70,70,40,at=(0,0,10))).drill((40,40,60),8,9).face(59).cast(res=2); ck(abs(w.volume()/(1e4*59-196000-pi*16*8)-1)<.002,'большая закрытая полость переживает сверление и фрезеровку',f'{w.volume()/1000:.1f} см³')
    for fn,ex in((lambda:sunion(sbox(9,9,9),5),TypeError),(lambda:sunion(sbox(9,9,9),cyl(3,3)),TypeError),(lambda:splane(0).cast(),ValueError),(lambda:knob('куб'),ValueError)):
        try: fn(); ck(False,'понятная ошибка',ex.__name__)
        except ex as e: ck(True,'понятная ошибка',str(e)[:90])
    print('— фланцы и прокладки'); R4=[(30,24),(-30,24),(-30,-24),(30,-24)]
    for n,q,gen in(('flange',flange(R4,10,9,20,bore=44),5),('flange вогнутый',flange(ring_at(6,110),8,9,22,bore=70,body=96,hull=False),7),('gasket',gasket(R4,9,20,bore=45,t=1).bodies[0][0],5),('gasket band',gasket([(0,0),(80,0),(120,40),(120,90),(0,90)],9,22,band=12).bodies[0][0],6),('bevel',bevel(circ2(60)-circ2(30),14,c=2,cb=1),1)): ck(fine(q) and q.genus()==gen and len(q.decompose())==1,n,f'сквозных отверстий {q.genus()}, {q.num_tri()} треуг.')
    print('— реальные отливки: габарит, шаг, время, треугольники, плоскости, расточки, верность полю'); X=G['Xf']; W=frame((-138,128,-52),(0,1,0),(1,0,0)); cx=lambda p:[(1.5-i)*p for i in range(4)]
    B=lambda p:dict(P=[(Tr(0,0,363),),(Tr(0,0,-70)@Rx(180),),(X(-1.5*p-100,s=-1),),(X(1.5*p+95),)],H=[(Tr(x,0,363),132,12) for x in cx(p)]+[(Tr(x,0,363),138,4) for x in cx(p)]+[(Tr(x,0,170),126,20) for x in cx(p)]+[(X(1.5*p+95),80,8),(X(1.5*p+95,-122,150),56,3*p)],N=20000)
    J={'lever':dict(P=[(Tr(0,0,20),),(Tr(0,0,-20)@Rx(180),)],H=[(I(),28,10),(Tr(150,20,0),16,5)],N=3000),'bracket':dict(P=[(Rx(180),),(X(-60,s=-1),),(Tr(25,0,27),50)],H=[(Tr(25,0,27),25,20)]+[(Tr(48,y,12),11,8) for y in(-32,32)],N=3000),'thermostat':dict(P=[(I(),),(X(43),)],H=[(I(),66,3),(X(43,0,-48),54,5)]+[(X(43,y,z),9,5) for y in(-33,33) for z in(-11,-84)],N=12000),
        'pump':dict(P=[(I(),),(Tr(0,0,-148)@Rx(180),),(X(92,-20,-26),)],H=[(Tr(0,0,-148)@Rx(180),52,40)],N=8000),'gearbox':dict(P=[(Tr(0,0,150),),(X(0),),(X(-340,s=-1),),(W,215)],H=[(X(0),110,5),(X(0,0,-126),80,5),(X(-340,s=-1),120,8),(X(-340,0,-126,-1),90,8)]+[(X(0,y,z),17,8) for y in(-128,128) for z in(-85,112)],N=12000),'block':B(140),'block 735':B(180)}
    for n,j in J.items():
        s=G['block'](180) if n=='block 735' else G[n](); t=time.time(); m,i=s.cast(info=True); t=time.time()-t; lo,hi=bbox(m); p=[plane_err(m,*q) for q in j['P']]; h=[bore_err(m,*q) for q in j['H']]; f=fidelity(s) if n[:5]!='block' else (0,0,0)
        ck(fine(m) and len(m.decompose())==1 and t<10 and m.num_tri()<=j['N'] and max(q[0] for q in p)<.002 and all(q is not None and q[0]<.005 and q[1]<.02+.13*(1+D/320) for q,(_,D,_) in zip(h,j['H'])) and f[1]<.1*i['res'],n,
            f"{(hi-lo).max():.0f} мм, шаг {i['res']:.1f}, {t:.1f} с, {m.num_tri()} треуг., 1 кусок; плоскостей {len(p)}: ≤ {max(q[0] for q in p):.4f} мм; расточек {len(h)}: ось ≤ {max(q[0] if q else 9 for q in h):.4f}, радиус ≤ {max(q[1] if q else 9 for q in h):.3f} мм; "+(f'поверхность 50/90/99 %: {f[0]:.3f}/{f[1]:.3f}/{f[2]:.3f} мм' if f[2] else ''))
    print('— кэш готовых отливок'); os.environ['SDF_CACHE']='1'; mk=lambda r=5,d=9:sunion(sbox(80,60,20,3),boss(d,22,15).mv(0,0,20),k=r).face(35); C0=S.CACHE; S.CACHE=os.path.join(HERE,'tmp','sdf','cache_test'); t=time.time(); a=mk().cast(res=1.2); t1=time.time()-t; t=time.time(); b=mk().cast(res=1.2); t2=time.time()-t
    ck(all(np.array_equal(p,q) for p,q in zip(mesh_vf(a),mesh_vf(b))) and t2<.5*t1,'повторная отливка берётся с диска, сетка та же',f'{t1*1000:.0f} → {t2*1000:.0f} мс'); K=[S.field_key(x,1.2) for x in(mk(),mk(5.01),mk(5,9.1),mk().face(34.9),mk().mv(0,0,.01))]; ck(len(set(K))==5 and K[0]==S.field_key(mk(),1.2)!=S.field_key(mk(),1.3),'любое изменение размера меняет ключ')
    import shutil; shutil.rmtree(S.CACHE,ignore_errors=True); S.CACHE=C0; os.environ['SDF_CACHE']='0'
    print('— надписи (число букв-тел, отверстий в буквах)')
    for s,nb,gen in(('ПАЗ',3,1),('МАСЛО',5,2),('Д-245',5,2),('12V 190Ah',8,3),('ЙЁ№ф',9,3)): q=text3d(s,20,4); d=q.decompose(); lo,hi=bbox(q); ck(fine(q) and len(d)==nb and sum(b.genus() for b in d)==gen and abs(hi[2]-4)<1e-3,f'«{s}»',f'тел {len(d)}, отверстий {sum(b.genus() for b in d)}, высота строки {hi[1]-lo[1]:.1f} мм, {q.num_tri()} треуг.')
    b=box(120,60,40); a=text2('МАСЛО',16).area(); u=emboss(b,'МАСЛО',Tr(0,0,40),16,1.2); v=emboss(b,'МАСЛО',Tr(0,0,40),16,1.5,inside=True); ck(abs(u.volume()-b.volume()-a*1.2)<.01*a and abs(b.volume()-v.volume()-a*1.5)<.01*a and abs(bbox(u)[1][2]-41.2)<1e-3,'emboss: рельеф 1,2 и врезка 1,5 точно по площади букв'); d=cyl(80,60); T=frame((0,-40,30),(0,-1,0),(1,0,0)); u=emboss(d,'12V 190Ah',T,14,1,wrap=80); ck(fine(u) and len(u.decompose())==1 and abs(np.hypot(*mesh_vf(u)[0].T[:2]).max()-41)<.1,'emboss по цилиндру: рельеф 1 мм над Ø80')
    print('— мягкие формы'); t=time.time()
    for n,q,z in(('cushion валики',cushion(450,400,90,rolls=9),(450,400,97)),('cushion водителя',cushion(500,480,120,r=90,re=36,panel=(300,330,0,10),rolls=8,dir='x',bolster=(85,35),piping=7,seam=True,mat='fabric'),(509,480,155)),('обивка',cushion(450,400,90,rolls=9,only='cover'),(450,400,97)),('набивка',cushion(450,400,90,rolls=9,only='foam'),(442,393,93)),('foam',foam(400,350,60,20,12,holes=50),(400,350,60)),('steering_wheel',steering_wheel(480,27,3),(507,507,90))): lo,hi=q.bbox(); ck(all(fine(b) for b,_ in q.bodies) and np.abs(hi-lo-z).max()<3 and q.tris()<9000,n,f'{np.round(hi-lo).astype(int)}, {q.tris()} треуг.')
    for q in[knob(k,40) for k in('ball','pear','mushroom','cyl','star','tee')]+[grip(110,30,16,k) for k in('ribs','finger','smooth','bike')]+[dial(100,0,120,20,4,unit='км/ч',value=47),scale_line(),nameplate(),emblem(70),emblem(100,'oval'),emblem(90,'word'),cord([(0,0,0),(90,0,0),(90,60,0)],6,r=20,flap=9),stitches([(0,0,0),(90,0,0)])]:
        if not all(fine(b) for b,_ in q.bodies): ck(False,'рукоятки, приборы, таблички')
    ck(True,'рукоятки, приборы, таблички построены',f'{time.time()-t:.1f} с на все мягкие формы'); print(f'числа: {"всё в порядке" if not BAD else "ОШИБОК "+str(len(BAD))}, {time.time()-t0:.0f} с')
# ───────────── примеры справки ─────────────
def bodies(v):
    if isinstance(v,(list,tuple)): return [b for x in v for b in bodies(x)]
    if isinstance(v,dict): return [b for x in v.values() for b in bodies(x)]
    if isinstance(v,SDF): return [v.cast()]
    if isinstance(v,Part): return [b for b,_ in v.bodies]
    return [v] if isinstance(v,Manifold) else []
def docs():
    """каждую строку примеров выполнить, всё созданное отлить и проверить"""
    G={}; exec('from registry import *\nfrom sdf import *',G); t0=time.time(); src=open(os.path.join(HERE,'docs','sdf.md'),encoding='utf-8').read(); print('— примеры справки, строк в файле',src.count('\n'))
    for i,c in enumerate(re.findall(r'```python\n(.*?)```',src,re.S)):
        for ln in [c] if 'def lever' in c else c.strip().split('\n'):
            old=dict(G); t=time.time()
            try: exec(ln,G); N={k:bodies(v) for k,v in G.items() if (k not in old or old[k] is not v) and not k.startswith('__')}; ok=all(fine(b) for L in N.values() for b in L); inf=' '.join(f'{k}:{"+".join(str(b.num_tri()) for b in L)}' for k,L in N.items() if L)[:150]
            except Exception as e: ok=False; inf=repr(e)[:200]
            ck(ok,f'блок {i+1} «{ln.strip()[:38]}…»',f'{time.time()-t:.1f} с {inf}')
    print(f'примеры: {time.time()-t0:.0f} с')
# ───────────── случайные формы ─────────────
def fuzz(seed=0,N=40,limit=50):
    """случайные сочетания примитивов, галтелей, полостей, отверстий: замкнутость, габарит, объём против Монте-Карло по полю"""
    T0=time.time(); tm=[]; n=0; rough=0; print('— случайные формы с сида',seed)
    import io,contextlib
    for sd in range(seed,seed+N):
        if time.time()-T0>limit: break
        g=np.random.default_rng(sd); u=lambda a,b:float(g.uniform(a,b)); rT=lambda:Tr(u(-40,40),u(-40,40),u(-25,25))@Rot(g.normal(size=3),u(0,360))
        def prim():
            return [lambda:sbox(u(10,90),u(10,90),u(8,60),u(0,6)),lambda:scyl(u(8,70),u(8,80),0,u(0,4)),lambda:scone(u(10,70),u(5,50),u(10,60),0,u(0,3)),lambda:scapsule((0,0,0),(u(10,60),u(-30,30),u(-30,30)),u(8,30),u(8,30)),lambda:storus(u(30,80),u(6,20)),lambda:sprism([(u(15,45)*math.cos(a),u(15,45)*math.sin(a)) for a in np.arange(7)*2*pi/7],u(8,40),0,u(0,3),0,u(-3,3)),
                lambda:stube([(0,0,0),(u(20,60),0,0),(u(20,60),u(20,60),u(-20,20))],[u(8,25),u(8,25)],r=u(8,20)),lambda:ssweep([(0,0,0),(u(30,60),0,0),(u(30,60),u(30,60),u(-20,20))],[(u(10,40),u(8,20),2),(u(10,40),u(8,20))],r=u(10,20)),lambda:sloft([(0,(u(20,70),u(20,70),5)),(u(15,30),u(20,60)),(u(35,60),(u(20,60),u(20,60)))],1)][int(g.integers(0,9))]()
        s=prim().tf(rT())
        for _ in range(int(g.integers(1,6))): q=prim().tf(rT()); o=int(g.integers(0,5)); k=u(0,8)*(g.random()<.7); s=sunion(s,q,k=k) if o<3 else sdiff(s,q,k=k*.5) if o==3 else sunion(s,q.shell(u(3,6)),k=k)
        if g.random()<.4: s=s.hollow(u(3,6),['','-z','+x','-y+z'][int(g.integers(0,4))])
        if g.random()<.4: s=s.core(scyl(u(5,20),300,-150).tf(rT()))
        if g.random()<.3: s=s.drill([rT()],u(4,10),u(5,30))
        if g.random()<.3: s=s.face(rT()@Tr(0,0,u(15,40)))
        lo,hi=s.bbox(); L=float((hi-lo).max()); rs=L/float(g.choice([40,70,100])); rs=min(rs,.6*(s.w or 99)); t=time.time()
        try:
            with contextlib.redirect_stdout(io.StringIO()): m=s.cast(res=rs)
        except ValueError as e: continue            # всё вырезано
        tm.append(time.time()-t); n+=1; P=lo+(hi-lo)*g.random((60000,3)); v=float((s(P)<0).mean()*np.prod(hi-lo)); a,b=bbox(m); ok=fine(m) and (a>lo-.6*rs).all() and (b<hi+.6*rs).all()
        if not s.cuts: ok=ok and abs(v-m.volume())<.03*v+.07*rs*m.surface_area()
        if not ok: ck(False,f'сид {sd}',f'объём {m.volume():.0f}, Монте-Карло {v:.0f}, шаг {rs:.1f}')
    ck(n>0,f'случайных форм {n}',f'время отливки в среднем {np.mean(tm):.2f}, наибольшее {max(tm):.2f} с')
# ───────────── листы ─────────────
_sc=None
def cell(p,label='',az=35,el=26,W=460,H=360,zoom=1.0,at=None,cut=None,mat='cast_iron'):
    """картинка одной детали через gl.Scene"""
    global _sc
    from gl import Scene
    from PIL import ImageDraw,ImageFont
    if _sc is None: _sc=Scene((1,1,1))
    for v,_ in _sc.cache.values():
        if v is not None: v.release()
    for it in _sc.items: it[0].release()
    _sc.items=[]; _sc.cache={}; p=as_part(p.cast() if isinstance(p,SDF) else p,mat)
    for i,(b,m) in enumerate(p.bodies): V,F=mesh_vf(b); _sc.add(i,V,F,m,np.array([np.eye(4)]),[i+1])
    a,e=np.radians([az,el]); v=np.array([math.cos(e)*math.cos(a),math.cos(e)*math.sin(a),math.sin(e)]); R=unit(np.cross([0,0,1],v)); U=np.cross(v,R); P=np.vstack([mesh_vf(b)[0] for b,_ in p.bodies]).astype(float); q=P@np.stack([R,U],1); lo,hi=q.min(0),q.max(0); c=P.mean(0); c=c+R*((lo[0]+hi[0])/2-c@R)+U*((lo[1]+hi[1])/2-c@U) if at is None else np.asarray(at,float)
    half=max((hi[1]-lo[1])/2,(hi[0]-lo[0])/2*H/W)*1.1/zoom; im,_=_sc.render(c,R,U,v,half,np.linalg.norm(np.ptp(P,0))*1.5+20,W,H-22,cut=cut); from PIL import Image; o=Image.new('RGB',(W,H),(255,255,255)); o.paste(im,(0,22)); ImageDraw.Draw(o).text((6,3),f'{label}  {p.tris()} тр.',fill=(0,0,0),font=ImageFont.truetype('C:/Windows/Fonts/arial.ttf',14)); return o
def sheet(n,C,cols):
    from PIL import Image
    w,h=C[0].size; S_=Image.new('RGB',(w*cols,h*((len(C)+cols-1)//cols)),(255,255,255))
    for i,c in enumerate(C): S_.paste(c,((i%cols)*w,(i//cols)*h))
    f=os.path.join(HERE,'prev',f'kit_sdf_{n}.png'); os.makedirs(os.path.dirname(f),exist_ok=True); S_.save(f); print(f,S_.size)
def sheet1():
    W=dict(W=330,H=270); star=[(math.cos(a)*(40 if i%2 else 20),math.sin(a)*(40 if i%2 else 20)) for i,a in enumerate(np.linspace(0,2*pi,10,endpoint=False))]; b=sbox(100,60,50,10)
    L=[('sbox r=8',sbox(100,60,40,8)),('scyl r=3',scyl(60,50,r=3)),('scone',scone(80,40,50,r=2)),('scapsule',scapsule((0,0,0),(80,20,40),40,20)),('sellip',sellip(100,60,40)),('storus',storus(80,20)),('sprism r',sprism(star,30,r=3,rb=0)),('sprism draft',sprism((80,60,10),40,r=2,draft=8)),('srev',srev([(0,0),(40,0),(40,10),(15,20),(15,60),(0,60)],3)),('stube',stube([(0,0,0),(60,0,0),(60,60,0),(60,60,60)],[30,20],r=30)),('stube D(t)',stube([(0,0,0),(50,20,10),(80,80,30),(20,100,80)],lambda u:14+16*u*(1-u)*4,flat=False)),('ssweep',ssweep([(0,0,0),(60,0,20),(120,0,0)],[(50,16),24,(60,14,3)],up=(0,1,0),r=60)),
       ('sloft',sloft([(0,(120,80,10)),(40,(60,60,30)),(100,70)],r=4)),('sloft smooth=False',sloft([(0,(120,80,10)),(40,(60,60,30)),(100,70)],smooth=False)),('sunion k=10',sunion(sbox(100,60,30,4),scyl(40,70,r=2),k=10)),('sdiff k=5',sdiff(sbox(100,60,30,4),scyl(40,80,-10),k=5)),('sinter',sinter(sbox(60,60,60),ssphere(74,(0,0,30)),k=3)),('shell − половина',b.shell(4)-sbox(200,200,60,at=(0,0,30))),('hollow -z',b.hollow(4,'-z').tf(Rx(150))),('bake + ребро',sunion(sbox(120,80,60,8).hollow(6,'+z').bake(),rib((-50,0,6),(50,0,6),30,5),k=3)),('ring + drill',sunion(scyl(40,20),scyl(16,30).mv(30).ring(6),k=6).drill(ring_at(6,60,z=30),8)),('mirror both',sunion(sbox(40,40,20,3),scapsule((0,0,10),(60,30,40),20).mirror('x',True),k=8)),('offset 6',sprism(star,20).offset(6)),('sfunc & splane',sfunc(lambda x,y,z:np.sqrt(x*x+y*y)-20-2*np.cos(z/3),(-22,-22,0),(22,22,60))&splane(58))]
    sheet(1,[cell(s,n,**W) for n,s in L],6)
def sheet2():
    W=dict(W=400,H=320); R4=[(30,24),(-30,24),(-30,-24),(30,-24)]; pl=sbox(120,60,10,2); F1=dict(points=[(26,26),(-26,-26)],t=10,d=9,D_boss=22,body=(48,48,20)); F2=dict(points=[(38,38),(-38,38),(-38,-38),(38,-38)],t=12,d=11,D_boss=26,hull=True)
    k4=collector([(-190,0,0),(190,0,0)],46,[(frame((x,70,-20),(0,1,0),(1,0,0)),34,F1) for x in(-165,-55,55,165)]+[(frame((20,-10,-90),(0,0,-1),(1,0,0)),46,F2)],t=5).cast(); r=runner([(0,0,0),(0,0,60),(80,0,90)],40,(46,34),t=5,r=40); r2=sunion(r,sflange([(36,0),(-36,0)],10,9,22,body=54).tf(r.at['in'][0]),sflange(R4,10,9,20,body=(58,46,20)).tf(r.at['out'][0]),k=4)
    h1=housing([(0,(280,180,40)),(60,(270,170,45)),(110,(200,120,50))],t=6,flange=(18,10),n=14,d=9).cast(); h2=housing([(0,220),(80,190),(150,(150,150,40))],t=7,open='-z+z',flange=(16,12),n=8,d=11); v1=volute(90,50,60,t=5,D_back=94,bolts=(8,112,8)).cast(); v2=volute(150,60,t=6,D_back=156,bolts=(6,182,8,1.25),ccw=False,a0=40,L_out=90)
    L=[('flange ромб, body',flange([(38,0),(-38,0)],8,11,24,bore=36,body=56)),('flange',flange(R4,10,9,20,bore=44)),('flange hull=False',flange(ring_at(6,110),8,9,22,bore=70,body=96,hull=False)),('gasket band',gasket([(0,0),(80,0),(120,40),(120,90),(60,120),(0,90)],9,22,band=10,t=1)),('bevel round_',bevel(circ2(60)-circ2(30),14,c=3,cb=3,round_=True,n=4)),('boss, boss P=1.5',sunion(pl,boss(9,22,18).mv(-30,0,10),boss(10,24,20,P=1.5).mv(30,0,10),k=4)),('rib h1',sunion(pl,rib((-50,0,10),(50,0,10),30,6,h1=10),k=4)),('sgusset, R=50',sunion(sbox(80,90,10,2,at=(40,0,-10)),sbox(10,90,70,2,at=(-5,0,-10)),sgusset(50,40,8).mv(0,-25),sgusset(50,40,8,R=50).mv(0,25),k=4)),
       ('runner',r),('runner + sflange',r2,-50,20),('collector',k4,60,30),('collector снизу',k4,-50,-25),('housing',h1),('housing снизу',h1,35,-35),('housing -z+z',h2),('volute',v1),('volute сзади',v1,60,-40),('volute ccw=False',v2)]
    sheet(2,[cell(q[1],q[0],*q[2:],**W) for q in L],6)
def sheet3():
    G=recipes(); W=dict(W=560,H=440); C=[]
    for n,ru,V in(('lever','рычаг',((-60,35),)),('bracket','кронштейн',((35,26),(205,-22))),('thermostat','корпус термостата 245-1306030',((-35,30),(40,30))),('pump','корпус водяного насоса 245-1307025',((-35,30),(40,-28))),('gearbox','картер КПП 130-1701015',((40,28),(150,25),(40,-32))),('block','блок цилиндров 240-1002015',((40,28),(-140,28),(40,-40)))):
        t=time.time(); m=G[n]().cast(); t=time.time()-t; C+=[cell(m,f'{n}() {ru}, {t:.1f} с',*v,**W) for v in V]
        if n in('gearbox','block'): C.append(cell(m,f'{n}() разрез y=0',-60 if n=='block' else -50,22,cut=(0,-1,0,0),**W))
    sheet(3,C,4)
def sheet4():
    W=dict(W=460,H=350); L=[('cushion rolls=9',cushion(450,400,90,rolls=9),60),('спинка rolls=12 bend',cushion(430,560,70,rolls=12,bend=(18,0),r=70,re=26),60,40),('водителя: panel, bolster, piping, seam',cushion(500,480,120,r=90,re=36,panel=(300,330,0,10),rolls=8,dir='x',bolster=(85,35),piping=7,seam=True,mat='fabric',pipe_mat='vinyl'),60,35),('quilt + piping',cushion(600,420,80,quilt=85,piping=7,mat='fabric2',pipe_mat='vinyl'),60),('panel + seam',cushion(450,420,90,panel=(260,300),groove=7,seam=True,mat='fabric'),60),
        ("only='cover' снизу",cushion(450,400,90,rolls=9,only='cover'),60,-30),("only='foam'",cushion(450,400,90,rolls=9,only='foam'),60),('foam снизу',foam(400,350,60,20,12,holes=50),60,-30),('cord + stitches',cord([(0,0,0),(200,0,0),(200,150,0)],8,r=40,flap=12)+stitches([(0,30,0),(150,30,0),(150,150,0)]),60),('steering_wheel 3',steering_wheel(480,27,3,emblem_=True),-75,50),('waves=36, снизу',steering_wheel(waves=36),-70,-25),('руль ПАЗ: spokes=2, pad',steering_wheel(480,30,2,pad=(150,104,132),well=(66,24),tilt=3,dish=75),-75,50)]
    L+=[(f'knob {k}',knob(k,40,insert=14 if k=='ball' else None),40,15) for k in('ball','pear','mushroom','cyl','star','tee')]+[(f'grip {k}',grip(kind=k),40,15) for k in('ribs','finger','smooth','bike')]
    sheet(4,[cell(q[1],q[0],*q[2:],**W) for q in L],5)
def sheet5():
    W=dict(W=460,H=300); A=(-80,65); b=sbox(120,60,40,8).cast(); e=sellip(140,100,50).cast(); d=cyl(80,60); T=frame((0,-40,30),(0,-1,0),(1,0,0)); al=lambda m:Part(m,'alu_cast')
    L=[(f'«{s}»',al(text3d(s,20,4)),*A) for s in('ПАЗ','МАСЛО','Д-245','12V 190Ah')]+[('фаска c=.8',al(text3d('ПАЗ-32053-07',20,4,c=.8)),*A),('шрифты',al(union([text3d('ABЯбф8&№ '+f,8,2,f,align='lc').translate((0,-i*13,0)) for i,f in enumerate(('bold','arial','narrow','black','italic','impact','din','mono','serif'))])),-90,80),('arc=±90',al(text3d('МИНСКИЙ МОТОРНЫЙ ЗАВОД',7,2,arc=90)+text3d('Д-245.9Е2',7,2,arc=-90)+cyl(110,1.5,-1.5)),-90,70),('строки',al(text3d('ДВИГАТЕЛЬ\nД-245.9Е2\n№ 123456',8,1.5)+box(90,50,2,(0,0,-1),'ccc')),-85,65)]
    L+=[('emboss рельеф',al(emboss(b,'МАСЛО',Tr(0,0,40),16,1.2)),-60,45),('врезка сбоку',al(emboss(b,'Д-245',frame((0,-30,20),(0,-1,0),(1,0,0)),16,1.5,inside=True)),-60,25),('на выпуклом',al(emboss(e,'ПАЗ',Tr(0,0,25),24,1.5)),-70,45),('врезка + краска',emboss(al(b),'ПАЗ',Tr(0,0,40),24,1,inside=True,mat='paint_red'),-70,45),('wrap рельеф',al(emboss(d,'12V 190Ah',T,14,1,wrap=80)),-80,20),('wrap краска',emboss(Part(d,'paint_red'),'ОГНЕОПАСНО',T,10,.2,wrap=80,mat='paint_yellow'),-80,20),('emblem ring',emblem(70),-90,65),('emblem oval',emblem(100,'oval'),-90,65),('emblem word',emblem(150,'word',t=8),-90,65),
        ('dial спидометр',dial(100,0,120,20,4,unit='км/ч',value=47),-90,80),('dial тахометр',dial(100,0,30,5,5,unit='×100 об/мин',value=8,zones=[(15,24,'lens_green'),(26,30,'lens_red')]),-90,80),('dial манометр',dial(60,0,10,2,4,unit='кгс/см²',value=6.5,zones=[(0,4.5,'lens_red')]),-90,80),('dial сектор, outline',dial(50,40,120,40,2,150,30,unit='°C',value=85,outline=rect2(46,46,4)),-90,80),('dial unit + title',dial(60,0,6,2,2,unit='кгс/см²',title='МАСЛО',value=3),-90,80),('scale_line',scale_line(80,0,8,1,10,h=3,plate=(92,16,1),unit='см'),-90,60),
        ('nameplate',nameplate(100,60,[('ПАВЛОВСКИЙ АВТОБУСНЫЙ ЗАВОД',4.2),'ПАЗ-32053-07',('№ X1M3205PK80001234',4.5,'mono'),('ДВИГАТЕЛЬ Д-245.7   2008 г.',3.6,'arial')]),-90,65),('nameplate',nameplate(200,60,['ЗАПАСНЫЙ ВЫХОД'],mat='plastic_white',ink='label_red',holes=4),-90,65)]
    sheet(5,[cell(q[1],q[0],*q[2:],**W) for q in L],5)
if __name__=='__main__':
    a=sys.argv[1:] or ['x','d','f','1','2','3','4','5']; t0=time.time()
    if 'x' in a: nums()
    if 'd' in a: docs()
    if a[0]=='f': fuzz(*[int(v) for v in a[1:3]])
    elif 'f' in a: fuzz(0,25)
    for k,fn in(('1',sheet1),('2',sheet2),('3',sheet3),('4',sheet4),('5',sheet5)):
        if k in a and a[0]!='f': fn()
    print(f'готово за {time.time()-t0:.0f} с'+('; ОШИБКИ: '+'; '.join(BAD) if BAD else '')); sys.exit(1 if BAD else 0)
