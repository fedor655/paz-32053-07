"""test_web.py — проверка веб-просмотра: макет автобуса → web/pack.py → точный обратный ход распаковки → живой браузер → картинки prev/kit_web_N.png

  PY B/test_web.py                 макет из 20 рисунков (≈1 мин при первом запуске, дальше быстрее: рисунки и кодирование берутся готовыми)
  PY B/test_web.py --all           макет из 87 рисунков: 2,3 млн треугольников, 11 тыс. экземпляров
  PY B/test_web.py --full          полный размер: 5 млн треугольников, 14 тыс. экземпляров (первый запуск разбить: --full --no-browser, потом --full --only-browser)
  PY B/test_web.py --src ПАПКА     вместо макета — настоящие figNN.pkl (например B/out)
  ключи: --new построить макет заново   --no-browser без браузера   --only-browser без проверки геометрии   --igpu встроенная видеокарта вместо дискретной
         --exe путь к Edge/Chrome       --keep не удалять сборку tmp/web/test

Общие папки out/ и figs/ не трогает: макет лежит в tmp/web/out, сборка — в tmp/web/test. Код возврата 1, если что-то не сошлось."""
import sys, os, random, time, math, re, json, glob, pickle, struct, subprocess, shutil, socket, base64, pathlib, argparse, threading, urllib.request, http.server, functools
for q in (sys.stdout, sys.stderr):
    if hasattr(q, 'reconfigure'): q.reconfigure(encoding='utf-8', errors='replace')      # вывод в файл на Windows
B = os.path.dirname(os.path.abspath(__file__)); W = os.path.join(B, 'tmp', 'web'); sys.path[:0] = [B, os.path.join(B, 'web')]
import registry; from registry import *
import pack, subparts; from gl import crease; from core import mesh_hash
registry.db(); registry.HERE = W                       # Fig.save пишет в tmp/web/out, а не в общий out
os.makedirs(os.path.join(W, 'out'), exist_ok=True); PREV = os.path.join(B, 'prev'); os.makedirs(PREV, exist_ok=True); BAD = []
def check(name, ok, info=''):
    print(f"  {'да ' if ok else 'НЕТ'}  {name}{': ' + str(info) if info != '' else ''}", flush=True)
    if not ok: BAD.append(name)
    return ok

# ───────────── макет: настоящие строки каталога, условная геометрия ─────────────
SMALL = [2, 4, 13, 19, 24, 30, 33, 34, 51, 54, 59, 60, 63, 66, 67, 72, 74, 77, 81, 82]
# рисунок: центр (x,y,z), размах (dx,dy,dz)
REG={1:((300,0,620),(900,760,260)),2:((250,0,820),(760,460,420)),3:((250,0,1130),(700,340,160)),4:((250,0,800),(760,240,360)),5:((680,0,860),(120,380,460)),6:((250,-330,1050),(700,160,220)),7:((250,0,540),(740,340,160)),8:((560,-430,820),(260,220,300)),
9:((-1300,-700,640),(3300,420,220)),10:((20,430,1010),(240,180,260)),11:((420,330,860),(150,150,180)),12:((560,260,960),(180,150,200)),13:((-80,-300,1250),(620,420,260)),14:((330,300,980),(420,180,240)),15:((250,60,1230),(620,120,120)),16:((-1900,520,430),(3600,300,200)),
17:((1010,0,900),(160,760,620)),18:((760,0,1000),(180,260,260)),19:((880,0,930),(200,560,560)),20:((1080,0,900),(80,700,560)),21:((-190,0,800),(180,400,400)),22:((-60,520,900),(620,240,420)),23:((-260,260,640),(180,120,120)),24:((-520,0,760),(560,340,360)),
25:((-520,0,980),(420,220,160)),26:((-100,120,1080),(900,240,260)),27:((-2100,0,600),(2500,140,140)),28:((-3600,0,520),(420,1700,360)),29:((-3480,0,520),(360,340,340)),30:((0,0,480),(1500,1100,260)),31:((-3600,0,500),(1700,1150,300)),32:((0,0,470),(360,1950,260)),
33:((0,0,470),(0,2050,0)),34:((0,0,470),(0,1750,0)),35:((-5000,0,560),(420,560,260)),36:((820,620,760),(320,240,320)),37:((760,560,1240),(420,420,620)),38:((420,520,560),(620,120,120)),39:((520,560,700),(900,420,420)),40:((620,360,1000),(260,240,260)),
41:((0,0,470),(0,1500,0)),42:((560,520,900),(420,240,320)),43:((-2300,-520,640),(3200,420,240)),44:((300,-250,1000),(200,200,200)),45:((420,-300,1040),(260,200,260)),46:((420,-300,1040),(260,200,260)),47:((640,420,820),(260,200,200)),48:((60,760,620),(200,200,200)),
49:((-3420,620,640),(320,260,260)),50:((620,820,1040),(160,120,200)),51:((-1600,0,1300),(5200,2000,1300)),52:((620,-320,900),(240,220,220)),53:((-60,300,700),(340,180,180)),54:((1230,0,860),(60,1700,200)),55:((-2000,980,1000),(6000,180,700)),56:((900,420,1300),(160,260,160)),
57:((-1000,900,640),(420,360,300)),58:((960,520,1330),(200,520,200)),59:((-2200,0,700),(6600,2200,160)),60:((-2200,0,860),(6500,2250,40)),61:((-2200,0,860),(6500,2250,40)),62:((1220,0,1460),(120,1500,200)),63:((1240,0,1500),(120,2300,1500)),64:((1290,0,960),(60,900,400)),
65:((1000,0,1280),(260,1900,240)),66:((-2200,1225,1600),(6700,40,1900)),67:((-2200,-1225,1600),(6700,40,1900)),70:((-2200,0,1200),(6500,2380,700)),71:((-2400,0,760),(4200,2430,360)),72:((-5640,0,1600),(120,2300,1900)),73:((-5690,0,900),(60,900,420)),74:((-2200,0,2780),(6700,2300,260)),
75:((-2400,0,2350),(5200,2100,160)),76:((-2200,0,2890),(3200,700,60)),77:((-1050,-1225,1500),(900,60,1900)),78:((-1050,-1050,2350),(900,260,240)),79:((-5000,1225,1500),(800,60,1700)),80:((420,1225,1450),(800,60,1700)),81:((180,640,1300),(520,520,900)),82:((-2900,0,1250),(4600,2000,800)),
83:((-3900,820,640),(420,300,260)),84:((-2300,820,980),(4600,260,260)),85:((-2300,820,980),(4600,260,260)),86:((-2300,0,2000),(5200,1500,900)),87:((1150,0,1800),(300,2700,500)),88:((900,0,2250),(100,1700,300)),89:((300,0,1330),(1000,900,260))}
def gear(D,z,h,bore):
    m=D/(z+2); R=D/2; r=R-2.2*m; P=[]
    for i in range(z):
        a=2*pi*i/z; w=pi/z
        for k,q in((-.62,r),(-.28,R),(.28,R),(.62,r)): P.append((q*math.cos(a+k*w),q*math.sin(a+k*w)))
    s=ext(poly2(P),h)+cyl(bore*1.7,h*1.5,c=1); return s-cyl(bore,h*4,-h)-box(bore*.3,bore*.2,h*4,(bore*.55,0,-h))-(tube(r*1.5,bore*1.9,h*.3,h*.75) if r*1.5>bore*2.1 else cyl(bore,h,-h))
def bearing(D,d,b):
    n=max(6,int(pi*(D+d)/2/((D-d)*.62*1.15))); q=(D-d)*.31; g=torus((D+d)/2,q*1.9,b/2,m=12)
    o=tube(D,D-(D-d)*.3,b,c=.6)-g; i=tube(d+(D-d)*.3,d,b,c=.6)-g; bl=many(ball(q*1.8,n=12),[Tr((D+d)/4*math.cos(2*pi*k/n),(D+d)/4*math.sin(2*pi*k/n),b/2) for k in range(n)]); return asm(('Кольцо наружное',o,'steel_bright'),('Кольцо внутреннее',i,'steel_bright',(0,0,b*1.6)),('Шарик',split(bl),'chrome',('r',D*.35)))
def shaft(rn,D,L):
    p=[(0,0)];z=0;k=rn.randint(4,8); ds=[D*rn.uniform(.55,1) for _ in range(k)]; ls=[rn.uniform(.5,1.5) for _ in range(k)]; s=sum(ls)
    for d,l in zip(ds,ls): z1=z+l/s*L; p+=[(d/2-.8,z),(d/2,z+.8),(d/2,z1-.8),(d/2-.8,z1)]; z=z1
    b=rev(p+[(0,L)]); n=16; b=b-union([box(D*.09,D*.3,L*.16,(ds[0]/2,0,-1)).rotate((0,0,360*i/n)) for i in range(n)]); return b+gear(D*1.7,rn.randint(17,34),L*.12,D*.5).translate((0,0,L*.45)) if rn.random()<.5 else b
def housing(rn,x,y,z,mat):
    t=max(3,min(x,y,z)*.05); s=rbox3(x,y,z,min(x,y,z)*.16)+rbox(x*1.06,y*1.06,t*1.6,min(x,y)*.12,(0,0,z*.62)); c=rbox3(x-2*t,y-2*t,z-2*t,min(x,y,z)*.13).translate((0,0,t)); s=s-c-rbox(x-3*t,y-3*t,z,min(x,y)*.1,(0,0,z*.6))
    s=s.trim_by_plane((0,0,-1),-(z*.62+t*1.6)); at=[Tr(sx*x*.47,sy*y*q,z*.62+t*1.6) for sx in(-1,1) for sy in(-1,1) for q in(.15,.45)]
    s=s+many(cyl(t*3.2,z*.2,-z*.2),at); s=drill(s,at,t*1.4,z*.15); r=[box(t*.8,y*1.03,z*.5,((i-1.5)*x*.22,0,z*.12)) for i in range(4)]; s=s+(union(r)-c)
    f=frame((x/2,0,z*.35),(1,0,0)); s=s+tf(cyl(min(y,z)*.4,t*3,-t),f)-tf(cyl(min(y,z)*.25,t*30,-t*15),f)
    return Part(drill(s,[f@m for m in ring_at(4,min(y,z)*.33)],t*.9,t*4),mat)
def bracket(rn,L,H,w,t): 
    s=on('xz',ext(strip2([(0,H),(0,0),(L,0)],t,r=t*2.2),w)).translate((0,w/2,0)); s=drill(s,[Tr(L*.5,w*.25),Tr(L*.8,-w*.25),frame((0,0,H*.6),(-1,0,0))],max(5,w*.16)); g=on('xz',ext(poly2([(0,0),(L*.55,0),(0,H*.55)]),t)).translate((0,t/2,0)); return s+g
def pathpipe(rn,L,D,d,mat,ax):
    p=[(0,0,0)]; n=rn.randint(3,7)
    for i in range(n): q=[0,0,0]; q[ax if i%2==0 else rn.choice([k for k in(0,1,2) if k!=ax])]=rn.uniform(.5,1)*L/n*(1 if i%2==0 else rn.choice([-.5,.5])); p.append(tuple(np.add(p[-1],q)))
    b=pipe(p,D,d,r=2.2*D); e=[]
    if mat!='hose':
        T,_=along(p[0],p[1]); e=[(tf(hexp(D*1.9,D*1.1)-cyl(D*.9,D*4,-D),T),'zinc'),(tf(hexp(D*1.9,D*1.1)-cyl(D*.9,D*4,-D),along(p[-1],p[-2])[0]),'zinc')]
    return Part([(b,mat)]+e)
def tyre(D,w,rim):
    s=rev([(rim/2,-w*.36),(rim/2+18,-w*.42),(D/2*.78,-w*.5),(D/2*.95,-w*.44),(D/2,-w*.34),(D/2,w*.34),(D/2*.95,w*.44),(D/2*.78,w*.5),(rim/2+18,w*.42),(rim/2,w*.36),(rim/2+14,w*.3),(D/2-22,w*.3),(D/2-22,-w*.3),(rim/2+14,-w*.3)],96,r=5)
    return s-union([box(30,9,w*.32,(D/2,0,sg*w*.2)).rotate((0,0,360*i/54)) for i in range(54) for sg in(-1,1)])
def rimw(D,w): 
    s=rev_sheet([(D/2+12,-w*.42),(D/2-6,-w*.36),(D/2-10,-w*.1),(D/2-22,0),(D/2-10,w*.1),(D/2-6,w*.36),(D/2+12,w*.42)],6,r=6)+rev_sheet([(90,w*.18),(D*.3,w*.2),(D*.42,-w*.05),(D/2-14,-w*.06)],9,r=14); return drill(s,ring_at(10,200),24)-union([tf(cyl(60,500,-250),m) for m in ring_at(6,D*.72)])
def panel(rn,Lx,Lz,t,bow,cuts=()):
    nx=max(4,min(40,int(Lx/90)));nz=max(6,min(26,int(Lz/60))); P=np.array([[(x*Lx,bow*(1-(2*z-1)**2),z*Lz) for z in np.linspace(0,1,nz)] for x in np.linspace(-.5,.5,nx)]); s=skin(P,t)
    for cx,cz,w,h in cuts: s=s-on('xz',ext(rect2(w,h,70,(cx,cz)),400,-200))
    return s
def seat():
    a=rbox3(420,460,110,45,(0,0,0)); b=tf(rbox3(90,450,620,40),Tr(-190,0,60)@Ry(-10)); f=pipe([(180,-180,-360),(180,-180,-20),(-180,-180,-20),(-180,-180,-360)],28,24,r=60)+pipe([(180,180,-360),(180,180,-20),(-180,180,-20),(-180,180,-360)],28,24,r=60)
    return Part([(a+b,'fabric'),(f,'paint_grey')])
WR=['wire_red','wire_black','wire_blue','wire_yellow','wire_green','wire_white','wire_brown']
def make(r,rn,S):
    """условная деталь по первому слову наименования; S — характерный размер рисунка"""
    n=r['name'].lower(); w=re.split(r'[\s,(]+',n)[0]; u=rn.uniform; big=max(12,min(S*.16,260)); s=big*u(.35,1.0)
    if fast.spec(r['name'],r['code']): return fast.auto(r['name'],r['code'])
    if w in('шайба',): return fast.washer(rn.choice([6,8,10,12,16]))
    if w in('болт','винт'): return fast.bolt(rn.choice([6,8,10,12]),rn.choice([20,25,35,50]))
    if w=='гайка': return fast.nut(rn.choice([6,8,10,12,20]))
    if w=='шпилька': return fast.stud(rn.choice([8,10,12]),rn.choice([30,45,60]))
    if w in('кольцо','манжета','уплотнение'): D=s*.8+10; return Part(torus(D,max(1.6,D*.06)),'rubber') if rn.random()<.5 else Part(rev([(D/2-D*.12,0),(D/2,0),(D/2,D*.12),(D/2-2,D*.12),(D/2-2,2),(D/2-D*.1,2),(D/2-D*.12,D*.08)]),'rubber')
    if w in('прокладка',): 
        x,y=s*1.3+20,s*.8+16; c=[(-x*.4,-y*.38),(x*.4,-y*.38),(x*.4,y*.38),(-x*.4,y*.38)]; return Part(drill(ext(rect2(x,y,y*.2)-rect2(x*.62,y*.55,y*.15),1.2),c,max(3,y*.09)),'paronite')
    if w in('пружина',): D=max(6,s*.35); return Part(pipe(helix(D,D*.32,7),D*.14,r=0,n=8),'spring')
    if w in('подшипник','шарикоподшипник'): D=s*.7+24; return bearing(D,D*.45,D*.24)
    if w in('шестерня','муфта','шкив'): D=s+30; return Part(gear(D,rn.randint(18,42),D*.18,D*.3),'forged')
    if w in('вал','ось','шток','палец'): L=min(S*.6,s*2.4+20); return Part(shaft(rn,max(10,L*.14),L),'steel')
    if w in('трубка','трубопровод','топливопровод','маслопровод','воздухопровод','провод','трос','оболочка'): return pathpipe(rn,min(S*.55,2400),u(8,12),6,rn.choice(['zinc','copper','paint_black']),0)
    if w in('шланг','рукав','патрубок'): return pathpipe(rn,min(S*.3,700)+40,u(22,46),16,'hose',rn.choice([0,1]))
    if w in('труба','поручень','стойка') and S>800: return Part(pipe([(0,0,0),(0,0,900),(0,120,1150),(0,420,1180)],32,28,r=70),'chrome')
    if w=='жгут': return Part([(pipe(np.array([(0,0,0),(S*.12,30,10),(S*.25,-20,40),(S*.4,30,0)])+np.array([0,3.2*math.cos(k*1.05),3.2*math.sin(k*1.05)]),2.6,r=30,n=8),WR[k%7]) for k in range(6)])
    if w in('корпус','картер','блок','насос','кран','реле','электродвигатель','регулятор','головка','радиатор','фильтр','бачок','баллон','датчик','цилиндр','клапан','форсунка'): 
        k=s*(1.5 if w in('картер','блок','корпус') else .8)+20; return housing(rn,k,k*u(.5,.9),k*u(.5,.9),rn.choice(['alu_cast','cast_iron','paint_engine','plastic_black']))
    if w in('стекло',): return Part(rbox(900*u(.6,1),620,5,60),'glass')
    if w in('лампа','фонарь','фара','указатель','контрольная'): D=u(12,40); return Part([(rev([(0,0),(D*.5,0),(D*.5,D*.5),(D*.3,D*.9),(0,D)],r=1),rn.choice(['lens_red','lens_orange','lens_clear'])),(cyl(D*.8,D*.8,-D*.8)+cyl(D*.35,D*.4,-D*1.2),'brass')])
    if w in('профиль','уголок','кант','штапик','пояс','уплотнитель','облицовочный','молдинг','лонжерон','поперечина','раскос','балка','дуга','направляющая'): 
        L=min(S*.7,2600)*u(.3,1); t=u(1.5,3); h=u(18,60); p=rn.choice([[(0,h),(0,0),(h,0)],[(0,h),(0,0),(h,0),(h,h)],[(-h*.6,h*.6),(0,h*.6),(0,0),(h,0),(h,h*.6),(h*1.6,h*.6)]]); m='rubber' if w in('уплотнитель','кант','штапик') else rn.choice(['paint_grey','primer','alu']); q=on('yz',ext(strip2(p,t,r=t*2),L)).translate((-L/2,0,0)); return Part(drill(q,[(x*L,h*.5) for x in np.linspace(-.42,.42,max(2,int(L/220)))],7),m)
    if w in('сиденье','подушка','спинка') and S>800: return seat()
    if w in('панель','лист','облицовка','кожух','коврик','пол','настил','обивка','крышка','люк','полик','ковер','брызговик','щиток') and S>600: return Part(drill(rbox(min(900,S*.2)*u(.4,1),min(700,S*.15)*u(.5,1),2,20),grid_at(3,2,90,70),8),rn.choice(['panel_int','paint_grey','linoleum','plywood']))
    if w in('втулка','вкладыш','ролик','колпачок','заглушка','пробка','стакан','ниппель','штуцер','переходник','наконечник'): D=s*.4+8; return Part(tube(D,D*.6,D*u(.5,1.4),c=1,ci=.6)+(hexp(D*1.3,D*.35)-cyl(D*.6,D,-1) if w in('штуцер','переходник','пробка') else tube(D*1.25,D*.6,D*.15)),rn.choice(['brass','zinc','steel','bronze','nylon']))
    if w in('рычаг','вилка','тяга','ручка','шатун','толкатель'): L=s*1.6+30; h=L*.14; q=hull(cyl(h*1.7,h*.7),cyl(h*1.1,h*.7).translate((L,0,0)))+cyl(h*2,h*1.2)+cyl(h*1.4,h).translate((L,0,0)); return Part(q-cyl(h,99,-40)-cyl(h*.8,99,-40).translate((L,0,0))-rbox(L*.5,h*.6,99,h*.25,(L*.5,0,h*.5)),'forged')
    L=s*1.1+16; return Part(bracket(rn,L,L*u(.5,1),L*u(.3,.7),max(1.6,L*.05)),rn.choice(['paint_frame','zinc','paint_grey','steel']))
def frames(rn,q,c,d,S):
    out=[]
    for k in range(q): out.append(np.array([c[i]+rn.uniform(-.5,.5)*d[i] for i in range(3)]))
    return out
def body(F,n,rn,done):
    """узнаваемые крупные детали кузова и колёс, чтобы макет был похож на автобус"""
    R=[r for r in F.rows.values() if r['q'] and not r.get('dup')]; big=[r for r in R if r['q']<=2 and not fast.spec(r['name'],r['code'])]
    def put(p,T,ex): 
        if not big: return
        if np.linalg.det(T[:3,:3])<0: p=as_part(p).tf(Mir('y')); T=T@Mir('y')          # зеркало — в самой детали, матрица — чистый поворот
        r=big.pop(0); F.add(r['uid'],p,at=[T],ex=ex); done.add(r['uid']); 
        for _ in range(r['q']-1): F.add(r['uid'],p,at=[T@Tr(0,0,.0)],ex=ex)
    x0,x1=-5650,1250; L=x1-x0
    if n in(66,67):
        sg=1 if n==66 else -1; o=np.diag([1,sg,1,1.]); wn=[(-5000,1),(-3900,1),(-2800,1),(-1700,1),(-600,sg>0),(420,0)]
        put(Part(panel(rn,L,820,1.2,18,[(( -1050 if sg<0 else 420)-(x0+x1)/2,410,900,1000)]+[(a-(x0+x1)/2,-40,1080,760) for a in(0,-3600)]),'paint_body'),o@Tr((x0+x1)/2,1215,480),(0,sg*500,0))
        put(Part(panel(rn,L,1330,1.2,24,[(x-(x0+x1)/2,560,960,760) for x,k in wn if k]+[((-1050 if sg<0 else 420)-(x0+x1)/2,300,900,1300)]),'paint_body'),o@Tr((x0+x1)/2,1212,1300),(0,sg*650,0))
        put(Part(panel(rn,L,90,1.5,3,[((-1050 if sg<0 else 420)-(x0+x1)/2,45,900,300)]),'paint_accent'),o@Tr((x0+x1)/2,1240,1180),(0,sg*800,0))
        for x,k in wn:
            if k: put(asm(('Стекло окна',on('xz',ext(rect2(950,750,65),5)),'glass',(0,160,0)),('Уплотнитель стекла',on('xz',ext(rect2(985,785,80)-rect2(925,725,60),14)).translate((0,4,0)),'rubber')),o@Tr(x,1238,1860),(0,sg*900,0))
        for i in range(8): put(Part(ext(rect2(50,34,4)-rect2(46,30,3),1500),'primer'),o@Tr(x0+150+i*930,1185,1250),(0,sg*300,0))
    if n==74:
        P=np.array([[(x,1230*math.sin(a),260*math.cos(a)-250) for a in np.linspace(-1.35,1.35,40)] for x in np.linspace(x0,x1,30)]); put(Part(skin(P,1.2),'paint_body'),Tr(0,0,2850),(0,0,900))
        P=np.array([[(x,1190*math.sin(a),230*math.cos(a)-250) for a in np.linspace(-1.3,1.3,30)] for x in np.linspace(x0+60,x1-60,20)]); put(Part(skin(P,3),'panel_int'),Tr(0,0,2840),(0,0,450))
        a=np.linspace(-1.33,1.33,24)
        for i in range(9): put(Part(sweep(np.stack([np.zeros(24),1205*np.sin(a),245*np.cos(a)-250],1),rect2(30,40,3)),'primer'),Tr(x0+140+i*820,0,2842),(0,0,650))
    if n in(63,72):
        x=x1 if n==63 else x0; sg=1 if n==63 else -1; a=np.linspace(-1,1,36); H=np.linspace(0,1,24)
        P=np.array([[(x+sg*(70*(1-y**4)+40*math.sin(pi*h)-90*max(0,h-.55)),1225*y,520+2180*h) for h in H] for y in a]); s=skin(P,1.4); g=on('yz',ext(rect2(980 if n==63 else 1500,860,110),900,-450)); 
        for y in((-520,520) if n==63 else (0,)): s=s-g.translate((x,y,1950))
        put(Part(s,'paint_body'),I(),(sg*900,0,0))
        for y in((-520,520) if n==63 else (0,)): put(Part([(on('yz',ext(rect2(970 if n==63 else 1490,850,105),6)),'glass_tint'),(on('yz',ext(rect2(1010 if n==63 else 1530,890,120)-rect2(940 if n==63 else 1460,820,95),16)).translate((-6,0,0)),'rubber')]),Tr(x+sg*52,y,1950)@Ry(-sg*3),(sg*1300,0,0))
    if n==54:
        for y in(-820,820): put(Part([(tf(rev([(0,0),(85,0),(85,8),(60,24),(0,34)],r=3),Ry(90)),'lens_clear'),(tf(rev_sheet([(0,-70),(50,-55),(84,0)],2),Ry(90)),'reflector'),(tf(torus(180,14),Ry(90)),'chrome')]),Tr(1330,y,860),(500,0,0))
    if n==33:
        for x,y in((0,1),(0,-1),(-3600,1),(-3600,-1)): pass
        T=[Tr(0,990,470)@Rx(90),Tr(0,-990,470)@Rx(-90),Tr(-3600,980,470)@Rx(90),Tr(-3600,-980,470)@Rx(-90),Tr(-3600,700,470)@Rx(90),Tr(-3600,-700,470)@Rx(-90)]; rr=[r for r in R if r['q'] in(6,7) and not fast.spec(r['name'],r['code'])]
        ps=[Part(rimw(508,200),'paint_wheel'),Part(tyre(930,230,508),'tyre')]
        for r,p in zip(rr,ps): F.add(r['uid'],p,at=(T+[Tr(-5000,0,620)])[:r['q']],ex=[t[:3,2]*-sg*600 for t,sg in zip(T+[np.eye(4)],[1]*7)][:r['q']]); done.add(r['uid'])
        if not rr:
            for p in ps:
                r=max((r for r in R if r['uid'] not in done and not fast.spec(r['name'],r['code'])),key=lambda r:r['q']); 
                for k in range(r['q']): F.add(r['uid'],p,at=[T[k%6]],ex=(0,(1 if k%2==0 else -1)*600,0))
                done.add(r['uid'])
    if n==59:
        for y in(-430,430): put(Part(on('yz',ext(strip2([(70,110),(0,110),(0,-110),(70,-110)],8,r=16),6500)),'paint_frame').tf(Mir('y') if y<0 else I()),Tr(-5500,y,700),(0,0,-500))
        for i in range(9): put(Part(on('zx',ext(strip2([(50,60),(0,60),(0,-60),(50,-60)],5,r=10),2300)).translate((0,-1150,0)),'paint_frame'),Tr(-5300+i*780,0,790),(0,0,-250))
    if n==60: put(Part(rbox(6700,2350,14,60,(0,0,0)),'plywood'),Tr((x0+x1)/2,0,850),(0,0,200)); put(Part(rbox(6500,700,4,40,(0,0,0)),'linoleum'),Tr((x0+x1)/2,0,865),(0,0,400))
def fig(n):
    F=Fig(n); rn=random.Random(1000+n); c,d=REG.get(n,((-2000,0,1200),(3000,1500,800))); F.dups(); S=max(d); done=set(); body(F,n,rn,done); R=[r for r in F.rows.values() if r['q'] and r['uid'] not in done and r['uid'] not in F.skips]; ctr=np.array(c,float); last=None
    for i,r in enumerate(R):
        rn.seed(r['uid'])
        if 'в сборе' in r['name'] and i+1<len(R): F.skip(r['uid'],'ASM',of=[x['uid'] for x in R[i+1:i+4]]); continue
        if rn.random()<.02: continue                      # пусть будут и непостроенные строки
        if 'компл' in r['name'].lower(): F.skip(r['uid'],'KIT'); continue
        p=as_part(make(r,rn,S)); lo,hi=p.bbox(); q=r['q'] if r['q']<400 else 120; T=[]; E=[]
        wheels=n in(33,34,41,48,49)
        for k in range(q):
            if wheels: x=0 if k%4<2 else -3600; y=(1 if k%2==0 else -1)*(d[1]/2 or 900); o=np.array([x,y*rn.uniform(.8,.95),470.]); a=rn.uniform(0,2*pi); o+=np.array([math.cos(a),0,math.sin(a)])*rn.uniform(20,170); A=Rx(-90 if y>0 else 90); e=np.array([0,np.sign(y)*rn.uniform(150,900),0])
            else:
                f=np.array([rn.uniform(-.5,.5)*v for v in d]); o=ctr+f; ax=int(np.argmax(np.abs(f)/np.maximum(np.array(d),1))); sg=1 if f[ax]>=0 else -1; z=np.zeros(3); z[ax]=sg; A=frame((0,0,0),z) if fast.spec(r['name'],r['code']) or rn.random()<.5 else (I() if S>1500 else Rz(rn.choice([0,90,180,270]))); e=f*1.1+z*S*.22
                if n in(66,67,70,71,72,63) : e=np.array([0,np.sign(o[1])*rn.uniform(200,900),0]) if n not in(63,72) else np.array([np.sign(o[0]+2000)*rn.uniform(200,900),0,0])
            if not wheels and max(hi-lo)>60:                 # из нескольких ориентаций взять ту, что меньше торчит из габарита
                C0=np.array([[x,y,z] for x in(lo[0],hi[0]) for y in(lo[1],hi[1]) for z in(lo[2],hi[2])]); W_=np.minimum(ctr+np.array(d)/2,[1200,1195,2820])-np.maximum(ctr-np.array(d)/2,[-5600,-1195,250]); best=None
                for A_ in(A,I(),Rz(90),Rx(90),Rx(-90),Rx(90)@Rz(90),Rz(90)@Rx(90),Ry(90)):
                    e_=np.ptp(pts_tf(A_,C0),axis=0); v=float(np.maximum(0,e_-W_).sum())
                    if best is None or v<best[0]-5: best=(v,A_)
                A=best[1]
            M=Tr(*o)@A
            if not wheels:                                    # удержать деталь внутри габарита рисунка и кузова
                C=np.array([[x,y,z] for x in(lo[0],hi[0]) for y in(lo[1],hi[1]) for z in(lo[2],hi[2])]); C=pts_tf(M,C); a_,b_=C.min(0),C.max(0); L_=np.maximum(ctr-np.array(d)/2,[-5600,-1195,250]); H_=np.minimum(ctr+np.array(d)/2,[1200,1195,2820])
                for j in range(3): M[j,3]+=(L_[j]+H_[j]-a_[j]-b_[j])/2 if b_[j]-a_[j]>H_[j]-L_[j] else max(0,L_[j]-a_[j])-max(0,b_[j]-H_[j])
            T.append(M); E.append(e)
        F.add(r['uid'],p,at=T,ex=E)
    F.save(quiet=True); return F
MOCK = 'части 1'                                      # изменился макет — поменять: рисунки построятся заново
def mock(figs, new=False):
    """построить недостающие рисунки макета"""
    t = time.time(); n = 0; vf = os.path.join(W, 'out', 'ver.txt')
    if not os.path.exists(vf) or open(vf, encoding='utf-8').read() != MOCK: [os.remove(f) for f in glob.glob(os.path.join(W, 'out', 'fig*.pkl'))]; open(vf, 'w', encoding='utf-8').write(MOCK); shutil.rmtree(os.path.join(W, 'full'), ignore_errors=True)
    for f in figs:
        p = os.path.join(W, 'out', f'fig{f:02d}.pkl')
        if new or not os.path.exists(p): fig(f); n += 1
    if n: print(f'макет: построено рисунков {n} за {time.time() - t:.0f} с')
    return os.path.join(W, 'out')

# ───────────── проверка геометрии и обратного хода ─────────────
def solids(src, figs):
    """все тела замкнуты и с положительным объёмом; возвращает разные сетки"""
    seen = {}; bad = []; nb = tr = 0
    for f in sorted(glob.glob(os.path.join(src, 'fig*.pkl'))):
        n = int(re.findall(r'\d+', os.path.basename(f))[0])
        if figs and n not in figs: continue
        for i, p in enumerate(pickle.load(open(f, 'rb'))['parts']):
            for V, F, m in list(p['bodies']) + list(p['low'] or []):
                if not len(F): continue
                V = np.asarray(V, np.float32); F = np.asarray(F, np.uint32); h = mesh_hash(V, F); nb += 1
                if h in seen: continue
                seen[h] = (V, F); tr += len(F); b = Manifold(Mesh(V, F))
                if b.status() != m3.Error.NoError or b.volume() <= 0: bad.append(f'рис. {n}, деталь {i}: {b.status()}, V={b.volume():.3g}')
    check('все тела — NoError и V>0', not bad, f'{nb} тел, {len(seen)} разных сеток, {tr} треугольников' + (f'; плохих {len(bad)}: {bad[:3]}' if bad else '')); return list(seen.values())
def split_check(src, figs):
    """составные части: ничего не потеряно, имена из core.asm на месте, одинаковые части — одна форма, матрица возвращает часть на место"""
    n = k = nm = lost = far = 0; S = subparts.Shapes(); t = time.time()
    for f in sorted(glob.glob(os.path.join(src, 'fig*.pkl'))):
        if figs and int(re.findall(r'\d+', os.path.basename(f))[0]) not in figs: continue
        for p in pickle.load(open(f, 'rb'))['parts']:
            L = subparts.split(p); sb = p.get('sub')
            if L is None: lost += bool(sb); continue
            n += 1; k += len(L); nm += bool(sb); lost += sum(len(b[1]) for b in p['bodies']) != sum(len(b[1]) for q in L for b in q['bodies']) or bool(sb) and {x[1] for x in sb if x[1]} != {q['name'] for q in L if not q['auto']} or any(not q['name'] or not np.isfinite(q['ex']).all() for q in L)
            for q in L: j, M = S.add(q['bodies']); g = lambda bs: np.vstack([b[0] for b in bs]).astype(float); a = g(S.L[j]) @ M[:3, :3].T + M[:3, 3]; b = g(q['bodies']); far = max(far, abs(a.min(0) - b.min(0)).max(), abs(a.max(0) - b.max(0)).max())
    check('сборки делятся на части без потерь', n and not lost, f'{n} сборок (с именами {nm}), {k} частей, разных {len(S.L)}, {time.time() - t:.1f} с'); check('одинаковые части встают на место', far < .02, f'{far:.4f} мм')
    d = subparts.pieces(*mesh_vf(tube(40, 30, 10) + cyl(10, 10))); h = subparts.pieces(*mesh_vf(ball(40) - ball(20))); check('несвязанные куски разделены, полость остаётся в своём', len(d) == 2 and len(h) == 1, f'{len(d)} и {len(h)}')
    a = Part(cyl(6, 20) + box(12, 3, 4, (4, 1, 3)), 'steel'); T = [(*mesh_vf(b), m) for b, m in a.tf(Tr(90, 5, 7) @ Rz(77) @ Rx(31)).bodies]; q = subparts.Shapes(); r = [q.add([(*mesh_vf(b), m) for b, m in x.bodies])[0] for x in (a, a.tf(Tr(5, 6, 7) @ Ry(40)), a.mirror('y'))] + [q.add(T)[0]]; check('повёрнутая часть — та же форма, зеркальная — другая', r[0] == r[1] == r[3] != r[2], r)
def octd(n):
    """октаэдр 2×int16 → единичные нормали"""
    n = n.astype(float) / 32767; x, y = n[..., 0], n[..., 1]; z = 1 - abs(x) - abs(y); m = z < 0; v = np.stack([np.where(m, (1 - abs(y)) * np.where(x < 0, -1, 1), x), np.where(m, (1 - abs(x)) * np.where(y < 0, -1, 1), y), z], -1); return v / np.linalg.norm(v, axis=-1, keepdims=True)
NODE = """const fs=require('fs'),s=fs.readFileSync(process.argv[2],'utf8'),a=s.indexOf('/*DECODE*/'),b=s.indexOf('/*END*/');const dec=new Function(s.slice(a,b)+';return decodeChunk')(),buf=fs.readFileSync(process.argv[3]),out=[];let p=0,t=0;
while(p<buf.length){const n=buf.readUInt32LE(p);p+=4;const u=new Uint8Array(buf.subarray(p,p+n));p+=n;const t0=process.hrtime.bigint(),{tab,pages}=dec(u);t+=Number(process.hrtime.bigint()-t0)/1e6;
for(let m=0;m<tab.length/13;m++){const r=m*13,g=pages[tab[r]],w=new Int16Array(g.v.buffer);for(let L=0;L<4;L++){const f=tab[r+1+L*2],c=tab[r+2+L*2],o=new Uint16Array(c*5),q=new Int16Array(o.buffer);for(let i=0;i<c;i++){const v=g.i[f+i];if(v>=g.n)throw new Error('индекс за пределами страницы');for(let k=0;k<3;k++)o[i*5+k]=g.v[v*6+k];q[i*5+3]=w[v*6+4];q[i*5+4]=w[v*6+5]}const h=Buffer.alloc(4);h.writeUInt32LE(c);out.push(h,Buffer.from(o.buffer))}}}
fs.writeFileSync(process.argv[4],Buffer.concat(out));console.log(t.toFixed(0))"""
def roundtrip(M, app):
    """сетка → pack.encode → decodeChunk из app.js (Node) → те же треугольники и те же нормали, что у gl.crease"""
    if not shutil.which('node'): print('  —    обратный ход пропущен: нет Node'); return
    t = time.time(); E = [pack.encode(V, F) for V, F in M]; te = time.time() - t; raw = b''; tmp = [os.path.join(W, f'round{x}') for x in ('.js', '.in', '.out')]
    for i in range(0, len(E), 400):
        S = [b''.join(e[k] for e, _ in E[i:i + 400]) for k in pack.STREAMS]; c = struct.pack('<4sII', b'BUSG', pack.FMT, len(E[i:i + 400])) + struct.pack(f'<{len(S)}I', *map(len, S)) + b''.join(s + b'\0' * (-len(s) % 4) for s in S); raw += struct.pack('<I', len(c)) + c
    open(tmp[0], 'w', encoding='utf-8').write(NODE); open(tmp[1], 'wb').write(raw); r = subprocess.run(['node', tmp[0], app, tmp[1], tmp[2]], capture_output=True, text=True, encoding='utf-8')
    if not check('распаковка в Node без ошибок', r.returncode == 0, r.stderr[-300:] if r.returncode else f'{r.stdout.strip()} мс на {len(M)} сеток, кодирование {te:.1f} с'): return
    b = open(tmp[2], 'rb').read(); p = 0; wrong = 0; dev = []; pos = nt = 0; cnt = [0, 0, 0, 0]
    for (V, F), (e, inf) in zip(M, E):
        L = []
        for _ in range(4): c = struct.unpack_from('<I', b, p)[0]; L.append(np.frombuffer(b, np.uint16, c * 5, p + 4).reshape(-1, 3, 5)); p += 4 + c * 10
        cnt = [x + len(y) for x, y in zip(cnt, L)]; lo = V.min(0).astype(float); st = max(float(np.ptp(V, axis=0).max()) / 65535, pack.Q0); Q = np.minimum(65535, np.round((V - lo) / st)).astype(np.int64); pos = max(pos, float(abs(lo + Q * st - V).max())); T = Q[F]; ok = (np.cross(T[:, 1] - T[:, 0], T[:, 2] - T[:, 0]) != 0).any(1)
        P = V.astype(float)[F]; g = np.linalg.norm(np.cross(P[:, 1] - P[:, 0], P[:, 2] - P[:, 0]), axis=1) > 1e-12; N = np.zeros((len(F), 3, 3)); N[g] = crease(V, F, 33)[1].reshape(-1, 3, 3); A = np.concatenate([T.astype(float), N], 2)[ok]; C = np.concatenate([L[0][:, :, :3].astype(float), octd(L[0][:, :, 3:].view(np.int16))], 2)
        if len(A) != len(C) or [len(x) for x in L[1:]] != inf['ln']: wrong += 1; continue
        def canon(X):                                       # повернуть треугольник к наименьшему углу и упорядочить
            k = (X[:, :, 0] * 65536 + X[:, :, 1]) * 65536 + X[:, :, 2]; X = np.take_along_axis(X, ((k.argmin(1)[:, None] + np.arange(3)) % 3)[:, :, None], 1); return X[np.lexsort(np.c_[np.round(X[:, 0, 3:], 1), X[:, :, :3].reshape(len(X), 9)].T)]
        A, C = canon(A), canon(C)
        if not (A[:, :, :3] == C[:, :, :3]).all(): wrong += 1; continue
        n = A[:, :, 3:]; d = np.degrees(np.arccos(np.clip((n * C[:, :, 3:]).sum(2), -1, 1))); dev.append(d[(n ** 2).sum(2) > .5]); nt += len(A)
    d = np.concatenate(dev); check('треугольники после распаковки те же', wrong == 0, f'{len(M)} сеток, {nt} треугольников; в упрощённых уровнях {cnt[1:]}'); check('положение вершин точнее 0,1 мм', pos < .1, f'{pos:.3f} мм'); check('нормали как у gl.crease', (d > 5).mean() < .005, f'медиана {np.median(d):.3f}°, дальше 5° — {(d > 5).mean():.3%} углов')
    for f in tmp: os.remove(f)

# ───────────── браузер без окна (протокол DevTools, только стандартная библиотека) ─────────────
EXE = [r'C:\Program Files (x86)\Microsoft\Edge\Application\msedge.exe', r'C:\Program Files\Google\Chrome\Application\chrome.exe', r'C:\Program Files\Microsoft\Edge\Application\msedge.exe']
class Browser:
    def __init__(s, profile, size=(1440, 900), exe=None, args=('--force_high_performance_gpu',)):
        s.exe = exe or next((e for e in EXE if os.path.exists(e)), None); s.profile = profile = f'{profile}_{os.getpid()}_{int(time.time() * 10) % 100000}'; os.makedirs(profile, exist_ok=True)
        s.p = subprocess.Popen([s.exe, '--headless=new', '--remote-debugging-port=0', f'--user-data-dir={profile}', '--no-first-run', '--no-default-browser-check', '--disable-extensions', '--disable-sync', '--disable-background-networking', '--disable-component-update', '--mute-audio', '--ignore-gpu-blocklist',
                                f'--window-size={size[0]},{size[1]}', *args, 'about:blank'], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        f = os.path.join(profile, 'DevToolsActivePort'); t = time.time()
        while not os.path.exists(f) or not open(f).read().strip():
            if time.time() - t > 20: s.close(); raise RuntimeError('браузер не запустился')
            time.sleep(.1)
        port = int(open(f).read().split()[0]); t = time.time()
        while True:
            L = [x for x in json.load(urllib.request.urlopen(f'http://127.0.0.1:{port}/json/list')) if x['type'] == 'page']
            if L or time.time() - t > 10: break
            time.sleep(.1)
        path = L[0]['webSocketDebuggerUrl'].split(str(port), 1)[1]; s.k = socket.create_connection(('127.0.0.1', port)); s.k.settimeout(90); s.buf = b''; s.n = 0; s.log = []
        s.k.sendall(f'GET {path} HTTP/1.1\r\nHost: 127.0.0.1:{port}\r\nUpgrade: websocket\r\nConnection: Upgrade\r\nSec-WebSocket-Key: {base64.b64encode(os.urandom(16)).decode()}\r\nSec-WebSocket-Version: 13\r\n\r\n'.encode())
        while b'\r\n\r\n' not in s.buf: s.buf += s.k.recv(4096)
        s.buf = s.buf.split(b'\r\n\r\n', 1)[1]; [s.cmd(c) for c in ('Page.enable', 'Runtime.enable', 'Log.enable')]; s.size(*size)
    def _take(s, n):
        while len(s.buf) < n:
            d = s.k.recv(1 << 20)
            if not d: raise RuntimeError('браузер закрыл соединение')
            s.buf += d
        r, s.buf = s.buf[:n], s.buf[n:]; return r
    def _msg(s):
        out = b''
        while True:
            a, b = s._take(2); n = b & 127; n = struct.unpack('>H', s._take(2))[0] if n == 126 else struct.unpack('>Q', s._take(8))[0] if n == 127 else n; d = s._take(n)
            if a & 15 == 9: continue
            out += d
            if a & 128: return json.loads(out)
    def cmd(s, method, **params):
        s.n += 1; i = s.n; d = json.dumps(dict(id=i, method=method, params=params)).encode(); m = os.urandom(4); n = len(d); h = bytes([129]) + (bytes([128 | n]) if n < 126 else bytes([254]) + struct.pack('>H', n) if n < 65536 else bytes([255]) + struct.pack('>Q', n))
        x = (int.from_bytes(d, 'little') ^ int.from_bytes((m * (n // 4 + 1))[:n], 'little')).to_bytes(n, 'little'); s.k.sendall(h + m + x)
        while True:
            r = s._msg()
            if r.get('id') == i:
                if 'error' in r: raise RuntimeError(f"{method}: {r['error']}")
                return r['result']
            s._event(r)
    def _event(s, r):
        p = r.get('params', {}); m = r.get('method')
        if m == 'Runtime.consoleAPICalled' and p['type'] in ('error', 'warning', 'assert'): s.log.append(f"{p['type']}: " + ' '.join(str(a.get('value', a.get('description', ''))) for a in p['args']))
        elif m == 'Runtime.exceptionThrown': s.log.append('исключение: ' + str(p['exceptionDetails'].get('exception', {}).get('description', p['exceptionDetails'].get('text'))))
        elif m == 'Log.entryAdded' and p['entry']['level'] in ('error', 'warning'): s.log.append(f"{p['entry']['level']}: {p['entry']['text']} {p['entry'].get('url', '')}")
    def js(s, code):
        r = s.cmd('Runtime.evaluate', expression=f'(async()=>{{{code}}})()', awaitPromise=True, returnByValue=True)
        if 'exceptionDetails' in r: raise RuntimeError(r['exceptionDetails'].get('exception', {}).get('description', r['exceptionDetails']['text']))
        return r['result'].get('value')
    def size(s, w, h, dpr=1, mobile=False): s.cmd('Emulation.setDeviceMetricsOverride', width=w, height=h, deviceScaleFactor=dpr, mobile=mobile); s.cmd('Emulation.setTouchEmulationEnabled', enabled=mobile, maxTouchPoints=5 if mobile else 1)
    def theme(s, t): s.cmd('Emulation.setEmulatedMedia', features=[dict(name='prefers-color-scheme', value=t)])
    def go(s, url, wait="document.documentElement.dataset.ready==='1'", t=60):
        s.cmd('Page.navigate', url='about:blank'); s.cmd('Page.navigate', url=url); t0 = time.time()
        while time.time() - t0 < t:
            try:
                if s.js(f'return !!({wait})'): return time.time() - t0
            except RuntimeError: pass
            time.sleep(.1)
        raise RuntimeError(f'страница не готова за {t} с: {s.log[-3:]} {s.js("return document.body&&document.body.innerText.slice(0,300)")}')
    def wait(s, sec): s.js(f'await new Promise(r=>setTimeout(r,{int(sec * 1000)}))')
    def shot(s, path): open(path, 'wb').write(base64.b64decode(s.cmd('Page.captureScreenshot', format='png')['data'])); return path
    def mouse(s, kind, x, y, button='left', n=1, **k): s.cmd('Input.dispatchMouseEvent', type=kind, x=x, y=y, button=button, clickCount=n, buttons=0 if kind in ('mouseMoved', 'mouseWheel') and button == 'none' else 1, **k)
    def click(s, x, y): s.mouse('mouseMoved', x, y, 'none'); s.mouse('mousePressed', x, y); s.mouse('mouseReleased', x, y)
    def drag(s, x0, y0, x1, y1, n=12, button='left'):
        s.mouse('mousePressed', x0, y0, button)
        for i in range(1, n + 1): s.mouse('mouseMoved', x0 + (x1 - x0) * i / n, y0 + (y1 - y0) * i / n, button)
        s.mouse('mouseReleased', x1, y1, button)
    def tap(s, x, y): s.cmd('Input.dispatchTouchEvent', type='touchStart', touchPoints=[dict(x=x, y=y)]); s.cmd('Input.dispatchTouchEvent', type='touchEnd', touchPoints=[])
    def key(s, k): [s.cmd('Input.dispatchKeyEvent', type=t, key=k, code=k, windowsVirtualKeyCode={'Enter': 13, 'Escape': 27}.get(k, 0)) for t in ('keyDown', 'keyUp')]
    def pinch(s, x, y, d0, d1, n=8):
        f = lambda t, d: s.cmd('Input.dispatchTouchEvent', type=t, touchPoints=[dict(x=x - d / 2, y=y, id=0), dict(x=x + d / 2, y=y, id=1)])
        f('touchStart', d0); [f('touchMove', d0 + (d1 - d0) * i / n) for i in range(1, n + 1)]; s.cmd('Input.dispatchTouchEvent', type='touchEnd', touchPoints=[])
    def still(s): s.js('for(let k=0;k<400&&BUS.D.raf;k++)await new Promise(r=>setTimeout(r,25))')
    def close(s):
        try: s.cmd('Browser.close')
        except Exception: pass
        try: s.p.wait(8)
        except Exception: s.p.kill()
        for _ in range(20):                                 # браузер отпускает файлы профиля не сразу
            shutil.rmtree(s.profile, ignore_errors=True)
            if not os.path.exists(s.profile): break
            time.sleep(.2)
    def __enter__(s): return s
    def __exit__(s, *a): s.close()
class Quiet(http.server.SimpleHTTPRequestHandler):
    drop = {}                                               # {имя файла: сколько раз ответить ошибкой} — проверка повторной загрузки
    old = {}                                                # {имя файла: старое содержимое} — как из кэша браузера: отдаётся, пока адрес без ?r=…
    def log_message(s, *a): pass
    def do_GET(s):
        n = s.path.split('?')[0].rsplit('/', 1)[-1]
        if Quiet.drop.get(n, 0) > 0: Quiet.drop[n] -= 1; s.send_error(503); return
        if n in Quiet.old and '?r=' not in s.path: s.send_response(200); s.send_header('Content-Type', 'text/javascript'); s.send_header('Content-Length', str(len(Quiet.old[n]))); s.end_headers(); s.wfile.write(Quiet.old[n]); return
        super().do_GET()
def heavy(src, dst):
    """полный размер из макета: до ≈5 млн разных треугольников и 14 000 экземпляров (сетки уплотнены и чуть «помяты» волной, чтобы вершины были живыми; часть деталей размножена)"""
    os.makedirs(dst, exist_ok=True); rn = np.random.default_rng(1); t = time.time(); tot = ni = 0; files = sorted(glob.glob(os.path.join(src, 'fig*.pkl')))
    if len(glob.glob(os.path.join(dst, 'fig*.pkl'))) == len(files): return dst
    def dense(V, F):
        m = Manifold(Mesh(np.asarray(V, np.float32), np.asarray(F, np.uint32)))
        if m.status() != m3.Error.NoError or m.is_empty(): return V, F
        g = m.refine(2).to_mesh(); P = np.asarray(g.vert_properties)[:, :3].astype(np.float64); s = np.ptp(P, axis=0).max(); w = 2 * np.pi / (s * .45); P += s * .004 * np.stack([np.sin(P[:, 1] * w), np.sin(P[:, 2] * w + 1), np.sin(P[:, 0] * w + 2)], 1); return P.astype(np.float32), np.asarray(g.tri_verts).astype(np.uint32)
    for f in files:
        d = pickle.load(open(f, 'rb'))
        for p in d['parts']:
            if 60 < sum(len(b[1]) for b in p['bodies']) < 9000 and rn.random() < .42: p['bodies'] = [(*dense(V, F), m) if len(F) > 40 else (V, F, m) for V, F, m in p['bodies']]
            tot += sum(len(b[1]) for b in p['bodies'])
        for u, i, T, e in list(d['inst']):
            if rn.random() < .245: A = np.array(T, float); A[:3, 3] += rn.uniform(-160, 160, 3); d['inst'].append((u, i, A, e))
        ni += len(d['inst']); pickle.dump(d, open(os.path.join(dst, os.path.basename(f)), 'wb'), protocol=5)
    print(f'полный размер: {tot} треугольников, {ni} экземпляров, {time.time() - t:.0f} с'); return dst
BENCH = """const run=async(ms,step)=>{let n=0,t0=performance.now(),last=t0,w=0;while(performance.now()-t0<ms){await new Promise(r=>requestAnimationFrame(r));const t=performance.now();w=Math.max(w,t-last);last=t;n++;step(n)}return Math.round(n/(performance.now()-t0)*1000)};
const spin=()=>{BUS.CAM.az+=1;BUS.D.moving=performance.now();BUS.dirty()},a=await run(1500,spin),tr=BUS.G.main.tris,inst=BUS.G.main.inst,k=BUS.D.k,d=BUS.CAM.d;BUS.CAM.d*=.35;const b=await run(1200,spin);BUS.CAM.d=d;const E=document.querySelector('#ex'),c=await run(1500,n=>{E.value=50-50*Math.cos(n/25);E.dispatchEvent(new Event('input'))});E.value=0;E.dispatchEvent(new Event('input'));const X=document.querySelector('#exW');X.value='ex';X.dispatchEvent(new Event('change'));const p=await run(1500,n=>{E.value=100-100*Math.cos(n/25);E.dispatchEvent(new Event('input'))});E.value=0;E.dispatchEvent(new Event('input'));X.value='sep';X.dispatchEvent(new Event('change'));BUS.look(0,0);return {a,b,c,p,tr:Math.round(tr),inst,k:+k.toFixed(2)}"""
def browser(srcdir, dst, res, exe=None, igpu=False):
    from PIL import Image, ImageChops, ImageStat
    srv = http.server.ThreadingHTTPServer(('127.0.0.1', 0), functools.partial(Quiet, directory=dst)); threading.Thread(target=srv.serve_forever, daemon=True).start(); url = f'http://127.0.0.1:{srv.server_address[1]}/index.html'
    try: b = Browser(os.path.join(W, 'prof'), (1600, 900), exe, () if igpu else ('--force_high_performance_gpu',))
    except Exception as e: srv.shutdown(); print('  —    проверки в браузере пропущены:', e); return
    pic = lambda n: Image.open(b.shot(os.path.join(W, f'shot_{n}.png'))).convert('RGB')
    stage = lambda im, q=1: im.crop([int(v * q) for v in b.js("const r=document.querySelector('#stage').getBoundingClientRect();return [r.left,r.top,r.right,r.bottom]")])
    diff = lambda p, q: sum(ImageStat.Stat(ImageChops.difference(p, q)).mean) / 3
    def do(js, sec=.9): r = b.js(js); b.wait(sec); b.still(); return r             # выполнить и дождаться конца движения
    def sheet_(L, cols, name, gap=8, k=1):
        w, h = L[0].size; s = Image.new('RGB', (w * cols + gap * (cols - 1), (h + gap) * ((len(L) + cols - 1) // cols) - gap), (110, 110, 110)); [s.paste(x, ((i % cols) * (w + gap), (i // cols) * (h + gap))) for i, x in enumerate(L)]
        (s if k == 1 else s.resize((int(s.width * k), int(s.height * k)), Image.LANCZOS)).save(os.path.join(PREV, name))
    TOOL = lambda t: f"[...document.querySelectorAll('#card .tl')].find(x=>x.textContent.includes('{t}'))"
    COUNT = "const k=[0,0,0];for(let i=0;BUS.inst(i).row!==undefined;i++)k[BUS.inst(i).cls]++;return k"
    try:
        # — загрузка и скорость —
        b.theme('light'); t = b.go(url); b.still(); r = b.js("const g=BUS.G.gl,d=g.getExtension('WEBGL_debug_renderer_info');let c=0,n=0,z=0;for(let r=0;r<BUS.rows.fig.length;r++){n+=BUS.qty(r);z+=BUS.count(r);if(BUS.rows.q[r]&&BUS.count(r))c++}return {gpu:d?g.getParameter(d.UNMASKED_RENDERER_WEBGL):'?',multi:BUS.G.multi,n,c,z,parts:BUS.meta.parts.length,full:document.querySelector('#bFull .w').textContent}")
        print(f"  видеокарта: {r['gpu'][:70]}, multi-draw {'есть' if r['multi'] else 'нет'}"); check('страница загружена', True, f"{t:.1f} с, «{r['full']}»"); check('детали, части и строки те же, что в упаковке', (r['n'], r['z'], r['parts'], r['c']) == (res['inst'], res['pieces'], res['parts'], res['built']), f"деталей {r['n']}, частей {r['z']}, видов частей {r['parts']}, строк {r['c']}")
        b.wait(.6); b.still(); whole = pic('whole'); f = b.js(BENCH); b.wait(.3); b.still(); soft = re.search('SwiftShader|Basic Render|llvmpipe', r['gpu']); line = f"вращение {f['a']}, вблизи {f['b']}, разнос {f['c']}, разборка на части {f['p']} кадр/с; в кадре {f['tr']} треугольников, {f['inst']} экземпляров, разрешение в движении ×{f['k']}"
        print('  ' + line) if soft else check('60 кадр/с при вращении', f['a'] >= 57, line); check('после вращения и разноса кадр повторяется', (d := diff(stage(whole), stage(pic('again')))) < 1, f'отличие {d:.3f} из 255 (мягкие тени набираются случайными направлениями)')
        r = do("document.querySelector('#oShade').click();return 1", .3); d = diff(stage(whole), stage(pic('flat'))); do("document.querySelector('#oShade').click()", .3); check('мягкие тени есть и выключаются', d > 1.5, f'отличие кадра {d:.1f}')
        # — рисунок для подробных проверок: побольше деталей, но не весь кузов —
        n = b.js("const L=[...BUS.FIG.values()].filter(f=>f.inst>20&&f.inst<400&&f.box&&f.box.r<900);L.sort((a,b)=>b.built-a.built);return (L[0]||[...BUS.FIG.values()].find(f=>f.inst)).n"); do(f'BUS.openFig({n})')
        r = b.js('return [BUS.S.iso&&BUS.S.iso.f,BUS.LAB.L.length,location.hash,document.querySelectorAll("#fig tbody tr").length,BUS.FIG.get(BUS.S.cur).rows.length]'); check(f'рисунок {n} открыт отдельно, таблица полная', r[0] == n and r[2] == f'#f{n}' and r[3] == r[4], f'{r[3]} строк'); check('номера позиций расставлены', r[1] > 3, f'{r[1]} подписей')
        q = b.js("""const L=BUS.LAB.L,R=[],s=document.querySelector('#stage').getBoundingClientRect(),K=['#note','#cube','#nav'].map(q=>document.querySelector(q).getBoundingClientRect());for(let i=0;i<L.length;i++){const a=L[i];for(let j=0;j<i;j++){const c=L[j];if(Math.abs(a.bx-c.bx)<(a.w+c.w)/2&&Math.abs(a.by-c.by)<(a.h+c.h)/2)R.push(a.t+'/'+c.t)}
            for(const k of K)if(k.width&&Math.abs(a.bx+s.left-(k.left+k.right)/2)<(a.w+k.width)/2&&Math.abs(a.by+s.top-(k.top+k.bottom)/2)<(a.h+k.height)/2)R.push(a.t+'/кнопки')}return R"""); check('подписи не перекрывают друг друга и кнопки', len(q) <= 1, q or '')
        b.js("document.querySelector('#fig').scrollTop=400"); b.wait(.1); r = b.js("const h=document.querySelector('#fig th').getBoundingClientRect(),f=document.querySelector('#fig').getBoundingClientRect();return h.top-f.top"); check('шапка таблицы прилипает без щели', abs(r) < 1.5, f'{r:.1f} px'); b.js("document.querySelector('#fig').scrollTop=0")
        # — щелчки по видимым деталям —
        P = b.js("""BUS.S.labels=false;const m=BUS.G.map(BUS.view(BUS.G.w,BUS.G.h),500),{w,h,a}=m,A=new Map(),s=document.querySelector('#stage').getBoundingClientRect();
            for(let y=2;y<h-2;y++)for(let x=2;x<w-2;x++){const p=(y*w+x)*4,i=a[p];if(!i)continue;let ok=1;for(const d of [4,-4,w*4,-w*4,w*4+4,-w*4-4])if(a[p+d]!==i)ok=0;if(ok&&!A.has(i))A.set(i,[(x+.5)/w*s.width+s.left,s.bottom-(y+.5)/h*s.height,i-1])}
            const s2=document.querySelector('#note').getBoundingClientRect(),v=[...A.values()].filter(p=>!(p[0]<s2.right+4&&p[1]<s2.bottom+4)&&!(p[0]>s.right-110&&p[1]<s.top+150)),out=[];for(let k=0;k<Math.min(12,v.length);k++)out.push(v[Math.floor(k*v.length/Math.min(12,v.length))]);BUS.dirty();return out"""); b.still(); good = 0
        for x, y, i in P: b.click(x, y); b.wait(.05); s = b.js("const S=BUS.S,o=BUS.inst(S.sel>=0?S.sel:0),p=S.key>=0,N=BUS.rows.name[S.row],C=BUS.rows.code[S.row],c=document.querySelector('#card .code').textContent;return [S.sel,S.row,o.row,document.querySelector('#card h2')?.textContent===(p?o.name:N)?N:'',N,document.querySelector('#fig tr.on .t')?.firstChild.textContent,p?c.includes(N)&&c.includes(C):c===C]"); good += s[0] == i and s[1] == s[2] and s[3] == s[4] == s[5] and s[6]
        check('щелчок по детали → карточка и строка таблицы', good == len(P) > 0, f'{good} из {len(P)}')
        r = b.js("const T=[...document.querySelectorAll('#fig tbody tr:not(.sk):not(.no):not(.na)')];let ok=0;for(const t of T.slice(0,15)){t.click();let c=0;const r=BUS.S.row;for(let i=BUS.first(r);i<BUS.first(r)+BUS.count(r);i++)c+=BUS.inst(i).sel;if(c===BUS.count(r)&&t.classList.contains('on'))ok++}return [ok,Math.min(15,T.length)]"); check('строка таблицы → подсвечены все её детали', r[0] == r[1] > 0, f'{r[0]} из {r[1]}')
        # — действия в карточке: отдельно, скрыть, прозрачно —
        row = b.js("return BUS.S.row"); r1 = do(f"{TOOL('Отдельно')}.click()") or b.js(COUNT); q = b.js(f'return BUS.count({row})'); do(f"{TOOL('Отдельно')}.click()"); check('«Отдельно» оставляет одну строку и возвращает рисунок', r1[1] == q and b.js(f'return BUS.S.iso.f') == n, f'{r1[1]} шт.')
        k0 = b.js(COUNT); b.js(f"{TOOL('Скрыть')}.click()"); k1 = b.js(COUNT); b.js(f"{TOOL('Вернуть')}.click()"); b.js(f"{TOOL('Прозрачно')}.click()"); k2 = b.js(COUNT); note = b.js("return document.querySelector('#note').textContent"); b.js("[...document.querySelectorAll('#note button')].find(x=>x.textContent==='Вернуть').click()"); k3 = b.js(COUNT); check('«Скрыть», «Прозрачно» и «Вернуть»', k1[1] == k0[1] - q and k2[2] == q and k3 == k0, f'{k0} → {k1}, {k2} → {k3}; «{note}»')
        # — разнос —
        MOVE = """const E=document.querySelector('#ex'),set=v=>{E.value=v;E.dispatchEvent(new Event('input'));BUS.settle()},I=[];for(let i=0;BUS.inst(i).row!==undefined;i+=STEP)if(USE(i))I.push(i);set(0);const a=I.map(i=>BUS.inst(i));set(100);const c=I.map(i=>BUS.inst(i));set(0);let m=0,u=0;I.forEach((_,k)=>{const v=VEC(I[k],a[k]);if(Math.hypot(...v)>1)u++;for(let j=0;j<3;j++)m=Math.max(m,Math.abs(c[k].c[j]-a[k].c[j]-v[j]))});return [m,u,I.length]"""
        r = b.js(MOVE.replace('STEP', '1').replace('USE(i)', f'BUS.rows.fig[BUS.inst(i).row]==={n}').replace('VEC(I[k],a[k])', 'a[k].e')); check('«Разнести детали» двигает детали ровно на вектор выноса', r[0] < .05, f'{r[1]} из {r[2]} деталей с выносом, расхождение {r[0]:.3f} мм')
        do("BUS.whole();document.querySelector('#card .ib').click()"); r = b.js(MOVE.replace('STEP', '7').replace('USE(i)', '1').replace('VEC(I[k],a[k])', 'BUS.FIG.get(BUS.rows.fig[a[k].row]).off')); check('«Разнести узлы» двигает рисунки целиком', r[0] < .05 and r[1] > 0, f'{r[1]} из {r[2]}, расхождение {r[0]:.3f} мм')
        # — поиск: как печатает человек —
        b.js("BUS.S.labels=true"); u = b.js("const R=BUS.rows,L=[];for(let r=0;r<R.fig.length;r++)if(BUS.count(r)&&R.code[r].length>7&&/^\\d+$/.test(R.pos[r]))L.push(r);return [L[Math.floor(L.length*.3)],L[Math.floor(L.length*.8)]].map(r=>[r,R.code[r],[...BUS.uidRow].find(x=>x[1]===r)[0],R.fig[r],R.pos[r]])"); good = 0
        for r, code, uid, fg, ps in u:
            for text, ok in ((code, 'BUS.rows.code[BUS.S.row]===' + json.dumps(code)), (uid, f'BUS.S.row==={r}'), (f'рис {fg} поз {ps}', f'BUS.rows.fig[BUS.S.row]==={fg}&&BUS.rows.pos[BUS.S.row]==={json.dumps(ps)}')):
                b.js("const q=document.querySelector('#q');q.value='';q.focus()"); b.cmd('Input.insertText', text=text); b.wait(.25); b.key('Enter'); b.wait(.1); good += b.js(f"return BUS.S.row>=0&&({ok})")
        check('поиск по обозначению, номеру строки, рисунку и позиции', good == 6, f'{good} из 6'); r = b.js("const s=BUS.search('болт м10');return s.R.length&&s.R.slice(0,20).every(r=>/болт/i.test(BUS.rows.name[r]))"); check('поиск по наименованию латиницей и кириллицей', r and b.js("return BUS.search('болт м10').R.length===BUS.search('болт m10').R.length"))
        # — сборка и её части: наведение, щелчки, список, «Разобрать», вторая ступень ползунка, поиск —
        do("BUS.whole();document.querySelector('#card .ib')?.click()"); A = b.js("const B={n:0};for(let r=0;r<BUS.rows.fig.length;r++){if(!BUS.count(r))continue;const a=BUS.inst(BUS.first(r)).asm,L=BUS.parts(a);const n=L.filter(g=>!g.auto).length;if(n>B.n&&L.some(g=>g.n>1))Object.assign(B,{n,r,a,fig:BUS.rows.fig[r],one:L.find(g=>g.n===1).key,many:L.find(g=>g.n>1)})}return B")
        if check('в данных есть сборка с именами частей', A['n'] > 1, A['n'] > 1 and f"{A['fig']}, частей с разными именами {A['n']}"):
            ar, aa, G = A['r'], A['a'], A['many']; AT = "const [f,e]=BUS.range(%d),s=document.querySelector('#stage').getBoundingClientRect(),K=document.querySelector('#note').getBoundingClientRect(),m=BUS.G.map(BUS.view(BUS.G.w,BUS.G.h),500),{w,h,a}=m;BUS.dirty();for(let i=f;i<e;i++)for(let y=2;y<h-2;y++)for(let x=2;x<w-2;x++){const p=(y*w+x)*4;if(a[p]!==i+1||a[p+4]!==i+1||a[p-4]!==i+1||a[p+w*4]!==i+1||a[p-w*4]!==i+1)continue;const X=(x+.5)/w*s.width+s.left,Y=s.bottom-(y+.5)/h*s.height;if(X<K.right+4&&Y<K.bottom+4)continue;return [X,Y,i]}" % aa
            do(f"BUS.select({ar},-1,{{asm:{aa}}});{TOOL('Отдельно')}.click()"); r = b.js(COUNT); q = b.js(f'return BUS.range({aa})'); check('«Отдельно» у сборки оставляет одну её', r[1] == q[1] - q[0], f'{r[1]} частей'); x, y, i = b.js(AT)
            b.mouse('mouseMoved', x, y, 'none'); b.wait(.3); b.still(); r = b.js(f"const t=document.querySelector('#tip'),o=BUS.inst({i});return [!t.hidden,t.querySelector('b')?.textContent===o.name,t.textContent.includes('в составе: '+BUS.rows.name[{ar}]),BUS.S.hovI,o.name]"); check('подсказка: имя части и «в составе…»', r[0] and r[1] and r[2] and r[3] == i, r[4])
            b.click(x, y); b.wait(.5); r1 = b.js("return [BUS.S.sel,BUS.S.key>=0,document.querySelector('#card h2').textContent,!!document.querySelector('#bUp')]"); b.click(x, y); b.wait(.1); r2 = b.js("return [BUS.S.sel,BUS.S.key,BUS.S.asm,document.querySelector('#card h2').textContent===BUS.rows.name[BUS.S.row]]"); check('щелчок — часть, ещё щелчок — вся сборка', r1 == [i, True, r[4], True] and r2 == [-1, -1, aa, True], r1)
            r = b.js(f"const L=[...document.querySelectorAll('.pl button')],t=L.find(x=>x.textContent.includes('×{G['n']}'));t.click();let c=0;for(let i=0;BUS.inst(i).row!==undefined;i++)c+=BUS.inst(i).sel;return [L.length,BUS.parts({aa}).length,c,BUS.S.key]"); check('список частей: щелчок по имени выбирает все одинаковые', r[0] == min(r[1], r[0]) and r[2] == G['n'] and r[3] == G['key'], f"«{G['t']}» ×{r[2]}")
            k0 = b.js(COUNT); b.js(f"{TOOL('Скрыть')}.click()"); k1 = b.js(COUNT); b.js(f"{TOOL('Вернуть')}.click()"); k2 = b.js(COUNT); do(f"{TOOL('Отдельно')}.click()"); k3 = b.js(COUNT); do(f"{TOOL('Отдельно')}.click();document.querySelector('#bUp').click()"); check('часть скрывается и показывается отдельно', k1[1] == k0[1] - G['n'] and k2 == k0 and k3[1] == G['n'], f'{k0[1]} → {k1[1]}, отдельно {k3[1]}'); do('BUS.whole()')
            SHIFT = "const I=[];for(let i=0;BUS.inst(i).row!==undefined;i++)I.push(BUS.inst(i).c);window.C0=I"; b.js(SHIFT); do("document.querySelector('#bApart').click()", 1.2); r = b.js(f"let m=0,o=0,u=0;const [f,e]=BUS.range({aa});C0.forEach((c,i)=>{{const p=BUS.inst(i),v=i>=f&&i<e?p.x:[0,0,0];if(i>=f&&i<e&&Math.hypot(...v)>1)u++;for(let j=0;j<3;j++)m=Math.max(m,Math.abs(p.c[j]-c[j]-v[j]))}});return [m,u,document.querySelector('#bApart').textContent,document.querySelector('#note').textContent]"); check('«Разобрать» двигает только части этой сборки и ровно на их вынос', r[0] < .05 and r[1] > 1 and r[2] == 'Собрать', f'сдвинулось {r[1]}, расхождение {r[0]:.3f} мм; «{r[3]}»'); r = b.js(f"const V=BUS.view(BUS.G.w,BUS.G.h),[f,e]=BUS.range({aa}),n=o=>{{const a=BUS.G.map(V,300,o).a;let k=0;for(let p=0;p<a.length;p+=4)if(a[p]>f&&a[p]<=e)k++;return k}};const k=n([0,1]);BUS.dirty();return [k,BUS.S.focus]"); check('разобранную сборку не закрывают соседи', r[0] > 50, f'точек {r[0]}, прозрачность соседей {r[1]}'); apart = pic('apart')
            do("document.querySelector('#bApart').click()", 1.2); r = b.js("let m=0;C0.forEach((c,i)=>{const p=BUS.inst(i);for(let j=0;j<3;j++)m=Math.max(m,Math.abs(p.c[j]-c[j]))});return m"); check('«Собрать» возвращает части на место', r < .05, f'{r:.3f} мм')
            do(f"BUS.openFig({A['fig']})"); r = b.js(f"const E=document.querySelector('#ex'),set=v=>{{E.value=v;E.dispatchEvent(new Event('input'));BUS.settle()}},I=[];for(let i=0;BUS.inst(i).row!==undefined;i++)if(BUS.rows.fig[BUS.inst(i).row]==={A['fig']})I.push(i);set(0);const a=I.map(i=>BUS.inst(i));let m=0;for(const [v,k,q] of [[100,1,0],[150,1.25,.5],[200,1.5,1]]){{set(v);I.forEach((i,n)=>{{const p=BUS.inst(i);for(let j=0;j<3;j++)m=Math.max(m,Math.abs(p.c[j]-a[n].c[j]-p.e[j]*k-p.x[j]*q))}})}}return [m,document.querySelector('#exW').selectedOptions[0].textContent+' '+document.querySelector('#exO').textContent,E.max]"); check('вторая половина ползунка разбирает сборки', r[0] < .05 and r[1].startswith('части') and r[2] == '200', f'расхождение {r[0]:.3f} мм, «{r[1]}»'); b.wait(.3); b.still(); stage2 = pic('stage2')
            r = b.js(f"BUS.select({ar},-1,{{asm:{aa}}});const E=document.querySelector('#ex'),set=v=>{{E.value=v;E.dispatchEvent(new Event('input'));BUS.settle();return document.querySelector('#bApart').textContent}};return [set(200),BUS.D.raw,set(100),BUS.D.raw,set(200)]"); check('кнопка и заливка следуют за ползунком', r == ['Собрать', True, 'Разобрать', False, 'Собрать'], ' → '.join(map(str, r)))
            r = b.js(f"const [f,e]=BUS.range({aa}),lo=[1e9,1e9,1e9],hi=[-1e9,-1e9,-1e9];let m=0;for(let i=f;i<e;i++)m+=BUS.meta.parts[BUS.inst(i).part][8];const d=document.querySelector('#card dl').textContent;return [m,d]"); check('в карточке сборки есть масса и размеры', 'Масса' in r[1] and 'Размеры' in r[1])
            b.js("const q=document.querySelector('#q');q.value='';q.focus()"); b.cmd('Input.insertText', text=G['t'].lower()); b.wait(.3); r = b.js("const L=[...document.querySelectorAll('#hits .hit')].filter(x=>x.textContent.includes('в составе'));L[0]?.click();return L.length"); b.wait(.9); b.still(); q = b.js("let bad=0,n=0;const I=new Map();for(let i=0;BUS.inst(i).row!==undefined;i++){const p=BUS.inst(i);I.set(p.asm+'|'+p.key,p.name)}for(let k=0;k<BUS.meta.names.length;k+=1+(BUS.meta.names.length>>5)){const t=BUS.meta.names[k];if(!t[0]||t[1])continue;for(const x of BUS.search(t[0]).P.slice(0,40)){n++;if(I.get(x.a+'|'+x.key)!==x.name)bad++}}return [bad,n]"); check('найденная часть есть именно в той детали, на которую ведёт поиск', q[0] == 0 and q[1] > 0, f'{q[1]} находок'); check('поиск находит части по имени', r > 0 and b.js("return BUS.S.key>=0&&document.querySelector('#card h2').textContent") == G['t'], f"«{G['t']}»: {r}"); sheet_([apart, stage2], 2, 'kit_web_6.png'); do("BUS.whole();document.querySelector('#card .ib').click()")
        # — такие же, место в машине, рентген, срез —
        r = do("const m=new Map(),R=BUS.rows;for(let r=0;r<R.fig.length;r++)if(BUS.count(r)){const k=R.name[r]+'|'+R.code[r];m.has(k)?m.get(k).push(r):m.set(k,[r])}const L=[...m.values()].sort((a,b)=>b.length-a.length)[0];BUS.select(L[0]);BUS.sameAs(L[0]);let c=0,g=0;for(let i=0;BUS.inst(i).row!==undefined;i++){const o=BUS.inst(i);if(o.cls===1){c++;if(!L.includes(o.row))g++}}return [c,g,L.reduce((a,r)=>a+BUS.count(r),0),L.length,R.name[L[0]]]", 1); check('«Такие же» оставляет сплошными только их', r[0] == r[2] and r[1] == 0, f'«{r[4]}», {r[0]} шт. в {r[3]} строках'); same = pic('same')
        r = b.js("const d=BUS.LAB.dots,s=document.querySelector('#stage').getBoundingClientRect(),x=d[d.length>>1];return x&&[x[1]+s.left,x[2]+s.top,d.map(q=>q[0])]")
        if r: b.click(r[0], r[1]); b.wait(.9); b.still(); check('щелчок по кружку подлетает к этой детали', b.js('const S=BUS.S;return S.sel>=0?S.sel:BUS.range(S.asm)[1]-1') in r[2] and b.js('return BUS.CAM.d<BUS.SC.fit*.5'), f'кружков {len(r[2])}')
        r = do(f"BUS.whole();BUS.openIn({n},true)", 1) or b.js(COUNT); check('«В машине»: узел сплошной, кузов вокруг прозрачный', r[1] == b.js(f'return BUS.FIG.get({n}).inst') and r[2] > 0, f'{r[1]} и {r[2]}'); place = pic('place')
        do("BUS.whole();BUS.setMode('xray')"); r = b.js("const k=[0,0,0];let bad=0;for(let i=0;BUS.inst(i).row!==undefined;i++){const o=BUS.inst(i),f=BUS.FIG.get(BUS.rows.fig[o.row]);k[o.cls]++;if((o.cls===2)!==!!(f.shell&&f.n!==BUS.S.cur))bad++}return [k,bad]"); check('рентген: прозрачен только кузов', r[1] == 0 and (r[0][2] > 0 or not b.js('return [...BUS.FIG.values()].some(f=>f.shell&&f.inst)')), f'прозрачных {r[0][2]}, сплошных {r[0][1]}'); xr = pic('xray')
        do("BUS.setMode('solid');BUS.setCut(1);BUS.look(0)"); r = b.js("const c=BUS.S.cut;let n=0,m=-1e9;for(let y=60;y<BUS.STAGE.h-20;y+=37)for(let x=20;x<BUS.STAGE.w-20;x+=41){const h=BUS.pickAt(x,y);if(h){n++;m=Math.max(m,c.s*(h.p[1]-c.p))}}return [n,m]"); check('срез: выбирается только оставшаяся половина', r[0] > 10 and r[1] < .5, f'{r[0]} точек, за плоскостью не дальше {r[1]:.2f} мм'); cut = pic('cut'); b.js("BUS.setCut(null)")
        do(f"location.hash='#f{n}'"); r1 = b.js('return BUS.S.iso&&BUS.S.iso.f'); uid = u[0][2]; do(f"location.hash='#{uid.replace('.', '-')}'"); check('ссылки #f… и #рисунок-строка', r1 == n and b.js('return BUS.S.row') == u[0][0])
        # — подлёт к деталям внутри машины: закрытая деталь становится видна —
        do("BUS.setMode('solid');BUS.whole()"); R = b.js("const L=[];for(let r=0;r<BUS.rows.fig.length;r++)if(BUS.count(r)&&BUS.count(r)<9)L.push(r);return Array.from({length:8},(_,k)=>L[Math.floor((k+.5)*L.length/8)])"); seen = []; lev = []
        for r in R: do(f"BUS.select({r},-1,{{fly:true}})", .8); q = b.js(f"const m=BUS.G.map(BUS.view(BUS.G.w,BUS.G.h),400,[0]),a=BUS.first({r})+1,z=a+BUS.count({r}),F=(A)=>{{let k=0;for(let p=0;p<A.length;p+=4)if(A[p]>=a&&A[p]<z)k++;return k}},k=F(m.a)||F(BUS.G.map(BUS.view(BUS.G.w,BUS.G.h),400).a);BUS.dirty();return [k||BUS.LAB.dots.length,BUS.S.focus]"); seen.append(q[0]); lev.append(q[1])                # мелочь, разбросанную по машине, показывают кружки
        do("document.querySelector('#card .ib').click()"); check('подлёт: деталь видна, даже если стоит внутри', min(seen) > 0 and b.js('return BUS.S.focus') == 0, f'точек на экране {seen}, прозрачность остального {lev}')
        # — дерево: система → рисунок → строка —
        r = b.js(f"""const g=BUS.FIG.get({n}).g;if(!g.el.classList.contains('open'))g.b.click();document.querySelector('[aria-controls="r{n}"]').click();const L=[...document.querySelectorAll('#r{n} li:not(.none)')],w=BUS.FIG.get({n}).rows.filter(r=>BUS.count(r));L[2].querySelector('.a').click();const ok=BUS.S.row===w[2]&&L[2].classList.contains('on');L[3].querySelector('.eye').click();const hid=BUS.inst(BUS.first(w[3])).cls===0;L[3].querySelector('.eye').click();return [L.length,w.length,ok,hid,BUS.inst(BUS.first(w[3])).cls>0]"""); check('дерево: строки рисунка, выбор и «глаз»', r[0] == r[1] and r[2] and r[3] and r[4], r); do("document.querySelector('#card .ib').click()")
        # — ракурсы: модель целиком в кадре, в том числе после изменения окна —
        IN = "const V=BUS.view(BUS.G.w,BUS.G.h);let bad=0;for(let i=0;BUS.inst(i).row!==undefined;i++){const o=BUS.inst(i);if(!o.cls)continue;const s=BUS.toScreen(V,o.c);if(s[0]<0||s[1]<0||s[0]>V.w||s[1]>V.h)bad++}return bad"
        do("BUS.whole();document.querySelector('#card .ib').click()"); bad = 0
        for k in range(9): b.js(f'BUS.look({k},0)'); bad += b.js(IN)
        do('BUS.look(0,0)', .2); b.size(900, 800); b.wait(.5); b.still(); bad += b.js(IN); b.size(1600, 900); b.wait(.5); b.still(); check('9 ракурсов и смена размера окна: вся машина в кадре', bad == 0, bad or ''); check('консоль чистая', not b.log, b.log[:3] or '')
        # — картинки для глаз —
        do(f'BUS.openFig({n});document.querySelectorAll("#fig tbody tr:not(.sk):not(.no):not(.na)")[6]?.click()'); pic('1').save(os.path.join(PREV, 'kit_web_1.png')); b.theme('dark'); do("BUS.whole();BUS.setMode('xray')"); pic('2').save(os.path.join(PREV, 'kit_web_2.png')); b.theme('light')
        do("BUS.setMode('solid');document.querySelector('#bFull').click();const e=document.querySelector('#ex');e.value=65;e.dispatchEvent(new Event('input'))"); ex = pic('ex'); sheet_([stage(x) for x in (same, place, xr, cut, ex, whole)], 3, 'kit_web_3.png')
        # — запасные пути: без multi-draw; без фоновых потоков и DecompressionStream; с диска; один файл —
        def again(name): b.wait(.6); b.still(); return diff(stage(whole), stage(pic(name)))
        b.go(url + '?nomd'); check('без multi-draw та же картинка', not b.js('return BUS.G.multi') and (d := again('nomd')) < 1, f'отличие {d:.3f} из 255'); k = b.cmd('Page.addScriptToEvaluateOnNewDocument', source='delete window.DecompressionStream;delete window.Worker;')['identifier']; t = b.go(url); check('без потоков и DecompressionStream та же картинка', b.js("return typeof Worker+typeof DecompressionStream") == 'undefinedundefined' and (d := again('old')) < 1, f'{t:.1f} с, отличие {d:.3f}'); b.cmd('Page.removeScriptToEvaluateOnNewDocument', identifier=k)
        t = b.go(pathlib.Path(dst, 'index.html').as_uri()); check('открывается с диска (file://)', (d := again('file')) < 1, f'{t:.1f} с'); t = b.go(pathlib.Path(dst, 'single.html').as_uri()); check('один файл single.html', (d := again('single')) < 1, f"{t:.1f} с, {os.path.getsize(os.path.join(dst, 'single.html')) / 1e6:.1f} МБ")
        k = b.cmd('Page.addScriptToEvaluateOnNewDocument', source="HTMLCanvasElement.prototype.getContext=(g=>function(t,...a){return t==='webgl2'?null:g.call(this,t,...a)})(HTMLCanvasElement.prototype.getContext)")['identifier']; b.go(url, "document.querySelector('#load.err')"); r = b.js("return document.querySelector('#loadT').textContent"); check('без WebGL 2 — понятное сообщение', 'WebGL 2' in r, r[:60] + '…'); b.cmd('Page.removeScriptToEvaluateOnNewDocument', identifier=k); b.log.clear()
        # — плохая связь —
        Quiet.drop = {'g000.js': 2, 'meta.js': 1}; t = b.go(url); check('сбой связи: файл загружается повторно', sum(Quiet.drop.values()) == 0 and (d := again('drop')) < 1, f'{t:.1f} с')
        Quiet.drop = {'g000.js': 99}; b.go(url, "document.querySelector('#load.err')", 20); r = b.js("return [document.querySelector('#loadT').textContent,document.querySelector('#again').hidden]"); check('связи нет совсем: сообщение и кнопка «Повторить»', 'g000.js' in r[0] and not r[1], r[0]); Quiet.drop = {}
        old = os.path.join(W, 'test_old'); pack.main(['--src', srcdir, '--figs', str(n), '--dst', old, '--cache', 'нет', '--quiet']); Quiet.old = {'meta.js': open(os.path.join(old, 'data', 'meta.js'), 'rb').read()}; t = b.go(url); check('старый meta.js из кэша: страница сама берёт новый', b.js('return BUS.meta.parts.length') == res['parts'] and (d := again('old2')) < 1, f'{t:.1f} с'); Quiet.old = {}; b.log.clear()
        # — телефон: стоя и на боку —
        S = []; SMALL_ = "return [document.documentElement.scrollWidth,innerWidth,[...document.querySelectorAll('#bar button,#top button,#bar input,#nav button')].filter(x=>x.offsetParent&&!x.closest('.pop')&&(x.offsetWidth<34||x.offsetHeight<(x.type==='range'?20:28))).map(x=>x.id||x.textContent),[...document.querySelectorAll('#bar>*')].filter(x=>x.offsetParent&&!x.hidden&&x.getBoundingClientRect().right>innerWidth+1).length]"
        for w, h in ((360, 740), (740, 360)):
            b.size(w, h, 2, True); b.go(url); b.wait(.6); b.still(); r = b.js(SMALL_); check(f'телефон {w}×{h}: без горизонтальной прокрутки, кнопки под палец', r[0] <= r[1] and not r[2] and not r[3], r); check(f'телефон {w}×{h}: вся машина в кадре', b.js(IN) == 0)
            if w < h: S.append(pic('m1')); r = b.js("const s=document.querySelector('#stage').getBoundingClientRect();for(let k=0;k<200;k++){const x=20+k*53%(s.width-120),y=60+k*37%(s.height-90),h=BUS.pickAt(x,y);if(h)return [s.left+x,s.top+y,h.i]}"); b.tap(r[0], r[1]); b.wait(.5); check('телефон: касание выбирает деталь', b.js('return BUS.S.sel') == r[2]); b.still(); S.append(pic('m2')); z = b.js('return BUS.CAM.d'); b.pinch(180, 200, 60, 140); check('телефон: щипок приближает', b.js('return BUS.CAM.d') < z * .7); do(f'BUS.openFig({n})'); S.append(pic('m3')); b.js("document.querySelector('#bTree').click()"); b.wait(.3); S.append(pic('m4'))
            else: do(f'BUS.openFig({n})'); side = pic('m5')
        sheet_(S, 4, 'kit_web_4.png', 32); side.save(os.path.join(PREV, 'kit_web_5.png')); check('телефон: консоль чистая', not b.log, b.log[:3] or '')
    finally:
        b.close(); srv.shutdown(); srv.server_close(); [os.remove(f) for f in glob.glob(os.path.join(W, 'shot_*.png'))]

if __name__ == '__main__':
    a = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    for k in ('all', 'full', 'new', 'keep', 'no-browser', 'only-browser', 'igpu'): a.add_argument('--' + k, action='store_true')
    a.add_argument('--src', default=''); a.add_argument('--exe', default=None); x = a.parse_args(); T0 = time.time(); every = x.all or x.full
    figs = [] if x.src else sorted(REG) if every else SMALL; src = x.src or mock(figs, x.new); dst = os.path.join(W, 'test')
    if x.full: src = heavy(src, os.path.join(W, 'full'))
    if not x.only_browser: print('— геометрия'); M = solids(src, set(figs)); split_check(src, set(figs))
    print('— упаковка'); res = pack.main(['--src', src, '--dst', dst, '--cache', os.path.join(W, f"cache_{'full' if x.full else 'src' if x.src else 'test'}.pkl"), '--single', os.path.join(dst, 'single.html')] + (['--figs', ','.join(map(str, figs))] if figs else []))
    check('без замечаний; весь набор ≤ 45 МБ, каждый файл ≤ 15 МБ', not res['warn'] and res['bytes'] <= pack.MAX_ALL and res['max'] <= pack.MAX_FILE, res['warn'][:2] or f"{res['bytes'] / 1e6:.2f} МБ в {res['files']} файлах, самый большой {res['max'] / 1e6:.2f} МБ")
    if not x.only_browser: rn = random.Random(5); roundtrip(M if len(M) <= 400 else rn.sample(M, 400), os.path.join(B, 'web', 'app.js'))
    if not x.no_browser: print('— браузер'); browser(src, dst, res, x.exe, x.igpu)
    if not x.keep: [shutil.rmtree(d, ignore_errors=True) for d in (dst, os.path.join(W, 'test_old'))]
    print(f"{'ВСЁ СОШЛОСЬ' if not BAD else 'НЕ СОШЛОСЬ: ' + '; '.join(BAD)} — {time.time() - T0:.0f} с, картинки: {os.path.join(PREV, 'kit_web_1…6.png')}"); sys.exit(1 if BAD else 0)
