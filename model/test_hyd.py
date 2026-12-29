"""test_hyd.py — проверка hyd.py: python test_hyd.py [группа … | sweep] [--noimg]  (без аргументов — все листы; sweep — прогон ~1700 вариантов по рядам размеров, ≈50 с; docs — примеры из docs/hyd.md)
строит варианты каждой функции, проверяет замкнутость/объём/прокси/рамки, печатает треугольники и время, собирает листы prev/kit_hyd_N.png"""
import sys,os,time; H=os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0,H)
for q in (sys.stdout,sys.stderr):
    if hasattr(q,'reconfigure'): q.reconfigure(encoding='utf-8',errors='replace')      # вывод в файл на Windows
import numpy as np
from hyd import *
import hyd
BAD=[]
def parts_of(x):
    """детали из результата: Part | Manifold | словарь"""
    if isinstance(x,dict):
        if isinstance(x.get('part'),Part): return [x['part']]
        out=[]
        for v in x.values():
            if isinstance(v,Part): out.append(v)
            elif isinstance(v,tuple) and isinstance(v[0],Part): out+=[v[0].tf(T) for T in v[1]]
        return out
    if isinstance(x,(list,tuple)): return [q for y in x for q in parts_of(y)]
    return [as_part(x)]
def check(name,f):
    t=time.perf_counter(); r=f(); P=parts_of(r); 
    for p in P:
        for b,m in p.bodies: b.volume()
    dt=time.perf_counter()-t; tri=sum(p.tris() for p in P); lo=0; note=[]
    for p in P:
        for L,w in((p.bodies,'тело'),(p.low or [],'low'),([(p.proxy,'-')] if p.proxy is not None else [],'прокси')):
            for b,m in L:
                if b.status()!=m3.Error.NoError or not b.volume()>0: BAD.append((name,w,m,str(b.status()),b.volume())); note.append(f'ПЛОХО {w} {b.status()} V={b.volume():.2f}')
        lo+=sum(b.num_tri() for b,_ in (p.low or []))
        a,b=p.bbox()
        if p.proxy is not None:
            c=np.array(p.proxy.bounding_box()); 
            if (np.abs(np.r_[a,b]-c)>1.5+.03*np.abs(b-a).max()).any(): note.append(f'габарит прокси {np.round(c,1)}')
        if p.low:
            L=np.array([b_.bounding_box() for b_,_ in p.low]); l=np.r_[L[:,:3].min(0),L[:,3:].max(0)]
            if (np.abs(np.r_[a,b]-l)>2.0+.05*np.abs(b-a).max()).any(): note.append(f'габарит low {np.round(l,1)}')
        for k,v in p.info.items():
            for T in (v if isinstance(v,(list,tuple)) else [v]):
                if isinstance(T,np.ndarray) and T.shape==(4,4) and (abs(np.linalg.det(T[:3,:3])-1)>1e-6 or np.abs(T[:3,:3]@T[:3,:3].T-np.eye(3)).max()>1e-6): BAD.append((name,'рамка',k)); note.append(f'кривая рамка {k}')
    B=np.array([np.r_[p.bbox()] for p in P]); a,b=B[:,:3].min(0),B[:,3:].max(0); inf={k:v for k,v in P[0].info.items() if isinstance(v,(int,float)) and not isinstance(v,bool)}
    if dt>.2: note.append(f'МЕДЛЕННО {dt:.2f} с')
    print(f"{name:34s} тр={tri:6d} low={lo:5d} {dt*1000:6.1f} мс  X[{a[0]:.0f}..{b[0]:.0f}] Y[{a[1]:.0f}..{b[1]:.0f}] Z[{a[2]:.0f}..{b[2]:.0f}] "+' '.join(f'{k}={v:.4g}' for k,v in list(inf.items())[:7])+('   <<< '+'; '.join(note) if note else '')); return P
SC=None
def shot(P,W,Hh,dir=(35,26),only=None,zoom=1.0,ports=True,cut=None,low=False,at=None):
    """картинка одной детали/набора; ports — нарисовать оси рамок (красная X, синяя Z)"""
    global SC
    from gl import Scene
    from PIL import ImageDraw
    if SC is None: SC=Scene((1,1,1))
    sc=SC; sc.items=[]; sc.cache={}; az,el=np.radians(dir); V=np.array([np.cos(el)*np.cos(az),np.cos(el)*np.sin(az),np.sin(el)]); R=np.cross([0,0,1],V); R/=np.linalg.norm(R); U=np.cross(V,R); Q=[]; n=0
    for i,p in enumerate(P):
        for j,(b,m) in enumerate((p.low or p.bodies) if low else p.bodies): v,f=mesh_vf(b); n+=1; sc.add((i,j,n),v,f,m,np.eye(4)[None],[n]); Q.append(v)
    Q=np.vstack(Q); c=(Q.min(0)+Q.max(0))/2; q=(Q-c)@np.stack([R,U],1); a,b=q.min(0),q.max(0); c=c+R*(a[0]+b[0])/2+U*(a[1]+b[1])/2; w,h=b-a; half=max(h/2,w/2*Hh/W)*1.12/zoom
    if at is not None: c=np.asarray(at,float)
    im,_=sc.render(c,R,U,V,half,np.linalg.norm(Q.max(0)-Q.min(0))+20,W,Hh,cut=cut); d=ImageDraw.Draw(im); s=Hh/2/half; pr=lambda x:(W/2+np.dot(x-c,R)*s,Hh/2-np.dot(x-c,U)*s)
    if ports:
        for p in P:
            for k,v in p.info.items():
                for T in (v if isinstance(v,(list,tuple)) else [v]):
                    if isinstance(T,np.ndarray) and T.shape==(4,4):
                        o=T[:3,3]; l=half*.16; d.line((*pr(o),*pr(o+T[:3,0]*l*.5)),fill=(230,40,40),width=1); d.line((*pr(o),*pr(o+T[:3,2]*l)),fill=(30,60,230),width=2)
    L=10**np.floor(np.log10(half*.8)); L=next(m*L for m in(5,2,1) if m*L<=half*.8); d.line((8,Hh-8,8+L*s,Hh-8),fill=(0,0,0),width=2); d.text((10,Hh-22),f'{L:g}',fill=(0,0,0)); return im
def sheet(name,items,cols=5,cell=(300,270)):
    from PIL import Image,ImageDraw,ImageFont
    W,Hh=cell; rows=(len(items)+cols-1)//cols; S=Image.new('RGB',(cols*W,rows*(Hh+18)),(255,255,255)); d=ImageDraw.Draw(S); f=ImageFont.truetype('arial.ttf',12)
    for i,(n,P,o) in enumerate(items): x,y=(i%cols)*W,(i//cols)*(Hh+18); S.paste(shot(P,W,Hh,**o),(x,y+18)); d.text((x+4,y+3),n[:int(W/6)],fill=(0,0,0),font=f); d.rectangle((x,y,x+W-1,y+Hh+17),outline=(200,200,200))
    p=os.path.join(H,'prev',f'kit_hyd_{name}.png'); os.makedirs(os.path.dirname(p),exist_ok=True); S.save(p); print('→',p,S.size)
G={}
def group(n,cols=5,cell=(300,270)):
    def w(f): G[n]=(f,cols,cell); return f
    return w
# ───────────── группы ─────────────
@group('1')
def g1():
    P=route((0,0,0),(0,0,1),(120,60,0),(0,0,1),r=25); yield 'union_nut(16,D=10)',lambda:union_nut(16,D=10),{'dir':(35,-24)}
    yield 'union_nut(22,neck=6)',lambda:union_nut(22,neck=6),{}
    yield 'nipple(10,16)',lambda:nipple(10,16),{'dir':(35,-24)}
    yield 'tube_nut(16,D=10)',lambda:tube_nut(16,D=10),{'dir':(35,-14)}
    yield "ferrule(10)",lambda:ferrule(10),{}
    yield "ferrule(10,kind='cut')",lambda:ferrule(10,kind='cut'),{}
    yield "flare(6)",lambda:flare(6),{'dir':(35,-24)}
    yield "joint('nut',10)",lambda:joint('nut',10),{'dir':(35,-24)}
    yield "joint('male',10)",lambda:joint('male',10),{'dir':(35,-24)}
    yield "joint('flare',6)",lambda:joint('flare',6),{'dir':(35,-24)}
    yield "tube_line(P,10)",lambda:tube_line(P,10),{'dir':(35,-24)}
    yield "tube_line(P,8,ends='male')",lambda:tube_line(P,8,ends='male'),{'dir':(35,-24)}
    yield "tube_line(P,6,ends=('flare',None))",lambda:tube_line(P,6,ends=('flare',None)),{'dir':(35,-24)}
    yield "tube_line(P,14,'banjo'/'bead')",lambda:tube_line(P,14,ends=(('banjo',{'axis':(0,1,0)}),'bead')),{}
    yield "tube_line(P,16,'flange')",lambda:tube_line(P,16,ends=('flange','bead')),{}
@group('2')
def g2():
    yield 'fitting(16)',lambda:fitting(16),{}
    yield 'fitting(22,16)',lambda:fitting(22,16),{}
    yield 'fitting(14,barb=8)',lambda:fitting(14,barb=8),{}
    yield 'fitting(20,16,taper=True)',lambda:fitting(20,16,taper=True),{'dir':(35,-14)}
    yield 'adapter(22,16)',lambda:adapter(22,16),{}
    yield 'adapter(14,22)',lambda:adapter(14,22),{}
    yield 'coupling(16)',lambda:coupling(16),{}
    yield 'coupling(16,round_=True)',lambda:coupling(16,round_=True),{}
    yield 'bulkhead(18,16)',lambda:bulkhead(18,16),{}
    yield 'bulkhead(16,nut=True)',lambda:bulkhead(16,nut=True),{'dir':(35,-14)}
    yield 'elbow(16)',lambda:elbow(16),{}
    yield 'elbow(22,16,a=45)',lambda:elbow(22,16,a=45),{}
    yield "elbow(16,kind='bent')",lambda:elbow(16,kind='bent'),{}
    yield "elbow(16,into=False)",lambda:elbow(16,into=False),{}
    yield "elbow(16,female=True)",lambda:elbow(16,female=True),{}
    yield 'tee(16)',lambda:tee(16),{}
    yield 'tee(16,into=22)',lambda:tee(16,into=22),{}
    yield "tee(16,kind='female')",lambda:tee(16,kind='female'),{}
    yield "tee(12,kind='barb')",lambda:tee(12,kind='barb'),{}
    yield 'cross(16)',lambda:cross(16),{}
@group('3')
def g3():
    yield "plug(16)",lambda:plug(16),{}
    yield "plug(22,magnet=True)",lambda:plug(22,magnet=True),{'dir':(35,-20)}
    yield "plug(16,kind='hexin')",lambda:plug(16,kind='hexin'),{}
    yield "plug(20,'hexin',taper)",lambda:plug(20,kind='hexin',taper=True),{}
    yield "plug(14,'square',taper)",lambda:plug(14,kind='square',taper=True),{}
    yield "plug(16,kind='cap')",lambda:plug(16,kind='cap'),{}
    yield 'banjo(14,10)',lambda:banjo(14,10),{}
    yield "banjo(14,kind='thread')",lambda:banjo(14,10,kind='thread'),{}
    yield "banjo(10,8,kind='barb')",lambda:banjo(10,8,kind='barb'),{}
    yield 'banjo_bolt(14)',lambda:banjo_bolt(14),{'dir':(20,-14)}
    yield 'banjo_set(14,10)',lambda:banjo_set(14,10),{}
    yield 'banjo_set(…,thread,a=60)',lambda:banjo_set(14,10,kind='thread',a=60),{}
@group('4')
def g4():
    P=route((0,0,0),(0,0,1),(170,60,0),(0,0,1),r=55,lead=50); F=flex((0,0,0),(0,0,1),(220,40,30),(0,0,1),L=450); S=route((0,0,0),(1,0,0),(160,0,130),(0,0,-1),r=60,lead=30)
    yield 'hose(P,18)',lambda:hose(P,18),{'dir':(35,-20)}
    yield "hose(flex L=450,'male'/'nut',braid)",lambda:hose(F,20,ends=('male','nut'),braid='textile'),{'dir':(35,-20)}
    yield "hose(P,16,'banjo'/'pipe')",lambda:hose(P,16,ends=(('banjo',{'axis':(0,1,0)}),'pipe')),{}
    yield "hose(P,14,None,braid='steel')",lambda:hose(P,14,ends=None,braid='steel'),{}
    yield 'rad_hose(S,44)',lambda:rad_hose(S,44),{}
    yield 'rad_hose(S,50,38,clamps=True)',lambda:rad_hose(S,50,38,clamps=True),{}
    yield 'bellows_hose(S,40)',lambda:bellows_hose(S,40),{}
    yield 'bellows_hose(L=1200,D=30)',lambda:bellows_hose(route((0,0,0),(1,0,0),(900,300,0),(-1,0,0),r=100),30),{}
    yield "spiral_guard(P,18)",lambda:[hose(P,18,ends=None),spiral_guard(P,18,s0=30,s1=30)],{}
    yield "spiral_guard(…,kind='wire')",lambda:[hose(P,18,ends=None),spiral_guard(P,18,kind='wire',s0=30,s1=60)],{}
    yield 'coil_path + tube_line',lambda:tube_line(coil_path((0,0,0),(300,0,0),D=70,turns=2),12),{}
    yield "route via",lambda:tube_line(route((0,0,0),(0,0,1),(300,200,0),(0,0,1),via=[(0,0,80),(200,0,80),(200,200,120)],r=30),10),{}
@group('5')
def g5():
    yield 'p_clip(12)',lambda:p_clip(12),{}
    yield 'p_clip(16,liner=2)',lambda:p_clip(16,liner=2),{}
    yield 'p_clip(40,w=20,M=8)',lambda:p_clip(40,w=20,M=8),{}
    yield 'clip_multi([10,10])',lambda:clip_multi([10,10]),{}
    yield "clip_multi([12,8],'mid')",lambda:clip_multi([12,8],holes='mid'),{}
    yield "clip_multi([10,10,14],'one')",lambda:clip_multi([10,10,14],holes='one'),{}
    yield 'tube_block([10,10,8,14])',lambda:tube_block([10,10,8,14]),{}
    def blk():
        b=tube_block([10,10,8,14]); H=b.info['H']; h=clip_multi([10,10,8,14],kind='hat',H=H,w=20); return [h,b.tf(Tr(0,0,H/2)),b.tf(Tr(0,0,H/2)@Rx(180))]
    yield "clip_multi(kind='hat')+2 блока",blk,{}
    yield 'grommet(20,12,1.5)',lambda:grommet(20,12,1.5),{}
    yield 'sleeve(18,10,30,slit)',lambda:sleeve(18,10,30,slit=True),{}
    yield 'cable_tie(20)',lambda:cable_tie(20),{}
    yield 'cable_tie(35,tail=0)',lambda:cable_tie(35,tail=0),{}
    def on_tube():
        P=route((0,0,0),(1,0,0),(300,120,0),(0,-1,0),r=50); t=tube_line(P,12); c=p_clip(12); g=cable_tie(12); return [t,c.tf(clip_on(c,P,60,(0,0,1))),c.tf(clip_on(c,t,-60,(0,0,1))),g.tf(clip_on(g,P,frac=.5)),sleeve(18,12,30).tf(clip_on(sleeve(18,12,30),P,120))]
    yield 'clip_on(…) на трубке',on_tube,{}
@group('6',cols=4,cell=(375,320))
def g6():
    yield 'air_tank(246,600)',lambda:air_tank(246,600),{}
    yield "air_tank(200,420,ports=[…])",lambda:air_tank(200,420,[('bot',45,0,22),('bot',45,180,16),('top',0,0,22),('side',120,-60,22),('side',300,-60,14)]),{'dir':(-60,-12)}
    yield 'tank_strap(246)',lambda:tank_strap(246),{}
    yield 'tank_strap(200,pad=3,nuts=True)',lambda:tank_strap(200,pad=3,nuts=True,h=20),{'dir':(120,20)}
    yield 'tank_cradle(246)',lambda:tank_cradle(246),{}
    def asm():
        t=air_tank(246,600); T=frame((-300,0,0),(1,0,0),(0,0,1)); c=tank_cradle(246); s=tank_strap(246,pad=2,h=40,nuts=True); H=c.info['H']; f=[(fitting(22,16)).tf(T@x) for x in t.info['ports']]
        return [t.tf(T)]+[c.tf(Tr(x,0,-H)) for x in(-160,160)]+[s.tf(Tr(x,0,0)@frame((0,0,0),(1,0,0),(0,1,0))@Rz(0)) for x in(-110,110)]+f
    yield 'баллон+ложемент+лента+штуцеры',asm,{}
    yield 'tank_box(900,450,300)',lambda:tank_box(900,450,300),{}
    yield 'tank_box(ribs,straps,ports)',lambda:tank_box(760,460,320,ribs=[-300,0,300],straps=[-160,160],ports=[('top',-60,80,{'D':54,'n':5,'d':5}),('top',60,-90,22),('top',300,120,{'neck':60,'h':45}),('bot',60,0,22),('front',0,90,16)]),{}
    yield 'filler_neck(60)',lambda:filler_neck(60),{}
    yield "filler_neck(50,kind='rad')",lambda:filler_neck(50,30,kind='rad'),{}
    yield "filler_neck(60,70,a=35,'thread')",lambda:filler_neck(60,70,a=35,kind='thread'),{}
    yield "filler_cap(60,chain_=120)",lambda:filler_cap(60,chain_=120),{}
    yield "filler_cap(60) снизу",lambda:filler_cap(60),{'dir':(35,-35)}
    yield "filler_cap(50,'rad')",lambda:filler_cap(50,'rad'),{}
    yield "filler_cap(50,'rad') снизу",lambda:filler_cap(50,'rad'),{'dir':(35,-30)}
    yield "filler_cap(45,'plastic')",lambda:filler_cap(45,'plastic'),{}
    yield "filler_cap(45,'plastic') снизу",lambda:filler_cap(45,'plastic'),{'dir':(35,-35)}
    yield "filler_cap(50,'screw',chain_=точка)",lambda:filler_cap(50,'screw',chain_=(110,20,-40)),{}
    yield "chain link",lambda:chain([(0,0,0),(100,0,0)],2,sag=15),{}
    yield "chain ball",lambda:chain([(0,0,0),(100,0,0)],2,'ball',sag=15),{}
@group('7',cols=5,cell=(300,300))
def g7():
    yield 'drain_cock(14)',lambda:drain_cock(14),{'dir':(50,20)}
    yield "drain_cock(20,'wing',a=90)",lambda:drain_cock(20,kind='wing',a=90),{'dir':(50,20)}
    yield 'hand_valve(20,18)',lambda:hand_valve(20,18),{}
    yield "hand_valve(20,16,kind='tee')",lambda:hand_valve(20,16,kind='tee'),{}
    yield 'drain_valve(22)',lambda:drain_valve(22),{'dir':(35,15)}
    yield 'test_valve(16)',lambda:test_valve(16),{'dir':(-50,25)}
    yield 'test_valve(16,cap=False)',lambda:test_valve(16,cap=False),{}
    yield 'check_valve(16)',lambda:check_valve(16),{}
    yield 'check_valve(22,16,into=False)',lambda:check_valve(22,16,into=False),{}
    yield 'sensor(14)',lambda:sensor(14),{}
    yield "sensor(12,n=2)",lambda:sensor(12,n=2),{}
    yield "sensor(14,kind='blade',n=2)",lambda:sensor(14,kind='blade',n=2),{}
    yield "sensor(16,bulb=(9,25))",lambda:sensor(16,taper=True,bulb=(9,25),mat='brass'),{}
    yield "sensor(18,kind='plug',n=3)",lambda:sensor(18,kind='plug',n=3),{}
    yield "sensor(12,kind='wire',n=2)",lambda:sensor(12,kind='wire',n=2),{}
    yield "sensor(14,kind='drum')",lambda:sensor(14,kind='drum'),{}
    yield 'manometer(60)',lambda:manometer(60),{'dir':(-60,60)}
    yield 'manometer(80,inlets=2) сзади',lambda:manometer(80,inlets=2),{'dir':(-60,-40)}
    yield 'manometer(80,inlets=2)',lambda:manometer(80,inlets=2,value=(.7,.5)),{'dir':(-90,75)}
@group('8',cols=4,cell=(375,300))
def g8():
    P=route((0,0,0),(1,0,0),(300,120,60),(-1,0,0),r=70,lead=60)
    yield 'wire_rope(P,5)',lambda:wire_rope(P,5),{}
    yield 'wire_rope(…,loops)',lambda:wire_rope([(0,0,0),(260,0,0)],6,loops=(True,True)),{}
    yield "cable(P,'eye'/'thread')",lambda:cable(P,7,2),{}
    yield "cable(P,'barrel'/'fork','screw')",lambda:cable(P,7,2,bare=(45,60),ends=('barrel','fork'),stops=('cap','screw')),{}
    yield "cable('ball'/'hook')",lambda:cable(P,6,2,ends=('ball','hook')),{}
    yield "rod_end('fork',10)",lambda:rod_end('fork',10),{}
    yield "rod_end('eye',12)",lambda:rod_end('eye',12),{}
    yield "rod_end('joint',10)",lambda:rod_end('joint',10),{}
    yield "rod_end('ball',14)",lambda:rod_end('ball',14),{'dir':(60,20)}
    yield "rod_end('ball',18,M=30,male=45)",lambda:rod_end('ball',18,M=30,male=45),{'dir':(60,20)}
    yield "tie_rod('fork')",lambda:tie_rod([(0,0,0),(280,0,0)],14,ends='fork',axis=(0,1,0)),{}
    yield "tie_rod('fork'/'ball') с изгибом",lambda:tie_rod([(0,0,0),(120,0,0),(260,60,0)],12,ends=('fork','ball'),d=10,axis=(0,0,1)),{}
FASTK={'bolt','stud','screw','clevis','rivet'}
def mate(name,P,tol=1.6):
    """сопряжение деталей по правилам check.py: недопустимые пересечения и оторванные детали → [замечания]"""
    S=[p.solid() for p in P]; K=[p.info.get('kind','') for p in P]; C=[]; n=len(P); out=[]; par=list(range(n))
    def fd(i):
        while par[i]!=i: i=par[i]
        return i
    for i in range(n):
        for j in range(i):
            a,b=S[i],S[j]; w=None
            for x,k,y,l in((i,K[i],j,K[j]),(j,K[j],i,K[i])):
                if k in FASTK and l not in FASTK: w=(x,y); break
            if w: # стержень крепежа сравнивается по сердцевине 0,72 вокруг своей оси Z (детали здесь ставятся осью вдоль рамки at)
                T=P[w[0]].info.get('_T',np.eye(4)); q=S[w[0]].transform(inv(T)[:3,:4]).scale((.72,.72,.999)).transform(T[:3,:4]); v=(q^S[w[1]]).volume(); th=max(1.5,.01*q.volume())
            else:
                v=(a^b).volume(); th=max(3,.004*min(a.volume(),b.volume()))
                if v>th: v=min(v,(union([q for q,_ in P[i].bodies])^union([q for q,_ in P[j].bodies])).volume())      # упрощённые тела врезались — сверить по настоящим
            if v>th: out.append(f'{K[i]}∩{K[j]} {v:.0f} мм³ (порог {th:.0f})')
            if v>0 or a.min_gap(b,tol)<tol: par[fd(i)]=fd(j)
    g=len({fd(i) for i in range(n)})
    if g>1: out.append(f'разрыв: {g} группы')
    return out
def bz(R,T=np.eye(4)):
    """детали banjo_set как отдельные Part на рамке T"""
    o=[]
    for k in('eye','bolt','washer'):
        for f in R[k][1]: q=R[k][0].tf(T@f); q.info=dict(q.info,_T=T@f); o.append(q)
    return o
@group('9',cols=5,cell=(300,300))
def g9():
    S=dict(cut=(0,-1,0,0),dir=(-90,0),mate=True); up=lambda p,i=0:p.info['ports'][i]
    def j(f,kind='nut',D=10,i=0,**k): T=up(f,i); J=joint(kind,D,**k); return [f]+[x.tf(T) for x in J.values() if isinstance(x,Part)]
    yield 'fitting(16)+гайка+ниппель',lambda:j(fitting(16)),S
    yield 'fitting(12,10)+tube_line Ø6',lambda:(lambda f:[f,tube_line(route(up(f),None,(120,0,90),(-1,0,0),r=20),6,ends=('nut',None),M=10)])(fitting(12,10)),dict(S,at=(0,0,18),zoom=4)
    yield 'elbow+tube_line Ø8',lambda:(lambda f:[f,tube_line(route(up(f),None,(120,0,90),(0,0,-1),r=20),8,ends=('nut',None),M=14)])(elbow(14,14)),dict(S)
    yield 'tee(16)+3 гайки',lambda:(lambda f:[f]+[x.tf(T) for T in f.info['ports'] for x in joint('nut',10).values() if isinstance(x,Part)])(tee(16)),S
    yield 'cross(14)+4 гайки',lambda:(lambda f:[f]+[x.tf(T) for T in f.info['ports'] for x in joint('nut',8).values() if isinstance(x,Part)])(cross(14)),S
    yield "tee(16,'female')+male",lambda:(lambda f:[f]+[x.tf(T) for T in f.info['ports'] for x in joint('male',10).values() if isinstance(x,Part)])(tee(16,kind='female')),S
    yield "coupling(14)+tube_line 'male'",lambda:(lambda f:[f]+[tube_line([T[:3,3],T[:3,3]+T[:3,2]*70],8,ends=('male',None)).tf(I()) for T in f.info['ports']])(coupling(14)),S
    yield 'adapter(22,16)+fitting',lambda:(lambda f:[f,fitting(16).tf(up(f))])(adapter(22,16)),S
    yield 'adapter(27,14)+sensor',lambda:(lambda f:[f,sensor(14).tf(up(f))])(adapter(27,14)),S
    yield 'bulkhead в панели, 2 гайки',lambda:(lambda f:[f,Part(box(60,60,3,(0,0,-3))-cyl(16.5,9,-6),'paint_body'),fast.nut(16,1.5).tf(f.info['nut'])]+[x.tf(T) for T in f.info['ports'] for x in joint('nut',10).values() if isinstance(x,Part)])(bulkhead(16)),S
    def tk(*ps): t=air_tank(200,300,[('top',0,0,22),('side',150,0,22),('bot',0,0,22)],plate=None); return [t]+[p.tf(T) for p,T in zip(ps,t.info['ports'])]
    yield 'баллон: штуцер, датчик, слив',lambda:tk(fitting(22,16),sensor(22),drain_valve(22)),S
    yield 'баллон: переходник+кран, угольник',lambda:(lambda L:L+[drain_cock(14,taper=False).tf(L[1].info['ports'][0])])(tk(adapter(22,14),elbow(22,16),plug(22))),S
    yield 'banjo_set на приливе',lambda:[tapped_block(14)]+bz(banjo_set(14,10)),S
    yield "banjo_set barb + hose",lambda:(lambda R:[tapped_block(12)]+bz(R)+[hose(route(R['port'],None,(190,0,90),(-1,0,0),r=45,lead=28),16,10,ends=None)])(banjo_set(12,10,kind='barb')),dict(S)
    yield "banjo_set thread + tube_line",lambda:(lambda R:[tapped_block(14)]+bz(R)+[tube_line(route(R['port'],None,(140,0,70),(-1,0,0),r=20,lead=20),8,ends=('nut',None))])(banjo_set(14,8,kind='thread')),dict(S)
    yield "tube_line 'banjo' + болт",lambda:_tb(),S
    yield "hose 'nut'+fitting, 'male'+coupling",lambda:_hs(),dict(S,dir=(-90,0))
    yield 'фланцы: pipe_flange пара',lambda:(lambda a:[a,a.tf(Rx(180))])(tube_line([(0,0,0),(0,0,60)],16,ends=('flange',None))),S
    yield 'drain_cock в баке',lambda:(lambda t:[t,drain_cock(14,taper=False).tf(t.info['ports'][0])])(tank_box(300,200,120,ports=[('bot',0,0,14)],plate=False)),S
    yield 'check_valve между муфтами',lambda:(lambda c:[c]+[x.tf(up(c)) for x in joint('nut',10).values() if isinstance(x,Part)]+[coupling(16).tf(Tr(0,0,0)@Rx(180))])(check_valve(16)),S
@group('10',cols=5,cell=(300,300))
def g10():
    S=dict(mate=True); L=[(0,0,0),(120,0,0)]
    yield 'p_clip на трубке',lambda:(lambda t,c:[t,c.tf(clip_on(c,t,60))])(tube_line(L,12,ends=None),p_clip(12)),S
    yield 'p_clip(liner) на трубке',lambda:(lambda t,c:[t,c.tf(clip_on(c,t,60,up=(0,1,0)))])(tube_line(L,12,ends=None),p_clip(12,liner=2)),S
    yield 'clip_multi+трубки',lambda:(lambda c:[c]+[tube_line([(-50,0,0),(50,0,0)],D,ends=None).tf(Tr(0,T[1,3],T[2,3])) for D,T in zip((10,10,14),c.info['tubes'])])(clip_multi([10,10,14])),S
    yield 'hat+блоки+трубки',lambda:(lambda D:(lambda b,c:[c,b.tf(Tr(0,0,c.info['H']/2)),b.tf(Tr(0,0,c.info['H']/2)@Rx(180)@Rz(180))]+[tube_line([(-40,0,0),(40,0,0)],d,ends=None).tf(T@Ry(-90)) for d,T in zip(D,c.info['tubes'])])(tube_block(D),clip_multi(D,kind='hat',w=20,H=28)))([10,12,10]),S
    yield 'grommet+трубка+лист',lambda:(lambda g:[g,Part(box(60,60,1.5,(0,0,-1.5))-cyl(20,9,-5),'paint_body'),tube_line([(0,0,-40),(0,0,40)],12,ends=None)])(grommet(20,12,1.5)),dict(S,cut=(0,-1,0,0),dir=(-60,20))
    yield 'sleeve+cable_tie+трубка',lambda:(lambda t:[t,sleeve(16,10).tf(clip_on(sleeve(16,10),t,40)),cable_tie(10).tf(clip_on(cable_tie(10),t,85))])(tube_line(L,10,ends=None)),S
    yield 'rad_hose на патрубках+хомуты',lambda:_rd(),dict(S,cut=(0,-1,0,0),dir=(-70,15))
    yield 'шланг на ёлочке + clamp_worm',lambda:(lambda f:[f,hose([(0,0,f.info['ports'][0][2,3]),(0,0,90)],18,10,ends=None),clamp_worm(18).tf(f.info['ports'][0]@Tr(0,0,11))])(fitting(16,barb=10)),dict(S,cut=(0,-1,0,0),dir=(-75,10))
    yield 'ниппель, гайка и трубка порознь',lambda:(lambda n:[fitting(16).tf(Tr(0,0,-21)),union_nut(16,D=10),n,tube_line([(0,0,-n.info['zf']),(0,0,60)],10,ends=None)])(nipple(10,16)),dict(S,cut=(0,-1,0,0),dir=(-90,0))
    yield 'bellows_hose на патрубке',lambda:[bellows_hose([(0,0,0),(0,0,120)],40),Part(tube(31.2,28,40,-20),'steel',kind='pipe')],dict(S,cut=(0,-1,0,0),dir=(-75,10))
    yield 'spiral_guard на шланге',lambda:(lambda h:[h,spiral_guard(h,18,s0=60,s1=60)])(hose(route((0,0,0),(0,0,1),(170,60,0),(0,0,1),r=45,lead=52),18)),S
    yield 'баллон в ложементах',lambda:_cr(),S
    for k,nk in(('fuel','bayonet'),('rad','rad'),('plastic','thread'),('screw','plain')): yield f"filler_neck+filler_cap '{k}'",(lambda k=k,nk=nk:(lambda n:[n,filler_cap(60,k).tf(n.info['ports'][0])])(filler_neck(60,kind=nk))),dict(S,cut=(0,-1,0,0),dir=(-75,12))
    yield 'фланец датчика бака',lambda:(lambda t:[t,Part(cyl(70,3)-union([cyl(5.5,9,-3).translate((27*np.cos(a),27*np.sin(a),0)) for a in 2*np.pi*np.arange(5)/5]),'zinc').tf(t.info['ports'][0])]+[_scr(t.info['ports'][0]@Rz(72*i)@Tr(27,0,3)) for i in range(5)])(tank_box(300,200,120,ports=[('top',0,0,{'D':54,'n':5,'d':5})],plate=False)),dict(S,at=(0,0,115),zoom=3)
    yield 'вилка+проушина+палец',lambda:_fk(),S
    yield 'joint в вилке',lambda:(lambda a,b:[a,b.tf(Rx(180))])(rod_end('fork',10),rod_end('joint',10)),S
    yield 'cable fork + palec',lambda:(lambda c:[c]+[_pn(c.info['ends'][1],6)])(cable(route((0,0,0),(1,0,0),(300,120,60),(-1,0,0),r=70,lead=60),7,2,ends=('eye','fork'))),dict(S)
    yield 'тяга из 2 частей: rod_end+шпилька',lambda:(lambda e:[e,_st(e)])(rod_end('eye',12)),dict(S,cut=(0,-1,0,0),dir=(-80,10))
def tapped_block(M,P=None):
    p=P or hyd._P(M); return Part(rbox(60,40,30,4,(0,0,-30))-cyl(M-.6*p,40,-38,n=20),'alu_cast',kind='body')
def _tb():
    t=tube_line([(0,0,20),(90,0,20)],10,ends=('banjo',None),axis=(0,0,1)); W=t.info['eyes'][0]; R=banjo_set(14,10,h=t.info.get('h') or 14); h=banjo(14,10).info['h']; b=banjo_bolt(14,h=h); w=seal_washer(14.3,20.3,1.5,mat='copper'); o=[t]
    for q,f in((w,W@Tr(0,0,-1.5)),(w,W@Tr(0,0,h)),(b,W@Tr(0,0,h+1.5)),(tapped_block(14),W@Tr(0,0,-1.5))): x=q.tf(f); x.info=dict(x.info,_T=f); o.append(x)
    return o
def _hs():
    f=fitting(16).tf(Tr(0,0,0)); c=coupling(16).tf(Tr(200,0,0)@Rx(0)); h=hose(route(f.info['ports'][0],None,c.info['ports'][0],None,r=50,lead=55),18,ends=('nut','male'),M=16); return [f,c,h]
def _rd():
    h=rad_hose(route((0,0,0),(1,0,0),(150,0,120),(0,0,-1),r=70,lead=30),44); o=[h]
    for T,C in zip(h.info['ends'],h.info['clamps']): o.append(Part(tube(44,40,60,-28),'cast_iron',kind='pipe').tf(T)); o.append(clamp_worm(h.info['Dc1']).tf(C))
    return o
def _cr():
    t=air_tank(246,600,ports=[],plate=None); T=frame((-300,0,0),(1,0,0),(0,0,1)); c=tank_cradle(246); s=tank_strap(246,pad=2,h=40); H=c.info['H']; return [t.tf(T)]+[c.tf(Tr(x,0,-H)) for x in(-160,160)]+[s.tf(Tr(x,0,0)@frame((0,0,0),(1,0,0),(0,1,0))) for x in(-90,90)]
def _scr(T): q=fast.bolt(5,12,head_='pan',mat='zinc').tf(T); q=hyd._fp(q); q.info=dict(q.info,_T=T); return q
def _pn(T,d): q=Part(cyl(d,30,-15),'zinc',kind='clevis').tf(T@Ry(90)); q.info=dict(q.info,_T=T@Ry(90)); return q
def _fk(): a=rod_end('fork',12); return [a,_eye(12),_pn(I(),12)]
def _eye(d): w=d*1.1; return Part(tf(tube(2*d,d+.1,w,-w/2),Ry(90))+box(w,d,40,(0,0,-46)),'steel',kind='lever')
def _st(e): T=e.info['rod']; T=T@Tr(0,0,-14); q=hyd._fp(Part(fast.rod(12,1.75,60),'zinc').tf(T)); q.info=dict(q.info,kind='stud',_T=T); return q
# ───────────── прогон по размерам ─────────────
MULTI={'cable','cable_tie','tube_line','hose','tie_rod','wire_rope','filler_cap'}     # здесь несколько кусков одного материала — норма (гайка и ниппель, два наконечника…)
def sweep():
    """все функции на рядах размеров: замкнутость, объём, осколки (лишние куски тела), время, сопряжения; печатает только отклонения"""
    import warnings; n=0; t0=time.time(); slow=[]; frag={}
    def T(name,f,parts=1):
        nonlocal n; t=time.perf_counter()
        try: r=f()
        except Exception as e: BAD.append((name,type(e).__name__,str(e)[:160])); print('  ОШИБКА',name,type(e).__name__,str(e)[:160]); return
        L=parts_of(r)
        for p in L:
            for w,Q in(('тело',p.bodies),('low',p.low or []),('прокси',[(p.proxy,'-')] if p.proxy is not None else [])):
                for b,m in Q:
                    v=b.volume()
                    if b.status()!=m3.Error.NoError or not v>0: BAD.append((name,w,m,str(b.status()),v)); print('  ПЛОХО',name,w,m,b.status(),v)
            for b,m in p.bodies:
                V=[x.volume() for x in b.decompose()]; k=len(V)      # отрицательный объём — законная закрытая полость
                if k>parts and (min(abs(v) for v in V)<1 or name.split('(')[0] not in MULTI and not name.startswith('стык') and sum(v>0 for v in V)>parts): frag.setdefault((name.split('(')[0],m),[]).append((name,k,min(V,key=abs)))
        dt=time.perf_counter()-t; n+=1
        if dt>.2: slow.append((name,round(dt,2)))
        return r
    def Mt(name,f):
        r=T(name,f)
        if r is not None:
            e=mate(name,parts_of(r))
            if e: BAD.append((name,*e)); print('  СТЫК',name,e)
    P0=lambda D:route((0,0,0),(0,0,1),(8*D+80,3*D,0),(0,0,1),r=3*D,lead=3*D+30)
    for D,M in hyd.MTUB.items():
        T(f'union_nut({M},D={D})',lambda:union_nut(M,D=D)); T(f'nipple({D},{M})',lambda:nipple(D,M)); T(f'tube_nut({M},D={D})',lambda:tube_nut(M,D=D)); [T(f'ferrule({D},{k})',lambda:ferrule(D,kind=k)) for k in('olive','cut')]; T(f'flare({D})',lambda:flare(D))
        T(f'fitting({M})',lambda:fitting(M)); T(f'fitting({M},taper)',lambda:fitting(M,taper=True)); T(f'fitting({M},barb={D+2})',lambda:fitting(M,barb=D+2)); T(f'elbow({M})',lambda:elbow(M)); T(f'elbow({M},a=45)',lambda:elbow(M,a=45)); T(f"elbow({M},'bent')",lambda:elbow(M,kind='bent')); T(f'elbow({M},female)',lambda:elbow(M,female=True)); T(f'elbow({M},into=False)',lambda:elbow(M,into=False))
        for k in('nose','female','barb'): T(f'tee({M},{k})',lambda:tee(M if k!='barb' else D,kind=k)); T(f'tee({M},{k},into)',lambda:tee(M if k!='barb' else D,kind=k,into=M))
        T(f'cross({M})',lambda:cross(M)); T(f'bulkhead({M})',lambda:bulkhead(M,nut=True)); T(f'adapter({M+6},{M})',lambda:adapter(M+6,M)); T(f'adapter({M},{M+6})',lambda:adapter(M,M+6)); T(f'coupling({M})',lambda:coupling(M)); T(f'coupling({M},round)',lambda:coupling(M,round_=True))
        for k in('hex','hexin','square','cap'): T(f'plug({M},{k})',lambda:plug(M,kind=k)); T(f'plug({M},{k},taper)',lambda:plug(M,kind=k,taper=k!='cap'))
        for k in('tube','thread','barb'): T(f'banjo({M},{D},{k})',lambda:banjo(M,D,kind=k))
        T(f'banjo_bolt({M})',lambda:banjo_bolt(M)); T(f'banjo_set({M},{D})',lambda:banjo_set(M,D)['part'])
        for k in('nut','male','flare','banjo','flange','bead',None): T(f'tube_line({D},{k})',lambda:tube_line(P0(D),D,ends=k))
        for k in('nut','male','banjo','pipe',None): T(f'hose({D+8},{D},{k})',lambda:hose(P0(D+8),D+8,D,ends=k))
        Mt(f'стык nut Ø{D} М{M}',lambda:(lambda f:[f]+[x.tf(port_of(f)) for x in joint('nut',D,M).values() if isinstance(x,Part)]+[tube_line([(0,0,-nipple(D,M).info['zf']),(0,0,80)],D,ends=None).tf(port_of(f))])(fitting(M)))
        for k in('male','flare'): Mt(f'стык {k} Ø{D} М{M}',lambda:(lambda f:[f]+[tube_line([(0,0,0),(0,0,80)],D,ends=(k,None)).tf(q) for q in f.info['ports']])(tee(M,kind='female')))
        Mt(f'стык banjo Ø{D} М{M}',lambda:[tapped_block(M)]+bz(banjo_set(M,D))); Mt(f'стык hose nut Ø{D}',lambda:(lambda f:[f,hose([(0,0,0),(0,0,200)],D+8,D,ends=('nut',None)).tf(port_of(f))])(fitting(M))); Mt(f'стык barb Ø{D}',lambda:(lambda f:[f,hose([(0,0,0),(0,0,200)],D+7,D,ends=None).tf(port_of(f)),clamp_worm(D+7).tf(port_of(f)@Tr(0,0,10))])(fitting(M,barb=D)))
    for D in(8,10,12,16,20,25,32,40,50): [T(f'hose({D},braid={b})',lambda:hose(P0(D),D,braid=b,ends='nut' if D<34 else None)) for b in('textile','steel')]; T(f'spiral_guard({D})',lambda:spiral_guard(P0(D),D)); T(f'spiral_guard({D},wire)',lambda:spiral_guard(P0(D),D,kind='wire')); T(f'bellows_hose({D})',lambda:bellows_hose(P0(D),D)); T(f'bellows_hose({D},длинный)',lambda:bellows_hose([(0,0,0),(1500,0,0),(1500,600,0)],D))
    for D in(16,20,26,32,38,44,50,60,75): T(f'rad_hose({D})',lambda:rad_hose([(0,0,0),(0,0,4*D),(4*D,0,4*D)],D)); T(f'rad_hose({D},{.8*D:.0f},clamps)',lambda:rad_hose([(0,0,0),(0,0,4*D),(4*D,0,4*D)],D,.8*D,clamps=True),3)
    for D in(4,6,8,10,12,16,20,25,32,40,60,90):
        [T(f'p_clip({D},liner={l})',lambda:p_clip(D,liner=l)) for l in(0,1.5,3)]; T(f'grommet({D+8},{D})',lambda:grommet(D+8,D)); T(f'sleeve({D+6},{D})',lambda:sleeve(D+6,D,slit=True)); T(f'cable_tie({D})',lambda:cable_tie(D)); [T(f'clip_multi({D}×3,{h})',lambda:clip_multi([D]*3,holes=h)) for h in('ends','mid','one','both')]; T(f'tube_block({D}×3)',lambda:tube_block([D]*3)); T(f'hat({D}×3)',lambda:clip_multi([D]*3,kind='hat'))
        Mt(f'стык p_clip {D}',lambda:(lambda t,c:[t,c.tf(clip_on(c,t,60))])(tube_line([(0,0,0),(120,0,0)],D,ends=None),p_clip(D))); Mt(f'стык grommet {D}',lambda:[grommet(D+8,D),tube_line([(0,0,-40),(0,0,40)],D,ends=None)])
    for D,L in((120,250),(150,200),(200,400),(246,600),(250,900),(310,700),(396,1100)): T(f'air_tank({D},{L})',lambda:air_tank(D,L)); T(f'tank_strap({D})',lambda:tank_strap(D,pad=2,nuts=True)); T(f'tank_cradle({D})',lambda:tank_cradle(D))
    for a in((300,200,120),(500,300,250),(900,450,300),(1200,520,420),(260,130,320)): T(f'tank_box{a}',lambda:tank_box(*a)); T(f'tank_box{a}+',lambda:tank_box(*a,ribs=3,straps=[-a[0]*.16,a[0]*.16],ports=[('top',a[0]*.3,0,22),('bot',0,0,16),('front',0,a[2]*.3,16),('left',a[0]*.3,a[2]*.7,14),('top',-a[0]*.32,0,{'neck':50})]))
    for D in(25,32,40,50,60,80,100):
        for k in('bayonet','rad','thread','plain'): T(f'filler_neck({D},{k})',lambda:filler_neck(D,kind=k)); T(f'filler_neck({D},{k},a=30)',lambda:filler_neck(D,30+D*.8,a=30,kind=k))
        for k,nk in(('fuel','bayonet'),('rad','rad'),('plastic','thread'),('screw','plain')): T(f'filler_cap({D},{k},chain)',lambda:filler_cap(D,k,chain_=80),99); Mt(f'стык cap {k} {D}',lambda:(lambda n:[n,filler_cap(D,k).tf(port_of(n))])(filler_neck(D,kind=nk)))
    for M in(8,10,12,14,16,18,20,22,24,27,30):
        [T(f'drain_cock({M},{k},taper={t})',lambda:drain_cock(M,kind=k,taper=t)) for k in('lever','wing') for t in(True,False)]; [T(f'hand_valve({M},{k})',lambda:hand_valve(M,M-2,kind=k)) for k in('wheel','tee')]; T(f'drain_valve({M})',lambda:drain_valve(M)); [T(f'test_valve({M},cap={c})',lambda:test_valve(M,cap=c)) for c in(True,False)]; [T(f'check_valve({M},into={i})',lambda:check_valve(M,into=i)) for i in(True,False)]
        for k in('screw','blade','plug','wire','drum'):
            for q in(1,2,3): T(f'sensor({M},{k},n={q})',lambda:sensor(M,kind=k,n=q),3)
        T(f'sensor({M},bulb)',lambda:sensor(M,bulb=(.55*M,2*M)))
    for D in(40,52,60,80,100,120): [T(f'manometer({D},{i})',lambda:manometer(D,inlets=i),99) for i in(1,2)]
    for d in(5,6,8,10,12,14,16,20,24,30):
        for k in('fork','eye','joint','ball'): T(f'rod_end({k},{d})',lambda:rod_end(k,d)); T(f'rod_end({k},{d},male)',lambda:rod_end(k,d,male=2.5*d)); T(f'tie_rod({d*1.2:.0f},{k})',lambda:tie_rod([(0,0,0),(30*d,0,0)],1.2*d,ends=k,d=d,tube_=.6*d))
    for D,w in((3,1),(4,1.2),(5,1.5),(6,2),(8,2.5),(10,3),(14,5)):
        for k in('eye','barrel','ball','thread','fork','hook',None): T(f'cable({D},{w},{k})',lambda:cable(P0(12),D,w,ends=k),4); T(f'cable({D},{w},{k},screw)',lambda:cable(P0(12),D,w,ends=k,stops='screw',bare=60),4); T(f'cable(bare=None,{w},{k})',lambda:cable(P0(12),D,w,ends=k,bare=None))
    for D in(2,3,5,8,12,16): T(f'wire_rope({D})',lambda:wire_rope(P0(D+6),D)); T(f'wire_rope({D},loops)',lambda:wire_rope([(0,0,0),(60*D,0,0)],D,loops=(True,True)),2)
    # зеркало и перенос: рамки остаются правыми и сидят на торцах
    for nm,p in(('fitting',fitting(16)),('elbow',elbow(16)),('tube_line',tube_line(P0(10),10)),('air_tank',air_tank(200,300)),('p_clip',p_clip(12)),('cable',cable(P0(12)))):
        A=Tr(30,-20,10)@Rot((1,2,3),40); q=p.tf(A).mirror('y')
        for k,v in p.info.items():
            for a,b in zip(v if isinstance(v,(list,tuple)) else [v],q.info[k] if isinstance(q.info[k],(list,tuple)) else [q.info[k]]):
                if isinstance(a,np.ndarray) and a.shape==(4,4):
                    w=Mir('y')@A@a
                    if np.abs(w[:3,3]-b[:3,3]).max()>1e-6 or np.abs(w[:3,2]-b[:3,2]).max()>1e-6 or np.linalg.det(b[:3,:3])<.999: BAD.append(('зеркало',nm,k)); print('  ЗЕРКАЛО',nm,k)
        n+=1
    print(f'прогон по размерам: {n} вариантов, {time.time()-t0:.1f} с; медленнее 0,2 с:',slow or 'нет')
    for (f,m),L in sorted(frag.items()): print(f'  осколки {f} [{m}] ×{len(L)}: '+'; '.join(f'{a} кусков {k}, мин {v:.2g} мм³' for a,k,v in L[:3]))
# ───────────── примеры из docs/hyd.md ─────────────
def docs():
    """выполнить все примеры справки на пробном Fig (без записи в out) и проверить полученные детали; → детали узла из первых примеров"""
    import re,io,contextlib,registry
    class F_(registry.Fig):
        def uid(s,k): L=sorted(s.rows); return L[int(k)%len(L)]
        def add(s,k,p,at=None,**kw): kw['over']=True; return registry.Fig.add(s,k,p,at,**kw)
    txt=open(os.path.join(H,'docs','hyd.md'),encoding='utf-8').read(); L=txt.count('\n'); B=re.findall(r'```python\n(.*?)```',txt,re.S); F=F_(43); g=dict(vars(registry)); g.update({k:v for k,v in vars(hyd).items() if not k.startswith('_')}); g['F']=F; er=io.StringIO(); n=0
    with contextlib.redirect_stderr(er):
        for i,b in enumerate(B):
            k0=set(g)
            try: exec(compile(b,f'docs/hyd.md, пример {i+1}','exec'),g)
            except Exception as e: BAD.append((f'пример {i+1}',type(e).__name__,str(e))); print('  ОШИБКА в примере',i+1,type(e).__name__,e); continue
            for k in set(g)-k0:
                try: P=[q for q in parts_of(g[k]) if isinstance(q,Part)] if isinstance(g[k],(Part,list,dict)) else []
                except Exception: P=[]
                for p in P:
                    n+=1
                    for b_,m in p.bodies:
                        if b_.status()!=m3.Error.NoError or not b_.volume()>0: BAD.append((f'пример {i+1}',k,m)); print('  ПЛОХО в примере',i+1,k,m)
    pub={k for k,v in vars(hyd).items() if callable(v) and getattr(v,'__module__','')=='hyd' and not k.startswith('_') and k not in('FPart','Route')}; no=sorted(k for k in pub if not re.search(r'\b'+k+r'\b',txt)); nodoc=sorted(k for k in pub if not getattr(hyd,k).__doc__); notoc=sorted(k for k in pub if not re.search(r'\b'+k+r'\b',hyd.__doc__))
    print(f'справка: строк {L}, примеров {len(B)}, деталей в них {n}, экземпляров на Fig {len(F.inst)}; функций {len(pub)}; нет в справке: {no or "—"}; без докстринга: {nodoc or "—"}; нет в оглавлении: {notoc or "—"}')
    if er.getvalue().strip(): print('  предупреждения:',er.getvalue().strip())
    import ast      # имена модуля не должны заслонять имена общих модулей при from … import *
    star=set()                                          # заслонить может только модуль, который кто-то импортирует звёздочкой
    for d in(H,os.path.join(H,'figs')): star|={m+'.py' for f in os.listdir(d) if f.endswith('.py') for m in re.findall(r'from (\w+) import \*',open(os.path.join(d,f),encoding='utf-8').read())}
    for f in sorted(os.listdir(H)):
        if f in star and f not in('hyd.py','test_hyd.py') and not f.startswith(('test_','t_')):
            try: N={n.name for n in ast.parse(open(os.path.join(H,f),encoding='utf-8').read()).body if isinstance(n,(ast.FunctionDef,ast.ClassDef))}
            except SyntaxError: continue
            c=sorted(N&pub)
            if c: BAD.append(('совпали имена',f,c)); print('  СОВПАЛИ ИМЕНА с',f,c)
    if L>120: BAD.append(('справка длиннее 120 строк',L))
    return [F.parts[i].tf(T) for u,i,T,e in F.inst]
def demo():
    """кусок пневмосистемы, собранный через registry.Fig (без записи): баллон в ложементах, трубки, шланг, скобы на болтах"""
    import registry
    class F_(registry.Fig):
        def uid(s,k): L=sorted(s.rows); return L[int(k)%len(L)]
        def add(s,k,p,at=None,**kw): kw['over']=True; return registry.Fig.add(s,k,p,at,**kw)
    F=F_(43); W=fast.washer; TA=frame((-300,0,250),(1,0,0),(0,0,1)); A=F.add(1,air_tank(246,600,ports=[('top',0,0,22),('bot',0,0,22),('side',300,180,22),('side',160,90,14)]),TA)
    c=tank_cradle(246); F.add(2,c,[Tr(x,0,250-c.info['H']) for x in(-160,160)]); s=tank_strap(246,pad=2,h=40+8); Ts=[frame((x,0,250),(1,0,0),(0,1,0)) for x in(-100,100)]; F.add(3,s,Ts)
    pl=Part(box(700,330,5,(0,0,250-c.info['H']-5))-union([cyl(11,30,60).translate(tuple((T@x)[:3,3]*[1,1,0])) for T in Ts for x in s.info['at']]+[cyl(11,30,60).translate((x+T[0,3],T[1,3],0)) for x in(-160,160) for T in c.info['at']]),'paint_frame'); F.add(4,pl)
    for T in Ts:
        for x in s.info['at']: F.bolt_up(T@x,top=[(5,W(10)),(6,fast.nut(10))])
    for x in(-160,160): F.bolt_up([Tr(x,0,250-c.info['H'])@y for y in c.info['at']],grip=4+5,top=[(5,W(10)),(7,fast.bolt(10,25))],bottom=[(5,W(10)),(6,fast.nut(10))])
    f=fitting(22,16); T1=port_of(A,0,TA); F.add(8,f,T1); F.add(9,drain_valve(22),port_of(A,2,TA)); F.add(10,sensor(14,kind='blade',n=2),port_of(A,3,TA)); F.add(11,plug(22),port_of(A,1,TA))
    Tb=[frame((560,150,240),(-1,0,0),(0,0,1)),frame((600,150,190),(0,0,-1),(0,1,0)),Tr(600,150,270)]; bl=Part(rbox(80,70,80,6,(600,150,190))-union([tf(cyl(16-.9,26,-25,n=20),T) for T in Tb[:2]]+[tf(cyl(14-.9,26,-25,n=20),Tb[2])]),'alu_cast'); F.add(12,bl); g=fitting(16); F.add(13,g,Tb[0])
    P=route(port_of(f,0,T1),None,port_of(g,0,Tb[0]),None,r=35,lead=20); t=F.add(14,tube_line(P,10)); k=p_clip(10); Tc=clip_on(k,t,frac=.5,up=(0,0,1)); F.add(15,k,Tc); F.add(16,Part(rbox(40,60,3,4,(0,-6,-3))-cyl(6.8,9,-6),'paint_frame').tf(Tc)); F.bolt_up(Tc@k.info['at'],grip=k.info['grip']+3,top=[(17,W(6)),(18,fast.bolt(6,16))],bottom=[(17,W(6)),(19,fast.nut(6))])
    R=banjo_set(14,8,kind='barb',a=-90); [F.add(20+i,R[n][0],[Tb[2]@x for x in R[n][1]]) for i,n in enumerate(('eye','bolt','washer'))]; q=Tb[2]@R['port']; H1=F.add(24,hose(route(q,None,(600,-140,420),(0,1,0),r=60,lead=55),14,8,ends=(None,'pipe'))); cw=clamp_worm(14); F.add(25,cw,q@Tr(0,0,10))
    e=elbow(16); F.add(26,e,Tb[1]@Rz(180)); h=F.add(27,hose(flex(port_of(e,0,Tb[1]@Rz(180)),None,(420,-90,60),(0,1,0),sag=20,lead=48),18,ends='nut'))
    out=[]
    for u,i,T,x in F.inst: p=hyd._fp(F.parts[i].tf(T)); p.info=dict(p.info,_T=T); out.append(p)
    return out
@group('11',cols=2,cell=(750,520))
def g11():
    yield 'узел через Fig: спереди',demo,dict(mate=True,ports=False,dir=(-50,22)); yield 'сзади-снизу',demo,dict(ports=False,dir=(60,-25))
    yield 'трубка, скоба, штуцеры',demo,dict(ports=False,dir=(-60,30),at=(440,75,240),zoom=2.6); yield 'блок: угольник, банджо, шланги',demo,dict(ports=False,dir=(-35,18),at=(590,80,240),zoom=2.4)
if __name__=='__main__':
    sw='sweep' in sys.argv; a=[x for x in sys.argv[1:] if not x.startswith('-') and x not in('sweep','docs')] or ([] if sw or 'docs' in sys.argv else list(G)); t0=time.time(); tot=0
    if sw: sweep()
    if len(sys.argv)<2 or 'docs' in sys.argv: docs()
    for n in a:
        f,cols,cell=G[n]; print(f'── лист {n} ──'); it=[]
        for name,fn,o in f():
            P=check(name,fn); tot+=sum(p.tris() for p in P); o=dict(o)
            if o.pop('mate',False):
                r=mate(name,P); print('      стык:',r or 'чисто')
                if r: BAD.append((name,*r))
            it.append((name,P,o))
        if '--noimg' not in sys.argv: sheet(n,it,cols,cell)
    print(f'всего треугольников {tot}, {time.time()-t0:.1f} с; ПЛОХИХ {len(BAD)}',*BAD,sep='\n' if BAD else ' ')
