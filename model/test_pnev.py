"""test_pnev.py — проверка приборов pnev.py: python test_pnev.py [quad dryer …] [--img]
 Для каждого прибора: сборка, целостность тел (замкнуты, без ошибок, имена у всех частей), врезания частей друг в друга попарно, рамки выводов — те же, что в fig43.py, перенос рамок при .tf(), габарит, треугольники (полный вид, low, proxy).
 --img — листы prev/pnev_<имя>.png: снаружи, разобранный, наш разрез (каждая часть своим цветом, врезания красным) и рядом картинка руководства или чертёж — только для сверки."""
import sys,os,time,colorsys; HERE=os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0,HERE)
for q in (sys.stdout,sys.stderr):
    if hasattr(q,'reconfigure'): q.reconfigure(encoding='utf-8',errors='replace')      # вывод в файл на Windows
from registry import *
import pnev
REF=lambda n: (os.path.join(HERE,'data','ref','paz',n),None)
PG=lambda x0,y0,x1,y1: (os.path.join(os.path.dirname(HERE),'work','figs','page088.png'),(x0,y0,x1,y1))
F=lambda o,d: (tuple(map(float,o)),tuple(map(float,d))); X,Y,Z=(1,0,0),(0,1,0),(0,0,1); x_,y_,z_=(-1,0,0),(0,-1,0),(0,0,-1)
# имя: (сборка, ожидаемые рамки выводов, прочие рамки, разрез (точка, нормаль, ось X картинки, полуразмер), образец, предел треугольников)
T=dict(
 drain=(lambda:pnev.drain(),[],{},((0,0,12),Y,X,26),REF('sec_drain_cock.jpg'),6e3),
 test_outlet=(lambda:pnev.test_outlet(),[F((0,0,24.7),Z)],{},((0,0,11.5),Y,x_,23),REF('sec_test_outlet.jpg'),8e3),
 silencer=(lambda:pnev.silencer(),[],{},((0,0,10),y_,X,22),None,3e3),
 psens=(lambda:pnev.psens(),[],{},((0,0,13),y_,X,26),None,6e3),
 qrel=(lambda:pnev.qrel(),[F((0,64.5,-6),Y),F((0,-64.5,-6),y_),F((64.5,0,-6),X)],dict(mount=[F((46.05,0,59),X)]),((0,0,16),X,Y,67),REF('sec_quick_release_valve.jpg'),3.5e4),
 quad=(lambda:pnev.quad(),[F((2,66,26),Y),F((2,-66,26),y_),F((-62,28,34),x_),F((-62,-28,34),x_),F((2,0,67),Z),F((-93.8,0,16),x_)],dict(aux=F((-58,0,16),x_),mount=[F((-34,36,0),z_),F((-34,-36,0),z_),F((26,0,0),z_)]),((-6,30,42),y_,X,62),REF('sec_4way_valve.jpg'),5e4),
 modul=(lambda:pnev.modul(),[F((0,61,50),Y),F((0,-61,50),y_)],dict(mount=[F((0,-19,0),z_),F((0,19,0),z_)]),((0,-6,47),X,Y,72),PG(.845,.385,.915,.475),3e4),
 modul_fr=(lambda:pnev.modul(True),[F((0,61,50),Y),F((0,-61,50),y_)],dict(mount=[F((0,-19,0),z_),F((0,19,0),z_)]),((3,10.5,47),y_,X,64),PG(.36,.485,.41,.575),3e4),
 dryer=(lambda:pnev.dryer(),[F((-26,-87.5,40),y_),F((26,-87.5,40),y_),F((0,-87.5,16),y_)],dict(conn=F((-86.2,14,36),x_),mount=[F((137,-30,193),X),F((137,30,193),X)]),((0,8,103),X,Y,146),REF('sec_air_dryer.jpg'),5e4),
 regen=(lambda:pnev.regen(),[F((0,100.5,150),Y)],dict(mount=[F((141,-30,203),X),F((141,30,203),X)]),((0,16,104),X,Y,118),PG(.535,.82,.59,.88),2e4),
 dryer_up=(lambda:pnev.dryer(yw=-80.,up=True),[F((-26,-87.5,40),y_),F((26,-87.5,40),y_),F((0,-87.5,16),y_)],dict(mount=[F((137,-110,193),X),F((137,-50,193),X)]),((0,16,103),y_,X,152),None,5e4),
 regen_up=(lambda:pnev.regen(zw=233.,yw=-85.,up=True,a=270.),[F((0,-100.5,150),y_)],dict(mount=[F((141,-115,233),X),F((141,-55,233),X)]),((0,0,125),y_,X,140),None,2e4),
 tank_out=(lambda:pnev.tank(210,512,plate=90),[],{},((0,0,256),y_,X,285),PG(.425,.72,.53,.87),2e4),
 tank_in=(lambda:pnev.tank(190,500,pnev.PORTS_IN,plate=270),[],{},((0,0,250),y_,X,280),PG(.57,.59,.68,.67),2e4),
 clamp_in=(lambda:pnev.clamp_in(1),[],dict(mount=[F((0,0,0),Z)]),((0,-88,-90),X,Y,125),None,6e3),
 clamp_in_=(lambda:pnev.clamp_in(-1),[],dict(mount=[F((0,0,0),Z)]),((0,88,-90),X,Y,125),None,6e3),
 clamp_out=(lambda:pnev.clamp_out(),[],dict(mount=[F((0,0,0),Y)]),((0,294,-110),X,Y,325),None,1.5e4),
 check_valve=(lambda:pnev.check_valve(),[F((0,0,54.5),Z),F((0,0,-54.5),z_)],{},((23,0,0),y_,X,62),REF('sec_4way_valve.jpg'),2e4))
def parts(p):
    G={};N={}
    for b,m in p.bodies: g=getattr(m,'gid',0); G.setdefault(g,[]).append(b); N[g]=getattr(m,'sub','')
    return {g:(union(L) if len(L)>1 else L[0]) for g,L in G.items()},N
def clash(p,lim=.5):
    M,N=parts(p); K=list(M); B={g:np.array(M[g].bounding_box()) for g in K}; o=[]
    for i,a in enumerate(K):
        for b in K[i+1:]:
            if (B[a][:3]<B[b][3:]).all() and (B[b][:3]<B[a][3:]).all():
                v=(M[a]^M[b]).volume()
                if v>lim: o.append((v,100*v/min(M[a].volume(),M[b].volume()),N[a],N[b]))
    return sorted(o,reverse=True)
def section(p,o,n,x,h,size=1000):
    """плоский разрез: каждая часть своим цветом, врезания — красным"""
    from PIL import Image,ImageDraw; from view import font
    Ti=inv(frame(o,n,x)); S=size; k=S/2/h; im=Image.new('RGB',(S,S),'white'); d=ImageDraw.Draw(im); M,N=parts(p); L=[]; pal={}
    for g in M:
        cs=M[g].transform(Ti[:3,:4]).slice(0.0)
        if not cs.is_empty(): L.append((g,cs,pal.setdefault(N[g],tuple(int(255*t) for t in colorsys.hsv_to_rgb((len(pal)*.381)%1,.38,.95)))))
    def dr(cs,c,ln):
        P=[np.asarray(q) for q in cs.to_polygons()]; ar=lambda q:.5*np.sum(q[:,0]*np.roll(q[:,1],-1)-np.roll(q[:,0],-1)*q[:,1]); m=Image.new('1',(S,S)); g=ImageDraw.Draw(m)
        for sg in(1,0):
            for q in P:
                if (ar(q)>0)==bool(sg) and len(q)>2: g.polygon([(S/2+a*k,S/2-b*k) for a,b in q],fill=sg)
        im.paste(c,(0,0),m)
        for q in P: w=[(S/2+a*k,S/2-b*k) for a,b in q]; d.line(w+w[:1],fill=ln,width=1)
    for g,cs,c in L: dr(cs,c,(30,30,30))
    for i,(g,cs,_) in enumerate(L):
        for h_,ct,_ in L[i+1:]:
            w=cs^ct
            if w.area()>.15: dr(w,(230,20,20),(150,0,0))
    y=4; ft=font(12)
    for n_,c in pal.items(): d.rectangle([4,y,18,y+11],fill=c,outline='black'); d.text((22,y-1),n_,fill='black',font=ft); y+=14
    z=10**int(np.floor(np.log10(h/2))); d.line([(S-20-z*k,S-14),(S-20,S-14)],fill='black',width=3); d.text((S-20-z*k,S-32),f'{z} мм',fill='black',font=ft); return im
def picture(p,dirs='iso',size=1000):
    from view import render
    g=lambda L: [(*mesh_vf(b),m) for b,m in L]
    return render([0],dirs,0,size=size,D={0:dict(fig=0,title='',base=np.eye(4),parts=[dict(bodies=g(p.bodies),low=None,proxy=None,info={})],inst=[('00.001',0,np.eye(4),np.zeros(3))],skips={},notes=[],ports={})})
def explode(p,k=1.):
    q=p.tf(np.eye(4)); q.bodies=[(b.translate(tuple(np.asarray(getattr(m,'ex',(0,0,0)))*k)),m) for b,m in p.bodies]; return q
def sheet(n,p,sec,ref):
    from PIL import Image
    fit=lambda im,w,h: im.resize((int(im.width*min(w/im.width,h/im.height)),int(im.height*min(w/im.width,h/im.height))),Image.LANCZOS); W=1000; A=[picture(p,'iso'),picture(p,'iso4'),picture(explode(p),'iso'),section(p,*sec)]
    if ref:
        f,c=ref; r=Image.open(f).convert('RGB'); r=r if c is None else r.crop((int(c[0]*r.width),int(c[1]*r.height),int(c[2]*r.width),int(c[3]*r.height))); A.append(r)
    S=Image.new('RGB',(3*W,2*W),'white')
    for i,im in enumerate(A): q=fit(im,W-10,W-10); S.paste(q,((i%3)*W+(W-q.width)//2,(i//3)*W+(W-q.height)//2))
    f=os.path.join(HERE,'prev',f'pnev_{n}.png'); os.makedirs(os.path.dirname(f),exist_ok=True); S.save(f); return f
def near(T_,q): o,d=q; return np.abs(T_[:3,3]-o).max()<.06 and np.dot(T_[:3,2],d)>.9999
def main():
    a=[t for t in sys.argv[1:] if not t.startswith('--')]; img='--img' in sys.argv; bad=0; tot=0
    for n in (a or T):
        f,ports_,oth,sec,ref,lim=T[n]; t=time.time(); p=f(); e=[]; M,N=parts(p); tri=p.tris(); tot+=tri
        for b,m in p.bodies+(p.low or []):
            if b.is_empty() or str(b.status()).split('.')[-1]!='NoError' or b.volume()<=0: e.append(f'битое тело {m}')
        if any(not x for x in N.values()): e.append('есть части без имени')
        c=clash(p); e+=[f'{x} ∩ {y}: {v:.1f} мм³ ({q:.1f} %)' for v,q,x,y in c if v>1.5 or q>1]
        for g in M:
            k=sum(x.volume()>.05 for x in M[g].decompose()); mats=len({str(m) for b,m in p.bodies if getattr(m,'gid',0)==g})
            if k>mats: e.append(f'«{N[g]}» распалась на {k} куска')
        P=p.info.get('ports',[])
        if ports_ and (len(P)!=len(ports_) or not all(near(x,y) for x,y in zip(P,ports_))): e.append(f'рамки выводов не как в fig43: {[np.round(x[:3,3],2).tolist() for x in P]}')
        for k,v in oth.items():
            w=p.info[k]; w=w if isinstance(w,list) else [w]; v=v if isinstance(v,list) else [v]
            if len(w)!=len(v) or not all(near(x,y) for x,y in zip(w,v)): e.append(f'рамка {k}: {[np.round(x[:3,3],2).tolist() for x in w]}')
        W=Tr(10,20,30)@Rz(35); q=p.tf(W)
        if P and not np.allclose(q.info['ports'][0],W@P[0]): e.append('рамки не едут при .tf()')
        lo=sum(b.num_tri() for b,_ in p.low) if p.low else 0
        if tri>lim: e.append(f'треугольников {tri} > {lim:.0f}')
        if not p.low or p.proxy is None: e.append('нет low или proxy')
        A,B=p.bbox(); ct={}
        for g in M: ct[N[g]]=ct.get(N[g],0)+1
        print(f"{'ОШИБКА' if e else 'ок    '} {n:12s} частей {len(M):3d}, треуг. {tri:6d} (low {lo:5d}, proxy {p.proxy.num_tri():6d}), габарит {np.round(B-A,1).tolist()}, масса {sum(b.volume()*MATS[str(m)][6] for b,m in p.bodies)/1e6:.2f} кг, {time.time()-t:.1f} с"); bad+=bool(e)
        for x in e[:12]: print('        ',x)
        if '--parts' in sys.argv: print('        ',', '.join(f'{k}×{v}' if v>1 else k for k,v in ct.items()))
        if img: print('        ',sheet(n,p,sec,ref))
    print(f'приборов {len(a or T)}, с ошибками {bad}, треугольников всего {tot}'); sys.exit(bad>0)
if __name__=='__main__': main()
