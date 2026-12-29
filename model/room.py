"""room.py — вся машина глазами человека (перспектива): сцена грузится один раз (≈15 с), кадр — доли секунды. Точки в мм, оси машины.
 PY room.py eye ИМЯ X,Y,Z  X,Y,Z  [--fov 75] [--size 1400x900] [--hide 77.001,…] [--at px,py;…] [--noglass]   глаз и цель → prev/ИМЯ.png; розовое — просвет наружу; --at — какая деталь под пикселем
 PY room.py leak ИМЯ=X,Y,Z …      поиск просветов: из каждой точки во все стороны; пиксель без детали = видно улицу (стекло — деталь)
 Удобные точки: водитель 300,560,1950; ноги водителя 800,560,1350; проход у капота −200,300,2300; салон −1100,0,2300 | −3000,0,1800 | −4900,0,2200."""
import sys,os,glob,time; sys.path.insert(0,os.path.dirname(os.path.abspath(__file__)))
import numpy as np, moderngl, cv2, photo as ph
from gl import crease
from core import MATS
from PIL import Image
SMALL=('bolt','nut','stud','screw','washer','cotter','clevis','rivet')
VS='''#version 330
in vec3 p; in ivec4 n4; in vec4 m0; in vec4 m1; in vec4 m2; in vec4 col; in uint id; uniform mat3 R; uniform vec3 t; uniform vec4 K; uniform vec2 S; out vec3 N; out float D; flat out vec4 C; flat out uint ID;
void main(){ vec4 q=vec4(p,1); vec3 W=vec3(dot(m0,q),dot(m1,q),dot(m2,q)); mat3 A=mat3(vec3(m0.x,m1.x,m2.x),vec3(m0.y,m1.y,m2.y),vec3(m0.z,m1.z,m2.z)); N=R*(A*(vec3(n4.xyz)/127.)); vec3 c=R*W+t; D=c.z; C=col; ID=id;
 float zn=15.,zf=30000.; gl_Position=vec4((K.x*c.x+(K.y-S.x*.5)*c.z)*2./S.x,-(K.x*c.y+(K.z-S.y*.5)*c.z)*2./S.y,(zf+zn)/(zf-zn)*c.z-2.*zf*zn/(zf-zn),c.z); }'''
FS='''#version 330
in vec3 N; in float D; flat in vec4 C; flat in uint ID; layout(location=0) out vec4 o0; layout(location=1) out vec4 o1; layout(location=2) out uint o2;
void main(){ o0=C; o1=vec4(normalize(N),D); o2=ID; }'''
HERE=os.path.dirname(os.path.abspath(__file__)); CD=os.path.join(HERE,'tmp','roomcache')
def prep(f):
    """кеш вершин рисунка: P,N по телам — считается один раз на версию pkl"""
    from registry import load
    src=os.path.join(HERE,'out',f'fig{f:02d}.pkl'); dst=f'{CD}/fig{f:02d}.npz'; os.makedirs(CD,exist_ok=True)
    if os.path.exists(dst) and os.path.getmtime(dst)>os.path.getmtime(src): return dst
    d=load(f); o={}; M=[]; used={i for _,i,_,_ in d['inst']}
    for i,p in enumerate(d['parts']):
        if i not in used: continue
        small=p['info'].get('kind') in SMALL
        for k,(V,FF,m) in enumerate(p['low'] if small and p['low'] else p['bodies']):
            P,N=crease(V,FF)
            if len(P): o[f'P{len(M)}']=np.asarray(P,np.float32); o[f'N{len(M)}']=np.round(np.asarray(N)*127).astype(np.int8); M.append((i,m))
    I=d['inst']; o['mi']=np.array([a for a,_ in M]); o['mm']=np.array([b for _,b in M]); o['iu']=np.array([u for u,*_ in I]); o['ii']=np.array([i for _,i,_,_ in I]); o['iT']=np.array([T for *_,T,_ in I],np.float32) if I else np.zeros((0,4,4)); np.savez(dst+'.tmp.npz',**o); os.replace(dst+'.tmp.npz',dst); return dst
def figs(): return [f for f in (int(os.path.basename(p)[3:5]) for p in sorted(glob.glob(os.path.join(HERE,'out','fig??.pkl')))) if f]
class Room:
    def __init__(s,figs=None,hide=(),low=True):
        F=figs or globals()['figs'](); s.g=moderngl.create_standalone_context(); s.pr=s.g.program(vertex_shader=VS,fragment_shader=FS); s.ids=[None]; s.va=[]
        for f in F:
            d=np.load(prep(f)); iu,ii,iT=d['iu'],d['ii'],d['iT']; by={}
            for n in range(len(iu)):
                if str(iu[n]) in hide: continue
                by.setdefault(int(ii[n]),[]).append((iT[n],len(s.ids))); s.ids.append(str(iu[n]))
            mi,mm=d['mi'],d['mm']
            for k_ in range(len(mi)):
                L=by.get(int(mi[k_]))
                if not L: continue
                P,N,m=d[f'P{k_}'],d[f'N{k_}'],str(mm[k_]); k=len(L); I=np.zeros(k,dtype=[('m','f4',12),('c','f4',4),('i','u4')]); I['m']=[T[:3].ravel() for T,_ in L]; I['i']=[n for _,n in L]; q=MATS[m]; I['c']=(*(np.array(q[:3],float)/255),q[5])
                b=np.zeros(len(P),dtype=[('p','f4',3),('n','i1',4)]); b['p']=P; b['n'][:,:3]=N; s.va.append((s.g.vertex_array(s.pr,[(s.g.buffer(b.tobytes()),'3f 4i1','p','n4'),(s.g.buffer(I.tobytes()),'4f 4f 4f 4f 1u4/i','m0','m1','m2','col','id')]),k,len(P),q[5]<1))
    def view(s,C,W,H,glass=True):
        g=s.g; a0=g.texture((W,H),4); a1=g.texture((W,H),4,dtype='f4'); a2=g.texture((W,H),1,dtype='u4'); dz=g.depth_texture((W,H)); fb=g.framebuffer([a0,a1,a2],dz); fb.use(); g.enable(moderngl.DEPTH_TEST); fb.clear(0,0,0,0,1.0); pr=s.pr
        def st(k,v):
            if k in pr: pr[k].value=v
        pr['R'].write(C.R.T.astype('f4').tobytes()); st('t',tuple(C.t)); st('K',(C.f,C.cx,C.cy,0.)); st('S',(float(W),float(H)))
        for va,k,n,gl in s.va:
            if gl and not glass: continue
            va.render(moderngl.TRIANGLES,instances=k)
        c=np.frombuffer(a0.read(),np.uint8).reshape(H,W,4)[::-1].astype(np.float32)/255; nd=np.frombuffer(a1.read(),np.float32).reshape(H,W,4)[::-1]; idb=np.frombuffer(a2.read(),np.uint32).reshape(H,W)[::-1]
        n=nd[...,:3]; l=.35+.65*np.abs(n@np.array([.3,.45,-.84])); im=np.where(idb[...,None]>0,np.clip(c[...,:3]*l[...,None],0,1),1.)
        for t in(a0,a1,a2,dz,fb): t.release()
        return (im*255).astype(np.uint8),idb,nd[...,3]
def look(o,to=None,d=None,W=640,H=None,fov=92.):
    H=H or W; o=np.asarray(o,float); d=np.asarray(to,float)-o if to is not None else np.asarray(d,float); d=d/np.linalg.norm(d); up=np.array([0,0,1.]) if abs(d[2])<.95 else np.array([1.,0,0]); r=np.cross(d,up); r/=np.linalg.norm(r); dn=np.cross(d,r); R=np.stack([r,dn,d]); f=W/2/np.tan(np.radians(fov/2)); return ph.Cam(f,W/2,H/2,0,cv2.Rodrigues(R)[0].ravel(),-R@o)

def leak(args):
    import json,collections,layout as L
    from scipy import ndimage as nd
    N={r['uid']:r['name'] for r in json.load(open(os.path.join(HERE,'data','rows.json'),encoding='utf8'))['rows']}; t=time.time(); R=Room(); print('сцена',round(time.time()-t),'с',flush=True); W=800
    def exit_(o,d):
        for s in np.arange(60,9000,15):
            p=o+d*s; z=min(max(p[2],480),2890)
            if p[2]<430 or p[2]>2899 or abs(p[1])>L.side_y(z) or p[0]>L.front_x(z,float(np.clip(p[1],-1200,1200))) or p[0]<L.rear_x(z,float(np.clip(p[1],-1200,1200))): return p
        return o+d*9000
    A=[]
    for a in args:
        n,q=a.split('='); o=np.array([float(v) for v in q.split(',')])
        for k,d in enumerate(((1,0,0),(0,1,0),(-1,0,0),(0,-1,0),(.02,0,-1),(.02,0,1))):
            C=look(o,d=d,W=W); im,idb,z=R.view(C,W,W); m=idb==0; lb,c=nd.label(m,np.ones((3,3)))
            for i in range(1,c+1):
                y,x=np.nonzero(lb==i)
                if len(y)<6: continue
                g=np.median([exit_(*C.ray((x[j]+.5,y[j]+.5))) for j in np.linspace(0,len(y)-1,min(7,len(y))).astype(int)],0); y0,y1,x0,x1=max(0,y.min()-2),y.max()+3,max(0,x.min()-2),x.max()+3; b=nd.binary_dilation(lb[y0:y1,x0:x1]==i,iterations=2)&(idb[y0:y1,x0:x1]>0); e=collections.Counter(R.ids[v] for v in idb[y0:y1,x0:x1][b]).most_common(4); A.append(dict(откуда=n,вид=k,пикс=int(len(y)),выход=[int(v) for v in g],край=[(u,(N.get(u) or '')[:30]) for u,_ in e]))
            if m.sum()>150: im=im.copy(); im[m]=(255,0,200); Image.fromarray(im).save(ph.file('',f'leak_{n}_{k}.jpg'),quality=85)
    print('кадры',round(time.time()-t),'с; просветов',len(A))
    G=collections.defaultdict(list)
    for r in A: G[tuple(int(round(v/150)) for v in r['выход'])].append(r)
    for k,L_ in sorted(G.items(),key=lambda t:-sum(r['пикс'] for r in t[1]))[:26]: r=max(L_,key=lambda r:r['пикс']); print(sum(q['пикс'] for q in L_),'пикс., выход',r['выход'],'из',sorted({q['откуда'] for q in L_}),'край:','; '.join(f'{u} {n}' for u,n in r['край']))
def eye(a):
    import json
    N={r['uid']:r['name'] for r in json.load(open(os.path.join(HERE,'data','rows.json'),encoding='utf8'))['rows']}; W,H=map(int,a.size.split('x')); p=lambda q:[float(v) for v in q.split(',')]; R=Room(hide=set(filter(None,a.hide.split(',')))); im,idb,z=R.view(look(p(a.pos),p(a.to),W=W,H=H,fov=a.fov),W,H,glass=not a.noglass); m=idb==0; im=im.copy(); im[m]=(255,0,200); o=ph.file('',a.name+'.png'); Image.fromarray(im).save(o); print(o,'просвет',f'{m.mean()*100:.2f} %')
    for q in filter(None,a.at.split(';')): x,y=map(int,q.split(',')); u=R.ids[idb[y,x]]; print(q,u,N.get(u),f'{z[y,x]:.0f} мм от глаза')
if __name__=='__main__':
    for q in (sys.stdout,sys.stderr):
        if hasattr(q,'reconfigure'): q.reconfigure(encoding='utf-8',errors='replace')      # вывод в файл на Windows
    if sys.argv[1]=='leak': leak(sys.argv[2:])
    else:
        import argparse; a=argparse.ArgumentParser(); a.add_argument('cmd'); a.add_argument('name'); a.add_argument('pos'); a.add_argument('to'); a.add_argument('--fov',type=float,default=75); a.add_argument('--size',default='1400x900'); a.add_argument('--hide',default=''); a.add_argument('--at',default=''); a.add_argument('--noglass',action='store_true'); eye(a.parse_args())
