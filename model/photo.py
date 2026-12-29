"""photo.py — сверка модели с фотографией настоящего автобуса той же камерой. Точки и камеры — data/ref/cam/ИМЯ.json (ИМЯ = имя фото без .jpg)
 PY photo.py fit  ИМЯ                         восстановить камеру по точкам файла, напечатать невязку каждой точки (px и примерно мм), записать камеру в тот же файл
 PY photo.py at   ИМЯ ПОВЕРХНОСТЬ px,py …     координаты точек фото на поверхности: front | rear | left | right | roof (обводы кузова layout.py) или x=1274 | y=-1250 | z=495; мм в осях машины
 PY photo.py proj ИМЯ X,Y,Z …                 где на фото окажется точка модели (вместо Y можно L/R, вместо X — F/B: взять с обвода кузова)
 PY photo.py over ИМЯ --figs 63,64,54,59 [--crop x0,y0,x1,y1] [--zoom 2] [--only …] [--hide …] [--o prev/….png]
                                              лист: фото | модель той же камерой | контуры модели поверх фото
 PY photo.py shot ИМЯ --figs … [--crop …] [--zoom 2] [--o …]    только модель, той же камерой (для показа: чужих фотографий на картинке нет)
 PY photo.py grid ИМЯ x0,y0,x1,y1 [--zoom 3] [--o …]    увеличенный кусок фото с сеткой пикселей — чтобы точно снять точку
 Точка: ["имя",px,py,X,Y,Z]; X может быть "F"/"B" (обвод передка/задка), Y — "L"/"R" (обвод борта). Фото — только для измерений, в работу не вставлять."""
import sys,os,json,argparse
sys.path.insert(0,os.path.dirname(os.path.abspath(__file__)))
import numpy as np
HERE=os.path.dirname(os.path.abspath(__file__)); CAM=os.path.join(HERE,'data','ref','cam')
def path(n): return os.path.join(CAM,n+'.json')
def read(n):
    with open(path(n),encoding='utf-8') as h: return json.load(h)
def img(n,J=None):
    from PIL import Image
    J=J or (read(n) if os.path.exists(path(n)) else {}); return Image.open(os.path.join(HERE,J.get('img',f'data/ref/paz/{n}.jpg'))).convert('RGB')
def xyz(p):
    import layout as L
    X,Y,Z=p; z=float(Z)
    if isinstance(Y,str): Y={'L':1,'R':-1}[Y]*L.side_y(z)
    if isinstance(X,str): X=L.front_x(z,float(Y)) if X=='F' else L.rear_x(z,float(Y))
    return [float(X),float(Y),z]
class Cam:
    """K (f, cx, cy), радиальное искажение k1, поворот R и сдвиг t: оси камеры — вправо, вниз, вперёд; asp, skew — снимок растянут или перекошен при вёрстке"""
    def __init__(s,f,cx,cy,k1,rv,t,asp=0.,skew=0.):
        import cv2
        s.f,s.cx,s.cy,s.k1,s.asp,s.skew=map(float,(f,cx,cy,k1,asp,skew)); s.rv=np.asarray(rv,float); s.t=np.asarray(t,float); s.R=cv2.Rodrigues(s.rv)[0]; s.C=-s.R.T@s.t
    def proj(s,P):
        q=np.atleast_2d(P)@s.R.T+s.t; a=q[:,:2]/q[:,2:3]; r=(a*a).sum(1,keepdims=True); a=a*(1+s.k1*r); return np.c_[(a[:,0]*(1+s.asp)+a[:,1]*s.skew)*s.f+s.cx,a[:,1]*s.f+s.cy]
    def ray(s,p):
        a=(np.asarray(p,float)-[s.cx,s.cy])/s.f; a[0]=(a[0]-a[1]*s.skew)/(1+s.asp); b=a.copy()
        for _ in range(12): b=a/(1+s.k1*(b@b))
        d=s.R.T@np.r_[b,1.]; return s.C,d/np.linalg.norm(d)
    def dist(s,P): return float((s.R@np.asarray(P,float)+s.t)[2])
def cam(n):
    J=read(n); c=J.get('cam')
    if not c: raise SystemExit(f'{n}: камера ещё не найдена — PY photo.py fit {n}')
    return Cam(*c['fc'],c['k1'],c['rv'],c['t'],*c.get('aff',(0,0)))
def fit(n,quiet=False):
    import cv2; from scipy.optimize import least_squares
    J=read(n); im=img(n,J); W,H=im.size; b=J.get('frame') or [0,0,W,H]; c0=np.array([(b[0]+b[2])/2,(b[1]+b[3])/2]); w=b[2]-b[0]
    Q=[p for p in J['pts'] if not str(p[0]).startswith('-')]; U=np.array([p[1:3] for p in Q],float); P=np.array([xyz(p[3:6]) for p in Q]); best=None
    for f in np.geomspace(.6,6,14)*w:
        K=np.array([[f,0,c0[0]],[0,f,c0[1]],[0,0,1.]])
        try: ok,rv,t=cv2.solvePnP(P,U,K,None,flags=cv2.SOLVEPNP_SQPNP)
        except cv2.error: continue
        if not ok: continue
        C=Cam(f,*c0,0,rv.ravel(),t.ravel())
        if C.dist(P.mean(0))<0: continue
        e=np.abs(C.proj(P)-U).mean()
        if best is None or e<best[0]: best=(e,f,rv.ravel(),t.ravel())
    if best is None: raise SystemExit('камера не нашлась — проверьте точки')
    s0=np.linalg.norm(best[3]); x0=np.r_[1.,0,0,0,best[2],best[3]/s0,0,0]
    gr=sorted({p[6] for p in Q if len(p)>6}); gi=np.array([gr.index(p[6]) if len(p)>6 else -1 for p in Q]); x0=np.r_[x0,np.zeros(len(gr))]      # 7-й элемент точки — имя группы со свободным сдвигом по Z (колёса: подвеска пустой машины)
    def pp(x): d=np.r_[x[12:]*60,0.][gi]; return P+np.c_[np.zeros((len(P),2)),d]
    def un(x): return Cam(best[1]*x[0],c0[0]+x[1]*w,c0[1]+x[2]*w,x[3],x[4:7],x[7:10]*s0,x[10],x[11])
    g=float(J.get('shift',.04))      # dist — допустимая дисторсия k1 (0.05; широкоугольный — 0.5); aff — растяжение и перекос (0.1, если снимок правили при вёрстке); shift — насколько центр кадра может быть смещён (доля ширины): 0.04 обычный снимок, 0.5 — обрезанный или выправленный
    def res(x): return np.r_[(un(x).proj(pp(x))-U).ravel(),x[1]/g,x[2]/g,x[3]/float(J.get('dist',.05)),x[10:12]/float(J.get('aff',1e-4)),x[12:]]
    x=least_squares(res,x0,loss='soft_l1',f_scale=2.5,x_scale=np.r_[.1,g/2,g/2,.05,.05*np.ones(3),.05*np.ones(3),.02,.02,np.ones(len(gr))],max_nfev=400).x; C=un(x); P=pp(x); E=C.proj(P)-U; er=np.linalg.norm(E,axis=1)
    J['cam']=dict(fc=[C.f,C.cx,C.cy],k1=C.k1,rv=C.rv.tolist(),t=C.t.tolist(),aff=[C.asp,C.skew],err=round(float(np.sqrt((er**2).mean())),2))
    with open(path(n),'w',encoding='utf-8') as h: h.write('{\n'+',\n'.join(f'"{k}": '+('[\n'+',\n'.join(json.dumps(p,ensure_ascii=False) for p in v)+'\n]' if k=='pts' else json.dumps(v,ensure_ascii=False)) for k,v in J.items())+'\n}\n')
    if not quiet:
        print(f'{n}: точек {len(Q)}, средняя невязка {np.sqrt((er**2).mean()):.2f} px, медиана {np.median(er):.2f}; f={C.f:.0f} px, центр ({C.cx:.0f},{C.cy:.0f}), k1={C.k1:.3f}; камера X{C.C[0]:.0f} Y{C.C[1]:.0f} Z{C.C[2]:.0f}'+(' сдвиги '+', '.join(f'{g_} {60*v:+.0f} мм' for g_,v in zip(gr,x[12:])) if gr else ''))
        for p,e,q,X in sorted(zip(Q,er,E,P),key=lambda t:-t[1]): print(f'  {e:5.1f} px ≈{e*C.dist(X)/C.f:5.0f} мм  dx {q[0]:+5.1f} dy {q[1]:+5.1f}  {p[0]}')
    return C
def hit(C,p,surf):
    """точка луча на поверхности"""
    import layout as L
    o,d=C.ray(p)
    if '=' in surf: k,v=surf.split('='); i='xyz'.index(k); s=(float(v)-o[i])/d[i]; return o+d*s
    g={'front':lambda q:q[0]-L.front_x(q[2],np.clip(q[1],-1200,1200)),'rear':lambda q:q[0]-L.rear_x(q[2],np.clip(q[1],-1200,1200)),'left':lambda q:q[1]-L.side_y(q[2]),'right':lambda q:q[1]+L.side_y(q[2]),'roof':lambda q:q[2]-L.roof_z(q[1])}[surf]
    i=dict(front=0,rear=0,left=1,right=1,roof=2)[surf]; s=({'front':1274,'rear':-5726,'left':1250,'right':-1250,'roof':2850}[surf]-o[i])/d[i]
    for _ in range(40):
        a=g(o+d*s); b=g(o+d*(s+1)); s1=s-a/((b-a) or 1e-9); 
        if abs(s1-s)<.01: s=s1; break
        s=s1
    return o+d*s
VS='''#version 330
in vec3 p; in vec3 n; in vec4 m0; in vec4 m1; in vec4 m2; in vec4 col; in vec2 mr; in uint id; uniform mat3 R; uniform vec3 t; uniform vec4 K; uniform vec4 B; uniform float k1; uniform float sk; out vec3 N; out float D; flat out vec4 C; flat out uint ID;
void main(){ vec4 q=vec4(p,1); vec3 W=vec3(dot(m0,q),dot(m1,q),dot(m2,q)); mat3 A=mat3(vec3(m0.x,m1.x,m2.x),vec3(m0.y,m1.y,m2.y),vec3(m0.z,m1.z,m2.z)); N=R*(A*n); vec3 c=R*W+t; D=c.z; C=col; ID=id; float z=max(c.z,1.); vec2 a=c.xy/z; a*=1.+k1*dot(a,a); vec2 px=vec2(a.x*(1.+K.w)+a.y*sk,a.y)*K.x+K.yz; vec2 s=(px-B.xy)/B.zw*2.-1.;
 float zn=200.,zf=80000.; gl_Position=vec4(s.x*c.z,-s.y*c.z,(zf+zn)/(zf-zn)*c.z-2.*zf*zn/(zf-zn),c.z); }'''
FS='''#version 330
in vec3 N; in float D; flat in vec4 C; flat in uint ID; layout(location=0) out vec4 o0; layout(location=1) out vec4 o1; layout(location=2) out uint o2;
void main(){ vec3 n=normalize(N); if(!gl_FrontFacing) n=-n; o0=C; o1=vec4(n,D); o2=ID; }'''
def render(C,box,W,H,D,only=None,hide=None,ss=2,low=False):
    """модель камерой фото: (картинка W×H, контуры W×H 0…1, номера экземпляров)"""
    import moderngl; from gl import crease; from core import MATS; from PIL import Image
    g=moderngl.create_standalone_context(); pr=g.program(vertex_shader=VS,fragment_shader=FS); w,h=W*ss,H*ss
    a0=g.texture((w,h),4); a1=g.texture((w,h),4,dtype='f4'); a2=g.texture((w,h),1,dtype='u4'); dz=g.depth_texture((w,h)); fb=g.framebuffer([a0,a1,a2],dz); fb.use(); g.enable(moderngl.DEPTH_TEST); fb.clear(0,0,0,0,1.0)
    pr['R'].write(C.R.T.astype('f4').tobytes()); pr['t'].value=tuple(C.t); pr['K'].value=(C.f,C.cx,C.cy,C.asp); pr['sk'].value=C.skew; pr['B'].value=(box[0],box[1],box[2]-box[0],box[3]-box[1]); pr['k1'].value=C.k1
    ids=[None]
    for f,d in D.items():
        by={}
        for u,i,T,e in d['inst']:
            if (only is not None and u not in only) or (hide and u in hide): continue
            by.setdefault(i,[]).append((np.asarray(T,float),len(ids))); ids.append(u)
        for i,L in by.items():
            p=d['parts'][i]; small=p['info'].get('kind') in('bolt','nut','stud','screw','washer','cotter','clevis','rivet'); bd=p['low'] if (low or small) and p['low'] else p['bodies']; k=len(L); I=np.zeros(k,dtype=[('m','f4',12),('c','f4',4),('r','f4',2),('i','u4')]); I['m']=np.array([M[:3,:].reshape(12) for M,_ in L],'f4'); I['i']=[n for _,n in L]
            for V,F,m in bd:
                P,N=crease(V,F)
                if not len(P): continue
                q=MATS[m]; I['c']=(*(np.array(q[:3],float)/255),q[5]); I['r']=(q[3],q[4]); vb=g.buffer(np.hstack([P,N]).astype('f4').tobytes()); ib=g.buffer(I.tobytes()); vao=g.vertex_array(pr,[(vb,'3f 3f','p','n'),(ib,'4f 4f 4f 4f 2x4 1u4/i','m0','m1','m2','col','id')]); vao.render(vertices=len(P),instances=k); vao.release(); vb.release(); ib.release()
    c=np.frombuffer(a0.read(),np.uint8).reshape(h,w,4)[::-1].astype(np.float32)/255; nd=np.frombuffer(a1.read(),np.float32).reshape(h,w,4)[::-1]; idb=np.frombuffer(a2.read(),np.uint32).reshape(h,w)[::-1]
    n=nd[...,:3]; z=nd[...,3]; l1=np.array([-.45,-.75,-.8]); l1/=np.linalg.norm(l1); l2=np.array([.8,-.15,-.5]); l2/=np.linalg.norm(l2); s=.42+.5*np.clip(n@l1,0,1)+.2*np.clip(n@l2,0,1); im=np.where(idb[...,None]>0,np.clip(c[...,:3]*s[...,None],0,1),1.)
    ed=np.zeros((h,w),np.float32)
    for ax in(0,1):
        a=np.roll(idb,1,ax)!=idb; q=np.abs(np.roll(z,1,ax)-z); e=a|((np.roll(n,1,ax)*n).sum(2)<.8)&(idb>0)|(q>25); ed=np.maximum(ed,e)
    im=im*(1-.75*ed[...,None]); I=Image.fromarray((im*255).astype(np.uint8)).resize((W,H),Image.BOX); E_=Image.fromarray((ed*255).astype(np.uint8)).resize((W,H),Image.BOX); g.release(); return I,np.asarray(E_,np.float32)/255,idb[::ss,::ss],ids
def file(o,name):
    """куда сохранить картинку: заданный файл или prev/имя; папка создаётся"""
    o=o or os.path.join(HERE,'prev',name); os.makedirs(os.path.dirname(os.path.abspath(o)),exist_ok=True); return o
def over(n,figs,crop=None,zoom=2.,only=None,hide=None,o=None,low=False):
    from registry import load; from PIL import Image,ImageDraw; from view import font
    C=cam(n); J=read(n); ph=img(n,J); b=crop or J.get('frame') or [0,0,*ph.size]; W,H=int((b[2]-b[0])*zoom),int((b[3]-b[1])*zoom); D={f:load(f) for f in figs}; res=lambda L: None if not L else {t if '.' in t else f'{figs[0]:02d}.{int(t):03d}' for t in L}
    m,ed,_,_=render(C,b,W,H,D,res(only),res(hide),low=low); a=ph.crop(tuple(map(int,b))).resize((W,H),Image.LANCZOS); e=np.asarray(a,np.float32)/255; k=np.clip(ed*1.6,0,1)[...,None]; c=Image.fromarray(((e*(1-k)+np.array([1.,.05,.25])*k)*255).astype(np.uint8))
    hor=W<=H*1.15; S=Image.new('RGB',(W*3+20,H) if hor else (W*2+10,H*2+10),(255,255,255)); S.paste(a,(0,0)); S.paste(m,(W+10,0)); S.paste(c,(2*W+20,0) if hor else (0,H+10))
    if not hor: S.paste(Image.blend(a,m,.5),(W+10,H+10))
    o=file(o,f'oblik_{n}.png'); S.save(o); print(o,S.size); return o
def shot(n,figs,crop=None,zoom=2.,only=None,hide=None,o=None,low=False):
    from registry import load
    C=cam(n); J=read(n); b=crop or J.get('frame') or [0,0,*img(n,J).size]; res=lambda L: None if not L else {t if '.' in t else f'{figs[0]:02d}.{int(t):03d}' for t in L}
    m,_,_,_=render(C,b,int((b[2]-b[0])*zoom),int((b[3]-b[1])*zoom),{f:load(f) for f in figs},res(only),res(hide),ss=3,low=low); o=file(o,f'shot_{n}.png'); m.save(o); print(o,m.size); return o
def grid(n,b,zoom=3.,o=None):
    from PIL import Image,ImageDraw; from view import font
    im=img(n).crop(tuple(map(int,b))); W,H=int((b[2]-b[0])*zoom),int((b[3]-b[1])*zoom); im=im.resize((W,H),Image.LANCZOS); d=ImageDraw.Draw(im,'RGBA'); st=10 if zoom>=2.5 else 20; ft=font(13)
    for x in range(int(-(-b[0]//st)*st),int(b[2]),st): big=x%(st*5)==0; X=(x-b[0])*zoom; d.line((X,0,X,H),fill=(255,0,60,150 if big else 45)); big and d.text((X+2,1),str(x),fill=(255,0,60,255),font=ft)
    for y in range(int(-(-b[1]//st)*st),int(b[3]),st): big=y%(st*5)==0; Y=(y-b[1])*zoom; d.line((0,Y,W,Y),fill=(0,90,255,150 if big else 45)); big and d.text((1,Y+1),str(y),fill=(0,90,255,255),font=ft)
    o=file(o,f'grid_{n}.png'); im.save(o); print(o,im.size); return o
if __name__=='__main__':
    for q in (sys.stdout,sys.stderr):
        if hasattr(q,'reconfigure'): q.reconfigure(encoding='utf-8',errors='replace')      # вывод в файл на Windows
    a=argparse.ArgumentParser(); a.add_argument('cmd'); a.add_argument('name'); a.add_argument('rest',nargs='*'); a.add_argument('--figs',default='63,64,54,59'); a.add_argument('--crop',default=''); a.add_argument('--zoom',type=float,default=2.); a.add_argument('--only',default=''); a.add_argument('--hide',default=''); a.add_argument('--o',default=''); a.add_argument('--low',action='store_true')
    argv=sys.argv[1:]; argv=[(' '+t if t[:1]=='-' and t[1:2].isdigit() else t) for t in argv]; x=a.parse_args(argv); L=lambda s:[t for t in s.split(',') if t]; num=lambda s:[(float(t) if t.strip().lstrip('-').replace('.','',1).isdigit() else t.strip()) for t in s.split(',')]
    if x.cmd=='fit': fit(x.name)
    elif x.cmd=='at':
        C=cam(x.name)
        for p in x.rest[1:]: q=hit(C,num(p),x.rest[0]); print(f'{p}: X{q[0]:.0f} Y{q[1]:.0f} Z{q[2]:.0f}   (1 px ≈ {C.dist(q)/C.f:.1f} мм)')
    elif x.cmd=='proj':
        C=cam(x.name)
        for p in x.rest: q=C.proj(xyz(num(p)))[0]; print(f'{p.strip()}: {q[0]:.1f},{q[1]:.1f}')
    elif x.cmd=='over': over(x.name,[int(t) for t in L(x.figs)],num(x.crop) if x.crop else None,x.zoom,L(x.only),L(x.hide),x.o or None,x.low)
    elif x.cmd=='shot': shot(x.name,[int(t) for t in L(x.figs)],num(x.crop) if x.crop else None,x.zoom,L(x.only),L(x.hide),x.o or None,x.low)
    elif x.cmd=='grid': grid(x.name,num(x.rest[0]),x.zoom,x.o or None)
