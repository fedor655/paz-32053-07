"""gl.py — быстрый внеэкранный рендер (moderngl): G-буфер → освещение, SSAO, контуры, прозрачность."""
import numpy as np, moderngl, math
from core import MATS
def crease(V,F,deg=33):
    """развёрнутые вершины (3M,3) и нормали со сглаживанием по углу излома"""
    V=V.astype(np.float64); P=V[F]; fn=np.cross(P[:,1]-P[:,0],P[:,2]-P[:,0]); l=np.linalg.norm(fn,axis=1); ok=l>1e-12
    if not ok.all(): F=F[ok];P=P[ok];fn=fn[ok];l=l[ok]
    if len(F)==0: return np.zeros((0,3),np.float32),np.zeros((0,3),np.float32)
    fn/=l[:,None]; M=len(F); v=F.ravel(); f=np.repeat(np.arange(M),3)
    e=np.stack([P[:,1]-P[:,0],P[:,2]-P[:,1],P[:,0]-P[:,2]],1); e/=np.maximum(np.linalg.norm(e,axis=2,keepdims=True),1e-12); w=np.arccos(np.clip(-(e*np.roll(e,1,1)).sum(2),-1,1)).ravel()
    o=np.argsort(v,kind='stable'); vs=v[o]; st=np.r_[0,np.flatnonzero(np.diff(vs))+1]; cn=np.diff(np.r_[st,len(vs)]); g=np.repeat(np.arange(len(st)),cn)
    c=cn[g]; A=np.repeat(np.arange(len(vs)),c); off=np.arange(len(A))-np.repeat(np.cumsum(c)-c,c); B=st[g][A]+off; fa=f[o][A]; fb=f[o][B]
    m=(fn[fa]*fn[fb]).sum(1)>math.cos(math.radians(deg)); A=A[m];fb=fb[m]; ww=w[o][B[m]]; N=np.stack([np.bincount(A,ww*fn[fb,k],len(vs)) for k in range(3)],1); N/=np.maximum(np.linalg.norm(N,axis=1,keepdims=True),1e-12)
    R=np.empty((len(vs),3)); R[o]=N; return P.reshape(-1,3).astype(np.float32),R.astype(np.float32)
VS='''#version 330
in vec3 p; in vec3 n; in vec4 m0; in vec4 m1; in vec4 m2; in vec4 col; in vec2 mr; in uint id; uniform mat4 VP; out vec3 N; out vec3 W; flat out vec4 C; flat out vec2 MR; flat out uint ID;
void main(){ vec4 q=vec4(p,1); W=vec3(dot(m0,q),dot(m1,q),dot(m2,q)); mat3 A=mat3(vec3(m0.x,m1.x,m2.x),vec3(m0.y,m1.y,m2.y),vec3(m0.z,m1.z,m2.z)); N=A*n; C=col; MR=mr; ID=id; gl_Position=VP*vec4(W,1); }'''
FS='''#version 330
in vec3 N; in vec3 W; flat in vec4 C; flat in vec2 MR; flat in uint ID; uniform vec4 cut; uniform vec3 view; layout(location=0) out vec4 o0; layout(location=1) out vec4 o1; layout(location=2) out uint o2;
void main(){ if(dot(cut.xyz,W)>cut.w) discard; vec3 n=normalize(N); vec4 c=C; if(!gl_FrontFacing){ n=length(cut.xyz)>0.5?cut.xyz:-n; if(length(cut.xyz)>0.5) c.rgb=mix(c.rgb,vec3(.85,.35,.2),.55);} o0=vec4(c.rgb,MR.x); o1=vec4(n,MR.y); o2=ID; }'''
FT='''#version 330
in vec3 N; in vec3 W; flat in vec4 C; flat in vec2 MR; flat in uint ID; uniform vec4 cut; uniform vec3 view; out vec4 o;
void main(){ if(dot(cut.xyz,W)>cut.w) discard; vec3 n=normalize(N); float f=pow(1.0-abs(dot(n,view)),3.0); vec3 l=normalize(vec3(.4,-.5,.9)); float s=pow(max(0.,dot(reflect(-l,n),view)),40.); o=vec4(C.rgb*(.65+.35*abs(dot(n,l)))+s*.6,clamp(C.a+f*.4+s*.4,0.,1.)); }'''
QV='''#version 330
in vec2 p; out vec2 uv; void main(){ uv=p*.5+.5; gl_Position=vec4(p,0,1); }'''
QF='''#version 330
in vec2 uv; uniform sampler2D c0; uniform sampler2D c1; uniform usampler2D c2; uniform sampler2D dz; uniform vec2 px; uniform vec3 R; uniform vec3 U; uniform vec3 V; uniform vec2 ext_; uniform float zr; uniform float edge; uniform vec3 bg; uniform float ghost; out vec4 o;
float Z(vec2 u){ return texture(dz,u).r*zr; }
void main(){ uint id=texture(c2,uv).r; vec4 a=texture(c0,uv),b=texture(c1,uv); vec3 n=b.xyz; float z=Z(uv); vec2 e=px*edge; float ed=0.;
 vec2 k[4]=vec2[4](vec2(1,0),vec2(-1,0),vec2(0,1),vec2(0,-1)); float pxs=ext_.x*px.x*edge;
 for(int i=0;i<4;i++){ vec2 u=uv+k[i]*e; uint j=texture(c2,u).r; if(j!=id) ed=max(ed,1.); else if(id>0u){ vec3 m=texture(c1,u).xyz; ed=max(ed,smoothstep(.75,.35,dot(m,n))*.75); float z2=Z(u),z3=Z(uv-k[i]*e); if(abs(z2+z3-2.*z)>pxs*6.) ed=max(ed,.8);} }
 if(id==0u){ o=vec4(mix(bg,vec3(.05),ed*.9),1); return; }
 vec3 nv=vec3(dot(n,R),dot(n,U),dot(n,V)); float ao=0.,cnt=0.; float rnd=fract(sin(dot(gl_FragCoord.xy,vec2(12.9898,78.233)))*43758.5453)*6.2831;
 for(int r=1;r<=3;r++) for(int i=0;i<6;i++){ float t=rnd+float(i)*1.0472+float(r); vec2 d=vec2(cos(t),sin(t))*float(r)*float(r)*4.5; vec2 u=uv+d*px; float dzv=z-Z(u); vec3 q=vec3(d*px*ext_,dzv); float L=length(q)+1e-6; float c=dot(q/L,nv); ao+=max(0.,c-.12)*(1.-smoothstep(ext_.x*.03,ext_.x*.08,L)); cnt+=1.; }
 ao=1.-min(.75,1.9*ao/cnt); vec3 l1=normalize(R*-.45+U*.75+V*.8),l2=normalize(R*.8+U*.15+V*.5); float d=.36+.52*max(0.,dot(n,l1))+.24*max(0.,dot(n,l2))+.06*n.z; vec3 h=normalize(l1+V); float rough=b.w; float sp=pow(max(0.,dot(n,h)),mix(90.,8.,rough))*mix(.75,.05,rough);
 vec3 rf=reflect(-V,n); float env=.55+.45*smoothstep(-.4,.6,rf.z)-.35*smoothstep(-.05,.12,abs(rf.z)-.02)*.4; vec3 base=mix(a.rgb,a.rgb*(.45+.75*env),a.w); vec3 c=base*d*ao+sp*mix(vec3(1),a.rgb,a.w*.6); if(ghost>0.) c=mix(c,bg,ghost); c=mix(c,vec3(.03,.035,.045),ed*.82); o=vec4(pow(c,vec3(.96)),1); }'''
class Scene:
    """items: список (V,F,материал,матрицы[n,4,4],id[n]) ; ghost_items — полупрозрачный контекст"""
    def __init__(s,bg=(1,1,1)):
        s.c=moderngl.create_standalone_context(); s.bg=bg; s.items=[]; s.p=s.c.program(vertex_shader=VS,fragment_shader=FS); s.pt=s.c.program(vertex_shader=VS,fragment_shader=FT); s.q=s.c.program(vertex_shader=QV,fragment_shader=QF); s.qv=s.c.vertex_array(s.q,[(s.c.buffer(np.array([-1,-1,3,-1,-1,3],'f4').tobytes()),'2f','p')]); s.cache={}
    def add(s,key,V,F,mat,Ts,ids,tint=None,alpha=None):
        if key not in s.cache: P,N=crease(V,F); s.cache[key]=(s.c.buffer(np.hstack([P,N]).astype('f4').tobytes()) if len(P) else None,len(P))
        vb,n=s.cache[key]
        if not n: return
        m=MATS[mat]; col=np.array(tint if tint is not None else m[:3],float)/255; col=col**1.0; a=m[5] if alpha is None else alpha; k=len(Ts); D=np.zeros(k,dtype=[('m','f4',12),('c','f4',4),('r','f4',2),('i','u4')]); D['m']=np.asarray(Ts,'f4')[:,:3,:].reshape(k,12); D['c']=(*col,a); D['r']=(m[3],m[4]); D['i']=ids
        ib=s.c.buffer(D.tobytes()); t=a<.95; pr=s.pt if t else s.p; vao=s.c.vertex_array(pr,[(vb,'3f 3f','p','n'),(ib,'4f 4f 4f 4f 2f 1u4/i','m0','m1','m2','col','mr','id')] if not t else [(vb,'3f 3f','p','n'),(ib,'4f 4f 4f 4f 2x4 1x4/i','m0','m1','m2','col')]); s.items.append((vao,n,k,t))
    def render(s,center,R,U,V,half,zspan,W,H,cut=None,edge=1.0,ss=2):
        """ортопроекция: center — центр, R/U/V — оси экрана (вправо, вверх, к зрителю), half — полувысота кадра"""
        c=s.c; w,h=W*ss,H*ss; hx=half*W/H; M=np.eye(4); M[0,:3]=np.array(R)/hx; M[1,:3]=np.array(U)/half; M[2,:3]=-np.array(V)/zspan; M[:3,3]=-M[:3,:3]@np.asarray(center,float)
        t0=c.texture((w,h),4);t1=c.texture((w,h),4,dtype='f2');t2=c.texture((w,h),1,dtype='u4');dz=c.depth_texture((w,h)); dz.compare_func=''; 
        for t in(t0,t1,dz): t.filter=(moderngl.NEAREST,moderngl.NEAREST); t.repeat_x=t.repeat_y=False
        t2.filter=(moderngl.NEAREST,moderngl.NEAREST); fb=c.framebuffer([t0,t1,t2],dz); fb.use(); c.disable(moderngl.BLEND); c.enable(moderngl.DEPTH_TEST); fb.clear(0,0,0,0,1.0)
        ct=(0,0,0,1) if cut is None else tuple(map(float,cut))
        for p in(s.p,s.pt):
            p['VP'].write(M.T.astype('f4').tobytes()); p['cut'].value=ct
            if 'view' in p: p['view'].value=tuple(map(float,V))
        for vao,n,k,t in s.items:
            if not t: vao.render(vertices=n,instances=k)
        out=c.texture((w,h),4); fo=c.framebuffer([out],dz); fo.use(); c.disable(moderngl.DEPTH_TEST)
        for i,t in enumerate((t0,t1,t2,dz)): t.use(i)
        q=s.q
        for k,v in dict(c0=0,c1=1,c2=2,dz=3,px=(1/w,1/h),R=tuple(map(float,R)),U=tuple(map(float,U)),V=tuple(map(float,V)),ext_=(2*hx,2*half),zr=2*float(zspan),edge=float(edge*ss*.75),bg=tuple(s.bg),ghost=0.0).items():
            if k in q: q[k].value=v
        fo2=c.framebuffer([out]); fo2.use(); s.qv.render(); fo.use(); c.enable(moderngl.DEPTH_TEST); c.enable(moderngl.BLEND); c.blend_func=(moderngl.SRC_ALPHA,moderngl.ONE_MINUS_SRC_ALPHA); fo.depth_mask=False
        for vao,n,k,t in s.items:
            if t: vao.render(vertices=n,instances=k)
        fo.depth_mask=True; img=np.frombuffer(out.read(),np.uint8).reshape(h,w,4)[::-1,:,:3]; ids=np.frombuffer(t2.read(),np.uint32).reshape(h,w)[::-1]
        for t in(t0,t1,t2,dz,out,fb,fo,fo2): t.release()
        from PIL import Image
        return Image.fromarray(img).resize((W,H),Image.BOX if ss==2 else Image.LANCZOS),ids[::ss,::ss]
