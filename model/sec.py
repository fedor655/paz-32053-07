"""sec.py — плоский разрез с закрашенными сечениями: python sec.py ФАЙЛ.png ox,oy,oz nx,ny,nz ПОЛУРАЗМЕР [--figs 24,21] [--only 24.012,p5] [--labels] [--eng]
 Плоскость проходит через точку o (оси машины, с --eng — оси двигателя), n — нормаль; смотрим против n. Каждая деталь своим цветом, видны настоящие стенки, зазоры и врезания (врезания залиты красным)."""
import sys,os,argparse,colorsys; sys.path.insert(0,os.path.dirname(os.path.abspath(__file__)))
from registry import *; from manifold3d import Mesh
from PIL import Image,ImageDraw
from view import font
for s_ in (sys.stdout,sys.stderr):
    if hasattr(s_,'reconfigure'): s_.reconfigure(encoding='utf-8',errors='replace')      # на Windows вывод в файл идёт в cp1251, и печать падает на «→», «∩», «×»
q=[]
for t in sys.argv[1:]: q.append(t)
a=argparse.ArgumentParser(prefix_chars='@'); a.add_argument('out'); a.add_argument('o'); a.add_argument('n'); a.add_argument('h',type=float); a.add_argument('@@figs',default=''); a.add_argument('@@only',default=''); a.add_argument('@@labels',action='store_true'); a.add_argument('@@eng',action='store_true'); a.add_argument('@@size',type=int,default=1600)
x=a.parse_args([t.replace('--','@@',1) if t.startswith('--') else t for t in q]); o=np.array([float(t) for t in x.o.split(',')]); n=unit([float(t) for t in x.n.split(',')])
if x.eng: from layout import ENGINE; o,n=pt(ENGINE,o),vec(ENGINE,n)
up=np.array([0,0,1.]) if abs(n[2])<.8 else np.array([1.,0,0]); T=frame(o,n,np.cross(up,n)); Ti=inv(T); S=x.size; h=x.h; im=Image.new('RGB',(S,S),'white'); d=ImageDraw.Draw(im); k=S/2/h; R={r['uid']:r for r in db()['rows']}
figs=[int(t) for t in x.figs.split(',')] if x.figs else sorted(int(f[3:5]) for f in os.listdir(os.path.join(HERE,'out')) if f.startswith('fig') and f.endswith('.pkl') and f!='fig00.pkl'); only=set(x.only.split(',')) if x.only else None; pal={}; L=[]
for f in figs:
    D=load(f); S_={}
    for u,i,M,e in D['inst']:
        if only and u not in only and u.split('.')[1].lstrip('0') not in only and 'p'+R[u]['pos'] not in only: continue
        for j,(V,F,m) in enumerate(D['parts'][i]['bodies']):
            A=(Ti@M)[:3,:4]; z=V@A[2,:3]+A[2,3]
            if z.min()>0 or z.max()<0: continue
            b=S_.setdefault((i,j),None) or Manifold(Mesh(V,F)); S_[(i,j)]=b; cs=b.transform(A).slice(0.0); bb=cs.bounds()
            if cs.is_empty() or bb[0]>h or bb[2]<-h or bb[1]>h or bb[3]<-h: continue
            c=pal.setdefault(u,tuple(int(255*t) for t in colorsys.hsv_to_rgb((len(pal)*.381)%1,.38,.95))); L.append((u,cs,c))
from manifold3d import CrossSection
def draw(cs,c,line):
    P=[np.asarray(p) for p in cs.to_polygons()]; ar=lambda p:.5*np.sum(p[:,0]*np.roll(p[:,1],-1)-np.roll(p[:,0],-1)*p[:,1])
    m=Image.new('1',(S,S)); g=ImageDraw.Draw(m)
    for sg in(1,0):
        for p in P:
            if (ar(p)>0)==bool(sg) and len(p)>2: g.polygon([(S/2+a_*k,S/2-b_*k) for a_,b_ in p],fill=sg)
    im.paste(c,(0,0),m)
    for p in P:
        w=[(S/2+a_*k,S/2-b_*k) for a_,b_ in p]; d.line(w+w[:1],fill=line,width=1)
for u,cs,c in L: draw(cs,c,(40,40,40))
bad={}
for i,(u,cs,_) in enumerate(L):
    b=cs.bounds()
    for v,ct,_ in L[i+1:]:
        c=ct.bounds()
        if u!=v and b[0]<c[2] and c[0]<b[2] and b[1]<c[3] and c[1]<b[3]:
            w=cs^ct
            if w.area()>1.5: bad[(u,v)]=bad.get((u,v),0)+w.area(); draw(w,(230,30,30),(160,0,0))
y=8; f_=font(13)
for u,c in list(pal.items())[:60]:
    if x.labels or len(pal)<=26: d.rectangle([8,y,28,y+14],fill=c,outline='black'); d.text((32,y),f"{u} {R[u]['pos']} {R[u]['name'][:26]}",fill='black',font=f_); y+=17
z=10**int(np.floor(np.log10(h/2))); d.line([(S-40-z*k,S-24),(S-40,S-24)],fill='black',width=4); d.text((S-40-z*k,S-46),f'{z} мм',fill='black',font=f_); os.makedirs(os.path.dirname(os.path.abspath(x.out)),exist_ok=True); im.save(x.out); print(x.out,'деталей в разрезе',len(pal)); 
for (u,v),w in sorted(bad.items(),key=lambda t:-t[1])[:12]: print(f"  врезание в плоскости {w:.0f} мм²: {u} «{R[u]['name'][:28]}» ∩ {v} «{R[v]['name'][:28]}»")
