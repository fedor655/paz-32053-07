"""view.py — картинка построенных рисунков.  python view.py 19 [17 18] [ключи]
 --dir iso|front|rear|left|right|top|bottom|az,el   направление взгляда в осях МАШИНЫ (X вперёд, Y влево, Z вверх); az от +X к +Y. Можно несколько через ';' — получится лист
 --local            направление считать в осях рисунка (F.base)
 --ex 1             степень разноса (0 — собрано)       --labels   номера позиций,  --uids  номера строк
 --sub 1            разобрать и сами сборки на составные части (core.asm); вместе с --only 71.001 — посмотреть одну сборку
 --only 19.005,p6   показать только строки               --hide …   скрыть строки
 --ghost 17,18      другие рисунки серым контекстом      --zoom 19.005[*1.5]  кадр по строке   --cut x=100 | -y=0  срез (убрать всё, где x>100 / y<0)
 --ports            показать посадочные места (синие стрелки с именами)
 --size 1400 --o файл.png --low (упрощённые тела) --bg white"""
import sys,os,argparse,re
sys.path.insert(0,os.path.dirname(os.path.abspath(__file__)))
import numpy as np
from registry import load,db,HERE
from gl import Scene
from PIL import Image,ImageDraw,ImageFont
DIRS={'front':(0,0),'rear':(180,0),'left':(90,0),'right':(-90,0),'top':(180,89.99),'bottom':(180,-89.99),'iso':(35,26),'iso2':(145,26),'iso3':(-35,26),'iso4':(-145,26),'under':(35,-26)}
def axes(d,B=None):
    az,el=DIRS[d] if d in DIRS else map(float,d.split(',')); a,e=np.radians([az,el]); V=np.array([np.cos(e)*np.cos(a),np.cos(e)*np.sin(a),np.sin(e)]); R=np.cross([0,0,1],V); R/=np.linalg.norm(R); U=np.cross(V,R)
    if B is not None: R,U,V=(B[:3,:3]@x for x in(R,U,V))
    return R,U,V
def font(s):
    for f in('arialbd.ttf','arial.ttf'):
        try: return ImageFont.truetype(f,s)
        except OSError: pass
    return ImageFont.load_default()
def render(figs,dirs='iso',ex=0.0,labels=False,uids=False,only=None,hide=None,ghost=(),zoom=None,cut=None,size=1400,low=False,local=False,aspect=1.35,bg=(1,1,1),D=None,edge=1.0,ports=False,sub=0.0,box=None,angle=True):
    D=D or {f:load(f) for f in figs}; G={f:load(f) for f in ghost}; rows={r['uid']:r for r in db()['rows']}
    def res(tok):
        out=set()
        for t in tok:
            if t.startswith('p'): out|={u for u,r in rows.items() if r['fig'] in D and r['pos']==t[1:]}
            elif '.' in t: out.add(t if t.index('.')>1 else '0'+t)
            else: out|={f'{f:02d}.{int(t):03d}' for f in D}
        return out
    only=res(only) if only else None; hide=res(hide) if hide else set(); sc=Scene(bg); ids=[None]; lo=[];hi=[]; IB={}; GB=[]
    for src,gh in((D,False),(G,True)):
        for f,d in src.items():
            by={}
            for k,(u,i,T,e) in enumerate(d['inst']):
                if not gh and ((only is not None and u not in only) or u in hide): continue
                if box is not None and not gh:      # только детали, центр которых (в сборе) внутри коробки x0,x1,y0,y1,z0,z1
                    q=[b[0] for b in d['parts'][i]['bodies']]; c=T@np.r_[(np.min([v.min(0) for v in q],0)+np.max([v.max(0) for v in q],0))/2,1]
                    if not all(box[2*j]<=c[j]<=box[2*j+1] for j in range(3)): continue
                M=T.copy(); M[:3,3]+=np.asarray(e)*(0 if gh else ex); by.setdefault(i,[]).append((M,0 if gh else len(ids)))
                if not gh: ids.append((f,k,u,M))
            for i,L in by.items():
                p=d['parts'][i]; Ts=np.array([m for m,_ in L]); B=p['low'] if (low and p['low'] and not sub) else p['bodies']; SE=[np.array(t[2])*sub for t in p['sub']] if sub and p.get('sub') and B is p['bodies'] else [np.zeros(3)]*len(B); V=np.vstack([b[0]+o for b,o in zip(B,SE)]); a,b=V.min(0),V.max(0); C=np.array([[x,y,z,1] for x in(a[0],b[0]) for y in(a[1],b[1]) for z in(a[2],b[2])])
                if not gh:
                    for M,n in L: q=(C@M.T)[:,:3]; IB[n]=(q.min(0),q.max(0)); 
                else:
                    for M,_ in L: q=(C@M.T)[:,:3]; GB.append((q.min(0),q.max(0)))
                for bi,(V_,F_,m) in enumerate(B): sc.add((f,i,bi,low,bool(sub)),V_+SE[bi].astype(V_.dtype) if sub else V_,F_,m,Ts,[n for _,n in L],tint=(150,158,170) if gh else None,alpha=.13 if gh else None)
    if not IB: raise SystemExit('нечего показывать')
    sel=list(IB)
    if zoom:
        z,_,k=zoom.partition('*'); k=float(k or 1.4); us=res(z.split(',')); sel=[n for n in IB if ids[n][2] in us]
        if not sel: raise SystemExit(f'zoom: {zoom} не найдено')
    P=np.array([IB[n] for n in sel]); lo=P[:,0].min(0);hi=P[:,1].max(0); C=np.array([[x,y,z] for x in(lo[0],hi[0]) for y in(lo[1],hi[1]) for z in(lo[2],hi[2])]); A=np.array(list(IB.values())); alo,ahi=A[:,0].min(0),A[:,1].max(0)
    if GB: Q_=np.array(GB); alo,ahi=np.minimum(alo,Q_[:,0].min(0)),np.maximum(ahi,Q_[:,1].max(0))      # глубина кадра — вместе с фоном
    base=next(iter(D.values()))['base'] if local else None; imgs=[]
    ct=None
    if cut:
        m=re.match(r'(-?)([xyz])=(-?[\d.]+)',cut); n=np.zeros(3); s=-1 if m.group(1) else 1; n['xyz'.index(m.group(2))]=s; ct=(*n,s*float(m.group(3)))
    for d in dirs.split(';'):
        R,U,V=axes(d.strip(),base); cen=(lo+hi)/2; pr=(C-cen)@np.stack([R,U],1); a,b=pr.min(0),pr.max(0); cen=cen+R*(a[0]+b[0])/2+U*(a[1]+b[1])/2; w,h=(b-a); pad=1.07 if not zoom else k
        if not zoom: # точнее: по углам коробок
            S8=np.array([[1,1,1],[0,1,1],[1,0,1],[1,1,0],[0,0,1],[0,1,0],[1,0,0],[0,0,0]]); Q=np.concatenate([IB[n][0]*S8+IB[n][1]*(1-S8) for n in sel]); pr=(Q-cen)@np.stack([R,U],1); a,b=pr.min(0),pr.max(0); cen=cen+R*(a[0]+b[0])/2+U*(a[1]+b[1])/2; w,h=(b-a)
        W=size; asp=min(2.4,max(.5,w/max(h,1e-6))) if len(dirs.split(';'))==1 else aspect; H=int(W/asp) if asp>=1 else size; W=int(H*asp) if asp<1 else W; half=max(h/2,w/2*H/W,1)*pad*(1.06 if labels or uids else 1)
        span=np.linalg.norm(ahi-alo)+np.linalg.norm(cen-(alo+ahi)/2)+10; im,idb=sc.render(cen,R,U,V,half,span,W,H,cut=ct,edge=edge); dr=ImageDraw.Draw(im); f=font(max(12,W//75))
        if labels or uids:
            cnt=np.bincount(idb.ravel(),minlength=len(ids)); best={}
            for n in IB:
                u=ids[n][2]; pos=rows[u]['pos']; t=pos if labels else u.split('.')[1]
                if t=='–': continue
                key=(ids[n][0],t)
                if key not in best or cnt[n]>cnt[best[key]]: best[key]=n
            occ=idb>0; bx=[]; ys,xs=np.nonzero(idb); vv=idb[ys,xs]; o=np.argsort(vv,kind='stable'); vv=vv[o];ys=ys[o];xs=xs[o]
            for (ff,t),n in sorted(best.items(),key=lambda kv:-cnt[kv[1]]):
                if cnt[n]==0: continue
                a_,b_=np.searchsorted(vv,[n,n+1]); X=xs[a_:b_];Y=ys[a_:b_]; j=np.argmin((X-X.mean())**2+(Y-Y.mean())**2); x0,y0=int(X[j]),int(Y[j]); s=t; tb=dr.textbbox((0,0),s,font=f); tw,th=tb[2]-tb[0],tb[3]-tb[1]; bestc=None
                for r in(18,34,55,80,115,160,220):
                    for q in range(16):
                        an=q*np.pi/8+.2; cx,cy=x0+r*1.2*np.cos(an),y0-r*np.sin(an); B=(cx-tw/2-2,cy-th/2-2,cx+tw/2+2,cy+th/2+2)
                        if B[0]<2 or B[1]<2 or B[2]>W-2 or B[3]>H-2: continue
                        ov=sum(1 for c in bx if not(B[2]<c[0] or c[2]<B[0] or B[3]<c[1] or c[3]<B[1])); oc=occ[int(B[1]):int(B[3]),int(B[0]):int(B[2])].mean(); sc_=ov*50+oc*4+r/120
                        if bestc is None or sc_<bestc[0]: bestc=(sc_,cx,cy,B)
                if bestc: _,cx,cy,B=bestc; bx.append(B); dr.line((x0,y0,cx,cy),fill=(200,30,30),width=1); dr.ellipse((x0-2,y0-2,x0+2,y0+2),fill=(200,30,30)); dr.rectangle(B,fill=(255,255,255)); dr.text((cx-tw/2-tb[0],cy-th/2-tb[1]),s,fill=(0,0,0),font=f)
        if ports:
            seen=set()
            for f_,d_ in D.items():
                for nm_,p_ in d_.get('ports',{}).items():
                    for t_ in p_['T']:
                        q0=(t_[:3,3]-cen); q1=q0+t_[:3,2]*half*.05; sx=lambda q:(W/2+np.dot(q,R)/half*H/2,H/2-np.dot(q,U)/half*H/2); a0,a1=sx(q0),sx(q1); dr.line((*a0,*a1),fill=(0,90,220),width=2); dr.ellipse((a0[0]-3,a0[1]-3,a0[0]+3,a0[1]+3),outline=(0,90,220),width=2)
                        k_=(nm_,int(a1[0]/40),int(a1[1]/16))
                        if nm_ not in seen: seen.add(nm_); dr.text((a1[0]+3,a1[1]-6),nm_,fill=(0,60,180),font=font(max(11,W//95)))
        L=10**np.floor(np.log10(half*.8)); L=next(m*L for m in(5,2,1) if m*L<=half*.8); px=L/half*H/2; dr.line((12,H-14,12+px,H-14),fill=(0,0,0),width=3); dr.text((16,H-34 if W<900 else H-38),f'{L:g} мм'+(f'  {d}' if angle else ''),fill=(0,0,0),font=font(max(11,W//90))); imgs.append(im)
    if len(imgs)==1: return imgs[0]
    n=len(imgs); c=2 if n<=4 else 3; r=(n+c-1)//c; w,h=imgs[0].size; S=Image.new('RGB',(c*w,r*h),(255,255,255))
    for i,m in enumerate(imgs): S.paste(m,((i%c)*w,(i//c)*h))
    return S
if __name__=='__main__':
    for q in (sys.stdout,sys.stderr):
        if hasattr(q,'reconfigure'): q.reconfigure(encoding='utf-8',errors='replace')      # вывод в файл на Windows
    q=[]                                   # «--dir -35,26» и «--cut -y=0»: значение с минусом
    for t in sys.argv[1:]:
        if q and q[-1] in('--dir','--cut'): q[-1]+='='+t
        else: q.append(t)
    sys.argv[1:]=q
    a=argparse.ArgumentParser(); a.add_argument('figs',nargs='+',type=int)
    for k,v in dict(dir='iso',only='',hide='',ghost='',zoom='',cut='',o='').items(): a.add_argument('--'+k,default=v)
    a.add_argument('--ex',type=float,default=0); a.add_argument('--sub',type=float,default=0); a.add_argument('--size',type=int,default=1400); a.add_argument('--edge',type=float,default=1.0)
    for k in('labels','uids','low','local','ports'): a.add_argument('--'+k,action='store_true')
    x=a.parse_args(); L=lambda s:[t for t in s.split(',') if t]
    multi=len(x.dir.split(';'))>1
    im=render(x.figs,x.dir,x.ex,x.labels,x.uids,L(x.only),L(x.hide),[int(t) for t in L(x.ghost)],x.zoom or None,x.cut or None,x.size//2 if multi else x.size,x.low,x.local,edge=x.edge,ports=x.ports,sub=x.sub)
    o=x.o or os.path.join(HERE,'prev',f"f{'_'.join(map(str,x.figs[:3]))}{'_ex' if x.ex else ''}{'_sub' if x.sub else ''}.png"); os.makedirs(os.path.dirname(os.path.abspath(o)),exist_ok=True); im.save(o); print(o,im.size)
