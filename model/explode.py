"""explode.py — разнесённый вид без врезаний: ни одна деталь не проходит сквозь другую.
 PY explode.py [84 9 …] [--fix] [--sub]   проверить (и исправить прямо в out/figNN.pkl) рисунки; без номеров — все;  --sub — выносы частей внутри сборок
 tidy(D)        вызывается из F.save(): правит выносы ex экземпляров, возвращает (было, осталось)
 tidy_sub(p)    то же для частей одной сборки (p['sub'])
 Правила: кольцо, надетое на другую деталь (хомут, шайба, сальник), съезжает вдоль своей оси за ближний конец; пакет крепежа на одной оси двигается вместе; остальное — ближайшее свободное место по направлению своего выноса."""
import sys,os,time,math
sys.path.insert(0,os.path.dirname(os.path.abspath(__file__)))
import numpy as np, manifold3d as m3
from manifold3d import Manifold,Mesh
HERE=os.path.dirname(os.path.abspath(__file__)); FAST={'bolt','nut','stud','screw','washer','cotter','clevis','rivet'}
STEPS=(6,10,15,21,28,36,46,58,72,90,112,140,175,215,265,330,410)
def solid(p):
    if p.get('proxy') is not None: return Manifold(Mesh(*p['proxy']))
    L=[Manifold(Mesh(b[0],b[1])) for b in p['bodies']]; return L[0] if len(L)==1 else Manifold.batch_boolean(L,m3.OpType.Add)
def hole(V):
    """радиус отверстия кольца: тело охватывает свою ось z → минимальный радиус, иначе 0"""
    V=np.asarray(V,float); r=np.hypot(V[:,0],V[:,1]); k=r.min()
    if k<1.2: return 0.
    a=np.sort(np.arctan2(V[:,1],V[:,0])); g=np.diff(np.r_[a,a[0]+2*np.pi]).max(); return float(k) if g<1.6 else 0.
class Set:
    """детали в собранном положении + выносы E; врезание — прибавка объёма пересечения против собранного вида"""
    def __init__(s,M,E,ax,kind,ring,ks,vis=None,limit=25.):
        s.M=M; s.n=len(M); s.E=np.array(E,float).reshape(-1,3); s.B=np.array([m.bounding_box() for m in M]).reshape(-1,6); s.ax=np.array(ax,float).reshape(-1,3); s.kind=kind; s.ring=ring; s.V=np.array([max(m.volume(),1e-3) for m in M]); s.ks=ks; s.vis=vis or {k:None for k in ks}; s.w0={}; s.c=(s.B[:,:3]+s.B[:,3:])/2; s.t0=time.time(); s.limit=limit; s.clamp=np.zeros(s.n,bool)
    def late(s): return time.time()-s.t0>s.limit
    def base(s,i,j):
        k=(min(i,j),max(i,j))
        if k not in s.w0: a,b=s.B[i],s.B[j]; s.w0[k]=(s.M[i]^s.M[j]).volume() if (a[:3]<b[3:]).all() and (b[:3]<a[3:]).all() else 0.
        return s.w0[k]
    def near(s,I,E,k):
        """пары (i из I, j) с перекрытием габаритов при степени k"""
        L=s.B[:,:3]+k*E; H=s.B[:,3:]+k*E; I=np.asarray(I); o=[]; inI=np.zeros(s.n,bool); inI[I]=True; v=s.vis[k]
        for i in I:
            if v is not None and not v[i]: continue
            q=(L<H[i]-.05).all(1)&(H>L[i]+.05).all(1)&(np.abs(E-E[i]).max(1)>.01); q[i]=False
            if v is not None: q&=v
            o+=[(int(i),int(j)) for j in np.flatnonzero(q) if not(inI[j] and j<i)]
        return o
    def bad(s,i,j,E,k):
        d=k*(E[j]-E[i]); w=(s.M[i]^s.M[j].translate(tuple(d))).volume(); return max(0.,w-s.base(i,j)) if w>3 and w>s.base(i,j)+max(6,.003*min(s.V[i],s.V[j])) else 0.
    def hits(s,I=None,E=None,first=False):
        E=s.E if E is None else E; I=np.arange(s.n) if I is None else I; o={}
        for k in s.ks:
            for i,j in s.near(I,E,k):
                if (i,j) in o: continue
                w=s.bad(i,j,E,k)
                if w: o[(i,j)]=(w,k)
                if w and first: return o
                if s.late(): return o
        return o
    def mates(s,i):
        """крепёж и кольца на той же оси и с той же стороны, что i (вынос в ту же сторону)"""
        a=s.ax[i]; e=s.E[i]; d=s.c-s.c[i]; r=np.linalg.norm(d-np.outer(d@a,a),axis=1); p=np.abs(s.ax@a)>.999; side=(s.E@a)*(e@a)>=0 if abs(e@a)>1e-6 else np.zeros(s.n,bool)
        return [int(j) for j in np.flatnonzero(p&side&(r<.8)&np.array([k in FAST or q>0 for k,q in zip(s.kind,s.ring)])) if j!=i]
    def push(s,i,d,t):
        """сдвинуть i (с пакетом) на d·t, толкая перед собой то, что мешает и само уходит в ту же сторону; None — не получилось"""
        P={i}|({j for j in s.mates(i) if (s.E[j]-s.E[i])@d>=-.01 or abs(s.ax[i]@d)<.9} if s.kind[i] in FAST or s.ring[i] else set()); lim=max(12,s.n//3)
        for _ in range(7):
            E=s.E.copy(); E[list(P)]+=d*t; H=s.hits(sorted(P),E)
            if not H: return P,E
            add=set()
            for (a,b) in H:
                for p,q in((a,b),(b,a)):
                    if p in P and q not in P:
                        if np.linalg.norm(s.E[q])>1 and s.E[q]@d>-1 and (s.c[q]+s.E[q]-s.c[p]-s.E[p])@d>0: add|={q}|set(s.mates(q) if s.kind[q] in FAST else [])
            if not add or len(P|add)>lim or s.late(): return None
            P|=add
        return None
    def onring(s,I):
        """кольца из I, надетые на другую деталь: вынос относительно неё — только вдоль своей оси, за ближний конец"""
        done=0
        for i in np.argsort(-s.V):
            r=s.ring[i]
            if i not in I or not r or s.kind[i] in FAST or s.late(): continue
            a=s.ax[i]; T=np.eye(4); z=a; x=np.cross(z,(0,0,1) if abs(z[2])<.9 else (1,0,0)); x/=np.linalg.norm(x); T[:3,:3]=np.c_[x,np.cross(z,x),z]; T[:3,3]=s.axc[i]; disk=Manifold.cylinder(1.6,r*.96,r*.96,20,True).transform(T[:3,:4])
            h=[int(j) for j in s.touch(i) if s.V[j]>.5*s.V[i] and (disk^s.M[j]).volume()>1]
            if not h: continue
            j=max(h,key=lambda q:s.V[q]); rel=s.E[i]-s.E[j]; al=rel@a
            if np.linalg.norm(rel-al*a)<1: continue      # уже вдоль оси
            best=None
            for sg in(1,-1):
                for t in STEPS:
                    if (disk.translate(tuple(a*sg*t))^s.M[j]).volume()<.5 and (s.M[i].translate(tuple(a*sg*t))^s.M[j]).volume()<3: best=min(best or (9e9,0),(t,sg)); break
            if best is None: continue
            t,sg=best; E=s.E.copy(); E[i]=s.E[j]+a*sg*(t+max(12,.7*r)); s.E=E; done+=1
        return done
    def touch(s,i): b=s.B[i]; return [j for j in np.flatnonzero((s.B[:,:3]<b[3:]+.1).all(1)&(s.B[:,3:]>b[:3]-.1).all(1)) if j!=i]
    def solve(s,rounds=8):
        H=s.hits(); n0=len(H)
        if not n0: return 0,0
        E0=s.E.copy(); I={int(i) for i in np.flatnonzero(s.clamp)}|{x for p in H for x in p}      # хомуты — всегда вдоль рукава; прочие кольца — только если врезаются
        s.onring(I); H=s.hits()
        if len(H)>n0: s.E=E0; H=s.hits()
        for _ in range(rounds):
            if not H or s.late(): break
            moved=set()
            for (i,j),(w,k) in sorted(H.items(),key=lambda t:-t[1][0]):
                if i in moved or j in moved or s.late(): continue
                best=None
                for m,q in sorted(((i,j),(j,i)),key=lambda t:s.V[t[0]]):
                    e=s.E[m]; L=np.linalg.norm(e); a=s.ax[m]; D=[]
                    if L>1: D.append((e/L,1.))
                    if s.kind[m] in FAST or s.ring[m]: D+=[(a,.9 if e@a>0 else 1.3),(-a,.9 if e@a<0 else 1.3)]
                    r=s.c[m]+k*s.E[m]-s.c[q]-k*s.E[q]; x=np.eye(3)[int(np.argmax(np.abs(r)))]; D+=[(x*(1 if r@x>=0 else -1),1.5)]
                    f=e-s.E[q]; F=np.linalg.norm(f)
                    if F>1: D.append((f/F,1.1))
                    if L<=1: D=[(d,c*2.5) for d,c in D]          # неподвижную основу трогаем в последнюю очередь
                    big=(s.V[m]/(s.V[m]+s.V[q]))**.5; seen=[]
                    for d,c in D:
                        if any(abs(d@g-1)<1e-3 for g in seen): continue
                        seen.append(d)
                        for t in STEPS:
                            z=t*c*(.35+big)
                            if (best and z*1.0>=best[0]) or s.late(): break
                            g=s.push(m,d,t)
                            if g: z*=1+.03*len(g[0]); best=(z,g[1],g[0]) if not best or z<best[0] else best; break
                if best: s.E=best[1]; moved|=best[2]
            H2=s.hits()
            if not moved or len(H2)>=len(H) and _>3: H=H2; break
            H=H2
        return n0,len(H)
def _views(D):
    """степени разноса, на которых рисунок показывают, и что при этом видно"""
    v=D.get('view') or []; v=v if isinstance(v,(list,tuple)) else [v]; f=D['fig']; o={1.0:None}; import registry; pos={}
    for r in registry.db()['rows']:
        if r['fig']==f: pos.setdefault(r['pos'],set()).add(r['uid'])
    def res(t):
        o=set()
        for x in str(t or '').split(','):
            x=x.strip()
            if not x: continue
            o|=pos.get(x[1:],set()) if x.startswith('p') else {x if '.' in x else f'{f:02d}.{int(x):03d}'}
        return o
    U=[u for u,*_ in D['inst']]
    for q in v:
        if not q: continue
        k=round(float(q.get('ex',1)),2)
        if k<=.05: continue
        on,off=res(q.get('only')),res(q.get('hide')); m=np.array([(not on or u in on) and u not in off for u in U]); o[k]=m if k not in o else (None if o[k] is None else o[k]|m)
    return o
def tidy(D,limit=25.,fix=True):
    """поправить выносы рисунка; D — словарь out/figNN.pkl. → (врезаний было, осталось, пары)"""
    I=D['inst']; n=len(I)
    if n<2: return 0,0,[]
    S={}; R={}; A={}
    for _,i,_,_ in I:
        if i not in S: p=D['parts'][i]; S[i]=solid(p); R[i]=hole(np.vstack([b[0] for b in p['bodies']]))
    M=[S[i].transform(np.asarray(T,float)[:3,:4]) for _,i,T,_ in I]; vis=_views(D)
    s=Set(M,[e for *_,e in I],[np.asarray(T,float)[:3,2] for _,_,T,_ in I],[D['parts'][i]['info'].get('kind','') for _,i,_,_ in I],[R[i] for _,i,_,_ in I],list(vis),vis,limit); s.axc=np.array([np.asarray(T,float)[:3,3] for _,_,T,_ in I])
    import registry; nm={r['uid']:r['name'].lower() for r in registry.db()['rows'] if r['fig']==D['fig']}; s.clamp=np.array([('хомут' in nm.get(u,'') or 'стяжка' in nm.get(u,'')) and R[i]>0 for u,i,_,_ in I])
    for q,(_,i,T,_) in enumerate(I):          # центр кольца — на оси, посередине толщины
        if R[i]: z=np.vstack([b[0] for b in D['parts'][i]['bodies']])[:,2]; s.axc[q]=np.asarray(T,float)[:3,3]+np.asarray(T,float)[:3,2]*float((z.min()+z.max())/2)
    if not fix: H=s.hits(); return len(H),len(H),[(I[a][0],I[b][0],round(w),k) for (a,b),(w,k) in H.items()]
    a,b=s.solve(); H=s.hits() if b else {}
    if a: D['inst']=[(u,i,T,s.E[q]) for q,(u,i,T,_) in enumerate(I)]
    return a,len(H),[(I[x][0],I[y][0],round(w),k) for (x,y),(w,k) in H.items()]
def tidy_sub(p,limit=4.,fix=True):
    """то же для частей сборки: sub=[(номер, имя, вынос)] по телам"""
    sb=p.get('sub')
    if not sb: return 0,0
    G={}
    for q,(b,t) in enumerate(zip(p['bodies'],sb)): G.setdefault(t[0],[]).append(q)
    if not 2<=len(G)<=90: return 0,0
    K=list(G); M=[]; E=[]; rg=[]
    for g in K: L=[Manifold(Mesh(p['bodies'][q][0],p['bodies'][q][1])) for q in G[g]]; M.append(L[0] if len(L)==1 else Manifold.batch_boolean(L,m3.OpType.Add)); E.append(sb[G[g][0]][2]); rg.append(hole(np.vstack([p['bodies'][q][0] for q in G[g]])))
    if not any(np.abs(e).max()>.5 for e in E): return 0,0
    s=Set(M,E,[(0,0,1)]*len(K),['']*len(K),rg,[1.0],None,limit); s.axc=np.array([[0,0,(m.bounding_box()[2]+m.bounding_box()[5])/2] for m in M]); 
    if not fix: h=len(s.hits()); return h,h
    a,b=s.solve(5)
    if a: e={g:tuple(round(float(x),3) for x in s.E[q]) for q,g in enumerate(K)}; p['sub']=[(t[0],t[1],e[t[0]]) for t in sb]
    return a,b
def key(D):
    """отпечаток исходных выносов, мест и формы: не изменилось — берём прошлое решение"""
    import hashlib; h=hashlib.blake2b(digest_size=8); h.update(repr(D.get('view')).encode())
    for u,i,T,e in D['inst']: h.update((u+str(i)).encode()+(np.round(np.r_[np.asarray(T,float).ravel(),np.asarray(e,float)],2)+0.).tobytes())
    for p in D['parts']: h.update((np.round(np.array([[b[0].min(0),b[0].max(0)] for b in p['bodies']],float),2)+0.).tobytes()+str([len(b[1]) for b in p['bodies']]).encode())
    return h.hexdigest()
def subkey(p): 
    import hashlib; h=hashlib.blake2b(digest_size=8); h.update(repr(p.get('sub')).encode()+(np.round(np.array([[b[0].min(0),b[0].max(0)] for b in p['bodies']],float),2)+0.).tobytes()); return h.hexdigest()
def on_save(D,old,limit=25.):
    """для F.save(): решить выносы экземпляров и частей сборок; неизменившееся взять из прошлого файла. → строка отчёта"""
    t0=time.time(); k=key(D); msg=''
    if old and old.get('exk')==k and len(old['inst'])==len(D['inst']): D['inst']=[(u,i,T,o[3]) for (u,i,T,_),o in zip(D['inst'],old['inst'])]; D['exk']=k; D['exn']=old.get('exn',(0,0)); a,b=D['exn']; L=[]
    else: a,b,L=tidy(D,limit); D['exk']=k; D['exn']=(a,b)
    if a or b: msg=f'разнос: врезаний было {a}, исправлено {a-b}, осталось {b}'+(' ('+'; '.join(f'{u}∩{v}' for u,v,_,_ in L[:6])+') — поправьте выносы ex в скрипте' if b else '')
    done={p.get('sbk'):p for p in (old or {}).get('parts',[]) if p.get('sbk')}; sa=sb_=0; used={i for _,i,_,_ in D['inst']}
    for i,p in enumerate(D['parts']):
        if i not in used or not p.get('sub'): continue
        q=subkey(p); o=done.get(q)
        if o: p['sub']=o['sub']; p['sbn']=o.get('sbn',(0,0))
        elif time.time()-t0<limit+15: p['sbn']=tidy_sub(p)
        else: continue
        p['sbk']=q; sa+=p['sbn'][0]; sb_+=p['sbn'][1]
    if sa: msg+=('; ' if msg else '')+f'внутри сборок врезаний было {sa}, осталось {sb_}'
    return msg
def run(f,fix,sub):
    import pickle; fn=os.path.join(HERE,'out',f'fig{f:02d}.pkl'); t=time.time()
    with open(fn,'rb') as h: D=pickle.load(h)
    if fix and D.get('exk') and '--force' not in sys.argv: a,b=D['exn']; q=[p.get('sbn',(0,0)) for p in D['parts']]; return f,a,b,[],sum(x[0] for x in q),sum(x[1] for x in q),0.      # уже решено при сохранении
    if fix:
        msg=on_save(D,None); a,b=D['exn']; L=[]; sa=sum(p.get('sbn',(0,0))[0] for p in D['parts']); sb_=sum(p.get('sbn',(0,0))[1] for p in D['parts'])
        if b: L=tidy(D,fix=False)[2]
    else:
        a,b,L=tidy(D,fix=False); sa=sb_=0
        if sub:
            used={i for _,i,_,_ in D['inst']}
            for i,p in enumerate(D['parts']):
                if i in used and p.get('sub') and time.time()-t<45: x,y=tidy_sub(p,fix=False); sa+=x; sb_+=y
    if fix:
        tmp=fn+f'.{os.getpid()}.tmp'
        with open(tmp,'wb') as h: pickle.dump(D,h,protocol=5)
        for k in range(40):
            try: os.replace(tmp,fn); break
            except PermissionError:
                if k==39: raise
                time.sleep(.25)
    return f,a,b,L,sa,sb_,time.time()-t
if __name__=='__main__':
    import glob,ctypes
    try: ctypes.windll.kernel32.SetPriorityClass(ctypes.windll.kernel32.GetCurrentProcess(),0x4000)      # ниже обычного: не мешать остальным
    except Exception: pass
    A=sys.argv[1:]; fix='--fix' in A; sub='--sub' in A; F=[int(x) for x in A if x.isdigit()] or sorted(int(os.path.basename(p)[3:5]) for p in glob.glob(os.path.join(HERE,'out','fig??.pkl')))
    part=next((x for x in A if x.startswith('--part=')),None)
    if part: i,n=map(int,part[7:].split('/')); F=sorted(F,key=lambda f:-os.path.getsize(os.path.join(HERE,'out',f'fig{f:02d}.pkl')))[i::n]
    tot=[0,0,0,0]; skip={int(t) for x in A if x.startswith('--skip=') for t in x[7:].split(',')}
    for f in F:
        if not f or f in skip: continue
        try: f,a,b,L,sa,sb_,t=run(f,fix,sub)
        except Exception as e: print(f'рис.{f}: ОШИБКА {type(e).__name__} {e}',flush=True); continue
        tot=[x+y for x,y in zip(tot,(a,b,sa,sb_))]
        if a or sa or t>8: print(f'рис.{f}: врезаний {a} → {b}'+(f', внутри сборок {sa} → {sb_}' if sub else '')+f', {t:.1f} с'+(': '+'; '.join(f'{u}∩{v} {w} мм³ (ex {k})' for u,v,w,k in L[:6]) if L and (b or not fix) else ''),flush=True)
    print(f'итого: {tot[0]} → {tot[1]}'+(f'; внутри сборок {tot[2]} → {tot[3]}' if sub else ''))
