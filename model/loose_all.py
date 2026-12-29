"""loose_all.py — висящие в воздухе детали всей машины: python loose_all.py [--tol 0.35] [--jobs 2] [--o tmp/loose.json]
 граф касаний всех экземпляров (зазор < tol или врезание); печатает группы деталей, не связанные с рамой, — по рисункам."""
import sys,os,json,glob,pickle,argparse,time,collections
sys.path.insert(0,os.path.dirname(os.path.abspath(__file__)))
import numpy as np
H=os.path.dirname(os.path.abspath(__file__)); C={}
def load(n):
    with open(os.path.join(H,'out',f'fig{n:02d}.pkl'),'rb') as h: return pickle.load(h)
def fig(f):
    if f not in C:
        while len(C)>3: C.pop(next(iter(C)))
        D=load(f); C[f]=(D['parts'],[(u,i,T) for u,i,T,_ in D['inst']],{})
    else: C[f]=C.pop(f)
    return C[f]
def man(f,k):
    from manifold3d import Manifold,Mesh
    import manifold3d as m3
    P,I,S=fig(f)
    if k not in S:
        u,i,T=I[k]
        if ('p',i) not in S:
            p=P[i]; L=[Manifold(Mesh(b[0],b[1])) for b in p['bodies']]; S[('p',i)]=L[0] if len(L)==1 else Manifold.batch_boolean(L,m3.OpType.Add)
        S[k]=S[('p',i)].transform(T[:3,:4])
    return S[k]
def boxes(f):
    P,I,_=fig(f); E=[np.vstack([b[0] for b in p['bodies']]).astype(float) for p in P]; o=[]
    for u,i,T in I: q=E[i]@T[:3,:3].T+T[:3,3]; o.append(np.r_[q.min(0),q.max(0)])
    return np.array(o),[u for u,_,_ in I]
def near(A,B,tol,same):
    o=[]
    for a in range(len(A)):
        ok=(A[a,:3]<=B[:,3:]+tol).all(1)&(B[:,:3]<=A[a,3:]+tol).all(1)
        if same: ok[:a+1]=False
        o+=[(a,int(b)) for b in np.nonzero(ok)[0]]
    return o
def touch(fa,i,fb,j,tol): return man(fa,i).min_gap(man(fb,j),tol)<tol
def inner(a):
    f,tol=a; B,U=boxes(f); n=len(U); par=list(range(n))
    def fd(i):
        while par[i]!=i: par[i]=par[par[i]]; i=par[i]
        return i
    L=near(B,B,tol,True); L.sort(key=lambda t:(np.minimum(B[t[0],3:],B[t[1],3:])-np.maximum(B[t[0],:3],B[t[1],:3])).min(),reverse=True)
    for i,j in L:
        if fd(i)!=fd(j) and touch(f,i,f,j,tol): par[fd(i)]=fd(j)
    return f,B,U,[fd(i) for i in range(n)]
def cross(a):
    fa,fb,L,tol=a; seen=set(); o=[]
    for i,ci,j,cj in L:
        if (ci,cj) in seen: continue
        if touch(fa,i,fb,j,tol): seen.add((ci,cj)); o.append((fa,ci,fb,cj))
    return o
def main():
    import multiprocessing as mp
    a=argparse.ArgumentParser(); a.add_argument('--tol',type=float,default=.35); a.add_argument('--jobs',type=int,default=2); a.add_argument('--o',default='tmp/loose.json'); x=a.parse_args(); t0=time.time()
    F=sorted(int(os.path.basename(p)[3:5]) for p in glob.glob(os.path.join(H,'out','fig??.pkl'))); F=[f for f in F if f]
    with mp.get_context('spawn').Pool(x.jobs) as P:
        R={f:(B,U,c) for f,B,U,c in P.imap_unordered(inner,[(f,x.tol) for f in F],chunksize=1)}; print(f'внутри рисунков: {sum(len(set(c)) for _,_,c in R.values())} групп; {time.time()-t0:.0f} с',flush=True)
        J=[]
        for n,fa in enumerate(F):
            for fb in F[n+1:]:
                Ba,_,ca=R[fa]; Bb,_,cb=R[fb]
                if not ((Ba[:,:3].min(0)<=Bb[:,3:].max(0)+x.tol).all() and (Bb[:,:3].min(0)<=Ba[:,3:].max(0)+x.tol).all()): continue
                L=[(i,ca[i],j,cb[j]) for i,j in near(Ba,Bb,x.tol,False)]
                if L: J.append((fa,fb,L,x.tol))
        par={(f,c):(f,c) for f,(_,_,L) in R.items() for c in set(L)}
        def fd(k):
            while par[k]!=k: par[k]=par[par[k]]; k=par[k]
            return k
        for o in P.imap_unordered(cross,J,chunksize=1):
            for fa,ci,fb,cj in o: par[fd((fa,ci))]=fd((fb,cj))
    G=collections.defaultdict(list)
    for f,(B,U,L) in R.items():
        for i,c in enumerate(L): G[fd((f,c))].append((f,U[i],[round(float(t)) for t in (B[i,:3]+B[i,3:])/2]))
    S=sorted(G.values(),key=len,reverse=True); main_=S[0]; O=S[1:]; nm={r['uid']:r['name'] for r in json.load(open(os.path.join(H,'data','rows.json'),encoding='utf-8'))['rows']}
    os.makedirs(os.path.dirname(os.path.join(H,x.o)),exist_ok=True)      # в свежей копии папки tmp нет
    json.dump(O,open(os.path.join(H,x.o),'w',encoding='utf-8'),ensure_ascii=False)
    print(f'экземпляров {sum(map(len,S))}, связано с рамой {len(main_)}, висящих групп {len(O)} ({sum(map(len,O))} шт.); {time.time()-t0:.0f} с')
    for q in sorted(O,key=lambda q:(-len(q),q[0][0])):
        c=collections.Counter(u for _,u,_ in q); print(f"  [{len(q)}] "+', '.join(f'{u} {nm.get(u,"")[:28]}'+(f' ×{n}' if n>1 else '') for u,n in c.most_common(4))+(' …' if len(c)>4 else '')+f' около {q[0][2]}')
if __name__=='__main__':
    for q in (sys.stdout,sys.stderr):
        if hasattr(q,'reconfigure'): q.reconfigure(encoding='utf-8',errors='replace')      # вывод в файл на Windows
    main()
