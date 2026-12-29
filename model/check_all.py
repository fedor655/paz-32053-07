"""check_all.py — проверка всей машины: python check_all.py [--figs 1,2,…] [--own] [--jobs 5] [--top 60] [--o tmp/cross.json]
 покрытие и количества по всем рисункам, масса, габарит, пересечения деталей РАЗНЫХ рисунков (--own — ещё и внутри рисунков). Рис. 0 (макет) не учитывается."""
import sys,os,time,json,pickle,argparse,glob
sys.path.insert(0,os.path.dirname(os.path.abspath(__file__)))
import numpy as np
HERE=os.path.dirname(os.path.abspath(__file__)); FAST={'bolt','stud','screw','clevis','rivet'}
def load(n):
    with open(os.path.join(HERE,'out',f'fig{n:02d}.pkl'),'rb') as h: return pickle.load(h)
C={}
def solids(f):
    if f not in C:
        while len(C)>6: C.pop(next(iter(C)))
        C[f]=(load(f),{})
    else: C[f]=C.pop(f)
    return C[f]
def man(f,i):
    import manifold3d as m3
    from manifold3d import Manifold,Mesh
    D,S=solids(f)
    if i not in S:
        p=D['parts'][i]; L=[p['proxy']] if p['proxy'] is not None else [b[:2] for b in p['bodies']]; M=[Manifold(Mesh(v,t)) for v,t in L]; s=M[0] if len(M)==1 else Manifold.batch_boolean(M,m3.OpType.Add); S[i]=(s,s.scale((.72,.72,.999)) if p['info'].get('kind','') in FAST else None)
    return S[i]
def job(a):
    fa,fb,L=a; o=[]; Da,Db=solids(fa)[0],solids(fb)[0]
    for i,j in L:
        ua,pa,Ta,_=Da['inst'][i]; ub,pb,Tb,_=Db['inst'][j]; A,Ac=man(fa,pa); B,Bc=man(fb,pb)
        if Ac is not None and Bc is None: A=Ac
        elif Bc is not None and Ac is None: B=Bc
        T=np.linalg.inv(Ta)@Tb; v=(A^B.transform(T[:3,:4])).volume()
        if v<=3: continue
        w=v/max(1e-9,min(abs(A.volume()),abs(B.volume())))
        if w>.004 or v>150: o.append((ua,ub,i,j,float(v),float(w)))
    return o
def main():
    a=argparse.ArgumentParser(); a.add_argument('--figs',default=''); a.add_argument('--own',action='store_true'); a.add_argument('--jobs',type=int,default=5); a.add_argument('--top',type=int,default=60); a.add_argument('--o',default='tmp/cross.json'); a.add_argument('--nohit',action='store_true'); x=a.parse_args(); t0=time.time()
    from core import MATS
    import manifold3d as m3
    from manifold3d import Manifold,Mesh
    DB=json.load(open(os.path.join(HERE,'data','rows.json'),encoding='utf-8')); R={r['uid']:r for r in DB['rows']}; act=[r for r in DB['rows'] if r['q']>0]
    F=sorted(int(os.path.basename(p)[3:5]) for p in glob.glob(os.path.join(HERE,'out','fig??.pkl'))); F=[f for f in F if f]; 
    if x.figs: F=[int(t) for t in x.figs.split(',')]
    lab=[];box=[];own=[];mass={};cnt={};sk={};mult={};tri=0;itri=0;ns=0;bad=[]
    for f in F:
        D=load(f); mult.update(D.get('mult',{})); pm=[];E=[]
        for i,p in enumerate(D['parts']):
            m=0;n=0
            for V,T,mt in p['bodies']:
                P=V[T].astype(float); vol=np.einsum('ij,ij->i',P[:,0],np.cross(P[:,1],P[:,2])).sum()/6; m+=abs(vol)*MATS[mt][6]*1e-6; n+=len(T)
                if vol<=0: bad.append((f,i,mt,float(vol)))
            pm.append(m); V=np.vstack([b[0] for b in p['bodies']]).astype(float); E.append(V if len(V)<400 else V[np.unique(np.concatenate([np.argsort(V@d)[[0,-1]] for d in np.random.default_rng(0).normal(size=(90,3))]))]); tri+=n; p['n']=n
            E[-1]=(E[-1],V)
        for k,(u,i,T,e) in enumerate(D['inst']):
            V=E[i][1] if len(E[i][1])<60000 else E[i][0]; q=V@T[:3,:3].T+T[:3,3]; box.append(np.r_[q.min(0),q.max(0)]); lab.append((f,k,u)); mass[f]=mass.get(f,0)+pm[i]; cnt[u]=cnt.get(u,0)+1; itri+=D['parts'][i]['n']
        sk.update(D['skips']); ns+=len(D['parts'])
    B=np.array(box); miss=[r['uid'] for r in act if r['uid'] not in cnt and r['uid'] not in sk]; df=[(u,c,R[u]['q']*mult.get(u,1)) for u,c in cnt.items() if u in R and c!=R[u]['q']*mult.get(u,1)]; w={}
    for u,s in sk.items(): w[s['why']]=w.get(s['why'],0)+1
    print(f"рисунков {len(F)}; строк с количеством {len(act)}: с геометрией {sum(r['uid'] in cnt for r in act)}, пропущено {sum(r['uid'] in sk for r in act)} {w}, нет {len(miss)}; экземпляров {len(lab)}; сеток {ns}; треугольников {tri/1e6:.2f} млн (с повторами {itri/1e6:.1f} млн); {time.time()-t0:.0f} с")
    mf={}
    for u in miss: mf.setdefault(R[u]['fig'],[]).append(u)
    print('нет геометрии по рисункам:',', '.join(f'{k}:{len(v)}' for k,v in sorted(mf.items())) or 'всё закрыто')
    if df: print('количества не сходятся:',df[:30],'…' if len(df)>30 else '')
    if bad: print('вывернутые/пустые тела:',bad[:20])
    print(f"масса {sum(mass.values()):.0f} кг: "+', '.join(f'{f}:{m:.0f}' for f,m in sorted(mass.items(),key=lambda t:-t[1])[:30])); print('габарит X[%.0f..%.0f] Y[%.0f..%.0f] Z[%.0f..%.0f]'%(B[:,0].min(),B[:,3].max(),B[:,1].min(),B[:,4].max(),B[:,2].min(),B[:,5].max()))
    if x.nohit: return
    o=np.argsort(B[:,0]); S=B[o]; J={}; e=.15
    for a_ in range(len(o)):
        j=np.arange(a_+1,np.searchsorted(S[:,0],S[a_,3]-e)); 
        if not len(j): continue
        q=S[j]; ok=(q[:,1]<S[a_,4]-e)&(q[:,4]>S[a_,1]+e)&(q[:,2]<S[a_,5]-e)&(q[:,5]>S[a_,2]+e)
        for b_ in j[ok]:
            p,r=lab[o[a_]],lab[o[b_]]
            if p[0]==r[0] and not x.own: continue
            if p[0]>r[0]: p,r=r,p
            J.setdefault((p[0],r[0]),[]).append((p[1],r[1]))
    T=[]
    for (fa,fb),L in sorted(J.items()):
        for k in range(0,len(L),400): T.append((fa,fb,L[k:k+400]))
    print(f'пар-кандидатов {sum(len(t[2]) for t in T)}, заданий {len(T)}; {time.time()-t0:.0f} с',flush=True); H=[]
    if T:
        import multiprocessing as mp
        with mp.get_context('spawn').Pool(min(x.jobs,len(T))) as P:
            for r in P.imap_unordered(job,T,chunksize=1): H+=r
    bi={(l[0],l[1]):B[n] for n,l in enumerate(lab)}; G={}
    for ua,ub,i,j,v,fr in H:
        k=(ua,ub); b=(np.maximum(bi[(int(ua[:2]),i)][:3],bi[(int(ub[:2]),j)][:3])+np.minimum(bi[(int(ua[:2]),i)][3:],bi[(int(ub[:2]),j)][3:]))/2; g=G.setdefault(k,dict(v=0,fr=0,n=0,at=None)); g['n']+=1
        if v>g['v']: g['v']=v;g['at']=[round(float(t)) for t in b]
        g['fr']=max(g['fr'],fr)
    os.makedirs(os.path.dirname(os.path.join(HERE,x.o)),exist_ok=True)      # в свежей копии папки tmp нет
    json.dump([dict(a=k[0],b=k[1],an=R[k[0]]['name'],bn=R[k[1]]['name'],**g) for k,g in G.items()],open(os.path.join(HERE,x.o),'w',encoding='utf-8'),ensure_ascii=False,indent=0)
    pf={}
    for (a_,b_),g in G.items():
        q=pf.setdefault((int(a_[:2]),int(b_[:2])),[0,0,0]); q[0]+=1; q[1]+=g['n']; q[2]=max(q[2],g['v'] if g['fr']>.01 or g['v']>2000 else 0)
    print(f'пересечений между рисунками: пар строк {len(G)}; по парам рисунков (строк/случаев/макс. мм³):',', '.join(f'{a}∩{b} {q[0]}/{q[1]}/{q[2]:.0f}' for (a,b),q in sorted(pf.items(),key=lambda t:-t[1][2])[:45]))
    for (a_,b_),g in sorted(G.items(),key=lambda t:-(t[1]['fr']*min(t[1]['v'],2e5)))[:x.top]: print(f"  {g['fr']*100:5.1f}% {g['v']:9.0f} мм³ ×{g['n']}  {a_} «{R[a_]['name'][:34]}» ∩ {b_} «{R[b_]['name'][:34]}» около {g['at']}")
    print(f'{time.time()-t0:.0f} с; полный список — {x.o}')
if __name__=='__main__':
    for q in (sys.stdout,sys.stderr):
        if hasattr(q,'reconfigure'): q.reconfigure(encoding='utf-8',errors='replace')      # вывод в файл на Windows
    main()
