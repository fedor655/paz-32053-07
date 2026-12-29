"""subs.py — какие строки каталога построены одной деталью, а физически состоят из нескольких: python subs.py [рис …] [--all] [--json tmp/subs.json]
 Для каждой строки: сколько тел и отдельных кусков, материалы, есть ли уже имена составных частей (core.asm)."""
import sys,os,json,pickle,glob
import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
HERE=os.path.dirname(os.path.abspath(__file__))
def pieces(V,F):
    """отдельные куски тела: [(объём см³, габарит)]"""
    F=np.asarray(F,np.int64); n=len(V); g=coo_matrix((np.ones(len(F)*2),(np.r_[F[:,0],F[:,1]],np.r_[F[:,1],F[:,2]])),shape=(n,n)); k,l=connected_components(g,directed=False); fl=l[F[:,0]]; P=V[F].astype(float)
    v=np.einsum('ij,ij->i',P[:,0],np.cross(P[:,1],P[:,2]))/6; vol=np.bincount(fl,v,minlength=k); o=[]
    for c in np.nonzero(vol>1e-3)[0]: o.append(float(vol[c]/1000))      # полости (отрицательный объём) не считаются кусками
    return sorted(o,reverse=True)
def main():
    a=[x for x in sys.argv[1:] if not x.startswith('--')]; js=sys.argv[sys.argv.index('--json')+1] if '--json' in sys.argv else None
    if js in a: a.remove(js)
    R={r['uid']:r for r in json.load(open(os.path.join(HERE,'data','rows.json'),encoding='utf-8'))['rows']}; F=[int(x) for x in a] or sorted(int(os.path.basename(p)[3:5]) for p in glob.glob(os.path.join(HERE,'out','fig??.pkl'))); out=[]
    for f in F:
        if not f: continue
        D=pickle.load(open(os.path.join(HERE,'out',f'fig{f:02d}.pkl'),'rb')); seen={}
        for u,i,_,_ in D['inst']: seen.setdefault((u,i),0); seen[(u,i)]+=1
        for (u,i),n in sorted(seen.items()):
            p=D['parts'][i]; B=[(m,pieces(V,T)) for V,T,m in p['bodies']]; k=sum(len(x) for _,x in B); s=p.get('sub'); named=len({x[0] for x in s if x}) if s else 0
            if k<2 and '--all' not in sys.argv: continue
            if p['info'].get('kind') in('bolt','nut','stud','screw','washer','cotter'): continue
            out.append(dict(uid=u,part=i,n=n,name=R[u]['name'],code=R[u]['code'],bodies=len(B),pieces=k,named=named,mats=sorted({m for m,_ in B}),vols=[round(v,2) for v in sorted((v for _,x in B for v in x),reverse=True)[:12]]))
    if js: os.makedirs(os.path.dirname(os.path.abspath(js)),exist_ok=True); json.dump(out,open(js,'w',encoding='utf-8'),ensure_ascii=False,indent=0)
    for o in out:
        if not js or len(F)<4: print(f"{o['uid']} «{o['name'][:52]}» ×{o['n']}: кусков {o['pieces']}, тел {o['bodies']}, названо {o['named']}; {', '.join(o['mats'][:6])}; см³ {o['vols'][:8]}")
    print(f"строк с несколькими кусками: {len({o['uid'] for o in out})}, из них с именами частей {len({o['uid'] for o in out if o['named']>1})}")
if __name__=='__main__':
    for q in (sys.stdout,sys.stderr):
        if hasattr(q,'reconfigure'): q.reconfigure(encoding='utf-8',errors='replace')      # вывод в файл на Windows
    main()
