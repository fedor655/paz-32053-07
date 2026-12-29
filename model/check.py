"""check.py — проверка рисунка: python check.py 19 [--with 17,18] [--full] [--raw]   (--raw: болты, шплинты, заклёпки целиком, а не по сердечнику)
 покрытие и количество; пустые/битые тела; пересечения деталей; «висящие» детали; габариты; масса."""
import sys,os,time,argparse
sys.path.insert(0,os.path.dirname(os.path.abspath(__file__)))
import numpy as np, manifold3d as m3
from manifold3d import Manifold,Mesh
from registry import load,db
from core import MATS
def solid(p):
    V,F=p['proxy'] if p['proxy'] is not None else (None,None)
    if V is not None: return Manifold(Mesh(V,F))
    L=[Manifold(Mesh(b[0],b[1])) for b in p['bodies']]; return L[0] if len(L)==1 else Manifold.batch_boolean(L,m3.OpType.Add)
PLAIN={'bolt','nut','stud','screw','washer','cotter','clevis','rivet'}
def sostav(D,R):
    """состав сборок: у строки из нескольких физических кусков каждая часть должна иметь имя (core.asm), части не должны врезаться друг в друга"""
    from subs import pieces
    U={}; un={}; inn=[]; named=0
    for u,i,_,_ in D['inst']: U.setdefault(i,u)
    for i,p in enumerate(D['parts']):
        if i not in U or p['info'].get('kind') in PLAIN: continue
        sb=p.get('sub'); k=[len(pieces(V,F)) for V,F,_ in p['bodies']]; loose=sum(k) if sb is None else sum(n for n,t in zip(k,sb) if not t[1])
        if (sb is None and loose>1) or (sb is not None and loose>0): un[U[i]]=max(un.get(U[i],0),loose)
        if sb is None: continue
        named+=1; G={}; N={}
        for (V,F,_),t in zip(p['bodies'],sb): G.setdefault(t[0],[]).append(Manifold(Mesh(V,F))); N[t[0]]=t[1] or 'без имени'
        M={g:(L[0] if len(L)==1 else Manifold.batch_boolean(L,m3.OpType.Add)) for g,L in G.items()}; K=list(M); BB={g:np.array(M[g].bounding_box()) for g in K}
        if len(K)>160: continue
        for a_ in range(len(K)):
            for b_ in range(a_+1,len(K)):
                A,B=BB[K[a_]],BB[K[b_]]
                if (A[:3]<B[3:]-.05).all() and (B[:3]<A[3:]-.05).all():
                    v=(M[K[a_]]^M[K[b_]]).volume(); f=v/max(1e-9,min(M[K[a_]].volume(),M[K[b_]].volume()))
                    if v>4 and f>.02: inn.append((f,v,U[i],N[K[a_]],N[K[b_]]))
    if un: print(f'СОСТАВ: {len(un)} строк из нескольких кусков без имён частей (оформить через asm): '+', '.join(f'{u} ({n})' for u,n in sorted(un.items())))
    else: print(f'состав: у всех сборок части названы ({named} сборок)')
    if inn: print('  внутри сборок части врезаются: '+'; '.join(f'{u} {a} ∩ {b} {100*f:.0f} % ({v:.0f} мм³)' for f,v,u,a,b in sorted(inn,reverse=True)[:14])+(f' … всего {len(inn)}' if len(inn)>14 else ''))
def beside(D,OB,tol):
    """какие экземпляры рисунка D габаритом касаются хотя бы одной нашей детали (OB — их коробки)"""
    c={}; o=[]; pad=tol+.5
    for u,i,T,e in D['inst']:
        if i not in c:
            p=D['parts'][i]; V=np.asarray(p['proxy'][0] if p['proxy'] is not None else np.vstack([b[0] for b in p['bodies']]),float); a,b=V.min(0),V.max(0); c[i]=np.array([[x,y,z,1] for x in(a[0],b[0]) for y in(a[1],b[1]) for z in(a[2],b[2])])
        q=(c[i]@np.asarray(T,float).T)[:,:3]; o.append(bool(((OB[:,:3]<q.max(0)+pad)&(OB[:,3:]>q.min(0)-pad)).all(1).any()))
    return o
def main():
    a=argparse.ArgumentParser(); a.add_argument('fig',type=int); a.add_argument('--with',dest='w',default=''); a.add_argument('--full',action='store_true'); a.add_argument('--raw',action='store_true'); a.add_argument('--tol',type=float,default=1.6); a.add_argument('--max',type=int,default=25); x=a.parse_args(); t0=time.time()
    D=load(x.fig); W=[int(t) for t in x.w.split(',') if t and int(t)!=x.fig and os.path.exists(os.path.join(os.path.dirname(os.path.abspath(__file__)),'out',f'fig{int(t):02d}.pkl'))]; R={r['uid']:r for r in db()['rows']}; act=[u for u,r in R.items() if r['fig']==x.fig and r['q']]; c={}
    for u,*_ in D['inst']: c[u]=c.get(u,0)+1
    mu=D.get('mult',{}); need=lambda u:R[u]['q']*mu.get(u,1); miss=[u for u in act if u not in c and u not in D['skips']]; bad=[u for u in c if c[u]!=need(u)]
    nm=lambda u: f"{u} поз.{R[u]['pos']} «{R[u]['name'][:44]}»"
    print(f"Рис.{x.fig} «{D['title']}»: строк {len(act)}, с геометрией {sum(u in c for u in act)}, пропущено {len(D['skips'])} {dict((w,sum(1 for s in D['skips'].values() if s['why']==w)) for w in set(s['why'] for s in D['skips'].values()))}, нет {len(miss)}, кол-во не совпало {len(bad)}")
    for u in miss: print('  НЕТ',nm(u),'×',R[u]['q'])
    for u in bad: print('  КОЛ-ВО',nm(u),'поставлено',c[u],'надо',need(u))
    for u,s in D['skips'].items():
        for o in s['of']:
            if o not in R: print('  ССЫЛКА',u,'→',o,'не существует')
            elif o.startswith(f'{x.fig:02d}.') and o not in c and o not in D['skips']: print('  ССЫЛКА',u,'→',o,'без геометрии')
    # масса и габарит
    pm=[]
    for i,p in enumerate(D['parts']):
        m=0
        for V,F,mt in p['bodies']:
            s=Manifold(Mesh(V,F)); 
            if s.status()!=m3.Error.NoError or s.is_empty(): print('  БИТОЕ ТЕЛО в детали',i,mt,s.status())
            m+=abs(s.volume())*MATS[mt][6]*1e-6
        pm.append(m)
    by={}
    for u,i,T,e in D['inst']: by[u]=by.get(u,0)+pm[i]
    print(f"масса {sum(by.values()):.1f} кг; тяжёлые: "+'; '.join(f"{u} {R[u]['name'][:22]} {m:.1f}" for u,m in sorted(by.items(),key=lambda t:-t[1])[:8]))
    sostav(D,R)
    q=[(D['parts'][i].get('sbn') or (0,0)) for i in {i for _,i,_,_ in D['inst']}]; b=(D.get('exn') or (0,0))[1]; print('разнос: '+('не проверен (перезапустите рисунок или PY explode.py '+str(x.fig)+' --fix)' if not D.get('exk') else 'врезаний нет' if not b and not sum(t[1] for t in q) else f'осталось врезаний {b}, внутри сборок {sum(t[1] for t in q)} — PY explode.py {x.fig} --sub покажет пары'))
    S=[];lab=[];own=[]; kind=[]; nb={}
    for f in [x.fig]+W:
        d=D if f==x.fig else load(f); ss={}; near_=None
        if f!=x.fig: near_=beside(d,OB,x.tol)      # у соседа берём только детали рядом с нашими: память и время
        for q,(u,i,T,e) in enumerate(d['inst']):
            if near_ is not None and not near_[q]: continue
            if i not in ss: ss[i]=solid(d['parts'][i])
            if f!=x.fig: nb.setdefault(f,[]).append(len(S))
            S.append((ss[i],T,d['parts'][i]['info'].get('kind',''))); lab.append(u); own.append(f==x.fig)
        if f==x.fig: OB=np.array([s_.transform(np.asarray(T_,float)[:3,:4]).bounding_box() for s_,T_,_ in S])
        del d,ss
    n=len(S); Ms=[s.transform(T[:3,:4]) for s,T,k in S]; core=[ (s.scale((.72,.72,.999)).transform(T[:3,:4]) if k in('bolt','stud','screw','clevis','rivet') and not x.raw else None) for s,T,k in S]
    B=np.array([m.bounding_box() for m in Ms]); own=np.array(own); lo,hi=B[own,:3].min(0),B[own,3:].max(0); print('габарит в осях машины X[%.0f..%.0f] Y[%.0f..%.0f] Z[%.0f..%.0f]'%(lo[0],hi[0],lo[1],hi[1],lo[2],hi[2]))
    o=np.argsort(B[:,0]); act_=[]; near=[]; tol=x.tol
    for a_ in o:
        act_=[j for j in act_ if B[j,3]>=B[a_,0]-tol]
        for j in act_:
            if (own[a_] or own[j]) and (B[j,1:3]<=B[a_,4:6]+tol).all() and (B[a_,1:3]<=B[j,4:6]+tol).all(): near.append((j,a_))
        act_.append(a_)
    hits={}; small={}; par=list(range(n))
    for q in nb.values():
        for i in q[1:]: par[i]=q[0]      # соседний рисунок считаем одним целым
    def fd(i):
        while par[i]!=i: par[i]=par[par[i]]; i=par[i]
        return i
    fast_={'bolt','stud','screw','clevis','rivet'}; lim=40 if not x.full else 1e9
    for i,j in near:
        if time.time()-t0>lim: print('  (время вышло, проверены не все пары — ключ --full)'); break
        ki,kj=S[i][2],S[j][2]; A,Bm=Ms[i],Ms[j]
        ov=(B[i,:3]<B[j,3:]).all() and (B[j,:3]<B[i,3:]).all()
        if ov:
            if x.raw: v=(A^Bm).volume();th=max(3,.02*min(A.volume(),Bm.volume()))
            elif ki in fast_ and kj not in fast_: A2=core[i];v=(A2^Bm).volume();th=max(1.5,.01*A2.volume())
            elif kj in fast_ and ki not in fast_: B2=core[j];v=(A^B2).volume();th=max(1.5,.01*B2.volume())
            else: v=(A^Bm).volume();th=max(3,.004*min(A.volume(),Bm.volume()))
            if v>th and not(S[i][2]=='screw' and R[lab[i]]['name'].startswith('Винт') and False): k=tuple(sorted((lab[i],lab[j]))); h=hits.get(k,[0,0,0]); h[0]=max(h[0],v);h[1]+=1;h[2]=max(h[2],v/max(1e-9,min(A.volume(),Bm.volume()))); hits[k]=h
            elif v>60: k=tuple(sorted((lab[i],lab[j]))); small[k]=max(small.get(k,0),v)
            if v>0: par[fd(i)]=fd(j); continue
        if fd(i)!=fd(j) and A.min_gap(Bm,tol)<tol: par[fd(i)]=fd(j)
    H=sorted(hits.items(),key=lambda kv:-kv[1][2]); print(f'пересечений (пар строк): {len(H)}'+('' if not H else ' — объём max, доля меньшей детали, случаев:'))
    for (u,v),(vol,cn,fr) in H[:x.max]: print(f'  {fr*100:5.1f}% {vol:9.0f} мм³ ×{cn}  {nm(u)}  ∩  {nm(v)}')
    if small: print('мелкие по доле, но заметные врезания (>60 мм³, меньше 0,4 % детали): '+'; '.join(f'{u}∩{v} {w:.0f}' for (u,v),w in sorted(small.items(),key=lambda t:-t[1])[:18])+(f' … всего {len(small)}' if len(small)>18 else ''))
    g={}
    for i in range(n): g.setdefault(fd(i),[]).append(i)
    L=sorted(g.values(),key=lambda q:-len(q)); fl=[q for q in L[1:] if any(own[i] for i in q)]; print(f'групп соприкасающихся деталей: {len(L)}; оторванные от основной:' if fl else 'все детали соприкасаются — висящих нет')
    for q in fl[:x.max]: us=sorted({lab[i] for i in q}); c0=B[q[0]]; print(f'  [{len(q)} шт.] '+', '.join(nm(u) for u in us[:4])+(' …' if len(us)>4 else '')+' около X%.0f Y%.0f Z%.0f'%tuple((c0[:3]+c0[3:])/2))
    print(f'{time.time()-t0:.1f} с')
if __name__=='__main__':
    for q in (sys.stdout,sys.stderr):
        if hasattr(q,'reconfigure'): q.reconfigure(encoding='utf-8',errors='replace')      # вывод в файл на Windows
    main()
