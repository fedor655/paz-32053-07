"""subparts.py — составные части деталей для просмотра (web/pack.py) и Blender (blend/export.py).
 split(p)       деталь из out/figNN.pkl → None (одна физическая вещь) или список частей [dict(name=имя, auto=имя придумано по материалу, ex=вынос (оси детали, мм), bodies=[(V,F,материал)…])]
                есть поле sub (core.asm) — части по gid; нет — запасное деление на несвязанные куски: крупнее 0,3 % объёма и не мельче 3 мм — часть, мелочь приписана к ближайшей части; крепёж не делится
 Shapes().add(тела)   → (номер формы, матрица 4×4): одинаковые с точностью до сдвига и поворота части (шарики, заклёпки, лопасти) — одна форма, порядок вершин не важен"""
import math
import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
from scipy.spatial import cKDTree
KEEP={'bolt','nut','stud','screw','washer','cotter','clevis','rivet'}     # стандартный крепёж — всегда одна вещь
VMIN,SMIN=.003,3.0                                                         # часть: не меньше доли объёма детали и не мельче, мм
_N={'Стальная деталь':'steel steel_dark steel_bright forged phosphate','Оцинкованная деталь':'zinc zinc_white','Хромированная деталь':'chrome','Деталь из пружинной стали':'spring','Чугунная деталь':'cast_iron paint_engine paint_green','Алюминиевая деталь':'alu alu_cast','Медная деталь':'copper','Латунная деталь':'brass','Бронзовая деталь':'bronze',
 'Деталь из баббита':'babbitt','Припой':'solder','Окрашенная деталь':'paint_body paint_accent paint_grey paint_black paint_frame paint_wheel paint_red paint_yellow primer panel_int','Деталь из резины':'rubber tyre rubber_grey hose','Пластмассовая деталь':'plastic_black plastic_grey plastic_white plastic_red plastic_blue plastic_orange plastic_green plastic_yellow nylon trim',
 'Стекло':'glass glass_tint','Рассеиватель':'lens_clear lens_red lens_orange lens_green lens_blue','Зеркало':'mirror','Отражатель':'reflector','Деталь из ткани':'fabric fabric2','Деталь из винилискожи':'vinyl','Поролон':'foam','Деталь из войлока':'felt','Утеплитель':'insulation','Линолеум':'linoleum','Деталь из фанеры':'plywood','Деталь из ДВП':'hardboard panel_hdf','Ковровое покрытие':'carpet',
 'Прокладка':'gasket paronite cork','Бумажная деталь':'paper','Фрикционная накладка':'friction','Керамическая деталь':'ceramic','Графитовая деталь':'carbon','Электролит':'electrolyte','Табличка':'label label_red','Обмотка':'copper_wire','Провод':'wire_red wire_black wire_blue wire_yellow wire_green wire_white wire_brown','Лента ПВХ':'pvc_tape','Шкала':'dial dial_mark','Стрелка':'dial_needle','Смазка':'lubricant','Серебряная деталь':'silver'}
NAME={m:n for n,L in _N.items() for m in L.split()}
def vol(V,F): P=V[F].astype(float); return float(np.einsum('ij,ij->i',P[:,0],np.cross(P[:,1],P[:,2])).sum()/6)
def area(V,F): P=V[F].astype(float); return float(np.linalg.norm(np.cross(P[:,1]-P[:,0],P[:,2]-P[:,0]),axis=1).sum()/2)
def pieces(V,F):
    """несвязанные куски тела [(V,F,объём)]; полость (отрицательный объём) остаётся в том куске, внутри которого лежит"""
    V=np.asarray(V,np.float32); F=np.asarray(F,np.int64); n=len(V); k,l=connected_components(coo_matrix((np.ones(2*len(F),np.int8),(np.r_[F[:,0],F[:,1]],np.r_[F[:,1],F[:,2]])),shape=(n,n)),directed=False); fl=l[F[:,0]]; c0=V.mean(0).astype(float); P=V[F]-c0
    v=np.bincount(fl,np.einsum('ij,ij->i',P[:,0],np.cross(P[:,1],P[:,2]))/6,minlength=k); has=np.bincount(fl,minlength=k)>0; pos=np.flatnonzero((v>1e-6)&has)
    if len(pos)<2: return [(V,F.astype(np.uint32),float(v.sum()))]
    lo=np.full((k,3),1e18); hi=-lo; np.minimum.at(lo,l,V); np.maximum.at(hi,l,V); to=np.arange(k)
    for c in np.flatnonzero((v<=1e-6)&has):
        q=pos[((lo[pos]<=lo[c]+1e-3)&(hi[pos]>=hi[c]-1e-3)).all(1)]; to[c]=q[np.argmin(np.prod(hi[q]-lo[q],axis=1))] if len(q) else pos[np.argmin(np.linalg.norm((lo[pos]+hi[pos]-lo[c]-hi[c])/2,axis=1))]
    fl=to[fl]; out=[]
    for c in pos: f=F[fl==c]; u,i=np.unique(f,return_inverse=True); out.append((V[u],i.reshape(-1,3).astype(np.uint32),float(v[to==c].sum())))
    return out
def _surf(V,F):
    """заготовка для _dist: плоскости и стороны треугольников"""
    P=V[F].astype(float); x=lambda a,b: np.stack([a[:,1]*b[:,2]-a[:,2]*b[:,1],a[:,2]*b[:,0]-a[:,0]*b[:,2],a[:,0]*b[:,1]-a[:,1]*b[:,0]],1); e=np.roll(P,-1,1)-P; n=x(e[:,0],-e[:,2]); L=np.linalg.norm(n,axis=1); n/=np.maximum(L,1e-12)[:,None]
    return P,e,n,(n*P[:,0]).sum(1),[(m:=x(n,e[:,i]),(m*P[:,i]).sum(1)) for i in range(3)],np.maximum((e*e).sum(2),1e-18),L>1e-9
def _dist(p,s):
    """расстояние от точки до поверхности"""
    P,e,n,d,S,l,ok=s; h=n@p-d; ins=ok&(S[0][0]@p>=S[0][1])&(S[1][0]@p>=S[1][1])&(S[2][0]@p>=S[2][1]); w=p-P; t=np.clip((w*e).sum(2)/l,0,1); r=w-t[...,None]*e; q=np.sqrt((r*r).sum(2).min()); return float(min(q,np.abs(h[ins]).min())) if ins.any() else float(q)
def _auto(bodies):
    """запасное деление тел без имён → [[(V,F,материал)…]…], крупные первыми"""
    Q=[(V,F,m,v) for V0,F0,m in bodies if len(F0) for V,F,v in pieces(V0,F0)]
    if not Q: return []
    tot=sum(max(q[3],0) for q in Q); lo=np.array([q[0].min(0) for q in Q],float); hi=np.array([q[0].max(0) for q in Q],float); v=np.array([q[3] for q in Q]); big=np.flatnonzero((v>=VMIN*tot)&((hi-lo).max(1)>=SMIN))
    if not len(big): big=np.array([int(v.argmax())])
    big=big[np.argsort(-v[big],kind='stable')]; G={int(b):[Q[b][:3]] for b in big}; sf={}
    for i in range(len(Q)):
        if i in G: continue
        gap=np.linalg.norm(np.maximum(0,np.maximum(lo[big]-hi[i],lo[i]-hi[big])),axis=1); c=big[gap<=gap.min()+.5]
        if len(c)>1: p=Q[i][0].mean(0).astype(float); c=c[[int(np.argmin([_dist(p,sf[b] if b in sf else sf.setdefault(b,_surf(Q[b][0],Q[b][1]))) for b in c]))]]
        G[int(c[0])].append(Q[i][:3])
    return list(G.values())
def _main(B): return max(B,key=lambda b:abs(vol(b[0],b[1])))[2]
def burst(parts,sh):
    """вынос частей, для которых он не задан: самая крупная стоит, остальные уходят от неё одна за другой по ближайшему выходу; наружный венец одинаковых частей (лопасти) — по радиусу"""
    lo=np.array([np.min([b[0].min(0) for b in p['bodies']],0) for p in parts],float); hi=np.array([np.max([b[0].max(0) for b in p['bodies']],0) for p in parts],float); c=(lo+hi)/2; V=[sum(abs(vol(b[0],b[1])) for b in p['bodies']) for p in parts]; b=int(np.argmax(V)); L,H=lo.min(0),hi.max(0); size=float((H-L).max()); gap=max(4,size*.06); E=np.zeros((len(parts),3)); G={}
    for i in range(len(parts)):
        if i!=b: G.setdefault((sh[i],parts[i]['name']),[]).append(i)
    ax=int(np.argmin(H-L)); u=[k for k in range(3) if k!=ax]; front={(k,s):(hi if s>0 else -lo)[b][k] for k in range(3) for s in(1,-1)}; todo=[]
    for g in G.values():
        d=c[g]-c[b]; r=np.linalg.norm(d[:,u],axis=1)
        if len(g)>2 and r.min()>1 and np.ptp(r)<.1*r.max() and np.linalg.norm(d[:,u].mean(0))<.15*r.max() and max(np.abs(np.r_[lo[g][:,u]-c[b][u],hi[g][:,u]-c[b][u]]).max(),0)>.45*(H-L)[u].max() and sum(V[i] for i in g)>.03*sum(V): e=np.zeros((len(g),3)); e[:,u]=d[:,u]/r[:,None]*size*.18; E[g]=e; continue
        # одинаковые части, стоящие порознь, уходят каждая от своего места одним и тем же движением
        a,z=lo[g].min(0),hi[g].max(0); m=(a+z)/2-c[b]; best=None
        for k in range(3):
            for s in(1,-1):
                w=(z if s<0 else -a)[k]*1.0; need=max(0,front[(k,s)]+w); pr=need-s*m[k]*.35
                if best is None or pr<best[0]-1e-6: best=(pr,k,s)
        todo.append((best[1],best[2],s*0+best[2]*m[best[1]],g,a,z))
    for k,s,_,g,a,z in sorted(todo,key=lambda t:t[2]):
        o=min(max(gap,front[(k,s)]+gap+(z[k] if s<0 else -a[k])),size*1.6); E[g,k]=s*o; front[(k,s)]=max(front[(k,s)],(z[k] if s>0 else -a[k])+o)
    return E
def split(p):
    B=[b for b in p['bodies']]; sb=p.get('sub'); P=[]
    if sb and len(sb)==len(B):
        G={}; loose=[]
        for (g,n,e),b in zip(sb,B):
            if not len(b[1]): continue
            if not n: loose.append(b); continue
            G.setdefault(g,dict(name=n,auto=0,ex=np.array(e,float),bodies=[]))['bodies'].append(tuple(b))
        P=list(G.values())+[dict(name=NAME.get(_main(q),'Деталь'),auto=1,ex=None,bodies=q) for q in _auto(loose)]
    elif p['info'].get('kind') in KEEP: return None
    else:
        q=_auto(B)
        if len(q)<2: return None
        P=[dict(name=NAME.get(_main(x),'Деталь'),auto=1,ex=None,bodies=x) for x in q]
    if len(P)<2: return None
    if all(x['ex'] is None or not np.any(x['ex']) for x in P) or any(x['ex'] is None for x in P):
        S=Shapes(); sh=[S.add(x['bodies'])[0] for x in P]; E=burst(P,sh); al=all(x['ex'] is None or not np.any(x['ex']) for x in P)
        for x,e in zip(P,E):
            if al or x['ex'] is None: x['ex']=e
    return P
class Shapes:
    def __init__(s): s.K={}; s.L=[]
    def add(s,bodies):
        V=np.vstack([b[0] for b in bodies]).astype(float); lab=np.repeat(np.arange(len(bodies)),[len(b[0]) for b in bodies]); c=V.mean(0); X=V-c; r=np.linalg.norm(X,axis=1); size=float(r.max()); tol=5e-3+3e-6*max(size,np.abs(V).max()); vo=[vol(b[0]-c,b[1]) for b in bodies]; ar=[area(b[0],b[1]) for b in bodies]
        k=(tuple(b[2] for b in bodies),tuple(len(b[0]) for b in bodies)); q=dict(X=X,c=c,r=r,rs=np.sort(r),lab=lab,vo=vo,ar=ar,tol=tol,size=size)
        for n,o in s.K.setdefault(k,[]):
            if any(abs(a-b)>2e-3*max(abs(a),1e-3)+1e-2 for a,b in zip(o['vo'],vo)) or any(abs(a-b)>2e-3*a+1e-2 for a,b in zip(o['ar'],ar)) or np.abs(o['rs']-q['rs']).max()>tol*2: continue
            R=_match(o,q)
            if R is not None: M=np.eye(4); M[:3,:3]=R; M[:3,3]=c-R@o['c']; return n,M
        s.L.append(bodies); s.K[k].append((len(s.L)-1,q)); return len(s.L)-1,np.eye(4)
def _match(a,b):
    """поворот R: точки b ≈ R·точки a (порядок любой) или None"""
    X,Y,tol=a['X'],b['X'],max(a['tol'],b['tol'])*1.5
    if np.abs(X-Y).max()<tol: return np.eye(3)
    U,_,Vt=np.linalg.svd(X.T@Y); R=Vt.T@np.diag([1,1,np.sign(np.linalg.det(Vt.T@U.T))])@U.T                  # тот же порядок вершин
    if np.abs(X@R.T-Y).max()<tol: return R
    if 'T' not in b: b['T']=cKDTree(Y)
    def good(R):
        Z=X@R.T; s=slice(None,None,max(1,len(Z)//24)); d,_=b['T'].query(Z[s])
        if d.max()>tol: return False
        d,j=b['T'].query(Z); return d.max()<=tol and len(np.unique(j))==len(np.unique(b['T'].query(Y)[1])) and (a['lab']==b['lab'][j]).mean()>.98
    if good(np.eye(3)): return np.eye(3)
    if 'an' not in a:                                                       # две опорные вершины: редкие по расстоянию от центра, далёкие от него и не на одной прямой
        r=a['r']; g=np.round(r/(tol*4)).astype(int); _,iv,cn=np.unique(g,return_inverse=True,return_counts=True); sc=cn[iv.ravel()]/np.maximum(r/a['size'],.05)**2; i=int(np.argmin(np.where(r>.3*a['size'],sc,1e9))); cr=np.linalg.norm(np.cross(X[i],X),axis=1)/max(r[i],1e-9)/a['size']; a['an']=(i,int(np.argmin(np.where(cr>.2,sc/np.maximum(cr,.05),1e9))))
    i,j=a['an']; dot=X[i]@X[j]
    def fr(p,q): e=p/np.linalg.norm(p); f=q-e*(q@e); f/=max(np.linalg.norm(f),1e-12); return np.stack([e,f,np.cross(e,f)],1)
    A=fr(X[i],X[j]); w=tol*3; I=np.flatnonzero((np.abs(b['r']-a['r'][i])<w)&(b['lab']==a['lab'][i])); J=np.flatnonzero((np.abs(b['r']-a['r'][j])<w)&(b['lab']==a['lab'][j])); n=0
    for p in I:
        for q in J[np.abs(Y[J]@Y[p]-dot)<w*(a['r'][i]+a['r'][j])]:
            R=fr(Y[p],Y[q])@A.T; n+=1
            if good(R):
                _,k=b['T'].query(X@R.T); U,_,Vt=np.linalg.svd(X.T@Y[k]); return Vt.T@np.diag([1,1,np.sign(np.linalg.det(Vt.T@U.T))])@U.T
            if n>600: return None
    return None
