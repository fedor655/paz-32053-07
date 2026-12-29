"""spin.py — шплинты при сохранении рисунка: усики не проходят сквозь соседей. Вызывается из registry.save (SPIN=0 — пропустить)
 Если настоящее тело шплинта врезается в соседей своего рисунка больше чем на 1,5 мм³, перебираются поворот вокруг оси отверстия (через 30°), начало разводки усиков (hole_l + 0…6 мм) и сдвиг ушка наружу (0…9 мм); берётся лучшее."""
import numpy as np, math
def _man(p):
    from manifold3d import Manifold,Mesh
    import manifold3d as m3
    L=[Manifold(Mesh(np.asarray(b[0],np.float32),np.asarray(b[1],np.uint32))) for b in p['bodies']]; return L[0] if len(L)==1 else Manifold.batch_boolean(L,m3.OpType.Add)
def spin(D,tol=1.5):
    K=[k for k,(u,i,T,e) in enumerate(D['inst']) if D['parts'][i]['info'].get('kind')=='cotter']
    if not K: return ''
    import fast; from core import mesh_vf; from manifold3d import Manifold
    import manifold3d as m3
    P=D['parts']; E=[(np.min([b[0].min(0) for b in p['bodies']],0),np.max([b[0].max(0) for b in p['bodies']],0)) for p in P]; B=[]
    for u,i,T,e in D['inst']: C=np.array([[x,y,z,1] for x in(E[i][0][0],E[i][1][0]) for y in(E[i][0][1],E[i][1][1]) for z in(E[i][0][2],E[i][1][2])])@T.T; B.append(np.r_[C[:,:3].min(0),C[:,:3].max(0)])
    B=np.array(B); M={}; S={}; new={}; n=0; bad=[]
    def rx(a): c,s=math.cos(math.radians(a)),math.sin(math.radians(a)); return np.array([[1,0,0,0],[0,c,-s,0],[0,s,c,0],[0,0,0,1.]])
    for k in K:
        u,i,T,e=D['inst'][k]; p=P[i]; b=B[k]; g=max(3.,.6*p['info'].get('L',20)); lo,hi=b[:3]-g,b[3:]+g; near=np.flatnonzero((B[:,:3]<hi).all(1)&(B[:,3:]>lo).all(1)); box=Manifold.cube(tuple(hi-lo)).translate(tuple(lo)); N=[]
        for j in near:
            if j==k or D['parts'][D['inst'][j][1]]['info'].get('kind')=='cotter': continue
            q=D['inst'][j]; m=M.get(q[1]) or M.setdefault(q[1],_man(P[q[1]])); c=m.transform(q[2][:3,:4])^box
            if not c.is_empty(): N.append(c)
        if not N: continue
        W=Manifold.batch_boolean(N,m3.OpType.Add).transform(np.linalg.inv(T)[:3,:4]); s0=M.get(i) or M.setdefault(i,_man(p)); v0=(s0^W).volume()
        if v0<=tol: continue
        d,L=p['info'].get('d'),p['info'].get('L'); best=(v0,0,(0.,0.),s0); x1=float(np.asarray(p['bodies'][0][0])[:,0].max()); hl0=x1-.897*(d or 0)      # hl0 — где у шплинта начинается разводка
        for dx,dh in sorted(((x,h) for x in (0,-.6,-1.2,-2,-3,-4.5,-6,-7.5,-9) for h in (0,.8,1.6,2.4,3.4,4.5,6)),key=lambda t:1.5*abs(t[0])+t[1]):
            if (dx or dh) and (not d or not L or hl0<1): break
            if (dx or dh): hl=hl0-dx+dh; s=S.get((i,dx,dh)) or S.setdefault((i,dx,dh),fast.cotter(d,max(L,hl+d*1.1),hole_l=hl).bodies[0][0].translate((dx,0,0)))
            else: s=s0
            for a in range(0,180,30):
                v=(s.transform(rx(a)[:3,:4])^W).volume()+.12*dh+.1*abs(dx)+(.05 if a else 0)
                if v<best[0]-.2: best=(v,a,(dx,dh),s)
            if best[0]<1.: break
        if best[3] is s0 and best[1]==0: bad.append(f'{u} ({v0:.0f} мм³)'); continue
        n+=1; T2=T@rx(best[1])
        if any(best[2]):
            key=(i,best[2])
            if key not in new: q=dict(p); q['bodies']=[(*mesh_vf(best[3]),p['bodies'][0][2])]; q['proxy']=None if p['proxy'] is None else p['proxy']; new[key]=len(P); P.append(q)
            i=new[key]
        D['inst'][k]=(u,i,T2,e)
        if best[0]-.12*best[2][1]-.1*abs(best[2][0])>tol: bad.append(f'{u} ({best[0]:.0f} мм³)')
    if new:      # убрать сетки, которые больше никто не использует
        used=sorted({i for _,i,_,_ in D['inst']}); m={a:b for b,a in enumerate(used)}; D['parts']=[P[a] for a in used]; D['inst']=[(u,m[i],T,e) for u,i,T,e in D['inst']]
    return (f'шплинты: повёрнуто или удлинено {n}' if n else '')+(('; ' if n else 'шплинты: ')+'не поместились '+', '.join(sorted(set(bad))) if bad else '')
if __name__=='__main__':
    import sys,pickle,os
    for f in map(int,sys.argv[1:]): D=pickle.load(open(f'out/fig{f:02d}.pkl','rb')); print(f,spin(D) or 'всё чисто')
