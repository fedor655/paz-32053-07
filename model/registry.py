"""registry.py — сборка рисунка каталога: каждая строка таблицы получает геометрию или обоснованный пропуск.
    F=Fig(19); F.base=матрица рисунка→машина
    F.add(5, part, at=[…], ex=(0,0,80));  F.skip(1,'ASM',of=[2,3]);  F.bolt_up(at,grip,top=[31,30,29],bottom=[…]);  F.save()
Ссылка на строку: 5 (номер строки row), '19.005' (uid) или 'p6' (номер позиции, если он один)."""
import os,sys,json,pickle,time
from contextlib import contextmanager
from core import *
import fast
HERE=os.path.dirname(os.path.abspath(__file__))
_DB=None
def _rj(p):
    with open(p,encoding='utf-8') as h: return json.load(h)
def db():
    global _DB
    if _DB is None:
        rd=lambda p: json.loads(open(p,encoding='utf-8').read()) if False else _rj(p); _DB=rd(os.path.join(HERE,'data','rows.json')); f=os.path.join(HERE,'data','rows0.json')
        if os.path.exists(f): _DB['rows']+=rd(f)      # рис. 0 — габаритный макет (blockout.py), в каталоге его нет
    return _DB
WHY={'ASM':'сборка: построены её составные части (of)','ALT':'вариант исполнения: построена другая деталь (of)','DUP':'та же физическая деталь построена в другой строке/рисунке (of)','KIT':'расходный материал/комплект без собственной формы','NA':'на ПАЗ-32053-07 не ставится'}
class Fig:
    def __init__(s,n,base=None):
        s.n=n; s.rows={r['uid']:r for r in db()['rows'] if r['fig']==n}; s.title=db()['figs'].get(str(n),''); s.base=np.eye(4) if base is None else np.asarray(base,float)
        s.parts=[];s._pid={};s.inst=[];s.skips={};s._T=[np.eye(4)];s._ex=[np.zeros(3)];s._auto={};s.t0=time.time();s.notes=[];s.ports={};s.mult={};s.view=None
    # — строки —
    def uid(s,k):
        if isinstance(k,(int,np.integer)): u=f'{s.n:02d}.{int(k):03d}'
        elif isinstance(k,str) and k.startswith('p'):
            L=[u for u,r in s.rows.items() if r['pos']==k[1:] and r['q']]
            if len(L)!=1: raise KeyError(f'позиция {k}: подходит строк {len(L)}: {L}')
            u=L[0]
        else: u=k
        if u not in s.rows: raise KeyError(f'нет строки {u} на рис. {s.n}')
        return u
    def row(s,k): return s.rows[s.uid(k)]
    def q(s,k): return s.row(k)['q']
    def P(s,k,**kw):
        """стандартная деталь по наименованию строки (fast.auto); одинаковые параметры → одна и та же сетка"""
        r=s.row(k); key=(fast.spec(r['name'],r['code']) or {}).__repr__()+repr(sorted(kw.items(),key=lambda t:t[0]))
        if key not in s._auto: s._auto[key]=fast.auto(r['name'],r['code'],**dict(kw))
        return s._auto[key]
    # — системы координат —
    @contextmanager
    def sub(s,T=None,ex=(0,0,0)):
        """вложенный узел: at и ex внутри заданы в осях T; ex — общий вынос узла на разнесённом виде (в осях снаружи)"""
        T=np.eye(4) if T is None else (np.asarray(T,float) if np.shape(T)==(4,4) else Tr(*T)); e=s._ex[-1]+s._T[-1][:3,:3]@np.asarray(ex,float); s._T.append(s._T[-1]@T); s._ex.append(e)
        try: yield s
        finally: s._T.pop(); s._ex.pop()
    # — детали —
    def _part(s,p,mat):
        if p is None: raise ValueError('нет детали')
        k=(id(p),mat)
        if k in s._pid: return s._pid[k]
        if isinstance(p,Part) and mat and {m for _,m in p.bodies}!={mat}:
            if len({m for _,m in p.bodies})>1: raise ValueError(f'mat=«{mat}» для детали из нескольких материалов: задайте материалы внутри Part или вызовите .remat()')
            q=p.remat(mat)
        else: q=as_part(p,mat or 'steel')
        s.parts.append(q); s._pid[k]=len(s.parts)-1; s._keep=getattr(s,'_keep',[]); s._keep.append(p); return len(s.parts)-1
    def add(s,k,part,at=None,mat=None,ex=None,over=False):
        """поставить деталь строки k. at — матрица/точка или список; ex — вектор выноса (или список по экземплярам) в текущих осях"""
        u=s.uid(k); r=s.rows[u]
        if not r['q'] and not over: raise ValueError(f"{u} «{r['name']}» не ставится на 32053-07 (кол-во 0)")
        i=s._part(part,mat); at=[np.eye(4)] if at is None else at
        if np.shape(at)==(4,4) or (np.ndim(at)==1 and len(at)==3 and np.isscalar(at[0])): at=[at]
        exs=[(0,0,0)]*len(at) if ex is None else ([ex]*len(at) if np.ndim(ex)==1 else list(ex))
        for t,e in zip(at,exs):
            t=np.asarray(t,float); t=t if t.shape==(4,4) else Tr(*t); W=s._T[-1]@t
            if abs(np.linalg.det((s.base@W)[:3,:3])-1)>.002 or np.abs(W[:3,:3]@W[:3,:3].T-np.eye(3)).max()>.002: raise ValueError(f'{u}: матрица экземпляра с зеркалом или масштабом — нельзя. Зеркальную деталь делайте part.mirror("y") и ставьте обычным поворотом')
            s.inst.append((u,i,W,s._ex[-1]+s._T[-1][:3,:3]@np.asarray(e,float)))
        return part
    def bolt_up(s,at,grip=0,top=(),bottom=(),ex=(0,0,0),gap=1.0,flip=False):
        """пакет крепежа. at — рамки: начало на наружной поверхности пакета деталей, +Z наружу (к головке болта).
        top — строки от поверхности наружу (шайба, пружинная, болт — последним), bottom — от дальней поверхности (на глубине grip) наружу (шайба, пружинная, гайка).
        Элемент — номер строки (деталь берётся по наименованию) или (строка, Part). ex — общий вынос (в текущих осях), разнос пакета считается сам."""
        if np.shape(at)==(4,4): at=[at]
        def norm(L): return [(x,s.P(x)) if not isinstance(x,tuple) else x for x in L]
        ex=np.asarray(ex,float)
        for t in at:
            t=np.asarray(t,float); t=t if t.shape==(4,4) else Tr(*t)
            if flip: t=t@Rx(180)
            for L,sg,z0 in((norm(top),1,0.0),(norm(bottom),-1,-float(grip))):
                B=t@Tr(0,0,z0)@(np.eye(4) if sg>0 else Rx(180)); z=0.0; o=0.0; n=B[:3,2]
                Lb=max([p.info.get('L',0) for _,p in L if p.info.get('kind') in('bolt','screw')] or [0])
                for k,p in L:
                    d=p.info.get('d',8); o+=max(6,1.1*d)*gap
                    if p.info.get('kind') in('bolt','screw'): o+=p.info.get('L',0)*.95*gap
                    s.add(k,p,B@Tr(0,0,z),ex=ex+n*o); z+=p.info.get('h',0); o+=p.info.get('h',0)
    def skip(s,k,why,of=None,note=''):
        """не строить строку: why = ASM | ALT | DUP | KIT | NA; of — строки, где лежит геометрия"""
        if why not in WHY: raise ValueError(f'причина {why}? допустимо {list(WHY)}')
        for x in (k if isinstance(k,(list,tuple,range)) else [k]):
            u=s.uid(x); O=[(y if isinstance(y,str) and '.' in y else s.uid(y)) for y in (of if isinstance(of,(list,tuple,range)) else [of])] if of is not None else []
            if why in('ASM','ALT','DUP') and not O: raise ValueError(f'{u}: для {why} укажите of')
            s.skips[u]=dict(why=why,of=O,note=note)
    def per(s,k,n,note=''):
        """количества этих строк в каталоге даны на ОДИН узел, а в машине таких узлов n: ждать q·n экземпляров (камеры рис. 49, повторяющиеся сборки)"""
        for x in (k if isinstance(k,(list,tuple,range)) else [k]): s.mult[s.uid(x)]=int(n)
        if note: s.notes.append(note)
    def dups(s):
        """автоматически пропустить строки, закреплённые за другим рисунком (поле dup в rows.json)"""
        for u,r in s.rows.items():
            if r['q'] and r.get('dup') and u not in s.skips: s.skips[u]=dict(why='DUP',of=r['dup'],note='')
    def port(s,name,at,note='',**data):
        """объявить посадочное место для соседних рисунков: рамка(и) в текущих осях, +Z — наружу от этой детали (откуда заводится болт/ответная деталь). data — размеры (d=, P=, D=, r= …)"""
        if np.shape(at)==(4,4) or (np.ndim(at)==1 and len(at)==3 and np.isscalar(at[0])): at=[at]
        s.ports[name]=dict(T=[s.base@s._T[-1]@(np.asarray(t,float) if np.shape(t)==(4,4) else Tr(*t)) for t in at],note=note,**data)
    # — итог —
    def report(s):
        c={}
        for u,*_ in s.inst: c[u]=c.get(u,0)+1
        act=[u for u,r in s.rows.items() if r['q']]; miss=[u for u in act if u not in c and u not in s.skips]; bad=[(u,c[u],s.rows[u]['q']*s.mult.get(u,1)) for u in c if c[u]!=s.rows[u]['q']*s.mult.get(u,1) and u not in s.skips]
        return c,act,miss,bad
    def save(s,quiet=False):
        c,act,miss,bad=s.report(); P=[]
        for p in s.parts:
            g=lambda L: None if L is None else [(*mesh_vf(b),str(m)) for b,m in L]
            sb=[(m.gid,m.sub,tuple(round(float(t),3) for t in m.ex)) if isinstance(m,SM) else (0,'',(0.,0.,0.)) for _,m in p.bodies]; n_=len({t[0] for t in sb}); sb=sb if n_>1 or (sb and sb[0][1] and (len(sb)>1 or len(p.bodies[0][0].decompose())>1)) else None      # имена составных частей — по телам
            P.append(dict(sub=sb,bodies=g(p.bodies),low=g(p.low),proxy=None if p.proxy is None else mesh_vf(p.proxy),info={k:v for k,v in p.info.items() if isinstance(v,(int,float,str))}))
        D=dict(reads={n:h for n,h in _READS.items() if n!=s.n},fig=s.n,title=s.title,base=s.base,parts=P,inst=[(u,i,(s.base@T).astype(np.float64),(s.base[:3,:3]@e)) for u,i,T,e in s.inst],skips=s.skips,notes=s.notes,ports=s.ports,mult=s.mult,view=s.view); sp=''
        if os.environ.get('SPIN','1')!='0':      # шплинты: усики не сквозь соседей (spin.py); до отпечатка — места деталей меняются
            try:
                import spin; sp=spin.spin(D)
            except Exception as e: sp=f'шплинты: не проверены ({type(e).__name__} {e})'
        D['h']=digest(D)
        f=os.path.join(HERE,'out',f'fig{s.n:02d}.pkl'); em=''
        if os.environ.get('EX','1')!='0':        # разнос без врезаний (explode.py); EX=0 — пропустить в черновом прогоне
            try:
                import explode; old=None
                if os.path.exists(f):
                    with open(f,'rb') as h: old=pickle.load(h)
                em=explode.on_save(D,old)
            except Exception as e: em=f'разнос: не проверен ({type(e).__name__} {e})'
        tmp=f+f'.{os.getpid()}.tmp'
        # tmp=f+f'.{os.getpid()}.tmp'
        with open(tmp,'wb') as h: pickle.dump(D,h,protocol=5)
        for k_ in range(40):                 # файл может на миг держать соседний процесс (WinError 5)
            try: os.replace(tmp,f); break
            except PermissionError:
                if k_==39: raise
                time.sleep(.25)
        if em and not quiet: print('  '+em)
        if sp and not quiet: print('  '+sp)
        if not quiet:
            if s.ports: print('  посадочные места:',', '.join(f'{k}×{len(v["T"])}' for k,v in s.ports.items()))
            tri=sum(len(b[1]) for p in P for b in p['bodies']); ti=sum(sum(len(b[1]) for b in P[i]['bodies']) for _,i,_,_ in s.inst)
            print(f"Рис.{s.n} «{s.title}»: строк {len(act)}, построено {len([u for u in act if u in c])}, пропусков {len(s.skips)}, экземпляров {len(s.inst)}, уникальных сеток {len(P)}, треуг. {tri} (с повторами {ti}), {time.time()-s.t0:.1f} с")
            for u in miss: r=s.rows[u]; print(f"  НЕТ ГЕОМЕТРИИ {u} поз.{r['pos']} {r['code']} «{r['name']}» ×{r['q']}")
            for u,a,b in bad: r=s.rows[u]; print(f"  КОЛИЧЕСТВО {u} поз.{r['pos']} «{r['name']}»: поставлено {a}, в каталоге {b}")
            if not miss and not bad: print('  покрытие полное, количества совпадают')
        return f
_READS={}      # какие рисунки прочитаны при сборке и их отпечатки: run_all.py --stale перестраивает только устаревшие
def digest(D):
    """отпечаток рисунка: габариты, объёмы и материалы тел, места деталей, порты — меняется, только если изменилась геометрия"""
    import hashlib; h=hashlib.blake2b(digest_size=8); r=lambda x,n=2: (np.round(np.asarray(x,float),n)+0.).tobytes()
    for p in D['parts']:
        for V,F,m in p['bodies']:
            x=np.asarray(V,float); a,b,c=x[F[:,0]],x[F[:,1]],x[F[:,2]]; h.update(r(np.r_[x.min(0),x.max(0)])+('%.4g'%(np.einsum('ij,ij->',a,np.cross(b,c))/6)).encode()+str(m).encode())
    for u,i,T,e in D['inst']: h.update(u.encode()+r(T,3))
    for k in sorted(D['ports']):
        q=D['ports'][k]; h.update(k.encode()+b''.join(r(t,3) for t in q['T'])+str(sorted((a,round(b,3)) for a,b in q.items() if isinstance(b,(int,float)))).encode())
    return h.hexdigest()
def load(n):
    _READS.setdefault(n,'')
    with open(os.path.join(HERE,'out',f'fig{n:02d}.pkl'),'rb') as h: D=pickle.load(h)
    _READS[n]=D.get('h','') if isinstance(D,dict) else ''; return D
def ports(n):
    """посадочные места готового рисунка n: {имя: dict(T=[рамки в осях МАШИНЫ],note=…,размеры…)}; {} — рисунок ещё не построен"""
    try: return load(n).get('ports',{})
    except FileNotFoundError: return {}
def port(n,name,base=None,default=None):
    """рамки посадочного места name рисунка n; base — перевести в эти оси (например F.base). Нет места — default"""
    p=ports(n).get(name)
    if p is None:
        if default is None: raise KeyError(f'рис. {n}: нет посадочного места «{name}»; есть: {list(ports(n))}')
        return default
    return [t if base is None else np.linalg.inv(base)@t for t in p['T']]
def placed(n,uid=None,base=None):
    """готовые детали рисунка n: [(uid, матрица, Manifold)] в осях МАШИНЫ (или base) — чтобы измерить соседа: bounding_box(), вычесть, найти отверстие. uid — строка '24.012', номер строки 12, список или None (все)"""
    from manifold3d import Mesh
    D=load(n); L=None if uid is None else {u if isinstance(u,str) else f'{n:02d}.{int(u):03d}' for u in (uid if isinstance(uid,(list,tuple,set)) else [uid])}; o=[]; M=None if base is None else np.linalg.inv(base); c={}
    for u,i,T,e in D['inst']:
        if L is not None and u not in L: continue
        if i not in c: b=[Manifold(Mesh(v,f)) for v,f,_ in D['parts'][i]['bodies']]; c[i]=b[0] if len(b)==1 else union(b)
        W=T if M is None else M@T; o.append((u,W,c[i].transform(np.asarray(W,float)[:3,:4])))
    return o
