"""run_all.py — перестроить рисунки в порядке зависимостей: python run_all.py [--figs 1,2] [--jobs 5] [--from 59]
 зависимости берутся из самих скриптов: port(N,…), placed(N,…), ports(N), load(N). --from N — только N и всё, что от него зависит.
 --stale — перестроить только рисунки, у которых после сборки изменились прочитанные соседи (отпечатки registry.digest) или код; повторять, пока не сойдётся; --dry — только показать."""
import sys,os,re,glob,time,subprocess,argparse,concurrent.futures as cf
for q in (sys.stdout,sys.stderr):
    if hasattr(q,'reconfigure'): q.reconfigure(encoding='utf-8',errors='replace')      # на Windows вывод в файл идёт в cp1251, и печать падает на «→», «∩», «×»
ENV={**os.environ,'PYTHONUTF8':'1'}      # рисункам — тоже UTF-8
H=os.path.dirname(os.path.abspath(__file__)); a=argparse.ArgumentParser(); a.add_argument('--figs',default=''); a.add_argument('--jobs',type=int,default=5); a.add_argument('--stale',action='store_true'); a.add_argument('--from',dest='fr',default=''); a.add_argument('--dry',action='store_true'); x=a.parse_args()
S={int(os.path.basename(p)[3:5]):open(p,encoding='utf-8').read() for p in glob.glob(os.path.join(H,'figs','fig??.py'))}
D={f:{int(m) for m in re.findall(r'\b(?:port|ports|placed|load|_load)\(\s*(\d{1,2})\s*[,)]',s)}&set(S)-{f} for f,s in S.items()}
for f,s in S.items():
    for m in re.findall(r'for\s+\w+\s+in\s*\(([\d,\s]+)\)\s*:[^\n]*\b(?:port|placed)\(',s): D[f]|={int(t) for t in m.replace(' ','').split(',') if t}&set(S)-{f}
import pickle
def state():
    """{рис.: (отпечаток, {прочитанный рис.: его отпечаток тогда})}; None — не построен или построен до учёта связей"""
    o={}
    for f in S:
        try:
            with open(os.path.join(H,'out',f'fig{f:02d}.pkl'),'rb') as h: d=pickle.load(h)
            o[f]=(d['h'],d['reads']) if 'h' in d else None
        except (OSError,EOFError,pickle.UnpicklingError): o[f]=None
    return o
Z=state()
for f,z in Z.items():
    if z: D[f]=(D[f]|set(z[1]))&set(S)-{f}      # связи по коду и по последнему запуску
def why(f,Z):
    """почему рисунок устарел: список рисунков, изменившихся после его сборки; пусто — свежий"""
    if Z[f] is None: return ['нет сборки']
    r=[n for n,h in Z[f][1].items() if n in S and Z.get(n) and Z[n][0]!=h]
    try:
        if os.path.getmtime(os.path.join(H,'figs',f'fig{f:02d}.py'))>os.path.getmtime(os.path.join(H,'out',f'fig{f:02d}.pkl')): r.append('код')
    except OSError: pass
    return r
def run(f):
    t=time.time(); r=subprocess.run([sys.executable,'-X','utf8',os.path.join(H,'figs',f'fig{f:02d}.py')],cwd=H,env=ENV,capture_output=True,text=True,encoding='utf-8',errors='replace',timeout=900); return f,r,time.time()-t
if x.stale:
    # перестраивать только устаревшее, пока ничего не меняется; рисунок — не больше 3 раз (взаимные ссылки могут не сойтись)
    only=set(int(t) for t in x.figs.split(',')) if x.figs else set(S); N={}; bad={}; t0=time.time(); live={}; idle=set()
    if x.dry:
        for f in sorted(only):
            w=why(f,Z)
            if w: print(f'рис. {f}: устарел из-за {w}')
        sys.exit()
    with cf.ThreadPoolExecutor(x.jobs) as P:
        while True:
            Z=state(); st={f for f in only if why(f,Z) and N.get(f,0)<3 and f not in bad and f not in live}
            free=sorted(f for f in st if not (D[f]&(st|set(live))))
            if not free and not live and st: free=[min(st,key=lambda f:len(D[f]&st))]
            for f in free[:x.jobs-len(live)]: live[f]=P.submit(run,f); N[f]=N.get(f,0)+1
            if not live: break
            cf.wait(live.values(),return_when=cf.FIRST_COMPLETED)
            for f in [f for f,q in live.items() if q.done()]:
                _,q,dt=live.pop(f).result(); w=[l for l in (q.stdout or '').splitlines() if 'НЕТ ГЕОМ' in l or 'КОЛИЧЕСТВО' in l]
                if q.returncode: bad[f]=(q.stderr or '').strip().splitlines()[-1:]; print(f'!!! рис. {f}: {bad[f]}',flush=True)
                else: print(f'рис. {f} — {dt:.0f} с'+('; '+'; '.join(w[:4]) if w else ''),flush=True)
    left=[f for f in sorted(only) if why(f,Z:=state())]
    print(f'перестроено {len(N)} рис. ({sum(N.values())} запусков), {time.time()-t0:.0f} с'+(f'; ошибки: {sorted(bad)}' if bad else '')+(f'; не сошлись: {left}' if left else '; всё свежее')); sys.exit()
todo=set(int(t) for t in x.figs.split(',')) if x.figs else set(S)
if x.fr:
    todo=set(int(t) for t in x.fr.split(','))
    while True:
        n=todo|{f for f in S if D[f]&todo}
        if n==todo: break
        todo=n
order=[];left=set(todo)
while left:
    r=sorted(f for f in left if not (D[f]&left))
    if not r: r=[min(left,key=lambda f:len(D[f]&left))]; print('ЦИКЛ зависимостей, разрываю на',r[0],{f:sorted(D[f]&left) for f in left})
    order.append(r); left-=set(r)
print('уровни:',' → '.join(','.join(map(str,r)) for r in order))
if x.dry: sys.exit()
t0=time.time(); bad=[]; T={}
def run(f):
    t=time.time(); r=subprocess.run([sys.executable,'-X','utf8',os.path.join(H,'figs',f'fig{f:02d}.py')],cwd=H,env=ENV,capture_output=True,text=True,encoding='utf-8',errors='replace',timeout=600); return f,r,time.time()-t
with cf.ThreadPoolExecutor(x.jobs) as P:
    for r in order:
        for f,q,dt in P.map(run,r):
            T[f]=dt; o=(q.stdout or '').strip().splitlines(); warn=[l for l in o if 'НЕТ ГЕОМ' in l or 'КОЛИЧЕСТВО' in l]
            if q.returncode: bad.append(f); print(f'!!! рис. {f}: ошибка\n'+'\n'.join((q.stderr or '').strip().splitlines()[-6:]))
            elif warn: print(f'рис. {f}: '+'; '.join(warn[:6]))
print(f'построено {len(T)-len(bad)} из {len(T)}, {time.time()-t0:.0f} с; самые долгие: '+', '.join(f'{f}: {t:.0f} с' for f,t in sorted(T.items(),key=lambda t:-t[1])[:8])+(f'; ОШИБКИ: {bad}' if bad else ''))
