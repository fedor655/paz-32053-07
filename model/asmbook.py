"""asmbook.py — альбом «сборки по частям»: python asmbook.py [--figs 19,71] [--jobs 2] [--min 3] [--pdf файл.pdf]
 Каждая строка каталога, которая физически состоит из нескольких вещей, показана разобранной: номера на картинке, под ней список частей с количеством.
 Части берутся из subparts.split (имена core.asm). Одинаковые детали (обозначение + название + тот же состав) показываются один раз."""
import sys,os,glob,json,pickle,argparse,time,textwrap
sys.path.insert(0,os.path.dirname(os.path.abspath(__file__)))
import numpy as np
from PIL import Image,ImageDraw
HERE=os.path.dirname(os.path.abspath(__file__)); OUT=os.path.join(HERE,'album_asm')
WARN='Модель построил ИИ, ошибки почти наверняка есть. Для ремонта и заказа деталей не годится.'      # в шапке каждой страницы: альбом пересылают отдельно от описания
PW,PH=2340,1654; CX,CY=3,2; M=36; CW,CH=(PW-2*M)//CX,(PH-2*M-60)//CY
def load(f):
    with open(os.path.join(HERE,'out',f'fig{f:02d}.pkl'),'rb') as h: return pickle.load(h)
def top(n): return n.partition(' › ')[0]
def items(f,mn):
    """строки-сборки рисунка: [(uid, номер детали, части)] — по одной на строку"""
    import subparts as sp
    D=load(f); seen=set(); o=[]
    for u,i,T,e in D['inst']:
        if u in seen: continue
        seen.add(u); p=D['parts'][i]
        if p['info'].get('kind') in sp.KEEP: continue
        L=sp.split(p)
        if L and len({x['name'] for x in L})>=2 and len(L)>=mn: o.append((u,i,T,L))
    return D,o
def draw(D,u,i,T,L,size):
    """картинка разобранной сборки с номерами и список (номер, имя, штук)"""
    import view
    from view import render
    N={};
    for x in L: N.setdefault(x['name'],[]).append(x)
    pos={n:k+1 for k,n in enumerate(N)}; P=[];I=[];R=[]
    for k,x in enumerate(L):
        uid=f'S.{k:03d}'; P.append(dict(bodies=[tuple(b[:3]) for b in x['bodies']],low=None,proxy=None,sub=None,info={})); I.append((uid,k,T,T[:3,:3]@np.asarray(x['ex'],float))); R.append(dict(uid=uid,fig=-1,pos=str(pos[x['name']])))
    view.db=lambda: dict(rows=R); cnt=[0]
    def fnt(q): cnt[0]+=1; return FONT(int(q*(2.1 if cnt[0]==1 else 1.15)))      # номера крупные (картинка потом уменьшается), подпись масштаба обычная
    view.font=fnt
    v=D.get('view') or {}; v=v[0] if isinstance(v,list) and v else v; d=(v.get('dir') if isinstance(v,dict) else None) or 'iso'; d=d.split(';')[0]
    d_=dict(inst=I,parts=P,base=D['base'],ports={})
    im=render([-1],d,1.0,True,size=size,local=bool(isinstance(v,dict) and v.get('local')),D={-1:d_},angle=False)
    return im,[(pos[n],n,len(q)) for n,q in N.items()]
def cell(a):
    f,u,i,mn=a
    font=FONT
    try:
        D,IT=CACHE.get(f) or CACHE.setdefault(f,items(f,mn));
        while len(CACHE)>2: CACHE.pop(next(iter(CACHE)))
        t=next(x for x in IT if x[0]==u); r=ROWS[u]; im,Ls=draw(D,*t,int(CW*1.5))
    except (Exception,SystemExit) as e: return u,None,f'{type(e).__name__}: {e}'
    C=Image.new('RGB',(CW,CH),(255,255,255)); g=ImageDraw.Draw(C); h=f"Рис. {f}"+(f", поз. {r['pos']}" if r['pos']!='–' else f", строка {r['row']}")+f". {r['name']}"; z=24
    while z>15 and g.textlength(h,font=font(z))>CW-24: z-=1
    while g.textlength(h,font=font(z))>CW-24: h=h[:-2]
    g.text((12,8),h,fill=(20,60,110),font=font(z)); g.text((12,38),(r['code'] or '')+f" · {r['q']} шт. на автобусе · частей {len(t[3])}",fill=(110,116,122),font=font(17))
    fs=17; W=[f'{n} {nm}'+(f' ×{c}' if c>1 else '') for n,nm,c in Ls]
    while True:                         # сколько места нужно списку частей
        f_=font(fs); xx=12; nl=1
        for w in W:
            q=g.textlength(w+'   ',font=f_)
            if xx+q>CW-8 and xx>12: xx=12; nl+=1
            xx+=q
        if nl*(fs+5)<=230 or fs<=10: break
        fs-=1
    th=min(nl*(fs+5),260); IH=CH-64-th-18; k=min((CW-24)/im.width,IH/im.height,1); im=im.resize((int(im.width*k),int(im.height*k)),Image.LANCZOS); C.paste(im,((CW-im.width)//2,64+(IH-im.height)//2)); y=CH-th-8
    xx=12; yy=y
    for w in W:
        q=g.textlength(w+'   ',font=f_)
        if xx+q>CW-8 and xx>12: xx=12; yy+=fs+5
        if yy+fs>CH-2: g.text((xx,yy-fs-5),'…',fill=(0,0,0),font=f_); break
        n,_,s=w.partition(' '); g.text((xx,yy),n,fill=(200,30,30),font=f_); g.text((xx+g.textlength(n+' ',font=f_),yy),s,fill=(30,34,38),font=f_); xx+=q
    g.rectangle((0,0,CW-1,CH-1),outline=(214,220,226)); o=os.path.join(OUT,'cells',u+'.png'); C.save(o); return u,o,len(t[3])
CACHE={}; ROWS={}
def FONT(q):
    from PIL import ImageFont
    return ImageFont.truetype('arialbd.ttf',q)
def init(rows): ROWS.update(rows)
if __name__=='__main__':
    for q in (sys.stdout,sys.stderr):
        if hasattr(q,'reconfigure'): q.reconfigure(encoding='utf-8',errors='replace')      # вывод в файл на Windows
    a=argparse.ArgumentParser(); a.add_argument('--figs',default=''); a.add_argument('--jobs',type=int,default=2); a.add_argument('--min',type=int,default=3); a.add_argument('--pdf',default=''); a.add_argument('--list',action='store_true'); x=a.parse_args(); os.makedirs(os.path.join(OUT,'cells'),exist_ok=True); t0=time.time()
    from registry import db
    R={r['uid']:r for r in db()['rows'] if r['fig']}; F=[int(t) for t in x.figs.split(',')] if x.figs else sorted(int(os.path.basename(p)[3:5]) for p in glob.glob(os.path.join(HERE,'out','fig??.pkl'))); T=[]; seen=set()
    for f in F:
        if not f: continue
        for u,i,_,L in items(f,x.min)[1]:
            k=(R[u]['code'],R[u]['name'],len(L))
            if k in seen: continue
            seen.add(k); T.append((f,u,i,x.min))
    print(f'сборок {len(T)}, {time.time()-t0:.0f} с',flush=True)
    if x.list: sys.exit()
    import concurrent.futures as cf
    with cf.ProcessPoolExecutor(min(x.jobs,max(1,len(T))),initializer=init,initargs=(R,)) as E: Q=list(E.map(cell,T,chunksize=8))
    bad=[(u,e) for u,o,e in Q if not o]; Q=[(u,o) for u,o,_ in Q if o]; P=[]
    if bad: print('не вышло:',bad[:8],len(bad))
    font=FONT
    for n in range(0,len(Q),CX*CY):
        S=Image.new('RGB',(PW,PH),(255,255,255)); g=ImageDraw.Draw(S); L=Q[n:n+CX*CY]; h='ПАЗ-32053-07. Сборки по частям'; g.text((M,M-6),h,fill=(20,60,110),font=font(30)); t=f'{n//(CX*CY)+1}'; r=PW-M-g.textlength(t,font=font(26)); g.text((r,M-2),t,fill=(110,116,122),font=font(26))
        l=M+g.textlength(h,font=font(30))+44; z=24
        while z>12 and l+g.textlength(WARN,font=font(z))>r-44: z-=1      # между заголовком и номером страницы
        g.text((l,M+(30-z)*.9-6),WARN,fill=(184,58,0),font=font(z))
        for k,(u,o) in enumerate(L): S.paste(Image.open(o),(M+(k%CX)*CW,M+58+(k//CX)*CH))
        p=os.path.join(OUT,f'p{n//(CX*CY)+1:03d}.jpg'); S.save(p,quality=86); P.append(p)
    print(f'страниц {len(P)}, сборок {len(Q)}, {time.time()-t0:.0f} с')
    if x.pdf and P:
        os.makedirs(os.path.dirname(os.path.abspath(x.pdf)),exist_ok=True); I=[Image.open(p) for p in P]; I[0].save(x.pdf,save_all=True,append_images=I[1:],resolution=200,quality=84); print(x.pdf,os.path.getsize(x.pdf)//2**20,'МБ')
