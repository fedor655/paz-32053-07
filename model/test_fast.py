import sys,time,json,os; sys.path.insert(0,os.path.dirname(os.path.abspath(__file__)))
for q in (sys.stdout,sys.stderr):
    if hasattr(q,'reconfigure'): q.reconfigure(encoding='utf-8',errors='replace')      # вывод в файл на Windows
from fast import *
t0=time.time(); bad=0
def c(n,p):
    global bad
    for b,m in p.bodies:
        ok=b.status()==m3.Error.NoError and b.volume()>0
        if not ok: bad+=1; print('ПЛОХО',n,b.status(),b.volume())
    lo,hi=p.bbox(); print(f"{n:22s} tri={p.tris():5d} low={sum(b.num_tri() for b,_ in (p.low or []))} bbox {np.round(lo,2)}..{np.round(hi,2)} V={sum(b.volume() for b,_ in p.bodies):.0f} тел={sum(len(b.decompose()) for b,_ in p.bodies)}")
for n,p in {'bolt M12x35':bolt(12,35),'bolt M8x100':bolt(8,100),'bolt cyl':bolt(8,16,head_='cyl'),'pan':bolt(5,12,head_='pan'),'csk':bolt(6,22,head_='csk'),'ocsk':bolt(6,14,head_='ocsk'),'cheese':bolt(6,18,head_='cheese'),'sems':bolt(8,20,washer=True),'carriage':bolt(10,40,head_='carriage'),
 'tapping':tapping(4,18),'tap ocsk':tapping(4,12,'ocsk'),'nut M12':nut(12),'castle':nut(20,1.5,kind='castle'),'flange':nut(10,kind='flange'),'lock':nut(8,kind='lock'),'cap':nut(8,kind='cap'),'wing':nut(8,kind='wing'),'round':nut(50,1.5,m=12,kind='round',D=75),'weld':nut(8,kind='weld'),
 'washer':washer(12),'spring':spring_washer(12),'springOT':spring_washer(12,'OT'),'tooth':tooth_washer(6),'tab':tab_washer(20,40,1.5,(14,10),8),'stud':stud(12,60),'cotter':cotter(4,40),'cotter0':cotter(4,40,0),'clevis':clevis(10,50),'rivet':rivet(5,14,grip=6),'blind':rivet(3.3,13,'blind',4),'pin':pin(6,28,spring=True),
 'key':key(8,7,30),'woodruff':woodruff(6,22),'clipE':circlip_ext(30),'clipI':circlip_int(62),'grease0':grease(),'grease45':grease(6,1,45),'plugc':plug_cone(20,14,hexin=10),'plugb':plug_bolt(22,1.5,16),'welch':welch(40),'worm':clamp_worm(40),'band':clamp_band(50)}.items(): c(n,p)
print('плохих',bad,round(time.time()-t0,2),'с')
R=json.load(open(os.path.join(os.path.dirname(os.path.abspath(__file__)),'data','rows.json'),encoding='utf-8'))['rows']; ok=no=er=0; un={}; seen={}
t0=time.time()
for r in R:
    if not r['q'] or 'dup' in r or not re.match(r'(Болт|Гайка|Шайба|Винт|Шплинт|Шпилька|Заклепка|Палец|Штифт)',r['name']): continue
    s=spec(r['name'],r['code'])
    if not s: no+=1; un[r['name'][:40]]=un.get(r['name'][:40],0)+1; continue
    k=(s['type'],s.get('d'),s.get('P'),s.get('L'),s.get('kind'))
    if k in seen: ok+=1; continue
    try: seen[k]=auto(r['name']); ok+=1
    except Exception as e: er+=1; print('ОШ',r['uid'],r['name'],s,e)
print('распознано',ok,'уникальных',len(seen),'без размера',no,'ошибок',er,round(time.time()-t0,2),'с')
if '-v' in sys.argv: print(un); print(sorted(map(str,seen)))
