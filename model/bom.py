"""bom.py — ведомость деталей и покрытие: python bom.py [файл.xlsx]
 листы: Сводка, Детали (каждая строка каталога), Состав сборок (на какие части разбирается строка), Рисунки, Допущения."""
import sys,os,json,glob,pickle
sys.path.insert(0,os.path.dirname(os.path.abspath(__file__)))
import numpy as np
from core import MATS
from openpyxl import Workbook
from openpyxl.styles import Font,PatternFill,Alignment,Border,Side
from openpyxl.utils import get_column_letter as L
HERE=os.path.dirname(os.path.abspath(__file__))
WHY={'ASM':'сборка — построены составные части','ALT':'вариант — построена другая деталь','DUP':'та же деталь в другом рисунке','KIT':'расходный материал без формы','NA':'не ставится'}
MN=dict(steel='сталь',steel_dark='сталь',steel_bright='сталь',zinc='сталь оцинк.',zinc_white='сталь оцинк.',phosphate='сталь фосф.',chrome='хром',spring='сталь пружинная',cast_iron='чугун',forged='сталь кованая',alu='алюминий',alu_cast='алюминиевое литьё',copper='медь',brass='латунь',bronze='бронза',babbitt='баббит',solder='припой',rubber='резина',tyre='резина шинная',rubber_grey='резина',hose='резина',glass='стекло',glass_tint='стекло',fabric='ткань',fabric2='ткань',vinyl='винилискожа',foam='поролон',felt='войлок',insulation='утеплитель',linoleum='линолеум',plywood='фанера',hardboard='ДВП',carpet='ковёр',gasket='прокладочный',paronite='паронит',cork='пробка',paper='бумага',friction='фрикционный',ceramic='керамика',carbon='графит',mirror='зеркало',nylon='капрон')
def mname(m): return MN.get(m) or ('сталь окраш.' if m.startswith(('paint','primer','panel')) else 'пластмасса' if m.startswith(('plastic','lens','trim')) else 'медь изол.' if m.startswith('wire') else m)
def main():
    o=sys.argv[1] if len(sys.argv)>1 else os.path.join(HERE,'tmp','bom.xlsx'); DB=json.load(open(os.path.join(HERE,'data','rows.json'),encoding='utf-8')); act=[r for r in DB['rows'] if r['q']>0]; R={r['uid']:r for r in act}
    I={};SK={};MU={};NT={};FG={};SB={};phys=0
    import subparts as SP
    for p in sorted(glob.glob(os.path.join(HERE,'out','fig??.pkl'))):
        D=pickle.load(open(p,'rb')); f=D['fig']
        if f==0: continue
        P=[]
        for q in D['parts']:
            m=0;V=np.vstack([b[0] for b in q['bodies']]); mt={}
            for v,t,k in q['bodies']: x=v[t].astype(float); g=abs(np.einsum('ij,ij->i',x[:,0],np.cross(x[:,1],x[:,2])).sum()/6)*MATS[k][6]*1e-6; m+=g; mt[mname(k)]=mt.get(mname(k),0)+g
            P.append((m,sorted((V.max(0)-V.min(0)).tolist(),reverse=True),', '.join(k for k,_ in sorted(mt.items(),key=lambda t:-t[1])[:3]),V.mean(0),sum(len(b[1]) for b in q['bodies'])))
        K=[]
        for q in D['parts']:
            n_=len({t[0] for t in q['sub']}) if q.get('sub') else 1; Lp=SP.split(q) if n_>1 else None; g={}      # частей столько, сколько названо в поле sub: так же считают README, сайт и GLB
            for z in Lp or []:
                x=g.setdefault(z['name'],dict(n=0,m=0,mt={},s=None)); x['n']+=1; V=np.vstack([t[0] for t in z['bodies']]).astype(float); x['s']=x['s'] or sorted((V.max(0)-V.min(0)).tolist(),reverse=True)
                for v,t,k in z['bodies']: y=np.asarray(v,float)[t]; w=abs(np.einsum('ij,ij->i',y[:,0],np.cross(y[:,1],y[:,2])).sum()/6)*MATS[str(k)][6]*1e-6; x['m']+=w; x['mt'][mname(str(k))]=x['mt'].get(mname(str(k)),0)+w
            K.append((n_,g))
        for u,i,T,e in D['inst']:
            phys+=K[i][0]
            if K[i][0]>1 and u not in SB: SB[u]=K[i]
            m,s,mt,c,tr=P[i]; a=I.setdefault(u,dict(n=0,m=0,s=s,mt=mt,at=(T@np.r_[c,1])[:3],m1=m)); a['n']+=1; a['m']+=m
        SK.update(D['skips']); MU.update(D.get('mult',{})); NT[f]=D.get('notes',[]); FG[f]=dict(n=len(D['inst']),t=sum(q[4] for q in P))
    W=Workbook(); H=Font(bold=True,color='FFFFFF',name='Arial',size=10); HF=PatternFill('solid',fgColor='1F4E79'); base=Font(name='Arial',size=10); th=Side(style='thin',color='D9D9D9')
    def sheet(name,heads,rows,widths,num=()):
        s=W.create_sheet(name); s.append(heads)
        for r in rows: s.append(r)
        for c in s[1]: c.font=H;c.fill=HF;c.alignment=Alignment(wrap_text=True,vertical='center')
        for i,w in enumerate(widths,1): s.column_dimensions[L(i)].width=w
        s.freeze_panes='A2'; s.auto_filter.ref=f'A1:{L(len(heads))}{max(2,len(rows)+1)}'; s.row_dimensions[1].height=30
        for row in s.iter_rows(min_row=2,max_row=len(rows)+1):
            for c in row:
                c.font=base
                if c.column in num: c.number_format=num[c.column]
        return s
    det=[]
    for r in act:
        u=r['uid'];a=I.get(u);k=SK.get(u); st='построена' if a else WHY[k['why']] if k else 'нет геометрии'; of=', '.join(k['of']) if k and not a else ''
        det.append([u,r['fig'],DB['figs'].get(str(r['fig']),''),None if r['pos']=='–' else (int(r['pos']) if r['pos'].isdigit() else r['pos']),r['code'],r['name'],r['q'],a['n'] if a else 0,st,of,a['mt'] if a else '',round(a['m1'],4) if a else None,round(a['m'],3) if a else None,' × '.join(f'{x:.0f}' if x>=10 else f'{x:.1f}' for x in a['s']) if a else '',round(a['at'][0]) if a else None,round(a['at'][1]) if a else None,round(a['at'][2]) if a else None])
    W.remove(W.active); S=W.create_sheet('Сводка'); n_b=sum(r['uid'] in I for r in act); n_s={}
    for r in act:
        if r['uid'] not in I: w=SK[r['uid']]['why'] if r['uid'] in SK else '—'; n_s[w]=n_s.get(w,0)+1
    inst=sum(a['n'] for a in I.values()); mass=sum(a['m'] for a in I.values())
    T=[('Автобус ПАЗ-32053-07 — ведомость деталей 3D-модели',None),('Модель построил ИИ, ошибки почти наверняка есть. Для ремонта и заказа деталей не годится.',None),('',None),('Строк каталога для ПАЗ-32053-07',len(act)),('Построено отдельными деталями, строк',n_b),('Сборки — построены их части',n_s.get('ASM',0)),('Варианты исполнения — построен другой',n_s.get('ALT',0)),('Повторы той же детали в другом рисунке',n_s.get('DUP',0)),('Расходные материалы без формы',n_s.get('KIT',0)),('Не ставится',n_s.get('NA',0)),('Без геометрии',n_s.get('—',0)),('Деталей каталога в модели, шт.',inst),('Строк, которые разбираются на части',len(SB)),('Всего отдельных частей в модели, шт.',phys),('Масса модели, кг',round(mass)),('Снаряжённая масса по каталогу, кг',5380)]
    for a_,b_ in T: S.append([a_,b_])
    S.column_dimensions['A'].width=52;S.column_dimensions['B'].width=14
    for row in S.iter_rows():
        for c in row: c.font=base
    S['A1'].font=Font(name='Arial',size=14,bold=True); S['A2'].font=Font(name='Arial',size=10,bold=True,color='B83A00')
    sheet('Детали',['№ строки','Рис.','Рисунок','Поз.','Обозначение','Наименование','Кол-во по каталогу','В модели, шт.','Состояние','Где построена','Материал','Масса 1 шт., кг','Масса всего, кг','Габарит, мм','X, мм','Y, мм','Z, мм'],det,[10,6,30,6,22,46,10,10,30,16,22,10,10,18,8,8,8],{12:'0.000',13:'0.00'})
    size=lambda s:' × '.join(f'{x:.0f}' if x>=10 else f'{x:.1f}' for x in s)
    sheet('Состав сборок',['№ строки','Рис.','Поз.','Обозначение','Сборка по каталогу','Часть','В одной сборке, шт.','Материал','Масса 1 шт., кг','Габарит, мм'],[[u,R[u]['fig'],None if R[u]['pos']=='–' else (int(R[u]['pos']) if R[u]['pos'].isdigit() else R[u]['pos']),R[u]['code'],R[u]['name'],nm,x['n'],', '.join(k for k,_ in sorted(x['mt'].items(),key=lambda t:-t[1])[:3]),round(x['m']/x['n'],4),size(x['s'])] for u in sorted(SB) if u in R for nm,x in SB[u][1].items()],[10,6,6,22,44,44,12,26,12,20],{9:'0.0000'})
    fr=[]
    for f,t in sorted(DB['figs'].items(),key=lambda kv:int(kv[0])):
        q=[r for r in act if r['fig']==int(f)]
        if q: fr.append([int(f),t,len(q),sum(r['uid'] in I for r in q),sum(r['uid'] not in I and r['uid'] in SK for r in q),sum(r['uid'] not in I and r['uid'] not in SK for r in q),FG.get(int(f),{}).get('n',0),round(sum(I[r['uid']]['m'] for r in q if r['uid'] in I),1),FG.get(int(f),{}).get('t',0)])
    sheet('Рисунки',['Рис.','Название','Строк','Построено','Пропущено с причиной','Нет геометрии','Деталей, шт.','Масса, кг','Треугольников'],fr,[6,60,8,10,12,10,10,10,14],{8:'0.0'})
    sheet('Допущения',['Рис.','Что принято без прямого указания в каталоге'],[[f,t] for f in sorted(NT) for t in NT[f]],[6,140])
    os.makedirs(os.path.dirname(os.path.abspath(o)),exist_ok=True); W.save(o); print(o,f'строк {len(act)}, построено {n_b}, деталей {inst}, масса {mass:.0f} кг; причины {n_s}')
if __name__=='__main__':
    for q in (sys.stdout,sys.stderr):
        if hasattr(q,'reconfigure'): q.reconfigure(encoding='utf-8',errors='replace')      # вывод в файл на Windows
    main()
