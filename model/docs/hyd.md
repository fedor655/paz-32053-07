# hyd.py — трубки, шланги, пневматика, гидравлика, баки, тросы
`from hyd import *` — после `from registry import *` (имена не пересекаются с core, fast, rot, sheet). Картинки всех функций: `prev/kit_hyd_1…10.png`, проверка: `test_hyd.py`.
Размеры берутся из таблиц, обычно хватает Ø трубки или М: трубка→гайка `MTUB` 6→М12, 8→М14, 10→М16, 12→М18, 15→М22; ключи `SNUT` (гайки), `SHEX` (корпуса). Шаг: М12 и крупнее 1,5, мельче 1,0.

## Главное — рамка стыка
Начало — в плоскости торца штуцера, **+Z из штуцера В трубку**. У штуцеров, клапанов, баков они в `info['ports']`, у трубок, шлангов, тросов — в `info['ends']`. Гайка, ниппель, муфта построены сразу в этой рамке.
Ввёртные детали — как болты в fast: z=0 опорная плоскость, +Z наружу, резьба вниз. Рамки едут вместе с деталью при `.tf()`/`.mirror()`; если деталь поставлена через `F.add(…,T)`, берите `port_of(деталь,i,T)`.
```python
T1=Tr(0,0,0); T2=Tr(320,90,60)@Ry(-90); f=fitting(16); e=elbow(16)      # T1,T2 — рамки бобышек корпусов
F.add(1,f,T1); F.add(2,e,T2)
P=route(port_of(f,0,T1),None,port_of(e,0,T2),None,r=30)                       # трасса прямо из портов
t=F.add(3,tube_line(P,10))                                              # трубка с гайками и ниппелями — одна деталь
```
Стык с соседним рисунком: объявить `F.port('подвод',port_of(f,0,T1))`, взять у соседа `port(43,'подвод',F.base)[0]` (это функция registry) — рамка сразу годится в `route`.
Гайки и ниппели отдельными строками каталога (вынос — вдоль трубки):
```python
t=F.add(3,tube_line(P,10,ends=None)); J=joint('nut',10); E=t.info['ends']; ex=lambda s:[T[:3,2]*s for T in E]
F.add(4,J['nut'],E,ex=ex(30)); F.add(5,J['nipple'],E,ex=ex(12))         # ставятся на оба конца сразу
```
## Трассы (возвращают Route — углы уже скруглены)
- `route(p0,dir0,p1,dir1,via=(),r=40,lead=25)` — оба dir смотрят ОТ штуцера наружу; вместо точки можно рамку и dir=None. `lead` — прямой участок у концов: трубке хватает 15–20, шлангу с наконечником нужно 30 (Ø12) … 37 (Ø18) … 50 (Ø28), концу 'pipe' — в 1,5 раза больше. Тесно → предупреждение в stderr: раздвиньте via или уменьшите r.
- `flex(p0,dir0,p1,dir1,L=None,sag=0)` — свободно висящий шланг: длина L, провис sag по −Z. `coil_path(p0,p1,D=80,turns=1)` — петля-компенсатор. `fillet(точки,r)` — просто скруглить ломаную.
- `at_path(P,s)` / `at_path(P,frac=.5)` — рамка на трассе (Z вдоль), `path_len(P)`, `end_frames(P)`, `clip_on(хомут,P,s,up)` — матрица установки хомута на трубку; отрицательное s — от конца.
```python
H=flex((0,0,0),(0,0,1),(240,40,30),(0,0,1),L=480); C=coil_path((0,0,0),(400,0,0),D=70,turns=2)
```
## Трубки и стыки
- `tube_line(path,D=10,d=None,r=None,ends='nut')` — концы: 'nut' накидная гайка+ниппель, 'male' упорная гайка+муфта (в гнездо 'female'), 'flare' упорная+развальцовка (тормоза), 'banjo' ушко на болт (axis=ось болта), 'flange' на 2 болта, 'bead' зиг под шланг, None. Пара — разные: `ends=('nut',('male',{'M':14}))`. info: ends, path, L, eyes.
- `union_nut(M,P,S,D)`, `nipple(D,M)`, `tube_nut(M,D=)`, `ferrule(D,kind='olive'|'cut')`, `flare(D)`, `joint(kind,D,M)` → словарь этих деталей; `pipe_flange(D,B)` — фланец, z=0 привалочная плоскость, `info['at']` под болты.
```python
b=tube_line([(0,0,0),(0,0,80),(150,0,80)],6,r=18,ends=('flare',None)); u=tube_line(P,15,ends=('flange','bead'),bolt=8)
```
## Штуцеры (zinc; для латуни mat='brass')
- `fitting(M1,M2,barb=,taper=)` — прямой ввёртной; barb=Ø — ёлочка под шланг, taper=True — коническая резьба. `adapter(M1,M2)` — футорка (сверху внутренняя M2). `coupling(M)` — муфта z=0..L. `bulkhead(M,t=3,nut=True)` — проходник через панель толщиной t (z=0 её поверхность; контргайка — `fast.nut(M,1.5)` на `info['nut']`).
- `elbow(M1,M2,a=90,kind='block'|'bent',into=True)` — ввёрнут вниз, отвод к +X; поворот — `T@Rz(угол)`. `tee(M,into=М3)` — проход ±X, третий конец вниз в корпус; без into начало в центре, третий к +Z. `cross(M)`. kind='female' — внутренние резьбы, 'barb' — ёлочки. `multi([dict(dir=(1,0,0),M=16,kind='nose'),…])` — любой кубик.
- `plug(M,kind='hex'|'hexin'|'square'|'cap',taper=,magnet=)` — пробка; 'cap' — глухая гайка в рамке стыка.
```python
g=[fitting(22,16),adapter(22,14),elbow(16,a=45),tee(16,into=16),tee(12,kind='barb'),cross(14),bulkhead(16,t=2),plug(24,kind='hexin',magnet=True)]
```
## Поворотный угольник
`banjo_set(M=14,D=10,a=0,kind='tube'|'thread'|'barb')` → {'eye','bolt','washer'}: (деталь,[рамки]); z=0 — поверхность корпуса, отвод под углом a от +X; 'port' — рамка стыка. Поштучно: `banjo`, `banjo_bolt`, `seal_washer(di,do,t,mat='copper')`.
```python
R=banjo_set(14,10,a=30); [F.add(k,R[n][0],[T1@x for x in R[n][1]],ex=(0,0,s)) for k,n,s in((6,'eye',30),(7,'bolt',70),(8,'washer',15))]
q=tube_line(route(T1@R['port'],None,port_of(e,0,T2),None,r=25,lead=18),10,ends=(None,'nut'))
```
## Шланги
- `hose(path,D=18,d=None,ends='nut'|'male'|'banjo'|'pipe'|None,braid=None|'textile'|'steel')` — обжимные наконечники; 'male' ввёрнут (z<0). `None` — срез под хомут.
- `rad_hose(path,D1,D2=None,t=5)` — литой патрубок; D1, D2 — ВНУТРЕННИЕ Ø = Ø труб. Хомуты отдельно: `clamp_worm(info['Dc1'])` на `info['clamps'][0]` (или clamps=True).
- `bellows_hose(path,D,d)` — гофра; `spiral_guard(трубка|трасса,D,kind='strip'|'wire',s0=,s1=)` — спиральная защита поверх.
```python
h=hose(route((0,0,0),(0,0,1),(170,60,0),(0,0,1),r=50,lead=45),18,braid='textile'); w=spiral_guard(h,18,s0=60,s1=60)
r=rad_hose([(0,0,0),(120,0,0),(120,0,110)],44,38); k=[clamp_worm(r.info['Dc1']).tf(r.info['clamps'][0]),clamp_worm(r.info['Dc2']).tf(r.info['clamps'][1])]
z=bellows_hose([(0,0,0),(200,0,0)],60)
```
## Крепление трубок
- `p_clip(D,w,t,M,liner=0)` — петля; начало — отверстие, z=0 опора, трубка вдоль X при y<0. `clip_multi([D…],holes='ends'|'mid'|'one')` — скоба на ряд трубок; kind='hat' — П-образная поверх двух `tube_block([D…])`. Болты: `F.bolt_up([T@x for x in info['at']],grip=info['grip'],…)`.
- `grommet(D_отв,d,t)` — в лист −t..0; `sleeve(D,d,L,slit=)`; `cable_tie(D)`.
```python
c=p_clip(10); Tc=clip_on(c,t,s=60,up=(0,0,1)); F.add(9,c,Tc); F.bolt_up(Tc@c.info['at'],grip=c.info['grip'],top=[(10,fast.washer(6)),(11,fast.bolt(6,16))])
m=clip_multi([10,10,14]); s=tube_block([10,12]); g2=grommet(22,14,1.5); v=sleeve(16,10,25).tf(clip_on(sleeve(16,10),t,frac=.5)); y=cable_tie(10).tf(clip_on(cable_tie(10),t,s=-70))
```
## Баллоны, баки, крышки
- `air_tank(D,L,ports=[(место,r|z,угол,М)…])` — ось Z, z=0..L; место 'top'/'bot' (на радиусе r) или 'side' (на высоте z). `tank_strap(D,h=)` — лента: ось баллона Z, шпильки к −Y; `tank_cradle(D)` — ложемент: z=0 опора, ось баллона вдоль X на высоте `info['H']`.
- `tank_box(X,Y,Z,ribs=,straps=,ports=[(грань,u,v,что)])` — низ z=0; грань top/bot/front(+X)/back/left(+Y)/right; что: М бобышки | {'D':54,'n':5,'d':5} фланец датчика | {'neck':60,'h':40}. Полый, `info['V']` — литры.
- `filler_neck(D,h,a=,kind='bayonet'|'rad'|'thread'|'plain')` + `filler_cap(D,'fuel'|'rad'|'plastic'|'screw',chain_=120)` на её порт; `chain(точки,d,kind='link'|'ball',sag=)`.
```python
A=air_tank(246,600,ports=[('top',0,0,22),('bot',60,90,14),('side',300,180,22)]); a1=[fitting(22,16).tf(port_of(A,0)),drain_valve(14).tf(port_of(A,1))]
B=tank_box(900,450,300,ribs=[-380,0,380],straps=[-200,200],ports=[('top',-60,80,{'D':54,'n':5,'d':5}),('top',300,120,{'neck':60}),('bot',0,0,22)])
n=filler_neck(60,45); cp=filler_cap(60,'fuel',chain_=120).tf(port_of(n)); K=[tank_cradle(246),tank_strap(246,pad=2),chain([(0,0,0),(90,0,-20)],2,sag=12)]
```
## Арматура (ввёртная: z=0 опора, резьба вниз)
- `drain_cock(M,taper=,kind='lever'|'wing',a=)` — ось пробки Y; `hand_valve(M,barb,kind='wheel'|'tee')` — отвод к +X; `drain_valve(M)` — слив конденсата с кольцом; `test_valve(M,cap=)` — контрольный вывод; `check_valve(M1,M2,into=)` — стрелка к +Z.
- `sensor(M,kind='screw'|'blade'|'plug'|'wire'|'drum',n=,bulb=(Ø,длина))` — `info['pins']` для проводов; `manometer(D,inlets=1|2,value=)` — z=0 щиток, +Z к глазу, штуцеры сзади (электрические указатели — `elec.gauge`).
```python
V=[drain_cock(14),hand_valve(20,18),drain_valve(22),test_valve(16),check_valve(16,into=False),sensor(14),sensor(16,taper=True,bulb=(9,30)),sensor(14,kind='drum'),manometer(60),manometer(80,inlets=2,value=(.7,.6))]
```
## Тросы и тяги
- `cable(path,D,dw,bare=35,ends=(…),stops='cap'|'screw'|None)` — трос в оболочке между опорными точками наконечников: 'eye','barrel','ball','thread','fork','hook'; `wire_rope(path,D,loops=(True,True))`.
- `rod_end('fork'|'eye'|'joint'|'ball',d,M,male=)` — начало на оси пальца, палец вдоль X, тяга к +Z; `tie_rod([p0,p1],D,ends=,d=,axis=)` — готовая тяга от пальца до пальца, axis — направление пальцев.
```python
c1=cable(route((0,0,0),(1,0,0),(400,150,50),(-1,0,0),r=90,lead=60),7,2,ends=(('eye',{'d':8}),('fork',{'d':6})),stops=('cap','screw'),bare=(40,60))
t1=tie_rod([(0,0,0),(280,0,0)],14,ends=('fork','ball'),d=10,axis=(0,0,1)); r1=[rod_end('eye',12),rod_end('ball',18,M=30,male=45),wire_rope([(0,0,0),(300,0,0)],6,loops=(True,True))]
```
## На что смотреть
- Предупреждения `hyd: ВНИМАНИЕ` в stderr — геометрия построена, но трасса тесна или наконечник не помещается на прямой.
- Повторяющиеся детали создавайте один раз и ставьте списком рамок — одна сетка на все экземпляры. Материал готовой детали меняет `.remat('brass')`, а не `F.add(mat=)`.
- Резьбы сопрягаются без «пересечений» в check.py (есть прокси); резьба М под М обязательна — М16 в бобышку М22 провалится, ставьте `adapter(22,16)`.

## Имена частей (разборка)
Детали из нескольких физических вещей приходят уже с именами частей, отдельно оформлять через `asm` не нужно; `bodies[0]` — всегда основное тело, остальных может быть сколько угодно — не берите их по номеру (`union([b for b,_ in p.bodies])`, если нужно всё).
`tube_line` Трубка, Гайка накидная, Ниппель, Гайка упорная, Муфта конусная, Ушко, Фланец · `hose` Рукав, Оплётка, Муфта обжимная, Гайка накидная, Ниппель, Штуцер, Ушко, Наконечник · `rad_hose(clamps)` Патрубок, Хомут › Лента… · `p_clip(liner)` Скоба, Прокладка · `bulkhead(nut)` Штуцер, Контргайка · `banjo_set['part']` Ушко, Болт-штуцер, Шайба уплотнительная · `plug(magnet)` Пробка, Магнит.
`air_tank` Обечайка, Днище, Бобышка, Табличка · `tank_strap` Лента, Шпилька, Гайка, Прокладка · `tank_cradle` Основание, Ребро, Ложе, Прокладка · `tank_box` Половина нижняя/верхняя, Бобышка, Горловина, Фланец датчика, Табличка · `chain` Звено · `filler_cap` Крышка, Ручка, Байонет, Прокладка, Клапан, Пружина, Прокладка клапана, Заклёпка, Цепочка.
`drain_cock` Корпус, Пробка, Рукоятка, Шайба, Гайка · `hand_valve` Корпус, Гайка сальника, Шпиндель, Маховик, Винт маховика / Вороток · `drain_valve` Корпус, Шток, Кольцо · `test_valve` Корпус, Золотник, Колпачок · `check_valve` Корпус, Крышка · `sensor` Корпус, Крышка, Изолятор, Клемма, Шайба, Гайка, Контакт, Колодка, Уплотнитель, Провод · `manometer` Корпус, Штуцер, Шпилька, Шкала, Стрелка, Ось стрелки, Стекло, Ободок.
`cable` Оболочка, Трос, Наконечник, Гайка, Колпачок оболочки, Втулка регулировочная · `wire_rope` Трос, Втулка обжимная · `rod_end` Проушина, Втулка, Вкладыш сферический, Корпус шарнира, Палец шаровой, Чехол · `tie_rod` Тяга, Контргайка, Наконечник › …
Свой узел на сборщике `_Mk`: `m.sub('Гайка',(0,0,20))` — следующие `put` идут в отдельную часть, `m.sub()` — снова в основное тело; `m.also(тело,'mat',0,'Имя',вынос)` — часть из другого материала; `m.done(mat,name='Корпус',…)`.
