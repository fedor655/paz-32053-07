# rot.py — детали вращения и передачи
`from rot import *` — после `from registry import *`. Картинки всех функций: `prev/kit_rot_1…7.png`, проверка: `test_rot.py`. Полное описание параметров — `help(функция)`.

**Соглашения.** Ось — Z, нижний торец z=0, тело вверх; исключения указаны ниже. Все функции возвращают `Part`, отмеченные * — Manifold/CrossSection (заготовка или вырез). Зуб, шлиц, шпоночный паз, лопасть и крепёжное отверстие №0 — на +X. `hand`/`helix`: плюс — правый, минус — левый.
Общие параметры: `bore=Ø` отверстие; `key=True|(b,t2)` шпоночный паз по ГОСТ; `spline=(z,d,D,b)` прямобочные | `(D,m[,z])` эвольвентные | `'10x46x54x9'`; `hub=(D,L[,z0])` ступица; `top=[…]`, `bot=[…]` — вал заодно с деталью (ступени как в `shaft`).
Дополнить деталь: `cut(p,тела…)` — вычесть, `fuse(p,тела…)` — приварить. Невозможные размеры дают `ValueError` с объяснением.

**Имена частей** (`core.asm`; первое тело — основное, его вынос 0; `cut`/`fuse`/`tf` имена сохраняют). Подшипники: Наружное/Внутреннее кольцо, Шарик|Ролик|Игла, Половина сепаратора + Заклёпка сепаратора (или Сепаратор), Защитная шайба, Уплотнение, Стакан, Тугое/Свободное кольцо, Кожух. `oil_seal`: Манжета, Обойма, Браслетная пружина. `synchronizer`: Каретка, Конусное кольцо, Блокирующий/Фиксирующий палец. `piston_ring('oil')`: Кольцо, Пружинный расширитель.
`fan('steel')`: Крестовина, Лопасть, Заклёпка; пластмассовый — одна отливка «Крыльчатка». `blower`: Лопаточный барабан, Диск, Ступица (из пластмассы — «Колесо»). `pulley(kind='sheet')`: Обод, Диск, Ступица. `knob_turn`: Ручка, Втулка, Шпилька. `handwheel`: Маховичок, Рукоятка. Новое основное тело `Part([(тело,'steel')]+brg.bodies[1:])` имя теряет — берите `SM('steel',m.sub,m.ex,m.gid)` из прежнего или `cut`.

## Подшипники
- `brg('60206')` — по обозначению; понимает `'6-180206К1С9'`, `'7510А'`, `'6205-2RS'`, `'6-ИК8-45×55×16'`. Размеры: `brg_dims(код)` → (тип,d,D,B,…). Размеры из `BRG_APPROX` приблизительные (`info['approx']`) — сверьте с посадочными местами. Нет обозначения — добавьте: `BRG['код']=('ball'|'roller'|'taper'|'needle'|'thrust',d,D,B[,{опции}])`.
- `only='in'` (внутреннее кольцо с телами качения) и `'out'` — когда кольца стоят в разных строках или разносятся; ставятся в одну и ту же рамку.
- `ball_bearing(d,D,B,shield=None|'metal'|'rubber',sides=2,groove=,angular=,ext=,rows=)` — односторонняя шайба и канавка — у z=B. `roller_bearing(d,D,B,kind='NU'|'N'|'NJ'|'NF'|'NUP')`.
- `taper_bearing(d,D,T,B,C,alpha)` — z=0 широкий торец внутреннего кольца, z=T упорный торец наружного; пара «О» или «Х» — второй развернуть `Rx(180)`.
- `needle_bearing(d,D,B,kind='ring'|'cup'|'cage'|'full')` — 'cup' — стакан крестовины, дно z=0. `thrust_bearing(d,D,H,roller=,cover=)`, `release_bearing(d,D,B)` — выжимной, `joint_bearing(d,D,B,C)` — ШС.
```python
a=brg('180206'); b=brg('7510А',only='in'); c=ball_bearing(17,40,12,shield='metal',sides=1); d=roller_bearing(45,120,29,'NUP'); e=taper_bearing(45,100,32,29.5,20.5,25)
g=[needle_bearing(24,32,18,'cup'),thrust_bearing(40,68,19),release_bearing(55,90,22),joint_bearing(30,55,32,22)]; print(brg_dims('50308')[:4])
```
## Валы, шпонки, шлицы
`shaft([(Ø,L[,{опции}]),…],bore=,tap0=(M,P,глуб),tap1=,centers=True)` — ступени снизу вверх; `(Ø0,Ø1)` — конус; Ø=None — взять по шестерне/шлицам. Фаски и галтели сами. Опции ступени:
`thread=P|True`, `spline=…`, `gear=(m,z[,β])`, `dog=z` (венец муфты), `key=True|(b,l[,отступ])`, `wood=(b,D)`, `clip=отступ|True` (под `circlip_ext`), `groove=(отступ,шир,глуб)`, `holes=(Ø,отступ[,угол,глуб])`, `flats=(S[,отступ,длина])`, `hex=S`, `sq=S`, `knurl=True|'cross'`, `sec=сечение`, `c=`, `r=`. Отрицательный отступ — от верхнего конца ступени.
- `cam2(D0,подъём)`* — кулачок для `sec`. `knurl(D,L,kind='straight'|'cross')` — накатка. `key_dims(d)` → (b,h,t1 вала,t2 втулки) по таблице `KEY`, `key_cut(d,L,z)`* — паз во втулке. Шпонка — `fast.key(b,h,l)`.
- `spline_hub(шлицы,D,L,flange=(D,t))` — втулка; `spline_cut(шлицы,L,z)`* — вырез в своей детали; `spline_rod(шлицы,L)`*, `spline2(шлицы)`* — стержень и сечение.
```python
v=shaft([(30,40,dict(spline='10x26x32x4')),(35,22,dict(clip=-6)),(45,30,dict(key=True)),(60,8),(None,34,dict(gear=(4,13,22))),(24,30,dict(thread=2))],bore=8)
b,h,t1,t2=key_dims(45); T=Tr(0,0,62)@frame((45/2-t1,0,15),(1,0,0),(0,0,1)); k=fast.key(b,h,24)      # шпонка в паз ступени Ø45: ставить в T
r=shaft([(50,20)]+[q for i in range(4) for q in((52,14,dict(sec=cam2(36,8),ang=90*i)),(32,20))]); s=spline_hub((50,2),70,40,flange=(110,10)); n=knurl(30,12,'cross',bore=8)
u=cut(Part(cyl(60,24),'steel',h=24),spline_cut((6,23,28,6),24)); w=cut(Part(tube(44,24,30),'steel',h=30),key_cut(24)); x=[spline_rod((50,2),40),spline2((50,2))]
```
## Шестерни
- `gear(m,z,b,bore,helix=0,hub=,web=t,holes=n|(n,Ø),key=,spline=,top=,bot=,x=,lead=)` — m нормальный модуль. Венец муфты и конус синхронизатора — ступени `top`. `lead=4` — венец маховика.
- `ring_gear(m,z,b,D)` — внутреннее зацепление; `sector_gear(m,z,n,b,…)` — сектор из n зубьев (z — полное число), середина на +X; `gear2(m,z)`* — плоский контур.
- `rack(m,n,b,h,L,x0,round_=)` — рейка вдоль +X, делительная прямая z=0, зубья вверх; `rack_cut(m,n,b)`* — впадины для гайки-рейки.
- **`mate(g1,g2,a,phase=0,z=0)`** → матрица g2, сцепленной с g1 в начале координат (g1 повёрнута на phase): a — азимут. Работает для наружной, внутренней, конической (оси под 90°), червячной пары; для рейки a — координата x колеса. Если g1 стоит в рамке T, то `T@Rz(phase)` и `T@mate(...)`.
```python
g=gear(4,35,28,bore=50,helix=24,web=10,holes=6,key=True); q=gear(4,17,30,helix=-24,bot=[(50,12),(35,30)],top=[(35,60)]); T=mate(g,q,a=40,z=-1)      # углы наклона противоположные
p=gear(3.5,30,20,bore=52,helix=25,top=[(90,8,dict(dog=36)),((76,72),14)]); o=ring_gear(3,60,20,220); i=gear(3,18,20,bore=15); Ti=mate(o,i,33); y=fuse(Part(ext(gear2(2,24),6),h=6),cyl(20,16))
r=rack(4,7,30,h=20); s=sector_gear(4,16,4,26,hub=(34,40,-7),bot=[(34,40)],top=[(34,50,dict(spline=(34,1.5)))]); Ts=mate(r,s,r.info['L']/2,z=13); n=cut(Part(box(80,60,50,(40,0,-46),a='ccl')),rack_cut(5,4,60))
```
## Конические
- `bevel_gear(m,z,z2,b,bore=,hub=,spline=,sphere=True)` — прямозубая (z2 — число зубьев парной), зубья вверх; `info['apex']` — высота вершины конуса. `diff_frames(полуосевая,сателлит,n)` → ([нижняя,верхняя],[сателлиты…]).
- `spiral_bevel(m,z,z2,b,beta=35,hand=…)` — одна спиральная. `final_drive(z1,z2,D2,b,offset=E)` → (ведущая, ведомая, T ведущей): ось ведущей вдоль +X (`side=-1` — к −X), хвостовик наружу ступенями `bot`, E — гипоидное смещение по Y.
```python
sd=bevel_gear(5.5,22,11,24,spline=(54,2.5),hub=(76,28)); st=bevel_gear(5.5,11,22,24,bore=28,sphere=True); A,W=diff_frames(sd,st,4); d=sum([st.tf(w) for w in W],sd.tf(A[0])+sd.tf(A[1]))
p,g,T=final_drive(7,40,380,58,offset=32,bore=240,back=22,holes=(12,14,270,18),bot=[(65,38),(60,50),(50,40,dict(spline=(50,2))),(36,30,dict(thread=2))]); m=spiral_bevel(6,38,9,40,bore=130)
```
## Червяк, винты, храповики, синхронизаторы
- `worm(m,заходов,D,L,hand=)` — колесо к нему `gear(w.info['mn'],z,b,helix=w.info['helix'])`. `screw_rod(d,P,L,starts,kind='trap'|'sq'|'round')` — ходовой винт ('round' — под шарики).
- `sprocket(шаг,z,Øролика,b)`, `ratchet(D,z,b,h=,sq=)`, `jaws(D,d,L,n,h)` — кулачки вверх, парная — `Tr(0,0,2*L+h)@Rx(180)@Rz(180/n)`.
- `dog_ring(D,z,b,cone=(D,h))` — венец муфты; `sync_ring(D,z)` — латунное блокирующее кольцо, зубья у z=0; `sync_sleeve(D,b,(D,m))` — каретка с канавкой под вилку; `synchronizer(D,L,шлицы)` — весь узел с пальцами (тип ЗИЛ-130).
```python
w=worm(2,4,24,34,bore=9); k=gear(w.info['mn'],16,14,helix=w.info['helix'],bot=[(10,40)]); T=mate(w,k,a=90,z=17); v=screw_rod(32,10,90,kind='round')
c=[sprocket(12.7,18,8.5,5,bore=20,hub=(34,16)),ratchet(70,14,10,sq=16),jaws(70,34,10,3,9,bore=20,key=True),dog_ring(90,30,9,bore=56,cone=(74,16)),sync_ring(92,42),sync_sleeve(110,30,(74,2)),synchronizer(150,64,(10,46,54,9))]
```
## Шкивы и ремни
- `pulley(D,ручьёв,sec,bore,hub=,web=,holes=,spokes=,bolts=(n,Ø,Dц),kind='cast'|'sheet',dish=)` — D наружный, обод z=0…`info['W']`, середины ручьёв `info['gz']`. `sheave(D,W,bore,rope=Ø)` — ролик, блок под трос.
- `vbelt([(x,y,D[,сторона]),…],sec,z)` — ремень в плоскости XY по порядку против часовой; D — те же, что у шкивов; сторона −1 — ролик снаружи. sec — ключ таблицы `BELT` ('8.5x8','11x10','14x13','A','B'…), (шир,выс,расч.шир) или строка каталога `'1-11×10-1250'`; `info['L']` — расчётная длина.
- `belt_fit(шкивы,L,i,dir)` — сдвинуть шкив i вдоль dir, чтобы сошлась длина (число или та же строка). `belt_path(шкивы)` → точки, нормали, длина по наружному Ø. Плоскость привода → поперёк машины: `frame((x0,0,0),(1,0,0),(0,1,0))`.
```python
S=belt_fit([(0,0,180),(330,-30,130),(150,260,120)],'1-11×10-1250',2,(0,1)); P=[pulley(D,2,'11x10',bore=25,hub=(46,44),key=True) for x,y,D in S]; gz=P[0].info['gz']
B=[vbelt(S,'11x10',z) for z in gz]; Tp=[Tr(x,y,0) for x,y,D in S]; print(B[0].info['L'],belt_path(S)[2]); q=[pulley(140,1,bore=40,kind='sheet',dish=8,bolts=(3,9,62)),sheave(40,10,8,rope=4)]
```
## Уплотнения и чехлы
- `oil_seal(d,D,b,dust=,case='rubber'|'metal')` или `oil_seal('1,2-45×65-3')` — z=0 закрытый торец наружу, пружина и кромка к маслу (z=b). `garter_spring('25-0,3×1,8')` — браслетная пружина.
- `oring(d,cs)` или `oring('042-045-19-2-3')` — z=0 нижняя точка. `felt_ring(d,D,b)`, `cup_seal(d,D,h)` — манжета-П (d=0 — чашка поршня), раскрыта вверх.
- `boot(d1,L,d2,n,D=,c1=,c2=)` — гофр: внутренние Ø поясков d1 снизу и d2 сверху; n=0 — купол шарового пальца; `profile=[(r,z),…]` — своя форма.
```python
u=[oil_seal(45,65,10,dust=True),oil_seal('2.2-24×46-1'),garter_spring('25-0,3×1,8'),oring('042-045-19-2-3'),oring(12,3),felt_ring(50,64,8),cup_seal(30,60,12),cup_seal(0,22,8),boot(60,110,30,5),boot(44,34,18,0)]
```
## Пружины и кольца
- `spring(D,d,L,n,ends='ground'|'closed'|'plain',D2=)` — сжатия: D наружный, L — высота **в сборе**, n — рабочих витков (None — подберётся). `spring_ext(D,d,L,n,hook='loop'|'half'|'long'|'none')` — растяжения: z=0 и z=L — где лежат пальцы.
- `spring_tor(D,d,n,a,l1,l2,ends='tan'|'rad'|'ax')` — кручения. `belleville(D,d,t,h)`, `wave_washer(D,d,t,h)`, `diaphragm_spring(D,d,t,h,n)` — z=0 наружная кромка.
- `piston_ring(D,b,kind='comp'|'chrome'|'trap'|'scraper'|'oil',a=)` — a — угол замка; `snap_ring(d,D,t)` — плоское разрезное, `wire_ring(D,d,gap)` — проволочное.
```python
s=[spring(32,4,70),spring(60,5,80,D2=36,hand=-1),spring_ext(16,2,70),spring_tor(24,2.5,5,90,40,30,ends=('tan','ax')),belleville(50,20,3,5),wave_washer(40,28,.8,4),diaphragm_spring(300,80,4,28)]
r=[piston_ring(110,3,kind='chrome',a=120),piston_ring(110,6,kind='oil'),snap_ring(80,90,2.5),wire_ring(40,2,gap=6)]
```
## Крыльчатки, ручки, маховички
- `fan(D,n,b=глубина,w=(корень,край),bore=,bolts=,kind='steel'|'plastic',ring=)` — z=0 плоскость крепления, лопасти по обе стороны (`info['zmin'],['zmax']`). `impeller(D,n,b,bore,cover=,sweep=)` — насоса, диск z=0. `blower(D,L,n,bore,double=)` — барабан отопителя.
- `knob_turn(D,h,kind='flute'|'knurl'|'cross'|'star'|'wing'|'round'|'ball'|'cone',bore=|insert=(Dвтулки,глуб,M)|stud=(M,L),mark=,skirt=)` — шпилька вниз. `handwheel(D,Øобода,спиц,bore=,dish=,handle=,waves=,sq=)`. Руль — в sdf.py.
```python
f=[fan(480,6,b=62,bore=40,bolts=(6,9,90)),fan(420,8,kind='plastic',bore=16,ring=True),impeller(110,6,b=16,bore=17),blower(150,70,32,bore=8,cone=18)]
h=[knob_turn(40,20,mark=True,bore=6),knob_turn(60,26,'star',insert=(16,14,8)),knob_turn(26,14,'cross',stud=(6,18),mat='steel'),handwheel(160,spokes=5,bore=14,key=True,handle=(18,50))]
```
## Полезно знать
- Одинаковые детали создавайте один раз и ставьте списком рамок. Тяжёлые: подшипник 3–4 тыс. треугольников, синхронизатор 8 тыс., зубчатый ремень 5 тыс.; у всех есть лёгкие `low` и `proxy`.
- `proxy` шестерён и шлицев — по делительному Ø, поэтому правильно сцепленные детали не дают пересечений в check.py; если дают — ошибка в межосевом или фазе, берите `mate`.
- Косозубая пара: углы противоположны (внутреннее зацепление — одинаковы). Сжатая пружина короче n·d не строится — уменьшите n.
