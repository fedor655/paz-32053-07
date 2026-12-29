# elec.py — электрооборудование и мелкая арматура салона
`from registry import *` → `from elec import *`. Все функции возвращают `Part` (мм, градусы). Картинки всех функций: `prev/kit_elec_1…11.png`. Проверка: `python test_elec.py [листы] [--nopic]`.
В `hyd.py` есть свой `gauge` (манометр со штуцером): если подключены оба модуля, пишите `elec.gauge` / `hyd.gauge`. Втулки, стяжки, хомуты и скобы — в `hyd.py`.

## Соглашения
- **Щиток/стена** (выключатели, лампы, приборы, фонари, динамик, розетка): плоскость крепления z=0, лицо +Z, верх +Y, «потроха» в −Z. Поставить на вертикальную панель лицом вперёд (+X): `T=frame(точка,(1,0,0),(0,1,0))` — Z детали по первому вектору, X детали по второму (верх +Y детали = Z×X → +Z машины).
- **Датчики**: z=0 — торец бобышки, резьба вниз. **Наконечники**: ось отверстия Z в (0,0), низ z=0, провод уходит по +X. **Колодка**: провода снизу (z=0), стыковка вверх, длинная сторона X, защёлка +Y.
- `p.info` — рамки 4×4 в исходных осях детали (после `p.tf(T)` не меняются, мировая = `T@p.info['plug']`): `at` — список рамок крепежа (Z наружу; годится в `F.bolt_up`), `mount` — отверстие подвески, `plug` — плоскость выводов (Z навстречу разъёму, Y вверх), `bulb` — куда ставить лампу, `plus/minus/out` — силовые выводы, `cut` — размер выреза в панели, `h` — толщина в пакете крепежа.
- `seat(p,'mount',T)` — матрица, ставящая рамку детали в `T`; `plugged(a,b,T)` — матрица детали `b`, воткнутой в `a` (стоящую в `T`): `F.add(8,c,at=plugged(r,c,T))`.
- Цвет: `'red'|'красный'|'black'|'white'|'grey'|'blue'|'yellow'|'green'|'orange'|'clear'` или ключ MATS (`clr(c,'lens'|'wire'|'plastic'|'paint')`).
- **Имена частей** (приходят готовыми, видны в `--sub 1`; вложенные — «Лампа › Нить»). Наконечник: Наконечник, Жила, Трубка изолирующая|Чехол; `bat_term`: Клемма, Болт стяжной, Гайка. Разъём: Колодка, Контакт, Кольцо уплотнительное. Жгут: Обмотка (изолента) | Трубка|Гофротрубка + Бандаж, Провод, Колодка, Контакт. Реле: Основание, Кожух, Катушка, Магнитопровод с якорем, Вывод, Скоба, Винт. Предохранитель: Корпус, Вставка. Выключатели: Корпус, Клавиша|Кнопка|Ручка, Светофильтр, Ободок, Гайка, Вывод. Прибор: Корпус, Шкала, Стрелка, Стекло, Кольцо распорное, Ободок, Скоба, Шпилька, Гайка, Патрон лампы. Лампа: Цоколь, Изолятор, Контакт, Ножка с выводами, Нить, Колба. Фонарь: Корпус, Отражатель, Патрон, Лампа, Прокладка, Рассеиватель, Винт. Мотор: Корпус, Крышка передняя/задняя, Якорь, Коллектор, Вал, Магнит, Щётка, Втулка. АКБ: Бак, Крышка, Пробка, Вывод «плюс»/«минус», Ручка, Наклейка.
- Добавляя к библиотечной детали свои тела (`p.bodies+[…]`), давайте им имена: `asm(('Реле',p),('Зажим',тело,'zinc',(0,0,20)))`; прокладывая отверстие, сохраняйте материал: `[(diff(b,c),m) for b,m in p.bodies]` — m несёт имя. Механизма за шкалой в `gauge` нет, батарея внутри сплошная.
- Внутри модуля: `b=_B('Корпус')`; `b('mat',тело)` — основная часть, `b.p('Крышка',ex[,w])('mat',…)` — отдельная, `b.e(…)('mat',[тела])` — каждое тело отдельно, `b.put(деталь,T,'Лампа',ex)` — вложить; налезающие друг на друга части разводятся сами (место уступает меньший w, при равных — крупная).

## Надписи и пиктограммы
- `label3(s,h=5,t=.4,T=None)` — рельефная строка (Manifold), лицо +Z рамки T; `label2(s,h,align='c',bold=True)` — эскиз CrossSection (кириллица, `\n`, ² ⁻¹ × °); `label_fit(s,w,h)` — вписать в w×h. `Part([(тело,'zinc'),(label3('ПАЗ',12,.6,T),'dial')])`
- `icon2(имя,size=12)` — эскиз пиктограммы (список `ICONS`: light lamp bulb dome beam_high beam_low fog_rear fog_front position turn left right up down hazard fan heater defrost wiper washer door bus pump drop dryer battery oil temp fuel filter brake park abs stop glow horn engine mass plus minus power bell; `'brake:1'` — цифра в тормозном круге; иное слово печатается текстом). `relief(эскиз,T,t=.3)` — эскиз → рельеф.
- `scale2(R,шкала,arc=(225,-45),minor=4)` → `(эскиз, угол(значение))`; шкала `(от,до,шаг)` или список подписей.

## Провода и жгуты
Точки — осевая линия; **крайняя точка = самый кончик** (ось отверстия наконечника, плоскость стыка разъёма). `r` — радиус сглаживания, `up` — куда смотрит верх (вектор или пара начало/конец).
- `wire(path,D=2.5,color='red',ends=(None,None))` — провод: `wire([(0,0,0),(60,0,20),(140,40,20)],2.5,'black',('ring6','spade'))`
- `power_cable(path,D=11,ends=('bat+','ring10'),color='black')` — силовой: `power_cable(P,12,('ring10:red','ring8'),'red')`
- `harness(branches,ends=None,wrap='auto',colors=WIRES)` — жгут; `branches=[(точки,D[,конец[,начало]]),…]`: первая — ствол, начало ответвления лежит на стволе; D≤3,2 — одиночный провод. `wrap`: `'tape'` изолента, `'tube'`, `'gofra'`, `'bare'` (пучок с бандажами). `info['ends']` — рамки концов.
  `harness([([(0,0,0),(400,0,0),(600,80,0)],12,'c8','fan5'),([(200,0,0),(200,-90,0)],7,'c3s'),([(300,0,0),(320,-60,0)],2.5,'ring6')])`
- **Концы**: `cN` колодка на N (`c6m` штыревая, `c13x2` в 2 ряда, `c3s` мелкие контакты, `c2:black` цвет), `relay` под реле, `h4` под лампу H4, `ring6 fork5 spade spade_m pin pin_f bat+ bat- bare cap boot`, `:red` — цветная трубка, `fan5` — веер из 5 зачищенных проводов, `4*ring6` — веер с наконечниками, либо свой `Part`.
- **Точно в прибор**: вместо строки — `(обозначение, рамка[, подвод])`, последняя точка дописывается сама: `harness([([A,B],8,('relay',T@r.info['plug'],50))])`; для `ring/fork/bat` рамка — болт (Z по болту, провод уходит по X): `power_cable([P1],12,(('bat+',T@akb.info['plus']),'ring10'))`.
- `Curve(path,r,up)` — осевая линия: `.L`, `.frame(s)` (Z по ходу), `.out(0|1)`: по ней удобно ставить скобы и стяжки.

## Наконечники и разъёмы
- `ring_term(d=6,wd=4,boot=None)`, `fork_term(d=5,wd=3)`, `spade_term('f'|'m',w=6.3,wd=3,boot='white')`, `pin_term(d=4,wd=3,gender='m')`; wd — Ø изоляции, boot — трубка. `ring_term(10,11,'red','copper')`
- `bat_term('+'|'-',wd=12,bolt=True)` — клемма АКБ на конус: `F.add(7,bat_term('+'),at=T@akb.info['plus'])`; `bolt=False` + `info['bolt'],info['grip']` — если болт отдельной строкой.
- `connector(n=6,rows=None,gender='f'|'m',color='white',blade=6.3|4.8|2.8|1.5,layout=None|'relay'|'h4'|[(x,y,поворот)],latch=True,tails=0,seal=False)`: `connector(7,2,'m','black')`; пара: `f=connector(6); m=connector(6,gender='m'); m+f.tf(plugged(m,f))`.

## Реле и предохранители
- `relay(pins=5,w=30,d=30,h=27,ear=1,label='90.3747\n12V 30A')` — выводы вниз из z=0, скоба вверх: `at=seat(r,'mount',T)`. `flasher(label='РС950К\n12В')` — реле-прерыватель.
- `fuse_link('blade'|'cyl'|'strip',amp)`; `fuse_box(n=10,kind='cyl'|'blade'|'strip',amps=None|[…],rows=1,cover=None|'on'|'only')` — z=0 основание, вставки по X: `fuse_box(2,'strip',[30,60],label='11.3722')`.

## Выключатели и лампы щитка
- `rocker_switch(icon='light',w=26,h=50,state=0|1|-1,key='red',lamp='green',pins=6)`; лежачая клавиша — `T@Rz(-90)`.
- `push_button(D=22,color='red',icon='STOP',shape='round'|'sq',mushroom=False)`, `knob_switch(D=21,icon='hazard')` вытяжная ручка, `toggle_switch(angle=18)`, `ignition_switch(D=24,key=True)`, `micro_switch(lever=True,roller=True)` (ножи −Y, толщина по Z).
- `foot_switch()` — фланец на полу z=0; `stalk_switch(Dc=42,L=150,side='l'|'r'|'lr',icon='turn',tail=0)` — ось колонки Z; `mass_switch('remote'|'manual')` — z=0 фланец, `plus/out` — силовые болты.
- `pilot_lamp(color='red',icon='oil',shape='sq'|'round')` — контрольная лампа.

## Приборы
- `gauge(D=60,scale=(0,10,2)|['0','1/2','П'],label='',needle=None,arc=(225,-45),minor=4,zones=[(0,2,'red')],icon=None,bezel='plastic_black'|'chrome')` — D — стакан (вырез `info['cut']`), needle — в единицах шкалы: `gauge(60,(0,10,2),'кгс/см²',4)`, `gauge(60,['0','1/2','П'],needle=1.2,arc=(200,-20),icon='fuel')`
- `speedometer(D=130,vmax=120,needle=0,odo='024816')`, `tachometer(D=100,vmax=30,needle=0)`, `cluster(D=140,needles=(4,4.4))` — комбинация 36.3801 (разъёмы `plug`, `plug2`, сзади штуцеры манометра). `cluster(parts=True)` → словарь в общих осях: `case` корпус, `air` манометр, `temp fuel battery oil` указатели; `info['ex']` — вынос по Z.

## Лампы и фонари
- `bulb('H4'|'А12-21-3'|'А12-21-5'|'А12-5'|'АМН12-3'|'А12-1,2'|'АС12-5')` — ось Z, z=0 донышко (H4 — плоскость фланца); `bulb_socket(kind,h=14)`.
- `lamp_round(D=105,color='red',h=34,bezel=None|'chrome',screws=2,studs=0,wires=0,kind='A12-21',flat=0)`, `lamp_rect(w=160,h=70,sections=('orange','red','clear'),depth=42,screws=2|4)` (`'red:r'` — световозвращатель), `lamp_marker(w=112,h=42,color='orange')`, `lamp_plate(w=84,h=40)` (свет −Y), `lamp_dome(w=230,h=110,kind='rect'|'round',switch=False)`.
  Лампа обычно отдельной строкой: `l=lamp_round(); F.add(1,l,at=T); F.add(2,bulb('А12-21-3'),at=T@l.info['bulb'])`; если строки нет — `bulb=True`. У `lamp_rect`/`lamp_dome` `info['bulb']` — список рамок.
- `round_headlight(D=178)` → словарь `gasket body grommet optic bulb boot rim_in adj rim_out screw` в общих осях (Z — вперёд, z=0 — панель, верх +Y); `info['ex']` — вынос по Z, `info['at']` — рамки винтов: `H=round_headlight(); F.add(5,H['optic'],at=T,ex=(H['optic'].info['ex'],0,0))` (ex — в осях рисунка, вдоль оси фары), `F.add(4,H['adj'],at=[T@t for t in H['adj'].info['at']])`. `asm=True` — одной деталью.

## Сигналы и датчики
- `horn_disc(D=100,h=44,hanger=46)` звук +Z, подвеска +Y (`mount`); `horn_trumpet(mouth=62,tone=1.0|1.12,mirror=False)` раструб −Y; `speaker(D=130,depth=52,grille=True,square=False)`; `antenna(L=900,tilt=25,whip='rod'|'helix',cable=0)` — z=0 крыша.
- `sensor_temp(M=16.7,L=30,S=19,term='screw'|'blade')`, `sensor_press('switch'|'can',term=…)`, `sensor_speed('pulse'|'abs',cable=0)` (`abs`: ось кабеля +X), `switch_plunger(M=14,plunger='ball'|'pin',term='blade'|'screw')`, `fuel_sender(H=330,arm=210,level=.35)` — фланец z=0, рычаг вниз.

## Агрегаты
- `battery(w=189,l=513,h=230,terms='end'|'side'|'side-'|'diag',label='6СТ-132',spec='12V  132 А·ч')` — дно z=0, длина X, наклейки ±Y.
- `motor(D=80,L=110,shaft=(8,24),flange=None|96|(Ø,отв,число),rear=(8,20),leads='c2'|None,label=None)` — вал вверх (+Z), `front` — рамка торца; `coil(D,L,d,wire_d=1.2)`; `solenoid_valve(d=8,L=64,port='barb'|'thread',ways=2|3)` — канал по X (рамки `a`,`b`,`c`), катушка +Z.
- `box_lid(w=120,l=160,h=60,screws=4,part='both'|'box'|'lid',metal=False,glands=[('+x',0,12)],label=None)` — w по X, l по Y, дно z=0; `glands` — (сторона, сдвиг, Ø кабеля).
- `flex_shaft(path,D=11,nut=(30,19),style='rib'|'hex')` — вал спидометра: точки — торцы гаек; `power_socket(D=44,open_=0)` — розетка с крышкой.

## Каталог → функция
| строка | функция |
|---|---|
| 77.3709, 82.3709, 581.3710 | `rocker_switch(icon)`: -02.30 washer, -01.24 dryer, -01.00 pump, -01.23 heater, -04.09 fan, -02.19 door, -01.14 defrost, -08.16 wiper, -01.07 fog_rear, -01.12/-01.13 dome, -01.29 glow, -02.00 abs, 581 light |
| П150-07.25; 249.3710; 2812.3710, кнопка сигнала | `rocker_switch('hazard')` лёжа (`T@Rz(-90)`); `knob_switch()`; `push_button()` |
| 2202.3803 | `pilot_lamp(цвет,icon)`: -19 orange fuel, -03 red door, -01/-02 red 'brake:1'/'brake:2', -22 red temp, -23 red oil, -20 orange filter, -28 blue beam_high, -07 green turn, -05 red park, -04 red 'brake:P', -53 orange abs, -31 orange glow |
| 48.3802; 3681/3691.3813; 36.3801 | `speedometer()`; `tachometer()`; `cluster()`; её вставки 33.3806, 32.3810, 35.3807, 27.3812, 21.3830 → `cluster(parts=True)['fuel'/'oil'/'temp'/'battery'/'air']` |
| 1902.3704, П105А, П110В, П53-АБ, 1302.3737, МП110 | `ignition_switch()`, `stalk_switch(side='l'/'r')`, `foot_switch()`, `mass_switch()`, `micro_switch()` |
| 90.3747, 738.3747, РС950К, 733.3747 | `relay(label=…)`, `flasher()`, зуммер — `relay(2,label='733.3747')` |
| 11.3722, ПР112, ПР117/119 | `fuse_box(2,'strip',…)`, `fuse_box(n)`, `fuse_link('cyl',amp)` |
| С302Д/С303Д; ГВ300; ПС500 | `horn_disc()`; `flex_shaft()`; `power_socket()` |
| ФП115/116/117, УП115; ПД308 | `lamp_round(105,цвет)`; `lamp_round(56,'clear',38,base='zinc_white',screws=0,kind='A12-5')` |
| 2452.3716; 43.3731, 141.3726; 15.3717; 2902/2802/2602.3714 | `lamp_rect(130,70,['red'])`; `lamp_marker(color=…)`; `lamp_plate()`; `lamp_dome()` |
| 62.3711, ФГ122, ФГ140; АКГ, А12, АС12, АМН12 | `round_headlight()`; `bulb('обозначение')` |
| ТМ100/ТМ111; ММ111/124/125, ДСФ-65; 18.3829 | `sensor_temp(term=…)`; `sensor_press()`; `sensor_press('can')` |
| ВК418/ВК409; 5402/5422.3827; ДСЭ/ABS | `switch_plunger()`; `fuel_sender()`; `sensor_speed('pulse'/'abs')` |
| ЭМ19, ЭКТ12, КЭТ; МЭ255, 52.3780, 49.3780 | `solenoid_valve()`; `motor(D,L)` |
| 6СТ-132; 540100, 540147; 45 7373 90xx | `battery()`; `bat_term()`, `ring_term()`; `connector(n)` |
