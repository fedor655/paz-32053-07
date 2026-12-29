"""blockout.py — габаритный макет автобуса (рис. 0): упрощённые объёмы всех узлов по layout.py. Только контекст для проверки компоновки, в готовую модель не входит.
 python blockout.py → out/fig00.pkl;  view.py 0 --hide 1,2 …;  view.py 17 --ghost 0"""
import json,os,sys
from layout import *
import registry
ROWS=[]; ITEMS=[]
def put(name,body,mat='paint_grey'):
    ITEMS.append((name,body if isinstance(body,Part) else Part(body,mat)))
def bx(k): c,s=BOX[k]; return box(*s,at=c,a='ccc')
# 1 кузов (прозрачный), 2 остекление, 3 пол
sk=SHELL(0.0,3.0); cut=[prism(hole(k),*(opening(k)[1:])) for k in OPEN if k not in('tank_hatch','bat_hatch','tool_hatch','lid_f','lid_r')]
arch=[ext(circ2(2*ARCH_CUT['r']),3000).transform(np.array([[1,0,0,x],[0,0,-1,0],[0,1,0,ARCH_CUT['z']]],float)).translate((0,1500,0)) for x in(0,-3600)]
put('Кузов: наружная поверхность',diff(sk,cut,arch,box(9000,3000,295,at=(-2000,0,200))).trim_by_plane((0,0,1),495),'glass')
gl=[skin(hole(k),*opening(k)[1:],off=4.0,t=5.0) for k in OPEN if k[0]=='w' or k[:2]=='rg']; put('Остекление',union(gl),'glass_tint')
FL=BODY(45.0)^box(6920,2600,12,at=(-2240,0,868),a='ccl')
well=[box(STEP['x1']-STEP['x0'],2000,400,at=(STEP['x0'],STEP['y'],700),a='lhl'),box(RSTEP['x1']-RSTEP['x0'],2000,400,at=(RSTEP['x0'],RSTEP['y0'],700),a='lhl')]
arc=[box(ARCH_F['x1']-ARCH_F['x0'],800,400,at=(ARCH_F['x0'],y,700),a='l'+q+'l') for y,q in((ARCH_F['yl'],'l'),(ARCH_F['yr'],'h'))]+[box(1120,800,400,at=(-3600,s*ARCH_R['y'],700),a='c'+('l' if s>0 else 'h')+'l') for s in(1,-1)]
eng_op=box(1600,1140,400,at=(-14,-60,700),a='lcl')
put('Пол фанерный',diff(FL,well,arc,eng_op),'plywood')
PB=lambda d,z,h: box(d['x1']-d['x0'],abs(d['y1']-d['y0']),h,at=(d['x0'],min(d['y0'],d['y1']),z),a='lll')
pod=BODY(45.0)^union(PB(PODIUM_L,PODIUM_Z-14,14),PB(PODIUM_R,PODIUM_Z-14,14)); k=KPP_COVER; put('Подиум и крышка КПП',union(pod,hull(box(260,k['y1']-k['y0'],14,at=(k['x1']-260,k['y0'],PODIUM_Z-14),a='lll'),box(260,k['y1']-k['y0'],2,at=(k['x1']-260,k['y0'],PODIUM_Z-16),a='lll')),hull(box(4,k['y1']-k['y0'],14,at=(k['x1']-262,k['y0'],PODIUM_Z-14),a='lll'),box(4,k['y1']-k['y0'],14,at=(k['x0'],k['y0'],FLOOR_Z),a='lll'))),'plywood')
put('Полик водителя',BODY(45.0)^PB(DRV,DRV_FLOOR-10,10),'plywood')
def abox(x0,x1,y0,y1,top): q=box(x1-x0,abs(y1-y0),top-LON_T,at=(x0,min(y0,y1),LON_T),a='lll'); return q-box(x1-x0-6,abs(y1-y0)+(-3),top-LON_T-3,at=(x0+3,min(y0,y1)+(3 if y1>0 else 0),LON_T-1),a='lll')
put('Кожухи арок',BODY(3.0)^union([abox(ARCH_F['x0'],ARCH_F['x1'],ARCH_F['yl'],1240,ARCH_F['top']),abox(ARCH_F['x0'],ARCH_F['x1'],ARCH_F['yr'],-1240,ARCH_F['top'])]+[abox(ARCH_R['x0'],ARCH_R['x1'],s*ARCH_R['y'],s*1240,ARCH_R['top']) for s in(1,-1)]),'panel_int')
st=STEP; put('Подножка пассажирская',union(box(st['x1']-st['x0'],-1225-st['ym'],3,at=(st['x0'],-1225,st['z1']),a='lll') if False else box(st['x1']-st['x0'],1225+st['ym'],3,at=(st['x0'],-1225,st['z1']),a='lll'),box(st['x1']-st['x0'],st['y']-st['ym'],3,at=(st['x0'],st['ym'],st['z2']),a='lll'),box(st['x1']-st['x0'],3,st['z2']-st['z1'],at=(st['x0'],st['ym'],st['z1']),a='lll'),box(st['x1']-st['x0'],3,868-st['z2'],at=(st['x0'],st['y'],st['z2']),a='lll')),'panel_int')
# рама
def chan(P,s): # лонжерон — швеллер полками внутрь
    X=[(x,s*lon_y(x),(LON_T+LON_B)/2) for x in P]; h,f,t=LON_H,LON_F,LON_S; c=poly2([(-h/2,-f/2),(h/2,-f/2),(h/2,f/2),(h/2-t,f/2),(h/2-t,-f/2+t),(-h/2+t,-f/2+t),(-h/2+t,f/2),(-h/2,f/2)]); return sweep(X,c if s<0 else c.mirror((0,1)),up=(0,0,1))
put('Лонжероны',union([chan([1190,-4250,-4700,-5250,-5640],s) for s in(1,-1)]),'paint_frame')
cr=[]
for k,w in(('beam0',60),('n1',60),('n2',60),('n3',60),('n4',60),('c',60),('rear',50)):
    x=FX[k]; y=lon_y(x)-36; z0=LON_T-(60 if k=='c' else LON_H); cr.append(box(w,2*y,LON_T-z0,at=(x,0,z0),a='ccl'))
for k in('out0','n1','n2','n3','n4','c'):
    for s in(1,-1): x=FX[k]; y=lon_y(x)+36; cr.append(hull(box(50,20,LON_H,at=(x,s*(y+10),LON_B),a='ccl'),box(50,10,60,at=(x,s*(OUT_Y-5),LON_T-60),a='ccl')))
put('Поперечины и консоли',union(cr),'paint_frame')
# силовой агрегат
eb=[box(615,250,433,at=(-2.5,0,-70),a='ccl'),box(610,230,100,at=(-2.5,0,363),a='ccl'),box(590,190,137,at=(-2.5,0,463),a='ccl'),hull(box(330,240,10,at=(-140,0,-75),a='ccl'),box(330,200,10,at=(-140,0,-170),a='ccl')),hull(box(300,240,10,at=(150,0,-75),a='ccl'),box(270,190,10,at=(155,0,-280),a='ccl')),box(80,420,520,at=(345,-60,-110),a='ccl')]
put('Двигатель Д-245.7',tf(union(eb),ENGINE),'paint_engine')
put('Картер маховика и сцепления',tf(union(tf(cyl(300,110,0,440),frame((-510,0,0),(1,0,0))),tf(cyl(440,90),frame((-400,0,0),(1,0,0)))),ENGINE),'alu_cast')
put('Коробка передач',tf(union(box(350,250,290,at=(-685,0,-150),a='ccl'),box(260,200,50,at=(-685,0,140),a='ccl'),tf(cyl(120,80),frame((-940,0,0),(1,0,0)))),ENGINE),'alu_cast')
rx=lambda d,x0,x1,y,z: tf(cyl(d,x1-x0),frame((x0,y,z),(1,0,0)))
put('Навесное: ТНВД (справа)',tf(union(rx(130,-170,305,-235,130),box(330,90,180,at=(0,-250,60),a='ccl')),ENGINE),'alu_cast')
put('Навесное: турбокомпрессор (слева)',tf(union(rx(170,-150,-80,290,480),rx(150,-60,10,290,480),rx(90,-150,40,290,480)),ENGINE),'cast_iron')
put('Навесное: генератор (справа)',tf(rx(150,285,440,-231.6,336.3),ENGINE),'alu_cast')
put('Навесное: компрессор (слева)',tf(union(box(170,150,150,at=(210,195,70),a='ccl'),box(110,110,150,at=(210,195,200),a='ccl')),ENGINE),'paint_engine')
put('Навесное: стартёр (слева)',tf(union(rx(120,-310,-80,190,-60),rx(60,-290,-130,190,20)),ENGINE),'paint_black')
put('Навесное: масляный фильтр (справа)',tf(tf(cyl(110,190),Tr(-230,-205,-60)),ENGINE),'paint_grey')
put('Шкивы привода',tf(union(rx(150,442,474,0,0),rx(130,442,490,0,235),rx(210,474,505,421.13,117.36),rx(110,491,505,215,26.6),rx(125,491,505,0,171)),ENGINE),'steel_dark')
put('Радиатор',bx('radiator'),'paint_black'); put('Охладитель наддувочного воздуха',bx('intercooler'),'alu')
put('Вентилятор с кожухом',union(tf(tube(500,470,90),frame((880,-60,930),(1,0,0),(0,0,1))),tf(cyl(450,30),frame((905,-60,930),(1,0,0)))),'alu_cast')
# мосты, колёса
def wheel(): 
    t=rev([(RIM_BEAD/2,-85),(300,-110),(400,-TYRE_B/2),(465,-90),(TYRE_D/2,-60),(TYRE_D/2,60),(465,90),(400,TYRE_B/2),(300,110),(RIM_BEAD/2,85)],72); return t.warp_batch(lambda v:v) if False else t
W=wheel(); L=[]
for s in(1,-1):
    for x,y in((0,YF),(-WB,YR_IN),(-WB,YR_OUT)): L.append(tf(W,frame((x,s*y,WZ),(0,s,0),(0,0,1))))
L.append(tf(W,Tr(*BOX['spare'][0]))); put('Шины',[(l,'tyre') for l in L])
D=[]
for s in(1,-1):
    D.append(tf(union(tube(508,440,180,-90),cyl(440,8,40)),frame((0,s*YF,WZ),(0,s,0)))); D.append(tf(union(tube(508,440,180,-90),cyl(440,8,140)),frame((-WB,s*YR_IN,WZ),(0,s,0)))); D.append(tf(union(tube(508,440,180,-90),cyl(440,8,-140)),frame((-WB,s*YR_OUT,WZ),(0,s,0))))
put('Диски колёс',[(d,'paint_wheel') for d in D])
bm=[hull(box(90,40,70,at=(0,s*(LON_Y+30),305),a='ccl'),box(90,60,70,at=(0,s*880,430),a='ccl')) for s in(1,-1)]+[box(100,2*(LON_Y+40),75,at=(0,0,300),a='ccl')]
put('Балка передней оси',union(bm+[box(80,70,190,at=(0,s*890,385),a='ccl') for s in(1,-1)]),'paint_black')
put('Тормозные барабаны',[(tf(tube(430,390,190,-95),frame((0,s*1070,WZ),(0,s,0))),'cast_iron') for s in(1,-1)]+[(tf(tube(430,390,180,-90),frame((-WB,s*820,WZ),(0,s,0))),'cast_iron') for s in(1,-1)])
put('Задний мост',union(tf(cyl(130,1640,-820),frame((-WB,0,WZ),(0,1,0))),ball(400,at=(-WB,0,WZ)).scale((1,1,1)),tf(cyl(200,260),frame((-3440,0,440),(1,0,0)))),'paint_black')
def leaf(p0,m,p1,n,t,w): 
    c=(np.array(p0)+np.array(p1))/2; X=np.linspace(p0[0],p1[0],15); u=(X-p0[0])/(p1[0]-p0[0]); z0=np.interp(u,[0,1],[p0[2],p1[2]]); s=m-np.interp(.5,[0,1],[p0[2],p1[2]]); Z=z0+s*4*u*(1-u); q=[]
    for i in range(n):
        f=1-i*(.8/n); k=[j for j in range(15) if abs(u[j]-.5)<=f/2+1e-6]; q.append(sweep(np.array([[X[j],p0[1],Z[j]-i*t] for j in k]),rect2(t-.4,w),up=(0,0,1)))
    return union(q)
put('Рессоры передние',union([leaf((860,s*510,582),490,(-850,s*510,582),9,11.5,75) for s in(1,-1)]),'spring')
put('Рессоры задние',union([leaf((-2925,s*510,505),410,(-4275,s*510,505),11,11.5,75) for s in(1,-1)]),'spring')
put('Кронштейны рессор',union([box(130,90,LON_B-540,at=(x,s*510,540),a='ccl') for x in(860,-850) for s in(1,-1)]+[box(130,90,LON_B-460,at=(x,s*510,460),a='ccl') for x in(-2925,-4275) for s in(1,-1)]),'cast_iron')
put('Амортизаторы',union([tf(cyl(75,ln),T) for s in(1,-1) for a,b in((SHOCK_F['bot'],SHOCK_F['top']),(SHOCK_R['bot'],SHOCK_R['top'])) for T,ln in[along((a[0],s*a[1],a[2]),(b[0],s*b[1],b[2]))]]),'paint_black')
# трансмиссия, выпуск, баки
o=E(*GBOX_OUT); put('Карданные валы',union([tf(cyl(80,ln),T) for a,b in((o,PROP_MID),(PROP_MID,PINION)) for T,ln in[along(a,b)]]+[bx('intermediate')]),'steel_dark')
put('Глушители',union([rbox3(710,190,190,60,at=BOX[k][0],a='ccc') for k in('muffler_1','muffler_2')]),'zinc_white')
put('Выпускные трубы',union(pipe([E(-150,290,480),E(-260,300,470),E(-300,360,300),(-330,330,640),(-880,430,610)],70,r=90),pipe([(-1610,430,610),(-1690,430,600),(-1875,600,550),(-1875,1235,545)],60,r=90),pipe([(-1610,625,610),(-1690,625,600),(-1800,740,550),(-1800,1235,545)],60,r=70)),'zinc_white')
put('Топливный бак',bx('fuel_tank'),'paint_black'); put('Воздушные баллоны',union([tf(cyl(BOX[k][1][1],BOX[k][1][0],-BOX[k][1][0]/2),frame(BOX[k][0],(1,0,0))) for k in('air_tank_1','air_tank_2','air_tank_in_left','air_tank_door')]),'paint_black')
put('Осушитель и рег. баллон',union(bx('air_dryer'),bx('regen_tank')),'paint_black')
put('Ящики АКБ и инструмента',union(bx('battery_box'),bx('tool_box')),'paint_grey'); put('Отопитель жидкостной',bx('heater'),'paint_red')
# место водителя
h=HOOD; put('Капот двигателя',hull(box(h['x1']-h['x0'],h['y1']-h['y0'],20,at=(h['x0'],h['y0'],h['z']-20),a='lll'),box(h['x1']-h['x0']+80,h['y1']-h['y0']+60,20,at=(h['x0']-80,h['y0']-30,980),a='lll')),'panel_int')
c=SW['c']; T=frame(c,SW['axis'],(0,1,0)); foot=np.array(c)-SW['axis']*640; put('Рулевое колесо и колонка',union(tf(torus(SW['D']-26,26),T),tf(cyl(60,700,-700),T),tf(box(440,30,14,a='ccc'),T)),'plastic_black')
put('Рулевой механизм',union(bx('steer_gear'),pipe([foot,(985,660,870),(1040,665,790)],30,r=20)),'cast_iron')
d=DSEAT; put('Сиденье водителя',union(rbox3(480,480,110,45,at=(d['c'][0],d['c'][1],d['cushion']-110),a='ccl'),tf(rbox3(110,470,560,45,a='ccl'),Tr(d['c'][0]-230,d['c'][1],d['cushion']-20)@Ry(-10)),box(380,400,d['cushion']-110-PODIUM_Z,at=(d['c'][0],d['c'][1],PODIUM_Z),a='ccl')),'fabric')
dash=BODY(50.0)^box(420,2300,250,at=(760,0,1270),a='lcl'); put('Панель щитка',dash-box(300,700,300,at=(700,690,1200),a='lcl'),'plastic_black')
# сиденья
Sx=[]
for n_,x,y,a,k in SEATS:
    w=430*k; q=union(rbox3(430,w,90,35,at=(0,0,1240),a='ccl'),tf(rbox3(90,w,640,35,a='ccl'),Tr(-215,0,1270)@Ry(-9)),box(300,w-120,1240-FLOOR_Z,at=(0,0,FLOOR_Z),a='ccl')-box(260,w,1100-FLOOR_Z,at=(0,0,FLOOR_Z-1),a='ccl')); Sx.append((tf(q,Tr(x,y,(PODIUM_Z-FLOOR_Z) if n_=='FR' else 0)@Rz(a)),'fabric'))
put('Сиденья пассажирские',Sx)
bf=skin(poly2(rrect(-1250,1250,543,735,30)),'yz',1,-8.0,8.0)^box(700,2600,400,at=(1000,0,500),a='ccl'); br=skin(poly2(rrect(-1250,1250,540,720,30)),'yz',-1,-20.0,20.0)^box(500,2600,500,at=(-5500,0,450),a='ccl'); put('Бамперы',union(bf,br),'plastic_black')
if __name__=='__main__':
    rows=[dict(uid=f'00.{i+1:03d}',fig=0,row=i+1,page=0,pos=str(i+1),code='',name=n,q=1,q4234=0) for i,(n,_) in enumerate(ITEMS)]
    json.dump(rows,open(os.path.join(registry.HERE,'data','rows0.json'),'w',encoding='utf-8'),ensure_ascii=False)
    registry._DB=None; registry.db()['figs']['0']='Габаритный макет'; F=registry.Fig(0); F.title='Габаритный макет'
    for i,(n,p) in enumerate(ITEMS): F.add(i+1,p)
    F.save()
