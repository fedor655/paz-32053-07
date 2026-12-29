"""test_elec.py — проверка и наглядный каталог модуля elec.py:  python test_elec.py [номера листов] [--nopic]
Строит варианты каждой функции, проверяет status()==NoError и volume()>0 у всех тел (и у облегчённых low), стыковки, печатает треугольники и время; листы — prev/kit_elec_N.png"""
import sys,time,os
for q in (sys.stdout,sys.stderr):
    if hasattr(q,'reconfigure'): q.reconfigure(encoding='utf-8',errors='replace')      # вывод в файл на Windows
T0=time.time(); H=os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0,H)
from core import *
import elec
from elec import *
from gl import Scene
from view import axes,font
from PIL import ImageDraw
ARG=[a for a in sys.argv[1:] if a.isdigit()]; PIC='--nopic' not in sys.argv; BAD=[]; USED=set(); NB=0; SLOW=[]; I4=np.eye(4)
def check(name,p):
    """все тела замкнуты и непусты, рамки info — матрицы 4×4"""
    global NB
    q=as_part(p)
    for b,m in q.bodies+list(q.low or []):
        NB+=1
        if b.status()!=m3.Error.NoError or not b.volume()>0: BAD.append((name,m,str(b.status()),b.volume()))
        if m not in MATS: BAD.append((name,'нет материала',m))
    if isinstance(p,Part):
        if not p.low and p.tris()>600: BAD.append((name,'нет low',p.tris()))
        for k,v in p.info.items():
            if isinstance(v,np.ndarray) and v.shape==(4,4) and abs(abs(np.linalg.det(v[:3,:3]))-1)>1e-6: BAD.append((name,'рамка',k))
    if not np.isfinite(np.array(q.bbox())).all(): BAD.append((name,'габарит'))
    return p
L=[]
def go(name,f,view=None,zoom=1.0):
    t=time.time(); p=f(); dt=(time.time()-t)*1000; check(name,p); u=[m for _,m in p.bodies if not hasattr(m,'sub')]
    if len(p.bodies)>1 and u: BAD.append((name,'части без имени',[str(m) for m in u]))
    q=as_part(p); lo,hi=q.bbox(); SLOW.append((dt,name)); L.append((name,p,view,zoom))
    print(f"  {name:26s} тр={q.tris():6d}  low={sum(b.num_tri() for b,_ in (q.low or [])):5d} {dt:7.1f} мс   {'×'.join(f'{x:.0f}' for x in hi-lo)}"); return p
def show(name,p,view=None,zoom=1.0): L.append((name,check(name,p),view,zoom)); return p
def _rot(d):
    R,U,V=axes(d); R0,U0,V0=axes('front'); M=np.eye(4); M[:3,:3]=np.stack([R0,U0,V0],1)@np.stack([R,U,V],1).T; return M
def sheet(n,cols,cell,d0='-60,35'):
    """лист prev/kit_elec_n.png из накопленных деталей; вид — 'азимут,возвышение'"""
    if PIC:
        rows=(len(L)+cols-1)//cols; sc=Scene((1,1,1)); R,U,V=axes('front'); S=100.0; k=0
        for i,(name,p,d,z) in enumerate(L):
            A=_rot(d or d0); VF=[(mesh_vf(b),m) for b,m in as_part(p).bodies]; Q=np.vstack([v for (v,_),_ in VF])@A[:3,:3].T; lo,hi=Q.min(0),Q.max(0); ex=hi-lo; f=S*.86/max(ex@np.abs(R),(ex@np.abs(U))*1.12)*z
            M=np.diag([f,f,f,1.])@A; M[:3,3]=-(lo+hi)/2*f+R*(i%cols-(cols-1)/2)*S+U*(((rows-1)/2-i//cols)*S+S*.03)
            for j,((v,fc),m) in enumerate(VF): k+=1; sc.add((i,j),v,fc,m,np.array([M]),[k])
        W,Hh=cols*cell,rows*cell; im,_=sc.render((0,0,0),R,U,V,rows*S/2,900,W,Hh); dr=ImageDraw.Draw(im); fs=max(12,cell//22); F=font(fs)
        for i,(name,p,_,_) in enumerate(L): x,y=(i%cols)*cell,(i//cols)*cell; dr.rectangle((x,y,x+cell-1,y+cell-1),outline=(205,205,210)); dr.text((x+6,y+cell-fs-9),name,fill=(20,20,30),font=F)
        os.makedirs(os.path.join(H,'prev'),exist_ok=True); o=os.path.join(H,'prev',f'kit_elec_{n}.png'); im.save(o); print('  →',o,im.size)
    L.clear()
def crop(p,lo,hi):
    B=box(*(np.array(hi)-np.array(lo)),np.array(lo),'lll'); return Part([(c,m) for c,m in((b^B,m) for b,m in as_part(p).bodies) if not c.is_empty()],low=[(B,'dial')])
def hits(a,Ta,b,Tb,skip=()):
    """объём взаимного проникновения двух деталей"""
    return sum(((tf(x,Ta)^tf(y,Tb)).volume() for x,m in as_part(a).bodies for y,n in as_part(b).bodies if m not in skip and n not in skip),0.0)
def expect(name,v,lim=.05):
    print(f"  стык: {name}: проникновение {v:.3f} мм³"+('' if v<=lim else '   ← ПЛОХО')); 
    if v>lim: BAD.append((name,'проникновение',round(v,3)))
FACE='-90,80'
# ═════════════ листы ═════════════
def s1():
    """надписи, пиктограммы, шкала"""
    N=list(ICONS)+['brake:1','ПАЗ']; nc=9; nr=-(-len(N)//nc); b=[(box(nc*28,nr*28,2,(0,0,-2)),'plastic_black'),(union([relief(icon2(n,20),Tr((i%nc-(nc-1)/2)*28,((nr-1)/2-i//nc)*28,0),.4) for i,n in enumerate(N)]),'dial_mark')]
    show('icon2: '+str(len(ICONS))+' пиктограмм',Part(b,low=b[:1]),'-90,89.9'); C,ang=scale2(40,(0,100,20),minor=4); show('scale2(40,(0,100,20))',Part([(cyl(84,2,-2),'dial'),(relief(C),'dial_mark')],low=[(cyl(84,2,-2),'dial')]),'-90,89.9'); assert abs(ang(50)-90)<1e-9
    q=[(label3('ПАЗ-32053-07',14,1.2),'plastic_black'),(label3('Щёткодержатель №5',9,.8,Tr(0,-18,0)),'label_red'),(label3('×100 min⁻¹  °C  кгс/см²',9,.8,Tr(0,-34,0),bold=False),'dial'),(ext(label_fit('в рамку 60×8',60,8),.8).translate((0,-48,0)),'plastic_blue')]; show('label3 / label_fit',Part(q,low=q[:1]),'-90,89.9')
    sheet(1,3,620)
def s2():
    """наконечники и колодки"""
    go("ring_term(6)",lambda:ring_term(6)); go("ring_term(10,11,'red','copper')",lambda:ring_term(10,11,'red','copper')); go("fork_term()",lambda:fork_term()); go("spade_term()",lambda:spade_term()); go("spade_term(boot=None)",lambda:spade_term(boot=None)); go("spade_term('m',boot=None)",lambda:spade_term('m',boot=None))
    go("pin_term()",lambda:pin_term()); go("pin_term(gender='f')",lambda:pin_term(gender='f',boot='black')); go("bat_term('+')",lambda:bat_term()); go("bat_term('-',bolt=False)",lambda:bat_term('-',bolt=False)); go("connector(1)",lambda:connector(1)); go("connector(2)",lambda:connector(2))
    go("connector(6)",lambda:connector(6)); go("connector(6) сзади",lambda:connector(6,color='black',tails=40),'-60,-35'); go("connector(8,gender='m')",lambda:connector(8,gender='m')); go("connector(13,2,blade=2.8)",lambda:connector(13,2,blade=2.8)); go("connector(13,2,'m',blade=2.8)",lambda:connector(13,2,'m',blade=2.8)); go("connector(9,3,'m','red')",lambda:connector(9,3,'m','красный'))
    go("connector(layout='relay')",lambda:connector(layout='relay',color='black')); go("…'relay',gender='m'",lambda:connector(layout='relay',gender='m',color='black')); go("connector(2,1,seal=True)",lambda:connector(2,1,blade=1.5,seal=True,color='black',tails=30))
    for bl in(6.3,4.8,2.8,1.5): f,m=connector(6,2,blade=bl),connector(6,2,'m',blade=bl); expect(f'колодки f↔m, нож {bl}',hits(m,I4,f,plugged(m,f)))
    f,m=connector(6),connector(6,gender='m'); show('m + f по plugged()',m+f.tf(plugged(m,f))); r,c=relay(),connector(layout='relay'); expect('реле ↔ колодка relay',hits(r,I4,c,plugged(r,c))); show('relay + connector',r+c.tf(plugged(r,c)),'-60,-10')
    sheet(2,6,330)
def s3():
    """провода и жгуты"""
    go("wire(…,('ring6','spade'))",lambda:wire([(0,0,0),(40,0,5),(80,40,0),(140,40,0)],3,'black',('ring6','spade'))); go("wire(…,('bare','pin'))",lambda:wire([(0,0,0),(60,10,0),(100,0,30)],2.5,'red',('bare','pin'))); go("wire(D=7,('boot','cap'))",lambda:wire([(0,0,0),(60,0,40),(140,0,40),(180,0,0)],7,'red',('boot','cap')))
    go("power_cable(…)",lambda:power_cable([(0,0,0),(120,0,0),(160,80,0),(280,80,-20)],12)); go("power_cable('ring10:red')",lambda:power_cable([(0,0,0),(80,0,30),(200,0,30),(260,0,0)],10,('ring10:red','ring8'),'red'))
    h=go("harness: ствол+3 ветви",lambda:harness([([(0,0,0),(120,0,0),(200,60,0),(330,60,0)],10,'c6','fan5'),([(90,0,0),(90,-70,0),(120,-110,0)],7,'c3s'),([(230,60,0),(260,10,30),(300,-30,30)],6,'3*spade'),([(150,20,0),(170,-40,0),(180,-70,0)],2.6,'ring6')])); show('…крупно: стыки, обмотка',crop(h,(60,-60,-20),(250,80,20)),'-90,70')
    go("wrap='tube'",lambda:harness([([(0,0,0),(200,0,0),(260,60,0),(420,60,0)],12,'c6','c8'),([(100,0,0),(110,-60,0),(160,-90,0)],8,'c4')],wrap='tube')); go("wrap='bare'",lambda:harness([([(0,0,0),(120,0,0),(180,50,0),(300,50,0)],12,'c6','relay')],wrap='bare')); go("wrap='gofra'",lambda:harness([([(0,0,0),(100,0,0),(160,60,0),(240,60,0)],12,'c6',None)],wrap='gofra')); go("'fan8' и '4*ring6'",lambda:harness([([(0,0,0),(100,0,20),(160,0,0)],12,'fan8','4*ring6')]))
    # концы по рамкам приборов
    r,s=relay(),sensor_speed(); TR=Tr(-60,30,0)@Rx(-90)@Rz(35); TS=Tr(170,60,-20)@Rx(-90); TB=Tr(60,10,0)@Rz(-90)
    h=harness([([(-200,-60,-60),(-40,-70,-60),(230,-60,-60)],10,'c6'),([(-110,-65,-60),(-70,-50,-20)],7,('relay',TR@r.info['plug'],50)),([(40,-66,-60),(60,-30,-20)],2.5,('ring6',TB,30)),([(100,-64,-60)],5,('c3s',TS@s.info['plug'],45))]); show('концы по рамкам приборов',h+r.tf(TR)+s.tf(TS)+Part(cyl(6,24,-4),'zinc').tf(TB),'-75,40'); expect('жгут ↔ реле',hits(h,I4,r,TR)); expect('жгут ↔ датчик',hits(h,I4,s,TS))
    t=time.time(); p=harness([([(0,0,0),(1500,0,0),(1600,200,0),(3500,200,0),(5000,300,0)],16,'c6','c8')]+[([(400+700*i,(0 if i<2 else 200),0),(420+700*i,-100+(0 if i<2 else 200),0),(500+700*i,-200,0)],7,'c3') for i in range(5)]); print(f'  жгут 5 м: {p.tris()} тр, {(time.time()-t)*1000:.0f} мс'); check('жгут 5 м',p)
    sheet(3,4,470)
def s4():
    """реле и предохранители"""
    go("relay()",lambda:relay()); go("relay(4) снизу",lambda:relay(4),'-120,-25'); go("relay(ear=2,label=…)",lambda:relay(5,ear=2,label='738.3747-20\n24V 20A'),'60,25'); go("flasher()",lambda:flasher(),'60,25'); go("flasher() снизу",lambda:flasher(),'60,-30')
    go("fuse_link('blade',15)",lambda:fuse_link()); go("fuse_link('cyl',8)",lambda:fuse_link('cyl',8)); go("fuse_link('strip',60)",lambda:fuse_link('strip',60)); go("fuse_box(10,amps=…)",lambda:fuse_box(10,amps=[8,16,8,8,16,8,8,8,16,8])); go("fuse_box(8,'blade')",lambda:fuse_box(8,'blade',[5,10,15,20,25,30,7.5,10]))
    go("fuse_box(2,'strip')",lambda:fuse_box(2,'strip',[30,60],label='11.3722')); go("fuse_box(6,cover='on')",lambda:fuse_box(6,cover='on')); go("fuse_box(6,cover='only')",lambda:fuse_box(6,cover='only')); go("fuse_box(12,rows=2)",lambda:fuse_box(12,'blade',rows=2)); go("fuse_box снизу",lambda:fuse_box(10),'60,-35')
    sheet(4,5,380)
def s5():
    """выключатели, кнопки, контрольные лампы"""
    go("rocker_switch('light')",lambda:rocker_switch('light'),'-60,45'); go("rocker_switch('fog_rear')",lambda:rocker_switch('fog_rear'),'-60,45'); go("…('fan',state=1,lamp='green')",lambda:rocker_switch('fan',state=1,lamp='green'),'-60,45'); go("…('hazard',key='red')",lambda:rocker_switch('hazard',key='red'),'-60,45'); go("…('door',pins=8) сзади",lambda:rocker_switch('door',pins=8),'60,-30'); go("knob_switch()",lambda:knob_switch(),'-60,40')
    go("push_button(22,'red','STOP')",lambda:push_button(22,'red','STOP')); go("push_button(16) сзади",lambda:push_button(16,'black'),'60,-30'); go("push_button(20,…,'sq')",lambda:push_button(20,'black','horn','sq','black')); go("push_button(mushroom=True)",lambda:push_button(24,'red',mushroom=True),'-60,25'); go("toggle_switch()",lambda:toggle_switch(),'-60,20'); go("knob_switch() сзади",lambda:knob_switch(),'60,-30')
    go("ignition_switch()",lambda:ignition_switch(),'-60,25'); go("ignition_switch() сзади",lambda:ignition_switch(),'60,-30'); go("micro_switch()",lambda:micro_switch(),'-60,20'); go("foot_switch()",lambda:foot_switch(),'-60,30'); go("foot_switch() снизу",lambda:foot_switch(),'60,-30'); go("stalk_switch(tail=120)",lambda:stalk_switch(tail=120),'-100,40')
    s=go("stalk_switch(side='lr')",lambda:stalk_switch(side='lr'),'-90,60'); show('…лопатка правая',crop(s,(110,-30,0),(200,30,80)),'-90,60'); go("mass_switch()",lambda:mass_switch(),'-60,30'); go("mass_switch('manual')",lambda:mass_switch('manual'),'-60,35'); go("pilot_lamp('red','oil')",lambda:pilot_lamp('red','oil'),'-60,45'); go("pilot_lamp(shape='round')",lambda:pilot_lamp('green',shape='round',wires=60),'-60,20')
    sheet(5,6,330)
def s6():
    """приборы"""
    go("gauge(60,(0,10,2),'кгс/см²',4)",lambda:gauge(60,(0,10,2),'кгс/см²',4),FACE); go("gauge(60,['0','1/2','П'],icon='fuel')",lambda:gauge(60,['0','1/2','П'],'',1.2,arc=(200,-20),icon='fuel',zones=[(0,.4,'red')]),FACE); go("gauge(52,(8,16,4),'V',bezel='chrome')",lambda:gauge(52,(8,16,4),'V',12.5,bezel='chrome'),'-60,40'); go("gauge сзади",lambda:gauge(60,(0,10,2),'кгс/см²',4),'60,-35')
    go("speedometer(needle=45)",lambda:speedometer(needle=45),FACE); go("tachometer(needle=8)",lambda:tachometer(needle=8),FACE); go("cluster()",lambda:cluster(),FACE); go("cluster() сзади",lambda:cluster(),'60,-35')
    P=cluster(parts=True); B=[]
    for k,p in P.items(): check('cluster '+k,p); B+=p.tf(Tr(0,0,p.info['ex'])).bodies
    expect('вставки комбинации ↔ корпус',sum(hits(P['case'],I4,p,I4) for k,p in P.items() if k!='case'),.5); show('cluster(parts=True)',Part(B,low=P['case'].low),'-60,35'); show('…вставки снизу',sum([P[k] for k in('temp','fuel','oil','battery')],P['air']),'-60,-30')
    go("speedometer() сзади",lambda:speedometer(),'60,-35'); go("gauge(…,odo=…,pilots=…)",lambda:gauge(80,(0,3,1),'МПа',1.2,odo='0317',pilots=[(90,.4,'red')],label_y=.62*.6),FACE)
    sheet(6,4,520)
def s7():
    """лампы и фонари"""
    for k in('H4','А12-21-3','А12-21-5','А12-5','АМН12-3','А12-1,2','АС12-5'): go(f"bulb('{k}')",lambda:bulb(k),'-60,25')
    go("bulb_socket()",lambda:bulb_socket(),'-60,40'); go("lamp_round() ФП115",lambda:lamp_round()); go("…('orange',wires,studs) снизу",lambda:lamp_round(105,'orange',wires=80,studs=2),'-60,-20'); go("…('clear',bulb=True) ФП117",lambda:lamp_round(105,'clear',bulb=True)); go("…(80,bezel='chrome',kind='A12-5')",lambda:lamp_round(80,'clear',28,rings=3,bezel='chrome',bulb=True,kind='A12-5'))
    go("lamp_rect()",lambda:lamp_rect(bulb=True)); go("lamp_rect(130,70,['red'])",lambda:lamp_rect(130,70,['red'])); go("lamp_rect(4 секции, 'red:r')",lambda:lamp_rect(220,90,['orange','red:r','red','clear'],weights=[1,1,1.2,.8],screws=4,wires=70)); go("lamp_rect снизу",lambda:lamp_rect(220,90,['orange','red:r','red','clear'],screws=4,wires=70),'-60,-30')
    go("lamp_marker()",lambda:lamp_marker(bulb=True)); go("lamp_marker('red',wires=50)",lambda:lamp_marker(color='red',wires=50)); go("lamp_plate(bulb=True)",lambda:lamp_plate(bulb=True),'-60,-20'); go("lamp_dome(bulb=True)",lambda:lamp_dome(bulb=True)); go("lamp_dome(switch=True)",lambda:lamp_dome(200,90,switch=True)); go("lamp_dome(120,kind='round')",lambda:lamp_dome(120,kind='round',depth=40)); go("ПД308: lamp_round(56,…)",lambda:lamp_round(56,'clear',38,base='zinc_white',screws=0,kind='A12-5',bulb=True)); go("lamp_round(90,h=70)",lambda:lamp_round(90,'orange',70,bulb=True),'-60,25')
    sheet(7,6,330)
def s8():
    """фара в разборе"""
    t=time.time(); P=round_headlight(); dt=(time.time()-t)*1000; B=[]; lo=[]; print(f'  round_headlight(): {dt:.0f} мс',{k:v.tris() for k,v in P.items()})
    for k,p in P.items():
        check('фара '+k,p)
        for T in(p.info['at'] if k in('adj','screw') else [I4]): q=p.tf(Tr(0,0,p.info['ex'])@T); B+=q.bodies; lo+=q.low or []
    show('round_headlight(): детали на своих info[\'ex\']',Part(B,low=lo[:1]),'-35,12'); show('то же спереди',Part(B,low=lo[:1]),'-70,40'); go('round_headlight(asm=True)',lambda:round_headlight(asm=True),'-60,30'); go('…сзади',lambda:round_headlight(asm=True),'60,-30')
    sheet(8,2,900)
    for k,p in P.items(): show(f"['{k}']",p,'-60,25' if k not in('body','boot') else '-60,40')
    show("round_headlight(140,asm=True)",round_headlight(140,asm=True)); show('optic сзади',P['optic'],'60,-30'); sheet(9,4,400)
def s9():
    """сигналы и датчики"""
    go("horn_disc()",lambda:horn_disc(),'-60,30'); go("horn_disc() сзади",lambda:horn_disc(),'60,-30'); go("horn_trumpet()",lambda:horn_trumpet(),'-50,35'); go("horn_trumpet() сзади",lambda:horn_trumpet(),'60,-30'); go("…(tone=1.12,mirror=True)",lambda:horn_trumpet(tone=1.12,mirror=True),'-90,20'); go("speaker()",lambda:speaker(),'-60,45')
    go("speaker(grille=False)",lambda:speaker(grille=False,color='white'),'-60,45'); go("speaker(square=True) сзади",lambda:speaker(square=True),'60,-30'); go("antenna(260)",lambda:antenna(260),'-60,15'); go("antenna(whip='helix',cable=200)",lambda:antenna(220,whip='helix',cable=200),'-60,15'); go("sensor_temp() ТМ100",lambda:sensor_temp(),'-60,20'); go("sensor_temp(S=22,term='blade')",lambda:sensor_temp(S=22,term='blade',L=24),'-60,20')
    go("sensor_press() ММ111",lambda:sensor_press(),'-60,20'); go("sensor_press('can')",lambda:sensor_press('can'),'-60,20'); go("sensor_press('can',D=36,…)",lambda:sensor_press('can',D=36,term='blade'),'-60,20'); go("sensor_speed()",lambda:sensor_speed(),'-60,20'); go("sensor_speed(cable=160)",lambda:sensor_speed(cable=160),'-60,20'); go("sensor_speed('abs',cable=200)",lambda:sensor_speed('abs',cable=200),'-60,20')
    go("switch_plunger() ВК418",lambda:switch_plunger(),'-60,20'); go("…(plunger='pin',term='screw')",lambda:switch_plunger(plunger='pin',term='screw'),'-60,20'); go("fuel_sender()",lambda:fuel_sender(),'-60,15')
    sheet(10,6,330)
def s10():
    """агрегаты"""
    A=go("battery()",lambda:battery(),'-60,30'); go("battery(175,278,190,terms='side')",lambda:battery(175,278,190,terms='side',label='6СТ-75',spec='12V 75 А·ч'),'-60,35'); go("battery(…'white',lid='blue')",lambda:battery(240,525,240,label='6СТ-190',spec='12V 190 А·ч',color='white',lid='blue'),'120,35')
    p,m=A.info['plus'],A.info['minus']; kp,km=bat_term('+'),bat_term('-'); expect('клемма + ↔ полюс',hits(A,I4,kp,p)); expect('клемма − ↔ полюс',hits(A,I4,km,m)); x,y,z=pt(p)
    C=power_cable([(x-60,y-150,z+40),(x-190,y-150,z+30)],12,(('bat+',p),'ring10:red'),'red')+power_cable([(x-60,-y+150,z+40),(x-190,-y+150,z+30)],12,(('bat-',m),'ring10')); show('АКБ + power_cable по рамкам',A+C,'20,35'); expect('кабели ↔ АКБ',hits(A,I4,C,I4))
    for t in('side','side-','diag'): B=battery(terms=t,label=None); expect(f"клеммы ↔ АКБ, terms='{t}'",hits(B,I4,kp,B.info['plus'])+hits(B,I4,km,B.info['minus']))
    go("coil()",lambda:coil(),'-60,30'); go("motor()",lambda:motor(),'-60,20'); go("motor(label=…) снизу",lambda:motor(label='МЭ250\n12V 40W'),'-60,-25'); go("motor(70,80,flange=96)",lambda:motor(70,80,flange=96,leads=None,color='paint_black'),'-60,40')
    go("solenoid_valve()",lambda:solenoid_valve(),'-60,25'); go("…(port='thread',ways=3)",lambda:solenoid_valve(10,80,34,44,port='thread',ways=3),'-60,15'); go("solenoid_valve() сзади",lambda:solenoid_valve(),'120,25'); go("power_socket()",lambda:power_socket(),'-60,40'); go("power_socket(open_=110)",lambda:power_socket(open_=110),'-50,30'); go("flex_shaft(…)",lambda:flex_shaft([(0,0,0),(80,0,0),(150,60,30),(230,60,30)]),'-60,40')
    go("box_lid(glands=…)",lambda:box_lid(glands=[('+x',-30,8),('+x',10,12),('-y',0,16)]),'-40,30'); go("box_lid(metal=True,screws=6)",lambda:box_lid(200,140,70,metal=True,color='grey',label='ЩИТОК',ears=4,screws=6),'-60,40'); go("box_lid(part='box')",lambda:box_lid(part='box'),'-40,40'); go("box_lid(part='lid',label='БУ')",lambda:box_lid(part='lid',label='БУ'),'-40,40'); go("flex_shaft(style='hex')",lambda:flex_shaft([(0,0,0),(80,0,0),(150,60,0)],style='hex',nut=(27,18)),'-60,40')
    sheet(11,5,400)
def sweep():
    """крайние значения параметров — без картинок"""
    P=[(0,0,0),(60,0,0),(90,40,20)]; n=0; t=time.time()
    V=[(ring_term,[dict(d=d,wd=w,boot=b) for d,w,b in((3,.8,None),(4,1.5,'red'),(8,6,'black'),(12,16,None),(16,20,'red'))]),(fork_term,[dict(d=3,wd=1),dict(d=8,wd=5)]),(spade_term,[dict(gender=g,w=w,wd=1.5,boot=b) for g in 'fm' for w in(2.8,4.8,6.3,9.5) for b in(None,'white')]),(pin_term,[dict(d=2,wd=1),dict(d=8,wd=6,gender='f')]),(bat_term,[dict(wd=w,boot='red') for w in(6,16,20)]),
     (connector,[dict(n=k,gender=g,blade=b,latch=l) for k in(1,3,5,12,24,40) for g in 'fm' for b,l in((6.3,True),(2.8,False),(1.5,True))]),(wire,[dict(path=P,D=d,ends=e) for d,e in((.8,None),(1,('pin','spade')),(4,'ring8'),(14,('bat-','ring12')),(2.5,('c2','c4x2m')))]),(wire,[dict(path=[(0,0,0),(0,0,50)]),dict(path=[(0,0,0),(0,0,0),(50,0,0),(50,0,0)]),dict(path=[(0,0,0),(100,0,0),(0,1,0)],r=.3)]),
     (harness,[dict(branches=[(P,d,e)],wrap=w) for d,e,w in((4,'c2','auto'),(25,'c24x3','tape'),(8,'fan2','bare'),(40,None,'tube'),(20,'c12','gofra'))]+[dict(branches=[([(0,0,0),(300,0,0)],8,'c4'),([(100,0,0),(100,-90,0),(160,-120,0)],8),([(250,0,0),(250,70,0)],5,'2*ring5')],ends={1:'c2s:black'})]),
     (relay,[dict(pins=p,ear=e,label=None) for p in(2,3,4,5,6,8) for e in(0,1,2)]),(flasher,[dict(w=30,d=30,h=60,label=None)]),(fuse_link,[dict(kind=k,amp=a) for k in('blade','cyl','strip') for a in(5,7.5,30,100)]),(fuse_box,[dict(n=k,kind=q,rows=r,cover=c) for k in(1,2,5,20) for q in('cyl','blade','strip') for r,c in((1,None),(2,'on'))]),
     (rocker_switch,[dict(icon=i,w=w,h=h,state=s,pins=p) for i,w,h,s,p in((None,20,36,-1,2),('ВКЛ',30,60,1,10),('light',22,50,0,3))]),(pilot_lamp,[dict(color=c,shape=s,size=z) for c in('red','green','blue','orange','white','clear') for s in('sq','round') for z in(None,12,30)]),(push_button,[dict(D=d,shape=s,pins=p) for d in(8,14,30,40) for s in('round','sq') for p in(0,1,4)]),(knob_switch,[dict(D=14,collar=24,h=18,pins=2),dict(D=30,collar=46,h=34,pins=4)]),(toggle_switch,[dict(angle=-18,pins=2),dict(pins=6,L=25)]),(ignition_switch,[dict(key=False),dict(D=30,depth=80)]),(micro_switch,[dict(lever=False),dict(roller=False,w=20,d=6.4,h=10)]),(foot_switch,[dict(terminals=2),dict(w=90,l=50,depth=50)]),(stalk_switch,[dict(side='r',tail=80),dict(Dc=30,L=110),dict(Dc=60,L=200,side='lr')]),(mass_switch,[dict(kind='remote',D=50,h=60,label=None),dict(kind='manual',D=70)]),
     (gauge,[dict(D=d,scale=s,glass=g,needle=v,icon=i) for d in(40,60,85,120,200) for s,g,v,i in(((0,10,2),True,3,None),(['Х','Г'],False,.5,'temp'),((-10,30,10),True,-10,None))]+[dict(D=60,bracket=False,studs=4,pins=0,lights=0),dict(D=60,studs=0),dict(D=80,scale=(0,1,.25),odo='123')]),(speedometer,[dict(D=80,vmax=100),dict(D=150,vmax=160,odo=None),dict(vmax=60,step=10)]),(tachometer,[dict(D=80,vmax=40),dict(D=120,vmax=8,step=1,zones=(),over=0)]),(cluster,[dict(D=110),dict(D=180,needles=(3,))]),
     (bulb,[dict(kind=k) for k in('A24-21-2','A24-5','AMH24-4','AC24-5','P21W','P21/5W','R5W','T4W','C5W','W5W','АКГ 12-60+55','АКГ24-75-70','A12-10','H1')]),(bulb_socket,[dict(kind=k) for k in('A12-5','AMH12-3','A12-21-5')]),(lamp_round,[dict(D=d,color=c,h=h,flat=f,bulb=b,gasket=g) for d,c,h,f,b,g in((40,'blue',20,0,False,False),(60,'red',22,1,True,True),(105,'green',34,.5,True,True),(160,'clear',50,0,'A12-5',True),(220,'red',60,1,True,False))]),(lamp_rect,[dict(w=w,h=h,sections=s,bulb=b,depth=d) for w,h,s,b,d in((60,40,('red',),True,30),(300,120,('orange','red','red:r','clear','red'),True,60),(110,100,('orange','clear'),False,42),(80,160,('red','orange'),True,42))]),(lamp_marker,[dict(reflex=False),dict(w=70,h=28,depth=18,color='clear'),dict(w=160,h=60,color='red',bulb=True)]),(lamp_plate,[dict(w=60,h=30,depth=30),dict(w=120,h=50,depth=50,bulb=True)]),(lamp_dome,[dict(w=100,h=60,depth=24),dict(w=500,h=150,depth=45,screws=4,switch=True,bulb=True),dict(w=180,kind='round',depth=60,bulb=True),dict(color='orange',base='plastic_black')]),
     (horn_disc,[dict(D=80,h=36,label=None),dict(D=130,h=60,grille='paint_black',hanger=0)]),(horn_trumpet,[dict(D=70,mouth=50,label=None),dict(turns=1.5,hanger=0)]),(speaker,[dict(D=80,depth=35),dict(D=200,depth=80,square=True),dict(D=100,grille=False,holes=0)]),(antenna,[dict(L=1800,tilt=0),dict(L=400,tilt=60,cable=300)]),(sensor_temp,[dict(M=12,L=18,S=14,d=8),dict(M=22,L=45,S=27,d=16,term='blade',h=30)]),(sensor_press,[dict(kind='switch',term='screw'),dict(kind='switch',M=18,S=24),dict(kind='can',D=65,H=50),dict(kind='can',D=30,M=10)]),(sensor_speed,[dict(kind='pulse',M=18),dict(kind='abs',L=60),dict(kind='abs',L=30,cable=600)]),(switch_plunger,[dict(M=10,P=1,L=12,S=14,h=18),dict(M=20,L=20,S=27,plunger='pin')]),(fuel_sender,[dict(H=150,arm=100,level=0),dict(H=600,arm=300,level=1,bolts=6,term='blade')]),
     (battery,[dict(w=135,l=240,h=175,plugs=0,terms='diag',handles=False),dict(terms='side-',maker=None,spec=None),dict(plugs=3,label='3СТ')]),(motor,[dict(D=36,L=50,shaft=(4,12),vents=False,label='12V'),dict(D=130,L=180,shaft=(16,40),flange=170,bolts=4,rear=(12,30)),dict(leads=None,shaft=None)]),(coil,[dict(D=20,L=20,d=6,wire_d=.6),dict(D=80,L=100,d=40,wire_d=4,leads=0)]),(solenoid_valve,[dict(d=6,L=50,D=24,H=30,mount=False),dict(port='thread',d=14,L=90,D=44,H=55,plug='c2')]),(box_lid,[dict(w=60,l=60,h=25,screws=2,ears=0),dict(w=300,l=400,h=120,screws=8,ears=4,metal=True),dict(t=1.5,ribs=False,with_screws=False)]),(flex_shaft,[dict(path=[(0,0,0),(300,0,0)]),dict(path=[(0,0,0),(100,0,0),(300,200,0),(500,200,100)],D=8,nut=(22,16),tip=0)]),(power_socket,[dict(D=60,depth=60,open_=60,holes=4),dict(D=36,holes=2)])]
    for f,A in V:
        USED.add(f.__name__)
        for a in A:
            n+=1; nm=f"{f.__name__}({', '.join(f'{k}={v!r}' for k,v in a.items() if k not in('path','branches'))})"
            try: check(nm,f(**a))
            except Exception as e: BAD.append((nm,type(e).__name__,str(e)[:160]))
    for D in(120,140,215): 
        for k,p in round_headlight(D).items(): n+=1; check(f'round_headlight({D})[{k}]',p)
    USED.add('round_headlight'); print(f'  вариантов {n}, {time.time()-t:.1f} с'); miss=[x for x in elec.__all__ if callable(getattr(elec,x)) and x not in USED|{'clr','seat','plugged','relief','label2','label3','label_fit','icon2','scale2','Curve'}]; print('  не охвачены проверкой:',miss)
    for bad in(lambda:clr('серобуромалиновый'),lambda:wire([(0,0,0)]),lambda:wire(P,2,'red','абв'),lambda:icon2(None) and None):
        try: bad(); 
        except (ValueError,TypeError,AttributeError) as e: print('  ожидаемая ошибка:',str(e)[:110])
if __name__=='__main__':
    for i,f in enumerate((s1,s2,s3,s4,s5,s6,s7,s8,s9,s10),1):
        if not ARG or str(i) in ARG: t=time.time(); print(f'— {f.__doc__} —'); f(); print(f'  {time.time()-t:.1f} с')
    if not ARG or '0' in ARG: print('— крайние значения —'); sweep()
    print('самые долгие, мс:',', '.join(f'{n} {t:.0f}' for t,n in sorted(SLOW,reverse=True)[:5]))
    print(f"тел проверено {NB}, плохих {len(BAD)}, всего {time.time()-T0:.1f} с"); [print('  ПЛОХО',b) for b in BAD]; sys.exit(1 if BAD else 0)
