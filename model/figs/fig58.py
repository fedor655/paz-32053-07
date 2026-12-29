"""Рис. 58 — щиток приборов: панель, тахометр, спидометр, комбинация, контрольные лампы, выключатели; гибкий вал спидометра к КПП."""
import sys,os; sys.path.insert(0,os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from registry import *; import core,elec; from elec import *
F=Fig(58); A=lambda L: np.array(L,float); CS=CrossSection; JR=JoinType.Round
Q65=ports(65)['щиток приборов']; PF=port(65,'щиток приборов',F.base)[0]; OUT,PW,PH,PT=Q65['out'],Q65['pw'],Q65['ph'],Q65['t']; al=math.radians(Q65['al'])
S65=port(65,'щиток приборов болты',F.base); NQ=ports(65)['колонка вырез']; nP=PF[:3,2]; nL=S65[3][:3,2]
# рамка передней полки: x вправо, y вверх, z к водителю; начало — левый конец линии сгиба
LF=frame(PF[:3,3],nL,PF[:3,0]); P=lambda x,y,a=0: PF@Tr(x,y,0)@Rz(a); L=lambda x,y,a=0: LF@Tr(x,-y,0)@Rz(a)
# ════════ размещение (мм от левого конца сгиба) ════════
TA,SP,CL=(88.,87.),(221.,103.),(380.,99.); COL=[494.,530.,566.,619.,655.,691.]; ROW=[147.,90.,33.]                    # приборы; столбцы и ряды клавиш
LA,LB=(391.,206.),(678.,193.); la=math.degrees(math.atan2(LB[1]-LA[1],LB[0]-LA[0])); LMP=[P(LA[0]+(LB[0]-LA[0])*i/11,LA[1]+(LB[1]-LA[1])*i/11,la) for i in range(12)]      # строка контрольных ламп
KN=(138.,31.); HZ=(74.,31.); SQ=(27.,18.)                                      # ручка аварийной сигнализации, аварийный выключатель, место под лампу
key=lambda c,r: P(COL[c],ROW[r])
# (столбец, ряд) → строка каталога, значок
SW=[(0,0,29,'light'),(1,0,33,'fog_rear'),(2,0,35,'defrost'),(3,0,39,'bulb'),(4,0,42,'dome'),(5,0,42,'dome'),
    (0,1,10,'washer'),(1,1,9,'wiper'),(2,1,9,'wiper'),(3,1,45,'heater'),(5,1,44,'pump'),
    (0,2,8,'door'),(2,2,7,'fan'),(3,2,7,'fan'),(5,2,5,'dryer')]; FREE=[(4,2),(1,2)]
LM=[(25,'orange','abs'),(26,'orange','fuel'),(27,'orange','filter'),(28,'red','temp'),(30,'red','oil'),(31,'blue','beam_high'),(34,'green','turn'),(36,'red','park'),(37,'red','brake:P'),(38,'red','door'),(40,'red','brake:2'),(41,'red','brake:1')]
# ════════ приборы ════════
bl=elec.bulb('АМН12-3')
def relit(p,holes,depth):
    """заменить литые патроны прибора настоящими: гнездо с байонетными пазами, в стенке корпуса — окно под колбу"""
    c=[cyl(12.4,11.5,-depth-8.6,n=16).translate((x,y,0)) for x,y in holes]; b=[(diff(m,c) if k=='paint_black' else m,k) for m,k in p.bodies if getattr(k,'sub','')!='Патрон лампы']
    s=[diff(cyl(15,9.6,-depth-8.6,n=20),cyl(10.4,20,-depth-7.2,n=16),box(13,2.5,20,(0,0,-depth-4.8),'ccl')).translate((x,y,0)) for x,y in holes]; ct=[(box(3,6.3,7,(sg*3,0,-depth-15),'ccl')^box(1,6.3,7,(sg*3,0,-depth-15),'ccl')).translate((x,y,0)) for x,y in holes for sg in(-1,1)]
    return Part(b+asm(('Патрон лампы',s,'plastic_grey',(0,0,-34)),('Контакт патрона',ct,'zinc_white',(0,0,-50))).bodies,low=p.low,**p.info)
B0=lambda p,x,y,depth: Tr(x,y,-depth-7.1)
RT=50.0; DT=round(20+.35*100); tc=tachometer(100,needle=0); tlit=[(0.,.45*RT)]; tc=relit(tc,tlit,DT)
DS=130.0; dS=round(20+.35*DS); sp=speedometer(DS,needle=0); slit=[(-.25*DS,.225*DS),(.25*DS,.225*DS)]; sp=relit(sp,slit,dS)
def innards_s():
    """магнитоиндукционный механизм спидометра: плата на стойках, вал с магнитом, картушка, волосок, червяк, барабанчики счётчика"""
    z=-34.0; AX=frame((0,-46,-10),(1,0,0)); dr=[Part([(tf(diff(cyl(15,6.6,x,n=20),cyl(3,9,x-1,n=10)),AX),'plastic_white'),(tf(diff(cyl(16.2,.8,x+6.6,n=20),cyl(3,3,x+6,n=10)),AX),'plastic_black')]) for x in np.linspace(-23,15.0,6)]; axl=tf(cyl(2.9,53,-26.2,n=10),AX); wh=tf(cyl(17,3,26,n=22),frame((0,-46,-10),(1,0,0)))
    pl_=diff(ext(circ2(84)-circ2(8)-rect2(70,30,4,(0,-46)),2,z),[cyl(4,6,z-2,n=10).translate((x,y,0)) for x,y in((-36,8),(36,8),(0,36))]); so=([hexp(7,-z-1.6,z+2).translate((x,y,0)) for x,y in((-36,8),(36,8),(0,36))])
    lev=union(box(3,44,3,(28,-24,z-6),'ccl'),box(28,3,3,(14,-2.5,z-6),'ccl')); fr=diff(cyl(40,20,-61,n=28),cyl(36,21,-59,n=28)); mg=cyl(27,7,-52,c=1); cu=diff(cyl(32,9,-52.5,n=28),cyl(29.5,8,-53,n=28)); shi=cyl(4,14,-62.5,n=10); sho=cyl(2.2,45,-43.6,n=8); sp_=[(math.cos(a)*(3+a*.55),math.sin(a)*(3+a*.55),z+5) for a in np.linspace(0,16,40)]
    worm=fast.rod(7,1.75,8).translate((0,0,-61)); br=box(56,10,1.6,(0,-46,-20),'ccl')+box(1.6,10,20,(-28,-46,-20),'ccl')+box(1.6,10,20,(24.4,-46,-20),'ccl')
    wh=wh-tf(cyl(3,9,24,n=10),AX); br=br-tf(cyl(3,80,-40,n=10),AX); mg=mg-cyl(4.05,30,-62,n=10); worm=worm-cyl(4.05,30,-70,n=10); fr=fr-cyl(7.4,9,-64,n=16); cu=cu-cyl(2.25,30,-62,n=8); m='Механизм › '
    return asm((m+'Плата с кронштейном счётчика',union(pl_,br),'zinc',(0,0,-95)),(m+'Стойка платы',so,'steel_bright',(0,0,-60)),(m+'Ось стрелки',sho,'steel_bright',(0,0,-125)),(m+'Вал привода',shi,'steel_bright',(0,0,-190)),(m+'Рычаг',lev,'steel_bright',(40,0,-75)),(m+'Барабанчик счётчика',dr,None,lambda c:(c[0]*1.5,-70,-40)),(m+'Ось счётчика',axl,'steel_bright',(0,-100,-40)),(m+'Шестерня счётчика',wh,'plastic_black',(60,-70,-40)),
        (m+'Экран',fr,'zinc_white',(0,0,-215)),(m+'Магнит',mg,'steel_dark',(0,0,-165)),(m+'Картушка',cu,'alu',(0,0,-140)),(m+'Червяк',worm,'brass',(0,0,-240)),(m+'Волосок',core.sweep(np.array(sp_),rect2(.5,1.4),up=(0,0,1)),'bronze',(0,0,-110)))
def innards_t():
    """электронный тахометр: плата с деталями и магнитоэлектрический механизм"""
    z=-36.0; pcb=diff(ext(circ2(84)-circ2(4),1.6,z),cyl(17,9,z-3,n=20).translate((0,22.5,0))); so=([hexp(6,-z-3,z+1.6).translate((x,y,0)) for x,y in((-34,0),(34,0),(0,-36))]); yoke=diff(ext(rect2(34,30,2)-circ2(22),14,-24),box(8,20,30,(0,-14,-26),'ccl')); mg=ext((circ2(21)-circ2(16))-rect2(5,40),14,-24); core_=cyl(12.6,14,-24,n=20); coil_=tf(ext(rect2(15.4,18.4)-rect2(13.4,16.2),2.2,-1.1),frame((0,0,-17),(0,1,0),(1,0,0)))-cyl(1.7,40,-36,n=8); core_=core_-cyl(1.7,40,-36,n=8); ax=cyl(1.6,29,-29,n=8); pr=[box(26,5,1.6,(0,0,q),'ccl')+box(3,5,3,(-11.5,0,q+(0 if q<-20 else -1.4)),'ccl')+box(3,5,3,(11.5,0,q+(0 if q<-20 else -1.4)),'ccl') for q in(-28,-7.5)]
    ic=box(19,6.4,3.4,(-16,-20,z+1.6),'ccl'); tr_=box(6,8,3,(22,-18,z+1.6),'ccl'); leg=union([box(.6,8.6,.6,(-16+(i-3)*2.54,-20,z+2.4),'ccl') for i in range(7)]); rs=([tf(cyl(2.6,7,-3.5,c=.5,n=10),frame((x,y,z+3),(0,1,0))) for x,y in((-28,14),(-22,16),(26,12),(30,4),(12,-28))]); cp=([cyl(8,12,z+1.6,c=.6,n=14).translate((x,y,0)) for x,y in((20,-30),(-30,-6))])
    m='Механизм › '; ic=Part([(ic,'plastic_black'),(leg,'zinc')])
    return asm((m+'Печатная плата',pcb,'plastic_green',(0,0,-150)),(m+'Стойка платы',so,'steel_bright',(0,0,-185)),(m+'Ось стрелки',ax,'steel_bright',(0,0,-95)),(m+'Ярмо',yoke,'zinc_white',(0,0,-60)),(m+'Магнит',mg,'steel_dark',(-45,0,-60)),(m+'Сердечник',core_,'steel',(0,0,-80)),(m+'Рамка с обмоткой',coil_,'copper',(45,0,-60)),(m+'Мостик',[q-cyl(1.7,40,-36,n=8) for q in pr],'brass',lambda c:(0,0,-110 if c[2]<-20 else -40)),
        (m+'Микросхема',ic,None,(0,0,-125)),(m+'Транзистор',tr_,'plastic_black',(0,0,-125)),(m+'Резистор',rs,'ceramic',(0,0,-130)),(m+'Конденсатор',cp,'plastic_blue',(0,0,-120)))
def fill(p,b): return Part(p.bodies+b.bodies,low=p.low,**p.info)
_sq=box(3.2,3.2,40,(0,0,-dS-24),'ccl'); sp=fill(sp,innards_s()); sp=Part([(diff(m,_sq) if k in('steel_bright','brass','zinc_white','zinc','paint_black','steel') and m.bounding_box()[2]<-30 and k.sub!='Механизм › Ось стрелки' and not (k.sub or '').endswith('счётчика') else m,k) for m,k in sp.bodies],low=sp.low,**sp.info); tc=fill(tc,innards_t())
CP=cluster(140,parts=True,needles=(0,.3)); DC=52.0; clit=[(0.,.45*70)]; CP['case']=relit(CP['case'],clit,DC)
TT,TS,TC=P(*TA),P(*SP),P(*CL); cut=lambda p: p.info['cut']
# ════════ панель (строка 3) ════════
rk={}; rock=lambda ic,**k: rk.setdefault(ic,elec.rocker_switch(ic,**k))
out=CS([OUT],FillRule.NonZero); 
def panel():
    """литая панель 3 мм: наклонная плоскость, вертикальная передняя полка, отбортовка 10 мм, рамка ламп, окна приборов и клавиш"""
    a=ext(out,PT,-PT).transform(PF[:3,:4]); rim=ext(out-out.offset(-PT,JR,2,24)-rect2(PW-2*PT,20,0,(PW/2,0)),10,-10).transform(PF[:3,:4])
    fl=ext(poly2([(0,0),(0,-PH),(PW,-PH),(PW,0)],0)-poly2([(-1,-PH-1),(4,-PH-1),(-1,-PH+4)],0)-poly2([(PW+1,-PH-1),(PW+1,-PH+4),(PW-4,-PH-1)],0),PT,-PT).transform(LF[:3,:4])
    sd=union([box(PT,PH+1,10,(x,-PH,-10),'lll') for x in(0,PW-PT)]).transform(LF[:3,:4])
    s=union(a^big_(-1),rim,fl,sd); s=diff(s,above(PF),above(LF))
    fr=ext(rect2(26*12+12,37,7)-rect2(26*12+.4,26.4,1.5),2.6,-.1).transform((P((LA[0]+LB[0])/2,(LA[1]+LB[1])/2,la))[:3,:4])
    lb=ext(rect2(55,36,3)-rect2(50,31,2),1.1,-.1).transform(P(161,20)[:3,:4]); s=union(s,fr,lb)
    c=[tf(cyl(d,40,-20,n=64),T) for d,T in((cut(tc),TT),(cut(sp),TS),(cut(CP['case']),TC))]; w=rock('light').info['cut']
    c+=[ext(rect2(w[0]+.4,w[1]+.4,1),30,-15).transform(key(i,j)[:3,:4]) for i,j in[(q[0],q[1]) for q in SW]+FREE]
    lc=pl[25].info['cut']; c+=[ext(rect2(lc[0]+.4,lc[1]+.4,1),30,-15).transform(T[:3,:4]) for T in LMP]+[ext(rect2(21.8,21.8,1),30,-15).transform(L(*SQ)[:3,:4])]
    c+=[tf(cyl(18.6,30,-15,n=24),L(*KN)),ext(rect2(w[1]+1.6,w[0]+1.6,1),30,-15).transform(L(*HZ)[:3,:4])]
    c+=[tf(union(cyl(5.6,20,-10,n=16),cyl(5.4,2.4,-2.4,10.2,n=20),cyl(10.2,5,-.01,n=20)),T) for T in S65]+[tf(ext(rect2(NQ['y'][1]-NQ['y'][0],400,8,(sum(NQ['y'])/2,NQ['z']-200)),40,925),PLANES['yz'])]      # последний — вырез под лоток кожуха и кронштейн рулевой колонки рис. 39
    return diff(s,c)
def big_(s): return box(3000,3000,3000,(0,0,-1),'ccl').translate((0,0,0)) if s>0 else box(4000,4000,4000,(0,0,-1000),'ccl')
def above(T):
    """всё перед лицевой плоскостью, но только со своей стороны сгиба"""
    return tf(box(1200,400,60,(-200,2 if T is PF else -402,.0),'lll'),T)
pl={r:elec.pilot_lamp(c,i) for r,c,i in LM}
def seatlamp(p):
    """гнездо бесцокольной лампы А12-1,2 в патроне"""
    return Part([(diff(m,cyl(5.7,10,-22.2,n=16)) if k=='plastic_black' else m,k) for m,k in p.bodies],low=p.low,**p.info)
pl={r:seatlamp(p) for r,p in pl.items()}; pn=panel()
n_=nP; ex=lambda d,q=None: tuple((n_ if q is None else q)*d)
F.add(3,Part(pn,'plastic_black'))
F.add(16,tc,TT,ex=ex(45)); F.add(18,sp,TS,ex=ex(45)); F.add(19,CP['case'],TC,ex=ex(45))
for r,k,d in((24,'air',120),(20,'fuel',60),(21,'oil',60),(22,'temp',60),(23,'battery',60)): F.add(r,CP[k],TC,ex=ex(45+d*.4))
for r,c,i in LM: j=[q[0] for q in LM].index(r); F.add(r,pl[r],LMP[j],ex=ex(28))
wb=elec.bulb('А12-1,2'); F.add(48,wb,[T@Tr(0,0,-21.9) for T in LMP],ex=ex(-120)); 
F.add(47,bl,[TT@B0(tc,*tlit[0],DT)]+[TS@B0(sp,*q,dS) for q in slit]+[TC@B0(CP,*clit[0],DC)],ex=ex(-150))
G={}
for i,j,r,ic in SW: G.setdefault((r,ic),[]).append(key(i,j))
for (r,ic),T in G.items(): F.add(r,rock(ic),T,ex=ex(28))
# ════════ передняя полка: аварийная сигнализация, аварийный выключатель с рамкой и фиксатором ════════
kb=elec.knob_switch(21,'hazard',h=24); F.add(11,kb,L(*KN)@Tr(0,0,.05),ex=ex(40,nL))
hz=elec.rocker_switch('hazard',key='red',lamp=None); TZ=L(*HZ)@Tr(0,0,2.05)@Rz(-90); F.add(13,hz,TZ,ex=ex(45,nL))
wc=hz.info['cut']; fr12=diff(union(ext(rect2(64,38,4),2.0),ext(rect2(64,38,4)-rect2(57.6,33.6,3),3.4)),ext(rect2(wc[1]+.3,wc[0]+.3,1),30,-15)); fr12=Part(fr12,'plastic_black'); F.add(14,fr12,L(*HZ),ex=ex(15,nL))
def fixer():
    """фиксатор аварийного выключателя: скоба поверх нажатой половины клавиши, лапки за рамку, язычок для пломбы"""
    h=8.6; a=strip2([(-19.9,.2),(-19.9,h),(19.9,h),(19.9,.2)],1.2,2.2); s=tf(ext(a,9,-4.5),frame((0,0,0),(1,0,0),(0,1,0))); s=union(s,box(5,16,1.2,(0,0,h+.55),'ccl'),box(10.4,5,1.2,(3.6,16.4,h-.6),'lcl')); s=union(s,[box(9,4.9,1.2,(0,sg*21.5,.1),'ccl') for sg in(-1,1)])
    return diff(s,cyl(2.2,9,h-4,n=10).translate((11.6,16.4,0)),ext(slot2(8,2.2,90,(0,-10)),9,h-4))
fx=fixer(); F.add(12,Part(fx,'steel_bright'),L(HZ[0]+12.5,HZ[1]),ex=ex(85,nL))
# ════════ винты ════════
F.add(4,F.P(4,drive='slot'),[T@Tr(0,0,.0) for T in S65],ex=[(0,0,105)]*3+[ex(100,nL)]*3)
# ════════ гибкий вал спидометра (строка 46) ════════
TG=port(24,'привод спидометра',F.base)[0]; TV=TS@Tr(0,0,-dS-15)@Rx(180)                                                # торец штуцера спидометра, +Z назад
v0=TV[:3,3]-TV[:3,2]*11.4; g0=TG[:3,3]-TG[:3,2]*8.5; e0=v0+TV[:3,2]*26; g1=g0+TG[:3,2]*64
WAY=[(1085,808,1512),(1083,824,1486),(1078,850,1380),(1070,880,1200),(1064,868,1060),(1046,861,1003),(1012,876,928),(850,682,916),(700,590,893),(10,590,888),(-50,440,882),(-125,348,841),(-190,190,840),(-235,160,838),(-340,130,830),(-468,69,820)]      # топливные трубки слева от двигателя (Z 795…816) пересекает сверху, шланг сцепления 22.035 обходит с внутренней стороны
path=np.vstack([v0,e0,*[A(q) for q in WAY],g1,g0]); fs=elec.flex_shaft(path,D=9,nut=(27,19),r=90,tip=9)
def nutlug(p,d):
    """ушко гайки под пломбировочную проволоку; p — торец гайки, d — наружу"""
    return tf(diff(box(4,6,6,(0,12.2,-14),'clc'),tf(cyl(1.8,20,-10,n=10),frame((0,15.9,-14),(1,0,0)))),frame(p,d,(1,0,0)))
dv,dg=unit(v0-e0),unit(g0-g1); ck=[tf(cyl(17.0,14,-11.7,n=24)-cyl(6.5,40,-20,n=12),frame(p,d,(1,0,0))) for p,d in((v0,dv),(g0,dg))]
gear=placed(24,[77])[0][2] if ports(24) else Manifold(); tip2=lambda a: tf(box(2.7,2.7,16.5,(0,0,8),'ccl'),frame(g0,dg,(1,0,0))@Rz(a)); at_=min(range(0,90,5),key=lambda a: (tip2(a)^gear).volume())      # поворот квадрата — по гнезду шестерни
_q=lambda nm: [k for _,k in fs.bodies if k.sub==nm]; _n,_t=_q('Гайка накидная'),_q('Трос')
fs=Part([(diff(m,ck) if k=='zinc_white' else m,k) for m,k in fs.bodies]+[(nutlug(v0,dv),_n[0]),(nutlug(g0,dg),_n[-1]),(tip2(at_),_t[-1])],low=fs.low,**fs.info)      # у КПП квадрат троса длиннее: достаёт до гнезда ведомой шестерни
F.add(46,fs,ex=(-120,-150,420))
F.skip(1,'ASM',of=[3,4,*[q[2] for q in SW][:1],11,12,13,14,16,18,19,25,48]); F.skip(49,'ASM',of=['66.001','67.001','60.001','63.001']); F.skip(51,'ASM',of=['66.001','67.001','60.001','63.001']); F.skip(53,'ASM',of=['66.001','67.001','60.001','63.001'])
# ════════ порты ════════
F.port('спидометр вал',[TV,TG],'0 — штуцер М18×1,5 спидометра (+Z назад), 1 — штуцер привода на КПП; вал ГВ300 между ними',d=18,P=1.5)
C=[]; N=[]
def plug(nm,T,p,k='plug'): C.append(T@p.info[k]); N.append(nm)
plug('16 тахометр',TT,tc); plug('18 спидометр',TS@frame((0,0,0),(0,0,1)),sp); plug('19 комбинация 6-конт.',TC,CP['case']); plug('19 комбинация 4-конт.',TC,CP['case'],'plug2')
for i,j,r,ic in SW: plug(f'{r} {ic}',key(i,j),rock(ic))
for (r,c,i),T in zip(LM,LMP): plug(f'{r} лампа {i}',T,pl[r])
plug('11 аварийная сигнализация',L(*KN),kb); plug('13 аварийный выключатель',TZ,hz)
F.port('разъемы',C,'выводы приборов сзади щитка, +Z навстречу колодке; порядок — names',names=N)
air=[TC@Tr(x*70,.23*70,-DC-18.4)@Rx(180) for x in(-.16,.16)]; F.port('манометр штуцеры',air,'штуцеры М12×1,5 двухстрелочного манометра (два контура), +Z назад',d=12,P=1.5)
F.port('выключатели свободные',[key(*q) for q in FREE]+[L(*SQ)],'0,1 — окна под клавиши 26×50 (диагностика АБС 51.102, подогрев 51.106); 2 — окно 21,8×21,8 под контрольную лампу 24×24 (51.107); +Z к водителю, верх — +Y',cut=(20.8,44.4))
F.port('лампы подсветки',[TT@B0(tc,*tlit[0],DT)@Rx(180)]+[TS@B0(sp,*q,dS)@Rx(180) for q in slit]+[TC@B0(CP,*clit[0],DC)@Rx(180)],'патроны ламп АМН 12-3, +Z назад')
F.notes+=['Рис. 58: расположение приборов, ламп и клавиш снято с чертежа (развёрнуто на плоскость панели 723×235 мм)','Рис. 58: на чертеже места поз. 4 и 13 и вторая клавиша дверей для 32053-07 не комплектуются — оставлены окна под выключатели рис. 51; выключатель подогревателя (строка 45) поставлен на место поз. 34','Рис. 58: патроны ламп подсветки: тахометр 1, спидометр 2, комбинация 1','Рис. 58: трасса гибкого вала — от спидометра между поясом передка и мотором стеклоочистителя, вниз за панелью 65.006, под полик водителя и над левым лонжероном к приводу на КПП; у спидометра изгиб радиусом ≈35 мм — места больше нет','Рис. 58: щиток стоит на 105 мм впереди прежнего места, лицо приборной полки X=945, наклон 52°; в нижней полке — вырез 94 мм, в который входят лоток кожуха руля и кронштейн колонки рис. 39 (на чертеже нижняя полка сплошная); средний нижний винт сдвинут правее выреза']
F.notes+=['Рис. 58: гибкий вал проложен с зазором не меньше 1 мм ко всем деталям (в основном 5 мм и больше); топливные трубки рис. 9 пересекает сверху, шланг сцепления рис. 22 обходит со стороны двигателя']
F.view=[dict(dir='216,42',ex=1.0,only=','.join(str(r) for r in(*range(3,49),) if r!=46 and f'58.{r:03d}' in F.rows and F.rows[f'58.{r:03d}']['q']),crop=(0,.05,1,1)),dict(dir='216,31',ex=0,only='46',crop=(.55,0,1,.25))]
F.save()
