"""Рис. 2 — блок цилиндров Д-245: гильзы, крышки коренных опор, опора картера, сальники, щит и крышка распределения, задний лист,
передняя опора двигателя, маслозаливная горловина, щуп. Оси — двигателя (ENGINE): x вперёд, y влево, z вверх, начало на оси коленвала."""
import sys,os; sys.path.insert(0,os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from registry import *; from registry import HERE; from rot import *; from hyd import *; import hyd,inspect; from sdf import *; from layout import *
F=Fig(2); F.base=ENGINE; TMP=os.path.join(HERE,'tmp','blok'); os.makedirs(TMP,exist_ok=True)
#[размеры
X0,X1=BLOCK['x0'],BLOCK['x1']; ZD,ZP=BLOCK['deck'],BLOCK['pan']; CX=CYL; YZ=PLANES['yz']; G31=.8; G51=.8; G16=.8; G14=.8
XS0=X1+G31; XS1=XS0+8.0; XC=XS1+G51; XW=402.5; XB=412.5; XL0=X0-G16; XL1=FLYW['plate'][1]      # щит, плоскость крышки распределения, её передняя стенка и торец прилива; лист задний
MB=[(280.,44.),(140.,44.),(0.,44.),(-140.,44.),(-273.,34.)]; DM=81.0; CB=57.0                    # коренные опоры: центр, ширина; расточка под вкладыши; болты крышек ±y
MT=3/math.cos(math.radians(19.76))                                                               # торцовый модуль привода
ID=np.array(IDLER); HP=np.array(PUMP_AX); PS=np.array(STEER_PUMP_AX); WP=np.array(PULLEY['pump'][0])      # оси (y,z): промежуточная z=44, ТНВД z=36 (слева), привод насоса ГУР z=18 (справа, от распредвала), водяной насос
GAL=(79.,128.); GR=(-131.,12.); TPX=[c+s*27 for c in CX for s in(1,-1)]; TT=(0.,1.)                      # главная масляная магистраль (слева), напорный канал от насоса к фильтру (справа понизу); толкатели: x, ось вертикальна (y,z)
HB=[(280,-60),(140,-62),(0,-62),(-140,-62),(-280,-60),(210,-100),(70,-100),(-70,-100),(-210,-100),(280,60),(0,60),(-280,60),(177,84),(103,84),(-103,84),(-177,84)]      # болты головки: 12 длинных, 4 коротких
PB=[-296.,-250.,-175.,-107.,-35.,35.,107.,175.,252.]; PBC=[338.,386.]; YB=149.0; YR=160.0         # болты поддона: на блоке, на крышке распределения; полуширина ряда и фланца
P34=[(-92,22),(82,22),(-104,50),(-16,165)]; P44=[(120,16),(-120,16)]; P50=(-24.,187.); P49=(46.,187.); D20=[(104,16),(-55,190)]; D28=(110.,38.)      # крепёж щита и крышки, штифты
PWP=[(57,WP[1]-10),(-57,WP[1]-10),(0,WP[1]+58)]; PHP=[tuple(HP+73*np.array([math.cos(math.radians(a)),math.sin(math.radians(a))])) for a in(52,128,232,308)]; PPS=[tuple(PS+np.array(d)) for d in((-66.,38.),(33.,54.),(18.,-55.))]
PGN=[(-226,148),(-257,145),(-260,120)]; PCT=[(CAM[0]+47,CAM[1]-12),(CAM[0]+47,CAM[1]+12)]; PIP=[(ID[0]+36,ID[1]-12.5),(ID[0]+36,ID[1]+12.5)]; PAD=(346.,150.,226.); PCM=[(302,80.),(302,220.),(390,220.),(390,80.)]; HOV=10.0
RS=85.0; RA=97.0; RH=100.0; ST=np.array([198.5,113.7]); PST=[tuple(ST+65*np.array([math.cos(math.radians(a)),math.sin(math.radians(a))])) for a in(62,118,270)]      # радиусы под уплотнения поддона (спереди, сзади), корпус сальника; стартер
BM12=[(134,22),(-117,34),(104,88),(-118,86),(46,199),(-46,199),(0,150)]; D17=[(112,14),(-112,10)]; PBH=[(80,232),(-80,232),(250,165),(258,98),(234,-122),(-234,-122),(-237,30)]      # к картеру маховика — по рис. 21
CCl=[(160,-3),(160,14),(151,20),(150,38),(138,62),(118,98),(96,128),(80,150),(40,160)]; CCr=[(-160,-3),(-160,14),(-138,20),(-130,34),(-130,146),(-108,172),(-40,180)]      # картер по разрезу Д-245: слева полка и уступ, справа отвесная стенка камеры распредвала
TKD=(36.,-138.,60.); OFP=(-238.,-132.,118.); OFB=(54.,46.); NK=(-112.,-128.,170.7); NKn=unit((0,-.6,.8)); COCK=(-210.,-120.,212.); DS=(-165.4,-137.,48.); DSn=unit((0,-.4,.9165)); TKP=(-143.,-137.,78.); EY=(256.,-116.,306.); PL70=(-86.,292.); GST=(250.,-118.,203.); YOV=108.0; XF=307.     # слив ТКР, фильтр, горловина, кран, щуп, подвод масла ТКР, рым, пробка, площадки фильтра топлива и передней опоры
#]размеры
with open(os.path.abspath(__file__),encoding='utf-8') as _f: CONST=_f.read().split('#[размеры')[1].split('#]размеры')[0]
Xf=lambda x,y=0,z=0: frame((x,y,z),(1,0,0),(0,1,0)); Xb=lambda x,y=0,z=0: frame((x,y,z),(-1,0,0),(0,1,0))      # рамки: +Z вперёд / назад
px=lambda c,x0,x1,r=0,rb=0: sprism(c,x1-x0,0,r=r,rb=rb).tf(Tr(x0,0,0)@YZ)                          # поле: призма вдоль X по контуру (y,z)
cxs=lambda d,x0,x1,y=0,z=0,r=0: scyl(d,x1-x0,0,r=r).tf(Xf(x0,y,z)); ex_=lambda c,x0,x1: tf(ext(c,x1-x0),Tr(x0,0,0)@YZ); cx_=lambda d,x0,x1,y=0,z=0,n=None: tf(cyl(d,x1-x0,n=n),Xf(x0,y,z))
u2=lambda *a: CrossSection.batch_boolean([x for y in a for x in (y if isinstance(y,list) else [y])],OpType.Add); holes2=lambda P,d: u2([circ2(d,p,n=20) for p in P]); fil=lambda c,r: c.offset(r,JoinType.Round,2,32).offset(-r,JoinType.Round,2,32)
def cast_(name,fn,**kw):
    """отливка с запоминанием в tmp/blok (ключ — текст функции и размеры)"""
    f=os.path.join(TMP,name+'_'+hashlib.md5((CONST+inspect.getsource(fn)+repr(kw)).encode()).hexdigest()[:10]+'.npz')
    if os.path.exists(f):
        with np.load(f) as d: return Manifold(Mesh(d['V'],d['F']))
    m=fn().cast(**kw); V,T=mesh_vf(m); [os.remove(os.path.join(TMP,q)) for q in os.listdir(TMP) if q.startswith(name+'_') and q.endswith('.npz')]; np.savez(f,V=V,F=T); return m
# ═════════ контуры в плоскости (y,z) ═════════
CC=poly2(CCl+CCr[::-1]); CHR=poly2([(-108,140),(63,140),(63,345),(-108,345)],5)                  # картер; тело над картером (справа — полость штанг, слева — до оси водяной рубашки)
NIP=poly2([(88,64),(88,112),(94,117),(94,220),(260,220),(260,64)],4)                          # ниша переднего торца блока под нижнее внутреннее ухо фланца ТНВД (на чертеже торец слева отвесный)
CAV=fil(u2(circ2(125,HP),circ2(129,CAM),circ2(153,ID),circ2(74,PS),circ2(112),poly2([(-100,-20),(90,-20),(90,40),(100,70),(100,168.5),(-88,168.5),(-190,130),(-190,95),(-142,95),(-122,62),(-100,34)])),6)      # полость крышки распределения (шестерни); у оси коленвала — под шестерню привода маслонасоса Ø101,6
CAVF=u2(circ2(125,HP),circ2(129,CAM),circ2(153,ID),circ2(112),poly2([(-100,28),(90,28),(100,70),(100,168.5),(-88,168.5),(-140,95)]))      # передняя часть полости: без горба насоса ГУР и без низа вокруг носка
WALL=fil(CAVF,6).offset(6.5,JoinType.Round,2,48); EAR=poly2([(-273,104),(-273,162),(-250,168),(-206,152),(-222,126),(-246,104)],8)
FLG=u2(circ2(2*78,HP),[circ2(26,p) for p in PHP],poly2([(-272,79),(-272,152),(-250,171),(-192,180),(-150,186),(-122,200),(-100,208),(84,202),(108,217),(200,217),(222,190),(222,104),(205,76),(160,56),(131,40),(131,26),(160,14),(160,0),(-160,0),(-160,14),(-149,28),(-155,50),(-181,66)],7))
FLG=fil(FLG,8)-rect2(2*YR+99,60,0,(0,ZP-30))                                                      # фланец крышки распределения = наружный контур щита (чертёж рис. 2)
MOUTH=fil(poly2([(-70,-9),(-70,34),(-58,58),(58,58),(70,34),(70,-9)],24),6)                      # окно щита над носком коленвала
SHEET=fil(u2(circ2(458),rect2(204,66,6,(-9.5,213)),poly2([(100,182),(252,182),(277,150),(277,98),(246,40),(246,-139),(172,-170),(0,-100),(0,100)],14),poly2([(-232,60),(-246,40),(-246,-139),(-172,-170),(0,-60),(-100,60)],10)),6)      # лист задний — по переднему фланцу картера маховика (рис. 21)
# ═════════ блок цилиндров ═════════
BAY=poly2([(-123,-9),(143,-9),(143,34),(131,59),(111,93),(96,110),(60,112),(-58,112),(-58,151),(-106,151),(-123,142)],5)      # отсек картера между перегородками, справа — камера распредвала
def block():
    """литьё блока: рубашки «волнами», верхняя плита, полка картера с рёбрами, туннель распредвала и штанговая полость справа, перегородки с постелями"""
    k=5; deck=sprism(rect2(X1-X0,YOV+116,24,((X0+X1)/2,(YOV-116)/2)),26,339); band=sunion(px(poly2([(-84,262),(63,262),(63,345),(-84,345)],6),-296,297,8,8),px(poly2([(40,287),(84,287),(YOV-3,299),(YOV-3,345),(40,345)],5),X0+3,X1-3,4,4))      # слева под плитой — ровный пояс рубашки, на всю длину блока (чертёж рис. 2, разрез Д-245)
    bul=[scyl(160,345-208,208,r=5).mv(c) for c in CX]; bar=[scyl(141,150,72).mv(c) for c in CX]; case=px(CC,X0,X1); gal=px(poly2([(-108,150),(-50,150),(-50,345),(-108,345)],5),X0+3,300,5,5)
    fp=px(u2(CC,CHR,circ2(116,WP)^rect2(190,300,0,(0,200))),288,X1); rp=px(u2(CC,rect2(122,300,8,(0,195)),circ2(46,BM12[2]),circ2(32,GAL)),X0,-287)
    ribs=[px(poly2([(92,118),(104,127),(135,82),(122,76)]),x-4,x+4) for x in(222,115,8,-99,-206)]+[px(poly2([(60,138),(82,138),(82,186),(77.5,214),(60,214)]),c-4.5,c+4.5) for c in CX]+[px(poly2([(-124,4),(-156,4),(-156,17),(-140,40),(-134,96),(-124,96)]),x-5,x+5) for x in(235,160,100,-60)]+[px(poly2([(-102,334),(-113,334),(-116,200),(-131,152),(-124,140),(-102,170)]),x-4.5,x+4.5) for x in(140,0,-178)]
    Yl=lambda x,y,z: frame((x,y,z),(0,1,0),(1,0,0)); Yr=lambda x,y,z: frame((x,y,z),(0,-1,0),(1,0,0))
    pads=[sprism(flange_outline([(0,-24),(0,24)],24,body=44,hull=True),30,-28,r=1).tf(Yl(x,YOV+1.5,301)) for x in(48,-48)]                                        # овальные площадки слева под верхней плитой
    pads+=[sprism(flange_outline([(-45,-30),(45,30)],27,body=60,hull=True),22,-20,r=1).tf(Yl(-244,YOV+4,299)),sprism(rect2(86,82,13),14,-12,r=1).tf(Yr(*TKD))]      # наклонный фланец сзади слева, площадка слива ТКР справа
    pads+=[sunion(scyl(29,20,-16,r=1),scone(40,29,12,-22)).tf(Yl(270,150,44)),scyl(28,16,-14,r=1).tf(Yr(*TKP)),scyl(27,20,-18,r=1).tf(Yr(*GST))]                                                                                # отводы масла: к компрессору слева, к ТКР справа
    pads+=[sprism(rect2(132,116,12),16,-14,r=1).tf(Yr(*OFP)),sprism(flange_outline([(-32,0),(32,0)],23,body=48,hull=True),24,-22,r=1).tf(frame(NK,NKn,(1,0,0))),scyl(28,22,-20,r=1).tf(Yr(*COCK)),scyl(28,26,-24,r=1).tf(frame(DS,DSn,(1,0,0))),cxs(27,-246,156,*GR,r=8),px(poly2([(-122,8),(-142,8),(-142,30),(-131,55),(-122,55)]),OFP[0]+1,OFP[0]+27,r=3),scyl(32,20,-18,r=1).tf(Yr(*EY))]
    waist=px(rect2(104,196,6,(0,212)),X0+2,X1-2)      # стенки рубашки в перемычках между цилиндрами и у торцов
    o=sunion(deck,band,waist,*bul,*bar,case,gal,fp,rp,*ribs,*pads,cxs(30,X0,X1,*GAL),k=k)
    water=[scyl(144,126,213).mv(c) for c in CX]+[sbox(556,76,126,6,at=(-2,0,206)),sbox(22,92,130,6,at=(281,0,196)),*[sbox(a,24,34,5,at=(x,88,309)) for x,a in((140,30),(0,150),(-140,30))]]; pg=sdiff(sbox(575,26,130,8,at=(3.5,-88,205)),*[scyl(159,200,200).mv(c) for c in CX])
    crank=[sunion(px(243,a,b),scyl(132,100,50).mv(c),px(BAY,a,b),k=6) for (a,b),c in zip(((149,285),(9,131),(-131,-9),(-287,-149)),CX)]
    b=o.core(*water,pg,*crank).bake()
    sad=[sunion(cxs(118,x-w/2,x+w/2),sbox(w,196,36 if x>-200 else 52,4,at=(x,0,-14 if x>-200 else -20)),*[scyl(33,66,-14,r=3).mv(x,q*CB) for q in(1,-1)],k=5) for x,w in MB]; sad=[sinter(q,sbox(80,220,90,0,at=(x,0,-14 if x>-200 else -20))) for q,(x,_) in zip(sad,MB)]
    ins=[cxs(26,272,291,q*57,WP[1]-10) for q in(1,-1)]+[scyl(24,20,-19).tf(Yr(OFP[0]+a*OFB[0],OFP[1],OFP[2]+b*OFB[1])) for a in(1,-1) for b in(1,-1)]+[sbox(130,27,24,4,at=(OFP[0],-119.5,150))]+[scyl(17,20,-18.5).tf(Yr(TKD[0]+a*31,TKD[1],TKD[2]+b*31)) for a in(1,-1) for b in(1,-1)]+[scyl(27,115,226).mv(x,y+1) for x,y in HB if y<-90]+[cxs(64,262,X1,*ID),cxs(30,286,X1,*PIP[0]),cxs(30,286,X1,*PIP[1]),sprism(slot2(54,18,128),24,-3,r=2).tf(Tr(140,-97,0))]      # стойки болтов в штанговой полости, бобышки фильтра, прилив пальца промежуточной шестерни, прилив подвода масла из насоса (узкий: рядом щёки коленвала)
    ins+=[px(CC.offset(-.5)^rect2(90,100,0,(119,104)),268,X1-1)]+[cxs(82,a,b,*CAM) for a,b in((264,X1),(126,154),(-14,14),(-154,-126),(X0,-277))]+[stube([(OFP[0]+14,-119,88),(OFP[0]+14,-121,50)],25,flat=False),stube([(276,79,128),(276,141,46)],22,flat=False),scyl(24,34,-32).tf(Yr(COCK[0],-104,COCK[2])),stube([(TKP[0],-126,TKP[2]),(TKP[0],-70,TKP[2])],22,flat=False)]      # опоры распредвала; каналы фильтра, компрессора, крана и ТКР
    return sunion(b,*sad,*ins,k=4)
def lattice():
    """диагональная решётка рёбер на левой стенке картера (между фланцем и магистралью)"""
    L=[]; d=57.0; h=78.0; w=7.0; dn=unit((0,-.429,.903)); n=unit((0,.903,.429))
    for i in range(-2,12):
        x=-300+d*i; L+=[strip2([(x,0),(x+d*.96,h)],w),strip2([(x+d*.96,0),(x,h)],w)]
    c=u2(L)^rect2(536,h-4,0,(-28,h/2)); T=np.eye(4); T[:3,0]=(1,0,0); T[:3,1]=dn; T[:3,2]=np.cross(T[:3,0],T[:3,1]); T[:3,3]=(0,151.,30.); q=1 if T[1,2]>0 else -1      # плоскость уступа картера: x вдоль блока, y — вверх по стенке
    return tf(ext(c,10,-4.5 if q>0 else -5.5),T)
B=cast_('block',block,res=3.4)+lattice()
t10,t12,t8,t16=8.95,10.75,7.1,14.6                                                              # отверстия под резьбу (диаметр по впадинам винта)
hx=lambda P,d,x0,x1,n=16: [cx_(d,x0,x1,*p,n=n) for p in P]
cut=[box(900,600,200,at=(0,0,ZD),a='ccl'),box(900,600,200,at=(0,0,ZP),a='cch'),box(100,700,900,at=(X1,0,100),a='lcc'),box(100,700,900,at=(X0,0,100),a='hcc')]      # плоскости разъёмов
for c in CX: cut+=[tf(rev([(0,ZD+1),(68,ZD+1),(67.1,ZD-.4),(67.1,ZD-8.9),(63.7,ZD-8.9),(63.7,300),(0,300)],96),Tr(c)),tf(rev([(0,90),(61,90),(61,159.6),(65.6,159.6),(65.6,165.8),(61,165.8),(61,177.6),(65.6,177.6),(65.6,183.8),(61,183.8),(61,195),(63.6,199),(63.6,216),(0,216)],96),Tr(c))]      # гильзы: бурт, верхний и нижний пояс, канавки колец
cut+=[cx_(DM,-289,X1+1,n=96),cx_(148,X0-1,-288.5),cx_(60,X0-1,X1+1,*CAM,n=96),cx_(62.4,X0-1,X0+7,*CAM),cx_(68,X1-3.6,X1+1,*CAM),cx_(16,X0-1,X1+1,*GAL,n=24),cx_(21.6,X1-15,X1+1,*GAL),cx_(21.6,X0-1,X0+15,*GAL),cx_(45,262,X1+1,*ID),cx_(80,280,X1+1,*WP)]
for x,w in MB: cut+=[box(w+.1 if x<270 else 48.1,144.1,80,at=(x if x<270 else x+2,0,0),a='cch'),*[cyl(17,9,-1,n=18).translate((x,s*CB,0)) for s in(1,-1)],*[cyl(t16,47,0,n=18).translate((x,s*CB,0)) for s in(1,-1)]]      # замки и болты крышек коренных опор
cut+=[ring_ for x in(MB[4][0]-MB[4][1]/2,) for ring_ in[cx_(103,x-.01,x+2.6),cx_(103,x+MB[4][1]-2.6,x+MB[4][1]+.01)]]                                         # выточки под упорные полукольца пятой опоры
TABX=lambda x: x+(13. if x!=MB[4][0] else 8.3)      # замок вкладыша рис. 4: середина усика по x
cut+=[box(5.4,2.4,4,at=(TABX(x),-DM/2-1.3,-.01),a='cll') for x,_ in MB]                                               # пазы постелей под усики вкладышей
for x,_ in MB: T,L=along((x,GAL[0],GAL[1]),(x,0,0)); cut.append(tf(cyl(8,L-20,n=12),T)); T,L=along((x,0,0),(x,*CAM)); cut.append(tf(cyl(7,L-31,39,n=12),T)) if x!=MB[4][0] else None      # каналы: магистраль → коренные → распредвал
for x in TPX: T=frame((x,CAM[0],CAM[1]),(0,*TT),(1,0,0)); cut+=[tf(cyl(25,60,30,n=24),T),tf(cyl(20,80,ZD-CAM[1]-70,n=18),T)]                                            # толкатели и проход штанг
cut+=[cyl(17,6,ZD-6,n=18).translate((x,y,0)) for x,y in HB]+[cyl(t16,54,ZD-54,n=18).translate((x,y,0)) for x,y in HB]
cut+=[cyl(10,60,ZD-40,n=12).translate((x,s*36,0)) for x in(140,0,-140) for s in(1,-1)]+[cyl(10,60,ZD-40,n=12).translate((x,y,0)) for x,y in((283,30),(283,-32),(-283,30),(-283,-30))]      # проход жидкости в головку
PH6=[(293.,-4.),(-295.,-4.)]; cut+=[cyl(10,40,ZD-11,n=16).translate((x,y,0)) for x,y in PH6]+[cyl(8,60,ZD-60,n=12).translate((-292,-100,0))]
cut+=hx(P34,t10,X1-15,X1+1)+hx(P44,t10,X1-20,X1+1)+hx([P50,P49],t10,X1-17,X1+1)+hx(D20,8,X1-6.2,X1+1)+hx([D28],12,X1-15.4,X1+1)+hx(PCT,t10,X1-20,X1+1)+hx(PIP,t8,X1-16,X1+1)+hx(PWP,t10,X1-26,X1+1)

cut+=[cyl(t8,16,ZP-1,n=12).translate((x,s*YB,0)) for x in PB for s in(1,-1)]+hx(BM12,t12,X0-1,X0+23)+hx(D17,12,X0-1,X0+15)
AB=[(85.5*math.cos(math.radians(a)),85.5*math.sin(math.radians(a))) for a in(22.5,67.5,112.5,157.5,-22.5,-67.5,-112.5,-157.5)]; cut+=hx(AB[:4],t10,X0-1,X0+18)
FT=[(-270.,85.5),(-270.,-85.5)]; FD=[(-286.,85.5),(-286.,-85.5)]; cut+=[cyl(t12,25,-1,n=16).translate((x,y,0)) for x,y in FT]+[cyl(8,12,-1,n=12).translate((x,y,0)) for x,y in FD]      # отверстия опоры картера
cut+=[tf(tube(250,126,3.6,n=72),Xf(-257.6)),*[tf(tube(250,126,3.6,n=72),Xf(q)) for q in(256.,20.8,-24.4)]]      # у крайних и средней опор — место для стопорной пластины противовеса
cut+=[cx_(32,X0-1,X0+17,*PBH[1],n=28),box(18,60,32,at=(X0-1,PBH[1][0],PBH[1][1]),a='lhc')]      # выемка сзади справа, открытая вбок: гайка верхнего правого болта картера маховика и ключ
PJ=[(c-55 if c>-200 else -264.,26.) for c in CX]; cut+=[cyl(8,40,38,n=12).translate((x,y,0)) for x,y in PJ]                                               # форсунки охлаждения поршней
OUT=(140.,-97.,0.); cut+=[cyl(14,15,-1,n=20).translate((OUT[0],OUT[1],0)),tf(cyl(13,46,n=16),along((140,-90,GR[1]),(140,-131,GR[1]))[0])]
_o=18*np.array([math.cos(math.radians(128)),math.sin(math.radians(128))]); OUTB=[(OUT[0]+s*_o[0],OUT[1]+s*_o[1]) for s in(1,-1)]; cut+=[cyl(t8,17,OUT[2]-1,n=14).translate((x,y,0)) for x,y in OUTB]
Yl=lambda x,y,z: frame((x,y,z),(0,1,0),(1,0,0)); Yr=lambda x,y,z: frame((x,y,z),(0,-1,0),(1,0,0)); mill=lambda T,D,h=30: tf(cyl(D,h),T)
OV=[Yl(x,YOV,301+s*24) for x in(48,-48) for s in(1,-1)]; IFL=[Yl(-244+s*45,YOV+3,299-s*30) for s in(1,-1)]; TK=[Yr(TKD[0]+a*31,TKD[1],TKD[2]+b*31) for a in(1,-1) for b in(1,-1)]; OF=[Yr(OFP[0]+a*OFB[0],OFP[1],OFP[2]+b*OFB[1]) for a in(1,-1) for b in(1,-1)]
OIL=[Yl(270,150,44),Yr(*TKP)]; NKT=frame(NK,NKn,(1,0,0)); NKB=[NKT@Tr(s*32) for s in(1,-1)]; CKT=Yr(*COCK)@Tr(0,0,1.5); DST=frame(DS,DSn,(1,0,0)); EYT=Yr(*EY)@Tr(0,0,1.5); PLT=Xf(X1,*PL70)
cut+=[mill(Yl(x,YOV,301),76) for x in(48,-48)]+[tf(ext(flange_outline([(-45,-30),(45,30)],27,body=60,hull=True).offset(2.5,JoinType.Round,2,24),30),Yl(-244,YOV+3,299))^box(300,400,200,at=(-244,0,338.5),a='cch'),tf(cyl(44,50,-45),Yl(-244,YOV+3,299)),tf(cyl(56,60,-34),Yr(*TKD)),box(110,40,100,at=(TKD[0],TKD[1],19),a='chl')]+[tf(cyl(t10,19,-18,n=16),T) for T in OV+IFL]+[tf(cyl(t8,17,-16,n=14),T) for T in TK]
cut+=[mill(Yr(*GST),34,20),tf(cyl(t10,17.5,-16.5,n=16),Yr(*GST))]+[mill(T,34,20) for T in OIL]+[tf(tf(fast.tap(14,1.5,17),Tr(0,0,-16)),T) for T in OIL]+[tf(cyl(8,L,n=12),T) for T,L in(along((276,79,128),(271,141,46)),along((-141,-56,TKP[2]),(TKP[0],-124,TKP[2])))]+[tf(box(136,120,20,a='ccl'),Yr(*OFP)),*[tf(cyl(t10,18.5,-17.5,n=16),T) for T in OF],tf(cyl(18,15,-14,n=20),Yr(OFP[0]+14,OFP[1],OFP[2]-34)),tf(cyl(10,76,n=14),along((OFP[0]+14,-121.5,OFP[2]-32),(OFP[0]+14,*GR))[0]),tf(cyl(18,15,-14,n=20),Yr(OFP[0]-20,OFP[1],OFP[2]+12)),*[tf(cyl(7,L+2,-1,n=12),T) for T,L in(along((OFP[0]-22,-120,OFP[2]+14),(-296,-113,158)),along((-296,-113,158),(-291.2,79,126)))],cx_(12,-238,144,*GR,n=16)]
cut+=[tf(ext(flange_outline([(-32,0),(32,0)],23,body=48,hull=True).offset(3,JoinType.Round,2,24),22),NKT),tf(cyl(32,23,-22),NKT),tf(cyl(24,40,-60,n=24),NKT),*[cyl(14,75,140,n=16).translate((c,CAM[0],0)) for c in CX],*[tf(cyl(t8,17,-16,n=14),T) for T in NKB],mill(CKT,36,20),tf(cyl(11.6,54,-53,n=16),CKT),tf(cyl(13,17,-16,n=16),CKT),mill(DST,34,20),tf(cyl(19.1,18,-17),DST),tf(cyl(12,85,-84,n=16),DST),mill(EYT,40,20),tf(cyl(t12,25,-24,n=16),EYT),tf(cyl(31.4,23,-22,d2=33.2),PLT),tf(cyl(26,31,-30),PLT)]
B=diff(B,cut+[ex_(NIP,285,X1+5)])
CUTP=[box(30,165,40,at=(XC+.5,PAD[1],PAD[2]-HOV-.2),a='hcl')]+[ex_(poly2(q,1.5),XC-29.5,XC+.5) for q in([(42,240),(42,203.4),(67,PAD[2]-HOV-16),(92.5,PAD[2]-HOV-16),(92.5,240)],[(207.5,240),(207.5,PAD[2]-HOV-16),(240,PAD[2]-HOV-16),(240,240)])]      # сквозные вырезы под гайки задних шпилек компрессора
CUTP+=[cx_(11,XS0-5,XC+5,*PGN[0]),cx_(13,XS0-5,XC+5,*PGN[2]),cx_(9,XS0-5,XC+5,*PGN[1])]
_q=B.decompose(); B=max(_q,key=lambda s:s.volume()); B=emboss(B,'240-1002015',frame((238,YOV-3,322),(0,1,0),(-1,0,0)),13,.9); B=max(B.decompose(),key=lambda s:s.volume())      # литая марка на левой стенке
if __name__=='__main__' and '--block' in sys.argv:
    from quick import show; print('блок',B.num_tri(),'кусков',len(_q),f'{time.time()-F.t0:.1f} с'); show([(B,'paint_engine')],'tmp/blok/b2.png','52,31;-128,31;52,-35;-60,-20',size=2400); show([(B,'paint_engine')],'tmp/blok/b2c.png','90,10;60,20',size=2400,cut='y=0'); sys.exit()
# ═════════ крышка распределения ═════════
ang=lambda c,r,A: [(float(c[0]+r*math.cos(math.radians(a))),float(c[1]+r*math.sin(math.radians(a)))) for a in A]
PC38=ang(HP,60,(90,210,330)); HTB=[(CAM[0]-25,CAM[1]+32),(CAM[0]-25,CAM[1]-32),(CAM[0]+37,CAM[1])]; P42=ang((0,0),58,(-130,-50)); P28=(0.,58.)
LUG=poly2([(96,97),(118,97),(122,86),(134,58),(118,48),(94,78)],4)                          # лапка внутри полости под нижний внутренний болт ТНВД (за ободом промежуточной шестерни)
def cover():
    """литьё крышки: фланец по контуру шестерён, стенка, купол распредвала с люком, малый купол шестерни насоса ГУР, прилив носка коленвала с площадкой опоры, окно против шестерни ТНВД, над ним площадка компрессора с окном, «ухо» генератора, проушины длинных болтов, рёбра"""
    NPO=poly2([(90,150),(214,150),(230,196),(230,214),(72,214),(72,192)],8); NPI=poly2([(98,150),(206,150),(206,240),(98,240)],6); fx=lambda p0,p1,h,t: rib((XW-1,*p0),(XW-1,*p1),h,t,up=(1,0,0))
    A=[px(FLG,XC-2,XC+12.4,r=1.5),px(u2(WALL,rect2(210,60,4,(-8.5,28)))^rect2(900,300,0,(0,149)),XC+4,XW,r=9),px(CrossSection.batch_hull([circ2(87,PS),circ2(80,(CAM[0]-26,CAM[1]))]),XC+4,367,r=8),cxs(2*RS,377,XW+1,r=2),cxs(148,396,XB+2,r=2),px(flange_outline(HTB,17,body=70,hull=True),396,410,r=2),px(flange_outline(PC38,23,body=118,r=14),396,410,r=2)]
    A+=[px(NPO,XC+2,XW-3,r=7),sbox(110,164,17,3,at=(PAD[0],PAD[1],PAD[2]-14.5)),*[px(poly2([(196,132),(214,140),(230,206),(230,216),(196,216)]),x-4,x+4) for x in(XC+4,342,366)],*[cxs(25,XC-2,XW+2,*PHP[i],r=2) for i in(0,3)],px(poly2([(178,86),(197,77),(206,96),(196,110)]),XC,XW-8)]
    A+=[s_ for p in P44 for s_ in(cxs(27,XC-2,364,*p,r=2),px(poly2([(math.copysign(80,p[0]),2),(p[0],2),(p[0],28),(math.copysign(80,p[0]),40)]),XC,360))]+[cxs(25,XC-2,350,*P50,r=2),px(EAR,XC-2,338,r=2),sbox(XW-XC+2,2*YR,17,4,at=((XC+XW)/2,0,ZP-2)),*[scyl(25,34,ZP-2,r=2).mv(PBC[1],s*YB) for s in(1,-1)]]
    gus=lambda y,z1,t=7: sprism(poly2([(XC+4,12),(XW-8,12),(XC+34,z1-14),(XC+20,z1),(XC+4,z1)]),t,-t/2).tf(frame((0,y,0),(0,-1,0),(1,0,0)))      # косынка над лапой
    A+=[gus(y,z) for y,z in((134,50),(-134,50))]+[rib((XC+8,y,z),(XC+76,y,z),h,6,up=(0,0,1)) for y,z,h in((-122,178,13),(-104,184,14),(-58,180,20),(12,171,33),(71.5,171,36))]      # рёбра лап и рёбра поверху
    A+=[fx(p,q,h,9) for p,q,h in(((-40,62),(-62,92),7),((58,50),(108,104),7),((78,24),(136,14),6),((-78,24),(-136,14),6),((-54,136),(-20,168),5),((0,70),(0,117),7),((-34,95),(0,117),7),((0,117),(62,117),7),((62,117),(98,108),7))]+[px(poly2([(-122,50),(-112,42),(-192,80),(-205,96)]),XC+4,346,r=2)]
    s=sunion(*A,k=4).core(px(CAV,XC-10,360,r=4),px(fil(u2(CAVF,circ2(112),rect2(190,60,0,(-5,10))),6),XC-10,377),px(fil(CAVF,6),370,395.5,r=7),px(NPI,322,393,r=5)).bake()
    I_=[px(LUG,XC-1,XC+10.4),cxs(2*RS,379.6,400),*[cxs(20,374,404,*p) for p in PC38]]; return sunion(s,*I_,k=3)
C=cast_('cover',cover,res=2.6)
cc=[diff(box(60,900,900,at=(XC,0,60),a='hcc'),box(40,164,30,at=(XC+.1,PAD[1],PAD[2]-HOV+.1),a='hcl')),box(60,900,900,at=(XB,0,60),a='lcc'),box(130,360,160,at=(355,0,ZP),a='cch')-cx_(2*RS,379.6,XB+1),mill(Xf(408,*CAM),110),mill(Xf(408,*HP),152),box(140,200,40,at=(PAD[0]-10,PAD[1]+5,PAD[2]),a='ccl')]
cc+=[ex_(rect2(94,60,8,(HP[0],214)),324,392)]+[cx_(24.5,XC-1,XC+10,*p) for p in P34]      # окно площадки; карманы под головки болтов щита
cc+=[cx_(70,XB-10.2,XB+1),cx_(60,390,XB+1),cx_(92,376,398,n=96),cx_(50,380,412,*CAM),cx_(96,390,412,*HP)]
cc+=hx(P44,11,XC-1,365)+hx([P50],11,XC-1,352)+hx([P49],11,XC-1,330)+hx(PHP[1:3],t10,XC-1,330)+hx([PHP[0],PHP[3]],11,XC-1,XB)+hx(D20,8,XC-1,XC+11)+[mill(Xf(361.5,*p),28) for p in P44]+[mill(Xf(XS0+97,*PHP[i]),27) for i in(0,3)]+[mill(Xf(348.5,*P50),26),mill(Xf(XC+6.4,*P49),23),mill(Xf(336.6,*PGN[0]),160)^ex_(EAR.offset(4,JoinType.Round,2,16)-WALL.offset(2.5),330,350)]
cc+=hx(PGN[:1],t10,XC-1,340)+hx(PGN[1:2],9,XC-1,340)+hx(PGN[2:],t12,XC-1,340)+hx(P42,t10,XB-32,XB+1)+hx([P28],12,XB-13,XB+1)+hx(PC38,t8,384,410)+hx(HTB,5.35,394,410)+[cyl(t8,17,ZP-1,n=14).translate((x,s*YB,0)) for x in PBC for s in(1,-1)]
cc+=[cyl(11 if i<3 else t10,60,PAD[2]-(30 if i<3 else 17),n=16).translate((x,y,0)) for i,(x,y) in enumerate(PCM)]+[cyl(22.4,14,PAD[2]-(HOV if i<2 else 14)-14).translate((x,y,0)) for i,(x,y) in enumerate(PCM[:3])]
C=max(diff(C,cc).decompose(),key=lambda s:s.volume()); C=emboss(C,'Д-245',frame((XW,22,136),(1,0,0),(0,1,0)),17,.9)
# ═════════ опора передняя ═════════
EX43=[(6,77),(35,70),(-34,72),(-70,36),(-78,-8),(-66,-58),(47,38),(66,-12),(84,-44),(128,-56)]
OPA=[(XF+a*22,s,-45+b*26) for s in(1,-1) for a in(1,-1) for b in(1,-1)]
def support():
    """литая передняя опора: щека с окном под носок, отогнутые назад боковины с площадками под кронштейны подушек, верхние и нижние рёбра"""
    H=spline([(0,103),(30,101),(56,89),(82,64),(108,34),(134,8),(154,-7),(172,-13)],6); L=spline([(172,-76),(120,-90),(62,-101),(0,-104)],6); O=poly2([*map(tuple,H),*map(tuple,L),*[(-y,z) for y,z in L[::-1][1:]],*[(-y,z) for y,z in H[::-1][:-1]]]); A=[px(O,XB-1.5,XB+16,r=2.5)]      # щека «колоколом» с выгнутым низом
    for s in(1,-1):
        arm=poly2([(XF+34,s*199),(XF+34,s*183),(XB-22,s*172),(XB-3,s*150),(XB+15.5,s*150),(XB+15.5,s*172),(XB+2,s*188),(XB-30,s*199)]); web=poly2([(XF-37,s*190),(XF-37,s*181),(XF+20,s*171),(XB-12,s*169),(XB-1,s*146),(XB+5,s*146),(XB+3,s*176),(XB-8,s*182),(XF+30,s*190)])
        A+=[sprism(rect2(80,90,14),13.5,0,r=2).tf(frame((XF,s*187,-45),(0,s,0),(1,0,0))),sprism(arm,64,-77,r=2,rb=2),*[sprism(web,9,z,r=1.5,rb=1.5) for z in(-86,-49.5,-13)],*[scyl(24,14,0,r=1).tf(frame((x,s*175,z),(0,s,0),(1,0,0))) for x,q,z in OPA if q==s]]      # площадка, отогнутая рука, три ребра, бобышки под резьбу
    return sunion(*A,k=5)
SU=cast_('support',support,res=2.6)
sc=[mill(Xb(XB+.02),150),cx_(92,XB-9,XB+30),mill(Xf(XB+16),200,3)^box(20,160,180,at=(XB+20,0,17),a='ccc')]+hx(P42,11,XB-5,XB+30)+hx([P28],12,XB-5,XB+30)+hx(EX43,10.5,XB-5,XB+30)+[box(400,20,200,at=(XF,s*200,-40),a='clc' if s>0 else 'chc') for s in(1,-1)]
sc+=[tf(cyl(t12,25,-24,n=16),frame((x,s*200,z),(0,s,0),(1,0,0))) for x,s,z in OPA]; SU=diff(SU,sc)
# ═════════ щит, лист задний, прокладки ═════════
SHD=FLG-MOUTH
h31=u2(holes2(P34+P44+[P50,P49],11),holes2(D20,8.6),circ2(12.8,D28),holes2(PCT,11),circ2(70,CAM),circ2(62,ID),holes2(PIP,9))
G31_=(u2(CC,CHR).offset(-1.2)-circ2(26,GAL)-NIP.offset(1.2))^FLG.offset(-.8)^rect2(500,320,0,(0,161)); G31_=max((G31_.offset(-4,JoinType.Round,2,24).offset(4,JoinType.Round,2,24)-MOUTH.offset(1)-h31).decompose(),key=lambda c:c.area())
S32=SHD-u2(circ2(112,HP),circ2(66,CAM),circ2(56,ID),circ2(72,PS),holes2(P44+[P50,P49]+PHP,11),holes2(D20,8),circ2(12,D28),holes2(PCT+PIP,10.8)); S32=diff(ex_(S32.simplify(.05),XS0,XS1),hx(P34,11,XS0-1,XS1+1),hx(PPS,t8,XS0-1,XS1+1))
G51_=(FLG-(CAV.offset(1.2)-LUG.offset(-.6))-MOUTH-holes2(P34,25)).offset(-1).offset(1)-u2(holes2(P44+[P50,P49]+PHP,11),holes2(D20,8.6))
h15=u2(circ2(2*RH+5),circ2(92,ST),holes2(PST,13),holes2(PBH,13),holes2(BM12,13),holes2(D17,12),circ2(8.95,(125,108)),holes2([(-150,-60),(-176,40),(40,-196),(150,140),(-24,206),(30,150),(-90,-180),(190,12),(232,-56),(232,-90),(210,-143),(184,-151),(158,-157),(118,-180),(150,60),(-60,232)],9)); S15=ex_((SHEET-h15).simplify(.05),XL1,XL0)
G16_=u2(CC,rect2(122,220,8,(0,110)),circ2(42,BM12[2]),circ2(30,GAL)).offset(-1.4)^SHEET.offset(-1)^rect2(400,300,0,(0,151)); G16_=max((G16_-u2(circ2(2*RH+7),circ2(25,GAL),holes2(BM12,13),holes2(D17,12.8))).offset(-1.5).offset(1.5).decompose(),key=lambda c:c.area())
gsk=lambda c,x0,x1,m='paronite': Part(ex_(c.simplify(.06),x0,x1),m,kind='gasket',h=x1-x0)
# ═════════ крышки коренных опор, опора картера ═════════
def cap(w,kind=''):
    """крышка коренной опоры: разъём z=0, ось опоры — X; карманы под головки болтов открыты вперёд"""
    y=72.0; O=poly2([(-y,-.05),(y,-.05),(y,-46),(y-9,-70),(y-22,-77),(-y+22,-77),(-y+9,-70),(-y,-46)],4); s=ext(O,w,-w/2); s=tf(s,YZ); s=union(s,[box(w,20,6,at=(0,q*(y-10),-6),a='cch') for q in(1,-1)])
    if kind=='front': s=union(s,[hull(*[cyl(24,15,-77).translate((x,q*86,0)) for x in(1,-13)]) for q in(1,-1)],[hull(box(26,3,62,at=(-6,q*(y-1),-77),a='ccl'),box(26,10,14,at=(-6,q*(y+3),-77),a='ccl')) for q in(1,-1)])
    if kind=='rear': s=diff(s,[tf(cyl(103,2.6,q),YZ) for q in(-w/2-.01,w/2-2.59)],tf(tube(2*66,2*61,5,-2.5),YZ))
    c=[cx_(DM,-60,60,n=96),box(5.4,2.4,4,at=(8.3 if kind=='rear' else 13.,-DM/2-1.3,.01),a='clh'),*[cyl(17,120,-100).translate((0,q*CB,0)) for q in(1,-1)]]
    for q in(1,-1): c+=[cyl(41,60,-118).translate((0,q*CB,0)),ex_(hull2(q),0,60)]
    if kind=='front': c+=[cyl(t12,40,-80,n=16).translate((1,q*86,0)) for q in(1,-1)]+[cyl(8.03,11.2,-78,n=32).translate((-15,q*86,0)) for q in(1,-1)]
    s=diff(s,c); s=s^box(200,400,400,at=(-w/2,0,0),a='lcc'); e=box(400,144.0,200,a='ccc'); return Part(s if kind=='front' else s^e,'cast_iron')
hull2=lambda q: u2(circ2(36,(q*CB,-76)),rect2(36,40,0,(q*CB,-96)))
K29,K25,K19=cap(MB[0][1]-.1,'front'),cap(MB[1][1]-.1),cap(MB[4][1]-.1,'rear')
def arch():
    """опора картера: полукольцо с двумя лапами (болт М12 и штифт) и бобышками под нижние болты корпуса сальника"""
    xa,xb=X0+.1,X0+15; z0=-.8-.02; s=ex_(circ2(2*RA)-circ2(148),xa,xb)^box(200,300,200,at=(X0,0,z0),a='cch'); L=[hull(box(40,23,18,at=(xa,q*85.5,z0),a='lch'),cyl(22.9,18,z0-18).translate((FT[0][0],q*85.5,0))) for q in(1,-1)]+[hull(cx_(24,xa,xb+3.4,*p),cx_(21,xa,xb+4.4,*p)) for p in AB[4:]]; s=union(s,L)^union(cx_(2*RA,xa-1,xb),cx_(1000,xb-.01,xb+60)^box(100,196,200,at=(X0+30,0,z0),a='cch'))
    s=diff(s,[cx_(148,xa-1,xb+40)]+hx(AB[4:],t10,xa-1,xb+5)+[cyl(13,61,-60,n=20).translate((x,y,0)) for x,y in FT]+[cyl(8,13.4,z0-12.4,n=12).translate((x,y,0)) for x,y in FD]); return Part(s,'cast_iron')
A24=arch(); g21=Part(ext(CrossSection.batch_hull([circ2(22,(-298,0)),circ2(22,(-270,0))])-circ2(13.5,(-270,0))-circ2(8.6,(-286,0)),.78),'paronite')
# ═════════ гильзы, кольца, втулки, сальники ═════════
LN=Part(rev([(55,125),(56.5,123),(59.5,123),(60.5,126),(60.95,150),(60.95,196),(61.9,199),(61.9,238),(62.6,240),(62.6,246),(62,248),(62,338),(63.65,341),(63.65,350),(62.9,351),(62.9,353),(63.65,ZD-8.88),(66.9,ZD-8.88),(66.9,ZD-.3),(66.6,ZD+.05),(56.3,ZD+.05),(56.3,ZD-1),(55,ZD-3)],96),'cast_iron',low=[(tube(134,110,240,123,n=32),'cast_iron')])
OR=oring(121.6,5.0)
def bush(L,fl=False,gr=True):
    """втулка распредвала Ø54/60: фаски, смазочная канавка и отверстие; fl — передняя с упорным буртом"""
    s=rev([(27.02,1.2),(28.2,0),(29,0),(29.99,1),(29.99,L-1),(29,L),(28.2,L),(27.02,L-1.2)],48)
    if fl: s=s+tube(67.8,54.04,3.4,L-3.4,n=48)
    if gr: s=s-tube(57,50,3,L*.62,n=48)
    return Part(s-tf(cyl(7,80,n=12),frame((0,0,L/2),(0,1,0))),'bronze')
B52,B53,B54=bush(36,True),bush(27),bush(29,gr=False)
def housing13():
    """корпус заднего сальника: фланец, ступица с гнездом Ø125, выемка на ободе, 8 отверстий и два отжимных М8"""
    s=rev([(55,0),(RH-1,0),(RH,1),(RH,8.2),(RH-.8,9),(74,9),(71,12),(70,17),(62.5,17),(62.5,4.8),(55,4.8)],96); s=s-tf(box(60,12,20,a='ccc'),Rz(78)@Tr(0,RH+1.5,8)); return Part(drill(s,[Tr(*p) for p in AB],11)-union([cyl(t8,30,-5,n=14).translate((*p,0)) for p in ang((0,0),86,(0,180))]+[cyl(9,30,-5,n=14).translate((*p,0)) for p in ang((0,0),86,(90,270))]),'paint_engine')
H13=housing13(); S12=oil_seal(100,125,12); S41=oil_seal(50,70,10)
SL35=Part(rev([(27.5,0),(27.5,1.6),(33,1.6),(36,7),(40,7),(42,12),(46.0,12),(46.0,1.2),(44.4,1.2),(44.4,10.4),(43.1,10.4),(41.2,5.4),(37,5.4),(34,0)],64),'steel')
# ═════════ крышки люка и колодца ═════════
g48=gasket([(p[0]-CAM[0],p[1]-CAM[1]) for p in HTB],6.6,17,bore=52,body=70,hull=True); Q48=[(p[0]-CAM[0],p[1]-CAM[1]) for p in HTB]
def hatch45(): s=bevel(flange_outline(Q48,17,body=70,hull=True),4.5,c=.8); return Part(drill(s,[Tr(*p) for p in Q48],6.6),'paint_engine')
Q38=[(p[0]-HP[0],p[1]-HP[1]) for p in PC38]; g37=gasket(Q38,8.6,22,bore=100,body=116,r=14)
def cover38():
    """крышка колодца: фланец с тремя ушками, ступенчатая ступица с выточкой"""
    s=union(bevel(flange_outline(Q38,22,body=116,r=14),12,c=1),rev([(0,0),(52,0),(52,14),(47,20),(42,21),(40,32),(38.5,33.5),(0,33.5)],56),rev([(0,0),(47.6,0),(47.6,-6),(0,-6)],56)); s=diff(s,rev([(0,-7),(41,-7),(41,8),(34,16),(33,27),(0,27)],48),rev([(0,40),(0,29.5),(29,29.5),(30,31),(30,40)],40)); return Part(drill(s,[Tr(*p) for p in Q38],8.8),'paint_engine')
# ═════════ щуп, горловина, мелочь ═════════
TY=-220.0; k_=(TY-DS[1])/DSn[1]; PBN=np.array(DS)+np.array(DSn)*k_; TOP=np.array([DS[0],TY,372.]); TP_=round_path([np.array(DS)-np.array(DSn)*6,PBN,TOP],[0,38,0])
S59=Part(diff(union(hexp(27,10),cyl(19.6,14,10,c2=1),tf(fast.rod(20,1.5,15,c0=1),Tr(0,0,-15))),cyl(12.2,60,-30),cyl(14.05,20,9)),'zinc')                                             # штуцер: шестигранник, резьба М20 в блок, гнездо трубки
T58=asm(('Трубка',pipe(round_path([np.array(DS)+np.array(DSn)*9.2,PBN,TOP],[0,38,0]),14,11.4,r=0,n=20),'zinc'),('Втулка верхняя',tf(tube(16.5,14.02,5,-5,c=.6),Tr(*TOP)),'zinc',(0,0,25)))
tip=np.array(DS)-np.array(DSn)*((DS[2]+146)/DSn[2]); rodp=np.vstack([[TOP+[0,0,8]],round_path([TOP+[0,0,8],PBN,tip],[0,38,0])[1:]])
def dip():
    """указатель уровня: пруток с лыской и метками на конце, пробка с канавкой кольца, стержень и шляпка"""
    r=pipe(rodp,4.4,r=0,n=10); T,_L=along(tip,PBN); r=r-union([tf(box(10,3,34,at=(0,q*2.9,-1),a='ccl'),T) for q in(1,-1)]); r=r-union([tf(box(1.2,12,1.6,at=(q*2.3,0,z),a='ccl'),T) for q in(1,-1) for z in(8,24)])
    h=rev([(0,-9),(4.6,-9),(5.4,-8),(5.4,-5.4),(3.6,-5.4),(3.6,-2.2),(5.4,-2.2),(5.4,.1),(9.5,.1),(9.5,4),(6,6),(4.5,8),(4.5,36),(8,38),(9,40),(9,46),(8,48),(0,48)],24)-tf(cyl(5,40,-20),frame((0,0,43),(1,0,0))); h=tf(h,Tr(*TOP)); return asm(('Стержень мерный',r-h,'steel_bright'),('Пробка с головкой',h,'steel',(0,0,45)))
D56=dip(); O55=oring(7.1,2.2)
NTOP=730.0; NY=-226.0; NP=np.array(NK)+np.array(NKn)*((NY-NK[1])/NKn[1]); NP[0]=-122.; NX=float(NP[0]); YP=NY+21+3.0; ZBR=453.0; ZCL=316.0      # труба горловины снаружи выпускного коллектора
def neck():
    """маслозаливная горловина: труба с отводом, овальный фланец, развальцованный верх с упорами крышки, приварные планки со шпильками М8"""
    fl=flange([(-32,0),(32,0)],8,9,23,bore=33.5,body=48,hull=True,c=1); T=frame(NK,NKn,(1,0,0))@Tr(0,0,.8); P=round_path([np.array(NK)+np.array(NKn)*2,NP,(NX,NY,NTOP)],[0,70,0]); p=pipe(P,42,38,r=0,n=28); t=rev([(19,NTOP-14),(21,NTOP-16),(24,NTOP-12),(24,NTOP-3),(23,NTOP),(19,NTOP)],40)
    b1=diff(box(3,24,24,at=(NX,NY+16,ZBR),a='clc'),tf(cyl(8.4,20,-10),frame((NX,NY+29,ZBR),(1,0,0)))); st1=fast.bolt(8,18,b=18,k=3,S=13).tf(frame((NX+1.5,NY+29,ZBR),(1,0,0))); b2=box(36,3,20,at=(NX,YP-3.2,ZCL),a='ccc'); st2=fast.bolt(8,18,b=18,k=3,S=13).tf(frame((NX,YP-4.7,ZCL),(0,-1,0)))
    t=union(p,t.translate((NX,NY,0)))-pipe(P,38,r=0,n=28); sol=pipe(P,42.04,r=0,n=28); st1,st2=[union([q for q,_ in x.bodies]) for x in(st1,st2)]
    return asm(('Труба',t,'paint_engine'),('Фланец',tf(fl,T)-sol,'paint_engine',tuple(-45*np.array(NKn))),('Планка верхняя',b1-sol-st1,'paint_engine',(0,55,0)),('Планка нижняя',b2-sol-st2,'paint_engine',(0,55,0)),('Болт приварной',st1-sol,'zinc',(-45,55,0)),('Болт приварной',st2-sol,'zinc',(0,18,0)))
N66=neck(); g65=gasket([(-32,0),(32,0)],9,23,bore=34,body=48,hull=True,t=.8)
CAP=asm(('Колпак',rev([(21.5,NTOP-15),(24.2,NTOP-12),(24.4,NTOP+2),(21,NTOP+3.2),(0,NTOP+3.2),(0,NTOP+20),(15,NTOP+20),(18,NTOP+18),(20,NTOP+12),(26,NTOP+9.5),(27.5,NTOP+7),(27.5,NTOP-20),(26.6,NTOP-21),(24.2,NTOP-21)],48),'rubber'),('Пластина',rev([(0,NTOP+.1),(20.5,NTOP+.1),(20.5,NTOP+3.1),(0,NTOP+3.1)],32),'steel',(0,0,-45)))
YH=-128.2; UP=Part(diff(union(box(2.5,YH-NY-22,24,at=(NX-1.6,NY+22,ZBR),a='hlc'),box(34,2.5,24,at=(NX-1.6,YH,ZBR),a='hhc')),tf(cyl(9,20,-10),frame((NX,NY+29,ZBR),(1,0,0))),tf(cyl(9,20,-10),frame((NX-24,YH,ZBR),(0,1,0)))),'zinc')      # упор: уголок, второе отверстие — на болт головки
XT=DS[0]; xb=XT-24.0; c60=strip2([(xb-7,TY+.65),(XT-10.5,TY+.65)]+[(XT+7.65*math.cos(math.radians(a)),TY+7.65*math.sin(math.radians(a))) for a in np.linspace(164,-164,23)]+[(XT-10.5,TY-.65),(xb-7,TY-.65)],1.2,.8)
C60=Part(ext(c60,14,ZCL-7)-tf(cyl(6.6,40,-20),frame((xb,TY,ZCL),(0,1,0))),'zinc')
P62=Part(diff(ext(strip2([(NX+12,YP),(XT-9,YP),(XT-14,TY+2.9),(xb-8,TY+2.9)],3.2,5),16,ZCL-8),tf(cyl(6.6,16,-8),frame((xb,TY,ZCL),(0,1,0))),tf(cyl(8.6,16,-8),frame((NX,YP,ZCL),(0,1,0)))),'zinc')      # планка: огибает трубку щупа сзади
fr30=Part(cyl(21.6,14,c=1.2)-cyl(15,9,5.01),'steel'); w26=fast.washer(di=17,do=34,t=4,mat='steel',c=.6); b27=fast.bolt(16,102,1.5,b=42,k=11,mat='steel_dark'); _bc={}; M_=lambda d,L: _bc.setdefault((d,L),fast.bolt(d,L)); p20=fast.pin(8,22,c=1); p28=fast.pin(12,24,c=1.4); p17=fast.pin(12,23.6,c=1.2); p6=fast.pin(10,22,c=1)
fx7=Part(union(cyl(8.6,46,14.9,c=1.4),hexp(14,7,8.0),tf(fast.rod(10,1.5,8.4,c0=1),Tr())),'steel_bright')
eye=Part(union(cyl(24,5,c=1),cyl(13,8,4.9),tf(torus(27,10,n=36,m=12),Tr(0,0,25)@Rx(90)),tf(fast.rod(12,1.75,20,c0=1.2),Tr(0,0,-20))),'zinc')
pl70=Part(diff((fast.rod(33.0,2.309,16,c0=1).translate((0,0,-16)))^cyl(31.0,17,-16,33.4,n=32),box(14,14,30,at=(0,0,-11),a='ccl')),'cast_iron')
jet=Part(diff(union(cyl(8,62,c=.8),cyl(9.4,2.4,19)),cyl(4.6,56,-1),tf(cyl(2,20),frame((0,0,57),(1,0,.5)))),'steel_bright')
cock3=lambda: drain_cock(14,kind='lever',a=180)      # корпус, пробка, рукоятка, гайка — уже отдельные части
w8,w10,w6,w12T,w12=fast.spring_washer(8),fast.spring_washer(10),fast.spring_washer(6),fast.spring_washer(12,'OT'),fast.spring_washer(12); cu8=fast.seal_washer(8.3,15,1.5); w67=fast.washer(di=8.4,do=16,t=2)
if __name__=='__main__' and '--parts' in sys.argv:
    from quick import show; print(f'{time.time()-F.t0:.1f} с'); L=[a for a in sys.argv if a.startswith('-p')]
    show([(C,'paint_engine')],'tmp/blok/c1.png','52,31;-30,20;180,10;60,-30',size=2400); show([(SU,'paint_engine')],'tmp/blok/s1.png','52,31;-128,25;front;top',size=2000)
    show([(S32,'steel'),(ex_(G31_,X1,XS0),'paronite'),(ex_(G51_,XS1,XC),'paronite',(0,0,0)),(S15,'steel'),(ex_(G16_,XL0,X0),'paronite')],'tmp/blok/p1.png','front;rear',size=2000)
    show([K29,K25,K19,A24,g21,LN,OR,B52,B53,B54,(H13,None),S12,S41,SL35,g48,hatch45(),g37,cover38()],'tmp/blok/p2.png','52,31;52,-35',size=2600,gap=14); sys.exit()
# ═════════ сборка ═════════
F.skip([1,2],'ASM',of=9,note='гильзы, крышки, втулки и пробки — отдельными строками'); F.skip(3,'ASM',of=[40,45,42]); F.skip(4,'ASM',of=28)
N=lambda n: [p for p in n]; Dn=lambda x,y,z: frame((x,y,z),(0,0,-1),(1,0,0)); NKF=NKT@Tr(0,0,8.8)
lite=lambda m,t=.9: Part(m,'paint_engine',low=[(m.simplify(t),'paint_engine')])
BL=diff(cast_('block',block,res=3.4)^box(X1-X0,600,ZD-ZP,at=((X0+X1)/2,0,ZP),a='ccl'),[union(cyl(127,300,150,n=28),cyl(134.6,20,353,n=32)).translate((c,0,0)) for c in CX],cx_(DM,X0,X1+1,n=28)).simplify(1.6); WF=Yl(-244,YOV+3,299); WO=flange_outline([(-45,-30),(45,30)],27,body=60,hull=True)      # окно рубашки сзади слева: глухая крышка с прокладкой на двух болтах
wpl=Part(diff(ext(WO.offset(-.5),6,.82),[cyl(11,20,-5,n=20).translate((*p,0)) for p in((-45,-30),(45,30))]),'paint_engine'); wgk=diff(ext(WO.offset(-1),.78,.02),cyl(44,5,-2,n=40),[cyl(11,5,-2,n=20).translate((*p,0)) for p in((-45,-30),(45,30))]); hw_=w10.info['h']; wq=[WF@Tr(x,y,6.84) for x,y in((-45,-30),(45,30))]
F.add(9,asm(('Блок цилиндров',Part(B,'paint_engine')),('Прокладка крышки окна',tf(wgk,WF),'paronite',(0,60,0)),('Крышка окна рубашки',wpl.tf(WF),None,(0,120,0)),('Шайба М10',w10,None,(0,165,0),wq),('Болт М10×20',M_(10,20),None,(0,205,0),[q@Tr(0,0,hw_) for q in wq]),low=[(union(BL,tf(ext(WO,7),WF)),'paint_engine')]))
F.add(5,LN,[Tr(c) for c in CX],ex=(0,0,395)); F.add(6,OR,[Tr(c,0,z) for z in(178.2,160.2) for c in CX],ex=[(0,0,272)]*4+[(0,0,258)]*4)
F.add(7,cock3(),CKT@Rz(-90),ex=(173,-350,68)); F.add(8,fast.welch(62.4,2,h=6.8),Xb(X0+7,*CAM),ex=(-190,0,285)); F.add(10,p6,[Tr(x,y,ZD-11) for x,y in PH6],ex=(0,0,65)); F.add(11,fx7,Xf(XL1-.8,125,108),ex=(0,0,340))
# — задняя сторона —
F.add(20,gsk(G16_,XL0,X0),ex=(-95,0,0)); F.add(21,p17,[Xb(X0+14.8,*p) for p in D17],ex=(-55,0,0)); F.add(19,S15,mat='steel',ex=(-235,0,0)); F.bolt_up([Xb(XL1,*p) for p in BM12],top=[(12,w12T),(13,M_(12,30))],ex=(-260,0,0))
F.add(18,gsk(circ2(2*RH)-circ2(150)-holes2(AB,11.4)-holes2(ang((0,0),86,(0,90,180,270)),9),X0-G14,X0),ex=(-520,0,0)); F.add(16,S12,Xf(X0-G14-17),ex=(-610,0,0)); F.add(17,H13,Xb(X0-G14),ex=(-700,0,0)); F.bolt_up([Xb(X0-G14-9,*p) for p in AB],top=[(37,w10),(14,M_(10,25))],ex=(-715,0,0))
# — коренные опоры, опора картера, форсунки —
F.add(33,K29,Tr(MB[0][0]),ex=(0,0,-195)); F.add(29,K25,[Tr(x) for x,_ in MB[1:4]],ex=(0,0,-195)); F.add(23,K19,Tr(MB[4][0]),ex=(0,0,-195))
F.bolt_up([Dn(x,s*CB,-58) for x,_ in MB for s in(1,-1)],top=[(30,w26),(31,b27)],ex=(0,0,-215)); F.add(22,jet,[Tr(x,y,38) for x,y in PJ],ex=(0,235,-60))
F.add(24,p20,[Tr(x,y,-12.6) for x,y in FD]+[Xf(X1-6,*p) for p in D20],ex=[(0,0,-440)]*2+[(590,0,0)]*2); F.add(25,g21,[Tr(0,s*85.5,-.8) for s in(1,-1)],ex=(0,0,-478)); F.add(28,A24,ex=(0,0,-515)); F.bolt_up([Dn(x,y,-18.84) for x,y in FT],top=[(26,w12),(27,M_(12,35))],ex=(0,0,-525))
# — передняя сторона —
F.add(34,fr30,[Xf(X1-14.1,*GAL),Xb(X0+14.1,*GAL)],ex=[(95,0,-22),(-60,0,-22)]); F.add(35,gsk(G31_,X1,XS0),ex=(250,0,0)); F.add(36,diff(as_part(S32,'steel').bodies[0][0],CUTP),mat='steel',ex=(345,0,0)); F.bolt_up([Xf(XS1,*p) for p in P34],top=[(37,w10),(38,M_(10,20))],ex=(352,0,0))
F.add(39,SL35,Xb(397.8),ex=(405,0,-60)); _g=gsk(G51_,XS1,XC); F.add(55,Part(diff(_g.bodies[0][0],CUTP),_g.bodies[0][1]),ex=(520,0,0)); F.add(40,lite(C),ex=(740,0,0)); F.add(45,S41,Xb(XB-.2),ex=(850,0,0)); F.add(47,SU,mat='paint_engine',ex=(965,0,0))
F.add(32,p28,[Xf(XB-12,*P28),Xf(X1-15.2,*D28)],ex=[(870,0,0),(140,0,0)]); F.bolt_up([Xf(XB+16,*p) for p in P42],top=[(37,w10),(46,M_(10,45))],ex=(990,0,0)); F.bolt_up([Xf(361.5,*p) for p in P44],top=[(37,w10),(37,w10),(48,M_(10,75))],ex=(765,0,0))
F.bolt_up([Xf(XC+6.4,*P49)],top=[(37,w10),(53,M_(10,30))],ex=(765,0,0)); F.bolt_up([Xf(348.5,*P50)],top=[(37,w10),(54,M_(10,60))],ex=(765,0,0))
F.add(52,g48,Xf(408,*CAM),ex=(800,0,0)); F.add(49,hatch45(),Xf(408.8,*CAM),ex=(850,0,0)); F.bolt_up([Xf(413.3,*p) for p in HTB],top=[(51,w6),(50,M_(6,16))],ex=(865,0,0))
F.add(41,g37,Xf(408,*HP),ex=(800,235,-120)); F.add(42,cover38(),Xf(408.8,*HP),ex=(860,235,-120)); F.bolt_up([Xf(420.8,*p) for p in PC38],top=[(43,cu8),(15,w8),(44,M_(8,35))],ex=(885,235,-120))
F.add(56,B52,Xf(X1-36,*CAM),ex=(350,-372,12)); F.add(57,B53,[Xf(x-13.5,*CAM) for x in(140,0,-140)],ex=[(400,-372,12),(450,-372,12),(500,-372,12)]); F.add(58,B54,Xf(X0+7.4,*CAM),ex=(550,-372,12))
# — щуп —
E1=(450,-570,300); F.add(62,T58,ex=E1); F.add(63,S59,DST,ex=(450,-585,215)); F.add(60,D56,ex=(500,-655,300)); F.add(59,O55,Tr(TOP[0],TOP[1],TOP[2]-5.1),ex=(500,-655,300)); F.add(64,C60,ex=(395,-560,345)); F.add(66,P62,ex=(360,-520,300))
F.bolt_up([frame((xb,TY-1.27,ZCL),(0,-1,0))],grip=5.79,top=[(50,M_(6,16))],bottom=[(51,w6),(61,fast.nut(6))],ex=(375,-560,330))
# — горловина —
E2=(350,-442,83); nk=NKn*1.0; F.add(69,g65,NKT,ex=(330,-398,46)); F.add(70,N66,ex=E2); F.bolt_up([T@Tr(0,0,8.8) for T in NKB],top=[(15,w8),(65,M_(8,20))],ex=np.array(E2)+nk*20); F.add(67,CAP,Tr(NX,NY,0),ex=np.array(E2)+(0,0,75)); F.add(68,UP,ex=np.array(E2)+(-75,0,10))
F.bolt_up([frame((NX-4.1,NY+29,ZBR),(-1,0,0))],top=[(72,w67),(15,w8),(15,w8),(73,fast.nut(8))],ex=np.array(E2)+(-95,0,10)); F.bolt_up([frame((NX,YP+1.6,ZCL),(0,1,0))],top=[(15,w8),(15,w8),(73,F._keep[-1])],ex=(345,-470,300))
F.add(74,eye,EYT@Rz(90),ex=(0,-75,48)); F.add(75,pl70,PLT@Tr(0,0,-1),ex=(-20,0,160))
# ═════════ посадочные места ═════════
Up=lambda x,y,z=ZD: Tr(x,y,z); PDn=lambda x,y,z=ZP: frame((x,y,z),(0,0,-1),(1,0,0))
F.port('головка',Up(0,0),'плоскость разъёма с головкой (+Z вверх); плита x −310…305, y −116…108',L=X1-X0,y0=-116.,y1=YOV,D=110.)
F.port('головка болты',[Up(x,y) for x,y in HB],'М16×1,5: первые 12 — длинные (правый ряд и внутренние), последние 4 — короткие (левый наружный ряд); резьба от 6 до 54 мм ниже плоскости',d=16.,P=1.5,h=54.,cb=17.)
F.port('головка штифты',[Up(x,y) for x,y in PH6],'штифты Ø10 выступают на 11 мм',d=10.,h=11.); F.port('каналы жидкости',[Up(x,q*36) for x in(140,0,-140) for q in(1,-1)]+[Up(x,y) for x,y in((283,30),(283,-32),(-283,30),(-283,-30))],'проходы охлаждающей жидкости блок—головка Ø10',d=10.); F.port('канал масла в головку',Up(-292,-100),'сверление Ø8',d=8.)
F.port('гильзы',[Up(c,0) for c in CX],'верх бурта гильзы (выступание 0,05); зеркало Ø110, низ гильзы z=123',D=110.,z1=123.,Dfl=133.8)
F.port('толкатели',[frame((x,CAM[0],CAM[1]+37),(0,*TT),(1,0,0)) for x in TPX],'расточки толкателей Ø25: начало — нижний торец направляющей (37 мм от оси распредвала, z=156), +Z вертикально вверх вдоль толкателя и штанги (y=−88 до самой головки), верх направляющей — на 41…48 мм выше, дальше полость штанг y −101…−75; ножка толкателя Ø до 40 — под направляющей',D=25.,h=41.)
F.port('проходы штанг',[Up(x,CAM[0]) for x in TPX],'отверстия штанг в плите Ø20, сквозные в полость штанг',d=20.)
F.port('коренные опоры',[Xf(x) for x,_ in MB],'рамка по оси коленвала (+Z вперёд), постель Ø81 под вкладыши, ширина w; пятая опора — с выточками Ø103×2,6 под упорные полукольца с обеих сторон',D=DM,w=[w for _,w in MB])
F.port('распредвал опоры',[Xf(x,*CAM) for x in(X1-18,140,0,-140,X0+7.4+14.5)],'втулки Ø54 (внутр.), +Z вперёд; ширина w; кулачки — против толкателей',D=54.,w=[36.,27.,27.,27.,29.]); F.port('распредвал упор',[Xf(XS1,*p) for p in PCT],'два М10 под упорную планку распредвала: сквозь щит в блок',d=10.,P=1.5,h=28.)
F.port('палец промежуточный',Xf(X1,*ID),'расточка Ø45×43 под палец промежуточной шестерни; в щите окно Ø56',D=45.,h=43.); F.port('палец промежуточный болты',[Xf(X1,*p) for p in PIP],'М8 крепления планки пальца',d=8.,P=1.25,h=16.)
F.port('шестерни распределения',[Xf(318.,0,0),Xf(318.,*ID),Xf(318.,*CAM),Xf(318.,*HP),Xf(318.,*PS)],'оси привода у щита (+Z вперёд): коленвал z=18, промежуточная z=44, распредвал z=36 (справа), ТНВД z=36 (слева, от промежуточной; передний венец m=2,5 z=37 — на компрессор), привод насоса ГУР z=18 (справа, от распредвала); m=3, угол наклона 19,76° (торцовый модуль 3,1877); свободно x 318…395 (у насоса ГУР — до 359), вокруг коленвала R≥56 при x<377',m=3.,beta=19.76,z=[18,44,36,36,18],x1=395.)
F.port('поддон',PDn(0,0),'плоскость разъёма с поддоном (+Z вниз): боковые полки |y| 138…160, x −310…402,5',y=YR,x0=X0,x1=XW); F.port('поддон болты',[PDn(x,q*YB) for x in PB+PBC for q in(1,-1)],'М8, глубина 14: 9 с каждой стороны в блоке и 2 — в крышке распределения',d=8.,P=1.25,h=14.)
F.port('уплотнение поддона переднее',Xf(388.2),'цилиндр прилива крышки распределения Ø170 под плоскостью z=0: x 379,6…402,5; кольцо — полуокружность',R=RS,w=8.4,z=0.); F.port('уплотнение поддона заднее',Xf((X0+.1+X0+15)/2),'обод опоры картера R97, x −309,9…−295; концы у z=0',R=RA,w=14.9,z=0.)
F.port('насос масляный',frame((MB[0][0],0,-77.),(0,0,-1),(1,0,0)),'низ передней коренной крышки: лапы z=−77 (+Z вниз)'); F.port('насос масляный болты',[frame((MB[0][0]+1,q*86,-77.),(0,0,-1),(1,0,0)) for q in(1,-1)],'М12 в лапах, сквозные 15 мм',d=12.,P=1.75,h=15.); F.port('насос масляный штифты',[frame((MB[0][0]-15,q*86,-77.),(0,0,-1),(1,0,0)) for q in(1,-1)],'штифты Ø8, глубина 11',d=8.,h=11.)
F.port('подвод масла',frame(OUT,(0,0,-1),(1,0,0)),'прилив второй перегородки в плоскости разъёма z=0: канал Ø14 → продольный канал Ø12 в правой стенке (y=−131, z=12) → фильтр; сюда приходит трубка насоса',D=14.); F.port('подвод масла болты',[frame((x,y,OUT[2]),(0,0,-1),(1,0,0)) for x,y in OUTB],'М8×16; ось отверстий повёрнута на 52° к оси коленвала (как на чертеже): рядом щёки вала',d=8.,P=1.25,h=16.)
F.port('тнвд',Xb(XS0,*HP),'фланец ТНВД на задней стороне щита (+Z назад), окно Ø112; сзади щита свободно: внутрь до y=88 (ниша торца блока, x 285…305, z>64), вверх до z=216 (свес площадки компрессора)',D=112.); F.port('тнвд болты',[Xb(XS0,*p) for p in PHP],'М10: сквозь щит в резьбу фланца крышки распределения; №0 и №3 (наружные, y=197) — сквозные Ø11 до x=402,5 под болты М10×120 спереди; №1 — резьба до 21 мм от щита, №2 (внутренний нижний) — до 18 мм: дальше обод промежуточной шестерни',d=10.,P=1.5,h=18.)
F.port('насос водяной',Xf(X1,*WP),'окно Ø80 в рубашку; ось насоса; крышка распределения внизу до z=208 (R≥60 свободно), слева площадка компрессора y≥68',D=80.); F.port('насос водяной болты',[Xf(X1,*p) for p in PWP],'М10×25',d=10.,P=1.5,h=25.)
F.port('фильтр масляный',Yr(*OFP),'площадка 132×116 на правой стенке y=−132 (+Z вправо); каналы Ø18: нижний — от насоса, верхний — сверлением в задней стенке над распредвалом в главную магистраль',L=132.,W=116.); F.port('фильтр масляный болты',OF,'М10×17, 108×92 мм (глубже нельзя: стенка)',d=10.,P=1.5,h=17.); F.port('фильтр масляный каналы',[Yr(OFP[0]+14,OFP[1],OFP[2]-34),Yr(OFP[0]-20,OFP[1],OFP[2]+12)],'вход, выход',d=18.)
F.port('картер сцепления',Xb(XL1),'задняя плоскость листа (+Z назад); отверстия Ø13 — по резьбе картера маховика рис. 21; головки болтов листа выступают назад до x=−330',D=443.); F.port('картер сцепления болты',[Xb(XL1,*p) for p in PBH],'сквозные Ø13 под М12 спереди',d=12.,D=13.)
F.port('стартер',Xf(XL0,*ST),'окно Ø92 листа, стартер стоит спереди (+Z вперёд)',D=92.); F.port('стартер болты',[Xf(XL0,*p) for p in PST],'сквозные Ø13 под М12 на R65',d=12.,D=13.)
F.port('опора передняя',[frame((XF,q*200.,-45.),(0,q,0),(1,0,0)) for q in(1,-1)],'площадки 80×90 передней опоры (левая, правая), +Z в сторону от двигателя — к вертикальным полкам кронштейнов подушек',L=80.,W=90.); F.port('опора передняя болты',[frame((x,q*200.,z),(0,q,0),(1,0,0)) for x,q,z in OPA],'М12×24, шаг 44×52: первые 4 — левая площадка',d=12.,P=1.75,h=24.)
F.port('насос гур',Xb(XS0,*PS),'задняя сторона щита у колодца привода (+Z назад): окно Ø72 под корпус подшипников (поз. 6 рис. 40); шестерня z=18 спереди щита; стенка блока y=−130 (выше z=172 — y=−108)',D=72.); F.port('насос гур болты',[Xb(XS0,*p) for p in PPS],'М8 в щите, толщина 8: дальнее ухо, верхнее, нижнее — по чертежу рис. 40; все вне блока',d=8.,P=1.25,h=8.); F.port('крышка колодца',Xf(408.,*HP),'передний торец колодца',D=96.)
F.port('компрессор',Tr(*PAD),'площадка 110×164 (x×y), +Z вверх; окно 68×94 над передним венцом z=37 (m=2,5) шестерни ТНВД: промежуточная шестерня компрессора z=30 — на межосевом 84,05 от оси ТНВД (y=151,9, z=146,1), т. е. при y=150 z=230,1; задний свес площадки (x<315) толщиной 10 мм',L=110.,W=164.); F.port('компрессор болты',[Tr(x,y,PAD[2]) for x,y in PCM],'три сквозных Ø11 (шпильки М10, гайки снизу) и последнее — М10×17',d=10.,P=1.5,h=15.); F.port('маслослив компрессора',Tr(358.,HP[0],PAD[2]),'слив через окно площадки в картер шестерён',L=68.,W=94.)
F.port('генератор',[Xf(336.6,*p) for p in PGN],'«ухо» крышки распределения справа: (−226;148) — М10×1,5; угловое (−257;145) — проход Ø9 под болт М8×95; (−260;120) — М12×1,75; глубина 20',d=[10.,9.,12.],h=20.); F.port('растяжка генератора',Yr(*GST),'бобышка Ø27 на правой стенке: М10×16 под болт растяжки генератора',d=10.,P=1.5,h=16.); F.port('опора двигателя центр',Xf(XB+16),'передняя плоскость щеки опоры, окно Ø92',D=92.)
F.port('маслослив ткр',Yr(*TKD),'площадка 86×82 справа на картере (+Z вправо), окно Ø56',D=56.); F.port('маслослив ткр болты',TK,'М8×16, квадрат 62×62',d=8.,P=1.25,h=16.); F.port('маслоподвод компрессора',OIL[0],'отвод главной магистрали М14×1,5 слева у переднего торца',d=14.,P=1.5,h=16.); F.port('маслоподвод ткр',OIL[1],'бобышка М14×1,5 на правой стенке у масляного фильтра: канал к четвёртой коренной опоре',d=14.,P=1.5,h=16.)
F.port('кран слива',CKT@Tr(0,0,0),'бобышка крана слива (кран — поз. 3 — стоит), +Z вправо'); F.port('упор горловины',frame((NX-24,YH,ZBR),(0,-1,0),(1,0,0)),'полка упора поз. 64 с отверстием Ø9 — под болт М8 на правой стенке головки y=−128, над коллектором',d=9.)
F.port('сальник передний',Xf(XB-10.2),'манжета 50×70×10 в приливе крышки распределения: шейка ступицы шкива Ø50',d=50.); F.port('сальник задний',Xf(X0-G14-17),'манжета 100×125×12: шейка фланца коленвала Ø100, x −328…−316',d=100.)
F.port('кронштейны слева',OV,'две овальные площадки слева под плитой блока (x=±48, y=108), М10×18: кронштейн фильтра тонкой очистки',d=10.,P=1.5,h=18.); F.port('рым',EYT,'рым-болт стоит')
F.view=dict(dir='52,31',ex=1.0,local=True)
F.notes+=['Рис. 2: окно рубашки на наклонном фланце блока сзади слева на чертеже пустое, но ни один узел каталога к нему не подходит (отопители и подогреватель берут жидкость через фланец 84.004 и трубу 84.010); чтобы жидкость не вытекала, поставлены глухая крышка с прокладкой и двумя болтами М10×20 — в составе блока поз. 5, допущение','Рис. 2: стороны агрегатов — по щиту поз. 32: большое окно слева — ТНВД, малое справа — привод насоса ГУР; оси шестерён из layout.py (18/44/36/36/18, m=3)','Контур блока — по поперечному разрезу Д-245: справа отвесная стенка камеры распредвала y=−130, слева уступ с решёткой рёбер; юбка кончается на оси коленвала (z=0), крышки коренных опор висят ниже','Опора картера поз. 24 притянута к той же плоскости z=0 — полукольцо, как на чертеже','Стартер — слева сзади, ось (y,z)=(198,5; 113,7) — по окну листа поз. 15 на чертеже','Разъём с поддоном шириной 320 мм — по пропорции чертежа рис. 7','Площадка масляного фильтра 132×116, болты 108×92 мм — ближе к пропорциям корпуса поз. 22 рис. 8; выход фильтра соединён с главной магистралью сверлением в задней стенке над распредвалом','Сзади справа в блоке выемка под гайку верхнего болта картера маховика (−80; 232)','Нижний внутренний болт ТНВД ввёрнут в лапку внутри крышки распределения за ободом промежуточной шестерни','Маслозаливная горловина и трубка щупа вынесены за выпускной коллектор (y=−226 и −220), высота горловины z=730 — по разрезу; полка упора поз. 64 удлинена до стенки головки','Две шайбы 10.65Г и две 8.65Г, расход которых в каталоге не расписан, поставлены вторыми под болты поз. 44 и гайки поз. 68','Размеры сальников 50×70×10 и 100×125×12, болтов крышек М16×1,5×102, гильзы 110×240 — по типу Д-240/Д-245']
F.save()
