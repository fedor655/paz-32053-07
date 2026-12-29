"""Рис. 81 — сиденье водителя с подрессориванием: подставка, салазки, основание, ножницы с торсионом и амортизатором, верхние балки с боковинами, подушка, спинка.
Оси сиденья: x вперёд, y влево, z вверх от плоскости подиума (Z=1090); начало — DSEAT. Размеры сняты с изометрии чертежа (1 точка чертежа ≈ 1 мм: шаг рычагов, балки, винт, подшипник 108903 сходятся)."""
import sys,os; sys.path.insert(0,os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from registry import *; from layout import *
import sdf, rot
F=Fig(81); F.base=Tr(DSEAT['c'][0],DSEAT['c'][1],DSEAT['base'])
BLK,GRY='paint_black','paint_frame'      # на фотографии места водителя весь каркас чёрный, направляющие оцинкованы
# ════════ помощники ════════
def xz(cs,y0,y1): return on('xz',ext(cs,y1-y0,-y1))           # контур (x,z) → тело между y0 и y1
def yz(cs,x0,x1): return on('yz',ext(cs,x1-x0,x0))            # контур (y,z) → тело между x0 и x1
def ycyl(d,x,z,y0,y1,**k): return tf(cyl(d,y1-y0,**k),frame((x,y0,z),(0,1,0)))
def xcyl(d,y,z,x0,x1,**k): return tf(cyl(d,x1-x0,**k),frame((x0,y,z),(1,0,0)))
def zcyl(d,x,y,z0,z1,**k): return cyl(d,z1-z0,z0,**k).translate((x,y,0))
def bx(x0,x1,y0,y1,z0,z1): return box(x1-x0,y1-y0,z1-z0,at=(x0,y0,z0),a='lll')
def mir(s): return s.mirror((0,1,0))
def un2(*a): return CrossSection.batch_boolean([x for y in a for x in (y if isinstance(y,(list,tuple)) else [y])],OpType.Add)
def h2(*a): return CrossSection.batch_hull(list(a))
def rpoly(pts,r): return poly2([p[:2] for p in round_path([(a,b,0) for a,b in pts],r,closed=True)])
def wb(p0,p1,n1,n2,a=4.):
    """сварной угловой шов: призма от p0 до p1 с катетами a вдоль n1 и n2"""
    P=[np.asarray(p,float) for p in(p0,p1)]; n1,n2=unit(n1)*a,unit(n2)*a; e=-(n1+n2)*.06; return loft([[p+e,p+n1+e,p+n2+e] for p in P])
def wring(D,x,z,y,a=3.,sg=1): return tf(rev([(D/2-.2,-.2),(D/2+a,-.2),(D/2-.2,a)],24),frame((x,y,z),(0,sg,0)))      # кольцевой шов вокруг оси, параллельной y
def rod_(d,P,L,T,c1=None): """резьбовой конец: (тело, гладкая замена для проверки)"""; return tf(fast.rod(d,P,L,c1=P*.8 if c1 is None else c1),T),tf(cyl(d-.65*P,L,n=16),T)
def lite(p,tol=.9,skip=('plastic_white',),low=None):
    """задать детали упрощённый вид издали: low — готовые тела или упрощение своих с допуском tol"""
    p.low=low if low is not None else [(b.simplify(tol),str(m)) for b,m in p.bodies if m not in skip]; return p
# ════════ опорные размеры ════════
ZS=94.0; ZR=ZS+22; ZF=ZR+2; RD=28.0; ZL=ZF+RD/2; ZB=ZR-8.8                     # верх подставки; верх салазок = низ пола основания; верх пола; ролики; оси нижних шарниров; нижняя кромка основания
XP,XL=-241.0,38.0; XU,ZU=59.0,ZL+95; XM=-115.0; ZM=ZL+95*(XM-XP)/(XU-XP)         # задний нижний шарнир, ось нижнего ролика, ось верхнего ролика, средний шарнир ножниц
XF=95.0; ZT=ZU+19.3; XT,ZTB=-301.0,ZT-8.3                                       # передний торец и верх балок, ось трубы торсиона
YB=171.0; YA=181.5; RT=24.0; RY=150.0                                           # наружная грань основания; плоскость рычагов переднего шарнира; радиус трубы торсиона; ось салазок
ZSC,YS,XPL=ZTB+84,-179.0,-257.0                                                  # ось регулировочного винта; лицевая плоскость его кронштейна
PB=np.array([-306.,527.]); R0=133.4; A0=3.5; DQ=A0-13.3; PC=(-326.5,380.0)                  # ось наклона спинки; радиус и угол пальца в гребёнке; ось гребёнки
UP,DN=(0,0,1),(0,0,-1)
# выносы узлов (по чертежу: основание на месте, шарниры вверх, балки вверх-вперёд, салазки вниз и в стороны)
exB,exA=(0,0,70),(0,0,80); exR,exL=(65,-10,160),(65,10,205); ex7=(-75,0,85)
# ════════ подставка (17–19) ════════
X0,X1=-240.0,140.0
def stand_side():
    s=yz(strip2([(128,4.5),(169.5,4.5),(169.5,ZS-1.5),(128,ZS-1.5)],3,5),X0,X1)^xz(rpoly([(X0+14,2.9),(X1-14,2.9),(X1,ZS+.1),(X0,ZS+.1)],[4,4,.5,.5]),100,180)
    H=[(-168,48),(-50,48),(68,48)]; s=diff(s,[ycyl(52,x,z,160,180,n=28) for x,z in H]); s=union(s,[tf(rev([(28.4,0),(28.4,2.2),(27.7,3),(27.7,8.6),(25.5,8.6),(25.5,1.6),(26.2,0)],28),frame((x,169.7,z),(0,-1,0))) for x,z in H])      # отбортованные облегчающие отверстия
    d=[yz(poly2([(129,6),(168,6),(168,ZS-3),(129,ZS-3),(129,ZS-14),(146,48),(129,16)],1.5),x,x+2.5) for x in(-206,X1-34)]                                                                          # диафрагмы у концов
    w=[wb((x,130,6),(x,166,6),(1,0,0),UP,3) for x in(-203.5,X1-31.5)]; v=[wb((x0,168.5,3.38),(x0+34,168.5,3.38),(0,1,0),UP,6) for x0 in(-215,-120,-25,80)]
    return lite(asm(('Боковой лист',union(s,v)-union(d),GRY),('Диафрагма',split(union(d,w)-s),GRY,(0,-70,0))),.6)
sdL=stand_side(); EARS=[(x,sg*192.0) for x in(-200.0,106.0) for sg in(1,-1)]
def stand_low():
    c=un2(rect2(X1-X0-28,2*171,6,((X0+X1)/2,0)),[rect2(52,2*(192+17),16,(x,0)) for x in(-200,106)]); s=ext(c-rect2(196,206,34,(-47,0)),3)
    s=s+xz(strip2([(-47-120,1.5),(X0+15.5,1.5),(X0+15.5,24)],3,5),-124,124)+xz(strip2([(-47+120,1.5),(X1-15.5,1.5),(X1-15.5,24)],3,5),-124,124)      # передний и задний борта
    g=[ext(circ2(30)-circ2(11),1.1,3.0).translate((x,y,0)) for x,y in EARS]; return asm(('Поддон подставки',drill(s,EARS,11),GRY),('Накладка под болт',g,GRY,(0,0,40)))
F.add(17,sdL,ex=(0,40,-330)); F.add(18,sdL.mirror('y'),ex=(0,-40,-330)); F.add(19,stand_low(),ex=(0,0,-450))
# ════════ салазки (28, 29, 35, шарики, болты 22) ════════
XR0,XR1=-232.0,141.0; XV0,XV1=-232.0,91.6; XB1,XB0=80.0,-208.0; NT=[-15.-12*i for i in range(11)]      # концы нижней и верхней направляющих, болты 22, пазы зубчатой полки
def rail_low():
    s=yz(strip2([(-13.2,11.55),(-19,11.55),(-19,1),(19,1),(19,11.55),(13.2,11.55)],2,2.4),XR0,XR1)
    q=ext(rect2(140,14,2,(-75,21)),2)-s-union([box(6,8,9,at=(x,24.6,-3),a='ccl') for x in NT])                                                                                                      # полка с пазами под зубья стопора
    st=[bx(x,x+2,sg*15-2.5,sg*15+2.5,1.9,7)-s for x in(XR0,XR1-2) for sg in(1,-1)]                                                                                                             # упоры у торцов
    w=[wb((x,sg*20,0),(x+26,sg*20,0),(0,sg,0),UP,3.2) for x in(XR0+12,-60,XR1-46) for sg in(1,-1) if not(sg>0 and x==-60)]; return asm(('Направляющая',union(s,w)-q,'zinc_white'),('Полка с пазами стопора',q,'zinc_white',(0,45,0)),('Упор шариков',st,'zinc_white',lambda c:(0,0,40)))
def rail_up():
    s=yz(strip2([(-17.2,4.5),(-11,4.5),(-11,21),(11,21),(11,4.5),(17.2,4.5)],2,2.2),XV0+2.4,XV1); s=drill(s,[(XB1,0,0),(XB0,0,0)],9)
    for x,sg in((XB1-34,1),(XB0+34,-1)): s=s-box(9,7,3,at=(x,0,19.5),a='ccl')+tf(box(1.8,6.4,8,a='ccl'),Tr(x+sg*4,0,14.2)@Ry(sg*14))                                                               # отогнутые язычки-ограничители ролика
    return Part(s,'zinc_white')
rl,ru=rail_low(),rail_up(); rol=Part(rev([(0,0),(7.4,0),(8.9,1.2),(8.9,16.8),(7.4,18),(0,18)]),'steel'); bal=fast.balls(5); BAL=[(x,sg*15.1,8.05) for x in(-196,66) for sg in(1,-1)]
for sg,e in((1,(20,105,-40)),(-1,(95,-10,-60))):
    with F.sub(Tr(0,sg*RY,ZS),ex=e):
        F.add(39,rl,ex=(0,0,-14)); F.add(38,ru,ex=(0,0,22)); F.add(48,rol,frame((-60,-9,2+8.95),(0,1,0)),ex=(150,0,4)); F.add(40,bal,[Tr(*p) for p in BAL],ex=[(38 if p[0]>0 else -38,0,4) for p in BAL])
    F.bolt_up([Tr(x,sg*RY,ZR-2)@Rx(180) for x in(XB1,XB0)],4,top=[32],bottom=[15,14],ex=(e[0],e[1],e[2]+22),gap=.8)
# ════════ основание подвески 21 ════════
XE=-324.0; XH=-101.5; XD=-359.5; ZST=155.0                                       # задний торец; центр большого отверстия; ось амортизатора; верх задней ступени
def base21():
    c=rpoly([(94,-168),(94,168),(XE,168),(XE,-168)],[12,12,30,30]); s=sdf.bevel(c,ZF-ZB,ZB,c=2.6,round_=True,n=3)-ext(c.offset(-2),ZF-ZB-2,ZB-.01)                         # поддон: пол и отбортовка вниз
    up=rpoly([(76,-121),(76,121),(4,121),(-40,134),(-306,134),(-306,-134),(-40,-134),(4,-121)],[12,12,20,20,10,10,20,20])+rect2(26,2*168.2,0,(-94,0)); s=union(s-ext(up.offset(-.01),30,ZR-10),ext(up,2,ZF+1),ext(up-up.offset(-2),5,ZR))      # выштамповка пола и канал под стяжку
    big=circ2(255,(XH,0)); s=union(s-ext(big.offset(-.5),30,ZR-10),ext(big-circ2(227,(XH,0)),2,ZF+4),ext(big-big.offset(-2),5,ZR+3))                                                                    # большое отверстие с приподнятым кольцом
    bx0,bx1,bw=-384.,-326.,80.; bc=(bx0+bx1)/2; bl_=bx1-bx0; o=lambda k,z0,z1: hull(ext(rect2(bl_+8-2*k,2*bw+8-2*k,9-k,(bc,0)),1,z0),ext(rect2(bl_-2*k,2*bw-2*k,8-k,(bc,0)),1,z1-1))                      # задняя ступень-«язык» под амортизатор: выступает за край поддона
    s=union(s-ext(rect2(bl_+2,2*bw+2,7,(bc,0)),30,ZB-9),o(0,ZB,ZST)-o(2,ZB-1.2,ZST-2),ext(rect2(bl_+20,2*bw+22,12,(bc-2,0))-rect2(bl_+4,2*bw+4,8,(bc,0)),2,ZB)^bx(-500,XE-.5,-200,200,0,300))
    s=drill(s,[(XD,0,0)],15.5); s=s-tf(ext(slot2(32,13),24,-4),frame((-326,0,137),(1,0,0),(0,1,0)))
    s=diff(s,[ext(slot2(30,9,90,(XB1,sg*RY)),20,ZR-6) for sg in(1,-1)],[ext(circ2(9,(XB0,sg*RY)),20,ZR-6) for sg in(1,-1)],[bx(-106.5,-81.5,sg*170-6,sg*170+6,ZB-2,ZR+3) for sg in(1,-1)])
    pc=rpoly([(91,ZB),(76,157),(7,157),(-15,123),(-150,120.5),(-205,146),(-238,163),(-251,160),(-296,ZB)],[3,9,9,14,70,30,9,9,3]); w=xz(pc,YB-3,YB)-bx(-106.5,-81.5,160,180,ZB-1,ZR+3.4); nk=ycyl(37,XP,ZL,YB-6,YB-3)-ycyl(17,XP,ZL,150,180)       # боковая стенка с проушиной и накладкой
    w=w-ycyl(17,XP,ZL,150,180)-tf(ext(slot2(13,7),20,-10),frame((44,YB,141),(0,1,0),UP)); s=s-nk-mir(nk); return asm(('Поддон основания',s,GRY),('Боковая стенка',[w-s,mir(w)-s],GRY,lambda c:(0,math.copysign(70,c[1]),0)),('Накладка шарнира',[nk,mir(nk)],GRY,lambda c:(0,math.copysign(35,c[1]),0)))
F.add(31,lite(base21(),.6))
# ════════ направляющие нижних роликов 32/34, буферы с сухарями ════════
def guide_low():
    s=yz(strip2([(140,ZF),(140,ZL+RD/2+1.75),(166.7,ZL+RD/2+1.75),(166.7,ZF)],2.5,3.2),13,71)
    s=s-tf(ext(slot2(86,17.6),20,-10),frame((13,139.9,ZL),(0,1,0),(1,0,0))); f=bx(68.5,71,141.2,165.5,ZF,ZL+13)-s; s=s-ycyl(6.2,60.5,ZL,136,144)                                                          # прорезь под вал ролика, передняя стенка, отверстие буфера
    return asm(('Направляющая',union(s,wb((56,138.75,ZF),(69,138.75,ZF),(0,-1,0),UP,3),wb((16,167.8,ZL+RD/2+.8),(66,167.8,ZL+RD/2+.8),(0,-1,0),UP,5)),GRY),('Передняя стенка',f,GRY,(30,0,0)))
gl=guide_low(); F.add(43,gl,ex=(0,0,26)); F.add(45,gl.mirror('y'),ex=(0,0,26))
def buf_low():
    s=bx(56,65.2,143.6,163.8,ZL-12.6,ZL+12.6)-ycyl(20,43.4,ZL,140,170); s=s-union([bx(50,59,147+7.6*i,149+7.6*i,ZL-20,ZL+20) for i in range(2)]); return s+ycyl(6,60.5,ZL,138.4,144)+ycyl(9,60.5,ZL,136.6,138.7,c=.9,c2=.1)      # резиновый буфер с шипом
bl=Part(buf_low(),'rubber'); sl=Part(ext(rect2(20,24.6,2),3.2),'steel').tf(frame((65.25,153.7,ZL),(1,0,0),(0,1,0))); FL=Tr(0,0,ZL)@Rx(180)@Tr(0,0,-ZL)                                                 # правая сторона — поворот на 180° вокруг продольной оси
F.add(46,bl,[I(),FL],ex=[(34,-12,26),(34,12,26)]); F.add(47,sl,[I(),FL],ex=[(62,-12,26),(62,12,26)])
# ════════ рычаги, поперечины ════════
def lever_a():
    c=slot2(math.hypot(XU-XP,ZU-ZL)+40,40).rotate(math.degrees(math.atan2(ZU-ZL,XU-XP))).translate(((XU+XP)/2,(ZU+ZL)/2)); s=xz(c,-3,3)-ycyl(16,XU,ZU,-9,9); B=[ycyl(29,x,z,-5,5,c=.8) for x,z in((XP,ZL),(XM,ZM))]
    return asm(('Рычаг',diff(s,B),BLK),('Втулка рычага',[b-ycyl(16.3,x,z,-9,9) for b,(x,z) in zip(B,((XP,ZL),(XM,ZM)))],BLK,(0,35,0)))
la=lever_a(); F.add(37,la,[Tr(0,YA,0),Tr(0,-YA,0)],ex=exA)
def cross(x,z,L,D,l,a):
    """поперечина ножниц: ось Ø16 и распорная труба, приваренная кольцевыми швами"""
    q=ycyl(16,x,z,-L,L,c=1.2); return asm(('Ось поперечины',q,BLK),('Труба поперечины',union(ycyl(D,x,z,-l,l),[wring(D,x,z,sg*(l+.05),a,-sg) for sg in(1,-1)])-q,BLK,(0,0,45)))
F.add(44,cross(XU,ZU,204,25,178.4,3),ex=exA)
ROL=Part(rev([(8.15,0),(11,0),(11,1.2),(12.0,1.2),(12.5,0),(RD/2-1,0),(RD/2,1),(RD/2,12),(RD/2-1,13),(12.5,13),(12.0,11.8),(11,11.8),(11,13),(8.15,13)]),'nylon'); SPC=fast.washer(di=16.3,do=25,t=2.4,mat='plastic_black',c=.4)
CP=[(0,-10),(90,-34),(XM-XT,ZM-ZTB),(262,-86.5),(XL-XT,ZL-ZTB)]
def lever_b():
    """гнутый рычаг: контур вида сбоку ∩ полоса, изогнутая в плане (середина отведена наружу)"""
    P=round_path([(a,b,0) for a,b in CP],[0,120,160,160,0])[:,:2]; d=np.gradient(P,axis=0); n=np.stack([-d[:,1],d[:,0]],1)/np.linalg.norm(d,axis=1)[:,None]; t=P[:,0]/P[-1,0]; h=np.interp(t,[0,.3,.6,.85,1],[20,19,20,16.5,13])[:,None]
    c=((poly2(np.vstack([P+n*h,(P-n*h)[::-1]]))+circ2(26,CP[-1]))-circ2(2*RT+.1)).translate((XT,ZTB)); q=strip2([(XT-30,135),(XT+92,135),(XT+146,168),(XT+226,168),(XT+286,135),(XL+30,135)],6,14)
    return xz(c,120,180)^ext(q,300,ZL-60)-ycyl(17,XM,ZM,150,180)-ycyl(16,XL,ZL,120,150)
LB=Part(lever_b(),BLK); F.add(68,LB,ex=exB); F.add(30,LB.mirror('y'),ex=exB)
F.add(42,cross(XL,ZL,160.5,20,131.9,2.6),ex=exB)
for sg in(1,-1):
    for (x,z,y),e in(((XU,ZU,184.6),exA),((XL,ZL,141.4),exB)): F.add(27,SPC,frame((x,sg*y,z),(0,sg,0)),ex=(e[0],sg*42,e[2])); F.add(50,ROL,frame((x,sg*(y+2.5),z),(0,sg,0)),ex=(e[0],sg*72,e[2]))
# оси шарниров 14 со втулками 16: средние — в рычагах 20/53, задние — в проушинах основания
def axle14():
    a=union(cyl(16.9,20,-20,c=.8,c2=.5),cyl(20.5,2.4,-20,c=.6)); r,q=rod_(10,1,12.6,Tr(0,0,16)); a=a+cyl(9.9,16.4,-.2); return Part(a+r+rev([(8.3,-6.45),(11.4,-6.45),(8.3,-9.6)],24),'zinc',proxy=a+q,h=0)
ax14=axle14(); bs16=Part(rev([(5.2,.5),(5.7,0),(12.6,0),(13,.4),(13,3),(8.05,3),(8.05,15.2),(7.5,15.75),(5.7,15.75),(5.2,15.2)]),'steel_bright'); n10=fast.nut(10,1,m=6)                              # гайки М10×1 — низкие
for sg in(1,-1):
    for (x,z),e0 in(((XM,ZM),np.array([0,(100. if sg>0 else 52.),(215. if sg>0 else 172.)])),((XP,ZL),np.array([0,sg*66.,18.]))):      # цепочки вынесены из-под рычагов, как на чертеже
        T=frame((x,sg*171.4,z),(0,sg,0))
        for row,p,s,d in((24,ax14,0,0),(25,F.P(25),0,30),(26,bs16,2.02,50),(27,SPC,15.2,66),(28,F.P(28),17.8,84),(29,n10,21.1,102)): F.add(row,p,T@Tr(0,0,s),ex=e0+[0,sg*d,0])
# усилитель 11 под трубой и буферы
def stiff():
    f=rpoly([(-14,-131.8),(-14,131.8),(69,131.8),(69,88),(34,62),(34,-62),(69,-88),(69,-131.8)],[2,2,7,12,14,14,12,7]).translate((XT,0)); return drill(ext(f,4,ZTB-RT-4),[(XT+31,sg*116,0) for sg in(1,-1)],10)
F.add(20,Part(union([stiff()]+[wb((XT+26,sg*131.8,ZTB-RT-4),(XT+58,sg*131.8,ZTB-RT-4),(0,-sg,0),DN,3) for sg in(1,-1)]+[wb((XT+7.5,y,ZTB-RT),(XT+7.5,y+55,ZTB-RT),(1,0,0),UP,3.4) for y in(-105,-27,50)]),BLK),ex=(exB[0],0,exB[2]-14))
bfr=Part(rev([(0,-20),(7,-20),(10.5,-17),(12,-9),(12,0),(5.2,.1),(4.9,.4),(4.9,3.8),(6.8,4.1),(6.2,6),(3,10.5),(0,10.5)]),'rubber'); F.add(21,bfr,[Tr(XT+31,sg*116,ZTB-RT-4) for sg in(1,-1)],ex=(exB[0],0,exB[2]-52))
# ════════ торсион: труба 54, окантовки 13/51, держатель 12, вилка 55 ════════
def tube54():
    s=ycyl(48,XT,ZTB,-139.5,139.5)+ycyl(47,XT,ZTB,-216,216,c=.8)-ycyl(38,XT,ZTB,-230,230); s=s-bx(XT-4,XT+4,201,220,ZTB-40,ZTB+40)                                                                      # левый торец — пазы под держатель
    return s-xz(sector2(90,90-57,90+57).translate((XT,ZTB)),YS-23,YS+23)                                                                                                                            # правый конец — окно под вилку
tor=[bx(XT-8.4,XT+8.4,-197,213.5,ZTB-8.4+2.8*i+.03,ZTB-8.4+2.8*(i+1)-.03) for i in range(6)]                                                                                                        # торсион — пакет 6 пластин 16,8×2,8
F.add(69,asm(('Труба торсиона',union(tube54(),[wring(48,XT,ZTB,sg*138.05,2.6,sg)^bx(XT+5,XT+60,-160,160,ZTB-24,ZTB+14) for sg in(1,-1)]),BLK),('Пластина торсиона',tor,'spring',lambda c:(0,0,-95+4*(c[2]-ZTB)))),ex=exB)
okr=Part(tube(55,47.15,14,c=.8,ci=.8),'nylon'); yr=(141.3,202.0)
F.add(23,okr,[frame((XT,y,ZTB),(0,1,0)) for y in yr],ex=[(0,250,70),(0,232,70)]); F.add(65,okr,[frame((XT,-y,ZTB),(0,-1,0)) for y in yr],ex=[(65,26,166),(65,118,166)])
def holder():
    """держатель торсиона: пробка с квадратом под пакет пластин, шпонками под пазы трубы и крестообразной прорезью внутреннего конца; z=0 — наружный торец, +z внутрь трубы"""
    s=cyl(37.8,36,c=1.2)+(box(7.8,47,14,a='ccl')^cyl(46.8,14,c=.8)); s=s-ext(rect2(17.4,17.4,.8),60,-10)-box(5,60,14,at=(0,0,23),a='ccl')-box(60,5,14,at=(0,0,23),a='ccl'); return s
F.add(22,Part(holder(),'forged'),frame((XT,215.6,ZTB),(0,-1,0),(1,0,0)),ex=(0,135,70))
def fork():
    arm=(un2(h2(circ2(34),circ2(24,(4,50))),h2(circ2(24,(4,50)),circ2(30,(2,84))))-h2(circ2(12.7,(0,84)),circ2(13.8,(-40,90)))).translate((XT,ZTB))
    h=ycyl(34,XT,ZTB,YS-17.5,YS+17.5,c=1); A=[xz(arm,YS-17.5,YS-12.5)-h,xz(arm,YS+12.5,YS+17.5)-h]
    return asm(('Ступица вилки',h-tf(ext(rect2(17.4,17.4,.8),60,-30),frame((XT,YS,ZTB),(0,1,0))),'forged'),('Щека вилки',A,'forged',lambda c:(0,math.copysign(30,c[1]-YS),30)),('Перемычка',bx(XT+9,XT+13,YS-12.5,YS+12.5,ZTB+14,ZTB+52)-h,'forged',(35,0,30)))
F.add(70,fork(),ex=(0,96,156))
# ════════ верхние балки 50, направляющие 37, буферы 49 с сухарями 48 ════════
def beam(right=False):
    s=yz(strip2([(187.75,236),(187.75,ZT-1.25),(215.75,ZT-1.25),(215.75,ZT-34.85),(204,ZT-34.85)],2.5,3),XT-6,31.5)+yz(strip2([(186.6,ZT-1.25),(215.75,ZT-1.25),(215.75,ZT-36.1)],2.5,3),31,XF)
    s=s-ycyl(61,XT,ZTB,100,230); g=ycyl(60.96,XT,ZTB,141,216.9)-ycyl(55.2,XT,ZTB,130,230); u=bx(4.6,7.6,190,214.5,ZU-13.5,ZT-2)-s                                                                                 # гильза трубы торсиона; упор буфера
    s=diff(s,zcyl(8.6,20,200.5,ZT-9,ZT+9),[zcyl(10.2,x,201,ZT-9,ZT+9) for x in(-30,-136)],[ycyl(7,x,ZT-z,210,220) for x,z in((-155,15),(-178,9),(-203,16))])
    if right: c=xz(sector2(90,90-54,90+54).translate((XT,ZTB)),-YS-23,-YS+23); s,g=s-c,g-c
    return asm(('Балка',s,GRY),('Гильза трубы торсиона',g,GRY,(-70,0,0)),('Упор буфера',u,GRY,(0,-45,0)))
bmL=beam(); bmR=beam(True).mirror('y'); F.add(64,bmL,ex=exL)
gu=Part(yz(strip2([(186.6,ZT-3.8),(213.2,ZT-3.8),(213.2,ZT-34.85),(186.6,ZT-34.85)],2.5,2.6),33,XF),GRY); zg=ZT-19.325; FU=Tr(0,0,zg)@Rx(180)@Tr(0,0,-zg)
F.add(51,gu,[I(),FU],ex=[np.add(exL,(62,0,0)),np.add(exR,(62,0,0))])
def buf_up():
    s=bx(12,32,190,211.4,ZU-13.4,ZT-2.6)-xz(poly2([(33,ZU-4.5),(33,ZU+4.5),(25,ZU+2),(25,ZU-2)]),180,220)-bx(26,40,199.7,201.7,ZU-20,ZU+20); return s+zcyl(8.3,20,200.5,ZT-3,ZT+.3)+cyl(11.6,3.4,ZT+.05,7.5).translate((20,200.5,0))      # резиновый буфер с шипом в полку балки
bu=Part(buf_up(),'rubber'); su=Part(ext(rect2(20,25,2),3.9),'steel').tf(frame((7.8,200.6,ZU),(1,0,0),(0,1,0))); MV=Tr(0,-401,0)
F.add(63,bu,[I(),MV],ex=[np.add(exL,(8,-52,-2)),np.add(exR,(8,52,-2))]); F.add(62,su,[I(),MV],ex=[np.add(exL,(-12,-80,-2)),np.add(exR,(-12,80,-2))])
# ════════ боковины 10/57 ════════
ZW=(ZT+145,ZT+222); PIV=lambda s:s-ycyl(12.3,*PB,205,225)
def panel():
    """левая боковина: стенка с отогнутой внутрь задней полкой, приварные болты поперечины 7, ось гребёнки, ушко пружины → (тела, замена для проверки)"""
    pc=rpoly([(-244,ZT-37),(-318,ZT-37),(-336,243),(-342,292),(-342,541),(-300,541),(-290,531),(-245,ZT+150),(-257,ZT+112),(-260,ZT+75),(-252,ZT+15)],[3,10,12,10,9,10,7,22,16,16,14])
    s=ext(strip2([(-200,218.5),(-340.5,218.5),(-340.5,188)],3,5),400,190)^xz(pc,185,222); s=s-yz(poly2([(170,560),(170,505),(188,514),(207,541.2),(207,560)],6),-350,-338)
    s=PIV(s)-ycyl(8,-271,ZT+105,205,225)-ycyl(10,*PC,205,225); B=[];Q=[]
    for z in ZW: r,q=rod_(8,1.25,12,frame((-346.9,202,z),(-1,0,0))); h=xcyl(20,202,z,-339.05,-335.6,c=.05,c2=1.4)+xcyl(7.9,202,z,-347.1,-339); B.append(r+h); Q.append(q+h); s=s-xcyl(8.2,202,z,-345,-336)
    r,q=rod_(10,1,10.8,frame((PC[0],213.7,PC[1]),(0,-1,0))); sh=ycyl(12,*PC,213.55,217.05)+ycyl(9.9,*PC,217,220.7,c=.05,c2=.6); B.append(r+sh); Q.append(q+sh)
    e=yz(rpoly([(217.0,336),(217.0,374.6),(195,374.6),(195,360),(206,336)],[.2,.2,4,6,5]),-260,XPL)-xcyl(4.6,199,367.8,-270,-250); return s,e,B,Q
s,e,B,Q=panel(); W=union(wring(61,XT,ZTB,216.95,2.8,-1)-bx(-340,-240,200,230,190,ZT-36.8),wb((-248.3,216.9,ZT-34),(-251.5,216.9,ZT-3),(1,0,0),(0,1,0),3.2))
SB=lambda s,e,B,*x: asm(('Боковина',s,GRY),('Ушко пружины',e-s,GRY,(0,-30 if e.bounding_box()[1]>0 else 30,0)),('Болт приварной М8',B[:2],'zinc',(-45,0,0)),('Ось гребёнки',B[2],'zinc',(0,-45 if e.bounding_box()[1]>0 else 45,0)),*x,proxy=PQ_)
PQ_=union(s,e,Q); F.add(16,lite(SB(union(s,W)-union(B),e,B),low=[(PQ_,GRY)]),ex=exL)
def screw_bracket():
    """кронштейн регулировочного винта на правой боковине: передний лист с замочным вырезом под ограничитель, внутренняя стенка до гильзы, верхняя полка (y<0)"""
    f=rpoly([(-217.3,300),(-217.3,374.6),(-195,374.6),(-195,356),(-190,352),(-152,352),(-152,300)],[.2,.2,4,4,4,2,2])-un2(circ2(34.6,(-199,ZSC)),rect2(20,26.5,0,(-189,ZSC)),circ2(26.5,(YS,ZSC)))
    s=yz(f,-260,XPL)-xcyl(4.6,-199,367.8,-270,-250); i=xz(rpoly([(XPL,352),(XPL,297),(-272,262),(-307,262),(-307,352)],[2,8,8,2,2]),-155,-152)-ycyl(61,XT,ZTB,-160,-140); return union(s,i,ext(rpoly([(XPL,-217.3),(XPL,-152),(-318,-152),(-318,-217.3)],[1,1,8,1]),3,349))
br=screw_bracket(); pq=union(mir(s),br,[mir(x) for x in Q]); PQ_=pq; s_=mir(union(s,W)-union(B)); F.add(72,lite(SB(s_,mir(e),[mir(x) for x in B],('Кронштейн регулировочного винта',max((br-s_-mir(e)).decompose(),key=lambda q:q.volume()),GRY,(0,60,0))),low=[(pq,GRY)]),ex=exR)
# ════════ механизм подрессоривания (строка 2 «в сборе»): правая балка, не выделенная в таблице ════════
F.add(2,bmR,ex=exR)
F.notes.append('Правая балка в таблицу не внесена (есть только левая, поз. 50) — построена в строке 2 «Механизм подрессоривания в сборе»; сам торсион (пакет 6 пластин 16,8×2,8) показан вместе с трубой 54')
# ════════ регулировка торсиона: 38–47 ════════
SF=frame((XPL,YS,ZSC),(1,0,0),(0,0,1)); exV=lambda d:(d,-10,291)                    # z — вперёд от листа кронштейна, x — вверх, y — наружу вправо
def screw45():
    n=cyl(16.9,35.5,-9,c=.6)-union([box(9,30,7,at=(sg*(6.5+4.5),0,19.6),a='ccl') for sg in(1,-1)]); r,q=rod_(16,3,90.2,Tr(0,0,-8.9)@Rx(180),1.8); h=tf(fast.tap(8,1.25,17),Tr(0,0,10))+cyl(8.8,1,25.6,n=16); h2_=cyl(6.6,17,10,n=16)
    return Part((n+r)-h,'steel_bright',low=[((n+q)-h2_,'steel_bright')],proxy=(n+q)-h2_)
F.add(59,screw45(),SF,ex=exV(317))
F.add(58,Part(rev([(8.65,-7),(15.6,-7),(16,-6.6),(16,-3.1),(13.1,-3.1),(13.1,.1),(17,.1),(17,5.9),(16.4,6.5),(8.65,6.5)]),'steel'),SF,ex=exV(388))
sp43=fast.washer(di=17.4,do=30,t=1.7,mat='bronze',c=.3); F.add(57,sp43,[SF@Tr(0,0,6.55),SF@Tr(0,0,17.85)],ex=[exV(436),exV(494)])
F.add(56,rot.thrust_bearing(17,30,8.6,cover=True),SF@Tr(0,0,8.3),ex=exV(466))
TOOTH=circ2(33)-un2([circ2(5.6,(16.9*math.cos(pi*i/6),16.9*math.sin(pi*i/6)),n=16) for i in range(12)])
F.add(55,Part(ext(TOOTH-(circ2(17.1)^rect2(13.2,30)),7,19.6),'steel'),SF,ex=exV(508))
def handle():
    """рукоятка-трещотка: ступица с внутренними зубьями под звёздочку 41 и выемкой под подшипник, ручка с выемкой под палец"""
    d=np.array([-math.sin(math.radians(8)),math.cos(math.radians(8)),0]); P=[d*t+[0,0,20.5] for t in(12,30,38,62,100,109)]; g=sdf.sunion(sdf.scyl(45,16.5,12,2.0),sdf.ssweep(P,[(16,13,4),(20,15,6),(22.5,20,9),(23.5,21.5,10.5),(23.5,21.5,10.5),(20,18,8.5)],up=(1,0,0)),k=3).cast(res=1.5)
    c=hull(*[tf(cyl(2,.01),Tr(*(d*t+[a,0,b]))) for t,a,b in((34,-7.5,32.5),(34,7.5,32.5),(84,0,32.5),(35,-6.5,26.5),(35,6.5,26.5))])
    return diff(g,cyl(36.6,7.3,11.9),ext((circ2(35)-un2([circ2(5.0,(17.2*math.cos(pi*i/6),17.2*math.sin(pi*i/6)),n=16) for i in range(12)])),20,19),cyl(37,9,26.7),c)
hn=handle(); F.add(54,Part(hn,'plastic_black',proxy=hn-cyl(33.2,30,10)),SF,ex=exV(556))
org=rot.oring(30.2,2.9); F.add(49,org,[SF@Tr(0,0,12.4),SF@Tr(0,0,15.4)],ex=[exV(528),exV(536)])
F.add(53,Part(rev([(4.4,26.8),(18,26.8),(18.2,27.2),(17.6,28.9),(11,29.3),(4.4,29.3)]),'zinc'),SF,ex=exV(588)); F.bolt_up([SF@Tr(0,0,29.3)@Rz(90)],0,top=[15,52],ex=exV(606))
bt=ycyl(25,XT,ZSC,YS-12.3,YS+12.3,c=1)+ycyl(12.3,XT,ZSC,YS-25,YS+20.5,c=1)-zcyl(3.6,XT,YS-21.4,ZSC-10,ZSC+10); Tb=frame((XT-20,YS,ZSC),(1,0,0))@Rz(250)      # поворот метчика — чтобы витки втулки попали во впадины винта
F.add(60,Part(bt-tf(fast.tap(16,3,40),Tb),'steel_bright',proxy=bt-tf(cyl(14.2,40),Tb)),ex=(232,-10,294)); F.add(61,fast.cotter(3.2,20,hole_l=12.8),frame((XT,YS-21.4,ZSC+6.6),(1,0,0),DN),ex=(208,-10,340))
# ════════ поперечина амортизатора 7 и амортизатор 2–6 ════════
def cross7():
    """поперечина: концевые полки с отверстиями, стенка со ступенькой 4 мм вперёд, верхняя полка назад (отверстие амортизатора), нижняя полка вперёд по дуге — к середине стенка ниже"""
    zb_=lambda y: 398.-26.*np.abs(y)/186.; Y=np.array([-182.,-60.,0.,60.,182.]); web=poly2(np.r_[np.c_[Y,zb_(Y)-1.2],[(182.,470.),(-182.,470.)]]); pl=strip2([(-343.25,217),(-343.25,186),(-339.25,180),(-339.25,-180),(-343.25,-186),(-343.25,-217)],2.5,3)
    s=ext(pl,150,350)^yz(un2(web,rpoly([(-216.5,380),(-216.5,478),(-180,478),(-180,380)],[7,7,1,1]),rpoly([(216.5,380),(216.5,478),(180,478),(180,380)],[7,7,1,1]),rect2(362,20,0,(0,470))),-400,-300)
    top=xz(strip2([(-339.25,468),(-339.25,479.75),(-390,479.75)],2.5,4),-179,179)^ext(rpoly([(-338,-179),(-338,179),(-349,179),(-383,30),(-383,-30),(-349,-179)],[.5,.5,2,30,30,2]),400,200)
    P=np.array([(-179.,zb_(-179.)),(-60.,zb_(-60.)),(0.,398.),(60.,zb_(60.)),(179.,zb_(179.))]); low_=yz(strip2(P,2.5,[0,40,60,40,0]),-341,-328)^ext(rpoly([(-341,-179),(-341,179),(-328,179),(-328,-179)],[.5,.5,9,9]),400,200)
    fil=union([loft([[(-338.2,a[0],a[1]+.9),(-335.2,a[0],a[1]+.9),(-338.2,a[0],a[1]+3.9)],[(-338.2,b[0],b[1]+.9),(-335.2,b[0],b[1]+.9),(-338.2,b[0],b[1]+3.9)]]) for a,b in zip([(-178.,zb_(-178.)),(0.,398.)],[(0.,398.),(178.,zb_(178.))])])
    s=union(s-bx(-350,-330,-179,179,478.5,500),top,low_,fil)
    return diff(s,[xcyl(22,sg*163,403,-350,-325) for sg in(1,-1)],[xcyl(9,sg*202,z,-350,-325) for sg in(1,-1) for z in ZW],zcyl(15.5,XD,0,470,490))
F.add(13,Part(cross7(),GRY),ex=ex7); F.bolt_up([frame((-344.5,sg*202,z),(-1,0,0)) for sg in(1,-1) for z in ZW],0,top=[15,14],ex=(ex7[0]-6,0,ex7[2]),gap=1.3)
exD=(50,0,250); z0,z1=ZST,478.5
bi=Part(rev([(5.3,-1.9),(7.4,-1.9),(7.4,0),(11,0),(12.2,1.6),(12.2,3.6),(10.6,5),(12.2,6.4),(12.2,8.4),(11,10),(5.3,10)]),'rubber'); bo=Part(rev([(5.3,0),(10.4,0),(12.2,1.8),(12.2,7.6),(10.6,10),(5.3,10)]),'rubber'); ws=Part(rev([(5.2,.9),(9,.9),(13.6,-1.2),(14,.6),(9.4,3),(5.2,3)]),'zinc')
def damper():
    """двухтрубный амортизатор: резервуар, рабочий цилиндр с донным клапаном, поршень с гайкой на штоке, направляющая, сальник, обойма с канавками"""
    n=28; b,t=z0+10,z1-10; zp=262.
    out=rev([(0,b),(7.2,b),(8,b+.8),(8,b+6.5),(9,b+6.5),(13.5,b+10),(13.5,361),(12.2,361),(12.2,b+12),(10,b+10.5),(0,b+10.5)],n); inn=rev([(9,b+18.6),(10.3,b+18.6),(10.3,352),(9,352)],n); kd=rev([(0,b+12.6),(9.6,b+12.6),(11.9,b+13.4),(11.9,b+15),(10.2,b+18.5),(8.95,b+18.55),(8.9,b+21),(0,b+21)],n)-union([cyl(2.6,20,b+10,n=8).translate((5.4*math.cos(a),5.4*math.sin(a),0)) for a in np.arange(4)*pi/2])
    pis=rev([(5.05,zp),(8.6,zp),(8.6,zp+3),(8.0,zp+3),(8.0,zp+5),(8.9,zp+5),(8.9,zp+11),(8.4,zp+12),(5.05,zp+12)],n)-union([cyl(2.4,20,zp-2,n=8).translate((6.6*math.cos(a+.4),6.6*math.sin(a+.4),0)) for a in np.arange(4)*pi/2]); rg=rev([(8.05,zp+3.1),(8.95,zp+3.1),(8.95,zp+4.9),(8.05,zp+4.9)],n); pn=hexp(12,5,zp-5.1)-cyl(7.9,9,zp-7,n=16)
    rd=cyl(10,t-7.5-zp-12,zp+12,n=24)+cyl(9.9,12.2,zp-.1,n=24)+cyl(7.8,8,zp-7,c=.8,c2=0,n=16); gd=rev([(5.1,346),(8.9,346),(8.9,352.1),(12.1,352.1),(12.1,360.8),(5.1,360.8)],n); sl_=rev([(5.05,361.3),(11.8,361.3),(11.8,368),(6.4,368),(5.05,365.5)],n)
    g=rev([(13.55,356.5),(14,357),(14,366),(13,367),(13,371),(14,372),(14,381),(12,384),(5.3,384),(5.3,368.3),(12,368.3),(12,361.1),(13.55,361.1)],n); tp=cyl(18,7.5,t-7.5,c=1)
    r1,q1=rod_(10,1.25,17,frame((0,0,b-17.4),DN)); r2,q2=rod_(10,1.25,17.5,Tr(0,0,t+17.4)); s1,s2=cyl(9.9,17.7,b-17.6),cyl(9.9,17.7,t-.1); full=union(cyl(16,7,b),cyl(27,361-b-9,b+9),cyl(28,27.5,356.5),cyl(10,t-7.5-380,380),tp,s1,s2,q1,q2)
    return asm(('Корпус амортизатора',out,BLK),('Шпилька нижняя',union(s1,r1),'zinc',(0,0,-45)),('Клапан донный',kd,'steel',(70,0,0)),('Цилиндр рабочий',inn,'steel',(70,0,35)),('Гайка поршня',pn,'zinc',(140,0,15)),('Поршень',pis,'steel_bright',(140,0,32)),
        ('Кольцо поршневое',rg,'bronze',(140,0,47)),('Шток',rd,'chrome',(140,0,75)),('Шпилька верхняя',union(tp,s2,r2),'zinc',(140,0,105)),('Направляющая штока',gd,'bronze',(200,0,-20)),('Сальник штока',sl_,'rubber',(200,0,10)),('Гайка корпуса',g,'steel_dark',(200,0,40)),low=[(cyl(27,361-b-9,b+9,n=14),BLK),(cyl(28,27.5,356.5,n=14),'steel_dark'),(cyl(10,t-380,380,n=10),'chrome'),(union(cyl(10,17.5,b-17.5,n=10),cyl(10,17.5,t,n=10),cyl(18,7.5,t-7.5,n=12)),'zinc')],proxy=full)
dm=damper(); T=Tr(XD,0,0); F.add(12,dm,T,ex=exD)
for z,zz,d in((z0,z0-2,-1),(z1,z1+2.5,1)):       # d: наружу от амортизатора; пакет: буфер внутренний | лист | буфер наружный, шайба, гайка
    A=T@Tr(0,0,z)@(I() if d<0 else Rx(180)); Bq=T@Tr(0,0,zz)@(Rx(180) if d<0 else I()); E=np.array(exD,float)
    F.add(11,bi,A,ex=E+[0,0,d*12]); F.add(10,bo,Bq,ex=E+[0,0,d*24]); F.add(9,ws,Bq@Tr(0,0,10.05),ex=E+[0,0,d*38]); F.add(8,F.P(8),Bq@Tr(0,0,13.1),ex=E+[0,0,d*56])
# ════════ наклон спинки: гребёнки 52, пружины 56, болты 58, кронштейны 59 ════════
def pol(r,a): a=math.radians(a); return (PB[0]+r*math.sin(a),PB[1]-r*math.cos(a))
def comb():
    """гребёнка: рычаг на оси боковины с окном, на нижней кромке которого 5 впадин под палец кронштейна; нижняя полка, ушко пружины, передний упор под палец (левая)"""
    pq=lambda r,a: pol(r,a+DQ); arc=lambda r,a,b,n=12:[pq(r,t) for t in np.linspace(a,b,n)]; body=un2(poly2(arc(116,4,31)+arc(151.5,31,4)),h2(circ2(23,PC),poly2([pq(121,3.5),pq(121,8),pq(149,8),pq(149,3.5)])),h2(circ2(15,pq(136,29.5)),circ2(11,pq(139,35.0))))
    A,Bp=np.array(pq(150,7.5)),np.array(pq(150,27.5)); u=unit(Bp-A); n=np.array([-u[1],u[0]]); body=body-poly2([A-u*1.,Bp+u*22,Bp+u*22-n*30,A-u*1-n*30]); win=un2(poly2(arc(120.5,6.4,29.2)+arc(R0-1,29.2,6.4)),[h2(circ2(8.6,pol(R0,A0+4.5*k)),circ2(8.6,pol(R0-6,A0+4.5*k))) for k in(-1,0,1,2,3)])
    s=xz(body-win-circ2(12.3,PC),213.7,216.7)+xz(poly2([A,Bp,Bp+n*3,A+n*3]),197,216.7)+xz(un2(h2(circ2(9,(-302,367)),circ2(9,(-302,378.5))),h2(circ2(9,(-302,378.5)),circ2(6.4,(-280,382.6))))-circ2(4.4,(-302.4,366.8)),197,200)
    return s+xz(poly2([pq(r_,a_) for r_,a_ in((145,33.6),(145,34.9),(134,37.6),(134,36.3))]),200,216.7)
cb=comb(); F.add(67,Part(cb,'zinc_white'),ex=np.add(exL,(16,-34,-4))); F.add(66,Part(mir(cb),'zinc_white'),ex=np.add(exR,(16,34,-4)))
for sg,e in((1,exL),(-1,exR)): F.add(29,n10,frame((PC[0],sg*213.5,PC[1]),(0,-sg,0)),ex=np.add(e,(16,-sg*62,-4)))
p0,p1=(-301.2,198.5,367.6),(-256.8,198.5,372.0); Ts,Ls=along(p0,p1,x=UP); sp56=rot.spring_ext(8,1.35,Ls,hook='loop',a=90)
F.add(71,sp56,[Ts,Tr(0,-397,0)@Ts],ex=[np.add(exL,(20,-34,-24)),np.add(exR,(20,34,-24))])
RHO=9.0; TB=frame((PB[0],0,PB[1]),(math.cos(math.radians(RHO)),0,math.sin(math.radians(RHO))),(0,1,0))          # оси спинки: x — влево, y — вверх по спинке, z — вперёд; начало на оси наклона
NF=-26.0; FIX=[(183.0,2.0),(183.0,-122.0)]                                        # плоскость крепления кронштейнов к основанию спинки (передняя грань полки) и точки крепления
def brk59():
    """кронштейн спинки (левый): боковая стенка с отверстием оси и пальцем в гребёнку, задняя полка, нижняя полка с вырезом"""
    q=strip2([(211.8,40),(211.8,NF-3.9),(197.5,NF-3.9),(192.8,NF-1.5),(172,NF-1.5)],3,[0,4.5,3,3,0]); s=on('zx',ext(poly2([(b,a) for a,b in q.to_polygons()[0]]),190,-155))                                                                     # профиль (x,z) вдоль y
    side=rpoly([(NF-7,3),(NF+5,16),(3,16),(12,6),(12,-68),(1,-134),(-6,-140),(NF-7,-138.3)],[5,9,8,6,40,4,4,.5]); back=rpoly([(170,12),(159,-131),(169,-138.3),(214,-138.3),(214,4),(196,16)],[6,7,6,.5,.5,10])
    s=s^Manifold.extrude(side,260).transform(np.array([[0,0,1,0],[0,1,0,0],[1,0,0,0]],float))^ext(back+rect2(60,200,0,(239,-60)),120,NF-20)
    b=on('zx',ext(rpoly([(NF-2,184),(NF-2,211),(-7,211),(-9,204),(-17,186)],[1,.5,.5,7,8]),2.4,-139.4)); s=s+b-hull(tf(ball(17),Tr(209,-64,NF)))                                                                 # нижняя полка у стенки и отверстие на сгибе
    P=lambda x,y,z:frame((x,y,z),(1,0,0)); s=s-tf(cyl(12.3,40,-20),P(210,0,0)); vt=tf(tube(24,12.3,3.6,c=.5),P(213.25,0,0))-s
    pn=union(tf(cyl(8,9.4,c2=.8),P(207.4,PIN[1],PIN[0])),tf(cyl(10.6,2.6,c=.5),P(207.6,PIN[1],PIN[0])))
    rv=[union(tf(cyl(8,NR-(-29.0),-29.0),Tr(x,y,0)),tf(rev([(0,-32.6),(4.5,-32.6),(7.2,-30.6),(7.2,-28.95),(0,-28.95)],16),Tr(x,y,0)),tf(cyl(12.4,2.4,NR-.05,c2=.9),Tr(x,y,0))) for x,y in FIX]; s=drill(s,[Tr(x,y,NF) for x,y in FIX],8.1)
    return asm(('Кронштейн',s-pn-union(rv),GRY),('Втулка оси',vt,GRY,(40,0,0)),('Палец гребёнки',pn,'zinc',(45,0,0)),('Заклёпка',rv,'zinc',(0,0,45)))
pinm=np.array(pol(R0,A0)); PIN=(float((pinm-PB)@[math.cos(math.radians(RHO)),math.sin(math.radians(RHO))]),float((pinm-PB)@[-math.sin(math.radians(RHO)),math.cos(math.radians(RHO))])); NR=-23.9      # палец в осях спинки (z,y); передняя грань листа под заклёпкой
bk=brk59(); F.add(75,bk,TB,ex=np.add(exL,(-60,-40,-10))); F.add(74,bk.mirror('x'),TB,ex=np.add(exR,(-60,40,-10)))
def bolt58():
    """болт-ось наклона спинки: накатанная головка, гладкая шейка Ø12, резьба М10×1 под гайку с контргайкой; z=0 — под головкой, стержень вниз"""
    k=tf(rot.knurl(27,9.5,'straight',pitch=2.6,c=1.0),Tr(0,0,.05)).bodies[0][0]; k=k+cyl(22,1.4,9.3,c2=.6)-box(30,2.2,3,at=(0,0,8.6),a='ccl')-cyl(10,7,-1); n=cyl(10,5.9,.0)+cyl(12,9.95,-9.9); r,q=rod_(10,1,16.6,frame((0,0,-9.7),DN)); return asm(('Головка накатная',k,'zinc',(0,0,30)),('Ось резьбовая',n+r,'zinc'),proxy=union(cyl(26.4,10.7,.05),n,q))
b58=bolt58()
for sg,e in((1,exL),(-1,exR)):
    T=frame((PB[0],sg*220,PB[1]),(0,sg,0)); F.add(73,b58,T,ex=np.add(e,(0,sg*14,58)))
    for i in(0,1): F.add(29,n10,T@Tr(0,0,-9.95-6.05*i)@Rx(180),ex=np.add(e,(0,-sg*(34+22*i),58)))
# ════════ мягкие части ════════
TC,TP=2.2,1.2                                                                    # толщина обивки и листа основания
def soft(cs,H,re,crown,panel,n,G=6.5,res=2.8,dp=5.0):
    """мягкая форма по контуру cs: отвесные бока, закруглённая кромка re, прострочка n валиков в средней вставке (ширина,длина,cx,cy), строчка и кант → ([(тело,материал)…] обивки толщиной TC, полость под набивку)"""
    cs=cs.simplify(.04); d2=sdf._sh(cs); b=cs.bounds(); lo,hi=b[:2],b[2:]; cx0,cy0=(lo[0]+hi[0])/2,(lo[1]+hi[1])/2; W,L=hi[0]-lo[0],hi[1]-lo[1]; pw,pl,px,py=panel; pit=pl/n; y0=py-pl/2
    ss=lambda t:(lambda u:u*u*(3-2*u))(np.clip(t,0,1)); f1=lambda q,o:np.maximum(0,1-q/o)**2.4
    def gr(X,Y,q):
        a=np.abs(X-px)-pw/2; b=np.abs(Y-py)-pl/2; k=(Y-y0)/pit; s=np.abs(k-np.round(k))*pit; ins=(a<0)&(b<0); g=f1(s,pit/2)*ins; e=f1(np.sqrt(np.maximum(a,0)**2+np.maximum(b,0)**2),9.0); ei=np.maximum(f1(np.abs(a),11.0),f1(np.abs(b),pit/2)); return np.maximum(np.where(ins,1-(1-g)*(1-ei),e),.30*f1(np.abs(q+re+2.),9.0))
    def fs(X,Y,Z):
        c=crown*np.maximum(0,1-(2*(X-cx0)/W)**2)*np.maximum(0,1-(2*(Y-cy0)/L)**2); z=Z-c*np.clip(Z/H,0,1); q=d2(X,Y); return np.where(z>H*.5,sdf._L2(q,z-H,re),q)+G*gr(X,Y,q)*ss((z-(H-re))/(.6*re))
    o=sdf.sfunc(lambda X,Y,Z:np.maximum(fs(X,Y,Z),-Z),(lo[0],lo[1],0),(hi[0],hi[1],H+crown)).cast(res=res,simplify=.12*res); i=sdf.sfunc(lambda X,Y,Z:np.maximum(fs(X,Y,Z)+TC,-(Z+3)),(lo[0]+TC*.5,lo[1]+TC*.5,-3),(hi[0]-TC*.5,hi[1]-TC*.5,H+crown-TC*.4)).cast(res=res,simplify=.12*res)
    def top(Q):
        a=np.full(len(Q),H*.5); b=np.full(len(Q),H+crown+4.)
        for _ in range(24): m=(a+b)/2; k=fs(Q[:,0],Q[:,1],m)<0; a=np.where(k,m,a); b=np.where(k,b,m)
        return np.c_[Q,a]
    cov=max((o-i).decompose(),key=lambda q:q.volume()); cov=cov+ext(cs-cs.offset(-5.9),TC)+ext(cs.offset(-3.7)-cs.offset(-5.9),11); P=ext(rect2(pw,pl,0,(px,py)),H,H*.45); L_=[(cov-P,'vinyl'),(cov^P,'fabric')]                    # подгиб обивки вокруг борта основания
    for sg in(1,-1): L_+=sdf.stitches(top(np.stack([np.full(60,px+sg*(pw/2+6.5)),np.linspace(y0,y0+pl,60)],1))+[0,0,.35],pitch=11,d=1.4).bodies
    q=np.asarray(cs.offset(.35).simplify(.15).to_polygons()[0]); L_.append((pipe(np.c_[q,np.full(len(q),H-re+1.)],dp,r=0,n=8,closed=True),'plastic_grey')); return L_,i
def cover(L_):
    """обивка: средняя вставка, пришитая к кожзаму (строчка — вместе с ним), и кант по кромке"""
    g=lambda *k:[(b,m) for b,m in L_ if m in k]; k=g('plastic_grey')[0][0]; return asm(('Обивка из кожзама',Part([(g('vinyl')[0][0]-k,'vinyl')]+[(b,'plastic_white') for b,_ in g('plastic_white')])),('Вставка средняя',g('fabric')[0][0]-k,'vinyl',(0,0,55)),('Кант',k,'vinyl',(0,0,28)))
def shrink(s,W,L,cy,H,g=.15): return s.translate((0,-cy,-16.)).scale((1-2*g/W,1-2*g/L,1-g/(H-16))).translate((0,cy,16.))      # набивка чуть меньше полости
def pill(w,h,r,c): x,y=c; return poly2([q[:2] for q in round_path([(x-w/2,y-h/2,0),(x+w/2,y-h/2,0),(x+w/2,y+h/2,0),(x-w/2,y+h/2,0)],r,closed=True,step=18)])      # контур зига
def pan(cs,beads=(),floor=(14.8,16.0)):
    """штампованное основание под обивку: дно, борт вниз, зиги; контур cs — по наружной поверхности обивки"""
    a=cs.offset(-TC-.2).simplify(.05); s=sdf.bevel(a,floor[1]-TC-.2,TC+.2,c=2.0,round_=True,n=3)-ext(a.offset(-TP),floor[0]-TC-.2,TC+.19)
    for z,h in beads: s=s-ext(z,20,floor[0]-5)+(ext(z,h+TP,floor[0]-h)-ext(z.offset(-TP),h+5,floor[0]-h+TP))      # зиги вниз
    return s
def clip():
    """держатель фланцевый: пружинная скоба, зажимающая подогнутую обивку на борту основания; x — наружу от борта, z — вверх, z=0 — низ обивки"""
    return Part(xz(strip2([(1.25,9.5),(.62,7.5),(.62,-.42),(-6.62,-.42),(-6.62,9),(-7.9,11.5)],.7,.8),-7,7)-box(3,5.4,5,at=(-6.6,0,4.6),a='ccc'),'spring')
CL=clip()
def around(cs,c,A):
    """рамки на контуре cs по лучам из точки c под углами A: x — наружу от контура"""
    P=np.asarray(cs.to_polygons()[0]); Q=np.roll(P,-1,0); o=[]
    for a in A:
        d=np.array([math.cos(math.radians(a)),math.sin(math.radians(a))]); e=Q-P; den=d[0]*e[:,1]-d[1]*e[:,0]; w=P-np.asarray(c,float); den=np.where(np.abs(den)<1e-9,1e-9,den); t=(w[:,0]*e[:,1]-w[:,1]*e[:,0])/den; u=(w[:,0]*d[1]-w[:,1]*d[0])/den
        i=int(np.argmax(np.where((t>0)&(u>=-1e-6)&(u<=1+1e-6),t,-1))); k=np.asarray(c)+d*t[i]; v=unit(e[i]); o.append(frame((k[0],k[1],0),UP,(v[1],-v[0],0)))
    return o
# — подушка 60 —
TILT=4.3; ct,st_=math.cos(math.radians(TILT)),math.sin(math.radians(TILT)); ZC=ZT+1.0; TCU=frame((-215+215*ct,0,ZC+215*st_),(-st_,0,ct),(0,-1,0)); INV=inv(TCU)      # оси подушки: x — вправо, y — вперёд, z — вверх; задний нижний край на балках
CC=rect2(500,430,128); exC=np.array([505.,0,1085.]); L_,inn=soft(CC,84,31,5,(243,372,0,0),9)
F.add(77,lite(cover(L_)),TCU,ex=exC+[0,0,130])
zc=[(pill(300,60,26,(0,120)),6),(pill(300,60,26,(0,-110)),6),(pill(60,110,26,(-150,5)),6),(pill(60,110,26,(150,5)),6)]; pn=pan(CC,zc)
fm=shrink(inn^ext(CC.offset(-TC-1.4),200,16.05),500,430,0,86); F.add(78,lite(Part(fm,'foam')),TCU,ex=exC)
def cfoot(x):
    """стойка подушки на балке: коробочка до дна основания с фиксирующим штырём в отверстие балки (в осях сиденья)"""
    b=poly2([(-16,-9),(-13,-12),(13,-12),(16,-9),(16,9),(13,12),(-13,12),(-16,9)]); q=ext(b-b.offset(-2),60,ZT+.1)+ext(b,2,ZT+.1); q=q.translate((x,0,0))^tf(box(2000,2000,400,a='cch'),TCU@Tr(0,0,14.75)); return union(q,rev([(0,ZT-9),(3,ZT-9),(4.6,ZT-6.5),(3.8,ZT-3.6),(4.9,ZT-2.6),(4.9,ZT+1),(0,ZT+1)],16).translate((x,0,0)))
ft=[tf(cfoot(x).translate((0,sg*201,0)),INV) for x in(-30,-136) for sg in(1,-1)]; F.add(79,lite(asm(('Основание',pn,BLK),('Опора подушки',ft,BLK,(0,0,-50)))),TCU,ex=exC-[0,0,110])
F.add(5,CL,[TCU@t for t in around(CC,(0,0),[i*360/13+7 for i in range(13)])],ex=exC-[0,0,55])
# — спинка 1 —
YB0,ZB0=-141.0,-25.3; TBB=TB@Tr(0,YB0,ZB0); INB=inv(TBB); CB=rpoly([(-149,0),(149,0),(207,62),(181,490),(-181,490),(-207,62)],[18,18,22,105,105,22]); exBk=np.array([-95.,0,560.])       # оси спинки: x — влево, y — вверх, z — вперёд, z=0 — задний край обивки
nd=np.array(vec(TB,(0,0,1))); L_,inn=soft(CB,104,32,6,(226,412,0,240),9)
pk=[tf(cyl(27,40),frame((sg*193.8,-YB0,-ZB0),(sg,0,0))) for sg in(1,-1)]                                                                                                                             # карманы под гайки осей наклона
ear=lambda sg:ext(rpoly([(150,8),(166,33),(200,27),(200,7),(160,6)],[4,4,5,5,4]),2,NF-ZB0+.1)
slit=[ext(poly2([(sg*146,3),(sg*163,37),(sg*204,31),(sg*204,3)]),8,-2) for sg in(1,-1)]
F.add(4,lite(cover([(diff(b,pk,slit) if m!='plastic_white' else b,m) for b,m in L_])),TBB,ex=exBk+nd*150)
fb=shrink(inn^ext(CB.offset(-TC-1.4),200,16.05),410,488,245,107); F.add(7,lite(Part(diff(fb,pk),'foam')),TBB,ex=exBk+nd*40)
zb=[(pill(240,50,22,(0,75)),6),(pill(240,50,22,(0,400)),6),(pill(50,200,22,(-95,237)),6),(pill(50,200,22,(95,237)),6)]
def back_pan():
    s=pan(CB,zb); cu=[]
    for sg in(1,-1):
        x,y=sg*FIX[0][0],FIX[0][1]-YB0; s=s-zcyl(25,x,y,5,20); cu.append(rev_sheet([(0,NF-ZB0+.65),(9.5,NF-ZB0+.65),(12.6,15.4),(15,15.4)],TP,2.5,n=24).translate((x,y,0)))                                # чашка до полки кронштейна
        e=ear(1); cu.append((e if sg>0 else e.mirror((1,0,0)))+bx(*sorted((sg*152,sg*166)),*(18,20),NF-ZB0+.1,TC+6))
    s=union(s,cu); return drill(s,[(sg*x,y-YB0,0) for sg in(1,-1) for x,y in FIX],8.1,40,-20)
F.add(6,lite(Part(back_pan(),BLK)),TBB,ex=exBk-nd*70)
F.add(5,CL,[TBB@t for t in around(CB,(0,245),[-115,-90,-65,-7,15,35,66,90,114,145,165,187])],ex=exBk-nd*30)
# ════════ продольная регулировка: стяжка 25, стопор 24, оси 26, пружины 23, ручка 30 ════════
AX=[(-14.0,199.0),(-45.0,202.0)]; SPX=(-108.0,-120.0); ZQ=ZR+.05; exP=np.array([20.,105.,-18.])
def tie25():
    p=ext(rect2(20,338.38,0,(-94,2.19)),2.8,ZQ); s=ext(rpoly([(22,171.4),(22,222),(-128,216),(-128,171.4)],[3,18,10,3]),2.8,ZQ)+bx(-126,-102,171.4,174.2,ZR-16,ZQ+.5); s=diff(s,[zcyl(11.2,x,y,ZR-5,ZR+9) for x,y in AX],[ycyl(3.4,x,ZR-10,168,178) for x in SPX])
    w=[wb((-103.5,sg*y,ZQ),(-84.5,sg*y,ZQ),(0,k,0),DN,2.2) for sg,y,k in((-1,138.0,1),(1,138.0,-1))]; v=[wb((x0,171.35,ZR+2.84),(x0+26,171.35,ZR+2.84),(0,1,0),UP,3) for x0 in(-74,-14)]; s=union(s,v); return asm(('Планка поперечная',union(p,w)-s,GRY),('Кронштейн осей стопора',s,GRY,(0,60,0)))
F.add(35,tie25(),ex=exP)
def stop24():
    z0=ZR-4.2; p=rpoly([(12,190),(12,209),(-60,213),(-127,213),(-127,188),(-98,183),(-52,180),(-36,188)],[4,6,8,5,6,6,3,8]); s=ext(p-circ2(11.3,AX[0])-slot2(17,11.4,90,AX[1]),4,z0)
    s=s+bx(-94,-56,180,184,ZS+.3,z0+.5)+union([bx(x-2.4,x+2.4,172.4,180.5,ZS+.3,ZS+3.6) for x in NT[4:7]])+bx(-126,-102,210,213,z0-12,z0+.5); s=s-union([ycyl(3.4,x,ZR-10,205,216) for x in SPX])      # зубья в пазах направляющей 29, ушко пружин
    r=pipe([(-3,204,z0-4.9),(128,204,z0-4.9),(178,207,z0+11)],10,r=30,n=14); return asm(('Пластина стопора',s,BLK),('Тяга ручки',union(r,wb((-3,199.6,z0),(12,199.6,z0),(0,-1,0),DN,3),wb((-3,208.4,z0),(12,208.4,z0),(0,1,0),DN,3))-s,BLK,(60,0,-30)))
F.add(34,stop24(),ex=exP+[0,26,-34])
def ax26(): a=union(cyl(18,4.6,c=.3,c2=1.2),cyl(11,7.35,-7.35)); r,q=rod_(8,1.25,15.8,frame((0,0,-7.2),DN)); return Part(a+r,'zinc',proxy=a+q)
a26=ax26(); F.add(36,a26,[Tr(x,y,ZQ+2.85) for x,y in AX],ex=exP+[0,0,48]); F.bolt_up([Tr(x,y,ZQ+2.85-7.35)@Rx(180) for x,y in AX],0,top=[15,14],ex=exP+[0,26,-40],gap=1.5)
sp23=rot.spring_ext(8,1.35,212.9-171.5,hook='loop'); F.add(33,sp23,[frame((x,171.5,ZR-10),(0,1,0),UP) for x in SPX],ex=exP+[-60,20,-14])
d30=unit((50,3,15.9)); kn=Part(rev([(0,30),(6.5,30),(8,28.8),(8,14),(7.2,10),(6.4,1),(5.9,0),(5.05,0),(5.05,18),(0,18)]),'plastic_black'); F.add(41,kn,frame(np.array([178,207,ZR-4.2+11])-d30*17.5,d30),ex=exP+[70,26,-20])
# ════════ сборочные строки, порты, примечания ════════
F.skip(1,'ASM',of=[2,3,17,18,19,31,38,39,64,76]); F.skip(3,'ASM',of=[4,5,6,7]); F.skip(76,'ASM',of=[77,78,79])
F.port('сиденье водителя опора',Tr(0,0,0)@Rx(180),'низ подставки сиденья: ложится на подиум/крышу арки (плоскость z=0 в осях сиденья)',L=X1-X0,W=418)
F.port('сиденье водителя болты',[Tr(x,y,4.1) for x,y in EARS],'отверстия Ø11 в лапах подставки под болты М10 к подиуму; +Z — к головке болта, пакет подставки 4,1 мм',d=10,P=1.5,grip=4.1)
F.port('подушка сиденья водителя',TCU@Tr(0,0,89),'верх подушки в середине'); F.port('рукоятка торсиона',SF@Tr(0,0,30),'ось рукоятки регулировки жёсткости (справа)'); F.port('ручка салазок',frame((178,207,ZR+7),d30),'ручка продольного перемещения (слева у переднего края)')
F.notes+=['Поз. 20, 53 и 50 на чертеже подписаны на противоположных сторонах относительно поз. 10/57, 32/34; поставлены по наименованию и чётности номера (…576 правый, …577 левый, …519 левая — слева)',
 'Подставка (стр. 17–19) на чертеже не показана: принята сварной коробкой высотой 94 мм по фотографии места водителя, верх подушки на Z≈1440','Сиденье стоит на крыше левой передней арки; от передней кромки подушки до обода руля ≈73 мм по горизонтали и ≈190 мм по высоте; каркас чёрный, направляющие оцинкованы — как на фотографии',
 'Гайки М10×1 (10 шт.): 4 на осях ножниц, 4 на болтах-осях спинки (гайка и контргайка), 2 на осях гребёнок; гайки М8 (10): 4 салазки, 4 поперечина амортизатора, 2 оси стопора; шайба 8Т (11) — те же места и болт 38',
 'Амортизатор 611-6809010: корпус Ø27, 303 мм между опорами — по месту установки (на чертеже он тоньше и короче); внутреннее устройство двухтрубное',
 'Приняты без источника: пружины 23 (Ø8×41) и 56 (Ø8×45), шплинт 47 — 3,2×20, резьба винта 45 — М16×3, ход салазок ±48 мм, 5 положений наклона спинки по 4,5°',
 'Держатели обивки (25 шт.) разделены: 13 на подушке, 12 на спинке; «Кольцо» 3205-6804760 принято резиновым уплотнением ступицы рукоятки 40',
 'Окантовка 3205-6804592 записана дважды по 2 шт. (поз. 13 и 51): по две втулки-кольца на каждом конце трубы торсиона']
F.notes+=['Основания спинки 3205-6805020 и подушки 3205-6803020 — сплошные чёрные штампованные листы с зигами: отверстий в них ни чертёж, ни фотография не показывают; сзади спинки обивки нет — кожзам подогнут на борт основания и зажат держателями 3205-6803030 (по составу строк каталога); рисунок зигов — допущение','Кант и обивка — чёрно-серый кожзам: таким виден бок спинки и подушки на фотографии места водителя; средняя вставка закрыта водителем, её материал и цвет (тот же кожзам) — допущение','Основание 21: на чертеже ось заднего шарнира на 34 мм ближе к переднему краю; оставлена там, где сходятся длины рычагов и паз направляющих 32/34. Полка амортизатора — выступ за край поддона, как на чертеже',
 'Крепёж подставки к подиуму (4 болта М10) в таблицу рис. 81 не внесён — объявлен порт «сиденье водителя болты»; отверстия совпадают с портом «сиденье водителя» рис. 60']
F.view=[dict(dir='45,35.26',ex=1.0,only='8,9,10,11,12,13,14,15,16,20,21,22,23,24,25,26,27,28,29,30,31,32,33,34,35,36,37,38,39,40,41,42,43,44,45,46,47,48,49,50,51,52,53,54,55,56,57,58,59,60,61,62,63,64,65,66,67,68,69,70,71,72,73,74,75,2',crop=(0,.27,1,1)),dict(dir='45,35.26',ex=0,only='4,77',crop=(0,0,1,.35))]
F.save()
