"""Рис. 82 — сиденья пассажирские: 10 двухместных и 2 одноместных, трубчатые остовы, подушки и спинки на фанере, поручни, панели, крепление к полу, аркам и боковинам.
Оси сиденья: x вперёд, y влево, z вверх от пола (рёбра ковра); начало — под серединой подушки. Размеры сняты с чертежа: точка чертежа u=550−0,573x+0,298y, v=868+0,077x+0,148y−0,624z (направление 62°/15°, 0,646 точки/мм)."""
import sys,os; sys.path.insert(0,os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from registry import *; from layout import *
F=Fig(82); PF,PG,VN,FB='paint_wheel','plastic_black','vinyl','vinyl'      # по фото салона: светло-серые трубы, тёмно-серая искусственная кожа, чёрные панели
sn,cs_=(lambda a:math.sin(math.radians(a))),(lambda a:math.cos(math.radians(a)))
# ════════ опорные размеры ════════
TILT=7.0; s7,c7=sn(TILT),cs_(TILT); t7=s7/c7                  # наклон плоскости сиденья назад
XU=[-1015.0,-1745.0]; ZB=float(port(60,'уголки сидений',default=[Tr(0,1173,1231.4)])[0][2,3])-FLOOR_Z      # полки уголков 60.178 у сидений L1, L2 (середины по X) и их верх от пола
Z0=ZB+.05+12.5/c7+92*t7                                       # высота осей труб сиденья при x=0: труба ложится на заднюю кромку полки уголка
UF,UR=145.0,-154.0                                            # передняя и задняя поперечные трубы (вдоль наклонной плоскости)
YW,YP,YP1=408.0,388.0,186.0                                   # труба у стены (по отверстиям уголков), стойки спинки двух- и одноместных
XP,ZK,AL,RK=-261.0,598.0,15.0,120.0                           # стойка: низ, высота перелома, наклон верха, радиус гиба
MS=Tr(0,0,Z0)@Ry(-TILT)                                       # оси плоскости сиденья: u вперёд, y, w вверх от осей труб
def SP(u,y,w=0.): return (u*c7-w*s7,float(y),Z0+u*s7+w*c7)
# ════════ линия спинки: s — вдоль оси стойки снизу вверх, d — вперёд по нормали ════════
_al=math.radians(AL); SA_=ZK-RK*math.tan(_al/2); SB_=SA_+RK*_al
def BP(s):
    f=float(np.clip((s-SA_)/RK,0,_al)); c,q=math.cos(f),math.sin(f); t=np.array([-q,c]); p=np.array([XP-RK*(1-c),SA_+RK*q])+t*(min(0,s-SA_)+max(0,s-SB_)); return p,t,np.array([c,q])
def bt(s,d,y): p,t,n=BP(s); q=p+n*d; return (q[0],float(y),q[1])
def bfr(s,d,y,sg=-1): p,t,n=BP(s); return frame(bt(s,d,y),(sg*n[0],0,sg*n[1]),(0,1,0))      # рамка: +Z назад (sg=−1) или вперёд
def bst(s0,s1,k=3): return [s0]+[float(s) for s in np.linspace(SA_,SB_,k+1) if s0+1<s<s1-1]+[s1]
def bsw(sec,s0,s1,k=3):
    """протянуть сечение (y,d) вдоль линии спинки от s0 до s1"""
    q=np.asarray(sec.to_polygons()[0] if isinstance(sec,CrossSection) else sec,float); return loft([[bt(s,d,y) for y,d in q] for s in bst(s0,s1,k)])
def bplate(hw,d0,d1,s0,s1,r=14,k=3):
    """гнутая плита спинки: полуширина hw, толщина d0…d1, углы скруглены r"""
    S=bst(s0,s1,k); e=[(r*(1-math.cos(a)),r*(1-math.sin(a))) for a in np.linspace(0,pi/2,4)]; L=[(s0+a,hw-b) for a,b in e]+[(s,hw) for s in S if s0+r+.5<s<s1-r-.5]+[(s1-a,hw-b) for a,b in e[::-1]]
    return loft([[bt(s,d,y) for y,d in((-w,d0),(w,d0),(w,d1),(-w,d1))] for s,w in L])
def xz(P,y0,y1): return on('xz',ext(P if isinstance(P,CrossSection) else poly2(P),y1-y0,-y1))       # контур (x,z) → тело y0…y1
def ucyl(d,u,y,w0,w1,n=None): return tf(cyl(d,w1-w0,w0,n=n),MS@Tr(u,y,0))                          # цилиндр поперёк плоскости сиденья
def ubox(u0,u1,y0,y1,w0,w1): return tf(box(u1-u0,y1-y0,w1-w0,at=(u0,y0,w0),a='lll'),MS)
def big(m): return union([x for x in m.decompose() if x.volume()>1])                                  # без крошек после вычитаний
def lod(p,tol=.9): p.low=[(b.simplify(tol),m) for b,m in p.bodies]; return p
def tapM(d,P,L): return fast._rod(float(d),float(P),float(L),.06,0.,0.,10 if d>6 else 8)            # метчик
# ════════ остовы: труба 25×2 ════════
class Tube:
    def __init__(s,pts,R,D=25.,d=21.): s.P=round_path(pts,R,step=15); s.D,s.d=D,d
    def o(s,e=0.,n=16): return pipe(s.P,s.D+2*e,r=0,n=n)
    def h(s): return pipe(s.P,s.D,s.d,r=0,n=16)
def weld(a,b,e=1.7): return a.o(e,12)^b.o(e,12)               # сварной валик по линии стыка двух труб
EW=np.array([-s7,0,c7]); EU=np.array([c7,0,s7]); SJ=660.0     # нормаль и ось плоскости сиденья; стык стойки остова с поручнем
ZC=Z0+XP*t7
def side_pts(y): return [bt(SJ-.1,0,y),(XP,y,ZK),(XP,y,ZC)]
def strip_(y):
    """полоса 31×3 на стойке: от гиба вверх до нижнего болта спинки (как на чертеже — вторая линия внутри гиба)"""
    sg=1 if y>0 else -1; uc=(XP+11+11*s7)/c7; P=round_path([SP(-212,y-sg*20.5,11),SP(uc,y-sg*20.5,11),(XP+11,y-sg*20.5,546)],[0,44,0],step=15); return sweep(P,rect2(3,31),up=tuple(EW))
def loop(y,xf,xr,z,R=40,D=25.): return Tube([SP(UF-25.1,y,16),(xf,y,z),(xr,y,z),SP(UR,y,16)],[0,R,R,0],D=D)
def lug_(xc,y,z,L=50.,up=None):
    """лапа под уголок боковины: полоса 5 мм — горизонтальная полка под трубой и отогнутое внутрь-вверх крыло, углы скруглены; up — труба высоко над полкой: крыло вертикальное, до середины трубы"""
    o=1 if y>0 else -1; m=on('yz',ext(strip2([(y+o*13,2.5),(y-o*13.5,2.5),(y-o*30,18.5)] if up is None else [(y+o*13,2.5),(y-o*15,2.5),(y-o*15,up)],5,4),L,-L/2)); r=[y+o*14,y-o*34]; return mv(m^ext(rect2(L,34+14,9,(0,(r[0]+r[1])/2)),40,-1),xc,0,z)
SBL,SBU=514.0,711.0                                           # болты М6 спинки: нижние — в стойках остова, верхние — на поручне
STL,STU=496.0,736.0                                           # винты 4×12 облицовочных профилей
def ostov(sym=True,yp=YP,loops=(),holes=(),boss=(),feet=None,spare=False):
    """остов, части — отрезки труб и полос, приваренные друг к другу: sym — главная труба идёт П-образно от стойки до стойки; иначе — как на чертеже: у стены отдельная труба YW, переходящая в заднюю поперечину.
    loops — [(y, xf, xr, z)] петли опор; holes — [(x,y)] болты в нижней трубе; boss — [(x,y,z низа)] резьбовые отверстия М8 лап под болты уголков; spare — вторая лапа ближе к передку, как на чертеже"""
    B=[]; e_=.05                                              # (имя, тело, сплошное тело для врезки следующих труб, вынос)
    put=lambda name,b,sol=None,ex=(0,0,0): B.append((name,b,sol,ex))
    if sym:
        M=Tube(side_pts(-yp)+[SP(UF,-yp),SP(UF,yp)]+side_pts(yp)[::-1],[0,RK,55,55,55,55,RK,0]); N=Tube([SP(UR,-yp),SP(UR,yp)],0)
        put('Труба остова',M.h(),M.o(e_)); put('Поперечина задняя',N.h()+(weld(M,N)^ubox(UR-60,UR+60,-500,500,-40,12.4)),N.o(e_),(-90,0,-30))
    else:
        n=unit(EU+np.array([0,1.,0])); c=np.array(SP(UF,-YW)); k=float(n@c)
        M=Tube([SP(UF,-YW-20),SP(UF,yp)]+side_pts(yp)[::-1],[0,55,55,RK,0]); N=Tube([SP(UF+20,-YW),SP(UR,-YW),SP(UR,yp)],[0,45,0]); P=Tube([SP(UR+4,-yp)]+side_pts(-yp)[::-1],[0,55,RK,0])
        ms=M.o(e_).trim_by_plane(tuple(n),k); cb=box(90,90,90,at=c,a='ccc').trim_by_plane(tuple(n),k)
        mit=(box(60,60,60,at=c,a='ccc').trim_by_plane(tuple(n),k-1.5).trim_by_plane(tuple(-n),-k-1.5)^union(M.o(.8),N.o(.8)))-M.o(-2.1)-N.o(-2.1)      # угол у стены — на ус, шов по стыку
        put('Труба остова',M.h().trim_by_plane(tuple(n),k),ms); put('Труба у стены',union(N.h()-cb,mit,(M.o(1.6,12)^N.o(1.6,12))^box(400,400,400,at=SP(UR+60,yp-60),a='ccc')),N.o(e_)-cb,(-60,-90,0)); put('Стойка спинки',P.h()+weld(P,N),P.o(e_),(-90,0,60))
        g=ext(poly2([(UF-9,-YW+9),(UF-84,-YW+9),(UF-84,-YW+22),(UF-30,-YW+68),(UF-9,-YW+68)],4),4,-2)-cyl(9,20,-10,n=16).translate((UF-32,-YW+32,0)); gus=tf(g,MS)
    def leg(L,E,body):
        """труба опоры: спереди встаёт рядом с передней трубой и заглушена, сзади упёрта снизу в поперечину"""
        for u,y in E: body=body-ubox(u-20,u+20,y-20,y+20,0,30) if u<0 else body
        return union([body]+[weld(M if u>0 else N,L)^ubox(u-32,u+38,y-30,y+30,-40,12.4 if u>0 else 2) for u,y in E]+[ucyl(21.0,u,y,9.8,12.3,16) for u,y in E if u>0])
    lid=lambda L: L.h().trim_by_plane(tuple(-EW),-float(EW@np.array(SP(0,0,12.4))))
    for q in loops:
        if isinstance(q[1],Tube): L,E=q[1],[(UF-25.1,y) for y in q[0]]      # опора поперёк: оба конца под передней трубой
        else: y,xf,xr,z,*r=q; L=loop(y,xf,xr,z,*r); E=[(UF-25.1,y),(UR,y)]
        put('Опора',leg(L,E,lid(L)),L.o(e_),(0,0,-160))
    if feet:                                                  # одноместные: четыре ноги на двух лапах из полосы 30×5; z — низ лап, pads — пятаки под лапами
        z0,fd,pads,hc=feet
        for y in(-140,140): put('Лапа опоры',diff(ext(rect2(416,30,12),5),[cyl(fd,9,-2,n=12).translate((x+6,0,0)) for x in(-130,130)],[cyl(10,9,-2,n=12).translate((x+6,q-y,0)) for x,q in hc if q*y>0]).translate((-6,y,z0)),ext(rect2(416,30,12),5+e_).translate((-6,y,z0)),(0,0,-220))
        for y in(-140,140):
            for u,x in((UF-25.1,160),(UR,-172)):
                L=Tube([SP(u,y,16),(x,y,z0+3)],0); put('Нога',leg(L,[(u,y)],lid(L)^box(900,900,900,at=(0,0,z0+2.5),a='ccl'))+(cyl(30,7,n=16,d2=25)-cyl(21,9,-1,n=16)).translate((x,y,z0)),L.o(e_),(0,0,-120))
        for x,y in pads: put('Пятак',tube(28,fd,z0-.05,.05,n=20).translate((x,y,0)),None,(0,0,-250))
    for y in(-yp,yp): put('Полоса спинки',strip_(y),None,(70,0,40))
    zx=lambda x:Z0+x*t7; LG={}
    for x,y,z in boss: LG.setdefault((y,z),[]).append(x)
    for (y,z),X in LG.items():
        t=M if sym else N; xc=float(np.mean(X)); h=zx(xc)-12.6-z; put('Лапа под уголок',lug_(xc,y,z,up=h+13 if h>6 else None)+(t.o(1.8,12)^(box(46,14,24,at=(xc,y-math.copysign(12,y),z+.3),a='ccl') if h>6 else box(46,40,8,at=(xc,y,z+.3),a='ccl'))),None,(0,0,-60))
    cut=[]
    for q in range(len(B)):
        if B[q][0]=='Лапа под уголок': B[q]=(*B[q][:2],B[q][1],B[q][3])
    if spare: lg=tf(lug_(0,-YW,0),MS@Tr(spare,0,-17.2))+(N.o(1.8,12)^tf(box(46,40,8,at=(spare,-YW,-17),a='ccl'),MS)); put('Лапа под уголок',lg,lg,(0,0,-60)); cut=[tf(tapM(8,1.25,9),MS@Tr(spare+d,-YW,-18.4)) for d in(-16,16)]
    if not sym: put('Косынка угла',gus,None,(0,0,60))
    C=[cyl(9,34,-4,n=12).translate((x,y,z_)) for x,y,z_ in holes]+[tapM(8,1.25,zx(x)+9-z).translate((x,y,z-1)) for x,y,z in boss]+[rev([(0,-.1),(4.9,-.1),(3.3,1.6),(0,1.6)],16).translate((x,y,z)) for x,y,z in boss]
    C+=[tf(cyl(6.6,12,-6,n=12),bfr(SBL,11,y-(27 if y>0 else -27))) for y in(-yp,yp)]+[tf(cyl(3,8,-6,n=8),bfr(STL,-12.5,y)) for y in(-yp,yp)]+cut
    I_=[]
    for q,(name,b,sol,ex) in enumerate(B):
        b=diff(b,[t for _,_,t,_ in B[:q] if t is not None]+C); v=b.volume(); b=union([x for x in b.decompose() if x.volume()>max(25,.02*v)]); I_.append((name,lod(Part(b,PF),1.2),None,ex))
    return asm(*I_)
# ════════ обивка: лист с простёжкой, протянутый вдоль контура набивки ════════
def seams2(hw,back=False):
    """швы простёжки по фото салона: пять у каждого края и гладкая середина — и на подушке, и на спинке"""
    if hw<300: return [-150,-90,-30,30,90,150]
    return [-338,-272,-206,-140,-74,74,140,206,272,338]
def quilt(P,out,hw,seams,k,A=3.4,t0=1.3,w=8.):
    """P — контур набивки (x,z) от подворота до подворота; out=±1 — с какой стороны наружу; k — глубина простёжки по точкам контура (0 у подворотов); швы seams идут вдоль контура"""
    P=np.asarray(P,float); T=np.diff(P,axis=0); T/=np.linalg.norm(T,axis=1,keepdims=True); N=np.stack([-T[:,1],T[:,0]],1)*out; M=np.vstack([N[:1],N[:-1]+N[1:],N[-1:]]); M=M/(M*M).sum(1,keepdims=True)*np.r_[1,np.full(len(P)-2,2.),1][:,None]
    y=sorted({round(float(q),3) for s_ in seams for q in(s_-w,s_-w*.45,s_-1.4,s_,s_+1.4,s_+w*.45,s_+w) if abs(q)<hw-8}|{-hw,hw,-hw+3,hw-3,-hw+8,hw-8,-hw+16,hw-16}); y=np.array(y); d=np.min(np.abs(y[:,None]-np.array(seams)[None]),1)
    h=1-(1-np.minimum(1,d/w))**2.2; h=h*(1-.75*(1-np.minimum(1,(hw-np.abs(y))/16))**2.2)
    def body(t):
        R=[]
        for p,m,q in zip(P,M,k): o=p+m*((t if q else .05)+A*q*h)[:,None]; R.append(np.vstack([[(p[0],-hw,p[1]),(p[0],hw,p[1])],np.stack([o[:,0],y,o[:,1]],1)[::-1]]))
        return R
    e=[]
    for i,(p,m,q) in enumerate(zip(P,M,k)): o=p+m*(t0+A*q*h)[:,None]; e.append(np.vstack([[(p[0],-hw,p[1]),(p[0],hw,p[1])],np.stack([o[:,0],y,o[:,1]],1)[::-1]]))
    return loft(e),loft(body(.25))      # весь чехол и его подкладка-поролон под тканью
def arc2(c,r,a0,a1,n): return [(c[0]+r*cs_(a),c[1]+r*sn(a)) for a in np.linspace(a0,a1,n+1)]
def off2(P,e): return CrossSection([[tuple(map(float,q)) for q in P]],FillRule.NonZero).offset(e,JoinType.Miter,3,8)
def cord_(P,y,d=4.6):
    P=np.asarray(P,float); return sweep(np.stack([P[:,0],np.full(len(P),float(y)),P[:,1]],1),np.stack([np.cos(np.arange(6)*pi/3),np.sin(np.arange(6)*pi/3)],1)*d/2,closed=True)      # кант
def tnut(T):
    """усиковая гайка М6: фланец сверху (z=0…1,2), втулка вниз; возвращает (тело, вырез в фанере)"""
    o=union(cyl(19,1.2,n=20),cyl(8,8.6,-7.5,n=12),[box(3.2,1,7,at=(0,8.2,-5.6),a='ccl').rotate((0,0,90*i)) for i in range(4)]); return tf(diff(o,tapM(6,1,11).translate((0,0,-8.5))),T),tf(union(o,cyl(6.6,20,-15,n=10)),T)
WB,TB,HF=14.05,9.0,71.5                                       # низ фанеры подушки над осями труб, толщина фанеры, высота поролона
SCF,SCR=UF-30,UR+30                                           # винты М6 передних и задних скоб
def cover(sheet,pad,sides,cords,sub,e1,e2):
    """чехол по частям: простёганное полотно, его поролоновая подкладка, две боковины с подворотом, два канта"""
    big_=lambda b: union([x for x in b.decompose() if x.volume()>.04*b.volume()]); P=lambda b,m,t=1.5: lod(Part(b,m),t); Y=lambda c:(0,math.copysign(70,c[1]),0); K=lambda c:(0,math.copysign(120,c[1]),0)
    return asm(('Полотно',P(sheet,FB),None,e1),('Подкладка полотна',P(pad,'foam'),None,e2),('Боковина',[P(big_(b),VN) for b in sides],None,Y),('Кант',[P(big_(diff(c,sides+list(sub))),VN,.6) for c in cords],None,K))
def cushion(hw,ys):
    """подушка: основание с усиковыми гайками, поролон, обивка, две ленты; hw — полуширина набивки, ys — ±y скоб"""
    w1=WB+TB; w2=w1+HF; u2=lambda P:[SP(u,0,w)[::2] for u,w in P]; TN=[MS@Tr(u,y,w1) for u in(SCF,SCR) for y in(-ys,ys)]; nt=[tnut(T) for T in TN]
    base=asm(('Основание',Part(diff(tf(ext(rect2(195+172,2*hw,22,(11.5,0)),TB-.05,WB),MS),[c for _,c in nt]),'plywood')),('Гайка усиковая',[b for b,_ in nt],'zinc',(0,0,45)),low=[(tf(ext(rect2(367,2*hw,22,(11.5,0)),TB,WB),MS),'plywood')])
    A=arc2((195-19,w2-19),19,0,90,5); B=arc2((-198.5+12,w2-12),12,90,184,4)
    fm=diff(xz(u2([(195,w1+.05)]+A+B+[(-175.2,w1+.05)]),-hw,hw),[ucyl(23,u,y,w1-1,w1+4,16) for u in(SCF,SCR) for y in(-ys,ys)])
    e=.08; Q=[(160,WB-.02),(195+e,WB-.02)]+[(u+e*cs_(a),w+e*sn(a)) for (u,w),a in zip(A,np.linspace(0,90,6))]+[(60,w2+e),(-80,w2+e)]+[(u+e*cs_(a),w+e*sn(a)) for (u,w),a in zip(B,np.linspace(90,184,5))]+[(-172-e,WB-.02),(-106,WB-.02)]
    k=[0,.35]+[1]*(len(Q)-4)+[.35,0]; k[1]=.0; k[-2]=0.; Q.insert(2,(195+e,w1)); k.insert(2,1); q,qb=quilt(u2(Q),-1,hw,seams2(hw),k)
    H=ucyl(6.8,SCR,-ys,WB-6,WB+1,12)+ucyl(6.8,SCR,ys,WB-6,WB+1,12); O=u2(Q[1:-1]); sd=[xz(off2(O,1.4),s_*hw if s_>0 else -hw-1.5,s_*hw+1.5 if s_>0 else -hw) for s_ in(-1,1)]; c=[cord_(np.asarray(off2(O,2.2).to_polygons()[0]),s_*(hw+.6)) for s_ in(-1,1)]
    fl=[ubox(-104,158,*sorted((s_*(hw+1.5),s_*(hw-55))),WB-1.4,WB-.05) for s_ in(-1,1)]; cv=cover(big(q-qb-H),qb-H,[union(a,b)-q-H for a,b in zip(sd,fl)],c,(q,H),(0,0,150),(0,0,30))
    tp=lambda u0,u1,e=29: tf(ext(rect2(u1-u0,2*(hw-e),3,((u0+u1)/2,0)),.85,WB-2.25),MS); tapes=[Part(tp(166,186),VN),Part(tp(-139,-111,45)-H,VN)]; return base,Part(fm,'foam'),cv,tapes

# ════════ спинка: основание, подкладка, обивка, вкладыши, поручень, панель, облицовочные профили ════════
S0,S1=458.0,786.0; DB0,DB1,DF=17.6,26.6,52.5                  # низ и верх спинки вдоль стойки; плоскости фанеры и лицо набивки (по нормали от оси стойки)
SPL,SPU=466.0,778.0                                           # винты отбортовок панели
def ybolt(yp): return yp-27.0
def panel_y(hw): return (-300,-150,0,150,300) if hw>300 else (-90,0,90)
INS=[(690,-250),(690,0),(690,250),(552,-180),(552,180)]        # винты вкладышей двухместной спинки (s,y)
def contour_s(L): return [bt(s,d,0)[::2] for s,d in L]
def bends(d,rev=False): q=[(float(s),d) for s in np.linspace(SA_,SB_,4)]; return q[::-1] if rev else q
def back(hw,yp):
    """спинка: (основание с усиковыми гайками, подкладка, обивка, вкладыш верхний, вкладыш нижний)"""
    yb=ybolt(yp); B=[(s,y) for s in(SBL,SBU) for y in(-yb,yb)]; nt=[tnut(bfr(s,DB1-.02,y,1)) for s,y in B]; Y=panel_y(hw); ins=[q for q in INS if hw>300]
    pil=[tf(cyl(3.4,9,-8,n=8),bfr(s,DB0,y)) for s,y in [(s,y) for s in(SPL,SPU) for y in Y]+ins]
    base=asm(('Основание',Part(diff(bplate(hw,DB0,DB1-.05,S0,S1,22),[c for _,c in nt],pil),'plywood')),('Гайка усиковая',[b for b,_ in nt],'zinc',(45,0,0)),low=[(bplate(hw,DB0,DB1-.05,S0,S1,22),'plywood')])
    a0=[(S0+13*(1-cs_(a)),DF-13+13*sn(a)) for a in np.linspace(0,90,5)]; a1=[(S1-13*(1-cs_(a)),DF-13+13*sn(a)) for a in np.linspace(90,0,5)]
    fm=diff(xz(contour_s([(S0,DB1+.05)]+a0+bends(DF)+a1+[(S1,DB1+.05)]+bends(DB1+.05,True)),-hw,hw),[tf(cyl(23,11,-1.5,n=16),bfr(s,DB1,y,1)) for s,y in B])
    e=.08; C=lambda L,s_:[(s+s_*e*cs_(t),d+e*sn(t)) for (s,d),t in zip(L,np.linspace(0,90,5) if s_<0 else np.linspace(90,0,5))]
    Q=[(S0+30,DB0-.03),(S0-e,DB0-.03),(S0-e,DB1)]+C(a0,-1)+[(s,DF+e) for s,_ in bends(DF)]+C(a1,1)+[(S1+e,DB1),(S1+e,DB0-.03),(S1-30,DB0-.03)]; k=[0,0,.4]+[1]*(len(Q)-6)+[.4,0,0]
    P=contour_s(Q); pH=union([tf(cyl(3.6,3,-1.6,n=8),bfr(s,DB0-.7,y)) for s in(SPL,SPU) for y in Y]); q,qb=(m-pH for m in quilt(P,-1,hw,seams2(hw,True),k,A=3.4)); O=contour_s(Q[1:-1]+bends(DB0-.03,True)); o1=off2(O,1.4); sd=[xz(o1,s_*hw if s_>0 else -hw-1.5,s_*hw+1.5 if s_>0 else -hw) for s_ in(-1,1)]; c=[cord_(np.asarray(off2(O,2.0).to_polygons()[0]),s_*(hw+.6),4.0) for s_ in(-1,1)]
    fl=[bsw(rect2(46,1.35,0,(s_*(hw-22),DB0-.72)),S0,S1) for s_ in(-1,1)]; bp=bplate(hw,DB0-.01,DB0+20,S0,S1,3); cv=cover(big(q-qb),qb,[union(a,b)-q-bp for a,b in zip(sd,fl)],c,(q,bp),(120,0,0),(30,0,0))
    yi_=yp+PE-1.0                              # вкладыш прячется между боковыми полками панели, торец закрыт профилем
    def insert(s0,s1):
        L=[(s,y) for s,y in B if s0<s<s1]; L2=[(s,y) for s in(SPL,SPU) for y in Y if s0<s<s1]+[q for q in ins if s0<q[0]<s1]
        return Part(diff(bplate(yi_,12.6,15.75,s0,s1,3),[tf(cyl(6.8,12,-6,n=12),bfr(s,14,y)) for s,y in L],[tf(cyl(4.6,12,-6,n=10),bfr(s,14,y)) for s,y in L2]),PG)
    return base,Part(fm,'foam'),cv,insert(602,S1-3),insert(S0+3,600)
SH=872.0; RH,DPAD=72.0,36.0                                                      # верхняя перекладина поручня
def handle(yp):
    """поручень: дуга из трубы 25, цапфы, входящие в стойки остова, полосы под болты М6 и чёрная мягкая накладка на прямой части (фото салона)"""
    H=Tube([bt(SJ+.1,0,-yp),bt(SH,0,-yp),bt(SH,0,yp),bt(SJ+.1,0,yp)],[0,RH,RH,0]); C=[tf(cyl(6.6,12,-6,n=12),bfr(SBU,11,s_*ybolt(yp))) for s_ in(-1,1)]+[tf(cyl(3,8,-6,n=8),bfr(STU,-12.5,s_*yp)) for s_ in(-1,1)]
    P=lambda b:lod(Part(diff(b,C),PF),1.2); L=yp-RH-3; h=H.o(.05)
    cap=[tf(cyl(20.7,41,-40.2,n=16)+cyl(20.9,17.5,.3,n=16),frame(bt(SJ,0,y),np.array(bt(SJ+10,0,y))-np.array(bt(SJ,0,y)))) for y in(-yp,yp)]; st=[big(bsw(rect2(31,3,1,(y-math.copysign(20.5,y),11)),672,748)-h) for y in(-yp,yp)]
    r=DPAD/2; pad=tf(rev([(12.56,-L),(r-2,-L),(r-.4,-L+1.2),(r,-L+3),(r-.2,-L+6),(r-1.6,-L+8.5),(r-1.2,-L+12),(r-.6,-L+18),(r-.6,L-18),(r-1.2,L-12),(r-1.6,L-8.5),(r-.2,L-6),(r,L-3),(r-.4,L-1.2),(r-2,L),(12.56,L)],28),frame(bt(SH,0,0),(0,1,0),(0,0,1)))
    return asm(('Труба поручня',P(H.h())),('Цапфа',[P(b) for b in cap],None,(0,0,-90)),('Полоса под болты',[P(b) for b in st],None,(60,0,0)),('Накладка мягкая',lod(Part(pad,VN),.8),None,(0,0,80)))
PE=14.15                                                      # наружная грань боковых отбортовок панели от оси стойки
def panel(hw,yp):
    """панель спинки: лист 1,5 по перелому стойки; кромки отогнуты вперёд до вкладышей: верхняя и нижняя прижаты винтами, боковые (26 мм, как на чертеже) обхватывают стойки"""
    ye=yp+PE; yi=yp-42; w=contour_s; d0,d1=-13.4,11.65; L=[(S1,d1),(S1-17,d1),(S1-17,d0)]+bends(d0,True)+[(S0+17,d0),(S0+17,d1),(S0+1,d1)]
    sL=strip2([(ye-12,d0),(ye-.75,d0),(ye-.75,d1)],1.5,3); m=xz(strip2(w(L),1.5,3),-yi,yi)+bplate(ye-10,d0-.75,d0+.75,S0+17,S1-17,1)+union([bsw((sL if s_>0 else sL.mirror((1,0))),S0+17,S1-17) for s_ in(-1,1)]); Y=panel_y(hw)
    return Part(diff(m,[tf(cyl(4.6,8,-4,n=10),bfr(s,d1,y)) for s in(SPL,SPU) for y in Y],[tf(cyl(4.6,8,-4,n=10),bfr(s,d0,y)) for s in(STL,STU) for y in(-yp,yp)]),PG)
def trimprof(yp,sg):
    """облицовочный профиль: J-образная полоса по стойке, закрывает кромку панели и трубу; sg=+1 — левый"""
    a=yp+PE+.8; q=[(yp-22,-14.95),(a,-14.95),(a,15.7)]; c=strip2(q,1.5,3)+circ2(2.2,(yp-22,-15.35)); c=c if sg>0 else c.mirror((1,0)); return Part(diff(bsw(c,S0+3,S1-2,4),[tf(cyl(4.6,8,-4,n=10),bfr(s,-14.9,sg*yp)) for s in(STL,STU)]),'plastic_black')
# ════════ скобы подушки, скрепки обивки, шайбы и уголки крепления ════════
def hookbar(uc,sg,wt,w_,round_=250):
    """скоба: лапа под основанием с пазом под винт М6 и крюк вокруг поперечной трубы (uc — ось трубы, sg — куда смотрит лапа)"""
    r=12.5+.2+1.25; us=SCF if sg<0 else SCR; a=[(uc+sg*r*cs_(t),-r*sn(t)) for t in np.linspace(0,round_-90,15)]; P=[(us+sg*15,wt-1.25),(uc+sg*r,wt-1.25)]+a
    c=strip2(P,2.5,[0,3]+[0]*len(a)) ; m=on('xz',ext(c,w_,-w_/2)); m=m-hull(cyl(6.6,20,-5,n=12).translate((us-3,0,wt-4)),cyl(6.6,20,-5,n=12).translate((us+3,0,wt-4)))
    e=box(18,w_+2,8,at=(us+sg*15,0,wt+1),a='ccc'); m=m-(e-hull(*[cyl(16,8,-4,n=16).translate((us+sg*7,y,wt+1)) for y in(-w_/2+8,w_/2-8)])-box(30,60,20,at=(us-sg*11.5,0,wt),a='ccc')); return Part(m,'zinc')
sk_f=hookbar(UF,-1,WB-.05,30); sk_r=hookbar(UR,1,WB-2.3,30); sk_44=hookbar(UR,1,WB-2.3,24,200)
def stap():
    b=union(box(10,.8,.7,at=(0,0,0),a='ccc'),[box(.8,.8,7.2,at=(x,0,-7),a='ccl') for x in(-4.6,4.6)]); c=box(10,.8,.7,at=(0,0,0),a='ccc'); return Part(b,'zinc',low=[(c,'zinc')],proxy=box(9,.6,.25,at=(0,0,.3),a='ccc'))
stp=stap()
def pick(rows,n):
    """n равномерных мест по отрезкам rows=[(рамка(t),длина,пропуск(t))]"""
    L=[(f,float(t)) for f,l,bad in rows for t in np.arange(1,l,2.) if not bad(t)]; return [L[i][0](L[i][1]) for i in np.linspace(0,len(L)-1,n).round().astype(int)]
def st_cush(hw,ys,n):
    D=lambda u,y,w,a: MS@Tr(u,y,w)@Rx(180)@Rz(a); a,b=hw-37,hw-54; no=lambda t:False
    return pick([(lambda t:D(176,-a+t,WB-2.25,90),2*a,no),(lambda t:D(-95+t,hw-49,WB-1.42,0),240,no),(lambda t:D(-125,b-t,WB-2.25,90),2*b,lambda t:abs(abs(b-t)-ys)<21),(lambda t:D(145-t,-hw+49,WB-1.42,0),240,no)],n)
def st_back(hw,n):
    B=lambda s,y,a: bfr(s,DB0-1.38,y)@Rz(a); a=hw-10; Y=np.array(panel_y(hw)); no=lambda y: np.abs(Y-y).min()<10
    return pick([(lambda t:B(S0+15,-a+t,0),2*a,lambda t:no(-a+t)),(lambda t:B(S0+32+t,a-12,90),S1-S0-64,lambda t:False),(lambda t:B(S1-15,a-t,0),2*a,lambda t:no(a-t)),(lambda t:B(S1-32-t,-a+12,90),S1-S0-64,lambda t:False)],n)
HTP=6.0
def tpl():
    """резьбовая шайба под полом: пластина 38×38×2,9 — толщина просвета между досками пола и полкой лонжерона — с вытянутой вниз резьбовой втулкой М8"""
    m=ext(rect2(38,38,6),2.9,-2.9)+rev([(0,-HTP),(6,-HTP),(6.4,-HTP+.4),(6.4,-3.6),(7.4,-2.6),(0,-2.6)],20); return Part(diff(m,tapM(8,1.25,9).translate((0,0,-7.5)),[rev([(0,.1),(5.1,.1),(3.4,-1.6),(0,-1.6)],16),rev([(0,-HTP-.1),(5.1,-HTP-.1),(3.4,-HTP+1.6),(0,-HTP+1.6)],16)]),'zinc')
def prof(P,x0,x1,r=4,t=3.0): return tf(ext(strip2(P,t,r),x1-x0),frame((x0,0,0),(1,0,0),(0,1,0)))          # гнутая полоса: сечение (y к борту, z), ширина по x
def rib_(x,t,P): return tf(ext(poly2(P,2),t),frame((x-t/2,0,0),(1,0,0),(0,1,0)))
SH8=[cyl(9,12,-7,n=12).translate((x,0,0)) for x in(-16,16)]   # отверстия под болты М8×20
def stud10(x,y,z,L=20): T=frame((x,y-1,z),(0,1,0),(1,0,0)); return [tf(fast.rod(10,1.5,L+1,c1=1),T),tf(cyl(16,1.6,-3.5,n=20,c=.6),T)]
def ang12():
    zf=1166.05-1231.4+3; b=prof([(-20,-1.5),(32.5,-1.5),(32.5,zf-1.5),(72,zf-1.5)],-32,32)-cyl(11,12,zf-7,n=16).translate((0,55,0)); b=(b,[rib_(x,3,[(-12,-2.5),(31.5,-2.5),(31.5,-44)])-b-union(SH8) for x in(-30.5,30.5)]); pl=(ext(rect2(40,24,3),5)-tapM(10,1.5,9).translate((0,0,-2))).translate((0,55,zf-3-1.75-5)); return asm(('Уголок',diff(b[0],SH8),'steel_dark'),('Косынка',b[1],'steel_dark',lambda c:(math.copysign(60,c[0]),0,-20)),('Пластина с резьбой М10',pl,'zinc',(0,0,-50)))
def angp(name,b,ribs,st):
    """уголок с приваренными косынками и шпилькой М10"""
    sd=union(stud10(*st)); b=diff(b,SH8); return asm((name,b-cyl(10.05,30,-15,n=16).transform(frame((st[0],st[1],st[2]),(0,1,0),(1,0,0))[:3,:4])-sd,'steel_dark'),('Косынка',[big(diff(r,[b,sd]+SH8)) for r in ribs],'steel_dark',lambda c:(math.copysign(50,c[0]) if abs(c[0])>5 else 0,-50,-30)),('Шпилька М10',sd,'zinc',(0,-60,-20)))
def ang13():
    return angp('Уголок',prof([(-20,-1.5),(34,-1.5),(34,-61)],-28,28),[rib_(0,4,[(-14,-2.5),(33,-2.5),(33,-33)])],(0,35.5,1184-1231.4))
def ang14():
    L=prof([(-20,-1.5),(33.5,-1.5),(33.5,-52)],-32,120)-ext(poly2([(32,-40),(150,-40),(150,29),(60,29),(32,5)],6),20,-10); return angp('Уголок',L,[rib_(0,4,[(-14,-2.5),(32.5,-2.5),(32.5,-44)])],(98,35,1205-1231.4))
def ang15():
    return angp('Скоба',prof([(-20,-1.5),(34,-1.5),(34,-61)],-33,33),[rib_(x,3,[(-19,-1),(34.5,-1),(34.5,-52.5),(26,-52.5),(18,-16),(-19,-14)]) for x in(-31.5,31.5)],(0,35.5,1184-1231.4))
# ════════ детали ════════
HD,YSD,HS,YSS=417.0,205.0,215.0,95.0
bs,fo,co,tp=cushion(HD,YSD); bd=back(HD,YP); bb,bf,bc,iu,il=bd
sb,sf,sc,st_=cushion(HS,YSS); rb,rf,rc,riu,ril=back(HS,YP1); hn2,hn1=handle(YP),handle(YP1); pn2,pn1=panel(HD,YP),panel(HS,YP1); pr2,pr1={s:trimprof(YP,s) for s in(1,-1)},{s:trimprof(YP1,s) for s in(1,-1)}
s14=F.P(62); SCRW=lambda ys:[MS@Tr(u,s_*ys,w-2.52)@Rx(180) for u,w in((SCF,WB-.05),(SCR,WB-2.3)) for s_ in(-1,1)]
cu1=asm(('Основание',sb),('Подушка',sf,None,(0,0,70)),('Обивка',sc,None,(0,0,150)),('Лента',st_,None,(0,0,-25)),('Винт М6',s14,None,(0,0,-60),SCRW(YSS)))        # подушка одноместная со скобами: сами скобы — строки 63, 79, 44
BK_=lambda *f: asm(('Основание',rb),*f,('Обивка',rc,None,(130,0,0)),('Вкладыш верхний',riu,None,(-40,0,0)),('Вкладыш нижний',ril,None,(-40,0,0))); bk_rm=BK_(('Подкладка',rf,None,(65,0,0))); bk_fr=BK_()     # у переднего правого подкладка — одиннадцатая в строке 69
AZ=1089.15-FLOOR_Z; AC=AZ+12.5                                # ковёр на арке: низ и ось опорных труб
R3Y=-848.0; Gx=236.0                                          # продольное: ось опорных отверстий арки; вынос передней опоры за край арки
leg3=Tube([SP(UF-25,-240,16),(119,-240,292),(Gx,-240,240),(Gx,-240,12.55),(Gx,240,12.55),(Gx,240,240),(119,240,292),SP(UF-25,240,16)],[0,34,34,40,40,34,34,0])
W2=lambda x:[(x-16,-YW,ZB+.05),(x+16,-YW,ZB+.05)]
fr29=ostov(False,loops=[(301,138,-225,12.55)],holes=[(92,301,0),(30,301,0),(-172,301,0)],boss=W2(-60),spare=104.).mirror('y')
fr30=ostov(False,loops=[(301,138,-225,12.55)],holes=[(92,301,0),(-172,301,0)],boss=W2(-40)).mirror('y')
fr31=ostov(False,loops=[(y,215,-215,AC,28) for y in(-83,-327)],holes=[(x,y,AZ) for x in(-150,150) for y in(-83,-327)],boss=W2(-40)).mirror('y')
Y5=299.0; fr32=ostov(False,loops=[(Y5,138,-225,12.55)],holes=[(92,Y5,0),(-172,Y5,0)],boss=W2(-50))
fr45=ostov(False,loops=[(299,138,-225,12.55)],holes=[(92,299,0),(30,299,0)],boss=W2(-60),spare=104.)
fr47=ostov(True,loops=[(y,138,-225,12.55) for y in(270,-232)],holes=[(x,y,0) for x in(90,-172) for y in(270,-232)]); fr33=fr47.mirror('y')
fr46=ostov(True,loops=[(y,95,-130,AC) for y in(-160,160)]+[((-240,240),leg3)],holes=[(0,-160,AZ),(0,160,AZ),(Gx,-130,0),(Gx,130,0)])
fr35=ostov(True,YP1,feet=(.1,7,(),())); fr39=ostov(True,YP1,feet=(3.5,9,[(130,140),(130,-140),(-130,140)],[(-90,-141)]))
# ════════ расстановка ════════
plate_=tpl(); EXB=(40,0,0)
def floor_bolts(P,ztop,zbot,row,bottom,ex=(0,0,0),h=()):
    F.bolt_up([Tr(x,y,ztop) for x,y in P],ztop-zbot,top=list(h)+[row],bottom=bottom,ex=ex)
LIFT=(0,0,1250); SHX={'L1':(480,0,0),'L2':(320,0,0),'L3':(150,0,0),'L5':(-300,0,0),'RL':(-460,0,0),'RM':(-460,0,0),'RR':(-460,0,0),'FR':(150,0,0),'R1':(150,0,0),'R2':LIFT}      # разнос: ряды раздвинуты, чтобы снятые детали соседних сидений не встречались; R2 поднято целиком
def seat(T,two,frow,frame_,panel_,ex=(0,0,0),n=(86,56)):
    """двух- или одноместное сиденье в осях T; ex — вынос сиденья целиком (в осях машины)"""
    hw,ys,yp=(HD,YSD,YP) if two else (HS,YSS,YP1); fr1=frow==39
    with F.sub(np.eye(4),ex=ex),F.sub(T):
        F.add(frow,frame_)
        F.add(63,sk_f,[MS@Tr(0,y,0) for y in(-ys,ys)],ex=(25,0,75)); F.add(44 if fr1 else 79,sk_44 if fr1 else sk_r,[MS@Tr(0,y,0) for y in(-ys,ys)],ex=(0,0,75)); F.add(52,stp,st_cush(hw,ys,n[0]),ex=(0,0,112) if two else (150,0,95)); F.add(52,stp,st_back(hw,n[1]),ex=(30,0,0) if two else (25,0,60))
        bl=[bfr(s,9.45,s_*ybolt(yp)) for s in(SBL,SBU) for s_ in(-1,1)]; F.add(60,F.P(60),bl,ex=(-75,0,0))
        if two:
            F.add(62,s14,SCRW(ys),ex=(0,0,40)); F.add(64,bs,ex=(0,0,140)); F.add(65,fo,ex=(90,0,200)); F.add(66,co,ex=(90,0,310)); F.add(67,tp[0],ex=(0,0,125)); F.add(67,tp[1],ex=(0,0,125))
            F.add(74,bb,ex=EXB); F.add(69,bf,ex=(20,0,262)); F.add(68,bc,ex=(75,0,262)); F.add(73,iu,ex=(0,0,0)); F.add(75,il,ex=(0,0,0)); F.add(71,F.P(71),[bfr(s,12.55,y) for s,y in INS],ex=(-60,0,0))
        elif fr1: F.add(40,cu1,ex=(150,0,130)); F.add(41,bk_fr,ex=(60,0,60)); F.add(69,rf,ex=(-34,0,405))
        else: F.add(36,cu1,ex=(150,0,130)); F.add(37,bk_rm,ex=(60,0,60))
        F.add(70 if two else 42 if fr1 else 38,hn2 if two else hn1,ex=(-11.6,0,43.5))
        if panel_:
            pn,pr=(pn2,pr2) if two else (pn1,pr1); F.add(72 if two else 43,pn,ex=(-215,0,-40)); F.add(76,pr[1],ex=(-130,0,-45)); F.add(77,pr[-1],ex=(-130,0,-45))
            F.add(71,F.P(71),[bfr(s,10.9,y) for s in(SPL,SPU) for y in panel_y(hw)],ex=(-270,0,-40)); F.add(71,F.P(71),[bfr(s,-15.7,s_*yp) for s in(STL,STU) for s_ in(-1,1)],ex=(-165,0,-45))
C={c:(x,y) for c,x,y,*_ in SEATS}; C['L1']=(XU[0]+60,C['L1'][1]); C['L2']=(XU[1]+60,C['L2'][1]); C['L5']=(C['L5'][0]-11,C['L5'][1]); C['RL']=(C['RL'][0],654.); C['RR']=(C['RR'][0],-654.); Tf=lambda c,z=FLOOR_Z: Tr(C[c][0],C[c][1],z)@(Rz(180) if c=='L5' else np.eye(4))      # левое пятое стоит спиной вперёд (фото салона), поэтому у него «правый» остов 3205-6841210-01
seat(Tf('L1'),1,29,fr29,1,ex=SHX['L1']); seat(Tf('L2'),1,29,fr29,1,ex=SHX['L2']); seat(Tf('L3'),1,30,fr30,1,ex=SHX['L3']); seat(Tf('L4'),1,31,fr31,1); seat(Tf('L5'),1,32,fr32,1,ex=SHX['L5']); seat(Tf('RL'),1,33,fr33,0,ex=SHX['RL']); seat(Tf('RR'),1,47,fr47,0,ex=SHX['RR'])
seat(Tf('RM'),0,35,fr35,0,ex=SHX['RM'],n=(46,28)); seat(Tf('FR',PODIUM_Z+.1),0,39,fr39,1,ex=SHX['FR'],n=(47,28)); seat(Tf('R1'),1,32,fr32,1,ex=SHX['R1']); seat(Tf('R2'),1,45,fr45,1,ex=LIFT)
TR3=Tr(C['R3'][0],R3Y,FLOOR_Z)@Rz(90); seat(TR3,1,46,fr46,1)
# — болты пола —
MT={}
def fb(c,T,P,ztop,zbot,row,bottom,ex=(0,0,0),h=()):
    with F.sub(np.eye(4),ex=SHX.get(c[:2],(0,0,0))),F.sub(T): floor_bolts(P,ztop,zbot,row,bottom,ex,h)
    MT[c]=[T@Tr(x,y,ztop) for x,y in P]
zl=868.0-FLOOR_Z-.05; NU=[21,20]; PL=[(11,plate_.tf(Rx(180)))]; plate_i=PL[0][1]; plate_i.info['h']=HTP
fb('L1',Tf('L1'),[(30,-301),(-172,-301)],25.1,zl,19,NU); fb('L2',Tf('L2'),[(92,-301),(-172,-301)],25.1,zl,19,NU); fb('L3',Tf('L3'),[(92,-301),(-172,-301)],25.1,zl,19,NU); fb('R2',Tf('R2'),[(92,299),(30,299)],25.1,zl,19,NU)
plr=plate_i.tf(Rz(-27.6)); plr.info['h']=HTP; fb('L5',Tf('L5'),[(92,Y5)],25.1,zl,19,PL); fb('L5+',Tf('L5'),[(-172,Y5)],25.1,zl,19,[(11,plr)]);
fb('R1',Tf('R1'),[(92,Y5),(-172,Y5)],25.1,zl,19,PL)
for c,s_ in(('RL',-1),('RR',1)): fb(c,Tf(c),[(90,s_*270),(-172,s_*270)],25.1,zl,19,NU); fb(c+'б',Tf(c),[(90,-s_*232),(-172,-s_*232)],25.1,zl,19,PL)
fb('R3',TR3,[(Gx,-130),(Gx,130)],25.1,866.25-FLOOR_Z,19,PL+[20])
za=1080.35-FLOOR_Z; fb('L4',Tf('L4'),[(x,-y) for x in(-150,150) for y in(-83,-327)],AZ+25.05,za,18,NU); fb('R3а',TR3,[(0,-160)],AZ+25.05,za,18,NU); fb('R3б',TR3,[(0,160)],AZ+25.05,za,19,NU)
B179=placed(60,[179]); TF=Tf('FR',PODIUM_Z+.1)
def under(x,y):
    q=[np.array((m^cyl(14,200,960).translate((x,y,0))).bounding_box())[2] for _,_,m in B179]; q=[v for v in q if 900<v<1090]; return min(q) if q else 1063.4
for x in(-130,130):
    for y in(-140,140): fb(f'FR{x}{y}',TF,[(x,y)],8.55,under(C['FR'][0]+x,C['FR'][1]+y)-PODIUM_Z-.15,19,[22,21,20])
fb('RM',Tf('RM'),[(x,y) for x in(-130,130) for y in(-140,140)],5.15,zl,26,[28,27])
# — уголки у бортов —
MW=[]
def wall(c,yh,part,row,xb,T_=None):
    """уголок: xb — середина пары болтов М8×20 (X машины), yh — |Y| отверстий"""
    s_=1 if c[0]=='L' else -1; T=Tr(xb,s_*yh,ZB+FLOOR_Z)@(np.eye(4) if s_>0 else Rz(180))
    with F.sub(np.eye(4),ex=SHX.get(c,(0,0,0))),F.sub(T):
        if part is not None: F.add(row,part,ex=(0,0,-90))
        b=[Tr(d,0,-3.02)@Rx(180) for d in(-16,16)]; F.bolt_up(b,0,top=[21,17],ex=(0,0,-125 if part is not None else -60)); MT['б'+c]=[T@t for t in b]; M10={12:Tr(0,55,1166.05-1231.4+3),13:frame((0,37.1,1184-1231.4),(0,-1,0),(1,0,0)),14:frame((98,37.3,1205-1231.4),(0,-1,0),(1,0,0)),15:frame((0,37.1,1184-1231.4),(0,-1,0),(1,0,0))}; MW.extend([T@M10[row]] if row in M10 else [])
        zf=1166.05-1231.4+3
        if row==12: F.bolt_up(Tr(0,55,zf),0,top=[25,25,23],ex=(0,0,-60))
        elif row==13: F.bolt_up(frame((0,37.13,1184-1231.4),(0,1,0),(1,0,0)),0,top=[25,24],ex=(0,60,-90))
        elif row==14: F.bolt_up(frame((98,37.3,1205-1231.4),(0,1,0),(1,0,0)),0,top=[25,24],ex=(0,60,-90))
        elif row==15: F.bolt_up(frame((0,37.13,1184-1231.4),(0,1,0),(1,0,0)),0,top=[25,24],ex=(0,60,-90))
YL=C['L1'][1]+YW; a12=ang12(); wall('L1',YL,None,0,XU[0]); wall('L2',YL,None,0,XU[1]); wall('L3',YL,a12,12,C['L3'][0]-40); wall('L4',YL,a12,12,C['L4'][0]-40)
wall('L5',YL,ang14(),14,C['L5'][0]+50); wall('R2',YL,ang13(),13,C['R2'][0]-60); wall('R1',YL,ang15(),15,C['R1'][0]-50)
# ════════ пропуски, порты ════════
F.skip([1,2,4,5,8,9,10],'ASM',of=[29,30,32,33,45,46,47,64,65,66,68,69,70,73,74,75],note='сиденья в сборе: остов, подушка, спинка, поручень, крепёж'); F.skip(3,'ASM',of=[31,64,66,68,70]); F.skip(6,'ASM',of=[35,36,37,38]); F.skip(7,'ASM',of=[39,40,41,42,43,44])
F.skip([34,48,54],'ASM',of=[68,69,73,74,75],note='спинки 8+1+1: основание, подкладка, обивка, вкладыши'); F.skip(53,'ASM',of=[68,69,70,72,73,74,75,76,77]); F.skip(50,'ASM',of=[51,52,63,79,62]); F.skip(51,'ASM',of=[64,65,66,67])
F.skip([49,58],'DUP',of=70,note='1+9 поручней = 10 строки 70'); F.skip(55,'DUP',of=77); F.skip(56,'DUP',of=76); F.skip([57,61],'DUP',of=71,note='винты 4×12: 32 профилей и 86 панелей входят в 172 строки 71'); F.skip(59,'DUP',of=72); F.skip(78,'DUP',of=45,note='тот же остов 3205-6841010-11; остальные остовы — строки 29–33, 46, 47')
F.port('сиденья',[Tf(c) for c in('L1','L2','L3','L4','L5','RL','RM','RR')]+[TF,Tf('R1'),Tf('R2'),TR3],'оси сидений L1…L5, RL, RM, RR, FR, R1, R2, R3: +X — вперёд по сиденью, +Z вверх; z=0 — опора ног (у L4 и R3 — пол, опоры стоят на арке)')
F.port('болты пола',[t for c in MT if c[0]!='б' and c not in('L4','R3а','R3б','RM') and c[:2]!='FR' for t in MT[c]],'болты М8×60 ножек сквозь ковёр и доску пола: нужны отверстия Ø9 в 60; +Z к головке, верх трубы на 25 выше ковра',d=9)
F.port('болты пола М6',MT['RM'],'болты М6×40 заднего среднего сиденья: отверстия Ø7 в полу',d=7); F.port('болты арок',MT['L4']+MT['R3а']+MT['R3б'],'болты М8 опор на арках',d=9); F.port('болты подиума',[t for c in MT if c[:2]=='FR' for t in MT[c]],'болты переднего правого сиденья',d=9)
F.port('болты боковин',[t for c in MT if c[0]=='б' for t in MT[c]],'болты М8×20 снизу в резьбовые лапы остовов: L1, L2 (уголки 60.178), L3, L4, L5, R2, R1',d=9); F.port('уголки боковин М10',MW,'болты и шпильки М10 уголков строк 12–15 (L3, L4, L5, R2, R1) сквозь пояс или стойку боковины: нужны отверстия Ø11; +Z в салон',d=11); F.port('поручни сидений',[T@frame(bt(SH,0,0),(0,0,1),(0,1,0)) for T in(Tf('L1'),Tf('L2'),Tf('L3'),Tf('L4'),Tf('L5'),Tf('R1'),Tf('R2'))],'середина верхней перекладины поручня Ø25 (вдоль Y)',D=25)
F.notes+=['Рис. 82: вкладыши панели — чёрные и убраны за боковую полку облицовочного профиля: на фото салона спинка сзади и с торца сплошь чёрная; материал вкладыша в каталоге не назван','Рис. 82: размеры сиденья сняты с чертежа (0,646 точки/мм); шаг, наклон 7°, угол спинки 15°, труба 25×2 — по пропорциям','Рис. 82: болтов М8 к полу, подиуму и аркам — 32: гайки М8 на 22 болтах, 10 — в резьбовые шайбы 3205-6841076, две оставшиеся гайки — контргайки; так сходятся количества строк 11, 18–22','Рис. 82: двухместное 3205-6840210-01 — «левое пятое и правое первое»: слева оно развёрнуто спиной вперёд, спинка к спинке с четвёртым (видно на фото салона), поэтому у него правый остов и уголок «правый (левый для 5 сиденья)»','Рис. 82: винты 4×12 (172): 40 профилей и 4 у переднего правого, 86 панелей, остальные — вкладыши; 1569 скоб распределены по 12 подушкам и спинкам','Рис. 82: лапы под уголки боковины (полоса 5 мм с отогнутым крылом, 2×М8) — по чертежу, у остовов строк 29 и 45 вторая лапа ближе к передку свободна; швы 5+5 с гладкой серединой на подушке и спинке — по фото салона (на чертеже у спинки 11 подряд); чехол из искусственной кожи 1,05 на тонком поролоне','Рис. 82: мягкая чёрная накладка Ø36 на прямой части поручня — по фото салона; отдельной строки в каталоге нет, входит в строку поручня','Рис. 82: сиденья L1, L2 стоят по уголкам 60.178, L5 — на 11 мм дальше назад, чем в SEATS, чтобы спинка не касалась винта штапика рис. 70','Рис. 82: на разнесённом виде сиденье R2 поднято целиком — по нему сделан чертёж; остальные ряды раздвинуты вдоль салона, чтобы снятые детали соседних сидений не встречались','Рис. 82: задний ряд 2+1+2 сдвинут вплотную, как на фото салона: RL и RR на Y=±654 вместо ±745 (просветы 23 мм), наружная опора стоит на 23 мм ближе к середине сиденья — мимо балки пола № 4','Рис. 82: у заднего болта сиденья L5 резьбовая шайба повёрнута вдоль косого края косынки рамы 59.020','Рис. 82: продольное сиденье R3 сдвинуто на 22 мм к проходу относительно SEATS — под отверстия арки и чтобы поручень не касался стойки']
F.view=[dict(dir='62,15',ex=1.0,zoom='82.045*1.8',cut='-z=2030'),dict(dir='50,28',ex=0)]
if __name__=='__main__': F.save()
