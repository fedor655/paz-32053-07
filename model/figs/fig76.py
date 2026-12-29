"""Рис. 76 — люки крыши: два люка (1 — вентиляционный, 2 — аварийно-вентиляционный) с крышками, рычагами, петлями, облицовочными профилями, поручнями
и аварийным приводом (ручки снаружи и внутри, ось, пластина, тросы, фиксирующие тяги). Развёртка крыши (x, s, h) — та же, что в figs/fig74.py."""
import sys,os; sys.path.insert(0,os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from registry import *; from layout import *; from rot import *; from elec import label2,label3; from sheet import *; import sheet as SH, rot
if not ports(74): import subprocess; subprocess.run([sys.executable,'-X','utf8',os.path.join(HERE,'figs','fig74.py')],check=True)      # посадочные места берутся из рис. 74
F=Fig(76); A=np.array; FR='paint_frame'; ZN='zinc'; WT='plastic_white'
# ════════ развёртка сечения крыши (как в fig74) ════════
_k=int(np.argmax(CONTOUR[:,1]>=2560)); _C=CONTOUR[_k:]; _H=np.vstack([[0.,_C[-1,1]],_C[::-1]]); _H=_H[np.r_[True,np.linalg.norm(np.diff(_H,axis=0),axis=1)>1e-6]]; _S=np.r_[0,np.cumsum(np.linalg.norm(np.diff(_H,axis=0),axis=1))]
SN=A([0,106,212,319,431,532,590,643,693,743,803,863,917,970,1014,1042,1064,1086,1108,1132,1156,1177.6,1205,1235.]); _P=np.stack([np.interp(SN,_S,_H[:,k]) for k in(0,1)],1)
def _q(s): s=A(s,float); return np.stack([np.sign(s)*np.interp(np.abs(s),_S,_H[:,0]),np.interp(np.abs(s),_S,_H[:,1])],-1)
_t=_q(SN+14)-_q(SN-14); _N=np.stack([-_t[:,1],_t[:,0]],1); _N/=np.linalg.norm(_N,axis=1,keepdims=True)
def M3(x,s,h):
    x,s,h=np.broadcast_arrays(A(x,float),A(s,float),A(h,float)); a=np.abs(s); g=np.where(s<0,-1.,1.); return np.stack([x,g*(np.interp(a,SN,_P[:,0])+h*np.interp(a,SN,_N[:,0])),np.interp(a,SN,_P[:,1])+h*np.interp(a,SN,_N[:,1])],-1)
LV=np.r_[-SN[:0:-1],SN]
def W(b): return SH._warp(b,np.eye(4),[(1,LV)],lambda V: M3(V[:,0],V[:,1],V[:,2]))
def sY(y): return float(np.interp(abs(y),_H[:,0],_S))*(1 if y>=0 else -1)
def RF(x,s,h=0.0,dn=False,xd=None):
    p=M3(x,s,h); a=abs(s); g=-1. if s<0 else 1.; n=A([0,g*np.interp(a,SN,_N[:,0]),np.interp(a,SN,_N[:,1])]); t=A([0,n[2],-n[1]]); X=(1,0,0) if xd is None else A([1.,0,0])*xd[0]+t*xd[1]; return frame(p,-n if dn else n,X)
def bS(c,s0,s1): return ext(c,s1-s0).transform(A([[1,0,0,0],[0,0,-1,s1],[0,1,0,0]],float))
def strip(pts,t,r=0,side=1): return CrossSection([SH._strip(pts,t,r,side)],FillRule.NonZero)
h2=lambda *c: CrossSection.batch_hull(list(c)); flip=Rz(180); rx=lambda b,x,y,z: tf(b,Tr(x,y,z)@Ry(90)); ry=lambda b,x,y,z: tf(b,Tr(x,y,z)@Rx(-90))      # тело вдоль +Z → вдоль +X / +Y
# ════════ места ════════
HX=[OPEN[k][1:3] for k in('hatch1','hatch2','hatch3')]; XC=[sum(h)/2 for h in HX]; LX=(HX[0][1]-HX[0][0])/2; WY=OPEN['hatch1'][4]; _h=ports(74)['люк']; RO=_h['r']; SO=sY(WY); HGY,YRV=_h['HGY'],_h['YRV']; SP_=SO+5.0      # петли и заклёпки по |Y| — из рис. 74
SB=sY(ROOF_BEAM_Y); SI=SB-20.15; H3=110.0; XB=float(ports(74)['рычаги люков']['T'][0][0,3])-XC[0]; _lp=ports(74)['рычаги люков']; YL=_lp['YL']; SL=sY(YL); _,YB,PB=_lp['T'][0][:3,3]       # стрингер; ось рычагов: X от середины проёма, |Y| и Z верха уголка — из рис. 74
_ap=ports(74)['аварийный привод']; HD=_ap['HD']; XAX=float(_ap['T'][0][0,3]); XCV=_ap['xc']; DH=_ap['holes']      # полка кронштейна привода, ось, центр облицовки
T1,T2=Tr(XC[0],0,0),Tr(XC[1],0,0); HT=[T1,T2]
_z=np.linspace(-40,-10,601); _s=np.linspace(SL-8,SL+8,321); _g=M3(0,_s[:,None],_z[None])-A([0,YB,PB+10.0]); _i=np.unravel_index(int(np.argmin((_g**2).sum(2))),_g.shape[:2]); SRD,HRD=float(_s[_i[0]]),float(_z[_i[1]])        # ось фиксирующей тяги в развёртке: на 10 выше уголка
# ── разнос: каждый люк — своей колонкой; первый люк отодвинут вперёд, чтобы не закрывать второй ──
E1=A([3000.,0,-300.]); EX=lambda i,*v: tuple(A(v,float)+(E1 if i==0 else 0))
# ════════ профили проёма (поз. 4, 8, 43) ════════
ZT=strip([(0,-1.05),(64,-1.05),(64,-39),(94,-39)],2.0,2.2,-1); ZL=strip([(1,-1.05),(21.9,-1.05),(21.9,-41),(4,-41)],2.0,1.2,-1)      # продольный — узкий: между кромкой проёма и стрингером 25 мм
WX=62.0                                                                    # стенка поперечины от кромки проёма
rvh=[(17,q*y) for y in YRV[:2] for q in(1,-1)]+[(48,q*HGY+d) for q in(1,-1) for d in(-13,13)]
def cross(guide=False):
    """поперечина проёма: x=0 — кромка проёма, +x — от проёма; Z-профиль по дуге крыши, посередине вырез под гибку"""
    b=diff(bS(ZT,-SI,SI),[cyl(3.5,20,-10,n=12).translate((x,sY(y),0)) for x,y in rvh],box(14,9,8,at=(5,0,-6),a='ccl'),box(16,9,8,at=(90,0,-44),a='ccl'))
    if guide: b=union(diff(b,[rx(cyl(14.4,20,-10),63,q*SRD,HRD) for q in(1,-1)]),[rx(tube(14.4,10.7,50,0,ci=.6),61.9,q*SRD,HRD) for q in(1,-1)],[box(16,2,20,at=(72,q*(SI-26),-39.05),a='ccl') for q in(1,-1)])
    return Part(W(b),FR)
p43,p8=cross(),cross(True); TF=lambda i,front: Tr(HX[i][1 if front else 0]+(H3 if i==2 else 0),0,0)@(np.eye(4) if front else flip)
F.add(50,p43,[TF(0,True),TF(0,False),TF(1,False),TF(2,True),TF(2,False)],ex=[EX(0,330,0,130),EX(0,-330,0,130),EX(1,-330,0,130),(-900,0,130),(-1500,0,130)])
F.add(11,p8,TF(1,True),ex=(330,0,130))
LL=LX+WX-.1
def side_z():
    """продольный профиль: вдоль кромки между проёмом и стрингером: верхняя полка под листом, стенка у стрингера, нижняя полка — к проёму; верхняя вырезана под полки поперечин, в стенке — окна под уголки рычагов"""
    b=ext(ZL,2*LL).transform(A([[0,0,1,-LL],[1,0,0,SO],[0,1,0,0]],float)); c=[box(LL-LX+1,90,4,at=(q*(LX-.12),SO-5,-3.25),a=('l' if q>0 else 'h')+'ll') for q in(1,-1)]
    c+=[box(73.4,8,3.6,at=(q*(XB+6.0),SO+21,-39.02),a='ccl') for q in(1,-1)]+[cyl(3.5,12,-7,n=12).translate((x,sY(YRV[2]),0)) for x in(-175,175)]
    return Part(W(diff(b,c)),FR)
p4=side_z(); F.add(7,p4,[HT[i]@(np.eye(4) if q>0 else flip) for i in(0,1) for q in(1,-1)],ex=[EX(i,0,q*330,60) for i in(0,1) for q in(1,-1)])
# ════════ облицовочный профиль (комингс) и кант ════════
RZ=float(_H[0,1]); ZR=RZ+11.0                                                                  # плоскость верхней кромки комингса (крышка по фото: верх на ≈50 выше конька крыши)
def ring_pts():
    P=rrect(-LX,LX,-SO,SO,RO,14); o=[]
    for a,b in zip(P,np.roll(P,-1,0)):
        o.append(a)
        if abs(a[0]-b[0])<1e-6: L=[v for v in LV if min(a[1],b[1])+2<v<max(a[1],b[1])-2]; o+=[(a[0],v) for v in (L if b[1]>a[1] else L[::-1])]
        elif abs(a[1]-b[1])<1e-6 and abs(a[0]-b[0])>300: o+=[(a[0]+(b[0]-a[0])*k/3,a[1]) for k in(1,2)]
    return A(o)
RP=ring_pts()
def loop(sec,zf):
    """замкнутый профиль вдоль проёма: sec — контур (o — от кромки наружу, v), zf(Q,v) → точки машины для контура, отступившего на o"""
    R=np.stack([zf(SH._offp(RP,o),v) for o,v in sec],1); return loft(R,True)
def zf_h(Q,v): return M3(Q[:,0],Q[:,1],np.full(len(Q),float(v)))
def zf_c(Q,v):
    """до v=5 — по листу крыши, выше — плавно к плоской верхней кромке ZR (v=40): у конька комингс низкий, у бортов высокий"""
    B=zf_h(Q,min(v,5.)); 
    if v>5: u=(v-5)/35; z=B[:,2]*(1-u)+ZR*u if v<=40 else np.full(len(B),ZR+v-40); B=np.stack([Q[:,0],_q(Q[:,1])[:,0],z],1)
    return B
COM=strip2([(26,.85),(9.8,.85),(9.8,22.6),(.9,24.4),(.9,39.2),(5.6,39.2),(5.6,35)],1.6,1.8).simplify(.08)
C8=[(LX+17,q*sY(YRV[0])) for q in(1,-1)]+[(-LX-17,q*sY(YRV[1])) for q in(1,-1)]+[(x,q*sY(YRV[2])) for x in(-175,175) for q in(1,-1)]      # заклёпки облицовочного профиля — посередине его полки
com=diff(loop(COM.to_polygons()[0],zf_c),[tf(cyl(3.5,12,-6,n=12),RF(x,s,0)) for x,s in C8])
F.add(4,Part(com,'alu'),HT,ex=[EX(i,-60,0,-330) for i in(0,1)])
KAN=[(6.4,.15),(6.4,1.7),(5.4,2.5),(-2,2.5),(-3,1.5),(-3,-46.4),(-1.4,-48.6),(12.5,-48.4),(14,-47.2),(14,-46.2),(13,-45.25),(-.5,-45.25),(-.5,.15)]
def kcut(x0,x1,z0,z1): return [box(x1-x0,WY+12-YB+(26 if z1>PB+20 else 20),z1-z0,at=(XB+x0,q*(YB-(26 if z1>PB+20 else 20)),z0),a='l'+('l' if q>0 else 'h')+'l') for q in(1,-1)]
kan=diff(loop(KAN,zf_h),kcut(-32,44,PB-4.9,PB+.8),kcut(-23,45,PB,PB+20),kcut(-13,27,PB+17,PB+48),[rx(cyl(11,LX-XB+4,20),XB,q*YB,PB+10) for q in(1,-1)])      # угол проёма: в канте вырез по уголку и кронштейну рычагов и отверстие под тягу
F.add(5,Part(kan,'plastic_grey'),HT,ex=[EX(i,-60,0,-480) for i in(0,1)])
# ════════ крышка люка ════════
ZF_=RZ+30.0; ZP=RZ+43.0; TL=3.0                                              # низ полки под уплотнитель, низ верхней площадки, толщина
XF_=236.0; GX,GY=226.0,195.0                                               # передний край углублений; центр кронштейна поручня — в вырезе углубления
def lid_panel(q):
    """углублённая площадка: в переднем крае вырез (внутренний край вдоль машины, наружный — наискось), в нём на верхнем уровне крышки стоит кронштейн поручня"""
    return poly2([(-262,q*45),(XF_,q*45),(XF_,q*(GY-38)),(XF_-44,q*(GY-34)),(XF_-44,q*(GY+17)),(XF_,q*(GY+58)),(XF_,q*388),(-262,q*388)],11)
HSC=[(-LX+24,q*HGY+d) for q in(1,-1) for d in(-12,12)]; BSC=[(XB+d,q*YB) for q in(1,-1) for d in(-11,11)]; GSC=[(GX+d,q*GY) for q in(1,-1) for d in(-21,21)]
def lid_():
    """крышка: юбка с широким скруглённым плечом (фото), у крыши |Y|=560, низ юбки в 4 мм от крыши и идёт по её кривизне; полка под уплотнитель; площадка, пологая к бортам;
    у петель и верхних кронштейнов рычагов площадка вырезана гнёздами до уровня полки, в задней юбке — пазы под петли"""
    pl=lambda dx,dy,r,z: ext(CrossSection.square((2*(LX+dx-r),2*(WY+dy-r)),True).offset(r,JoinType.Round,2,56),.02,z); hz=ZP-ZF_; st=lambda L: union([hull(a,b) for a,b in zip(L,L[1:])])
    def skirt(d,k):
        L=[pl(30-d,104-d,140-d,2800)]
        for t in(0,14,28,42,56,70,82,90): c,z=math.cos(math.radians(t)),math.sin(math.radians(t)); L.append(pl(15+15*c-d,29+75*c-d,97+43*c-d,ZF_-48-k*(t<90)+z*(48+TL-(3 if d else .02))))      # плечо — четверть эллипса: у крыши отвесно, вверху полого
        return st(L)
    def plat(z,w): return st([pl(-4-w,8-w,74-w,z),pl(-14-w,-12-w,66-w,z+hz*.62),pl(-19-w,-28-w,62-w,z+hz-1.6),pl(-24-w,-42-w,58-w,z+hz-.02)])
    def pock(z,g):
        P=[(-400,-281+g,q*HGY-30-g,q*HGY+30+g) for q in(1,-1)]+[(XB-24-g,XB+24+g,*sorted((q*(YB-18.5-g),q*(YB+15.5+g)))) for q in(1,-1)]; o=[]
        for x0,x1,y0,y1 in P: r=lambda k: rect2(x1-x0+2*k,y1-y0+2*k,7+k).translate(((x0+x1)/2,(y0+y1)/2)); sl=lambda c,zz: ext(c,.02,zz); o.append(hull(sl(r(0),z),sl(r(6),z+hz),sl(r(6),z+hz+9)))
        return union(o)
    b=union(skirt(0,0),plat(ZF_+TL-.01,0)-pock(ZF_+TL,0)); inn=union(skirt(TL,1.6),hull(pl(15-TL,29-TL,97-TL,ZF_-16),pl(15-TL,29-TL,97-TL,ZF_-.02)),plat(ZF_-.01,1.0)-pock(ZF_,2.4))
    ys=np.linspace(-640,640,65); low=ext(poly2([(-640,2700)]+[(y,roof_z(y)+4.0) for y in ys]+[(640,2700)]),1200,-600).transform(A([[0,0,1,0],[1,0,0,0],[0,1,0,0]],float)); b=b-inn-low
    P=[lid_panel(q) for q in(1,-1)]; b=diff(b,[ext(c,8,ZP-2) for c in P]); b=union(b,[SH._lift([(c.offset(.4),ZP),(c,ZP),(c.offset(-4,JoinType.Round,2,16),ZP-4)],TL) for c in P])
    b=diff(b,[cyl(6.6,60,ZF_-16,n=16).translate((x,y,0)) for x,y in HSC+BSC+GSC]); return diff(b,[box(70,56,ZF_-2780-.02,at=(-LX-12.5,q*HGY,2780),a='hcl') for q in(1,-1)])
lid=Part(lid_(),WT); F.add(44,lid,HT,ex=[EX(i,0,0,660) for i in(0,1)])
# уплотнитель: полая трубка на отбортовке, прижата к верхней кромке комингса
Zt,Zb=ZF_-.1,ZR+.05
def zf_z(Q,v): return np.stack([Q[:,0],_q(Q[:,1])[:,0],np.full(len(Q),float(v))],1)
so=poly2([(-4,Zt),(8.6,Zt),(8.6,Zt-8),(7,Zb+2),(4.4,Zb),(.4,Zb),(-2.4,Zb+2),(-4,Zt-8)],1.2).to_polygons()[0]; si=poly2([(-1.8,Zt-4.5),(6.4,Zt-4.5),(6.4,Zt-9),(5.2,Zb+3),(3.8,Zb+2.2),(1,Zb+2.2),(-.6,Zb+3),(-1.8,Zt-9)],1).to_polygons()[0]
seal_=diff(loop(so,zf_z),loop(si,zf_z),[box(16,47,3,at=(-LX-2,q*HGY,ZF_-2.75),a='ccl') for q in(1,-1)]); F.add(48,Part(seal_,'rubber'),HT,ex=[EX(i,0,0,430) for i in(0,1)])
# ════════ крепёж к крышке: снизу винт, сверху шайба 18, 6Т, 6, гайка (порядок чертежа) ════════
w18=Part(tube(18,6.6,2.0,c=.3),ZN,kind='washer',h=2.0,d=6)
def lidscrews(i,pts,zl,grip,row,ex,k=4.5):
    F.bolt_up([HT[i]@Tr(x,y,zl)@Rx(180) for x,y in pts],grip,top=[row],bottom=[(22,w18),23,24,25],ex=ex,gap=k)
# ════════ петли ════════
AXO,AXZ=31.0,ZF_-24.5                                                        # ось петли: наружу от кромки проёма, высота
def hinge_lid():
    """петля на люке: полка под отбортовкой, за юбкой — две щёки с отверстиями под ось. Оси: u — назад от кромки проёма, v — вдоль Y, z — машины"""
    z=ZF_-.1; p=ext(poly2([(-38,-22),(37,-20),(37,20),(-38,22)],4),2.5,z-2.5); ck=hull(cyl(14,4,n=24),box(14,16,4,at=(0,z-2.5-AXZ-16+.05,0),a='cll')); s=union(p,[tf(ck,Tr(AXO,v,AXZ)@Rx(90)) for v in(17.2,-13.2)])
    return diff(s,[cyl(6.6,20,z-9,n=16).translate((-24,d,0)) for d in(-12,12)],ry(cyl(8.3,60,-30,n=20),AXO,0,AXZ))
HB_=lambda q: frame((-LX,q*HGY,0),(0,0,1),(-1,0,0))                         # u → −X
hl=Part(hinge_lid(),'zinc_white'); F.add(47,hl,[HT[i]@HB_(q) for i in(0,1) for q in(1,-1)],ex=[EX(i,-430,q*90,860) for i in(0,1) for q in(1,-1)])
def hinge_roof():
    """петля на крыше с осью: опорная площадка на листе (наклон крыши учтён), стойка, втулка и ось Ø8"""
    T=inv(HB_(1))@RF(-LX-49,sY(HGY),0); base=tf(ext(poly2([(-17,-21),(17,-21),(17,21),(-17,21)],3),3,.05)-union([cyl(3.5,9,-2,n=12).translate((-1,d,0)) for d in(-13,13)]),T@Rz(180)@np.eye(4))
    z0=pt(T,(0,0,1.5))[2]; web=hull(box(3,38,max(1.0,AXZ-7.6-z0),at=(AXO+3.4,0,z0),a='ccl'),box(3,21,AXZ-2-z0,at=(AXO+3.4,0,z0),a='ccl'))+box(8,38,3,at=(AXO+6,0,z0-.6),a='ccl')+hull(box(3,3,16,at=(AXO+3.4,0,z0),a='ccl'),box(14,3,2,at=(AXO+10,0,z0),a='ccl')); kn=ry(tube(14,8.1,22,-11),AXO,0,AXZ); w=diff(union(web,kn),ry(cyl(8.1,60,-30,n=20),AXO,0,AXZ))
    ax=ry(union(cyl(7.9,43,-19.5,c=.6,n=20),cyl(12,3,-22.4,c=.6)),AXO,0,AXZ); return asm(('Петля',union(base,w),'zinc_white'),('Ось',ax,'steel',(0,-70,0)))
hr=hinge_roof(); hrm=hr.mirror('y')
F.add(3,hr,[HT[i]@HB_(1) for i in(0,1)],ex=[EX(i,-560,60,330) for i in(0,1)]); F.add(3,hrm,[HT[i]@HB_(-1) for i in(0,1)],ex=[EX(i,-560,-60,330) for i in(0,1)])
for i in(0,1):
    for q in(1,-1): lidscrews(i,[p for p in HSC if p[1]*q>0],ZF_-2.6,2.5+.1+TL,20,EX(i,-430,q*90,860))
# заклёпки: 8 — облицовочный профиль, 4 — петли
rv1=F.P(6,head_='blind',grip=4.75); rv2=F.P(6,head_='blind',grip=6.15)
for i in(0,1):
    F.add(6,rv1,[HT[i]@RF(x,s,1.66) for x,s in C8],ex=EX(i,-60,0,-240)); F.add(6,rv2,[HT[i]@RF(-LX-48,sY(q*HGY+d),3.07) for q in(1,-1) for d in(-13,13)],ex=EX(i,-560,0,440))
# ════════ рычажный механизм ════════
P1=A([0,0,32.0]); P2=A([0,0,ZF_-.1-2.5-24.0-PB]); LA=100.0; hh=(P2-P1)[2]/2; KN=A([-math.sqrt(LA**2-hh**2),0,P1[2]+hh]); S1=A([15.0,0,13.5])      # шарниры в осях нижнего кронштейна (z от верха уголка), колено сзади, палец пружины
EG,ET=14.4,3.0                                                             # полузазор между щёками кронштейнов, толщина щёк
MT=[HT[i]@Tr(XB,q*YL_,PB) for i in(0,1) for q,YL_ in((1,YB),(-1,YB))]; EM=[EX(i,900 if q>0 else -150,q*(330 if q>0 else 760),150 if q>0 else 800) for i in(0,1) for q in(1,-1)]
def low_bracket(em):
    """нижний кронштейн: основание, две щёки, приварная шпилька М14×1,5; аварийный — с передней стенкой под фиксирующую тягу"""
    x1=33 if em else 24; b=ext(poly2([(-20,-17.4),(x1,-17.4),(x1,17.4),(-20,17.4)],3),3); ck=ext(h2(poly2([(-16,2.9),(22,2.9),(22,15),(-16,15)]),circ2(18,(0,P1[2])),circ2(13,(S1[0],S1[2]))),ET)
    b=union(b,[tf(ck,Tr(0,y,0)@Rx(90)) for y in(EG+ET,-EG)])
    if em: b=union(b,diff(box(3,2*EG+.4,20,at=(29,0,2.9),a='ccl'),rx(cyl(10.4,20,-10),29,0,10)))
    b=diff(b,[ry(cyl(6.3,60,-30,n=16),p[0],0,p[2]) for p in(P1,S1)]); st=union(tf(fast.rod(14,1.5,19.6,c0=1.2),Tr(0,0,-22.6)),cyl(13.8,6.5,-3.1),cyl(20,1.6,3.02,c2=.6)); return asm(('Основание со щеками',diff(b,cyl(14,9,-3,n=32)),ZN),('Шпилька приварная М14×1,5',st,ZN,(0,0,45)))
lb1,lb2=low_bracket(False),low_bracket(True); F.add(16,lb1,[MT[0],MT[1]],ex=[A(e)+(0,0,-190) for e in EM[:2]]); F.add(17,lb2,[MT[2],MT[3]],ex=[A(e)+(0,0,-190) for e in EM[2:]])
gs=Part(tube(30,14.3,3.0,c=.4),'rubber',kind='washer',h=3,d=14); ws=Part(tube(30,14.4,2.5,c=.4),ZN,kind='washer',h=2.5,d=14); n14=F.P(12)
for k,T in enumerate(MT):
    e=A(EM[k]); U=T@Tr(0,0,-3.0)@Rx(180); F.add(14,gs,U@Tr(0,0,.05),ex=e+(0,0,-270)); F.add(13,ws,U@Tr(0,0,3.05),ex=e+(0,0,-330)); F.add(12,n14,U@Tr(0,0,5.6),ex=e+(0,0,-395))
def up_bracket():
    """верхний кронштейн под крышкой: площадка с двумя отверстиями и две щёки-косынки; начало — в шарнире P2"""
    z=ZF_-.1-PB-P2[2]; b=ext(rect2(42,34.8,4),2.5,z-2.5); ck=ext(h2(circ2(18),poly2([(-19,z-2.4),(19,z-2.4),(19,z-9),(-19,z-9)])),ET); b=union(b,[tf(ck,Tr(0,y,0)@Rx(90)) for y in(EG+ET,-EG)]); return Part(diff(b,ry(cyl(6.3,60,-30,n=16),0,0,0),[cyl(6.6,20,z-9,n=16).translate((x,0,0)) for x in(-11,11)]),ZN)
ub=up_bracket(); F.add(21,ub,[T@Tr(*P2) for T in MT],ex=[A(e)+(0,0,170) for e in EM])
def levers():
    """пара рычагов: нижний (щёки + перемычка сверху) и верхний (швеллер полкой вверх), ось колена расклёпана, на концах втулки под пальцы"""
    a1=math.degrees(math.atan2(KN[2]-P1[2],KN[0]-P1[0])); a2=math.degrees(math.atan2(P2[2]-KN[2],P2[0]-KN[0])); o=[]
    def arm(w,web,t=2.0,h=9.0,bush=(0,)):      # втулки — отдельно; рычаг вдоль +x от шарнира 0 до LA; щёки ±w/2, полка сверху на участке web
        pl=ext(h2(circ2(2*h),circ2(2*h,(LA,0))),t); s=union([tf(pl,Tr(0,y,0)@Rx(90)) for y in(w/2,-w/2+t)],box(web[1]-web[0],w-.1,t,at=(web[0],0,h-t),a='lcl')); return s
    lo=arm(27.6,(16,46)); up=arm(23.2,(48,96),bush=(LA,)); T1_=Tr(*P1)@Ry(-a1); T2_=Tr(*KN)@Ry(-a2); mir=Rx(180)
    vt=ry(cyl(11,2*EG-.3,-EG+.15),0,0,0); vt=[diff(vt.translate((x,0,0)),ry(cyl(6.3,80,-40,n=16),x,0,0)) for x in(0,LA)]; lo=diff(lo,ry(cyl(11,80,-40),0,0,0),ry(cyl(8.2,80,-40,n=18),LA,0,0)); up=diff(up,ry(cyl(11,80,-40),LA,0,0),ry(cyl(8.2,80,-40,n=18),0,0,0))
    ax=ry(union(cyl(8,32.4,-16.2,n=20),cyl(12,2.2,-17.4,c=.5),cyl(12,2.2,15.2,c=.5)),*KN); return asm(('Рычаг нижний',tf(lo,T1_@mir),ZN,(-70,0,-25)),('Рычаг верхний',tf(up,T2_),ZN,(-70,0,45)),('Ось колена',ax,'steel',(-70,-60,10)),('Втулка',[tf(vt[0],T1_@mir),tf(vt[1],T2_)],ZN,(40,0,0)))
lev=levers(); F.add(19,lev,MT,ex=EM)
fg=F.P(15,hole=2.3,dk=10); FH=lambda T,p: T@frame((p[0],-EG-ET-.05,p[2]),(0,-1,0),(0,0,1)); sp=fast.cotter(2,12,hole_l=6.2)
for k,T in enumerate(MT):
    e=A(EM[k]); s_=(0,-90,0)
    F.add(15,fg,[FH(T,P1),FH(T,P2),FH(T,S1)],ex=[e+(0,-110,-190),e+(0,-110,170),e+(60,-110,-190)]); F.add(18,sp,[FH(T,p)@Tr(-3.1,0,-40+2.3*1.3)@Rx(90) for p in(P1,P2)],ex=[e+(0,110,-160),e+(0,110,200)])
D_=float(np.linalg.norm(KN-S1)); spr=rot.spring_ext(11.6,1.6,D_+3.05+4.1,hook='loop'); u_=(KN-S1)/D_
F.add(26,spr,[T@frame(S1-u_*3.05,u_,(0,0,1)) for T in MT],ex=[A(e)+(-330,-60,-20) for e in EM])
for i in(0,1):
    for j,q in enumerate((1,-1)): lidscrews(i,[p for p in BSC if p[1]*q>0],ZF_-2.6,2.5+.1+TL,20,A(EM[2*i+j])+(0,0,170))
# ── уголки рычагов ──
PL=M3(0,SP_,-36.0)
def lever_angle(em):
    """тот же уголок, что в figs/fig74.py: полка к стрингеру, вторая проходит через окно продольного профиля и лежит на его нижней полке, внутренний конец отогнут горизонтально; em — с открытым пазом и ушком тяги"""
    s1=SB-20.25; q=42 if em else 30; a=W(union(box(30+q,s1-SP_,3,at=(-30,SP_,-39),a='lll'),box(30+q,3,30,at=(-30,s1,-39),a='lhl'))); b=box(30+q,PL[1]+.6-YB+17,3,at=(-30,PL[1]+.6,PB),a='lhh'); h=[cyl(14.6,20,-10).translate((0,YB,PB))]
    if em: h.append(box(14.6,40,20,at=(0,YB,PB-10),a='chl')); b=union(b,diff(box(4,24,20,at=(40,YB,PB-.1),a='ccl'),tf(cyl(10.4,30,-15,n=20),Tr(40,YB,PB+10)@Ry(90))))
    return diff(union(a,b),h)
a5=Part(lever_angle(False),FR); a7=Part(lever_angle(True),FR).mirror('y')
F.add(8,a5,[T1@Tr(XB,0,0),T1@Tr(XB,0,0)@flip],ex=[EX(0,330,260,40),EX(0,330,-260,40)]); F.add(10,a7,T2@Tr(XB,0,0),ex=(330,-260,40))
# ════════ аварийный привод ════════
xt=XB+20.0; LR_=200.0                                                      # конец тяги входит в переднюю стенку кронштейна
def rod6():
    """фиксирующая тяга: x=0 — рабочий конец, резьба М10 спереди, упорный буртик"""
    s=union(cyl(10,LR_-40,0,c=1.2,c2=0),tf(fast.rod(10,1.5,40.02,c1=1),Tr(0,0,LR_-40)),cyl(16,6,52,c=.8)); return Part(tf(s,Ry(90)),ZN)
RT=[T2@Tr(xt,q*YB,PB+10) for q in(1,-1)]; r6=rod6(); F.add(9,r6,RT,ex=[(560,210,-60),(560,-210,260)])
def sleeve():
    """регулирующая втулка: шестигранный поясок, резьба под тягу, гнездо наконечника троса; x=0 — торец со стороны тяги"""
    s=union(cyl(15,36,0,c=.8),hexp(17,9,3,ch=False)); return Part(tf(diff(s,fast.tap(10,1.5,24).translate((0,0,-1)),cyl(9,8,22),cyl(3.8,20,28,n=14)),Ry(90)),ZN)
XS_=xt+LR_-18; RS=[T2@Tr(XS_,q*YB,PB+10) for q in(1,-1)]; sl=sleeve(); F.add(34,sl,RS,ex=[(700,210,-60),(660,-210,260)])
# пластина на оси, фланец, ось
HP=-11.5; XA_=XAX-XC[1]
def plate32(): return Part(diff(ext(slot2(94,18),3),ext(ngon2(4,9.1),9,-3),[cyl(4.2,9,-3,n=14).translate((x,0,0)) for x in(-38,38)]),ZN)
O=RF(XAX,0,0); F.add(39,plate32(),O@Tr(0,0,HP),ex=(1500,420,120))
def flange30(): return Part(diff(union(ext(rect2(26,64,5),3,HD+.05),cyl(22,4.2,HD+3,c2=.8)),cyl(14.2,40,-40),[cyl(4.4,40,-40,n=14).translate((0,y,0)) for y in(-24,24)]),ZN)
F.add(37,flange30(),O,ex=(1500,420,-60)); F.add(38,F.P(38),[O@Tr(0,y,HD+3.05) for y in(24,-24)],ex=(1500,420,30))
def axle29():
    """ось: средняя часть Ø14, под пластину и ручки — квадрат 9, торцевые отверстия М4"""
    s=union(cyl(14,HP+31.6,-31.6,n=28),cyl(14,17,HP+3.1,n=28),ext(ngon2(4,9),18.5+41.2,-41.2)); s=s^cyl(14,90,-45,n=28); return Part(diff(s,[tf(fast.tap(4,.7,11),T) for T in(Tr(0,0,18.5-10.9),Tr(0,0,-41.3))]),'steel')
F.add(36,axle29(),O,ex=(1500,420,40))
def handle25():
    """ручка: ступица с квадратным гнездом, сужающийся рычаг, снизу выборка с рёбрами; z=0 — торец ступицы у уплотнителя, вверх — к винту"""
    s=hull(cyl(29,13,c=1.6,c2=1.2),rbox(12,15,9,3,at=(70,0,4),a='ccl')); s=diff(s,ext(ngon2(4,9.15),9.6,-.01),cyl(4.4,30,-3,n=14)); w=hull(cyl(19,4,-.1).translate((24,0,0)),box(30,7,3,at=(56,0,-.1+3.9),a='ccl')); return Part(diff(s,w-box(80,2,10,at=(40,0,-1),a='ccl')),'plastic_red')
hd=handle25(); U1=O@Tr(0,0,9.05); U2=O@Tr(0,0,-31.7)@Rx(180); F.add(29,hd,[U1,U2],ex=[(1500,420,420),(1500,420,-430)]); F.add(28,F.P(28),[U1@Tr(0,0,13.02),U2@Tr(0,0,13.02)],ex=[(1500,420,520),(1500,420,-520)])
def seal33(): return Part(rev([(7.05,.05),(15,.05),(15,2.4),(13,3.4),(13,5.6),(15,6.6),(15,9),(7.05,9),(7.05,7),(7.8,6.2),(7.8,2.8),(7.05,2)]),'rubber')
F.add(40,seal33(),O,ex=(1500,420,300))
def cover28():
    """облицовка: чаша с фланцем, эксцентричное отверстие оси, четыре отверстия под винты; начало — центр, z=0 — плоскость фланца у потолка"""
    s=rev_sheet([(0,15.9),(66,15.9),(74.4,-1.1),(89,-1.1)],2.2,2.6); s=union(s,torus(176.5,2.2,-1.1,m=8)); return Part(diff(s,cyl(16.5,60,-30).translate((XAX-XCV,0,0)),[cyl(4.6,30,-15,n=14).translate((x*DH,y*DH,0)) for x in(-1,1) for y in(-1,1)],cyl(3,20,10,n=10).translate((22,30,0))),WT)
OC=RF(XCV,0,-46.15); F.add(35,cover28(),OC,ex=(1500,420,-240)); F.add(27,F.P(27),[OC@Tr(x*DH,y*DH,-2.25)@Rx(180) for x in(-1,1) for y in(-1,1)],ex=(1500,420,-360))
# пломба: проволочная петля через рычаг ручки и отверстие в чаше
def seal26():
    """оси облицовки (z вверх): проволока охватывает рычаг нижней ручки, проходит в отверстие чаши и заделана в пломбу"""
    w=pipe(spline([(24,17,6.5),(24,9.6,2.2),(24,0,.9),(24,-9.8,2.4),(24,-11,7),(24,-9.4,11.6),(24,0,12.4),(23,14,12.3),(22.4,26,13),(22,30.4,15.5),(22.2,31,19.4),(22.8,29.6,20.2),(22.6,29.2,16),(23.4,24,9.5)],4,True),.8,r=0,n=6,closed=True); pl=tf(diff(union(cyl(10,4.5,-2.3,c=.5),ext(label2('П',4.5),.3,2.1)),cyl(1.2,30,-15,n=8)),Tr(24.2,20.5,8)@Rx(75)); return asm(('Проволока',w,'steel_bright'),('Пломба свинцовая',diff(pl,w),'zinc_white',(0,35,-15)))
# ── тросы ──
HR=2.8                                                                     # диаметр троса
def fl(P): return M3(*A(P,float).T)
def cable(q,xe):
    """трос: петля-наконечник на пластине → косая ветвь → угол в трубке → наконечник во втулке; координаты развёртки"""
    x1=XC[1]+XS_+27; y1=SRD; h1=HRD; R=36.0; xc=x1+22; a=[(XAX+xe,q*9.5,HP-1.9),(XAX+xe,q*22,HP-2.6)]; b=[(xc+R*.5,q*(y1-R-75),-19.0),(xc+R,q*(y1-R-14),h1+.4)]; th=np.radians(np.linspace(0,90,8)); arc=[(xc+R*math.cos(t),q*(y1-R+R*math.sin(t)),h1) for t in th]; c=[(x1,q*y1,h1)]
    return a,b,arc,c
CB=[]
for q,xe,row,ex in((1,-38,31,(1100,300,-160)),(-1,38,32,(1100,-120,140))):
    a,b,arc,c=cable(q,xe); P=np.vstack([spline(fl(a+b+arc[:1]),6)[:-1],fl(arc),fl(c)]); rope=pipe(P,HR,r=0,n=8); eye=tf(union(tube(11,4.3,2.6,-1.3),diff(box(5.4,10.5,2.6,at=(0,1.0,0),a='clc'),cyl(5,9,-4))),Tr(*M3(XAX+xe,0,HP-1.45))@(np.eye(4) if q>0 else flip)); piv=tf(union(cyl(4.1,7.2,-3.1,n=14),cyl(7.5,1.4,3.05,c=.3),cyl(7,1.2,-4.0,c=.3)),Tr(*M3(XAX+xe,0,HP))); e=T2@Tr(XS_+23.5,q*YB,PB+10); fer=tf(rx(union(cyl(8.6,5,0,c=.8),cyl(5,2,5)),0,0,0),e)
    CB.append(rope); F.add(row,asm(('Канат',diff(rope,eye,fer),'steel_bright'),('Наконечник с ушком',eye,'steel_bright',(0,-30*q,20)),('Ось наконечника',diff(piv,eye),ZN,(0,0,45)),('Наконечник втулки',diff(fer,rope),'brass',(40,0,0))),ex=ex)
def tube33(q):
    a,b,arc,c=cable(q,0); p0=A(b[1]); L=fl([tuple(p0*.35+A(arc[0])*.65)]+arc+[(arc[-1][0]-12,arc[-1][1],arc[-1][2])]); return Part(pipe(L,6.4,3.4,r=0,n=12),'plastic_black')
tL=tube33(1); F.add(33,tL,ex=(1100,340,-120)); F.add(33,tL.mirror('y'),ex=(1100,-160,180))
F.add(30,seal26(),OC,ex=(1560,470,-380))
# ════════ поручень люка ════════
ZU=ZP; HC=44.0; DT=25.0; LG=2*GY+14.0; TF_=8.0                                      # низ верхней площадки, до оси трубы, диаметр, длина, полка кронштейна
def grip36():
    """кронштейн поручня: литой — площадка с закруглёнными концами плавно сходит к гнезду трубы (гнездо глухое, с внутренней стороны), сверху облегчающий карман, по концам пазы и колодцы под головки винтов; z=0 — плоскость крышки, вниз; ось трубы вдоль y"""
    s=hull(ext(rect2(64,25,11),TF_,-TF_),ry(cyl(37,25,-12.5,c=1.5,c2=1.5),0,0,-HC)); pk=hull(ext(rect2(25,12,3),1,-.99),ext(rect2(19,11,3),1,-HC+DT/2+4.5))
    return Part(diff(s,pk,ry(cyl(DT+.7,40,-9.5),0,0,-HC),[ext(slot2(8.5,6.6),20,-12).translate((x,0,0)) for x in(-21,21)],[cyl(12.8,90-TF_,-90,n=24).translate((x,0,0)) for x in(-21,21)],cyl(4.4,40,-HC-30,n=14)),'plastic_black')
gb=grip36(); gT=[(1,Rz(180)),(-1,np.eye(4))]
F.add(43,gb,[HT[i]@Tr(GX,q*GY,ZU-.05)@R for i in(0,1) for q,R in gT],ex=[EX(i,1000 if i else 700,q*230,1050) for i in(0,1) for q,R in gT])
tb=Part(diff(ry(tube(DT,DT-5,LG,-LG/2,c=.6),0,0,0),[cyl(3.2,30,-DT/2-3,n=10).translate((0,q*GY,0)) for q in(1,-1)]) ,'zinc_white'); F.add(42,tb,[HT[i]@Tr(GX,0,ZU-.05-HC) for i in(0,1)],ex=[EX(i,1000 if i else 700,0,960) for i in(0,1)])
for i in(0,1):
    F.add(27,F.P(27),[HT[i]@Tr(GX,q*GY,ZU-HC-18.6)@Rx(180) for q in(1,-1)],ex=[EX(i,1000 if i else 700,q*230,900) for q in(1,-1)]); [lidscrews(i,[p for p in GSC if p[1]*q>0],ZU-.05-TF_,TF_+.05+TL,41,EX(i,1000 if i else 700,q*230,1050)) for q in(1,-1)]
# ════════ таблички и заглушка ════════
def sticker(w,h,base,bodies): return asm(('Табличка',Part([(rbox(w,h,.5,3,at=(0,0,.1),a='ccl'),base)]+bodies),None,(0,0,12)),('Клеевой слой',rbox(w-1,h-1,.09,3),'glass',(0,0,0)))
t38=sticker(62,58,'label',[(union([tf(label3('ЛЮК АВАРИЙНЫЙ',4.2,.25),Tr(0,21,.6))]+[box(50-9*(k%3==2),1.5,.25,at=(-25,14-5.2*k,.6),a='lll') for k in range(5)]+[ext(poly2([(-20,-24),(-6,-24),(-6,-28),(4,-21),(-6,-14),(-6,-18),(-20,-18)]),.25,.6),torus(11,1.6,.7).translate((14,-20,0))]),'dial')])
t39=sticker(62,58,'plastic_green',[(union(tf(label3('ЗАПАСНЫЙ',7.2,.25),Tr(0,16,.6)),tf(label3('ВЫХОД',7.2,.25),Tr(0,3.5,.6)),ext(poly2([(-20,-20),(6,-20),(6,-26),(22,-15),(6,-4),(6,-10),(-20,-10)]),.25,.6)),'label')])
ZQ=ZP-4+TL+.02; F.add(45,t38,T2@Tr(195,84,ZQ)@Rz(-90),ex=(0,0,685)); F.add(46,t39,T2@Tr(195,-84,ZQ)@Rz(-90),ex=(0,0,685))
plug=Part(rev([(0,3.6),(9,3.4),(15,1.4),(16,.1),(9.4,.05),(9.4,-1.2),(11.4,-1.9),(9.6,-7),(6,-8),(6,-2),(0,-2)]),'rubber'); F.add(49,plug,RF(XAX+1260.0,0,0),ex=EX(0,900,-900,260))
F.skip(1,'ASM',of=[44,48,47,21,19,42,43],note='аварийно-вентиляционный люк (место 2): крышка с петлями, рычагами и поручнем'); F.skip(2,'ASM',of=[44,48,47,21,19,42,43],note='вентиляционный люк (место 1)')
# ════════ принятое без источника ════════
F.notes+=['Поперечины третьего места (люка на нём нет) сдвинуты вперёд на 110 мм: на чертеже рис. 74 от задней поперечины до дуги № 3 около 220 мм, а вплотную к дуге они ложились бы на площадку поручня.',
'Люков два — на местах 1 (вентиляционный) и 2 (аварийно-вентиляционный, привод у передней кромки, как поз. 46–48 рис. 74); шесть поперечин = по две на каждое из трёх мест крыши, третье место закрыто панелью 74.033.',
'Люки открываются передней кромкой вверх: петли сзади, рычаги спереди (уголки рычагов на рис. 74 — у передних кромок проёмов).',
'Проём 640×920 (вытянут поперёк) — из layout, по чертежу рис. 74; крышка у крыши ≈700×1128 мм, плечо скруглено, низ юбки в 4 мм от крыши и идёт по её кривизне; верх крышки Z=2946, на 46 мм выше конька, головки болтов — до 2957 (высота автобуса по каталогу 2960) — по фотографиям photo_rear_right_side и photo_right, где крышка ниже и круглее прежней; петли на |Y|=300, кронштейны поручня стоят в вырезах углублений крышки (межцентровое 390 мм по чертежу); детали мелких узлов на чертеже увеличены вдвое (по длине винтов М6×18), размеры сняты с учётом этого.',
'Из 24 заклёпок 3,3×13 на каждый люк приходится 12: 8 — облицовочный профиль, 4 — петли на крыше.',
'Третий палец 6×40 каждого рычажного механизма (без шплинта: 12 пальцев на 8 шплинтов) держит нижний зацеп пружины; ось колена входит в рычаги в сборе.',
'Аварийный привод: поворот ручки тянет оба троса, тяги выходят из передних стенок кронштейнов 3205-8104040, шпилька выходит из открытого паза уголка — люк освобождается. Схема восстановлена по составу деталей.',
'Заглушка 3205-8104120 закрывает отверстие под ось привода в одинаковой панели первого люка. Левый уголок аварийного привода — в составе стрингера 74.093.']
F.port('поручень люка',[HT[i]@Tr(GX,0,ZU-HC)@Rx(180) for i in(0,1)],'оси поручней на крышках, +Z вниз, в салон')
F.view=[dict(dir='118.7,35',ex=1.0),dict(dir='118.7,35',ex=1.0,only='4,5,9,10,11,44,45,46,47,48,3,42,43,16,17,19,21,26,12,13,14,15,18,20,22,23,24,25,41,27,28,29,30,31,32,33,34,35,36,37,38,39,40',zoom='76.011,76.010,76.045,76.029,76.036*1.7')]          # второй вид — крупно аварийный люк с приводом
F.save()
