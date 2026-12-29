"""Рис. 15 — форсунки 171.1112010-01 (4 шт.) в гнёздах головки рис. 3. Оси детали: z — вдоль форсунки от носка распылителя вверх, x — вперёд по двигателю, y — наружу (к штуцеру подвода)."""
import sys,os; sys.path.insert(0,os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from registry import *; from rot import *; from sdf import flange_outline; from layout import *
F=Fig(15); F.base=ENGINE; F.dups(); INJ=port(3,'форсунки',F.base); P3=ports(3)['форсунки']; S0,SL=P3['s0'],P3['flange']; tap,rod=fast.tap,fast.rod
# ступени по оси (z от носка): прокладка S0…, гайка, распылитель, корпус, колпак
ZN=S0+2.0; ZB0=ZN+3; ZB1=ZB0+24; ZN1=ZN+44; ZT0=SL+54; ZT1=ZT0+20; ZC=ZT0+1.5; LG=14.0; RF=6.8                 # низ гайки; уступ и торец распылителя; верх гайки; плечо и торец верхней резьбы корпуса; низ колпака; толщина ушей; радиус топливного канала
A=35.0; du=np.array([0,math.cos(math.radians(A)),math.sin(math.radians(A))]); US=SL+10; TU=lambda d: frame(np.array([0,0,US])+du*d,du,(1,0,0)); D0,D1=13.5,27.0                                  # штуцер: направление, дно и торец бобышки
PIN=[(RF*math.cos(math.radians(a)),RF*math.sin(math.radians(a))) for a in(205,335)]; CH=(0.,RF)
def body():
    """корпус форсунки: ствол Ø24, резьбы М20×1,5 на концах, уши под болты М10, гранёная бобышка штуцера, сверления"""
    s=union(cyl(24,ZT0-ZN1-.6,ZN1+.6,c=.6),tf(rod(20,1.5,ZN1-ZB1+.2,c0=1),Tr(0,0,ZB1)),cyl(18.2,1.2,ZN1-.2),tf(rod(20,1.5,ZT1-ZT0-1.8,c1=1),Tr(0,0,ZT0+1.8)),cyl(18.2,2.2,ZT0-.1))
    o=flange_outline([(24,0),(-24,0)],21,body=26,hull=True); ear=ext(o,LG-1.2,SL)+hull(ext(o,.05,SL+LG-1.2),ext(o.offset(-1.1),.05,SL+LG)); w=hull(ext(circ2(24)+rect2(34,17,6),.1,SL+LG-.1),ext(circ2(23.6),.1,SL+LG+9))-cyl(60,1,0); neck=hull(ext(rect2(36,19,8),.1,SL),ext(circ2(23.6),.1,SL-0.1))
    sq=rect2(25,25)^rect2(31,31).rotate(45); bs=hull(tf(ext(sq.offset(-1.2),.1,D1-.1),TU(0)),tf(ext(sq,.1,D1-1.3),TU(0)),tf(ext(sq,.1,D0-1.5),TU(0)),cyl(23.6,24,US-8.8))
    s=union(s,ear,w^box(40,24,40,at=(0,0,SL),a='ccl'),neck,bs)
    c=[cyl(8,80,ZB1-1),cyl(11.0,40,SL+22),tf(tap(12,1.0,21),Tr(0,0,ZT1-20)),cyl(12.6,1,ZT1-.6,d2=13.6),cyl(2.2,SL+16-ZB1,ZB1-1).translate((*CH,0)),tf(cyl(2.4,9.5,-6.5),TU(D0)),tf(tap(16,1.5,D1-D0+1),TU(D0)),tf(cyl(17,2,-.9,d2=20),TU(D1))]
    c+=[tf(cyl(15.0,D1-D0-10,0),TU(D0))]+[cyl(11,60,SL-10).translate((x,0,0)) for x in(24,-24)]+[cyl(22,60,SL+LG).translate((x,0,0))-cyl(24.4,300) for x in(24,-24)]+[cyl(1.9,3.4,ZB1-1).translate((*p,0)) for p in PIN]
    return Part(diff(s,c),'steel',proxy=diff(union(cyl(24,ZT0-ZN1-.6,ZN1+.6),cyl(18.4,ZT1-ZB1,ZB1),ear,bs),cyl(8,80,ZB1-1),cyl(11,60,SL+22),cyl(11.95,30,ZT1-20),tf(cyl(16,30,0),TU(D0)),[cyl(11,60,SL-10).translate((x,0,0)) for x in(24,-24)],[cyl(22,60,SL+LG).translate((x,0,0))-cyl(24.4,300) for x in(24,-24)],[cyl(1.9,3.4,ZB1-1).translate((*p,0)) for p in PIN]))
nt=union(cyl(24.5,ZN1-ZN-9,ZN+9,c=.6),hexp(20.8,10,ZN,ch=False)^cyl(24.2,10,ZN,c=1.4,c2=0)); nt=diff(nt,cyl(9.3,10,ZN-1),cyl(17.15,ZN1-ZB0+1,ZB0),tf(tap(20,1.5,ZN1-ZB1+1.5),Tr(0,0,ZB1-1)),cyl(20.4,1.2,ZN1-1,d2=22.4))
nut1=Part(nt,'steel_dark',proxy=diff(nt,cyl(20,30,ZB1-1)))
noz=rev([(0,0),(1.5,.35),(2.2,1.6),(2.2,3.2),(4.5,6.2),(4.5,ZB0),(8,ZB0),(8.5,ZB0+.5),(8.5,ZB1-.5),(8,ZB1),(0,ZB1)]); noz=diff(noz,rev([(0,1.5),(.7,1.6),(1.0,2.4),(2.3,4.6),(2.3,33),(4.2,34.5),(4.2,37),(3.02,38.6),(3.02,ZB1+1),(0,ZB1+1)]),cyl(1.8,ZB1-34,35.2).translate((*CH,0)),tf(cyl(1.6,8),frame((0,3.2,34.8),(0,.87,.5))),[cyl(1.9,3.4,ZB1-2.4).translate((*p,0)) for p in PIN],[tf(cyl(.35,4,n=8),frame((0,0,2.0),(math.cos(a),math.sin(a),-.35))) for a in np.radians([18,90,162,234,306])]); nozzle=Part(noz,'steel_bright')
needle=Part(rev([(0,2.0),(.95,2.6),(2.0,4.7),(2.0,33.4),(3.0,36.4),(3.0,49.6),(1.3,50.2),(1.3,53.6),(.9,54),(0,54)]),'steel_bright')
Zr=ZB1+.5; Zc=SL+23.; shtok=Part(rev([(0,Zr+2.55),(1.45,Zr+2.5),(1.45,Zr),(2.7,Zr),(3.0,Zr+.4),(3.0,Zc-1),(5.1,Zc-.6),(5.1,Zc+3.6),(4.8,Zc+4),(2.9,Zc+4),(2.9,Zc+9.4),(2.4,Zc+10),(0,Zc+10)]),'steel')
Zs=ZT1-17.; sp=spring(10.7,2.0,Zs-Zc-4.1,9.5).tf(Tr(0,0,Zc+4.05))
sc=diff(union(tf(rod(12,1.0,ZT1+6-Zs,c0=.8,c1=.8),Tr(0,0,Zs)),cyl(5.6,3,Zs-2.8,c=.5),cyl(8.4,1.6,ZT1+5.9)),box(1.8,20,4,at=(0,0,ZT1+4.6),a='ccl'),cyl(3,60,Zs-4)); screw9=Part(sc,'steel_dark',proxy=diff(union(cyl(11,ZT1+6-Zs,Zs),cyl(5.6,3,Zs-2.8)),cyl(3,60,Zs-4)))
lock=fast.nut(12,1.0,S=15,m=4.6,mat='steel_dark')
H7=42.0; cp=union(cyl(24,H7-13,ZC,c=.6,c2=.3),hexp(21,14,ZC+H7-14)); cp=cp^cyl(24.2,H7,ZC,c=.4,c2=1.2); cp=diff(cp,tf(tap(20,1.5,ZT1-ZC+1),Tr(0,0,ZC-.5)),cyl(18.4,30.5,ZC),cyl(12.6,3.0,ZC+30.4,d2=9.4),tf(tap(10,1.0,14),Tr(0,0,ZC+H7-13)),cyl(9,1.02,ZC+H7-1,d2=11)); cap7=Part(cp,'steel_dark',proxy=diff(cp,cyl(20,ZT1-ZC+.5,ZC-.5)))
w6=Part(tube(26,20.3,1.5,c=.25),'copper')
ob=Part(rev([(6.62,0),(9.2,0),(9.9,.5),(9.9,1.5),(9.2,2),(8.2,2),(8.0,1.5),(6.62,1.5)]),'steel'); pr=Part(tube(13.1,9.3,2,c=.25),'copper')
# штуцер: рамка — торец бобышки (z=0), шестигранник наружу, резьба М16 внутрь, носок М14×1,5 под накидную гайку трубки
def union5():
    s=union(cyl(21.6,1.2,0,c=.4),hexp(22,9,1,both=False),tf(rod(16,1.5,11,c0=1.2),Tr(0,0,-11)@Rz(240)),cyl(15,.2,-.1),cyl(12.0,3,9.9),tf(rod(14,1.5,12.5,c1=1.2),Tr(0,0,12))); s=diff(s,cyl(4,60,-20),cyl(9.6,4.6,-11.01),cyl(4,5,20.6,d2=10.4)); return Part(s,'zinc',proxy=diff(union(cyl(21.6,10,0),cyl(14.2,11,-11),cyl(12.4,24.5,0)),cyl(4,60,-20),cyl(9.6,4.6,-11.01),cyl(4,5,20.6,d2=10.4)))
u5=union5(); g3=Part(tube(14.0,5.2,1.0,c=.2),'copper')
m4=union(tube(9.4,8.0,2.6),*[box(8.2,.5,.5,at=(0,y,.9),a='ccc') for y in(-3,-2,-1,0,1,2,3)],*[box(.5,8.2,.5,at=(x,0,1.2),a='ccc') for x in(-3,-2,-1,0,1,2,3)]); f4=Part(m4,'brass')
pin=Part(cyl(1.85,5,c=.3),'steel_bright'); e2=lambda z: (-50,0,z); b6=body()
for T in INJ:
    with F.sub(T):
        F.add(6,b6)
        F.add(5,nut1,ex=(0,0,-45)); F.add(18,nozzle,ex=e2(-30)); F.add(16,needle,ex=e2(42)); F.add(17,pin,[Tr(x,y,ZB1-2.3) for x,y in PIN],ex=(-34,0,-4)); F.add(15,shtok,ex=e2(72)); F.add(14,sp,ex=e2(90)); F.add(13,screw9,ex=e2(102))
        F.add(12,lock,Tr(0,0,ZT1+.02),ex=e2(124)); F.add(11,cap7,Rz(168),ex=(0,0,96)); F.add(10,w6,Tr(0,0,ZT0),ex=(0,0,60)); F.add(19,ob,Tr(0,0,S0),ex=e2(-68)); F.add(20,pr,Tr(0,0,S0),ex=e2(-84))
        F.add(7,g3,TU(D0+.05),ex=du*30); F.add(8,f4,TU(D0+1.1),ex=du*43); F.add(9,u5,TU(D1),ex=du*62)
F.per(17,4,'Рис. 15: штифты — по 2 на каждый распылитель (в таблице количество на одну форсунку)')
F.skip(1,'ASM',of=[19,20]); F.skip(2,'ASM',of=[5,6,7,8,9,10,11,12,13,14,15,16,17,18]); F.skip(3,'ASM',of=[5,6,11,12,13,15]); F.skip(4,'ASM',of=[16,18])
F.port('форсунки штуцер',[T@TU(D1+24.5) for T in INJ],'носок штуцера М14×1,5, конус Ø10,4 под ниппель трубки высокого давления (+Z в трубку, почти горизонтально влево)',d=14,P=1.5,M=14); F.port('форсунки слив',[T@Tr(0,0,ZC+H7) for T in INJ],'верх колпака, М10×1 глубиной 13 под болт-штуцер дренажа (+Z вверх по оси форсунки)',d=10,P=1.0,h=13)
F.port('форсунки фланец',[T@Tr(s*24,0,SL+LG) for T in INJ for s in(1,-1)],'верх ушей: болты М10×35 рис. 9 (строка 18) с пружинной шайбой, толщина уха 14, дальше М10 в головке',d=10,P=1.5,grip=LG)
F.view=dict(dir='138,9',ex=1.0)
F.notes+=['Рис. 15: длины форсунки сняты с чертежа (масштаб по стволу Ø24); резьбы колпака, гайки и штуцеров приняты: М20×1,5, М12×1, М16×1,5, М14×1,5, слив М10×1']
F.save()
