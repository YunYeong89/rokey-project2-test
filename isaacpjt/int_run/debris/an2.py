from common import *
P={"기지1":(6.5,6.5),"기지2":(17,5),"탐1":(6,9.5),"탐2":(9,8.5),"탐3":(11.5,6.5),"탐4":(14.5,6.5),"후보":(12.5,7)}
# 구역 대표
Z={"중앙복도서":(-19,5.1),"중앙복도중":(-8.8,4.9),"로비":(1,2.8),"북복도":(-12,12.4),"서연결":(-30.8,10.6),"서동복도남":(-40.3,12),"서동복도북":(-40.3,31),"동복도남":(19,2),"동복도중":(19,14.5),"동복도북":(19,27)}
al=set(range(len(I)))
for nm,rem in [("잔해없음",al)]+[(f"low {t:.2f}",{i for i in al if I[i]["group"] in("Rubble","Embers") or low(i,t)}) for t in (.10,.15,.20)]+[("Chunks 전부",{i for i in al if I[i]["group"]=="Chunks"})]:
    d=clear(occ_with(rem)); ks=list(P)+list(Z); v,_=widest(d,rc(6.5,6.5),[rc(*{**P,**Z}[k]) for k in ks])
    print(nm,"치움",len(rem),"|",{k:f"{d[rc(*{**P,**Z}[k])]:.2f}/{x:.2f}" for k,x in zip(ks,v)})
    for t in(.35,.5,.8,1.0,1.25): 
        L,n=label(d>=t); l=L[rc(6.5,6.5)]; print(f"   여유≥{t}: {(L==l).sum()*.0025 if l else 0:.0f} m2",end="")
    print()
