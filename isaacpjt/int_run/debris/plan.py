"""빼야 할 잔해 목록 만들기: 통로 폭 안 (2.5 m / 그보다 좁은 안) + 들어갈 방"""
from cut import *
import sys
ev=lambda x,y:(lambda r,c:(r//2*2,c//2*2))(*rc(x,y))
C=[((6.5,6.5),(19,8)),((19,8),(19,27)),((19,8),(18.5,1)),((6.5,6.5),(0,10.6)),((0,10.6),(-12,10.6)),((-12,10.6),(-27,11)),((-27,11),(-40.3,11.5)),((-40.3,11.5),(-40.3,29)),((-27,11),(-22,4)),((-22,4),(-4,2.5)),((-4,2.5),(6.5,3)),((6.5,3),(6.5,6.5))]
RM=[((19,19.5),(23,19.3)),((19,27),(14.6,27)),((-4,10.6),(-8,14)),((-40.3,8.8),(-44,8.8))]
W=float(sys.argv[1]); tot={}
for a,b in C+RM:
    r=need(ev(*a),ev(*b),W,low0)
    print(a,b,"없음" if r is None else (round(r[2],2),len(r[1]),sum(I[i]["group"]!="Chunks" for i in r[1])))
    for i in (r[1] if r else ()): tot.setdefault(i,f"{a}->{b}")
with open(f"{B}/clear_{W:.2f}.txt","w") as f:
    f.write(f"# 통로 반폭 {W} m 에 걸리는 잔해 {len(tot)}개 (--clear-debris low 다음에 추가로 뺀다)\n")
    for i,l in sorted(tot.items()): x=I[i]; f.write(f"{x['path']}  # {x['group']} 높이 {height(i):.2f} 크기 {x['size'][0]:.1f}x{x['size'][1]:.1f} 위치 ({x['center'][0]:.1f},{x['center'][1]:.1f}) 구간 {l}\n")
print("합",len(tot),"큰것",sum(I[i]["group"]!="Chunks" for i in tot))
