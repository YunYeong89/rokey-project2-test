# explore_stats.py <run...> : robot1 탐색 비교. 탐색 시간 (첫 출발 → 탐색 끝), 거리, 다시 지나간 비율, 들어간 구역
import csv,re,sys,numpy as np
Z={"서쪽 홀":(-11.5,-9,-2.2,5.3),"의자 줄 남쪽":(-9,-4,-2.6,0),"의자 줄 북쪽":(-9,-4,1.5,5.3),"가운데 홀":(-4,0,-2.6,5.3),"안내대 안":(0.3,4.4,2.9,4.5),"안내대 뒤 통로":(-0.3,4.6,4.6,5.4),"안내대 앞":(0,5,-2.6,2),"동쪽 홀":(5,9,-2.6,5.4),"북동":(3.8,9,5.4,9.5),"북쪽 통로":(-11.5,3,9,10.6)}
for r in sys.argv[1:]:
    d="/home/rokey/ares_logs/int4slam/"+r; T=np.array([[float(q[k]) for k in("wall","t","x","y")] for q in csv.DictReader(open(d+"/trace.csv")) if q["robot"]=="robot1"]); pl=open(d+"/planner.log").read(); nav=open(d+"/nav.log",errors="ignore").read()
    f=lambda p,s:[float(x) for x in re.findall(r"\[(\d+\.\d+)\][^\n]*"+p,s)]
    a=f("탐색 재개",pl)[0]; e=(f("탐색 끝",pl) or f("임무 종료",nav) or [T[-1,0]])[0]; on=f("탐색 재개",pl); off=f("탐색 멈춤",pl); sim=lambda w:float(np.interp(w,T[:,0],T[:,1]))
    act=0; w=a
    for s in on:
        if s>e: break
        o=min([x for x in off if x>s]+[e]); act+=sim(min(o,e))-sim(s)
    K=(T[:,0]>=a)&(T[:,0]<=e); X=T[K]; st=np.hypot(np.diff(X[:,2]),np.diff(X[:,3])); C={}; tot=st.sum(); rep=0
    for (w,t,x,y),s in zip(X[1:],st):
        c=(round(x/.5),round(y/.5)); near=[C.get((c[0]+i,c[1]+j)) for i in(-1,0,1) for j in(-1,0,1)]; near=[q for q in near if q is not None]
        if near and t-min(near)>15: rep+=s
        C.setdefault(c,t)
    zs=[n for n,(x0,x1,y0,y1) in Z.items() if ((X[:,2]>x0)&(X[:,2]<x1)&(X[:,3]>y0)&(X[:,3]<y1)).sum()>3]; left=re.findall(r"탐색 끝: 카메라로 안 본 곳 ([\d.]+)",pl)
    print(f"{r}: 탐색 시작→끝 {sim(e)-sim(a):.0f} s (움직인 시간 {act:.0f} s) | 거리 {tot:.0f} m | 다시 지나간 비율 {100*rep/tot:.0f}% | 구역 {len(zs)}/10, 안 간 곳 {[n for n in Z if n not in zs]} | 안 본 곳 {left} m2 | 평균 속도 {tot/max(act,1):.2f} m/s | Nav2 도착 {pl.count('[NAV2] 도착')} 못 감 {pl.count('[NAV2] 못 감')}")
