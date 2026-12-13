# randppl.py <씨앗> [사람 수] [mix: 서기 · 옆 · 엎드림 한 명씩] : 갈 수 있는 빈 바닥에서 사람 자리를 무작위로. 벽 · 가구에서 0.5 m 넘게, 서로 2.5 m, 두 로봇 출발점에서 2 m 넘게. 탐색 범위 안, 북쪽 벽 바깥 통로도 포함
import sys,numpy as np,cv2; sys.path.insert(0,"/home/rokey/ares-int4/int4/slam_records/scripts"); from rec_lib import *
r=np.random.default_rng(int(sys.argv[1])); n=int(sys.argv[2]) if len(sys.argv)>2 else 3; g,x=grid(L+"S4_onA/mapper.npz"); free=(g==0).astype(np.uint8); d=cv2.distanceTransform(free,cv2.DIST_L2,5)*.05
k,lab=cv2.connectedComponents(((d>.35)).astype(np.uint8)); me=lab[int((1.2+8)/.05),int((3.4+20)/.05)]; yy,xx=np.mgrid[:g.shape[0],:g.shape[1]]; X=-20+(xx+.5)*.05; Y=-8+(yy+.5)*.05
ok=(lab==me)&(d>.5)&(X>-11)&(X<8.8)&(Y>-2)&(Y<9.3); P=[(3.4,1.2,2),(8.,-1.6,2)]; out=[]
while len(out)<n:
    i=r.integers(ok.sum()); a,b=X[ok][i],Y[ok][i]
    w=int(r.integers(0,360)); pose=("stand","side","prone")[len(out)%3] if len(sys.argv)>3 else "stand"; t=np.radians(w); u={"side":(np.cos(t),np.sin(t)),"prone":(np.sin(t),-np.cos(t))}.get(pose,(0,0))
    body=all(d[int((b+k*u[1]+8)/.05),int((a+k*u[0]+20)/.05)]>.35 for k in np.linspace(0,1.6,9))          # 누운 몸이 벽 · 가구에 걸리지 않게
    if body and all(np.hypot(a-p,b-q)>s for p,q,s in P): P.append((a,b,2.5)); out.append(f"{a:.1f},{b:.1f},{w},{pose}")
print(";".join(out))
