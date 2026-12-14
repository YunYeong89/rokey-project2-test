from rec_lib import *
import re,glob
import sys; only=sys.argv[1:]
for d in "E01_shadow1 E02_match_off E03_params E04_missed_beams E05_flat_corridor E06_lidar_slices E00_map_compare".split(): os.makedirs(M+d,exist_ok=True)
A=-math.pi+np.arange(3200)*2*math.pi/3200; R=np.fromfile(L+"kt/scans.bin").reshape(-1,3204); T,P,S=R[:,0],R[:,1:4],R[:,4:]
s1=stat(L+"shadow1")
e_graph("E01_shadow1",L+"shadow1",f"shadow1: SLAM 오차 (위치 평균 {s1['pos_mean_m']:.1f} m, 최대 {s1['pos_max_m']:.1f} m)"); e_path("E01_shadow1",L+"shadow1",L+"shadow1/mapper.npz","shadow1: 정답 경로와 SLAM 경로 (배경 = 매퍼 지도)")
e_graph("E02_match_off",L+"replay/nomatch","스캔 맞추기를 끄면 오차 0")
rows=[(n,stat(L+"replay/"+n)) for n in sorted(os.listdir(L+"replay")) if os.path.exists(L+f"replay/{n}/pose.csv") and len(open(L+f"replay/{n}/pose.csv").readlines())>5]
pre=[r for r in rows if not r[0].startswith(("nan","n_","nomatch"))]; post=[r for r in rows if r[0].startswith(("nan","n_"))]
for d,rr,t,f in(("E03_params",pre,"설정만 바꿔서는 낫지 않았다 (같은 기록 재생)","params_bar.png"),("E04_missed_beams",post,"안 맞은 빔을 NaN 으로 바꾼 뒤 (같은 기록 재생)","nan_params_bar.png")):
    rr=sorted(rr,key=lambda r:r[1]["pos_mean_m"]); fig,ax=plt.subplots(figsize=(16,9)); v=[r[1]["pos_mean_m"] for r in rr]; ax.barh([r[0] for r in rr],v,color=BL,height=.65); [ax.text(x+max(v)*.01,i,f"{x:.2f}",va="center",fontsize=13) for i,x in enumerate(v)]; ax.axvline(.15,color=GR,ls="--"); ax.set_xlabel("위치 오차 평균 [m]   (점선 = 기준 0.15)"); ax.grid(axis="y",visible=False); ax.set_title(t); save(d,f)
tab=lambda rr:"| 실험 | 위치 평균 [m] | 위치 최대 [m] | 방향 평균 [도] | 방향 최대 [도] |\n|---|---|---|---|---|\n"+"\n".join(f"| {n} | {s['pos_mean_m']} | {s['pos_max_m']} | {s['yaw_mean_deg']} | {s['yaw_max_deg']} |" for n,s in rr)
# E04 스캔 점: 로봇이 걷는 동안 8번
k=[np.abs(T-t).argmin() for t in np.arange(69.2,73,.45)]; fig,ax=plt.subplots(1,2,figsize=(16,9)); cm=plt.cm.Blues(np.linspace(.35,1,len(k)))
for j,(a,t) in enumerate(zip(ax,("바꾸기 전: 안 맞은 빔 = 12.5 m, 지운 빔 = 0","바꾼 뒤: 둘 다 NaN (점 없음)"))):
    for c,i in zip(cm,k):
        r=S[i].copy(); bad=(r<.32)|(r>12); r[bad&(j==1)]=np.nan; b=A+P[i,2]; x,y=P[i,0]+r*np.cos(b),P[i,1]+r*np.sin(b); a.scatter(x[~bad],y[~bad],s=2,color=c)
        if j==0: a.scatter(x[bad],y[bad],s=2,color=OR)
    a.set_aspect("equal"); a.set_title(t); a.set_xlim(-18,18); a.set_ylim(-6,24); a.set_xlabel("x [m]"); a.set_ylabel("y [m]")
ax[0].text(-17,22.3,"주황 = 로봇과 같이 움직이는 가짜 점",color=GR); save("E04_missed_beams","scan_points.png")
def steps(f):
    Q=np.array([[float(x) for x in re.findall(r"-?\d+\.\d+",l)] for l in open(f) if "정답" in l]); t,gx,gy,ga,sx,sy,sa=Q[:,:7].T
    def rel(x,y,a): a=np.radians(a); dx,dy=np.diff(x),np.diff(y); c,s=np.cos(a[:-1]),np.sin(a[:-1]); return np.stack((c*dx+s*dy,-s*dx+c*dy),1)
    return np.hypot(*(rel(sx,sy,sa)-rel(gx,gy,ga)).T)
m0,m1=steps(L+"kt/all.txt"),steps(L+"kt/nan/all.txt"); fig,ax=plt.subplots(figsize=(16,9)); bn=np.arange(0,.42,.02); ax.hist(m0,bn,color=OR,alpha=.85,label=f"12.5 m (중앙 {np.median(m0):.2f} m)",rwidth=.9); ax.hist(m1,bn,histtype="step",color=BL,lw=3,label=f"NaN (중앙 {np.median(m1):.2f} m)"); ax.legend(); ax.set_xlabel("스캔 한 번 맞출 때 생기는 위치 오차 [m]"); ax.set_ylabel("횟수"); ax.set_title("안 맞은 빔 값만 바꿨을 때"); save("E04_missed_beams","step_error.png")
# E05 점수 지도
from scipy.ndimage import distance_transform_edt as DT
K=[0]
for i in range(1,len(S)):
    if math.dist(P[i,:2],P[K[-1],:2])>.3 or abs(math.remainder(P[i,2]-P[K[-1],2],2*math.pi))>.3: K.append(i)
def pts(i): r=S[i]; ok=(r>.32)&(r<12); b=A[ok]+P[i,2]; return np.stack((r[ok]*np.cos(b),r[ok]*np.sin(b)),1)
u=np.arange(-.5,.501,.04); fig,ax=plt.subplots(1,2,figsize=(16,9)); e5={}
for a,t0,nm in((ax[0],300,"벽이 여러 방향에 보이는 곳 (t=300 s)"),(ax[1],119.6,"벽 하나만 보이는 북쪽 복도 (t=120 s)")):
    j=int(np.abs(T[K]-t0).argmin()); c=P[K[j],:2]; N=1200; g=np.ones((N,N),bool)
    for b in K[j-10:j]: p=((pts(b)+P[b,:2]-c)/.02+N/2).astype(int); p=p[((p>=0)&(p<N)).all(1)]; g[p[:,1],p[:,0]]=0
    G=np.exp(-.5*(DT(g)*.02/.1)**2); q=pts(K[j]); Z=np.zeros((len(u),)*2)
    for y,dy in enumerate(u):
        for x,dx in enumerate(u): pi=np.clip(((q+[dx,dy])/.02+N/2).astype(int),0,N-1); Z[y,x]=G[pi[:,1],pi[:,0]].mean()
    Z/=Z.max(); im=a.imshow(Z,origin="lower",extent=(-.52,.52,-.52,.52),cmap="Blues",vmin=0,vmax=1); a.plot(0,0,"+",ms=22,mew=3,color=OR); a.grid(False); a.set_title(nm); a.set_xlabel("x 로 민 거리 [m]"); a.set_ylabel("y 로 민 거리 [m]"); h=len(u)//2; e5[nm]=dict(score_x_minus_0_26=round(float(Z[h,h-6]),3),score_x_plus_0_24=round(float(Z[h,h+6]),3),score_y_minus_0_26=round(float(Z[h-6,h]),3),score_true=round(float(Z[h,h]),3))
fig.colorbar(im,ax=ax,shrink=.7,label="맞는 정도 (최고 = 1)"); fig.suptitle("스캔을 조금씩 밀어 보았을 때의 점수 (주황 + = 정답 자리)"); plt.savefig(M+"E05_flat_corridor/score_map.png",dpi=100); plt.close(); print(e5)
# E06
Z=np.load(L+"shadow1/bag.npz"); o=np.argsort(Z["rt"]); rt,raw=Z["rt"][o],Z["raw"][o]; h=np.roll(raw>0,-1600,1).reshape(-1,5,640).mean(2); em=h<.005; nm=["0~72","72~144","144~216","216~288","288~360"]
fig,ax=plt.subplots(figsize=(16,9)); v=em.mean(0)*100; ax.bar(nm,v,color=BL,width=.6); [ax.text(i,x+1,f"{x:.0f}%",ha="center") for i,x in enumerate(v)]; ax.set_xlabel("몸 기준 각도 [도] (0 = 앞, 왼쪽으로 +)"); ax.set_ylabel("조각이 통째로 빈 스캔 [%]"); ax.grid(axis="x",visible=False); ax.set_title(f"shadow1: 라이다 5조각별 빈 비율 (하나라도 빈 스캔 {100*(em.sum(1)>0).mean():.0f}%)"); save("E06_lidar_slices","slice_empty.png")
i=np.abs(rt-121).argmin(); fig,ax=plt.subplots(figsize=(10,10),subplot_kw={"projection":"polar"}); r=raw[i]; ok=(r>0)&(r<12); ax.scatter(A[ok],r[ok],s=4,color=BL); ax.set_theta_zero_location("N"); ax.set_ylim(0,12)
for b in range(5):
    ax.axvline(math.radians(72*b),color=GR,lw=1)
    if em[i,b]: ax.bar(math.radians(72*b+36),12,width=math.radians(72),color=OR,alpha=.25)
ax.set_title("원본 라이다 한 바퀴 (shadow1, t=121 s, 위 = 로봇 앞)\n주황 = 점이 하나도 없는 조각"); save("E06_lidar_slices","polar_scan.png")
bf,af=[0,33,1,1,7],[2,3,2,5,1]; x=np.arange(5); fig,ax=plt.subplots(figsize=(16,9)); ax.bar(x-.2,bf,.38,color=OR,label="robot2 광선을 한 프레임에 몰아 쏨"); ax.bar(x+.2,af,.38,color=BL,label="5프레임에 나눠 쏨"); [ax.text(i+d,y+.5,f"{y}%",ha="center") for d,z in((-.2,bf),(.2,af)) for i,y in enumerate(z)]; ax.set_xticks(x,nm); ax.legend(); ax.set_xlabel("몸 기준 각도 [도]"); ax.set_ylabel("빈 비율 [%]"); ax.grid(axis="x",visible=False); ax.set_title("제자리에서 돌며 잰 빈 비율 (시뮬레이터만, 각 23초)"); save("E06_lidar_slices","spread_before_after.png")
# 지도 비교
ga,ex=grid(L+"replay/nomatch/slam.npz"); gb,_=grid(L+"shadow1/mapper.npz"); fig,ax=plt.subplots(1,2,figsize=(18,7)); show(ax[0],gb,ex); ax[0].set_title("매퍼 지도 (라이다 + 깊이 카메라)"); show(ax[1],ga,ex); ax[1].set_title("SLAM 지도 (스캔 맞추기 끔, 라이다만)"); save("E00_map_compare","maps.png")
W=lambda g:g>=50; wa,wb=W(ga),W(gb); d1,d2=DT(~wa)*.05,DT(~wb)*.05; iou=(wa&wb).sum()/(wa|wb).sum(); near=((d2<=.1)&wa).sum()/wa.sum(); mp={"wall_iou":round(float(iou),3),"slam_wall_near_mapper_wall_10cm":round(float(near),3),"mapper_wall_near_slam_wall_10cm":round(float(((d1<=.1)&wb).sum()/wb.sum()),3)}; print(mp)
im=np.ones(ga.shape+(3,)); im[(ga<0)&(gb<0)]=.86; c=lambda h:[int(h[i:i+2],16)/255 for i in(1,3,5)]; im[wb&(d1>.1)]=c(BL); im[wa&(d2>.1)]=c(OR); im[(wa&(d2<=.1))|(wb&(d1<=.1))]=.12; fig,ax=plt.subplots(figsize=(16,9)); ax.imshow(im,origin="lower",extent=ex,interpolation="nearest"); ax.grid(False); ax.set_xlabel("x [m]"); ax.set_ylabel("y [m]"); [ax.scatter([],[],marker="s",s=90,color=q,label=l) for q,l in(("#1f1f1f","둘 다 벽 (10 cm 안)"),(BL,"매퍼에만"),(OR,"SLAM 에만"))]; ax.legend(loc="lower left"); ax.set_title("벽 차이"); save("E00_map_compare","diff.png")
json.dump(dict(s1=s1,nomatch=stat(L+"replay/nomatch"),pre=dict(pre),post=dict(post),e4=dict(before=round(float(np.median(m0)),3),after=round(float(np.median(m1)),3),over=int((m1>.1).sum()),n=len(m1)),e5=e5,e6=dict(empty=em.mean(0).round(3).tolist(),any=round(float((em.sum(1)>0).mean()),3)),map=mp),open(L+"retro.json","w"),ensure_ascii=False,indent=1); open(L+"tab_pre.md","w").write(tab(pre)); open(L+"tab_post.md","w").write(tab(post)); print(len(pre),len(post),np.median(m0),np.median(m1),(m1>.1).sum(),v)
