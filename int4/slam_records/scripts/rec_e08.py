from rec_lib import *
import re
from scipy.ndimage import distance_transform_edt as DT
D="E08_rtabmap"; S,R=L+"e08_slam",L+"e08_rtab"; t=open(R+"/node.log").read(); pt=np.array([float(x) for x in re.findall(r"RTAB-Map=([\d.]+)s",t)]); mu=np.array([float(x) for x in re.findall(r"Maps update=([\d.]+)s",t)]); dl=np.array([float(x) for x in re.findall(r"delay=([\d.]+)s",t)])
a,x=grid(S+"/slam.npz"); b,_=grid(R+"/slam.npz"); m,_=grid(L+"shadow3/mapper.npz"); v,c=np.unique(m,return_counts=True); print("매퍼 값",dict(zip(v.tolist(),c.tolist()))); v,c=np.unique(b,return_counts=True); print("rtab 값",dict(zip(v.tolist(),c.tolist())))
low=(m>=50)&(m<90); wall=m>=90; W={"slam":a>=50,"rtab":b>=50}; out={}
for k,d in(("slam",S),("rtab",R)):
    w=W[k]; dw=DT(~w)*.05; mm=m>=50; dm=DT(~mm)*.05; p=pose(d); G=list(csv.reader(open(d+"/graph.csv")))[-1]
    out[k]={**stat(d),"cpu_pct_mean":round(float(np.nanmean(p["cpu"])),1),"cpu_pct_max":round(float(np.nanmax(p["cpu"])),1),"mapper_low_cells_covered_10cm":round(float((low&(dw<=.1)).sum()/max(low.sum(),1)),3),"mapper_wall_cells_covered_10cm":round(float((wall&(dw<=.1)).sum()/max(wall.sum(),1)),3),"own_cells_near_mapper_10cm":round(float((w&(dm<=.1)).sum()/w.sum()),3),"occupied_cells":int(w.sum()),"known_free_m2":round(float(((( a if k=="slam" else b)>=0)&~w).sum()*.0025),1)}
ps=pose(S); out["slam"]["lag_s_median"]=round(float(np.nanmedian(ps["lag"])),3); out["slam"]["lag_s_max"]=round(float(np.nanmax(ps["lag"])),3)
out["rtab"].update(proc_s_mean=round(float(pt.mean()),4),proc_s_max=round(float(pt.max()),4),map_update_s_mean=round(float(mu.mean()),4),map_update_s_max=round(float(mu.max()),4),delay_s_median=round(float(np.median(dl)),3),delay_s_max=round(float(dl.max()),3),frames=len(pt)); json.dump(out,open(M+D+"/metrics.json","w"),indent=1); print(json.dumps(out,indent=0))
p,q=pose(S),pose(R); f,ax=plt.subplots(2,1,figsize=(16,9),sharex=True)
for z,cl,n in((p,BL,"slam_toolbox"),(q,OR,"RTAB-Map")): X,Y,e,y=err(z); ax[0].plot(z["t"],e,color=cl,lw=2,label=n); ax[1].plot(z["t"],y,color=cl,lw=2)
ax[0].axhline(.15,color=GR,ls="--",label="기준 0.15 m"); ax[0].legend(); ax[0].set_ylabel("위치 오차 [m]"); ax[1].set_ylabel("방향 오차 [도]"); ax[1].set_xlabel("시뮬레이션 시각 [s]"); ax[0].set_title("같은 기록 (shadow3) 으로 잰 오차"); save(D,"error_compare.png")
f,ax=plt.subplots(1,3,figsize=(26,7))
for z,g,n in zip(ax,(a,b,m),("slam_toolbox (라이다)","RTAB-Map (카메라 RGB-D)","참고: test1 매퍼 (라이다 + 깊이)")): show(z,g,x); z.set_title(n); z.plot(p["gx"],p["gy"],color=BL,lw=1.5)
save(D,"maps.png")
f,ax=plt.subplots(1,3,figsize=(24,8))
for z,g,n in zip(ax,(a,b,m),("slam_toolbox","RTAB-Map","test1 매퍼")): show(z,g,x); z.set_xlim(-12.5,-2); z.set_ylim(-3,6); z.set_title(n+": 잔해가 많은 방")
save(D,"debris_zoom.png")
