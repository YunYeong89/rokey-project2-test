from rec_lib import *
import re
from scipy.ndimage import distance_transform_edt as DT, label
os.makedirs(M+"E07_slam_lidar",exist_ok=True); D="E07_slam_lidar"; out={}
def rtf(r): x=np.array([float(b) for a,b in re.findall(r"\[SIM\] t=(\d+) RTF=([\d.]+)",open(L+r+"/sim.log").read()) if float(a)>15]); return round(float(x.mean()),2),round(float(x.min()),2)
def empties(r):
    import rosbag2_py; from rclpy.serialization import deserialize_message as de; from sensor_msgs.msg import LaserScan
    b=rosbag2_py.SequentialReader(); b.open(rosbag2_py.StorageOptions(uri=L+r+"/bag",storage_id="mcap"),rosbag2_py.ConverterOptions("","")); b.set_filter(rosbag2_py.StorageFilter(topics=["/robot1/scan","/robot1/scan_slam"])); e={"/robot1/scan":[],"/robot1/scan_slam":[]}
    while b.has_next(): k,d,_=b.read_next(); x=np.array(de(d,LaserScan).ranges); x=np.isfinite(x)&(x>0); e[k].append(np.roll(x,-(len(x)//2)).reshape(5,-1).mean(1)<.005)
    return {k.split("/")[-1]:np.array(v).mean(0).round(3).tolist() for k,v in e.items() if v}
def maps(r):
    a,x=grid(L+r+"/slam.npz"); b,_=grid(L+r+"/mapper.npz"); wa,wb=a>=50,b>=50; d1,d2=DT(~wa)*.05,DT(~wb)*.05; far=wa&(d2>.2); lb,n=label(far,np.ones((3,3))); sz=np.bincount(lb.ravel())[1:] if n else np.array([0]); return a,b,x,d1,d2,dict(wall_iou=round(float((wa&wb).sum()/(wa|wb).sum()),3),slam_wall_near_mapper_10cm=round(float((wa&(d2<=.1)).sum()/wa.sum()),3),slam_only_wall_over_20cm_cells=int(far.sum()),slam_only_biggest_blob_cells=int(sz.max()))
for r in("shadow2","on1","shadow3"):
    a,b,x,d1,d2,mm=maps(r); out[r]={**stat(L+r),"rtf_mean":rtf(r)[0],"rtf_min":rtf(r)[1],**mm,"slice_empty":empties(r),"slam_cpu_pct":round(float(np.nanmean(pose(L+r)["cpu"])),1)}
out["off1"]={"rtf_mean":rtf("off1")[0],"rtf_min":rtf("off1")[1],"slice_empty":empties("off1")}; out["shadow1"]={**stat(L+"shadow1"),"rtf_mean":rtf("shadow1")[0],"rtf_min":rtf("shadow1")[1]}
r="shadow2"; a,b,x,d1,d2,_=maps(r); e_graph(D,L+r,"shadow2: 고친 뒤 SLAM 오차"); e_path(D,L+r,L+r+"/slam.npz","shadow2: 정답 경로와 SLAM 경로 (배경 = SLAM 지도)")
f,ax=plt.subplots(1,2,figsize=(18,7)); show(ax[0],b,x); ax[0].set_title("매퍼 지도 (라이다 + 깊이)"); show(ax[1],a,x); ax[1].set_title("SLAM 지도"); save(D,"maps.png")
im=np.ones(a.shape+(3,)); im[(a<0)&(b<0)]=.86; c=lambda h:[int(h[i:i+2],16)/255 for i in(1,3,5)]; wa,wb=a>=50,b>=50; im[wb&(d1>.1)]=c(BL); im[wa&(d2>.1)]=c(OR); im[(wa&(d2<=.1))|(wb&(d1<=.1))]=.12; f,ax=plt.subplots(figsize=(16,9)); ax.imshow(im,origin="lower",extent=x,interpolation="nearest"); ax.grid(False); [ax.scatter([],[],marker="s",s=90,color=q,label=l) for q,l in(("#1f1f1f","둘 다 벽 (10 cm 안)"),(BL,"매퍼에만"),(OR,"SLAM 에만"))]; ax.legend(loc="lower left"); ax.set_xlabel("x [m]"); ax.set_ylabel("y [m]"); ax.set_title("shadow2: 벽 차이"); save(D,"diff.png")
p1,p2=pose(L+"shadow1"),pose(L+"shadow2"); f,ax=plt.subplots(figsize=(16,9)); ax.semilogy(p1["t"],err(p1)[2].clip(1e-3),color=OR,lw=2,label="고치기 전 (shadow1)"); ax.semilogy(p2["t"],err(p2)[2].clip(1e-3),color=BL,lw=2,label="고친 뒤 (shadow2)"); ax.axhline(.15,color=GR,ls="--",label="기준 0.15 m"); ax.legend(); ax.set_xlabel("시뮬레이션 시각 [s]"); ax.set_ylabel("위치 오차 [m] (로그 눈금)"); ax.set_title("SLAM 위치 오차: 고치기 전과 후"); save(D,"before_after.png")
json.dump(out,open(M+D+"/metrics.json","w"),ensure_ascii=False,indent=1); print(json.dumps(out,ensure_ascii=False,indent=0))
