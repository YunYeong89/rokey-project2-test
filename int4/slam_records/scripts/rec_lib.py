import csv,json,math,os,numpy as np,matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
plt.rcParams.update({"font.family":"Noto Sans CJK JP","font.size":15,"axes.unicode_minus":False,"figure.facecolor":"white","axes.spines.top":False,"axes.spines.right":False,"axes.grid":True,"grid.color":"#e6e6e3","axes.axisbelow":True})
BL,OR,GR="#2a78d6","#eb6834","#52514e"; L=os.path.expanduser("~/ares_logs/int4slam/"); M=os.path.expanduser("~/ares_media/int4slam/")
def pose(d):
    R=list(csv.DictReader(open(d+"/pose.csv"))); return {k:np.array([float(r[k]) for r in R]) for k in "t gx gy gyaw sx sy syaw lag cpu".split()}
def err(p):
    b=p["gyaw"][0]-p["syaw"][0]; c,s=math.cos(b),math.sin(b); x,y=p["sx"]-p["sx"][0],p["sy"]-p["sy"][0]; X=p["gx"][0]+c*x-s*y; Y=p["gy"][0]+s*x+c*y; a=p["syaw"]+b-p["gyaw"]; return X,Y,np.hypot(X-p["gx"],Y-p["gy"]),np.abs(np.degrees(np.arctan2(np.sin(a),np.cos(a))))
def stat(d): X,Y,e,a=err(pose(d)); return dict(pos_mean_m=round(float(e.mean()),3),pos_max_m=round(float(e.max()),3),yaw_mean_deg=round(float(a.mean()),2),yaw_max_deg=round(float(a.max()),2))
def grid(f,X0=-20,X1=15,Y0=-8,Y1=13):
    z=np.load(f); g=z["g"]; ox,oy,r=float(z["ox"]),float(z["oy"]),float(z["res"]); o=np.full((int((Y1-Y0)/.05),int((X1-X0)/.05)),-1,int); yy,xx=np.mgrid[:g.shape[0],:g.shape[1]]; c=np.floor((ox+(xx+.5)*r-X0)/.05).astype(int); w=np.floor((oy+(yy+.5)*r-Y0)/.05).astype(int); k=(c>=0)&(c<o.shape[1])&(w>=0)&(w<o.shape[0]); o[w[k],c[k]]=g[k]; return o,(X0,X1,Y0,Y1)
def show(ax,g,e):
    im=np.full(g.shape+(3,),.86); im[(g>=0)&(g<50)]=1; im[g>=50]=.12; ax.imshow(im,origin="lower",extent=e,interpolation="nearest"); ax.grid(False); ax.set_xlabel("x [m]"); ax.set_ylabel("y [m]")
def save(d,f): plt.tight_layout(); plt.savefig(M+d+"/"+f,dpi=100); plt.close()
def mk(d,md,met): os.makedirs(M+d,exist_ok=True); open(M+d+"/README.md","w").write(md.strip()+"\n"); json.dump(met,open(M+d+"/metrics.json","w"),ensure_ascii=False,indent=1)
def e_graph(d,src,title):
    p=pose(src); X,Y,e,a=err(p); f,ax=plt.subplots(2,1,figsize=(16,9),sharex=True); ax[0].plot(p["t"],e,color=BL,lw=2); ax[0].set_ylabel("위치 오차 [m]"); ax[0].axhline(.15,color=GR,ls="--",lw=1.5); ax[0].text(p["t"][-1],.15,"기준 0.15",va="bottom",ha="right",color=GR); ax[1].plot(p["t"],a,color=BL,lw=2); ax[1].set_ylabel("방향 오차 [도]"); ax[1].set_xlabel("시뮬레이션 시각 [s]"); ax[0].set_title(title); save(d,"error_time.png")
def e_path(d,src,mapf,title):
    p=pose(src); X,Y,e,a=err(p); g,x=grid(mapf); f,ax=plt.subplots(figsize=(16,9)); show(ax,g,x); ax.plot(p["gx"],p["gy"],color=BL,lw=3,label="정답 경로"); ax.plot(X,Y,color=OR,lw=2,label="SLAM 이 본 경로"); ax.legend(loc="lower left"); ax.set_title(title); save(d,"path_overlay.png")
