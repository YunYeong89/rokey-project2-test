# paths.py <출력 png> "<제목>=<run>" … : 기준 지도 위에 정찰로봇이 지나간 길을 시간 색으로
import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt, csv, sys, numpy as np
from matplotlib import font_manager as F; from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'tools')); import metrics as M
n=[f.name for f in F.fontManager.ttflist if 'Nanum' in f.name or 'CJK' in f.name]; plt.rcParams['font.family']=n[0]; plt.rcParams['axes.unicode_minus']=False
z=np.load(Path(M.__file__).parent/'ref_area.npz'); W=z['wall']; e=[float(z['ox']),float(z['ox'])+W.shape[1]*.05,float(z['oy']),float(z['oy'])+W.shape[0]*.05]; R=[a.rsplit('=',1) for a in sys.argv[2:]]
fig,ax=plt.subplots((len(R)+1)//2,2,figsize=(14,4.5*((len(R)+1)//2)),squeeze=False)
for a,(t,r) in zip(ax.flat,R):
    p=Path(r); T=np.array([[float(q[k]) for k in("wall","t","x","y","yaw")] for q in csv.DictReader(open(p/'trace.csv')) if q["robot"]=="robot1"]); t0,t1=M.mission(p,T)[:2]; T=T[(T[:,1]>=t0)&(T[:,1]<=t1)]
    a.imshow(np.where(W,0.35,1.0),cmap='gray',vmin=0,vmax=1,origin='lower',extent=e); s=a.scatter(T[:,2],T[:,3],c=T[:,1]-t0,s=3,cmap='viridis'); a.plot(*T[0,2:4],'o',color='#d9822b',ms=9); plt.colorbar(s,ax=a,label='초',shrink=.7); a.set(xlim=(-12.5,10),ylim=(-3.3,10.8)); a.set_title(t,fontsize=12); a.set_aspect('equal')
plt.tight_layout(); plt.savefig(sys.argv[1],dpi=85)
