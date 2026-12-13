# cover_fig.py curve <png> "<제목>|<metrics json>|<run 이름 정규식>" …   : 탐색 비율 시간 곡선 (실선 카메라, 점선 지도)
# cover_fig.py seen  <png> "<제목>|<사람>|<run>" …                       : 끝났을 때 카메라로 본 곳 (초록) / 못 본 곳 (빨강)
import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt, json, re, sys, numpy as np
from matplotlib import font_manager as F; from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'tools')); import metrics as M
n=[f.name for f in F.fontManager.ttflist if 'Nanum' in f.name or 'CJK' in f.name]; plt.rcParams['font.family']=n[0]; plt.rcParams['axes.unicode_minus']=False; C=('#3b6fb6','#d9822b','#5a9e6f','#8a8f98'); k,o,A=sys.argv[1],sys.argv[2],[a.split('|',2) for a in sys.argv[3:]]
if k=='curve':
    fig,ax=plt.subplots(1,2,figsize=(12,4),sharey=True)
    for (t,f,r),c in zip(A,C):
        for a,key in zip(ax,('curve_map','curve_cam')):
            G=np.arange(0,400,2); Y=[]
            for q in json.load(open(f)):
                if re.fullmatch(r,q['run']) and q[key]: v=np.array(q[key],float); Y.append(np.interp(G,v[:,0],v[:,1]*100)); a.plot(G,Y[-1],color=c,lw=.6,alpha=.4)
            if Y: a.plot(G,np.mean(Y,0),color=c,lw=2.2,label=f'{t} ({len(Y)}번 평균)')
    for a,t in zip(ax,('지도 탐색 비율','카메라 탐색 비율')): a.set_title(t); a.set_xlabel('임무 시작 뒤 [초]'); a.axhline(90,color='#999',lw=.7,ls=':'); a.set_ylim(0,102); a.spines[['top','right']].set_visible(False); a.legend(frameon=False,loc='lower right',fontsize=9)
    ax[0].set_ylabel('기준 면적 132.7 m2 가운데 [%]')
else:
    R=M.Ref() if hasattr(M,'Ref') else None; h=(len(A)+1)//2; fig,ax=plt.subplots(h,2,figsize=(13,4*h),squeeze=False); z=np.load(Path(M.__file__).parent/'ref_area.npz'); W,S=z['wall'],z['area']; e=[float(z['ox']),float(z['ox'])+W.shape[1]*.05,float(z['oy']),float(z['oy'])+W.shape[0]*.05]
    for a,(t,p,r) in zip(ax.flat,A):
        q=M.analyse(r,p,0); s=q['seen']; I=np.ones((*W.shape,3)); I[S&s]=(.72,.87,.75); I[S&~s]=(.85,.25,.2); I[W]=.35; a.imshow(I,origin='lower',extent=e); a.set(xlim=(-12.5,10),ylim=(-3.3,10.8)); a.set_title(f"{t}: 본 곳 {100*q['cam_cov']:.1f}%",fontsize=11); a.set_aspect('equal')
        for x in p.split(';'): x=x.split(','); a.plot(float(x[0]),float(x[1]),'*',color='#d9822b',ms=11,mec='k',mew=.4)
    for a in ax.flat[len(A):]: a.axis('off')
plt.tight_layout(); plt.savefig(o,dpi=85)
