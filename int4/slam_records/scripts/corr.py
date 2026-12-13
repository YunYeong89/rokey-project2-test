import numpy as np,math,sys
from scipy.ndimage import gaussian_filter
Z=np.load("shadow1/bag.npz"); i=np.argsort(Z["st"]); S,T=Z["slam"][i],Z["st"][i]; o=Z["o1"]; o=o[np.argsort(o[:,0])]; t=o[:,0]; yaw=np.unwrap(2*np.arctan2(o[:,6],o[:,7])); P=np.stack([np.interp(T,t,v) for v in(o[:,1],o[:,2],yaw)],1); A=-math.pi+np.arange(3200)*2*math.pi/3200
K=[0]
for k in range(1,len(S)):
    if math.dist(P[k,:2],P[K[-1],:2])>.3 or abs(P[k,2]-P[K[-1],2])>.3: K.append(k)
def pts(k): r=S[k]; ok=(r>.32)&(r<12); b=A[ok]+P[k,2]; return np.stack((r[ok]*np.cos(b),r[ok]*np.sin(b)),1)
for sm in(.1,.03):
    off=[];rel=[];cnt=[]
    for j in range(10,len(K),3):
        q=pts(K[j])[::3]; cnt.append(len(q)*3); c=P[K[j],:2]; res=.02; N=1400; g=np.zeros((N,N),np.float32)
        for b in K[j-10:j]:
            p=((pts(b)+P[b,:2]-c)/res+N/2).astype(int); p=p[((p>=0)&(p<N)).all(1)]; g[p[:,1],p[:,0]]=1
        g=gaussian_filter(g,sm/res/1.0); g=np.minimum(g/ (g.max()*.3+1e-9),1); u=np.arange(-25,26); M=np.zeros((51,51)); pi=(q/res+N/2).astype(int); pi=pi[((pi>60)&(pi<N-60)).all(1)]
        if len(pi)<30: continue
        for a,dy in enumerate(u):
            for b,dx in enumerate(u): M[a,b]=g[pi[:,1]+dy,pi[:,0]+dx].mean()
        a,b=np.unravel_index(M.argmax(),M.shape); off.append((u[b]*res,u[a]*res)); rel.append(M[25,25]/M.max())
    off=np.array(off); d=np.hypot(*off.T); print(f"번짐 {sm}: 최고점까지 거리 중앙 {np.median(d):.3f} 평균 {d.mean():.3f} 90% {np.quantile(d,.9):.3f} | 정답 자리 점수/최고 점수 중앙 {np.median(rel):.3f} 최소 {min(rel):.3f}")
print("키 스캔",len(K),"점 수 10%/중앙",np.quantile(cnt,[.1,.5]))
