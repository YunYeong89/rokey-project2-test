import sys; sys.argv=["x","none"]; exec(open("/home/rokey/ares_logs/int4slam/bin/figs.py").read())
f,ax=plt.subplots(2,1,figsize=(14,16))
for q,r,t in ((ax[0],"S9_dwa_2","지금 방식 DWA (S9_dwa_2): 탐색 216초, 95 m, 다시 지나간 비율 25%"),(ax[1],"S9_nav2_4","Nav2 (S9_nav2_4): 탐색 384초, 155 m, 다시 지나간 비율 56%")):
    g,x=grid(L+r+"/mapper.npz"); im=np.full(g.shape+(3,),.7); im[g==0]=1; im[(g>0)&(g<90)]=(.93,.72,.35); im[g>=90]=.1; q.imshow(im,origin="lower",extent=x,interpolation="nearest"); q.grid(False); T=trace(L+r); q.plot(T[:,1],T[:,2],color=BL,lw=1.5); q.set_title(t); q.set_xlim(-13,11); q.set_ylim(-4,12); q.set_ylabel("y [m]")
q.set_xlabel("x [m]   (파랑 = 정찰로봇이 지나간 길)"); out("S9_paths.png")
f,ax=plt.subplots(1,3,figsize=(17,5)); N=["DWA 1","DWA 2","Nav2 4","Nav2 5"]; c=[BL,BL,OR,OR]
for a,v,t in zip(ax,([152,216,384,263],[87,95,155,91],[28,25,56,30]),("탐색 시간 [s]","이동 거리 [m]","다시 지나간 비율 [%]")): b=a.bar(N,v,color=c); a.bar_label(b); a.set_title(t)
out("S9_compare.png")
