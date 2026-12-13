# reach.py <npz...> : 범위 밖을 막으면 갈 수 있는 넓이가 얼마나 달라지나 (출발 3.4,1.25)
import sys,numpy as np,cv2
for f in sys.argv[1:]:
    z=np.load(f); g,ox,oy,r=z['g'],float(z['ox']),float(z['oy']),float(z['res'])
    h,w=g.shape; X=ox+(np.arange(w)+.5)*r; Y=oy+(np.arange(h)+.5)*r; XX,YY=np.meshgrid(X,Y)
    occ=(g>=90).astype(np.uint8); n,L,S,_=cv2.connectedComponentsWithStats(occ,connectivity=8); occ[(S[:,4]<5)[L]&(occ>0)]=0
    bl=cv2.distanceTransform(1-occ,cv2.DIST_L2,5)*r<0.28; free=(g>=0)&(g<90)&~bl
    ins=(XX>-11.5)&(XX<9)&(YY>-2.2)&(YY<9.5); o=[]
    for m in (None,0.4,0.0):
        ok=free.copy()
        if m is not None: ok&=(XX>-11.5-m)&(XX<9+m)&(YY>-2.2-m)&(YY<9.5+m)
        _,L=cv2.connectedComponents(ok.astype(np.uint8),connectivity=4); i,j=int((1.25-oy)/r),int((3.4-ox)/r); s=L[i-8:i+9,j-8:j+9]; s=s[s>0]; k=np.bincount(s).argmax() if len(s) else -1
        o.append(((L==k)&ins).sum()*r*r)
    print(f,'안쪽에서 갈 수 있는 넓이 m2: 막지 않음 %.0f, 0.4 m 여유 %.0f, 딱 맞게 %.0f'%tuple(o),'| 안쪽 빈칸 전체 %.0f'%((free&ins).sum()*r*r))
