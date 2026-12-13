import sys,csv,numpy as np,cv2
from pathlib import Path
d=Path(sys.argv[1]); z=np.load(d/'mapper.npz'); g,ox,oy,r=z['g'],float(z['ox']),float(z['oy']),float(z['res']); h,w=g.shape
R=[q for q in csv.DictReader(open(d/'trace.csv')) if q['robot']=='robot1']; T=np.array([(float(q['x']),float(q['y'])) for q in R])
occ=(g>=90).astype(np.uint8); n,L,S,_=cv2.connectedComponentsWithStats(occ,connectivity=8); occ[(S[:,4]<5)[L]&(occ>0)]=0
bl=cv2.distanceTransform(1-occ,cv2.DIST_L2,5)*r<0.28; free=((g>=0)&(g<90)&~bl).astype(np.uint8)
n,L,S,C=cv2.connectedComponentsWithStats(free,connectivity=4); rx,ry=T[-1]; i,j=int((ry-oy)/r),int((rx-ox)/r); s=L[i-6:i+7,j-6:j+7]; print('로봇',rx.round(2),ry.round(2),'속한 덩어리',{int(k):round(float(S[k,4]*r*r),1) for k in np.unique(s) if k})
for k in S[1:,4].argsort()[::-1][:6]+1: print('덩어리',k,round(S[k,4]*r*r,1),'m2 중심',(ox+C[k]*r).round(1)[0],(oy+C[k]*r).round(1)[1])
im=np.full((h,w,3),90,np.uint8); im[g==0]=230; im[(g>0)&(g<90)]=(120,200,240); im[bl&(g!=-1)]=(190,190,255); im[occ>0]=(0,0,0)
px=((T-[ox,oy])/r*4).astype(int)
im=cv2.resize(im,None,fx=4,fy=4,interpolation=0); cv2.polylines(im,[px[::5]],False,(255,120,0),2); cv2.circle(im,tuple(map(int,px[-1])),10,(0,0,255),-1)
a,b,c,e=-22,10,-4,12; X0,X1,Y0,Y1=[int(max(0,q)) for q in ((a-ox)/r*4,(b-ox)/r*4,(c-oy)/r*4,(e-oy)/r*4)]
bx=[int((q-ox)/r*4) for q in (-11.5,9.0)]; by=[int((q-oy)/r*4) for q in (-2.2,9.5)]; cv2.rectangle(im,(bx[0],by[0]),(bx[1],by[1]),(0,160,0),2)
cv2.imwrite(sys.argv[2],im[Y0:Y1,X0:X1][::-1])
