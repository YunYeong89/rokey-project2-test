from t2 import *
from multiprocessing import Pool
import random
O=occ_tag("c125"); RM={"31":[(19,16.5,1.57),(21.2,26.3,17.6,21.3),(19,23.5)],"31s":[(19,23,-1.57),(21.2,26.3,17.6,21.3),(19,16)],"40":[(19,23.5,1.57),(12.5,16.8,25.2,28.7),(19,21)],"49":[(-4.5,10.6,3.14),(-13,-3.4,12.9,15.6),(-12,10.6)],"49e":[(-12,10.6,0),(-13,-3.4,12.9,15.6),(-3,10.6)],"46":[(-40.3,13,-1.57),(-46,-42.6,7,10.6),(-39.5,13)],"26":[(18.5,3,-1.57),(21.3,25,-2.8,2.8),(18.5,3)]}
SS={i:Sim(O,i) for i in(.35,.4,.45)}
def job(a):
    n,seed=a; random.seed(seed); p,(x0,x1,y0,y1),out=RM[n]; best=[]
    for _ in range(160):
        i=random.choice((.35,.4,.45)); s=SS[i]; P=[]
        for _ in range(random.choice((1,2,2,3))):
            while 1:
                x,y=round(random.uniform(x0,x1),1),round(random.uniform(y0,y1),1); r,c=rc(x,y)
                if s.d[r,c]>=.45 and not unk[r,c]: break
            P.append((x,y))
        pose=p; m=9; T=0
        for g in P+[out]:
            q=s.drive(pose,g,60); pose=q["tr"][-1]; m=min(m,q["minc"]); T+=q["t"]
            if not q["ok"] or m<.05: m=-1; break
        best.append((round(m,2),i,P,round(T)))
    return n,sorted(best,key=lambda t:-t[0])[:3]
if __name__=="__main__":
    res={}
    with Pool(22) as po:
        for n,b in po.imap_unordered(job,[(n,k) for n in RM for k in range(22)]): res.setdefault(n,[]).extend(b)
    for n in RM: print(n,*sorted(res[n],key=lambda t:-t[0])[:5],sep="\n   ")
