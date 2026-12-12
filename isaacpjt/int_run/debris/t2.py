from sim import *
import itertools
def occ_tag(t): 
    q=np.load(f"{B}/raw_{t}.npz"); o=base_occ.copy(); c=q["cells"]; o[c[:,0],c[:,1]]=True; return o
if __name__=="__main__":
    for t in("low","c080","c125"):
        o=occ_tag(t); d=clear(o); v,_=widest(d,rc(6.5,6.5),[rc(*p) for p in((17,5),(19,27),(18.5,1),(0,10.6),(-12,10.6),(-27,11),(-40.3,12),(-40.3,29),(-22,4),(-10,3.4),(-1,.5))])
        print(t,"기지2/동북/남동/위E/위W/서홀/서복도S/N/아래W/M/로비 병목여유",[round(x,2) for x in v])
    S={i:Sim(occ_tag("c125"),i) for i in(.35,.4,.45,.5)}
    # 방: (이름, 시작 자세, 안쪽 탐색 범위, 나와서 갈 곳)
    RM=[("31",(19,16.5,1.57),(21.8,26.2,17.8,21.2),(19,23.5)),("40",(19,23.5,1.57),(13,16.6,25.2,28.6),(19,21)),("40b",(19,23.5,1.57),(13,16.6,25.2,28.6),(18.8,30)),("49",(-4.5,10.6,3.14),(-12.6,-3.6,13.2,15.3),(-12,10.6)),("46",(-40.3,13,-1.57),(-45.5,-42.8,7.2,10.4),(-39.5,12)),("25",(-40.3,27,1.57),(-45.5,-42.8,29.4,32.5),(-40.3,26)),("26",(18.5,1.5,-1.57),(21.5,25,-2.8,2.8),(18.5,3))]
    for n,p,(a,b,c,e),out in RM:
        for i,s in S.items():
            R_=[]
            for x,y in itertools.product(np.arange(a,b,.3),np.arange(c,e,.3)):
                r,k=rc(x,y)
                if s.d[r,k]<.45 or unk[r,k]: continue
                q=s.drive(p,(x,y),60)
                if not q["ok"]: continue
                z=s.drive(q["tr"][-1],out,60)
                R_.append((min(q["minc"],z["minc"]) if z["ok"] else -1,q["minc"],z["minc"],round(float(x),1),round(float(y),1),round(q["t"]+z["t"])))
            R_.sort(reverse=True); print(n,"infl",i,len(R_),[tuple(round(float(v),2) for v in t) for t in R_[:3]])
