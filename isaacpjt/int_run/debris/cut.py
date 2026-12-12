"""넓은 통로를 만들려면 어떤 큰 잔해를 빼야 하는지: 벽 · 가구 여유가 want 이상인 곳만 지나되 잔해 칸에 비용을 줘서 가장 적게 건드리는 길을 찾고, 길에서 want 안에 든 잔해를 모은다."""
from common import *
low0={i for i in range(len(I)) if I[i]["group"] in("Rubble","Embers") or low(i,.10)}
def need(A,B,want,rem):
    db=clear(base_occ); dd=edt(~(occ_with(rem)&~base_occ))*R
    h=[(0.,A)]; g={A:0.}; par={}; 
    while h:
        c,p=heapq.heappop(h)
        if p==B: break
        if c>g[p]+1e-9: continue
        for dr,dc in((2,0),(-2,0),(0,2),(0,-2),(2,2),(2,-2),(-2,2),(-2,-2)):
            q=(p[0]+dr,p[1]+dc)
            if not(0<=q[0]<880 and 0<=q[1]<1540) or db[q]<.35: continue
            s=.05*math.hypot(dr,dc)*(1+6*max(0,want-db[q])/want+10*max(0,want-dd[q])/want)
            if c+s<g.get(q,1e9): g[q]=c+s; par[q]=p; heapq.heappush(h,(c+s,q))
    else: return None
    P=[B]
    while P[-1]!=A: P.append(par[P[-1]])
    P=P[::-1]; hit=set()
    ds=np.ones((880,1540),bool); ds[tuple(np.array(P).T)]=False; ds=edt(ds)*R
    for r,c,i in cells:
        if i not in rem and ds[r,c]<min(want,max(.5,db[r,c]+0)) : hit.add(int(i))
    return P,hit,min(db[p] for p in P)
if __name__=="__main__":
    ev=lambda x,y:(lambda r,c:(r//2*2,c//2*2))(*rc(x,y))
    legs=[((6.5,6.5),(19,8)),((19,8),(19,27)),((19,8),(18.5,1)),((6.5,6.5),(0,10.6)),((0,10.6),(-12,10.6)),((-12,10.6),(-27,11)),((-27,11),(-40.3,11.5)),((-40.3,11.5),(-40.3,29)),((-27,11),(-20,3.4)),((-20,3.4),(-4,2.5)),((-4,2.5),(6.5,3)),((6.5,3),(6.5,6.5))]
    for w in(1.25,):
        tot=set()
        for a,b in legs:
            r=need(ev(*a),ev(*b),w,low0)
            if r is None: print(a,b,"없음"); continue
            tot|=r[1]; print(a,b,"벽 최소 %.2f"%r[2],"잔해",len(r[1]),{g:sum(I[i]["group"]==g for i in r[1]) for g in("Chunks","OverturnedProps","Collapse")})
        print(w,"합계",len(tot),{g:sum(I[i]["group"]==g for i in tot) for g in("Chunks","OverturnedProps","Collapse")})
