from cut import *
import cut
ev=lambda x,y:(lambda r,c:(r//2*2,c//2*2))(*rc(x,y))
legs=[((6.5,6.5),(19,8)),((19,8),(19,27)),((19,8),(18.5,1)),((6.5,6.5),(0,10.6)),((0,10.6),(-12,10.6)),((-12,10.6),(-27,11)),((-27,11),(-40.3,11.5)),((-40.3,11.5),(-40.3,29)),((-27,11),(-22,4)),((-20,3.4),(-4,2.5)),((-4,2.5),(6.5,3)),((6.5,3),(6.5,6.5))]
for w in(.5,.65,.8,1.,1.25):
    o=[];tot=set()
    for a,b in legs:
        r=need(ev(*a),ev(*b),w,low0); o.append("없음" if r is None else f"{len(r[1])}/{sum(I[i]['group']!='Chunks' for i in r[1])}"); tot|=r[1] if r else set()
    print(w,o,"합",len(tot),"큰것",sum(I[i]["group"]!="Chunks" for i in tot))
z=[I[i].get("zmin",9) for i in range(len(I)) if I[i]["group"] in("Chunks","OverturnedProps")]; print("뜬 높이",np.percentile(z,[0,10,50,90,100]).round(3))
