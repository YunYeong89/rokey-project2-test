import numpy as np,json,os,collections
from PIL import Image
D=np.load("raw.npz");J=json.load(open("items.json"));I=J["items"]
m=np.array(Image.open(os.path.expanduser("~/ares_maps/hospital_fire_disaster.png")))
print("alpha",np.unique(m[...,3]),"분포",[(v,int((m[...,0]==v).sum())) for v in (0,127,255)])
old=m[::-1,:,0]; occ=old==0; free=old==255; h=D["hosp"]
from scipy.ndimage import binary_dilation as bd
print("병원 칸: 새",h.sum(),"옛 점유",occ.sum(),"겹침",(h&occ).sum(),"새만(옛 빈칸)",(h&free).sum(),"옛만",(occ&~h).sum(),"1칸 여유 넘는 새만 빈칸",(h&free&~bd(occ,iterations=2)).sum(),"옛만 2칸 넘는",(occ&~bd(h,iterations=2)).sum())
hc=D["hcells"];c=collections.Counter()
far=h&free&~bd(occ,iterations=2)
for r,cc,i in hc:
    if far[r,cc]: c[J["hospital"][i]]+=1
print(c.most_common(20))
cnt=collections.Counter(D["cells"][:,2])
for g in ("Collapse","OverturnedProps","Chunks"):
    L=[(i,x) for i,x in enumerate(I) if x["group"]==g]
    hh=np.array([x["size"][2] for i,x in L if "size" in x]); zn=np.array([x["zmin"] for i,x in L if "size" in x]); zt=np.array([x["zmax"] for i,x in L if "size" in x])
    print(g,len(L),"충돌체 없음",sum(x["colliders"]==0 for i,x in L),"띠에 걸림",sum(cnt[i]>0 for i,x in L)," 자체높이 분위",np.percentile(hh,[0,10,50,90,100]).round(2),"바닥면",np.percentile(zn,[0,10,50,90,100]).round(2),"윗면",np.percentile(zt,[0,50,100]).round(2),"≤.10",(hh<=.1).sum(),"≤.12",(hh<=.12).sum(),"≤.15",(hh<=.15).sum(), "크기없음",sum("size" not in x for i,x in L))
by=collections.defaultdict(list)
for i,x in enumerate(I):
    if x["group"]=="OverturnedProps": by[x.get("asset")].append((x["colliders"],cnt[i],round(x.get("size",[0,0,0])[2],2),round(x.get("zmin",0),2)))
for k,v in by.items(): print(k,len(v),v[:4])
