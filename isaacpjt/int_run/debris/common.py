import numpy as np,json,os,heapq,math
from PIL import Image
from scipy.ndimage import distance_transform_edt as edt, label, binary_dilation as bd
B=os.path.dirname(os.path.abspath(__file__)); D=np.load(f"{B}/raw.npz"); J=json.load(open(f"{B}/items.json")); I=J["items"]
R,OX,OY=.05,-46.57500228881836,-4.175000286102295
old=np.array(Image.open(os.path.expanduser("~/ares_maps/hospital_fire_disaster.png")))[::-1,:,0]
occ0=old==0; unk=old==127; hosp=D["hosp"]; base_occ=occ0|(hosp&~unk)
cells=D["cells"]
def rc(x,y): return int((y-OY)/R),int((x-OX)/R)
def xy(r,c): return OX+(c+.5)*R,OY+(r+.5)*R
def height(i): x=I[i]; return x["zmax"]-max(x["zmin"],0.) if "zmax" in x else 9.
def low(i,thr): return I[i]["group"]=="Chunks" and height(i)<=thr
def occ_with(remove):
    o=base_occ.copy(); k=~np.isin(cells[:,2],list(remove)); o[cells[k,0],cells[k,1]]=True; return o
def clear(o): return edt(~(o|unk))*R
def widest(d,s,ts):
    """각 ts 까지의 병목 여유 최대값 (maximin dijkstra, 2칸 간격 격자)"""
    q=d[::2,::2]; H,W=q.shape; best=np.zeros_like(q); s=(s[0]//2,s[1]//2); best[s]=q[s]; h=[(-q[s],s)]
    while h:
        b,(r,c)=heapq.heappop(h); b=-b
        if b<best[r,c]: continue
        for dr,dc in ((1,0),(-1,0),(0,1),(0,-1),(1,1),(1,-1),(-1,1),(-1,-1)):
            a,e=r+dr,c+dc
            if 0<=a<H and 0<=e<W:
                v=min(b,q[a,e])
                if v>best[a,e] and v>.05: best[a,e]=v; heapq.heappush(h,(-v,(a,e)))
    return [float(best[r//2,c//2]) for r,c in ts],best
