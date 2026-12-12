from common import *
H=J["hospital"]; hc=D["hcells"]
def nm(i): return H[i].split("/")[-1]
fr=[i for i in range(len(H)) if nm(i).startswith("Geo_M_DoorFrame")]
struct=np.zeros_like(hosp); leaf=np.zeros_like(hosp)
for i in range(len(H)):
    c=hc[hc[:,2]==i]
    if nm(i).startswith("SM_Door"): leaf[c[:,0],c[:,1]]=True
    elif nm(i).startswith(("Geo_M1","Geo_M2","Geo_M3","Geo_W","Geo_O","Geo_M_D","Geo_M_C","GlassDoor")): struct[c[:,0],c[:,1]]=True
def rooms(occ, unkn=None):
    """occ: 전체 점유 (가구 · 잔해 포함). 방마다 문 · 폭 · 안쪽 크기"""
    out=[]; d=edt(~occ)*R
    for i in fr:
        c=hc[hc[:,2]==i][:,:2]; e=np.ptp(c,axis=0); vert=e[0]>e[1]      # vert: 벽이 y 방향 (문 통과는 x 방향)
        r0,c0=c.mean(0); x,y=xy(r0,c0); half=max(e)/2
        blk=struct.copy(); rr=slice(int(r0-half),int(r0+half)+2) if vert else slice(int(r0)-1,int(r0)+3); cc=slice(int(c0)-1,int(c0)+3) if vert else slice(int(c0-half),int(c0+half)+2)
        blk[rr,cc]=True; best=None
        for s in (1,-1):
            p=(int(r0),int(c0+s*22)) if vert else (int(r0+s*22),int(c0))
            a=slice(max(0,int(r0)-200),int(r0)+200); b=slice(max(0,int(c0)-200),int(c0)+200)
            L,_=label(~blk[a,b]); l=L[p[0]-a.start,p[1]-b.start]; m=np.zeros_like(hosp); m[a,b]=(L==l) if l else False
            if best is None or m.sum()<best[0]: best=(m.sum(),s,m)
        area,s,m=best; dirv=(s,0) if vert else (0,s)
        # 문 통과: 문 바로 앞 1.1 m 복도쪽에서 방 안까지 병목 (창: 방 + 문틀 + 복도 쪽 1.6 m)
        win=bd(m,iterations=3).copy(); win[rr,cc]=True; k=32; hh=int(half)+6
        if vert: win[int(r0)-hh:int(r0)+hh, slice(int(c0)-k,int(c0)) if s>0 else slice(int(c0),int(c0)+k)]=True
        else: win[slice(int(r0)-k,int(r0)) if s>0 else slice(int(r0),int(r0)+k), int(c0)-hh:int(c0)+hh]=True
        q=np.where(win,d,0)
        cor=[(int(r0+t),int(c0-s*j)) if vert else (int(r0-s*j),int(c0+t)) for j in (16,20,24) for t in range(-10,11,2)]
        st=max(cor,key=lambda p:q[p]); inn=np.where(m,d,0); far=np.unravel_index(inn.argmax(),inn.shape)
        _,w=widest(q,st,[far]); reach=(w>0.0)
        # 방 안에서 갈 수 있는 곳 (여유 0.35) 중 가장 넓은 점
        L,_=label(q>=.35); l0=L[st]; R35=(L==l0)&m if l0 else np.zeros_like(m)
        ins=np.where(m,np.kron(w,np.ones((2,2)))[:880,:1540],0); wd=2*ins.max()   # 방 안 어느 칸까지든 최대 병목 = 문 폭 (가장 넓은 곳이 병목보다 좁으면 그 값)
        t=np.where(R35,d,0); bp=np.unravel_index(t.argmax(),t.shape) if R35.any() else None
        out.append(dict(door=nm(i),x=x,y=y,dir=dirv,vert=bool(vert),area=float(area*.0025),width=float(wd),reach=float(R35.sum()*.0025),open_max=float(2*inn.max()),open_xy=xy(*far),best=xy(*bp) if bp else None,best_r=float(t.max()),corr_r=float(d[st]),mask=m,st=st))
    return out
if __name__=="__main__":
    al=set(range(len(I)))
    A=rooms(hosp); Bb=rooms(hosp|(occ_with({i for i in al if low(i,.10)})&~base_occ))
    for a,b in sorted(zip(A,Bb),key=lambda t:(t[0]["x"]//12,t[0]["y"])):
        print(f"{a['door']:22s} ({a['x']:.1f},{a['y']:.1f}) 방쪽{a['dir']} 넓이 {a['area']:.1f} | 잔해없음 문폭 {a['width']:.2f} 갈수있음 {a['reach']:.1f} 최대원반경 {a['best_r']:.2f} | 잔해있음 문폭 {b['width']:.2f} 갈수있음 {b['reach']:.1f} 반경 {b['best_r']:.2f} | 옛지도 방 모름비율 {unk[a['mask']].mean():.2f}")
