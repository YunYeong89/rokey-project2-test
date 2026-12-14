import sys,csv,math,numpy as np
d=sys.argv[1]; R=list(csv.DictReader(open(d+"/pose.csv"))); f=lambda k:np.array([float(r[k]) for r in R])
if not R: print(d,"기록 없음"); sys.exit()
# 첫 위치에서 정렬
gx,gy,ga,sx,sy,sa=map(f,"gx gy gyaw sx sy syaw".split()); b=ga[0]-sa[0]; X=gx[0]+(sx-sx[0])*np.cos(b)-(sy-sy[0])*np.sin(b); Y=gy[0]+(sx-sx[0])*np.sin(b)+(sy-sy[0])*np.cos(b); e=np.hypot(X-gx,Y-gy); a=sa+b-ga; a=np.abs(np.degrees(np.arctan2(np.sin(a),np.cos(a))))
g=list(csv.DictReader(open(d+"/graph.csv"))); print("%-28s 위치 평균 %.3f 최대 %.3f m | 방향 평균 %.2f 최대 %.2f도 | 점 %s 선 %s | 지연 중앙 %.2fs CPU %.0f%%"%(d.split("/")[-1],e.mean(),e.max(),a.mean(),a.max(),g[-1]["nodes"] if g else "-",g[-1]["edges"] if g else "-",np.nanmedian(f("lag")),np.nanmean(f("cpu"))))
