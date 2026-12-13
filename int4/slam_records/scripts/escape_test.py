import sys,re,csv,math,numpy as np; sys.path.insert(0,"/home/rokey/ares-int4/int4"); import escape as E
BOX=[-11.5,9.0,-2.2,9.5]; L="/home/rokey/ares_logs/int4slam/"; z=np.load(L+"S9_nav2_1/mapper.npz"); G=(z["g"],float(z["res"]),float(z["ox"]),float(z["oy"])); T=[q for q in csv.DictReader(open(L+"S9_nav2_1/trace.csv")) if q["robot"]=="robot1"]
# 실제로 막혔던 자리 (로그의 좌표와 순서) 에서 옛 방법과 새 방법이 어디로 가나
n={"옛":[0,0,0],"새":[0,0,0]}
for i,m in enumerate(re.findall(r"정찰로봇이 \(([-\d.]+), ([-\d.]+)\)",open(L+"S9_nav2_1/bridge.log").read())):
    x,y=map(float,m); q=min(T,key=lambda q:math.hypot(float(q["x"])-x,float(q["y"])-y)); yaw=float(q["yaw"]); p=(x,y); old=E.DIRS[i%4]
    for nm,(vx,vy,d) in (("옛",(*old,2.5)),("새",E.pick(G,p,yaw,BOX,i))):
        a=yaw+math.atan2(vy,vx); s=math.hypot(vx,vy)*d; e=(x+math.cos(a)*s,y+math.sin(a)*s); o0,o1=E.outside(p,BOX),E.outside(e,BOX); bad=o1>E.EDGE+.01 and o1>o0; wall=any(G[0][int((y+math.sin(a)*k-G[3])/G[1]),int((x+math.cos(a)*k-G[2])/G[1])]>=90 for k in np.arange(.2,s,.05) if 0<=int((y+math.sin(a)*k-G[3])/G[1])<G[0].shape[0]); n[nm][0]+=bad; n[nm][1]+=wall; n[nm][2]+=1
        if i<4: print(i,nm,p,"→ (%.1f, %.1f)"%e,"밖으로" if bad else "","벽 지남" if wall else "")
print("밖으로 / 벽 지남 / 전체",n)
r=np.random.default_rng(0); g=G[0]; b=w=c=0; V=np.argwhere(g==0)
for k in range(20000):
    i,j=V[r.integers(len(V))]; p=(G[2]+(j+.5)*G[1],G[3]+(i+.5)*G[1]); yaw=r.uniform(-3.14,3.14)
    if E.outside(p,BOX)>E.EDGE: continue
    vx,vy,d=E.pick(G,p,yaw,BOX,k); a=yaw+math.atan2(vy,vx); s=math.hypot(vx,vy)*d; c+=1; b+=E.outside((p[0]+math.cos(a)*s,p[1]+math.sin(a)*s),BOX)>E.EDGE+.01
    w+=any(g[int((p[1]+math.sin(a)*q-G[3])/G[1]),int((p[0]+math.cos(a)*q-G[2])/G[1])]>=90 for q in np.arange(.2,s,.05))
print("무작위 자리",c,"밖으로",b,"벽 지남",w)
