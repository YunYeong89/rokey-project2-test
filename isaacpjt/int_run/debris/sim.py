"""Isaac 없이 순찰 미리 돌려 보기: 세웅님 A* + 추종기 코드, 브리지 skip-arc, 실측 회전 특성. 몸통 0.70 x 0.40 m 의 벽 · 잔해 여유를 잰다."""
from common import *
import sys; sys.path.insert(0,os.path.expanduser("~/ares-int/src/ares_planning")); sys.path.insert(0,os.path.expanduser("~/ares-int/src/ares_control")); sys.path.insert(0,os.path.expanduser("~/ares-bridge-test/isaacpjt/scripts"))
from ares_planning.grid_map import GridMap; from ares_planning import astar, plan_status as ps; from ares_planning.path_utils import simplify,resample
from ares_control.pure_pursuit import PurePursuit,FollowerParams; from gait_log import CmdShaper
FP=[(x,y) for x in np.linspace(-.35,.35,8) for y in (-.2,.2)]+[(s*.35,y) for s in(1,-1) for y in (-.1,0,.1)]
class Sim:
    def __init__(s,occ,infl=.35):
        s.occ=occ; s.d=edt(~occ)*R; cells=np.where(occ,1,np.where(unk&~occ,-1,0)).astype(np.int8)[::-1]
        s.g=GridMap(cells,R,(OX,OY,0.)); s.g.inflate(infl); s.c=astar.CoarseGrid(s.g,2)
    def plan(s,a,b):
        pr=ps.endpoint_problem(s.g,a,b)
        if pr: return None,pr
        r=astar.plan(s.g,a,b,coarse=s.c)
        return (resample(simplify(r,s.g),.1),"") if r else (None,"경로 없음")
    def body(s,x,y,h):
        c,n=math.cos(h),math.sin(h); return min(s.d[min(879,max(0,int((y+n*u+c*v-OY)/R))),min(1539,max(0,int((x+c*u-n*v-OX)/R)))] for u,v in FP)
    def drive(s,pose,goal,tmax=200):
        pts,why=s.plan(pose[:2],goal)
        if pts is None: return dict(ok=False,why=why,tr=[pose],t=0,L=0,minc=9,at=pose)
        f=PurePursuit(FollowerParams(min_vx=.43,max_wz=.55,rotate_in_place_deg=120.)); f.set_path(pts); sh=CmdShaper(max_vx=.5,max_wz=.55,min_vx=.43,arc_vx=.43)
        x,y,h=pose; v=w=0.; t=L=0.; tr=[pose]; mc=9; at=pose; best=1e9; bt=0; dt=.05
        while t<tmax:
            r=f.compute(x,y,h)
            if r.status=="ARRIVED": return dict(ok=True,why="",tr=tr,t=t,L=L,minc=mc,at=at,pts=pts)
            if r.dist_to_goal<best-.1: best,bt=r.dist_to_goal,t
            elif t-bt>10: return dict(ok=False,why="10초 진전 없음",tr=tr,t=t,L=L,minc=mc,at=at,pts=pts)
            cv,_,cw=sh.update((r.vx,0,r.wz),dt); cw=cw*(1.06 if cw>0 else .97)+(.013 if cv else 0)
            v+=(cv-v)*dt/.3; w+=(cw-w)*dt/.2; h=(h+w*dt+math.pi)%(2*math.pi)-math.pi; vy=.035*(v/.5)
            x+=(v*math.cos(h)-vy*math.sin(h))*dt; y+=(v*math.sin(h)+vy*math.cos(h))*dt; L+=v*dt; t+=dt; tr.append((x,y,h))
            b=s.body(x,y,h)
            if b<mc: mc,at=b,(x,y,h)
        return dict(ok=False,why="시간 초과",tr=tr,t=t,L=L,minc=mc,at=at,pts=pts)
    def run(s,pose,stops,v=True):
        out=[]
        for k,st in enumerate(stops):
            r=s.drive(pose,st[1:3]); out.append(r); pose=r["tr"][-1]
            if v: print(f"{k+1:2d} {st[0]:14s} ({st[1]:.1f},{st[2]:.1f}) {'도착' if r['ok'] else '실패 '+r['why']} {r['L']:.1f} m {r['t']:.0f} s 몸통여유 {r['minc']:.2f} at ({r['at'][0]:.1f},{r['at'][1]:.1f}) 끝방향 {math.degrees(pose[2]):.0f}")
        return out
