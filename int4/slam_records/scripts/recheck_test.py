# recheck_test.py <t1_nodes.py> <run> : 시뮬 없이 플래너의 순찰 목표 고르기만 시험. 기록된 마지막 지도에 '2번만 본 사람' 을 넣는다 (안 본 곳은 없다고 친다)
import sys,math,time,numpy as np,types,os
src,run=sys.argv[1:3]; H="/home/rokey/ares-int4/int4"; code=open(src).read(); assert code.rstrip().endswith("sys.exit(M.main())"); code=code.rstrip()[:-len("sys.exit(M.main())")]
sys.argv=["t1_nodes.py","planner"]; os.environ["INT4_OUT"]="/tmp/claude-1000/s/951254805917/scratchpad/t1out"; ns={"__name__":"t","__file__":H+"/t1_nodes.py"}; exec(compile(code,src,"exec"),ns); M=ns["M"]
import rclpy; from nav_msgs.msg import OccupancyGrid; rclpy.init()
z=np.load(run+"/mapper.npz"); g=z["g"].astype(np.int8); m=OccupancyGrid(); m.info.resolution=float(z["res"]); m.info.height,m.info.width=g.shape; m.info.origin.position.x=float(z["ox"]); m.info.origin.position.y=float(z["oy"]); m.data=g.ravel().tolist()
import inspect; n=M.Go2GlobalPlanner() if not [p for p in list(inspect.signature(M.Go2GlobalPlanner.__mro__[2].__init__).parameters.values())[1:] if p.default is p.empty and p.kind not in (p.VAR_KEYWORD,p.VAR_POSITIONAL)] else None
assert n; n._map_msg=m; res=m.info.resolution; bad=0
for who,(a,b) in {"(0.0,0.8)":(0.,.8),"(5.5,3.2)":(5.5,3.2),"(-4.0,-0.5)":(-4.,-.5),"범위 밖 (20,3)":(20.,3.)}.items():
  for hits in (2,8):
    n.tried=[]; n.said=False; n.again_seen=type(n.again_seen)(); n._get_robot_pose=lambda:(3.4,1.2,0.); n.eye=np.ones(g.shape,bool); n.ppl=[{"id":1,"map_x":a,"map_y":b,"hits":hits}]
    out=[]
    for k in range(3):
        L=n._build_cropped_cost_layers(m,3.4,1.2,0.); grid,blocked,ox,oy=L[0],L[1],L[4],L[5]; n.said=True; r=n._extract_patrol_points(grid,blocked,ox,oy,res); t=r[0] if r and math.hypot(r[0][0]-a,r[0][1]-b)<3.2 and len(r)==1 else None; out.append(t and (round(t[0],2),round(t[1],2),"거리 %.1f"%math.hypot(t[0]-a,t[1]-b),"방향 %.0f"%math.degrees(math.atan2(t[1]-b,t[0]-a))))
    print(who,"hits",hits,"→",out)
