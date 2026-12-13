# 시뮬 없이: 저장된 지도 위에서 OneSide 를 그대로 돌린다. 점 로봇이 길을 0.8 m/s 로 따라간다 (지도는 다 아는 상태)
import array,sys,os,types,math,numpy as np; sys.path.insert(0,'/home/rokey/ares-int4/int4'); side=sys.argv[1]; mode=sys.argv[2]; os.environ["INT4_OUT"]="/tmp/claude-1000/s/951254805917/scratchpad/ws"; os.environ["ROS_DOMAIN_ID"]="78"
sys.argv=["t1_nodes.py","planner"]+(["--one-side"] if mode=="one" else []); src=open('/home/rokey/ares-int4/int4/t1_nodes.py').read().replace("sys.exit(M.main())","pass"); ns={"__name__":"x","__file__":"/home/rokey/ares-int4/int4/t1_nodes.py"}; exec(compile(src,"t1","exec"),ns); M=ns["M"]; import rclpy; from nav_msgs.msg import OccupancyGrid; rclpy.init()
n=M.Go2GlobalPlanner(base_frame="b",wall_side=side); z=np.load('/home/rokey/ares_logs/int4slam/S4_onA/mapper.npz'); g=z['g']; m=OccupancyGrid(); m.info.height,m.info.width=g.shape; m.info.resolution=.05; m.info.origin.position.x=float(z['ox']); m.info.origin.position.y=float(z['oy']); n._map_msg=m; K=np.full(g.shape,-1,np.int8); A_=np.linspace(0,2*np.pi,1440,endpoint=False); R_=np.arange(0,9,.05)
def reveal(x,y):
    J=((x+np.outer(np.cos(A_),R_)-m.info.origin.position.x)/.05).astype(int).clip(0,g.shape[1]-1); I=((y+np.outer(np.sin(A_),R_)-m.info.origin.position.y)/.05).astype(int).clip(0,g.shape[0]-1); v=g[I,J]; ok=np.cumsum(v>=90,1)-(v>=90)==0; K[I[ok],J[ok]]=g[I[ok],J[ok]]; m.data=array.array('b',K.tobytes())
P=[3.4,1.25,3.07]; t=[1.0]; n._get_robot_pose=lambda:tuple(P); n._now_sec=lambda:t[0]; n.enabled=True; T=[]; dn=None
for k in range(1500):
    reveal(P[0],P[1])
    n._plan_tick(); t[0]+=.4; w=list(n._path_world); left=.32
    if n._target is not None and w:
        i=min(range(len(w)),key=lambda i:math.dist(w[i],P[:2]))
        for q in w[i:]:
            d=math.dist(q,P[:2])
            if d>left: a=math.atan2(q[1]-P[1],q[0]-P[0]); P[0]+=left*math.cos(a); P[1]+=left*math.sin(a); P[2]=a; break
            if d>.02: P[2]=math.atan2(q[1]-P[1],q[0]-P[0])
            left-=d; P[0],P[1]=q
    T.append(tuple(P))
    if n.said: break
T=np.array(T); print(side,mode,"끝" if n.said else "안 끝남","%.0f초 %.0f m"%(t[0],np.hypot(*np.diff(T[:,:2],axis=0).T).sum())); sys.stdout.flush(); np.save(f"/tmp/claude-1000/s/951254805917/scratchpad/w_{side}_{mode}.npy",T); os._exit(0)
