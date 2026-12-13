# bw.py <run> [초] : 떠 있는 모든 토픽의 크기 · 주기를 받아 본다 (직렬화된 크기). 결과 <run>/bw.csv.  토픽마다 내는 노드 · 받는 노드도 적는다
import sys,time,csv,rclpy; from rclpy.qos import QoSProfile,ReliabilityPolicy,DurabilityPolicy; from rosidl_runtime_py.utilities import get_message
run=sys.argv[1]; T=float(sys.argv[2]) if len(sys.argv)>2 else 30; rclpy.init(); n=rclpy.create_node("bw_probe"); t=time.time()
while time.time()-t<4: rclpy.spin_once(n,timeout_sec=.1)
C={}; info={}
for k,ty in n.get_topic_names_and_types():
    pub=n.get_publishers_info_by_topic(k); sub=n.get_subscriptions_info_by_topic(k)
    if not pub: continue
    info[k]=(ty[0],sorted({p.node_name for p in pub}),sorted({s.node_name for s in sub}))
    try: c=get_message(ty[0])
    except Exception: continue
    C[k]=[0,0]; n.create_subscription(c,k,lambda m,k=k:(C[k].__setitem__(0,C[k][0]+1),C[k].__setitem__(1,C[k][1]+len(m))),QoSProfile(depth=20,reliability=ReliabilityPolicy.BEST_EFFORT,durability=DurabilityPolicy.VOLATILE),raw=True)
e=time.time()+2
while time.time()<e: rclpy.spin_once(n,timeout_sec=.05)
for v in C.values(): v[0]=v[1]=0
t=time.time()
while time.time()-t<T: rclpy.spin_once(n,timeout_sec=.05)
d=time.time()-t; w=csv.writer(open(run+"/bw.csv","w")); w.writerow("topic type hz MBps KB_per_msg pubs subs".split())
for k,(c,b) in sorted(C.items(),key=lambda q:-q[1][1]): w.writerow([k,info[k][0],round(c/d,2),round(b/d/1e6,4),round(b/max(c,1)/1e3,2)," ".join(info[k][1])," ".join(q for q in info[k][2] if q!="bw_probe")])
print("받은 토픽",sum(v[0]>0 for v in C.values()),"합 %.1f MB/s"%(sum(v[1] for v in C.values())/d/1e6))
