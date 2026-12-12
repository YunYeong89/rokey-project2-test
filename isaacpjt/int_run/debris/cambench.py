import os,time,json
from isaacsim import SimulationApp
app=SimulationApp({"headless":True})
import numpy as np, omni.usd, carb
from pxr import Usd,UsdGeom
from isaacsim.core.utils.extensions import enable_extension
enable_extension("isaacsim.ros2.bridge"); app.update()
B=os.path.expanduser("~/ares-bridge-test/isaacpjt")
T="https://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/Isaac/6.1/Isaac/IsaacLab/Robots/Unitree/Go2/go2.usd"
import re
m=re.search(r'GO2_TRAIN_USD = \((.*?)\)',open(B+"/scripts/run_go2_multi_bridge.py").read(),re.S); T="".join(re.findall(r'"(.*?)"',m.group(1)))
I51=T.split("/Assets/")[0]+"/Assets/Isaac/5.1/Isaac/Robots/Unitree/Go2/go2.usd"
for n,u in(("urdf(기본)",B+"/assets/go2/go2_from_urdf.usd"),("train",T),("isaaclab",I51)):
    try:
        s=Usd.Stage.Open(u); L=[(str(p.GetPath()),str(p.GetTypeName())) for p in s.Traverse(Usd.TraverseInstanceProxies())]
        print("[CB] USD",n,u,"prim",len(L),"Camera",[a for a,t in L if t=="Camera"],"센서",[(a,t) for a,t in L if any(k in (a.split("/")[-1]+t).lower() for k in("cam","imu","lidar","radar","sensor","head"))][:20],flush=True)
    except Exception as e: print("[CB] USD",n,u,"열기 실패",str(e)[:200],flush=True)
carb.settings.get_settings().set("/rtx/flow/enabled",False)
c=omni.usd.get_context(); c.open_stage(B+"/scenes/hospital_fire_disaster.usd")
for _ in range(10): app.update()
st=c.get_stage(); carb.settings.get_settings().set("/rtx/flow/enabled",False)
from isaacsim.core.api import World
w=World(stage_units_in_meters=1.,physics_dt=.005,rendering_dt=.02); w.reset()
import omni.replicator.core as rep, rclpy
from sensor_msgs.msg import Image
rclpy.init(); nd=rclpy.create_node("cambench"); pubs=[nd.create_publisher(Image,f"/bench{i}/image",1) for i in(0,1)]
cams=[]
for i,(x,y,yaw) in enumerate(((6.5,6.5,0),(17.,5.,149))):
    p=UsdGeom.Camera.Define(st,f"/World/BC{i}"); p.CreateFocalLengthAttr(18.); X=UsdGeom.Xformable(p); X.AddTranslateOp().Set((x,y,.4)); X.AddRotateXYZOp().Set((90,0,yaw-90)); cams.append((p,X.GetOrderedXformOps()[0],x))
def run(name,res,n,hz,pub=True):
    an=[];rp=[]
    for i in range(n):
        r=rep.create.render_product(f"/World/BC{i}",res); a=rep.AnnotatorRegistry.get_annotator("rgb"); a.attach([r]); an.append(a); rp.append(r)
    for _ in range(60): w.step(render=True)
    every=round(50/hz) if hz else 1; T=[];got=0; P=[]
    for f in range(400):
        t=time.perf_counter()
        for i in range(n):
            cams[i][1].Set((cams[i][2]+f*.002,(6.5,5.)[i],.4))
            if hz<50: rp[i].hydra_texture.set_updates_enabled((f+i*every//2)%every==0)
        w.step(render=True); t1=time.perf_counter()
        for i in range(n):
            if (f+i*every//2)%every==0:
                d=an[i].get_data()
                if d is not None and d.size:
                    got+=1; im=Image(); im.height,im.width=d.shape[:2]; im.encoding="rgb8"; im.step=d.shape[1]*3; im.data=d[:,:,:3].tobytes(); pubs[i].publish(im)
        e=time.perf_counter(); T.append(e-t); P.append(e-t1); s=.02-(e-t)
        if s>0: time.sleep(s)
    T=np.array(T)*1e3; print(f"[CB] {name:26s} 평균 {T.mean():.2f} p95 {np.percentile(T,95):.2f} 최대 {T.max():.2f} ms, 읽기+발행 {np.mean(P)*1e3:.2f} ms, 장 {got}",flush=True)
    for a,r in zip(an,rp): a.detach(); r.destroy()
    for _ in range(10): w.step(render=True)
run("카메라 없음",(320,240),0,0)
for res in((320,240),(640,480)):
    for n in(1,2):
        for hz in(5,10,50): run(f"{res[0]}x{res[1]} {n}대 {hz}Hz",res,n,hz)
run("카메라 없음 (다시)",(320,240),0,0)
app.close()
