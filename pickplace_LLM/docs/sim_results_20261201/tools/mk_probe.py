"""90초 동안 마커 이름공간(target · held · loose · bag_items) 변화 + 손가락 폭"""
import time, rclpy
from visualization_msgs.msg import MarkerArray
from sensor_msgs.msg import JointState
rclpy.init(); n = rclpy.create_node("mk_probe"); t0 = time.time(); last = [None]; fing = [None]
LO, HI = -0.558505, 0.785398
def js(m):
    if m.name and m.name[0] == "rg2_finger_joint": fing[0] = round((1 - (m.position[0] - LO) / (HI - LO)) * 110)
def cb(m):
    act = {}
    for k in m.markers:
        if k.ns in ("target", "held", "loose") and k.action == 0:
            act[k.ns] = tuple(round(v * 1000) for v in (k.pose.position.x, k.pose.position.y, k.pose.position.z))
    nb = sum(1 for k in m.markers if k.ns == "bag_items" and k.action == 0)
    key = (tuple(sorted(act)), nb)
    if key != last[0]:
        print(f"{time.time() - t0:6.1f}s 보이는 것 {sorted(act)} 상자 안 {nb}개 | 손가락 폭 {fing[0]}mm | {act}", flush=True)
        last[0] = key
n.create_subscription(MarkerArray, "/packing_sim/markers", cb, 10)
n.create_subscription(JointState, "/dsr01/gripper_joint_states", js, 10)
while time.time() - t0 < 150: rclpy.spin_once(n, timeout_sec=0.05)
