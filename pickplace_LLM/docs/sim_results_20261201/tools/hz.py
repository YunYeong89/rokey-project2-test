"""토픽 실제 발행 주기 (10초 동안 받은 개수) — 같은 토픽에 발행자가 여럿이면 내용(관절 이름 수)으로 나눠 셈"""
import time, rclpy
from sensor_msgs.msg import JointState
from visualization_msgs.msg import MarkerArray
rclpy.init(); n = rclpy.create_node("hz_probe")
cnt = {}
def js(topic):
    def cb(m):
        k = f"{topic} ({len(m.name)}개 관절{' +손가락' if 'rg2_finger_joint' in m.name else ''})"
        cnt[k] = cnt.get(k, 0) + 1
    return cb
for t in ("/dsr01/joint_states", "/dsr01/gripper_joint_states", "/joint_states"):
    n.create_subscription(JointState, t, js(t), 50)
n.create_subscription(MarkerArray, "/packing_sim/markers", lambda m: cnt.__setitem__(f"/packing_sim/markers ({len(m.markers)}개 마커)", cnt.get(f"/packing_sim/markers ({len(m.markers)}개 마커)", 0) + 1), 10)
t0 = time.time()
while time.time() - t0 < 2: rclpy.spin_once(n, timeout_sec=0.1)
cnt.clear(); t0 = time.time()
while time.time() - t0 < 10: rclpy.spin_once(n, timeout_sec=0.05)
dt = time.time() - t0
for k, v in sorted(cnt.items()): print(f"{k}: {v / dt:.1f} Hz")
