"""손가락 관절(가상 그리퍼) 변화 + 서버 로그의 그리퍼 명령을 시간순으로"""
import time, rclpy, math
from sensor_msgs.msg import JointState
rclpy.init(); n = rclpy.create_node("finger_probe"); last = [None]; t0 = time.time()
LO, HI = -0.558505, 0.785398
def cb(m):
    p = m.position[0]
    if last[0] is None or abs(p - last[0]) > 0.05:
        w = (1 - (p - LO) / (HI - LO)) * 110
        print(f"{time.time() - t0:6.1f}s 손가락 {p:+.3f} rad (폭 약 {w:.0f}mm){' = 완전히 닫힘' if p > HI - 0.01 else ''}", flush=True)
        last[0] = p
n.create_subscription(JointState, "/dsr01/gripper_joint_states", cb, 10)
while time.time() - t0 < 150: rclpy.spin_once(n, timeout_sec=0.1)
