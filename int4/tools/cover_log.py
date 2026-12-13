#!/usr/bin/env python3
"""cover_log.py <run폴더> [-r /map:=/map_fused] : 5초마다 지도의 빈칸을 모아 maps.npz 로 (metrics.py 의 지도 탐색 비율 곡선)"""
import sys, numpy as np, rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import DurabilityPolicy, QoSProfile
from rosgraph_msgs.msg import Clock
rclpy.init(args=sys.argv); n = rclpy.create_node("cover_log"); C = [0.0]; T = []; F = []; last = [-9.0]; REF = (400, 640)


def on(m):
    if C[0] - last[0] < 5 or (m.info.height, m.info.width) != REF: return
    last[0] = C[0]; g = np.array(m.data, np.int8); T.append(C[0]); F.append(np.packbits((g >= 0) & (g < 90)))


n.create_subscription(OccupancyGrid, "/map", on, QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)); n.create_subscription(Clock, "/clock", lambda m: C.__setitem__(0, m.clock.sec + m.clock.nanosec * 1e-9), 1)
try: rclpy.spin(n)
except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException): pass
np.savez_compressed(sys.argv[1] + "/maps.npz", t=np.array(T), free=np.array(F)); print("지도", len(T))
