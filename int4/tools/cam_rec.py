#!/usr/bin/env python3
"""영상용: robot1 카메라 그림을 찍힌 시뮬 시각 이름의 jpg 로 모두 저장. cam_rec.py <run폴더> → cams/<카메라>/<시각>.jpg"""
import sys, os, cv2, numpy as np, rclpy
from rclpy.qos import qos_profile_sensor_data as Q
from sensor_msgs.msg import Image
L = sys.argv[1]; rclpy.init(); n = rclpy.create_node("cam_rec")


def save(c, m): cv2.imwrite(f"{L}/cams/{c}/{m.header.stamp.sec + m.header.stamp.nanosec * 1e-9:08.2f}.jpg", np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, 3)[:, :, ::-1], [1, 85])


for c, t in dict(front="/robot1/camera/image_raw", left="/robot1/cam_left/image_raw", right="/robot1/cam_right/image_raw", fish="/robot1/cam_fish/image_raw").items(): os.makedirs(f"{L}/cams/{c}", exist_ok=True); n.create_subscription(Image, t, lambda m, c=c: save(c, m), Q)
try: rclpy.spin(n)
except BaseException: pass
