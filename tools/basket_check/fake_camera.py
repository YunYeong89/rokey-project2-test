#!/usr/bin/env python3
"""가짜 카메라 — 합성 장면이나 저장된 npz 를 실제 RealSense 와 같은 토픽으로 발행 (ROS_DOMAIN_ID=73 에서만)

  /camera/color/image_raw (bgr8) · /camera/aligned_depth_to_color/image_raw (16UC1, mm) · /camera/color/camera_info
  (토픽 이름은 세진 config.COLOR_TOPIC · DEPTH_TOPIC · CAMERA_INFO_TOPIC 그대로)

  export ROS_DOMAIN_ID=73
  export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
  python3 fake_camera.py                       # 합성 장면 (BASKET_VIEW_POSE 의 FK 자세에서 본 모습)
  python3 fake_camera.py --npz capture.npz     # 저장된 캡처를 다시 발행
capture_basket.py --fake-camera 는 이 클래스를 같은 프로세스에서 띄움 (로봇에서 읽은 TCP 자세로 합성).
"""
import argparse
import itertools
import threading

import common


class FakeCameraPublisher:
    """shots [(컬러, 깊이, 내부값)] 를 hz 로 돌려 가며 발행 (자기 노드 · 자기 실행 스레드)"""

    def __init__(self, shots, hz=10.0, node_name="fake_camera"):
        import rclpy
        from cv_bridge import CvBridge
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.node import Node
        from sensor_msgs.msg import CameraInfo, Image
        config = common.sejin_config()
        if not rclpy.ok():
            rclpy.init()
        self.node = Node(node_name)
        self.bridge, self.CameraInfo = CvBridge(), CameraInfo
        self.pub_c = self.node.create_publisher(Image, config.COLOR_TOPIC, 10)
        self.pub_d = self.node.create_publisher(Image, config.DEPTH_TOPIC, 10)
        self.pub_i = self.node.create_publisher(CameraInfo, config.CAMERA_INFO_TOPIC, 10)
        self.shots = itertools.cycle(shots)
        self.count = 0
        self.node.create_timer(1.0 / hz, self._tick)
        self.ex = SingleThreadedExecutor()
        self.ex.add_node(self.node)
        self.thread = threading.Thread(target=self.ex.spin, daemon=True, name="fake-camera")
        self.thread.start()

    def _tick(self):
        color, depth, k = next(self.shots)
        stamp = self.node.get_clock().now().to_msg()
        c = self.bridge.cv2_to_imgmsg(color, encoding="bgr8")
        d = self.bridge.cv2_to_imgmsg(depth, encoding="16UC1")
        for m in (c, d):
            m.header.stamp, m.header.frame_id = stamp, "camera_color_optical_frame"
        info = self.CameraInfo()
        info.header = c.header
        info.width, info.height = color.shape[1], color.shape[0]
        info.k = [k["fx"], 0.0, k["ppx"], 0.0, k["fy"], k["ppy"], 0.0, 0.0, 1.0]
        info.p = [k["fx"], 0.0, k["ppx"], 0.0, 0.0, k["fy"], k["ppy"], 0.0, 0.0, 0.0, 1.0, 0.0]
        info.distortion_model, info.d = "plumb_bob", [0.0] * 5
        self.pub_c.publish(c)
        self.pub_d.publish(d)
        self.pub_i.publish(info)
        self.count += 1

    def stop(self):
        self.ex.shutdown(timeout_sec=1.0)
        self.node.destroy_node()


def make_shots(npz=None, posx=None, n=3):
    """npz 가 있으면 그 사진들, 없으면 posx(없으면 BASKET_VIEW_POSE 의 FK)에서 본 합성 장면 n 장"""
    if npz:
        return common.load_capture(npz)["shots"]
    import synth
    return synth.shots(posx or common.assumed_posx(), n)


def main():
    ap = argparse.ArgumentParser(description="가짜 카메라 토픽 발행 (ROS_DOMAIN_ID=73 전용)")
    ap.add_argument("--npz", help="저장된 캡처 (없으면 합성 장면)")
    ap.add_argument("--hz", type=float, default=10.0)
    ap.add_argument("--positions", help="positions.json 경로 (합성 장면의 봉투 자리 · 자세)")
    args = ap.parse_args()
    common.require_test_domain("fake_camera.py")
    common.apply_positions(args.positions)
    common.set_tcp_length()
    shots = make_shots(args.npz)
    pub = FakeCameraPublisher(shots, args.hz)
    config = common.sejin_config()
    print(f"[fake_camera] ROS_DOMAIN_ID={common.domain()} 발행 중 ({len(shots)}장 반복, {args.hz:g}Hz): "
          f"{config.COLOR_TOPIC}, {config.DEPTH_TOPIC}, {config.CAMERA_INFO_TOPIC} — Ctrl+C 로 끝", flush=True)
    try:
        pub.thread.join()
    except KeyboardInterrupt:
        pass
    finally:
        pub.stop()


if __name__ == "__main__":
    main()
