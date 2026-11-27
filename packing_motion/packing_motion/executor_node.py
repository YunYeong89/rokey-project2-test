"""LLM 담기 계획 실행 노드.

서비스 /execute_packing_plan (packing_motion_interfaces/srv/ExecutePackingPlan)
  요청 plan_json (packing_planning v1/v2 출력) → 응답 success, message, results_json (상품별 단계 결과)
진행 토픽 /packing_status (std_msgs/String JSON): {"sequence", "item_id", "step", "ok", "message"}
RViz 마커 /packing_markers (MarkerArray), dry_run 궤적 /<ns>/display_planned_path (MoveIt RViz 플러그인)

상품마다: pick_item(stub) → attach → above로 move_free → place로 move_linear → 그리퍼 열기(끝날 때까지 대기)
→ detach + 놓은 상품 추가 → above로 move_linear.
한 단계라도 실패하면 그 자리에서 멈추고 (가능하면) above로 올라온 뒤 실패를 보고합니다. 그리퍼는 열지 않습니다.
dry_run=true면 로봇·그리퍼를 움직이지 않고 계획 경로, Planning Scene, 마커만 만듭니다.
"""

import json
import threading
import time

from moveit_msgs.msg import DisplayTrajectory
import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import String
from visualization_msgs.msg import MarkerArray

from packing_motion import geometry as g
from packing_motion import shelf as shelf_geometry
from packing_motion.backends import make_backend, make_gripper, MoveItBackend
from packing_motion.markers import build_markers
from packing_motion.ros_util import load_config, parse_bool
from packing_motion.scene import PlanningSceneManager
from packing_motion_interfaces.srv import ExecutePackingPlan

READY_TIMEOUT_S = 30.0


class StepFailed(Exception):
    pass


class PackingExecutor(Node):
    def __init__(self):
        super().__init__("packing_executor")
        self.declare_parameter("config", "")
        self.declare_parameter("dry_run", "")       # "" = 설정 파일 값, "true" / "false"
        self.declare_parameter("backend", "")       # "" = 설정 파일 값, "moveit" / "drl"
        self.declare_parameter("gripper_mock", "")  # "" = 설정 파일 값
        p = lambda name: self.get_parameter(name).get_parameter_value().string_value
        self.cfg = load_config(p("config") or None, {
            "dry_run": parse_bool(p("dry_run")), "backend": p("backend") or None,
            "gripper.mock": parse_bool(p("gripper_mock"))})
        self.dry_run = bool(self.cfg["dry_run"])

        group = ReentrantCallbackGroup()
        self.backend = make_backend(self, self.cfg, self.dry_run, group)
        self.scene = PlanningSceneManager(self, self.cfg, group) if isinstance(self.backend, MoveItBackend) else None
        self.gripper = None if self.dry_run else make_gripper(self.cfg, self.get_logger())
        ns = self.cfg["robot"]["namespace"]
        self.status_pub = self.create_publisher(String, self.cfg["status_topic"], 10)
        self.marker_pub = self.create_publisher(MarkerArray, self.cfg["markers_topic"], 1)
        self.display_pub = self.create_publisher(DisplayTrajectory, f"/{ns}/display_planned_path" if ns
                                                 else "/display_planned_path", 1)
        self.busy = threading.Lock()
        self.items, self.states, self.gripper_width = [], {}, self.cfg["gripper_model"]["open_width_mm"]
        self.layout, self.tallest, self.failed = None, 0.0, set()
        self.use_shelf = bool(self.cfg["shelf"]["enabled"])
        self.trajectories = []
        self.create_service(ExecutePackingPlan, "/execute_packing_plan", self.on_execute, callback_group=group)
        self.get_logger().info(
            f"packing_executor ready: backend={self.cfg['backend']} dry_run={self.dry_run} "
            f"gripper={'none (dry run)' if self.gripper is None else type(self.gripper).__name__}")

    # ------------------------------------------------------------ 보고

    def report(self, record, item, step, ok, message=""):
        entry = {"step": step, "ok": bool(ok), "message": message}
        if record is not None:
            record["steps"].append(entry)
        msg = {"sequence": item.sequence if item else None, "item_id": item.item_id if item else None, **entry}
        self.status_pub.publish(String(data=json.dumps(msg, ensure_ascii=False)))
        text = f"[{msg['sequence']} {msg['item_id']}] {step}: {'ok' if ok else 'FAILED'} {message}"
        if ok:  # rclpy는 한 호출 위치에서 로그 레벨을 바꿀 수 없어 나눠 씁니다
            self.get_logger().info(text)
        else:
            self.get_logger().error(text)

    def publish_markers(self):
        self.marker_pub.publish(build_markers(self.items, self.cfg, self.get_clock().now().to_msg(), self.states,
                                              self.gripper_width, self.layout, self.failed))

    def set_gripper_shape(self, width_mm):
        """그리퍼 모양(Planning Scene + 화면)을 width_mm 벌림으로 바꿉니다."""
        self.gripper_width = width_mm
        ok, msg = self.scene.set_gripper_width(width_mm) if self.scene is not None else (True, "")
        self.publish_markers()
        return ok, f"{width_mm:.1f} mm {msg}".strip()

    def gripper_width_after(self, commanded_mm):
        """동작 후 그리퍼 폭: 실제 그리퍼가 연결돼 있으면 RG.get_width 측정값, 아니면 명령 폭."""
        if self.gripper is None:
            return commanded_mm
        measured = self.gripper.width()
        return commanded_mm if measured is None else measured

    # ------------------------------------------------------------ 서비스

    def on_execute(self, request, response):
        if not self.busy.acquire(blocking=False):
            response.success, response.message = False, "another plan is being executed"
            return response
        try:
            success, message, results = self.execute(request.plan_json)
        except Exception as e:  # 예상하지 못한 오류에도 로봇을 멈추고 응답합니다
            self.backend.stop()
            self.get_logger().error(f"execution aborted: {e!r}")
            success, message, results = False, f"aborted: {e}", []
        finally:
            self.busy.release()
        response.success, response.message = success, message
        response.results_json = json.dumps(results, ensure_ascii=False)
        return response

    def execute(self, plan_json):
        try:
            plan = g.parse_plan(plan_json)
        except g.PlanError as e:
            self.report(None, None, "validate", False, str(e))
            return False, f"invalid plan: {e}", []
        errors = g.validate_plan(plan, self.cfg)
        if errors:
            self.report(None, None, "validate", False, "; ".join(errors))
            return False, "plan rejected: " + "; ".join(errors), []
        self.layout, self.failed = None, set()
        if self.use_shelf:
            try:
                self.layout = shelf_geometry.shelf_layout(plan.items, self.cfg)
            except ValueError as e:
                self.report(None, None, "validate", False, f"shelf: {e}")
                return False, f"plan rejected: shelf: {e}", []
            self.tallest = max(g.rotated_dims(it)[2] for it in plan.items)
        self.report(None, None, "validate", True, f"{len(plan.items)} items")

        start = "shelf" if self.use_shelf else "planned"
        self.items, self.states = plan.items, {it.item_id: start for it in plan.items}
        self.gripper_width = self.cfg["gripper_model"]["open_width_mm"]
        self.publish_markers()
        if not self.backend.wait_ready(READY_TIMEOUT_S):
            self.report(None, None, "connect", False, "robot backend is not available")
            return False, "robot backend (move_group / DRL services) is not available", []
        if self.scene is not None:
            if not self.scene.wait_ready(READY_TIMEOUT_S):
                return False, "planning scene services are not available", []
            ok, msg = self.scene.reset(self.gripper_width)  # 봉투·그리퍼만 (선반 상품은 홈으로 간 뒤에)
            self.report(None, None, "scene_reset", ok, msg)
            if not ok:
                return False, f"scene reset failed: {msg}", []
        self.backend.reset_start()
        home = self.cfg["motion"].get("home_joints_deg")
        if home:  # 이전 실행이 멈춘 자리(예: 선반 앞)에서 시작하면 다시 넣는 선반 상품과 겹칠 수 있어 먼저 홈으로
            ok, msg = self.backend.move_joints(home)
            self.report(None, None, "move_home", ok, msg)
            if not ok:
                return False, f"move home failed: {msg}", []
        if self.scene is not None and self.use_shelf:
            ok, msg = self.scene.add_shelf([(it, self.layout[it.item_id]) for it in plan.items])
            self.report(None, None, "shelf_items", ok, msg)
            if not ok:
                return False, f"adding shelf items failed: {msg}", []

        results = []
        for item in plan.items:
            record = {"sequence": item.sequence, "item_id": item.item_id, "ok": False, "steps": []}
            results.append(record)
            ok, message = self.pack_item(item, record)
            record["ok"] = ok
            if not ok:
                self.failed.add(item.item_id)
            self.publish_markers()
            if not ok:
                return False, f"stopped at #{item.sequence} {item.item_id}: {message}", results
        mode = "planned (dry run)" if self.dry_run else "packed"
        self.report(None, None, "done", True, f"{len(results)} items {mode}")
        return True, f"{len(results)} items {mode}", results

    # ------------------------------------------------------------ 상품 하나

    def step(self, record, item, name, call):
        start = time.monotonic()
        ok, message = call()
        self.report(record, item, name, ok, f"{message} ({time.monotonic() - start:.2f} s)")
        if isinstance(self.backend, MoveItBackend) and name.startswith("move") and ok:
            self.trajectories.append(self.backend.last_trajectory)
        if not ok:
            raise StepFailed(f"{name}: {message}")

    def pack_item(self, item, record):
        # 로봇에 보내는 목표 = 잡은 폭에서 손가락 끝이 계획 위치에 오도록 보정한 컨트롤러 TCP (geometry.motion_targets)
        above, place = g.motion_targets(item, self.cfg)
        closed, release = g.closed_width(item, self.cfg), g.release_width(item, self.cfg)
        self.trajectories = []
        self.lowered_at_shelf = None  # 선반에서 집으려고 내려간 동안: 복귀할 pick_above
        moved_down = False  # place 쪽으로 내려간 뒤 그리퍼를 열기 전
        pick_above = None
        try:
            if self.use_shelf:
                pick_above = self.pick_from_shelf(item, record, closed)
            else:
                self.step(record, item, "pick", lambda: self.pick_item(item, closed))
                self.step(record, item, "gripper_closed",
                          lambda: self.set_gripper_shape(self.gripper_width_after(closed)))
                if self.scene is not None:
                    self.step(record, item, "attach", lambda: self.scene.attach_item(item))
                self.states[item.item_id] = "held"
                self.publish_markers()
            self.step(record, item, "move_above", lambda: self.backend.move_free(above.position, above.quat_xyzw))
            moved_down = True
            self.step(record, item, "move_place", lambda: self.backend.move_linear(place.position, place.quat_xyzw))
            self.step(record, item, "open_gripper", lambda: self.open_gripper(release))
            moved_down = False  # 놓았으므로 실패해도 그리퍼는 이미 열림
            self.step(record, item, "gripper_open", lambda: self.set_gripper_shape(self.gripper_width_after(release)))
            if self.scene is not None:
                self.step(record, item, "detach", lambda: self.scene.place_item(item))
            self.states[item.item_id] = "placed"
            self.publish_markers()
            self.step(record, item, "retreat", lambda: self.backend.move_linear(above.position, above.quat_xyzw))
            return True, ""
        except StepFailed as e:  # 각 동작은 끝난 뒤에만 결과가 오므로 여기서는 이미 멈춘 상태
            if self.lowered_at_shelf is not None:  # 선반에서 집다가 실패: 선반 위로 직선 복귀
                target = self.lowered_at_shelf
                ok, msg = self.backend.move_linear(target.position, target.quat_xyzw)
                self.report(record, item, "recover_shelf_above", ok, msg)
            if moved_down:  # place로 내려가는 중·후 실패: 그리퍼를 연 적 없이 above로 올라옵니다
                ok, msg = self.backend.move_linear(above.position, above.quat_xyzw)
                self.report(record, item, "recover_above", ok, msg)
            return False, str(e)
        finally:
            self.publish_trajectories()

    def publish_trajectories(self):
        if not self.trajectories or not isinstance(self.backend, MoveItBackend):
            return
        msg = DisplayTrajectory(trajectory=[t for t in self.trajectories if t is not None])
        self.display_pub.publish(msg)

    def pick_from_shelf(self, item, record, closed_width_mm):
        """선반 위 상품을 집습니다. 위 잡기: pick 위 (자유) → pick (직선) → 닫기 → attach → 위로 (직선).
        옆 잡기(원통 캔): 캔 앞 pregrasp (자유, 그리퍼 수평) → pick (직선, 수평으로 다가감) → 닫기 → attach → 위로 (직선).
        TODO: 실제 상품 위치는 /get_grasp_positions(vision_project/detection.py)로 바꿔야 합니다.
        지금은 선반 배치(shelf.shelf_layout)대로 놓여 있다고 가정합니다."""
        pre, pick, lifted = shelf_geometry.pick_motion_targets(item, self.cfg, self.layout[item.item_id], self.tallest)
        pregrasp = g.release_width(item, self.cfg)  # 집기 전 벌림 = 놓을 때와 같은 폭 (상품 폭 + release_margin_mm)
        if self.gripper_width < pregrasp - 0.5:  # 앞 상품을 놓은 폭이 이 상품보다 좁으면 먼저 벌림
            self.step(record, item, "open_for_pick", lambda: self.open_gripper(pregrasp))
            self.step(record, item, "gripper_open", lambda: self.set_gripper_shape(self.gripper_width_after(pregrasp)))
        side = g.is_side_grip(item, self.cfg)
        self.step(record, item, "move_pregrasp" if side else "move_pick_above",
                  lambda: self.backend.move_free(pre.position, pre.quat_xyzw))
        self.lowered_at_shelf = pre
        self.step(record, item, "move_pick", lambda: self.backend.move_linear(pick.position, pick.quat_xyzw))
        self.step(record, item, "close_gripper", lambda: self.close_gripper(closed_width_mm))
        self.step(record, item, "gripper_closed", lambda: self.set_gripper_shape(self.gripper_width_after(closed_width_mm)))
        if self.scene is not None:
            self.step(record, item, "attach", lambda: self.scene.pick_from_shelf(item))
        self.states[item.item_id] = "held"
        self.publish_markers()
        self.lowered_at_shelf = lifted  # 잡은 뒤 실패하면 위로 올라옴
        self.step(record, item, "lift", lambda: self.backend.move_linear(lifted.position, lifted.quat_xyzw))
        self.lowered_at_shelf = None
        return lifted

    def close_gripper(self, width_mm):
        """잡기: RG2를 상품 폭으로 닫습니다 (힘 gripper.grip_force, 닿으면 멈춤)."""
        if self.dry_run:
            return True, "skipped (dry run)"
        return self.gripper.close(width_mm)

    def pick_item(self, item, closed_width_mm):
        """TODO: /get_grasp_positions(vision_project/detection.py)와 vision_project/pick.py의 집기 로직을 연결하고,
        잡을 때 RG2 명령 폭으로 closed_width_mm(= 상품 폭 - squeeze)을 씁니다. 지금은 이미 잡은 상태라고 가정합니다."""
        return True, f"stub: assumed already grasped at {closed_width_mm:.1f} mm"

    def open_gripper(self, release_width_mm):
        """놓기: release_margin_mm이 null이면 RG.open_gripper(최대), 아니면 RG.move_gripper(release_width_mm)."""
        if self.dry_run:
            return True, "skipped (dry run)"
        if self.cfg["gripper_model"]["release_margin_mm"] is None:
            return self.gripper.open()
        return self.gripper.move(release_width_mm)


def main():
    rclpy.init()
    node = PackingExecutor()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        node.backend.stop()
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
