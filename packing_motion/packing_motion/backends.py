"""로봇 실행 방식 2개(같은 인터페이스)와 그리퍼.

공통 인터페이스 (모든 자세는 TCP = 손가락 끝, base 좌표 m + quat xyzw, 반환은 (ok, message))
- move_free(position, quat): 자유 이동 (MoveIt: 충돌 회피 계획)
- move_linear(position, quat): 직선 이동 (MoveIt: Cartesian path, 계획 비율 < cartesian_min_fraction이면 실패)
- current_pose() -> (position, quat): 현재(dry_run이면 마지막으로 계획한 끝) TCP 자세
- stop(): 진행 중인 동작 정지
동작은 하나씩만 보내고, 끝난 것을 확인한 뒤에 다음 명령을 보냅니다. 한 노드에서 두 백엔드를 함께 쓰지 않습니다.
"""

import math
import threading
import time

from moveit_msgs.action import ExecuteTrajectory, MoveGroup
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import PoseStamped
from moveit_msgs.msg import (Constraints, JointConstraint, MotionPlanRequest, MoveItErrorCodes, OrientationConstraint,
                             PositionConstraint, PositionIKRequest, RobotState)
from moveit_msgs.srv import GetCartesianPath, GetPositionFK, GetPositionIK
from rclpy.action import ActionClient
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive

from packing_motion import geometry as g
from packing_motion.ros_util import pose_msg, pose_tuple, wait_future

ERROR_NAMES = {v: k for k, v in vars(MoveItErrorCodes).items() if k.isupper() and isinstance(v, int)}


def error_name(code):
    return ERROR_NAMES.get(code, str(code))


def _prefix(cfg):
    ns = cfg["robot"]["namespace"]
    return f"/{ns}" if ns else ""


class MoveItBackend:
    """move_group(dsr_bringup2_moveit.launch.py가 띄운 것)를 moveit_msgs로 직접 호출합니다.
    계획(MoveGroup plan_only / compute_cartesian_path) → dry_run이 아니면 ExecuteTrajectory로 실행.
    dry_run일 때는 앞 계획의 끝 관절값을 다음 계획의 시작 상태로 이어 붙입니다."""

    def __init__(self, node, cfg, dry_run, callback_group=None):
        self.node, self.cfg, self.dry_run = node, cfg, dry_run
        robot, motion = cfg["robot"], cfg["motion"]
        prefix = _prefix(cfg)
        self.group, self.base, self.ee = robot["planning_group"], robot["base_frame"], robot["ee_link"]
        self.timeout = motion["action_timeout_s"]
        self.move_group = ActionClient(node, MoveGroup, f"{prefix}/move_action", callback_group=callback_group)
        self.execute = ActionClient(node, ExecuteTrajectory, f"{prefix}/execute_trajectory",
                                    callback_group=callback_group)
        self.cartesian = node.create_client(GetCartesianPath, f"{prefix}/compute_cartesian_path",
                                            callback_group=callback_group)
        self.fk = node.create_client(GetPositionFK, f"{prefix}/compute_fk", callback_group=callback_group)
        self.ik = node.create_client(GetPositionIK, f"{prefix}/compute_ik", callback_group=callback_group)
        self.joint_state = {}
        node.create_subscription(JointState, f"{prefix}/joint_states", self._on_joint_state, 10,
                                 callback_group=callback_group)
        self.start_joints = None   # dry_run: (names, positions) 마지막 계획의 끝. None이면 현재 상태
        self.known_joints = None   # 마지막 궤적의 끝 관절값 (IK 해 고르기 기준)
        self.active_goal = None
        self.lock = threading.Lock()
        self.last_trajectory = None

    def wait_ready(self, timeout_s):
        servers = [self.move_group.wait_for_server(timeout_sec=timeout_s),
                   self.cartesian.wait_for_service(timeout_sec=timeout_s),
                   self.fk.wait_for_service(timeout_sec=timeout_s),
                   self.ik.wait_for_service(timeout_sec=timeout_s)]
        if not self.dry_run:
            servers.append(self.execute.wait_for_server(timeout_sec=timeout_s))
        return all(servers)

    def reset_start(self):
        """dry_run 연속 계획을 현재 로봇 상태부터 다시 시작합니다."""
        self.start_joints = None
        self.known_joints = None

    # ------------------------------------------------------------ 내부

    def _on_joint_state(self, msg):
        self.joint_state = dict(zip(msg.name, msg.position))

    def _wait_settled(self, names, target):
        """실행이 끝났다고 보고된 뒤에도 관절이 목표로 수렴할 때까지 기다립니다. 다음 궤적의 시작점이 현재 상태와
        move_group의 allowed_start_tolerance(0.01 rad) 안에 들어야 실행됩니다. (ok, 최대 오차 deg)."""
        motion = self.cfg["motion"]
        tol = math.radians(motion["settle_tolerance_deg"])
        deadline = time.monotonic() + motion["settle_timeout_s"]
        while True:
            state = self.joint_state
            error = max((abs(state[n] - p) for n, p in zip(names, target) if n in state), default=math.inf)
            if error <= tol:
                return True, math.degrees(error)
            if time.monotonic() > deadline:
                return False, math.degrees(error)
            time.sleep(0.02)

    def _start_state(self):
        state = RobotState(is_diff=True)
        if self.start_joints is not None:
            state.joint_state.name, state.joint_state.position = self.start_joints
        return state

    def _ee_pose(self, position, quat):
        return pose_msg(*g.ee_pose_for_tcp(position, quat, self.cfg))

    def _goal_constraints(self, ee_pose):
        motion = self.cfg["motion"]
        pos = PositionConstraint(link_name=self.ee, weight=1.0)
        pos.header.frame_id = self.base
        pos.constraint_region.primitives = [SolidPrimitive(
            type=SolidPrimitive.SPHERE, dimensions=[motion["position_tolerance_mm"] / 1000.0])]
        pos.constraint_region.primitive_poses = [pose_msg(pose_tuple(ee_pose)[0], (0.0, 0.0, 0.0, 1.0))]
        tol = math.radians(motion["orientation_tolerance_deg"])
        ori = OrientationConstraint(link_name=self.ee, orientation=ee_pose.orientation, weight=1.0,
                                    absolute_x_axis_tolerance=tol, absolute_y_axis_tolerance=tol,
                                    absolute_z_axis_tolerance=tol)
        ori.header.frame_id = self.base
        return Constraints(position_constraints=[pos], orientation_constraints=[ori])

    def _seed_state(self, joints_rad):
        seed = RobotState(is_diff=True)
        seed.joint_state.name = [f"joint_{i + 1}" for i in range(len(joints_rad))]
        seed.joint_state.position = list(joints_rad)
        return seed

    def _ik_constraints(self, ee_pose):
        """충돌 없는 IK 해 → 관절 목표. 시드 = 시작 상태 + 목표 방향을 바라보는 자세 + motion.ik_seeds_deg.
        고르는 순서: (1) 팔이 목표 쪽을 바라보는 해 (joint_1이 link_6 목표 방위각에서 90° 이내, 뒤로 넘긴 자세 제외)
        (2) 그중 마지막으로 알던 관절값에 가장 가까운 해. OMPL이 IK 해를 무작위로 골라 팔이 뒤집히거나,
        뒤로 넘긴 자세로 수평 접근하다 팔뚝이 선반에 닿는 일을 막습니다. 모두 실패하면 None (자세 목표로 계획)."""
        motion = self.cfg["motion"]
        target = PoseStamped(pose=ee_pose)
        target.header.frame_id = self.base
        timeout = motion["ik_timeout_s"]
        azimuth = math.atan2(ee_pose.position.y, ee_pose.position.x)
        facing_seeds = [[math.degrees(azimuth), 0.0, 90.0, 0.0, 90.0, 0.0],
                        [math.degrees(azimuth), -20.0, 110.0, 0.0, 0.0, 0.0]]
        seeds = [self._start_state()] + [self._seed_state([math.radians(v) for v in js])
                                         for js in facing_seeds + list(motion.get("ik_seeds_deg") or [])]
        reference = self.known_joints
        solutions = []
        for seed in seeds:
            request = GetPositionIK.Request(ik_request=PositionIKRequest(
                group_name=self.group, robot_state=seed, avoid_collisions=True, ik_link_name=self.ee,
                pose_stamped=target, timeout=Duration(sec=int(timeout), nanosec=int((timeout % 1) * 1e9))))
            result = wait_future(self.ik.call_async(request), self.timeout)
            if result is None or result.error_code.val != MoveItErrorCodes.SUCCESS:
                continue
            state = result.solution.joint_state
            joints = {n: p for n, p in zip(state.name, state.position) if n.startswith("joint_")}
            turn = math.atan2(math.sin(joints["joint_1"] - azimuth), math.cos(joints["joint_1"] - azimuth))
            facing = abs(turn) <= math.pi / 2
            distance = (max(abs(joints[n] - p) for n, p in zip(*reference) if n in joints)
                        if reference is not None else len(solutions))  # 기준이 없으면 시드 순서
            solutions.append((not facing, distance, joints))
        if not solutions:
            return None
        _, _, joints = min(solutions, key=lambda s: (s[0], s[1]))
        tol = math.radians(motion["joint_tolerance_deg"])
        return Constraints(joint_constraints=[
            JointConstraint(joint_name=n, position=p, tolerance_above=tol, tolerance_below=tol, weight=1.0)
            for n, p in sorted(joints.items())])

    def _send_goal(self, client, goal):
        """액션 목표를 보내고 결과를 기다립니다. (result 또는 None, message)."""
        handle = wait_future(client.send_goal_async(goal), self.timeout)
        if handle is None:
            return None, "action goal was not answered"
        if not handle.accepted:
            return None, "action goal was rejected"
        self.active_goal = handle
        try:
            wrapped = wait_future(handle.get_result_async(), self.timeout)
        finally:
            self.active_goal = None
        if wrapped is None:
            handle.cancel_goal_async()
            return None, f"action did not finish within {self.timeout:.0f} s (cancelled)"
        return wrapped.result, ""

    def _run(self, trajectory):
        """계획한 궤적을 실행(dry_run이 아니면)하고 다음 시작 상태를 정합니다."""
        self.last_trajectory = trajectory
        points = trajectory.joint_trajectory.points
        if points:
            self.known_joints = (list(trajectory.joint_trajectory.joint_names), list(points[-1].positions))
        if self.dry_run:
            if points:
                self.start_joints = self.known_joints
            return True, f"planned {len(points)} points (dry run)"
        result, msg = self._send_goal(self.execute, ExecuteTrajectory.Goal(trajectory=trajectory))
        if result is None:
            return False, f"execute: {msg}"
        if result.error_code.val != MoveItErrorCodes.SUCCESS:
            return False, f"execute failed: {error_name(result.error_code.val)}"
        if not points:
            return True, "executed 0 points"
        settled, error = self._wait_settled(trajectory.joint_trajectory.joint_names, points[-1].positions)
        if not settled:
            return False, (f"joints did not settle within {self.cfg['motion']['settle_timeout_s']:.1f} s "
                           f"(max error {error:.2f} deg)")
        return True, f"executed {len(points)} points, settled ({error:.2f} deg)"

    # ------------------------------------------------------------ 인터페이스

    def move_free(self, position, quat):
        with self.lock:
            motion = self.cfg["motion"]
            request = MotionPlanRequest(group_name=self.group, start_state=self._start_state(),
                                        num_planning_attempts=int(motion["planning_attempts"]),
                                        allowed_planning_time=float(motion["planning_time_s"]),
                                        max_velocity_scaling_factor=float(motion["velocity_scale"]),
                                        max_acceleration_scaling_factor=float(motion["acceleration_scale"]),
                                        planner_id=str(motion.get("planner_id") or ""))
            ee_pose = self._ee_pose(position, quat)
            joint_goal = self._ik_constraints(ee_pose)
            request.goal_constraints = [joint_goal or self._goal_constraints(ee_pose)]
            goal = MoveGroup.Goal(request=request)
            goal.planning_options.plan_only = True
            goal.planning_options.planning_scene_diff.is_diff = True
            goal.planning_options.planning_scene_diff.robot_state.is_diff = True
            result, msg = self._send_goal(self.move_group, goal)
            if result is None:
                return False, f"plan: {msg}"
            if result.error_code.val != MoveItErrorCodes.SUCCESS:
                return False, f"plan failed: {error_name(result.error_code.val)}"
            ok, msg = self._run(result.planned_trajectory)
            goal_kind = "IK joint goal" if joint_goal else "pose goal (IK seed failed)"
            return ok, f"{msg} in {result.planning_time:.2f} s, {goal_kind}"

    def move_joints(self, joints_deg):
        """관절 목표로 자유 이동 (시작할 때 홈 자세로)."""
        with self.lock:
            motion = self.cfg["motion"]
            tol = math.radians(motion["joint_tolerance_deg"])
            request = MotionPlanRequest(group_name=self.group, start_state=self._start_state(),
                                        num_planning_attempts=int(motion["planning_attempts"]),
                                        allowed_planning_time=float(motion["planning_time_s"]),
                                        max_velocity_scaling_factor=float(motion["velocity_scale"]),
                                        max_acceleration_scaling_factor=float(motion["acceleration_scale"]),
                                        planner_id=str(motion.get("planner_id") or ""))
            request.goal_constraints = [Constraints(joint_constraints=[
                JointConstraint(joint_name=f"joint_{i + 1}", position=math.radians(v), tolerance_above=tol,
                                tolerance_below=tol, weight=1.0) for i, v in enumerate(joints_deg)])]
            goal = MoveGroup.Goal(request=request)
            goal.planning_options.plan_only = True
            goal.planning_options.planning_scene_diff.is_diff = True
            goal.planning_options.planning_scene_diff.robot_state.is_diff = True
            result, msg = self._send_goal(self.move_group, goal)
            if result is None:
                return False, f"plan: {msg}"
            if result.error_code.val != MoveItErrorCodes.SUCCESS:
                return False, f"plan failed: {error_name(result.error_code.val)}"
            return self._run(result.planned_trajectory)

    def move_linear(self, position, quat):
        with self.lock:
            motion = self.cfg["motion"]
            request = GetCartesianPath.Request(group_name=self.group, link_name=self.ee,
                                               start_state=self._start_state(),
                                               waypoints=[self._ee_pose(position, quat)],
                                               max_step=motion["cartesian_step_mm"] / 1000.0,
                                               jump_threshold=0.0, avoid_collisions=True,
                                               max_velocity_scaling_factor=float(motion["velocity_scale"]),
                                               max_acceleration_scaling_factor=float(motion["acceleration_scale"]))
            request.header.frame_id = self.base
            result = wait_future(self.cartesian.call_async(request), self.timeout)
            if result is None:
                return False, "compute_cartesian_path timed out"
            need = motion["cartesian_min_fraction"]
            if result.error_code.val != MoveItErrorCodes.SUCCESS or result.fraction < need:
                return False, (f"cartesian path {result.fraction * 100:.0f}% (need {need * 100:.0f}%), "
                               f"{error_name(result.error_code.val)}")
            ok, msg = self._run(result.solution)
            return ok, f"{msg}, cartesian {result.fraction * 100:.0f}%"

    def current_pose(self):
        """시작 상태(dry_run이면 마지막 계획 끝)의 TCP 자세. FK 실패 시 None."""
        request = GetPositionFK.Request(fk_link_names=[self.ee], robot_state=self._start_state())
        request.header.frame_id = self.base
        result = wait_future(self.fk.call_async(request), self.timeout)
        if result is None or result.error_code.val != MoveItErrorCodes.SUCCESS or not result.pose_stamped:
            return None
        return g.tcp_pose_for_ee(*pose_tuple(result.pose_stamped[0].pose), self.cfg)

    def stop(self):
        handle = self.active_goal
        if handle is not None:
            handle.cancel_goal_async()


class DrlBackend:
    """DSR_ROBOT2(DRL) movel로 같은 동작을 합니다. 충돌 회피 계획은 없고 직선 이동만 합니다 (MoveIt을 못 쓸 때 대안).
    posx는 컨트롤러에 설정된 TCP 기준이므로, 컨트롤러 TCP가 grip.tcp_offset_mm과 같아야 합니다.
    DSR_ROBOT2는 import할 때 DR_init의 노드를 쓰고 그 노드를 직접 spin하므로, executor에 넣지 않는 전용 노드를 씁니다."""

    def __init__(self, node, cfg, dry_run, callback_group=None):
        import rclpy
        from dsr_msgs2.srv import MoveStop

        self.node, self.cfg, self.dry_run = node, cfg, dry_run
        robot = cfg["robot"]
        self.stop_client = node.create_client(MoveStop, f"{_prefix(cfg)}/dsr_controller2/motion/move_stop",
                                              callback_group=callback_group)
        self.MoveStop = MoveStop
        self.commanded = None  # dry_run 마지막 목표
        self.lock = threading.Lock()
        self.dr = None
        if dry_run:
            return
        import DR_init
        DR_init.__dsr__id, DR_init.__dsr__model = robot["namespace"], robot["model"]
        DR_init.__dsr__node = rclpy.create_node("packing_motion_dsr", namespace=robot["namespace"])
        import DSR_ROBOT2  # noqa: E402  (DR_init 설정 뒤에 import해야 함)
        self.dr = DSR_ROBOT2

    def wait_ready(self, timeout_s):
        return self.dry_run or self.stop_client.wait_for_service(timeout_sec=timeout_s)

    def reset_start(self):
        self.commanded = None

    def _movel(self, position, quat):
        with self.lock:
            posx = g.to_posx(position, quat)
            text = "[" + ", ".join(f"{v:.1f}" for v in posx) + "]"
            if self.dry_run:
                self.commanded = (position, quat)
                return True, f"movel {text} (dry run, not sent)"
            drl = self.cfg["drl"]
            try:
                ret = self.dr.movel(posx, vel=drl["velocity_mm_s"], acc=drl["acceleration_mm_s2"])
                self.dr.mwait()
            except Exception as e:  # DR_Error 등
                return False, f"movel {text} failed: {e}"
            if ret is not None and ret < 0:
                return False, f"movel {text} returned {ret}"
            return True, f"movel {text}"

    def move_free(self, position, quat):
        return self._movel(position, quat)

    def move_joints(self, joints_deg):
        with self.lock:
            if self.dry_run:
                return True, f"movej {joints_deg} (dry run, not sent)"
            drl = self.cfg["drl"]
            try:
                self.dr.movej([float(v) for v in joints_deg], vel=drl["joint_velocity_deg_s"], acc=drl["joint_acceleration_deg_s2"])
                self.dr.mwait()
            except Exception as e:
                return False, f"movej {joints_deg} failed: {e}"
            return True, f"movej {joints_deg}"

    def move_linear(self, position, quat):
        return self._movel(position, quat)

    def current_pose(self):
        if self.dry_run:
            return self.commanded
        posx, _ = self.dr.get_current_posx()
        return g.from_posx(posx)

    def stop(self):
        request = self.MoveStop.Request(stop_mode=1)  # DR_QSTOP (Stop Category 2)
        self.stop_client.call_async(request)


def make_backend(node, cfg, dry_run, callback_group=None):
    name = cfg["backend"]
    if name == "moveit":
        return MoveItBackend(node, cfg, dry_run, callback_group)
    if name == "drl":
        return DrlBackend(node, cfg, dry_run, callback_group)
    raise ValueError(f'backend must be "moveit" or "drl", got {name!r}')


# ---------------------------------------------------------------- 그리퍼

class MockGripper:
    """Modbus 없이 대기만 합니다 (가상 로봇용). width()는 측정값이 없으므로 None (명령 폭을 씀)."""

    def __init__(self, cfg, logger):
        self.delay, self.logger = cfg["gripper"]["mock_delay_s"], logger

    def open(self):
        time.sleep(self.delay)
        self.logger.info("[mock gripper] opened")
        return True, "mock gripper opened"

    def move(self, width_mm):
        time.sleep(self.delay)
        self.logger.info(f"[mock gripper] moved to {width_mm:.1f} mm")
        return True, f"mock gripper moved to {width_mm:.1f} mm"

    def close(self, width_mm):
        time.sleep(self.delay)
        self.logger.info(f"[mock gripper] closed on {width_mm:.1f} mm")
        return True, f"mock gripper closed on {width_mm:.1f} mm"

    def width(self):
        return None


class RgGripper:
    """vision_project.onrobot.RG (Modbus TCP)를 그대로 씁니다. 열고 나서 동작이 끝날 때까지 기다립니다."""

    def __init__(self, cfg, logger):
        from vision_project.onrobot import RG

        gc = cfg["gripper"]
        self.cfg, self.logger = gc, logger
        self.rg = RG(gc["name"], gc["ip"], str(gc["port"]))

    def wait(self):
        deadline = time.monotonic() + self.cfg["timeout_s"]
        time.sleep(self.cfg["poll_s"])  # 명령이 반영될 시간
        while True:
            status = self.rg.get_status()  # [동작 중, 잡힘, S1 눌림, S1 작동, S2 눌림, S2 작동, 안전 오류]
            if status[3] or status[5]:
                return False, "gripper safety circuit is activated"
            if not status[0]:
                return True, f"gripper width {self.rg.get_width():.1f} mm"
            if time.monotonic() > deadline:
                return False, f"gripper did not finish within {self.cfg['timeout_s']:.0f} s"
            time.sleep(self.cfg["poll_s"])

    def open(self):
        try:
            self.rg.open_gripper(force_val=int(self.cfg["open_force"]))
            return self.wait()
        except Exception as e:  # ConnectionError 등
            return False, f"gripper open failed: {e}"

    def move(self, width_mm):
        try:
            self.rg.move_gripper(int(round(width_mm * 10)), force_val=int(self.cfg["open_force"]))  # 0.1 mm 단위
            return self.wait()
        except Exception as e:
            return False, f"gripper move failed: {e}"

    def close(self, width_mm):
        """상품 폭으로 닫습니다. RG2는 상품에 닿으면 grip_force로 멈춥니다 (잡힘 상태는 get_status[1])."""
        try:
            target = max(0.0, width_mm - self.cfg["close_overtravel_mm"])  # 닿아서 멈추도록 조금 더 좁게 명령
            self.rg.move_gripper(int(round(target * 10)), force_val=int(self.cfg["grip_force"]))
            ok, msg = self.wait()
            if ok and not self.rg.get_status()[1]:
                return False, f"no grip detected at {width_mm:.1f} mm ({msg})"
            return ok, msg
        except Exception as e:
            return False, f"gripper close failed: {e}"

    def width(self):
        """RG.get_width 측정 폭 (mm). 읽지 못하면 None."""
        try:
            return float(self.rg.get_width())
        except Exception:
            return None


def make_gripper(cfg, logger):
    return MockGripper(cfg, logger) if cfg["gripper"]["mock"] else RgGripper(cfg, logger)
