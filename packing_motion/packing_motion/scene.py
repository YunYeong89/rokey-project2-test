"""MoveIt Planning Scene 관리: 봉투 바닥·벽, 그리퍼 상자, 잡은 상품 붙이기/떼기, 놓은 상품.

물체 이름
- bag_floor, bag_wall_*: 봉투 용기 (world)
- rg2_gripper: ee_link에 붙인 그리퍼 몸통 상자 (MoveIt 모델에 그리퍼가 없으므로)
- held_<item_id>: 잡고 있는 상품 (ee_link에 붙임)
- placed_<item_id>: 놓은 상품 (world)
"""

from moveit_msgs.msg import AttachedCollisionObject, CollisionObject, PlanningScene, PlanningSceneComponents
from moveit_msgs.srv import ApplyPlanningScene, GetPlanningScene
from shape_msgs.msg import SolidPrimitive

from packing_motion import geometry as g
from packing_motion.ros_util import pose_msg, wait_future

BAG_PREFIX, HELD_PREFIX, PLACED_PREFIX = "bag_", "held_", "placed_"
GRIPPER_ID = "rg2_gripper"
IDENTITY = ((0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0))


def box_object(object_id, frame_id, size, position, quat, operation=CollisionObject.ADD):
    obj = CollisionObject()
    obj.header.frame_id = frame_id
    obj.id = object_id
    obj.operation = operation
    if operation == CollisionObject.ADD:
        obj.pose = pose_msg(position, quat)
        box = SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[float(v) for v in size])
        obj.primitives = [box]
        obj.primitive_poses = [pose_msg(*IDENTITY)]
    return obj


class PlanningSceneManager:
    def __init__(self, node, cfg, callback_group=None):
        self.node, self.cfg = node, cfg
        ns = cfg["robot"]["namespace"]
        prefix = f"/{ns}" if ns else ""
        self.base = cfg["robot"]["base_frame"]
        self.ee = cfg["robot"]["ee_link"]
        self.timeout = cfg["motion"]["action_timeout_s"]
        self.apply_client = node.create_client(ApplyPlanningScene, f"{prefix}/apply_planning_scene",
                                               callback_group=callback_group)
        self.get_client = node.create_client(GetPlanningScene, f"{prefix}/get_planning_scene",
                                             callback_group=callback_group)

    def wait_ready(self, timeout_s):
        return self.apply_client.wait_for_service(timeout_sec=timeout_s) and \
            self.get_client.wait_for_service(timeout_sec=timeout_s)

    # ------------------------------------------------------------ 기본 호출

    def apply(self, world=(), attached=()):
        """diff 적용. (ok, message)."""
        scene = PlanningScene(is_diff=True)
        scene.robot_state.is_diff = True
        scene.world.collision_objects = list(world)
        scene.robot_state.attached_collision_objects = list(attached)
        result = wait_future(self.apply_client.call_async(ApplyPlanningScene.Request(scene=scene)), self.timeout)
        if result is None:
            return False, "apply_planning_scene timed out"
        return bool(result.success), "" if result.success else "apply_planning_scene failed"

    def current_objects(self):
        """(world 물체 이름 목록, 붙어 있는 물체 이름 목록)."""
        components = PlanningSceneComponents(
            components=PlanningSceneComponents.WORLD_OBJECT_NAMES | PlanningSceneComponents.ROBOT_STATE_ATTACHED_OBJECTS)
        result = wait_future(self.get_client.call_async(GetPlanningScene.Request(components=components)), self.timeout)
        if result is None:
            raise RuntimeError("get_planning_scene timed out")
        world = [o.id for o in result.scene.world.collision_objects]
        attached = [a.object.id for a in result.scene.robot_state.attached_collision_objects]
        return world, attached

    def _attached(self, object_id, obj):
        att = AttachedCollisionObject(link_name=self.ee, object=obj)
        att.touch_links = [self.ee]
        return att

    # ------------------------------------------------------------ 실행 단위

    def reset(self):
        """이전 실행의 held_*, placed_*, 봉투, 그리퍼를 지우고 봉투·그리퍼를 다시 넣습니다."""
        world, attached = self.current_objects()
        ours = lambda name: name.startswith((BAG_PREFIX, HELD_PREFIX, PLACED_PREFIX)) or name == GRIPPER_ID
        detach = [self._attached(n, box_object(n, self.ee, None, None, None, CollisionObject.REMOVE))
                  for n in attached if ours(n)]
        if detach:  # 떼면 world로 돌아가므로 먼저 떼고 world에서 지웁니다
            ok, msg = self.apply(attached=detach)
            if not ok:
                return False, msg
            world, _ = self.current_objects()
        remove = [box_object(n, self.base, None, None, None, CollisionObject.REMOVE) for n in world if ours(n)]
        if remove:
            ok, msg = self.apply(world=remove)
            if not ok:
                return False, msg
        ok, msg = self.add_bag()
        return (self.attach_gripper() if ok else (ok, msg))

    def add_bag(self):
        boxes = [box_object(name, self.base, size, position, quat) for name, size, position, quat in g.bag_boxes(self.cfg)]
        return self.apply(world=boxes)

    def attach_gripper(self):
        grip = self.cfg["grip"]
        size = [v / 1000.0 for v in grip["gripper_box_mm"]]
        position = [v / 1000.0 for v in grip["gripper_offset_mm"]]
        obj = box_object(GRIPPER_ID, self.ee, size, position, IDENTITY[1])
        return self.apply(attached=[self._attached(GRIPPER_ID, obj)])

    def attach_item(self, item):
        """잡은 상품을 ee_link에 붙입니다 (놓을 때의 상대 위치)."""
        size = [v / 1000.0 for v in g.rotated_dims(item)]
        position, quat = g.attached_item_pose(item, self.cfg)
        obj = box_object(HELD_PREFIX + item.item_id, self.ee, size, position, quat)
        return self.apply(attached=[self._attached(obj.id, obj)])

    def place_item(self, item):
        """잡은 상품을 떼고, 계획 위치(봉투 안)에 놓은 상품으로 추가합니다."""
        held = HELD_PREFIX + item.item_id
        ok, msg = self.apply(attached=[self._attached(held, box_object(held, self.ee, None, None, None,
                                                                       CollisionObject.REMOVE))])
        if not ok:
            return ok, msg
        size, position, quat = g.placed_item_box(item, self.cfg)
        return self.apply(world=[box_object(held, self.base, None, None, None, CollisionObject.REMOVE),
                                 box_object(PLACED_PREFIX + item.item_id, self.base, size, position, quat)])
