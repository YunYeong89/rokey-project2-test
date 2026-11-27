"""MoveIt Planning Scene 관리: 봉투 바닥·벽, RG2 그리퍼, 잡은 상품 붙이기/떼기, 놓은 상품.

물체 이름
- bag_floor, bag_wall_*: 봉투 용기 (world)
- rg2_gripper: ee_link(link_6)에 붙인 RG2 충돌 메시 7개 (몸통, 양쪽 outer/inner knuckle, inner finger).
  doosan-robot2 URDF에 그리퍼가 없으므로 attached object로 붙이고, 벌림 폭이 바뀌면 같은 이름으로 다시 붙입니다.
- held_<item_id>: 잡고 있는 상품 (ee_link에 붙임, 원통 상품은 CYLINDER, 나머지는 외접 BOX)
- placed_<item_id>: 놓은 상품 (world, 같은 단순 모양)
- shelf: 로봇 -Y 쪽 선반 (world, 상자), shelf_<item_id>: 선반 위에서 집기를 기다리는 상품 (world)
같은 링크에 붙은 물체끼리는 MoveIt이 충돌로 보지 않으므로, 손가락이 잡은 상품에 닿아 있어도 됩니다.
"""

from moveit_msgs.msg import AttachedCollisionObject, CollisionObject, PlanningScene, PlanningSceneComponents
from moveit_msgs.srv import ApplyPlanningScene, GetPlanningScene
from geometry_msgs.msg import Point
from shape_msgs.msg import Mesh, MeshTriangle, SolidPrimitive

from packing_motion import geometry as g
from packing_motion.gripper import gripper_model
from packing_motion.item_shapes import collision_shape
from packing_motion.shelf import shelf_box
from packing_motion.ros_util import pose_msg, wait_future

BAG_PREFIX, HELD_PREFIX, PLACED_PREFIX, SHELF_PREFIX = "bag_", "held_", "placed_", "shelf"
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


def shape_object(object_id, frame_id, kind, dimensions, position, quat):
    """CYLINDER([height, radius]) 또는 BOX([x, y, z]) 물체."""
    obj = box_object(object_id, frame_id, [1.0, 1.0, 1.0], position, quat)
    kind_id = SolidPrimitive.CYLINDER if kind == "cylinder" else SolidPrimitive.BOX
    obj.primitives = [SolidPrimitive(type=kind_id, dimensions=[float(v) for v in dimensions])]
    return obj


def mesh_msg(vertices, faces):
    msg = Mesh()
    msg.vertices = [Point(x=float(x), y=float(y), z=float(z)) for x, y, z in vertices]
    msg.triangles = [MeshTriangle(vertex_indices=[int(a), int(b), int(c)]) for a, b, c in faces]
    return msg


class PlanningSceneManager:
    def __init__(self, node, cfg, callback_group=None):
        self.node, self.cfg = node, cfg
        ns = cfg["robot"]["namespace"]
        prefix = f"/{ns}" if ns else ""
        self.base = cfg["robot"]["base_frame"]
        self.ee = cfg["robot"]["ee_link"]
        self.timeout = cfg["motion"]["action_timeout_s"]
        self._meshes = {}           # 메시 이름 → shape_msgs/Mesh (한 번만 변환)
        self.gripper_width = None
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

    def reset(self, gripper_width_mm=None, shelf_items=None):
        """이전 실행의 물체(held_*, placed_*, shelf*, 봉투, 그리퍼)를 지우고 봉투·그리퍼(gripper_width_mm 벌림)와
        선반·선반 위 상품(shelf_items = [(item, 선반 위 중심 mm)])을 다시 넣습니다."""
        world, attached = self.current_objects()
        ours = lambda name: name.startswith((BAG_PREFIX, HELD_PREFIX, PLACED_PREFIX, SHELF_PREFIX)) or name == GRIPPER_ID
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
        if ok and shelf_items is not None:
            ok, msg = self.add_shelf(shelf_items)
        return (self.attach_gripper(gripper_width_mm) if ok else (ok, msg))

    def add_shelf(self, shelf_items):
        size, position, quat = shelf_box(self.cfg)
        objects = [box_object(SHELF_PREFIX, self.base, size, position, quat)]
        for item, center_mm in shelf_items:
            kind, dims, _, quat = collision_shape(item, self.cfg)
            objects.append(shape_object(f"{SHELF_PREFIX}_{item.item_id}", self.base, kind, dims,
                                        [v / 1000.0 for v in center_mm], quat))
        return self.apply(world=objects)

    def pick_from_shelf(self, item):
        """선반 위 상품(shelf_<id>)을 지우고 잡은 상품(held_<id>)으로 그리퍼에 붙입니다."""
        ok, msg = self.apply(world=[box_object(f"{SHELF_PREFIX}_{item.item_id}", self.base, None, None, None,
                                               CollisionObject.REMOVE)])
        return self.attach_item(item) if ok else (ok, msg)

    def add_bag(self):
        """봉투 바닥과 벽. bag.soft_walls면 바닥만 (비닐 옆면은 그리퍼가 밀고 지나가도 됨)."""
        soft = self.cfg["bag"].get("soft_walls")
        boxes = [box_object(name, self.base, size, position, quat) for name, size, position, quat in g.bag_boxes(self.cfg)
                 if not (soft and name.startswith("bag_wall"))]
        return self.apply(world=boxes)

    def gripper_object(self, width_mm):
        """RG2 충돌 메시 7개를 width_mm 벌림 자세로 link_6에 붙이는 물체."""
        model = gripper_model(self.cfg)
        obj = CollisionObject(id=GRIPPER_ID, operation=CollisionObject.ADD)
        obj.header.frame_id = self.ee
        obj.pose = pose_msg(*IDENTITY)
        for part, pose in model.part_poses(width_mm).items():
            if model.mesh_name(part) not in self._meshes:
                self._meshes[model.mesh_name(part)] = mesh_msg(*model.collision[model.mesh_name(part)])
            obj.meshes.append(self._meshes[model.mesh_name(part)])
            obj.mesh_poses.append(pose_msg(*g.pose_of(pose)))
        return obj

    def attach_gripper(self, width_mm=None):
        """그리퍼를 width_mm(기본: open_width_mm) 모양으로 붙입니다. 이미 붙어 있으면 바꿔 붙입니다."""
        width = self.cfg["gripper_model"]["open_width_mm"] if width_mm is None else width_mm
        self.gripper_width = gripper_model(self.cfg).clamp_width(width)
        return self.apply(attached=[self._attached(GRIPPER_ID, self.gripper_object(self.gripper_width))])

    def set_gripper_width(self, width_mm):
        return self.attach_gripper(width_mm)

    def attach_item(self, item):
        """잡은 상품을 ee_link에 붙입니다 (놓을 때의 상대 위치, 단순 충돌 모양)."""
        kind, dims, position, quat = collision_shape(item, self.cfg)
        rel = g.held_pose(item, self.cfg, position, quat)
        obj = shape_object(HELD_PREFIX + item.item_id, self.ee, kind, dims, *rel)
        return self.apply(attached=[self._attached(obj.id, obj)])

    def place_item(self, item):
        """잡은 상품을 떼고, 계획 위치(봉투 안)에 놓은 상품으로 추가합니다."""
        held = HELD_PREFIX + item.item_id
        ok, msg = self.apply(attached=[self._attached(held, box_object(held, self.ee, None, None, None,
                                                                       CollisionObject.REMOVE))])
        if not ok:
            return ok, msg
        kind, dims, position, quat = collision_shape(item, self.cfg)
        return self.apply(world=[box_object(held, self.base, None, None, None, CollisionObject.REMOVE),
                                 shape_object(PLACED_PREFIX + item.item_id, self.base, kind, dims, position, quat)])
