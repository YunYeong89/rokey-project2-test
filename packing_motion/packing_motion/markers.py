"""RViz 마커 (/packing_markers): 봉투(안쪽 용기·allowed_region), RG2 그리퍼, 상품(실제 모양 메시 + 색, 번호 라벨),
상품별 above/place TCP 자세(축 화살표).
- RG2: link_6 기준 MESH_RESOURCE (frame_locked라 로봇을 따라감), 벌림 폭에 맞춘 부품 자세
- 상품 상태: planned = 놓을 자리에 반투명, held = 손가락 사이(link_6 기준, 로봇을 따라감),
  placed = 놓은 자리에 불투명, failed = 빨강
충돌 검사용 단순 모양은 Planning Scene에 따로 있습니다 (RViz PlanningScene 디스플레이)."""

from geometry_msgs.msg import Point
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray

from packing_motion import geometry as g
from packing_motion.gripper import gripper_model
from packing_motion.item_shapes import appearance, visual_pose
from packing_motion.ros_util import pose_msg

MESH_URI = "package://packing_motion/"
RG2_COLORS = {"base_link": (0.86, 0.87, 0.88, 1.0), "outer_knuckle": (0.80, 0.81, 0.83, 1.0),
              "inner_knuckle": (0.80, 0.81, 0.83, 1.0), "inner_finger": (0.15, 0.15, 0.16, 1.0)}

AXIS_COLORS = [(1.0, 0.1, 0.1), (0.1, 0.9, 0.1), (0.2, 0.4, 1.0)]  # 툴 x, y, z
PLANNED_ALPHA = 0.25
FAILED_COLOR = (0.9, 0.15, 0.15, 0.85)


def _color(rgba):
    return ColorRGBA(r=float(rgba[0]), g=float(rgba[1]), b=float(rgba[2]), a=float(rgba[3] if len(rgba) > 3 else 1))


def _marker(frame, ns, mid, mtype, stamp):
    m = Marker(ns=ns, id=mid, type=mtype, action=Marker.ADD)
    m.header.frame_id = frame
    m.header.stamp = stamp
    m.pose.orientation.w = 1.0
    return m


def _wire_box(frame, ns, mid, stamp, low_mm, high_mm, cfg, rgba, width=0.002):
    """봉투 좌표 low~high 직육면체의 모서리 12개 (LINE_LIST, base 좌표)."""
    m = _marker(frame, ns, mid, Marker.LINE_LIST, stamp)
    m.scale.x = width
    m.color = _color(rgba)
    corners = [[(low_mm, high_mm)[i >> k & 1][k] for k in range(3)] for i in range(8)]
    for a in range(8):
        for k in range(3):
            b = a | (1 << k)
            if b != a:
                for c in (corners[a], corners[b]):
                    x, y, z = g.bag_to_base_mm(c, cfg) / 1000.0
                    m.points.append(Point(x=float(x), y=float(y), z=float(z)))
    return m


def _axes(frame, ns, mid, stamp, target, length=0.05):
    """TCP 자세의 x(빨강)·y(초록)·z(파랑, 접근 방향) 화살표 3개."""
    rot = g.quat_to_matrix(target.quat_xyzw)
    origin = target.position
    out = []
    for k in range(3):
        m = _marker(frame, ns, mid + k, Marker.ARROW, stamp)
        tip = [origin[i] + length * rot[i, k] for i in range(3)]
        m.points = [Point(x=origin[0], y=origin[1], z=origin[2]), Point(x=tip[0], y=tip[1], z=tip[2])]
        m.scale.x, m.scale.y, m.scale.z = 0.004, 0.008, 0.012
        m.color = _color(AXIS_COLORS[k])
        out.append(m)
    return out


def gripper_markers(cfg, stamp, width_mm):
    """RG2 화면용 메시 7개 (link_6 기준, frame_locked)."""
    model = gripper_model(cfg)
    frame = cfg["robot"]["ee_link"]
    out = []
    for k, (part, pose) in enumerate(model.part_poses(width_mm).items()):
        m = _marker(frame, "rg2", k, Marker.MESH_RESOURCE, stamp)
        m.frame_locked = True
        mesh = model.mesh_name(part)
        m.mesh_resource = f"{MESH_URI}meshes/rg2/visual/{mesh}.stl"
        m.pose = pose_msg(*g.pose_of(pose))
        m.scale.x = m.scale.y = m.scale.z = 1.0
        m.color = _color(RG2_COLORS[mesh])
        out.append(m)
    return out


def item_marker(item, cfg, stamp, state):
    """상품 화면용 메시. held면 link_6 기준(frame_locked), 아니면 놓을 자리(base)."""
    look = appearance(item, cfg)
    position, quat, scale = visual_pose(item, cfg)
    if state == "held":
        m = _marker(cfg["robot"]["ee_link"], "items", item.sequence, Marker.MESH_RESOURCE, stamp)
        m.frame_locked = True
        m.pose = pose_msg(*g.held_pose(item, cfg, position, quat))
    else:
        m = _marker(cfg["robot"]["base_frame"], "items", item.sequence, Marker.MESH_RESOURCE, stamp)
        m.pose = pose_msg(position, quat)
    m.mesh_resource = MESH_URI + look.mesh
    m.scale.x, m.scale.y, m.scale.z = scale
    color = list(look.color)
    if state == "planned":
        color[3] = PLANNED_ALPHA
    elif state == "failed":
        color = list(FAILED_COLOR)
    m.color = _color(color)
    return m


def build_markers(items, cfg, stamp, states=None, gripper_width=None):
    """items: geometry.Item 목록. states: {item_id: planned | held | placed | failed}.
    gripper_width: RG2 화면 벌림 폭 (mm, None이면 open_width_mm)."""
    frame = cfg["robot"]["base_frame"]
    bag = cfg["bag"]
    states = states or {}
    arr = MarkerArray()
    clear = Marker(action=Marker.DELETEALL)
    clear.header.frame_id = frame
    arr.markers.append(clear)

    c = bag["wall_clearance_mm"]
    sx, sy, sz = bag["inner_mm"]
    arr.markers.append(_wire_box(frame, "bag_inner", 0, stamp, (-c, -c, 0), (sx - c, sy - c, sz), cfg,
                                 (0.9, 0.9, 0.9, 1.0), 0.003))
    region = bag["allowed_region_mm"]
    arr.markers.append(_wire_box(frame, "allowed_region", 0, stamp, [region[a][0] for a in "xyz"],
                                 [region[a][1] for a in "xyz"], cfg, (0.2, 0.7, 1.0, 1.0)))
    width = cfg["gripper_model"]["open_width_mm"] if gripper_width is None else gripper_width
    arr.markers += gripper_markers(cfg, stamp, width)

    for it in items:
        mid = it.sequence
        if it.dims_mm is None:
            continue
        state = states.get(it.item_id, "planned")
        arr.markers.append(item_marker(it, cfg, stamp, state))

        size, center, _ = g.placed_item_box(it, cfg)
        above_item = (center[0], center[1], center[2] + size[2] / 2 + 0.02)
        if state == "held":  # 잡은 상품은 라벨도 그리퍼(link_6)를 따라감
            label = _marker(cfg["robot"]["ee_link"], "labels", mid, Marker.TEXT_VIEW_FACING, stamp)
            label.frame_locked = True
            label.pose = pose_msg(g.held_pose(it, cfg, above_item, (0, 0, 0, 1))[0], (0, 0, 0, 1))
        else:
            label = _marker(frame, "labels", mid, Marker.TEXT_VIEW_FACING, stamp)
            label.pose = pose_msg(above_item, (0, 0, 0, 1))
        label.scale.z = 0.02
        label.color = _color((1.0, 1.0, 1.0, 1.0))
        label.text = f"{it.sequence} {it.item_id}"
        arr.markers.append(label)

        above, place = g.place_targets(it, cfg)
        arr.markers += _axes(frame, "above_tcp", mid * 3, stamp, above)
        arr.markers += _axes(frame, "place_tcp", mid * 3, stamp, place, length=0.035)
    return arr
