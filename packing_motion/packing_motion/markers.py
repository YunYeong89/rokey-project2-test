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
from packing_motion.shelf import shelf_box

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


def item_marker(item, cfg, stamp, location, shelf_center_mm=None, failed=False, ghost=False):
    """상품 화면용 메시.
    location: shelf (선반 위, shelf_center_mm) | held (link_6 기준, frame_locked) | placed / planned (봉투 안 놓을 자리).
    ghost=True면 놓을 자리 미리보기(반투명, ns targets)."""
    look = appearance(item, cfg)
    position, quat, scale = visual_pose(item, cfg)
    ns = "targets" if ghost else "items"
    if location == "held" and not ghost:
        m = _marker(cfg["robot"]["ee_link"], ns, item.sequence, Marker.MESH_RESOURCE, stamp)
        m.frame_locked = True
        m.pose = pose_msg(*g.held_pose(item, cfg, position, quat))
    else:
        if location == "shelf" and not ghost:
            position = tuple(v / 1000.0 for v in shelf_center_mm)
        m = _marker(cfg["robot"]["base_frame"], ns, item.sequence, Marker.MESH_RESOURCE, stamp)
        m.pose = pose_msg(position, quat)
    m.mesh_resource = MESH_URI + look.mesh
    m.scale.x, m.scale.y, m.scale.z = scale
    color = list(look.color)
    if ghost:
        color[3] = PLANNED_ALPHA
    elif failed:
        color = list(FAILED_COLOR)
    m.color = _color(color)
    return m


LABEL_HEIGHT = 0.025      # m, 글자 높이
LABEL_GAP = 0.02          # m, 상품 윗면(잡은 상품은 바닥)과 라벨 사이


def label_marker(item, cfg, stamp, location, shelf_center_mm=None):
    """상품 번호·이름. 상품이 있는 곳(선반 / 그리퍼 / 봉투)을 따라갑니다.
    선반·봉투에서는 상품 윗면 위, 잡은 상품은 윗면이 그리퍼 손가락 안에 들어가 가려지므로 바닥 아래에 붙입니다."""
    size, center, _ = g.placed_item_box(item, cfg)
    if location == "held":
        label = _marker(cfg["robot"]["ee_link"], "labels", item.sequence, Marker.TEXT_VIEW_FACING, stamp)
        label.frame_locked = True
        below = (center[0], center[1], center[2] - size[2] / 2 - LABEL_GAP)   # 놓을 자리 기준 → link_6 기준
        label.pose = pose_msg(g.held_pose(item, cfg, below, (0, 0, 0, 1))[0], (0, 0, 0, 1))
    else:
        if location == "shelf":
            center = tuple(v / 1000.0 for v in shelf_center_mm)
        label = _marker(cfg["robot"]["base_frame"], "labels", item.sequence, Marker.TEXT_VIEW_FACING, stamp)
        label.pose = pose_msg((center[0], center[1], center[2] + size[2] / 2 + LABEL_GAP), (0, 0, 0, 1))
    label.scale.z = LABEL_HEIGHT
    label.color = _color((1.0, 1.0, 1.0, 1.0))
    label.text = f"{item.sequence} {item.item_id}"
    return label


def target_label_marker(item, cfg, stamp):
    """놓을 자리 미리보기의 번호 (작게, 회색)."""
    size, center, _ = g.placed_item_box(item, cfg)
    label = _marker(cfg["robot"]["base_frame"], "target_labels", item.sequence, Marker.TEXT_VIEW_FACING, stamp)
    label.pose = pose_msg((center[0], center[1], center[2] + size[2] / 2 + LABEL_GAP / 2), (0, 0, 0, 1))
    label.scale.z = LABEL_HEIGHT * 0.6
    label.color = _color((0.75, 0.75, 0.75, 0.8))
    label.text = str(item.sequence)
    return label


def build_markers(items, cfg, stamp, states=None, gripper_width=None, shelf_layout=None, failed=()):
    """items: geometry.Item 목록. states: {item_id: shelf | held | placed | planned} (상품이 있는 곳,
    planned = 선반 없이 시작해 아직 잡지 않음). failed: 실패한 item_id (빨강).
    gripper_width: RG2 화면 벌림 폭 (mm, None이면 open_width_mm). shelf_layout: {item_id: 선반 위 중심 mm}."""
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
    if shelf_layout is not None:
        size, position, quat = shelf_box(cfg)
        board = _marker(frame, "shelf", 0, Marker.CUBE, stamp)
        board.pose = pose_msg(position, quat)
        board.scale.x, board.scale.y, board.scale.z = size
        board.color = _color(cfg["shelf"]["color"])
        arr.markers.append(board)
    width = cfg["gripper_model"]["open_width_mm"] if gripper_width is None else gripper_width
    arr.markers += gripper_markers(cfg, stamp, width)

    for it in items:
        mid = it.sequence
        if it.dims_mm is None:
            continue
        location = states.get(it.item_id, "planned")
        center = shelf_layout.get(it.item_id) if shelf_layout else None
        if location != "planned":
            arr.markers.append(item_marker(it, cfg, stamp, location, center, failed=it.item_id in failed))
        if location != "placed":
            arr.markers.append(item_marker(it, cfg, stamp, "planned", ghost=True))
            arr.markers.append(target_label_marker(it, cfg, stamp))
        arr.markers.append(label_marker(it, cfg, stamp, location if location != "planned" else "placed", center))

        above, place = g.place_targets(it, cfg)
        arr.markers += _axes(frame, "above_tcp", mid * 3, stamp, above)
        arr.markers += _axes(frame, "place_tcp", mid * 3, stamp, place, length=0.035)
    return arr
