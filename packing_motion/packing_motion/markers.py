"""RViz 마커: 봉투(안쪽 용기·allowed_region), 계획된 상품 상자(번호 라벨), 상품별 above/place TCP 자세(축 화살표).
RViz에서 Add → By topic → /packing_markers (MarkerArray), Fixed Frame = base_link (또는 world)."""

from geometry_msgs.msg import Point
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray

from packing_motion import geometry as g
from packing_motion.ros_util import pose_msg

AXIS_COLORS = [(1.0, 0.1, 0.1), (0.1, 0.9, 0.1), (0.2, 0.4, 1.0)]  # 툴 x, y, z
STATE_COLORS = {"planned": (0.6, 0.6, 0.6, 0.45), "ok": (0.2, 0.8, 0.3, 0.6), "failed": (0.9, 0.2, 0.2, 0.7),
                "active": (1.0, 0.75, 0.1, 0.7)}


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


def build_markers(items, cfg, stamp, states=None):
    """items: geometry.Item 목록. states: {item_id: planned|active|ok|failed} (상자 색)."""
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

    for it in items:
        mid = it.sequence
        if it.dims_mm is None:
            continue
        size, center, quat = g.placed_item_box(it, cfg)
        box = _marker(frame, "items", mid, Marker.CUBE, stamp)
        box.pose = pose_msg(center, quat)
        box.scale.x, box.scale.y, box.scale.z = size
        box.color = _color(STATE_COLORS[states.get(it.item_id, "planned")])
        arr.markers.append(box)

        label = _marker(frame, "labels", mid, Marker.TEXT_VIEW_FACING, stamp)
        label.pose = pose_msg((center[0], center[1], center[2] + size[2] / 2 + 0.02), (0, 0, 0, 1))
        label.scale.z = 0.02
        label.color = _color((1.0, 1.0, 1.0, 1.0))
        label.text = f"{it.sequence} {it.item_id}"
        arr.markers.append(label)

        above, place = g.place_targets(it, cfg)
        arr.markers += _axes(frame, "above_tcp", mid * 3, stamp, above)
        arr.markers += _axes(frame, "place_tcp", mid * 3, stamp, place, length=0.035)
    return arr
