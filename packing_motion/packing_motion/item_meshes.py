"""상품 화면용 메시(STL) 생성기. numpy만 씁니다 (trimesh 등 추가 의존성 없음).

  ros2 run packing_motion make_item_meshes [--config packing.yaml] [--out meshes/items]
  python3 -m packing_motion.item_meshes          (소스 트리에서, 기본 출력 = packing_motion/meshes/items)

모양(style)마다 config items.styles.<style>.nominal_mm [width, depth, height] 크기로 하나씩 만듭니다.
좌표: 외접 상자 중심 원점, x = width, y = depth, z = height (default_orientation 기준), 단위 m.
RViz Marker(MESH_RESOURCE)가 상품 치수 / nominal_mm 비율로 늘려 그립니다.
"""

import argparse
import math
import os

import numpy as np
import yaml

from packing_motion.mesh_io import write_stl


# ---------------------------------------------------------------- 기본 형태

def merge(*meshes):
    vertices, faces, offset = [], [], 0
    for v, f in meshes:
        vertices.append(np.asarray(v, float))
        faces.append(np.asarray(f, int) + offset)
        offset += len(v)
    return np.vstack(vertices), np.vstack(faces)


def prism(outline, z0, z1, top_scale=1.0):
    """2D 윤곽(반시계, (N, 2))을 z0~z1로 세운 닫힌 기둥. top_scale < 1이면 위가 좁은 뿔대."""
    outline = np.asarray(outline, float)
    n = len(outline)
    bottom = np.column_stack([outline, np.full(n, z0)])
    top = np.column_stack([outline * top_scale, np.full(n, z1)])
    centers = np.array([[0.0, 0.0, z0], [0.0, 0.0, z1]])
    vertices = np.vstack([bottom, top, centers])
    cb, ct = 2 * n, 2 * n + 1
    faces = []
    for i in range(n):
        j = (i + 1) % n
        faces += [[i, j, n + j], [i, n + j, n + i], [cb, j, i], [ct, n + i, n + j]]
    return vertices, np.array(faces)


def ring(r_out, r_in, z0, z1, segments=48):
    """속이 빈 원통(테두리)."""
    a = np.linspace(0, 2 * math.pi, segments, endpoint=False)
    out = np.column_stack([np.cos(a), np.sin(a)])
    n = segments
    vertices = np.vstack([np.column_stack([out * r_out, np.full(n, z0)]), np.column_stack([out * r_out, np.full(n, z1)]),
                          np.column_stack([out * r_in, np.full(n, z0)]), np.column_stack([out * r_in, np.full(n, z1)])])
    faces = []
    for i in range(n):
        j = (i + 1) % n
        ob, ot, ib, it = i, n + i, 2 * n + i, 3 * n + i
        obj, otj, ibj, itj = j, n + j, 2 * n + j, 3 * n + j
        faces += [[ob, obj, otj], [ob, otj, ot],      # 바깥
                  [ib, itj, ibj], [ib, it, itj],      # 안쪽
                  [ot, otj, itj], [ot, itj, it],      # 위
                  [ob, ibj, obj], [ob, ib, ibj]]      # 아래
    return vertices, np.array(faces)


def circle(radius, segments=48):
    a = np.linspace(0, 2 * math.pi, segments, endpoint=False)
    return np.column_stack([np.cos(a), np.sin(a)]) * radius


def ellipse(rx, ry, segments=48):
    a = np.linspace(0, 2 * math.pi, segments, endpoint=False)
    return np.column_stack([np.cos(a) * rx, np.sin(a) * ry])


def rounded_rect(w, d, r, segments=8):
    """모서리 반지름 r인 사각형 윤곽 (반시계)."""
    r = min(r, w / 2, d / 2)
    pts = []
    for cx, cy, start in ((w / 2 - r, d / 2 - r, 0), (-w / 2 + r, d / 2 - r, 90),
                          (-w / 2 + r, -d / 2 + r, 180), (w / 2 - r, -d / 2 + r, 270)):
        for k in range(segments + 1):
            a = math.radians(start + 90 * k / segments)
            pts.append((cx + r * math.cos(a), cy + r * math.sin(a)))
    return np.array(pts)


def heightfield(w, d, top, bottom, nx=40, ny=40):
    """사각형 w×d 위 격자에서 윗면 z = top(x, y), 아랫면 z = bottom(x, y)인 닫힌 고체 (옆면은 수직)."""
    xs, ys = np.linspace(-w / 2, w / 2, nx), np.linspace(-d / 2, d / 2, ny)
    gx, gy = np.meshgrid(xs, ys, indexing="ij")
    zt, zb = top(gx, gy), bottom(gx, gy)
    idx = lambda i, j, layer: layer * nx * ny + i * ny + j  # noqa: E731
    vertices = np.vstack([np.column_stack([gx.ravel(), gy.ravel(), zt.ravel()]),
                          np.column_stack([gx.ravel(), gy.ravel(), zb.ravel()])])
    faces = []
    for i in range(nx - 1):
        for j in range(ny - 1):
            a, b, c, e = idx(i, j, 0), idx(i + 1, j, 0), idx(i + 1, j + 1, 0), idx(i, j + 1, 0)
            faces += [[a, b, c], [a, c, e]]
            a, b, c, e = idx(i, j, 1), idx(i + 1, j, 1), idx(i + 1, j + 1, 1), idx(i, j + 1, 1)
            faces += [[a, c, b], [a, e, c]]
    border = [(i, 0) for i in range(nx)] + [(nx - 1, j) for j in range(1, ny)] + \
             [(i, ny - 1) for i in range(nx - 2, -1, -1)] + [(0, j) for j in range(ny - 2, 0, -1)]
    for (i0, j0), (i1, j1) in zip(border, border[1:] + border[:1]):
        t0, t1, b0, b1 = idx(i0, j0, 0), idx(i1, j1, 0), idx(i0, j0, 1), idx(i1, j1, 1)
        faces += [[t0, b1, t1], [t0, b0, b1]]
    return vertices, np.array(faces)


def box(w, d, h):
    flat = lambda z: (lambda x, y: np.full_like(x, z))  # noqa: E731
    return heightfield(w, d, flat(h / 2), flat(-h / 2), nx=2, ny=2)


# ---------------------------------------------------------------- 상품 모양 (치수 m)

def can_rim(w, d, h, rim=0.004):
    """참치캔: 낮은 원통 + 윗면 테두리 (가운데 뚜껑은 테두리보다 낮음)."""
    r = min(w, d) / 2
    body = prism(circle(r * 0.97), -h / 2, h / 2 - rim)
    lip = ring(r, r - 0.006, h / 2 - rim, h / 2)
    bottom_lip = ring(r, r - 0.004, -h / 2, -h / 2 + rim * 0.6)
    return merge(body, lip, bottom_lip)


def beverage_can(w, d, h):
    """음료 캔: 원통 + 위로 좁아지는 어깨 + 윗면 테두리."""
    r = min(w, d) / 2
    shoulder = 0.12 * h
    body = prism(circle(r), -h / 2, h / 2 - shoulder)
    neck = prism(circle(r), h / 2 - shoulder, h / 2 - 0.004, top_scale=0.86)
    lip = ring(r * 0.86, r * 0.80, h / 2 - 0.004, h / 2)
    return merge(body, neck, lip)


def cup(w, d, h):
    """컵라면: 아래가 좁은 뿔대 + 윗면 테두리."""
    r = min(w, d) / 2
    body = prism(circle(r * 0.78), -h / 2, h / 2 - 0.006, top_scale=1 / 0.78 * 0.98)
    lip = ring(r, r * 0.9, h / 2 - 0.006, h / 2)
    return merge(body, lip)


def rounded_can(w, d, h, lid=0.004):
    """스팸: 모서리가 둥근 직육면체 캔 + 살짝 작은 뚜껑 턱."""
    r = 0.22 * min(w, d)
    body = prism(rounded_rect(w, d, r), -h / 2, h / 2 - lid)
    top = prism(rounded_rect(w * 0.94, d * 0.9, r * 0.9), h / 2 - lid, h / 2)
    return merge(body, top)


def gable_carton(w, d, h):
    """소형 우유팩: 직육면체 + 위쪽 박공 지붕(용마루는 width 방향) + 맨 위 접합 띠."""
    body_h, fin = 0.78 * h, 0.05 * h
    roof = h - body_h - fin

    def top(x, y):
        return -h / 2 + body_h + roof * (1 - np.abs(y) / (d / 2))
    body = heightfield(w, d, top, lambda x, y: np.full_like(x, -h / 2), nx=2, ny=41)
    seal = box(w, d * 0.08, fin)
    seal = (seal[0] + [0, 0, h / 2 - fin / 2], seal[1])
    return merge(body, seal)


def thin_box(w, d, h):
    """비누·초콜릿 상자: 얇은 직육면체 (모서리 살짝 깎음)."""
    return prism(rounded_rect(w, d, 0.06 * min(w, d), segments=2), -h / 2, h / 2)


def pillow_bag(w, d, h):
    """과자 봉지: 양 끝(width 방향)이 납작하게 봉해지고 가운데가 볼록한 베개 모양."""
    seal = 0.08  # 양 끝 접합부 비율
    flat = 0.0015

    def half(x, y):
        u = np.clip(np.abs(x) / (w / 2) / (1 - seal), 0, 1)
        v = np.clip(np.abs(y) / (d / 2), 0, 1)
        bulge = np.sqrt(np.clip(1 - u ** 4, 0, 1)) * np.sqrt(np.clip(1 - v ** 6, 0, 1))
        return np.maximum(flat, h / 2 * bulge)
    return heightfield(w, d, half, lambda x, y: -half(x, y), nx=48, ny=40)


def tissue_pack(w, d, h):
    """미니 티슈: 직육면체 + 윗면 가운데 길쭉한 구멍(오목하게 들어감)."""
    def top(x, y):
        slot = (x / (0.32 * w)) ** 2 + (y / (0.12 * d)) ** 2 < 1
        return np.where(slot, h / 2 - 0.45 * h, h / 2)
    body = heightfield(w, d, top, lambda x, y: np.full_like(x, -h / 2), nx=61, ny=41)
    return body


def egg_carton(w, d, h, cells=(2, 5)):
    """계란 용기: 아래 상자 + 윗면 볼록한 칸 rows×cols (cols는 width 방향)."""
    rows, cols = cells
    base_h = 0.55 * h
    cw, cd = w / cols, d / rows

    def top(x, y):
        u = ((x + w / 2) % cw) / cw * 2 - 1
        v = ((y + d / 2) % cd) / cd * 2 - 1
        dome = np.sqrt(np.clip(1 - (u ** 2 + v ** 2) / 0.85, 0, 1))
        return -h / 2 + base_h + (h - base_h) * dome
    return heightfield(w, d, top, lambda x, y: np.full_like(x, -h / 2), nx=cols * 12 + 1, ny=rows * 12 + 1)


BUILDERS = {
    "box": lambda w, d, h, style: box(w, d, h),
    "can_rim": lambda w, d, h, style: can_rim(w, d, h),
    "beverage_can": lambda w, d, h, style: beverage_can(w, d, h),
    "cup": lambda w, d, h, style: cup(w, d, h),
    "rounded_can": lambda w, d, h, style: rounded_can(w, d, h),
    "gable_carton": lambda w, d, h, style: gable_carton(w, d, h),
    "thin_box": lambda w, d, h, style: thin_box(w, d, h),
    "pillow_bag": lambda w, d, h, style: pillow_bag(w, d, h),
    "tissue_pack": lambda w, d, h, style: tissue_pack(w, d, h),
    "egg_carton": lambda w, d, h, style: egg_carton(w, d, h, tuple(style.get("cells", (2, 5)))),
}


def build(style_name, style):
    w, d, h = (v / 1000.0 for v in style["nominal_mm"])
    if style_name not in BUILDERS:
        raise KeyError(f"no mesh builder for style {style_name!r} (known: {', '.join(BUILDERS)})")
    return BUILDERS[style_name](w, d, h, style)


def write_all(cfg, out_dir):
    os.makedirs(out_dir, exist_ok=True)
    written = []
    for name, style in cfg["items"]["styles"].items():
        vertices, faces = build(name, style)
        path = os.path.join(out_dir, f"{name}.stl")
        write_stl(path, vertices, faces, header=f"packing_motion item style {name}".encode())
        written.append((path, len(faces), vertices.min(0), vertices.max(0)))
    return written


def main():
    here = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--config", default=os.path.join(here, "config", "packing.yaml"))
    parser.add_argument("--out", default=os.path.join(here, "meshes", "items"))
    args, _ = parser.parse_known_args()
    with open(args.config) as f:
        cfg = yaml.safe_load(f)
    for path, count, low, high in write_all(cfg, args.out):
        size = np.round((high - low) * 1000, 1).tolist()
        print(f"{path}: {count} triangles, {size} mm")


if __name__ == "__main__":
    main()
