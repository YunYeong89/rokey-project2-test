"""잔해 골라 치우기 (브리지와 지도 제작 도구가 같이 쓴다: 장면과 지도가 어긋나지 않게)."""
from __future__ import annotations

import os

GROUPS = ("Collapse", "OverturnedProps", "Chunks")


def parse_list(text):
    """한 줄에 prim 경로 하나, # 뒤는 설명."""
    return [p for p in (line.split("#", 1)[0].strip() for line in text.splitlines()) if p]


def is_low(zmin, zmax, low_max):
    """바닥 위로 나온 높이 [m] 가 low_max 이하. 바닥층 위에 떠 있는 것은 자기 높이로 본다."""
    return zmax - max(zmin, 0.0) <= low_max


def world_z(prim, xf_cache):
    """메시 점으로 잰 (zmin, zmax). 기울어진 메시는 bbox 보다 정확하다. 점이 없으면 None."""
    from pxr import Usd, UsdGeom

    lo = hi = None
    for q in Usd.PrimRange(prim, Usd.TraverseInstanceProxies()):
        if q.IsA(UsdGeom.Mesh):
            pts = UsdGeom.Mesh(q).GetPointsAttr().Get() or []
        elif q.IsA(UsdGeom.Boundable):
            box = UsdGeom.Boundable(q).ComputeUntransformedBound(0, "default")
            pts = [box.ComputeAlignedRange().GetCorner(i) for i in range(8)]
        else:
            continue
        m = xf_cache.GetLocalToWorldTransform(q)
        a, b, c, d = m[0][2], m[1][2], m[2][2], m[3][2]
        for p in pts:
            z = a * p[0] + b * p[1] + c * p[2] + d
            lo = z if lo is None or z < lo else lo
            hi = z if hi is None or z > hi else hi
    return None if lo is None else (lo, hi)


def select(stage, low, low_max, list_file):
    """치울 prim 경로 목록. low: Rubble · Embers 전부 + 낮은 Chunks. list_file 의 경로가 장면에 없으면 멈춘다."""
    from pxr import UsdGeom

    out = []
    if low:
        for g in ("Rubble", "Embers"):
            root = stage.GetPrimAtPath(f"/World/Disaster/{g}")
            out += [p.GetPath() for p in root.GetChildren()] if root else []
        xc = UsdGeom.XformCache()
        for p in stage.GetPrimAtPath("/World/Disaster/Chunks").GetChildren():
            z = world_z(p, xc)
            if z and is_low(*z, low_max):
                out.append(p.GetPath())
    if list_file:
        with open(os.path.expanduser(list_file), encoding="utf-8") as fh:
            paths = parse_list(fh.read())
        bad = [p for p in paths if not (p.startswith("/World/Disaster/") and p.count("/") == 4 and stage.GetPrimAtPath(p))]
        if bad:
            raise SystemExit(f"--clear-debris-list: 잔해 prim 이 아닌 줄: {bad[:5]}")
        have = set(out)
        out += [q for q in (stage.GetPrimAtPath(p).GetPath() for p in paths) if q not in have]
    return out


def settle(stage, gap=0.005):
    """바닥층이 빠져 뜬 덩어리 · 소품을 바닥 (z=0) 까지 내린다. 매달린 Collapse 는 그대로. 내린 개수."""
    from pxr import Gf, UsdGeom

    xc, n = UsdGeom.XformCache(), 0
    for g in ("OverturnedProps", "Chunks"):
        root = stage.GetPrimAtPath(f"/World/Disaster/{g}")
        for p in root.GetChildren() if root else []:
            z = world_z(p, xc)
            if z is None or z[0] <= gap:
                continue
            xf = UsdGeom.Xformable(p)
            ops = [o for o in xf.GetOrderedXformOps() if o.GetOpType() == UsdGeom.XformOp.TypeTranslate]
            if not ops:
                continue
            v = ops[0].Get()
            ops[0].Set(type(v)(v[0], v[1], v[2] - z[0]))
            n += 1
    return n
