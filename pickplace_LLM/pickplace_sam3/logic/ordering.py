"""상품 표 · 담는 순서 — 로봇 · 카메라 · numpy 없이 불러올 수 있는 부분 (웹 pickup_web 도 이 파일을 그대로 import)

  load_products()            data/products.json 의 로봇 상품 (+ config.EXTRA_ROBOT_PRODUCTS · NEW_PRODUCTS)
  item_spec(pid, info)       무게 · 크기 (config.PRODUCT_SPECS) + fragile → Item
  order_sequence(items)      무게 순서 (① 무거운 → ② 큰 → ③ 가볍고 작은)
  llm_order(items, info)     LLM(../packing_planner) 담는 순서 — 실패 · 개수 불일치면 order_sequence (top_only 는 뒤로)
pick_place.py · basket.py 는 여기 있는 이름을 그대로 다시 내보낸다 (예전 import 그대로 됨)
"""
import json
import os
import sys
from dataclasses import dataclass

import config


@dataclass
class Item:
    """넣을 상품 (무게 g, 크기 mm)"""
    pid: str
    weight: float
    length: float
    width: float
    height: float
    fragile: bool = False
    side_grasp: bool = False   # 정면(수평)으로 쥐는 상품 — 손가락이 위에서 둘레로 내려오지 않음


def load_products():
    """products.json 에서 로봇이 집는 실물 상품(robot: true + config.EXTRA_ROBOT_PRODUCTS)만 → [dict, ...]"""
    with open(config.products_file(), encoding="utf-8") as f:
        products = json.load(f)["products"]
    extra = config.EXTRA_ROBOT_PRODUCTS
    have = {p["id"] for p in products}
    return ([dict(p, robot=True, **extra.get(p["id"], {})) for p in products if p.get("robot") or p["id"] in extra]
            + [dict(p) for p in config.NEW_PRODUCTS if p["id"] not in have])


def item_spec(pid, info=None):
    """상품 무게·크기 (config.PRODUCT_SPECS, 없으면 DEFAULT_SPEC) + products.json 의 fragile → Item"""
    spec = config.PRODUCT_SPECS.get(pid, config.DEFAULT_SPEC)
    length, width, height = spec["size"]
    return Item(pid, float(spec["weight"]), float(max(length, width)), float(min(length, width)), float(height),
                bool((info or {}).get("fragile")), pid in config.FRONT_GRASP)   # = front_grasp.is_front (무거운 모듈을 안 불러오게)


PRIORITY_NAMES = {0: "무거운 물품", 1: "큰 물품", 2: "가볍고 작은 물품"}


def priority(item):
    """0 = 무거운 물품, 1 = 큰 물품, 2 = 가볍고 작은 물품 (무겁고 큰 물품은 0)"""
    if item.weight >= config.HEAVY_WEIGHT_G:
        return 0
    volume_cm3 = item.length * item.width * item.height / 1000.0
    if volume_cm3 >= config.BIG_VOLUME_CM3 or item.length >= config.BIG_LENGTH_MM:
        return 1
    return 2


def order_sequence(items, info=None):
    """주문 {pid: 개수} → 넣을 순서대로 pid 목록. 같은 단계 안에서는 무거운 것 → 부피 큰 것 순서"""
    info = info or {}
    specs = {pid: item_spec(pid, info.get(pid)) for pid in items}
    ranked = sorted(items, key=lambda pid: (priority(specs[pid]), -specs[pid].weight,
                                            -specs[pid].length * specs[pid].width * specs[pid].height))
    return [pid for pid in ranked for _ in range(int(items[pid]))]


# ------------------------------------------------------------ llm 모드: 담는 순서를 LLM 이 정함 (../packing_planner)
def _packing_planner():
    """옆 폴더 packing_planner 를 불러온다 (LLM_sam3 가 ../pickplace_sam3 를 쓰는 것처럼 pickplace_LLM 을 sys.path 뒤에)"""
    root = os.path.dirname(config.BASE_DIR)
    if root not in sys.path:
        sys.path.append(root)
    from packing_planner import planner
    return planner


def planner_inputs(items, info):
    """플래너에 줄 (상품, 무게·크기·fragile, 봉투) — 무게·크기·fragile 은 로봇이 실제로 쓰는 item_spec 값"""
    planner = _packing_planner()
    specs = {}
    for pid in items:
        it = item_spec(pid, info.get(pid))
        specs[pid] = {"weight_g": it.weight, "size_mm": [it.length, it.width, it.height], "fragile": it.fragile}
    bag = planner.make_bag(config.BASKET_SIZE, config.CONTAINER_DEPTH, config.CONTAINER_MAX)
    return {pid: info.get(pid, {}) for pid in items}, specs, bag


def llm_order(items, info, **kw):
    """주문 {pid: 개수} → planner.plan_order 결과 (LLM 이 실패하면 order_sequence 순서, top_only 는 뒤로)"""
    planner = _packing_planner()
    products, specs, bag = planner_inputs(items, info)
    kw.setdefault("model", config.PLANNER_MODEL)
    kw.setdefault("timeout", config.PLANNER_TIMEOUT)           # 웹은 더 짧게 (주문 버튼이 오래 멈추지 않게)
    return planner.plan_order(items, products, specs, bag, fallback=lambda order: order_sequence(order, info), **kw)


def describe_plan(plan, info):
    """출력용 줄 목록"""
    name = lambda pid: info.get(pid, {}).get("name", pid)
    lines = [f"  📋 LLM 담는 순서 ({plan['source']}, {plan['seconds']:.1f}s): " + " → ".join(name(p) for p in plan["sequence"])]
    if plan.get("error"):
        lines.append(f"     ⚠️ LLM 순서를 못 써서 무게 순서로 대체: {plan['error']}")
    lines += [f"     {k}. {name(s['product_id'])} — {s['reason']}" for k, s in enumerate(plan["steps"], 1)]
    if plan.get("notes"):
        lines.append(f"     메모: {plan['notes']}")
    return lines
