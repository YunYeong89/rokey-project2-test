"""주문 → 담는 순서 → 팀원 잡기 키워드, 웹 계획(/order 의 plan)을 로봇이 그대로 쓰는지 (로봇 · ROS · 실제 OpenAI 없이)

  cd pickplace_LLM/pickplace_sam3 && python3 -m pytest tests/test_order_keywords.py -q
"""
import json
import os
import queue
import sys
import threading
import types

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, ".."))
pytest.importorskip("numpy")
pytest.importorskip("scipy")
pytest.importorskip("cv2")
import config  # noqa: E402
from logic import order_keywords as OK  # noqa: E402
from logic import pick_place as PP  # noqa: E402
from logic import vision_labels as VL  # noqa: E402

TABLE = {"cola": "coke", "cider": "sprite", "pepsi": "pepsi", "cup_ramen": "cupnoodle", "pepero": "pepero", "snack_bag": "bag_snack"}


class FakeClient:
    """client.chat.completions.create(...) 만 흉내 — 답(문자열) 또는 예외. 부른 횟수를 셈"""

    def __init__(self, reply):
        self.reply, self.calls = reply, 0
        self.chat = types.SimpleNamespace(completions=types.SimpleNamespace(create=self._create))

    def _create(self, **kw):
        self.calls += 1
        if isinstance(self.reply, Exception):
            raise self.reply
        msg = types.SimpleNamespace(content=self.reply, refusal=None)
        return types.SimpleNamespace(choices=[types.SimpleNamespace(message=msg)])


def answer(*pids):
    return json.dumps({"steps": [{"product_id": p, "reason": f"{p} 이유"} for p in pids], "notes": ""})


@pytest.fixture(autouse=True)
def no_real_openai(monkeypatch):
    """실제 OpenAI 클라이언트를 만들면 실패 (가짜만 씀)"""
    planner = PP._packing_planner()
    monkeypatch.setattr(planner, "make_client", lambda *a, **k: pytest.fail("실제 OpenAI 클라이언트를 만들려고 함"))
    monkeypatch.setattr(planner, "load_api_key", lambda *a, **k: "test-key")
    return planner


# ------------------------------------------------------------------ 표 · 펩시
def test_table_both_ways():
    assert VL.load() == TABLE
    for pid, kw in TABLE.items():
        assert VL.to_keyword(pid) == kw and VL.to_id(kw) == pid
    assert VL.to_keyword("pineapple") is None and VL.to_id("banana") is None


def test_table_duplicate_keyword_rejected(tmp_path):
    f = tmp_path / "labels.json"
    f.write_text(json.dumps({"labels": {"cola": "coke", "pepsi": "coke"}}), encoding="utf-8")
    with pytest.raises(ValueError):
        VL.load(str(f))


def test_pepsi_is_a_product_like_cola():
    info = {p["id"]: p for p in PP.load_products()}
    assert info["pepsi"]["name"] == "펩시" and info["pepsi"]["robot"]
    assert config.PRODUCT_SPECS["pepsi"] == config.PRODUCT_SPECS["cola"]
    assert info["pepsi"]["packing"] == info["cola"]["packing"]
    assert config.PRODUCT_ALIASES["펩시"] == "pepsi" and "pepsi" in config.FRONT_GRASP and "pepsi" in config.LAY_DOWN


# ------------------------------------------------------------------ 순서 → 키워드
def test_weight_repeats_counts_and_matches_order_sequence():
    items = {"cup_ramen": 1, "cola": 2}
    kw = OK.order_to_keywords(items, order_id=7, priority="weight")
    info = {p["id"]: p for p in PP.load_products()}
    assert kw["sequence_ids"] == PP.order_sequence(items, info) == ["cola", "cola", "cup_ramen"]
    assert kw["keywords"] == ["coke", "coke", "cupnoodle"] and kw["names_ko"] == ["콜라", "콜라", "컵라면"]
    assert kw["order_id"] == 7 and kw["source"] == "weight" and kw["skipped"] == [] and kw["reasons"] == []


def test_not_in_table_is_skipped_not_error(capsys):
    kw = OK.order_to_keywords({"cola": 1, "pineapple": 2, "cider": 0}, priority="weight")
    assert kw["keywords"] == ["coke"] and kw["pack_ids"] == ["cola", "pineapple", "pineapple"]
    assert [(s["id"], s["count"]) for s in kw["skipped"]] == [("pineapple", 2)]
    assert "pineapple 2개" in capsys.readouterr().out                    # 로그 한 줄


def test_llm_success_uses_llm_order():
    client = FakeClient(answer("cider", "cola", "cola"))           # 무게 순서(콜라 370g 먼저)와 다르게
    kw = OK.order_to_keywords({"cola": 2, "cider": 1}, priority="llm", client=client, log_file=None)
    assert client.calls == 1 and kw["source"] == "llm" and kw["keywords"] == ["sprite", "coke", "coke"]
    assert [r["id"] for r in kw["reasons"]] == ["cider", "cola", "cola"]


@pytest.mark.parametrize("reply, why", [(TimeoutError("느림"), "TimeoutError"), (RuntimeError("서버"), "RuntimeError"),
                                        (answer("cola", "cider"), "개수"), (answer("cup_ramen", "cola", "cola"), "top_only")])
def test_llm_problems_fall_back_to_weight(reply, why):
    items = {"cola": 2, "cider": 1} if why != "top_only" else {"cola": 2, "cup_ramen": 1}
    kw = OK.order_to_keywords(items, priority="llm", client=FakeClient(reply), log_file=None)
    assert kw["source"] == "weight" and why in kw["llm_error"] and kw["reasons"] == []


def test_web_plan_adjusted_after_shortage():
    """재고 부족으로 콜라 2 → 1, 대체 상품 펩시 1 → 계획에서 남는 것만 + 새 상품은 무게 순서로 뒤에"""
    plan = {"pack_ids": ["cola", "cola", "cider"], "source": "llm", "reasons": []}
    kw, robot_plan = OK.from_web_plan(plan, {"cola": 1, "cider": 1, "pepsi": 1}, order_id=3)
    assert robot_plan["sequence"] == ["cola", "cider", "pepsi"] and kw["adjusted"] is True
    assert kw["keywords"] == ["coke", "sprite", "pepsi"] and kw["origin"] == "web"


# ------------------------------------------------------------------ robot_server (팔 · ROS 없이 — __init__ 을 거치지 않고 필요한 것만)
class FakePub:
    def __init__(self):
        self.sent = []

    def publish(self, msg):
        self.sent.append(msg.data)


@pytest.fixture
def server(monkeypatch, tmp_path):
    std = types.ModuleType("std_msgs")
    msg = types.ModuleType("std_msgs.msg")
    msg.String = lambda data="": types.SimpleNamespace(data=data)
    monkeypatch.setitem(sys.modules, "std_msgs", std)
    monkeypatch.setitem(sys.modules, "std_msgs.msg", msg)
    import robot_server as RS
    monkeypatch.setattr(RS, "LAST_KEYWORDS_FILE", str(tmp_path / "last_keywords.json"))
    got = {}

    class Backend:                                                          # 집기 자리에 가짜 (팔 없음)
        name, arm = "fake", None
        preset_plan = None

        def __init__(self):
            self.products = PP.load_products()
            self.pp = types.SimpleNamespace(camera=None, bag_rect=None, placed=[])   # 카메라 · 봉투 기록 없음

        def counts(self, pids):
            return {p: 99 for p in pids}

        def pack(self, items, progress):
            got["plan"], got["items"] = self.preset_plan, dict(items)
            return dict(items), []

    srv = RS.RobotServer.__new__(RS.RobotServer)
    logs = []
    log = lambda *a, **k: logs.append(a[0] if a else "")
    srv.node = types.SimpleNamespace(get_logger=lambda: types.SimpleNamespace(info=log, warn=log, error=log))
    srv.String = msg.String
    srv.pub_status, srv.pub_vision, srv.pub_bag, srv.pub_kw = FakePub(), FakePub(), FakePub(), FakePub()
    srv.jobs, srv.holding, srv.choice_evt, srv.choice = queue.Queue(), None, threading.Event(), None
    srv.backend = Backend()
    srv.robot_ids = {p["id"] for p in srv.backend.products}
    return RS, srv, got, logs, tmp_path


def test_robot_uses_web_plan_without_llm(server, monkeypatch):
    RS, srv, got, logs, tmp = server
    monkeypatch.setattr(config, "PICK_PRIORITY", "llm")                      # 스스로 정하면 LLM 을 부를 모드 (가짜도 없음 → 부르면 실패)
    plan = {"keywords": ["sprite", "coke"], "sequence_ids": ["cider", "cola"], "source": "llm", "skipped": [],
            "reasons": [{"id": "cider", "name": "사이다", "keyword": "sprite", "reason": "웹 이유"}], "pack_ids": ["cider", "cola"]}
    srv.run_order(13, {"cola": 1, "cider": 1, "water": 1}, plan=plan)
    assert got["plan"]["sequence"] == ["cider", "cola"] and got["plan"]["model"] == "web"
    kw = json.loads(srv.pub_kw.sent[0])
    assert kw["keywords"] == ["sprite", "coke"] and kw["origin"] == "web" and kw["adjusted"] is False
    assert json.loads((tmp / "last_keywords.json").read_text(encoding="utf-8")) == kw
    assert any("사이다(sprite) → 콜라(coke) [llm, 웹 계획]" in l for l in logs)
    last = json.loads(srv.pub_status.sent[-1])
    assert last["state"] == "done" and last["staff_items"] == {"water": 1}


def test_robot_without_plan_decides_itself_once(server, monkeypatch, no_real_openai):
    RS, srv, got, logs, tmp = server
    monkeypatch.setattr(config, "PICK_PRIORITY", "llm")
    client = FakeClient(answer("cider", "cola"))
    monkeypatch.setattr(no_real_openai, "make_client", lambda *a, **k: client)
    srv.run_order(14, {"cola": 1, "cider": 1})
    assert client.calls == 1 and got["plan"]["sequence"] == ["cider", "cola"]          # LLM 한 번 → 집기도 같은 순서
    assert json.loads(srv.pub_kw.sent[0])["keywords"] == ["sprite", "coke"]


def test_robot_without_plan_weight_mode(server, monkeypatch):
    RS, srv, got, logs, tmp = server
    monkeypatch.setattr(config, "PICK_PRIORITY", "weight")
    srv.run_order(15, {"cup_ramen": 1, "cola": 2})
    assert got["plan"] is None                                                         # 백엔드가 지금처럼 스스로 (무게 순서)
    assert json.loads(srv.pub_kw.sent[0])["keywords"] == ["coke", "coke", "cupnoodle"]


def test_web_to_robot_end_to_end(server, monkeypatch, no_real_openai, tmp_path):
    """웹 주문 → 웹 계획(가짜 LLM) → RobotLink 의 /order 메시지 → 로봇 서버가 그 순서 그대로 (로봇은 LLM 을 안 부름)"""
    RS, srv, got, logs, tmp = server
    monkeypatch.setenv("PICKUP_RUNTIME_DIR", str(tmp_path / "web"))
    monkeypatch.setenv("PICKUP_PLAN_PRIORITY", "llm")
    monkeypatch.syspath_prepend(os.path.abspath(os.path.join(HERE, "..", "..", "..", "pickup_web")))
    from pickup import planner as web_planner
    from pickup.robot import RobotLink
    web_client = FakeClient(answer("cider", "cola"))
    plan = web_planner.make_plan({"cola": 1, "cider": 1, "water": 1}, client=web_client, log_file=None)
    link, msgs = RobotLink.__new__(RobotLink), []
    link.String = lambda data: types.SimpleNamespace(data=data)
    link.pub_order = types.SimpleNamespace(publish=lambda m: msgs.append(m.data))
    link.send_order(21, {"cola": 1, "cider": 1, "water": 1}, "web", {"cola": 3, "cider": 3}, plan=plan)
    data = json.loads(msgs[0])                                               # 로봇 서버가 받는 /order 그대로
    monkeypatch.setattr(config, "PICK_PRIORITY", "llm")
    srv.run_order(data["order_id"], data["items"], plan=data.get("plan"))
    assert web_client.calls == 1 and got["plan"]["sequence"] == ["cider", "cola"]
