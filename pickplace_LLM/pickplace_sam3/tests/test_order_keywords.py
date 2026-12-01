"""주문 → 담는 순서 → 팀원 잡기 키워드 (로봇 · 실제 OpenAI 없이)

  cd pickplace_LLM/pickplace_sam3 && python3 -m pytest tests/test_order_keywords.py -q
"""
import json
import os
import sys
import types

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, ".."))
pytest.importorskip("numpy")
pytest.importorskip("scipy")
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


# ------------------------------------------------------------------ 표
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
    assert config.PRODUCT_ALIASES["펩시"] == "pepsi"


# ------------------------------------------------------------------ 무게 순서
def test_weight_repeats_counts_and_matches_order_sequence():
    items = {"cup_ramen": 1, "cola": 2}
    kw = OK.order_to_keywords(items, order_id=7, priority="weight")
    info = {p["id"]: p for p in PP.load_products()}
    assert kw["sequence_ids"] == PP.order_sequence(items, info) == ["cola", "cola", "cup_ramen"]
    assert kw["keywords"] == ["coke", "coke", "cupnoodle"]
    assert kw["names_ko"] == ["콜라", "콜라", "컵라면"]
    assert kw["order_id"] == 7 and kw["source"] == "weight" and kw["skipped"] == [] and kw["reasons"] == []


def test_not_in_table_is_skipped_not_error(capsys):
    kw = OK.order_to_keywords({"cola": 1, "pineapple": 2, "cider": 0}, priority="weight")
    assert kw["keywords"] == ["coke"] and kw["sequence_ids"] == ["cola"]
    assert [(s["id"], s["count"]) for s in kw["skipped"]] == [("pineapple", 2)]
    assert "pineapple 2개" in capsys.readouterr().out                    # 로그 한 줄


# ------------------------------------------------------------------ LLM (가짜 응답)
def test_llm_success_uses_llm_order():
    client = FakeClient(answer("cider", "cola", "cola"))           # 무게 순서(콜라 370g 먼저)와 다르게
    kw = OK.order_to_keywords({"cola": 2, "cider": 1}, priority="llm", client=client, log_file=None)
    assert client.calls == 1
    assert kw["source"] == "llm" and kw["sequence_ids"] == ["cider", "cola", "cola"]
    assert kw["keywords"] == ["sprite", "coke", "coke"]
    assert [r["id"] for r in kw["reasons"]] == ["cider", "cola", "cola"] and kw["reasons"][0]["keyword"] == "sprite"


def test_llm_top_only_first_falls_back():
    """컵라면은 맨 위 전용(top_only) — LLM 이 앞에 두면 규칙 위반 → 무게 순서 (top_only 는 뒤로)"""
    kw = OK.order_to_keywords({"cola": 2, "cup_ramen": 1}, priority="llm", client=FakeClient(answer("cup_ramen", "cola", "cola")), log_file=None)
    assert kw["source"] == "weight" and kw["sequence_ids"] == ["cola", "cola", "cup_ramen"] and "top_only" in kw["llm_error"]


def test_llm_failure_falls_back_to_weight():
    kw = OK.order_to_keywords({"cola": 2, "cup_ramen": 1}, priority="llm", client=FakeClient(TimeoutError("느림")), log_file=None)
    assert kw["source"] == "weight" and kw["keywords"] == ["coke", "coke", "cupnoodle"]
    assert "TimeoutError" in kw["llm_error"] and kw["reasons"] == []


def test_llm_wrong_count_falls_back_to_weight():
    kw = OK.order_to_keywords({"cola": 2, "cup_ramen": 1}, priority="llm", client=FakeClient(answer("cola", "cup_ramen")), log_file=None)
    assert kw["source"] == "weight" and kw["sequence_ids"] == ["cola", "cola", "cup_ramen"]
    assert "개수" in kw["llm_error"]


# ------------------------------------------------------------------ robot_server (가짜 rclpy — 팔 · ROS 없이)
class FakePub:
    def __init__(self, topic):
        self.topic, self.sent = topic, []

    def publish(self, msg):
        self.sent.append(msg.data)


class FakeNode:
    def __init__(self, name, **kw):
        self.pubs, self.logs = {}, []
        log = lambda *a, **k: self.logs.append(a[0] if a else "")
        self.logger = types.SimpleNamespace(info=log, warn=log, error=log)

    def create_publisher(self, typ, topic, qos):
        self.pubs[topic] = FakePub(topic)
        return self.pubs[topic]

    def create_subscription(self, *a, **k):
        return None

    def create_timer(self, *a, **k):
        return None

    def get_logger(self):
        return self.logger


@pytest.fixture
def server(monkeypatch, tmp_path):
    """가짜 rclpy · std_msgs 로 RobotServer 를 만듦. 팔(DoosanArm) · 카메라를 만들면 실패"""
    rclpy = types.ModuleType("rclpy")
    rclpy.ok, rclpy.init, rclpy.shutdown = (lambda: True), (lambda *a, **k: None), (lambda *a, **k: None)
    node_mod = types.ModuleType("rclpy.node")
    node_mod.Node = FakeNode
    std = types.ModuleType("std_msgs")
    msg = types.ModuleType("std_msgs.msg")
    msg.String = lambda data="": types.SimpleNamespace(data=data)
    for name, mod in (("rclpy", rclpy), ("rclpy.node", node_mod), ("std_msgs", std), ("std_msgs.msg", msg)):
        monkeypatch.setitem(sys.modules, name, mod)
    import robot_server as RS
    from robot import robot_arm
    monkeypatch.setattr(robot_arm, "DoosanArm", lambda *a, **k: pytest.fail("팔을 만들려고 함 (--keywords-only)"))
    monkeypatch.setattr(RS, "LAST_KEYWORDS_FILE", str(tmp_path / "last_keywords.json"))

    def make(*argv):
        import argparse
        ns = argparse.Namespace(sim=False, fixed_shelf=None, gripper="ros", detector=None, frame="base_link", speed=3.0,
                                bag_camera=False, keywords_only="--keywords-only" in argv)
        return RS.RobotServer(ns)
    return RS, make, tmp_path


def statuses(srv):
    return [json.loads(s) for s in srv.node.pubs["/order_status"].sent]


def test_keywords_only_publishes_and_saves_without_arm(server, monkeypatch):
    RS, make, tmp = server
    monkeypatch.setattr(config, "PICK_PRIORITY", "weight")
    srv = make("--keywords-only")
    assert isinstance(srv.backend, RS.KeywordsBackend) and srv.backend.arm is None and srv.backend.pp is None
    srv.backend.pack = lambda *a, **k: pytest.fail("--keywords-only 인데 집기를 부름")
    srv.run_order(11, {"cola": 2, "cup_ramen": 1, "pineapple": 1, "egg": 1})
    sent = srv.node.pubs["/pick_keywords"].sent
    assert len(sent) == 1
    kw = json.loads(sent[0])
    assert kw["order_id"] == 11 and kw["keywords"] == ["coke", "coke", "cupnoodle"] and kw["source"] == "weight"
    assert [s["id"] for s in kw["skipped"]] == ["pineapple"]                  # egg 는 로봇 상품이 아님 → 직원 (staff)
    assert json.loads((tmp / "last_keywords.json").read_text(encoding="utf-8")) == kw
    last = statuses(srv)[-1]
    assert last["state"] == "done" and last["picked"] == {} and last["staff_items"] == {"egg": 1}
    assert "담는 순서: 콜라 → 콜라 → 컵라면" in last["message"] and "집지 않음" in last["message"]
    assert any("콜라(coke) → 콜라(coke) → 컵라면(cupnoodle) [weight]" in l for l in srv.node.logs)


def test_normal_mode_uses_same_plan_once(server, monkeypatch, no_real_openai):
    """옵션이 없으면 지금처럼 집기까지 — LLM 은 한 번만 부르고 그 순서를 집기에 넘김"""
    RS, make, tmp = server
    monkeypatch.setattr(config, "PICK_PRIORITY", "llm")
    client = FakeClient(answer("cider", "cola"))
    monkeypatch.setattr(no_real_openai, "make_client", lambda *a, **k: client)
    srv = make("--keywords-only")                                           # 팔 없이 만들고 → 일반 모드로
    srv.keywords_only = False
    got = {}

    class Backend(RS.KeywordsBackend):                                       # 집기 자리에 가짜 (팔 없음)
        name = "fake"

        def pack(self, items, progress):
            got["plan"] = self.preset_plan
            return dict(items), []
    srv.backend = Backend()
    srv.run_order(12, {"cola": 1, "cider": 1})
    assert client.calls == 1 and got["plan"]["sequence"] == ["cider", "cola"]
    assert json.loads(srv.node.pubs["/pick_keywords"].sent[0])["keywords"] == ["sprite", "coke"]
    assert statuses(srv)[-1]["state"] == "done"


# ------------------------------------------------------------------ 웹 계획 (pickup_web 이 주문 때 정해 /order 에 넣어 보냄)
WEB_PLAN = {"keywords": ["sprite", "coke"], "sequence_ids": ["cider", "cola"], "names_ko": ["사이다", "콜라"], "source": "llm",
            "skipped": [], "reasons": [{"id": "cider", "name": "사이다", "keyword": "sprite", "reason": "웹 LLM 이유"},
                                       {"id": "cola", "name": "콜라", "keyword": "coke", "reason": "웹 LLM 이유 2"}],
            "pack_ids": ["cider", "cola"], "origin": "web"}


def fake_pack_backend(RS, got):
    class Backend(RS.KeywordsBackend):                                       # 집기 자리에 가짜 (팔 없음)
        name = "fake"

        def pack(self, items, progress):
            got["plan"] = self.preset_plan
            return dict(items), []
    return Backend()


def test_robot_uses_web_plan_without_llm(server, monkeypatch, no_real_openai):
    RS, make, tmp = server
    monkeypatch.setattr(config, "PICK_PRIORITY", "llm")                      # 로봇이 스스로 정하면 LLM 을 부를 모드
    srv = make("--keywords-only")
    srv.keywords_only = False
    got = {}
    srv.backend = fake_pack_backend(RS, got)
    srv.run_order(13, {"cola": 1, "cider": 1}, plan=WEB_PLAN)                # 가짜 클라이언트도 없음 → LLM 을 부르면 실패
    assert got["plan"]["sequence"] == ["cider", "cola"] and got["plan"]["model"] == "web"
    kw = json.loads(srv.node.pubs["/pick_keywords"].sent[0])
    assert kw["keywords"] == ["sprite", "coke"] and kw["origin"] == "web" and kw["adjusted"] is False
    assert [r["reason"] for r in kw["reasons"]] == ["웹 LLM 이유", "웹 LLM 이유 2"]
    assert any("[llm, 웹 계획]" in l for l in srv.node.logs)


def test_web_plan_adjusted_after_shortage():
    """재고 부족으로 콜라 2 → 1, 대체 상품 펩시 1 → 계획에서 남는 것만 + 새 상품은 무게 순서로 뒤에"""
    plan = dict(WEB_PLAN, pack_ids=["cola", "cola", "cider"], sequence_ids=["cola", "cola", "cider"])
    kw, robot_plan = OK.from_web_plan(plan, {"cola": 1, "cider": 1, "pepsi": 1}, order_id=3)
    assert robot_plan["sequence"] == ["cola", "cider", "pepsi"] and kw["adjusted"] is True
    assert kw["keywords"] == ["coke", "sprite", "pepsi"]


def test_keywords_only_with_web_plan(server, monkeypatch, no_real_openai):
    RS, make, tmp = server
    monkeypatch.setattr(config, "PICK_PRIORITY", "llm")
    srv = make("--keywords-only")
    srv.backend.pack = lambda *a, **k: pytest.fail("--keywords-only 인데 집기를 부름")
    srv.run_order(14, {"cola": 1, "cider": 1}, plan=WEB_PLAN)
    kw = json.loads(srv.node.pubs["/pick_keywords"].sent[0])
    assert kw["keywords"] == ["sprite", "coke"]
    assert json.loads((tmp / "last_keywords.json").read_text(encoding="utf-8"))["keywords"] == ["sprite", "coke"]
    assert statuses(srv)[-1]["state"] == "done" and statuses(srv)[-1]["message"].startswith("담는 순서: 사이다 → 콜라")


def test_run_steps_pick_one_then_pack_one(server):
    RS, make, tmp = server
    calls = []

    class B:
        text = ""

        def pick_one(self, keyword, pid):
            calls.append(("pick", keyword, pid))
            return (pid != "pineapple"), (None if pid != "pineapple" else "봉투 자리 없음")

        def pack_one(self, pid):
            calls.append(("pack", pid))
    done, skipped = RS.run_steps(B(), ["cola", "pineapple", "cup_ramen"], lambda *a, **k: None)
    assert calls == [("pick", "coke", "cola"), ("pack", "cola"), ("pick", None, "pineapple"),
                     ("pick", "cupnoodle", "cup_ramen"), ("pack", "cup_ramen")]
    assert done == {"cola": 1, "cup_ramen": 1} and skipped == [("pineapple", "봉투 자리 없음")]


def test_web_to_robot_end_to_end(server, monkeypatch, no_real_openai, tmp_path):
    """웹 주문 → 웹 계획(가짜 LLM) → RobotLink 의 /order 메시지 → 로봇 서버가 그 순서 그대로 (로봇은 LLM 을 안 부름)"""
    RS, make, tmp = server
    monkeypatch.setenv("PICKUP_RUNTIME_DIR", str(tmp_path / "web"))
    monkeypatch.setenv("PICKUP_PLAN_PRIORITY", "llm")
    web = os.path.abspath(os.path.join(HERE, "..", "..", "..", "pickup_web"))
    monkeypatch.syspath_prepend(web)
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
    srv = make("--keywords-only")
    srv.keywords_only = False
    got = {}
    srv.backend = fake_pack_backend(RS, got)
    srv.run_order(data["order_id"], data["items"], plan=data.get("plan"))
    assert web_client.calls == 1                                             # LLM 은 웹에서 한 번만
    assert got["plan"]["sequence"] == ["cider", "cola"]
    assert statuses(srv)[-1]["staff_items"] == {"water": 1}
