#!/usr/bin/env python3
"""Nav2 가 켜지다 멈추면 대신 켠다 (nav.launch.py, INT4_NAV_GUARD=1 일 때만).
드물게 (E26: 40여 번 중 1번) 노드의 '설정 완료' 응답이 사라져 lifecycle_manager 가 끝없이 기다리고, 그 로봇의 Nav2 가 끝까지 안 켜진다.
켜진 뒤 WAIT 초가 지나도 활성이 아닌 노드를 순서대로 configure → activate 한다. 정상이면 아무것도 하지 않고 끝난다"""
import os, sys, time
import rclpy
from lifecycle_msgs.srv import ChangeState, GetState
NODES = ("controller_server", "planner_server", "behavior_server", "bt_navigator"); WAIT = float(os.environ.get("INT4_NAV_GUARD_WAIT", "15"))


def main():
    rclpy.init(); n = rclpy.create_node("nav_guard"); say = n.get_logger(); time.sleep(WAIT)

    def call(cls, name, req, t=6.0):
        c = n.create_client(cls, name)
        if not c.wait_for_service(timeout_sec=3.0): return None
        f = c.call_async(req); rclpy.spin_until_future_complete(n, f, timeout_sec=t); n.destroy_client(c); return f.result() if f.done() else None

    def state(p): r = call(GetState, f"{p}/get_state", GetState.Request(), 3.0); return r.current_state.id if r else 0          # 1 설정 전, 2 쉬는 중, 3 활성
    bad = 0
    for ns in sys.argv[1].split(","):
        S = {q: state(f"/{ns}/{q}") for q in NODES}
        if all(v == 3 for v in S.values()): continue
        say.warn(f"[{ns}] Nav2 가 {WAIT:.0f}초가 지나도 안 켜짐 {S} → 대신 켠다")
        for goal, tr in ((2, 1), (3, 3)):          # configure (1) 로 쉬는 상태까지, activate (3) 로 활성까지
            for q in NODES:
                for k in range(3):
                    if state(f"/{ns}/{q}") >= goal: break
                    r = ChangeState.Request(); r.transition.id = tr; call(ChangeState, f"/{ns}/{q}/change_state", r)
        S = {q: state(f"/{ns}/{q}") for q in NODES}; ok = all(v == 3 for v in S.values()); bad += not ok; (say.info if ok else say.error)(f"[{ns}] " + ("켜짐" if ok else f"못 켬 {S}"))
    say.info("Nav2 확인 끝" if not bad else "Nav2 일부가 안 켜졌다: 다시 실행이 필요하다"); n.destroy_node(); rclpy.shutdown()


main()
