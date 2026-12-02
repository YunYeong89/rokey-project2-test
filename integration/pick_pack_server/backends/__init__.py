"""잡기(picker) · 놓기(placer) 부품 — 바꿔 끼우기

picker: pick(item) → {"ok", "stage"(before_grasp/after_grasp/unknown), "grip_detected", "error", ...} · cancel()
placer: start_order(order_id, items) · prepare(item) → bool(자리 있음) · unprepare(item) ·
        place(item, pick_result) → {"ok", "error"} · finish_order(empty_hand) · cancel() · handed_over() → bool
item: runner.Item (order_id, index, total, keyword, pid, name, instruction)

진짜 로봇을 움직이는 부품 (REAL) 은 pick_pack_server.py 가 --real 일 때만 만든다
"""
PICKERS = ("fake", "wonjun_exec")
PLACERS = ("fake", "manual", "sejin")
REAL = {"wonjun_exec", "sejin"}
