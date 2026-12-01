"""에뮬레이터 기록(out/emu_rec_*.pkl) → 주문별 결과 + 메시 검사 (scene_check)"""
import glob, json, os, pickle, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import scene_check as SC
import config
config.BASKET_CENTER[:3] = [500.0, 6.0, 10.0]; config.BASKET_YAW = 90.0; config.BASKET_CENTER[5] = -90.0
shelf = json.load(open(sys.argv[1]))
files = sys.argv[2:] or sorted(glob.glob(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "results", "emu_rec_*.pkl")))
for f in files:
    r = pickle.load(open(f, "rb"))
    fr, st = r["frames"], r["status"]
    order_in = [p["pid"] for p in fr[-1]["placed"]] if fr else []
    worst = SC.analyze(fr, shelf)
    j6 = sum(abs(a["q"][5] - b["q"][5]) for a, b in zip(fr, fr[1:]))
    j6max = max((abs(a["q"][5] - b["q"][5]) for a, b in zip(fr, fr[1:])), default=0)
    me = [l for l in r["log"] if "MotionError" in l or "🛑" in l or "실패" in l]
    print(json.dumps(dict(file=os.path.basename(f), items=r["items"], state=st.get("state"), picked=st.get("picked"), skipped=st.get("skipped"),
                          staff=st.get("staff_items"), message=st.get("message"), placed_order=order_in, sec=round(r["sec"]),
                          motion_error=me[:3], j6_travel=round(j6), frames=len(fr),
                          worst={k: v for k, v in worst.items()}), ensure_ascii=False), flush=True)
