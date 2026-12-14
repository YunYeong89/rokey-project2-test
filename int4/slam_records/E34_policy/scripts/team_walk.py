"""1단계 정답 영상: 팀원 (qownsdud_home) 의 poc/poc_02_gui_demo.py 를 그대로 불러와 아래 몇 줄만 바꿔 돌린다.
  정책 → 인자로 준 파일 (flat_sprint 는 높이 스캔 없음), 명령 → 시간표, 잔해 → 없음, 창 → 없이 녹화 + 50 Hz 기록. 장면 · 마찰 · 물리 · 모터 · 관측 순서는 팀원 코드 그대로.
사용: ~/isaacsim/python.sh team_walk.py <팀원 코드 폴더> <정책.pt> <결과 폴더>"""
import sys
from pathlib import Path
team, pol, out = Path(sys.argv[1]).resolve(), Path(sys.argv[2]).resolve(), Path(sys.argv[3]).resolve(); out.mkdir(parents=True, exist_ok=True)
f = team / "poc" / "poc_02_gui_demo.py"; s = f.read_text(encoding="utf-8")


def sub(a, b):
    global s
    assert s.count(a) == 1, (s.count(a), a); s = s.replace(a, b)


sub('{"headless": False, "width": 1280, "height": 720}', '{"headless": True, "width": 960, "height": 540}')
sub('if rng.random() < 0.72:', 'if False:')
sub('str(POC_DIR / "policies" / "policy_rough_fast.pt")', repr(str(pol)))
sub('    while simulation_app.is_running():\n        t0 = time.perf_counter()', '    EX = Extra(stage, art)\n    while simulation_app.is_running():\n        t0 = time.perf_counter()')
sub('        if rx >= 15.5 or (step > 35 and (float(grav_b[2]) > -0.45 or rz < 0.16)):\n            reset_to_start()\n            cam_x_smooth = -18.0\n            step = 0\n            continue', '        EX.fallen |= step > 35 and (float(grav_b[2]) > -0.45 or rz < 0.16)')
sub('        wz_cmd = float(np.clip(-1.2 * yaw - 0.55 * ry, -0.7, 0.7))\n        cmd = np.array([vx_cmd, 0.0, wz_cmd], dtype=np.float32)', '        cmd = EX.command(step)\n        if cmd is None: break\n        EX.record(step, pos, R, lin_b, ang_b, cmd)')
if "rough" not in pol.stem:          # 48차원 정책은 높이 스캔을 쓰지 않는다
    sub('        hs = raycast_height_scan(sq, pos, yaw, prim_p)\n', ''); sub('last_action, hs])[None, :]', 'last_action])[None, :]')
sub('    simulation_app.close()\n\n\nif', '    EX.close()\n    simulation_app.close()\n\n\nif')
head = f'''
import csv as _csv
sys.path.insert(0, {str(Path(__file__).resolve().parents[3] / "tools")!r})
class Extra:
    SEQ = [(1.0, (0, 0, 0), "서 있기"), (10.0, (0.5, 0, 0), "전진 0.5"), (2.0, (0, 0, 0), "멈춤"), (5.0, (0, 0, 0.8), "제자리 회전 0.8"), (1.0, (0, 0, 0), "멈춤")]
    def __init__(self, stage, art):
        from simfilm import SimFilm
        self.film = SimFilm(stage, {str(out / "team.mp4")!r}); self.fallen = False; self.w = _csv.writer(open({str(out / "team.csv")!r}, "w")); self.w.writerow("t phase cx cy cw x y z yaw vx vy wz roll pitch".split()); self.name = ""
    def command(self, step):
        t = step * 0.02
        for d, c, n in self.SEQ:
            if t < d - 1e-9: self.name = n; return np.array(c, np.float32)
            t -= d
    def record(self, step, pos, R, v, w, cmd):
        yaw = math.atan2(R[1, 0], R[0, 0]); self.w.writerow([round(float(x), 4) if not isinstance(x, str) else x for x in (step * 0.02, self.name, *cmd, *pos, yaw, v[0], v[1], w[2], math.degrees(math.atan2(R[2, 1], R[2, 2])), math.degrees(math.asin(max(-1, min(1, -R[2, 0])))))])
        self.film.look(np.array(pos) + [-1.9, -2.0, 0.75], np.array(pos) + [0.2, 0, -0.05])
        self.film.tick(["팀원 원래 코드: {pol.stem}", f"명령 vx {{cmd[0]:.2f}}  vy {{cmd[1]:.2f}}  wz {{cmd[2]:.2f}}", f"실제 vx {{v[0]:.2f}}  wz {{w[2]:.2f}}   시뮬 {{step * 0.02:.1f}} 초"], "넘어짐" if self.fallen else "")
    def close(self): self.film.close(); print("EXTRA DONE fallen", self.fallen, flush=True)

'''
sub('POLICY_JOINT_ORDER = [', head + 'POLICY_JOINT_ORDER = [')
sys.argv = [str(f)]; exec(compile(s, str(f), "exec"), {"__name__": "__main__", "__file__": str(f)})
