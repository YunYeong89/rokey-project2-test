"""상품마다 도는 루프 run_steps: pick_one(keyword, pid) → pack_one(pid) (로봇 · ROS 없이)

  cd pickplace_LLM/pickplace_sam3 && python3 -m pytest tests/test_run_steps.py -q
"""
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
pytest.importorskip("numpy")
pytest.importorskip("scipy")
pytest.importorskip("cv2")
import robot_server as RS  # noqa: E402


def test_pick_then_pack_and_skip_on_pick_failure():
    calls = []

    class B:
        text = ""

        def pick_one(self, keyword, pid):
            calls.append(("pick", pid))
            return (pid != "pineapple"), (None if pid != "pineapple" else "봉투 자리 없음")

        def pack_one(self, pid):
            calls.append(("pack", pid))
    progress = []
    done, skipped = RS.run_steps(B(), ["cola", "pineapple", "cup_ramen"], lambda *a, **k: progress.append(a))
    assert calls == [("pick", "cola"), ("pack", "cola"), ("pick", "pineapple"), ("pick", "cup_ramen"), ("pack", "cup_ramen")]
    assert done == {"cola": 1, "cup_ramen": 1} and skipped == [("pineapple", "봉투 자리 없음")]
    assert progress[-1] == ("cup_ramen", 2)


def test_place_failure_stops_the_loop():
    from robot.robot_arm import PlaceFailed

    class B:
        text = ""

        def pick_one(self, keyword, pid):
            return True, None

        def pack_one(self, pid):
            raise PlaceFailed(pid, pid, "벽", at_ready=True)
    with pytest.raises(PlaceFailed):
        RS.run_steps(B(), ["cola", "cider"], lambda *a, **k: None)
