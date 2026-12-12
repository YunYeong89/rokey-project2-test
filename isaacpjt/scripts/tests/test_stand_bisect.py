import os
import sys
from types import SimpleNamespace

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "check"))
import stand_bisect as sb  # noqa: E402


def _session(tmp_path, need, max_runs=40):
    def runner(key, opts):
        text = " ".join(opts)
        on = {"b": "friction" in text, "c": "post" in text, "d": "dcmotor" in text}
        e = opts[opts.index("--match-train") + 1].split(",") if "--match-train" in opts else []
        ok = "--stand-gate" not in opts and need is not None and all(on.get(k, k in e) for k in need)
        return {"calf_std": 0.03 if ok else 0.3, "calf_std_max": 0.05, "height": 0.305 if ok else 0.25, "height_min": 0.2,
                "yaw_max": 1.0, "falls": 0, "checks": {"std": ok}}
    return sb.Session(str(tmp_path), SimpleNamespace(max_runs=max_runs, spawn=""), runner)


@pytest.mark.parametrize("need", [[], ["asset"], ["b", "ext_forces"], ["d", "damping", "asset"], list(sb.ITEMS)])
def test_finds_exact_minimum(tmp_path, need):
    s = _session(tmp_path, need)
    assert s.plan() == 0
    confirm = [r for r in s.rows if r[0] == "confirm"]
    assert len(confirm) == 1 and confirm[0][3]
    assert sb.ddmin(sb.ITEMS, lambda k: set(need) <= set(k)) == [k for k in sb.ITEMS if k in need]
    assert "최소 조합 확정" in (tmp_path / "RESULT.md").read_text(encoding="utf-8")


def test_all_on_fails_stops_after_two(tmp_path):
    s = _session(tmp_path, None)
    assert s.plan() == 2 and len(s.rows) == 2


def test_run_limit(tmp_path):
    assert _session(tmp_path, list(sb.ITEMS), max_runs=5).plan() == 5
