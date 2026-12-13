"""관제 노트북: 탐색 계획, 관제, Nav2, SLAM, 웹 (planner, bridge, nav, slam, web).   ros2 launch ares_bringup control_center.launch.py [slam:=on] [yolo:=finetuned] ...
명령은 int4/stack_cmds.py, 공통 본체는 int4/stack_launch.py 에 있다."""
import os, sys
from pathlib import Path

ROOT = next((p for p in [Path(os.environ.get("ARES_ROOT", "/")), *Path(__file__).resolve().parents] if (p / "int4" / "stack_launch.py").exists()), None)
if ROOT is None: raise RuntimeError("저장소의 int4 폴더를 찾지 못했다. 저장소 안에서 빌드하거나 ARES_ROOT 에 저장소 경로를 적는다")
sys.path.insert(0, str(ROOT / "int4"))
import stack_cmds as S  # noqa: E402,F401
from stack_launch import description  # noqa: E402


def generate_launch_description(): return description(S.CONTROL_PC)
