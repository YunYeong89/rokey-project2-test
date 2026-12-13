"""노트북 한 대에서 전부 (run.py --stack full 과 같은 구성).   ros2 launch ares_bringup full_mission.launch.py [slam:=on] [yolo:=finetuned] ...
명령은 int4/stack_cmds.py, 공통 본체는 int4/stack_launch.py 에 있다."""
import os, sys
from pathlib import Path

ROOT = next((p for p in [Path(os.environ.get("ARES_ROOT", "/")), *Path(__file__).resolve().parents] if (p / "int4" / "stack_launch.py").exists()), None)
if ROOT is None: raise RuntimeError("저장소의 int4 폴더를 찾지 못했다. 저장소 안에서 빌드하거나 ARES_ROOT 에 저장소 경로를 적는다")
sys.path.insert(0, str(ROOT / "int4"))
import stack_cmds as S  # noqa: E402,F401
from stack_launch import description  # noqa: E402


def generate_launch_description(): return description(None)
