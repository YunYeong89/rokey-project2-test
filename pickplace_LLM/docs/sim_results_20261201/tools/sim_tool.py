"""sim/*.py 를 이 노트북의 두산 워크스페이스 경로로 돌리기 (팀 코드 수정 없이 collision 경로만 바꿈)
  python3 sim_tool.py check_real.py [주문 ...]"""
import os, runpy, sys
_LLM = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", ".."))   # pickplace_LLM (이 파일 기준)
SIM = os.path.join(_LLM, "sim")
sys.path[:0] = [SIM, os.path.join(SIM, "..", "pickplace_sam3")]
import collision as COL
WS = os.path.expanduser("~/cobot1_ws/ws_cobot_pjt/ws_dsr/src")
COL.XACRO = WS + "/rg2/m0609_rg2_bringup/urdf/m0609_with_rg2.urdf.xacro"
COL.PKG = {"dsr_description2": WS + "/doosan-robot2/dsr_description2",
           "onrobot_rg_description": WS + "/onrobot-ros2/onrobot_rg_description"}
script = sys.argv[1]
sys.argv = [os.path.join(SIM, script)] + sys.argv[2:]
runpy.run_path(sys.argv[0], run_name="__main__")
