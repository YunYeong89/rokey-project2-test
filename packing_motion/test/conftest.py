"""소스 트리에서 바로 pytest를 돌릴 때(빌드 없이) packing_motion을 찾도록 합니다."""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
