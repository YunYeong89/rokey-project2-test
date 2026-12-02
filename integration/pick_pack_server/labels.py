"""키워드(웹이 보냄) ↔ 상품 id ↔ 원준 CLIP 문장 · 한글 이름 — 표는 세진 폴더의 data/vision_labels.json · products.json (읽기만)

  labels = Labels()
  labels.to_pid("coke")        → "cola"        (표에 없으면 None)
  labels.instruction("coke")   → "red Coca-Cola can"   (clip_instruction 에 없으면 키워드 그대로)
  labels.name("cola")          → "콜라"         (모르면 id 그대로)
세진 코드(logic/vision_labels.py)를 import 하지 않고 JSON 만 읽음 (그 폴더의 config 를 불러오지 않으려고)
"""
import json
import os
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
PICKPLACE_DIR = Path(os.environ.get("PICKPLACE_DIR", ROOT / "pickplace_LLM" / "pickplace_sam2"))


class Labels:
    def __init__(self, data_dir=None):
        data_dir = Path(data_dir) if data_dir else PICKPLACE_DIR / "data"
        d = json.loads((data_dir / "vision_labels.json").read_text(encoding="utf-8"))
        self.labels = {str(k): str(v) for k, v in d["labels"].items()}          # 상품 id → 키워드
        self.by_keyword = {kw: pid for pid, kw in self.labels.items()}
        self.clip = {str(k): str(v) for k, v in (d.get("clip_instruction") or {}).items()}
        self.names = {}
        try:
            for p in json.loads((data_dir / "products.json").read_text(encoding="utf-8"))["products"]:
                self.names[p["id"]] = p.get("name", p["id"])
        except (OSError, ValueError, KeyError):
            pass

    def to_pid(self, keyword):
        return self.by_keyword.get(keyword)

    def instruction(self, keyword):
        return self.clip.get(keyword) or keyword

    def name(self, pid):
        return self.names.get(pid, pid)
