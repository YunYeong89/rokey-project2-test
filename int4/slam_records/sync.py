#!/usr/bin/env python3
"""~/ares_media/int4slam 의 README · index.md 를 저장소로 옮긴다. 그림 · 영상 링크는 Release 주소로 바꾼다.  sync.py <Release 주소> <올릴 파일을 모을 폴더>"""
import re, shutil, sys
from pathlib import Path
U, O = sys.argv[1], Path(sys.argv[2]); S = Path("~/ares_media/int4slam").expanduser(); H = Path(__file__).parent; O.mkdir(parents=True, exist_ok=True)
for f in [S / "index.md", *sorted(S.glob("E*/README.md"))]:
    r = f.relative_to(S); d = H / r; d.parent.mkdir(exist_ok=True); e = r.parent.name.split("_")[0]
    t = re.sub(r"!\[(.*?)\]\((\w+\.png)\)", lambda m: f"[그림: {m[1]}]({U}/{e}_{m[2]})", f.read_text()); t = re.sub(r"(?m)(?<=: )(\w+\.mp4)$", lambda m: f"[{m[1]}]({U}/{e}_{m[1]})", t)
    d.write_text(t + (f"\n그림과 영상: {U.replace('/download/', '/tag/')}\n" if r.name == "index.md" else ""))
for f in [*S.glob("E*/*.png"), *S.glob("E*/*.mp4")]: shutil.copy(f, O / f"{f.parent.name.split('_')[0]}_{f.name}")
