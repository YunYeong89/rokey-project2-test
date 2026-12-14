"""3단계 영상: 정책 A | 정책 B. 평지는 시간이 같아 그대로, 잔해는 시도마다 시작을 맞추고 먼저 끝난 쪽은 마지막 화면으로 기다린다. 1배속.
ab_film.py <A 폴더> <B 폴더> <출력.mp4>"""
import csv, subprocess, sys, tempfile
from pathlib import Path
a, b, out = map(Path, sys.argv[1:4]); T = Path(tempfile.mkdtemp()); FF = ["ffmpeg", "-v", "error", "-y"]; X = ["-c:v", "libx264", "-preset", "veryfast", "-crf", "24", "-pix_fmt", "yuv420p", "-r", "25"]


def cuts(d):
    """시도 번호 → (시작 초, 길이). 영상은 2스텝에 한 장이라 csv 줄 번호 / 50 = 영상 시각"""
    r = [x["phase"] for x in csv.DictReader(open(d / "debris.csv"))]; g = {}
    for k, p in enumerate(r): i = "".join(c for c in p if c.isdigit()); g.setdefault(i, [k, k])[1] = k
    return {i: (s / 50, (e - s + 1) / 50) for i, (s, e) in g.items()}


parts = [T / "flat.mp4"]; subprocess.run([*FF, "-i", a / "flat.mp4", "-i", b / "flat.mp4", "-filter_complex", "hstack", *X, parts[0]], check=True); A, B = cuts(a), cuts(b)
for i in A:
    d = max(A[i][1], B[i][1]) + .5; p = T / f"d{i}.mp4"; parts.append(p); v = f"tpad=stop_mode=clone:stop_duration=30,trim=duration={d}"
    subprocess.run([*FF, "-ss", str(A[i][0]), "-t", str(A[i][1]), "-i", a / "debris.mp4", "-ss", str(B[i][0]), "-t", str(B[i][1]), "-i", b / "debris.mp4", "-filter_complex", f"[0:v]{v}[x];[1:v]{v}[y];[x][y]hstack", *X, p], check=True)
(T / "l").write_text("".join(f"file '{p}'\n" for p in parts)); subprocess.run([*FF, "-f", "concat", "-safe", "0", "-i", T / "l", "-c", "copy", "-movflags", "+faststart", out], check=True)
