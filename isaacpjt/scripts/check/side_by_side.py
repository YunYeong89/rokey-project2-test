"""두 스크린샷 폴더 (f0000.png ...) 를 나란히 붙여 GIF + 대표 PNG 로. 시스템 python3 (PIL).

python3 side_by_side.py DIR_A DIR_B OUT_PREFIX --labels "A 원본" "D 속도 1.0 + 마찰" [--width 480] [--fps 10]
"""
import argparse
import glob
import os

from PIL import Image, ImageDraw, ImageFont


def font(size):
    for p in ("/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc", "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"):
        if os.path.exists(p):
            return ImageFont.truetype(p, size)
    return ImageFont.load_default()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("a")
    ap.add_argument("b")
    ap.add_argument("out")
    ap.add_argument("--labels", nargs=2, default=["A", "D"])
    ap.add_argument("--width", type=int, default=480)
    ap.add_argument("--fps", type=float, default=10.0)
    ap.add_argument("--stills", type=int, default=4, help="대표 PNG 장 수 (고르게)")
    x = ap.parse_args()
    fa = sorted(glob.glob(os.path.join(x.a, "f*.png")))
    fb = sorted(glob.glob(os.path.join(x.b, "f*.png")))
    n = min(len(fa), len(fb))
    if n == 0:
        raise SystemExit("프레임 없음")
    ft = font(22)
    frames = []
    for i in range(n):
        ims = []
        for path, lab in ((fa[i], x.labels[0]), (fb[i], x.labels[1])):
            im = Image.open(path).convert("RGB")
            h = int(im.height * x.width / im.width)
            im = im.resize((x.width, h))
            d = ImageDraw.Draw(im)
            d.rectangle((0, 0, x.width, 34), fill=(0, 0, 0))
            d.text((8, 3), f"{lab}   t={i / x.fps:4.1f}s", font=ft, fill=(255, 255, 255))
            ims.append(im)
        canvas = Image.new("RGB", (x.width * 2 + 6, ims[0].height), (255, 255, 255))
        canvas.paste(ims[0], (0, 0))
        canvas.paste(ims[1], (x.width + 6, 0))
        frames.append(canvas)
    frames[0].save(x.out + ".gif", save_all=True, append_images=frames[1:], duration=int(1000 / x.fps), loop=0,
                   optimize=True)
    for k in range(x.stills):
        i = int((k + 0.5) * n / x.stills)
        frames[i].save(f"{x.out}_still{k}.png")
    print(f"{x.out}.gif ({n} 프레임), PNG {x.stills} 장")


if __name__ == "__main__":
    main()
