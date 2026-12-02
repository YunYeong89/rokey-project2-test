"""키오스크 안내 음성 mp3 만들기 — 개발할 때 한 번만 (인터넷 필요). 만든 mp3 는 커밋해서 시연 때는 인터넷 없이 재생

  pip install edge-tts                         # 이 스크립트에만 필요 (웹 서버는 필요 없음)
  python3 tools/make_kiosk_voice.py            # 바뀐 문구 · 없는 파일만 새로 만듦
  python3 tools/make_kiosk_voice.py --force    # 전부 다시
  python3 tools/make_kiosk_voice.py --check    # 만들지 않고 문구와 mp3 가 맞는지만 (인터넷 불필요)

문구: static/sounds/kiosk/phrases.json ({키: 문구}) → static/sounds/kiosk/<키>.mp3 + manifest.json (문구 · 목소리 지문)
목소리: 로봇 PC 음성 안내와 같은 Microsoft edge-tts "선희" (pickplace_LLM/LLM_sam2/config.py 의 TTS_VOICE · TTS_RATE · TTS_PITCH)
문구에 없는 키의 mp3 는 지움. 문구 글자는 mp3 를 만들 때 Microsoft 음성 서버로 보내짐 (주문 · 개인 정보는 없음)
"""
import argparse
import asyncio
import hashlib
import json
import sys
from pathlib import Path

WEB = Path(__file__).resolve().parent.parent
SOUND_DIR = WEB / "static" / "sounds" / "kiosk"
PHRASES = SOUND_DIR / "phrases.json"
MANIFEST = SOUND_DIR / "manifest.json"

# LLM_sam2/config.py 와 같은 값 (그 폴더를 import 하지 않고 복사 — 바꾸면 양쪽 같이)
TTS_VOICE = "ko-KR-SunHiNeural"
TTS_RATE = "+0%"
TTS_PITCH = "+0Hz"


def load_phrases(path=PHRASES):
    return json.loads(Path(path).read_text(encoding="utf-8"))


def fingerprint(text, voice=TTS_VOICE, rate=TTS_RATE, pitch=TTS_PITCH):
    """문구 · 목소리가 같으면 같은 값 — manifest 와 비교해서 다시 만들지 정함"""
    return hashlib.sha1(f"{voice}|{rate}|{pitch}|{text}".encode("utf-8")).hexdigest()[:12]


def load_manifest(path=MANIFEST):
    try:
        return json.loads(Path(path).read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return {"files": {}}


def problems(phrases=None, manifest=None, sound_dir=SOUND_DIR):
    """문구 ↔ mp3 가 어긋난 것 목록 (빈 목록이면 정상)"""
    phrases = load_phrases() if phrases is None else phrases
    manifest = load_manifest() if manifest is None else manifest
    out = []
    mp3s = {p.stem for p in Path(sound_dir).glob("*.mp3")}
    for key, text in phrases.items():
        if key not in mp3s:
            out.append(f"{key}.mp3 없음")
        elif manifest.get("files", {}).get(key) != fingerprint(text):
            out.append(f"{key}.mp3 가 지금 문구 · 목소리와 다름 (다시 만들기)")
    out += [f"{key}.mp3 는 문구에 없는 키" for key in sorted(mp3s - set(phrases))]
    return out


async def _synth(edge_tts, text, path):
    await edge_tts.Communicate(text, TTS_VOICE, rate=TTS_RATE, pitch=TTS_PITCH).save(str(path))


def main(argv=None):
    ap = argparse.ArgumentParser(description="키오스크 안내 음성 mp3 만들기 (edge-tts)")
    ap.add_argument("--force", action="store_true", help="바뀌지 않은 문구도 전부 다시 만들기")
    ap.add_argument("--check", action="store_true", help="만들지 않고 문구와 mp3 가 맞는지만 확인")
    args = ap.parse_args(argv)

    phrases, manifest = load_phrases(), load_manifest()
    if args.check:
        bad = problems(phrases, manifest)
        print("\n".join(bad) if bad else f"정상: 문구 {len(phrases)}개 = mp3 {len(phrases)}개")
        return 1 if bad else 0

    try:
        import edge_tts
    except ImportError:
        print("edge-tts 가 없습니다: pip install edge-tts (이 스크립트를 돌릴 때만 필요)")
        return 1

    files = {}
    for key, text in phrases.items():
        fp, path = fingerprint(text), SOUND_DIR / f"{key}.mp3"
        if not args.force and path.exists() and manifest.get("files", {}).get(key) == fp:
            files[key] = fp
            continue
        asyncio.run(_synth(edge_tts, text, path))
        files[key] = fp
        print(f"만듦 {path.name:22s} {path.stat().st_size / 1024:5.1f} KB  {text}")
    for path in SOUND_DIR.glob("*.mp3"):
        if path.stem not in phrases:
            path.unlink()
            print(f"지움 {path.name} (문구에 없는 키)")
    MANIFEST.write_text(json.dumps({"voice": TTS_VOICE, "rate": TTS_RATE, "pitch": TTS_PITCH, "files": files},
                                   ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    total = sum(p.stat().st_size for p in SOUND_DIR.glob("*.mp3"))
    print(f"mp3 {len(files)}개, 합계 {total / 1024:.1f} KB → {SOUND_DIR.relative_to(WEB)}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
