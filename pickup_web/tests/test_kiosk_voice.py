"""키오스크 안내 음성 — 문구 키 · mp3 · 화면 코드가 서로 맞는지 (인터넷 · edge-tts 없이)

실행: cd pickup_web && python3 -m unittest tests.test_kiosk_voice -v
"""
import importlib.util
import json
import re
import unittest
from pathlib import Path

WEB = Path(__file__).resolve().parent.parent
SOUND_DIR = WEB / "static" / "sounds" / "kiosk"
JS = WEB / "static" / "js"

_spec = importlib.util.spec_from_file_location("make_kiosk_voice", WEB / "tools" / "make_kiosk_voice.py")
mkv = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(mkv)


def js_object(src, name):
    """'const NAME = { a: "x", b: "y" };' → {"a": "x", "b": "y"} (값이 문자열인 단순한 표만)"""
    body = re.search(r"const %s = \{(.*?)\};" % name, src, re.S).group(1)
    return dict(re.findall(r'(\w+):\s*"([^"]+)"', body))


class KioskVoiceTest(unittest.TestCase):
    phrases = json.loads((SOUND_DIR / "phrases.json").read_text(encoding="utf-8"))
    voice_js = (JS / "kiosk_voice.js").read_text(encoding="utf-8")
    kiosk_js = (JS / "kiosk.js").read_text(encoding="utf-8")

    def test_every_phrase_has_mp3_and_no_extra(self):
        mp3s = {p.stem for p in SOUND_DIR.glob("*.mp3")}
        self.assertEqual(mp3s, set(self.phrases), "phrases.json 키 ↔ mp3 파일 (python3 tools/make_kiosk_voice.py)")
        for key in self.phrases:
            head = (SOUND_DIR / f"{key}.mp3").read_bytes()[:3]
            self.assertTrue(head == b"ID3" or head[:1] == b"\xff", f"{key}.mp3 가 mp3 가 아님")

    def test_mp3_matches_current_text_and_voice(self):
        """문구를 바꾸고 mp3 를 다시 안 만들면 실패 (manifest.json 지문)"""
        self.assertEqual(mkv.problems(), [], "python3 tools/make_kiosk_voice.py 로 다시 만들기")

    def test_js_keys_match_phrases(self):
        keys = js_object(self.voice_js, "KEYS")
        self.assertEqual(set(keys.values()), set(self.phrases), "kiosk_voice.js KEYS 값 ↔ phrases.json 키")

    def test_every_kiosk_situation_has_voice(self):
        keys = js_object(self.voice_js, "KEYS")
        reasons = set(re.findall(r"^\s+(\w+):\s+\[", re.search(r"const FAIL_TEXT = \{(.*?)\};", self.kiosk_js, re.S).group(1), re.M))
        self.assertTrue(reasons)
        self.assertEqual(reasons - set(keys), set(), "FAIL_TEXT 이유마다 KEYS 에 음성")
        used = set(re.findall(r'Voice\.say\("(\w+)"', self.kiosk_js))
        used |= set(re.findall(r'"(\w+)"', re.search(r"const situation = picked\.length(.*?);", self.kiosk_js).group(1)))
        self.assertEqual(used - set(keys), set(), "kiosk.js 에서 쓰는 상황이 KEYS 에 없음")
        self.assertTrue({"start", "close", "ok", "ok_staff", "staff_only"} <= used)


if __name__ == "__main__":
    unittest.main()
