/* 키오스크 안내 음성 — 미리 만든 mp3 (static/sounds/kiosk/<키>.mp3) 를 태블릿 스피커로 재생
   문구: static/sounds/kiosk/phrases.json · 만들기: python3 tools/make_kiosk_voice.py (README "키오스크 안내 음성")
   - 아이패드 Safari 는 화면을 한 번 누르기 전엔 소리를 막음 → unlock() 을 탭 안에서 부름 (빈 소리 한 번 재생)
   - 새 음성이 나오면 이전 음성은 멈추고 바로 바꿈 (Audio 하나를 계속 씀 — iOS 는 탭으로 깨운 그 요소만 소리를 냄)
   - 같은 키가 SAME_KEY_IGNORE_MS 안에 또 오면 건너뜀 (kiosk.js 의 같은 QR 무시 시간과 같게, 음성이 끝난 때부터 셈)
   - 꺼져 있거나 · 아직 탭 전이거나 · mp3 를 못 불러오면 소리만 건너뜀 (say() 가 false 로 끝남 → 화면은 지금처럼)
*/
window.KioskVoice = (() => {
  const DIR = "sounds/kiosk/";
  const SAME_KEY_IGNORE_MS = 6000;
  const MAX_WAIT_MS = 15000;          // ended 가 안 와도 결과 화면이 멈춰 있지 않게
  const READ_PICKUP_CODE = false;     // (선택) 성공 음성 뒤 픽업 번호를 브라우저 음성(ko-KR)으로. 한국어 목소리가 없으면 건너뜀
  const STORE = "kioskVoiceOn";
  // 상황 → 문구 키. 값은 phrases.json 의 키와 하나씩 맞아야 함 (tests/test_kiosk_voice.py 가 확인)
  const KEYS = {
    start: "welcome", close: "goodbye",
    ok: "ok", ok_staff: "ok_staff", staff_only: "ok_staff_only",
    not_ready: "not_ready", already_picked: "already_picked", expired: "expired",
    unknown: "unknown", unknown_manual: "unknown", too_many: "too_many", network: "network",
  };

  const audio = new Audio();
  audio.preload = "auto";
  let on = load(), unlocked = false, versions = {}, last = {key: null, t: 0}, cancel = null;

  function load() { try { return localStorage.getItem(STORE) !== "0" } catch { return true } }
  function save() { try { localStorage.setItem(STORE, on ? "1" : "0") } catch {} }

  // 파일 버전 (문구를 바꿔 mp3 를 다시 만들면 주소가 바뀌어 캐시된 옛 소리를 쓰지 않음). 못 읽어도 재생은 됨
  fetch(DIR + "manifest.json", {cache: "no-cache"}).then(r => r.json()).then(m => { versions = m.files || {} }).catch(() => {});
  const url = key => DIR + key + ".mp3" + (versions[key] ? "?v=" + versions[key] : "");

  const SILENT = (() => {             // 0.05초 무음 wav (탭 안에서 한 번 재생해 오디오를 깨움)
    const n = 1200, b = new DataView(new ArrayBuffer(44 + n * 2)), s = (o, t) => [...t].forEach((c, i) => b.setUint8(o + i, c.charCodeAt(0)));
    s(0, "RIFF"); b.setUint32(4, 36 + n * 2, true); s(8, "WAVEfmt "); b.setUint32(16, 16, true); b.setUint16(20, 1, true);
    b.setUint16(22, 1, true); b.setUint32(24, 24000, true); b.setUint32(28, 48000, true); b.setUint16(32, 2, true);
    b.setUint16(34, 16, true); s(36, "data"); b.setUint32(40, n * 2, true);
    return URL.createObjectURL(new Blob([b], {type: "audio/wav"}));
  })();

  /* 탭(사용자 동작) 안에서 불러야 함 */
  function unlock() {
    if (unlocked) return;
    unlocked = true;
    audio.src = SILENT;
    const p = audio.play();
    if (p) p.catch(() => {});
    if (READ_PICKUP_CODE && window.speechSynthesis) {
      try { speechSynthesis.speak(new SpeechSynthesisUtterance("")) } catch {}
    }
  }

  function stop() {                    // 지금 소리를 멈추고, 기다리던 say() 는 false 로 끝냄
    const c = cancel;
    cancel = null;
    if (c) c();
    audio.pause();
    try { window.speechSynthesis && speechSynthesis.cancel() } catch {}
  }

  /* 재생 → Promise<boolean>: 끝까지 재생 true / 꺼짐 · 탭 전 · 중복 · 실패 · 다른 음성에 끊김 false
     opts.always: 중복 규칙 무시, opts.onDuration(초): 길이를 알게 되면 */
  function say(situation, opts = {}) {
    const key = KEYS[situation] || situation;
    if (!on || !unlocked) return Promise.resolve(false);
    const now = Date.now();
    if (!opts.always && key === last.key && now - last.t < SAME_KEY_IGNORE_MS) return Promise.resolve(false);
    stop();
    last = {key, t: now};
    return new Promise(resolve => {
      let settled = false, timer = null;
      const done = ok => {
        if (settled) return;
        settled = true;
        clearTimeout(timer);
        audio.onended = audio.onerror = audio.onloadedmetadata = null;
        if (cancel === cancelThis) cancel = null;
        if (last.key === key) last.t = Date.now();   // 중복 시간은 음성이 끝난 때부터
        resolve(ok);
      };
      const cancelThis = () => done(false);
      cancel = cancelThis;
      timer = setTimeout(() => { audio.pause(); done(false) }, MAX_WAIT_MS);
      audio.onended = () => done(true);
      audio.onerror = () => done(false);
      audio.onloadedmetadata = () => { if (opts.onDuration && isFinite(audio.duration)) opts.onDuration(audio.duration) };
      audio.src = url(key);
      const p = audio.play();
      if (p) p.catch(() => done(false));
    });
  }

  /* (선택) 픽업 번호 읽기 "A-003" → "A, 3번". READ_PICKUP_CODE 가 꺼져 있거나 한국어 목소리가 없으면 바로 false */
  function sayCode(code) {
    if (!READ_PICKUP_CODE || !on || !unlocked || !code || !window.speechSynthesis) return Promise.resolve(false);
    const ko = speechSynthesis.getVoices().find(v => (v.lang || "").toLowerCase().replace("_", "-").startsWith("ko"));
    if (!ko) return Promise.resolve(false);
    stop();
    return new Promise(resolve => {
      let settled = false;
      const done = ok => { if (!settled) { settled = true; if (cancel === cancelThis) cancel = null; resolve(ok) } };
      const cancelThis = () => done(false);
      cancel = cancelThis;
      const u = new SpeechSynthesisUtterance(String(code).replace(/^([A-Z])-0*(\d+)$/, "$1, $2번"));
      u.lang = "ko-KR"; u.voice = ko;
      u.onend = () => done(true);
      u.onerror = () => done(false);
      setTimeout(() => done(false), MAX_WAIT_MS);
      try { speechSynthesis.speak(u) } catch { done(false) }
    });
  }

  function setOn(v) {
    on = !!v;
    save();
    if (!on) stop();
    return on;
  }

  return {say, sayCode, unlock, stop, setOn, get on() { return on }, get unlocked() { return unlocked }, KEYS};
})();
