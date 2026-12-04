"""픽업대 CCTV API (pickup/cctv.py 장부, cctv/ 별도 프로세스)

CCTV 프로세스 (X-CCTV-Token 헤더, 토큰은 pickup_web/.env 의 PICKUP_CCTV_TOKEN — 없으면 503)
  GET  /api/cctv/stream            SSE: state(처음) · ready · authorized · picked_up · released · expired
                                        · alarm(경보 영상 요청) · live(관리자가 실시간 화면을 보는지)
  POST /api/cctv/event             사실: heartbeat · person_in/out · slot_filled/empty
  GET  /api/cctv/state             시작 · 재연결 때 현재 칸 · 주문
  POST /api/cctv/clip/{alarm_id}   경보 영상 (?kind=video, video/mp4) · 사진 (?kind=photo, image/jpeg) — 본문 그대로
  POST /api/cctv/frame             실시간 화면 JPEG 1장 (관리자가 볼 때만 보냄. 웹은 최신 1장만 메모리에, 녹화 안 함)

관리자 (로그인 Bearer)
  GET  /api/cctv/status · /api/cctv/admin-stream (fetch 로 읽는 SSE: changed · alarm)
  GET  /api/cctv/alarm/{id}/video · /photo        POST /api/cctv/alarm/{id}/verdict
  POST /api/cctv/slot/{n}/clear     POST /api/cctv/live-ticket → GET /api/cctv/live?ticket= (MJPEG, <img> 용 1회 티켓)
"""
import asyncio
import io
import json
import queue
import secrets
import time

from fastapi import APIRouter, Depends, HTTPException, Request
from fastapi.responses import FileResponse, StreamingResponse

from ..config import CCTV_CLIP_MAX_BYTES, CCTV_LIVE_FPS
from .auth import require_admin
from .schemas import CctvEventReq, CctvVerdictReq

FRAME_MAX_BYTES = 1_000_000
SSE_HEADERS = {"Cache-Control": "no-cache, no-store", "X-Accel-Buffering": "no"}
_no_signal = None


def sse(kind, data):
    return f"event: {kind}\ndata: {json.dumps(data, ensure_ascii=False)}\n\n"


def no_signal_jpeg():
    """실시간 화면에 CCTV 프레임이 없을 때 보여 줄 그림 (한 번 만들어 둠)"""
    global _no_signal
    if _no_signal is None:
        from PIL import Image, ImageDraw
        img = Image.new("RGB", (640, 480), (30, 32, 34))
        d = ImageDraw.Draw(img)
        d.rectangle((0, 0, 639, 479), outline=(90, 90, 90), width=4)
        d.text((320, 240), "NO SIGNAL (CCTV)", fill=(220, 220, 220), anchor="mm")
        buf = io.BytesIO()
        img.save(buf, format="JPEG", quality=70)
        _no_signal = buf.getvalue()
    return _no_signal


async def read_body(request, limit):
    """본문을 limit 바이트까지만 읽음 (넘으면 413)"""
    n = request.headers.get("content-length")
    if n and n.isdigit() and int(n) > limit:
        raise HTTPException(413, "너무 큼")
    buf = bytearray()
    async for chunk in request.stream():
        buf += chunk
        if len(buf) > limit:
            raise HTTPException(413, "너무 큼")
    return bytes(buf)


def build(svc):
    r = APIRouter()
    store = svc.store

    def hub():
        if svc.cctv is None:
            raise HTTPException(503, "CCTV 장부를 쓸 수 없어요")
        return svc.cctv

    def need_cctv(request: Request):
        h = hub()
        if not h.token:
            raise HTTPException(503, "CCTV 토큰이 없어요: pickup_web/.env 에 PICKUP_CCTV_TOKEN=... (cctv/README.md)")
        got = request.headers.get("x-cctv-token", "")
        if not secrets.compare_digest(got.encode(), h.token.encode()):
            raise HTTPException(401, "CCTV 토큰이 맞지 않아요")
        return h

    def seen():
        with store.lock:
            hub().seen(time.time())

    async def sse_stream(request, who, first):
        h = hub()
        q = h.subscribe(who)
        try:
            yield first
            while True:
                if await request.is_disconnected():
                    break
                try:
                    msg = await asyncio.to_thread(q.get, True, 2.0)
                except queue.Empty:
                    if who == "cctv":
                        await asyncio.to_thread(seen)
                    yield ": ping\n\n"
                    continue
                yield sse(msg["type"], msg)
        finally:
            h.unsubscribe(who, q)

    # ------------------------------------------------------------ CCTV 프로세스
    @r.get("/api/cctv/stream")
    async def cctv_stream(request: Request, h=Depends(need_cctv)):
        def first():
            with store.lock:
                now = time.time()
                svc.orders.sweep(now)
                return sse("state", h.cctv_state(now))
        hello = await asyncio.to_thread(first)
        gen = sse_stream(request, "cctv", hello)
        return StreamingResponse(gen, media_type="text/event-stream", headers=SSE_HEADERS)

    @r.post("/api/cctv/event")
    def cctv_event(req: CctvEventReq, h=Depends(need_cctv)):
        try:
            return svc.cctv_event(req.model_dump())
        except ValueError as e:
            raise HTTPException(400, str(e))

    @r.get("/api/cctv/state")
    def cctv_state(h=Depends(need_cctv)):
        now = time.time()
        with store.lock:
            svc.orders.sweep(now)
            h.seen(now)
            return h.cctv_state(now)

    @r.post("/api/cctv/clip/{alarm_id}")
    async def cctv_clip(alarm_id: str, request: Request, kind: str = "video", h=Depends(need_cctv)):
        ctype = request.headers.get("content-type", "").split(";")[0].strip()
        want = {"video": "video/mp4", "photo": "image/jpeg"}.get(kind)
        if want is None or ctype != want:
            raise HTTPException(415, "video/mp4 (kind=video) 또는 image/jpeg (kind=photo)")
        data = await read_body(request, CCTV_CLIP_MAX_BYTES)
        if kind == "photo" and not data.startswith(b"\xff\xd8"):
            raise HTTPException(400, "JPEG 아님")
        if kind == "video" and data[4:8] != b"ftyp":
            raise HTTPException(400, "mp4 아님")

        def save():
            with store.lock:
                h.save_clip(alarm_id, kind, data)
        try:
            await asyncio.to_thread(save)
        except KeyError:
            raise HTTPException(404, "없는 경보")
        except ValueError as e:
            raise HTTPException(409, str(e))
        return {"ok": True, "bytes": len(data)}

    @r.post("/api/cctv/frame")
    async def cctv_frame(request: Request, h=Depends(need_cctv)):
        data = await read_body(request, FRAME_MAX_BYTES)
        if not data.startswith(b"\xff\xd8"):
            raise HTTPException(400, "JPEG 아님")
        h.set_frame(data)
        return {"ok": True, "live": h.live_viewers > 0}

    # ------------------------------------------------------------ 관리자
    @r.get("/api/cctv/status", dependencies=[Depends(require_admin)])
    def cctv_status():
        now = time.time()
        with store.lock:
            svc.orders.sweep(now)
            return hub().status(now)

    @r.get("/api/cctv/admin-stream", dependencies=[Depends(require_admin)])
    async def admin_stream(request: Request):
        gen = sse_stream(request, "admin", sse("changed", {"type": "changed"}))
        return StreamingResponse(gen, media_type="text/event-stream", headers=SSE_HEADERS)

    @r.get("/api/cctv/alarm/{alarm_id}/{kind}", dependencies=[Depends(require_admin)])
    def alarm_file(alarm_id: str, kind: str):
        h = hub()
        with store.lock:
            a = h.alarms.get(alarm_id)
            path = h.clip_path(alarm_id, kind)
            ok = a is not None and path is not None and a.get(kind) and path.exists()
        if not ok:
            raise HTTPException(404, "영상이 없어요 (판정했거나 24시간이 지나 지웠을 수 있어요)")
        name = f"cctv_{a['slot']}번칸_{time.strftime('%Y%m%d_%H%M%S', time.localtime(a['empty_at']))}"
        return FileResponse(path, media_type="video/mp4" if kind == "video" else "image/jpeg",
                            filename=name + path.suffix,
                            headers={"Cache-Control": "no-store, private", "X-Content-Type-Options": "nosniff"})

    @r.post("/api/cctv/alarm/{alarm_id}/verdict")
    def alarm_verdict(alarm_id: str, req: CctvVerdictReq, user=Depends(require_admin)):
        with store.lock:
            try:
                return {"ok": True, "alarm": hub().verdict(alarm_id, req.verdict, user["username"])}
            except KeyError:
                raise HTTPException(404, "없는 경보")
            except ValueError as e:
                raise HTTPException(400, str(e))

    @r.post("/api/cctv/slot/{n}/clear")
    def slot_clear(n: int, user=Depends(require_admin)):
        with store.lock:
            try:
                hub().clear_slot(n, user["username"])
            except KeyError:
                raise HTTPException(404, "없는 칸")
        return {"ok": True}

    @r.post("/api/cctv/live-ticket", dependencies=[Depends(require_admin)])
    def live_ticket():
        """<img src> 는 Authorization 헤더를 못 보내서, 관리자에게 30초짜리 1회 티켓을 줌"""
        return {"url": f"/api/cctv/live?ticket={hub().new_ticket()}"}

    @r.get("/api/cctv/live")
    async def live(request: Request, ticket: str = ""):
        h = hub()
        if not h.use_ticket(ticket):
            raise HTTPException(403, "티켓이 없거나 만료됐어요 (CCTV 탭을 다시 열어 주세요)")

        async def gen():
            h.live_add(+1)
            try:
                last, idle = None, 0.0
                while not await request.is_disconnected():
                    f = h.get_frame()
                    fresh = f is not None and time.time() - f[0] < 3
                    if fresh and f is not last:
                        data, last, idle = f[1], f, 0.0
                    elif not fresh and idle <= 0:
                        data, idle = no_signal_jpeg(), 1.0
                    else:
                        idle -= 1 / CCTV_LIVE_FPS
                        await asyncio.sleep(1 / CCTV_LIVE_FPS)
                        continue
                    yield (b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: " + str(len(data)).encode()
                           + b"\r\n\r\n" + data + b"\r\n")
                    await asyncio.sleep(1 / CCTV_LIVE_FPS)
            finally:
                h.live_add(-1)
        return StreamingResponse(gen(), media_type="multipart/x-mixed-replace; boundary=frame",
                                 headers={"Cache-Control": "no-store, private"})

    return r
