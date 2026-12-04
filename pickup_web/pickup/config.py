"""경로와 설정값 (한곳에서 관리)"""
import os
from pathlib import Path

# ---- 경로
BASE = Path(__file__).resolve().parent.parent   # pickup_web/
STATIC = BASE / "static"
PRODUCT_IMG_DIR = STATIC / "img" / "products"   # 상품 사진: {상품 id}.png 를 넣으면 화면에 바로 나옴 (없으면 이모티콘)
DATA = BASE / "data"

PRODUCTS_FILE = DATA / "products.json"         # 상품 목록 (서버, 로봇 노드, 브라우저 데모가 함께 읽음)

REC_DATA = DATA / "recommend"                  # 추천 입력 (Colab 분석 결과)
RECS_FILE = REC_DATA / "our_recs.json"         # 대체 상품, 예비 인기도
HYBRID_FILE = REC_DATA / "hybrid_scores_optimized.json"
SAME_FILE = REC_DATA / "same_aisle_scores.json"
CROSS_FILE = REC_DATA / "cross_aisle_scores.json"
# 첫 화면 단골 손님 추천: "r" = 재구매율 R (기본) / "lgbm" = LightGBM 랭킹 (data/recommend/lgbm_v1, pickup/rec_lgbm.py)
#   lightgbm 이 없거나 모델 파일이 없으면 경고만 찍고 "r" 로 동작. 환경변수로도 바꿀 수 있음 (재생 비교용)
REC_HOME_MODEL = os.environ.get("PICKUP_REC_HOME_MODEL", "r")
# LGBM 첫 화면은 장바구니가 비어 있음 (학습 때는 1개 이상): "zero" = 장바구니 특징 0 / "fill" = 학습 평균
REC_LGBM_EMPTY_BASKET = os.environ.get("PICKUP_REC_LGBM_EMPTY_BASKET", "zero")
# 장바구니 추천 3칸 (비교 실험용, 기본 "A"):
#   A 지금 (방금 담은 상품 S→C 2 + 장바구니 전체 1)   B 예전에 산 상품(R 순) 먼저, 남는 칸은 A
#   C 1칸 최근에 산 상품 + 1칸 S→C + 1칸 안 사 본 인기 상품   D C 와 같은데 1칸을 LGBM 상위 예전 구매로
#   R+sc_new / R+newpop / R+lgbm  R 1칸 (산 상품 R 1위) + 새 상품 후보 2칸 (S→C / item_new_pop / model_newitem)
REC_CART_MODE = os.environ.get("PICKUP_REC_CART_MODE", "A")
# 장바구니 칸3 '새 상품 칸' (REC_CART_MODE="A" 일 때, pickup/rec_newitem.py). 칸1 · 칸2 는 그대로
#   "sc" 장바구니 전체 S→C (지금 그대로, 기본) / "sc_new" 새 상품 후보 중 S→C / "newpop" 새 상품 인기 / "lgbm" model_newitem
NEWITEM_MODE = os.environ.get("PICKUP_NEWITEM_MODE", "sc")

# 서버가 만드는 파일 (git 제외, /data 로 공개하지 않음)
# PICKUP_RUNTIME_DIR 로 바꿀 수 있음 (테스트용 DB 를 따로 쓸 때: 운영 데이터에 테스트 주문이 섞이지 않게)
RUNTIME = Path(os.environ["PICKUP_RUNTIME_DIR"]).resolve() if os.environ.get("PICKUP_RUNTIME_DIR") else DATA / "runtime"
INVENTORY_FILE = RUNTIME / "inventory.json"    # 재고 (진열·창고)
ORDERS_FILE = RUNTIME / "orders.json"          # 주문·픽업 기록 (token 포함)
HISTORY_FILE = RUNTIME / "customer_history.db" # 고객 구매 이력·추천 반응
USERS_FILE = RUNTIME / "users.json"            # 로그인 계정 (비밀번호는 해시)
BAG_PHOTO_DIR = RUNTIME / "bag_photos"         # 봉투 '담긴 모습' 사진 {photo_token}.jpg (수령 · 만료 때 지움)

# ---- 재고
LOW_STOCK = 1                   # 진열 재고가 이 개수 이하이면 보충 필요

# ---- 픽업
PICKUP_EXPIRE_MIN = 30          # 준비 완료 후 이 시간(분)이 지나면 만료 (--pickup-expire-min 으로 바꿀 수 있음)
PICKUP_LETTER = "A"             # 픽업 번호 앞 글자 (A-001 ~ A-999 를 돌아가며 사용)
QR_PREFIX = "ROKEY-PICKUP:"     # QR 내용 = QR_PREFIX + pickup_token
EXPIRED_SHOW_MIN = 180          # 직원 화면 "픽업 대기"에 만료된 주문을 보여 주는 시간(분)
FAIL_MAX = 10                   # verify / manual: FAIL_WINDOW_SEC 초 안에 이만큼 틀리면
FAIL_WINDOW_SEC = 60            #   그 IP 는 잠시 막음 (429). 로그인 실패에도 같은 기준 사용

# ---- 봉투 사진 (로봇 /order_photo, pickup/photos.py). 없거나 실패해도 주문 완료 · QR 은 그대로
PHOTO_MAX_BYTES = 1_000_000     # 로봇이 보낸 이미지가 이보다 크면 버림
PHOTO_MAX_PIXELS = 4096 * 4096  # 압축 폭탄 막기 (픽셀을 풀기 전에 크기 확인)
PHOTO_MAX_SIDE = 1280           # 웹이 다시 인코딩할 때 긴 변 (px)
PHOTO_QUALITY = 80              # JPEG 품질 (PHOTO_TARGET_BYTES 를 넘으면 70 · 60 으로 낮춤)
PHOTO_TARGET_BYTES = 200_000
PHOTO_PENDING_SEC = 300         # done 보다 먼저 온 사진을 기다려 주는 시간 (초)

# ---- 픽업대 CCTV (pickup/cctv.py, cctv/README.md). CCTV 는 사실(사람 · 칸 있음/없음)만 보내고 판단은 웹이 함
#   CCTV 가 꺼져 있거나 끊겨도 주문 · QR · 수령은 그대로 (그때는 칸을 QR 수령 · 만료 때 바로 비움)
CCTV_DIR = RUNTIME / "cctv"                    # 칸 ROI · 빈 칸 기준 사진 (cctv/setup_roi.py), 기록 cctv_log.json
CCTV_CLIP_DIR = RUNTIME / "cctv_clips"         # 경보 영상 {alarm_id}.mp4 · 사진 .jpg (판정 · 24시간 뒤 삭제)


def _env_float(name, default):
    try:
        return float(os.environ.get(name, default))
    except ValueError:
        return float(default)


def _dotenv(name):
    """환경 변수 → 없으면 pickup_web/.env 의 NAME=값 (그 이름 하나만 읽음. .env 는 git 제외)"""
    if os.environ.get(name):
        return os.environ[name]
    try:
        for line in (BASE / ".env").read_text(encoding="utf-8").splitlines():
            k, sep, v = line.strip().partition("=")
            if sep and k.strip() == name:
                return v.strip().strip('"').strip("'")
    except OSError:
        pass
    return ""


CCTV_TOKEN = _dotenv("PICKUP_CCTV_TOKEN")      # X-CCTV-Token. 없으면 CCTV API 는 503 (웹은 그대로)
CCTV_SLOTS = (1, 2)                            # 픽업대 칸 (1번 왼쪽, 2번 오른쪽). 배정은 앞 번호부터
CCTV_AUTH_SEC = _env_float("PICKUP_CCTV_AUTH_SEC", 60)        # QR 허가 유효: QR 을 찍고 이 안에 칸이 비면 정상
CCTV_SUSPECT_SEC = _env_float("PICKUP_CCTV_SUSPECT_SEC", 10)  # 의심 유예: 허가 없이 칸이 비면 이만큼 기다린 뒤 경보
CCTV_MISTAKE_SEC = _env_float("PICKUP_CCTV_MISTAKE_SEC", 30)  # 착오 (QR 찍고 다른 칸을 가져감) 유예 — 아래 스위치로 켬
CCTV_MISTAKE_ENABLED = os.environ.get("PICKUP_CCTV_MISTAKE", "0") == "1"   # 이번 단계는 꺼 둠 (꺼지면 일반 의심)
CCTV_CLIP_PRE_SEC = _env_float("PICKUP_CCTV_CLIP_PRE_SEC", 7)    # 경보 영상: 칸이 빈 순간 앞
CCTV_CLIP_POST_SEC = _env_float("PICKUP_CCTV_CLIP_POST_SEC", 3)  #   … 과 뒤 (CCTV 에 alarm 이벤트로 알려 줌)
CCTV_CLIP_KEEP_HOURS = _env_float("PICKUP_CCTV_CLIP_KEEP_HOURS", 24)   # 판정 안 한 경보 영상도 이 시간 뒤 삭제
CCTV_CLIP_MAX_BYTES = 40_000_000               # 올라온 경보 영상 크기 상한
CCTV_OFFLINE_SEC = _env_float("PICKUP_CCTV_OFFLINE_SEC", 8)   # CCTV 신호(heartbeat)가 이만큼 없으면 '연결 끊김'
CCTV_LIVE_TICKET_SEC = 30                      # 실시간 화면 <img> 주소용 1회 티켓 유효 시간
CCTV_LIVE_FPS = 8                              # 실시간 화면 (MJPEG) 최대 fps
CCTV_LOG_MAX = 300                             # 관리자 화면 기록 (경보 · 직원 정리 · 확인 필요 · 연결 끊김) 보관 개수

# ---- 로그인
SESSION_HOURS = 12              # 로그인 유지 시간

# ---- 분석 (관리자 Analytics Dashboard)
# 분석 테이블은 고객 구매 이력과 같은 SQLite 파일(HISTORY_FILE)에 함께 둠 (DB 파일을 하나 더 만들지 않음)
INVENTORY_POLICY_FILE = DATA / "inventory_policy.json"   # 재고 정책 (입고 소요 기간, 검토 주기, 안전재고, 설정 목표 재고)
# Packing Planning 오프라인 실험 결과 (packing_planning/results/<실행>/comparison.csv). 없으면 "결과 없음"으로 표시
PACKING_RESULTS_DIR = Path(os.environ.get("PACKING_RESULTS_DIR") or BASE.parent / "packing_planning" / "results")
REC_EVAL_FILE = BASE / "analysis" / "recommender" / "evaluation_v3" / "experiment_results.csv"   # 추천 오프라인 평가 (실험 탭)
ANALYTICS_TZ_HOURS = 9          # 표시 기준 시간대 Asia/Seoul (UTC+9, 서머타임 없음)
