"""웹 테스트 공통 — 주문 때 담는 순서 계획은 무게 순서로 (실제 OpenAI 를 부르지 않게. LLM 은 test_plan.py 에서 가짜로)"""
import os

os.environ.setdefault("PICKUP_PLAN_PRIORITY", "weight")
