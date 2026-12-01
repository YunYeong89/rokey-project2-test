"""주문 → 담는 순서 → 팀원 잡기 코드 키워드 확인 (로봇 · ROS 없이)

  python3 keywords_check.py cola=2 cup_ramen=1 pepsi=1                    # LLM 순서 (OpenAI 키: ../LLM_sam3/.env 또는 OPENAI_API_KEY)
  python3 keywords_check.py cola=2 cup_ramen=1 --priority weight          # LLM 없이 무게 순서
  python3 keywords_check.py cola=2 --json                                 # dict 만 (JSON)
키 없음 · LLM 실패 · 개수 불일치면 무게 순서로 바뀌고 source 가 "weight" (llm_error 에 이유)
"""
import argparse
import json
import sys

import config
from logic import order_keywords as OK


def parse(items):
    out = {}
    for s in items:
        if "=" not in s:
            sys.exit(f"상품=개수 형식이어야 합니다: {s}")
        k, v = s.split("=", 1)
        out[k.strip()] = out.get(k.strip(), 0) + int(v)
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(description="주문 → 담는 순서 → 키워드")
    ap.add_argument("items", nargs="+", help="상품=개수 (예: cola=2 cup_ramen=1)")
    ap.add_argument("--priority", choices=["llm", "weight"], default="llm")
    ap.add_argument("--order-id", default=None)
    ap.add_argument("--json", action="store_true", help="dict 만 JSON 으로")
    args = ap.parse_args(argv)
    config.PICK_PRIORITY = args.priority
    kw = OK.order_to_keywords(parse(args.items), args.order_id)
    if args.json:
        print(json.dumps(kw, ensure_ascii=False))
        return kw
    print(OK.describe(kw))
    print(f"  keywords     : {kw['keywords']}")
    print(f"  sequence_ids : {kw['sequence_ids']}")
    print(f"  names_ko     : {kw['names_ko']}")
    print(f"  source       : {kw['source']}" + (f"  (LLM 대신 무게 순서: {kw['llm_error']})" if kw.get("llm_error") else ""))
    print(f"  skipped      : {kw['skipped']}")
    for k, r in enumerate(kw["reasons"], 1):
        print(f"  {k}. {r['name']}({r['keyword']}) — {r['reason']}")
    print("  JSON         : " + json.dumps(kw, ensure_ascii=False))
    return kw


if __name__ == "__main__":
    main()
