#!/usr/bin/env python3
"""reBot B601-RS 영점(zero) 설정 — 팔을 공식 원점 자세에 둔 뒤 '지금 위치 = 0' 을 모터에 쓰고 저장한다.

  ~/rebot_ws/.venv/bin/python zero_rebot.py              # 읽기만 (지금 각도 보기)
  ~/rebot_ws/.venv/bin/python zero_rebot.py --set        # 1~7 전부 영점 (확인 입력 'ZERO' 필요)
  ~/rebot_ws/.venv/bin/python zero_rebot.py --set --joints 6,7

공식 원점 자세 (URDF 기준, 전 관절 0):
  - J1 베이스: 팔이 정면(+x)을 봄
  - J2·J3: 완전히 접힘 — 위팔은 뒤쪽으로 수평, 아래팔은 그 위로 앞쪽으로 접혀 겹침 (보관 자세, 기계 멈춤에 닿음)
  - J4·J5: 손목이 정면을 향해 수평, 좌우로 꺾이지 않음
  - J6: 손목 회전 기준 (Seeed 시작 가이드 사진의 그리퍼 방향)
  - J7 그리퍼: 완전히 닫힘
순서: 모터 토크 끔(disable) → set_zero → store(저장). 다른 프로그램이 CAN 을 쓰고 있으면 먼저 끈다
(run_rebot.sh stop). 영점을 바꾸면 이전 각도 기준으로 기록한 자세·궤적은 모두 무효.
"""
from __future__ import annotations

import argparse
import math
import sys
import time

from motorbridge import Controller

MODELS = {1: "rs-06", 2: "rs-06", 3: "rs-06", 4: "rs-00", 5: "rs-00", 6: "rs-00", 7: "rs-00"}
FEEDBACK_ID = 0xFD
MECH_POS = 0x7019


def read_all(motors) -> dict:
    out = {}
    for j, m in motors.items():
        try:
            out[j] = m.robstride_get_param_f32(MECH_POS, 300)
        except Exception as e:
            out[j] = e
    return out


def show(title: str, vals: dict) -> None:
    print(title)
    for j, v in vals.items():
        s = ("%+8.2f°" % math.degrees(v)) if isinstance(v, float) else "응답 없음 (%s)" % v
        print("  J%d: %s" % (j, s))


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--set", action="store_true", help="영점 쓰기 (없으면 읽기만)")
    ap.add_argument("--joints", default="1,2,3,4,5,6,7")
    ap.add_argument("--channel", default="can0")
    ap.add_argument("--no-store", action="store_true", help="저장 안 함 (전원 끄면 사라짐 — 시험용)")
    args = ap.parse_args(argv)
    joints = sorted({int(x) for x in args.joints.split(",") if x.strip()})
    if not joints or any(j not in MODELS for j in joints):
        print("--joints 는 1~7 중에서")
        return 2

    # can0 단독 사용 (rebot_arm_server 와 같은 잠금): 팔 서버가 연결 중이면 여기서 닫을 때 토크가 꺼져 팔이 떨어진다
    import fcntl
    lock = open("/tmp/rebot_can0.lock", "w")
    try:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except OSError:
        print("다른 프로그램(팔 서버 등)이 can0 을 쓰는 중 — 웹에서 연결 끊기 또는 run_rebot.sh stop 먼저")
        return 1
    with Controller(args.channel) as c:
        motors = {j: c.add_robstride_motor(j, FEEDBACK_ID, MODELS[j]) for j in MODELS}
        before = read_all(motors)
        show("지금 각도:", before)
        if not args.set:
            return 0
        if any(not isinstance(before[j], float) for j in joints):
            print("응답 없는 모터가 있어 중단 (48V·CAN 확인)")
            return 1
        print("\n영점을 쓸 관절: %s" % ", ".join("J%d" % j for j in joints))
        print("팔이 공식 원점 자세에 있나요? (위 설명 / Seeed 시작 가이드 사진)")
        print("토크를 끄므로 팔이 처질 수 있어요 — 원점 자세는 기계 멈춤에 닿아 있는 접힌 자세라 보통 그대로 있어요.")
        if input("계속하려면 ZERO 입력: ").strip() != "ZERO":
            print("취소")
            return 1
        for j in joints:
            m = motors[j]
            try:
                m.disable()
                time.sleep(0.05)
                m.set_zero_position()
                time.sleep(0.1)
                if not args.no_store:
                    m.store_parameters()
                    time.sleep(0.1)
                print("  J%d 영점 %s" % (j, "쓰고 저장함" if not args.no_store else "씀 (저장 안 함)"))
            except Exception as e:
                print("  J%d 실패: %s" % (j, e))
        time.sleep(0.3)
        after = read_all(motors)
        show("\n영점 뒤 각도:", after)
        bad = [j for j in joints if not isinstance(after[j], float) or abs(after[j]) > math.radians(1.0)]
        if bad:
            print("\n!! 0 근처가 아닌 관절: %s — 다시 확인" % bad)
            return 1
        print("\n완료. 48V 를 껐다 켠 뒤 다시 읽어서 0 근처면 저장까지 된 것.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
