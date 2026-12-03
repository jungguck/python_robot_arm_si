# -*- coding: utf-8 -*-
"""모터가 내부에 뭘 들고 있는지 전수 조사 — 파라미터 ID 0x7000~0x70FF 읽기만 (쓰기 없음).

토크 안 켬(enable 안 함) → 팔 안 움직임. 서버가 연결 해제된 상태에서만 돌릴 것(can0 단독).
J2(모터ID 3, rs-06) 와 J3(모터ID 4, rs-00) 를 비교한다.
"""
import sys
from motorbridge import Controller

KNOWN = {0x7017: "limit_spd 속도한계", 0x7018: "ilim 전류한계", 0x7019: "mechPos 기계각",
         0x701A: "iqf 필터된 q축전류", 0x701C: "VBUS 버스전압",
         0x701E: "위치게인", 0x701F: "속도게인", 0x7020: "속도적분게인"}
TARGETS = [(3, "J2", "rs-06"), (4, "J3", "rs-00")]

with Controller("can0") as c:
    for mid, name, model in TARGETS:
        m = c.add_robstride_motor(mid, 0xFD, model)
        print("\n" + "=" * 72)
        print("%s  (모터ID %d · %s) — 0x7000~0x70FF 훑기" % (name, mid, model))
        print("=" * 72)
        hits = []
        for pid in range(0x7000, 0x7100):
            try:
                v = m.robstride_get_param_f32(pid, timeout_ms=25)
            except Exception:
                continue
            if v != v:
                continue
            hits.append((pid, v))
        print("응답한 파라미터 %d개\n" % len(hits))
        print("%-8s %16s   %s" % ("ID", "값", "아는 이름"))
        for pid, v in hits:
            print("0x%04X %16.5f   %s" % (pid, v, KNOWN.get(pid, "")))
        sys.stdout.flush()
