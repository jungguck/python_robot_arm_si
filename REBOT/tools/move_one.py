# 관절 하나를 지금 위치에서 +deg 만큼 천천히 갔다가 원래 자리로 돌아오고 끈다.
# 사용: .venv/bin/python move_one.py 1 5      (J1 을 +5도)
import math, sys, time
from motorbridge import Controller, Mode

jid = int(sys.argv[1]) if len(sys.argv) > 1 else 1
deg = float(sys.argv[2]) if len(sys.argv) > 2 else 5.0
assert 1 <= jid <= 7, "joint 1~7"
assert abs(deg) <= 15, "안전상 15도 이하만"
VLIM = 0.3   # rad/s (약 17 deg/s) 느리게

with Controller("can0") as c:
    m = c.add_robstride_motor(jid, 0xFD, "rs-00")
    start = m.robstride_get_param_f32(0x7019, timeout_ms=500)
    target = start + math.radians(deg)
    print(f"J{jid} 시작 {math.degrees(start):+.2f} deg -> 목표 {math.degrees(target):+.2f} deg")
    m.clear_error()
    m.ensure_mode(Mode.ROBSTRIDE_POS_VEL_CSP, 1000)
    m.enable()
    try:
        for goal in (target, start):
            t0 = time.time()
            while time.time() - t0 < abs(deg) / math.degrees(VLIM) + 1.5:
                m.robstride_send_pos_vel_csp(goal, VLIM)
                time.sleep(0.02)
            p = m.robstride_get_param_f32(0x7019, timeout_ms=500)
            print(f"  도착 {math.degrees(p):+.2f} deg")
    finally:
        m.disable()
        print("disable 완료")
