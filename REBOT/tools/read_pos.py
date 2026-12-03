# 모터 1~7 현재 위치 읽기 (enable 안 함 = 안 움직임)
import math
from motorbridge import Controller
with Controller("can0") as c:
    for mid in range(1, 8):
        m = c.add_robstride_motor(mid, 0xFD, "rs-00")
        try:
            p = m.robstride_get_param_f32(0x7019, timeout_ms=500)   # mechPos (rad)
            print(f"J{mid}: {p:+.4f} rad ({math.degrees(p):+7.2f} deg)")
        except Exception as e:
            print(f"J{mid}: ERR {e}")
