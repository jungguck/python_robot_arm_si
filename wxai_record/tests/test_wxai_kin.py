"""wxai_kin: 스캔 전 '갈 수 있는 자리' 계산을 2026-11-23 실기 기록으로 확인."""
import os
import sys

import pytest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
pytest.importorskip("scipy")
import record_app as ra  # noqa: E402
import wxai_kin as k  # noqa: E402

G4_NEW = [0.06237, 1.90642, 1.4559, -0.74941, -0.01431, -0.00324]    # 11-23 10:51 저장
G4_OLD = [0.06809, 1.60811, 1.33612, -0.83104, -0.01431, -0.00324]   # 11-23 09:12 저장


def _pattern(xy, z1, z2):
    pts, kk = [], 0
    for rnd in range(2):
        for r in (range(5) if rnd == 0 else range(4, -1, -1)):
            z = z1[r] if rnd == 0 else z2[r]
            xs = xy if kk % 2 == 0 else xy[::-1]
            pts += [(x, xy[r], z) for x in xs]
            kk += 1
    return pts


def test_fk_matches_driver_tip():
    """드라이버가 알려 준 손끝 (G4 새: x 437.6 z 62mm, G4 옛: x 390.4 z 129mm) 와 2mm 안."""
    for q, x, z in ((G4_NEW, 0.4376, 0.062), (G4_OLD, 0.3904, 0.129)):
        p, _ = k.fk(q)
        assert abs(p[0] - x) < 0.002 and abs(p[2] - z) < 0.002, p


P70 = _pattern((-70, -35, 0, 35, 70), (50, 65, 80, 95, 110), (57, 72, 87, 102, 105))   # 11-23 오전 스캔


def test_plan_catches_real_rejections():
    """실기에서 드라이버가 거절한 자리는 반드시 '못 감'. 끝까지 다 간 스캔은 대부분 '됨'."""
    new = k.plan_offsets(G4_NEW, P70, 50)
    assert not new[24][1]                                   # 25번째 (+70,+70,+110) 거절됨
    assert all(ok for _, ok, _ in new[:15])                 # 1~15 는 실제로 감
    old80 = k.plan_offsets(G4_OLD, _pattern((-80, -40, 0, 40, 80), (50, 87.5, 125, 162.5, 200),
                                            (69, 106, 144, 181, 190)), 50)
    assert not old80[15][1]                                 # 16번째 (+80,+40,+162.5) 거절됨
    assert all(ok for _, ok, _ in old80[:14])
    old70 = k.plan_offsets(G4_OLD, P70, 50)
    assert sum(ok for _, ok, _ in old70) >= 45              # 실제로 50곳 다 감 (모델이 조금 보수적)
    assert k.end_lift_ok(G4_OLD, [p for p, ok, _ in old70 if ok], 50, 110)


def test_close_scan_reachable_at_g3():
    """가까이 스캔(지금 설정)이 11-23 G3 자세에서 50곳 다 갈 수 있음."""
    g3 = [0.05665, 1.41165, 0.65518, -0.41714, 0.06809, -0.00324]
    plan = k.plan_offsets(g3, ra.scan_offsets(), ra.SCAN_Z_MM[0])
    assert all(ok for _, ok, _ in plan), [w for _, ok, w in plan if not ok]
