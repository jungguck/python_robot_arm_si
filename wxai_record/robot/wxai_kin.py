"""WXAI 팔 기구학 (numpy 만) — 스캔 전에 '팔이 갈 수 있는 자리인지' 미리 계산.

왜 (2026-11-23 실기 두 번): 트로센 드라이버는 못 가는 직선 이동을 거절한 뒤 같은 IK 오류를 계속 내며
먹통이 됨 (관절도 못 읽음 → 컨트롤러를 껐다 켜야 함). 그래서 거절당할 자리는 아예 보내면 안 됨.
두 번 다 팔꿈치(관절 2)가 한계 135°(2.356rad)에 닿는 자리였음 — 아래 IK 로 그대로 재현됨.

URDF 값: bin_picking-main/vision/urdf_fk.py (wxai_follower.urdf) 와 같음.
손끝 = link_6 원점 + link_6 기준 TOOL_M. 1.104 실측 두 자세(G4 새·옛)의 드라이버 손끝 x·z 에 맞춘 값
(오차 1mm 안).
"""
from __future__ import annotations

import math

import numpy as np

_XYZ = [(0.0, 0.0, 0.05725), (0.02, 0.0, 0.04625), (-0.264, 0.0, 0.0),
        (0.245, 0.0, 0.06), (0.06775, 0.0, 0.0455), (0.02895, 0.0, -0.0455)]
_AXIS = [(0, 0, 1), (0, 1, 0), (0, -1, 0), (0, -1, 0), (0, 0, -1), (1, 0, 0)]
TOOL_M = (0.1571, 0.0, -0.0066)
# 관절 한계 (rad) — arm_server WXAI_DEFAULT_LIMITS 와 같음
LIMITS = [(-math.pi, math.pi), (0.0, math.pi), (0.0, 2.3561945),
          (-1.5707964, 1.5707964), (-1.5707964, 1.5707964), (-math.pi, math.pi)]
# 한계에서 이만큼 안쪽까지만 '갈 수 있음'. 실기: 팔꿈치 2.264rad 성공, 2.356(한계)에서 거절.
LIMIT_MARGIN_RAD = 0.02


def _rot(axis, a: float) -> np.ndarray:
    x, y, z = axis
    c, s, C = math.cos(a), math.sin(a), 1 - math.cos(a)
    return np.array([[c + x * x * C, x * y * C - z * s, x * z * C + y * s],
                     [y * x * C + z * s, c + y * y * C, y * z * C - x * s],
                     [z * x * C - y * s, z * y * C + x * s, c + z * z * C]])


def fk(q) -> tuple:
    """관절 6개 → (손끝 위치 xyz m, 손끝 회전행렬 3x3), 베이스 기준."""
    R, p = np.eye(3), np.zeros(3)
    for xyz, ax, a in zip(_XYZ, _AXIS, q[:6]):
        p = p + R @ np.array(xyz)
        R = R @ _rot(ax, float(a))
    return p + R @ np.array(TOOL_M), R


def _rotvec(R: np.ndarray) -> np.ndarray:
    c = max(-1.0, min(1.0, (np.trace(R) - 1) / 2))
    a = math.acos(c)
    if a < 1e-9:
        return np.zeros(3)
    v = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])
    return v / (2 * math.sin(a)) * a if a < math.pi - 1e-6 else v * 0 + a


def ik(p_goal, R_goal, q0, seeds=()) -> tuple:
    """손끝 자세 → 관절 6개 (관절 한계 안에서 최소자승). 반환 (q, 위치 오차 mm, 방향 오차 °).
    q0 에서 풀고, 안 맞으면 seeds 에서도 풀어 가장 잘 맞는 해. 한계 근처에서 한 시작점은 막힐 수 있음."""
    from scipy.optimize import least_squares

    lo = np.array([a for a, _ in LIMITS])
    hi = np.array([b for _, b in LIMITS])
    g = np.asarray(p_goal, dtype=float)

    def err(qq):
        p, R = fk(qq)
        return np.r_[(p - g) * 1000.0, _rotvec(R.T @ R_goal) * 200.0]   # mm, 1° ≈ 3.5

    best = None
    for s in (q0, *seeds):
        r = least_squares(err, np.clip(np.asarray(s[:6], dtype=float), lo + 1e-9, hi - 1e-9), bounds=(lo, hi),
                          xtol=1e-10, ftol=1e-10)
        ep, eo = float(np.linalg.norm(r.fun[:3])), math.degrees(float(np.linalg.norm(r.fun[3:])) / 200.0)
        if best is None or ep + eo < best[1] + best[2]:
            best = (r.x, ep, eo)
        if ep < 0.1 and eo < 0.05:
            break
    return best


def reachable(q, margin: float = LIMIT_MARGIN_RAD) -> bool:
    return all(lo + margin <= v <= hi - margin for v, (lo, hi) in zip(q, LIMITS))


def plan_offsets(joints, offsets_mm, lift_mm: float, samples: int = 4) -> list:
    """저장 자세(관절 6개) 손끝 + (0,0,lift) = 기준. 기준 + 오프셋(mm) 자리마다 갈 수 있는지.
    자리로 가는 직선 경로도 samples 개로 나눠 확인 (드라이버도 출발 전에 경로를 확인함).
    반환: [(offset, ok, 이유)] — ok 인 자리만 보내면 됨. 경로는 '직전에 실제로 간 자리'에서 이어짐."""
    p0, R0 = fk(joints)
    base = p0 + np.array([0.0, 0.0, lift_mm / 1000.0])
    q_prev, p_prev = np.array(joints[:6], dtype=float), p0
    out = []
    # 첫 이동: 저장 자세 → 기준 (수직으로 올라감)
    seeds = (np.array(joints[:6], dtype=float),)
    q_lift = q_prev
    for s in range(1, samples + 1):
        q_lift, ep, eo = ik(p0 + (base - p0) * s / samples, R0, q_lift, seeds)
    q_prev, p_prev = q_lift, base
    for off in offsets_mm:
        goal = base + np.array([off[0], off[1], off[2] - lift_mm]) / 1000.0
        q, why = segment(q_prev, p_prev, goal, R0, seeds, samples)
        ok = not why
        out.append((tuple(off), ok, why))
        if ok:
            q_prev, p_prev = q, goal
    return out


def segment(q_start, p_start, p_goal, R0, seeds=(), samples: int = 4) -> tuple:
    """p_start → p_goal 직선(방향 R0 고정)을 samples 개로 나눠 IK. 반환 (끝 관절, 못 가면 이유 / 되면 "")."""
    q = q_start
    for s in range(1, samples + 1):
        q, ep, eo = ik(np.asarray(p_start) + (np.asarray(p_goal) - p_start) * s / samples, R0, q, seeds)
        if ep > 1.0 or eo > 0.5:
            return q, "IK 안 풀림 (%.0fmm 모자람)" % ep
        if not reachable(q):
            bad = [i for i, (v, (lo, hi)) in enumerate(zip(q, LIMITS))
                   if not lo + LIMIT_MARGIN_RAD <= v <= hi - LIMIT_MARGIN_RAD]
            return q, "관절 %s 한계 근처" % ",".join(map(str, bad))
    return q, ""


def end_lift_ok(joints, offsets_ok_mm, lift_mm: float, top_mm: float) -> bool:
    """스캔 끝에 마지막 자리에서 top 높이로 올라가는 직선이 갈 수 있는지 (offsets_ok_mm = 실제로 간 자리들)."""
    if not offsets_ok_mm:
        return True
    p0, R0 = fk(joints)
    base = p0 + np.array([0.0, 0.0, lift_mm / 1000.0])
    last = offsets_ok_mm[-1]
    p_last = base + np.array([last[0], last[1], last[2] - lift_mm]) / 1000.0
    p_top = base + np.array([last[0], last[1], top_mm - lift_mm]) / 1000.0
    seeds = (np.array(joints[:6], dtype=float),)
    q, ep, eo = ik(p_last, R0, joints, seeds)
    return not segment(q, p_last, p_top, R0, seeds)[1]
