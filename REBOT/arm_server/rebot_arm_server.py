#!/usr/bin/env python3
"""reBot B601-RS 팔 조작 서버 — arm_server.py(Trossen) 와 같은 HTTP 주소·형식이라 record_app.py 를 그대로 쓴다.

엣지PC(예: TX-EDGE-010, 리눅스) 에서 팔과 같은 PC 에 띄운다 → 제어 루프(200Hz)는 그 PC 안에서 돌고,
노트북↔엣지PC 네트워크가 느려도 움직임은 부드럽다 (네트워크는 버튼 명령·상태 표시에만 쓰임).

  ~/rebot_ws/.venv/bin/python rebot_arm_server.py            # 실제 팔 (PCAN can0, 화면에서 '연결')
  python rebot_arm_server.py --mock                           # 가짜 팔 (화면 확인·테스트용, Windows 도 됨)

필요: motorbridge, pinocchio(pin), 공식 reBotArm_control_py 저장소 (--repo, 기본 ~/rebot_ws/reBotArm_control_py)
      can0 은 미리 켜 둔다: sudo ip link set can0 type can bitrate 1000000 restart-ms 100 && sudo ip link set can0 up

제어 방식 (공식 저장소 config/rebotarm_rs.yaml 의 MIT 게인 그대로):
  - 매 틱 MIT 명령 = 목표 위치·속도 + kp/kd + 중력보상 토크(Pinocchio, 공식 tau_scale).
  - 목표는 5차(min-jerk) 궤적 — 출발·도착에서 속도·가속도 0 → 덜컥거리지 않음.
  - 켤 때 kp 를 1초에 걸쳐 0→공식값으로 올림 (그 자리에서 튀지 않음).

안전:
  - 연결만 해서는 안 움직인다 (지금 자세 그대로 유지).
  - 연결 전에 관절값이 URDF 한계(+여유) 밖이면 거부 → 영점(zero) 먼저.
  - 한 번에 한 동작만. 움직이는 중에는 다른 이동 명령 거부 (멈춤만 받음).
  - 조그는 한 번에 최대 MAX_STEP_DEG, 목표는 URDF 관절 한계 안으로 자름.
  - 추종 오차가 TRACK_ERR_DEG 를 넘으면 (부딪힘 등) 그 자리 유지로 바꿈.
  - 연결 끊기 = 슬립(전 관절 0 = 공식 원점, 접힌 자세) 으로 천천히 간 뒤 토크 끔.
  - 발열: 접힌 원점·홈은 팔꿈치가 6~7Nm 을 계속 버텨 과열한다 (2026-12-02 t_mos 72°C 로 보호 진입).
    오래 켜 둘 땐 /pose name=rest (쉼자세, 중력토크 합 0.12Nm) 로 두고, /iq 로 실제 전류를 확인한다.
  - 127.0.0.1 에서만 받는다. 멈춤은 비상정지 장치가 아니다 — 48V 전원 차단을 손 닿는 곳에.
"""
from __future__ import annotations

import argparse
import bisect
import csv
import json
import math
import os
import queue
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

DEFAULT_PORT = 8421
CTRL_HZ = 200.0
MAX_STEP_DEG = 30.0
MOVE_MAX_DEG = 70.0          # /move 한 번에 한 관절 최대 (보정 도구 등 프로그램 이동용)
MAX_SPEED_RAD_S = 0.6        # 궤적 최고 속도 (가장 많이 움직이는 관절)
MIN_MOVE_S = 1.0
KP_RAMP_S = 1.0
TRACK_ERR_DEG = 25.0
# 모터가 조용히 토크를 끊는 것 감시 (2026-12-02 밤 실제로 발생 — 아래 _watch_dead 주석)
DEAD_TAU_NM = 1.0                     # 이만큼 토크를 명령했는데
DEAD_HOLD_S = 2.0                     # 이 시간 동안 보고 토크가 전 관절 '정확히' 0 이면 꺼진 것으로 본다
TEMP_CLEAR_C = 50.0                   # 대피 뒤 이 온도까지 식으면 가드 재무장
TEMP_HOLD_S = 3.0                     # 노이즈 한 틱에 안 속게, 이 시간 이상 넘어야 대피
FEEDBACK_STALE_S = 0.3
LIMIT_MARGIN_DEG = 10.0
ANCHOR_WARN_DEG = 5.0
ANCHOR_TIMEOUT_S = 1.0
N = 7                        # 관절 6 + 그리퍼
# 직선(카테시안) 이동 — 라이브러리 IK·측지선 궤적으로 툴을 직선으로. 실제 팔(RebotBus)에서만.
EE_FRAME = "gripper_end"     # 공식 config/rebotarm_rs.yaml end_effector_frame
LINEAR_MAX_MM = 150.0        # 한 번에 직선 이동 최대 거리
LINEAR_SPEED_MS = 0.05       # 기본 직선 속도 (m/s) — secs 안 주면 거리/이속으로 시간 계산
LINEAR_DT = 0.02             # 궤적 샘플 간격(초) = IK 푸는 지점 간격 (50Hz)
LINEAR_MAX_KNOT_DEG = 2.0    # 한 지점(20ms) 사이 관절 변화 한계 — 넘으면 특이점 근처로 보고 거부
# 관절 이름 = 인덱스와 같은 번호 (J0 베이스 · J1 어깨 · J2 팔꿈치 · J3 손목피치 ·
#            J4 손목롤 · J5 손목회전 · 그리퍼 = 7번째, 모터ID 7).
# 2026-12-03 사용자 요청으로 부위 이름 대신 번호로 통일 — 로그·UI·에러메시지 전부 이 표기.
JOINT_NAMES = ("J0", "J1", "J2", "J3", "J4", "J5")
GRIP_NAME = "그리퍼"
JOINT_PART = ("베이스", "어깨", "팔꿈치", "손목피치", "손목롤", "손목회전")   # 참고용(부위)
# 공식 URDF(ReBot_Arm_RS.urdf) 관절 한계 (rad)
ARM_LIMITS = [(-2.79253, 2.79253), (0.0, 3.14159), (0.0, 3.14159),
              (-1.5708, 1.5708), (-1.5708, 1.5708), (-3.14159, 3.14159)]
# 공식 config/rebotarm_rs.yaml
TAU_SCALE = [1.0, 0.98, 0.98, 1.0, 1.0, 1.0]
SLEEP_POSE = [0.0] * 6                                   # 공식 원점 = 접힌 자세 (safe_home 과 같음)
HOME_POSE = [0.0, math.radians(45), math.radians(60), 0.0, 0.0, 0.0]   # 끝점 앞 0.33m·위 0.52m (URDF FK)
# 쉼 자세 — 피노치오 중력맵(computeGeneralizedGravity 전수 탐색)으로 고른 '무부하' 자세. 2026-12-02 과열 대책.
# 어깨 90°·팔꿈치 158°·손목피치 15° 에서 팔 무게중심이 어깨축 위로 올라와 자기 균형이 된다:
#   중력토크 어깨 -0.07 · 팔꿈치 +0.02 · 손목피치 +0.03 Nm (합 0.12) <- 접힌 원점은 팔꿈치만 6.76Nm.
# 유지 전류가 거의 안 흐르므로 토크를 켠 채 오래 둬도 발열이 없다. (과열 원인은 자세다 — 게인·모델 아님)
# 자기충돌: 비인접 링크쌍 충돌 없음 (URDF 기하로 확인, 홈->쉼 경로 포함). 첫 이동은 사람이 보는 앞에서.
REST_POSE = [0.0, math.radians(90), math.radians(158), math.radians(15), 0.0, 0.0]
# RobStride 파라미터 ID — 맵 확인됨 (0x7019 mechPos, 0x7017 limit_spd, 0x701E/1F/20 위치·속도 게인)
PARAM_IQF = 0x701A           # 필터된 q축 전류 (A) — 발열은 토크가 아니라 전류^2 로 나므로 이걸 봐야 한다
PARAM_VBUS = 0x701C          # 버스 전압 (V)
PARAM_ILIM = 0x7018          # 전류 제한 (A) — 지금 전류가 한계의 몇 % 인지 보려고
PARAM_TIMEOUT_MS = 20        # 파라미터 읽기는 CAN 질의·응답 -> 제어 루프가 한 틱에 최대 이만큼 늦어진다

# ── 정지 유지 보정 (2026-12-02) — 분해능 떨림 + 처짐 동시 대책 ─────────────
# 문제: 엔코더 1LSB(0.0224°) 가 피드백 바닥이라, 높은 kp 로 그 아래를 쫓으면 위치 노이즈가
#       토크 노이즈로 증폭된다(kp150 x 1LSB = 0.058Nm 가 그냥 들썩임). kp 를 낮추면 조용해지는
#       대신 처짐이 생긴다(실측: 어깨 kp150 에서 0.18°, kp60 에서 0.26°).
# 해법: 유지 중에는 kp 를 낮추고, 남는 처짐을 '느린 적분'으로 메운다. 적분은 여러 샘플을 평균하므로
#       양자화 노이즈가 상쇄된다 — 정확도는 얻고 노이즈는 안 얻는다. (공식 예제 10_..._lock.py 도 ki 씀)
#       평형에서 적분이 kp 몫을 대신하므로 발열은 늘지 않는다 (유지 토크 = 중력하중으로 고정).
# 와인드업 방어 4중: ① 유지 중에만 적분 — 움직이는 동안은 '동결'(쌓지도 줄이지도 않음).
#                      와인드업은 '이동 중 추종지연이 한 방향으로 쌓이는 것'이므로 안 쌓으면 생기지 않는다.
#                      0 으로 감쇠시키면 이동마다 보정을 잃고 도착 후 4~5초 처졌다 복귀한다(시뮬로 확인) →
#                      동결이 정답. 게다가 적분 몫은 hold 로 곱해 내보내므로 이동 중엔 출력에 안 섞인다.
#                   ② 데드밴드 1LSB (눈금만 쫓다 느린 헌팅 생기는 것 방지)
#                   ③ 관절별 클램프 + 조건부 적분 (부딪혀 막혔을 때 쌓였다 터지는 것 방지).
#                      클램프는 '필요한 양의 2~3배'로 작게 잡는다 — 막힘이 풀릴 때 쌓인 적분이
#                      풀리며 반대로 넘어가는 양이 (클램프-필요분)/kp 이기 때문 (시뮬: 1.5Nm 면 1.2° 넘어감).
#                      그보다 큰 외력은 추종오차 가드(TRACK_ERR_DEG)가 잡고 적분을 버린다.
#                   ④ 그리퍼 제외 (물건 물고 계속 조이면 부순다) · 피드백 이상이면 적분 정지
# kd: 느린 적분(Ti~1초)은 위상지연이 0.16Hz 대역에만 생겨 떨림(80~100Hz) 안정여유를 거의 안 깎는다.
#     그래서 stock 으로 시작한다. 0.5~3Hz 느린 출렁임이 보이면 /tune kd_scale 로 올린다
#     (kd 는 양자화 엔코더를 미분한 값에 곱하므로 올리면 떨림이 다시 커진다 — 필요한 만큼만).
INTEG_JOINTS = (1, 2, 3)              # 중력이 걸리는 관절만: 어깨·팔꿈치·손목피치 (베이스·롤·요는 토크 ~0)
ENC_LSB_RAD = math.radians(0.02235)   # 엔코더 1LSB 실측 (jrec 로그, 전 관절 동일하게 0.02235°)
HOLD_KP_RAMP_S = 0.4                  # 움직임<->유지 전환 때 kp 를 이 시간에 걸쳐 바꿈 (덜컥 방지)
# 적분 상한 (관절별). 실측 모델오차는 어깨 0.46 · 팔꿈치 0.30 · 손목 0.05Nm 이라 그 2~3배로 잡음.
INTEG_MAX_NM = [0.3, 0.8, 0.8, 0.5, 0.3, 0.3, 0.0]   # 그리퍼(J7)는 0 = 끔
# 런타임 노브 (/tune 으로 재시작 없이 바꿈 — 실팔 튜닝 세션에서 A/B 하려고)
TUNE = {"on": True,            # False = stock 동작 (kp 그대로·적분 없음) — 비교용
        "kp_scale": 0.4,       # 유지 중 kp 배율 (INTEG_JOINTS 에만): 150 -> 60, 50 -> 20
        "kd_scale": 1.0,       # 유지 중 kd 배율 (INTEG_JOINTS 에만)
        "ti_s": 1.0,           # 적분 시간. ki = kp_hold / ti_s  (크면 느리고 안전)
        "deadband_lsb": 1.0,   # 이 LSB 수 이하 오차는 적분 안 함
        # 아래 둘은 '움직일 때까지 포함한' 전체 배율 — 팔 관절 J0~J5 전부에 먼저 곱한다 (그리퍼 제외).
        # 발열 비교용: 움직임 중 게인이 전류에 얼마나 영향을 주는지 재려면 이걸로 바꾼다.
        "mv_kp_scale": 1.0,
        "mv_kd_scale": 1.0,
        # 온도 가드: 팔 관절 t_mos 가 이 값 이상이면 스스로 무부하 자세로 대피. 0 = 끔.
        # 72°C 에서 모터 과열보호가 걸리므로 그보다 충분히 아래로.
        "park_c": 65.0}
TUNE_RANGE = {"kp_scale": (0.1, 1.0), "kd_scale": (0.3, 3.0), "ti_s": (0.2, 20.0),
              "deadband_lsb": (0.0, 5.0),
              # 너무 낮추면 추종이 늘어져 TRACK_ERR_DEG 가드에 걸리고, 너무 높이면 양자화 노이즈가
              # 토크로 증폭돼 오히려 발열이 는다. 실팔 안전범위로 제한.
              "mv_kp_scale": (0.3, 1.2), "mv_kd_scale": (0.3, 2.0),
              "park_c": (0.0, 70.0)}       # 0 = 끔 (실험용). 70 초과는 보호점(72)에 너무 붙어서 금지
DEFAULT_REPO = os.path.expanduser("~/rebot_ws/reBotArm_control_py")
JREC_HZ = 100.0              # 관절 녹화 기본 빈도 (제어 200Hz 를 나눠서: 200/100/50/20/10)
JREC_MAX_S = 30 * 60         # 한 번에 최대 30분 (넘으면 자동 정지)
CAN_LOCK = "/tmp/rebot_can0.lock"   # can0 단독 사용 잠금 (RebotBus.connect)
# 그리퍼 모터(J7)는 0°(닫힘)~271°(열림)로 반 바퀴를 넘게 돈다. 모터는 켤 때 위치를 ±180° 안으로 잡아서,
# 그리퍼가 180° 넘게 열린 채 전원이 들어오면 모든 값이 -360° 밀린다 (2026-11-18: 닫힘이 -363°, 열림 266°가 -94°
# → 그 상태로 '닫기'(0°)를 눌러 열림 끝에 막혀 과부하 보호로 멈춤). 정상 0~271°, 밀림 -360~-89° 로 안 겹치므로
# 연결할 때 -45° 아래면 한 바퀴 더해 쓴다 (모터로 보낼 땐 다시 뺌).
GRIP_WRAP_BELOW_RAD = math.radians(-45.0)


def _env_float(name: str, default=None):
    v = os.environ.get(name)
    if v is not None and v.strip().lower() == "none":
        return None
    return float(v) if v not in (None, "") else default


# 그리퍼 실측 (2026-11-18, J7 영점 = 완전히 닫힘): 끝까지 벌림 +270.97° = 손가락 사이 80mm.
# 열기는 기계 끝에 밀어붙이지 않게 5° 덜 (≈78.5mm).
GRIP_OPEN_RAD = _env_float("REBOT_GRIP_OPEN_RAD", math.radians(266.0))
GRIP_CLOSE_RAD = _env_float("REBOT_GRIP_CLOSE_RAD", 0.0)


# ── 순수 함수 ────────────────────────────────────────────────────────────

def grip_turn_offset(raw: float) -> float:
    """연결할 때 읽은 그리퍼 원시값 → 더할 값 (0 또는 2π)."""
    return 2 * math.pi if raw == raw and raw < GRIP_WRAP_BELOW_RAD else 0.0


def _round_list(v, nd: int = 2):
    if not v:
        return None
    return [None if x != x else round(float(x), nd) for x in v]


def clamp_to_limits(q: list, limits: list) -> tuple:
    out, cut = list(q), []
    for i, (lo, hi) in enumerate(limits):
        if i < len(out) and not lo <= out[i] <= hi:
            out[i] = min(hi, max(lo, out[i]))
            cut.append(i)
    return out, cut


def out_of_limits(q: list, limits: list, margin: float) -> list:
    return [i for i, (lo, hi) in enumerate(limits) if i < len(q) and not lo - margin <= q[i] <= hi + margin]


def move_time(cur: list, goal: list) -> float:
    """min-jerk 최고 속도 = 1.875·거리/시간 → 그 값이 MAX_SPEED 이하가 되는 시간."""
    d = max((abs(g - c) for g, c in zip(goal, cur)), default=0.0)
    return max(MIN_MOVE_S, 1.875 * d / MAX_SPEED_RAD_S)


class MinJerk:
    """q0 → q1, 시간 T 의 5차 궤적. sample(t) = (위치, 속도)."""

    def __init__(self, q0: list, q1: list, T: float, t0: float):
        self.q0, self.q1, self.T, self.t0 = list(q0), list(q1), max(1e-3, float(T)), t0

    @classmethod
    def hold(cls, q: list, t0: float) -> "MinJerk":
        return cls(q, q, 1e-3, t0)

    def done(self, now: float) -> bool:
        return self.q0 == self.q1 or now - self.t0 >= self.T   # 유지(hold)는 늘 끝난 것

    def sample(self, now: float) -> tuple:
        s = min(1.0, max(0.0, (now - self.t0) / self.T))
        p = 10 * s**3 - 15 * s**4 + 6 * s**5
        dp = (30 * s**2 - 60 * s**3 + 30 * s**4) / self.T if s < 1.0 else 0.0
        return ([a + (b - a) * p for a, b in zip(self.q0, self.q1)],
                [(b - a) * dp for a, b in zip(self.q0, self.q1)])


class CartPath:
    """미리 푼 관절 궤적 (직선 카테시안용). MinJerk 과 같은 인터페이스(sample/done/T/t0/q1).

    ts: 상대시간(0..T) 오름차순, qs: 각 시간의 팔 6관절(rad), grip: 그리퍼 고정값.
    제어 루프는 매 틱 sample(now) 으로 (목표 7관절, 속도 7) 을 받아 중력보상·송출한다.
    IK 는 명령 전에 전부 풀어 두므로 움직이는 중 IK 실패가 없다.
    """

    def __init__(self, ts: list, qs: list, grip: float, t0: float):
        self.ts = [float(t) for t in ts]
        self.qs = [list(map(float, q)) for q in qs]
        self.grip = float(grip)
        self.t0 = float(t0)
        self.T = self.ts[-1] if self.ts else 1e-3
        self.q1 = list(self.qs[-1]) + [self.grip]      # 도착 목표(7) — anchoring/표시용

    def done(self, now: float) -> bool:
        return now - self.t0 >= self.T

    def sample(self, now: float) -> tuple:
        s = now - self.t0
        if s <= 0.0:
            return list(self.qs[0]) + [self.grip], [0.0] * N
        if s >= self.T or len(self.qs) < 2:
            return list(self.qs[-1]) + [self.grip], [0.0] * N
        i = bisect.bisect_right(self.ts, s) - 1
        i = max(0, min(i, len(self.ts) - 2))
        t0_, t1_ = self.ts[i], self.ts[i + 1]
        dt = max(1e-9, t1_ - t0_)
        a = (s - t0_) / dt
        q0_, q1_ = self.qs[i], self.qs[i + 1]
        q = [q0_[k] + (q1_[k] - q0_[k]) * a for k in range(6)]
        dq = [(q1_[k] - q0_[k]) / dt for k in range(6)]
        return q + [self.grip], dq + [0.0]


def plan_linear_path(pin, model, data, eid, q6, dpos_m, duration, dt=LINEAR_DT):
    """현재 관절 q6 에서 툴(EE_FRAME)을 base 좌표 dpos_m=[dx,dy,dz](m) 만큼 직선 이동하는
    관절 궤적 (ts, qs) 반환. 자세(회전)는 유지. 측지선 궤적 → 지점마다 IK. 실패 시 RuntimeError.
    """
    import numpy as np
    if DEFAULT_REPO not in sys.path:
        sys.path.insert(0, DEFAULT_REPO)
    from reBotArm_control_py.trajectory.sampler import plan_cartesian_geodesic_trajectory, TrajPlanParams
    from reBotArm_control_py.kinematics.inverse_kinematics import solve_ik, IKParams
    nq = model.nq
    full = np.zeros(nq)
    full[:6] = q6
    pin.forwardKinematics(model, data, full)
    pin.updateFramePlacements(model, data)
    M0 = pin.SE3(data.oMf[eid])
    target = pin.SE3(M0.rotation, M0.translation + np.asarray(dpos_m, float))
    res = plan_cartesian_geodesic_trajectory(M0, target, duration, TrajPlanParams(dt=dt))
    ikp = IKParams()
    ts, qs = [], []
    seed = np.asarray(q6, float).copy()
    for p in res.trajectory.points():
        r = solve_ik(model, data, eid, p.pose, seed.copy(), ikp, controlled_joints=6)
        if not r.success:
            raise RuntimeError("직선 경로 IK 실패 (t=%.2f초, 오차 %.1e) — 범위 밖/특이점" % (p.time, r.error))
        q = np.asarray(r.q, float)[:6]
        qs.append([float(v) for v in q])
        ts.append(float(p.time))
        seed = q
    return ts, qs


# ── 버스 (실제 / 가짜) ───────────────────────────────────────────────────

class RebotBus:
    """공식 reBotArm_control_py 의 RebotArm(motorbridge) 을 감싼다."""

    def __init__(self, repo: str = DEFAULT_REPO, hw_yaml: str = "rebotarm_rs.yaml"):
        if repo not in sys.path:
            sys.path.insert(0, repo)
        from reBotArm_control_py.actuator import RebotArm   # noqa: E402
        import pinocchio as pin                              # noqa: E402
        self.pin = pin
        self.r = RebotArm(hw_yaml)
        self.model = pin.buildModelFromUrdf(os.path.join(repo, "urdf/RS/urdf/ReBot_Arm_RS.urdf"))
        self.data = self.model.createData()
        self.kp = self.kd = None
        self.g_off = 0.0            # 그리퍼 한 바퀴 보정 (read_mech 에서 정함)

    def connect(self) -> None:
        # can0 은 한 프로세스만: 다른 프로그램이 연결을 열었다 닫으면(disconnect = 전체 토크 끔) 들고 있던 팔이 떨어진다
        # (2026-11-18 실제로 홈 자세에서 떨어짐). 같은 잠금을 쓰는 프로그램끼리는 두 번째가 바로 실패한다.
        import fcntl
        self._lock = open(CAN_LOCK, "w")
        try:
            fcntl.flock(self._lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except OSError:
            self._lock.close()
            self._lock = None
            raise RuntimeError("다른 프로그램이 can0 을 쓰는 중 (%s) — 그 프로그램을 끝내고 다시" % CAN_LOCK)
        self.r.connect()
        g, a = self.r.gripper, self.r.arm
        self.kp = [float(v) for v in a._mit_kp] + [float(v) for v in g._mit_kp]
        self.kd = [float(v) for v in a._mit_kd] + [float(v) for v in g._mit_kd]

    def read(self, request: bool) -> tuple:
        """(위치 7, 다 받았는지)."""
        if request:
            for m in self.r._motor_map.values():
                try:
                    m.request_feedback()
                except Exception:
                    pass
        for c in self.r._ctrl_map.values():
            try:
                c.poll_feedback_once()
            except Exception:
                pass
        q, vel, torq, temp, trot, ok = [], [], [], [], [], True
        fault, mstat = [], []
        nan = float("nan")
        for jc in self.r._all_joints:
            st = self.r._motor_map[jc.name].get_state()
            ok = ok and st is not None
            q.append(float(st.pos) if st is not None else nan)
            vel.append(float(getattr(st, "vel", nan)) if st is not None else nan)
            torq.append(float(getattr(st, "torq", nan)) if st is not None else nan)
            temp.append(float(getattr(st, "t_mos", nan)) if st is not None else nan)
            trot.append(float(getattr(st, "t_rotor", nan)) if st is not None else nan)
            fault.append(int(getattr(st, "fault_code", 0) or 0) if st is not None else -1)
            mstat.append(int(getattr(st, "status_code", 0) or 0) if st is not None else -1)
        # 관절 녹화·상태용 (마지막 피드백). temp = 드라이버 MOSFET(t_mos), temp_rot = 로터(t_rotor).
        # 2026-12-02 과열은 t_mos 72°C 에서 보호가 걸렸다 — 권선이 아니라 드라이버 쪽 온도다.
        # fault/mstat = 모터가 보고하는 고장·상태 코드 (0 = 정상). 2026-12-02 밤 모터가 조용히
        # 토크를 끊었을 때 이 값을 아무 데도 안 남겨서 원인을 사후에 증명할 수 없었다 — 그래서 저장한다.
        self.vel, self.torq, self.temp, self.temp_rot = vel, torq, temp, trot
        self.fault, self.mstat = fault, mstat
        if len(q) > 6:
            q[6] += self.g_off
        return q, ok

    def read_mech(self) -> tuple:
        """토크 켜기 전 위치: 피드백 프레임은 켜야 오므로 파라미터 0x7019(mechPos)로 읽는다."""
        q, ok = [], True
        for jc in self.r._all_joints:
            try:
                q.append(float(self.r._motor_map[jc.name].robstride_get_param_f32(0x7019, 300)))
            except Exception:
                q.append(float("nan"))
                ok = False
        if len(q) > 6:
            self.g_off = grip_turn_offset(q[6])
            q[6] += self.g_off
        return q, ok

    def gravity(self, q6: list) -> list:
        import numpy as np
        q = np.zeros(self.model.nq)
        q[:6] = q6
        g = self.pin.computeGeneralizedGravity(self.model, self.data, q)
        return [float(g[i]) * TAU_SCALE[i] for i in range(6)]

    def read_param(self, idx: int, pid: int, timeout_ms: int = PARAM_TIMEOUT_MS) -> float:
        """모터 파라미터 한 개 읽기 (CAN 질의·응답).
        반드시 제어 루프 안에서만 쓸 것 — can0 은 한 프로세스 전용이라 옆 스크립트로 읽으면 팔이 떨어진다."""
        jc = self.r._all_joints[idx]
        return float(self.r._motor_map[jc.name].robstride_get_param_f32(pid, timeout_ms))

    def plan_linear(self, q6, dpos_m, duration, dt=LINEAR_DT):
        eid = self.model.getFrameId(EE_FRAME)
        if eid >= self.model.nframes:
            raise RuntimeError("EE 프레임 '%s' 없음 (URDF 확인)" % EE_FRAME)
        return plan_linear_path(self.pin, self.model, self.data, eid, q6, dpos_m, duration, dt)

    def enable(self) -> None:
        self.r.arm.mode_mit()
        self.r.gripper.mode_mit()
        self.r.enable_all()

    def send(self, q, dq, kp, kd, tau) -> None:
        self.r.arm.send_mit(q[:6], dq[:6], kp[:6], kd[:6], tau[:6])
        self.r.gripper.send_mit([v - self.g_off for v in q[6:]], dq[6:], kp[6:], kd[6:], tau[6:])

    def disable(self) -> None:
        self.r.disable_all()

    def close(self) -> None:
        try:
            self.r.disconnect()
        finally:
            if getattr(self, "_lock", None) is not None:
                self._lock.close()          # 잠금 풀림
                self._lock = None


class FakeBus:
    """가짜 팔: 명령 위치를 1차 지연으로 따라감."""

    def __init__(self, start=None):
        self.q = list(start or [0.0, 0.3, 0.5, 0.0, 0.0, 0.0, 0.0])
        self.cmd = list(self.q)
        self.enabled = False
        self.kp, self.kd = [50, 150, 150, 50, 50, 50, 50], [3, 10, 10, 5, 4, 4, 4]
        self.sent = 0
        self.vel, self.torq = [0.0] * len(self.q), [0.0] * len(self.q)
        self.temp = [35.0] * len(self.q)        # 드라이버 온도 흉내 (화면·테스트용)
        self.temp_rot = [30.0] * len(self.q)

    def connect(self) -> None:
        pass

    def read_mech(self) -> tuple:
        return list(self.q), True

    def read(self, request: bool) -> tuple:
        if self.enabled:
            new = [a + (b - a) * 0.3 for a, b in zip(self.q, self.cmd)]
            self.vel = [(b - a) * CTRL_HZ for a, b in zip(self.q, new)]
            self.q = new
        return list(self.q), True

    def gravity(self, q6: list) -> list:
        return [0.0] * 6

    def read_param(self, idx: int, pid: int, timeout_ms: int = PARAM_TIMEOUT_MS) -> float:
        return {PARAM_IQF: 1.5 + 0.1 * idx, PARAM_VBUS: 48.2, PARAM_ILIM: 23.0}.get(pid, float("nan"))

    def plan_linear(self, q6, dpos_m, duration, dt=LINEAR_DT):
        if getattr(self, "_model", None) is None:
            import pinocchio as pin
            self._pin = pin
            self._model = pin.buildModelFromUrdf(os.path.join(DEFAULT_REPO, "urdf/RS/urdf/ReBot_Arm_RS.urdf"))
            self._data = self._model.createData()
        eid = self._model.getFrameId(EE_FRAME)
        if eid >= self._model.nframes:
            raise RuntimeError("EE 프레임 '%s' 없음" % EE_FRAME)
        return plan_linear_path(self._pin, self._model, self._data, eid, q6, dpos_m, duration, dt)

    def enable(self) -> None:
        self.enabled = True

    def send(self, q, dq, kp, kd, tau) -> None:
        self.cmd, self.sent = list(q), self.sent + 1

    def disable(self) -> None:
        self.enabled = False

    def close(self) -> None:
        pass


# ── 관절 녹화 ──────────────────────────────────────────────────────────

JREC_HEADER = (["wall_time_ns", "t_s", "fb_ok", "busy", "kp_scale"]
               + ["q%d" % j for j in range(1, N + 1)]          # 측정 위치 rad (J7 = 그리퍼 모터)
               + ["dq%d" % j for j in range(1, N + 1)]         # 측정 속도 rad/s
               + ["tau%d" % j for j in range(1, N + 1)]        # 측정 토크 Nm
               + ["qcmd%d" % j for j in range(1, N + 1)]       # 명령 위치 rad
               + ["dqcmd%d" % j for j in range(1, N + 1)]      # 명령 속도 rad/s
               + ["taucmd%d" % j for j in range(1, N + 1)]     # 보낸 앞먹임 토크 = 중력보상 + 적분 Nm
               + ["integ%d" % j for j in range(1, N + 1)]      # 그 중 적분 몫 Nm (유지 처짐 보정)
               + ["hold"])                                     # 0 = 움직임(stock kp) ~ 1 = 유지(낮은 kp)


class JointRecorder:
    """제어 루프가 넣는 줄을 따로 쓰는 스레드가 CSV 로 (디스크 쓰기가 200Hz 루프를 막지 않게)."""

    def __init__(self, base_dir: str):
        self.base_dir = base_dir
        self.on = False
        self.path = ""
        self.rows = 0
        self.hz = JREC_HZ
        self.decim = 2
        self.t0 = 0.0
        self.t_end = 0.0
        self.q: queue.Queue = queue.Queue(maxsize=20000)
        self.dropped = 0
        self._thread = None

    def start(self, hz: float = JREC_HZ, note: str = "", meta: dict | None = None) -> dict:
        if self.on:
            raise RuntimeError("관절 녹화 이미 하는 중")
        hz = float(hz or JREC_HZ)
        if not 1.0 <= hz <= CTRL_HZ:
            raise ValueError("녹화 빈도는 1~%d Hz" % CTRL_HZ)
        decim = max(1, int(round(CTRL_HZ / hz)))
        stamp = time.strftime("%Y%m%d_%H%M%S")
        d = os.path.join(self.base_dir, "joints", stamp)
        os.makedirs(d, exist_ok=True)
        joints = {n: JOINT_PART[i] for i, n in enumerate(JOINT_NAMES)}
        joints["J7"] = "그리퍼 모터"
        info = {"robot": "reBot B601-RS", "start": stamp, "hz": CTRL_HZ / decim, "note": note,
                "columns": JREC_HEADER, "joints": joints,
                "units": {"q, qcmd": "rad", "dq, dqcmd": "rad/s", "tau, taucmd": "Nm",
                          "t_s": "녹화 시작부터 초", "wall_time_ns": "PC 시각 (영상 csv 와 같은 기준)",
                          "fb_ok": "그 틱에 모터 7개 피드백을 다 받았는지", "kp_scale": "켤 때 kp 램프 (1 = 공식값)"}}
        info.update(meta or {})
        with open(os.path.join(d, "info.json"), "w", encoding="utf-8") as f:
            json.dump(info, f, ensure_ascii=False, indent=1)
        self.path, self.rows, self.dropped = os.path.join(d, "joints.csv"), 0, 0
        self.hz, self.decim, self.t0 = CTRL_HZ / decim, decim, time.monotonic()
        self.q = queue.Queue(maxsize=20000)
        self.on = True
        self._thread = threading.Thread(target=self._writer, args=(self.path, self.q), name="jrec", daemon=True)
        self._thread.start()
        return self.status()

    def push(self, row: list) -> None:
        if not self.on:
            return
        if time.monotonic() - self.t0 > JREC_MAX_S:
            self.stop()
            return
        try:
            self.q.put_nowait(row)
        except queue.Full:
            self.dropped += 1

    def stop(self) -> dict:
        if self.on:
            self.on = False
            self.t_end = time.monotonic()
            self.q.put(None)
            if self._thread is not None and self._thread is not threading.current_thread():
                self._thread.join(timeout=3.0)
        return self.status()

    def _writer(self, path: str, q: queue.Queue) -> None:
        with open(path, "w", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            w.writerow(JREC_HEADER)
            last_flush = time.monotonic()
            while True:
                try:
                    row = q.get(timeout=0.5)
                except queue.Empty:
                    row = ""
                if row is None:
                    break
                if row:
                    w.writerow(row)
                    self.rows += 1
                if time.monotonic() - last_flush > 0.5:
                    f.flush()
                    last_flush = time.monotonic()

    def status(self) -> dict:
        end = time.monotonic() if self.on else self.t_end
        return {"on": self.on, "path": self.path, "rows": self.rows, "hz": self.hz,
                "secs": round(max(0.0, end - self.t0), 1) if self.path else 0.0, "dropped": self.dropped}


def _f(v) -> str:
    return "" if v != v else "%.5f" % v


# ── 팔 ──────────────────────────────────────────────────────────────────

class Arm:
    def __init__(self, make_bus):
        self.make_bus = make_bus
        self.bus = None
        self.lock = threading.RLock()
        self.traj: MinJerk | None = None
        self.q_meas: list | None = None
        self.last_fb = 0.0
        self.t_enable = 0.0
        self.anchoring = False
        self.running = False
        self.thread: threading.Thread | None = None
        self.loop_hz = 0.0
        self.msg = "연결 안 됨"
        self.log: list = []
        self.label = ""
        self.jrec = JointRecorder(os.environ.get("WXAI_RECORD_DIR") or os.path.expanduser("~/rebot_ws/record"))
        self.tick_n = 0
        # 전류·전압 읽기 (발열 원인 추적용). HTTP(/iq) 로 요청하면 제어 루프가 한 틱에 하나씩 읽어 채운다.
        self.iq = [float("nan")] * N
        self.ilim = [float("nan")] * N
        self.vbus = float("nan")
        self.iq_t = 0.0
        self.iq_req: list = []
        self.iq_evt = threading.Event()
        # 유지 보정 상태
        self.integ = [0.0] * N        # 관절별 적분 토크 (Nm)
        self.hold_f = 1.0             # 0 = 움직임 ~ 1 = 유지 (HOLD_KP_RAMP_S 로 천천히 전환)
        self.dead_s = 0.0             # 보고 토크가 0 인 채로 흐른 시간 (초)
        self.dead = False             # True = 모터가 토크를 끊었다고 판단
        self.fault_seen = None        # 마지막으로 로그에 남긴 고장코드
        self.hot_s = 0.0              # park_c 를 넘긴 채 흐른 시간 (초)
        self.parked_hot = False       # True = 과열로 대피시킨 상태 (식을 때까지 재무장 안 함)
        self.t_tick = 0.0             # 지난 틱 시각 (적분 dt 용)

    def _say(self, text: str) -> None:
        self.msg = text
        self.log.append(time.strftime("%H:%M:%S ") + text)
        del self.log[:-40]
        print(text, flush=True)

    def connected(self) -> bool:
        return self.bus is not None

    def busy(self) -> bool:
        return self.traj is not None and not self.traj.done(time.monotonic())

    def status(self) -> dict:
        with self.lock:
            left = 0.0
            if self.traj is not None:
                left = max(0.0, self.traj.T - (time.monotonic() - self.traj.t0))
            return {"connected": self.bus is not None, "ip": "can0" if self.bus else "", "joints": self.q_meas,
                    "busy": self.busy(), "busy_left": round(left, 1), "msg": self.msg, "log": self.log[-12:],
                    "names": JOINT_NAMES, "max_step_deg": MAX_STEP_DEG, "time_ns": time.time_ns(),
                    "loop_hz": round(self.loop_hz, 1), "robot": "reBot B601-RS",
                    "grip_ready": GRIP_OPEN_RAD is not None and GRIP_CLOSE_RAD is not None,
                    "grip_rad": [GRIP_CLOSE_RAD, GRIP_OPEN_RAD], "jrec": self.jrec.status(),
                    # 모터 피드백 토크(Nm)·드라이버 온도(°C) — 발열 확인용 (없으면 None)
                    "torq": _round_list(getattr(self.bus, "torq", None)), "temp": _round_list(getattr(self.bus, "temp", None)),
                    # temp = 드라이버 MOSFET(t_mos, 과열보호가 걸리는 쪽) · temp_rotor = 로터(t_rotor)
                    "temp_rotor": _round_list(getattr(self.bus, "temp_rot", None)),
                    # 모터 고장·상태 코드 (0 = 정상) · dead = 명령은 가는데 보고 토크가 전 관절 0
                    "fault": getattr(self.bus, "fault", None), "mstat": getattr(self.bus, "mstat", None),
                    "dead": self.dead, "parked_hot": self.parked_hot,
                    # /iq 로 읽은 실제 전류(A). 한 번도 안 읽었으면 전부 None
                    "iq": _round_list(self.iq), "iq_age_s": round(time.time() - self.iq_t, 1) if self.iq_t else None,
                    # 유지 보정: integ = 적분이 메우고 있는 토크(Nm), hold = 0 움직임 ~ 1 유지
                    "integ": _round_list(self.integ), "hold": round(self.hold_f, 2), "tune": dict(TUNE)}

    # 연결 ---------------------------------------------------------------
    def connect(self, ip=None) -> dict:
        with self.lock:
            if self.bus is not None:
                raise RuntimeError("이미 연결됨")
            self._say("CAN 연결 중… (can0)")
            bus = self.make_bus()
            try:
                bus.connect()
                q, ok = None, False
                for _ in range(3):
                    q, ok = bus.read_mech()
                    if ok:
                        break
                    time.sleep(0.1)
                if not ok:
                    miss = [(JOINT_NAMES[i] if i < 6 else GRIP_NAME)
                            for i, v in enumerate(q or []) if v != v]
                    raise RuntimeError("모터 응답 없음 (%s) — 48V 전원·CAN 선 확인" % ",".join(miss))
                if getattr(bus, "g_off", 0.0):
                    self._say("그리퍼 값이 한 바퀴(-360°) 밀려 있어 보정함 (켤 때 그리퍼가 180° 넘게 열려 있었음)")
                bad = out_of_limits(q[:6], ARM_LIMITS, math.radians(LIMIT_MARGIN_DEG))
                if bad:
                    raise RuntimeError("관절 %s 값이 URDF 한계 밖 (%s°) — 공식 원점 자세에서 영점(zero) 먼저"
                                       % (",".join(JOINT_NAMES[i] for i in bad),
                                          ",".join("%.0f" % math.degrees(q[i]) for i in bad)))
                now = time.monotonic()
                self.traj = MinJerk.hold(q, now)
                self.q_meas, self.last_fb = q, now
                bus.enable()
                # 켠 뒤 첫 피드백이 올 때까지 kp=0 (중력보상·감쇠만) → 피드백 위치로 기준을 다시 잡고 kp 를 올린다
                self.anchoring, self.t_enable = True, time.monotonic()
            except Exception as e:
                self._say("연결 실패: %s" % e)
                try:
                    bus.close()
                except Exception:
                    pass
                raise RuntimeError("연결 실패: %s" % e)
            self.bus = bus
            self.running = True
            self.integ, self.hold_f, self.t_tick = [0.0] * N, 1.0, 0.0
            self.thread = threading.Thread(target=self._loop, name="rebot-ctrl", daemon=True)
            self.thread.start()
            self._say("연결됨 — 지금 자세 유지 (kp 1초에 걸쳐 올림)")
            return self.status()

    # 제어 루프 -----------------------------------------------------------
    def _loop(self) -> None:
        dt = 1.0 / CTRL_HZ
        t_prev = time.perf_counter()
        while self.running:
            t0 = time.perf_counter()
            self.loop_hz = 0.9 * self.loop_hz + 0.1 / max(t0 - t_prev, 1e-6)
            t_prev = t0
            try:
                self._tick()
            except Exception as e:   # 루프는 죽지 않게: 알리고 계속 (명령은 다음 틱에)
                self._say("제어 틱 오류: %s" % e)
                time.sleep(0.05)
            time.sleep(max(0.0, dt - (time.perf_counter() - t0)))

    def _tick(self) -> None:
        bus = self.bus
        if bus is None:
            return
        now = time.monotonic()
        q, ok = bus.read(request=False)
        with self.lock:
            if self.anchoring:
                if ok:
                    diff = max(abs(a - b) for a, b in zip(q[:6], self.traj.q1[:6]))
                    if diff > math.radians(ANCHOR_WARN_DEG):
                        self._say("주의: 켜기 전(mechPos)·켠 뒤(피드백) 위치 차이 %.0f° — 피드백 기준으로 유지"
                                  % math.degrees(diff))
                    self.traj = MinJerk.hold(q, now)
                    self.anchoring, self.t_enable = False, now
                    self._say("피드백 받음 — kp 올리는 중")
                elif now - self.t_enable > ANCHOR_TIMEOUT_S:
                    self._say("켠 뒤 %.1f초 동안 피드백 없음 — 토크 끔" % ANCHOR_TIMEOUT_S)
                    self.running = False
                    for f in (bus.disable, bus.close):
                        try:
                            f()
                        except Exception:
                            pass
                    self.bus, self.traj = None, None
                    return
            if ok:
                self.q_meas, self.last_fb = q, now
            elif now - self.last_fb > FEEDBACK_STALE_S and "피드백" not in self.msg:
                self._say("모터 피드백 끊김 (%.1f초) — 마지막 목표 유지" % (now - self.last_fb))
            qd, dqd = self.traj.sample(now)
            if ok and self.busy():
                err = max(abs(a - b) for a, b in zip(q[:6], qd[:6]))
                if err > math.radians(TRACK_ERR_DEG):
                    self.traj = MinJerk.hold(q, now)
                    qd, dqd = list(q), [0.0] * N
                    self.integ = [0.0] * N
                    self._say("추종 오차 %.0f° — 부딪힘? 그 자리 유지로 바꿈 (적분 버림)" % math.degrees(err))
        dt = now - self.t_tick if self.t_tick else 1.0 / CTRL_HZ
        self.t_tick = now
        dt = min(max(dt, 0.0), 5.0 / CTRL_HZ)      # 틱이 밀렸을 때 적분이 튀지 않게 상한
        ramp = 0.0 if self.anchoring else min(1.0, (now - self.t_enable) / KP_RAMP_S)
        hold = self._hold_blend(dt)
        kp, kd = self._hold_gains(bus, ramp, hold)
        tau = self._hold_torque(bus.gravity(qd[:6]) + [0.0] * (N - 6), q, qd, kp, ok, hold, dt)
        bus.send(qd, dqd, kp, kd, tau)
        self._watch_dead(bus, ok, tau, kp, ramp, dt)
        self._watch_temp(bus, ok, dt)
        self._serve_param_reads(bus)
        self.tick_n += 1
        if self.jrec.on and self.tick_n % self.jrec.decim == 0:
            nan = [float("nan")] * N
            vel = getattr(bus, "vel", None) or nan
            torq = getattr(bus, "torq", None) or nan
            self.jrec.push([time.time_ns(), "%.4f" % (time.monotonic() - self.jrec.t0), int(ok), int(self.busy()),
                            "%.3f" % ramp]
                           + [_f(v) for v in list(q) + list(vel) + list(torq) + list(qd) + list(dqd) + list(tau)]
                           + [_f(v) for v in self.integ] + ["%.3f" % hold])

    def _watch_dead(self, bus, ok: bool, tau: list, kp: list, ramp: float, dt: float) -> None:
        """모터가 조용히 토크를 끊은 것을 잡아서 알린다 (일부러 끄지는 않는다).

        2026-12-02 밤: 접힌 원점에 토크 켠 채로 뒀더니(팔꿈치 6.35Nm · 8A) 어느 순간 모터가
        전 관절 토크 0 으로 떨어졌는데, 서버는 16시간 동안 그걸 모르고 197Hz 로 명령만 보냈다.
        팔이 접혀 스토퍼에 걸려 있어 움직이지 않았으니 추종오차 가드도 안 걸렸다.
        판정: 피드백은 오는데(ok) kp 는 다 올라갔고 명령 토크가 DEAD_TAU_NM 을 넘는데
              보고 토크가 전 관절 '정확히' 0.0 → 이건 측정값이 아니라 꺼진 것이다.
        일부러 멈추지는 않는다 — 오판으로 멈추면 팔이 떨어진다. 정말 꺼진 거라면 명령을 계속
        보내도 해롭지 않고, 우리에게 필요한 건 '알림' 뿐이다.
        """
        f = getattr(bus, "fault", None)
        if f and any(f) and list(f) != self.fault_seen:
            self.fault_seen = list(f)
            self._say("모터 고장코드 %s (0=정상) — 온도 %s"
                      % (list(f), _round_list(getattr(bus, "temp", None))))
        torq = getattr(bus, "torq", None)
        cmd = max((abs(t) for t, k in zip(tau, kp) if k > 0.0), default=0.0)
        off = bool(ok and ramp >= 0.999 and cmd >= DEAD_TAU_NM
                   and torq and all(v == 0.0 for v in torq))
        if not off:
            self.dead_s = 0.0
            if self.dead:
                self.dead = False
                self._say("모터 토크 복귀")
            return
        self.dead_s += dt
        if self.dead_s >= DEAD_HOLD_S and not self.dead:
            self.dead = True
            self._say("모터가 토크를 끊었습니다 — %.1fNm 명령 중인데 보고 토크 전 관절 0 "
                      "(고장코드 %s · 온도 %s). 과열보호 의심. 명령은 계속 보냅니다."
                      % (cmd, list(f) if f else None, _round_list(getattr(bus, "temp", None))))

    def _watch_temp(self, bus, ok: bool, dt: float) -> None:
        """뜨거우면 스스로 무부하 자세로 대피한다.

        홈·접힌 원점은 J2 가 8A 를 계속 쓰므로 평형이 약 81°C — 과열보호(72°C)를 넘는다.
        사람이 세워둔 채 잊으면 2026-12-02 밤처럼 모터가 토크를 끊는다. 그 전에 빼낸다.
        · 팔 관절(J0~J5)만 본다. 그리퍼는 물고 있을 수 있으니 이 판단에 넣지 않는다.
        · 이동 중에는 궤적을 끊지 않는다 (몇 초면 끝나므로 끝나고 대피).
        · 한 번 대피하면 TEMP_CLEAR_C 아래로 식을 때까지 재무장하지 않는다 (왕복 방지).
        """
        lim = TUNE["park_c"]
        temp = getattr(bus, "temp", None)
        if not ok or not lim or not temp:
            return
        hot = max((v for v in temp[:6] if v == v), default=float("nan"))
        if hot != hot:
            return
        if self.parked_hot:
            if hot <= TEMP_CLEAR_C:
                self.parked_hot, self.hot_s = False, 0.0
                self._say("%.0f°C 로 식음 — 온도 가드 재무장 (%.0f°C 에서 대피)" % (hot, lim))
            return
        if hot < lim:
            self.hot_s = 0.0
            return
        self.hot_s += dt
        if self.hot_s < TEMP_HOLD_S or self.busy():
            return
        self.hot_s = 0.0
        self.parked_hot = True
        self._say("과열 대피: %.0f°C (기준 %.0f°C) — 무부하 자세로 뺍니다. 온도 %s"
                  % (hot, lim, _round_list(temp)))
        try:
            self.pose("rest")
        except Exception as e:
            self._say("과열 대피 실패: %r — 토크 끄고 팔을 받쳐주세요" % (e,))

    def _hold_blend(self, dt: float) -> float:
        """0 = 움직이는 중(stock 게인) ~ 1 = 정지 유지(낮은 kp + 적분). 전환은 HOLD_KP_RAMP_S 에 걸쳐."""
        target = 0.0 if self.busy() else 1.0
        step = dt / max(1e-3, HOLD_KP_RAMP_S)
        self.hold_f = min(target, self.hold_f + step) if self.hold_f < target \
            else max(target, self.hold_f - step)
        return self.hold_f

    def _hold_gains(self, bus, ramp: float, hold: float) -> tuple:
        """게인 = stock x (kp 램프) x mv_* x (유지 중이면 kp_scale 추가).

        mv_* : 팔 관절 J0~J5 전부, 유지/이동 가리지 않고. 그리퍼는 제외.
        kp_scale/kd_scale : INTEG_JOINTS(J1·J2·J3)에만, 유지 중(hold=1)에만, mv_* 위에 겹쳐서.
        """
        kp, kd = [k * ramp for k in bus.kp], list(bus.kd)
        mkp, mkd = TUNE["mv_kp_scale"], TUNE["mv_kd_scale"]
        if TUNE["on"] and (mkp != 1.0 or mkd != 1.0):
            for i in range(min(6, len(kp))):        # 팔만 — 그리퍼(인덱스 6)는 stock 유지
                kp[i] *= mkp
                kd[i] *= mkd
        if not TUNE["on"] or hold <= 0.0:
            return kp, kd
        for i in INTEG_JOINTS:
            if i < len(kp):
                kp[i] *= 1.0 + (TUNE["kp_scale"] - 1.0) * hold
                kd[i] *= 1.0 + (TUNE["kd_scale"] - 1.0) * hold
        return kp, kd

    def _hold_torque(self, tau_g: list, q: list, qd: list, kp: list,
                     ok: bool, hold: float, dt: float) -> list:
        """앞먹임 = 중력보상 + 적분(유지 처짐 보정). 와인드업 방어는 상수 블록 주석 참고."""
        if not TUNE["on"]:
            if any(self.integ):
                self.integ = [0.0] * N
            return tau_g
        band = TUNE["deadband_lsb"] * ENC_LSB_RAD
        tau = list(tau_g)
        for i in INTEG_JOINTS:
            lim = INTEG_MAX_NM[i]
            holding = ok and hold >= 0.999 and kp[i] > 0.0 and q[i] == q[i] and lim > 0.0
            if holding:
                err = qd[i] - q[i]
                if abs(err) > band:                                   # 데드밴드: 눈금은 안 쫓는다
                    v = self.integ[i] + (kp[i] / TUNE["ti_s"]) * err * dt
                    self.integ[i] = min(max(v, -lim), lim)            # 클램프 = 조건부 적분
            # 유지 중이 아니면 그대로 동결 — 안 쌓으니 와인드업 없고, 다음 유지 때 바로 쓴다
            tau[i] += self.integ[i] * hold
        return tau

    def tune(self, req: dict) -> dict:
        """유지 보정 노브를 재시작 없이 바꾼다 (실팔 튜닝·A/B 용). 바꾼 값만 주면 됨.
        on=False 면 stock 동작(kp 그대로·적분 없음)으로 되돌아간다."""
        with self.lock:
            if "on" in req:
                TUNE["on"] = bool(req["on"])
                if not TUNE["on"]:
                    self.integ = [0.0] * N
            for k, (lo, hi) in TUNE_RANGE.items():
                if k in req and req[k] is not None:
                    v = float(req[k])
                    if not (lo <= v <= hi):
                        raise ValueError("%s 는 %g~%g (받은 값 %g)" % (k, lo, hi, v))
                    TUNE[k] = v
            if req.get("reset"):
                self.integ = [0.0] * N
            self._say("게인: %s" % ("끔(stock)" if not TUNE["on"] else
                      "전체 kp x%.2f·kd x%.2f / 유지중 kp x%.2f·kd x%.2f · Ti %.2fs · 데드밴드 %.1f눈금"
                      % (TUNE["mv_kp_scale"], TUNE["mv_kd_scale"], TUNE["kp_scale"],
                         TUNE["kd_scale"], TUNE["ti_s"], TUNE["deadband_lsb"])))
            have = self.bus is not None and self.bus.kp
            return {"tune": dict(TUNE), "integ_nm": _round_list(self.integ),
                    "kp_move": [round(TUNE["mv_kp_scale"] * k, 1) for k in self.bus.kp[:6]]
                    if have else None,
                    "kd_move": [round(TUNE["mv_kd_scale"] * k, 2) for k in self.bus.kd[:6]]
                    if have else None,
                    "kp_hold": [round(TUNE["kp_scale"] * TUNE["mv_kp_scale"] * self.bus.kp[i], 1)
                                for i in INTEG_JOINTS] if have else None,
                    "joints": [JOINT_NAMES[i] for i in INTEG_JOINTS],
                    "enc_lsb_deg": round(math.degrees(ENC_LSB_RAD), 5)}

    def _serve_param_reads(self, bus) -> None:
        """/iq 요청 처리 — 한 틱에 파라미터 '하나만' 읽는다.
        읽기는 CAN 질의·응답이라 그 틱이 최대 PARAM_TIMEOUT_MS 늦어진다. 하나씩이면 MIT 송출이 끊기지 않는다."""
        if not self.iq_req:
            return
        idx, pid = self.iq_req[0]
        try:
            v = bus.read_param(idx, pid)
        except Exception:
            v = float("nan")
        if pid == PARAM_IQF:
            self.iq[idx] = v
        elif pid == PARAM_ILIM:
            self.ilim[idx] = v
        elif pid == PARAM_VBUS:
            self.vbus = v
        self.iq_req.pop(0)
        if not self.iq_req:
            self.iq_t = time.time()
            self.iq_evt.set()

    def read_current(self, with_limit: bool = False) -> dict:
        """모터 실제 전류(A)·버스전압·온도 읽기 — 발열량 확인용.
        피드백의 측정 토크는 전류에서 추정한 값이라 절대값을 믿기 어렵다. 발열은 전류^2 에 비례하므로
        전류를 직접 본다. 제어 루프가 한 틱에 하나씩 읽는다. 움직이는 중엔 거부 (궤적이 끊긴다)."""
        with self.lock:
            self._require()
            if not hasattr(self.bus, "read_param"):
                raise RuntimeError("이 팔은 전류 읽기 미지원")
            tasks = [(i, PARAM_IQF) for i in range(N)] + [(0, PARAM_VBUS)]
            if with_limit:
                tasks += [(i, PARAM_ILIM) for i in range(N)]
            self.iq_evt.clear()
            self.iq_req = tasks
        if not self.iq_evt.wait(5.0):
            with self.lock:
                self.iq_req = []
            raise RuntimeError("전류 읽기 시간초과 — 모터 응답 없음")
        with self.lock:
            iq, ilim = list(self.iq), list(self.ilim)
            pct = [round(100.0 * abs(a) / b, 1) if a == a and b == b and b else None
                   for a, b in zip(iq, ilim)]
            return {"iq_a": _round_list(iq), "vbus_v": None if self.vbus != self.vbus else round(self.vbus, 1),
                    "ilim_a": _round_list(ilim) if with_limit else None,
                    "iq_pct_of_limit": pct if with_limit else None,
                    "torq_nm": _round_list(getattr(self.bus, "torq", None)),
                    "fault": getattr(self.bus, "fault", None), "mstat": getattr(self.bus, "mstat", None),
                    "temp_mos_c": _round_list(getattr(self.bus, "temp", None)),
                    "temp_rotor_c": _round_list(getattr(self.bus, "temp_rot", None)),
                    "names": list(JOINT_NAMES) + [GRIP_NAME]}

    # 관절 녹화 -----------------------------------------------------------
    def joint_record(self, on: bool, hz=None, note: str = "") -> dict:
        if not on:
            was = self.jrec.on
            st = self.jrec.stop()
            if was:
                self._say("관절 녹화 정지 — %d줄 (%.1f초) → %s" % (st["rows"], st["secs"], st["path"]))
            return st
        with self.lock:
            if self.bus is None:
                raise RuntimeError("팔 연결 먼저 (관절 녹화는 연결된 동안만)")
        st = self.jrec.start(hz or JREC_HZ, note, {"grip_rad_close_open": [GRIP_CLOSE_RAD, GRIP_OPEN_RAD],
                                                  # CSV 열 q1..q7 = J0..J5,그리퍼 순서 (열이름은 과거 파일과 호환 위해 유지)
                                                  "col_to_joint": {("q%d" % (i + 1)): n for i, n in
                                                                   enumerate(list(JOINT_NAMES) + [GRIP_NAME])},
                                                   "home_pose_rad": HOME_POSE})
        self._say("관절 녹화 시작 (%.0fHz) → %s" % (st["hz"], st["path"]))
        return st

    # 명령 ---------------------------------------------------------------
    def _require(self, allow_busy: bool = False) -> None:
        if self.bus is None:
            raise RuntimeError("팔이 연결 안 됨")
        if self.busy() and not allow_busy:
            left = self.traj.T - (time.monotonic() - self.traj.t0)
            raise RuntimeError("움직이는 중 (%.1f초 남음) — 끝나면 다시, 또는 멈춤" % left)

    def _start_point(self) -> list:
        return self.traj.sample(time.monotonic())[0]

    def _move(self, goal: list, label: str) -> dict:
        cur = self._start_point()
        arm, cut = clamp_to_limits(goal[:6], ARM_LIMITS)
        grip = list(goal[6:])
        if grip and GRIP_OPEN_RAD is not None and GRIP_CLOSE_RAD is not None:
            lo, hi = sorted((GRIP_CLOSE_RAD, GRIP_OPEN_RAD))
            if not lo <= grip[0] <= hi:
                grip[0] = min(max(grip[0], lo), hi)       # 그리퍼 조그도 닫힘~열림 안에서만
                cut = list(cut) + [6]
        goal = arm + grip
        t = move_time(cur, goal)
        self.traj = MinJerk(cur, goal, t, time.monotonic())
        self._say("%s (%.1f초)%s" % (label, t, " · 관절 한계로 잘림: " + ",".join(map(str, cut)) if cut else ""))
        return {"goal": goal, "time": t, "cut": cut}

    def jog(self, joint, deg) -> dict:
        idx, step = int(joint), float(deg)
        if not 0 <= idx <= 6:
            raise ValueError("관절 번호는 0~6 (6 = 그리퍼)")
        if not math.isfinite(step) or abs(step) > MAX_STEP_DEG or step == 0:
            raise ValueError("한 번에 ±%g도까지 (0 제외)" % MAX_STEP_DEG)
        with self.lock:
            self._require()
            goal = self._start_point()
            goal[idx] += math.radians(step)
            name = JOINT_NAMES[idx] if idx < 6 else GRIP_NAME
            return self._move(goal, "%d %s %+g°" % (idx, name, step))

    def grip(self, open_: bool) -> dict:
        if GRIP_OPEN_RAD is None or GRIP_CLOSE_RAD is None:
            raise RuntimeError("그리퍼 열림/닫힘 값 미설정 — 영점 뒤 실측해서 REBOT_GRIP_OPEN_RAD / "
                               "REBOT_GRIP_CLOSE_RAD 환경변수로 (그 전엔 관절 6 조그로)")
        with self.lock:
            self._require()
            goal = self._start_point()
            goal[6] = GRIP_OPEN_RAD if open_ else GRIP_CLOSE_RAD
            return self._move(goal, "그리퍼 " + ("열기" if open_ else "닫기"))

    def pose(self, name: str) -> dict:
        poses = {"home": HOME_POSE, "sleep": SLEEP_POSE, "rest": REST_POSE}
        if name not in poses:
            raise ValueError("자세는 home / sleep / rest")
        with self.lock:
            self._require()
            goal = list(poses[name]) + [self._start_point()[6]]   # 그리퍼는 그대로
            return self._move(goal, {"home": "홈", "sleep": "슬립(원점)",
                                     "rest": "쉼자세 (무부하 — 켠 채 둬도 발열 없음)"}[name])

    def move_joints(self, joints, label: str = "") -> dict:
        """관절 6개로 이동 (그리퍼 그대로). 프로그램용 (카메라 보정 등): URDF 한계 밖·한 관절 MOVE_MAX_DEG 초과면 거부."""
        try:
            q = [float(v) for v in joints]
        except (TypeError, ValueError):
            raise ValueError("joints 는 숫자 6개")
        if len(q) != 6 or any(v != v for v in q):
            raise ValueError("joints 는 숫자 6개")
        bad = out_of_limits(q, ARM_LIMITS, 0.0)
        if bad:
            raise ValueError("관절 한계 밖: %s" % ",".join(JOINT_NAMES[i] for i in bad))
        with self.lock:
            self._require()
            cur = self._start_point()
            big = [JOINT_NAMES[i] for i in range(6) if abs(q[i] - cur[i]) > math.radians(MOVE_MAX_DEG)]
            if big:
                raise ValueError("한 번에 %.0f° 넘게 움직이는 관절 %s — 나눠서" % (MOVE_MAX_DEG, ",".join(big)))
            return self._move(q + [cur[6]], label or "관절 이동")

    def linear(self, dx_mm, dy_mm, dz_mm, secs=None, label: str = "") -> dict:
        """툴 끝(EE)을 base 좌표로 직선 이동 (dx,dy,dz = mm, +z 위). 자세 유지, 그리퍼 고정.
        측지선 궤적 → 지점마다 IK → 미리 푼 관절 궤적을 200Hz 루프로 송출. 모델 있는 팔만."""
        try:
            dx, dy, dz = float(dx_mm), float(dy_mm), float(dz_mm)
        except (TypeError, ValueError):
            raise ValueError("dx,dy,dz 는 숫자(mm)")
        dist = math.sqrt(dx * dx + dy * dy + dz * dz)
        if not math.isfinite(dist) or dist == 0.0:
            raise ValueError("이동량 0 — dx,dy,dz(mm) 중 하나는 0 이 아니어야 함")
        if dist > LINEAR_MAX_MM:
            raise ValueError("한 번에 %.0fmm 까지 (요청 %.0fmm) — 나눠서" % (LINEAR_MAX_MM, dist))
        if secs is None:
            secs = max(MIN_MOVE_S, (dist / 1000.0) / LINEAR_SPEED_MS)
        else:
            secs = float(secs)
            if not math.isfinite(secs) or secs <= 0:
                raise ValueError("secs 는 양수")
        if not hasattr(self.bus, "plan_linear"):
            raise RuntimeError("이 팔은 직선 이동 미지원 (모델 없음)")
        with self.lock:
            self._require()
            cur = self._start_point()
            q6, grip = cur[:6], cur[6]
            dpos = [dx / 1000.0, dy / 1000.0, dz / 1000.0]
            ts, qs = self.bus.plan_linear(q6, dpos, secs)
            if len(qs) < 2:
                raise RuntimeError("궤적 생성 실패")
            for q in qs:                                   # 움직이기 전에 전체 경로 검사
                bad = out_of_limits(q, ARM_LIMITS, 0.0)
                if bad:
                    raise ValueError("직선 경로가 관절 한계 밖 (%s) — 거리↓ 또는 자세 바꿔서"
                                     % ",".join(JOINT_NAMES[i] for i in bad))
            worst = max((abs(qs[i + 1][k] - qs[i][k]) for i in range(len(qs) - 1) for k in range(6)), default=0.0)
            if worst > math.radians(LINEAR_MAX_KNOT_DEG):
                raise ValueError("직선 경로에 급격한 관절 변화 (%.1f°/지점) — 특이점 근처, 거리↓ 또는 자세 바꿔서"
                                 % math.degrees(worst))
            self.traj = CartPath(ts, qs, grip, time.monotonic())
            self._say("%s 직선 %.0fmm (%.1f초, %d지점)" % (label or "직선이동", dist, secs, len(qs)))
            return {"dist_mm": round(dist, 1), "secs": round(secs, 2), "points": len(qs)}

    def halt(self) -> dict:
        with self.lock:
            self._require(allow_busy=True)
            q = list(self.q_meas) if self.q_meas else self._start_point()
            self.traj = MinJerk(self._start_point(), q, 0.3, time.monotonic())
            self.integ = [0.0] * N          # 멈춤은 비상 조작 — 쌓인 적분은 버린다
            self._say("멈춤 — 지금 자리에서 유지")
            return self.status()

    def disconnect(self, fold: bool = True) -> dict:
        with self.lock:
            if self.bus is None:
                raise RuntimeError("연결 안 됨")
            if fold:
                goal = list(SLEEP_POSE) + [self._start_point()[6]]
                t = move_time(self._start_point(), goal)
                self.traj = MinJerk(self._start_point(), goal, t, time.monotonic())
                self._say("끊기 전 슬립(원점)으로 (%.1f초)" % t)
        if fold:
            deadline = time.monotonic() + t + 0.5
            while time.monotonic() < deadline and self.running:
                time.sleep(0.05)
        with self.lock:
            self.running = False
        if self.thread is not None:
            self.thread.join(timeout=2.0)
        if self.jrec.on:
            self.joint_record(False)
        with self.lock:
            bus, self.bus, self.traj = self.bus, None, None
            try:
                bus.disable()
            except Exception as e:
                self._say("토크 끄기 실패: %s" % e)
            try:
                bus.close()
            except Exception:
                pass
            self._say("연결 끊음 (토크 꺼짐)")
            return self.status()


ARM: Arm | None = None


class Handler(BaseHTTPRequestHandler):
    server_version = "RebotArm/1.0"

    def log_message(self, fmt: str, *args) -> None:
        pass

    def _json(self, code: int, data) -> None:
        body = json.dumps(data, ensure_ascii=False).encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self) -> None:  # noqa: N802
        if self.path.split("?", 1)[0] == "/status":
            self._json(200, ARM.status())
        else:
            self._json(404, {"ok": False, "error": "not found"})

    def do_POST(self) -> None:  # noqa: N802
        path = self.path.split("?", 1)[0]
        if "application/json" not in (self.headers.get("Content-Type") or ""):
            self._json(415, {"ok": False, "error": "Content-Type must be application/json"})
            return
        try:
            n = int(self.headers.get("Content-Length") or 0)
            req = json.loads((self.rfile.read(min(n, 65536)) if n else b"{}").decode("utf-8") or "{}")
            if path == "/connect":
                result = ARM.connect(req.get("ip"))
            elif path == "/disconnect":
                result = ARM.disconnect()
            elif path == "/jog":
                result = ARM.jog(req.get("joint"), req.get("deg"))
            elif path == "/grip":
                result = ARM.grip(bool(req.get("open")))
            elif path == "/pose":
                result = ARM.pose(str(req.get("name", "")))
            elif path == "/halt":
                result = ARM.halt()
            elif path == "/move":
                result = ARM.move_joints(req.get("joints"), str(req.get("label") or ""))
            elif path == "/linear":
                result = ARM.linear(req.get("dx", 0), req.get("dy", 0), req.get("dz", 0),
                                    req.get("secs"), str(req.get("label") or ""))
            elif path == "/tune":
                result = ARM.tune(req)
            elif path == "/iq":
                result = ARM.read_current(bool(req.get("limit")))
            elif path == "/jrec":
                result = ARM.joint_record(bool(req.get("on")), req.get("hz"), str(req.get("note") or ""))
            else:
                self._json(404, {"ok": False, "error": "not found"})
                return
            self._json(200, {"ok": True, "result": result})
        except (ValueError, RuntimeError, TypeError) as e:
            self._json(400, {"ok": False, "error": str(e)})
        except Exception as e:
            ARM._say("명령 실패 (%s): %s" % (type(e).__name__, e))
            self._json(500, {"ok": False, "error": "%s: %s" % (type(e).__name__, e)})


def make_server(make_bus, port: int = DEFAULT_PORT) -> ThreadingHTTPServer:
    global ARM
    ARM = Arm(make_bus)
    ThreadingHTTPServer.daemon_threads = True
    return ThreadingHTTPServer(("127.0.0.1", port), Handler)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="reBot B601-RS 팔 조작 서버 (record_app.py 가 씀)")
    ap.add_argument("--port", type=int, default=DEFAULT_PORT)
    ap.add_argument("--repo", default=DEFAULT_REPO, help="공식 reBotArm_control_py 저장소 경로")
    ap.add_argument("--mock", action="store_true", help="가짜 팔 (화면 확인용)")
    args = ap.parse_args(argv)
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")
    if args.mock or os.environ.get("WXAI_ARM_MOCK") == "1":
        make_bus = FakeBus
        print("가짜 팔(MOCK)", flush=True)
    else:
        make_bus = lambda: RebotBus(args.repo)   # noqa: E731
    server = make_server(make_bus, args.port)
    print("reBot 팔 조작 서버 http://127.0.0.1:%d  (제어 %gHz)" % (args.port, CTRL_HZ), flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        if ARM is not None and ARM.connected():
            try:
                ARM.disconnect()
            except Exception as e:
                print("종료 시 접기 실패:", e)
        server.server_close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
