"""reBot B601-RS 를 Trossen `trossen_arm.TrossenArmDriver` 처럼 쓰게 하는 대체 드라이버.

빈피킹 FSM 은 Trossen 드라이버를 약 150곳에서 직접 부른다. 이 클래스가 같은 메서드 이름·인자를 받아서
reBot 에 맞게 바꾼다:
  - 관절 명령        → 200Hz MIT 제어 루프 (min-jerk 궤적 + Pinocchio 중력보상, 공식 게인)
  - 직교좌표 명령    → Pinocchio IK (reBot URDF). 'cartesian' 보간은 직선 경로를 20ms 간격으로 IK
  - 그리퍼(m)        ↔ 그리퍼 모터(rad) 선형 변환 (REBOT_GRIP_CLOSE_RAD@0m, REBOT_GRIP_OPEN_RAD@REBOT_GRIP_MAX_M)
  - 외력             ≈ 측정 토크 − 중력 토크 (단위·크기가 Trossen 과 달라 판정 기준은 다시 맞춰야 함)
  - 모터 파라미터·모드 → 받아서 기억만 (팔은 계속 위치 유지)

환경변수:
  REBOT_FAKE=1                 가짜 버스 (팔 없이)
  REBOT_REPO                   공식 reBotArm_control_py 경로 (기본 ~/rebot_ws/reBotArm_control_py)
  REBOT_URDF                   URDF (기본 이 패키지의 urdf/ReBot_Arm_RS.urdf)
  REBOT_TCP_OFFSET_M           gripper_end 에서 공구점까지 x 거리 (기본 0, 실측해서)
  REBOT_GRIP_OPEN_RAD / REBOT_GRIP_CLOSE_RAD / REBOT_GRIP_MAX_M (기본 = 2026-11-18 실측 4.7293 / 0 / 0.040, 'none' = 미보정)
  REBOT_MAX_JOINT_SPEED        관절 최고 속도 rad/s (기본 1.5) — 짧은 goal_time 은 늘림
"""
from __future__ import annotations

import logging
import math
import os
import threading
import time

import numpy as np

from . import _bus
from ._kin import Kin

_log = logging.getLogger("rebot_driver")

CTRL_HZ = 200.0
KP_RAMP_S = 1.0
ANCHOR_TIMEOUT_S = 1.0
FEEDBACK_STALE_S = 0.3
TRACK_ERR_RAD = math.radians(25.0)
STREAM_MAX_STEP_RAD = 0.15
STREAM_HOLD_S = 0.1          # 스트림 명령이 끊기면 이 시간 뒤 속도 앞먹임 0
CART_SAMPLE_S = 0.02
N = 7


def _env(name, default=None, cast=float):
    v = os.environ.get(name)
    if v is not None and v.strip().lower() == "none":
        return None                      # 'none' = 일부러 미보정
    return default if v in (None, "") else cast(v)


# 그리퍼 실측 (2026-11-18, 010 reBot, J7 영점 = 완전히 닫힘): 끝까지 벌림 = +270.97°, 손가락 사이 80mm.
# Trossen 그리퍼 m 은 손가락 한쪽 이동량(사이 간격의 절반) → 최대 0.040 m.
GRIP_OPEN_RAD_DEFAULT = 4.7293
GRIP_CLOSE_RAD_DEFAULT = 0.0
GRIP_MAX_M_DEFAULT = 0.040


# ── 궤적 ────────────────────────────────────────────────────────────────

class MinJerk:
    def __init__(self, q0, q1, T, t0):
        self.q0, self.q1 = np.asarray(q0, float), np.asarray(q1, float)
        self.T, self.t0 = max(1e-3, float(T)), t0

    def done(self, now):
        return now - self.t0 >= self.T

    def sample(self, now):
        s = min(1.0, max(0.0, (now - self.t0) / self.T))
        p = 10 * s**3 - 15 * s**4 + 6 * s**5
        dp = (30 * s**2 - 60 * s**3 + 30 * s**4) / self.T if s < 1.0 else 0.0
        d = self.q1 - self.q0
        return self.q0 + d * p, d * dp


class Table:
    """시각별 관절값 표 (직교 직선 경로). 선형 보간, 속도 = 구간 기울기."""

    def __init__(self, ts, Q, t0):
        self.ts, self.Q, self.t0 = np.asarray(ts, float), np.asarray(Q, float), t0
        self.T = float(self.ts[-1])

    def done(self, now):
        return now - self.t0 >= self.T

    def sample(self, now):
        t = now - self.t0
        if t >= self.T:
            return self.Q[-1].copy(), np.zeros(self.Q.shape[1])
        i = max(0, min(int(np.searchsorted(self.ts, t, side="right")) - 1, len(self.ts) - 2))
        h = self.ts[i + 1] - self.ts[i]
        f = (t - self.ts[i]) / h
        return self.Q[i] + (self.Q[i + 1] - self.Q[i]) * f, (self.Q[i + 1] - self.Q[i]) / h


class Stream:
    """스트리밍 목표 (goal_time 0): 목표 + 속도 앞먹임. 새 명령이 끊기면 앞먹임 0."""

    def __init__(self, q, dq, t0):
        self.q, self.dq, self.t0, self.T = np.asarray(q, float), np.asarray(dq, float), t0, 0.0

    def done(self, now):
        return True

    def sample(self, now):
        return self.q.copy(), (self.dq.copy() if now - self.t0 < STREAM_HOLD_S else np.zeros_like(self.dq))


def hold(q, now):
    return Stream(q, np.zeros(len(q)), now - 1.0)


# ── Trossen 흉내용 작은 자료형 ───────────────────────────────────────────

class JointLimit:
    def __init__(self, lo, hi, vmax, emax):
        self.position_min, self.position_max = float(lo), float(hi)
        self.velocity_max, self.effort_max = float(vmax), float(emax)
        self.position_tolerance = self.velocity_tolerance = self.effort_tolerance = 0.0


class EndEffector:
    def __init__(self):
        self.t_flange_tool = [0.0] * 6
        self.t_max_factor = 0.5
        self.finger_left = self.finger_right = None
        self.offset_finger_left = self.offset_finger_right = 0.0


class _Gains:
    def __init__(self):
        self.kp = self.ki = self.kd = self.imax = 0.0


class MotorParameter:
    def __init__(self):
        self.position, self.velocity = _Gains(), _Gains()


# ── 드라이버 ─────────────────────────────────────────────────────────────

class RebotDriver:
    """`trossen_arm.TrossenArmDriver` 대체."""

    def __init__(self, make_bus=None, kin: Kin | None = None):
        self._make_bus = make_bus
        self._kin = kin
        self.bus = None
        self.lock = threading.RLock()
        self.arm_traj = self.grip_traj = None
        self.q = self.dq = self.tau = None          # 측정 (7)
        self.last_fb = 0.0
        self.t_enable = 0.0
        self.anchoring = False
        self.running = False
        self.thread = None
        self.fault = ""
        self.mode = "position"
        self.ee = EndEffector()
        self._motor_params = None
        self.loop_hz = 0.0
        self.grip_open = _env("REBOT_GRIP_OPEN_RAD", GRIP_OPEN_RAD_DEFAULT)
        self.grip_close = _env("REBOT_GRIP_CLOSE_RAD", GRIP_CLOSE_RAD_DEFAULT)
        self.grip_max_m = _env("REBOT_GRIP_MAX_M", GRIP_MAX_M_DEFAULT)
        self.max_speed = _env("REBOT_MAX_JOINT_SPEED", 1.5)
        self._warned = set()

    # 내부 ----------------------------------------------------------------
    def _warn_once(self, key, msg, *a):
        if key not in self._warned:
            self._warned.add(key)
            _log.warning(msg, *a)

    def _require(self):
        if self.bus is None:
            raise RuntimeError("rebot: not configured (configure 먼저)")
        if self.fault:
            raise RuntimeError(self.fault)

    def _grip_to_rad(self, m):
        if self.grip_open is None or self.grip_close is None:
            raise RuntimeError("rebot: 그리퍼 보정 값 없음 — REBOT_GRIP_OPEN_RAD / REBOT_GRIP_CLOSE_RAD 를 실측해서 넣으세요")
        m = min(max(float(m), 0.0), self.grip_max_m)
        return self.grip_close + (self.grip_open - self.grip_close) * m / self.grip_max_m

    def _rad_to_grip(self, r):
        if self.grip_open is None or self.grip_close is None:
            self._warn_once("grip", "rebot: 그리퍼 보정 값 없음 → 그리퍼 위치 0 m 로 보고")
            return 0.0
        return (float(r) - self.grip_close) / (self.grip_open - self.grip_close) * self.grip_max_m

    def _grip_speed_scale(self):
        if self.grip_open is None or self.grip_close is None:
            return 0.0
        return self.grip_max_m / (self.grip_open - self.grip_close)

    def _cmd_now(self, now=None):
        """지금 명령 중인 관절 (6, 그리퍼 rad)."""
        now = time.monotonic() if now is None else now
        return self.arm_traj.sample(now)[0], float(self.grip_traj.sample(now)[0][0])

    def _min_time(self, q0, q1, T):
        d = float(np.max(np.abs(np.asarray(q1) - np.asarray(q0)))) if len(q0) else 0.0
        need = 1.875 * d / self.max_speed
        if T + 1e-9 < need:
            _log.info("rebot: goal_time %.2fs → %.2fs (관절 최고속도 %.2f rad/s)", T, need, self.max_speed)
        return max(float(T), need)

    def _wait(self, traj):
        while self.running and not traj.done(time.monotonic()):
            if self.fault:
                raise RuntimeError(self.fault)
            time.sleep(0.005)
        if self.fault:
            raise RuntimeError(self.fault)

    # 연결 ----------------------------------------------------------------
    def configure(self, model=None, end_effector=None, serv_ip=None, clear_error=False, timeout=None):
        with self.lock:
            if self.bus is not None:
                if clear_error and self.fault:
                    self.fault = ""
                    q = self.q if self.q is not None else self._cmd_now()[0]
                    now = time.monotonic()
                    self.arm_traj = hold(np.asarray(q[:6]), now)
                    return
                raise RuntimeError("rebot: already configured")
            if self._kin is None:
                self._kin = Kin(os.environ.get("REBOT_URDF") or None, _env("REBOT_TCP_OFFSET_M", 0.0))
            make = self._make_bus or (_bus.FakeBus if os.environ.get("REBOT_FAKE") == "1" else _bus.RebotBus)
            bus = make()
            try:
                bus.connect()
                q, ok = None, False
                for _ in range(3):
                    q, ok = bus.read_mech()
                    if ok:
                        break
                    time.sleep(0.1)
                if not ok:
                    miss = [i + 1 for i, v in enumerate(q or []) if v != v]
                    raise RuntimeError("rebot: can interface failed — 모터 응답 없음 J%s (48V·CAN 선)" % miss)
                lo, hi, margin = self._kin.lo, self._kin.hi, math.radians(10)
                bad = [i for i in range(6) if not lo[i] - margin <= q[i] <= hi[i] + margin]
                if bad:
                    raise RuntimeError("rebot: joint %s out of URDF limits (%s deg) — 공식 원점에서 영점 먼저"
                                       % ([i + 1 for i in bad], [round(math.degrees(q[i])) for i in bad]))
                now = time.monotonic()
                self.q, self.dq, self.tau = list(q), [0.0] * N, [0.0] * N
                self.arm_traj = hold(np.asarray(q[:6]), now)
                self.grip_traj = hold(np.asarray([q[6]]), now)
                self.last_fb, self.fault = now, ""
                bus.enable()
                self.anchoring, self.t_enable = True, time.monotonic()
            except Exception:
                try:
                    bus.close()
                except Exception:
                    pass
                raise
            self.bus = bus
            self.running = True
            self.thread = threading.Thread(target=self._loop, name="rebot-ctrl", daemon=True)
            self.thread.start()
        # 첫 피드백(기준 다시 잡기)까지 기다린다
        deadline = time.monotonic() + ANCHOR_TIMEOUT_S + 0.5
        while self.anchoring and self.running and time.monotonic() < deadline:
            time.sleep(0.01)
        if self.fault or not self.running:
            msg = self.fault or "rebot: feedback loss after enable"
            self.cleanup()
            raise RuntimeError(msg)
        _log.info("rebot: 연결됨 (can0, %dHz) — 지금 자세 유지", CTRL_HZ)

    def cleanup(self, reboot_controller=False):
        with self.lock:
            self.running = False
        if self.thread is not None and self.thread is not threading.current_thread():
            self.thread.join(timeout=2.0)
        with self.lock:
            bus, self.bus = self.bus, None
            if bus is not None:
                for f in (bus.disable, bus.close):
                    try:
                        f()
                    except Exception as e:
                        _log.warning("rebot: cleanup %s: %s", f.__name__, e)
            self.thread = None

    # 제어 루프 -------------------------------------------------------------
    def _loop(self):
        dt = 1.0 / CTRL_HZ
        t_prev = time.perf_counter()
        while self.running:
            t0 = time.perf_counter()
            self.loop_hz = 0.95 * self.loop_hz + 0.05 / max(t0 - t_prev, 1e-6)
            t_prev = t0
            try:
                self._tick()
            except Exception as e:
                _log.warning("rebot: control tick error: %s", e)
                time.sleep(0.02)
            time.sleep(max(0.0, dt - (time.perf_counter() - t0)))

    def _tick(self):
        bus = self.bus
        if bus is None:
            return
        now = time.monotonic()
        q, dq, tau, ok = bus.read()
        with self.lock:
            if self.anchoring:
                if ok:
                    self.arm_traj = hold(np.asarray(q[:6]), now)
                    self.grip_traj = hold(np.asarray([q[6]]), now)
                    self.anchoring, self.t_enable = False, now
                elif now - self.t_enable > ANCHOR_TIMEOUT_S:
                    self.fault = "rebot: feedback loss — no motor feedback after enable"
                    self.running = False
                    return
            if ok:
                self.q, self.dq, self.tau, self.last_fb = q, dq, tau, now
            elif now - self.last_fb > FEEDBACK_STALE_S and not self.fault:
                self.fault = "rebot: feedback loss (%.1fs)" % (now - self.last_fb)
                _log.error(self.fault)
            qa, dqa = self.arm_traj.sample(now)
            qg, dqg = self.grip_traj.sample(now)
            if ok and not self.fault:
                err = float(np.max(np.abs(np.asarray(q[:6]) - qa)))
                if err > TRACK_ERR_RAD:
                    self.fault = "rebot: joint tracking error %.0f deg — 부딪힘? 그 자리 유지" % math.degrees(err)
                    _log.error(self.fault)
                    self.arm_traj = hold(np.asarray(q[:6]), now)
                    qa, dqa = np.asarray(q[:6]), np.zeros(6)
        ramp = 0.0 if self.anchoring else min(1.0, (now - self.t_enable) / KP_RAMP_S)
        kp = [k * ramp for k in bus.kp]
        tau_ff = list(self._kin.gravity(qa)) + [0.0]
        bus.send(list(qa) + [float(qg[0])], list(dqa) + [float(dqg[0])], kp, bus.kd, tau_ff)

    # 모드·파라미터 (받아서 기억만) ----------------------------------------------
    def set_all_modes(self, mode=None):
        self.mode = str(getattr(mode, "name", mode))
        if self.mode not in ("position", "Mode.position"):
            self._warn_once("mode_" + self.mode, "rebot: mode %s 요청 → 위치 유지로 처리", self.mode)

    def set_arm_modes(self, mode=None):
        self.set_all_modes(mode)

    def set_gripper_mode(self, mode=None):
        pass

    def get_motor_parameters(self):
        if self._motor_params is None:
            from . import Mode
            self._motor_params = [{Mode.position: MotorParameter(), Mode.velocity: MotorParameter()} for _ in range(N)]
        return list(self._motor_params)

    def set_motor_parameters(self, params):
        self._motor_params = list(params)
        self._warn_once("motor_params", "rebot: set_motor_parameters 무시 (reBot 은 공식 MIT 게인 고정)")

    def get_end_effector(self):
        return self.ee

    def set_end_effector(self, ee):
        self.ee = ee
        self._warn_once("ee", "rebot: t_flange_tool %s 무시 — reBot 공구점은 REBOT_TCP_OFFSET_M",
                        getattr(ee, "t_flange_tool", None))

    # 명령 ----------------------------------------------------------------
    def _move_arm(self, goal6, goal_time, blocking, ff=None):
        goal6 = np.clip(np.asarray(goal6, float).reshape(-1)[:6], self._kin.lo, self._kin.hi)
        with self.lock:
            self._require()
            now = time.monotonic()
            cur, _ = self._cmd_now(now)
            if goal_time is None or float(goal_time) <= 0.0:
                if float(np.max(np.abs(goal6 - cur))) > STREAM_MAX_STEP_RAD:
                    raise RuntimeError("rebot: stream step too large (%.0f deg)"
                                       % math.degrees(float(np.max(np.abs(goal6 - cur)))))
                v = np.zeros(6) if ff is None else np.asarray(ff, float).reshape(-1)[:6]
                self.arm_traj = traj = Stream(goal6, v, now)
            else:
                self.arm_traj = traj = MinJerk(cur, goal6, self._min_time(cur, goal6, float(goal_time)), now)
        if blocking:
            self._wait(traj)

    def _move_grip(self, m, goal_time, blocking):
        r = self._grip_to_rad(m)
        with self.lock:
            self._require()
            now = time.monotonic()
            cur = float(self.grip_traj.sample(now)[0][0])
            self.grip_traj = traj = MinJerk([cur], [r], max(float(goal_time or 0.0), 0.05), now)
        if blocking:
            self._wait(traj)

    def set_all_positions(self, goal_positions, goal_time=2.0, blocking=True,
                          goal_feedforward_velocities=None, goal_feedforward_accelerations=None):
        g = list(goal_positions)
        if len(g) > 6:
            if self.grip_open is None or self.grip_close is None:
                self._warn_once("grip_skip", "rebot: 그리퍼 보정 값 없음 → set_all_positions 의 그리퍼 값은 건너뜀")
            else:
                self._move_grip(g[6], goal_time, False)
        self._move_arm(g[:6], goal_time, blocking, goal_feedforward_velocities)

    def set_arm_positions(self, goal_positions, goal_time=2.0, blocking=True,
                          goal_feedforward_velocities=None, goal_feedforward_accelerations=None):
        self._move_arm(goal_positions, goal_time, blocking, goal_feedforward_velocities)

    def set_joint_position(self, joint_index, goal_position, goal_time=2.0, blocking=True,
                           goal_feedforward_velocity=0.0, goal_feedforward_acceleration=0.0):
        if int(joint_index) == 6:
            return self._move_grip(goal_position, goal_time, blocking)
        with self.lock:
            q = self._cmd_now()[0].copy()
        q[int(joint_index)] = float(goal_position)
        self._move_arm(q, goal_time, blocking)

    def set_gripper_position(self, goal_position, goal_time=2.0, blocking=True,
                             goal_feedforward_velocity=0.0, goal_feedforward_acceleration=0.0):
        self._move_grip(goal_position, goal_time, blocking)

    def set_all_velocities(self, goal_velocities=None, goal_time=0.0, blocking=False, *a, **k):
        """속도 명령은 지원 안 함 — 0 이면 그 자리 유지, 아니면 거부."""
        if goal_velocities is not None and any(abs(float(v)) > 1e-9 for v in goal_velocities):
            raise RuntimeError("rebot: velocity commands not supported")
        with self.lock:
            self._require()
            now = time.monotonic()
            self.arm_traj = hold(self._cmd_now(now)[0], now)

    def set_cartesian_positions(self, goal_positions, interpolation_space=None, goal_time=2.0, blocking=True,
                                goal_feedforward_velocities=None, goal_feedforward_accelerations=None,
                                num_trajectory_check_samples=None):
        interp = str(getattr(interpolation_space, "name", interpolation_space) or "joint")
        cartesian = "cartesian" in interp
        goal = [float(v) for v in goal_positions][:6]
        with self.lock:
            self._require()
            now = time.monotonic()
            cur, _ = self._cmd_now(now)
        if goal_time is None or float(goal_time) <= 0.0:
            q = self._kin.ik(goal, cur)
            if q is None:
                raise RuntimeError("rebot: IK failed for cartesian goal %s" % np.round(goal, 4).tolist())
            ff = None
            if goal_feedforward_velocities is not None:
                ff = np.linalg.lstsq(self._kin.jacobian(q), np.asarray(goal_feedforward_velocities, float)[:6],
                                     rcond=None)[0]
            return self._move_arm(q, 0.0, False, ff)
        if not cartesian:
            q = self._kin.ik(goal, cur)
            if q is None:
                raise RuntimeError("rebot: IK failed for cartesian goal %s" % np.round(goal, 4).tolist())
            return self._move_arm(q, goal_time, blocking)
        # 직선: min-jerk 진행률로 경로를 나누어 IK
        start = self._kin.pose(cur)
        T = float(goal_time)
        for _ in range(3):
            n = max(2, int(math.ceil(T / CART_SAMPLE_S)) + 1)
            ts = np.linspace(0.0, T, n)
            Q, seed = [], cur
            for t in ts:
                s = t / T
                p = 10 * s**3 - 15 * s**4 + 6 * s**5
                q = self._kin.ik(self._kin.interp_pose(start, goal, p), seed)
                if q is None:
                    raise RuntimeError("rebot: IK failed on cartesian line (%.0f%%)" % (100 * s))
                Q.append(q)
                seed = q
            Q = np.array(Q)
            vmax = float(np.max(np.abs(np.diff(Q, axis=0)) / np.diff(ts)[:, None]))
            if vmax <= self.max_speed * 1.05:
                break
            _log.info("rebot: cartesian line %.2fs → %.2fs (관절 %.2f rad/s)", T, T * vmax / self.max_speed, vmax)
            T *= vmax / self.max_speed
        with self.lock:
            self._require()
            self.arm_traj = traj = Table(ts, Q, time.monotonic())
        if blocking:
            self._wait(traj)

    # 읽기 ----------------------------------------------------------------
    def _meas(self):
        with self.lock:
            self._require()
            return np.asarray(self.q, float), np.asarray(self.dq, float), np.asarray(self.tau, float)

    def get_num_joints(self):
        return N

    def get_all_positions(self):
        q, _, _ = self._meas()
        return [float(v) for v in q[:6]] + [self._rad_to_grip(q[6])]

    def get_arm_positions(self):
        return [float(v) for v in self._meas()[0][:6]]

    def get_gripper_position(self):
        return self._rad_to_grip(self._meas()[0][6])

    def get_all_velocities(self):
        _, dq, _ = self._meas()
        return [float(v) for v in dq[:6]] + [float(dq[6]) * self._grip_speed_scale()]

    def get_arm_velocities(self):
        return [float(v) for v in self._meas()[1][:6]]

    def get_gripper_velocity(self):
        return float(self._meas()[1][6]) * self._grip_speed_scale()

    def get_cartesian_positions(self):
        return self._kin.pose(self._meas()[0][:6])

    def get_cartesian_velocities(self):
        q, dq, _ = self._meas()
        return [float(v) for v in self._kin.jacobian(q[:6]) @ dq[:6]]

    def get_all_efforts(self):
        return [float(v) for v in self._meas()[2]]

    def get_arm_external_efforts(self):
        q, _, tau = self._meas()
        if getattr(self.bus, "tau_is_external", False):
            return [float(v) for v in tau[:6]]
        return [float(v) for v in tau[:6] - self._kin.gravity(q[:6])]

    def get_gripper_external_effort(self):
        return float(self._meas()[2][6])

    def get_all_external_efforts(self):
        return self.get_arm_external_efforts() + [self.get_gripper_external_effort()]

    def get_cartesian_external_efforts(self):
        """외력 렌치 (base 방향, N·Nm) ≈ (Jᵀ)⁺ τ_ext."""
        q = self._meas()[0]
        tau_ext = np.asarray(self.get_arm_external_efforts())
        return [float(v) for v in np.linalg.pinv(self._kin.jacobian(q[:6]).T) @ tau_ext]

    def get_joint_limits(self):
        k = self._kin
        lims = [JointLimit(k.lo[i], k.hi[i], k.vmax[i] or self.max_speed, k.emax[i]) for i in range(6)]
        return lims + [JointLimit(0.0, self.grip_max_m, 0.1, 0.0)]

    def get_is_configured(self):
        return self.bus is not None

    def get_error_information(self):
        return self.fault
