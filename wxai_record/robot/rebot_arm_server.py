#!/usr/bin/env python3
"""reBot B601-RS 팔 조작 서버 — arm_server.py(Trossen) 와 같은 HTTP 주소·형식이라 record_app.py 를 그대로 쓴다.

엣지PC(예: TX-EDGE-010, 리눅스) 에서 팔과 같은 PC 에 띄운다 → 제어 루프(200Hz)는 그 PC 안에서 돌고,
노트북↔엣지PC 네트워크가 느려도 움직임은 부드럽다 (네트워크는 버튼 명령·상태 표시에만 쓰임).

  ~/rebot_ws/.venv/bin/python rebot_arm_server.py            # 실제 팔 (PCAN can0, 화면에서 '연결')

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
  - 127.0.0.1 에서만 받는다. 멈춤은 비상정지 장치가 아니다 — 48V 전원 차단을 손 닿는 곳에.
"""
from __future__ import annotations

import argparse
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
FEEDBACK_STALE_S = 0.3
LIMIT_MARGIN_DEG = 10.0
ANCHOR_WARN_DEG = 5.0
ANCHOR_TIMEOUT_S = 1.0
N = 7                        # 관절 6 + 그리퍼
JOINT_NAMES = ("J0", "J1", "J2", "J3", "J4", "J5")   # 2026-12-03 이름 대신 번호로
# 공식 URDF(ReBot_Arm_RS.urdf) 관절 한계 (rad)
ARM_LIMITS = [(-2.79253, 2.79253), (0.0, 3.14159), (0.0, 3.14159),
              (-1.5708, 1.5708), (-1.5708, 1.5708), (-3.14159, 3.14159)]
# 공식 config/rebotarm_rs.yaml
TAU_SCALE = [1.0, 0.98, 0.98, 1.0, 1.0, 1.0]
SLEEP_POSE = [0.0] * 6                                   # 공식 원점 = 접힌 자세 (safe_home 과 같음)
HOME_POSE = [0.0, math.radians(45), math.radians(60), 0.0, 0.0, 0.0]   # 끝점 앞 0.33m·위 0.52m (URDF FK)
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
        q, vel, torq, temp, ok = [], [], [], [], True
        nan = float("nan")
        for jc in self.r._all_joints:
            st = self.r._motor_map[jc.name].get_state()
            ok = ok and st is not None
            q.append(float(st.pos) if st is not None else nan)
            vel.append(float(getattr(st, "vel", nan)) if st is not None else nan)
            torq.append(float(getattr(st, "torq", nan)) if st is not None else nan)
            temp.append(float(getattr(st, "t_mos", nan)) if st is not None else nan)
        self.vel, self.torq, self.temp = vel, torq, temp   # 관절 녹화·상태용 (마지막 피드백)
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


# ── 관절 녹화 ──────────────────────────────────────────────────────────

JREC_HEADER = (["wall_time_ns", "t_s", "fb_ok", "busy", "kp_scale"]
               + ["q%d" % j for j in range(1, N + 1)]          # 측정 위치 rad (J7 = 그리퍼 모터)
               + ["dq%d" % j for j in range(1, N + 1)]         # 측정 속도 rad/s
               + ["tau%d" % j for j in range(1, N + 1)]        # 측정 토크 Nm
               + ["qcmd%d" % j for j in range(1, N + 1)]       # 명령 위치 rad
               + ["dqcmd%d" % j for j in range(1, N + 1)]      # 명령 속도 rad/s
               + ["taucmd%d" % j for j in range(1, N + 1)])    # 앞먹임 토크(중력보상) Nm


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
        joints = {"J%d" % (i + 1): n for i, n in enumerate(JOINT_NAMES)}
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
                    "torq": _round_list(getattr(self.bus, "torq", None)), "temp": _round_list(getattr(self.bus, "temp", None))}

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
                    miss = [i + 1 for i, v in enumerate(q or []) if v != v]
                    raise RuntimeError("모터 응답 없음 (J%s) — 48V 전원·CAN 선 확인" % ",".join(map(str, miss)))
                if getattr(bus, "g_off", 0.0):
                    self._say("그리퍼 값이 한 바퀴(-360°) 밀려 있어 보정함 (켤 때 그리퍼가 180° 넘게 열려 있었음)")
                bad = out_of_limits(q[:6], ARM_LIMITS, math.radians(LIMIT_MARGIN_DEG))
                if bad:
                    raise RuntimeError("관절 %s 값이 URDF 한계 밖 (%s°) — 공식 원점 자세에서 영점(zero) 먼저"
                                       % (",".join("J%d" % (i + 1) for i in bad),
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
                    self._say("추종 오차 %.0f° — 부딪힘? 그 자리 유지로 바꿈" % math.degrees(err))
        ramp = 0.0 if self.anchoring else min(1.0, (now - self.t_enable) / KP_RAMP_S)
        kp = [k * ramp for k in bus.kp]
        tau = bus.gravity(qd[:6]) + [0.0] * (N - 6)
        bus.send(qd, dqd, kp, bus.kd, tau)
        self.tick_n += 1
        if self.jrec.on and self.tick_n % self.jrec.decim == 0:
            nan = [float("nan")] * N
            vel = getattr(bus, "vel", None) or nan
            torq = getattr(bus, "torq", None) or nan
            self.jrec.push([time.time_ns(), "%.4f" % (time.monotonic() - self.jrec.t0), int(ok), int(self.busy()),
                            "%.3f" % ramp]
                           + [_f(v) for v in list(q) + list(vel) + list(torq) + list(qd) + list(dqd) + list(tau)])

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
            name = JOINT_NAMES[idx] if idx < 6 else "그리퍼"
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
        poses = {"home": HOME_POSE, "sleep": SLEEP_POSE}
        if name not in poses:
            raise ValueError("자세는 home / sleep")
        with self.lock:
            self._require()
            goal = list(poses[name]) + [self._start_point()[6]]   # 그리퍼는 그대로
            return self._move(goal, "홈" if name == "home" else "슬립(원점)")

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
            raise ValueError("관절 한계 밖: J%s" % ",".join(str(i + 1) for i in bad))
        with self.lock:
            self._require()
            cur = self._start_point()
            big = [i + 1 for i in range(6) if abs(q[i] - cur[i]) > math.radians(MOVE_MAX_DEG)]
            if big:
                raise ValueError("한 번에 %.0f° 넘게 움직이는 관절 J%s — 나눠서" % (MOVE_MAX_DEG, ",".join(map(str, big))))
            return self._move(q + [cur[6]], label or "관절 이동")

    def halt(self) -> dict:
        with self.lock:
            self._require(allow_busy=True)
            q = list(self.q_meas) if self.q_meas else self._start_point()
            self.traj = MinJerk(self._start_point(), q, 0.3, time.monotonic())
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
    args = ap.parse_args(argv)
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")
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
