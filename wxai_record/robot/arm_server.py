#!/usr/bin/env python3
"""WXAI 팔로워 웹 조작 서버 — 녹화하면서 팔 자세를 바꾸려고 (관절 ± 조그, 그리퍼, 홈/슬립, 멈춤).

팔 드라이버(trossen_arm)는 리눅스·맥용만 있다 → Windows 노트북에서는 WSL(Ubuntu) 안에서 이 파일을 돌린다.
record_app.py(Windows)가 http://127.0.0.1:8421 로 이 서버에 명령을 넘긴다 (WSL 은 localhost 를 Windows 와 공유).

  python3 arm_server.py                 # 실제 팔 (연결은 화면에서 IP 넣고 '연결')

안전:
  - 연결만 해서는 안 움직인다 (지금 자세 그대로 고정).
  - 한 번에 한 동작만. 움직이는 중에는 다른 이동 명령 거부 (멈춤만 받음).
  - 관절 조그는 한 번에 최대 MAX_STEP_DEG. 목표는 컨트롤러 관절 한계 안으로 자름.
    이동 시간 = 가장 많이 움직이는 관절 기준 MAX_SPEED_RAD_S 이하, 최소 MIN_MOVE_S (bin_picking 리더 조작과 같은 기준).
  - 멈춤 = 지금 자세를 목표로 다시 줌 (진행 중 이동을 그 자리에서 끝냄). 비상정지 장치를 대신하지 않는다.
  - 연결 끊기 = 홈 → 슬립(전 관절 0, 받침 위) 으로 접은 뒤 끊음.
  - 이 서버는 127.0.0.1 에서만 받는다 (같은 PC 의 record_app 만 씀).
"""
from __future__ import annotations

import argparse
import json
import math
import os
import socket
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

DEFAULT_PORT = 8421
MAX_STEP_DEG = 30.0
MAX_SPEED_RAD_S = 0.6
MIN_MOVE_S = 1.0
# 손끝 수직 직선 이동 (앵커를 볼트에 끼우기: 볼트 위 자세에서 볼트 길이 60mm 만큼 곧게 내림) — 2026-11-20
#   관절 보간은 손끝이 휘어 가서 앵커가 볼트에 걸림 → 직교좌표 직선 보간 (자세·x·y 그대로, z 만)
LINEAR_MAX_M = 0.10             # 한 번에 최대 100mm
LINEAR_SPEED_M_S = 0.02         # 20mm/s (60mm = 3초)
LINEAR_REF_MAX_M = 0.30         # ref(기준 자세) 기준 거리 한도 (스캔 상자 ±80mm·+200mm 를 담음)
LINEAR_FAST_MAX_M_S = 0.10     # 공중 이동(스캔)만 speed_mm_s 로 더 빠르게, 최대 100mm/s (2026-11-23)
LINEAR_CHECK_SAMPLES = 20
# 화면 직선 버튼 보정 (2026-12-01 관절 녹화 실측: 출발 때 어깨·팔꿈치 정지 마찰, 끝에서 ↓ 3~4mm 덜 감, ↑ 8~10mm 처짐,
#   실측 위치에서 다시 출발하니 왕복마다 6mm 씩 쌓임)
#   A. 이어 누르기: 실제 손끝이 바로 전 직선 목표에서 LINEAR_CHAIN_TOL_M 안이면 그 목표(방향 포함)에서 출발 → 안 쌓임
#   B. 끝 맞추기: 이동 끝나고 LINEAR_FIX_SETTLE_S 뒤 실측 → LINEAR_FIX_TOL_M 넘게 틀어졌으면 그만큼 더 명령 (최대 ITERS 번,
#      더한 양 합계 LINEAR_FIX_MAX_M 까지). 오차가 LINEAR_FIX_SHRINK 배 넘게 안 줄면(닿음·막힘) 그만.
LINEAR_CHAIN_TOL_M = 0.020
LINEAR_FIX_TOL_M = 0.001
LINEAR_FIX_MAX_M = 0.012
LINEAR_FIX_ITERS = 3
LINEAR_FIX_SETTLE_S = 0.4
LINEAR_FIX_MOVE_S = 0.6
LINEAR_FIX_SHRINK = 0.7
# 접촉 찾기(/probe, 2026-11-26): 손끝을 1mm 씩 수직으로 내리며, 명령 높이와 실제 손끝 높이(드라이버 좌표)의 차이(따라가는
# 오차)를 봄. 공중에선 4~7mm 늦게 따라오는데(실기 4모서리 최대 7.3mm), 바닥에 닿으면 실제는 멈추고 명령만 내려가 차이가 1mm 씩
# 벌어짐 → PROBE_LAG_M 넘으면 접촉 → 멈추고 위로. 최대 거리 넘으면 접촉 없이 멈춤.
# 처음엔 외력 토크(get_all_external_efforts)로 봤으나 실기에서 실패: 정지 마찰로 팔이 몇 걸음 안 움직이다 미끄러지며 토크가
# 0.1→1.2Nm 오르내려(공중) 오감지, 실제 접촉(살짝)은 그 흔들림에 묻힘. 토크는 기록(trace)만 함.
# 2차 실기(같은 날): 고정 9.5mm 는 팔을 길게 뻗은 먼 모서리(1·2)에서 공중인데 걸림 — 그 자세는 천천히 따라와 공중에서도
# 10mm 까지 벌어짐. → 걸음마다 팔이 멈출 때까지 기다린 '멈춘 뒤 차이'를 쓰고, 기준은 처음 PROBE_BASE_STEPS 걸음(공중)의
# 평균 → 거기서 PROBE_PUSH_M 넘게 커지면 접촉 (자세마다 처짐이 달라도 기준이 따라감).
PROBE_STEP_S = 0.25              # 1걸음 명령 시간
PROBE_SETTLE_S = 2.0             # 걸음마다 팔이 멈출 때까지 최대 이만큼 기다림
PROBE_STILL_M = 0.0002           # 0.15초 동안 이보다 덜 움직이면 멈춘 것
# 3차 실기: 처음 3~4걸음은 정지 마찰로 팔이 아예 안 움직임 → 그 구간을 기준으로 잡아 5mm 에서 공중 오감지.
#   → 실제로 PROBE_BREAK_M 내려가기 시작한 뒤 PROBE_BASE_STEPS 걸음의 '최대' 차이를 기준, 2걸음 연속 넘어야 접촉.
PROBE_BREAK_M = 0.0015
PROBE_BASE_STEPS = 3
PROBE_PUSH_M = 0.0025            # 기준보다 이만큼 더 벌어지면 (2걸음 연속) 접촉 — 바닥에 2.5mm 쯤 누른 셈
PROBE_NEED = 2
PROBE_MAX_M = 0.050              # 한 번에 최대 50mm 까지만 내려감
PROBE_BACK_M = 0.010             # 접촉 뒤 이만큼 위로       # 출발 전 경로를 이만큼 나눠 도달 가능한지 드라이버가 확인
GRIP_OPEN_M = 0.04
GRIP_MAX_M = 0.044
# 그리퍼 손가락 종류별 닫힘 위치(영점) — 2026-11-20 1.104
#   볼트용 손가락은 컨트롤러 0mm 에서 맞닿고, 앵커용 손가락은 0mm 에서도 사이가 13mm 떠서 더 안쪽(-6.35mm)에서 맞닿음.
#   화면에서 끼운 손가락 종류를 고르면 닫기 = 그 종류의 닫힘 위치, 열기 = 닫힘 + 40mm.
#   연결할 때마다 볼트용으로 시작: 볼트용 손가락에 앵커용 기준으로 닫으면 손가락끼리 계속 밀어 기어·모터에 무리.
#   닫은 뒤 닫힘 위치보다 GRASP_MIN_M 넘게 벌어져 멈춰 있으면 '잡힘'.
GRIP_PROFILES = (("bolt", "볼트용"), ("anchor", "앵커용"))   # 손가락 종류마다 닫힘(영점)이 다름
GRIP_DEFAULT_ZERO = {"bolt": 0.0}   # 볼트용 = 예전 기준 0mm (손가락 맞닿음)
# 앵커용 손가락: 예전 0mm 에서 손가락 사이 13mm 뜸 → 1.104 실측 맞닿음 -6.35mm (2026-11-20, 손으로 끝까지 밂)
GRIP_ZERO_RANGE_M = (-0.02, 0.01)
# 컨트롤러가 오류라 한계를 못 읽을 때 쓰는 WXAI 기본 한계 (1.104 설정 백업 2026-11-20)
#   (position_min, position_max, position_tolerance, velocity_max, velocity_tolerance, effort_max, effort_tolerance)
WXAI_DEFAULT_LIMITS = [
    (-3.1415927, 3.1415927, 0.2, 6.2831855, 0.0, 27.0, 5.4),
    (0.0, 3.1415927, 0.2, 6.2831855, 0.0, 27.0, 5.4),
    (0.0, 2.3561945, 0.2, 6.2831855, 0.0, 27.0, 5.4),
    (-1.5707964, 1.5707964, 0.4, 9.424778, 0.0, 7.0, 1.4),
    (-1.5707964, 1.5707964, 0.4, 9.424778, 0.0, 7.0, 1.4),
    (-3.1415927, 3.1415927, 0.4, 9.424778, 0.0, 7.0, 1.4),
    (0.0, 0.04, 0.004, 0.25, 0.0, 100.0, 300.0),
]
_LIMIT_FIELDS = ("position_min", "position_max", "position_tolerance", "velocity_max", "velocity_tolerance",
                 "effort_max", "effort_tolerance")
GRIP_CALIB_FILE = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "grip_calib.json")   # wxai_record/
GRASP_MIN_M = 0.0015
HOME_POSE = [0.0, math.pi / 3, math.pi / 6, math.pi / 5, 0.0, 0.0, 0.0]   # bin_picking teleop_teach 와 같음
SLEEP_POSE = [0.0] * 7
# 사진 자세: bin_picking 스테이트머신 SCAN_POS (config.json scan_start_joints, 손목 카메라가 바로 아래를 봄)
# + 재스캔 오프셋(scan_alt_xy_offsets)과 같은 자리를 손끝 방향 그대로 FK/IK(vision/urdf_fk) 로 미리 풀어 둔 관절값.
# 오프셋은 베이스 기준 손끝 이동(m). 홈·슬립 포함 모든 자세 사이 관절 보간 경로에서 손끝 높이 ≥ 0.16m 확인 (2026-11-19).
PHOTO_POSES = {
    "scan":       ("스캔",           [0.0536, 1.4471, 1.042, -0.7605, -0.0143, 0.0483]),   # 손끝 (0.27, 0.02, 0.24)
    "scan_left":  ("스캔 왼쪽",      [0.4099, 1.5411, 1.1302, -0.7731, 0.1244, 0.3772]),   # y +10cm
    "scan_right": ("스캔 오른쪽",    [-0.3162, 1.5053, 1.0974, -0.7873, -0.1564, -0.2947]),  # y -10cm
    "near":       ("가까이",         [0.1245, 0.7951, 0.4839, -0.8544, 0.0137, 0.1134]),   # x -15cm, z -5cm
    "near_left":  ("가까이 왼쪽",    [0.7921, 1.0733, 0.5958, -0.7766, 0.2576, 0.7425]),   # x -15, y +10, z -5cm
    "near_right": ("가까이 오른쪽",  [-0.6519, 0.9815, 0.5556, -0.8385, -0.2697, -0.6182]),  # x -15, y -10, z -5cm
}
JOINT_NAMES = ("J0", "J1", "J2", "J3", "J4", "J5")   # 2026-12-03 이름 대신 번호로
# 관절 녹화 (카메라 없이, 2026-12-01): 드라이버에서 바로 읽어 <녹화 폴더>/joints/<시각>/joints.csv + commands.csv
#   직선 ↓ 때 손끝이 솟았다 내려가는 걸 mm 로 보려고. 화면의 '⏺ 관절 녹화' 버튼 (reBot 과 같은 /jrec).
JREC_HZ = 100.0
JREC_MAX_HZ = 200.0
JREC_MAX_S = 600.0
JREC_DIR = os.environ.get("WXAI_RECORD_DIR") or os.path.join(
    os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "data", "record")
JREC_HEADER = (["wall_time_ns", "t_s", "busy", "cmd_n"]
               + ["q%d" % i for i in range(7)] + ["dq%d" % i for i in range(7)]
               + ["eff%d" % i for i in range(7)] + ["ext%d" % i for i in range(7)]
               + ["x", "y", "z", "rx", "ry", "rz"])
JREC_CMD_HEADER = ["wall_time_ns", "t_s", "cmd_n", "kind", "label", "time_s", "start", "goal"]


# ── 순수 함수 ────────────────────────────────────────────────────────────

def clamp_to_limits(q: list, limits: list | None) -> tuple:
    out, cut = list(q), []
    for i, v in enumerate(out):
        lim = limits[i] if limits and i < len(limits) else None
        if lim is None:
            continue
        lo, hi = lim
        if v < lo or v > hi:
            out[i] = min(hi, max(lo, v))
            cut.append(i)
    return out, cut


def controller_reachable(ip: str, port: int = 50001, timeout: float = 3.0) -> bool:
    """트로센 컨트롤러 TCP 포트가 열려 있나 (드라이버는 못 닿으면 20초 기다리고 실패)."""
    try:
        with socket.create_connection((ip, port), timeout=timeout):
            return True
    except OSError:
        return False


def move_time(cur: list, goal: list) -> float:
    d = max((abs(g - c) for g, c in zip(goal[:6], cur[:6])), default=0.0)
    return max(MIN_MOVE_S, d / MAX_SPEED_RAD_S)


def ipv4(v) -> str:
    parts = str(v or "").strip().split(".")
    if len(parts) != 4 or not all(p.isdigit() and 0 <= int(p) <= 255 for p in parts):
        raise ValueError("로봇 IP 형식이 아님 (%r)" % v)
    return ".".join(str(int(p)) for p in parts)


def load_grip_calib(path: str = "") -> dict:
    try:
        with open(path or GRIP_CALIB_FILE, encoding="utf-8") as f:
            d = json.load(f)
        return d if isinstance(d, dict) else {}
    except (OSError, ValueError):
        return {}


def grip_zeros(ip: str, path: str = "") -> dict:
    """이 팔의 손가락 종류별 닫힘 위치 {종류: m}. 볼트용은 저장값 없으면 0mm. (예전 한 칸 형식은 버림)"""
    c = load_grip_calib(path).get(ip) or {}
    z = dict(GRIP_DEFAULT_ZERO)
    z.update({k: float(v) for k, v in (c.get("zero") or {}).items() if k in dict(GRIP_PROFILES)})
    return z


def save_grip_zero(ip: str, profile: str, zero_m: float, path: str = "") -> None:
    path = path or GRIP_CALIB_FILE
    d = load_grip_calib(path)
    c = d.get(ip) if isinstance(d.get(ip), dict) and "zero" in d.get(ip) else {"zero": {}, "saved": {}}
    c["zero"][profile] = round(float(zero_m), 5)
    c.setdefault("saved", {})[profile] = time.strftime("%Y-%m-%d %H:%M:%S")
    d[ip] = c
    tmp = path + ".tmp"
    with open(tmp, "w", encoding="utf-8") as f:
        json.dump(d, f, ensure_ascii=False, indent=1)
    os.replace(tmp, path)


def grasp_state(pos: float | None, zero: float | None, cmd: str | None) -> str:
    """'잡힘' / '빈손' / '' (닫기 명령 뒤에만 판단)."""
    if pos is None or zero is None or cmd != "close":
        return ""
    return "잡힘" if pos - zero > GRASP_MIN_M else "빈손"


# ── 팔 ──────────────────────────────────────────────────────────────────

class DriverRejected(Exception):
    """팔 드라이버가 출발 전에 명령을 거절 (팔은 안 움직임). HTTP 409 로 알림 — 입력 오류(400)와 구분."""


def _vals(fn, n: int) -> list:
    """드라이버 읽기 하나 → 숫자 n 개 문자열. 못 읽으면 빈칸."""
    try:
        v = [float(x) for x in fn()]
    except Exception:
        return [""] * n
    return ["%.5f" % x for x in v[:n]] + [""] * max(0, n - len(v))


class JointRecorder:
    """연결된 동안 드라이버 값을 hz 로 읽어 joints.csv 에 쓴다 (카메라와 무관). 명령은 commands.csv 에 한 줄씩.
    읽기는 Arm.lock 을 잡지 않음 — 접촉 찾기처럼 lock 을 오래 잡는 동작 중에도 기록이 끊기지 않게."""

    def __init__(self, arm, base_dir: str = JREC_DIR):
        self.arm = arm
        self.base_dir = base_dir
        self.on = False
        self.path = ""
        self.rows = 0
        self.dropped = 0
        self.hz = JREC_HZ
        self.t0 = 0.0
        self.t_end = 0.0
        self.cmd_n = 0
        self._cmd_f = None
        self._stop = threading.Event()
        self._thread = None
        self._wlock = threading.Lock()

    def start(self, hz=None, note: str = "") -> dict:
        if self.on:
            raise RuntimeError("관절 녹화 이미 하는 중")
        hz = float(hz or JREC_HZ)
        if not 1.0 <= hz <= JREC_MAX_HZ:
            raise ValueError("녹화 빈도는 1~%d Hz" % JREC_MAX_HZ)
        stamp = time.strftime("%Y%m%d_%H%M%S")
        d = os.path.join(self.base_dir, "joints", stamp)
        os.makedirs(d, exist_ok=True)
        info = {"robot": "Trossen WXAI", "ip": self.arm.ip, "start": stamp, "hz": hz, "note": note,
                "columns": JREC_HEADER, "joints": list(JOINT_NAMES) + ["그리퍼"],
                "units": {"q": "rad (q6 그리퍼 m)", "dq": "rad/s", "eff, ext": "Nm (그리퍼 N)",
                          "x y z": "m, 드라이버 손끝 좌표 (실측)", "rx ry rz": "rad 회전벡터",
                          "t_s": "녹화 시작부터 초", "busy": "명령한 이동 시간 안인지",
                          "cmd_n": "commands.csv 의 마지막 명령 번호"},
                "grip_profile": self.arm.grip_profile, "grip_zeros": dict(self.arm.grip_zeros)}
        with open(os.path.join(d, "info.json"), "w", encoding="utf-8") as f:
            json.dump(info, f, ensure_ascii=False, indent=1)
        import csv

        self.path, self.rows, self.dropped, self.hz, self.cmd_n = os.path.join(d, "joints.csv"), 0, 0, hz, 0
        self._cmd_f = open(os.path.join(d, "commands.csv"), "w", newline="", encoding="utf-8")
        self._cmd_w = csv.writer(self._cmd_f)
        self._cmd_w.writerow(JREC_CMD_HEADER)
        self._cmd_f.flush()
        self.t0 = time.monotonic()
        self._stop.clear()
        self.on = True
        self._thread = threading.Thread(target=self._loop, args=(self.path,), name="jrec", daemon=True)
        self._thread.start()
        return self.status()

    def note_cmd(self, kind: str, label: str, t: float, start, goal) -> None:
        """명령 하나 기록 (녹화 중일 때만)."""
        if not self.on:
            return
        with self._wlock:
            if self._cmd_f is None:
                return
            self.cmd_n += 1
            r = lambda v: None if v is None else [round(float(x), 5) for x in v]   # noqa: E731
            self._cmd_w.writerow([time.time_ns(), "%.4f" % (time.monotonic() - self.t0), self.cmd_n, kind, label,
                                  "%.3f" % t, json.dumps(r(start)), json.dumps(r(goal))])
            self._cmd_f.flush()

    def stop(self) -> dict:
        if self.on:
            self.on = False
            self.t_end = time.monotonic()
            self._stop.set()
            if self._thread is not None and self._thread is not threading.current_thread():
                self._thread.join(timeout=3.0)
            with self._wlock:
                if self._cmd_f is not None:
                    self._cmd_f.close()
                    self._cmd_f = None
        return self.status()

    def _row(self, d) -> list:
        a = self.arm
        return ([time.time_ns(), "%.4f" % (time.monotonic() - self.t0), int(a.busy()), self.cmd_n]
                + _vals(d.get_all_positions, 7) + _vals(getattr(d, "get_all_velocities", list), 7)
                + _vals(getattr(d, "get_all_efforts", list), 7) + _vals(getattr(d, "get_all_external_efforts", list), 7)
                + _vals(d.get_cartesian_positions, 6))

    def _loop(self, path: str) -> None:
        import csv

        period = 1.0 / self.hz
        with open(path, "w", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            w.writerow(JREC_HEADER)
            nxt, last_flush = time.monotonic(), time.monotonic()
            while not self._stop.is_set():
                if time.monotonic() - self.t0 > JREC_MAX_S:
                    self.arm._say("관절 녹화 %.0f초 넘어 자동 정지" % JREC_MAX_S)
                    threading.Thread(target=self.stop, daemon=True).start()
                    break
                d = self.arm.d
                if d is not None:
                    try:
                        w.writerow(self._row(d))
                        self.rows += 1
                    except Exception:
                        self.dropped += 1
                if time.monotonic() - last_flush > 0.5:
                    f.flush()
                    last_flush = time.monotonic()
                nxt += period
                late = nxt - time.monotonic()
                if late > 0:
                    self._stop.wait(late)
                else:
                    if late < -period:
                        self.dropped += int(-late / period)
                    nxt = time.monotonic()

    def status(self) -> dict:
        end = time.monotonic() if self.on else self.t_end
        return {"on": self.on, "path": self.path, "rows": self.rows, "hz": self.hz,
                "secs": round(max(0.0, end - self.t0), 1) if self.path else 0.0, "dropped": self.dropped}


class Arm:
    """팔로워 드라이버 하나. 이동은 기다리지 않고(non-blocking) 끝나는 시각만 기억한다."""

    def __init__(self, ta, check_tcp: bool = False):
        self.ta = ta
        self.check_tcp = check_tcp     # 실제 팔: 연결 전에 컨트롤러 포트 확인 (테스트의 가짜 팔은 끔)
        self.d = None
        self.ip = ""
        self.limits = None
        self.busy_until = 0.0
        self.lock = threading.RLock()
        self.grip_profile = "bolt"     # 지금 끼운 손가락 종류. 연결할 때마다 볼트용으로 시작 (앵커용은 직접 골라야)
        self.grip_zeros = dict(GRIP_DEFAULT_ZERO)   # 종류별 닫힘 위치 (m, 컨트롤러 값)
        self.grip_cmd = None           # 마지막 그리퍼 명령 "open" / "close"
        self.calib_file = GRIP_CALIB_FILE
        self.msg = "연결 안 됨"
        self.log: list = []
        self._abort = threading.Event()   # 멈춤(halt) → 접촉 찾기 중이면 다음 걸음 전에 끊음 (lock 을 기다리지 않음)
        self.jrec = JointRecorder(self)
        self.last_lin_goal = None      # 바로 전 직선 목표 (A. 이어 누르기). 다른 명령이 오면 지움
        self._gen = 0                  # 명령 번호 — 끝 맞추기(B) 중에 새 명령이 오면 보정을 그만둠

    def _say(self, text: str) -> None:
        self.msg = text
        self.log.append(time.strftime("%H:%M:%S ") + text)
        del self.log[:-40]
        print(text, flush=True)

    def connected(self) -> bool:
        return self.d is not None

    @property
    def grip_zero(self) -> float | None:
        return self.grip_zeros.get(self.grip_profile)

    def busy(self) -> bool:
        return time.monotonic() < self.busy_until

    def positions(self) -> list:
        return [float(v) for v in self.d.get_all_positions()]

    def status(self) -> dict:
        with self.lock:
            q = None
            if self.d is not None:
                try:
                    q = self.positions()
                except Exception as e:
                    self._say("관절 읽기 실패: %s" % e)
            zero = self.grip_zero if self.grip_zero is not None else 0.0
            g = q[6] if q and len(q) > 6 else None
            grip = {"zero_m": self.grip_zero, "width_m": None if g is None else round(g - zero, 5),
                    "state": grasp_state(g, zero, self.grip_cmd) if not self.busy() else "", "cmd": self.grip_cmd,
                    "profile": self.grip_profile, "profiles": [list(x) for x in GRIP_PROFILES],
                    "zeros": dict(self.grip_zeros)}
            return {"connected": self.d is not None, "ip": self.ip, "joints": q, "busy": self.busy(), "grip": grip,
                    "busy_left": max(0.0, round(self.busy_until - time.monotonic(), 1)), "msg": self.msg,
                    "log": self.log[-12:], "names": JOINT_NAMES, "max_step_deg": MAX_STEP_DEG,
                    "time_ns": time.time_ns(), "ext_efforts": self._ext_efforts(), "jrec": self.jrec.status()}

    def _ext_efforts(self) -> list | None:
        """관절 외력 토크 (Nm, 그리퍼는 N). 못 읽으면 None."""
        if self.d is None:
            return None
        try:
            return [round(float(v), 3) for v in self.d.get_all_external_efforts()]
        except Exception:
            return None

    def probe(self, max_down_mm=None, step_mm=1.0, push_mm=None) -> dict:
        """지금 자리에서 손끝을 step_mm 씩 수직으로 내리며 외력 토크로 접촉 찾기 (방향·x·y 그대로).
        접촉이면 그 자리 손끝(드라이버 좌표)·관절 기록 → PROBE_BACK_M 위로. max_down_mm 까지 없으면 거기서 멈추고 위로.
        반환 {contact, contact_tip, contact_joints, down_mm, trace:[{cmd_z, z, lag_mm, ext}]}."""
        try:
            max_m = PROBE_MAX_M if max_down_mm is None else float(max_down_mm) / 1000.0
            step = float(step_mm) / 1000.0
            push = PROBE_PUSH_M if push_mm is None else float(push_mm) / 1000.0
        except (TypeError, ValueError):
            raise ValueError("max_down_mm·step_mm·push_mm 는 숫자")
        if not 0.001 <= push <= 0.006:
            raise ValueError("push_mm 는 1~6mm")
        if not (0.002 <= max_m <= PROBE_MAX_M) or not (0.0002 <= step <= 0.002):
            raise ValueError("내려가기 2~%gmm, 걸음 0.2~2mm" % (PROBE_MAX_M * 1000))
        with self.lock:
            self._require()
            self._new_cmd()
            start = [float(v) for v in self.d.get_cartesian_positions()]
            n = int(round(max_m / step))
            trace, contact, base, seen, over = [], None, None, [], 0
            self._say("접촉 찾기: 최대 %.0fmm, %.1fmm 씩" % (max_m * 1000, step * 1000))
            self._abort.clear()
            for k in range(1, n + 1):
                if self._abort.is_set():
                    self._say("접촉 찾기 멈춤 (비상 정지) — %d걸음에서 그대로" % (k - 1))
                    raise RuntimeError("접촉 찾기 멈춤 (비상 정지)")
                goal = list(start)
                goal[2] = start[2] - k * step
                self.jrec.note_cmd("probe", "접촉 찾기 %d" % k, PROBE_STEP_S, start, goal)
                try:
                    self.d.set_cartesian_positions(goal, self.ta.InterpolationSpace.cartesian, PROBE_STEP_S, True,
                                                   num_trajectory_check_samples=LINEAR_CHECK_SAMPLES)
                except Exception as e:
                    raise DriverRejected("접촉 찾기 경로 거절: %s" % e) from e
                t_end = time.monotonic() + PROBE_SETTLE_S        # 팔이 멈출 때까지
                z = float(self.d.get_cartesian_positions()[2])
                while time.monotonic() < t_end:
                    time.sleep(0.15)
                    z2 = float(self.d.get_cartesian_positions()[2])
                    if abs(z2 - z) < PROBE_STILL_M:
                        z = z2
                        break
                    z = z2
                e = list(self.d.get_all_external_efforts())[:6]
                lag = z - goal[2]
                trace.append({"step": k, "cmd_z": round(goal[2], 5), "z": round(z, 5), "lag_mm": round(lag * 1000, 2),
                              "ext": [round(float(v), 3) for v in e]})
                if base is None:                                 # 정지 마찰 풀릴 때까지 → 그 뒤 몇 걸음이 기준
                    if start[2] - z >= PROBE_BREAK_M:
                        seen.append(lag)
                        if len(seen) >= PROBE_BASE_STEPS:
                            base = max(seen)
                    continue
                over = over + 1 if lag - base > push else 0
                if over >= PROBE_NEED:
                    contact = {"step": k, "lag_mm": round(lag * 1000, 2), "base_mm": round(base * 1000, 2),
                               "tip": [round(float(v), 5) for v in self.d.get_cartesian_positions()],
                               "joints": [round(float(v), 5) for v in self.positions()[:6]]}
                    break
            back = list(start if contact is None else contact["tip"])
            back[2] = float(self.d.get_cartesian_positions()[2]) + PROBE_BACK_M
            back[0], back[1] = start[0], start[1]
            self.jrec.note_cmd("probe", "접촉 뒤 위로", 1.0, None, back)
            self.d.set_cartesian_positions(back, self.ta.InterpolationSpace.cartesian, 1.0, True,
                                           num_trajectory_check_samples=LINEAR_CHECK_SAMPLES)
            down = (start[2] - (trace[-1]["cmd_z"] if trace else start[2])) * 1000
            if contact:
                self._say("접촉! %d걸음 (%.1fmm) 멈춘 뒤 차이 %.1fmm (공중 기준 %.1fmm) → %.0fmm 위로" % (
                    contact["step"], down, contact["lag_mm"], contact["base_mm"], PROBE_BACK_M * 1000))
            else:
                self._say("접촉 없음 — %.0fmm 내려가고 멈춤, %.0fmm 위로" % (down, PROBE_BACK_M * 1000))
            return {"contact": contact is not None, "contact_tip": contact and contact["tip"],
                    "contact_joints": contact and contact["joints"], "contact_info": contact, "down_mm": round(down, 1),
                    "start_tip": start, "base_lag_mm": None if base is None else round(base * 1000, 2),
                    "push_mm": push * 1000, "trace": trace}

    def connect(self, ip: str) -> dict:
        ip = ipv4(ip)
        with self.lock:
            if self.d is not None:
                raise RuntimeError("이미 %s 에 연결됨" % self.ip)
            self._new_cmd()
            self._say("%s 연결 중…" % ip)
            if self.check_tcp and not controller_reachable(ip):
                self._say("연결 실패: %s 컨트롤러에 닿지 않음" % ip)
                raise RuntimeError("%s 팔 컨트롤러에 닿지 않음 — 로봇 IP 가 맞는지, 팔 전원·랜선 확인 (ping %s)" % (ip, ip))
            d = self.ta.TrossenArmDriver()
            zeros = grip_zeros(ip, self.calib_file)
            try:
                d.configure(self.ta.Model.wxai_v0, self.ta.StandardEndEffector.wxai_v0_follower, ip, True)
                # 앵커용 손가락은 예전 0mm 보다 안쪽에서 닫힘 → 그리퍼 아래 한계를 먼저 낮춰야
                # 앵커용이 닫힌 채 연결해도 '관절 6 한계 넘음' 오류가 안 남 (모드 켜기 전에)
                lo = min(zeros.values()) - 0.002
                if lo < 0.0:
                    self._lower_grip_min(d, lo)
                d.set_all_modes(self.ta.Mode.position)   # 지금 자세 그대로 고정 (움직이지 않음)
            except Exception as e:
                self._say("연결 실패: %s" % e)
                try:
                    d.cleanup()
                except Exception:
                    pass
                raise RuntimeError("연결 실패: %s" % e)
            self.d, self.ip = d, ip
            try:
                self.limits = [(float(l.position_min), float(l.position_max)) for l in d.get_joint_limits()]
            except Exception as e:
                self.limits = None
                self._say("관절 한계 읽기 실패 (컨트롤러가 한계 밖 명령은 거부): %s" % e)
            self.grip_zeros, self.grip_profile, self.grip_cmd = zeros, "bolt", None
            self._say("그리퍼: 볼트용으로 시작 (닫힘 %.1fmm) — 앵커용 손가락이면 화면에서 앵커용 고르기" % (self.grip_zero * 1000))
            self._say("연결됨 %s — 지금 자세로 고정 (움직이지 않음)" % ip)
            return self.status()

    def _lower_grip_min(self, d, lo: float) -> None:
        """그리퍼 아래 한계를 lo 까지 낮춤 (이미 더 낮으면 그대로). 컨트롤러 오류로 못 읽으면 기본 한계표로."""
        try:
            lims = list(d.get_joint_limits())
        except Exception:
            lims = []
            for row in WXAI_DEFAULT_LIMITS:
                lim = self.ta.JointLimit()
                for k, v in zip(_LIMIT_FIELDS, row):
                    setattr(lim, k, v)
                lims.append(lim)
        if lims[6].position_min <= lo:
            return
        lims[6].position_min = lo
        d.set_joint_limits(lims)

    def _allow_grip_min(self, lo: float) -> None:
        self._lower_grip_min(self.d, lo)
        self.limits = [(float(l.position_min), float(l.position_max)) for l in self.d.get_joint_limits()]

    def _set_zero(self, pos: float) -> None:
        self.grip_zeros[self.grip_profile] = round(float(pos), 5)
        save_grip_zero(self.ip, self.grip_profile, pos, self.calib_file)
        self._allow_grip_min(pos - 0.002)

    def set_grip_profile(self, name: str) -> dict:
        """끼운 손가락 종류 고르기 (볼트용/앵커용). 닫기·잡힘 판단이 그 종류의 닫힘 위치 기준. 그리퍼는 안 움직임."""
        if name not in dict(GRIP_PROFILES):
            raise ValueError("그리퍼 종류는 " + " / ".join(dict(GRIP_PROFILES)))
        with self.lock:
            self._require()
            if name != "bolt" and name not in self.grip_zeros:
                raise RuntimeError("%s 닫힘 위치가 아직 없음 — 그 손가락을 끼우고 끝까지 닫은 뒤 '지금 위치 = 닫힘'" %
                                   dict(GRIP_PROFILES)[name])
            self.grip_profile, self.grip_cmd = name, None
            self._allow_grip_min(self.grip_zero - 0.002)
            self._say("그리퍼 %s 로 — 닫힘 %.1fmm" % (dict(GRIP_PROFILES)[name], self.grip_zero * 1000))
            return self.status()

    def grip_zero_here(self, profile: str) -> dict:
        """지금 그리퍼 위치를 그 종류의 닫힘(영점)으로 저장하고 그 종류로 바꿈 (손가락이 맞닿은 상태에서)."""
        if profile not in dict(GRIP_PROFILES):
            raise ValueError("그리퍼 종류는 " + " / ".join(dict(GRIP_PROFILES)))
        with self.lock:
            self._require()
            pos = float(self.positions()[6])
            lo, hi = GRIP_ZERO_RANGE_M
            if not lo <= pos <= hi:
                raise ValueError("지금 그리퍼 %.1fmm — 닫힘으로 쓰기엔 이상 (%.0f~%.0fmm 만)" % (pos * 1000, lo * 1000, hi * 1000))
            self.grip_profile = profile
            self._set_zero(pos)
            self.grip_cmd = "close"
            self._say("그리퍼 %s 닫힘 = 지금 위치 %.1fmm 저장" % (dict(GRIP_PROFILES)[profile], pos * 1000))
            return self.status()

    def grip_open_close(self, open_: bool) -> dict:
        zero = self.grip_zero if self.grip_zero is not None else 0.0
        r = self.grip(zero + GRIP_OPEN_M if open_ else zero, _raw=True)
        self.grip_cmd = "open" if open_ else "close"
        return r

    def _require(self, allow_busy: bool = False) -> None:
        if self.d is None:
            raise RuntimeError("팔이 연결 안 됨")
        if self.busy() and not allow_busy:
            raise RuntimeError("움직이는 중 (%.1f초 남음) — 끝나면 다시, 또는 멈춤" % (self.busy_until - time.monotonic()))

    def _move(self, goal: list, label: str) -> dict:
        cur = self.positions()
        want = list(goal)
        goal, cut = clamp_to_limits(goal, self.limits)
        # 그리퍼를 '그대로' 둘 때 읽은 값이 한계를 0.1mm 정도 벗어나 잘리는 건 알릴 필요 없음
        cut = [i for i in cut if i < 6 or abs(want[i] - goal[i]) > 0.001]
        t = move_time(cur, goal)
        self._new_cmd()
        self.jrec.note_cmd("joint", label, t, cur, goal)
        self.d.set_all_positions(goal, t, False)
        self.busy_until = time.monotonic() + t
        self._say("%s (%.1f초)%s" % (label, t, " · 관절 한계로 잘림: " + ",".join(map(str, cut)) if cut else ""))
        return {"goal": goal, "time": t, "cut": cut}

    def jog(self, joint, deg) -> dict:
        idx, step = int(joint), float(deg)
        if not 0 <= idx <= 5:
            raise ValueError("관절 번호는 0~5")
        if not math.isfinite(step) or abs(step) > MAX_STEP_DEG or step == 0:
            raise ValueError("한 번에 ±%g도까지 (0 제외)" % MAX_STEP_DEG)
        with self.lock:
            self._require()
            goal = self.positions()
            goal[idx] += math.radians(step)
            return self._move(goal, "%d %s %+g°" % (idx, JOINT_NAMES[idx], step))

    def grip(self, open_m: float, _raw: bool = False) -> dict:
        m = float(open_m)
        if not _raw and not 0.0 <= m <= GRIP_MAX_M:
            raise ValueError("그리퍼는 0~%gmm" % (GRIP_MAX_M * 1000))
        with self.lock:
            self._require()
            goal = self.positions()
            goal[6] = m
            return self._move(goal, "그리퍼 %.0fmm" % (m * 1000))

    def pose(self, name: str) -> dict:
        poses = {"home": ("홈", HOME_POSE), "sleep": ("슬립", SLEEP_POSE)}
        poses.update({k: (label, q + [0.0]) for k, (label, q) in PHOTO_POSES.items()})
        if name not in poses:
            raise ValueError("자세는 " + " / ".join(poses))
        label, q = poses[name]
        with self.lock:
            self._require()
            goal = list(q)
            goal[6] = self.positions()[6]   # 그리퍼는 그대로 (잡고 있는 걸 놓지 않게)
            return self._move(goal, label)

    def move_joints(self, joints, label: str = "") -> dict:
        """관절 6개로 이동 (그리퍼 그대로). 저장 자세(G1~) 등. 한계 밖이면 잘리고, 속도는 조그와 같은 제한."""
        try:
            q = [float(v) for v in joints]
        except (TypeError, ValueError):
            raise ValueError("joints 는 숫자 6개")
        if len(q) != 6 or not all(math.isfinite(v) for v in q):
            raise ValueError("joints 는 숫자 6개")
        with self.lock:
            self._require()
            goal = q + [self.positions()[6]]
            return self._move(goal, label or "관절 이동")

    def linear_z(self, dz_mm) -> dict:
        """손끝을 베이스 기준 수직으로 dz_mm 만큼 직선 이동 (+ 위, - 아래). 손끝 방향·x·y 그대로. 그리퍼 그대로."""
        return self.linear_move(0, 0, dz_mm)

    def _new_cmd(self) -> None:
        """새 명령 → 진행 중인 끝 맞추기 취소, 이어 누르기 기준 지움."""
        self._gen += 1
        self.last_lin_goal = None

    def _fix_end(self, gen: int, goal: list, label: str) -> None:
        """B. 직선 이동이 끝난 뒤 실측해서 남은 오차만큼 더 명령 (별도 스레드)."""
        cmd, prev = list(goal), None
        time.sleep(max(0.0, self.busy_until - time.monotonic()))
        for i in range(LINEAR_FIX_ITERS + 1):
            with self.lock:
                if self._gen != gen or self.d is None:
                    return
                act = [float(v) for v in self.d.get_cartesian_positions()]
                err = [goal[k] - act[k] for k in range(3)]
                e = math.sqrt(sum(v * v for v in err))
                if e <= LINEAR_FIX_TOL_M:
                    if i:
                        self._say("%s 끝 맞춤 %d번 → 남은 오차 %.1fmm" % (label, i, e * 1000))
                    return
                if i == LINEAR_FIX_ITERS or (prev is not None and e > prev * LINEAR_FIX_SHRINK):
                    why = "보정 %d번 다 함" % i if i == LINEAR_FIX_ITERS else "오차가 안 줄어 그만 (닿았거나 막힘)"
                    self._say("%s 끝 오차 %.1fmm (%+.1f, %+.1f, %+.1f) — %s" % (
                        label, e * 1000, *(v * 1000 for v in err), why))
                    return
                nxt = list(cmd)
                for k in range(3):
                    nxt[k] += err[k]
                off = [nxt[k] - goal[k] for k in range(3)]
                n = math.sqrt(sum(v * v for v in off))
                if n > LINEAR_FIX_MAX_M:
                    nxt[:3] = [goal[k] + off[k] * LINEAR_FIX_MAX_M / n for k in range(3)]
                self.jrec.note_cmd("fix", "%s 끝 맞춤 %d (오차 %.1fmm)" % (label, i + 1, e * 1000),
                                   LINEAR_FIX_MOVE_S, act, nxt)
                try:
                    self.d.set_cartesian_positions(nxt, self.ta.InterpolationSpace.cartesian, LINEAR_FIX_MOVE_S, False,
                                                   num_trajectory_check_samples=LINEAR_CHECK_SAMPLES)
                except Exception as ex:
                    self._say("%s 끝 맞춤 거절: %s" % (label, ex))
                    return
                cmd, prev = nxt, e
                self.busy_until = time.monotonic() + LINEAR_FIX_MOVE_S + LINEAR_FIX_SETTLE_S
            time.sleep(LINEAR_FIX_MOVE_S + LINEAR_FIX_SETTLE_S)

    def linear_move(self, dx_mm, dy_mm, dz_mm, ref=None, speed_mm_s=None, fix=None) -> dict:
        """손끝을 베이스 기준으로 직선 이동. 손끝 방향 그대로. 그리퍼 그대로.
        ref 없음: 지금 자세에서 (dx, dy, dz)mm 만큼.
        ref 있음 (손끝 자세 6개, 보통 앞 이동의 goal): ref + (dx, dy, dz)mm 로, 방향은 ref 그대로.
          연속 이동(스캔)에서 꼭 씀 — 매번 '지금 실제 자세'에서 출발하면 팔 처짐이 쌓여 방향이 점점 틀어짐
          (2026-11-20 스캔 50곳에서 손목 13~39° 틀어짐).
        speed_mm_s: 없으면 기본 20mm/s (볼트 끼우기). 공중 이동(스캔)만 더 빠르게, 최대 100mm/s."""
        try:
            d = [float(v) / 1000.0 for v in (dx_mm or 0, dy_mm or 0, dz_mm or 0)]
            r = None if ref is None else [float(v) for v in ref]
            speed = LINEAR_SPEED_M_S if speed_mm_s is None else float(speed_mm_s) / 1000.0
        except (TypeError, ValueError):
            raise ValueError("거리(mm)·ref·속도 는 숫자")
        if not math.isfinite(speed) or speed <= 0:
            raise ValueError("속도는 0 보다 큰 숫자 (mm/s)")
        speed = max(LINEAR_SPEED_M_S, min(speed, LINEAR_FAST_MAX_M_S))
        if r is not None and (len(r) != 6 or not all(math.isfinite(v) for v in r)):
            raise ValueError("ref 는 손끝 자세 숫자 6개")
        # ref 없음: d 가 곧 이번 이동 → 축마다 100mm. ref 있음: d 는 기준에서의 거리(스캔 +200mm 까지) →
        #   여기선 넉넉히 300mm 만 보고, 실제 이번 이동(지금 자리 → 목표)이 100mm 넘는지는 아래에서 봄 (2026-11-23)
        lim = LINEAR_MAX_M if r is None else LINEAR_REF_MAX_M
        if not all(math.isfinite(v) for v in d) or (r is None and not any(d)) or max(abs(v) for v in d) > lim:
            raise ValueError("직선 이동은 한 번에 축마다 ±%gmm까지 (0 제외)" % (LINEAR_MAX_M * 1000) if r is None
                             else "기준 자세에서 축마다 ±%gmm까지" % (LINEAR_REF_MAX_M * 1000))
        with self.lock:
            self._require()
            cur = [float(v) for v in self.d.get_cartesian_positions()]
            base, chained = r, False
            if r is None and self.last_lin_goal is not None and math.sqrt(
                    sum((cur[k] - self.last_lin_goal[k]) ** 2 for k in range(3))) <= LINEAR_CHAIN_TOL_M:
                base, chained = list(self.last_lin_goal), True     # A. 바로 전 목표에서 이어서
            goal = list(cur if base is None else base)
            for k in range(3):
                goal[k] += d[k]    # 볼트가 베이스보다 낮을 수 있음 → 높이 하한 없음 (경로 확인은 드라이버가)
            step = [goal[k] - cur[k] for k in range(3)]
            if max(abs(v) for v in step) > LINEAR_MAX_M:
                raise ValueError("지금 자리에서 목표까지 축마다 %gmm 넘음 (%+.0f, %+.0f, %+.0f)mm" % (
                    LINEAR_MAX_M * 1000, *(v * 1000 for v in step)))
            d = step
            dist = math.sqrt(sum(v * v for v in d))
            t = max(MIN_MOVE_S, dist / speed)
            # 경로 전체를 미리 확인 → 중간에 못 가는 자리가 있으면 드라이버가 예외 (안 움직임)
            self.jrec.note_cmd("linear", "직선 (%+.0f, %+.0f, %+.0f)mm" % tuple(v * 1000 for v in d), t, cur, goal)
            try:
                self.d.set_cartesian_positions(goal, self.ta.InterpolationSpace.cartesian, t, False,
                                               num_trajectory_check_samples=LINEAR_CHECK_SAMPLES)
            except Exception as e:     # 드라이버 거절 (경로 중 못 가는 자리) → 409, 스캔은 이 자리만 건너뜀
                self._new_cmd()
                raise DriverRejected("직선 경로 거절: %s" % e) from e
            self._new_cmd()
            self.last_lin_goal = list(goal)
            fix = (r is None) if fix is None else bool(fix)     # 화면 버튼만 끝 맞춤 (스캔은 ref 로 이어 감)
            self.busy_until = time.monotonic() + t + (LINEAR_FIX_SETTLE_S if fix else 0.0)
            tag = " · 이어서" if chained else ""
            if d[0] == 0 and d[1] == 0:
                label = "직선 %s %.0fmm" % ("↑" if d[2] > 0 else "↓", abs(d[2]) * 1000)
                self._say("%s (%.1f초, 손끝 높이 %.0f → %.0fmm%s)" % (label, t, cur[2] * 1000, goal[2] * 1000, tag))
            else:
                label = "직선 (%+.0f, %+.0f, %+.0f)mm" % (d[0] * 1000, d[1] * 1000, d[2] * 1000)
                self._say("%s (%.1f초%s)" % (label, t, tag))
            if fix:
                threading.Thread(target=self._fix_end, args=(self._gen, list(goal), label), name="linfix",
                                 daemon=True).start()
            return {"from": cur, "goal": goal, "time": t, "chained": chained, "fix": fix}

    def joint_record(self, on: bool, hz=None, note: str = "") -> dict:
        """카메라 없이 관절·손끝 값만 녹화 켜기/끄기."""
        if not on:
            was = self.jrec.on
            st = self.jrec.stop()
            if was:
                self._say("관절 녹화 정지 — %d줄 (%.1f초) → %s" % (st["rows"], st["secs"], st["path"]))
            return st
        with self.lock:
            if self.d is None:
                raise RuntimeError("팔 연결 먼저 (관절 녹화는 연결된 동안만)")
        st = self.jrec.start(hz, note)
        self._say("관절 녹화 시작 (%.0fHz) → %s" % (st["hz"], st["path"]))
        return st

    def driver_config(self) -> dict:
        """읽기 전용: 드라이버의 보상·제어 설정 (중력·마찰 보상 조정 전에 지금 값 확인용, 2026-12-01).
        팔은 안 움직임. 컨트롤러 설정 전체는 YAML 로도 저장 (<녹화폴더>/drvcfg/<시각>.yaml)."""
        def py(o, depth=0):
            if o is None or isinstance(o, (bool, int, float, str)):
                return o
            if depth > 6:
                return str(o)
            if isinstance(o, dict):
                return {str(getattr(k, "name", k)): py(v, depth + 1) for k, v in o.items()}
            try:
                return [py(v, depth + 1) for v in list(o)]
            except TypeError:
                pass
            attrs = [a for a in dir(o) if not a.startswith("_") and not callable(getattr(o, a, None))]
            return {a: py(getattr(o, a), depth + 1) for a in attrs} if attrs else str(o)
        out = {}
        with self.lock:
            if self.d is None:
                raise RuntimeError("팔 연결 먼저")
            for name in ("get_end_effector", "get_joint_characteristics", "get_effort_corrections",
                         "get_friction_coulomb_coefs", "get_friction_viscous_coefs", "get_friction_constant_terms",
                         "get_friction_transition_velocities", "get_motor_parameters", "get_algorithm_parameter",
                         "get_all_compensation_efforts", "get_all_efforts", "get_all_external_efforts",
                         "get_all_positions", "get_cartesian_positions"):
                fn = getattr(self.d, name, None)
                if fn is None:
                    continue
                try:
                    out[name[4:]] = py(fn())
                except Exception as e:
                    out[name[4:]] = "읽기 실패: %s" % e
            fn = getattr(self.d, "save_configs_to_file", None)
            if fn is not None:
                path = os.path.join(JREC_DIR, "drvcfg", time.strftime("%Y%m%d_%H%M%S") + ".yaml")
                try:
                    os.makedirs(os.path.dirname(path), exist_ok=True)
                    fn(path)
                    out["yaml"] = path
                except Exception as e:
                    out["yaml"] = "저장 실패: %s" % e
        self._say("드라이버 설정 읽음 (읽기만)" + (" → %s" % out["yaml"] if "yaml" in out else ""))
        return out

    def halt(self) -> dict:
        self._abort.set()               # 접촉 찾기가 lock 을 잡고 있어도 다음 걸음 전에 멈추게
        with self.lock:
            self._require(allow_busy=True)
            q = self.positions()
            self._new_cmd()
            self.jrec.note_cmd("halt", "멈춤", 0.3, None, q)
            self.d.set_all_positions(q, 0.3, False)
            self.busy_until = time.monotonic() + 0.3
            self._say("멈춤 — 지금 자리에서 고정")
            return self.status()

    def disconnect(self) -> dict:
        """홈 → 슬립으로 접고 끊는다 (기다림)."""
        with self.lock:
            if self.d is None:
                raise RuntimeError("연결 안 됨")
            self._new_cmd()
            d = self.d
            if self.jrec.on:
                st = self.jrec.stop()
                self._say("관절 녹화 정지 (연결 끊기) — %d줄 → %s" % (st["rows"], st["path"]))
            try:
                d.set_all_modes(self.ta.Mode.position)
                for name, pose in (("홈", HOME_POSE), ("슬립", SLEEP_POSE)):
                    goal = list(pose)
                    goal[6] = self.positions()[6]
                    t = move_time(self.positions(), goal)
                    self._say("끊기 전 %s 로 (%.1f초)" % (name, t))
                    d.set_all_positions(goal, t, True)
            except Exception as e:
                self._say("접기 실패: %s (그대로 끊음)" % e)
            try:
                d.cleanup()
            except Exception:
                pass
            self.d, self.limits, self.busy_until = None, None, 0.0
            self.grip_profile, self.grip_cmd = "bolt", None
            self._say("연결 끊음 (%s)" % self.ip)
            return self.status()


ARM: Arm | None = None


class Handler(BaseHTTPRequestHandler):
    server_version = "WxaiArm/1.0"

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
        elif self.path.split("?", 1)[0] == "/drvcfg":       # 읽기 전용 드라이버 설정
            try:
                self._json(200, {"ok": True, "result": ARM.driver_config()})
            except Exception as e:
                self._json(409, {"ok": False, "error": str(e)})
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
                result = ARM.grip_open_close(bool(req.get("open")))
            elif path == "/grip_profile":
                result = ARM.set_grip_profile(str(req.get("name", "")))
            elif path == "/grip_zero_here":
                result = ARM.grip_zero_here(str(req.get("profile", "")))
            elif path == "/pose":
                result = ARM.pose(str(req.get("name", "")))
            elif path == "/halt":
                result = ARM.halt()
            elif path == "/linear":
                result = ARM.linear_move(req.get("dx_mm"), req.get("dy_mm"), req.get("dz_mm"), req.get("ref"),
                                          req.get("speed_mm_s"), req.get("fix"))
            elif path == "/move":
                result = ARM.move_joints(req.get("joints"), str(req.get("label") or ""))
            elif path == "/jrec":
                result = ARM.joint_record(bool(req.get("on")), req.get("hz"), str(req.get("note") or ""))
            elif path == "/probe":
                result = ARM.probe(req.get("max_down_mm"), req.get("step_mm", 1.0), req.get("push_mm"))
            else:
                self._json(404, {"ok": False, "error": "not found"})
                return
            self._json(200, {"ok": True, "result": result})
        except DriverRejected as e:
            ARM._say(str(e))
            self._json(409, {"ok": False, "error": str(e)})
        except (ValueError, RuntimeError, TypeError) as e:
            self._json(400, {"ok": False, "error": str(e)})
        except Exception as e:   # 드라이버 예외도 화면에 보여줌
            ARM._say("명령 실패 (%s): %s" % (type(e).__name__, e))
            self._json(500, {"ok": False, "error": "%s: %s" % (type(e).__name__, e)})


def make_server(ta, port: int = DEFAULT_PORT, check_tcp: bool = False) -> ThreadingHTTPServer:
    global ARM
    ARM = Arm(ta, check_tcp=check_tcp)
    ThreadingHTTPServer.daemon_threads = True
    return ThreadingHTTPServer(("127.0.0.1", port), Handler)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="WXAI 팔로워 웹 조작 서버 (record_app.py 가 씀)")
    ap.add_argument("--port", type=int, default=DEFAULT_PORT)
    args = ap.parse_args(argv)
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")
    import trossen_arm as ta
    server = make_server(ta, args.port, check_tcp=True)
    print("팔 조작 서버 http://127.0.0.1:%d" % args.port, flush=True)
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
