#!/usr/bin/env python3
"""WXAI 손목 카메라 녹화 — 웹 화면 (녹화 전용, 팔로워 1대 + 카메라 1대).

  python record_app.py                 → http://127.0.0.1:8420  (Windows 는 record_windows.bat 더블클릭)
  python record_app.py --host 0.0.0.0  → 같은 망의 다른 기기에서도 접속 (로그인 없음 — 믿을 수 있는 망에서만)

화면: 왼쪽 카메라 1개, 오른쪽 ① 준비 확인 ② 녹화 설정 ③ 시작/정지 ④ 지금 상태 + 최근 녹화.
녹화·화면 확인은 wrist_record.py 를 따로 띄워서 한다 (이 서버가 꺼져도 녹화는 안 깨짐).
정지 = 정지 파일 → wrist_record 가 지금 구간을 저장하고 끝 (Windows·리눅스 공통). 두 번 누르면 강제 종료.
로봇에는 아무 명령도 보내지 않는다 (ping 만).

2026-11-17 bin_picking-main 대시보드의 🎥 녹화 탭을 떼어 내 따로 만든 앱. stdlib 만 사용.
"""
from __future__ import annotations

import argparse
import csv
import glob
import json
import os
import subprocess
import sys
import threading
import time
import urllib.error
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

APP_DIR = os.path.dirname(os.path.abspath(__file__))           # backend/
ROOT_DIR = os.path.dirname(APP_DIR)                             # wxai_record/ (현장 데이터·설정 파일 자리)
ROBOT_DIR = os.path.join(ROOT_DIR, "robot")                     # 팔 기구학·핸드아이(wxai_kin, handeye)
for _d in (APP_DIR, ROBOT_DIR):
    if _d not in sys.path:
        sys.path.insert(0, _d)

import live_tap  # noqa: E402
import wrist_record  # noqa: E402

IS_WINDOWS = os.name == "nt"
NO_WINDOW = getattr(subprocess, "CREATE_NO_WINDOW", 0)
DEFAULT_PORT = 8420
RECORD_DIR = wrist_record.default_out()
WEB_DIR = os.path.join(ROOT_DIR, "data", "web")      # 작업 콘솔 출력
RECORD_SIZES = {"848x480": (848, 480), "1280x720": (1280, 720), "640x360": (640, 360)}
RECORD_FPS = (5, 10, 15, 30)
KINDS = {"record": "녹화", "preview": "화면 확인"}
LIVE_STREAM_MAX_S = 30 * 60
# 팔 조작 서버 (arm_server.py — Windows 에선 WSL 안에서 돎). 없으면 팔 칸만 꺼지고 녹화는 그대로 됨.
ARM_URL = os.environ.get("WXAI_ARM_URL", "http://127.0.0.1:8421")
# reBot 고정 카메라 보정 화면 (ebp_rebot/bin_picking/tools/rebot_touch_web.py) — /calib/ 로 중계
CALIB_URL = os.environ.get("WXAI_CALIB_URL", "http://127.0.0.1:8422")
CALIB_SH = os.path.expanduser(os.environ.get("WXAI_CALIB_SH", "~/rebot_ws/ebp_rebot/bin_picking/tools/rebot_calib.sh"))
ARM_ACTIONS = ("connect", "disconnect", "jog", "grip", "grip_profile", "linear", "pose", "halt", "jrec")
# 저장 자세: 묶음(앵커·스페이서)마다 칸 목록. 지금 관절값을 칸에 저장 → 버튼으로 그 자세로 이동
# (팔마다 따로: 트로센은 IP, reBot 은 이름). 칸 이름 예: "spacer/G1", "anchor/G1A_END"
POSE_GROUPS = (("anchor", "앵커"), ("spacer", "스페이서"))
# [2026-12-01] 앵커는 G1~G4 → 8칸. 로봇 동작 순서(로봇 서버가 이 칸 이름으로 움직임):
#   서브인덱스: 홈 → G3 → G1A|G1B(PLC 가 컨베이어 지정) → G1x_END 까지 직선(밀어 넣기) → 놓기 → G1x 로 직선 복귀 → G3 → 홈
#   메인인덱스: G4 → G2 까지 직선(내리기) → 잡기 → G5 → 홈
#   컨베이어 A·B 는 밀어 넣는 길이가 달라 끝점을 칸으로 따로 찍는다(길이 숫자 대신 관절값).
POSE_GROUP_SLOTS = {
    "anchor": (("G1A", "서브인덱스 목적지 — 컨베이어 A 앞"),
               ("G1A_END", "컨베이어 A 끝 — G1A 에서 직선으로 밀어 넣은 자리"),
               ("G1B", "서브인덱스 목적지 — 컨베이어 B 앞"),
               ("G1B_END", "컨베이어 B 끝 — G1B 에서 직선으로 밀어 넣은 자리"),
               ("G2", "메인인덱스 목적지 — G4 에서 직선으로 내려옴"),
               ("G3", "서브인덱스 경유"),
               ("G4", "메인인덱스 경유 — G2 바로 위(맨 위)"),
               ("G5", "G2 → 홈 경유 — G2 에서 잡은 뒤 홈 가기 전에 거침")),
    "spacer": (("G1", ""), ("G2", ""), ("G3", ""), ("G4", "")),
}
POSE_SLOTS = tuple("%s/%s" % (g, s) for g, _ in POSE_GROUPS for s, _ in POSE_GROUP_SLOTS[g])
# 옛 칸 이름 → 새 칸 이름. 저장 파일을 읽을 때 한 번 옮긴다(새 칸이 비어 있을 때만).
POSE_RENAMES = {"anchor/G1": "anchor/G1A"}
POSES_FILE = os.environ.get("WXAI_POSES_FILE") or os.path.join(ROOT_DIR, "saved_poses.json")
_POSES_LOCK = threading.Lock()
JOINT_LOG_PERIOD_S = 0.1


# ── 입력 검사 ────────────────────────────────────────────────────────────

def _int(v, lo: int, hi: int, name: str) -> int:
    try:
        n = int(v)
    except (TypeError, ValueError):
        raise ValueError("%s: 정수가 아님 (%r)" % (name, v))
    if not lo <= n <= hi:
        raise ValueError("%s: %d~%d 범위 밖 (%d)" % (name, lo, hi, n))
    return n


def ipv4(v, name: str = "로봇 IP") -> str:
    parts = str(v or "").strip().split(".")
    if len(parts) != 4 or not all(p.isdigit() and 0 <= int(p) <= 255 for p in parts):
        raise ValueError("%s: IP 주소 형식이 아님 (%r)" % (name, v))
    return ".".join(str(int(p)) for p in parts)


def stop_file() -> str:
    return os.path.join(RECORD_DIR, "stop_request")


def build_command(kind: str, opts: dict) -> list:
    """작업 + 웹에서 받은 옵션 → wrist_record.py 명령. 옵션은 정해진 값만 받는다."""
    py = os.environ.get("WXAI_PYTHON") or sys.executable
    script = os.path.join(APP_DIR, "wrist_record.py")
    opts = opts or {}
    if kind == "preview":
        return [py, script, "--preview", "--width", "640", "--height", "360", "--fps", "15", "--stop-file", stop_file()]
    if kind != "record":
        raise ValueError("알 수 없는 작업: %r" % kind)
    size = str(opts.get("size", "848x480"))
    if size not in RECORD_SIZES:
        raise ValueError("화질: %s 중 하나 (%r)" % ("/".join(RECORD_SIZES), size))
    fps = _int(opts.get("fps", 15), 1, 60, "초당 장수")
    if fps not in RECORD_FPS:
        raise ValueError("초당 장수: %s 중 하나 (%d)" % ("/".join(map(str, RECORD_FPS)), fps))
    w, h = RECORD_SIZES[size]
    return [py, script, "--arm_ip", ipv4(opts.get("arm_ip", "192.168.1.103")),
            "--width", str(w), "--height", str(h), "--fps", str(fps),
            "--segment-min", str(_int(opts.get("segment_min", 5), 1, 60, "파일 나누기")),
            "--out", RECORD_DIR, "--stop-file", stop_file()]


# ── 프로세스 ─────────────────────────────────────────────────────────────

def pid_alive(pid: int) -> bool:
    if pid <= 0:
        return False
    if IS_WINDOWS:   # Windows 의 os.kill(pid, 0) 은 확인이 아니라 Ctrl+C 보내기 → 쓰면 안 됨
        import ctypes

        k32 = ctypes.windll.kernel32
        h = k32.OpenProcess(0x1000, False, int(pid))   # PROCESS_QUERY_LIMITED_INFORMATION
        if not h:
            return False
        try:
            code = ctypes.c_ulong()
            return bool(k32.GetExitCodeProcess(h, ctypes.byref(code))) and code.value == 259   # STILL_ACTIVE
        finally:
            k32.CloseHandle(h)
    try:
        os.kill(pid, 0)
    except ProcessLookupError:
        return False
    except PermissionError:
        return True
    return True


def kill_tree(pid: int) -> None:
    if IS_WINDOWS:
        subprocess.run(["taskkill", "/PID", str(int(pid)), "/T", "/F"], stdout=subprocess.DEVNULL,
                       stderr=subprocess.DEVNULL, timeout=10, creationflags=NO_WINDOW)
    else:
        import signal

        try:
            os.killpg(int(pid), signal.SIGKILL)
        except ProcessLookupError:
            pass


def tail_lines(path: str, n: int = 80, max_bytes: int = 32 * 1024) -> list:
    try:
        with open(path, "rb") as f:
            f.seek(0, os.SEEK_END)
            size = f.tell()
            f.seek(max(0, size - max_bytes))
            data = f.read()
    except OSError:
        return []
    lines = data.decode("utf-8", "replace").replace("\r", "\n").split("\n")
    if size > max_bytes:
        lines = lines[1:]
    return [x for x in lines if x.strip()][-n:]


class JobManager:
    """녹화 또는 화면 확인 하나만 띄워 관리."""

    def __init__(self, web_dir: str = WEB_DIR):
        self.web_dir = web_dir
        self._lock = threading.RLock()
        self._proc = None
        self._job = None
        self._last = None
        self._stop_sent = 0
        os.makedirs(self.web_dir, exist_ok=True)

    def running(self) -> dict | None:
        with self._lock:
            return dict(self._job) if self._job else None

    def start(self, kind: str, opts: dict | None = None) -> dict:
        opts = dict(opts or {})
        cmd = build_command(kind, opts)
        with self._lock:
            if self._job and self._job["kind"] == "preview" and kind == "record":
                self._stop_and_wait(8.0)          # 화면 확인이 카메라를 놓아야 녹화가 카메라를 엶
            if self._job:
                raise RuntimeError("이미 %s 중 — 먼저 정지" % KINDS.get(self._job["kind"], self._job["kind"]))
            other = _foreign_recording()
            if other:
                raise RuntimeError("이 화면 밖에서 녹화가 돌고 있음 (pid %s) — 먼저 정지" % other["pid"])
            os.makedirs(RECORD_DIR, exist_ok=True)
            try:
                os.remove(stop_file())
            except OSError:
                pass
            out = os.path.join(self.web_dir, "job_%s_%s.out" % (time.strftime("%Y%m%d_%H%M%S"), kind))
            env = dict(os.environ, PYTHONUNBUFFERED="1", PYTHONIOENCODING="utf-8")
            if IS_WINDOWS:
                group = dict(creationflags=subprocess.CREATE_NEW_PROCESS_GROUP | NO_WINDOW)
            else:
                group = dict(start_new_session=True)
            with open(out, "ab") as logf:
                proc = subprocess.Popen(cmd, stdin=subprocess.DEVNULL, stdout=logf, stderr=subprocess.STDOUT,
                                        cwd=APP_DIR, env=env, **group)
            self._proc = proc
            self._stop_sent = 0
            self._job = {"kind": kind, "pid": proc.pid, "started": time.time(), "opts": opts, "out": out}
            threading.Thread(target=self._wait, args=(proc,), daemon=True).start()
            return dict(self._job)

    def stop(self) -> dict:
        """첫 번째 = 정지 파일 (지금 구간 저장하고 끝). 두 번째 = 강제 종료."""
        with self._lock:
            job = self._job
            if not job:
                other = _foreign_recording()
                if other:   # 이 화면을 다시 켜기 전에 시작한 녹화도 정지 파일로 멈출 수 있음
                    _write_stop_file()
                    return {"kind": "record", "pid": other["pid"], "foreign": True}
                raise RuntimeError("실행 중인 작업 없음")
            if self._stop_sent == 0:
                _write_stop_file()
            else:
                kill_tree(int(job["pid"]))
            self._stop_sent += 1
            return {"kind": job["kind"], "pid": job["pid"], "force": self._stop_sent > 1}

    def _stop_and_wait(self, timeout: float) -> None:
        self.stop()
        deadline = time.monotonic() + timeout
        while self._job and time.monotonic() < deadline:
            self._lock.release()
            try:
                time.sleep(0.1)
            finally:
                self._lock.acquire()
        if self._job:
            kill_tree(int(self._job["pid"]))

    def _wait(self, proc) -> None:
        code = proc.wait()
        with self._lock:
            if self._proc is proc:
                self._last = dict(self._job, ended=time.time(), code=code)
                self._job = None
                self._proc = None

    def status(self) -> dict:
        with self._lock:
            job = dict(self._job) if self._job else None
            last = dict(self._last) if self._last else None
            sent = self._stop_sent if job else 0
        src = job or last
        return {"job": job, "last": last, "stop_sent": sent,
                "console": tail_lines(src["out"]) if src and src.get("out") else []}


def _write_stop_file() -> None:
    os.makedirs(RECORD_DIR, exist_ok=True)
    with open(stop_file(), "w") as f:
        f.write(str(time.time()))


def _foreign_recording() -> dict | None:
    """record_status.json 이 '녹화 중'이고 그 pid 가 살아 있으면 (이 서버가 띄운 게 아니어도)."""
    try:
        with open(os.path.join(RECORD_DIR, "record_status.json"), encoding="utf-8") as f:
            st = json.load(f)
    except (OSError, ValueError):
        return None
    if st.get("recording") and pid_alive(int(st.get("pid") or 0)) and time.time() - float(st.get("updated") or 0) < 30:
        if _CONTROL is None or not _CONTROL.running() or int(_CONTROL.running()["pid"]) != int(st["pid"]):
            return st
    return None


# ── 녹화 상태 · 장치 확인 ────────────────────────────────────────────────

def record_status(rec_dir: str | None = None, recent: int = 6) -> dict:
    rec_dir = rec_dir or RECORD_DIR
    out = {"dir": rec_dir, "status": None, "sessions": []}
    try:
        with open(os.path.join(rec_dir, "record_status.json"), encoding="utf-8") as f:
            out["status"] = json.load(f)
    except (OSError, ValueError):
        pass
    try:
        names = sorted((n for n in os.listdir(rec_dir) if n[:2] == "20" and os.path.isdir(os.path.join(rec_dir, n))),
                       reverse=True)[:recent]
    except OSError:
        names = []
    for n in names:
        d = os.path.join(rec_dir, n)
        try:
            with open(os.path.join(d, "session.json"), encoding="utf-8") as f:
                meta = json.load(f)
        except (OSError, ValueError):
            meta = {}
        size = 0
        try:
            for fn in os.listdir(d):
                size += os.path.getsize(os.path.join(d, fn))
        except OSError:
            pass
        out["sessions"].append({"name": n, "started": meta.get("started", ""), "ended": meta.get("ended", ""),
                                "frames": meta.get("frames"), "segments": len(meta.get("segments") or []),
                                "end_reason": meta.get("end_reason", ""), "arm_ip": meta.get("arm_ip", ""),
                                "fps": meta.get("fps"), "bytes": size, "mock": meta.get("camera_serial") == "MOCK"})
    return out


_CAM = {"t": 0.0, "devs": []}


def find_camera(max_age: float = 5.0) -> list:
    """RealSense 가 꽂혀 있는지. 카메라를 열지 않는다 (녹화 중에도 안전). 결과는 5초 동안 재사용."""
    if wrist_record.mock_on():
        return [{"name": "MOCK 가짜 카메라", "id": "mock"}]
    if time.monotonic() - _CAM["t"] < max_age:
        return list(_CAM["devs"])
    devs = _find_camera_windows() if IS_WINDOWS else _find_camera_linux()
    _CAM.update(t=time.monotonic(), devs=devs)
    return list(devs)


def _find_camera_windows() -> list:
    """장치 관리자 목록에서 RealSense(USB VID_8086) 찾기."""
    ps = ("Get-CimInstance Win32_PnPEntity -Filter \"DeviceID LIKE 'USB\\\\VID_8086%'\" | "
          "Where-Object { $_.Name -like '*RealSense*' -and $_.Status -eq 'OK' } | "
          "ForEach-Object { $_.DeviceID + '|' + $_.Name }")
    devs, seen = [], set()
    try:
        r = subprocess.run(["powershell", "-NoProfile", "-NonInteractive", "-Command", ps], stdout=subprocess.PIPE,
                           stderr=subprocess.DEVNULL, timeout=15, creationflags=NO_WINDOW)
    except Exception:
        return devs
    for line in r.stdout.decode("utf-8", "replace").splitlines():
        if "|" not in line:
            continue
        dev_id, name = line.strip().split("|", 1)
        key = dev_id.upper().split("\\")[1][:17] if "\\" in dev_id else dev_id   # VID_8086&PID_xxxx: 인터페이스 여러 개 → 1대
        if key not in seen:
            seen.add(key)
            devs.append({"name": name, "id": dev_id})
    return devs


def _find_camera_linux() -> list:
    base = "/sys/bus/usb/devices"
    devs = []
    try:
        names = os.listdir(base)
    except OSError:
        return devs
    for name in names:
        def rd(f):
            try:
                with open(os.path.join(base, name, f)) as fh:
                    return fh.read().strip()
            except OSError:
                return ""
        if rd("idVendor") == "8086" and ("RealSense" in rd("product") or rd("idProduct") in ("0b5b", "0b07", "0b3a", "0b64")):
            devs.append({"name": rd("product") or "RealSense", "id": name})
    return devs


class Pinger:
    """화면에 넣은 로봇 IP 로 5초마다 ping 1번. 로봇에 명령은 안 보낸다."""

    def __init__(self, period: float = 5.0):
        self.period = period
        self.ip = ""
        self.ok = None
        self._started = False

    def watch(self, ip: str) -> None:
        if ip != self.ip:
            self.ip, self.ok = ip, None
        if not self._started:
            self._started = True
            threading.Thread(target=self._loop, name="pinger", daemon=True).start()

    def _loop(self) -> None:
        while True:
            ip = self.ip
            if ip:
                ok = wrist_record.ping(ip)
                if ip == self.ip:
                    self.ok = ok
            time.sleep(self.period)


_PINGER = Pinger()
_CONTROL: JobManager | None = None


# ── 스캔: 저장 자세 위에서 여러 자리로 옮겨 가며 사진 (2026-11-20 스페이서 G2·G4) ──────────────
# 저장 자세(예: 스페이서 G2)로 간 뒤 수직으로 올라가 그 위 상자 안 50곳을 직선 이동으로 돈다.
# 저장 자세보다 아래로는 안 내려감 (판에 부딪힘). 카메라 방향은 저장 자세 그대로.
# 사진 = 스캔 동안 녹화한 영상에서, 자리마다 멈추고 SCAN_SETTLE_S 뒤 시각의 프레임 (원본 해상도).
# 2026-11-23 범위 넓힘: ±30mm·+50~120mm 는 50장이 거의 같은 사진 → 넓힘, 공중 이동 80mm/s.
#   이웃한 두 자리 사이는 축마다 100mm 이하 (arm_server LINEAR_MAX_M).
#   ⚠ 실기(스페이서 G4): ±80mm·+125mm 까지 됨, (+80, +40, +162)mm 에서 드라이버가 IK 실패로 거절 →
#   그 뒤 드라이버가 같은 오류를 계속 내며 먹통 (관절도 못 읽음, 컨트롤러 껐다 켬). 거절 = 건너뛰기 불가.
#   → 성공한 범위 안쪽(±70mm·+50~110mm)으로 줄이고, 거절되면 바로 스캔 멈춤.
#   2026-11-23 오후: 앵커 B·C 는 접힘선 아래 작은 네모 구멍(5~8px)으로만 갈림 → 가까이 찍음.
#   +50~110mm 에선 앵커 70~110px → +15~60mm (저장 자세를 앵커 바로 위에 두면 앵커 150px 이상).
#   가까우면 화면이 좁아 옆 이동 ±70mm 는 앵커가 화면 밖으로 → ±40mm.
SCAN_XY_MM = (-40.0, -20.0, 0.0, 20.0, 40.0)          # 앞뒤(x)·좌우(y) 5×5
SCAN_Z_MM = (15.0, 26.0, 37.0, 48.0, 60.0)            # 저장 자세 위 높이 5단 (1회차, 줄 0→4)
SCAN_Z2_MM = (20.0, 31.0, 42.0, 53.0, 56.0)           # 2회차 (줄 4→0, 1회차와 같은 자리가 안 나오게)
SCAN_SPEED_MM_S = 80.0
SCAN_SETTLE_S = 0.7
SCAN_MOVE_TIMEOUT_S = 30.0
# 스캔 전에 50곳을 WXAI 기구학(wxai_kin)으로 미리 계산해 못 가는 자리는 안 보냄 (2026-11-23).
# 실기 검증: 드라이버가 거절한 두 자리(G4 새 25번, G4 옛 ±80 16번)를 미리 잡음. 끝자리 몇 곳은 실제론
# 갔는데도 못 감으로 봄(모델이 ~6mm 보수적) → 건너뜀 (안전한 쪽).
SCAN_PRECHECK = True
SCAN_MIN_OK = 10                                      # 갈 수 있는 자리가 이보다 적으면 시작 안 함


def scan_offsets() -> list:
    """저장 자세 기준 (dx, dy, dz)mm 50곳 (모두 다름). 1회차 줄 0→4 (높이 50→200), 2회차 줄 4→0 (190→69).
    x 는 처음부터 끝까지 지그재그 (회차가 바뀌어도 이어짐 → 이웃 자리 사이가 늘 가까움)."""
    pts = []
    n = len(SCAN_XY_MM)
    k = 0
    for rnd in range(2):
        rows = range(n) if rnd == 0 else range(n - 1, -1, -1)
        for r in rows:
            z = SCAN_Z_MM[r] if rnd == 0 else SCAN_Z2_MM[r]
            xs = SCAN_XY_MM if k % 2 == 0 else SCAN_XY_MM[::-1]
            pts.extend((x, SCAN_XY_MM[r], z) for x in xs)
            k += 1
    return pts


def pick_frames(seg_rows: list, marks: list) -> list:
    """seg_rows: [(영상 이름, 프레임 번호, wall_time_ns)] 시각순. 표시 시각마다 그 뒤 첫 프레임 (없으면 None)."""
    out = []
    for t in marks:
        hit = next(((v, f, w) for v, f, w in seg_rows if w >= t), None)
        out.append(hit if hit and hit[2] - t < 1e9 else None)
    return out


class ScanJob:
    """스캔 하나만. 비상 정지(estop)는 같은 잠금 안에서 취소 표시 → 그 뒤로는 이동 명령을 안 보냄."""

    def __init__(self):
        self._lock = threading.Lock()          # 이동 명령 보내기 ↔ 비상 정지
        self._cancel = threading.Event()
        self._thread = None
        self.state = {"running": False, "slot": "", "i": 0, "n": 0, "msg": "", "dir": "", "photos": 0}

    def running(self) -> bool:
        return bool(self._thread and self._thread.is_alive())

    def status(self) -> dict:
        return dict(self.state, running=self.running())

    def start(self, slot: str) -> dict:
        if self.running() or _CALIB.running() or _MEASURE.running():
            raise RuntimeError("이미 스캔·보정 촬영·위치 재기 중")
        st = arm_call("GET", "/status", timeout=2.0)
        if not st.get("connected"):
            raise RuntimeError("팔이 연결 안 됨")
        p = saved_poses(st).get(slot)
        if not p:
            raise ValueError("%s 칸이 비어 있음" % slot)
        if _CONTROL.running():
            raise RuntimeError("녹화·화면 확인을 먼저 정지 (스캔이 녹화를 직접 켜고 끔)")
        self._cancel.clear()
        self.state = {"running": True, "slot": slot, "i": 0, "n": len(scan_offsets()), "msg": "시작",
                      "dir": "", "photos": 0}
        self._thread = threading.Thread(target=self._run, args=(slot, p["joints"][:6], st.get("ip", "")),
                                        daemon=True)
        self._thread.start()
        return self.status()

    def estop(self) -> dict:
        """비상 정지: 스캔 취소 + 팔 그 자리 고정 (힘 빼지 않음 — 빼면 팔이 떨어짐)."""
        with self._lock:
            self._cancel.set()
            try:
                arm_call("POST", "/halt", {}, timeout=3.0)
                msg = "비상 정지 — 팔 그 자리 고정"
            except RuntimeError as e:
                msg = "비상 정지: 팔 멈춤 실패 (%s) — 실제 비상정지 버튼을 누르세요" % e
        self.state["msg"] = msg
        return {"msg": msg, "scan": self.status()}

    def _say(self, msg: str) -> None:
        self.state["msg"] = msg
        print("[스캔] " + msg, flush=True)

    def _cmd(self, path: str, body: dict) -> dict:
        with self._lock:
            if self._cancel.is_set():
                raise InterruptedError
            res = arm_call("POST", path, body, timeout=15.0).get("result") or {}
        t_end = time.monotonic() + SCAN_MOVE_TIMEOUT_S
        time.sleep(0.2)
        while True:
            if self._cancel.wait(0.1):
                raise InterruptedError
            st = arm_call("GET", "/status", timeout=2.0)
            if not st.get("busy"):
                return res
            if time.monotonic() > t_end:
                raise RuntimeError("이동이 %g초 안에 안 끝남" % SCAN_MOVE_TIMEOUT_S)

    def _plan(self, joints: list) -> tuple:
        """50곳 중 팔이 갈 수 있는 자리를 미리 계산 (wxai_kin IK). 못 가는 자리를 드라이버에 보내면 드라이버가
        먹통이 되므로 (2026-11-23 실기 두 번) 아예 안 보냄. 반환 ([(자리, 됨?, 이유)], 끝에 위로 올라가도 되나)."""
        pts = scan_offsets()
        if not SCAN_PRECHECK:
            return [(p, True, "") for p in pts], True
        import wxai_kin

        self._say("갈 수 있는 자리 계산 중…")
        plan = wxai_kin.plan_offsets(joints, pts, SCAN_Z_MM[0])
        n_ok = sum(1 for _, ok, _ in plan if ok)
        if n_ok < SCAN_MIN_OK:
            raise RuntimeError("갈 수 있는 자리가 %d/%d 곳뿐 — 저장 자세를 팔 안쪽(베이스 가까이)에 다시 저장"
                               % (n_ok, len(plan)))
        lift_ok = wxai_kin.end_lift_ok(joints, [p for p, ok, _ in plan if ok], SCAN_Z_MM[0], SCAN_Z_MM[-1])
        self.state["n"] = len(plan)
        self._say("갈 수 있는 자리 %d/%d 곳" % (n_ok, len(plan)))
        return plan, lift_ok

    def _run(self, slot: str, joints: list, arm_ip: str) -> None:
        label = dict(POSE_GROUPS).get(slot.split("/")[0], "") + " " + slot.split("/")[-1]
        marks, started = [], False
        try:
            plan, lift_ok = self._plan(joints)
            _CONTROL.start("record", {"arm_ip": arm_ip or "192.168.1.104"})
            started = True
            t_end = time.monotonic() + 25
            while True:                         # 카메라가 프레임을 쓰기 시작할 때까지
                rs = record_status().get("status") or {}
                if rs.get("recording") and rs.get("frames", 0) > 15:
                    break
                if not _CONTROL.running() or time.monotonic() > t_end:
                    raise RuntimeError("녹화가 안 켜짐 — 카메라 확인")
                if self._cancel.wait(0.3):
                    raise InterruptedError
            self.state["dir"] = rs.get("session_dir", "")
            self._say("%s 로 이동" % label)
            self._cmd("/move", {"joints": joints, "label": label + " (스캔)"})
            self._say("수직으로 %.0fmm 올라감" % SCAN_Z_MM[0])
            # 기준 = 올라간 자리의 '명령' 자세. 50곳 모두 이 기준 + 오프셋으로 보냄 (방향 고정, 처짐이 안 쌓임)
            ref = self._cmd("/linear", {"dz_mm": SCAN_Z_MM[0], "speed_mm_s": SCAN_SPEED_MM_S,
                                        "fix": False}).get("goal")   # 스캔은 끝 맞춤 없이 (예전 그대로)
            if not ref or len(ref) != 6:
                raise RuntimeError("기준 자세를 못 받음")
            z0 = SCAN_Z_MM[0]
            cur = (0.0, 0.0, z0)
            for i, (pt, ok, why) in enumerate(plan):
                if not ok:                              # 미리 계산에서 못 가는 자리 → 보내지 않음
                    self.state["i"] = i + 1
                    self._say("%d/%d 건너뜀 (%+.0f, %+.0f, +%.0f)mm — %s" % (i + 1, len(plan), *pt, why))
                    continue
                if pt != cur:
                    try:
                        self._cmd("/linear", {"ref": ref, "dx_mm": pt[0], "dy_mm": pt[1], "dz_mm": pt[2] - z0,
                                              "speed_mm_s": SCAN_SPEED_MM_S})
                    except ArmDriverError as e:          # 드라이버 거절 뒤엔 드라이버가 먹통 → 더 보내지 않음
                        raise ArmDriverError("%d번째 자리 (%+.0f, %+.0f, +%.0f)mm 를 팔이 못 감 — 팔 컨트롤러를 "
                                             "껐다 켜고 다시 연결, 저장 자세를 팔 안쪽에 다시 저장 (%s)"
                                             % (i + 1, *pt, e))
                cur = pt
                if self._cancel.wait(SCAN_SETTLE_S):
                    raise InterruptedError
                st = arm_call("GET", "/status", timeout=2.0)
                marks.append({"i": i, "slot": slot, "dx_mm": pt[0], "dy_mm": pt[1], "dz_mm": pt[2],
                              "wall_time_ns": time.time_ns(), "joints": st.get("joints")})
                self.state["i"] = i + 1
                self._say("%d/%d (%+.0f, %+.0f, +%.0f)mm" % (i + 1, len(scan_offsets()), *pt))
            self._say("끝 — 맨 위(+%.0fmm)로" % SCAN_Z_MM[-1] if lift_ok else "끝 — 그 자리 (위로는 팔이 못 감)")
            while lift_ok and cur[2] < SCAN_Z_MM[-1]:  # 한 번에 90mm 씩 (축마다 100mm 제한)
                z = min(SCAN_Z_MM[-1], cur[2] + 90.0)
                self._cmd("/linear", {"ref": ref, "dx_mm": cur[0], "dy_mm": cur[1], "dz_mm": z - z0,
                                      "speed_mm_s": SCAN_SPEED_MM_S})
                cur = (cur[0], cur[1], z)
            msg = "스캔 끝"
        except InterruptedError:
            msg = "비상 정지로 스캔 취소 (%d장까지)" % len(marks)
        except Exception as e:
            msg = "스캔 멈춤: %s (%d장까지)" % (e, len(marks))
            try:
                arm_call("POST", "/halt", {}, timeout=3.0)
            except RuntimeError:
                pass
        finally:
            if started:
                try:
                    _CONTROL.stop()
                except RuntimeError:
                    pass
                t_end = time.monotonic() + 20
                while _CONTROL.running() and time.monotonic() < t_end:
                    time.sleep(0.2)
        try:
            n = self._save_photos(marks) if marks and self.state["dir"] else 0
            self.state["photos"] = n
            self._say("%s — 사진 %d장 → %s" % (msg, n, os.path.join(self.state["dir"], "scan")))
        except Exception as e:
            self._say("%s — 사진 뽑기 실패: %s" % (msg, e))
        self.state["running"] = False

    def _save_photos(self, marks: list) -> int:
        import cv2

        d = self.state["dir"]
        out = os.path.join(d, "scan")
        os.makedirs(out, exist_ok=True)
        n = 0
        with open(os.path.join(out, "scan.csv"), "w", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            w.writerow(["file", "slot", "i", "dx_mm", "dy_mm", "dz_mm", "video", "frame", "wall_time_ns",
                        "j0", "j1", "j2", "j3", "j4", "j5", "gripper_m"])
            for m, (v, fr, wt), img in marked_frames(d, marks):
                fn = "%s_%02d.jpg" % (m["slot"].replace("/", "_"), m["i"])
                cv2.imwrite(os.path.join(out, fn), img, [int(cv2.IMWRITE_JPEG_QUALITY), 95])
                q = list(m["joints"] or [])[:7]
                w.writerow([fn, m["slot"], m["i"], m["dx_mm"], m["dy_mm"], m["dz_mm"], v, fr, wt] +
                           ["%.5f" % x for x in q] + [""] * (7 - len(q)))
                n += 1
        return n


def marked_frames(d: str, marks: list) -> list:
    """녹화 폴더 d 의 영상에서, 표시(marks[k]["wall_time_ns"]) 시각 바로 뒤 프레임들.
    반환 [(표시, (영상 이름, 프레임 번호, wall_time_ns), BGR 사진)] — 못 찾은 표시는 빠짐."""
    import cv2

    rows = []
    for c in sorted(glob.glob(os.path.join(d, "seg_*.csv"))):
        name = os.path.splitext(os.path.basename(c))[0]
        with open(c, encoding="utf-8") as f:
            for r in csv.DictReader(f):
                rows.append((name, int(r["frame"]), int(r["wall_time_ns"])))
    rows.sort(key=lambda r: r[2])
    caps, out = {}, []
    try:
        for m, h in zip(marks, pick_frames(rows, [m["wall_time_ns"] for m in marks])):
            if h is None:
                continue
            v, fr, _wt = h
            cap = caps.get(v) or caps.setdefault(v, cv2.VideoCapture(os.path.join(d, v + ".mp4")))
            cap.set(cv2.CAP_PROP_POS_FRAMES, fr)
            ok, img = cap.read()
            if ok:
                out.append((m, h, img))
    finally:
        for cap in caps.values():
            cap.release()
    return out


_SCAN = ScanJob()


# ── 핸드아이 보정 촬영 (2026-11-26, 009 트로센 팔) ─────────────────────────────────
# 저장 자세 = 손목 카메라 화면 가운데에 ChArUco 보드가 보이는 자세 (카메라-보드 20~35cm).
# 그 자세에서 보드를 한 번 찾고(실시간 화면 1장), 관절을 흔든 자세 CALIB_N 개를 만들어
# (보드가 화면 안 · 카메라/손목/손끝이 보드 면 위 · 관절 한계 안, handeye.generate_poses)
# 하나씩 관절 이동 → 멈춤 → 표시. 끝나면 녹화 영상에서 표시 시각 프레임을 뽑아 <세션>/calib/ 에
# sample_XX.png/.json (관절·K) 로 저장하고 바로 X 를 계산 (handeye.run_solve → handeye_result.json,
# overlay_sheet.jpg). 녹화를 직접 켜고 끈다.
CALIB_N = 20
CALIB_SETTLE_S = 1.2           # 관절 이동 뒤 흔들림 가라앉을 때까지
CALIB_LIVE_TIMEOUT_S = 5.0


class CalibJob(ScanJob):
    """보정 촬영 하나만. 이동·비상 정지·진행 표시는 스캔과 같은 방식."""

    def start(self, slot: str, square_mm) -> dict:
        import handeye

        try:
            square_mm = float(square_mm)
        except (TypeError, ValueError):
            raise ValueError("보드 칸 크기(mm)를 숫자로 — 가로 6칸 길이를 재서 6으로 나눈 값")
        spec = handeye.BoardSpec.from_measured(square_mm)
        if self.running() or _SCAN.running() or _MEASURE.running():
            raise RuntimeError("스캔·보정 촬영·위치 재기 중")
        st = arm_call("GET", "/status", timeout=2.0)
        if not st.get("connected"):
            raise RuntimeError("팔이 연결 안 됨")
        if slot == "here":          # 지금 자세 (화면 기본값)
            if st.get("busy"):
                raise RuntimeError("팔이 움직이는 중 — 멈춘 뒤에")
            p = {"joints": list(st.get("joints") or [])[:6]}
            if len(p["joints"]) != 6:
                raise RuntimeError("지금 관절값을 못 읽음")
        else:
            p = saved_poses(st).get(slot)
            if not p:
                raise ValueError("%s 칸이 비어 있음" % slot)
        if _CONTROL.running():
            raise RuntimeError("녹화·화면 확인을 먼저 정지 (보정 촬영이 녹화를 직접 켜고 끔)")
        self._cancel.clear()
        self.state = {"running": True, "slot": slot, "i": 0, "n": CALIB_N, "msg": "시작", "dir": "", "photos": 0,
                      "result": None}
        self._thread = threading.Thread(target=self._run, args=(slot, p["joints"][:6], st.get("ip", ""), spec),
                                        daemon=True)
        self._thread.start()
        return self.status()

    def _say(self, msg: str) -> None:
        self.state["msg"] = msg
        print("[보정] " + msg, flush=True)

    def _live_frame(self, since: float):
        """실시간 화면 파일(live_tap, 640폭 JPEG)에서 since 뒤에 쓰인 1장."""
        import cv2

        path = os.path.join(live_tap.live_dir(), "color.jpg")
        t_end = time.monotonic() + CALIB_LIVE_TIMEOUT_S
        while time.monotonic() < t_end:
            live_tap.touch_want()
            try:
                if os.path.getmtime(path) > since:
                    img = cv2.imread(path)
                    if img is not None:
                        return img
            except OSError:
                pass
            if self._cancel.wait(0.2):
                raise InterruptedError
        raise RuntimeError("실시간 화면이 안 옴 — 카메라 확인")

    def _run(self, slot: str, joints: list, arm_ip: str, spec) -> None:
        import handeye
        import numpy as np

        label = "지금 자세" if slot == "here" else dict(POSE_GROUPS).get(slot.split("/")[0], "") + " " + slot.split("/")[-1]
        marks, started, intr = [], False, None
        try:
            _CONTROL.start("record", {"arm_ip": arm_ip or "192.168.1.104"})
            started = True
            t_end = time.monotonic() + 25
            while True:
                rs = record_status().get("status") or {}
                if rs.get("recording") and rs.get("frames", 0) > 15:
                    break
                if not _CONTROL.running() or time.monotonic() > t_end:
                    raise RuntimeError("녹화가 안 켜짐 — 카메라 확인")
                if self._cancel.wait(0.3):
                    raise InterruptedError
            self.state["dir"] = rs.get("session_dir", "")
            with open(os.path.join(self.state["dir"], "session.json"), encoding="utf-8") as f:
                intr = json.load(f).get("intrinsics")
            if not intr:
                raise RuntimeError("카메라 내부값이 session.json 에 없음 (wrist_record.py 업데이트 필요)")
            self._say("%s 로 이동" % label)
            self._cmd("/move", {"joints": joints, "label": label + " (보정)"})
            if self._cancel.wait(CALIB_SETTLE_S):
                raise InterruptedError
            self._say("보드 찾는 중")
            live = self._live_frame(time.time())
            K_live, dist = handeye.intrinsics_K(intr, live.shape[1] / float(intr["width"]))
            det = handeye.detect_board(live, K_live, spec, dist)
            if not det.ok:
                raise RuntimeError("저장 자세에서 보드가 안 보임 (%s) — 보드를 화면 가운데에 두고 다시" % det.reason)
            q0 = np.asarray(arm_call("GET", "/status", timeout=2.0).get("joints")[:6], dtype=np.float64)
            T_base_board = handeye.link6_T(q0) @ handeye.doc_X() @ det.T_cam_board
            K, dist = handeye.intrinsics_K(intr)
            poses = handeye.generate_poses(q0, T_base_board, K, (intr["width"], intr["height"]), spec, CALIB_N)
            self.state["n"] = len(poses) + 1
            seq = [("중심", q0)] + [("%d" % (k + 1), q) for k, q in enumerate(poses)]
            for k, (name, q) in enumerate(seq):
                if k:
                    self._cmd("/move", {"joints": [float(v) for v in q], "label": "보정 %s/%d" % (name, len(poses))})
                if self._cancel.wait(CALIB_SETTLE_S):
                    raise InterruptedError
                st = arm_call("GET", "/status", timeout=2.0)
                marks.append({"i": k, "wall_time_ns": time.time_ns(), "joints": st.get("joints")})
                self.state["i"] = k + 1
                self._say("%d/%d 찍음" % (k + 1, len(seq)))
            self._say("저장 자세로 돌아감")
            self._cmd("/move", {"joints": joints, "label": label})
            msg = "보정 촬영 끝"
        except InterruptedError:
            msg = "비상 정지로 보정 촬영 취소 (%d장까지)" % len(marks)
        except Exception as e:
            msg = "보정 촬영 멈춤: %s (%d장까지)" % (e, len(marks))
            try:
                arm_call("POST", "/halt", {}, timeout=3.0)
            except RuntimeError:
                pass
        finally:
            if started:
                try:
                    _CONTROL.stop()
                except RuntimeError:
                    pass
                t_end = time.monotonic() + 20
                while _CONTROL.running() and time.monotonic() < t_end:
                    time.sleep(0.2)
        try:
            n = self._save_samples(marks, intr) if marks and intr and self.state["dir"] else 0
            self.state["photos"] = n
            out = os.path.join(self.state["dir"], "calib")
            if n >= 5:
                self._say("%s — %d장, X 계산 중" % (msg, n))
                rep = handeye.run_solve(handeye.load_samples(out), spec, out)
                self.state["result"] = {k: rep[k] for k in ("best_method", "n_used", "n_samples", "reproj_px_mean",
                                                            "rotation_span_deg", "board_center_base_m")}
                self._say("%s — %s → %s" % (msg, handeye.summary_line(rep), out))
            else:
                self._say("%s — 사진 %d장 (계산하려면 5장 이상)" % (msg, n))
        except Exception as e:
            self._say("%s — 계산 실패: %s" % (msg, e))
        self.state["running"] = False

    def _save_samples(self, marks: list, intr: dict) -> int:
        import handeye

        out = os.path.join(self.state["dir"], "calib")
        K, dist = handeye.intrinsics_K(intr)
        n = 0
        for m, (v, fr, wt), img in marked_frames(self.state["dir"], marks):
            q = list(m["joints"] or [])
            if len(q) < 6:
                continue
            handeye.save_sample(out, "sample_%02d" % m["i"], img, q[:6], K, dist,
                                {"video": v, "frame": fr, "wall_time_ns": wt, "intrinsics": intr})
            n += 1
        return n


_CALIB = CalibJob()


# ── 위치 재기 (2026-11-26): 팔은 안 움직임. 지금 자세에서 1장 → 보드·마커의 로봇 베이스 좌표 ──────────
# 가장 최근 보정 결과 X (녹화 폴더 */calib/handeye_result.json, 없으면 도면값). 사진은 녹화를 잠깐 켜서
# 원본 해상도 1장 (실시간 화면은 640폭 JPEG 라 덜 정확). 결과: <세션>/measure/ (photo.png, measure.jpg, measure.json)
class MeasureJob:
    def __init__(self):
        self._thread = None
        self._last = None           # 마지막 사진·K·관절·X (클릭 재기용)
        self._plane_z = None        # 작업면 높이 z mm (보드로 잰 값 또는 마지막 입력)
        self.state = {"running": False, "msg": "", "text": "", "dir": "", "result": None, "photo_ver": 0,
                      "plane_z_mm": None, "click_text": ""}

    def running(self) -> bool:
        return bool(self._thread and self._thread.is_alive())

    def status(self) -> dict:
        return dict(self.state, running=self.running())

    def start(self, square_mm=None, marker_mm=None) -> dict:
        import handeye

        spec, mk = None, None
        try:
            if square_mm not in (None, ""):
                spec = handeye.BoardSpec.from_measured(float(square_mm))
            if marker_mm not in (None, ""):
                mk = float(marker_mm)
                if not 5.0 <= mk <= 200.0:
                    raise ValueError
        except (TypeError, ValueError):
            raise ValueError("보드 칸 크기(10~40mm)·마커 한 변(5~200mm)을 숫자로")
        # 둘 다 비워도 됨 → 사진만 찍고 모서리를 클릭해서 잼 (마커 없이, 2026-11-26)
        if self.running() or _SCAN.running() or _CALIB.running():
            raise RuntimeError("다른 작업 중 (스캔·보정·위치 재기)")
        st = arm_call("GET", "/status", timeout=2.0)
        if not st.get("connected"):
            raise RuntimeError("팔이 연결 안 됨 (관절값이 있어야 로봇 좌표를 계산)")
        if st.get("busy"):
            raise RuntimeError("팔이 움직이는 중 — 멈춘 뒤에")
        if _CONTROL.running():
            raise RuntimeError("녹화·화면 확인을 먼저 정지 (위치 재기가 카메라를 잠깐 켬)")
        self.state = {"running": True, "msg": "시작", "text": "", "dir": "", "result": None, "photo_ver": 0,
                      "plane_z_mm": self._plane_z, "click_text": ""}
        self._last = None
        self._thread = threading.Thread(target=self._run, args=(spec, mk, st.get("ip", "")), daemon=True)
        self._thread.start()
        return self.status()

    def _say(self, msg: str) -> None:
        self.state["msg"] = msg
        print("[위치] " + msg, flush=True)

    def _run(self, spec, mk, arm_ip: str) -> None:
        import handeye
        import numpy as np

        mark, intr, started = None, None, False
        try:
            _CONTROL.start("record", {"arm_ip": arm_ip or "192.168.1.104"})
            started = True
            t_end = time.monotonic() + 25
            while True:
                rs = record_status().get("status") or {}
                if rs.get("recording") and rs.get("frames", 0) > 15:
                    break
                if not _CONTROL.running() or time.monotonic() > t_end:
                    raise RuntimeError("카메라가 안 켜짐")
                time.sleep(0.3)
            self.state["dir"] = rs.get("session_dir", "")
            with open(os.path.join(self.state["dir"], "session.json"), encoding="utf-8") as f:
                intr = json.load(f).get("intrinsics")
            if not intr:
                raise RuntimeError("카메라 내부값이 session.json 에 없음")
            time.sleep(0.3)
            st = arm_call("GET", "/status", timeout=2.0)
            if st.get("busy"):
                raise RuntimeError("팔이 움직이는 중")
            mark = {"i": 0, "wall_time_ns": time.time_ns(), "joints": st.get("joints")}
            time.sleep(0.5)
        except Exception as e:
            self._say("위치 재기 멈춤: %s" % e)
        finally:
            if started:
                try:
                    _CONTROL.stop()
                except RuntimeError:
                    pass
                t_end = time.monotonic() + 20
                while _CONTROL.running() and time.monotonic() < t_end:
                    time.sleep(0.2)
        try:
            if mark and intr:
                import cv2

                got = marked_frames(self.state["dir"], [mark])
                if not got:
                    raise RuntimeError("사진을 못 뽑음")
                img = got[0][2]
                q = np.asarray(mark["joints"][:6], dtype=np.float64)
                K, dist = handeye.intrinsics_K(intr)
                X, xpath = handeye.latest_handeye(RECORD_DIR)
                m = handeye.measure(img, K, dist, q, X, spec, mk)
                m.update(joints=[float(v) for v in q], X_source=xpath or "도면값(보정 결과 없음)",
                         square_mm=spec.square_mm if spec else None, marker_mm=mk,
                         time=time.strftime("%Y-%m-%d %H:%M:%S"))
                out = os.path.join(self.state["dir"], "measure")
                os.makedirs(out, exist_ok=True)
                cv2.imwrite(os.path.join(out, "photo.png"), img)
                cv2.imwrite(os.path.join(out, "measure.jpg"), handeye.draw_measure(img, K, dist, q, X, m))
                with open(os.path.join(out, "measure.json"), "w", encoding="utf-8") as f:
                    json.dump(m, f, ensure_ascii=False, indent=2)
                if m.get("board"):                   # 보드가 보였으면 그 높이를 클릭 재기 작업면 기본값으로
                    self._plane_z = m["board"]["center_mm"][2]
                self._last = {"img": img, "K": K, "dist": dist, "q": q, "X": X, "out": out}
                self.state["result"] = m
                self.state["photo_ver"] = time.time()
                self.state["plane_z_mm"] = self._plane_z
                self.state["text"] = handeye.measure_text(m) + "\nX: " + (
                    os.path.basename(os.path.dirname(os.path.dirname(xpath))) + " 보정값" if xpath else "도면값")
                self.state["click_text"] = ""
                self._say("위치 재기 끝 → %s · 아래 사진에서 모서리 4곳 클릭 가능" % out)
        except Exception as e:
            self._say("위치 계산 실패: %s" % e)
        self.state["running"] = False

    def photo_jpg(self) -> bytes:
        import cv2

        if not self._last:
            raise RuntimeError("아직 찍은 사진 없음")
        ok, buf = cv2.imencode(".jpg", self._last["img"], [int(cv2.IMWRITE_JPEG_QUALITY), 90])
        return buf.tobytes()

    def clicks(self, points, plane_z_mm) -> dict:
        """마지막 사진에서 클릭한 모서리 4곳 (1 왼위, 2 오른위, 3 왼아래, 4 오른아래) → 작업면 z 와 만나는 로봇 좌표."""
        import cv2
        import handeye

        L = self._last
        if not L or self.running():
            raise RuntimeError("먼저 📍 지금 위치 재기로 사진을 찍어요")
        try:
            pts = [[float(p[0]), float(p[1])] for p in points]
            z = float(plane_z_mm)
        except (TypeError, ValueError, IndexError, KeyError):
            raise ValueError("클릭 4곳과 작업면 높이 z(mm)를 숫자로")
        if len(pts) != 4 or not -1000.0 <= z <= 1000.0:
            raise ValueError("클릭은 4곳, 작업면 높이 z 는 -1000~1000mm")
        c = handeye.measure_clicks(pts, L["K"], L["dist"], L["q"], L["X"], z)
        c["time"] = time.strftime("%Y-%m-%d %H:%M:%S")
        cv2.imwrite(os.path.join(L["out"], "clicks.jpg"), handeye.draw_clicks(L["img"], c))
        with open(os.path.join(L["out"], "clicks.json"), "w", encoding="utf-8") as f:
            json.dump(c, f, ensure_ascii=False, indent=2)
        self._plane_z = z
        self.state["plane_z_mm"] = z
        self.state["click_text"] = handeye.clicks_text(c)
        self.state["clicks"] = c
        return c


_MEASURE = MeasureJob()


# ── 앵커 C 자동 잡기 (anchor/anchor_pick.py 를 따로 실행, 2026-12-03) ───────────────────────────
# 버튼: ① approach(발견→가까이 보기→G1x) ② insert(밀고 그리퍼 열기 = G1x_END·잡기) · all(①+②)
#       시험용: retract(G1x_END→G1x→위) · lift · release
# 카메라를 직접 열기 때문에 녹화·화면 확인·위치 재기와 동시에 못 돈다.
ANCHOR_DIR = os.path.join(ROOT_DIR, "anchor")
ANCHOR_STEPS = {"approach": "① 접근", "insert": "② 밀고 열기", "retract": "빼기", "lift": "들기",
                "all": "①+② 전체", "release": "내려놓기",
                # 저장값(관절) 방식 — anchor/anchor_fixed.py (12-03 17:30). 컨베이어마다 따로
                "teach_g1a": "컨베이어1 저장", "teach_g1b": "컨베이어2 저장",
                "fixed_g1a": "컨베이어1 저장값 잡기", "fixed_g1b": "컨베이어2 저장값 잡기"}
ANCHOR_DATA = os.path.expanduser("~/anchor_auto_data")
ANCHOR_IMGS = (("find", "찾기"), ("look", "보기"), ("snap_1_pre", "집기 직전"), ("snap_2_inserted", "넣은 끝"),
               ("snap_3_opened", "벌림"), ("snap_4_lifted", "들어올림"))


class AnchorJob:
    def __init__(self):
        self._proc = None
        self.state = {"step": "", "lines": [], "run": "", "rc": None, "started": 0.0, "ended": 0.0, "ver": 0}

    def running(self) -> bool:
        return bool(self._proc and self._proc.poll() is None)

    def _summary(self) -> dict:
        run, out = self.state.get("run") or "", {}
        for name in ("approach", "insert", "grip", "check"):
            try:
                with open(os.path.join(run, name + ".json"), encoding="utf-8") as f:
                    out[name] = json.load(f)
            except (OSError, ValueError):
                pass
        s = {}
        a, i, g = out.get("approach"), out.get("insert"), out.get("grip")
        if a:
            s["approach"] = "각도 %.0f° 방위 %.1f° 겨냥점 (%.1f, %.1f, %.1f)" % (a["pitch"], a["az"], *a["K"])
        c = out.get("check")
        if c:
            s["check"] = ("종류 %s · " % (c.get("cls") or "?").replace("anchor_", "") if "cls" in c else "") +                 "자리 차이 (%+.1f, %+.1f)mm → %s" % (*c["d_mm"], "진행" if c.get("ok") else "멈춤")
        if i and i.get("fixed"):
            s["insert"] = "저장값대로 넣음"
        elif i:
            s["insert"] = "%s · 겨냥점 뒤 %.1fmm · 시도 %d번%s" % (i.get("result", "?"), -i.get("end_s", 0),
                                                         len(i.get("tries") or [1]), " · 못 넣음" if i.get("shallow") else "")
        if g:
            s["grip"] = "%s · 힘 %.0fN" % ("잡힘" if g.get("gripped") else "안 잡힘", g.get("open_f6", 0))
            if "held" in g:
                s["lift"] = "들고 있음" if g.get("held") else "놓침"
        return s

    def status(self) -> dict:
        st = dict(self.state, running=self.running(), steps=ANCHOR_STEPS)
        st["lines"] = self.state["lines"][-80:]
        run = self.state.get("run") or ""
        st["imgs"] = [[n, ko] for n, ko in ANCHOR_IMGS if run and os.path.exists(os.path.join(run, n + ".png"))]
        st["summary"] = self._summary() if run else {}
        st["teach"] = {}
        for slot in ("g1a", "g1b"):
            try:
                with open(os.path.join(ANCHOR_DATA, "teach_anchor_%s.json" % slot), encoding="utf-8") as f:
                    t = json.load(f)
                st["teach"][slot] = {"time": t.get("time", ""), "from_run": t.get("from_run", ""),
                                     "check": t.get("ref_kid_px") is not None}
            except (OSError, ValueError):
                st["teach"][slot] = None
        return st

    def start(self, step: str, check: bool = True) -> dict:
        if step not in ANCHOR_STEPS:
            raise ValueError("단계는 " + " / ".join(ANCHOR_STEPS))
        if self.running():
            raise RuntimeError("앵커 작업 중 — 끝난 뒤에")
        if _CONTROL.running():
            raise RuntimeError("녹화·화면 확인을 먼저 정지 (앵커 잡기가 카메라를 씀)")
        if _MEASURE.running() or _SCAN.running() or _CALIB.running():
            raise RuntimeError("다른 작업 중 (스캔·보정·위치 재기)")
        st = arm_call("GET", "/status", timeout=2.0)
        if not st.get("connected"):
            raise RuntimeError("팔이 연결 안 됨")
        if st.get("busy"):
            raise RuntimeError("팔이 움직이는 중 — 멈춘 뒤에")
        if step.startswith("teach_"):          # 마지막으로 잡힌 실행의 관절을 그 컨베이어 칸에 저장 (팔 안 움직임)
            args = [sys.executable, "-u", os.path.join(ANCHOR_DIR, "anchor_fixed.py"), "teach", "--slot", step[6:]]
        elif step.startswith("fixed_"):
            args = [sys.executable, "-u", os.path.join(ANCHOR_DIR, "anchor_fixed.py"), "all", "--slot", step[6:]]
            args += ["--check", "top" if check else "none"]       # top: 위에서 한 장(종류 C·자리) / none: 관절만
            self.state["run"] = ""
        else:
            args = [sys.executable, "-u", os.path.join(ANCHOR_DIR, "anchor_pick.py"), step]
            if step in ("insert", "retract", "lift", "release") and self.state.get("run"):
                args += ["--run", self.state["run"]]
            if step in ("approach", "all"):
                self.state["run"] = ""
        self.state.update(step=step, lines=["▶ " + ANCHOR_STEPS[step] + " 시작 " + time.strftime("%H:%M:%S")],
                          rc=None, started=time.time(), ended=0.0)
        self.state["ver"] += 1
        env = dict(os.environ, PYTHONUNBUFFERED="1")
        self._proc = subprocess.Popen(args, cwd=ANCHOR_DIR, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                      text=True, bufsize=1, env=env)
        threading.Thread(target=self._reader, args=(self._proc,), daemon=True).start()
        return self.status()

    def _reader(self, proc) -> None:
        for line in proc.stdout:
            line = line.rstrip()
            if line.startswith("실행 폴더 "):
                self.state["run"] = line[len("실행 폴더 "):].strip()
            if line.startswith("Traceback") or line.startswith("  File "):
                continue                                    # 화면에는 마지막 오류 한 줄만
            self.state["lines"].append(line)
            del self.state["lines"][:-400]
            self.state["ver"] += 1
        rc = proc.wait()
        self.state["lines"].append(("■ 끝 " if rc == 0 else "■ 중단 (rc %d) " % rc) + time.strftime("%H:%M:%S"))
        self.state.update(rc=rc, ended=time.time())
        self.state["ver"] += 1

    def stop(self) -> dict:
        if self.running():
            kill_tree(self._proc.pid)
            self.state["lines"].append("■ 멈춤 눌림 — 팔 그 자리 고정")
            self.state["ver"] += 1
        try:
            arm_call("POST", "/halt", {}, timeout=2.0)
        except Exception:
            pass
        return self.status()

    def img(self, name: str) -> bytes:
        if name not in dict(ANCHOR_IMGS):
            raise ValueError("사진 이름")
        with open(os.path.join(self.state.get("run") or "", name + ".png"), "rb") as f:
            return f.read()


_ANCHOR = AnchorJob()


def estop_all() -> dict:
    """비상 정지: 스캔·보정 촬영 둘 다 취소 + 팔 그 자리 고정."""
    _CALIB._cancel.set()
    if _ANCHOR.running():
        _ANCHOR.stop()
    r = _SCAN.estop()
    if _CALIB.running():
        _CALIB.state["msg"] = r["msg"]
    r["calib"] = _CALIB.status()
    return r


# ── 팔 조작 (arm_server.py 로 넘김) · 녹화 중 관절값 기록 ───────────────────

class ArmDriverError(RuntimeError):
    """팔 드라이버가 출발 전에 명령을 거절 (arm_server 409, 예: 직선 경로 중 못 가는 자리). 입력 오류(400)와 구분."""


def arm_call(method: str, path: str, body: dict | None = None, timeout: float = 2.0) -> dict:
    """arm_server 에 요청. 서버가 없거나 거부하면 RuntimeError (메시지는 화면에 그대로)."""
    import urllib.error
    import urllib.request

    data = None if body is None else json.dumps(body).encode("utf-8")
    req = urllib.request.Request(ARM_URL + path, data=data, method=method,
                                 headers={"Content-Type": "application/json"} if data is not None else {})
    try:
        with urllib.request.urlopen(req, timeout=timeout) as r:
            return json.loads(r.read().decode("utf-8"))
    except urllib.error.HTTPError as e:
        try:
            msg = json.loads(e.read().decode("utf-8")).get("error") or str(e)
        except Exception:
            msg = str(e)
        raise (ArmDriverError if e.code == 409 else RuntimeError)(msg)
    except (urllib.error.URLError, OSError) as e:
        raise RuntimeError("팔 조작 서버(%s)가 꺼져 있음 — WSL 에서 arm_server.py 를 켜세요 (%s)" % (ARM_URL, e))


def arm_status() -> dict:
    try:
        st = arm_call("GET", "/status", timeout=1.0)
        st["available"] = True
        st["saved_poses"] = saved_poses(st)
        st["pose_groups"] = [[g, name, [list(s) for s in POSE_GROUP_SLOTS[g]]] for g, name in POSE_GROUPS]
        return st
    except RuntimeError as e:
        return {"available": False, "connected": False, "error": str(e)}


def _pose_key(st: dict) -> str:
    return str(st.get("robot") or st.get("ip") or "arm")


def _poses_write(d: dict) -> None:
    tmp = POSES_FILE + ".tmp"
    with open(tmp, "w", encoding="utf-8") as f:
        json.dump(d, f, ensure_ascii=False, indent=1)
    os.replace(tmp, POSES_FILE)


def _poses_migrate(d: dict) -> bool:
    """옛 칸 이름(POSE_RENAMES)을 새 이름으로 옮김. 새 칸에 이미 값이 있으면 옛 칸은 그대로 둔다(덮어쓰지 않음)."""
    changed = False
    for arm_poses in d.values():
        if not isinstance(arm_poses, dict):
            continue
        for old, new in POSE_RENAMES.items():
            if old in arm_poses and new not in arm_poses:
                arm_poses[new] = arm_poses.pop(old)
                changed = True
    return changed


def _poses_load() -> dict:
    """저장 파일 읽기(_POSES_LOCK 안에서 부를 것). 옛 칸 이름이 있으면 옮겨서 다시 쓴다."""
    try:
        with open(POSES_FILE, encoding="utf-8") as f:
            d = json.load(f)
    except (OSError, ValueError):
        return {}
    if not isinstance(d, dict):
        return {}
    if _poses_migrate(d):
        try:
            _poses_write(d)
        except OSError:
            pass   # 못 써도 읽은 값(옮긴 이름)은 그대로 쓴다
    return d


def saved_poses(st: dict) -> dict:
    """이 팔의 저장 자세 {칸: {joints, saved}}."""
    with _POSES_LOCK:
        return _poses_load().get(_pose_key(st), {})


def pose_command(action: str, body: dict) -> dict:
    slot = str(body.get("slot", ""))
    if slot not in POSE_SLOTS:
        raise ValueError("저장 칸은 " + " / ".join(POSE_SLOTS))
    st = arm_call("GET", "/status", timeout=2.0)
    if not st.get("connected"):
        raise RuntimeError("팔이 연결 안 됨")
    key = _pose_key(st)
    if action == "save":
        q = st.get("joints") or []
        if len(q) < 6:
            raise RuntimeError("관절값을 못 읽음")
        if st.get("busy"):
            raise RuntimeError("움직이는 중 — 멈춘 뒤 저장")
        with _POSES_LOCK:
            d = _poses_load()
            d.setdefault(key, {})[slot] = {"joints": [round(float(v), 5) for v in q[:7]],
                                           "saved": time.strftime("%Y-%m-%d %H:%M:%S")}
            _poses_write(d)
        return {"slot": slot, "joints": q[:7]}
    if action == "clear":
        with _POSES_LOCK:
            d = _poses_load()
            d.get(key, {}).pop(slot, None)
            _poses_write(d)
        return {"slot": slot, "cleared": True}
    # goto
    p = saved_poses(st).get(slot)
    if not p:
        raise ValueError("%s 칸이 비어 있음 — 먼저 💾 저장" % slot)
    label = dict(POSE_GROUPS).get(slot.split("/")[0], "") + " " + slot.split("/")[-1]
    r = arm_call("POST", "/move", {"joints": p["joints"][:6], "label": label.strip()}, timeout=15.0)
    return r.get("result", r)


def arm_command(action: str, body: dict) -> dict:
    if action in ("save", "goto", "clear"):
        return pose_command(action, body)
    if action not in ARM_ACTIONS:
        raise ValueError("모르는 팔 명령: %s" % action)
    if action == "connect":
        body = {"ip": ipv4(body.get("ip"))}
    r = arm_call("POST", "/" + action, body, timeout={"disconnect": 90.0, "connect": 40.0}.get(action, 15.0))
    return r.get("result", r)


class JointLogger:
    """녹화 중이고 팔이 연결돼 있으면 0.1초마다 관절값을 <세션 폴더>/joints.csv 에 쌓는다.
    영상 csv 와 같은 PC 시각(wall_time_ns)이라 프레임과 맞춰 볼 수 있다. 이 화면(record_app)이 켜져 있어야 기록됨."""

    HEADER = ["wall_time_ns", "arm_time_ns", "j0", "j1", "j2", "j3", "j4", "j5", "gripper_m", "moving"]

    def __init__(self, period: float = JOINT_LOG_PERIOD_S):
        self.period = period
        self.session_dir = ""
        self.rows = 0
        self._started = False

    def start(self) -> None:
        if not self._started:
            self._started = True
            threading.Thread(target=self._loop, name="joint-log", daemon=True).start()

    def _active_session(self) -> str:
        try:
            with open(os.path.join(RECORD_DIR, "record_status.json"), encoding="utf-8") as f:
                st = json.load(f)
        except (OSError, ValueError):
            return ""
        if st.get("recording") and time.time() - float(st.get("updated") or 0) < 10 and os.path.isdir(st.get("session_dir", "")):
            return st["session_dir"]
        return ""

    def step(self) -> bool:
        """한 번: 기록할 상황이면 1줄 쓰고 True."""
        sess = self._active_session()
        if not sess:
            self.session_dir = ""
            return False
        try:
            st = arm_call("GET", "/status", timeout=0.5)
        except RuntimeError:
            return False
        q = st.get("joints")
        if not st.get("connected") or not q:
            return False
        path = os.path.join(sess, "joints.csv")
        new = not os.path.exists(path)
        if sess != self.session_dir:
            self.session_dir, self.rows = sess, 0
        import csv

        with open(path, "a", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            if new:
                w.writerow(self.HEADER)
            w.writerow([time.time_ns(), st.get("time_ns", "")] + ["%.5f" % v for v in q[:7]] + [int(bool(st.get("busy")))])
        self.rows += 1
        return True

    def _loop(self) -> None:
        while True:
            t0 = time.monotonic()
            try:
                self.step()
            except Exception:
                pass
            time.sleep(max(0.02, self.period - (time.monotonic() - t0)))


_JOINTS = JointLogger()


def live_info() -> dict:
    d = live_tap.live_dir()
    try:
        mtime = os.path.getmtime(os.path.join(d, "color.jpg"))
    except OSError:
        return {"mtime": None, "source": ""}
    try:
        with open(os.path.join(d, "source"), encoding="utf-8") as f:
            source = f.read().strip()
    except OSError:
        source = ""
    return {"mtime": mtime, "source": source}


def calib_proxy(method: str, sub: str, body: bytes | None, ctype: str) -> tuple:
    """/calib/<sub> → 보정 화면 서버. 반환 (코드, content-type, 본문)."""
    req = urllib.request.Request(CALIB_URL + "/" + sub.lstrip("/"), data=body, method=method,
                                 headers={"Content-Type": ctype} if ctype else {})
    try:
        with urllib.request.urlopen(req, timeout=120) as r:      # 팔 이동·사진은 길게 걸릴 수 있음
            return r.status, r.headers.get("Content-Type", "application/octet-stream"), r.read()
    except urllib.error.HTTPError as e:
        return e.code, e.headers.get("Content-Type", "text/plain"), e.read()
    except OSError as e:
        return 502, "text/plain; charset=utf-8", ("보정 화면 서버가 꺼져 있음 — 녹화 화면의 🎯 카메라 보정 버튼으로 켜세요 (%s)" % e).encode("utf-8")


def calib_start() -> dict:
    """보정 화면 서버가 없으면 켠다 (reBot 엣지PC 에서만)."""
    try:
        urllib.request.urlopen(CALIB_URL + "/api/state", timeout=2).read()
        return {"started": False, "url": "/calib/"}
    except OSError:
        pass
    if not os.path.exists(CALIB_SH):
        raise RuntimeError("보정 도구 없음: %s" % CALIB_SH)
    log_dir = os.path.join(ROOT_DIR, "logs")
    os.makedirs(log_dir, exist_ok=True)
    with open(os.path.join(log_dir, "calib_web.log"), "ab") as log:
        subprocess.Popen(["bash", CALIB_SH, "touch-web"], stdout=log, stderr=subprocess.STDOUT,
                         stdin=subprocess.DEVNULL, start_new_session=True)
    for _ in range(40):
        time.sleep(0.25)
        try:
            urllib.request.urlopen(CALIB_URL + "/api/state", timeout=2).read()
            return {"started": True, "url": "/calib/"}
        except OSError:
            continue
    raise RuntimeError("보정 화면 서버가 안 켜짐 — logs/calib_web.log 확인")


def api_status(ip: str = "") -> dict:
    if ip:
        try:
            _PINGER.watch(ipv4(ip))
        except ValueError:
            pass
    st = _CONTROL.status()
    st.update(now=time.time(), record=record_status(), live=live_info(), mock=wrist_record.mock_on(),
              camera=find_camera(), arm={"ip": _PINGER.ip, "ok": _PINGER.ok}, foreign=_foreign_recording(),
              robot=arm_status(), joint_rows=_JOINTS.rows if _JOINTS.session_dir else 0, scan=_SCAN.status(),
              handeye=_CALIB.status(), measure=_MEASURE.status(), anchor=_ANCHOR.status())
    return st


# ── 웹 서버 ──────────────────────────────────────────────────────────────

class Handler(BaseHTTPRequestHandler):
    server_version = "WxaiRecord/1.0"

    def log_message(self, fmt: str, *args) -> None:
        pass

    def _send(self, code: int, ctype: str, body: bytes) -> None:
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def _json(self, code: int, data) -> None:
        self._send(code, "application/json; charset=utf-8", json.dumps(data, ensure_ascii=False).encode("utf-8"))

    def _live_jpg(self) -> None:
        """최신 실시간 사진 1장 (웹 화면이 계속 다시 요청). 보는 사람 있음도 같이 알림."""
        try:
            live_tap.touch_want()
        except OSError:
            pass
        try:
            with open(os.path.join(live_tap.live_dir(), "color.jpg"), "rb") as f:
                data = f.read()
        except OSError:
            self._send(404, "text/plain", b"no frame yet")
            return
        self._send(200, "image/jpeg", data)

    def _stream_live(self) -> None:
        boundary = "wxframe"
        self.send_response(200)
        self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=" + boundary)
        self.send_header("Cache-Control", "no-store")
        self.send_header("Connection", "close")
        self.end_headers()
        jpg = os.path.join(live_tap.live_dir(), "color.jpg")
        t_end = time.monotonic() + LIVE_STREAM_MAX_S
        last_mtime, last_touch, last_sent = None, 0.0, time.monotonic()
        while time.monotonic() < t_end:
            now = time.monotonic()
            if now - last_touch > 1.0:
                try:
                    live_tap.touch_want()
                except OSError:
                    pass
                last_touch = now
            try:
                mtime = os.path.getmtime(jpg)
                if mtime != last_mtime or now - last_sent > 5.0:
                    with open(jpg, "rb") as f:
                        data = f.read()
                    last_mtime, last_sent = mtime, now
                    self.wfile.write(("--%s\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n"
                                      % (boundary, len(data))).encode("ascii"))
                    self.wfile.write(data + b"\r\n")
                    self.wfile.flush()
            except OSError:
                pass
            time.sleep(0.05)

    def do_GET(self) -> None:  # noqa: N802
        path, _, query = self.path.partition("?")
        try:
            if path in ("/", "/index.html"):
                html = index_html()
                ip = os.environ.get("WXAI_ARM_IP")   # 화면 기본 로봇 IP (reBot 엣지PC 는 run_rebot.sh 가 넣음)
                if ip:
                    html = html.replace('id="recIp" value="192.168.1.103"', 'id="recIp" value="%s"' % ipv4(ip))
                self._send(200, "text/html; charset=utf-8", html.encode("utf-8"))
            elif path == "/api/status":
                from urllib.parse import parse_qs

                ip = (parse_qs(query).get("ip") or [""])[0]
                self._json(200, api_status(ip))
            elif path == "/api/live.jpg":
                self._live_jpg()
            elif path == "/api/live.mjpg":
                self._stream_live()
            elif path == "/api/measure/photo.jpg":
                try:
                    self._send(200, "image/jpeg", _MEASURE.photo_jpg())
                except RuntimeError as e:
                    self._send(404, "text/plain; charset=utf-8", str(e).encode("utf-8"))
            elif path == "/api/anchor/img":
                from urllib.parse import parse_qs

                try:
                    self._send(200, "image/png", _ANCHOR.img((parse_qs(query).get("name") or [""])[0]))
                except (ValueError, OSError) as e:
                    self._send(404, "text/plain; charset=utf-8", str(e).encode("utf-8"))
            elif path == "/calib":
                self.send_response(302)
                self.send_header("Location", "/calib/")
                self.end_headers()
            elif path.startswith("/calib/"):
                code, ctype, body = calib_proxy("GET", self.path[len("/calib"):], None, "")
                self._send(code, ctype, body)
            else:
                self._send(404, "text/plain", b"not found")
        except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError):
            pass

    def do_POST(self) -> None:  # noqa: N802
        path = self.path.split("?", 1)[0]
        if path.startswith("/calib/"):
            if "application/json" not in (self.headers.get("Content-Type") or ""):
                self._json(415, {"ok": False, "error": "Content-Type must be application/json"})
                return
            n = min(int(self.headers.get("Content-Length") or 0), 64 * 1024)
            code, ctype, body = calib_proxy("POST", path[len("/calib"):], self.rfile.read(n) if n else b"{}",
                                            "application/json")
            try:
                self._send(code, ctype, body)
            except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError):
                pass
            return
        try:
            # 다른 사이트의 form 이 몰래 보내는 요청 차단 (form 은 application/json 을 못 보냄)
            if "application/json" not in (self.headers.get("Content-Type") or ""):
                self._json(415, {"ok": False, "error": "Content-Type must be application/json"})
                return
            try:
                n = int(self.headers.get("Content-Length") or 0)
                if n > 64 * 1024:
                    raise ValueError("요청이 너무 큼")
                req = json.loads((self.rfile.read(n) if n else b"{}").decode("utf-8") or "{}")
                if not isinstance(req, dict):
                    raise ValueError("JSON 객체가 아님")
                if path == "/api/start":
                    result = _CONTROL.start(str(req.get("kind", "")), req.get("opts") or {})
                elif path == "/api/stop":
                    result = _CONTROL.stop()
                elif path == "/api/calib/start":
                    result = calib_start()
                elif path == "/api/estop":
                    result = estop_all()
                elif path == "/api/scan/start":
                    result = _SCAN.start(str(req.get("slot", "")))
                elif path == "/api/handeye/start":
                    result = _CALIB.start(str(req.get("slot", "")), req.get("square_mm"))
                elif path == "/api/measure/start":
                    result = _MEASURE.start(req.get("square_mm"), req.get("marker_mm"))
                elif path == "/api/measure/clicks":
                    result = _MEASURE.clicks(req.get("points") or [], req.get("plane_z_mm"))
                elif path == "/api/anchor/start":
                    result = _ANCHOR.start(str(req.get("step", "")), bool(req.get("check", True)))
                elif path == "/api/anchor/stop":
                    result = _ANCHOR.stop()
                elif path.startswith("/api/arm/"):
                    result = arm_command(path[len("/api/arm/"):], req)
                else:
                    self._json(404, {"ok": False, "error": "not found"})
                    return
                self._json(200, {"ok": True, "result": result})
            except (ValueError, RuntimeError, OSError) as e:
                self._json(400, {"ok": False, "error": str(e)})
        except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError):
            pass


# 화면(HTML·JS)은 frontend/index.html — 요청마다 읽어서 파일만 고치면 새로고침으로 반영된다.
INDEX_FILE = os.path.join(ROOT_DIR, "frontend", "index.html")


def index_html() -> str:
    with open(INDEX_FILE, encoding="utf-8") as f:
        return f.read()


def main(argv=None) -> int:
    global _CONTROL
    ap = argparse.ArgumentParser(description="WXAI 손목 카메라 녹화 웹 화면")
    ap.add_argument("--port", type=int, default=DEFAULT_PORT)
    ap.add_argument("--host", default="127.0.0.1", help="0.0.0.0 = 같은 망 다른 기기에서도 접속 (로그인 없음)")
    args = ap.parse_args(argv)
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")
    _CONTROL = JobManager()
    _JOINTS.start()
    ThreadingHTTPServer.daemon_threads = True
    server = ThreadingHTTPServer((args.host, args.port), Handler)
    print("WXAI 녹화 화면: http://%s:%d   (끄기: 이 창 닫기 또는 Ctrl+C)" % (args.host, args.port), flush=True)
    print("저장 폴더: %s%s" % (RECORD_DIR, "   [MOCK 가짜 카메라]" if wrist_record.mock_on() else ""), flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
