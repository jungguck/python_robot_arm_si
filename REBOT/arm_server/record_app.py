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
import json
import os
import subprocess
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

APP_DIR = os.path.dirname(os.path.abspath(__file__))
if APP_DIR not in sys.path:
    sys.path.insert(0, APP_DIR)

import live_tap  # noqa: E402
import wrist_record  # noqa: E402

IS_WINDOWS = os.name == "nt"
NO_WINDOW = getattr(subprocess, "CREATE_NO_WINDOW", 0)
DEFAULT_PORT = 8420
RECORD_DIR = wrist_record.default_out()
WEB_DIR = os.path.join(APP_DIR, "data", "web")      # 작업 콘솔 출력
RECORD_SIZES = {"848x480": (848, 480), "1280x720": (1280, 720), "640x360": (640, 360)}
RECORD_FPS = (5, 10, 15, 30)
KINDS = {"record": "녹화", "preview": "화면 확인"}
LIVE_STREAM_MAX_S = 30 * 60
# 팔 조작 서버 (arm_server.py — Windows 에선 WSL 안에서 돎). 없으면 팔 칸만 꺼지고 녹화는 그대로 됨.
ARM_URL = os.environ.get("WXAI_ARM_URL", "http://127.0.0.1:8421")
ARM_ACTIONS = ("connect", "disconnect", "jog", "grip", "pose", "halt", "jrec")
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


# ── 팔 조작 (arm_server.py 로 넘김) · 녹화 중 관절값 기록 ───────────────────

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
        raise RuntimeError(msg)
    except (urllib.error.URLError, OSError) as e:
        raise RuntimeError("팔 조작 서버(%s)가 꺼져 있음 — WSL 에서 arm_server.py 를 켜세요 (%s)" % (ARM_URL, e))


def arm_status() -> dict:
    try:
        st = arm_call("GET", "/status", timeout=1.0)
        st["available"] = True
        return st
    except RuntimeError as e:
        return {"available": False, "connected": False, "error": str(e)}


def arm_command(action: str, body: dict) -> dict:
    if action not in ARM_ACTIONS:
        raise ValueError("모르는 팔 명령: %s" % action)
    if action == "connect":
        body = {"ip": ipv4(body.get("ip"))}
    r = arm_call("POST", "/" + action, body, timeout=90.0 if action == "disconnect" else 15.0)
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


def api_status(ip: str = "") -> dict:
    if ip:
        try:
            _PINGER.watch(ipv4(ip))
        except ValueError:
            pass
    st = _CONTROL.status()
    st.update(now=time.time(), record=record_status(), live=live_info(), mock=wrist_record.mock_on(),
              camera=find_camera(), arm={"ip": _PINGER.ip, "ok": _PINGER.ok}, foreign=_foreign_recording(),
              robot=arm_status(), joint_rows=_JOINTS.rows if _JOINTS.session_dir else 0)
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
                html = INDEX_HTML
                ip = os.environ.get("WXAI_ARM_IP")   # 화면 기본 로봇 IP (reBot 엣지PC 는 run_rebot.sh 가 넣음)
                if ip:
                    html = html.replace('id="recIp" value="192.168.1.103"', 'id="recIp" value="%s"' % ipv4(ip))
                self._send(200, "text/html; charset=utf-8", html.encode("utf-8"))
            elif path == "/api/status":
                from urllib.parse import parse_qs

                ip = (parse_qs(query).get("ip") or [""])[0]
                self._json(200, api_status(ip))
            elif path == "/api/live.mjpg":
                self._stream_live()
            else:
                self._send(404, "text/plain", b"not found")
        except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError):
            pass

    def do_POST(self) -> None:  # noqa: N802
        path = self.path.split("?", 1)[0]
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


INDEX_HTML = r"""<!doctype html>
<html lang="ko"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>WXAI 녹화</title>
<style>
:root{--bg:#0c141c;--term:#16212b;--panel2:#16242e;--titlebar:#26333c;--border:#2f7e8a;--border-dim:#27424b;
  --title:#3ec3d2;--text:#c5d2da;--dim:#6c7e89;--faint:#4b5d68;--white:#eef5f8;--green:#73c24a;--amber:#e0922f;
  --red:#d8485e;--mono:'JetBrains Mono','Nanum Gothic Coding','Malgun Gothic',monospace}
*{box-sizing:border-box;margin:0;padding:0}
html,body{height:100%}
body{background:radial-gradient(1200px 700px at 50% -10%,#16252f 0%,var(--bg) 60%);color:var(--text);font-family:var(--mono);
  font-size:13.5px;line-height:1.4;height:100vh;overflow:hidden;display:flex;flex-direction:column;align-items:center;padding:10px}
.term{width:min(1500px,100%);height:100%;background:var(--term);border:1px solid var(--border);border-radius:10px;
  overflow:hidden;display:flex;flex-direction:column}
.titlebar{flex:none;background:var(--titlebar);display:flex;align-items:center;gap:10px;padding:8px 14px;font-size:13px;
  border-bottom:1px solid #0c151b}
.titlebar b{color:var(--title)}
.titlebar .mock{display:none;margin-left:auto;color:var(--amber);font-weight:800}
.titlebar .mock.on{display:inline}
.body{flex:1;min-height:0;display:grid;grid-template-columns:1.9fr 1fr;gap:10px;padding:10px}
.dockcol{border:1px solid var(--border);border-radius:9px;background:var(--panel2);padding:10px;display:flex;
  flex-direction:column;gap:8px;min-width:0;min-height:0}
.dock-h{flex:none;display:flex;align-items:center;gap:8px;font-weight:800;color:var(--white);font-size:13.5px;white-space:nowrap}
.dock-h .dstat{margin-left:auto;font-size:10.5px;font-weight:700;color:var(--dim)}
.reccam{position:relative;flex:1;min-height:0;background:#0b141b;border:1px solid var(--border-dim);border-radius:6px;overflow:hidden}
.reccam img{position:absolute;inset:0;width:100%;height:100%;object-fit:contain;display:none}
.cellempty{position:absolute;inset:0;display:flex;align-items:center;justify-content:center;color:var(--faint);
  font-size:13px;line-height:1.7;text-align:center;padding:12px}
.recbadge{position:absolute;left:10px;top:10px;z-index:2;font-weight:800;font-size:12.5px;padding:4px 11px;border-radius:14px;
  background:rgba(12,20,28,.82);border:1px solid var(--border-dim);color:var(--dim)}
.recbadge.on{color:#fff;background:rgba(216,72,94,.9);border-color:var(--red)}
.recbadge.on::before{content:"";display:inline-block;width:8px;height:8px;border-radius:50%;background:#fff;margin-right:7px;
  vertical-align:1px;animation:recblink 1s steps(2) infinite}
@keyframes recblink{50%{opacity:0}}
.recside{overflow-y:auto}
.recstep{flex:none;border:1px solid var(--border-dim);border-radius:7px;background:#13222b;padding:9px 11px;display:flex;flex-direction:column;gap:7px}
.recstep h4{margin:0;font-size:12.5px;color:var(--title);font-weight:800;display:flex;gap:7px;align-items:center}
.recstep h4 .no{display:inline-flex;align-items:center;justify-content:center;width:19px;height:19px;border-radius:50%;
  background:#1c3a40;color:var(--title);font-size:11px;flex:none}
.hint{font-size:11px;color:var(--dim);line-height:1.5}
.sysrow{display:flex;gap:6px;flex-wrap:wrap}
.chip{font-size:10.5px;font-weight:700;padding:2px 8px;border-radius:10px;background:#1a2934;color:var(--dim);
  border:1px solid var(--border-dim);white-space:nowrap}
.chip.ok{color:var(--green);border-color:#2c5a2e}
.chip.bad{color:var(--red);border-color:#5a2c35}
.recform{display:grid;grid-template-columns:auto 1fr;gap:6px 9px;align-items:center;font-size:11.5px}
.recform label{color:var(--dim);white-space:nowrap}
.recform input,.recform select{font-family:var(--mono);font-size:12px;background:#0e1820;color:var(--white);
  border:1px solid var(--border-dim);border-radius:5px;padding:4px 7px;min-width:0}
.recform input:disabled,.recform select:disabled{opacity:.55}
.recform small{grid-column:2;color:var(--faint);font-size:10.5px;margin-top:-3px}
.gbtn{font-family:var(--mono);font-weight:700;font-size:12px;cursor:pointer;border:1px solid var(--border-dim);
  background:#1c2c36;color:var(--text);padding:5px 12px;border-radius:6px;white-space:nowrap}
.gbtn:hover{filter:brightness(1.14)}
.gbtn:disabled{opacity:.4;cursor:not-allowed;filter:none}
.gbtn.stop{color:var(--amber);border-color:#5a4a2c}
.gbtn.rec{color:#fff;background:#7a2533;border-color:var(--red)}
.recbtns{display:grid;grid-template-columns:1fr 1fr;gap:7px}
.recbtns .gbtn{padding:10px 8px;font-size:13.5px}
.recbtns .wide{grid-column:1 / -1;padding:6px 8px;font-size:11.5px}
.cmsg{font-size:11px;color:var(--dim);min-height:14px;white-space:nowrap;overflow:hidden;text-overflow:ellipsis}
.cmsg.err{color:var(--red)}
.recnow{display:grid;grid-template-columns:auto 1fr;gap:3px 10px;font-size:11.5px}
.recnow span{color:var(--dim)}
.recnow b{color:var(--white);font-variant-numeric:tabular-nums}
.recsess{display:flex;flex-direction:column;gap:3px;font-size:11px}
.recsess div{display:grid;grid-template-columns:1fr auto auto;gap:8px;padding:3px 6px;border-radius:4px;background:#0e1820}
.recsess .r{color:var(--faint)}
.recsess .bad{color:var(--amber)}
.armrow{display:flex;gap:6px;flex-wrap:wrap;align-items:center}
.armrow select{font-family:var(--mono);font-size:12px;background:#0e1820;color:var(--white);border:1px solid var(--border-dim);
  border-radius:5px;padding:3px 6px}
.gbtn.sm{padding:3px 9px;font-size:11.5px}
.gbtn.halt{color:#fff;background:#6b4a14;border-color:var(--amber)}
.jtab{display:grid;grid-template-columns:auto 1fr auto auto;gap:4px 8px;align-items:center;font-size:11.5px}
.jtab span{color:var(--dim)}
.jtab b{color:var(--white);font-variant-numeric:tabular-nums;text-align:right}
.jtab .gbtn{padding:2px 12px;font-size:13px}
#armBox.off .jtab,#armBox.off .armrow:nth-child(3){opacity:.45}
details summary{cursor:pointer;color:var(--title);font-size:11.5px;font-weight:700}
details ul{margin:6px 0 0;padding-left:17px;font-size:11px;color:var(--dim);line-height:1.6}
details pre{margin-top:6px;max-height:160px;overflow:auto;font-size:10.5px;color:var(--dim);white-space:pre-wrap;
  background:#0e1820;border-radius:5px;padding:6px}
code{color:var(--text)}
@media(max-width:900px){body{padding:0;overflow:auto;height:auto}.term{border-radius:0;height:auto;min-height:100vh}
  .body{grid-template-columns:1fr}.reccam{min-height:42vh}}
</style></head><body>
<div class="term">
  <div class="titlebar">🎥 <b>WXAI 손목 카메라 녹화</b><span class="hint">팔로워 1대 · 카메라 1대</span>
    <span class="mock" id="mockTag">MOCK — 가짜 카메라 (실제 영상 아님)</span></div>
  <div class="body">
    <div class="dockcol">
      <div class="dock-h">🎥 손목 카메라 <span class="dstat" id="recCamStat"></span></div>
      <div class="reccam">
        <span class="recbadge" id="recBadge">녹화 안 함</span>
        <img id="recImg" alt="손목 카메라">
        <div class="cellempty" id="recEmpty">화면 없음</div>
      </div>
    </div>
    <div class="dockcol recside">
      <div class="recstep">
        <h4><span class="no">1</span>준비 확인</h4>
        <div class="sysrow"><span class="chip" id="chipCam">카메라 –</span><span class="chip" id="chipArm">로봇 –</span>
          <span class="chip" id="chipJob">–</span></div>
        <div class="hint" id="recReady">카메라(D405)가 USB 에 꽂혀 있어야 녹화할 수 있어요.</div>
      </div>
      <div class="recstep">
        <h4><span class="no">2</span>녹화 설정</h4>
        <div class="recform">
          <label for="recIp">로봇 IP</label><input type="text" id="recIp" value="192.168.1.103" maxlength="15">
          <small>어느 로봇 영상인지 파일에 적어두는 용도예요. 로봇에 연결하지 않고, 움직이지도 않아요.</small>
          <label for="recSize">화질</label>
          <select id="recSize"><option value="848x480" selected>848×480 (추천)</option>
            <option value="1280x720">1280×720 (선명, 용량 약 2배)</option><option value="640x360">640×360 (가벼움)</option></select>
          <label for="recFps">초당 장수</label>
          <select id="recFps"><option value="15" selected>15장 (추천)</option><option value="30">30장 (부드럽게, 용량 2배)</option>
            <option value="10">10장</option><option value="5">5장 (오래 녹화)</option></select>
          <label for="recSeg">파일 나누기</label>
          <select id="recSeg"><option value="5" selected>5분마다 (추천)</option><option value="1">1분마다</option>
            <option value="10">10분마다</option><option value="30">30분마다</option></select>
          <small>긴 녹화를 여러 파일로 나눠요. 중간에 꺼져도 앞 파일은 안전해요.</small>
        </div>
      </div>
      <div class="recstep" id="armBox">
        <h4>🦾 팔 조작 <span class="chip" id="chipArmSrv">팔 서버 –</span></h4>
        <div class="armrow">
          <button class="gbtn" id="btnArmConn" onclick="armConnect()">연결 (위 로봇 IP)</button>
          <button class="gbtn" id="btnArmDisc" onclick="armDisconnect()" title="홈 → 슬립으로 접고 끊어요">연결 끊기 (접기)</button>
          <button class="gbtn halt" id="btnHalt" onclick="arm('halt', {})">■ 멈춤</button>
        </div>
        <div class="armrow">
          <label class="hint">한 번에</label>
          <select id="armStep"><option value="1">1°</option><option value="5" selected>5°</option><option value="10">10°</option><option value="30">30°</option></select>
          <button class="gbtn sm" onclick="arm('pose', {name: 'home'})">홈</button>
          <button class="gbtn sm" onclick="arm('pose', {name: 'sleep'})">슬립</button>
          <button class="gbtn sm" onclick="arm('grip', {open: true})">그리퍼 열기</button>
          <button class="gbtn sm" onclick="arm('grip', {open: false})">그리퍼 닫기</button>
        </div>
        <div class="armrow" id="jrecRow" style="display:none">
          <label class="hint">관절 녹화</label>
          <select id="jrecHz"><option value="100" selected>100Hz</option><option value="200">200Hz</option>
            <option value="50">50Hz</option><option value="10">10Hz</option></select>
          <button class="gbtn sm" id="btnJrec" onclick="jrecToggle()">⏺ 관절 녹화 시작</button>
          <span class="hint" id="jrecInfo"></span>
        </div>
        <div class="jtab" id="armJoints"></div>
        <div class="cmsg" id="armMsg"></div>
        <div class="hint">⚠ 팔 앞에 사람이 있을 때만. 처음엔 1~5°로. 천천히 움직이고(최소 1초), 움직이는 중엔 다른 명령을 안 받아요. ■ 멈춤은 그 자리 고정일 뿐 비상정지가 아니에요.
          녹화 중 팔이 연결돼 있으면 관절값이 녹화 폴더 <code>joints.csv</code> 에 같이 저장돼요.</div>
      </div>
      <div class="recstep">
        <h4><span class="no">3</span>시작 / 정지</h4>
        <div class="recbtns">
          <button class="gbtn rec" id="btnStart" onclick="recStart()">● 녹화 시작</button>
          <button class="gbtn stop" id="btnStop" onclick="recStop()" disabled>■ 녹화 정지</button>
          <button class="gbtn wide" id="btnView" onclick="recPreview()">📷 화면 확인 (녹화 안 함 · 카메라 각도 맞출 때)</button>
        </div>
        <div class="cmsg" id="recMsg"></div>
      </div>
      <div class="recstep">
        <h4><span class="no">4</span>지금 상태</h4>
        <div class="recnow">
          <span>녹화 시간</span><b id="recDur">–</b>
          <span>지금 파일</span><b id="recSegName">–</b>
          <span>저장한 장수</span><b id="recFrames">–</b>
          <span>이번 녹화 용량</span><b id="recBytes">–</b>
          <span>남은 디스크</span><b id="recFree">–</b>
        </div>
        <div class="hint">남은 디스크가 5GB 아래로 떨어지면 지금 파일을 저장하고 자동으로 멈춰요.</div>
      </div>
      <div class="recstep">
        <h4>📁 최근 녹화</h4>
        <div class="recsess" id="recSess"><div><span class="r">아직 없음</span></div></div>
      </div>
      <details>
        <summary>❓ 도움말</summary>
        <ul>
          <li>카메라는 한 번에 한 프로그램만 쓸 수 있어요. 녹화 중에는 다른 프로그램이 카메라를 못 열어요.</li>
          <li><b>녹화 정지</b>를 누르면 지금 파일을 마무리 저장해요 (몇 초). 안 멈추면 한 번 더 누르면 강제로 끝내요 (마지막 파일은 깨질 수 있어요).</li>
          <li>저장 위치: <code id="recDir">–</code><code>\&lt;시작 시각&gt;\</code> — 영상(mp4) + 장마다 시각(csv) + 정보(session.json).</li>
          <li>영상에 글자를 덧씌우지 않아 학습용 원본 그대로 저장돼요. 로봇 관절값은 저장하지 않아요.</li>
          <li>mp4 가 Windows 기본 플레이어에서 안 열리면 VLC 로 여세요.</li>
        </ul>
      </details>
      <details>
        <summary>⌨ 콘솔 (마지막 작업 출력)</summary>
        <pre id="console">–</pre>
      </details>
    </div>
  </div>
</div>
<script>
let st = null;
const KIND_KO = {record: "녹화", preview: "화면 확인"};
function esc(t) { return String(t).replace(/[&<>"]/g, c => ({"&":"&amp;","<":"&lt;",">":"&gt;",'"':"&quot;"}[c])); }
function fmtDur(sec) {
  sec = Math.max(0, Math.round(sec));
  const m = Math.floor(sec / 60), s = sec % 60;
  return m >= 60 ? Math.floor(m/60) + "시간 " + (m%60) + "분" : (m ? m + "분 " : "") + s + "초";
}
function fmtBytes(b) { if (b == null) return "–"; return b >= 1e9 ? (b / 1e9).toFixed(2) + " GB" : (b / 1e6).toFixed(0) + " MB"; }
function setMsg(t, err) { const el = document.getElementById("recMsg"); el.textContent = t || ""; el.classList.toggle("err", !!err); el.title = t || ""; }
async function api(path, body) {
  const r = await fetch(path, {method: "POST", headers: {"Content-Type": "application/json"}, body: JSON.stringify(body || {})});
  const j = await r.json().catch(() => ({ok: false, error: "응답 오류 " + r.status}));
  if (!j.ok) throw new Error(j.error || ("오류 " + r.status));
  return j.result;
}
function ipVal() { return document.getElementById("recIp").value.trim(); }
async function poll() {
  try {
    const r = await fetch("/api/status?ip=" + encodeURIComponent(ipVal()));
    if (r.ok) { st = await r.json(); render(st); }
  } catch (e) { setMsg("화면 서버와 연결 끊김 — record_app 창이 켜져 있는지 확인", true); }
}
async function recStart() {
  const opts = {arm_ip: ipVal(), size: document.getElementById("recSize").value,
                fps: parseInt(document.getElementById("recFps").value, 10),
                segment_min: parseInt(document.getElementById("recSeg").value, 10)};
  if (!/^[0-9]{1,3}([.][0-9]{1,3}){3}$/.test(opts.arm_ip)) { setMsg("로봇 IP 를 192.168.1.103 같은 형식으로 넣어주세요", true); return; }
  try { const r = await api("/api/start", {kind: "record", opts}); setMsg("녹화 시작 (pid " + r.pid + ") — 카메라 여는 데 몇 초 걸려요"); }
  catch (e) { setMsg(e.message, true); }
  poll();
}
async function recStop() {
  try { const r = await api("/api/stop", {}); setMsg(r.force ? "강제 종료 보냄" : "정지 보냄 — 지금 파일을 마무리 저장하는 중"); }
  catch (e) { setMsg(e.message, true); }
  poll();
}
async function recPreview() {
  const job = st && st.job;
  try {
    if (job && job.kind === "preview") { await api("/api/stop", {}); setMsg("화면 확인 끔 (카메라 놓음)"); }
    else { await api("/api/start", {kind: "preview", opts: {}}); setMsg("화면 확인 켬 — 저장은 안 돼요"); }
  } catch (e) { setMsg(e.message, true); }
  poll();
}
function render(c) {
  const job = c.job, rec = c.record || {}, rs = rec.status || null, foreign = c.foreign;
  const recording = !!(job && job.kind === "record") || !!foreign;
  const previewing = !!(job && job.kind === "preview");
  document.getElementById("mockTag").classList.toggle("on", !!c.mock);
  document.getElementById("recDir").textContent = rec.dir || "–";
  // 1 준비 확인
  const cams = c.camera || [];
  const cc = document.getElementById("chipCam");
  cc.textContent = cams.length ? (c.mock ? "가짜 카메라 ✓" : "카메라 ✓") : "카메라 없음 ✗";
  cc.className = "chip " + (cams.length ? "ok" : "bad"); cc.title = cams.map(d => d.name).join("\n");
  const ac = document.getElementById("chipArm");
  const ip = recording && rs && rs.arm_ip ? rs.arm_ip : ipVal();
  let armOk = null;
  if (recording && rs && rs.arm_ip) armOk = rs.arm_ping;
  else if (c.arm && c.arm.ip === ip) armOk = c.arm.ok;
  ac.textContent = "로봇 ." + ip.split(".").pop() + (armOk === true ? " ✓" : (armOk === false ? " 응답 없음" : " …"));
  ac.className = "chip" + (armOk === true ? " ok" : (armOk === false ? " bad" : ""));
  ac.title = armOk === false ? "로봇 전원·랜선·IP 를 확인하세요 (영상 녹화는 그래도 돼요)" : ip;
  const jc = document.getElementById("chipJob");
  jc.textContent = recording ? "녹화 중" : (previewing ? "화면 확인 중" : "대기 ✓");
  jc.className = "chip ok";
  document.getElementById("recReady").textContent = foreign
    ? "이 화면을 켜기 전에 시작한 녹화가 돌고 있어요 (pid " + foreign.pid + "). ③ 녹화 정지로 끌 수 있어요."
    : (!cams.length ? "카메라(D405)가 안 보여요. USB 를 꽂거나 다시 꽂아보세요."
       : (recording ? "녹화 중이에요. 끝내려면 ③ 녹화 정지." : "준비 완료. ② 설정을 확인하고 ③ 녹화 시작을 누르세요."));
  // 2 설정 (녹화 중엔 잠금)
  for (const id of ["recIp", "recSize", "recFps", "recSeg"]) document.getElementById(id).disabled = recording;
  // 3 버튼
  document.getElementById("btnStart").disabled = recording || !cams.length;
  const bs = document.getElementById("btnStop");
  bs.disabled = !recording;
  bs.textContent = recording && c.stop_sent ? "■ 강제 종료" : "■ 녹화 정지";
  const bv = document.getElementById("btnView");
  bv.disabled = recording || (!cams.length && !previewing);
  bv.textContent = previewing ? "📷 화면 확인 끄기" : "📷 화면 확인 (녹화 안 함 · 카메라 각도 맞출 때)";
  // 카메라 칸
  const started = job ? job.started : (rs ? rs.started : c.now);
  const badge = document.getElementById("recBadge");
  badge.classList.toggle("on", recording);
  badge.textContent = recording ? "REC " + fmtDur(c.now - started) : (previewing ? "화면 확인 중 (녹화 안 함)" : "녹화 안 함");
  const lv = c.live || {};
  const fresh = (recording || previewing) && lv.mtime && (c.now - lv.mtime) < 3;
  const img = document.getElementById("recImg");
  if ((recording || previewing) && !img.getAttribute("src")) img.src = "/api/live.mjpg?r=" + Date.now();
  if (!(recording || previewing) && img.getAttribute("src")) img.removeAttribute("src");
  img.style.display = fresh ? "block" : "none";
  const emp = document.getElementById("recEmpty");
  emp.style.display = fresh ? "none" : "";
  emp.innerHTML = (recording || previewing)
    ? "카메라 여는 중…<br>몇 초 지나도 안 나오면 오른쪽 아래 ⌨ 콘솔을 보세요"
    : "화면 없음<br>오른쪽 <b>📷 화면 확인</b>(녹화 안 함) 또는 <b>● 녹화 시작</b>을 누르면 여기 나와요";
  document.getElementById("recCamStat").textContent = rs && recording ? rs.width + "×" + rs.height + " · " + rs.fps + "장/초 · 로봇 " + (rs.arm_ip || "-") : "";
  // 4 지금 상태
  const live = recording && rs && rs.recording;
  document.getElementById("recDur").textContent = recording ? fmtDur(c.now - started) : "–";
  document.getElementById("recSegName").textContent = live && rs.segment ? rs.segment + " (" + rs.segments + "번째)" : "–";
  document.getElementById("recFrames").textContent = live ? rs.frames.toLocaleString() + "장" : "–";
  document.getElementById("recBytes").textContent = live ? fmtBytes(rs.bytes) : "–";
  document.getElementById("recFree").textContent = rs && rs.free_gb != null ? rs.free_gb + " GB" : "–";
  // 최근 녹화
  const ss = rec.sessions || [];
  document.getElementById("recSess").innerHTML = ss.length ? ss.map(x => {
    const n = x.name, when = n.slice(4, 6) + "/" + n.slice(6, 8) + " " + n.slice(9, 11) + ":" + n.slice(11, 13);
    const ok = !x.end_reason || x.end_reason === "정지";
    const dur = x.frames && x.fps ? fmtDur(x.frames / x.fps) : "";
    const reason = x.ended ? (ok ? "정상" : x.end_reason) : "녹화 중";
    return '<div title="' + esc(n + " · 로봇 " + (x.arm_ip || "-") + " · " + (x.end_reason || "")) + '"><span>' + when +
      (x.mock ? " · MOCK" : "") + " · " + x.segments + "개 파일" + (dur ? " · " + dur : "") + '</span><span class="r">' +
      fmtBytes(x.bytes) + '</span><span class="' + (ok ? "r" : "bad") + '">' + esc(reason) + "</span></div>";
  }).join("") : '<div><span class="r">아직 없음</span></div>';
  document.getElementById("console").textContent = (c.console || []).join("\n") || "–";
  renderArm(c.robot || {}, recording, c.joint_rows || 0);
}
/* ── 🦾 팔 조작 ── */
const JNAMES = ["베이스", "어깨", "팔꿈치", "손목피치", "손목롤", "손목회전"];
let armBusy = false, armErrUntil = 0;
function armSetMsg(t, err) {
  if (!err && Date.now() < armErrUntil) return;   // 오류는 5초 동안 보이게
  if (err) armErrUntil = Date.now() + 5000;
  const el = document.getElementById("armMsg"); el.textContent = t || ""; el.classList.toggle("err", !!err); el.title = t || "";
}
async function arm(action, body) {
  if (armBusy) return;
  armBusy = true;
  try { await api("/api/arm/" + action, body); }
  catch (e) { armSetMsg(e.message, true); }
  finally { armBusy = false; }
  poll();
}
function armConnect() {
  const ip = ipVal();
  if (!confirm(ip + " 팔에 연결할까요? (연결만 해서는 움직이지 않아요)")) return;
  armSetMsg("연결 중…"); arm("connect", {ip});
}
function armDisconnect() {
  if (!confirm("팔을 홈 → 슬립으로 접고 연결을 끊을까요? (팔이 움직여요)")) return;
  armSetMsg("접는 중… (몇 초)"); arm("disconnect", {});
}
let jrecOn = false;
function jrecToggle() {
  arm("jrec", jrecOn ? {on: false} : {on: true, hz: parseInt(document.getElementById("jrecHz").value, 10)});
}
function jog(i, sign) { arm("jog", {joint: i, deg: sign * parseInt(document.getElementById("armStep").value, 10)}); }
(function buildJoints() {
  const t = document.getElementById("armJoints");
  let h = "";
  JNAMES.forEach((n, i) => {
    h += '<span>' + i + " " + n + '</span><b id="jv' + i + '">–</b>' +
         '<button class="gbtn jb" onclick="jog(' + i + ',-1)">−</button><button class="gbtn jb" onclick="jog(' + i + ',1)">+</button>';
  });
  // reBot: 그리퍼 모터(J7)도 각도 조그 (열기/닫기 값이 틀어졌을 때 확인·영점용). WXAI 는 숨김.
  h += '<span>그리퍼</span><b id="jv6">–</b>' +
       '<button class="gbtn jb gj" onclick="jog(6,-1)">−</button><button class="gbtn jb gj" onclick="jog(6,1)">+</button>';
  t.innerHTML = h;
})();
function renderArm(r, recording, rows) {
  const box = document.getElementById("armBox");
  const chip = document.getElementById("chipArmSrv");
  const on = !!r.connected, srv = !!r.available;
  chip.textContent = !srv ? "팔 서버 꺼짐" : (on ? "연결됨 ." + String(r.ip).split(".").pop() + (r.busy ? " · 움직이는 중" : "") : "연결 안 됨");
  chip.className = "chip " + (on ? "ok" : (srv ? "" : "bad"));
  chip.title = srv ? "" : (r.error || "");
  box.classList.toggle("off", !on);
  document.getElementById("btnArmConn").disabled = !srv || on;
  document.getElementById("btnArmDisc").disabled = !on || r.busy;
  document.getElementById("btnHalt").disabled = !on;
  box.querySelectorAll(".armrow:nth-child(3) .gbtn, .jb").forEach(b => b.disabled = !on || !!r.busy);
  const q = r.joints || [];
  for (let i = 0; i < 6; i++) document.getElementById("jv" + i).textContent = q.length ? (q[i] * 180 / Math.PI).toFixed(1) + "°" : "–";
  const rebot = String(r.robot || "").indexOf("reBot") >= 0;
  box.querySelectorAll(".gj").forEach(b => b.style.visibility = rebot ? "" : "hidden");
  document.getElementById("jv6").textContent = q.length > 6 ? (rebot ? (q[6] * 180 / Math.PI).toFixed(1) + "°" : (q[6] * 1000).toFixed(1) + "mm") : "–";
  const jr = r.jrec, row = document.getElementById("jrecRow");
  row.style.display = jr ? "" : "none";
  if (jr) {
    jrecOn = !!jr.on;
    const b = document.getElementById("btnJrec");
    b.textContent = jrecOn ? "■ 관절 녹화 정지" : "⏺ 관절 녹화 시작";
    b.disabled = !on && !jrecOn;
    document.getElementById("jrecHz").disabled = jrecOn;
    document.getElementById("jrecInfo").textContent = jr.path
      ? (jrecOn ? "녹화 중 " : "마지막: ") + jr.secs + "초 · " + jr.rows + "줄" + (jr.dropped ? " · 빠짐 " + jr.dropped : "") + " → " + jr.path
      : "J1~J7 위치·속도·토크·명령값 → 녹화 폴더/joints/<시각>/joints.csv";
    document.getElementById("jrecInfo").title = jr.path || "";
  }
  if (!armBusy) {
    if (!srv) armSetMsg("팔 서버가 꺼져 있어요 (WSL 의 arm_server.py). 녹화는 그대로 돼요.", false);
    else armSetMsg((r.msg || "") + (recording && on ? " · 관절 기록 " + rows + "줄" : ""), false);
  }
}
poll();
setInterval(poll, 1000);
</script>
</body></html>
"""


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
