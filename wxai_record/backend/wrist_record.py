#!/usr/bin/env python3
"""WXAI 손목 카메라(D405) 계속 녹화 — 학습용 영상. 팔로워 1대 + 카메라 1대.

일정 길이(기본 5분)마다 mp4 를 나눠 저장하고, 프레임마다 시각을 csv 로 같이 남긴다
(나중에 PLC 신호·로봇 로그와 같은 시간축으로 붙이려고). 화면에 글자를 덧씌우지 않는다 (학습 이미지 그대로).

저장 (<저장폴더>/<세션 시작 시각>/):
  session.json            호스트명, 로봇(팔로워) IP, 카메라 serial, 해상도·fps·코덱, 시작/끝 시각,
                          컬러 내부값 intrinsics (fx·fy·ppx·ppy·왜곡, 실제 카메라만)
  seg_000_093012.mp4      구간 영상 (시작 시각 HHMMSS)
  seg_000_093012.csv      frame, wall_time_ns, cam_time_ms  (cam_time_ms = RealSense 프레임 시각)

실행
  python wrist_record.py --arm_ip 192.168.1.103 --out <저장폴더>      녹화 (정지 Ctrl+C)
  python wrist_record.py --preview                                    화면 확인만 (저장 안 함)
  보통은 record_app.py(웹 화면)가 이 프로그램을 띄우고 멈춘다.

- 팔 IP 는 기록용(어느 로봇 영상인지)이다. 팔에 연결하지 않고, 팔을 움직이지 않고, 관절값도 남기지 않는다.
- 디스크 남은 공간이 --min-free-gb 아래로 떨어지면 지금 구간을 닫고 멈춘다.
- 정지: Ctrl+C, SIGTERM(리눅스), Ctrl+Break(Windows), 또는 --stop-file 파일이 생기면 (웹 정지).
- 카메라 없이 화면·저장 흐름만 볼 때: 환경변수 WXAI_RECORD_MOCK=1 (줄무늬 가짜 영상).

2026-11-17 bin_picking-main/tools/wrist_record.py 에서 옮겨 와 Windows·화면 확인·가짜 카메라를 붙임.
"""
from __future__ import annotations

import argparse
import csv
import json
import os
import shutil
import signal
import socket
import subprocess
import sys
import time

APP_DIR = os.path.dirname(os.path.abspath(__file__))
IS_WINDOWS = os.name == "nt"
NO_WINDOW = getattr(subprocess, "CREATE_NO_WINDOW", 0)
PREVIEW_IDLE_EXIT_S = 60.0   # 화면 확인: 보는 사람이 이만큼 없으면 카메라 놓고 끝


def default_out() -> str:
    """저장 폴더 기본값. WXAI_RECORD_DIR > 바탕화면\\jetson_episodes\\record (있으면) > 이 폴더\\data\\record."""
    env = os.environ.get("WXAI_RECORD_DIR", "")
    if env:
        return env
    episodes = os.path.join(os.path.expanduser("~"), "Desktop", "jetson_episodes")
    if os.path.isdir(episodes):
        return os.path.join(episodes, "record")
    return os.path.join(os.path.dirname(APP_DIR), "data", "record")   # wxai_record/data/record


def mock_on() -> bool:
    return os.environ.get("WXAI_RECORD_MOCK") == "1"


def pick_fourcc() -> str:
    """H.264(avc1) 가 되면 avc1 (윈도우 플레이어·브라우저 재생), 아니면 mp4v (VLC 로 재생)."""
    try:
        import tempfile

        import cv2

        with tempfile.TemporaryDirectory() as d:
            w = cv2.VideoWriter(os.path.join(d, "t.mp4"), cv2.VideoWriter_fourcc(*"avc1"), 15.0, (64, 48))
            ok = w.isOpened()
            w.release()
        return "avc1" if ok else "mp4v"
    except Exception:
        return "mp4v"


def ping_cmd(ip: str) -> list:
    """ping 1번 (1초 대기). Windows 는 옵션 이름이 다름 (-n 횟수, -w 밀리초)."""
    if IS_WINDOWS:
        return ["ping", "-n", "1", "-w", "1000", ip]
    return ["ping", "-c", "1", "-W", "1", ip]


def ping(ip: str) -> bool | None:
    if not ip:
        return None
    try:
        r = subprocess.run(ping_cmd(ip), stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, timeout=3,
                           creationflags=NO_WINDOW)
    except Exception:
        return None
    if IS_WINDOWS:   # Windows ping 은 "대상 호스트에 연결할 수 없습니다" 에도 0 을 돌려줄 때가 있음 → TTL 줄로 판단
        return r.returncode == 0 and b"TTL=" in r.stdout.upper()
    return r.returncode == 0


def free_gb(path: str) -> float:
    return shutil.disk_usage(path).free / 1e9


def dir_bytes(path: str) -> int:
    total = 0
    try:
        for name in os.listdir(path):
            try:
                total += os.path.getsize(os.path.join(path, name))
            except OSError:
                pass
    except OSError:
        pass
    return total


def write_json_atomic(path: str, data: dict) -> None:
    tmp = path + ".tmp"
    with open(tmp, "w", encoding="utf-8") as f:
        json.dump(data, f, ensure_ascii=False, indent=1)
    os.replace(tmp, path)


def make_live_tap(source: str):
    """웹 화면 실시간 영상 (보는 사람 있을 때만 JPEG 씀). 못 쓰면 None — 녹화에는 영향 없음."""
    try:
        if APP_DIR not in sys.path:
            sys.path.insert(0, APP_DIR)
        from live_tap import LiveTap

        return LiveTap(source=source)
    except Exception as e:
        print("실시간 화면 내보내기 안 함 (%s)" % e, flush=True)
        return None


class SegmentWriter:
    """프레임을 받아 segment_s 마다 새 mp4+csv 로 나눠 쓴다. writer_factory 는 테스트에서 바꿔 끼움."""

    def __init__(self, session_dir: str, size: tuple, fps: float, segment_s: float, fourcc: str,
                 writer_factory=None, clock=time.time_ns):
        self.dir, self.size, self.fps, self.segment_s, self.fourcc = session_dir, tuple(size), float(fps), float(segment_s), fourcc
        self._factory = writer_factory or self._cv2_writer
        self._clock = clock
        self.index = -1
        self.frames = 0          # 이번 구간 프레임 수
        self.total = 0
        self.files: list = []
        self._vw = self._csvf = self._csv = None
        self._t0_ns = 0

    def _cv2_writer(self, path: str):
        import cv2

        w = cv2.VideoWriter(path, cv2.VideoWriter_fourcc(*self.fourcc), self.fps, self.size)
        if not w.isOpened():
            raise RuntimeError("영상 파일을 열 수 없음: %s (fourcc %s)" % (path, self.fourcc))
        return w

    def _open(self, now_ns: int) -> None:
        self.index += 1
        name = "seg_%03d_%s" % (self.index, time.strftime("%H%M%S", time.localtime(now_ns / 1e9)))
        base = os.path.join(self.dir, name)
        self._vw = self._factory(base + ".mp4")
        self._csvf = open(base + ".csv", "w", newline="", encoding="utf-8")
        self._csv = csv.writer(self._csvf)
        self._csv.writerow(["frame", "wall_time_ns", "cam_time_ms"])
        self._t0_ns = now_ns
        self.frames = 0
        self.files.append(name)
        print("구간 시작: %s.mp4" % name, flush=True)

    def close(self) -> None:
        if self._vw is not None:
            self._vw.release()
            self._csvf.close()
            print("구간 저장: %s.mp4 (%d프레임, %.0f초)" % (self.files[-1], self.frames, self.frames / self.fps), flush=True)
        self._vw = self._csvf = self._csv = None

    def write(self, bgr, cam_time_ms: float | None = None) -> None:
        now = self._clock()
        if self._vw is None or (now - self._t0_ns) >= self.segment_s * 1e9:
            self.close()
            self._open(now)
        self._vw.write(bgr)
        self._csv.writerow([self.frames, now, "" if cam_time_ms is None else "%.3f" % cam_time_ms])
        self.frames += 1
        self.total += 1


def open_frames(args):
    """(frames 반복자, 닫을 pipeline 또는 None, 카메라 serial 표시)."""
    if mock_on():
        print("가짜 카메라(MOCK) — 실제 영상 아님", flush=True)
        return _mock_frames(args), None, "MOCK"
    frames, pipe = _d405_frames(args)
    return frames, pipe, args.serial


def record(args, frames=None, stop=None) -> int:
    """frames: 테스트용 (bgr, cam_time_ms) 반복자. None 이면 카메라를 연다. stop(): True 면 멈춤."""
    stamp = time.strftime("%Y%m%d_%H%M%S")
    os.makedirs(args.out, exist_ok=True)
    session_dir = os.path.join(args.out, stamp)
    os.makedirs(session_dir, exist_ok=True)
    if free_gb(session_dir) < args.min_free_gb:
        print("디스크 남은 공간 %.1fGB < %.1fGB → 녹화 안 함" % (free_gb(session_dir), args.min_free_gb))
        return 2
    fourcc = args.fourcc or pick_fourcc()
    meta = {"host": socket.gethostname(), "arm_ip": args.arm_ip, "arm_ping": ping(args.arm_ip),
            "camera_serial": args.serial, "width": args.width, "height": args.height, "fps": args.fps,
            "fourcc": fourcc, "segment_min": args.segment_min, "started": time.strftime("%Y-%m-%d %H:%M:%S")}
    meta_path = os.path.join(session_dir, "session.json")
    status_path = os.path.join(args.out, "record_status.json")
    t_start = time.time()

    def _save_meta():
        write_json_atomic(meta_path, meta)

    def _save_status(w, recording: bool, reason: str = "") -> None:
        try:
            write_json_atomic(status_path, {
                "recording": recording, "pid": os.getpid(), "session": stamp, "session_dir": session_dir,
                "started": t_start, "updated": time.time(), "arm_ip": args.arm_ip, "arm_ping": meta["arm_ping"],
                "width": args.width, "height": args.height, "fps": args.fps, "segment_min": args.segment_min,
                "segment": (w.files[-1] + ".mp4") if w is not None and w.files else "",
                "segment_frames": w.frames if w is not None else 0, "frames": w.total if w is not None else 0,
                "segments": len(w.files) if w is not None else 0, "bytes": dir_bytes(session_dir),
                "free_gb": round(free_gb(session_dir), 1), "min_free_gb": args.min_free_gb, "end_reason": reason})
        except OSError:
            pass

    _save_meta()
    if meta["arm_ping"] is False:
        print("주의: 로봇 %s 응답 없음 (영상은 계속 녹화. 로봇 IP·랜선 확인)" % args.arm_ip)

    pipe = tap = None
    _save_status(None, True)
    if frames is None:
        try:
            frames, pipe, serial = open_frames(args)
        except Exception as e:
            print("카메라 열기 실패 (%s): %s" % (type(e).__name__, e), flush=True)
            meta.update(ended=time.strftime("%Y-%m-%d %H:%M:%S"), frames=0, segments=[], end_reason="카메라 열기 실패: %s" % e)
            _save_meta()
            _save_status(None, False, meta["end_reason"])
            return 1
        meta["camera_serial"] = serial
        if getattr(args, "intrinsics", None):
            meta["intrinsics"] = args.intrinsics
        _save_meta()
        tap = make_live_tap("record")
    w = SegmentWriter(session_dir, (args.width, args.height), args.fps, args.segment_min * 60.0, fourcc)
    print("녹화 시작 → %s  (로봇 %s, %dx%d@%d, %s, %g분 단위)" % (
        session_dir, args.arm_ip or "-", args.width, args.height, args.fps, fourcc, args.segment_min), flush=True)
    reason = "정지"
    last_disk = last_status = time.monotonic()
    try:
        for bgr, cam_ms in frames:
            w.write(bgr, cam_ms)
            if tap is not None and tap.wanted():
                tap.publish(bgr[:, :, ::-1])   # LiveTap 은 RGB 를 받음
                tap.step()
            if time.monotonic() - last_status > 2:
                last_status = time.monotonic()
                _save_status(w, True)
            if time.monotonic() - last_disk > 10:
                last_disk = time.monotonic()
                if free_gb(session_dir) < args.min_free_gb:
                    reason = "디스크 부족"
                    print("디스크 남은 공간 %.1fGB → 녹화 멈춤" % free_gb(session_dir))
                    break
            if stop is not None and stop():
                break
    except KeyboardInterrupt:
        pass
    except Exception as e:
        reason = "오류: %s" % e
        print("녹화 오류 (%s): %s" % (type(e).__name__, e))
    finally:
        w.close()
        if pipe is not None:
            try:
                pipe.stop()
            except Exception:
                pass
        meta.update(ended=time.strftime("%Y-%m-%d %H:%M:%S"), frames=w.total, segments=w.files, end_reason=reason)
        _save_meta()
        _save_status(w, False, reason)
        print("녹화 끝 (%s): %d구간 %d프레임 → %s" % (reason, len(w.files), w.total, session_dir), flush=True)
    return 0 if reason in ("정지", "디스크 부족") else 1


def preview(args, frames=None, stop=None, idle_exit: float = PREVIEW_IDLE_EXIT_S) -> int:
    """화면 확인 (카메라 각도 맞출 때). 저장하지 않고 웹 화면으로만 보낸다.
    보는 사람이 idle_exit 초 동안 없으면 카메라를 놓고 끝 (다음 녹화를 막지 않게)."""
    pipe = None
    if frames is None:
        try:
            frames, pipe, _serial = open_frames(args)
        except Exception as e:
            print("카메라 열기 실패 (%s): %s" % (type(e).__name__, e), flush=True)
            return 1
    tap = make_live_tap("preview")
    print("화면 확인 시작 (저장 안 함)", flush=True)
    last_seen = time.monotonic()
    try:
        for bgr, _ms in frames:
            if tap is not None and tap.wanted():
                last_seen = time.monotonic()
                tap.publish(bgr[:, :, ::-1])
                tap.step()
            elif idle_exit > 0 and time.monotonic() - last_seen > idle_exit:
                print("%.0f초 동안 보는 사람 없음 → 카메라 놓고 끝" % idle_exit, flush=True)
                break
            if stop is not None and stop():
                break
    except KeyboardInterrupt:
        pass
    finally:
        if pipe is not None:
            try:
                pipe.stop()
            except Exception:
                pass
        print("화면 확인 끝 (카메라 놓음)", flush=True)
    return 0


def _mock_frames(args):
    """WXAI_RECORD_MOCK=1: 움직이는 줄무늬 + 시각 (fps 맞춰 천천히). 학습용 아님."""
    import cv2
    import numpy as np

    t0 = time.monotonic()
    i = 0
    while True:
        img = np.zeros((args.height, args.width, 3), np.uint8)
        x = (i * 8) % args.width
        img[:, max(0, x - 40):x] = (60, 160, 230)
        cv2.putText(img, "MOCK  " + time.strftime("%H:%M:%S") + "  #%d" % i, (20, 50),
                    cv2.FONT_HERSHEY_SIMPLEX, 1.2, (255, 255, 255), 2)
        yield img, (time.monotonic() - t0) * 1000.0
        i += 1
        time.sleep(max(0.0, t0 + i / float(args.fps) - time.monotonic()))


def _d405_frames(args):
    import numpy as np
    import pyrealsense2 as rs

    pipe = rs.pipeline()
    cfg = rs.config()
    if args.serial:
        cfg.enable_device(args.serial)
    cfg.enable_stream(rs.stream.color, args.width, args.height, rs.format.bgr8, args.fps)
    prof = pipe.start(cfg)
    try:   # 컬러 내부값 (핸드아이 캘리브레이션이 session.json 에서 읽음, 2026-11-26)
        i = prof.get_stream(rs.stream.color).as_video_stream_profile().get_intrinsics()
        args.intrinsics = {"width": i.width, "height": i.height, "fx": i.fx, "fy": i.fy, "ppx": i.ppx,
                           "ppy": i.ppy, "model": str(i.model), "coeffs": [float(c) for c in i.coeffs]}
    except Exception as e:
        print("카메라 내부값 못 읽음: %s" % e, flush=True)
    print("카메라 열림 (serial=%s)" % (args.serial or "-"), flush=True)

    def gen():
        misses = 0
        while True:
            try:
                fs = pipe.wait_for_frames(timeout_ms=3000)
            except RuntimeError as e:   # 프레임이 3초 안 옴 (USB 끊김 등)
                misses += 1
                print("카메라 프레임 없음 (%d번째): %s" % (misses, e), flush=True)
                if misses >= 5:
                    raise RuntimeError("카메라 응답 없음 — USB 확인")
                continue
            misses = 0
            cf = fs.get_color_frame()
            if cf:
                yield np.asanyarray(cf.get_data()).copy(), cf.get_timestamp()

    return gen(), pipe


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="WXAI 손목 카메라(D405) 계속 녹화 (학습용)")
    ap.add_argument("--arm_ip", default=os.environ.get("WXAI_ARM_IP", "192.168.1.103"), help="이 영상의 로봇(팔로워) IP — 기록용")
    ap.add_argument("--serial", default=os.environ.get("WXAI_CAM_SERIAL", ""), help="D405 serial (빈칸=처음 보이는 카메라)")
    # D405 컬러: 1280x720 / 848x480 / 640x360 / 480x270 / 424x240
    ap.add_argument("--width", type=int, default=848)
    ap.add_argument("--height", type=int, default=480)
    ap.add_argument("--fps", type=int, default=15)
    ap.add_argument("--segment-min", type=float, default=5.0)
    ap.add_argument("--min-free-gb", type=float, default=5.0)
    ap.add_argument("--fourcc", default="", help="빈칸=avc1 되면 avc1, 아니면 mp4v")
    ap.add_argument("--out", default=default_out())
    ap.add_argument("--stop-file", default="", help="이 파일이 생기면 지금 구간 저장하고 끝 (웹 정지)")
    ap.add_argument("--preview", action="store_true", help="화면 확인만 (저장 안 함)")
    args = ap.parse_args(argv)
    if args.segment_min <= 0 or args.fps <= 0:
        ap.error("--segment-min, --fps 는 0 보다 커야 함")
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")

    def _on_term(*_):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, _on_term)
    if hasattr(signal, "SIGBREAK"):           # Windows Ctrl+Break
        signal.signal(signal.SIGBREAK, _on_term)
    stop = None
    if args.stop_file:
        try:
            os.remove(args.stop_file)          # 지난번 정지 파일이 남아 있으면 바로 멈추지 않게
        except OSError:
            pass
        stop = lambda: os.path.exists(args.stop_file)   # noqa: E731
    if args.preview:
        return preview(args, stop=stop)
    return record(args, stop=stop)


if __name__ == "__main__":
    sys.exit(main())
