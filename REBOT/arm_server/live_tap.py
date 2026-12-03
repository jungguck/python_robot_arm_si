"""손목 카메라 실시간 영상을 녹화 웹 화면(record_app.py)으로 내보내기.

카메라(D405)는 한 프로그램만 열 수 있다. 그래서 웹이 카메라를 따로 열지 않고,
카메라를 잡고 있는 wrist_record.py(녹화·화면 확인)가 최신 프레임을 JPEG 한 장으로
공유 폴더(<임시폴더>/wxai_live/color.jpg)에 덮어쓴다. record_app.py 가 그 파일을 브라우저로 보낸다.
보는 사람이 있을 때만(want 파일이 WANT_TTL_S 안에 touch 됨) 축소·인코딩한다 → 녹화 부담 거의 없음.

2026-11-17 bin_picking-main/vision/live_tap.py 에서 필요한 부분만 복사 (공유 폴더 이름만 wxai_live 로 바꿈).
"""
from __future__ import annotations

import logging
import os
import tempfile
import threading
import time

import numpy as np

_log = logging.getLogger(__name__)

WANT_TTL_S = 5.0      # 대시보드가 이 시간 안에 want 를 touch 했으면 "보는 중"
IDLE_POLL_S = 0.25    # 이 시간 넘게 새 프레임이 없으면 직접 1장 가져옴
OUT_FPS = 10.0        # JPEG 쓰기 최대 빈도
OUT_WIDTH = 640       # 내보내는 영상 폭 (높이는 비율 유지)
JPEG_QUALITY = 70


def live_dir() -> str:
    """공유 폴더. 환경변수 WXAI_LIVE_DIR > /dev/shm/wxai_live (리눅스, 메모리) > 임시폴더/wxai_live."""
    d = os.environ.get("WXAI_LIVE_DIR", "")
    if not d:
        base = "/dev/shm" if os.path.isdir("/dev/shm") else tempfile.gettempdir()
        d = os.path.join(base, "wxai_live")   # 빈피킹 대시보드(bp_live)와 안 섞이게
    return d


def touch_want(directory: str | None = None) -> None:
    """대시보드 쪽: 지금 영상 보는 사람이 있음을 알림."""
    d = directory or live_dir()
    os.makedirs(d, exist_ok=True)
    p = os.path.join(d, "want")
    with open(p, "a"):
        pass
    os.utime(p, None)


def _downscale(rgb: np.ndarray, width: int) -> np.ndarray:
    h, w = rgb.shape[:2]
    if w <= width:
        return np.ascontiguousarray(rgb).copy()
    nh = max(1, int(round(h * width / float(w))))
    try:
        import cv2

        return cv2.resize(rgb, (width, nh), interpolation=cv2.INTER_AREA)
    except ImportError:
        step = max(1, w // width)
        return np.ascontiguousarray(rgb[::step, ::step]).copy()


class LiveTap:
    """최신 RGB 프레임을 받아 보는 사람이 있으면 JPEG 로 공유 폴더에 쓴다.

    idle_grab: 새 프레임이 한동안 없을 때 부르는 함수 (RGB ndarray 또는 None 반환, 기다리면 안 됨).
    """

    def __init__(self, directory: str | None = None, idle_grab=None, source: str = ""):
        self.dir = directory or live_dir()
        self.source = source
        self._idle_grab = idle_grab
        self._lock = threading.Lock()
        self._frame = None          # 축소된 RGB
        self._frame_t = 0.0         # publish 시각 (monotonic)
        self._written_t = 0.0
        self._want_cache = (0.0, False)
        self._stop = threading.Event()
        self._thread = None

    # ── 보는 사람 확인 (0.5초 캐시) ─────────────────────────────────────
    def wanted(self) -> bool:
        now = time.monotonic()
        t, v = self._want_cache
        if now - t < 0.5:
            return v
        try:
            v = (time.time() - os.path.getmtime(os.path.join(self.dir, "want"))) < WANT_TTL_S
        except OSError:
            v = False
        self._want_cache = (now, v)
        return v

    def publish(self, rgb) -> None:
        """카메라 쪽에서 받은 프레임 전달 (보는 사람 없으면 바로 반환)."""
        if rgb is None or not self.wanted():
            return
        try:
            small = _downscale(np.asarray(rgb), OUT_WIDTH)
        except Exception as e:  # pragma: no cover - 방어: 제어 흐름 보호
            _log.debug("live publish 실패: %s", e)
            return
        with self._lock:
            self._frame = small
            self._frame_t = time.monotonic()

    # ── 인코딩 스레드 ────────────────────────────────────────────────────
    def start(self) -> "LiveTap":
        if self._thread is None:
            self._stop.clear()
            self._thread = threading.Thread(target=self._loop, name="live-tap", daemon=True)
            self._thread.start()
        return self

    def stop(self) -> None:
        self._stop.set()
        th = self._thread
        if th is not None:
            th.join(timeout=2.0)
        self._thread = None

    def _loop(self) -> None:
        period = 1.0 / OUT_FPS
        while not self._stop.wait(period):
            try:
                self.step()
            except Exception as e:  # pragma: no cover
                _log.debug("live tap 오류: %s", e)

    def step(self) -> bool:
        """한 주기: 필요하면 직접 1장 가져오고, 새 프레임이면 JPEG 쓰기. 썼으면 True."""
        if not self.wanted():
            return False
        if self._idle_grab is not None and time.monotonic() - self._frame_t > IDLE_POLL_S:
            rgb = self._idle_grab()
            if rgb is not None:
                self.publish(rgb)
        with self._lock:
            frame, t = self._frame, self._frame_t
        if frame is None or t <= self._written_t:
            return False
        self._write(frame)
        self._written_t = t
        return True

    def _write(self, rgb: np.ndarray) -> None:
        import cv2

        ok, buf = cv2.imencode(".jpg", cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR),
                               [int(cv2.IMWRITE_JPEG_QUALITY), JPEG_QUALITY])
        if not ok:
            return
        os.makedirs(self.dir, exist_ok=True)
        tmp = os.path.join(self.dir, ".color.%d.jpg" % os.getpid())
        with open(tmp, "wb") as f:
            f.write(buf.tobytes())
        os.replace(tmp, os.path.join(self.dir, "color.jpg"))  # 대시보드가 반쯤 쓴 파일을 읽지 않게
        if self.source:
            with open(os.path.join(self.dir, "source"), "w") as f:
                f.write(self.source)
