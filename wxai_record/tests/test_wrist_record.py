"""wrist_record.py — 구간 나누기, 프레임 시각 csv, session.json, 정지, 화면 확인 (카메라 없이 가짜 프레임).
(2026-11-12 bin_picking-main 테스트에서 옮겨 옴 + 11-17 추가분)"""
from __future__ import annotations

import csv
import json
import os
import sys
import types

import numpy as np

APP = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(APP, "backend"), os.path.join(APP, "robot")]

import wrist_record as wr  # noqa: E402


class _FakeVW:
    def __init__(self, path, log):
        self.path, self.n, self.log = path, 0, log
        open(path, "wb").close()

    def write(self, img):
        self.n += 1

    def release(self):
        self.log.append((os.path.basename(self.path), self.n))


def _args(tmp_path, **kw):
    a = dict(out=str(tmp_path), arm_ip="192.168.1.103", serial="X", width=8, height=6,
             fps=15, segment_min=5.0, min_free_gb=0.0, fourcc="mp4v")
    a.update(kw)
    return types.SimpleNamespace(**a)


def test_segment_writer_rotates_by_time(tmp_path):
    log, t = [], {"ns": 1_700_000_000 * 10**9}

    def clock():
        t["ns"] += int(0.5e9)   # 프레임마다 0.5초
        return t["ns"]

    w = wr.SegmentWriter(str(tmp_path), (8, 6), 2.0, segment_s=2.0, fourcc="mp4v",
                         writer_factory=lambda p: _FakeVW(p, log), clock=clock)
    img = np.zeros((6, 8, 3), np.uint8)
    for i in range(10):
        w.write(img, cam_time_ms=1000.0 + i)
    w.close()
    assert [n for _, n in log] == [4, 4, 2] and w.total == 10
    rows = list(csv.reader(open(tmp_path / (w.files[1] + ".csv"), encoding="utf-8")))
    assert rows[0] == ["frame", "wall_time_ns", "cam_time_ms"]
    assert [r[0] for r in rows[1:]] == ["0", "1", "2", "3"] and rows[1][2] == "1004.000"


def test_record_writes_session_meta(tmp_path, monkeypatch):
    monkeypatch.setattr(wr, "ping", lambda ip: True)
    monkeypatch.setattr(wr.SegmentWriter, "_cv2_writer", lambda self, p: _FakeVW(p, []))
    frames = ((np.zeros((6, 8, 3), np.uint8), float(i)) for i in range(7))
    assert wr.record(_args(tmp_path), frames=frames) == 0
    (sess,) = [n for n in os.listdir(tmp_path) if n.startswith("20")]
    meta = json.load(open(tmp_path / sess / "session.json", encoding="utf-8"))
    assert meta["arm_ip"] == "192.168.1.103" and meta["arm_ping"] is True
    assert meta["frames"] == 7 and len(meta["segments"]) == 1 and meta["end_reason"] == "정지"


def test_record_refuses_when_disk_full(tmp_path, monkeypatch):
    monkeypatch.setattr(wr, "free_gb", lambda p: 1.0)
    assert wr.record(_args(tmp_path, arm_ip="", min_free_gb=5.0), frames=iter([])) == 2


def test_record_writes_status_file(tmp_path, monkeypatch):
    monkeypatch.setattr(wr, "ping", lambda ip: False)
    monkeypatch.setattr(wr.SegmentWriter, "_cv2_writer", lambda self, p: _FakeVW(p, []))
    frames = ((np.zeros((6, 8, 3), np.uint8), float(i)) for i in range(5))
    assert wr.record(_args(tmp_path, arm_ip="192.168.1.105"), frames=frames) == 0
    st = json.load(open(tmp_path / "record_status.json", encoding="utf-8"))
    assert st["recording"] is False and st["frames"] == 5 and st["arm_ip"] == "192.168.1.105"
    assert st["arm_ping"] is False and st["end_reason"] == "정지" and st["segment"].endswith(".mp4")


def test_record_stops_on_stop_callable(tmp_path, monkeypatch):
    monkeypatch.setattr(wr, "ping", lambda ip: None)
    monkeypatch.setattr(wr.SegmentWriter, "_cv2_writer", lambda self, p: _FakeVW(p, []))
    n = {"i": 0}

    def frames():
        while True:
            n["i"] += 1
            yield np.zeros((6, 8, 3), np.uint8), 0.0

    assert wr.record(_args(tmp_path, arm_ip=""), frames=frames(), stop=lambda: n["i"] >= 3) == 0
    st = json.load(open(tmp_path / "record_status.json", encoding="utf-8"))
    assert st["frames"] == 3 and st["end_reason"] == "정지"


def test_preview_saves_nothing(tmp_path, monkeypatch):
    monkeypatch.setenv("WXAI_LIVE_DIR", str(tmp_path / "live"))
    frames = ((np.zeros((6, 8, 3), np.uint8), 0.0) for _ in range(5))
    assert wr.preview(_args(tmp_path / "rec"), frames=frames) == 0
    assert not (tmp_path / "rec").exists()


def test_ping_command_per_os(monkeypatch):
    monkeypatch.setattr(wr, "IS_WINDOWS", True)
    assert wr.ping_cmd("1.2.3.4")[:3] == ["ping", "-n", "1"]
    monkeypatch.setattr(wr, "IS_WINDOWS", False)
    assert wr.ping_cmd("1.2.3.4")[:3] == ["ping", "-c", "1"]


def test_default_out(monkeypatch, tmp_path):
    monkeypatch.setenv("WXAI_RECORD_DIR", str(tmp_path))
    assert wr.default_out() == str(tmp_path)
    monkeypatch.delenv("WXAI_RECORD_DIR")
    monkeypatch.setattr(os.path, "expanduser", lambda p: str(tmp_path / "home"))
    assert wr.default_out() == os.path.join(os.path.dirname(wr.APP_DIR), "data", "record")   # 맨 위 wxai_record/data/record
    (tmp_path / "home" / "Desktop" / "jetson_episodes").mkdir(parents=True)
    assert wr.default_out() == os.path.join(str(tmp_path / "home"), "Desktop", "jetson_episodes", "record")
