"""extract_frames.py — 간격 뽑기, 같은 사진·흐린 사진 거르기, 관절값 붙이기, csv 없는 영상 (2026-11-18)."""
from __future__ import annotations

import csv
import os
import sys

import cv2
import numpy as np

APP = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(APP, "backend"), os.path.join(APP, "robot")]

import extract_frames as ef  # noqa: E402

W, H, FPS = 64, 48, 10.0
T0 = 1_700_000_000 * 10**9


def _sharp(k: int) -> np.ndarray:
    """프레임마다 다른 체커 무늬 (선명, 서로 다름)."""
    img = np.zeros((H, W, 3), np.uint8)
    for y in range(0, H, 8):
        for x in range(0, W, 8):
            if ((x + y) // 8 + k) % 2 == 0:
                img[y:y + 8, x:x + 8] = 255
    img[:, : (k * 3) % W] //= 2
    return img


def _video(path, frames, times=None):
    vw = cv2.VideoWriter(str(path), cv2.VideoWriter_fourcc(*"MJPG"), FPS, (W, H))
    for f in frames:
        vw.write(f)
    vw.release()
    if times is not None:
        with open(os.path.splitext(str(path))[0] + ".csv", "w", newline="", encoding="utf-8") as fh:
            w = csv.writer(fh)
            w.writerow(["frame", "wall_time_ns", "cam_time_ms"])
            for i, t in enumerate(times):
                w.writerow([i, t, ""])


def _rows(out):
    return list(csv.DictReader(open(out / "frames.csv", encoding="utf-8")))


def test_sample_frames_by_time_and_gap():
    assert ef.sample_frames(10, 10.0, {}, 0.5) == [0, 5]
    # 시각이 건너뛰면(프레임 빠짐) 다음 간격부터
    times = {i: T0 + int(t * 1e9) for i, t in enumerate([0.0, 0.1, 0.2, 1.4, 1.5, 1.9, 2.0])}
    assert ef.sample_frames(7, 10.0, times, 0.5) == [0, 3, 5]


def test_extract_interval_duplicates_and_joints(tmp_path):
    sess = tmp_path / "20261118_093012"
    sess.mkdir()
    frames = [_sharp(i // 5) for i in range(20)]     # 0.5초(5프레임)마다 바뀜
    frames[10:15] = [frames[5]] * 5                  # 1.0~1.5초는 앞과 같은 장면
    times = [T0 + int(i / FPS * 1e9) for i in range(20)]
    _video(sess / "seg_000_093012.avi", frames, times)
    with open(sess / "joints.csv", "w", newline="", encoding="utf-8") as fh:
        w = csv.writer(fh)
        w.writerow(["wall_time_ns", "arm_time_ns", "j0", "moving"])
        for k in range(21):
            w.writerow([T0 + int(k * 0.1e9) + 30_000_000, "", "%.2f" % (k / 10), 0])
    assert ef.main([str(sess), "--blur-ratio", "0"]) == 0
    rows = _rows(sess / "frames")
    assert [r["frame"] for r in rows] == ["0", "5", "15"]          # 10 은 5 와 같아서 뺌
    assert all((sess / "frames" / r["file"]).exists() for r in rows)
    assert rows[1]["file"] == "seg_000_093012_f000005.jpg" and rows[1]["t_s"] == "0.500"
    assert rows[1]["j0"] == "0.50" and rows[1]["joint_dt_ms"] == "30.0"


def test_blurry_frames_dropped(tmp_path):
    frames = [_sharp(i) for i in range(6)]
    frames[2] = cv2.GaussianBlur(frames[2], (15, 15), 6)
    _video(tmp_path / "clip.avi", frames)
    out = tmp_path / "out"
    assert ef.main([str(tmp_path / "clip.avi"), "--out", str(out), "--every", "0.1", "--min-diff", "0"]) == 0
    rows = _rows(out)
    assert "2" not in [r["frame"] for r in rows] and len(rows) == 5
    assert rows[0]["wall_time_ns"] == "" and rows[0]["joint_dt_ms"] == ""   # csv 없는 영상: 프레임/fps


def test_png_and_no_video(tmp_path):
    _video(tmp_path / "a.avi", [_sharp(i) for i in range(3)])
    out = tmp_path / "o"
    assert ef.main([str(tmp_path / "a.avi"), "--out", str(out), "--every", "0.1", "--format", "png"]) == 0
    assert sorted(os.listdir(out))[0] == "a_f000000.png"
    (tmp_path / "empty").mkdir()
    assert ef.main([str(tmp_path / "empty")]) == 2
