#!/usr/bin/env python3
"""녹화 영상 → 학습용 이미지. wrist_record.py 세션 폴더(또는 아무 영상 파일)에서 일정 간격으로 프레임을 뽑는다.

  - 간격(--every, 기본 0.5초)마다 한 장. 영상 시각은 seg_*.csv 의 wall_time_ns, 없으면 프레임 번호/fps.
  - 앞에 저장한 사진과 거의 같으면 뺀다 (카메라·팔이 멈춰 있을 때, --min-diff).
  - 흐린 사진은 뺀다: 그 영상에서 뽑을 후보들의 선명도 중앙값 × --blur-ratio 보다 낮으면 (움직이는 중 번짐).
  - 세션 폴더에 joints.csv 가 있으면(트로센 joints.csv, reBot joints/<시각>/joints.csv) 같은 PC 시각에 가장 가까운
    관절값을 붙인다 (--joint-tol 초 넘게 떨어지면 비움).

저장 (기본 <세션 폴더>/frames/, --out 으로 바꿈):
  seg_000_093012_f000123.jpg   사진 (영상 이름 + 프레임 번호)
  frames.csv                   file, video, frame, t_s, wall_time_ns, sharpness, joint_dt_ms, + 관절 열

실행
  python extract_frames.py <세션 폴더 | 영상 파일 ...> [--every 0.5] [--min-diff 2] [--blur-ratio 0.5] [--format jpg|png]
  python extract_frames.py ...\\record\\20261118_093012 --every 1          1초마다
  python extract_frames.py clip.mp4 --out D:\\frames --min-diff 0 --blur-ratio 0   거르지 않고 전부 간격대로

2026-11-18 만듦.
"""
from __future__ import annotations

import argparse
import bisect
import csv
import glob
import os
import sys

import cv2
import numpy as np

VIDEO_EXT = (".mp4", ".avi", ".mov", ".mkv")
THUMB = (64, 36)   # 같은 사진 비교용 축소 크기


def find_videos(path: str) -> list:
    if os.path.isfile(path):
        return [path]
    return sorted(p for p in glob.glob(os.path.join(path, "*")) if p.lower().endswith(VIDEO_EXT))


def read_frame_times(video: str) -> dict:
    """seg_*.csv (frame, wall_time_ns, cam_time_ms) → {frame: wall_time_ns}. 없으면 빈 dict."""
    path = os.path.splitext(video)[0] + ".csv"
    out = {}
    if not os.path.exists(path):
        return out
    with open(path, encoding="utf-8") as f:
        for row in csv.DictReader(f):
            try:
                out[int(row["frame"])] = int(row["wall_time_ns"])
            except (KeyError, ValueError):
                continue
    return out


class Joints:
    """세션 폴더의 joints.csv 들(wall_time_ns 열이 있는 것)을 시각순으로 모아 가장 가까운 줄을 찾는다."""

    def __init__(self, folder: str):
        self.times, self.rows, self.cols = [], [], []
        files = [os.path.join(folder, "joints.csv")] + sorted(glob.glob(os.path.join(folder, "joints", "*", "joints.csv")))
        rows = []
        for path in files:
            if not os.path.exists(path):
                continue
            with open(path, encoding="utf-8") as f:
                reader = csv.DictReader(f)
                if "wall_time_ns" not in (reader.fieldnames or []):
                    continue
                for c in reader.fieldnames:
                    if c != "wall_time_ns" and c not in self.cols:
                        self.cols.append(c)
                for row in reader:
                    try:
                        rows.append((int(row.pop("wall_time_ns")), row))
                    except (TypeError, ValueError):
                        continue
        rows.sort(key=lambda r: r[0])
        self.times = [t for t, _ in rows]
        self.rows = [r for _, r in rows]

    def nearest(self, t_ns: int | None, tol_s: float):
        """(dt_ms, row) 또는 (None, None)."""
        if t_ns is None or not self.times:
            return None, None
        i = bisect.bisect_left(self.times, t_ns)
        best = min((j for j in (i - 1, i) if 0 <= j < len(self.times)), key=lambda j: abs(self.times[j] - t_ns))
        dt = self.times[best] - t_ns
        if abs(dt) > tol_s * 1e9:
            return None, None
        return dt / 1e6, self.rows[best]


def sharpness(gray: np.ndarray) -> float:
    return float(cv2.Laplacian(gray, cv2.CV_64F).var())


def _thumb(gray: np.ndarray) -> np.ndarray:
    return cv2.resize(gray, THUMB, interpolation=cv2.INTER_AREA).astype(np.float32)


def sample_frames(n_frames: int, fps: float, times: dict, every_s: float) -> list:
    """간격마다 뽑을 프레임 번호. csv 시각이 있으면 그 시각으로, 없으면 프레임 번호/fps 로 센다.
    다음 사진은 앞에 뽑은 프레임 시각 + 간격 (반 프레임 여유) — 프레임이 빠져도 간격이 좁아지지 않는다."""
    picked, next_t, slack = [], None, 0.5 / fps
    for i in range(n_frames):
        t = times[i] / 1e9 if i in times else i / fps
        if next_t is None or t >= next_t - slack:
            picked.append(i)
            next_t = t + every_s
    return picked


def _iter_frames(video: str, wanted: set):
    """wanted 프레임 번호만 (번호, BGR) 로. 처음부터 순서대로 읽는다 (mp4v 는 위치 이동이 부정확)."""
    cap = cv2.VideoCapture(video)
    i, last = 0, max(wanted) if wanted else -1
    try:
        while i <= last:
            ok = cap.grab()
            if not ok:
                break
            if i in wanted:
                ok, img = cap.retrieve()
                if ok:
                    yield i, img
            i += 1
    finally:
        cap.release()


def extract_video(video: str, out_dir: str, args, joints: Joints, writer, stats: dict) -> None:
    cap = cv2.VideoCapture(video)
    fps = cap.get(cv2.CAP_PROP_FPS) or 15.0
    n = int(cap.get(cv2.CAP_PROP_FRAME_COUNT) or 0)
    cap.release()
    times = read_frame_times(video)
    if n <= 0 or (times and max(times) + 1 > n):   # 프레임 수를 못 읽거나 csv 가 더 길면 csv 기준
        n = max(n, max(times) + 1 if times else 0)
    if n <= 0:
        print(f"  건너뜀 (프레임 없음): {video}")
        return
    cand = sample_frames(n, fps, times, args.every)

    # 1) 후보 선명도 → 기준값 (그 영상 중앙값 × 비율)
    sharp = {i: sharpness(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)) for i, img in _iter_frames(video, set(cand))}
    thr = float(np.median(list(sharp.values()))) * args.blur_ratio if sharp else 0.0

    # 2) 저장
    stem = os.path.splitext(os.path.basename(video))[0]
    last_thumb = None
    for i, img in _iter_frames(video, set(sharp)):
        stats["candidates"] += 1
        if sharp[i] < thr:
            stats["blurry"] += 1
            continue
        th = _thumb(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY))
        if last_thumb is not None and float(np.abs(th - last_thumb).mean()) < args.min_diff:
            stats["duplicate"] += 1
            continue
        last_thumb = th
        name = f"{stem}_f{i:06d}.{args.format}"
        params = [cv2.IMWRITE_JPEG_QUALITY, args.jpg_quality] if args.format == "jpg" else []
        if not cv2.imwrite(os.path.join(out_dir, name), img, params):
            raise OSError(f"사진 저장 실패: {os.path.join(out_dir, name)}")
        t_ns = times.get(i)
        dt_ms, jrow = joints.nearest(t_ns, args.joint_tol)
        writer.writerow([name, os.path.basename(video), i, "%.3f" % (i / fps if t_ns is None else (t_ns - times[min(times)]) / 1e9),
                         "" if t_ns is None else t_ns, "%.1f" % sharp[i], "" if dt_ms is None else "%.1f" % dt_ms]
                        + [(jrow or {}).get(c, "") for c in joints.cols])
        stats["saved"] += 1
    print(f"  {os.path.basename(video)}: 후보 {len(sharp)}장 (흐림 기준 {thr:.1f})")


def run(args) -> int:
    videos, folders = [], []
    for p in args.inputs:
        vs = find_videos(p)
        if not vs:
            print(f"영상이 없습니다: {p}")
            return 2
        videos += vs
        folders.append(p if os.path.isdir(p) else os.path.dirname(os.path.abspath(p)))
    out_dir = args.out or os.path.join(folders[0], "frames")
    os.makedirs(out_dir, exist_ok=True)
    joints = Joints(folders[0]) if len(set(folders)) == 1 else Joints("")   # 여러 세션을 섞으면 관절값은 안 붙임
    stats = dict(candidates=0, blurry=0, duplicate=0, saved=0)
    csv_path = os.path.join(out_dir, "frames.csv")
    with open(csv_path, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["file", "video", "frame", "t_s", "wall_time_ns", "sharpness", "joint_dt_ms"] + joints.cols)
        print(f"영상 {len(videos)}개 → {out_dir}  ({args.every}s 간격, 관절값 {len(joints.times)}줄)")
        for v in videos:
            extract_video(v, out_dir, args, joints, w, stats)
    print(f"끝: 저장 {stats['saved']}장 / 후보 {stats['candidates']}장 (흐림 {stats['blurry']}, 거의 같음 {stats['duplicate']})")
    print(f"목록: {csv_path}")
    return 0


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="녹화 영상 → 학습용 이미지 (간격·중복·흐림 거르기 + 관절값)")
    ap.add_argument("inputs", nargs="+", help="세션 폴더 또는 영상 파일 (여러 개 가능)")
    ap.add_argument("--out", default="", help="저장 폴더 (기본: 첫 입력의 세션 폴더/frames)")
    ap.add_argument("--every", type=float, default=0.5, help="몇 초마다 한 장 (기본 0.5)")
    ap.add_argument("--min-diff", type=float, default=2.0, help="앞 사진과 밝기 차 평균이 이보다 작으면 뺌 (0~255, 0=끔)")
    ap.add_argument("--blur-ratio", type=float, default=0.5, help="선명도가 그 영상 중앙값 × 이 값보다 낮으면 뺌 (0=끔)")
    ap.add_argument("--format", choices=("jpg", "png"), default="jpg")
    ap.add_argument("--jpg-quality", type=int, default=95)
    ap.add_argument("--joint-tol", type=float, default=0.2, help="관절값을 붙일 최대 시각 차 (초)")
    args = ap.parse_args(argv)
    if args.every <= 0:
        ap.error("--every 는 0 보다 커야 합니다")
    return run(args)


if __name__ == "__main__":
    sys.exit(main())
