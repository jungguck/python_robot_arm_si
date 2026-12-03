"""손목 D405 핸드아이 캘리브레이션 (eye-in-hand, ChArUco, AX = XB) — 009 트로센 WXAI 팔용.

구하는 것: X = link_6 → 카메라(컬러 영상) 변환. 카메라 자세 = FK(q) @ X.
지금까지는 URDF/CAD 도면값(doc_X)만 썼다. 보드를 여러 자세에서 찍어 실측 X 를 구한다.

풀이는 bin_picking-main/tools/handeye_calib.py 와 같은 방법 (2026-11-26 옮김):
  - 보드 검출: cv2.aruco.CharucoDetector → solvePnP(IPPE) + LM 다듬기 → T_cam_board
  - X: cv2.calibrateHandEye 5가지 방법 (TSAI, PARK, HORAUD, ANDREFF, DANIILIDIS)
  - 고르기: 보드는 안 움직였으니, 맞는 X 면 모든 사진에서 보드의 베이스 좌표가 같아야 한다
    → 코너들이 평균 위치에서 벗어난 정도(mm)가 가장 작은 방법
  - 다듬기(REPROJ, 최종값): 그 X 에서 시작해 X·보드 위치를 같이, 모든 사진 코너 픽셀 오차가 최소가 되게.
    합성 시험(코너 잡음 0.2px): 닫힌 해만으로는 ~2mm/0.3° 틀림 → 다듬으면 1mm 안 (tests/test_handeye.py)
기구학은 wxai_kin (bin_picking urdf_fk 와 같은 URDF 값). 정답값(ground truth)은 필요 없다.

보드: bin_picking-main/data/calib_board/charuco_6x9_sq25mm_mk18mm_DICT_5X5_100.pdf 를 A4 실제 크기로 인쇄.
  가로 6칸 길이를 자로 재서 6으로 나눈 값 = square_mm (마커는 같은 비율로 자동 환산).
"""
from __future__ import annotations

import datetime as _dt
import json
import math
import os
from dataclasses import dataclass, field
from typing import Optional

import numpy as np

import wxai_kin

BOARD_SQUARES = (6, 9)
NOMINAL_SQUARE_MM = 25.0
NOMINAL_MARKER_MM = 18.0
BOARD_DICT = "DICT_5X5_100"
METHODS = ("TSAI", "PARK", "HORAUD", "ANDREFF", "DANIILIDIS")

# 자세 만들기: 저장 자세(중심)에서 관절을 이만큼(rad) 안에서 흔든다. 손목(3~5)을 많이, 어깨·팔꿈치는 조금.
PERTURB_RAD = np.array([0.20, 0.10, 0.10, 0.35, 0.30, 0.50])
CAM_ABOVE_BOARD_M = 0.12      # 카메라는 보드 면보다 이만큼 위
LINK6_ABOVE_BOARD_M = 0.10    # link_6 원점도
TOOL_ABOVE_BOARD_M = 0.05     # 손끝(그리퍼 끝, wxai_kin.TOOL_M)도 — 판에 안 닿게
DIST_RANGE_M = (0.12, 0.45)   # 카메라-보드 거리
MIN_VISIBLE = 0.7             # 예상 보드 코너 중 화면 안(여백 30px)에 들어와야 하는 비율


# ════════════════════════════════════════════════════════════════════ 기하

def make_T(R, t) -> np.ndarray:
    T = np.eye(4)
    T[:3, :3] = np.asarray(R, dtype=np.float64).reshape(3, 3)
    T[:3, 3] = np.asarray(t, dtype=np.float64).reshape(3)
    return T


def rot_angle_deg(R) -> float:
    c = (np.trace(np.asarray(R)[:3, :3]) - 1.0) / 2.0
    return float(np.degrees(np.arccos(np.clip(c, -1.0, 1.0))))


def T_diff(T_a, T_b) -> dict:
    """두 변환의 차이: 위치 mm, 회전 deg."""
    dT = np.linalg.inv(T_a) @ T_b
    return {"trans_mm": float(np.linalg.norm(T_b[:3, 3] - T_a[:3, 3]) * 1000.0),
            "trans_xyz_mm": [float(v) for v in (T_b[:3, 3] - T_a[:3, 3]) * 1000.0],
            "rot_deg": rot_angle_deg(dT[:3, :3])}


def link6_T(q) -> np.ndarray:
    """관절 6개 → link_6 자세 (베이스 기준 4x4). wxai_kin.fk 와 같은 사슬, 손끝 오프셋만 뺌."""
    R, p = np.eye(3), np.zeros(3)
    for xyz, ax, a in zip(wxai_kin._XYZ, wxai_kin._AXIS, list(q)[:6]):
        p = p + R @ np.array(xyz)
        R = R @ wxai_kin._rot(ax, float(a))
    return make_T(R, p)


def _rpy(xyz, rpy) -> np.ndarray:
    """URDF 고정 관절: Trans(xyz) @ Rz(yaw) Ry(pitch) Rx(roll)."""
    r, p, y = rpy
    Rx = wxai_kin._rot((1, 0, 0), r)
    Ry = wxai_kin._rot((0, 1, 0), p)
    Rz = wxai_kin._rot((0, 0, 1), y)
    return make_T(Rz @ Ry @ Rx, xyz)


def doc_X() -> np.ndarray:
    """URDF/CAD 도면값 X (link_6 → camera_depth_optical). bin_picking urdf_fk._build_T_link6_cam 과 같은 사슬."""
    return (_rpy((0.012, 0.0, 0.0), (0.0, 0.0, 0.0))
            @ _rpy((0.02927207801, 0.0, 0.03824951197), (0.0, 0.3490658503988659, 0.0))
            @ _rpy((0.01085, 0.009, 0.021), (0.0, 0.0, 0.0))
            @ _rpy((0.0, 0.0, 0.0), (-math.pi / 2, 0.0, -math.pi / 2)))


# ════════════════════════════════════════════════════════════════════ 보드

@dataclass
class BoardSpec:
    square_mm: float
    marker_mm: float
    squares: tuple = BOARD_SQUARES
    dict_name: str = BOARD_DICT

    @classmethod
    def from_measured(cls, square_mm: float) -> "BoardSpec":
        square_mm = float(square_mm)
        if not (10.0 <= square_mm <= 40.0):   # A4 6x9 보드는 칸 ~25mm. 2026-11-26 칸 개수(54)를 넣은 일 있음
            raise ValueError("칸 크기 %g mm 비정상 — 칸 개수가 아니라 칸 하나 크기(mm): 가로 6칸 길이 ÷ 6 (보통 약 25)" % square_mm)
        return cls(square_mm=square_mm, marker_mm=square_mm * NOMINAL_MARKER_MM / NOMINAL_SQUARE_MM)

    def cv_board(self):
        import cv2
        d = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, self.dict_name))
        return cv2.aruco.CharucoBoard(self.squares, self.square_mm / 1000.0, self.marker_mm / 1000.0, d)

    def corner_points(self) -> np.ndarray:
        """보드 좌표계 안쪽 코너 3D (m), id 순서."""
        return np.asarray(self.cv_board().getChessboardCorners(), dtype=np.float64).reshape(-1, 3)


@dataclass
class Detection:
    ok: bool
    ids: np.ndarray = field(default_factory=lambda: np.zeros(0, int))
    img_pts: np.ndarray = field(default_factory=lambda: np.zeros((0, 2)))
    T_cam_board: Optional[np.ndarray] = None
    reproj_rms_px: float = float("nan")
    reason: str = ""


def detect_board(bgr, K, spec: BoardSpec, dist=None, min_corners: int = 12) -> Detection:
    """ChArUco 코너 검출 → solvePnP → T_cam_board (보드 → 카메라). bgr: OpenCV 컬러 또는 회색."""
    import cv2
    gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY) if bgr.ndim == 3 else bgr
    board = spec.cv_board()
    ch_corners, ch_ids, _mc, _mi = cv2.aruco.CharucoDetector(board).detectBoard(gray)
    n = 0 if ch_ids is None else len(ch_ids)
    if n < min_corners:
        return Detection(ok=False, reason="코너 %d개 < %d" % (n, min_corners))
    obj, img = board.matchImagePoints(ch_corners, ch_ids)
    obj = obj.reshape(-1, 3).astype(np.float64)
    img = img.reshape(-1, 2).astype(np.float64)
    K = np.asarray(K, dtype=np.float64)
    dist = np.zeros(5) if dist is None else np.asarray(dist, dtype=np.float64)
    ok, rvec, tvec = cv2.solvePnP(obj, img, K, dist, flags=cv2.SOLVEPNP_IPPE)
    if not ok:
        return Detection(ok=False, reason="solvePnP 실패")
    rvec, tvec = cv2.solvePnPRefineLM(obj, img, K, dist, rvec, tvec)
    proj, _ = cv2.projectPoints(obj, rvec, tvec, K, dist)
    rms = float(np.sqrt(np.mean(np.sum((proj.reshape(-1, 2) - img) ** 2, axis=1))))
    R, _ = cv2.Rodrigues(rvec)
    return Detection(ok=True, ids=ch_ids.reshape(-1).astype(int), img_pts=img, T_cam_board=make_T(R, tvec),
                     reproj_rms_px=rms)


def intrinsics_K(intr: dict, scale: float = 1.0) -> tuple:
    """session.json 의 intrinsics → (K 3x3, OpenCV 왜곡 5개 k1 k2 p1 p2 k3). scale: 축소 영상이면 그 비율.
    RealSense 'inverse_brown_conrady'(D405 컬러) 계수는 OpenCV 와 방향이 반대 → opencv_dist_from_inverse 로 바꿈."""
    K = np.array([[intr["fx"] * scale, 0.0, intr["ppx"] * scale],
                  [0.0, intr["fy"] * scale, intr["ppy"] * scale],
                  [0.0, 0.0, 1.0]])
    c = [float(v) for v in (intr.get("coeffs") or [0.0] * 5)]
    if "inverse" in str(intr.get("model", "")).lower() and any(c):
        return K, opencv_dist_from_inverse(intr)
    return K, np.asarray(c, dtype=np.float64)


def rs_inverse_undistort(xd, yd, c) -> tuple:
    """librealsense rs2_deproject_pixel_to_point 의 INVERSE_BROWN_CONRADY: 왜곡된 정규좌표 → 펴진 좌표."""
    r2 = xd * xd + yd * yd
    f = 1 + c[0] * r2 + c[1] * r2 * r2 + c[4] * r2 * r2 * r2
    return (xd * f + 2 * c[2] * xd * yd + c[3] * (r2 + 2 * xd * xd),
            yd * f + 2 * c[3] * xd * yd + c[2] * (r2 + 2 * yd * yd))


def opencv_dist_from_inverse(intr: dict) -> np.ndarray:
    """inverse_brown_conrady 계수 → 같은 왜곡을 내는 OpenCV(정방향) 계수. 화면 전체 격자에서 최소자승 맞춤
    (OpenCV 모델은 계수에 대해 선형). 848x480 D405 실측값으로 되돌림 오차 0.05px 안 (tests)."""
    c = [float(v) for v in intr["coeffs"]]
    u, v = np.meshgrid(np.linspace(0, intr["width"], 40), np.linspace(0, intr["height"], 24))
    xd = (u.ravel() - intr["ppx"]) / intr["fx"]
    yd = (v.ravel() - intr["ppy"]) / intr["fy"]
    x, y = rs_inverse_undistort(xd, yd, c)
    r2 = x * x + y * y
    # xd - x = x(k1 r2 + k2 r4 + k3 r6) + 2 p1 x y + p2 (r2 + 2x²) ;  yd - y = y(...) + p1 (r2 + 2y²) + 2 p2 x y
    A = np.vstack([np.c_[x * r2, x * r2 ** 2, 2 * x * y, r2 + 2 * x * x, x * r2 ** 3],
                   np.c_[y * r2, y * r2 ** 2, r2 + 2 * y * y, 2 * x * y, y * r2 ** 3]])
    b = np.r_[xd - x, yd - y]
    k1, k2, p1, p2, k3 = np.linalg.lstsq(A, b, rcond=None)[0]
    return np.array([k1, k2, p1, p2, k3])


# ════════════════════════════════════════════════════════════════════ 자세 만들기

def pose_ok(q, T_base_board, X, K, img_size, corners, d0: Optional[float] = None) -> str:
    """이 관절값으로 가도 되고 보드가 잘 보이는지. 되면 "", 안 되면 이유."""
    if not wxai_kin.reachable(q):
        return "관절 한계"
    board_z = float(T_base_board[2, 3])
    T_l6 = link6_T(q)
    T_cam = T_l6 @ X
    if T_cam[2, 3] < board_z + CAM_ABOVE_BOARD_M:
        return "카메라가 보드에 너무 가까움"
    if T_l6[2, 3] < board_z + LINK6_ABOVE_BOARD_M:
        return "손목이 보드에 너무 가까움"
    if wxai_kin.fk(q)[0][2] < board_z + TOOL_ABOVE_BOARD_M:
        return "손끝이 보드에 너무 가까움"
    p = (np.linalg.inv(T_cam) @ T_base_board @ np.c_[corners, np.ones(len(corners))].T).T[:, :3]
    if np.any(p[:, 2] <= 0.05):
        return "보드가 카메라 뒤"
    dist = float(np.mean(p[:, 2]))
    lo, hi = DIST_RANGE_M
    if d0 is not None:
        lo, hi = max(lo, 0.7 * d0), min(hi, 1.4 * d0)
    if not lo <= dist <= hi:
        return "거리 %.0fmm" % (dist * 1000)
    w, h = img_size
    uv = (K @ (p / p[:, 2:3]).T).T[:, :2]
    inside = np.mean((uv[:, 0] > 30) & (uv[:, 0] < w - 30) & (uv[:, 1] > 30) & (uv[:, 1] < h - 30))
    if inside < MIN_VISIBLE:
        return "보드가 화면 밖"
    return ""


def generate_poses(center, T_base_board, K, img_size, spec: BoardSpec, n: int, X=None, seed: int = 0,
                   tries: int = 4000) -> list:
    """중심 자세 주변을 관절 공간에서 흔들어, 안전하고 보드가 잘 보이며 회전이 서로 많이 다른 자세 n개.
    반환: 중심 다음에 갈 자세 n개 (중심 제외), 이웃끼리 가깝게 줄 세움."""
    X = doc_X() if X is None else X
    center = np.asarray(center, dtype=np.float64)[:6]
    corners = spec.corner_points()
    p0 = (np.linalg.inv(link6_T(center) @ X) @ T_base_board @ np.c_[corners, np.ones(len(corners))].T).T[:, :3]
    d0 = float(np.mean(p0[:, 2]))
    rng = np.random.default_rng(seed)
    cand = []
    for _ in range(tries):
        q = center + rng.uniform(-1, 1, 6) * PERTURB_RAD
        if not pose_ok(q, T_base_board, X, K, img_size, corners, d0):
            cand.append((q, link6_T(q)[:3, :3]))
    if len(cand) < n:
        raise RuntimeError("조건 맞는 자세 %d개 < %d — 보드를 화면 가운데에, 카메라에서 20~35cm 쯤 떨어지게 "
                           "저장 자세를 다시 잡기" % (len(cand), n))
    R0 = link6_T(center)[:3, :3]
    chosen, rots = [], [R0]
    while len(chosen) < n:          # 이미 고른 것들과 회전 차이가 가장 큰 것부터 (회전이 다양해야 X 가 잘 풀림)
        best_i, best_d = -1, -1.0
        for i, (_, R) in enumerate(cand):
            if i in chosen:
                continue
            d = min(rot_angle_deg(Rj.T @ R) for Rj in rots)
            if d > best_d:
                best_i, best_d = i, d
        chosen.append(best_i)
        rots.append(cand[best_i][1])
    poses = [cand[i][0] for i in chosen]
    order, cur, left = [], center, list(range(len(poses)))   # 가까운 것부터 차례로 (이동 짧게)
    while left:
        k = min(left, key=lambda j: float(np.max(np.abs(poses[j] - cur))))
        order.append(poses[k])
        cur = poses[k]
        left.remove(k)
    return order


# ════════════════════════════════════════════════════════════════════ 풀이

@dataclass
class Sample:
    name: str
    joints: np.ndarray
    K: np.ndarray
    dist: np.ndarray
    bgr: Optional[np.ndarray] = None
    det: Optional[Detection] = None


def solve_X(T_base_link6_list, T_cam_board_list, method: str = "TSAI") -> np.ndarray:
    import cv2
    R, t = cv2.calibrateHandEye([T[:3, :3] for T in T_base_link6_list], [T[:3, 3].reshape(3, 1) for T in T_base_link6_list],
                                [T[:3, :3] for T in T_cam_board_list], [T[:3, 3].reshape(3, 1) for T in T_cam_board_list],
                                method=getattr(cv2, "CALIB_HAND_EYE_" + method))
    return make_T(R, t)


def refine_reproj(Tb_list, used, X0, T_base_board0, corners) -> tuple:
    """X 와 보드 위치(베이스 기준)를 같이 다듬어, 모든 사진의 코너 픽셀 오차 합을 최소로 (soft-L1 로 튀는 코너 영향 줄임).
    calibrateHandEye 는 사진마다 따로 구한 보드 자세(PnP)를 쓰는데, 그 자세는 코너 0.2px 잡음에도 거리·기울기가
    흔들려 X 가 ~2mm 틀어진다 (합성 시험). 픽셀에서 직접 맞추면 그 흔들림이 사진끼리 상쇄된다.
    반환 (X, T_base_board, 픽셀 오차 평균)."""
    import cv2
    from scipy.optimize import least_squares

    def unpack(v):
        return (make_T(cv2.Rodrigues(v[0:3])[0], v[3:6]), make_T(cv2.Rodrigues(v[6:9])[0], v[9:12]))

    def pack(X, Tbb):
        return np.r_[cv2.Rodrigues(X[:3, :3])[0].ravel(), X[:3, 3], cv2.Rodrigues(Tbb[:3, :3])[0].ravel(), Tbb[:3, 3]]

    pts_h = np.c_[corners, np.ones(len(corners))]

    def resid(v):
        X, Tbb = unpack(v)
        out = []
        for Tb, s in zip(Tb_list, used):
            p = (np.linalg.inv(Tb @ X) @ Tbb @ pts_h[s.det.ids].T).T[:, :3]
            uv, _ = cv2.projectPoints(p, np.zeros(3), np.zeros(3), s.K, s.dist)
            out.append((uv.reshape(-1, 2) - s.det.img_pts).ravel())
        return np.concatenate(out)

    r = least_squares(resid, pack(X0, T_base_board0), method="trf", loss="soft_l1", f_scale=1.0, x_scale="jac")
    X, Tbb = unpack(r.x)
    err = np.linalg.norm(r.fun.reshape(-1, 2), axis=1)
    return X, Tbb, float(err.mean())


def consistency(Tb_list, Tc_list, X, corners) -> dict:
    """보드는 안 움직였으므로 맞는 X 면 모든 사진의 보드 베이스 좌표가 같다. 평균에서 벗어난 정도(mm)."""
    pts_h = np.c_[corners, np.ones(len(corners))]
    P = np.stack([((Tb @ X @ Tc) @ pts_h.T).T[:, :3] for Tb, Tc in zip(Tb_list, Tc_list)])   # (N, C, 3)
    mean = P.mean(axis=0)
    dev = np.linalg.norm(P - mean, axis=2) * 1000.0
    return {"mean_mm": float(dev.mean()), "max_mm": float(dev.max()),
            "per_sample_mm": [float(v) for v in dev.mean(axis=1)],
            "board_center_base_m": [float(v) for v in mean.mean(axis=0)],
            "_mean_corners": mean}


def reproject(T_base_link6, X, K, dist, pts_base) -> np.ndarray:
    """베이스 좌표 점들을 이 자세의 FK·X 로 사진에 투영 → px."""
    import cv2
    T_cam_base = np.linalg.inv(T_base_link6 @ X)
    p = (T_cam_base @ np.c_[pts_base, np.ones(len(pts_base))].T).T[:, :3]
    uv, _ = cv2.projectPoints(p, np.zeros(3), np.zeros(3), K, dist)
    return uv.reshape(-1, 2)


def run_solve(samples: list, spec: BoardSpec, out_dir: str, max_reproj_px: float = 1.5) -> dict:
    """검출 → 5가지 방법으로 풀기 → 일관성 비교 → handeye_result.json + overlay_sheet.jpg."""
    os.makedirs(out_dir, exist_ok=True)
    used, rejected = [], []
    for s in samples:
        if s.det is None:
            s.det = detect_board(s.bgr, s.K, spec, s.dist)
        if not s.det.ok:
            rejected.append({"name": s.name, "reason": s.det.reason})
        elif s.det.reproj_rms_px > max_reproj_px:
            rejected.append({"name": s.name, "reason": "PnP 재투영 %.2fpx > %g" % (s.det.reproj_rms_px, max_reproj_px)})
        else:
            used.append(s)
    if len(used) < 5:
        raise RuntimeError("쓸 수 있는 사진 %d장 < 5 (%s)" % (len(used), "; ".join(r["name"] + " " + r["reason"] for r in rejected)))
    Tb = [link6_T(s.joints) for s in used]
    Tc = [s.det.T_cam_board for s in used]
    rot_span = max(rot_angle_deg(a[:3, :3].T @ b[:3, :3]) for a in Tb for b in Tb)
    corners = spec.corner_points()
    X_doc = doc_X()
    results = {"DOC": {"X": X_doc, "cons": consistency(Tb, Tc, X_doc, corners)}}
    for m in METHODS:
        try:
            X = solve_X(Tb, Tc, m)
            results[m] = {"X": X, "cons": consistency(Tb, Tc, X, corners)}
        except Exception as e:     # 퇴화 자세 등
            results[m] = {"error": str(e)}
    ok_methods = [m for m in METHODS if "X" in results[m]]
    if not ok_methods:
        raise RuntimeError("모든 방법 실패: %s" % {m: results[m]["error"] for m in METHODS})
    init = min(ok_methods, key=lambda m: results[m]["cons"]["mean_mm"])
    best = init
    try:   # 닫힌 해 중 가장 일관된 것에서 시작해 픽셀 오차로 다듬기 → 최종값
        X0 = results[init]["X"]
        X_r, _Tbb, _px = refine_reproj(Tb, used, X0, Tb[0] @ X0 @ Tc[0], corners)
        results["REPROJ"] = {"X": X_r, "cons": consistency(Tb, Tc, X_r, corners)}
        best = "REPROJ"
    except Exception as e:
        results["REPROJ"] = {"error": str(e)}
    X_best = results[best]["X"]

    def summ(m):
        r = results[m]
        if "X" not in r:
            return {"error": r["error"]}
        return {"consistency_mean_mm": r["cons"]["mean_mm"], "consistency_max_mm": r["cons"]["max_mm"],
                "vs_doc": T_diff(X_doc, r["X"])}

    px = {}
    for tag, m in (("doc", "DOC"), ("best", best)):
        errs = []
        for s, T in zip(used, Tb):
            uv = reproject(T, results[m]["X"], s.K, s.dist, results[m]["cons"]["_mean_corners"])[s.det.ids]
            errs.append(float(np.mean(np.linalg.norm(uv - s.det.img_pts, axis=1))))
        px[tag] = errs
    report = {
        "created": _dt.datetime.now().isoformat(timespec="seconds"),
        "board": {"square_mm": spec.square_mm, "marker_mm": spec.marker_mm, "squares": list(spec.squares),
                  "dict": spec.dict_name},
        "n_samples": len(samples), "n_used": len(used), "rejected": rejected,
        "rotation_span_deg": rot_span,
        "pnp_rms_px": {s.name: s.det.reproj_rms_px for s in used},
        "methods": {m: summ(m) for m in ("DOC",) + METHODS + ("REPROJ",)},
        "best_method": best,
        "refine_init": init,
        "X_best": X_best.tolist(),
        "X_doc": X_doc.tolist(),
        "board_center_base_m": results[best]["cons"]["board_center_base_m"],
        "reproj_px_mean": {"doc": float(np.mean(px["doc"])), "best": float(np.mean(px["best"]))},
        "per_sample": {s.name: {"joints": [float(v) for v in s.joints], "cons_mm_best": c, "px_doc": a, "px_best": b}
                       for s, c, a, b in zip(used, results[best]["cons"]["per_sample_mm"], px["doc"], px["best"])},
    }
    with open(os.path.join(out_dir, "handeye_result.json"), "w", encoding="utf-8") as f:
        json.dump(report, f, ensure_ascii=False, indent=2)
    _overlay_sheet(used, Tb, results["DOC"], results[best], best, out_dir)
    return report


def _overlay_sheet(used, Tb, doc, bst, best, out_dir) -> None:
    """초록 동그라미 = 검출 코너, 빨강 X = 도면값 X 로 되돌려 투영, 파랑 + = 캘리브 X. 맞으면 초록 위에 겹친다."""
    import cv2
    tiles = []
    for s, T in zip(used, Tb):
        img = s.bgr.copy()
        uv_doc = reproject(T, doc["X"], s.K, s.dist, doc["cons"]["_mean_corners"])[s.det.ids]
        uv_best = reproject(T, bst["X"], s.K, s.dist, bst["cons"]["_mean_corners"])[s.det.ids]
        for p in s.det.img_pts:
            cv2.circle(img, tuple(int(round(v)) for v in p), 5, (0, 200, 0), 1)
        for p in uv_doc:
            cv2.drawMarker(img, tuple(int(round(v)) for v in p), (0, 0, 255), cv2.MARKER_TILTED_CROSS, 8, 1)
        for p in uv_best:
            cv2.drawMarker(img, tuple(int(round(v)) for v in p), (255, 120, 0), cv2.MARKER_CROSS, 8, 1)
        e_doc = float(np.mean(np.linalg.norm(uv_doc - s.det.img_pts, axis=1)))
        e_best = float(np.mean(np.linalg.norm(uv_best - s.det.img_pts, axis=1)))
        cv2.rectangle(img, (0, 0), (img.shape[1], 44), (30, 30, 30), -1)
        cv2.putText(img, "%s  corners %d  PnP %.2fpx" % (s.name, len(s.det.ids), s.det.reproj_rms_px), (8, 18),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
        cv2.putText(img, "red DOC %.1fpx   blue %s %.1fpx" % (e_doc, best, e_best), (8, 38),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
        tiles.append(img)
    cols = 4
    while len(tiles) % cols:
        tiles.append(np.zeros_like(tiles[0]))
    cv2.imwrite(os.path.join(out_dir, "overlay_sheet.jpg"),
                np.vstack([np.hstack(tiles[i:i + cols]) for i in range(0, len(tiles), cols)]),
                [cv2.IMWRITE_JPEG_QUALITY, 85])


def summary_line(rep: dict) -> str:
    b = rep["best_method"]
    m = rep["methods"][b]
    return ("%d/%d장 · %s · 보드 일관성 %.2fmm (도면값 %.2fmm) · 재투영 %.1fpx (도면값 %.1fpx) · 도면값과 차이 %.1fmm/%.1f°"
            % (rep["n_used"], rep["n_samples"], b, m["consistency_mean_mm"],
               rep["methods"]["DOC"]["consistency_mean_mm"], rep["reproj_px_mean"]["best"],
               rep["reproj_px_mean"]["doc"], m["vs_doc"]["trans_mm"], m["vs_doc"]["rot_deg"]))


# ════════════════════════════════════════════════════════════════════ 위치 재기 (2026-11-26)
# 사진 1장 + 그때 관절값 + X → 보이는 표적의 로봇 베이스 좌표 (mm).
#   보드(ChArUco): 체스판 바깥 네 귀퉁이 + 중심 + 회전.
#   낱개 마커(같은 사전 DICT_5X5_100, id MARKER_IDS — 보드 마커 0~26 과 안 겹침): 마커마다 중심,
#   3~4개면 그 다각형 중심·회전 (잡는 자리 네 귀퉁이에 id 30→31→32→33 순서로 붙임).
MARKER_IDS = range(30, 34)


def latest_handeye(rec_dir: str) -> tuple:
    """녹화 폴더들 중 가장 최근 보정 결과 (X, 파일 경로). 없으면 (도면값, "")."""
    import glob
    paths = glob.glob(os.path.join(rec_dir, "*", "calib", "handeye_result.json"))
    for p in sorted(paths, key=os.path.getmtime, reverse=True):
        try:
            with open(p, encoding="utf-8") as f:
                return np.asarray(json.load(f)["X_best"], dtype=np.float64), p
        except (OSError, ValueError, KeyError):
            continue
    return doc_X(), ""


def _mm(p) -> list:
    return [round(float(v) * 1000.0, 1) for v in p[:3]]


def _yaw_deg(a, b) -> float:
    """베이스 xy 평면에서 a→b 방향 각도 (x 축 0°, 반시계 +)."""
    return round(math.degrees(math.atan2(b[1] - a[1], b[0] - a[0])), 1)


def measure(bgr, K, dist, joints, X, spec: Optional[BoardSpec] = None, marker_mm: Optional[float] = None) -> dict:
    """보이는 보드·마커의 로봇 베이스 좌표. 반환 {"board": {...}|None, "markers": [...], "group": {...}|None,
    "tip_mm": 지금 손끝, "camera_mm": 카메라 위치}."""
    import cv2
    T_cam = link6_T(joints) @ X
    out = {"board": None, "markers": [], "group": None, "tip_mm": _mm(wxai_kin.fk(joints)[0]),
           "camera_mm": _mm(T_cam[:3, 3])}
    if spec is not None:
        d = detect_board(bgr, K, spec, dist)
        if d.ok:
            sq = spec.square_mm / 1000.0
            W, H = spec.squares[0] * sq, spec.squares[1] * sq
            pts = np.array([[0, 0, 0, 1], [W, 0, 0, 1], [W, H, 0, 1], [0, H, 0, 1], [W / 2, H / 2, 0, 1]])
            P = (T_cam @ d.T_cam_board @ pts.T).T[:, :3]
            out["board"] = {"corners_mm": [_mm(p) for p in P[:4]], "center_mm": _mm(P[4]),
                            "yaw_deg": _yaw_deg(P[0], P[1]), "corners_seen": len(d.ids),
                            "pnp_px": round(d.reproj_rms_px, 2), "dist_mm": round(float(np.linalg.norm(d.T_cam_board[:3, 3])) * 1000, 1)}
    if marker_mm:
        params = cv2.aruco.DetectorParameters()
        params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        det = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, BOARD_DICT)), params)
        gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY) if bgr.ndim == 3 else bgr
        corners, ids, _rej = det.detectMarkers(gray)
        h = marker_mm / 2000.0
        obj = np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], dtype=np.float64)   # IPPE_SQUARE 순서
        for c, i in zip(corners if ids is not None else [], ids.ravel() if ids is not None else []):
            if int(i) not in MARKER_IDS:
                continue
            img = c.reshape(4, 2).astype(np.float64)
            ok, rvec, tvec = cv2.solvePnP(obj, img, K, dist, flags=cv2.SOLVEPNP_IPPE_SQUARE)
            if not ok:
                continue
            p = T_cam @ np.r_[tvec.ravel(), 1.0]
            proj, _ = cv2.projectPoints(obj, rvec, tvec, K, dist)
            out["markers"].append({"id": int(i), "center_mm": _mm(p), "px": [round(float(v), 1) for v in img.mean(axis=0)],
                                   "pnp_px": round(float(np.sqrt(np.mean(np.sum((proj.reshape(-1, 2) - img) ** 2, axis=1)))), 2)})
        out["markers"].sort(key=lambda m: m["id"])
        if len(out["markers"]) >= 3:
            P = np.array([m["center_mm"] for m in out["markers"]])
            first, second = P[0], P[1]
            out["group"] = {"ids": [m["id"] for m in out["markers"]], "center_mm": [round(float(v), 1) for v in P.mean(axis=0)],
                            "yaw_deg": _yaw_deg(first, second),
                            "sides_mm": [round(float(np.linalg.norm(P[k] - P[(k + 1) % len(P)])), 1) for k in range(len(P))]}
    return out


CLICK_NAMES = ("1 왼쪽 위", "2 오른쪽 위", "3 왼쪽 아래", "4 오른쪽 아래")


def pixel_to_base(uv, K, dist, T_base_cam, plane_z_m: float) -> np.ndarray:
    """사진 픽셀 → 카메라 광선이 로봇 베이스 높이 z = plane_z_m 평면과 만나는 점 (m). 마커 없이 위치 재기."""
    import cv2
    n = cv2.undistortPoints(np.asarray(uv, dtype=np.float64).reshape(1, 1, 2), K, dist).reshape(2)
    d = T_base_cam[:3, :3] @ np.array([n[0], n[1], 1.0])
    o = T_base_cam[:3, 3]
    if abs(d[2]) < 1e-6:
        raise ValueError("광선이 작업면과 나란함")
    s = (plane_z_m - o[2]) / d[2]
    if s <= 0:
        raise ValueError("작업면이 카메라 뒤 (높이 z 확인)")
    return o + s * d


def measure_clicks(points_uv, K, dist, joints, X, plane_z_mm: float) -> dict:
    """사각형 모서리 4곳 클릭 (1 왼위, 2 오른위, 3 왼아래, 4 오른아래) → 로봇 좌표 mm, 중심, 회전(1→2), 변 길이."""
    if len(points_uv) != 4:
        raise ValueError("모서리 4곳을 1 왼쪽 위, 2 오른쪽 위, 3 왼쪽 아래, 4 오른쪽 아래 순서로")
    T = link6_T(joints) @ X
    P = np.array([pixel_to_base(p, K, dist, T, plane_z_mm / 1000.0) for p in points_uv]) * 1000.0
    ring = (0, 1, 3, 2)                               # 1→2→4→3 한 바퀴
    sides = {"1-2 (위)": P[1] - P[0], "2-4 (오른쪽)": P[3] - P[1], "4-3 (아래)": P[2] - P[3], "3-1 (왼쪽)": P[0] - P[2]}
    d1, d2 = np.linalg.norm(P[3] - P[0]), np.linalg.norm(P[2] - P[1])
    return {"plane_z_mm": round(float(plane_z_mm), 1), "points_px": [[round(float(v), 1) for v in p] for p in points_uv],
            "corners_mm": [[round(float(v), 1) for v in p] for p in P],
            "center_mm": [round(float(v), 1) for v in P.mean(axis=0)],
            "yaw_deg": _yaw_deg(P[0], P[1]),
            "sides_mm": {k: round(float(np.linalg.norm(v)), 1) for k, v in sides.items()},
            "diagonals_mm": [round(float(d1), 1), round(float(d2), 1)],
            "ring": list(ring), "tip_mm": _mm(wxai_kin.fk(joints)[0]), "camera_mm": _mm(T[:3, 3])}


def clicks_text(c: dict) -> str:
    f = lambda p: "(%.1f, %.1f, %.1f)" % tuple(p)   # noqa: E731
    lines = ["%s %s mm" % (n, f(p)) for n, p in zip(CLICK_NAMES, c["corners_mm"])]
    lines.append("중심 %s mm · 회전(1→2) %.1f° · 작업면 z %.1fmm" % (f(c["center_mm"]), c["yaw_deg"], c["plane_z_mm"]))
    lines.append("변 " + " · ".join("%s %.1f" % kv for kv in c["sides_mm"].items()) +
                 " · 대각선 %.1f/%.1f mm" % tuple(c["diagonals_mm"]))
    return "\n".join(lines)


def draw_clicks(bgr, c: dict):
    import cv2
    img = bgr.copy()
    pts = [tuple(int(round(v)) for v in p) for p in c["points_px"]]
    cv2.polylines(img, [np.array([pts[i] for i in c["ring"]], np.int32)], True, (0, 255, 255), 2)
    for k, (p, q) in enumerate(zip(pts, c["corners_mm"])):
        cv2.circle(img, p, 5, (0, 0, 255), -1)
        cv2.putText(img, "%d (%.0f,%.0f,%.0f)" % (k + 1, *q), (p[0] + 6, p[1] - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                    (0, 255, 255), 1)
    return img


def measure_text(m: dict) -> str:
    """화면에 보일 몇 줄."""
    f = lambda p: "(%.1f, %.1f, %.1f)" % tuple(p)   # noqa: E731
    lines = []
    b = m.get("board")
    if b:
        lines.append("보드 중심 %s mm · 회전 %.1f° · 코너 %d개 · 거리 %.0fmm" % (f(b["center_mm"]), b["yaw_deg"],
                                                                         b["corners_seen"], b["dist_mm"]))
        lines.append("  귀퉁이 " + " / ".join(f(p) for p in b["corners_mm"]))
    for mk in m.get("markers") or []:
        lines.append("마커 %d 중심 %s mm" % (mk["id"], f(mk["center_mm"])))
    g = m.get("group")
    if g:
        lines.append("마커 %s 중심 %s mm · 회전 %.1f° · 변 %s mm" % (
            ",".join(map(str, g["ids"])), f(g["center_mm"]), g["yaw_deg"], "/".join("%.0f" % v for v in g["sides_mm"])))
    if not lines:
        lines.append("보드·마커(id %d~%d)가 안 보임" % (MARKER_IDS[0], MARKER_IDS[-1]))
    lines.append("손끝 지금 %s mm · 카메라 %s mm" % (f(m["tip_mm"]), f(m["camera_mm"])))
    return "\n".join(lines)


def draw_measure(bgr, K, dist, joints, X, m: dict):
    """결과를 사진 위에: 보드 귀퉁이·중심, 마커 중심, 숫자."""
    import cv2
    img = bgr.copy()
    T_cam_base = np.linalg.inv(link6_T(joints) @ X)

    def px(p_mm):
        p = T_cam_base @ np.r_[np.asarray(p_mm) / 1000.0, 1.0]
        uv, _ = cv2.projectPoints(p[:3].reshape(1, 3), np.zeros(3), np.zeros(3), K, dist)
        return tuple(int(round(v)) for v in uv.ravel())

    b = m.get("board")
    if b:
        cs = [px(p) for p in b["corners_mm"]]
        cv2.polylines(img, [np.array(cs, np.int32)], True, (0, 255, 255), 2)
        for k, (c, p) in enumerate(zip(cs, b["corners_mm"])):
            cv2.circle(img, c, 5, (0, 255, 255), -1)
            cv2.putText(img, "%d (%.0f,%.0f,%.0f)" % (k + 1, *p), (c[0] + 6, c[1] - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 255), 1)
        c = px(b["center_mm"])
        cv2.drawMarker(img, c, (0, 0, 255), cv2.MARKER_CROSS, 18, 2)
    for mk in m.get("markers") or []:
        c = tuple(int(round(v)) for v in mk["px"])
        cv2.drawMarker(img, c, (255, 0, 255), cv2.MARKER_CROSS, 16, 2)
        cv2.putText(img, "%d (%.0f,%.0f,%.0f)" % (mk["id"], *mk["center_mm"]), (c[0] + 6, c[1] + 14),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 0, 255), 1)
    g = m.get("group")
    if g:
        cv2.drawMarker(img, px(g["center_mm"]), (0, 0, 255), cv2.MARKER_TILTED_CROSS, 18, 2)
    return img


def save_sample(out_dir: str, name: str, bgr, joints, K, dist, extra: dict | None = None) -> None:
    import cv2
    os.makedirs(out_dir, exist_ok=True)
    cv2.imwrite(os.path.join(out_dir, name + ".png"), bgr)
    meta = {"joints": [float(v) for v in list(joints)[:6]], "K": np.asarray(K).tolist(),
            "dist": np.asarray(dist).tolist()}
    meta.update(extra or {})
    with open(os.path.join(out_dir, name + ".json"), "w", encoding="utf-8") as f:
        json.dump(meta, f, indent=2)


def load_samples(folder: str) -> list:
    import cv2
    out = []
    for fn in sorted(os.listdir(folder)):
        if not (fn.startswith("sample_") and fn.endswith(".json")):
            continue
        with open(os.path.join(folder, fn), encoding="utf-8") as f:
            meta = json.load(f)
        bgr = cv2.imread(os.path.join(folder, fn[:-5] + ".png"))
        if bgr is not None:
            out.append(Sample(name=fn[:-5], joints=np.asarray(meta["joints"], dtype=np.float64),
                              K=np.asarray(meta["K"], dtype=np.float64),
                              dist=np.asarray(meta.get("dist") or [0.0] * 5, dtype=np.float64), bgr=bgr))
    return out


def main(argv=None) -> None:
    """다시 계산만: python handeye.py <calib 폴더> --square-mm 24.96"""
    import argparse
    ap = argparse.ArgumentParser(description=main.__doc__)
    ap.add_argument("folder")
    ap.add_argument("--square-mm", type=float, required=True)
    ap.add_argument("--max-reproj-px", type=float, default=1.5)
    a = ap.parse_args(argv)
    rep = run_solve(load_samples(a.folder), BoardSpec.from_measured(a.square_mm), a.folder, a.max_reproj_px)
    print(summary_line(rep))
    for r in rep["rejected"]:
        print("  제외 %s: %s" % (r["name"], r["reason"]))
    for m, d in rep["methods"].items():
        print("  %-10s %s" % (m, d.get("error") or "일관성 %.2f/%.2fmm  도면값 대비 %.2fmm %.2f°" % (
            d["consistency_mean_mm"], d["consistency_max_mm"], d["vs_doc"]["trans_mm"], d["vs_doc"]["rot_deg"])))


if __name__ == "__main__":
    main()
