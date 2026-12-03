"""handeye.py — 도면값 X·FK 사슬, 보드 검출, 자세 만들기 안전 조건, 합성 데이터로 X 되찾기."""
from __future__ import annotations

import math
import os
import sys

import numpy as np
import pytest

APP = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(APP, "backend"), os.path.join(APP, "robot")]

import handeye as he  # noqa: E402
import wxai_kin  # noqa: E402

cv2 = pytest.importorskip("cv2")

# 009 팔(.104) 저장 자세 앵커 G2 (2026-11-19, 카메라가 아래 판을 봄)
Q_CENTER = np.array([-0.22068, 1.11639, 0.64984, -1.06451, 0.00744, -0.12837])
# D405 848x480 컬러 쯤 되는 내부값
K = np.array([[430.0, 0.0, 424.0], [0.0, 430.0, 240.0], [0.0, 0.0, 1.0]])
SIZE = (848, 480)


def _T(R, t):
    return he.make_T(R, t)


def test_doc_X_matches_urdf_chain():
    """bin_picking urdf_fk._build_T_link6_cam 과 같은 값 (scipy 로 따로 계산해 비교)."""
    from scipy.spatial.transform import Rotation

    def fixed(xyz, rpy):
        return _T(Rotation.from_euler("xyz", rpy).as_matrix(), xyz)

    ref = (fixed((0.012, 0, 0), (0, 0, 0)) @ fixed((0.02927207801, 0, 0.03824951197), (0, 0.3490658503988659, 0))
           @ fixed((0.01085, 0.009, 0.021), (0, 0, 0)) @ fixed((0, 0, 0), (-math.pi / 2, 0, -math.pi / 2)))
    assert np.allclose(he.doc_X(), ref, atol=1e-12)


def test_link6_plus_tool_is_wxai_kin_fk():
    for q in (Q_CENTER, np.zeros(6), np.array([0.3, 1.0, 0.8, -0.5, 0.4, 1.2])):
        T = he.link6_T(q)
        p, R = wxai_kin.fk(q)
        assert np.allclose(T[:3, :3], R)
        assert np.allclose(T[:3, 3] + R @ np.array(wxai_kin.TOOL_M), p)


def _board_under_camera(q, X, spec, dist_m=0.28):
    """카메라 광축 dist_m 앞에 보드를 카메라와 마주 보게 놓은 T_base_board (보드 가운데가 화면 가운데)."""
    T_cam = he.link6_T(q) @ X
    c = spec.corner_points()
    mid = (c.min(axis=0) + c.max(axis=0)) / 2
    # OpenCV 보드 규약: 보드를 정면으로 보면 보드 축 = 카메라 축 (x 오른쪽, y 아래, z 안쪽). 뒤집으면 거울상이라 인식 안 됨
    T_cam_board = _T(np.eye(3), np.array([0, 0, dist_m]) - mid)
    return T_cam @ T_cam_board


def test_generate_poses_safe_and_varied():
    spec = he.BoardSpec.from_measured(25.0)
    X = he.doc_X()
    Tbb = _board_under_camera(Q_CENTER, X, spec)
    poses = he.generate_poses(Q_CENTER, Tbb, K, SIZE, spec, 20)
    assert len(poses) == 20
    corners = spec.corner_points()
    for q in poses:
        assert he.pose_ok(q, Tbb, X, K, SIZE, corners) == ""
        assert np.all(np.abs(q - Q_CENTER) <= he.PERTURB_RAD + 1e-9)
    Rs = [he.link6_T(q)[:3, :3] for q in poses]
    span = max(he.rot_angle_deg(a.T @ b) for a in Rs for b in Rs)
    assert span > 25.0          # 회전이 충분히 다양해야 X 가 풀림


def test_pose_ok_rejects_tool_into_board():
    spec = he.BoardSpec.from_measured(25.0)
    X = he.doc_X()
    Tbb = _board_under_camera(Q_CENTER, X, spec, dist_m=0.10)   # 보드를 카메라 바로 앞 10cm
    assert he.pose_ok(Q_CENTER, Tbb, X, K, SIZE, spec.corner_points()) != ""


def test_detect_board_on_rendered_image():
    spec = he.BoardSpec.from_measured(25.0)
    img = spec.cv_board().generateImage((600, 900), marginSize=40)
    det = he.detect_board(cv2.cvtColor(img, cv2.COLOR_GRAY2BGR), K, spec)
    assert det.ok and len(det.ids) == 40 and det.reproj_rms_px < 0.5


def test_run_solve_recovers_X(tmp_path):
    """참 X = 도면값에서 6mm·3° 틀어진 값. 관절·검출에 잡음을 넣어도 1.5mm·0.3° 안으로 되찾고 (다듬기 없으면 ~2mm), 도면값보다 일관성이 좋다."""
    rng = np.random.default_rng(1)
    spec = he.BoardSpec.from_measured(24.96)
    dR = cv2.Rodrigues(np.radians([2.0, -1.5, 1.5]))[0]
    X_true = he.doc_X() @ _T(dR, [0.004, -0.003, 0.003])
    Tbb = _board_under_camera(Q_CENTER, X_true, spec)
    poses = [Q_CENTER] + he.generate_poses(Q_CENTER, Tbb, K, SIZE, spec, 20, X=X_true)
    corners = spec.corner_points()
    samples = []
    for k, q in enumerate(poses):
        T_cb = np.linalg.inv(he.link6_T(q) @ X_true) @ Tbb
        p = (T_cb @ np.c_[corners, np.ones(len(corners))].T).T[:, :3]
        uv = (K @ (p / p[:, 2:3]).T).T[:, :2] + rng.normal(0, 0.2, (len(p), 2))
        ok, rvec, tvec = cv2.solvePnP(corners, uv, K, np.zeros(5), flags=cv2.SOLVEPNP_IPPE)
        R, _ = cv2.Rodrigues(rvec)
        det = he.Detection(ok=True, ids=np.arange(len(corners)), img_pts=uv, T_cam_board=_T(R, tvec), reproj_rms_px=0.2)
        q_read = q + rng.normal(0, 0.0005, 6)          # 관절 읽기 잡음 ~0.03°
        samples.append(he.Sample(name="sample_%02d" % k, joints=q_read, K=K, dist=np.zeros(5),
                                 bgr=np.zeros((SIZE[1], SIZE[0], 3), np.uint8), det=det))
    rep = he.run_solve(samples, spec, str(tmp_path))
    d = he.T_diff(X_true, np.array(rep["X_best"]))
    assert rep["best_method"] == "REPROJ"
    assert d["trans_mm"] < 1.5 and d["rot_deg"] < 0.3
    m = rep["methods"]
    assert m[rep["best_method"]]["consistency_mean_mm"] < m["DOC"]["consistency_mean_mm"]
    assert rep["reproj_px_mean"]["best"] < rep["reproj_px_mean"]["doc"]
    assert (tmp_path / "handeye_result.json").exists() and (tmp_path / "overlay_sheet.jpg").exists()
    assert "도면값" in he.summary_line(rep)


def test_save_load_samples_roundtrip(tmp_path):
    img = np.full((48, 64, 3), 7, np.uint8)
    he.save_sample(str(tmp_path), "sample_03", img, Q_CENTER.tolist() + [0.01], K, [0.1, 0, 0, 0, 0], {"frame": 5})
    s = he.load_samples(str(tmp_path))
    assert len(s) == 1 and s[0].name == "sample_03" and np.allclose(s[0].joints, Q_CENTER)
    assert np.allclose(s[0].K, K) and s[0].dist[0] == pytest.approx(0.1) and s[0].bgr.shape == img.shape


def test_intrinsics_K_scale():
    intr = {"width": 848, "height": 480, "fx": 430.0, "fy": 431.0, "ppx": 424.0, "ppy": 240.0, "model": "brown_conrady",
            "coeffs": [0.1, 0, 0, 0, 0]}
    Kh, dist = he.intrinsics_K(intr, 0.5)
    assert Kh[0, 0] == 215.0 and Kh[1, 2] == 120.0 and dist[0] == 0.1


def test_board_spec_rejects_bad_size():
    with pytest.raises(ValueError):
        he.BoardSpec.from_measured(250)
    with pytest.raises(ValueError):
        he.BoardSpec.from_measured(54)      # 칸 개수를 넣은 경우


# 009 D405 실측 (2026-11-26 session.json)
INTR_009 = {"width": 848, "height": 480, "fx": 434.25860595703125, "fy": 433.6434631347656,
            "ppx": 420.9972229003906, "ppy": 238.14630126953125, "model": "distortion.inverse_brown_conrady",
            "coeffs": [-0.05445892736315727, 0.061699364334344864, 0.0003764174471143633,
                       0.0003084186464548111, -0.020979274064302444]}


def test_inverse_brown_conrady_to_opencv():
    """RealSense 로 편 점을 OpenCV 계수로 다시 왜곡하면 원래 픽셀로 돌아와야 한다 (0.05px 안)."""
    K, dist = he.intrinsics_K(INTR_009)
    assert dist[0] > 0 > INTR_009["coeffs"][0]          # 방향이 반대라 부호가 뒤집힘
    u, v = np.meshgrid(np.linspace(5, 843, 30), np.linspace(5, 475, 18))
    u, v = u.ravel(), v.ravel()
    x, y = he.rs_inverse_undistort((u - K[0, 2]) / K[0, 0], (v - K[1, 2]) / K[1, 1], INTR_009["coeffs"])
    uv, _ = cv2.projectPoints(np.c_[x, y, np.ones_like(x)], np.zeros(3), np.zeros(3), K, dist)
    err = np.linalg.norm(uv.reshape(-1, 2) - np.c_[u, v], axis=1)
    assert err.max() < 0.05
    # 그냥 넣었으면 가장자리에서 몇 px 틀림
    uv2, _ = cv2.projectPoints(np.c_[x, y, np.ones_like(x)], np.zeros(3), np.zeros(3), K, np.array(INTR_009["coeffs"]))
    assert np.linalg.norm(uv2.reshape(-1, 2) - np.c_[u, v], axis=1).max() > 2.0


# ── 위치 재기: 보드·마커를 카메라 화면에 원근으로 합성 → 잰 로봇 좌표가 정답과 맞는지 ──────────────

def _plane_H(T_cam_plane):
    """평면(z=0) 좌표 (m) → 픽셀 호모그래피."""
    return K @ np.c_[T_cam_plane[:3, 0], T_cam_plane[:3, 1], T_cam_plane[:3, 3]]


def _render_board(spec, T_cam_board):
    flat = spec.cv_board().generateImage((600, 900), marginSize=0)
    det = he.detect_board(cv2.cvtColor(flat, cv2.COLOR_GRAY2BGR), np.eye(3), spec)   # 평평한 그림의 코너 픽셀
    obj = spec.corner_points()[det.ids][:, :2]
    H_flat, _ = cv2.findHomography(det.img_pts, obj)
    canvas = cv2.warpPerspective(flat, _plane_H(T_cam_board) @ H_flat, SIZE, borderValue=150)
    return cv2.cvtColor(canvas, cv2.COLOR_GRAY2BGR)


def test_measure_board_center_and_corners():
    spec = he.BoardSpec.from_measured(25.0)
    X = he.doc_X()
    Tbb = _board_under_camera(Q_CENTER, X, spec, dist_m=0.40)        # 멀리 둬서 보드 전체가 보이게
    T_cb = np.linalg.inv(he.link6_T(Q_CENTER) @ X) @ Tbb
    img = _render_board(spec, T_cb)
    m = he.measure(img, K, np.zeros(5), Q_CENTER, X, spec=spec)
    assert m["board"] is not None and m["board"]["corners_seen"] >= 30
    true_c = (Tbb @ np.array([0.075, 0.1125, 0, 1]))[:3] * 1000
    assert np.linalg.norm(np.array(m["board"]["center_mm"]) - true_c) < 2.0
    cs = np.array(m["board"]["corners_mm"])
    assert abs(np.linalg.norm(cs[1] - cs[0]) - 150) < 1.5 and abs(np.linalg.norm(cs[3] - cs[0]) - 225) < 1.5
    assert np.allclose(m["tip_mm"], np.array(wxai_kin.fk(Q_CENTER)[0]) * 1000, atol=0.1)
    assert "보드 중심" in he.measure_text(m)
    assert he.draw_measure(img, K, np.zeros(5), Q_CENTER, X, m).shape == img.shape


def test_measure_four_markers():
    """id 30~33 마커 4개(한 변 30mm)를 평면 위 네 귀퉁이에 → 마커 중심·네 점 중심 2mm 안."""
    X = he.doc_X()
    spec = he.BoardSpec.from_measured(25.0)
    Tbb = _board_under_camera(Q_CENTER, X, spec, dist_m=0.30)
    T_cb = np.linalg.inv(he.link6_T(Q_CENTER) @ X) @ Tbb
    d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_5X5_100)
    S, mm = 200, 0.030
    canvas = np.full((SIZE[1], SIZE[0]), 200, np.uint8)
    centers = {30: (0.02, 0.03), 31: (0.13, 0.03), 32: (0.13, 0.19), 33: (0.02, 0.19)}
    for i, (cx, cy) in centers.items():
        mk = cv2.aruco.generateImageMarker(d, i, S)
        # 마커 그림 픽셀 → 평면 (평면 축 = 카메라 축, 그림 아래쪽이 평면 +y)
        A = np.array([[mm / S, 0, cx - mm / 2], [0, mm / S, cy - mm / 2], [0, 0, 1]])
        warped = cv2.warpPerspective(mk, _plane_H(T_cb) @ A, SIZE, borderValue=255)
        mask = cv2.warpPerspective(np.full_like(mk, 255), _plane_H(T_cb) @ A, SIZE)
        canvas[mask > 0] = warped[mask > 0]
    m = he.measure(cv2.cvtColor(canvas, cv2.COLOR_GRAY2BGR), K, np.zeros(5), Q_CENTER, X, marker_mm=30.0)
    assert [x["id"] for x in m["markers"]] == [30, 31, 32, 33]
    for x in m["markers"]:
        true_c = (Tbb @ np.array([*centers[x["id"]], 0, 1]))[:3] * 1000
        assert np.linalg.norm(np.array(x["center_mm"]) - true_c) < 2.0
    true_g = (Tbb @ np.array([0.075, 0.11, 0, 1]))[:3] * 1000
    assert np.linalg.norm(np.array(m["group"]["center_mm"]) - true_g) < 2.0   # 낱개 마커는 깊이가 1~2mm 흔들림
    assert abs(m["group"]["sides_mm"][0] - 110) < 1.5 and abs(m["group"]["sides_mm"][1] - 160) < 1.5


def test_latest_handeye_picks_newest(tmp_path):
    X, p = he.latest_handeye(str(tmp_path))
    assert p == "" and np.allclose(X, he.doc_X())
    for k, name in enumerate(("20261126_100000", "20261126_110000")):
        d = tmp_path / name / "calib"
        d.mkdir(parents=True)
        (d / "handeye_result.json").write_text('{"X_best": %s}' % (np.eye(4) * (k + 1)).tolist())
        os.utime(d / "handeye_result.json", (1000 + k, 1000 + k))
    X, p = he.latest_handeye(str(tmp_path))
    assert "110000" in p and X[0, 0] == 2.0


def test_measure_clicks_recovers_plane_points():
    """작업면(z=-20mm) 위 직사각형 네 점을 사진에 투영 → 클릭 픽셀로 되돌린 로봇 좌표가 0.1mm 안 (왜곡 포함)."""
    X = he.doc_X()
    T = he.link6_T(Q_CENTER) @ X
    # 카메라 광축이 작업면과 만나는 점 주변에 60x40mm 사각형 (1 왼위, 2 오른위, 3 왼아래, 4 오른아래 — 순서만 맞으면 됨)
    o, d = T[:3, 3], T[:3, 2]
    c0 = o + d * ((-0.020 - o[2]) / d[2])
    P = np.array([c0 + [-0.03, 0.02, 0], c0 + [0.03, 0.02, 0], c0 + [-0.03, -0.02, 0], c0 + [0.03, -0.02, 0]])
    K9, dist9 = he.intrinsics_K(INTR_009)
    pc = (np.linalg.inv(T) @ np.c_[P, np.ones(4)].T).T[:, :3]
    uv, _ = cv2.projectPoints(pc, np.zeros(3), np.zeros(3), K9, dist9)
    c = he.measure_clicks(uv.reshape(-1, 2).tolist(), K9, dist9, Q_CENTER, X, -20.0)
    assert np.abs(np.array(c["corners_mm"]) - P * 1000).max() < 0.1
    assert abs(c["sides_mm"]["1-2 (위)"] - 60) < 0.1 and abs(c["sides_mm"]["2-4 (오른쪽)"] - 40) < 0.1
    assert abs(c["yaw_deg"]) < 0.1 and np.allclose(c["center_mm"], c0 * 1000, atol=0.1)
    assert "중심" in he.clicks_text(c)
    with pytest.raises(ValueError):
        he.measure_clicks(uv.reshape(-1, 2).tolist()[:3], K9, dist9, Q_CENTER, X, -20.0)
