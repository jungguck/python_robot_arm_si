# 009 앵커 자동 잡기 — 공통: 팔 API, D405 촬영, 좌표 변환, 손끝 보정.
# 팔(:8421)과 측정 앱(:8420)이 떠 있어야 한다. 카메라는 녹화·화면 확인이 꺼져 있어야 열린다.
import json, math, os, subprocess, sys, time, urllib.request
import numpy as np
import cv2

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "robot"))
import wxai_kin, handeye  # noqa: E402

ARM = "http://127.0.0.1:8421"
CAM_PY = os.path.join(HERE, "..", "cam_python.sh")
DATA = os.path.expanduser("~/anchor_auto_data")
CALIB = os.path.join(HERE, "tip_calib.json")
X_PATH = os.path.expanduser("~/wxai_record_data/20261126_110858/calib/handeye_result.json")

HOME = [0.0, math.pi / 3, math.pi / 6, math.pi / 5, 0.0, 0.0]
# 위에서 통 전체를 보는 자세 (카메라 높이 약 26cm)
SURVEY = [-1.54364, 0.91306, 0.88674, -1.05764, -0.01392, -0.00324]
# 12-02 try7 넣기 시작 자세 (IK 시드)
SEED_LOW = [math.radians(v) for v in (-68.4, 104.1, 7.0, 60.8, 27.9, 17.8)]


# ── 팔 ─────────────────────────────────────────────────────────────────
def call(m, p, b=None, timeout=30):
    r = urllib.request.Request(ARM + p, data=None if b is None else json.dumps(b).encode(), method=m,
                               headers={"Content-Type": "application/json"})
    try:
        return json.loads(urllib.request.urlopen(r, timeout=timeout).read())
    except urllib.error.HTTPError as e:
        raise RuntimeError("%s %s → %s %s" % (m, p, e.code, e.read().decode("utf-8", "replace")[:300]))


def status():
    return call("GET", "/status")


def ensure_connected():
    st = status()
    if not st.get("connected"):
        call("POST", "/connect", {"ip": "192.168.1.104"}, timeout=60)
        st = status()
        if not st.get("connected"):
            raise RuntimeError("팔 연결 실패: %s" % st.get("msg"))
    return st


def wait_done():
    time.sleep(0.3)
    for _ in range(900):
        s = status()
        if not s.get("busy"):
            return s
        time.sleep(0.1)
    raise RuntimeError("이동이 안 끝남")


def move(q, label, tol_deg=3.0):
    for i in range(10):                                    # 앞 동작이 아직 끝나지 않았으면 기다렸다 다시 (164433)
        try:
            call("POST", "/move", {"joints": [float(v) for v in q], "label": label})
            break
        except RuntimeError as e:
            if "움직이는 중" not in str(e) or i == 9:
                raise
            time.sleep(0.5)
    s = wait_done()
    err = max(abs(a - b) for a, b in zip(s["joints"][:6], q))
    log("move %s err %.2f°" % (label, math.degrees(err)))
    if math.degrees(err) > tol_deg:
        raise RuntimeError("%s: 목표에 못 옴 (%.1f°)" % (label, math.degrees(err)))
    return s


def tip():
    q = status()["joints"]
    return wxai_kin.fk(q[:6])[0] * 1000, q


def lin(d):
    """손끝 직선 이동 mm (축마다 100mm 넘으면 나눔)."""
    d = np.asarray(d, float)
    if np.linalg.norm(d) < 0.3:
        return
    n = int(math.ceil(np.abs(d).max() / 90.0))
    for _ in range(n):
        s = d / n
        call("POST", "/linear", {"dx_mm": float(s[0]), "dy_mm": float(s[1]), "dz_mm": float(s[2])})
        wait_done()
        time.sleep(0.3)


def lin_to(p):
    a, _ = tip()
    lin(np.asarray(p, float) - a)


def lin_safe(d, tol=8.0, label="이동"):
    """접근·보기용 직선 이동: 끝에서 목표와 tol 넘게 차이 나면 '닿음' → 20mm 들고 멈춤.
    (12-03 14:43 보기 자세에서 20mm 내리다 37mm 못 내려감 = 닿음. 매니퓰레이터 지지대 보호)"""
    a, _ = tip()
    goal = a + np.asarray(d, float)
    lin(d)
    b, _ = tip()
    err = float(np.linalg.norm(b - goal))
    if err > tol:
        try:
            lin([0, 0, 20])
        except Exception:
            pass
        raise RuntimeError("%s 중 닿음/막힘 (목표와 %.1fmm) — 20mm 들고 멈춤" % (label, err))
    return b


def anchor_profile():
    """앵커용 손가락 닫힘(영점) 사용 — 볼트용이면 끝까지 안 닫힘."""
    st = status()
    if st["grip"].get("profile") != "anchor":
        call("POST", "/grip_profile", {"name": "anchor"})


def grip(open_):
    for k in range(5):                                   # 직선 이동 직후엔 '움직이는 중' 으로 거절될 수 있음 → 기다렸다 다시
        try:
            call("POST", "/grip", {"open": bool(open_)})
            break
        except RuntimeError as e:
            if "움직이는 중" not in str(e) or k == 4:
                raise
            time.sleep(float(status().get("busy_left") or 0.5) + 0.3)
    wait_done()
    time.sleep(1.2)
    st = status()
    return float(st["joints"][6]), float((st.get("ext_efforts") or [0] * 7)[6])


# ── 자세(R) 만들기 ────────────────────────────────────────────────────────
def R_of(az_deg, pitch_deg, y_ref=None):
    """손가락 방향 x = 방위 az, 아래로 pitch. 손가락 쌍(y)은 수평. y 부호는 y_ref 쪽."""
    a, p = math.radians(az_deg), math.radians(pitch_deg)
    x = np.array([math.cos(a) * math.cos(p), math.sin(a) * math.cos(p), -math.sin(p)])
    y = np.cross([0, 0, 1.0], x)
    y /= np.linalg.norm(y)
    if y_ref is not None and y @ y_ref < 0:
        y = -y
    return np.c_[x, y, np.cross(x, y)], x


def ik_pose(p_mm, az, pitch, seeds=()):
    """두 y 부호 모두 풀어 보고 시드와 가까운 해. (q, pos_err_mm, ori_err_deg)"""
    best = None
    for sgn in (1, -1):
        R, _ = R_of(az, pitch)
        R = R.copy()
        R[:, 1] *= sgn
        R[:, 2] *= sgn
        for s in list(seeds) + [SEED_LOW]:
            q, ep, eo = wxai_kin.ik(np.asarray(p_mm) / 1000, R, s, seeds=[SEED_LOW])
            # J1(어깨)이 거의 0° 면 특이점 근처 — 직선 이동이 처지거나 거절됨 (12-03 14:43, J1 0.1°)
            ok = ep < 0.5 and eo < 0.3 and wxai_kin.reachable(q) and q[1] > math.radians(15)
            cost = float(np.abs(np.asarray(q) - np.asarray(s)).sum()) + (0 if ok else 1e6)
            if best is None or cost < best[0]:
                best = (cost, [float(v) for v in q], ep, eo, ok)
    return best[1], best[2], best[3], best[4]


# ── 카메라 ───────────────────────────────────────────────────────────────
def grab(out_npz, n=9):
    """D405 컬러 + 깊이(컬러 정렬, 중앙값). 팔이 멈춘 상태에서 부른다."""
    r = subprocess.run(["bash", CAM_PY, os.path.join(HERE, "rs_grab.py"), out_npz, str(n)],
                       capture_output=True, text=True, timeout=60)
    if r.returncode != 0:
        raise RuntimeError("카메라 실패 (녹화·화면 확인 중이면 정지): " + r.stderr.strip()[-300:])
    z = np.load(out_npz)
    return z["color"], z["depth"], json.loads(str(z["intr"]))


def X_raw():
    return np.array(json.load(open(X_PATH))["X_best"])


def X_cal():
    """손끝 보정한 X (없으면 X_best)."""
    if os.path.exists(CALIB):
        return np.array(json.load(open(CALIB))["X"])
    return X_raw()


def cam_T(q, X=None):
    return handeye.link6_T(q[:6]) @ (X_cal() if X is None else X)


def cloud(depth, intr, T):
    """깊이(m) → 베이스 좌표 mm (H,W,3), 카메라 좌표 mm (H,W,3)."""
    K, dist = handeye.intrinsics_K(intr)
    H, W = depth.shape
    uu, vv = np.meshgrid(np.arange(W), np.arange(H))
    n = cv2.undistortPoints(np.stack([uu.ravel(), vv.ravel()], 1).astype(np.float64).reshape(-1, 1, 2),
                            K, dist).reshape(-1, 2)
    d = depth.ravel().astype(np.float64)
    C = np.c_[n * d[:, None], d]
    B = (T[:3, :3] @ C.T).T + T[:3, 3]
    return (B * 1000).reshape(H, W, 3), (C * 1000).reshape(H, W, 3)


def project(P_mm, intr, T):
    K, dist = handeye.intrinsics_K(intr)
    Tc = np.linalg.inv(T)
    P = np.atleast_2d(np.asarray(P_mm, float)) / 1000
    pc = (Tc[:3, :3] @ P.T).T + Tc[:3, 3]
    return cv2.projectPoints(pc.reshape(-1, 1, 3), np.zeros(3), np.zeros(3), K, dist)[0].reshape(-1, 2)


def find_fingertip(depth, near_m=0.2):
    """닫은 손가락 끝 픽셀: 화면 아래 가운데에서 위로 올라가며 '가까운(손가락) 영역'이 끝나는 줄."""
    H, W = depth.shape
    d = np.where(np.isfinite(depth), depth, 9.0)
    near = (d < near_m) & (d > 0.05)
    tops = []
    for u in range(380, 540):                    # 위에서 내려오며 처음 '가까운 8줄'이 시작되는 곳
        for v in range(150, H - 8):
            if near[v:v + 8, u].mean() >= 0.75:
                tops.append((u, v))
                break
    if len(tops) < 10:
        raise RuntimeError("손가락이 안 보임")
    tops = np.array(tops)
    vt = np.percentile(tops[:, 1], 20)           # 손가락 끝 줄
    us = tops[tops[:, 1] <= vt + 12, 0]           # 두 손가락 모두 → 가운데(틈)
    v0 = int(round(vt)) + 2
    u0 = int(round((us.min() + us.max()) / 2))
    d = np.nanmedian(depth[v0 - 1:v0 + 2, u0 - 6:u0 + 7])
    return (u0, v0), float(d)


def log(*a):
    print(*a, flush=True)


def new_run_dir(tag=""):
    d = os.path.join(DATA, time.strftime("%Y%m%d_%H%M%S") + (("_" + tag) if tag else ""))
    os.makedirs(d, exist_ok=True)
    return d


def last_run_dir():
    ds = sorted(x for x in os.listdir(DATA) if x[:2] == "20" and not x.endswith("_calib")
                and os.path.isdir(os.path.join(DATA, x)))
    if not ds:
        raise RuntimeError("실행 폴더 없음 — find 먼저")
    return os.path.join(DATA, ds[-1])


def jdump(obj, path):
    def conv(o):
        if isinstance(o, np.ndarray):
            return o.tolist()
        if isinstance(o, (np.floating, np.integer)):
            return o.item()
        raise TypeError(type(o))
    with open(path, "w", encoding="utf-8") as f:
        json.dump(obj, f, ensure_ascii=False, indent=1, default=conv)


def snap(run, name):
    """데이터 쌓기용 사진: 컬러·깊이(npz) + png + 그 순간 관절. 실패해도 진행."""
    try:
        img, dep, intr = grab(os.path.join(run, "snap_%s.npz" % name), n=5)
        cv2.imwrite(os.path.join(run, "snap_%s.png" % name), img)
        st = status()
        jdump({"name": name, "time": time.strftime("%Y-%m-%d %H:%M:%S"), "joints": st["joints"],
               "ext_efforts": st.get("ext_efforts"), "tip_mm": wxai_kin.fk(st["joints"][:6])[0] * 1000},
              os.path.join(run, "snap_%s.json" % name))
    except Exception as e:
        log("사진 실패 %s: %s" % (name, e))
