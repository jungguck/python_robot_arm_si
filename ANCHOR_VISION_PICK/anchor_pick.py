# 009 앵커 C 자동 잡기 — 티칭 없이. 공정 서버(arm-plc-anchor) 1단계(g1a/g1b)에 맞춰 동작 두 개.
#
#   ① approach (= 홈 → G1x)
#       find      위(탐색 자세)에서 컬러+깊이 → 바닥(높이 분포 최빈값)보다 5mm 높은 검은 덩어리 = 앵커, 대략 위치·방향
#       look      사용자가 알려준 자세 기준 가까이 보기: 콩팥 앞 17.5mm, 37.4° (안 닿으면 25mm·40° 등)
#                 → 앵커 윤곽 → 아래 가운데 콩팥 → 겨냥점(좌우 = 손끝 기준 보정, 깊이 = D405, 높이 = 바닥 + 6.5mm)·방향
#       go_pre    겨냥선 위 25mm 앞(G1x)으로. 각도 38° 고정(매번 같은 자세로 집기), 안 닿으면 '범위 밖'
#   ② insert   (= G1x → G1x_END → 잡기)
#       thrust    손가락 방향으로 3mm 씩, 겨냥선에서 벗어난 만큼 되돌림, 겨냥점 지나 11mm(G1x_END) 면 멈춤.
#                 앞면에 부딪히면(한 걸음 1.0mm 미만 등) 물러나 2mm 낮춰 다시(최대 2번), 끝까지 안 되면 벌리지 않고 뺌
#       open      그리퍼 끝까지 벌림 → q6<0.025(구멍 양끝에 걸려 83N)면 잡힘. 여기서 끝.
#   (그 뒤 G1x_END → G1x → G3 는 로봇 서버 기존 순서. 시험용: retract, lift, release)
#
# 실행: /home/samsong/wxai_venv/bin/python anchor_pick.py approach   →   ... insert [--run 폴더]   (all = 둘 다)
# 결과: ~/anchor_auto_data/<시각>/ (사진·깊이·json, 단계마다 snap_*)
import argparse, json, math, os, sys, time
import numpy as np
import cv2
from anchor_lib import *  # noqa

TIP_PX = (454, 274)                                # 사진 속 닫은 손끝 (12-03 look 28장 중앙값, u 447~456, v 268~281)

CFG = {
    "work_x": (-65, 80), "work_y": (-440, -215),   # 통 바닥(베이스 mm)
    "dark_v": 70,                                  # 앵커(검정) 밝기 상한
    "min_h": 5.0,                                  # 바닥보다 이만큼 높아야 물체
    "pitch": 30.0,                                 # 넣는 각도 (손가락 아래로)
    "view_back": 60.0,                             # (안 씀) 보기 자세 뒤로 거리 → view_pose_for 가 60~110 에서 고름
    "teach_front": 17.5,                           # 가까이 보기: 손끝을 콩팥 앞 17.5mm (사용자 자세 14:50)
    "teach_tip_dz": 5.5,                           #   손끝 바닥 위 5.5mm
    "teach_pitch": 37.4,                           #   손가락 아래로 37.4°
    "view_floor_clear": 18.0,                      # 보기 때 손끝은 바닥 위 18mm 아래로 안 내림 (지지대 보호)
    "view_top_below": 8.0,                         # 또 앵커 꼭대기보다 8mm 아래까지만
    "view_v_max": 235.0,                           # 보기 자세에서 콩팥 예측 픽셀 높이 상한 (손끝 ≈ 280, 실제는 약 40px 더 위)
    "pre_s": 25.0, "pre_dz": 15.0,                 # 넣기 시작: 앞면 앞 25mm, 바닥 위 15mm
    "aim_above_bottom": 4.5,                       # 겨냥 높이 = 잰 콩팥 아래 끝 + 4.5mm
    "aim_max_dz": 11.0,                            #   단 바닥 위 6.5~11mm
    "entry_dz": 6.5,                               # 겨냥 높이: 바닥 위 6.5mm (9 는 132516·132834 에서 연달아 앞면에 부딪힘, 6.5 에서 들어감)
    "pre_back": 25.0,                              # 겨냥점에서 손가락 방향으로 25mm 앞에서 시작
    "tip_stop_dz": -1.5,                           # 손끝이 바닥보다 1.5mm 아래면 멈춤 (매트가 부드럽고 바닥 높이 오차 1~2mm)
    "floor_ok_s": 2.0,                             # 바닥에 닿아 멈췄어도 앞면을 수평 2mm 이상 지났으면 들어간 것
    "grasp_pitch": 38.0,                           # 넣는 각도 고정 (12-03 15:19 높인 바닥 성공 기준). 매번 같은 자세로 집기
    "depth_along": 14.0,                           # 겨냥점 지나 손가락 방향으로 11mm (15:19 성공 11.3mm) = G1x_END  (16:47 11→14: 끝만 걸쳐 안 잡힘 164105·164519)
    "down_dz": 3.5,                                # 손가락축으로 내려가 바닥 위 이 높이에서 멈춤, 밀 때도 이 높이 유지
    "push_to_s": -26.0,                            # 수평으로 구멍 추정점 뒤 26mm 까지 (32 는 앵커를 밀어 버림) (12-02: 비전 깊이가 15mm 가깝게 봄)
    "step": 3.0, "jam": 0.5,                       # 밀기 한 번 3mm, 50% 못 가는 게 2번 연속이면 막힘
    "smooth_from": 6.0,                            # 겨냥점 6mm 앞부터 끝까지는 한 번에 밂
    "smooth_short": 4.0,                           # 그 한 번이 4mm 넘게 모자라면 막힘
    "hit_win": (-4.0, 8.0),                        # 겨냥점 기준 이 구간(손가락 방향 mm)에서
    "hit_adv": 1.0,                                # 한 걸음이 1.0mm 도 못 가면 부딪힘 (실제 부딪힘 0.7·0.9)
    "hit_avg2": 1.6,                               # 또는 최근 두 걸음 평균이 1.6mm 미만
    "retry_n": 2,                                  # 못 넣으면 겨냥점 낮춰 다시 (최대 2번)
    "retry_down": 2.0,                             # 다시 넣을 때 낮추는 양 mm
    "retry_min_dz": 3.0,                           # 겨냥 높이는 바닥 +3mm 아래로 안 내림
    "min_depth_along": 8.0,                        # 또는 손가락 방향으로 겨냥점을 8mm 이상 지났으면 들어간 것
    "min_depth_s": -8.0,                           # 구멍점 뒤 8mm 보다 얕으면 벌리지 않음
    "kid": "model",                                # 콩팥 찾기: model(trossen RTMDet, 터널 :8765) / cv(OpenCV 규칙)
    "kid_url": "http://127.0.0.1:8765/kidney",
    "kid_min_score": 0.5,
    "occl_aim_max": 7.0,                           # 콩팥 아래 끝이 손끝에 가렸을 때 겨냥 높이 상한 (바닥 위 mm)
    "grip_q6": 0.025,                              # 벌린 뒤 이보다 작으면 잡힘
}


# ── find ─────────────────────────────────────────────────────────────────
def detect_anchors(img, B):
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    x, y, z = B[..., 0], B[..., 1], B[..., 2]
    fin = np.isfinite(z)
    inside = fin & (x > CFG["work_x"][0]) & (x < CFG["work_x"][1]) & (y > CFG["work_y"][0]) & (y < CFG["work_y"][1])
    # 바닥 = 작업 범위 안(검은 것 빼고)에서 가장 많은 높이 = 가장 넓은 평면. 색에 기대지 않음
    # (현장 컨베이어·상자는 초록이 아님 — 143340)
    black = (hsv[..., 2] < CFG["dark_v"] + 30) & (hsv[..., 1] < 90)          # 어둡고 색 없음 = 앵커 같은 것
    fl = inside & ~black
    if fl.sum() < 2000:
        raise RuntimeError("작업 범위 바닥이 안 보임")
    zz = z[fl]
    hist, edges = np.histogram(zz, bins=np.arange(np.percentile(zz, 1) - 2, np.percentile(zz, 99) + 2, 2.0))
    pk = edges[int(np.argmax(hist))] + 1.0
    floor = float(np.median(zz[np.abs(zz - pk) < 4]))
    cand = inside & (hsv[..., 2] < CFG["dark_v"]) & (z > floor + CFG["min_h"]) & (z < floor + 90)
    m = cv2.morphologyEx(cand.astype(np.uint8), cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
    m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, np.ones((9, 9), np.uint8))
    n, lab, st, _ = cv2.connectedComponentsWithStats(m)
    out = []
    for i in range(1, n):
        if st[i, 4] < 800:
            continue
        sel = (lab == i) & fin
        P = B[sel]
        xy = P[:, :2].astype(np.float32)
        (cx, cy), (w, h), ang = cv2.minAreaRect(xy)
        if not (15 < max(w, h) < 120):
            continue
        # 사각형 네 변의 바깥 법선 중 로봇(원점) 쪽을 가장 향하는 것 = 앞면(콩팥 쪽)으로 가정
        c = np.array([cx, cy])
        to_base = -c / np.linalg.norm(c)
        best = None
        for k in range(4):
            a = math.radians(ang + 90 * k)
            nrm = np.array([math.cos(a), math.sin(a)])
            half = (w if k % 2 == 0 else h) / 2
            if best is None or nrm @ to_base > best[0]:
                best = (float(nrm @ to_base), nrm, half)
        nrm = best[1]
        front = c + nrm * np.percentile((xy - c) @ nrm, 97)
        out.append({"center": [float(cx), float(cy)], "size": [float(w), float(h)],
                    "top_z": float(np.percentile(P[:, 2], 97)), "front": front.tolist(),
                    "normal": nrm.tolist(), "approach_az": float(math.degrees(math.atan2(-nrm[1], -nrm[0]))),
                    "facing_deg": float(math.degrees(math.acos(np.clip(best[0], -1, 1)))),
                    "pixels": int(st[i, 4]), "bbox": [int(v) for v in st[i, :4]]})
    out.sort(key=lambda a: np.hypot(*a["center"]))       # 로봇에 가까운 것부터
    return floor, out, m


def step_find(run):
    ensure_connected()
    anchor_profile()
    if status()["joints"][6] > 0.01:
        grip(False)
    q, _ = status()["joints"], None
    move(SURVEY, "survey")
    img, dep, intr = grab(os.path.join(run, "find.npz"))
    q = status()["joints"]
    Tf = cam_T(q, X_raw())                 # 멀리(약 30cm)는 X_best 가 맞음, 손끝 보정은 가까이에서만
    B, _ = cloud(dep, intr, Tf)
    floor, anchors, mask = detect_anchors(img, B)
    vis = img.copy()
    vis[mask > 0] = (0.5 * vis[mask > 0] + (0, 0, 127)).astype(np.uint8)
    for i, a in enumerate(anchors):
        f = np.array(a["front"] + [floor + 10])
        u = project([a["center"] + [a["top_z"]], f, f + 30 * np.r_[a["normal"], 0]], intr, Tf)
        cv2.circle(vis, tuple(int(v) for v in u[0]), 4, (0, 255, 255), -1)
        cv2.arrowedLine(vis, tuple(int(v) for v in u[2]), tuple(int(v) for v in u[1]), (0, 255, 0), 2)
        cv2.putText(vis, "#%d" % i, (a["bbox"][0], a["bbox"][1] - 4), 0, 0.6, (0, 255, 255), 2)
    cv2.imwrite(os.path.join(run, "find.png"), vis)
    res = {"joints": q, "floor_z": floor, "anchors": anchors, "intr": intr}
    jdump(res, os.path.join(run, "find.json"))
    log("바닥 z %.1f, 앵커 %d개" % (floor, len(anchors)))
    for i, a in enumerate(anchors):
        log("  #%d 중심 (%.1f, %.1f) 크기 %.0fx%.0f 위 z %.1f 앞면 (%.1f, %.1f) 넣는방위 %.1f° (로봇 대비 %.0f°)" % (
            i, *a["center"], *a["size"], a["top_z"], *a["front"], a["approach_az"], a["facing_deg"]))
    if not anchors:
        raise RuntimeError("앵커 없음")
    return res


# ── look ─────────────────────────────────────────────────────────────────
def view_pose_for(k, az, intr=None):
    """보기 자세: 각도 × 뒤로 거리 조합 중, 20mm 낮춘 자리에서 콩팥(k)이 사진 속 손끝(약 v=280)보다
    충분히 위(예측 v ≤ view_v_max)에 찍히는 첫 자세. 높고 가까운 앵커는 손가락에 가려짐 — 143535."""
    for pitch in (30.0, 35.0, 40.0, 45.0):
        for back in (60.0, 75.0, 90.0, 110.0):
            R, x = R_of(az, pitch)
            p_view = k - back * x
            q_low, _, _, ok0 = ik_pose(p_view - [0, 0, 20], az, pitch, seeds=[SEED_LOW])
            q_view, _, _, ok1 = ik_pose(p_view, az, pitch, seeds=[q_low])
            q_above, _, _, ok2 = ik_pose(p_view + [0, 0, 50], az, pitch, seeds=[q_view])
            if not (ok0 and ok1 and ok2):
                continue
            v = None
            if intr is not None:
                v = float(project(k, intr, cam_T(q_low, X_raw()))[0][1])
                if v > CFG["view_v_max"]:
                    continue
            log("보기 각도 %.0f° 뒤로 %.0fmm (콩팥 예측 v %s)" % (pitch, back, "-" if v is None else "%.0f" % v))
            return p_view, q_view, q_above, True
    return None, None, None, False


def step_look_near(run, idx=0, dry=False):
    """사용자가 알려준 자세(12-03 14:50) 기준 가까이 보기: 손끝을 콩팥 앞 teach_front mm, 겨냥 높이와 같게,
    손가락 아래로 teach_pitch°. 멀리서 보는 단계 없이 여기서 콩팥·앞면 방향을 잰다."""
    f = json.load(open(os.path.join(run, "find.json")))
    a, floor = f["anchors"][idx], f["floor_z"]
    az = a["approach_az"]
    K0 = np.array(a["front"] + [floor + CFG["entry_dz"]])
    hh = np.array([math.cos(math.radians(az)), math.sin(math.radians(az)), 0.0])
    # 알려준 자세 그대로가 안 닿으면(팔꿈치 한계) 각도·거리만 조금씩 바꿔 봄 — 151644
    # 더 숙일수록 손끝이 콩팥을 가리므로 더 떨어져서 봄 (40°·17.5mm 는 손끝이 구멍을 가림 — 151800)
    cands = []
    for pitch_n, front_n in ((CFG["teach_pitch"], CFG["teach_front"]), (CFG["teach_pitch"], 25.0),
                             (40.0, 25.0), (43.0, 25.0), (45.0, 30.0)):
        T = K0 - front_n * hh + [0, 0, CFG["teach_tip_dz"] - CFG["entry_dz"]]
        q_t, _, _, ok1 = ik_pose(T, az, pitch_n, seeds=[SEED_LOW])
        q_up, _, _, ok2 = ik_pose(T + [0, 0, 40], az, pitch_n, seeds=[q_t])
        if ok1 and ok2:
            cands.append((pitch_n, front_n, T, q_t, q_up))
    if not cands:
        raise RuntimeError("가까이 보기 자세에 팔이 안 닿음 (앵커가 로봇에 너무 가까움)")
    log("가까이 보기 후보 %d개: %s" % (len(cands), ", ".join("%.1f°/%.0fmm" % c[:2] for c in cands)))
    if dry:
        return
    ensure_connected()
    if status()["joints"][6] > 0.01:
        t_, _ = tip()
        if t_[2] < floor + 30:
            lin([0, 0, 30])
    anchor_profile()
    grip(False)
    # 콩팥을 잘못 찾으면(가려짐·다른 구멍) 위로 빼고 다음 후보 자세로 다시 봄 — 154856 윗면 구멍을 콩팥으로 잡음
    why = None
    for n, (pitch_n, front_n, T, q_t, q_up) in enumerate(cands[:3]):
        log("가까이 보기 %d: 각도 %.1f°, 콩팥 앞 %.1fmm → 손끝 %s" % (n + 1, pitch_n, front_n, T.round(1)))
        move(q_up, "near_up")
        move(q_t, "near")
        p, _ = tip()
        e = float(np.linalg.norm(p - T))
        log("가까이 보기 도착 %s (목표와 %.1fmm)" % (p.round(1), e))
        if e > 6.0:
            move(q_up, "near_up_back")
            why = "자세에서 %.1fmm 어긋남" % e
            continue
        time.sleep(0.5)
        img, dep, intr = grab(os.path.join(run, "look.npz"))
        q = status()["joints"]
        res = analyze_look(run, img, dep, intr, q, floor, K0 + [0, 0, 10 - CFG["entry_dz"]], az)
        why = look_problem(res, az, near=True)
        if not why:
            return res
        log("가까이 보기 %d 이상: %s → 다음 자세" % (n + 1, why))
        move(q_up, "near_up_back")
    raise RuntimeError("가까이 보기 이상: " + str(why))


def step_look(run, idx=0, dry=False):
    f = json.load(open(os.path.join(run, "find.json")))
    a, floor = f["anchors"][idx], f["floor_z"]
    k = np.array(a["front"] + [floor + 10])
    az = a["approach_az"]
    p_view, q_view, q_above, ok = view_pose_for(k, az, f.get("intr"))
    if not ok:
        raise RuntimeError("보기 자세 없음 (팔이 안 닿거나, 어느 자세에서도 콩팥이 손가락에 가려짐)")
    log("보기: 구멍 추정 %s 방위 %.1f → 손끝 %s" % (k.round(1), az, p_view.round(1)))
    if dry:
        return
    ensure_connected()
    if status()["joints"][6] > 0.01:
        t_, _ = tip()
        if t_[2] < 0:
            lin([0, 0, 30])
    anchor_profile()
    grip(False)
    move(q_above, "look_above")
    a_, _ = tip()
    lin_safe(np.asarray(p_view) - a_, label="보기 자세로")
    # 구멍이 정면으로 보이게 낮추되, 손끝은 앵커 꼭대기 + view_clear 위까지만 (지지대·손가락 보호)
    down = min(20.0, max(0.0, p_view[2] - max(floor + CFG["view_floor_clear"], a["top_z"] - CFG["view_top_below"])))
    if down > 0.5:
        lin_safe([0, 0, -down], label="보기 낮추기")
    log("보기 낮춤 %.1fmm (바닥 %.1f, 앵커 꼭대기 %.1f)" % (down, floor, a["top_z"]))
    time.sleep(0.5)
    # 찍고 검사 → 이상하면(가려짐·크기·방향) 손가락 방향으로 35mm 물러나 다시 (최대 2번) — 143535·143930
    for n_look in range(3):
        img, dep, intr = grab(os.path.join(run, "look.npz"))
        q = status()["joints"]
        why = None
        try:
            res = analyze_look(run, img, dep, intr, q, floor, k, az)
            why = look_problem(res, az)
        except RuntimeError as e:
            res, why = None, str(e)
        if why is None:
            return res
        log("보기 %d번째 이상: %s" % (n_look + 1, why))
        if n_look == 2:
            break
        xdir = np.asarray(wxai_kin.fk(q[:6])[1])[:, 0]
        try:
            lin_safe(-35.0 * xdir + [0, 0, 10], label="보기 물러나기")
        except RuntimeError as e:
            raise RuntimeError("보기 실패: %s / 물러나기 못 함: %s" % (why, e))
        log("  손가락 방향으로 35mm 물러나고 10mm 올라가 다시 찍음")
    raise RuntimeError("보기 실패: " + why)


def look_problem(res, az, near=False):
    """보기 결과가 믿을 만한지. 문제 없으면 None. 가까이 보기는 콩팥이 손끝 바로 위라 기준 완화."""
    ut, vt = res["tip_px"]
    uk, vk = res["kidney_px"]
    if vk > vt - (8 if near else 25):
        return "콩팥이 손끝보다 위에 안 찍힘 (콩팥 v %.0f, 손끝 v %.0f) — 손가락에 가려짐" % (vk, vt)
    kh = res.get("kidney_h_above_floor")
    # 콩팥은 바닥 가까이 열림. 아래 끝이 12mm 넘게 떠 있으면 다른 구멍(윗면)을 잡은 것 — 154856
    if near and kh is not None and kh[0] > 12:
        return "찾은 구멍이 바닥 위 %.1f~%.1fmm — 콩팥 아님(다른 구멍)" % tuple(kh)
    sz = res.get("kidney_size_mm")
    # 크기는 기록용 측정이라 가까이 보기에선 검사 안 함 (네모 구멍을 재서 6x9 로 나와 멀쩡한 걸 멈춤 — 153442)
    if not near and (sz is None or not (12 <= sz[0] <= 35 and 8 <= sz[1] <= 25)):
        return "콩팥 크기 이상 %s" % (None if sz is None else "%.0fx%.0fmm" % tuple(sz))
    d = abs(((res["face_az"] - az) + 180) % 360 - 180)
    if d > 25:
        return "앞면 방향이 위에서 본 것과 %.0f° 다름" % d
    return None


def fit_line_ransac(xy, it=300, tol=1.5, rng=np.random.default_rng(0)):
    best = None
    for _ in range(it):
        i, j = rng.choice(len(xy), 2, replace=False)
        d = xy[j] - xy[i]
        if np.linalg.norm(d) < 10:
            continue
        d /= np.linalg.norm(d)
        n = np.array([-d[1], d[0]])
        r = np.abs((xy - xy[i]) @ n)
        inl = r < tol
        if best is None or inl.sum() > best.sum():
            best = inl
    P = xy[best]
    c = P.mean(0)
    _, _, vt = np.linalg.svd(P - c)
    d = vt[0]
    return c, d, best


def kid_model_detect(img):
    """trossen 콩팥 모델 서버에 사진을 보내 검출 목록을 받는다 (점수 높은 순). 실패하면 None."""
    import urllib.request
    ok, buf = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 95])
    req = urllib.request.Request(CFG["kid_url"], data=buf.tobytes(), headers={"Content-Type": "image/jpeg"})
    try:
        t0 = time.time()
        r = json.loads(urllib.request.urlopen(req, timeout=10).read().decode())
        log("콩팥 모델: %d개 (%.2f초) %s" % (len(r), time.time() - t0, [round(d["score"], 2) for d in r]))
        return r
    except Exception as e:
        log("콩팥 모델 서버 실패 → OpenCV 규칙으로: %s" % e)
        return None


def analyze_look(run, img, dep, intr, q, floor, k, az, tag="look"):
    """낮게 내려 정면으로 본 사진에서 앵커와 콩팥 구멍을 찾는다.
    좌우: 같은 사진 속 손끝 픽셀 기준(12-02 성공 방식). 깊이: D405 실측. 방향: 구멍 둘레 앞면 점 직선맞춤."""
    T = cam_T(q, X_raw())
    B, C = cloud(dep, intr, T)
    x, y, z = B[..., 0], B[..., 1], B[..., 2]
    # 손가락 빼기: 사진 속 손끝(카메라에 고정, 지난 28장 중앙값 (454,274)) 아래 가운데 영역 + 가까운 점.
    # 거리만으로 빼면 앵커가 가까울 때(125mm) 앵커까지 빠짐 — 145004
    (ut0, vt0), dt0 = find_fingertip(dep, 0.15)
    if abs(ut0 - TIP_PX[0]) > 15 or abs(vt0 - TIP_PX[1]) > 15:
        ut0, vt0 = TIP_PX
    vv_, uu_ = np.mgrid[0:z.shape[0], 0:z.shape[1]]
    finger = (vv_ >= vt0 - 4) & (np.abs(uu_ - ut0) < 80) & (C[..., 2] < 170)
    fin = np.isfinite(z) & ~finger & (C[..., 2] > 60)
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    near = fin & (np.hypot(x - k[0], y - k[1]) < 120)
    # 1) 이 사진 안에서 바닥 평면 (초록 매트)
    # 바닥 평면 점 = 검지 않고 위에서 찾은 바닥 높이 ±15mm (초록 매트에 기대지 않음 — 143340)
    black = (hsv[..., 2] < CFG["dark_v"] + 30) & (hsv[..., 1] < 90)
    green = near & ~black & (np.abs(z - floor) < 15)
    if green.sum() < 500:
        raise RuntimeError("앞에서 본 사진에 바닥이 안 보임 (%d점)" % green.sum())
    G = np.c_[x[green], y[green], np.ones(green.sum())]
    keep = np.ones(len(G), bool)
    for _ in range(3):
        coef = np.linalg.lstsq(G[keep], z[green][keep], rcond=None)[0]
        r = z[green] - G @ coef
        keep = np.abs(r) < max(2.5 * np.std(r[keep]), 1.0)
    h = z - (coef[0] * x + coef[1] * y + coef[2])              # 바닥 위 높이
    # 2) 앵커 = 바닥보다 5mm 이상 높은 덩어리
    # 앵커 = 바닥보다 5mm 이상 높고 어두운 것 (통 벽 경사면도 높지만 밝은 금속 — 132027 에서 벽과 한 덩어리가 됨)
    dark_a = hsv[..., 2] < CFG["dark_v"] + 30
    anc = (near & (h > 5) & (h < 80) & dark_a & (np.hypot(x - k[0], y - k[1]) < 70)).astype(np.uint8)
    anc = cv2.morphologyEx(anc, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    anc = cv2.morphologyEx(anc, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))
    n, lab, st, cen = cv2.connectedComponentsWithStats(anc)
    if n < 2:
        raise RuntimeError("앵커가 안 보임")
    # 위에서 찾은 앵커 위치(k)에서 60mm 안의 조각을 모두 합침 — 가까이 보면 검고 반짝이는 면의 깊이가 군데군데 비어
    # 앵커가 여러 조각으로 쪼개짐 (152942). 하나도 없으면 가장 가까운 덩어리.
    keep, best = [], None
    for i in range(1, n):
        if st[i, 4] < 80:
            continue
        sel = (lab == i) & np.isfinite(x)
        dk = float(np.hypot(np.median(x[sel]) - k[0], np.median(y[sel]) - k[1]))
        if dk < 60:
            keep.append(i)
        if st[i, 4] >= 300 and (best is None or dk < best[0]):
            best = (dk, i)
    if not keep and best is None:
        raise RuntimeError("앵커가 안 보임")
    if not keep:
        keep = [best[1]]
    A = np.isin(lab, keep).astype(np.uint8)
    cs, _ = cv2.findContours(A, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    hull = cv2.convexHull(max(cs, key=cv2.contourArea))
    Hm = np.zeros_like(A)
    cv2.fillPoly(Hm, [hull], 1)
    bx, by, bw, bh = cv2.boundingRect(hull)
    # 3) 구멍 = 윤곽 안인데 바닥 높이(h<3)가 보이는 곳 → 아래쪽 큰 것 = 콩팥
    # 깊이가 빈 곳(가파르게 보면 구멍 안이 안 잡힘)도 구멍 후보
    see = (~np.isfinite(z)) | (np.isfinite(z) & (h < 3))
    holes = (Hm & see.astype(np.uint8) & (1 - A)).astype(np.uint8)
    holes = cv2.morphologyEx(holes, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    n2, l2, s2, c2 = cv2.connectedComponentsWithStats(holes)
    cx_h = bx + bw / 2.0
    # 콩팥 = 윤곽 아래쪽(높이 55% 아래) 가운데(폭 ±30%) 의 큰 구멍
    cand = [j for j in range(1, n2) if s2[j, 4] > 60 and c2[j][1] > by + 0.55 * bh
            and abs(c2[j][0] - cx_h) < 0.3 * bw]
    # 주 기준: 앞면 아래쪽(윤곽 높이 70~90%) 줄마다 윤곽 좌우 끝의 가운데 = 콩팥 가운데(앞면 가운데에 있음)
    rows = range(int(by + 0.70 * bh), int(by + 0.90 * bh))
    mids, wids = [], []
    for v in rows:
        xs = np.nonzero(Hm[v])[0]
        if len(xs) > 10:
            mids.append((xs[0] + xs[-1]) / 2.0)
            wids.append(xs[-1] - xs[0])
    u_mid, v_mid = float(np.median(mids)), by + 0.80 * bh
    uk, vk, src = u_mid, v_mid, "윤곽 가운데"
    K_ = np.zeros_like(A, bool)
    hx, hy, hw, hh = int(u_mid - 10), int(v_mid - 8), 20, 16
    if cand:
        jk = max(cand, key=lambda j: s2[j, 4] * (1.0 + (c2[j][1] - by) / bh))
        d_tmp = float(np.nanmedian(C[..., 2][A > 0]))
        if abs(c2[jk][0] - u_mid) * d_tmp / 434.0 < 4.0:          # 구멍이 가운데와 4mm 안이면 구멍 사용
            K_ = (l2 == jk)
            hx, hy, hw, hh = s2[jk, :4]
            uk, vk, src = float(c2[jk][0]), float(c2[jk][1]), "구멍"
    model_cnt = None
    if CFG["kid"] == "model":
        dets = kid_model_detect(img)
        if dets is not None:
            # 앵커 윤곽(가로 ±20px) 안, 점수 기준 넘는 것 중 가장 높은 점수
            ok_d = [d for d in dets if d["score"] >= CFG["kid_min_score"] and d.get("poly")
                    and bx - 20 <= d["center"][0] <= bx + bw + 20 and by - 20 <= d["center"][1] <= by + bh + 20]
            if ok_d:
                d = ok_d[0]
                model_cnt = np.array(d["poly"], np.int32).reshape(-1, 1, 2)
                mk = np.zeros_like(A); cv2.fillPoly(mk, [model_cnt], 1)
                K_ = mk > 0
                hx, hy, hw, hh = cv2.boundingRect(model_cnt)
                uk, vk, src = float(d["center"][0]), float(d["center"][1]), "모델 %.2f" % d["score"]
            else:
                log("콩팥 모델: 앵커 안에 점수 %.1f 넘는 검출 없음 → OpenCV 규칙" % CFG["kid_min_score"])
    log("콩팥 기준: %s (윤곽 가운데 u %.0f, 앞면 폭 %.0fpx)" % (src, u_mid, np.median(wids)))
    # 4) 구멍 둘레 앞면 점 → 깊이·방향
    rim = (A > 0) & (np.abs(np.arange(A.shape[0])[:, None] - vk) < hh) & \
          (np.arange(A.shape[1])[None, :] > hx - 25) & (np.arange(A.shape[1])[None, :] < hx + hw + 25)
    rim &= np.isfinite(z)                                      # 빈틈 메운 점 중 깊이 없는 것은 뺌
    d_rim = float(np.median(C[..., 2][rim]))
    c, dline, inl = fit_line_ransac(np.c_[x[rim], y[rim]], tol=2.0)
    nrm = np.array([-dline[1], dline[0]])
    if nrm @ np.array([math.cos(math.radians(az)), math.sin(math.radians(az))]) > 0:
        nrm = -nrm
    az_face = math.degrees(math.atan2(-nrm[1], -nrm[0]))
    dd = ((az_face - az) + 180) % 360 - 180
    use_az = az_face if abs(dd) <= 6 else (az + dd / 2 if abs(dd) < 20 else az)   # 6° 넘게 다르면 평균, 20° 넘으면 위에서 본 값
    # 4b) 콩팥 실제 크기: 윤곽 아래쪽에서 (앵커 아님) 영역 중 콩팥점을 품은 덩어리 → 테두리를 앞면 평면에 투영해 mm
    kid_size, kid_cnt, kid_h = None, None, None
    try:
        low = np.zeros_like(A)
        low[int(by + 0.45 * bh):by + bh, bx:bx + bw] = 1
        # 구멍 안으로 보이는 초록 매트(색) — 깊이보다 테두리가 정확함
        grn = ((hsv[..., 0] > 55) & (hsv[..., 0] < 105) & (hsv[..., 1] > 40) & (hsv[..., 2] > 25)).astype(np.uint8)
        reg = (Hm & low & grn).astype(np.uint8)
        reg = cv2.morphologyEx(reg, cv2.MORPH_CLOSE, np.ones((9, 9), np.uint8))
        reg = cv2.morphologyEx(reg, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
        if reg.sum() < 80:                                     # 초록이 거의 안 보이면 깊이 기준으로
            reg = cv2.morphologyEx((Hm & low & (1 - A)).astype(np.uint8), cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))
        if model_cnt is not None:                              # 모델 테두리를 그대로 씀
            kid_cnt = model_cnt
        else:
            nr, lr, sr, _ = cv2.connectedComponentsWithStats(reg)
            _, _, _, cr = cv2.connectedComponentsWithStats(reg)
            cand_r = [i for i in range(1, nr) if sr[i, 4] > 40]
            j = max(cand_r, key=lambda i: sr[i, 4] / (1.0 + abs(cr[i][0] - uk) / 20.0))   # 크고 가운데 가까운 것
            cs2, _ = cv2.findContours((lr == j).astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
            kid_cnt = max(cs2, key=cv2.contourArea)
        Kc0, dist0 = handeye.intrinsics_K(intr)
        nn_c = cv2.undistortPoints(kid_cnt.reshape(-1, 1, 2).astype(np.float64), Kc0, dist0).reshape(-1, 2)
        rays = (T[:3, :3] @ np.c_[nn_c, np.ones(len(nn_c))].T).T          # 베이스 좌표 광선 방향
        o = T[:3, 3] * 1000
        Prim = (T[:3, :3] @ (np.r_[cv2.undistortPoints(np.array([[[uk, vk]]], np.float64), Kc0, dist0).reshape(2) * d_rim, d_rim] / 1000) + T[:3, 3]) * 1000
        n3 = np.r_[nrm, 0.0]
        tt = ((Prim - o) @ n3) / (rays @ n3)
        Q = o + rays * tt[:, None]                                           # 앞면 평면 위 테두리 점
        lat = (Q[:, :2] - Prim[:2]) @ np.array([-nrm[1], nrm[0]])
        kid_size = [float(lat.max() - lat.min()), float(Q[:, 2].max() - Q[:, 2].min())]
        kid_h = [float(np.percentile(Q[:, 2], 5) - floor), float(np.percentile(Q[:, 2], 95) - floor)]   # 바닥 위 구멍 아래·위 끝
        log("콩팥 높이: 바닥 위 %.1f ~ %.1fmm (가운데 %.1f)" % (kid_h[0], kid_h[1], sum(kid_h) / 2))
        log("콩팥 크기: 폭 %.1fmm × 높이 %.1fmm (테두리 %d점, 픽셀 %dx%d)" % (kid_size[0], kid_size[1], len(Q), *cv2.boundingRect(kid_cnt)[2:]))
    except Exception as e:
        log("콩팥 크기 실패:", e)

    # 5) 손끝 픽셀 기준 보정: 보이는 손끝 - FK 손끝 투영 = 오프셋 → 구멍 픽셀에서 빼고 실측 깊이로 3D
    (ut, vt), dt = (ut0, vt0), dt0
    tip_fk = wxai_kin.fk(q[:6])[0] * 1000
    off = np.array([ut, vt]) - project(tip_fk, intr, T)[0]
    Kc, dist = handeye.intrinsics_K(intr)
    nn = cv2.undistortPoints(np.array([[[uk - off[0], vk - off[1]]]], np.float64), Kc, dist).reshape(2)
    Pc = np.r_[nn * d_rim, d_rim] / 1000
    P = (T[:3, :3] @ Pc + T[:3, 3]) * 1000
    nn0 = cv2.undistortPoints(np.array([[[uk, vk]]], np.float64), Kc, dist).reshape(2)
    P0 = (T[:3, :3] @ (np.r_[nn0 * d_rim, d_rim] / 1000) + T[:3, 3]) * 1000
    mmpx = d_rim / Kc[0, 0]
    # 겨냥점: 좌우는 손끝 보정값(P), 깊이(넣는 방향)는 보정 전 실측(P0) — 보정은 깊이를 12~17mm 가깝게 만듦
    a_ = math.radians(use_az)
    hh_ = np.array([math.cos(a_), math.sin(a_)])
    ll_ = np.array([-hh_[1], hh_[0]])
    aim = (P[:2] @ ll_) * ll_ + (P0[:2] @ hh_) * hh_
    # 겨냥 높이: 잰 구멍 아래 끝 + aim_above_bottom (바닥 위 entry_dz~aim_max_dz). 측정이 이상하면 entry_dz
    # (고정 6.5 는 구멍 아래 끝 6.4 와 같아 턱에 걸림 — 153545)
    aim_dz = CFG["entry_dz"]
    if kid_h is not None and 0 <= kid_h[0] <= 12 and 8 <= kid_h[1] - kid_h[0] <= 25:
        aim_dz = float(np.clip(kid_h[0] + CFG["aim_above_bottom"], CFG["entry_dz"], CFG["aim_max_dz"]))
    # 콩팥 아래 끝이 손끝에 가려 있으면(구멍 아래 끝 픽셀이 손끝 위 8px 안) 잰 아래 끝이 실제보다 높음
    # → 겨냥을 너무 높게 잡아 안 걸림(164105: 8.9mm, 벌려도 8.6N) → 상한 occl_aim_max
    if kid_cnt is not None and float(kid_cnt.reshape(-1, 2)[:, 1].max()) > vt - 8 and aim_dz > CFG["occl_aim_max"]:
        log("콩팥 아래 끝이 손끝에 가림 → 겨냥 %.1f → %.1fmm" % (aim_dz, CFG["occl_aim_max"]))
        aim_dz = CFG["occl_aim_max"]
    log("겨냥 높이: 바닥 +%.1fmm (구멍 %s)" % (aim_dz, "측정 이상 → 기본값" if aim_dz == CFG["entry_dz"] and not (
        kid_h is not None and 0 <= kid_h[0] <= 12) else "아래 끝 +%.1f" % CFG["aim_above_bottom"]))
    res = {"joints": q, "floor_z": floor, "floor_plane": coef, "kidney_px": [uk, vk], "kidney_px_size": [int(hw), int(hh)],
           "kidney_mm_size": [hw * mmpx, hh * mmpx], "rim_depth_mm": d_rim, "tip_px": [ut, vt], "tip_offset_px": off,
           "kidney_xyz": P, "kidney_xyz_nocorr": P0, "face_c": P[:2], "face_n": nrm, "face_az": az_face,
           "insert_az": use_az, "kidney_size_mm": kid_size, "kidney_h_above_floor": kid_h, "aim_xy": aim, "aim_dz": aim_dz, "coarse_k": k, "coarse_az": az, "anchor_bbox": [bx, by, bw, bh]}
    jdump(res, os.path.join(run, tag + ".json"))
    vis = img.copy()
    vis[A > 0] = (0.6 * vis[A > 0] + (0, 0, 100)).astype(np.uint8)
    vis[K_] = (0.4 * vis[K_] + (150, 0, 150)).astype(np.uint8)
    cv2.polylines(vis, [hull], True, (0, 255, 255), 1)
    if kid_cnt is not None:
        cv2.drawContours(vis, [kid_cnt], -1, (255, 255, 0), 1)
    cv2.drawMarker(vis, (int(uk), int(vk)), (0, 0, 255), cv2.MARKER_CROSS, 18, 2)
    cv2.drawMarker(vis, (int(ut), int(vt)), (255, 255, 0), cv2.MARKER_CROSS, 14, 2)
    # 계획한 넣는 선(보정 오프셋 더해서 그림)
    pts = project([np.r_[P[:2] + 40 * nrm, P[2]], P], intr, T) + off
    cv2.arrowedLine(vis, tuple(int(v) for v in pts[0]), tuple(int(v) for v in pts[1]), (0, 255, 0), 2)
    cv2.putText(vis, "az %.1f (face %.1f) d %.0fmm kidney %s" % (use_az, az_face, d_rim,
                "%.1fx%.1fmm" % tuple(kid_size) if kid_size else "?"),
                (10, 25), 0, 0.6, (0, 255, 255), 2)
    cv2.imwrite(os.path.join(run, tag + ".png"), vis)
    log("콩팥: 픽셀 (%.0f,%.0f) %.0fx%.0fmm 깊이 %.0f → xyz %s (보정 전 %s)  손끝 오프셋 %s px" % (
        uk, vk, hw * mmpx, hh * mmpx, d_rim, P.round(1), P0.round(1), off.round(1)))
    log("방향: 앞면 %.1f° 대략 %.1f° → 사용 %.1f°" % (az_face, az, use_az))
    return res


# ── insert / grip / release ─────────────────────────────────────────────
def plan_insert(look):
    """손가락 방향(x) 그대로 콩팥 가운데(바닥 +entry_dz)를 지나는 선. pre = 그 점에서 x 로 pre_back 앞."""
    az, floor = look["insert_az"], look["floor_z"]
    nrm = -np.array([math.cos(math.radians(az)), math.sin(math.radians(az))])
    aim = np.array(look.get("aim_xy") or look["kidney_xyz"][:2])
    h = np.r_[-nrm, 0.0]
    R, x = R_of(az, CFG["pitch"])
    K = np.r_[aim, floor + look.get("aim_dz", CFG["entry_dz"])]
    pre = K - CFG["pre_back"] * x
    return pre, x, h, R


# ══ 1단계: 접근 — 앵커 발견 → 집기 직전 자세(겨냥선 위 25mm 앞)까지 ══════════════════════
def step_go_pre(run, dry=False):
    """look 결과로 겨냥선을 정하고 그 시작점(pre)으로 간다. 결과 approach.json (2단계가 읽음)."""
    look = json.load(open(os.path.join(run, "look.json")))
    # 집는 자세를 항상 같게: 각도 grasp_pitch 고정 (앵커마다 각도가 바뀌면 손가락에 잡힌 자세가 달라져 지그에 놓을 때 흔들림)
    pitch = CFG["grasp_pitch"]
    CFG["pitch"] = pitch
    pre, x, h, _ = plan_insert(look)
    K_ = pre + CFG["pre_back"] * x
    oks = [ik_pose(pt, look["insert_az"], pitch)[3] for pt in
           (pre, pre + [0, 0, 40], K_, K_ + CFG["depth_along"] * x)]
    if not all(oks):
        raise RuntimeError("범위 밖: %.0f° 로 넣는 길 전체에 팔이 안 닿음 (시작·위·겨냥·끝 %s) — 앵커를 로봇에서 더 멀리" % (pitch, oks))
    floor = look["floor_z"]
    aim = np.array(look.get("aim_xy") or look["kidney_xyz"][:2])
    K = np.r_[aim, floor + look.get("aim_dz", CFG["entry_dz"])]
    q_pre, ep, eo, ok = ik_pose(pre, look["insert_az"], CFG["pitch"], seeds=[] if dry else [status()["joints"][:6]])
    q_up, _, _, ok2 = ik_pose(pre + [0, 0, 40], look["insert_az"], CFG["pitch"], seeds=[q_pre])
    log("접근: 각도 %.0f° 방위 %.1f° 겨냥점 %s 시작점 %s IK %s" % (CFG["pitch"], look["insert_az"], K.round(1), pre.round(1), ok and ok2))
    if not (ok and ok2):
        raise RuntimeError("집기 직전 자세 IK 실패 (앵커가 너무 가깝거나 멀다)")
    appr = {"pre": pre, "K": K, "x": x, "h": h, "az": look["insert_az"], "pitch": CFG["pitch"],
            "floor_z": floor, "aim_xy": aim, "q_pre": q_pre, "time": time.strftime("%Y-%m-%d %H:%M:%S")}
    jdump(appr, os.path.join(run, "approach.json"))
    if dry:
        return appr
    ensure_connected()
    anchor_profile()
    q6, _ = grip(False)                                        # 닫은 손가락으로 넣는다
    a, _ = tip()
    if a[2] < pre[2] + 30:                                     # 낮은 곳에 있으면 먼저 위로
        lin([0, 0, pre[2] + 40 - a[2]])
    move(q_up, "pre_up")
    a_, _ = tip()
    lin_safe(np.asarray(pre) - a_, label="집기 직전 자세로")
    p, _ = tip()
    log("집기 직전 자세 도착 %s (목표와 %.1fmm)" % (p.round(1), np.linalg.norm(p - pre)))
    snap(run, "1_pre")
    return appr


# ══ 2단계: 넣기 — 그 자리에서 손가락 방향으로 밀고 들어가기 → 벌려 잡기 → 들기 ═══════════════════
def step_thrust(run):
    """approach.json 의 겨냥선(K + t·x)을 따라 3mm 씩. 선에서 벗어나면 되돌림(최대 1.5mm).
    K 지나 depth_along 이면 멈춤, 바닥 닿으면 안전 정지, 막히면 1mm 물러나 다시(2번).
    못 넣으면(막힘·얕음) 시작점으로 물러나 겨냥점을 retry_down 만큼 낮춰 다시 (최대 retry_n 번).
    끝까지 얕으면 벌리지 않고 뺌."""
    ap_ = json.load(open(os.path.join(run, "approach.json")))
    pre, K0, x, h = (np.array(ap_[k], float) for k in ("pre", "K", "x", "h"))
    floor = float(ap_["floor_z"])
    nrm = -h[:2]
    s_of = lambda p: float((p[:2] - K0[:2]) @ nrm)             # 처음 겨냥점 앞(+) / 뒤(-) 수평 거리
    ensure_connected()
    a, _ = tip()
    if np.linalg.norm(a - pre) > 6.0:
        raise RuntimeError("집기 직전 자세가 아님 (%.1fmm 떨어짐) — approach 먼저" % np.linalg.norm(a - pre))
    try:
        call("POST", "/jrec", {"on": False})
    except RuntimeError:
        pass
    call("POST", "/jrec", {"on": True, "hz": 30, "note": "anchor_auto thrust " + os.path.basename(run)})
    trace, st, tries = [], CFG["step"], []

    def one(K):
        r1, lowcnt, wig = "max", 0, 0
        for i in range(24):
            a, _ = tip()
            t_a = float((a - K) @ x)
            if t_a >= CFG["depth_along"]:
                return "ok"
            if a[2] <= floor + CFG["tip_stop_dz"]:
                return "floor"
            if t_a >= -CFG["smooth_from"]:
                # 앞면 smooth_from mm 앞부터 끝까지 한 번에 매끄럽게 (3mm 씩 끊으면 높이가 ±2~3mm 튀어 구멍 아래 턱에 걸림 — 153545)
                goal = K + CFG["depth_along"] * x
                cmd = float((goal - a) @ x)
                lin(goal - a)
                b, _ = tip()
                adv = float((b - a) @ x)
                dline = float(np.linalg.norm((b - K) - ((b - K) @ x) * x))
                trace.append({"try": len(tries), "from": a, "to": b, "adv": adv, "s": s_of(b), "t": float((b - K) @ x),
                              "off_line": dline, "smooth": cmd})
                log("  매끄럽게 %.1fmm 명령 → %.1fmm 감, 겨냥점 지나 %.1f, 선에서 %.1fmm" % (cmd, adv, (b - K) @ x, dline))
                if adv < cmd - CFG["smooth_short"]:
                    log("  막힘 (%.1fmm 모자람)" % (cmd - adv))
                    return "jam"
                return "ok"
            goal = K + (t_a + st) * x
            dv = goal - a
            off = dv - (dv @ x) * x
            n_off = np.linalg.norm(off)
            if n_off > 1.5:
                dv = (dv @ x) * x + off * (1.5 / n_off)
            lin(dv)
            b, _ = tip()
            adv = float((b - a) @ x)
            dline = float(np.linalg.norm((b - K) - ((b - K) @ x) * x))
            trace.append({"try": len(tries), "from": a, "to": b, "adv": adv, "s": s_of(b), "t": float((b - K) @ x), "off_line": dline})
            log("  %s → %s 전진 %.1f  겨냥점 지나 %.1f  선에서 %.1fmm" % (a.round(1), b.round(1), adv, (b - K) @ x, dline))
            # 앞면을 지나는 구간에서 한 걸음이 hit_adv 도 못 가면 = 앞면(구멍 테두리)에 부딪힘 → 바로 멈춤
            # (그대로 밀면 앵커가 돌아가거나 넘어지면서 '깊이는 들어간 것처럼' 보임 — 113505)
            # 한 걸음 1.0mm 미만, 또는 최근 두 걸음 평균 1.6mm 미만 (팔은 크게-작게 번갈아 가므로 한 번 작은 건 무시 — 133812 오판)
            prev = [r["adv"] for r in trace[:-1] if r["try"] == len(tries)][-1:]
            avg2 = (adv + prev[0]) / 2 if prev else adv
            if CFG["hit_win"][0] <= t_a <= CFG["hit_win"][1] and (adv < CFG["hit_adv"] or avg2 < CFG["hit_avg2"]):
                log("  부딪힘 (겨냥점 지나 %.1f 에서 %.1fmm 감, 두 걸음 평균 %.1f)" % (t_a, adv, avg2))
                return "hit"
            lowcnt = lowcnt + 1 if adv < CFG["jam"] * st else 0
            if lowcnt >= 2:
                if wig >= 2:
                    log("  막힘")
                    return "jam"
                wig += 1
                log("  걸림 → 1mm 물러나 다시 (%d/2)" % wig)
                lin(-1.0 * x)
                lowcnt = 0
        return r1

    K = K0.copy()
    for n_try in range(CFG["retry_n"] + 1):
        r1 = one(K)
        p, _ = tip()
        t_end = float((p - K) @ x)                             # 손가락 방향으로 겨냥점 지난 거리
        # 가파른 각도(38° 이상)는 손끝이 바닥에 먼저 닿아 수평 깊이가 얕게 나옴 → 손가락 방향 깊이로도 인정 (145004)
        ok = r1 not in ("jam", "hit") and (s_of(p) <= CFG["min_depth_s"] or t_end >= CFG["min_depth_along"]
                                            # 바닥에 닿아 멈춘 건 끝까지 들어간 것 — 앞면을 수평 2mm 이상 지났으면 됨 (153137)
                                            or (r1 == "floor" and s_of(p) <= -CFG["floor_ok_s"]))
        tries.append({"K": K, "result": r1, "end_tip": p, "end_s": s_of(p), "ok": ok})
        log("넣기 %d번째: %s, 겨냥 높이 바닥 +%.1f, 겨냥점 뒤 수평 %.1fmm · 손가락 방향 %.1fmm → %s" % (
            n_try + 1, r1, K[2] - floor, -s_of(p), t_end, "됨" if ok else "못 넣음"))
        if ok:
            break
        # 부딪힘·막힘이면 낮춰서, 바닥에 먼저 닿아 얕으면 오히려 올려서 다시 (낮추면 더 얕아짐 — 153137)
        K_next = K + [0, 0, CFG["retry_down"]] if r1 == "floor" else K - [0, 0, CFG["retry_down"]]
        if n_try == CFG["retry_n"] or not (floor + CFG["retry_min_dz"] <= K_next[2] <= floor + 12.0):
            break
        # 시작점으로 물러나서(손가락 방향 그대로) 겨냥점을 낮춘 선의 시작점으로
        a, _ = tip()
        lin(-(float((a - K) @ x) + CFG["pre_back"]) * x)
        K = K_next
        lin_to(K - CFG["pre_back"] * x)
        log("  %s 겨냥점 %.1fmm %s 다시 (바닥 +%.1f)" % ("↑" if r1 == "floor" else "↓", CFG["retry_down"],
                                                    "올려" if r1 == "floor" else "낮춰", K[2] - floor))
    snap(run, "2_inserted")
    p, q = tip()
    res = {"pre": pre, "result": tries[-1]["result"], "tries": tries, "end_tip": p, "end_s": s_of(p),
           "joints": q, "trace": trace}
    log("넣기 끝: %s, 손끝 %s, 겨냥점 뒤 %.1fmm (시도 %d번)" % (res["result"], p.round(1), -s_of(p), len(tries)))
    if not tries[-1]["ok"]:
        res["shallow"] = True
        jdump(res, os.path.join(run, "insert.json"))
        log("못 넣음 → 벌리지 않고 뺌")
        a, _ = tip()
        lin(-(float((a - K) @ x) + CFG["pre_back"]) * x)
        lin([0, 0, 40])
        raise RuntimeError("넣기 실패 (잡기 안 함)")
    jdump(res, os.path.join(run, "insert.json"))
    return res


def step_open(run):
    """③ 벌리기: 완전 벌림 → q6<grip_q6(구멍 양끝에 걸려 83N) 이면 잡힘. 들지는 않음."""
    p = os.path.join(run, "insert.json")
    if os.path.exists(p) and json.load(open(p)).get("shallow"):
        raise RuntimeError("마지막 넣기가 실패 — 벌리지 않음")
    ensure_connected()
    q6, f6 = grip(True)
    ok = q6 < CFG["grip_q6"]
    log("벌림: q6 %.4f  힘 %.1fN → %s" % (q6, f6, "잡힘" if ok else "안 잡힘"))
    snap(run, "3_opened")
    try:
        call("POST", "/jrec", {"on": False})
    except RuntimeError:
        pass
    res = {"open_q6": q6, "open_f6": f6, "gripped": ok}
    jdump(res, os.path.join(run, "grip.json"))
    return res


def step_retract(run):
    """G1x_END → G1x: 손가락 방향 그대로 시작점까지 빼고 위로 40mm (잡은 채로)."""
    ap_ = json.load(open(os.path.join(run, "approach.json")))
    pre, x = np.array(ap_["pre"]), np.array(ap_["x"])
    a, _ = tip()
    lin(pre - a)
    lin([0, 0, 40])
    st = status()
    q6, f6 = float(st["joints"][6]), float((st.get("ext_efforts") or [0] * 7)[6])
    log("빼기 끝 %s, q6 %.4f 힘 %.1fN → %s" % (tip()[0].round(1), q6, f6, "들고 있음" if q6 < CFG["grip_q6"] else "놓침"))


def step_lift(run, lift=40.0):
    """④ 들기: 위로 lift mm → 그래도 걸려 있으면 들고 있음."""
    ensure_connected()
    gp = os.path.join(run, "grip.json")
    res = json.load(open(gp)) if os.path.exists(gp) else {}
    lin([0, 0, lift])
    st = status()
    q6b, f6b = float(st["joints"][6]), float((st.get("ext_efforts") or [0] * 7)[6])
    held = q6b < CFG["grip_q6"]
    log("들어올림 %.0fmm 후: q6 %.4f  힘 %.1fN → %s" % (lift, q6b, f6b, "들고 있음" if held else "놓침"))
    snap(run, "4_lifted")
    try:
        img = cv2.imread(os.path.join(run, "snap_4_lifted.png"))
        cv2.imwrite(os.path.join(run, "grip.png"), img)
    except Exception:
        pass
    res.update(lift_q6=q6b, lift_f6=f6b, held=held)
    jdump(res, gp)
    return res


def step_release(run, down=35.0):
    """내려놓기: 넣은 끝 높이까지만 내림(② 가 들지 않고 끝나므로 이미 그 높이면 안 내림),
    기록이 없으면 바닥 +3mm 아래로 안 내림. (15:38 이미 바닥인데 35mm 더 내려 눌렀음)"""
    a, _ = tip()
    ins, apj = os.path.join(run, "insert.json"), os.path.join(run, "approach.json")
    if os.path.exists(ins):
        # 손끝이 넣은 끝 자리(좌우)에 없으면 내리지 않음 — 15:45 홈으로 간 뒤 실행돼 홈에서 260mm 내려 박음
        e = np.asarray(json.load(open(ins))["end_tip"], float)
        off = float(np.linalg.norm(a[:2] - e[:2]))
        if off > 15.0:
            raise RuntimeError("내려놓기 중단: 손끝이 넣은 자리에서 %.0fmm 떨어져 있음 (홈으로 갔거나 손으로 옮김)" % off)
    if os.path.exists(ins) and not json.load(open(ins)).get("shallow"):
        end_z = float(json.load(open(ins))["end_tip"][2])
        down = max(0.0, a[2] - end_z)
    elif os.path.exists(apj):
        down = max(0.0, min(down, a[2] - (float(json.load(open(apj))["floor_z"]) + 3.0)))
    log("내려놓기: 지금 손끝 높이 %.1f → %.1fmm 내림" % (a[2], down))
    if down > 0.5:
        lin_safe([0, 0, -down], label="내려놓기 내리기")
    q6, f6 = grip(False)
    log("닫음(놓기) q6 %.4f" % q6)
    p = os.path.join(run, "look.json")
    # 닫은 손가락으로 바로 빼면 구멍 아래 턱에 걸려 앵커를 9mm 끌고 나옴(171029→171645) → 먼저 3mm 들고 뺌
    lin([0, 0, 3.0])
    x_ = json.load(open(ins)).get("x") if os.path.exists(ins) else None
    if x_ is not None:                                   # anchor_fixed 실행: 넣은 방향이 insert.json 에 있음
        lin(-40 * np.array(x_))
    elif os.path.exists(p):
        look = json.load(open(p))
        _, x, h, _ = plan_insert(look)
        lin(-40 * x)
    lin([0, 0, 50])
    log("빠짐 %s" % tip()[0].round(1))


def step_calib():
    ensure_connected()
    move(SURVEY, "survey")
    out = new_run_dir("calib")
    img, dep, intr = grab(os.path.join(out, "calib.npz"))
    q = status()["joints"]
    (u, v), d = find_fingertip(dep)
    K, dist = handeye.intrinsics_K(intr)
    nrm = cv2.undistortPoints(np.array([[[u, v]]], np.float64), K, dist).reshape(2)
    X = X_raw()
    tip_l6 = np.linalg.inv(handeye.link6_T(q[:6])) @ np.r_[wxai_kin.fk(q[:6])[0], 1]
    # 깊이는 X_best 예측값을 쓰고(높이는 12-02 터치로 2mm 안 확인) 픽셀 방향만 실측으로 → 좌우 보정만
    pred = np.linalg.inv(X) @ tip_l6
    P_cam = np.r_[nrm * pred[2], pred[2]]
    Xc = X.copy()
    Xc[:3, 3] = tip_l6[:3] - X[:3, :3] @ P_cam
    shift = (Xc[:3, 3] - X[:3, 3]) * 1000
    jdump({"X": Xc, "X_best": X, "tip_px": [u, v], "tip_depth_m": d, "tip_cam_mm": P_cam * 1000,
           "shift_mm": shift, "time": time.strftime("%Y-%m-%d %H:%M:%S"), "joints": q}, CALIB)
    vis = img.copy()
    cv2.drawMarker(vis, (u, v), (0, 0, 255), cv2.MARKER_CROSS, 20, 2)
    cv2.imwrite(os.path.join(out, "calib.png"), vis)
    log("손끝 픽셀 (%d,%d) 깊이 %.1fmm → X 평행이동 보정 %s mm (link6 기준)" % (u, v, d * 1000, shift.round(1)))


def main():
    ap = argparse.ArgumentParser(description="앵커 C 자동 잡기: ① approach(접근=G1x) ② insert(밀고 그리퍼 열기=G1x_END·잡기). all = ①+②")
    ap.add_argument("step", choices=["approach", "insert", "open", "retract", "lift", "all", "find", "look", "look_far", "go_pre",
                                     "release", "calib"])
    ap.add_argument("--run", default="")
    ap.add_argument("--kid", choices=["model", "cv"], default=None, help="콩팥 찾기 방식 (기본 CFG)")
    ap.add_argument("--idx", type=int, default=0)
    ap.add_argument("--dry", action="store_true")
    ap.add_argument("--down", type=float, default=35.0, help="release 때 먼저 내리는 높이 mm")
    a = ap.parse_args()
    if a.kid:
        CFG["kid"] = a.kid
    if a.step == "calib":
        return step_calib()
    if a.step in ("approach", "all", "find"):
        run = new_run_dir()
    else:
        run = a.run or last_run_dir()
    log("실행 폴더", run)
    if a.step in ("approach", "all", "find"):
        step_find(run)
    if a.step in ("approach", "all", "look"):
        step_look_near(run, a.idx, a.dry)          # 사용자 알려준 자세 기준 가까이 보기 (멀리 보기는 look_far)
    if a.step == "look_far":
        step_look(run, a.idx, a.dry)
    if a.step in ("approach", "all", "go_pre"):
        step_go_pre(run, a.dry)
    if a.dry:
        return
    if a.step in ("insert", "all"):                # ② 밀고 그리퍼 열기 (= G1x → G1x_END → 잡기)
        step_thrust(run)
        step_open(run)
    if a.step == "open":
        step_open(run)
    if a.step == "retract":                        # 시험용: G1x_END → G1x → 위 (로봇 서버에선 기존 순서)
        step_retract(run)
    if a.step == "lift":
        step_lift(run)
    if a.step == "release":
        step_release(run, down=a.down)


if __name__ == "__main__":
    main()
