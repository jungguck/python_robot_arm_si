# 009 앵커 C 자동 잡기 — 티칭 없이, ① 접근 ② 넣기 ③ 벌리기 ④ 들기.
#
#   1단계 approach : 앵커 발견 → 집기 직전 자세까지
#       find   위(탐색 자세)에서 컬러+깊이 → 바닥보다 5mm 높은 검은 덩어리 = 앵커, 대략 위치·방향
#       look   앵커 앞으로 가서 낮게 정면 사진 → 앵커 윤곽 → 아래 가운데 콩팥 구멍 → 겨냥점·방향
#              (좌우 = 사진 속 손끝 기준 보정, 깊이 = D405 실측, 높이 = 바닥 + entry_dz)
#       go_pre 겨냥선(손가락 방향 30°, 각도 안 닿으면 33~40°) 위 25mm 앞으로 이동, 그리퍼 앵커용 닫힘
#   ② insert : 그 자리에서 손가락 방향으로 3mm 씩, 겨냥선에서 벗어난 만큼 되돌림. 겨냥점 지나 15mm 면 멈춤.
#              막히면 1mm 물러나 다시(2번), 바닥 닿으면 정지.
#              앞면 지날 때 한 걸음이 1.5mm 도 못 가면 '부딪힘' → 바로 멈춤
#              못 넣으면(부딪힘·막힘·8mm 보다 얕음) 시작점으로 물러나 겨냥점 2mm 낮춰 다시(최대 2번), 끝까지 안 되면 뺌
#   ③ open   : 완전 벌림 → q6<0.025(83N 걸림)면 잡힘 (들지 않음)
#   ④ lift   : 40mm 들기 → 걸려 있으면 들고 있음
#   all = ①~④,  release = 내려놓고 빼기
#
# 실행: /home/samsong/wxai_venv/bin/python anchor_pick.py approach   (다음) ... insert [--run 폴더]
# 결과: ~/anchor_auto_data/<시각>/ (사진·깊이·json, 단계마다 snap_*)
import argparse, json, math, os, sys, time
import numpy as np
import cv2
from anchor_lib import *  # noqa

CFG = {
    "work_x": (-65, 80), "work_y": (-440, -215),   # 통 바닥(베이스 mm)
    "dark_v": 70,                                  # 앵커(검정) 밝기 상한
    "min_h": 5.0,                                  # 바닥보다 이만큼 높아야 물체
    "pitch": 30.0,                                 # 넣는 각도 (손가락 아래로)
    "view_back": 60.0,                             # 보기 자세: 구멍에서 손가락축 뒤로
    "pre_s": 25.0, "pre_dz": 15.0,                 # 넣기 시작: 앞면 앞 25mm, 바닥 위 15mm
    "entry_dz": 6.5,                               # 겨냥 높이: 바닥 위 6.5mm (9 는 132516·132834 에서 연달아 앞면에 부딪힘, 6.5 에서 들어감)
    "pre_back": 25.0,                              # 겨냥점에서 손가락 방향으로 25mm 앞에서 시작
    "tip_stop_dz": 0.0,                            # 손끝이 바닥 높이면 멈춤 (안전)
    "depth_along": 15.0,                           # 겨냥점 지나 손가락 방향으로 15mm 들어가면 멈춤
    "down_dz": 3.5,                                # 손가락축으로 내려가 바닥 위 이 높이에서 멈춤, 밀 때도 이 높이 유지
    "push_to_s": -26.0,                            # 수평으로 구멍 추정점 뒤 26mm 까지 (32 는 앵커를 밀어 버림) (12-02: 비전 깊이가 15mm 가깝게 봄)
    "step": 3.0, "jam": 0.5,                       # 밀기 한 번 3mm, 50% 못 가는 게 2번 연속이면 막힘
    "hit_win": (-4.0, 8.0),                        # 겨냥점 기준 이 구간(손가락 방향 mm)에서
    "hit_adv": 1.0,                                # 한 걸음이 1.0mm 도 못 가면 부딪힘 (실제 부딪힘 0.7·0.9)
    "hit_avg2": 1.6,                               # 또는 최근 두 걸음 평균이 1.6mm 미만
    "retry_n": 2,                                  # 못 넣으면 겨냥점 낮춰 다시 (최대 2번)
    "retry_down": 2.0,                             # 다시 넣을 때 낮추는 양 mm
    "retry_min_dz": 3.0,                           # 겨냥 높이는 바닥 +3mm 아래로 안 내림
    "min_depth_s": -8.0,                           # 구멍점 뒤 8mm 보다 얕으면 벌리지 않음
    "grip_q6": 0.025,                              # 벌린 뒤 이보다 작으면 잡힘
}


# ── find ─────────────────────────────────────────────────────────────────
def detect_anchors(img, B):
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    x, y, z = B[..., 0], B[..., 1], B[..., 2]
    fin = np.isfinite(z)
    inside = fin & (x > CFG["work_x"][0]) & (x < CFG["work_x"][1]) & (y > CFG["work_y"][0]) & (y < CFG["work_y"][1])
    green = (hsv[..., 0] > 60) & (hsv[..., 0] < 100) & (hsv[..., 1] > 60)
    fl = inside & green
    if fl.sum() < 2000:
        raise RuntimeError("통 바닥(초록)이 안 보임")
    floor = float(np.median(z[fl]))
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
def view_pose_for(k, az):
    for pitch in (CFG["pitch"], 35.0, 40.0, 45.0):
        R, x = R_of(az, pitch)
        p_view = k - CFG["view_back"] * x
        q_view, ep, eo, ok = ik_pose(p_view, az, pitch, seeds=[SEED_LOW])
        q_above, ep2, eo2, ok2 = ik_pose(p_view + [0, 0, 50], az, pitch, seeds=[q_view])
        if ok and ok2:
            log("보기 각도 %.0f°" % pitch)
            return p_view, q_view, q_above, True
    return p_view, q_view, q_above, False


def step_look(run, idx=0, dry=False):
    f = json.load(open(os.path.join(run, "find.json")))
    a, floor = f["anchors"][idx], f["floor_z"]
    k = np.array(a["front"] + [floor + 10])
    az = a["approach_az"]
    p_view, q_view, q_above, ok = view_pose_for(k, az)
    log("보기: 구멍 추정 %s 방위 %.1f → 손끝 %s IK %s" % (k.round(1), az, p_view.round(1), ok))
    if not ok:
        raise RuntimeError("보기 자세 IK 실패 (앵커가 너무 멀거나 방향이 안 맞음)")
    if dry:
        return
    ensure_connected()
    if status()["joints"][6] > 0.01:
        a, _ = tip()
        if a[2] < 0:
            lin([0, 0, 30])
    anchor_profile()
    grip(False)
    move(q_above, "look_above")
    lin_to(p_view)
    lin([0, 0, -20])                                 # 구멍이 정면으로 보이게 낮춤
    time.sleep(0.5)
    img, dep, intr = grab(os.path.join(run, "look.npz"))
    q = status()["joints"]
    res = analyze_look(run, img, dep, intr, q, floor, k, az)
    return res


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


def analyze_look(run, img, dep, intr, q, floor, k, az, tag="look"):
    """낮게 내려 정면으로 본 사진에서 앵커와 콩팥 구멍을 찾는다.
    좌우: 같은 사진 속 손끝 픽셀 기준(12-02 성공 방식). 깊이: D405 실측. 방향: 구멍 둘레 앞면 점 직선맞춤."""
    T = cam_T(q, X_raw())
    B, C = cloud(dep, intr, T)
    x, y, z = B[..., 0], B[..., 1], B[..., 2]
    fin = np.isfinite(z) & (C[..., 2] > 140)                  # 손가락(가까움) 제외
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    near = fin & (np.hypot(x - k[0], y - k[1]) < 120)
    # 1) 이 사진 안에서 바닥 평면 (초록 매트)
    green = near & (hsv[..., 0] > 60) & (hsv[..., 0] < 100) & (hsv[..., 1] > 60) & (np.abs(z - floor) < 15)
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
    # 위에서 찾은 앵커 위치(k)에 가장 가까운 큰 덩어리
    best = None
    for i in range(1, n):
        if st[i, 4] < 300:
            continue
        sel = (lab == i) & np.isfinite(x)
        dk = float(np.hypot(np.median(x[sel]) - k[0], np.median(y[sel]) - k[1]))
        if best is None or dk < best[0]:
            best = (dk, i)
    if best is None:
        raise RuntimeError("앵커가 안 보임")
    ia = best[1]
    A = (lab == ia).astype(np.uint8)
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
    (ut, vt), dt = find_fingertip(dep, 0.15)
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
    res = {"joints": q, "floor_z": floor, "floor_plane": coef, "kidney_px": [uk, vk], "kidney_px_size": [int(hw), int(hh)],
           "kidney_mm_size": [hw * mmpx, hh * mmpx], "rim_depth_mm": d_rim, "tip_px": [ut, vt], "tip_offset_px": off,
           "kidney_xyz": P, "kidney_xyz_nocorr": P0, "face_c": P[:2], "face_n": nrm, "face_az": az_face,
           "insert_az": use_az, "kidney_size_mm": kid_size, "kidney_h_above_floor": kid_h, "aim_xy": aim, "coarse_k": k, "coarse_az": az, "anchor_bbox": [bx, by, bw, bh]}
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
    K = np.r_[aim, floor + CFG["entry_dz"]]
    pre = K - CFG["pre_back"] * x
    return pre, x, h, R


# ══ 1단계: 접근 — 앵커 발견 → 집기 직전 자세(겨냥선 위 25mm 앞)까지 ══════════════════════
def step_go_pre(run, dry=False):
    """look 결과로 겨냥선을 정하고 그 시작점(pre)으로 간다. 결과 approach.json (2단계가 읽음)."""
    look = json.load(open(os.path.join(run, "look.json")))
    for pitch in (30.0, 33.0, 35.0, 38.0, 40.0):           # 가까운 앵커는 낮은 각도가 안 닿음(J2 한계)
        CFG["pitch"] = pitch
        pre, x, h, _ = plan_insert(look)
        _, _, _, okp = ik_pose(pre, look["insert_az"], pitch)
        _, _, _, oku = ik_pose(pre + [0, 0, 40], look["insert_az"], pitch)
        if okp and oku:
            break
    floor = look["floor_z"]
    aim = np.array(look.get("aim_xy") or look["kidney_xyz"][:2])
    K = np.r_[aim, floor + CFG["entry_dz"]]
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
    lin_to(pre)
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
        ok = r1 not in ("jam", "hit") and s_of(p) <= CFG["min_depth_s"]
        tries.append({"K": K, "result": r1, "end_tip": p, "end_s": s_of(p), "ok": ok})
        log("넣기 %d번째: %s, 겨냥 높이 바닥 +%.1f, 겨냥점 뒤 %.1fmm → %s" % (
            n_try + 1, r1, K[2] - floor, -s_of(p), "됨" if ok else "못 넣음"))
        if ok:
            break
        K_next = K - [0, 0, CFG["retry_down"]]
        if n_try == CFG["retry_n"] or K_next[2] < floor + CFG["retry_min_dz"]:
            break
        # 시작점으로 물러나서(손가락 방향 그대로) 겨냥점을 낮춘 선의 시작점으로
        a, _ = tip()
        lin(-(float((a - K) @ x) + CFG["pre_back"]) * x)
        K = K_next
        lin_to(K - CFG["pre_back"] * x)
        log("  ↓ 겨냥점 %.1fmm 낮춰 다시 (바닥 +%.1f)" % (CFG["retry_down"], K[2] - floor))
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
    if down:
        lin([0, 0, -down])
    q6, f6 = grip(False)
    log("닫음(놓기) q6 %.4f" % q6)
    p = os.path.join(run, "look.json")
    if os.path.exists(p):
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
    ap = argparse.ArgumentParser(description="앵커 C 자동 잡기: ① approach ② insert ③ open ④ lift (all = ①~④)")
    ap.add_argument("step", choices=["approach", "insert", "open", "lift", "all", "find", "look", "go_pre",
                                     "release", "calib"])
    ap.add_argument("--run", default="")
    ap.add_argument("--idx", type=int, default=0)
    ap.add_argument("--dry", action="store_true")
    ap.add_argument("--down", type=float, default=35.0, help="release 때 먼저 내리는 높이 mm")
    a = ap.parse_args()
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
        step_look(run, a.idx, a.dry)
    if a.step in ("approach", "all", "go_pre"):
        step_go_pre(run, a.dry)
    if a.dry:
        return
    if a.step in ("insert", "all"):
        step_thrust(run)
    if a.step in ("open", "all"):
        step_open(run)
    if a.step in ("lift", "all"):
        step_lift(run)
    if a.step == "release":
        step_release(run, down=a.down)


if __name__ == "__main__":
    main()
