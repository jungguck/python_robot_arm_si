# 앵커가 늘 같은 자리에 올 때: 성공한 실행의 관절을 기억해 그대로 접근·넣기·열기 (12-03 17:15).
# 넣기 전 확인(--check): top(기본) = 위에서 한 장 → 앵커 있나·앵커 C 인가(A/B/C 모델)·저장 자리 ±4mm·±4° 인가
#                        near = 앵커 앞 가까이 보기 → 콩팥 모델 ±3mm / none = 관절만
# 컨베이어마다 따로 저장: --slot g1a(컨베이어1, 기본) / g1b(컨베이어2) → teach_anchor_<slot>.json
#   python anchor_fixed.py teach [--slot g1a|g1b] [--run 실행폴더]   # 성공한 실행(기본: 마지막으로 잡힌 것)을 기준으로 저장
#   python anchor_fixed.py approach                 # ① 확인 자세 → 사진 확인 → 집기 직전 자세
#   python anchor_fixed.py insert                   # ② 기억한 끝까지 직선으로 밀기 → 그리퍼 열기
#   python anchor_fixed.py all                      # ①+②
import argparse, json, math, os, time
import numpy as np
from anchor_lib import *  # noqa
import anchor_pick as AP

TEACH = os.path.join(DATA, "teach_anchor_g1a.json")   # 컨베이어마다 따로: --slot g1a(컨베이어1) / g1b(컨베이어2)
TOL_MM = 3.0            # 기준 사진과 콩팥 가운데 차이 허용 (좌우·위아래 각각, mm)


def fk_tip(q):
    return wxai_kin.fk(list(q)[:6])[0] * 1000


def model_center(img):
    d = AP.kid_model_detect(img)
    if not d:
        return None, 0.0
    d = [x for x in d if x["score"] >= AP.CFG["kid_min_score"]]
    if not d:
        return None, 0.0
    return np.array(d[0]["center"]), d[0]["score"]


TOP_TOL_MM = 4.0        # 위에서 본 앵커 앞면 가운데 차이 허용 (mm)
TOP_TOL_DEG = 4.0       # 위에서 본 넣는 방위 차이 허용 (°)


def abc_detect(img):
    """trossen 서버 /abc: 앵커 종류 A/B/C 검출 (점수 높은 순). 실패하면 None."""
    import urllib.request
    ok, buf = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 95])
    url = AP.CFG["kid_url"].rsplit("/", 1)[0] + "/abc"
    try:
        t0 = time.time()
        r = json.loads(urllib.request.urlopen(urllib.request.Request(url, data=buf.tobytes(),
                       headers={"Content-Type": "image/jpeg"}), timeout=10).read().decode())
        log("종류 모델: 앵커 C %s (%.2f초)" % ([round(d["score"], 2) for d in r if d["cls"] == "anchor_C"], time.time() - t0))
        return r
    except Exception as e:
        log("종류 모델 서버 실패: %s" % e)
        return None


def check_top(run, t):
    """위에서 사진 한 장: 앵커 있나 · 앵커 C 인가 · 저장한 자리(±4mm, ±4°)인가."""
    if t.get("top_front") is None:
        raise RuntimeError("저장값에 위에서 본 자리가 없음 → 다시 저장")
    f = AP.step_find(run)                                  # survey 자세로 가서 찍고 앵커 찾기 (find.png)
    an = min(f["anchors"], key=lambda a: np.hypot(*(np.array(a["front"]) - t["top_front"])))
    d = np.array(an["front"]) - np.array(t["top_front"])
    daz = ((an["approach_az"] - t["top_az"]) + 180) % 360 - 180
    z = np.load(os.path.join(run, "find.npz"))
    dets = abc_detect(z["color"])
    if dets is None:
        raise RuntimeError("종류 모델 서버에 연결 안 됨 → 멈춤 (종류 확인 못 함)")
    bx, by, bw, bh = an["bbox"]
    inside = [x for x in dets if x["score"] >= 0.5 and bx - 15 <= (x["bbox"][0] + x["bbox"][2]) / 2 <= bx + bw + 15
              and by - 15 <= (x["bbox"][1] + x["bbox"][3]) / 2 <= by + bh + 15]
    cls = inside[0]["cls"] if inside else None
    res = {"cls": cls, "score": inside[0]["score"] if inside else 0.0, "d_mm": d.tolist(), "d_az": float(daz),
           "front": an["front"], "ok": bool(cls == "anchor_C" and np.hypot(*d) <= TOP_TOL_MM and abs(daz) <= TOP_TOL_DEG)}
    jdump(res, os.path.join(run, "check.json"))
    log("위에서 확인: 종류 %s (%.2f), 앞면 차이 (%+.1f, %+.1f)mm = %.1fmm, 방위 %+.1f° (허용 %.0fmm·%.0f°) → %s" % (
        cls, res["score"], d[0], d[1], np.hypot(*d), daz, TOP_TOL_MM, TOP_TOL_DEG, "진행" if res["ok"] else "멈춤"))
    if cls != "anchor_C":
        raise RuntimeError("앵커 C 가 아님 (%s) → 멈춤" % cls)
    if not res["ok"]:
        raise RuntimeError("앵커가 저장한 자리에서 벗어남 (%.1fmm, %+.1f°) → 멈춤 (①+② 전체로 다시 잡고 저장)" % (np.hypot(*d), daz))


def teach(run):
    if not run:
        ds = sorted(x for x in os.listdir(DATA) if x[:2] == "20" and os.path.exists(os.path.join(DATA, x, "grip.json")))
        ds = [x for x in ds if json.load(open(os.path.join(DATA, x, "grip.json"))).get("gripped")
              and os.path.exists(os.path.join(DATA, x, "approach.json"))]          # 저장값 잡기(_fixed) 실행은 제외
        if not ds:
            raise RuntimeError("잡힌 실행이 없음 → 먼저 ①+② 전체로 잡기")
        run = os.path.join(DATA, ds[-1])
    ap_ = json.load(open(os.path.join(run, "approach.json")))
    ins = json.load(open(os.path.join(run, "insert.json")))
    lk = json.load(open(os.path.join(run, "look.json")))
    z = np.load(os.path.join(run, "look.npz"))
    c, sc = model_center(z["color"])
    if c is None:
        log("기준 사진에서 콩팥 모델 결과 없음 (서버 꺼짐?) → 관절만 저장, 사진 확인은 못 씀")
    q_look, q_pre, q_end = lk["joints"][:6], ap_["q_pre"][:6], ins["joints"][:6]
    # 위로 40mm 자세 (같은 손목 방향): 가까이 보기는 37.4°·위에서 본 방위, 집기 직전은 38°·넣는 방위
    T_look, T_pre = fk_tip(q_look), fk_tip(q_pre)
    best = None
    for pitch in (CFG_P for CFG_P in (AP.CFG["teach_pitch"], 37.4, 40.0, 43.0, 45.0)):
        q, _, _, ok = ik_pose(T_look, lk["coarse_az"], pitch, seeds=[q_look])
        if ok:
            e = max(abs(a - b) for a, b in zip(q, q_look))
            if best is None or e < best[0]:
                best = (e, pitch)
    if best is None or math.degrees(best[0]) > 2:
        raise RuntimeError("가까이 보기 자세의 각도를 못 맞춤")
    q_look_up, _, _, ok1 = ik_pose(T_look + [0, 0, 40], lk["coarse_az"], best[1], seeds=[q_look])
    q_pre_up, _, _, ok2 = ik_pose(T_pre + [0, 0, 40], ap_["az"], ap_["pitch"], seeds=[q_pre])
    if not (ok1 and ok2):
        raise RuntimeError("위 40mm 자세 IK 실패")
    t = {"from_run": os.path.basename(run), "time": time.strftime("%Y-%m-%d %H:%M:%S"),
         "q_look": q_look, "q_look_up": list(q_look_up), "q_pre": q_pre, "q_pre_up": list(q_pre_up), "q_end": q_end,
         "tip_look": T_look, "tip_pre": T_pre, "tip_end": fk_tip(q_end), "x": ap_["x"], "floor_z": ap_["floor_z"],
         "ref_kid_px": None if c is None else c, "ref_score": sc, "rim_depth_mm": lk["rim_depth_mm"], "look_pitch": best[1]}
    f = json.load(open(os.path.join(run, "find.json")))          # 위에서 본 앵커 자리 (위에서 확인용)
    an = f["anchors"][0]
    t.update(top_center=an["center"], top_front=an["front"], top_az=an["approach_az"], top_floor=f["floor_z"])
    jdump(t, TEACH)
    log("기준 저장 %s ← %s" % (TEACH, t["from_run"]))
    log("  콩팥 기준 픽셀 %s (점수 %.2f), 집기 직전 %s → 끝 %s" % (None if c is None else np.round(c, 1), sc, np.round(T_pre, 1),
                                                       np.round(t["tip_end"], 1)))


def step_approach(run, check="top"):
    t = json.load(open(TEACH))
    ensure_connected()
    anchor_profile()
    grip(False)
    p, _ = tip()
    if p[2] < 40:
        lin([0, 0, 40])
    if check == "top":                                  # 위에서 한 장: 있나·C 인가·자리 맞나 → 바로 집기 직전
        check_top(run, t)
        check = "none"
    if check == "none":                                 # 관절만 그대로
        move(t["q_pre_up"], "pre_up")
        move(t["q_pre"], "pre")
        log("집기 직전 자세 도착 %s (기준과 %.1fmm)" % (tip()[0].round(1), np.linalg.norm(tip()[0] - t["tip_pre"])))
        return
    if t.get("ref_kid_px") is None:
        raise RuntimeError("저장값에 사진 기준이 없음 → 사진 확인 끄고 실행하거나 모델 서버 켜고 다시 저장")
    move(t["q_look_up"], "look_up")
    move(t["q_look"], "look")
    time.sleep(0.3)
    img, dep, intr = grab(os.path.join(run, "look.npz"), n=3)
    cv2.imwrite(os.path.join(run, "look.png"), img)
    c, sc = model_center(img)
    move(t["q_look_up"], "look_up_back")
    if c is None:
        raise RuntimeError("확인 사진에서 콩팥을 못 찾음 → 멈춤 (앵커 없음/많이 어긋남)")
    mmpx = t["rim_depth_mm"] / intr["fx"]
    du, dv = (c - np.array(t["ref_kid_px"])) * mmpx
    res = {"kid_px": c, "score": sc, "d_mm": [float(du), float(dv)], "ok": bool(abs(du) <= TOL_MM and abs(dv) <= TOL_MM)}
    jdump(res, os.path.join(run, "check.json"))
    log("콩팥 확인: 점수 %.2f, 기준과 좌우 %+.1fmm · 위아래 %+.1fmm (허용 ±%.0f) → %s" % (
        sc, du, dv, TOL_MM, "진행" if res["ok"] else "멈춤"))
    if not res["ok"]:
        raise RuntimeError("앵커가 기준 자리에서 벗어남 (좌우 %+.1f, 위아래 %+.1fmm) → 멈춤" % (du, dv))
    move(t["q_pre_up"], "pre_up")
    move(t["q_pre"], "pre")
    log("집기 직전 자세 도착 %s (기준과 %.1fmm)" % (tip()[0].round(1), np.linalg.norm(tip()[0] - t["tip_pre"])))


def step_insert(run):
    t = json.load(open(TEACH))
    p, _ = tip()
    if np.linalg.norm(p - np.array(t["tip_pre"])) > 6:
        raise RuntimeError("집기 직전 자세가 아님 → approach 먼저")
    d = np.array(t["tip_end"]) - p
    x = np.array(t["x"])
    # 끝 8mm 앞까지 한 번, 나머지 한 번 (3mm씩 안 감 — 자리가 같으니 확인 생략)
    first = d - 8.0 * x
    lin_safe(list(first), tol=8, label="넣기 앞")
    lin_safe(list(np.array(t["tip_end"]) - tip()[0]), tol=8, label="넣기 끝")
    e, _ = tip()
    log("넣기 끝 %s (기준과 %.1fmm)" % (e.round(1), np.linalg.norm(e - t["tip_end"])))
    q6, f6 = grip(True)
    ok = q6 < AP.CFG["grip_q6"]
    jdump({"open_q6": q6, "open_f6": f6, "gripped": ok, "end_tip": e}, os.path.join(run, "grip.json"))
    jdump({"end_tip": e, "result": "ok", "fixed": True, "x": t["x"]}, os.path.join(run, "insert.json"))
    log("벌림: q6 %.4f 힘 %.1fN → %s" % (q6, f6, "잡힘" if ok else "안 잡힘"))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("step", choices=["teach", "approach", "insert", "all"])
    ap.add_argument("--run", default="")
    ap.add_argument("--slot", choices=["g1a", "g1b"], default="g1a", help="컨베이어1=g1a, 컨베이어2=g1b")
    ap.add_argument("--no-check", action="store_true", help="사진 확인 없이 관절만")
    ap.add_argument("--check", choices=["top", "near", "none"], default="top",
                    help="top: 위에서 한 장(종류·자리) / near: 앵커 앞 가까이 보기(콩팥) / none: 관절만")
    a = ap.parse_args()
    global TEACH
    TEACH = os.path.join(DATA, "teach_anchor_%s.json" % a.slot)
    log("저장 값: %s (%s)" % (os.path.basename(TEACH), "컨베이어1" if a.slot == "g1a" else "컨베이어2"))
    if a.step != "teach" and not os.path.exists(TEACH):
        raise RuntimeError("%s 저장 값 없음 → 그 컨베이어에서 anchor_pick.py all 로 잡고 anchor_fixed.py teach --slot %s" % (a.slot, a.slot))
    if a.step == "teach":
        return teach(a.run)
    t0 = time.time()
    if a.step in ("approach", "all"):
        run = new_run_dir("fixed")
        log("실행 폴더 " + run)
        step_approach(run, check="none" if a.no_check else a.check)
    else:
        run = a.run or sorted(os.path.join(DATA, x) for x in os.listdir(DATA) if x.endswith("_fixed"))[-1]
    if a.step in ("insert", "all"):
        step_insert(run)
    log("걸린 시간 %.1f초" % (time.time() - t0))


if __name__ == "__main__":
    main()
