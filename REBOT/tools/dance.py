# -*- coding: utf-8 -*-
"""칼춤 2종. plan = 계산만, run = 실제 이동.
사용: dance.py plan|run  OPEN|FOLD  [반복횟수]"""
import os, sys, math, json, time, urllib.request
import numpy as np
REPO = os.path.expanduser("~/rebot_ws/reBotArm_control_py")
sys.path.insert(0, REPO); os.chdir(REPO)
import pinocchio as pin

URDF = "urdf/RS/urdf/ReBot_Arm_RS.urdf"
model, cm, vm = pin.buildModelsFromUrdf(URDF, os.path.dirname(URDF))
d = model.createData()
cm.addAllCollisionPairs(); cd = cm.createData()
fid = model.getFrameId("gripper_right")
LIM = [(-160, 160), (0, 180), (0, 180), (-90, 90), (-90, 90), (-160, 160)]
STEP_MAX = 55.0          # 한 /move 당 한 관절 최대 (서버 한계 70° 아래로)
BASE = "http://127.0.0.1:8421"

OPEN = [("준비(홈)",      [  0,  45,  60,   0,   0,   0]),
        ("오른쪽 베기",   [-55,  40,  45,  20,   0,  60]),
        ("위로 올려치기", [-30,  20,  35, -10,  40, -60]),
        ("왼쪽 베기",     [ 55,  40,  45,  20,   0,  60]),
        ("앞으로 찌르기", [  0,  30,  30,   0,   0,   0]),
        ("크게 위로",     [  0,  15,  25, -20,  60,  90]),
        ("홈",            [  0,  45,  60,   0,   0,   0])]
FOLD = [("준비(무부하)",  [  0,  90, 158,  15,   0,   0]),
        ("오른쪽 휘두름", [-60,  88, 152,  28,  55,  80]),
        ("손목 꺾기",     [-60,  95, 160,   5, -55, -80]),
        ("정면 치기",     [  0,  85, 148,  35,   0,  90]),
        ("왼쪽 휘두름",   [ 60,  88, 152,  28, -55,  80]),
        ("손목 되꺾기",   [ 60,  95, 160,   5,  55, -80]),
        ("준비(무부하)",  [  0,  90, 158,  15,   0,   0])]

def coll_pairs(deg):
    q = np.zeros(model.nq)
    for i, v in enumerate(deg):
        q[i] = math.radians(v)
    pin.updateGeometryPlacements(model, d, cm, cd, q)
    pin.computeCollisions(cm, cd, False)
    return {k for k in range(len(cm.collisionPairs)) if cd.collisionResults[k].isCollision()}

HOME_PAIRS = coll_pairs([0, 45, 60, 0, 0, 0]) | coll_pairs([0, 90, 158, 15, 0, 0])

def check(deg):
    """한계 밖 관절, 홈/무부하에 없던 새 충돌쌍, 끝점, 중력토크"""
    bad = [i for i in range(6) if not (LIM[i][0] <= deg[i] <= LIM[i][1])]
    new = sorted(coll_pairs(deg) - HOME_PAIRS)
    q = np.zeros(model.nq)
    for i, v in enumerate(deg):
        q[i] = math.radians(v)
    pin.forwardKinematics(model, d, q); pin.updateFramePlacements(model, d)
    g = pin.computeGeneralizedGravity(model, d, q)
    t = d.oMf[fid].translation
    tau = [abs(float(g[i])) for i in range(6)]
    return bad, new, [round(float(t[i]), 3) for i in (0, 1, 2)], tau

def expand(seq):
    """전환마다 STEP_MAX 넘지 않게 쪼갠 /move 목록"""
    out = []
    for k in range(1, len(seq)):
        nm, a, b = seq[k][0], seq[k - 1][1], seq[k][1]
        n = max(1, int(math.ceil(max(abs(b[i] - a[i]) for i in range(6)) / STEP_MAX)))
        for s in range(1, n + 1):
            f = s / float(n)
            out.append(("%s%s" % (nm, "" if n == 1 else " %d/%d" % (s, n)),
                        [a[i] + (b[i] - a[i]) * f for i in range(6)]))
    return out

def post(path, body, timeout=20):
    r = urllib.request.Request(BASE + path, data=json.dumps(body).encode(),
                               headers={"Content-Type": "application/json"})
    return json.load(urllib.request.urlopen(r, timeout=timeout))

def get(path="/status"):
    return json.load(urllib.request.urlopen(BASE + path, timeout=10))

def wait_idle(limit=25.0):
    t0 = time.time()
    while time.time() - t0 < limit:
        s = get()
        if not s.get("busy"):
            return s
        time.sleep(0.08)
    return get()

def main():
    mode = sys.argv[1] if len(sys.argv) > 1 else "plan"
    which = (sys.argv[2] if len(sys.argv) > 2 else "FOLD").upper()
    loops = int(sys.argv[3]) if len(sys.argv) > 3 else 1
    seq = OPEN if which == "OPEN" else FOLD
    steps = expand(seq)

    bad_any, coll_any, heat = [], [], []
    for nm, deg in steps:
        bad, new, tip, tau = check(deg)
        heat.append(sum((v / 0.73) ** 2 for v in tau))
        if bad: bad_any.append((nm, bad))
        if new: coll_any.append((nm, new))
    print("[%s] %d 스텝 · 평균발열지수 %.1f · 최대 %.1f" % (which, len(steps),
          sum(heat) / len(heat), max(heat)))
    print("  한계밖: %s" % (bad_any or "없음"))
    print("  새 충돌: %s" % (coll_any or "없음"))
    if mode != "run":
        for nm, deg in steps:
            bad, new, tip, tau = check(deg)
            print("   %-20s %s  끝점 %s  J2 %.2fNm" % (nm, [round(v) for v in deg], tip, tau[2]))
        return
    if bad_any or coll_any:
        print("안전 검사 실패 — 실행 안 함"); return

    s = get()
    if not s.get("connected"):
        print("연결 안 됨 — 먼저 /connect"); return
    t0 = time.time()
    for L in range(loops):
        for nm, deg in steps:
            st = get()
            if st.get("parked_hot"):
                print("[%6.1fs] 과열 가드 작동 — 춤 중단. 온도 %s" % (time.time() - t0, st.get("temp")))
                return
            try:
                post("/move", {"joints": [math.radians(v) for v in deg],
                               "label": "칼춤 %s" % nm})
            except Exception as e:
                print("[%6.1fs] %s 실패: %r" % (time.time() - t0, nm, e)); return
            st = wait_idle()
            tp, iq = st.get("temp") or [], st.get("iq") or []
            print("[%6.1fs] %-2d %-20s 온도 %s  전류 %s" % (
                time.time() - t0, L + 1, nm,
                [round(v) for v in tp[:6]], [round(v, 1) for v in iq[:6]]))
    print("[%6.1fs] %s 칼춤 %d바퀴 끝" % (time.time() - t0, which, loops))

main()
