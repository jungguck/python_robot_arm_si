# 콩팥 구멍 학습용 사진 모으기 (12-03 15:55).
# 위에서 앵커 찾기 → 접근 위치 근처 여러 자세(각도·거리·방위·높이)에서 컬러+깊이 찍기.
# 손가락은 닫은 채, 자세마다 40mm 위로 들었다가 내려감. 앵커를 건드리지 않음 (손끝은 콩팥 앞 18mm 이상).
# 실행: python collect_kidney.py [--n 12]  → ~/anchor_auto_data/<시각>_kidney/view_XX.{npz,png,json}
import argparse, json, math, os, time
import numpy as np
import cv2
from anchor_lib import *  # noqa
import anchor_pick as AP

# (아래로 숙인 각도°, 콩팥 앞 거리 mm, 방위 어긋남°, 손끝 높이 바닥 위 mm)
POSES = [(37.4, 25, 0, 5.5), (40, 25, 0, 5.5), (43, 25, 0, 5.5), (45, 30, 0, 5.5),
         (40, 22, -10, 5.5), (40, 22, 10, 5.5), (43, 30, -15, 8), (43, 30, 15, 8),
         (37.4, 35, 0, 12), (45, 35, -8, 12), (45, 35, 8, 12), (40, 30, 0, 15),
         (47, 30, 0, 8), (40, 28, -20, 8), (40, 28, 20, 8), (37.4, 20, 0, 5.5)]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--n", type=int, default=len(POSES))
    a = ap.parse_args()
    run = new_run_dir("kidney")
    log("실행 폴더 " + run)
    f = AP.step_find(run)
    an, floor = f["anchors"][0], f["floor_z"]
    az = an["approach_az"]
    K0 = np.array(an["front"] + [floor + AP.CFG["entry_dz"]])
    grip(False)
    got = 0
    for i, (pitch, front, daz, tdz) in enumerate(POSES[:a.n]):
        z = az + daz
        hh = np.array([math.cos(math.radians(z)), math.sin(math.radians(z)), 0.0])
        T = K0 - front * hh
        T[2] = floor + tdz
        q_t, _, _, ok1 = ik_pose(T, z, pitch, seeds=[SEED_LOW])
        q_up, _, _, ok2 = ik_pose(T + [0, 0, 40], z, pitch, seeds=[q_t])
        if not (ok1 and ok2):
            log("자세 %d (%.1f°, %dmm, %+d°, +%.1f) 안 닿음 — 건너뜀" % (i, pitch, front, daz, tdz))
            continue
        move(q_up, "up")
        move(q_t, "view")
        p, _ = tip()
        if np.linalg.norm(p - T) > 8:
            log("자세 %d 어긋남 %.1fmm — 건너뜀" % (i, np.linalg.norm(p - T)))
            move(q_up, "up_back")
            continue
        time.sleep(0.4)
        name = "view_%02d" % i
        img, dep, intr = grab(os.path.join(run, name + ".npz"), n=5)
        cv2.imwrite(os.path.join(run, name + ".png"), img)
        q = status()["joints"]
        jdump({"pose": [pitch, front, daz, tdz], "joints": q, "tip_mm": p, "K0": K0, "az": z,
               "floor_z": floor, "anchor": an}, os.path.join(run, name + ".json"))
        got += 1
        log("자세 %d 찍음 (%.1f°, %dmm, %+d°, +%.1f) 밝기 %.0f" % (i, pitch, front, daz, tdz, img.mean()))
        move(q_up, "up_back")
    move(SURVEY, "survey")
    log("끝: %d장 → %s" % (got, run))


if __name__ == "__main__":
    main()
