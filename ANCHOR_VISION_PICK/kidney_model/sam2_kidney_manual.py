"""(trossen) 사람이 찍은 콩팥 가운데 점 → SAM2 마스크. 음수 점: 위 네모 구멍 쪽(점 위 45px)."""
import json, sys
from pathlib import Path
import cv2, numpy as np, torch
from sam2.build_sam import build_sam2
from sam2.sam2_image_predictor import SAM2ImagePredictor
IMG, PR, OUT = Path(sys.argv[1]), json.load(open(sys.argv[2])), Path(sys.argv[3])
pred = SAM2ImagePredictor(build_sam2("configs/sam2.1/sam2.1_hiera_l.yaml",
                          str(Path.home() / "sam2_work/ckpt/sam2.1_hiera_large.pt"), device="cuda"))
res = {}
for name, p in sorted(PR.items()):
    if not p: continue
    img = cv2.imread(str(IMG / name)); k = np.array(p["kid"])
    pts = np.array([k, k + [0, -45]]); lab = np.array([1, 0])
    with torch.inference_mode(), torch.autocast("cuda", dtype=torch.bfloat16):
        pred.set_image(cv2.cvtColor(img, cv2.COLOR_BGR2RGB))
        ms, sc, _ = pred.predict(point_coords=pts, point_labels=lab, multimask_output=True)
    best = None
    for m, s in zip(ms, sc):
        m = m > 0.5; a = int(m.sum())
        if 150 <= a <= 8000 and m[int(k[1]), int(k[0])] and (best is None or s > best[1]):
            best = (m, float(s))
    if best is None:
        res[name] = None; print(name, "없음"); continue
    m = best[0].astype(np.uint8)
    cs, _ = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    c = max(cs, key=cv2.contourArea)
    res[name] = dict(score=best[1], area=int(m.sum()), bbox=list(cv2.boundingRect(c)),
                     poly=cv2.approxPolyDP(c, 1.0, True).reshape(-1).tolist(), kid=k.tolist())
OUT.write_text(json.dumps(res)); print("done", sum(1 for v in res.values() if v), len(res))
