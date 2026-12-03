"""(trossen, ebp_train) 콩팥 모델로 사진 폴더 추론 → pred.json + 그림. 사용: python predict_kidney.py raw out_dir"""
import json, sys, os
from pathlib import Path
import cv2, numpy as np
from mmdet.apis import init_detector, inference_detector
IMG, OUT = Path(sys.argv[1]), Path(sys.argv[2]); OUT.mkdir(exist_ok=True)
H = Path.home() / "work/kidney"
m = init_detector(str(H / "rtmdet_ins_kidney.py"), str(H / "work_kidney/epoch_150.pth"), device="cuda:0")
res = {}
for f in sorted(IMG.glob("*.jpg")):
    img = cv2.imread(str(f)); r = inference_detector(m, img).pred_instances
    sc = r.scores.cpu().numpy(); bx = r.bboxes.cpu().numpy(); mk = r.masks.cpu().numpy()
    keep = [i for i in np.argsort(-sc) if sc[i] >= 0.3][:3]
    out = []
    for j, i in enumerate(keep):
        seg = mk[i].astype(np.uint8); ys, xs = np.nonzero(seg)
        out.append(dict(score=float(sc[i]), bbox=bx[i].round(1).tolist(), area=int(seg.sum()),
                        center=[float(xs.mean()), float(ys.mean())] if len(xs) else None))
        cs, _ = cv2.findContours(seg, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        col = (255, 0, 255) if j == 0 else (0, 165, 255)
        ov = img.copy(); cv2.drawContours(ov, cs, -1, col, -1); img = cv2.addWeighted(img, 0.6, ov, 0.4, 0)
        cv2.drawContours(img, cs, -1, col, 1)
        x0, y0 = int(bx[i][0]), int(bx[i][1]); cv2.putText(img, "%.2f" % sc[i], (x0, y0 - 3), 0, 0.5, col, 2)
    res[f.name] = out
    cv2.imwrite(str(OUT / f.name), img)
json.dump(res, open(OUT / "pred.json", "w"), indent=0)
print("done", len(res), "found", sum(1 for v in res.values() if v))
