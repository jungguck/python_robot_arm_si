"""(trossen, ebp_train) 콩팥 모델 HTTP 서버. POST /kidney 또는 /abc (본문 = jpg) → [{score,bbox,center,poly}] 점수 높은 순.
실행: TORCH_FORCE_NO_WEIGHTS_ONLY_LOAD=1 python kidney_server.py [port]   (127.0.0.1 에만 열림, PC 터널로 009 연결)"""
import json, sys
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
import threading
import cv2, numpy as np
from mmdet.apis import init_detector, inference_detector
H = Path.home() / "work/kidney"
M = init_detector(str(H / "rtmdet_ins_kidney.py"), str(H / "work_kidney/epoch_150.pth"), device="cuda:0")
# 앵커 종류 A/B/C (11-26 학습, 위에서 본 사진) — POST /abc
A = Path.home() / "work/anchor_abc"
MA = init_detector(str(A / "rtmdet_ins_anchor_abc_v2.py"), str(A / "work_v2/best_coco_bbox_mAP_epoch_100.pth"), device="cuda:0")
ABC = ("anchor_A", "anchor_B", "anchor_C")
LOCK = threading.Lock()


class Hd(BaseHTTPRequestHandler):
    def do_GET(self):
        self._send({"ok": True, "model": "kidney epoch_150 + abc v2"})

    def do_POST(self):
        n = int(self.headers.get("Content-Length", 0))
        img = cv2.imdecode(np.frombuffer(self.rfile.read(n), np.uint8), cv2.IMREAD_COLOR)
        abc = self.path.startswith("/abc")
        with LOCK:
            r = inference_detector(MA if abc else M, img).pred_instances
        lb = r.labels.cpu().numpy()
        sc = r.scores.cpu().numpy(); bx = r.bboxes.cpu().numpy(); mk = r.masks.cpu().numpy()
        out = []
        for i in np.argsort(-sc)[:5]:
            if sc[i] < 0.2:
                continue
            seg = mk[i].astype(np.uint8)
            cs, _ = cv2.findContours(seg, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            if not cs:
                continue
            c = max(cs, key=cv2.contourArea)
            ys, xs = np.nonzero(seg)
            out.append(dict(cls=ABC[int(lb[i])] if abc else "kidney",
                            score=float(sc[i]), bbox=bx[i].round(1).tolist(), area=int(seg.sum()),
                            center=[float(xs.mean()), float(ys.mean())], poly=c.reshape(-1).tolist()))
        self._send(out)

    def _send(self, obj):
        b = json.dumps(obj).encode()
        self.send_response(200); self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(b))); self.end_headers(); self.wfile.write(b)

    def log_message(self, *a):
        pass


port = int(sys.argv[1]) if len(sys.argv) > 1 else 8765
print("kidney server :%d" % port, flush=True)
ThreadingHTTPServer(("127.0.0.1", port), Hd).serve_forever()
