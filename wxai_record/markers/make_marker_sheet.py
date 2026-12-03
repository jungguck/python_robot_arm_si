"""📍 위치 재기용 낱개 마커 인쇄 파일 (A4, 300dpi). id 30~33, DICT_5X5_100, 한 변 MARKER_MM.
A4 '실제 크기(100%)'로 인쇄 → 아래 100mm 자를 재서 확인 → 마커 검은 테두리 한 변을 재서 화면 '마커 한 변 mm' 에.
사용: python make_marker_sheet.py [한 변 mm=40]
"""
import sys
from pathlib import Path

import cv2
import numpy as np
from PIL import Image

MARKER_MM = float(sys.argv[1]) if len(sys.argv) > 1 else 40.0
DPI = 300
PX = DPI / 25.4                     # 1mm 당 픽셀
W, H = int(round(210 * PX)), int(round(297 * PX))
page = np.full((H, W), 255, np.uint8)
d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_5X5_100)
side = int(round(MARKER_MM * PX))
cells = [(30, 52.5, 70), (31, 157.5, 70), (32, 157.5, 175), (33, 52.5, 175)]   # (id, 중심 x mm, 중심 y mm)
for i, cx, cy in cells:
    mk = cv2.aruco.generateImageMarker(d, i, side)
    x0, y0 = int(round(cx * PX - side / 2)), int(round(cy * PX - side / 2))
    page[y0:y0 + side, x0:x0 + side] = mk
    cv2.putText(page, "id %d" % i, (x0, y0 + side + int(8 * PX)), cv2.FONT_HERSHEY_SIMPLEX, 2.2, 0, 4)
    q = int(round(10 * PX))           # 자를 선 (마커 둘레 흰 여백 10mm)
    cv2.rectangle(page, (x0 - q, y0 - q), (x0 + side + q, y0 + side + q), 180, 2)
# 100mm 자
y = int(round(250 * PX))
x0 = int(round(55 * PX))
cv2.line(page, (x0, y), (x0 + int(round(100 * PX)), y), 0, 4)
for k in range(11):
    x = x0 + int(round(k * 10 * PX))
    cv2.line(page, (x, y - (40 if k % 5 == 0 else 22)), (x, y), 0, 4)
cv2.putText(page, "100 mm (print at 100%, check this)", (x0, y + 90), cv2.FONT_HERSHEY_SIMPLEX, 1.6, 0, 3)
cv2.putText(page, "ArUco DICT_5X5_100  id 30-33  side %.0f mm  (place 30->31->32->33 around the target)" % MARKER_MM,
            (int(15 * PX), int(15 * PX)), cv2.FONT_HERSHEY_SIMPLEX, 1.3, 0, 3)
out = Path(__file__).with_name("aruco_5x5_id30-33_%dmm_A4.pdf" % MARKER_MM)
Image.fromarray(page).save(out, resolution=DPI)
Image.fromarray(page).save(out.with_suffix(".png"), dpi=(DPI, DPI))
print(out)
