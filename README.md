# python_robot_arm_si

로봇 팔 코드와 작업 기록. **브랜치마다 내용이 다르다** — 섞지 않는다.

| 브랜치 | 내용 |
|---|---|
| **`main`** (여기) | [`wxai_record/`](wxai_record/README.md) — 로봇 서버 (TX-EDGE-009 트로센 WXAI 팔): 웹 :8420 · 팔 서버 :8421 · 손목 카메라 녹화 · 저장 자세(앵커 G1A·G1A_END·G1B·G1B_END·G2·G3·G4·G5) · 앵커 버튼 |
| | `NO_ROS_ROBOTSYSTEM/` — 볼트 빈피킹 (ROS 없이). 검출(YOLO·SAM2·DINO), 잡기, 화면 조작 |
| [`anchor`](https://github.com/jungguck/python_robot_arm_si/tree/anchor) | `ANCHOR_VISION_PICK/` — 앵커 C 비전 잡기: 찾기·콩팥 모델(RTMDet)·넣고 열기·저장 관절 잡기 |
| [`rebot`](https://github.com/jungguck/python_robot_arm_si/tree/rebot) | `REBOT/` — reBot B601-RS 팔(TX-EDGE-010). 서버·도구·발열 시험 기록 |

## 둘이 어떻게 붙나

- 009 에서 `wxai_record/anchor/` 폴더에 `anchor` 브랜치의 `ANCHOR_VISION_PICK/*.py` 를 넣는다.
- 웹 앵커 카드(`record_app.py` 의 `AnchorJob`)가 그 스크립트를 실행한다.
- 공정PC(PLC) 와 맞출 로봇 API(`/api/OP20/start/g1a` 등)는 아직 `wxai_record` 에 없음 — 다음 할 일.
