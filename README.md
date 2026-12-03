# python_robot_arm_si — `anchor` 브랜치

**이 브랜치 = 앵커 C 비전 잡기** (트로센 WXAI 팔, TX-EDGE-009). 다른 내용은 다른 브랜치에 있다.

| 브랜치 | 내용 |
|---|---|
| `main` | 로봇 서버 `wxai_record/` (009 웹·팔 서버, 녹화, 저장 자세) · 볼트 빈피킹 `NO_ROS_ROBOTSYSTEM/` |
| **`anchor`** (여기) | [`ANCHOR_VISION_PICK/`](ANCHOR_VISION_PICK/README.md) — 앵커 찾기·콩팥 모델·넣고 열기·저장 관절 잡기 |
| `rebot` | reBot B601-RS 팔(TX-EDGE-010) — 서버·도구·발열 시험 기록 |

- 009 에서는 이 브랜치의 `ANCHOR_VISION_PICK/*.py` 가 `wxai_record/anchor/` 에 들어가 돈다 (웹 앵커 카드가 부름).
- `ANCHOR_VISION_PICK/web/` 은 그 웹 카드의 복사본. 원본은 `main` 의 `wxai_record/`.
