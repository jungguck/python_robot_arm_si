# 🤖 python_robot_arm_si

**로봇활용 제조혁신 — 로봇 팔 SI 코드 모음**
트로센 WXAI 팔(앵커·볼트)과 reBot 팔을 ROS 없이 파이썬으로 움직이고, 손목 카메라로 보고 잡는다.

| | |
|---|---|
| 🧠 **로봇 서버** | [`wxai_record/`](wxai_record/README.md) — 엣지PC에서 도는 웹·팔 서버 (녹화 · 팔 조작 · 저장 자세 · 앵커 버튼) |
| 🔩 **볼트 빈피킹** | [`NO_ROS_ROBOTSYSTEM/`](NO_ROS_ROBOTSYSTEM/README.md) — 통 속 볼트를 찾아 잡기 (YOLO·SAM2·DINO) |
| 🎯 **앵커 잡기** | [`anchor` 브랜치](https://github.com/jungguck/python_robot_arm_si/tree/anchor) — 앵커 C 비전 잡기 (콩팥 모델 · 저장 관절 13초) |
| 🦾 **reBot 팔** | [`rebot` 브랜치](https://github.com/jungguck/python_robot_arm_si/tree/rebot) — reBot B601-RS (TX-EDGE-010) |

---

## 🗺️ 전체 구성

```mermaid
flowchart LR
    PLC["🏭 PLC"] <-->|"D 비트"| PC["🖥️ 공정PC<br/>ai-robot-manager"]
    PC <-->|"로봇 API :18000<br/>push :18001"| EDGE

    subgraph EDGE["📦 엣지PC TX-EDGE-009 · wxai_record"]
        WEB["웹 :8420<br/>record_app.py"] --> ARM["팔 서버 :8421<br/>arm_server.py"]
        WEB --> ANC["anchor/<br/>(anchor 브랜치)"]
    end

    ARM --> ROBOT["🦾 트로센 WXAI 팔<br/>+ 손목 D405"]
    ANC -.->|"사진 → 콩팥·종류"| GPU["⚡ trossen GPU<br/>모델 서버 :8765"]
    PHONE["📱 노트북·폰"] -->|"tunnel_009.bat"| WEB
```

- **공정PC ↔ 엣지PC 로봇 API(`/api/OP20/start/g1a` 등)는 아직 없음** — 다음 할 일 (아래 진행 상황)
- 009 에서는 `anchor` 브랜치의 `ANCHOR_VISION_PICK/*.py` 를 `wxai_record/anchor/` 에 넣어 웹 앵커 카드가 부른다
- 모델 서버는 지금 PC 터널로 연결 (009 에 torch 없음)

---

## 🌿 브랜치

브랜치마다 다른 팔·다른 일을 담는다. **섞지 않는다.**

| 브랜치 | 담는 것 | 장비 |
|---|---|---|
| **`main`** (여기) | 로봇 서버 `wxai_record/` · 볼트 빈피킹 `NO_ROS_ROBOTSYSTEM/` | 트로센 WXAI · D405 |
| [`anchor`](https://github.com/jungguck/python_robot_arm_si/tree/anchor) | `ANCHOR_VISION_PICK/` — 찾기 · 콩팥 모델(RTMDet) · 넣고 열기 · 저장 관절 잡기 | TX-EDGE-009 |
| [`rebot`](https://github.com/jungguck/python_robot_arm_si/tree/rebot) | `REBOT/` — 서버 · 도구 · 발열 시험 기록 | TX-EDGE-010 |

---

## 📁 폴더 (main)

```
python_robot_arm_si/
├── wxai_record/              🧠 로봇 서버 (엣지PC)
│   ├── backend/              웹 서버 :8420 · 녹화 · 영상→학습 이미지
│   ├── frontend/index.html   웹 화면 (팔 조작 · 저장 자세 · 앵커 카드)
│   ├── robot/                팔 서버 :8421 (트로센 · reBot) · 기구학 · 핸드아이
│   ├── tests/                python -m pytest tests
│   └── run_trossen.sh …      켜기 스크립트 · 터널
└── NO_ROS_ROBOTSYSTEM/       🔩 볼트 빈피킹 (ROS 없이)
    ├── motion_pipeline.py    전체 실행 (로봇 100Hz + 검출 스레드)
    ├── *_detector.py         볼트 검출 (SAM2 · DINO+SAM)
    └── grasp_executor.py …   파지 상태머신 · 로봇 연결
```

---

## 🚀 바로 쓰기

| 하고 싶은 것 | 어디서 | 명령 |
|---|---|---|
| 009 로봇 서버 켜기 | 엣지PC | `cd wxai_record && ./run_trossen.sh` |
| 노트북·폰에서 009 화면 | 노트북 | `wxai_record\tunnel_009.bat` → `http://127.0.0.1:8430` |
| 노트북에 팔 직접 꽂고 녹화 | 노트북 | `wxai_record\record_windows.bat` |
| 앵커 잡기 | 009 웹 | 🔩 앵커 카드 → ①+② 전체 / 컨베이어1 잡기 |
| 볼트 빈피킹 | 젯슨 | [`NO_ROS_ROBOTSYSTEM/README.md`](NO_ROS_ROBOTSYSTEM/README.md) |
| 테스트 | 어디서나 | `cd wxai_record && python -m pytest tests` |

---

## 📌 진행 상황 (2026-12-03)

| 항목 | 상태 |
|---|---|
| 앵커 C 계산해서 잡기 (콩팥 모델) | ✅ 오후 7번 잡힘 (83N) |
| 앵커 저장 관절로 잡기 | ✅ 13초 · 위에서 확인(앵커 C · 자리 ±4mm) |
| 웹 버튼 (컨베이어1/2 저장·잡기) | ✅ 009 :8420 |
| 현장용 손가락 닫힘 | ✅ -6.4mm · 업체에 더 깎기 요청 예정 |
| 공정PC 로봇 API (OP20 `start/g1a`·`g1b`·`g2`, push C5~C10) | ⬜ `wxai_record` 에 추가할 것 |
| 현장 G3 · G4 · G2 자세 | ⬜ 현장에서 찍기 |
| 모델 서버 상시 연결 | ⬜ 지금은 PC 터널 |

---

<sub>내부망 주소(192.168.x.x)가 들어 있다 — 비밀번호·토큰은 없음.</sub>
