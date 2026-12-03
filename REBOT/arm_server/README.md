# WXAI 손목 카메라 녹화 (wxai_record)

팔로워 1대에 달린 손목 카메라(D405) 영상을 **학습용으로 계속 녹화**하는 앱이다. 빈피킹(bin_picking-main)과 따로 쓴다.
잡는 위치에 따라 볼트 모양이 달라지므로, 녹화하면서 **웹 버튼으로 팔 자세를 바꿀 수 있다** (🦾 팔 조작).

- 녹화만 할 때는 로봇에 아무 명령도 보내지 않는다 (ping 만).
- 🦾 팔 조작에서 '연결'을 눌러야 팔과 연결된다. 녹화 중 팔이 연결돼 있으면 관절값이 `joints.csv` 로 같이 저장된다.

## 쓰는 법 (Windows 노트북)

1. D405 를 USB 에 꽂는다 (USB3 포트 권장).
2. `record_windows.bat` 더블클릭 → 브라우저에 `http://127.0.0.1:8420` 이 열린다.
3. 화면 오른쪽 순서대로: ① 준비 확인 → ② 로봇 IP·화질 → ③ **● 녹화 시작** / **■ 녹화 정지**.
   - 카메라 각도만 맞출 때는 **📷 화면 확인** (저장 안 함).
4. 다 쓰면 검은 창을 닫는다 (녹화 중이면 먼저 정지).

카메라 없이 화면만 볼 때: 명령 창에서 `record_windows.bat mock` (줄무늬 가짜 영상, 실제 녹화 아님).

## 🦾 팔 조작 (녹화하면서 자세 바꾸기)

- 화면 ② 의 로봇 IP 로 **연결** → 지금 자세 그대로 고정 (움직이지 않음).
- 관절 0~5 를 **− / +** (한 번에 1·5·10·30°), **그리퍼 열기·닫기**, **홈 / 슬립**, **■ 멈춤**(그 자리 고정).
- 천천히 움직인다: 가장 많이 움직이는 관절 기준 0.6rad/s 이하, 최소 1초. 목표는 관절 한계 안으로 자름. 움직이는 중엔 다른 명령 거부.
- **연결 끊기** = 홈 → 슬립으로 접고 끊음. 화면을 닫기 전에 누른다.
- ⚠ 팔 앞에 사람이 있을 때만. ■ 멈춤은 비상정지 장치가 아니다.
- 녹화 중 팔이 연결돼 있으면 `<세션>\joints.csv` 에 0.1초마다: PC 시각(ns, 영상 csv 와 같은 시계), 관절 0~5(rad), 그리퍼(m), 움직이는 중 여부.

### 팔 드라이버는 리눅스 전용 → 노트북에서는 WSL 로 (처음 한 번)

팔 드라이버(`trossen_arm`, PyPI 1.11.0)는 리눅스(x86_64·ARM)·맥용만 있고 Windows 용이 없다. 그래서 팔 서버(`arm_server.py`)만 WSL(Ubuntu) 안에서 돌린다. 카메라·녹화·화면은 Windows 그대로.

1. **관리자 PowerShell**: `wsl --install --no-distribution` (가상 머신 플랫폼 켜기) → **재부팅**. (이 노트북은 2026-11-17 에 켜 둠, 재부팅 필요)
2. **네트워크** (WSL 이 팔 192.168.1.x 에 닿게): `%UserProfile%\.wslconfig` 파일에 (이 노트북은 만들어 둠)
   ```
   [wsl2]
   networkingMode=mirrored
   ```
3. `setup_wsl_arm.bat` 더블클릭 → Ubuntu 설치(없으면) + `/opt/wxai` 에 trossen_arm 설치 (root 로, Ubuntu 사용자 만들기 필요 없음). 마지막에 `trossen_arm OK`.
4. 이제 `record_windows.bat` 이 팔 서버 창(WSL)을 같이 켠다. 화면의 🦾 칩이 "연결 안 됨"이면 준비 끝 ("팔 서버 꺼짐"이면 그 창의 오류를 본다).

**아직 확인 안 한 것**: WSL 에서 팔 컨트롤러와 실제 통신 (mirrored 네트워크·방화벽에 따라 막힐 수 있음). 처음엔 연결 → 1° 조그로 확인.

## reBot B601-RS (엣지PC TX-EDGE-010) 에서 쓰기

Trossen 대신 reBot B601-RS(Robstride 모터, PCAN-USB `can0`) 팔이면 `arm_server.py` 대신 **`rebot_arm_server.py`** 를 쓴다.
HTTP 주소·형식이 같아서 녹화 화면(`record_app.py`)·🦾 팔 조작·`joints.csv` 가 그대로 된다.

- **제어는 엣지PC 안에서 200Hz** 로 돈다 → 노트북↔엣지PC 가 느려도 움직임은 부드럽다 (네트워크는 버튼·화면만).
- 공식 `reBotArm_control_py`(Seeed) 의 MIT 게인 + **Pinocchio 중력보상** + **5차(min-jerk) 궤적**. 켤 때 kp 를 1초에 걸쳐 올림.
- 연결 전 관절값이 URDF 한계 밖이면 거부 → **공식 원점 자세에서 영점(zero) 먼저**.
- 슬립 = 전 관절 0 (공식 원점, 접힌 자세) · 홈 = 어깨 45°·팔꿈치 60° · 그리퍼: 2026-11-18 영점 뒤 실측 (닫힘 0°, 끝까지 벌림 271° = 80mm) → 열기 266°·닫기 0° 기본, 조그도 이 범위 안. 바꾸려면 `REBOT_GRIP_OPEN_RAD`/`REBOT_GRIP_CLOSE_RAD`.
- **관절 녹화** (🦾 칸의 ⏺ 버튼, 카메라 녹화와 따로): 연결된 동안 J1~J7 측정 위치·속도·토크 + 명령 위치·속도·중력보상 토크를 10~200Hz 로 `<녹화 폴더>/joints/<시각>/joints.csv` (+ `info.json` 단위·열 설명). 최대 30분, 연결 끊으면 자동 정지. `wall_time_ns` 가 영상 csv 와 같은 PC 시각이라 맞춰 볼 수 있다.

010 배치 (`~/rebot_ws`, 인터넷 없음 → 노트북에서 받아 옮김):

| 경로 | 내용 |
|---|---|
| `.venv` | Python 3.12 + motorbridge 0.6 + pin 4.1 + opencv |
| `reBotArm_control_py/` | 공식 저장소 (URDF·게인·기구학) |
| `wxai_record/` | 이 폴더 사본 + `run_rebot.sh` |
| `can_up.sh` | can0 1Mbps 켜기 (sudo, 재부팅마다) |

```
ssh -t tx-edge-010 "~/rebot_ws/can_up.sh"              # 1) CAN 켜기 (비밀번호)
ssh tx-edge-010 "~/rebot_ws/wxai_record/run_rebot.sh"  # 2) 팔 서버 + 녹화 화면 켜기 (끄기: ... run_rebot.sh stop)
ssh -N -L 8420:127.0.0.1:8420 tx-edge-010               # 3) 노트북 터널 (창 켜 둠) → http://127.0.0.1:8420
```

- 카메라(D405)는 젯슨용 librealsense(Python 3.8, `~/tx-edge-cache/librealsense`) 로 녹화 — PyPI pyrealsense2 는 glibc 2.38 이 필요해 Ubuntu 20.04 젯슨에서 안 됨. Gemini(Orbbec) 는 아직 미적용.
- 녹화 저장: 010 `~/rebot_ws/record/<시작 시각>/`.
- **실제 팔로는 아직 안 움직여 봄** (2026-11-18: 모터 48V 꺼짐 상태에서 '모터 응답 없음' 거부까지만 확인).

## 명령어로만 쓸 때

```
cd C:\Users\PT-LJG\Desktop\python\wxai_record
python wrist_record.py --arm_ip 192.168.1.103            # 녹화 시작, 끝낼 때 Ctrl+C
python wrist_record.py --preview                         # 화면 확인만 (웹 화면이 켜져 있어야 보임)
python record_app.py --port 8420                         # 웹 화면만 켜기
python arm_server.py --mock                              # 가짜 팔 서버 (화면 확인용)
wsl -d Ubuntu -u root -e /opt/wxai/bin/python arm_server.py  # 실제 팔 서버 (이 폴더에서)
```

옵션: `--width 848 --height 480 --fps 15 --segment-min 5 --min-free-gb 5 --out <저장폴더> --serial <D405 serial>`

## 저장되는 것

`바탕화면\jetson_episodes\record\<시작 시각>\` (jetson_episodes 폴더가 없으면 `wxai_record\data\record\`, 환경변수 `WXAI_RECORD_DIR` 로 바꿀 수 있음)

| 파일 | 내용 |
|---|---|
| `seg_000_093012.mp4` | 영상. 5분(설정값)마다 새 파일 |
| `seg_000_093012.csv` | 프레임 번호, PC 시각(ns), 카메라 시각(ms) |
| `session.json` | PC 이름, 로봇 IP, 카메라 serial, 해상도·fps, 시작/끝 시각, 끝난 이유 |
| `joints.csv` | (팔 연결 시) 0.1초마다 PC 시각, 관절 0~5(rad), 그리퍼(m), 움직이는 중 |

- 남은 디스크가 5GB 아래면 지금 파일을 저장하고 멈춘다.
- 정지 버튼 = 지금 파일 마무리 저장 후 끝. 안 멈출 때 한 번 더 누르면 강제 종료 (마지막 파일은 깨질 수 있음).
- 이 노트북에는 H.264 코덱이 없어 mp4v 로 저장된다 → Windows 기본 플레이어에서 안 열리면 VLC 로.

## 파일

| 파일 | 내용 |
|---|---|
| `record_app.py` | 웹 화면. wrist_record.py 를 띄우고 멈춘다, 팔 명령을 arm_server 로 넘긴다, joints.csv 기록 |
| `arm_server.py` | 팔 조작 서버 (WSL/리눅스, 127.0.0.1:8421). `--mock` 가짜 팔 |
| `rebot_arm_server.py` | reBot B601-RS 팔 조작 서버 (같은 주소·형식, 엣지PC 200Hz 제어). `--mock` 가짜 팔 |
| `run_rebot.sh` | 엣지PC 에서 reBot 팔 서버 + 녹화 화면 켜기/끄기 |
| `wrist_record.py` | 녹화 / 화면 확인 / 가짜 카메라(WXAI_RECORD_MOCK=1) |
| `live_tap.py` | 카메라 프로그램 → 웹 화면 실시간 영상 전달 |
| `record_windows.bat` | Windows 실행 |
| `tests/` | `python -m pytest tests` |

## 리눅스(젯슨·엣지 PC)에서

같은 코드가 돈다. `WXAI_PYTHON=<pyrealsense2 있는 파이썬> python3 record_app.py --host 0.0.0.0` (로그인 없음 — 믿을 수 있는 망에서만).
젯슨은 librealsense 경로가 따로라 `PYTHONPATH=/usr/lib/python3.8/dist-packages LD_LIBRARY_PATH=/usr/local/lib` 가 필요할 수 있다 (실기 미확인).

## 이력

- 2026-11-12 bin_picking-main 대시보드에 🎥 녹화 탭으로 처음 만듦 (젯슨용).
- 2026-11-17 녹화 전용 앱으로 분리 + Windows 지원 + 화면 확인을 녹화 프로그램에 합침 + 가짜 카메라.
- 2026-11-17 🦾 팔 조작(웹 조그, WSL 팔 서버) + 녹화 중 joints.csv. **실제 D405·실제 팔로는 아직 안 해 봄.**
