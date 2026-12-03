# REBOT — reBot B601-RS 팔 (TX-EDGE-010)

reBot 팔을 웹 화면과 API로 움직이는 서버와 도구, 시험 기록이다.
팔은 연속으로 들고 있으면 과열된다. 평형 온도는 약 81°C로, 모터 보호 기준 72°C를 넘는다.
대책으로 온도 가드를 넣었다. 65°C가 넘으면 팔이 스스로 무부하 자세로 피한다.

- 장비: TX-EDGE-010(젯슨), reBot B601-RS (Robstride QDD 모터 7개, PCAN `can0`, 48V)
- 관절 이름: J0~J5 + 그리퍼 (J0 베이스 · J1 어깨 · J2 팔꿈치 · J3 손목피치 · J4 손목롤 · J5 손목회전)
- 코드 출처: 010 `~/rebot_ws` (2026-12-03 기준), `rebot_shim`은 `ebp_rebot` 저장소

## 폴더

| 폴더 | 내용 |
|---|---|
| `arm_server/` | `rebot_arm_server.py`(팔 API :8421), `record_app.py`(웹 화면 :8420), 손목 카메라 녹화, `run_rebot.sh`(시작) |
| `tools/` | `can_up.sh`(CAN 켜기), `zero_rebot.py`(영점), `read_pos.py`, `move_one.py`, `rebot_web.py` |
| `rebot_shim/` | 빈피킹 코드를 고치지 않고 reBot으로 돌리는 `trossen_arm` 대체 드라이버, URDF |
| `reBotArm_control_py/` | 모터 설정(`config/`), 중력 보정 도구와 기록 |
| `docs/` | 날짜별 보고서와 그림 |

## 보고서 (docs/)

| 날짜 | 문서 | 핵심 |
|---|---|---|
| 11-18 | 빈피킹_reBot_이식분석 | 트로센용 빈피킹을 reBot으로 옮기는 방법 |
| 11-18 | 관절녹화_발열원인 | 팔꿈치가 자세와 무관하게 약 6.5Nm를 계속 씀 |
| 11-30 | 010_데이터모음 | 010에서 가져온 자료 목록 |
| 12-02 | 팔꿈치_과열_원인과대책 | 녹화 로그로 원인 재확인, 대책 구현 |
| 12-03 | 열평형측정 (+ 발열시험_결과.html) | 평형 약 81°C, 게인으로는 못 줄임, 온도 가드 |

## 실행 (010)

```bash
./tools/can_up.sh                 # CAN 켜기
./arm_server/run_rebot.sh         # 팔 서버 :8421 + 웹 화면 :8420
# 노트북: ssh -N -L 8420:127.0.0.1:8420 tx-edge-010 → http://127.0.0.1:8420
```

## 빠진 것

- 파이썬 환경(`py312`, `pkgs`), 볼트 검출 모델(455MB), 녹화 원본(`jrec/`, `record/`), 로그
- 005 빈피킹 원본 코드(`ebp_rebot/bin_picking`)
