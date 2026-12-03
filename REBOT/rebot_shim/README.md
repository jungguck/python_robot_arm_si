# rebot_shim — 빈피킹을 reBot B601-RS 로 돌리기 위한 `trossen_arm` 대체 패키지

빈피킹(`bin_picking/`, TX-EDGE-005 efee704)은 Trossen 드라이버를 약 150곳에서 직접 부른다.
이 폴더를 `PYTHONPATH` 맨 앞에 두면 `import trossen_arm` 이 이 패키지를 불러서 **빈피킹 코드를 고치지 않고** reBot 으로 돈다.

```bash
export PYTHONPATH=$HOME/rebot_ws/ebp_rebot/rebot_shim     # 010 예시
python run.py --config primary_config/config.json ...
```

## 하는 일

| Trossen 호출 | reBot 에서 |
|---|---|
| `set_all_positions` / `set_arm_positions` / `set_joint_position` | 200Hz MIT 제어 루프의 5차(min-jerk) 궤적. `goal_time 0` = 스트리밍(속도 앞먹임) |
| `set_cartesian_positions(pose, joint/cartesian, T, blocking)` | Pinocchio IK (reBot URDF). `cartesian` = 직선 경로를 20ms 간격으로 IK |
| `get_cartesian_positions` / `_velocities` | FK / Jacobian |
| `set_gripper_position(m)` / `get_gripper_position` | 그리퍼 모터 rad ↔ m 선형 변환 (보정값 필요) |
| `get_*_external_effort(s)` | 측정 토크 − 중력 토크, 렌치 = (Jᵀ)⁺τ — **단위·크기가 Trossen 과 다름 → 판정 기준 재튜닝** |
| `set_all_modes` / `set_motor_parameters` / `set_end_effector` | 받아서 기억만 (팔은 계속 위치 유지) |
| `cleanup` | 토크 끔 |

- 공구 좌표계 = URDF `gripper_end` (+ `REBOT_TCP_OFFSET_M`). 원점 자세에서 x 앞·z 위, J6 이 x 축으로 돈다 → Trossen 규약과 같음.
- 안전: 시작 시 URDF 한계 밖이면 거부, 켠 뒤 첫 피드백으로 기준 다시 잡고 kp 1초 램프, 관절 최고속도 `REBOT_MAX_JOINT_SPEED`(1.5 rad/s)로 짧은 goal_time 늘림, 스트림 한 번에 0.15 rad 초과 거부, 추종 오차 25° 초과 → 그 자리 유지 + 오류, 피드백 0.3초 끊김 → `feedback loss` 오류(빈피킹 복구 경로가 알아듣는 문구).

## 환경변수

| 이름 | 기본 | 뜻 |
|---|---|---|
| `REBOT_FAKE` | – | `1` = 가짜 팔 |
| `REBOT_REPO` | `~/rebot_ws/reBotArm_control_py` | 공식 저장소 (게인·motorbridge 래퍼) |
| `REBOT_URDF` | `urdf/ReBot_Arm_RS.urdf` | 공식 URDF 사본 |
| `REBOT_TCP_OFFSET_M` | 0 | gripper_end → 공구점 x 거리 (실측) |
| `REBOT_GRIP_OPEN_RAD` / `REBOT_GRIP_CLOSE_RAD` / `REBOT_GRIP_MAX_M` | 4.7293 / 0 / 0.040 | 그리퍼 모터 각 ↔ 손가락 한쪽 이동량. 2026-11-18 실측: J7 영점 = 완전히 닫힘, 끝까지 벌림 +270.97° = 손가락 사이 80mm. `none` = 미보정 |
| `REBOT_MAX_JOINT_SPEED` | 1.5 | rad/s |

## 테스트 (리눅스/WSL — pinocchio 는 Windows 용이 없음)

```bash
cd rebot_shim && python -m pytest -q tests          # 20개
```

## 아직 (다음 단계)

- 빈피킹 쪽 Trossen 고유값: HOME/SLEEP/스캔/드롭 관절값, `vision/urdf_fk.py`(WXAI 링크값), `fsm/path_select.py` WXAI 해석적 IK, 그리퍼·힘 판정 기준.
- 고정 카메라(`T_base_cam`) — 카메라 보정은 뒤로 미룸 (2026-11-18 사용자 결정).
- URDF 출처: Seeed `reBotArm_control_py` (urdf/RS/urdf/ReBot_Arm_RS.urdf, 3524ebc).
