# 🔩 NO_ROS_ROBOTSYSTEM — 볼트 빈피킹 (ROS 없이)

통 속 볼트를 손목 카메라(RealSense D405)로 찾아 트로센 팔로 잡는다.
ROS2 노드였던 것을 **파이썬 객체 하나(`RobotState`)를 공유하는 구조**로 바꿨다.

```mermaid
flowchart LR
    CAM["📷 D405"] --> DET["검출<br/>yolo_pipeline · sam2 · dino_sam"]
    DET -->|"볼트 3D 좌표"| ST[("RobotState<br/>공유 상태")]
    ST --> EX["grasp_executor<br/>파지 상태머신"]
    EX --> ST
    ST <--> BR["robot_bridge<br/>trossen_arm 드라이버 + IK"]
    BR --> ARM["🦾 트로센 팔"]
```

## 실행

```bash
conda activate trossen
cd ~/jk_ws/src/NO_ROS_ROBOTSYSTEM
python go_to_scan_pose.py     # 스캔 자세로
python motion_pipeline.py     # 전체: 로봇 100Hz + 검출 스레드
python go_home.py             # 끝나면 홈으로
```

## 파일

| 분류 | 파일 | 하는 일 |
|---|---|---|
| ▶️ 실행 | `motion_pipeline.py` | 전체 파이프라인. 메인 스레드 100Hz 로봇 제어, 검출 스레드 따로 |
| | `main_pipeline.py` | 로봇 연결만 유지 (항상 켜 두는 베이스) |
| 👁️ 검출 | `yolo_pipeline.py` | RT-DETRv2 볼트 검출 모듈 (`step(state)` 매 루프) |
| | `sam2_bolt_detector.py` | SAM 2 볼트 검출 + 3D 좌표 |
| | `dino_sam_bolt_detector.py` | DINOv2 + MobileSAM 볼트 검출 + 3D 좌표 |
| 🤖 제어 | `grasp_executor.py` | 볼트 파지 상태머신 (ROS `GraspExecutor` 노드를 옮김) |
| | `robot_bridge.py` | 실제 로봇 연결 — trossen_arm 드라이버 + 내장 IK |
| | `robot_state.py` | ROS 토픽 대신 쓰는 공유 상태 객체 |
| 🧭 자세 | `go_to_scan_pose.py` · `go_home.py` | 스캔 자세 / 홈으로 |
| 🎮 수동 | `gui_control.py` · `tui_control.py` | 관절 직접 조작 (GUI · 터미널) |
| 🧪 시험 | `test_wrist_camera.py` · `test_top_camera.py` | 손목 / 탑뷰 카메라 검출 시험 |
