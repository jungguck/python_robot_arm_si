#!/bin/bash
# reBot B601-RS 녹화 + 팔 조작 (엣지PC 리눅스, 예: TX-EDGE-010)
#   ./run_rebot.sh          시작 (팔 서버 :8421 + 녹화 화면 :8420, 둘 다 127.0.0.1)
#   ./run_rebot.sh stop     끄기
# 노트북에서:  ssh -N -L 8420:127.0.0.1:8420 tx-edge-010   →  브라우저 http://127.0.0.1:8420
# 먼저 can0 켜기 (재부팅마다, sudo):  ~/rebot_ws/can_up.sh
set -u
HERE="$(cd "$(dirname "$0")" && pwd)"
VENV="${REBOT_VENV:-$HOME/rebot_ws/.venv}"
LOG="$HERE/logs"
mkdir -p "$LOG"

stop() {
  # 폴더 나누기(2026-11-30) 전 경로(맨 위)로 떠 있는 것도 같이 끈다
  pkill -f "$HERE/(backend/)?record_ap[p]\.py" ; pkill -f "$HERE/(robot/)?rebot_arm_serve[r]\.py" ; pkill -f "$HERE/(backend/)?wrist_recor[d]\.py"
  pkill -f "rebot_ws/rebot_we[b].py"     # 예전 조그 웹 (CAN 같이 쓰면 충돌)
  sleep 1
}

if [ "${1:-}" = "stop" ]; then stop; echo "stopped"; exit 0; fi

ip -br link show can0 2>/dev/null | grep -q "UP" || echo "!! can0 꺼짐 — 먼저 ~/rebot_ws/can_up.sh (sudo)"
stop

# 카메라(D405) 녹화 프로그램은 젯슨용 librealsense(Python 3.8) 로 돈다 — PyPI pyrealsense2 는 glibc 2.38 필요
cat > "$HERE/cam_python.sh" <<'EOF'
#!/bin/bash
export LD_LIBRARY_PATH=/usr/local/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}
export PYTHONPATH=$HOME/tx-edge-cache/librealsense
export PYTHONNOUSERSITE=1
exec /usr/bin/python3 "$@"
EOF
chmod +x "$HERE/cam_python.sh"

export WXAI_PYTHON="$HERE/cam_python.sh"
# reBot 은 IP 가 아니라 CAN 으로 붙는다 — 화면 '로봇 IP' 는 기록·ping 용으로 이 엣지PC 주소
export WXAI_ARM_IP="${WXAI_ARM_IP:-$(ip -4 -o addr show eth0 2>/dev/null | awk '{print $4}' | cut -d/ -f1)}"
[ -n "$WXAI_ARM_IP" ] || unset WXAI_ARM_IP
export WXAI_RECORD_DIR="${WXAI_RECORD_DIR:-$HOME/rebot_ws/record}"
cd "$HERE"
setsid nohup "$VENV/bin/python" "$HERE/robot/rebot_arm_server.py" > "$LOG/arm_server.log" 2>&1 < /dev/null &
setsid nohup "$VENV/bin/python" "$HERE/backend/record_app.py" --port 8420 > "$LOG/record_app.log" 2>&1 < /dev/null &
sleep 3
ss -ltn | grep -E ":(8420|8421) " || { echo "!! 시작 실패 — $LOG 확인"; tail -5 "$LOG"/*.log; exit 1; }
echo "OK  arm :8421 · 화면 :8420 · 녹화 저장 $WXAI_RECORD_DIR"
