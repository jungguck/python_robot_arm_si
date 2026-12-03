#!/bin/bash
# 트로센 WXAI 팔 녹화 + 팔 조작 (엣지PC 리눅스, 예: TX-EDGE-009 → 팔 192.168.1.104 (eth1 직결, 009 eth1 = 192.168.1.159/32))
#   ./run_trossen.sh          시작 (팔 서버 :8421 + 녹화 화면 :8420, 둘 다 127.0.0.1)
#   ./run_trossen.sh stop     끄기
# 노트북에서:  ssh -N -L 8420:127.0.0.1:8420 tx-edge-009   →  브라우저 http://127.0.0.1:8420
# 팔 드라이버: ~/wxai_venv (trossen_arm 1.11.0, 인터넷 없으면 노트북에서 휠 받아 설치)
# ⚠ 엣지PC 시계가 1970 이면 녹화 폴더가 화면 목록에 안 보임 → 노트북에서
#    ssh -t <엣지PC> "sudo date -s '$(Get-Date -Format 'yyyy-MM-dd HH:mm:ss')'"   (PowerShell)
set -u
HERE="$(cd "$(dirname "$0")" && pwd)"
VENV="${WXAI_VENV:-$HOME/wxai_venv}"
LOG="$HERE/logs"
mkdir -p "$LOG"

stop() {
  # 폴더 나누기(2026-11-30) 전 경로(맨 위)로 떠 있는 것도 같이 끈다
  pkill -f "$HERE/(backend/)?record_ap[p]\.py" ; pkill -f "$HERE/(robot/)?arm_serve[r]\.py" ; pkill -f "$HERE/(backend/)?wrist_recor[d]\.py"
  sleep 1
}

if [ "${1:-}" = "stop" ]; then stop; echo "stopped"; exit 0; fi

[ "$(date +%Y)" -ge 2025 ] || echo "!! 시계가 $(date +%F) — 녹화 폴더 이름이 틀림 (위 sudo date 로 맞추기)"
stop

# 카메라(D405) 녹화 프로그램은 젯슨용 librealsense(Python 3.8) 로 돈다
cat > "$HERE/cam_python.sh" <<'EOF'
#!/bin/bash
export LD_LIBRARY_PATH=/usr/local/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}
export PYTHONPATH=$HOME/tx-edge-cache/librealsense
export PYTHONNOUSERSITE=1
exec /usr/bin/python3 "$@"
EOF
chmod +x "$HERE/cam_python.sh"

export WXAI_PYTHON="$HERE/cam_python.sh"
export WXAI_ARM_IP="${WXAI_ARM_IP:-192.168.1.104}"     # 화면 '로봇 IP' 기본값
export WXAI_RECORD_DIR="${WXAI_RECORD_DIR:-$HOME/wxai_record_data}"
cd "$HERE"
setsid nohup "$VENV/bin/python" "$HERE/robot/arm_server.py" > "$LOG/arm_server.log" 2>&1 < /dev/null &
setsid nohup "$VENV/bin/python" "$HERE/backend/record_app.py" --port 8420 > "$LOG/record_app.log" 2>&1 < /dev/null &
sleep 3
ss -ltn | grep -E ":(8420|8421) " || { echo "!! 시작 실패 — $LOG 확인"; tail -5 "$LOG"/*.log; exit 1; }
echo "OK  arm :8421 · 화면 :8420 · 로봇 IP 기본 $WXAI_ARM_IP · 녹화 저장 $WXAI_RECORD_DIR"
