#!/bin/bash
# motorbridge WS gateway (localhost only). 노트북에서 ssh -L 9002:127.0.0.1:9002 tx-edge-010 으로 접속
cd ~/rebot_ws
exec .venv/bin/motorbridge-gateway -- --bind 127.0.0.1:9002
