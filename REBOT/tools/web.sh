#!/bin/bash
# reBot 관절 조그 웹 (127.0.0.1:18120)
cd ~/rebot_ws
pkill -f "rebot_ws/rebot_we[b].py" ; sleep 0.5
setsid nohup .venv/bin/python ~/rebot_ws/rebot_web.py > web.log 2>&1 < /dev/null &
