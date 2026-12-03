#!/bin/bash
# reBot B601-RS: PCAN-USB -> can0 1Mbps (sudo 필요)
set -e
sudo ip link set can0 down 2>/dev/null || true
sudo ip link set can0 type can bitrate 1000000 restart-ms 100
sudo ip link set can0 up
ip -details link show can0 | head -4
