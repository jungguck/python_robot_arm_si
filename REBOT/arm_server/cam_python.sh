#!/bin/bash
export LD_LIBRARY_PATH=/usr/local/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}
export PYTHONPATH=$HOME/tx-edge-cache/librealsense
export PYTHONNOUSERSITE=1
exec /usr/bin/python3 "$@"
