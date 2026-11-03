#!/bin/bash
# One landing on the vehicle, numbered by itself: the next free results/land/<prefix><N>.csv.
#
#   tools/fly.sh            -> results/land/c<N>.csv, .mjpeg, .log with the lab's standing settings
#   tools/fly.sh m          -> another prefix (m<N>) for another series
#   TRACK_S=20 tools/fly.sh -> any knob in front overrides its default here (TRACK_S, FF, MAX_V, LAW, MISSION, ...)
#
# The defaults are the moving-carrier landing of 2 November 2026 (docs/lab.md).
cd "$(dirname "$0")/.." || exit 1
P=${1:-c}; N=1; while [ -e "results/land/$P$N.csv" ]; do N=$((N + 1)); done
mkdir -p results/land
echo "[fly] run $P$N"
export MARKERS=${MARKERS:-markers_avular_new} DETECT_HALF=${DETECT_HALF:-1} STATE=${STATE:-ros} TRACK_S=${TRACK_S:-5}
export HW=1 LINK=mavlink PX4_URL=${PX4_URL:-/dev/ttyACM0} MISSION=${MISSION:-land} EV=${EV:-1} AUTO_OFFBOARD=${AUTO_OFFBOARD:-1}
export MAX_V=${MAX_V:-0.5} MAX_S=${MAX_S:-900} REC=${REC-results/land/$P$N.mjpeg}
python3 -m landing.run "results/land/$P$N.csv" 0 - "${LAW:-pid}" 2>&1 | tee "results/land/$P$N.log"
tools/sync_data.sh &    # the logs to the lab data repository, if one is set up (docs/lab.md); never blocks
