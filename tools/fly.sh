#!/bin/bash
# One landing on the vehicle, numbered by itself: the next free results/land/<prefix><N>.csv.
#
#   tools/fly.sh            -> results/land/c<N>.csv, .mjpeg, .log with the lab's standing settings
#   tools/fly.sh m          -> another prefix (m<N>) for another series
#   TRACK_S=20 tools/fly.sh -> any knob in front overrides its default here (TRACK_S, FF, MAX_V, LAW, MISSION, ...)
#
# The defaults are the demo's settings of 4 November 2026 (docs/lab.md, docs/decisions.md).
cd "$(dirname "$0")/.." || exit 1
P=${1:-c}; N=1; while [ -e "results/land/$P$N.csv" ]; do N=$((N + 1)); done
mkdir -p results/land
echo "[fly] run $P$N"
export MARKERS=${MARKERS:-markers_avular_new} DETECT_HALF=${DETECT_HALF:-1} STATE=${STATE:-ros} TRACK_S=${TRACK_S:-4}
# the demo's settings, 4 Nov 2026 (docs/decisions.md): a settled hover before the descent, a corner hold below 0.9 m,
# the commit gate at 0.6 m, 0.33 m/s down
export DESCENT=${DESCENT:-0.33} SETTLE=${SETTLE:-0.15} SETTLE_S=${SETTLE_S:-1} TURN_HOLD=${TURN_HOLD:-10} TURN_HOLD_S=${TURN_HOLD_S:-0.3}
export TURN_HOLD_TOP=${TURN_HOLD_TOP:-0.9} COMMIT=${COMMIT:-0.08}
export HW=1 LINK=mavlink PX4_URL=${PX4_URL:-/dev/ttyACM0} MISSION=${MISSION:-land} EV=${EV:-1} AUTO_OFFBOARD=${AUTO_OFFBOARD:-1}
export MAX_V=${MAX_V:-0.5} MAX_S=${MAX_S:-900} REC=${REC-results/land/$P$N.mjpeg}
python3 -m landing.run "results/land/$P$N.csv" 0 - "${LAW:-pid}" 2>&1 | tee "results/land/$P$N.log"
tools/sync_data.sh &    # the logs to the lab data repository, if one is set up (docs/lab.md); never blocks
