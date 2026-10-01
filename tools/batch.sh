#!/bin/bash
# Feedback comparison: re-identify the plant, then p / pi / pid, straight and turning.
#   usage: batch.sh [n per cell]   -> results/fb/<law>_<motion>_rNN.csv
set -u
HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd); N=${1:-3}
mkdir -p "$HERE/results/fb"
[ -f "$HERE/results/fb/velstep.csv" ] || MISSION=velstep "$HERE/run.sh" "$HERE/results/fb/velstep.csv" 0.0 - p > /tmp/fb_velstep.out 2>&1
for law in p pi pid; do
  for yaw in 0.0 0.15; do
    for i in $(seq 1 $N); do
      tag=$(printf "%s_yaw%s_r%02d" "$law" "${yaw/./p}" "$i")
      [ -f "$HERE/results/fb/${tag}_contact.json" ] && { echo "$tag: done"; continue; }
      "$HERE/run.sh" "$HERE/results/fb/$tag.csv" "$yaw" - "$law" > "/tmp/fb_$tag.out" 2>&1
      echo "$tag: $(grep -oE 'TOUCHDOWN.*|MISS.*|ABORT.*' /tmp/fb_$tag.out | head -1)"
    done
  done
done
echo "BATCH DONE"
