#!/bin/bash
# Campaign: PI straight x10, PI turning x10, P turning x10 as the control group.
# CHECK=0: no ground truth touches the mission (the frame check is a diagnostic).
#   usage: campaign.sh [n]   -> results/campaign/<law>_yaw<rate>_rNN.csv, resumable
set -u
HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd); N=${1:-10}
mkdir -p "$HERE/results/campaign"
for cell in "pi 0.0" "pi 0.15" "p 0.15"; do
  set -- $cell; law=$1; yaw=$2
  for i in $(seq 1 $N); do
    tag=$(printf "%s_yaw%s_r%02d" "$law" "${yaw/./p}" "$i")
    [ -f "$HERE/results/campaign/${tag}_contact.json" ] && { echo "$tag: done"; continue; }
    CHECK=0 "$HERE/run.sh" "$HERE/results/campaign/$tag.csv" "$yaw" - "$law" > "/tmp/cp_$tag.out" 2>&1
    echo "$tag: $(grep -oE 'TOUCHDOWN.*|MISS.*|ABORT.*' /tmp/cp_$tag.out | head -1 | cut -c1-60)"
  done
done
echo "CAMPAIGN DONE"
