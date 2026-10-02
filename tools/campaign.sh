#!/bin/bash
# Landing campaign. Cells are "<law> <yaw_rate>"; default is every law on both motions.
#   usage: campaign.sh [n] ["pi 0.0" "pi 0.15" ...]      -> results/campaign/<law>_yaw<rate>_rNN.csv
# Resumable: a cell with a contact record is skipped. CHECK=0: no ground truth in the
# mission. Plant identification is separate: MISSION=velstep ./run.sh out.csv
set -u
HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd); N=${1:-10}; shift || true
CELLS=("$@"); [ ${#CELLS[@]} -gt 0 ] || CELLS=("p 0.0" "p 0.15" "pi 0.0" "pi 0.15" "pid 0.0" "pid 0.15")
mkdir -p "$HERE/results/campaign"
for cell in "${CELLS[@]}"; do
  set -- $cell; law=$1; yaw=$2
  for i in $(seq 1 $N); do
    tag=$(printf "%s_yaw%s_r%02d" "$law" "${yaw/./p}" "$i")
    [ -f "$HERE/results/campaign/${tag}_contact.json" ] && { echo "$tag: done"; continue; }
    CHECK=0 "$HERE/run.sh" "$HERE/results/campaign/$tag.csv" "$yaw" - "$law" > "/tmp/cp_$tag.out" 2>&1
    echo "$tag: $(grep -oE 'TOUCHDOWN.*|MISS.*|ABORT.*' /tmp/cp_$tag.out | head -1 | cut -c1-60)"
  done
done
echo "CAMPAIGN DONE"
