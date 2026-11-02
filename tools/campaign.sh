#!/bin/bash
# Landing campaign. Cells are "<law> <yaw_rate> [<carrier_heading_rad>]"; default is every law on
# both motions. A heading sets the carrier's start direction (3.14159: toward the vehicle).
#   usage: campaign.sh [n] ["pi 0.0" "pi 0.15" "pi 0.0 3.14159" ...]  -> <dir>/<law>_yaw<rate>[_hdg<h>]_rNN.csv
#   CAMPAIGN_DIR=<dir> (default results/campaign); LINK and FIX pass through to run.sh
#   RANDOM_TURNS=1: the yaw rate is the carrier's MAXIMUM; it redraws its yaw rate every 5 s, seeded by the run number
#   RANDOM_START=1: draw the initial cross-track offset from +-0.40 m (seeded by run), as the inherited campaign did
# Resumable: a cell with a contact record is skipped. CHECK=0: no ground truth in the
# mission. Plant identification is separate: MISSION=velstep ./run.sh out.csv
set -u
HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd); N=${1:-10}; shift || true
CELLS=("$@"); [ ${#CELLS[@]} -gt 0 ] || CELLS=("p 0.0" "p 0.15" "pi 0.0" "pi 0.15" "pid 0.0" "pid 0.15")
DIR=${CAMPAIGN_DIR:-$HERE/results/campaign}; mkdir -p "$DIR"
# One campaign at a time. Two loops racing on the same machine interleave their writes
# into each other's logs and corrupt both; it cost a night's data on 2026-11-02.
exec 9>"${TMPDIR:-/tmp}/campaign.lock"
flock -n 9 || { echo "campaign.sh: another campaign is already running - refusing to start"; exit 1; }
for cell in "${CELLS[@]}"; do
  set -- $cell; law=$1; yaw=$2; hdg=${3:-}
  for i in $(seq 1 $N); do
    tag=$(printf "%s_yaw%s%s%s%s_r%02d" "$law" "${yaw/./p}" "${hdg:+_hdg${hdg/./p}}" "${RANDOM_TURNS:+_rnd}" "${RANDOM_START:+_off}" "$i")
    [ -f "$DIR/${tag}_contact.json" ] && { echo "$tag: done"; continue; }
    # the inherited campaign drew the initial cross-track offset from +-0.40 m, seeded; match it
    sy=$([ -n "${RANDOM_START:-}" ] && python3 -c "import random;random.seed(20260918+$i);print('%.3f'%random.uniform(-0.40,0.40))" || echo 0)
    CHECK=0 START_Y="$sy" CARRIER_YAW="$hdg" RANDOM_TURNS="${RANDOM_TURNS:+$i}" "$HERE/run.sh" "$DIR/$tag.csv" "$yaw" - "$law" > "/tmp/cp_$tag.out" 2>&1
    echo "$tag: $(grep -oE 'TOUCHDOWN.*|MISS.*|ABORT.*' /tmp/cp_$tag.out | head -1 | cut -c1-60)"
  done
done
echo "CAMPAIGN DONE"
