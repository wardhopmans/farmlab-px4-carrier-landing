#!/bin/bash
# Push the vehicle's run logs to the lab data repository, if one is cloned at ~/lab-data:
# every results/land/*.csv and *.log into <repo>/<today>/, one commit, one push. Recordings stay
# on the Pi. Called by fly.sh after each run, in the background; never fails a flight.
set -u
D=${LAB_DATA:-$HOME/lab-data}; [ -d "$D/.git" ] || exit 0
HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
day=$(date +%F); mkdir -p "$D/$day"
cp -u "$HERE"/results/land/*.csv "$HERE"/results/land/*.log "$D/$day/" 2>/dev/null
cd "$D" && git add -A && git commit -qm "$day: $(ls "$day" | grep -c csv) runs" 2>/dev/null; git push -q 2>/dev/null || echo "[sync] push failed, kept locally"
