#!/bin/bash
# Delete the last run of a series on the vehicle, files and data-repository copy alike: a false start
# that should not count. usage: drop_last.sh [prefix]   (default c)
set -u
cd "$(dirname "$0")/.." || exit 1
P=${1:-c}; last=$(ls results/land/$P*.csv 2>/dev/null | sed "s|.*/$P||; s|\.csv||" | sort -n | tail -1)
[ -n "$last" ] || { echo "no $P runs"; exit 1; }
rm -f results/land/$P$last.csv results/land/$P$last.log results/land/$P$last.mjpeg results/land/$P$last.avi
echo "dropped $P$last"
D=${LAB_DATA:-$HOME/lab-data}
if [ -d "$D/.git" ] && ls "$D"/*/$P$last.csv >/dev/null 2>&1; then
  (cd "$D" && git rm -q */$P$last.csv */$P$last.log 2>/dev/null; git commit -qm "drop $P$last" && git push -q 2>/dev/null || echo "[sync] push failed, kept locally")
fi
