#!/bin/bash
# Assemble the presentation clip in the supervisor's layout:
#   right, large: the simulation view from the carrier's broadcast camera
#   left, top:    the trajectory panel      left, bottom: the drone camera
#
#   usage: make_video.sh <recdir> <out.mp4> [fps]
#
# Frames are named by simulation time, so the three streams are resampled onto one
# clock here and the clip plays at real simulated speed whatever the RTF was.
set -eu
REC=${1:?recdir}; OUT=${2:?out.mp4}; FPS=${3:-10}
TMP=$(mktemp -d)
for s in chase traj cam banner; do
  n=$(ls "$REC/$s"/*.png 2>/dev/null | wc -l); [ "$n" -gt 5 ] || { echo "missing stream $s"; exit 1; }
  # concat demuxer with per-frame durations from the simulation stamps
  python3 - "$REC/$s" "$TMP/$s.txt" <<'PY'
import glob, os, sys
fs = sorted(glob.glob(os.path.join(sys.argv[1], '*.png')))
st = [float(os.path.basename(f)[:-4]) for f in fs]
with open(sys.argv[2], 'w') as o:
    for i, f in enumerate(fs):
        d = (st[i+1] - st[i]) if i + 1 < len(fs) else 0.1
        o.write(f"file '{os.path.abspath(f)}'\nduration {max(d, 0.01):.3f}\n")
    o.write(f"file '{os.path.abspath(fs[-1])}'\n")
PY
  nice -n 19 ffmpeg -y -loglevel error -threads 1 -f concat -safe 0 -i "$TMP/$s.txt" -r $FPS -pix_fmt yuv420p "$TMP/$s.mp4"
done
# layout: left column of two 480x356 panels with a 4 px black rule between them and a
# 4 px black rule before the 1280x720 simulation view -> 1764x720
nice -n 19 ffmpeg -y -loglevel error -threads 1 -i "$TMP/chase.mp4" -i "$TMP/traj.mp4" -i "$TMP/cam.mp4" -i "$TMP/banner.mp4" -filter_complex "
  [0:v]scale=1280:720,drawtext=fontfile=/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf:text='Simulation View':fontcolor=white:fontsize=22:box=1:boxcolor=black@0.55:boxborderw=6:x=10:y=8,pad=1284:720:4:0:black[r];
  [1:v]scale=480:356,drawtext=fontfile=/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf:text='Trajectory':fontcolor=white:fontsize=22:box=1:boxcolor=black@0.55:boxborderw=6:x=10:y=8,pad=480:360:0:0:black[tl];
  [2:v]scale=480:356,drawtext=fontfile=/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf:text='Drone Camera View':fontcolor=white:fontsize=22:box=1:boxcolor=black@0.55:boxborderw=6:x=10:y=8,pad=480:360:0:4:black[bl];
  [tl][bl]vstack=inputs=2[l];
  [l][r]hstack=inputs=2[body];
  [3:v]scale=1764:56[bn];
  [body][bn]vstack=inputs=2[v]" -map "[v]" -r $FPS -c:v libx264 -crf 20 -pix_fmt yuv420p "$TMP/body.mp4"
# title card 2.5 s, clip, end card 3 s
for c in title end; do ffmpeg -y -loglevel error -loop 1 -t $([ $c = title ] && echo 2.5 || echo 3) -i "$REC/$c.png" -r $FPS -pix_fmt yuv420p "$TMP/$c.mp4"; done
printf "file '%s'\nfile '%s'\nfile '%s'\n" "$TMP/title.mp4" "$TMP/body.mp4" "$TMP/end.mp4" > "$TMP/all.txt"
ffmpeg -y -loglevel error -f concat -safe 0 -i "$TMP/all.txt" -c copy "$OUT"
echo "[video] wrote $OUT ($(du -h "$OUT" | cut -f1))"
