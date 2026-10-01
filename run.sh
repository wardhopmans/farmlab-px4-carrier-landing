#!/bin/bash
# One landing run: Gazebo, PX4 SITL, the loop. No ROS, no agent, no bridges.
#
#   usage: run.sh <out.csv> [carrier_yaw_rate] [start_fix_error "north,east" | -] [law p|pi|pid]
#   MISSION=velstep run.sh out.csv   re-identifies the plant instead of landing
#
# Three processes. PX4 attaches to the already-running Gazebo world by itself (it
# scans gz topics for /world/*/clock), so nothing is copied into the PX4 tree; the
# carrier model is found through GZ_SIM_RESOURCE_PATH.
set -u
HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
OUT=$(realpath -m "${1:?out.csv}"); YAWR=${2:-}; SERR=${3:-}; LAW=${4:-}
PX4=$HOME/PX4-Autopilot; B=$PX4/build/px4_sitl_default/bin
export GZ_SIM_RESOURCE_PATH=$HERE/sim:$PX4/Tools/simulation/gz/models
export GZ_IP=127.0.0.1
mkdir -p "$(dirname "$OUT")"
python3 "$HERE/tools/gen_vehicle.py"
python3 "$HERE/tools/gen_carrier.py"

# Kill by exact name or by a pattern that cannot match this script's own argv:
# `gz si[m]` matches "gz sim" but the literal string "gz si[m]" does not match
# itself. A plain `pkill -f "gz sim"` killed the shell that invoked it.
cleanup () {
  pkill -9 -x px4 2>/dev/null
  for p in $(pgrep -f 'gz si[m]'); do kill -9 "$p" 2>/dev/null; done
  sleep 1
}
cleanup

gz sim -r -s --verbose=1 "$HERE/sim/world.sdf" > "${OUT%.csv}_gz.log" 2>&1 &
sleep 5
# `tail -f /dev/null |` keeps PX4's console shell fed: on a closed stdin it
# re-prompts in a tight loop, 237 MB of "pxh>" a minute, and eats a core.
# PX4 spawns file://$PX4_GZ_MODELS/<model>/model.sdf; sim/ carries our composed
# x500_mono_cam_down, and the stock x500 and mono_cam it includes resolve through
# GZ_SIM_RESOURCE_PATH.
( cd "$PX4" && HEADLESS=1 PX4_GZ_MODELS="$HERE/sim" PX4_GZ_MODEL_POSE="0,0,0.3,0,0,0" \
    bash -c 'tail -f /dev/null | make px4_sitl gz_x500_mono_cam_down' > "${OUT%.csv}_px4.log" 2>&1 ) &
for i in $(seq 1 40); do "$B/px4-param" show COM_POWER_COUNT >/dev/null 2>&1 && break; sleep 1; done

# Preflight. Carried over verbatim from ~500 runs of the previous harness: without
# the magnetometer reset PX4 stops arming partway through a batch, and the MPC_*
# values are the ones the plant was identified with.
for kv in "CAL_MAG0_XOFF 0" "CAL_MAG0_YOFF 0" "CAL_MAG0_ZOFF 0" "EKF2_MAG_CHECK 0" \
          "COM_ARM_MAG_STR 0" "COM_POWER_COUNT 0" "NAV_DLL_ACT 0" "SIM_BAT_MIN_PCT 90" \
          "MPC_ACC_HOR 3.0" "MPC_ACC_HOR_MAX 5.0" "MPC_JERK_AUTO 4.0" "MPC_JERK_MAX 8.0" \
          "MPC_XY_VEL_P_ACC 1.8" "MPC_XY_VEL_D_ACC 0.2" "MPC_XY_VEL_I_ACC 0.4"; do
  "$B/px4-param" set $kv >/dev/null 2>&1
done
sleep 8   # the old harness needed this long before the EKF would let it arm
# Takeoff with PX4's own commander: the API takeoff did not lift this vehicle in
# the previous stack and the commander always has. run.py takes over airborne.
"$B/px4-commander" arm >/dev/null 2>&1; sleep 2
"$B/px4-commander" takeoff >/dev/null 2>&1

cd "$HERE" && python3 -m landing.run "$OUT" ${YAWR:-0.0} ${SERR:--} $LAW 2>&1 | tee "${OUT%.csv}.log"
rc=${PIPESTATUS[0]}
cleanup
echo "[run] exit $rc  ->  $OUT"
exit $rc
