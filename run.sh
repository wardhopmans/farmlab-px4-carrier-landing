#!/bin/bash
# One landing run: Gazebo, PX4 SITL, the Micro XRCE-DDS agent, the loop.
#
#   usage: run.sh <out.csv> [carrier_yaw_rate] [beacon_sigma_m | -] [law p|pi|pid]
#   MISSION=velstep run.sh out.csv   re-identifies the plant instead of landing
#   LINK=mavlink run.sh out.csv      fly the MAVLink link instead of ROS 2 (bench fallback)
#   FIX=ros run.sh out.csv           take the carrier's fix from the /carrier/fix topic (ugv/beacon_node.py)
#
# ROS 2 is the lab's communication channel (docs/decisions.md): PX4's DDS client talks
# to the agent started here, and the loop uses px4_msgs built from the same PX4 version
# in $ROS_WS. The perception-control loop itself is one process either way.
#
# Three processes. PX4 attaches to the already-running Gazebo world by itself (it
# scans gz topics for /world/*/clock), so nothing is copied into the PX4 tree; the
# carrier model is found through GZ_SIM_RESOURCE_PATH.
set -u
HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
OUT=$(realpath -m "${1:?out.csv}"); YAWR=${2:-}; SERR=${3:-}; LAW=${4:-}
PX4=$HOME/PX4-Autopilot; B=$PX4/build/px4_sitl_default/bin
LINK=${LINK:-ros}; FIX=${FIX:-gz}; ROS_SETUP=${ROS_SETUP:-/opt/ros/jazzy/setup.bash}; ROS_WS=${ROS_WS:-$HOME/MDP/ros_ws}
export LD_LIBRARY_PATH=$HOME/.local/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}   # the agent's libraries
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
  pkill -9 -f 'MicroXRCEAgen[t]' 2>/dev/null
  pkill -9 -f 'ugv.beacon_nod[e]' 2>/dev/null
  # Kill the processes and the state they leave behind. A surviving DDS segment or
  # PX4 socket lock makes the next PX4 read a clock that runs backwards, which fails
  # its arming checks and hangs the run: the inherited stack leaves the same ones.
  rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_* /tmp/px4-sock-* /tmp/px4_lock-* 2>/dev/null
  sleep 1
}
cleanup
if [ "$LINK" = ros ]; then
  MicroXRCEAgent udp4 -p 8888 > "${OUT%.csv}_agent.log" 2>&1 &     # PX4 SITL's client connects to 127.0.0.1:8888 by itself
fi

# CARRIER_YAW=<rad>: the carrier's initial heading in the world (0 drives away from the vehicle,
# 3.14159 toward it, 1.5708 across its path); written into a copy of the world next to the output
if [ -n "${CARRIER_YAW:-}" ]; then
  sed "s|<pose>10 -1.5 0.05 0 0 0</pose>|<pose>10 -1.5 0.05 0 0 $CARRIER_YAW</pose>|" "${WORLD:-$HERE/sim/world.sdf}" > "${OUT%.csv}_world.sdf"
  WORLD="${OUT%.csv}_world.sdf"
fi
gz sim -r -s --headless-rendering --verbose=1 "${WORLD:-$HERE/sim/world.sdf}" > "${OUT%.csv}_gz.log" 2>&1 &
sleep 5
if [ "$FIX" = ros ]; then   # the carrier's beacon as a ROS 2 topic, from the simulated carrier
  ( cd "$HERE" && bash -c "source '$ROS_SETUP' && exec python3 -m ugv.beacon_node --sim" > "${OUT%.csv}_beacon.log" 2>&1 ) &
fi
# `tail -f /dev/null |` keeps PX4's console shell fed: on a closed stdin it
# re-prompts in a tight loop, 237 MB of "pxh>" a minute, and eats a core.
# PX4 spawns file://$PX4_GZ_MODELS/<model>/model.sdf; sim/ carries our composed
# x500_mono_cam_down, and the stock x500 and mono_cam it includes resolve through
# GZ_SIM_RESOURCE_PATH.
( cd "$PX4" && HEADLESS=1 PX4_GZ_MODELS="$HERE/sim" PX4_GZ_MODEL_POSE="0,${START_Y:-0},0.3,0,0,0" \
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
# Arm only once PX4 says it is ready - with more processes on the machine its boot
# can outlast a fixed sleep, and an early arm is denied silently. Takeoff with
# PX4's own commander: the API takeoff did not lift this vehicle in the previous
# stack and the commander always has. Retried until PX4 reports the takeoff.
for i in $(seq 1 60); do grep -q "Ready for takeoff" "${OUT%.csv}_px4.log" 2>/dev/null && break; sleep 1; done
sleep 3
for attempt in 1 2 3; do
  "$B/px4-commander" arm >/dev/null 2>&1; sleep 2
  "$B/px4-commander" takeoff >/dev/null 2>&1
  for i in $(seq 1 10); do grep -q "Takeoff detected" "${OUT%.csv}_px4.log" 2>/dev/null && break 2; sleep 1; done
  echo "[run] takeoff attempt $attempt not detected, retrying"
done

cd "$HERE"
if [ "$LINK" = ros ]; then
  # sourced in a subshell without -u: the ROS setup scripts reference unset variables
  bash -c "source '$ROS_SETUP' && source '$ROS_WS/install/setup.bash' && exec python3 -m landing.run '$OUT' ${YAWR:-0.0} ${SERR:--} $LAW" 2>&1 | tee "${OUT%.csv}.log"
else
  LINK=mavlink python3 -m landing.run "$OUT" ${YAWR:-0.0} ${SERR:--} $LAW 2>&1 | tee "${OUT%.csv}.log"
fi
rc=${PIPESTATUS[0]}
cleanup
echo "[run] exit $rc  ->  $OUT"
exit $rc
