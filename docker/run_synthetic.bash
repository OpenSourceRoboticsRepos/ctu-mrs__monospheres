#!/bin/bash
# CPU-only closed-loop MonoSpheres exploration demo (replication helper, not upstream).
# FlightForge/OpenVINS/MRS are replaced by docker/synthetic_world.py (procedural forest, kinematic UAV
# following the paths MonoSpheres sends to the trajectory generator, OpenVINS-like SLAM points).
# The MonoSpheres node itself is unmodified (ros2 launch monospheres monospheres.launch.py config:=flightforge.yaml).
#
# Env: DEMO_DURATION (s of exploration, default 300), LOGDIR (default /out if writable, else /tmp/demo_logs)
DEMO_DURATION=${DEMO_DURATION:-300}
if [ -z "${LOGDIR:-}" ]; then
  if [ -d /out ] && [ -w /out ]; then LOGDIR=/out; else LOGDIR=/tmp/demo_logs; fi
fi
mkdir -p "$LOGDIR"
export ROS_LOG_DIR=$LOGDIR/ros
# no zenoh router needed: plain DDS inside the container, isolated by ROS_DOMAIN_ID
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-129}
source /opt/ros/jazzy/setup.bash
source /ws/install/setup.bash
source /opt/monospheres-venv/bin/activate

PIDS=()
start() { local name=$1; shift; echo "[demo] starting $name: $*"; setsid bash -c "$*" > "$LOGDIR/$name.log" 2>&1 & PIDS+=($!); eval "PID_$name=$!"; }
cleanup() { for p in "${PIDS[@]}"; do kill -INT -- -$p 2>/dev/null; done; sleep 4; for p in "${PIDS[@]}"; do kill -KILL -- -$p 2>/dev/null; done; }
trap cleanup EXIT
fail() { echo "[demo] ERROR: $*"; echo "[demo] RESULT: FAIL"; exit 1; }

start synthetic_world "python3 /ws/docker/synthetic_world.py --seed ${SEED:-1}"
sleep 3
start monitor "python3 /ws/docker/demo_monitor.py --odom /uav1/hw_api/ground_truth --csv $LOGDIR/exploration_progress.csv"
start monospheres "ros2 launch monospheres monospheres.launch.py config:=flightforge.yaml use_sim_time:=false"

echo "[demo] waiting for the first SphereMap"
for i in $(seq 1 90); do
  grep -q "spheres=[1-9]" $LOGDIR/monitor.log 2>/dev/null && break
  kill -0 $PID_monospheres 2>/dev/null || { tail -40 $LOGDIR/monospheres.log; fail "monospheres exited"; }
  sleep 2
done
grep "\[monitor\]" $LOGDIR/monitor.log | tail -1
echo "[demo] goforward 4 m (monospheres/scripts/goforward5m.sh, as in the tmux session)"
UAV_NAME=uav1 timeout 30 ros2 run monospheres goforward5m.sh > $LOGDIR/goforward.log 2>&1 || echo "[demo] goforward failed"
sleep 10
echo "[demo] start exploration"
timeout 30 ros2 service call /navigation/setstate_exploring std_srvs/srv/Empty > $LOGDIR/setstate.log 2>&1 && echo "[demo] exploring" || echo "[demo] setstate_exploring call failed"

echo "[demo] exploring for ${DEMO_DURATION}s"
T=0; CRASH=""
while [ $T -lt $DEMO_DURATION ]; do
  sleep 10; T=$((T+10))
  for n in synthetic_world monospheres; do v=PID_$n; kill -0 ${!v} 2>/dev/null || CRASH="$CRASH $n"; done
  [ -n "$CRASH" ] && { echo "[demo] process exited:$CRASH"; break; }
  grep "\[monitor\] t=" $LOGDIR/monitor.log | tail -1 | sed 's/.*\[monitor\]/[monitor]/'
  grep "\[synth\] pos" $LOGDIR/synthetic_world.log | tail -1 | sed 's/.*\[synth\]/[synth]/'
done

kill -INT -- -$PID_monitor 2>/dev/null; kill -INT -- -$PID_synthetic_world 2>/dev/null; sleep 6
grep "\[monitor\] FINAL" $LOGDIR/monitor.log
grep "\[synth\] FINAL" $LOGDIR/synthetic_world.log
NPATH=$(grep -c "SENT PATH TO TRAJ GENERATOR" $LOGDIR/monospheres.log)
TRACEBACKS=$(grep -c "Traceback" $LOGDIR/monospheres.log)
echo "[demo] paths sent by MonoSpheres: $NPATH; python tracebacks in monospheres log: $TRACEBACKS"
grep -m2 -B2 -A6 Traceback $LOGDIR/monospheres.log | head -30
VOL=$(grep -oP "max_explored_volume_m3=\K[0-9.]+" $LOGDIR/monitor.log | tail -1)
DIST=$(grep -oP "distance_flown_m=\K[0-9.]+" $LOGDIR/monitor.log | tail -1)
COLL=$(grep -oP "\[synth\] FINAL collisions=\K[0-9]+" $LOGDIR/synthetic_world.log | tail -1)
CLEAR=$(grep -oP "min_clearance_to_trunk_surface_m=\K[0-9.]+" $LOGDIR/synthetic_world.log | tail -1)
echo "[demo] SUMMARY explored_volume_m3=${VOL:-0} distance_flown_m=${DIST:-0} paths=$NPATH collisions=${COLL:-?} min_clearance_m=${CLEAR:-?} crashed=[${CRASH# }] duration=${T}s"
if [ -z "$CRASH" ] && [ "$(echo "${VOL:-0} > 0" | bc)" = 1 ] && [ "$(echo "${DIST:-0} > 5" | bc)" = 1 ]; then
  echo "[demo] RESULT: PASS"
else
  echo "[demo] RESULT: FAIL"
fi
