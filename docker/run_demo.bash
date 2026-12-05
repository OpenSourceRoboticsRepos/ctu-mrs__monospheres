#!/bin/bash
# Headless MonoSpheres exploration demo in FlightForge (replication helper, not upstream).
# Same sequence as monospheres/tmux_scripts/flightforge_monospheres/session.yml, but without tmux:
# every process runs in the background with its output in $LOGDIR, FlightForge renders offscreen.
#
# Env: DEMO_DURATION (s of exploration to record, default 300), FF_WORLD (override world_name),
#      VIO_TIMEOUT (default 180), LOGDIR (default /out if writable, else /tmp/demo_logs)

DEMO_DURATION=${DEMO_DURATION:-300}
VIO_TIMEOUT=${VIO_TIMEOUT:-180}
if [ -z "${LOGDIR:-}" ]; then
  if [ -d /out ] && [ -w /out ]; then LOGDIR=/out; else LOGDIR=/tmp/demo_logs; fi
fi
mkdir -p "$LOGDIR"
export UAV_NAME=uav1 USE_SIM_TIME=true RMW_IMPLEMENTATION=rmw_zenoh_cpp
export ROS_LOG_DIR=$LOGDIR/ros
source /opt/ros/jazzy/setup.bash
source /ws/install/setup.bash
source /opt/monospheres-venv/bin/activate
set -u

SESSION=/ws/src/monospheres/tmux_scripts/flightforge_monospheres
cd "$SESSION"
FF_SH=${FLIGHTFORGE_SH:-$(ls /opt/flightforge/mrs_flight_forge.sh 2>/dev/null | head -1)}

PIDS=()
start() { # name cmd...
  local name=$1; shift
  echo "[demo] starting $name: $*"
  setsid bash -c "$*" > "$LOGDIR/$name.log" 2>&1 &
  PIDS+=($!); eval "PID_$name=$!"
}
cleanup() {
  echo "[demo] shutting down"
  for p in "${PIDS[@]}"; do kill -INT -- -$p 2>/dev/null; done
  sleep 5
  for p in "${PIDS[@]}"; do kill -KILL -- -$p 2>/dev/null; done
}
trap cleanup EXIT
fail() { echo "[demo] ERROR: $*"; echo "[demo] RESULT: FAIL"; exit 1; }
wait_topic() { # topic timeout
  timeout "$2" ros2 topic echo --once "$1" > /dev/null 2>&1
}

nvidia-smi --query-gpu=name,memory.used,memory.total --format=csv,noheader 2>/dev/null || echo "[demo] (no nvidia-smi)"
echo "[demo] FlightForge: $FF_SH"
[ -x "$FF_SH" ] || fail "FlightForge binary not found"

# optional world override
SIMCFG=./config/simulator.yaml
if [ -n "${FF_WORLD:-}" ]; then
  sed "s/^  world_name: .*/  world_name: \"$FF_WORLD\"/" ./config/simulator.yaml > /tmp/simulator.yaml
  SIMCFG=/tmp/simulator.yaml
fi
echo "[demo] world: $(grep -E '^  world_name' $SIMCFG)"

start flightforge "$FF_SH -RenderOffscreen -nosound"
start router "ros2 run rmw_zenoh_cpp rmw_zenohd"
echo "[demo] waiting for FlightForge game ports 8551/1985"
for i in $(seq 1 180); do
  (exec 3<>/dev/tcp/127.0.0.1/8551) 2>/dev/null && (exec 3<>/dev/tcp/127.0.0.1/1985) 2>/dev/null && break
  kill -0 $PID_flightforge 2>/dev/null || { tail -30 $LOGDIR/flightforge.log; fail "FlightForge exited"; }
  sleep 2
done
(exec 3<>/dev/tcp/127.0.0.1/8551) 2>/dev/null || fail "FlightForge did not open its ports"
echo "[demo] FlightForge is listening"; sleep 5

start simulator "ros2 launch mrs_uav_flightforge_simulator flightforge_simulator.launch.py custom_config:=$SIMCFG"
start hw_api "ros2 launch mrs_uav_flightforge_simulator hw_api.launch.py"
start vio "ros2 launch mrs_open_vins_core open_vins.launch.py config_path:=./config/open_vins/estimator_config.yaml"
start vins_republisher "ros2 launch mrs_vins_republisher vins_republisher.launch.py camera_pitch:=0 camera_roll:=0 camera_yaw:=0"
start core "ros2 launch mrs_uav_core core.launch.py platform_config:=./config/platform_config.yaml world_config:=./config/world_config.yaml custom_config:=./config/custom_config.yaml network_config:=./config/network_config.yaml"
start takeoff "ros2 launch mrs_uav_autostart automatic_start.launch.py custom_config:=./config/automatic_start.yaml"

echo "[demo] waiting for the camera and the MRS core"
wait_topic /uav1/rgb/image_raw 120 && echo "[demo] camera images OK" || echo "[demo] WARNING: no image on /uav1/rgb/image_raw yet"
wait_topic /uav1/control_manager/diagnostics 180 || fail "MRS core did not start"
sleep 10
echo "[demo] arming + offboard (takeoff.sh)"
bash ./takeoff.sh > $LOGDIR/takeoff_cmd.log 2>&1

echo "[demo] waiting for takeoff"
python3 /ws/docker/wait_takeoff.py --height 2.5 --timeout 120 || fail "takeoff did not happen"

start monitor "python3 /ws/docker/demo_monitor.py --odom /uav1/estimation_manager/odom_main /uav1/hw_api/ground_truth --csv $LOGDIR/exploration_progress.csv"

echo "[demo] waiting for OpenVINS (timeout ${VIO_TIMEOUT}s)"
ros2 run monospheres waitForVio.sh $VIO_TIMEOUT || fail "VIO NOT INITIALIZED"
start monospheres "ros2 launch monospheres monospheres.launch.py config:=flightforge.yaml"
sleep 4
echo "[demo] goforward 4 m"; ros2 run monospheres goforward5m.sh > $LOGDIR/goforward.log 2>&1
sleep 16
echo "[demo] start exploration"; ros2 service call /navigation/setstate_exploring std_srvs/srv/Empty > $LOGDIR/setstate.log 2>&1 || echo "[demo] setstate_exploring call failed"
sleep 10
echo "[demo] switch estimator to open_vins"
ros2 service call /$UAV_NAME/estimation_manager/change_estimator mrs_msgs/srv/String "{value: open_vins}" > $LOGDIR/change_estimator.log 2>&1
grep -E "success|message" $LOGDIR/change_estimator.log | tail -2

echo "[demo] exploring for ${DEMO_DURATION}s"
T=0; CRASH=""
while [ $T -lt $DEMO_DURATION ]; do
  sleep 10; T=$((T+10))
  for n in flightforge simulator hw_api vio core monospheres; do
    v=PID_$n; kill -0 ${!v} 2>/dev/null || CRASH="$CRASH $n"
  done
  [ -n "$CRASH" ] && { echo "[demo] process exited:$CRASH"; break; }
  grep "\[monitor\]" $LOGDIR/monitor.log | tail -1
done

kill -INT -- -$PID_monitor 2>/dev/null; sleep 8
grep "\[monitor\] FINAL" $LOGDIR/monitor.log
TRACEBACKS=$(grep -c "Traceback" $LOGDIR/monospheres.log)
echo "[demo] python tracebacks in monospheres log: $TRACEBACKS (callback exceptions are caught by safe_callback)"
grep -m3 -A3 Traceback $LOGDIR/monospheres.log | tail -8
VOL=$(grep -oP "max_explored_volume_m3=\K[0-9.]+" $LOGDIR/monitor.log | tail -1)
DIST=$(grep -oP "odom_main msgs=\d+ distance_flown_m=\K[0-9.]+" $LOGDIR/monitor.log | tail -1)
echo "[demo] SUMMARY explored_volume_m3=${VOL:-0} distance_flown_m=${DIST:-0} crashed=[${CRASH# }] duration=${T}s"
if [ -z "$CRASH" ] && [ "$(echo "${VOL:-0} > 0" | bc)" = 1 ] && [ "$(echo "${DIST:-0} > 5" | bc)" = 1 ]; then
  echo "[demo] RESULT: PASS"
else
  echo "[demo] RESULT: FAIL"
fi
