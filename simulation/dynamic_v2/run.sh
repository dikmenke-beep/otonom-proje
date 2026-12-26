#!/usr/bin/env bash
# Dynamic obstacle demo: Gazebo (dynamic world) + SLAM + Nav2 + RViz + Gazebo GUI,
# then the Phase 15J mission with columns 3, 4 and 7 moving.
#   ./run.sh            moving columns
#   ./run.sh --static   same world, columns stay still (baseline)
#   ./run.sh --nogui    no RViz / Gazebo windows
set -o pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
STATIC=""
GUI=1
for arg in "$@"; do
  case "$arg" in
    --static) STATIC="--static" ;;
    --nogui)  GUI=0 ;;
    *) echo "Unknown option: $arg"; exit 2 ;;
  esac
done

source /opt/ros/jazzy/setup.bash
export TURTLEBOT3_MODEL=burger
export LIBGL_ALWAYS_SOFTWARE=1 GALLIUM_DRIVER=llvmpipe QT_QPA_PLATFORM=xcb
export ROS_DOMAIN_ID=91 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export GZ_PARTITION=tb3-dynamic-v2
export PYTHONDONTWRITEBYTECODE=1

if pgrep -x "(gz|ruby|rviz2|planner_server|controller_serv|async_slam_tool)" >/dev/null; then
  echo "Another simulation is still running. Close it first (or run: pkill -f 'gz sim'; pkill rviz2)."
  pgrep -a -x "(gz|ruby|rviz2|planner_server|controller_serv|async_slam_tool)"
  exit 1
fi

LOGS="$HERE/logs/$(date +%Y%m%d_%H%M%S)"
mkdir -p "$LOGS"
echo "Logs: $LOGS"
PIDS=()

start() {  # start <name> <command...> ; each in its own process group
  local name="$1"; shift
  setsid "$@" >"$LOGS/$name.log" 2>&1 &
  PIDS+=("$!")
  echo "started $name (pid $!)"
}

cleanup() {
  echo "Stopping everything..."
  for pid in "${PIDS[@]}"; do kill -INT -- "-$pid" 2>/dev/null; done
  sleep 5
  for pid in "${PIDS[@]}"; do kill -KILL -- "-$pid" 2>/dev/null; done
  echo "Stopped. Logs: $LOGS"
}
trap cleanup EXIT
trap 'exit 130' INT TERM

start gazebo ros2 launch "$HERE/world.launch.py" gui:=false use_sim_time:=true x_pose:=-2.0 y_pose:=-0.5
sleep 8
start slam ros2 launch slam_toolbox online_async_launch.py \
  slam_params_file:="$HOME/slam_config.yaml" use_sim_time:=true
start nav ros2 launch "$HERE/navigation.launch.py"

echo "Waiting for Nav2 to become active..."
for i in $(seq 1 90); do
  grep -q "Managed nodes are active" "$LOGS/nav.log" 2>/dev/null && break
  sleep 1
done
if ! grep -q "Managed nodes are active" "$LOGS/nav.log"; then
  echo "Nav2 did not become active in 90 s. See $LOGS/nav.log"
  exit 1
fi
echo "Nav2 active."
start recorder python3 "$HERE/record.py" "$LOGS"

if [ "$GUI" = 1 ]; then
  start rviz nice -n 10 rviz2 -d "$HERE/live.rviz" --ros-args -p use_sim_time:=true
  start gazebo_gui nice -n 10 gz sim -g -v2 --render-engine-gui ogre \
    --gui-config "$HERE/minimal_gazebo.config"
  sleep 15
fi

gz service -s /world/default/control --reqtype gz.msgs.WorldControl \
  --reptype gz.msgs.Boolean --timeout 5000 --req 'pause: false' >/dev/null 2>&1
python3 "$HERE/columns.py" --reset

echo "Starting mission ${STATIC:-(columns moving)}"
cd "$HERE"
python3 -u dynamic_mission.py $STATIC 2>&1 | tee "$LOGS/mission.log"
RESULT=${PIPESTATUS[0]}
echo "Mission exit code $RESULT. Windows stay open 20 s."
sleep 20
exit "$RESULT"
