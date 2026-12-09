#!/usr/bin/env bash
# Issue #46 stage4 SITL launcher: the default complete parameter set used for
# the stage4-r83..r95 runs (nominal EXPLORE ranking, probe closed loop, corridor
# return). Run on the HP worktree (~/px4_ros_ws); one SITL at a time.
#
# Usage:
#   scripts/sitl/issue46_stage4.sh                 # headless validation run
#   scripts/sitl/issue46_stage4.sh --gui           # Gazebo GUI (demo config)
#   scripts/sitl/issue46_stage4.sh --gui --rviz    # Gazebo GUI + RViz
#   scripts/sitl/issue46_stage4.sh --run stage4-r96
#
# GUI note: start the SSH session with the desktop session's display, e.g.
#   export DISPLAY=:0
#   export XAUTHORITY=$(ls /run/user/1000/.mutter-Xwaylandauth.* | head -1)
# The --gui profile is sitl_native_acceptance_gui.yaml (only
# max_vehicle_status_age_s raised to 5 s for GUI load; NOT acceptance).
set -euo pipefail

usage() {
  sed -n '2,16p' "$0" | sed 's/^# \{0,1\}//'
}

GUI=0
RVIZ=0
RUN_NAME=""
while [ $# -gt 0 ]; do
  case "$1" in
    --gui) GUI=1 ;;
    --rviz) RVIZ=1 ;;
    --run)
      [ $# -ge 2 ] || { echo "--run needs a name" >&2; exit 2; }
      RUN_NAME="$2"
      shift
      ;;
    -h|--help) usage; exit 0 ;;
    *) echo "unknown argument: $1" >&2; usage; exit 2 ;;
  esac
  shift
done

cd "$(dirname "$0")/../.."
# ROS setup scripts reference unbound variables; keep nounset off while sourcing.
set +u
source /opt/ros/jazzy/setup.bash
source install/setup.bash
set -u

if [ -z "$RUN_NAME" ]; then
  last="$(ls -d log/issue46/stage4-r[0-9]* 2>/dev/null |
    sed 's/.*stage4-r//; s/-.*//' | grep -E '^[0-9]+$' | sort -n | tail -1 || true)"
  RUN_NAME="stage4-r$(( ${last:-0} + 1 ))"
fi

CONFIG=src/px4_powerplant_mission/config/sitl_native_acceptance.yaml
if [ "$GUI" -eq 1 ]; then
  CONFIG=src/px4_powerplant_mission/config/sitl_native_acceptance_gui.yaml
  : "${DISPLAY:=:0}"
  export DISPLAY
fi
PROFILE=src/px4_powerplant_mission/config/stage4_probe_loop.yaml
OUT=log/issue46/$RUN_NAME

CMD=(python3 validation/sitl/run_acceptance.py
  --scenario powerplant --detection-mode none --sensor-profile native
  --native-expected-camera-hz 10 --native-expected-lidar-hz 15
  --config-file "$CONFIG"
  --motion-profile "$PROFILE"
  --px4-position-takeoff --takeoff-region-radius-m 3.0 --takeoff-region-height-m 6.2
  --takeoff-hover-s 1.8 --reaction-budget-s 0.5
  --stop-after mission --explore-duration 600 --timeout 1800 --startup-timeout 900
  --px4-root "$HOME/drone-simulation" --output-dir "$OUT"
  --motion-envelope-admission --render-context egl)
if [ "$GUI" -eq 1 ]; then
  CMD+=(--gui)
fi

printf 'run:    %s\nconfig: %s\noutput: %s\n' "$RUN_NAME" "$CONFIG" "$OUT"
setsid nohup "${CMD[@]}" > "/tmp/${RUN_NAME}.log" 2>&1 < /dev/null &
echo "started (log /tmp/${RUN_NAME}.log)"

if [ "$RVIZ" -eq 1 ]; then
  export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-25}"
  export ROS2CLI_ENABLE_DAEMON=0
  setsid nohup ros2 launch px4_powerplant_mission visualization.launch.py \
    use_sim_time:=true > "/tmp/${RUN_NAME}-rviz.log" 2>&1 < /dev/null &
  echo "rviz started (log /tmp/${RUN_NAME}-rviz.log)"
fi
