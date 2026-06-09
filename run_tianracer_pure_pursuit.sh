#!/usr/bin/env bash
set -euo pipefail

REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE_DIR="$(cd "$REPO_DIR/../.." && pwd)"
cd "$WORKSPACE_DIR"

source /opt/ros/noetic/setup.bash
if [ -f devel/setup.bash ]; then
  source devel/setup.bash
fi

ROBOT_NAME="${ROBOT_NAME:-tianracer}"
MAP="${MAP:-tianracer_racetrack.yaml}"
GUI="${GUI:-true}"
RVIZ="${RVIZ:-true}"
GENERATE_RACELINE="${GENERATE_RACELINE:-false}"
SIM_LAUNCH="${SIM_LAUNCH:-simulation_pure_pursuit.launch}"

X_POS="${X_POS:--0.1280142192950174}"
Y_POS="${Y_POS:-0.037590464277656555}"
Z_POS="${Z_POS:-0}"
YAW_POS="${YAW_POS:-1.4741085070999471}"

RACELINE="${RACELINE:-$REPO_DIR/tianracer_navigation/racelines/tianracer_racetrack_tracking_line.csv}"
MAP_YAML="$REPO_DIR/tianracer_gazebo/maps/$MAP"
RVIZ_CONFIG="${RVIZ_CONFIG:-$REPO_DIR/tianracer_gazebo/rviz/pure_pursuit_map.rviz}"

LOCALIZATION_MODE="${LOCALIZATION_MODE:-odom}"
USE_ROBOT_LOCALIZATION="${USE_ROBOT_LOCALIZATION:-false}"
if [ -z "${ENABLE_AMCL+x}" ]; then
  if [ "$LOCALIZATION_MODE" = "odom" ]; then
    ENABLE_AMCL=false
  else
    ENABLE_AMCL=true
  fi
fi
if [ "$USE_ROBOT_LOCALIZATION" = "true" ]; then
  SIM_ODOM_TOPIC="${SIM_ODOM_TOPIC:-raw_odom}"
  SIM_ODOM_PUBLISH_TF="${SIM_ODOM_PUBLISH_TF:-false}"
  LOCALIZATION_ODOM_TOPIC="${LOCALIZATION_ODOM_TOPIC:-/$ROBOT_NAME/odometry/filtered}"
else
  SIM_ODOM_TOPIC="${SIM_ODOM_TOPIC:-odom}"
  SIM_ODOM_PUBLISH_TF="${SIM_ODOM_PUBLISH_TF:-true}"
  LOCALIZATION_ODOM_TOPIC="${LOCALIZATION_ODOM_TOPIC:-/$ROBOT_NAME/odom}"
fi
START_DELAY="${START_DELAY:-5}"

PP_SPEED_SCALE="${PP_SPEED_SCALE:-0.75}"
PP_MAX_SPEED="${PP_MAX_SPEED:-0.35}"
PP_MIN_SPEED="${PP_MIN_SPEED:-0.05}"
PP_LOOKAHEAD_MIN="${PP_LOOKAHEAD_MIN:-0.50}"
PP_LOOKAHEAD_GAIN="${PP_LOOKAHEAD_GAIN:-0.30}"
PP_MAX_STEER="${PP_MAX_STEER:-0.42}"
PP_MARKER_FRAME="${PP_MARKER_FRAME:-map}"

cleanup_old_sim() {
  for pid in $(pgrep -f '^/usr/bin/python3 /opt/ros/noetic/bin/roslaunch tianracer_gazebo simulation.*launch' || true); do
    kill -INT "$pid" || true
  done
  pkill -TERM -f '/opt/ros/noetic/lib/move_base/move_base' 2>/dev/null || true
  pkill -TERM -f '/opt/ros/noetic/lib/amcl/amcl' 2>/dev/null || true
  pkill -TERM -f 'tianracer_navigation/script/localization_adapter.py' 2>/dev/null || true
  pkill -TERM -f 'tianracer_navigation/script/raceline_pure_pursuit.py' 2>/dev/null || true
  pkill -TERM -x rviz 2>/dev/null || true
  sleep 2
  pkill -TERM -x gzserver 2>/dev/null || true
  pkill -TERM -x gzclient 2>/dev/null || true
}

cleanup_this_run() {
  for pid in "${PP_PID:-}" "${LOCALIZATION_PID:-}" "${RVIZ_PID:-}" "${SIM_PID:-}"; do
    if [ -n "$pid" ]; then
      kill -INT "$pid" 2>/dev/null || true
    fi
  done
  sleep 1
  for pid in "${PP_PID:-}" "${LOCALIZATION_PID:-}" "${RVIZ_PID:-}" "${SIM_PID:-}"; do
    if [ -n "$pid" ]; then
      kill -TERM "$pid" 2>/dev/null || true
    fi
  done
  pkill -TERM -x gzserver 2>/dev/null || true
  pkill -TERM -x gzclient 2>/dev/null || true
}

wait_for_topic() {
  local topic="$1"
  local timeout_s="${2:-30}"
  local start
  start="$(date +%s)"
  while ! rostopic list 2>/dev/null | grep -qx "$topic"; do
    if [ $(( $(date +%s) - start )) -ge "$timeout_s" ]; then
      echo "Timed out waiting for topic: $topic" >&2
      return 1
    fi
    sleep 0.5
  done
}

if [ "$GENERATE_RACELINE" = "true" ] || [ ! -f "$RACELINE" ]; then
  rosrun tianracer_navigation generate_tianracer_raceline.py \
    --map-yaml "$MAP_YAML" \
    --tracking-output "$RACELINE" \
    --output "$REPO_DIR/tianracer_navigation/racelines/tianracer_racetrack_raceline.csv" \
    --centerline-output "$REPO_DIR/tianracer_navigation/racelines/tianracer_racetrack_centerline.csv"
fi

cleanup_old_sim

roslaunch tianracer_gazebo "$SIM_LAUNCH" \
  robot_name:="$ROBOT_NAME" \
  map:="$MAP" \
  gui:="$GUI" \
  enable_amcl:="$ENABLE_AMCL" \
  enable_robot_localization:="$USE_ROBOT_LOCALIZATION" \
  odom_topic:="$SIM_ODOM_TOPIC" \
  odom_publish_tf:="$SIM_ODOM_PUBLISH_TF" \
  initial_pose_x:="$X_POS" \
  initial_pose_y:="$Y_POS" \
  initial_pose_a:="$YAW_POS" \
  x_pos:="$X_POS" \
  y_pos:="$Y_POS" \
  z_pos:="$Z_POS" \
  Y_pos:="$YAW_POS" &
SIM_PID=$!

trap cleanup_this_run EXIT

if [ "$USE_ROBOT_LOCALIZATION" = "true" ]; then
  wait_for_topic "/$ROBOT_NAME/raw_odom" 45
  wait_for_topic "/$ROBOT_NAME/imu" 45
  wait_for_topic "/$ROBOT_NAME/odometry/filtered" 45
else
  wait_for_topic "/$ROBOT_NAME/odom" 45
fi
if [ "$LOCALIZATION_MODE" != "odom" ]; then
  wait_for_topic "/$ROBOT_NAME/amcl_pose" 45
fi
sleep "$START_DELAY"

rosrun tianracer_navigation localization_adapter.py \
  _mode:="$LOCALIZATION_MODE" \
  _odom_topic:="$LOCALIZATION_ODOM_TOPIC" \
  _amcl_topic:=/$ROBOT_NAME/amcl_pose \
  _output_topic:=/$ROBOT_NAME/amcl_localized_odom \
  _map_frame:=map \
  _base_frame:=$ROBOT_NAME/base_footprint &
LOCALIZATION_PID=$!

rosrun tianracer_navigation raceline_pure_pursuit.py \
  _robot_name:="$ROBOT_NAME" \
  _raceline:="$RACELINE" \
  _pose_topic:=/$ROBOT_NAME/amcl_localized_odom \
  _command_topic:=/$ROBOT_NAME/ackermann_cmd_stamped \
  _speed_scale:="$PP_SPEED_SCALE" \
  _max_speed:="$PP_MAX_SPEED" \
  _min_speed:="$PP_MIN_SPEED" \
  _lookahead_min:="$PP_LOOKAHEAD_MIN" \
  _lookahead_gain:="$PP_LOOKAHEAD_GAIN" \
  _max_steer:="$PP_MAX_STEER" \
  _marker_frame:="$PP_MARKER_FRAME" &
PP_PID=$!

if [ "$RVIZ" = "true" ]; then
  rviz -d "$RVIZ_CONFIG" &
  RVIZ_PID=$!
fi

wait "$SIM_PID"
