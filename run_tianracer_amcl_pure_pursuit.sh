#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$SCRIPT_DIR"

export LOCALIZATION_MODE="${LOCALIZATION_MODE:-amcl_odom}"
export ENABLE_AMCL="${ENABLE_AMCL:-true}"
export USE_ROBOT_LOCALIZATION="${USE_ROBOT_LOCALIZATION:-true}"
export SIM_LAUNCH="${SIM_LAUNCH:-simulation_pure_pursuit.launch}"
export GUI="${GUI:-true}"
export RVIZ="${RVIZ:-true}"

# 25s-class speed table for the current racetrack, using EKF odom + AMCL map correction.
export PP_MAX_SPEED="${PP_MAX_SPEED:-1.80}"
export PP_SPEED_SCALE="${PP_SPEED_SCALE:-1.00}"
export PP_LOOKAHEAD_MIN="${PP_LOOKAHEAD_MIN:-0.70}"
export PP_LOOKAHEAD_GAIN="${PP_LOOKAHEAD_GAIN:-0.30}"
export PP_MAX_STEER="${PP_MAX_STEER:-0.42}"

exec "$SCRIPT_DIR/run_tianracer_pure_pursuit.sh"
