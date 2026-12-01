#!/usr/bin/env bash
set -euo pipefail
if [[ $# -lt 1 ]]; then
  echo "Usage: run_ros_py2.sh SCRIPT.py [ROS remapping args ...]" >&2
  exit 2
fi
script="$1"
shift
case "$script" in
  person_ros_bbox_bridge.py|distance_estimator_v2.py|person_direction_estimator.py|linear_velocity_controller_dry_run.py|angular_velocity_controller_dry_run.py|person_following_integrated_dry_run.py) ;;
  *) echo "Unsupported script: $script" >&2; exit 2 ;;
esac
script_path="$HOME/person_detection/distance_estimation/$script"
if [[ ! -f "$script_path" ]]; then
  echo "Missing script: $script_path" >&2
  exit 1
fi
exec /usr/bin/python "$script_path" "$@"
