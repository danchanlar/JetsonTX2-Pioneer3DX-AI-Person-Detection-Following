#!/usr/bin/env bash
set -euo pipefail
root="$HOME/person_detection/jetson-inference"
script="$HOME/person_detection/distance_estimation/person_detector_bbox_view_rotated.py"
if [[ ! -f "$script" ]]; then echo "Missing detector: $script" >&2; exit 1; fi
if [[ ! -d "$root/build/aarch64/bin" ]]; then echo "Missing jetson-inference build: $root" >&2; exit 1; fi
export LD_LIBRARY_PATH="$root/build/aarch64/lib:/usr/local/cuda/lib64:${LD_LIBRARY_PATH:-}"
export PYTHONPATH="$root/python/python:$root/utils/python/python:$root/build/aarch64/lib/python/3.6:${PYTHONPATH:-}"
cd "$root/build/aarch64/bin"
# The camera detector is not a rospy node. Ignore ROS __name/__log arguments
# injected by roslaunch, since its own CLI may reject them.
exec /usr/bin/python3 "$script"
