#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/jazzy/setup.bash
phase_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
export CMAKE_PREFIX_PATH="$(printf '%s:' /opt/ros/jazzy/opt/*_vendor)${CMAKE_PREFIX_PATH:-}"
export PYTHONPATH="$(printf '%s:' /opt/ros/jazzy/opt/{gz_transport,gz_msgs}_vendor/lib/python)${PYTHONPATH:-}"
cmake -S "$phase_dir" -B "$phase_dir/build"
cmake --build "$phase_dir/build" -j2
python3 -B "$phase_dir/run_test.py" "$@"
