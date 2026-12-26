#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/jazzy/setup.bash
export PYTHONPATH="$(printf '%s:' /opt/ros/jazzy/opt/{gz_transport,gz_msgs}_vendor/lib/python)${PYTHONPATH:-}"
export PYTHONDONTWRITEBYTECODE=1
exec python3 -B "$(dirname "${BASH_SOURCE[0]}")/stack.py" "$@"
