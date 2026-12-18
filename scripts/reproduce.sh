#!/usr/bin/env bash
set -eo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/../runtime/env.bash"
if [[ -z "${MIE1075_PRIVATE_ROOT:-}" ]]; then
    # The lock lives outside the private /tmp mount and serializes independent clones.
    # The driver also performs a process-based ROS/Gazebo idle check before starting.
    [[ -d "$HOME/.gz" ]] || mkdir -- "$HOME/.gz"
    [[ -S /mnt/wslg/.X11-unix/X0 ]] || { echo 'WSLg X11 socket is unavailable.' >&2; exit 2; }
    exec flock -n "/tmp/mie1075-simulation-$(id -u).lock" bash runtime/private_mounts.bash bash scripts/reproduce.sh "$@"
fi
unset AMENT_PREFIX_PATH COLCON_PREFIX_PATH CMAKE_PREFIX_PATH PYTHONPATH ROS_PACKAGE_PATH
unset ROS_DISCOVERY_SERVER ROS_STATIC_PEERS ROS_LOCALHOST_ONLY
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export MIE1075_INSTALL_PREFIX=install/round8 OMP_NUM_THREADS=2 OPENBLAS_NUM_THREADS=2 YOLO_OFFLINE=true
source runtime/ros_env.bash
cd -- "$TASK_ROOT"
exec runtime/baseline_python/bin/python -B scripts/reproduce.py "${1:-R7F01}"
