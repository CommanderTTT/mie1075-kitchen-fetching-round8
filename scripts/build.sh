#!/usr/bin/env bash
set -eo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/../runtime/env.bash"
unset AMENT_PREFIX_PATH COLCON_PREFIX_PATH CMAKE_PREFIX_PATH PYTHONPATH ROS_PACKAGE_PATH
source /opt/ros/jazzy/setup.bash
cd -- "$TASK_ROOT/workspace"
mkdir -p log/grasp_stage3
export CMAKE_BUILD_PARALLEL_LEVEL="${MIE1075_BUILD_JOBS:-3}"
export MAKEFLAGS="-j$CMAKE_BUILD_PARALLEL_LEVEL"
colcon --log-base log/build_round8 build --base-paths src \
  --build-base build/round8 --install-base install/round8 --executor sequential \
  --packages-up-to perception_stage2 pick_place_orchestrator mobile_manipulator_gazebo \
  mobile_manipulator_nav mobile_manipulator_moveit_config ur_description \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
cmake -S tools/performance_plugin -B build/stage4_timing -DCMAKE_BUILD_TYPE=Release
cmake --build build/stage4_timing \
  --target stage4_timing_probe mie1075_native_clock mie1075_native_physical_evidence --parallel 2
cd -- "$TASK_ROOT"
python3 -B scripts/integrity.py build
