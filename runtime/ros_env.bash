source "$(dirname -- "${BASH_SOURCE[0]}")/env.bash"
cd -- "$TASK_ROOT/workspace"
source /opt/ros/jazzy/setup.bash
export CONTINUOUS_INSTALL_PREFIX="${MIE1075_INSTALL_PREFIX:-install/round8}"
source "$CONTINUOUS_INSTALL_PREFIX/local_setup.bash"
export MIE1075_EVIDENCE_ROOT="$TASK_ROOT/workspace/log"
export MIE1075_MISSION_TOOLS="$TASK_ROOT/workspace/tools"
export CONTINUOUS_LAUNCH_FILE=continuous_demo_final.launch.py GRASP_LAUNCH_PACKAGE=perception_stage2
export CONTINUOUS_LOADED_PROFILE_REQUIRED=true
export CONTINUOUS_TRANSPORT_PROFILE="$TASK_ROOT/workspace/config/continuous_transport_profile.yaml"
export CONTINUOUS_SESSION_FILE="$TASK_ROOT/workspace/log/local_window.json"
export CONTINUOUS_CAMPAIGN=log/grasp_stage3/team_round8
export ROS_HOME="$TASK_ROOT/cache/ros-home"
