# Source from Bash before running project tools.
task_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)"
export TASK_ROOT="$task_root"
export MIE1075_R8_ROOT="$task_root" COLCON_HOME="$task_root/cache/colcon"
ulimit -c 0
export TMPDIR="$task_root/temp" TMP="$task_root/temp" TEMP="$task_root/temp"
export XDG_CACHE_HOME="$task_root/cache/xdg" XDG_CONFIG_HOME="$task_root/cache/config"
export XDG_DATA_HOME="$task_root/cache/data" XDG_STATE_HOME="$task_root/cache/state"
export PIP_CACHE_DIR="$task_root/cache/pip" UV_CACHE_DIR="$task_root/cache/uv"
export CONDA_PKGS_DIRS="$task_root/cache/conda" CONDA_ENVS_PATH="$task_root/runtime/conda"
export PYTHONDONTWRITEBYTECODE=1 TORCH_HOME="$task_root/cache/torch"
export HF_HOME="$task_root/cache/huggingface" CUDA_CACHE_PATH="$task_root/cache/cuda"
export TORCH_EXTENSIONS_DIR="$task_root/cache/torch-extensions" TRITON_CACHE_DIR="$task_root/cache/triton"
export CCACHE_DIR="$task_root/cache/ccache" YOLO_CONFIG_DIR="$task_root/cache/ultralytics"
export MPLCONFIGDIR="$task_root/cache/matplotlib" WANDB_DIR="$task_root/cache/wandb"
export WANDB_MODE=disabled ROS_LOG_DIR="$task_root/cache/ros-log"
export GZ_LOG_PATH="$task_root/cache/gz-log" GZ_FUEL_CACHE_PATH="$task_root/cache/gz-fuel"
mkdir -p -- "$TMPDIR" "$XDG_CACHE_HOME" "$XDG_CONFIG_HOME" "$XDG_DATA_HOME" "$XDG_STATE_HOME" "$ROS_LOG_DIR" "$GZ_FUEL_CACHE_PATH" "$GZ_LOG_PATH"
cd -- "$task_root"
# Read-only runtime provenance commands do not refresh the Git index.
export GIT_OPTIONAL_LOCKS=0
