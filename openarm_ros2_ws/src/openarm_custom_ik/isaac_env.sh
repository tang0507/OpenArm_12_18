#!/usr/bin/env bash
# Isaac Sim 6 ships Python 3.12. Never mix it with the host's Python 3.10 ROS modules.
set -eo pipefail
kit="${ISAAC_SIM_DIR:-$HOME/isaac_ws/third_party/isaac-sim-6.0.1-clean/isaacsim}"
ros="$kit/exts/isaacsim.ros2.core/humble"
if [[ ! -x "$kit/kit/python/bin/python3" || ! -f "$ros/lib/librmw_fastrtps_cpp.so" ]]; then
    echo "Check ISAAC_SIM_DIR and the bundled Humble libraries under $ros" >&2
    exit 1
fi
exec 9>"${XDG_RUNTIME_DIR:-/tmp}/isaac-sim-full-${UID}.lock"
flock -n 9 || { echo "Another OpenArm Isaac session is running" >&2; exit 1; }
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONHOME PYTHONEXE VIRTUAL_ENV CONDA_PREFIX ROS_VERSION ROS_PYTHON_VERSION
export ROS_DISTRO=humble RMW_IMPLEMENTATION=rmw_fastrtps_cpp PYTHONNOUSERSITE=1
export PYTHONPATH="$ros/rclpy" LD_LIBRARY_PATH="$ros/lib"
export CARB_APP_PATH="$kit/kit" ISAAC_PATH="$kit" EXP_PATH="$kit/apps" RESOURCE_NAME=IsaacSim
script="$(dirname "$(realpath "$0")")/isaac_live.py"
cd "$kit"
source "$kit/setup_python_env.sh"
export LD_PRELOAD="$kit/kit/libcarb.so:$kit/extsDeprecated/omni.isaac.ml_archive/pip_prebundle/nvidia/nccl/lib/libnccl.so.2"
exec "$kit/kit/python/bin/python3" -u "$script" "$@"
