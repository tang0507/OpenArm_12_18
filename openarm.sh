#!/usr/bin/env bash
set -euo pipefail
root="$(cd "$(dirname "$0")" && pwd)"
kit="${ISAAC_SIM_DIR:-$HOME/isaac_ws/third_party/isaac-sim-6.0.1-clean/isaacsim}"
case ${1:-help} in
  ik) shift; exec python3 "$root/palm_ik.py" "$@" ;;
  sim) shift; script="$root/A725_Forceps/sim_target.py" ;;
  view) shift; script="$root/A725_Forceps/View_Forceps.py" ;;
  *) echo '用法：./openarm.sh ik [X Y Z] | sim [X Y Z] | view [--rerun]   (world, mm)'
     exit 0 ;;
esac
if [[ ! -x "$kit/python.sh" ]]; then
    echo "找不到 $kit/python.sh，請設定 ISAAC_SIM_DIR" >&2
    exit 1
fi
exec 9>"${XDG_RUNTIME_DIR:-/tmp}/isaac-sim-full-${UID}.lock"
flock -n 9 || { echo '請先關閉其他 Isaac Sim 視窗或等待模擬完成。' >&2; exit 1; }
unset PYTHONPATH PYTHONHOME PYTHONEXE LD_LIBRARY_PATH ROS_DISTRO ROS_VERSION AMENT_PREFIX_PATH
unset CMAKE_PREFIX_PATH COLCON_PREFIX_PATH VIRTUAL_ENV CONDA_PREFIX
export PYTHONNOUSERSITE=1
export LD_PRELOAD="$kit/extsDeprecated/omni.isaac.ml_archive/pip_prebundle/nvidia/nccl/lib/libnccl.so.2"
cd "$kit"
exec "$kit/python.sh" "$script" "$@"
