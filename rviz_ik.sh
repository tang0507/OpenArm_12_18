#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/openarm_ros2_ws"
unset AMENT_PREFIX_PATH COLCON_PREFIX_PATH CMAKE_PREFIX_PATH LD_LIBRARY_PATH PYTHONPATH
export PATH=/usr/bin:/bin
export ROS_DOMAIN_ID=72 ROS_LOCALHOST_ONLY=1
export ROS_LOG_DIR="$PWD/log/rviz_ik"
export OPENBLAS_NUM_THREADS=1
source /opt/ros/humble/setup.bash
source install/local_setup.bash
case ${1:-start} in
  start) exec ros2 launch openarm_custom_ik demo.launch.py ;;
  headless) exec ros2 launch openarm_custom_ik demo.launch.py rviz:=false ;;
  target)
    [[ $# == 4 ]] || { echo 'Usage: ./rviz_ik.sh target X Y Z (mm)' >&2; exit 2; }
    exec timeout 10 ros2 topic pub --once -w 1 /openarm_demo/target_mm geometry_msgs/msg/Point "{x: $2, y: $3, z: $4}" ;;
  joints) exec timeout 10 ros2 topic echo --once /openarm_demo/joint_states ;;
  controllers) exec ros2 control list_controllers -c /openarm_demo/controller_manager ;;
  check) exec ros2 run openarm_custom_ik verify.py ;;
  test) exec /usr/bin/python3 test_motion.py ;;
  *) echo 'Usage: ./rviz_ik.sh [start|headless|target X Y Z|joints|controllers|check|test]' >&2; exit 2 ;;
esac
