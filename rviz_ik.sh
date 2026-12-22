#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/openarm_ros2_ws"
unset AMENT_PREFIX_PATH COLCON_PREFIX_PATH CMAKE_PREFIX_PATH LD_LIBRARY_PATH PYTHONPATH
export PATH=/usr/bin:/bin
export ROS_DOMAIN_ID=72 ROS_LOCALHOST_ONLY=1
export ROS_LOG_DIR="$PWD/log/rviz_ik"
export OPENBLAS_NUM_THREADS=1
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
source /opt/ros/humble/setup.bash
source install/local_setup.bash
arm=right
if [[ ${1:-} == left || ${1:-} == right ]]; then
  arm=$1
  shift
  [[ ${1:-} =~ ^(target|pose|tcp)$ ]] || { echo 'Usage: ./rviz_ik.sh left|right target|pose|tcp ...' >&2; exit 2; }
fi
prefix=/openarm_demo
if [[ $arm == left ]]; then prefix+=/left; fi
case ${1:-start} in
  start|isaac) exec ros2 launch openarm_custom_ik isaac.launch.py ;;
  lab-distance) exec ros2 launch openarm_custom_ik isaac.launch.py model:=lab distance:=true ;;
  lab-dls-distance) exec ros2 launch openarm_custom_ik isaac.launch.py model:=lab mode:=dls distance:=true ;;
  lab) exec ros2 launch openarm_custom_ik isaac.launch.py model:=lab ;;
  lab-dls) exec ros2 launch openarm_custom_ik isaac.launch.py model:=lab mode:=dls ;;
  lab-benchmark) exec ros2 launch openarm_custom_ik isaac.launch.py model:=lab mode:=benchmark headless:=true ;;
  dls) exec ros2 launch openarm_custom_ik isaac.launch.py mode:=dls ;;
  dls-benchmark) exec ros2 launch openarm_custom_ik isaac.launch.py mode:=benchmark headless:=true ;;
  isaac-fixed) exec ros2 launch openarm_custom_ik isaac.launch.py fixed_orientation:=true ;;
  isaac-headless) exec ros2 launch openarm_custom_ik isaac.launch.py headless:=true ;;
  hold-ui) exec ros2 run openarm_custom_ik hold_panel.py --ros-args -r __ns:=/openarm_demo ;;
  tcp) exec timeout 10 ros2 topic echo --once "$prefix/isaac_tcp" ;;
  graph)
    for topic in /openarm_demo/joint_states /openarm_demo/{right,left}_joint_trajectory_controller/joint_trajectory /tf /tf_static /clock; do
      echo "$topic"
      ros2 topic info "$topic" --verbose
    done ;;
  mock) exec ros2 launch openarm_custom_ik demo.launch.py ;;
  mock-headless|headless) exec ros2 launch openarm_custom_ik demo.launch.py rviz:=false ;;
  target|pose) exec timeout 10 ros2 run openarm_custom_ik pose_cli.py "$arm" "$@" ;;
  joints) exec timeout 10 ros2 topic echo --once /openarm_demo/joint_states ;;
  controllers) exec ros2 control list_controllers -c /openarm_demo/controller_manager ;;
  check) exec ros2 run openarm_custom_ik verify.py ;;
  test) exec /usr/bin/python3 test_motion.py ;;
  test-isaac) exec /usr/bin/python3 test_motion.py --isaac ;;
  test-hold) export QT_QPA_PLATFORM=offscreen; exec /usr/bin/python3 test_hold.py ;;
  *) echo 'Usage: ./rviz_ik.sh [left|right] [lab|lab-distance|lab-dls-distance|lab-dls|lab-benchmark|dls|dls-benchmark|isaac|start|isaac-fixed|isaac-headless|hold-ui|tcp|pose|graph|target X Y Z [Roll Pitch Yaw]|joints|check|test-isaac|test-hold|mock|mock-headless|headless|controllers|test]' >&2; exit 2 ;;
esac
