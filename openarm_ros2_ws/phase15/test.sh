#!/usr/bin/env bash
# Simulation only. Run one corresponding ./rviz_ik.sh lab* launcher separately.
set -eo pipefail
cd "$(dirname "$0")/.."
unset AMENT_PREFIX_PATH COLCON_PREFIX_PATH CMAKE_PREFIX_PATH LD_LIBRARY_PATH PYTHONPATH
export OPENBLAS_NUM_THREADS=1 PATH=/usr/bin:/bin
export ROS_DOMAIN_ID=72 ROS_LOCALHOST_ONLY=1 ROS_LOG_DIR="$PWD/log/rviz_ik"
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp PYTHONDONTWRITEBYTECODE=1 OPENARM_TEST_LAB=1
source /opt/ros/humble/setup.bash
source install/local_setup.bash
export PYTHONPATH="$PWD/phase1:$PWD/phase01:$PWD/phase15:$PWD/phase2:$PWD/install/openarm_custom_ik/lib/openarm_custom_ik:$PYTHONPATH"
export MPLCONFIGDIR="$PWD/log/phase15/mpl"
case "$1" in
  offline)
    /usr/bin/python3 phase15/check.py
    /usr/bin/python3 phase15/geometry_check.py
    ;;
  manual)
    /usr/bin/python3 -u test_motion.py --isaac --lab
    QT_QPA_PLATFORM=offscreen /usr/bin/python3 -u test_hold.py --lab
    ;;
  gui)
    /usr/bin/python3 -u phase1/gui_check.py
    ;;
  benchmark)
    if test -e evidence/phase15/ab; then
      echo 'Archive evidence/phase15/ab before collecting a new run.' >&2
      exit 1
    fi
    /usr/bin/python3 -u phase1/probe.py
    /usr/bin/python3 -u phase1/benchmark.py ab --end 48
    /usr/bin/python3 phase1/analyze.py ab
    /usr/bin/python3 phase15/plot.py
    ;;
  *) echo 'Usage: bash phase15/test.sh offline|manual|gui|benchmark' >&2; exit 2 ;;
esac
