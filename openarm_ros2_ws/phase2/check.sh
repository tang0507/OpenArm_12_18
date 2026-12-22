#!/usr/bin/env bash
# Recompute analytic tests + independent FCL and Bullet comparisons. No ROS graph.
set -eo pipefail
cd "$(dirname "$0")/.."
unset AMENT_PREFIX_PATH COLCON_PREFIX_PATH CMAKE_PREFIX_PATH LD_LIBRARY_PATH PYTHONPATH
export PATH=/usr/bin:/bin OPENBLAS_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
source /opt/ros/humble/setup.bash
source install/local_setup.bash
export PYTHONPATH="$PWD/install/openarm_custom_ik/lib/openarm_custom_ik:$PYTHONPATH"
export MPLCONFIGDIR="$PWD/log/phase2/mpl"
mkdir -p log/phase2 evidence/phase2
g++ -std=c++17 -I/usr/include/eigen3 -O2 -fPIC -shared phase2/reference.cpp -lfcl -o log/phase2/reference.so
g++ -std=c++17 -O3 -shared -fPIC -I/usr/include/bullet phase2/hull_reference.cpp -lBulletCollision -lLinearMath -o log/phase2/hull.so
/usr/bin/python3 phase2/verify.py
/usr/bin/python3 phase2/path_check.py
if test -f evidence/phase2/live.jsonl.gz; then
    /usr/bin/python3 phase2/analyze.py
    /usr/bin/python3 phase2/plots.py
fi
