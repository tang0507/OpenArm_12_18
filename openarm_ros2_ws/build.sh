#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")"
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH LD_LIBRARY_PATH
export PATH=/usr/bin:/bin
source /opt/ros/humble/setup.bash
cmake -S vendor/CLI11 -B build/cli11 -DCLI11_BUILD_TESTS=OFF -DCLI11_BUILD_EXAMPLES=OFF -DCLI11_BUILD_DOCS=OFF
cmake --install build/cli11 --prefix "$PWD/vendor/local"
export CMAKE_PREFIX_PATH="$PWD/vendor/local:${CMAKE_PREFIX_PATH:-}"
export MAKEFLAGS="-j4"
colcon build --base-paths src --packages-skip openarm_bimanual_moveit_config openarm \
    --parallel-workers 3 --cmake-args -DBUILD_TESTING=OFF -DPython3_EXECUTABLE=/usr/bin/python3
