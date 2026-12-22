#!/usr/bin/env bash
# Run from openarm_ros2_ws with Humble, the existing overlay and OCCT 7.5 dev headers.
set -eu
export OPENBLAS_NUM_THREADS=1
export PYTHONPATH="$PWD/phase1:$PWD/phase01:$PWD/install/openarm_custom_ik/lib/openarm_custom_ik:${PYTHONPATH:-}"
mkdir -p log/phase15/cad
g++ -O2 -std=c++17 -I"${OCCT_HEADERS:-/usr/include/opencascade}" phase15/step_extract.cpp \
  /usr/lib/x86_64-linux-gnu/libTK{XDESTEP,STEP,STEPBase,XSBase,XCAF,CAF,LCAF,CDF,Mesh,STL,TopAlgo,BRep,Math,G3d,G2d,GeomBase,ShHealing}.so.7 \
  /usr/lib/x86_64-linux-gnu/libTKernel.so.7 -o log/phase15/cad/read-step
(cd log/phase15/cad && ./read-step ../../../../stp/OpenArm_2.5_TOP.stp)
/usr/bin/python3 phase15/cad.py
/usr/bin/python3 phase15/build.py
colcon build --packages-select openarm_custom_ik
/usr/bin/python3 phase2/fit.py
colcon build --packages-select openarm_custom_ik
/usr/bin/python3 phase15/check.py
/usr/bin/python3 phase15/geometry_check.py
