cmake_minimum_required(VERSION 3.16)
project(openarm_custom_ik)
find_package(ament_cmake REQUIRED)
set(ref "${CMAKE_CURRENT_SOURCE_DIR}/../../../OpenArm_Handoff/sim_reference")
install(FILES "${ref}/check_kinematics.py" "${ref}/sim_chain_only.urdf"
              "${ref}/A725_Forceps_IK.csv" model.py DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS ik_node.py verify.py DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})
ament_package()
