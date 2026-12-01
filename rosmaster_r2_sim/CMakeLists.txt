cmake_minimum_required(VERSION 3.8)
project(rosmaster_r2_sim)

find_package(ament_cmake REQUIRED)

install(DIRECTORY urdf worlds launch config
  DESTINATION share/${PROJECT_NAME})

install(PROGRAMS scripts/r2_drive.py scripts/ackermann.py
  scripts/phase1_check.py scripts/phase2_check.py scripts/phase3_check.py scripts/phase4_check.py
  scripts/world_boxes.py scripts/scan_compare.py scripts/office_room_check.py
  DESTINATION lib/${PROJECT_NAME})

ament_package()
