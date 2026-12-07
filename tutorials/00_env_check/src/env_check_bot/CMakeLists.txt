cmake_minimum_required(VERSION 3.8)
project(env_check_bot)

find_package(ament_cmake REQUIRED)

install(DIRECTORY urdf config launch worlds
  DESTINATION share/${PROJECT_NAME})

install(PROGRAMS scripts/stage1_check.py
  DESTINATION lib/${PROJECT_NAME})

ament_package()
