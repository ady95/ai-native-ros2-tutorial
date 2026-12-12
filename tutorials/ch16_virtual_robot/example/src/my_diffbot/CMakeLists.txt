cmake_minimum_required(VERSION 3.8)
project(my_diffbot)

# Use the PATH python3 (the one ROS is built for), not a stray ~/.local interpreter.
if(NOT DEFINED Python3_EXECUTABLE)
  find_program(_ros_python3 python3)
  if(_ros_python3)
    set(Python3_EXECUTABLE ${_ros_python3})
  endif()
endif()

find_package(ament_cmake REQUIRED)

install(DIRECTORY urdf worlds launch config
  DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_package test/test_package.py
    WORKING_DIRECTORY ${CMAKE_CURRENT_BINARY_DIR}
    TIMEOUT 120)
  # Launches the headless simulation (needs ~1-2 min); see test/test_sim.py
  ament_add_pytest_test(test_sim test/test_sim.py
    WORKING_DIRECTORY ${CMAKE_CURRENT_BINARY_DIR}
    TIMEOUT 400)
endif()

ament_package()
