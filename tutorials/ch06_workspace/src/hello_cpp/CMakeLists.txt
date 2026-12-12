cmake_minimum_required(VERSION 3.8)
project(hello_cpp)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)

# 1) ROS 2에 의존하지 않는 라이브러리
add_library(unicycle src/unicycle.cpp)
target_include_directories(unicycle PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_features(unicycle PUBLIC cxx_std_17)

# 2) 라이브러리를 쓰는 노드 실행 파일
add_executable(unicycle_node src/unicycle_node.cpp)
target_link_libraries(unicycle_node unicycle rclcpp::rclcpp ${std_msgs_TARGETS})

install(TARGETS unicycle EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(TARGETS unicycle_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()

  # 3) gtest 단위 테스트
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_unicycle test/test_unicycle.cpp)
  target_link_libraries(test_unicycle unicycle)
endif()

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_package()
