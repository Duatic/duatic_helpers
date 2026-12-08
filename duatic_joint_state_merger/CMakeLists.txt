cmake_minimum_required(VERSION 3.16)
project(duatic_joint_state_merger)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(sensor_msgs REQUIRED)

add_library(joint_state_merger_component SHARED src/joint_state_merge.cpp src/joint_state_merger.cpp)
target_include_directories(joint_state_merger_component PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(joint_state_merger_component PUBLIC
  rclcpp::rclcpp
  rclcpp_components::component
  ${sensor_msgs_TARGETS})

rclcpp_components_register_node(joint_state_merger_component
  PLUGIN "duatic_joint_state_merger::JointStateMerger"
  EXECUTABLE joint_state_merger)

install(TARGETS joint_state_merger_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_joint_state_merge test/test_joint_state_merge.cpp)
  target_link_libraries(test_joint_state_merge joint_state_merger_component)
  ament_add_gtest(test_joint_state_merger test/test_joint_state_merger.cpp)
  target_link_libraries(test_joint_state_merger joint_state_merger_component)
endif()

ament_package()
