cmake_minimum_required(VERSION 3.22)
project(duatic_topic_buffer LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rosbag2_cpp REQUIRED)
find_package(rosbag2_storage REQUIRED)
find_package(duatic_helper_msgs REQUIRED)

set(warnings -Wall -Wextra -Wpedantic -Wshadow -Wconversion -Wsign-conversion -Wformat=2)

# The buffer and the node are a library of their own so that the tests link them without main().
add_library(topic_buffer STATIC src/topic_buffer.cpp src/topic_buffer_node.cpp)
target_compile_features(topic_buffer PUBLIC cxx_std_20)
target_compile_options(topic_buffer PRIVATE ${warnings})
target_include_directories(topic_buffer PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
target_link_libraries(topic_buffer PUBLIC
  rclcpp::rclcpp rosbag2_cpp::rosbag2_cpp rosbag2_storage::rosbag2_storage ${duatic_helper_msgs_TARGETS})

add_executable(topic_buffer_node src/main.cpp)
target_compile_options(topic_buffer_node PRIVATE ${warnings})
target_link_libraries(topic_buffer_node topic_buffer)

install(TARGETS topic_buffer_node DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(std_msgs REQUIRED)
  ament_add_gtest(test_topic_buffer test/test_topic_buffer.cpp)
  target_link_libraries(test_topic_buffer topic_buffer)
  # Discovery stays within the test process, so a running robot on the same domain does not interfere.
  ament_add_gtest(test_topic_buffer_node test/test_topic_buffer_node.cpp
    ENV ROS_AUTOMATIC_DISCOVERY_RANGE=OFF TIMEOUT 60)
  target_link_libraries(test_topic_buffer_node topic_buffer ${std_msgs_TARGETS})
endif()

ament_package()
