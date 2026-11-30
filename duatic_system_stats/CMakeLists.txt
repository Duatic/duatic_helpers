cmake_minimum_required(VERSION 3.22)
project(duatic_system_stats LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(duatic_helper_msgs REQUIRED)

set(warnings -Wall -Wextra -Wpedantic -Wshadow -Wconversion -Wsign-conversion -Wformat=2)

# The sampler is a library of its own so that the tests link it without the node.
add_library(system_sampler STATIC src/system_sampler.cpp)
target_compile_features(system_sampler PUBLIC cxx_std_20)
target_compile_options(system_sampler PRIVATE ${warnings})
target_include_directories(system_sampler PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
target_link_libraries(system_sampler PUBLIC ${duatic_helper_msgs_TARGETS})

add_executable(system_stats_node src/system_stats_node.cpp)
target_compile_options(system_stats_node PRIVATE ${warnings})
target_link_libraries(system_stats_node system_sampler rclcpp::rclcpp)

install(TARGETS system_stats_node DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_system_sampler test/test_system_sampler.cpp)
  target_link_libraries(test_system_sampler system_sampler)
endif()

ament_package()
