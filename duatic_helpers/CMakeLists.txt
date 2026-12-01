cmake_minimum_required(VERSION 3.22)

project(duatic_helpers)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(duatic_helpers)

# C++ library
set(PUBLIC_DEPENDENCY_TARGETS
  controller_manager_msgs::controller_manager_msgs
  rclcpp::rclcpp
)
list(TRANSFORM PUBLIC_DEPENDENCY_TARGETS REPLACE "::.*$" "" OUTPUT_VARIABLE PUBLIC_DEPENDENCIES)
foreach(dep IN LISTS PUBLIC_DEPENDENCIES)
  find_package(${dep} REQUIRED)
endforeach()

add_library(${PROJECT_NAME} SHARED
  src/async_controller_helper.cpp
)
target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_20)
set(WARNING_OPTIONS
  -Wall
  -Wextra
  -Wpedantic
  -Wshadow
  -Wnon-virtual-dtor
  -Wconversion
  -Wundef
  -Wformat=2
  -Wsign-conversion
  -Wnull-dereference
  -Werror=return-type
)
target_compile_options(${PROJECT_NAME} PRIVATE ${WARNING_OPTIONS})
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)
target_link_libraries(${PROJECT_NAME} PUBLIC
  ${PUBLIC_DEPENDENCY_TARGETS}
)

install(
  TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin
)
install(
  DIRECTORY include/
  DESTINATION include/${PROJECT_NAME}
)
ament_export_targets(export_${PROJECT_NAME})
ament_export_dependencies(${PUBLIC_DEPENDENCIES})



include(cmake/duatic_package.cmake)

install(
  DIRECTORY cmake
  DESTINATION share/${PROJECT_NAME}
)

install(
  DIRECTORY test
  DESTINATION share/${PROJECT_NAME}
  # C++ tests are not used by dependents
  PATTERN "stubs" EXCLUDE
  PATTERN "*.cpp" EXCLUDE
)

if(BUILD_TESTING)
  find_package(ament_cmake_test REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)

  duatic_add_pytest_test(test_rewritten_yaml test/test_rewritten_yaml.py
  )
  duatic_add_pytest_test(test_launch_config_as_bool test/test_launch_config_as_bool.py
  )
  duatic_add_pytest_test(test_launch_helper test/test_launch_helper.py
  )
  duatic_add_pytest_test(test_wait_for_controller_states test/test_wait_for_controller_states.py
  )

  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_ros REQUIRED)
  # isolated ROS domain, so the test never reaches a running controller manager
  ament_add_ros_isolated_gtest(test_async_controller_helper
    test/test_async_controller_helper.cpp
    test/stubs/controller_manager_stub.cpp
  )
  find_package(rclcpp_lifecycle REQUIRED)
  target_compile_options(test_async_controller_helper PRIVATE ${WARNING_OPTIONS})
  target_include_directories(test_async_controller_helper PRIVATE test)
  target_link_libraries(test_async_controller_helper
    ${PROJECT_NAME}
    rclcpp_lifecycle::rclcpp_lifecycle
  )
endif()

ament_package(
  CONFIG_EXTRAS "duatic_helpers-extras.cmake"
)
