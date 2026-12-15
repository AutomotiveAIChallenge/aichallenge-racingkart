cmake_minimum_required(VERSION 3.14)
project(cmd_selector)

find_package(autoware_cmake REQUIRED)
autoware_package()

# Core logic (independent of rclcpp::Node)
ament_auto_add_library(${PROJECT_NAME} SHARED
  src/cmd_selector.cpp
)

if(BUILD_TESTING)
  # Unit test of the core logic
  ament_auto_add_gtest(test_cmd_selector test/test_cmd_selector.cpp)
  target_include_directories(test_cmd_selector PRIVATE src)
  target_link_libraries(test_cmd_selector ${PROJECT_NAME})
endif()

ament_auto_package()
