cmake_minimum_required(VERSION 3.14)
project(cmd_selector)

find_package(autoware_cmake REQUIRED)
autoware_package()

# Core logic (independent of rclcpp::Node)
ament_auto_add_library(${PROJECT_NAME} SHARED
  src/cmd_selector.cpp
)

# Node layer
ament_auto_add_library(${PROJECT_NAME}_ros SHARED
  src/cmd_selector_node.cpp
)
target_link_libraries(${PROJECT_NAME}_ros ${PROJECT_NAME})
rclcpp_components_register_node(${PROJECT_NAME}_ros
  PLUGIN "cmd_selector::CmdSelectorNode"
  EXECUTABLE cmd_selector_node
)

if(BUILD_TESTING)
  # Unit test of the core logic
  ament_auto_add_gtest(test_cmd_selector test/test_cmd_selector.cpp)
  target_include_directories(test_cmd_selector PRIVATE src)
  target_link_libraries(test_cmd_selector ${PROJECT_NAME})

  # Integration test of the node (starts ROS 2 in an isolated domain)
  find_package(ament_cmake_ros REQUIRED)
  ament_add_ros_isolated_gtest(test_cmd_selector_node test/test_cmd_selector_node.cpp)
  target_include_directories(test_cmd_selector_node PRIVATE src)
  target_link_libraries(test_cmd_selector_node ${PROJECT_NAME}_ros)
endif()

ament_auto_package(INSTALL_TO_SHARE
  config
  launch
)
