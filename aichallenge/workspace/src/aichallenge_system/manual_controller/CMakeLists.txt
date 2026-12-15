cmake_minimum_required(VERSION 3.14)
project(manual_controller)

find_package(autoware_cmake REQUIRED)
autoware_package()
find_package(X11 REQUIRED)

# Core logic (independent of rclcpp::Node)
ament_auto_add_library(${PROJECT_NAME} SHARED
  src/keyboard_joy.cpp
  src/manual_controller.cpp
  src/pedal_converter.cpp
)

# Node layer
ament_auto_add_library(${PROJECT_NAME}_ros SHARED
  src/manual_controller_node.cpp
)
target_link_libraries(${PROJECT_NAME}_ros ${PROJECT_NAME})
rclcpp_components_register_node(${PROJECT_NAME}_ros
  PLUGIN "manual_controller::ManualControllerNode"
  EXECUTABLE manual_controller_node
)

# Keyboard input for the simulation: publish the joystick message from the keyboard
ament_auto_add_executable(keyboard_to_joy_node src/keyboard_to_joy_node.cpp)
target_link_libraries(keyboard_to_joy_node ${PROJECT_NAME})
ament_auto_add_executable(keyboard_x11_to_joy_node src/keyboard_x11_to_joy_node.cpp)
target_include_directories(keyboard_x11_to_joy_node PRIVATE ${X11_INCLUDE_DIR})
target_link_libraries(keyboard_x11_to_joy_node ${PROJECT_NAME} ${X11_LIBRARIES})

if(BUILD_TESTING)
  # Unit tests of the core logic
  foreach(name IN ITEMS keyboard_joy manual_controller pedal_converter)
    ament_auto_add_gtest(test_${name} test/test_${name}.cpp)
    target_include_directories(test_${name} PRIVATE src)
    target_link_libraries(test_${name} ${PROJECT_NAME})
  endforeach()

  # Integration test of the node (starts ROS 2 in an isolated domain) with the shipped
  # parameter file
  find_package(ament_cmake_ros REQUIRED)
  ament_add_ros_isolated_gtest(test_manual_controller_node test/test_manual_controller_node.cpp)
  target_include_directories(test_manual_controller_node PRIVATE src)
  target_link_libraries(test_manual_controller_node ${PROJECT_NAME}_ros)
  target_compile_definitions(test_manual_controller_node PRIVATE
    CONFIG_DIR="${CMAKE_CURRENT_SOURCE_DIR}/config"
  )
endif()

ament_auto_package(INSTALL_TO_SHARE
  config
  launch
)
