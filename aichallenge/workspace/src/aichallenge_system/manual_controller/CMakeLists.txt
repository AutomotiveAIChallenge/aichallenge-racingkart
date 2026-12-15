cmake_minimum_required(VERSION 3.14)
project(manual_controller)

find_package(autoware_cmake REQUIRED)
autoware_package()

# Core logic (independent of rclcpp::Node)
ament_auto_add_library(${PROJECT_NAME} SHARED
  src/manual_controller.cpp
  src/pedal_converter.cpp
)

if(BUILD_TESTING)
  # Unit tests of the core logic
  foreach(name IN ITEMS manual_controller pedal_converter)
    ament_auto_add_gtest(test_${name} test/test_${name}.cpp)
    target_include_directories(test_${name} PRIVATE src)
    target_link_libraries(test_${name} ${PROJECT_NAME})
  endforeach()
endif()

ament_auto_package()
