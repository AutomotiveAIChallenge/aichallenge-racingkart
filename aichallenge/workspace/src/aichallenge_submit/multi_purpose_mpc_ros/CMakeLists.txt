cmake_minimum_required(VERSION 3.14)
project(multi_purpose_mpc_ros)

find_package(autoware_cmake REQUIRED)
autoware_package()
# osqp_vendor provides the osqp package.
find_package(osqp REQUIRED)

include(GNUInstallDirs)

# C++ core logic (independent of rclcpp::Node)
ament_auto_add_library(${PROJECT_NAME} SHARED
  src/geometry.cpp
  src/mpc_controller.cpp
  src/mpc_solver.cpp
  src/occupancy_grid_map.cpp
  src/osqp_solver.cpp
  src/path_constraints.cpp
  src/reference_path.cpp
  src/spatial_bicycle_model.cpp
  src/v2x_vehicle_tracker.cpp
)
target_link_libraries(${PROJECT_NAME} osqp::osqp)

# Node layer: ROS 2 node and file IO (config.yaml, map) kept out of the core
ament_auto_add_library(${PROJECT_NAME}_ros SHARED
  src/config_loader.cpp
  src/execution_stats.cpp
  src/mpc_controller_node.cpp
)
target_link_libraries(${PROJECT_NAME}_ros ${PROJECT_NAME} yaml-cpp)
rclcpp_components_register_node(${PROJECT_NAME}_ros
  PLUGIN "multi_purpose_mpc_ros::MpcControllerNode"
  EXECUTABLE mpc_controller_node
)

if(BUILD_TESTING)
  # Unit tests of the core logic
  foreach(name IN ITEMS
    geometry
    mpc_controller
    mpc_solver
    occupancy_grid_map
    osqp_solver
    path_constraints
    reference_path
    spatial_bicycle_model
    v2x_vehicle_tracker
  )
    ament_auto_add_gtest(test_${name} test/test_${name}.cpp)
    target_include_directories(test_${name} PRIVATE src test)
    target_link_libraries(test_${name} ${PROJECT_NAME})
  endforeach()

  # Unit tests of the node layer (file IO and statistics)
  foreach(name IN ITEMS config_loader execution_stats)
    ament_auto_add_gtest(test_${name} test/test_${name}.cpp)
    target_include_directories(test_${name} PRIVATE src)
    target_link_libraries(test_${name} ${PROJECT_NAME}_ros)
  endforeach()

  # Integration test of the node (starts ROS 2 in an isolated domain)
  find_package(ament_cmake_ros REQUIRED)
  ament_add_ros_isolated_gtest(test_mpc_controller_node test/test_mpc_controller_node.cpp)
  target_include_directories(test_mpc_controller_node PRIVATE src)
  target_link_libraries(test_mpc_controller_node ${PROJECT_NAME}_ros)

  ament_auto_add_gtest(test_golden_equivalence test/test_golden_equivalence.cpp)
  target_compile_definitions(test_golden_equivalence PRIVATE
    MPC_PACKAGE_DIR="${CMAKE_CURRENT_SOURCE_DIR}")
  target_include_directories(test_golden_equivalence PRIVATE src)
  target_link_libraries(test_golden_equivalence ${PROJECT_NAME}_ros)
endif()

# Python implementation
ament_python_install_package(${PROJECT_NAME}
  SCRIPTS_DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/run_mpc_controller.bash
  scripts/mpc_controller
  DESTINATION lib/${PROJECT_NAME}
)

# create python virtual environment
execute_process(
  COMMAND /usr/bin/python3 -m venv ${CMAKE_INSTALL_PREFIX}/.venv
  RESULT_VARIABLE venv_result
)
if(venv_result)
    message(FATAL_ERROR "Failed to create virtual environment")
endif()

# install python dependencies in virtual environment
execute_process(
    COMMAND ${CMAKE_INSTALL_PREFIX}/.venv/bin/pip install -r ./resources/requirements.txt
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    RESULT_VARIABLE install_result
)
if(install_result)
    message(FATAL_ERROR "Failed to install python dependencies in virtual environment")
endif()

ament_auto_package(INSTALL_TO_SHARE
  config
  data
  resources
)
