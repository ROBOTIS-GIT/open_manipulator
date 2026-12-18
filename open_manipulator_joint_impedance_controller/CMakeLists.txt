################################################################################
# Set minimum required version of cmake, project name and compile options
################################################################################
cmake_minimum_required(VERSION 3.16)
project(open_manipulator_joint_impedance_controller LANGUAGES CXX)

################################################################################
# Find ament packages and libraries for ament and system dependencies
################################################################################
find_package(ament_cmake REQUIRED)
find_package(open_manipulator_friction_diagnostic REQUIRED)
find_package(controller_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(control_msgs REQUIRED)

################################################################################
# Build
################################################################################
add_library(joint_impedance_controller SHARED src/joint_impedance_controller.cpp)
target_compile_features(joint_impedance_controller PUBLIC cxx_std_17)
target_include_directories(joint_impedance_controller PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_compile_options(joint_impedance_controller PRIVATE -Wall -Wextra -Wpedantic -Werror=return-type)
ament_target_dependencies(joint_impedance_controller PUBLIC rcl_interfaces control_msgs)
target_link_libraries(joint_impedance_controller PUBLIC
  open_manipulator_friction_diagnostic::friction_compensation_controller)
pluginlib_export_plugin_description_file(controller_interface joint_impedance_plugin.xml)

################################################################################
# Install
################################################################################
install(TARGETS joint_impedance_controller LIBRARY DESTINATION lib)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME}
  FILES_MATCHING PATTERN "*.launch.py" PATTERN "*.yaml" PATTERN "__pycache__" EXCLUDE)
install(PROGRAMS scripts/l100_impedance_leader.py scripts/l100_gripper_bridge.py
  DESTINATION lib/${PROJECT_NAME})

################################################################################
# Tests
################################################################################
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_motion_friction test/test_motion_friction.cpp)
  target_link_libraries(test_motion_friction joint_impedance_controller)
endif()

################################################################################
# Macro for ament package
################################################################################
ament_package()
