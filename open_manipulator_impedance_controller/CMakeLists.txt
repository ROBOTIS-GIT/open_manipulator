cmake_minimum_required(VERSION 3.16)
project(open_manipulator_impedance_controller LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(open_manipulator_friction_compensation REQUIRED)
find_package(controller_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(osqp_vendor REQUIRED)
find_package(osqp REQUIRED CONFIG)

add_compile_options(-Wall -Wextra -Wpedantic)
add_library(impedance_base SHARED src/impedance_controller_base.cpp)
target_compile_features(impedance_base PUBLIC cxx_std_17)
target_include_directories(impedance_base PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(impedance_base PUBLIC
  open_manipulator_friction_compensation::friction_compensation_controller)

set(plugins joint_impedance_controller joint_contact_controller
  cartesian_impedance_controller cartesian_contact_controller)
foreach(plugin IN LISTS plugins)
  add_library(${plugin} SHARED src/${plugin}.cpp)
  ament_target_dependencies(${plugin} PUBLIC rcl_interfaces geometry_msgs)
  target_link_libraries(${plugin} PUBLIC impedance_base Eigen3::Eigen)
endforeach()
target_sources(joint_contact_controller PRIVATE src/contact_law.cpp)
target_sources(cartesian_contact_controller PRIVATE src/cartesian_law.cpp)
target_link_libraries(joint_contact_controller PRIVATE osqp::osqp)
target_link_libraries(cartesian_contact_controller PRIVATE osqp::osqp)
pluginlib_export_plugin_description_file(controller_interface impedance_plugins.xml)

install(TARGETS impedance_base ${plugins} LIBRARY DESTINATION lib)
install(DIRECTORY include/ DESTINATION include)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_initial_motion test/test_initial_motion.cpp)
  target_link_libraries(test_initial_motion impedance_base)
  ament_add_gtest(test_motion_friction test/test_motion_friction.cpp)
  target_link_libraries(test_motion_friction joint_impedance_controller)
  ament_add_gtest(test_contact_law test/test_contact_law.cpp)
  target_link_libraries(test_contact_law joint_contact_controller)
endif()
ament_package()
