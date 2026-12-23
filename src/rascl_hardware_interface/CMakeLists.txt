cmake_minimum_required(VERSION 3.8)
project(rascl_hardware_interface)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)

# SOEM Library
find_package(soem REQUIRED)

add_library(rascl_hardware_interface SHARED
  src/rascl_hardware_interface.cpp
)

target_include_directories(rascl_hardware_interface
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(rascl_hardware_interface
  hardware_interface
  pluginlib
  rclcpp
  rclcpp_lifecycle
)

target_link_libraries(rascl_hardware_interface soem)

add_executable(rascl_calibrate_limits src/rascl_calibrate_limits.cpp)
target_include_directories(rascl_calibrate_limits PRIVATE include)
target_link_libraries(rascl_calibrate_limits soem)

add_executable(rascl_csp_probe src/rascl_csp_probe.cpp)
target_link_libraries(rascl_csp_probe soem)

install(
  TARGETS rascl_hardware_interface rascl_calibrate_limits rascl_csp_probe
  DESTINATION lib/${PROJECT_NAME}
)

pluginlib_export_plugin_description_file(hardware_interface rascl_hardware_interface.xml)

install(
  DIRECTORY include/
  DESTINATION include
)

ament_export_include_directories(include)
ament_export_libraries(rascl_hardware_interface)
ament_export_dependencies(
  hardware_interface
  pluginlib
  rclcpp
  rclcpp_lifecycle
)

ament_package()
