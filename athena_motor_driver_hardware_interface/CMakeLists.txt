cmake_minimum_required(VERSION 3.8)
project(athena_motor_driver_hardware_interface)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(athena_motor_interface REQUIRED)
find_package(pal_statistics REQUIRED)
find_package(std_srvs REQUIRED)
find_package(hector_ros2_utils REQUIRED)

find_package(PkgConfig)
pkg_check_modules(SERIAL libserial)

add_library(${PROJECT_NAME} SHARED
  src/athena_motor_driver_interface.cpp
)

target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

target_link_libraries(${PROJECT_NAME} PUBLIC
  hardware_interface::hardware_interface
)

pkg_check_modules(SERIAL IMPORTED_TARGET libserial)

target_link_libraries(${PROJECT_NAME} PUBLIC
  hardware_interface::hardware_interface
  pluginlib::pluginlib
  rclcpp::rclcpp
  rclcpp_lifecycle::rclcpp_lifecycle
  ${pal_statistics_LIBRARIES}
  ${athena_motor_interface_TARGETS}
  ${std_srvs_TARGETS}
  hector_ros2_utils::hector_ros2_utils
  PkgConfig::SERIAL
)

pluginlib_export_plugin_description_file(hardware_interface athena_hardware_interface.xml)

install(
  TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(
  DIRECTORY include
  DESTINATION share/${PROJECT_NAME}
)

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(
  hardware_interface
  pal_statistics
  pluginlib
  rclcpp
  rclcpp_lifecycle
)

ament_package()