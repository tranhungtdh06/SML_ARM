cmake_minimum_required(VERSION 3.8)
project(sml_arm_hardware)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(realtime_tools REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)

add_library(sml_arm_hardware SHARED
  src/serial_transport.cpp
  src/sml_arm_hardware.cpp
)
target_compile_features(sml_arm_hardware PUBLIC cxx_std_17)
if(WIN32)
  target_link_libraries(sml_arm_hardware winmm)
endif()
target_include_directories(sml_arm_hardware PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(sml_arm_hardware
  hardware_interface
  pluginlib
  rclcpp
  rclcpp_lifecycle
  realtime_tools
  std_msgs
  std_srvs
)

pluginlib_export_plugin_description_file(hardware_interface sml_arm_hardware.xml)

install(
  TARGETS sml_arm_hardware
  EXPORT export_sml_arm_hardware
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(
  DIRECTORY include/
  DESTINATION include
)

install(
  PROGRAMS scripts/esp32_emulator.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest QUIET)
  if(ament_cmake_gtest_FOUND)
    ament_add_gtest(test_protocol_and_transport
      test/test_protocol_and_transport.cpp
      src/serial_transport.cpp
    )
    target_include_directories(test_protocol_and_transport PUBLIC
      $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    )
    target_compile_features(test_protocol_and_transport PUBLIC cxx_std_17)
  endif()
endif()

ament_export_targets(export_sml_arm_hardware HAS_LIBRARY_TARGET)
ament_export_dependencies(
  hardware_interface
  pluginlib
  rclcpp
  rclcpp_lifecycle
  realtime_tools
  std_msgs
  std_srvs
)

ament_package()
