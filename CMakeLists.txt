cmake_minimum_required(VERSION 3.8)
project(sura_hardware_interface)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(realtime_tools REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(TinyXML2 REQUIRED)

# Detect architecture
string(TOLOWER "${CMAKE_SYSTEM_PROCESSOR}" SURA_SYSTEM_PROCESSOR)

set(TARGET_RASPBERRY FALSE)

if(SURA_SYSTEM_PROCESSOR MATCHES "aarch64|armv7l|armv7|arm")
  set(TARGET_RASPBERRY TRUE)
endif()

if(TARGET_RASPBERRY)
  message(STATUS "Raspberry/ARM detected")
endif()

include(ExternalProject)

set(ZIP_URL "https://github.com/bluerobotics/navigator-lib/releases/latest/download/cpp.zip")
set(NAVIGATOR_DIR "${CMAKE_BINARY_DIR}/navigator_zip_contents")

if(TARGET_RASPBERRY)
  if(SURA_SYSTEM_PROCESSOR MATCHES "armv7")
    set(NAVIGATOR_ARCH "armv7-unknown-linux-gnueabihf")
  elseif(SURA_SYSTEM_PROCESSOR MATCHES "aarch64")
    set(NAVIGATOR_ARCH "aarch64-unknown-linux-gnu")
  else()
    message(FATAL_ERROR "Unsupported Raspberry/ARM architecture: ${CMAKE_SYSTEM_PROCESSOR}")
  endif()

  ExternalProject_Add(
    navigator_lib
    URL ${ZIP_URL}
    DOWNLOAD_DIR "${CMAKE_BINARY_DIR}/navigator_download"
    SOURCE_DIR ${NAVIGATOR_DIR}
    CONFIGURE_COMMAND ""
    BUILD_COMMAND ""
    INSTALL_COMMAND ""
    TEST_COMMAND ""
  )

  set(NAVIGATOR_LIB "${NAVIGATOR_DIR}/${NAVIGATOR_ARCH}/libbluerobotics_navigator.so")
else()
  message(WARNING "Building sura_hardware_interface in desktop mode on architecture: ${CMAKE_SYSTEM_PROCESSOR}")
endif()

add_library(${PROJECT_NAME}_multibeam_protocol STATIC
  src/sensors/multibeam_ping_protocol.cpp
  src/sensors/multibeam_tcp_client.cpp
)

target_include_directories(${PROJECT_NAME}_multibeam_protocol PUBLIC
  include
)

target_compile_features(${PROJECT_NAME}_multibeam_protocol PUBLIC cxx_std_17)

set_target_properties(${PROJECT_NAME}_multibeam_protocol PROPERTIES
  POSITION_INDEPENDENT_CODE ON
)

add_library(${PROJECT_NAME} SHARED
  src/navigator_access.cpp
  src/thrusters/thrusters_system.cpp
  src/thrusters/thruster_mapper.cpp
  src/actuators/actuators_system.cpp
  src/actuators/light_blueboat_interface.cpp
  src/actuators/lights_bluerov_interface.cpp
  src/sensors/sensors_system.cpp
  src/sensors/imu_interface.cpp
  src/sensors/magnetometer_interface.cpp
  src/sensors/pressure_interface.cpp
  src/sensors/battery_interface.cpp
  src/sensors/altimeter_blueboat_interface.cpp
  src/sensors/multibeam_interface.cpp
  src/sensors/gps_interface.cpp
  src/sensors/dvl75_interface.cpp
  src/sensors/dvla50_interface.cpp
  src/sensors/Holybro_h-rtk_interface.cpp
  src/sensors/leak_interface.cpp
)

target_include_directories(${PROJECT_NAME} PUBLIC
  include
)

target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)

target_link_libraries(${PROJECT_NAME}
  ${PROJECT_NAME}_multibeam_protocol
)

if(TARGET_RASPBERRY)
  add_dependencies(${PROJECT_NAME} navigator_lib)

  target_include_directories(${PROJECT_NAME} PRIVATE
    ${NAVIGATOR_DIR}
  )

  target_link_libraries(${PROJECT_NAME}
    ${NAVIGATOR_LIB}
  )

  target_compile_definitions(${PROJECT_NAME} PRIVATE TARGET_RASPBERRY)
else()
  target_compile_definitions(${PROJECT_NAME} PRIVATE TARGET_DESKTOP)
endif()

ament_target_dependencies(${PROJECT_NAME}
  hardware_interface
  ament_index_cpp
  pluginlib
  rclcpp
  rclcpp_lifecycle
  realtime_tools
  geometry_msgs
  sensor_msgs
  std_msgs
)

add_executable(thruster_force_publisher
  src/thrusters/thruster_force_publisher_node.cpp
)

target_compile_features(thruster_force_publisher PUBLIC cxx_std_17)

target_link_libraries(thruster_force_publisher
  tinyxml2::tinyxml2
)

ament_target_dependencies(thruster_force_publisher
  rclcpp
  geometry_msgs
  std_msgs
)

pluginlib_export_plugin_description_file(
  hardware_interface
  sura_hardware_plugins.xml
)

pluginlib_export_plugin_description_file(
  sura_hardware_interface
  sura_hardware_plugins.xml
)

install(
  TARGETS ${PROJECT_NAME}
  DESTINATION lib
)

install(
  TARGETS thruster_force_publisher
  DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY include/
  DESTINATION include
)

install(
  DIRECTORY config/
  DESTINATION share/${PROJECT_NAME}/config
)

install(
  FILES sura_hardware_plugins.xml
  DESTINATION share/${PROJECT_NAME}
)

ament_export_dependencies(
  hardware_interface
  ament_index_cpp
  pluginlib
  rclcpp
  rclcpp_lifecycle
  realtime_tools
  geometry_msgs
  sensor_msgs
  std_msgs
)

ament_export_include_directories(include)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  add_executable(multibeam_smoke_test src/sensors/multibeam_smoke_test.cpp)
  target_compile_features(multibeam_smoke_test PUBLIC cxx_std_17)
  target_link_libraries(multibeam_smoke_test ${PROJECT_NAME}_multibeam_protocol)
  install(TARGETS multibeam_smoke_test DESTINATION lib/${PROJECT_NAME})

  ament_add_gtest(test_multibeam_ping_protocol
    test/test_multibeam_ping_protocol.cpp
    src/sensors/multibeam_ping_protocol.cpp)
  target_include_directories(test_multibeam_ping_protocol PRIVATE include)

  ament_add_gtest(test_thruster_mapper
    test/test_thruster_mapper.cpp
    src/thrusters/thruster_mapper.cpp)
  target_include_directories(test_thruster_mapper PRIVATE include)
  target_compile_definitions(test_thruster_mapper PRIVATE
    CONFIG_DIR="${CMAKE_CURRENT_SOURCE_DIR}/config")

  # It includes the source file to reach the functions that are private to it.
  ament_add_gtest(test_dvla50_parser test/test_dvla50_parser.cpp)
  target_link_libraries(test_dvla50_parser ${PROJECT_NAME})
endif()

ament_package()
