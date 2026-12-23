cmake_minimum_required(VERSION 3.20)

project(zstd_point_cloud_transport)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_ros_core REQUIRED)
find_package(pluginlib REQUIRED)
find_package(point_cloud_interfaces REQUIRED)
find_package(point_cloud_transport REQUIRED)
find_package(rclcpp REQUIRED)
find_package(zstd_cmake_module REQUIRED)
find_package(zstd REQUIRED)

set(dependencies
  pluginlib
  point_cloud_interfaces
  point_cloud_transport
  rclcpp
  zstd_cmake_module
  zstd
)

add_library(${PROJECT_NAME}
  SHARED
  src/zstd_publisher.cpp
  src/zstd_subscriber.cpp
  src/manifest.cpp
)

target_link_libraries(${PROJECT_NAME} PRIVATE
  ament_cmake_ros_core::ament_ros_cxx_standard
  pluginlib::pluginlib
  point_cloud_interfaces::point_cloud2_layout
  ${point_cloud_interfaces_TARGETS}
  point_cloud_transport::point_cloud_transport
  rclcpp::rclcpp
  zstd::zstd
)

target_include_directories(${PROJECT_NAME} PRIVATE
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:include/${PROJECT_NAME}>")

install(TARGETS ${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY include/${PROJECT_NAME}/
  DESTINATION include/${PROJECT_NAME}
)

pluginlib_export_plugin_description_file(point_cloud_transport zstd_plugins.xml)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)
  find_package(sensor_msgs REQUIRED)
  ament_add_gtest(test_zstd_roundtrip
    test/test_zstd_roundtrip.cpp
    src/zstd_publisher.cpp
    src/zstd_subscriber.cpp
  )
  target_include_directories(test_zstd_roundtrip PRIVATE include)
  target_link_libraries(test_zstd_roundtrip
    ament_cmake_ros_core::ament_ros_cxx_standard
    pluginlib::pluginlib
    point_cloud_interfaces::point_cloud2_layout
    ${point_cloud_interfaces_TARGETS}
    point_cloud_transport::point_cloud_transport
    rclcpp::rclcpp
    ${sensor_msgs_TARGETS}
    zstd::zstd
  )

  # Integration test: drives the full point_cloud_transport pub/sub path. The
  # zstd plugin is loaded at runtime via pluginlib, so it is NOT linked here.
  find_package(ament_cmake_ros REQUIRED)
  ament_add_ros_isolated_gtest(test_zstd_transport test/test_zstd_transport.cpp)
  target_link_libraries(test_zstd_transport
    point_cloud_transport::point_cloud_transport
    rclcpp::rclcpp
    ${sensor_msgs_TARGETS}
  )
endif()

ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME})
ament_export_dependencies(${dependencies})
ament_package()
