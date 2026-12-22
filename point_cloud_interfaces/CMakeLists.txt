cmake_minimum_required(VERSION 3.20)
project(point_cloud_interfaces)

find_package(ament_cmake REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(rcpputils REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)

set(msg_files
  "msg/CompressedPointCloud2.msg"
)

rosidl_generate_interfaces(${PROJECT_NAME}
  ${msg_files}
  DEPENDENCIES sensor_msgs std_msgs builtin_interfaces
)

rosidl_get_typesupport_target(${PROJECT_NAME}_msgs ${PROJECT_NAME} "rosidl_typesupport_cpp")

add_library(point_cloud2_layout SHARED src/point_cloud2_layout.cpp)

target_compile_definitions(point_cloud2_layout PRIVATE
  POINT_CLOUD_INTERFACES_BUILDING_DLL
)
target_compile_features(point_cloud2_layout PUBLIC c_std_17 cxx_std_20)
target_include_directories(point_cloud2_layout PUBLIC
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:include/${PROJECT_NAME}>"
)

target_link_libraries(point_cloud2_layout
  PUBLIC
    sensor_msgs::sensor_msgs
    ${${PROJECT_NAME}_msgs}
  PRIVATE
    rcpputils::rcpputils
)

install(
  DIRECTORY include/
  DESTINATION include/${PROJECT_NAME}/
)

install(TARGETS point_cloud2_layout
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
  INCLUDES DESTINATION include
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  ament_add_gtest(test_point_cloud2_layout test/test_point_cloud2_layout.cpp)
  target_link_libraries(test_point_cloud2_layout
    point_cloud2_layout rcpputils::rcpputils
  )
endif()

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(rosidl_default_runtime sensor_msgs)
ament_package()
