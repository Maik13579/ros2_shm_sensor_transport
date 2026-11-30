cmake_minimum_required(VERSION 3.8)
project(point_cloud_transport_shm)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(pluginlib REQUIRED)
find_package(point_cloud_transport REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(shm_sensor_transport REQUIRED)
find_package(shm_sensor_transport_interfaces REQUIRED)

add_library(${PROJECT_NAME} SHARED
  src/shm_plugins.cpp
)
target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)
target_link_libraries(${PROJECT_NAME} PUBLIC
  pluginlib::pluginlib
  point_cloud_transport::point_cloud_transport
  rclcpp::rclcpp
  ${sensor_msgs_TARGETS}
  shm_sensor_transport::shm_sensor_transport
  ${shm_sensor_transport_interfaces_TARGETS}
)

if(point_cloud_transport_VERSION VERSION_GREATER_EQUAL "5.0.0")
  target_compile_definitions(${PROJECT_NAME} PRIVATE SHM_POINT_CLOUD_NODE_INTERFACES)
endif()

pluginlib_export_plugin_description_file(point_cloud_transport plugin_description.xml)

install(TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(FILES plugin_description.xml
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  ament_add_gtest(test_point_cloud_transport_shm test/test_point_cloud_transport_shm.cpp)
  if(TARGET test_point_cloud_transport_shm)
    target_link_libraries(test_point_cloud_transport_shm ${PROJECT_NAME})
    target_link_libraries(test_point_cloud_transport_shm
      pluginlib::pluginlib
      point_cloud_transport::point_cloud_transport
      rclcpp::rclcpp
      ${sensor_msgs_TARGETS}
      shm_sensor_transport::shm_sensor_transport
      ${shm_sensor_transport_interfaces_TARGETS}
    )
    set_tests_properties(test_point_cloud_transport_shm PROPERTIES
      ENVIRONMENT "RMW_IMPLEMENTATION=rmw_fastrtps_cpp;ROS_LOG_DIR=${CMAKE_CURRENT_BINARY_DIR}/ros_logs"
    )
  endif()
endif()

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(
  pluginlib
  point_cloud_transport
  rclcpp
  sensor_msgs
  shm_sensor_transport
  shm_sensor_transport_interfaces
)
ament_package()
