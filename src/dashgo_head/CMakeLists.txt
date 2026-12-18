cmake_minimum_required(VERSION 3.16)
project(dashgo_head LANGUAGES CXX)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
set(DEPS rclcpp rclcpp_lifecycle lifecycle_msgs sensor_msgs nav_msgs trajectory_msgs vision_msgs
  geometry_msgs tf2 tf2_ros dashgo_ctrl_lib dashgo_interfaces)
foreach(d ${DEPS})
  find_package(${d} REQUIRED)
endforeach()

add_library(head_tracker_lib SHARED src/head_tracker.cpp)
target_include_directories(head_tracker_lib PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_link_libraries(head_tracker_lib PUBLIC
  rclcpp::rclcpp rclcpp_lifecycle::rclcpp_lifecycle tf2_ros::tf2_ros
  dashgo_ctrl_lib::dashgo_ctrl_lib
  ${sensor_msgs_TARGETS} ${nav_msgs_TARGETS} ${trajectory_msgs_TARGETS} ${vision_msgs_TARGETS}
  ${geometry_msgs_TARGETS} ${lifecycle_msgs_TARGETS} ${dashgo_interfaces_TARGETS})

add_executable(head_tracker src/head_tracker_main.cpp)
target_link_libraries(head_tracker head_tracker_lib)

add_executable(target_estimator src/target_estimator.cpp)
target_include_directories(target_estimator PRIVATE include)
target_link_libraries(target_estimator
  rclcpp::rclcpp tf2_ros::tf2_ros dashgo_ctrl_lib::dashgo_ctrl_lib
  ${vision_msgs_TARGETS} ${geometry_msgs_TARGETS} ${dashgo_interfaces_TARGETS})

install(TARGETS head_tracker_lib EXPORT export_${PROJECT_NAME}
  LIBRARY DESTINATION lib ARCHIVE DESTINATION lib RUNTIME DESTINATION bin)
add_executable(object_localizer src/object_localizer.cpp)
target_link_libraries(object_localizer
  rclcpp::rclcpp tf2_ros::tf2_ros dashgo_ctrl_lib::dashgo_ctrl_lib
  ${vision_msgs_TARGETS} ${geometry_msgs_TARGETS} ${dashgo_interfaces_TARGETS})

install(TARGETS head_tracker target_estimator object_localizer DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_bearing test/test_bearing.cpp)
  target_include_directories(test_bearing PRIVATE include)
  target_link_libraries(test_bearing dashgo_ctrl_lib::dashgo_ctrl_lib)
endif()

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(${DEPS})
ament_package()
