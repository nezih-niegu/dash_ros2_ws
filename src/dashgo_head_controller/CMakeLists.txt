cmake_minimum_required(VERSION 3.16)
project(dashgo_head_controller LANGUAGES CXX)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(generate_parameter_library REQUIRED)
set(DEPS controller_interface hardware_interface pluginlib rclcpp rclcpp_lifecycle
  realtime_tools control_msgs dashgo_ctrl_lib dashgo_interfaces)
foreach(d ${DEPS})
  find_package(${d} REQUIRED)
endforeach()

generate_parameter_library(head_tracking_controller_parameters
  src/head_tracking_controller_parameters.yaml)

add_library(${PROJECT_NAME} SHARED src/head_tracking_controller.cpp)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_link_libraries(${PROJECT_NAME} PUBLIC
  head_tracking_controller_parameters
  controller_interface::controller_interface hardware_interface::hardware_interface
  pluginlib::pluginlib rclcpp::rclcpp rclcpp_lifecycle::rclcpp_lifecycle
  realtime_tools::realtime_tools dashgo_ctrl_lib::dashgo_ctrl_lib
  ${control_msgs_TARGETS} ${dashgo_interfaces_TARGETS})
pluginlib_export_plugin_description_file(controller_interface dashgo_head_controller.xml)

install(TARGETS ${PROJECT_NAME} head_tracking_controller_parameters
  EXPORT export_${PROJECT_NAME}
  LIBRARY DESTINATION lib ARCHIVE DESTINATION lib RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gmock REQUIRED)
  ament_add_gmock(test_head_tracking_controller test/test_head_tracking_controller.cpp)
  target_link_libraries(test_head_tracking_controller ${PROJECT_NAME})
endif()

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(${DEPS})
ament_package()
