cmake_minimum_required(VERSION 3.16)
project(dashgo_nav LANGUAGES CXX)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
set(DEPS rclcpp rclcpp_action rclcpp_lifecycle geometry_msgs sensor_msgs nav_msgs std_msgs
  visualization_msgs tf2 tf2_ros tf2_geometry_msgs nav2_msgs nav2_core nav2_util nav2_costmap_2d
  pluginlib behaviortree_cpp ament_index_cpp dashgo_ctrl_lib dashgo_interfaces vision_msgs)
foreach(d ${DEPS})
  find_package(${d} REQUIRED)
endforeach()

set(COMMON_LIBS rclcpp::rclcpp tf2_ros::tf2_ros dashgo_ctrl_lib::dashgo_ctrl_lib
  ${geometry_msgs_TARGETS} ${sensor_msgs_TARGETS} ${nav_msgs_TARGETS} ${std_msgs_TARGETS}
  ${visualization_msgs_TARGETS})

add_executable(vff_node src/vff_node.cpp)
target_include_directories(vff_node PRIVATE include)
target_link_libraries(vff_node ${COMMON_LIBS} tf2_geometry_msgs::tf2_geometry_msgs)

add_executable(bumpgo_fsm src/bumpgo_fsm.cpp)
target_include_directories(bumpgo_fsm PRIVATE include)
target_link_libraries(bumpgo_fsm ${COMMON_LIBS})

add_executable(path_follower src/path_follower.cpp)
target_include_directories(path_follower PRIVATE include)
target_link_libraries(path_follower ${COMMON_LIBS} rclcpp_action::rclcpp_action ${nav2_msgs_TARGETS})

add_executable(patrol_bt src/patrol_bt.cpp)
target_include_directories(patrol_bt PRIVATE include)
target_link_libraries(patrol_bt ${COMMON_LIBS} rclcpp_action::rclcpp_action ${nav2_msgs_TARGETS}
  behaviortree_cpp::behaviortree_cpp ament_index_cpp::ament_index_cpp)

add_executable(visual_servo src/visual_servo.cpp)
target_include_directories(visual_servo PRIVATE include)
target_link_libraries(visual_servo ${COMMON_LIBS} rclcpp_action::rclcpp_action
  ${dashgo_interfaces_TARGETS} ${vision_msgs_TARGETS})

add_executable(servo_bt src/servo_bt.cpp)
target_include_directories(servo_bt PRIVATE include)
target_link_libraries(servo_bt ${COMMON_LIBS} rclcpp_action::rclcpp_action ${nav2_msgs_TARGETS}
  ${dashgo_interfaces_TARGETS} behaviortree_cpp::behaviortree_cpp ament_index_cpp::ament_index_cpp)

add_library(dashgo_pure_pursuit_controller SHARED src/pure_pursuit_controller.cpp)
target_include_directories(dashgo_pure_pursuit_controller PRIVATE include)
target_link_libraries(dashgo_pure_pursuit_controller ${COMMON_LIBS}
  rclcpp_lifecycle::rclcpp_lifecycle pluginlib::pluginlib
  nav2_util::nav2_util_core nav2_costmap_2d::nav2_costmap_2d_core)
target_include_directories(dashgo_pure_pursuit_controller PRIVATE ${nav2_core_INCLUDE_DIRS})
pluginlib_export_plugin_description_file(nav2_core dashgo_nav_plugins.xml)

install(TARGETS vff_node bumpgo_fsm path_follower patrol_bt visual_servo servo_bt DESTINATION lib/${PROJECT_NAME})
install(TARGETS dashgo_pure_pursuit_controller
  LIBRARY DESTINATION lib ARCHIVE DESTINATION lib RUNTIME DESTINATION bin)
install(DIRECTORY behavior_trees DESTINATION share/${PROJECT_NAME})

ament_package()
