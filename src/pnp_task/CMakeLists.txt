cmake_minimum_required(VERSION 3.16)
project(pnp_task)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

option(PNP_INTEGRATION_TESTS "Add the launch_testing test that starts Gazebo + MoveIt" OFF)

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(behaviortree_cpp REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(control_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(shape_msgs REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(moveit_core REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(pnp_interfaces REQUIRED)
find_package(yaml-cpp REQUIRED)

# ROS-free core: grasp candidates, bin logic, behaviour-tree nodes (unit-tested).
add_library(pnp_task_core
  src/grasp_planner.cpp
  src/bin_assignment.cpp
  src/bt_nodes.cpp)
target_include_directories(pnp_task_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(pnp_task_core PUBLIC Eigen3::Eigen behaviortree_cpp::behaviortree_cpp)

add_executable(task_node src/task_node.cpp src/moveit_task_interface.cpp)
target_link_libraries(task_node pnp_task_core yaml-cpp)
ament_target_dependencies(task_node
  rclcpp rclcpp_action ament_index_cpp control_msgs sensor_msgs shape_msgs moveit_msgs
  moveit_core moveit_ros_planning_interface tf2_ros tf2_eigen pnp_interfaces)

install(TARGETS pnp_task_core task_node
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY behavior_trees config launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_grasp_planner test/test_grasp_planner.cpp)
  target_link_libraries(test_grasp_planner pnp_task_core)
  ament_add_gtest(test_bin_assignment test/test_bin_assignment.cpp)
  target_link_libraries(test_bin_assignment pnp_task_core)
  ament_add_gtest(test_bt_transitions test/test_bt_transitions.cpp
    ENV BT_XML=${CMAKE_CURRENT_SOURCE_DIR}/behavior_trees/sort_objects.xml)
  target_link_libraries(test_bt_transitions pnp_task_core)

  if(PNP_INTEGRATION_TESTS)
    find_package(launch_testing_ament_cmake REQUIRED)
    add_launch_test(test/test_pick_place_launch.py
      TARGET test_pick_place_integration
      TIMEOUT 600
      LABELS integration)
  endif()
endif()

ament_package()
