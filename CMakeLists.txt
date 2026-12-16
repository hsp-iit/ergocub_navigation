cmake_minimum_required(VERSION 3.8)
project(ergocub_navigation)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(action_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(nav_2d_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(laser_geometry REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(YARP COMPONENTS os sig REQUIRED)
find_package(PCL 1.2 REQUIRED)
find_package(pcl_ros REQUIRED)

find_package(nav2_common REQUIRED)
find_package(nav2_core REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(nav2_util REQUIRED)
find_package(pluginlib REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2_kdl REQUIRED)
find_package(tf2_eigen)

find_package(tf2_sensor_msgs REQUIRED)

find_package(rclcpp_action REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

find_package(nav2_msgs REQUIRED)

include_directories(${PCL_INCLUDE_DIRS})
link_directories(${PCL_LIBRARY_DIRS})
add_definitions(${PCL_DEFINITIONS})

# Shared helpers imported by the launch files (ergocub_navigation.launch_utils)
ament_python_install_package(${PROJECT_NAME})

include_directories(include)

# YARP is linked through its imported targets: passing "YARP" to ament_target_dependencies
# reads YARP_INCLUDE_DIRS, which YARP 4 deprecates. YARP_init initializes the network.
set(YARP_TARGETS YARP::YARP_init YARP::YARP_os YARP::YARP_sig)

add_executable(planner_trigger_server src/navigation/walking_planning/planner_trigger_server.cpp)
ament_target_dependencies(planner_trigger_server
  "rclcpp"
  "std_srvs"
  "rclcpp_action"
)
target_link_libraries(planner_trigger_server ${YARP_TARGETS})

add_executable(scan_filter src/perception/laser_scan_filter/scan_filter.cpp)
ament_target_dependencies(scan_filter
  "std_msgs"
  "tf2_ros"
  "tf2_msgs"
  "rclcpp"
  "rclcpp_lifecycle"
  "laser_geometry"
  "pcl_conversions"
  "geometry_msgs"
  "sensor_msgs"
  "tf2_sensor_msgs"
  "tf2_geometry_msgs"
)
target_link_libraries(scan_filter ${PCL_LIBRARIES})

add_executable(footsteps_viewer src/visualization/footsteps_viewer/main.cpp
                                src/visualization/footsteps_viewer/footsteps_viewer_yarp.cpp
                                src/visualization/footsteps_viewer/footsteps_viewer_ros.cpp)
ament_target_dependencies(footsteps_viewer
  "rclcpp"
  "nav_msgs"
  "tf2_ros"
  "tf2_msgs"
  "tf2"
  "nav2_util"
  "nav_2d_msgs"
  "visualization_msgs"
)
target_link_libraries(footsteps_viewer ${YARP_TARGETS})

#add_executable(base_projector src/visualization/base_projector/base_projector.cpp)
#ament_target_dependencies(base_projector
#  "std_msgs"
#  "tf2_ros"
#  "tf2_msgs"
#  "YARP"
#  "rclcpp"
#  "tf2_geometry_msgs"
#)

add_executable(odom_node src/odom/odom_node.cpp)
ament_target_dependencies(odom_node
  "rclcpp"
  "rclcpp_lifecycle"
  "tf2_ros"
  "tf2_msgs"
  "tf2"
  "tf2_kdl"
  "nav_msgs"
  "tf2_geometry_msgs"
)
target_link_libraries(odom_node ${YARP_TARGETS})

add_executable(pointcloud_filter src/perception/pointcloud_filter/pointcloud_filter.cpp)
ament_target_dependencies(pointcloud_filter
  "std_msgs"
  "tf2_ros"
  "tf2_msgs"
  "rclcpp"
  "pcl_conversions"
  "geometry_msgs"
  "sensor_msgs"
  "rclcpp_lifecycle"
  "tf2_ros"
  "pcl_ros"
)
target_link_libraries(pointcloud_filter ${PCL_LIBRARIES})

add_executable(path_converter src/navigation/walking_planning/path_converter.cpp)
ament_target_dependencies(path_converter
  "rclcpp"
  "nav_msgs"
  "tf2_ros"
  "tf2_msgs"
  "tf2"
  "nav2_util"
  "rclcpp_lifecycle"
)
target_link_libraries(path_converter ${YARP_TARGETS})

add_executable(head_orientation_controller
    src/navigation/head_orientation_controller/head_orientation_controller.cpp)
ament_target_dependencies(head_orientation_controller
  "rclcpp"
  "rclcpp_lifecycle"
  "action_msgs"
  "nav_msgs"
  "tf2_ros"
  "tf2_msgs"
  "tf2"
  "tf2_geometry_msgs"
  "geometry_msgs"
)
target_link_libraries(head_orientation_controller ${YARP_TARGETS})

add_executable(human_pose_goal_generator src/navigation/human_pose_goal_generator/main.cpp
                                        src/navigation/human_pose_goal_generator/goal_generator.cpp
                                        src/navigation/human_pose_goal_generator/yarp_communication_wrapper.cpp)
ament_target_dependencies(human_pose_goal_generator
  "rclcpp"
  "rclcpp_lifecycle"
  "nav_msgs"
  "tf2_ros"
  "tf2_msgs"
  "tf2"
  "nav2_util"
  "nav_2d_msgs"
  "visualization_msgs"
  "nav2_costmap_2d"
  "rclcpp_action"
)
target_link_libraries(human_pose_goal_generator ${YARP_TARGETS})

add_executable(plane_detector src/perception/plane_detector/plane_detector.cpp)
ament_target_dependencies(plane_detector
  "rclcpp"
  "rclcpp_lifecycle"
  "tf2_ros"
  "tf2_msgs"
  "tf2"
  "tf2_sensor_msgs"
  "sensor_msgs"
  "geometry_msgs"
  "pcl_ros"
  "tf2_eigen"
)
target_link_libraries(plane_detector ${PCL_LIBRARIES})

set(dependencies
  rclcpp
  rclcpp_action
  rclcpp_lifecycle
  geometry_msgs
  nav2_costmap_2d
  pluginlib
  nav2_msgs
  nav_msgs
  nav2_util
  nav2_core
  tf2
  YARP
)

install(DIRECTORY include/
  DESTINATION include/
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()

  # Resolves every launch file's include graph and checks that the params, maps
  # and behaviour trees they name are actually installed. Runs against the
  # install space, so it needs no robot and no simulator.
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_launch_files test/test_launch_files.py)
endif()

install(TARGETS
  odom_node
  planner_trigger_server
  scan_filter
  footsteps_viewer
  pointcloud_filter
  path_converter
  human_pose_goal_generator
  plane_detector
  head_orientation_controller
  DESTINATION lib/${PROJECT_NAME})

# Runtime data. Note the config/ prefix is stripped, so these land as
# share/ergocub_navigation/{maps,param,rviz,behavior_trees,yarp} and are addressed
# from the launch files via launch_utils.pkg_share().
install(DIRECTORY
  launch
  config/maps
  config/param
  config/rviz
  config/behavior_trees
  config/yarp
  sim
  DESTINATION share/${PROJECT_NAME}/
)

ament_export_include_directories(include)
ament_export_dependencies(${dependencies})

ament_package()