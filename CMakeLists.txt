cmake_minimum_required(VERSION 3.8)
project(my_first_ros2_pkg)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)

# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)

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
endif()

add_executable(my_cmd_vel_pub src/my_cmd_vel_pub.cpp)
add_executable(my_publisher src/my_publisher.cpp)
add_executable(my_subscriber src/my_subscriber.cpp)
add_executable(my_square_pub src/my_square_pub.cpp)
add_executable(my_odom_square src/my_odom_square.cpp)
add_executable(my_obstacle_stop src/my_obstacle_stop.cpp)
add_executable(my_obstacle_avoid_v1 src/my_obstacle_avoid_v1.cpp)
add_executable(my_obstacle_avoid_v2 src/my_obstacle_avoid_v2.cpp)

ament_target_dependencies(
  my_cmd_vel_pub
  rclcpp
  geometry_msgs
)

ament_target_dependencies(
  my_publisher
  rclcpp
  std_msgs
)

ament_target_dependencies(
  my_subscriber
  rclcpp
  std_msgs
)

ament_target_dependencies(
  my_square_pub
  rclcpp
  geometry_msgs
)

ament_target_dependencies(
  my_odom_square
  rclcpp
  nav_msgs
  geometry_msgs
)

ament_target_dependencies(my_obstacle_stop
  rclcpp
  sensor_msgs
  geometry_msgs
)

ament_target_dependencies(my_obstacle_avoid_v1
  rclcpp
  sensor_msgs
  geometry_msgs
)

ament_target_dependencies(my_obstacle_avoid_v2
  rclcpp
  sensor_msgs
  geometry_msgs
)


install(TARGETS
  my_publisher
  my_subscriber
  my_cmd_vel_pub
  my_square_pub
  my_odom_square
  my_obstacle_stop
  my_obstacle_avoid_v1
  my_obstacle_avoid_v2
  DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
