cmake_minimum_required(VERSION 3.8)
project(dock_robot_quest_teleop)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(Eigen3 REQUIRED)

# ------------------------------------------------------------------
# VR 遥操作节点：接收 Quest Unity 端 TCP 二进制包，转成 MoveIt Servo 的
# delta_twist_cmds。只依赖 ROS 消息和 Eigen，不需要链接 MoveIt。
# ------------------------------------------------------------------
add_executable(quest_dual_arm_teleop_node src/quest_dual_arm_teleop_node.cpp)
ament_target_dependencies(
  quest_dual_arm_teleop_node
  rclcpp
  geometry_msgs
  std_msgs
  trajectory_msgs
)
target_link_libraries(quest_dual_arm_teleop_node Eigen3::Eigen)

install(TARGETS
  quest_dual_arm_teleop_node
  DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/move_to_servo_ready.py
  scripts/servo_smoke_test.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  config
  launch
  DESTINATION share/${PROJECT_NAME}
)

install(FILES README.md DESTINATION share/${PROJECT_NAME})

ament_package()
