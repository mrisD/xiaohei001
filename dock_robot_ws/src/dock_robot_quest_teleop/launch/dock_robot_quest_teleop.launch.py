#!/usr/bin/env python3
"""
Quest VR 遥操作启动（ROS 2 Humble）

链路：
  Quest Unity -> TCP 5005 -> quest_dual_arm_teleop_node
              -> /left_servo/delta_twist_cmds, /right_servo/delta_twist_cmds
              -> moveit_servo x2
              -> left_arm_controller / right_arm_controller
              -> ros2_control + CAN

与 zhishu（Jazzy, 7 轴, EtherCAT）相比的差异：
  - Humble 的 Servo 是独立 servo_node，且需要调用 /<ns>/start_servo 才会接受指令；
  - 本机 5 轴臂，旋转遥操默认关闭；
  - 本机无夹爪控制器，扳机键默认只做诊断；
  - 没有 dual_arm_controller，左右臂各自独立控制器。

用法：
  ros2 launch dock_robot_quest_teleop dock_robot_quest_teleop.launch.py
  ros2 launch dock_robot_quest_teleop dock_robot_quest_teleop.launch.py launch_rviz:=false
  ros2 launch dock_robot_quest_teleop dock_robot_quest_teleop.launch.py enable_rotation:=true
"""

import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    RegisterEventHandler,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def load_yaml(package_name: str, relative_path: str):
    path = os.path.join(get_package_share_directory(package_name), relative_path)
    with open(path, "r", encoding="utf-8") as stream:
        return yaml.safe_load(stream)


def generate_launch_description():
    package_name = "dock_robot_quest_teleop"
    moveit_package = "dock_robot_moveit_config"
    bringup_package = "dock_robot_bringup"

    package_share = get_package_share_directory(package_name)
    moveit_share = get_package_share_directory(moveit_package)
    bringup_share = get_package_share_directory(bringup_package)

    launch_rviz = LaunchConfiguration("launch_rviz")
    tcp_port = LaunchConfiguration("tcp_port")
    enable_rotation = LaunchConfiguration("enable_rotation")
    enable_gripper = LaunchConfiguration("enable_gripper")

    # ---------------------------------------------------------------
    # MoveIt 配置（robot_description 里已包含真机 ros2_control 插件）
    # ---------------------------------------------------------------
    moveit_config = (
        MoveItConfigsBuilder("my_robot", package_name=moveit_package)
        .robot_description(file_path="config/my_robot.urdf.xacro")
        .robot_description_semantic(file_path="config/my_robot.srdf")
        .robot_description_kinematics(file_path="config/kinematics.yaml")
        .trajectory_execution(file_path="config/moveit_controllers.yaml")
        .joint_limits(file_path="config/joint_limits.yaml")
        .planning_pipelines(pipelines=["ompl"])
        .to_moveit_configs()
    )
    moveit_all_params = moveit_config.to_dict()

    # 遥操作只关心两条臂，覆盖掉默认控制器表
    # （默认表里的 mobile/body 控制器在本 launch 不会 spawn）
    moveit_teleop_controllers = load_yaml(
        package_name, "config/moveit_controllers_teleop.yaml"
    )

    controllers_yaml = os.path.join(bringup_share, "config", "dock_robot_controllers.yaml")
    rviz_config = os.path.join(moveit_share, "config", "moveit.rviz")
    teleop_config = os.path.join(package_share, "config", "quest_teleop.yaml")

    left_servo_params = {"moveit_servo": load_yaml(package_name, "config/left_servo.yaml")}
    right_servo_params = {"moveit_servo": load_yaml(package_name, "config/right_servo.yaml")}

    # ---------------------------------------------------------------
    # 1. robot_state_publisher + ros2_control
    # ---------------------------------------------------------------
    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[moveit_config.robot_description, {"use_sim_time": False}],
    )

    ros2_control_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        output="screen",
        parameters=[
            moveit_config.robot_description,
            controllers_yaml,
            {"use_sim_time": False},
        ],
        additional_env={"LC_NUMERIC": "C"},
    )

    # ---------------------------------------------------------------
    # 2. 控制器（只 spawn 两条臂 + joint_state_broadcaster）
    # ---------------------------------------------------------------
    joint_state_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "joint_state_broadcaster",
            "-c", "/controller_manager",   # 控制器参数已由 ros2_control_node 载入，这里不再传 --param-file
        ],
        output="screen",
    )

    left_arm_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "left_arm_controller",
            "-c", "/controller_manager",   # 控制器参数已由 ros2_control_node 载入，这里不再传 --param-file
        ],
        output="screen",
    )

    right_arm_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "right_arm_controller",
            "-c", "/controller_manager",   # 控制器参数已由 ros2_control_node 载入，这里不再传 --param-file
        ],
        output="screen",
    )

    # ---------------------------------------------------------------
    # 3. move_group（用于规划到 servo-ready 姿态、RViz 交互）
    #    moveit_manage_controllers 关掉：控制器由 spawner 管理，
    #    遥操作期间由 Servo 直接下发，不让 MoveIt 插手。
    # ---------------------------------------------------------------
    move_group = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        output="screen",
        parameters=[
            moveit_all_params,
            moveit_teleop_controllers,
            {"use_sim_time": False},
            {"allow_trajectory_execution": True},
            {"moveit_manage_controllers": False},
        ],
    )

    # ---------------------------------------------------------------
    # 4. 两个 MoveIt Servo（Humble 为独立 servo_node）
    # ---------------------------------------------------------------
    left_servo = Node(
        package="moveit_servo",
        executable="servo_node",
        name="left_servo",
        output="screen",
        parameters=[
            left_servo_params,
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.robot_description_kinematics,
            moveit_config.joint_limits,
        ],
    )

    right_servo = Node(
        package="moveit_servo",
        executable="servo_node",
        name="right_servo",
        output="screen",
        parameters=[
            right_servo_params,
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.robot_description_kinematics,
            moveit_config.joint_limits,
        ],
    )

    # ---------------------------------------------------------------
    # 5. Quest 遥操作节点
    # ---------------------------------------------------------------
    teleop_node = Node(
        package=package_name,
        executable="quest_dual_arm_teleop_node",
        name="quest_dual_arm_teleop",
        output="screen",
        parameters=[
            teleop_config,
            {
                "tcp_port": tcp_port,
                "enable_rotation": enable_rotation,
                "enable_gripper": enable_gripper,
            },
        ],
    )

    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        arguments=["-d", rviz_config],
        parameters=[moveit_all_params, {"use_sim_time": False}],
        condition=IfCondition(launch_rviz),
        additional_env={
            "LC_NUMERIC": "C",
            "QT_QPA_PLATFORM": "xcb",
            "RVIZ_DISABLE_LIBINPUT": "1",
        },
    )

    # ---------------------------------------------------------------
    # 6. Humble 的 servo_node 必须先 start_servo 才接受指令
    # ---------------------------------------------------------------
    start_servo = TimerAction(
        period=5.0,
        actions=[
            ExecuteProcess(
                cmd=[
                    "ros2", "service", "call", "/left_servo/start_servo",
                    "std_srvs/srv/Trigger", "{}",
                ],
                output="screen",
            ),
            ExecuteProcess(
                cmd=[
                    "ros2", "service", "call", "/right_servo/start_servo",
                    "std_srvs/srv/Trigger", "{}",
                ],
                output="screen",
            ),
        ],
    )

    # ---------------------------------------------------------------
    # 启动顺序：broadcaster -> 左臂 -> 右臂 -> (move_group + servo + teleop + rviz)
    # ---------------------------------------------------------------
    after_right_arm = RegisterEventHandler(
        OnProcessExit(
            target_action=right_arm_spawner,
            on_exit=[move_group, left_servo, right_servo, teleop_node, rviz, start_servo],
        )
    )

    after_left_arm = RegisterEventHandler(
        OnProcessExit(
            target_action=left_arm_spawner,
            on_exit=[right_arm_spawner],
        )
    )

    after_joint_state = RegisterEventHandler(
        OnProcessExit(
            target_action=joint_state_spawner,
            on_exit=[left_arm_spawner],
        )
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "launch_rviz", default_value="true", description="是否启动 RViz"
            ),
            DeclareLaunchArgument(
                "tcp_port", default_value="5005", description="Unity 端 TCP 端口"
            ),
            DeclareLaunchArgument(
                "enable_rotation",
                default_value="false",
                description="是否启用旋转遥操（5 轴臂建议保持 false）",
            ),
            DeclareLaunchArgument(
                "enable_gripper",
                default_value="false",
                description="是否向夹爪控制器下发扳机开合（本机无夹爪硬件）",
            ),
            robot_state_publisher,
            ros2_control_node,
            after_joint_state,
            after_left_arm,
            after_right_arm,
            joint_state_spawner,
        ]
    )
