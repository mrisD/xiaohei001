"""无界面（headless）Gazebo 仿真 + MoveIt。

与 gazebo.launch.py 相同的仿真内容，但 Gazebo 只启动 server（不启动 GUI），
也不启动 RViz，适合在 Jetson / SSH 环境下做自动化验证。

启动::
    ros2 launch dock_robot_moveit_config gazebo_headless.launch.py
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, SetEnvironmentVariable, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    packagepath = get_package_share_directory('dock_robot_moveit_config')

    world_path = os.path.join(packagepath, 'world', 'nav_world.sdf')

    # Gazebo 需要能从 package://xxx/meshes/... 找到网格文件：
    # urdf2sdf 会把 package:// 转成 model://，所以把各包 share 的父目录加入资源路径。
    resource_path = ':'.join([
        os.path.dirname(get_package_share_directory('dock_robot_description')),
        os.path.dirname(get_package_share_directory('wheeltec_robot_urdf')),
        os.environ.get('GZ_SIM_RESOURCE_PATH', ''),
        os.environ.get('IGN_GAZEBO_RESOURCE_PATH', ''),
    ])

    # Load the robot configuration
    moveit_config = (
        MoveItConfigsBuilder("my_robot", package_name="dock_robot_moveit_config")
        .robot_description('config/my_robot.gazebo.urdf.xacro')
        .robot_description_semantic('config/my_robot.srdf')
        .robot_description_kinematics('config/kinematics.yaml')
        .planning_scene_monitor(
            publish_robot_description=True,
            publish_robot_description_semantic=True
        )
        .to_moveit_configs()
    )

    # 只启动 Gazebo server（-s），不启 GUI
    gazebo_node = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            get_package_share_directory('ros_gz_sim') + '/launch/gz_sim.launch.py'
        ]),
        launch_arguments={'gz_args': f' {world_path} -r -s'}.items()
    )

    # 将机械臂添加到 Gazebo（抬高 3cm，轮子刚好落地）
    robot_to_gazebo_node = TimerAction(
        period=8.0,
        actions=[Node(
            package='ros_gz_sim',
            executable='create',
            arguments=[
                '-string', moveit_config.robot_description['robot_description'],
                '-x', '0.0', '-y', '0.0', '-z', '0.03'
            ]
        )]
    )

    bridge_node = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        parameters=[
            {'config_file': packagepath + '/config/gazebo_bridge.yaml'},
            {'use_sim_time': True},
        ],
    )

    # 发布机械臂状态
    robot_desc_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="both",
        parameters=[
            moveit_config.robot_description,
            {'use_sim_time': True},
            {"publish_frequency": 30.0},
        ],
    )

    # 启动关节状态发布器, arm组控制器, mobile_controller, body_controller
    controller_spawner_node = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "joint_state_broadcaster",
            "left_arm_controller",
            "right_arm_controller",
            "mobile_controller",
            "body_controller"
        ],
        parameters=[{'use_sim_time': True}],
    )

    # 启动 move_group node/action server
    move_group_node = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        output="screen",
        parameters=[moveit_config.to_dict(),
                    {'use_sim_time': True}],
    )

    delayed_move_group_node = TimerAction(
        period=1.0,
        actions=[move_group_node]
    )

    return LaunchDescription([
        SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH', resource_path),
        SetEnvironmentVariable('IGN_GAZEBO_RESOURCE_PATH', resource_path),
        gazebo_node,
        robot_to_gazebo_node,
        bridge_node,
        robot_desc_node,
        controller_spawner_node,
        delayed_move_group_node,
    ])
