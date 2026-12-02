"""Real ESP32-S3 hardware ros2_control + MoveIt 2 + Control Studio GUI bringup for sml_arm."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_description = get_package_share_directory('sml_arm_description')
    pkg_control = get_package_share_directory('sml_arm_control')
    pkg_moveit = get_package_share_directory('sml_arm_moveit_config')

    xacro_file = os.path.join(pkg_description, 'urdf', 'sml_arm.urdf.xacro')
    rviz_config = os.path.join(pkg_moveit, 'config', 'moveit.rviz')
    controllers_yaml = os.path.join(pkg_control, 'config', 'sml_arm_hardware_controllers.yaml')

    serial_port = LaunchConfiguration('serial_port')
    baud_rate = LaunchConfiguration('baud_rate')
    auto_zero = LaunchConfiguration('auto_zero')
    comm_timeout_ms = LaunchConfiguration('comm_timeout_ms')
    push_calibration = LaunchConfiguration('push_calibration')
    fast_visual = LaunchConfiguration('fast_visual')
    use_moveit = LaunchConfiguration('use_moveit')
    use_gui = LaunchConfiguration('use_gui')
    use_rviz = LaunchConfiguration('use_rviz')

    robot_description_content = Command([
        FindExecutable(name='xacro'),
        ' ',
        xacro_file,
        ' use_sim:=false use_fake_hardware:=false',
        ' serial_port:=', serial_port,
        ' baud_rate:=', baud_rate,
        ' auto_zero:=', auto_zero,
        ' comm_timeout_ms:=', comm_timeout_ms,
        ' push_calibration:=', push_calibration,
        ' fast_visual:=', fast_visual,
    ])
    robot_description = {
        'robot_description': ParameterValue(robot_description_content, value_type=str),
        'publish_frequency': 30.0,
    }

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[robot_description],
    )

    ros2_control_node = Node(
        package='controller_manager',
        executable='ros2_control_node',
        parameters=[robot_description, controllers_yaml],
        output='screen',
    )

    joint_state_broadcaster_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'joint_state_broadcaster',
            '--controller-manager', '/controller_manager',
            '--controller-manager-timeout', '30',
        ],
        output='screen',
    )

    arm_trajectory_controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'arm_trajectory_controller',
            '--controller-manager', '/controller_manager',
            '--controller-manager-timeout', '30',
        ],
        output='screen',
    )

    gripper_controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'gripper_controller',
            '--controller-manager', '/controller_manager',
            '--controller-manager-timeout', '30',
        ],
        output='screen',
    )

    spawn_arm_controllers_after_jsb = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=joint_state_broadcaster_spawner,
            on_exit=[
                arm_trajectory_controller_spawner,
                gripper_controller_spawner,
            ],
        )
    )

    move_group = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_moveit, 'launch', 'move_group.launch.py')
        ),
        launch_arguments={'use_sim_time': 'false'}.items(),
        condition=IfCondition(use_moveit),
    )

    rviz2 = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config],
        condition=IfCondition(use_rviz),
        output='screen',
    )

    control_gui = Node(
        package='sml_arm_control',
        executable='arm_control_gui.py',
        name='sml_arm_control_gui',
        condition=IfCondition(use_gui),
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'serial_port',
            default_value='COM32' if os.name == 'nt' else '/dev/ttyACM0',
            description='USB serial port connected to the ESP32-S3 controller.',
        ),
        DeclareLaunchArgument(
            'baud_rate',
            default_value='921600',
            description='Serial baud rate (must match firmware ROS_SERIAL_BAUD_RATE).',
        ),
        DeclareLaunchArgument(
            'auto_zero',
            default_value='false',
            description='Zero unhomed ESP32 joints automatically on activate when parked at home.',
        ),
        DeclareLaunchArgument(
            'comm_timeout_ms',
            default_value='250',
            description='Serial watchdog timeout in milliseconds.',
        ),
        DeclareLaunchArgument(
            'push_calibration',
            default_value='true',
            description='Push URDF/calibrated joint limits and velocities to ESP32 on configure.',
        ),
        DeclareLaunchArgument(
            'fast_visual',
            default_value='false',
            description='Use low-poly collision STLs for RViz visualization.',
        ),
        DeclareLaunchArgument(
            'use_moveit',
            default_value='true',
            description='Launch MoveIt 2 move_group node.',
        ),
        DeclareLaunchArgument(
            'use_gui',
            default_value='true',
            description='Launch PyQt5 Control Studio GUI.',
        ),
        DeclareLaunchArgument(
            'use_rviz',
            default_value='false',
            description='Launch RViz2 alongside Control Studio GUI.',
        ),
        robot_state_publisher,
        ros2_control_node,
        joint_state_broadcaster_spawner,
        spawn_arm_controllers_after_jsb,
        move_group,
        rviz2,
        control_gui,
    ])
