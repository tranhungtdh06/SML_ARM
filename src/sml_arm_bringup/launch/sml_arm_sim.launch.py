"""Full Gazebo Harmonic + ros2_control + RViz2 simulation bringup for sml_arm."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, RegisterEventHandler
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_description = get_package_share_directory('sml_arm_description')
    pkg_control = get_package_share_directory('sml_arm_control')
    pkg_gazebo = get_package_share_directory('sml_arm_gazebo')
    pkg_moveit = get_package_share_directory('sml_arm_moveit_config')
    pkg_ros_gz_sim = get_package_share_directory('ros_gz_sim')

    default_world = os.path.join(pkg_gazebo, 'worlds', 'empty_arm_world.sdf').replace('\\', '/')
    xacro_file = os.path.join(pkg_description, 'urdf', 'sml_arm.urdf.xacro')
    rviz_config_plain = os.path.join(pkg_description, 'rviz', 'sml_arm.rviz').replace('\\', '/')
    rviz_config_moveit = os.path.join(pkg_moveit, 'config', 'moveit.rviz').replace('\\', '/')
    controllers_yaml = os.path.join(pkg_control, 'config', 'sml_arm_controllers.yaml').replace('\\', '/')
    bridge_config = os.path.join(pkg_gazebo, 'config', 'gz_bridge.yaml')

    use_rviz = LaunchConfiguration('use_rviz')
    headless = LaunchConfiguration('headless')
    world = LaunchConfiguration('world')
    fast_visual = LaunchConfiguration('fast_visual')
    use_moveit = LaunchConfiguration('use_moveit')

    # RViz config is chosen as a substitution, not a Python constant, so it follows use_moveit
    # instead of preceding it. moveit.rviz's MotionPlanning display builds its own
    # PlanningSceneMonitor and needs robot_description_semantic, which only move_group publishes;
    # loading it without move_group fails with "Unable to parse SRDF" / "Robot model not loaded".
    # So the plain config stays the default and the MoveIt config is used exactly when it is safe.
    # See R-19 in docs/RISK_REGISTER.md.
    rviz_config = PythonExpression([
        "'", rviz_config_moveit, "' if '", use_moveit, "' == 'true' else '", rviz_config_plain, "'",
    ])
    use_gui = LaunchConfiguration('use_gui')

    robot_description_content = Command([
        FindExecutable(name='xacro'),
        ' ',
        xacro_file,
        ' use_sim:=true use_fake_hardware:=false fast_visual:=',
        fast_visual,
        ' sim_controllers_yaml:=',
        controllers_yaml,
    ])
    robot_description = {
        'robot_description': ParameterValue(robot_description_content, value_type=str),
        'use_sim_time': True,
        'publish_frequency': 30.0,
    }

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[robot_description],
    )

    if os.name == 'nt':
        # Windows requires running Gazebo server (-s) and GUI (-g) as separate processes.
        gz_args = PythonExpression(["'-r -s -v 1 ' + '", world, "'.replace('\\\\', '/')"])
    else:
        gz_args = PythonExpression([
            "'-r -s -v 1 ' + '",
            world,
            "' if '",
            headless,
            "' == 'true' else '-r -v 1 ' + '",
            world,
            "'",
        ])

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={'gz_args': gz_args}.items(),
    )

    gz_gui_win = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={'gz_args': '-g -v 1'}.items(),
        condition=UnlessCondition(headless),
    ) if os.name == 'nt' else None

    gz_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='gz_bridge',
        output='screen',
        parameters=[{'config_file': bridge_config}],
    )

    gz_spawn_entity = Node(
        package='ros_gz_sim',
        executable='create',
        output='screen',
        arguments=[
            '-topic', '/robot_description',
            '-name', 'sml_arm',
            '-allow_renaming', 'true',
        ],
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

    spawn_jsb_on_entity_spawn = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=gz_spawn_entity,
            on_exit=[joint_state_broadcaster_spawner],
        )
    )

    spawn_arm_after_jsb = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=joint_state_broadcaster_spawner,
            on_exit=[arm_trajectory_controller_spawner],
        )
    )

    spawn_gripper_after_arm = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=arm_trajectory_controller_spawner,
            on_exit=[gripper_controller_spawner],
        )
    )

    rviz2 = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(use_rviz),
        output='screen',
    )

    move_group = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_moveit, 'launch', 'move_group.launch.py')
        ),
        launch_arguments={'use_sim_time': 'true'}.items(),
        condition=IfCondition(use_moveit),
    )

    control_gui = Node(
        package='sml_arm_control',
        executable='arm_control_gui.py',
        name='sml_arm_control_gui',
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(use_gui),
        output='screen',
    )

    actions = [
        DeclareLaunchArgument(
            'use_rviz',
            default_value='true',
            description='Start RViz2 alongside Gazebo Harmonic.',
        ),
        DeclareLaunchArgument(
            'headless',
            default_value='false',
            description='Run Gazebo server-only without GUI when true.',
        ),
        DeclareLaunchArgument(
            'fast_visual',
            default_value='false',
            description='Use low-poly simplified visual meshes to reduce GPU load.',
        ),
        DeclareLaunchArgument(
            'world',
            default_value=default_world,
            description='Absolute path to Gazebo Harmonic SDF world file.',
        ),
        DeclareLaunchArgument(
            'use_gui',
            default_value='false',
            description='Launch PyQt5 Industrial Arm Control Studio GUI.',
        ),
        # The GUI's Generator selector starts on "MoveIt: OMPL + TOTG + Ruckig" (index 0 of
        # cmb_generator), so starting the GUI without move_group leaves every execute falling
        # back to unplanned Direct Cubic -- see R-16. Defaulting use_moveit to use_gui removes
        # that contradiction at the source. It stays a separate argument, so an explicit
        # "use_gui:=true use_moveit:=false" is still available as a deliberate choice.
        # Declared AFTER use_gui on purpose: a DeclareLaunchArgument default is resolved when
        # the action is visited, so use_gui must already be declared. See R-20.
        DeclareLaunchArgument(
            'use_moveit',
            default_value=LaunchConfiguration('use_gui'),
            description='Launch MoveIt 2 move_group node alongside simulation. '
                        'Defaults to the value of use_gui.',
        ),
        robot_state_publisher,
        gz_sim,
        gz_bridge,
        gz_spawn_entity,
        spawn_jsb_on_entity_spawn,
        spawn_arm_after_jsb,
        spawn_gripper_after_arm,
        rviz2,
        move_group,
        control_gui,
    ]
    if gz_gui_win is not None:
        actions.append(gz_gui_win)
    return LaunchDescription(actions)
