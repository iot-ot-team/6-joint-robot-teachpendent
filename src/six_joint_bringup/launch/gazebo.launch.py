import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    IncludeLaunchDescription,
    SetEnvironmentVariable,
    TimerAction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    workspace_root = os.path.abspath(
        os.path.join(os.path.dirname(__file__), '..', '..', '..')
    )
    workspace_install = os.path.join(workspace_root, 'install')
    clean_ament_prefix = os.pathsep.join([
        os.path.join(workspace_install, 'six_joint_description'),
        os.path.join(workspace_install, 'six_joint_bringup'),
        os.path.join(workspace_install, 'six_joint_moveit_config'),
        os.path.join(workspace_install, 'six_joint_teach_pendant'),
        '/opt/ros/humble',
    ])

    clean_environment = SetEnvironmentVariable(
        name='AMENT_PREFIX_PATH',
        value=clean_ament_prefix,
    )

    description_share = get_package_share_directory(
        'six_joint_description'
    )

    bringup_share = get_package_share_directory(
        'six_joint_bringup'
    )

    xacro_file = os.path.join(
        description_share,
        'urdf',
        'six_joint_robot.urdf.xacro'
    )

    controllers_file = os.path.join(
        bringup_share,
        'config',
        'controllers.yaml'
    )

    # Process Xacro
    robot_description = ParameterValue(
        Command([
            FindExecutable(name='xacro'),
            ' "',
            xacro_file,
            '" "controllers_file:=',
            controllers_file,
            '"'
        ]),
        value_type=str
    )

    # Start Gazebo Harmonic
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('ros_gz_sim'),
                'launch',
                'gz_sim.launch.py'
            )
        ),
        launch_arguments={
            'gz_args': '-r empty.sdf'
        }.items()
    )

    clock_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            '/pick_object/attach@std_msgs/msg/Empty]ignition.msgs.Empty',
            '/pick_object/detach@std_msgs/msg/Empty]ignition.msgs.Empty',
            '/pick_object/state@std_msgs/msg/String[ignition.msgs.StringMsg',
        ],
        output='screen'
    )

    # Robot State Publisher
    rsp = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[
            {
                'robot_description': robot_description,
                'use_sim_time': True
            }
        ]
    )

    # Spawn robot into Gazebo
    spawn = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-topic', '/robot_description',
            '-name', 'six_joint_robot'
        ],
        output='screen'
    )

    pick_object_file = os.path.join(
        bringup_share,
        'config',
        'pick_object.sdf'
    )
    spawn_pick_object = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-file', pick_object_file,
            '-name', 'pick_object',
        ],
        output='screen'
    )

    # Joint State Broadcaster
    jsb = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'joint_state_broadcaster',
            '--controller-manager',
            '/controller_manager',
            '--controller-manager-timeout',
            '30',
            '--switch-timeout',
            '30'
        ],
        output='screen'
    )

    # Arm Controller
    arm = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'arm_controller',
            '--controller-manager',
            '/controller_manager',
            '--controller-manager-timeout',
            '30',
            '--switch-timeout',
            '30'
        ],
        output='screen'
    )

    velocity_controller = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'joint_velocity_controller',
            '--inactive',
            '--controller-manager',
            '/controller_manager',
            '--controller-manager-timeout',
            '30',
            '--switch-timeout',
            '30'
        ],
        output='screen'
    )

    return LaunchDescription([
        clean_environment,
        gazebo,
        clock_bridge,
        rsp,

        TimerAction(
            period=2.0,
            actions=[spawn_pick_object]
        ),
        TimerAction(
            period=3.0,
            actions=[spawn]
        ),

        TimerAction(
            period=8.0,
            actions=[jsb]
        ),

        TimerAction(
            period=12.0,
            actions=[arm]
        ),
        TimerAction(
            period=16.0,
            actions=[velocity_controller]
        ),
    ])
