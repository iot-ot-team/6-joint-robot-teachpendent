import os
import shutil

import yaml
from ament_index_python.packages import get_package_share_directory
from ament_index_python.packages import PackageNotFoundError
from launch import LaunchDescription
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    servo_executable = 'servo_node_main'
    servo_package = 'moveit_servo'
    try:
        get_package_share_directory('moveit_servo')
    except PackageNotFoundError:
        resolved = shutil.which('servo_node_main')
        if resolved:
            servo_executable = resolved
            servo_package = ''
        else:
            overlay_executable = (
                '/tmp/6-joint-servo-overlay/opt/ros/humble/'
                'lib/moveit_servo/servo_node_main'
            )
            if os.path.isfile(overlay_executable):
                servo_executable = overlay_executable
                servo_package = ''

    description_share = get_package_share_directory('six_joint_description')
    config_share = get_package_share_directory('six_joint_moveit_config')
    bringup_share = get_package_share_directory('six_joint_bringup')

    robot_description = os.path.join(
        description_share, 'urdf', 'six_joint_robot.urdf.xacro'
    )
    controllers = os.path.join(bringup_share, 'config', 'controllers.yaml')
    servo_config = os.path.join(config_share, 'config', 'servo.yaml')

    moveit_config = (
        MoveItConfigsBuilder('six_joint_robot', package_name='six_joint_moveit_config')
        .robot_description(
            file_path=robot_description,
            mappings={'controllers_file': controllers},
        )
        .robot_description_semantic(
            file_path=os.path.join(config_share, 'config', 'six_joint_robot.srdf')
        )
        .robot_description_kinematics(
            file_path=os.path.join(config_share, 'config', 'kinematics.yaml')
        )
        .joint_limits(file_path=os.path.join(config_share, 'config', 'joint_limits.yaml'))
        .planning_pipelines(pipelines=['ompl'])
        .to_moveit_configs()
    )

    with open(servo_config, encoding='utf-8') as config_file:
        servo_parameters = {'moveit_servo': yaml.safe_load(config_file)}

    servo_node = Node(
        package=servo_package,
        executable=servo_executable,
        name='servo_node',
        output='screen',
        parameters=[
            servo_parameters,
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.robot_description_kinematics,
            {'use_sim_time': True},
        ],
    )

    return LaunchDescription([servo_node])
