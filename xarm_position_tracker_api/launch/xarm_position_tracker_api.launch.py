from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import (
    FrontendLaunchDescriptionSource,
    PythonLaunchDescriptionSource,
)
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    xarm6_activate = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('okblab_api'),
                'launch',
                'xarm6_activate.launch.py',
            ])
        ),
        launch_arguments={
            'mode': '5',
        }.items(),
    )

    air_gripper = IncludeLaunchDescription(
        FrontendLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('air_gripper'),
                'launch',
                'air_gripper.launch.xml',
            ])
        ),
        launch_arguments={
            'openhand': 'true',
        }.items(),
    )

    parameters_file = PathJoinSubstitution([
        FindPackageShare('xarm_position_tracker_api'),
        'config',
        'xarm_position_tracker_api.yaml',
    ])

    return LaunchDescription([
        xarm6_activate,
        air_gripper,
        Node(
            package='hand_pose_tracker',
            executable='mp_hand_pose_node',
            name='mp_hand_pose_publisher',
            output='screen',
        ),
        Node(
            package='hand_control_node',
            executable='hand_control_node',
            name='hand_control_node',
            output='screen',
        ),
        Node(
            package='xarm_position_tracker_api',
            executable='xarm_position_tracker_api',
            name='xarm_position_tracker_api',
            output='screen',
            parameters=[parameters_file],
        ),
    ])
