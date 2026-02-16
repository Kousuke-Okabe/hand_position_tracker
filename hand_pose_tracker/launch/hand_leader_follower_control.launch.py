#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Hand Leader-Follower Control System Launch File(Real Move Version)

このランチファイルは以下の4つのコンポーネントを統合起動します:
1. xarm_moveit_servo - ロボットアームのMoveIt Servo制御
    ->ros2 launch xarm_moveit_servo xarm_moveit_servo_realmove.launch.py robot_ip:=192.168.1.203 dof:=6

2. mp_hand_pose_node - MediaPipeによる手姿勢検出
    ->ros2 run hand_pose_tracker mp_hand_pose_node

3. hand_control_node - Dynamixelハンド制御
    ->ros2 run hand_control_node hand_control_node 

4. servo_transformer - 座標変換ノード
    ->ros2 run xarm_position_tracker servo_transformer 

使用例:
    ros2 launch hand_pose_tracker hand_leader_follower_control_realmove.launch.py
    ros2 launch hand_pose_tracker hand_leader_follower_control_realmove.launch.py robot_ip:=192.168.1.100 dof:=7

    #動作範囲となる平面のx座標
    ros2 launch hand_pose_tracker hand_leader_follower_control_realmove.launch.py plane_planning_x:=0.4 

    #動作範囲のz座標値の下限、床衝突防止用、キワを擦ると1cmほど下に下がるので注意！
    #zの値が大きくなるほど停止位置は上になる。
    ros2 launch hand_pose_tracker hand_leader_follower_control_realmove.launch.py z_min:=0.3 
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # ========================================
    # Launch引数の宣言
    # ========================================
    
    # xarm_moveit_servo用の引数
    robot_ip_arg = DeclareLaunchArgument(
        'robot_ip',
        default_value='192.168.1.203',
        description='ロボットアームのIPアドレス'
    )
    
    dof_arg = DeclareLaunchArgument(
        'dof',
        default_value='6',
        description='ロボットの自由度（6 or 7）'
    )
    
    # mp_hand_pose_node用の追加パラメータ
    plane_planning_x_arg = DeclareLaunchArgument(
        'plane_planning_x',
        default_value='0.3',
        description='平面プランニングのX座標'
    )
    
    coordinate_y_flip_arg = DeclareLaunchArgument(
        'coordinate_y_flip',
        default_value='True',
        description='Y座標反転の有効化'
    )
    
    camera_device_arg = DeclareLaunchArgument(
        'camera_device',
        default_value='0',
        description='カメラデバイス番号'
    )
    
    publish_rate_arg = DeclareLaunchArgument(
        'publish_rate',
        default_value='60.0',
        description='姿勢データの公開レート（Hz）'
    )
    
    dynamixel_id_arg = DeclareLaunchArgument(
        'dynamixel_id',
        default_value='1',
        description='DynamixelサーボのID'
    )
    
    # servo_transformer用の追加パラメータ
    z_min_arg = DeclareLaunchArgument(
        'z_min',
        default_value='0.28',
        description='動作範囲のz座標最小値、キワを擦ると1cmほど下に下がるので注意！'
    )
    
    # Launch引数の取得
    robot_ip = LaunchConfiguration('robot_ip')
    dof = LaunchConfiguration('dof')
    plane_planning_x = LaunchConfiguration('plane_planning_x')
    coordinate_y_flip = LaunchConfiguration('coordinate_y_flip')
    camera_device = LaunchConfiguration('camera_device')
    publish_rate = LaunchConfiguration('publish_rate')
    dynamixel_id = LaunchConfiguration('dynamixel_id')
    z_min = LaunchConfiguration('z_min')
    
    # ========================================
    # 1. xarm_moveit_servo の起動
    # ========================================
    xarm_moveit_servo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('xarm_moveit_servo'),
                'launch',
                'xarm_moveit_servo_realmove.launch.py'
            ])
        ),
        launch_arguments={
            'robot_ip': robot_ip,
            'dof': dof,
        }.items(),
    )
    
    # ========================================
    # 2. mp_hand_pose_node の起動
    # ========================================
    mp_hand_pose_node = Node(
        package='hand_pose_tracker',
        executable='mp_hand_pose_node',
        name='mp_hand_pose_publisher',
        output='screen',
        parameters=[{
            'camera_device': camera_device,
            'publish_rate': publish_rate,
            'dynamixel_id': dynamixel_id,
            'plane_planning_x': plane_planning_x,
            'coordinate_y_flip': coordinate_y_flip,
            # その他のデフォルトパラメータ
            'hand_open_threshold': 0.4,
            'fixed_orientation_planning': True,
            'use_plane_planning': True,
            'threshold_close_to_open': 0.1,
            'threshold_open_to_close': 0.45,
            'min_state_duration': 0.15,
        }],
    )
    
    # ========================================
    # 3. hand_control_node の起動
    # ========================================
    hand_control_node = Node(
        package='hand_control_node',
        executable='hand_control_node',
        name='hand_control_node',
        output='screen',
    )
    
    # ========================================
    # 4. servo_transformer の起動
    # ========================================
    servo_transformer_node = Node(
        package='xarm_position_tracker',
        executable='servo_transformer',
        name='servo_transformer',
        output='screen',
        parameters=[{
            'x_min': 0.2,
            'x_max': 0.8,
            'y_min': -0.35,
            'y_max': 0.35,
            'z_min': z_min,#0.28
            'z_max': 0.7,
        }],
    )
    
    # ========================================
    # LaunchDescriptionの構築
    # ========================================
    return LaunchDescription([
        # Launch引数の宣言
        robot_ip_arg,
        dof_arg,
        plane_planning_x_arg,
        coordinate_y_flip_arg,
        camera_device_arg,
        publish_rate_arg,
        dynamixel_id_arg,
        z_min_arg,
        
        # コンポーネントの起動（並列起動）
        xarm_moveit_servo_launch,
        mp_hand_pose_node,
        hand_control_node,
        servo_transformer_node,
    ])
