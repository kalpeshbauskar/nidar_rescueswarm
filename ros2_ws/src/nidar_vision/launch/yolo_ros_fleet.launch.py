"""Launch AI4ROS/yolo_ros C++/ONNX multi-camera detection + NIDAR vision bridges."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    nidar_cfg = os.path.join(
        get_package_share_directory('nidar_vision'), 'config', 'yolo_ros_fleet.yaml'
    )
    yolo_launch = os.path.join(
        get_package_share_directory('yolo_bringup'), 'launch', 'yolo.launch.py'
    )

    params_file = LaunchConfiguration('params_file')
    use_sim_bridge = LaunchConfiguration('use_sim_bridge')
    model_path = LaunchConfiguration('model_path')

    return LaunchDescription([
        DeclareLaunchArgument(
            'params_file',
            default_value=nidar_cfg,
            description='Path to AI4ROS/yolo_ros multi-camera YAML config',
        ),
        DeclareLaunchArgument(
            'model_path',
            default_value='',
            description='Optional override for detection.model.path (.onnx)',
        ),
        DeclareLaunchArgument(
            'use_sim_bridge',
            default_value='false',
            description='Start ros_gz_bridge for /rescue_0 and /rescue_1 cameras',
        ),
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            name='yolo_ros_gz_cam_bridge',
            arguments=[
                '/rescue_0/camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image',
                '/rescue_1/camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image',
            ],
            parameters=[{'override_timestamps_with_wall_time': True}],
            condition=IfCondition(use_sim_bridge),
            output='screen',
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(yolo_launch),
            launch_arguments={
                'params_file': params_file,
                'namespace': 'yolo',
                'model_path': model_path,
            }.items(),
        ),
        Node(
            package='nidar_vision',
            executable='yolo_ros_bridge_node',
            name='yolo_ros_bridge_0',
            namespace='rescue_0',
            parameters=[{
                'input_topic': '/yolo/rescue_0/detections',
                'output_topic': '/rescue_0/yolo/detections',
                'debug_image_topic': '/yolo/rescue_0/debug_image',
                'annotated_image_topic': '/rescue_0/yolo/image_annotated',
                'min_score': 0.35,
            }],
            output='screen',
        ),
        Node(
            package='nidar_vision',
            executable='yolo_ros_bridge_node',
            name='yolo_ros_bridge_1',
            namespace='rescue_1',
            parameters=[{
                'input_topic': '/yolo/rescue_1/detections',
                'output_topic': '/rescue_1/yolo/detections',
                'debug_image_topic': '/yolo/rescue_1/debug_image',
                'annotated_image_topic': '/rescue_1/yolo/image_annotated',
                'min_score': 0.35,
            }],
            output='screen',
        ),
    ])
