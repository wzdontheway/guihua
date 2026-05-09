from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration

def generate_launch_description():
    return LaunchDescription([
        # 相机话题前缀（根据实际相机配置）
        DeclareLaunchArgument(
            'camera_topic',
            default_value='/camera',
            description='Camera topic prefix'
        ),

        # YOLO 模型路径（空=模拟模式）
        DeclareLaunchArgument(
            'yolo_model_path',
            default_value='',
            description='Path to YOLO .pt file (empty = simulation mode)'
        ),

        # 目标标签（逗号分隔）
        DeclareLaunchArgument(
            'target_labels',
            default_value='cup,box,bottle',
            description='Target object labels for detection'
        ),

        # 发布 TF
        DeclareLaunchArgument(
            'publish_tf',
            default_value='true',
            description='Whether to publish TF transforms'
        ),

        # 视觉检测节点
        Node(
            package='vision_detector',
            executable='vision_detector_node',
            name='vision_detector_node',
            output='screen',
            parameters=[{
                'camera_topic': LaunchConfiguration('camera_topic'),
                'yolo_model_path': LaunchConfiguration('yolo_model_path'),
                'target_labels': LaunchConfiguration('target_labels'),
                'publish_tf': LaunchConfiguration('publish_tf'),
                'confidence_threshold': 0.5,
                'max_detections': 2,
            }],
            remappings=[
                ('/camera/color/image_raw', '/camera/color/image_raw'),
                ('/camera/depth/image_raw', '/camera/depth/image_raw'),
            ]
        ),
    ])
