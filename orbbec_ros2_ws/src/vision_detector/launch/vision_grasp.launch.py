from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration
import os

def generate_launch_description():
    camera_pkg_path = os.path.join(
        os.getenv('HOME', '/home/rx01268'),
        'jaka_ws', 'JAKA-Cargo-Test-EDG', 'orbbec_ros2_ws', 'src', 'OrbbecSDK_ROS2'
    )

    return LaunchDescription([
        # 1. 启动 Orbbec 相机
        ExecuteProcess(
            cmd=['bash', '-c',
                 'source ' + os.path.join(os.getenv('HOME', '/home/rx01268'),
                     'jaka_ws', 'JAKA-Cargo-Test-EDG', 'orbbec_ros2_ws', 'install', 'local_setup.bash') +
                 ' && ros2 launch orbbec_camera gemini_330_series.launch.py'],
            shell=True,
            output='screen',
            condition=None,  # 始终启动
        ),

        # 2. 视觉检测节点
        Node(
            package='vision_detector',
            executable='vision_detector_node',
            name='vision_detector_node',
            output='screen',
            parameters=[{
                'camera_topic': '/camera',
                'color_sub_topic': '/color/image_raw',
                'depth_sub_topic': '/depth/image_raw',
                'yolo_model_path': '',  # 空=模拟模式，填入yolov8n.pt路径即可启用
                'target_labels': 'cup,box,bottle',
                'publish_tf': True,
                'confidence_threshold': 0.5,
                'max_detections': 2,
                'tf_prefix': 'target_left',
            }],
        ),
    ])
