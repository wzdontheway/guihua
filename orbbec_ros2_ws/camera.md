#4.15进度
# 检测相机
v4l2-ctl --list-devices
ls /dev/video*
v4l2-ctl -d /dev/video0 --all
v4l2-ctl --device=/dev/video0 --stream-mmap --stream-count=100

# 找RGB流


# 目标要明确
# 相机内外參标定
## 奥比中光内参 參考github官网，Orbbec ROS2 wrapper
https://github.com/orbbec/OrbbecSDK_ROS2
https://orbbec.github.io/OrbbecSDK_ROS2/zh/source/camera_devices/index.html

# 关键节点
启动相机节点
. ./install/setup.bash   #~/ros2_jaka_ws$
ros2 run orbbec_camera list_devices_node #检查相机是否已连接
ros2 launch orbbec_camera gemini_330_series.launch.py # 或其他启动文件，见下表

# 新开终端，看到彩色流、深度流和 3D 点云。
rviz2
## 添加一个 Image 显示，将话题设置为 /camera/color/image_raw。为 /camera/depth/image_raw 添加另一个 Image 显示。可选：为 /camera/depth/points 添加 PointCloud2 显。

# 出可用的话题/服务/参数
ros2 topic list
ros2 service list
ros2 param list
# 回显话题
ros2 topic echo /camera/depth/camera_info
# 调用服务
ros2 service call /camera/get_device_info orbbec_camera_msgs/srv/GetDeviceInfo '{}'
# 使用 rosbag2 录制
ros2 bag record /camera/color/image_raw /camera/depth/image_raw

#问题：卡在两个设备间的ros2 topic 找不到for i in 2 3 4 5 6 7 8 9 10 11 12 13; do
  echo "===== /dev/video$i ====="
  v4l2-ctl -d /dev/video$i --list-formats-ext
done