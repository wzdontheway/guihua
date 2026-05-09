(base) rx01268@openloong.net@GB01020088-L:~/jaka_ws/KARGO_Bimanual/build$ export LD_LIBRARY_PATH=$HOME/jaka_ws/KARGO_Bimanual/lib:$LD_LIBRARY_PATH && cd $HOME/jaka_ws/KARGO_Bimanual/build &&./vision_grasp 10.5.5.100 10.5.5.200 0 0 100 
╔══════════════════════════════════════════════════════════════╗
║         视觉引导双臂抓取系统 - Vision Grasp System           ║
╚══════════════════════════════════════════════════════════════╝
Robot IP: 10.5.5.100 | Local IP: 10.5.5.200
Target: (0, 0, 100) mm

[1] 登录机器人...
[2] 初始化EDG...
[EDG] 10.5.5.100 receiver port 10010
[EDG] 10.5.5.100 init prio 85 cpuid 3
10.5.5.100 Error setting thread priority: Operation not permitted
[3] 上电...
[4] 使能机械臂...
[5] 使能外部轴...

[6] 初始化规划模块...
  - 手眼标定: OK
[EDG] 10.5.5.100 receiver port 10010
[EDG] 10.5.5.100 init prio 85 cpuid 3
10.5.5.100 Error setting thread priority: Operation not permitted
[EDGInterface] EDG initialized, local_ip=10.5.5.200

[7] 移动到初始位置（双臂 + 升降柱）...
  升降柱目标: 400 mm
  左臂姿态: [-40.2, -23.2, 26.7, -55.7, 86.2, -81.7, 78.8] deg
  右臂姿态: [34.4, -25.5, -10.6, -74.5, 83.4, -98.4, -145.0] deg
[dual_arm_ext_move] left_done=1 right_done=1 (100ms)
[dual_arm_ext_move] 到位: 100 ms
  初始位置到位，停顿 3 秒...
  停顿结束，开始视觉检测

[8] 启动数据采集...

============================================================
【阶段 0】视觉检测
============================================================
[SimVision] 模拟检测: X=0 Y=0 Z=100 mm
检测到目标 (相机下): X=0 Y=0 Z=100 mm
已采样 0 条目标在基坐标系下: X=742.205 Y=488.233 Z=-132.492 mm

============================================================
【阶段 1】高速接近 - APPROACH
============================================================
预抓取位置: (742.205, 488.233, -52.4919) mm
距离: 199.263 mm | 速度: 60 mm/s
执行 APPROACH 运动...
已采样 100 条APPROACH 到位后实际位置: X=363.772 Y=948.653 Z=-161.726 mm

============================================================
【阶段 2】低速接近 - INSERT
============================================================
当前到目标距离: 596.701 mm
INSERT 目标距离过大 (596.701 mm)，可能是 IK 解异常，跳过运动

============================================================
【阶段 3】力控插入 - FORCE_CONTROL
============================================================
进入导纳力控模式...
[ForceController] Entering force control mode...
[ForceController] Force control enabled
[ForceController] config_admittance_axis(0) failed
执行力控插入 (2mm/s)...
接触力: 2.94279 N
接触力: 2.81603 N
已采样 110 条接触力: 2.92916 N
接触力: 2.92746 N
接触力: 2.83019 N
接触力: 2.91719 N
已采样 120 条接触力: 2.81603 N
接触力: 2.92746 N
接触力: 2.84429 N
已采样 130 条接触力: 2.92746 N
退出导纳力控模式...
[ForceController] Exiting force control mode...
[ForceController] enable_admittance_ctrl(0) failed: 2
[ForceController] Force control disabled

============================================================
【阶段 4】撤回 - RETRACT
============================================================
撤回初始位置...
[dual_arm_ext_move] left_done=1 right_done=1 (100ms)
[dual_arm_ext_move] 到位: 100 ms

============================================================
【流程结束】成功
============================================================

采样结束: 234 条
采集数据: 234 条
日志文件: vision_grasp_log.csv
