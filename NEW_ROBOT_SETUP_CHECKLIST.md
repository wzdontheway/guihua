# New Robot Setup Checklist

## 目标

换机器人后，先确认连接和 SDK IK/FK 是否正常。不要直接执行运动。

本项目当前论文实验第一步只需要：

```text
login_in
kine_inverse
kine_forward
```

不需要机器人实际运动。

## 1. 确认新机器人信息

必须先确认：

```text
robot controller IP
robot model / axis count
left arm id
right arm id
SDK version compatibility
tool frame / TCP setting
base frame setting
joint limit configuration
emergency stop is released
robot is in safe/manual/idle state
```

如果新机器人 IP 不是 `10.5.5.100`，所有命令里的 robot IP 都要替换。

## 2. 检查本机网络

查看本机 IP：

```bash
ip -4 addr show
```

如果机器人 IP 是：

```text
10.5.5.100
```

本机应该在同一网段，例如：

```text
10.5.5.200/24
```

如果本机只有类似：

```text
172.30.xxx.xxx
```

说明还没进入机器人控制网段，不能直接连 SDK。

## 3. 只做连接测试

先不要运行 `EXECUTE`。

可以先测试登录和反馈：

```bash
./build/debug_edg_feedback 10.5.5.100 10.5.5.200
```

如果新机器人 IP 不是 `10.5.5.100`，替换第一个参数。

如果本机 IP 不是 `10.5.5.200`，替换第二个参数。

## 4. 只采集 IK 候选，不运动

连接确认后，运行：

```bash
./build/collect_dual_ik_candidates \
  examples/dual_pose_waypoints_example.csv \
  results/cg_ikso_real_candidates.csv \
  results/cg_ikso_real_candidate_summary.csv \
  10.5.5.100
```

这个程序只调用：

```text
kine_inverse
kine_forward
```

不会下发运动。

## 5. 看候选数量

查看：

```bash
sed -n '1,20p' results/cg_ikso_real_candidate_summary.csv
```

判断标准：

```text
left_unique >= 2
right_unique >= 2
pair_unique >= 4
```

如果大多数 waypoint 满足，继续跑离线 DP。

如果大多数 waypoint 只有一个 unique IK，说明新机器人 SDK seed 多样性不足，论文方法需要调整。

## 6. 跑离线 DP 对比

```bash
python3 scripts/cg_ikso_optimize.py \
  --candidates results/cg_ikso_real_candidates.csv \
  --out-dir results/cg_ikso_real/optimized
```

画图：

```bash
python3 scripts/plot_cg_ikso_results.py \
  --result-dir results/cg_ikso_real/optimized \
  --out-dir figures/cg_ikso_real
```

## 7. 什么时候才能运动

只有满足以下条件，才考虑执行运动：

```text
1. robot IP 和 local IP 都确认
2. debug feedback 正常
3. IK/FK candidate 采集正常
4. DP 输出的关节序列连续
5. 起点关节与机器人当前关节一致
6. 老师或现场人员确认安全
```

执行运动前必须先 dry-run，不直接加 `EXECUTE`。
