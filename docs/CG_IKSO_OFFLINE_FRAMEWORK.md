# CG-IKSO Offline Framework

## 现在已经实现的离线部分

当前已经有一套不连接机器人的离线框架：

```text
SDK IK candidates CSV
        ↓
读取每个 waypoint 的左右臂 IK 候选
        ↓
组合成双臂候选节点 x_i = [q_L_i, q_R_i]
        ↓
构建分层候选图
        ↓
运行 fixed / nearest / greedy / proposed DP
        ↓
输出 selected sequence、metrics summary、comparison figures
```

离线框架不求 IK，也不控制机器人。它只回答一个问题：

> 已经有多个 IK 候选时，哪一种选解策略能得到更连续、更安全、更同步的双臂关节序列？

## 核心原理

每个 6D waypoint 对应左右臂目标位姿：

```text
T_L^i, T_R^i
```

SDK 多 seed IK 会为每个 waypoint 生成多个候选：

```text
C_L^i = {q_L^{i,1}, q_L^{i,2}, ...}
C_R^i = {q_R^{i,1}, q_R^{i,2}, ...}
```

双臂组合候选节点定义为：

```text
x_i^m = [q_L^{i,a}, q_R^{i,b}]
```

也就是说，一个节点不是单臂关节角，而是左右臂 14 维组合构型。

候选图是分层图：

```text
Layer i = waypoint i
Node  = one dual-arm candidate [q_L, q_R]
Edge  = transition from waypoint i-1 to i
```

DP 优化的目标是找一条总代价最小的路径：

```text
X* = {x_1*, x_2*, ..., x_N*}
```

代价函数现在包含：

```text
pose error       IK/FK 回验误差，越小越好
joint limit      关节限位代价，越远离限位越好
joint jump       相邻 waypoint 关节跳变，越小越好
sync error       左右臂相邻运动幅度差，越小越同步
```

DP 递推公式：

```text
D_i(m) = U_i(m) + min_n [D_{i-1}(n) + V(x_{i-1}^n, x_i^m)]
```

其中：

```text
U_i(m) 是当前节点自身代价
V(...) 是相邻节点转移代价
```

## 四个对比方法

`fixed_seed`

每个 waypoint 尽量选同一个 seed 返回的 IK。它模拟工业 SDK 的固定调用方式，可能出现中途 IK 分支跳变。

`nearest`

每一步只选距离上一点最近的候选。它重视连续性，但不主动考虑限位和同步。

`greedy`

每一步选当前局部代价最小的候选。它比 nearest 多考虑限位/误差/同步，但仍然是局部最优。

`proposed_dp`

在整条候选图上做全局序列优化。它不是只看当前 waypoint，而是选择整条轨迹总代价最低的 IK 分支。

## 已添加脚本

生成模拟候选数据：

```bash
python3 scripts/make_mock_cg_ikso_candidates.py \
  --out results/cg_ikso_offline_mock/mock_candidates.csv \
  --steps 12
```

运行候选图优化：

```bash
python3 scripts/cg_ikso_optimize.py \
  --candidates results/cg_ikso_offline_mock/mock_candidates.csv \
  --out-dir results/cg_ikso_offline_mock/optimized
```

生成对比图：

```bash
python3 scripts/plot_cg_ikso_results.py \
  --result-dir results/cg_ikso_offline_mock/optimized \
  --out-dir figures/cg_ikso_offline_mock
```

## 当前离线模拟结果

模拟数据只是为了验证代码链路，不代表真实机器人结论。

当前模拟结果：

```text
fixed_seed:
  total motion = 297.378 deg
  max jump     = 25.636 deg
  min margin   = 30.000 deg

nearest / greedy:
  total motion = 277.334 deg
  max jump     = 8.636 deg
  min margin   = 4.000 deg

proposed_dp:
  total motion = 209.593 deg
  max jump     = 2.817 deg
  min margin   = 46.000 deg
```

这说明离线框架可以表达论文想证明的现象：

```text
fixed seed 可能中途跳变；
nearest / greedy 可能局部连续但靠近限位；
DP 可以在整条轨迹上选择更稳的 IK 分支。
```

## 输出文件

候选数据：

```text
results/cg_ikso_offline_mock/mock_candidates.csv
```

优化结果：

```text
results/cg_ikso_offline_mock/optimized/metrics_summary.csv
results/cg_ikso_offline_mock/optimized/fixed_seed_selected_sequence.csv
results/cg_ikso_offline_mock/optimized/nearest_selected_sequence.csv
results/cg_ikso_offline_mock/optimized/greedy_selected_sequence.csv
results/cg_ikso_offline_mock/optimized/proposed_dp_selected_sequence.csv
```

图：

```text
figures/cg_ikso_offline_mock/cg_ikso_metric_comparison.png
figures/cg_ikso_offline_mock/cg_ikso_joint_jump_curves.png
```

## 连接机器人后怎么替换

连接机器人后先运行：

```bash
./build/collect_dual_ik_candidates \
  examples/dual_pose_waypoints_example.csv \
  results/cg_ikso_real_candidates.csv \
  results/cg_ikso_real_candidate_summary.csv \
  10.5.5.100
```

然后直接把 optimizer 输入换成真实候选：

```bash
python3 scripts/cg_ikso_optimize.py \
  --candidates results/cg_ikso_real_candidates.csv \
  --out-dir results/cg_ikso_real/optimized
```

再画图：

```bash
python3 scripts/plot_cg_ikso_results.py \
  --result-dir results/cg_ikso_real/optimized \
  --out-dir figures/cg_ikso_real
```

## 下一步

下一步不是继续扩展算法，而是准备真实 6D pose waypoint：

```text
1. 设定左右臂起始 6D 位姿
2. 设定左右臂抓取 6D 位姿
3. 生成 20~50 个同步 6D waypoint
4. 连机器人采集真实 SDK IK candidates
5. 用当前离线框架跑 fixed / nearest / greedy / DP
6. 判断真实数据中 DP 是否明显优于 baseline
```

如果真实数据里每个 waypoint 只有 1 个 unique IK，那么这个方法要调整。
如果真实数据里每个 waypoint 有 2~5 个 unique IK，那么这条论文路线可以继续。
