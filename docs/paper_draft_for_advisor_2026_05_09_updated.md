# 论文初稿（导师讨论升级版）

本文档是在 `paper_draft_for_advisor_2026_05_06.md` 基础上更新的版本。  
旧稿中的单臂笛卡尔 waypoint 实验不删除，作为前期基础验证；新版本把论文主线升级为：

> 工业 SDK 黑盒约束下的双臂协同操作 IK 序列优化方法

英文题目建议：

> Candidate-Graph-Based IK Sequence Optimization for Coordinated Dual-Arm Manipulation under Black-Box Industrial SDK Constraints

方法简称：

> CG-IKSO

## 1. 现在到底发什么

不建议再把论文写成：

```text
单臂点到点插值轨迹规划
```

也不建议写成：

```text
我用了 waypoint + 多 seed IK
```

现在更合适的论文主线是：

```text
在工业 SDK 黑盒 IK 条件下，
把连续双臂 6D waypoint 上的 IK 选解问题，
建模为候选图上的全局序列优化问题。
```

也就是说，创新点不是发明新的 IK 求解器，而是：

> 对连续 6D 位姿序列上的多 IK 候选进行全局选择，提升整条轨迹的连续性、限位安全性和双臂同步性。

这比单独写“多 seed IK”更像论文。

## 2. 当前已经完成了什么

### 2.1 前期单臂实验基础

旧稿中的单臂实验仍然保留，作为方法动机和基础验证。

已经完成：

```text
1. 单臂笛卡尔 waypoint 轨迹生成
2. 单臂逐 waypoint IK 求解
3. 关节限位裕度、关节步长、速度加速度检查
4. dry-run 检查
5. 真机低速执行
6. 关节空间插值 baseline 对比
```

主实验 `photo_far2_820_120_390`：

```text
路径长度: 349.6 mm
waypoint 数: 220
最大 FK 验证误差: 0.4983 mm
最小关节限位裕度: 52.9285 deg
最大关节步长: 0.2431 deg
真机终点反馈误差: 0.0022 deg
```

最有价值的旧实验结论：

```text
关节空间插值最大笛卡尔路径偏差: 24.9183 mm
waypoint IK 最大 FK 验证误差: 0.4983 mm
```

这说明：

> 只控制终点不够，中间路径也需要约束。

这部分可以放在论文动机或 preliminary experiment 里。

### 2.2 现在新增的双臂 6D 候选图实验

现在已经完成了旧稿中缺失的关键部分：

```text
1. 双臂同步 6D waypoint 输入格式
2. 多 seed SDK IK candidate 采集
3. FK 回验和 unique candidate 去重
4. 左右臂候选组合成双臂候选节点
5. 候选图动态规划优化
6. fixed seed / nearest / greedy / proposed DP 对比
7. 真实机器人 SDK IK/FK 候选采集
```

这部分已经从“想法”变成“代码和数据都跑通”。

核心代码：

```text
src/collect_dual_ik_candidates.cpp
scripts/cg_ikso_optimize.py
scripts/plot_cg_ikso_results.py
scripts/make_dual_pose_waypoint_sweep.py
```

## 3. 当前最准确的方法定位

旧稿中说的是：

```text
基于笛卡尔 waypoint 插补与差分逆运动学的轨迹生成方法
```

现在要升级为：

```text
工业 SDK 黑盒约束下的候选图 IK 序列优化方法
```

它属于：

```text
IK-based trajectory generation
candidate selection
dual-arm coordinated trajectory generation
black-box SDK outer-loop optimization
```

它不是：

```text
MPC
MPPI
完整避障规划
动力学最优控制
Diffusion Policy
```

为什么不做 MPC / MPPI：

```text
工业机器人底层控制器不可改，实际能用的是 SDK IK/FK 和 waypoint / moveJ 接口。
MPC/MPPI 需要更底层的连续控制输入或动力学模型，不符合当前工业 SDK 条件。
```

为什么不直接用 MoveIt / OMPL：

```text
MoveIt/OMPL 更适合有完整机器人模型和规划器接入权限的场景。
本文重点是厂家 SDK 黑盒条件下，如何利用 SDK 返回的多个 IK 解提升连续轨迹质量。
```

## 4. 方法主线

整体流程：

```text
已知左右臂连续 6D waypoint
        ↓
每个 waypoint 多 seed 调 SDK IK
        ↓
FK 回验 + 去重
        ↓
左右臂候选组合成双臂候选节点
        ↓
构建分层候选图
        ↓
动态规划选总代价最小 IK 序列
        ↓
输出双臂关节轨迹
```

其中每个双臂节点是：

```text
x_i = [q_L_i, q_R_i]
```

不是分别对左右臂独立做 DP，而是在双臂组合空间里做序列优化。

## 5. 方法细节

### 5.1 同步 6D waypoint

每个 waypoint 包含：

```text
T_L^i = left TCP pose
T_R^i = right TCP pose
```

输入 CSV 格式：

```text
step,s,
left_x,left_y,left_z,left_rx,left_ry,left_rz,
right_x,right_y,right_z,right_rx,right_ry,right_rz
```

位置单位：

```text
mm
```

姿态单位：

```text
rad
```

### 5.2 多 seed IK candidate

对每个 waypoint，分别对左右臂调用 SDK IK：

```text
q = SDK_IK(T, seed)
```

候选 seed 包括：

```text
safe_seed
joint_mid
safe_plus_* perturbation
current
current_plus_* perturbation
```

注意：

```text
current seed 适合从当前真实姿态附近求解；
safe seed 适合人为设计的可解实验区域；
```

今天验证发现：

```text
当前机器人实际 TCP 附近的轨迹，用 current seed 大多只有 1 个 unique IK；
x=600 的人为设计可解区域，multi-seed 可以产生 64 到 81 个双臂组合候选。
```

所以论文主实验暂时使用人为设计的可解 6D waypoint 序列，而不是当前真实姿态附近轨迹。

### 5.3 FK 回验

每个 IK 结果都用 SDK FK 回验：

```text
T_fk = SDK_FK(q)
```

有效候选条件：

```text
position error < 2 mm
rotation error < 2 deg
joint margin > 0
```

### 5.4 去重

不同 seed 可能返回同一个 IK 分支。  
如果两个候选最大关节差小于阈值，则认为重复：

```text
max_j |q_new,j - q_old,j| < 0.1 deg
```

只保留 unique candidate。

### 5.5 双臂组合候选图

每个 waypoint：

```text
C_L^i = {q_L^{i,1}, q_L^{i,2}, ...}
C_R^i = {q_R^{i,1}, q_R^{i,2}, ...}
```

组合：

```text
C_pair^i = C_L^i × C_R^i
```

双臂候选节点：

```text
x_i^m = [q_L^{i,a}, q_R^{i,b}]
```

### 5.6 代价函数

节点代价：

```text
U_i = w_limit * limit_cost + w_pose * pose_error
```

转移代价：

```text
V_i = w_jump * joint_jump + w_sync * sync_error
```

同步误差：

```text
sync_error =
| mean(|q_L^i - q_L^{i-1}|) - mean(|q_R^i - q_R^{i-1}|) |
```

动态规划：

```text
D_i(m) = U_i(m) + min_n [D_{i-1}(n) + V(x_{i-1}^n, x_i^m)]
```

## 6. Baseline 设计

目前四个 baseline 是合理的：

```text
1. fixed_seed
2. nearest
3. greedy
4. proposed_dp
```

解释：

```text
fixed_seed:
  模拟最普通的 SDK 调用方式，每个 waypoint 用固定 seed。

nearest:
  每一步选距离上一点最近的 IK 解，只考虑局部连续性。

greedy:
  每一步选当前局部代价最低的候选，但不看未来。

proposed_dp:
  在整条候选图上找总代价最小路径。
```

## 7. 当前真实实验结果

### 7.1 机器人连接验证

新机器人连接结果：

```text
robot IP: 10.5.5.100
local IP: 10.5.5.194
ping: success
SDK login: ret=0
```

整个候选实验阶段没有执行运动命令，只调用：

```text
login_in
kine_inverse
kine_forward
edg feedback
```

### 7.2 10 waypoint 安全短路径

输入：

```text
examples/dual_pose_waypoints_safe_short.csv
```

结果：

```text
10/10 waypoint 全部可解
pair_unique = 64 到 81
```

DP 对比：

```text
fixed_seed:  total_motion=97.453, cost=118.739
nearest:     total_motion=103.180, cost=124.834
greedy:      total_motion=103.180, cost=124.834
proposed_dp: total_motion=91.761, cost=112.697
```

### 7.3 20 waypoint 主实验路径

当前最适合写进论文的主实验是：

```text
examples/cg_ikso_sweeps/extend_yz_yaw_20wp.csv
```

它是人为设计的可解 6D waypoint 序列，不是当前机器人真实姿态出发的执行轨迹。

路径信息：

```text
N = 20 synchronized 6D waypoints
left x = 600 mm
right x = 600 mm
left y: 360 mm -> 330 mm
right y: -360 mm -> -315 mm
z: 220 mm -> 185 mm
rx: -3.089233 rad -> -3.107233 rad
left rz: 0.872665 rad -> 0.907665 rad
right rz: 2.181662 rad -> 2.146662 rad
```

候选统计：

```text
20/20 waypoint 全部可解
pair_unique = 64 到 81
total dual-arm pair nodes = 1514
```

DP 对比结果：

| Method | Total joint motion (deg) | Max joint jump (deg) | Min margin (deg) | Mean sync error (deg) | Cost |
|---|---:|---:|---:|---:|---:|
| fixed_seed | 84.649 | 1.491 | 41.819 | 0.084 | 124.265 |
| nearest | 88.934 | 1.491 | 41.819 | 0.091 | 128.925 |
| greedy | 88.934 | 1.491 | 41.819 | 0.091 | 128.925 |
| proposed_dp | 80.786 | 1.491 | 41.819 | 0.075 | 120.079 |

结论：

```text
1. multi-seed SDK IK 确实能产生多个有效 IK 候选；
2. 双臂组合候选图可以构建；
3. proposed DP 在总关节运动量和总代价上优于 baseline；
4. 当前路径比较平滑，所以 max jump 和 min margin 差异还不明显。
```

## 8. 当前论文能写到哪一步

现在已经不是“只有单臂位置控制”的状态。

可以写：

```text
1. 前期单臂 waypoint IK 证明中间路径控制有必要；
2. 方法升级为双臂 6D pose waypoint；
3. 多 seed SDK IK 产生候选；
4. FK 回验和去重；
5. 双臂组合候选图；
6. DP 全局序列优化；
7. 真实 SDK 候选数据验证；
8. fixed / nearest / greedy / proposed DP 对比。
```

暂时不能强写：

```text
1. 已完成双臂真实运动执行；
2. 已完成抓取料箱；
3. 已完成碰撞规避；
4. 已完成 manipulability 优化；
5. 已完成物体中心轨迹诱导的协同搬运。
```

这些可以写成后续工作，或者下一阶段补实验。

## 9. 跟老师汇报时怎么说

可以这样说：

> 我前期已经完成了单臂笛卡尔 waypoint 轨迹生成和真机验证，对比关节空间插值 baseline，证明了只控制终点会导致末端中间路径偏离，而 waypoint IK 可以明显降低路径误差。根据老师之前要求，我现在没有继续做位置控制，而是把方法升级成双臂 6D 位姿序列上的 IK 选解问题。

继续说：

> 目前我把工业 SDK 的黑盒 IK 当作候选生成器，对每个 6D waypoint 使用多个 seed 调用 SDK IK，并通过 FK 回验和去重得到多个有效 IK 候选。然后我把左右臂候选组合成 14 维双臂候选节点，构建分层候选图，用动态规划选整条轨迹总代价最小的 IK 序列。

最后说实验：

> 现在真实机器人 SDK 候选采集已经跑通。一个 20 waypoint 的双臂 6D 位姿序列中，每个点有 64 到 81 个双臂候选组合，总候选节点 1514 个。和 fixed seed、nearest、greedy 对比，proposed DP 的总关节运动量和总代价最低。下一步我准备补一条更有挑战性的轨迹，让 IK 分支切换和限位差异更明显；最后再做低速真机执行。

## 10. 现在最该补什么

按优先级：

```text
1. 再设计 2-3 条可解但更有区分度的 6D waypoint 序列。
2. 找一条能让 fixed / nearest / greedy 明显变差的路径。
3. 加入 manipulability 或 sigma_min 指标。
4. 把当前图表整理成论文图。
5. 如果安全条件允许，再做一次低速真机执行。
```

不要优先做：

```text
MPC
MPPI
PDDL
POMDP
Diffusion Policy
复杂在线视觉闭环
完整碰撞规划
```

原因：

```text
这些会扩大论文范围，但不是当前小论文最短路径。
```

## 11. 当前图和数据

主实验输入：

```text
examples/cg_ikso_sweeps/extend_yz_yaw_20wp.csv
```

候选数据：

```text
results/cg_ikso_sweep_extend_yz_yaw_20wp_candidates.csv
results/cg_ikso_sweep_extend_yz_yaw_20wp_summary.csv
```

优化结果：

```text
results/cg_ikso_sweep_extend_yz_yaw_20wp/optimized/metrics_summary.csv
```

论文图：

```text
figures/cg_ikso_sweep_extend_yz_yaw_20wp/cg_ikso_metric_comparison.png
figures/cg_ikso_sweep_extend_yz_yaw_20wp/cg_ikso_joint_jump_curves.png
```

安全和真实机器人记录：

```text
REAL_ROBOT_CHECK_2026_05_09.md
```

## 12. 当前判断

当前方向可以继续作为小论文主线。

但要实话实说：

```text
现在已经证明了 candidate availability 和 DP 选解有效；
还没有证明复杂双臂抓取搬运任务中的最终执行效果；
还需要一条更强对比轨迹和最好一组低速真机执行。
```

投稿定位：

```text
国内机器人会议
应用型机器人会议
ICIRA / ROBIO / RCAR 这类应用方向会议
毕业论文方法章节
```

不建议包装成：

```text
通用双臂全局运动规划器
完整抓取系统
MPC 最优控制框架
```

建议包装成：

```text
工业 SDK 黑盒约束下的双臂 IK 候选序列优化方法
```

## 13. 关于前期搬箱子轨迹点

前期搬箱子流程中确实已经有任务阶段点，主要来自：

```text
src/test2.cpp
vision_grasp.cpp
```

典型阶段包括：

```text
position_start
position_target
position_closer
lift up
waist rotate
retract
```

其中 `src/test2.cpp` 里的双臂 TCP 点包括：

```text
position_start:
  left  = (800, 250, 1200, pi/6, pi/3, 0)
  right = (800, -250, 1200, pi/6, pi/3, 5pi/12)

position_target:
  left  = (750, 350, 400, -pi, 0, pi/4)
  right = (750, -350, 400, -pi, 0, 3pi/4)

position_closer:
  left  = (750, 275, 85, -pi, 0, pi/4)
  right = (750, -275, 85, -pi, 0, 3pi/4)
```

我已经把这些点生成了候选 waypoint：

```text
examples/box_task_waypoints/box_task_start_to_target_40wp.csv
examples/box_task_waypoints/box_task_target_to_closer_30wp.csv
```

并只做了 IK/FK 验证，没有执行运动。

验证结果：

```text
box_task_start_to_target_40wp:
  right arm 全程基本不可解
  left arm 只有中间少数点可解
  pair_unique 全程为 0

box_task_target_to_closer_30wp:
  left/right 全程不可解
  pair_unique 全程为 0
```

解释：

```text
这些旧点位不能直接作为当前新机器人/当前 SDK 配置下的论文主实验轨迹。
原因可能包括机器人换台、工具坐标/TCP不同、外部轴高度未纳入、旧程序使用 multi_movl 和外部轴联动而当前候选采集只验证双臂 TCP。
```

但这些点仍然有价值。论文实验不应该照搬旧数值，而应该保留旧流程的任务结构：

```text
1. pre-grasp / approach
2. grasp / insert
3. close / lift
4. retract
```

下一步应在当前已验证可解的双臂 6D 区域中，重建一个“搬箱子风格”的同步 6D waypoint 序列，而不是直接使用旧 `src/test2.cpp` 的数值。

## 14. 从最优解到真实运动的当前状态

现在已经补了双臂 selected sequence 执行器：

```text
src/execute_dual_selected_sequence.cpp
build/execute_dual_selected_sequence
```

它的设计原则：

```text
默认 dry-run，不运动；
只有最后加 EXECUTE 才会发送运动；
执行前必须检查当前双臂关节与 CSV 第一行起点一致；
如果当前机器人不在起点，拒绝执行。
```

对当前主实验轨迹做 dry-run：

```bash
./build/execute_dual_selected_sequence \
  results/cg_ikso_sweep_extend_yz_yaw_20wp/optimized/proposed_dp_selected_sequence.csv \
  10.5.5.100 10.5.5.194 1.0 2.0
```

结果：

```text
loaded selected sequence: points=20
max adjacent joint step=1.491185 deg
current vs CSV first point max diff:
  left = 225.873974 deg
  right = 231.537059 deg
DRY-RUN/EXECUTE拒绝：当前机器人不在selected sequence起点。
```

解释：

```text
CG-IKSO 已经能从给定 6D waypoint 生成 proposed DP 最优关节序列；
但当前机器人不在该轨迹起点，所以不能直接执行；
要真实运动，必须先安全进入轨迹起点，或使用当前实际姿态重新生成一条可执行轨迹。
```

因此后续真机执行有两条路线：

```text
路线 A:
  先安全移动机器人到 selected sequence 起点；
  再执行 proposed DP 轨迹。

路线 B:
  使用当前真实 TCP 位姿作为起点；
  重新生成一条当前姿态附近可解且有多候选的 6D waypoint；
  再跑 CG-IKSO 并执行。
```

当前更安全的是路线 B，但当前姿态附近多候选不明显；论文候选实验更适合路线 A 或重新选择可达的实验起点。
