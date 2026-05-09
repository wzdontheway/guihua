# 工业机器人厂家 SDK 仅开放黑盒 IK 接口条件下的双臂协同操作 IK 序列优化方法

英文题目建议：

> Candidate-Graph-Based IK Sequence Optimization for Coordinated Dual-Arm Manipulation under Black-Box Industrial SDK Constraints

方法简称：

> CG-IKSO: Candidate-Graph-based Inverse Kinematics Sequence Optimization

## 摘要

工业双臂机器人在抓取、搬运和装配任务中通常需要沿连续的 6D 末端位姿序列运动。然而，在实际工业控制器中，用户往往只能通过厂家 SDK 调用黑盒逆运动学接口和 waypoint 运动接口，难以直接修改底层 IK 求解器或控制器。对于冗余双臂系统，同一末端位姿可能对应多个关节构型，不同 seed 调用 SDK IK 可能得到不同解；如果逐点独立选择 IK 解，容易造成关节序列不连续、接近关节限位或左右臂运动不同步。针对该问题，本文提出一种面向厂家 SDK 黑盒 IK 接口的双臂候选图 IK 序列优化方法。首先，将双臂任务离散为同步 6D 位姿 waypoint；然后，对每个 waypoint 使用多 seed 调用 SDK IK，并通过 FK 回验和去重获得有效候选解；随后，将左右臂候选组合为双臂 14 维候选节点，构建分层候选图；最后，利用动态规划在整条位姿序列上选择总代价最小的 IK 序列。代价函数综合考虑关节跳变、总关节运动、关节限位裕度、位姿误差和双臂同步误差。真实工业双臂机器人上的候选采集实验表明，多 seed SDK IK 能够为连续 6D waypoint 提供稳定的多候选解；在 20 个同步 6D waypoint、1514 个双臂候选节点的实验中，本文方法相比 fixed seed、nearest 和 greedy baseline 获得更低的总关节运动量和优化代价。该方法不依赖修改工业 SDK 内部 IK 求解器，适合作为工业双臂系统外层轻量级轨迹生成模块。

关键词：

```text
双臂机器人；逆运动学；冗余机械臂；候选图；动态规划；工业 SDK；轨迹生成
```

## 1 引言

双臂机器人能够在抓取、搬运、装配、焊接和检测等任务中提供比单臂系统更高的操作能力。与单臂机器人相比，双臂系统具有更高自由度和更复杂的协调关系。一方面，左右臂末端需要满足各自的 6D 位姿约束；另一方面，系统还需要保持关节运动连续、远离关节限位、避免奇异风险，并尽可能保证左右臂运动同步。

在实际工业系统中，双臂机器人往往由厂家控制器和 SDK 封装。用户可以调用正运动学、逆运动学和基础运动接口，但不能直接修改底层 IK 求解器或控制器内部轨迹规划逻辑。这类黑盒 SDK 条件使得很多通用优化控制方法难以直接部署。工业控制器通常提供 moveJ、moveL 或 waypoint motion primitives，外层算法必须在这些接口之上生成可执行的关节序列。

对于 7 自由度机械臂执行 6D 位姿任务，系统存在 1 个冗余自由度；对于双 7 自由度机械臂，整体存在 2 个冗余自由度。这种冗余性使得同一末端位姿可能对应多个关节构型。工业 SDK 的 IK 接口通常允许输入 seed，因此不同 seed 可能返回不同 IK 解。若对每个 waypoint 独立调用 IK 并直接采用返回结果，整个轨迹可能出现 IK 分支切换，造成关节跳变、限位裕度下降或左右臂运动不同步。

本文的核心思想是：不试图替换工业 SDK 内部 IK 求解器，而是在 SDK 外层构建候选图优化模块。对于连续 6D waypoint 序列，先利用多 seed SDK IK 生成候选解，再将整条轨迹上的选解问题建模为分层候选图上的全局路径搜索问题。这样可以将“单点 IK 调用问题”转化为“连续 6D 位姿序列上的候选解全局选择问题”。

本文贡献如下：

1. 提出一种面向工业 SDK 黑盒条件的双臂候选图 IK 序列优化框架，不需要修改底层 IK 或控制器。
2. 将左右臂 IK 候选组合为双臂 14 维候选节点，在双臂组合候选图上进行全局动态规划，而不是分别对左右臂独立选解。
3. 构建包含 fixed seed、nearest、greedy 和 proposed DP 的对比框架，使用关节跳变、总关节运动、限位裕度、位姿误差和同步误差评价轨迹质量。
4. 在真实工业双臂机器人上完成 SDK IK/FK 候选采集，验证多 seed SDK IK 能够产生多个有效 IK 候选，并完成真实候选数据上的离线序列优化对比。

## 2 相关工作

双臂运动规划仍是机器人领域的活跃方向。近期工作仍然关注双臂任务顺序、轨迹生成、无碰撞规划和工业 pick-and-place 效率优化。多臂 pick-and-place 研究强调任务执行时间和轨迹协调的重要性，说明双臂协同规划不是过时问题。

冗余机械臂 IK 优化也是持续研究问题。2024 和 2025 年的相关研究仍在讨论冗余系统中的关节限位、不等式约束、奇异性和 manipulability 优化。移动双臂机器人研究进一步指出，高自由度系统在执行任务时会遇到运动学奇异、关节物理限制和轨迹跟踪问题，并通过 QP 或 manipulability optimization 改善轨迹质量。

工业机器人系统还受到控制器接口限制。双工业机器人相对轨迹跟踪研究指出，工业机器人通常通过 waypoint motion primitives 编程，实际轨迹受 waypoint、运动 primitive 和机器人构型影响。因此，在工业控制器外层进行 waypoint 和关节序列优化具有实际意义。

与上述工作相比，本文不提出新的通用 IK 求解器，也不依赖完整动力学模型或可修改控制器。本文关注更具体的工程场景：在工业 SDK 黑盒 IK 条件下，如何利用 SDK 可返回的多 IK 候选，为连续双臂 6D 位姿序列选择一条整体质量更好的关节轨迹。

相关文献可引用方向：

```text
Zhang, 2025, mobile dual-arm manipulability optimization and QP framework.
Tang et al., 2024, ETA-IK for execution-time-aware IK in dual-arm systems.
He et al., 2024, dual industrial robot relative motion tracking under waypoint motion primitives.
Wittmann et al., 2024, centralized vs decoupled dual-arm planning with path quality.
Zhang et al., 2024, real-time optimized IK of redundant robots under inequality constraints.
```

## 3 问题定义

考虑双 7 自由度工业机械臂。左臂和右臂关节角分别为：

```text
q_L ∈ R^7
q_R ∈ R^7
```

双臂组合关节向量为：

```text
x = [q_L, q_R] ∈ R^14
```

给定一条同步双臂 6D 位姿 waypoint 序列：

```text
{T_L^i, T_R^i}, i = 1, ..., N
```

其中 `T_L^i` 和 `T_R^i` 分别表示第 `i` 个 waypoint 的左臂和右臂 TCP 目标位姿。

工业 SDK 提供黑盒 IK 接口：

```text
q = IK_SDK(T, q_seed)
```

以及 FK 回验接口：

```text
T_fk = FK_SDK(q)
```

本文目标是在不修改 SDK 内部 IK 的前提下，为整条 waypoint 序列选择一组双臂关节序列：

```text
X* = {x_1*, x_2*, ..., x_N*}
```

使其同时满足：

```text
1. 每个 waypoint 的 FK 位姿误差满足阈值；
2. 相邻 waypoint 之间关节跳变尽可能小；
3. 总关节运动量尽可能小；
4. 关节尽量远离限位；
5. 左右臂相邻运动幅度尽可能同步。
```

## 4 方法

### 4.1 同步 6D 位姿 waypoint 生成

本文首先将任务空间轨迹离散为同步 6D waypoint 序列。位置部分采用线性插值：

```text
p_i = (1 - s_i) p_start + s_i p_goal
```

其中：

```text
s_i = i / (N - 1)
```

姿态部分建议采用四元数球面插值。当前实验中，为适配 SDK 的 RPY 输入格式并保持小角度变化，采用小范围 RPY 线性插值。左右臂共享同一个插值参数 `s_i`，从而保证 waypoint 层面的同步。

### 4.2 多 seed SDK IK 候选生成

对每个 waypoint，本文使用多个 seed 调用 SDK IK：

```text
C_L^i = {q_L^{i,1}, q_L^{i,2}, ..., q_L^{i,K_L}}
C_R^i = {q_R^{i,1}, q_R^{i,2}, ..., q_R^{i,K_R}}
```

seed 包括：

```text
safe_seed
joint_mid
safe_plus_* perturbation seeds
current
current_plus_* perturbation seeds
```

每个 IK 解必须经过 FK 回验：

```text
e_pos = ||p_fk - p_target||
e_rot = ||rpy_fk - rpy_target||
```

当前实现中有效候选阈值为：

```text
position error < 2 mm
rotation error < 2 deg
joint margin > 0
```

不同 seed 可能返回同一个 IK 分支，因此还需要去重。当前实现使用最大关节差阈值判断唯一解：

```text
max_j |q_new,j - q_old,j| > 0.1 deg
```

满足该条件才认为是新的 unique IK candidate。

### 4.3 双臂组合候选图

每个 waypoint 的左臂候选和右臂候选进行笛卡尔积组合：

```text
C_pair^i = C_L^i × C_R^i
```

每个双臂组合节点定义为：

```text
x_i^m = [q_L^{i,a}, q_R^{i,b}]
```

其中 `m` 表示第 `i` 层中的一个候选组合。这样构建出的图是一个分层候选图：

```text
Layer i: 所有满足第 i 个 waypoint 的双臂候选构型
Edge:    从第 i-1 层候选转移到第 i 层候选
```

这个建模是本文方法的核心。它避免了分别对左右臂独立做 IK 选解，而是在双臂组合构型空间中进行整体优化。

### 4.4 代价函数

节点代价 `U_i(m)` 用于评价当前候选本身质量：

```text
U_i(m) =
w_limit * limit_cost(x_i^m)
+ w_pose * pose_error(x_i^m)
```

其中关节限位代价定义为：

```text
limit_cost(q) = 1 / (min_margin(q) + ε)
```

转移代价 `V(x_{i-1}, x_i)` 用于评价相邻 waypoint 之间的连续性和同步性：

```text
V(x_{i-1}, x_i) =
w_jump * ||x_i - x_{i-1}||_1
+ w_sync * sync_cost(x_{i-1}, x_i)
```

同步误差定义为左右臂相邻运动幅度的差：

```text
sync_cost =
| mean(|q_L^i - q_L^{i-1}|) - mean(|q_R^i - q_R^{i-1}|) |
```

### 4.5 动态规划求解

在候选图上使用动态规划求解总代价最小路径。递推公式为：

```text
D_i(m) = U_i(m) + min_n [D_{i-1}(n) + V(x_{i-1}^n, x_i^m)]
```

初始化：

```text
D_1(m) = U_1(m)
```

最后从第 `N` 层选择总代价最小的节点，并通过 parent 指针回溯得到完整最优序列：

```text
X* = {x_1*, x_2*, ..., x_N*}
```

## 5 对比方法

本文设置四种方法进行对比。

`Fixed seed`

每个 waypoint 优先选择同一个 seed 的 IK 结果。该方法模拟直接固定 seed 调 SDK IK 的常见用法。

`Nearest`

从第二个 waypoint 开始，每一步选择距离上一点关节构型最近的候选：

```text
q_i = argmin ||q_i^k - q_{i-1}||
```

`Greedy`

每个 waypoint 选择当前局部代价最小的候选，考虑关节跳变、限位、位姿误差和同步误差，但不考虑未来 waypoint。

`Proposed DP`

在整条候选图上进行全局动态规划，选择总代价最小的双臂 IK 序列。

## 6 实验设计

### 6.1 实验平台

实验平台为双 7 自由度工业机械臂系统，控制器通过 JAKA SDK 访问。本文当前实验只调用：

```text
login_in
kine_inverse
kine_forward
edg feedback
```

除历史单臂验证外，本文当前双臂候选图实验主要进行 IK/FK 候选采集、离线序列优化和真机 dry-run 安全检查。dry-run 只检查当前关节是否与所选序列起点一致，不发送运动命令。

### 6.2 实验任务

为了验证方法有效性，本文构造同步双臂 6D waypoint 序列。当前包含两类实验。

第一类是候选图方法验证实验，使用：

```text
examples/cg_ikso_sweeps/extend_yz_yaw_20wp.csv
```

该序列包含：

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

该路径不是当前机器人实际起点到终点的执行轨迹，而是用于验证 SDK IK 多候选性和候选图优化效果的可解 6D waypoint 序列。

第二类是当前机器人实际姿态起点实验，使用：

```text
examples/current_pose_local_search/local_yz_small_20wp.csv
```

该序列以当前机器人实际 FK 位姿作为起点：

```text
left_start  = (746.465, 475.170, 1041.757, -1.400, 0.649, -1.333)
right_start = (761.480, -363.106, 1111.939, 1.471, 1.019, 1.537)
N = 20 synchronized 6D waypoints
left delta  = (-20, -25, -25, -0.010, -0.010, 0.020)
right delta = (-20, 25, -25, -0.010, 0.010, -0.020)
```

该实验的意义是验证：在不手动移动到预设起点的情况下，方法可以从真实机器人当前姿态出发生成一条附近可解的 6D waypoint 序列，并得到可进行真机 dry-run 的关节轨迹。

### 6.3 评价指标

评价指标包括：

```text
unique IK candidates per waypoint
pair_unique = left_unique × right_unique
total_joint_motion_l1_deg
max_joint_jump_inf_deg
min_joint_margin_deg
mean_pose_pos_err_mm
max_pose_pos_err_mm
mean_sync_error_deg
max_sync_error_deg
objective_cost
planning_time_ms
```

## 7 实验结果

### 7.1 多 seed IK 候选有效性

在 `extend_yz_yaw_20wp` 实验中，20 个 waypoint 全部获得有效双臂候选组合。每个 waypoint 的双臂候选数如下：

```text
pair_unique range: 64 to 81
total pair nodes: 1514
```

这说明在当前工业 SDK 条件下，不同 seed 确实可以产生多个有效且不同的 IK 解，候选图优化具有实际基础。

### 7.2 序列优化结果

真实 SDK 候选数据上的对比结果如下：

| Method | Total joint motion (deg) | Max joint jump (deg) | Min margin (deg) | Mean sync error (deg) | Objective cost |
|---|---:|---:|---:|---:|---:|
| Fixed seed | 84.649 | 1.491 | 41.819 | 0.084 | 124.265 |
| Nearest | 88.934 | 1.491 | 41.819 | 0.091 | 128.925 |
| Greedy | 88.934 | 1.491 | 41.819 | 0.091 | 128.925 |
| Proposed DP | 80.786 | 1.491 | 41.819 | 0.075 | 120.079 |

结果表明，本文方法在该实验中获得最低总关节运动量和最低总代价。相比 fixed seed，Proposed DP 的总关节运动量降低约：

```text
(84.649 - 80.786) / 84.649 = 4.56%
```

相比 nearest 和 greedy，Proposed DP 的总关节运动量降低约：

```text
(88.934 - 80.786) / 88.934 = 9.16%
```

同步误差也有所降低：

```text
Fixed seed: 0.084 deg
Nearest/Greedy: 0.091 deg
Proposed DP: 0.075 deg
```

### 7.3 当前姿态起点实验

在 `local_yz_small_20wp` 实验中，20 个 waypoint 全部获得有效双臂候选组合。候选采集结果如下：

```text
valid dual-arm waypoints: 20 / 20
pair_unique range: 196 to 225
total pair nodes before start constraint: 4366
total pair nodes after forcing current start: 4142
```

为保证所选轨迹可以从当前机器人状态开始执行，本文在优化时加入起点约束：

```text
first node = current/current SDK IK candidate
```

也就是说，候选图第一层只保留左右臂都由当前关节 seed 得到的 IK 解；后续 waypoint 仍允许从多 seed 候选中进行全局选择。该处理避免了离线优化选择另一个 IK 分支作为第一点，导致轨迹无法直接接上当前机器人姿态。

真实 SDK 候选数据上的对比结果如下：

| Method | Total joint motion (deg) | Max joint jump (deg) | Min margin (deg) | Mean sync error (deg) | Objective cost |
|---|---:|---:|---:|---:|---:|
| Fixed seed | 171.841 | 3.131 | 36.819 | 0.274 | 230.658 |
| Nearest | 158.189 | 2.138 | 36.819 | 0.173 | 207.125 |
| Greedy | 158.189 | 2.138 | 36.819 | 0.173 | 207.125 |
| Proposed DP | 155.894 | 2.138 | 36.672 | 0.190 | 206.536 |

该结果表明，在必须从当前机器人实际关节状态开始的约束下，Proposed DP 仍然获得最低总关节运动量和最低总代价。相比 fixed seed，总关节运动量降低约：

```text
(171.841 - 155.894) / 171.841 = 9.28%
```

相比 nearest/greedy，总关节运动量降低约：

```text
(158.189 - 155.894) / 158.189 = 1.45%
```

该实验还完成了真机 dry-run 安全检查：

```text
selected sequence points: 20
max adjacent joint step: 2.138015 deg
current vs CSV first point max diff:
  left  = 0.001058 deg
  right = 0.001076 deg
result: dry-run passed, no motion command sent
```

这说明所选序列已经满足“当前机器人状态可以接上轨迹起点”的基本执行条件。后续若要真机运动，只需要在安全确认后使用同一执行程序加 `EXECUTE` 参数低速下发。

### 7.4 结果分析

当前实验说明：

```text
1. 多 seed SDK IK 能提供足够候选；
2. 双臂组合候选图可以构建；
3. DP 能在真实 SDK 候选数据上选择总代价更低的关节序列；
4. 当前路径较平滑，因此 max joint jump 和 min margin 差异不明显；
5. 当前姿态起点实验说明方法不仅能离线选解，也能生成与真实当前关节状态连续的可 dry-run 序列。
```

这意味着当前结果已经可以支撑论文方法可行性，但为了增强论文说服力，还需要补充更具挑战性的轨迹，使 fixed seed 或 greedy 更容易出现分支切换、限位靠近或同步性下降。

## 8 讨论

### 8.1 为什么不是 MPC 或 MPPI

MPC 和 MPPI 适合处理动态系统、在线约束和控制输入优化，但本文面对的是工业 SDK 黑盒 IK 和 waypoint motion primitive 约束。底层控制器不可修改，用户无法直接下发连续力矩或速度控制律。因此，本文选择在 SDK 外层进行轻量级候选图优化，更符合工业机器人实际部署条件。

### 8.2 为什么不是 MoveIt 或 OMPL

MoveIt 和 OMPL 更适合完整机器人模型、碰撞环境和可配置规划器场景。本文的工程约束是厂家 SDK 已经封装 IK 和控制器，实际可用接口是 IK/FK 与基础运动 primitive。因此，本文不替换 SDK，而是复用 SDK 作为黑盒候选生成器，在外层提升连续 waypoint 序列的选解质量。

### 8.3 当前局限

当前版本还有以下局限：

```text
1. 尚未加入显式碰撞检测；
2. singularity/manipulability 尚未纳入真实实验指标；
3. 当前双臂结果已经完成候选级、离线优化和 dry-run 起点一致性验证；
4. 尚未完成双臂 selected trajectory 的真实低速运动执行；
5. 当前主实验轨迹较平滑，DP 优势还不够强。
```

这些局限可以作为后续工作，也可以在投稿前继续补实验。

## 9 结论

本文提出一种面向厂家 SDK 黑盒 IK 接口的双臂候选图 IK 序列优化方法。该方法利用多 seed 调用工业 SDK IK 生成候选解，通过 FK 回验和去重构建有效候选集，并将左右臂候选组合为双臂 14 维候选节点，在分层候选图上使用动态规划选择整条 6D waypoint 序列的最优 IK 解。真实工业双臂机器人上的候选采集实验表明，连续 waypoint 上可以获得稳定的多 IK 候选；在候选图方法验证实验中，本文方法相比 fixed seed、nearest 和 greedy baseline 获得更低的总关节运动量和总代价；在当前姿态起点实验中，本文方法生成的序列通过真机 dry-run 起点一致性检查。该方法不依赖修改工业 SDK 内部控制器，适合作为工业双臂机器人外层轨迹生成和 IK 选解模块。

## 10 下一步实验

为了把论文补完整，下一步按以下顺序做：

```text
1. 继续设计 2-3 条全程可解的 6D waypoint 序列。
2. 至少找到 1 条能让 fixed/nearest/greedy 与 DP 差距更明显的序列。
3. 加入 current seed、safe seed、large perturbation seed 的候选统计表。
4. 补充 manipulability 或 sigma_min 指标。
5. 对 `local_yz_small_20wp` 这条已通过 dry-run 的序列，在人工确认安全后做低速真机执行。
```

不要优先做：

```text
MPC
MPPI
diffusion policy
复杂碰撞检测
视觉在线闭环
```

这些会扩大范围，影响小论文收敛。

## 参考文献草稿

1. Yang Zhang, A Coordinated Planning and Control Framework for Mobile Dual-arm Robots with Manipulability Optimization and Force Tracking, Journal of Intelligent & Robotic Systems, 2025. https://link.springer.com/article/10.1007/s10846-025-02247-y
2. Yucheng Tang et al., ETA-IK: Execution-Time-Aware Inverse Kinematics for Dual-Arm Systems, arXiv, 2024. https://arxiv.org/abs/2411.14381
3. Honglu He et al., Fast and Accurate Relative Motion Tracking for Dual Industrial Robots, 2024. https://www.researchgate.net/publication/384493826_Fast_and_Accurate_Relative_Motion_Tracking_for_Dual_Industrial_Robots
4. Jonas Wittmann et al., Centralized vs. Decoupled Dual-arm Planning Taking into Account Path Quality, Journal of Intelligent & Robotic Systems, 2024. https://link.springer.com/article/10.1007/s10846-024-02175-3
5. Linlin Zhang et al., Real-time optimized inverse kinematics of redundant robots under inequality constraints, Scientific Reports, 2024. https://www.nature.com/articles/s41598-024-81174-8
6. Zhe Dong et al., Dual-Arm Obstacle Avoidance Motion Planning Based on Improved RRT Algorithm, Machines, 2024. https://www.mdpi.com/2075-1702/12/7/472
7. Ronghua Liu and Feng Pan, A Multi-Objective Trajectory Planning Method of the Dual-Arm Robot for Cabin Docking Based on the Modified Cuckoo Search Algorithm, Machines, 2024. https://www.mdpi.com/2075-1702/12/1/64
8. X. Liu et al., Dual-arm cooperative manipulation under joint limit constraints, Robotics and Autonomous Systems, 2018. https://www.sciencedirect.com/science/article/pii/S0921889017300672

## 附录：当前代码与数据

核心代码：

```text
src/collect_dual_ik_candidates.cpp
src/execute_dual_selected_sequence.cpp
scripts/cg_ikso_optimize.py
scripts/plot_cg_ikso_results.py
scripts/make_dual_pose_waypoint_sweep.py
scripts/make_current_pose_local_search.py
```

主实验输入：

```text
examples/cg_ikso_sweeps/extend_yz_yaw_20wp.csv
examples/current_pose_local_search/local_yz_small_20wp.csv
```

主实验输出：

```text
results/cg_ikso_sweep_extend_yz_yaw_20wp_candidates.csv
results/cg_ikso_sweep_extend_yz_yaw_20wp_summary.csv
results/cg_ikso_sweep_extend_yz_yaw_20wp/optimized/metrics_summary.csv
results/current_local_yz_small_20wp_candidates.csv
results/current_local_yz_small_20wp_summary.csv
results/current_local_yz_small_20wp/optimized_start_current/metrics_summary.csv
```

主实验图：

```text
figures/cg_ikso_sweep_extend_yz_yaw_20wp/cg_ikso_metric_comparison.png
figures/cg_ikso_sweep_extend_yz_yaw_20wp/cg_ikso_joint_jump_curves.png
figures/current_local_yz_small_20wp_start_current/cg_ikso_metric_comparison.png
figures/current_local_yz_small_20wp_start_current/cg_ikso_joint_jump_curves.png
```
