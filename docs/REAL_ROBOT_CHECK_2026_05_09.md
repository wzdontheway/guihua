# Real Robot Check 2026-05-09

## Safety note

No robot motion command was executed.

This check only used:

```text
ping
login_in
kine_inverse
kine_forward
offline Python optimization
```

No `EXECUTE` command was used.

## Network

Local machine IP:

```text
10.5.5.194/24
```

Robot controller:

```text
10.5.5.100
```

Ping result:

```text
2 packets transmitted, 2 received, 0% packet loss
```

SDK login:

```text
login ret=0
```

## First candidate check

Input:

```text
examples/dual_pose_waypoints_example.csv
```

Command:

```bash
./build/collect_dual_ik_candidates \
  examples/dual_pose_waypoints_example.csv \
  results/cg_ikso_real_candidates.csv \
  results/cg_ikso_real_candidate_summary.csv \
  10.5.5.100
```

Result:

```text
step,left_valid,left_unique,right_valid,right_unique,pair_unique
1,8,8,9,8,64
2,9,9,9,8,72
3,0,0,0,0,0
4,0,0,0,0,0
5,0,0,0,0,0
```

Interpretation:

```text
Connection is OK.
SDK IK/FK works.
The original example waypoint sequence becomes infeasible from step 3.
This is likely caused by the waypoint pose being outside the reachable / configured TCP-base workspace for this robot.
```

## Safe short waypoint check

To avoid motion and avoid infeasible target poses, a shorter waypoint file was created from the already feasible region:

```text
examples/dual_pose_waypoints_safe_short.csv
```

Command:

```bash
./build/collect_dual_ik_candidates \
  examples/dual_pose_waypoints_safe_short.csv \
  results/cg_ikso_real_safe_short_candidates.csv \
  results/cg_ikso_real_safe_short_summary.csv \
  10.5.5.100
```

Result:

```text
step,left_valid,left_unique,right_valid,right_unique,pair_unique
1,8,8,9,8,64
2,9,9,9,9,81
3,8,8,9,9,72
4,9,9,9,9,81
5,9,9,9,8,72
6,9,9,9,8,72
7,9,9,9,9,81
8,9,9,9,9,81
9,9,9,9,8,72
10,9,9,9,8,72
```

Interpretation:

```text
Multi-seed SDK IK is valid on this robot.
Every safe-short waypoint has many unique left/right IK candidates.
This supports the candidate-graph IK sequence optimization paper direction.
```

## Offline DP comparison on real SDK candidates

Command:

```bash
python3 scripts/cg_ikso_optimize.py \
  --candidates results/cg_ikso_real_safe_short_candidates.csv \
  --out-dir results/cg_ikso_real_safe_short/optimized
```

Output:

```text
loaded 10 waypoint layers, 748 dual-arm pair nodes

fixed_seed:
  total_motion = 97.453 deg
  max_jump     = 3.106 deg
  min_margin   = 40.911 deg
  sync_mean    = 0.114 deg
  cost         = 118.739

nearest:
  total_motion = 103.180 deg
  max_jump     = 3.106 deg
  min_margin   = 40.911 deg
  sync_mean    = 0.126 deg
  cost         = 124.834

greedy:
  total_motion = 103.180 deg
  max_jump     = 3.106 deg
  min_margin   = 40.911 deg
  sync_mean    = 0.126 deg
  cost         = 124.834

proposed_dp:
  total_motion = 91.761 deg
  max_jump     = 3.106 deg
  min_margin   = 40.911 deg
  sync_mean    = 0.101 deg
  cost         = 112.697
```

Interpretation:

```text
The proposed DP method gives the lowest total joint motion and lowest objective cost on real SDK IK candidates.
This is a valid first real-robot candidate-level result.
However, the path is short and easy, so the advantage is still modest.
Need a longer and more challenging feasible 6D waypoint sequence next.
```

## Generated figures

```text
figures/cg_ikso_real_safe_short/cg_ikso_metric_comparison.png
figures/cg_ikso_real_safe_short/cg_ikso_joint_jump_curves.png
```

## Next step

Do not execute robot motion yet.

Next experiment should generate a longer feasible 6D waypoint sequence:

```text
1. Stay near the feasible region around the safe-short path.
2. Extend distance gradually.
3. Add moderate orientation change.
4. Keep z high enough to avoid unreachable low poses.
5. Re-run candidate collection.
6. Re-run DP comparison.
```

Only after candidate collection and DP results are stable should dry-run / motion execution be considered.

## Longer feasible 6D waypoint sweep

A sweep generator was added:

```text
scripts/make_dual_pose_waypoint_sweep.py
```

Command:

```bash
python3 scripts/make_dual_pose_waypoint_sweep.py \
  --out-dir examples/cg_ikso_sweeps
```

Generated cases:

```text
examples/cg_ikso_sweeps/extend_yz_20wp.csv
examples/cg_ikso_sweeps/extend_yz_yaw_20wp.csv
examples/cg_ikso_sweeps/extend_xyz_25wp.csv
examples/cg_ikso_sweeps/longer_pose_30wp.csv
```

Validation results:

```text
extend_yz_20wp:
  feasible until step 17
  step 18-20 become infeasible

extend_yz_yaw_20wp:
  all 20 waypoints feasible
  pair_unique = 64 to 81

extend_xyz_25wp:
  feasible until step 13
  step 14-25 become infeasible
```

Best current longer sequence:

```text
examples/cg_ikso_sweeps/extend_yz_yaw_20wp.csv
```

It includes:

```text
20 synchronized 6D pose waypoints
left y:  360 mm -> 330 mm
right y: -360 mm -> -315 mm
z:       220 mm -> 185 mm
rx:      -3.089233 rad -> -3.107233 rad
rz:      small opposite yaw change on left/right arms
```

Candidate collection command:

```bash
./build/collect_dual_ik_candidates \
  examples/cg_ikso_sweeps/extend_yz_yaw_20wp.csv \
  results/cg_ikso_sweep_extend_yz_yaw_20wp_candidates.csv \
  results/cg_ikso_sweep_extend_yz_yaw_20wp_summary.csv \
  10.5.5.100
```

Summary:

```text
20/20 waypoints have valid dual-arm candidate pairs.
Total dual-arm pair nodes: 1514.
```

Offline DP comparison:

```text
fixed_seed:
  total_motion = 84.649 deg
  max_jump     = 1.491 deg
  min_margin   = 41.819 deg
  sync_mean    = 0.084 deg
  cost         = 124.265

nearest:
  total_motion = 88.934 deg
  max_jump     = 1.491 deg
  min_margin   = 41.819 deg
  sync_mean    = 0.091 deg
  cost         = 128.925

greedy:
  total_motion = 88.934 deg
  max_jump     = 1.491 deg
  min_margin   = 41.819 deg
  sync_mean    = 0.091 deg
  cost         = 128.925

proposed_dp:
  total_motion = 80.786 deg
  max_jump     = 1.491 deg
  min_margin   = 41.819 deg
  sync_mean    = 0.075 deg
  cost         = 120.079
```

Generated figures:

```text
figures/cg_ikso_sweep_extend_yz_yaw_20wp/cg_ikso_metric_comparison.png
figures/cg_ikso_sweep_extend_yz_yaw_20wp/cg_ikso_joint_jump_curves.png
```

Interpretation:

```text
This is now a better candidate-level experiment than the 10-waypoint safe-short path.
It is longer, includes 6D pose change, and remains fully feasible.
The DP advantage is still moderate because the path is smooth and not near a severe IK branch switch.
For a stronger paper result, generate another feasible sequence that is longer or closer to a branch-switch/limit region, but only after this one is documented as the safe baseline.
```

## Check of Earlier Box-Task Points

Earlier box-task key points from `src/test2.cpp` were converted into waypoint CSVs:

```text
examples/box_task_waypoints/box_task_start_to_target_40wp.csv
examples/box_task_waypoints/box_task_target_to_closer_30wp.csv
```

Commands:

```bash
./build/collect_dual_ik_candidates \
  examples/box_task_waypoints/box_task_start_to_target_40wp.csv \
  results/box_task_start_to_target_40wp_candidates.csv \
  results/box_task_start_to_target_40wp_summary.csv \
  10.5.5.100

./build/collect_dual_ik_candidates \
  examples/box_task_waypoints/box_task_target_to_closer_30wp.csv \
  results/box_task_target_to_closer_30wp_candidates.csv \
  results/box_task_target_to_closer_30wp_summary.csv \
  10.5.5.100
```

Result:

```text
box_task_start_to_target_40wp:
  pair_unique = 0 for all waypoints

box_task_target_to_closer_30wp:
  pair_unique = 0 for all waypoints
```

Interpretation:

```text
The old box-task numeric poses are not directly valid for the current robot / SDK / TCP configuration.
They should not be used as the paper's main IK candidate experiment without adaptation.
The useful part is the task structure, not the exact old coordinates.
```

## Current-Pose Local 6D Trajectory Experiment

After the robot was changed and manually positioned, the current SDK FK pose was read again:

```text
left_joint_deg  = 83.198999, 40.934999, -112.357998, -49.446999, -77.984999, 21.520000, -79.540999
right_joint_deg = -93.089998, 63.443999, 81.659999, -30.485999, 168.497997, -25.216000, 190.908997

fk_left_pose_sdk  = 746.465215, 475.169800, 1041.756750, -1.400394, 0.648689, -1.333374
fk_right_pose_sdk = 761.479915, -363.105708, 1111.938654, 1.471319, 1.019303, 1.537390
```

A local 6D waypoint sequence was generated from this actual current pose:

```text
examples/current_pose_local_search/local_yz_small_20wp.csv

N = 20 synchronized 6D waypoints
left delta  = (-20, -25, -25, -0.010, -0.010, 0.020)
right delta = (-20, 25, -25, -0.010, 0.010, -0.020)
```

Candidate collection command:

```bash
./build/collect_dual_ik_candidates \
  examples/current_pose_local_search/local_yz_small_20wp.csv \
  results/current_local_yz_small_20wp_candidates.csv \
  results/current_local_yz_small_20wp_summary.csv \
  10.5.5.100 \
  10.5.5.194 \
  USE_CURRENT
```

Candidate collection result:

```text
valid dual-arm waypoints: 20 / 20
pair_unique range: 196 to 225
total pair nodes before start constraint: 4366
```

Optimization command with executable start constraint:

```bash
python3 scripts/cg_ikso_optimize.py \
  --candidates results/current_local_yz_small_20wp_candidates.csv \
  --out-dir results/current_local_yz_small_20wp/optimized_start_current \
  --force-start-current \
  --fixed-seed current
```

Optimization result:

```text
fixed_seed:
  total_motion = 171.841 deg
  max_jump     = 3.131 deg
  min_margin   = 36.819 deg
  sync_mean    = 0.274 deg
  cost         = 230.658

nearest:
  total_motion = 158.189 deg
  max_jump     = 2.138 deg
  min_margin   = 36.819 deg
  sync_mean    = 0.173 deg
  cost         = 207.125

greedy:
  total_motion = 158.189 deg
  max_jump     = 2.138 deg
  min_margin   = 36.819 deg
  sync_mean    = 0.173 deg
  cost         = 207.125

proposed_dp:
  total_motion = 155.894 deg
  max_jump     = 2.138 deg
  min_margin   = 36.672 deg
  sync_mean    = 0.190 deg
  cost         = 206.536
```

Figure generation command:

```bash
python3 scripts/plot_cg_ikso_results.py \
  --result-dir results/current_local_yz_small_20wp/optimized_start_current \
  --out-dir figures/current_local_yz_small_20wp_start_current
```

Generated figures:

```text
figures/current_local_yz_small_20wp_start_current/cg_ikso_metric_comparison.png
figures/current_local_yz_small_20wp_start_current/cg_ikso_joint_jump_curves.png
```

Dry-run command:

```bash
./build/execute_dual_selected_sequence \
  results/current_local_yz_small_20wp/optimized_start_current/proposed_dp_selected_sequence.csv \
  10.5.5.100 \
  10.5.5.194 \
  1.0 \
  2.0
```

Dry-run result:

```text
loaded selected sequence: points=20
max adjacent joint step=2.138015 deg
current vs CSV first point max diff:
  left  = 0.001058 deg
  right = 0.001076 deg
DRY-RUN completed, no motion command sent.
```

Interpretation:

```text
This is the first current-robot-start experiment.
It proves that the framework can read the current robot state, generate a nearby 6D waypoint sequence, collect multi-seed SDK IK candidates, optimize the dual-arm candidate graph, and produce a selected joint sequence whose first point matches the actual robot state.
The robot has not been commanded to move in this check.
The next robot-side step is low-speed EXECUTE only after manual workspace and collision safety confirmation.
```
