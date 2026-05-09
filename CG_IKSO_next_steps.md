# CG-IKSO Next Steps

## Current paper direction

The paper direction is now:

> Candidate-Graph-based IK Sequence Optimization under black-box industrial SDK constraints.

The first required experiment is not robot motion. It is candidate validation:

> Do different SDK IK seeds produce enough valid and unique IK solutions for a 6D dual-arm pose waypoint sequence?

If this is false, the candidate-graph method has no basis. If this is true, the next step is dynamic programming sequence optimization.

## Tool added

Executable:

```bash
build/collect_dual_ik_candidates
```

Source:

```text
src/collect_dual_ik_candidates.cpp
```

It only calls:

```text
robot.kine_inverse(...)
robot.kine_forward(...)
```

It does not send motion commands.

## Input CSV format

Example:

```text
examples/dual_pose_waypoints_example.csv
```

Columns:

```text
step,s,
left_x,left_y,left_z,left_rx,left_ry,left_rz,
right_x,right_y,right_z,right_rx,right_ry,right_rz
```

Units:

```text
position: mm
rotation: rad
```

## Run command

Only run this when connected to the robot network.

```bash
cd /home/rx01268/jaka_ws/KARGO_Bimanual

./build/collect_dual_ik_candidates \
  examples/dual_pose_waypoints_example.csv \
  results/cg_ikso_candidates.csv \
  results/cg_ikso_candidate_summary.csv \
  10.5.5.100
```

If the command is run from Codex and sandbox networking blocks the SDK socket, run it with escalation.

## Outputs

Candidate CSV:

```text
results/cg_ikso_candidates.csv
```

Contains one row per seed attempt:

```text
step,arm,seed_name,ik_ret,fk_ret,valid,unique,
fk_pos_err_mm,fk_rot_err_rad,min_margin_deg,seed_delta_max_deg,
seed_q1_deg...seed_q7_deg,
q1_deg...q7_deg
```

Summary CSV:

```text
results/cg_ikso_candidate_summary.csv
```

Contains:

```text
step,left_valid,left_unique,right_valid,right_unique,pair_unique
```

## Decision rule

Continue to DP sequence optimization if most waypoints have:

```text
left_unique >= 2
right_unique >= 2
pair_unique >= 4
```

Stronger evidence:

```text
left_unique >= 3
right_unique >= 3
pair_unique >= 9
```

If most waypoints have only one unique IK solution, then multi-seed SDK IK does not provide enough candidates and the paper direction must be adjusted.

## Next implementation after candidate validation

The offline optimizer has been implemented:

```text
scripts/cg_ikso_optimize.py
scripts/make_mock_cg_ikso_candidates.py
scripts/plot_cg_ikso_results.py
```

Detailed notes:

```text
CG_IKSO_OFFLINE_FRAMEWORK.md
```

Next real-robot step:

1. Collect real SDK IK candidates with `build/collect_dual_ik_candidates`.
2. Run `scripts/cg_ikso_optimize.py` on the real candidate CSV.
3. Plot comparison figures with `scripts/plot_cg_ikso_results.py`.
4. Check whether proposed DP beats fixed / nearest / greedy on real data.
5. Only then execute the selected trajectory on the real dual-arm robot at low speed.
