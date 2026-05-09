# IK Research Notes

Date: 2026-04-30

## 2026-05-03 Paper Path Decision

Use the conservative paper path:

```text
Position-prioritized differential IK path generation for dual-arm grasping.
```

Do not claim a full QP-IK contribution until a real QP solver and inequality
constraint formulation are implemented. The current contribution should be
framed as a system/application contribution:

```text
1. Commercial SDK 6D black-box IK can fail or choose risky branches in
   dual-arm grasping tasks.
2. Relaxing orientation and solving the position task releases redundant
   null-space DOFs:
   - single arm: 7 - 3 = 4 DOF
   - dual arm: 14 - 6 = 8 DOF
3. The released null-space can be used for joint-limit margin, smoothness,
   singularity avoidance, and later dual-arm collision avoidance.
4. The method only depends on SDK forward kinematics, so it is practical for
   commercial robot systems where analytic models or IK internals are hidden.
```

Implementation route:

```text
Stage 1: single-arm endpoint position IK
Stage 2: single-arm path IK with Cartesian waypoints and safety metrics
Stage 3: dual-arm synchronized position path IK
Stage 4: add collision-distance checks and trajectory scaling
Stage 5: low-speed real robot execution and data logging
```

The new Stage 2 test tool is:

```bash
cd /home/rx01268/jaka_ws/KARGO_Bimanual
cmake --build build --target test_qp_ik_path
./build/test_qp_ik_path 10.5.5.100 0 800 -30 420 120 0.08 build/path_ik_800_-30_420.csv
```

Despite the historical executable name, this tool is now a position-prioritized
path IK verifier, not a full QP solver. It performs:

```text
current q
-> SDK FK current TCP position
-> quintic Cartesian interpolation to target position
-> per-waypoint damped least-squares position IK
-> null-space joint-center / joint-limit bias
-> checks for joint margin, joint jump, velocity, acceleration, and Jacobian
   singular values
-> CSV output for paper figures and tables
```

Important interpretation:

```text
Endpoint IK proves only that a target position has a kinematic joint solution.
Path IK plus per-waypoint checks is needed before claiming the motion from A to
B is feasible. Neither stage alone proves real execution accuracy; that still
requires low-speed robot execution and external/feedback validation.
```

Runtime feedback note:

```text
If the tool prints current joint = 0 0 0 0 0 0 0 and current TCP = (0,0,0),
that is invalid feedback, not a valid robot state. EDG feedback must be
initialized before reading dual-arm joint state.
```

The path verifier now calls:

```text
login_in(robot_ip)
edg_init(true, local_ip)
edg_recv()
edg_get_stat(arm_id, ...)
SDK kine_forward(arm_id, q_feedback) for start TCP verification
```

Use the local IP used by the existing control programs:

```bash
./build/test_qp_ik_path 10.5.5.100 0 600 0 400 150 0.08 build/path_ik_600_0_400.csv 10.5.5.119
```

Correction from 2026-05-03 real test:

```text
The active local robot-network IP on this machine is 10.5.5.200, not
10.5.5.119. With 10.5.5.119, edg_init returns success but EDG joint and pose
feedback stay all-zero. With 10.5.5.200, EDG feedback matches
get_actual_joint_position and reports valid left/right arm pose.
```

Use:

```bash
./build/test_qp_ik_path 10.5.5.100 0 800 0 400 120 0.08 build/path.csv 10.5.5.200
./build/execute_ik_path build/path.csv 10.5.5.100 10.5.5.200 0 3 6
./build/execute_ik_path build/path.csv 10.5.5.100 10.5.5.200 0 3 6 EXECUTE
```

## 2026-05-03 Single-arm Path Execution Results

All motions below used:

```text
arm_id = 0
waypoints = 120 except the initial 800/0/400 check used 150
movej velocity = 3 deg/s
movej acceleration = 6 deg/s^2
local_ip = 10.5.5.200
```

| Exp | Target `(x,y,z)` mm | Waypoints | Plan result | Max pos err mm | Min margin deg | Max joint step deg | Vel warn | Acc warn | Execute result | Final joint err deg |
|---|---:|---:|---|---:|---:|---:|---:|---:|---|---:|
| E00 | `(800, 0, 400)` | 150 | pass | 0.4987 | 50.1123 | 1.0488 | 0 | 0 | pass | 0.0032 |
| E01 | `(780, -80, 420)` | 120 | pass | 0.4941 | 57.3965 | 0.1749 | 0 | 0 | pass | 0.0044 |
| E02 | `(760, 70, 410)` | 120 | pass | 0.4999 | 57.3965 | 0.3709 | 0 | 0 | pass | 0.0044 |
| E03 | `(700, 0, 430)` | 120 | pass | 0.4987 | 76.1662 | 0.1162 | 0 | 0 | pass | 0.0031 |
| E04 | `(800, 0, 400)` return | 120 | pass | 0.4994 | 65.9894 | 0.3005 | 0 | 0 | pass | 0.0030 |

Interpretation:

```text
These results validate the single-arm loop:
current feedback -> path IK CSV -> dry-run safety check -> low-speed movej
execution -> final joint feedback matches CSV endpoint.

They do not yet validate dual-arm synchronization or collision avoidance.
```

Default mode treats velocity/acceleration violations as time-parameterization
warnings and prints a suggested minimum `dt`. Add `STRICT` as the last argument
only when you want the verifier to reject paths that exceed the current
velocity/acceleration limits:

```bash
./build/test_qp_ik_path 10.5.5.100 0 600 0 400 150 0.08 build/path_ik_600_0_400.csv 10.5.5.119 STRICT
```

Reason: a geometric IK path can be valid even when the chosen waypoint timing is
too fast. In that case the correct next step is trajectory scaling / time
parameterization, not rejecting the geometric path itself.

## Current Scope

Current runnable control code: `KARGO_Bimanual/cargo.cpp`.

The current working flow is:

```text
target Cartesian pose
-> SDK kine_inverse with fixed safe_seed
-> SDK kine_forward verification
-> movej / multi_mov_with_ext
```

This is the baseline point-to-point IK pipeline. It is not yet the paper contribution.

The paper-relevant problem should be:

```text
Given the same target pose or target pose sequence, find an IK solution branch
that still reaches the target but has lower risk:
- smaller joint discontinuity
- farther from joint limits
- farther from singular configurations
- later: lower collision risk along interpolated trajectory
```

## Baseline Experiment: Fixed safe_seed IK

Command:

```bash
cd /home/rx01268/jaka_ws/KARGO_Bimanual/build
./ljh
```

Runtime result:

```text
login: 0
edg_init: 0
power_on: 0
enable_robot: 0
enable_ext: 0
step1 motion: 0
step2 motion: 0
step3 motion: 0
step4 skipped, no valid visual target
```

Visual target conversion failed because the transformed grasp points had negative z and were outside workspace. The program therefore used the fixed fallback target poses.

## Baseline IK Table

| Step | Arm | Target pose `(x,y,z,rx,ry,rz)` | safe_seed IK result deg | FK pos err mm | FK rot err rad | Motion return |
|---|---|---|---|---:|---:|---:|
| step2 | left | `(600, 360, 220, -3.08923, 0, 0.872665)` | `(13.4213, -33.3297, 11.8863, -36.871, 82.5729, -49.7724, -62.0417)` | `1.83201e-09` | `2.62956e-12` | `0` |
| step2 | right | `(600, -360, 220, -3.08923, 0, 2.18166)` | `(-14.4151, -31.5585, -9.55109, -38.1382, -83.2429, 49.8104, 66.9905)` | `1.14252e-09` | `1.0876e-12` | `0` |
| step3 | left | `(600, 300, 47, -3.10669, 0, 0.872665)` | `(13.4387, -37.9504, 12.1013, -40.8416, 88.6418, -48.7734, -72.9544)` | `2.20849e-09` | `3.12083e-12` | `0` |
| step3 | right | `(600, -270, 47, -3.10669, 0, 2.18166)` | `(-13.9487, -38.5256, -9.09575, -44.3007, -93.624, 50.0983, 83.8276)` | `6.08997e-10` | `5.16526e-13` | `0` |

## What This Proves

This proves only:

```text
1. The fixed target poses are solvable by the SDK IK with the current safe_seed.
2. The SDK FK check agrees with the IK result.
3. The SDK accepted the point-to-point motion commands.
```

This does not prove:

```text
1. The executed real robot endpoint exactly reached the target.
2. The trajectory between two target joints is collision-free.
3. The solution is optimal.
4. The solution avoids singularities.
```

Current `joint_ext_log.txt` joint feedback values contain invalid tiny numbers such as `8e-312`, so EDG joint feedback is not yet reliable enough for final experimental evaluation.

## Relation to Paper

This baseline is useful as the comparison method:

```text
Baseline: SDK fixed-seed IK + point-to-point movej
Proposed method: multi-candidate IK evaluation + singularity/joint-limit/continuity scoring
```

The current baseline table can appear in the experiment section as the "SDK fixed-seed baseline".

It is not the main contribution.

## Next Work

Do not modify the live `cargo.cpp` motion logic until the offline evaluator is valid.

Next steps:

```text
1. Build an offline evaluator using the known target sequence and candidate joint solutions.
2. For each candidate q:
   - FK target error
   - joint-limit margin
   - motion delta from previous point
   - Jacobian singularity metric using Pinocchio SVD
3. Evaluate the whole sequence q0 -> q1 -> q2, not only one point.
4. Only after offline filtering is stable, consider testing a selected candidate on the robot at low speed.
```

Pinocchio starting point:

```text
kargo_safety_ik/scripts/test_fk.py
```

It already computes frame Jacobian singular values with:

```python
J = pin.computeFrameJacobian(...)
s = np.linalg.svd(J, compute_uv=False)
sigma_min = np.min(s)
```

## Current Decision

Keep `cargo.cpp` in safe baseline mode:

```cpp
static const bool kEnableIkCandidateLogging = false;
```

Only use multi-seed candidate generation in a separate offline script or non-motion test mode.

## Offline Candidate Sequence Ranking

Generated by:

```text
python kargo_safety_ik/scripts/rank_ik_candidate_sequences.py
```

Input:

```text
KARGO_Bimanual/ik_candidates_log.csv
```

Output:

```text
kargo_safety_ik/results/candidate_sequence_ranking.csv
```

The evaluator ranks whole sequences, not isolated points:

```text
step1_safe -> step2_candidate -> step3_candidate
```

Current top results after rerunning with `conda run -n kargo_kin`:

| arm | best step2 seed | best step3 seed | total motion deg | max single-joint segment delta deg | min joint margin deg | min sigma_min |
| --- | --- | --- | ---: | ---: | ---: | ---: |
| left | current_plus_c | current_plus_c | 106.599 | 77.280 | 29.994 | 0.06361 |
| right | current | current | 105.353 | 66.990 | 40.184 | 0.05893 |

Baseline safe-seed sequence:

| arm | step2 seed | step3 seed | total motion deg | max single-joint segment delta deg | min joint margin deg | min sigma_min |
| --- | --- | --- | ---: | ---: | ---: | ---: |
| left | safe_seed | safe_seed | 107.599 | 77.042 | 29.994 | 0.06280 |
| right | safe_seed | current/prev_best equivalent | 105.353 | 66.990 | 40.184 | 0.05893 |

Interpretation:

```text
1. On the current two fixed target points, multi-seed selection gives only a small improvement.
2. The main motion risk is the first segment from safe initial pose to step2.
3. The left arm has a low minimum joint margin around 30 deg; this should be tracked in later experiments.
4. This result supports the paper problem statement, but it is not yet a strong positive result.
```

Pinocchio note:

```text
Use kargo_kin, not base:
conda run -n kargo_kin python kargo_safety_ik/scripts/evaluate_ik_sequence.py
conda run -n kargo_kin python kargo_safety_ik/scripts/rank_ik_candidate_sequences.py
```

Next required step:

```text
Add more target points that intentionally stress the IK:
1. a point near the current successful workspace
2. a point closer to a joint limit
3. a point near a stretched-arm configuration
4. a point where the SDK fixed seed returns a large joint jump
```

Without harder target points, the current experiment will not show a strong
difference between fixed-seed IK and candidate ranking.

## Experiment Logging Policy

Added protocol and target table:

```text
kargo_safety_ik/experiment_protocol.md
kargo_safety_ik/results/target_points_log.csv
```

All future target-point experiments should first be recorded in
`target_points_log.csv`. Terminal output alone is not enough for paper tables.

## Hard Target Pool Script

Added:

```text
kargo_safety_ik/scripts/search_hard_targets.py
```

Run:

```text
conda run -n kargo_kin python kargo_safety_ik/scripts/search_hard_targets.py
```

Outputs:

```text
kargo_safety_ik/results/target_pool_metrics.csv
kargo_safety_ik/results/hard_target_shortlist.csv
```

Important:

```text
This script uses Pinocchio DLS IK as an offline proxy. It does not call the SDK.
The shortlist is for selecting candidate target poses. Final evidence still
needs SDK IK validation on the same targets.
```

Added SDK validation tool:

```text
KARGO_Bimanual/ik_target_probe.cpp
```

Build:

```text
cmake --build KARGO_Bimanual/build --target ik_target_probe
```

Run when connected to the robot:

```text
KARGO_Bimanual/build/ik_target_probe \
  kargo_safety_ik/results/hard_target_shortlist.csv \
  kargo_safety_ik/results/target_pool_sdk_metrics.csv \
  10.5.5.100
```

It only calls SDK `kine_inverse` and `kine_forward`. It does not send motion.

Current generated target pool:

```text
target_pool_metrics.csv: 196 candidate targets + header
hard_target_shortlist.csv: 10 selected hard targets + header
```

Shortlist summary:

| target | arm | difficulty | max jump deg | total motion deg | min margin deg | min sigma path |
| --- | --- | --- | ---: | ---: | ---: | ---: |
| P0145 | left | large jump + limit + singularity | 81.56 | 137.38 | 25.97 | 0.02491 |
| P0137 | left | large jump + limit + singularity | 148.29 | 228.87 | 29.99 | 0.04317 |
| P0014 | left | large jump + limit | 74.04 | 103.26 | 10.95 | 0.06426 |
| P0004 | left | large jump + limit | 76.25 | 92.62 | 11.17 | 0.07159 |
| P0037 | left | large jump + limit | 164.10 | 247.13 | 20.12 | 0.07159 |
| P0031 | left | large jump + limit | 161.01 | 250.63 | 29.99 | 0.07159 |
| P0084 | right | large jump + limit + singularity | 154.21 | 172.37 | 29.38 | 0.00055 |
| P0074 | right | large jump + singularity | 156.28 | 171.39 | 33.39 | 0.00590 |
| P0194 | right | large jump + limit | 132.73 | 178.52 | 11.55 | 0.05893 |
| P0069 | right | large jump + limit + singularity | 66.91 | 124.82 | 13.08 | 0.03047 |

These are not yet SDK-verified. They are target candidates to validate with
`ik_target_probe`.

## Manual Target SDK Probe

User-provided targets:

| target | arm | pose input deg/mm | SDK IK | max jump deg | total motion deg | SDK target margin deg | URDF path margin deg | min sigma path |
| --- | --- | --- | --- | ---: | ---: | ---: | ---: | ---: |
| T03 | left | `(600, 405, 110, -150, -5, 40)` | success | 73.7886 | 91.5686 | 29.8818 | 14.8763 | 0.049895 |
| T04 | right | `(600, -365, 45, -170, -5, 125)` | failed, `ik_ret=2` | - | - | - | - | - |

T03 is a useful hard target: SDK IK succeeds, but the result has large joint
jump and lower path `sigma_min` than the earlier easy targets.

T04 is currently a failure case, not a main quality-comparison case. It can be
reported separately as an unreachable/failed IK sample, but the main comparison
needs successful SDK IK targets.

T04 retry target:

```text
T04 right = (600, -365, 47, -173 deg, -6 deg, 134 deg)
```

This replaces the previous failed `(600, -365, 45, -170 deg, -5 deg, 125 deg)`
entry in `manual_targets_sdk_probe.csv`. It still needs SDK probe validation.

## What The Current Experiment Computes

We are not starting from a target joint pose.

The input is a Cartesian end-effector pose:

```text
T_target = (x, y, z, RX, RY, RZ)
```

The SDK IK produces a joint solution:

```text
q_sdk = kine_inverse(seed, T_target)
```

Then we evaluate whether that joint solution is good:

```text
1. FK error: does q_sdk really reach T_target?
2. max joint jump: max(|q_sdk - q_start|)
3. total motion: ||q_sdk - q_start||
4. joint-limit margin: how close q_sdk/path is to limits
5. sigma_min along path: whether q_start -> q_sdk passes near singularity
```

The paper problem is not "IK can or cannot reach one point". The problem is:

```text
For the same Cartesian target, SDK IK may return a feasible but low-quality
joint configuration. We evaluate multiple IK candidates and choose a safer one.
```

Updated `ik_target_probe`:

```text
It now writes both fixed safe-seed SDK metrics and multi-seed SDK candidate
metrics. It still does not send motion commands.
```

Failure rows now write numeric fields as `nan` instead of `1e+100/-1e+100`,
so pandas/matplotlib can ignore failed IK rows cleanly.

Run:

```text
./ik_target_probe \
  /home/rx01268/jaka_ws/kargo_safety_ik/results/manual_targets_sdk_probe.csv \
  /home/rx01268/jaka_ws/kargo_safety_ik/results/manual_targets_sdk_metrics.csv \
  10.5.5.100 \
  /home/rx01268/jaka_ws/kargo_safety_ik/results/manual_targets_sdk_candidates.csv
```

7-seed candidate analysis outputs:

```text
kargo_safety_ik/results/manual_targets_candidate_analysis.csv
kargo_safety_ik/results/manual_targets_method_summary.csv
```

Current 13-seed summary:

| target | method | seed | total motion deg | max jump deg | path margin deg | path sigma_min | comment |
| --- | --- | --- | ---: | ---: | ---: | ---: | --- |
| T03 | SDK safe_seed | safe_seed | 91.5686 | 73.7886 | 14.8763 | 0.049895 | baseline |
| T03 | proposed score | safe_plus_k | 98.3769 | 74.0192 | 20.5236 | 0.049016 | margin improves clearly, motion/jump do not |
| T04 | SDK safe_seed | safe_seed | 79.0926 | 41.7712 | 29.1891 | 0.023655 | baseline |
| T04 | proposed score | safe_plus_k | 77.8103 | 42.8185 | 28.2040 | 0.023847 | small motion/sigma improvement |

Interpretation:

```text
T03 and T04 are valid SDK-success hard points.
The 13-seed set improves T03's path joint-limit margin from 14.88 deg to
20.52 deg. T04 only improves slightly.
```

Updated `ik_target_probe` seed set:

```text
safe_seed, joint_mid,
safe_plus_a ... safe_plus_k
```

This is still non-motion IK/FK probing only.

Timing update:

```text
ik_target_probe now writes an additional timing CSV.
It records candidate_count = 1, 5, 10, all for each target.
The measured block is SDK IK + FK + simple candidate evaluation, excluding
robot motion and excluding offline Pinocchio analysis.
```

Run with timing output:

```text
./ik_target_probe \
  /home/rx01268/jaka_ws/kargo_safety_ik/results/manual_targets_sdk_probe.csv \
  /home/rx01268/jaka_ws/kargo_safety_ik/results/manual_targets_sdk_metrics.csv \
  10.5.5.100 \
  /home/rx01268/jaka_ws/kargo_safety_ik/results/manual_targets_sdk_candidates.csv \
  /home/rx01268/jaka_ws/kargo_safety_ik/results/manual_targets_sdk_timing.csv
```

Paper wording:

```text
Although multiple IK calls introduce additional computation, candidate
selection is performed before motion execution and does not change the robot
trajectory execution frequency.
```

Timing result from 2-target probe:

| target | candidate count | elapsed ms | avg ms/candidate |
| --- | ---: | ---: | ---: |
| T03 | 1 | 6.62 | 6.62 |
| T03 | 5 | 35.41 | 7.08 |
| T03 | 10 | 75.95 | 7.60 |
| T03 | 13 | 105.50 | 8.12 |
| T04 | 1 | 6.75 | 6.75 |
| T04 | 5 | 51.90 | 10.38 |
| T04 | 10 | 87.70 | 8.77 |
| T04 | 13 | 113.04 | 8.70 |

Interpretation:

```text
The current 13-seed probe costs roughly 0.11 s per target. Since this search is
performed before trajectory execution, it is acceptable for point-to-point
industrial motion experiments.
```

## T05/T06/T07 Selection

Instead of manually guessing the next difficult points, they were selected from:

```text
kargo_safety_ik/results/hard_target_shortlist.csv
```

Current added probe targets:

| target | source | arm | purpose | x | y | z | rx | ry | rz |
| --- | --- | --- | --- | ---: | ---: | ---: | ---: | ---: | ---: |
| T05 | P0145 | left | near singularity + joint limit | 672.367 | 500.513 | 657.280 | 2.70090 | -1.09419 | 0.57466 |
| T06 | P0074 | right | near singularity | 771.890 | -368.895 | 844.924 | -1.82966 | -0.04927 | -1.16280 |
| T07 | P0194 | right | large jump + joint limit | 526.920 | -436.021 | 632.976 | 2.76091 | -0.31132 | -0.09236 |

These are not robot motion commands. They are only SDK IK probe targets.

Next probe command:

```text
./ik_target_probe \
  /home/rx01268/jaka_ws/kargo_safety_ik/results/manual_targets_sdk_probe.csv \
  /home/rx01268/jaka_ws/kargo_safety_ik/results/manual_targets_sdk_metrics.csv \
  10.5.5.100 \
  /home/rx01268/jaka_ws/kargo_safety_ik/results/manual_targets_sdk_candidates.csv \
  /home/rx01268/jaka_ws/kargo_safety_ik/results/manual_targets_sdk_timing.csv
```

## Method Clarification: Automatic Seed Generation

Important correction:

```text
Seeds are not robot poses that must be manually moved to on the real robot.
Seeds are only numerical reference joint configurations passed into SDK
kine_inverse(seed_i, T_target).
```

The Cartesian target remains fixed:

```text
T_target = (x, y, z, RX, RY, RZ)
```

Only the IK reference seed changes:

```text
seed_i -> SDK kine_inverse(seed_i, T_target) -> q_i
```

Then each returned solution is checked and scored:

```text
1. FK error
2. joint motion / max joint jump
3. joint-limit margin
4. path sigma_min / manipulability
```

Recommended method name:

```text
Automatic seed generation and safety-aware IK candidate selection
```

Chinese:

```text
自动种子生成与安全感知 IK 候选解选择方法
```

Current implementation status:

```text
ik_target_probe already uses automatic seed generation.
It does not require moving the robot to the seed configurations.
The current seed set is deterministic:
safe_seed, joint_mid, safe_plus_a ... safe_plus_k
```

Next implementation direction:

```text
1. Replace/extend safe_seed-centered seeds with q_current-centered seeds.
2. Add q_prev_best for continuous multi-point tasks.
3. Add fixed random seeds inside joint limits for reproducible candidate search.
4. Later, add Jacobian null-space seeds:
   q_seed = q_current + (I - J^+J) * delta_q
```

Paper wording:

```text
Under the black-box industrial SDK IK setting, this work does not attempt to
enumerate all inverse kinematic solutions. Instead, it automatically samples a
finite set of reference joint configurations and selects a safer feasible IK
solution according to continuity, joint-limit margin, and singularity metrics.
```

## Five-Target Probe Summary

Generated files:

```text
kargo_safety_ik/results/manual_targets_sdk_metrics.csv
kargo_safety_ik/results/manual_targets_sdk_candidates.csv
kargo_safety_ik/results/manual_targets_candidate_analysis.csv
kargo_safety_ik/results/manual_targets_method_summary.csv
kargo_safety_ik/results/manual_targets_paper_table.csv
kargo_safety_ik/results/manual_targets_timing_summary.csv
```

Main comparison:

| target | SDK success | baseline motion | baseline jump | baseline margin | baseline sigma | proposed seed | proposed motion | proposed jump | proposed margin | proposed sigma | note |
| --- | --- | ---: | ---: | ---: | ---: | --- | ---: | ---: | ---: | ---: | --- |
| T03 | yes | 91.57 | 73.79 | 14.88 | 0.04990 | safe_plus_k | 98.38 | 74.02 | 20.52 | 0.04902 | margin improves |
| T04 | yes | 79.09 | 41.77 | 29.19 | 0.02365 | safe_plus_k | 77.81 | 42.82 | 28.20 | 0.02385 | weak improvement |
| T05 | yes | 78.71 | 42.34 | 4.35 | 0.07159 | joint_mid | 138.13 | 77.40 | 29.99 | 0.07159 | strong margin improvement |
| T06 | yes | 146.45 | 124.26 | 19.05 | 0.03520 | safe_plus_i | 146.49 | 124.04 | 22.11 | 0.03463 | moderate margin improvement |
| T07 | no | - | - | - | - | joint_mid | 281.22 | 197.69 | -9.85 | 0.03123 | candidate exists but unsafe |

Interpretation:

```text
T03, T05, and T06 support the safety-margin improvement claim.
T04 is a weak positive case.
T07 should not be used as a successful execution target; it is useful only as a
safe-seed failure / candidate-recovery example, and the recovered candidate is
not safe enough for motion.
```

Timing summary across five targets:

| candidate count | mean elapsed ms | min ms | max ms | mean ms/candidate |
| ---: | ---: | ---: | ---: | ---: |
| 1 | 9.44 | 4.24 | 13.10 | 9.44 |
| 5 | 39.21 | 24.84 | 50.29 | 7.84 |
| 10 | 77.84 | 59.12 | 95.43 | 7.78 |
| 13 | 101.41 | 74.69 | 128.47 | 7.80 |

Generated plot/report artifacts:

```text
kargo_safety_ik/results/manual_targets_experiment_summary.md
kargo_safety_ik/results/figures/manual_targets_path_margin.png
kargo_safety_ik/results/figures/manual_targets_motion_jump.png
kargo_safety_ik/results/figures/manual_targets_timing.png
```

These are the first paper-facing artifacts. Current strongest claim:

```text
Across the four SDK-success targets, the proposed candidate selection improved
the mean minimum path joint-limit margin by 8.34 deg. The strongest individual
case is T05: margin improves from 4.35 deg to 29.99 deg, at the cost of larger
joint motion.
```

Current limitation:

```text
The current score prioritizes safety margin. It does not guarantee simultaneous
improvement in motion length, max joint jump, and sigma_min.
```

## 2026-04-30 update: q_current-driven seed generation

Clarification:

```text
q_current is the robot joint configuration at the start of the target motion.
It is not the target joint pose. It is used only as:
1. the continuity reference for motion/jump metrics;
2. the center for automatic local seed generation.
```

For the current isolated target experiment, `q_current_deg` is set to the safe
initial pose:

```text
left:  -25 -5 0 -40 100 -60 15
right:  25 -10 0 -40 -100 36 0
```

For a later sequential waypoint experiment, the `q_current_deg` of target k
should be the actually selected/executed joint vector from target k-1.

Code update:

```text
KARGO_Bimanual/ik_target_probe.cpp
```

The probe now reads optional CSV columns:

```text
q_current_deg
q_prev_best_deg
```

If `q_current_deg` is missing or empty, it falls back to the safe seed. The
automatic seed set is now centered on `q_current`, not only on the fixed safe
seed. The first version uses conservative local perturbations:

```text
q_current
safe_seed
joint_mid
q_current J3/J4/J5 +/- 5 deg
q_current J3/J4/J5 +/- 10 deg
q_current coupled +/- 5 or 10 deg patterns
fixed deterministic local random offsets
optional q_prev_best and q_prev_best J4 +/- 5 deg
```

No +/-20 deg perturbation is used in this version. The reason is that the
current paper goal is not broad global search, but a conservative SDK outer
selection layer that improves continuity and safety metrics before execution.

Rebuild command:

```bash
cmake --build /home/rx01268/jaka_ws/KARGO_Bimanual/build --target ik_target_probe
```

Probe command:

```bash
cd /home/rx01268/jaka_ws/KARGO_Bimanual/build
./ik_target_probe \
  /home/rx01268/jaka_ws/kargo_safety_ik/results/manual_targets_sdk_probe.csv \
  /home/rx01268/jaka_ws/kargo_safety_ik/results/manual_targets_sdk_metrics.csv \
  10.5.5.100 \
  /home/rx01268/jaka_ws/kargo_safety_ik/results/manual_targets_sdk_candidates.csv \
  /home/rx01268/jaka_ws/kargo_safety_ik/results/manual_targets_sdk_timing.csv
```

## 2026-04-30 result: q_current-centered 19-seed experiment

Generated files:

```text
kargo_safety_ik/results/manual_targets_sdk_metrics.csv
kargo_safety_ik/results/manual_targets_sdk_candidates.csv
kargo_safety_ik/results/manual_targets_sdk_timing.csv
kargo_safety_ik/results/manual_targets_candidate_analysis.csv
kargo_safety_ik/results/manual_targets_method_summary.csv
kargo_safety_ik/results/manual_targets_paper_table.csv
kargo_safety_ik/results/manual_targets_timing_summary.csv
kargo_safety_ik/results/manual_targets_experiment_summary.md
kargo_safety_ik/results/figures/manual_targets_path_margin.png
kargo_safety_ik/results/figures/manual_targets_motion_jump.png
kargo_safety_ik/results/figures/manual_targets_timing.png
```

Main table after the q_current-centered seed update:

```text
T03: baseline margin 14.876 -> proposed 16.219 deg; motion 91.569 -> 92.264 deg.
T04: baseline margin 29.189 -> proposed 28.671 deg; motion 79.093 -> 78.200 deg.
T05: baseline margin 4.352 -> proposed 29.994 deg; motion 78.711 -> 138.127 deg.
T06: baseline margin 19.046 -> proposed 20.628 deg; motion 146.449 -> 145.842 deg.
T07: SDK safe_seed failed; joint_mid candidate succeeds but path margin is -9.851 deg, so it is only a rescue/failure case, not an execution candidate.
```

Current interpretation:

```text
The current 19-seed method gives a clear improvement only on T05, where the SDK
safe_seed solution passes close to the joint-limit boundary. T03/T04/T06 are
mostly similar to baseline. This means the experiment is useful, but the paper
claim must be limited: automatic seed selection can improve risky targets, but
the current seed set/score is not yet a general improvement over all targets.
```

Timing summary:

```text
1 candidate:  7.908 ms mean
5 candidates: 40.679 ms mean
10 candidates: 75.825 ms mean
19 candidates: 140.106 ms mean
```

Paper wording:

```text
The candidate search is performed before motion execution. Therefore, the extra
IK calls add planning latency but do not change the robot trajectory execution
frequency.
```

## 2026-04-30 update: risk-aware replacement rule

Directly replacing every SDK result with the lowest-score candidate is not a
good safety policy, because small numerical gains are not worth changing a
working trajectory. The post-processing now reports a paper-facing method named:

```text
Risk-aware selected
```

Rule:

```text
Keep SDK/current result unless the best candidate gives a meaningful margin,
sigma, or smoothness improvement without excessive motion/jump penalty.
```

Current risk-aware result table:

```text
T03: keep SDK/current. Margin 14.876 -> 14.876 deg.
T04: keep SDK/current. Margin 29.189 -> 29.189 deg.
T05: replace with joint_mid. Margin 4.352 -> 29.994 deg.
T06: keep SDK/current. Margin 19.046 -> 19.046 deg.
T07: SDK safe_seed failed; joint_mid candidate is unsafe and should not be executed.
```

This is a stronger paper story than "always replace SDK IK":

```text
The proposed outer layer behaves like a risk-aware guard. It leaves normal SDK
solutions unchanged and only intervenes when the SDK solution has an obvious
joint-limit risk.
```

## 2026-04-30 real-robot validation tool

Added a dedicated low-speed single-target replay program:

```text
KARGO_Bimanual/ik_single_target_replay.cpp
KARGO_Bimanual/build/ik_single_target_replay
```

Build command:

```bash
cmake -S /home/rx01268/jaka_ws/KARGO_Bimanual -B /home/rx01268/jaka_ws/KARGO_Bimanual/build
cmake --build /home/rx01268/jaka_ws/KARGO_Bimanual/build --target ik_single_target_replay
```

Purpose:

```text
Run one low-risk target at a time on the real robot.
It reads q_goal from manual_targets_method_summary.csv using method
"Risk-aware selected".
It first moves only the selected arm to the safe seed, then moves the same arm
to the selected q_goal at low speed.
It logs both arms' joints and FK poses to:
kargo_safety_ik/results/real_robot_logs/
```

Default safety policy:

```text
T03/T04/T06 can be replayed.
T05/T07 are blocked unless the last argument is explicitly ALLOW_RISKY.
```

Recommended first real-robot commands:

```bash
cd /home/rx01268/jaka_ws/KARGO_Bimanual/build

./ik_single_target_replay T03
./ik_single_target_replay T04
./ik_single_target_replay T06
```

These commands use:

```text
robot_ip = 10.5.5.100
local_ip = 10.5.5.119
vel = 5 deg/s
acc = 10 deg/s^2
```

Do not run T05/T07 on the real robot in the first validation round.

## 2026-04-30 update: replay changed to waypoint trajectory execution

Problem observed in the first real-robot replay:

```text
The terminal showed move ret=0 for T03/T04/T06, but the robot did not visibly
complete all expected target motions. The generated logs contained invalid
numbers such as 5e-310, so they cannot be used as trajectory data.
```

Fix in:

```text
KARGO_Bimanual/ik_single_target_replay.cpp
```

New logic:

```text
1. Read target q_goal from manual_targets_method_summary.csv.
2. Read current arm state if EDG feedback is valid.
3. Plan current -> safe_seed as joint-space waypoints.
4. Plan safe_seed -> q_goal as joint-space waypoints.
5. Each waypoint limits the maximum single-joint change to 8 deg.
6. Send one waypoint at a time with multi_mov_with_ext(..., is_block=false).
7. Wait for an estimated motion duration after each waypoint while sampling logs.
8. Log EDG return codes and active-arm target error.
```

This is still joint-space planning, not Cartesian obstacle avoidance:

```text
q_start -> q_waypoint_1 -> ... -> q_goal
```

The purpose is to make the real robot actually follow a planned joint trajectory
instead of receiving only one final movej target.

Rebuild command:

```bash
cmake --build /home/rx01268/jaka_ws/KARGO_Bimanual/build --target ik_single_target_replay
```

Next test should run one target at a time, not three pasted commands together:

```bash
cd /home/rx01268/jaka_ws/KARGO_Bimanual/build
./ik_single_target_replay T03
```

After T03 completes and the log has valid return codes/joint data, then run T04
and T06 separately.

## 2026-04-30 correction: A-to-B risk-aware joint trajectory

The previous replay still moved through `current/zero -> safe_seed -> goal`, so
it did not match the stated objective. It also trusted invalid EDG feedback as
the start state.

The replay logic has now been changed to:

```text
1. Load A = q_current_deg from manual_targets_sdk_metrics.csv.
2. Load B = q_goal from manual_targets_method_summary.csv.
3. Default endpoint method is now "Proposed score".
4. Plan A -> B in joint space.
5. If path joint-limit margin is below threshold, try smooth via control points
   toward/away from joint mid and accept the best path under length constraints.
6. Densify the chosen control path so each waypoint has max joint change <= 8 deg.
7. Execute A -> waypoint_1 -> ... -> B.
```

This is still not Cartesian obstacle avoidance. It is a joint-space trajectory
planner with a joint-limit risk criterion:

```text
minimize risky joint-limit proximity along q(s)
subject to path length not increasing too much
```

Important operational assumption:

```text
The robot must actually start near q_current_deg. If it is not at A, the planned
A->B path is invalid. Do not trust EDG zeros as a valid start state unless they
are known to be true.
```

Recommended retest:

```bash
cd /home/rx01268/jaka_ws/KARGO_Bimanual/build
./ik_single_target_replay T03
```

Read the printed fields before deciding to continue:

```text
A q_start deg
goal q deg
control points
trajectory waypoints
planned min margin deg
feedback-vs-planned-start max error deg
```

If `feedback-vs-planned-start max error deg` is large and feedback is reliable,
stop and update `q_current_deg` before executing.

## 2026-04-30 correction: Cartesian-segment iterative IK replay

The single-target replay was changed again because joint-space interpolation
from an offline A point was not sufficient for the real objective.

New logic in `ik_single_target_replay.cpp`:

```text
1. Load target Cartesian pose from manual_targets_sdk_metrics.csv.
2. Login and read current joint feedback with edg_get_stat.
3. If feedback is valid, use feedback as q_start; otherwise fall back to CSV q_current.
4. Compute start pose by SDK kine_forward(q_start).
5. Interpolate Cartesian waypoints from current pose to target pose.
6. For every Cartesian waypoint, call SDK kine_inverse with previous q as the main seed.
7. Try several small local seeds around previous q and choose the IK result with:
   - small joint motion
   - small maximum joint jump
   - larger joint-limit margin
   - small FK pose error
8. Reject a waypoint if max joint jump > 15 deg or joint-limit margin < 5 deg.
9. Execute the generated joint path waypoint by waypoint with blocking movej.
```

This is not yet full QP-IK, but it follows the same useful idea from `qpik`:

```text
current q -> small Cartesian target step -> solve IK -> next q -> repeat
```

It is now closer to the desired A-to-B planner than the previous one-shot goal
joint interpolation. The future QP-IK replacement would use Jacobian/QP to
compute `q_dot` for each small step instead of calling SDK IK for each
Cartesian waypoint.

Build:

```bash
cmake --build /home/rx01268/jaka_ws/KARGO_Bimanual/build --target ik_single_target_replay
```

Run one target only:

```bash
cd /home/rx01268/jaka_ws/KARGO_Bimanual/build
./ik_single_target_replay T03
```

Direct target pose mode was also added:

```bash
cd /home/rx01268/jaka_ws/KARGO_Bimanual/build
./ik_single_target_replay POSE left 600 405 110 -150 -5 40
```

Arguments after `POSE` are:

```text
arm x_mm y_mm z_mm rx_deg ry_deg rz_deg [robot_ip] [local_ip] [vel_deg] [acc_deg]
```

This mode reads the current joint state from the robot, computes the current
TCP pose by SDK FK, interpolates Cartesian waypoints to the requested pose, and
solves IK step by step.

## 2026-04-30 update: adaptive Cartesian subdivision

First direct pose test:

```bash
./ik_single_target_replay POSE left 600 405 110 -150 -5 40
```

The robot feedback was:

```text
feedback current q deg: 0 0 0 0 0 0 0
```

The initial planner generated 20 Cartesian waypoints, but the first waypoint IK
solution required a 27.2182 deg maximum joint jump. The program correctly
rejected execution before sending motion.

The planner was updated to use adaptive Cartesian subdivision:

```text
try base waypoint count
if IK jump/margin check fails:
  retry with denser waypoints: 2x, 4x, 8x, max 240
```

Default Cartesian step is now more conservative:

```text
position step ~= 15 mm
orientation step ~= 3 deg
```

The repeated test still failed because the SDK IK branch moved joint 4 toward
its upper limit:

```text
attempt 208 failed near waypoint 9: margin ~= 4.75 deg
attempt 240 failed near waypoint 11: margin ~= 4.05 deg
```

This shows the limitation of black-box IK branch following. A numerical
Jacobian DLS velocity-layer fallback was added:

```text
q_k
-> SDK kine_forward(q_k)
-> finite-difference Jacobian from SDK FK
-> damped least-squares dq
-> null-space joint-center / joint-limit term
-> q_{k+1} = q_k + dq
```

This is closer to the `qpik` idea than calling SDK IK for every waypoint,
because it computes a small velocity-level update instead of asking the black
box IK for a complete new branch each time.

## 2026-05-01 update: separate joint start and Cartesian target

The failed direct command:

```bash
./ik_single_target_replay POSE left 600 405 110 -150 -5 40
```

started from robot feedback:

```text
q_current = 0 0 0 0 0 0 0
```

Both SDK waypoint IK and numerical DLS tried to move joint 4 toward its upper
limit at the beginning of the Cartesian path. The program rejected the path
before sending motion:

```text
waypoint too close to joint limit, margin ~= 4 deg
```

This means the original cargo sequence should not be treated as a direct
zero-to-target Cartesian planning problem. `cargo.cpp` first moves to a safe
joint-space start, then moves to the Cartesian target. The replay tool now has
an explicit joint-space mode for this first stage:

```bash
./ik_single_target_replay JOINT left -25 -5 0 -40 100 -60 15
```

Then run the Cartesian target stage:

```bash
./ik_single_target_replay POSE left 600 360 220 -177 0 50
```

The preferred one-command cargo-style test is:

```bash
./ik_single_target_replay POSE_SAFE left 600 360 220 -177 0 50
```

`POSE_SAFE` performs:

```text
runtime q_current -> cargo safe joint start -> Cartesian iterative IK to target pose
```

This avoids depending on a second program launch to read back the updated
joint state.

Important: `POSE` takes Cartesian target coordinates, not joint angles. Joint
angles must use `JOINT` mode. Do not put commas in the command line.
