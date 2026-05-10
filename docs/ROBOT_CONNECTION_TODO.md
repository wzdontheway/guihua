# Robot Connection TODO

## Purpose

When connected to the robot network, the first goal is not motion execution.
The first goal is to validate whether the paper direction is viable:

> Do different SDK IK seeds produce enough valid and unique IK candidates for the same 6D dual-arm pose waypoint sequence?

If this is true, continue to candidate-graph DP optimization. If this is false,
the paper direction must be adjusted.

## Network check

Expected robot network:

```text
robot controller: 10.5.5.100
local machine:    10.5.5.200/24
```

Check local IP:

```bash
ip -4 addr show
```

If the local IP is not in `10.5.5.*`, reconnect to the robot network.

## Build check

```bash
cd /home/rx01268/jaka_ws/KARGO_Bimanual

cmake -S . -B build
cmake --build build --target collect_dual_ik_candidates
```

Expected executable:

```text
build/collect_dual_ik_candidates
```

## Candidate collection command

This command only calls SDK `kine_inverse` and `kine_forward`. It does not send
motion commands.

```bash
cd /home/rx01268/jaka_ws/KARGO_Bimanual

./build/collect_dual_ik_candidates \
  examples/dual_pose_waypoints_example.csv \
  results/cg_ikso_candidates.csv \
  results/cg_ikso_candidate_summary.csv \
  10.5.5.100
```

If run through Codex and socket access is blocked by sandboxing, rerun with
escalation.

## Output files

Candidate details:

```text
results/cg_ikso_candidates.csv
```

Summary:

```text
results/cg_ikso_candidate_summary.csv
```

Key columns in summary:

```text
step,left_valid,left_unique,right_valid,right_unique,pair_unique
```

## Decision rule

Continue to DP sequence optimization if most waypoints satisfy:

```text
left_unique >= 2
right_unique >= 2
pair_unique >= 4
```

Good result:

```text
left_unique >= 3
right_unique >= 3
pair_unique >= 9
```

Warning result:

```text
left_unique <= 1
right_unique <= 1
```

If most waypoints only have one unique IK solution, multi-seed SDK candidate
generation is not strong enough for the current paper framing.

## What to inspect immediately

```bash
sed -n '1,20p' results/cg_ikso_candidate_summary.csv
```

Look for:

```text
pair_unique
```

If `pair_unique` is mostly nonzero and greater than 4, the route is promising.

## Next after successful candidate validation

1. Implement candidate-graph DP optimizer.
2. Implement baselines:
   - fixed seed
   - nearest
   - greedy
   - proposed DP
3. Generate comparison metrics:
   - max joint jump
   - total joint motion
   - min joint margin
   - pose error
   - sync cost
   - planning time
4. Generate figures.
5. Only after offline validation, execute selected trajectory at low speed.

## Safety note

Do not execute robot motion during the candidate validation step. Candidate
collection is an offline SDK IK/FK query step only.

