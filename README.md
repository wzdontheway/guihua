# KARGO Bimanual Paper Workspace

This is the clean workspace for the IK sequence optimization paper.

It keeps only the code needed for:

- dual-arm 6D waypoint IK candidate collection,
- candidate graph sequence optimization,
- baseline comparison,
- metric plotting,
- dry-run / low-speed execution checks,
- paper notes and experiment records.

## Core Files

```text
src/collect_dual_ik_candidates.cpp
src/execute_dual_selected_sequence.cpp
src/read_current_fk_pose.cpp
src/debug_edg_feedback.cpp
scripts/cg_ikso_optimize.py
scripts/plot_cg_ikso_results.py
scripts/make_current_pose_local_search.py
```

## Build

```bash
cmake -S . -B build
cmake --build build
```

## Typical Pipeline

Read current robot pose:

```bash
./build/read_current_fk_pose 10.5.5.100 10.5.5.194
```

Collect IK candidates:

```bash
./build/collect_dual_ik_candidates \
  examples/current_pose_local_search/local_yz_small_20wp.csv \
  results/current_local_yz_small_20wp_candidates.csv \
  results/current_local_yz_small_20wp_summary.csv \
  10.5.5.100 \
  10.5.5.194 \
  USE_CURRENT
```

Run candidate graph optimization:

```bash
python3 scripts/cg_ikso_optimize.py \
  --candidates results/current_local_yz_small_20wp_candidates.csv \
  --out-dir results/current_local_yz_small_20wp/optimized_start_current \
  --force-start-current \
  --fixed-seed current
```

Plot metrics:

```bash
python3 scripts/plot_cg_ikso_results.py \
  --result-dir results/current_local_yz_small_20wp/optimized_start_current \
  --out-dir figures/current_local_yz_small_20wp_start_current
```

Dry-run selected trajectory:

```bash
./build/execute_dual_selected_sequence \
  results/current_local_yz_small_20wp/optimized_start_current/proposed_dp_selected_sequence.csv \
  10.5.5.100 \
  10.5.5.194 \
  1.0 \
  2.0
```

Only append `EXECUTE` after workspace safety is confirmed.
