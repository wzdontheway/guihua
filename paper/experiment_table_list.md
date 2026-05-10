# Experiment Table List

## Table 1: Offline CG-IKSO Candidate Counts

Source: `../results/cg_ikso_offline_mock/mock_candidates.csv`

| Waypoint | Left seeds | Left unique IK | Right seeds | Right unique IK | Pair candidates |
| --- | ---: | ---: | ---: | ---: | ---: |
| 0-11 | 4 | 4 | 4 | 4 | 16 |

Note: This is mock candidate data, not real robot SDK candidate data.

## Table 2: Real Single-Arm Multi-Seed Candidate Diversity

Source: `../../kargo_safety_ik/results/manual_targets_candidate_analysis.csv`

| Target | Arm | Seeds | Successful IK | Unique valid IK |
| --- | --- | ---: | ---: | ---: |
| T03 | left | 19 | 19 | 19 |
| T04 | right | 19 | 19 | 17 |
| T05 | left | 19 | 19 | 14 |
| T06 | right | 19 | 19 | 16 |
| T07 | right | 19 | 1 | 1 |

Note: These data support multi-seed diversity for individual real single-arm targets, not full dual-arm sequence optimization.

## Table 3: Offline DP-vs-Baseline Metrics

Source: `../results/cg_ikso_offline_mock/optimized/metrics_summary.csv`

| Method | Nodes | Total motion (deg) | Max jump (deg) | Min margin (deg) | Mean sync (deg) | Planning time (ms) |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| fixed_seed | 12 | 297.378 | 25.636 | 30.000 | 0.169 | 0.009 |
| nearest | 12 | 277.334 | 8.636 | 4.000 | 0.393 | 0.187 |
| greedy | 12 | 277.334 | 8.636 | 4.000 | 0.393 | 0.578 |
| proposed_dp | 12 | 209.593 | 2.817 | 46.000 | 0.000 | 7.324 |

Note: Strong DP advantage is currently shown on mock candidate data. Real dual-arm SDK candidate graph evaluation remains TODO.

## Table 4: Single-Arm Path and SDK Baseline Summary

Source: `../results/path_qp_vs_sdk_summary.csv`

| Case | Length (mm) | Waypoints | Path max err (mm) | Path min margin (deg) | SDK success |
| --- | ---: | ---: | ---: | ---: | --- |
| exp00_800_0_400 | 35.6 | 150 | 0.4987 | 50.1123 | 150/150 |
| exp01_780_-80_420 | 84.6 | 120 | 0.4941 | 57.3965 | 120/120 |
| exp02_760_70_410 | 151.4 | 120 | 0.4999 | 57.3965 | 120/120 |
| exp03_700_0_430 | 94.1 | 120 | 0.4987 | 76.1662 | 120/120 |
| exp04_return_800_0_400 | 104.1 | 120 | 0.4994 | 65.9894 | 120/120 |
| photo_far_650_-180_450 | 277.2 | 180 | 0.4996 | 52.9281 | 180/180 |
| photo_far2_820_120_390 | 349.6 | 220 | 0.4983 | 52.9285 | 220/220 |

Note: This validates the path verification and execution pipeline, but not full dual-arm CG-IKSO.

