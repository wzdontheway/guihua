# Figure Caption List

1. `../figures/cg_ikso_offline_mock/cg_ikso_metric_comparison.png`
   Caption: Offline CG-IKSO metric comparison among fixed-seed, nearest, greedy, and proposed DP selection. The figure visualizes the mock candidate-graph results and must be replaced or supplemented with real dual-arm SDK results before final submission.

2. `../figures/cg_ikso_offline_mock/cg_ikso_joint_jump_curves.png`
   Caption: Adjacent waypoint joint-jump curves for the offline CG-IKSO candidate graph. The proposed DP path avoids large branch-transition jumps observed in the fixed-seed baseline on the mock dataset.

3. `../figures/photo_far2_820_120_390_3d_path.png`
   Caption: Single-arm long-range Cartesian path case. Desired Cartesian waypoints and SDK-FK-verified positions are plotted for the 349.6 mm motion to (820, 120, 390) mm.

4. `../figures/photo_far2_820_120_390_metrics.png`
   Caption: Single-arm path metrics for the long-range case, including SDK-FK verification error, joint-limit margin, and adjacent joint step. The maximum FK verification error is below 0.5 mm and the minimum margin is above 52.9 deg.

5. `../figures/photo_far2_820_120_390_qp_sdk_comparison.png`
   Caption: Comparison between the single-arm waypoint path solution and SDK `kine_inverse` on the same waypoint pose sequence. Both solve all 220 waypoints; this figure supports SDK consistency, not superiority over SDK IK.

6. `../figures/single_arm_long_range/photo_far2_820_120_390/joint_interp_baseline_cartesian_deviation_error.png`
   Caption: Cartesian deviation comparison between waypoint-level IK and naive joint-space interpolation from start to final SDK IK joint. The available notes report a maximum joint-interpolation deviation of 24.9 mm, while waypoint IK remains below 0.5 mm FK verification error.

