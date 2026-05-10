# TODO List for Submission-Ready ICIRA Draft

1. Collect real dual-arm multi-seed SDK IK candidates for synchronized 6D waypoint sequences.
   Required output:
   `results/cg_ikso_real_candidates.csv` and `results/cg_ikso_real_candidate_summary.csv`.

2. Verify candidate richness on real dual-arm data.
   Required table:
   `waypoint | left seeds | left unique IK | right seeds | right unique IK | pair candidates`.
   If unique IK count is low, report it as a limitation rather than forcing the CG-IKSO claim.

3. Run `scripts/cg_ikso_optimize.py` on real dual-arm candidates.
   Required comparison:
   fixed_seed, nearest, greedy, proposed_dp.

4. Generate real dual-arm figures.
   Required figures:
   metric comparison, joint jump curves, left/right synchronization curves, and selected-seed/branch visualization if possible.

5. Execute the selected proposed DP sequence at low speed on the real dual-arm robot.
   Required logs:
   final joint feedback error, motion return codes, and any safety stops/failures.

6. Decide whether sigma_min/manipulability belongs in the core paper.
   Current status:
   sigma_min/manipulability exist in earlier `kargo_safety_ik` analysis outputs, but not in the current `cg_ikso_optimize.py` objective.
   Do not present them as CG-IKSO core metrics unless implemented and evaluated.

7. Add verified references.
   Current status:
   no verified BibTeX database exists for this CG-IKSO draft.
   Do not invent references; add citations only after DOI/arXiv/publisher verification.

8. Replace author, affiliation, acknowledgments, and venue formatting.
   Current `main.tex` uses a generic IEEE conference skeleton, not an official ICIRA template.

