# Pitch formulation documentation audit — 2026-12-23

Owner request: correct and complete the existing Notion formulation for manuscript use, keep it concise with expandable formulation/evidence/results/comments, and record the unresolved yaw/pitch limits and camera-centre mismatch plus other required checks. Documentation changes only; no new experiment or scientific sign-off.

## Saved destination and context

- [Live joint-pitch baseline page](https://app.notion.com/p/4389e1c6aea3812da06fd212847e050c): fetched and successfully updated with four targeted content edits. Existing commands and archived results were retained inside toggles.
- [Revision requirements](https://app.notion.com/p/4319e1c6aea380e78904f54ee973fb4a): live pitch/full-planning requirements read; completion checkboxes unchanged.
- Harness release read and rechecked: `14c29aee2f5c67b4ee5aa24e86010e6d4e6641cd96f70cc31e2e2d61b2570fa7`. Partial coverage concerns a different session (`Explain PIVOT harness gaps`); this audit uses local source and the live baseline/plan pages.
- FIF source inspected: integrated `fif@6fc1a4e`; feature introduction `1c77fe3`. No branch switch, source implementation change, build, capture, registration or new gradient test.

## Corrections and additions

- [formulation.md](../formulation.md) identifies original FIF machinery versus the local camera-tilt extension, coordinate conventions, acceleration-derived body attitude, quintic angular states, coefficient/free-derivative map, boundary conditions, objective, quadrature, derivatives and suggested manuscript wording.
- Pitch has the same polynomial family, segmentation, initialization, continuity and endpoint construction as yaw. They are distinct physical controls: body heading versus camera-relative tilt. The pitch acceleration penalty is new; equal angular weights are a design choice.
- The archived information-gradient fixture uses `QuadTraceVoxel`, the r1 quadratic trace layer and the existing negative-information option. GP-D is the planning/export pilot, not that derivative validation. The Notion evidence text now distinguishes them.
- The original feature test did not include rendering/registration. Later localization archives on the live page are retained as separate evidence, without assigning them to the original test.
- Read sources: `exp_utils.cpp`, `quad_traj_opt.h`, `quad_traj_opt_impl.h`, `poly_traj_helper.h`, `test_quad_traj_opt_pitch.cpp`, example YAML and `PITCH_VALIDATION.md`.

## Open checks on the live page

1. Define shared pointing angle/rate/acceleration limits and the physical camera/gimbal convention. No hard bounds were added by the original pitch feature; smoothness does not enforce bounds.
2. Resolve camera-centre coupling for the intended claim: body yaw moves the stock 0.3 m lever arm; PIVOT fixes camera centres. Shared-centre pointing comparisons need the explicit decoupled contract. Joint path differences belong to whole-pipeline reporting.
3. Match or disclose temporal parameterization, endpoint/initialization rules and angular regularization. Polynomial angular acceleration differs from neighbor-direction alignment.
4. Verify full-rotation/roll convention, camera axes, calibration/FoV, units and Twc/Tcw conversion.
5. Audit gradient scope beyond the passed smoothness and Quad-Trace pitch checks; retain the inherited finite-difference-stencil limitations and missing variant coverage.
6. Audit convergence, clearance, failed map lookups and actuator feasibility. Both historical joint runs reached their iteration cap; soft collision cost is not a hard guarantee.
7. Match map/metric/threshold/filter/budget inputs for the intended contrast; report all query outcomes, finite outliers, paired route variability and separated timing stages. Preserve the distinction between native FIF PC and matched soft PC.

These are unresolved requirements, not new accepted protocol decisions. No hardware bounds, state-space alignment or full-benchmark completeness is claimed by this documentation update.
