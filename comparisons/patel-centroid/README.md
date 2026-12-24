# Patel-Centroid on the matched PIVOT path

[Live Notion record](https://app.notion.com/p/4389e1c6aea381a38f94cae041d31bf5) · [Comparison register](../README.md)

**Implementation review · 2026-12-15** · Built and tested with synthetic data. The [Mid and Diagonal SIFT pilot](pilot.md) follows the software checks below. Review and sign-off remain open. The question is whether aiming at a local landmark centroid recovers PIVOT’s registration and pose accuracy on exactly the same translations, timestamps and two-axis camera.

The [revision plan and raw reviews](https://app.notion.com/p/4319e1c6aea380e78904f54ee973fb4a) list this P0 comparison under R1-M4 and R2-20. R2-24, R5-M2 and R10-3d.1 also motivate hardware controls and repeated trials, which remain open. See the PIVOT manuscript §II, §§III–IV and §V-C, Fig. 6–7 and Tables I–II. The heuristic is separate from the multistart seed in §IV-C and the hardware experiment in §VI.

## Formulation and adaptations

[Patel, Warren and Schoellig, CRV 2019, p. 4](https://www.dynsyslab.org/wp-content/papercite-data/pdf/patel-crv19.pdf#page=4) use stereo teach-and-repeat. In §III-B.3, Eq. (2) relates the nearest mapped camera to the predicted live camera after a 200 ms extrapolation. In §III-B.4, Eqs. (3–4) project translational uncertainty along the learned path to set a capped window. Eq. (5) transforms observations into a common frame, averages them across vertices and transforms the centroid to the predicted sensor frame. The optical axis aims at that point. The published policy has no explicit depth test.

1. Use the prescribed world-frame lens center at each timestamp. No query images, registration results, delay prediction or pose covariance enter the planner. COLMAP supplies mapping centers `−Rcwᵀ tcw` from `reference/sparse/0/images.bin`. With no learned traversal or covariance, choose the K nearest centers in 3D to the waypoint, including the closest. Break ties by ascending image ID. Use at most the available cameras. **K = 5 is an untuned default**. Select K on separate validation routes before reporting results.
2. Union the selected cameras’ tracks in the frontend-specific `pivot_landmarks/points3D.txt`. Count each point ID once even across overlapping observations. Check track links against the mapping images. Preserve file order because PIVOT masks use zero-based rows.
3. **Patel-Centroid-OCC** (`patel_centroid_occ`, alias `patel_centroid`) intersects that union with PIVOT’s per-position range and depth mask. Use the full-cloud mask so points competing in a depth bin match PIVOT. Verify backend, cloud order and sample indices. Default range is 0 to unbounded. The depth checker falls back to range outside its grid. Drop bearings ≤1 µm as in PIVOT. No initial FoV gate or matchability test. **Patel-Centroid native-style** (`patel_centroid_native`) uses the same deduplicated submap without these geometry filters.
4. Compute `μ = Σ p_j / N` in world coordinates and `c = (μ − x) / ‖μ − x‖`. Use azimuth `atan2(cy,cx)` and elevation `atan2(cz,hypot(cx,cy))`. Unwrap yaw, retain previous yaw at a pole, clip pitch to ±(π/2 − 10⁻⁵) rad and keep zero roll. Hold the previous feasible command on an empty set or coincident centroid. Forward endpoints take precedence. The static harness has no actuator rate or acceleration cap. PIVOT’s solver step sizes are per iteration.

## Integration and timing

The selector stages one path and one map per condition. Choose yaw-pitch PIVOT for the two-axis comparison. Multistart also preserves exact lens centers and times with zero-roll export. Native SO(3) export rounds centers. The shared pose checks precede publication of `jobs.json`. The existing sequential evaluator uses identical UnrealCV capture, calibration, SIFT or SuperPoint registration, and scoring. Use the [register](../README.md#shared-benchmark-and-evaluation) for metric definitions.

| Record | Meaning |
|---|---|
| `experiment.json`, `patel_map.json` | Resolved neighborhood, source hash and mask producer. Once per map, record input sizes, FoV and load/index wall time. |
| `optimization_timing.csv` | Core wall time from before retrieval through yaw unwrapping. Includes nearest-camera search, union, filtering, mean and commands. `retrieval_ms` and `submap_filter_ms` are nested. |
| `total_measured_ms` | Core plus the shared PIVOT prefilter time once for OCC. Native-style omits that stage. Never sum paired totals to estimate experiment wall time. File transfer, load, diagnostic counts, export, translation and evaluation are outside this kernel. |
| `waypoints.csv` | Selected image IDs, unique and retained counts, centroid, desired direction, command decision. Visible counts use the final hard cone over the full eligible map for each variant, after command selection. |
| Pose and evaluation files | `stamped_Twc.txt`, `stamped_Twc_ue.txt`, `yaw_pitch.csv`, then the common `metrics.csv` and `queries.csv` after evaluation. |

## Build and software checks

From this checkout with the configured VM environment, these commands build the shared binaries, test synthetic fixtures and preview the requested matrix.

```bash
source ~/fov_ws/warehouse.env
bash warehouse_rebuild/pointing/build.sh
.actloc/venv/bin/python -m py_compile fov_opt/{experiment,compare_baselines,test_patel}.py warehouse_rebuild/{fif_variants,pointing/patel}.py
.actloc/venv/bin/python fov_opt/test_patel.py
.actloc/venv/bin/python fov_opt/test_experiment.py
.actloc/venv/bin/python warehouse_rebuild/pointing/test_pointing.py
.actloc/venv/bin/python fov_opt/experiment.py /tmp/patel-preview --pivot yaw-pitch --baselines patel_centroid_occ --features sift superpoint --patel-keyframes 5 --dry-run
```

Build and Python compilation succeeded. All 11 tests passed, including five Patel tests. The synthetic queue uses a stub PIVOT mask and fabricated registration errors. It checks exact poses, deduplication, filtering, holds, pitch clipping, timing inclusion and report ingestion. A metadata-only load of each staged map format verified track links for 444 mapping images per condition, with 1,445 / 3,470 SIFT and 5,924 / 16,772 SuperPoint landmarks on R1 / R2. These software checks used no field lookup or warehouse run.

The initial preview covered nine routes × two maps × two frontends, 100 poses per batch. It listed 36 OCC and 36 shared PIVOT batches, 7,200 queries in total. At preview time none were attempted, completed or accepted. See the pilot record for subsequent coverage. The native-style control is opt-in and was outside the preview. Small U and Big U require shared translation generation. The dry run created no raw run directory. Synthetic fixtures are temporary. The command above regenerates the selection without creating a run.

## Provenance

- FIF `fif` at `f74a6c46aafa1b1bb766582670210b1750f883ca` plus local edits to `fov_opt/experiment.py`, `fov_opt/compare_baselines.py`, `warehouse_rebuild/fif_variants.py` and new `warehouse_rebuild/pointing/patel.py` and `fov_opt/test_patel.py`. Policy SHA-256 `279bb0dd0ecfe20e5636b2cdca0119349f0e41db7351318760dd95a56c57150c`. Pre-existing viewer edits are unrelated.
- PIVOT `pivot` at `846457438b02fbf178071168ba0ad5bd4a9f5265`. The existing deletion of `main.tex` does not affect the planner. No PIVOT source edit. Rebuilt `.actloc/bin/pivot_pointing` SHA-256 `9432a935e49ecd42e3a3909db8dce60e7b92d3f5512b0782bb30b36905774e78`.
- Read the workspace manuscript `../PIVOT__Copy_.pdf` and the linked CRV paper. Patel PDF SHA-256 `c6a3d72d03f7cb4b1bd7208d7fb48134618f47170a3620eff4bd591297166b88`.
