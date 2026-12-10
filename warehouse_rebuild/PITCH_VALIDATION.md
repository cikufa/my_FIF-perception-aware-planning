# Pitch feature validation

Branch: `poly-yaw-pitch`, based on the `revbuild` reconstruction snapshot.

- Release build passed for `act_map_exp`.
- New pitch suite: 3 tests passed.
- Existing geometry suite: 6 tests passed.
- Existing polynomial helper suite: 2 tests passed.
- All 84 smoothness-objective parameters passed finite differences (maximum scaled discrepancy 6.04e-7).
- Warehouse-field pitch gradient maximum scaled discrepancy: 7.89e-4, within 0.002 tolerance reflecting the inherited 1-degree angular stencil.
- The inherited spatial stencil is 0.1 voxel; xyz/yaw discrepancies versus tiny-step differences are recorded, not treated as a newly exact gradient.
- GP-D planning exercised both legacy Joint and JointYawPitch with the common released r1 ESDF and matching GPInfo layer.
- Legacy camera pitch stayed zero; the new run spanned -27.2634 to +34.2423 degrees.
- Saved camera transforms agree with Twb*Tbc*Rx(pitch) within 9.6e-14.
- Repeated xyz-only planning matched the saved acceptance run exactly (100 samples, maximum absolute difference 0).
- Both joint-planning runs reached the 100-iteration limit; convergence and localization improvement are not established.
- New rendering/registration evaluation was not part of this feature test.

Planning outputs: `/home/vboxuser/fov_ws/runs/polynomial-pitch-validation-20261209T203245Z`.
Logs: `~/fov_ws/warehouse_assets/logs/polynomial-yaw-pitch-build.log`, `polynomial-yaw-pitch-tests.log`, `polynomial-exp-utils-tests.log`, `polynomial-helper-tests.log`.

Measured export/regression details:

```json
{
  "legacy_joint": {
    "samples": 100,
    "pitch_min_deg": 0.0,
    "pitch_max_deg": 0.0,
    "max_export_matrix_error": 7.105427357601002e-14,
    "ceres_iterations": 101
  },
  "joint_yaw_pitch": {
    "samples": 100,
    "pitch_min_deg": -27.26338660151042,
    "pitch_max_deg": 34.24228799074375,
    "max_export_matrix_error": 9.592326932761353e-14,
    "ceres_iterations": 101
  },
  "xyz_only_regression": {
    "samples": 100,
    "maximum_absolute_difference": 0.0
  }
}
```
