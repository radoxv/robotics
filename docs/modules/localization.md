# Module `robotics.localization` (V6 surface: `robotics.localization`)

Layer-4 module (`localization/`, error codes `220800..220899`). Provides
canonical `PoseEstimate` wrapping `observations.Estimate[spatial.Pose]`,
explicit `LocalizationStatus` (`.unknown`, `.tracking`, `.degraded`, `.stale`,
`.lost`), stateful `Localizer` fused via `robotics.fusion`, and offline
trajectory `QualityReport` evaluation.

## Honest Guarantee Boundaries

- `guarantees_global_convergence() == false`
- Never hides uncertainty, stale poses, or tracking loss; offline trajectory
  evaluation requires ground-truth reference poses.

## Error Codes (`220800..220899`)

| Constant | Code | Category | Meaning |
| --- | --- | --- | --- |
| `err_invalid_config` | `220801` | `.invalid_input` | Invalid `LocalizationConfig` |
| `err_uninitialized` | `220802` | `.invalid_input` | Zero-value or destroyed localizer/estimate |
| `err_invalid_input` | `220803` | `.invalid_input` | NaN/Inf std/confidence, empty dataset, mismatched lengths |
| `err_frame_mismatch` | `220804` | `.conflict` | Pose or map frame mismatches configured `map_frame` |
| `err_unit_mismatch` | `220805` | `.conflict` | Pose unit mismatches configured `unit` |
| `err_clock_domain_mismatch` | `220806` | `.conflict` | Cross-clock-domain observation or query |
| `err_non_monotonic_time` | `220807` | `.conflict` | Pose update timestamp regressed |
| `err_stale_map` | `220808` | `.timeout` | Referenced `MapRef` is stale |
| `err_future_timestamp` | `220809` | `.invalid_input` | Estimate timestamp lies in future relative to `now` |

## Public API Summary

- Enums: `LocalizationState` (`.unset`, `.unknown`, `.tracking`, `.degraded`, `.stale`, `.lost`).
- Config: `LocalizationConfig` (`.validate() !`).
- Types: `PoseEstimate` (`new_pose_estimate`, `new_unknown_pose_estimate`, `pose`, `frame`, `sample_time`, `quality`, `uncertainty_copy`, `is_fresh_at`, `clone`, `destroy`), `LocalizationStatus`, `QualityReport`, `Localizer` (`new_localizer`, `update_pose`, `fuse_update`, `mark_lost`, `observe`, `latest_estimate_clone`, `destroy`).
- Functions: `evaluate_trajectory(dataset_id, estimates, references, tol) !QualityReport`.
