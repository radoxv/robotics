# Module `robotics.fusion` (V6 surface: `robotics.fusion`)

Layer-3 module (`fusion/`, error codes `220600..220699`). Composes multi-sensor
observations into validated `observations.Estimate` outputs with explicit
units, clock domains, correlation policies (`.independent_inverse_variance` and
conservative `.covariance_intersection`), Mahalanobis outlier handling,
explicit missing-sample tracking, and `ResidualReport`.

## Honest Guarantee Boundaries

- `assumes_uncorrelated_without_policy() == false`
- Never treats absent samples (`has_value == false`) as `0.0`.
- Under unknown cross-correlation, callers must select `.covariance_intersection`
  to guarantee non-overconfident variance bounds.

## Error Codes (`220600..220699`)

| Constant | Code | Category | Meaning |
| --- | --- | --- | --- |
| `err_invalid_config` | `220601` | `.invalid_input` | Invalid `FusionConfig` |
| `err_uninitialized` | `220602` | `.invalid_input` | Zero-value or destroyed input/result |
| `err_invalid_input` | `220603` | `.invalid_input` | NaN/Inf, non-positive variance, empty source |
| `err_clock_domain_mismatch` | `220604` | `.conflict` | Sample clock domain != `now` clock domain |
| `err_unit_mismatch` | `220605` | `.conflict` | Sample unit != `FusionConfig.unit` |
| `err_frame_mismatch` | `220606` | `.conflict` | Sample frame != `FusionConfig.target_frame` |
| `err_skew_exceeded` | `220607` | `.conflict` | Inter-sample timestamp skew exceeds `max_skew` |
| `err_insufficient_inputs` | `220608` | `.invalid_input` | Fewer than `min_usable_inputs` usable samples |
| `err_outlier_rejected` | `220609` | `.conflict` | Outlier encountered under `.fail_on_outlier` |
| `err_limit_exceeded` | `220610` | `.limit_exceeded` | Exceeded `max_inputs` |
| `err_future_timestamp` | `220611` | `.invalid_input` | Sample timestamp lies in the future relative to `now` |

## Public API Summary

- Enums: `CorrelationPolicy` (`.unset`, `.independent_inverse_variance`, `.covariance_intersection`), `OutlierPolicy` (`.unset`, `.reject_mahalanobis`, `.downweight_huber`, `.fail_on_outlier`).
- Config: `FusionConfig` (`.validate() !`).
- Types: `FusionSample`, `FusionInput`, `ResidualEntry`, `ResidualReport`, `FusionResult`, `PoseFusionSample`, `PoseFusionResult`.
- Functions: `fuse_scalar(cfg, input) !FusionResult`, `fuse_poses(cfg, samples, now) !PoseFusionResult`.
