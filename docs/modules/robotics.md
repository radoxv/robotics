# Module `robotics` (V6 surface: `robotics`)

Root Layer-0 module (`robotics.v`, error codes `220000..220099`). Provides
explicit coordinate conventions, freshness policy, absence-preserving joint
states, digest-stamped sensor frames, SE(3) composition helpers reusing
`geometry.spatial`, and `ClockSync` delegating directly to `wire.timesync`.

## Honest Guarantee Boundaries

- `has_physical_actuation_authority() == false`
- `allows_implicit_unit_conversion() == false`
- Does not re-implement NTP/PTP synchronization; `ClockSync` wraps
  `wire.timesync.Synchronizer` directly.

## Error Codes (`220000..220099`)

| Constant | Code | Category | Meaning |
| --- | --- | --- | --- |
| `err_invalid_config` | `220001` | `.invalid_input` | Invalid config or policy |
| `err_uninitialized` | `220002` | `.invalid_input` | Zero-value or destroyed handle |
| `err_invalid_input` | `220003` | `.invalid_input` | Invalid identifier, NaN/Inf, bad unit or payload |
| `err_frame_mismatch` | `220004` | `.conflict` | Incompatible coordinate frames |
| `err_unit_mismatch` | `220005` | `.conflict` | Incompatible physical units |
| `err_clock_domain_mismatch` | `220006` | `.conflict` | Cross-clock-domain time comparison |
| `err_stale_data` | `220007` | `.timeout` | Observation age exceeds `max_age` |
| `err_unusable_quality` | `220008` | `.invalid_input` | Quality rejected by `UsabilityPolicy` |
| `err_future_timestamp` | `220009` | `.invalid_input` | `observed_at` exceeds `now` |
| `err_duplicate_joint` | `220010` | `.conflict` | Duplicate joint name in `JointState` |
| `err_limit_exceeded` | `220011` | `.limit_exceeded` | Exceeded configured capacity or byte ceiling |
| `err_buffer_too_small` | `220012` | `.invalid_input` | Caller `dst` buffer undersized (atomic) |
| `err_not_found` | `220013` | `.not_found` | Requested joint or entry missing |
| `err_sync_failed` | `220014` | `.unavailable` | Underlying `wire.timesync` error |

## Public API Summary

- Constants & predicates: `version = '0.4.0'`, `has_physical_actuation_authority()`, `allows_implicit_unit_conversion()`.
- Enums: `Convention` (`.unset`, `.rep103_enu`, `.ned`), `JointKind` (`.unset`, `.revolute`, `.continuous`, `.prismatic`, `.fixed`).
- Policies: `FreshnessPolicy` (`max_age`, `usability`, `.validate() !`).
- Types: `JointSample` (explicit `has_position`/`has_velocity`/`has_effort` — absence != zero), `JointState` (owning; `new_joint_state`, `at`, `find`, `is_fresh_at`, `require_fresh_at`, `clone`, `destroy`), `SensorFrame` (owning; `new_sensor_frame`, `payload_view`, `payload_digest`, `copy_payload_into`, `age_at`, `is_fresh_at`, `require_fresh_at`, `clone`, `destroy`), `ClockSync` (owning wrapper over `wire.timesync.Synchronizer`; `new_clock_sync`, `poll`, `ingest_sample`, `status`, `is_locked_and_within`, `destroy`).
- Spatial helpers: `new_frame_id`, `transform_point`, `transform_pose`, `check_freshness`.
