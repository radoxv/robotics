# Module `robotics.sensors` (V6 surface: `robotics.sensors`)

Layer-2 module (`sensors/`, error codes `220400..220499`). Provides
capability-gated sensor acquisition (`Sensor`, `SensorDriverRef`), versioned
`Calibration` validity tracking, and `CalibratedFrame` binding `robotics.SensorFrame`
with calibration provenance and extrinsics.

## Honest Guarantee Boundaries

- `accesses_hardware_directly() == false`
- `trusts_uncalibrated_frames_silently() == false`
- Hardware bus/device I/O lives behind caller-supplied `SensorDriverRef`.

## Error Codes (`220400..220499`)

| Constant | Code | Category | Meaning |
| --- | --- | --- | --- |
| `err_invalid_config` | `220401` | `.invalid_input` | Invalid `SensorConfig` or `SensorDriverRef` |
| `err_uninitialized` | `220402` | `.invalid_input` | Zero-value or destroyed sensor or calibration |
| `err_invalid_input` | `220403` | `.invalid_input` | Invalid calibration, scope, or raw reading metadata |
| `err_unauthorized` | `220404` | `.conflict` | Capability token denied on bound `CapabilityRegistry` |
| `err_calibration_expired` | `220405` | `.timeout` | Calibration expired under `.require_valid_calibration` |
| `err_calibration_regression` | `220406` | `.conflict` | Non-monotonic calibration version update |
| `err_clock_domain_mismatch` | `220407` | `.conflict` | Cross-clock-domain reading or calibration timestamp |
| `err_stale_frame` | `220408` | `.timeout` | Sensor reading exceeds `max_frame_age` |
| `err_non_monotonic_sequence` | `220409` | `.conflict` | Sensor sequence regressed |
| `err_limit_exceeded` | `220410` | `.limit_exceeded` | Driver reported bytes exceeding `max_payload_bytes` |
| `err_driver_failed` | `220411` | `.unavailable` | External `SensorDriverRef` callback failed |
| `err_canceled` | `220412` | `.canceled` | Context canceled before/during read |
| `err_deadline_exceeded` | `220413` | `.timeout` | Context deadline exceeded |

## Public API Summary

- Constants & helpers: `right_read`, `right_write`, `scope_for_sensor(tenant_id, sensor_id) !string`.
- Enums: `SensorModality` (`.unset`, `.lidar_2d`, `.lidar_3d`, `.camera_rgb`, `.camera_depth`, `.imu`, `.encoder`, `.force_torque`, `.gnss`), `CalibrationPolicy` (`.unset`, `.require_valid_calibration`, `.allow_degraded_uncertain`).
- Types: `Calibration` (`new_calibration`, `is_valid_at`, `calibration_id`, `sensor_frame`, `mount_frame`, `calibrated_at`, `copy_intrinsics_into`, `version`, `digest`, `extrinsic`, `clone`, `destroy`), `RawReadingMeta`, `SensorDriverRef` (`.validate() !`), `SensorConfig` (`.validate() !`), `CalibratedFrame` (`new_calibrated_frame`, `sensor_frame_ref`, `sensor_frame_clone`, `calibration_version`, `calibration_digest`, `extrinsic`, `is_calibration_degraded`, `clone`, `destroy`), `Sensor` (`new_sensor`, `read`, `update_calibration`, `register_extrinsic`, `calibration_version`, `destroy`).
