# Module `robotics.diagnostics` (V6 surface: `robotics.diagnostics`)

Layer-3 module (`diagnostics/`, error codes `221600..221699`). Provides
read-only robotics diagnostics and observability (`Collector`, `Diagnostic`,
`EventRef`, `SubsystemHealth`, `HealthReport`) reusing `iot.health.HealthState`
(explicit `.unknown` and `.stale`), `iot.health.DiagnosticSeverity`,
`observe.RedactorRef`, `observe.TraceId`/`SpanId`, and
`security.privacy.DataClassification`.

## Honest Guarantee Boundaries

- `replaces_safety_supervisor() == false`
- `mutates_robot_state() == false`
- Diagnostics are strictly read-only, privacy-redacted observations; monitoring
  never substitutes for independent physical safety supervision.

## Error Codes (`221600..221699`)

| Constant | Code | Category | Meaning |
| --- | --- | --- | --- |
| `err_invalid_config` | `221601` | `.invalid_input` | Invalid `DiagnosticsConfig` |
| `err_uninitialized` | `221602` | `.invalid_input` | Zero-value or destroyed collector or report |
| `err_invalid_input` | `221603` | `.invalid_input` | Invalid diagnostic input, `EventRef`, or subsystem name |
| `err_clock_domain_mismatch` | `221604` | `.conflict` | Cross-clock-domain observation or `collect(now)` |
| `err_limit_exceeded` | `221605` | `.limit_exceeded` | Exceeded `max_subsystems` or `max_diagnostics` under `.reject_new` |
| `err_not_found` | `221606` | `.not_found` | Subsystem not registered |

## Public API Summary

- Config: `DiagnosticsConfig` (`.validate() !`), `DiagnosticInput` (`.validate() !`).
- Types: `EventRef` (`new_event_ref`, `clone`, `destroy`), `Diagnostic` (`clone`, `destroy`), `SubsystemHealth` (`observed_at`, `error_count`, `warning_count`, `clone`, `destroy`), `HealthReport` (`overall_state`, `subsystem_count`, `subsystem_at`, `diagnostic_count`, `diagnostic_at`, `redacted_count`, `stale_subsystems`, `unknown_subsystems`, `replaces_safety`, `destroy`), `Collector` (`new_collector`, `register_subsystem`, `record_diagnostic`, `record_subsystem_health`, `record_sensor_frame`, `record_calibrated_frame`, `collect`, `destroy`).
