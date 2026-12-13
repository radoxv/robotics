# Module `robotics.safety` (V6 surface: `robotics.safety`)

Layer-6 module (`safety/`, error codes `221400..221499`). Provides a fail-closed
observation and policy-audit interface (`SafetyObserver`, `SafetyStatus`,
`SafetyDecision`, `SafetyDiagnostic`) toward independent safety supervisors,
reusing `security.policy.authorize` and hash-chained `security.AuditLog`.

## Honest Guarantee Boundaries

- `is_safety_critical_controller() == false`
- `allows_policy_bypass() == false`
- `certifies_iso10218() == false`
- Never implements a safety-critical control loop; any missing, stale,
  degraded, e-stopped, or fault-latched supervisor state fails closed.

## Error Codes (`221400..221499`)

| Constant | Code | Category | Meaning |
| --- | --- | --- | --- |
| `err_invalid_config` | `221401` | `.invalid_input` | Invalid `SupervisorConfig` or `PolicySet` |
| `err_uninitialized` | `221402` | `.invalid_input` | Zero-value or destroyed observer/status |
| `err_invalid_input` | `221403` | `.invalid_input` | Invalid `SafetyStatus`, request, or world snapshot |
| `err_clock_domain_mismatch` | `221404` | `.conflict` | Cross-clock-domain status or query |
| `err_non_monotonic_time` | `221405` | `.conflict` | Supervisor status timestamp regressed |
| `err_fault_latched` | `221406` | `.conflict` | Cannot clear `.fault_latched` without explicit supervisor reset |
| `err_audit_failed` | `221407` | `.corrupt` | Audit log write or hash-chain verification failed |
| `err_limit_exceeded` | `221408` | `.limit_exceeded` | Exceeded diagnostic history ceiling |
| `err_unauthorized` | `221409` | `.conflict` | Missing supervisor capability right on bound `CapabilityRegistry` |

## Public API Summary

- Constants & helpers: `right_supervisor_write`, `right_supervisor_reset`, `scope_for_supervisor(tenant_id) !string`.
- Enums: `SafetyState` (`.unset`, `.unknown_fail_closed`, `.nominal_observed`, `.reduced_speed_advised`, `.stop_required`, `.fault_latched`), `SupervisorOrigin` (`.unset`, `.independent_plc`, `.external_safety_relay`, `.certified_watchdog`, `.simulation_supervisor`).
- Config & specs: `SafetyStatusSpec` (`.validate() !`), `SupervisorConfig` (`.validate() !`; binds `CapabilityRegistry` and `security.policy.PolicySet`).
- Types: `SafetyStatus` (`new_safety_status`, `evaluate_at`, `is_permissive_at`, `clone`, `destroy`), `SafetyDiagnostic` (`clone`, `destroy`), `SafetyDecision`, `SafetyObserver` (`new_safety_observer`, `ingest_supervisor_status`, `reset_latched_fault`, `status`, `evaluate_action`, `diagnostic_count`, `diagnostic_at`, `verify_audit_chain`, `destroy`).
