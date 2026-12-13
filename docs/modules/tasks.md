# Module `robotics.tasks` (V6 surface: `robotics.tasks`)

Layer-6 module (`tasks/`, error codes `221000..221099`). Provides declarative,
simulatable robotic task specifications (`TaskSpec`, `TaskState`, `TaskReport`,
`TaskCoordinator`) validated against fresh `robotics.world.WorldSnapshot`s and
`ai.skills.SkillCatalog`, gated by construction-bound
`security.capabilities.CapabilityRegistry` and explicit external
`security.Decision`.

## Honest Guarantee Boundaries

- `dispatches_physical_actuation() == false`
- `authorizes_implicitly() == false`
- Validating or authorizing a task produces an auditable `TaskReport` and state
  transition only; physical execution belongs strictly to an external certified
  controller.

## Error Codes (`221000..221099`)

| Constant | Code | Category | Meaning |
| --- | --- | --- | --- |
| `err_invalid_config` | `221001` | `.invalid_input` | Invalid `TaskConfig` |
| `err_uninitialized` | `221002` | `.invalid_input` | Zero-value or destroyed coordinator/spec |
| `err_invalid_spec` | `221003` | `.invalid_input` | Malformed `TaskSpec` or constraint bounds |
| `err_unauthorized` | `221004` | `.conflict` | Missing capability token or denied external `security.Decision` |
| `err_stale_world` | `221005` | `.timeout` | `WorldSnapshot` is stale or localization is not `.tracking` |
| `err_skill_incompatible` | `221006` | `.conflict` | `ai.skills.SkillCatalog` reported missing requirements |
| `err_invalid_transition` | `221007` | `.conflict` | Illegal `TaskStatus` FSM transition |
| `err_not_found` | `221008` | `.not_found` | Task ID not registered |
| `err_duplicate_task` | `221009` | `.conflict` | Task ID already exists |
| `err_limit_exceeded` | `221010` | `.limit_exceeded` | Exceeded `max_tasks` or `max_constraints` |
| `err_tenant_mismatch` | `221011` | `.conflict` | Task tenant mismatches coordinator tenant |

## Public API Summary

- Constants & helpers: `right_read`, `right_write`, `right_exec`, `scope_for_task(tenant_id, task_id) !string`.
- Enums: `TaskStatus` (`.unset`, `.validated`, `.authorized`, `.simulated`, `.rejected`, `.completed`, `.aborted`), `ExecutionMode` (`.unset`, `.dry_run_validate`, `.simulation_only`, `.external_dispatch_requested`).
- Types: `TaskConstraint` (`.validate() !`), `TaskSpec` (`.validate() !`), `SkillCheckContext` (`.validate() !`), `TaskState` (`reason`), `TaskReport` (`revision`, `evidence_note`), `TaskConfig` (`.validate() !`; binds `CapabilityRegistry`, `security.policy.PolicySet`, and `observe.ClockRef`), `TaskCoordinator` (`new_coordinator`, `validate_and_register`, `authorize_task`, `record_simulation`, `transition_state`, `remove_terminal_task`, `report`, `destroy`).
