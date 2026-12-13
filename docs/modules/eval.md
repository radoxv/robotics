# Module `robotics.eval` (V6 surface: `robotics.eval`)

Layer-4 module (`eval/`, error codes `221300..221399`). Provides offline
physical-AI evaluation (`ScenarioSet`, `Metric`, `EvaluationReport`,
`run_evaluation`) over physical dimensions (`kernels.units`), statistical
uncertainty intervals (`observations.uncertainty.Interval`, `kernels.stats`),
baseline regression verdicts (`ai.eval.RegressionVerdict`), and explicit
`simulation.robotics_sim.SimToRealGap` boundaries.

## Honest Guarantee Boundaries

- `certifies_real_world_safety() == false`
- `treats_sim_pass_as_field_safe() == false`
- Physical metrics are dimension-checked and strictly separated from LLM
  benchmarks; simulated passes never imply field or functional safety.

## Error Codes (`221300..221399`)

| Constant | Code | Category | Meaning |
| --- | --- | --- | --- |
| `err_invalid_config` | `221301` | `.invalid_input` | Invalid `Metric`, `ScenarioSet`, or `EvalRunnerRef` |
| `err_uninitialized` | `221302` | `.invalid_input` | Zero-value or destroyed scenario set or report |
| `err_invalid_input` | `221303` | `.invalid_input` | NaN/Inf metric value, empty model digest, length mismatch |
| `err_unit_mismatch` | `221304` | `.conflict` | Metric unit dimension incompatible with `PhysicalMetricKind` |
| `err_duplicate_id` | `221305` | `.conflict` | Duplicate scenario or metric name |
| `err_safety_claim_forbidden` | `221306` | `.conflict` | Scenario attempted to declare field safety certification |
| `err_limit_exceeded` | `221307` | `.limit_exceeded` | Exceeded scenario or metric ceiling |
| `err_runner_failed` | `221308` | `.unavailable` | External `EvalRunnerRef` returned fatal error |
| `err_canceled` | `221309` | `.canceled` | Context canceled |
| `err_deadline_exceeded` | `221310` | `.timeout` | Context deadline exceeded |

## Public API Summary

- Enums: `PhysicalMetricKind` (`.unset`, `.position_rmse` `>= 0`, `.orientation_error_rad` `[0, pi]` obs / `>= 0` thresholds, `.path_completion_ratio` `[0, 1]`, `.collision_count` integer `>= 0` obs / real `>= 0` thresholds, `.energy_joules` `>= 0`, `.control_latency_ms` `>= 0`), `MetricDirection` (`.unset`, `.lower_is_better`, `.higher_is_better`).
- Types: `Metric` (`.validate() !`), `ScenarioEntrySpec` (`.validate() !`), `ScenarioEntry`, `ScenarioSet` (enforcing unique `scenario_id` and unique `episode_id` when non-empty), `ScenarioOutcome` (`new_scenario_outcome` with explicit `has_values`), `MetricSummary` (`mean`, `min`, `max`, `std_dev`, `confidence_interval`, `unit`, `clone`, with finite `baseline_delta` guard), `EvaluationReport` (`summary_at`, `failure_at`, `model_id`, `model_digest`, `scenario_set_digest`), `EvalRunnerRef` (`.validate() !`).
- Functions: `run_evaluation(ctx, model_id, model_version, model_digest, scenarios, metrics, runner) !EvaluationReport`, `run_evaluation_on_split(...) !EvaluationReport`, `run_evaluation_on_dataset_split(ctx, mut ds, ...) !EvaluationReport` (verifying `ds.verify_split_matches(split)`).
