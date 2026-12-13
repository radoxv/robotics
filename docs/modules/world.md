# Module `robotics.world` (V6 surface: `robotics.world`)

Layer-5 module (`world/`, error codes `220900..220999`). Composes coherent
`WorldSnapshot`s from `robotics.scene`, `robotics.perception`, and
`robotics.localization` while strictly separating verified/static `WorldFact`s
from probabilistic `WorldEstimate`s and preserving missing entity markers.

## Honest Guarantee Boundaries

- `fabricates_missing_observations() == false`
- `merges_estimates_as_ground_truth() == false`
- `scene` and `observations` retain their own semantic ownership; estimates are
  never silently promoted into facts.

## Error Codes (`220900..220999`)

| Constant | Code | Category | Meaning |
| --- | --- | --- | --- |
| `err_invalid_config` | `220901` | `.invalid_input` | Invalid `WorldConfig` |
| `err_uninitialized` | `220902` | `.invalid_input` | Zero-value or destroyed model/snapshot |
| `err_invalid_input` | `220903` | `.invalid_input` | Invalid entity ref, fact, or estimate |
| `err_clock_domain_mismatch` | `220904` | `.conflict` | Input clock domain mismatches world clock domain |
| `err_stale_observation` | `220905` | `.timeout` | Observation exceeds `max_observation_age` |
| `err_origin_mismatch` | `220906` | `.conflict` | Attempted to record probabilistic origin as a fact or vice versa |
| `err_limit_exceeded` | `220907` | `.limit_exceeded` | Exceeded entity, fact, or estimate ceiling |
| `err_duplicate_entity` | `220908` | `.conflict` | Duplicate entity identifier in strict insert |
| `err_not_found` | `220909` | `.not_found` | Requested entity not present |

## Public API Summary

- Enums: `EntityOrigin` (`.unset`, `.scene_static_fact`, `.sensor_observed_fact`, `.perception_probabilistic_estimate`, `.localization_estimate`).
- Config: `WorldConfig` (`.validate() !`).
- Types: `EntityRefSpec` (`.validate() !`), `EntityRef`, `WorldFactSpec` (`.validate() !`), `WorldFact` (`pose`, `bounds`, `frame`, `origin`, `observed_at`, `quality`), `WorldEstimate` (`label`, `confidence`, `bounds`, `frame`, `observed_at`, `quality`, `drift`), `ObservationSet`, `WorldSnapshot` (`convention`, `revision`, `scene_revision`, `snapshot_at`, `digest`, `fact_count`, `estimate_count`, `missing_count`, `fact_at`, `estimate_at`, `missing_at`, `find_fact`, `find_estimate`, `is_fresh_at`, `destroy`), `WorldModel` (`new_world_model`, `sync_scene_snapshot`, `record_observed_fact`, `ingest_perception_report`, `update_localization`, `mark_entity_missing`, `snapshot`, `revision`, `destroy`).
