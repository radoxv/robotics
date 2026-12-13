# Module `robotics.frames` (V6 surface: `robotics.frames`)

Layer-1 module (`frames/`, error codes `220100..220199`). Implements an acyclic
temporal coordinate-frame forest (`TransformTree`) and uncertainty-carrying
`TimedTransform` over `geometry.spatial` and `observations.provenance`.

## Honest Guarantee Boundaries

- `allows_silent_extrapolation() == false`
- Never fabricates transforms outside an edge's observed `[t_min, t_max]` window.
- Rejects cycles, self-edges, and multi-parent graphs atomically.

## Error Codes (`220100..220199`)

| Constant | Code | Category | Meaning |
| --- | --- | --- | --- |
| `err_invalid_config` | `220101` | `.invalid_input` | Invalid `TreeConfig` |
| `err_uninitialized` | `220102` | `.invalid_input` | Zero-value or destroyed tree/transform |
| `err_invalid_input` | `220103` | `.invalid_input` | Invalid frame, transform, or time |
| `err_cycle_detected` | `220104` | `.conflict` | Edge would create a cycle or self-loop |
| `err_parent_conflict` | `220105` | `.conflict` | Child frame already bound to another parent |
| `err_frame_not_found` | `220106` | `.not_found` | Frame or path between frames missing |
| `err_extrapolation_forbidden` | `220107` | `.conflict` | Query time lies outside `[t_min, t_max]` |
| `err_clock_domain_mismatch` | `220108` | `.conflict` | Cross-clock-domain update or lookup |
| `err_non_monotonic_time` | `220109` | `.conflict` | Edge timestamp regressed |
| `err_unit_mismatch` | `220110` | `.conflict` | Transform unit != tree unit |
| `err_limit_exceeded` | `220111` | `.limit_exceeded` | Exceeded `max_frames` or `max_chain_depth` |
| `err_stale_transform` | `220112` | `.timeout` | Edge age at lookup exceeds `max_age` |

## Public API Summary

- Enums: `LookupPolicy` (`.unset`, `.exact_only`, `.interpolate_linear_slerp`, `.nearest_within_tolerance`).
- Config: `TreeConfig` (`.validate() !`).
- Types: `TimedTransform` (owning; `new_timed_transform`, `new_timed_transform_with_uncertainty`, `transform`, `observed_at`, `quality`, `has_uncertainty`, `uncertainty_copy`, `clone`, `destroy`), `LookupResult` (0-heap value with `transform`, `at`, `quality`, `hop_count`, `interpolated`, `max_edge_age`), `TransformTree` (heap-stable mutex; `new_transform_tree`, `register_static`, `update_transform`, `lookup`, `can_transform`, `frame_count`, `edge_count`, `destroy`).
