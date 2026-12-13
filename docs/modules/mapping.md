# Module `robotics.mapping` (V6 surface: `robotics.mapping`)

Layer-2 module (`mapping/`, error codes `220700..220799`). Provides RAM-bounded
observed spatial representations: `OccupancyMap`, immutable `OccupancyView`
(strictly distinguishing `.unknown` from `.free`), `MapRef`, and bounded 3D
`PointCloud` with error-atomic `transform_into`.

## Honest Guarantee Boundaries

- `performs_motion_planning() == false`
- `treats_unknown_as_free() == false`
- Represents observed environment state only; does not plan paths or clear
  unobserved space.

## Error Codes (`220700..220799`)

| Constant | Code | Category | Meaning |
| --- | --- | --- | --- |
| `err_invalid_config` | `220701` | `.invalid_input` | Invalid grid or point-cloud config |
| `err_uninitialized` | `220702` | `.invalid_input` | Zero-value or destroyed map/cloud |
| `err_invalid_input` | `220703` | `.invalid_input` | NaN/Inf coordinates, invalid state, or negative delta |
| `err_out_of_bounds` | `220704` | `.invalid_input` | Cell or world coordinate outside map bounds |
| `err_memory_limit_exceeded` | `220705` | `.limit_exceeded` | Allocation exceeds `max_memory_bytes` or overflows |
| `err_frame_mismatch` | `220706` | `.conflict` | Cloud/transform frame mismatches map frame |
| `err_unit_mismatch` | `220707` | `.conflict` | Cloud/transform unit mismatches map unit |
| `err_stale_map` | `220708` | `.timeout` | Map or cloud age exceeds `max_age` |
| `err_clock_domain_mismatch` | `220709` | `.conflict` | Cross-clock-domain update or freshness check |
| `err_limit_exceeded` | `220710` | `.limit_exceeded` | Exceeded `max_points` |
| `err_buffer_too_small` | `220711` | `.invalid_input` | Destination `PointCloud` capacity too small (atomic) |

## Public API Summary

- Enums: `CellState` (`.unset`, `.unknown`, `.free`, `.occupied`).
- Config & helpers: `required_grid_bytes(width, height) !u64` (ABI-exact `sizeof(CellState) + sizeof(f32)` + `max_int` guard), `OccupancyGridConfig` (`.validate() !`), `PointCloudConfig` (`.validate() !`).
- Types: `OccupancyCounts`, `MapRef`, `OccupancyView` (`cell_at`, `world_to_cell`, `cell_to_world`, `unit`, `resolution`, `origin`, `counts`, `is_fresh_at`, `destroy`), `PointCloud` (`new_point_cloud`, `push_point`, `point_at`, `bounds`, `memory_bytes`, `is_fresh_at`, `transform_into`, `destroy`), `OccupancyMap` (`new_occupancy_map`, `update_cell_log_odds`, `set_cell_state`, `integrate_point_cloud`, `snapshot`, `map_ref`, `morton_key`, `destroy`).
