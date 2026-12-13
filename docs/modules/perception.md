# Module `robotics.perception` (V6 surface: `robotics.perception`)

Layer-3 module (`perception/`, error codes `220500..220599`). Provides
probabilistic multimodal perception observation wrappers (`Detection`,
`Segmentation`, `PerceptionReport`, `Analyzer`, `PerceptionProviderRef`) with
`ai.multimodal` decompression-bomb enforcement, model digests, drift tracking,
and explicit unknown classification.

## Honest Guarantee Boundaries

- `grants_physical_authority() == false`
- `produces_deterministic_ground_truth() == false`
- Probabilistic detections and segmentations never authorize physical actuation
  and never upgrade source sensor frame quality.

## Error Codes (`220500..220599`)

| Constant | Code | Category | Meaning |
| --- | --- | --- | --- |
| `err_invalid_config` | `220501` | `.invalid_input` | Invalid `PerceptionPolicy` or provider |
| `err_uninitialized` | `220502` | `.invalid_input` | Zero-value or destroyed handle |
| `err_invalid_input` | `220503` | `.invalid_input` | Invalid frame, confidence, bounds, or mask dimensions |
| `err_decompression_bomb` | `220504` | `.limit_exceeded` | Segmentation expansion violates `ai.multimodal.MediaLimits` |
| `err_stale_frame` | `220505` | `.timeout` | Input frame exceeds `max_frame_age` |
| `err_clock_domain_mismatch` | `220506` | `.conflict` | Input frame and `now` in different clock domains |
| `err_missing_model_digest` | `220507` | `.invalid_input` | Model digest missing when `require_model_digest` is set |
| `err_quality_upgrade_forbidden` | `220508` | `.conflict` | Provider attempted to upgrade input quality or strip flags |
| `err_limit_exceeded` | `220509` | `.limit_exceeded` | Exceeded `max_detections` or `max_mask_bytes` |
| `err_provider_failed` | `220510` | `.unavailable` | External perception provider failed |
| `err_canceled` | `220511` | `.canceled` | Context canceled |
| `err_deadline_exceeded` | `220512` | `.timeout` | Context deadline exceeded |
| `err_buffer_too_small` | `220513` | `.invalid_input` | Caller `dst` undersized in `Segmentation.copy_data_into` |

## Public API Summary

- Enums: `DriftStatus` (`.unset`, `.nominal`, `.drifted`, `.unknown`).
- Policy & specs: `PerceptionPolicy` (`.validate() !`), `DetectionSpec` (`.validate() !`), `SegmentationSpec` (`.validate() !`, checked overflow arithmetic), `PerceptionOutputSpec` (`.validate() !`).
- Types: `Detection` (`detection_id`, `label`, `confidence`, `bounds`, `frame`, `source_sensor_id`, `is_unknown`, `quality`, `clone`, `destroy`), `Segmentation` (`new_segmentation`, `data_len`, `copy_data_into`, `digest`, `clone`, `destroy`), `PerceptionOutput` (`new_perception_output`), `PerceptionProviderRef` (`.validate() !`), `PerceptionReport`, `Analyzer` (`new_analyzer`, `analyze`, `destroy`).
