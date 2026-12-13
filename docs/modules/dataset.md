# Module `robotics.dataset` (V6 surface: `robotics.dataset`)

Layer-3 module (`dataset/`, error codes `221200..221299`). Provides
provenance- and privacy-enforced sensory datasets (`Dataset`, `DatasetManifest`,
`Episode`, `EpisodeSample`, `SplitRule`, `SplitSummary`) with explicit
missing-sample markers and deterministic group-leakage-free splits reusing
`ai.eval.DatasetSplit` and `security.privacy`.

## Honest Guarantee Boundaries

- `allows_cross_split_leakage() == false`
- `strips_provenance_on_split() == false`
- Missing observations remain explicitly marked (`is_missing == true`) and are
  never silently zero-filled or dropped.

## Error Codes (`221200..221299`)

| Constant | Code | Category | Meaning |
| --- | --- | --- | --- |
| `err_invalid_config` | `221201` | `.invalid_input` | Invalid manifest, split rule, or dataset config |
| `err_uninitialized` | `221202` | `.invalid_input` | Zero-value or destroyed dataset/episode |
| `err_invalid_input` | `221203` | `.invalid_input` | Invalid episode, group ID, or sample |
| `err_privacy_violation` | `221204` | `.conflict` | Unredacted/unconsented `.pii`/`.sensitive_pii` data or public export of PII |
| `err_data_leakage` | `221205` | `.conflict` | Cross-split group leakage detected |
| `err_duplicate_episode` | `221206` | `.conflict` | Duplicate `episode_id` |
| `err_clock_domain_mismatch` | `221207` | `.conflict` | Sample or episode clock-domain mismatch |
| `err_limit_exceeded` | `221208` | `.limit_exceeded` | Exceeded `max_episodes`, `max_samples_per_episode`, or `max_bytes` |
| `err_buffer_too_small` | `221209` | `.invalid_input` | Undersized `dst` in `DatasetManifest.encode_into` (atomic) |
| `err_corrupt_manifest` | `221210` | `.corrupt` | Corrupt or tampered encoded manifest bytes |

## Public API Summary

- Enums: `SplitStrategy` (`.unset`, `.deterministic_group_hash`, `.chronological_group_cut`).
- Config & rules: `SplitRule` (`.validate() !`, exact basis points summing to `10000`), `DatasetConfig` (`.validate() !`), `EpisodeSpec` (`.validate() !`), `DatasetManifestSpec` (`.validate() !`), `SplitAssignmentSpec` (`.validate() !`).
- Types & functions: `EpisodeSample` (`new_present_sample`, `new_missing_sample`), `Episode` (`new_episode`), `DatasetManifest` (`new_dataset_manifest`, `encode_into`, `decode_manifest`), `SplitAssignment`, `SplitSummary`, `Dataset` (`new_dataset`, `add_episode`, `episode_count`, `episode_at`, `manifest_clone`, `assign_splits`, `destroy`), `verify_no_leakage`, `verify_assignments_no_leakage`.
