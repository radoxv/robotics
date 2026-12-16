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
- Types & functions: `EpisodeSample` (`new_present_sample`, `new_missing_sample` rejecting `.unset`/`.ok`), `Episode` (`new_episode`, versioned `v2` SHA-256 digest `robotics.dataset.episode.v2` encoding full `SampleTime` including `wall()` on `.wall_utc`/correlated clocks and `SensorFrame` metadata), `DatasetManifest` (`new_dataset_manifest`, `encode_into`, `decode_manifest`), `SplitAssignment`, `SplitSummary` (`dataset_digest`, `verify_episodes_in_split`), `Dataset` (`new_dataset`, `add_episode`, `episode_count`, `episode_at`, `manifest_clone`, `snapshot_digest`, `verify_split_matches`, `assign_splits` using adaptive stable natural-run merge sorting for `.chronological_group_cut` with zero-allocation single-run fast paths and exact `SplitSummary`/`dataset_digest` parity, `destroy`), `verify_no_leakage`, `verify_assignments_no_leakage` (rejecting both cross-split groups and duplicate `episode_id`).

## Digest Format Reference (`v0.1.0` → `v2`)

- Legacy `v0.1.0` reference vectors (before `v2` domain tag & full `SampleTime`/`SensorFrame` encoding):
  - `.wall_utc` missing sample (`ep-1`/`g-1`/`base_link`/`.comm_loss`): `9f4539290b5de6b102c180fc26585503a09998d9a92551068b30e4fa669614f9` (previously collided across distinct wall timestamps).
  - `.external_device(7, 1000)` present sample (`ep-dev`/`g-1`/`base_link`, payload `[0x10, 0x20, 0x30]`): `647152e81ef44c189744d6301b95e8ce645721eb741a21b2e798e6a8d0a34187`.
- `v2` (`robotics.dataset.episode.v2`) encodes full `SampleTime` (`domain`, `domain_id`, `monotonic_ns`, and `wall()` with offset/kind/frac_digits/source) plus present `SensorFrame` metadata (`sensor_id`, `source_id`, `sequence`, `quality`, `unit`, `received_at`, `payload_digest`) with checked capacity arithmetic and fallible error propagation.
