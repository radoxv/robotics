# Module `robotics.replay` (V6 surface: `robotics.replay`)

Layer-3 module (`replay/`, error codes `221100..221199`). Provides
`storage.journal.Journal`-backed sensor-frame recordings (`Recording`),
optional per-record HMAC-SHA256 authentication (`security.primitives`),
deterministic `simulation.VirtualClock` fallible cursors (`ReplayCursor`), and
gap/divergence reporting (`ReplayReport`).

## Honest Guarantee Boundaries

- `produces_physical_effects() == false`
- Replay is strictly observational and never dispatches physical actions or
  external I/O side effects.
- Fallible cursor `next() !(robotics.SensorFrame, bool)` never conflates
  corruption/tampering errors with normal EOF.

## Error Codes (`221100..221199`)

| Constant | Code | Category | Meaning |
| --- | --- | --- | --- |
| `err_invalid_config` | `221101` | `.invalid_input` | Invalid `RecordingConfig` or auth key length |
| `err_uninitialized` | `221102` | `.invalid_input` | Zero-value or destroyed recording/cursor |
| `err_invalid_input` | `221103` | `.invalid_input` | Invalid frame, offset, or clock config |
| `err_clock_domain_mismatch` | `221104` | `.conflict` | Frame clock domain mismatches recording domain |
| `err_order_violation` | `221105` | `.conflict` | Non-monotonic sequence or timestamp under declared order |
| `err_auth_failed` | `221106` | `.corrupt` | HMAC-SHA256 authentication tag verification failed |
| `err_corrupt_recording` | `221107` | `.corrupt` | Corrupt journal record, framing, or payload digest |
| `err_limit_exceeded` | `221108` | `.limit_exceeded` | Exceeded `max_frames` or `max_payload_bytes` |
| `err_closed` | `221109` | `.closed` | Operation attempted on closed recording |
| `err_io_failed` | `221110` | `.unavailable` | Underlying `storage.journal` I/O failure |
| `err_canceled` | `221111` | `.canceled` | Context canceled |
| `err_deadline_exceeded` | `221112` | `.timeout` | Context deadline exceeded |
| `err_buffer_too_small` | `221113` | `.invalid_input` | Undersized `dst` in `ReplayTimeIndex.encode_into` (atomic) |

## Public API Summary

- Constants: `replayed_monotonic_domain_mask = u64(3) << 62`, `replayed_monotonic_local_domain_id = u64(1) << 62`, `replayed_monotonic_manual_prefix = u64(1) << 63` (injective, collision-free cross-frame and cross-replay clock domain rehydration for process-local monotonic recordings; `RecordingConfig.validate` reserves bits `62..63` for new `RPF2` recordings — replayed monotonic streams cannot be re-recorded directly without mapping to a `< 1 << 62` clock ID; `RPF2` wire format preserves full `clock.Timestamp` metadata while reading legacy `RPF1` journals).
- Enums: `ReplayOrder` (`.unset`, `.recorded_sequence`, `.observed_time_monotonic`), `AuthMode` (`.unset`, `.unauthenticated_digest_only`, `.hmac_sha256_authenticated`).
- Config: `RecordingConfig` (`.validate() !`), `TimeIndexConfig` (`stride`, `max_checkpoints`, `.validate() !`).
- Types: `Recording` (`open_recording_memory`, `open_recording_file`, `open_legacy_rpf1_recording_bytes` for pure read-only recovery/migration of legacy `v0.1.0` `RPF1` journal bytes including high-bit `.external_device` IDs without filesystem mutation, `append`, `sync`, `len`, `digest`, `open_cursor`, `build_time_index`, `verify_time_index`, `seek_time`, `close`, `destroy` with atomic generational `instance_id`, contiguous event-only journal validation, and upfront recovery validation of quality/frame/source/unit/timestamps), `ReplayTimeIndex` (authenticated `RTX1` sparse checkpoint index strictly restricted to `.observed_time_monotonic` recordings on monotonic clock domains; binds full cursor state, `VirtualClock` observable time/wall/limits, cumulative `full_record_digest`, and chained constant-time HMAC-SHA256 or unkeyed SHA-256 checkpoint tags without copying `auth_key`; subsequent `append()` calls invalidate stale indexes fail-closed with `err_invalid_input`; `.unauthenticated_digest_only` never claims `is_authenticated() == true` and requires `.hmac_sha256_authenticated` for cryptographic resistance against an active index forger; `is_valid`, `checkpoint_count`, `stride`, `snapshot_len`, `is_authenticated`, `recording_digest`, `encoded_size`, `encode_into`, `decode_time_index`, `destroy`), `ReplayCursor` (`next`, `seek_time` requiring matching recording instance, immutable `snapshot_len`, and `VirtualClockConfig` and atomic on rejection, `report`, `virtual_now_ns`, `position`, `destroy` using `O(1)` journal-offset reads and reporting exact unsigned overflow time gaps and timestamp-regression/tamper divergences), `ReplayReport`.
