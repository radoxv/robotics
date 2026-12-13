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

## Public API Summary

- Enums: `ReplayOrder` (`.unset`, `.recorded_sequence`, `.observed_time_monotonic`), `AuthMode` (`.unset`, `.unauthenticated_digest_only`, `.hmac_sha256_authenticated`).
- Config: `RecordingConfig` (`.validate() !`).
- Types: `Recording` (`open_recording_memory`, `open_recording_file`, `append`, `sync`, `len`, `digest`, `open_cursor`, `close`, `destroy`), `ReplayCursor` (`next`, `report`, `virtual_now_ns`, `position`, `destroy`), `ReplayReport`.
