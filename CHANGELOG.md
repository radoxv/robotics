# Changelog

All notable changes to `radoxv/robotics` are documented in this file.

## [Unreleased]

- Add a fail-closed Linux CI gate requiring 65% line coverage in each executable library source file.

## 0.4.2

- Adopt vlint 0.5.4 and DRIFT 0.19.0, and write point-cloud transforms, voxel centroids, and replay indexes directly into caller storage.


- **Tooling (`vlint.toml`):** enable `vlint 0.3.6` rules `mem-spawn-stack-addr-leak = "error"` (`vlang/v#35004`) and `mem-uninit-voidptr-hazard = "warn"` (76/76 rules).
- **CI (`v_deps`):** sync pinned dependency refs to v0.2.2 (storage), v0.4.2 (bench), v0.4.0 (inspect), v0.3.2 (observations).
- Bump `tools/drift/cli-version` to `0.16.2` and enable `vlint 0.3.5` (74 rules: `build-prod-lto-perf`, `mem-unsafe-mut-alias-hazard`).

## 0.4.1
- **Defensive hardening across `replay`, `safety`, `frames`, `mapping`, `model`, `perception`, `fusion`, `localization`, `world`, `sensors`, `diagnostics`, and root `robotics`:**
  - `robotics.replay`: translate all `codec` reader errors inside `decode_frame_raw` to `err_corrupt_recording` (no raw `codec` error leakage on truncated/malformed RPF1/RPF2 frames) and avoid heap allocation on empty decoded identifier views under `-gc none`; enforce live clock-domain, legacy RPF1, payload-size, and ordering checks in `ReplayCursor.next()`, `verify_journal_record_step()`, and `seek_time()`; enforce canonical checkpoint-0 `journal_offset` and `prev_obs_mono`/`prev_time` consistency in `decode_time_index`; construct `header_tag` before marking `build_time_index` ownership transferred.
  - `robotics.safety`: handle `provenance.err_overflow` (> `max_i64` ns staleness) fail-closed in `evaluate_status_with_max_age` (downgrading nominal/reduced-speed to `.unknown_fail_closed` while preserving `.stop_required`/`.fault_latched`/`estop_engaged`); prevent equal-timestamp nominal-quality status from relaxing a non-nominal fail-closed status or extending `max_age`.
  - `robotics.frames`: add `nil` pointer guard in `TransformTree.update_transform`; handle wide timestamp spans (> `max_i64` ns, including `wall_utc`) with dual-endpoint weights (`w0 = d1/dt`, `w1 = d0/dt`) in `resolve_edge_at` under `.nearest_within_tolerance` and `.interpolate_linear_slerp`; translate overflowing `geometry`/`spatial` transform errors to `frames.err_invalid_input`.
  - `robotics.mapping`: reject strictly negative coordinates (`wx < origin_x || wy < origin_y`) before division in `OccupancyView.world_to_cell` and `OccupancyMap.integrate_point_cloud` so negative subnormal underflow (`-0.0`) never maps to cell `0`; fail closed with `err_out_of_bounds` when `cell_to_world` overflows `f64`.
  - `robotics.model`: reject trailing XML elements after `</robot>`, nested `<link>`/`<joint>` inside active `<link>`/`<joint>` (while preserving ROS 2 `<ros2_control>`/`<gazebo>` extension wrappers), and self-closing `<inertial/>` state leakage in `parse_urdf_subset`; enforce finite measurements and affine unit offset matching in `validate_joint_state`.
  - `robotics.fusion`: use overflow-safe `math.hypot(sqrt(v0), sqrt(v1))` for pair Mahalanobis denominators, anchor `x_ref`/`(rx, ry, rz)` at the minimum-variance active sample for permutation-invariant precision, reject non-finite residual summaries, compute overflow-safe fallback `chi_sq`/scaled `rms` (preserving bit-exact fast-path on ordinary inputs), and fix error-path `unc` cleanup in `fuse_scalar`.
  - Systemic `provenance.err_overflow` (> `max_i64` ns) staleness handling across `robotics`, `mapping`, `perception`, `world`, `fusion`, `localization`, `sensors`, and `diagnostics`, plus overflow-safe fallback scaled `ate_rmse` in `localization.evaluate_trajectory`.
  - Add adversarial Timsort comparator & genuine 4-run merge-collapse regression tests in `dataset/dataset_test.v`.

## 0.4.0

- **`robotics.replay` authenticated sparse time index & verified `seek_time` (`AD-84`):**
  - Add `TimeIndexConfig`, `ReplayTimeIndex`, `err_buffer_too_small` (`221113`),
    `Recording.build_time_index`, `Recording.verify_time_index`,
    `Recording.seek_time`, `ReplayCursor.seek_time` (error-atomic), and
    `RTX1` canonical serialization (`ReplayTimeIndex.encode_into`,
    `decode_time_index`, `encoded_size`), strictly restricted to
    `.observed_time_monotonic` recordings on monotonic clock domains (failing
    closed with `err_order_violation` on `.recorded_sequence` and
    `err_clock_domain_mismatch` on `.wall_utc`).
  - Authenticate every checkpoint and index header with constant-time
    HMAC-SHA256 (`.hmac_sha256_authenticated`) or SHA-256
    (`.unauthenticated_digest_only`, never claiming `is_authenticated() == true`)
    covering the complete cursor state (`pos`, `journal_offset`,
    `frame_obs_mono_ns`, `frames_val`, `seq_gaps`, `time_gaps`, `max_gap_ns`,
    `divergences`, `prev_seq`, `prev_time`, `VirtualClock` state & config),
    cumulative `full_record_digest`, and chained `prev_tag`, without copying
    `auth_key`.
  - Verify header tag, every binary-search pivot checkpoint (`O(log C)`),
    chosen and neighbor checkpoints, and scanned suffix records (`<= stride`)
    before returning a cursor positioned at the first frame with
    `observed_at >= target_ns`, achieving `O(log C + stride)` verified time
    seeking with exact frame, `VirtualClock`, and `ReplayReport` parity
    against sequential replay from offset 0 (`produces_physical_effects() == false`).
  - Upgrade `ReplayCursor.next()` and `scan_recovered_journal()` to `O(1)`
    direct journal-offset reads (`storage.journal.Journal.read_at`) with
    explicit sequence/kind verification and checked offset arithmetic.
- **`robotics.dataset` adaptive natural-run merge sort for chronological group splits (`AD-85`):**
  - Replace fixed `width = 1` bottom-up merge in `sort_group_buckets_stable`
    with Timsort-style natural-run detection (strictly-descending reversal only
    to preserve stability on equal keys), zero-allocation single-run fast paths
    for already-sorted and strictly-reversed timelines, stable binary insertion
    for short runs, Auger-Nicaud-Pivoteau 4-run merge collapse with binary
    prefix/suffix trimming and half-sized scratch, and direct `orig_idx` split
    mapping eliminating `group_slots` hash-table rebuilds in `assign_splits`
    while preserving 100% bit-exact group ordering, `SplitSummary`,
    `dataset_digest`, and zero-leakage guarantees.

## 0.3.0

- **`robotics.mapping` deterministic 3D voxel-grid centroid downsampling (`AD-83`):**
  - Add `VoxelDownsampleConfig`, `required_voxel_memory_bytes`, `voxel_downsample`,
    and self-alias-safe error-atomic `voxel_downsample_into`, plus read-only
    `PointCloud` metadata/intensity accessors (`quality`, `max_age`,
    `has_intensities`, `intensity_at`).
  - Index 3D cells strictly via IEEE-754 binary64 `math.floor(c / resolution)`
    (with negative quotient-underflow handling so strictly negative values never
    merge into voxel `0`), failing closed on non-positive/non-finite `resolution`,
    non-finite coordinates/intensities, quotient overflow, or coordinates
    exceeding exact binary64 integer representability (`|floor(c / res)| > 2^53 - 1`)
    before any float-to-`i64` cast.
  - Guarantee bit-exact permutation invariance across input point orderings via
    per-call keyed SplitMix64 hash grouping with long-probe reseeding, canonical
    `(vx, vy, vz)` voxel sorting, and canonical within-cell `(x, y, z, intensity)`
    sorting prior to compensated Neumaier centroid reduction (power-of-two `2^-40`
    scaled for extreme spans `> 1e290`, unshifted `f64` Neumaier for mixed-sign
    `f32` intensities, clamped to each cell's observed `[min, max]` span so every
    centroid stays within its own voxel cell and every cell point lies within
    `sqrt(3) * resolution`).
  - Enforce explicit `max_voxels` and ABI payload `max_memory_bytes` ceilings
    (excluding V runtime/allocator headers, matching `PointCloudConfig` and
    `OccupancyGridConfig`; incremental workspace payload for
    `voxel_downsample_into`, preserving `dst.max_age()` policy like
    `transform_into`) before every allocation under both GC and `-gc none`
    (0 leaks under ASan/LSan/UBSan, 0 races under ThreadSanitizer with
    `mapping/mapping_test.v` added to `make tsan`).
- **Ecosystem pins & release evidence:**
  - Sync all 27 transitive `v_deps` pins in `.github/workflows/ci.yml` to the
    latest verified ecosystem releases and enable `attach_drift_evidence: true`
    in `.github/workflows/release.yml`.

## 0.2.0

- **`robotics.dataset` versioned `v2` `Episode.digest()` & missing-sample hygiene (`F1`, `F2`, `A7`, `A9`):**
  - Introduce explicit domain-tagged `v2` digest (`robotics.dataset.episode.v2`)
    encoding full `SampleTime` (`domain`, `domain_id`, `monotonic_ns`, and
    `wall()` including UTC offset/kind/frac_digits/source on both `.wall_utc`
    and correlated monotonic/device clocks) plus present `SensorFrame` metadata
    (`sensor_id`, `source_id`, `sequence`, `quality`, `unit`, `received_at`,
    `payload_digest`), eliminating the `v0.1.0` `.wall_utc` preimage collision.
  - Propagate all digest/split writer errors (`!inspect.Digest`, zero `or {}`
    suppression) with checked capacity arithmetic across `dataset.v`,
    `sensors.v` (preserving `Calibration` digest format), and `world.v`.
  - Reject `.unset` and `.ok` in `new_missing_sample` fail-closed.
- **`robotics.replay` deterministic clock rehydration, generational `instance_id`, recovery & gap accounting (`A1`, `A8`, `F2`):**
  - Deterministically and injectively rehydrate process-local monotonic
    recordings into reserved `.external_device` IDs
    (`replayed_monotonic_domain_mask`, `replayed_monotonic_local_domain_id`,
    `replayed_monotonic_manual_prefix`) so consecutive frames and repeated
    replays share identical `ClockDomain`/`domain_id` (`replay → dataset → frames`).
    New `RPF2` recordings require `clock_domain_id < 1 << 62`; legacy `v0.1.0`
    `RPF1` journals with high-bit `.external_device` IDs remain readable
    read-only without filesystem side effects via
    `open_legacy_rpf1_recording_bytes` for migration.
  - Preserve full `clock.Timestamp` metadata in `RPF2` wire frames while
    reading legacy `RPF1` journals (rejecting non-zero absent fields on both);
    replace `voidptr` `instance_id` with an atomic monotonic counter; validate
    quality/frame/source/unit/timestamps upfront in `scan_recovered_journal`;
    count overflow gaps (`> max_i64`, computing exact `u64` wall deltas) in
    `time_gaps()` and timestamp regressions/tamper anomalies in `divergences()`.
- **`robotics.ros` lossless timestamp metadata (`A3`):**
  - Upgrade canonical `MessageAdapterRef` framing to `ROS3`, preserving
    `offset_minutes`, `offset_kind`, `frac_digits`, and `source` losslessly on
    `.wall_utc` and `.external_device` frames while disclosing monotonic domain
    remapping under `is_lossy: true`.
- **`robotics.eval` physical metric domains, finite delta, unique episode IDs, and snapshot-bound splits (`F5`, `A4`, `A5`, `A6`):**
  - Enforce explicit physical bounds across all 6 `PhysicalMetricKind`s on both
    observations and thresholds/baselines, fail closed on non-finite `delta`,
    enforce unique `episode_id` when non-empty in `ScenarioSet`, bind `SplitSummary`
    to `Dataset.snapshot_digest()` (`verify_split_matches`,
    `run_evaluation_on_dataset_split`), and reject duplicate `episode_id` in
    `verify_no_leakage` / `verify_assignments_no_leakage`.
- **Linear-time dataset/eval indexing & ThreadSanitizer (`F6`, `F7`):**
  - Replace quadratic duplicate/group/split scans in `dataset.v` and `eval.v`
    with bounded 0-leak open-addressing `[]int` tables and O(G log G) stable
    merge sort; check `bctx.Context` upfront in `run_evaluation_on_split`.
  - Add concurrent `spawn` tests for `TransformTree` and `Dataset`, a `make tsan`
    target, and `run_tsan: true` in CI.
- **Docs & DRIFT governance (`F4b`, `robotics-core`):**
  - Adopt canonical `.github/tools/check_docs.py`, resolve all 7 `README.md`
    hygiene errors, link the BOM bootstrapper in `Installation`, align `v_deps`
    to `ai@v0.1.2`, `iot@v0.1.2`, and `wire@v0.1.1`, and unpin
    `robotics-core.toml` to dynamic `v.mod` `"version_parity_ok"`.

## 0.1.0

- Complete Phase-07 implementation, adversarial hardening, and verification across
  all 17 V6 `robotics` surfaces (`220000..221699`) with dual GC / `-gc none`
  support (0 leaks under Linux GCC ASan/LSan/UBSan, 0 `vlint` diagnostics,
  17/17 DRIFT contracts / 158 cases verified):
  - Root `robotics` (`220000..220099`): REP-103/NED conventions,
    `FreshnessPolicy`, `validate_clock_domain`, per-dimension-unit `JointSample`
    / `JointState`, digest-stamped `SensorFrame`, `geometry.spatial` helpers,
    and `ClockSync` delegating to `wire.timesync`.
  - `robotics.frames` (`220100..220199`): acyclic `TransformTree` forest,
    `TimedTransform` with `observations.uncertainty.Uncertainty`, LCA
    composition, linear+SLERP interpolation strictly inside `[t0, t1]`,
    in-place equal-timestamp replacement, and zero silent extrapolation.
  - `robotics.scene` (`220200..220299`): versioned `Scene` and convention-preserving
    `SceneSnapshot` with semantic SHA-256 digests, canonical `AssetSandboxPolicy`
    / `AssetRef`, transform-endpoint validation, bounded `Mesh`, and `Material`.
  - `robotics.model` (`220300..220399`): `RobotModel`, `Link`, `InertiaSpec`,
    fail-closed `JointLimitsKind` / `JointLimits`, descriptive `JointSpec`,
    `ModelRef`, bounded DTD-rejecting URDF-subset parser with required active
    limit attributes, and static frame export.
  - `robotics.sensors` (`220400..220499`): capability-gated `Sensor` with
    canonical tenant scope validation, lock-free driver callback execution,
    versioned `Calibration`, and calibration-checked `CalibratedFrame`.
  - `robotics.perception` (`220500..220599`): non-authoritative `Analyzer`,
    `Detection` (with `detection_id`), checked-size `Segmentation`
    (`copy_data_into`), per-detection quality non-upgrade enforcement,
    `PerceptionReport`, and `ai.multimodal` decompression-bomb guards.
  - `robotics.fusion` (`220600..220699`): overflow-safe scaled
    `.independent_inverse_variance` and conservative `.covariance_intersection`
    scalar and pose fusion, Mahalanobis outlier policy on both scalar and pose
    inputs, oldest-sample timestamp preservation, missing-sample accounting,
    and `ResidualReport`.
  - `robotics.mapping` (`220700..220799`): ABI-exact RAM-bounded `OccupancyMap`
    (`required_grid_bytes`) and `OccupancyView` separating `.unknown` from
    `.free`, `MapRef`, and self-alias-safe transformable `PointCloud`.
  - `robotics.localization` (`220800..220899`): `PoseEstimate` wrapping
    `observations.Estimate[spatial.Pose]`, explicit `LocalizationStatus`,
    `Localizer`, and offline trajectory `QualityReport`.
  - `robotics.world` (`220900..220999`): convention-preserving `WorldSnapshot`
    and `WorldModel` separating `WorldFact`s (composed into `root_frame`) from
    `WorldEstimate`s, re-evaluating localization staleness on `snapshot(now)`,
    semantic SHA-256 digests, and explicit missing entities.
  - `robotics.tasks` (`221000..221099`): declarative `TaskSpec` validation
    against fresh localized `WorldSnapshot` and `ai.skills.SkillCatalog`,
    non-forgeable task-bound `CapabilityRegistry` + `security.policy.PolicySet`
    authorization (with two-phase lock release around external policy calls),
    strict FSM transitions, `TaskReport.revision()`, and zero physical dispatch.
  - `robotics.replay` (`221100..221199`): `storage.journal.Journal`-backed
    `Recording` with recording- and index-bound HMAC-SHA256 authentication,
    multi-domain recovery ordering, faithful timestamp reconstruction, and
    instance-bound `simulation.VirtualClock` fallible `ReplayCursor`.
  - `robotics.dataset` (`221200..221299`): privacy- and provenance-checked
    `DatasetManifest`, missing-sample-preserving `Episode`, exact basis-point
    `.deterministic_group_hash` / `.chronological_group_cut` splits respecting
    zero-weight partitions, and black-box `verify_assignments_no_leakage`.
  - `robotics.eval` (`221300..221399`): physical-dimension `Metric` (rejecting
    affine units) and `ScenarioSet` offline evaluator (`run_evaluation`,
    `run_evaluation_on_split`), scenario-ID outcome binding, explicit absent
    metric values, singleton-safe `MetricSummary`, and mandatory non-safety
    disclaimers.
  - `robotics.safety` (`221400..221499`): capability-authenticated
    `SafetyObserver`, equal-timestamp restrictive-state precedence, effective
    `min(status.max_age, max_status_age)` retention, two-phase lock release
    around `security.policy.authorize`, inspectable `SafetyDiagnostic` history,
    and hash-chained `security.AuditLog`.
  - `robotics.ros` (`221500..221599`): ROS 2 / micro-ROS adapter over `wire.dds`
    (`NodeRef`, `TopicRef`, `RosPublisher` / `PublishReceipt`, `RosSubscriber` /
    `AdaptedMessage`, `MessageAdapterRef`) with RxO QoS, nonzero ABI check,
    `ROS2` full-timestamp canonical framing, writer/reader bounds, and explicit
    loss disclosure.
  - `robotics.diagnostics` (`221600..221699`): read-only privacy-redacted
    `Collector`, timestamp-aware non-regressing health ingestion, `Diagnostic`,
    `EventRef`, `SubsystemHealth`, and `HealthReport` reusing
    `iot.health.HealthState` and `observe.RedactorRef`.
