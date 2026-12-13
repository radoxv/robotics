# Changelog

All notable changes to `radoxv/robotics` are documented in this file.

## [Unreleased]

- No unreleased changes since `0.1.0`.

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
