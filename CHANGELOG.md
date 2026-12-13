# Changelog

All notable changes to `radoxv/robotics` are documented in this file.

## [Unreleased]

- Phase 1-3 architecture, documentation, public V interfaces, and draft DRIFT
  contracts across all 17 V6 `robotics` surfaces (`220000..221699`) pending
  owner DRIFT approval and Phase-4 implementation/verification:
  - Root `robotics` (`220000..220099`): REP-103/NED conventions,
    `FreshnessPolicy`, `validate_clock_domain`, per-dimension-unit `JointSample`
    / `JointState`, digest-stamped `SensorFrame`, `geometry.spatial` helpers,
    and `ClockSync` delegating to `wire.timesync`.
  - `robotics.frames` (`220100..220199`): acyclic `TransformTree` forest,
    `TimedTransform` with `observations.uncertainty.Uncertainty`, LCA
    composition, linear+SLERP interpolation strictly inside `[t0, t1]`, and
    zero silent extrapolation.
  - `robotics.scene` (`220200..220299`): versioned `Scene` and convention-preserving
    `SceneSnapshot`, canonical `AssetSandboxPolicy` / `AssetRef`, bounded
    `Mesh`, and `Material`.
  - `robotics.model` (`220300..220399`): `RobotModel`, `Link`, `InertiaSpec`,
    fail-closed `JointLimitsKind` / `JointLimits`, descriptive `JointSpec`,
    `ModelRef`, bounded DTD-rejecting URDF-subset parser, and static frame export.
  - `robotics.sensors` (`220400..220499`): capability-gated `Sensor` with
    canonical tenant scope validation, versioned `Calibration`, scratch-buffer
    `SensorDriverRef`, and `CalibratedFrame` (`new_calibrated_frame`).
  - `robotics.perception` (`220500..220599`): non-authoritative `Analyzer`,
    `Detection` (with `detection_id`), checked-size `Segmentation`
    (`copy_data_into`), `PerceptionReport`, and `ai.multimodal` decompression-bomb
    guards.
  - `robotics.fusion` (`220600..220699`): `.independent_inverse_variance` and
    conservative `.covariance_intersection` scalar and pose fusion, Mahalanobis
    outlier policy, missing-sample accounting, and `ResidualReport`.
  - `robotics.mapping` (`220700..220799`): ABI-exact RAM-bounded `OccupancyMap`
    (`required_grid_bytes`) and `OccupancyView` separating `.unknown` from
    `.free`, `MapRef`, and transformable `PointCloud`.
  - `robotics.localization` (`220800..220899`): `PoseEstimate` wrapping
    `observations.Estimate[spatial.Pose]`, explicit `LocalizationStatus`,
    `Localizer`, and offline trajectory `QualityReport`.
  - `robotics.world` (`220900..220999`): convention-preserving `WorldSnapshot`
    and `WorldModel` separating `WorldFact`s from `WorldEstimate`s with
    explicit missing entities.
  - `robotics.tasks` (`221000..221099`): declarative `TaskSpec` validation
    against fresh `WorldSnapshot` and `ai.skills.SkillCatalog`, construction-bound
    `CapabilityRegistry` + `security.policy.PolicySet` authorization, strict FSM
    transitions, and zero physical dispatch.
  - `robotics.replay` (`221100..221199`): `storage.journal.Journal`-backed
    `Recording` with optional HMAC-SHA256 authentication and instance-bound
    `simulation.VirtualClock` fallible `ReplayCursor`.
  - `robotics.dataset` (`221200..221299`): privacy- and provenance-checked
    `DatasetManifest`, missing-sample-preserving `Episode`, exact basis-point
    `.deterministic_group_hash` / `.chronological_group_cut` splits, and
    black-box `verify_assignments_no_leakage`.
  - `robotics.eval` (`221300..221399`): physical-dimension `Metric` and
    `ScenarioSet` offline evaluator (`run_evaluation`, `run_evaluation_on_split`),
    explicit absent metric values, singleton-safe `MetricSummary`, and mandatory
    non-safety disclaimers.
  - `robotics.safety` (`221400..221499`): capability-authenticated
    `SafetyObserver`, fail-closed `SafetyStatus`, `security.policy.authorize`,
    inspectable `SafetyDiagnostic` history, and hash-chained `security.AuditLog`.
  - `robotics.ros` (`221500..221599`): ROS 2 / micro-ROS adapter over `wire.dds`
    (`NodeRef`, `TopicRef`, `RosPublisher` / `PublishReceipt`, `RosSubscriber` /
    `AdaptedMessage`, `MessageAdapterRef`) with RxO QoS, nonzero ABI check, and
    explicit loss disclosure.
  - `robotics.diagnostics` (`221600..221699`): read-only privacy-redacted
    `Collector`, `Diagnostic`, `EventRef`, `SubsystemHealth`, and `HealthReport`
    reusing `iot.health.HealthState` and `observe.RedactorRef`.
