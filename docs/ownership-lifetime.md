# Ownership, Lifetime (`-gc none`) & Error Atomicity — `radoxv/robotics`

`radoxv/robotics` compiles and runs under both default Boehm GC and `-gc none`,
and is designed and gated for **0 leaks** under Linux GCC ASan/LSan/UBSan
(`make lsan` and `make ext-probe`) and **0 diagnostics** under `vlint`
(`make lint`).

## 1. Ownership & Teardown Rules

- **Borrowed inputs & explicit rollback:** constructors and mutators borrow
  caller-supplied strings, byte slices, and config structs for the duration of
  the call and deep-clone retained data with explicit rollback guards
  (`mut ok := false; defer { if !ok { ... } }`) so rejected calls leak 0 bytes.
- **Heap-stable mutex handles:** every synchronized single-owner container
  (`frames.TransformTree`, `scene.Scene`, `sensors.Sensor`,
  `mapping.OccupancyMap`, `localization.Localizer`, `world.WorldModel`,
  `tasks.TaskCoordinator`, `replay.Recording`, `dataset.Dataset`,
  `safety.SafetyObserver`, `ros.NodeRef`, `diagnostics.Collector`) allocates its
  `sync.Mutex` and mutable state in a heap-allocated `*State` struct so moving
  the handle by value never copies an initialized POSIX `pthread_mutex_t`.
- **Zero-leak callback scratch & owned constructors:**
  - `sensors.SensorDriverRef` writes raw sensor payloads into a sensor-owned
    pre-sized scratch buffer `mut dst []u8` and returns a 0-heap `RawReadingMeta`.
  - External callbacks that construct owned payloads (`perception.PerceptionProviderRef`,
    `eval.EvalRunnerRef`, `ros.MessageAdapterRef`) use public owned constructors
    so teardown ownership is unambiguous across module boundaries.
- **Borrowed `*Ref` & construction-bound authority lifetimes:** callers must
  keep bound `CapabilityRegistry`, `security.policy.PolicySet`,
  `observe.ClockRef`, `observe.RedactorRef`, `wire.timesync.TimesyncProviderRef`,
  and `*ProviderRef`/`*DriverRef`/`*AdapterRef` backing objects at stable
  addresses until every dependent handle has called `destroy()`.
- **Pre-sized owned buffers:** every dynamic `[]T` that retains heap strings or
  owned structs sets `.noslices` and pre-sizes `cap` upfront to prevent
  `mem-append-uncapped-alloc` leaks under `-gc none`.

### Owning Types Requiring `destroy()` Under `-gc none`

| Module | Owning handles & owning values (`destroy()`) |
| --- | --- |
| `robotics` | `JointSample`, `JointState`, `SensorFrame`, `ClockSync` |
| `robotics.frames` | `TimedTransform`, `TransformTree` |
| `robotics.scene` | `AssetRef`, `Material`, `Mesh`, `SceneNode`, `SceneSnapshot`, `Scene` |
| `robotics.model` | `ModelRef`, `Link`, `JointSpec`, `RobotModel` |
| `robotics.sensors` | `Calibration`, `CalibratedFrame`, `Sensor` |
| `robotics.perception` | `Detection`, `Segmentation`, `PerceptionOutput`, `PerceptionReport`, `Analyzer` |
| `robotics.fusion` | `ResidualEntry`, `ResidualReport`, `FusionResult`, `PoseFusionResult` |
| `robotics.mapping` | `MapRef`, `OccupancyView`, `PointCloud`, `OccupancyMap` |
| `robotics.localization` | `PoseEstimate`, `LocalizationStatus`, `QualityReport`, `Localizer` |
| `robotics.world` | `EntityRef`, `WorldFact`, `WorldEstimate`, `ObservationSet`, `WorldSnapshot`, `WorldModel` |
| `robotics.tasks` | `TaskState`, `TaskReport`, `TaskCoordinator` |
| `robotics.replay` | `Recording`, `ReplayCursor`, `ReplayReport`, `ReplayTimeIndex` |
| `robotics.dataset` | `EpisodeSample`, `Episode`, `DatasetManifest`, `SplitAssignment`, `SplitSummary`, `Dataset` |
| `robotics.eval` | `ScenarioEntry`, `ScenarioSet`, `ScenarioOutcome`, `MetricSummary`, `EvaluationReport` |
| `robotics.safety` | `SafetyStatus`, `SafetyDiagnostic`, `SafetyDecision`, `SafetyObserver` |
| `robotics.ros` | `NodeRef`, `TopicRef`, `ConversionReport`, `PublishReceipt`, `AdaptedMessage`, `RosPublisher`, `RosSubscriber` (destroy child endpoints BEFORE `NodeRef`) |
| `robotics.diagnostics` | `EventRef`, `Diagnostic`, `SubsystemHealth`, `HealthReport`, `Collector` |

### Borrowed Input Descriptors (No `destroy()`)

`JointSampleSpec`, `JointStateConfig`, `SensorFrameSpec`, `AssetRefSpec`,
`MaterialSpec`, `MeshSpec`, `SceneNodeSpec`, `SceneConfig`, `ModelRefSpec`,
`LinkSpec`, `JointSpecInput`, `CalibrationSpec`, `SensorConfig`,
`DetectionSpec`, `SegmentationSpec`, `PerceptionOutputSpec`, `FusionSample`,
`FusionInput`, `PoseFusionSample`, `EntityRefSpec`, `WorldFactSpec`,
`WorldConfig`, `TaskConstraint`, `TaskSpec`, `SkillCheckContext`, `TaskConfig`,
`RecordingConfig`, `EpisodeSpec`, `DatasetManifestSpec`, `SplitAssignmentSpec`,
`DatasetConfig`, `Metric`, `ScenarioEntrySpec`, `SafetyStatusSpec`,
`SupervisorConfig`, `NodeConfig`, `EventRefSpec`, `DiagnosticInput`,
`DiagnosticsConfig`, and all `*Ref` callback vtables borrow caller storage for
the duration of the call and require no `destroy()`.

### Pure Inline Value Types (0 Heap Allocations)

`robotics.FreshnessPolicy`, `frames.LookupResult`, `frames.TreeConfig`,
`model.ParseLimits`, `model.InertiaSpec`, `model.JointLimits`,
`sensors.RawReadingMeta`, `mapping.OccupancyCounts`, `mapping.VoxelDownsampleConfig`,
`dataset.SplitRule`, and all enum discriminants allocate 0 bytes.

## 2. V 0.5.3 `-gc none` Safeguards

- All domain errors use `base.errors.new_literal(code, category, '...')` with
  disjoint codes in `220000..221699`; release caught errors with
  `base.errors.destroy_error(err)`.
- Methods with receiver `&T` avoid returning `!R` containing raw pointers or
  `voidptr` (preventing V 0.5.3 `vlang/v#33658` heap-promotion leaks).
- No `vlib/log`, `os.stat`, or `os.mmap_open` calls appear in production or test
  code; file-backed replay delegates to `storage.journal.Journal` and uses
  `os.temp_dir()` for isolated test artifacts.
- `make ext-probe` compiles an external consumer under `-W`, `-no-skip-unused`,
  and `-W -gc none` ASan/LSan/UBSan to verify transitive generic instantiation
  (including `storage.journal` internal maps).

## 3. Error Atomicity & Concurrency Contract

- Every `*_into(..., mut dst)` function validates inputs and `dst.len` before
  writing a single element to `dst`.
- Every rejected state mutation (`TransformTree.update_transform`,
  `Scene.upsert_node`, `Sensor.update_calibration`, `OccupancyMap.integrate_point_cloud`,
  `Localizer.update_pose`, `WorldModel.ingest_*`, `TaskCoordinator.authorize_task`,
  `Recording.append`, `Dataset.add_episode`, `SafetyObserver.ingest_supervisor_status`,
  `Collector.record_diagnostic`) leaves live state completely unchanged.
- Synchronized containers guard concurrent operations via their heap-stable
  `sync.Mutex`; callers must ensure no calls overlap `destroy()`. Zero
  background threads and zero global mutable state exist in the library.
