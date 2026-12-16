# Mathematical Laws & Independent Oracles — `radoxv/robotics`

Every module pairs unit, negative, and boundary suites (`*_test.v`) with
deterministic law and model-based suites (`*_laws_test.v`) using pinned seeds
and independent reference oracles that never reuse internal production
predicates.

## 1. `robotics`

- **SE(3) Transform & Inverse Law:** for valid rigid transforms `T` and points
  `p` / poses `P` in matching frames and units, `T.inverse().apply(T.apply(p))`
  recovers `p` within explicit `spatial.Tolerance`; frame or unit mismatch
  always fails closed.
- **Joint Absence Orthogonality:** a `JointSample` with `has_position == false`
  is strictly distinct from `position == 0.0`; `JointState` rejects NaN/Inf and
  duplicate joint names atomically.
- **Clock-Domain Freshness Monotonicity:** `check_freshness` transitions
  monotonically from accepted (`age <= max_age`) to rejected (`age > max_age`)
  within identical clock domains and fails closed across domains or for future
  timestamps (`now < observed_at`).

## 2. `robotics.frames`

- **Acyclic Forest & LCA Composition Law:** over randomized edge insertions and
  updates against an independent reference graph oracle, any edge introducing a
  cycle or a second parent is rejected atomically; `lookup(target, source, at)`
  satisfies `T_{A<-B} * T_{B<-C} == T_{A<-C}` and `T_{A<-B} == inverse(T_{B<-A})`
  within tolerance.
- **No Silent Extrapolation Law:** for any edge with history `[t_min, t_max]`,
  every query `at < t_min` or `at > t_max` under `.interpolate_linear_slerp` or
  `.exact_only` fails closed with `err_extrapolation_forbidden`; interpolated
  results always carry `quality.flag_interpolated` and never upgrade edge quality.

## 3. `robotics.scene`

- **Asset Sandbox Path-Escape Law:** every path containing `..`, NUL bytes,
  non-canonical slashes, or escaping `allowed_root` fails closed; digest
  mismatch fails closed when `require_digest_match == true`.
- **Snapshot Isolation & Revision Monotonicity:** accepted mutations increment
  `Scene.revision()` strictly by `+1`; prior `SceneSnapshot` revisions and
  digests remain unchanged by subsequent mutations; cyclic node parenting fails
  atomically.

## 4. `robotics.model`

- **Kinematic Tree Acyclicity & Bounded Parser Law:** every valid `RobotModel`
  has exactly `link_count - 1 == joint_count` forming a single rooted tree;
  DTD/entity declarations, oversized payloads, excessive nesting, NaN inertias,
  inverted joint limits (`lower > upper`), and cyclic link chains fail closed.
- **Inertia Physical Feasibility Law:** `mass_kg > 0`, diagonal moments `> 0`,
  and triangle inequalities (`ixx + iyy >= izz`, `iyy + izz >= ixx`,
  `izz + ixx >= iyy`) hold on every accepted `InertiaSpec`.

## 5. `robotics.sensors`

- **Capability & Calibration Monotonicity Law:** reads without `right_read` on
  the bound `CapabilityRegistry` fail closed without invoking the driver;
  expired calibration fails closed under `.require_valid_calibration` and
  downgrades frame quality to `.uncertain` under `.allow_degraded_uncertain`;
  `update_calibration` requires strictly monotonic `version`.

## 6. `robotics.perception`

- **Non-Authority & Quality Non-Upgrade Law:** `grants_physical_authority() == false`;
  every `PerceptionReport` satisfies `report.quality.severity() >= input.quality.severity()`
  and preserves input caveat flags; detections below `min_confidence` are never
  emitted as confident known detections; decompression-bomb ratios fail closed.

## 7. `robotics.fusion`

- **Inverse-Variance & Conservative Covariance Intersection Law:** for positive
  variances `v_1..v_n`:
  - `.independent_inverse_variance` matches widened reference arithmetic
    `mu = sum(x_i/v_i) / sum(1/v_i)`, `var = 1 / sum(1/v_i) <= min(v_i)`.
  - `.covariance_intersection` satisfies `var_ci >= min(v_i)` (never
    overconfident under unknown cross-correlation!) and convex bracket
    `min(x_i) <= mu_ci <= max(x_i)`.
- **Missing != Zero & Mahalanobis Outlier Law:** absent samples increment
  `missing_inputs` without shifting `mu`; outliers exceeding
  `mahalanobis_threshold` are flagged and handled strictly per `OutlierPolicy`.

## 8. `robotics.mapping`

- **Unknown != Free & Cell Conservation Law:** a fresh `OccupancyMap` has
  `unknown == width * height`, `free == 0`, `occupied == 0`; after every update,
  `unknown + free + occupied == width * height`; RAM cap is enforced before
  allocation with overflow-checked multiplication.
- **PointCloud Rigid-Transform Round-Trip Law:** `transform_into(T)` followed
  by `transform_into(T.inverse())` preserves every point within tolerance, and
  undersized `dst` fails atomically without mutating `dst`.
- **3D Voxel-Grid Centroid Downsampling Law:** `voxel_downsample` and
  `voxel_downsample_into` index every finite point via IEEE-754 binary64
  `(floor(x/res), floor(y/res), floor(z/res))` (with negative quotient-underflow
  handling, never truncating toward zero), reject non-positive or non-finite
  resolutions and coordinates whose voxel index exceeds exact binary64 integer
  representability (`|floor(c/res)| > 2^53 - 1`) before `i64` conversion,
  produce bit-exact identical IEEE-754 outputs across arbitrary input
  permutations via canonical cell `(vx, vy, vz)` and within-cell
  `(x, y, z, intensity)` ordering followed by compensated Neumaier reduction
  (exact `2^-40` power-of-two scaling for spans `> 1e290`, unshifted `f64`
  accumulation for mixed-sign `f32` intensities), keep every centroid inside its
  own voxel cell and every source point within cell diameter `sqrt(3) * res` of
  its centroid, enforce `max_voxels` and ABI payload `max_memory_bytes` before
  allocation, preserve `PointCloud` metadata (`voxel_downsample` preserves
  `src.max_age()`; `voxel_downsample_into` preserves `dst.max_age()` like
  `transform_into`), and leave `dst` untouched on any error.

## 9. `robotics.localization`

- **Freshness & Status Transition Law:** unobserved `Localizer` reports
  `.unknown`; valid fresh pose within bounds reports `.tracking`; exceeding
  `max_age` transitions to `.stale`; exceeding std thresholds transitions to
  `.degraded`.
- **ATE Reference Oracle Law:** `evaluate_trajectory` matches an independent
  double-precision RMSE and quaternion angular-distance calculation over
  synthetic ground-truth trajectories with injected perturbations.

## 10. `robotics.world`

- **Fact/Estimate Separation & Non-Fabrication Law:** ingesting a
  `PerceptionReport` only populates `ObservationSet.estimates` (keyed by
  `Detection.detection_id()`) and never adds entries to `ObservationSet.facts`;
  querying an absent entity on an immutable `WorldSnapshot` returns `none`,
  while `WorldModel.mark_entity_missing` explicitly records missing entity IDs
  without synthesizing default poses; scene ingestion enforces matching
  `robotics.Convention`.

## 11. `robotics.tasks`

- **Non-Forgeable Authorization & FSM Transition Law:** `authorize_task` fails
  closed unless BOTH the construction-bound `CapabilityRegistry.check(..., right_exec, scope)`
  succeeds AND the construction-bound `security.policy.authorize(policy_set, policy_req, clock)`
  returns allow; `transition_state` can never jump directly to `.authorized` or
  `.simulated`, nor jump `.validated -> .completed`, nor reopen terminal states
  (`.rejected`/`.completed`/`.aborted`); `dispatches_physical_actuation() == false`.

## 12. `robotics.replay`

- **Authenticated Journal Round-Trip & Zero-Effect Law:** frames written to a
  `Recording` replay in exact order via an instance-bound `ReplayCursor` over
  the immutable prefix captured at `open_cursor` with identical payloads,
  digests, and deterministic `VirtualClock` timestamps; flipping a single
  payload byte under `.hmac_sha256_authenticated` fails closed with
  `err_auth_failed` without advancing cursor position or returning EOF;
  `produces_physical_effects() == false`.
- **Authenticated Sparse Time Index Parity Law:** on `.observed_time_monotonic`
  recordings over monotonic clock domains, `Recording.seek_time` using a
  verified `ReplayTimeIndex` (in-memory or `RTX1`-round-tripped) positions the
  cursor at the first frame with `observed_at >= target_ns` and yields identical
  `SensorFrame` sequences, `VirtualClock` time (`now_ns` and `wall_now`), and
  `ReplayReport` counters/flags as sequential replay from offset 0 across
  duplicate-timestamp clusters, sequence gaps, and time gaps.

## 13. `robotics.dataset`

- **Zero Group-Leakage & Deterministic Split Law:** across pinned random seeds
  and multi-episode datasets sharing `group_id`s, every pair of episodes with
  identical `group_id` lands in the same `DatasetSplit` (`group_leakage_detected == false`),
  repeated runs with identical `SplitRule` produce identical assignments, and
  `train_count + validation_count + test_count == dataset.episode_count()`;
  `verify_assignments_no_leakage` fails closed with `err_data_leakage` on any
  cross-split group assignment.
- **Privacy Fail-Closed Law:** `.pii` or `.sensitive_pii` manifests without
  redaction and verified consent, or with `.public_export` clearance, fail closed.

## 14. `robotics.eval`

- **Physical Metric Aggregation & Safety Disclaimer Law:** `MetricSummary`
  mean, std-dev (`ddof=1`), min, max, and 95% confidence interval match an
  independent reference oracle for `n >= 2`; for `n < 2`, `std_dev()` and
  `confidence_interval()` return `none` and verdict is `.inconclusive_sample_size`;
  every scenario failure is preserved in `failures` and `failed_scenarios`
  (with absent metric markers rather than fabricated zeros); `sim_only_disclaimer`
  is always `true` and `safety_certified` is always `false`.

## 15. `robotics.safety`

- **Authenticated Supervision, Fail-Closed Freshness, Policy Dominance & Audit Chain Law:**
  `ingest_supervisor_status` and `reset_latched_fault` require verified
  capability tokens on the construction-bound `CapabilityRegistry`; unobserved
  or stale supervisor status yields `.unknown_fail_closed` and `allowed == false`
  while preserving `.stop_required`/`.fault_latched` without erasure; any
  explicit deny in `security.policy.PolicySet` dominates allow rules; every
  `evaluate_action` appends a hash-chained `security.AuditLog` entry passing
  `verify_audit_chain()`; `.fault_latched` cannot clear without an explicit
  capability-authorized monotonic supervisor reset.

## 16. `robotics.ros`

- **RxO QoS, ABI Compatibility & Explicit Loss Law:** subscriber/publisher pairs
  violating `wire.dds.is_rxo_compatible` or `codec.interop.AbiVersion` fail
  closed; under `.reject_lossy_conversion`, any adapter reporting `lossy == true`
  fails closed without delivering a truncated frame; lossless canonical adapter
  round-trips `SensorFrame` payloads and digests identically.

## 17. `robotics.diagnostics`

- **Read-Only Privacy & Worst-State Aggregation Law:** every diagnostic detail
  passes through `observe.RedactorRef` before storage so secret tokens never
  appear in `HealthReport`; stale subsystems classify `.stale`, unreported
  registered subsystems classify `.unknown`, overall state is conservatively
  the worst active state, and `replaces_safety == false`.
