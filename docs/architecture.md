# Architecture & Phase-07 DAG — `radoxv/robotics`

`radoxv/robotics` implements all 17 robotics observation, frame, scene,
kinematic model, sensor, perception, fusion, mapping, localization, world,
task, replay, dataset, physical evaluation, safety observation, ROS 2/DDS, and
diagnostics surfaces assigned to Phase 07 of the V6 industrial ecosystem across
17 strictly acyclic V modules (root `robotics` + 16 submodules).

## 1. Module & Layer Topology (0 Cycles)

```text
Layer 5:  robotics.tasks                  robotics.safety
              │  robotics, world              │  robotics, world
Layer 4:  robotics.world
              │  robotics, scene, perception, localization
Layer 3:  robotics.perception             robotics.diagnostics
              │  robotics, sensors            │  robotics, sensors
Layer 2:  robotics.model · robotics.sensors · robotics.localization · robotics.eval
              │  robotics, (+ frames / fusion+mapping / dataset)
Layer 1:  robotics.frames · robotics.scene · robotics.fusion · robotics.mapping
          robotics.replay · robotics.dataset · robotics.ros
              │  robotics
Layer 0:  robotics — root module (`robotics.v`)
```

- **Zero `vlib` collisions:** none of the 16 top-level submodule directories
  (`frames`, `scene`, `model`, `sensors`, `perception`, `fusion`, `mapping`,
  `localization`, `world`, `tasks`, `replay`, `dataset`, `eval`, `safety`,
  `ros`, `diagnostics`) shadow any `vlib` module. When a consumer also imports
  `radoxv/tasks` or `ai.eval`, standard V import aliases (`import robotics.tasks as rtasks`,
  `import robotics.eval as reval`) disambiguate cleanly.
- **Strict Phase-07 external DAG:** direct runtime dependencies are limited
  exclusively to `ai`, `app`, `codec`, `collections`, `flow`, `geometry`,
  `iot`, `kernels`, `observations`, `security`, `simulation`, `state`,
  `storage`, `wire` plus permitted lower transitive layers (`base`, `memory`,
  `tasks`, `check`, `bench`, `inspect`, `observe`, `search`, `tensor`,
  `compute`, `embedded`, `linalg`, `syncdata`, and audited `vlib` modules
  `math`, `strconv`, `sync`, `time`). `drift_v`, `vlib/log`, and lateral
  verticals (`energy`, `quantum`, `query`, `science`) are forbidden in
  production code and rejected by `tools/check_imports.py`.

## 2. Progressive Dogfooding & Semantic Ownership

| Concern | Reused lower-layer primitive |
| --- | --- |
| Errors & categories | `base.errors` (`new_literal`, `Code`, `destroy_error`) |
| Cancellation & deadlines | `base.context as bctx` (`bctx.Context`) |
| 3D geometry, poses & rigid transforms | `geometry.{Point3,Bounds3}`, `geometry.spatial.{FrameId,Quaternion,Pose,Transform,Tolerance}` |
| Physical units & statistics | `kernels.units.{Unit,Quantity}`, `kernels.stats.Moments` |
| Time domains, provenance, quality & uncertainty | `observations.{Observation,Estimate}`, `observations.provenance.{SampleTime,Source,ModelRef,ClockDomain}`, `observations.quality.{Quality,UsabilityPolicy,Status,Reason}`, `observations.uncertainty.{Uncertainty,Interval,Covariance}` |
| Clock synchronization | `wire.timesync.{Synchronizer,SyncConfig,SyncStatus,TimeSample,TimesyncProviderRef}` |
| DDS transport & RxO QoS | `wire.dds.{Participant,Topic,TopicSpec,Qos,DataWriter,DataReader,is_rxo_compatible}` |
| Schemas, framing & C ABI versioning | `codec.{Reader,Writer,Limits,ChecksumPolicy}`, `codec.schema.{Schema,SchemaVersion}`, `codec.interop.AbiVersion` |
| Spatial indexing / Morton coding | `collections.spatial.{Bounds2,Bounds3,morton2,morton3}` |
| Durable recording & CRC32C | `storage.journal.Journal`, `storage.pages.{DurabilityMode,crc32c}` |
| Revisions & receipts | `state.{Revision,ReceiptStatus}` |
| Capabilities, authorization, crypto & privacy | `security.{Principal,ResourceRef,Action,Decision,AuditLog,is_canonical_path}`, `security.capabilities.CapabilityRegistry`, `security.policy.{PolicySet,PolicyRequest,authorize}`, `security.primitives.{hmac_sha256_into,constant_time_equal}`, `security.privacy.{DataClassification,ExportClearance}` |
| Virtual replay clock & sim-to-real metadata | `simulation.VirtualClock`, `simulation.robotics_sim.{SimToRealGap,SafetyBoundary}` |
| Multimodal guards, skills & eval splits/verdicts | `ai.DataClass`, `ai.multimodal.{Modality,MediaLimits,check_decompression_bomb}`, `ai.skills.{SkillCatalog,SkillReport}`, `ai.eval.{DatasetSplit,RegressionVerdict}` |
| Health states, redaction, tracing & digests | `iot.health.{HealthState,DiagnosticSeverity,HistoryOverflowPolicy}`, `observe.{ClockRef,RedactorRef,TraceId,SpanId}`, `inspect.{Digest,sha256_bytes}` |

- **Canonical capability scopes:** capability-gated modules bind their
  `security.capabilities.CapabilityRegistry` (and `security.policy.PolicySet`
  where applicable) at construction and enforce exact canonical `/`-prefixed
  tenant-bound paths (`security.is_canonical_path`):
  - `/robotics/sensors/<tenant_id>/<sensor_id>` (`robotics.sensors`)
  - `/robotics/tasks/<tenant_id>/<task_id>` (`robotics.tasks`)
  - `/robotics/safety/<tenant_id>` (`robotics.safety`)

  *Multi-tenant boundary note:* just as in `radoxv/iot`, because
  `security.capabilities.CapabilityRegistry.check` validates store identity,
  expiry, revocation, rights, and canonical path containment without comparing
  `CapNode.tenant_id`, multi-tenant deployments sharing one `CapabilityRegistry`
  must issue tokens strictly scoped under `/robotics/<module>/<tenant_id>` or
  isolate one `CapabilityRegistry` per tenant.

## 3. Honest Architectural & Safety Boundaries

- **Zero physical actuation authority:** no module in `radoxv/robotics` drives
  actuators, dispatches motion commands, or implements a real-time control loop.
- **Independent safety supervision:** `robotics.safety` is a fail-closed
  observation and policy-audit interface toward an external independent safety
  supervisor (PLC, safety relay, certified watchdog). It does not certify
  ISO 10218 or any functional safety standard and admits zero policy bypass.
- **No fabricated renderer, RMW, or hardware driver stack:** scene rendering,
  physical hardware sensor I/O, perception model inference, and native ROS 2
  RMW/C transport stay behind explicit borrowed `*Ref` vtable adapters.
- **Epistemic discipline:** missing values are never coerced to zero, unknown
  occupancy is never coerced to free space, probabilistic perception outputs are
  never promoted to verified facts, transforms are never silently extrapolated,
  and offline simulation passes never certify real-world safety.
