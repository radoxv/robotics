# robotics

[![CI](https://github.com/radoxv/robotics/actions/workflows/ci.yml/badge.svg)](https://github.com/radoxv/robotics/actions/workflows/ci.yml)
[![V 0.5.3](https://img.shields.io/badge/V-0.5.3-5D87BF?style=flat-square)](.v-version)
[![License: MIT](https://img.shields.io/badge/license-MIT-blue.svg)](LICENSE)
[![17 modules](https://img.shields.io/badge/modules-17-2ea44f.svg)](#modules)
[![GitHub Sponsors](https://img.shields.io/badge/Sponsor-rad--ox-ea4aaa?logo=githubsponsors)](https://github.com/sponsors/rad-ox)

Explicit-policy robotics observation, coordinate-frame, digital-twin scene,
kinematic model, sensor acquisition, non-authoritative perception, conservative
sensor fusion, bounded mapping, localization, world snapshot, declarative task,
authenticated zero-effect replay, leakage-free dataset, physical offline
evaluation, independent safety observation, ROS 2/DDS adapter, and read-only
diagnostics library for **V** (**V 0.5.3** baseline, default GC and `-gc none`).

- **Mechanism strictly separated from policy:** zero values and `.unset` enum
  discriminants fail closed across every module; rejected calls never partially
  mutate live state or caller `dst` buffers.
- **Zero autonomous physical actuation:** every module enforces explicit
  epistemic and safety boundaries (`has_physical_actuation_authority() == false`,
  `allows_silent_extrapolation() == false`, `certifies_real_world_safety() == false`).
- **Dual memory mode & sanitizers:** verified for **0 leaks** under Linux GCC
  ASan/LSan/UBSan (`make lsan` and `make ext-probe`), **0 races** under
  ThreadSanitizer (`make tsan`), and **0 diagnostics** under `vlint` (`make lint`).
- **Strictly acyclic dependency DAG:** runtime dependencies are restricted to
  the lower-layer repositories declared in [`v.mod`](v.mod) and audited by
  [`tools/check_imports.py`](tools/check_imports.py). See [`examples/`](examples/)
  for runnable end-to-end code and [Module Boundaries](#module-boundaries) below.

## Installation

Compiler, static-analyzer, and DRIFT baselines are pinned in machine-readable
files: [`.v-version`](.v-version) (**V 0.5.3**), [`tools/v-commit`](tools/v-commit),
[`vlint.toml`](vlint.toml), [`tools/drift/cli-version`](tools/drift/cli-version),
and [`.github/workflows/ci.yml`](.github/workflows/ci.yml).

### Recommended: verified ecosystem BOM bootstrap

`radoxv/robotics` has a 28-module transitive dependency closure. Install the
exact verified release tarballs from the organization Bill of Materials
([`ecosystem/versions.json`](https://github.com/radoxv/.github/blob/main/ecosystem/versions.json))
using [`tools/bootstrap_vmodules.py`](https://github.com/radoxv/.github/blob/main/tools/bootstrap_vmodules.py)
(see the [organization distribution guide](https://github.com/radoxv/.github/blob/main/README.md#ecosystem-bill-of-materials-bom-and-clean-room-smoke-test)):

```sh
git clone https://github.com/radoxv/.github.git radoxv-distribution
cd radoxv-distribution
python3 tools/bootstrap_vmodules.py --bom ecosystem/versions.json \
  --dest "$PWD/.vmodules-robotics" --modules robotics --source tarball --verify-v
export VMODULES="$PWD/.vmodules-robotics"
```

### Manual fallback (`v.mod`)

<details>
<summary>Direct dependency list for manual <code>v.mod</code> configuration</summary>

```v
Module {
	name: 'my_app'
	version: '0.1.0'
	dependencies: [
		'https://github.com/radoxv/robotics',
		'https://github.com/radoxv/base',
		'https://github.com/radoxv/memory',
		'https://github.com/radoxv/kernels',
		'https://github.com/radoxv/codec',
		'https://github.com/radoxv/collections',
		'https://github.com/radoxv/storage',
		'https://github.com/radoxv/state',
		'https://github.com/radoxv/inspect',
		'https://github.com/radoxv/observe',
		'https://github.com/radoxv/security',
		'https://github.com/radoxv/ai',
		'https://github.com/radoxv/geometry',
		'https://github.com/radoxv/observations',
		'https://github.com/radoxv/simulation',
		'https://github.com/radoxv/wire',
		'https://github.com/radoxv/iot',
	]
}
```

See [`.github/workflows/ci.yml`](.github/workflows/ci.yml) for the complete
pinned transitive closure.

</details>

## Quick Start

```v
module main

import base.errors
import geometry
import geometry.spatial
import kernels.units
import observations.provenance
import observations.quality
import robotics
import robotics.frames
import time

fn run() ! {
	map_f := robotics.new_frame_id('map')!
	base_f := robotics.new_frame_id('base_link')!
	lidar_f := robotics.new_frame_id('lidar_top')!

	mut tree := frames.new_transform_tree(frames.TreeConfig{
		max_frames:           16
		max_history_per_edge: 8
		max_chain_depth:      8
		unit:                 units.unit_meter()
		lookup_policy:        .interpolate_linear_slerp
		max_time_tolerance:   10 * time.millisecond
		max_age:              1 * time.second
	})!
	defer {
		tree.destroy()
	}

	t0 := provenance.from_device_clock(1, 1_000_000_000)!
	t1 := provenance.from_device_clock(1, 2_000_000_000)!
	t_mid := provenance.from_device_clock(1, 1_500_000_000)!

	tr0 := spatial.new_transform(map_f, base_f, geometry.new_point3(0.0, 0.0, 0.0, units.unit_meter())!,
		spatial.quaternion_identity())!
	tr1 := spatial.new_transform(map_f, base_f, geometry.new_point3(2.0, 0.0, 0.0, units.unit_meter())!,
		spatial.quaternion_identity())!
	mut tt0 := frames.new_timed_transform(tr0, t0, quality.valid())!
	defer {
		tt0.destroy()
	}
	mut tt1 := frames.new_timed_transform(tr1, t1, quality.valid())!
	defer {
		tt1.destroy()
	}
	tree.update_transform(&tt0)!
	tree.update_transform(&tt1)!

	mount := spatial.new_transform(base_f, lidar_f, geometry.new_point3(0.0, 0.0, 0.5,
		units.unit_meter())!, spatial.quaternion_identity())!
	tree.register_static(base_f, lidar_f, mount, t0, quality.valid())!

	res := tree.lookup(map_f, lidar_f, t_mid)!
	assert res.interpolated
	assert res.transform.translation().x() == 1.0
	assert res.transform.translation().z() == 0.5
}

fn main() {
	run() or {
		errors.destroy_error(err)
		exit(1)
	}
}
```

From the library checkout, run the bundled end-to-end example with
`make test` or `V_C_ERROR_BUG_REPORT_DISABLED=1 VMODULES=".build/vmodules:..:$HOME/.vmodules" v run examples/basic`.

## Modules

| Module | Surface | Error Range | Specification |
| --- | --- | --- | --- |
| `robotics` | `robotics` | `220000..220099` | [`docs/modules/robotics.md`](docs/modules/robotics.md) |
| `robotics.frames` | `robotics.frames` | `220100..220199` | [`docs/modules/frames.md`](docs/modules/frames.md) |
| `robotics.scene` | `robotics.scene` | `220200..220299` | [`docs/modules/scene.md`](docs/modules/scene.md) |
| `robotics.model` | `robotics.model` | `220300..220399` | [`docs/modules/model.md`](docs/modules/model.md) |
| `robotics.sensors` | `robotics.sensors` | `220400..220499` | [`docs/modules/sensors.md`](docs/modules/sensors.md) |
| `robotics.perception` | `robotics.perception` | `220500..220599` | [`docs/modules/perception.md`](docs/modules/perception.md) |
| `robotics.fusion` | `robotics.fusion` | `220600..220699` | [`docs/modules/fusion.md`](docs/modules/fusion.md) |
| `robotics.mapping` | `robotics.mapping` | `220700..220799` | [`docs/modules/mapping.md`](docs/modules/mapping.md) |
| `robotics.localization` | `robotics.localization` | `220800..220899` | [`docs/modules/localization.md`](docs/modules/localization.md) |
| `robotics.world` | `robotics.world` | `220900..220999` | [`docs/modules/world.md`](docs/modules/world.md) |
| `robotics.tasks` | `robotics.tasks` | `221000..221099` | [`docs/modules/tasks.md`](docs/modules/tasks.md) |
| `robotics.replay` | `robotics.replay` | `221100..221199` | [`docs/modules/replay.md`](docs/modules/replay.md) |
| `robotics.dataset` | `robotics.dataset` | `221200..221299` | [`docs/modules/dataset.md`](docs/modules/dataset.md) |
| `robotics.eval` | `robotics.eval` | `221300..221399` | [`docs/modules/eval.md`](docs/modules/eval.md) |
| `robotics.safety` | `robotics.safety` | `221400..221499` | [`docs/modules/safety.md`](docs/modules/safety.md) |
| `robotics.ros` | `robotics.ros` | `221500..221599` | [`docs/modules/ros.md`](docs/modules/ros.md) |
| `robotics.diagnostics` | `robotics.diagnostics` | `221600..221699` | [`docs/modules/diagnostics.md`](docs/modules/diagnostics.md) |

## Module Boundaries

<details>
<summary>Honest epistemic &amp; safety predicates across all 17 modules</summary>

- `robotics`: canonical units, frames (`geometry.spatial`), `JointState` (absence != zero), `SensorFrame`, and `ClockSync` delegating to `wire.timesync` (`has_physical_actuation_authority() == false`, `allows_implicit_unit_conversion() == false`).
- `robotics.frames`: acyclic `TransformTree` with explicit clock domains, bounded history, SLERP/linear interpolation within `[t0, t1]`, and zero silent extrapolation (`allows_silent_extrapolation() == false`).
- `robotics.scene`: versioned digital-twin scene graph with canonical asset sandboxing and digest verification (`is_graphics_renderer() == false`, `allows_unsandboxed_asset_paths() == false`).
- `robotics.model`: validated kinematic trees (`RobotModel`, `Link`, `JointSpec`) and a depth-/byte-bounded DTD-rejecting URDF-subset parser (`issues_joint_commands() == false`, `executes_untrusted_model_scripts() == false`).
- `robotics.sensors`: capability-gated `Sensor` adapter with versioned `Calibration` expiry checks (`accesses_hardware_directly() == false`, `trusts_uncalibrated_frames_silently() == false`).
- `robotics.perception`: probabilistic `Detection`, `Segmentation`, and `PerceptionReport` with decompression-bomb guards, model digests, and drift status (`grants_physical_authority() == false`, `produces_deterministic_ground_truth() == false`).
- `robotics.fusion`: unit-, frame-, and clock-domain-checked scalar and pose fusion with `.independent_inverse_variance` and `.covariance_intersection` (`assumes_uncorrelated_without_policy() == false`).
- `robotics.mapping`: RAM-bounded `OccupancyMap` (`.unknown` strictly distinct from `.free`) and `PointCloud` with deterministic floor-indexed 3D voxel-grid downsampling (`voxel_downsample`, `voxel_downsample_into`) (`performs_motion_planning() == false`, `treats_unknown_as_free() == false`).
- `robotics.localization`: `observations.Estimate[spatial.Pose]` wrapper, explicit `.unknown`/`.stale`/`.degraded`/`.lost` status, and offline ATE evaluation (`guarantees_global_convergence() == false`).
- `robotics.world`: `WorldSnapshot` separating observed `WorldFact`s from probabilistic `WorldEstimate`s and preserving missing entity markers (`fabricates_missing_observations() == false`, `merges_estimates_as_ground_truth() == false`).
- `robotics.tasks`: declarative `TaskSpec` validation against fresh world snapshots and `ai.skills.SkillCatalog` without physical dispatch (`dispatches_physical_actuation() == false`, `authorizes_implicitly() == false`).
- `robotics.replay`: `storage.journal.Journal`-backed `Recording` with optional HMAC-SHA256 authentication, authenticated sparse `ReplayTimeIndex` with verified `seek_time` (`O(log C + stride)` on `.observed_time_monotonic` recordings), `simulation.VirtualClock` `ReplayCursor`, and zero physical effects (`produces_physical_effects() == false`).
- `robotics.dataset`: provenance- and privacy-enforced `DatasetManifest`, explicit missing-sample markers in `Episode`, and leakage-free `SplitRule` (`allows_cross_split_leakage() == false`, `strips_provenance_on_split() == false`).
- `robotics.eval`: physical-unit offline `EvaluationReport` with baseline comparison, uncertainty intervals, and mandatory sim-to-real disclaimers (`certifies_real_world_safety() == false`, `treats_sim_pass_as_field_safe() == false`).
- `robotics.safety`: fail-closed observation interface toward independent supervisors over `security.policy` and `security.AuditLog` (`is_safety_critical_controller() == false`, `allows_policy_bypass() == false`, `certifies_iso10218() == false`).
- `robotics.ros`: ROS 2 / micro-ROS adapter over `wire.dds` enforcing RxO QoS, `codec.interop.AbiVersion`, and explicit lossy-conversion disclosure (`implements_native_rmw() == false`, `silently_drops_conversion_loss() == false`).
- `robotics.diagnostics`: read-only privacy-redacted `Collector` over `iot.health.HealthState` and `observe.RedactorRef` (`replaces_safety_supervisor() == false`, `mutates_robot_state() == false`).

</details>

## Documentation

- [Architecture & Phase-07 DAG](docs/architecture.md)
- [API Design Standard](docs/api-design.md)
- [Ownership, Lifetime (`-gc none`) & Error Atomicity](docs/ownership-lifetime.md)
- [Mathematical Laws & Independent Oracles](docs/laws.md)
- [DRIFT Behaviour Contracts](docs/contract.md) (17 contracts / 174 cases)
- [Testing & Verification Strategy](docs/testing.md)
- [DRIFT Governance](docs/governance.md) · [Evidence & Reproducibility](docs/evidence.md) · [Release Checklist](docs/release.md)
- [Changelog](CHANGELOG.md)

## Verification & Development

Native CI invokes the shared `radoxv/.github` workflow pinned in
[`.github/workflows/ci.yml`](.github/workflows/ci.yml). Run the local
pre-flight suite or full Linux CI parity (including ThreadSanitizer) with:

```sh
V_C_ERROR_BUG_REPORT_DISABLED=1 make check     # local pre-flight suite (excludes TSan)
V_C_ERROR_BUG_REPORT_DISABLED=1 make check-ci  # Linux CI parity (runs make check && make tsan)
```

`make check` runs `check-imports`, `check-docs`, `ext-probe`, `fmt`, `vet`
(across all `.v` files including `*_test.v` and DRIFT bridge tests), `test`,
`lsan` (`-gc none` + ASan/LSan/UBSan on every test binary and example),
`lint` (`vlint`), `bridge-provenance`, `drift-check`, and `drift-gate`.
`make check-ci` runs `make check` followed by `make tsan` (enabled in CI via
`run_tsan: true`); `make check` intentionally leaves `tsan` separate so
contributors without Linux GCC TSan experience zero drift. On GNU/Linux,
`make package` builds a reproducible release archive with verified inner and
outer `SHA256SUMS` manifests.

### DRIFT Assurance

DRIFT contracts live under `.drift/contracts/robotics-*.toml` using profile
`robotics-api@1`. Owner approval via `drift approve` is strictly external to
automated agents; see [governance](docs/governance.md) and
[evidence setup](docs/evidence.md).

## Community & Support

- [Contributing](https://github.com/radoxv/.github/blob/main/CONTRIBUTING.md) · [Code of Conduct](https://github.com/radoxv/.github/blob/main/CODE_OF_CONDUCT.md)
- [Support](https://github.com/radoxv/.github/blob/main/SUPPORT.md) · [Security reporting](.github/SECURITY.md) · [Changelog](CHANGELOG.md)
- Sponsor development on GitHub Sponsors: [rad-ox](https://github.com/sponsors/rad-ox)

## License

MIT License ([`LICENSE`](LICENSE)).
