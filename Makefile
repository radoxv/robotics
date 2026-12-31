SHELL := /bin/bash
.SHELLFLAGS := -eu -o pipefail -c
export V_C_ERROR_BUG_REPORT_DISABLED := 1

# Verified compiler baseline is pinned in .v-version and tools/v-commit.
# If bootstrapping a local compiler archive under .toolchain/v, verify its
# SHA-256 before extraction and remove .toolchain/v/AGENTS.md after unzipping.
V ?= $(or $(wildcard .toolchain/v/v),$(shell command -v v))
VLINT ?= $(shell command -v vlint)
DRIFT ?= $(shell command -v drift)
COUNTERGREEN_RUNNER ?= v-hermetic
VERSION := $(shell sed -n "s/^[[:space:]]*version: '\(.*\)'[[:space:]]*$$/\1/p" v.mod)
EPOCH := $(shell git log -1 --format=%ct 2>/dev/null || date +%s)
OUT ?= .build/dist
BIN ?=
MODULE_DIRS := frames scene model sensors perception fusion mapping localization world tasks replay dataset eval safety ros diagnostics
FMT_TARGETS := $(wildcard *.v) $(MODULE_DIRS) examples
VMOD_ROOT := $(CURDIR)/.build/vmodules
VMODULES_PATH := $(VMOD_ROOT):$(shell dirname '$(CURDIR)'):$(HOME)/.vmodules

COVERAGE_FILES := dataset/dataset.v diagnostics/diagnostics.v eval/eval.v \
	frames/frames.v fusion/fusion.v localization/localization.v mapping/mapping.v \
	mapping/voxel.v model/model.v perception/perception.v replay/replay.v robotics.v \
	ros/ros.v safety/safety.v scene/scene.v sensors/sensors.v tasks/tasks.v world/world.v

.PHONY: vmod-shim check check-ci check-imports check-docs ext-probe test coverage fmt vet lsan tsan lint bridge-provenance drift-check drift-gate countergreen package clean

vmod-shim:
	@mkdir -p '$(VMOD_ROOT)'
	@ln -sfn '$(CURDIR)' '$(VMOD_ROOT)/robotics'

check: check-imports check-docs ext-probe fmt vet test lsan lint bridge-provenance drift-check drift-gate

check-ci: check tsan

lint:
	@test -n '$(VLINT)' || { echo 'vlint not found in PATH' >&2; exit 2; }
	'$(VLINT)' check-config --config vlint.toml .
	'$(VLINT)' --config vlint.toml --fail-on-warn --check-suppressions .

check-imports:
	python3 tools/check_imports.py

bridge-provenance:
	sha256sum -c --quiet tools/drift/bridges/drift_v/PROVENANCE.sha256

drift-check:
	@test -n '$(DRIFT)' || { echo 'drift not found in PATH' >&2; exit 2; }
	'$(DRIFT)' check .drift

drift-gate: bridge-provenance vmod-shim
	@test -n '$(DRIFT)' || { echo 'drift not found in PATH' >&2; exit 2; }
	@rm -rf .build/events .build/mut-events .build/resolved
	@mkdir -p .build/resolved .build/events .build/mut-events
	'$(DRIFT)' show .drift/contracts --as json --out .build/resolved >/dev/null
	'$(DRIFT)' mutants .drift/contracts --out .build/mutants.json >/dev/null
	VJOBS=1 VMODULES='$(VMODULES_PATH):$(CURDIR)/tools/drift/bridges' DRIFT_CLI='$(DRIFT)' \
		DRIFT_RESOLVED=.build/resolved DRIFT_EVENTS=.build/events \
		DRIFT_MUTANTS=.build/mutants.json DRIFT_MUTATION_EVENTS=.build/mut-events \
		'$(V)' -W -gc none test tools/drift/tests
	'$(DRIFT)' gate .drift/contracts --events .build/events \
		--mutants .build/mutants.json --mutation-events .build/mut-events --explain

countergreen: export CG_DIR_INPUT := $(COUNTERGREEN_DIR)
countergreen: export CG_CONFIG_INPUT := $(COUNTERGREEN_CONFIG)
countergreen: export CG_RUNNER_INPUT := $(COUNTERGREEN_RUNNER)
countergreen:
	@repo=$$(pwd -P); \
	for name in COUNTERGREEN_DIR COUNTERGREEN_CONFIG; do \
		case "$$name" in \
			COUNTERGREEN_DIR) input="$$CG_DIR_INPUT";; \
			COUNTERGREEN_CONFIG) input="$$CG_CONFIG_INPUT";; \
		esac; \
		if [[ -z "$$input" ]]; then echo "countergreen: $$name is required and must be outside the candidate repo" >&2; exit 2; fi; \
		if ! path=$$(realpath -e -- "$$input"); then echo "countergreen: invalid $$name: $$input" >&2; exit 2; fi; \
		case "$$path" in "$$repo"|"$$repo"/*) echo "countergreen: $$name must be outside the candidate repo" >&2; exit 2;; esac; \
		case "$$name" in COUNTERGREEN_DIR) cg_dir="$$path";; COUNTERGREEN_CONFIG) config="$$path";; esac; \
	done; \
	if ! replay=$$(realpath -e -- "$$cg_dir/scripts/review_replay.py") || \
	   [[ ! -f "$$config" || ! -f "$$replay" || "$$replay" == "$$repo/"* ]]; then \
		echo "countergreen: expected an external policy file and Countergreen replay script" >&2; exit 2; \
	fi; \
	cd -- "$$(dirname -- "$$config")"; \
	python3 -B "$$replay" $(COUNTERGREEN_ARGS) --config "$$config" \
		--runner "$$CG_RUNNER_INPUT" --repo-root "$$repo"

check-docs: vmod-shim
	V='$(V)' VMODULES='$(VMODULES_PATH)' python3 tools/check_docs.py --check-snippets

test: vmod-shim
	V='$(V)' VMODULES='$(VMODULES_PATH)' python3 tools/test.py

coverage: vmod-shim
	rm -rf -- .build/cover
	mkdir -p .build/cover
	VMODULES='$(VMODULES_PATH)' '$(V)' -coverage .build/cover test $(wildcard *_test.v) $(MODULE_DIRS)
	'$(V)' cover --json .build/cover/report.json .build/cover
	@expected=(); for file in $(COVERAGE_FILES); do \
		path=$$(realpath -e -- "$$file"); expected+=(--expect "$$path"); \
	done; python3 tools/check_v_coverage.py .build/cover/report.json --fail-under 65 "$${expected[@]}"

fmt:
	'$(V)' fmt -verify $(FMT_TARGETS)

vet: vmod-shim
	@mapfile -t v_files < <(find . \( -path './tools' -o -path './.build' -o -path './.vendor' -o -path './.drift*' -o -path './.toolchain' \) -prune -o -type f -name '*.v' -print | sed 's|^\./||' | sort); \
	if [ "$${#v_files[@]}" -eq 0 ]; then echo "no .v files found" >&2; exit 1; fi; \
	out=$$(VMODULES='$(VMODULES_PATH)' '$(V)' vet "$${v_files[@]}" 2>&1); \
	if [ -n "$$out" ]; then echo "$$out" >&2; exit 1; fi
	@shopt -s nullglob; dtests=(tools/drift/tests/*_test.v); \
	for f in "$${dtests[@]}"; do \
		out=$$(VMODULES='$(VMODULES_PATH):$(CURDIR)/tools/drift/bridges' '$(V)' vet "$$f" 2>&1); \
		if [ -n "$$out" ]; then echo "$$out" >&2; exit 1; fi; \
	done

# Compile and run every module test binary AND public example directly under
# -gc none + ASan/LSan/UBSan to verify 0 leaks without instrumenting vtest.
lsan: vmod-shim
	@mkdir -p .build/lsan
	@mapfile -t test_files < <(find . \( -path './tools' -o -path './.build' -o -path './.vendor' -o -path './.drift*' -o -path './.toolchain' \) -prune -o -type f -name '*_test.v' -print | sed 's|^\./||' | sort); \
	if [ "$${#test_files[@]}" -eq 0 ]; then echo "no *_test.v files found" >&2; exit 1; fi; \
	for f in "$${test_files[@]}"; do \
		slug="$${f%.v}"; \
		slug="$${slug//\//_}"; \
		out=".build/lsan/$$slug"; \
		echo "[lsan] $$f"; \
		VMODULES='$(VMODULES_PATH)' '$(V)' -nocache -skip-running -gc none -cc gcc -cflags '-O0 -fsanitize=address,leak,undefined' -o "$$out" "$$f"; \
		ASAN_OPTIONS=detect_leaks=1:halt_on_error=1 LSAN_OPTIONS=exitcode=23 \
		UBSAN_OPTIONS=halt_on_error=1:print_stacktrace=1 "$$out"; \
	done
	@shopt -s nullglob; examples=(examples/*/main.v); \
	if [ "$${#examples[@]}" -eq 0 ]; then echo "no examples/*/main.v files found" >&2; exit 1; fi; \
	for f in "$${examples[@]}"; do \
		dir="$${f%/main.v}"; \
		out=".build/lsan/$${dir//\//_}"; \
		echo "[lsan] $$f"; \
		VMODULES='$(VMODULES_PATH)' '$(V)' -nocache -gc none -cc gcc -cflags '-O0 -fsanitize=address,leak,undefined' -o "$$out" "$$dir"; \
		ASAN_OPTIONS=detect_leaks=1:halt_on_error=1 LSAN_OPTIONS=exitcode=23 \
		UBSAN_OPTIONS=halt_on_error=1:print_stacktrace=1 "$$out" >/dev/null; \
	done

TSAN_TESTS := frames/frames_test.v mapping/mapping_test.v dataset/dataset_test.v replay/replay_test.v \
	world/world_test.v ros/ros_test.v diagnostics/diagnostics_test.v

tsan: vmod-shim
	@mkdir -p .build/tsan
	@for f in $(TSAN_TESTS); do \
		slug="$${f%.v}"; \
		slug="$${slug//\//_}"; \
		out=".build/tsan/$$slug"; \
		echo "[tsan] $$f"; \
		VMODULES='$(VMODULES_PATH)' '$(V)' -nocache -skip-running -gc none -cc gcc -cflags '-O0 -fsanitize=thread' -o "$$out" "$$f"; \
		TSAN_OPTIONS=halt_on_error=1 setarch "$$(uname -m)" -R "$$out"; \
	done

# Verify an external VMODULES consumer can import robotics + all 16 submodules,
# exercise real constructors, fallible paths, and teardown cleanly under
# default GC, -no-skip-unused (catching transitive generic instantiation such as
# storage.journal -> HashMap[u64, int]), and -gc none + ASan/LSan/UBSan.
ext-probe: vmod-shim
	@tmp='$(CURDIR)/.build/ext-probe.'$$$$; mkdir -p "$$tmp"; \
	trap 'rm -rf "$$tmp"' EXIT; \
	printf 'module main\nimport base.clock\nimport base.context as bctx\nimport base.errors\nimport codec.interop\nimport codec.schema\nimport geometry\nimport geometry.spatial\nimport inspect\nimport kernels.units\nimport observations.provenance\nimport observations.quality\nimport observe\nimport robotics\nimport robotics.frames\nimport robotics.scene\nimport robotics.model\nimport robotics.sensors\nimport robotics.perception\nimport robotics.fusion\nimport robotics.mapping\nimport robotics.localization\nimport robotics.world\nimport robotics.tasks as rtasks\nimport robotics.replay\nimport robotics.dataset\nimport robotics.eval as reval\nimport robotics.safety\nimport robotics.ros\nimport robotics.diagnostics\nimport security.privacy\nimport simulation\nimport storage.pages\nimport time\nfn probe_fusion(f_base spatial.FrameId, t0 provenance.SampleTime) ! {\n\tmut fsrc := &provenance.Source{}\n\tunsafe { *fsrc = provenance.new_source("fused")! }\n\tdefer { fsrc.destroy(); unsafe { free(fsrc) } }\n\tmut fmod := &provenance.ModelRef{}\n\tunsafe { *fmod = provenance.new_model("ivw", "1.0", .weighted_fusion)! }\n\tdefer { fmod.destroy(); unsafe { free(fmod) } }\n\tmut fsamples := [fusion.FusionSample{ source_id: "a", frame: f_base, observed_at: t0, unit: units.unit_meter(), quality: quality.valid(), has_value: true, value: 10.0, variance: 2.0 }, fusion.FusionSample{ source_id: "b", frame: f_base, observed_at: t0, unit: units.unit_meter(), quality: quality.valid(), has_value: true, value: 12.0, variance: 2.0 }]\n\tdefer { unsafe { fsamples.free() } }\n\tmut fi := &fusion.FusionInput{ samples: fsamples, now: t0, fused_source: fsrc, fused_model: fmod }\n\tdefer { unsafe { free(fi) } }\n\tmut fres := fusion.fuse_scalar(fusion.FusionConfig{ target_frame: f_base, unit: units.unit_meter(), max_inputs: 4, max_skew: 10 * time.millisecond, max_age: 1 * time.second, correlation_policy: .independent_inverse_variance, outlier_policy: .reject_mahalanobis, mahalanobis_threshold: 3.0, min_usable_inputs: 2, usability: .valid_only }, fi)!\n\tdefer { fres.destroy() }\n\tassert fres.is_valid()\n}\nfn run_probe() ! {\n\tassert robotics.version == "0.4.2"\n\tassert !robotics.has_physical_actuation_authority()\n\tassert !robotics.allows_implicit_unit_conversion()\n\tassert !frames.allows_silent_extrapolation()\n\tassert !scene.is_graphics_renderer()\n\tassert !scene.allows_unsandboxed_asset_paths()\n\tassert !model.issues_joint_commands()\n\tassert !model.executes_untrusted_model_scripts()\n\tassert !sensors.accesses_hardware_directly()\n\tassert !sensors.trusts_uncalibrated_frames_silently()\n\tassert !perception.grants_physical_authority()\n\tassert !perception.produces_deterministic_ground_truth()\n\tassert !fusion.assumes_uncorrelated_without_policy()\n\tassert !mapping.performs_motion_planning()\n\tassert !mapping.treats_unknown_as_free()\n\tassert !localization.guarantees_global_convergence()\n\tassert !world.fabricates_missing_observations()\n\tassert !world.merges_estimates_as_ground_truth()\n\tassert !rtasks.dispatches_physical_actuation()\n\tassert !rtasks.authorizes_implicitly()\n\tassert !replay.produces_physical_effects()\n\tassert !dataset.allows_cross_split_leakage()\n\tassert !dataset.strips_provenance_on_split()\n\tassert !reval.certifies_real_world_safety()\n\tassert !reval.treats_sim_pass_as_field_safe()\n\tassert !safety.is_safety_critical_controller()\n\tassert !safety.allows_policy_bypass()\n\tassert !safety.certifies_iso10218()\n\tassert !ros.implements_native_rmw()\n\tassert !ros.silently_drops_conversion_loss()\n\tassert !diagnostics.replaces_safety_supervisor()\n\tassert !diagnostics.mutates_robot_state()\n\tf_map := robotics.new_frame_id("map")!\n\tf_base := robotics.new_frame_id("base_link")!\n\tt0 := provenance.from_device_clock(1, 1_000_000_000)!\n\tpayload := [u8(1), 2, 3, 4]\n\tdefer { unsafe { payload.free() } }\n\tmut sf := robotics.new_sensor_frame(robotics.SensorFrameSpec{ sensor_id: "s1", frame: f_base, source_id: "src1", observed_at: t0, received_at: t0, sequence: 1, quality: quality.valid(), unit: units.unit_meter(), max_payload_bytes: 16 }, payload)!\n\tdefer { sf.destroy() }\n\tmut tr_tree := frames.new_transform_tree(frames.TreeConfig{ max_frames: 8, max_history_per_edge: 4, max_chain_depth: 4, unit: units.unit_meter(), lookup_policy: .interpolate_linear_slerp, max_time_tolerance: 10 * time.millisecond, max_age: 1 * time.second })!\n\tdefer { tr_tree.destroy() }\n\tmut sc := scene.new_scene(scene.SceneConfig{ scene_id: "sc1", root_frame: f_map, unit: units.unit_meter(), convention: .rep103_enu, max_nodes: 8, max_meshes: 4, max_materials: 4, max_assets: 4, sandbox: scene.AssetSandboxPolicy{ allowed_root: "/assets", max_asset_bytes: 1024, max_vertices: 16, max_triangles: 16, require_digest_match: true } })!\n\tdefer { sc.destroy() }\n\tmut sc_snap := sc.snapshot()!\n\tdefer { sc_snap.destroy() }\n\tmut mref := model.new_model_ref(model.ModelRefSpec{ model_id: "m1", version: "1.0.0", source_path: "/models/m1.urdf", digest: inspect.sha256_bytes(payload), provenance_issuer: "ci", schema_version: schema.SchemaVersion{ major: 1, minor: 0 } })!\n\tdefer { mref.destroy() }\n\tmut cal := sensors.new_calibration(sensors.CalibrationSpec{ calibration_id: "c1", version: 1, sensor_frame: f_base, mount_frame: f_map, extrinsic: spatial.new_transform(f_map, f_base, geometry.new_point3(0.0, 0.0, 0.0, units.unit_meter())!, spatial.quaternion_identity())!, calibrated_at: t0, valid_for: 10 * time.second })!\n\tdefer { cal.destroy() }\n\tmut cf := sensors.new_calibrated_frame(&sf, &cal, false)!\n\tdefer { cf.destroy() }\n\tmut det := perception.new_detection(perception.DetectionSpec{ detection_id: "d1", label: "box", confidence: 0.9, bounds: geometry.new_bounds3(0.0, 0.0, 0.0, 1.0, 1.0, 1.0, units.unit_meter())!, frame: f_base, source_sensor_id: "s1", quality: quality.valid() })!\n\tdefer { det.destroy() }\n\tprobe_fusion(f_base, t0)!\n\tgrid_bytes := mapping.required_grid_bytes(4, 4)!\n\tmut omap := mapping.new_occupancy_map(mapping.OccupancyGridConfig{ map_id: "g1", frame: f_map, unit: units.unit_meter(), width: 4, height: 4, resolution: 0.5, origin_x: 0.0, origin_y: 0.0, max_memory_bytes: grid_bytes, max_age: 1 * time.second, occupied_threshold: 0.7, free_threshold: 0.3 }, t0)!\n\tdefer { omap.destroy() }\n\tmut vpc := &mapping.PointCloud{}\n\tunsafe { *vpc = mapping.new_point_cloud(mapping.PointCloudConfig{ frame: f_map, unit: units.unit_meter(), max_points: 4, max_memory_bytes: 512, max_age: 1 * time.second, with_intensities: true }, t0, quality.valid())! }\n\tdefer { vpc.destroy(); unsafe { free(vpc) } }\n\tvpc.push_point(-0.02, -0.02, -0.02, f32(1.0))!\n\tvpc.push_point(0.02, 0.02, 0.02, f32(2.0))!\n\tvreq := mapping.required_voxel_memory_bytes(vpc.len(), 4, true)!\n\tmut vds := &mapping.PointCloud{}\n\tunsafe { *vds = mapping.voxel_downsample(vpc, mapping.VoxelDownsampleConfig{ resolution: 0.1, max_voxels: 4, max_memory_bytes: vreq })! }\n\tdefer { vds.destroy(); unsafe { free(vds) } }\n\tassert vds.len() == 2\n\tmut loc := localization.new_localizer(localization.LocalizationConfig{ map_frame: f_map, base_frame: f_base, unit: units.unit_meter(), max_age: 1 * time.second, max_position_std: 0.5, max_angle_std_rad: 0.2, min_confidence: 0.5 })!\n\tdefer { loc.destroy() }\n\tmut lstat := loc.observe(t0)!\n\tdefer { lstat.destroy() }\n\tassert lstat.state() == .unknown\n\tmut wm := world.new_world_model(world.WorldConfig{ world_id: "w1", root_frame: f_map, convention: .rep103_enu, max_facts: 8, max_estimates: 8, max_missing: 8, max_observation_age: 1 * time.second, clock_domain: .external_device, clock_domain_id: 1 })!\n\tdefer { wm.destroy() }\n\tmut wsnap := wm.snapshot(t0)!\n\tdefer { wsnap.destroy() }\n\tmut tscope := rtasks.scope_for_task("t1", "task-1")!\n\tdefer { unsafe { tscope.free() } }\n\tmut rec := replay.open_recording_memory(replay.RecordingConfig{ recording_id: "r1", schema_version: schema.SchemaVersion{ major: 1, minor: 0 }, clock_domain: .external_device, clock_domain_id: 1, order: .observed_time_monotonic, auth_mode: .unauthenticated_digest_only, max_frames: 8, max_payload_bytes: 64, max_journal_bytes: 65536, durability: pages.DurabilityMode.memory_only, max_gap: 1 * time.second }, []u8{})!\n\tdefer { rec.destroy() }\n\tmut bctx_bg := bctx.background()\n\tdefer { bctx_bg.destroy() }\n\t_ = rec.append(&bctx_bg, &sf)!\n\tvc_probe := simulation.VirtualClockConfig{ initial_wall: clock.from_v_time(time.unix(1700000000), .manual)!, initial_mono_ns: 1, max_advance_ns: 10_000_000_000, wall_skew_policy: .forbid_wall_jumps }\n\tmut seq_cur := rec.open_cursor(0, vc_probe)!\n\tdefer { seq_cur.destroy() }\n\tmut rf0, got0 := seq_cur.next(&bctx_bg, mut rec)!\n\tdefer { rf0.destroy() }\n\tassert got0\n\tmut tidx := rec.build_time_index(&bctx_bg, replay.TimeIndexConfig{ stride: 4, max_checkpoints: 4 }, vc_probe)!\n\tdefer { tidx.destroy() }\n\tmut cur := rec.seek_time(&bctx_bg, &tidx, 1_000_000_000)!\n\tdefer { cur.destroy() }\n\tmut rf, got := cur.next(&bctx_bg, mut rec)!\n\tdefer { rf.destroy() }\n\tassert got\n\tmut man := dataset.new_dataset_manifest(dataset.DatasetManifestSpec{ dataset_id: "ds1", version: "1.0.0", license_spdx: "MIT", canonical_path: "/datasets/ds1", schema_version: schema.SchemaVersion{ major: 1, minor: 0 }, provenance_issuer: "ci", provenance_digest: inspect.sha256_bytes(payload), classification: privacy.DataClassification.public_data, export_clearance: privacy.ExportClearance.public_export, consent_verified: true, redacted: true })!\n\tdefer { man.destroy() }\n\tm_spec := reval.Metric{ name: "rmse", kind: .position_rmse, unit: units.unit_meter(), direction: .lower_is_better, pass_threshold: 0.5, baseline_value: 0.4, max_regression_abs: 0.1 }\n\tm_spec.validate()!\n\tmut sscope := safety.scope_for_supervisor("t1")!\n\tdefer { unsafe { sscope.free() } }\n\tmut mc := clock.new_manual_clock(clock.from_v_time(time.unix(1700000000), .manual)!, 1_000_000)!\n\tdefer { mc.destroy() }\n\tclk := observe.manual_clock_ref(mc)!\n\tmut node := ros.new_node(ros.NodeConfig{ name: "n1", namespace: "/robot", distro: .jazzy, domain_id: 0, abi_version: interop.new_abi_version(1, 0, 0, 1)!, max_topics: 4, max_writers: 4, max_readers: 4, clock: clk })!\n\tdefer { node.destroy() }\n\tmut rkeys := []string{cap: 1}\n\tunsafe { rkeys.flags.set(.noslices) }\n\trkeys << "token"\n\tdefer { unsafe { (&array(&rkeys)).free() } }\n\tmut rsubs := []string{cap: 1}\n\tunsafe { rsubs.flags.set(.noslices) }\n\trsubs << "SECRET"\n\tdefer { unsafe { (&array(&rsubs)).free() } }\n\tmut red := observe.new_redactor(observe.RedactionConfig{ policy: errors.RedactionPolicy{ sensitive_keys: rkeys, replacement: "[REDACTED]" }, sensitive_value_substrings: rsubs, max_key_bytes: 32, max_value_bytes: 128, max_input_bytes: 256, value_overflow: .truncate })!\n\tdefer { red.destroy() }\n\tmut col := diagnostics.new_collector(diagnostics.DiagnosticsConfig{ robot_id: "r1", max_subsystems: 4, max_diagnostics: 8, max_detail_bytes: 128, max_age: 1 * time.second, overflow: .reject_new, redactor: red.ref()! })!\n\tdefer { col.destroy() }\n\tcol.register_subsystem("lidar")!\n\tmut hrep := col.collect(t0)!\n\tdefer { hrep.destroy() }\n\tassert hrep.overall_state() == .unknown\n}\nfn main() {\n\trun_probe() or {\n\t\terrors.destroy_error(err)\n\t\texit(1)\n\t}\n}\n' > "$$tmp/import_probe.v"; \
	VMODULES='$(VMODULES_PATH)' '$(V)' -W -o "$$tmp/imp_gc" "$$tmp/import_probe.v"; \
	"$$tmp/imp_gc"; \
	VMODULES='$(VMODULES_PATH)' '$(V)' -W -no-skip-unused -o "$$tmp/imp_nsu" "$$tmp/import_probe.v"; \
	"$$tmp/imp_nsu"; \
	VMODULES='$(VMODULES_PATH)' '$(V)' -W -nocache -gc none -cc gcc -cflags '-O0 -fsanitize=address,leak,undefined' -o "$$tmp/imp_lsan" "$$tmp/import_probe.v"; \
	ASAN_OPTIONS=detect_leaks=1:halt_on_error=1 LSAN_OPTIONS=exitcode=23 UBSAN_OPTIONS=halt_on_error=1:print_stacktrace=1 "$$tmp/imp_lsan"; \
	cp examples/basic/main.v "$$tmp/ext_probe.v"; \
	VMODULES='$(VMODULES_PATH)' '$(V)' -W -o "$$tmp/ext_gc" "$$tmp/ext_probe.v"; \
	"$$tmp/ext_gc" >/dev/null; \
	VMODULES='$(VMODULES_PATH)' '$(V)' -W -no-skip-unused -o "$$tmp/ext_nsu" "$$tmp/ext_probe.v"; \
	"$$tmp/ext_nsu" >/dev/null; \
	VMODULES='$(VMODULES_PATH)' '$(V)' -W -nocache -gc none -cc gcc -cflags '-O0 -fsanitize=address,leak,undefined' -o "$$tmp/ext_lsan" "$$tmp/ext_probe.v"; \
	ASAN_OPTIONS=detect_leaks=1:halt_on_error=1 LSAN_OPTIONS=exitcode=23 UBSAN_OPTIONS=halt_on_error=1:print_stacktrace=1 "$$tmp/ext_lsan" >/dev/null

package:
	tools/package.sh robotics '$(VERSION)' '$(EPOCH)' '$(OUT)' $(if $(BIN),'$(BIN)')

clean:
	rm -rf .build dist
