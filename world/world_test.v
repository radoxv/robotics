module world

import ai.multimodal
import base.clock
import base.context as bctx
import base.errors
import geometry
import geometry.spatial
import inspect
import kernels.units
import observations.provenance
import observations.quality
import observations.uncertainty
import robotics
import robotics.localization
import robotics.mapping
import robotics.perception
import robotics.scene
import robotics.sensors
import state
import time

struct TestPerceptionProvider {
mut:
	det_id string
	label  string
	conf   f64
}

fn world_test_perception_analyze(self voidptr, mut _ctx bctx.Context, frame &sensors.CalibratedFrame, policy perception.PerceptionPolicy) !perception.PerceptionOutput {
	p := unsafe { &TestPerceptionProvider(self) }
	sf := frame.sensor_frame_ref()
	mut dig_bytes := [u8(0x11), 0x22, 0x33, 0x44]
	defer {
		unsafe { dig_bytes.free() }
	}
	dig := inspect.sha256_bytes(dig_bytes)
	b := geometry.new_bounds3(0.0, 0.0, 0.0, 1.0, 1.0, 1.0, units.unit_meter())!
	mut dets := [
		perception.DetectionSpec{
			detection_id:     p.det_id
			label:            p.label
			confidence:       p.conf
			bounds:           b
			frame:            sf.frame()
			source_sensor_id: 'cam-01'
			is_unknown:       false
			quality:          sf.quality()
		},
	]
	defer {
		unsafe { dets.free() }
	}
	return perception.new_perception_output(perception.PerceptionOutputSpec{
		model_name:        'world-test-detector'
		model_version:     '1.0.0'
		model_digest:      dig
		modality:          .image
		quality:           sf.quality()
		drift:             .nominal
		uncertainty_score: 0.1
		detections:        dets
		has_segmentation:  false
	}, policy)
}

fn make_test_world_config(conv robotics.Convention, dom_id u64) !WorldConfig {
	root := robotics.new_frame_id('world')!
	return WorldConfig{
		world_id:            'w-test'
		root_frame:          root
		convention:          conv
		max_facts:           8
		max_estimates:       8
		max_missing:         8
		max_observation_age: 500 * time.millisecond
		clock_domain:        .monotonic_manual
		clock_domain_id:     dom_id
	}
}

fn make_test_perception_report(t_obs provenance.SampleTime, det_id string, label string) !perception.PerceptionReport {
	mount_f := robotics.new_frame_id('base_link')!
	cam_f := robotics.new_frame_id('cam_front')!
	ext := spatial.new_transform(mount_f, cam_f, geometry.new_point3(0.1, 0.0, 0.4,
		units.unit_meter())!, spatial.quaternion_identity())!
	mut intr := [500.0, 500.0]
	mut cal := sensors.new_calibration(sensors.CalibrationSpec{
		calibration_id: 'cal-world-cam'
		version:        1
		sensor_frame:   cam_f
		mount_frame:    mount_f
		extrinsic:      ext
		intrinsics:     intr
		calibrated_at:  t_obs
		valid_for:      10 * time.second
	}) or {
		unsafe { intr.free() }
		return err
	}
	unsafe { intr.free() }
	mut payload := [u8(0x01), 0x02, 0x03, 0x04]
	mut sf := robotics.new_sensor_frame(robotics.SensorFrameSpec{
		sensor_id:         'cam-01'
		frame:             cam_f
		source_id:         'dev.cam.01'
		observed_at:       t_obs
		received_at:       t_obs
		sequence:          1
		quality:           quality.valid()
		unit:              units.unit_byte()
		max_payload_bytes: 64
	}, payload) or {
		unsafe { payload.free() }
		cal.destroy()
		return err
	}
	unsafe { payload.free() }
	mut sf_box := [sf]
	mut cal_box := [cal]
	mut cf := sensors.new_calibrated_frame(unsafe { &sf_box[0] }, unsafe { &cal_box[0] },
		false) or {
		sf_box[0].destroy()
		cal_box[0].destroy()
		unsafe { sf_box.free() }
		unsafe { cal_box.free() }
		return err
	}
	sf_box[0].destroy()
	cal_box[0].destroy()
	unsafe { sf_box.free() }
	unsafe { cal_box.free() }
	pol := perception.PerceptionPolicy{
		min_confidence:       0.2
		max_detections:       8
		max_mask_bytes:       4096
		max_frame_age:        5 * time.second
		media_limits:         multimodal.MediaLimits{
			max_compressed_bytes:  4096
			max_decoded_bytes:     4096
			max_expansion_ratio:   8
			max_width:             128
			max_height:            128
			max_batch_items:       4
			max_audio_duration_ms: 1000
		}
		require_model_digest: true
	}
	mut prov_state := &TestPerceptionProvider{
		det_id: det_id
		label:  label
		conf:   0.9
	}
	prov := perception.PerceptionProviderRef{
		self:       prov_state
		analyze_fn: world_test_perception_analyze
	}
	mut analyzer_box := [
		perception.new_analyzer(pol, prov) or {
			cf.destroy()
			unsafe { free(prov_state) }
			return err
		},
	]
	mut b_ctx := bctx.background()
	mut cf_box := [cf]
	rep := analyzer_box[0].analyze(mut b_ctx, unsafe { &cf_box[0] }, t_obs) or {
		cf_box[0].destroy()
		unsafe { cf_box.free() }
		analyzer_box[0].destroy()
		unsafe { analyzer_box.free() }
		unsafe { free(prov_state) }
		return err
	}
	cf_box[0].destroy()
	unsafe { cf_box.free() }
	analyzer_box[0].destroy()
	unsafe { analyzer_box.free() }
	unsafe { free(prov_state) }
	return rep
}

fn make_test_scene_snapshot(conv robotics.Convention) !scene.SceneSnapshot {
	root := robotics.new_frame_id('world')!
	node_f := robotics.new_frame_id('pallet_1')!
	tr := spatial.new_transform(root, node_f, geometry.new_point3(1.0, 2.0, 0.0, units.unit_meter())!,
		spatial.quaternion_identity())!
	mut sc_box := [
		scene.new_scene(scene.SceneConfig{
			scene_id:      'sc-test'
			root_frame:    root
			unit:          units.unit_meter()
			convention:    conv
			max_nodes:     8
			max_meshes:    4
			max_materials: 4
			max_assets:    4
			sandbox:       scene.AssetSandboxPolicy{
				allowed_root:         '/assets'
				max_asset_bytes:      4096
				max_vertices:         16
				max_triangles:        16
				require_digest_match: true
			}
		})!,
	]
	defer {
		sc_box[0].destroy()
		unsafe { sc_box.free() }
	}
	sc_box[0].upsert_node(scene.SceneNodeSpec{
		id:              'pallet-1'
		frame:           node_f
		local_transform: tr
	})!
	return sc_box[0].snapshot()!
}

fn test_predicates_and_config_validation() ! {
	assert !fabricates_missing_observations()
	assert !merges_estimates_as_ground_truth()

	if _ := new_world_model(WorldConfig{}) {
		assert false
	} else {
		assert errors.code_of(err) == err_invalid_config
		errors.destroy_error(err)
	}

	root := robotics.new_frame_id('world')!
	if _ := new_world_model(WorldConfig{
		world_id:            'w1'
		root_frame:          root
		convention:          .rep103_enu
		max_facts:           4
		max_estimates:       4
		max_missing:         4
		max_observation_age: 100 * time.millisecond
		clock_domain:        .monotonic_local
		clock_domain_id:     99
	}) {
		assert false
	} else {
		assert errors.code_of(err) == err_invalid_config
		errors.destroy_error(err)
	}
}

fn test_entity_ref_and_clone_destroy() ! {
	f := robotics.new_frame_id('world')!
	mut er := new_entity_ref(EntityRefSpec{
		entity_id:         'ent-1'
		frame:             f
		origin:            .sensor_observed_fact
		provenance_source: 'lidar-01'
	})!
	assert er.is_valid()
	assert er.entity_id() == 'ent-1'
	assert er.origin() == .sensor_observed_fact
	assert er.provenance_source() == 'lidar-01'

	mut er2 := er.clone()
	er.destroy()
	er.destroy()
	assert !er.is_valid()
	assert er2.is_valid()
	assert er2.entity_id() == 'ent-1'
	er2.destroy()
	assert !er2.is_valid()
}

fn test_scene_sync_and_convention_check() ! {
	mut mc := clock.new_manual_clock(clock.from_v_time(time.unix(1700000000), .manual)!,
		1_000_000)!
	t0 := provenance.from_instant(mc.monotonic_now()!)!
	cfg := make_test_world_config(.rep103_enu, t0.domain_id())!
	mut wm := new_world_model(cfg)!

	mut snap_ok := make_test_scene_snapshot(.rep103_enu)!
	rev1 := wm.sync_scene_snapshot(&snap_ok, t0)!
	assert rev1.value() == 2
	snap_ok.destroy()

	mut snap_bad := make_test_scene_snapshot(.ned)!
	if _ := wm.sync_scene_snapshot(&snap_bad, t0) {
		assert false
	} else {
		assert errors.code_of(err) == err_invalid_input
		errors.destroy_error(err)
	}
	snap_bad.destroy()

	mut ws := wm.snapshot(t0)!
	assert ws.fact_count() == 1
	assert ws.estimate_count() == 0
	mut f0 := ws.fact_at(0)!
	assert f0.entity_id() == 'pallet-1'
	assert f0.origin() == .scene_static_fact
	assert f0.pose() != none
	f0.destroy()
	ws.destroy()
	wm.destroy()
	mc.destroy()
}

fn test_fact_vs_estimate_separation_and_missing() ! {
	mut mc := clock.new_manual_clock(clock.from_v_time(time.unix(1700000000), .manual)!,
		1_000_000)!
	defer {
		mc.destroy()
	}
	t0 := provenance.from_instant(mc.monotonic_now()!)!
	cfg := make_test_world_config(.rep103_enu, t0.domain_id())!
	mut wm := new_world_model(cfg)!
	defer {
		wm.destroy()
	}

	f_frame := robotics.new_frame_id('world')!
	mut dig_bytes := [u8(0x01), 0x02]
	defer {
		unsafe { dig_bytes.free() }
	}
	if _ := wm.record_observed_fact(WorldFactSpec{
		entity:      EntityRefSpec{
			entity_id:         'bad-prob'
			frame:             f_frame
			origin:            .perception_probabilistic_estimate
			provenance_source: 'det'
			model_digest:      inspect.sha256_bytes(dig_bytes)
		}
		observed_at: t0
		quality:     quality.valid()
	}, t0) {
		assert false
	} else {
		assert errors.code_of(err) == err_origin_mismatch
		errors.destroy_error(err)
	}

	mut rep := make_test_perception_report(t0, 'det-1', 'forklift')!
	defer {
		rep.destroy()
	}
	wm.ingest_perception_report(&rep, t0)!
	wm.mark_entity_missing('forklift-7', t0)!

	mut ws := wm.snapshot(t0)!
	defer {
		ws.destroy()
	}
	assert ws.fact_count() == 0
	assert ws.estimate_count() == 1
	assert ws.missing_count() == 1
	assert ws.missing_at(0) or { '' } == 'forklift-7'
	assert ws.missing_at(1) == none
	assert ws.find_fact('det-1') == none
	assert ws.find_fact('forklift-7') == none
	mut est := ws.find_estimate('det-1') or {
		assert false
		return
	}
	defer {
		est.destroy()
	}
	assert est.label() == 'forklift'

	if _ := ws.fact_at(0) {
		assert false
	} else {
		assert errors.code_of(err) == err_not_found
		errors.destroy_error(err)
	}
	if _ := ws.estimate_at(5) {
		assert false
	} else {
		assert errors.code_of(err) == err_not_found
		errors.destroy_error(err)
	}
}

fn test_clock_domain_staleness_and_localization() ! {
	mut mc_box := [
		clock.new_manual_clock(clock.from_v_time(time.unix(1700000000), .manual)!,
			1_000_000)!,
	]
	defer {
		mc_box[0].destroy()
		unsafe { mc_box.free() }
	}
	t0 := provenance.from_instant(mc_box[0].monotonic_now()!)!
	cfg := make_test_world_config(.rep103_enu, t0.domain_id())!
	mut wm_box := [new_world_model(cfg)!]
	defer {
		wm_box[0].destroy()
		unsafe { wm_box.free() }
	}

	// Cross clock domain
	t_ext := provenance.from_device_clock(77, 1_000_000)!
	if _ := wm_box[0].mark_entity_missing('m1', t_ext) {
		assert false
	} else {
		assert errors.code_of(err) == err_clock_domain_mismatch
		errors.destroy_error(err)
	}

	// Stale observation
	mc_box[0].advance(600 * time.millisecond)!
	t_now := provenance.from_instant(mc_box[0].monotonic_now()!)!
	f_frame := robotics.new_frame_id('world')!
	if _ := wm_box[0].record_observed_fact(WorldFactSpec{
		entity:      EntityRefSpec{
			entity_id:         'stale-1'
			frame:             f_frame
			origin:            .sensor_observed_fact
			provenance_source: 'lidar'
		}
		observed_at: t0
		quality:     quality.valid()
	}, t_now) {
		assert false
	} else {
		assert errors.code_of(err) == err_stale_observation
		errors.destroy_error(err)
	}

	// Localization update + snapshot freshness
	map_f := robotics.new_frame_id('map')!
	base_f := robotics.new_frame_id('base_link')!
	mut loc_box := [
		localization.new_localizer(localization.LocalizationConfig{
			map_frame:         map_f
			base_frame:        base_f
			unit:              units.unit_meter()
			max_age:           500 * time.millisecond
			max_position_std:  0.5
			max_angle_std_rad: 0.2
			min_confidence:    0.5
		})!,
	]
	defer {
		loc_box[0].destroy()
		unsafe { loc_box.free() }
	}
	mut status_box := [loc_box[0].observe(t_now)!]
	defer {
		status_box[0].destroy()
		unsafe { status_box.free() }
	}
	wm_box[0].update_localization(unsafe { &status_box[0] })!

	mut ws_box := [wm_box[0].snapshot(t_now)!]
	defer {
		ws_box[0].destroy()
		unsafe { ws_box.free() }
	}
	assert ws_box[0].localization_state() == .unknown
	fresh1 := ws_box[0].is_fresh_at(t_now, 100 * time.millisecond)!
	assert fresh1
	mc_box[0].advance(200 * time.millisecond)!
	t_later := provenance.from_instant(mc_box[0].monotonic_now()!)!
	fresh2 := ws_box[0].is_fresh_at(t_later, 100 * time.millisecond)!
	assert !fresh2
	_ = uncertainty.Uncertainty{}
	_ = mapping.MapRef{}
	_ = state.Revision{}
}

fn test_localization_staleness_and_regression() ! {
	f_root := robotics.new_frame_id('map')!
	f_base := robotics.new_frame_id('base_link')!
	mut mc_box := [
		clock.new_manual_clock(clock.from_v_time(time.unix(1700000000), .manual)!,
			1_000_000)!,
	]
	defer {
		mc_box[0].destroy()
		unsafe { mc_box.free() }
	}
	t0 := provenance.from_instant(mc_box[0].monotonic_now()!)!

	mut om_box := [
		mapping.new_occupancy_map(mapping.OccupancyGridConfig{
			map_id:             'w-loc-map'
			frame:              f_root
			unit:               units.unit_meter()
			width:              4
			height:             4
			resolution:         0.5
			origin_x:           0.0
			origin_y:           0.0
			max_memory_bytes:   4096
			max_age:            500 * time.millisecond
			occupied_threshold: 0.7
			free_threshold:     0.3
		}, t0)!,
	]
	defer {
		om_box[0].destroy()
		unsafe { om_box.free() }
	}
	mut mr_box := [om_box[0].map_ref()!]
	defer {
		mr_box[0].destroy()
		unsafe { mr_box.free() }
	}
	mut loc_box := [
		localization.new_localizer(localization.LocalizationConfig{
			map_frame:         f_root
			base_frame:        f_base
			unit:              units.unit_meter()
			max_age:           500 * time.millisecond
			max_position_std:  0.25
			max_angle_std_rad: 0.1
			min_confidence:    0.5
		})!,
	]
	defer {
		loc_box[0].destroy()
		unsafe { loc_box.free() }
	}
	mut src_box := [provenance.new_source('world.loc')!]
	defer {
		src_box[0].destroy()
		unsafe { src_box.free() }
	}
	mut mdl_box := [provenance.new_model('world.ekf', '1.0', .kalman_filter)!]
	defer {
		mdl_box[0].destroy()
		unsafe { mdl_box.free() }
	}
	pose_t0 := spatial.new_pose(f_root, geometry.new_point3(1.0, 2.0, 0.0, units.unit_meter())!,
		spatial.quaternion_identity())!
	mut pe_t0_box := [
		unsafe {
			localization.new_pose_estimate(pose_t0, &src_box[0], &mdl_box[0], t0,
				quality.valid(), 0.05, 0.02, 0.95, mr_box[0].revision())!
		},
	]
	defer {
		pe_t0_box[0].destroy()
		unsafe { pe_t0_box.free() }
	}
	unsafe { loc_box[0].update_pose(&pe_t0_box[0], &mr_box[0], t0)! }
	mut lstat_t0_box := [loc_box[0].observe(t0)!]
	defer {
		lstat_t0_box[0].destroy()
		unsafe { lstat_t0_box.free() }
	}

	w_cfg := WorldConfig{
		world_id:            'w-stale-test'
		root_frame:          f_root
		convention:          .rep103_enu
		max_facts:           8
		max_estimates:       8
		max_missing:         8
		max_observation_age: 200 * time.millisecond
		clock_domain:        .monotonic_manual
		clock_domain_id:     t0.domain_id()
	}
	mut wm_box := [new_world_model(w_cfg)!]
	defer {
		wm_box[0].destroy()
		unsafe { wm_box.free() }
	}
	unsafe { wm_box[0].update_localization(&lstat_t0_box[0])! }

	mut ws_fresh_box := [wm_box[0].snapshot(t0)!]
	defer {
		ws_fresh_box[0].destroy()
		unsafe { ws_fresh_box.free() }
	}
	assert ws_fresh_box[0].localization_state() == .tracking

	// Advance past max_observation_age (200ms) -> new snapshot must report .stale!
	mc_box[0].advance(300 * time.millisecond)!
	t_later := provenance.from_instant(mc_box[0].monotonic_now()!)!
	mut ws_stale_box := [wm_box[0].snapshot(t_later)!]
	defer {
		ws_stale_box[0].destroy()
		unsafe { ws_stale_box.free() }
	}
	assert ws_stale_box[0].localization_state() == .stale
	assert !ws_fresh_box[0].digest().equal(ws_stale_box[0].digest())

	// Localization regression rejected: update with t_later then t0 -> err_invalid_input
	mut pe_later_box := [
		unsafe {
			localization.new_pose_estimate(pose_t0, &src_box[0], &mdl_box[0], t_later,
				quality.valid(), 0.05, 0.02, 0.95, mr_box[0].revision())!
		},
	]
	defer {
		pe_later_box[0].destroy()
		unsafe { pe_later_box.free() }
	}
	unsafe { loc_box[0].update_pose(&pe_later_box[0], &mr_box[0], t_later)! }
	mut lstat_later_box := [loc_box[0].observe(t_later)!]
	defer {
		lstat_later_box[0].destroy()
		unsafe { lstat_later_box.free() }
	}
	unsafe { wm_box[0].update_localization(&lstat_later_box[0])! }
	lstat_t0_ptr := unsafe { &lstat_t0_box[0] }
	if _ := wm_box[0].update_localization(lstat_t0_ptr) {
		assert false, 'expected localization timestamp regression rejection'
	} else {
		assert errors.code_of(err) == err_invalid_input
		errors.destroy_error(err)
	}
}

fn test_hierarchy_composition_and_digest_completeness() ! {
	f_root := robotics.new_frame_id('map')!
	f_a := robotics.new_frame_id('link_a')!
	f_b := robotics.new_frame_id('link_b')!
	mut mc_box := [
		clock.new_manual_clock(clock.from_v_time(time.unix(1700000000), .manual)!,
			1_000_000)!,
	]
	defer {
		mc_box[0].destroy()
		unsafe { mc_box.free() }
	}
	t0 := provenance.from_instant(mc_box[0].monotonic_now()!)!

	w_cfg := WorldConfig{
		world_id:            'w-hier-test'
		root_frame:          f_root
		convention:          .rep103_enu
		max_facts:           8
		max_estimates:       8
		max_missing:         8
		max_observation_age: 200 * time.millisecond
		clock_domain:        .monotonic_manual
		clock_domain_id:     t0.domain_id()
	}
	mut wm_box := [new_world_model(w_cfg)!]
	defer {
		wm_box[0].destroy()
		unsafe { wm_box.free() }
	}

	// Two-level rotated scene hierarchy composes accurately into root_frame
	mut sc_box := [
		scene.new_scene(scene.SceneConfig{
			scene_id:      's-hier'
			root_frame:    f_root
			unit:          units.unit_meter()
			convention:    .rep103_enu
			max_nodes:     8
			max_meshes:    4
			max_materials: 4
			max_assets:    4
			sandbox:       scene.AssetSandboxPolicy{
				allowed_root:         '/assets'
				max_asset_bytes:      1024
				max_vertices:         16
				max_triangles:        16
				require_digest_match: true
			}
		})!,
	]
	defer {
		sc_box[0].destroy()
		unsafe { sc_box.free() }
	}
	q_z90 := spatial.quaternion_from_axis_angle(0.0, 0.0, 1.0, 1.5707963267948966)!
	tr_a := spatial.new_transform(f_root, f_a, geometry.new_point3(1.0, 0.0, 0.0, units.unit_meter())!,
		q_z90)!
	sc_box[0].upsert_node(scene.SceneNodeSpec{
		id:              'a'
		parent_id:       ''
		frame:           f_a
		local_transform: tr_a
	})!
	tr_b := spatial.new_transform(f_a, f_b, geometry.new_point3(0.0, 2.0, 0.0, units.unit_meter())!,
		spatial.quaternion_identity())!
	sc_box[0].upsert_node(scene.SceneNodeSpec{
		id:              'b'
		parent_id:       'a'
		frame:           f_b
		local_transform: tr_b
	})!
	mut sc_snap_box := [sc_box[0].snapshot()!]
	defer {
		sc_snap_box[0].destroy()
		unsafe { sc_snap_box.free() }
	}
	unsafe { wm_box[0].sync_scene_snapshot(&sc_snap_box[0], t0)! }
	mut ws_hier_box := [wm_box[0].snapshot(t0)!]
	defer {
		ws_hier_box[0].destroy()
		unsafe { ws_hier_box.free() }
	}
	mut found_b := false
	for i := 0; i < ws_hier_box[0].fact_count(); i++ {
		mut f := ws_hier_box[0].fact_at(i)!
		if f.entity_id() == 'b' {
			found_b = true
			assert f.frame().equals(f_root)
			pb := f.pose() or {
				f.destroy()
				assert false
				return
			}
			assert pb.frame().equals(f_root)
			pos_b := pb.position()
			assert pos_b.x() > -1.0001 && pos_b.x() < -0.9999
			assert pos_b.y() > -0.0001 && pos_b.y() < 0.0001
		}
		f.destroy()
	}
	assert found_b

	// Two independent worlds with identical IDs, rev, timestamp but different fact pose coords -> different digests
	mut wm1_box := [new_world_model(w_cfg)!]
	defer {
		wm1_box[0].destroy()
		unsafe { wm1_box.free() }
	}
	mut wm2_box := [new_world_model(w_cfg)!]
	defer {
		wm2_box[0].destroy()
		unsafe { wm2_box.free() }
	}
	p1 := spatial.new_pose(f_root, geometry.new_point3(1.0, 2.0, 3.0, units.unit_meter())!,
		spatial.quaternion_identity())!
	p2 := spatial.new_pose(f_root, geometry.new_point3(4.0, 5.0, 6.0, units.unit_meter())!,
		spatial.quaternion_identity())!
	wm1_box[0].record_observed_fact(WorldFactSpec{
		entity:      EntityRefSpec{
			entity_id:         'obj-1'
			frame:             f_root
			origin:            .sensor_observed_fact
			provenance_source: 'cam-1'
		}
		has_pose:    true
		pose:        p1
		observed_at: t0
		quality:     quality.valid()
	}, t0)!
	wm2_box[0].record_observed_fact(WorldFactSpec{
		entity:      EntityRefSpec{
			entity_id:         'obj-1'
			frame:             f_root
			origin:            .sensor_observed_fact
			provenance_source: 'cam-1'
		}
		has_pose:    true
		pose:        p2
		observed_at: t0
		quality:     quality.valid()
	}, t0)!
	mut s1_box := [wm1_box[0].snapshot(t0)!]
	defer {
		s1_box[0].destroy()
		unsafe { s1_box.free() }
	}
	mut s2_box := [wm2_box[0].snapshot(t0)!]
	defer {
		s2_box[0].destroy()
		unsafe { s2_box.free() }
	}
	assert s1_box[0].revision().value() == s2_box[0].revision().value()
	assert !s1_box[0].digest().equal(s2_box[0].digest())
}

fn assert_world_snap_not_fresh(ws &WorldSnapshot, now provenance.SampleTime) ! {
	f := ws.is_fresh_at(now, 1 * time.second)!
	assert !f
}

fn test_hardening_world_overflow_staleness() ! {
	f_root := robotics.new_frame_id('world')!
	t0 := provenance.from_device_clock(7, u64(100))!
	t_far := provenance.from_device_clock(7, u64(max_i64) + u64(1000))!
	mut wm_box := [
		new_world_model(WorldConfig{
			world_id:            'w-ovf'
			root_frame:          f_root
			convention:          .rep103_enu
			max_facts:           4
			max_estimates:       4
			max_missing:         4
			max_observation_age: 1 * time.second
			clock_domain:        .external_device
			clock_domain_id:     7
		})!,
	]
	defer {
		wm_box[0].destroy()
		unsafe { wm_box.free() }
	}
	// record_observed_fact with age > max_i64 ns must fail with err_stale_observation (not err_invalid_input).
	if _ := wm_box[0].record_observed_fact(WorldFactSpec{
		entity:      EntityRefSpec{
			entity_id:         'f-ovf'
			frame:             f_root
			origin:            .sensor_observed_fact
			provenance_source: 'lidar'
		}
		observed_at: t0
		quality:     quality.valid()
	}, t_far) {
		assert false, 'overflow-stale fact must fail with err_stale_observation'
	} else {
		assert errors.code_of(err) == err_stale_observation
		errors.destroy_error(err)
	}
	// WorldSnapshot.is_fresh_at with age > max_i64 ns must return false (not error).
	mut ws_box := [wm_box[0].snapshot(t0)!]
	defer {
		ws_box[0].destroy()
		unsafe { ws_box.free() }
	}
	assert_world_snap_not_fresh(unsafe { &ws_box[0] }, t_far)!
}
