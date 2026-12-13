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
import robotics
import robotics.perception
import robotics.scene
import robotics.sensors
import time

struct LawPerceptionProvider {
mut:
	det_id string
}

fn law_perception_analyze(self voidptr, mut _ctx bctx.Context, frame &sensors.CalibratedFrame, policy perception.PerceptionPolicy) !perception.PerceptionOutput {
	p := unsafe { &LawPerceptionProvider(self) }
	sf := frame.sensor_frame_ref()
	mut dig_bytes := [u8(0x55), 0x66, 0x77, 0x88]
	defer {
		unsafe { dig_bytes.free() }
	}
	dig := inspect.sha256_bytes(dig_bytes)
	b := geometry.new_bounds3(0.0, 0.0, 0.0, 1.0, 1.0, 1.0, units.unit_meter())!
	mut dets := [
		perception.DetectionSpec{
			detection_id:     p.det_id
			label:            'obstacle'
			confidence:       0.85
			bounds:           b
			frame:            sf.frame()
			source_sensor_id: 'cam-law'
			is_unknown:       false
			quality:          sf.quality()
		},
	]
	defer {
		unsafe { dets.free() }
	}
	return perception.new_perception_output(perception.PerceptionOutputSpec{
		model_name:        'law-detector'
		model_version:     '1.0.0'
		model_digest:      dig
		modality:          .image
		quality:           sf.quality()
		drift:             .nominal
		uncertainty_score: 0.15
		detections:        dets
		has_segmentation:  false
	}, policy)
}

fn make_law_report(t_obs provenance.SampleTime, det_id string) !perception.PerceptionReport {
	mount_f := robotics.new_frame_id('base_link')!
	cam_f := robotics.new_frame_id('cam_front')!
	ext := spatial.new_transform(mount_f, cam_f, geometry.new_point3(0.1, 0.0, 0.4,
		units.unit_meter())!, spatial.quaternion_identity())!
	mut intr := [500.0, 500.0]
	mut cal := sensors.new_calibration(sensors.CalibrationSpec{
		calibration_id: 'cal-law'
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
		sensor_id:         'cam-law'
		frame:             cam_f
		source_id:         'dev.cam.law'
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
	mut prov_state := &LawPerceptionProvider{
		det_id: det_id
	}
	prov := perception.PerceptionProviderRef{
		self:       prov_state
		analyze_fn: law_perception_analyze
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

// Law §10: Fact/Estimate Separation & Non-Fabrication Law.
fn test_law_fact_estimate_separation_and_non_fabrication() ! {
	mut mc := clock.new_manual_clock(clock.from_v_time(time.unix(1700000000), .manual)!,
		1_000_000)!
	defer {
		mc.destroy()
	}
	t0 := provenance.from_instant(mc.monotonic_now()!)!
	root := robotics.new_frame_id('world')!
	mut wm := new_world_model(WorldConfig{
		world_id:            'w-law'
		root_frame:          root
		convention:          .rep103_enu
		max_facts:           32
		max_estimates:       32
		max_missing:         32
		max_observation_age: 1 * time.second
		clock_domain:        .monotonic_manual
		clock_domain_id:     t0.domain_id()
	})!
	defer {
		wm.destroy()
	}

	det_ids := ['det-law-0', 'det-law-1', 'det-law-2', 'det-law-3', 'det-law-4']!
	miss_ids := ['missing-law-0', 'missing-law-1', 'missing-law-2', 'missing-law-3', 'missing-law-4']!
	mut expected_facts := 0
	mut expected_ests := 0
	mut expected_missing := 0
	for step := 0; step < 5; step++ {
		det_id := det_ids[step]
		mut rep := make_law_report(t0, det_id)!
		wm.ingest_perception_report(&rep, t0)!
		rep.destroy()
		expected_ests++

		miss_id := miss_ids[step]
		wm.mark_entity_missing(miss_id, t0)!
		expected_missing++

		mut ws := wm.snapshot(t0)!
		assert ws.fact_count() == expected_facts
		assert ws.estimate_count() == expected_ests
		assert ws.missing_count() == expected_missing
		assert ws.find_fact(det_id) == none
		assert ws.find_fact(miss_id) == none
		assert ws.find_estimate(miss_id) == none
		mut est := ws.find_estimate(det_id) or {
			ws.destroy()
			assert false
			return
		}
		est.destroy()
		ws.destroy()
	}
}

// Law §10: Scene convention enforcement & snapshot isolation / revision monotonicity.
fn test_law_scene_convention_and_snapshot_isolation() ! {
	mut mc := clock.new_manual_clock(clock.from_v_time(time.unix(1700000000), .manual)!,
		1_000_000)!
	defer {
		mc.destroy()
	}
	t0 := provenance.from_instant(mc.monotonic_now()!)!
	root := robotics.new_frame_id('world')!
	mut wm := new_world_model(WorldConfig{
		world_id:            'w-law-scene'
		root_frame:          root
		convention:          .rep103_enu
		max_facts:           16
		max_estimates:       16
		max_missing:         16
		max_observation_age: 1 * time.second
		clock_domain:        .monotonic_manual
		clock_domain_id:     t0.domain_id()
	})!
	defer {
		wm.destroy()
	}

	mut ws0 := wm.snapshot(t0)!
	defer {
		ws0.destroy()
	}
	d0 := ws0.digest()
	r0 := ws0.revision()

	// Incompatible convention fails atomically without advancing revision.
	mut sc_ned := scene.new_scene(scene.SceneConfig{
		scene_id:      'sc-ned'
		root_frame:    root
		unit:          units.unit_meter()
		convention:    .ned
		max_nodes:     4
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
	})!
	defer {
		sc_ned.destroy()
	}
	mut snap_ned := sc_ned.snapshot()!
	defer {
		snap_ned.destroy()
	}
	if _ := wm.sync_scene_snapshot(&snap_ned, t0) {
		assert false
	} else {
		assert errors.code_of(err) == err_invalid_input
		errors.destroy_error(err)
	}
	assert wm.revision().value() == r0.value()

	// Valid mutation advances revision and leaves ws0 isolated.
	wm.mark_entity_missing('item-a', t0)!
	mut ws1 := wm.snapshot(t0)!
	defer {
		ws1.destroy()
	}
	assert ws1.revision().value() == r0.value() + 1
	assert !ws1.digest().equal(d0)
	assert ws0.missing_count() == 0
	assert ws1.missing_count() == 1
}
