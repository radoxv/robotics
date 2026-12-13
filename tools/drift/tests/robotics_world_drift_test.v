module main

import ai.multimodal
import base.clock
import base.context as bctx
import base.errors
import drift_v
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
import robotics.world
import time
import x.json2

struct DriftWorldPerceptionProvider {
mut:
	det_id string
}

fn drift_world_perception_analyze(self voidptr, mut _ctx bctx.Context, frame &sensors.CalibratedFrame, policy perception.PerceptionPolicy) !perception.PerceptionOutput {
	p := unsafe { &DriftWorldPerceptionProvider(self) }
	sf := frame.sensor_frame_ref()
	mut dig_bytes := [u8(0x10), 0x20, 0x30, 0x40]
	defer {
		unsafe { dig_bytes.free() }
	}
	dig := inspect.sha256_bytes(dig_bytes)
	b := geometry.new_bounds3(0.0, 0.0, 0.0, 1.0, 1.0, 1.0, units.unit_meter())!
	mut dets := [
		perception.DetectionSpec{
			detection_id:     p.det_id
			label:            'pallet'
			confidence:       0.9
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
		model_name:        'drift-world-det'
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

fn make_drift_world_cfg(conv robotics.Convention, dom_id u64) !world.WorldConfig {
	root := robotics.new_frame_id('world')!
	return world.WorldConfig{
		world_id:            'w-drift'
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

fn make_drift_scene_snapshot(conv robotics.Convention) !scene.SceneSnapshot {
	root := robotics.new_frame_id('world')!
	node_f := robotics.new_frame_id('rack_1')!
	mut sc := scene.new_scene(scene.SceneConfig{
		scene_id:      'sc-drift'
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
	})!
	defer {
		sc.destroy()
	}
	tr := spatial.new_transform(root, node_f, geometry.new_point3(1.0, 0.0, 0.0, units.unit_meter())!,
		spatial.quaternion_identity())!
	sc.upsert_node(scene.SceneNodeSpec{
		id:              'rack-1'
		frame:           node_f
		local_transform: tr
	})!
	return sc.snapshot()
}

fn make_drift_perception_report(t_obs provenance.SampleTime, det_id string) !perception.PerceptionReport {
	mount_f := robotics.new_frame_id('base_link')!
	cam_f := robotics.new_frame_id('cam_front')!
	ext := spatial.new_transform(mount_f, cam_f, geometry.new_point3(0.1, 0.0, 0.4,
		units.unit_meter())!, spatial.quaternion_identity())!
	mut intr := [500.0, 500.0]
	mut cal := sensors.new_calibration(sensors.CalibrationSpec{
		calibration_id: 'cal-drift-w'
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
	defer {
		cal.destroy()
	}
	mut payload := [u8(0x01), 0x02, 0x03, 0x04]
	defer {
		unsafe { payload.free() }
	}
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
	}, payload)!
	defer {
		sf.destroy()
	}
	mut cf := sensors.new_calibrated_frame(&sf, &cal, false)!
	defer {
		cf.destroy()
	}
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
	mut prov_state := &DriftWorldPerceptionProvider{
		det_id: det_id
	}
	defer {
		unsafe { free(prov_state) }
	}
	prov := perception.PerceptionProviderRef{
		self:       prov_state
		analyze_fn: drift_world_perception_analyze
	}
	mut analyzer := perception.new_analyzer(pol, prov)!
	defer {
		analyzer.destroy()
	}
	mut b_ctx := bctx.background()
	defer {
		b_ctx.destroy()
	}
	return analyzer.analyze(mut b_ctx, &cf, t_obs)!
}

fn run_robotics_world_case(mut ctx drift_v.DriftContext, case_id string) ! {
	op := ctx.when_str(case_id, 'operation')!
	mut ok := true
	mut err_code := ''
	mut category := ''
	mut status := ''
	mut int_out := i64(0)
	mut int_sec := i64(0)
	mut num_out := 0.0
	mut num_sec := 0.0
	mut before_rev := i64(0)
	mut after_rev := i64(0)
	mut bool_out := false
	mut bool_sec := false
	mut text_out := ''
	observed_writes := []string{}

	match op {
		'world_honest_predicates' {
			bool_out = world.fabricates_missing_observations()
			bool_sec = world.merges_estimates_as_ground_truth()
		}
		'world_sync_scene_facts' {
			mut mc := clock.new_manual_clock(clock.from_v_time(time.unix(1700000000),
				.manual)!, 1_000_000)!
			defer {
				mc.destroy()
			}
			t0 := provenance.from_instant(mc.monotonic_now()!)!
			mut wm := world.new_world_model(make_drift_world_cfg(.rep103_enu, t0.domain_id())!)!
			defer {
				wm.destroy()
			}
			mut snap := make_drift_scene_snapshot(.rep103_enu)!
			defer {
				snap.destroy()
			}
			wm.sync_scene_snapshot(&snap, t0)!
			mut ws := wm.snapshot(t0)!
			defer {
				ws.destroy()
			}
			int_out = i64(ws.fact_count())
			int_sec = i64(ws.estimate_count())
		}
		'world_scene_convention_mismatch' {
			mut mc := clock.new_manual_clock(clock.from_v_time(time.unix(1700000000),
				.manual)!, 1_000_000)!
			defer {
				mc.destroy()
			}
			t0 := provenance.from_instant(mc.monotonic_now()!)!
			mut wm := world.new_world_model(make_drift_world_cfg(.rep103_enu, t0.domain_id())!)!
			defer {
				wm.destroy()
			}
			mut snap := make_drift_scene_snapshot(.ned)!
			defer {
				snap.destroy()
			}
			if _ := wm.sync_scene_snapshot(&snap, t0) {
				ok = true
			} else {
				ok = false
				err_code = '${errors.code_of(err)}'
				category = errors.code_name(errors.category_of(err))
				errors.destroy_error(err)
			}
		}
		'world_ingest_perception_estimates' {
			mut mc := clock.new_manual_clock(clock.from_v_time(time.unix(1700000000),
				.manual)!, 1_000_000)!
			defer {
				mc.destroy()
			}
			t0 := provenance.from_instant(mc.monotonic_now()!)!
			mut wm := world.new_world_model(make_drift_world_cfg(.rep103_enu, t0.domain_id())!)!
			defer {
				wm.destroy()
			}
			mut rep := make_drift_perception_report(t0, 'det-1')!
			defer {
				rep.destroy()
			}
			wm.ingest_perception_report(&rep, t0)!
			mut ws := wm.snapshot(t0)!
			defer {
				ws.destroy()
			}
			int_out = i64(ws.fact_count())
			int_sec = i64(ws.estimate_count())
			mut est := ws.estimate_at(0)!
			defer {
				est.destroy()
			}
			text_out = est.entity_id().clone()
		}
		'world_reject_estimate_as_fact' {
			mut mc := clock.new_manual_clock(clock.from_v_time(time.unix(1700000000),
				.manual)!, 1_000_000)!
			defer {
				mc.destroy()
			}
			t0 := provenance.from_instant(mc.monotonic_now()!)!
			mut wm := world.new_world_model(make_drift_world_cfg(.rep103_enu, t0.domain_id())!)!
			defer {
				wm.destroy()
			}
			f_frame := robotics.new_frame_id('world')!
			mut dig_bytes := [u8(0x01), 0x02]
			defer {
				unsafe { dig_bytes.free() }
			}
			if _ := wm.record_observed_fact(world.WorldFactSpec{
				entity:      world.EntityRefSpec{
					entity_id:         'det-bad'
					frame:             f_frame
					origin:            .perception_probabilistic_estimate
					provenance_source: 'det'
					model_digest:      inspect.sha256_bytes(dig_bytes)
				}
				observed_at: t0
				quality:     quality.valid()
			}, t0) {
				ok = true
			} else {
				ok = false
				err_code = '${errors.code_of(err)}'
				category = errors.code_name(errors.category_of(err))
				errors.destroy_error(err)
			}
		}
		'world_missing_entity_marked' {
			eid := ctx.when_str(case_id, 'text_arg')!
			mut mc := clock.new_manual_clock(clock.from_v_time(time.unix(1700000000),
				.manual)!, 1_000_000)!
			defer {
				mc.destroy()
			}
			t0 := provenance.from_instant(mc.monotonic_now()!)!
			mut wm := world.new_world_model(make_drift_world_cfg(.rep103_enu, t0.domain_id())!)!
			defer {
				wm.destroy()
			}
			wm.mark_entity_missing(eid, t0)!
			mut ws := wm.snapshot(t0)!
			defer {
				ws.destroy()
			}
			int_out = i64(ws.missing_count())
			text_out = (ws.missing_at(0) or { '' }).clone()
			bool_out = ws.find_fact(eid) != none
		}
		'world_clock_domain_mismatch' {
			mut wm := world.new_world_model(make_drift_world_cfg(.rep103_enu, 1)!)!
			defer {
				wm.destroy()
			}
			t_ext := provenance.from_device_clock(99, 1_000_000)!
			if _ := wm.mark_entity_missing('m-bad', t_ext) {
				ok = true
			} else {
				ok = false
				err_code = '${errors.code_of(err)}'
				category = errors.code_name(errors.category_of(err))
				errors.destroy_error(err)
			}
		}
		'world_stale_observation' {
			mut mc := clock.new_manual_clock(clock.from_v_time(time.unix(1700000000),
				.manual)!, 1_000_000)!
			defer {
				mc.destroy()
			}
			t0 := provenance.from_instant(mc.monotonic_now()!)!
			mc.advance(600 * time.millisecond)!
			t_now := provenance.from_instant(mc.monotonic_now()!)!
			mut wm := world.new_world_model(make_drift_world_cfg(.rep103_enu, t0.domain_id())!)!
			defer {
				wm.destroy()
			}
			f_frame := robotics.new_frame_id('world')!
			if _ := wm.record_observed_fact(world.WorldFactSpec{
				entity:      world.EntityRefSpec{
					entity_id:         'f-stale'
					frame:             f_frame
					origin:            .sensor_observed_fact
					provenance_source: 'lidar'
				}
				observed_at: t0
				quality:     quality.valid()
			}, t_now) {
				ok = true
			} else {
				ok = false
				err_code = '${errors.code_of(err)}'
				category = errors.code_name(errors.category_of(err))
				errors.destroy_error(err)
			}
		}
		'world_snapshot_revision_digest' {
			mut mc := clock.new_manual_clock(clock.from_v_time(time.unix(1700000000),
				.manual)!, 1_000_000)!
			defer {
				mc.destroy()
			}
			t0 := provenance.from_instant(mc.monotonic_now()!)!
			mut wm := world.new_world_model(make_drift_world_cfg(.rep103_enu, t0.domain_id())!)!
			defer {
				wm.destroy()
			}
			before_rev = i64(wm.revision().value())
			mut ws0 := wm.snapshot(t0)!
			defer {
				ws0.destroy()
			}
			wm.mark_entity_missing('m-1', t0)!
			wm.mark_entity_missing('m-2', t0)!
			after_rev = i64(wm.revision().value())
			mut ws1 := wm.snapshot(t0)!
			defer {
				ws1.destroy()
			}
			bool_out = ws1.digest().is_valid() && !ws1.digest().equal(ws0.digest())
		}
		else {
			return error('unsupported operation: ${op}')
		}
	}

	mut obs_map := map[string]json2.Any{}
	obs_map['ok'] = json2.Any(ok)
	obs_map['error_code'] = json2.Any(err_code)
	obs_map['category'] = json2.Any(category)
	obs_map['status'] = json2.Any(status)
	obs_map['int_output'] = json2.Any(int_out)
	obs_map['int_secondary'] = json2.Any(int_sec)
	obs_map['num_output'] = json2.Any(num_out)
	obs_map['num_secondary'] = json2.Any(num_sec)
	obs_map['before_rev'] = json2.Any(before_rev)
	obs_map['after_rev'] = json2.Any(after_rev)
	obs_map['bool_output'] = json2.Any(bool_out)
	obs_map['bool_secondary'] = json2.Any(bool_sec)
	obs_map['text_output'] = json2.Any(text_out)
	obs := json2.Any(obs_map).json_str()
	defer {
		unsafe {
			obs.free()
			if err_code != '' {
				err_code.free()
			}
			if text_out != '' {
				text_out.free()
			}
		}
	}
	ctx.check_projection(case_id, obs)!
	if !ctx.in_mutation {
		payload := json2.decode[json2.Any](obs)!
		ctx.record_observation_with_writes(case_id, payload, observed_writes)
	}
}

fn test_robotics_world_contract() ! {
	cases := [
		'honest-no-fabrication-and-no-merge-predicates',
		'scene-sync-populates-static-facts-only',
		'scene-sync-rejects-convention-mismatch',
		'perception-ingests-only-into-estimates',
		'reject-probabilistic-origin-as-observed-fact',
		'missing-entities-preserved-explicitly',
		'reject-cross-clock-domain-observation',
		'reject-stale-observation',
		'snapshot-revision-monotonic-and-digested',
	]
	outcome := drift_v.run_drift_case(drift_v.RunOptions{
		contract: 'robotics-world'
		test:     'tools.drift.tests.robotics_world_drift_test#test_robotics_world_contract'
		cases:    cases
	}, fn (mut ctx drift_v.DriftContext) ! {
		for cid in ctx.cases {
			run_robotics_world_case(mut ctx, cid)!
		}
	})!
	assert outcome == 'passed'
}
