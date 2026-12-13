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
import robotics.sensors
import time
import x.json2

struct DriftPerceptionProvider {
mut:
	omit_digest  bool
	upgrade_qual bool
	det_count    int
	det_conf     f64
	det_label    string
}

fn drift_perception_analyze(self voidptr, mut _ctx bctx.Context, frame &sensors.CalibratedFrame, policy perception.PerceptionPolicy) !perception.PerceptionOutput {
	p := unsafe { &DriftPerceptionProvider(self) }
	sf := frame.sensor_frame_ref()
	mut dig_bytes := [u8(0x10), 0x20, 0x30, 0x40]
	defer {
		unsafe { dig_bytes.free() }
	}
	dig := if p.omit_digest { inspect.Digest{} } else { inspect.sha256_bytes(dig_bytes) }
	out_qual := if p.upgrade_qual { quality.valid() } else { sf.quality() }
	b := geometry.new_bounds3(0.0, 0.0, 0.0, 1.0, 1.0, 1.0, units.unit_meter())!
	mut dets := []perception.DetectionSpec{cap: p.det_count}
	unsafe { dets.flags.set(.noslices) }
	defer {
		for i := 0; i < dets.len; i++ {
			unsafe { dets[i].detection_id.free() }
		}
		unsafe { dets.free() }
	}
	lbl := if p.det_label != '' { p.det_label } else { 'object' }
	for i := 0; i < p.det_count; i++ {
		dets << perception.DetectionSpec{
			detection_id:     'det-${i}'
			label:            lbl
			confidence:       p.det_conf
			bounds:           b
			frame:            sf.frame()
			source_sensor_id: 'cam-01'
			is_unknown:       false
			quality:          out_qual
		}
	}
	return perception.new_perception_output(perception.PerceptionOutputSpec{
		model_name:        'drift-detector'
		model_version:     '1.0.0'
		model_digest:      dig
		modality:          .image
		quality:           out_qual
		drift:             .nominal
		uncertainty_score: 0.1
		detections:        dets
		has_segmentation:  false
	}, policy)
}

fn make_drift_policy(min_conf f64, max_dets int) perception.PerceptionPolicy {
	return perception.PerceptionPolicy{
		min_confidence:       min_conf
		max_detections:       max_dets
		max_mask_bytes:       4096
		max_frame_age:        500 * time.millisecond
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
}

fn make_drift_calibrated_frame(t_obs provenance.SampleTime, q quality.Quality) !sensors.CalibratedFrame {
	mount_f := robotics.new_frame_id('base_link')!
	cam_f := robotics.new_frame_id('cam_front')!
	ext := spatial.new_transform(mount_f, cam_f, geometry.new_point3(0.1, 0.0, 0.4,
		units.unit_meter())!, spatial.quaternion_identity())!
	mut intr := [500.0, 500.0]
	mut cal := sensors.new_calibration(sensors.CalibrationSpec{
		calibration_id: 'cal-drift-cam'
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
		quality:           q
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
	cf := sensors.new_calibrated_frame(unsafe { &sf_box[0] }, unsafe { &cal_box[0] },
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
	return cf
}

fn run_robotics_perception_case(mut ctx drift_v.DriftContext, case_id string) ! {
	op := ctx.when_str(case_id, 'operation')!
	defer {
		unsafe { op.free() }
	}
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
		'perception_honest_predicates' {
			bool_out = perception.grants_physical_authority()
			bool_sec = perception.produces_deterministic_ground_truth()
		}
		'perception_analyze_ok' {
			lbl := ctx.when_str(case_id, 'text_arg')!
			defer {
				unsafe { lbl.free() }
			}
			mut mc := clock.new_manual_clock(clock.from_v_time(time.unix(1700000000),
				.manual)!, 1_000_000)!
			defer {
				mc.destroy()
			}
			t0 := provenance.from_instant(mc.monotonic_now()!)!
			mut cf := make_drift_calibrated_frame(t0, quality.valid())!
			defer {
				cf.destroy()
			}
			mut prov := DriftPerceptionProvider{
				det_count: 1
				det_conf:  0.95
				det_label: lbl
			}
			mut az := perception.new_analyzer(make_drift_policy(0.5, 8), perception.PerceptionProviderRef{
				self:       &prov
				analyze_fn: drift_perception_analyze
			})!
			defer {
				az.destroy()
			}
			mut b_ctx := bctx.background()
			mut rep := az.analyze(mut b_ctx, &cf, t0)!
			defer {
				rep.destroy()
			}
			int_out = i64(rep.detection_count())
			status = if rep.drift() == .nominal { 'nominal' } else { 'other' }
			mut d0 := rep.detection_at(0)!
			defer {
				d0.destroy()
			}
			text_out = d0.label().clone()
			bool_out = rep.model_digest().is_valid()
		}
		'perception_low_confidence_unknown' {
			conf := ctx.when_any(case_id, 'num_input')!.f64()
			thresh := ctx.when_any(case_id, 'num_arg')!.f64()
			mut mc := clock.new_manual_clock(clock.from_v_time(time.unix(1700000000),
				.manual)!, 1_000_000)!
			defer {
				mc.destroy()
			}
			t0 := provenance.from_instant(mc.monotonic_now()!)!
			mut cf := make_drift_calibrated_frame(t0, quality.valid())!
			defer {
				cf.destroy()
			}
			mut prov := DriftPerceptionProvider{
				det_count: 1
				det_conf:  conf
				det_label: 'crate'
			}
			mut az := perception.new_analyzer(make_drift_policy(thresh, 8), perception.PerceptionProviderRef{
				self:       &prov
				analyze_fn: drift_perception_analyze
			})!
			defer {
				az.destroy()
			}
			mut b_ctx := bctx.background()
			mut rep := az.analyze(mut b_ctx, &cf, t0)!
			defer {
				rep.destroy()
			}
			mut d0 := rep.detection_at(0)!
			defer {
				d0.destroy()
			}
			bool_out = d0.is_unknown()
		}
		'perception_reject_stale' {
			mut mc := clock.new_manual_clock(clock.from_v_time(time.unix(1700000000),
				.manual)!, 1_000_000)!
			defer {
				mc.destroy()
			}
			t0 := provenance.from_instant(mc.monotonic_now()!)!
			mut cf := make_drift_calibrated_frame(t0, quality.valid())!
			defer {
				cf.destroy()
			}
			mc.advance(800 * time.millisecond)!
			t_now := provenance.from_instant(mc.monotonic_now()!)!
			mut prov := DriftPerceptionProvider{
				det_count: 1
				det_conf:  0.9
			}
			mut az := perception.new_analyzer(make_drift_policy(0.5, 8), perception.PerceptionProviderRef{
				self:       &prov
				analyze_fn: drift_perception_analyze
			})!
			defer {
				az.destroy()
			}
			mut b_ctx := bctx.background()
			if mut rep := az.analyze(mut b_ctx, &cf, t_now) {
				rep.destroy()
				ok = true
			} else {
				ok = false
				err_code = '${errors.code_of(err)}'
				category = errors.code_name(errors.category_of(err))
				errors.destroy_error(err)
			}
		}
		'perception_reject_missing_digest' {
			mut mc := clock.new_manual_clock(clock.from_v_time(time.unix(1700000000),
				.manual)!, 1_000_000)!
			defer {
				mc.destroy()
			}
			t0 := provenance.from_instant(mc.monotonic_now()!)!
			mut cf := make_drift_calibrated_frame(t0, quality.valid())!
			defer {
				cf.destroy()
			}
			mut prov := DriftPerceptionProvider{
				omit_digest: true
				det_count:   1
				det_conf:    0.9
			}
			mut az := perception.new_analyzer(make_drift_policy(0.5, 8), perception.PerceptionProviderRef{
				self:       &prov
				analyze_fn: drift_perception_analyze
			})!
			defer {
				az.destroy()
			}
			mut b_ctx := bctx.background()
			if mut rep := az.analyze(mut b_ctx, &cf, t0) {
				rep.destroy()
				ok = true
			} else {
				ok = false
				err_code = '${errors.code_of(err)}'
				category = errors.code_name(errors.category_of(err))
				errors.destroy_error(err)
			}
		}
		'perception_reject_quality_upgrade' {
			mut mc := clock.new_manual_clock(clock.from_v_time(time.unix(1700000000),
				.manual)!, 1_000_000)!
			defer {
				mc.destroy()
			}
			t0 := provenance.from_instant(mc.monotonic_now()!)!
			unc_q := quality.uncertain(.uncalibrated)!
			mut cf := make_drift_calibrated_frame(t0, unc_q)!
			defer {
				cf.destroy()
			}
			mut prov := DriftPerceptionProvider{
				upgrade_qual: true
				det_count:    1
				det_conf:     0.9
			}
			mut az := perception.new_analyzer(make_drift_policy(0.5, 8), perception.PerceptionProviderRef{
				self:       &prov
				analyze_fn: drift_perception_analyze
			})!
			defer {
				az.destroy()
			}
			mut b_ctx := bctx.background()
			if mut rep := az.analyze(mut b_ctx, &cf, t0) {
				rep.destroy()
				ok = true
			} else {
				ok = false
				err_code = '${errors.code_of(err)}'
				category = errors.code_name(errors.category_of(err))
				errors.destroy_error(err)
			}
		}
		'perception_reject_decomp_bomb' {
			cam_f := robotics.new_frame_id('cam_front')!
			mut data := []u8{len: 100, cap: 100, init: u8(1)}
			defer {
				unsafe { data.free() }
			}
			if mut s := perception.new_segmentation(perception.SegmentationSpec{
				frame:            cam_f
				width:            10
				height:           10
				channels:         1
				class_count:      4
				unknown_class_id: 0
				compressed_bytes: 1
				data:             data
			}, make_drift_policy(0.5, 8)) {
				s.destroy()
				ok = true
			} else {
				ok = false
				err_code = '${errors.code_of(err)}'
				category = errors.code_name(errors.category_of(err))
				errors.destroy_error(err)
			}
		}
		'perception_reject_seg_overflow' {
			cam_f := robotics.new_frame_id('cam_front')!
			if mut s := perception.new_segmentation(perception.SegmentationSpec{
				frame:            cam_f
				width:            u32(0xffffffff)
				height:           u32(0xffffffff)
				channels:         2
				class_count:      4
				unknown_class_id: 0
				compressed_bytes: 10
				data:             []u8{}
			}, make_drift_policy(0.5, 8)) {
				s.destroy()
				ok = true
			} else {
				ok = false
				err_code = '${errors.code_of(err)}'
				category = errors.code_name(errors.category_of(err))
				errors.destroy_error(err)
			}
		}
		'perception_reject_detection_cap' {
			lim := int(ctx.when_int(case_id, 'int_limit')!)
			mut mc := clock.new_manual_clock(clock.from_v_time(time.unix(1700000000),
				.manual)!, 1_000_000)!
			defer {
				mc.destroy()
			}
			t0 := provenance.from_instant(mc.monotonic_now()!)!
			mut cf := make_drift_calibrated_frame(t0, quality.valid())!
			defer {
				cf.destroy()
			}
			mut prov := DriftPerceptionProvider{
				det_count: lim + 1
				det_conf:  0.9
			}
			mut az := perception.new_analyzer(make_drift_policy(0.5, lim), perception.PerceptionProviderRef{
				self:       &prov
				analyze_fn: drift_perception_analyze
			})!
			defer {
				az.destroy()
			}
			mut b_ctx := bctx.background()
			if mut rep := az.analyze(mut b_ctx, &cf, t0) {
				rep.destroy()
				ok = true
			} else {
				ok = false
				err_code = '${errors.code_of(err)}'
				category = errors.code_name(errors.category_of(err))
				errors.destroy_error(err)
			}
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

fn test_robotics_perception_contract() ! {
	cases := [
		'honest-no-physical-authority-predicates',
		'analyze-valid-frame-produces-digested-report',
		'low-confidence-detection-marked-unknown',
		'reject-stale-input-frame',
		'reject-missing-model-digest',
		'reject-provider-quality-upgrade',
		'segmentation-rejects-decompression-bomb',
		'segmentation-rejects-dimension-overflow',
		'reject-excess-detections-limit',
	]
	outcome := drift_v.run_drift_case(drift_v.RunOptions{
		contract: 'robotics-perception'
		test:     'tools.drift.tests.robotics_perception_drift_test#test_robotics_perception_contract'
		cases:    cases
	}, fn (mut ctx drift_v.DriftContext) ! {
		for cid in ctx.cases {
			run_robotics_perception_case(mut ctx, cid)!
		}
	})!
	assert outcome == 'passed'
}
