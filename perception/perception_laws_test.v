module perception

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
import robotics.sensors
import time

struct LawRng {
mut:
	state u64
}

fn (mut r LawRng) next_u64() u64 {
	r.state = r.state * u64(6364136223846793005) + u64(1442695040888963407)
	return r.state
}

fn (mut r LawRng) next_f64_unit() f64 {
	return f64(r.next_u64() & u64(0xffff)) / f64(0xffff)
}

struct LawProviderState {
mut:
	out_quality quality.Quality
	confs       []f64
}

fn law_provider_analyze(self voidptr, mut _ctx bctx.Context, frame &sensors.CalibratedFrame, policy PerceptionPolicy) !PerceptionOutput {
	st := unsafe { &LawProviderState(self) }
	sf := frame.sensor_frame_ref()
	mut dig_bytes := [u8(0x11), 0x22, 0x33, 0x44]
	defer {
		unsafe { dig_bytes.free() }
	}
	dig := inspect.sha256_bytes(dig_bytes)
	b := geometry.new_bounds3(0.0, 0.0, 0.0, 1.0, 1.0, 1.0, units.unit_meter())!
	mut dets := []DetectionSpec{cap: st.confs.len}
	unsafe { dets.flags.set(.noslices) }
	defer {
		unsafe { dets.free() }
	}
	for i := 0; i < st.confs.len; i++ {
		dets << DetectionSpec{
			detection_id:     'law-det-item'
			label:            'obstacle'
			confidence:       st.confs[i]
			bounds:           b
			frame:            sf.frame()
			source_sensor_id: 'cam-law'
			is_unknown:       false
			quality:          st.out_quality
		}
	}
	return new_perception_output(PerceptionOutputSpec{
		model_name:        'law-net'
		model_version:     '0.1.0'
		model_digest:      dig
		modality:          .image
		quality:           st.out_quality
		drift:             .nominal
		uncertainty_score: 0.2
		detections:        dets
		has_segmentation:  false
	}, policy)
}

fn make_law_frame(t_obs provenance.SampleTime, q quality.Quality) !sensors.CalibratedFrame {
	mount_f := robotics.new_frame_id('base_link')!
	cam_f := robotics.new_frame_id('cam_law')!
	ext := spatial.new_transform(mount_f, cam_f, geometry.new_point3(0.0, 0.0, 0.2,
		units.unit_meter())!, spatial.quaternion_identity())!
	mut intr := [100.0]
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
	mut payload := [u8(0xaa), 0xbb]
	mut sf := robotics.new_sensor_frame(robotics.SensorFrameSpec{
		sensor_id:         'cam-law'
		frame:             cam_f
		source_id:         'dev.cam.law'
		observed_at:       t_obs
		received_at:       t_obs
		sequence:          1
		quality:           q
		unit:              units.unit_byte()
		max_payload_bytes: 16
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

// Independent severity oracle matching observations.quality ordering.
fn oracle_severity(s quality.Status) int {
	return match s {
		.valid { 0 }
		.uncertain { 1 }
		.stale { 2 }
		.unknown { 3 }
		.bad { 4 }
		.unset { 5 }
	}
}

fn test_law_non_authority_and_quality_non_upgrade() ! {
	assert !grants_physical_authority()
	assert !produces_deterministic_ground_truth()

	mut mc := clock.new_manual_clock(clock.from_v_time(time.unix(1700000000), .manual)!,
		1_000_000)!
	defer {
		mc.destroy()
	}
	t0 := provenance.from_instant(mc.monotonic_now()!)!

	pol := PerceptionPolicy{
		min_confidence:       0.55
		max_detections:       16
		max_mask_bytes:       1024
		max_frame_age:        500 * time.millisecond
		media_limits:         multimodal.MediaLimits{
			max_compressed_bytes:  1024
			max_decoded_bytes:     1024
			max_expansion_ratio:   4
			max_width:             64
			max_height:            64
			max_batch_items:       1
			max_audio_duration_ms: 100
		}
		require_model_digest: true
	}

	qualities := [
		quality.valid(),
		quality.valid_with_flags(quality.flag_synthetic)!,
		quality.new_quality(.uncertain, .uncalibrated, quality.flag_synthetic)!,
		quality.new_quality(.stale, .expired, quality.flag_synthetic | quality.flag_filtered)!,
		quality.bad(.sensor_fault)!,
	]
	defer {
		unsafe { qualities.free() }
	}

	mut rng := LawRng{
		state: u64(0x9e3779b97f4a7c15)
	}
	mut b_ctx := bctx.background()
	mut confs := []f64{len: 4, cap: 4}
	defer {
		unsafe { confs.free() }
	}

	for in_q in qualities {
		mut cf := make_law_frame(t0, in_q)!
		for out_q in qualities {
			for i := 0; i < 4; i++ {
				confs[i] = rng.next_f64_unit()
			}
			mut prov_st := LawProviderState{
				out_quality: out_q
				confs:       confs
			}
			mut az := new_analyzer(pol, PerceptionProviderRef{
				self:       &prov_st
				analyze_fn: law_provider_analyze
			})!
			oracle_allows := oracle_severity(out_q.status()) >= oracle_severity(in_q.status())
				&& (out_q.flags() & in_q.flags()) == in_q.flags()
			if mut rep := az.analyze(mut b_ctx, &cf, t0) {
				assert oracle_allows
				assert rep.quality().severity() >= in_q.severity()
				assert (rep.quality().flags() & in_q.flags()) == in_q.flags()
				for i := 0; i < rep.detection_count(); i++ {
					mut d := rep.detection_at(i)!
					if d.confidence() < pol.min_confidence {
						assert d.is_unknown()
					} else {
						assert !d.is_unknown()
					}
					d.destroy()
				}
				rep.destroy()
			} else {
				assert !oracle_allows
				assert errors.code_of(err) == err_quality_upgrade_forbidden
				errors.destroy_error(err)
			}
			az.destroy()
		}
		cf.destroy()
	}
}

fn test_law_decompression_bomb_and_atomic_copy() ! {
	cam_f := robotics.new_frame_id('cam_law')!
	pol := PerceptionPolicy{
		min_confidence:       0.5
		max_detections:       8
		max_mask_bytes:       256
		max_frame_age:        500 * time.millisecond
		media_limits:         multimodal.MediaLimits{
			max_compressed_bytes:  256
			max_decoded_bytes:     256
			max_expansion_ratio:   4
			max_width:             64
			max_height:            64
			max_batch_items:       1
			max_audio_duration_ms: 100
		}
		require_model_digest: true
	}

	mut rng := LawRng{
		state: u64(0x123456789abcdef0)
	}
	for trial := 0; trial < 25; trial++ {
		w := u32(2 + (rng.next_u64() % 8))
		h := u32(2 + (rng.next_u64() % 8))
		total := int(w * h)
		comp := u64(1 + (rng.next_u64() % u64(total)))
		mut data := []u8{len: total, cap: total}
		for i := 0; i < total; i++ {
			data[i] = u8(i & 0xff)
		}
		oracle_bomb := u64(total) > comp * u64(pol.media_limits.max_expansion_ratio)
		if mut seg := new_segmentation(SegmentationSpec{
			frame:            cam_f
			width:            w
			height:           h
			channels:         1
			class_count:      4
			unknown_class_id: 0
			compressed_bytes: comp
			data:             data
		}, pol) {
			assert !oracle_bomb
			mut small := []u8{len: total - 1, cap: total - 1, init: u8(0x7f)}
			if _ := seg.copy_data_into(mut small) {
				assert false
			} else {
				assert errors.code_of(err) == err_buffer_too_small
				errors.destroy_error(err)
			}
			for b in small {
				assert b == u8(0x7f)
			}
			unsafe { small.free() }
			seg.destroy()
		} else {
			assert oracle_bomb
			assert errors.code_of(err) == err_decompression_bomb
			errors.destroy_error(err)
		}
		unsafe { data.free() }
	}
}
