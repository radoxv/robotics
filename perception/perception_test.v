module perception

import ai.multimodal
import base.clock
import base.context as bctx
import base.errors
import geometry
import geometry.spatial
import inspect
import kernels.units
import math
import observations.provenance
import observations.quality
import robotics
import robotics.sensors
import time

struct MockPerceptionProvider {
mut:
	calls            int
	fail             bool
	omit_digest      bool
	upgrade_qual     bool
	upgrade_det_qual bool
	strip_flag       bool
	det_count        int
	det_conf         f64
	det_label        string
	with_seg         bool
	seg_width        u32
	seg_height       u32
	seg_comp_b       u64
	drift_status     DriftStatus
}

fn mock_perception_analyze(self voidptr, mut _ctx bctx.Context, frame &sensors.CalibratedFrame, policy PerceptionPolicy) !PerceptionOutput {
	mut p := unsafe { &MockPerceptionProvider(self) }
	p.calls++
	if p.fail {
		return errors.new_literal(err_provider_failed, .unavailable, 'mock provider failed')
	}
	sf := frame.sensor_frame_ref()
	mut dig_bytes := [u8(0x42), 0x43, 0x44, 0x45]
	defer {
		unsafe { dig_bytes.free() }
	}
	dig := if p.omit_digest { inspect.Digest{} } else { inspect.sha256_bytes(dig_bytes) }

	mut out_qual := sf.quality()
	if p.upgrade_qual {
		out_qual = quality.valid()
	} else if p.strip_flag {
		out_qual = quality.valid()
	}

	b := geometry.new_bounds3(0.0, 0.0, 0.0, 1.0, 1.0, 1.0, units.unit_meter())!
	mut dets := []DetectionSpec{cap: p.det_count}
	unsafe { dets.flags.set(.noslices) }
	defer {
		unsafe { dets.free() }
	}
	lbl := if p.det_label != '' { p.det_label } else { 'object' }
	det_q := if p.upgrade_det_qual { quality.valid() } else { out_qual }
	for i := 0; i < p.det_count; i++ {
		dets << DetectionSpec{
			detection_id:     'det-item'
			label:            lbl
			confidence:       p.det_conf
			bounds:           b
			frame:            sf.frame()
			source_sensor_id: 'cam-01'
			is_unknown:       false
			quality:          det_q
		}
	}

	mut seg_data := []u8{}
	defer {
		unsafe { seg_data.free() }
	}
	mut seg_spec := SegmentationSpec{}
	if p.with_seg {
		total := int(p.seg_width * p.seg_height)
		seg_data = []u8{len: total, cap: total, init: u8(1)}
		seg_spec = SegmentationSpec{
			frame:            sf.frame()
			width:            p.seg_width
			height:           p.seg_height
			channels:         1
			class_count:      4
			unknown_class_id: 0
			compressed_bytes: p.seg_comp_b
			data:             seg_data
		}
	}

	drift_st := if p.drift_status == .unset { DriftStatus.nominal } else { p.drift_status }
	return new_perception_output(PerceptionOutputSpec{
		model_name:        'yolov8-mock'
		model_version:     '1.0.0'
		model_digest:      dig
		modality:          .image
		quality:           out_qual
		drift:             drift_st
		uncertainty_score: 0.15
		detections:        dets
		has_segmentation:  p.with_seg
		segmentation:      seg_spec
	}, policy)
}

fn default_test_policy() PerceptionPolicy {
	return PerceptionPolicy{
		min_confidence:       0.5
		max_detections:       16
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

fn make_calibrated_test_frame(t_obs provenance.SampleTime, q quality.Quality) !sensors.CalibratedFrame {
	mount_f := robotics.new_frame_id('base_link')!
	cam_f := robotics.new_frame_id('cam_front')!
	ext := spatial.new_transform(mount_f, cam_f, geometry.new_point3(0.1, 0.0, 0.4,
		units.unit_meter())!, spatial.quaternion_identity())!
	mut intr := [500.0, 500.0]
	mut cal := sensors.new_calibration(sensors.CalibrationSpec{
		calibration_id: 'cal-cam-01'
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

fn test_honest_predicates_and_zero_values() ! {
	assert !grants_physical_authority()
	assert !produces_deterministic_ground_truth()

	zero_pol := PerceptionPolicy{}
	if _ := zero_pol.validate() {
		assert false, 'expected zero PerceptionPolicy rejection'
	} else {
		assert errors.code_of(err) == err_invalid_config
		errors.destroy_error(err)
	}

	zero_prov := PerceptionProviderRef{}
	if _ := zero_prov.validate() {
		assert false, 'expected zero PerceptionProviderRef rejection'
	} else {
		assert errors.code_of(err) == err_invalid_config
		errors.destroy_error(err)
	}

	mut zero_det := Detection{}
	assert !zero_det.is_valid()
	zero_det.destroy()

	mut zero_seg := Segmentation{}
	assert !zero_seg.is_valid()
	mut dst := [u8(0)]
	defer {
		unsafe { dst.free() }
	}
	if _ := zero_seg.copy_data_into(mut dst) {
		assert false
	} else {
		assert errors.code_of(err) == err_uninitialized
		errors.destroy_error(err)
	}
	zero_seg.destroy()

	mut zero_rep := PerceptionReport{}
	assert !zero_rep.is_valid()
	if _ := zero_rep.detection_at(0) {
		assert false
	} else {
		assert errors.code_of(err) == err_uninitialized
		errors.destroy_error(err)
	}
	zero_rep.destroy()
}

fn test_detection_and_segmentation_lifecycle_and_atomic_copy() ! {
	cam_f := robotics.new_frame_id('cam_front')!
	b := geometry.new_bounds3(-1.0, -1.0, 0.0, 1.0, 1.0, 2.0, units.unit_meter())!
	mut det := new_detection(DetectionSpec{
		detection_id:     'det-1'
		label:            'pallet'
		confidence:       0.92
		bounds:           b
		frame:            cam_f
		source_sensor_id: 'cam-01'
		is_unknown:       false
		quality:          quality.valid()
	})!
	assert det.is_valid()
	assert det.detection_id() == 'det-1'
	assert det.label() == 'pallet'
	assert det.confidence() == 0.92
	assert det.source_sensor_id() == 'cam-01'
	assert !det.is_unknown()

	mut det_c := det.clone()
	det.destroy()
	det.destroy()
	assert !det.is_valid()
	assert det_c.is_valid()
	assert det_c.label() == 'pallet'
	det_c.destroy()

	pol := default_test_policy()
	mut raw := [u8(1), 2, 3, 4, 5, 6]
	defer {
		unsafe { raw.free() }
	}
	mut seg := new_segmentation(SegmentationSpec{
		frame:            cam_f
		width:            3
		height:           2
		channels:         1
		class_count:      4
		unknown_class_id: 0
		compressed_bytes: 2
		data:             raw
	}, pol)!
	assert seg.is_valid()
	assert seg.width() == 3
	assert seg.height() == 2
	assert seg.data_len() == 6
	assert seg.digest().is_valid()

	mut small_dst := [u8(0xaa), 0xbb, 0xcc]
	defer {
		unsafe { small_dst.free() }
	}
	if _ := seg.copy_data_into(mut small_dst) {
		assert false, 'expected err_buffer_too_small'
	} else {
		assert errors.code_of(err) == err_buffer_too_small
		errors.destroy_error(err)
	}
	assert small_dst[0] == u8(0xaa) && small_dst[1] == u8(0xbb) && small_dst[2] == u8(0xcc)

	mut ok_dst := []u8{len: 6, cap: 6}
	defer {
		unsafe { ok_dst.free() }
	}
	written := seg.copy_data_into(mut ok_dst)!
	assert written == 6
	assert ok_dst[0] == 1 && ok_dst[5] == 6

	mut seg_c := seg.clone()
	seg.destroy()
	seg.destroy()
	assert !seg.is_valid()
	assert seg_c.is_valid()
	assert seg_c.digest().equal(inspect.sha256_bytes(raw))
	seg_c.destroy()
}

fn test_segmentation_rejects_bomb_overflow_and_max_mask_bytes() ! {
	cam_f := robotics.new_frame_id('cam_front')!
	pol := default_test_policy()

	// Overflow: u32 max * u32 max
	if mut s := new_segmentation(SegmentationSpec{
		frame:            cam_f
		width:            u32(0xffffffff)
		height:           u32(0xffffffff)
		channels:         2
		class_count:      2
		unknown_class_id: 0
		compressed_bytes: 10
		data:             []u8{}
	}, pol) {
		s.destroy()
		assert false, 'expected overflow rejection'
	} else {
		assert errors.code_of(err) == err_limit_exceeded
		errors.destroy_error(err)
	}

	// Decompression bomb: 100 bytes from 1 compressed byte (ratio 100 > 8)
	mut bomb_data := []u8{len: 100, cap: 100, init: u8(1)}
	defer {
		unsafe { bomb_data.free() }
	}
	if mut s := new_segmentation(SegmentationSpec{
		frame:            cam_f
		width:            10
		height:           10
		channels:         1
		class_count:      2
		unknown_class_id: 0
		compressed_bytes: 1
		data:             bomb_data
	}, pol) {
		s.destroy()
		assert false, 'expected decompression bomb rejection'
	} else {
		assert errors.code_of(err) == err_decompression_bomb
		errors.destroy_error(err)
	}

	// Exceeds policy.max_mask_bytes (4096)
	mut pol_small := PerceptionPolicy{
		...pol
		max_mask_bytes: 8
	}
	if mut s := new_segmentation(SegmentationSpec{
		frame:            cam_f
		width:            10
		height:           10
		channels:         1
		class_count:      2
		unknown_class_id: 0
		compressed_bytes: 50
		data:             bomb_data
	}, pol_small) {
		s.destroy()
		assert false, 'expected max_mask_bytes rejection'
	} else {
		assert errors.code_of(err) == err_limit_exceeded
		errors.destroy_error(err)
	}
}

fn test_analyzer_success_and_low_confidence_unknown() ! {
	mut mc := clock.new_manual_clock(clock.from_v_time(time.unix(1700000000), .manual)!,
		1_000_000)!
	defer {
		mc.destroy()
	}
	t0 := provenance.from_instant(mc.monotonic_now()!)!
	mut cf := make_calibrated_test_frame(t0, quality.valid())!
	defer {
		cf.destroy()
	}

	mut prov_st := MockPerceptionProvider{
		det_count:  1
		det_conf:   0.35
		det_label:  'pallet'
		with_seg:   true
		seg_width:  4
		seg_height: 4
		seg_comp_b: 8
	}
	pol := default_test_policy()
	mut az := new_analyzer(pol, PerceptionProviderRef{
		self:       &prov_st
		analyze_fn: mock_perception_analyze
	})!
	defer {
		az.destroy()
	}
	mut b_ctx := bctx.background()
	mut rep := az.analyze(mut b_ctx, &cf, t0)!
	defer {
		rep.destroy()
	}
	assert rep.is_valid()
	assert rep.model_name() == 'yolov8-mock'
	assert rep.model_digest().is_valid()
	assert rep.drift() == .nominal
	assert rep.detection_count() == 1
	assert rep.has_segmentation()

	mut d0 := rep.detection_at(0)!
	defer {
		d0.destroy()
	}
	assert d0.is_unknown()
	assert d0.label() == 'pallet'

	mut seg := rep.segmentation_clone()!
	defer {
		seg.destroy()
	}
	assert seg.data_len() == 16
}

fn test_analyzer_rejects_stale_clock_digest_quality_and_cancel() ! {
	mut mc := clock.new_manual_clock(clock.from_v_time(time.unix(1700000000), .manual)!,
		1_000_000)!
	defer {
		mc.destroy()
	}
	t0 := provenance.from_instant(mc.monotonic_now()!)!
	unc_q := quality.new_quality(.uncertain, .uncalibrated, quality.flag_synthetic)!
	mut cf := make_calibrated_test_frame(t0, unc_q)!
	defer {
		cf.destroy()
	}

	mut prov_st := MockPerceptionProvider{
		det_count: 1
		det_conf:  0.9
	}
	pol := default_test_policy()
	mut az := new_analyzer(pol, PerceptionProviderRef{
		self:       &prov_st
		analyze_fn: mock_perception_analyze
	})!
	defer {
		az.destroy()
	}
	mut b_ctx := bctx.background()

	// 1. Quality upgrade forbidden
	prov_st.upgrade_qual = true
	if mut rep := az.analyze(mut b_ctx, &cf, t0) {
		rep.destroy()
		assert false, 'expected quality upgrade rejection'
	} else {
		assert errors.code_of(err) == err_quality_upgrade_forbidden
		errors.destroy_error(err)
	}
	prov_st.upgrade_qual = false

	// 1b. Per-detection quality upgrade forbidden (report quality is .uncertain, detection is .valid)
	prov_st.upgrade_det_qual = true
	if mut rep := az.analyze(mut b_ctx, &cf, t0) {
		rep.destroy()
		assert false, 'expected per-detection quality upgrade rejection'
	} else {
		assert errors.code_of(err) == err_quality_upgrade_forbidden
		errors.destroy_error(err)
	}
	prov_st.upgrade_det_qual = false

	// 2. Missing model digest
	prov_st.omit_digest = true
	if mut rep := az.analyze(mut b_ctx, &cf, t0) {
		rep.destroy()
		assert false, 'expected missing model digest rejection'
	} else {
		assert errors.code_of(err) == err_missing_model_digest
		errors.destroy_error(err)
	}
	prov_st.omit_digest = false

	// 3. Stale frame
	mc.advance(600 * time.millisecond)!
	t_stale := provenance.from_instant(mc.monotonic_now()!)!
	if mut rep := az.analyze(mut b_ctx, &cf, t_stale) {
		rep.destroy()
		assert false, 'expected stale frame rejection'
	} else {
		assert errors.code_of(err) == err_stale_frame
		errors.destroy_error(err)
	}

	// 4. Clock domain mismatch
	t_dev := provenance.from_device_clock(99, 1_000_000)!
	if mut rep := az.analyze(mut b_ctx, &cf, t_dev) {
		rep.destroy()
		assert false, 'expected clock domain mismatch'
	} else {
		assert errors.code_of(err) == err_clock_domain_mismatch
		errors.destroy_error(err)
	}

	// 5. Context canceled
	mut c_ctx, mut cancel := bctx.with_cancel_bounded(mut b_ctx, 2, 2)!
	defer {
		cancel.close()
		c_ctx.destroy()
	}
	cancel.cancel()
	if mut rep := az.analyze(mut c_ctx, &cf, t0) {
		rep.destroy()
		assert false, 'expected err_canceled'
	} else {
		assert errors.code_of(err) == err_canceled
		errors.destroy_error(err)
	}
}

fn test_hardening_overflow_stale_frame_and_nan_bounds() ! {
	// P1: Same-domain frame with age > max_i64 ns (provenance.err_overflow) must fail with
	//     err_stale_frame (220505), NOT err_clock_domain_mismatch (220506).
	t0 := provenance.from_device_clock(7, u64(100))!
	t_far := provenance.from_device_clock(7, u64(max_i64) + u64(1000))!
	mut cf := make_calibrated_test_frame(t0, quality.valid())!
	defer {
		cf.destroy()
	}
	mut prov_st := MockPerceptionProvider{
		det_count: 1
		det_conf:  0.9
	}
	pol := default_test_policy()
	mut az := new_analyzer(pol, PerceptionProviderRef{
		self:       &prov_st
		analyze_fn: mock_perception_analyze
	})!
	defer {
		az.destroy()
	}
	mut b_ctx := bctx.background()
	if mut rep := az.analyze(mut b_ctx, &cf, t_far) {
		rep.destroy()
		assert false, 'overflowing stale frame must fail with err_stale_frame'
	} else {
		assert errors.code_of(err) == err_stale_frame
		errors.destroy_error(err)
	}

	// Non-finite (NaN / +Inf / -Inf) numerical boundaries fail closed.
	nan_v := math.nan()
	inf_v := math.inf(1)
	cam_f := robotics.new_frame_id('cam_front')!
	b3 := geometry.new_bounds3(0.0, 0.0, 0.0, 1.0, 1.0, 1.0, units.unit_meter())!
	if _ := (PerceptionPolicy{
		...pol
		min_confidence: nan_v
	}).validate() {
		assert false, 'NaN min_confidence must fail'
	} else {
		assert errors.code_of(err) == err_invalid_config
		errors.destroy_error(err)
	}
	if mut d := new_detection(DetectionSpec{
		detection_id:     'd-nan'
		label:            'box'
		confidence:       nan_v
		bounds:           b3
		frame:            cam_f
		source_sensor_id: 'cam'
		quality:          quality.valid()
	}) {
		d.destroy()
		assert false, 'NaN confidence must fail'
	} else {
		assert errors.code_of(err) == err_invalid_input
		errors.destroy_error(err)
	}
	if _ := (PerceptionOutputSpec{
		model_name:        'm'
		model_version:     '1.0'
		modality:          .image
		quality:           quality.valid()
		drift:             .nominal
		uncertainty_score: inf_v
	}).validate() {
		assert false, 'Inf uncertainty_score must fail'
	} else {
		assert errors.code_of(err) == err_invalid_input
		errors.destroy_error(err)
	}
}
