module sensors

import base.clock
import base.context as bctx
import base.errors
import geometry
import geometry.spatial
import kernels.units
import observations.provenance
import observations.quality
import observe
import robotics
import robotics.frames
import security.capabilities
import time

struct MockSensorDriver {
mut:
	calls       int
	payload     string
	seq         u64
	observed_at provenance.SampleTime
	report_len  int
	fail        bool
}

fn mock_sensor_read(self voidptr, mut _ctx bctx.Context, mut dst []u8) !RawReadingMeta {
	mut d := unsafe { &MockSensorDriver(self) }
	d.calls++
	if d.fail {
		return errors.new_literal(err_driver_failed, .unavailable, 'mock driver failure')
	}
	n := if d.report_len >= 0 { d.report_len } else { d.payload.len }
	copy_n := if d.payload.len < dst.len { d.payload.len } else { dst.len }
	for i := 0; i < copy_n; i++ {
		dst[i] = d.payload[i]
	}
	return RawReadingMeta{
		bytes_written: n
		observed_at:   d.observed_at
		sequence:      d.seq
		quality:       quality.valid()
	}
}

fn make_test_cal(ver u64, t0 provenance.SampleTime, valid_for time.Duration) !Calibration {
	mount_f := robotics.new_frame_id('base_link')!
	sens_f := robotics.new_frame_id('lidar_front')!
	ext := spatial.new_transform(mount_f, sens_f, geometry.new_point3(0.2, 0.0, 0.5,
		units.unit_meter())!, spatial.quaternion_identity())!
	mut intr := [1.0, 2.0, 3.0]
	defer {
		unsafe { intr.free() }
	}
	return new_calibration(CalibrationSpec{
		calibration_id: 'cal-lidar-01'
		version:        ver
		sensor_frame:   sens_f
		mount_frame:    mount_f
		extrinsic:      ext
		intrinsics:     intr
		calibrated_at:  t0
		valid_for:      valid_for
	})
}

fn test_honest_predicates_and_scope_validation() ! {
	assert !accesses_hardware_directly()
	assert !trusts_uncalibrated_frames_silently()

	sc := scope_for_sensor('tenant1', 'lidar1')!
	defer {
		unsafe { sc.free() }
	}
	assert sc == '/robotics/sensors/tenant1/lidar1'

	if bad := scope_for_sensor('..', 'lidar1') {
		unsafe { bad.free() }
		assert false, 'expected invalid segment rejection'
	} else {
		assert errors.code_of(err) == err_invalid_input
		errors.destroy_error(err)
	}

	zero_cfg := SensorConfig{}
	if _ := zero_cfg.validate() {
		assert false, 'expected zero SensorConfig rejection'
	} else {
		assert errors.code_of(err) == err_invalid_config
		errors.destroy_error(err)
	}
}

fn assert_cal_valid_at(cal &Calibration, t provenance.SampleTime, expected bool) ! {
	ok := cal.is_valid_at(t)!
	assert ok == expected
}

fn test_calibration_lifecycle_and_expiry() ! {
	mut mc := clock.new_manual_clock(clock.from_v_time(time.unix(1700000000), .manual)!,
		1_000_000)!
	defer {
		mc.destroy()
	}
	t0 := provenance.from_instant(mc.monotonic_now()!)!
	mut cal := make_test_cal(1, t0, 5 * time.second)!
	defer {
		cal.destroy()
	}
	assert cal.is_valid()
	assert cal.version() == 1
	assert cal.intrinsic_count() == 3

	mut dst := []f64{len: 3, cap: 3}
	defer {
		unsafe { dst.free() }
	}
	written := cal.copy_intrinsics_into(mut dst)!
	assert written == 3
	assert dst[0] == 1.0 && dst[1] == 2.0 && dst[2] == 3.0

	mut small := []f64{len: 2, cap: 2}
	defer {
		unsafe { small.free() }
	}
	if _ := cal.copy_intrinsics_into(mut small) {
		assert false, 'expected undersized dst error'
	} else {
		assert errors.code_of(err) == err_invalid_input
		errors.destroy_error(err)
	}

	assert_cal_valid_at(&cal, t0, true)!
	mc.advance(6 * time.second)!
	t_exp := provenance.from_instant(mc.monotonic_now()!)!
	assert_cal_valid_at(&cal, t_exp, false)!

	cal.destroy()
	cal.destroy()
	assert !cal.is_valid()
}

fn test_sensor_read_capabilities_policies_and_updates() ! {
	mut mc := clock.new_manual_clock(clock.from_v_time(time.unix(1700000000), .manual)!,
		1_000_000)!
	defer {
		mc.destroy()
	}
	clk := observe.manual_clock_ref(mc)!
	mut reg := capabilities.new_registry(capabilities.RegistryConfig{
		max_capabilities:     16
		max_delegation_depth: 4
		clock:                clk
	})!
	defer {
		reg.destroy()
	}
	scope := scope_for_sensor('acme', 'lidar0')!
	defer {
		unsafe { scope.free() }
	}
	tok_read := reg.issue_root(capabilities.CapabilitySpec{
		scope:           scope
		tenant_id:       'acme'
		rights:          right_read
		expires_at_unix: 1800000000
	})!
	tok_write := reg.issue_root(capabilities.CapabilitySpec{
		scope:           scope
		tenant_id:       'acme'
		rights:          right_write
		expires_at_unix: 1800000000
	})!

	t0 := provenance.from_instant(mc.monotonic_now()!)!
	mut cal1 := make_test_cal(1, t0, 10 * time.second)!
	defer {
		cal1.destroy()
	}
	sens_f := robotics.new_frame_id('lidar_front')!
	mut drv_state := MockSensorDriver{
		payload:     'lidar-ok'
		seq:         1
		observed_at: t0
		report_len:  -1
	}
	drv := SensorDriverRef{
		self:         &drv_state
		read_into_fn: mock_sensor_read
	}
	cfg := SensorConfig{
		sensor_id:           'lidar0'
		tenant_id:           'acme'
		modality:            .lidar_3d
		frame:               sens_f
		unit:                units.unit_byte()
		max_payload_bytes:   64
		max_frame_age:       5 * time.second
		calibration_policy:  .require_valid_calibration
		capability_registry: &reg
		scope:               scope
	}
	mut sensor := new_sensor(cfg, drv, &cal1)!
	defer {
		sensor.destroy()
	}

	mut ctx := bctx.background()
	// Unauthorized read fails without invoking driver.
	if mut cf := sensor.read(mut ctx, tok_write, t0) {
		cf.destroy()
		assert false, 'expected unauthorized read failure'
	} else {
		assert errors.code_of(err) == err_unauthorized
		errors.destroy_error(err)
	}
	assert drv_state.calls == 0

	// Authorized read succeeds.
	mut cf1 := sensor.read(mut ctx, tok_read, t0)!
	defer {
		cf1.destroy()
	}
	assert cf1.calibration_version() == 1
	assert !cf1.is_calibration_degraded()
	mut pbuf := []u8{len: 8, cap: 8}
	defer {
		unsafe { pbuf.free() }
	}
	n := cf1.sensor_frame_ref().copy_payload_into(mut pbuf)!
	assert n == 8
	pstr := pbuf.bytestr()
	assert pstr == 'lidar-ok'
	unsafe { pstr.free() }

	// Non-monotonic sequence rejected.
	if mut cf_bad := sensor.read(mut ctx, tok_read, t0) {
		cf_bad.destroy()
		assert false, 'expected non-monotonic sequence error'
	} else {
		assert errors.code_of(err) == err_non_monotonic_sequence
		errors.destroy_error(err)
	}

	// Oversized payload rejected.
	drv_state.seq = 2
	drv_state.report_len = 128
	if mut cf_big := sensor.read(mut ctx, tok_read, t0) {
		cf_big.destroy()
		assert false, 'expected payload limit exceeded'
	} else {
		assert errors.code_of(err) == err_limit_exceeded
		errors.destroy_error(err)
	}
	drv_state.report_len = -1

	// Calibration update & regression check.
	mut cal2 := make_test_cal(2, t0, 10 * time.second)!
	defer {
		cal2.destroy()
	}
	sensor.update_calibration(tok_write, &cal2, t0)!
	assert sensor.calibration_version() == 2

	if _ := sensor.update_calibration(tok_write, &cal1, t0) {
		assert false, 'expected calibration regression error'
	} else {
		assert errors.code_of(err) == err_calibration_regression
		errors.destroy_error(err)
	}

	// Extrinsic registration into TransformTree.
	mut tree := frames.new_transform_tree(frames.TreeConfig{
		max_frames:           8
		max_history_per_edge: 4
		max_chain_depth:      4
		unit:                 units.unit_meter()
		lookup_policy:        .exact_only
		max_time_tolerance:   0
		max_age:              10 * time.second
	})!
	defer {
		tree.destroy()
	}
	sensor.register_extrinsic(mut tree, t0)!
	res := tree.lookup(robotics.new_frame_id('base_link')!, sens_f, t0)!
	assert res.transform.translation().x() == 0.2

	sensor.destroy()
	sensor.destroy()
	assert !sensor.is_valid()
}

struct ReentrantDriver {
mut:
	sensor      &Sensor = unsafe { nil }
	observed_at provenance.SampleTime
	seen_ver    u64
}

fn reentrant_sensor_read(self voidptr, mut _ctx bctx.Context, mut dst []u8) !RawReadingMeta {
	mut d := unsafe { &ReentrantDriver(self) }
	if d.sensor != unsafe { nil } {
		d.seen_ver = d.sensor.calibration_version()
	}
	if dst.len >= 2 {
		dst[0] = 0xaa
		dst[1] = 0xbb
	}
	return RawReadingMeta{
		bytes_written: 2
		observed_at:   d.observed_at
		sequence:      1
		quality:       quality.valid()
	}
}

fn test_sensor_read_reentrant_callback_and_calibrated_frame_consistency() ! {
	mut mc := &clock.ManualClock{}
	unsafe {
		*mc = clock.new_manual_clock(clock.from_v_time(time.unix(1700000000), .manual)!,
			1_000_000)!
	}
	defer {
		mc.destroy()
		unsafe { free(mc) }
	}
	t0 := provenance.from_instant(mc.monotonic_now()!)!

	mut reg := &capabilities.CapabilityRegistry{}
	unsafe {
		*reg = capabilities.new_registry(capabilities.RegistryConfig{
			max_capabilities:     16
			max_delegation_depth: 4
			clock:                observe.manual_clock_ref(mc)!
		})!
	}
	defer {
		reg.destroy()
		unsafe { free(reg) }
	}
	scope := '/robotics/sensors/t1/reent'
	tok := reg.issue_root(capabilities.CapabilitySpec{
		scope:           scope
		tenant_id:       't1'
		rights:          right_read | right_write
		expires_at_unix: 1800000000
	})!

	mut cal := make_test_cal(7, t0, 500 * time.millisecond)!
	defer {
		cal.destroy()
	}
	sens_f := robotics.new_frame_id('lidar_front')!
	mut drv := &ReentrantDriver{
		observed_at: t0
	}
	defer {
		unsafe { free(drv) }
	}
	mut sensor := &Sensor{}
	unsafe {
		*sensor = new_sensor(SensorConfig{
			sensor_id:           'reent'
			tenant_id:           't1'
			modality:            .lidar_2d
			frame:               sens_f
			unit:                units.unit_meter()
			max_payload_bytes:   16
			max_frame_age:       500 * time.millisecond
			calibration_policy:  .require_valid_calibration
			capability_registry: reg
			scope:               scope
		}, SensorDriverRef{
			self:         drv
			read_into_fn: reentrant_sensor_read
		}, &cal)!
	}
	defer {
		sensor.destroy()
		unsafe { free(sensor) }
	}
	drv.sensor = sensor

	mut ctx := bctx.background()
	defer {
		ctx.destroy()
	}
	mut cf := sensor.read(mut ctx, tok, t0)!
	assert cf.is_valid()
	assert drv.seen_ver == 7
	cf.destroy()

	// new_calibrated_frame: reject expired calibration with cal_degraded == false.
	mc.advance(1000 * time.millisecond)!
	t_exp := provenance.from_instant(mc.monotonic_now()!)!
	payload := [u8(1), 2]
	defer {
		unsafe { payload.free() }
	}
	mut sf_exp_valid := robotics.new_sensor_frame(robotics.SensorFrameSpec{
		sensor_id:         'reent'
		frame:             sens_f
		source_id:         scope
		observed_at:       t_exp
		received_at:       t_exp
		sequence:          1
		quality:           quality.valid()
		unit:              units.unit_meter()
		max_payload_bytes: 16
	}, payload)!
	defer {
		sf_exp_valid.destroy()
	}
	if mut bad := new_calibrated_frame(&sf_exp_valid, &cal, false) {
		bad.destroy()
		assert false, 'expired calibration with cal_degraded == false must fail'
	} else {
		assert errors.code_of(err) == err_calibration_expired
		errors.destroy_error(err)
	}

	// new_calibrated_frame: reject cal_degraded == true with nominal quality.valid().
	if mut bad := new_calibrated_frame(&sf_exp_valid, &cal, true) {
		bad.destroy()
		assert false, 'cal_degraded == true with nominal quality must fail'
	} else {
		assert errors.code_of(err) == err_invalid_input
		errors.destroy_error(err)
	}
}

fn assert_cal_expired(cal &Calibration, now provenance.SampleTime) ! {
	ok := cal.is_valid_at(now)!
	assert !ok
}

fn test_hardening_sensors_overflow_expiry_and_stale_frame() ! {
	t0 := provenance.from_device_clock(7, u64(100))!
	t_far := provenance.from_device_clock(7, u64(max_i64) + u64(1000))!

	// 1. Calibration.is_valid_at with age > max_i64 ns must return false (not err_clock_domain_mismatch).
	mut cal := make_test_cal(1, t0, 500 * time.millisecond)!
	defer {
		cal.destroy()
	}
	assert_cal_expired(&cal, t_far)!

	// 2. Sensor.read with reading observed_at > max_i64 ns before now must return err_stale_frame.
	mut mc := &clock.ManualClock{}
	defer {
		mc.destroy()
		unsafe { free(mc) }
	}
	unsafe {
		*mc = clock.new_manual_clock(clock.from_v_time(time.unix(1700000000), .manual)!,
			1_000_000)!
	}
	mut reg := &capabilities.CapabilityRegistry{}
	defer {
		reg.destroy()
		unsafe { free(reg) }
	}
	unsafe {
		*reg = capabilities.new_registry(capabilities.RegistryConfig{
			max_capabilities:     8
			max_delegation_depth: 4
			clock:                observe.manual_clock_ref(mc)!
		})!
	}
	scope := '/robotics/sensors/t1/ovf'
	tok := reg.issue_root(capabilities.CapabilitySpec{
		scope:           scope
		tenant_id:       't1'
		rights:          right_read | right_write
		expires_at_unix: 1800000000
	})!
	mut cal_far := make_test_cal(2, t_far, 500 * time.millisecond)!
	defer {
		cal_far.destroy()
	}
	sens_f := robotics.new_frame_id('lidar_front')!
	mut drv := &ReentrantDriver{
		observed_at: t0
	}
	defer {
		unsafe { free(drv) }
	}
	mut sensor := &Sensor{}
	defer {
		sensor.destroy()
		unsafe { free(sensor) }
	}
	unsafe {
		*sensor = new_sensor(SensorConfig{
			sensor_id:           'ovf'
			tenant_id:           't1'
			modality:            .lidar_2d
			frame:               sens_f
			unit:                units.unit_meter()
			max_payload_bytes:   16
			max_frame_age:       500 * time.millisecond
			calibration_policy:  .require_valid_calibration
			capability_registry: reg
			scope:               scope
		}, SensorDriverRef{
			self:         drv
			read_into_fn: reentrant_sensor_read
		}, &cal_far)!
	}
	mut ctx := bctx.background()
	defer {
		ctx.destroy()
	}
	if mut cf := sensor.read(mut ctx, tok, t_far) {
		cf.destroy()
		assert false, 'overflow-stale reading must fail with err_stale_frame'
	} else {
		assert errors.code_of(err) == err_stale_frame
		errors.destroy_error(err)
	}
}
