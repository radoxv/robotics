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
import security.capabilities
import time

struct LawMockDriver {
mut:
	calls       int
	seq         u64
	observed_at provenance.SampleTime
}

fn law_mock_read(self voidptr, mut _ctx bctx.Context, mut dst []u8) !RawReadingMeta {
	mut d := unsafe { &LawMockDriver(self) }
	d.calls++
	if dst.len >= 4 {
		dst[0] = u8(0x01)
		dst[1] = u8(0x02)
		dst[2] = u8(0x03)
		dst[3] = u8(0x04)
	}
	return RawReadingMeta{
		bytes_written: 4
		observed_at:   d.observed_at
		sequence:      d.seq
		quality:       quality.valid()
	}
}

// Law 5.1: Capability & Calibration Monotonicity Law.
fn test_law_capability_and_calibration_monotonicity() ! {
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
	scope := scope_for_sensor('law', 'imu0')!
	defer {
		unsafe { scope.free() }
	}
	tok_r := reg.issue_root(capabilities.CapabilitySpec{
		scope:           scope
		tenant_id:       'law'
		rights:          right_read
		expires_at_unix: 1800000000
	})!
	tok_w := reg.issue_root(capabilities.CapabilitySpec{
		scope:           scope
		tenant_id:       'law'
		rights:          right_write
		expires_at_unix: 1800000000
	})!

	t0 := provenance.from_instant(mc.monotonic_now()!)!
	mount_f := robotics.new_frame_id('base_link')!
	sens_f := robotics.new_frame_id('imu_link')!
	ext := spatial.new_transform(mount_f, sens_f, geometry.new_point3(0.0, 0.0, 0.1,
		units.unit_meter())!, spatial.quaternion_identity())!

	mut intr1 := [0.01]
	defer {
		unsafe { intr1.free() }
	}
	mut cal_v1 := new_calibration(CalibrationSpec{
		calibration_id: 'cal-imu'
		version:        1
		sensor_frame:   sens_f
		mount_frame:    mount_f
		extrinsic:      ext
		intrinsics:     intr1
		calibrated_at:  t0
		valid_for:      2 * time.second
	})!
	defer {
		cal_v1.destroy()
	}

	mut drv_state := LawMockDriver{
		seq:         1
		observed_at: t0
	}
	drv := SensorDriverRef{
		self:         &drv_state
		read_into_fn: law_mock_read
	}

	// 1. Strict policy: expired calibration fails closed without invoking driver.
	mut s_strict := new_sensor(SensorConfig{
		sensor_id:           'imu0'
		tenant_id:           'law'
		modality:            .imu
		frame:               sens_f
		unit:                units.unit_byte()
		max_payload_bytes:   32
		max_frame_age:       10 * time.second
		calibration_policy:  .require_valid_calibration
		capability_registry: &reg
		scope:               scope
	}, drv, &cal_v1)!
	defer {
		s_strict.destroy()
	}

	// 2. Degraded policy: expired calibration downgrades frame quality to .uncertain.
	mut s_deg := new_sensor(SensorConfig{
		sensor_id:           'imu0'
		tenant_id:           'law'
		modality:            .imu
		frame:               sens_f
		unit:                units.unit_byte()
		max_payload_bytes:   32
		max_frame_age:       10 * time.second
		calibration_policy:  .allow_degraded_uncertain
		capability_registry: &reg
		scope:               scope
	}, drv, &cal_v1)!
	defer {
		s_deg.destroy()
	}

	mc.advance(5 * time.second)!
	t_exp := provenance.from_instant(mc.monotonic_now()!)!
	drv_state.observed_at = t_exp

	mut ctx := bctx.background()
	// Without right_read: fails closed, driver not called.
	calls_before := drv_state.calls
	if mut cf := s_strict.read(mut ctx, tok_w, t_exp) {
		cf.destroy()
		assert false, 'expected unauthorized error'
	} else {
		assert errors.code_of(err) == err_unauthorized
		errors.destroy_error(err)
	}
	assert drv_state.calls == calls_before

	// Strict expired: fails closed, driver not called.
	if mut cf := s_strict.read(mut ctx, tok_r, t_exp) {
		cf.destroy()
		assert false, 'expected expired calibration error'
	} else {
		assert errors.code_of(err) == err_calibration_expired
		errors.destroy_error(err)
	}
	assert drv_state.calls == calls_before

	// Degraded expired: succeeds with .uncertain status and cal_degraded == true.
	mut cf_deg := s_deg.read(mut ctx, tok_r, t_exp)!
	defer {
		cf_deg.destroy()
	}
	assert cf_deg.is_calibration_degraded()
	assert cf_deg.sensor_frame_ref().quality().is_uncertain()

	// Calibration update requires strictly monotonic version.
	mut intr2 := [0.02]
	defer {
		unsafe { intr2.free() }
	}
	mut cal_v2 := new_calibration(CalibrationSpec{
		calibration_id: 'cal-imu'
		version:        2
		sensor_frame:   sens_f
		mount_frame:    mount_f
		extrinsic:      ext
		intrinsics:     intr2
		calibrated_at:  t_exp
		valid_for:      5 * time.second
	})!
	defer {
		cal_v2.destroy()
	}
	s_strict.update_calibration(tok_w, &cal_v2, t_exp)!
	assert s_strict.calibration_version() == 2

	if _ := s_strict.update_calibration(tok_w, &cal_v2, t_exp) {
		assert false, 'expected non-monotonic calibration version rejection'
	} else {
		assert errors.code_of(err) == err_calibration_regression
		errors.destroy_error(err)
	}
}
