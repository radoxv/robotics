module main

import base.clock
import base.context as bctx
import base.errors
import drift_v
import geometry
import geometry.spatial
import kernels.units
import observations.provenance
import observations.quality
import observe
import robotics
import robotics.sensors
import security.capabilities
import time
import x.json2

struct DriftMockDriver {
mut:
	calls       int
	payload     string
	seq         u64
	observed_at provenance.SampleTime
	report_len  int
}

fn drift_mock_read(self voidptr, mut _ctx bctx.Context, mut dst []u8) !sensors.RawReadingMeta {
	mut d := unsafe { &DriftMockDriver(self) }
	d.calls++
	n := if d.report_len >= 0 { d.report_len } else { d.payload.len }
	copy_n := if d.payload.len < dst.len { d.payload.len } else { dst.len }
	for i := 0; i < copy_n; i++ {
		dst[i] = d.payload[i]
	}
	return sensors.RawReadingMeta{
		bytes_written: n
		observed_at:   d.observed_at
		sequence:      d.seq
		quality:       quality.valid()
	}
}

fn make_drift_cal(ver u64, t0 provenance.SampleTime, valid_for time.Duration) !sensors.Calibration {
	mount_f := robotics.new_frame_id('base_link')!
	sens_f := robotics.new_frame_id('lidar_front')!
	ext := spatial.new_transform(mount_f, sens_f, geometry.new_point3(0.2, 0.0, 0.5,
		units.unit_meter())!, spatial.quaternion_identity())!
	return sensors.new_calibration(sensors.CalibrationSpec{
		calibration_id: 'cal-drift'
		version:        ver
		sensor_frame:   sens_f
		mount_frame:    mount_f
		extrinsic:      ext
		intrinsics:     [1.0, 2.0]
		calibrated_at:  t0
		valid_for:      valid_for
	})
}

fn run_robotics_sensors_case(mut ctx drift_v.DriftContext, case_id string) ! {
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
		'sensors_honest_predicates' {
			bool_out = sensors.accesses_hardware_directly()
			bool_sec = sensors.trusts_uncalibrated_frames_silently()
		}
		'sensors_read_ok' {
			txt := ctx.when_str(case_id, 'text_arg')!
			defer {
				unsafe { txt.free() }
			}
			mut mc := clock.new_manual_clock(clock.from_v_time(time.unix(1700000000),
				.manual)!, 1_000_000)!
			defer {
				mc.destroy()
			}
			clk := observe.manual_clock_ref(mc)!
			mut reg := capabilities.new_registry(capabilities.RegistryConfig{
				max_capabilities:     8
				max_delegation_depth: 2
				clock:                clk
			})!
			defer {
				reg.destroy()
			}
			scope := sensors.scope_for_sensor('acme', 'lidar0')!
			defer {
				unsafe { scope.free() }
			}
			tok_r := reg.issue_root(capabilities.CapabilitySpec{
				scope:           scope
				tenant_id:       'acme'
				rights:          sensors.right_read
				expires_at_unix: 1800000000
			})!
			t0 := provenance.from_instant(mc.monotonic_now()!)!
			mut cal := make_drift_cal(1, t0, 10 * time.second)!
			defer {
				cal.destroy()
			}
			sens_f := robotics.new_frame_id('lidar_front')!
			mut drv_st := DriftMockDriver{
				payload:     txt
				seq:         1
				observed_at: t0
				report_len:  -1
			}
			mut s := sensors.new_sensor(sensors.SensorConfig{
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
			}, sensors.SensorDriverRef{
				self:         &drv_st
				read_into_fn: drift_mock_read
			}, &cal)!
			defer {
				s.destroy()
			}
			mut b_ctx := bctx.background()
			mut cf := s.read(mut b_ctx, tok_r, t0)!
			defer {
				cf.destroy()
			}
			int_out = i64(cf.calibration_version())
			bool_out = cf.is_calibration_degraded()
			mut pbuf := []u8{len: 32, cap: 32}
			defer {
				unsafe { pbuf.free() }
			}
			n := cf.sensor_frame_ref().copy_payload_into(mut pbuf)!
			mut out_s := []u8{len: n, cap: n}
			for i := 0; i < n; i++ {
				out_s[i] = pbuf[i]
			}
			text_out = out_s.bytestr()
			unsafe { out_s.free() }
		}
		'sensors_read_unauthorized' {
			mut mc := clock.new_manual_clock(clock.from_v_time(time.unix(1700000000),
				.manual)!, 1_000_000)!
			defer {
				mc.destroy()
			}
			clk := observe.manual_clock_ref(mc)!
			mut reg := capabilities.new_registry(capabilities.RegistryConfig{
				max_capabilities:     8
				max_delegation_depth: 2
				clock:                clk
			})!
			defer {
				reg.destroy()
			}
			scope := sensors.scope_for_sensor('acme', 'lidar0')!
			defer {
				unsafe { scope.free() }
			}
			tok_w := reg.issue_root(capabilities.CapabilitySpec{
				scope:           scope
				tenant_id:       'acme'
				rights:          sensors.right_write
				expires_at_unix: 1800000000
			})!
			t0 := provenance.from_instant(mc.monotonic_now()!)!
			mut cal := make_drift_cal(1, t0, 10 * time.second)!
			defer {
				cal.destroy()
			}
			sens_f := robotics.new_frame_id('lidar_front')!
			mut drv_st := DriftMockDriver{
				payload:     'x'
				seq:         1
				observed_at: t0
				report_len:  -1
			}
			mut s := sensors.new_sensor(sensors.SensorConfig{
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
			}, sensors.SensorDriverRef{
				self:         &drv_st
				read_into_fn: drift_mock_read
			}, &cal)!
			defer {
				s.destroy()
			}
			mut b_ctx := bctx.background()
			if mut cf := s.read(mut b_ctx, tok_w, t0) {
				cf.destroy()
				ok = true
			} else {
				ok = false
				err_code = '${errors.code_of(err)}'
				category = errors.code_name(errors.category_of(err))
				errors.destroy_error(err)
			}
			bool_out = drv_st.calls > 0
		}
		'sensors_cal_update_unauthorized' {
			mut mc := clock.new_manual_clock(clock.from_v_time(time.unix(1700000000),
				.manual)!, 1_000_000)!
			defer {
				mc.destroy()
			}
			clk := observe.manual_clock_ref(mc)!
			mut reg := capabilities.new_registry(capabilities.RegistryConfig{
				max_capabilities:     8
				max_delegation_depth: 2
				clock:                clk
			})!
			defer {
				reg.destroy()
			}
			scope := sensors.scope_for_sensor('acme', 'lidar0')!
			defer {
				unsafe { scope.free() }
			}
			tok_r := reg.issue_root(capabilities.CapabilitySpec{
				scope:           scope
				tenant_id:       'acme'
				rights:          sensors.right_read
				expires_at_unix: 1800000000
			})!
			t0 := provenance.from_instant(mc.monotonic_now()!)!
			mut cal1 := make_drift_cal(1, t0, 10 * time.second)!
			defer {
				cal1.destroy()
			}
			mut cal2 := make_drift_cal(2, t0, 10 * time.second)!
			defer {
				cal2.destroy()
			}
			sens_f := robotics.new_frame_id('lidar_front')!
			mut drv_st := DriftMockDriver{
				payload:     'x'
				seq:         1
				observed_at: t0
				report_len:  -1
			}
			mut s := sensors.new_sensor(sensors.SensorConfig{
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
			}, sensors.SensorDriverRef{
				self:         &drv_st
				read_into_fn: drift_mock_read
			}, &cal1)!
			defer {
				s.destroy()
			}
			before_rev = i64(s.calibration_version())
			if _ := s.update_calibration(tok_r, &cal2, t0) {
				ok = true
			} else {
				ok = false
				err_code = '${errors.code_of(err)}'
				category = errors.code_name(errors.category_of(err))
				errors.destroy_error(err)
			}
			after_rev = i64(s.calibration_version())
		}
		'sensors_expired_cal_strict' {
			mut mc := clock.new_manual_clock(clock.from_v_time(time.unix(1700000000),
				.manual)!, 1_000_000)!
			defer {
				mc.destroy()
			}
			clk := observe.manual_clock_ref(mc)!
			mut reg := capabilities.new_registry(capabilities.RegistryConfig{
				max_capabilities:     8
				max_delegation_depth: 2
				clock:                clk
			})!
			defer {
				reg.destroy()
			}
			scope := sensors.scope_for_sensor('acme', 'lidar0')!
			defer {
				unsafe { scope.free() }
			}
			tok_r := reg.issue_root(capabilities.CapabilitySpec{
				scope:           scope
				tenant_id:       'acme'
				rights:          sensors.right_read
				expires_at_unix: 1800000000
			})!
			t0 := provenance.from_instant(mc.monotonic_now()!)!
			mut cal := make_drift_cal(1, t0, 1 * time.second)!
			defer {
				cal.destroy()
			}
			sens_f := robotics.new_frame_id('lidar_front')!
			mut drv_st := DriftMockDriver{
				payload:     'x'
				seq:         1
				observed_at: t0
				report_len:  -1
			}
			mut s := sensors.new_sensor(sensors.SensorConfig{
				sensor_id:           'lidar0'
				tenant_id:           'acme'
				modality:            .lidar_3d
				frame:               sens_f
				unit:                units.unit_byte()
				max_payload_bytes:   64
				max_frame_age:       10 * time.second
				calibration_policy:  .require_valid_calibration
				capability_registry: &reg
				scope:               scope
			}, sensors.SensorDriverRef{
				self:         &drv_st
				read_into_fn: drift_mock_read
			}, &cal)!
			defer {
				s.destroy()
			}
			mc.advance(2 * time.second)!
			t_exp := provenance.from_instant(mc.monotonic_now()!)!
			mut b_ctx := bctx.background()
			if mut cf := s.read(mut b_ctx, tok_r, t_exp) {
				cf.destroy()
				ok = true
			} else {
				ok = false
				err_code = '${errors.code_of(err)}'
				category = errors.code_name(errors.category_of(err))
				errors.destroy_error(err)
			}
		}
		'sensors_expired_cal_degraded' {
			mut mc := clock.new_manual_clock(clock.from_v_time(time.unix(1700000000),
				.manual)!, 1_000_000)!
			defer {
				mc.destroy()
			}
			clk := observe.manual_clock_ref(mc)!
			mut reg := capabilities.new_registry(capabilities.RegistryConfig{
				max_capabilities:     8
				max_delegation_depth: 2
				clock:                clk
			})!
			defer {
				reg.destroy()
			}
			scope := sensors.scope_for_sensor('acme', 'lidar0')!
			defer {
				unsafe { scope.free() }
			}
			tok_r := reg.issue_root(capabilities.CapabilitySpec{
				scope:           scope
				tenant_id:       'acme'
				rights:          sensors.right_read
				expires_at_unix: 1800000000
			})!
			t0 := provenance.from_instant(mc.monotonic_now()!)!
			mut cal := make_drift_cal(1, t0, 1 * time.second)!
			defer {
				cal.destroy()
			}
			sens_f := robotics.new_frame_id('lidar_front')!
			mut drv_st := DriftMockDriver{
				payload:     'x'
				seq:         1
				observed_at: t0
				report_len:  -1
			}
			mut s := sensors.new_sensor(sensors.SensorConfig{
				sensor_id:           'lidar0'
				tenant_id:           'acme'
				modality:            .lidar_3d
				frame:               sens_f
				unit:                units.unit_byte()
				max_payload_bytes:   64
				max_frame_age:       10 * time.second
				calibration_policy:  .allow_degraded_uncertain
				capability_registry: &reg
				scope:               scope
			}, sensors.SensorDriverRef{
				self:         &drv_st
				read_into_fn: drift_mock_read
			}, &cal)!
			defer {
				s.destroy()
			}
			mc.advance(2 * time.second)!
			t_exp := provenance.from_instant(mc.monotonic_now()!)!
			drv_st.observed_at = t_exp
			mut b_ctx := bctx.background()
			mut cf := s.read(mut b_ctx, tok_r, t_exp)!
			defer {
				cf.destroy()
			}
			bool_out = cf.is_calibration_degraded()
			status = if cf.sensor_frame_ref().quality().is_uncertain() {
				'uncertain'
			} else {
				'other'
			}
		}
		'sensors_cal_regression' {
			mut mc := clock.new_manual_clock(clock.from_v_time(time.unix(1700000000),
				.manual)!, 1_000_000)!
			defer {
				mc.destroy()
			}
			clk := observe.manual_clock_ref(mc)!
			mut reg := capabilities.new_registry(capabilities.RegistryConfig{
				max_capabilities:     8
				max_delegation_depth: 2
				clock:                clk
			})!
			defer {
				reg.destroy()
			}
			scope := sensors.scope_for_sensor('acme', 'lidar0')!
			defer {
				unsafe { scope.free() }
			}
			tok_w := reg.issue_root(capabilities.CapabilitySpec{
				scope:           scope
				tenant_id:       'acme'
				rights:          sensors.right_write
				expires_at_unix: 1800000000
			})!
			t0 := provenance.from_instant(mc.monotonic_now()!)!
			mut cal2 := make_drift_cal(2, t0, 10 * time.second)!
			defer {
				cal2.destroy()
			}
			mut cal1 := make_drift_cal(1, t0, 10 * time.second)!
			defer {
				cal1.destroy()
			}
			sens_f := robotics.new_frame_id('lidar_front')!
			mut drv_st := DriftMockDriver{
				payload:     'x'
				seq:         1
				observed_at: t0
				report_len:  -1
			}
			mut s := sensors.new_sensor(sensors.SensorConfig{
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
			}, sensors.SensorDriverRef{
				self:         &drv_st
				read_into_fn: drift_mock_read
			}, &cal2)!
			defer {
				s.destroy()
			}
			before_rev = i64(s.calibration_version())
			if _ := s.update_calibration(tok_w, &cal1, t0) {
				ok = true
			} else {
				ok = false
				err_code = '${errors.code_of(err)}'
				category = errors.code_name(errors.category_of(err))
				errors.destroy_error(err)
			}
			after_rev = i64(s.calibration_version())
		}
		'sensors_seq_regression' {
			mut mc := clock.new_manual_clock(clock.from_v_time(time.unix(1700000000),
				.manual)!, 1_000_000)!
			defer {
				mc.destroy()
			}
			clk := observe.manual_clock_ref(mc)!
			mut reg := capabilities.new_registry(capabilities.RegistryConfig{
				max_capabilities:     8
				max_delegation_depth: 2
				clock:                clk
			})!
			defer {
				reg.destroy()
			}
			scope := sensors.scope_for_sensor('acme', 'lidar0')!
			defer {
				unsafe { scope.free() }
			}
			tok_r := reg.issue_root(capabilities.CapabilitySpec{
				scope:           scope
				tenant_id:       'acme'
				rights:          sensors.right_read
				expires_at_unix: 1800000000
			})!
			t0 := provenance.from_instant(mc.monotonic_now()!)!
			mut cal := make_drift_cal(1, t0, 10 * time.second)!
			defer {
				cal.destroy()
			}
			sens_f := robotics.new_frame_id('lidar_front')!
			mut drv_st := DriftMockDriver{
				payload:     'x'
				seq:         5
				observed_at: t0
				report_len:  -1
			}
			mut s := sensors.new_sensor(sensors.SensorConfig{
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
			}, sensors.SensorDriverRef{
				self:         &drv_st
				read_into_fn: drift_mock_read
			}, &cal)!
			defer {
				s.destroy()
			}
			mut b_ctx := bctx.background()
			mut cf1 := s.read(mut b_ctx, tok_r, t0)!
			cf1.destroy()
			drv_st.seq = 4
			if mut cf2 := s.read(mut b_ctx, tok_r, t0) {
				cf2.destroy()
				ok = true
			} else {
				ok = false
				err_code = '${errors.code_of(err)}'
				category = errors.code_name(errors.category_of(err))
				errors.destroy_error(err)
			}
		}
		'sensors_payload_limit' {
			lim := int(ctx.when_int(case_id, 'int_limit')!)
			mut mc := clock.new_manual_clock(clock.from_v_time(time.unix(1700000000),
				.manual)!, 1_000_000)!
			defer {
				mc.destroy()
			}
			clk := observe.manual_clock_ref(mc)!
			mut reg := capabilities.new_registry(capabilities.RegistryConfig{
				max_capabilities:     8
				max_delegation_depth: 2
				clock:                clk
			})!
			defer {
				reg.destroy()
			}
			scope := sensors.scope_for_sensor('acme', 'lidar0')!
			defer {
				unsafe { scope.free() }
			}
			tok_r := reg.issue_root(capabilities.CapabilitySpec{
				scope:           scope
				tenant_id:       'acme'
				rights:          sensors.right_read
				expires_at_unix: 1800000000
			})!
			t0 := provenance.from_instant(mc.monotonic_now()!)!
			mut cal := make_drift_cal(1, t0, 10 * time.second)!
			defer {
				cal.destroy()
			}
			sens_f := robotics.new_frame_id('lidar_front')!
			mut drv_st := DriftMockDriver{
				payload:     'x'
				seq:         1
				observed_at: t0
				report_len:  lim + 1
			}
			mut s := sensors.new_sensor(sensors.SensorConfig{
				sensor_id:           'lidar0'
				tenant_id:           'acme'
				modality:            .lidar_3d
				frame:               sens_f
				unit:                units.unit_byte()
				max_payload_bytes:   lim
				max_frame_age:       5 * time.second
				calibration_policy:  .require_valid_calibration
				capability_registry: &reg
				scope:               scope
			}, sensors.SensorDriverRef{
				self:         &drv_st
				read_into_fn: drift_mock_read
			}, &cal)!
			defer {
				s.destroy()
			}
			mut b_ctx := bctx.background()
			if mut cf := s.read(mut b_ctx, tok_r, t0) {
				cf.destroy()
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

fn test_robotics_sensors_contract() ! {
	cases := [
		'honest-no-direct-hardware-predicates',
		'authorized-read-preserves-calibration-and-payload',
		'read-denied-without-read-capability',
		'update-calibration-denied-without-write-capability',
		'expired-calibration-fails-under-strict-policy',
		'expired-calibration-downgrades-under-degraded-policy',
		'update-calibration-rejects-version-regression',
		'read-rejects-non-monotonic-sequence',
		'read-rejects-oversized-driver-payload',
	]
	outcome := drift_v.run_drift_case(drift_v.RunOptions{
		contract: 'robotics-sensors'
		test:     'tools.drift.tests.robotics_sensors_drift_test#test_robotics_sensors_contract'
		cases:    cases
	}, fn (mut ctx drift_v.DriftContext) ! {
		for cid in ctx.cases {
			run_robotics_sensors_case(mut ctx, cid)!
		}
	})!
	assert outcome == 'passed'
}
