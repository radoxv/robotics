module diagnostics

import base.clock
import base.errors
import kernels.units
import observations.provenance
import observations.quality
import observe
import robotics
import time

fn make_test_redactor() !observe.Redactor {
	mut keys := []string{cap: 2}
	unsafe { keys.flags.set(.noslices) }
	keys << 'token'
	keys << 'password'
	mut subs := []string{cap: 1}
	unsafe { subs.flags.set(.noslices) }
	subs << 'SECRET'
	defer {
		unsafe {
			(&array(&keys)).free()
			(&array(&subs)).free()
		}
	}
	return observe.new_redactor(observe.RedactionConfig{
		policy:                     errors.RedactionPolicy{
			sensitive_keys: keys
			replacement:    '[REDACTED]'
		}
		sensitive_value_substrings: subs
		max_key_bytes:              64
		max_value_bytes:            256
		max_input_bytes:            1024
		value_overflow:             .truncate
	})
}

fn make_trace_and_span() !(observe.TraceId, observe.SpanId) {
	mut tbytes := [16]u8{}
	tbytes[15] = u8(1)
	mut sbytes := [8]u8{}
	sbytes[7] = u8(2)
	tid := observe.trace_id_from_bytes(tbytes)!
	sid := observe.span_id_from_bytes(sbytes)!
	return tid, sid
}

fn make_manual_clock() !clock.ManualClock {
	return clock.new_manual_clock(clock.from_v_time(time.unix(1700000000), .manual)!, 1_000_000)
}

fn test_honest_predicates_and_uninitialized_fail_closed() ! {
	assert !replaces_safety_supervisor()
	assert !mutates_robot_state()

	mut empty_col := Collector{}
	assert !empty_col.is_valid()
	if _ := empty_col.register_subsystem('lidar') {
		assert false, 'expected err_uninitialized'
	} else {
		assert errors.code_of(err) == err_uninitialized
		errors.destroy_error(err)
	}
	mut mc := make_manual_clock()!
	defer {
		mc.destroy()
	}
	t0 := provenance.from_instant(mc.monotonic_now()!)!
	if mut r := empty_col.collect(t0) {
		r.destroy()
		assert false, 'expected err_uninitialized on collect'
	} else {
		assert errors.code_of(err) == err_uninitialized
		errors.destroy_error(err)
	}

	empty_rep := HealthReport{}
	assert !empty_rep.is_valid()
	assert !empty_rep.replaces_safety()
	assert empty_rep.overall_state() == .unset
	if mut sh := empty_rep.subsystem_at(0) {
		sh.destroy()
		assert false, 'expected err_uninitialized on subsystem_at'
	} else {
		assert errors.code_of(err) == err_uninitialized
		errors.destroy_error(err)
	}
}

fn test_config_and_event_ref_lifecycle() ! {
	if mut c := new_collector(DiagnosticsConfig{}) {
		c.destroy()
		assert false, 'expected err_invalid_config'
	} else {
		assert errors.code_of(err) == err_invalid_config
		errors.destroy_error(err)
	}

	mut mc := make_manual_clock()!
	defer {
		mc.destroy()
	}
	t0 := provenance.from_instant(mc.monotonic_now()!)!
	tid, sid := make_trace_and_span()!
	mut ev := new_event_ref(EventRefSpec{
		event_id:    'evt-1'
		source_id:   'node-a'
		trace_id:    tid
		span_id:     sid
		observed_at: t0
	})!
	assert ev.is_valid()
	assert ev.event_id() == 'evt-1'
	assert ev.source_id() == 'node-a'
	assert ev.trace_id().is_valid()
	assert ev.span_id().is_valid()
	assert ev.observed_at().is_valid()

	mut ev_clone := ev.clone()
	ev.destroy()
	ev.destroy()
	assert !ev.is_valid()
	assert ev_clone.is_valid()
	assert ev_clone.event_id() == 'evt-1'
	ev_clone.destroy()
	assert !ev_clone.is_valid()
}

fn test_subsystem_unknown_stale_and_sensor_frame() ! {
	mut red := make_test_redactor()!
	defer {
		red.destroy()
	}
	mut col := new_collector(DiagnosticsConfig{
		robot_id:         'bot-01'
		max_subsystems:   4
		max_diagnostics:  4
		max_detail_bytes: 128
		max_age:          500 * time.millisecond
		overflow:         .reject_new
		redactor:         red.ref()!
	})!
	defer {
		col.destroy()
	}
	assert col.is_valid()

	mut mc := make_manual_clock()!
	defer {
		mc.destroy()
	}
	t0 := provenance.from_instant(mc.monotonic_now()!)!

	// Empty subsystems -> overall .unknown
	mut r0 := col.collect(t0)!
	assert r0.overall_state() == .unknown
	assert r0.subsystem_count() == 0
	r0.destroy()

	// Unreported subsystem -> .unknown
	col.register_subsystem('imu')!
	col.register_subsystem('imu')! // idempotent
	mut r1 := col.collect(t0)!
	assert r1.overall_state() == .unknown
	assert r1.unknown_subsystems() == 1
	mut sh1 := r1.subsystem_at(0)!
	assert sh1.state() == .unknown
	assert sh1.observed_at() == none
	sh1.destroy()
	r1.destroy()

	// Sensor frame updates subsystem to .healthy
	frame := robotics.new_frame_id('imu_link')!
	mut payload := [u8(1), 2, 3, 4]
	defer {
		unsafe { payload.free() }
	}
	mut sf := robotics.new_sensor_frame(robotics.SensorFrameSpec{
		sensor_id:         'imu-0'
		frame:             frame
		source_id:         'dev.imu.0'
		observed_at:       t0
		received_at:       t0
		sequence:          1
		quality:           quality.valid()
		unit:              units.unit_byte()
		max_payload_bytes: 16
	}, payload)!
	defer {
		sf.destroy()
	}
	col.record_sensor_frame('imu', &sf)!

	mc.advance(200 * time.millisecond)!
	t1 := provenance.from_instant(mc.monotonic_now()!)!
	mut r2 := col.collect(t1)!
	assert r2.overall_state() == .healthy
	assert r2.stale_subsystems() == 0
	assert r2.unknown_subsystems() == 0
	r2.destroy()

	// Exceed max_age -> .stale
	mc.advance(600 * time.millisecond)!
	t2 := provenance.from_instant(mc.monotonic_now()!)!
	mut r3 := col.collect(t2)!
	assert r3.overall_state() == .stale
	assert r3.stale_subsystems() == 1
	mut sh3 := r3.subsystem_at(0)!
	assert sh3.state() == .stale
	sh3.destroy()
	r3.destroy()
}

fn test_redaction_overflow_and_clock_domain() ! {
	mut red := make_test_redactor()!
	defer {
		red.destroy()
	}
	mut col := new_collector(DiagnosticsConfig{
		robot_id:         'bot-02'
		max_subsystems:   2
		max_diagnostics:  1
		max_detail_bytes: 128
		max_age:          1000 * time.millisecond
		overflow:         .reject_new
		redactor:         red.ref()!
	})!
	defer {
		col.destroy()
	}
	col.register_subsystem('nav')!
	col.register_subsystem('arm')!
	if _ := col.register_subsystem('extra') {
		assert false, 'expected err_limit_exceeded on max_subsystems'
	} else {
		assert errors.code_of(err) == err_limit_exceeded
		errors.destroy_error(err)
	}

	mut mc := make_manual_clock()!
	defer {
		mc.destroy()
	}
	t0 := provenance.from_instant(mc.monotonic_now()!)!
	tid, sid := make_trace_and_span()!

	col.record_diagnostic(DiagnosticInput{
		code:           'AUTH_LEAK'
		subsystem:      'nav'
		severity:       .critical
		detail:         'token=SECRET123 failed'
		classification: .confidential
		quality:        quality.valid()
		event_ref:      EventRefSpec{
			event_id:    'e-1'
			source_id:   'nav-node'
			trace_id:    tid
			span_id:     sid
			observed_at: t0
		}
	})!

	// Second diagnostic rejected under .reject_new
	if _ := col.record_diagnostic(DiagnosticInput{
		code:           'NAV_2'
		subsystem:      'nav'
		severity:       .info
		detail:         'ok'
		classification: .internal
		quality:        quality.valid()
		event_ref:      EventRefSpec{
			event_id:    'e-2'
			source_id:   'nav-node'
			trace_id:    tid
			span_id:     sid
			observed_at: t0
		}
	}) {
		assert false, 'expected err_limit_exceeded on .reject_new'
	} else {
		assert errors.code_of(err) == err_limit_exceeded
		errors.destroy_error(err)
	}

	// Cross-clock domain collect fails closed
	t_ext := provenance.from_device_clock(42, 1_000_000)!
	if mut r_bad := col.collect(t_ext) {
		r_bad.destroy()
		assert false, 'expected err_clock_domain_mismatch'
	} else {
		assert errors.code_of(err) == err_clock_domain_mismatch
		errors.destroy_error(err)
	}

	mut r := col.collect(t0)!
	assert r.overall_state() == .faulty
	assert r.redacted_count() == 1
	assert r.diagnostic_count() == 1
	mut d := r.diagnostic_at(0)!
	assert d.was_redacted()
	assert !d.detail().contains('SECRET123')
	assert d.event_ref().event_id() == 'e-1'
	d.destroy()
	r.destroy()
}

fn test_drop_oldest_and_destroy_idempotency() ! {
	mut red := make_test_redactor()!
	defer {
		red.destroy()
	}
	mut col := new_collector(DiagnosticsConfig{
		robot_id:         'bot-03'
		max_subsystems:   2
		max_diagnostics:  2
		max_detail_bytes: 128
		max_age:          1000 * time.millisecond
		overflow:         .drop_oldest
		redactor:         red.ref()!
	})!
	col.register_subsystem('base')!

	mut mc := make_manual_clock()!
	defer {
		mc.destroy()
	}
	t0 := provenance.from_instant(mc.monotonic_now()!)!
	tid, sid := make_trace_and_span()!

	for i := 0; i < 3; i++ {
		code_s := if i == 0 {
			'D0'
		} else if i == 1 {
			'D1'
		} else {
			'D2'
		}
		ev_s := if i == 0 {
			'e0'
		} else if i == 1 {
			'e1'
		} else {
			'e2'
		}
		col.record_diagnostic(DiagnosticInput{
			code:           code_s
			subsystem:      'base'
			severity:       .warning
			detail:         'ok'
			classification: .internal
			quality:        quality.valid()
			event_ref:      EventRefSpec{
				event_id:    ev_s
				source_id:   'base-node'
				trace_id:    tid
				span_id:     sid
				observed_at: t0
			}
		})!
	}

	mut r := col.collect(t0)!
	assert r.diagnostic_count() == 2
	mut d0 := r.diagnostic_at(0)!
	mut d1 := r.diagnostic_at(1)!
	assert d0.code() == 'D1'
	assert d1.code() == 'D2'
	d0.destroy()
	d1.destroy()
	r.destroy()
	r.destroy()

	col.destroy()
	col.destroy()
	assert !col.is_valid()
}

fn test_diagnostics_timestamp_order_and_equal_timestamp_conservative() ! {
	mut red := make_test_redactor()!
	defer {
		red.destroy()
	}
	mut col := new_collector(DiagnosticsConfig{
		robot_id:         'bot-ts'
		max_subsystems:   4
		max_diagnostics:  8
		max_detail_bytes: 128
		max_age:          500 * time.millisecond
		overflow:         .reject_new
		redactor:         red.ref()!
	})!
	defer {
		col.destroy()
	}
	col.register_subsystem('arm')!
	col.register_subsystem('base')!

	mut mc := make_manual_clock()!
	defer {
		mc.destroy()
	}
	t1 := provenance.from_instant(mc.monotonic_now()!)!
	mc.advance(100 * time.millisecond)!
	t2 := provenance.from_instant(mc.monotonic_now()!)!

	// Newer faulty at t2, then older healthy at t1 must NOT overwrite .faulty
	col.record_subsystem_health('arm', .faulty, t2, quality.bad(.sensor_fault)!)!
	col.record_subsystem_health('arm', .healthy, t1, quality.valid())!

	// Equal-timestamp: healthy at t2 after faulty at t2 keeps .faulty
	col.record_subsystem_health('base', .faulty, t2, quality.bad(.sensor_fault)!)!
	col.record_subsystem_health('base', .healthy, t2, quality.valid())!

	mut rep := col.collect(t2)!
	defer {
		rep.destroy()
	}
	mut sh_arm := rep.subsystem_at(0)!
	mut sh_base := rep.subsystem_at(1)!
	defer {
		sh_arm.destroy()
		sh_base.destroy()
	}
	assert sh_arm.state() == .faulty
	assert sh_base.state() == .faulty
}

fn test_hardening_diagnostics_overflow_staleness() ! {
	mut red := make_test_redactor()!
	defer {
		red.destroy()
	}
	mut col := new_collector(DiagnosticsConfig{
		robot_id:         'bot-ovf'
		max_subsystems:   4
		max_diagnostics:  4
		max_detail_bytes: 128
		max_age:          500 * time.millisecond
		overflow:         .reject_new
		redactor:         red.ref()!
	})!
	defer {
		col.destroy()
	}
	col.register_subsystem('lidar')!
	col.register_subsystem('motor')!

	t0 := provenance.from_device_clock(7, u64(100))!
	t_far := provenance.from_device_clock(7, u64(max_i64) + u64(1000))!
	col.record_subsystem_health('lidar', .healthy, t0, quality.valid())!
	col.record_subsystem_health('motor', .faulty, t0, quality.bad(.sensor_fault)!)!

	// Collect at age > max_i64 ns: lidar must become .stale and motor must preserve .faulty (not error!).
	mut rep := col.collect(t_far)!
	defer {
		rep.destroy()
	}
	assert rep.stale_subsystems() == 2
	assert rep.overall_state() == .faulty
	mut sh_lidar := rep.subsystem_at(0)!
	defer {
		sh_lidar.destroy()
	}
	mut sh_motor := rep.subsystem_at(1)!
	defer {
		sh_motor.destroy()
	}
	assert sh_lidar.state() == .stale
	assert sh_motor.state() == .faulty
}
