module main

import base.clock
import base.errors
import drift_v
import iot.health
import kernels.units
import observations.provenance
import observations.quality
import observe
import robotics
import robotics.diagnostics
import time
import x.json2

fn make_drift_redactor() !observe.Redactor {
	mut keys := []string{cap: 2}
	unsafe { keys.flags.set(.noslices) }
	keys << 'token'
	keys << 'password'
	mut subs := []string{cap: 1}
	unsafe { subs.flags.set(.noslices) }
	subs << 'SECRET123'
	defer {
		unsafe {
			keys.free()
			subs.free()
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

fn make_drift_trace_span() !(observe.TraceId, observe.SpanId) {
	mut tb := [16]u8{}
	tb[15] = u8(1)
	mut sb := [8]u8{}
	sb[7] = u8(2)
	tid := observe.trace_id_from_bytes(tb)!
	sid := observe.span_id_from_bytes(sb)!
	return tid, sid
}

fn health_state_str(s health.HealthState) string {
	return match s {
		.unset { 'unset' }
		.healthy { 'healthy' }
		.degraded { 'degraded' }
		.stale { 'stale' }
		.unknown { 'unknown' }
		.faulty { 'faulty' }
	}
}

fn run_robotics_diagnostics_case(mut ctx drift_v.DriftContext, case_id string) ! {
	op := ctx.when_str(case_id, 'operation')!
	mut ok := true
	mut err_code := ''
	mut category := ''
	mut status := ''
	mut int_out := i64(0)
	mut bool_out := false
	mut bool_sec := false
	observed_writes := []string{}

	match op {
		'diag_honest_predicates' {
			bool_out = diagnostics.replaces_safety_supervisor()
			bool_sec = diagnostics.mutates_robot_state()
		}
		'diag_unreported_unknown' {
			mut red := make_drift_redactor()!
			defer {
				red.destroy()
			}
			mut col := diagnostics.new_collector(diagnostics.DiagnosticsConfig{
				robot_id:         'bot-u'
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
			mut mc := clock.new_manual_clock(clock.from_v_time(time.unix(1700000000),
				.manual)!, 1_000_000)!
			defer {
				mc.destroy()
			}
			t0 := provenance.from_instant(mc.monotonic_now()!)!
			mut rep := col.collect(t0)!
			defer {
				rep.destroy()
			}
			status = health_state_str(rep.overall_state())
			int_out = rep.unknown_subsystems()
		}
		'diag_expired_stale' {
			mut red := make_drift_redactor()!
			defer {
				red.destroy()
			}
			mut col := diagnostics.new_collector(diagnostics.DiagnosticsConfig{
				robot_id:         'bot-s'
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
			col.register_subsystem('imu')!
			mut mc := clock.new_manual_clock(clock.from_v_time(time.unix(1700000000),
				.manual)!, 1_000_000)!
			defer {
				mc.destroy()
			}
			t0 := provenance.from_instant(mc.monotonic_now()!)!
			col.record_subsystem_health('imu', .healthy, t0, quality.valid())!
			mc.advance(1000 * time.millisecond)!
			t1 := provenance.from_instant(mc.monotonic_now()!)!
			mut rep := col.collect(t1)!
			defer {
				rep.destroy()
			}
			status = health_state_str(rep.overall_state())
			int_out = rep.stale_subsystems()
		}
		'diag_privacy_redacted' {
			txt := ctx.when_str(case_id, 'text_arg')!
			mut red := make_drift_redactor()!
			defer {
				red.destroy()
			}
			mut col := diagnostics.new_collector(diagnostics.DiagnosticsConfig{
				robot_id:         'bot-p'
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
			col.register_subsystem('auth')!
			mut mc := clock.new_manual_clock(clock.from_v_time(time.unix(1700000000),
				.manual)!, 1_000_000)!
			defer {
				mc.destroy()
			}
			t0 := provenance.from_instant(mc.monotonic_now()!)!
			tid, sid := make_drift_trace_span()!
			col.record_diagnostic(diagnostics.DiagnosticInput{
				code:           'SEC_01'
				subsystem:      'auth'
				severity:       .info
				detail:         txt
				classification: .confidential
				quality:        quality.valid()
				event_ref:      diagnostics.EventRefSpec{
					event_id:    'ev-p'
					source_id:   'auth-node'
					trace_id:    tid
					span_id:     sid
					observed_at: t0
				}
			})!
			mut rep := col.collect(t0)!
			defer {
				rep.destroy()
			}
			mut d := rep.diagnostic_at(0)!
			defer {
				d.destroy()
			}
			bool_out = d.was_redacted()
			bool_sec = d.detail().contains('SECRET123')
		}
		'diag_sensor_healthy' {
			mut red := make_drift_redactor()!
			defer {
				red.destroy()
			}
			mut col := diagnostics.new_collector(diagnostics.DiagnosticsConfig{
				robot_id:         'bot-sf'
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
			col.register_subsystem('cam')!
			mut mc := clock.new_manual_clock(clock.from_v_time(time.unix(1700000000),
				.manual)!, 1_000_000)!
			defer {
				mc.destroy()
			}
			t0 := provenance.from_instant(mc.monotonic_now()!)!
			frame := robotics.new_frame_id('cam_front')!
			mut payload := [u8(1), 2, 3, 4]
			defer {
				unsafe { payload.free() }
			}
			mut sf := robotics.new_sensor_frame(robotics.SensorFrameSpec{
				sensor_id:         'cam-01'
				frame:             frame
				source_id:         'dev.cam.01'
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
			col.record_sensor_frame('cam', &sf)!
			mut rep := col.collect(t0)!
			defer {
				rep.destroy()
			}
			status = health_state_str(rep.overall_state())
			bool_out = rep.replaces_safety()
		}
		'diag_critical_faulty' {
			mut red := make_drift_redactor()!
			defer {
				red.destroy()
			}
			mut col := diagnostics.new_collector(diagnostics.DiagnosticsConfig{
				robot_id:         'bot-cf'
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
			col.register_subsystem('drive')!
			mut mc := clock.new_manual_clock(clock.from_v_time(time.unix(1700000000),
				.manual)!, 1_000_000)!
			defer {
				mc.destroy()
			}
			t0 := provenance.from_instant(mc.monotonic_now()!)!
			tid, sid := make_drift_trace_span()!
			col.record_diagnostic(diagnostics.DiagnosticInput{
				code:           'DRV_CRIT'
				subsystem:      'drive'
				severity:       .critical
				detail:         'overcurrent'
				classification: .internal
				quality:        quality.valid()
				event_ref:      diagnostics.EventRefSpec{
					event_id:    'ev-c'
					source_id:   'drv-node'
					trace_id:    tid
					span_id:     sid
					observed_at: t0
				}
			})!
			mut rep := col.collect(t0)!
			defer {
				rep.destroy()
			}
			mut sh := rep.subsystem_at(0)!
			defer {
				sh.destroy()
			}
			status = health_state_str(sh.state())
		}
		'diag_worst_state_dominates' {
			mut red := make_drift_redactor()!
			defer {
				red.destroy()
			}
			mut col := diagnostics.new_collector(diagnostics.DiagnosticsConfig{
				robot_id:         'bot-w'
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
			col.register_subsystem('s1')!
			col.register_subsystem('s2')!
			col.register_subsystem('s3')!
			mut mc := clock.new_manual_clock(clock.from_v_time(time.unix(1700000000),
				.manual)!, 1_000_000)!
			defer {
				mc.destroy()
			}
			t0 := provenance.from_instant(mc.monotonic_now()!)!
			col.record_subsystem_health('s1', .healthy, t0, quality.valid())!
			col.record_subsystem_health('s2', .degraded, t0, quality.valid())!
			col.record_subsystem_health('s3', .faulty, t0, quality.valid())!
			mut rep := col.collect(t0)!
			defer {
				rep.destroy()
			}
			status = health_state_str(rep.overall_state())
		}
		'diag_overflow_reject' {
			lim := int(ctx.when_int(case_id, 'int_limit')!)
			mut red := make_drift_redactor()!
			defer {
				red.destroy()
			}
			mut col := diagnostics.new_collector(diagnostics.DiagnosticsConfig{
				robot_id:         'bot-o'
				max_subsystems:   2
				max_diagnostics:  lim
				max_detail_bytes: 128
				max_age:          500 * time.millisecond
				overflow:         .reject_new
				redactor:         red.ref()!
			})!
			defer {
				col.destroy()
			}
			col.register_subsystem('s1')!
			mut mc := clock.new_manual_clock(clock.from_v_time(time.unix(1700000000),
				.manual)!, 1_000_000)!
			defer {
				mc.destroy()
			}
			t0 := provenance.from_instant(mc.monotonic_now()!)!
			tid, sid := make_drift_trace_span()!
			col.record_diagnostic(diagnostics.DiagnosticInput{
				code:           'D1'
				subsystem:      's1'
				severity:       .info
				detail:         'first'
				classification: .internal
				quality:        quality.valid()
				event_ref:      diagnostics.EventRefSpec{
					event_id:    'ev-1'
					source_id:   'src'
					trace_id:    tid
					span_id:     sid
					observed_at: t0
				}
			})!
			if _ := col.record_diagnostic(diagnostics.DiagnosticInput{
				code:           'D2'
				subsystem:      's1'
				severity:       .info
				detail:         'second'
				classification: .internal
				quality:        quality.valid()
				event_ref:      diagnostics.EventRefSpec{
					event_id:    'ev-2'
					source_id:   'src'
					trace_id:    tid
					span_id:     sid
					observed_at: t0
				}
			}) {
				ok = true
			} else {
				ok = false
				err_code = '${errors.code_of(err)}'
				category = errors.code_name(errors.category_of(err))
				errors.destroy_error(err)
			}
		}
		'diag_cross_clock_domain' {
			mut red := make_drift_redactor()!
			defer {
				red.destroy()
			}
			mut col := diagnostics.new_collector(diagnostics.DiagnosticsConfig{
				robot_id:         'bot-cd'
				max_subsystems:   2
				max_diagnostics:  2
				max_detail_bytes: 128
				max_age:          500 * time.millisecond
				overflow:         .reject_new
				redactor:         red.ref()!
			})!
			defer {
				col.destroy()
			}
			col.register_subsystem('s1')!
			mut mc := clock.new_manual_clock(clock.from_v_time(time.unix(1700000000),
				.manual)!, 1_000_000)!
			defer {
				mc.destroy()
			}
			t0 := provenance.from_instant(mc.monotonic_now()!)!
			col.record_subsystem_health('s1', .healthy, t0, quality.valid())!
			t_ext := provenance.from_device_clock(77, 1_000_000)!
			if mut r := col.collect(t_ext) {
				r.destroy()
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
	obs_map['bool_output'] = json2.Any(bool_out)
	obs_map['bool_secondary'] = json2.Any(bool_sec)
	obs := json2.Any(obs_map).json_str()
	defer {
		unsafe {
			obs.free()
			if err_code != '' {
				err_code.free()
			}
		}
	}
	ctx.check_projection(case_id, obs)!
	if !ctx.in_mutation {
		payload := json2.decode[json2.Any](obs)!
		ctx.record_observation_with_writes(case_id, payload, observed_writes)
	}
}

fn test_robotics_diagnostics_contract() ! {
	cases := [
		'honest-read-only-non-safety-predicates',
		'unreported-subsystem-reports-unknown',
		'expired-subsystem-transitions-to-stale',
		'diagnostic-detail-redacted-before-retention',
		'sensor-frame-updates-subsystem-healthy',
		'critical-diagnostic-escalates-subsystem-faulty',
		'worst-state-dominates-overall-health',
		'overflow-reject-new-fails-closed',
		'reject-cross-clock-domain-collect',
	]
	outcome := drift_v.run_drift_case(drift_v.RunOptions{
		contract: 'robotics-diagnostics'
		test:     'tools.drift.tests.robotics_diagnostics_drift_test#test_robotics_diagnostics_contract'
		cases:    cases
	}, fn (mut ctx drift_v.DriftContext) ! {
		for cid in ctx.cases {
			run_robotics_diagnostics_case(mut ctx, cid)!
		}
	})!
	assert outcome == 'passed'
}
