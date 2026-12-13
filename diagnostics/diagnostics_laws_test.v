module diagnostics

import base.clock
import base.errors
import iot.health
import observations.provenance
import observations.quality
import observe
import time

fn law_make_redactor() !observe.Redactor {
	mut keys := []string{cap: 1}
	unsafe { keys.flags.set(.noslices) }
	keys << 'token'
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

fn oracle_rank(s health.HealthState) int {
	return match s {
		.faulty { 4 }
		.stale { 3 }
		.degraded { 2 }
		.unknown { 1 }
		.healthy { 0 }
		.unset { 5 }
	}
}

fn oracle_worst(states []health.HealthState) health.HealthState {
	if states.len == 0 {
		return .unknown
	}
	mut worst := states[0]
	for i := 1; i < states.len; i++ {
		if oracle_rank(states[i]) > oracle_rank(worst) {
			worst = states[i]
		}
	}
	return worst
}

fn run_law_trial(sub_names []string, candidate_states []health.HealthState, tid observe.TraceId, sid observe.SpanId, red_ref observe.RedactorRef, mut rng &u64) ! {
	mut col := new_collector(DiagnosticsConfig{
		robot_id:         'law-bot'
		max_subsystems:   4
		max_diagnostics:  8
		max_detail_bytes: 128
		max_age:          500 * time.millisecond
		overflow:         .drop_oldest
		redactor:         red_ref
	})!
	defer {
		col.destroy()
	}
	mut mc := clock.new_manual_clock(clock.from_v_time(time.unix(1700000000), .manual)!, 1_000_000)!
	defer {
		mc.destroy()
	}
	t0 := provenance.from_instant(mc.monotonic_now()!)!

	mut expected := []health.HealthState{cap: 4}
	unsafe { expected.flags.set(.noslices) }
	defer {
		unsafe { expected.free() }
	}
	for sname in sub_names {
		col.register_subsystem(sname)!
		mut r := *rng
		r ^= r << 13
		r ^= r >> 7
		r ^= r << 17
		unsafe {
			*rng = r
		}
		pick := int(r % u64(candidate_states.len + 1))
		if pick == candidate_states.len {
			expected << .unknown
		} else {
			st := candidate_states[pick]
			col.record_subsystem_health(sname, st, t0, quality.valid())!
			expected << st
		}
	}

	col.record_diagnostic(DiagnosticInput{
		code:           'LAW_SEC'
		subsystem:      'nav'
		severity:       .info
		detail:         'token=SECRET_VALUE_99'
		classification: .confidential
		quality:        quality.valid()
		event_ref:      EventRefSpec{
			event_id:    'law-ev'
			source_id:   'law-src'
			trace_id:    tid
			span_id:     sid
			observed_at: t0
		}
	})!

	mut rep := col.collect(t0)!
	defer {
		rep.destroy()
	}
	assert !rep.replaces_safety()
	assert rep.overall_state() == oracle_worst(expected)
	assert rep.redacted_count() == 1
	mut d := rep.diagnostic_at(0)!
	defer {
		d.destroy()
	}
	assert d.was_redacted()
	assert !d.detail().contains('SECRET_VALUE_99')
}

// Law 17: Read-Only Privacy & Worst-State Aggregation Law.
fn test_law_17_read_only_privacy_and_worst_state_aggregation() ! {
	assert !replaces_safety_supervisor()
	assert !mutates_robot_state()

	mut red := law_make_redactor()!
	defer {
		red.destroy()
	}
	red_ref := red.ref()!
	mut tbytes := [16]u8{}
	tbytes[0] = u8(0x11)
	mut sbytes := [8]u8{}
	sbytes[0] = u8(0x22)
	tid := observe.trace_id_from_bytes(tbytes)!
	sid := observe.span_id_from_bytes(sbytes)!

	mut rng := u64(0x9e3779b97f4a7c15)
	mut sub_names := ['lidar', 'imu', 'arm', 'nav']
	mut candidate_states := [
		health.HealthState.healthy,
		health.HealthState.unknown,
		health.HealthState.degraded,
		health.HealthState.stale,
		health.HealthState.faulty,
	]
	defer {
		unsafe {
			(&array(&sub_names)).free()
			candidate_states.free()
		}
	}

	for trial := 0; trial < 12; trial++ {
		run_law_trial(sub_names, candidate_states, tid, sid, red_ref, mut &rng)!
	}
}
