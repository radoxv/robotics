module main

import base.clock
import base.context as bctx
import base.errors
import drift_v
import geometry
import geometry.spatial
import inspect
import kernels.units
import math
import observations.provenance
import observations.quality
import observe
import os
import robotics
import time
import wire.timesync
import x.json2

fn is_vmod_ws(b u8) bool {
	return b == ` ` || b == `\t` || b == `\r` || b == `\n`
}

fn is_vmod_ident_char(b u8) bool {
	return (b >= `a` && b <= `z`) || (b >= `A` && b <= `Z`) || (b >= `0` && b <= `9`) || b == `_`
		|| b == `.`
}

fn vmod_version_matches_text(raw string, expected string) bool {
	if expected == '' {
		return false
	}
	mut depth := 0
	mut bracket_depth := 0
	mut i := 0
	mut version_count := 0
	mut version_matched := false
	n := raw.len
	for i < n {
		b := raw[i]
		if b == `/` && i + 1 < n && raw[i + 1] == `/` {
			i += 2
			for i < n && raw[i] != `\n` {
				i++
			}
			continue
		}
		if b == `/` && i + 1 < n && raw[i + 1] == `*` {
			i += 2
			for i + 1 < n && !(raw[i] == `*` && raw[i + 1] == `/`) {
				i++
			}
			i = if i + 1 < n { i + 2 } else { n }
			continue
		}
		if b == `'` || b == `"` {
			quote := b
			i++
			for i < n && raw[i] != quote {
				if raw[i] == `\\` && i + 1 < n {
					i += 2
					continue
				}
				i++
			}
			if i < n {
				i++
			}
			continue
		}
		if b == `{` {
			depth++
			i++
			continue
		}
		if b == `}` {
			if depth > 0 {
				depth--
			}
			i++
			continue
		}
		if b == `[` {
			bracket_depth++
			i++
			continue
		}
		if b == `]` {
			if bracket_depth > 0 {
				bracket_depth--
			}
			i++
			continue
		}
		if depth == 1 && bracket_depth == 0 && is_vmod_ident_char(b) {
			key_start := i
			for i < n && is_vmod_ident_char(raw[i]) {
				i++
			}
			key_len := i - key_start
			mut j := i
			for j < n && is_vmod_ws(raw[j]) {
				j++
			}
			if j < n && raw[j] == `:` {
				key_name := 'version'
				mut is_ver := key_len == key_name.len
				if is_ver {
					for k := 0; k < key_name.len; k++ {
						if raw[key_start + k] != key_name[k] {
							is_ver = false
							break
						}
					}
				}
				if is_ver {
					version_count++
					j++
					for j < n && is_vmod_ws(raw[j]) {
						j++
					}
					if j < n && (raw[j] == `'` || raw[j] == `"`) {
						quote := raw[j]
						v_start := j + 1
						mut v_end := v_start
						for v_end < n && raw[v_end] != quote {
							if raw[v_end] == `\\` && v_end + 1 < n {
								v_end += 2
								continue
							}
							v_end++
						}
						mut eq := v_end < n && v_end - v_start == expected.len
						if eq {
							for k := 0; k < expected.len; k++ {
								if raw[v_start + k] != expected[k] {
									eq = false
									break
								}
							}
						}
						version_matched = eq
						i = if v_end < n { v_end + 1 } else { n }
						continue
					}
					version_matched = false
				}
			}
			continue
		}
		i++
	}
	return version_count == 1 && version_matched
}

fn format_sha256_prefixed(d inspect.Digest) string {
	hex_chars := '0123456789abcdef'
	b := d.bytes()
	mut raw := unsafe { malloc_noscan(72) }
	prefix := 'sha256:'
	for i := 0; i < 7; i++ {
		unsafe {
			raw[i] = prefix[i]
		}
	}
	for i := 0; i < 32; i++ {
		unsafe {
			raw[7 + i * 2] = hex_chars[b[i] >> 4]
			raw[7 + i * 2 + 1] = hex_chars[b[i] & 0x0f]
		}
	}
	unsafe {
		raw[71] = 0
		return raw.vstring_with_len(71)
	}
}

fn vmod_version_matches(mut ctx drift_v.DriftContext, expected string) !bool {
	sep := os.path_separator
	vmod_path := '${@VMODROOT}${sep}v.mod'
	defer {
		unsafe { vmod_path.free() }
	}
	raw := os.read_file(vmod_path)!
	defer {
		unsafe { raw.free() }
	}
	if !ctx.in_mutation {
		mut lf_buf := []u8{cap: raw.len}
		unsafe { lf_buf.flags.set(.noslices) }
		defer {
			unsafe {
				if lf_buf.cap > 0 {
					lf_buf.free()
				}
			}
		}
		for idx := 0; idx < raw.len; idx++ {
			if raw[idx] == `\r` && idx + 1 < raw.len && raw[idx + 1] == `\n` {
				continue
			}
			lf_buf << raw[idx]
		}
		d := inspect.sha256_bytes(lf_buf)
		ctx.record_input('v.mod', format_sha256_prefixed(d))
	}
	return vmod_version_matches_text(raw, expected)
}

struct DriftMockTimesyncProvider {
mut:
	sample_mono u64
}

fn drift_mock_timesync_poll(self voidptr, mut _ctx bctx.Context) !timesync.TimeSample {
	p := unsafe { &DriftMockTimesyncProvider(self) }
	return timesync.new_time_sample(timesync.TimeSample{
		protocol:           .ptp_v2
		domain:             .tai_ptp
		source_id:          'ptp-gm-drift'
		t1_client_tx_ns:    1_000_000_000
		t2_server_rx_ns:    1_000_050_000
		t3_server_tx_ns:    1_000_060_000
		t4_client_rx_ns:    1_000_110_000
		root_dispersion_ns: 10_000
		stratum:            1
		observed_mono_ns:   p.sample_mono
	})
}

fn run_robotics_core_case(mut ctx drift_v.DriftContext, case_id string) ! {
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
		'core_honest_predicates' {
			bool_out = robotics.has_physical_actuation_authority()
			bool_sec = robotics.allows_implicit_unit_conversion()
			if vmod_version_matches(mut ctx, robotics.version)! {
				text_out = 'version_parity_ok'.clone()
			} else {
				text_out = 'version_parity_mismatch'.clone()
			}
		}
		'core_transform_point_ok' {
			in_val := ctx.when_any(case_id, 'num_input')!.f64()
			arg_val := ctx.when_any(case_id, 'num_arg')!.f64()
			world_f := robotics.new_frame_id('world')!
			base_f := robotics.new_frame_id('base_link')!
			tr := spatial.new_transform(world_f, base_f, geometry.new_point3(arg_val,
				arg_val, 0.0, units.unit_meter())!, spatial.quaternion_identity())!
			pt := geometry.new_point3(in_val, arg_val, 0.0, units.unit_meter())!
			res := robotics.transform_point(tr, pt, base_f)!
			num_out = res.x()
			num_sec = res.y()
			bool_out = math.abs(res.unit().scale() - units.unit_meter().scale()) < 1e-12
		}
		'core_transform_point_frame_mismatch' {
			world_f := robotics.new_frame_id('world')!
			base_f := robotics.new_frame_id('base_link')!
			wrong_f := robotics.new_frame_id('odom')!
			tr := spatial.new_transform(world_f, base_f, geometry.new_point3(1.0, 2.0,
				0.0, units.unit_meter())!, spatial.quaternion_identity())!
			pt := geometry.new_point3(1.0, 2.0, 0.0, units.unit_meter())!
			if _ := robotics.transform_point(tr, pt, wrong_f) {
				ok = true
			} else {
				ok = false
				err_code = '${errors.code_of(err)}'
				category = errors.code_name(errors.category_of(err))
				errors.destroy_error(err)
			}
		}
		'core_joint_state_absence' {
			mut mc := clock.new_manual_clock(clock.from_v_time(time.unix(1700000000),
				.manual)!, 1_000_000)!
			defer {
				mc.destroy()
			}
			t0 := provenance.from_instant(mc.monotonic_now()!)!
			frame := robotics.new_frame_id('base_link')!
			mut specs := []robotics.JointSampleSpec{cap: 2}
			unsafe { specs.flags.set(.noslices) }
			defer {
				unsafe { specs.free() }
			}
			specs << robotics.JointSampleSpec{
				name:         'j_absent'
				kind:         .revolute
				has_position: false
				quality:      quality.valid()
			}
			specs << robotics.JointSampleSpec{
				name:          'j_zero'
				kind:          .revolute
				has_position:  true
				position:      0.0
				position_unit: units.unit_scalar()
				quality:       quality.valid()
			}
			mut js := robotics.new_joint_state(robotics.JointStateConfig{
				robot_id:    'arm-01'
				frame:       frame
				observed_at: t0
				quality:     quality.valid()
				revision:    1
				max_joints:  4
			}, specs)!
			defer {
				js.destroy()
			}
			mut s_abs := js.find('j_absent') or {
				return error('missing j_absent')
			}
			defer {
				s_abs.destroy()
			}
			mut s_zero := js.find('j_zero') or {
				return error('missing j_zero')
			}
			defer {
				s_zero.destroy()
			}
			bool_out = s_abs.position() != none
			bool_sec = if p := s_zero.position() { p == 0.0 } else { false }
		}
		'core_joint_state_duplicate' {
			mut mc := clock.new_manual_clock(clock.from_v_time(time.unix(1700000000),
				.manual)!, 1_000_000)!
			defer {
				mc.destroy()
			}
			t0 := provenance.from_instant(mc.monotonic_now()!)!
			frame := robotics.new_frame_id('base_link')!
			mut specs := []robotics.JointSampleSpec{cap: 2}
			unsafe { specs.flags.set(.noslices) }
			defer {
				unsafe { specs.free() }
			}
			specs << robotics.JointSampleSpec{
				name:         'dup_j'
				kind:         .revolute
				has_position: false
				quality:      quality.valid()
			}
			specs << robotics.JointSampleSpec{
				name:         'dup_j'
				kind:         .revolute
				has_position: false
				quality:      quality.valid()
			}
			if mut js := robotics.new_joint_state(robotics.JointStateConfig{
				robot_id:    'arm-01'
				frame:       frame
				observed_at: t0
				quality:     quality.valid()
				revision:    1
				max_joints:  4
			}, specs) {
				js.destroy()
				ok = true
			} else {
				ok = false
				err_code = '${errors.code_of(err)}'
				category = errors.code_name(errors.category_of(err))
				errors.destroy_error(err)
			}
		}
		'core_sensor_frame_copy_undersized' {
			lim := int(ctx.when_int(case_id, 'int_limit')!)
			mut mc := clock.new_manual_clock(clock.from_v_time(time.unix(1700000000),
				.manual)!, 1_000_000)!
			defer {
				mc.destroy()
			}
			t0 := provenance.from_instant(mc.monotonic_now()!)!
			frame := robotics.new_frame_id('cam_front')!
			mut payload := [u8(0x10), 0x20, 0x30, 0x40]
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
			mut dst := []u8{len: lim, cap: lim, init: u8(0x5a)}
			defer {
				unsafe { dst.free() }
			}
			if _ := sf.copy_payload_into(mut dst) {
				ok = true
			} else {
				ok = false
				err_code = '${errors.code_of(err)}'
				category = errors.code_name(errors.category_of(err))
				errors.destroy_error(err)
			}
			mut untouched := true
			for b in dst {
				if b != u8(0x5a) {
					untouched = false
					break
				}
			}
			bool_out = untouched
		}
		'core_freshness_cross_domain' {
			mut mc := clock.new_manual_clock(clock.from_v_time(time.unix(1700000000),
				.manual)!, 1_000_000)!
			defer {
				mc.destroy()
			}
			t_obs := provenance.from_instant(mc.monotonic_now()!)!
			t_ext := provenance.from_device_clock(77, 1_000_000)!
			pol := robotics.FreshnessPolicy{
				max_age:   1000 * time.millisecond
				usability: .valid_only
			}
			if _ := robotics.check_freshness(t_obs, t_ext, pol, quality.valid()) {
				ok = true
			} else {
				ok = false
				err_code = '${errors.code_of(err)}'
				category = errors.code_name(errors.category_of(err))
				errors.destroy_error(err)
			}
		}
		'core_freshness_stale' {
			age_ms := ctx.when_int(case_id, 'int_input')!
			lim_ms := ctx.when_int(case_id, 'int_limit')!
			mut mc := clock.new_manual_clock(clock.from_v_time(time.unix(1700000000),
				.manual)!, 1_000_000)!
			defer {
				mc.destroy()
			}
			t0 := provenance.from_instant(mc.monotonic_now()!)!
			mc.advance(age_ms * time.millisecond)!
			t_now := provenance.from_instant(mc.monotonic_now()!)!
			pol := robotics.FreshnessPolicy{
				max_age:   lim_ms * time.millisecond
				usability: .valid_only
			}
			if _ := robotics.check_freshness(t0, t_now, pol, quality.valid()) {
				ok = true
			} else {
				ok = false
				err_code = '${errors.code_of(err)}'
				category = errors.code_name(errors.category_of(err))
				errors.destroy_error(err)
			}
		}
		'core_freshness_future' {
			mut mc := clock.new_manual_clock(clock.from_v_time(time.unix(1700000000),
				.manual)!, 1_000_000)!
			defer {
				mc.destroy()
			}
			t_now := provenance.from_instant(mc.monotonic_now()!)!
			mc.advance(500 * time.millisecond)!
			t_future := provenance.from_instant(mc.monotonic_now()!)!
			pol := robotics.FreshnessPolicy{
				max_age:   1000 * time.millisecond
				usability: .valid_only
			}
			if _ := robotics.check_freshness(t_future, t_now, pol, quality.valid()) {
				ok = true
			} else {
				ok = false
				err_code = '${errors.code_of(err)}'
				category = errors.code_name(errors.category_of(err))
				errors.destroy_error(err)
			}
		}
		'core_clock_sync_locked' {
			mut mc := clock.new_manual_clock(clock.from_v_time(time.unix(1700000000),
				.manual)!, 1_000_000)!
			defer {
				mc.destroy()
			}
			clk := observe.manual_clock_ref(mc)!
			mut prov_state := DriftMockTimesyncProvider{
				sample_mono: 1_000_000
			}
			provider := timesync.TimesyncProviderRef{
				self:    &prov_state
				poll_fn: drift_mock_timesync_poll
				name:    'drift-ptp'
			}
			mut cs := robotics.new_clock_sync(timesync.SyncConfig{
				protocol:           .ptp_v2
				domain:             .tai_ptp
				max_uncertainty_ns: 1_000_000
				max_step_ns:        1_000_000
				max_holdover_ns:    10_000_000
				holdover_enter_ns:  5_000_000
				clock:              clk
			}, provider)!
			defer {
				cs.destroy()
			}
			mut b_ctx := bctx.background()
			st := cs.poll(mut b_ctx)!
			status = if st.quality == .locked { 'locked' } else { 'other' }
			bool_out = cs.is_locked_and_within(1_000_000)!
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

fn test_robotics_core_contract() ! {
	cases := [
		'no-physical-actuation-or-implicit-units',
		'transform-point-frame-and-unit-checked',
		'transform-point-rejects-frame-mismatch',
		'joint-state-preserves-absence-vs-zero',
		'joint-state-rejects-duplicate-names',
		'sensor-frame-copy-into-undersized-dst-atomic',
		'freshness-rejects-cross-domain',
		'freshness-rejects-stale-observation',
		'freshness-rejects-future-timestamp',
		'clock-sync-delegates-to-wire-timesync',
	]
	outcome := drift_v.run_drift_case(drift_v.RunOptions{
		contract: 'robotics-core'
		test:     'tools.drift.tests.robotics_core_drift_test#test_robotics_core_contract'
		cases:    cases
	}, fn (mut ctx drift_v.DriftContext) ! {
		for cid in ctx.cases {
			run_robotics_core_case(mut ctx, cid)!
		}
	})!
	assert outcome == 'passed'
}
