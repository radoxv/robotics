module main

import base.clock
import base.context as bctx
import base.errors
import codec.schema
import drift_v
import geometry.spatial
import kernels.units
import observations.provenance
import observations.quality
import os
import robotics
import robotics.replay
import simulation
import time
import x.json2

fn drift_replay_frame(sensor_id string, dom_id u64, obs_ns u64, seq u64, payload []u8) !robotics.SensorFrame {
	frame := spatial.new_frame_id('cam_front')!
	t := provenance.from_device_clock(dom_id, obs_ns)!
	return robotics.new_sensor_frame(robotics.SensorFrameSpec{
		sensor_id:         sensor_id
		frame:             frame
		source_id:         'dev.cam.01'
		observed_at:       t
		received_at:       t
		sequence:          seq
		quality:           quality.valid()
		unit:              units.unit_byte()
		max_payload_bytes: 512
	}, payload)
}

fn drift_replay_vclock_cfg() !simulation.VirtualClockConfig {
	wall := clock.from_v_time(time.unix(1700000000), .manual)!
	return simulation.VirtualClockConfig{
		initial_wall:     wall
		initial_mono_ns:  0
		max_advance_ns:   10_000_000_000
		wall_skew_policy: .forbid_wall_jumps
	}
}

fn run_robotics_replay_case(mut ctx drift_v.DriftContext, case_id string) ! {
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
		'replay_honest_predicate' {
			bool_out = replay.produces_physical_effects()
		}
		'replay_auth_roundtrip' {
			target_name := ctx.when_str(case_id, 'text_arg')!
			mut key := []u8{len: 32, cap: 32, init: u8(0x2a)}
			defer {
				unsafe { key.free() }
			}
			cfg := replay.RecordingConfig{
				recording_id:      'drift-rec-auth'
				schema_version:    schema.SchemaVersion{
					major: 1
					minor: 0
					patch: 0
				}
				clock_domain:      .external_device
				clock_domain_id:   7
				order:             .recorded_sequence
				auth_mode:         .hmac_sha256_authenticated
				max_frames:        16
				max_payload_bytes: 256
				max_journal_bytes: 32768
				durability:        .memory_only
				max_gap:           500 * time.millisecond
			}
			mut rec := replay.open_recording_memory(cfg, key)!
			defer {
				rec.destroy()
			}
			b_ctx := bctx.background()
			mut p1 := [u8(1), 2, 3]
			mut p2 := [u8(4), 5, 6]
			defer {
				unsafe {
					p1.free()
					p2.free()
				}
			}
			mut f1 := drift_replay_frame('frame-1', 7, 1_000_000_000, 1, p1)!
			defer {
				f1.destroy()
			}
			mut f2 := drift_replay_frame(target_name, 7, 2_000_000_000, 2, p2)!
			defer {
				f2.destroy()
			}
			_ = rec.append(&b_ctx, &f1)!
			_ = rec.append(&b_ctx, &f2)!
			mut cur := rec.open_cursor(0, drift_replay_vclock_cfg()!)!
			defer {
				cur.destroy()
			}
			mut o1, has1 := cur.next(&b_ctx, mut rec)!
			assert has1
			o1.destroy()
			mut o2, has2 := cur.next(&b_ctx, mut rec)!
			assert has2
			text_out = o2.sensor_id().clone()
			o2.destroy()
			mut o3, has3 := cur.next(&b_ctx, mut rec)!
			o3.destroy()
			assert !has3
			mut rep := cur.report()!
			defer {
				rep.destroy()
			}
			int_out = i64(rep.frames_replayed())
			int_sec = i64(cur.virtual_now_ns())
			bool_out = rep.is_authenticated()
			bool_sec = rep.is_digest_verified()
		}
		'replay_gap_reporting' {
			cfg := replay.RecordingConfig{
				recording_id:      'drift-rec-gap'
				schema_version:    schema.SchemaVersion{
					major: 1
					minor: 0
					patch: 0
				}
				clock_domain:      .external_device
				clock_domain_id:   7
				order:             .recorded_sequence
				auth_mode:         .unauthenticated_digest_only
				max_frames:        16
				max_payload_bytes: 256
				max_journal_bytes: 32768
				durability:        .memory_only
				max_gap:           500 * time.millisecond
			}
			mut rec := replay.open_recording_memory(cfg, []u8{})!
			defer {
				rec.destroy()
			}
			b_ctx := bctx.background()
			mut p := [u8(0x10), 0x20]
			defer {
				unsafe { p.free() }
			}
			mut f1 := drift_replay_frame('g1', 7, 1_000_000_000, 1, p)!
			defer {
				f1.destroy()
			}
			mut f2 := drift_replay_frame('g2', 7, 2_000_000_000, 3, p)!
			defer {
				f2.destroy()
			}
			_ = rec.append(&b_ctx, &f1)!
			_ = rec.append(&b_ctx, &f2)!
			mut cur := rec.open_cursor(0, drift_replay_vclock_cfg()!)!
			defer {
				cur.destroy()
			}
			mut o1, _ := cur.next(&b_ctx, mut rec)!
			o1.destroy()
			mut o2, _ := cur.next(&b_ctx, mut rec)!
			o2.destroy()
			mut rep := cur.report()!
			defer {
				rep.destroy()
			}
			int_out = i64(rep.sequence_gaps())
			int_sec = i64(rep.time_gaps())
		}
		'replay_hmac_tamper' {
			path := os.join_path(os.temp_dir(), 'drift_replay_hmac_${os.getpid()}.jrn')
			defer {
				os.rm(path) or {}
			}
			os.rm(path) or {}
			mut key1 := []u8{len: 32, cap: 32, init: u8(0x41)}
			mut key2 := []u8{len: 32, cap: 32, init: u8(0x42)}
			defer {
				unsafe {
					key1.free()
					key2.free()
				}
			}
			cfg := replay.RecordingConfig{
				recording_id:      'drift-hmac'
				schema_version:    schema.SchemaVersion{
					major: 1
					minor: 0
					patch: 0
				}
				clock_domain:      .external_device
				clock_domain_id:   7
				order:             .recorded_sequence
				auth_mode:         .hmac_sha256_authenticated
				max_frames:        8
				max_payload_bytes: 128
				max_journal_bytes: 32768
				durability:        .fsync_full
				max_gap:           500 * time.millisecond
			}
			b_ctx := bctx.background()
			mut p := [u8(0x01), 0x02]
			defer {
				unsafe { p.free() }
			}
			mut f1 := drift_replay_frame('h1', 7, 1_000_000, 1, p)!
			defer {
				f1.destroy()
			}
			mut r1 := replay.open_recording_file(path, cfg, key1)!
			_ = r1.append(&b_ctx, &f1)!
			r1.close()!
			r1.destroy()

			mut r2 := replay.open_recording_file(path, cfg, key2)!
			defer {
				r2.destroy()
			}
			mut cur := r2.open_cursor(0, drift_replay_vclock_cfg()!)!
			defer {
				cur.destroy()
			}
			if mut out, _ := cur.next(&b_ctx, mut r2) {
				out.destroy()
				ok = true
			} else {
				ok = false
				err_code = '${errors.code_of(err)}'
				category = errors.code_name(errors.category_of(err))
				errors.destroy_error(err)
			}
		}
		'replay_digest_corrupt' {
			path := os.join_path(os.temp_dir(), 'drift_replay_corrupt_${os.getpid()}.jrn')
			defer {
				os.rm(path) or {}
			}
			os.rm(path) or {}
			cfg := replay.RecordingConfig{
				recording_id:      'drift-corrupt'
				schema_version:    schema.SchemaVersion{
					major: 1
					minor: 0
					patch: 0
				}
				clock_domain:      .external_device
				clock_domain_id:   7
				order:             .recorded_sequence
				auth_mode:         .unauthenticated_digest_only
				max_frames:        8
				max_payload_bytes: 128
				max_journal_bytes: 32768
				durability:        .fsync_full
				max_gap:           500 * time.millisecond
			}
			b_ctx := bctx.background()
			mut p := [u8(0x01), 0x02]
			defer {
				unsafe { p.free() }
			}
			mut f1 := drift_replay_frame('c1', 7, 1_000_000, 1, p)!
			defer {
				f1.destroy()
			}
			mut r1 := replay.open_recording_file(path, cfg, []u8{})!
			_ = r1.append(&b_ctx, &f1)!
			r1.close()!
			r1.destroy()

			mut raw := os.read_bytes(path)!
			defer {
				unsafe { raw.free() }
			}
			raw[raw.len - 8] = u8(raw[raw.len - 8] ^ 0xff)
			os.write_file_array(path, raw)!
			if mut r2 := replay.open_recording_file(path, cfg, []u8{}) {
				defer {
					r2.destroy()
				}
				mut cur := r2.open_cursor(0, drift_replay_vclock_cfg()!)!
				defer {
					cur.destroy()
				}
				if mut out, _ := cur.next(&b_ctx, mut r2) {
					out.destroy()
					ok = true
				} else {
					ok = false
					err_code = '${errors.code_of(err)}'
					category = errors.code_name(errors.category_of(err))
					errors.destroy_error(err)
				}
			} else {
				ok = false
				err_code = '${errors.code_of(err)}'
				category = errors.code_name(errors.category_of(err))
				errors.destroy_error(err)
			}
		}
		'replay_domain_mismatch' {
			cfg := replay.RecordingConfig{
				recording_id:      'drift-dom'
				schema_version:    schema.SchemaVersion{
					major: 1
					minor: 0
					patch: 0
				}
				clock_domain:      .external_device
				clock_domain_id:   7
				order:             .recorded_sequence
				auth_mode:         .unauthenticated_digest_only
				max_frames:        8
				max_payload_bytes: 128
				max_journal_bytes: 32768
				durability:        .memory_only
				max_gap:           500 * time.millisecond
			}
			mut rec := replay.open_recording_memory(cfg, []u8{})!
			defer {
				rec.destroy()
			}
			b_ctx := bctx.background()
			mut p := [u8(0x01)]
			defer {
				unsafe { p.free() }
			}
			mut f_bad := drift_replay_frame('bad', 99, 1_000_000, 1, p)!
			defer {
				f_bad.destroy()
			}
			if _ := rec.append(&b_ctx, &f_bad) {
				ok = true
			} else {
				ok = false
				err_code = '${errors.code_of(err)}'
				category = errors.code_name(errors.category_of(err))
				errors.destroy_error(err)
			}
		}
		'replay_order_violation' {
			cfg := replay.RecordingConfig{
				recording_id:      'drift-ord'
				schema_version:    schema.SchemaVersion{
					major: 1
					minor: 0
					patch: 0
				}
				clock_domain:      .external_device
				clock_domain_id:   7
				order:             .recorded_sequence
				auth_mode:         .unauthenticated_digest_only
				max_frames:        8
				max_payload_bytes: 128
				max_journal_bytes: 32768
				durability:        .memory_only
				max_gap:           500 * time.millisecond
			}
			mut rec := replay.open_recording_memory(cfg, []u8{})!
			defer {
				rec.destroy()
			}
			b_ctx := bctx.background()
			mut p := [u8(0x01)]
			defer {
				unsafe { p.free() }
			}
			mut f1 := drift_replay_frame('f1', 7, 1_000_000, 10, p)!
			defer {
				f1.destroy()
			}
			_ = rec.append(&b_ctx, &f1)!
			mut f2 := drift_replay_frame('f2', 7, 2_000_000, 5, p)!
			defer {
				f2.destroy()
			}
			if _ := rec.append(&b_ctx, &f2) {
				ok = true
			} else {
				ok = false
				err_code = '${errors.code_of(err)}'
				category = errors.code_name(errors.category_of(err))
				errors.destroy_error(err)
			}
		}
		'replay_short_auth_key' {
			cfg := replay.RecordingConfig{
				recording_id:      'drift-short'
				schema_version:    schema.SchemaVersion{
					major: 1
					minor: 0
					patch: 0
				}
				clock_domain:      .external_device
				clock_domain_id:   7
				order:             .recorded_sequence
				auth_mode:         .hmac_sha256_authenticated
				max_frames:        8
				max_payload_bytes: 128
				max_journal_bytes: 32768
				durability:        .memory_only
				max_gap:           500 * time.millisecond
			}
			mut short_k := []u8{len: 8, cap: 8, init: u8(1)}
			defer {
				unsafe { short_k.free() }
			}
			if mut r := replay.open_recording_memory(cfg, short_k) {
				r.destroy()
				ok = true
			} else {
				ok = false
				err_code = '${errors.code_of(err)}'
				category = errors.code_name(errors.category_of(err))
				errors.destroy_error(err)
			}
		}
		'replay_append_closed' {
			cfg := replay.RecordingConfig{
				recording_id:      'drift-closed'
				schema_version:    schema.SchemaVersion{
					major: 1
					minor: 0
					patch: 0
				}
				clock_domain:      .external_device
				clock_domain_id:   7
				order:             .recorded_sequence
				auth_mode:         .unauthenticated_digest_only
				max_frames:        8
				max_payload_bytes: 128
				max_journal_bytes: 32768
				durability:        .memory_only
				max_gap:           500 * time.millisecond
			}
			mut rec := replay.open_recording_memory(cfg, []u8{})!
			defer {
				rec.destroy()
			}
			rec.close()!
			b_ctx := bctx.background()
			mut p := [u8(0x01)]
			defer {
				unsafe { p.free() }
			}
			mut f1 := drift_replay_frame('f1', 7, 1_000_000, 1, p)!
			defer {
				f1.destroy()
			}
			if _ := rec.append(&b_ctx, &f1) {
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

fn test_robotics_replay_contract() ! {
	cases := [
		'honest-no-physical-effects-predicate',
		'authenticated-recording-roundtrip-and-eof',
		'cursor-reports-time-and-sequence-gaps',
		'hmac-tamper-fails-closed-not-eof',
		'digest-only-corruption-fails-closed',
		'reject-clock-domain-mismatch-on-append',
		'reject-order-violation-on-append',
		'reject-short-auth-key-for-hmac-mode',
		'reject-append-after-close',
	]
	outcome := drift_v.run_drift_case(drift_v.RunOptions{
		contract: 'robotics-replay'
		test:     'tools.drift.tests.robotics_replay_drift_test#test_robotics_replay_contract'
		cases:    cases
	}, fn (mut ctx drift_v.DriftContext) ! {
		for cid in ctx.cases {
			run_robotics_replay_case(mut ctx, cid)!
		}
	})!
	assert outcome == 'passed'
}
