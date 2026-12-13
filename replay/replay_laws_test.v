module replay

import base.clock
import base.context as bctx
import base.errors
import codec.schema
import geometry.spatial
import inspect
import kernels.units
import observations.provenance
import observations.quality
import os
import robotics
import simulation
import time

fn law_make_frame(seq u64, obs_ns u64, seed u64) !robotics.SensorFrame {
	frame := spatial.new_frame_id('lidar')!
	t := provenance.from_device_clock(11, obs_ns)!
	mut payload := []u8{len: 16, cap: 16}
	unsafe { payload.flags.set(.noslices) }
	defer {
		unsafe { payload.free() }
	}
	for i := 0; i < 16; i++ {
		payload[i] = u8((seed + u64(i) * 17 + seq * 31) & 0xff)
	}
	sid := 'lidar-${seq}'
	defer {
		unsafe { sid.free() }
	}
	return robotics.new_sensor_frame(robotics.SensorFrameSpec{
		sensor_id:         sid
		frame:             frame
		source_id:         'dev.lidar.01'
		observed_at:       t
		received_at:       t
		sequence:          seq
		quality:           quality.valid()
		unit:              units.unit_meter()
		max_payload_bytes: 256
	}, payload)
}

fn check_law_cursor_roundtrip(ctx &bctx.Context, mut rec Recording, wall clock.Timestamp, expected_digests []inspect.Digest) ! {
	mut cur := rec.open_cursor(0, simulation.VirtualClockConfig{
		initial_wall:     wall
		initial_mono_ns:  0
		max_advance_ns:   10_000_000_000
		wall_skew_policy: .forbid_wall_jumps
	})!

	// Appending after open_cursor must not change snapshot_len
	mut extra := &robotics.SensorFrame{}
	unsafe {
		*extra = law_make_frame(u64(expected_digests.len + 1), u64(expected_digests.len + 1) * 100_000_000,
			u64(42))!
	}
	_ = rec.append(ctx, extra)!
	extra.destroy()
	unsafe { free(extra) }

	mut count := 0
	for {
		mut f, has := cur.next(ctx, mut rec)!
		if !has {
			f.destroy()
			break
		}
		assert f.sequence() == u64(count + 1)
		assert f.payload_digest().equal(expected_digests[count])
		assert cur.virtual_now_ns() == u64(count + 1) * 100_000_000
		f.destroy()
		count++
	}
	assert count == expected_digests.len
	cur.destroy()
}

fn check_law_tamper_cursor(ctx &bctx.Context, mut rec_bad Recording, wall clock.Timestamp) ! {
	mut cur := rec_bad.open_cursor(0, simulation.VirtualClockConfig{
		initial_wall:     wall
		initial_mono_ns:  0
		max_advance_ns:   10_000_000_000
		wall_skew_policy: .forbid_wall_jumps
	})!
	if mut out, _ := cur.next(ctx, mut rec_bad) {
		out.destroy()
		assert false, 'tampered HMAC must fail closed'
	} else {
		assert errors.code_of(err) == err_auth_failed
		errors.destroy_error(err)
	}
	assert cur.position() == 0
	assert cur.virtual_now_ns() == 0
	cur.destroy()
}

fn test_law_authenticated_roundtrip_and_zero_effects() ! {
	assert !produces_physical_effects()

	mut key := []u8{len: 32, cap: 32}
	unsafe { key.flags.set(.noslices) }
	defer {
		unsafe { key.free() }
	}
	for i := 0; i < 32; i++ {
		key[i] = u8(0x55 ^ i)
	}
	cfg := RecordingConfig{
		recording_id:      'law-rec'
		schema_version:    schema.SchemaVersion{
			major: 1
			minor: 0
			patch: 0
		}
		clock_domain:      .external_device
		clock_domain_id:   11
		order:             .recorded_sequence
		auth_mode:         .hmac_sha256_authenticated
		max_frames:        32
		max_payload_bytes: 256
		max_journal_bytes: 65536
		durability:        .memory_only
		max_gap:           500 * time.millisecond
	}
	mut rec := &Recording{}
	unsafe {
		*rec = open_recording_memory(cfg, key)!
	}
	defer {
		rec.destroy()
		unsafe { free(rec) }
	}
	mut ctx := &bctx.Context{}
	unsafe {
		*ctx = bctx.background()
	}
	defer {
		unsafe { free(ctx) }
	}

	n := 8
	mut expected_digests := []inspect.Digest{cap: n}
	unsafe { expected_digests.flags.set(.noslices) }
	defer {
		unsafe { expected_digests.free() }
	}
	for i := 0; i < n; i++ {
		mut sf := &robotics.SensorFrame{}
		unsafe {
			*sf = law_make_frame(u64(i + 1), u64(i + 1) * 100_000_000, u64(42))!
		}
		expected_digests << sf.payload_digest()
		_ = rec.append(ctx, sf)!
		sf.destroy()
		unsafe { free(sf) }
	}

	wall := clock.from_v_time(time.unix(1700000000), .manual)!
	check_law_cursor_roundtrip(ctx, mut rec, wall, expected_digests)!
}

fn make_law_temp_journal_path(prefix string) string {
	td := os.temp_dir()
	path := '${td}${os.path_separator}${prefix}_${os.getpid()}.jrn'
	unsafe { td.free() }
	return path
}

fn test_law_hmac_tamper_never_advances_or_returns_eof() ! {
	path := make_law_temp_journal_path('robotics_replay_law')
	defer {
		if os.exists(path) {
			os.rm(path) or { errors.destroy_error(err) }
		}
		unsafe { path.free() }
	}
	if os.exists(path) {
		os.rm(path) or { errors.destroy_error(err) }
	}

	mut key := []u8{len: 32, cap: 32, init: u8(0x3c)}
	mut wrong_key := []u8{len: 32, cap: 32, init: u8(0x3d)}
	defer {
		unsafe {
			key.free()
			wrong_key.free()
		}
	}
	cfg := RecordingConfig{
		recording_id:      'law-tamper'
		schema_version:    schema.SchemaVersion{
			major: 1
			minor: 0
			patch: 0
		}
		clock_domain:      .external_device
		clock_domain_id:   11
		order:             .recorded_sequence
		auth_mode:         .hmac_sha256_authenticated
		max_frames:        8
		max_payload_bytes: 256
		max_journal_bytes: 32768
		durability:        .fsync_full
		max_gap:           500 * time.millisecond
	}
	mut ctx := &bctx.Context{}
	unsafe {
		*ctx = bctx.background()
	}
	defer {
		unsafe { free(ctx) }
	}
	mut rec := open_recording_file(path, cfg, key)!
	mut sf := &robotics.SensorFrame{}
	unsafe {
		*sf = law_make_frame(1, 500_000_000, 99)!
	}
	_ = rec.append(ctx, sf)!
	sf.destroy()
	unsafe { free(sf) }
	rec.close()!
	rec.destroy()

	mut rec_bad := &Recording{}
	unsafe {
		*rec_bad = open_recording_file(path, cfg, wrong_key)!
	}
	defer {
		rec_bad.destroy()
		unsafe { free(rec_bad) }
	}
	wall := clock.from_v_time(time.unix(1700000000), .manual)!
	check_law_tamper_cursor(ctx, mut rec_bad, wall)!
}
