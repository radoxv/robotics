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

fn law_compare_seek_with_seq(ctx &bctx.Context, mut rec Recording, idx &ReplayTimeIndex, vc_cfg simulation.VirtualClockConfig, target_ns u64) ! {
	mut seq_cur := rec.open_cursor(0, vc_cfg)!
	defer {
		seq_cur.destroy()
	}
	mut expected_pos := 0
	mut seq_has := false
	mut seq_first := robotics.SensorFrame{}
	defer {
		seq_first.destroy()
	}
	for {
		p := seq_cur.position()
		mut sf, got := seq_cur.next(ctx, mut rec)!
		if !got {
			sf.destroy()
			expected_pos = p
			break
		}
		if (sf.observed_at().monotonic_ns() or { u64(0) }) >= target_ns {
			expected_pos = p
			seq_has = true
			seq_first = sf
			break
		}
		sf.destroy()
	}

	mut seek_cur := rec.seek_time(ctx, idx, target_ns)!
	defer {
		seek_cur.destroy()
	}
	assert seek_cur.position() == expected_pos
	if seq_has {
		mut sf, got := seek_cur.next(ctx, mut rec)!
		defer {
			sf.destroy()
		}
		assert got
		assert sf.sequence() == seq_first.sequence()
		assert sf.payload_digest().equal(seq_first.payload_digest())
		assert seek_cur.virtual_now_ns() == seq_cur.virtual_now_ns()
		for {
			mut rf, rg := seq_cur.next(ctx, mut rec)!
			mut gf, gg := seek_cur.next(ctx, mut rec)!
			assert gg == rg
			if !rg {
				rf.destroy()
				gf.destroy()
				break
			}
			assert gf.sequence() == rf.sequence()
			assert gf.payload_digest().equal(rf.payload_digest())
			assert seek_cur.virtual_now_ns() == seq_cur.virtual_now_ns()
			rf.destroy()
			gf.destroy()
		}
	} else {
		assert seek_cur.virtual_now_ns() == seq_cur.virtual_now_ns()
		mut eof_f, eof_g := seek_cur.next(ctx, mut rec)!
		eof_f.destroy()
		assert !eof_g
	}
	mut rep_seq := seq_cur.report()!
	defer {
		rep_seq.destroy()
	}
	mut rep_seek := seek_cur.report()!
	defer {
		rep_seek.destroy()
	}
	assert rep_seek.frames_replayed() == rep_seq.frames_replayed()
	assert rep_seek.sequence_gaps() == rep_seq.sequence_gaps()
	assert rep_seek.time_gaps() == rep_seq.time_gaps()
	assert rep_seek.max_gap_ns() == rep_seq.max_gap_ns()
	assert rep_seek.divergences() == rep_seq.divergences()
	assert rep_seek.is_authenticated() == rep_seq.is_authenticated()
	assert rep_seek.is_digest_verified() == rep_seq.is_digest_verified()
	assert rep_seek.recording_digest().equal(rep_seq.recording_digest())
}

fn test_law_time_index_seek_parity_with_sequential_replay() ! {
	assert !produces_physical_effects()
	mut key := []u8{len: 32, cap: 32, init: u8(0x61)}
	defer {
		unsafe { key.free() }
	}
	cfg := RecordingConfig{
		recording_id:      'law-tidx'
		schema_version:    schema.SchemaVersion{
			major: 1
			minor: 0
			patch: 0
		}
		clock_domain:      .external_device
		clock_domain_id:   11
		order:             .observed_time_monotonic
		auth_mode:         .hmac_sha256_authenticated
		max_frames:        64
		max_payload_bytes: 256
		max_journal_bytes: 65536
		durability:        .memory_only
		max_gap:           250 * time.millisecond
	}
	mut rec := open_recording_memory(cfg, key)!
	defer {
		rec.destroy()
	}
	ctx := bctx.background()
	mut rng := u64(0x243f6a8885a308d3)
	mut cur_ns := u64(100_000_000)
	mut cur_seq := u64(1)
	for i := 0; i < 24; i++ {
		rng = rng * u64(6364136223846793005) + u64(1442695040888963407)
		// Mix zero-delta duplicate timestamps, normal steps, and time/sequence gaps.
		step_kind := int((rng >> 32) % u64(4))
		if i > 0 {
			if step_kind == 1 {
				cur_ns += u64(100_000_000)
			} else if step_kind == 2 {
				cur_ns += u64(400_000_000)
			} else if step_kind == 3 {
				cur_ns += u64(50_000_000)
				cur_seq += 2
			}
			cur_seq++
		}
		mut sf := &robotics.SensorFrame{}
		unsafe {
			*sf = law_make_frame(cur_seq, cur_ns, rng)!
		}
		_ = rec.append(&ctx, sf)!
		sf.destroy()
		unsafe { free(sf) }
	}
	wall := clock.from_v_time(time.unix(1700000000), .manual)!
	vc_cfg := simulation.VirtualClockConfig{
		initial_wall:     wall
		initial_mono_ns:  0
		max_advance_ns:   1_000_000_000
		wall_skew_policy: .forbid_wall_jumps
	}
	mut idx := rec.build_time_index(&ctx, TimeIndexConfig{
		stride:          5
		max_checkpoints: 16
	}, vc_cfg)!
	defer {
		idx.destroy()
	}
	need := idx.encoded_size()
	mut wire := []u8{len: need, cap: need}
	unsafe { wire.flags.set(.noslices) }
	defer {
		unsafe { wire.free() }
	}
	_ = idx.encode_into(mut wire)!
	mut dec := decode_time_index(wire, 16)!
	defer {
		dec.destroy()
	}
	rec.verify_time_index(&dec)!
	mut probes := [u64(0), u64(100_000_000), u64(350_000_000), u64(800_000_000), cur_ns, cur_ns + 1]
	defer {
		unsafe { probes.free() }
	}
	for tgt in probes {
		law_compare_seek_with_seq(&ctx, mut rec, &dec, vc_cfg, tgt)!
	}
}
