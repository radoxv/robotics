module replay

import base.clock
import base.context as bctx
import base.errors
import codec
import codec.schema
import geometry.spatial
import inspect
import kernels.units
import observations.provenance
import observations.quality
import os
import robotics
import simulation
import storage.journal
import time

fn make_test_auth_key() []u8 {
	mut k := []u8{len: 32, cap: 32}
	unsafe { k.flags.set(.noslices) }
	for i := 0; i < 32; i++ {
		k[i] = u8(0xa0 + i)
	}
	return k
}

fn make_test_vclock_cfg(initial_mono u64) !simulation.VirtualClockConfig {
	wall := clock.from_v_time(time.unix(1700000000), .manual)!
	return simulation.VirtualClockConfig{
		initial_wall:     wall
		initial_mono_ns:  initial_mono
		max_advance_ns:   10_000_000_000
		wall_skew_policy: .forbid_wall_jumps
	}
}

fn make_test_frame(sensor_id string, dom_id u64, obs_ns u64, seq u64, payload []u8) !robotics.SensorFrame {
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
		max_payload_bytes: 1024
	}, payload)
}

fn test_replay_honest_predicate_and_config() ! {
	assert !produces_physical_effects()

	zero_cfg := RecordingConfig{}
	if _ := zero_cfg.validate() {
		assert false, 'zero RecordingConfig must fail'
	} else {
		assert errors.code_of(err) == err_invalid_config
		errors.destroy_error(err)
	}

	cfg := RecordingConfig{
		recording_id:      'rec-01'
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
	mut short_key := []u8{len: 16, cap: 16, init: u8(1)}
	defer {
		unsafe { short_key.free() }
	}
	if mut r := open_recording_memory(cfg, short_key) {
		r.destroy()
		assert false, 'short auth key must fail'
	} else {
		assert errors.code_of(err) == err_invalid_config
		errors.destroy_error(err)
	}
}

fn check_replay_cursor_roundtrip(ctx &bctx.Context, mut rec Recording, vc_cfg simulation.VirtualClockConfig, f1 &robotics.SensorFrame, f2 &robotics.SensorFrame) ! {
	mut cur := rec.open_cursor(0, vc_cfg)!
	mut out1, ok1 := cur.next(ctx, mut rec)!
	assert ok1
	assert out1.sensor_id() == 'frame-1'
	assert out1.payload_digest().equal(f1.payload_digest())
	out1.destroy()

	mut out2, ok2 := cur.next(ctx, mut rec)!
	assert ok2
	assert out2.sensor_id() == 'frame-2'
	assert out2.payload_digest().equal(f2.payload_digest())
	assert cur.virtual_now_ns() == 2_000_000_000
	out2.destroy()

	mut eof_f, ok3 := cur.next(ctx, mut rec)!
	eof_f.destroy()
	assert !ok3

	mut rep := cur.report()!
	assert rep.is_valid()
	assert rep.frames_replayed() == 2
	assert rep.sequence_gaps() == 1
	assert rep.time_gaps() == 1
	assert rep.max_gap_ns() == 1_000_000_000
	assert rep.is_authenticated()
	assert rep.is_digest_verified()
	assert rep.recording_digest().equal(rec.digest())
	rep.destroy()
	cur.destroy()
}

fn check_replay_tamper_cursor(ctx &bctx.Context, mut rec2 Recording, vc_cfg simulation.VirtualClockConfig) ! {
	mut cur2 := rec2.open_cursor(0, vc_cfg)!
	if mut out, _ := cur2.next(ctx, mut rec2) {
		out.destroy()
		assert false, 'tampered/wrong auth key must fail'
	} else {
		assert errors.code_of(err) == err_auth_failed
		errors.destroy_error(err)
	}
	assert cur2.position() == 0
	cur2.destroy()
}

fn test_replay_authenticated_roundtrip_and_gaps() ! {
	cfg := RecordingConfig{
		recording_id:      'rec-auth'
		schema_version:    schema.SchemaVersion{
			major: 1
			minor: 0
			patch: 0
		}
		clock_domain:      .external_device
		clock_domain_id:   9
		order:             .recorded_sequence
		auth_mode:         .hmac_sha256_authenticated
		max_frames:        16
		max_payload_bytes: 256
		max_journal_bytes: 32768
		durability:        .memory_only
		max_gap:           500 * time.millisecond
	}
	mut key := make_test_auth_key()
	defer {
		unsafe { key.free() }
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

	mut p1 := [u8(1), 2, 3, 4]
	mut p2 := [u8(5), 6, 7, 8]
	defer {
		unsafe {
			p1.free()
			p2.free()
		}
	}
	mut f1 := &robotics.SensorFrame{}
	unsafe {
		*f1 = make_test_frame('frame-1', 9, 1_000_000_000, 1, p1)!
	}
	defer {
		f1.destroy()
		unsafe { free(f1) }
	}
	mut f2 := &robotics.SensorFrame{}
	unsafe {
		*f2 = make_test_frame('frame-2', 9, 2_000_000_000, 3, p2)!
	}
	defer {
		f2.destroy()
		unsafe { free(f2) }
	}

	_ = rec.append(ctx, f1)!
	_ = rec.append(ctx, f2)!
	assert rec.len() == 2

	vc_cfg := make_test_vclock_cfg(0)!
	check_replay_cursor_roundtrip(ctx, mut rec, vc_cfg, f1, f2)!
}

fn test_replay_domain_order_limit_and_close() ! {
	cfg := RecordingConfig{
		recording_id:      'rec-errors'
		schema_version:    schema.SchemaVersion{
			major: 1
			minor: 0
			patch: 0
		}
		clock_domain:      .external_device
		clock_domain_id:   5
		order:             .recorded_sequence
		auth_mode:         .unauthenticated_digest_only
		max_frames:        2
		max_payload_bytes: 8
		max_journal_bytes: 32768
		durability:        .memory_only
		max_gap:           500 * time.millisecond
	}
	mut rec := &Recording{}
	unsafe {
		*rec = open_recording_memory(cfg, []u8{})!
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
	mut p := [u8(0xaa), 0xbb]
	defer {
		unsafe { p.free() }
	}

	mut f_bad_dom := &robotics.SensorFrame{}
	unsafe {
		*f_bad_dom = make_test_frame('bad-dom', 99, 1_000_000, 1, p)!
	}
	defer {
		f_bad_dom.destroy()
		unsafe { free(f_bad_dom) }
	}
	if _ := rec.append(ctx, f_bad_dom) {
		assert false, 'domain mismatch must fail'
	} else {
		assert errors.code_of(err) == err_clock_domain_mismatch
		errors.destroy_error(err)
	}

	mut f1 := &robotics.SensorFrame{}
	unsafe {
		*f1 = make_test_frame('f1', 5, 1_000_000, 10, p)!
	}
	defer {
		f1.destroy()
		unsafe { free(f1) }
	}
	_ = rec.append(ctx, f1)!

	mut f_bad_ord := &robotics.SensorFrame{}
	unsafe {
		*f_bad_ord = make_test_frame('f0', 5, 2_000_000, 5, p)!
	}
	defer {
		f_bad_ord.destroy()
		unsafe { free(f_bad_ord) }
	}
	if _ := rec.append(ctx, f_bad_ord) {
		assert false, 'order violation must fail'
	} else {
		assert errors.code_of(err) == err_order_violation
		errors.destroy_error(err)
	}

	rec.close()!
	mut f2 := &robotics.SensorFrame{}
	unsafe {
		*f2 = make_test_frame('f2', 5, 2_000_000, 11, p)!
	}
	defer {
		f2.destroy()
		unsafe { free(f2) }
	}
	if _ := rec.append(ctx, f2) {
		assert false, 'append after close must fail'
	} else {
		assert errors.code_of(err) == err_closed
		errors.destroy_error(err)
	}
}

fn make_test_temp_journal_path(prefix string) string {
	td := os.temp_dir()
	path := '${td}${os.path_separator}${prefix}_${os.getpid()}.jrn'
	unsafe { td.free() }
	return path
}

fn test_replay_file_tamper_and_corrupt_detection() ! {
	path := make_test_temp_journal_path('robotics_replay_test')
	defer {
		if os.exists(path) {
			os.rm(path) or { errors.destroy_error(err) }
		}
		unsafe { path.free() }
	}
	if os.exists(path) {
		os.rm(path) or { errors.destroy_error(err) }
	}

	cfg := RecordingConfig{
		recording_id:      'rec-file'
		schema_version:    schema.SchemaVersion{
			major: 1
			minor: 0
			patch: 0
		}
		clock_domain:      .external_device
		clock_domain_id:   3
		order:             .recorded_sequence
		auth_mode:         .hmac_sha256_authenticated
		max_frames:        8
		max_payload_bytes: 64
		max_journal_bytes: 32768
		durability:        .fsync_full
		max_gap:           500 * time.millisecond
	}
	mut key1 := make_test_auth_key()
	mut key2 := make_test_auth_key()
	key2[0] = u8(key2[0] ^ 0x01)
	defer {
		unsafe {
			key1.free()
			key2.free()
		}
	}
	mut ctx := &bctx.Context{}
	unsafe {
		*ctx = bctx.background()
	}
	defer {
		unsafe { free(ctx) }
	}
	mut p := [u8(0x11), 0x22, 0x33]
	defer {
		unsafe { p.free() }
	}
	mut f1 := &robotics.SensorFrame{}
	unsafe {
		*f1 = make_test_frame('file-1', 3, 1_000_000, 1, p)!
	}
	defer {
		f1.destroy()
		unsafe { free(f1) }
	}

	mut rec1 := open_recording_file(path, cfg, key1)!
	_ = rec1.append(ctx, f1)!
	rec1.sync()!
	rec1.close()!
	rec1.destroy()

	// Wrong auth key triggers err_auth_failed without advancing cursor
	mut rec2 := open_recording_file(path, cfg, key2)!
	vc_cfg := make_test_vclock_cfg(0)!
	check_replay_tamper_cursor(ctx, mut rec2, vc_cfg)!
	rec2.destroy()

	// Corrupting file bytes triggers err_corrupt_recording
	mut raw := os.read_bytes(path)!
	defer {
		unsafe { raw.free() }
	}
	raw[raw.len - 10] = u8(raw[raw.len - 10] ^ 0xff)
	os.write_file_array(path, raw)!
	if mut rec3 := open_recording_file(path, cfg, key1) {
		mut cur3 := &ReplayCursor{}
		unsafe {
			*cur3 = rec3.open_cursor(0, vc_cfg)!
		}
		if mut out, _ := cur3.next(ctx, mut rec3) {
			out.destroy()
			assert false, 'corrupt file must fail'
		} else {
			assert errors.code_of(err) == err_corrupt_recording
			errors.destroy_error(err)
		}
		cur3.destroy()
		unsafe { free(cur3) }
		rec3.destroy()
	} else {
		assert errors.code_of(err) == err_corrupt_recording
		errors.destroy_error(err)
	}
}

fn test_replay_digest_only_auth_and_timestamps_and_hmac_splice() ! {
	// 1. Digest-only replay reports is_authenticated() == false and is_digest_verified() == true,
	//    and preserves observed_at != received_at with correlated wall timestamp.
	cfg_dig := RecordingConfig{
		recording_id:      'rec-dig'
		schema_version:    schema.SchemaVersion{
			major: 1
			minor: 0
			patch: 0
		}
		clock_domain:      .external_device
		clock_domain_id:   11
		order:             .observed_time_monotonic
		auth_mode:         .unauthenticated_digest_only
		max_frames:        8
		max_payload_bytes: 64
		max_journal_bytes: 32768
		durability:        .memory_only
		max_gap:           500 * time.millisecond
	}
	mut rec_dig := open_recording_memory(cfg_dig, []u8{})!
	defer {
		rec_dig.destroy()
	}
	ctx := bctx.background()
	frame_id := spatial.new_frame_id('imu')!
	w_obs := clock.new_timestamp(1700000100, 123_000_000, 0, .utc_z, 9, .manual)!
	w_recv := clock.new_timestamp(1700000100, 145_000_000, 0, .utc_z, 9, .manual)!
	obs_t := provenance.from_device_clock_with_wall(11, 5_000_000, w_obs)!
	recv_t := provenance.from_device_clock_with_wall(11, 27_000_000, w_recv)!
	mut p := [u8(0x42), 0x43]
	defer {
		unsafe { p.free() }
	}
	mut sf := robotics.new_sensor_frame(robotics.SensorFrameSpec{
		sensor_id:         'imu-0'
		frame:             frame_id
		source_id:         'dev.imu.01'
		observed_at:       obs_t
		received_at:       recv_t
		sequence:          1
		quality:           quality.valid()
		unit:              units.unit_byte()
		max_payload_bytes: 64
	}, p)!
	defer {
		sf.destroy()
	}
	_ = rec_dig.append(&ctx, &sf)!

	mut cur := rec_dig.open_cursor(0, make_test_vclock_cfg(0)!)!
	defer {
		cur.destroy()
	}
	mut out, ok := cur.next(&ctx, mut rec_dig)!
	assert ok
	assert out.observed_at().compare_in_domain(obs_t)! == 0
	assert out.received_at().compare_in_domain(recv_t)! == 0
	out_obs_w := out.observed_at().wall() or {
		assert false, 'missing observed_at wall'
		clock.Timestamp{}
	}
	out_recv_w := out.received_at().wall() or {
		assert false, 'missing received_at wall'
		clock.Timestamp{}
	}
	assert out_obs_w.unix_seconds() == 1700000100 && out_obs_w.nanoseconds() == 123_000_000
	assert out_recv_w.unix_seconds() == 1700000100 && out_recv_w.nanoseconds() == 145_000_000
	out.destroy()

	mut rep := cur.report()!
	defer {
		rep.destroy()
	}
	assert !rep.is_authenticated()
	assert rep.is_digest_verified()

	// 2. File reopen with .wall_utc continues enforcing monotonic time order on subsequent appends.
	wpath := make_test_temp_journal_path('robotics_replay_wall')
	defer {
		if os.exists(wpath) {
			os.rm(wpath) or { errors.destroy_error(err) }
		}
		unsafe { wpath.free() }
	}
	if os.exists(wpath) {
		os.rm(wpath) or { errors.destroy_error(err) }
	}
	cfg_wall := RecordingConfig{
		recording_id:      'rec-wall'
		schema_version:    schema.SchemaVersion{
			major: 1
			minor: 0
			patch: 0
		}
		clock_domain:      .wall_utc
		clock_domain_id:   0
		order:             .observed_time_monotonic
		auth_mode:         .unauthenticated_digest_only
		max_frames:        8
		max_payload_bytes: 64
		max_journal_bytes: 32768
		durability:        .fsync_full
		max_gap:           500 * time.millisecond
	}
	t_w1 := provenance.from_wall(clock.new_timestamp(1700000200, 0, 0, .utc_z, 9, .system_utc)!)!
	t_w0 := provenance.from_wall(clock.new_timestamp(1700000100, 0, 0, .utc_z, 9, .system_utc)!)!
	mut sf_w1 := robotics.new_sensor_frame(robotics.SensorFrameSpec{
		sensor_id:         'cam'
		frame:             frame_id
		source_id:         'dev.cam.01'
		observed_at:       t_w1
		received_at:       t_w1
		sequence:          1
		quality:           quality.valid()
		unit:              units.unit_byte()
		max_payload_bytes: 64
	}, p)!
	defer {
		sf_w1.destroy()
	}
	mut sf_w0 := robotics.new_sensor_frame(robotics.SensorFrameSpec{
		sensor_id:         'cam'
		frame:             frame_id
		source_id:         'dev.cam.01'
		observed_at:       t_w0
		received_at:       t_w0
		sequence:          2
		quality:           quality.valid()
		unit:              units.unit_byte()
		max_payload_bytes: 64
	}, p)!
	defer {
		sf_w0.destroy()
	}
	mut rec_w1 := open_recording_file(wpath, cfg_wall, []u8{})!
	_ = rec_w1.append(&ctx, &sf_w1)!
	rec_w1.sync()!
	rec_w1.close()!
	rec_w1.destroy()

	mut rec_w2 := open_recording_file(wpath, cfg_wall, []u8{})!
	defer {
		rec_w2.destroy()
	}
	if _ := rec_w2.append(&ctx, &sf_w0) {
		assert false, 'out-of-order wall_utc append after reopen must fail'
	} else {
		assert errors.code_of(err) == err_order_violation
		errors.destroy_error(err)
	}

	// 3. Record authenticated under rec-A fails HMAC when replayed under rec-B.
	mut key := make_test_auth_key()
	defer {
		unsafe { key.free() }
	}
	apath := make_test_temp_journal_path('robotics_replay_splice')
	defer {
		if os.exists(apath) {
			os.rm(apath) or { errors.destroy_error(err) }
		}
		unsafe { apath.free() }
	}
	if os.exists(apath) {
		os.rm(apath) or { errors.destroy_error(err) }
	}
	cfg_a := RecordingConfig{
		recording_id:      'rec-A'
		schema_version:    schema.SchemaVersion{
			major: 1
			minor: 0
			patch: 0
		}
		clock_domain:      .external_device
		clock_domain_id:   3
		order:             .recorded_sequence
		auth_mode:         .hmac_sha256_authenticated
		max_frames:        8
		max_payload_bytes: 64
		max_journal_bytes: 32768
		durability:        .fsync_full
		max_gap:           500 * time.millisecond
	}
	cfg_b := RecordingConfig{
		recording_id:      'rec-B'
		schema_version:    cfg_a.schema_version
		clock_domain:      cfg_a.clock_domain
		clock_domain_id:   cfg_a.clock_domain_id
		order:             cfg_a.order
		auth_mode:         cfg_a.auth_mode
		max_frames:        cfg_a.max_frames
		max_payload_bytes: cfg_a.max_payload_bytes
		max_journal_bytes: cfg_a.max_journal_bytes
		durability:        cfg_a.durability
		max_gap:           cfg_a.max_gap
	}
	mut sf_a := make_test_frame('splice-1', 3, 1_000_000, 1, p)!
	defer {
		sf_a.destroy()
	}
	mut rec_a := open_recording_file(apath, cfg_a, key)!
	_ = rec_a.append(&ctx, &sf_a)!
	rec_a.sync()!
	rec_a.close()!
	rec_a.destroy()

	mut rec_b := open_recording_file(apath, cfg_b, key)!
	defer {
		rec_b.destroy()
	}
	mut cur_b := rec_b.open_cursor(0, make_test_vclock_cfg(0)!)!
	defer {
		cur_b.destroy()
	}
	if mut out_b, _ := cur_b.next(&ctx, mut rec_b) {
		out_b.destroy()
		assert false, 'record authenticated under rec-A must fail under rec-B'
	} else {
		assert errors.code_of(err) == err_auth_failed
		errors.destroy_error(err)
	}
	assert cur_b.position() == 0
}

fn test_replay_monotonic_domain_coherence_overflow_gap_and_divergences() ! {
	// A1: Two consecutive frames from a .monotonic_manual recording share identical replayed
	// (domain, domain_id), and two independent cursors produce deterministic identical domain_id.
	mut mc := clock.new_manual_clock(clock.from_v_time(time.unix(1700000000), .manual)!,
		1_000_000)!
	defer {
		mc.destroy()
	}
	w1 := clock.new_timestamp(1700000000, 100_000_000, 60, .fixed_offset, 3, .manual)!
	t1 := provenance.from_instant_with_wall(mc.monotonic_now()!, w1)!
	mc.advance(200 * time.millisecond)!
	w2 := clock.new_timestamp(1700000000, 300_000_000, 60, .fixed_offset, 3, .manual)!
	t2 := provenance.from_instant_with_wall(mc.monotonic_now()!, w2)!

	frame_id := spatial.new_frame_id('cam_front')!
	pay := [u8(0xaa), 0xbb]
	defer {
		unsafe { pay.free() }
	}
	mut f1 := robotics.new_sensor_frame(robotics.SensorFrameSpec{
		sensor_id:         'mono-1'
		frame:             frame_id
		source_id:         'dev.cam'
		observed_at:       t1
		received_at:       t1
		sequence:          1
		quality:           quality.valid()
		unit:              units.unit_byte()
		max_payload_bytes: 64
	}, pay)!
	defer {
		f1.destroy()
	}
	mut f2 := robotics.new_sensor_frame(robotics.SensorFrameSpec{
		sensor_id:         'mono-2'
		frame:             frame_id
		source_id:         'dev.cam'
		observed_at:       t2
		received_at:       t2
		sequence:          2
		quality:           quality.valid()
		unit:              units.unit_byte()
		max_payload_bytes: 64
	}, pay)!
	defer {
		f2.destroy()
	}
	cfg_m := RecordingConfig{
		recording_id:      'rec-mono'
		schema_version:    schema.SchemaVersion{
			major: 1
		}
		clock_domain:      t1.domain()
		clock_domain_id:   t1.domain_id()
		order:             .observed_time_monotonic
		auth_mode:         .unauthenticated_digest_only
		max_frames:        8
		max_payload_bytes: 64
		max_journal_bytes: 32768
		durability:        .memory_only
		max_gap:           500 * time.millisecond
	}
	mut rec := open_recording_memory(cfg_m, []u8{})!
	defer {
		rec.destroy()
	}
	ctx := bctx.background()
	_ = rec.append(&ctx, &f1)!
	_ = rec.append(&ctx, &f2)!

	vc_cfg := make_test_vclock_cfg(0)!
	mut cur1 := rec.open_cursor(0, vc_cfg)!
	defer {
		cur1.destroy()
	}
	mut r1a, ok1a := cur1.next(&ctx, mut rec)!
	defer {
		r1a.destroy()
	}
	assert ok1a
	mut r1b, ok1b := cur1.next(&ctx, mut rec)!
	defer {
		r1b.destroy()
	}
	assert ok1b
	// Consecutive frames share identical domain & domain_id and preserve full wall metadata!
	assert r1a.observed_at().same_domain(r1b.observed_at())
	assert r1a.observed_at().compare_in_domain(r1b.observed_at())! < 0
	rw1 := r1a.observed_at().wall() or {
		assert false
		clock.Timestamp{}
	}
	assert rw1.offset_minutes() == 60 && rw1.offset_kind() == .fixed_offset
		&& rw1.frac_digits() == 3 && rw1.source() == .manual

	// Second independent replay yields identical domain & domain_id.
	mut cur2 := rec.open_cursor(0, vc_cfg)!
	defer {
		cur2.destroy()
	}
	mut r2a, ok2a := cur2.next(&ctx, mut rec)!
	defer {
		r2a.destroy()
	}
	assert ok2a
	assert r2a.observed_at().same_domain(r1a.observed_at())

	// A8: Overflow time gap (> max_i64 ns) increments time_gaps, and regressive timestamp under
	// .recorded_sequence increments divergences.
	cfg_a8 := RecordingConfig{
		recording_id:      'rec-a8'
		schema_version:    schema.SchemaVersion{
			major: 1
		}
		clock_domain:      .external_device
		clock_domain_id:   9
		order:             .recorded_sequence
		auth_mode:         .unauthenticated_digest_only
		max_frames:        8
		max_payload_bytes: 64
		max_journal_bytes: 32768
		durability:        .memory_only
		max_gap:           1 * time.second
	}
	mut rec_a8 := open_recording_memory(cfg_a8, []u8{})!
	defer {
		rec_a8.destroy()
	}
	mut fa := make_test_frame('a', 9, u64(100), 1, pay)!
	defer {
		fa.destroy()
	}
	mut fb := make_test_frame('b', 9, u64(max_i64) + u64(500), 2, pay)!
	defer {
		fb.destroy()
	}
	mut fc := make_test_frame('c', 9, u64(50), 3, pay)! // regressive timestamp
	defer {
		fc.destroy()
	}
	_ = rec_a8.append(&ctx, &fa)!
	_ = rec_a8.append(&ctx, &fb)!
	_ = rec_a8.append(&ctx, &fc)!
	vc_big := simulation.VirtualClockConfig{
		initial_wall:     clock.from_v_time(time.unix(1700000000), .manual)!
		initial_mono_ns:  u64(max_i64) + u64(500)
		max_advance_ns:   1_000_000
		wall_skew_policy: .forbid_wall_jumps
	}
	mut cur_a8 := rec_a8.open_cursor(0, vc_big)!
	defer {
		cur_a8.destroy()
	}
	for _ in 0 .. 3 {
		mut rf, got := cur_a8.next(&ctx, mut rec_a8)!
		assert got
		rf.destroy()
	}
	mut rep_a8 := cur_a8.report()!
	defer {
		rep_a8.destroy()
	}
	assert rep_a8.time_gaps() == 1
	assert rep_a8.max_gap_ns() == u64(max_i64) + u64(400)
	assert rep_a8.divergences() == 1

	// Generational instance_id strictly increases across create/destroy/create.
	mut r_gen1 := open_recording_memory(cfg_a8, []u8{})!
	id1 := r_gen1.state.instance_id
	r_gen1.destroy()
	mut r_gen2 := open_recording_memory(cfg_a8, []u8{})!
	id2 := r_gen2.state.instance_id
	r_gen2.destroy()
	assert id2 > id1

	// B2: external_device clock_domain_id with reserved bits 62..63 rejected fail-closed.
	cfg_hi := RecordingConfig{
		...cfg_a8
		clock_domain_id: replayed_monotonic_local_domain_id
	}
	if _ := cfg_hi.validate() {
		assert false, 'reserved high-bit external_device clock_domain_id must fail'
	} else {
		assert errors.code_of(err) == err_invalid_config
		errors.destroy_error(err)
	}

	// Adv #5: wall_utc delta > max_i64 (~300 years) computes exact u64 nanoseconds (not saturated max_u64).
	cfg_wgap := RecordingConfig{
		recording_id:      'rec-wgap'
		schema_version:    schema.SchemaVersion{
			major: 1
		}
		clock_domain:      .wall_utc
		clock_domain_id:   0
		order:             .recorded_sequence
		auth_mode:         .unauthenticated_digest_only
		max_frames:        4
		max_payload_bytes: 64
		max_journal_bytes: 32768
		durability:        .memory_only
		max_gap:           1 * time.second
	}
	mut rec_wg := open_recording_memory(cfg_wgap, []u8{})!
	defer {
		rec_wg.destroy()
	}
	sec_300y := i64(9_500_000_000) // ~301 years (> max_i64 ns ~9.22e9 s, < max_u64 ns ~1.84e10 s)
	tw_0 := provenance.from_wall(clock.new_timestamp(1_000_000_000, 250, 0, .utc_z, 9,
		.system_utc)!)!
	tw_1 := provenance.from_wall(clock.new_timestamp(1_000_000_000 + sec_300y, 750, 0,
		.utc_z, 9, .system_utc)!)!
	mut f_wg0 := robotics.new_sensor_frame(robotics.SensorFrameSpec{
		sensor_id:         'w0'
		frame:             frame_id
		source_id:         'dev.w'
		observed_at:       tw_0
		received_at:       tw_0
		sequence:          1
		quality:           quality.valid()
		unit:              units.unit_byte()
		max_payload_bytes: 64
	}, pay)!
	defer {
		f_wg0.destroy()
	}
	mut f_wg1 := robotics.new_sensor_frame(robotics.SensorFrameSpec{
		sensor_id:         'w1'
		frame:             frame_id
		source_id:         'dev.w'
		observed_at:       tw_1
		received_at:       tw_1
		sequence:          2
		quality:           quality.valid()
		unit:              units.unit_byte()
		max_payload_bytes: 64
	}, pay)!
	defer {
		f_wg1.destroy()
	}
	_ = rec_wg.append(&ctx, &f_wg0)!
	_ = rec_wg.append(&ctx, &f_wg1)!
	mut cur_wg := rec_wg.open_cursor(0, vc_cfg)!
	defer {
		cur_wg.destroy()
	}
	mut rw_0, ok_w0 := cur_wg.next(&ctx, mut rec_wg)!
	assert ok_w0
	rw_0.destroy()
	mut rw_1, ok_w1 := cur_wg.next(&ctx, mut rec_wg)!
	assert ok_w1
	rw_1.destroy()
	mut rep_wg := cur_wg.report()!
	defer {
		rep_wg.destroy()
	}
	assert rep_wg.time_gaps() == 1
	assert rep_wg.max_gap_ns() == u64(sec_300y) * u64(1_000_000_000) + u64(500)
}

fn build_rpf1_body(sensor_id string, frame_name string, source_id string, dom provenance.ClockDomain, dom_id u64, has_mono u8, mono_ns u64, has_wall u8, wall_sec i64, wall_nsec i32, q_status u8, q_reason u8, payload []u8) ![]u8 {
	cap_b := 256 + sensor_id.len + frame_name.len + source_id.len + payload.len
	mut out := []u8{len: cap_b, cap: cap_b}
	unsafe { out.flags.set(.noslices) }
	mut ok := false
	defer {
		if !ok {
			unsafe { out.free() }
		}
	}
	mut w := codec.new_writer_into(mut out, .little, replay_codec_limits(cap_b))!
	for b in replay_magic_v1 {
		w.write_u8(b)!
	}
	write_str_lp(mut w, sensor_id)!
	write_str_lp(mut w, frame_name)!
	write_str_lp(mut w, source_id)!
	// obs + recv in legacy RPF1 format (31 bytes each)
	for _ in 0 .. 2 {
		w.write_u8(u8(dom))!
		w.write_u64_le(dom_id)!
		w.write_u8(has_mono)!
		w.write_u64_le(mono_ns)!
		w.write_u8(has_wall)!
		w.write_i64(wall_sec)!
		w.write_i32(wall_nsec)!
	}
	w.write_u64_le(u64(1))! // sequence
	w.write_u8(q_status)!
	w.write_u8(q_reason)!
	w.write_u32_le(u32(0))!
	// unit: meter (length=1, scale=1.0, offset=0.0)
	w.write_u8(u8(1))!
	for _ in 0 .. 7 {
		w.write_u8(u8(0))!
	}
	w.write_f64(1.0)!
	w.write_f64(0.0)!
	dig := inspect.sha256_bytes(payload).bytes()
	for i := 0; i < 32; i++ {
		w.write_u8(dig[i])!
	}
	w.write_u32_le(u32(payload.len))!
	w.write_bytes(payload)!
	unsafe {
		out.len = w.written_len()
	}
	ok = true
	return out
}

fn test_replay_legacy_rpf1_high_bit_recovery_canonical_zeros_and_scan_validation() ! {
	ctx := bctx.background()
	pay := [u8(0xde), 0xad]
	defer {
		unsafe { pay.free() }
	}
	hi_id := u64(1) << 62

	// 1. Legacy RPF1 journal with high-bit external_device (1<<62) recovers & replays via
	//    open_legacy_rpf1_recording_bytes, and refuses new append() fail-closed.
	jpath := make_test_temp_journal_path('robotics_replay_rpf1_hi')
	defer {
		if os.exists(jpath) {
			os.rm(jpath) or { errors.destroy_error(err) }
		}
		unsafe { jpath.free() }
	}
	if os.exists(jpath) {
		os.rm(jpath) or { errors.destroy_error(err) }
	}
	cfg_hi := RecordingConfig{
		recording_id:      'rec-legacy-hi'
		schema_version:    schema.SchemaVersion{
			major: 1
		}
		clock_domain:      .external_device
		clock_domain_id:   hi_id
		order:             .recorded_sequence
		auth_mode:         .unauthenticated_digest_only
		max_frames:        8
		max_payload_bytes: 64
		max_journal_bytes: 32768
		durability:        .fsync_full
		max_gap:           1 * time.second
	}
	jcfg := replay_journal_config(cfg_hi)!
	mut body_ok := build_rpf1_body('cam-legacy', 'cam_front', 'dev.legacy', .external_device,
		hi_id, 1, 5000, 0, 0, 0, u8(quality.Status.valid), u8(quality.Reason.ok), pay)!
	defer {
		unsafe { body_ok.free() }
	}
	{
		mut jw := journal.open_file(jpath, jcfg)!
		defer {
			jw.destroy()
		}
		_ = jw.append(body_ok)!
		jw.sync()!
		jw.close()!
	}
	raw_bytes := os.read_bytes(jpath)!
	defer {
		unsafe { raw_bytes.free() }
	}

	mut rec_leg := open_legacy_rpf1_recording_bytes(raw_bytes, cfg_hi, []u8{})!
	defer {
		rec_leg.destroy()
	}
	assert rec_leg.len() == 1
	vc_cfg := make_test_vclock_cfg(0)!
	mut cur_leg := rec_leg.open_cursor(0, vc_cfg)!
	defer {
		cur_leg.destroy()
	}
	mut out_leg, got_leg := cur_leg.next(&ctx, mut rec_leg)!
	defer {
		out_leg.destroy()
	}
	assert got_leg
	assert out_leg.sensor_id() == 'cam-legacy'
	assert out_leg.observed_at().domain() == .external_device
	assert out_leg.observed_at().domain_id() == hi_id
	assert (out_leg.observed_at().monotonic_ns() or { u64(0) }) == 5000
	// Read-only legacy recording rejects append().
	if _ := rec_leg.append(&ctx, &out_leg) {
		assert false, 'append to legacy RPF1 high-bit recording must fail'
	} else {
		assert errors.code_of(err) == err_invalid_config
		errors.destroy_error(err)
	}

	// 2. RPF1 non-zero absent monotonic ticks and non-zero absent wall fields fail closed.
	mut body_bad_mono := build_rpf1_body('w', 'cam_front', 'dev.w', .wall_utc, 0, 0,
		u64(999), 1, 1700000000, 0, u8(quality.Status.valid), u8(quality.Reason.ok), pay)!
	defer {
		unsafe { body_bad_mono.free() }
	}
	if _ := decode_frame_raw(body_bad_mono) {
		assert false, 'RPF1 non-zero absent mono_ns must fail'
	} else {
		assert errors.code_of(err) == err_corrupt_recording
		errors.destroy_error(err)
	}
	mut body_bad_wall := build_rpf1_body('d', 'cam_front', 'dev.d', .external_device,
		7, 1, 1000, 0, 12345, 0, u8(quality.Status.valid), u8(quality.Reason.ok), pay)!
	defer {
		unsafe { body_bad_wall.free() }
	}
	if _ := decode_frame_raw(body_bad_wall) {
		assert false, 'RPF1 non-zero absent wall_sec must fail'
	} else {
		assert errors.code_of(err) == err_corrupt_recording
		errors.destroy_error(err)
	}

	// 3. scan_recovered_journal rejects corrupt quality (.valid + .comm_loss) and control-byte
	//    source_id upfront during open_recording_file (not deferred to cur.next()).
	cfg_low := RecordingConfig{
		...cfg_hi
		recording_id:    'rec-scan'
		clock_domain_id: 7
	}
	jcfg_low := replay_journal_config(cfg_low)!
	qpath := make_test_temp_journal_path('robotics_replay_bad_qual')
	spath := make_test_temp_journal_path('robotics_replay_bad_src')
	defer {
		if os.exists(qpath) {
			os.rm(qpath) or { errors.destroy_error(err) }
		}
		if os.exists(spath) {
			os.rm(spath) or { errors.destroy_error(err) }
		}
		unsafe {
			qpath.free()
			spath.free()
		}
	}
	mut body_bad_q := build_rpf1_body('c', 'cam_front', 'dev.ok', .external_device, 7,
		1, 1000, 0, 0, 0, u8(quality.Status.valid), u8(quality.Reason.comm_loss), pay)!
	defer {
		unsafe { body_bad_q.free() }
	}
	{
		mut jq := journal.open_file(qpath, jcfg_low)!
		defer {
			jq.destroy()
		}
		_ = jq.append(body_bad_q)!
		jq.sync()!
		jq.close()!
	}
	if mut bad_rq := open_recording_file(qpath, cfg_low, []u8{}) {
		bad_rq.destroy()
		assert false, 'corrupt quality must fail upfront in scan_recovered_journal'
	} else {
		assert errors.code_of(err) == err_corrupt_recording
		errors.destroy_error(err)
	}

	mut body_bad_src := build_rpf1_body('c', 'cam_front', 'dev\x01bad', .external_device,
		7, 1, 1000, 0, 0, 0, u8(quality.Status.valid), u8(quality.Reason.ok), pay)!
	defer {
		unsafe { body_bad_src.free() }
	}
	{
		mut js := journal.open_file(spath, jcfg_low)!
		defer {
			js.destroy()
		}
		_ = js.append(body_bad_src)!
		js.sync()!
		js.close()!
	}
	if mut bad_rs := open_recording_file(spath, cfg_low, []u8{}) {
		bad_rs.destroy()
		assert false, 'control-byte source_id must fail upfront in scan_recovered_journal'
	} else {
		assert errors.code_of(err) == err_corrupt_recording
		errors.destroy_error(err)
	}
}
