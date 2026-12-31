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
import sync.stdatomic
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

fn ad84_make_indexed_sensor_id(prefix string, idx int) string {
	mut digits := [u8(0), 0, 0, 0, 0, 0, 0, 0, 0, 0]!
	mut n := idx
	mut dlen := 0
	if n == 0 {
		digits[0] = u8(`0`)
		dlen = 1
	} else {
		for n > 0 && dlen < 10 {
			digits[dlen] = u8(`0` + (n % 10))
			n /= 10
			dlen++
		}
	}
	total := prefix.len + dlen
	mut out := []u8{len: total, cap: total}
	unsafe { out.flags.set(.noslices) }
	defer {
		unsafe { out.free() }
	}
	for i := 0; i < prefix.len; i++ {
		out[i] = prefix[i]
	}
	for i := 0; i < dlen; i++ {
		out[prefix.len + i] = digits[dlen - 1 - i]
	}
	return out.bytestr()
}

fn ad84_append_frame(mut rec Recording, ctx &bctx.Context, dom_id u64, idx int, obs_ns u64, seq u64) ! {
	sid := ad84_make_indexed_sensor_id('s-', idx)
	defer {
		unsafe { sid.free() }
	}
	mut pay := [u8(idx & 0xff), u8((idx >> 8) & 0xff), u8(seq & 0xff), u8(0x5a)]
	defer {
		unsafe { pay.free() }
	}
	mut sf := make_test_frame(sid, dom_id, obs_ns, seq, pay)!
	defer {
		sf.destroy()
	}
	_ = rec.append(ctx, &sf)!
}

fn ad84_assert_reports_equal(a &ReplayReport, b &ReplayReport) {
	assert a.is_valid() == b.is_valid()
	assert a.frames_replayed() == b.frames_replayed()
	assert a.sequence_gaps() == b.sequence_gaps()
	assert a.time_gaps() == b.time_gaps()
	assert a.max_gap_ns() == b.max_gap_ns()
	assert a.divergences() == b.divergences()
	assert a.is_authenticated() == b.is_authenticated()
	assert a.is_digest_verified() == b.is_digest_verified()
	assert a.recording_digest().equal(b.recording_digest())
}

fn ad84_oracle_seek_and_compare(mut rec Recording, idx &ReplayTimeIndex, vc_cfg simulation.VirtualClockConfig, target_ns u64, expect_auth bool) ! {
	ctx := bctx.background()
	// 1. Reference sequential replay from offset 0 up to first frame with obs_ns >= target_ns.
	mut ref_cur := rec.open_cursor(0, vc_cfg)!
	defer {
		ref_cur.destroy()
	}
	mut ref_pos := 0
	mut ref_has_first := false
	mut ref_first := robotics.SensorFrame{}
	defer {
		ref_first.destroy()
	}
	for {
		pos_before := ref_cur.position()
		mut sf, got := ref_cur.next(&ctx, mut rec)!
		if !got {
			sf.destroy()
			ref_pos = pos_before
			break
		}
		obs := sf.observed_at().monotonic_ns() or { u64(0) }
		if obs >= target_ns {
			ref_pos = pos_before
			ref_has_first = true
			ref_first = sf
			break
		}
		sf.destroy()
	}

	// 2. Indexed seek_time(target_ns).
	mut got_cur := rec.seek_time(&ctx, idx, target_ns)!
	defer {
		got_cur.destroy()
	}
	assert got_cur.position() == ref_pos

	// Compare first yielded frame + virtual clock + remaining suffix + final ReplayReport.
	if ref_has_first {
		mut got_first, got_ok := got_cur.next(&ctx, mut rec)!
		defer {
			got_first.destroy()
		}
		assert got_ok
		assert got_first.sensor_id() == ref_first.sensor_id()
		assert got_first.sequence() == ref_first.sequence()
		assert got_first.payload_digest().equal(ref_first.payload_digest())
		assert got_first.observed_at().same_domain(ref_first.observed_at())
		assert (got_first.observed_at().monotonic_ns() or { u64(0) }) == (ref_first.observed_at().monotonic_ns() or {
			u64(0)
		})
		assert got_cur.virtual_now_ns() == ref_cur.virtual_now_ns()
		assert wall_timestamp_equal(got_cur.vclock.wall_now()!, ref_cur.vclock.wall_now()!)
		mut pre_ref := ref_cur.report()!
		defer {
			pre_ref.destroy()
		}
		mut pre_got := got_cur.report()!
		defer {
			pre_got.destroy()
		}
		ad84_assert_reports_equal(&pre_got, &pre_ref)
		assert pre_got.is_authenticated() == expect_auth
		assert pre_got.is_digest_verified()

		// Replay entire remaining suffix frame-by-frame to EOF.
		for {
			mut r_sf, r_ok := ref_cur.next(&ctx, mut rec)!
			mut g_sf, g_ok := got_cur.next(&ctx, mut rec)!
			assert g_ok == r_ok
			if !r_ok {
				r_sf.destroy()
				g_sf.destroy()
				break
			}
			assert g_sf.sensor_id() == r_sf.sensor_id()
			assert g_sf.sequence() == r_sf.sequence()
			assert g_sf.payload_digest().equal(r_sf.payload_digest())
			assert (g_sf.observed_at().monotonic_ns() or { u64(0) }) == (r_sf.observed_at().monotonic_ns() or {
				u64(0)
			})
			assert got_cur.virtual_now_ns() == ref_cur.virtual_now_ns()
			r_sf.destroy()
			g_sf.destroy()
		}
	} else {
		// EOF case: seeked cursor is already at snapshot_len.
		assert got_cur.virtual_now_ns() == ref_cur.virtual_now_ns()
		assert wall_timestamp_equal(got_cur.vclock.wall_now()!, ref_cur.vclock.wall_now()!)
		mut g_eof, g_ok := got_cur.next(&ctx, mut rec)!
		g_eof.destroy()
		assert !g_ok
	}

	mut end_ref := ref_cur.report()!
	defer {
		end_ref.destroy()
	}
	mut end_got := got_cur.report()!
	defer {
		end_got.destroy()
	}
	ad84_assert_reports_equal(&end_got, &end_ref)
	assert end_got.is_authenticated() == expect_auth
	assert end_got.is_digest_verified()
}

fn test_ad84_time_index_seek_differential_oracle() ! {
	assert !produces_physical_effects()
	ctx := bctx.background()
	mut auth_key := make_test_auth_key()
	defer {
		unsafe { auth_key.free() }
	}
	// Monotonic timestamps with duplicate clusters spanning checkpoint boundaries + time gaps + seq gaps.
	mut timestamps := [
		u64(100_000_000),
		u64(200_000_000),
		u64(500_000_000),
		u64(500_000_000),
		u64(500_000_000),
		u64(500_000_000),
		u64(500_000_000),
		u64(900_000_000),
		u64(1_600_000_000),
		u64(1_700_000_000),
		u64(1_700_000_000),
		u64(2_400_000_000),
		u64(2_500_000_000),
		u64(3_300_000_000),
		u64(3_300_000_000),
		u64(3_300_000_000),
		u64(4_000_000_000),
		u64(4_800_000_000),
	]
	defer {
		unsafe { timestamps.free() }
	}
	mut seqs := [
		u64(1),
		u64(2),
		u64(3),
		u64(5),
		u64(6),
		u64(7),
		u64(10),
		u64(11),
		u64(12),
		u64(15),
		u64(16),
		u64(17),
		u64(18),
		u64(25),
		u64(26),
		u64(27),
		u64(28),
		u64(30),
	]
	defer {
		unsafe { seqs.free() }
	}
	// Tight max_advance_ns (900ms < total 4.8s span) AND initial_mono_ns = 150ms (> frame 0)
	// proves checkpoint VirtualClock restoration honors both initial_mono_ns and per-step ceiling.
	wall := clock.from_v_time(time.unix(1700000000), .manual)!
	vc_cfg := simulation.VirtualClockConfig{
		initial_wall:     wall
		initial_mono_ns:  150_000_000
		max_advance_ns:   900_000_000
		wall_skew_policy: .forbid_wall_jumps
	}
	mut targets := [
		u64(0),
		u64(50_000_000),
		u64(100_000_000),
		u64(199_999_999),
		u64(200_000_000),
		u64(499_999_999),
		u64(500_000_000),
		u64(500_000_001),
		u64(900_000_000),
		u64(1_600_000_000),
		u64(1_700_000_000),
		u64(2_400_000_000),
		u64(3_300_000_000),
		u64(4_000_000_000),
		u64(4_800_000_000),
		u64(4_800_000_001),
		max_u64,
	]
	defer {
		unsafe { targets.free() }
	}
	mut strides := [1, 3, 4, 7, 18, 64]
	defer {
		unsafe { strides.free() }
	}

	for mode_i := 0; mode_i < 2; mode_i++ {
		is_auth := mode_i == 0
		auth_mode := if is_auth {
			AuthMode.hmac_sha256_authenticated
		} else {
			AuthMode.unauthenticated_digest_only
		}
		cfg := RecordingConfig{
			recording_id:      'rec-ad84-oracle'
			schema_version:    schema.SchemaVersion{
				major: 1
				minor: 2
				patch: 0
			}
			clock_domain:      .external_device
			clock_domain_id:   7
			order:             .observed_time_monotonic
			auth_mode:         auth_mode
			max_frames:        64
			max_payload_bytes: 256
			max_journal_bytes: 131072
			durability:        .memory_only
			max_gap:           500 * time.millisecond
		}
		mut rec := open_recording_memory(cfg, if is_auth { auth_key } else { []u8{} })!
		for i := 0; i < timestamps.len; i++ {
			ad84_append_frame(mut rec, &ctx, 7, i, timestamps[i], seqs[i])!
		}
		for st in strides {
			mut idx := rec.build_time_index(&ctx, TimeIndexConfig{
				stride:          st
				max_checkpoints: 64
			}, vc_cfg)!
			assert idx.is_valid()
			assert idx.stride() == st
			assert idx.snapshot_len() == timestamps.len
			assert idx.is_authenticated() == is_auth
			assert idx.recording_digest().equal(rec.digest())
			rec.verify_time_index(&idx)!
			for tgt in targets {
				ad84_oracle_seek_and_compare(mut rec, &idx, vc_cfg, tgt, is_auth)!
			}
			// Re-seek existing cursor forward and backward (including duplicate timestamp cluster).
			mut cur := rec.open_cursor(0, vc_cfg)!
			cur.seek_time(&ctx, mut rec, &idx, u64(3_300_000_000))!
			assert cur.position() == 13
			cur.seek_time(&ctx, mut rec, &idx, u64(500_000_000))!
			assert cur.position() == 2
			cur.destroy()
			idx.destroy()
			idx.destroy() // idempotent destroy
		}
		rec.destroy()
	}
}

fn ad84_tamper_and_expect_fail(mut rec Recording, raw []u8, flip_offset int, expected_code int) ! {
	ctx := bctx.background()
	mut mutated := clone_bytes_noslices(raw)
	defer {
		unsafe { mutated.free() }
	}
	mutated[flip_offset] = u8(mutated[flip_offset] ^ 0x01)
	if mut dec := decode_time_index(mutated, 64) {
		defer {
			dec.destroy()
		}
		if _ := rec.verify_time_index(&dec) {
			assert false, 'verify_time_index must reject tampered index'
		} else {
			assert errors.code_of(err) == expected_code
			errors.destroy_error(err)
		}
		if mut c := rec.seek_time(&ctx, &dec, u64(500_000_000)) {
			c.destroy()
			assert false, 'seek_time must reject tampered index'
		} else {
			assert errors.code_of(err) == expected_code
			errors.destroy_error(err)
		}
	} else {
		// Structural tampering caught upfront by decode_time_index fails closed with err_corrupt_recording.
		assert errors.code_of(err) == err_corrupt_recording
		errors.destroy_error(err)
	}
}

fn test_ad84_time_index_fail_closed_and_tamper() ! {
	ctx := bctx.background()
	vc_cfg := make_test_vclock_cfg(0)!
	mut key1 := make_test_auth_key()
	mut key2 := make_test_auth_key()
	key2[0] = u8(key2[0] ^ 0xff)
	defer {
		unsafe {
			key1.free()
			key2.free()
		}
	}

	// 1. Zero-value TimeIndexConfig fails closed.
	if _ := (TimeIndexConfig{}).validate() {
		assert false, 'zero TimeIndexConfig must fail'
	} else {
		assert errors.code_of(err) == err_invalid_config
		errors.destroy_error(err)
	}

	// 2. .recorded_sequence fails closed with err_order_violation.
	seq_cfg := RecordingConfig{
		recording_id:      'rec-seq-only'
		schema_version:    schema.SchemaVersion{
			major: 1
		}
		clock_domain:      .external_device
		clock_domain_id:   7
		order:             .recorded_sequence
		auth_mode:         .hmac_sha256_authenticated
		max_frames:        16
		max_payload_bytes: 128
		max_journal_bytes: 32768
		durability:        .memory_only
		max_gap:           500 * time.millisecond
	}
	mut rec_seq := open_recording_memory(seq_cfg, key1)!
	defer {
		rec_seq.destroy()
	}
	ad84_append_frame(mut rec_seq, &ctx, 7, 0, 1000, 1)!
	if mut bad_idx := rec_seq.build_time_index(&ctx, TimeIndexConfig{
		stride:          4
		max_checkpoints: 16
	}, vc_cfg)
	{
		bad_idx.destroy()
		assert false, 'recorded_sequence must reject build_time_index'
	} else {
		assert errors.code_of(err) == err_order_violation
		errors.destroy_error(err)
	}

	// 3. .wall_utc fails closed with err_clock_domain_mismatch.
	wall_cfg := RecordingConfig{
		recording_id:      'rec-wall-only'
		schema_version:    schema.SchemaVersion{
			major: 1
		}
		clock_domain:      .wall_utc
		clock_domain_id:   0
		order:             .observed_time_monotonic
		auth_mode:         .unauthenticated_digest_only
		max_frames:        16
		max_payload_bytes: 128
		max_journal_bytes: 32768
		durability:        .memory_only
		max_gap:           500 * time.millisecond
	}
	mut rec_wall := open_recording_memory(wall_cfg, []u8{})!
	defer {
		rec_wall.destroy()
	}
	if mut bad_w := rec_wall.build_time_index(&ctx, TimeIndexConfig{
		stride:          4
		max_checkpoints: 16
	}, vc_cfg)
	{
		bad_w.destroy()
		assert false, 'wall_utc must reject build_time_index'
	} else {
		assert errors.code_of(err) == err_clock_domain_mismatch
		errors.destroy_error(err)
	}

	// 4. File-backed authenticated recording: encode_into / decode_time_index round-trip,
	//    undersized buffer atomicity, wrong key, checkpoint tamper, pivot tamper, and stale-after-append.
	jpath := make_test_temp_journal_path('robotics_replay_ad84_auth')
	defer {
		if os.exists(jpath) {
			os.rm(jpath) or { errors.destroy_error(err) }
		}
		unsafe { jpath.free() }
	}
	if os.exists(jpath) {
		os.rm(jpath) or { errors.destroy_error(err) }
	}
	auth_cfg := RecordingConfig{
		recording_id:      'rec-ad84-file'
		schema_version:    schema.SchemaVersion{
			major: 1
			minor: 0
			patch: 0
		}
		clock_domain:      .external_device
		clock_domain_id:   7
		order:             .observed_time_monotonic
		auth_mode:         .hmac_sha256_authenticated
		max_frames:        64
		max_payload_bytes: 128
		max_journal_bytes: 65536
		durability:        .fsync_full
		max_gap:           500 * time.millisecond
	}
	mut r1 := open_recording_file(jpath, auth_cfg, key1)!
	// Empty recording time index works and returns EOF cursor.
	mut empty_idx := r1.build_time_index(&ctx, TimeIndexConfig{
		stride:          4
		max_checkpoints: 16
	}, vc_cfg)!
	assert empty_idx.checkpoint_count() == 0
	mut empty_cur := r1.seek_time(&ctx, &empty_idx, 1000)!
	assert empty_cur.position() == 0
	mut ef, eg := empty_cur.next(&ctx, mut r1)!
	ef.destroy()
	assert !eg
	empty_cur.destroy()
	empty_idx.destroy()

	for i := 0; i < 20; i++ {
		ad84_append_frame(mut r1, &ctx, 7, i, u64(i + 1) * 100_000_000, u64(i + 1))!
	}
	// Exceeding max_checkpoints fails closed with err_limit_exceeded.
	if mut lim_idx := r1.build_time_index(&ctx, TimeIndexConfig{
		stride:          2
		max_checkpoints: 4
	}, vc_cfg)
	{
		lim_idx.destroy()
		assert false, 'exceeding max_checkpoints must fail'
	} else {
		assert errors.code_of(err) == err_limit_exceeded
		errors.destroy_error(err)
	}

	mut idx1 := r1.build_time_index(&ctx, TimeIndexConfig{
		stride:          4
		max_checkpoints: 16
	}, vc_cfg)!
	defer {
		idx1.destroy()
	}
	need := idx1.encoded_size()
	assert need > time_index_header_fixed_bytes

	// Undersized encode_into fails with err_buffer_too_small and leaves dst untouched.
	mut small := []u8{len: 16, cap: 16, init: u8(0x7e)}
	defer {
		unsafe { small.free() }
	}
	if _ := idx1.encode_into(mut small) {
		assert false, 'undersized encode_into must fail'
	} else {
		assert errors.code_of(err) == err_buffer_too_small
		errors.destroy_error(err)
	}
	for b in small {
		assert b == u8(0x7e)
	}

	mut wire := []u8{len: need, cap: need, init: u8(0x7e)}
	unsafe { wire.flags.set(.noslices) }
	defer {
		unsafe { wire.free() }
	}
	last := idx1.checkpoints.len - 1
	valid_checkpoint := idx1.checkpoints[last]
	idx1.checkpoints[last] = TimeIndexCheckpoint{
		...valid_checkpoint
		pos: -1
	}
	if _ := idx1.encode_into(mut wire) {
		assert false, 'out-of-range final checkpoint must fail before the first write'
	} else {
		assert errors.code_of(err) == err_limit_exceeded
		errors.destroy_error(err)
	}
	for b in wire {
		assert b == u8(0x7e)
	}
	idx1.checkpoints[last] = valid_checkpoint
	written := idx1.encode_into(mut wire)!
	assert written == need
	r1.close()!
	r1.destroy()

	// Reopen with same key -> decoded index verifies and seeks accurately.
	mut r2 := open_recording_file(jpath, auth_cfg, key1)!
	defer {
		r2.destroy()
	}
	mut dec_ok := decode_time_index(wire, 16)!
	defer {
		dec_ok.destroy()
	}
	r2.verify_time_index(&dec_ok)!
	ad84_oracle_seek_and_compare(mut r2, &dec_ok, vc_cfg, u64(1_100_000_000), true)!

	// Tamper header tag (last byte of header) and checkpoint payload/tag -> err_auth_failed.
	hdr_len := time_index_header_fixed_bytes + auth_cfg.recording_id.len
	ad84_tamper_and_expect_fail(mut r2, wire, hdr_len - 1, err_auth_failed)!
	// Tamper a middle checkpoint's seq_gaps_val (inside binary-search pivot checkpoint 2) -> err_auth_failed.
	chk2_seq_gaps_off := hdr_len + 2 * time_index_checkpoint_bytes + 28
	ad84_tamper_and_expect_fail(mut r2, wire, chk2_seq_gaps_off, err_auth_failed)!
	// Tamper last checkpoint's tag -> err_auth_failed.
	ad84_tamper_and_expect_fail(mut r2, wire, wire.len - 1, err_auth_failed)!

	// Atomic ReplayCursor.seek_time failure leaves existing cursor state intact.
	mut keep_cur := r2.open_cursor(0, vc_cfg)!
	defer {
		keep_cur.destroy()
	}
	mut first_f, first_g := keep_cur.next(&ctx, mut r2)!
	first_f.destroy()
	assert first_g
	assert keep_cur.position() == 1
	pos_before_fail := keep_cur.position()
	vnow_before_fail := keep_cur.virtual_now_ns()
	mut bad_wire := clone_bytes_noslices(wire)
	defer {
		unsafe { bad_wire.free() }
	}
	bad_wire[chk2_seq_gaps_off] = u8(bad_wire[chk2_seq_gaps_off] ^ 0x01)
	mut bad_dec := decode_time_index(bad_wire, 16)!
	defer {
		bad_dec.destroy()
	}
	if _ := keep_cur.seek_time(&ctx, mut r2, &bad_dec, u64(1_100_000_000)) {
		assert false, 'cursor.seek_time with tampered index must fail'
	} else {
		assert errors.code_of(err) == err_auth_failed
		errors.destroy_error(err)
	}
	assert keep_cur.position() == pos_before_fail
	assert keep_cur.virtual_now_ns() == vnow_before_fail

	// Reopen with WRONG auth_key -> err_auth_failed on verify_time_index and seek_time.
	mut r_wrong := open_recording_file(jpath, auth_cfg, key2)!
	defer {
		r_wrong.destroy()
	}
	if mut cw := r_wrong.seek_time(&ctx, &dec_ok, u64(500_000_000)) {
		cw.destroy()
		assert false, 'wrong key must reject seek_time'
	} else {
		assert errors.code_of(err) == err_auth_failed
		errors.destroy_error(err)
	}

	// Appending after build_time_index invalidates stale index fail-closed.
	ad84_append_frame(mut r2, &ctx, 7, 20, u64(2_100_000_000), u64(21))!
	if mut cs := r2.seek_time(&ctx, &dec_ok, u64(500_000_000)) {
		cs.destroy()
		assert false, 'stale time index after append must fail'
	} else {
		assert errors.code_of(err) == err_invalid_input
		errors.destroy_error(err)
	}

	// 5. Digest-only tamper fails closed with err_corrupt_recording and never claims authenticated.
	dig_cfg := RecordingConfig{
		...auth_cfg
		recording_id: 'rec-ad84-dig'
		auth_mode:    .unauthenticated_digest_only
		durability:   .memory_only
	}
	mut r_dig := open_recording_memory(dig_cfg, []u8{})!
	defer {
		r_dig.destroy()
	}
	for i := 0; i < 12; i++ {
		ad84_append_frame(mut r_dig, &ctx, 7, i, u64(i + 1) * 100_000_000, u64(i + 1))!
	}
	mut dig_idx := r_dig.build_time_index(&ctx, TimeIndexConfig{
		stride:          4
		max_checkpoints: 16
	}, vc_cfg)!
	defer {
		dig_idx.destroy()
	}
	assert !dig_idx.is_authenticated()
	dneed := dig_idx.encoded_size()
	mut dwire := []u8{len: dneed, cap: dneed}
	unsafe { dwire.flags.set(.noslices) }
	defer {
		unsafe { dwire.free() }
	}
	_ = dig_idx.encode_into(mut dwire)!
	dhdr_len := time_index_header_fixed_bytes + dig_cfg.recording_id.len
	ad84_tamper_and_expect_fail(mut r_dig, dwire, dhdr_len + time_index_checkpoint_bytes + 28,
		err_corrupt_recording)!
}

struct Ad84ConcurrentStats {
mut:
	completed u64
	errs      u64
}

fn ad84_seek_worker(rec_ptr &Recording, idx_ptr &ReplayTimeIndex, stats_ptr &Ad84ConcurrentStats, worker_id int) {
	mut rec := unsafe { &Recording(rec_ptr) }
	mut st := unsafe { &Ad84ConcurrentStats(stats_ptr) }
	ctx := bctx.background()
	for i := 0; i < 20; i++ {
		want_idx := (worker_id * 7 + i * 3) % 32
		tgt := u64(want_idx + 1) * 100_000_000
		if mut cur := rec.seek_time(&ctx, idx_ptr, tgt) {
			if cur.position() != want_idx {
				stdatomic.add_u64(&st.errs, 1)
			} else if mut sf, got := cur.next(&ctx, mut rec) {
				if !got || sf.sequence() != u64(want_idx + 1) {
					stdatomic.add_u64(&st.errs, 1)
				} else {
					stdatomic.add_u64(&st.completed, 1)
				}
				sf.destroy()
			} else {
				errors.destroy_error(err)
				stdatomic.add_u64(&st.errs, 1)
			}
			cur.destroy()
		} else {
			errors.destroy_error(err)
			stdatomic.add_u64(&st.errs, 1)
		}
	}
}

fn test_ad84_time_index_concurrent_seek_tsan() ! {
	ctx := bctx.background()
	mut key := make_test_auth_key()
	defer {
		unsafe { key.free() }
	}
	vc_cfg := make_test_vclock_cfg(0)!
	cfg := RecordingConfig{
		recording_id:      'rec-ad84-tsan'
		schema_version:    schema.SchemaVersion{
			major: 1
		}
		clock_domain:      .external_device
		clock_domain_id:   7
		order:             .observed_time_monotonic
		auth_mode:         .hmac_sha256_authenticated
		max_frames:        64
		max_payload_bytes: 128
		max_journal_bytes: 65536
		durability:        .memory_only
		max_gap:           500 * time.millisecond
	}
	mut rec := &Recording{}
	defer {
		rec.destroy()
		unsafe { free(rec) }
	}
	rec_v := open_recording_memory(cfg, key)!
	unsafe {
		*rec = rec_v
	}
	for i := 0; i < 32; i++ {
		ad84_append_frame(mut rec, &ctx, 7, i, u64(i + 1) * 100_000_000, u64(i + 1))!
	}
	mut idx := &ReplayTimeIndex{}
	defer {
		idx.destroy()
		unsafe { free(idx) }
	}
	idx_v := rec.build_time_index(&ctx, TimeIndexConfig{
		stride:          4
		max_checkpoints: 16
	}, vc_cfg)!
	unsafe {
		*idx = idx_v
	}
	mut stats := &Ad84ConcurrentStats{}
	defer {
		unsafe { free(stats) }
	}
	t1 := spawn ad84_seek_worker(rec, idx, stats, 1)
	t2 := spawn ad84_seek_worker(rec, idx, stats, 2)
	t3 := spawn ad84_seek_worker(rec, idx, stats, 3)
	t1.wait()
	t2.wait()
	t3.wait()
	assert stdatomic.load_u64(&stats.errs) == 0
	assert stdatomic.load_u64(&stats.completed) == 60
	rec.verify_time_index(idx)!
}

fn ad84_append_var_frame(mut rec Recording, ctx &bctx.Context, idx int) ! {
	plen := (idx + 1) * 7
	mut vp := []u8{len: plen, cap: plen, init: u8(0x20 + idx)}
	defer {
		unsafe { vp.free() }
	}
	mut vf := make_test_frame('v', 7, u64(idx + 1) * 100_000_000, u64(idx + 1), vp)!
	defer {
		vf.destroy()
	}
	_ = rec.append(ctx, &vf)!
}

fn test_ad84_time_index_prefix_binding_monotonic_domains_and_errors() ! {
	ctx := bctx.background()
	mut key := make_test_auth_key()
	defer {
		unsafe { key.free() }
	}
	vc_cfg := make_test_vclock_cfg(0)!

	// 1. Prefix tamper / swapped recording with identical config, auth_key, count, and suffix
	//    but a modified frame 0 (before checkpoint 3) fails closed via snapshot_full_digest.
	cfg := RecordingConfig{
		recording_id:      'rec-prefix-bind'
		schema_version:    schema.SchemaVersion{
			major: 1
		}
		clock_domain:      .external_device
		clock_domain_id:   7
		order:             .observed_time_monotonic
		auth_mode:         .hmac_sha256_authenticated
		max_frames:        32
		max_payload_bytes: 128
		max_journal_bytes: 65536
		durability:        .memory_only
		max_gap:           500 * time.millisecond
	}
	mut r_orig := open_recording_memory(cfg, key)!
	defer {
		r_orig.destroy()
	}
	mut r_swap := open_recording_memory(cfg, key)!
	defer {
		r_swap.destroy()
	}
	for i := 0; i < 16; i++ {
		ad84_append_frame(mut r_orig, &ctx, 7, i, u64(i + 1) * 100_000_000, u64(i + 1))!
		// Frame 0 in r_swap has a different sequence/payload, frames 1..15 are identical.
		if i == 0 {
			ad84_append_frame(mut r_swap, &ctx, 7, 99, u64(1) * 100_000_000, u64(1))!
		} else {
			ad84_append_frame(mut r_swap, &ctx, 7, i, u64(i + 1) * 100_000_000, u64(i + 1))!
		}
	}
	mut idx_orig := r_orig.build_time_index(&ctx, TimeIndexConfig{
		stride:          4
		max_checkpoints: 16
	}, vc_cfg)!
	defer {
		idx_orig.destroy()
	}
	// In-memory cross-instance rejection fails closed with err_invalid_input.
	if mut c_cross := r_swap.seek_time(&ctx, &idx_orig, u64(1_400_000_000)) {
		c_cross.destroy()
		assert false, 'in-memory index must not cross Recording instances'
	} else {
		assert errors.code_of(err) == err_invalid_input
		errors.destroy_error(err)
	}
	// Serialized decoded index (bound_instance == 0) catches modified prefix frame 0 via snapshot_full_digest!
	need := idx_orig.encoded_size()
	mut wire := []u8{len: need, cap: need}
	unsafe { wire.flags.set(.noslices) }
	defer {
		unsafe { wire.free() }
	}
	_ = idx_orig.encode_into(mut wire)!
	mut dec_orig := decode_time_index(wire, 16)!
	defer {
		dec_orig.destroy()
	}
	if mut c_pfx := r_swap.seek_time(&ctx, &dec_orig, u64(1_400_000_000)) {
		c_pfx.destroy()
		assert false, 'modified prefix before checkpoint must fail closed'
	} else {
		assert errors.code_of(err) == err_auth_failed
		errors.destroy_error(err)
	}

	// 2. VirtualClockConfig.max_advance_ns violation inside prefix fails build_time_index closed.
	wall := clock.from_v_time(time.unix(1700000000), .manual)!
	tight_vc := simulation.VirtualClockConfig{
		initial_wall:     wall
		initial_mono_ns:  0
		max_advance_ns:   50_000_000 // 50ms < 100ms step in r_orig
		wall_skew_policy: .forbid_wall_jumps
	}
	if mut bad_vc := r_orig.build_time_index(&ctx, TimeIndexConfig{
		stride:          4
		max_checkpoints: 16
	}, tight_vc)
	{
		bad_vc.destroy()
		assert false, 'max_advance_ns violation must fail build_time_index'
	} else {
		assert errors.code_of(err) == err_limit_exceeded
		errors.destroy_error(err)
	}

	// 3. Process-local .monotonic_manual recording parity (rehydrated into reserved external_device ID).
	mut mclk := clock.new_manual_clock(wall, 100_000_000)!
	defer {
		mclk.destroy()
	}
	m_dom_id := mclk.domain_id()
	man_cfg := RecordingConfig{
		recording_id:      'rec-mono-manual'
		schema_version:    schema.SchemaVersion{
			major: 1
		}
		clock_domain:      .monotonic_manual
		clock_domain_id:   m_dom_id
		order:             .observed_time_monotonic
		auth_mode:         .hmac_sha256_authenticated
		max_frames:        16
		max_payload_bytes: 128
		max_journal_bytes: 65536
		durability:        .memory_only
		max_gap:           500 * time.millisecond
	}
	mut r_man := open_recording_memory(man_cfg, key)!
	defer {
		r_man.destroy()
	}
	frame_id := spatial.new_frame_id('imu')!
	mut pay := [u8(0x09), 0x0a]
	defer {
		unsafe { pay.free() }
	}
	for i := 0; i < 8; i++ {
		if i > 0 {
			mclk.advance(100 * time.millisecond)!
		}
		inst := mclk.monotonic_now()!
		st := provenance.from_instant(inst)!
		mut sf := robotics.new_sensor_frame(robotics.SensorFrameSpec{
			sensor_id:         'imu-0'
			frame:             frame_id
			source_id:         'dev.imu'
			observed_at:       st
			received_at:       st
			sequence:          u64(i + 1)
			quality:           quality.valid()
			unit:              units.unit_byte()
			max_payload_bytes: 64
		}, pay)!
		_ = r_man.append(&ctx, &sf)!
		sf.destroy()
	}
	mut idx_man := r_man.build_time_index(&ctx, TimeIndexConfig{
		stride:          3
		max_checkpoints: 8
	}, vc_cfg)!
	defer {
		idx_man.destroy()
	}
	// Full RTX1 encode -> decode -> verify -> seek round-trip for .monotonic_manual (Rev-B1 / Adv-B2).
	man_need := idx_man.encoded_size()
	mut man_wire := []u8{len: man_need, cap: man_need}
	unsafe { man_wire.flags.set(.noslices) }
	defer {
		unsafe { man_wire.free() }
	}
	assert idx_man.encode_into(mut man_wire)! == man_need
	mut dec_man := decode_time_index(man_wire, 8)!
	defer {
		dec_man.destroy()
	}
	r_man.verify_time_index(&dec_man)!
	ad84_oracle_seek_and_compare(mut r_man, &idx_man, vc_cfg, u64(500_000_000), true)!
	ad84_oracle_seek_and_compare(mut r_man, &dec_man, vc_cfg, u64(500_000_000), true)!
	ad84_oracle_seek_and_compare(mut r_man, &dec_man, vc_cfg, u64(700_000_000), true)!

	// 3b. Process-local .monotonic_local full RTX1 encode -> decode -> verify -> seek round-trip.
	loc_cfg := RecordingConfig{
		recording_id:      'rec-mono-local'
		schema_version:    schema.SchemaVersion{
			major: 1
		}
		clock_domain:      .monotonic_local
		clock_domain_id:   0
		order:             .observed_time_monotonic
		auth_mode:         .hmac_sha256_authenticated
		max_frames:        16
		max_payload_bytes: 128
		max_journal_bytes: 65536
		durability:        .memory_only
		max_gap:           500 * time.millisecond
	}
	mut r_loc := open_recording_memory(loc_cfg, key)!
	defer {
		r_loc.destroy()
	}
	mut loc_ts := []u64{cap: 6}
	unsafe { loc_ts.flags.set(.noslices) }
	defer {
		unsafe { loc_ts.free() }
	}
	for i := 0; i < 6; i++ {
		st_loc := provenance.from_instant(clock.monotonic_now())!
		loc_ts << (st_loc.monotonic_ns() or { u64(0) })
		mut sf_loc := robotics.new_sensor_frame(robotics.SensorFrameSpec{
			sensor_id:         'loc-0'
			frame:             frame_id
			source_id:         'dev.loc'
			observed_at:       st_loc
			received_at:       st_loc
			sequence:          u64(i + 1)
			quality:           quality.valid()
			unit:              units.unit_byte()
			max_payload_bytes: 64
		}, pay)!
		_ = r_loc.append(&ctx, &sf_loc)!
		sf_loc.destroy()
	}
	vc_loc := simulation.VirtualClockConfig{
		initial_wall:     wall
		initial_mono_ns:  loc_ts[0]
		max_advance_ns:   10_000_000_000
		wall_skew_policy: .forbid_wall_jumps
	}
	mut idx_loc := r_loc.build_time_index(&ctx, TimeIndexConfig{
		stride:          2
		max_checkpoints: 8
	}, vc_loc)!
	defer {
		idx_loc.destroy()
	}
	loc_need := idx_loc.encoded_size()
	mut loc_wire := []u8{len: loc_need, cap: loc_need}
	unsafe { loc_wire.flags.set(.noslices) }
	defer {
		unsafe { loc_wire.free() }
	}
	assert idx_loc.encode_into(mut loc_wire)! == loc_need
	mut dec_loc := decode_time_index(loc_wire, 8)!
	defer {
		dec_loc.destroy()
	}
	r_loc.verify_time_index(&dec_loc)!
	ad84_oracle_seek_and_compare(mut r_loc, &dec_loc, vc_loc, loc_ts[4], true)!

	// 3c. ReplayCursor.seek_time enforces immutable snapshot_len and VirtualClockConfig parity (Adv-B3).
	mut cur_snap := r_man.open_cursor(0, vc_cfg)!
	defer {
		cur_snap.destroy()
	}
	// Mismatched VirtualClockConfig fails closed atomically.
	vc_other := simulation.VirtualClockConfig{
		initial_wall:     wall
		initial_mono_ns:  50_000_000
		max_advance_ns:   10_000_000_000
		wall_skew_policy: .forbid_wall_jumps
	}
	mut idx_other_vc := r_man.build_time_index(&ctx, TimeIndexConfig{
		stride:          3
		max_checkpoints: 8
	}, vc_other)!
	defer {
		idx_other_vc.destroy()
	}
	if _ := cur_snap.seek_time(&ctx, mut r_man, &idx_other_vc, u64(500_000_000)) {
		assert false, 'cursor.seek_time must reject mismatched VirtualClockConfig'
	} else {
		assert errors.code_of(err) == err_invalid_input
		errors.destroy_error(err)
	}
	assert cur_snap.position() == 0
	// Appending a frame and building a larger-snapshot index must be rejected by cur_snap.seek_time.
	mclk.advance(100 * time.millisecond)!
	st_extra := provenance.from_instant(mclk.monotonic_now()!)!
	mut sf_extra := robotics.new_sensor_frame(robotics.SensorFrameSpec{
		sensor_id:         'imu-extra'
		frame:             frame_id
		source_id:         'dev.imu'
		observed_at:       st_extra
		received_at:       st_extra
		sequence:          9
		quality:           quality.valid()
		unit:              units.unit_byte()
		max_payload_bytes: 64
	}, pay)!
	_ = r_man.append(&ctx, &sf_extra)!
	sf_extra.destroy()
	mut idx_larger := r_man.build_time_index(&ctx, TimeIndexConfig{
		stride:          3
		max_checkpoints: 8
	}, vc_cfg)!
	defer {
		idx_larger.destroy()
	}
	if _ := cur_snap.seek_time(&ctx, mut r_man, &idx_larger, u64(500_000_000)) {
		assert false, 'cursor.seek_time must reject mismatched snapshot_len'
	} else {
		assert errors.code_of(err) == err_invalid_input
		errors.destroy_error(err)
	}
	assert cur_snap.position() == 0

	// 3d. RTX1 u32 narrowing bounds (Adv-B4) and non-zero open_cursor offsets with variable payloads.
	over_u32 := int(u64(max_u32) + u64(1))
	if _ := (TimeIndexConfig{
		stride:          over_u32
		max_checkpoints: 4
	}).validate() {
		assert false, 'stride > max_u32 must fail validate()'
	} else {
		assert errors.code_of(err) == err_invalid_config
		errors.destroy_error(err)
	}
	if _ := (TimeIndexConfig{
		stride:          4
		max_checkpoints: over_u32
	}).validate() {
		assert false, 'max_checkpoints > max_u32 must fail validate()'
	} else {
		assert errors.code_of(err) == err_invalid_config
		errors.destroy_error(err)
	}
	// Widened max_checkpoints > max_u32 must NOT truncate to 0 in decode_time_index.
	mut dec_wide := decode_time_index(man_wire, over_u32)!
	dec_wide.destroy()

	// Non-zero open_cursor offsets (1, count-1, count) with variable-length payloads.
	var_cfg := RecordingConfig{
		recording_id:      'rec-var-off'
		schema_version:    schema.SchemaVersion{
			major: 1
		}
		clock_domain:      .external_device
		clock_domain_id:   7
		order:             .observed_time_monotonic
		auth_mode:         .hmac_sha256_authenticated
		max_frames:        16
		max_payload_bytes: 128
		max_journal_bytes: 65536
		durability:        .memory_only
		max_gap:           500 * time.millisecond
	}
	mut r_var := open_recording_memory(var_cfg, key)!
	defer {
		r_var.destroy()
	}
	for i := 0; i < 5; i++ {
		ad84_append_var_frame(mut r_var, &ctx, i)!
	}
	mut c_off1 := r_var.open_cursor(1, vc_cfg)!
	defer {
		c_off1.destroy()
	}
	mut f_off1, g_off1 := c_off1.next(&ctx, mut r_var)!
	assert g_off1 && f_off1.sequence() == 2 && f_off1.payload_len() == 14
	f_off1.destroy()
	mut c_last := r_var.open_cursor(4, vc_cfg)!
	defer {
		c_last.destroy()
	}
	mut f_last, g_last := c_last.next(&ctx, mut r_var)!
	assert g_last && f_last.sequence() == 5 && f_last.payload_len() == 35
	f_last.destroy()
	mut f_end, g_end := c_last.next(&ctx, mut r_var)!
	f_end.destroy()
	assert !g_end
	mut c_eof := r_var.open_cursor(5, vc_cfg)!
	defer {
		c_eof.destroy()
	}
	mut f_eof, g_eof := c_eof.next(&ctx, mut r_var)!
	f_eof.destroy()
	assert !g_eof

	// 4. Canceled context fails closed with err_canceled; closed recording fails with err_closed.
	mut bg_ctx := bctx.background()
	defer {
		bg_ctx.destroy()
	}
	mut c_ctx, mut cancel_fn := bctx.with_cancel_bounded(mut bg_ctx, 2, 2)!
	defer {
		cancel_fn.close()
		c_ctx.destroy()
	}
	cancel_fn.cancel()
	if mut cc := r_orig.seek_time(&c_ctx, &idx_orig, u64(500_000_000)) {
		cc.destroy()
		assert false, 'canceled context must fail seek_time'
	} else {
		assert errors.code_of(err) == err_canceled
		errors.destroy_error(err)
	}
	r_orig.close()!
	if mut cl := r_orig.seek_time(&ctx, &idx_orig, u64(500_000_000)) {
		cl.destroy()
		assert false, 'closed recording must fail seek_time'
	} else {
		assert errors.code_of(err) == err_closed
		errors.destroy_error(err)
	}
}

fn hardening_write_raw_journal(path string, jcfg journal.JournalConfig, records [][]u8) ! {
	tmp := make_test_temp_journal_path('robotics_replay_r2_stage')
	defer {
		if os.exists(tmp) {
			os.rm(tmp) or { errors.destroy_error(err) }
		}
		unsafe { tmp.free() }
	}
	if os.exists(tmp) {
		os.rm(tmp) or { errors.destroy_error(err) }
	}
	{
		mut j := journal.open_file(tmp, jcfg)!
		defer {
			j.destroy()
		}
		for r in records {
			_ = j.append(r)!
		}
		j.sync()!
		j.close()!
	}
	raw := os.read_bytes(tmp)!
	defer {
		unsafe { raw.free() }
	}
	// Overwrite path in place (same inode) so open Recording file descriptors observe the tampered bytes.
	mut f := os.open_file(path, 'wb')!
	defer {
		f.close()
	}
	_ = f.write(raw)!
	f.flush()
}

fn hardening_write_u64_le(mut buf []u8, off int, v u64) {
	for i := 0; i < 8; i++ {
		buf[off + i] = u8((v >> u64(i * 8)) & u64(0xff))
	}
}

fn test_hardening_rpf2_truncation_domain_order_and_rtx1_invariants() ! {
	ctx := bctx.background()
	vc_cfg := make_test_vclock_cfg(0)!
	mut pay := [u8(0x11), 0x22, 0x33, 0x44]
	defer {
		unsafe { pay.free() }
	}

	// R1: Truncated RPF2 body (>= 64 bytes) and absurd length-prefix varint must fail with
	//     err_corrupt_recording (221107), never leak raw codec errors.
	mut sf_ok := make_test_frame('cam-r1', 7, 100_000_000, 1, pay)!
	defer {
		sf_ok.destroy()
	}
	mut enc_ok := encode_frame_record(&sf_ok, 'rec-r1', schema.SchemaVersion{
		major: 1
	}, 0, .unauthenticated_digest_only, []u8{})!
	defer {
		unsafe { enc_ok.free() }
	}
	assert enc_ok.len > 64
	mut trunc64 := []u8{len: 64, cap: 64}
	unsafe { trunc64.flags.set(.noslices) }
	defer {
		unsafe { trunc64.free() }
	}
	for i := 0; i < 64; i++ {
		trunc64[i] = enc_ok[i]
	}
	if df := decode_frame_raw(trunc64) {
		free_decoded_frame_raw(df)
		assert false, 'truncated 64-byte RPF2 body must fail'
	} else {
		assert errors.code_of(err) == err_corrupt_recording
		errors.destroy_error(err)
	}
	mut bad_lp := []u8{len: 70, cap: 70}
	unsafe { bad_lp.flags.set(.noslices) }
	defer {
		unsafe { bad_lp.free() }
	}
	bad_lp[0] = `R`
	bad_lp[1] = `P`
	bad_lp[2] = `F`
	bad_lp[3] = `2`
	bad_lp[4] = u8(0xc8) // uvarint 200 (0xc8 0x01) > remaining 64 bytes
	bad_lp[5] = u8(0x01)
	if df := decode_frame_raw(bad_lp) {
		free_decoded_frame_raw(df)
		assert false, 'oversized length-prefix varint in RPF2 must fail'
	} else {
		assert errors.code_of(err) == err_corrupt_recording
		errors.destroy_error(err)
	}

	// R2: Post-open live file tamper (valid journal CRC32C & valid payload SHA-256) with:
	//     (a) cross-clock-domain record -> err_clock_domain_mismatch on cur.next() and seek_time()
	//     (b) out-of-order monotonic timestamp -> err_order_violation on cur.next() and seek_time()
	//     (c) oversized payload exceeding cfg.max_payload_bytes -> err_corrupt_recording (not robotics code)
	jpath := make_test_temp_journal_path('robotics_replay_r2_tamper')
	defer {
		if os.exists(jpath) {
			os.rm(jpath) or { errors.destroy_error(err) }
		}
		unsafe { jpath.free() }
	}
	cfg := RecordingConfig{
		recording_id:      'rec-r2'
		schema_version:    schema.SchemaVersion{
			major: 1
		}
		clock_domain:      .external_device
		clock_domain_id:   7
		order:             .observed_time_monotonic
		auth_mode:         .unauthenticated_digest_only
		max_frames:        16
		max_payload_bytes: 8
		max_journal_bytes: 65536
		durability:        .fsync_full
		max_gap:           500 * time.millisecond
	}
	jcfg := replay_journal_config(cfg)!

	mut f0 := make_test_frame('f0', 7, 100_000_000, 1, pay)!
	defer {
		f0.destroy()
	}
	mut f1 := make_test_frame('f1-pad-0123456789', 7, 200_000_000, 2, pay)!
	defer {
		f1.destroy()
	}
	mut f_bad_dom := make_test_frame('f1-dom-0123456789', 99, 200_000_000, 2, pay)!
	defer {
		f_bad_dom.destroy()
	}
	mut f_regress := make_test_frame('f1-reg-0123456789', 7, 50_000_000, 2, pay)!
	defer {
		f_regress.destroy()
	}
	mut big_pay := []u8{len: 16, cap: 16, init: u8(0x55)}
	defer {
		unsafe { big_pay.free() }
	}
	mut f_big := make_test_frame('fb', 7, 200_000_000, 2, big_pay)!
	defer {
		f_big.destroy()
	}
	mut e0 := encode_frame_record(&f0, cfg.recording_id, cfg.schema_version, 0, cfg.auth_mode,
		[]u8{})!
	defer {
		unsafe { e0.free() }
	}
	mut e_bad_dom := encode_frame_record(&f_bad_dom, cfg.recording_id, cfg.schema_version,
		1, cfg.auth_mode, []u8{})!
	defer {
		unsafe { e_bad_dom.free() }
	}
	mut e_regress := encode_frame_record(&f_regress, cfg.recording_id, cfg.schema_version,
		1, cfg.auth_mode, []u8{})!
	defer {
		unsafe { e_regress.free() }
	}
	mut e_big := encode_frame_record(&f_big, cfg.recording_id, cfg.schema_version, 1,
		cfg.auth_mode, []u8{})!
	defer {
		unsafe { e_big.free() }
	}

	// Open clean 2-frame file recording, build index, then tamper record 1 on disk.
	mut r_live := open_recording_file(jpath, cfg, []u8{})!
	defer {
		r_live.destroy()
	}
	_ = r_live.append(&ctx, &f0)!
	_ = r_live.append(&ctx, &f1)!
	r_live.sync()!
	mut idx_live := r_live.build_time_index(&ctx, TimeIndexConfig{
		stride:          4
		max_checkpoints: 4
	}, vc_cfg)!
	defer {
		idx_live.destroy()
	}

	// (a) Swap record 1 on disk with cross-domain record (domain_id 99 vs 7).
	mut recs_dom := [e0, e_bad_dom]
	defer {
		unsafe { (&array(&recs_dom)).free() }
	}
	hardening_write_raw_journal(jpath, jcfg, recs_dom)!
	mut cur_dom := r_live.open_cursor(0, vc_cfg)!
	defer {
		cur_dom.destroy()
	}
	mut out0, got0 := cur_dom.next(&ctx, mut r_live)!
	assert got0
	out0.destroy()
	if mut out_bad, _ := cur_dom.next(&ctx, mut r_live) {
		out_bad.destroy()
		assert false, 'post-open cross-domain record must fail cur.next()'
	} else {
		assert errors.code_of(err) == err_clock_domain_mismatch
		errors.destroy_error(err)
	}
	assert cur_dom.position() == 1
	if mut c_sd := r_live.seek_time(&ctx, &idx_live, u64(200_000_000)) {
		c_sd.destroy()
		assert false, 'post-open cross-domain record must fail seek_time()'
	} else {
		assert errors.code_of(err) == err_clock_domain_mismatch
		errors.destroy_error(err)
	}

	// (b) Swap record 1 on disk with regressive timestamp (50ms < 100ms).
	mut recs_reg := [e0, e_regress]
	defer {
		unsafe { (&array(&recs_reg)).free() }
	}
	hardening_write_raw_journal(jpath, jcfg, recs_reg)!
	mut cur_reg := r_live.open_cursor(0, vc_cfg)!
	defer {
		cur_reg.destroy()
	}
	mut out_r0, got_r0 := cur_reg.next(&ctx, mut r_live)!
	assert got_r0
	out_r0.destroy()
	vnow_before_reg := cur_reg.virtual_now_ns()
	mut rep_before_reg := cur_reg.report()!
	defer {
		rep_before_reg.destroy()
	}
	if mut out_r1, _ := cur_reg.next(&ctx, mut r_live) {
		out_r1.destroy()
		assert false, 'post-open regressive monotonic record must fail cur.next()'
	} else {
		assert errors.code_of(err) == err_order_violation
		errors.destroy_error(err)
	}
	assert cur_reg.position() == 1
	assert cur_reg.virtual_now_ns() == vnow_before_reg
	mut rep_after_reg := cur_reg.report()!
	defer {
		rep_after_reg.destroy()
	}
	ad84_assert_reports_equal(&rep_after_reg, &rep_before_reg)
	if mut c_sr := r_live.seek_time(&ctx, &idx_live, u64(150_000_000)) {
		c_sr.destroy()
		assert false, 'post-open regressive monotonic record must fail seek_time()'
	} else {
		assert errors.code_of(err) == err_order_violation
		errors.destroy_error(err)
	}

	// (c) Swap record 1 on disk with payload > max_payload_bytes -> err_corrupt_recording.
	mut recs_big := [e0, e_big]
	defer {
		unsafe { (&array(&recs_big)).free() }
	}
	hardening_write_raw_journal(jpath, jcfg, recs_big)!
	mut cur_big := r_live.open_cursor(0, vc_cfg)!
	defer {
		cur_big.destroy()
	}
	mut out_b0, got_b0 := cur_big.next(&ctx, mut r_live)!
	assert got_b0
	out_b0.destroy()
	if mut out_b1, _ := cur_big.next(&ctx, mut r_live) {
		out_b1.destroy()
		assert false, 'post-open oversized payload must fail cur.next()'
	} else {
		assert errors.code_of(err) == err_corrupt_recording
		errors.destroy_error(err)
	}
	assert cur_big.position() == 1

	// R3: RTX1 structural invariants in decode_time_index.
	mut r_rtx := open_recording_memory(RecordingConfig{
		...cfg
		recording_id:      'rec-r3'
		max_payload_bytes: 64
		durability:        .memory_only
	}, []u8{})!
	defer {
		r_rtx.destroy()
	}
	for i := 0; i < 6; i++ {
		ad84_append_frame(mut r_rtx, &ctx, 7, i, u64(i + 1) * 100_000_000, u64(i + 1))!
	}
	mut idx_rtx := r_rtx.build_time_index(&ctx, TimeIndexConfig{
		stride:          2
		max_checkpoints: 8
	}, vc_cfg)!
	defer {
		idx_rtx.destroy()
	}
	need := idx_rtx.encoded_size()
	mut wire := []u8{len: need, cap: need}
	unsafe { wire.flags.set(.noslices) }
	defer {
		unsafe { wire.free() }
	}
	_ = idx_rtx.encode_into(mut wire)!
	hdr_len := time_index_header_fixed_bytes + 'rec-r3'.len

	// (a) Non-canonical checkpoint 0 journal_offset (> journal_file_header_bytes) fails decode.
	mut w_bad_off0 := clone_bytes_noslices(wire)
	defer {
		unsafe { w_bad_off0.free() }
	}
	hardening_write_u64_le(mut w_bad_off0, hdr_len + 4, u64(journal.journal_file_header_bytes) + 8)
	if mut d0 := decode_time_index(w_bad_off0, 8) {
		d0.destroy()
		assert false, 'non-canonical checkpoint 0 journal_offset must fail decode'
	} else {
		assert errors.code_of(err) == err_corrupt_recording
		errors.destroy_error(err)
	}

	// (b) Checkpoint 1 prev_obs_mono disagreeing with prev_time.mono_ns fails decode.
	//     Checkpoint layout: pos(4)+joff(8)+obs_mono(8)+frames(8)+seq_gaps(8)+time_gaps(8)+
	//     max_gap(8)+divs(8)+has_prev(1)+prev_seq(8)+prev_time(38) = 107 -> prev_obs_mono at +107.
	mut w_bad_pm := clone_bytes_noslices(wire)
	defer {
		unsafe { w_bad_pm.free() }
	}
	chk1_off := hdr_len + time_index_checkpoint_bytes
	hardening_write_u64_le(mut w_bad_pm, chk1_off + 107, u64(250_000_000))
	if mut d1 := decode_time_index(w_bad_pm, 8) {
		d1.destroy()
		assert false, 'prev_obs_mono mismatching prev_time.mono_ns must fail decode'
	} else {
		assert errors.code_of(err) == err_corrupt_recording
		errors.destroy_error(err)
	}

	// (c) Checkpoint 1 prev_time/prev_obs_mono preceding checkpoint 0 frame_obs_mono_ns fails decode.
	//     prev_time.mono_ns is at +69 (prev_time start) + 10 (domain 1 + dom_id 8 + has_mono 1) = +79.
	mut w_bad_prev_order := clone_bytes_noslices(wire)
	defer {
		unsafe { w_bad_prev_order.free() }
	}
	hardening_write_u64_le(mut w_bad_prev_order, chk1_off + 79, u64(50_000_000))
	hardening_write_u64_le(mut w_bad_prev_order, chk1_off + 107, u64(50_000_000))
	if mut d2 := decode_time_index(w_bad_prev_order, 8) {
		d2.destroy()
		assert false, 'checkpoint prev_obs_mono preceding previous checkpoint timestamp must fail decode'
	} else {
		assert errors.code_of(err) == err_corrupt_recording
		errors.destroy_error(err)
	}

	// R4: Empty sensor_id / empty source_id RPF1/RPF2 rejection leaks 0 bytes under -gc none LSan,
	//     and .recorded_sequence / .monotonic_manual live order-violation branches fail atomically.
	mut body_empty_sid := build_rpf1_body('', 'cam_front', 'dev.ok', .external_device,
		7, 1, 100_000_000, 0, 0, 0, u8(quality.Status.valid), u8(quality.Reason.ok), pay)!
	defer {
		unsafe { body_empty_sid.free() }
	}
	mut body_empty_src := build_rpf1_body('s0', 'cam_front', '', .external_device, 7, 1,
		100_000_000, 0, 0, 0, u8(quality.Status.valid), u8(quality.Reason.ok), pay)!
	defer {
		unsafe { body_empty_src.free() }
	}
	mut recs_esid := [e0, body_empty_sid]
	defer {
		unsafe { (&array(&recs_esid)).free() }
	}
	hardening_write_raw_journal(jpath, jcfg, recs_esid)!
	mut cur_esid := r_live.open_cursor(0, vc_cfg)!
	defer {
		cur_esid.destroy()
	}
	mut es0, eg0 := cur_esid.next(&ctx, mut r_live)!
	assert eg0
	es0.destroy()
	if mut es1, _ := cur_esid.next(&ctx, mut r_live) {
		es1.destroy()
		assert false, 'empty sensor_id must fail cur.next() with err_corrupt_recording'
	} else {
		assert errors.code_of(err) == err_corrupt_recording
		errors.destroy_error(err)
	}
	mut recs_esrc := [e0, body_empty_src]
	defer {
		unsafe { (&array(&recs_esrc)).free() }
	}
	hardening_write_raw_journal(jpath, jcfg, recs_esrc)!
	mut cur_esrc := r_live.open_cursor(0, vc_cfg)!
	defer {
		cur_esrc.destroy()
	}
	mut er0, erg0 := cur_esrc.next(&ctx, mut r_live)!
	assert erg0
	er0.destroy()
	if mut er1, _ := cur_esrc.next(&ctx, mut r_live) {
		er1.destroy()
		assert false, 'empty source_id must fail cur.next() with err_corrupt_recording'
	} else {
		assert errors.code_of(err) == err_corrupt_recording
		errors.destroy_error(err)
	}

	// .recorded_sequence live order violation (seq 1 after seq 1) fails with err_order_violation.
	jpath_seq := make_test_temp_journal_path('robotics_replay_r4_seq')
	defer {
		if os.exists(jpath_seq) {
			os.rm(jpath_seq) or { errors.destroy_error(err) }
		}
		unsafe { jpath_seq.free() }
	}
	cfg_seq := RecordingConfig{
		...cfg
		recording_id:      'rec-r4-seq'
		order:             .recorded_sequence
		max_payload_bytes: 64
	}
	jcfg_seq := replay_journal_config(cfg_seq)!
	mut r_seq := open_recording_file(jpath_seq, cfg_seq, []u8{})!
	defer {
		r_seq.destroy()
	}
	mut fs0 := make_test_frame('sq0', 7, 100_000_000, 5, pay)!
	defer {
		fs0.destroy()
	}
	mut fs1 := make_test_frame('sq1', 7, 200_000_000, 6, pay)!
	defer {
		fs1.destroy()
	}
	mut fs_bad := make_test_frame('sq1', 7, 200_000_000, 5, pay)!
	defer {
		fs_bad.destroy()
	}
	_ = r_seq.append(&ctx, &fs0)!
	_ = r_seq.append(&ctx, &fs1)!
	r_seq.sync()!
	mut esq0 := encode_frame_record(&fs0, cfg_seq.recording_id, cfg_seq.schema_version,
		0, cfg_seq.auth_mode, []u8{})!
	defer {
		unsafe { esq0.free() }
	}
	mut esq_bad := encode_frame_record(&fs_bad, cfg_seq.recording_id, cfg_seq.schema_version,
		1, cfg_seq.auth_mode, []u8{})!
	defer {
		unsafe { esq_bad.free() }
	}
	mut recs_sq := [esq0, esq_bad]
	defer {
		unsafe { (&array(&recs_sq)).free() }
	}
	hardening_write_raw_journal(jpath_seq, jcfg_seq, recs_sq)!
	mut cur_sq := r_seq.open_cursor(0, vc_cfg)!
	defer {
		cur_sq.destroy()
	}
	mut osq0, gsq0 := cur_sq.next(&ctx, mut r_seq)!
	assert gsq0
	osq0.destroy()
	if mut osq1, _ := cur_sq.next(&ctx, mut r_seq) {
		osq1.destroy()
		assert false, 'recorded_sequence live order regression must fail'
	} else {
		assert errors.code_of(err) == err_order_violation
		errors.destroy_error(err)
	}
	assert cur_sq.position() == 1

	// .monotonic_manual live order violation (mono_ns regresses) fails with err_order_violation.
	wall := clock.from_v_time(time.unix(1700000000), .manual)!
	mut mclk := clock.new_manual_clock(wall, 500_000_000)!
	defer {
		mclk.destroy()
	}
	mdom := mclk.domain_id()
	jpath_man := make_test_temp_journal_path('robotics_replay_r4_man')
	defer {
		if os.exists(jpath_man) {
			os.rm(jpath_man) or { errors.destroy_error(err) }
		}
		unsafe { jpath_man.free() }
	}
	cfg_man := RecordingConfig{
		...cfg
		recording_id:      'rec-r4-man'
		clock_domain:      .monotonic_manual
		clock_domain_id:   mdom
		order:             .observed_time_monotonic
		max_payload_bytes: 64
	}
	jcfg_man := replay_journal_config(cfg_man)!
	mut r_man_live := open_recording_file(jpath_man, cfg_man, []u8{})!
	defer {
		r_man_live.destroy()
	}
	t_m0 := provenance.from_instant(mclk.monotonic_now()!)!
	mclk.advance(100 * time.millisecond)!
	t_m1 := provenance.from_instant(mclk.monotonic_now()!)!
	mclk.advance(100 * time.millisecond)!
	t_m2 := provenance.from_instant(mclk.monotonic_now()!)!
	cam_f := spatial.new_frame_id('cam_front')!
	mut fm1 := robotics.new_sensor_frame(robotics.SensorFrameSpec{
		sensor_id:         'm1'
		frame:             cam_f
		source_id:         'dev.m'
		observed_at:       t_m1
		received_at:       t_m1
		sequence:          1
		quality:           quality.valid()
		unit:              units.unit_byte()
		max_payload_bytes: 64
	}, pay)!
	defer {
		fm1.destroy()
	}
	mut fm2 := robotics.new_sensor_frame(robotics.SensorFrameSpec{
		sensor_id:         'm2'
		frame:             cam_f
		source_id:         'dev.m'
		observed_at:       t_m2
		received_at:       t_m2
		sequence:          2
		quality:           quality.valid()
		unit:              units.unit_byte()
		max_payload_bytes: 64
	}, pay)!
	defer {
		fm2.destroy()
	}
	mut fm_reg := robotics.new_sensor_frame(robotics.SensorFrameSpec{
		sensor_id:         'm2'
		frame:             cam_f
		source_id:         'dev.m'
		observed_at:       t_m0
		received_at:       t_m0
		sequence:          2
		quality:           quality.valid()
		unit:              units.unit_byte()
		max_payload_bytes: 64
	}, pay)!
	defer {
		fm_reg.destroy()
	}
	_ = r_man_live.append(&ctx, &fm1)!
	_ = r_man_live.append(&ctx, &fm2)!
	r_man_live.sync()!
	mut em1 := encode_frame_record(&fm1, cfg_man.recording_id, cfg_man.schema_version,
		0, cfg_man.auth_mode, []u8{})!
	defer {
		unsafe { em1.free() }
	}
	mut em_reg := encode_frame_record(&fm_reg, cfg_man.recording_id, cfg_man.schema_version,
		1, cfg_man.auth_mode, []u8{})!
	defer {
		unsafe { em_reg.free() }
	}
	mut recs_man := [em1, em_reg]
	defer {
		unsafe { (&array(&recs_man)).free() }
	}
	hardening_write_raw_journal(jpath_man, jcfg_man, recs_man)!
	mut cur_man := r_man_live.open_cursor(0, vc_cfg)!
	defer {
		cur_man.destroy()
	}
	mut om0, gm0 := cur_man.next(&ctx, mut r_man_live)!
	assert gm0
	om0.destroy()
	if mut om1, _ := cur_man.next(&ctx, mut r_man_live) {
		om1.destroy()
		assert false, 'monotonic_manual live order regression must fail'
	} else {
		assert errors.code_of(err) == err_order_violation
		errors.destroy_error(err)
	}
	assert cur_man.position() == 1
}
