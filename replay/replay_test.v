module replay

import base.clock
import base.context as bctx
import base.errors
import codec.schema
import geometry.spatial
import kernels.units
import observations.provenance
import observations.quality
import os
import robotics
import simulation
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
