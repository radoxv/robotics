// Module replay implements the V6 `robotics.replay` surface: durable
// storage.journal-backed sensor-frame Recordings with optional HMAC-SHA256
// authentication, deterministic simulation.VirtualClock fallible ReplayCursor,
// gap/divergence ReplayReport, and zero physical side effects.
// Layer 1: imports robotics.
module replay

import base.clock
import base.context as bctx
import base.errors
import codec
import codec.schema
import geometry.spatial
import inspect
import kernels.units
import memory
import observations.provenance
import observations.quality
import robotics
import security.primitives
import simulation
import storage.journal
import storage.pages
import sync
import sync.stdatomic
import time

// replayed_monotonic_domain_mask reserves the top two bits (62..63) of
// external_device clock IDs so deterministic monotonic replay rehydration
// (1<<62 for monotonic_local; (1<<63)|domain_id for monotonic_manual) is
// strictly injective and collision-free with external_device recordings.
pub const replayed_monotonic_domain_mask = u64(3) << 62
pub const replayed_monotonic_local_domain_id = u64(1) << 62
pub const replayed_monotonic_manual_prefix = u64(1) << 63

struct RecordingInstanceCounter {
mut:
	next u64 = 1
}

const recording_instance_counter = RecordingInstanceCounter{}

fn next_recording_instance_id() !u64 {
	ptr := unsafe { &u64(&recording_instance_counter.next) }
	for {
		cur := stdatomic.load_u64(ptr)
		if cur == max_u64 {
			return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'recording instance id overflow')
		}
		if stdatomic.compare_and_swap_u64(ptr, cur, cur + 1) {
			return cur
		}
	}
	return 0
}

// Disjoint stable error codes for module robotics.replay (221100..221199).
pub const err_invalid_config = 221101
pub const err_uninitialized = 221102
pub const err_invalid_input = 221103
pub const err_clock_domain_mismatch = 221104
pub const err_order_violation = 221105
pub const err_auth_failed = 221106
pub const err_corrupt_recording = 221107
pub const err_limit_exceeded = 221108
pub const err_closed = 221109
pub const err_io_failed = 221110
pub const err_canceled = 221111
pub const err_deadline_exceeded = 221112
pub const err_buffer_too_small = 221113
pub const err_not_implemented = 221199

// produces_physical_effects reports whether replaying observations dispatches physical effects (always false).
pub fn produces_physical_effects() bool {
	return false
}

// ReplayOrder declares the mandatory ordering law enforced on recorded frames. Zero value .unset fails closed.
pub enum ReplayOrder {
	unset
	recorded_sequence
	observed_time_monotonic
}

// AuthMode selects digest-only vs HMAC-SHA256 authenticated recording frames. Zero value .unset fails closed.
pub enum AuthMode {
	unset
	unauthenticated_digest_only
	hmac_sha256_authenticated
}

// RecordingConfig configures recording schema, clock domain, order, authentication mode, and storage ceilings.
// Zero value fails validate().
pub struct RecordingConfig {
pub:
	recording_id      string
	schema_version    schema.SchemaVersion
	clock_domain      provenance.ClockDomain
	clock_domain_id   u64
	order             ReplayOrder
	auth_mode         AuthMode
	max_frames        int
	max_payload_bytes int
	max_journal_bytes u64
	durability        pages.DurabilityMode
	max_gap           time.Duration
}

fn (c RecordingConfig) validate_base() ! {
	if c.recording_id == '' || c.clock_domain == .unset || c.order == .unset
		|| c.auth_mode == .unset || c.max_frames <= 0 || c.max_payload_bytes <= 0
		|| c.max_journal_bytes == 0 || c.durability == .unset || i64(c.max_gap) < 0 {
		return errors.new_literal(err_invalid_config, .invalid_input, 'invalid recording config')
	}
	robotics.validate_clock_domain(c.clock_domain, c.clock_domain_id) or {
		errors.destroy_error(err)
		return errors.new_literal(err_invalid_config, .invalid_input, 'invalid recording clock_domain_id for clock_domain')
	}
	c.schema_version.validate() or {
		errors.destroy_error(err)
		return errors.new_literal(err_invalid_config, .invalid_input, 'invalid recording schema version')
	}
}

// validate enforces all non-empty/positive bounds, valid clock domain/id pair (reserving bits 62..63
// on external_device and monotonic_manual for injective monotonic replay rehydration), valid schema
// version, non-unset policies, and non-negative max_gap.
pub fn (c RecordingConfig) validate() ! {
	c.validate_base()!
	if (c.clock_domain == .external_device || c.clock_domain == .monotonic_manual)
		&& (c.clock_domain_id & replayed_monotonic_domain_mask) != 0 {
		return errors.new_literal(err_invalid_config, .invalid_input, 'recording clock_domain_id uses reserved monotonic replay bits (62..63)')
	}
}

// ReplayReport summarizes frames replayed, sequence/time gaps, divergences, and digest/auth verification.
// Call destroy() idempotently under -gc none.
pub struct ReplayReport {
mut:
	recording_id_val string
	frames_val       u64
	seq_gaps_val     u64
	time_gaps_val    u64
	max_gap_ns_val   u64
	divergences_val  u64
	auth_val         bool
	digest_ok_val    bool
	digest_val       inspect.Digest
	initialized      bool
}

// is_valid reports whether r is initialized and not destroyed.
pub fn (r &ReplayReport) is_valid() bool {
	return r.initialized
}

// frames_replayed returns the number of SensorFrames yielded by the cursor.
pub fn (r &ReplayReport) frames_replayed() u64 {
	return r.frames_val
}

// sequence_gaps returns the count of non-contiguous sequence jumps observed.
pub fn (r &ReplayReport) sequence_gaps() u64 {
	return r.seq_gaps_val
}

// time_gaps returns the count of inter-frame time deltas exceeding RecordingConfig.max_gap.
pub fn (r &ReplayReport) time_gaps() u64 {
	return r.time_gaps_val
}

// max_gap_ns returns the largest observed inter-frame gap in nanoseconds.
pub fn (r &ReplayReport) max_gap_ns() u64 {
	return r.max_gap_ns_val
}

// divergences returns the count of detected replay divergences.
pub fn (r &ReplayReport) divergences() u64 {
	return r.divergences_val
}

// is_authenticated reports whether every replayed record passed HMAC-SHA256 verification.
pub fn (r &ReplayReport) is_authenticated() bool {
	return r.auth_val
}

// is_digest_verified reports whether every replayed payload matched its recorded SHA-256 digest.
pub fn (r &ReplayReport) is_digest_verified() bool {
	return r.digest_ok_val
}

// recording_digest returns the SHA-256 Digest of the recording.
pub fn (r &ReplayReport) recording_digest() inspect.Digest {
	return r.digest_val
}

// destroy releases owned strings idempotently under -gc none.
pub fn (mut r ReplayReport) destroy() {
	if !r.initialized {
		return
	}
	r.initialized = false
	if r.recording_id_val != '' {
		unsafe { r.recording_id_val.free() }
	}
	r = ReplayReport{}
}

struct RecordingState {
	cfg RecordingConfig
mut:
	instance_id        u64
	mtx                sync.Mutex
	j                  journal.Journal
	auth_key           []u8
	count              int
	last_seq           u64
	last_time          provenance.SampleTime
	last_obs_mono      u64
	has_last           bool
	digest             inspect.Digest
	full_record_digest inspect.Digest
	closed             bool
	legacy_read_only   bool
}

// Recording is a mutex-guarded durable journal of stamped robotics.SensorFrames.
// Single owner (heap-stable mutex handle); call destroy() idempotently under -gc none.
pub struct Recording {
mut:
	state &RecordingState = unsafe { nil }
}

const replay_magic_v1 = [u8(`R`), `P`, `F`, `1`]!
const replay_magic_v2 = [u8(`R`), `P`, `F`, `2`]!

fn replay_codec_limits(max_bytes int) codec.Limits {
	lim := if max_bytes < 64 { u64(64) } else { u64(max_bytes) }
	return codec.Limits{
		max_frame_bytes:   lim
		max_nesting_depth: 4
		max_elements:      64
		max_string_bytes:  lim
	}
}

fn replay_journal_config(cfg RecordingConfig) !journal.JournalConfig {
	overhead := u64(journal.journal_file_header_bytes + journal.record_overhead_bytes)
	if cfg.max_journal_bytes <= overhead {
		return errors.new_literal(err_invalid_config, .invalid_input, 'max_journal_bytes too small for journal header and record overhead')
	}
	avail := cfg.max_journal_bytes - overhead
	desired := u64(cfg.max_payload_bytes) + u64(2048)
	max_rec := if desired <= avail { desired } else { avail }
	if max_rec < u64(cfg.max_payload_bytes) {
		return errors.new_literal(err_invalid_config, .invalid_input, 'max_journal_bytes too small for max_payload_bytes')
	}
	return journal.JournalConfig{
		durability:       cfg.durability
		checksum:         .crc32c
		recovery:         .strict_fail
		max_record_bytes: max_rec
		max_total_bytes:  cfg.max_journal_bytes
	}
}

fn validate_auth_key(mode AuthMode, auth_key []u8) ! {
	if mode == .hmac_sha256_authenticated {
		if auth_key.len < 32 {
			return errors.new_literal(err_invalid_config, .invalid_input, 'hmac_sha256_authenticated requires auth_key >= 32 bytes')
		}
	} else if mode == .unauthenticated_digest_only {
		if auth_key.len != 0 {
			return errors.new_literal(err_invalid_config, .invalid_input, 'unauthenticated_digest_only requires empty auth_key')
		}
	}
}

fn clone_bytes_noslices(src []u8) []u8 {
	if src.len == 0 {
		return []u8{}
	}
	mut out := []u8{len: src.len, cap: src.len}
	unsafe { out.flags.set(.noslices) }
	for i := 0; i < src.len; i++ {
		out[i] = src[i]
	}
	return out
}

fn check_replay_ctx(ctx &bctx.Context) ! {
	if ctx == unsafe { nil } || !ctx.is_initialized() {
		return errors.new_literal(err_invalid_input, .invalid_input, 'uninitialized context')
	}
	ctx.check() or {
		code := errors.code_of(err)
		errors.destroy_error(err)
		if code == bctx.err_canceled {
			return errors.new_literal(err_canceled, .canceled, 'replay operation canceled')
		}
		if code == bctx.err_deadline_exceeded {
			return errors.new_literal(err_deadline_exceeded, .timeout, 'replay operation deadline exceeded')
		}
		return errors.new_literal(err_invalid_input, .invalid_input, 'invalid context')
	}
}

fn translate_journal_err(err IError) IError {
	code := errors.code_of(err)
	errors.destroy_error(err)
	return match code {
		journal.err_invalid_config {
			errors.new_literal(err_invalid_config, .invalid_input, 'invalid journal configuration')
		}
		journal.err_closed {
			errors.new_literal(err_closed, .closed, 'recording journal is closed')
		}
		journal.err_limit_exceeded {
			errors.new_literal(err_limit_exceeded, .limit_exceeded, 'recording journal limit exceeded')
		}
		journal.err_corrupt_record {
			errors.new_literal(err_corrupt_recording, .corrupt, 'corrupt recording journal record')
		}
		journal.err_canceled {
			errors.new_literal(err_canceled, .canceled, 'recording operation canceled')
		}
		journal.err_deadline_exceeded {
			errors.new_literal(err_deadline_exceeded, .timeout, 'recording operation deadline exceeded')
		}
		else {
			errors.new_literal(err_io_failed, .unavailable, 'recording journal i/o failed')
		}
	}
}

fn chain_recording_digest(prev inspect.Digest, frame_digest inspect.Digest) inspect.Digest {
	mut buf := []u8{len: 64, cap: 64}
	unsafe { buf.flags.set(.noslices) }
	defer {
		unsafe { buf.free() }
	}
	pb := prev.bytes()
	fb := frame_digest.bytes()
	for i := 0; i < 32; i++ {
		buf[i] = pb[i]
		buf[32 + i] = fb[i]
	}
	return inspect.sha256_bytes(buf)
}

fn write_sample_time(mut w codec.Writer, st provenance.SampleTime) ! {
	w.write_u8(u8(st.domain()))!
	w.write_u64_le(st.domain_id())!
	if m := st.monotonic_ns() {
		w.write_u8(u8(1))!
		w.write_u64_le(m)!
	} else {
		w.write_u8(u8(0))!
		w.write_u64_le(u64(0))!
	}
	if wt := st.wall() {
		w.write_u8(u8(1))!
		w.write_i64(wt.unix_seconds())!
		w.write_i32(i32(wt.nanoseconds()))!
		w.write_i32(i32(wt.offset_minutes()))!
		w.write_u8(u8(wt.offset_kind()))!
		w.write_u8(wt.frac_digits())!
		w.write_u8(u8(wt.source()))!
	} else {
		w.write_u8(u8(0))!
		w.write_i64(i64(0))!
		w.write_i32(i32(0))!
		w.write_i32(i32(0))!
		w.write_u8(u8(0))!
		w.write_u8(u8(0))!
		w.write_u8(u8(0))!
	}
}

struct DecodedSampleTime {
	domain        provenance.ClockDomain
	domain_id     u64
	has_mono      bool
	mono_ns       u64
	has_wall      bool
	wall_sec      i64
	wall_nsec     i32
	wall_off_min  i32
	wall_off_kind clock.OffsetKind
	wall_frac_dig u8
	wall_source   clock.TimeSource
	is_v1         bool
}

fn read_sample_time_raw(mut r codec.Reader, is_v2 bool) !DecodedSampleTime {
	dom_u8 := r.read_u8()!
	dom_id := r.read_u64_le()!
	has_mono_u8 := r.read_u8()!
	mono_ns := r.read_u64_le()!
	has_wall_u8 := r.read_u8()!
	wall_sec := r.read_i64()!
	wall_nsec := r.read_i32()!
	if has_mono_u8 > u8(1) || has_wall_u8 > u8(1) {
		return errors.new_literal(err_corrupt_recording, .corrupt, 'invalid sample time presence flag in record')
	}
	if has_mono_u8 == u8(0) && mono_ns != 0 {
		return errors.new_literal(err_corrupt_recording, .corrupt, 'non-zero absent monotonic ticks in record')
	}
	if has_wall_u8 == u8(0) && (wall_sec != 0 || wall_nsec != 0) {
		return errors.new_literal(err_corrupt_recording, .corrupt, 'non-zero absent wall fields in record')
	}
	dom := match dom_u8 {
		1 { provenance.ClockDomain.monotonic_local }
		2 { provenance.ClockDomain.monotonic_manual }
		3 { provenance.ClockDomain.wall_utc }
		4 { provenance.ClockDomain.external_device }
		else {
			return errors.new_literal(err_corrupt_recording, .corrupt, 'invalid clock domain in record')
		}
	}
	mut wall_off_min := i32(0)
	mut okind := clock.OffsetKind.utc_z
	mut wall_fdig := u8(9)
	mut tsrc := if dom == .wall_utc {
		clock.TimeSource.system_utc
	} else {
		clock.TimeSource.manual
	}
	if is_v2 {
		wall_off_min = r.read_i32()!
		wall_ok_u8 := r.read_u8()!
		wall_fdig = r.read_u8()!
		wall_src_u8 := r.read_u8()!
		if has_wall_u8 == u8(1) {
			okind = match wall_ok_u8 {
				0 { clock.OffsetKind.utc_z }
				1 { clock.OffsetKind.fixed_offset }
				2 { clock.OffsetKind.unknown_local }
				else {
					return errors.new_literal(err_corrupt_recording, .corrupt, 'invalid wall offset_kind in record')
				}
			}
			tsrc = match wall_src_u8 {
				1 { clock.TimeSource.system_utc }
				2 { clock.TimeSource.system_local }
				3 { clock.TimeSource.manual }
				else {
					return errors.new_literal(err_corrupt_recording, .corrupt, 'invalid wall time source in record')
				}
			}
		} else if wall_off_min != 0 || wall_ok_u8 != 0 || wall_fdig != 0 || wall_src_u8 != 0 {
			return errors.new_literal(err_corrupt_recording, .corrupt, 'non-zero absent wall metadata in record')
		}
	}
	return DecodedSampleTime{
		domain:        dom
		domain_id:     dom_id
		has_mono:      has_mono_u8 != 0
		mono_ns:       mono_ns
		has_wall:      has_wall_u8 != 0
		wall_sec:      wall_sec
		wall_nsec:     wall_nsec
		wall_off_min:  wall_off_min
		wall_off_kind: okind
		wall_frac_dig: wall_fdig
		wall_source:   tsrc
		is_v1:         !is_v2
	}
}

struct DecodedFrameRaw {
	sensor_id      string
	frame_name     string
	source_id      string
	obs            DecodedSampleTime
	recv           DecodedSampleTime
	sequence       u64
	q_status       quality.Status
	q_reason       quality.Reason
	q_flags        u32
	dim_len        i8
	dim_mass       i8
	dim_time       i8
	dim_cur        i8
	dim_temp       i8
	dim_amt        i8
	dim_lum        i8
	dim_info       i8
	unit_scale     f64
	unit_offset    f64
	payload_digest [32]u8
	payload_start  int
	payload_len    int
}

fn decode_frame_raw(body []u8) !DecodedFrameRaw {
	return decode_frame_raw_inner(body) or {
		if errors.code_of(err) == err_corrupt_recording {
			return err
		}
		errors.destroy_error(err)
		return errors.new_literal(err_corrupt_recording, .corrupt, 'corrupt or truncated replay frame')
	}
}

fn decode_frame_raw_inner(body []u8) !DecodedFrameRaw {
	if body.len < 64 {
		return errors.new_literal(err_corrupt_recording, .corrupt, 'truncated replay frame')
	}
	mut r := &codec.Reader{}
	unsafe {
		*r = codec.new_reader(body, .little, replay_codec_limits(body.len)) or {
			errors.destroy_error(err)
			free(r)
			return errors.new_literal(err_corrupt_recording, .corrupt, 'invalid replay frame reader')
		}
	}
	defer {
		unsafe { free(r) }
	}
	m0 := r.read_u8()!
	m1 := r.read_u8()!
	m2 := r.read_u8()!
	m3 := r.read_u8()!
	is_v2 := m0 == replay_magic_v2[0] && m1 == replay_magic_v2[1] && m2 == replay_magic_v2[2]
		&& m3 == replay_magic_v2[3]
	is_v1 := m0 == replay_magic_v1[0] && m1 == replay_magic_v1[1] && m2 == replay_magic_v1[2]
		&& m3 == replay_magic_v1[3]
	if !is_v2 && !is_v1 {
		return errors.new_literal(err_corrupt_recording, .corrupt, 'invalid replay frame magic')
	}
	sensor_id_bytes := r.read_length_prefixed_view()!
	frame_name_bytes := r.read_length_prefixed_view()!
	source_id_bytes := r.read_length_prefixed_view()!
	obs := read_sample_time_raw(mut r, is_v2)!
	recv := read_sample_time_raw(mut r, is_v2)!
	seq := r.read_u64_le()!
	qs_u8 := r.read_u8()!
	qr_u8 := r.read_u8()!
	qf := r.read_u32_le()!
	d_len := i8(r.read_u8()!)
	d_mass := i8(r.read_u8()!)
	d_time := i8(r.read_u8()!)
	d_cur := i8(r.read_u8()!)
	d_temp := i8(r.read_u8()!)
	d_amt := i8(r.read_u8()!)
	d_lum := i8(r.read_u8()!)
	d_info := i8(r.read_u8()!)
	u_scale := r.read_f64()!
	u_offset := r.read_f64()!
	dig_view := r.read_bytes_view(32)!
	plen := int(r.read_u32_le()!)
	if plen < 0 || r.remaining() != plen {
		return errors.new_literal(err_corrupt_recording, .corrupt, 'replay frame payload length mismatch')
	}
	pstart := r.position()
	qs := match qs_u8 {
		1 { quality.Status.valid }
		2 { quality.Status.uncertain }
		3 { quality.Status.stale }
		4 { quality.Status.unknown }
		5 { quality.Status.bad }
		else {
			return errors.new_literal(err_corrupt_recording, .corrupt, 'invalid quality status')
		}
	}
	qr := match qr_u8 {
		0 { quality.Reason.unset }
		1 { quality.Reason.ok }
		2 { quality.Reason.no_data }
		3 { quality.Reason.expired }
		4 { quality.Reason.sensor_fault }
		5 { quality.Reason.out_of_range }
		6 { quality.Reason.saturated }
		7 { quality.Reason.uncalibrated }
		8 { quality.Reason.comm_loss }
		9 { quality.Reason.clock_skew }
		10 { quality.Reason.substituted }
		11 { quality.Reason.insufficient_samples }
		12 { quality.Reason.model_diverged }
		else {
			return errors.new_literal(err_corrupt_recording, .corrupt, 'invalid quality reason')
		}
	}
	mut pdig := [32]u8{}
	for i := 0; i < 32; i++ {
		pdig[i] = dig_view[i]
	}
	return DecodedFrameRaw{
		sensor_id:      if sensor_id_bytes.len > 0 { sensor_id_bytes.bytestr() } else { '' }
		frame_name:     if frame_name_bytes.len > 0 { frame_name_bytes.bytestr() } else { '' }
		source_id:      if source_id_bytes.len > 0 { source_id_bytes.bytestr() } else { '' }
		obs:            obs
		recv:           recv
		sequence:       seq
		q_status:       qs
		q_reason:       qr
		q_flags:        qf
		dim_len:        d_len
		dim_mass:       d_mass
		dim_time:       d_time
		dim_cur:        d_cur
		dim_temp:       d_temp
		dim_amt:        d_amt
		dim_lum:        d_lum
		dim_info:       d_info
		unit_scale:     u_scale
		unit_offset:    u_offset
		payload_digest: pdig
		payload_start:  pstart
		payload_len:    plen
	}
}

fn write_str_lp(mut w codec.Writer, s string) ! {
	w.write_uvarint(u64(s.len))!
	for i := 0; i < s.len; i++ {
		w.write_u8(s[i])!
	}
}

fn compute_record_hmac(auth_key []u8, recording_id string, schema_ver schema.SchemaVersion, record_index u64, body []u8, mut mac []u8) ! {
	header_len := 8 + 4 + recording_id.len + 4 + 4 + 8
	total_len := header_len + body.len
	mut buf := []u8{len: total_len, cap: total_len}
	unsafe { buf.flags.set(.noslices) }
	defer {
		unsafe { buf.free() }
	}
	mut w := codec.new_writer_into(mut buf, .little, replay_codec_limits(total_len + 64)) or {
		errors.destroy_error(err)
		return errors.new_literal(err_io_failed, .unavailable, 'failed to init hmac buffer')
	}
	mac_tag := 'RPF1-MAC'
	for i := 0; i < mac_tag.len; i++ {
		w.write_u8(mac_tag[i])!
	}
	w.write_u32_le(u32(recording_id.len))!
	for i := 0; i < recording_id.len; i++ {
		w.write_u8(recording_id[i])!
	}
	w.write_u32_le(schema_ver.major)!
	w.write_u32_le(schema_ver.minor)!
	w.write_u64_le(record_index)!
	w.write_bytes(body)!
	written := w.written_len()
	primitives.hmac_sha256_into(auth_key, unsafe { buf[..written] }, mut mac) or {
		errors.destroy_error(err)
		return errors.new_literal(err_io_failed, .unavailable, 'hmac_sha256_into failed')
	}
}

fn encode_frame_record(frame &robotics.SensorFrame, recording_id string, schema_ver schema.SchemaVersion, record_index u64, auth_mode AuthMode, auth_key []u8) ![]u8 {
	frame_str := frame.frame().name()
	defer {
		unsafe { frame_str.free() }
	}
	src_id := frame.source_view().id
	sid := frame.sensor_id()
	payload := frame.payload_view()
	body_cap := 4 + (10 + sid.len) + (10 + frame_str.len) + (10 + src_id.len) + 38 + 38 + 8 +
		6 + 8 + 16 + 32 + 4 + payload.len
	total_cap := if auth_mode == .hmac_sha256_authenticated { body_cap + 32 } else { body_cap }
	mut out := []u8{len: total_cap, cap: total_cap}
	unsafe { out.flags.set(.noslices) }
	mut ok := false
	defer {
		if !ok {
			unsafe { out.free() }
		}
	}
	mut w := codec.new_writer_into(mut out, .little, replay_codec_limits(total_cap)) or {
		errors.destroy_error(err)
		return errors.new_literal(err_invalid_input, .invalid_input, 'failed to init replay frame encoder')
	}
	w.write_u8(replay_magic_v2[0])!
	w.write_u8(replay_magic_v2[1])!
	w.write_u8(replay_magic_v2[2])!
	w.write_u8(replay_magic_v2[3])!
	write_str_lp(mut w, sid)!
	write_str_lp(mut w, frame_str)!
	write_str_lp(mut w, src_id)!
	write_sample_time(mut w, frame.observed_at())!
	write_sample_time(mut w, frame.received_at())!
	w.write_u64_le(frame.sequence())!
	q := frame.quality()
	w.write_u8(u8(q.status()))!
	w.write_u8(u8(q.reason()))!
	w.write_u32_le(q.flags())!
	u := frame.unit()
	dim := u.dimension()
	w.write_u8(u8(dim.length))!
	w.write_u8(u8(dim.mass))!
	w.write_u8(u8(dim.time))!
	w.write_u8(u8(dim.current))!
	w.write_u8(u8(dim.temperature))!
	w.write_u8(u8(dim.amount))!
	w.write_u8(u8(dim.luminous))!
	w.write_u8(u8(dim.information))!
	w.write_f64(u.scale())!
	w.write_f64(u.offset())!
	dig := frame.payload_digest().bytes()
	for i := 0; i < 32; i++ {
		w.write_u8(dig[i])!
	}
	w.write_u32_le(u32(payload.len))!
	w.write_bytes(payload)!
	written := w.written_len()
	if auth_mode == .hmac_sha256_authenticated {
		mut mac := []u8{len: 32, cap: 32}
		unsafe { mac.flags.set(.noslices) }
		defer {
			unsafe { mac.free() }
		}
		compute_record_hmac(auth_key, recording_id, schema_ver, record_index, unsafe { out[..written] }, mut
			mac)!
		for i := 0; i < 32; i++ {
			out[written + i] = mac[i]
		}
		unsafe {
			out.len = written + 32
		}
	} else {
		unsafe {
			out.len = written
		}
	}
	ok = true
	return out
}

fn reconstruct_sample_time(raw DecodedSampleTime) !provenance.SampleTime {
	if raw.domain == .wall_utc {
		if !raw.has_wall || raw.has_mono || raw.domain_id != 0 {
			return errors.new_literal(err_corrupt_recording, .corrupt, 'wall_utc sample time missing wall timestamp or invalid metadata')
		}
		wall_ts := clock.new_timestamp(raw.wall_sec, int(raw.wall_nsec), int(raw.wall_off_min),
			raw.wall_off_kind, raw.wall_frac_dig, raw.wall_source) or {
			errors.destroy_error(err)
			return errors.new_literal(err_corrupt_recording, .corrupt, 'invalid wall_utc timestamp')
		}
		return provenance.from_wall(wall_ts) or {
			errors.destroy_error(err)
			return errors.new_literal(err_corrupt_recording, .corrupt, 'invalid wall_utc sample time')
		}
	}
	if raw.domain == .external_device {
		if !raw.has_mono || raw.domain_id == 0
			|| (!raw.is_v1 && (raw.domain_id & replayed_monotonic_domain_mask) != 0) {
			return errors.new_literal(err_corrupt_recording, .corrupt, 'invalid external_device sample time metadata')
		}
		if raw.has_wall {
			wall_ts := clock.new_timestamp(raw.wall_sec, int(raw.wall_nsec), int(raw.wall_off_min),
				raw.wall_off_kind, raw.wall_frac_dig, raw.wall_source) or {
				errors.destroy_error(err)
				return errors.new_literal(err_corrupt_recording, .corrupt, 'invalid external_device wall timestamp')
			}
			return provenance.from_device_clock_with_wall(raw.domain_id, raw.mono_ns,
				wall_ts) or {
				errors.destroy_error(err)
				return errors.new_literal(err_corrupt_recording, .corrupt, 'invalid external_device+wall sample time')
			}
		}
		return provenance.from_device_clock(raw.domain_id, raw.mono_ns) or {
			errors.destroy_error(err)
			return errors.new_literal(err_corrupt_recording, .corrupt, 'invalid external_device sample time')
		}
	}
	if !raw.has_mono {
		return errors.new_literal(err_corrupt_recording, .corrupt, 'monotonic sample time missing monotonic ticks')
	}
	if raw.domain == .monotonic_local && raw.domain_id != 0 {
		return errors.new_literal(err_corrupt_recording, .corrupt, 'invalid monotonic_local domain_id')
	}
	if raw.domain == .monotonic_manual
		&& (raw.domain_id == 0 || (raw.domain_id & replayed_monotonic_domain_mask) != 0) {
		return errors.new_literal(err_corrupt_recording, .corrupt, 'invalid monotonic_manual domain_id')
	}
	// Deterministically and injectively map non-portable process monotonic domains
	// into the reserved top-2-bit external_device namespace (top 2 bits are forbidden
	// for external_device and monotonic_manual inputs) so consecutive replayed frames
	// and repeated replays share an identical, collision-free ClockDomain/domain_id.
	mapped_id := if raw.domain == .monotonic_local {
		replayed_monotonic_local_domain_id
	} else {
		replayed_monotonic_manual_prefix | raw.domain_id
	}
	if raw.has_wall {
		wall_ts := clock.new_timestamp(raw.wall_sec, int(raw.wall_nsec), int(raw.wall_off_min),
			raw.wall_off_kind, raw.wall_frac_dig, raw.wall_source) or {
			errors.destroy_error(err)
			return errors.new_literal(err_corrupt_recording, .corrupt, 'invalid monotonic wall timestamp')
		}
		return provenance.from_device_clock_with_wall(mapped_id, raw.mono_ns, wall_ts) or {
			errors.destroy_error(err)
			return errors.new_literal(err_corrupt_recording, .corrupt, 'invalid replayed monotonic+wall sample time')
		}
	}
	return provenance.from_device_clock(mapped_id, raw.mono_ns) or {
		errors.destroy_error(err)
		return errors.new_literal(err_corrupt_recording, .corrupt, 'invalid replayed monotonic sample time')
	}
}

fn reconstruct_obs_recv_times(obs_raw DecodedSampleTime, recv_raw DecodedSampleTime) !(provenance.SampleTime, provenance.SampleTime) {
	if recv_raw.domain != obs_raw.domain || recv_raw.domain_id != obs_raw.domain_id {
		return errors.new_literal(err_clock_domain_mismatch, .conflict, 'observed_at and received_at clock domain mismatch')
	}
	obs_t := reconstruct_sample_time(obs_raw)!
	recv_t := reconstruct_sample_time(recv_raw)!
	cmp := obs_t.compare_in_domain(recv_t) or {
		errors.destroy_error(err)
		return errors.new_literal(err_clock_domain_mismatch, .conflict, 'observed_at and received_at domain comparison failed')
	}
	if cmp > 0 {
		return errors.new_literal(err_corrupt_recording, .corrupt, 'received_at precedes observed_at in recording')
	}
	return obs_t, recv_t
}

fn fixed32_equal(a [32]u8, b [32]u8) bool {
	for i := 0; i < 32; i++ {
		if a[i] != b[i] {
			return false
		}
	}
	return true
}

struct RecoveredJournalSummary {
	count              int
	last_seq           u64
	last_time          provenance.SampleTime
	last_obs_mono      u64
	has_last           bool
	digest             inspect.Digest
	full_record_digest inspect.Digest
}

fn next_journal_offset(cur_offset u64, payload_len int) !u64 {
	if payload_len < 0 {
		return errors.new_literal(err_corrupt_recording, .corrupt, 'negative journal payload length')
	}
	step := memory.checked_add_u64(u64(journal.record_overhead_bytes), u64(payload_len)) or {
		errors.destroy_error(err)
		return errors.new_literal(err_corrupt_recording, .corrupt, 'journal record size overflow')
	}
	next_off := memory.checked_add_u64(cur_offset, step) or {
		errors.destroy_error(err)
		return errors.new_literal(err_corrupt_recording, .corrupt, 'journal offset overflow')
	}
	return next_off
}

fn scan_recovered_journal(mut j journal.Journal, cfg RecordingConfig, require_all_v1 bool) !RecoveredJournalSummary {
	mut count := 0
	mut last_seq := u64(0)
	mut last_time := provenance.SampleTime{}
	mut last_obs_mono := u64(0)
	mut has_last := false
	mut dig := inspect.sha256_bytes([]u8{})
	mut full_dig := inspect.sha256_bytes([]u8{})
	total := j.last_seq()
	if total == 0 {
		return RecoveredJournalSummary{
			count:              count
			last_seq:           last_seq
			last_time:          last_time
			last_obs_mono:      last_obs_mono
			has_last:           has_last
			digest:             dig
			full_record_digest: full_dig
		}
	}
	if total > u64(cfg.max_frames) {
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'recovered journal frame count exceeds max_frames')
	}
	mut offset := u64(journal.journal_file_header_bytes)
	for s := u64(1); s <= total; s++ {
		mut rec := j.read_at(offset) or {
			return translate_journal_err(err)
		}
		if rec.kind() != .event || rec.seq() != s {
			rec.destroy()
			return errors.new_literal(err_corrupt_recording, .corrupt, 'recovered journal sequence or kind mismatch')
		}
		mut raw := rec.payload_view()
		offset = next_journal_offset(offset, raw.len) or {
			rec.destroy()
			return err
		}
		mut body := raw
		if cfg.auth_mode == .hmac_sha256_authenticated {
			if raw.len < 32 {
				rec.destroy()
				return errors.new_literal(err_corrupt_recording, .corrupt, 'truncated authenticated record')
			}
			body = raw[..raw.len - 32]
		}
		df := decode_frame_raw(body) or {
			rec.destroy()
			return err
		}
		if require_all_v1 && !df.obs.is_v1 {
			unsafe {
				df.sensor_id.free()
				df.frame_name.free()
				df.source_id.free()
			}
			rec.destroy()
			return errors.new_literal(err_corrupt_recording, .corrupt, 'legacy RPF1 recovery encountered non-RPF1 record')
		}
		frame_ok := spatial.new_frame_id(df.frame_name) or {
			errors.destroy_error(err)
			unsafe {
				df.sensor_id.free()
				df.frame_name.free()
				df.source_id.free()
			}
			rec.destroy()
			return errors.new_literal(err_corrupt_recording, .corrupt, 'invalid frame_id in recovered replay record')
		}
		_ = frame_ok
		if df.sensor_id == '' || df.source_id == '' {
			unsafe {
				df.sensor_id.free()
				df.frame_name.free()
				df.source_id.free()
			}
			rec.destroy()
			return errors.new_literal(err_corrupt_recording, .corrupt, 'empty sensor_id or source_id in recovered replay record')
		}
		mut tmp_src := provenance.new_source(df.source_id) or {
			errors.destroy_error(err)
			unsafe {
				df.sensor_id.free()
				df.frame_name.free()
				df.source_id.free()
			}
			rec.destroy()
			return errors.new_literal(err_corrupt_recording, .corrupt, 'invalid source_id in recovered replay record')
		}
		tmp_src.destroy()
		unsafe {
			df.sensor_id.free()
			df.frame_name.free()
			df.source_id.free()
		}
		_ = quality.new_quality(df.q_status, df.q_reason, df.q_flags) or {
			errors.destroy_error(err)
			rec.destroy()
			return errors.new_literal(err_corrupt_recording, .corrupt, 'invalid quality in recovered replay record')
		}
		dim := units.Dimension{
			length:      df.dim_len
			mass:        df.dim_mass
			time:        df.dim_time
			current:     df.dim_cur
			temperature: df.dim_temp
			amount:      df.dim_amt
			luminous:    df.dim_lum
			information: df.dim_info
		}
		_ = units.new_unit(dim, df.unit_scale, df.unit_offset) or {
			errors.destroy_error(err)
			rec.destroy()
			return errors.new_literal(err_corrupt_recording, .corrupt, 'invalid unit in recovered replay record')
		}
		if df.obs.domain != cfg.clock_domain || df.obs.domain_id != cfg.clock_domain_id {
			rec.destroy()
			return errors.new_literal(err_clock_domain_mismatch, .conflict, 'recovered record clock domain mismatches recording')
		}
		if df.payload_len > cfg.max_payload_bytes {
			rec.destroy()
			return errors.new_literal(err_corrupt_recording, .corrupt, 'recovered payload exceeds max_payload_bytes')
		}
		payload_slice := unsafe { body[df.payload_start..df.payload_start + df.payload_len] }
		calc_dig := inspect.sha256_bytes(payload_slice)
		if !fixed32_equal(calc_dig.bytes(), df.payload_digest) {
			rec.destroy()
			return errors.new_literal(err_corrupt_recording, .corrupt, 'recovered payload digest mismatch')
		}
		obs_time, _ := reconstruct_obs_recv_times(df.obs, df.recv) or {
			rec.destroy()
			return err
		}
		if has_last {
			if cfg.order == .recorded_sequence {
				if df.sequence <= last_seq {
					rec.destroy()
					return errors.new_literal(err_order_violation, .conflict, 'recovered record sequence order violation')
				}
			} else if cfg.order == .observed_time_monotonic {
				if cfg.clock_domain == .monotonic_manual || cfg.clock_domain == .monotonic_local {
					if df.obs.mono_ns < last_obs_mono {
						rec.destroy()
						return errors.new_literal(err_order_violation, .conflict, 'recovered record monotonic order violation')
					}
				} else {
					cmp := last_time.compare_in_domain(obs_time) or {
						errors.destroy_error(err)
						rec.destroy()
						return errors.new_literal(err_clock_domain_mismatch, .conflict, 'recovered record timestamp comparison failed')
					}
					if cmp > 0 {
						rec.destroy()
						return errors.new_literal(err_order_violation, .conflict, 'recovered record timestamp order violation')
					}
				}
			}
		}
		dig = chain_recording_digest(dig, calc_dig)
		full_dig = chain_recording_digest(full_dig, inspect.sha256_bytes(raw))
		last_seq = df.sequence
		last_time = obs_time
		last_obs_mono = df.obs.mono_ns
		has_last = true
		count++
		rec.destroy()
	}
	return RecoveredJournalSummary{
		count:              count
		last_seq:           last_seq
		last_time:          last_time
		last_obs_mono:      last_obs_mono
		has_last:           has_last
		digest:             dig
		full_record_digest: full_dig
	}
}

// open_recording_memory opens an in-memory Recording (auth_key must be >= 32 bytes for .hmac_sha256_authenticated, empty otherwise).
pub fn open_recording_memory(cfg RecordingConfig, auth_key []u8) !Recording {
	cfg.validate()!
	validate_auth_key(cfg.auth_mode, auth_key)!
	jcfg := replay_journal_config(cfg)!
	mut j := journal.open_memory(jcfg) or {
		return translate_journal_err(err)
	}
	mut cloned_key := clone_bytes_noslices(auth_key)
	mut ok := false
	defer {
		if !ok {
			if cloned_key.len > 0 {
				memory.zeroize_bytes(mut cloned_key)
			}
			unsafe { cloned_key.free() }
			j.destroy()
		}
	}
	inst_id := next_recording_instance_id()!
	empty_dig := inspect.sha256_bytes([]u8{})
	mut st := &RecordingState{
		cfg:                RecordingConfig{
			recording_id:      cfg.recording_id.clone()
			schema_version:    cfg.schema_version
			clock_domain:      cfg.clock_domain
			clock_domain_id:   cfg.clock_domain_id
			order:             cfg.order
			auth_mode:         cfg.auth_mode
			max_frames:        cfg.max_frames
			max_payload_bytes: cfg.max_payload_bytes
			max_journal_bytes: cfg.max_journal_bytes
			durability:        cfg.durability
			max_gap:           cfg.max_gap
		}
		instance_id:        inst_id
		j:                  j
		auth_key:           cloned_key
		digest:             empty_dig
		full_record_digest: empty_dig
	}
	st.mtx.init()
	ok = true
	return Recording{
		state: st
	}
}

// open_recording_file opens or recovers a file-backed Recording on storage.journal.Journal.
pub fn open_recording_file(path string, cfg RecordingConfig, auth_key []u8) !Recording {
	cfg.validate()!
	validate_auth_key(cfg.auth_mode, auth_key)!
	if path == '' {
		return errors.new_literal(err_invalid_input, .invalid_input, 'recording file path must not be empty')
	}
	jcfg := replay_journal_config(cfg)!
	mut j := journal.open_file(path, jcfg) or {
		return translate_journal_err(err)
	}
	mut cloned_key := clone_bytes_noslices(auth_key)
	mut ok := false
	defer {
		if !ok {
			if cloned_key.len > 0 {
				memory.zeroize_bytes(mut cloned_key)
			}
			unsafe { cloned_key.free() }
			j.destroy()
		}
	}
	rec_sum := scan_recovered_journal(mut j, cfg, false)!
	inst_id := next_recording_instance_id()!
	mut st := &RecordingState{
		cfg:                RecordingConfig{
			recording_id:      cfg.recording_id.clone()
			schema_version:    cfg.schema_version
			clock_domain:      cfg.clock_domain
			clock_domain_id:   cfg.clock_domain_id
			order:             cfg.order
			auth_mode:         cfg.auth_mode
			max_frames:        cfg.max_frames
			max_payload_bytes: cfg.max_payload_bytes
			max_journal_bytes: cfg.max_journal_bytes
			durability:        cfg.durability
			max_gap:           cfg.max_gap
		}
		instance_id:        inst_id
		j:                  j
		auth_key:           cloned_key
		count:              rec_sum.count
		last_seq:           rec_sum.last_seq
		last_time:          rec_sum.last_time
		last_obs_mono:      rec_sum.last_obs_mono
		has_last:           rec_sum.has_last
		digest:             rec_sum.digest
		full_record_digest: rec_sum.full_record_digest
		legacy_read_only:   false
	}
	st.mtx.init()
	ok = true
	return Recording{
		state: st
	}
}

fn build_legacy_rpf1_recording(mut j journal.Journal, cfg RecordingConfig, auth_key []u8) !Recording {
	mut cloned_key := clone_bytes_noslices(auth_key)
	mut ok := false
	defer {
		if !ok {
			if cloned_key.len > 0 {
				memory.zeroize_bytes(mut cloned_key)
			}
			unsafe { cloned_key.free() }
			j.destroy()
		}
	}
	rec_sum := scan_recovered_journal(mut j, cfg, true)!
	if rec_sum.count == 0 {
		return errors.new_literal(err_invalid_input, .invalid_input, 'legacy RPF1 recording contains no records')
	}
	inst_id := next_recording_instance_id()!
	mut st := &RecordingState{
		cfg:                RecordingConfig{
			recording_id:      cfg.recording_id.clone()
			schema_version:    cfg.schema_version
			clock_domain:      cfg.clock_domain
			clock_domain_id:   cfg.clock_domain_id
			order:             cfg.order
			auth_mode:         cfg.auth_mode
			max_frames:        cfg.max_frames
			max_payload_bytes: cfg.max_payload_bytes
			max_journal_bytes: cfg.max_journal_bytes
			durability:        cfg.durability
			max_gap:           cfg.max_gap
		}
		instance_id:        inst_id
		j:                  j
		auth_key:           cloned_key
		count:              rec_sum.count
		last_seq:           rec_sum.last_seq
		last_time:          rec_sum.last_time
		last_obs_mono:      rec_sum.last_obs_mono
		has_last:           rec_sum.has_last
		digest:             rec_sum.digest
		full_record_digest: rec_sum.full_record_digest
		legacy_read_only:   true
	}
	st.mtx.init()
	ok = true
	return Recording{
		state: st
	}
}

// open_legacy_rpf1_recording_bytes opens a read-only Recording from raw legacy v0.1.0 RPF1
// journal bytes (including previously valid high-bit external_device clock_domain_id >= 1<<62)
// for replay and migration with zero filesystem side effects; subsequent append() calls fail
// closed with err_invalid_config.
pub fn open_legacy_rpf1_recording_bytes(raw []u8, cfg RecordingConfig, auth_key []u8) !Recording {
	cfg.validate_base()!
	validate_auth_key(cfg.auth_mode, auth_key)!
	if raw.len == 0 {
		return errors.new_literal(err_invalid_input, .invalid_input, 'legacy RPF1 bytes must not be empty')
	}
	jcfg := replay_journal_config(cfg)!
	mut j := journal.open_memory_from_bytes(raw, jcfg) or {
		return translate_journal_err(err)
	}
	return build_legacy_rpf1_recording(mut j, cfg, auth_key)
}

// is_valid reports whether rec is initialized and not destroyed.
pub fn (rec &Recording) is_valid() bool {
	return rec.state != unsafe { nil }
}

// append validates domain/ordering and appends frame (with optional HMAC tag) to the journal, returning journal seq.
pub fn (mut rec Recording) append(ctx &bctx.Context, frame &robotics.SensorFrame) !u64 {
	check_replay_ctx(ctx)!
	if rec.state == unsafe { nil } {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized recording')
	}
	if frame == unsafe { nil } || !frame.is_valid() {
		return errors.new_literal(err_invalid_input, .invalid_input, 'invalid sensor frame')
	}
	rec.state.mtx.lock()
	defer {
		rec.state.mtx.unlock()
	}
	if rec.state.closed {
		return errors.new_literal(err_closed, .closed, 'recording is closed')
	}
	if rec.state.legacy_read_only {
		return errors.new_literal(err_invalid_config, .invalid_input, 'legacy RPF1 recording is read-only; migrate to a new recording')
	}
	if rec.state.count >= rec.state.cfg.max_frames
		|| frame.payload_len() > rec.state.cfg.max_payload_bytes {
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'recording frame or payload limit exceeded')
	}
	obs_at := frame.observed_at()
	if obs_at.domain() != rec.state.cfg.clock_domain
		|| obs_at.domain_id() != rec.state.cfg.clock_domain_id {
		return errors.new_literal(err_clock_domain_mismatch, .conflict, 'frame clock domain mismatches recording')
	}
	if rec.state.has_last {
		if rec.state.cfg.order == .recorded_sequence {
			if frame.sequence() <= rec.state.last_seq {
				return errors.new_literal(err_order_violation, .conflict, 'frame sequence must be strictly increasing')
			}
		} else if rec.state.cfg.order == .observed_time_monotonic {
			if rec.state.last_time.is_valid() && rec.state.last_time.same_domain(obs_at) {
				cmp := rec.state.last_time.compare_in_domain(obs_at) or {
					errors.destroy_error(err)
					return errors.new_literal(err_clock_domain_mismatch, .conflict, 'failed to compare frame timestamps')
				}
				if cmp > 0 {
					return errors.new_literal(err_order_violation, .conflict, 'frame observed_at must be monotonic')
				}
			} else if rec.state.cfg.clock_domain == .monotonic_manual
				|| rec.state.cfg.clock_domain == .monotonic_local {
				obs_mono := obs_at.monotonic_ns() or { u64(0) }
				if obs_mono < rec.state.last_obs_mono {
					return errors.new_literal(err_order_violation, .conflict, 'frame observed_at must be monotonic')
				}
			} else {
				return errors.new_literal(err_clock_domain_mismatch, .conflict, 'failed to compare frame timestamps')
			}
		}
	}
	mut rec_bytes := encode_frame_record(frame, rec.state.cfg.recording_id, rec.state.cfg.schema_version,
		u64(rec.state.count), rec.state.cfg.auth_mode, rec.state.auth_key)!
	defer {
		unsafe { rec_bytes.free() }
	}
	meta := rec.state.j.append(rec_bytes) or {
		return translate_journal_err(err)
	}
	rec.state.count++
	rec.state.last_seq = frame.sequence()
	rec.state.last_time = obs_at
	rec.state.last_obs_mono = obs_at.monotonic_ns() or { u64(0) }
	rec.state.has_last = true
	rec.state.digest = chain_recording_digest(rec.state.digest, frame.payload_digest())
	rec.state.full_record_digest = chain_recording_digest(rec.state.full_record_digest,
		inspect.sha256_bytes(rec_bytes))
	return meta.seq
}

// sync flushes pending recording bytes according to RecordingConfig.durability.
pub fn (mut rec Recording) sync() ! {
	if rec.state == unsafe { nil } {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized recording')
	}
	rec.state.mtx.lock()
	defer {
		rec.state.mtx.unlock()
	}
	if rec.state.closed {
		return errors.new_literal(err_closed, .closed, 'recording is closed')
	}
	rec.state.j.sync() or {
		return translate_journal_err(err)
	}
}

// len returns the number of frames stored in rec.
pub fn (mut rec Recording) len() int {
	if rec.state == unsafe { nil } {
		return 0
	}
	rec.state.mtx.lock()
	n := rec.state.count
	rec.state.mtx.unlock()
	return n
}

// digest returns rec's cumulative SHA-256 Digest.
pub fn (mut rec Recording) digest() inspect.Digest {
	if rec.state == unsafe { nil } {
		return inspect.Digest{}
	}
	rec.state.mtx.lock()
	d := rec.state.digest
	rec.state.mtx.unlock()
	return d
}

// open_cursor opens a deterministic fallible ReplayCursor bound to rec's instance_id and immutable prefix length at open time.
pub fn (mut rec Recording) open_cursor(start_offset int, clock_cfg simulation.VirtualClockConfig) !ReplayCursor {
	clock_cfg.validate() or {
		errors.destroy_error(err)
		return errors.new_literal(err_invalid_input, .invalid_input, 'invalid virtual clock config')
	}
	if rec.state == unsafe { nil } {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized recording')
	}
	rec.state.mtx.lock()
	defer {
		rec.state.mtx.unlock()
	}
	if rec.state.closed {
		return errors.new_literal(err_closed, .closed, 'recording is closed')
	}
	if start_offset < 0 || start_offset > rec.state.count {
		return errors.new_literal(err_invalid_input, .invalid_input, 'start_offset out of bounds')
	}
	mut j_off := u64(0)
	if start_offset == 0 && rec.state.count > 0 {
		j_off = u64(journal.journal_file_header_bytes)
	} else if start_offset > 0 && start_offset < rec.state.count {
		mut jrec := rec.state.j.read_seq(u64(start_offset) + 1) or {
			return translate_journal_err(err)
		}
		j_off = jrec.offset()
		jrec.destroy()
	}
	vc := simulation.new_virtual_clock(clock_cfg) or {
		errors.destroy_error(err)
		return errors.new_literal(err_invalid_input, .invalid_input, 'failed to initialize virtual clock')
	}
	return ReplayCursor{
		recording_id_val: rec.state.cfg.recording_id.clone()
		bound_instance:   rec.state.instance_id
		pos_val:          start_offset
		journal_offset:   j_off
		snapshot_len:     rec.state.count
		auth_val:         rec.state.cfg.auth_mode == .hmac_sha256_authenticated
		digest_ok_val:    true
		digest_val:       rec.state.digest
		initialized:      true
		vclock_cfg:       clock_cfg
		vclock:           vc
	}
}

// close closes the underlying journal cleanly.
pub fn (mut rec Recording) close() ! {
	if rec.state == unsafe { nil } {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized recording')
	}
	rec.state.mtx.lock()
	defer {
		rec.state.mtx.unlock()
	}
	if rec.state.closed {
		return
	}
	rec.state.closed = true
	rec.state.j.close() or {
		return translate_journal_err(err)
	}
}

fn destroy_recording_state(mut st RecordingState) {
	if st.auth_key.len > 0 {
		memory.zeroize_bytes(mut st.auth_key)
	}
	unsafe { st.auth_key.free() }
	st.j.destroy()
	if st.cfg.recording_id != '' {
		unsafe { st.cfg.recording_id.free() }
	}
	st.mtx.destroy()
}

// destroy zeroizes auth_key, destroys the journal, frees owned config strings and mutex idempotently under -gc none.
pub fn (mut rec Recording) destroy() {
	if rec.state == unsafe { nil } {
		return
	}
	rec.state.mtx.lock()
	rec.state.mtx.unlock()
	destroy_recording_state(mut rec.state)
	unsafe { free(rec.state) }
	rec.state = unsafe { nil }
}

// ReplayCursor is a fallible forward cursor bound to a specific Recording instance and immutable prefix length.
// On error, position and virtual clock do not advance. Single owner; call destroy() idempotently under -gc none.
pub struct ReplayCursor {
mut:
	recording_id_val string
	bound_instance   u64
	pos_val          int
	journal_offset   u64
	snapshot_len     int
	frames_val       u64
	seq_gaps_val     u64
	time_gaps_val    u64
	max_gap_ns_val   u64
	divergences_val  u64
	has_prev         bool
	prev_seq         u64
	prev_time        provenance.SampleTime
	prev_obs_mono    u64
	auth_val         bool
	digest_ok_val    bool
	digest_val       inspect.Digest
	initialized      bool
	vclock_cfg       simulation.VirtualClockConfig
	vclock           simulation.VirtualClock
}

// is_valid reports whether c is initialized and not destroyed.
pub fn (c &ReplayCursor) is_valid() bool {
	return c.initialized
}

// position returns the next 0-based frame index to be read by c.
pub fn (c &ReplayCursor) position() int {
	return c.pos_val
}

// virtual_now_ns returns the current simulation.VirtualClock time in nanoseconds.
pub fn (c &ReplayCursor) virtual_now_ns() u64 {
	return c.vclock.now_ns()
}

fn free_decoded_frame_raw(df DecodedFrameRaw) {
	unsafe {
		if df.sensor_id != '' {
			df.sensor_id.free()
		}
		if df.frame_name != '' {
			df.frame_name.free()
		}
		if df.source_id != '' {
			df.source_id.free()
		}
	}
}

fn apply_cursor_frame_accounting(mut c ReplayCursor, max_gap time.Duration, seq u64, obs_time provenance.SampleTime, obs_mono u64, next_offset u64) {
	if c.has_prev {
		if seq > c.prev_seq && seq - c.prev_seq > 1 {
			c.seq_gaps_val++
		}
		if obs_time.same_domain(c.prev_time) {
			if delta := c.prev_time.age_at(obs_time) {
				d_ns := u64(delta)
				if d_ns > c.max_gap_ns_val {
					c.max_gap_ns_val = d_ns
				}
				if i64(delta) > i64(max_gap) {
					c.time_gaps_val++
				}
			} else {
				code := errors.code_of(err)
				errors.destroy_error(err)
				if code == provenance.err_overflow {
					// Delta exceeded max_i64 (~292 years), strictly greater than any i64 max_gap.
					// Compute exact u64 nanoseconds when representable, saturating only beyond max_u64.
					mut d_ns := max_u64
					if obs_m := obs_time.monotonic_ns() {
						if prev_m := c.prev_time.monotonic_ns() {
							if obs_m >= prev_m {
								d_ns = obs_m - prev_m
							}
						}
					} else if obs_w := obs_time.wall() {
						if prev_w := c.prev_time.wall() {
							mut sec_diff := u64(obs_w.unix_seconds()) - u64(prev_w.unix_seconds())
							mut nsec_diff := obs_w.nanoseconds() - prev_w.nanoseconds()
							if nsec_diff < 0 {
								nsec_diff += 1_000_000_000
								sec_diff -= 1
							}
							ns_per_sec := u64(1_000_000_000)
							if sec_diff <= max_u64 / ns_per_sec {
								sec_ns := sec_diff * ns_per_sec
								if u64(nsec_diff) <= max_u64 - sec_ns {
									d_ns = sec_ns + u64(nsec_diff)
								}
							}
						}
					}
					if d_ns > c.max_gap_ns_val {
						c.max_gap_ns_val = d_ns
					}
					c.time_gaps_val++
				} else {
					// Regressive timestamp under .recorded_sequence (err_future_sample) or domain error.
					c.divergences_val++
				}
			}
		} else {
			c.divergences_val++
		}
	}
	c.has_prev = true
	c.prev_seq = seq
	c.prev_time = obs_time
	c.prev_obs_mono = obs_mono
	c.journal_offset = next_offset
	c.pos_val++
	c.frames_val++
}

fn advance_cursor_vclock(mut vc simulation.VirtualClock, has_mono bool, mono_ns u64) ! {
	if has_mono && mono_ns > vc.now_ns() {
		vc.advance_to_ns(mono_ns) or {
			code := errors.code_of(err)
			errors.destroy_error(err)
			if code == simulation.err_limit_exceeded {
				return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'replay virtual clock advance exceeded max_advance_ns')
			}
			return errors.new_literal(err_invalid_input, .invalid_input, 'replay virtual clock advance failed')
		}
	}
}

// next reads and verifies the next recorded SensorFrame: returns (frame, true) on sample, (zero, false) on EOF, or !error on corruption/tampering.
pub fn (mut c ReplayCursor) next(ctx &bctx.Context, mut rec Recording) !(robotics.SensorFrame, bool) {
	if !c.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized replay cursor')
	}
	check_replay_ctx(ctx)!
	if rec.state == unsafe { nil } {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized recording')
	}
	rec.state.mtx.lock()
	defer {
		rec.state.mtx.unlock()
	}
	if rec.state.closed {
		return errors.new_literal(err_closed, .closed, 'recording is closed')
	}
	if rec.state.instance_id != c.bound_instance {
		return errors.new_literal(err_invalid_input, .invalid_input, 'replay cursor bound to different recording instance')
	}
	if c.pos_val >= c.snapshot_len {
		return robotics.SensorFrame{}, false
	}
	mut jrec := rec.state.j.read_at(c.journal_offset) or {
		return translate_journal_err(err)
	}
	defer {
		jrec.destroy()
	}
	if jrec.kind() != .event || jrec.seq() != u64(c.pos_val) + 1 {
		return errors.new_literal(err_corrupt_recording, .corrupt, 'replay journal sequence or kind mismatch')
	}
	mut raw := jrec.payload_view()
	next_offset := next_journal_offset(c.journal_offset, raw.len)!
	mut body := raw
	if rec.state.cfg.auth_mode == .hmac_sha256_authenticated {
		if raw.len < 32 {
			c.auth_val = false
			return errors.new_literal(err_auth_failed, .corrupt, 'missing hmac tag in replay record')
		}
		body = unsafe { raw[..raw.len - 32] }
		tag := unsafe { raw[raw.len - 32..] }
		mut mac := []u8{len: 32, cap: 32}
		unsafe { mac.flags.set(.noslices) }
		defer {
			unsafe { mac.free() }
		}
		compute_record_hmac(rec.state.auth_key, rec.state.cfg.recording_id, rec.state.cfg.schema_version,
			u64(c.pos_val), body, mut mac) or {
			errors.destroy_error(err)
			c.auth_val = false
			return errors.new_literal(err_auth_failed, .corrupt, 'hmac computation failed')
		}
		if !primitives.constant_time_equal(mac, tag) {
			c.auth_val = false
			c.divergences_val++
			return errors.new_literal(err_auth_failed, .corrupt, 'hmac authentication tag mismatch')
		}
	}
	df := decode_frame_raw(body)!
	defer {
		free_decoded_frame_raw(df)
	}
	if rec.state.legacy_read_only && !df.obs.is_v1 {
		return errors.new_literal(err_corrupt_recording, .corrupt, 'legacy RPF1 cursor encountered non-RPF1 record')
	}
	if df.obs.domain != rec.state.cfg.clock_domain
		|| df.obs.domain_id != rec.state.cfg.clock_domain_id {
		return errors.new_literal(err_clock_domain_mismatch, .conflict, 'replay record clock domain mismatches recording')
	}
	if df.sensor_id == '' || df.source_id == '' || df.payload_len > rec.state.cfg.max_payload_bytes {
		return errors.new_literal(err_corrupt_recording, .corrupt, 'invalid sensor_id, source_id, or payload length in replay record')
	}
	payload_slice := unsafe { body[df.payload_start..df.payload_start + df.payload_len] }
	calc_dig := inspect.sha256_bytes(payload_slice)
	if !fixed32_equal(calc_dig.bytes(), df.payload_digest) {
		c.digest_ok_val = false
		c.divergences_val++
		return errors.new_literal(err_corrupt_recording, .corrupt, 'replay payload digest mismatch')
	}
	obs_time, recv_time := reconstruct_obs_recv_times(df.obs, df.recv)!
	if c.has_prev {
		if rec.state.cfg.order == .recorded_sequence {
			if df.sequence <= c.prev_seq {
				return errors.new_literal(err_order_violation, .conflict, 'replay record sequence order violation')
			}
		} else if rec.state.cfg.order == .observed_time_monotonic {
			if rec.state.cfg.clock_domain == .monotonic_manual
				|| rec.state.cfg.clock_domain == .monotonic_local {
				if df.obs.mono_ns < c.prev_obs_mono {
					return errors.new_literal(err_order_violation, .conflict, 'replay record monotonic order violation')
				}
			} else {
				cmp := c.prev_time.compare_in_domain(obs_time) or {
					errors.destroy_error(err)
					return errors.new_literal(err_clock_domain_mismatch, .conflict, 'replay record timestamp comparison failed')
				}
				if cmp > 0 {
					return errors.new_literal(err_order_violation, .conflict, 'replay record timestamp order violation')
				}
			}
		}
	}
	frame_id := spatial.new_frame_id(df.frame_name) or {
		errors.destroy_error(err)
		return errors.new_literal(err_corrupt_recording, .corrupt, 'invalid frame_id in replay record')
	}
	qual := quality.new_quality(df.q_status, df.q_reason, df.q_flags) or {
		errors.destroy_error(err)
		return errors.new_literal(err_corrupt_recording, .corrupt, 'invalid quality in replay record')
	}
	dim := units.Dimension{
		length:      df.dim_len
		mass:        df.dim_mass
		time:        df.dim_time
		current:     df.dim_cur
		temperature: df.dim_temp
		amount:      df.dim_amt
		luminous:    df.dim_lum
		information: df.dim_info
	}
	unit := units.new_unit(dim, df.unit_scale, df.unit_offset) or {
		errors.destroy_error(err)
		return errors.new_literal(err_corrupt_recording, .corrupt, 'invalid unit in replay record')
	}
	mut sf := robotics.new_sensor_frame(robotics.SensorFrameSpec{
		sensor_id:         df.sensor_id
		frame:             frame_id
		source_id:         df.source_id
		observed_at:       obs_time
		received_at:       recv_time
		sequence:          df.sequence
		quality:           qual
		unit:              unit
		max_payload_bytes: rec.state.cfg.max_payload_bytes
	}, payload_slice) or {
		code := errors.code_of(err)
		if code == robotics.err_invalid_input || code == robotics.err_limit_exceeded
			|| code == robotics.err_clock_domain_mismatch || code == robotics.err_future_timestamp {
			errors.destroy_error(err)
			return errors.new_literal(err_corrupt_recording, .corrupt, 'invalid sensor frame fields in replay record')
		}
		return err
	}
	advance_cursor_vclock(mut c.vclock, df.obs.has_mono, df.obs.mono_ns) or {
		sf.destroy()
		return err
	}
	apply_cursor_frame_accounting(mut c, rec.state.cfg.max_gap, df.sequence, obs_time,
		df.obs.mono_ns, next_offset)
	return sf, true
}

fn wall_timestamp_equal(a clock.Timestamp, b clock.Timestamp) bool {
	return a.is_valid() == b.is_valid() && a.unix_seconds() == b.unix_seconds()
		&& a.nanoseconds() == b.nanoseconds() && a.offset_minutes() == b.offset_minutes()
		&& a.offset_kind() == b.offset_kind() && a.frac_digits() == b.frac_digits()
		&& a.source() == b.source()
}

fn vclock_cfg_equal(a simulation.VirtualClockConfig, b simulation.VirtualClockConfig) bool {
	return wall_timestamp_equal(a.initial_wall, b.initial_wall)
		&& a.initial_mono_ns == b.initial_mono_ns && a.max_advance_ns == b.max_advance_ns
		&& a.wall_skew_policy == b.wall_skew_policy
}

// seek_time repositions an existing ReplayCursor to the first frame with observed_at >= target_ns
// using a verified ReplayTimeIndex matching c's bound Recording instance, immutable snapshot length,
// and VirtualClockConfig. Atomic on error: c is never partially mutated on rejection.
pub fn (mut c ReplayCursor) seek_time(ctx &bctx.Context, mut rec Recording, idx &ReplayTimeIndex, target_ns u64) ! {
	if !c.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized replay cursor')
	}
	if rec.state == unsafe { nil } {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized recording')
	}
	if idx == unsafe { nil } || !idx.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized replay time index')
	}
	if idx.snapshot_len_val != c.snapshot_len {
		return errors.new_literal(err_invalid_input, .invalid_input, 'time index snapshot length does not match cursor snapshot')
	}
	if !vclock_cfg_equal(idx.vclock_cfg, c.vclock_cfg) {
		return errors.new_literal(err_invalid_input, .invalid_input, 'time index virtual clock config does not match cursor')
	}
	rec.state.mtx.lock()
	inst_ok := rec.state.instance_id == c.bound_instance
	rec.state.mtx.unlock()
	if !inst_ok {
		return errors.new_literal(err_invalid_input, .invalid_input, 'replay cursor bound to different recording instance')
	}
	mut next_cur := rec.seek_time(ctx, idx, target_ns)!
	c.destroy()
	c = next_cur
}

// report returns an owned ReplayReport summarizing cursor progress, gaps, and authentication status.
pub fn (c &ReplayCursor) report() !ReplayReport {
	if !c.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized replay cursor')
	}
	return ReplayReport{
		recording_id_val: c.recording_id_val.clone()
		frames_val:       c.frames_val
		seq_gaps_val:     c.seq_gaps_val
		time_gaps_val:    c.time_gaps_val
		max_gap_ns_val:   c.max_gap_ns_val
		divergences_val:  c.divergences_val
		auth_val:         c.auth_val
		digest_ok_val:    c.digest_ok_val
		digest_val:       c.digest_val
		initialized:      true
	}
}

// destroy releases owned VirtualClock and strings idempotently under -gc none.
pub fn (mut c ReplayCursor) destroy() {
	if !c.initialized {
		return
	}
	c.initialized = false
	c.vclock.destroy()
	if c.recording_id_val != '' {
		unsafe { c.recording_id_val.free() }
	}
	c = ReplayCursor{}
}

// TimeIndexConfig configures sparse checkpoint spacing and memory ceiling for ReplayTimeIndex.
// Zero value fails validate() closed.
pub struct TimeIndexConfig {
pub:
	stride          int
	max_checkpoints int
}

// validate enforces strictly positive stride and max_checkpoints within RTX1 u32 wire bounds.
pub fn (c TimeIndexConfig) validate() ! {
	if c.stride <= 0 || u64(c.stride) > u64(max_u32) || c.max_checkpoints <= 0
		|| u64(c.max_checkpoints) > u64(max_u32) {
		return errors.new_literal(err_invalid_config, .invalid_input, 'invalid time index config')
	}
}

const time_index_magic = [u8(`R`), `T`, `X`, `1`]!
const time_index_header_fixed_bytes = 183
const time_index_checkpoint_bytes = 246

struct TimeIndexCheckpoint {
	pos               int
	journal_offset    u64
	frame_obs_mono_ns u64
	frames_val        u64
	seq_gaps_val      u64
	time_gaps_val     u64
	max_gap_ns_val    u64
	divergences_val   u64
	has_prev          bool
	prev_seq          u64
	prev_time         provenance.SampleTime
	prev_obs_mono     u64
	vclock_now_ns     u64
	vclock_wall       clock.Timestamp
	vclock_advances   u64
	prefix_digest     [32]u8
	prev_tag          [32]u8
	tag               [32]u8
}

// ReplayTimeIndex is an authenticated sparse checkpoint index bound to an immutable
// .observed_time_monotonic Recording snapshot and VirtualClockConfig.
// Enables O(log C + stride) verified time seeking without copying auth_key.
// Single owner; call destroy() idempotently under -gc none.
pub struct ReplayTimeIndex {
mut:
	recording_id_val     string
	schema_ver           schema.SchemaVersion
	bound_instance       u64
	clock_domain         provenance.ClockDomain
	clock_domain_id      u64
	order                ReplayOrder
	auth_mode            AuthMode
	max_gap              time.Duration
	vclock_cfg           simulation.VirtualClockConfig
	stride_val           int
	snapshot_len_val     int
	recording_digest_val inspect.Digest
	snapshot_full_digest inspect.Digest
	header_tag           inspect.Digest
	checkpoints          []TimeIndexCheckpoint
	initialized          bool
}

// is_valid reports whether idx is initialized and not destroyed.
pub fn (idx &ReplayTimeIndex) is_valid() bool {
	return idx.initialized
}

// checkpoint_count returns the number of sparse checkpoints stored in idx.
pub fn (idx &ReplayTimeIndex) checkpoint_count() int {
	if !idx.initialized {
		return 0
	}
	return idx.checkpoints.len
}

// stride returns the checkpoint stride (frames per checkpoint) of idx.
pub fn (idx &ReplayTimeIndex) stride() int {
	if !idx.initialized {
		return 0
	}
	return idx.stride_val
}

// snapshot_len returns the exact Recording frame count bound to idx.
pub fn (idx &ReplayTimeIndex) snapshot_len() int {
	if !idx.initialized {
		return 0
	}
	return idx.snapshot_len_val
}

// is_authenticated reports whether idx uses HMAC-SHA256 authentication (false for digest-only).
pub fn (idx &ReplayTimeIndex) is_authenticated() bool {
	if !idx.initialized {
		return false
	}
	return idx.auth_mode == .hmac_sha256_authenticated
}

// recording_digest returns the cumulative recording payload Digest bound to idx.
pub fn (idx &ReplayTimeIndex) recording_digest() inspect.Digest {
	if !idx.initialized {
		return inspect.Digest{}
	}
	return idx.recording_digest_val
}

// encoded_size returns the exact serialized byte size for encode_into (0 if uninitialized or overflow).
pub fn (idx &ReplayTimeIndex) encoded_size() int {
	if !idx.initialized {
		return 0
	}
	c_len := idx.checkpoints.len
	if c_len > (max_int - time_index_header_fixed_bytes) / time_index_checkpoint_bytes {
		return 0
	}
	base := time_index_header_fixed_bytes + c_len * time_index_checkpoint_bytes
	if idx.recording_id_val.len > max_int - base {
		return 0
	}
	return base + idx.recording_id_val.len
}

// destroy releases owned index buffers idempotently under -gc none.
pub fn (mut idx ReplayTimeIndex) destroy() {
	if !idx.initialized {
		return
	}
	idx.initialized = false
	if idx.recording_id_val != '' {
		unsafe { idx.recording_id_val.free() }
	}
	if idx.checkpoints.cap > 0 {
		unsafe { idx.checkpoints.free() }
	}
	idx = ReplayTimeIndex{}
}

fn write_fixed32(mut w codec.Writer, b [32]u8) ! {
	for i := 0; i < 32; i++ {
		w.write_u8(b[i])!
	}
}

fn digest_from_bytes32(b [32]u8) !inspect.Digest {
	hex_chars := '0123456789abcdef'
	mut buf := []u8{len: 64, cap: 64}
	unsafe { buf.flags.set(.noslices) }
	defer {
		unsafe { buf.free() }
	}
	for i := 0; i < 32; i++ {
		buf[i * 2] = hex_chars[b[i] >> 4]
		buf[i * 2 + 1] = hex_chars[b[i] & 0x0f]
	}
	hex_str := buf.bytestr()
	defer {
		unsafe { hex_str.free() }
	}
	return inspect.digest_from_hex(hex_str) or {
		errors.destroy_error(err)
		return errors.new_literal(err_corrupt_recording, .corrupt, 'invalid digest bytes')
	}
}

fn read_fixed32(mut r codec.Reader) ![32]u8 {
	view := r.read_bytes_view(32) or {
		errors.destroy_error(err)
		return errors.new_literal(err_corrupt_recording, .corrupt, 'truncated 32-byte digest in time index')
	}
	mut out := [32]u8{}
	for i := 0; i < 32; i++ {
		out[i] = view[i]
	}
	return out
}

fn write_wall_timestamp(mut w codec.Writer, wt clock.Timestamp) ! {
	w.write_i64(wt.unix_seconds())!
	w.write_i32(i32(wt.nanoseconds()))!
	w.write_i32(i32(wt.offset_minutes()))!
	w.write_u8(u8(wt.offset_kind()))!
	w.write_u8(wt.frac_digits())!
	w.write_u8(u8(wt.source()))!
}

fn read_wall_timestamp(mut r codec.Reader) !clock.Timestamp {
	sec := r.read_i64() or {
		errors.destroy_error(err)
		return errors.new_literal(err_corrupt_recording, .corrupt, 'truncated wall seconds in time index')
	}
	nsec := r.read_i32() or {
		errors.destroy_error(err)
		return errors.new_literal(err_corrupt_recording, .corrupt, 'truncated wall nsec in time index')
	}
	off_min := r.read_i32() or {
		errors.destroy_error(err)
		return errors.new_literal(err_corrupt_recording, .corrupt, 'truncated wall offset in time index')
	}
	ok_u8 := r.read_u8() or {
		errors.destroy_error(err)
		return errors.new_literal(err_corrupt_recording, .corrupt, 'truncated wall offset_kind in time index')
	}
	fdig := r.read_u8() or {
		errors.destroy_error(err)
		return errors.new_literal(err_corrupt_recording, .corrupt, 'truncated wall frac_digits in time index')
	}
	src_u8 := r.read_u8() or {
		errors.destroy_error(err)
		return errors.new_literal(err_corrupt_recording, .corrupt, 'truncated wall source in time index')
	}
	okind := match ok_u8 {
		0 { clock.OffsetKind.utc_z }
		1 { clock.OffsetKind.fixed_offset }
		2 { clock.OffsetKind.unknown_local }
		else {
			return errors.new_literal(err_corrupt_recording, .corrupt, 'invalid wall offset_kind in time index')
		}
	}
	tsrc := match src_u8 {
		1 { clock.TimeSource.system_utc }
		2 { clock.TimeSource.system_local }
		3 { clock.TimeSource.manual }
		else {
			return errors.new_literal(err_corrupt_recording, .corrupt, 'invalid wall source in time index')
		}
	}
	return clock.new_timestamp(sec, int(nsec), int(off_min), okind, fdig, tsrc) or {
		errors.destroy_error(err)
		return errors.new_literal(err_corrupt_recording, .corrupt, 'invalid wall timestamp in time index')
	}
}

fn write_vclock_cfg(mut w codec.Writer, vc simulation.VirtualClockConfig) ! {
	write_wall_timestamp(mut w, vc.initial_wall)!
	w.write_u64_le(vc.initial_mono_ns)!
	w.write_u64_le(vc.max_advance_ns)!
	w.write_u8(u8(vc.wall_skew_policy))!
}

fn read_vclock_cfg(mut r codec.Reader) !simulation.VirtualClockConfig {
	iw := read_wall_timestamp(mut r)!
	imono := r.read_u64_le() or {
		errors.destroy_error(err)
		return errors.new_literal(err_corrupt_recording, .corrupt, 'truncated initial_mono_ns in time index')
	}
	max_adv := r.read_u64_le() or {
		errors.destroy_error(err)
		return errors.new_literal(err_corrupt_recording, .corrupt, 'truncated max_advance_ns in time index')
	}
	pol_u8 := r.read_u8() or {
		errors.destroy_error(err)
		return errors.new_literal(err_corrupt_recording, .corrupt, 'truncated wall_skew_policy in time index')
	}
	pol := match pol_u8 {
		1 { simulation.WallSkewPolicy.forbid_wall_jumps }
		2 { simulation.WallSkewPolicy.allow_wall_jumps }
		else {
			return errors.new_literal(err_corrupt_recording, .corrupt, 'invalid wall_skew_policy in time index')
		}
	}
	vc := simulation.VirtualClockConfig{
		initial_wall:     iw
		initial_mono_ns:  imono
		max_advance_ns:   max_adv
		wall_skew_policy: pol
	}
	vc.validate() or {
		errors.destroy_error(err)
		return errors.new_literal(err_corrupt_recording, .corrupt, 'invalid virtual clock config in time index')
	}
	return vc
}

fn checked_int_to_u32(v int) !u32 {
	if v < 0 || u64(v) > u64(max_u32) {
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'integer exceeds RTX1 u32 wire bound')
	}
	return u32(v)
}

fn write_time_index_binding(mut w codec.Writer, rec_id string, sver schema.SchemaVersion, dom provenance.ClockDomain, dom_id u64, ord ReplayOrder, auth AuthMode, max_gap time.Duration, stride int, snap_len int, rec_dig inspect.Digest, full_dig inspect.Digest, vc simulation.VirtualClockConfig) ! {
	w.write_u32_le(checked_int_to_u32(rec_id.len)!)!
	for i := 0; i < rec_id.len; i++ {
		w.write_u8(rec_id[i])!
	}
	w.write_u32_le(sver.major)!
	w.write_u32_le(sver.minor)!
	w.write_u32_le(sver.patch)!
	w.write_u8(u8(dom))!
	w.write_u64_le(dom_id)!
	w.write_u8(u8(ord))!
	w.write_u8(u8(auth))!
	w.write_i64(i64(max_gap))!
	w.write_u32_le(checked_int_to_u32(stride)!)!
	w.write_u32_le(checked_int_to_u32(snap_len)!)!
	write_fixed32(mut w, rec_dig.bytes())!
	write_fixed32(mut w, full_dig.bytes())!
	write_vclock_cfg(mut w, vc)!
}

fn write_checkpoint_body(mut w codec.Writer, chk TimeIndexCheckpoint) ! {
	w.write_u32_le(checked_int_to_u32(chk.pos)!)!
	w.write_u64_le(chk.journal_offset)!
	w.write_u64_le(chk.frame_obs_mono_ns)!
	w.write_u64_le(chk.frames_val)!
	w.write_u64_le(chk.seq_gaps_val)!
	w.write_u64_le(chk.time_gaps_val)!
	w.write_u64_le(chk.max_gap_ns_val)!
	w.write_u64_le(chk.divergences_val)!
	if chk.has_prev {
		w.write_u8(u8(1))!
		w.write_u64_le(chk.prev_seq)!
		write_sample_time(mut w, chk.prev_time)!
		w.write_u64_le(chk.prev_obs_mono)!
	} else {
		w.write_u8(u8(0))!
		w.write_u64_le(u64(0))!
		for _ in 0 .. 38 {
			w.write_u8(u8(0))!
		}
		w.write_u64_le(u64(0))!
	}
	w.write_u64_le(chk.vclock_now_ns)!
	write_wall_timestamp(mut w, chk.vclock_wall)!
	w.write_u64_le(chk.vclock_advances)!
	write_fixed32(mut w, chk.prefix_digest)!
	write_fixed32(mut w, chk.prev_tag)!
}

fn compute_tag_bytes(mode AuthMode, auth_key []u8, payload []u8) ![32]u8 {
	mut out := [32]u8{}
	if mode == .hmac_sha256_authenticated {
		mut mac := []u8{len: 32, cap: 32}
		unsafe { mac.flags.set(.noslices) }
		defer {
			unsafe { mac.free() }
		}
		primitives.hmac_sha256_into(auth_key, payload, mut mac) or {
			errors.destroy_error(err)
			return errors.new_literal(err_io_failed, .unavailable, 'time index hmac computation failed')
		}
		for i := 0; i < 32; i++ {
			out[i] = mac[i]
		}
		return out
	}
	return inspect.sha256_bytes(payload).bytes()
}

fn constant_time_equal_fixed32(a [32]u8, b [32]u8) bool {
	mut ba := []u8{len: 32, cap: 32}
	mut bb := []u8{len: 32, cap: 32}
	unsafe {
		ba.flags.set(.noslices)
		bb.flags.set(.noslices)
	}
	defer {
		unsafe {
			ba.free()
			bb.free()
		}
	}
	for i := 0; i < 32; i++ {
		ba[i] = a[i]
		bb[i] = b[i]
	}
	return primitives.constant_time_equal(ba, bb)
}

fn compute_checkpoint_tag(verify_mode AuthMode, auth_key []u8, rec_id string, sver schema.SchemaVersion, dom provenance.ClockDomain, dom_id u64, ord ReplayOrder, idx_auth AuthMode, max_gap time.Duration, stride int, snap_len int, rec_dig inspect.Digest, full_dig inspect.Digest, vc simulation.VirtualClockConfig, chk_idx int, chk TimeIndexCheckpoint) ![32]u8 {
	// Tag(8) + binding(143 + rec_id.len) + chk_idx(4) + chk_body(214) = 369 + rec_id.len
	cap_bytes := 384 + rec_id.len
	mut buf := []u8{len: cap_bytes, cap: cap_bytes}
	unsafe { buf.flags.set(.noslices) }
	defer {
		unsafe { buf.free() }
	}
	mut w := codec.new_writer_into(mut buf, .little, replay_codec_limits(cap_bytes)) or {
		errors.destroy_error(err)
		return errors.new_literal(err_io_failed, .unavailable, 'failed to init checkpoint tag writer')
	}
	dom_tag := 'RTX1-CHK'
	for i := 0; i < dom_tag.len; i++ {
		w.write_u8(dom_tag[i])!
	}
	write_time_index_binding(mut w, rec_id, sver, dom, dom_id, ord, idx_auth, max_gap, stride,
		snap_len, rec_dig, full_dig, vc)!
	w.write_u32_le(checked_int_to_u32(chk_idx)!)!
	write_checkpoint_body(mut w, chk)!
	written := w.written_len()
	return compute_tag_bytes(verify_mode, auth_key, unsafe { buf[..written] })
}

fn compute_time_index_header_tag(verify_mode AuthMode, auth_key []u8, rec_id string, sver schema.SchemaVersion, dom provenance.ClockDomain, dom_id u64, ord ReplayOrder, idx_auth AuthMode, max_gap time.Duration, stride int, snap_len int, rec_dig inspect.Digest, full_dig inspect.Digest, vc simulation.VirtualClockConfig, chk_count int, last_tag [32]u8) ![32]u8 {
	// Tag(8) + binding(143 + rec_id.len) + chk_count(4) + last_tag(32) = 187 + rec_id.len
	cap_bytes := 208 + rec_id.len
	mut buf := []u8{len: cap_bytes, cap: cap_bytes}
	unsafe { buf.flags.set(.noslices) }
	defer {
		unsafe { buf.free() }
	}
	mut w := codec.new_writer_into(mut buf, .little, replay_codec_limits(cap_bytes)) or {
		errors.destroy_error(err)
		return errors.new_literal(err_io_failed, .unavailable, 'failed to init time index header tag writer')
	}
	dom_tag := 'RTX1-HDR'
	for i := 0; i < dom_tag.len; i++ {
		w.write_u8(dom_tag[i])!
	}
	write_time_index_binding(mut w, rec_id, sver, dom, dom_id, ord, idx_auth, max_gap, stride,
		snap_len, rec_dig, full_dig, vc)!
	w.write_u32_le(checked_int_to_u32(chk_count)!)!
	write_fixed32(mut w, last_tag)!
	written := w.written_len()
	return compute_tag_bytes(verify_mode, auth_key, unsafe { buf[..written] })
}

fn expected_checkpoint_count(snapshot_len int, stride int) int {
	if snapshot_len <= 0 || stride <= 0 {
		return 0
	}
	return (snapshot_len - 1) / stride + 1
}

// encode_into serializes idx into dst atomically (never partially mutates dst on error or undersized dst).
pub fn (idx &ReplayTimeIndex) encode_into(mut dst []u8) !int {
	if !idx.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized replay time index')
	}
	need := idx.encoded_size()
	if need <= 0 {
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'replay time index size overflow')
	}
	if dst.len < need {
		return errors.new_literal(err_buffer_too_small, .invalid_input, 'destination buffer too small for replay time index')
	}
	// All fields have fixed-width encodings except recording_id. Validate the
	// wire-width conversions before the first write; encoded_size covers capacity.
	_ = checked_int_to_u32(idx.recording_id_val.len)!
	_ = checked_int_to_u32(idx.stride_val)!
	_ = checked_int_to_u32(idx.snapshot_len_val)!
	checkpoint_count := checked_int_to_u32(idx.checkpoints.len)!
	for chk in idx.checkpoints {
		_ = checked_int_to_u32(chk.pos)!
	}
	mut w := codec.new_writer_into(mut dst, .little, replay_codec_limits(need)) or {
		errors.destroy_error(err)
		return errors.new_literal(err_io_failed, .unavailable, 'failed to initialize time index encoder')
	}
	for i := 0; i < 4; i++ {
		w.write_u8(time_index_magic[i])!
	}
	write_time_index_binding(mut w, idx.recording_id_val, idx.schema_ver, idx.clock_domain,
		idx.clock_domain_id, idx.order, idx.auth_mode, idx.max_gap, idx.stride_val,
		idx.snapshot_len_val, idx.recording_digest_val, idx.snapshot_full_digest, idx.vclock_cfg)!
	w.write_u32_le(checkpoint_count)!
	write_fixed32(mut w, idx.header_tag.bytes())!
	for i := 0; i < idx.checkpoints.len; i++ {
		write_checkpoint_body(mut w, idx.checkpoints[i])!
		write_fixed32(mut w, idx.checkpoints[i].tag)!
	}
	written := w.written_len()
	if written != need {
		return errors.new_literal(err_io_failed, .unavailable, 'encoded time index length mismatch')
	}
	return written
}

fn expected_rehydrated_domain_id(header_dom provenance.ClockDomain, header_dom_id u64) !u64 {
	return match header_dom {
		.external_device {
			header_dom_id
		}
		.monotonic_local {
			replayed_monotonic_local_domain_id
		}
		.monotonic_manual {
			if header_dom_id == 0 || (header_dom_id & replayed_monotonic_domain_mask) != 0 {
				return errors.new_literal(err_corrupt_recording, .corrupt, 'invalid monotonic_manual domain_id in time index header')
			}
			replayed_monotonic_manual_prefix | header_dom_id
		}
		else {
			errors.new_literal(err_clock_domain_mismatch, .conflict, 'unsupported clock domain for monotonic time index')
		}
	}
}

fn reconstruct_checkpoint_prev_time(raw DecodedSampleTime, header_dom provenance.ClockDomain, header_dom_id u64) !provenance.SampleTime {
	exp_id := expected_rehydrated_domain_id(header_dom, header_dom_id)!
	if raw.domain != .external_device || !raw.has_mono || raw.domain_id != exp_id {
		return errors.new_literal(err_corrupt_recording, .corrupt, 'checkpoint prev_time domain mismatches rehydrated header clock domain')
	}
	if raw.has_wall {
		wall_ts := clock.new_timestamp(raw.wall_sec, int(raw.wall_nsec), int(raw.wall_off_min),
			raw.wall_off_kind, raw.wall_frac_dig, raw.wall_source) or {
			errors.destroy_error(err)
			return errors.new_literal(err_corrupt_recording, .corrupt, 'invalid checkpoint prev_time wall timestamp')
		}
		return provenance.from_device_clock_with_wall(raw.domain_id, raw.mono_ns, wall_ts) or {
			errors.destroy_error(err)
			return errors.new_literal(err_corrupt_recording, .corrupt, 'invalid checkpoint prev_time with wall')
		}
	}
	return provenance.from_device_clock(raw.domain_id, raw.mono_ns) or {
		errors.destroy_error(err)
		return errors.new_literal(err_corrupt_recording, .corrupt, 'invalid checkpoint prev_time')
	}
}

fn read_checkpoint_record(mut r codec.Reader, header_dom provenance.ClockDomain, header_dom_id u64, expected_pos int, expected_prev_tag [32]u8, has_prev_chk bool, prev_chk_offset u64, prev_chk_mono u64) !TimeIndexCheckpoint {
	pos_u32 := r.read_u32_le() or {
		errors.destroy_error(err)
		return errors.new_literal(err_corrupt_recording, .corrupt, 'truncated checkpoint pos')
	}
	if u64(pos_u32) != u64(expected_pos) {
		return errors.new_literal(err_corrupt_recording, .corrupt, 'non-canonical checkpoint position')
	}
	joff := r.read_u64_le() or {
		errors.destroy_error(err)
		return errors.new_literal(err_corrupt_recording, .corrupt, 'truncated checkpoint journal_offset')
	}
	if joff < u64(journal.journal_file_header_bytes) {
		return errors.new_literal(err_corrupt_recording, .corrupt, 'invalid checkpoint journal_offset')
	}
	if expected_pos == 0 && joff != u64(journal.journal_file_header_bytes) {
		return errors.new_literal(err_corrupt_recording, .corrupt, 'non-canonical initial checkpoint journal_offset')
	}
	if has_prev_chk && joff <= prev_chk_offset {
		return errors.new_literal(err_corrupt_recording, .corrupt, 'non-monotonic checkpoint journal_offset')
	}
	obs_mono := r.read_u64_le() or {
		errors.destroy_error(err)
		return errors.new_literal(err_corrupt_recording, .corrupt, 'truncated checkpoint frame_obs_mono_ns')
	}
	if has_prev_chk && obs_mono < prev_chk_mono {
		return errors.new_literal(err_corrupt_recording, .corrupt, 'non-monotonic checkpoint timestamp')
	}
	frames_v := r.read_u64_le() or {
		errors.destroy_error(err)
		return errors.new_literal(err_corrupt_recording, .corrupt, 'truncated checkpoint frames_val')
	}
	if frames_v != u64(expected_pos) {
		return errors.new_literal(err_corrupt_recording, .corrupt, 'checkpoint frames_val does not match position')
	}
	seq_gaps := r.read_u64_le() or {
		errors.destroy_error(err)
		return errors.new_literal(err_corrupt_recording, .corrupt, 'truncated checkpoint seq_gaps')
	}
	time_gaps := r.read_u64_le() or {
		errors.destroy_error(err)
		return errors.new_literal(err_corrupt_recording, .corrupt, 'truncated checkpoint time_gaps')
	}
	max_gap_ns := r.read_u64_le() or {
		errors.destroy_error(err)
		return errors.new_literal(err_corrupt_recording, .corrupt, 'truncated checkpoint max_gap_ns')
	}
	divergences := r.read_u64_le() or {
		errors.destroy_error(err)
		return errors.new_literal(err_corrupt_recording, .corrupt, 'truncated checkpoint divergences')
	}
	has_prev_u8 := r.read_u8() or {
		errors.destroy_error(err)
		return errors.new_literal(err_corrupt_recording, .corrupt, 'truncated checkpoint has_prev')
	}
	if has_prev_u8 > u8(1) {
		return errors.new_literal(err_corrupt_recording, .corrupt, 'invalid checkpoint has_prev flag')
	}
	has_prev := has_prev_u8 != 0
	if has_prev != (expected_pos > 0) {
		return errors.new_literal(err_corrupt_recording, .corrupt, 'checkpoint has_prev mismatches position')
	}
	prev_seq := r.read_u64_le() or {
		errors.destroy_error(err)
		return errors.new_literal(err_corrupt_recording, .corrupt, 'truncated checkpoint prev_seq')
	}
	mut prev_time := provenance.SampleTime{}
	mut prev_time_mono := u64(0)
	if has_prev {
		raw_pt := read_sample_time_raw(mut r, true) or {
			errors.destroy_error(err)
			return errors.new_literal(err_corrupt_recording, .corrupt, 'corrupt checkpoint prev_time')
		}
		prev_time = reconstruct_checkpoint_prev_time(raw_pt, header_dom, header_dom_id)!
		prev_time_mono = raw_pt.mono_ns
	} else {
		zero_view := r.read_bytes_view(38) or {
			errors.destroy_error(err)
			return errors.new_literal(err_corrupt_recording, .corrupt, 'truncated absent prev_time bytes')
		}
		for z := 0; z < 38; z++ {
			if zero_view[z] != u8(0) {
				return errors.new_literal(err_corrupt_recording, .corrupt, 'non-zero absent prev_time in checkpoint')
			}
		}
	}
	prev_obs_mono := r.read_u64_le() or {
		errors.destroy_error(err)
		return errors.new_literal(err_corrupt_recording, .corrupt, 'truncated checkpoint prev_obs_mono')
	}
	if !has_prev && (prev_seq != 0 || prev_obs_mono != 0) {
		return errors.new_literal(err_corrupt_recording, .corrupt, 'non-zero absent prev fields in checkpoint')
	}
	if has_prev && prev_obs_mono != prev_time_mono {
		return errors.new_literal(err_corrupt_recording, .corrupt, 'checkpoint prev_obs_mono mismatches prev_time monotonic_ns')
	}
	if has_prev && prev_obs_mono > obs_mono {
		return errors.new_literal(err_corrupt_recording, .corrupt, 'checkpoint prev_obs_mono exceeds frame_obs_mono_ns')
	}
	if has_prev_chk && has_prev && prev_obs_mono < prev_chk_mono {
		return errors.new_literal(err_corrupt_recording, .corrupt, 'checkpoint prev_obs_mono precedes previous checkpoint timestamp')
	}
	vclock_now := r.read_u64_le() or {
		errors.destroy_error(err)
		return errors.new_literal(err_corrupt_recording, .corrupt, 'truncated checkpoint vclock_now_ns')
	}
	vclock_wall := read_wall_timestamp(mut r)!
	vclock_adv := r.read_u64_le() or {
		errors.destroy_error(err)
		return errors.new_literal(err_corrupt_recording, .corrupt, 'truncated checkpoint vclock_advances')
	}
	prefix_dig := read_fixed32(mut r)!
	prev_tag := read_fixed32(mut r)!
	if !fixed32_equal(prev_tag, expected_prev_tag) {
		return errors.new_literal(err_corrupt_recording, .corrupt, 'checkpoint chain prev_tag mismatch')
	}
	tag := read_fixed32(mut r)!
	return TimeIndexCheckpoint{
		pos:               expected_pos
		journal_offset:    joff
		frame_obs_mono_ns: obs_mono
		frames_val:        frames_v
		seq_gaps_val:      seq_gaps
		time_gaps_val:     time_gaps
		max_gap_ns_val:    max_gap_ns
		divergences_val:   divergences
		has_prev:          has_prev
		prev_seq:          prev_seq
		prev_time:         prev_time
		prev_obs_mono:     prev_obs_mono
		vclock_now_ns:     vclock_now
		vclock_wall:       vclock_wall
		vclock_advances:   vclock_adv
		prefix_digest:     prefix_dig
		prev_tag:          prev_tag
		tag:               tag
	}
}

fn read_all_checkpoints(mut r codec.Reader, header_dom provenance.ClockDomain, header_dom_id u64, chk_cnt int, stride int) ![]TimeIndexCheckpoint {
	if chk_cnt == 0 {
		return []TimeIndexCheckpoint{}
	}
	mut checkpoints := []TimeIndexCheckpoint{cap: chk_cnt}
	unsafe { checkpoints.flags.set(.noslices) }
	mut prev_tag := [32]u8{}
	mut prev_off := u64(0)
	mut prev_mono := u64(0)
	for i := 0; i < chk_cnt; i++ {
		if i > max_int / stride {
			unsafe { checkpoints.free() }
			return errors.new_literal(err_corrupt_recording, .corrupt, 'checkpoint position overflow')
		}
		exp_pos := i * stride
		chk := read_checkpoint_record(mut r, header_dom, header_dom_id, exp_pos, prev_tag,
			i > 0, prev_off, prev_mono) or {
			unsafe { checkpoints.free() }
			return err
		}
		prev_tag = chk.tag
		prev_off = chk.journal_offset
		prev_mono = chk.frame_obs_mono_ns
		checkpoints << chk
	}
	return checkpoints
}

// decode_time_index parses an RTX1-encoded ReplayTimeIndex enforcing structural invariants and max_checkpoints.
// Cryptographic verification against a Recording's auth_key and snapshot happens in verify_time_index() and seek_time().
pub fn decode_time_index(src []u8, max_checkpoints int) !ReplayTimeIndex {
	if max_checkpoints <= 0 {
		return errors.new_literal(err_invalid_config, .invalid_input, 'max_checkpoints must be > 0')
	}
	if src.len < time_index_header_fixed_bytes {
		return errors.new_literal(err_corrupt_recording, .corrupt, 'truncated replay time index')
	}
	mut r := &codec.Reader{}
	unsafe {
		*r = codec.new_reader(src, .little, replay_codec_limits(src.len + 64)) or {
			errors.destroy_error(err)
			free(r)
			return errors.new_literal(err_corrupt_recording, .corrupt, 'invalid time index reader')
		}
	}
	defer {
		unsafe { free(r) }
	}
	for i := 0; i < 4; i++ {
		b := r.read_u8() or {
			errors.destroy_error(err)
			return errors.new_literal(err_corrupt_recording, .corrupt, 'truncated time index magic')
		}
		if b != time_index_magic[i] {
			return errors.new_literal(err_corrupt_recording, .corrupt, 'invalid replay time index magic')
		}
	}
	rid_len_u32 := r.read_u32_le() or {
		errors.destroy_error(err)
		return errors.new_literal(err_corrupt_recording, .corrupt, 'truncated time index recording_id length')
	}
	if rid_len_u32 == 0 || u64(rid_len_u32) > u64(src.len) {
		return errors.new_literal(err_corrupt_recording, .corrupt, 'invalid time index recording_id length')
	}
	rid_view := r.read_bytes_view(int(rid_len_u32)) or {
		errors.destroy_error(err)
		return errors.new_literal(err_corrupt_recording, .corrupt, 'truncated time index recording_id')
	}
	smaj := r.read_u32_le() or {
		errors.destroy_error(err)
		return errors.new_literal(err_corrupt_recording, .corrupt, 'truncated schema major')
	}
	smin := r.read_u32_le() or {
		errors.destroy_error(err)
		return errors.new_literal(err_corrupt_recording, .corrupt, 'truncated schema minor')
	}
	spat := r.read_u32_le() or {
		errors.destroy_error(err)
		return errors.new_literal(err_corrupt_recording, .corrupt, 'truncated schema patch')
	}
	sver := schema.SchemaVersion{
		major: smaj
		minor: smin
		patch: spat
	}
	sver.validate() or {
		errors.destroy_error(err)
		return errors.new_literal(err_corrupt_recording, .corrupt, 'invalid schema version in time index')
	}
	dom_u8 := r.read_u8() or {
		errors.destroy_error(err)
		return errors.new_literal(err_corrupt_recording, .corrupt, 'truncated clock domain')
	}
	dom_id := r.read_u64_le() or {
		errors.destroy_error(err)
		return errors.new_literal(err_corrupt_recording, .corrupt, 'truncated clock domain id')
	}
	dom := match dom_u8 {
		1 { provenance.ClockDomain.monotonic_local }
		2 { provenance.ClockDomain.monotonic_manual }
		3 { provenance.ClockDomain.wall_utc }
		4 { provenance.ClockDomain.external_device }
		else {
			return errors.new_literal(err_corrupt_recording, .corrupt, 'invalid clock domain in time index')
		}
	}
	if dom == .wall_utc {
		return errors.new_literal(err_clock_domain_mismatch, .conflict, 'wall_utc clock domain unsupported by monotonic time index')
	}
	robotics.validate_clock_domain(dom, dom_id) or {
		errors.destroy_error(err)
		return errors.new_literal(err_corrupt_recording, .corrupt, 'invalid clock domain id in time index')
	}
	ord_u8 := r.read_u8() or {
		errors.destroy_error(err)
		return errors.new_literal(err_corrupt_recording, .corrupt, 'truncated order in time index')
	}
	if ord_u8 != u8(ReplayOrder.observed_time_monotonic) {
		return errors.new_literal(err_order_violation, .conflict, 'time index requires observed_time_monotonic order')
	}
	auth_u8 := r.read_u8() or {
		errors.destroy_error(err)
		return errors.new_literal(err_corrupt_recording, .corrupt, 'truncated auth_mode in time index')
	}
	auth_mode := match auth_u8 {
		1 { AuthMode.unauthenticated_digest_only }
		2 { AuthMode.hmac_sha256_authenticated }
		else {
			return errors.new_literal(err_corrupt_recording, .corrupt, 'invalid auth_mode in time index')
		}
	}
	max_gap_i64 := r.read_i64() or {
		errors.destroy_error(err)
		return errors.new_literal(err_corrupt_recording, .corrupt, 'truncated max_gap in time index')
	}
	if max_gap_i64 < 0 {
		return errors.new_literal(err_corrupt_recording, .corrupt, 'negative max_gap in time index')
	}
	stride_u32 := r.read_u32_le() or {
		errors.destroy_error(err)
		return errors.new_literal(err_corrupt_recording, .corrupt, 'truncated stride in time index')
	}
	snap_u32 := r.read_u32_le() or {
		errors.destroy_error(err)
		return errors.new_literal(err_corrupt_recording, .corrupt, 'truncated snapshot_len in time index')
	}
	if stride_u32 == 0 || u64(stride_u32) > u64(max_int) || u64(snap_u32) > u64(max_int) {
		return errors.new_literal(err_corrupt_recording, .corrupt, 'invalid stride or snapshot_len in time index')
	}
	stride := int(stride_u32)
	snap_len := int(snap_u32)
	rec_dig_bytes := read_fixed32(mut r)!
	full_dig_bytes := read_fixed32(mut r)!
	rec_dig := digest_from_bytes32(rec_dig_bytes)!
	full_dig := digest_from_bytes32(full_dig_bytes)!
	vc_cfg := read_vclock_cfg(mut r)!
	chk_cnt_u32 := r.read_u32_le() or {
		errors.destroy_error(err)
		return errors.new_literal(err_corrupt_recording, .corrupt, 'truncated checkpoint_count in time index')
	}
	if u64(chk_cnt_u32) > u64(max_checkpoints) {
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'decoded checkpoint count exceeds max_checkpoints')
	}
	chk_cnt := int(chk_cnt_u32)
	if chk_cnt != expected_checkpoint_count(snap_len, stride) {
		return errors.new_literal(err_corrupt_recording, .corrupt, 'checkpoint_count inconsistent with snapshot_len and stride')
	}
	hdr_tag_bytes := read_fixed32(mut r)!
	hdr_tag := digest_from_bytes32(hdr_tag_bytes)!
	checkpoints := read_all_checkpoints(mut r, dom, dom_id, chk_cnt, stride)!
	if r.remaining() != 0 {
		if checkpoints.cap > 0 {
			unsafe { checkpoints.free() }
		}
		return errors.new_literal(err_corrupt_recording, .corrupt, 'unexpected trailing bytes in replay time index')
	}
	return ReplayTimeIndex{
		recording_id_val:     rid_view.bytestr()
		schema_ver:           sver
		bound_instance:       0
		clock_domain:         dom
		clock_domain_id:      dom_id
		order:                .observed_time_monotonic
		auth_mode:            auth_mode
		max_gap:              time.Duration(max_gap_i64)
		vclock_cfg:           vc_cfg
		stride_val:           stride
		snapshot_len_val:     snap_len
		recording_digest_val: rec_dig
		snapshot_full_digest: full_dig
		header_tag:           hdr_tag
		checkpoints:          checkpoints
		initialized:          true
	}
}

fn verify_index_header_tag(st &RecordingState, idx &ReplayTimeIndex) ! {
	mut last_tag := [32]u8{}
	if idx.checkpoints.len > 0 {
		last_tag = idx.checkpoints[idx.checkpoints.len - 1].tag
	}
	exp := compute_time_index_header_tag(st.cfg.auth_mode, st.auth_key, idx.recording_id_val,
		idx.schema_ver, idx.clock_domain, idx.clock_domain_id, idx.order, idx.auth_mode,
		idx.max_gap, idx.stride_val, idx.snapshot_len_val, idx.recording_digest_val,
		idx.snapshot_full_digest, idx.vclock_cfg, idx.checkpoints.len, last_tag)!
	if !constant_time_equal_fixed32(exp, idx.header_tag.bytes()) {
		if st.cfg.auth_mode == .hmac_sha256_authenticated {
			return errors.new_literal(err_auth_failed, .corrupt, 'time index header hmac verification failed')
		}
		return errors.new_literal(err_corrupt_recording, .corrupt, 'time index header digest verification failed')
	}
}

fn verify_checkpoint_tag(st &RecordingState, idx &ReplayTimeIndex, chk_idx int) ! {
	if chk_idx < 0 || chk_idx >= idx.checkpoints.len {
		return errors.new_literal(err_corrupt_recording, .corrupt, 'checkpoint index out of bounds')
	}
	chk := idx.checkpoints[chk_idx]
	exp := compute_checkpoint_tag(st.cfg.auth_mode, st.auth_key, idx.recording_id_val,
		idx.schema_ver, idx.clock_domain, idx.clock_domain_id, idx.order, idx.auth_mode,
		idx.max_gap, idx.stride_val, idx.snapshot_len_val, idx.recording_digest_val,
		idx.snapshot_full_digest, idx.vclock_cfg, chk_idx, chk)!
	if !constant_time_equal_fixed32(exp, chk.tag) {
		if st.cfg.auth_mode == .hmac_sha256_authenticated {
			return errors.new_literal(err_auth_failed, .corrupt, 'time index checkpoint hmac verification failed')
		}
		return errors.new_literal(err_corrupt_recording, .corrupt, 'time index checkpoint digest verification failed')
	}
}

fn verify_index_recording_binding(st &RecordingState, idx &ReplayTimeIndex) ! {
	if st.cfg.order != .observed_time_monotonic {
		return errors.new_literal(err_order_violation, .conflict, 'time index requires observed_time_monotonic recording order')
	}
	if st.cfg.clock_domain == .wall_utc {
		return errors.new_literal(err_clock_domain_mismatch, .conflict, 'time index requires monotonic clock domain (wall_utc unsupported)')
	}
	if idx.bound_instance != 0 && idx.bound_instance != st.instance_id {
		return errors.new_literal(err_invalid_input, .invalid_input, 'time index bound to different recording instance')
	}
	// Verify cryptographic header tag FIRST so any byte tampering in serialized header fields
	// fails closed with err_auth_failed / err_corrupt_recording before metadata checks.
	verify_index_header_tag(st, idx)!
	if idx.order != .observed_time_monotonic {
		return errors.new_literal(err_order_violation, .conflict, 'time index order mismatch')
	}
	if idx.clock_domain != st.cfg.clock_domain || idx.clock_domain_id != st.cfg.clock_domain_id {
		return errors.new_literal(err_clock_domain_mismatch, .conflict, 'time index clock domain mismatches recording')
	}
	if idx.auth_mode != st.cfg.auth_mode {
		if st.cfg.auth_mode == .hmac_sha256_authenticated {
			return errors.new_literal(err_auth_failed, .corrupt, 'time index auth mode mismatches authenticated recording')
		}
		return errors.new_literal(err_invalid_input, .invalid_input, 'time index auth mode mismatches recording')
	}
	if idx.recording_id_val != st.cfg.recording_id
		|| idx.schema_ver.major != st.cfg.schema_version.major
		|| idx.schema_ver.minor != st.cfg.schema_version.minor
		|| idx.schema_ver.patch != st.cfg.schema_version.patch
		|| idx.max_gap != st.cfg.max_gap {
		return errors.new_literal(err_invalid_input, .invalid_input, 'time index metadata mismatches recording config')
	}
	if idx.snapshot_len_val != st.count {
		return errors.new_literal(err_invalid_input, .invalid_input, 'time index snapshot length mismatches recording')
	}
	if !idx.recording_digest_val.equal(st.digest)
		|| !idx.snapshot_full_digest.equal(st.full_record_digest) {
		if st.cfg.auth_mode == .hmac_sha256_authenticated {
			return errors.new_literal(err_auth_failed, .corrupt, 'time index recording digest mismatch')
		}
		return errors.new_literal(err_corrupt_recording, .corrupt, 'time index recording digest mismatch')
	}
}

struct VerifiedRecordStep {
	obs_time    provenance.SampleTime
	seq         u64
	has_mono    bool
	obs_mono    u64
	next_offset u64
	raw_digest  inspect.Digest
}

fn verify_journal_record_step(mut st RecordingState, record_idx int, journal_offset u64, mut mac_buf []u8) !VerifiedRecordStep {
	mut jrec := st.j.read_at(journal_offset) or {
		return translate_journal_err(err)
	}
	defer {
		jrec.destroy()
	}
	if jrec.kind() != .event || jrec.seq() != u64(record_idx) + 1 {
		return errors.new_literal(err_corrupt_recording, .corrupt, 'replay journal sequence or kind mismatch')
	}
	mut raw := jrec.payload_view()
	next_off := next_journal_offset(journal_offset, raw.len)!
	mut body := raw
	if st.cfg.auth_mode == .hmac_sha256_authenticated {
		if raw.len < 32 {
			return errors.new_literal(err_auth_failed, .corrupt, 'missing hmac tag in replay record')
		}
		body = unsafe { raw[..raw.len - 32] }
		tag := unsafe { raw[raw.len - 32..] }
		compute_record_hmac(st.auth_key, st.cfg.recording_id, st.cfg.schema_version, u64(record_idx),
			body, mut mac_buf) or {
			errors.destroy_error(err)
			return errors.new_literal(err_auth_failed, .corrupt, 'hmac computation failed')
		}
		if !primitives.constant_time_equal(mac_buf, tag) {
			return errors.new_literal(err_auth_failed, .corrupt, 'hmac authentication tag mismatch')
		}
	}
	df := decode_frame_raw(body)!
	defer {
		free_decoded_frame_raw(df)
	}
	if st.legacy_read_only && !df.obs.is_v1 {
		return errors.new_literal(err_corrupt_recording, .corrupt, 'legacy RPF1 time index encountered non-RPF1 record')
	}
	if df.obs.domain != st.cfg.clock_domain || df.obs.domain_id != st.cfg.clock_domain_id {
		return errors.new_literal(err_clock_domain_mismatch, .conflict, 'replay record clock domain mismatches recording')
	}
	if df.sensor_id == '' || df.source_id == '' {
		return errors.new_literal(err_corrupt_recording, .corrupt, 'empty sensor_id or source_id in replay record')
	}
	if df.payload_len > st.cfg.max_payload_bytes {
		return errors.new_literal(err_corrupt_recording, .corrupt, 'replay payload exceeds max_payload_bytes')
	}
	payload_slice := unsafe { body[df.payload_start..df.payload_start + df.payload_len] }
	calc_dig := inspect.sha256_bytes(payload_slice)
	if !fixed32_equal(calc_dig.bytes(), df.payload_digest) {
		return errors.new_literal(err_corrupt_recording, .corrupt, 'replay payload digest mismatch')
	}
	obs_time, _ := reconstruct_obs_recv_times(df.obs, df.recv)!
	_ = spatial.new_frame_id(df.frame_name) or {
		errors.destroy_error(err)
		return errors.new_literal(err_corrupt_recording, .corrupt, 'invalid frame_id in replay record')
	}
	mut tmp_src := provenance.new_source(df.source_id) or {
		errors.destroy_error(err)
		return errors.new_literal(err_corrupt_recording, .corrupt, 'invalid source_id in replay record')
	}
	tmp_src.destroy()
	_ = quality.new_quality(df.q_status, df.q_reason, df.q_flags) or {
		errors.destroy_error(err)
		return errors.new_literal(err_corrupt_recording, .corrupt, 'invalid quality in replay record')
	}
	dim := units.Dimension{
		length:      df.dim_len
		mass:        df.dim_mass
		time:        df.dim_time
		current:     df.dim_cur
		temperature: df.dim_temp
		amount:      df.dim_amt
		luminous:    df.dim_lum
		information: df.dim_info
	}
	_ = units.new_unit(dim, df.unit_scale, df.unit_offset) or {
		errors.destroy_error(err)
		return errors.new_literal(err_corrupt_recording, .corrupt, 'invalid unit in replay record')
	}
	return VerifiedRecordStep{
		obs_time:    obs_time
		seq:         df.sequence
		has_mono:    df.obs.has_mono
		obs_mono:    df.obs.mono_ns
		next_offset: next_off
		raw_digest:  inspect.sha256_bytes(raw)
	}
}

// build_time_index scans and authenticates every frame of rec once to construct a sparse
// ReplayTimeIndex bound to rec's snapshot and clock_cfg. Strictly limited to .observed_time_monotonic
// recordings on monotonic clock domains; fails closed on any tamper, corruption, or clock violation.
pub fn (mut rec Recording) build_time_index(ctx &bctx.Context, cfg TimeIndexConfig, clock_cfg simulation.VirtualClockConfig) !ReplayTimeIndex {
	check_replay_ctx(ctx)!
	cfg.validate()!
	clock_cfg.validate() or {
		errors.destroy_error(err)
		return errors.new_literal(err_invalid_input, .invalid_input, 'invalid virtual clock config')
	}
	if rec.state == unsafe { nil } {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized recording')
	}
	rec.state.mtx.lock()
	defer {
		rec.state.mtx.unlock()
	}
	if rec.state.closed {
		return errors.new_literal(err_closed, .closed, 'recording is closed')
	}
	if rec.state.cfg.order != .observed_time_monotonic {
		return errors.new_literal(err_order_violation, .conflict, 'build_time_index requires observed_time_monotonic recording order')
	}
	if rec.state.cfg.clock_domain == .wall_utc {
		return errors.new_literal(err_clock_domain_mismatch, .conflict, 'build_time_index requires monotonic clock domain (wall_utc unsupported)')
	}
	total := rec.state.count
	chk_cnt := expected_checkpoint_count(total, cfg.stride)
	if chk_cnt > cfg.max_checkpoints {
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'checkpoint count exceeds max_checkpoints')
	}
	mut checkpoints := []TimeIndexCheckpoint{cap: if chk_cnt > 0 { chk_cnt } else { 1 }}
	unsafe { checkpoints.flags.set(.noslices) }
	mut rec_id_copy := rec.state.cfg.recording_id.clone()
	mut ok := false
	defer {
		if !ok {
			if rec_id_copy != '' {
				unsafe { rec_id_copy.free() }
			}
			if checkpoints.cap > 0 {
				unsafe { checkpoints.free() }
			}
		}
	}
	mut vc := simulation.new_virtual_clock(clock_cfg) or {
		errors.destroy_error(err)
		return errors.new_literal(err_invalid_input, .invalid_input, 'failed to initialize virtual clock')
	}
	mut sim_cur := &ReplayCursor{
		bound_instance: rec.state.instance_id
		pos_val:        0
		journal_offset: u64(journal.journal_file_header_bytes)
		snapshot_len:   total
		auth_val:       rec.state.cfg.auth_mode == .hmac_sha256_authenticated
		digest_ok_val:  true
		digest_val:     rec.state.digest
		initialized:    true
		vclock:         vc
	}
	defer {
		sim_cur.destroy()
		unsafe { free(sim_cur) }
	}
	mut mac_buf := []u8{len: 32, cap: 32}
	unsafe { mac_buf.flags.set(.noslices) }
	defer {
		unsafe { mac_buf.free() }
	}
	mut prefix_dig := inspect.sha256_bytes([]u8{})
	mut prev_tag := [32]u8{}
	for i := 0; i < total; i++ {
		cur_off := sim_cur.journal_offset
		step := verify_journal_record_step(mut rec.state, i, cur_off, mut mac_buf)!
		if !step.has_mono {
			return errors.new_literal(err_clock_domain_mismatch, .conflict, 'frame missing monotonic timestamp for time index')
		}
		if sim_cur.has_prev && step.obs_mono < sim_cur.prev_obs_mono {
			return errors.new_literal(err_order_violation, .conflict, 'non-monotonic timestamp encountered during time index build')
		}
		if i % cfg.stride == 0 {
			vwall := sim_cur.vclock.wall_now() or {
				errors.destroy_error(err)
				return errors.new_literal(err_io_failed, .unavailable, 'failed to read virtual clock wall time')
			}
			chk_idx := checkpoints.len
			mut chk := TimeIndexCheckpoint{
				pos:               i
				journal_offset:    cur_off
				frame_obs_mono_ns: step.obs_mono
				frames_val:        sim_cur.frames_val
				seq_gaps_val:      sim_cur.seq_gaps_val
				time_gaps_val:     sim_cur.time_gaps_val
				max_gap_ns_val:    sim_cur.max_gap_ns_val
				divergences_val:   sim_cur.divergences_val
				has_prev:          sim_cur.has_prev
				prev_seq:          sim_cur.prev_seq
				prev_time:         sim_cur.prev_time
				prev_obs_mono:     sim_cur.prev_obs_mono
				vclock_now_ns:     sim_cur.vclock.now_ns()
				vclock_wall:       vwall
				vclock_advances:   sim_cur.vclock.advances()
				prefix_digest:     prefix_dig.bytes()
				prev_tag:          prev_tag
			}
			tag := compute_checkpoint_tag(rec.state.cfg.auth_mode, rec.state.auth_key,
				rec_id_copy, rec.state.cfg.schema_version, rec.state.cfg.clock_domain,
				rec.state.cfg.clock_domain_id, rec.state.cfg.order, rec.state.cfg.auth_mode,
				rec.state.cfg.max_gap, cfg.stride, total, rec.state.digest,
				rec.state.full_record_digest, clock_cfg, chk_idx, chk)!
			checkpoints << TimeIndexCheckpoint{
				...chk
				tag: tag
			}
			prev_tag = tag
		}
		advance_cursor_vclock(mut sim_cur.vclock, step.has_mono, step.obs_mono)!
		apply_cursor_frame_accounting(mut sim_cur, rec.state.cfg.max_gap, step.seq, step.obs_time,
			step.obs_mono, step.next_offset)
		prefix_dig = chain_recording_digest(prefix_dig, step.raw_digest)
	}
	if !prefix_dig.equal(rec.state.full_record_digest) {
		return errors.new_literal(err_corrupt_recording, .corrupt, 'time index prefix digest mismatches recording full digest')
	}
	hdr_tag_bytes := compute_time_index_header_tag(rec.state.cfg.auth_mode, rec.state.auth_key,
		rec_id_copy, rec.state.cfg.schema_version, rec.state.cfg.clock_domain,
		rec.state.cfg.clock_domain_id, rec.state.cfg.order, rec.state.cfg.auth_mode,
		rec.state.cfg.max_gap, cfg.stride, total, rec.state.digest,
		rec.state.full_record_digest, clock_cfg, checkpoints.len, prev_tag)!
	hdr_tag := digest_from_bytes32(hdr_tag_bytes)!
	ok = true
	return ReplayTimeIndex{
		recording_id_val:     rec_id_copy
		schema_ver:           rec.state.cfg.schema_version
		bound_instance:       rec.state.instance_id
		clock_domain:         rec.state.cfg.clock_domain
		clock_domain_id:      rec.state.cfg.clock_domain_id
		order:                rec.state.cfg.order
		auth_mode:            rec.state.cfg.auth_mode
		max_gap:              rec.state.cfg.max_gap
		vclock_cfg:           clock_cfg
		stride_val:           cfg.stride
		snapshot_len_val:     total
		recording_digest_val: rec.state.digest
		snapshot_full_digest: rec.state.full_record_digest
		header_tag:           hdr_tag
		checkpoints:          checkpoints
		initialized:          true
	}
}

// verify_time_index validates the header tag, recording snapshot binding, and full chained
// checkpoint authentication across all checkpoints in idx against rec.
pub fn (mut rec Recording) verify_time_index(idx &ReplayTimeIndex) ! {
	if rec.state == unsafe { nil } {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized recording')
	}
	if idx == unsafe { nil } || !idx.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized replay time index')
	}
	rec.state.mtx.lock()
	defer {
		rec.state.mtx.unlock()
	}
	if rec.state.closed {
		return errors.new_literal(err_closed, .closed, 'recording is closed')
	}
	verify_index_recording_binding(rec.state, idx)!
	mut prev_tag := [32]u8{}
	for i := 0; i < idx.checkpoints.len; i++ {
		if !constant_time_equal_fixed32(idx.checkpoints[i].prev_tag, prev_tag) {
			if rec.state.cfg.auth_mode == .hmac_sha256_authenticated {
				return errors.new_literal(err_auth_failed, .corrupt, 'time index checkpoint chain link mismatch')
			}
			return errors.new_literal(err_corrupt_recording, .corrupt, 'time index checkpoint chain link mismatch')
		}
		verify_checkpoint_tag(rec.state, idx, i)!
		prev_tag = idx.checkpoints[i].tag
	}
}

// seek_time opens a verified ReplayCursor positioned at the first frame whose observed_at >= target_ns
// (or EOF when all frames precede target_ns) in O(log C + stride). Strictly limited to
// .observed_time_monotonic recordings on monotonic clock domains; verifies header, all binary-search
// pivot checkpoints, chosen checkpoint, neighbor boundary, and scanned journal records before returning.
pub fn (mut rec Recording) seek_time(ctx &bctx.Context, idx &ReplayTimeIndex, target_ns u64) !ReplayCursor {
	check_replay_ctx(ctx)!
	if rec.state == unsafe { nil } {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized recording')
	}
	if idx == unsafe { nil } || !idx.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized replay time index')
	}
	rec.state.mtx.lock()
	defer {
		rec.state.mtx.unlock()
	}
	if rec.state.closed {
		return errors.new_literal(err_closed, .closed, 'recording is closed')
	}
	verify_index_recording_binding(rec.state, idx)!
	if idx.snapshot_len_val == 0 {
		vc0 := simulation.new_virtual_clock(idx.vclock_cfg) or {
			errors.destroy_error(err)
			return errors.new_literal(err_invalid_input, .invalid_input, 'failed to initialize virtual clock')
		}
		return ReplayCursor{
			recording_id_val: rec.state.cfg.recording_id.clone()
			bound_instance:   rec.state.instance_id
			pos_val:          0
			journal_offset:   0
			snapshot_len:     0
			auth_val:         rec.state.cfg.auth_mode == .hmac_sha256_authenticated
			digest_ok_val:    true
			digest_val:       rec.state.digest
			initialized:      true
			vclock_cfg:       idx.vclock_cfg
			vclock:           vc0
		}
	}
	c_len := idx.checkpoints.len
	if c_len == 0 {
		return errors.new_literal(err_corrupt_recording, .corrupt, 'non-empty time index missing checkpoints')
	}
	// Authenticated O(log C) lower_bound binary search: every pivot checkpoint's tag is verified
	// BEFORE branching on frame_obs_mono_ns so tampered pivots cannot mislead search.
	mut lo := 0
	mut hi := c_len
	for lo < hi {
		mid := lo + (hi - lo) / 2
		verify_checkpoint_tag(rec.state, idx, mid)!
		if idx.checkpoints[mid].frame_obs_mono_ns < target_ns {
			lo = mid + 1
		} else {
			hi = mid
		}
	}
	mut chosen := 0
	mut exact_hit := false
	if hi < c_len {
		verify_checkpoint_tag(rec.state, idx, hi)!
		if !idx.checkpoints[hi].has_prev || idx.checkpoints[hi].prev_obs_mono < target_ns {
			chosen = hi
			exact_hit = true
		} else if hi > 0 {
			chosen = hi - 1
		} else {
			chosen = 0
		}
	} else {
		chosen = c_len - 1
	}
	verify_checkpoint_tag(rec.state, idx, chosen)!
	if chosen > 0 {
		verify_checkpoint_tag(rec.state, idx, chosen - 1)!
		if !constant_time_equal_fixed32(idx.checkpoints[chosen].prev_tag, idx.checkpoints[chosen - 1].tag) {
			if rec.state.cfg.auth_mode == .hmac_sha256_authenticated {
				return errors.new_literal(err_auth_failed, .corrupt, 'chosen checkpoint prev_tag mismatch')
			}
			return errors.new_literal(err_corrupt_recording, .corrupt, 'chosen checkpoint prev_tag mismatch')
		}
	}
	if chosen + 1 < c_len {
		verify_checkpoint_tag(rec.state, idx, chosen + 1)!
		if !constant_time_equal_fixed32(idx.checkpoints[chosen + 1].prev_tag, idx.checkpoints[chosen].tag) {
			if rec.state.cfg.auth_mode == .hmac_sha256_authenticated {
				return errors.new_literal(err_auth_failed, .corrupt, 'neighbor checkpoint prev_tag mismatch')
			}
			return errors.new_literal(err_corrupt_recording, .corrupt, 'neighbor checkpoint prev_tag mismatch')
		}
	}
	chk := idx.checkpoints[chosen]
	restored_vc_cfg := simulation.VirtualClockConfig{
		initial_wall:     chk.vclock_wall
		initial_mono_ns:  chk.vclock_now_ns
		max_advance_ns:   idx.vclock_cfg.max_advance_ns
		wall_skew_policy: idx.vclock_cfg.wall_skew_policy
	}
	vc := simulation.new_virtual_clock(restored_vc_cfg) or {
		errors.destroy_error(err)
		return errors.new_literal(err_corrupt_recording, .corrupt, 'failed to restore virtual clock from checkpoint')
	}
	mut cur := ReplayCursor{
		recording_id_val: rec.state.cfg.recording_id.clone()
		bound_instance:   rec.state.instance_id
		pos_val:          chk.pos
		journal_offset:   chk.journal_offset
		snapshot_len:     idx.snapshot_len_val
		frames_val:       chk.frames_val
		seq_gaps_val:     chk.seq_gaps_val
		time_gaps_val:    chk.time_gaps_val
		max_gap_ns_val:   chk.max_gap_ns_val
		divergences_val:  chk.divergences_val
		has_prev:         chk.has_prev
		prev_seq:         chk.prev_seq
		prev_time:        chk.prev_time
		prev_obs_mono:    chk.prev_obs_mono
		auth_val:         rec.state.cfg.auth_mode == .hmac_sha256_authenticated
		digest_ok_val:    true
		digest_val:       rec.state.digest
		initialized:      true
		vclock_cfg:       idx.vclock_cfg
		vclock:           vc
	}
	mut ok := false
	defer {
		if !ok {
			cur.destroy()
		}
	}
	mut mac_buf := []u8{len: 32, cap: 32}
	unsafe { mac_buf.flags.set(.noslices) }
	defer {
		unsafe { mac_buf.free() }
	}
	if exact_hit {
		// Verify record at chk.pos before returning cursor positioned at chk.pos.
		step := verify_journal_record_step(mut rec.state, chk.pos, chk.journal_offset, mut
			mac_buf)!
		if !step.has_mono || step.obs_mono != chk.frame_obs_mono_ns || step.obs_mono < target_ns {
			if rec.state.cfg.auth_mode == .hmac_sha256_authenticated {
				return errors.new_literal(err_auth_failed, .corrupt, 'checkpoint record timestamp mismatch')
			}
			return errors.new_literal(err_corrupt_recording, .corrupt, 'checkpoint record timestamp mismatch')
		}
		ok = true
		return cur
	}
	limit_pos := if chosen + 1 < c_len {
		idx.checkpoints[chosen + 1].pos
	} else {
		idx.snapshot_len_val
	}
	mut found := false
	for cur.pos_val < limit_pos {
		step := verify_journal_record_step(mut rec.state, cur.pos_val, cur.journal_offset, mut
			mac_buf)!
		if !step.has_mono {
			return errors.new_literal(err_clock_domain_mismatch, .conflict, 'frame missing monotonic timestamp during seek')
		}
		if cur.has_prev && step.obs_mono < cur.prev_obs_mono {
			return errors.new_literal(err_order_violation, .conflict, 'non-monotonic timestamp encountered during seek')
		}
		if cur.pos_val == chk.pos && step.obs_mono != chk.frame_obs_mono_ns {
			if rec.state.cfg.auth_mode == .hmac_sha256_authenticated {
				return errors.new_literal(err_auth_failed, .corrupt, 'checkpoint start record timestamp mismatch')
			}
			return errors.new_literal(err_corrupt_recording, .corrupt, 'checkpoint start record timestamp mismatch')
		}
		if step.obs_mono >= target_ns {
			found = true
			break
		}
		advance_cursor_vclock(mut cur.vclock, step.has_mono, step.obs_mono)!
		apply_cursor_frame_accounting(mut cur, rec.state.cfg.max_gap, step.seq, step.obs_time,
			step.obs_mono, step.next_offset)
	}
	if !found && chosen + 1 < c_len {
		// Reached next checkpoint boundary: verify it matches target_ns >= threshold and journal offset.
		next_chk := idx.checkpoints[chosen + 1]
		if cur.journal_offset != next_chk.journal_offset {
			if rec.state.cfg.auth_mode == .hmac_sha256_authenticated {
				return errors.new_literal(err_auth_failed, .corrupt, 'checkpoint boundary offset mismatch')
			}
			return errors.new_literal(err_corrupt_recording, .corrupt, 'checkpoint boundary offset mismatch')
		}
		step := verify_journal_record_step(mut rec.state, cur.pos_val, cur.journal_offset, mut
			mac_buf)!
		if !step.has_mono || step.obs_mono != next_chk.frame_obs_mono_ns || step.obs_mono < target_ns {
			if rec.state.cfg.auth_mode == .hmac_sha256_authenticated {
				return errors.new_literal(err_auth_failed, .corrupt, 'checkpoint boundary timestamp mismatch')
			}
			return errors.new_literal(err_corrupt_recording, .corrupt, 'checkpoint boundary timestamp mismatch')
		}
	}
	ok = true
	return cur
}
