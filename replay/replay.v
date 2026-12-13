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
	instance_id      u64
	mtx              sync.Mutex
	j                journal.Journal
	auth_key         []u8
	count            int
	last_seq         u64
	last_time        provenance.SampleTime
	last_obs_mono    u64
	has_last         bool
	digest           inspect.Digest
	closed           bool
	legacy_read_only bool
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
		sensor_id:      sensor_id_bytes.bytestr()
		frame_name:     frame_name_bytes.bytestr()
		source_id:      source_id_bytes.bytestr()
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

fn scan_recovered_journal(mut j journal.Journal, cfg RecordingConfig, require_all_v1 bool) !(int, u64, provenance.SampleTime, u64, bool, inspect.Digest) {
	mut count := 0
	mut last_seq := u64(0)
	mut last_time := provenance.SampleTime{}
	mut last_obs_mono := u64(0)
	mut has_last := false
	mut dig := inspect.sha256_bytes([]u8{})
	total := j.last_seq()
	if total == 0 {
		return count, last_seq, last_time, last_obs_mono, has_last, dig
	}
	if total > u64(cfg.max_frames) {
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'recovered journal frame count exceeds max_frames')
	}
	for s := u64(1); s <= total; s++ {
		mut rec := j.read_seq(s) or {
			return translate_journal_err(err)
		}
		mut raw := rec.payload_view()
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
		last_seq = df.sequence
		last_time = obs_time
		last_obs_mono = df.obs.mono_ns
		has_last = true
		count++
		rec.destroy()
	}
	return count, last_seq, last_time, last_obs_mono, has_last, dig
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
	mut st := &RecordingState{
		cfg:         RecordingConfig{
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
		instance_id: inst_id
		j:           j
		auth_key:    cloned_key
		digest:      inspect.sha256_bytes([]u8{})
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
	count, last_seq, last_time, last_obs_mono, has_last, dig := scan_recovered_journal(mut j,
		cfg, false)!
	inst_id := next_recording_instance_id()!
	mut st := &RecordingState{
		cfg:              RecordingConfig{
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
		instance_id:      inst_id
		j:                j
		auth_key:         cloned_key
		count:            count
		last_seq:         last_seq
		last_time:        last_time
		last_obs_mono:    last_obs_mono
		has_last:         has_last
		digest:           dig
		legacy_read_only: false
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
	count, last_seq, last_time, last_obs_mono, has_last, dig := scan_recovered_journal(mut j,
		cfg, true)!
	if count == 0 {
		return errors.new_literal(err_invalid_input, .invalid_input, 'legacy RPF1 recording contains no records')
	}
	inst_id := next_recording_instance_id()!
	mut st := &RecordingState{
		cfg:              RecordingConfig{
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
		instance_id:      inst_id
		j:                j
		auth_key:         cloned_key
		count:            count
		last_seq:         last_seq
		last_time:        last_time
		last_obs_mono:    last_obs_mono
		has_last:         has_last
		digest:           dig
		legacy_read_only: true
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
	vc := simulation.new_virtual_clock(clock_cfg) or {
		errors.destroy_error(err)
		return errors.new_literal(err_invalid_input, .invalid_input, 'failed to initialize virtual clock')
	}
	return ReplayCursor{
		recording_id_val: rec.state.cfg.recording_id.clone()
		bound_instance:   rec.state.instance_id
		pos_val:          start_offset
		snapshot_len:     rec.state.count
		auth_val:         rec.state.cfg.auth_mode == .hmac_sha256_authenticated
		digest_ok_val:    true
		digest_val:       rec.state.digest
		initialized:      true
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
	mut jrec := rec.state.j.read_seq(u64(c.pos_val) + 1) or {
		return translate_journal_err(err)
	}
	defer {
		jrec.destroy()
	}
	mut raw := jrec.payload_view()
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
		unsafe {
			df.sensor_id.free()
			df.frame_name.free()
			df.source_id.free()
		}
	}
	payload_slice := unsafe { body[df.payload_start..df.payload_start + df.payload_len] }
	calc_dig := inspect.sha256_bytes(payload_slice)
	if !fixed32_equal(calc_dig.bytes(), df.payload_digest) {
		c.digest_ok_val = false
		c.divergences_val++
		return errors.new_literal(err_corrupt_recording, .corrupt, 'replay payload digest mismatch')
	}
	obs_time, recv_time := reconstruct_obs_recv_times(df.obs, df.recv)!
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
		return err
	}
	if df.obs.has_mono && df.obs.mono_ns > c.vclock.now_ns() {
		c.vclock.advance_to_ns(df.obs.mono_ns) or {
			sf.destroy()
			code := errors.code_of(err)
			errors.destroy_error(err)
			if code == simulation.err_limit_exceeded {
				return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'replay virtual clock advance exceeded max_advance_ns')
			}
			return errors.new_literal(err_invalid_input, .invalid_input, 'replay virtual clock advance failed')
		}
	}
	if c.has_prev {
		if df.sequence > c.prev_seq && df.sequence - c.prev_seq > 1 {
			c.seq_gaps_val++
		}
		if obs_time.same_domain(c.prev_time) {
			if delta := c.prev_time.age_at(obs_time) {
				d_ns := u64(delta)
				if d_ns > c.max_gap_ns_val {
					c.max_gap_ns_val = d_ns
				}
				if i64(delta) > i64(rec.state.cfg.max_gap) {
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
	c.prev_seq = df.sequence
	c.prev_time = obs_time
	c.prev_obs_mono = df.obs.mono_ns
	c.pos_val++
	c.frames_val++
	return sf, true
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
