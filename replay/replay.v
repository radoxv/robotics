// Module replay implements the V6 `robotics.replay` surface: durable
// storage.journal-backed sensor-frame Recordings with optional HMAC-SHA256
// authentication, deterministic simulation.VirtualClock fallible ReplayCursor,
// gap/divergence ReplayReport, and zero physical side effects.
// Layer 1: imports robotics.
module replay

import base.context as bctx
import base.errors
import codec.schema
import inspect
import memory
import observations.provenance
import robotics
import simulation
import storage.journal
import storage.pages
import sync
import time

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

// validate enforces all non-empty/positive bounds, valid clock domain/id pair, valid schema version,
// non-unset policies, and non-negative max_gap.
pub fn (c RecordingConfig) validate() ! {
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
	cfg         RecordingConfig
	instance_id u64
mut:
	mtx       sync.Mutex
	j         journal.Journal
	auth_key  []u8
	count     int
	last_seq  u64
	last_time provenance.SampleTime
	has_last  bool
	digest    inspect.Digest
	closed    bool
}

// Recording is a mutex-guarded durable journal of stamped robotics.SensorFrames.
// Single owner (heap-stable mutex handle); call destroy() idempotently under -gc none.
pub struct Recording {
mut:
	state &RecordingState = unsafe { nil }
}

// open_recording_memory opens an in-memory Recording (auth_key must be >= 32 bytes for .hmac_sha256_authenticated, empty otherwise).
pub fn open_recording_memory(cfg RecordingConfig, auth_key []u8) !Recording {
	cfg.validate()!
	_ = auth_key
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// open_recording_file opens or recovers a file-backed Recording on storage.journal.Journal.
pub fn open_recording_file(path string, cfg RecordingConfig, auth_key []u8) !Recording {
	cfg.validate()!
	_ = path
	_ = auth_key
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// is_valid reports whether rec is initialized and not destroyed.
pub fn (rec &Recording) is_valid() bool {
	return rec.state != unsafe { nil }
}

// append validates domain/ordering and appends frame (with optional HMAC tag) to the journal, returning journal seq.
pub fn (mut rec Recording) append(ctx &bctx.Context, frame &robotics.SensorFrame) !u64 {
	_ = ctx
	_ = frame
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// sync flushes pending recording bytes according to RecordingConfig.durability.
pub fn (mut rec Recording) sync() ! {
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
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
	_ = start_offset
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// close closes the underlying journal cleanly.
pub fn (mut rec Recording) close() ! {
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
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
	_ = ctx
	_ = rec
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// report returns an owned ReplayReport summarizing cursor progress, gaps, and authentication status.
pub fn (c &ReplayCursor) report() !ReplayReport {
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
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
