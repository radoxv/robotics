// Module dataset implements the V6 `robotics.dataset` surface: provenance- and
// privacy-enforced sensory datasets (Dataset, DatasetManifest, Episode,
// EpisodeSample, SplitRule, SplitSummary) with explicit missing-sample markers
// and deterministic zero-group-leakage splits reusing ai.eval.DatasetSplit.
// Layer 1: imports robotics.
module dataset

import ai.eval as aieval
import base.errors
import codec
import codec.schema
import geometry.spatial
import inspect
import observations.provenance
import observations.quality
import robotics
import security
import security.privacy
import sync

// Disjoint stable error codes for module robotics.dataset (221200..221299).
pub const err_invalid_config = 221201
pub const err_uninitialized = 221202
pub const err_invalid_input = 221203
pub const err_privacy_violation = 221204
pub const err_data_leakage = 221205
pub const err_duplicate_episode = 221206
pub const err_clock_domain_mismatch = 221207
pub const err_limit_exceeded = 221208
pub const err_buffer_too_small = 221209
pub const err_corrupt_manifest = 221210
pub const err_not_implemented = 221299

// allows_cross_split_leakage reports whether episodes sharing group_id can span train/validation/test (always false).
pub fn allows_cross_split_leakage() bool {
	return false
}

// strips_provenance_on_split reports whether splitting strips license/digest provenance metadata (always false).
pub fn strips_provenance_on_split() bool {
	return false
}

// SplitStrategy selects how indivisible group_id buckets are partitioned into train/validation/test splits.
// - .deterministic_group_hash hashes (seed, group_id) to a basis-point bucket in [0, 10000).
// - .chronological_group_cut sorts unique groups by (earliest episode started_at, group_id lexicographic tie-break)
//   and assigns cumulative group counts by basis-point thresholds; empty output splits are allowed when groups are indivisible.
// Zero value .unset fails closed.
pub enum SplitStrategy {
	unset
	deterministic_group_hash
	chronological_group_cut
}

// SplitRule defines reproducible integer basis-point split ratios summing exactly to 10000.
// 0-heap pure value type. Zero value fails validate().
pub struct SplitRule {
pub:
	strategy       SplitStrategy
	seed           u64
	train_bps      u32
	validation_bps u32
	test_bps       u32
}

// validate enforces non-unset strategy and exact basis-point sum train_bps + validation_bps + test_bps == 10000.
pub fn (r SplitRule) validate() ! {
	if r.strategy == .unset {
		return errors.new_literal(err_invalid_config, .invalid_input, 'invalid split strategy')
	}
	sum := u64(r.train_bps) + u64(r.validation_bps) + u64(r.test_bps)
	if sum != u64(10000) {
		return errors.new_literal(err_invalid_config, .invalid_input, 'split basis points must sum to 10000')
	}
}

// EpisodeSample represents either a present SensorFrame or an explicitly marked missing sample (never zero-filled).
// Call destroy() idempotently under -gc none.
pub struct EpisodeSample {
mut:
	missing_val   bool
	reason_val    quality.Reason
	expected_at_v provenance.SampleTime
	frame_val     spatial.FrameId
	initialized   bool
	sensor_frame  robotics.SensorFrame
}

// new_present_sample wraps a cloned present robotics.SensorFrame.
pub fn new_present_sample(frame &robotics.SensorFrame) !EpisodeSample {
	if frame == unsafe { nil } || !frame.is_valid() {
		return errors.new_literal(err_invalid_input, .invalid_input, 'invalid sensor frame for episode sample')
	}
	return EpisodeSample{
		missing_val:   false
		reason_val:    .ok
		expected_at_v: frame.observed_at()
		frame_val:     frame.frame()
		initialized:   true
		sensor_frame:  frame.clone()
	}
}

// new_missing_sample constructs an explicitly absent sample preserving expected timestamp, frame, and quality.Reason.
// Rejects .unset and .ok fail-closed (missing samples must carry an explicit non-ok quality.Reason).
pub fn new_missing_sample(frame spatial.FrameId, expected_at provenance.SampleTime, reason quality.Reason) !EpisodeSample {
	if !frame.is_valid() || !expected_at.is_valid() || reason == .unset || reason == .ok {
		return errors.new_literal(err_invalid_input, .invalid_input, 'invalid frame, expected_at, or reason for missing sample')
	}
	return EpisodeSample{
		missing_val:   true
		reason_val:    reason
		expected_at_v: expected_at
		frame_val:     frame
		initialized:   true
	}
}

// is_valid reports whether s is initialized and not destroyed.
pub fn (s &EpisodeSample) is_valid() bool {
	return s.initialized
}

// is_missing reports whether s represents an explicitly missing observation.
pub fn (s &EpisodeSample) is_missing() bool {
	return s.missing_val
}

// missing_reason returns the quality.Reason for a missing sample.
pub fn (s &EpisodeSample) missing_reason() quality.Reason {
	return s.reason_val
}

// timestamp returns the sample's observed_at (when present) or expected_at (when missing).
pub fn (s &EpisodeSample) timestamp() provenance.SampleTime {
	if s.missing_val {
		return s.expected_at_v
	}
	return s.sensor_frame.observed_at()
}

// frame returns the sample's coordinate FrameId.
pub fn (s &EpisodeSample) frame() spatial.FrameId {
	return s.frame_val
}

// clone returns an independent owned copy of s.
pub fn (s &EpisodeSample) clone() EpisodeSample {
	if !s.initialized {
		return EpisodeSample{}
	}
	if s.missing_val {
		return EpisodeSample{
			missing_val:   true
			reason_val:    s.reason_val
			expected_at_v: s.expected_at_v
			frame_val:     s.frame_val
			initialized:   true
		}
	}
	return EpisodeSample{
		missing_val:   false
		reason_val:    .ok
		expected_at_v: s.expected_at_v
		frame_val:     s.frame_val
		initialized:   true
		sensor_frame:  s.sensor_frame.clone()
	}
}

// destroy releases owned SensorFrame memory idempotently under -gc none.
pub fn (mut s EpisodeSample) destroy() {
	if !s.initialized {
		return
	}
	s.initialized = false
	if !s.missing_val {
		s.sensor_frame.destroy()
	}
	s = EpisodeSample{}
}

// EpisodeSpec supplies borrowed metadata for constructing a validated sensory Episode.
pub struct EpisodeSpec {
pub:
	episode_id string
	group_id   string
	frame      spatial.FrameId
}

// validate enforces non-empty episode_id and group_id and a valid coordinate FrameId.
pub fn (s EpisodeSpec) validate() ! {
	if s.episode_id == '' || s.group_id == '' || !s.frame.is_valid() {
		return errors.new_literal(err_invalid_input, .invalid_input, 'invalid episode spec')
	}
}

// Episode is an owned, clock-domain-consistent sequence of EpisodeSamples with explicit present/missing counts.
// Call destroy() idempotently under -gc none.
pub struct Episode {
mut:
	ep_id_val    string
	group_id_val string
	frame_val    spatial.FrameId
	dom_val      provenance.ClockDomain
	dom_id_val   u64
	started_val  provenance.SampleTime
	ended_val    provenance.SampleTime
	present_cnt  int
	missing_cnt  int
	digest_val   inspect.Digest
	initialized  bool
	samples      []EpisodeSample
}

fn write_str_lp(mut w codec.Writer, s string) ! {
	w.write_uvarint(u64(s.len))!
	for i := 0; i < s.len; i++ {
		w.write_u8(s[i])!
	}
}

fn clone_sample_ptr(sp &EpisodeSample) EpisodeSample {
	return sp.clone()
}

fn clone_sample_val(sp &EpisodeSample) EpisodeSample {
	return sp.clone()
}

fn append_split_assignment(mut dst []SplitAssignment, ep &Episode, sp aieval.DatasetSplit) {
	dst << SplitAssignment{
		ep_id_val:    ep.ep_id_val.clone()
		group_id_val: ep.group_id_val.clone()
		split_val:    sp
		initialized:  true
	}
}

fn checked_add_int(a int, b int) !int {
	if a < 0 || b < 0 || a > max_int - b {
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'dataset buffer capacity overflow')
	}
	return a + b
}

fn uvarint_size(v u64) int {
	mut n := 1
	mut x := v
	for x >= 0x80 {
		x >>= 7
		n++
	}
	return n
}

fn lp_str_size(s string) !int {
	return checked_add_int(uvarint_size(u64(s.len)), s.len)
}

fn fnv1a_64_str(s string) u64 {
	mut h := u64(14695981039346656037)
	for i := 0; i < s.len; i++ {
		h ^= u64(s[i])
		h *= u64(1099511628211)
	}
	return h
}

fn index_table_cap(n int) !int {
	if n < 0 {
		return errors.new_literal(err_invalid_input, .invalid_input, 'negative index cardinality')
	}
	max_items := 1 << 28
	if n > max_items {
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'index cardinality exceeds limit')
	}
	mut cap := 4
	need := u64(n) * 2
	for u64(cap) < need {
		cap <<= 1
	}
	return cap
}

fn sample_time_digest_size(ts provenance.SampleTime) int {
	// domain(1) + domain_id(8) + has_mono(1) + mono(8) + has_wall(1) + wall_fields(19 if present)
	if _ := ts.wall() {
		return 38
	}
	return 19
}

fn write_sample_time_digest(mut w codec.Writer, ts provenance.SampleTime) ! {
	w.write_u8(u8(ts.domain()))!
	w.write_u64_le(ts.domain_id())!
	if m := ts.monotonic_ns() {
		w.write_u8(u8(1))!
		w.write_u64_le(m)!
	} else {
		w.write_u8(u8(0))!
		w.write_u64_le(u64(0))!
	}
	if wt := ts.wall() {
		w.write_u8(u8(1))!
		w.write_i64(wt.unix_seconds())!
		w.write_i32(i32(wt.nanoseconds()))!
		w.write_i32(i32(wt.offset_minutes()))!
		w.write_u8(u8(wt.offset_kind()))!
		w.write_u8(wt.frac_digits())!
		w.write_u8(u8(wt.source()))!
	} else {
		w.write_u8(u8(0))!
	}
}

fn canonical_f64_zero(v f64) f64 {
	return if v == 0.0 { 0.0 } else { v }
}

const episode_digest_v2_tag = 'robotics.dataset.episode.v2'

fn compute_episode_digest(spec EpisodeSpec, samples []EpisodeSample) !inspect.Digest {
	f_str := spec.frame.name()
	defer {
		unsafe { f_str.free() }
	}
	mut cap_bytes := episode_digest_v2_tag.len
	cap_bytes = checked_add_int(cap_bytes, lp_str_size(spec.episode_id)!)!
	cap_bytes = checked_add_int(cap_bytes, lp_str_size(spec.group_id)!)!
	cap_bytes = checked_add_int(cap_bytes, lp_str_size(f_str)!)!
	cap_bytes = checked_add_int(cap_bytes, 8)!
	for i := 0; i < samples.len; i++ {
		sp := &samples[i]
		ts := sp.timestamp()
		cap_bytes = checked_add_int(cap_bytes, sample_time_digest_size(ts))!
		if sp.missing_val {
			cap_bytes = checked_add_int(cap_bytes, 2)!
		} else {
			sf := &sp.sensor_frame
			cap_bytes = checked_add_int(cap_bytes, 1)!
			cap_bytes = checked_add_int(cap_bytes, lp_str_size(sf.sensor_id())!)!
			cap_bytes = checked_add_int(cap_bytes, lp_str_size(sf.source_view().id)!)!
			// sequence(8) + quality(6) + unit dim(8) + scale(8) + offset(8) + payload_digest(32) = 70
			cap_bytes = checked_add_int(cap_bytes, 70)!
			cap_bytes = checked_add_int(cap_bytes, sample_time_digest_size(sf.received_at()))!
		}
	}
	mut buf := []u8{len: cap_bytes, cap: cap_bytes}
	unsafe { buf.flags.set(.noslices) }
	defer {
		unsafe { buf.free() }
	}
	mut w := codec.new_writer_into(mut buf, .little, dataset_codec_limits(cap_bytes)) or {
		errors.destroy_error(err)
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'failed to initialize episode digest writer')
	}
	for i := 0; i < episode_digest_v2_tag.len; i++ {
		w.write_u8(episode_digest_v2_tag[i]) or {
			errors.destroy_error(err)
			return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'failed to encode episode digest tag')
		}
	}
	write_str_lp(mut w, spec.episode_id) or {
		errors.destroy_error(err)
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'failed to encode episode_id for digest')
	}
	write_str_lp(mut w, spec.group_id) or {
		errors.destroy_error(err)
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'failed to encode group_id for digest')
	}
	write_str_lp(mut w, f_str) or {
		errors.destroy_error(err)
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'failed to encode frame for digest')
	}
	w.write_u64_le(u64(samples.len)) or {
		errors.destroy_error(err)
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'failed to encode sample count for digest')
	}
	for i := 0; i < samples.len; i++ {
		sp := &samples[i]
		ts := sp.timestamp()
		write_sample_time_digest(mut w, ts) or {
			errors.destroy_error(err)
			return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'failed to encode sample timestamp for digest')
		}
		if sp.missing_val {
			w.write_u8(u8(1)) or {
				errors.destroy_error(err)
				return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'failed to encode missing flag')
			}
			w.write_u8(u8(sp.reason_val)) or {
				errors.destroy_error(err)
				return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'failed to encode missing reason')
			}
		} else {
			sf := &sp.sensor_frame
			w.write_u8(u8(0)) or {
				errors.destroy_error(err)
				return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'failed to encode present flag')
			}
			write_str_lp(mut w, sf.sensor_id()) or {
				errors.destroy_error(err)
				return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'failed to encode sensor_id for digest')
			}
			write_str_lp(mut w, sf.source_view().id) or {
				errors.destroy_error(err)
				return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'failed to encode source_id for digest')
			}
			w.write_u64_le(sf.sequence()) or {
				errors.destroy_error(err)
				return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'failed to encode sequence for digest')
			}
			q := sf.quality()
			w.write_u8(u8(q.status())) or {
				errors.destroy_error(err)
				return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'failed to encode quality status for digest')
			}
			w.write_u8(u8(q.reason())) or {
				errors.destroy_error(err)
				return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'failed to encode quality reason for digest')
			}
			w.write_u32_le(q.flags()) or {
				errors.destroy_error(err)
				return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'failed to encode quality flags for digest')
			}
			u := sf.unit()
			dim := u.dimension()
			w.write_u8(u8(dim.length)) or {
				errors.destroy_error(err)
				return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'failed to encode unit dim')
			}
			w.write_u8(u8(dim.mass)) or {
				errors.destroy_error(err)
				return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'failed to encode unit dim')
			}
			w.write_u8(u8(dim.time)) or {
				errors.destroy_error(err)
				return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'failed to encode unit dim')
			}
			w.write_u8(u8(dim.current)) or {
				errors.destroy_error(err)
				return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'failed to encode unit dim')
			}
			w.write_u8(u8(dim.temperature)) or {
				errors.destroy_error(err)
				return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'failed to encode unit dim')
			}
			w.write_u8(u8(dim.amount)) or {
				errors.destroy_error(err)
				return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'failed to encode unit dim')
			}
			w.write_u8(u8(dim.luminous)) or {
				errors.destroy_error(err)
				return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'failed to encode unit dim')
			}
			w.write_u8(u8(dim.information)) or {
				errors.destroy_error(err)
				return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'failed to encode unit dim')
			}
			w.write_f64(canonical_f64_zero(u.scale())) or {
				errors.destroy_error(err)
				return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'failed to encode unit scale')
			}
			w.write_f64(canonical_f64_zero(u.offset())) or {
				errors.destroy_error(err)
				return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'failed to encode unit offset')
			}
			write_sample_time_digest(mut w, sf.received_at()) or {
				errors.destroy_error(err)
				return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'failed to encode received_at for digest')
			}
			dig := sf.payload_digest().bytes()
			for j := 0; j < 32; j++ {
				w.write_u8(dig[j]) or {
					errors.destroy_error(err)
					return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'failed to encode payload digest')
				}
			}
		}
	}
	written := w.written_len()
	return inspect.sha256_bytes(unsafe { buf[..written] })
}

// new_episode constructs a validated Episode from samples, verifying monotonic same-domain timestamps and computing SHA-256 digest.
pub fn new_episode(spec EpisodeSpec, samples []&EpisodeSample, max_samples int) !Episode {
	spec.validate()!
	if max_samples <= 0 {
		return errors.new_literal(err_invalid_config, .invalid_input, 'max_samples must be positive')
	}
	if samples.len == 0 {
		return errors.new_literal(err_invalid_input, .invalid_input, 'episode must contain at least one sample')
	}
	if samples.len > max_samples {
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'episode sample count exceeds max_samples')
	}
	mut cloned := []EpisodeSample{cap: samples.len}
	unsafe { cloned.flags.set(.noslices) }
	mut ok := false
	defer {
		if !ok {
			for i := 0; i < cloned.len; i++ {
				cloned[i].destroy()
			}
			unsafe { cloned.free() }
		}
	}
	mut first_ts := provenance.SampleTime{}
	mut prev_ts := provenance.SampleTime{}
	mut present_cnt := 0
	mut missing_cnt := 0
	for i := 0; i < samples.len; i++ {
		sp := samples[i]
		if sp == unsafe { nil } || !sp.is_valid() {
			return errors.new_literal(err_invalid_input, .invalid_input, 'invalid sample in episode')
		}
		if !sp.frame().equals(spec.frame) {
			return errors.new_literal(err_invalid_input, .invalid_input, 'sample frame mismatches episode frame')
		}
		ts := sp.timestamp()
		if !ts.is_valid() {
			return errors.new_literal(err_invalid_input, .invalid_input, 'invalid sample timestamp')
		}
		if i == 0 {
			first_ts = ts
			prev_ts = ts
		} else {
			if !ts.same_domain(first_ts) {
				return errors.new_literal(err_clock_domain_mismatch, .conflict, 'episode sample clock domain mismatch')
			}
			cmp := prev_ts.compare_in_domain(ts) or {
				errors.destroy_error(err)
				return errors.new_literal(err_clock_domain_mismatch, .conflict, 'episode timestamp comparison failed')
			}
			if cmp > 0 {
				return errors.new_literal(err_invalid_input, .invalid_input, 'episode sample timestamps must be non-decreasing')
			}
			prev_ts = ts
		}
		if sp.is_missing() {
			missing_cnt++
		} else {
			present_cnt++
		}
		cloned << clone_sample_ptr(sp)
	}
	dig := compute_episode_digest(spec, cloned)!
	ok = true
	return Episode{
		ep_id_val:    spec.episode_id.clone()
		group_id_val: spec.group_id.clone()
		frame_val:    spec.frame
		dom_val:      first_ts.domain()
		dom_id_val:   first_ts.domain_id()
		started_val:  first_ts
		ended_val:    prev_ts
		present_cnt:  present_cnt
		missing_cnt:  missing_cnt
		digest_val:   dig
		initialized:  true
		samples:      cloned
	}
}

// is_valid reports whether e is initialized and not destroyed.
pub fn (e &Episode) is_valid() bool {
	return e.initialized
}

// episode_id returns a borrowed view of e's unique identifier.
pub fn (e &Episode) episode_id() string {
	return e.ep_id_val
}

// group_id returns a borrowed view of e's leakage-isolation group identifier.
pub fn (e &Episode) group_id() string {
	return e.group_id_val
}

// present_count returns the count of present observations in e.
pub fn (e &Episode) present_count() int {
	return e.present_cnt
}

// missing_count returns the count of explicitly missing observations in e.
pub fn (e &Episode) missing_count() int {
	return e.missing_cnt
}

// sample_count returns total samples (present + missing) in e.
pub fn (e &Episode) sample_count() int {
	return e.samples.len
}

// digest returns e's SHA-256 Digest.
pub fn (e &Episode) digest() inspect.Digest {
	return e.digest_val
}

// clone returns an independent owned copy of e.
pub fn (e &Episode) clone() Episode {
	if !e.initialized {
		return Episode{}
	}
	mut cloned := []EpisodeSample{cap: e.samples.len}
	unsafe { cloned.flags.set(.noslices) }
	for i := 0; i < e.samples.len; i++ {
		cloned << clone_sample_val(&e.samples[i])
	}
	return Episode{
		ep_id_val:    e.ep_id_val.clone()
		group_id_val: e.group_id_val.clone()
		frame_val:    e.frame_val
		dom_val:      e.dom_val
		dom_id_val:   e.dom_id_val
		started_val:  e.started_val
		ended_val:    e.ended_val
		present_cnt:  e.present_cnt
		missing_cnt:  e.missing_cnt
		digest_val:   e.digest_val
		initialized:  true
		samples:      cloned
	}
}

// destroy releases owned samples and strings idempotently under -gc none.
pub fn (mut e Episode) destroy() {
	if !e.initialized {
		return
	}
	e.initialized = false
	for i := 0; i < e.samples.len; i++ {
		e.samples[i].destroy()
	}
	unsafe { e.samples.free() }
	if e.ep_id_val != '' {
		unsafe { e.ep_id_val.free() }
	}
	if e.group_id_val != '' {
		unsafe { e.group_id_val.free() }
	}
	e = Episode{}
}

// DatasetManifestSpec supplies borrowed license, schema, provenance, and privacy metadata for DatasetManifest.
pub struct DatasetManifestSpec {
pub:
	dataset_id        string
	version           string
	license_spdx      string
	canonical_path    string
	schema_version    schema.SchemaVersion
	provenance_issuer string
	provenance_digest inspect.Digest
	classification    privacy.DataClassification
	export_clearance  privacy.ExportClearance
	consent_verified  bool
	redacted          bool
}

// validate enforces privacy fail-closed rules (PII/sensitive_pii require redaction and verified consent) and provenance completeness.
pub fn (m DatasetManifestSpec) validate() ! {
	if m.dataset_id == '' || m.version == '' || m.license_spdx == ''
		|| !security.is_canonical_path(m.canonical_path) || m.provenance_issuer == ''
		|| !m.provenance_digest.is_valid() || m.classification == .unset
		|| m.export_clearance == .unset {
		return errors.new_literal(err_invalid_config, .invalid_input, 'invalid dataset manifest spec')
	}
	m.schema_version.validate() or {
		errors.destroy_error(err)
		return errors.new_literal(err_invalid_config, .invalid_input, 'invalid dataset schema version')
	}
	if m.classification == .pii || m.classification == .sensitive_pii {
		if !m.redacted || !m.consent_verified {
			return errors.new_literal(err_privacy_violation, .conflict, 'pii dataset requires redaction and verified consent')
		}
		if m.export_clearance == .public_export {
			return errors.new_literal(err_privacy_violation, .conflict, 'pii dataset cannot have public_export clearance')
		}
	}
}

// DatasetManifest is an owned, digested dataset provenance and privacy manifest.
// Call destroy() idempotently under -gc none.
pub struct DatasetManifest {
mut:
	id_val        string
	ver_val       string
	license_val   string
	path_val      string
	schema_val    schema.SchemaVersion
	issuer_val    string
	prov_digest   inspect.Digest
	class_val     privacy.DataClassification
	clearance_val privacy.ExportClearance
	consent_val   bool
	redacted_val  bool
	digest_val    inspect.Digest
	initialized   bool
}

const manifest_magic = [u8(`R`), `D`, `M`, `1`]!

fn dataset_codec_limits(max_bytes int) codec.Limits {
	lim := if max_bytes < 64 { u64(64) } else { u64(max_bytes) }
	return codec.Limits{
		max_frame_bytes:   lim
		max_nesting_depth: 4
		max_elements:      64
		max_string_bytes:  lim
	}
}

fn compute_manifest_digest(spec DatasetManifestSpec) !inspect.Digest {
	mut cap_bytes := lp_str_size(spec.dataset_id)!
	cap_bytes = checked_add_int(cap_bytes, lp_str_size(spec.version)!)!
	cap_bytes = checked_add_int(cap_bytes, lp_str_size(spec.license_spdx)!)!
	cap_bytes = checked_add_int(cap_bytes, lp_str_size(spec.canonical_path)!)!
	cap_bytes = checked_add_int(cap_bytes, 12)!
	cap_bytes = checked_add_int(cap_bytes, lp_str_size(spec.provenance_issuer)!)!
	cap_bytes = checked_add_int(cap_bytes, 36)!
	mut buf := []u8{len: cap_bytes, cap: cap_bytes}
	unsafe { buf.flags.set(.noslices) }
	defer {
		unsafe { buf.free() }
	}
	mut w := codec.new_writer_into(mut buf, .little, dataset_codec_limits(cap_bytes)) or {
		errors.destroy_error(err)
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'failed to initialize manifest digest writer')
	}
	write_str_lp(mut w, spec.dataset_id) or {
		errors.destroy_error(err)
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'failed to encode manifest dataset_id')
	}
	write_str_lp(mut w, spec.version) or {
		errors.destroy_error(err)
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'failed to encode manifest version')
	}
	write_str_lp(mut w, spec.license_spdx) or {
		errors.destroy_error(err)
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'failed to encode manifest license')
	}
	write_str_lp(mut w, spec.canonical_path) or {
		errors.destroy_error(err)
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'failed to encode manifest path')
	}
	w.write_u32_le(spec.schema_version.major) or {
		errors.destroy_error(err)
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'failed to encode schema major')
	}
	w.write_u32_le(spec.schema_version.minor) or {
		errors.destroy_error(err)
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'failed to encode schema minor')
	}
	w.write_u32_le(spec.schema_version.patch) or {
		errors.destroy_error(err)
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'failed to encode schema patch')
	}
	write_str_lp(mut w, spec.provenance_issuer) or {
		errors.destroy_error(err)
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'failed to encode provenance issuer')
	}
	pdig := spec.provenance_digest.bytes()
	for i := 0; i < 32; i++ {
		w.write_u8(pdig[i]) or {
			errors.destroy_error(err)
			return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'failed to encode provenance digest')
		}
	}
	w.write_u8(u8(spec.classification)) or {
		errors.destroy_error(err)
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'failed to encode classification')
	}
	w.write_u8(u8(spec.export_clearance)) or {
		errors.destroy_error(err)
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'failed to encode export clearance')
	}
	w.write_u8(if spec.consent_verified { u8(1) } else { u8(0) }) or {
		errors.destroy_error(err)
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'failed to encode consent flag')
	}
	w.write_u8(if spec.redacted { u8(1) } else { u8(0) }) or {
		errors.destroy_error(err)
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'failed to encode redacted flag')
	}
	written := w.written_len()
	return inspect.sha256_bytes(unsafe { buf[..written] })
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
	return inspect.digest_from_hex(hex_str)
}

fn fixed32_equal(a [32]u8, b [32]u8) bool {
	for i := 0; i < 32; i++ {
		if a[i] != b[i] {
			return false
		}
	}
	return true
}

// new_dataset_manifest validates spec and computes its deterministic SHA-256 manifest digest.
pub fn new_dataset_manifest(spec DatasetManifestSpec) !DatasetManifest {
	spec.validate()!
	dig := compute_manifest_digest(spec)!
	return DatasetManifest{
		id_val:        spec.dataset_id.clone()
		ver_val:       spec.version.clone()
		license_val:   spec.license_spdx.clone()
		path_val:      spec.canonical_path.clone()
		schema_val:    spec.schema_version
		issuer_val:    spec.provenance_issuer.clone()
		prov_digest:   spec.provenance_digest
		class_val:     spec.classification
		clearance_val: spec.export_clearance
		consent_val:   spec.consent_verified
		redacted_val:  spec.redacted
		digest_val:    dig
		initialized:   true
	}
}

// is_valid reports whether m is initialized and not destroyed.
pub fn (m &DatasetManifest) is_valid() bool {
	return m.initialized
}

// dataset_id returns a borrowed view of m's identifier.
pub fn (m &DatasetManifest) dataset_id() string {
	return m.id_val
}

// license_spdx returns a borrowed view of m's SPDX license expression.
pub fn (m &DatasetManifest) license_spdx() string {
	return m.license_val
}

// classification returns m's security.privacy.DataClassification.
pub fn (m &DatasetManifest) classification() privacy.DataClassification {
	return m.class_val
}

// digest returns m's deterministic SHA-256 manifest Digest.
pub fn (m &DatasetManifest) digest() inspect.Digest {
	return m.digest_val
}

struct DecodedManifestRaw {
	dataset_id        string
	version           string
	license_spdx      string
	canonical_path    string
	schema_version    schema.SchemaVersion
	provenance_issuer string
	provenance_digest [32]u8
	classification    privacy.DataClassification
	export_clearance  privacy.ExportClearance
	consent_verified  bool
	redacted          bool
	manifest_digest   [32]u8
}

fn decode_manifest_raw(src []u8) !DecodedManifestRaw {
	if src.len < 80 {
		return errors.new_literal(err_corrupt_manifest, .corrupt, 'truncated encoded manifest')
	}
	mut r := &codec.Reader{}
	unsafe {
		*r = codec.new_reader(src, .little, dataset_codec_limits(src.len)) or {
			errors.destroy_error(err)
			free(r)
			return errors.new_literal(err_corrupt_manifest, .corrupt, 'invalid manifest reader')
		}
	}
	defer {
		unsafe { free(r) }
	}
	m0 := r.read_u8()!
	m1 := r.read_u8()!
	m2 := r.read_u8()!
	m3 := r.read_u8()!
	if m0 != manifest_magic[0] || m1 != manifest_magic[1] || m2 != manifest_magic[2]
		|| m3 != manifest_magic[3] {
		return errors.new_literal(err_corrupt_manifest, .corrupt, 'invalid manifest magic')
	}
	id_b := r.read_length_prefixed_view()!
	ver_b := r.read_length_prefixed_view()!
	lic_b := r.read_length_prefixed_view()!
	path_b := r.read_length_prefixed_view()!
	iss_b := r.read_length_prefixed_view()!
	maj := r.read_u32_le()!
	min := r.read_u32_le()!
	pat := r.read_u32_le()!
	pdig_v := r.read_bytes_view(32)!
	cls_u8 := r.read_u8()!
	clr_u8 := r.read_u8()!
	con_u8 := r.read_u8()!
	red_u8 := r.read_u8()!
	mdig_v := r.read_bytes_view(32)!
	if !r.is_eof() {
		return errors.new_literal(err_corrupt_manifest, .corrupt, 'trailing bytes in encoded manifest')
	}
	if con_u8 > 1 || red_u8 > 1 {
		return errors.new_literal(err_corrupt_manifest, .corrupt, 'non-canonical boolean byte in encoded manifest')
	}
	cls := match cls_u8 {
		1 { privacy.DataClassification.public_data }
		2 { privacy.DataClassification.internal }
		3 { privacy.DataClassification.confidential }
		4 { privacy.DataClassification.pii }
		5 { privacy.DataClassification.sensitive_pii }
		else {
			return errors.new_literal(err_corrupt_manifest, .corrupt, 'invalid data classification')
		}
	}
	clr := match clr_u8 {
		1 { privacy.ExportClearance.public_export }
		2 { privacy.ExportClearance.internal_only }
		3 { privacy.ExportClearance.restricted_partner }
		else {
			return errors.new_literal(err_corrupt_manifest, .corrupt, 'invalid export clearance')
		}
	}
	mut pdig := [32]u8{}
	mut mdig := [32]u8{}
	for i := 0; i < 32; i++ {
		pdig[i] = pdig_v[i]
		mdig[i] = mdig_v[i]
	}
	return DecodedManifestRaw{
		dataset_id:        id_b.bytestr()
		version:           ver_b.bytestr()
		license_spdx:      lic_b.bytestr()
		canonical_path:    path_b.bytestr()
		schema_version:    schema.SchemaVersion{
			major: maj
			minor: min
			patch: pat
		}
		provenance_issuer: iss_b.bytestr()
		provenance_digest: pdig
		classification:    cls
		export_clearance:  clr
		consent_verified:  con_u8 != 0
		redacted:          red_u8 != 0
		manifest_digest:   mdig
	}
}

// encode_into serializes m canonically into dst atomically, returning bytes written.
pub fn (m &DatasetManifest) encode_into(mut dst []u8) !int {
	if !m.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized dataset manifest')
	}
	mut needed := checked_add_int(4, lp_str_size(m.id_val)!)!
	needed = checked_add_int(needed, lp_str_size(m.ver_val)!)!
	needed = checked_add_int(needed, lp_str_size(m.license_val)!)!
	needed = checked_add_int(needed, lp_str_size(m.path_val)!)!
	needed = checked_add_int(needed, lp_str_size(m.issuer_val)!)!
	needed = checked_add_int(needed, 12 + 32 + 4 + 32)!
	if dst.len < needed {
		return errors.new_literal(err_buffer_too_small, .invalid_input, 'destination buffer too small for dataset manifest')
	}
	mut w := codec.new_writer_into(mut dst, .little, dataset_codec_limits(needed)) or {
		errors.destroy_error(err)
		return errors.new_literal(err_invalid_input, .invalid_input, 'failed to initialize manifest writer')
	}
	w.write_u8(manifest_magic[0])!
	w.write_u8(manifest_magic[1])!
	w.write_u8(manifest_magic[2])!
	w.write_u8(manifest_magic[3])!
	write_str_lp(mut w, m.id_val)!
	write_str_lp(mut w, m.ver_val)!
	write_str_lp(mut w, m.license_val)!
	write_str_lp(mut w, m.path_val)!
	write_str_lp(mut w, m.issuer_val)!
	w.write_u32_le(m.schema_val.major)!
	w.write_u32_le(m.schema_val.minor)!
	w.write_u32_le(m.schema_val.patch)!
	pdig := m.prov_digest.bytes()
	for i := 0; i < 32; i++ {
		w.write_u8(pdig[i])!
	}
	w.write_u8(u8(m.class_val))!
	w.write_u8(u8(m.clearance_val))!
	w.write_u8(if m.consent_val { u8(1) } else { u8(0) })!
	w.write_u8(if m.redacted_val { u8(1) } else { u8(0) })!
	mdig := m.digest_val.bytes()
	for i := 0; i < 32; i++ {
		w.write_u8(mdig[i])!
	}
	return w.written_len()
}

// decode_manifest decodes and re-validates a canonically encoded DatasetManifest bounded by max_bytes (> 0).
pub fn decode_manifest(src []u8, max_bytes int) !DatasetManifest {
	if max_bytes <= 0 {
		return errors.new_literal(err_invalid_config, .invalid_input, 'max_bytes must be positive')
	}
	if src.len > max_bytes {
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'encoded manifest exceeds max_bytes')
	}
	raw := decode_manifest_raw(src) or {
		code := errors.code_of(err)
		if code == err_corrupt_manifest {
			return err
		}
		errors.destroy_error(err)
		return errors.new_literal(err_corrupt_manifest, .corrupt, 'corrupt encoded manifest')
	}
	defer {
		unsafe {
			raw.dataset_id.free()
			raw.version.free()
			raw.license_spdx.free()
			raw.canonical_path.free()
			raw.provenance_issuer.free()
		}
	}
	prov_dig := digest_from_bytes32(raw.provenance_digest) or {
		errors.destroy_error(err)
		return errors.new_literal(err_corrupt_manifest, .corrupt, 'invalid provenance digest in manifest')
	}
	spec := DatasetManifestSpec{
		dataset_id:        raw.dataset_id
		version:           raw.version
		license_spdx:      raw.license_spdx
		canonical_path:    raw.canonical_path
		schema_version:    raw.schema_version
		provenance_issuer: raw.provenance_issuer
		provenance_digest: prov_dig
		classification:    raw.classification
		export_clearance:  raw.export_clearance
		consent_verified:  raw.consent_verified
		redacted:          raw.redacted
	}
	spec.validate()!
	calc_dig := compute_manifest_digest(spec)!
	if !fixed32_equal(calc_dig.bytes(), raw.manifest_digest) {
		return errors.new_literal(err_corrupt_manifest, .corrupt, 'manifest digest mismatch')
	}
	return DatasetManifest{
		id_val:        raw.dataset_id.clone()
		ver_val:       raw.version.clone()
		license_val:   raw.license_spdx.clone()
		path_val:      raw.canonical_path.clone()
		schema_val:    raw.schema_version
		issuer_val:    raw.provenance_issuer.clone()
		prov_digest:   prov_dig
		class_val:     raw.classification
		clearance_val: raw.export_clearance
		consent_val:   raw.consent_verified
		redacted_val:  raw.redacted
		digest_val:    calc_dig
		initialized:   true
	}
}

// clone returns an independent owned copy of m.
pub fn (m &DatasetManifest) clone() DatasetManifest {
	if !m.initialized {
		return DatasetManifest{}
	}
	return DatasetManifest{
		id_val:        m.id_val.clone()
		ver_val:       m.ver_val.clone()
		license_val:   m.license_val.clone()
		path_val:      m.path_val.clone()
		schema_val:    m.schema_val
		issuer_val:    m.issuer_val.clone()
		prov_digest:   m.prov_digest
		class_val:     m.class_val
		clearance_val: m.clearance_val
		consent_val:   m.consent_val
		redacted_val:  m.redacted_val
		digest_val:    m.digest_val
		initialized:   true
	}
}

// destroy releases owned strings idempotently under -gc none.
pub fn (mut m DatasetManifest) destroy() {
	if !m.initialized {
		return
	}
	m.initialized = false
	if m.id_val != '' {
		unsafe { m.id_val.free() }
	}
	if m.ver_val != '' {
		unsafe { m.ver_val.free() }
	}
	if m.license_val != '' {
		unsafe { m.license_val.free() }
	}
	if m.path_val != '' {
		unsafe { m.path_val.free() }
	}
	if m.issuer_val != '' {
		unsafe { m.issuer_val.free() }
	}
	m = DatasetManifest{}
}

// SplitAssignment maps one episode_id (and its group_id) to an ai.eval.DatasetSplit.
// Call destroy() idempotently under -gc none.
pub struct SplitAssignment {
mut:
	ep_id_val    string
	group_id_val string
	split_val    aieval.DatasetSplit
	initialized  bool
}

// episode_id returns a borrowed view of a's episode identifier.
pub fn (a &SplitAssignment) episode_id() string {
	return a.ep_id_val
}

// group_id returns a borrowed view of a's group identifier.
pub fn (a &SplitAssignment) group_id() string {
	return a.group_id_val
}

// split returns a's assigned ai.eval.DatasetSplit.
pub fn (a &SplitAssignment) split() aieval.DatasetSplit {
	return a.split_val
}

// clone returns an independent owned copy of a.
pub fn (a &SplitAssignment) clone() SplitAssignment {
	if !a.initialized {
		return SplitAssignment{}
	}
	return SplitAssignment{
		ep_id_val:    a.ep_id_val.clone()
		group_id_val: a.group_id_val.clone()
		split_val:    a.split_val
		initialized:  true
	}
}

// destroy releases owned strings idempotently under -gc none.
pub fn (mut a SplitAssignment) destroy() {
	if !a.initialized {
		return
	}
	a.initialized = false
	if a.ep_id_val != '' {
		unsafe { a.ep_id_val.free() }
	}
	if a.group_id_val != '' {
		unsafe { a.group_id_val.free() }
	}
	a = SplitAssignment{}
}

// SplitSummary holds reproducible group-leakage-free split counts, rule digest,
// dataset snapshot digest binding, and per-episode assignments.
// Call destroy() idempotently under -gc none.
pub struct SplitSummary {
mut:
	train_cnt        int
	val_cnt          int
	test_cnt         int
	leakage_val      bool
	rule_digest_v    inspect.Digest
	dataset_digest_v inspect.Digest
	initialized      bool
	assignments      []SplitAssignment
}

// is_valid reports whether s is initialized and not destroyed.
pub fn (s &SplitSummary) is_valid() bool {
	return s.initialized
}

// dataset_digest returns the deterministic SHA-256 snapshot digest binding s to the source Dataset.
pub fn (s &SplitSummary) dataset_digest() inspect.Digest {
	return s.dataset_digest_v
}

// verify_episodes_in_split verifies in O(A + S) that every episode_id in episode_ids is assigned
// strictly to required_split without cloning SplitAssignments.
pub fn (s &SplitSummary) verify_episodes_in_split(episode_ids []string, required_split aieval.DatasetSplit) ! {
	if !s.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized split summary')
	}
	if required_split == .unset {
		return errors.new_literal(err_invalid_config, .invalid_input, 'invalid required_split')
	}
	slot_cap := index_table_cap(s.assignments.len)!
	mask := u64(slot_cap - 1)
	mut ep_slots := []int{len: slot_cap, cap: slot_cap}
	unsafe { ep_slots.flags.set(.noslices) }
	defer {
		unsafe { ep_slots.free() }
	}
	for i := 0; i < s.assignments.len; i++ {
		eid := s.assignments[i].ep_id_val
		mut pos := int(fnv1a_64_str(eid) & mask)
		for {
			cur := ep_slots[pos]
			if cur == 0 {
				ep_slots[pos] = i + 1
				break
			}
			if s.assignments[cur - 1].ep_id_val == eid {
				return errors.new_literal(err_data_leakage, .conflict, 'duplicate episode_id in split summary')
			}
			pos = int(u64(pos + 1) & mask)
		}
	}
	for eid in episode_ids {
		if eid == '' {
			return errors.new_literal(err_invalid_input, .invalid_input, 'empty episode_id for split verification')
		}
		mut pos := int(fnv1a_64_str(eid) & mask)
		mut matched := false
		for {
			cur := ep_slots[pos]
			if cur == 0 {
				break
			}
			if s.assignments[cur - 1].ep_id_val == eid {
				matched = s.assignments[cur - 1].split_val == required_split
				break
			}
			pos = int(u64(pos + 1) & mask)
		}
		if !matched {
			return errors.new_literal(err_invalid_input, .invalid_input, 'episode_id not in required dataset split')
		}
	}
}

// train_count returns the number of episodes assigned to .train.
pub fn (s &SplitSummary) train_count() int {
	return s.train_cnt
}

// validation_count returns the number of episodes assigned to .validation.
pub fn (s &SplitSummary) validation_count() int {
	return s.val_cnt
}

// test_count returns the number of episodes assigned to .test.
pub fn (s &SplitSummary) test_count() int {
	return s.test_cnt
}

// group_leakage_detected reports whether any group_id spans multiple splits.
pub fn (s &SplitSummary) group_leakage_detected() bool {
	return s.leakage_val
}

// assignment_count returns the total number of per-episode SplitAssignments.
pub fn (s &SplitSummary) assignment_count() int {
	return s.assignments.len
}

// assignment_at returns an owned clone of the SplitAssignment at index.
pub fn (s &SplitSummary) assignment_at(index int) !SplitAssignment {
	if !s.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized split summary')
	}
	if index < 0 || index >= s.assignments.len {
		return errors.new_literal(err_invalid_input, .invalid_input, 'assignment index out of bounds')
	}
	return s.assignments[index].clone()
}

// destroy releases owned assignments idempotently under -gc none.
pub fn (mut s SplitSummary) destroy() {
	if !s.initialized {
		return
	}
	s.initialized = false
	for i := 0; i < s.assignments.len; i++ {
		s.assignments[i].destroy()
	}
	unsafe { s.assignments.free() }
	s = SplitSummary{}
}

// SplitAssignmentSpec supplies borrowed fields for independent black-box leakage auditing.
pub struct SplitAssignmentSpec {
pub:
	episode_id string
	group_id   string
	split      aieval.DatasetSplit
}

// validate enforces non-empty episode_id/group_id and non-unset DatasetSplit.
pub fn (s SplitAssignmentSpec) validate() ! {
	if s.episode_id == '' || s.group_id == '' || s.split == .unset {
		return errors.new_literal(err_invalid_input, .invalid_input, 'invalid split assignment spec')
	}
}

// DatasetConfig bounds episode and sample counts and locks the dataset clock domain.
// Zero value fails validate().
pub struct DatasetConfig {
pub:
	max_episodes            int
	max_samples_per_episode int
	clock_domain            provenance.ClockDomain
	clock_domain_id         u64
}

// validate enforces positive capacities and valid clock_domain/clock_domain_id pairing.
pub fn (c DatasetConfig) validate() ! {
	if c.max_episodes <= 0 || c.max_samples_per_episode <= 0 || c.clock_domain == .unset {
		return errors.new_literal(err_invalid_config, .invalid_input, 'invalid dataset config')
	}
	robotics.validate_clock_domain(c.clock_domain, c.clock_domain_id) or {
		errors.destroy_error(err)
		return errors.new_literal(err_invalid_config, .invalid_input, 'invalid dataset clock_domain_id for clock_domain')
	}
}

struct DatasetState {
	cfg DatasetConfig
mut:
	mtx      sync.Mutex
	manifest DatasetManifest
	episodes []Episode
	ep_index []int
}

// Dataset is a mutex-guarded collection of provenance-verified sensory Episodes.
// Single owner (heap-stable mutex handle); call destroy() idempotently under -gc none.
pub struct Dataset {
mut:
	state &DatasetState = unsafe { nil }
}

struct GroupBucket {
mut:
	group_id string
	earliest provenance.SampleTime
	split    aieval.DatasetSplit
	orig_idx int
	key_sec  i64
	key_ns   u64
	has_key  bool
}

fn split_by_group_hash(seed u64, group_id string, rule SplitRule) !aieval.DatasetSplit {
	cap_bytes := checked_add_int(8, lp_str_size(group_id)!)!
	mut buf := []u8{len: cap_bytes, cap: cap_bytes}
	unsafe { buf.flags.set(.noslices) }
	defer {
		unsafe { buf.free() }
	}
	mut w := codec.new_writer_into(mut buf, .little, dataset_codec_limits(cap_bytes)) or {
		errors.destroy_error(err)
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'failed to initialize group hash writer')
	}
	w.write_u64_le(seed) or {
		errors.destroy_error(err)
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'failed to encode split seed')
	}
	write_str_lp(mut w, group_id) or {
		errors.destroy_error(err)
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'failed to encode group_id for split hash')
	}
	written := w.written_len()
	dig := inspect.sha256_bytes(unsafe { buf[..written] })
	sum := dig.bytes()
	val := u64(sum[0]) | (u64(sum[1]) << 8) | (u64(sum[2]) << 16) | (u64(sum[3]) << 24) |
		(u64(sum[4]) << 32) | (u64(sum[5]) << 40) | (u64(sum[6]) << 48) | (u64(sum[7]) << 56)
	bucket := val % u64(10000)
	if bucket < u64(rule.train_bps) {
		return .train
	}
	if bucket < u64(rule.train_bps) + u64(rule.validation_bps) {
		return .validation
	}
	return .test
}

fn compute_rule_digest(rule SplitRule) !inspect.Digest {
	mut buf := []u8{len: 21, cap: 21}
	unsafe { buf.flags.set(.noslices) }
	defer {
		unsafe { buf.free() }
	}
	mut w := codec.new_writer_into(mut buf, .little, dataset_codec_limits(32)) or {
		errors.destroy_error(err)
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'failed to initialize rule digest writer')
	}
	w.write_u8(u8(rule.strategy)) or {
		errors.destroy_error(err)
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'failed to encode rule strategy')
	}
	w.write_u64_le(rule.seed) or {
		errors.destroy_error(err)
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'failed to encode rule seed')
	}
	w.write_u32_le(rule.train_bps) or {
		errors.destroy_error(err)
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'failed to encode rule train_bps')
	}
	w.write_u32_le(rule.validation_bps) or {
		errors.destroy_error(err)
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'failed to encode rule validation_bps')
	}
	w.write_u32_le(rule.test_bps) or {
		errors.destroy_error(err)
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'failed to encode rule test_bps')
	}
	written := w.written_len()
	return inspect.sha256_bytes(unsafe { buf[..written] })
}

const dataset_snapshot_tag = 'robotics.dataset.snapshot.v1'

fn compute_dataset_snapshot_digest(manifest_digest inspect.Digest, episodes []Episode) !inspect.Digest {
	mut cap_bytes := checked_add_int(dataset_snapshot_tag.len, 32 + 8)!
	for i := 0; i < episodes.len; i++ {
		cap_bytes = checked_add_int(cap_bytes, lp_str_size(episodes[i].ep_id_val)!)!
		cap_bytes = checked_add_int(cap_bytes, lp_str_size(episodes[i].group_id_val)!)!
		cap_bytes = checked_add_int(cap_bytes, 32)!
	}
	mut buf := []u8{len: cap_bytes, cap: cap_bytes}
	unsafe { buf.flags.set(.noslices) }
	defer {
		unsafe { buf.free() }
	}
	mut w := codec.new_writer_into(mut buf, .little, dataset_codec_limits(cap_bytes)) or {
		errors.destroy_error(err)
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'failed to initialize dataset snapshot writer')
	}
	for i := 0; i < dataset_snapshot_tag.len; i++ {
		w.write_u8(dataset_snapshot_tag[i]) or {
			errors.destroy_error(err)
			return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'failed to encode snapshot tag')
		}
	}
	mb := manifest_digest.bytes()
	for i := 0; i < 32; i++ {
		w.write_u8(mb[i]) or {
			errors.destroy_error(err)
			return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'failed to encode manifest digest')
		}
	}
	w.write_u64_le(u64(episodes.len)) or {
		errors.destroy_error(err)
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'failed to encode episode count')
	}
	for i := 0; i < episodes.len; i++ {
		ep := &episodes[i]
		write_str_lp(mut w, ep.ep_id_val) or {
			errors.destroy_error(err)
			return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'failed to encode episode id for snapshot')
		}
		write_str_lp(mut w, ep.group_id_val) or {
			errors.destroy_error(err)
			return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'failed to encode group id for snapshot')
		}
		eb := ep.digest_val.bytes()
		for j := 0; j < 32; j++ {
			w.write_u8(eb[j]) or {
				errors.destroy_error(err)
				return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'failed to encode episode digest for snapshot')
			}
		}
	}
	written := w.written_len()
	return inspect.sha256_bytes(unsafe { buf[..written] })
}

fn dataset_has_episode_id(st &DatasetState, ep_id string) bool {
	if st.ep_index.len == 0 {
		return false
	}
	mask := u64(st.ep_index.len - 1)
	mut pos := int(fnv1a_64_str(ep_id) & mask)
	for {
		cur := st.ep_index[pos]
		if cur == 0 {
			return false
		}
		if st.episodes[cur - 1].ep_id_val == ep_id {
			return true
		}
		pos = int(u64(pos + 1) & mask)
	}
	return false
}

fn dataset_insert_episode_index(mut st DatasetState, ep_idx int) ! {
	if u64(st.episodes.len) * 2 > u64(st.ep_index.len) {
		new_cap := index_table_cap(st.episodes.len)!
		mut next_tbl := []int{len: new_cap, cap: new_cap}
		unsafe { next_tbl.flags.set(.noslices) }
		mask := u64(new_cap - 1)
		for i := 0; i < st.episodes.len; i++ {
			mut pos := int(fnv1a_64_str(st.episodes[i].ep_id_val) & mask)
			for next_tbl[pos] != 0 {
				pos = int(u64(pos + 1) & mask)
			}
			next_tbl[pos] = i + 1
		}
		unsafe {
			if st.ep_index.cap > 0 {
				st.ep_index.free()
			}
		}
		st.ep_index = next_tbl
		return
	}
	mask := u64(st.ep_index.len - 1)
	mut pos := int(fnv1a_64_str(st.episodes[ep_idx].ep_id_val) & mask)
	for st.ep_index[pos] != 0 {
		pos = int(u64(pos + 1) & mask)
	}
	st.ep_index[pos] = ep_idx + 1
}

struct GroupRun {
	start int
	len   int
}

fn group_bucket_compare_fallback(a GroupBucket, b GroupBucket) int {
	av := a.earliest.is_valid()
	bv := b.earliest.is_valid()
	if av != bv {
		return if av { 1 } else { -1 }
	}
	if av && bv {
		ad := int(a.earliest.domain())
		bd := int(b.earliest.domain())
		if ad != bd {
			return if ad < bd { -1 } else { 1 }
		}
		aid := a.earliest.domain_id()
		bid := b.earliest.domain_id()
		if aid != bid {
			return if aid < bid { -1 } else { 1 }
		}
		cmp := a.earliest.compare_in_domain(b.earliest) or {
			errors.destroy_error(err)
			0
		}
		if cmp != 0 {
			return cmp
		}
	}
	if a.group_id < b.group_id {
		return -1
	}
	if a.group_id > b.group_id {
		return 1
	}
	return 0
}

fn group_bucket_less_or_eq_at(arr []GroupBucket, i int, j int) bool {
	if arr[i].has_key && arr[j].has_key {
		if arr[i].key_sec != arr[j].key_sec {
			return arr[i].key_sec < arr[j].key_sec
		}
		if arr[i].key_ns != arr[j].key_ns {
			return arr[i].key_ns < arr[j].key_ns
		}
		return arr[i].group_id <= arr[j].group_id
	}
	return group_bucket_compare_fallback(arr[i], arr[j]) <= 0
}

fn group_bucket_strictly_less_at(arr []GroupBucket, i int, j int) bool {
	if arr[i].has_key && arr[j].has_key {
		if arr[i].key_sec != arr[j].key_sec {
			return arr[i].key_sec < arr[j].key_sec
		}
		if arr[i].key_ns != arr[j].key_ns {
			return arr[i].key_ns < arr[j].key_ns
		}
		return arr[i].group_id < arr[j].group_id
	}
	return group_bucket_compare_fallback(arr[i], arr[j]) < 0
}

fn group_bucket_less_or_eq_2(a []GroupBucket, i int, b []GroupBucket, j int) bool {
	if a[i].has_key && b[j].has_key {
		if a[i].key_sec != b[j].key_sec {
			return a[i].key_sec < b[j].key_sec
		}
		if a[i].key_ns != b[j].key_ns {
			return a[i].key_ns < b[j].key_ns
		}
		return a[i].group_id <= b[j].group_id
	}
	return group_bucket_compare_fallback(a[i], b[j]) <= 0
}

fn group_bucket_strictly_less_2(a []GroupBucket, i int, b []GroupBucket, j int) bool {
	if a[i].has_key && b[j].has_key {
		if a[i].key_sec != b[j].key_sec {
			return a[i].key_sec < b[j].key_sec
		}
		if a[i].key_ns != b[j].key_ns {
			return a[i].key_ns < b[j].key_ns
		}
		return a[i].group_id < b[j].group_id
	}
	return group_bucket_compare_fallback(a[i], b[j]) < 0
}

fn reverse_group_buckets(mut groups []GroupBucket, start int, end int) {
	mut lo := start
	mut hi := end - 1
	for lo < hi {
		tmp := groups[lo]
		groups[lo] = groups[hi]
		groups[hi] = tmp
		lo++
		hi--
	}
}

fn populate_group_bucket_keys(mut groups []GroupBucket) {
	m := groups.len
	if m == 0 {
		return
	}
	first_t := groups[0].earliest
	if !first_t.is_valid() {
		for i := 0; i < m; i++ {
			groups[i].has_key = false
		}
		return
	}
	is_wall := first_t.domain() == .wall_utc
	for i := 0; i < m; i++ {
		st := groups[i].earliest
		if !st.is_valid() || !st.same_domain(first_t) {
			for k := 0; k < m; k++ {
				groups[k].has_key = false
			}
			return
		}
		if is_wall {
			if wt := st.wall() {
				groups[i].key_sec = wt.unix_seconds()
				groups[i].key_ns = u64(wt.nanoseconds())
				groups[i].has_key = true
			} else {
				for k := 0; k < m; k++ {
					groups[k].has_key = false
				}
				return
			}
		} else {
			if mn := st.monotonic_ns() {
				groups[i].key_sec = 0
				groups[i].key_ns = mn
				groups[i].has_key = true
			} else {
				for k := 0; k < m; k++ {
					groups[k].has_key = false
				}
				return
			}
		}
	}
}

fn binary_insert_group_buckets(mut groups []GroupBucket, start int, run_end int, end int) {
	for i := run_end; i < end; i++ {
		mut lo := start
		mut hi := i
		for lo < hi {
			mid := lo + (hi - lo) / 2
			if group_bucket_less_or_eq_at(groups, mid, i) {
				lo = mid + 1
			} else {
				hi = mid
			}
		}
		if lo < i {
			val := groups[i]
			for p := i; p > lo; p-- {
				groups[p] = groups[p - 1]
			}
			groups[lo] = val
		}
	}
}

fn merge_group_runs_stable(mut a []GroupBucket, mut scratch []GroupBucket, start int, len1 int, len2 int) {
	s2 := start + len1
	if group_bucket_less_or_eq_at(a, s2 - 1, s2) {
		return
	}
	// Binary-trim leading elements of run 1 already <= first element of run 2.
	mut s1 := start
	mut l1 := len1
	{
		mut lo := 0
		mut hi := l1
		for lo < hi {
			mid := lo + (hi - lo) / 2
			if group_bucket_less_or_eq_at(a, s1 + mid, s2) {
				lo = mid + 1
			} else {
				hi = mid
			}
		}
		s1 += lo
		l1 -= lo
		if l1 == 0 {
			return
		}
	}
	// Binary-trim trailing elements of run 2 already >= last element of run 1.
	mut l2 := len2
	last1_idx := s1 + l1 - 1
	{
		mut lo := 0
		mut hi := l2
		for lo < hi {
			mid := lo + (hi - lo) / 2
			if group_bucket_strictly_less_at(a, s2 + mid, last1_idx) {
				lo = mid + 1
			} else {
				hi = mid
			}
		}
		l2 = lo
		if l2 == 0 {
			return
		}
	}
	// Copy only the smaller run into scratch (<= m/2 elements).
	if l1 <= l2 {
		for p := 0; p < l1; p++ {
			scratch[p] = a[s1 + p]
		}
		mut i := 0
		mut j := s2
		mut k := s1
		end2 := s2 + l2
		for i < l1 && j < end2 {
			if group_bucket_less_or_eq_2(scratch, i, a, j) {
				a[k] = scratch[i]
				i++
			} else {
				a[k] = a[j]
				j++
			}
			k++
		}
		for i < l1 {
			a[k] = scratch[i]
			i++
			k++
		}
	} else {
		for p := 0; p < l2; p++ {
			scratch[p] = a[s2 + p]
		}
		mut i := s1 + l1 - 1
		mut j := l2 - 1
		mut k := s2 + l2 - 1
		for i >= s1 && j >= 0 {
			if group_bucket_strictly_less_2(scratch, j, a, i) {
				a[k] = a[i]
				i--
			} else {
				a[k] = scratch[j]
				j--
			}
			k--
		}
		for j >= 0 {
			a[k] = scratch[j]
			j--
			k--
		}
	}
}

fn sort_group_buckets_stable(mut groups []GroupBucket) {
	m := groups.len
	if m <= 1 {
		return
	}
	populate_group_bucket_keys(mut groups)
	mut stack := []GroupRun{}
	unsafe { stack.flags.set(.noslices) }
	defer {
		if stack.cap > 0 {
			unsafe { stack.free() }
		}
	}
	mut scratch := []GroupBucket{}
	unsafe { scratch.flags.set(.noslices) }
	defer {
		if scratch.cap > 0 {
			unsafe { scratch.free() }
		}
	}
	mut sp := 0
	min_run := 16
	mut pos := 0
	for pos < m {
		mut end := pos + 1
		if end < m {
			if group_bucket_less_or_eq_at(groups, pos, end) {
				end++
				for end < m && group_bucket_less_or_eq_at(groups, end - 1, end) {
					end++
				}
			} else {
				// Strictly descending run only so equal keys preserve relative order.
				end++
				for end < m && group_bucket_strictly_less_at(groups, end, end - 1) {
					end++
				}
				reverse_group_buckets(mut groups, pos, end)
			}
		}
		mut run_len := end - pos
		if pos == 0 && run_len == m {
			// Single natural run (already sorted or strictly reversed): zero allocations.
			return
		}
		if run_len < min_run && end < m {
			mut force_end := pos + min_run
			if force_end > m {
				force_end = m
			}
			binary_insert_group_buckets(mut groups, pos, end, force_end)
			end = force_end
			run_len = end - pos
		}
		if pos == 0 && run_len == m {
			return
		}
		if stack.cap == 0 {
			// Fibonacci growth guarantees <= 92 active runs for any 64-bit array length.
			stack = []GroupRun{len: 128, cap: 128}
			unsafe { stack.flags.set(.noslices) }
		}
		if scratch.cap == 0 {
			half := m / 2 + 1
			scratch = []GroupBucket{len: half, cap: half}
			unsafe { scratch.flags.set(.noslices) }
		}
		stack[sp] = GroupRun{
			start: pos
			len:   run_len
		}
		sp++
		pos = end
		// Auger-Nicaud-Pivoteau 4-run Timsort merge-collapse invariant.
		for sp > 1 {
			mut n := sp - 2
			if (n > 0 && stack[n - 1].len <= stack[n].len + stack[n + 1].len)
				|| (n > 1 && stack[n - 2].len <= stack[n - 1].len + stack[n].len) {
				if stack[n - 1].len < stack[n + 1].len {
					n--
				}
				merge_group_runs_stable(mut groups, mut scratch, stack[n].start, stack[n].len,
					stack[n + 1].len)
				stack[n] = GroupRun{
					start: stack[n].start
					len:   stack[n].len + stack[n + 1].len
				}
				for t := n + 1; t + 1 < sp; t++ {
					stack[t] = stack[t + 1]
				}
				sp--
			} else if stack[n].len <= stack[n + 1].len {
				merge_group_runs_stable(mut groups, mut scratch, stack[n].start, stack[n].len,
					stack[n + 1].len)
				stack[n] = GroupRun{
					start: stack[n].start
					len:   stack[n].len + stack[n + 1].len
				}
				sp--
			} else {
				break
			}
		}
	}
	for sp > 1 {
		mut n := sp - 2
		if n > 0 && stack[n - 1].len < stack[n + 1].len {
			n--
		}
		merge_group_runs_stable(mut groups, mut scratch, stack[n].start, stack[n].len,
			stack[n + 1].len)
		stack[n] = GroupRun{
			start: stack[n].start
			len:   stack[n].len + stack[n + 1].len
		}
		for t := n + 1; t + 1 < sp; t++ {
			stack[t] = stack[t + 1]
		}
		sp--
	}
}

// new_dataset allocates an empty Dataset bound to cfg and a validated DatasetManifest.
pub fn new_dataset(cfg DatasetConfig, manifest &DatasetManifest) !Dataset {
	cfg.validate()!
	if manifest == unsafe { nil } || !manifest.is_valid() {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized dataset manifest')
	}
	init_cap := if cfg.max_episodes < 64 { cfg.max_episodes } else { 64 }
	mut eps := []Episode{cap: init_cap}
	unsafe { eps.flags.set(.noslices) }
	mut ep_idx := []int{len: 16, cap: 16}
	unsafe { ep_idx.flags.set(.noslices) }
	mut st := &DatasetState{
		cfg:      cfg
		manifest: manifest.clone()
		episodes: eps
		ep_index: ep_idx
	}
	st.mtx.init()
	return Dataset{
		state: st
	}
}

// is_valid reports whether d is initialized and not destroyed.
pub fn (d &Dataset) is_valid() bool {
	return d.state != unsafe { nil }
}

// add_episode adds ep after checking uniqueness, clock domain, and capacity limits.
pub fn (mut d Dataset) add_episode(ep &Episode) ! {
	if d.state == unsafe { nil } {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized dataset')
	}
	if ep == unsafe { nil } || !ep.is_valid() {
		return errors.new_literal(err_invalid_input, .invalid_input, 'invalid episode')
	}
	d.state.mtx.lock()
	defer {
		d.state.mtx.unlock()
	}
	if ep.sample_count() > d.state.cfg.max_samples_per_episode {
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'episode exceeds max_samples_per_episode')
	}
	if d.state.episodes.len >= d.state.cfg.max_episodes {
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'dataset exceeds max_episodes')
	}
	if ep.dom_val != d.state.cfg.clock_domain || ep.dom_id_val != d.state.cfg.clock_domain_id {
		return errors.new_literal(err_clock_domain_mismatch, .conflict, 'episode clock domain mismatches dataset')
	}
	if dataset_has_episode_id(d.state, ep.ep_id_val) {
		return errors.new_literal(err_duplicate_episode, .conflict, 'duplicate episode_id in dataset')
	}
	ep_idx := d.state.episodes.len
	d.state.episodes << ep.clone()
	dataset_insert_episode_index(mut d.state, ep_idx) or {
		mut last := d.state.episodes[ep_idx]
		last.destroy()
		unsafe {
			d.state.episodes.len = ep_idx
		}
		return err
	}
}

// snapshot_digest returns the deterministic SHA-256 identity digest over d's manifest and ordered episodes.
pub fn (mut d Dataset) snapshot_digest() !inspect.Digest {
	if d.state == unsafe { nil } {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized dataset')
	}
	d.state.mtx.lock()
	defer {
		d.state.mtx.unlock()
	}
	return compute_dataset_snapshot_digest(d.state.manifest.digest(), d.state.episodes)
}

// verify_split_matches fails closed if summary is uninitialized or does not match d's current snapshot digest.
pub fn (mut d Dataset) verify_split_matches(summary &SplitSummary) ! {
	if d.state == unsafe { nil } {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized dataset')
	}
	if summary == unsafe { nil } || !summary.is_valid() || !summary.dataset_digest_v.is_valid() {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized split summary')
	}
	cur_dig := d.snapshot_digest()!
	if !summary.dataset_digest_v.equal(cur_dig) {
		return errors.new_literal(err_data_leakage, .conflict, 'split summary does not match current dataset snapshot')
	}
}

// episode_count returns the number of episodes stored in d.
pub fn (mut d Dataset) episode_count() int {
	if d.state == unsafe { nil } {
		return 0
	}
	d.state.mtx.lock()
	n := d.state.episodes.len
	d.state.mtx.unlock()
	return n
}

// episode_at returns an independent owned clone of the Episode at index.
pub fn (mut d Dataset) episode_at(index int) !Episode {
	if d.state == unsafe { nil } {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized dataset')
	}
	d.state.mtx.lock()
	defer {
		d.state.mtx.unlock()
	}
	if index < 0 || index >= d.state.episodes.len {
		return errors.new_literal(err_invalid_input, .invalid_input, 'episode index out of bounds')
	}
	return d.state.episodes[index].clone()
}

// manifest_clone returns an owned clone of d's DatasetManifest.
pub fn (mut d Dataset) manifest_clone() !DatasetManifest {
	if d.state == unsafe { nil } {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized dataset')
	}
	d.state.mtx.lock()
	defer {
		d.state.mtx.unlock()
	}
	return d.state.manifest.clone()
}

// assign_splits deterministically assigns all episodes by group_id so zero groups ever span splits.
pub fn (mut d Dataset) assign_splits(rule SplitRule) !SplitSummary {
	rule.validate()!
	if d.state == unsafe { nil } {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized dataset')
	}
	d.state.mtx.lock()
	defer {
		d.state.mtx.unlock()
	}
	n := d.state.episodes.len
	rule_dig := compute_rule_digest(rule)!
	ds_dig := compute_dataset_snapshot_digest(d.state.manifest.digest(), d.state.episodes)!
	mut groups := []GroupBucket{cap: n}
	unsafe { groups.flags.set(.noslices) }
	defer {
		unsafe { groups.free() }
	}
	slot_cap := index_table_cap(n)!
	mask := u64(slot_cap - 1)
	mut group_slots := []int{len: slot_cap, cap: slot_cap}
	unsafe { group_slots.flags.set(.noslices) }
	defer {
		unsafe { group_slots.free() }
	}
	mut ep_group_idx := []int{len: n, cap: n}
	unsafe { ep_group_idx.flags.set(.noslices) }
	defer {
		unsafe { ep_group_idx.free() }
	}
	for i := 0; i < n; i++ {
		ep := &d.state.episodes[i]
		gid := ep.group_id_val
		mut pos := int(fnv1a_64_str(gid) & mask)
		mut gidx := -1
		for {
			cur := group_slots[pos]
			if cur == 0 {
				gidx = groups.len
				groups << GroupBucket{
					group_id: gid
					earliest: ep.started_val
					split:    .unset
					orig_idx: gidx
				}
				group_slots[pos] = gidx + 1
				break
			}
			if groups[cur - 1].group_id == gid {
				gidx = cur - 1
				cmp := ep.started_val.compare_in_domain(groups[gidx].earliest) or {
					errors.destroy_error(err)
					0
				}
				if cmp < 0 {
					groups[gidx].earliest = ep.started_val
				}
				break
			}
			pos = int(u64(pos + 1) & mask)
		}
		ep_group_idx[i] = gidx
	}
	mut group_splits := []aieval.DatasetSplit{len: groups.len, cap: groups.len}
	unsafe { group_splits.flags.set(.noslices) }
	defer {
		unsafe { group_splits.free() }
	}
	if rule.strategy == .deterministic_group_hash {
		for g := 0; g < groups.len; g++ {
			sp := split_by_group_hash(rule.seed, groups[g].group_id, rule)!
			groups[g].split = sp
			group_splits[g] = sp
		}
	} else {
		// .chronological_group_cut: adaptive natural-run merge sort by (earliest, group_id)
		sort_group_buckets_stable(mut groups)
		m := groups.len
		for k := 0; k < m; k++ {
			pos_bps := u64(k) * u64(10000) / u64(m)
			mut sp := aieval.DatasetSplit.test
			if pos_bps < u64(rule.train_bps) {
				sp = .train
			} else if pos_bps < u64(rule.train_bps) + u64(rule.validation_bps) {
				sp = .validation
			}
			groups[k].split = sp
			group_splits[groups[k].orig_idx] = sp
		}
	}
	mut assignments := []SplitAssignment{cap: n}
	unsafe { assignments.flags.set(.noslices) }
	mut train_cnt := 0
	mut val_cnt := 0
	mut test_cnt := 0
	for i := 0; i < n; i++ {
		ep := &d.state.episodes[i]
		sp := group_splits[ep_group_idx[i]]
		match sp {
			.train { train_cnt++ }
			.validation { val_cnt++ }
			else { test_cnt++ }
		}
		append_split_assignment(mut assignments, ep, sp)
	}
	return SplitSummary{
		train_cnt:        train_cnt
		val_cnt:          val_cnt
		test_cnt:         test_cnt
		leakage_val:      false
		rule_digest_v:    rule_dig
		dataset_digest_v: ds_dig
		initialized:      true
		assignments:      assignments
	}
}

// verify_no_leakage independently audits summary in O(N) and fails with err_data_leakage
// if any group_id spans >1 split or any episode_id appears more than once.
pub fn verify_no_leakage(summary &SplitSummary) ! {
	if summary == unsafe { nil } || !summary.is_valid() || !summary.dataset_digest_v.is_valid() {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized split summary')
	}
	n := summary.assignments.len
	slot_cap := index_table_cap(n)!
	mask := u64(slot_cap - 1)
	mut group_slots := []int{len: slot_cap, cap: slot_cap}
	mut ep_slots := []int{len: slot_cap, cap: slot_cap}
	unsafe {
		group_slots.flags.set(.noslices)
		ep_slots.flags.set(.noslices)
	}
	defer {
		unsafe {
			group_slots.free()
			ep_slots.free()
		}
	}
	for i := 0; i < n; i++ {
		a := &summary.assignments[i]
		mut epos := int(fnv1a_64_str(a.ep_id_val) & mask)
		for {
			cur := ep_slots[epos]
			if cur == 0 {
				ep_slots[epos] = i + 1
				break
			}
			if summary.assignments[cur - 1].ep_id_val == a.ep_id_val {
				return errors.new_literal(err_data_leakage, .conflict, 'duplicate episode_id across split assignments')
			}
			epos = int(u64(epos + 1) & mask)
		}
		mut gpos := int(fnv1a_64_str(a.group_id_val) & mask)
		for {
			cur := group_slots[gpos]
			if cur == 0 {
				group_slots[gpos] = i + 1
				break
			}
			if summary.assignments[cur - 1].group_id_val == a.group_id_val {
				if summary.assignments[cur - 1].split_val != a.split_val {
					return errors.new_literal(err_data_leakage, .conflict, 'cross-split group leakage detected')
				}
				break
			}
			gpos = int(u64(gpos + 1) & mask)
		}
	}
}

// verify_assignments_no_leakage independently audits arbitrary SplitAssignmentSpecs in O(N),
// failing with err_data_leakage if any group spans >1 split or any episode_id repeats across assignments.
pub fn verify_assignments_no_leakage(assignments []SplitAssignmentSpec) ! {
	for a in assignments {
		a.validate()!
	}
	n := assignments.len
	slot_cap := index_table_cap(n)!
	mask := u64(slot_cap - 1)
	mut group_slots := []int{len: slot_cap, cap: slot_cap}
	mut ep_slots := []int{len: slot_cap, cap: slot_cap}
	unsafe {
		group_slots.flags.set(.noslices)
		ep_slots.flags.set(.noslices)
	}
	defer {
		unsafe {
			group_slots.free()
			ep_slots.free()
		}
	}
	for i := 0; i < n; i++ {
		a := assignments[i]
		mut epos := int(fnv1a_64_str(a.episode_id) & mask)
		for {
			cur := ep_slots[epos]
			if cur == 0 {
				ep_slots[epos] = i + 1
				break
			}
			if assignments[cur - 1].episode_id == a.episode_id {
				return errors.new_literal(err_data_leakage, .conflict, 'duplicate episode_id across split assignments')
			}
			epos = int(u64(epos + 1) & mask)
		}
		mut gpos := int(fnv1a_64_str(a.group_id) & mask)
		for {
			cur := group_slots[gpos]
			if cur == 0 {
				group_slots[gpos] = i + 1
				break
			}
			if assignments[cur - 1].group_id == a.group_id {
				if assignments[cur - 1].split != a.split {
					return errors.new_literal(err_data_leakage, .conflict, 'cross-split group leakage detected')
				}
				break
			}
			gpos = int(u64(gpos + 1) & mask)
		}
	}
}

fn destroy_dataset_state(mut st DatasetState) {
	st.manifest.destroy()
	for i := 0; i < st.episodes.len; i++ {
		st.episodes[i].destroy()
	}
	unsafe {
		st.episodes.free()
		if st.ep_index.cap > 0 {
			st.ep_index.free()
		}
	}
	st.mtx.destroy()
}

// destroy releases all episodes, manifest, mutex, and heap state idempotently under -gc none.
pub fn (mut d Dataset) destroy() {
	if d.state == unsafe { nil } {
		return
	}
	d.state.mtx.lock()
	d.state.mtx.unlock()
	destroy_dataset_state(mut d.state)
	unsafe { free(d.state) }
	d.state = unsafe { nil }
}
