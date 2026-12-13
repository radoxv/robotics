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
pub fn new_missing_sample(frame spatial.FrameId, expected_at provenance.SampleTime, reason quality.Reason) !EpisodeSample {
	if !frame.is_valid() || !expected_at.is_valid() {
		return errors.new_literal(err_invalid_input, .invalid_input, 'invalid frame or expected_at for missing sample')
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

fn compute_episode_digest(spec EpisodeSpec, samples []EpisodeSample) inspect.Digest {
	f_str := spec.frame.name()
	defer {
		unsafe { f_str.free() }
	}
	cap_bytes := 64 + spec.episode_id.len + spec.group_id.len + f_str.len + samples.len * 64
	mut buf := []u8{len: cap_bytes, cap: cap_bytes}
	unsafe { buf.flags.set(.noslices) }
	defer {
		unsafe { buf.free() }
	}
	mut w := codec.new_writer_into(mut buf, .little, dataset_codec_limits(cap_bytes)) or {
		errors.destroy_error(err)
		return inspect.sha256_bytes([]u8{})
	}
	write_str_lp(mut w, spec.episode_id) or {}
	write_str_lp(mut w, spec.group_id) or {}
	write_str_lp(mut w, f_str) or {}
	w.write_u64_le(u64(samples.len)) or {}
	for i := 0; i < samples.len; i++ {
		sp := &samples[i]
		ts := sp.timestamp()
		w.write_u8(u8(ts.domain())) or {}
		w.write_u64_le(ts.domain_id()) or {}
		if m := ts.monotonic_ns() {
			w.write_u8(1) or {}
			w.write_u64_le(m) or {}
		} else {
			w.write_u8(0) or {}
			w.write_u64_le(0) or {}
		}
		if sp.missing_val {
			w.write_u8(1) or {}
			w.write_u8(u8(sp.reason_val)) or {}
		} else {
			w.write_u8(0) or {}
			dig := sp.sensor_frame.payload_digest().bytes()
			for j := 0; j < 32; j++ {
				w.write_u8(dig[j]) or {}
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
	dig := compute_episode_digest(spec, cloned)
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

fn compute_manifest_digest(spec DatasetManifestSpec) inspect.Digest {
	cap_bytes := 128 + spec.dataset_id.len + spec.version.len + spec.license_spdx.len +
		spec.canonical_path.len + spec.provenance_issuer.len
	mut buf := []u8{len: cap_bytes, cap: cap_bytes}
	unsafe { buf.flags.set(.noslices) }
	defer {
		unsafe { buf.free() }
	}
	mut w := codec.new_writer_into(mut buf, .little, dataset_codec_limits(cap_bytes)) or {
		errors.destroy_error(err)
		return inspect.sha256_bytes([]u8{})
	}
	write_str_lp(mut w, spec.dataset_id) or {}
	write_str_lp(mut w, spec.version) or {}
	write_str_lp(mut w, spec.license_spdx) or {}
	write_str_lp(mut w, spec.canonical_path) or {}
	w.write_u32_le(spec.schema_version.major) or {}
	w.write_u32_le(spec.schema_version.minor) or {}
	w.write_u32_le(spec.schema_version.patch) or {}
	write_str_lp(mut w, spec.provenance_issuer) or {}
	pdig := spec.provenance_digest.bytes()
	for i := 0; i < 32; i++ {
		w.write_u8(pdig[i]) or {}
	}
	w.write_u8(u8(spec.classification)) or {}
	w.write_u8(u8(spec.export_clearance)) or {}
	w.write_u8(if spec.consent_verified { u8(1) } else { u8(0) }) or {}
	w.write_u8(if spec.redacted { u8(1) } else { u8(0) }) or {}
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
	dig := compute_manifest_digest(spec)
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
	needed := 4 + (4 + m.id_val.len) + (4 + m.ver_val.len) + (4 + m.license_val.len) +
		(4 + m.path_val.len) + (4 + m.issuer_val.len) + 12 + 32 + 4 + 32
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
	calc_dig := compute_manifest_digest(spec)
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

// SplitSummary holds reproducible group-leakage-free split counts, rule digest, and per-episode assignments.
// Call destroy() idempotently under -gc none.
pub struct SplitSummary {
mut:
	train_cnt     int
	val_cnt       int
	test_cnt      int
	leakage_val   bool
	rule_digest_v inspect.Digest
	initialized   bool
	assignments   []SplitAssignment
}

// is_valid reports whether s is initialized and not destroyed.
pub fn (s &SplitSummary) is_valid() bool {
	return s.initialized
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
}

fn split_by_group_hash(seed u64, group_id string, rule SplitRule) aieval.DatasetSplit {
	cap_bytes := 16 + group_id.len
	mut buf := []u8{len: cap_bytes, cap: cap_bytes}
	unsafe { buf.flags.set(.noslices) }
	defer {
		unsafe { buf.free() }
	}
	mut w := codec.new_writer_into(mut buf, .little, dataset_codec_limits(cap_bytes)) or {
		errors.destroy_error(err)
		return .test
	}
	w.write_u64_le(seed) or {}
	write_str_lp(mut w, group_id) or {}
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

fn compute_rule_digest(rule SplitRule) inspect.Digest {
	mut buf := []u8{len: 32, cap: 32}
	unsafe { buf.flags.set(.noslices) }
	defer {
		unsafe { buf.free() }
	}
	mut w := codec.new_writer_into(mut buf, .little, dataset_codec_limits(32)) or {
		errors.destroy_error(err)
		return inspect.sha256_bytes([]u8{})
	}
	w.write_u8(u8(rule.strategy)) or {}
	w.write_u64_le(rule.seed) or {}
	w.write_u32_le(rule.train_bps) or {}
	w.write_u32_le(rule.validation_bps) or {}
	w.write_u32_le(rule.test_bps) or {}
	written := w.written_len()
	return inspect.sha256_bytes(unsafe { buf[..written] })
}

// new_dataset allocates an empty Dataset bound to cfg and a validated DatasetManifest.
pub fn new_dataset(cfg DatasetConfig, manifest &DatasetManifest) !Dataset {
	cfg.validate()!
	if manifest == unsafe { nil } || !manifest.is_valid() {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized dataset manifest')
	}
	mut eps := []Episode{cap: cfg.max_episodes}
	unsafe { eps.flags.set(.noslices) }
	mut st := &DatasetState{
		cfg:      cfg
		manifest: manifest.clone()
		episodes: eps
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
	for i := 0; i < d.state.episodes.len; i++ {
		if d.state.episodes[i].ep_id_val == ep.ep_id_val {
			return errors.new_literal(err_duplicate_episode, .conflict, 'duplicate episode_id in dataset')
		}
	}
	d.state.episodes << ep.clone()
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
	mut groups := []GroupBucket{cap: n}
	unsafe { groups.flags.set(.noslices) }
	defer {
		unsafe { groups.free() }
	}
	for i := 0; i < n; i++ {
		ep := &d.state.episodes[i]
		mut found_idx := -1
		for g := 0; g < groups.len; g++ {
			if groups[g].group_id == ep.group_id_val {
				found_idx = g
				break
			}
		}
		if found_idx < 0 {
			groups << GroupBucket{
				group_id: ep.group_id_val
				earliest: ep.started_val
				split:    .unset
			}
		} else {
			cmp := ep.started_val.compare_in_domain(groups[found_idx].earliest) or {
				errors.destroy_error(err)
				0
			}
			if cmp < 0 {
				groups[found_idx].earliest = ep.started_val
			}
		}
	}
	if rule.strategy == .deterministic_group_hash {
		for g := 0; g < groups.len; g++ {
			groups[g].split = split_by_group_hash(rule.seed, groups[g].group_id, rule)
		}
	} else {
		// .chronological_group_cut: sort by (earliest, group_id)
		for i := 0; i < groups.len; i++ {
			for j := i + 1; j < groups.len; j++ {
				cmp := groups[j].earliest.compare_in_domain(groups[i].earliest) or {
					errors.destroy_error(err)
					0
				}
				if cmp < 0 || (cmp == 0 && groups[j].group_id < groups[i].group_id) {
					tmp := groups[i]
					groups[i] = groups[j]
					groups[j] = tmp
				}
			}
		}
		m := groups.len
		for k := 0; k < m; k++ {
			pos_bps := u64(k) * u64(10000) / u64(m)
			if pos_bps < u64(rule.train_bps) {
				groups[k].split = .train
			} else if pos_bps < u64(rule.train_bps) + u64(rule.validation_bps) {
				groups[k].split = .validation
			} else {
				groups[k].split = .test
			}
		}
	}
	mut assignments := []SplitAssignment{cap: n}
	unsafe { assignments.flags.set(.noslices) }
	mut train_cnt := 0
	mut val_cnt := 0
	mut test_cnt := 0
	for i := 0; i < n; i++ {
		ep := &d.state.episodes[i]
		mut sp := aieval.DatasetSplit.test
		for g := 0; g < groups.len; g++ {
			if groups[g].group_id == ep.group_id_val {
				sp = groups[g].split
				break
			}
		}
		match sp {
			.train { train_cnt++ }
			.validation { val_cnt++ }
			else { test_cnt++ }
		}
		append_split_assignment(mut assignments, ep, sp)
	}
	return SplitSummary{
		train_cnt:     train_cnt
		val_cnt:       val_cnt
		test_cnt:      test_cnt
		leakage_val:   false
		rule_digest_v: compute_rule_digest(rule)
		initialized:   true
		assignments:   assignments
	}
}

struct GroupSplitPair {
	group_id string
	split    aieval.DatasetSplit
}

// verify_no_leakage independently audits summary and fails with err_data_leakage if any group_id appears in >1 split.
pub fn verify_no_leakage(summary &SplitSummary) ! {
	if summary == unsafe { nil } || !summary.is_valid() {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized split summary')
	}
	mut seen := []GroupSplitPair{cap: summary.assignments.len}
	unsafe { seen.flags.set(.noslices) }
	defer {
		unsafe { seen.free() }
	}
	for i := 0; i < summary.assignments.len; i++ {
		a := &summary.assignments[i]
		mut found := false
		for j := 0; j < seen.len; j++ {
			if seen[j].group_id == a.group_id_val {
				if seen[j].split != a.split_val {
					return errors.new_literal(err_data_leakage, .conflict, 'cross-split group leakage detected')
				}
				found = true
				break
			}
		}
		if !found {
			seen << GroupSplitPair{
				group_id: a.group_id_val
				split:    a.split_val
			}
		}
	}
}

// verify_assignments_no_leakage independently audits arbitrary SplitAssignmentSpecs, failing with err_data_leakage if any group spans >1 split.
pub fn verify_assignments_no_leakage(assignments []SplitAssignmentSpec) ! {
	for a in assignments {
		a.validate()!
	}
	mut seen := []GroupSplitPair{cap: assignments.len}
	unsafe { seen.flags.set(.noslices) }
	defer {
		unsafe { seen.free() }
	}
	for a in assignments {
		mut found := false
		for j := 0; j < seen.len; j++ {
			if seen[j].group_id == a.group_id {
				if seen[j].split != a.split {
					return errors.new_literal(err_data_leakage, .conflict, 'cross-split group leakage detected')
				}
				found = true
				break
			}
		}
		if !found {
			seen << GroupSplitPair{
				group_id: a.group_id
				split:    a.split
			}
		}
	}
}

fn destroy_dataset_state(mut st DatasetState) {
	st.manifest.destroy()
	for i := 0; i < st.episodes.len; i++ {
		st.episodes[i].destroy()
	}
	unsafe { st.episodes.free() }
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
