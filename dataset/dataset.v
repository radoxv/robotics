// Module dataset implements the V6 `robotics.dataset` surface: provenance- and
// privacy-enforced sensory datasets (Dataset, DatasetManifest, Episode,
// EpisodeSample, SplitRule, SplitSummary) with explicit missing-sample markers
// and deterministic zero-group-leakage splits reusing ai.eval.DatasetSplit.
// Layer 1: imports robotics.
module dataset

import ai.eval as aieval
import base.errors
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
	_ = frame
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// new_missing_sample constructs an explicitly absent sample preserving expected timestamp, frame, and quality.Reason.
pub fn new_missing_sample(frame spatial.FrameId, expected_at provenance.SampleTime, reason quality.Reason) !EpisodeSample {
	_ = frame
	_ = expected_at
	_ = reason
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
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
	return EpisodeSample{}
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

// new_episode constructs a validated Episode from samples, verifying monotonic same-domain timestamps and computing SHA-256 digest.
pub fn new_episode(spec EpisodeSpec, samples []&EpisodeSample, max_samples int) !Episode {
	_ = spec
	_ = samples
	_ = max_samples
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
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
	return Episode{}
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

// new_dataset_manifest validates spec and computes its deterministic SHA-256 manifest digest.
pub fn new_dataset_manifest(spec DatasetManifestSpec) !DatasetManifest {
	spec.validate()!
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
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

// encode_into serializes m canonically into dst atomically, returning bytes written.
pub fn (m &DatasetManifest) encode_into(mut dst []u8) !int {
	_ = dst
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// decode_manifest decodes and re-validates a canonically encoded DatasetManifest bounded by max_bytes (> 0).
pub fn decode_manifest(src []u8, max_bytes int) !DatasetManifest {
	if max_bytes <= 0 {
		return errors.new_literal(err_invalid_config, .invalid_input, 'max_bytes must be positive')
	}
	if src.len > max_bytes {
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'encoded manifest exceeds max_bytes')
	}
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// clone returns an independent owned copy of m.
pub fn (m &DatasetManifest) clone() DatasetManifest {
	return DatasetManifest{}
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
	return SplitAssignment{}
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
	_ = index
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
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

// new_dataset allocates an empty Dataset bound to cfg and a validated DatasetManifest.
pub fn new_dataset(cfg DatasetConfig, manifest &DatasetManifest) !Dataset {
	cfg.validate()!
	_ = manifest
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// is_valid reports whether d is initialized and not destroyed.
pub fn (d &Dataset) is_valid() bool {
	return d.state != unsafe { nil }
}

// add_episode adds ep after checking uniqueness, clock domain, and capacity limits.
pub fn (mut d Dataset) add_episode(ep &Episode) ! {
	_ = ep
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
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
	_ = index
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// manifest_clone returns an owned clone of d's DatasetManifest.
pub fn (mut d Dataset) manifest_clone() !DatasetManifest {
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// assign_splits deterministically assigns all episodes by group_id so zero groups ever span splits.
pub fn (mut d Dataset) assign_splits(rule SplitRule) !SplitSummary {
	rule.validate()!
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// verify_no_leakage independently audits summary and fails with err_data_leakage if any group_id appears in >1 split.
pub fn verify_no_leakage(summary &SplitSummary) ! {
	_ = summary
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// verify_assignments_no_leakage independently audits arbitrary SplitAssignmentSpecs, failing with err_data_leakage if any group spans >1 split.
pub fn verify_assignments_no_leakage(assignments []SplitAssignmentSpec) ! {
	for a in assignments {
		a.validate()!
	}
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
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
