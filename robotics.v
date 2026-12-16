// Module robotics implements the V6 root `robotics` surface: REP-103/NED
// coordinate conventions, explicit freshness policy, absence-preserving
// JointState, digest-stamped SensorFrame, SE(3) composition helpers reusing
// geometry.spatial, and ClockSync delegating directly to wire.timesync.
// Layer 0: root module with zero internal robotics imports.
module robotics

import base.context as bctx
import base.errors
import geometry
import geometry.spatial
import inspect
import kernels.units
import math
import observations.provenance
import observations.quality
import time
import wire.timesync

// Library semantic version matching v.mod.
pub const version = '0.4.0'

// Disjoint stable error codes for root module robotics (220000..220099).
pub const err_invalid_config = 220001
pub const err_uninitialized = 220002
pub const err_invalid_input = 220003
pub const err_frame_mismatch = 220004
pub const err_unit_mismatch = 220005
pub const err_clock_domain_mismatch = 220006
pub const err_stale_data = 220007
pub const err_unusable_quality = 220008
pub const err_future_timestamp = 220009
pub const err_duplicate_joint = 220010
pub const err_limit_exceeded = 220011
pub const err_buffer_too_small = 220012
pub const err_not_found = 220013
pub const err_sync_failed = 220014
pub const err_not_implemented = 220099

// has_physical_actuation_authority reports whether radoxv/robotics holds physical actuation authority (always false).
pub fn has_physical_actuation_authority() bool {
	return false
}

// allows_implicit_unit_conversion reports whether robotics APIs silently convert physical units (always false).
pub fn allows_implicit_unit_conversion() bool {
	return false
}

// Convention selects the physical coordinate-axis convention. Zero value .unset fails closed.
pub enum Convention {
	unset
	rep103_enu
	ned
}

// JointKind classifies a robot joint's kinematic degree of freedom. Zero value .unset fails closed.
pub enum JointKind {
	unset
	revolute
	continuous
	prismatic
	fixed
}

// FreshnessPolicy governs observation freshness and quality usability checks.
// 0-heap pure value type. Zero value fails validate().
pub struct FreshnessPolicy {
pub:
	max_age   time.Duration
	usability quality.UsabilityPolicy
}

// validate rejects negative max_age or .unset usability policy fail-closed.
pub fn (p FreshnessPolicy) validate() ! {
	if i64(p.max_age) < 0 || p.usability == .unset {
		return errors.new_literal(err_invalid_config, .invalid_input, 'invalid freshness policy')
	}
}

// JointSampleSpec supplies borrowed parameters to construct a validated JointSample.
// Missing position, velocity, or effort fields must set has_* = false (absence != zero).
// Physical units are explicitly separated per measurement dimension (position, velocity, effort).
pub struct JointSampleSpec {
pub:
	name          string
	kind          JointKind
	has_position  bool
	position      f64
	position_unit units.Unit
	has_velocity  bool
	velocity      f64
	velocity_unit units.Unit
	has_effort    bool
	effort        f64
	effort_unit   units.Unit
	quality       quality.Quality
}

// validate enforces non-empty name, non-unset kind, valid quality, finite present measurements,
// and explicit valid units matching each present measurement's physical dimension.
pub fn (s JointSampleSpec) validate() ! {
	if s.name == '' || s.kind == .unset || !s.quality.is_valid() {
		return errors.new_literal(err_invalid_input, .invalid_input, 'invalid joint sample spec')
	}
	if s.has_position {
		if !math.is_finite(s.position) || !s.position_unit.is_valid() {
			return errors.new_literal(err_invalid_input, .invalid_input, 'joint position requires finite value and valid position_unit')
		}
		if s.kind == .prismatic
			&& !s.position_unit.dimension().equals(units.unit_meter().dimension()) {
			return errors.new_literal(err_unit_mismatch, .conflict, 'prismatic joint position_unit must have length dimension')
		}
		if (s.kind == .revolute || s.kind == .continuous)
			&& !s.position_unit.dimension().equals(units.unit_scalar().dimension()) {
			return errors.new_literal(err_unit_mismatch, .conflict, 'rotational joint position_unit must be dimensionless radians')
		}
	}
	if s.has_velocity {
		if !math.is_finite(s.velocity) || !s.velocity_unit.is_valid() {
			return errors.new_literal(err_invalid_input, .invalid_input, 'joint velocity requires finite value and valid velocity_unit')
		}
	}
	if s.has_effort {
		if !math.is_finite(s.effort) || !s.effort_unit.is_valid() {
			return errors.new_literal(err_invalid_input, .invalid_input, 'joint effort requires finite value and valid effort_unit')
		}
		if s.kind == .prismatic
			&& !s.effort_unit.dimension().equals(units.unit_newton().dimension())
			&& !s.effort_unit.dimension().equals(units.unit_scalar().dimension()) {
			return errors.new_literal(err_unit_mismatch, .conflict, 'prismatic joint effort_unit must have force or scalar dimension')
		}
	}
}

// JointSample is an owned single-joint observation preserving absence vs zero and per-dimension units.
// Call destroy() idempotently under -gc none.
pub struct JointSample {
mut:
	name_val     string
	kind_val     JointKind
	has_pos      bool
	pos_val      f64
	pos_unit_val units.Unit
	has_vel      bool
	vel_val      f64
	vel_unit_val units.Unit
	has_eff      bool
	eff_val      f64
	eff_unit_val units.Unit
	qual_val     quality.Quality
	initialized  bool
}

// new_joint_sample validates spec and clones its owned identifier.
pub fn new_joint_sample(spec JointSampleSpec) !JointSample {
	spec.validate()!
	return JointSample{
		name_val:     spec.name.clone()
		kind_val:     spec.kind
		has_pos:      spec.has_position
		pos_val:      if spec.has_position { spec.position } else { 0.0 }
		pos_unit_val: if spec.has_position { spec.position_unit } else { units.Unit{} }
		has_vel:      spec.has_velocity
		vel_val:      if spec.has_velocity { spec.velocity } else { 0.0 }
		vel_unit_val: if spec.has_velocity { spec.velocity_unit } else { units.Unit{} }
		has_eff:      spec.has_effort
		eff_val:      if spec.has_effort { spec.effort } else { 0.0 }
		eff_unit_val: if spec.has_effort { spec.effort_unit } else { units.Unit{} }
		qual_val:     spec.quality
		initialized:  true
	}
}

// is_valid reports whether js was validly constructed and not destroyed.
pub fn (js &JointSample) is_valid() bool {
	return js.initialized
}

// name returns a borrowed view of js's joint identifier.
pub fn (js &JointSample) name() string {
	return js.name_val
}

// kind returns js's kinematic JointKind.
pub fn (js &JointSample) kind() JointKind {
	return js.kind_val
}

// position returns the measured joint position, or none when absent.
pub fn (js &JointSample) position() ?f64 {
	if !js.initialized || !js.has_pos {
		return none
	}
	return js.pos_val
}

// velocity returns the measured joint velocity, or none when absent.
pub fn (js &JointSample) velocity() ?f64 {
	if !js.initialized || !js.has_vel {
		return none
	}
	return js.vel_val
}

// effort returns the measured joint effort, or none when absent.
pub fn (js &JointSample) effort() ?f64 {
	if !js.initialized || !js.has_eff {
		return none
	}
	return js.eff_val
}

// position_unit returns js's position physical Unit (zero invalid Unit if position absent).
pub fn (js &JointSample) position_unit() units.Unit {
	return js.pos_unit_val
}

// velocity_unit returns js's velocity physical Unit (zero invalid Unit if velocity absent).
pub fn (js &JointSample) velocity_unit() units.Unit {
	return js.vel_unit_val
}

// effort_unit returns js's effort physical Unit (zero invalid Unit if effort absent).
pub fn (js &JointSample) effort_unit() units.Unit {
	return js.eff_unit_val
}

// quality returns js's observation Quality.
pub fn (js &JointSample) quality() quality.Quality {
	return js.qual_val
}

// clone returns an independent owned copy of js.
pub fn (js &JointSample) clone() JointSample {
	if !js.initialized {
		return JointSample{}
	}
	return JointSample{
		name_val:     js.name_val.clone()
		kind_val:     js.kind_val
		has_pos:      js.has_pos
		pos_val:      js.pos_val
		pos_unit_val: js.pos_unit_val
		has_vel:      js.has_vel
		vel_val:      js.vel_val
		vel_unit_val: js.vel_unit_val
		has_eff:      js.has_eff
		eff_val:      js.eff_val
		eff_unit_val: js.eff_unit_val
		qual_val:     js.qual_val
		initialized:  true
	}
}

// destroy releases owned memory idempotently under -gc none.
pub fn (mut js JointSample) destroy() {
	if !js.initialized {
		return
	}
	js.initialized = false
	if js.name_val != '' {
		unsafe { js.name_val.free() }
	}
	js = JointSample{}
}

// JointStateConfig bounds JointState construction. Zero value fails validate().
pub struct JointStateConfig {
pub:
	robot_id    string
	frame       spatial.FrameId
	observed_at provenance.SampleTime
	quality     quality.Quality
	revision    u64
	max_joints  int
}

// validate enforces non-empty robot_id, valid frame/time/quality, positive revision and max_joints.
pub fn (c JointStateConfig) validate() ! {
	if c.robot_id == '' || !c.frame.is_valid() || !c.observed_at.is_valid()
		|| !c.quality.is_valid() || c.revision == 0 || c.max_joints <= 0 {
		return errors.new_literal(err_invalid_config, .invalid_input, 'invalid joint state config')
	}
}

struct JointStateState {
mut:
	robot_id_val string
	frame_val    spatial.FrameId
	obs_at       provenance.SampleTime
	qual_val     quality.Quality
	rev_val      u64
	samples      []JointSample
}

// JointState is an owned, bounded snapshot of robot joint observations.
// Single owner; call destroy() idempotently under -gc none.
pub struct JointState {
mut:
	state &JointStateState = unsafe { nil }
}

// new_joint_state constructs a validated JointState rejecting duplicate joint names and overflow.
pub fn new_joint_state(cfg JointStateConfig, specs []JointSampleSpec) !JointState {
	cfg.validate()!
	if specs.len > cfg.max_joints {
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'joint count exceeds max_joints')
	}
	mut samples := []JointSample{cap: specs.len}
	unsafe { samples.flags.set(.noslices) }
	mut ok := false
	defer {
		if !ok {
			for i := 0; i < samples.len; i++ {
				samples[i].destroy()
			}
			unsafe { samples.free() }
		}
	}
	for i := 0; i < specs.len; i++ {
		spec := specs[i]
		spec.validate()!
		for j := 0; j < samples.len; j++ {
			if samples[j].name_val == spec.name {
				return errors.new_literal(err_duplicate_joint, .conflict, 'duplicate joint name in joint state')
			}
		}
		samples << new_joint_sample(spec)!
	}
	ok = true
	return JointState{
		state: &JointStateState{
			robot_id_val: cfg.robot_id.clone()
			frame_val:    cfg.frame
			obs_at:       cfg.observed_at
			qual_val:     cfg.quality
			rev_val:      cfg.revision
			samples:      samples
		}
	}
}

// is_valid reports whether js is initialized and not destroyed.
pub fn (js &JointState) is_valid() bool {
	return js.state != unsafe { nil }
}

// robot_id returns a borrowed view of js's robot identifier.
pub fn (js &JointState) robot_id() string {
	if js.state == unsafe { nil } {
		return ''
	}
	return js.state.robot_id_val
}

// frame returns js's coordinate FrameId.
pub fn (js &JointState) frame() spatial.FrameId {
	if js.state == unsafe { nil } {
		return spatial.FrameId{}
	}
	return js.state.frame_val
}

// observed_at returns js's SampleTime.
pub fn (js &JointState) observed_at() provenance.SampleTime {
	if js.state == unsafe { nil } {
		return provenance.SampleTime{}
	}
	return js.state.obs_at
}

// quality returns js's aggregate Quality.
pub fn (js &JointState) quality() quality.Quality {
	if js.state == unsafe { nil } {
		return quality.Quality{}
	}
	return js.state.qual_val
}

// revision returns js's monotonic revision counter.
pub fn (js &JointState) revision() u64 {
	if js.state == unsafe { nil } {
		return 0
	}
	return js.state.rev_val
}

// len returns the number of joint samples in js.
pub fn (js &JointState) len() int {
	if js.state == unsafe { nil } {
		return 0
	}
	return js.state.samples.len
}

// at returns an owned clone of the joint sample at index.
pub fn (js &JointState) at(index int) !JointSample {
	if js.state == unsafe { nil } {
		return errors.new_literal(err_uninitialized, .invalid_input, 'joint state not initialized')
	}
	if index < 0 || index >= js.state.samples.len {
		return errors.new_literal(err_not_found, .not_found, 'joint index out of bounds')
	}
	return js.state.samples[index].clone()
}

// find returns an owned clone of the joint sample matching name, or none if absent.
pub fn (js &JointState) find(name string) ?JointSample {
	if js.state == unsafe { nil } || name == '' {
		return none
	}
	for i := 0; i < js.state.samples.len; i++ {
		if js.state.samples[i].name_val == name {
			return js.state.samples[i].clone()
		}
	}
	return none
}

// is_fresh_at reports whether js is within max_age at now in the same clock domain.
pub fn (js &JointState) is_fresh_at(now provenance.SampleTime, max_age time.Duration) !bool {
	if js.state == unsafe { nil } {
		return errors.new_literal(err_uninitialized, .invalid_input, 'joint state not initialized')
	}
	if i64(max_age) < 0 {
		return errors.new_literal(err_invalid_config, .invalid_input, 'max_age must be non-negative')
	}
	if !now.is_valid() {
		return errors.new_literal(err_invalid_input, .invalid_input, 'invalid now timestamp')
	}
	return js.state.obs_at.is_fresh_at(now, max_age) or {
		if errors.code_of(err) == provenance.err_overflow {
			errors.destroy_error(err)
			return false
		}
		return translate_provenance_err(err)
	}
}

// require_fresh_at verifies freshness and quality usability against policy and returns observed age.
pub fn (js &JointState) require_fresh_at(now provenance.SampleTime, policy FreshnessPolicy) !time.Duration {
	policy.validate()!
	if js.state == unsafe { nil } {
		return errors.new_literal(err_uninitialized, .invalid_input, 'joint state not initialized')
	}
	return check_freshness(js.state.obs_at, now, policy, js.state.qual_val)
}

// clone returns an independent owned copy of js.
pub fn (js &JointState) clone() JointState {
	if js.state == unsafe { nil } {
		return JointState{}
	}
	mut cloned := []JointSample{cap: js.state.samples.len}
	unsafe { cloned.flags.set(.noslices) }
	for i := 0; i < js.state.samples.len; i++ {
		cloned << clone_joint_sample(&js.state.samples[i])
	}
	return JointState{
		state: &JointStateState{
			robot_id_val: js.state.robot_id_val.clone()
			frame_val:    js.state.frame_val
			obs_at:       js.state.obs_at
			qual_val:     js.state.qual_val
			rev_val:      js.state.rev_val
			samples:      cloned
		}
	}
}

// destroy releases owned samples and strings idempotently under -gc none.
pub fn (mut js JointState) destroy() {
	if js.state == unsafe { nil } {
		return
	}
	for i := 0; i < js.state.samples.len; i++ {
		js.state.samples[i].destroy()
	}
	unsafe { js.state.samples.free() }
	if js.state.robot_id_val != '' {
		unsafe { js.state.robot_id_val.free() }
	}
	unsafe { free(js.state) }
	js.state = unsafe { nil }
}

// SensorFrameSpec supplies borrowed metadata for constructing a SensorFrame.
pub struct SensorFrameSpec {
pub:
	sensor_id         string
	frame             spatial.FrameId
	source_id         string
	observed_at       provenance.SampleTime
	received_at       provenance.SampleTime
	sequence          u64
	quality           quality.Quality
	unit              units.Unit
	max_payload_bytes int
}

// validate enforces valid identifiers, frame, same-domain non-inverted timestamps (observed_at <= received_at),
// quality, unit, and positive byte limit.
pub fn (s SensorFrameSpec) validate() ! {
	if s.sensor_id == '' || !s.frame.is_valid() || s.source_id == '' || !s.observed_at.is_valid()
		|| !s.received_at.is_valid() || !s.quality.is_valid() || !s.unit.is_valid()
		|| s.max_payload_bytes <= 0 {
		return errors.new_literal(err_invalid_input, .invalid_input, 'invalid sensor frame spec')
	}
	if !s.observed_at.same_domain(s.received_at) {
		return errors.new_literal(err_clock_domain_mismatch, .conflict, 'observed_at and received_at clock domain mismatch')
	}
	cmp := s.observed_at.compare_in_domain(s.received_at) or {
		errors.destroy_error(err)
		return errors.new_literal(err_clock_domain_mismatch, .conflict, 'timestamp comparison failed')
	}
	if cmp > 0 {
		return errors.new_literal(err_future_timestamp, .invalid_input, 'observed_at cannot exceed received_at')
	}
}

struct SensorFrameState {
mut:
	sensor_id_val string
	frame_val     spatial.FrameId
	source_val    provenance.Source
	obs_at        provenance.SampleTime
	recv_at       provenance.SampleTime
	seq_val       u64
	qual_val      quality.Quality
	unit_val      units.Unit
	digest_val    inspect.Digest
	payload       []u8
}

// SensorFrame is an owned stamped sensor observation with SHA-256 payload digest.
// Single owner; call destroy() idempotently under -gc none.
pub struct SensorFrame {
mut:
	state &SensorFrameState = unsafe { nil }
}

// new_sensor_frame validates spec and payload length, clones payload, and computes its SHA-256 digest.
pub fn new_sensor_frame(spec SensorFrameSpec, payload []u8) !SensorFrame {
	spec.validate()!
	if payload.len > spec.max_payload_bytes {
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'payload length exceeds max_payload_bytes')
	}
	mut src := provenance.new_source(spec.source_id) or {
		errors.destroy_error(err)
		return errors.new_literal(err_invalid_input, .invalid_input, 'invalid sensor frame source_id')
	}
	mut cloned_payload := []u8{}
	mut ok := false
	defer {
		if !ok {
			src.destroy()
			unsafe { cloned_payload.free() }
		}
	}
	if payload.len > 0 {
		cloned_payload = []u8{len: payload.len, cap: payload.len}
		unsafe { cloned_payload.flags.set(.noslices) }
		for i := 0; i < payload.len; i++ {
			cloned_payload[i] = payload[i]
		}
	}
	digest := inspect.sha256_bytes(cloned_payload)
	ok = true
	return SensorFrame{
		state: &SensorFrameState{
			sensor_id_val: spec.sensor_id.clone()
			frame_val:     spec.frame
			source_val:    src
			obs_at:        spec.observed_at
			recv_at:       spec.received_at
			seq_val:       spec.sequence
			qual_val:      spec.quality
			unit_val:      spec.unit
			digest_val:    digest
			payload:       cloned_payload
		}
	}
}

// is_valid reports whether sf was validly constructed and not destroyed.
pub fn (sf &SensorFrame) is_valid() bool {
	return sf.state != unsafe { nil }
}

// sensor_id returns a borrowed view of sf's sensor identifier.
pub fn (sf &SensorFrame) sensor_id() string {
	if sf.state == unsafe { nil } {
		return ''
	}
	return sf.state.sensor_id_val
}

// frame returns sf's coordinate FrameId.
pub fn (sf &SensorFrame) frame() spatial.FrameId {
	if sf.state == unsafe { nil } {
		return spatial.FrameId{}
	}
	return sf.state.frame_val
}

// source_view returns a non-owning view of sf's provenance Source.
pub fn (sf &SensorFrame) source_view() provenance.SourceView {
	if sf.state == unsafe { nil } {
		return provenance.SourceView{}
	}
	return sf.state.source_val.view()
}

// observed_at returns sf's acquisition SampleTime.
pub fn (sf &SensorFrame) observed_at() provenance.SampleTime {
	if sf.state == unsafe { nil } {
		return provenance.SampleTime{}
	}
	return sf.state.obs_at
}

// received_at returns sf's reception SampleTime.
pub fn (sf &SensorFrame) received_at() provenance.SampleTime {
	if sf.state == unsafe { nil } {
		return provenance.SampleTime{}
	}
	return sf.state.recv_at
}

// sequence returns sf's sequence number.
pub fn (sf &SensorFrame) sequence() u64 {
	if sf.state == unsafe { nil } {
		return 0
	}
	return sf.state.seq_val
}

// quality returns sf's Quality.
pub fn (sf &SensorFrame) quality() quality.Quality {
	if sf.state == unsafe { nil } {
		return quality.Quality{}
	}
	return sf.state.qual_val
}

// unit returns sf's measurement Unit.
pub fn (sf &SensorFrame) unit() units.Unit {
	if sf.state == unsafe { nil } {
		return units.Unit{}
	}
	return sf.state.unit_val
}

// payload_len returns the payload byte length.
pub fn (sf &SensorFrame) payload_len() int {
	if sf.state == unsafe { nil } {
		return 0
	}
	return sf.state.payload.len
}

// payload_view returns a borrowed read-only slice view of sf's payload (valid while sf lives).
pub fn (sf &SensorFrame) payload_view() []u8 {
	if sf.state == unsafe { nil } {
		return []u8{}
	}
	return sf.state.payload
}

// payload_digest returns sf's SHA-256 payload Digest.
pub fn (sf &SensorFrame) payload_digest() inspect.Digest {
	if sf.state == unsafe { nil } {
		return inspect.Digest{}
	}
	return sf.state.digest_val
}

// copy_payload_into copies sf's payload into dst atomically, returning bytes written.
pub fn (sf &SensorFrame) copy_payload_into(mut dst []u8) !int {
	if sf.state == unsafe { nil } {
		return errors.new_literal(err_uninitialized, .invalid_input, 'sensor frame not initialized')
	}
	if dst.len < sf.state.payload.len {
		return errors.new_literal(err_buffer_too_small, .invalid_input, 'destination buffer too small for sensor frame payload')
	}
	for i := 0; i < sf.state.payload.len; i++ {
		dst[i] = sf.state.payload[i]
	}
	return sf.state.payload.len
}

// age_at computes now - sf.observed_at() within the same clock domain.
pub fn (sf &SensorFrame) age_at(now provenance.SampleTime) !time.Duration {
	if sf.state == unsafe { nil } {
		return errors.new_literal(err_uninitialized, .invalid_input, 'sensor frame not initialized')
	}
	return sf.state.obs_at.age_at(now) or {
		return translate_provenance_err(err)
	}
}

// is_fresh_at reports whether sf is at most max_age old at now.
pub fn (sf &SensorFrame) is_fresh_at(now provenance.SampleTime, max_age time.Duration) !bool {
	if sf.state == unsafe { nil } {
		return errors.new_literal(err_uninitialized, .invalid_input, 'sensor frame not initialized')
	}
	if i64(max_age) < 0 {
		return errors.new_literal(err_invalid_config, .invalid_input, 'max_age must be non-negative')
	}
	if !now.is_valid() {
		return errors.new_literal(err_invalid_input, .invalid_input, 'invalid now timestamp')
	}
	return sf.state.obs_at.is_fresh_at(now, max_age) or {
		if errors.code_of(err) == provenance.err_overflow {
			errors.destroy_error(err)
			return false
		}
		return translate_provenance_err(err)
	}
}

// require_fresh_at checks freshness and usability against policy and returns observed age.
pub fn (sf &SensorFrame) require_fresh_at(now provenance.SampleTime, policy FreshnessPolicy) !time.Duration {
	policy.validate()!
	if sf.state == unsafe { nil } {
		return errors.new_literal(err_uninitialized, .invalid_input, 'sensor frame not initialized')
	}
	return check_freshness(sf.state.obs_at, now, policy, sf.state.qual_val)
}

// clone returns an independent owned copy of sf.
pub fn (sf &SensorFrame) clone() SensorFrame {
	if sf.state == unsafe { nil } {
		return SensorFrame{}
	}
	mut cloned_payload := []u8{}
	if sf.state.payload.len > 0 {
		cloned_payload = []u8{len: sf.state.payload.len, cap: sf.state.payload.len}
		unsafe { cloned_payload.flags.set(.noslices) }
		for i := 0; i < sf.state.payload.len; i++ {
			cloned_payload[i] = sf.state.payload[i]
		}
	}
	return SensorFrame{
		state: &SensorFrameState{
			sensor_id_val: sf.state.sensor_id_val.clone()
			frame_val:     sf.state.frame_val
			source_val:    sf.state.source_val.clone()
			obs_at:        sf.state.obs_at
			recv_at:       sf.state.recv_at
			seq_val:       sf.state.seq_val
			qual_val:      sf.state.qual_val
			unit_val:      sf.state.unit_val
			digest_val:    sf.state.digest_val
			payload:       cloned_payload
		}
	}
}

// destroy releases owned strings, Source, and payload idempotently under -gc none.
pub fn (mut sf SensorFrame) destroy() {
	if sf.state == unsafe { nil } {
		return
	}
	sf.state.source_val.destroy()
	unsafe { sf.state.payload.free() }
	if sf.state.sensor_id_val != '' {
		unsafe { sf.state.sensor_id_val.free() }
	}
	unsafe { free(sf.state) }
	sf.state = unsafe { nil }
}

// ClockSync delegates distributed clock synchronization directly to wire.timesync.Synchronizer.
// Single owner; call destroy() idempotently under -gc none.
pub struct ClockSync {
mut:
	initialized bool
	syncer      timesync.Synchronizer
}

// new_clock_sync constructs a ClockSync wrapping wire.timesync.new_synchronizer, translating dependency errors to robotics codes.
pub fn new_clock_sync(cfg timesync.SyncConfig, provider timesync.TimesyncProviderRef) !ClockSync {
	cfg.validate() or {
		code := errors.code_of(err)
		errors.destroy_error(err)
		if code == timesync.err_domain_mismatch {
			return errors.new_literal(err_clock_domain_mismatch, .conflict, 'timesync protocol and clock domain mismatch')
		}
		return errors.new_literal(err_invalid_config, .invalid_input, 'invalid timesync config')
	}
	provider.validate() or {
		errors.destroy_error(err)
		return errors.new_literal(err_invalid_config, .invalid_input, 'invalid timesync provider')
	}
	syncer := timesync.new_synchronizer(cfg, provider) or {
		code := errors.code_of(err)
		errors.destroy_error(err)
		if code == timesync.err_domain_mismatch {
			return errors.new_literal(err_clock_domain_mismatch, .conflict, 'timesync protocol and clock domain mismatch')
		}
		if code == timesync.err_invalid_config {
			return errors.new_literal(err_invalid_config, .invalid_input, 'invalid timesync config')
		}
		return errors.new_literal(err_sync_failed, .unavailable, 'timesync initialization failed')
	}
	return ClockSync{
		initialized: true
		syncer:      syncer
	}
}

// is_valid reports whether cs is initialized and not destroyed.
pub fn (cs &ClockSync) is_valid() bool {
	return cs.initialized
}

// poll queries the underlying TimesyncProviderRef via wire.timesync.
pub fn (mut cs ClockSync) poll(mut ctx bctx.Context) !timesync.SyncStatus {
	if !cs.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'clock sync not initialized')
	}
	return cs.syncer.poll(mut ctx) or {
		return translate_timesync_err(err)
	}
}

// ingest_sample feeds an externally acquired TimeSample into wire.timesync.
pub fn (mut cs ClockSync) ingest_sample(sample &timesync.TimeSample) !timesync.SyncStatus {
	if !cs.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'clock sync not initialized')
	}
	return cs.syncer.ingest_sample(sample) or {
		return translate_timesync_err(err)
	}
}

// status returns the current wire.timesync.SyncStatus.
pub fn (mut cs ClockSync) status() !timesync.SyncStatus {
	if !cs.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'clock sync not initialized')
	}
	return cs.syncer.status() or {
		return translate_timesync_err(err)
	}
}

// is_locked_and_within reports whether cs is synchronized (.locked) with uncertainty <= max_uncertainty_ns.
pub fn (mut cs ClockSync) is_locked_and_within(max_uncertainty_ns u64) !bool {
	if !cs.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'clock sync not initialized')
	}
	st := cs.status()!
	return st.quality == .locked && st.offset.uncertainty_ns <= max_uncertainty_ns
}

// destroy releases the wrapped wire.timesync.Synchronizer idempotently under -gc none.
pub fn (mut cs ClockSync) destroy() {
	if !cs.initialized {
		return
	}
	cs.initialized = false
	cs.syncer.destroy()
	cs = ClockSync{}
}

// new_frame_id constructs a validated 0-heap geometry.spatial.FrameId, translating invalid frame errors to robotics.err_invalid_input.
pub fn new_frame_id(name string) !spatial.FrameId {
	return spatial.new_frame_id(name) or {
		errors.destroy_error(err)
		return errors.new_literal(err_invalid_input, .invalid_input, 'invalid frame id')
	}
}

// validate_clock_domain enforces observations.provenance domain-instance ID rules:
// .monotonic_local and .wall_utc require domain_id == 0; .monotonic_manual and .external_device require domain_id != 0.
pub fn validate_clock_domain(dom provenance.ClockDomain, dom_id u64) ! {
	match dom {
		.unset {
			return errors.new_literal(err_invalid_config, .invalid_input, 'clock domain cannot be .unset')
		}
		.monotonic_local, .wall_utc {
			if dom_id != 0 {
				return errors.new_literal(err_invalid_config, .invalid_input, 'monotonic_local and wall_utc require clock_domain_id == 0')
			}
		}
		.monotonic_manual, .external_device {
			if dom_id == 0 {
				return errors.new_literal(err_invalid_config, .invalid_input, 'monotonic_manual and external_device require nonzero clock_domain_id')
			}
		}
	}
}

// transform_point applies rigid Transform tr to Point3 p in point_frame with strict frame and unit checks.
pub fn transform_point(tr spatial.Transform, p geometry.Point3, point_frame spatial.FrameId) !geometry.Point3 {
	if !tr.is_valid() || !p.is_valid() || !point_frame.is_valid() {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized transform, point, or frame')
	}
	if !point_frame.equals(tr.child_frame()) {
		return errors.new_literal(err_frame_mismatch, .conflict, 'point frame does not match transform child frame')
	}
	if tr.unit().scale() != p.unit().scale() {
		return errors.new_literal(err_unit_mismatch, .conflict, 'point unit does not match transform unit')
	}
	return tr.apply_point(p, point_frame) or {
		return translate_spatial_err(err)
	}
}

// transform_pose applies rigid Transform tr to Pose pose with strict frame and unit checks.
pub fn transform_pose(tr spatial.Transform, pose spatial.Pose) !spatial.Pose {
	if !tr.is_valid() || !pose.is_valid() {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized transform or pose')
	}
	if !pose.frame().equals(tr.child_frame()) {
		return errors.new_literal(err_frame_mismatch, .conflict, 'pose frame does not match transform child frame')
	}
	if tr.unit().scale() != pose.unit().scale() {
		return errors.new_literal(err_unit_mismatch, .conflict, 'pose unit does not match transform unit')
	}
	return tr.apply_pose(pose) or {
		return translate_spatial_err(err)
	}
}

// check_freshness validates same-domain freshness (age <= policy.max_age) and quality usability.
pub fn check_freshness(observed provenance.SampleTime, now provenance.SampleTime, policy FreshnessPolicy, qual quality.Quality) !time.Duration {
	policy.validate()!
	if !observed.is_valid() || !now.is_valid() || !qual.is_valid() {
		return errors.new_literal(err_invalid_input, .invalid_input, 'invalid freshness check input')
	}
	if !observed.same_domain(now) {
		return errors.new_literal(err_clock_domain_mismatch, .conflict, 'clock domain mismatch in freshness check')
	}
	age := observed.age_at(now) or {
		if errors.code_of(err) == provenance.err_overflow {
			errors.destroy_error(err)
			return errors.new_literal(err_stale_data, .timeout, 'observation age exceeds max_age')
		}
		return translate_provenance_err(err)
	}
	if i64(age) > i64(policy.max_age) {
		return errors.new_literal(err_stale_data, .timeout, 'observation age exceeds max_age')
	}
	usable := qual.is_usable(policy.usability) or {
		code := errors.code_of(err)
		errors.destroy_error(err)
		if code == quality.err_invalid_policy {
			return errors.new_literal(err_invalid_config, .invalid_input, 'invalid usability policy')
		}
		return errors.new_literal(err_invalid_input, .invalid_input, 'invalid quality')
	}
	if !usable {
		return errors.new_literal(err_unusable_quality, .invalid_input, 'quality rejected by usability policy')
	}
	return age
}

fn clone_joint_sample(s &JointSample) JointSample {
	return s.clone()
}

fn translate_provenance_err(err IError) IError {
	code := errors.code_of(err)
	errors.destroy_error(err)
	return match code {
		provenance.err_clock_domain_mismatch {
			errors.new_literal(err_clock_domain_mismatch, .conflict, 'clock domain mismatch')
		}
		provenance.err_future_sample {
			errors.new_literal(err_future_timestamp, .invalid_input, 'observed_at exceeds now')
		}
		provenance.err_invalid_limit {
			errors.new_literal(err_invalid_config, .invalid_input, 'invalid freshness limit')
		}
		provenance.err_stale_sample {
			errors.new_literal(err_stale_data, .timeout, 'observation age exceeds max_age')
		}
		else {
			errors.new_literal(err_invalid_input, .invalid_input, 'invalid timestamp')
		}
	}
}

fn translate_spatial_err(err IError) IError {
	code := errors.code_of(err)
	errors.destroy_error(err)
	return match code {
		spatial.err_frame_mismatch {
			errors.new_literal(err_frame_mismatch, .conflict, 'coordinate frame mismatch')
		}
		spatial.err_unit_mismatch {
			errors.new_literal(err_unit_mismatch, .conflict, 'physical unit mismatch')
		}
		spatial.err_uninitialized {
			errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized spatial value')
		}
		else {
			errors.new_literal(err_invalid_input, .invalid_input, 'invalid spatial input')
		}
	}
}

fn translate_timesync_err(err IError) IError {
	code := errors.code_of(err)
	errors.destroy_error(err)
	if code == timesync.err_domain_mismatch {
		return errors.new_literal(err_clock_domain_mismatch, .conflict, 'timesync clock domain mismatch')
	}
	if code == timesync.err_uninitialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'timesync synchronizer not initialized')
	}
	return errors.new_literal(err_sync_failed, .unavailable, 'timesync operation failed')
}
