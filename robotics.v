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
pub const version = '0.1.0'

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
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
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

// JointState is an owned, bounded snapshot of robot joint observations.
// Single owner; call destroy() idempotently under -gc none.
pub struct JointState {
mut:
	robot_id_val string
	frame_val    spatial.FrameId
	obs_at       provenance.SampleTime
	qual_val     quality.Quality
	rev_val      u64
	initialized  bool
	samples      []JointSample
}

// new_joint_state constructs a validated JointState rejecting duplicate joint names and overflow.
pub fn new_joint_state(cfg JointStateConfig, specs []JointSampleSpec) !JointState {
	cfg.validate()!
	_ = specs
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// is_valid reports whether js is initialized and not destroyed.
pub fn (js &JointState) is_valid() bool {
	return js.initialized
}

// robot_id returns a borrowed view of js's robot identifier.
pub fn (js &JointState) robot_id() string {
	return js.robot_id_val
}

// frame returns js's coordinate FrameId.
pub fn (js &JointState) frame() spatial.FrameId {
	return js.frame_val
}

// observed_at returns js's SampleTime.
pub fn (js &JointState) observed_at() provenance.SampleTime {
	return js.obs_at
}

// quality returns js's aggregate Quality.
pub fn (js &JointState) quality() quality.Quality {
	return js.qual_val
}

// revision returns js's monotonic revision counter.
pub fn (js &JointState) revision() u64 {
	return js.rev_val
}

// len returns the number of joint samples in js.
pub fn (js &JointState) len() int {
	if !js.initialized {
		return 0
	}
	return js.samples.len
}

// at returns an owned clone of the joint sample at index.
pub fn (js &JointState) at(index int) !JointSample {
	_ = index
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// find returns an owned clone of the joint sample matching name, or none if absent.
pub fn (js &JointState) find(name string) ?JointSample {
	_ = name
	return none
}

// is_fresh_at reports whether js is within max_age at now in the same clock domain.
pub fn (js &JointState) is_fresh_at(now provenance.SampleTime, max_age time.Duration) !bool {
	_ = now
	_ = max_age
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// require_fresh_at verifies freshness and quality usability against policy and returns observed age.
pub fn (js &JointState) require_fresh_at(now provenance.SampleTime, policy FreshnessPolicy) !time.Duration {
	policy.validate()!
	_ = now
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// clone returns an independent owned copy of js.
pub fn (js &JointState) clone() JointState {
	return JointState{}
}

// destroy releases owned samples and strings idempotently under -gc none.
pub fn (mut js JointState) destroy() {
	if !js.initialized {
		return
	}
	js.initialized = false
	for i := 0; i < js.samples.len; i++ {
		js.samples[i].destroy()
	}
	unsafe { js.samples.free() }
	if js.robot_id_val != '' {
		unsafe { js.robot_id_val.free() }
	}
	js = JointState{}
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

// SensorFrame is an owned stamped sensor observation with SHA-256 payload digest.
// Single owner; call destroy() idempotently under -gc none.
pub struct SensorFrame {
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
	initialized   bool
	payload       []u8
}

// new_sensor_frame validates spec and payload length, clones payload, and computes its SHA-256 digest.
pub fn new_sensor_frame(spec SensorFrameSpec, payload []u8) !SensorFrame {
	spec.validate()!
	_ = payload
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// is_valid reports whether sf was validly constructed and not destroyed.
pub fn (sf &SensorFrame) is_valid() bool {
	return sf.initialized
}

// sensor_id returns a borrowed view of sf's sensor identifier.
pub fn (sf &SensorFrame) sensor_id() string {
	return sf.sensor_id_val
}

// frame returns sf's coordinate FrameId.
pub fn (sf &SensorFrame) frame() spatial.FrameId {
	return sf.frame_val
}

// source_view returns a non-owning view of sf's provenance Source.
pub fn (sf &SensorFrame) source_view() provenance.SourceView {
	return sf.source_val.view()
}

// observed_at returns sf's acquisition SampleTime.
pub fn (sf &SensorFrame) observed_at() provenance.SampleTime {
	return sf.obs_at
}

// received_at returns sf's reception SampleTime.
pub fn (sf &SensorFrame) received_at() provenance.SampleTime {
	return sf.recv_at
}

// sequence returns sf's sequence number.
pub fn (sf &SensorFrame) sequence() u64 {
	return sf.seq_val
}

// quality returns sf's Quality.
pub fn (sf &SensorFrame) quality() quality.Quality {
	return sf.qual_val
}

// unit returns sf's measurement Unit.
pub fn (sf &SensorFrame) unit() units.Unit {
	return sf.unit_val
}

// payload_len returns the payload byte length.
pub fn (sf &SensorFrame) payload_len() int {
	if !sf.initialized {
		return 0
	}
	return sf.payload.len
}

// payload_view returns a borrowed read-only slice view of sf's payload (valid while sf lives).
pub fn (sf &SensorFrame) payload_view() []u8 {
	if !sf.initialized {
		return []u8{}
	}
	return sf.payload
}

// payload_digest returns sf's SHA-256 payload Digest.
pub fn (sf &SensorFrame) payload_digest() inspect.Digest {
	return sf.digest_val
}

// copy_payload_into copies sf's payload into dst atomically, returning bytes written.
pub fn (sf &SensorFrame) copy_payload_into(mut dst []u8) !int {
	_ = dst
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// age_at computes now - sf.observed_at() within the same clock domain.
pub fn (sf &SensorFrame) age_at(now provenance.SampleTime) !time.Duration {
	_ = now
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// is_fresh_at reports whether sf is at most max_age old at now.
pub fn (sf &SensorFrame) is_fresh_at(now provenance.SampleTime, max_age time.Duration) !bool {
	_ = now
	_ = max_age
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// require_fresh_at checks freshness and usability against policy and returns observed age.
pub fn (sf &SensorFrame) require_fresh_at(now provenance.SampleTime, policy FreshnessPolicy) !time.Duration {
	policy.validate()!
	_ = now
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// clone returns an independent owned copy of sf.
pub fn (sf &SensorFrame) clone() SensorFrame {
	return SensorFrame{}
}

// destroy releases owned strings, Source, and payload idempotently under -gc none.
pub fn (mut sf SensorFrame) destroy() {
	if !sf.initialized {
		return
	}
	sf.initialized = false
	sf.source_val.destroy()
	unsafe { sf.payload.free() }
	if sf.sensor_id_val != '' {
		unsafe { sf.sensor_id_val.free() }
	}
	sf = SensorFrame{}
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
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// is_valid reports whether cs is initialized and not destroyed.
pub fn (cs &ClockSync) is_valid() bool {
	return cs.initialized
}

// poll queries the underlying TimesyncProviderRef via wire.timesync.
pub fn (mut cs ClockSync) poll(mut ctx bctx.Context) !timesync.SyncStatus {
	_ = ctx
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// ingest_sample feeds an externally acquired TimeSample into wire.timesync.
pub fn (mut cs ClockSync) ingest_sample(sample &timesync.TimeSample) !timesync.SyncStatus {
	_ = sample
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// status returns the current wire.timesync.SyncStatus.
pub fn (mut cs ClockSync) status() !timesync.SyncStatus {
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// is_locked_and_within reports whether cs is synchronized (.locked) with uncertainty <= max_uncertainty_ns.
pub fn (mut cs ClockSync) is_locked_and_within(max_uncertainty_ns u64) !bool {
	_ = max_uncertainty_ns
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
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
	_ = tr
	_ = p
	_ = point_frame
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// transform_pose applies rigid Transform tr to Pose pose with strict frame and unit checks.
pub fn transform_pose(tr spatial.Transform, pose spatial.Pose) !spatial.Pose {
	_ = tr
	_ = pose
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// check_freshness validates same-domain freshness (age <= policy.max_age) and quality usability.
pub fn check_freshness(observed provenance.SampleTime, now provenance.SampleTime, policy FreshnessPolicy, qual quality.Quality) !time.Duration {
	policy.validate()!
	_ = observed
	_ = now
	_ = qual
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}
