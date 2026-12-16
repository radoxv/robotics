// Module sensors implements the V6 `robotics.sensors` surface: capability-gated
// sensor acquisition (Sensor, SensorDriverRef), versioned Calibration expiry
// enforcement, and CalibratedFrame binding robotics.SensorFrame with extrinsics.
// Layer 2: imports robotics, robotics.frames.
module sensors

import base.context as bctx
import base.errors
import geometry.spatial
import inspect
import kernels.units
import math
import observations.provenance
import observations.quality
import robotics
import robotics.frames
import security
import security.capabilities
import sync
import time

// Disjoint stable error codes for module robotics.sensors (220400..220499).
pub const err_invalid_config = 220401
pub const err_uninitialized = 220402
pub const err_invalid_input = 220403
pub const err_unauthorized = 220404
pub const err_calibration_expired = 220405
pub const err_calibration_regression = 220406
pub const err_clock_domain_mismatch = 220407
pub const err_stale_frame = 220408
pub const err_non_monotonic_sequence = 220409
pub const err_limit_exceeded = 220410
pub const err_driver_failed = 220411
pub const err_canceled = 220412
pub const err_deadline_exceeded = 220413
pub const err_not_implemented = 220499

// Maximum number of calibration intrinsic parameters accepted by CalibrationSpec.
pub const max_calibration_intrinsics = 256

// Capability rights required for sensor read and calibration update operations.
pub const right_read = capabilities.right_read
pub const right_write = capabilities.right_write

fn is_valid_segment(s string) bool {
	if s == '' || s == '.' || s == '..' {
		return false
	}
	for i := 0; i < s.len; i++ {
		b := s[i]
		is_alpha := (b >= `A` && b <= `Z`) || (b >= `a` && b <= `z`)
		is_digit := b >= `0` && b <= `9`
		is_sym := b == `_` || b == `-` || b == `.`
		if !is_alpha && !is_digit && !is_sym {
			return false
		}
	}
	return true
}

// accesses_hardware_directly reports whether robotics.sensors opens OS/bus hardware directly (always false).
pub fn accesses_hardware_directly() bool {
	return false
}

// trusts_uncalibrated_frames_silently reports whether expired calibrations pass silently as valid (always false).
pub fn trusts_uncalibrated_frames_silently() bool {
	return false
}

// scope_for_sensor constructs the canonical capability scope /robotics/sensors/<tenant_id>/<sensor_id>.
pub fn scope_for_sensor(tenant_id string, sensor_id string) !string {
	if !is_valid_segment(tenant_id) || !is_valid_segment(sensor_id) {
		return errors.new_literal(err_invalid_input, .invalid_input, 'invalid tenant_id or sensor_id segment')
	}
	return '/robotics/sensors/${tenant_id}/${sensor_id}'
}

// SensorModality identifies the physical sensing modality. Zero value .unset fails closed.
pub enum SensorModality {
	unset
	lidar_2d
	lidar_3d
	camera_rgb
	camera_depth
	imu
	encoder
	force_torque
	gnss
}

// CalibrationPolicy controls behaviour when a sensor's Calibration has expired at read time.
// Zero value .unset fails closed.
pub enum CalibrationPolicy {
	unset
	require_valid_calibration
	allow_degraded_uncertain
}

// CalibrationSpec supplies borrowed parameters to construct a versioned Calibration.
pub struct CalibrationSpec {
pub:
	calibration_id string
	version        u64
	sensor_frame   spatial.FrameId
	mount_frame    spatial.FrameId
	extrinsic      spatial.Transform
	intrinsics     []f64
	calibrated_at  provenance.SampleTime
	valid_for      time.Duration
}

// validate checks identifiers, positive version, frame consistency on extrinsic, bounded finite intrinsics, and positive valid_for.
pub fn (c CalibrationSpec) validate() ! {
	if c.calibration_id == '' || c.version == 0 || !c.sensor_frame.is_valid()
		|| !c.mount_frame.is_valid() || !c.extrinsic.is_valid() || !c.calibrated_at.is_valid()
		|| i64(c.valid_for) <= 0 {
		return errors.new_literal(err_invalid_input, .invalid_input, 'invalid calibration spec')
	}
	if c.intrinsics.len > max_calibration_intrinsics {
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'calibration intrinsics exceed max_calibration_intrinsics')
	}
	if !c.extrinsic.parent_frame().equals(c.mount_frame)
		|| !c.extrinsic.child_frame().equals(c.sensor_frame) {
		return errors.new_literal(err_invalid_input, .invalid_input, 'calibration extrinsic frames mismatch')
	}
	for v in c.intrinsics {
		if !math.is_finite(v) {
			return errors.new_literal(err_invalid_input, .invalid_input, 'calibration intrinsic must be finite')
		}
	}
}

fn append_u64_le(mut buf []u8, v u64) {
	for i := 0; i < 8; i++ {
		buf << u8((v >> u64(i * 8)) & u64(0xff))
	}
}

fn append_f64_le(mut buf []u8, v f64) {
	append_u64_le(mut buf, math.f64_bits(v))
}

fn append_str_bytes(mut buf []u8, s string) {
	append_u64_le(mut buf, u64(s.len))
	for i := 0; i < s.len; i++ {
		buf << s[i]
	}
}

fn append_frame_bytes(mut buf []u8, f spatial.FrameId) {
	mut tmp := []u8{len: 64, cap: 64}
	defer {
		unsafe { tmp.free() }
	}
	n := f.name_into(mut tmp) or {
		errors.destroy_error(err)
		0
	}
	append_u64_le(mut buf, u64(n))
	for i := 0; i < n; i++ {
		buf << tmp[i]
	}
}

fn sensors_checked_add(a int, b int) !int {
	if a < 0 || b < 0 || a > max_int - b {
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'calibration digest buffer capacity overflow')
	}
	return a + b
}

fn compute_calibration_digest(spec CalibrationSpec) !inspect.Digest {
	sf_name := spec.sensor_frame.name()
	mf_name := spec.mount_frame.name()
	defer {
		unsafe {
			sf_name.free()
			mf_name.free()
		}
	}
	// Exact checked preimage length preserving the v0.1.0 Calibration digest bytes:
	// cal_id(8+len) + ver(8) + sensor_frame(8+len) + mount_frame(8+len) +
	// extrinsic 7*f64(56) + intrinsics_len(8) + intrinsics(8*len) +
	// domain(8) + domain_id(8) + timestamp_branch(9|17|1) + valid_for(8).
	ts_bytes := if _ := spec.calibrated_at.monotonic_ns() {
		9
	} else if _ := spec.calibrated_at.wall() {
		17
	} else {
		1
	}
	if spec.intrinsics.len > max_int / 8 {
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'calibration intrinsics length overflow')
	}
	mut cap_needed := sensors_checked_add(120, ts_bytes)!
	cap_needed = sensors_checked_add(cap_needed, spec.calibration_id.len)!
	cap_needed = sensors_checked_add(cap_needed, sf_name.len)!
	cap_needed = sensors_checked_add(cap_needed, mf_name.len)!
	cap_needed = sensors_checked_add(cap_needed, spec.intrinsics.len * 8)!
	mut buf := []u8{cap: cap_needed}
	unsafe { buf.flags.set(.noslices) }
	defer {
		unsafe { buf.free() }
	}
	append_str_bytes(mut buf, spec.calibration_id)
	append_u64_le(mut buf, spec.version)
	append_frame_bytes(mut buf, spec.sensor_frame)
	append_frame_bytes(mut buf, spec.mount_frame)
	tr := spec.extrinsic.translation()
	rot := spec.extrinsic.rotation()
	append_f64_le(mut buf, tr.x())
	append_f64_le(mut buf, tr.y())
	append_f64_le(mut buf, tr.z())
	append_f64_le(mut buf, rot.w())
	append_f64_le(mut buf, rot.x())
	append_f64_le(mut buf, rot.y())
	append_f64_le(mut buf, rot.z())
	append_u64_le(mut buf, u64(spec.intrinsics.len))
	for v in spec.intrinsics {
		append_f64_le(mut buf, v)
	}
	append_u64_le(mut buf, u64(int(spec.calibrated_at.domain())))
	append_u64_le(mut buf, spec.calibrated_at.domain_id())
	if ns := spec.calibrated_at.monotonic_ns() {
		buf << u8(1)
		append_u64_le(mut buf, ns)
	} else if wt := spec.calibrated_at.wall() {
		buf << u8(2)
		append_u64_le(mut buf, u64(wt.unix_seconds()))
		append_u64_le(mut buf, u64(wt.nanoseconds()))
	} else {
		buf << u8(0)
	}
	append_u64_le(mut buf, u64(i64(spec.valid_for)))
	return inspect.sha256_bytes(buf)
}

struct CalibrationState {
mut:
	id_val     string
	ver_val    u64
	sensor_f   spatial.FrameId
	mount_f    spatial.FrameId
	ext_val    spatial.Transform
	cal_at     provenance.SampleTime
	valid_dur  time.Duration
	digest_val inspect.Digest
	intrinsics []f64
}

// Calibration is an owned versioned sensor calibration record with SHA-256 digest.
// Call destroy() idempotently under -gc none.
pub struct Calibration {
mut:
	state &CalibrationState = unsafe { nil }
}

// new_calibration validates spec, clones intrinsics, and computes its deterministic SHA-256 digest.
pub fn new_calibration(spec CalibrationSpec) !Calibration {
	spec.validate()!
	dig := compute_calibration_digest(spec)!
	mut intr := []f64{cap: spec.intrinsics.len}
	unsafe { intr.flags.set(.noslices) }
	for v in spec.intrinsics {
		intr << v
	}
	return Calibration{
		state: &CalibrationState{
			id_val:     spec.calibration_id.clone()
			ver_val:    spec.version
			sensor_f:   spec.sensor_frame
			mount_f:    spec.mount_frame
			ext_val:    spec.extrinsic
			cal_at:     spec.calibrated_at
			valid_dur:  spec.valid_for
			digest_val: dig
			intrinsics: intr
		}
	}
}

// is_valid reports whether c is initialized and not destroyed.
pub fn (c &Calibration) is_valid() bool {
	return c.state != unsafe { nil }
}

// calibration_id returns a borrowed view of c's identifier.
pub fn (c &Calibration) calibration_id() string {
	if c.state == unsafe { nil } {
		return ''
	}
	return c.state.id_val
}

// sensor_frame returns c's sensor FrameId.
pub fn (c &Calibration) sensor_frame() spatial.FrameId {
	if c.state == unsafe { nil } {
		return spatial.FrameId{}
	}
	return c.state.sensor_f
}

// mount_frame returns c's mount FrameId.
pub fn (c &Calibration) mount_frame() spatial.FrameId {
	if c.state == unsafe { nil } {
		return spatial.FrameId{}
	}
	return c.state.mount_f
}

// calibrated_at returns c's calibration SampleTime.
pub fn (c &Calibration) calibrated_at() provenance.SampleTime {
	if c.state == unsafe { nil } {
		return provenance.SampleTime{}
	}
	return c.state.cal_at
}

// intrinsic_count returns the number of intrinsic parameters stored in c.
pub fn (c &Calibration) intrinsic_count() int {
	if c.state == unsafe { nil } {
		return 0
	}
	return c.state.intrinsics.len
}

// copy_intrinsics_into copies c's intrinsic parameters into dst atomically, returning count written.
pub fn (c &Calibration) copy_intrinsics_into(mut dst []f64) !int {
	if c.state == unsafe { nil } {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized calibration')
	}
	if dst.len < c.state.intrinsics.len {
		return errors.new_literal(err_invalid_input, .invalid_input, 'destination slice too small for intrinsics')
	}
	for i := 0; i < c.state.intrinsics.len; i++ {
		dst[i] = c.state.intrinsics[i]
	}
	return c.state.intrinsics.len
}

// version returns c's monotonic calibration version.
pub fn (c &Calibration) version() u64 {
	if c.state == unsafe { nil } {
		return 0
	}
	return c.state.ver_val
}

// extrinsic returns c's mount_frame -> sensor_frame spatial.Transform.
pub fn (c &Calibration) extrinsic() spatial.Transform {
	if c.state == unsafe { nil } {
		return spatial.Transform{}
	}
	return c.state.ext_val
}

// digest returns c's SHA-256 Digest.
pub fn (c &Calibration) digest() inspect.Digest {
	if c.state == unsafe { nil } {
		return inspect.Digest{}
	}
	return c.state.digest_val
}

// is_valid_at reports whether c has not expired at now in the same clock domain.
pub fn (c &Calibration) is_valid_at(now provenance.SampleTime) !bool {
	if c.state == unsafe { nil } {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized calibration')
	}
	if !now.is_valid() {
		return errors.new_literal(err_invalid_input, .invalid_input, 'invalid now timestamp')
	}
	if !c.state.cal_at.same_domain(now) {
		return errors.new_literal(err_clock_domain_mismatch, .conflict, 'calibration clock domain mismatch')
	}
	cmp := c.state.cal_at.compare_in_domain(now) or {
		errors.destroy_error(err)
		return errors.new_literal(err_clock_domain_mismatch, .conflict, 'calibration timestamp comparison failed')
	}
	if cmp > 0 {
		return errors.new_literal(err_invalid_input, .invalid_input, 'calibration timestamp is in the future')
	}
	age := c.state.cal_at.age_at(now) or {
		code := errors.code_of(err)
		errors.destroy_error(err)
		if code == provenance.err_overflow {
			return false
		}
		return errors.new_literal(err_clock_domain_mismatch, .conflict, 'failed to compute calibration age')
	}
	return i64(age) <= i64(c.state.valid_dur)
}

// clone returns an independent owned copy of c.
pub fn (c &Calibration) clone() Calibration {
	if c.state == unsafe { nil } {
		return Calibration{}
	}
	mut intr := []f64{cap: c.state.intrinsics.len}
	unsafe { intr.flags.set(.noslices) }
	for v in c.state.intrinsics {
		intr << v
	}
	return Calibration{
		state: &CalibrationState{
			id_val:     c.state.id_val.clone()
			ver_val:    c.state.ver_val
			sensor_f:   c.state.sensor_f
			mount_f:    c.state.mount_f
			ext_val:    c.state.ext_val
			cal_at:     c.state.cal_at
			valid_dur:  c.state.valid_dur
			digest_val: c.state.digest_val
			intrinsics: intr
		}
	}
}

// destroy releases owned intrinsics and identifier idempotently under -gc none.
pub fn (mut c Calibration) destroy() {
	if c.state == unsafe { nil } {
		return
	}
	unsafe { c.state.intrinsics.free() }
	if c.state.id_val != '' {
		unsafe { c.state.id_val.free() }
	}
	unsafe { free(c.state) }
	c.state = unsafe { nil }
}

// RawReadingMeta is the 0-heap metadata returned by SensorDriverRef after writing raw bytes into dst.
pub struct RawReadingMeta {
pub:
	bytes_written int
	observed_at   provenance.SampleTime
	sequence      u64
	quality       quality.Quality
}

// SensorReadIntoFn reads one raw sensor payload into caller-provided dst and returns RawReadingMeta.
pub type SensorReadIntoFn = fn (self voidptr, mut ctx bctx.Context, mut dst []u8) !RawReadingMeta

// SensorDriverRef is a borrowed external hardware/simulation sensor driver vtable.
pub struct SensorDriverRef {
pub:
	self         voidptr
	read_into_fn SensorReadIntoFn = unsafe { nil }
}

// validate rejects nil read_into_fn fail-closed.
pub fn (d SensorDriverRef) validate() ! {
	if d.read_into_fn == unsafe { nil } {
		return errors.new_literal(err_invalid_config, .invalid_input, 'sensor driver read_into_fn is nil')
	}
}

// SensorConfig configures a capability-gated Sensor bound to a CapabilityRegistry at construction.
// Zero value fails validate().
pub struct SensorConfig {
pub:
	sensor_id           string
	tenant_id           string
	modality            SensorModality
	frame               spatial.FrameId
	unit                units.Unit
	max_payload_bytes   int
	max_frame_age       time.Duration
	calibration_policy  CalibrationPolicy
	capability_registry &capabilities.CapabilityRegistry = unsafe { nil }
	scope               string
}

// validate checks tenant/sensor segments, exact canonical scope binding (/robotics/sensors/<tenant_id>/<sensor_id>),
// positive ceilings, policy, and bound CapabilityRegistry.
pub fn (c SensorConfig) validate() ! {
	if !is_valid_segment(c.sensor_id) || !is_valid_segment(c.tenant_id) || c.modality == .unset
		|| !c.frame.is_valid() || !c.unit.is_valid() || c.max_payload_bytes <= 0
		|| i64(c.max_frame_age) < 0 || c.calibration_policy == .unset
		|| c.capability_registry == unsafe { nil } || !c.capability_registry.is_valid()
		|| !security.is_canonical_path(c.scope) {
		return errors.new_literal(err_invalid_config, .invalid_input, 'invalid sensor config')
	}
	expected_prefix := '/robotics/sensors/'
	expected_len := expected_prefix.len + c.tenant_id.len + 1 + c.sensor_id.len
	if c.scope.len != expected_len || !c.scope.starts_with(expected_prefix) {
		return errors.new_literal(err_invalid_config, .invalid_input, 'sensor scope must equal /robotics/sensors/<tenant_id>/<sensor_id>')
	}
	mut pos := expected_prefix.len
	for i := 0; i < c.tenant_id.len; i++ {
		if c.scope[pos + i] != c.tenant_id[i] {
			return errors.new_literal(err_invalid_config, .invalid_input, 'sensor scope tenant mismatch')
		}
	}
	pos += c.tenant_id.len
	if c.scope[pos] != `/` {
		return errors.new_literal(err_invalid_config, .invalid_input, 'sensor scope separator mismatch')
	}
	pos++
	for i := 0; i < c.sensor_id.len; i++ {
		if c.scope[pos + i] != c.sensor_id[i] {
			return errors.new_literal(err_invalid_config, .invalid_input, 'sensor scope sensor_id mismatch')
		}
	}
}

const empty_sensor_frame = robotics.SensorFrame{}

struct CalibratedFrameState {
mut:
	frame_val    robotics.SensorFrame
	cal_version  u64
	cal_digest   inspect.Digest
	ext_val      spatial.Transform
	cal_degraded bool
}

// CalibratedFrame is an owned robotics.SensorFrame paired with its active calibration metadata and extrinsic.
// Single owner; call destroy() idempotently under -gc none.
pub struct CalibratedFrame {
mut:
	state &CalibratedFrameState = unsafe { nil }
}

// new_calibrated_frame binds a validated SensorFrame (e.g. from replay or ROS) with a matching Calibration.
// Rejects frame mismatch between frame.frame() and cal.sensor_frame().
pub fn new_calibrated_frame(frame &robotics.SensorFrame, cal &Calibration, cal_degraded bool) !CalibratedFrame {
	if frame == unsafe { nil } || !frame.is_valid() || cal == unsafe { nil } || !cal.is_valid() {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized sensor frame or calibration')
	}
	if !frame.frame().equals(cal.sensor_frame()) {
		return errors.new_literal(err_invalid_input, .invalid_input, 'sensor frame does not match calibration sensor_frame')
	}
	cal_ok := cal.is_valid_at(frame.observed_at())!
	if !cal_ok && !cal_degraded {
		return errors.new_literal(err_calibration_expired, .timeout, 'calibration expired for frame')
	}
	if cal_degraded && frame.quality().is_nominal() {
		return errors.new_literal(err_invalid_input, .invalid_input, 'degraded calibration cannot carry nominal frame quality')
	}
	return CalibratedFrame{
		state: &CalibratedFrameState{
			frame_val:    frame.clone()
			cal_version:  cal.version()
			cal_digest:   cal.digest()
			ext_val:      cal.extrinsic()
			cal_degraded: cal_degraded
		}
	}
}

// is_valid reports whether cf is initialized and not destroyed.
pub fn (cf &CalibratedFrame) is_valid() bool {
	return cf.state != unsafe { nil }
}

// sensor_frame_clone returns an independent owned clone of cf's robotics.SensorFrame.
pub fn (cf &CalibratedFrame) sensor_frame_clone() robotics.SensorFrame {
	if cf.state == unsafe { nil } {
		return robotics.SensorFrame{}
	}
	return cf.state.frame_val.clone()
}

// sensor_frame_ref returns a borrowed pointer to cf's robotics.SensorFrame (valid while cf lives).
pub fn (cf &CalibratedFrame) sensor_frame_ref() &robotics.SensorFrame {
	if cf.state == unsafe { nil } {
		return &empty_sensor_frame
	}
	return &cf.state.frame_val
}

// calibration_version returns the calibration version active when cf was acquired.
pub fn (cf &CalibratedFrame) calibration_version() u64 {
	if cf.state == unsafe { nil } {
		return 0
	}
	return cf.state.cal_version
}

// calibration_digest returns the calibration SHA-256 Digest active when cf was acquired.
pub fn (cf &CalibratedFrame) calibration_digest() inspect.Digest {
	if cf.state == unsafe { nil } {
		return inspect.Digest{}
	}
	return cf.state.cal_digest
}

// extrinsic returns the sensor extrinsic spatial.Transform.
pub fn (cf &CalibratedFrame) extrinsic() spatial.Transform {
	if cf.state == unsafe { nil } {
		return spatial.Transform{}
	}
	return cf.state.ext_val
}

// is_calibration_degraded reports whether cf was acquired with an expired calibration under .allow_degraded_uncertain.
pub fn (cf &CalibratedFrame) is_calibration_degraded() bool {
	if cf.state == unsafe { nil } {
		return false
	}
	return cf.state.cal_degraded
}

// clone returns an independent owned copy of cf.
pub fn (cf &CalibratedFrame) clone() CalibratedFrame {
	if cf.state == unsafe { nil } {
		return CalibratedFrame{}
	}
	return CalibratedFrame{
		state: &CalibratedFrameState{
			frame_val:    cf.state.frame_val.clone()
			cal_version:  cf.state.cal_version
			cal_digest:   cf.state.cal_digest
			ext_val:      cf.state.ext_val
			cal_degraded: cf.state.cal_degraded
		}
	}
}

// destroy releases the owned robotics.SensorFrame idempotently under -gc none.
pub fn (mut cf CalibratedFrame) destroy() {
	if cf.state == unsafe { nil } {
		return
	}
	cf.state.frame_val.destroy()
	unsafe { free(cf.state) }
	cf.state = unsafe { nil }
}

struct SensorState {
	cfg    SensorConfig
	driver SensorDriverRef
mut:
	mtx      sync.Mutex
	cal      Calibration
	last_seq u64
	has_seq  bool
}

// Sensor is a mutex-guarded, capability-gated sensor acquisition handle.
// Single owner (heap-stable mutex handle); call destroy() idempotently under -gc none.
pub struct Sensor {
mut:
	state &SensorState = unsafe { nil }
}

// new_sensor constructs a Sensor bound to cfg.capability_registry, driver, and initial Calibration.
pub fn new_sensor(cfg SensorConfig, driver SensorDriverRef, initial_cal &Calibration) !Sensor {
	cfg.validate()!
	driver.validate()!
	if initial_cal == unsafe { nil } || !initial_cal.is_valid() {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized initial calibration')
	}
	if !initial_cal.sensor_frame().equals(cfg.frame) {
		return errors.new_literal(err_invalid_input, .invalid_input, 'initial calibration sensor_frame mismatches config frame')
	}
	_ = frames.allows_silent_extrapolation()
	cloned_cfg := SensorConfig{
		sensor_id:           cfg.sensor_id.clone()
		tenant_id:           cfg.tenant_id.clone()
		modality:            cfg.modality
		frame:               cfg.frame
		unit:                cfg.unit
		max_payload_bytes:   cfg.max_payload_bytes
		max_frame_age:       cfg.max_frame_age
		calibration_policy:  cfg.calibration_policy
		capability_registry: cfg.capability_registry
		scope:               cfg.scope.clone()
	}
	mut st := &SensorState{
		cfg:    cloned_cfg
		driver: driver
		cal:    initial_cal.clone()
	}
	st.mtx.init()
	return Sensor{
		state: st
	}
}

// is_valid reports whether s is initialized and not destroyed.
pub fn (s &Sensor) is_valid() bool {
	return s.state != unsafe { nil }
}

fn translate_ctx_error(err IError) IError {
	code := errors.code_of(err)
	errors.destroy_error(err)
	if code == bctx.err_deadline_exceeded {
		return errors.new_literal(err_deadline_exceeded, .timeout, 'sensor read deadline exceeded')
	}
	return errors.new_literal(err_canceled, .canceled, 'sensor read canceled')
}

fn read_driver_and_build_frame(mut st SensorState, mut ctx bctx.Context, now provenance.SampleTime, cal_degraded bool, cal_ver u64, cal_dig inspect.Digest, cal_ext spatial.Transform) !(CalibratedFrame, u64) {
	max_bytes := st.cfg.max_payload_bytes
	max_age := st.cfg.max_frame_age
	mut scratch := []u8{len: max_bytes, cap: max_bytes}
	unsafe { scratch.flags.set(.noslices) }
	defer {
		unsafe { scratch.free() }
	}

	meta := st.driver.read_into_fn(st.driver.self, mut ctx, mut scratch) or {
		code := errors.code_of(err)
		errors.destroy_error(err)
		if code == bctx.err_deadline_exceeded {
			return errors.new_literal(err_deadline_exceeded, .timeout, 'sensor read deadline exceeded')
		}
		if code == bctx.err_canceled {
			return errors.new_literal(err_canceled, .canceled, 'sensor read canceled')
		}
		return errors.new_literal(err_driver_failed, .unavailable, 'sensor driver failed')
	}

	if meta.bytes_written < 0 || meta.bytes_written > max_bytes {
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'driver payload exceeds max_payload_bytes')
	}
	if !meta.observed_at.is_valid() || !meta.quality.is_valid() {
		return errors.new_literal(err_invalid_input, .invalid_input, 'invalid raw reading metadata')
	}
	if !meta.observed_at.same_domain(now) {
		return errors.new_literal(err_clock_domain_mismatch, .conflict, 'reading timestamp clock domain mismatch')
	}
	cmp := meta.observed_at.compare_in_domain(now) or {
		errors.destroy_error(err)
		return errors.new_literal(err_clock_domain_mismatch, .conflict, 'reading timestamp comparison failed')
	}
	if cmp > 0 {
		return errors.new_literal(err_invalid_input, .invalid_input, 'reading observed_at is in the future')
	}
	age := meta.observed_at.age_at(now) or {
		code := errors.code_of(err)
		errors.destroy_error(err)
		if code == provenance.err_overflow {
			return errors.new_literal(err_stale_frame, .timeout, 'sensor frame exceeds max_frame_age')
		}
		return errors.new_literal(err_clock_domain_mismatch, .conflict, 'failed to compute reading age')
	}
	if i64(age) > i64(max_age) {
		return errors.new_literal(err_stale_frame, .timeout, 'sensor frame exceeds max_frame_age')
	}

	mut final_qual := meta.quality
	if cal_degraded {
		unc_q := quality.uncertain(.uncalibrated)!
		final_qual = quality.combine(meta.quality, unc_q)!
	}

	payload_view := unsafe { scratch[..meta.bytes_written] }
	sf := robotics.new_sensor_frame(robotics.SensorFrameSpec{
		sensor_id:         st.cfg.sensor_id
		frame:             st.cfg.frame
		source_id:         st.cfg.scope
		observed_at:       meta.observed_at
		received_at:       now
		sequence:          meta.sequence
		quality:           final_qual
		unit:              st.cfg.unit
		max_payload_bytes: max_bytes
	}, payload_view)!
	cf := CalibratedFrame{
		state: &CalibratedFrameState{
			frame_val:    sf
			cal_version:  cal_ver
			cal_digest:   cal_dig
			ext_val:      cal_ext
			cal_degraded: cal_degraded
		}
	}
	return cf, meta.sequence
}

// read verifies context, capability right_read, calibration validity, and monotonic sequence, returning CalibratedFrame.
pub fn (mut s Sensor) read(mut ctx bctx.Context, tok capabilities.CapabilityToken, now provenance.SampleTime) !CalibratedFrame {
	if s.state == unsafe { nil } {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized sensor')
	}
	if !now.is_valid() {
		return errors.new_literal(err_invalid_input, .invalid_input, 'invalid now timestamp')
	}
	ctx.check() or {
		return translate_ctx_error(err)
	}

	mut st := s.state
	st.mtx.lock()
	mut reg := st.cfg.capability_registry
	reg.check(tok, right_read, st.cfg.scope) or {
		errors.destroy_error(err)
		st.mtx.unlock()
		return errors.new_literal(err_unauthorized, .conflict, 'sensor read unauthorized')
	}
	cal_ok := st.cal.is_valid_at(now) or {
		st.mtx.unlock()
		return err
	}
	mut cal_degraded := false
	if !cal_ok {
		if st.cfg.calibration_policy == .require_valid_calibration {
			st.mtx.unlock()
			return errors.new_literal(err_calibration_expired, .timeout, 'sensor calibration expired')
		}
		cal_degraded = true
	}
	cal_ver := st.cal.version()
	cal_dig := st.cal.digest()
	cal_ext := st.cal.extrinsic()
	st.mtx.unlock()

	mut cf, seq := read_driver_and_build_frame(mut st, mut ctx, now, cal_degraded, cal_ver,
		cal_dig, cal_ext)!

	st.mtx.lock()
	if st.has_seq && seq <= st.last_seq {
		st.mtx.unlock()
		cf.destroy()
		return errors.new_literal(err_non_monotonic_sequence, .conflict, 'non-monotonic sensor sequence')
	}
	st.last_seq = seq
	st.has_seq = true
	st.mtx.unlock()
	return cf
}

fn update_calibration_locked(mut st SensorState, tok capabilities.CapabilityToken, cal &Calibration, now provenance.SampleTime) ! {
	mut reg := st.cfg.capability_registry
	reg.check(tok, right_write, st.cfg.scope) or {
		errors.destroy_error(err)
		return errors.new_literal(err_unauthorized, .conflict, 'calibration update unauthorized')
	}

	if cal == unsafe { nil } || !cal.is_valid() {
		return errors.new_literal(err_invalid_input, .invalid_input, 'invalid calibration')
	}
	if !cal.sensor_frame().equals(st.cfg.frame) {
		return errors.new_literal(err_invalid_input, .invalid_input, 'calibration sensor_frame mismatches sensor frame')
	}
	if cal.version() <= st.cal.version() {
		return errors.new_literal(err_calibration_regression, .conflict, 'calibration version regression')
	}
	cal_ok := cal.is_valid_at(now)!
	if !cal_ok {
		return errors.new_literal(err_calibration_expired, .timeout, 'new calibration is already expired')
	}
	cloned := cal.clone()
	st.cal.destroy()
	st.cal = cloned
}

// update_calibration verifies capability right_write, strictly monotonic calibration version, and non-expired status at now.
pub fn (mut s Sensor) update_calibration(tok capabilities.CapabilityToken, cal &Calibration, now provenance.SampleTime) ! {
	if s.state == unsafe { nil } {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized sensor')
	}
	if !now.is_valid() {
		return errors.new_literal(err_invalid_input, .invalid_input, 'invalid now timestamp')
	}
	mut st := s.state
	st.mtx.lock()
	update_calibration_locked(mut st, tok, cal, now) or {
		st.mtx.unlock()
		return err
	}
	st.mtx.unlock()
}

// register_extrinsic exports s's active calibration extrinsic into tree as a static transform.
pub fn (mut s Sensor) register_extrinsic(mut tree frames.TransformTree, at provenance.SampleTime) ! {
	if s.state == unsafe { nil } {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized sensor')
	}
	if !at.is_valid() {
		return errors.new_literal(err_invalid_input, .invalid_input, 'invalid sample time')
	}
	s.state.mtx.lock()
	ext := s.state.cal.extrinsic()
	s.state.mtx.unlock()
	tree.register_static(ext.parent_frame(), ext.child_frame(), ext, at, quality.valid()) or {
		code := errors.code_of(err)
		errors.destroy_error(err)
		if code == frames.err_uninitialized {
			return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized transform tree')
		}
		return errors.new_literal(err_invalid_input, .invalid_input, 'failed to register sensor extrinsic')
	}
}

// calibration_version returns s's current active calibration version.
pub fn (mut s Sensor) calibration_version() u64 {
	if s.state == unsafe { nil } {
		return 0
	}
	s.state.mtx.lock()
	v := s.state.cal.version()
	s.state.mtx.unlock()
	return v
}

fn destroy_sensor_state(mut st SensorState) {
	st.cal.destroy()
	if st.cfg.sensor_id != '' {
		unsafe { st.cfg.sensor_id.free() }
	}
	if st.cfg.tenant_id != '' {
		unsafe { st.cfg.tenant_id.free() }
	}
	if st.cfg.scope != '' {
		unsafe { st.cfg.scope.free() }
	}
	st.mtx.destroy()
}

// destroy releases calibration, scratch buffer, owned config strings, mutex, and heap state idempotently under -gc none.
// Does NOT destroy the borrowed CapabilityRegistry.
pub fn (mut s Sensor) destroy() {
	if s.state == unsafe { nil } {
		return
	}
	s.state.mtx.lock()
	s.state.mtx.unlock()
	destroy_sensor_state(mut s.state)
	unsafe { free(s.state) }
	s.state = unsafe { nil }
}
