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

// Calibration is an owned versioned sensor calibration record with SHA-256 digest.
// Call destroy() idempotently under -gc none.
pub struct Calibration {
mut:
	id_val      string
	ver_val     u64
	sensor_f    spatial.FrameId
	mount_f     spatial.FrameId
	ext_val     spatial.Transform
	cal_at      provenance.SampleTime
	valid_dur   time.Duration
	digest_val  inspect.Digest
	initialized bool
	intrinsics  []f64
}

// new_calibration validates spec, clones intrinsics, and computes its deterministic SHA-256 digest.
pub fn new_calibration(spec CalibrationSpec) !Calibration {
	spec.validate()!
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// is_valid reports whether c is initialized and not destroyed.
pub fn (c &Calibration) is_valid() bool {
	return c.initialized
}

// calibration_id returns a borrowed view of c's identifier.
pub fn (c &Calibration) calibration_id() string {
	return c.id_val
}

// sensor_frame returns c's sensor FrameId.
pub fn (c &Calibration) sensor_frame() spatial.FrameId {
	return c.sensor_f
}

// mount_frame returns c's mount FrameId.
pub fn (c &Calibration) mount_frame() spatial.FrameId {
	return c.mount_f
}

// calibrated_at returns c's calibration SampleTime.
pub fn (c &Calibration) calibrated_at() provenance.SampleTime {
	return c.cal_at
}

// intrinsic_count returns the number of intrinsic parameters stored in c.
pub fn (c &Calibration) intrinsic_count() int {
	return c.intrinsics.len
}

// copy_intrinsics_into copies c's intrinsic parameters into dst atomically, returning count written.
pub fn (c &Calibration) copy_intrinsics_into(mut dst []f64) !int {
	_ = dst
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// version returns c's monotonic calibration version.
pub fn (c &Calibration) version() u64 {
	return c.ver_val
}

// extrinsic returns c's mount_frame -> sensor_frame spatial.Transform.
pub fn (c &Calibration) extrinsic() spatial.Transform {
	return c.ext_val
}

// digest returns c's SHA-256 Digest.
pub fn (c &Calibration) digest() inspect.Digest {
	return c.digest_val
}

// is_valid_at reports whether c has not expired at now in the same clock domain.
pub fn (c &Calibration) is_valid_at(now provenance.SampleTime) !bool {
	_ = now
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// clone returns an independent owned copy of c.
pub fn (c &Calibration) clone() Calibration {
	return Calibration{}
}

// destroy releases owned intrinsics and identifier idempotently under -gc none.
pub fn (mut c Calibration) destroy() {
	if !c.initialized {
		return
	}
	c.initialized = false
	unsafe { c.intrinsics.free() }
	if c.id_val != '' {
		unsafe { c.id_val.free() }
	}
	c = Calibration{}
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

// CalibratedFrame is an owned robotics.SensorFrame paired with its active calibration metadata and extrinsic.
// Single owner; call destroy() idempotently under -gc none.
pub struct CalibratedFrame {
mut:
	frame_val    robotics.SensorFrame
	cal_version  u64
	cal_digest   inspect.Digest
	ext_val      spatial.Transform
	cal_degraded bool
	initialized  bool
}

// new_calibrated_frame binds a validated SensorFrame (e.g. from replay or ROS) with a matching Calibration.
// Rejects frame mismatch between frame.frame() and cal.sensor_frame().
pub fn new_calibrated_frame(frame &robotics.SensorFrame, cal &Calibration, cal_degraded bool) !CalibratedFrame {
	_ = frame
	_ = cal
	_ = cal_degraded
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// is_valid reports whether cf is initialized and not destroyed.
pub fn (cf &CalibratedFrame) is_valid() bool {
	return cf.initialized
}

// sensor_frame_clone returns an independent owned clone of cf's robotics.SensorFrame.
pub fn (cf &CalibratedFrame) sensor_frame_clone() robotics.SensorFrame {
	return cf.frame_val.clone()
}

// sensor_frame_ref returns a borrowed pointer to cf's robotics.SensorFrame (valid while cf lives).
pub fn (cf &CalibratedFrame) sensor_frame_ref() &robotics.SensorFrame {
	return &cf.frame_val
}

// calibration_version returns the calibration version active when cf was acquired.
pub fn (cf &CalibratedFrame) calibration_version() u64 {
	return cf.cal_version
}

// calibration_digest returns the calibration SHA-256 Digest active when cf was acquired.
pub fn (cf &CalibratedFrame) calibration_digest() inspect.Digest {
	return cf.cal_digest
}

// extrinsic returns the sensor extrinsic spatial.Transform.
pub fn (cf &CalibratedFrame) extrinsic() spatial.Transform {
	return cf.ext_val
}

// is_calibration_degraded reports whether cf was acquired with an expired calibration under .allow_degraded_uncertain.
pub fn (cf &CalibratedFrame) is_calibration_degraded() bool {
	return cf.cal_degraded
}

// clone returns an independent owned copy of cf.
pub fn (cf &CalibratedFrame) clone() CalibratedFrame {
	return CalibratedFrame{}
}

// destroy releases the owned robotics.SensorFrame idempotently under -gc none.
pub fn (mut cf CalibratedFrame) destroy() {
	if !cf.initialized {
		return
	}
	cf.initialized = false
	cf.frame_val.destroy()
	cf = CalibratedFrame{}
}

struct SensorState {
	cfg    SensorConfig
	driver SensorDriverRef
mut:
	mtx      sync.Mutex
	cal      Calibration
	last_seq u64
	has_seq  bool
	scratch  []u8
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
	_ = initial_cal
	_ = frames.allows_silent_extrapolation()
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// is_valid reports whether s is initialized and not destroyed.
pub fn (s &Sensor) is_valid() bool {
	return s.state != unsafe { nil }
}

// read verifies context, capability right_read, calibration validity, and monotonic sequence, returning CalibratedFrame.
pub fn (mut s Sensor) read(mut ctx bctx.Context, tok capabilities.CapabilityToken, now provenance.SampleTime) !CalibratedFrame {
	_ = ctx
	_ = tok
	_ = now
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// update_calibration verifies capability right_write, strictly monotonic calibration version, and non-expired status at now.
pub fn (mut s Sensor) update_calibration(tok capabilities.CapabilityToken, cal &Calibration, now provenance.SampleTime) ! {
	_ = tok
	_ = cal
	_ = now
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// register_extrinsic exports s's active calibration extrinsic into tree as a static transform.
pub fn (mut s Sensor) register_extrinsic(mut tree frames.TransformTree, at provenance.SampleTime) ! {
	_ = tree
	_ = at
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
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
	unsafe { st.scratch.free() }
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
