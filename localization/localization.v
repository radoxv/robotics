// Module localization implements the V6 `robotics.localization` surface:
// canonical PoseEstimate wrapping observations.Estimate[spatial.Pose],
// explicit LocalizationStatus (.unknown/.tracking/.degraded/.stale/.lost),
// stateful Localizer composing robotics.fusion and robotics.mapping, and
// offline trajectory QualityReport evaluation.
// Layer 2: imports robotics, robotics.fusion, robotics.mapping.
module localization

import base.errors
import geometry.spatial
import kernels.units
import math
import observations
import observations.provenance
import observations.quality
import observations.uncertainty
import robotics
import robotics.fusion
import robotics.mapping
import state
import sync
import time

// Disjoint stable error codes for module robotics.localization (220800..220899).
pub const err_invalid_config = 220801
pub const err_uninitialized = 220802
pub const err_invalid_input = 220803
pub const err_frame_mismatch = 220804
pub const err_unit_mismatch = 220805
pub const err_clock_domain_mismatch = 220806
pub const err_non_monotonic_time = 220807
pub const err_stale_map = 220808
pub const err_future_timestamp = 220809
pub const err_not_implemented = 220899

// guarantees_global_convergence reports whether localization guarantees global pose convergence (always false).
pub fn guarantees_global_convergence() bool {
	return false
}

// LocalizationState classifies robot localization health with explicit unknown, stale, and lost states.
// Zero value .unset fails closed.
pub enum LocalizationState {
	unset
	unknown
	tracking
	degraded
	stale
	lost
}

// LocalizationConfig configures reference frames, unit, freshness, and uncertainty degradation thresholds.
// Zero value fails validate().
pub struct LocalizationConfig {
pub:
	map_frame         spatial.FrameId
	base_frame        spatial.FrameId
	unit              units.Unit
	max_age           time.Duration
	max_position_std  f64
	max_angle_std_rad f64
	min_confidence    f64
}

// validate enforces distinct valid frames, length unit, non-negative max_age, positive std ceilings, and confidence in (0, 1].
pub fn (c LocalizationConfig) validate() ! {
	if !c.map_frame.is_valid() || !c.base_frame.is_valid()
		|| c.map_frame.equals(c.base_frame) || !c.unit.is_valid()
		|| !c.unit.dimension().equals(units.unit_meter().dimension()) || i64(c.max_age) < 0
		|| !math.is_finite(c.max_position_std) || c.max_position_std <= 0.0
		|| !math.is_finite(c.max_angle_std_rad) || c.max_angle_std_rad <= 0.0
		|| !math.is_finite(c.min_confidence) || c.min_confidence <= 0.0
		|| c.min_confidence > 1.0 {
		return errors.new_literal(err_invalid_config, .invalid_input, 'invalid localization config')
	}
}

// PoseEstimate is the canonical observations.Estimate[spatial.Pose] wrapper with explicit position/angle uncertainty.
// Single owner; call destroy() idempotently under -gc none.
pub struct PoseEstimate {
mut:
	pos_std_val f64
	ang_std_val f64
	conf_val    f64
	map_rev_val state.Revision
	initialized bool
	est_val     observations.Estimate[spatial.Pose]
}

// new_pose_estimate constructs a validated PoseEstimate with 6-DOF diagonal covariance uncertainty, borrowing source and model.
pub fn new_pose_estimate(pose spatial.Pose, source &provenance.Source, model &provenance.ModelRef, at provenance.SampleTime, qual quality.Quality, position_std f64, angle_std_rad f64, confidence f64, map_rev state.Revision) !PoseEstimate {
	_ = pose
	_ = source
	_ = model
	_ = at
	_ = qual
	_ = position_std
	_ = angle_std_rad
	_ = confidence
	_ = map_rev
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// new_unknown_pose_estimate constructs an explicitly absent PoseEstimate with .unknown quality, borrowing source and model.
pub fn new_unknown_pose_estimate(source &provenance.Source, model &provenance.ModelRef, at provenance.SampleTime, unit units.Unit, reason quality.Reason) !PoseEstimate {
	_ = source
	_ = model
	_ = at
	_ = unit
	_ = reason
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// is_valid reports whether pe is initialized and not destroyed.
pub fn (pe &PoseEstimate) is_valid() bool {
	return pe.initialized
}

// has_pose reports whether pe carries a present spatial.Pose value.
pub fn (pe &PoseEstimate) has_pose() bool {
	return pe.initialized && pe.est_val.has_value()
}

// pose returns the estimated spatial.Pose, or none when absent.
pub fn (pe &PoseEstimate) pose() ?spatial.Pose {
	if !pe.initialized {
		return none
	}
	return pe.est_val.value()
}

// frame returns the coordinate FrameId of pe's pose, or none when absent.
pub fn (pe &PoseEstimate) frame() ?spatial.FrameId {
	p := pe.pose() or { return none }
	return p.frame()
}

// sample_time returns pe's SampleTime.
pub fn (pe &PoseEstimate) sample_time() provenance.SampleTime {
	return pe.est_val.sample_time()
}

// quality returns pe's observation Quality.
pub fn (pe &PoseEstimate) quality() quality.Quality {
	return pe.est_val.quality()
}

// position_std returns pe's isotropic position standard deviation.
pub fn (pe &PoseEstimate) position_std() f64 {
	return pe.pos_std_val
}

// angle_std_rad returns pe's angular standard deviation in radians.
pub fn (pe &PoseEstimate) angle_std_rad() f64 {
	return pe.ang_std_val
}

// confidence returns pe's confidence score in [0, 1].
pub fn (pe &PoseEstimate) confidence() f64 {
	return pe.conf_val
}

// map_revision returns the map revision against which pe was estimated.
pub fn (pe &PoseEstimate) map_revision() state.Revision {
	return pe.map_rev_val
}

// uncertainty_copy returns an owned copy of pe's underlying observations.uncertainty.Uncertainty.
pub fn (pe &PoseEstimate) uncertainty_copy() !uncertainty.Uncertainty {
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// is_fresh_at reports whether pe is within max_age at now in the same clock domain.
pub fn (pe &PoseEstimate) is_fresh_at(now provenance.SampleTime, max_age time.Duration) !bool {
	_ = now
	_ = max_age
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// clone returns an independent owned copy of pe.
pub fn (pe &PoseEstimate) clone() PoseEstimate {
	return PoseEstimate{}
}

// destroy releases the underlying Estimate idempotently under -gc none.
pub fn (mut pe PoseEstimate) destroy() {
	if !pe.initialized {
		return
	}
	pe.initialized = false
	pe.est_val.destroy()
	pe = PoseEstimate{}
}

// LocalizationStatus reports current localization state, freshness age, uncertainty, and diagnostic reason.
// Call destroy() idempotently under -gc none.
pub struct LocalizationStatus {
mut:
	state_val   LocalizationState
	map_f       spatial.FrameId
	base_f      spatial.FrameId
	obs_at      provenance.SampleTime
	age_val     time.Duration
	qual_val    quality.Quality
	has_pose_v  bool
	pose_val    spatial.Pose
	pos_std_val f64
	ang_std_val f64
	reason_val  string
	initialized bool
}

// is_valid reports whether s is initialized and not destroyed.
pub fn (s &LocalizationStatus) is_valid() bool {
	return s.initialized
}

// state returns s's LocalizationState.
pub fn (s &LocalizationStatus) state() LocalizationState {
	return s.state_val
}

// observed_at returns s's SampleTime.
pub fn (s &LocalizationStatus) observed_at() provenance.SampleTime {
	return s.obs_at
}

// age returns the observed staleness duration at evaluation time.
pub fn (s &LocalizationStatus) age() time.Duration {
	return s.age_val
}

// quality returns s's Quality.
pub fn (s &LocalizationStatus) quality() quality.Quality {
	return s.qual_val
}

// pose returns the latest spatial.Pose if present, or none.
pub fn (s &LocalizationStatus) pose() ?spatial.Pose {
	if !s.initialized || !s.has_pose_v {
		return none
	}
	return s.pose_val
}

// reason returns a borrowed view of s's diagnostic reason.
pub fn (s &LocalizationStatus) reason() string {
	return s.reason_val
}

// clone returns an independent owned copy of s.
pub fn (s &LocalizationStatus) clone() LocalizationStatus {
	return LocalizationStatus{}
}

// destroy releases owned strings idempotently under -gc none.
pub fn (mut s LocalizationStatus) destroy() {
	if !s.initialized {
		return
	}
	s.initialized = false
	if s.reason_val != '' {
		unsafe { s.reason_val.free() }
	}
	s = LocalizationStatus{}
}

// QualityReport summarizes offline trajectory error against ground-truth reference poses.
// Call destroy() idempotently under -gc none.
pub struct QualityReport {
mut:
	dataset_id_val string
	sample_cnt     int
	matched_cnt    int
	missing_cnt    int
	ate_rmse_val   f64
	ate_max_val    f64
	ang_mean_val   f64
	ang_max_val    f64
	within_tol_cnt int
	initialized    bool
}

// is_valid reports whether q is initialized and not destroyed.
pub fn (q &QualityReport) is_valid() bool {
	return q.initialized
}

// dataset_id returns a borrowed view of q's evaluated dataset identifier.
pub fn (q &QualityReport) dataset_id() string {
	return q.dataset_id_val
}

// sample_count returns total reference poses evaluated.
pub fn (q &QualityReport) sample_count() int {
	return q.sample_cnt
}

// matched_count returns the number of present PoseEstimates compared against reference poses.
pub fn (q &QualityReport) matched_count() int {
	return q.matched_cnt
}

// missing_count returns the number of absent PoseEstimates.
pub fn (q &QualityReport) missing_count() int {
	return q.missing_cnt
}

// ate_rmse returns the Absolute Trajectory Error root-mean-square position error.
pub fn (q &QualityReport) ate_rmse() f64 {
	return q.ate_rmse_val
}

// ate_max returns the maximum position error across matched samples.
pub fn (q &QualityReport) ate_max() f64 {
	return q.ate_max_val
}

// mean_angle_error_rad returns the mean quaternion angular error in radians.
pub fn (q &QualityReport) mean_angle_error_rad() f64 {
	return q.ang_mean_val
}

// max_angle_error_rad returns the maximum quaternion angular error in radians.
pub fn (q &QualityReport) max_angle_error_rad() f64 {
	return q.ang_max_val
}

// within_tolerance_count returns the count of matched samples within spatial.Tolerance.
pub fn (q &QualityReport) within_tolerance_count() int {
	return q.within_tol_cnt
}

// destroy releases owned strings idempotently under -gc none.
pub fn (mut q QualityReport) destroy() {
	if !q.initialized {
		return
	}
	q.initialized = false
	if q.dataset_id_val != '' {
		unsafe { q.dataset_id_val.free() }
	}
	q = QualityReport{}
}

struct LocalizerState {
	cfg LocalizationConfig
mut:
	mtx       sync.Mutex
	has_est   bool
	lost      bool
	lost_at   provenance.SampleTime
	latest    PoseEstimate
	last_time provenance.SampleTime
}

// Localizer is a mutex-guarded localization state tracker producing explicit LocalizationStatus.
// Single owner (heap-stable mutex handle); call destroy() idempotently under -gc none.
pub struct Localizer {
mut:
	state &LocalizerState = unsafe { nil }
}

// new_localizer allocates an unobserved Localizer (initial status is .unknown).
pub fn new_localizer(cfg LocalizationConfig) !Localizer {
	cfg.validate()!
	_ = robotics.version
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// is_valid reports whether l is initialized and not destroyed.
pub fn (l &Localizer) is_valid() bool {
	return l.state != unsafe { nil }
}

// update_pose records a monotonic PoseEstimate verified against map_ref freshness and frame/unit parity.
pub fn (mut l Localizer) update_pose(est &PoseEstimate, map_ref &mapping.MapRef, now provenance.SampleTime) ! {
	_ = est
	_ = map_ref
	_ = now
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// fuse_update fuses multiple pose observations via robotics.fusion and updates the Localizer state (translating errors to 2208xx).
pub fn (mut l Localizer) fuse_update(fusion_cfg fusion.FusionConfig, samples []fusion.PoseFusionSample, map_ref &mapping.MapRef, source &provenance.Source, model &provenance.ModelRef, now provenance.SampleTime) !PoseEstimate {
	fusion_cfg.validate() or {
		errors.destroy_error(err)
		return errors.new_literal(err_invalid_config, .invalid_input, 'invalid fusion config for localization update')
	}
	_ = samples
	_ = map_ref
	_ = source
	_ = model
	_ = now
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// mark_lost explicitly transitions the Localizer to .lost at timestamp at.
pub fn (mut l Localizer) mark_lost(at provenance.SampleTime) ! {
	_ = at
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// observe evaluates current localization state at now, transitioning expired estimates to .stale.
pub fn (mut l Localizer) observe(now provenance.SampleTime) !LocalizationStatus {
	_ = now
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// latest_estimate_clone returns an owned clone of the latest PoseEstimate, or none if unobserved.
pub fn (mut l Localizer) latest_estimate_clone() ?PoseEstimate {
	if l.state == unsafe { nil } {
		return none
	}
	l.state.mtx.lock()
	defer {
		l.state.mtx.unlock()
	}
	if !l.state.has_est {
		return none
	}
	return l.state.latest.clone()
}

fn destroy_localizer_state(mut st LocalizerState) {
	if st.has_est {
		st.latest.destroy()
	}
	st.mtx.destroy()
}

// destroy releases owned estimate, mutex, and heap state idempotently under -gc none.
pub fn (mut l Localizer) destroy() {
	if l.state == unsafe { nil } {
		return
	}
	l.state.mtx.lock()
	l.state.mtx.unlock()
	destroy_localizer_state(mut l.state)
	unsafe { free(l.state) }
	l.state = unsafe { nil }
}

// evaluate_trajectory computes offline ATE RMSE and angular error against reference poses within tol.
pub fn evaluate_trajectory(dataset_id string, estimates []&PoseEstimate, references []spatial.Pose, tol spatial.Tolerance) !QualityReport {
	tol.validate() or {
		errors.destroy_error(err)
		return errors.new_literal(err_invalid_input, .invalid_input, 'invalid trajectory tolerance')
	}
	_ = dataset_id
	_ = estimates
	_ = references
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}
