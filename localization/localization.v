// Module localization implements the V6 `robotics.localization` surface:
// canonical PoseEstimate wrapping observations.Estimate[spatial.Pose],
// explicit LocalizationStatus (.unknown/.tracking/.degraded/.stale/.lost),
// stateful Localizer composing robotics.fusion and robotics.mapping, and
// offline trajectory QualityReport evaluation.
// Layer 2: imports robotics, robotics.fusion, robotics.mapping.
module localization

import base.errors
import geometry.spatial
import kernels.stats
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

struct PoseEstimateState {
	pos_std_val f64
	ang_std_val f64
	conf_val    f64
	map_rev_val state.Revision
mut:
	est_val observations.Estimate[spatial.Pose]
}

// PoseEstimate is the canonical observations.Estimate[spatial.Pose] wrapper with explicit position/angle uncertainty.
// Single owner; call destroy() idempotently under -gc none.
pub struct PoseEstimate {
mut:
	state &PoseEstimateState = unsafe { nil }
}

// new_pose_estimate constructs a validated PoseEstimate with 6-DOF diagonal covariance uncertainty, borrowing source and model.
pub fn new_pose_estimate(pose spatial.Pose, source &provenance.Source, model &provenance.ModelRef, at provenance.SampleTime, qual quality.Quality, position_std f64, angle_std_rad f64, confidence f64, map_rev state.Revision) !PoseEstimate {
	if !pose.is_valid() || source == unsafe { nil } || !source.is_valid()
		|| model == unsafe { nil } || !model.is_valid() || !at.is_valid() || !qual.is_valid()
		|| !qual.has_value() || !math.is_finite(position_std) || position_std <= 0.0
		|| !math.is_finite(angle_std_rad) || angle_std_rad <= 0.0
		|| !math.is_finite(confidence) || confidence < 0.0 || confidence > 1.0 || map_rev.is_zero() {
		return errors.new_literal(err_invalid_input, .invalid_input, 'invalid pose estimate inputs')
	}
	pos_var := position_std * position_std
	ang_var := angle_std_rad * angle_std_rad
	if !math.is_finite(pos_var) || pos_var <= 0.0 || !math.is_finite(ang_var) || ang_var <= 0.0 {
		return errors.new_literal(err_invalid_input, .invalid_input, 'pose estimate variance overflow or underflow')
	}
	mut vars := [pos_var, pos_var, pos_var, ang_var, ang_var, ang_var]
	defer {
		unsafe { vars.free() }
	}
	mut cov := uncertainty.new_diagonal_covariance(vars) or {
		errors.destroy_error(err)
		return errors.new_literal(err_invalid_input, .invalid_input, 'failed to build 6-DOF pose covariance')
	}
	defer {
		cov.destroy()
	}
	mut unc := uncertainty.from_covariance(cov) or {
		errors.destroy_error(err)
		return errors.new_literal(err_invalid_input, .invalid_input, 'failed to wrap pose covariance uncertainty')
	}
	defer {
		unc.destroy()
	}
	est := observations.new_estimate[spatial.Pose](pose, *source, *model, at, pose.unit(),
		qual, unc) or {
		errors.destroy_error(err)
		return errors.new_literal(err_invalid_input, .invalid_input, 'failed to construct pose observation estimate')
	}
	return PoseEstimate{
		state: &PoseEstimateState{
			pos_std_val: position_std
			ang_std_val: angle_std_rad
			conf_val:    confidence
			map_rev_val: map_rev
			est_val:     est
		}
	}
}

// new_unknown_pose_estimate constructs an explicitly absent PoseEstimate with .unknown quality, borrowing source and model.
pub fn new_unknown_pose_estimate(source &provenance.Source, model &provenance.ModelRef, at provenance.SampleTime, unit units.Unit, reason quality.Reason) !PoseEstimate {
	if source == unsafe { nil } || !source.is_valid() || model == unsafe { nil }
		|| !model.is_valid() || !at.is_valid() || !unit.is_valid()
		|| !unit.dimension().equals(units.unit_meter().dimension()) {
		return errors.new_literal(err_invalid_input, .invalid_input, 'invalid unknown pose estimate inputs')
	}
	qual := quality.unknown(reason) or {
		errors.destroy_error(err)
		return errors.new_literal(err_invalid_input, .invalid_input, 'invalid unknown quality reason')
	}
	est := observations.new_absent_estimate[spatial.Pose](*source, *model, at, unit,
		qual) or {
		errors.destroy_error(err)
		return errors.new_literal(err_invalid_input, .invalid_input, 'failed to construct absent pose estimate')
	}
	return PoseEstimate{
		state: &PoseEstimateState{
			est_val: est
		}
	}
}

// is_valid reports whether pe is initialized and not destroyed.
pub fn (pe &PoseEstimate) is_valid() bool {
	return pe.state != unsafe { nil }
}

// has_pose reports whether pe carries a present spatial.Pose value.
pub fn (pe &PoseEstimate) has_pose() bool {
	return pe.state != unsafe { nil } && pe.state.est_val.has_value()
}

// pose returns the estimated spatial.Pose, or none when absent.
pub fn (pe &PoseEstimate) pose() ?spatial.Pose {
	if pe.state == unsafe { nil } {
		return none
	}
	return pe.state.est_val.value()
}

// frame returns the coordinate FrameId of pe's pose, or none when absent.
pub fn (pe &PoseEstimate) frame() ?spatial.FrameId {
	p := pe.pose() or { return none }
	return p.frame()
}

// sample_time returns pe's SampleTime.
pub fn (pe &PoseEstimate) sample_time() provenance.SampleTime {
	if pe.state == unsafe { nil } {
		return provenance.SampleTime{}
	}
	return pe.state.est_val.sample_time()
}

// quality returns pe's observation Quality.
pub fn (pe &PoseEstimate) quality() quality.Quality {
	if pe.state == unsafe { nil } {
		return quality.Quality{}
	}
	return pe.state.est_val.quality()
}

// position_std returns pe's isotropic position standard deviation.
pub fn (pe &PoseEstimate) position_std() f64 {
	if pe.state == unsafe { nil } {
		return 0.0
	}
	return pe.state.pos_std_val
}

// angle_std_rad returns pe's angular standard deviation in radians.
pub fn (pe &PoseEstimate) angle_std_rad() f64 {
	if pe.state == unsafe { nil } {
		return 0.0
	}
	return pe.state.ang_std_val
}

// confidence returns pe's confidence score in [0, 1].
pub fn (pe &PoseEstimate) confidence() f64 {
	if pe.state == unsafe { nil } {
		return 0.0
	}
	return pe.state.conf_val
}

// map_revision returns the map revision against which pe was estimated.
pub fn (pe &PoseEstimate) map_revision() state.Revision {
	if pe.state == unsafe { nil } {
		return state.Revision{}
	}
	return pe.state.map_rev_val
}

// uncertainty_copy returns an owned copy of pe's underlying observations.uncertainty.Uncertainty.
pub fn (pe &PoseEstimate) uncertainty_copy() !uncertainty.Uncertainty {
	if pe.state == unsafe { nil } {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized pose estimate')
	}
	return pe.state.est_val.uncertainty_copy() or {
		errors.destroy_error(err)
		return errors.new_literal(err_invalid_input, .invalid_input, 'pose estimate has no uncertainty')
	}
}

// is_fresh_at reports whether pe is within max_age at now in the same clock domain.
pub fn (pe &PoseEstimate) is_fresh_at(now provenance.SampleTime, max_age time.Duration) !bool {
	if pe.state == unsafe { nil } {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized pose estimate')
	}
	if !now.is_valid() || i64(max_age) < 0 {
		return errors.new_literal(err_invalid_input, .invalid_input, 'invalid now timestamp or max_age')
	}
	st := pe.state.est_val.sample_time()
	if !st.same_domain(now) {
		return errors.new_literal(err_clock_domain_mismatch, .conflict, 'pose estimate clock domain mismatch')
	}
	age := st.age_at(now) or {
		code := errors.code_of(err)
		errors.destroy_error(err)
		if code == provenance.err_overflow {
			return false
		}
		return errors.new_literal(err_future_timestamp, .invalid_input, 'pose estimate timestamp lies in the future')
	}
	return i64(age) <= i64(max_age)
}

// clone returns an independent owned copy of pe.
pub fn (pe &PoseEstimate) clone() PoseEstimate {
	if pe.state == unsafe { nil } {
		return PoseEstimate{}
	}
	return PoseEstimate{
		state: &PoseEstimateState{
			pos_std_val: pe.state.pos_std_val
			ang_std_val: pe.state.ang_std_val
			conf_val:    pe.state.conf_val
			map_rev_val: pe.state.map_rev_val
			est_val:     pe.state.est_val.clone()
		}
	}
}

// destroy releases the underlying Estimate idempotently under -gc none.
pub fn (mut pe PoseEstimate) destroy() {
	if pe.state == unsafe { nil } {
		return
	}
	mut st := pe.state
	pe.state = unsafe { nil }
	st.est_val.destroy()
	unsafe { free(st) }
}

struct LocalizationStatusState {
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
mut:
	reason_val string
}

// LocalizationStatus reports current localization state, freshness age, uncertainty, and diagnostic reason.
// Call destroy() idempotently under -gc none.
pub struct LocalizationStatus {
mut:
	state &LocalizationStatusState = unsafe { nil }
}

// is_valid reports whether s is initialized and not destroyed.
pub fn (s &LocalizationStatus) is_valid() bool {
	return s.state != unsafe { nil }
}

// state returns s's LocalizationState.
pub fn (s &LocalizationStatus) state() LocalizationState {
	if s.state == unsafe { nil } {
		return .unset
	}
	return s.state.state_val
}

// observed_at returns s's SampleTime.
pub fn (s &LocalizationStatus) observed_at() provenance.SampleTime {
	if s.state == unsafe { nil } {
		return provenance.SampleTime{}
	}
	return s.state.obs_at
}

// age returns the observed staleness duration at evaluation time.
pub fn (s &LocalizationStatus) age() time.Duration {
	if s.state == unsafe { nil } {
		return time.Duration(0)
	}
	return s.state.age_val
}

// quality returns s's Quality.
pub fn (s &LocalizationStatus) quality() quality.Quality {
	if s.state == unsafe { nil } {
		return quality.Quality{}
	}
	return s.state.qual_val
}

// pose returns the latest spatial.Pose if present, or none.
pub fn (s &LocalizationStatus) pose() ?spatial.Pose {
	if s.state == unsafe { nil } || !s.state.has_pose_v {
		return none
	}
	return s.state.pose_val
}

// reason returns a borrowed view of s's diagnostic reason.
pub fn (s &LocalizationStatus) reason() string {
	if s.state == unsafe { nil } {
		return ''
	}
	return s.state.reason_val
}

// clone returns an independent owned copy of s.
pub fn (s &LocalizationStatus) clone() LocalizationStatus {
	if s.state == unsafe { nil } {
		return LocalizationStatus{}
	}
	return LocalizationStatus{
		state: &LocalizationStatusState{
			state_val:   s.state.state_val
			map_f:       s.state.map_f
			base_f:      s.state.base_f
			obs_at:      s.state.obs_at
			age_val:     s.state.age_val
			qual_val:    s.state.qual_val
			has_pose_v:  s.state.has_pose_v
			pose_val:    s.state.pose_val
			pos_std_val: s.state.pos_std_val
			ang_std_val: s.state.ang_std_val
			reason_val:  if s.state.reason_val != '' { s.state.reason_val.clone() } else { '' }
		}
	}
}

// destroy releases owned strings idempotently under -gc none.
pub fn (mut s LocalizationStatus) destroy() {
	if s.state == unsafe { nil } {
		return
	}
	mut st := s.state
	s.state = unsafe { nil }
	if st.reason_val != '' {
		unsafe { st.reason_val.free() }
	}
	unsafe { free(st) }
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

fn units_equal_exact(a units.Unit, b units.Unit) bool {
	return a.dimension().equals(b.dimension()) && math.abs(a.scale() - b.scale()) <= 1e-12
}

// new_localizer allocates an unobserved Localizer (initial status is .unknown).
pub fn new_localizer(cfg LocalizationConfig) !Localizer {
	cfg.validate()!
	_ = robotics.version
	mut st := &LocalizerState{
		cfg: cfg
	}
	st.mtx.init()
	return Localizer{
		state: st
	}
}

// is_valid reports whether l is initialized and not destroyed.
pub fn (l &Localizer) is_valid() bool {
	return l.state != unsafe { nil }
}

// update_pose records a monotonic PoseEstimate verified against map_ref freshness and frame/unit parity.
pub fn (mut l Localizer) update_pose(est &PoseEstimate, map_ref &mapping.MapRef, now provenance.SampleTime) ! {
	if l.state == unsafe { nil } {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized localizer')
	}
	l.state.mtx.lock()
	defer {
		l.state.mtx.unlock()
	}
	if est == unsafe { nil } || !est.is_valid() || map_ref == unsafe { nil }
		|| !map_ref.is_valid() || !now.is_valid() {
		return errors.new_literal(err_invalid_input, .invalid_input, 'invalid localizer update inputs')
	}
	if !map_ref.frame().equals(l.state.cfg.map_frame) {
		return errors.new_literal(err_frame_mismatch, .conflict, 'map_ref frame mismatches localizer map_frame')
	}
	if !units_equal_exact(map_ref.unit(), l.state.cfg.unit) {
		return errors.new_literal(err_unit_mismatch, .conflict, 'map_ref unit mismatches localizer unit')
	}
	map_fresh := map_ref.is_fresh_at(now) or {
		code := errors.code_of(err)
		errors.destroy_error(err)
		if code == mapping.err_clock_domain_mismatch {
			return errors.new_literal(err_clock_domain_mismatch, .conflict, 'map_ref clock domain mismatch')
		}
		return errors.new_literal(err_invalid_input, .invalid_input, 'map_ref freshness check failed')
	}
	if !map_fresh {
		return errors.new_literal(err_stale_map, .timeout, 'referenced map is stale')
	}
	if p := est.pose() {
		if !p.frame().equals(l.state.cfg.map_frame) {
			return errors.new_literal(err_frame_mismatch, .conflict, 'pose frame mismatches localizer map_frame')
		}
		if !units_equal_exact(p.unit(), l.state.cfg.unit) {
			return errors.new_literal(err_unit_mismatch, .conflict, 'pose unit mismatches localizer unit')
		}
	}
	est_t := est.sample_time()
	if !est_t.same_domain(now) {
		return errors.new_literal(err_clock_domain_mismatch, .conflict, 'pose estimate clock domain mismatch')
	}
	cmp_now := est_t.compare_in_domain(now) or {
		errors.destroy_error(err)
		return errors.new_literal(err_clock_domain_mismatch, .conflict, 'pose estimate clock domain mismatch')
	}
	if cmp_now > 0 {
		return errors.new_literal(err_future_timestamp, .invalid_input, 'pose estimate timestamp lies in the future')
	}
	if l.state.has_est || l.state.lost {
		if !est_t.same_domain(l.state.last_time) {
			return errors.new_literal(err_clock_domain_mismatch, .conflict, 'pose estimate clock domain mismatch with previous state')
		}
		cmp_prev := est_t.compare_in_domain(l.state.last_time) or {
			errors.destroy_error(err)
			return errors.new_literal(err_clock_domain_mismatch, .conflict, 'pose estimate clock domain mismatch with previous state')
		}
		if cmp_prev < 0 {
			return errors.new_literal(err_non_monotonic_time, .conflict, 'non-monotonic pose estimate timestamp')
		}
	}
	cloned := est.clone()
	if l.state.has_est {
		l.state.latest.destroy()
	}
	l.state.latest = cloned
	l.state.has_est = true
	l.state.lost = false
	l.state.last_time = est_t
}

// fuse_update fuses multiple pose observations via robotics.fusion and updates the Localizer state (translating errors to 2208xx).
pub fn (mut l Localizer) fuse_update(fusion_cfg fusion.FusionConfig, samples []fusion.PoseFusionSample, map_ref &mapping.MapRef, source &provenance.Source, model &provenance.ModelRef, now provenance.SampleTime) !PoseEstimate {
	if l.state == unsafe { nil } {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized localizer')
	}
	fusion_cfg.validate() or {
		errors.destroy_error(err)
		return errors.new_literal(err_invalid_config, .invalid_input, 'invalid fusion config for localization update')
	}
	if map_ref == unsafe { nil } || !map_ref.is_valid() || source == unsafe { nil }
		|| !source.is_valid() || model == unsafe { nil } || !model.is_valid() || !now.is_valid() {
		return errors.new_literal(err_invalid_input, .invalid_input, 'invalid fuse_update inputs')
	}
	mut res := &fusion.PoseFusionResult{}
	unsafe {
		*res = fusion.fuse_poses(fusion_cfg, samples, now) or {
			code := errors.code_of(err)
			errors.destroy_error(err)
			match code {
				fusion.err_frame_mismatch {
					return errors.new_literal(err_frame_mismatch, .conflict, 'pose fusion frame mismatch')
				}
				fusion.err_unit_mismatch {
					return errors.new_literal(err_unit_mismatch, .conflict, 'pose fusion unit mismatch')
				}
				fusion.err_clock_domain_mismatch {
					return errors.new_literal(err_clock_domain_mismatch, .conflict, 'pose fusion clock domain mismatch')
				}
				fusion.err_future_timestamp {
					return errors.new_literal(err_future_timestamp, .invalid_input, 'pose fusion future timestamp')
				}
				fusion.err_invalid_config {
					return errors.new_literal(err_invalid_config, .invalid_input, 'invalid pose fusion config')
				}
				else {
					return errors.new_literal(err_invalid_input, .invalid_input, 'pose fusion failed')
				}
			}
		}
	}
	defer {
		res.destroy()
		unsafe { free(res) }
	}
	conf := if res.quality().is_nominal() { 1.0 } else { 0.5 }
	mut est := &PoseEstimate{}
	unsafe {
		*est = new_pose_estimate(res.pose(), source, model, res.observed_at(), res.quality(),
			res.position_std(), res.angle_std_rad(), conf, map_ref.revision()) or {
			free(est)
			return err
		}
	}
	l.update_pose(est, map_ref, now) or {
		est.destroy()
		unsafe { free(est) }
		return err
	}
	out := *est
	unsafe { free(est) }
	return out
}

// mark_lost explicitly transitions the Localizer to .lost at timestamp at.
pub fn (mut l Localizer) mark_lost(at provenance.SampleTime) ! {
	if l.state == unsafe { nil } {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized localizer')
	}
	l.state.mtx.lock()
	defer {
		l.state.mtx.unlock()
	}
	if !at.is_valid() {
		return errors.new_literal(err_invalid_input, .invalid_input, 'invalid timestamp for mark_lost')
	}
	if l.state.has_est || l.state.lost {
		if !at.same_domain(l.state.last_time) {
			return errors.new_literal(err_clock_domain_mismatch, .conflict, 'mark_lost clock domain mismatch')
		}
		cmp := at.compare_in_domain(l.state.last_time) or {
			errors.destroy_error(err)
			return errors.new_literal(err_clock_domain_mismatch, .conflict, 'mark_lost clock domain mismatch')
		}
		if cmp < 0 {
			return errors.new_literal(err_non_monotonic_time, .conflict, 'non-monotonic mark_lost timestamp')
		}
	}
	l.state.lost = true
	l.state.lost_at = at
	l.state.last_time = at
}

// observe evaluates current localization state at now, transitioning expired estimates to .stale.
pub fn (mut l Localizer) observe(now provenance.SampleTime) !LocalizationStatus {
	if l.state == unsafe { nil } {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized localizer')
	}
	l.state.mtx.lock()
	defer {
		l.state.mtx.unlock()
	}
	if !now.is_valid() {
		return errors.new_literal(err_invalid_input, .invalid_input, 'invalid now timestamp')
	}
	if l.state.lost {
		if !l.state.lost_at.same_domain(now) {
			return errors.new_literal(err_clock_domain_mismatch, .conflict, 'observe clock domain mismatch')
		}
		mut age := time.Duration(0)
		if a := l.state.lost_at.age_at(now) {
			age = a
		} else {
			code := errors.code_of(err)
			errors.destroy_error(err)
			if code == provenance.err_overflow {
				age = time.Duration(max_i64)
			} else {
				return errors.new_literal(err_future_timestamp, .invalid_input, 'lost timestamp lies in the future')
			}
		}
		q := quality.unknown(.no_data) or {
			errors.destroy_error(err)
			return errors.new_literal(err_invalid_input, .invalid_input, 'failed to construct unknown quality')
		}
		return LocalizationStatus{
			state: &LocalizationStatusState{
				state_val:  .lost
				map_f:      l.state.cfg.map_frame
				base_f:     l.state.cfg.base_frame
				obs_at:     l.state.lost_at
				age_val:    age
				qual_val:   q
				reason_val: 'tracking_lost'.clone()
			}
		}
	}
	if !l.state.has_est {
		q := quality.unknown(.no_data) or {
			errors.destroy_error(err)
			return errors.new_literal(err_invalid_input, .invalid_input, 'failed to construct unknown quality')
		}
		return LocalizationStatus{
			state: &LocalizationStatusState{
				state_val:  .unknown
				map_f:      l.state.cfg.map_frame
				base_f:     l.state.cfg.base_frame
				obs_at:     now
				age_val:    time.Duration(0)
				qual_val:   q
				reason_val: 'unobserved'.clone()
			}
		}
	}
	est_t := l.state.latest.sample_time()
	if !est_t.same_domain(now) {
		return errors.new_literal(err_clock_domain_mismatch, .conflict, 'observe clock domain mismatch')
	}
	mut age := time.Duration(0)
	mut age_overflowed := false
	if a := est_t.age_at(now) {
		age = a
	} else {
		code := errors.code_of(err)
		errors.destroy_error(err)
		if code == provenance.err_overflow {
			age = time.Duration(max_i64)
			age_overflowed = true
		} else {
			return errors.new_literal(err_future_timestamp, .invalid_input, 'latest pose timestamp lies in the future')
		}
	}
	if !l.state.latest.has_pose() {
		return LocalizationStatus{
			state: &LocalizationStatusState{
				state_val:  .unknown
				map_f:      l.state.cfg.map_frame
				base_f:     l.state.cfg.base_frame
				obs_at:     est_t
				age_val:    age
				qual_val:   l.state.latest.quality()
				reason_val: 'absent_pose'.clone()
			}
		}
	}
	p := l.state.latest.pose() or { spatial.Pose{} }
	pos_std := l.state.latest.position_std()
	ang_std := l.state.latest.angle_std_rad()
	qual := l.state.latest.quality()
	if age_overflowed || i64(age) > i64(l.state.cfg.max_age) {
		stale_q := qual.mark_stale(.expired) or {
			errors.destroy_error(err)
			return errors.new_literal(err_invalid_input, .invalid_input, 'failed to mark pose quality stale')
		}
		return LocalizationStatus{
			state: &LocalizationStatusState{
				state_val:   .stale
				map_f:       l.state.cfg.map_frame
				base_f:      l.state.cfg.base_frame
				obs_at:      est_t
				age_val:     age
				qual_val:    stale_q
				has_pose_v:  true
				pose_val:    p
				pos_std_val: pos_std
				ang_std_val: ang_std
				reason_val:  'pose_stale'.clone()
			}
		}
	}
	if pos_std > l.state.cfg.max_position_std || ang_std > l.state.cfg.max_angle_std_rad
		|| l.state.latest.confidence() < l.state.cfg.min_confidence || !qual.is_nominal() {
		return LocalizationStatus{
			state: &LocalizationStatusState{
				state_val:   .degraded
				map_f:       l.state.cfg.map_frame
				base_f:      l.state.cfg.base_frame
				obs_at:      est_t
				age_val:     age
				qual_val:    qual
				has_pose_v:  true
				pose_val:    p
				pos_std_val: pos_std
				ang_std_val: ang_std
				reason_val:  'uncertainty_or_quality_degraded'.clone()
			}
		}
	}
	return LocalizationStatus{
		state: &LocalizationStatusState{
			state_val:   .tracking
			map_f:       l.state.cfg.map_frame
			base_f:      l.state.cfg.base_frame
			obs_at:      est_t
			age_val:     age
			qual_val:    qual
			has_pose_v:  true
			pose_val:    p
			pos_std_val: pos_std
			ang_std_val: ang_std
			reason_val:  'nominal'.clone()
		}
	}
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
	if dataset_id == '' || estimates.len == 0 || estimates.len != references.len {
		return errors.new_literal(err_invalid_input, .invalid_input, 'invalid trajectory evaluation inputs')
	}
	mut ang_moments := stats.new_moments(.reject) or {
		errors.destroy_error(err)
		return errors.new_literal(err_invalid_input, .invalid_input, 'failed to initialize angular error moments')
	}
	mut matched_cnt := 0
	mut missing_cnt := 0
	mut sum_sq_dist := 0.0
	mut ate_scale := 0.0
	mut ate_scaled_sq_sum := 0.0
	mut ate_max := 0.0
	mut ang_max := 0.0
	mut within_tol_cnt := 0
	for i := 0; i < estimates.len; i++ {
		est := estimates[i]
		ref := references[i]
		if est == unsafe { nil } || !est.is_valid() || !ref.is_valid() {
			return errors.new_literal(err_invalid_input, .invalid_input, 'invalid estimate or reference pose')
		}
		if !est.has_pose() {
			missing_cnt++
			continue
		}
		p := est.pose() or {
			return errors.new_literal(err_invalid_input, .invalid_input, 'pose missing despite has_pose')
		}
		if !p.frame().equals(ref.frame()) {
			return errors.new_literal(err_frame_mismatch, .conflict, 'trajectory pose frame mismatch')
		}
		if !units_equal_exact(p.unit(), ref.unit()) {
			return errors.new_literal(err_unit_mismatch, .conflict, 'trajectory pose unit mismatch')
		}
		dist_q := p.position().distance(ref.position()) or {
			errors.destroy_error(err)
			return errors.new_literal(err_invalid_input, .invalid_input, 'failed to compute position distance')
		}
		dist := dist_q.value()
		ang := p.orientation().angular_distance(ref.orientation()) or {
			errors.destroy_error(err)
			return errors.new_literal(err_invalid_input, .invalid_input, 'failed to compute angular distance')
		}
		if !math.is_finite(dist) || !math.is_finite(ang) {
			return errors.new_literal(err_invalid_input, .invalid_input, 'non-finite trajectory error')
		}
		matched_cnt++
		sum_sq_dist += dist * dist
		if dist > 0.0 {
			if dist > ate_scale {
				if ate_scale > 0.0 {
					ratio := ate_scale / dist
					ate_scaled_sq_sum *= ratio * ratio
				}
				ate_scale = dist
				ate_scaled_sq_sum += 1.0
			} else {
				ratio := dist / ate_scale
				ate_scaled_sq_sum += ratio * ratio
			}
		}
		if dist > ate_max {
			ate_max = dist
		}
		ang_moments.add(ang) or {
			errors.destroy_error(err)
			return errors.new_literal(err_invalid_input, .invalid_input, 'failed to accumulate angular error')
		}
		if ang > ang_max {
			ang_max = ang
		}
		if dist <= tol.position_tol && ang <= tol.angle_tol_rad {
			within_tol_cnt++
		}
	}
	ate_rmse := if matched_cnt == 0 {
		0.0
	} else if math.is_finite(sum_sq_dist) && (sum_sq_dist > 0.0 || ate_scale == 0.0) {
		math.sqrt(sum_sq_dist / f64(matched_cnt))
	} else {
		ate_scale * math.sqrt(ate_scaled_sq_sum / f64(matched_cnt))
	}
	ang_mean := if matched_cnt > 0 {
		ang_moments.mean() or {
			errors.destroy_error(err)
			0.0
		}
	} else {
		0.0
	}
	return QualityReport{
		dataset_id_val: dataset_id.clone()
		sample_cnt:     estimates.len
		matched_cnt:    matched_cnt
		missing_cnt:    missing_cnt
		ate_rmse_val:   ate_rmse
		ate_max_val:    ate_max
		ang_mean_val:   ang_mean
		ang_max_val:    ang_max
		within_tol_cnt: within_tol_cnt
		initialized:    true
	}
}
