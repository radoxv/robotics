// Module fusion implements the V6 `robotics.fusion` surface: explicit-policy
// multi-sensor scalar and pose fusion producing observations.Estimate outputs
// with independent inverse-variance and conservative covariance-intersection
// modes, Mahalanobis outlier handling, explicit missing-sample accounting,
// and ResidualReport.
// Layer 1: imports robotics.
module fusion

import base.errors
import geometry
import geometry.spatial
import kernels.units
import math
import observations
import observations.provenance
import observations.quality
import robotics
import time

// Disjoint stable error codes for module robotics.fusion (220600..220699).
pub const err_invalid_config = 220601
pub const err_uninitialized = 220602
pub const err_invalid_input = 220603
pub const err_clock_domain_mismatch = 220604
pub const err_unit_mismatch = 220605
pub const err_frame_mismatch = 220606
pub const err_skew_exceeded = 220607
pub const err_insufficient_inputs = 220608
pub const err_outlier_rejected = 220609
pub const err_limit_exceeded = 220610
pub const err_future_timestamp = 220611
pub const err_not_implemented = 220699

// assumes_uncorrelated_without_policy reports whether fusion assumes zero cross-correlation implicitly (always false).
pub fn assumes_uncorrelated_without_policy() bool {
	return false
}

// CorrelationPolicy selects how cross-sensor covariance correlation is treated. Zero value .unset fails closed.
pub enum CorrelationPolicy {
	unset
	independent_inverse_variance
	covariance_intersection
}

// OutlierPolicy controls how samples exceeding mahalanobis_threshold are handled. Zero value .unset fails closed.
pub enum OutlierPolicy {
	unset
	reject_mahalanobis
	downweight_huber
	fail_on_outlier
}

// FusionConfig configures frame, unit, skew/age limits, correlation policy, and outlier handling.
// Zero value fails validate().
pub struct FusionConfig {
pub:
	target_frame          spatial.FrameId
	unit                  units.Unit
	max_inputs            int
	max_skew              time.Duration
	max_age               time.Duration
	correlation_policy    CorrelationPolicy
	outlier_policy        OutlierPolicy
	mahalanobis_threshold f64
	min_usable_inputs     int
	usability             quality.UsabilityPolicy
}

// validate enforces valid frame/unit, positive bounds, non-unset policies, and min_usable_inputs <= max_inputs.
pub fn (c FusionConfig) validate() ! {
	if !c.target_frame.is_valid() || !c.unit.is_valid() || c.max_inputs <= 0
		|| i64(c.max_skew) < 0 || i64(c.max_age) < 0 || c.correlation_policy == .unset
		|| c.outlier_policy == .unset || !math.is_finite(c.mahalanobis_threshold)
		|| c.mahalanobis_threshold <= 0.0 || c.min_usable_inputs <= 0
		|| c.min_usable_inputs > c.max_inputs || c.usability == .unset {
		return errors.new_literal(err_invalid_config, .invalid_input, 'invalid fusion config')
	}
}

// FusionSample carries one scalar sensor sample for fusion (has_value == false represents missing, never 0.0).
pub struct FusionSample {
pub:
	source_id   string
	frame       spatial.FrameId
	observed_at provenance.SampleTime
	unit        units.Unit
	quality     quality.Quality
	has_value   bool
	value       f64
	variance    f64
}

// validate checks source_id, frame, time, unit, quality, and finite positive variance when has_value is true.
pub fn (s FusionSample) validate() ! {
	if s.source_id == '' || !s.frame.is_valid() || !s.observed_at.is_valid()
		|| !s.unit.is_valid() || !s.quality.is_valid() {
		return errors.new_literal(err_invalid_input, .invalid_input, 'invalid fusion sample')
	}
	if s.has_value && (!math.is_finite(s.value) || !math.is_finite(s.variance) || s.variance <= 0.0) {
		return errors.new_literal(err_invalid_input, .invalid_input, 'present fusion sample requires finite value and positive variance')
	}
}

// FusionInput bundles borrowed scalar samples, evaluation timestamp now, and borrowed fused provenance metadata.
pub struct FusionInput {
pub:
	samples      []FusionSample
	now          provenance.SampleTime
	fused_source &provenance.Source   = unsafe { nil }
	fused_model  &provenance.ModelRef = unsafe { nil }
}

// validate checks valid now, non-nil valid fused_source/fused_model, non-empty samples, and every FusionSample.
pub fn (fi FusionInput) validate() ! {
	if !fi.now.is_valid() || fi.fused_source == unsafe { nil } || !fi.fused_source.is_valid()
		|| fi.fused_model == unsafe { nil } || !fi.fused_model.is_valid()
		|| fi.samples.len == 0 {
		return errors.new_literal(err_invalid_input, .invalid_input, 'invalid fusion input')
	}
	for s in fi.samples {
		s.validate()!
	}
}

// ResidualEntry records one source's innovation residual, Mahalanobis distance, outlier flag, and applied weight.
// Call destroy() idempotently under -gc none.
pub struct ResidualEntry {
mut:
	source_val   string
	residual_val f64
	norm_res_val f64
	outlier_val  bool
	weight_val   f64
	initialized  bool
}

// source_id returns a borrowed view of e's source identifier.
pub fn (e &ResidualEntry) source_id() string {
	return e.source_val
}

// residual returns the signed difference sample - fused_estimate.
pub fn (e &ResidualEntry) residual() f64 {
	return e.residual_val
}

// normalized_residual returns |residual| / sqrt(variance).
pub fn (e &ResidualEntry) normalized_residual() f64 {
	return e.norm_res_val
}

// is_outlier reports whether e exceeded mahalanobis_threshold.
pub fn (e &ResidualEntry) is_outlier() bool {
	return e.outlier_val
}

// weight returns the normalized fusion weight applied to e.
pub fn (e &ResidualEntry) weight() f64 {
	return e.weight_val
}

// clone returns an independent owned copy of e.
pub fn (e &ResidualEntry) clone() ResidualEntry {
	if !e.initialized {
		return ResidualEntry{}
	}
	return ResidualEntry{
		source_val:   e.source_val.clone()
		residual_val: e.residual_val
		norm_res_val: e.norm_res_val
		outlier_val:  e.outlier_val
		weight_val:   e.weight_val
		initialized:  true
	}
}

// destroy releases owned strings idempotently under -gc none.
pub fn (mut e ResidualEntry) destroy() {
	if !e.initialized {
		return
	}
	e.initialized = false
	if e.source_val != '' {
		unsafe { e.source_val.free() }
	}
	e = ResidualEntry{}
}

// ResidualReport summarizes fusion innovation metrics, missing/stale counts, and outlier accounting.
// Call destroy() idempotently under -gc none.
pub struct ResidualReport {
mut:
	total_val   int
	used_val    int
	missing_val int
	stale_val   int
	outlier_val int
	chi_sq_val  f64
	rms_val     f64
	max_abs_val f64
	initialized bool
	entries     []ResidualEntry
}

// total_inputs returns the total number of samples submitted to fusion.
pub fn (r &ResidualReport) total_inputs() int {
	return r.total_val
}

// used_inputs returns the number of samples actively combined into the fused estimate.
pub fn (r &ResidualReport) used_inputs() int {
	return r.used_val
}

// missing_inputs returns the count of explicitly absent samples.
pub fn (r &ResidualReport) missing_inputs() int {
	return r.missing_val
}

// stale_inputs returns the count of samples skipped due to age > max_age.
pub fn (r &ResidualReport) stale_inputs() int {
	return r.stale_val
}

// outlier_inputs returns the count of samples flagged as outliers.
pub fn (r &ResidualReport) outlier_inputs() int {
	return r.outlier_val
}

// chi_squared returns the sum of squared normalized residuals across used inputs.
pub fn (r &ResidualReport) chi_squared() f64 {
	return r.chi_sq_val
}

// rms_residual returns the root-mean-square residual across used inputs.
pub fn (r &ResidualReport) rms_residual() f64 {
	return r.rms_val
}

// max_abs_residual returns the maximum absolute residual across evaluated entries.
pub fn (r &ResidualReport) max_abs_residual() f64 {
	return r.max_abs_val
}

// entry_count returns the number of per-sample ResidualEntry records.
pub fn (r &ResidualReport) entry_count() int {
	return r.entries.len
}

// entry_at returns an independent owned clone of the ResidualEntry at index.
pub fn (r &ResidualReport) entry_at(index int) !ResidualEntry {
	_ = index
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// destroy releases owned ResidualEntry records idempotently under -gc none.
pub fn (mut r ResidualReport) destroy() {
	if !r.initialized {
		return
	}
	r.initialized = false
	for i := 0; i < r.entries.len; i++ {
		r.entries[i].destroy()
	}
	unsafe { r.entries.free() }
	r = ResidualReport{}
}

// FusionResult holds the canonical fused observations.Estimate[f64] and its ResidualReport.
// Single owner; call destroy() idempotently under -gc none.
pub struct FusionResult {
mut:
	frame_val   spatial.FrameId
	policy_val  CorrelationPolicy
	var_val     f64
	initialized bool
	est_val     observations.Estimate[f64]
	res_val     ResidualReport
}

// is_valid reports whether fr is initialized and not destroyed.
pub fn (fr &FusionResult) is_valid() bool {
	return fr.initialized
}

// estimate_clone returns an owned clone of fr's observations.Estimate[f64].
pub fn (fr &FusionResult) estimate_clone() observations.Estimate[f64] {
	return fr.est_val.clone()
}

// fused_variance returns the fused posterior variance.
pub fn (fr &FusionResult) fused_variance() f64 {
	return fr.var_val
}

// residuals_ref returns a borrowed pointer to fr's ResidualReport (valid while fr lives).
pub fn (fr &FusionResult) residuals_ref() &ResidualReport {
	return &fr.res_val
}

// frame returns fr's target FrameId.
pub fn (fr &FusionResult) frame() spatial.FrameId {
	return fr.frame_val
}

// destroy releases the owned Estimate and ResidualReport idempotently under -gc none.
pub fn (mut fr FusionResult) destroy() {
	if !fr.initialized {
		return
	}
	fr.initialized = false
	fr.est_val.destroy()
	fr.res_val.destroy()
	fr = FusionResult{}
}

// PoseFusionSample carries one stamped 3D Pose observation with isotropic position and angle variances.
pub struct PoseFusionSample {
pub:
	source_id      string
	pose           spatial.Pose
	observed_at    provenance.SampleTime
	quality        quality.Quality
	position_var   f64
	angle_var_rad2 f64
}

// validate enforces valid pose, source, timestamp, quality, and positive finite variances.
pub fn (s PoseFusionSample) validate() ! {
	if s.source_id == '' || !s.pose.is_valid() || !s.observed_at.is_valid()
		|| !s.quality.is_valid() || !math.is_finite(s.position_var) || s.position_var <= 0.0
		|| !math.is_finite(s.angle_var_rad2) || s.angle_var_rad2 <= 0.0 {
		return errors.new_literal(err_invalid_input, .invalid_input, 'invalid pose fusion sample')
	}
}

// PoseFusionResult holds a fused 3D Pose, posterior standard deviations, combined Quality, and ResidualReport.
// Single owner; call destroy() idempotently under -gc none.
pub struct PoseFusionResult {
mut:
	pose_val    spatial.Pose
	obs_at      provenance.SampleTime
	qual_val    quality.Quality
	pos_std_val f64
	ang_std_val f64
	initialized bool
	res_val     ResidualReport
}

// is_valid reports whether pr is initialized and not destroyed.
pub fn (pr &PoseFusionResult) is_valid() bool {
	return pr.initialized
}

// pose returns the fused spatial.Pose.
pub fn (pr &PoseFusionResult) pose() spatial.Pose {
	return pr.pose_val
}

// observed_at returns the fused result SampleTime.
pub fn (pr &PoseFusionResult) observed_at() provenance.SampleTime {
	return pr.obs_at
}

// quality returns the conservatively combined Quality.
pub fn (pr &PoseFusionResult) quality() quality.Quality {
	return pr.qual_val
}

// position_std returns the fused position standard deviation in cfg.unit.
pub fn (pr &PoseFusionResult) position_std() f64 {
	return pr.pos_std_val
}

// angle_std_rad returns the fused orientation standard deviation in radians.
pub fn (pr &PoseFusionResult) angle_std_rad() f64 {
	return pr.ang_std_val
}

// residuals_ref returns a borrowed pointer to pr's ResidualReport.
pub fn (pr &PoseFusionResult) residuals_ref() &ResidualReport {
	return &pr.res_val
}

// destroy releases pr's ResidualReport idempotently under -gc none.
pub fn (mut pr PoseFusionResult) destroy() {
	if !pr.initialized {
		return
	}
	pr.initialized = false
	pr.res_val.destroy()
	pr = PoseFusionResult{}
}

// fuse_scalar fuses scalar sensor samples under cfg's correlation, freshness, and outlier policies.
pub fn fuse_scalar(cfg FusionConfig, input &FusionInput) !FusionResult {
	cfg.validate()!
	input.validate()!
	_ = robotics.version
	_ = geometry.Point3{}
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// fuse_poses fuses 3D pose observations under cfg's correlation and freshness policies.
pub fn fuse_poses(cfg FusionConfig, samples []PoseFusionSample, now provenance.SampleTime) !PoseFusionResult {
	cfg.validate()!
	_ = samples
	_ = now
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}
