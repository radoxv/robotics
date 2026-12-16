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
import observations.uncertainty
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
	if !r.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'residual report is uninitialized')
	}
	if index < 0 || index >= r.entries.len {
		return errors.new_literal(err_invalid_input, .invalid_input, 'residual entry index out of bounds')
	}
	return r.entries[index].clone()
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

struct FusionResultState {
mut:
	frame_val  spatial.FrameId
	policy_val CorrelationPolicy
	var_val    f64
	est_val    observations.Estimate[f64]
	res_val    ResidualReport
}

const empty_residual_report = ResidualReport{}

// FusionResult holds the canonical fused observations.Estimate[f64] and its ResidualReport.
// Single owner; call destroy() idempotently under -gc none.
pub struct FusionResult {
mut:
	state &FusionResultState = unsafe { nil }
}

// is_valid reports whether fr is initialized and not destroyed.
pub fn (fr &FusionResult) is_valid() bool {
	return fr.state != unsafe { nil }
}

// estimate_clone returns an owned clone of fr's observations.Estimate[f64].
pub fn (fr &FusionResult) estimate_clone() observations.Estimate[f64] {
	if fr.state == unsafe { nil } {
		return observations.Estimate[f64]{}
	}
	return fr.state.est_val.clone()
}

// fused_variance returns the fused posterior variance.
pub fn (fr &FusionResult) fused_variance() f64 {
	if fr.state == unsafe { nil } {
		return 0.0
	}
	return fr.state.var_val
}

// residuals_ref returns a borrowed pointer to fr's ResidualReport (valid while fr lives).
pub fn (fr &FusionResult) residuals_ref() &ResidualReport {
	if fr.state == unsafe { nil } {
		return &empty_residual_report
	}
	return &fr.state.res_val
}

// frame returns fr's target FrameId.
pub fn (fr &FusionResult) frame() spatial.FrameId {
	if fr.state == unsafe { nil } {
		return spatial.FrameId{}
	}
	return fr.state.frame_val
}

// destroy releases the owned Estimate, ResidualReport, and heap state idempotently under -gc none.
pub fn (mut fr FusionResult) destroy() {
	if fr.state == unsafe { nil } {
		return
	}
	fr.state.est_val.destroy()
	fr.state.res_val.destroy()
	unsafe { free(fr.state) }
	fr.state = unsafe { nil }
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

struct PoseFusionResultState {
mut:
	pose_val    spatial.Pose
	obs_at      provenance.SampleTime
	qual_val    quality.Quality
	pos_std_val f64
	ang_std_val f64
	res_val     ResidualReport
}

// PoseFusionResult holds a fused 3D Pose, posterior standard deviations, combined Quality, and ResidualReport.
// Single owner; call destroy() idempotently under -gc none.
pub struct PoseFusionResult {
mut:
	state &PoseFusionResultState = unsafe { nil }
}

// is_valid reports whether pr is initialized and not destroyed.
pub fn (pr &PoseFusionResult) is_valid() bool {
	return pr.state != unsafe { nil }
}

// pose returns the fused spatial.Pose.
pub fn (pr &PoseFusionResult) pose() spatial.Pose {
	if pr.state == unsafe { nil } {
		return spatial.Pose{}
	}
	return pr.state.pose_val
}

// observed_at returns the fused result SampleTime.
pub fn (pr &PoseFusionResult) observed_at() provenance.SampleTime {
	if pr.state == unsafe { nil } {
		return provenance.SampleTime{}
	}
	return pr.state.obs_at
}

// quality returns the conservatively combined Quality.
pub fn (pr &PoseFusionResult) quality() quality.Quality {
	if pr.state == unsafe { nil } {
		return quality.Quality{}
	}
	return pr.state.qual_val
}

// position_std returns the fused position standard deviation in cfg.unit.
pub fn (pr &PoseFusionResult) position_std() f64 {
	if pr.state == unsafe { nil } {
		return 0.0
	}
	return pr.state.pos_std_val
}

// angle_std_rad returns the fused orientation standard deviation in radians.
pub fn (pr &PoseFusionResult) angle_std_rad() f64 {
	if pr.state == unsafe { nil } {
		return 0.0
	}
	return pr.state.ang_std_val
}

// residuals_ref returns a borrowed pointer to pr's ResidualReport.
pub fn (pr &PoseFusionResult) residuals_ref() &ResidualReport {
	if pr.state == unsafe { nil } {
		return &empty_residual_report
	}
	return &pr.state.res_val
}

// destroy releases pr's ResidualReport and heap state idempotently under -gc none.
pub fn (mut pr PoseFusionResult) destroy() {
	if pr.state == unsafe { nil } {
		return
	}
	pr.state.res_val.destroy()
	unsafe { free(pr.state) }
	pr.state = unsafe { nil }
}

fn units_equal_exact(a units.Unit, b units.Unit) bool {
	return a.dimension().equals(b.dimension()) && a.scale() == b.scale()
}

fn sort_f64_copy(vals []f64) []f64 {
	mut out := []f64{len: vals.len, cap: vals.len}
	unsafe { out.flags.set(.noslices) }
	for i := 0; i < vals.len; i++ {
		out[i] = vals[i]
	}
	for i := 1; i < out.len; i++ {
		key := out[i]
		mut j := i - 1
		for j >= 0 && out[j] > key {
			out[j + 1] = out[j]
			j--
		}
		out[j + 1] = key
	}
	return out
}

// fuse_scalar fuses scalar sensor samples under cfg's correlation, freshness, and outlier policies.
pub fn fuse_scalar(cfg FusionConfig, input &FusionInput) !FusionResult {
	cfg.validate()!
	if input == unsafe { nil } {
		return errors.new_literal(err_invalid_input, .invalid_input, 'fusion input is nil')
	}
	input.validate()!
	_ = robotics.version
	_ = geometry.Point3{}
	if input.samples.len > cfg.max_inputs {
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'sample count exceeds max_inputs')
	}

	mut missing_count := 0
	mut stale_count := 0
	mut cand_indices := []int{cap: input.samples.len}
	unsafe { cand_indices.flags.set(.noslices) }
	defer {
		unsafe { cand_indices.free() }
	}

	for i := 0; i < input.samples.len; i++ {
		s := input.samples[i]
		if !s.observed_at.same_domain(input.now) {
			return errors.new_literal(err_clock_domain_mismatch, .conflict, 'sample clock domain mismatch')
		}
		cmp := s.observed_at.compare_in_domain(input.now) or {
			errors.destroy_error(err)
			return errors.new_literal(err_clock_domain_mismatch, .conflict, 'sample clock domain mismatch')
		}
		if cmp > 0 {
			return errors.new_literal(err_future_timestamp, .invalid_input, 'sample observed_at is in the future relative to now')
		}
		if !s.frame.equals(cfg.target_frame) {
			return errors.new_literal(err_frame_mismatch, .conflict, 'sample frame mismatch')
		}
		if !units_equal_exact(s.unit, cfg.unit) {
			return errors.new_literal(err_unit_mismatch, .conflict, 'sample unit mismatch')
		}
		if !s.has_value {
			missing_count++
			continue
		}
		if age := s.observed_at.age_at(input.now) {
			if i64(age) > i64(cfg.max_age) {
				stale_count++
				continue
			}
		} else {
			code := errors.code_of(err)
			errors.destroy_error(err)
			if code == provenance.err_overflow {
				stale_count++
				continue
			}
			return errors.new_literal(err_future_timestamp, .invalid_input, 'sample observed_at age error')
		}
		usable := s.quality.is_usable(cfg.usability) or {
			errors.destroy_error(err)
			return errors.new_literal(err_invalid_input, .invalid_input, 'invalid sample quality')
		}
		if !usable {
			continue
		}
		cand_indices << i
	}

	n_cand := cand_indices.len
	if n_cand >= 2 {
		mut oldest_t := input.samples[cand_indices[0]].observed_at
		mut newest_t := oldest_t
		for k := 1; k < n_cand; k++ {
			t := input.samples[cand_indices[k]].observed_at
			if (t.compare_in_domain(oldest_t) or { 0 }) < 0 {
				oldest_t = t
			}
			if (t.compare_in_domain(newest_t) or { 0 }) > 0 {
				newest_t = t
			}
		}
		skew := oldest_t.age_at(newest_t) or {
			errors.destroy_error(err)
			return errors.new_literal(err_skew_exceeded, .conflict, 'inter-sample skew overflow')
		}
		if i64(skew) > i64(cfg.max_skew) {
			return errors.new_literal(err_skew_exceeded, .conflict, 'inter-sample timestamp skew exceeds max_skew')
		}
	}

	mut is_out := []bool{len: n_cand, cap: n_cand}
	unsafe { is_out.flags.set(.noslices) }
	defer {
		unsafe { is_out.free() }
	}
	mut mahalanobis_d := []f64{len: n_cand, cap: n_cand}
	unsafe { mahalanobis_d.flags.set(.noslices) }
	defer {
		unsafe { mahalanobis_d.free() }
	}

	mut outlier_count := 0
	if n_cand >= 2 {
		mut cand_vals := []f64{len: n_cand, cap: n_cand}
		unsafe { cand_vals.flags.set(.noslices) }
		defer {
			unsafe { cand_vals.free() }
		}
		for k := 0; k < n_cand; k++ {
			cand_vals[k] = input.samples[cand_indices[k]].value
		}
		mut sorted := sort_f64_copy(cand_vals)
		defer {
			unsafe { sorted.free() }
		}
		median := if n_cand % 2 == 1 {
			sorted[n_cand / 2]
		} else {
			0.5 * sorted[n_cand / 2 - 1] + 0.5 * sorted[n_cand / 2]
		}
		if n_cand == 2 {
			s0 := input.samples[cand_indices[0]]
			s1 := input.samples[cand_indices[1]]
			denom := math.hypot(math.sqrt(s0.variance), math.sqrt(s1.variance))
			d_pair := math.abs(s0.value - s1.value) / denom
			mahalanobis_d[0] = d_pair
			mahalanobis_d[1] = d_pair
			if !math.is_finite(d_pair) || d_pair > cfg.mahalanobis_threshold {
				is_out[0] = true
				is_out[1] = true
				outlier_count = 2
			}
		} else {
			for k := 0; k < n_cand; k++ {
				sk := input.samples[cand_indices[k]]
				d := math.abs(sk.value - median) / math.sqrt(sk.variance)
				mahalanobis_d[k] = d
				if !math.is_finite(d) || d > cfg.mahalanobis_threshold {
					is_out[k] = true
					outlier_count++
				}
			}
		}
	}

	if cfg.outlier_policy == .fail_on_outlier && outlier_count > 0 {
		return errors.new_literal(err_outlier_rejected, .conflict, 'outlier rejected under fail_on_outlier policy')
	}

	mut eff_var := []f64{len: n_cand, cap: n_cand}
	unsafe { eff_var.flags.set(.noslices) }
	defer {
		unsafe { eff_var.free() }
	}
	mut active := []bool{len: n_cand, cap: n_cand}
	unsafe { active.flags.set(.noslices) }
	defer {
		unsafe { active.free() }
	}

	mut used_count := 0
	for k := 0; k < n_cand; k++ {
		sk := input.samples[cand_indices[k]]
		if is_out[k] && cfg.outlier_policy == .reject_mahalanobis {
			active[k] = false
			eff_var[k] = sk.variance
			continue
		}
		active[k] = true
		used_count++
		if is_out[k] && cfg.outlier_policy == .downweight_huber {
			scale := math.max(1.0, mahalanobis_d[k] / cfg.mahalanobis_threshold)
			eff_var[k] = sk.variance * scale
		} else {
			eff_var[k] = sk.variance
		}
		if !math.is_finite(eff_var[k]) || eff_var[k] <= 0.0 {
			return errors.new_literal(err_invalid_input, .invalid_input, 'effective variance overflow or non-positive')
		}
	}

	if used_count < cfg.min_usable_inputs {
		return errors.new_literal(err_insufficient_inputs, .invalid_input, 'insufficient usable inputs for fusion')
	}

	mut sw := []f64{len: n_cand, cap: n_cand}
	unsafe { sw.flags.set(.noslices) }
	defer {
		unsafe { sw.free() }
	}
	mut norm_w := []f64{len: n_cand, cap: n_cand}
	unsafe { norm_w.flags.set(.noslices) }
	defer {
		unsafe { norm_w.free() }
	}
	mut weights := []f64{len: n_cand, cap: n_cand}
	unsafe { weights.flags.set(.noslices) }
	defer {
		unsafe { weights.free() }
	}

	mut v_min := 0.0
	mut x_ref := 0.0
	mut first_act := true
	for k := 0; k < n_cand; k++ {
		if !active[k] {
			continue
		}
		if first_act || eff_var[k] < v_min {
			v_min = eff_var[k]
			x_ref = input.samples[cand_indices[k]].value
			first_act = false
		}
	}

	mut sum_sw := 0.0
	for k := 0; k < n_cand; k++ {
		if !active[k] {
			continue
		}
		sw[k] = v_min / eff_var[k]
		sum_sw += sw[k]
	}
	if !math.is_finite(sum_sw) || sum_sw <= 0.0 {
		return errors.new_literal(err_invalid_input, .invalid_input, 'fusion scaled precision overflow')
	}
	for k := 0; k < n_cand; k++ {
		if active[k] {
			norm_w[k] = sw[k] / sum_sw
		}
	}

	mut mu := x_ref
	mut post_var := 0.0
	if cfg.correlation_policy == .independent_inverse_variance {
		mut dx_sum := 0.0
		for k := 0; k < n_cand; k++ {
			if !active[k] {
				continue
			}
			weights[k] = norm_w[k]
			dx_sum += norm_w[k] * (input.samples[cand_indices[k]].value - x_ref)
		}
		mu = x_ref + dx_sum
		post_var = v_min / sum_sw
	} else {
		mut inv_p_scaled := 0.0
		for k := 0; k < n_cand; k++ {
			if active[k] {
				inv_p_scaled += norm_w[k] * sw[k]
			}
		}
		if !math.is_finite(inv_p_scaled) || inv_p_scaled <= 0.0 {
			return errors.new_literal(err_invalid_input, .invalid_input, 'covariance intersection precision overflow')
		}
		mut dx_sum := 0.0
		for k := 0; k < n_cand; k++ {
			if !active[k] {
				continue
			}
			weights[k] = (norm_w[k] * sw[k]) / inv_p_scaled
			dx_sum += weights[k] * (input.samples[cand_indices[k]].value - x_ref)
		}
		mu = x_ref + dx_sum
		post_var = v_min / inv_p_scaled
	}

	if !math.is_finite(mu) || !math.is_finite(post_var) || post_var <= 0.0 {
		return errors.new_literal(err_invalid_input, .invalid_input, 'non-finite or non-positive fusion result')
	}

	mut entries := []ResidualEntry{cap: n_cand}
	unsafe { entries.flags.set(.noslices) }
	mut entries_ok := false
	defer {
		if !entries_ok {
			for i := 0; i < entries.len; i++ {
				entries[i].destroy()
			}
			unsafe { entries.free() }
		}
	}

	mut chi_sq := 0.0
	mut sq_res_sum := 0.0
	mut rms_scale := 0.0
	mut rms_scaled_sq_sum := 0.0
	mut max_abs := 0.0
	mut combined_qual := quality.valid()
	mut oldest_used_time := provenance.SampleTime{}
	mut first_used := true
	for k := 0; k < n_cand; k++ {
		sk := input.samples[cand_indices[k]]
		res := sk.value - mu
		abs_res := math.abs(res)
		norm_res := abs_res / math.sqrt(sk.variance)
		if !math.is_finite(res) || !math.is_finite(norm_res) {
			return errors.new_literal(err_invalid_input, .invalid_input, 'non-finite fusion residual')
		}
		if abs_res > max_abs {
			max_abs = abs_res
		}
		if active[k] {
			r2 := res * res
			chi_term := if math.is_finite(r2) && r2 > 0.0 {
				r2 / eff_var[k]
			} else if abs_res == 0.0 {
				0.0
			} else {
				nr_eff := abs_res / math.sqrt(eff_var[k])
				nr_eff * nr_eff
			}
			chi_sq += chi_term
			sq_res_sum += r2
			if abs_res > 0.0 {
				if abs_res > rms_scale {
					if rms_scale > 0.0 {
						ratio := rms_scale / abs_res
						rms_scaled_sq_sum *= ratio * ratio
					}
					rms_scale = abs_res
					rms_scaled_sq_sum += 1.0
				} else {
					ratio := abs_res / rms_scale
					rms_scaled_sq_sum += ratio * ratio
				}
			}
			if first_used {
				combined_qual = sk.quality
				oldest_used_time = sk.observed_at
				first_used = false
			} else {
				combined_qual = quality.combine(combined_qual, sk.quality)!
				if (sk.observed_at.compare_in_domain(oldest_used_time) or { 0 }) < 0 {
					oldest_used_time = sk.observed_at
				}
			}
		}
		src_copy := if sk.source_id != '' { sk.source_id.clone() } else { '' }
		entries << ResidualEntry{
			source_val:   src_copy
			residual_val: res
			norm_res_val: norm_res
			outlier_val:  is_out[k]
			weight_val:   weights[k]
			initialized:  true
		}
	}
	rms := if math.is_finite(sq_res_sum) && (sq_res_sum > 0.0 || rms_scale == 0.0) {
		math.sqrt(sq_res_sum / f64(used_count))
	} else {
		rms_scale * math.sqrt(rms_scaled_sq_sum / f64(used_count))
	}
	if !math.is_finite(chi_sq) || !math.is_finite(rms) || !math.is_finite(max_abs) {
		return errors.new_literal(err_invalid_input, .invalid_input, 'non-finite fusion residual summary')
	}

	mut unc := &uncertainty.Uncertainty{}
	unsafe {
		*unc = uncertainty.from_std_dev(math.sqrt(post_var)) or {
			errors.destroy_error(err)
			free(unc)
			return errors.new_literal(err_invalid_input, .invalid_input, 'failed to construct fusion uncertainty')
		}
	}
	est := observations.new_estimate[f64](mu, *input.fused_source, *input.fused_model,
		oldest_used_time, cfg.unit, combined_qual, *unc) or {
		unc.destroy()
		unsafe { free(unc) }
		return err
	}
	unc.destroy()
	unsafe { free(unc) }

	entries_ok = true
	return FusionResult{
		state: &FusionResultState{
			frame_val:  cfg.target_frame
			policy_val: cfg.correlation_policy
			var_val:    post_var
			est_val:    est
			res_val:    ResidualReport{
				total_val:   input.samples.len
				used_val:    used_count
				missing_val: missing_count
				stale_val:   stale_count
				outlier_val: outlier_count
				chi_sq_val:  chi_sq
				rms_val:     rms
				max_abs_val: max_abs
				initialized: true
				entries:     entries
			}
		}
	}
}

// fuse_poses fuses 3D pose observations under cfg's correlation and freshness policies.
pub fn fuse_poses(cfg FusionConfig, samples []PoseFusionSample, now provenance.SampleTime) !PoseFusionResult {
	cfg.validate()!
	if !cfg.unit.dimension().equals(units.unit_meter().dimension()) {
		return errors.new_literal(err_invalid_config, .invalid_input, 'pose fusion requires length unit')
	}
	if !now.is_valid() || samples.len == 0 {
		return errors.new_literal(err_invalid_input, .invalid_input, 'invalid pose fusion inputs')
	}
	if samples.len > cfg.max_inputs {
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'pose sample count exceeds max_inputs')
	}

	mut stale_count := 0
	mut cand_indices := []int{cap: samples.len}
	unsafe { cand_indices.flags.set(.noslices) }
	defer {
		unsafe { cand_indices.free() }
	}

	for i := 0; i < samples.len; i++ {
		s := samples[i]
		s.validate()!
		if !s.observed_at.same_domain(now) {
			return errors.new_literal(err_clock_domain_mismatch, .conflict, 'pose sample clock domain mismatch')
		}
		cmp := s.observed_at.compare_in_domain(now) or {
			errors.destroy_error(err)
			return errors.new_literal(err_clock_domain_mismatch, .conflict, 'pose sample clock domain mismatch')
		}
		if cmp > 0 {
			return errors.new_literal(err_future_timestamp, .invalid_input, 'pose sample observed_at is in the future relative to now')
		}
		if !s.pose.frame().equals(cfg.target_frame) {
			return errors.new_literal(err_frame_mismatch, .conflict, 'pose sample frame mismatch')
		}
		if !units_equal_exact(s.pose.unit(), cfg.unit) {
			return errors.new_literal(err_unit_mismatch, .conflict, 'pose sample unit mismatch')
		}
		if age := s.observed_at.age_at(now) {
			if i64(age) > i64(cfg.max_age) {
				stale_count++
				continue
			}
		} else {
			code := errors.code_of(err)
			errors.destroy_error(err)
			if code == provenance.err_overflow {
				stale_count++
				continue
			}
			return errors.new_literal(err_future_timestamp, .invalid_input, 'pose sample observed_at age error')
		}
		usable := s.quality.is_usable(cfg.usability) or {
			errors.destroy_error(err)
			return errors.new_literal(err_invalid_input, .invalid_input, 'invalid pose sample quality')
		}
		if !usable {
			continue
		}
		cand_indices << i
	}

	n_cand := cand_indices.len
	if n_cand >= 2 {
		mut oldest_t := samples[cand_indices[0]].observed_at
		mut newest_t := oldest_t
		for k := 1; k < n_cand; k++ {
			t := samples[cand_indices[k]].observed_at
			if (t.compare_in_domain(oldest_t) or { 0 }) < 0 {
				oldest_t = t
			}
			if (t.compare_in_domain(newest_t) or { 0 }) > 0 {
				newest_t = t
			}
		}
		skew := oldest_t.age_at(newest_t) or {
			errors.destroy_error(err)
			return errors.new_literal(err_skew_exceeded, .conflict, 'pose inter-sample skew overflow')
		}
		if i64(skew) > i64(cfg.max_skew) {
			return errors.new_literal(err_skew_exceeded, .conflict, 'pose inter-sample timestamp skew exceeds max_skew')
		}
	}

	mut is_out := []bool{len: n_cand, cap: n_cand}
	unsafe { is_out.flags.set(.noslices) }
	defer {
		unsafe { is_out.free() }
	}
	mut mahalanobis_d := []f64{len: n_cand, cap: n_cand}
	unsafe { mahalanobis_d.flags.set(.noslices) }
	defer {
		unsafe { mahalanobis_d.free() }
	}

	mut outlier_count := 0
	if n_cand == 2 {
		s0 := samples[cand_indices[0]]
		s1 := samples[cand_indices[1]]
		p0 := s0.pose.position()
		p1 := s1.pose.position()
		dist := math.hypot(math.hypot(p0.x() - p1.x(), p0.y() - p1.y()), p0.z() - p1.z())
		denom := math.hypot(math.sqrt(s0.position_var), math.sqrt(s1.position_var))
		d_pair := dist / denom
		mahalanobis_d[0] = d_pair
		mahalanobis_d[1] = d_pair
		if !math.is_finite(d_pair) || d_pair > cfg.mahalanobis_threshold {
			is_out[0] = true
			is_out[1] = true
			outlier_count = 2
		}
	} else if n_cand >= 3 {
		mut xs := []f64{len: n_cand, cap: n_cand}
		mut ys := []f64{len: n_cand, cap: n_cand}
		mut zs := []f64{len: n_cand, cap: n_cand}
		unsafe {
			xs.flags.set(.noslices)
			ys.flags.set(.noslices)
			zs.flags.set(.noslices)
		}
		defer {
			unsafe {
				xs.free()
				ys.free()
				zs.free()
			}
		}
		for k := 0; k < n_cand; k++ {
			pk := samples[cand_indices[k]].pose.position()
			xs[k] = pk.x()
			ys[k] = pk.y()
			zs[k] = pk.z()
		}
		mut sx := sort_f64_copy(xs)
		mut sy := sort_f64_copy(ys)
		mut sz := sort_f64_copy(zs)
		defer {
			unsafe {
				sx.free()
				sy.free()
				sz.free()
			}
		}
		med_x := if n_cand % 2 == 1 {
			sx[n_cand / 2]
		} else {
			0.5 * sx[n_cand / 2 - 1] + 0.5 * sx[n_cand / 2]
		}
		med_y := if n_cand % 2 == 1 {
			sy[n_cand / 2]
		} else {
			0.5 * sy[n_cand / 2 - 1] + 0.5 * sy[n_cand / 2]
		}
		med_z := if n_cand % 2 == 1 {
			sz[n_cand / 2]
		} else {
			0.5 * sz[n_cand / 2 - 1] + 0.5 * sz[n_cand / 2]
		}
		for k := 0; k < n_cand; k++ {
			sk := samples[cand_indices[k]]
			pk := sk.pose.position()
			dist := math.hypot(math.hypot(pk.x() - med_x, pk.y() - med_y), pk.z() - med_z)
			d_pos := dist / math.sqrt(sk.position_var)
			mahalanobis_d[k] = d_pos
			if !math.is_finite(d_pos) || d_pos > cfg.mahalanobis_threshold {
				is_out[k] = true
				outlier_count++
			}
		}
	}

	if cfg.outlier_policy == .fail_on_outlier && outlier_count > 0 {
		return errors.new_literal(err_outlier_rejected, .conflict, 'pose outlier rejected under fail_on_outlier policy')
	}

	mut eff_pos_var := []f64{len: n_cand, cap: n_cand}
	unsafe { eff_pos_var.flags.set(.noslices) }
	defer {
		unsafe { eff_pos_var.free() }
	}
	mut active := []bool{len: n_cand, cap: n_cand}
	unsafe { active.flags.set(.noslices) }
	defer {
		unsafe { active.free() }
	}

	mut used_count := 0
	for k := 0; k < n_cand; k++ {
		sk := samples[cand_indices[k]]
		if is_out[k] && cfg.outlier_policy == .reject_mahalanobis {
			active[k] = false
			eff_pos_var[k] = sk.position_var
			continue
		}
		active[k] = true
		used_count++
		if is_out[k] && cfg.outlier_policy == .downweight_huber {
			scale := math.max(1.0, mahalanobis_d[k] / cfg.mahalanobis_threshold)
			eff_pos_var[k] = sk.position_var * scale
		} else {
			eff_pos_var[k] = sk.position_var
		}
		if !math.is_finite(eff_pos_var[k]) || eff_pos_var[k] <= 0.0 {
			return errors.new_literal(err_invalid_input, .invalid_input, 'pose effective position variance overflow or non-positive')
		}
	}

	if used_count < cfg.min_usable_inputs {
		return errors.new_literal(err_insufficient_inputs, .invalid_input, 'insufficient usable pose inputs for fusion')
	}

	mut psw := []f64{len: n_cand, cap: n_cand}
	mut asw := []f64{len: n_cand, cap: n_cand}
	mut norm_pw := []f64{len: n_cand, cap: n_cand}
	mut norm_aw := []f64{len: n_cand, cap: n_cand}
	mut pos_weights := []f64{len: n_cand, cap: n_cand}
	mut ang_weights := []f64{len: n_cand, cap: n_cand}
	unsafe {
		psw.flags.set(.noslices)
		asw.flags.set(.noslices)
		norm_pw.flags.set(.noslices)
		norm_aw.flags.set(.noslices)
		pos_weights.flags.set(.noslices)
		ang_weights.flags.set(.noslices)
	}
	defer {
		unsafe {
			psw.free()
			asw.free()
			norm_pw.free()
			norm_aw.free()
			pos_weights.free()
			ang_weights.free()
		}
	}

	mut pv_min := 0.0
	mut av_min := 0.0
	mut rx := 0.0
	mut ry := 0.0
	mut rz := 0.0
	mut first_act := true
	for k := 0; k < n_cand; k++ {
		if !active[k] {
			continue
		}
		sk := samples[cand_indices[k]]
		if first_act {
			pv_min = eff_pos_var[k]
			av_min = sk.angle_var_rad2
			p := sk.pose.position()
			rx = p.x()
			ry = p.y()
			rz = p.z()
			first_act = false
		} else {
			if eff_pos_var[k] < pv_min {
				pv_min = eff_pos_var[k]
				p := sk.pose.position()
				rx = p.x()
				ry = p.y()
				rz = p.z()
			}
			if sk.angle_var_rad2 < av_min {
				av_min = sk.angle_var_rad2
			}
		}
	}

	mut sum_psw := 0.0
	mut sum_asw := 0.0
	for k := 0; k < n_cand; k++ {
		if !active[k] {
			continue
		}
		sk := samples[cand_indices[k]]
		psw[k] = pv_min / eff_pos_var[k]
		asw[k] = av_min / sk.angle_var_rad2
		sum_psw += psw[k]
		sum_asw += asw[k]
	}
	if !math.is_finite(sum_psw) || sum_psw <= 0.0 || !math.is_finite(sum_asw) || sum_asw <= 0.0 {
		return errors.new_literal(err_invalid_input, .invalid_input, 'pose fusion scaled precision overflow')
	}
	for k := 0; k < n_cand; k++ {
		if active[k] {
			norm_pw[k] = psw[k] / sum_psw
			norm_aw[k] = asw[k] / sum_asw
		}
	}

	mut fx := rx
	mut fy := ry
	mut fz := rz
	mut post_pos_var := 0.0
	mut post_ang_var := 0.0

	if cfg.correlation_policy == .independent_inverse_variance {
		mut dx_sum := 0.0
		mut dy_sum := 0.0
		mut dz_sum := 0.0
		for k := 0; k < n_cand; k++ {
			if !active[k] {
				continue
			}
			pos_weights[k] = norm_pw[k]
			ang_weights[k] = norm_aw[k]
			p := samples[cand_indices[k]].pose.position()
			dx_sum += norm_pw[k] * (p.x() - rx)
			dy_sum += norm_pw[k] * (p.y() - ry)
			dz_sum += norm_pw[k] * (p.z() - rz)
		}
		fx = rx + dx_sum
		fy = ry + dy_sum
		fz = rz + dz_sum
		post_pos_var = pv_min / sum_psw
		post_ang_var = av_min / sum_asw
	} else {
		mut inv_pp_scaled := 0.0
		mut inv_ap_scaled := 0.0
		for k := 0; k < n_cand; k++ {
			if active[k] {
				inv_pp_scaled += norm_pw[k] * psw[k]
				inv_ap_scaled += norm_aw[k] * asw[k]
			}
		}
		if !math.is_finite(inv_pp_scaled) || inv_pp_scaled <= 0.0 || !math.is_finite(inv_ap_scaled)
			|| inv_ap_scaled <= 0.0 {
			return errors.new_literal(err_invalid_input, .invalid_input, 'pose covariance intersection precision overflow')
		}
		mut dx_sum := 0.0
		mut dy_sum := 0.0
		mut dz_sum := 0.0
		for k := 0; k < n_cand; k++ {
			if !active[k] {
				continue
			}
			pos_weights[k] = (norm_pw[k] * psw[k]) / inv_pp_scaled
			ang_weights[k] = (norm_aw[k] * asw[k]) / inv_ap_scaled
			p := samples[cand_indices[k]].pose.position()
			dx_sum += pos_weights[k] * (p.x() - rx)
			dy_sum += pos_weights[k] * (p.y() - ry)
			dz_sum += pos_weights[k] * (p.z() - rz)
		}
		fx = rx + dx_sum
		fy = ry + dy_sum
		fz = rz + dz_sum
		post_pos_var = pv_min / inv_pp_scaled
		post_ang_var = av_min / inv_ap_scaled
	}

	if !math.is_finite(fx) || !math.is_finite(fy) || !math.is_finite(fz)
		|| !math.is_finite(post_pos_var) || post_pos_var <= 0.0 || !math.is_finite(post_ang_var)
		|| post_ang_var <= 0.0 {
		return errors.new_literal(err_invalid_input, .invalid_input, 'non-finite or non-positive pose fusion result')
	}

	mut q_fused := spatial.quaternion_identity()
	mut w_acc := 0.0
	mut first_q := true
	for k := 0; k < n_cand; k++ {
		if !active[k] {
			continue
		}
		q_k := samples[cand_indices[k]].pose.orientation().canonicalize()!
		if first_q {
			q_fused = q_k
			w_acc = ang_weights[k]
			first_q = false
		} else {
			w_acc += ang_weights[k]
			if w_acc > 0.0 {
				t := ang_weights[k] / w_acc
				q_fused = q_fused.slerp(q_k, t)!.canonicalize()!
			}
		}
	}

	fused_pt := geometry.new_point3(fx, fy, fz, cfg.unit)!
	fused_pose := spatial.new_pose(cfg.target_frame, fused_pt, q_fused)!

	mut entries := []ResidualEntry{cap: n_cand}
	unsafe { entries.flags.set(.noslices) }
	mut entries_ok := false
	defer {
		if !entries_ok {
			for i := 0; i < entries.len; i++ {
				entries[i].destroy()
			}
			unsafe { entries.free() }
		}
	}

	mut chi_sq := 0.0
	mut sq_res_sum := 0.0
	mut rms_scale := 0.0
	mut rms_scaled_sq_sum := 0.0
	mut max_abs := 0.0
	mut combined_qual := quality.valid()
	mut oldest_used_time := provenance.SampleTime{}
	mut first_used := true
	for k := 0; k < n_cand; k++ {
		sk := samples[cand_indices[k]]
		p := sk.pose.position()
		dx := p.x() - fx
		dy := p.y() - fy
		dz := p.z() - fz
		dist := math.hypot(math.hypot(dx, dy), dz)
		norm_res := dist / math.sqrt(sk.position_var)
		if !math.is_finite(dist) || !math.is_finite(norm_res) {
			return errors.new_literal(err_invalid_input, .invalid_input, 'non-finite pose fusion residual')
		}
		if dist > max_abs {
			max_abs = dist
		}
		if active[k] {
			d2 := dist * dist
			chi_term := if math.is_finite(d2) && d2 > 0.0 {
				d2 / eff_pos_var[k]
			} else if dist == 0.0 {
				0.0
			} else {
				nr_eff := dist / math.sqrt(eff_pos_var[k])
				nr_eff * nr_eff
			}
			chi_sq += chi_term
			sq_res_sum += d2
			if dist > 0.0 {
				if dist > rms_scale {
					if rms_scale > 0.0 {
						ratio := rms_scale / dist
						rms_scaled_sq_sum *= ratio * ratio
					}
					rms_scale = dist
					rms_scaled_sq_sum += 1.0
				} else {
					ratio := dist / rms_scale
					rms_scaled_sq_sum += ratio * ratio
				}
			}
			if first_used {
				combined_qual = sk.quality
				oldest_used_time = sk.observed_at
				first_used = false
			} else {
				combined_qual = quality.combine(combined_qual, sk.quality)!
				if (sk.observed_at.compare_in_domain(oldest_used_time) or { 0 }) < 0 {
					oldest_used_time = sk.observed_at
				}
			}
		}
		src_copy := if sk.source_id != '' { sk.source_id.clone() } else { '' }
		entries << ResidualEntry{
			source_val:   src_copy
			residual_val: dist
			norm_res_val: norm_res
			outlier_val:  is_out[k]
			weight_val:   pos_weights[k]
			initialized:  true
		}
	}
	rms := if math.is_finite(sq_res_sum) && (sq_res_sum > 0.0 || rms_scale == 0.0) {
		math.sqrt(sq_res_sum / f64(used_count))
	} else {
		rms_scale * math.sqrt(rms_scaled_sq_sum / f64(used_count))
	}
	if !math.is_finite(chi_sq) || !math.is_finite(rms) || !math.is_finite(max_abs) {
		return errors.new_literal(err_invalid_input, .invalid_input, 'non-finite pose fusion residual summary')
	}

	entries_ok = true
	return PoseFusionResult{
		state: &PoseFusionResultState{
			pose_val:    fused_pose
			obs_at:      oldest_used_time
			qual_val:    combined_qual
			pos_std_val: math.sqrt(post_pos_var)
			ang_std_val: math.sqrt(post_ang_var)
			res_val:     ResidualReport{
				total_val:   samples.len
				used_val:    used_count
				missing_val: 0
				stale_val:   stale_count
				outlier_val: outlier_count
				chi_sq_val:  chi_sq
				rms_val:     rms
				max_abs_val: max_abs
				initialized: true
				entries:     entries
			}
		}
	}
}
