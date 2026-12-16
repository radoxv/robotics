module fusion

import base.clock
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

fn make_test_cfg(corr CorrelationPolicy, out OutlierPolicy) !FusionConfig {
	f := robotics.new_frame_id('base_link')!
	return FusionConfig{
		target_frame:          f
		unit:                  units.unit_meter()
		max_inputs:            8
		max_skew:              500 * time.millisecond
		max_age:               1000 * time.millisecond
		correlation_policy:    corr
		outlier_policy:        out
		mahalanobis_threshold: 3.0
		min_usable_inputs:     1
		usability:             .allow_uncertain
	}
}

fn test_honest_predicate_and_config_validation() ! {
	assert !assumes_uncorrelated_without_policy()
	zero_cfg := FusionConfig{}
	if _ := zero_cfg.validate() {
		assert false, 'zero FusionConfig must fail'
	} else {
		assert errors.code_of(err) == err_invalid_config
		errors.destroy_error(err)
	}
}

fn test_fuse_scalar_ivw_and_ci() ! {
	mut mc := &clock.ManualClock{}
	unsafe {
		*mc = clock.new_manual_clock(clock.from_v_time(time.unix(1700000000), .manual)!,
			1_000_000)!
	}
	t0 := provenance.from_instant(mc.monotonic_now()!)!
	mc.destroy()
	unsafe { free(mc) }

	mut src := &provenance.Source{}
	mut mdl := &provenance.ModelRef{}
	unsafe {
		*src = provenance.new_source('fusion.test')!
		*mdl = provenance.new_model('fusion.model', '1.0', .weighted_fusion)!
	}
	defer {
		src.destroy()
		mdl.destroy()
		unsafe {
			free(src)
			free(mdl)
		}
	}
	f := robotics.new_frame_id('base_link')!
	mut samples := []FusionSample{cap: 2}
	unsafe { samples.flags.set(.noslices) }
	samples << FusionSample{
		source_id:   's1'
		frame:       f
		observed_at: t0
		unit:        units.unit_meter()
		quality:     quality.valid()
		has_value:   true
		value:       10.0
		variance:    2.0
	}
	samples << FusionSample{
		source_id:   's2'
		frame:       f
		observed_at: t0
		unit:        units.unit_meter()
		quality:     quality.valid()
		has_value:   true
		value:       12.0
		variance:    2.0
	}
	mut input := &FusionInput{
		samples:      samples
		now:          t0
		fused_source: src
		fused_model:  mdl
	}
	defer {
		unsafe {
			samples.free()
			free(input)
		}
	}

	cfg_ivw := make_test_cfg(.independent_inverse_variance, .reject_mahalanobis)!
	mut res_ivw := &FusionResult{}
	unsafe {
		*res_ivw = fuse_scalar(cfg_ivw, input)!
	}
	defer {
		res_ivw.destroy()
		unsafe { free(res_ivw) }
	}
	assert res_ivw.is_valid()
	assert math.abs(res_ivw.fused_variance() - 1.0) < 1e-12
	mut est_ivw := &observations.Estimate[f64]{}
	unsafe {
		*est_ivw = res_ivw.estimate_clone()
	}
	val_ivw := est_ivw.value() or {
		est_ivw.destroy()
		unsafe { free(est_ivw) }
		return error('missing value')
	}
	assert math.abs(val_ivw - 11.0) < 1e-12
	est_ivw.destroy()
	unsafe { free(est_ivw) }

	rep_ivw := res_ivw.residuals_ref()
	assert rep_ivw.used_inputs() == 2
	assert rep_ivw.entry_count() == 2
	mut e0 := &ResidualEntry{}
	unsafe {
		*e0 = rep_ivw.entry_at(0)!
	}
	assert e0.source_id() == 's1'
	assert math.abs(e0.residual() - (-1.0)) < 1e-12
	e0.destroy()
	unsafe { free(e0) }

	cfg_ci := make_test_cfg(.covariance_intersection, .reject_mahalanobis)!
	mut res_ci := &FusionResult{}
	unsafe {
		*res_ci = fuse_scalar(cfg_ci, input)!
	}
	defer {
		res_ci.destroy()
		unsafe { free(res_ci) }
	}
	assert math.abs(res_ci.fused_variance() - 2.0) < 1e-12
	mut est_ci := &observations.Estimate[f64]{}
	unsafe {
		*est_ci = res_ci.estimate_clone()
	}
	val_ci := est_ci.value() or {
		est_ci.destroy()
		unsafe { free(est_ci) }
		return error('missing value')
	}
	assert math.abs(val_ci - 11.0) < 1e-12
	est_ci.destroy()
	unsafe { free(est_ci) }
}

fn test_fuse_scalar_missing_stale_outliers_and_errors() ! {
	mut mc := &clock.ManualClock{}
	unsafe {
		*mc = clock.new_manual_clock(clock.from_v_time(time.unix(1700000000), .manual)!,
			1_000_000)!
	}
	defer {
		mc.destroy()
		unsafe { free(mc) }
	}
	mc.advance(2000 * time.millisecond)!
	t_now := provenance.from_instant(mc.monotonic_now()!)!

	mut src := &provenance.Source{}
	mut mdl := &provenance.ModelRef{}
	unsafe {
		*src = provenance.new_source('fusion.test')!
		*mdl = provenance.new_model('fusion.model', '1.0', .weighted_fusion)!
	}
	defer {
		src.destroy()
		mdl.destroy()
		unsafe {
			free(src)
			free(mdl)
		}
	}
	f := robotics.new_frame_id('base_link')!

	mut samples := []FusionSample{cap: 4}
	unsafe { samples.flags.set(.noslices) }
	samples << FusionSample{
		source_id:   's1'
		frame:       f
		observed_at: t_now
		unit:        units.unit_meter()
		quality:     quality.valid()
		has_value:   true
		value:       10.0
		variance:    1.0
	}
	samples << FusionSample{
		source_id:   's2'
		frame:       f
		observed_at: t_now
		unit:        units.unit_meter()
		quality:     quality.valid()
		has_value:   true
		value:       10.0
		variance:    1.0
	}
	samples << FusionSample{
		source_id:   's_out'
		frame:       f
		observed_at: t_now
		unit:        units.unit_meter()
		quality:     quality.valid()
		has_value:   true
		value:       100.0
		variance:    1.0
	}
	samples << FusionSample{
		source_id:   's_miss'
		frame:       f
		observed_at: t_now
		unit:        units.unit_meter()
		quality:     quality.valid()
		has_value:   false
	}
	mut input := &FusionInput{
		samples:      samples
		now:          t_now
		fused_source: src
		fused_model:  mdl
	}
	defer {
		unsafe {
			samples.free()
			free(input)
		}
	}

	cfg_rej := make_test_cfg(.independent_inverse_variance, .reject_mahalanobis)!
	mut res_rej := &FusionResult{}
	unsafe {
		*res_rej = fuse_scalar(cfg_rej, input)!
	}
	defer {
		res_rej.destroy()
		unsafe { free(res_rej) }
	}
	rep_rej := res_rej.residuals_ref()
	assert rep_rej.missing_inputs() == 1
	assert rep_rej.outlier_inputs() == 1
	assert rep_rej.used_inputs() == 2
	mut est_rej := &observations.Estimate[f64]{}
	unsafe {
		*est_rej = res_rej.estimate_clone()
	}
	assert math.abs((est_rej.value() or { 0.0 }) - 10.0) < 1e-12
	est_rej.destroy()
	unsafe { free(est_rej) }

	cfg_fail := make_test_cfg(.independent_inverse_variance, .fail_on_outlier)!
	if mut r := fuse_scalar(cfg_fail, input) {
		r.destroy()
		assert false, 'fail_on_outlier must reject outlier'
	} else {
		assert errors.code_of(err) == err_outlier_rejected
		errors.destroy_error(err)
	}

	cfg_huber := make_test_cfg(.independent_inverse_variance, .downweight_huber)!
	mut res_huber := &FusionResult{}
	unsafe {
		*res_huber = fuse_scalar(cfg_huber, input)!
	}
	defer {
		res_huber.destroy()
		unsafe { free(res_huber) }
	}
	assert res_huber.residuals_ref().used_inputs() == 3

	// Future timestamp check.
	mc.advance(500 * time.millisecond)!
	t_future := provenance.from_instant(mc.monotonic_now()!)!
	mut fut_samples := []FusionSample{cap: 1}
	unsafe { fut_samples.flags.set(.noslices) }
	fut_samples << FusionSample{
		source_id:   's_fut'
		frame:       f
		observed_at: t_future
		unit:        units.unit_meter()
		quality:     quality.valid()
		has_value:   true
		value:       1.0
		variance:    1.0
	}
	mut fut_input := &FusionInput{
		samples:      fut_samples
		now:          t_now
		fused_source: src
		fused_model:  mdl
	}
	defer {
		unsafe {
			fut_samples.free()
			free(fut_input)
		}
	}
	if mut r := fuse_scalar(cfg_rej, fut_input) {
		r.destroy()
		assert false, 'future timestamp must fail'
	} else {
		assert errors.code_of(err) == err_future_timestamp
		errors.destroy_error(err)
	}
}

fn test_fuse_poses_basic() ! {
	mut mc := &clock.ManualClock{}
	unsafe {
		*mc = clock.new_manual_clock(clock.from_v_time(time.unix(1700000000), .manual)!,
			1_000_000)!
	}
	t0 := provenance.from_instant(mc.monotonic_now()!)!
	mc.destroy()
	unsafe { free(mc) }

	f := robotics.new_frame_id('world')!
	cfg := FusionConfig{
		target_frame:          f
		unit:                  units.unit_meter()
		max_inputs:            4
		max_skew:              500 * time.millisecond
		max_age:               1000 * time.millisecond
		correlation_policy:    .independent_inverse_variance
		outlier_policy:        .reject_mahalanobis
		mahalanobis_threshold: 3.0
		min_usable_inputs:     1
		usability:             .valid_only
	}
	q1 := spatial.quaternion_identity()
	q2 := spatial.quaternion_from_axis_angle(0.0, 0.0, 1.0, 0.2)!
	pose1 := spatial.new_pose(f, geometry.new_point3(0.0, 0.0, 0.0, units.unit_meter())!,
		q1)!
	pose2 := spatial.new_pose(f, geometry.new_point3(2.0, 4.0, 0.0, units.unit_meter())!,
		q2)!
	mut samples := []PoseFusionSample{cap: 2}
	unsafe { samples.flags.set(.noslices) }
	samples << PoseFusionSample{
		source_id:      'p1'
		pose:           pose1
		observed_at:    t0
		quality:        quality.valid()
		position_var:   2.0
		angle_var_rad2: 2.0
	}
	samples << PoseFusionSample{
		source_id:      'p2'
		pose:           pose2
		observed_at:    t0
		quality:        quality.valid()
		position_var:   2.0
		angle_var_rad2: 2.0
	}
	mut pres := &PoseFusionResult{}
	unsafe {
		*pres = fuse_poses(cfg, samples, t0) or {
			samples.free()
			free(pres)
			return err
		}
	}
	unsafe { samples.free() }
	defer {
		pres.destroy()
		unsafe { free(pres) }
	}
	assert pres.is_valid()
	assert math.abs(pres.pose().position().x() - 1.0) < 1e-12
	assert math.abs(pres.pose().position().y() - 2.0) < 1e-12
	assert math.abs(pres.position_std() - 1.0) < 1e-12
	assert math.abs(pres.angle_std_rad() - 1.0) < 1e-12
}

fn test_fuse_extreme_variance_no_overflow_and_oldest_timestamp() ! {
	mut mc := &clock.ManualClock{}
	unsafe {
		*mc = clock.new_manual_clock(clock.from_v_time(time.unix(1700000000), .manual)!,
			1_000_000)!
	}
	defer {
		mc.destroy()
		unsafe { free(mc) }
	}
	t0 := provenance.from_instant(mc.monotonic_now()!)!
	mc.advance(100 * time.millisecond)!
	t1 := provenance.from_instant(mc.monotonic_now()!)!
	mc.advance(200 * time.millisecond)!
	t_now := provenance.from_instant(mc.monotonic_now()!)!

	mut src := &provenance.Source{}
	mut mdl := &provenance.ModelRef{}
	unsafe {
		*src = provenance.new_source('fusion.extreme')!
		*mdl = provenance.new_model('fusion.model', '1.0', .weighted_fusion)!
	}
	defer {
		src.destroy()
		mdl.destroy()
		unsafe {
			free(src)
			free(mdl)
		}
	}
	f := robotics.new_frame_id('base_link')!

	// 1-sample extreme variance 1e-300 with value 1e9.
	mut s1 := []FusionSample{cap: 1}
	unsafe { s1.flags.set(.noslices) }
	s1 << FusionSample{
		source_id:   's_ext1'
		frame:       f
		observed_at: t0
		unit:        units.unit_meter()
		quality:     quality.valid()
		has_value:   true
		value:       1e9
		variance:    1e-300
	}
	mut in1 := &FusionInput{
		samples:      s1
		now:          t_now
		fused_source: src
		fused_model:  mdl
	}
	defer {
		unsafe {
			s1.free()
			free(in1)
		}
	}
	mut pols := [CorrelationPolicy.independent_inverse_variance,
		CorrelationPolicy.covariance_intersection]
	defer {
		unsafe { pols.free() }
	}
	for pol in pols {
		cfg := make_test_cfg(pol, .reject_mahalanobis)!
		mut r1 := &FusionResult{}
		unsafe {
			*r1 = fuse_scalar(cfg, in1)!
		}
		mut e1 := &observations.Estimate[f64]{}
		unsafe {
			*e1 = r1.estimate_clone()
		}
		v1 := e1.value() or { 0.0 }
		assert math.is_finite(v1) && math.abs(v1 - 1e9) < 1.0
		assert math.is_finite(r1.fused_variance()) && r1.fused_variance() == 1e-300
		assert e1.sample_time().compare_in_domain(t0)! == 0
		e1.destroy()
		r1.destroy()
		unsafe {
			free(e1)
			free(r1)
		}
	}

	// 2-sample extreme variance 1e-300 with value 1e9 and distinct timestamps t0 < t1 < t_now.
	mut s2 := []FusionSample{cap: 2}
	unsafe { s2.flags.set(.noslices) }
	s2 << FusionSample{
		source_id:   's_ext_a'
		frame:       f
		observed_at: t0
		unit:        units.unit_meter()
		quality:     quality.valid()
		has_value:   true
		value:       1e9
		variance:    1e-300
	}
	s2 << FusionSample{
		source_id:   's_ext_b'
		frame:       f
		observed_at: t1
		unit:        units.unit_meter()
		quality:     quality.valid()
		has_value:   true
		value:       1e9
		variance:    1e-300
	}
	mut in2 := &FusionInput{
		samples:      s2
		now:          t_now
		fused_source: src
		fused_model:  mdl
	}
	defer {
		unsafe {
			s2.free()
			free(in2)
		}
	}
	cfg_ivw := make_test_cfg(.independent_inverse_variance, .reject_mahalanobis)!
	mut r2_ivw := &FusionResult{}
	unsafe {
		*r2_ivw = fuse_scalar(cfg_ivw, in2)!
	}
	mut e2_ivw := &observations.Estimate[f64]{}
	unsafe {
		*e2_ivw = r2_ivw.estimate_clone()
	}
	assert math.abs((e2_ivw.value() or { 0.0 }) - 1e9) < 1.0
	assert math.abs(r2_ivw.fused_variance() - 5e-301) < 1e-312
	assert e2_ivw.sample_time().compare_in_domain(t0)! == 0
	e2_ivw.destroy()
	r2_ivw.destroy()
	unsafe {
		free(e2_ivw)
		free(r2_ivw)
	}

	cfg_ci := make_test_cfg(.covariance_intersection, .reject_mahalanobis)!
	mut r2_ci := &FusionResult{}
	unsafe {
		*r2_ci = fuse_scalar(cfg_ci, in2)!
	}
	mut e2_ci := &observations.Estimate[f64]{}
	unsafe {
		*e2_ci = r2_ci.estimate_clone()
	}
	assert math.abs((e2_ci.value() or { 0.0 }) - 1e9) < 1.0
	assert r2_ci.fused_variance() == 1e-300
	assert e2_ci.sample_time().compare_in_domain(t0)! == 0
	e2_ci.destroy()
	r2_ci.destroy()
	unsafe {
		free(e2_ci)
		free(r2_ci)
	}
}

fn test_fuse_poses_outlier_and_oldest_timestamp() ! {
	mut mc := &clock.ManualClock{}
	unsafe {
		*mc = clock.new_manual_clock(clock.from_v_time(time.unix(1700000000), .manual)!,
			1_000_000)!
	}
	defer {
		mc.destroy()
		unsafe { free(mc) }
	}
	t0 := provenance.from_instant(mc.monotonic_now()!)!
	mc.advance(50 * time.millisecond)!
	t1 := provenance.from_instant(mc.monotonic_now()!)!
	mc.advance(100 * time.millisecond)!
	t_now := provenance.from_instant(mc.monotonic_now()!)!

	f := robotics.new_frame_id('world')!
	q_id := spatial.quaternion_identity()
	p0 := spatial.new_pose(f, geometry.new_point3(1.0, 0.0, 0.0, units.unit_meter())!,
		q_id)!
	p1 := spatial.new_pose(f, geometry.new_point3(1.0, 0.0, 0.0, units.unit_meter())!,
		q_id)!
	p_out := spatial.new_pose(f, geometry.new_point3(100.0, 0.0, 0.0, units.unit_meter())!,
		q_id)!

	mut samples := []PoseFusionSample{cap: 3}
	unsafe { samples.flags.set(.noslices) }
	defer {
		unsafe { samples.free() }
	}
	samples << PoseFusionSample{
		source_id:      'p0'
		pose:           p0
		observed_at:    t0
		quality:        quality.valid()
		position_var:   1.0
		angle_var_rad2: 1.0
	}
	samples << PoseFusionSample{
		source_id:      'p1'
		pose:           p1
		observed_at:    t1
		quality:        quality.valid()
		position_var:   1.0
		angle_var_rad2: 1.0
	}
	samples << PoseFusionSample{
		source_id:      'p_out'
		pose:           p_out
		observed_at:    t1
		quality:        quality.valid()
		position_var:   1.0
		angle_var_rad2: 1.0
	}

	cfg_fail := FusionConfig{
		target_frame:          f
		unit:                  units.unit_meter()
		max_inputs:            4
		max_skew:              500 * time.millisecond
		max_age:               1000 * time.millisecond
		correlation_policy:    .independent_inverse_variance
		outlier_policy:        .fail_on_outlier
		mahalanobis_threshold: 3.0
		min_usable_inputs:     1
		usability:             .valid_only
	}
	if mut bad := fuse_poses(cfg_fail, samples, t_now) {
		bad.destroy()
		assert false, 'fail_on_outlier must reject pose outlier'
	} else {
		assert errors.code_of(err) == err_outlier_rejected
		errors.destroy_error(err)
	}

	cfg_rej := FusionConfig{
		target_frame:          f
		unit:                  units.unit_meter()
		max_inputs:            4
		max_skew:              500 * time.millisecond
		max_age:               1000 * time.millisecond
		correlation_policy:    .independent_inverse_variance
		outlier_policy:        .reject_mahalanobis
		mahalanobis_threshold: 3.0
		min_usable_inputs:     1
		usability:             .valid_only
	}
	mut pres := &PoseFusionResult{}
	unsafe {
		*pres = fuse_poses(cfg_rej, samples, t_now)!
	}
	defer {
		pres.destroy()
		unsafe { free(pres) }
	}
	assert math.abs(pres.pose().position().x() - 1.0) < 1e-12
	assert pres.observed_at().compare_in_domain(t0)! == 0
	rep := pres.residuals_ref()
	assert rep.used_inputs() == 2
	assert rep.outlier_inputs() == 1
	mut e2 := &ResidualEntry{}
	unsafe {
		*e2 = rep.entry_at(2)!
	}
	assert e2.is_outlier()
	assert e2.weight() == 0.0
	e2.destroy()
	unsafe { free(e2) }
}

fn test_hardening_fusion_overflow_staleness_and_large_residuals() ! {
	t0 := provenance.from_device_clock(7, u64(100))!
	t_far := provenance.from_device_clock(7, u64(max_i64) + u64(1000))!
	f := robotics.new_frame_id('base_link')!

	mut src := &provenance.Source{}
	defer {
		src.destroy()
		unsafe { free(src) }
	}
	unsafe {
		*src = provenance.new_source('fusion.hard')!
	}
	mut mdl := &provenance.ModelRef{}
	defer {
		mdl.destroy()
		unsafe { free(mdl) }
	}
	unsafe {
		*mdl = provenance.new_model('fusion.m', '1.0', .weighted_fusion)!
	}

	// 1. Sample with age > max_i64 ns must be counted as stale (not fail with err_future_timestamp).
	mut s_mix := []FusionSample{cap: 2}
	unsafe { s_mix.flags.set(.noslices) }
	defer {
		unsafe { s_mix.free() }
	}
	s_mix << FusionSample{
		source_id:   'very_stale'
		frame:       f
		observed_at: t0
		unit:        units.unit_meter()
		quality:     quality.valid()
		has_value:   true
		value:       10.0
		variance:    1.0
	}
	s_mix << FusionSample{
		source_id:   'fresh'
		frame:       f
		observed_at: t_far
		unit:        units.unit_meter()
		quality:     quality.valid()
		has_value:   true
		value:       20.0
		variance:    1.0
	}
	mut fi := &FusionInput{
		samples:      s_mix
		now:          t_far
		fused_source: src
		fused_model:  mdl
	}
	defer {
		unsafe { free(fi) }
	}
	cfg := make_test_cfg(.independent_inverse_variance, .reject_mahalanobis)!
	mut r_stale := &FusionResult{}
	defer {
		r_stale.destroy()
		unsafe { free(r_stale) }
	}
	unsafe {
		*r_stale = fuse_scalar(cfg, fi)!
	}
	assert r_stale.residuals_ref().stale_inputs() == 1
	assert r_stale.residuals_ref().used_inputs() == 1

	// Same for fuse_poses: sample with age > max_i64 ns must be skipped as stale.
	p_ok := spatial.new_pose(f, geometry.new_point3(1.0, 2.0, 3.0, units.unit_meter())!,
		spatial.quaternion_identity())!
	mut ps_mix := []PoseFusionSample{cap: 2}
	unsafe { ps_mix.flags.set(.noslices) }
	defer {
		unsafe { ps_mix.free() }
	}
	ps_mix << PoseFusionSample{
		source_id:      'stale_pose'
		pose:           p_ok
		observed_at:    t0
		quality:        quality.valid()
		position_var:   1.0
		angle_var_rad2: 1.0
	}
	ps_mix << PoseFusionSample{
		source_id:      'fresh_pose'
		pose:           p_ok
		observed_at:    t_far
		quality:        quality.valid()
		position_var:   1.0
		angle_var_rad2: 1.0
	}
	mut pr_stale := &PoseFusionResult{}
	defer {
		pr_stale.destroy()
		unsafe { free(pr_stale) }
	}
	unsafe {
		*pr_stale = fuse_poses(cfg, ps_mix, t_far)!
	}
	assert pr_stale.residuals_ref().stale_inputs() == 1
	assert pr_stale.residuals_ref().used_inputs() == 1

	// 2. Pair Mahalanobis denominator with large variances (1e308 + 1e308) must NOT overflow to +Inf:
	//    extreme outliers (±1e200, var=1e308, true d_pair ~ 1.41e46) must be rejected under threshold 3.0.
	mut s_out := []FusionSample{cap: 2}
	unsafe { s_out.flags.set(.noslices) }
	defer {
		unsafe { s_out.free() }
	}
	s_out << FusionSample{
		source_id:   'out_a'
		frame:       f
		observed_at: t0
		unit:        units.unit_meter()
		quality:     quality.valid()
		has_value:   true
		value:       -1e200
		variance:    1e308
	}
	s_out << FusionSample{
		source_id:   'out_b'
		frame:       f
		observed_at: t0
		unit:        units.unit_meter()
		quality:     quality.valid()
		has_value:   true
		value:       1e200
		variance:    1e308
	}
	mut fi_out := &FusionInput{
		samples:      s_out
		now:          t0
		fused_source: src
		fused_model:  mdl
	}
	defer {
		unsafe { free(fi_out) }
	}
	if mut bad_o := fuse_scalar(cfg, fi_out) {
		bad_o.destroy()
		assert false, 'extreme variance pair outlier must be rejected under threshold 3.0'
	} else {
		assert errors.code_of(err) == err_insufficient_inputs
		errors.destroy_error(err)
	}

	// 3. Large finite residuals (±1e155 with variance 1e308, true d_pair ~ 14.14 < threshold 20.0)
	//    must NOT overflow chi_sq (~200.0) or rms (~1e155) to +Inf in BOTH fuse_scalar and fuse_poses.
	cfg_wide := FusionConfig{
		...cfg
		mahalanobis_threshold: 20.0
	}
	mut s_big := []FusionSample{cap: 2}
	unsafe { s_big.flags.set(.noslices) }
	defer {
		unsafe { s_big.free() }
	}
	s_big << FusionSample{
		source_id:   'big_a'
		frame:       f
		observed_at: t0
		unit:        units.unit_meter()
		quality:     quality.valid()
		has_value:   true
		value:       -1e155
		variance:    1e308
	}
	s_big << FusionSample{
		source_id:   'big_b'
		frame:       f
		observed_at: t0
		unit:        units.unit_meter()
		quality:     quality.valid()
		has_value:   true
		value:       1e155
		variance:    1e308
	}
	mut fi_big := &FusionInput{
		samples:      s_big
		now:          t0
		fused_source: src
		fused_model:  mdl
	}
	defer {
		unsafe { free(fi_big) }
	}
	mut r_big := &FusionResult{}
	defer {
		r_big.destroy()
		unsafe { free(r_big) }
	}
	unsafe {
		*r_big = fuse_scalar(cfg_wide, fi_big)!
	}
	assert math.is_finite(r_big.residuals_ref().chi_squared())
	assert math.abs(r_big.residuals_ref().chi_squared() - 200.0) < 1e-9
	assert math.is_finite(r_big.residuals_ref().rms_residual())
	assert math.abs(r_big.residuals_ref().rms_residual() - 1e155) / 1e155 < 1e-12

	p_neg := spatial.new_pose(f, geometry.new_point3(-1e155, 0.0, 0.0, units.unit_meter())!,
		spatial.quaternion_identity())!
	p_pos := spatial.new_pose(f, geometry.new_point3(1e155, 0.0, 0.0, units.unit_meter())!,
		spatial.quaternion_identity())!
	mut ps_big := []PoseFusionSample{cap: 2}
	unsafe { ps_big.flags.set(.noslices) }
	defer {
		unsafe { ps_big.free() }
	}
	ps_big << PoseFusionSample{
		source_id:      'pb_a'
		pose:           p_neg
		observed_at:    t0
		quality:        quality.valid()
		position_var:   1e308
		angle_var_rad2: 1.0
	}
	ps_big << PoseFusionSample{
		source_id:      'pb_b'
		pose:           p_pos
		observed_at:    t0
		quality:        quality.valid()
		position_var:   1e308
		angle_var_rad2: 1.0
	}
	mut pr_big := &PoseFusionResult{}
	defer {
		pr_big.destroy()
		unsafe { free(pr_big) }
	}
	unsafe {
		*pr_big = fuse_poses(cfg_wide, ps_big, t0)!
	}
	assert math.is_finite(pr_big.residuals_ref().chi_squared())
	assert math.abs(pr_big.residuals_ref().chi_squared() - 200.0) < 1e-9
	assert math.is_finite(pr_big.residuals_ref().rms_residual())
	assert math.abs(pr_big.residuals_ref().rms_residual() - 1e155) / 1e155 < 1e-12

	// 4. Minimum-variance reference selection: [(1e150, 1e308), (1.0, 5e-324)] must yield mu == 1.0
	//    and finite chi_sq in BOTH input permutations for BOTH fuse_scalar and fuse_poses.
	min_subnormal := 5e-324
	for rev := 0; rev < 2; rev++ {
		s_hi := FusionSample{
			source_id:   'hi'
			frame:       f
			observed_at: t0
			unit:        units.unit_meter()
			quality:     quality.valid()
			has_value:   true
			value:       1e150
			variance:    1e308
		}
		s_lo := FusionSample{
			source_id:   'lo'
			frame:       f
			observed_at: t0
			unit:        units.unit_meter()
			quality:     quality.valid()
			has_value:   true
			value:       1.0
			variance:    min_subnormal
		}
		mut sp := []FusionSample{cap: 2}
		unsafe { sp.flags.set(.noslices) }
		if rev == 0 {
			sp << s_hi
			sp << s_lo
		} else {
			sp << s_lo
			sp << s_hi
		}
		mut fip := &FusionInput{
			samples:      sp
			now:          t0
			fused_source: src
			fused_model:  mdl
		}
		mut rp := &FusionResult{}
		unsafe {
			*rp = fuse_scalar(cfg, fip) or {
				sp.free()
				free(fip)
				free(rp)
				return err
			}
		}
		mut ep := &observations.Estimate[f64]{}
		unsafe {
			*ep = rp.estimate_clone()
		}
		assert (ep.value() or { -1.0 }) == 1.0
		assert math.is_finite(rp.residuals_ref().chi_squared())
		ep.destroy()
		rp.destroy()
		unsafe {
			free(ep)
			free(rp)
			free(fip)
			sp.free()
		}

		ph := spatial.new_pose(f, geometry.new_point3(1e150, 0.0, 0.0, units.unit_meter())!,
			spatial.quaternion_identity())!
		pl := spatial.new_pose(f, geometry.new_point3(1.0, 0.0, 0.0, units.unit_meter())!,
			spatial.quaternion_identity())!
		ps_hi := PoseFusionSample{
			source_id:      'phi'
			pose:           ph
			observed_at:    t0
			quality:        quality.valid()
			position_var:   1e308
			angle_var_rad2: 1.0
		}
		ps_lo := PoseFusionSample{
			source_id:      'plo'
			pose:           pl
			observed_at:    t0
			quality:        quality.valid()
			position_var:   min_subnormal
			angle_var_rad2: 1.0
		}
		mut psp := []PoseFusionSample{cap: 2}
		unsafe { psp.flags.set(.noslices) }
		if rev == 0 {
			psp << ps_hi
			psp << ps_lo
		} else {
			psp << ps_lo
			psp << ps_hi
		}
		mut prp := &PoseFusionResult{}
		unsafe {
			*prp = fuse_poses(cfg, psp, t0) or {
				psp.free()
				free(prp)
				return err
			}
		}
		assert prp.pose().position().x() == 1.0
		assert math.is_finite(prp.residuals_ref().chi_squared())
		prp.destroy()
		unsafe {
			free(prp)
			psp.free()
		}
	}
}
