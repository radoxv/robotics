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
